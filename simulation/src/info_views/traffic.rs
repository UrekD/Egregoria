//! Runtime movement observations and boundary-pinned reads of current road users.

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::ops::Bound::{Excluded, Unbounded};
use std::sync::{Arc, OnceLock};
use std::task::Poll;

use geom::{Intersect3, PolyLine3, Segment3, SegmentBounds, Vec3, AABB, AABB3};
use ordered_float::OrderedFloat;
use slotmapd::Key;

use super::{
    BoundaryStamp, CursorPosition, PartialReason, ReadCursor, ReadPage, ReadStatus, Resolution,
    UnavailableReason, ViewStamp, WorkKind, WorkMeter,
};
use crate::map::{
    LaneID, LaneKind, Lanes, Map, ParkingSpotID, ProjectFilter, ProjectKind, Road, RoadID, Roads,
    SharedGeometry, SpatialMap, SpatialPickCursor, TrafficNetwork, Traversable, TraverseDirection,
    TraverseKind,
};
use crate::map_dynamic::Transit;
use crate::transportation::traffic_metrics::{
    is_dwelling, speed_observation, SpeedObservation, VehicleSpeedSample, LANE_SEARCH_RADIUS,
};
use crate::transportation::{Location, RoadUserKind, VehicleKind, VehicleState};
use crate::world::PoseJournal;
use crate::{AnyEntity, HumanEnt, HumanID, Simulation, VehicleEnt, VehicleID, World};

const CELL_METERS: f32 = 32.0;
pub(crate) const POSE_NOTICE_CAPACITY: usize =
    LOGICAL_CHUNKS as usize * capture_credits(Resolution::Numeric) as usize;
type Cell = [i32; 3];

fn cell(pos: Vec3) -> Cell {
    let coordinate = |value: f32| (value / CELL_METERS).floor() as i32;
    [coordinate(pos.x), coordinate(pos.y), coordinate(pos.z)]
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) struct OwnerPose {
    cell: Cell,
    parking: Option<ParkingSpotID>,
    traversal: Option<Traversable>,
}

pub(crate) fn human_pose(human: &HumanEnt) -> Option<OwnerPose> {
    (human.location == Location::Outside && human.trans.pos.is_finite()).then(|| OwnerPose {
        cell: cell(human.trans.pos),
        parking: None,
        traversal: human.it.get_travers().copied(),
    })
}

pub(crate) fn vehicle_pose(vehicle: &VehicleEnt) -> Option<OwnerPose> {
    let parking = match &vehicle.vehicle.state {
        VehicleState::RoadToPark(_, _, spot) => Some(spot.id()),
        VehicleState::Driving
        | VehicleState::Panicking(_)
        | VehicleState::ReturningToDepot { .. } => None,
        VehicleState::Parked(_) | VehicleState::ParkedAtDepot | VehicleState::ParkedOffRoad => {
            return None
        }
    };
    vehicle.trans.pos.is_finite().then(|| OwnerPose {
        cell: cell(vehicle.trans.pos),
        parking,
        traversal: vehicle.it.get_travers().copied(),
    })
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Owner {
    Vehicle(VehicleID),
    Human(HumanID),
}

impl Owner {
    fn from_entity(entity: AnyEntity) -> Option<Self> {
        match entity {
            AnyEntity::VehicleID(id) => Some(Self::Vehicle(id)),
            AnyEntity::HumanID(id) => Some(Self::Human(id)),
            _ => None,
        }
    }

    fn exists(self, world: &World) -> bool {
        match self {
            Self::Human(id) => world.humans.contains_key(id),
            Self::Vehicle(id) => world.vehicles.contains_key(id),
        }
    }

    fn pose(self, world: &World) -> Option<OwnerPose> {
        match self {
            Self::Human(id) => human_pose(world.humans.get(id)?),
            Self::Vehicle(id) => vehicle_pose(world.vehicles.get(id)?),
        }
    }

    fn entity(self) -> AnyEntity {
        match self {
            Self::Vehicle(id) => id.into(),
            Self::Human(id) => id.into(),
        }
    }
}

fn next_key<K: Copy + Ord>(keys: &BTreeSet<K>, after: Option<K>) -> Option<K> {
    keys.range((after.map_or(Unbounded, Excluded), Unbounded))
        .next()
        .copied()
}

#[derive(Default)]
struct CurrentPoses {
    source: u64,
    world: u64,
    by_owner: BTreeMap<Owner, OwnerPose>,
    cells: BTreeMap<Cell, BTreeSet<Owner>>,
    parkers: BTreeMap<ParkingSpotID, BTreeSet<Owner>>,
    parking_cells: BTreeMap<Cell, BTreeSet<Owner>>,
    next_human: Option<HumanID>,
    next_vehicle: Option<VehicleID>,
    humans_seeded: bool,
    vehicles_seeded: bool,
    complete_through: Option<BoundaryStamp>,
    revision: u64,
}

fn update_memberships<K: Copy + Ord>(
    memberships: &mut BTreeMap<K, BTreeSet<Owner>>,
    owner: Owner,
    old: Option<K>,
    new: Option<K>,
) {
    if old == new {
        return;
    }
    if let Some(old) = old {
        let members = memberships.get_mut(&old).unwrap();
        members.remove(&owner);
        if members.is_empty() {
            memberships.remove(&old);
        }
    }
    if let Some(new) = new {
        memberships.entry(new).or_default().insert(owner);
    }
}

impl CurrentPoses {
    fn update(&mut self, world: &World, owner: Owner) {
        let pose = owner.pose(world);
        let old = match pose {
            Some(pose) => self.by_owner.insert(owner, pose),
            None => self.by_owner.remove(&owner),
        };
        update_memberships(
            &mut self.cells,
            owner,
            old.map(|p| p.cell),
            pose.map(|p| p.cell),
        );
        update_memberships(
            &mut self.parking_cells,
            owner,
            old.filter(|p| p.parking.is_some()).map(|p| p.cell),
            pose.filter(|p| p.parking.is_some()).map(|p| p.cell),
        );
        // Key by reservation ID. A split can reparent a retained spot
        // without changing the owner, spline or world-space pose.
        update_memberships(
            &mut self.parkers,
            owner,
            old.and_then(|p| p.parking),
            pose.and_then(|p| p.parking),
        );
        self.revision += 1;
    }

    fn reset(&mut self, stamp: ViewStamp) {
        // Retire one owner at a time through the same map updates while
        // seeding. A new source must never read memberships from its predecessor.
        self.source = stamp.source_epoch;
        self.world = stamp.map_identity;
        self.next_human = None;
        self.next_vehicle = None;
        self.humans_seeded = false;
        self.vehicles_seeded = false;
        self.complete_through = None;
        self.revision += 1;
    }

    fn retire(&mut self, meter: &mut WorkMeter) -> bool {
        while let Some((&owner, &pose)) = self.by_owner.first_key_value() {
            if !meter.spend(WorkKind::Retire, 1) {
                return false;
            }
            self.by_owner.pop_first();
            update_memberships(&mut self.cells, owner, Some(pose.cell), None);
            update_memberships(&mut self.parkers, owner, pose.parking, None);
            if pose.parking.is_some() {
                update_memberships(&mut self.parking_cells, owner, Some(pose.cell), None);
            }
            self.revision += 1;
        }
        true
    }
}

fn maintain_owner<K: Copy + Ord>(
    journal: &mut PoseJournal<K>,
    after: &mut Option<K>,
    seeded: &mut bool,
    meter: &mut WorkMeter,
    mut update: impl FnMut(K),
) -> bool {
    let mut progressed = false;
    // Live and cold work use different grants. A cursor through pending IDs
    // prevents a continuously changing low slot from starving higher slots.
    let pending = next_key(&journal.changed, journal.last_serviced)
        .or_else(|| journal.changed.first().copied());
    if let Some(id) = pending {
        if meter.spend(WorkKind::Membership, 1) {
            journal.changed.remove(&id);
            journal.last_serviced = Some(id);
            update(id);
            progressed = true;
        }
    }
    if !*seeded {
        if let Some(id) = next_key(&journal.roster, *after) {
            if meter.spend(WorkKind::Expansion, 1) {
                *after = Some(id);
                update(id);
                progressed = true;
            }
        } else {
            *seeded = true;
        }
    }
    progressed
}

#[derive(Default)]
pub(crate) struct TrafficObservation {
    poses: CurrentPoses,
    retiring: bool,
    owner_revision: (u64, u64),
    pub(crate) movement: MovementObservation,
}

impl TrafficObservation {
    pub(crate) fn begin_step<'a>(
        resources: &'a crate::utils::resources::Resources,
        map: &Map,
        tick: u64,
    ) -> Option<crate::utils::resources::RefMut<'a, Self>> {
        let observation = resources.read::<super::Observation>();
        if !observation.enabled {
            return None;
        }
        let stamp = ViewStamp {
            map_identity: map.identity(),
            world_epoch: observation.world_epoch,
            source_epoch: observation.source_epoch,
            topology_revision: map.directed_route_revision(),
            elapsed_tick: tick,
            publication_seq: observation.publication_seq,
            edit_seq: observation.edit_seq,
        };
        let mut traffic = resources.write::<Self>();
        if traffic.movement.begin(map, stamp) {
            Some(traffic)
        } else {
            None
        }
    }

    pub(crate) fn maintain(
        &mut self,
        world: &World,
        map: &Map,
        stamp: ViewStamp,
        meter: &mut WorkMeter,
    ) -> bool {
        let before = self.poses.revision;
        let old_complete = self.poses.complete_through;
        let geometry_changed = self.movement.maintain_geometry(map, stamp, meter);
        // The generation-bearing rosters come from the owner stores, including
        // immediately after decode and unchecked world replacement.
        let mut humans = world.humans.poses.lock().unwrap();
        let mut vehicles = world.vehicles.poses.lock().unwrap();
        let lost = std::mem::take(&mut humans.lost) | std::mem::take(&mut vehicles.lost);
        if lost || self.poses.source != stamp.source_epoch || self.poses.world != stamp.map_identity
        {
            self.poses.reset(stamp);
            self.retiring = true;
        }
        humans.enabled = true;
        vehicles.enabled = true;
        self.owner_revision = (humans.revision, vehicles.revision);
        if self.retiring {
            if !self.poses.retire(meter) {
                return geometry_changed
                    || self.poses.revision != before
                    || self.poses.complete_through != old_complete;
            }
            self.retiring = false;
        }

        let mut next_human = self.poses.next_human;
        let mut humans_seeded = self.poses.humans_seeded;
        let mut next_vehicle = self.poses.next_vehicle;
        let mut vehicles_seeded = self.poses.vehicles_seeded;
        loop {
            let human = maintain_owner(
                &mut humans,
                &mut next_human,
                &mut humans_seeded,
                meter,
                |id| {
                    let owner = Owner::Human(id);
                    self.poses.update(world, owner);
                    self.movement.retire(owner, world);
                },
            );
            let vehicle = maintain_owner(
                &mut vehicles,
                &mut next_vehicle,
                &mut vehicles_seeded,
                meter,
                |id| {
                    let owner = Owner::Vehicle(id);
                    self.poses.update(world, owner);
                    self.movement.retire(owner, world);
                },
            );
            if !human && !vehicle {
                break;
            }
        }
        self.poses.next_human = next_human;
        self.poses.humans_seeded = humans_seeded;
        self.poses.next_vehicle = next_vehicle;
        self.poses.vehicles_seeded = vehicles_seeded;

        self.poses.complete_through = (self.poses.humans_seeded
            && self.poses.vehicles_seeded
            && humans.changed.is_empty()
            && vehicles.changed.is_empty())
        .then_some(stamp.boundary());
        geometry_changed
            || self.poses.revision != before
            || self.poses.complete_through != old_complete
    }

    fn read_revision(&self, world: &World) -> ((u64, u64), bool) {
        let humans = world.humans.poses.lock().unwrap();
        let vehicles = world.vehicles.poses.lock().unwrap();
        let revision = (humans.revision, vehicles.revision);
        let latest = self.owner_revision == revision
            && !humans.lost
            && !vehicles.lost
            && humans.changed.is_empty()
            && vehicles.changed.is_empty();
        (revision, latest)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoadUser {
    pub owner: AnyEntity,
    pub kind: RoadUserKind,
    pub lane: LaneID,
    pub direction: TraverseDirection,
    pub position: Vec3,
    /// Dwell and invalid speed contribute presence without a speed observation.
    pub speed: Option<SpeedObservation>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RoadUserCounts {
    pub cars: u64,
    pub trucks: u64,
    pub buses: u64,
    pub pedestrians: u64,
    /// INT-B: trams are sampled as their own category (tram-tre).
    pub trams: u64,
}

impl RoadUserCounts {
    fn add(&mut self, kind: RoadUserKind) {
        let count = match kind {
            RoadUserKind::Car => &mut self.cars,
            RoadUserKind::Truck => &mut self.trucks,
            RoadUserKind::Bus => &mut self.buses,
            RoadUserKind::Pedestrian => &mut self.pedestrians,
            RoadUserKind::Tram => &mut self.trams,
        };
        *count += 1;
    }
}

#[derive(Clone, Copy, Debug)]
pub struct VisibleRoadPiece {
    pub road: RoadID,
    /// Optional world-space clip. The contact above or below the piece is excluded.
    pub bounds: Option<AABB3>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LiveRoadSpeed {
    pub lane: LaneID,
    pub direction: TraverseDirection,
    pub position: Vec3,
    pub speed: SpeedObservation,
}

/// Owned by F/G for one selection or visible piece. Drop it to cancel.
/// A change of ticket, coverage revision or boundary discards prior progress.
#[derive(Default)]
pub struct RoadReadCursor {
    query: Option<RoadQuery>,
}

impl RoadReadCursor {
    pub fn counts(&self) -> Option<(ViewStamp, RoadUserCounts, ReadStatus)> {
        let query = self.query.as_ref()?;
        Some((query.stamp, query.counts, query.status))
    }
}

struct Cells {
    min: Cell,
    max: Cell,
    current: Option<Cell>,
}

impl Cells {
    fn new(a: Vec3, b: Vec3, padding: f32, clip: Option<AABB3>) -> Self {
        let pad = Vec3::splat(padding);
        let mut lower = a.min(b) - pad;
        let mut upper = a.max(b) + pad;
        if let Some(clip) = clip {
            lower = lower.max(clip.ll);
            upper = upper.min(clip.ur);
        }
        let min = cell(lower);
        let max = cell(upper);
        let current =
            (lower.x <= upper.x && lower.y <= upper.y && lower.z <= upper.z).then_some(min);
        Self { min, max, current }
    }

    fn advance(&mut self) {
        let Some(mut cell) = self.current else { return };
        for axis in (0..3).rev() {
            if cell[axis] < self.max[axis] {
                cell[axis] += 1;
                self.current = Some(cell);
                return;
            }
            cell[axis] = self.min[axis];
        }
        self.current = None;
    }
}

enum RoadReadGeometry {
    Full { revision: u64, bounds: AABB },
    Clip(PolyLine3),
}

impl RoadReadGeometry {
    fn matches(&self, road: &Road, published: Option<&RoadGeometry>) -> bool {
        match self {
            Self::Full { revision, .. } => published.is_some_and(|road| *revision == road.revision),
            Self::Clip(points) => points.shares_points(&road.points),
        }
    }
}

struct RoadQuery {
    stamp: ViewStamp,
    geometry: RoadReadGeometry,
    index_revision: u64,
    owner_revision: (u64, u64),
    parking_revision: u64,
    road: RoadID,
    piece: Option<AABB3>,
    speeds_only: bool,
    lane_index: usize,
    lane: Option<(LaneID, LaneKind)>,
    segment: usize,
    slice: u32,
    slices: u32,
    slice_end: u32,
    line_walk: LineWalk,
    clip_walk: BoundedLineWalk,
    parking_clip: bool,
    cells: Option<Cells>,
    opened_cell: bool,
    visited_cells: BTreeSet<Cell>,
    visited_owners: BTreeSet<Owner>,
    after_owner: Option<Owner>,
    probe: Option<UserProbe>,
    row: Option<RoadUser>,
    counts: RoadUserCounts,
    status: ReadStatus,
}

impl RoadQuery {
    fn new(
        stamp: ViewStamp,
        index_revision: u64,
        owner_revision: (u64, u64),
        parking_revision: u64,
        road: RoadID,
        piece: Option<AABB3>,
        speeds_only: bool,
        geometry: RoadReadGeometry,
    ) -> Self {
        Self {
            stamp,
            geometry,
            index_revision,
            owner_revision,
            parking_revision,
            road,
            piece,
            speeds_only,
            lane_index: 0,
            lane: None,
            segment: 0,
            slice: 0,
            slices: 0,
            slice_end: 0,
            line_walk: LineWalk::default(),
            clip_walk: BoundedLineWalk::default(),
            parking_clip: false,
            cells: None,
            opened_cell: false,
            visited_cells: BTreeSet::new(),
            visited_owners: BTreeSet::new(),
            after_owner: None,
            probe: None,
            row: None,
            counts: RoadUserCounts::default(),
            status: ReadStatus::Loading,
        }
    }

    fn next_owner(
        &mut self,
        map: &Map,
        road: &Road,
        geometry: &TrafficGeometry,
        index: &CurrentPoses,
        meter: &mut WorkMeter,
    ) -> Poll<Option<Owner>> {
        loop {
            let (id, kind) = match self.lane {
                Some(lane) => lane,
                None => {
                    let Some(lane) = road_lane_at(road, self.lane_index) else {
                        return self.next_parking_in_clip(index, meter);
                    };
                    if !meter.spend(WorkKind::Expansion, 1) {
                        return Poll::Pending;
                    }
                    self.lane = Some(lane);
                    lane
                }
            };
            if kind == LaneKind::Parking {
                if self.piece.is_some() {
                    self.advance_lane();
                    continue;
                }
                let spot = map
                    .parking
                    .lane_spots
                    .get(id)
                    .and_then(|spots| spots.get(self.segment));
                if let Some(spot) = spot {
                    if !self.opened_cell {
                        if !meter.spend(WorkKind::Expansion, 1) {
                            return Poll::Pending;
                        }
                        self.opened_cell = true;
                    }
                    if let Some(owner) = index
                        .parkers
                        .get(spot)
                        .and_then(|set| next_key(set, self.after_owner))
                    {
                        if !meter.spend(WorkKind::Membership, 1) {
                            return Poll::Pending;
                        }
                        self.after_owner = Some(owner);
                        return Poll::Ready(Some(owner));
                    }
                    self.advance_segment();
                    continue;
                }
                self.advance_lane();
                continue;
            }
            if !matches!(kind, LaneKind::Walking | LaneKind::Driving | LaneKind::Bus)
                || (self.speeds_only && kind == LaneKind::Walking)
            {
                self.advance_lane();
                continue;
            }
            let points = &map.get(id).unwrap().points;
            if self.slice == self.slice_end {
                let clip = self.piece.map(|bounds| bounds.expand(kind.width() * 0.5));
                let next = if let Some(clip) = clip {
                    self.clip_walk.next(points, meter, |bounds| {
                        clip.intersects(&bounds).then_some(0.0)
                    })
                } else {
                    self.line_walk
                        .next(points, geometry.lanes[&id].line.get(), meter, |_| Some(0.0))
                };
                let segment = match next {
                    Poll::Pending => return Poll::Pending,
                    Poll::Ready(None) => {
                        self.advance_lane();
                        continue;
                    }
                    Poll::Ready(Some(segment)) => segment,
                };
                self.segment = segment;
                let segment = line_segment(points, segment);
                let slices = (segment.vec().mag() / CELL_METERS).ceil().max(1.0) as u32;
                let Some((start, end)) =
                    clip.map_or(Some((0.0, 1.0)), |clip| clip_segment(segment, clip))
                else {
                    continue;
                };
                self.slices = slices;
                self.slice = ((start * slices as f32).floor() as u32).saturating_sub(1);
                self.slice_end = ((end * slices as f32).floor() as u32)
                    .saturating_add(1)
                    .min(slices);
            }
            if self.cells.is_none() {
                if !meter.spend(WorkKind::Projection, 1) {
                    return Poll::Pending;
                }
                let segment = line_segment(points, self.segment);
                let start = segment
                    .src
                    .lerp(segment.dst, self.slice as f32 / self.slices as f32);
                let end = segment
                    .src
                    .lerp(segment.dst, (self.slice + 1) as f32 / self.slices as f32);
                self.cells = Some(Cells::new(start, end, kind.width() * 0.5, self.piece));
            }
            let cells = self.cells.as_mut().unwrap();
            let Some(key) = cells.current else {
                self.slice += 1;
                self.cells = None;
                continue;
            };
            if !self.opened_cell {
                if !meter.spend(WorkKind::RawCell, 1) {
                    return Poll::Pending;
                }
                if !self.visited_cells.insert(key) {
                    cells.advance();
                    continue;
                }
                self.opened_cell = true;
            }
            if let Some(owner) = index
                .cells
                .get(&key)
                .and_then(|set| next_key(set, self.after_owner))
            {
                if !meter.spend(WorkKind::Membership, 1) {
                    return Poll::Pending;
                }
                self.after_owner = Some(owner);
                // Inbound parking is found through the live road's reservations.
                if index
                    .by_owner
                    .get(&owner)
                    .is_some_and(|pose| pose.parking.is_none())
                {
                    return Poll::Ready(Some(owner));
                }
                continue;
            }
            self.after_owner = None;
            self.opened_cell = false;
            cells.advance();
        }
    }

    fn next_parking_in_clip(
        &mut self,
        index: &CurrentPoses,
        meter: &mut WorkMeter,
    ) -> Poll<Option<Owner>> {
        let Some(clip) = self.piece else {
            return Poll::Ready(None);
        };
        if !self.parking_clip {
            self.cells = Some(Cells::new(clip.ll, clip.ur, 0.0, None));
            self.parking_clip = true;
        }
        let cells = self.cells.as_mut().unwrap();
        while let Some(cell) = cells.current {
            if !self.opened_cell {
                if !meter.spend(WorkKind::RawCell, 1) {
                    return Poll::Pending;
                }
                self.opened_cell = true;
            }
            if let Some(owner) = index
                .parking_cells
                .get(&cell)
                .and_then(|set| next_key(set, self.after_owner))
            {
                if !meter.spend(WorkKind::Membership, 1) {
                    return Poll::Pending;
                }
                self.after_owner = Some(owner);
                return Poll::Ready(Some(owner));
            }
            self.after_owner = None;
            self.opened_cell = false;
            cells.advance();
        }
        Poll::Ready(None)
    }

    fn advance_segment(&mut self) {
        self.segment += 1;
        self.slice = 0;
        self.cells = None;
        self.after_owner = None;
        self.opened_cell = false;
    }

    fn advance_lane(&mut self) {
        self.lane_index += 1;
        self.lane = None;
        self.segment = 0;
        self.slice = 0;
        self.slice_end = 0;
        self.line_walk = LineWalk::default();
        self.clip_walk = BoundedLineWalk::default();
    }
}

fn clip_segment(segment: Segment3, bounds: AABB3) -> Option<(f32, f32)> {
    let mut enter = 0.0f32;
    let mut leave = 1.0f32;
    let delta = segment.vec();
    for (from, delta, low, high) in [
        (segment.src.x, delta.x, bounds.ll.x, bounds.ur.x),
        (segment.src.y, delta.y, bounds.ll.y, bounds.ur.y),
        (segment.src.z, delta.z, bounds.ll.z, bounds.ur.z),
    ] {
        if delta == 0.0 {
            if from < low || from > high {
                return None;
            }
            continue;
        }
        let a = (low - from) / delta;
        let b = (high - from) / delta;
        enter = enter.max(a.min(b));
        leave = leave.min(a.max(b));
    }
    (enter <= leave).then_some((enter, leave))
}

/// Segment bounds in traversal order. Queries walk only the branches that
/// intersect a clip or can improve a projection, and can yield at each node.
struct LineIndex {
    offsets: Vec<f32>,
    nodes: Vec<LineNode>,
}

struct LineNode {
    bounds: AABB3,
    part: LinePart,
}

enum LinePart {
    Branch { left: usize, right: usize },
    Segment(usize),
}

impl LineIndex {
    fn root(&self) -> usize {
        self.nodes.len() - 1
    }

    fn bounds(&self) -> AABB3 {
        self.nodes[self.root()].bounds
    }
}

enum LineBuildTask {
    Visit(usize, usize),
    Join,
}

/// Builds the same balanced tree as a depth-first traversal. A continuation
/// stores at most one pair of children per level.
struct LineBuild {
    offsets: Vec<f32>,
    nodes: Vec<LineNode>,
    todo: Vec<LineBuildTask>,
    built: Vec<usize>,
}

impl LineBuild {
    fn new(points: &geom::PolyLine3) -> Self {
        Self {
            offsets: vec![0.0],
            nodes: Vec::new(),
            todo: vec![LineBuildTask::Visit(
                0,
                points.len().saturating_sub(1).max(1),
            )],
            built: Vec::new(),
        }
    }

    fn finish(&mut self, points: &geom::PolyLine3, meter: &mut WorkMeter) -> Poll<LineIndex> {
        while !self.todo.is_empty() {
            if !meter.spend(WorkKind::Projection, 1) {
                return Poll::Pending;
            }
            let (bounds, part) = match self.todo.pop().unwrap() {
                LineBuildTask::Visit(start, end) if end == start + 1 => {
                    let segment = Segment3::new(points[start], points[end.min(points.len() - 1)]);
                    self.offsets
                        .push(self.offsets[start] + segment.src.distance(segment.dst));
                    (segment_bounds(segment), LinePart::Segment(start))
                }
                LineBuildTask::Visit(start, end) => {
                    let middle = start + (end - start) / 2;
                    self.todo.push(LineBuildTask::Join);
                    self.todo.push(LineBuildTask::Visit(middle, end));
                    self.todo.push(LineBuildTask::Visit(start, middle));
                    continue;
                }
                LineBuildTask::Join => {
                    let right = self.built.pop().unwrap();
                    let left = self.built.pop().unwrap();
                    (
                        self.nodes[left].bounds.union(self.nodes[right].bounds),
                        LinePart::Branch { left, right },
                    )
                }
            };
            self.built.push(self.nodes.len());
            self.nodes.push(LineNode { bounds, part });
        }
        Poll::Ready(LineIndex {
            offsets: std::mem::take(&mut self.offsets),
            nodes: std::mem::take(&mut self.nodes),
        })
    }
}

fn finish_line(
    line: &OnceLock<LineIndex>,
    points: &geom::PolyLine3,
    build: &mut Option<LineBuild>,
    meter: &mut WorkMeter,
) -> Poll<()> {
    if line.get().is_none() {
        let Poll::Ready(index) = build
            .get_or_insert_with(|| LineBuild::new(points))
            .finish(points, meter)
        else {
            return Poll::Pending;
        };
        let _ = line.set(index);
    }
    Poll::Ready(())
}

fn segment_bounds(segment: Segment3) -> AABB3 {
    AABB3::new(segment.src.min(segment.dst), segment.src.max(segment.dst))
}

#[derive(Default)]
struct LineWalk {
    todo: Vec<usize>,
    started: bool,
    raw: Option<usize>,
}

impl LineWalk {
    fn next(
        &mut self,
        points: &geom::PolyLine3,
        line: Option<&LineIndex>,
        meter: &mut WorkMeter,
        priority: impl Fn(AABB3) -> Option<f32>,
    ) -> Poll<Option<usize>> {
        if !self.started {
            if let Some(line) = line {
                self.todo.push(line.root());
            } else {
                self.raw = Some(0);
            }
            self.started = true;
        }
        if let Some(raw) = &mut self.raw {
            if *raw >= points.len().saturating_sub(1).max(1) {
                return Poll::Ready(None);
            }
            if !meter.spend(WorkKind::Projection, 1) {
                return Poll::Pending;
            }
            let segment = *raw;
            *raw += 1;
            return Poll::Ready(Some(segment));
        }
        let line = line.unwrap();
        while let Some(&id) = self.todo.last() {
            if !meter.spend(WorkKind::Projection, 1) {
                return Poll::Pending;
            }
            self.todo.pop();
            let node = &line.nodes[id];
            if priority(node.bounds).is_none() {
                continue;
            }
            match node.part {
                LinePart::Branch { left, right } => {
                    let distance =
                        |child: usize| priority(line.nodes[child].bounds).unwrap_or(f32::INFINITY);
                    let (first, second) = if distance(left) <= distance(right) {
                        (left, right)
                    } else {
                        (right, left)
                    };
                    self.todo.push(second);
                    self.todo.push(first);
                }
                LinePart::Segment(segment) => return Poll::Ready(Some(segment)),
            }
        }
        Poll::Ready(None)
    }
}

/// Search the polyline's own bounds, with one charge per visited range and segment.
#[derive(Default)]
struct BoundedLineWalk {
    todo: Vec<(usize, usize)>,
    segments: std::ops::Range<usize>,
    started: bool,
}

impl BoundedLineWalk {
    fn reset(&mut self) {
        self.todo.clear();
        self.segments = 0..0;
        self.started = false;
    }

    fn next(
        &mut self,
        points: &PolyLine3,
        meter: &mut WorkMeter,
        priority: impl Fn(AABB3) -> Option<f32>,
    ) -> Poll<Option<usize>> {
        let count = points.len().saturating_sub(1).max(1);
        let bounds = points.segment_bounds();
        if !self.started {
            if let Some(bounds) = bounds {
                self.todo.push((bounds.root_level(), 0));
            } else {
                self.segments = 0..count;
            }
            self.started = true;
        }
        loop {
            if !self.segments.is_empty() {
                if !meter.spend(WorkKind::Projection, 1) {
                    return Poll::Pending;
                }
                return Poll::Ready(self.segments.next());
            }
            let Some(&(level, index)) = self.todo.last() else {
                return Poll::Ready(None);
            };
            if !meter.spend(WorkKind::Projection, 1) {
                return Poll::Pending;
            }
            self.todo.pop();
            let bounds = bounds.unwrap();
            if priority(bounds.get(level, index).unwrap()).is_none() {
                continue;
            }
            if level == 0 {
                let start = index * SegmentBounds::LEAF_SEGMENTS;
                self.segments = start..(start + SegmentBounds::LEAF_SEGMENTS).min(count);
            } else {
                let level = level - 1;
                let left = index * 2;
                let right = left + 1;
                if let Some(right_bounds) = bounds.get(level, right) {
                    let distance = |value| priority(value).unwrap_or(f32::INFINITY);
                    if distance(right_bounds) < distance(bounds.get(level, left).unwrap()) {
                        self.todo.push((level, left));
                        self.todo.push((level, right));
                        continue;
                    }
                    self.todo.push((level, right));
                }
                self.todo.push((level, left));
            }
        }
    }
}

struct RoadGeometry {
    points: geom::PolyLine3,
    line: OnceLock<LineIndex>,
    src: crate::map::IntersectionID,
    dst: crate::map::IntersectionID,
    width: f32,
    lanes: Vec<(LaneID, LaneKind)>,
    valid_from: u64,
    revision: u64,
}

impl RoadGeometry {
    fn new(road: &Road, lanes: Vec<(LaneID, LaneKind)>, valid_from: u64, revision: u64) -> Self {
        Self {
            points: road.points.clone(),
            line: OnceLock::new(),
            src: road.src,
            dst: road.dst,
            width: road.width,
            lanes,
            valid_from,
            revision,
        }
    }

    fn matches(&self, road: &Road) -> bool {
        self.src == road.src
            && self.dst == road.dst
            && self.width == road.width
            && self.lanes.len() == road.n_lanes()
    }
}

struct LaneGeometry {
    points: geom::PolyLine3,
    line: OnceLock<LineIndex>,
    length: f32,
    kind: LaneKind,
    speed_limit: f32,
    src: crate::map::IntersectionID,
    dst: crate::map::IntersectionID,
    parent: RoadID,
    along_road: bool,
    valid_from: u64,
    revision: u64,
}

// A compressed binary trie shares the unchanged branches with an
// acceptance-time snapshot. Branch bits decrease from root to leaf.
type GeometryLink<V> = Option<Arc<GeometryNode<V>>>;

enum GeometryNode<V> {
    Branch {
        bit: u64,
        children: [Arc<GeometryNode<V>>; 2],
    },
    Leaf(u64, Arc<V>),
}

impl<V> Clone for GeometryNode<V> {
    fn clone(&self) -> Self {
        match self {
            Self::Branch { bit, children } => Self::Branch {
                bit: *bit,
                children: children.clone(),
            },
            Self::Leaf(key, value) => Self::Leaf(*key, value.clone()),
        }
    }
}

struct GeometryMap<V> {
    root: GeometryLink<V>,
    len: usize,
}

impl<V> Default for GeometryMap<V> {
    fn default() -> Self {
        Self { root: None, len: 0 }
    }
}

impl<V> Clone for GeometryMap<V> {
    fn clone(&self) -> Self {
        Self {
            root: self.root.clone(),
            len: self.len,
        }
    }
}

impl<V> GeometryMap<V> {
    fn leaf(mut node: &GeometryNode<V>, key: u64) -> (u64, &Arc<V>) {
        loop {
            match node {
                GeometryNode::Branch { bit, children } => {
                    node = &children[usize::from(key & bit != 0)]
                }
                GeometryNode::Leaf(found, value) => return (*found, value),
            }
        }
    }

    fn get(&self, id: &impl Key) -> Option<&Arc<V>> {
        let key = id.data().as_ffi();
        let (found, value) = Self::leaf(self.root.as_deref()?, key);
        (found == key).then_some(value)
    }

    fn insert(&mut self, id: impl Key, value: Arc<V>) {
        let key = id.data().as_ffi();
        let leaf = Arc::new(GeometryNode::Leaf(key, value));
        let Some(root) = &mut self.root else {
            self.root = Some(leaf);
            self.len = 1;
            return;
        };
        let (found, _) = Self::leaf(root, key);
        let diff = key ^ found;
        let bit = if diff == 0 {
            0
        } else {
            1 << (63 - diff.leading_zeros())
        };
        self.len += usize::from(bit != 0);
        Self::insert_at(root, leaf, key, bit);
    }

    fn insert_at(
        node: &mut Arc<GeometryNode<V>>,
        leaf: Arc<GeometryNode<V>>,
        key: u64,
        split: u64,
    ) {
        match node.as_ref() {
            GeometryNode::Branch { bit, .. } if *bit > split => {
                let side = usize::from(key & bit != 0);
                let GeometryNode::Branch { children, .. } = Arc::make_mut(node) else {
                    unreachable!()
                };
                Self::insert_at(&mut children[side], leaf, key, split);
            }
            _ if split == 0 => *node = leaf,
            _ => {
                let previous = node.clone();
                let children = if key & split == 0 {
                    [leaf, previous]
                } else {
                    [previous, leaf]
                };
                *node = Arc::new(GeometryNode::Branch {
                    bit: split,
                    children,
                });
            }
        }
    }

    fn remove(&mut self, id: impl Key) {
        let key = id.data().as_ffi();
        let Some(root) = &mut self.root else { return };
        if Self::leaf(root, key).0 != key {
            return;
        }
        if Self::remove_at(root, key) {
            self.root = None;
        }
        self.len -= 1;
    }

    fn remove_at(node: &mut Arc<GeometryNode<V>>, key: u64) -> bool {
        let GeometryNode::Branch { bit, children } = Arc::make_mut(node) else {
            return true;
        };
        let side = usize::from(key & *bit != 0);
        if Self::remove_at(&mut children[side], key) {
            *node = children[1 - side].clone();
        }
        false
    }
}

impl<K: Key, V> std::ops::Index<&K> for GeometryMap<V> {
    type Output = Arc<V>;

    fn index(&self, key: &K) -> &Self::Output {
        self.get(key).unwrap()
    }
}

#[derive(Clone, Default)]
struct TrafficGeometry {
    roads: GeometryMap<RoadGeometry>,
    lanes: GeometryMap<LaneGeometry>,
}

impl TrafficGeometry {
    fn key_version(&self, key: FlowKey) -> Option<(u64, u64)> {
        match key {
            FlowKey::Road(road) => self
                .roads
                .get(&road.road)
                .map(|g| (g.valid_from, g.revision)),
            FlowKey::Lane(lane) | FlowKey::Bin(lane, _) => self
                .lanes
                .get(&lane.lane)
                .map(|g| (g.valid_from, g.revision)),
        }
    }
}

#[derive(Default)]
struct GeometryRefresh {
    ready: BTreeMap<RoadID, u64>,
    captured: BTreeMap<RoadID, u64>,
    after: Option<RoadID>,
    background: Option<RoadRefresh>,
    priority: Option<RoadRefresh>,
    requests: BTreeSet<RoadID>,
    cleaned: Option<RoadID>,
    lane_keys: BTreeSet<LaneID>,
    cleaned_lane: Option<LaneID>,
    retired_revision: u64,
    retirement_revision: Option<u64>,
    retire_lane_next: bool,
    all_roads_visited: bool,
}

impl GeometryRefresh {
    fn restart(&mut self) {
        self.after = None;
        self.background = None;
        if let Some(priority) = self.priority.take() {
            self.requests.insert(priority.road);
        }
        self.all_roads_visited = false;
    }

    fn ready(&self, road: RoadID, revision: u64) -> bool {
        self.ready.get(&road) == Some(&revision)
    }

    fn maintain(
        &mut self,
        map: &Map,
        geometry: &mut TrafficGeometry,
        tick: u64,
        revision: u64,
        meter: &mut WorkMeter,
    ) -> bool {
        self.retire_deleted(map, geometry, revision, meter);
        let mut published = false;
        loop {
            let priority = self.priority.is_some() || !self.requests.is_empty();
            let active = if priority {
                self.priority.is_some()
            } else {
                self.background.is_some()
            };
            if !active {
                if !priority && self.all_roads_visited {
                    break;
                }
                if !meter.spend(WorkKind::Projection, 1) {
                    return published;
                }
                let next = if priority {
                    self.requests.first().copied()
                } else {
                    map.spatial_map().next_road(self.after)
                };
                let Some(id) = next else {
                    self.all_roads_visited = true;
                    break;
                };
                if priority {
                    self.requests.remove(&id);
                } else {
                    self.after = Some(id);
                }
                if self.ready.get(&id) == Some(&revision) || map.get(id).is_none() {
                    continue;
                }
                if priority {
                    self.priority = if self.background.as_ref().is_some_and(|work| work.road == id)
                    {
                        self.background.take()
                    } else {
                        Some(RoadRefresh::new(id))
                    };
                } else {
                    self.background = Some(RoadRefresh::new(id));
                }
            }
            let work = if priority {
                self.priority.as_mut()
            } else {
                self.background.as_mut()
            }
            .unwrap();
            let id = work.road;
            if work
                .finish(
                    map,
                    geometry,
                    &mut self.lane_keys,
                    &mut self.captured,
                    tick,
                    revision,
                    meter,
                )
                .is_pending()
            {
                return published;
            }
            if priority {
                self.priority = None;
            } else {
                self.background = None;
            }
            self.ready.insert(id, revision);
            published = true;
        }

        published
    }

    fn retire_deleted(
        &mut self,
        map: &Map,
        geometry: &mut TrafficGeometry,
        revision: u64,
        meter: &mut WorkMeter,
    ) {
        // Retirement depends on historical keys and has its own credits. The
        // capture grant below depends only on the current road geometry.
        if self.retired_revision == revision {
            return;
        }
        let retiring = *self.retirement_revision.get_or_insert(revision);
        loop {
            let road = self
                .captured
                .range((self.cleaned.map_or(Unbounded, Excluded), Unbounded))
                .next()
                .map(|(&id, _)| id);
            let lane = next_key(&self.lane_keys, self.cleaned_lane);
            if road.is_none() && lane.is_none() {
                self.retired_revision = retiring;
                self.retirement_revision = None;
                self.cleaned = None;
                self.cleaned_lane = None;
                return;
            }
            if !meter.spend(WorkKind::Retire, 1) {
                return;
            }
            if let Some(id) = road.filter(|_| lane.is_none() || !self.retire_lane_next) {
                self.retire_lane_next = true;
                self.cleaned = Some(id);
                if map.get(id).is_none() {
                    geometry.roads.remove(id);
                    self.ready.remove(&id);
                    self.captured.remove(&id);
                }
            } else if let Some(id) = lane {
                self.retire_lane_next = false;
                self.cleaned_lane = Some(id);
                if map.get(id).is_none() {
                    geometry.lanes.remove(id);
                    self.lane_keys.remove(&id);
                }
            }
        }
    }
}

fn road_lane_at(road: &Road, i: usize) -> Option<(LaneID, LaneKind)> {
    let [forward, backward] = road.directed_lanes();
    if i < forward.len() {
        Some(forward[forward.len() - 1 - i])
    } else {
        backward.get(i - forward.len()).copied()
    }
}

#[derive(Default)]
struct CaptureComparison {
    checked: usize,
    different: bool,
}

impl CaptureComparison {
    fn finish(
        &mut self,
        old: Option<&geom::PolyLine3>,
        live: &geom::PolyLine3,
        meter: &mut WorkMeter,
    ) -> Poll<bool> {
        let credits = meter.remaining(WorkKind::Projection);
        let count = (live.len() - self.checked).min(credits as usize);
        meter.spend(WorkKind::Projection, count as u32);
        let end = self.checked + count;
        if !self.different {
            self.different = old.is_none_or(|old| {
                old.len() != live.len()
                    || (!old.shares_points(live) && (self.checked..end).any(|i| old[i] != live[i]))
            });
        }
        self.checked = end;
        if end == live.len() {
            Poll::Ready(!self.different)
        } else {
            Poll::Pending
        }
    }
}

#[derive(Default)]
struct RoadCapture {
    started: bool,
    lanes: Vec<(LaneID, LaneKind)>,
    replacements: Vec<(LaneID, Arc<LaneGeometry>)>,
    changed: bool,
    lane_started: bool,
    lane_comparison: CaptureComparison,
    road_comparison: CaptureComparison,
}

impl RoadCapture {
    fn finish(
        &mut self,
        road: &Road,
        map: &Map,
        geometry: &mut TrafficGeometry,
        lane_keys: &mut BTreeSet<LaneID>,
        tick: u64,
        revision: u64,
        meter: &mut WorkMeter,
    ) -> Poll<()> {
        if !self.started {
            if !meter.spend(WorkKind::Projection, 1) {
                return Poll::Pending;
            }
            self.started = true;
        }
        let old_road = geometry.roads.get(&road.id);
        while let Some(lane_key @ (id, _)) = road_lane_at(road, self.lanes.len()) {
            if !self.lane_started {
                if !meter.spend(WorkKind::Projection, 1) {
                    return Poll::Pending;
                }
                self.lane_started = true;
            }
            let lane = map.get(id).unwrap();
            let along_road = lane.src == road.src;
            let old = geometry
                .lanes
                .get(&id)
                .filter(|old| old.matches(lane, along_road));
            let Poll::Ready(keep) =
                self.lane_comparison
                    .finish(old.map(|old| &old.points), &lane.points, meter)
            else {
                return Poll::Pending;
            };
            if !keep {
                self.replacements.push((
                    id,
                    Arc::new(LaneGeometry::new(lane, along_road, tick, revision)),
                ));
            }
            let lane_revision = if keep {
                geometry.lanes[&id].revision
            } else {
                revision
            };
            self.changed |= old_road.is_none_or(|old| {
                lane_revision > old.revision || old.lanes.get(self.lanes.len()) != Some(&lane_key)
            });
            self.lanes.push(lane_key);
            self.lane_comparison = CaptureComparison::default();
            self.lane_started = false;
        }
        let old = old_road.filter(|old| !self.changed && old.matches(road));
        let Poll::Ready(keep) =
            self.road_comparison
                .finish(old.map(|old| &old.points), &road.points, meter)
        else {
            return Poll::Pending;
        };
        // Commit the captured geometry together after all comparisons finish.
        for (id, entry) in self.replacements.drain(..) {
            lane_keys.insert(id);
            geometry.lanes.insert(id, entry);
        }
        if !keep {
            geometry.roads.insert(
                road.id,
                Arc::new(RoadGeometry::new(
                    road,
                    std::mem::take(&mut self.lanes),
                    tick,
                    revision,
                )),
            );
        }
        Poll::Ready(())
    }
}

struct RoadRefresh {
    road: RoadID,
    capture: RoadCapture,
    indexed_lanes: usize,
    lane_build: Option<LineBuild>,
    road_build: Option<LineBuild>,
}

impl RoadRefresh {
    fn new(road: RoadID) -> Self {
        Self {
            road,
            capture: RoadCapture::default(),
            indexed_lanes: 0,
            lane_build: None,
            road_build: None,
        }
    }

    fn finish(
        &mut self,
        map: &Map,
        geometry: &mut TrafficGeometry,
        lane_keys: &mut BTreeSet<LaneID>,
        captured: &mut BTreeMap<RoadID, u64>,
        tick: u64,
        revision: u64,
        meter: &mut WorkMeter,
    ) -> Poll<()> {
        if captured.get(&self.road) != Some(&revision) {
            if self
                .capture
                .finish(
                    map.get(self.road).unwrap(),
                    map,
                    geometry,
                    lane_keys,
                    tick,
                    revision,
                    meter,
                )
                .is_pending()
            {
                return Poll::Pending;
            }
            captured.insert(self.road, revision);
        }
        let road = &geometry.roads[&self.road];
        while let Some(&(id, _)) = road.lanes.get(self.indexed_lanes) {
            if self.lane_build.is_none() && !meter.spend(WorkKind::Projection, 1) {
                return Poll::Pending;
            }
            let entry = &geometry.lanes[&id];
            if finish_line(&entry.line, &entry.points, &mut self.lane_build, meter).is_pending() {
                return Poll::Pending;
            }
            self.indexed_lanes += 1;
            self.lane_build = None;
        }
        finish_line(&road.line, &road.points, &mut self.road_build, meter)
    }
}

#[derive(Default)]
struct LaneProjection {
    walk: LineWalk,
    bounded_walk: BoundedLineWalk,
    best: Option<((OrderedFloat<f32>, usize), f32, f32)>,
    raw_offset: f32,
}

fn line_segment(points: &geom::PolyLine3, i: usize) -> Segment3 {
    Segment3::new(points[i], points[(i + 1).min(points.len() - 1)])
}

impl LaneProjection {
    fn reset_distance(&mut self) {
        self.bounded_walk.reset();
        self.best = None;
    }

    /// Match PolyLine3's XY tie-break and its two-point 3D special case.
    fn finish(
        &mut self,
        lane: &LaneGeometry,
        pos: Vec3,
        meter: &mut WorkMeter,
    ) -> Poll<(f32, f32)> {
        self.project(&lane.points, lane.line.get(), false, pos, meter)
    }

    fn finish_distance(
        &mut self,
        points: &PolyLine3,
        pos: Vec3,
        meter: &mut WorkMeter,
    ) -> Poll<f32> {
        self.project(points, None, true, pos, meter)
            .map(|(distance, _)| distance)
    }

    fn project(
        &mut self,
        points: &PolyLine3,
        line: Option<&LineIndex>,
        distance_only: bool,
        pos: Vec3,
        meter: &mut WorkMeter,
    ) -> Poll<(f32, f32)> {
        loop {
            let priority = |bounds: AABB3| {
                let nearest = pos.xy().max(bounds.ll.xy()).min(bounds.ur.xy());
                let distance = nearest.distance(pos.xy());
                self.best
                    .is_none_or(|((best, _), _, _)| distance <= best.0)
                    .then_some(distance)
            };
            let next = if distance_only {
                self.bounded_walk.next(points, meter, priority)
            } else {
                self.walk.next(points, line, meter, priority)
            };
            match next {
                Poll::Pending => return Poll::Pending,
                Poll::Ready(None) => {
                    let (_, distance, offset) = self.best.unwrap();
                    return Poll::Ready((distance, offset));
                }
                Poll::Ready(Some(index)) => {
                    let segment = line_segment(points, index);
                    let projected = if points.len() <= 2 {
                        segment.project(pos)
                    } else {
                        segment.src + segment.vec() * segment.flatten().project_t(pos.xy())
                    };
                    let rank = (OrderedFloat((pos - projected).xy().mag()), index);
                    let start = if distance_only {
                        0.0
                    } else if self.walk.raw.is_some() {
                        let start = self.raw_offset;
                        self.raw_offset += segment.src.distance(segment.dst);
                        start
                    } else {
                        line.unwrap().offsets[index]
                    };
                    if self.best.is_none_or(|(best, _, _)| rank < best) {
                        self.best = Some((
                            rank,
                            pos.distance2(projected),
                            start + segment.src.distance(projected),
                        ));
                    }
                }
            }
        }
    }
}

struct NearestDriving {
    spatial: SpatialPickCursor,
    visited: BTreeSet<RoadID>,
    road: Option<RoadID>,
    road_walk: BoundedLineWalk,
    in_range: bool,
    lane_index: usize,
    lane: Option<(LaneID, Arc<LaneGeometry>, LaneProjection)>,
    best: Option<((OrderedFloat<f32>, LaneID), Arc<LaneGeometry>)>,
}

impl NearestDriving {
    fn new(pos: Vec3) -> Option<Self> {
        let bounds = AABB::new_ll_ur(pos.xy(), pos.xy()).expand(LANE_SEARCH_RADIUS);
        Some(Self {
            spatial: SpatialPickCursor::new(bounds)?,
            visited: BTreeSet::new(),
            road: None,
            road_walk: BoundedLineWalk::default(),
            in_range: false,
            lane_index: 0,
            lane: None,
            best: None,
        })
    }

    fn finish(
        &mut self,
        spatial: &SpatialMap,
        geometry: &TrafficGeometry,
        (roads, lanes): (&Roads, &Lanes),
        version: (u64, u64),
        pos: Vec3,
        meter: &mut WorkMeter,
    ) -> Poll<Option<(LaneID, f32, Arc<LaneGeometry>)>> {
        loop {
            let Some(road_id) = self.road else {
                let next = match self.spatial.next(spatial, ProjectFilter::ROAD, meter) {
                    Poll::Pending => return Poll::Pending,
                    Poll::Ready(Some(ProjectKind::Road(id))) => id,
                    Poll::Ready(_) => {
                        return Poll::Ready(
                            self.best
                                .take()
                                .map(|((distance, id), lane)| (id, distance.0, lane)),
                        );
                    }
                };
                if self.visited.insert(next) {
                    self.road = Some(next);
                    self.road_walk.reset();
                    self.lane_index = 0;
                    self.in_range = false;
                }
                continue;
            };
            let Some(road) = roads.get(road_id) else {
                self.road = None;
                continue;
            };
            let points = &road.points;
            let reach = road.width * 0.5 + LANE_SEARCH_RADIUS;
            while !self.in_range {
                let next = self.road_walk.next(points, meter, |bounds| {
                    bounds
                        .flatten()
                        .expand(reach)
                        .contains(pos.xy())
                        .then_some(0.0)
                });
                match next {
                    Poll::Pending => return Poll::Pending,
                    Poll::Ready(None) => break,
                    Poll::Ready(Some(id)) => {
                        let projected = line_segment(points, id).flatten().project(pos.xy());
                        self.in_range = projected.is_close(pos.xy(), reach);
                    }
                }
            }
            if !self.in_range {
                self.road = None;
                continue;
            }
            if let Some((id, lane, projection)) = &mut self.lane {
                let Poll::Ready(distance) = projection.finish_distance(&lane.points, pos, meter)
                else {
                    return Poll::Pending;
                };
                let candidate = (OrderedFloat(distance), *id);
                if self.best.as_ref().is_none_or(|(best, _)| candidate < *best) {
                    self.best = Some((candidate, lane.clone()));
                }
                self.lane = None;
                continue;
            }
            let Some((id, kind)) = road_lane_at(road, self.lane_index) else {
                self.road = None;
                continue;
            };
            if !meter.spend(WorkKind::Expansion, 1) {
                return Poll::Pending;
            }
            self.lane_index += 1;
            if kind != LaneKind::Driving {
                continue;
            }
            let Some(raw) = lanes.get(id) else {
                continue;
            };
            let along = raw.src == road.src;
            let lane = geometry
                .lanes
                .get(&id)
                .filter(|lane| lane.matches(raw, along) && lane.points.shares_points(&raw.points))
                .cloned()
                .unwrap_or_else(|| Arc::new(LaneGeometry::new(raw, along, version.0, version.1)));
            self.lane = Some((id, lane, LaneProjection::default()));
        }
    }
}

enum ContactProbe {
    Lane(LaneID, TraverseDirection, LaneProjection, bool),
    Parking(LaneID, usize),
    Nearest(NearestDriving),
}

struct UserProbe {
    owner: Owner,
    pos: Vec3,
    contact: ContactProbe,
}

impl UserProbe {
    fn new(owner: Owner, world: &World, map: &Map, query: &RoadQuery, road: &Road) -> Option<Self> {
        let pose = owner.pose(world)?;
        let pos = world.pos_any(owner.entity())?;
        if query.piece.is_some_and(|clip| !clip.contains(pos)) {
            return None;
        }
        let contact = if let Some(spot) = pose.parking {
            let parking = map.get(map.parking.get(spot)?.parent)?;
            if parking.parent != road.id {
                return None;
            }
            ContactProbe::Parking(parking.id, road.outgoing_lanes_from(parking.src).len())
        } else if let Some(traversal) = pose.traversal {
            let TraverseKind::Lane(id) = traversal.kind else {
                return None;
            };
            let lane = map.get(id)?;
            let permitted = match owner {
                Owner::Human(_) => lane.kind == LaneKind::Walking,
                Owner::Vehicle(_) => matches!(lane.kind, LaneKind::Driving | LaneKind::Bus),
            };
            if !permitted || lane.parent != road.id {
                return None;
            }
            ContactProbe::Lane(
                id,
                traversal.dir,
                LaneProjection::default(),
                query.piece.is_some(),
            )
        } else if matches!(owner, Owner::Vehicle(_)) {
            if let RoadReadGeometry::Full { bounds, .. } = &query.geometry {
                if !bounds
                    .expand(road.width * 0.5)
                    .contains_within(pos.xy(), LANE_SEARCH_RADIUS)
                {
                    return None;
                }
            }
            ContactProbe::Nearest(NearestDriving::new(pos)?)
        } else {
            return None;
        };
        Some(Self {
            owner,
            pos,
            contact,
        })
    }

    fn finish(
        &mut self,
        world: &World,
        map: &Map,
        transit: &Transit,
        geometry: &TrafficGeometry,
        road: &Road,
        meter: &mut WorkMeter,
    ) -> Poll<Option<RoadUser>> {
        let (lane, direction) = match &mut self.contact {
            ContactProbe::Lane(id, direction, projection, clipped) => {
                let lane = map.get(*id).unwrap();
                let result = if *clipped {
                    projection.finish_distance(&lane.points, self.pos, meter)
                } else {
                    projection
                        .finish(&geometry.lanes[id], self.pos, meter)
                        .map(|(distance, _)| distance)
                };
                let Poll::Ready(distance) = result else {
                    return Poll::Pending;
                };
                if distance > (lane.kind.width() * 0.5).powi(2) || !distance.is_finite() {
                    return Poll::Ready(None);
                }
                (lane, *direction)
            }
            ContactProbe::Nearest(nearest) => {
                let Poll::Ready(selected) = nearest.finish(
                    map.spatial_map(),
                    geometry,
                    (map.roads(), map.lanes()),
                    (0, 0),
                    self.pos,
                    meter,
                ) else {
                    return Poll::Pending;
                };
                let Some((id, distance, _)) = selected else {
                    return Poll::Ready(None);
                };
                let lane = map.get(id).unwrap();
                if lane.parent != road.id
                    || distance > (lane.kind.width() * 0.5).powi(2)
                    || !distance.is_finite()
                {
                    return Poll::Ready(None);
                }
                (lane, TraverseDirection::Forward)
            }
            ContactProbe::Parking(id, index) => {
                let parking = map.get(*id).unwrap();
                let outgoing = road.outgoing_lanes_from(parking.src);
                let mut lane = None;
                while *index > 0 {
                    if !meter.spend(WorkKind::Expansion, 1) {
                        return Poll::Pending;
                    }
                    *index -= 1;
                    let (id, kind) = outgoing[*index];
                    if kind == LaneKind::Driving {
                        lane = map.get(id);
                        break;
                    }
                }
                let Some(lane) = lane else {
                    return Poll::Ready(None);
                };
                (lane, TraverseDirection::Forward)
            }
        };
        let (kind, speed) = match self.owner {
            Owner::Human(_) => (RoadUserKind::Pedestrian, None),
            Owner::Vehicle(id) => {
                let ent = &world.vehicles[id];
                let speed = (!is_dwelling(transit, id, ent))
                    .then(|| speed_observation(ent, lane))
                    .flatten();
                (vehicle_kind(ent.vehicle.kind), speed)
            }
        };
        Poll::Ready(Some(RoadUser {
            owner: self.owner.entity(),
            kind,
            lane: lane.id,
            direction,
            position: self.pos,
            speed,
        }))
    }
}

fn vehicle_kind(kind: VehicleKind) -> RoadUserKind {
    match kind {
        VehicleKind::Car => RoadUserKind::Car,
        VehicleKind::Truck => RoadUserKind::Truck,
        VehicleKind::Bus => RoadUserKind::Bus,
        VehicleKind::Tram => RoadUserKind::Tram,
    }
}

impl Simulation {
    fn request_traffic_road(&self, road: RoadID) {
        self.write::<TrafficObservation>()
            .movement
            .geometry_refresh
            .requests
            .insert(road);
    }

    pub fn road_index_complete_through(&self) -> Option<BoundaryStamp> {
        let stamp = self.info_view_stamp();
        let traffic = self.read::<TrafficObservation>();
        let latest = traffic.read_revision(self.world()).1;
        (self.info_observation_enabled()
            && latest
            && !traffic.retiring
            && traffic.poses.source == stamp.source_epoch
            && traffic.poses.world == stamp.map_identity)
            .then_some(traffic.poses.complete_through)
            .flatten()
    }

    /// A point writer can announce an out-of-band pose/eligibility change at
    /// the current source epoch. Normal storage edits already do this.
    pub fn note_info_pose(&self, notice: super::PoseNotice) {
        if notice.boundary.source_epoch != self.info_boundary().source_epoch {
            return;
        }
        match notice.owner {
            AnyEntity::VehicleID(id) => self.world().vehicles.poses.lock().unwrap().touch(id),
            AnyEntity::HumanID(id) => self.world().humans.poses.lock().unwrap().touch(id),
            _ => {}
        }
    }

    pub fn road_users(
        &self,
        road: RoadID,
        selection: ViewStamp,
        cursor: &mut RoadReadCursor,
        meter: &mut WorkMeter,
    ) -> ReadPage<RoadUser> {
        self.read_road(
            VisibleRoadPiece { road, bounds: None },
            selection,
            cursor,
            meter,
            Some,
            false,
        )
    }

    pub fn road_live_speed(
        &self,
        piece: VisibleRoadPiece,
        boundary: BoundaryStamp,
        cursor: &mut RoadReadCursor,
        meter: &mut WorkMeter,
    ) -> ReadPage<LiveRoadSpeed> {
        let stamp = self.info_view_stamp();
        if stamp.boundary() != boundary {
            cursor.query = None;
            return ReadPage::pending(stamp, None);
        }
        self.read_road(
            piece,
            stamp,
            cursor,
            meter,
            |row| {
                row.speed.map(|speed| LiveRoadSpeed {
                    lane: row.lane,
                    direction: row.direction,
                    position: row.position,
                    speed,
                })
            },
            true,
        )
    }

    fn read_road<T>(
        &self,
        piece: VisibleRoadPiece,
        ticket: ViewStamp,
        cursor: &mut RoadReadCursor,
        meter: &mut WorkMeter,
        output: impl Fn(RoadUser) -> Option<T>,
        speeds_only: bool,
    ) -> ReadPage<T> {
        let stamp = self.info_view_stamp();
        if !self.info_observation_enabled() {
            cursor.query = None;
            return ReadPage::pending(stamp, Some(UnavailableReason::Disabled));
        }
        let map = self.map();
        let Some(road) = map.get(piece.road) else {
            cursor.query = None;
            return ReadPage::pending(stamp, Some(UnavailableReason::InvalidKey));
        };
        let traffic = self.read::<TrafficObservation>();
        let index = &traffic.poses;
        let geometry = &traffic.movement.geometry;
        let clipped = piece.bounds.is_some();
        let published = geometry.roads.get(&road.id).map(Arc::as_ref);
        let full_geometry = published.and_then(|road| {
            Some(RoadReadGeometry::Full {
                revision: road.revision,
                bounds: road.line.get()?.bounds().flatten(),
            })
        });
        if !clipped
            && ticket == stamp
            && (full_geometry.is_none()
                || !traffic.movement.same_topology(stamp)
                || !traffic
                    .movement
                    .geometry_refresh
                    .ready(road.id, traffic.movement.revision))
        {
            drop(traffic);
            self.request_traffic_road(road.id);
            cursor.query = None;
            return ReadPage::pending(stamp, None);
        }
        if ticket != stamp
            || index.source != stamp.source_epoch
            || index.world != stamp.map_identity
            || traffic.retiring
        {
            cursor.query = None;
            return ReadPage::pending(stamp, None);
        }
        let (owner_revision, latest) = traffic.read_revision(self.world());
        let complete = latest && index.complete_through == Some(stamp.boundary());
        let parking_revision = map.parking.revision();
        if cursor.query.as_ref().is_none_or(|query| {
            // The global publication sequence also advances for offscreen
            // indexes. A real map edit still fences route-less lane lookup.
            query.stamp.world() != stamp.world()
                || query.stamp.boundary() != stamp.boundary()
                || query.stamp.topology_revision != stamp.topology_revision
                || query.road != piece.road
                || !query.geometry.matches(road, published)
                || query.index_revision != index.revision
                || query.owner_revision != owner_revision
                || query.parking_revision != parking_revision
                || query.speeds_only != speeds_only
                || query.piece.map(|b| (b.ll, b.ur)) != piece.bounds.map(|b| (b.ll, b.ur))
        }) {
            let geometry = match (clipped, full_geometry) {
                (true, _) => RoadReadGeometry::Clip(road.points.clone()),
                (false, Some(geometry)) => geometry,
                (false, None) => return ReadPage::pending(stamp, None),
            };
            cursor.query = Some(RoadQuery::new(
                stamp,
                index.revision,
                owner_revision,
                parking_revision,
                piece.road,
                piece.bounds,
                speeds_only,
                geometry,
            ));
        }
        let query = cursor.query.as_mut().unwrap();
        query.stamp = stamp;
        let prior_work = meter.work();
        let transit = self.read::<Transit>();
        let mut rows = Vec::new();
        let mut exhausted = false;
        loop {
            if let Some(row) = query.row {
                if let Some(out) = output(row) {
                    if !meter.spend(WorkKind::CopiedByte, std::mem::size_of::<T>() as u32) {
                        break;
                    }
                    rows.push(out);
                }
                query.counts.add(row.kind);
                query.row = None;
            }
            if let Some(probe) = &mut query.probe {
                match probe.finish(self.world(), &map, &transit, geometry, road, meter) {
                    Poll::Pending => break,
                    Poll::Ready(row) => {
                        query.row = row;
                        query.probe = None;
                        continue;
                    }
                }
            }
            match query.next_owner(&map, road, geometry, index, meter) {
                Poll::Pending => break,
                Poll::Ready(None) => {
                    exhausted = true;
                    break;
                }
                Poll::Ready(Some(owner)) => {
                    if query.visited_owners.insert(owner) {
                        query.probe = UserProbe::new(owner, self.world(), &map, query, road);
                    }
                }
            }
        }
        query.status = if exhausted && complete {
            ReadStatus::Ready
        } else {
            ReadStatus::Partial {
                reason: if complete {
                    PartialReason::WorkLimit
                } else {
                    PartialReason::MissingCoverage
                },
                scope: Resolution::Numeric,
            }
        };
        let cursor = (!exhausted).then_some(ReadCursor {
            stamp,
            position: CursorPosition::Key(query.lane_index as u64),
        });
        ReadPage {
            stamp,
            rows,
            cursor,
            status: query.status,
            work: meter.work().since(prior_work),
        }
    }
}

use super::history::{capture_credits, COMPLETED_MINUTES, LOGICAL_CHUNKS, TICKS_PER_MINUTE};
use super::{ChangeJournal, CommittedMovement, JournalRead, ObservedInterval, Work};
use crate::TrainID;

const QUEUE_BIN_METERS: f32 = 32.0;
const FIXED_SCALE: f64 = 1_000_000.0;
const JOURNAL_CAPACITY: usize = 16_384;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DirectedLane {
    pub lane: LaneID,
    pub direction: TraverseDirection,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DirectedRoad {
    pub road: RoadID,
    pub direction: TraverseDirection,
}

impl Ord for DirectedLane {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        (self.lane, self.direction as u8).cmp(&(other.lane, other.direction as u8))
    }
}

impl PartialOrd for DirectedLane {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for DirectedRoad {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        (self.road, self.direction as u8).cmp(&(other.road, other.direction as u8))
    }
}

impl PartialOrd for DirectedRoad {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

#[derive(Clone, Copy, Debug)]
pub struct LaneEntered {
    pub owner: AnyEntity,
    pub lane: DirectedLane,
    pub mode: RoadUserKind,
    pub tick: u64,
    pub substep: u32,
}

#[derive(Clone, Copy, Debug)]
pub struct RoadPassage {
    pub owner: AnyEntity,
    pub road: DirectedRoad,
    pub tick: u64,
    pub substep: u32,
}

#[derive(Clone, Copy, Debug)]
pub struct TrackMotion {
    pub train: TrainID,
    pub directed_traversal: Traversable,
    pub from: Vec3,
    pub to: Vec3,
    pub tick: u64,
    pub substep: u32,
}

#[derive(Clone, Copy, Debug)]
pub struct RoadMotion {
    pub accepted: CommittedMovement,
    pub departure: Option<DepartureMotion>,
    pub lane_entered: Option<LaneEntered>,
    pub road_passage: Option<RoadPassage>,
    /// Qualifies the corresponding empty event fields.
    pub contact_coverage: ContactCoverage,
}

/// Whether any contact evidence is missing for this accepted substep.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ContactCoverage {
    pub lane_entry_missing: bool,
    pub road_passage_missing: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PassengerRun {
    Bus {
        line: crate::map_dynamic::LineID,
        next_call: usize,
        leg_started: u64,
    },
    Rail {
        line: crate::map_dynamic::LineID,
        next_call: usize,
        slot: Option<u64>,
    },
}

/// The first accepted substep of this route installation. The accepted
/// event supplies the owning run vehicle and the first-motion sequence
/// (boundary and substep) within the observation source epoch.
#[derive(Clone, Copy, Debug)]
pub struct DepartureMotion {
    pub run: PassengerRun,
    pub accepted: CommittedMovement,
}

#[derive(Clone, Copy, Debug)]
pub enum MovementEvent {
    Road(RoadMotion),
    Track {
        accepted: CommittedMovement,
        motion: TrackMotion,
        departure: Option<DepartureMotion>,
        activation: Option<super::freight::RailActivation>,
    },
}

/// Totals can be pooled before taking ratios. All speed sums use units
/// of one millionth, including meters per second.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TrafficTotals {
    pub lane_entries: u64,
    pub road_passages: u64,
    pub presence_samples: u64,
    pub motion_samples: u64,
    pub stopped_samples: u64,
    pub effective_ratio_millionths: u128,
    pub posted_ratio_millionths: u128,
    pub speed_millionths: u128,
}

impl TrafficTotals {
    pub fn presence(self, covered_ticks: u64) -> Option<f64> {
        (covered_ticks != 0).then(|| {
            self.presence_samples as f64 * super::TRAFFIC_SHARD_TICKS as f64 / covered_ticks as f64
        })
    }

    pub fn stopped_share(self) -> Option<f64> {
        (self.motion_samples != 0).then(|| self.stopped_samples as f64 / self.motion_samples as f64)
    }

    fn observe(&mut self, speed: Option<SpeedObservation>) -> Option<()> {
        self.presence_samples += 1;
        if let Some(speed) = speed {
            let fixed = |v: f64| {
                let units = (v * FIXED_SCALE).round();
                (units < u128::MAX as f64).then_some(units as u128)
            };
            self.motion_samples += 1;
            self.stopped_samples += u64::from(speed.meters_per_second < 0.5);
            self.effective_ratio_millionths = self
                .effective_ratio_millionths
                .checked_add(fixed(speed.effective_ratio)?)?;
            self.posted_ratio_millionths = self
                .posted_ratio_millionths
                .checked_add(fixed(speed.posted_ratio)?)?;
            self.speed_millionths = self
                .speed_millionths
                .checked_add(fixed(speed.meters_per_second)?)?;
        }
        Some(())
    }

    pub fn checked_merge(self, other: Self) -> Option<Self> {
        Some(Self {
            lane_entries: self.lane_entries.checked_add(other.lane_entries)?,
            road_passages: self.road_passages.checked_add(other.road_passages)?,
            presence_samples: self.presence_samples.checked_add(other.presence_samples)?,
            motion_samples: self.motion_samples.checked_add(other.motion_samples)?,
            stopped_samples: self.stopped_samples.checked_add(other.stopped_samples)?,
            effective_ratio_millionths: self
                .effective_ratio_millionths
                .checked_add(other.effective_ratio_millionths)?,
            posted_ratio_millionths: self
                .posted_ratio_millionths
                .checked_add(other.posted_ratio_millionths)?,
            speed_millionths: self.speed_millionths.checked_add(other.speed_millionths)?,
        })
    }

    fn queued(self) -> bool {
        self.motion_samples >= 8
            && self.effective_ratio_millionths < u128::from(self.motion_samples) * 500_000
            && self.stopped_samples * 10 >= self.motion_samples * 3
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TrafficMinute {
    pub start_tick: u64,
    pub covered_ticks: u64,
    pub totals: TrafficTotals,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct QueueBin {
    pub lane: DirectedLane,
    pub from_meters: f32,
    pub to_meters: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum FlowKey {
    Road(DirectedRoad),
    Lane(DirectedLane),
    Bin(DirectedLane, u32),
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum CoverageGap {
    Contact(FlowKey),
    LaneSample(DirectedLane),
}

#[derive(Default)]
struct Coverage {
    ticks: u64,
}

type NumericKey = (u64, u64, FlowKey); // minute, geometry revision, series
type MotionOrder = (u64, u8, u64, u32); // elapsed tick, owner type, owner id, substep

// Keep up to a logical capture grant of item details in flight per feed.
// One delivery page always fits within the journal of a caught-up reader.
const DELIVERY_PER_STREAM: u32 = JOURNAL_CAPACITY as u32 / 3;
const MOVEMENT_WORK_PER_STREAM: u32 = LOGICAL_CHUNKS as u32 * capture_credits(Resolution::Numeric);
// Oversized revision comparisons advance before movement under their own grant.
// A long comparison can yield without spending the grant for following contacts.
const LARGE_ROAD_CAPTURE_WORK: u32 = MOVEMENT_WORK_PER_STREAM / 4;
const MOVEMENT_ITEM_CAPACITY: usize = MOVEMENT_WORK_PER_STREAM as usize;

struct MovementFeed<T> {
    pending: BTreeMap<MotionOrder, T>,
    journal: ChangeJournal<T>,
    overflow: bool,
}

impl<T> Default for MovementFeed<T> {
    fn default() -> Self {
        Self {
            pending: BTreeMap::new(),
            journal: ChangeJournal::new(JOURNAL_CAPACITY),
            overflow: false,
        }
    }
}

impl<T> MovementFeed<T> {
    fn capture(&mut self, order: MotionOrder, event: T) {
        if self.overflow {
            return;
        }
        if self.pending.len() == MOVEMENT_ITEM_CAPACITY {
            self.overflow = true;
        } else {
            self.pending.entry(order).or_insert(event);
        }
    }

    fn finish(&mut self, grant: u32) {
        if std::mem::take(&mut self.overflow) {
            self.pending.clear();
            self.journal.mark_gap();
            return;
        }
        for _ in 0..grant {
            let Some((_, event)) = self.pending.pop_first() else {
                break;
            };
            self.journal.publish(event);
        }
    }

    fn read_after(&self, sequence: u64) -> JournalRead<'_, T> {
        match self.journal.read_after(sequence) {
            JournalRead::Changes(ref rows)
                if (self.overflow || !self.pending.is_empty()) && rows.len() == 0 =>
            {
                JournalRead::Pending { through: sequence }
            }
            read => read,
        }
    }
}

#[derive(Clone, Copy)]
struct Contact {
    lane: DirectedLane,
    road: DirectedRoad,
    revision: u64,
    on_turn: bool,
}

#[derive(Default)]
struct ContactState {
    last: Option<Contact>,
    to: Option<Vec3>,
    armed: bool,
    end_inside: bool,
    uncertain: bool,
}

#[derive(Default)]
struct LaneContactProbe {
    from: LaneProjection,
    to: LaneProjection,
    sweep: BoundedLineWalk,
    near_start: Option<bool>,
    near_end: Option<bool>,
}

impl LaneContactProbe {
    fn reset(&mut self, start_inside: bool) {
        self.from.reset_distance();
        self.to.reset_distance();
        self.sweep.reset();
        self.near_start = start_inside.then_some(true);
        self.near_end = None;
    }

    fn finish(
        &mut self,
        lane: &LaneGeometry,
        event: CommittedMovement,
        meter: &mut WorkMeter,
    ) -> Poll<(bool, bool, bool)> {
        let radius = lane.kind.width() * 0.5;
        let radius_sq = radius * radius;
        if self.near_start.is_none() {
            let Poll::Ready(distance) = self.from.finish_distance(&lane.points, event.from, meter)
            else {
                return Poll::Pending;
            };
            self.near_start = Some(distance <= radius_sq);
        }
        if self.near_end.is_none() {
            let Poll::Ready(distance) = self.to.finish_distance(&lane.points, event.to, meter)
            else {
                return Poll::Pending;
            };
            self.near_end = Some(distance <= radius_sq);
        }
        let start = self.near_start.unwrap();
        let end = self.near_end.unwrap();
        if start || end {
            return Poll::Ready((true, start, end));
        }
        let motion = Segment3::new(event.from, event.to);
        let reach = segment_bounds(motion).expand(radius);
        loop {
            match self.sweep.next(&lane.points, meter, |bounds| {
                bounds.intersects(&reach).then_some(0.0)
            }) {
                Poll::Pending => return Poll::Pending,
                Poll::Ready(None) => return Poll::Ready((false, false, false)),
                Poll::Ready(Some(index)) => {
                    if crate::map_dynamic::movement_crosses_lane_segment(
                        motion,
                        line_segment(&lane.points, index),
                        radius_sq,
                    ) {
                        return Poll::Ready((true, false, false));
                    }
                }
            }
        }
    }
}

struct RoadWork {
    mode: RoadUserKind,
    accepted: CommittedMovement,
    run: Option<PassengerRun>,
    reset: Option<bool>,
}

struct SampleWork {
    lane: Arc<LaneGeometry>,
    key: NumericKey,
    pos: Vec3,
    projection: LaneProjection,
    speed: Option<SpeedObservation>,
    reserved: bool,
    count_queue: bool,
}

struct NearestSample {
    geometry: Arc<TrafficGeometry>,
    spatial: SharedGeometry<SpatialMap>,
    network: TrafficNetwork,
    version: (u64, u64),
    nearest: NearestDriving,
    selected: Option<(LaneID, Arc<LaneGeometry>)>,
    comparison: CaptureComparison,
    minute: u64,
    pos: Vec3,
    speed: Option<VehicleSpeedSample>,
}

impl NearestSample {
    fn finish(&mut self, meter: &mut WorkMeter) -> Poll<Option<(LaneID, Arc<LaneGeometry>)>> {
        if self.selected.is_none() {
            self.selected = match self.nearest.finish(
                &self.spatial,
                &self.geometry,
                self.network.stores(),
                self.version,
                self.pos,
                meter,
            ) {
                Poll::Pending => return Poll::Pending,
                Poll::Ready(None) => return Poll::Ready(None),
                Poll::Ready(Some((id, _, captured))) => Some((id, captured)),
            };
        }
        let (id, captured) = self.selected.as_ref().unwrap();
        // Refresh can retain an older revision for a value-equal replacement.
        // Compare with the acceptance snapshot, even if maintenance has advanced.
        let raw = self.network.stores().1.get(*id).unwrap();
        let old = self
            .geometry
            .lanes
            .get(id)
            .filter(|old| old.matches(raw, captured.along_road));
        self.comparison
            .finish(old.map(|old| &old.points), &raw.points, meter)
            .map(|keep| Some((*id, if keep { old.unwrap() } else { captured }.clone())))
    }
}

impl SampleWork {
    fn new(
        minute: u64,
        directed: DirectedLane,
        lane: Arc<LaneGeometry>,
        pos: Vec3,
        speed: Option<SpeedObservation>,
        reserved: bool,
        count_queue: bool,
    ) -> Self {
        Self {
            key: (minute, lane.revision, FlowKey::Lane(directed)),
            lane,
            pos,
            projection: LaneProjection::default(),
            speed,
            reserved,
            count_queue,
        }
    }
}

struct MovementCapture {
    capture: Option<RoadCapture>,
    remaining: usize,
    large: bool,
}

impl MovementCapture {
    fn new(map: &Map, road: &Road) -> Self {
        let points: usize = road
            .lanes_iter()
            .map(|(lane, _)| map.get(lane).unwrap().points.len() + 1)
            .sum();
        let remaining = 1 + road.points.len() + points;
        Self {
            capture: None,
            remaining,
            large: remaining
                > (MOVEMENT_WORK_PER_STREAM - capture_credits(Resolution::Numeric)) as usize,
        }
    }

    fn finish(
        &mut self,
        map: &Map,
        road: &Road,
        geometry: &mut Arc<TrafficGeometry>,
        refresh: &mut GeometryRefresh,
        (tick, revision): (u64, u64),
        meter: &mut WorkMeter,
    ) -> bool {
        let spent = if refresh.captured.get(&road.id) == Some(&revision) {
            // Indexing may finish while the comparison is suspended. Consume
            // only the unpaid part of the same proof.
            let spent = self
                .remaining
                .min(meter.remaining(WorkKind::Projection) as usize);
            meter.spend(WorkKind::Projection, spent as u32);
            self.capture = None;
            spent
        } else {
            let before = meter.work();
            let capture = self.capture.get_or_insert_with(RoadCapture::default);
            if capture
                .finish(
                    road,
                    map,
                    Arc::make_mut(geometry),
                    &mut refresh.lane_keys,
                    tick,
                    revision,
                    meter,
                )
                .is_ready()
            {
                refresh.captured.insert(road.id, revision);
                self.capture = None;
            }
            meter.work().since(before).count(WorkKind::Projection) as usize
        };
        self.remaining -= spent;
        self.remaining == 0
    }
}

pub(crate) struct MovementObservation {
    stamp: Option<ViewStamp>,
    valid_from: u64,
    revision: u64,
    geometry_tick: u64,
    geometry_refresh: GeometryRefresh,
    movement_captures: BTreeMap<RoadID, MovementCapture>,
    large_captures: VecDeque<RoadID>,
    producer_work: WorkMeter,
    finished: Option<u64>,
    geometry: Arc<TrafficGeometry>,
    contacts: BTreeMap<Owner, ContactState>,
    contact_probe: LaneContactProbe,
    resets: BTreeMap<Owner, bool>,
    events: MovementFeed<MovementEvent>,
    freight: MovementFeed<MovementEvent>,
    departures: MovementFeed<DepartureMotion>,
    tracks: MovementFeed<TrackMotion>,
    coverage: BTreeMap<u64, Coverage>,
    incomplete: BTreeSet<NumericKey>,
    coverage_gaps: BTreeSet<(u64, CoverageGap)>,
    unsettled: BTreeMap<NumericKey, u64>,
    rows: BTreeMap<NumericKey, TrafficTotals>,
    samples: VecDeque<SampleWork>,
    nearest_work: WorkMeter,
    nearest_pending: VecDeque<NearestSample>,
    unattributed: BTreeMap<u64, u64>,
}

impl Default for MovementObservation {
    fn default() -> Self {
        Self {
            stamp: None,
            valid_from: 0,
            revision: 0,
            geometry_tick: 0,
            geometry_refresh: GeometryRefresh::default(),
            movement_captures: BTreeMap::new(),
            large_captures: VecDeque::new(),
            producer_work: WorkMeter::new(Work::uniform(MOVEMENT_WORK_PER_STREAM)),
            finished: None,
            geometry: Default::default(),
            contacts: BTreeMap::new(),
            contact_probe: LaneContactProbe::default(),
            resets: BTreeMap::new(),
            events: Default::default(),
            freight: Default::default(),
            departures: Default::default(),
            tracks: Default::default(),
            coverage: BTreeMap::new(),
            incomplete: BTreeSet::new(),
            coverage_gaps: BTreeSet::new(),
            unsettled: BTreeMap::new(),
            rows: BTreeMap::new(),
            samples: Default::default(),
            nearest_work: WorkMeter::new(Work::uniform(MOVEMENT_WORK_PER_STREAM)),
            nearest_pending: Default::default(),
            unattributed: BTreeMap::new(),
        }
    }
}

impl MovementObservation {
    fn sync(&mut self, stamp: ViewStamp) -> bool {
        let same_source = self.same_source(stamp);
        let changed = !self.same_topology(stamp);
        if !same_source {
            let requests = std::mem::take(&mut self.geometry_refresh.requests);
            *self = Self {
                valid_from: stamp.elapsed_tick,
                geometry_refresh: GeometryRefresh {
                    requests,
                    ..GeometryRefresh::default()
                },
                ..Self::default()
            };
        }
        if changed {
            self.revision += 1;
            self.geometry_tick =
                stamp.elapsed_tick + u64::from(self.finished == Some(stamp.elapsed_tick));
            self.geometry_refresh.restart();
            self.movement_captures.clear();
            self.large_captures.clear();
        }
        self.stamp = Some(stamp);
        changed
    }

    fn maintain_geometry(&mut self, map: &Map, stamp: ViewStamp, meter: &mut WorkMeter) -> bool {
        let changed = self.sync(stamp);
        self.geometry_refresh.maintain(
            map,
            Arc::make_mut(&mut self.geometry),
            self.geometry_tick,
            self.revision,
            meter,
        ) || changed
    }

    fn geometry_key_ready(&self, road: RoadID) -> bool {
        self.geometry_refresh.captured.get(&road) == Some(&self.revision)
    }

    fn capture_geometry(&mut self, map: &Map, id: RoadID) -> bool {
        let Some(road) = map.get(id) else {
            return false;
        };
        let capture = self.movement_captures.entry(id).or_insert_with(|| {
            let capture = MovementCapture::new(map, road);
            if capture.large {
                self.large_captures.push_back(id);
            }
            capture
        });
        if capture.remaining == 0 {
            return true;
        }
        !capture.large
            && capture.finish(
                map,
                road,
                &mut self.geometry,
                &mut self.geometry_refresh,
                (self.geometry_tick, self.revision),
                &mut self.producer_work,
            )
    }

    fn finish_large_captures(&mut self, map: &Map) {
        let mut meter = WorkMeter::new(Work::uniform(LARGE_ROAD_CAPTURE_WORK));
        for _ in 0..self.large_captures.len() {
            if meter.remaining(WorkKind::Projection) == 0 {
                break;
            }
            let id = self.large_captures.pop_front().unwrap();
            let finished = self.movement_captures.get_mut(&id).unwrap().finish(
                map,
                map.get(id).unwrap(),
                &mut self.geometry,
                &mut self.geometry_refresh,
                (self.geometry_tick, self.revision),
                &mut meter,
            );
            if !finished {
                self.large_captures.push_back(id);
            }
        }
    }

    pub(crate) fn begin(&mut self, map: &Map, stamp: ViewStamp) -> bool {
        if self.same_source(stamp) && self.finished == Some(stamp.elapsed_tick) {
            return false;
        }
        self.sync(stamp);
        // Reserve the same share of the tick grant even if indexing finishes early.
        let indexing = capture_credits(Resolution::Numeric);
        self.geometry_refresh.maintain(
            map,
            Arc::make_mut(&mut self.geometry),
            self.geometry_tick,
            self.revision,
            &mut WorkMeter::new(Work::uniform(indexing)),
        );
        self.producer_work = WorkMeter::new(Work::uniform(MOVEMENT_WORK_PER_STREAM));
        self.producer_work.spend(WorkKind::Projection, indexing);
        self.finish_large_captures(map);
        self.nearest_work = WorkMeter::new(Work::uniform(MOVEMENT_WORK_PER_STREAM));
        self.finished != Some(stamp.elapsed_tick)
    }

    pub(crate) fn finish(&mut self) {
        let tick = self.stamp.unwrap().elapsed_tick;
        self.finished = Some(tick);
        let minute = tick / TICKS_PER_MINUTE;
        let cutoff = minute.saturating_sub(COMPLETED_MINUTES);
        self.coverage.retain(|number, _| *number >= cutoff);
        self.coverage.entry(minute).or_default().ticks += 1;

        self.events.finish(3 * DELIVERY_PER_STREAM);
        self.freight.finish(2 * DELIVERY_PER_STREAM);
        self.departures.finish(DELIVERY_PER_STREAM);
        self.tracks.finish(DELIVERY_PER_STREAM);
        self.finish_nearest(cutoff);
        self.finish_samples();

        // Sparse numeric storage is ordered by expiry, including affected
        // revisions whose keys have since disappeared.
        for _ in 0..MOVEMENT_WORK_PER_STREAM {
            if self
                .rows
                .first_key_value()
                .is_some_and(|(key, _)| key.0 < cutoff)
            {
                self.rows.pop_first();
            } else {
                break;
            }
        }
        for _ in 0..MOVEMENT_WORK_PER_STREAM {
            if self.incomplete.first().is_some_and(|key| key.0 < cutoff) {
                self.incomplete.pop_first();
            } else {
                break;
            }
        }
        for _ in 0..MOVEMENT_WORK_PER_STREAM {
            if self.coverage_gaps.first().is_some_and(|key| key.0 < cutoff) {
                self.coverage_gaps.pop_first();
            } else {
                break;
            }
        }
    }

    fn merge(&mut self, key: NumericKey, value: TrafficTotals) {
        let minute = self.stamp.unwrap().elapsed_tick / TICKS_PER_MINUTE;
        if key.0 < minute.saturating_sub(COMPLETED_MINUTES) {
            return;
        }
        let total = self.rows.entry(key).or_default();
        if let Some(merged) = total.checked_merge(value) {
            *total = merged;
        } else {
            self.incomplete.insert(key);
        }
    }

    fn hold(&mut self, key: NumericKey) {
        *self.unsettled.entry(key).or_default() += 1;
    }

    fn settle(&mut self, key: NumericKey) {
        let mut entry = match self.unsettled.entry(key) {
            std::collections::btree_map::Entry::Occupied(entry) => entry,
            _ => unreachable!("pending series requires a capture record"),
        };
        *entry.get_mut() -= 1;
        if *entry.get() == 0 {
            entry.remove();
        }
    }

    pub(crate) fn arm_unpark(&mut self, id: VehicleID) {
        self.resets.insert(Owner::Vehicle(id), true);
    }

    pub(crate) fn reset_route(&mut self, entity: AnyEntity) {
        if let Some(owner) = Owner::from_entity(entity) {
            self.resets.entry(owner).or_insert(false);
        }
    }

    fn retire(&mut self, owner: Owner, world: &World) {
        let pose = owner.pose(world);
        if pose.is_none_or(|pose| pose.traversal.is_none() || pose.parking.is_some()) {
            self.contacts.remove(&owner);
        }
        if !owner.exists(world) {
            self.resets.remove(&owner);
        }
    }

    pub(crate) fn road_motion(
        &mut self,
        map: &Map,
        entity: AnyEntity,
        mode: RoadUserKind,
        traversal: Option<Traversable>,
        from: Vec3,
        to: Vec3,
        substep: u32,
        run: Option<PassengerRun>,
    ) {
        if from == to || !from.is_finite() || !to.is_finite() {
            return;
        }
        let Some(owner) = Owner::from_entity(entity) else {
            return;
        };
        let stamp = self.stamp.unwrap();
        let accepted = CommittedMovement {
            boundary: stamp.boundary(),
            owner: entity,
            traversal,
            substep,
            from,
            to,
            freight_departed: false,
        };
        let order = motion_order(accepted);
        if let Some(run) = run {
            self.departures
                .capture(order, DepartureMotion { run, accepted });
        }
        let contact_lane = traversal.map(|traversal| match traversal.kind {
            TraverseKind::Lane(lane) => lane,
            TraverseKind::Turn(turn) => {
                if traversal.dir == TraverseDirection::Forward {
                    turn.src
                } else {
                    turn.dst
                }
            }
        });
        let previous_lane = self
            .contacts
            .get(&owner)
            .and_then(|state| state.last)
            .map(|contact| contact.lane.lane);
        let contact_lane = contact_lane.and_then(|id| map.get(id));
        let current_ready = contact_lane.is_none_or(|lane| self.capture_geometry(map, lane.parent));
        let previous_ready = previous_lane.and_then(|id| map.get(id)).is_none_or(|lane| {
            if contact_lane.is_some_and(|current| current.parent == lane.parent) {
                current_ready
            } else {
                self.capture_geometry(map, lane.parent)
            }
        });
        // Fold contact in producer order even when item delivery is full.
        let work = RoadWork {
            mode,
            accepted,
            run,
            reset: self.resets.remove(&owner),
        };
        let state = self.contacts.entry(owner).or_default();
        let event = work.finish(
            map,
            &self.geometry,
            state,
            &mut self.contact_probe,
            (current_ready, previous_ready),
            &mut self.producer_work,
        );
        let minute = stamp.elapsed_tick / TICKS_PER_MINUTE;
        if let Some(entry) = event.lane_entered {
            let revision = self.geometry.lanes[&entry.lane.lane].revision;
            self.merge(
                (minute, revision, FlowKey::Lane(entry.lane)),
                TrafficTotals {
                    lane_entries: 1,
                    ..TrafficTotals::default()
                },
            );
        }
        if let Some(passage) = event.road_passage {
            let revision = self.geometry.roads[&passage.road.road].revision;
            self.merge(
                (minute, revision, FlowKey::Road(passage.road)),
                TrafficTotals {
                    road_passages: 1,
                    ..TrafficTotals::default()
                },
            );
        }
        let coverage = event.contact_coverage;
        if coverage.lane_entry_missing || coverage.road_passage_missing {
            if let Some(lane) = contact_lane.filter(|lane| permits(mode, lane.kind)) {
                let direction = traversal.unwrap().dir;
                if coverage.lane_entry_missing {
                    let key = FlowKey::Lane(DirectedLane {
                        lane: lane.id,
                        direction,
                    });
                    self.coverage_gaps
                        .insert((minute, CoverageGap::Contact(key)));
                }
                if coverage.road_passage_missing {
                    let along = lane.src == map.get(lane.parent).unwrap().src;
                    let key = FlowKey::Road(directed_road(lane.parent, along, direction));
                    self.coverage_gaps
                        .insert((minute, CoverageGap::Contact(key)));
                }
            }
        }
        let event = MovementEvent::Road(event);
        self.events.capture(order, event);
        if mode == RoadUserKind::Truck {
            self.freight.capture(order, event);
        }
    }

    pub(crate) fn track_motion(
        &mut self,
        train: TrainID,
        traversal: Traversable,
        from: Vec3,
        to: Vec3,
        substep: u32,
        activation: Option<super::freight::RailActivation>,
        run: Option<PassengerRun>,
    ) {
        let boundary = self.stamp.unwrap().boundary();
        let motion = TrackMotion {
            train,
            directed_traversal: traversal,
            from,
            to,
            tick: boundary.elapsed_tick,
            substep,
        };
        let accepted = CommittedMovement {
            boundary,
            owner: train.into(),
            traversal: Some(traversal),
            substep,
            from,
            to,
            freight_departed: activation.is_some(),
        };
        let order = motion_order(accepted);
        let departure = run.map(|run| DepartureMotion { run, accepted });
        if let Some(departure) = departure {
            self.departures.capture(order, departure);
        }
        let event = MovementEvent::Track {
            accepted,
            motion,
            departure,
            activation,
        };
        self.events.capture(order, event);
        self.freight.capture(order, event);
        self.tracks.capture(order, motion);
    }

    pub(crate) fn sample_vehicle(
        &mut self,
        map: &Map,
        transit: &Transit,
        vehicle: VehicleID,
        ent: &VehicleEnt,
    ) {
        let tick = self.stamp.unwrap().elapsed_tick;
        if !in_shard(vehicle, tick) {
            return;
        }
        let Some(pose) = vehicle_pose(ent) else {
            return;
        };
        let pos = ent.trans.pos;
        let speed = (!is_dwelling(transit, vehicle, ent))
            .then(|| VehicleSpeedSample::capture(ent))
            .flatten();
        let (id, dir) = if let Some(spot) = pose.parking {
            let Some(lane) = map.parking_to_drive(spot) else {
                return;
            };
            (lane, TraverseDirection::Forward)
        } else if let Some(traversal) = pose.traversal {
            let TraverseKind::Lane(lane) = traversal.kind else {
                return;
            };
            (lane, traversal.dir)
        } else {
            let Some(mut nearest) = NearestDriving::new(pos) else {
                return;
            };
            let version = (self.geometry_tick, self.revision);
            match nearest.finish(
                map.spatial_map(),
                &self.geometry,
                (map.roads(), map.lanes()),
                version,
                pos,
                &mut self.nearest_work,
            ) {
                Poll::Pending => {
                    let minute = tick / TICKS_PER_MINUTE;
                    *self.unattributed.entry(minute).or_default() += 1;
                    self.nearest_pending.push_back(NearestSample {
                        geometry: self.geometry.clone(),
                        spatial: map.spatial_map.clone(),
                        network: map.traffic_network(),
                        version,
                        nearest,
                        selected: None,
                        comparison: CaptureComparison::default(),
                        minute,
                        pos,
                        speed,
                    });
                    return;
                }
                Poll::Ready(None) => return,
                Poll::Ready(Some((id, _, _))) => (id, TraverseDirection::Forward),
            }
        };
        let Some(lane) = map
            .get(id)
            .filter(|lane| matches!(lane.kind, LaneKind::Driving | LaneKind::Bus))
        else {
            return;
        };
        if !self.capture_geometry(map, lane.parent) {
            let lane = DirectedLane {
                lane: id,
                direction: dir,
            };
            self.coverage_gaps
                .insert((tick / TICKS_PER_MINUTE, CoverageGap::LaneSample(lane)));
            return;
        }
        let speed = speed.and_then(|sample| sample.at_limit(lane.speed_limit));
        self.capture_sample(id, dir, pos, speed, pose.parking.is_some(), true);
    }

    pub(crate) fn sample_human(&mut self, map: &Map, id: HumanID, human: &HumanEnt) {
        if !in_shard(id, self.stamp.unwrap().elapsed_tick) {
            return;
        }
        let Some(OwnerPose {
            traversal: Some(traversal),
            ..
        }) = human_pose(human)
        else {
            return;
        };
        let TraverseKind::Lane(lane) = traversal.kind else {
            return;
        };
        if map
            .get(lane)
            .is_some_and(|lane| lane.kind == LaneKind::Walking)
        {
            if self.capture_geometry(map, map.get(lane).unwrap().parent) {
                self.capture_sample(lane, traversal.dir, human.trans.pos, None, false, false);
            } else {
                let minute = self.stamp.unwrap().elapsed_tick / TICKS_PER_MINUTE;
                let lane = DirectedLane {
                    lane,
                    direction: traversal.dir,
                };
                self.coverage_gaps
                    .insert((minute, CoverageGap::LaneSample(lane)));
            }
        }
    }

    fn capture_sample(
        &mut self,
        id: LaneID,
        direction: TraverseDirection,
        pos: Vec3,
        speed: Option<SpeedObservation>,
        reserved: bool,
        count_queue: bool,
    ) {
        let Some(lane) = self.geometry.lanes.get(&id).cloned() else {
            return;
        };
        let minute = self.stamp.unwrap().elapsed_tick / TICKS_PER_MINUTE;
        self.enqueue_sample(SampleWork::new(
            minute,
            DirectedLane {
                lane: id,
                direction,
            },
            lane,
            pos,
            speed,
            reserved,
            count_queue,
        ));
    }

    fn enqueue_sample(&mut self, sample: SampleWork) {
        self.hold(sample.key);
        self.samples.push_back(sample);
    }

    fn finish_nearest(&mut self, cutoff: u64) {
        let mut meter = WorkMeter::new(Work::uniform(MOVEMENT_WORK_PER_STREAM));
        for _ in 0..MOVEMENT_WORK_PER_STREAM {
            let Some(sample) = self.nearest_pending.front_mut() else {
                break;
            };
            let lane = if sample.minute < cutoff {
                None
            } else {
                let Poll::Ready(lane) = sample.finish(&mut meter) else {
                    break;
                };
                lane
            };
            let sample = self.nearest_pending.pop_front().unwrap();
            let entry = self.unattributed.get_mut(&sample.minute).unwrap();
            *entry -= 1;
            if *entry == 0 {
                self.unattributed.remove(&sample.minute);
            }
            if let Some((id, lane)) = lane {
                let speed = sample
                    .speed
                    .and_then(|speed| speed.at_limit(lane.speed_limit));
                self.enqueue_sample(SampleWork::new(
                    sample.minute,
                    DirectedLane {
                        lane: id,
                        direction: TraverseDirection::Forward,
                    },
                    lane,
                    sample.pos,
                    speed,
                    false,
                    true,
                ));
            }
        }
    }

    fn finish_samples(&mut self) {
        let mut projections = MOVEMENT_WORK_PER_STREAM;
        for _ in 0..self.samples.len().min(MOVEMENT_WORK_PER_STREAM as usize) {
            if projections == 0 {
                break;
            }
            let mut sample = self.samples.pop_front().unwrap();
            let quantum = projections.min(capture_credits(Resolution::Numeric));
            let mut meter = WorkMeter::new(Work::uniform(quantum));
            let result = sample
                .projection
                .finish(&sample.lane, sample.pos, &mut meter);
            projections -= meter.work().count(WorkKind::Projection);
            let Poll::Ready((distance, offset)) = result else {
                self.samples.push_back(sample);
                continue;
            };
            self.settle(sample.key);
            let within = distance <= (sample.lane.kind.width() * 0.5).powi(2);
            if !within && !sample.reserved {
                continue;
            }
            let mut value = TrafficTotals::default();
            if value.observe(sample.speed).is_none() {
                self.incomplete.insert(sample.key);
                continue;
            }
            self.merge(sample.key, value);
            if sample.count_queue && within {
                let FlowKey::Lane(directed) = sample.key.2 else {
                    unreachable!()
                };
                let length = sample.lane.length;
                let offset = if directed.direction == TraverseDirection::Forward {
                    offset
                } else {
                    length - offset
                };
                let bin = queue_bin_index(length, offset);
                self.merge(
                    (sample.key.0, sample.key.1, FlowKey::Bin(directed, bin)),
                    value,
                );
            }
        }
    }

    fn numeric_ready(&self, key: NumericKey) -> bool {
        !self.incomplete.contains(&key)
            && !self.unsettled.contains_key(&key)
            && !self
                .coverage_gaps
                .contains(&(key.0, CoverageGap::Contact(key.2)))
            && match key.2 {
                FlowKey::Road(_) => true,
                FlowKey::Lane(lane) | FlowKey::Bin(lane, _) => !self
                    .coverage_gaps
                    .contains(&(key.0, CoverageGap::LaneSample(lane))),
            }
    }

    fn minute(&self, stamp: ViewStamp, key: FlowKey, minute: u64) -> Option<TrafficMinute> {
        let current = stamp.elapsed_tick / TICKS_PER_MINUTE;
        let (valid_from, revision) = self.geometry.key_version(key)?;
        if minute >= current
            || minute < current.saturating_sub(COMPLETED_MINUTES)
            || minute < self.valid_from.max(valid_from).div_ceil(TICKS_PER_MINUTE)
        {
            return None;
        }
        let coverage = self.coverage.get(&minute)?;
        if coverage.ticks != TICKS_PER_MINUTE
            || (!matches!(key, FlowKey::Road(_)) && self.unattributed.contains_key(&minute))
        {
            return None;
        }
        let numeric = (minute, revision, key);
        if !self.numeric_ready(numeric) {
            return None;
        }
        let totals = self.rows.get(&numeric).copied().unwrap_or_default();
        Some(TrafficMinute {
            start_tick: minute * TICKS_PER_MINUTE,
            covered_ticks: coverage.ticks,
            totals,
        })
    }
}

fn motion_order(event: CommittedMovement) -> MotionOrder {
    let (kind, id) = match event.owner {
        AnyEntity::VehicleID(id) => (0, id.data()),
        AnyEntity::HumanID(id) => (1, id.data()),
        AnyEntity::TrainID(id) => (2, id.data()),
        _ => unreachable!("only actors with itineraries produce movement"),
    };
    (
        event.boundary.elapsed_tick,
        kind,
        id.as_ffi(),
        event.substep,
    )
}

fn permits(mode: RoadUserKind, kind: LaneKind) -> bool {
    match mode {
        RoadUserKind::Pedestrian => kind == LaneKind::Walking,
        // INT-B: tram users only ever travel on tram lanes.
        RoadUserKind::Tram => kind == LaneKind::Tram,
        _ => matches!(kind, LaneKind::Driving | LaneKind::Bus),
    }
}

fn directed_road(road: RoadID, along_road: bool, direction: TraverseDirection) -> DirectedRoad {
    let forward = along_road == (direction == TraverseDirection::Forward);
    DirectedRoad {
        road,
        direction: if forward {
            TraverseDirection::Forward
        } else {
            TraverseDirection::Backward
        },
    }
}

impl LaneGeometry {
    fn new(lane: &crate::map::Lane, along_road: bool, valid_from: u64, revision: u64) -> Self {
        Self {
            points: lane.points.clone(),
            line: OnceLock::new(),
            length: lane.points.length(),
            kind: lane.kind,
            speed_limit: lane.speed_limit,
            src: lane.src,
            dst: lane.dst,
            parent: lane.parent,
            along_road,
            valid_from,
            revision,
        }
    }

    fn matches(&self, lane: &crate::map::Lane, along_road: bool) -> bool {
        self.src == lane.src
            && self.dst == lane.dst
            && self.parent == lane.parent
            && self.along_road == along_road
            && self.kind == lane.kind
            && self.speed_limit == lane.speed_limit
            && self.length == lane.points.length()
    }

    fn road(&self, direction: TraverseDirection) -> DirectedRoad {
        directed_road(self.parent, self.along_road, direction)
    }

    fn contact(&self, id: LaneID, direction: TraverseDirection, on_turn: bool) -> Contact {
        Contact {
            lane: DirectedLane {
                lane: id,
                direction,
            },
            road: self.road(direction),
            revision: self.revision,
            on_turn,
        }
    }
}

impl RoadWork {
    fn finish(
        self,
        map: &Map,
        geometry: &TrafficGeometry,
        state: &mut ContactState,
        probe: &mut LaneContactProbe,
        (current_ready, previous_ready): (bool, bool),
        meter: &mut WorkMeter,
    ) -> RoadMotion {
        let accepted = self.accepted;
        let mut event = RoadMotion {
            accepted,
            departure: self.run.map(|run| DepartureMotion { run, accepted }),
            lane_entered: None,
            road_passage: None,
            contact_coverage: ContactCoverage::default(),
        };
        let continuous = state.to.is_none_or(|to| to == accepted.from);
        let uncertain = self.reset.is_none() && (state.uncertain || !previous_ready);
        let previous = state.last.filter(|previous| {
            self.reset.is_none()
                && !uncertain
                && map.get(previous.lane.lane).is_some()
                && geometry
                    .lanes
                    .get(&previous.lane.lane)
                    .is_some_and(|lane| lane.revision == previous.revision)
        });
        let armed = self.reset.unwrap_or(state.armed);
        let mut next = ContactState {
            last: previous,
            to: Some(accepted.to),
            armed,
            end_inside: false,
            uncertain,
        };
        let coverage = &mut event.contact_coverage;
        let Some(traversal) = accepted.traversal else {
            if !continuous {
                next.last = None;
            }
            *state = next;
            return event;
        };
        let id = match traversal.kind {
            TraverseKind::Lane(id) => id,
            TraverseKind::Turn(turn) => {
                let origin = if traversal.dir == TraverseDirection::Forward {
                    turn.src
                } else {
                    turn.dst
                };
                next.last = previous
                    .map(|previous| Contact {
                        on_turn: true,
                        ..previous
                    })
                    .or_else(|| {
                        if !current_ready || uncertain {
                            return None;
                        }
                        let lane = geometry.lanes.get(&origin)?;
                        let direction = if lane.dst == turn.parent {
                            TraverseDirection::Forward
                        } else {
                            TraverseDirection::Backward
                        };
                        Some(lane.contact(origin, direction, true))
                    });
                next.uncertain |= previous.is_none() && !current_ready;
                *state = next;
                return event;
            }
        };
        if !current_ready {
            next.last = None;
            next.uncertain = true;
            *state = next;
            let missing = map
                .get(id)
                .is_some_and(|lane| permits(self.mode, lane.kind));
            coverage.lane_entry_missing = missing;
            coverage.road_passage_missing = missing;
            return event;
        }
        let Some(lane) = geometry
            .lanes
            .get(&id)
            .filter(|lane| permits(self.mode, lane.kind))
        else {
            next.last = None;
            *state = next;
            return event;
        };
        let contact = lane.contact(id, traversal.dir, false);
        let known_start = continuous
            && previous
                .is_some_and(|last| last.lane == contact.lane && !last.on_turn && state.end_inside);
        let proof = if lane.points.len() <= 2 {
            // One segment visit supplies both endpoint tests and the sweep.
            if !meter.spend(WorkKind::Projection, 1) {
                Poll::Pending
            } else {
                let segment = line_segment(&lane.points, 0);
                let radius_sq = (lane.kind.width() * 0.5).powi(2);
                let start = known_start
                    || segment.project(accepted.from).distance2(accepted.from) <= radius_sq;
                let end = segment.project(accepted.to).distance2(accepted.to) <= radius_sq;
                let reached = start
                    || end
                    || crate::map_dynamic::movement_crosses_lane_segment(
                        Segment3::new(accepted.from, accepted.to),
                        segment,
                        radius_sq,
                    );
                Poll::Ready((reached, start, end))
            }
        } else {
            probe.reset(known_start);
            probe.finish(lane, accepted, meter)
        };
        let Poll::Ready((reached, start_inside, end_inside)) = proof else {
            // A continuous substep from a proved contact cannot enter that
            // lane again. A continuous lane change on the same road cannot
            // add a passage, even when its lane entry is unknown.
            coverage.lane_entry_missing = !known_start;
            coverage.road_passage_missing = !known_start
                && !previous.is_some_and(|last| {
                    continuous
                        && last.road == contact.road
                        && (!last.on_turn || last.lane != contact.lane)
                });
            next.last = None;
            next.armed &= !known_start;
            next.uncertain = true;
            *state = next;
            return event;
        };
        let previous = previous.filter(|previous| {
            continuous || start_inside || previous.lane != contact.lane || previous.on_turn
        });
        next.last = end_inside.then_some(contact);
        next.end_inside = end_inside;
        if reached {
            next.armed = false;
        }
        next.uncertain = uncertain && !reached && armed;
        *state = next;
        if reached && uncertain {
            coverage.lane_entry_missing = start_inside;
            coverage.road_passage_missing = true;
        }
        let was_same = previous.is_some_and(|previous| {
            previous.lane == contact.lane && !previous.on_turn && start_inside
        });
        let seed = previous.is_none() && !armed && start_inside;
        if reached && !coverage.lane_entry_missing && !was_same && !seed {
            let tick = accepted.boundary.elapsed_tick;
            let substep = accepted.substep;
            event.lane_entered = Some(LaneEntered {
                owner: accepted.owner,
                lane: contact.lane,
                mode: self.mode,
                tick,
                substep,
            });
            event.road_passage = (!coverage.road_passage_missing
                && previous.is_none_or(|previous| {
                    previous.road != contact.road
                        || (previous.on_turn && previous.lane == contact.lane)
                }))
            .then_some(RoadPassage {
                owner: accepted.owner,
                road: contact.road,
                tick,
                substep,
            });
        }
        event
    }
}

fn in_shard<K: Key>(id: K, tick: u64) -> bool {
    let slot = id.data().as_ffi() as u32;
    u64::from(slot) % super::TRAFFIC_SHARD_TICKS == tick % super::TRAFFIC_SHARD_TICKS
}

fn queue_bin_index(length: f32, offset: f32) -> u32 {
    let count = (length / QUEUE_BIN_METERS).ceil() as u32;
    ((offset / QUEUE_BIN_METERS) as u32).min(count.saturating_sub(1))
}

impl Simulation {
    /// Delivers committed road and track motion for freight and passenger
    /// subscribers. Resubscribe with the new source epoch after a world fence.
    /// Road records carry contact coverage for their entry and passage fields.
    pub fn movement_events<R>(
        &self,
        after: u64,
        read: impl FnOnce(JournalRead<'_, MovementEvent>) -> R,
    ) -> R {
        let stamp = self.info_view_stamp();
        let traffic = self.read::<TrafficObservation>();
        if !self.info_observation_enabled() || !traffic.movement.same_source(stamp) {
            return read(JournalRead::Reseed { through: 0 });
        }
        read(traffic.movement.events.read_after(after))
    }

    /// Committed truck passages and track motion, served independently of ordinary road traffic.
    /// Check the road record's contact coverage when counting truck passages.
    pub fn freight_movement_events<R>(
        &self,
        after: u64,
        read: impl FnOnce(JournalRead<'_, MovementEvent>) -> R,
    ) -> R {
        let stamp = self.info_view_stamp();
        let traffic = self.read::<TrafficObservation>();
        if !self.info_observation_enabled() || !traffic.movement.same_source(stamp) {
            return read(JournalRead::Reseed { through: 0 });
        }
        read(traffic.movement.freight.read_after(after))
    }

    /// The first accepted substep of each passenger leg, with its own delivery grant.
    pub fn passenger_departures<R>(
        &self,
        after: u64,
        read: impl FnOnce(JournalRead<'_, DepartureMotion>) -> R,
    ) -> R {
        let stamp = self.info_view_stamp();
        let traffic = self.read::<TrafficObservation>();
        if !self.info_observation_enabled() || !traffic.movement.same_source(stamp) {
            return read(JournalRead::Reseed { through: 0 });
        }
        read(traffic.movement.departures.read_after(after))
    }

    /// All accepted train motion, including passenger and empty trains.
    pub fn track_activity<R>(
        &self,
        after: u64,
        read: impl FnOnce(JournalRead<'_, TrackMotion>) -> R,
    ) -> R {
        let stamp = self.info_view_stamp();
        let traffic = self.read::<TrafficObservation>();
        if !self.info_observation_enabled() || !traffic.movement.same_source(stamp) {
            return read(JournalRead::Reseed { through: 0 });
        }
        read(traffic.movement.tracks.read_after(after))
    }

    /// The latest closed minute boundary is distinct from the current pose stamp.
    pub fn traffic_completed_through(&self) -> u64 {
        self.info_boundary().elapsed_tick / TICKS_PER_MINUTE * TICKS_PER_MINUTE
    }

    pub fn lane_flow(
        &self,
        lane: DirectedLane,
        interval: ObservedInterval,
        cursor: Option<ReadCursor>,
        meter: &mut WorkMeter,
    ) -> ReadPage<TrafficMinute> {
        self.traffic_flow(FlowKey::Lane(lane), interval, cursor, meter)
    }

    pub fn road_flow(
        &self,
        road: DirectedRoad,
        interval: ObservedInterval,
        cursor: Option<ReadCursor>,
        meter: &mut WorkMeter,
    ) -> ReadPage<TrafficMinute> {
        self.traffic_flow(FlowKey::Road(road), interval, cursor, meter)
    }

    fn traffic_flow(
        &self,
        key: FlowKey,
        interval: ObservedInterval,
        cursor: Option<ReadCursor>,
        meter: &mut WorkMeter,
    ) -> ReadPage<TrafficMinute> {
        let stamp = self.info_view_stamp();
        if !self.info_observation_enabled() {
            return ReadPage::pending(stamp, Some(UnavailableReason::Disabled));
        }
        let map = self.map();
        let road = match key {
            FlowKey::Road(road) => map.get(road.road).map(|road| road.id),
            FlowKey::Lane(lane) | FlowKey::Bin(lane, _) => {
                map.get(lane.lane).map(|lane| lane.parent)
            }
        };
        let Some(road) = road else {
            return ReadPage::pending(stamp, Some(UnavailableReason::InvalidKey));
        };
        let traffic = self.read::<TrafficObservation>();
        let movement = &traffic.movement;
        if !movement.same_topology(stamp) || !movement.geometry_key_ready(road) {
            drop(traffic);
            self.request_traffic_road(road);
            return ReadPage::pending(stamp, None);
        }
        let start = interval.start_tick.div_ceil(TICKS_PER_MINUTE);
        let end = interval.end_tick / TICKS_PER_MINUTE;
        let current = stamp.elapsed_tick / TICKS_PER_MINUTE;
        let clipped_start = start.max(current.saturating_sub(COMPLETED_MINUTES));
        let clipped_end = end.min(current);
        let (mut minute, prior_missing) = cursor
            .filter(|cursor| cursor.stamp == stamp)
            .and_then(|cursor| match cursor.position {
                CursorPosition::Key(value) => Some((value >> 1, value & 1 != 0)),
                _ => None,
            })
            .unwrap_or((clipped_start, false));
        minute = minute.max(clipped_start);
        let mut missing = prior_missing
            || clipped_start != start
            || clipped_end != end
            || start >= end
            || interval.start_tick % TICKS_PER_MINUTE != 0
            || interval.end_tick % TICKS_PER_MINUTE != 0;
        let before = meter.work();
        let mut rows = Vec::new();
        while minute < clipped_end {
            if !meter.spend(WorkKind::Membership, 1) {
                break;
            }
            if let Some(row) = movement.minute(stamp, key, minute) {
                if !meter.spend(
                    WorkKind::CopiedByte,
                    std::mem::size_of::<TrafficMinute>() as u32,
                ) {
                    break;
                }
                rows.push(row);
            } else {
                missing = true;
            }
            minute += 1;
        }
        let cursor = (minute < clipped_end).then_some(ReadCursor {
            stamp,
            position: CursorPosition::Key((minute << 1) | u64::from(missing)),
        });
        let status = if missing || cursor.is_some() {
            ReadStatus::Partial {
                reason: if missing {
                    PartialReason::MissingCoverage
                } else {
                    PartialReason::WorkLimit
                },
                scope: interval.resolution,
            }
        } else {
            ReadStatus::Ready
        };
        ReadPage {
            stamp,
            rows,
            cursor,
            status,
            work: meter.work().since(before),
        }
    }

    pub fn lane_current_sample(&self, lane: DirectedLane) -> super::Sample<TrafficMinute> {
        let stamp = self.info_view_stamp();
        if self.map().get(lane.lane).is_none() {
            return super::Sample::InvalidKey;
        }
        let traffic = self.read::<TrafficObservation>();
        let movement = &traffic.movement;
        if !self.info_observation_enabled() || !movement.same_topology(stamp) {
            return super::Sample::Missing;
        }
        let minute = stamp.elapsed_tick / TICKS_PER_MINUTE;
        let Some(coverage) = movement.coverage.get(&minute) else {
            return super::Sample::Missing;
        };
        if movement.unattributed.contains_key(&minute) {
            return super::Sample::Missing;
        }
        let map = self.map();
        let Some(road) = map.get(lane.lane).map(|lane| lane.parent) else {
            return super::Sample::Missing;
        };
        if !movement.geometry_key_ready(road) {
            drop(traffic);
            self.request_traffic_road(road);
            return super::Sample::Missing;
        }
        let key = FlowKey::Lane(lane);
        let Some((valid_from, revision)) = movement.geometry.key_version(key) else {
            return super::Sample::Missing;
        };
        let row_key = (minute, revision, key);
        if !movement.numeric_ready(row_key) {
            return super::Sample::Missing;
        }
        let start = (minute * TICKS_PER_MINUTE)
            .max(movement.valid_from)
            .max(valid_from);
        if start > stamp.elapsed_tick {
            return super::Sample::Missing;
        }
        let covered_ticks = coverage.ticks.min(stamp.elapsed_tick - start + 1);
        let totals = movement.rows.get(&row_key).copied().unwrap_or_default();
        if totals == TrafficTotals::default() {
            if covered_ticks >= super::TRAFFIC_SHARD_TICKS {
                return super::Sample::CoveredZero;
            }
            return super::Sample::Missing;
        }
        super::Sample::Covered(TrafficMinute {
            start_tick: start,
            covered_ticks,
            totals,
        })
    }

    pub fn queue_bins(
        &self,
        lane: DirectedLane,
        cursor: Option<ReadCursor>,
        meter: &mut WorkMeter,
    ) -> ReadPage<QueueBin> {
        let stamp = self.info_view_stamp();
        if !self.info_observation_enabled() {
            return ReadPage::pending(stamp, Some(UnavailableReason::Disabled));
        }
        let map = self.map();
        let Some(entity) = map
            .get(lane.lane)
            .filter(|lane| matches!(lane.kind, LaneKind::Driving | LaneKind::Bus))
        else {
            return ReadPage::pending(stamp, Some(UnavailableReason::InvalidKey));
        };
        let traffic = self.read::<TrafficObservation>();
        let movement = &traffic.movement;
        let current = stamp.elapsed_tick / TICKS_PER_MINUTE;
        let Some(first) = current.checked_sub(2) else {
            return ReadPage::pending(stamp, None);
        };
        if !movement.same_topology(stamp) || !movement.geometry_key_ready(entity.parent) {
            drop(traffic);
            self.request_traffic_road(entity.parent);
            return ReadPage::pending(stamp, None);
        }
        if (first..current).any(|minute| {
            movement
                .minute(stamp, FlowKey::Lane(lane), minute)
                .is_none()
        }) {
            return ReadPage::pending(stamp, None);
        }
        let length = entity.points.length();
        let count = (length / QUEUE_BIN_METERS).ceil() as u64;
        let mut bin = cursor
            .filter(|cursor| cursor.stamp == stamp)
            .and_then(|cursor| match cursor.position {
                CursorPosition::Key(bin) => Some(bin),
                _ => None,
            })
            .unwrap_or(0);
        let before = meter.work();
        let mut rows = Vec::new();
        while bin < count {
            if !meter.spend(WorkKind::Membership, 1) {
                break;
            }
            if (first..current).all(|minute| {
                movement
                    .minute(stamp, FlowKey::Bin(lane, bin as u32), minute)
                    .is_some_and(|row| row.totals.queued())
            }) {
                if !meter.spend(WorkKind::CopiedByte, std::mem::size_of::<QueueBin>() as u32) {
                    break;
                }
                rows.push(QueueBin {
                    lane,
                    from_meters: bin as f32 * QUEUE_BIN_METERS,
                    to_meters: ((bin + 1) as f32 * QUEUE_BIN_METERS).min(length),
                });
            }
            bin += 1;
        }
        let cursor = (bin < count).then_some(ReadCursor {
            stamp,
            position: CursorPosition::Key(bin),
        });
        let status = if cursor.is_none() {
            ReadStatus::Ready
        } else {
            ReadStatus::Partial {
                reason: PartialReason::WorkLimit,
                scope: Resolution::Numeric,
            }
        };
        ReadPage {
            stamp,
            rows,
            cursor,
            status,
            work: meter.work().since(before),
        }
    }
}

impl MovementObservation {
    fn same_source(&self, stamp: ViewStamp) -> bool {
        self.stamp.is_some_and(|previous| {
            previous.source_epoch == stamp.source_epoch
                && previous.map_identity == stamp.map_identity
        })
    }

    fn same_topology(&self, stamp: ViewStamp) -> bool {
        self.same_source(stamp)
            && self
                .stamp
                .is_some_and(|previous| previous.topology_revision == stamp.topology_revision)
    }
}

pub(crate) fn arm_unpark(sim: &Simulation, vehicle: VehicleID) {
    if sim.info_observation_enabled() {
        let stamp = sim.info_view_stamp();
        let mut traffic = sim.write::<TrafficObservation>();
        traffic.movement.sync(stamp);
        traffic.movement.arm_unpark(vehicle);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map::{LanePatternBuilder, MapProject};
    use crate::map_dynamic::Itinerary;
    use crate::tests::init_test_simulation;
    use crate::transportation::{spawn_driving_vehicle, Speed};
    use geom::{vec3, Transform};

    fn city() -> (Simulation, RoadID, [LaneID; 2], LaneID) {
        init_test_simulation();
        let sim = Simulation::new_authored_flat(1, 41).unwrap();
        let mut map = sim.map_mut();
        let (_, road) = map
            .make_connection(
                MapProject::ground(vec3(68.0, 170.0, 0.0)),
                MapProject::ground(vec3(420.0, 170.0, 0.0)),
                None,
                &LanePatternBuilder::new().n_lanes(2).build(),
            )
            .unwrap();
        let mut forward = Vec::new();
        let mut backward = None;
        let road = map.get(road).unwrap();
        for (lane, kind) in road.lanes_iter() {
            if kind == LaneKind::Driving {
                if map.get(lane).unwrap().src == road.src {
                    forward.push(lane);
                } else {
                    backward = Some(lane);
                }
            }
        }
        let id = road.id;
        drop(map);
        (sim, id, forward.try_into().unwrap(), backward.unwrap())
    }

    fn single_segment_lanes(sim: &Simulation, lanes: [LaneID; 2]) {
        let mut map = sim.map_mut();
        for lane in lanes {
            let points = &mut map.lanes.get_mut(lane).unwrap().points;
            *points = vec![points.first(), points.last()].into();
        }
    }

    fn forward(lane: LaneID) -> DirectedLane {
        DirectedLane {
            lane,
            direction: TraverseDirection::Forward,
        }
    }

    fn emit_entry(
        movement: &mut MovementObservation,
        map: &Map,
        owner: VehicleID,
        lane: LaneID,
        substep: u32,
    ) {
        let lane = map.get(lane).unwrap();
        let to = lane.points.point_along(31.0);
        let from = to + vec3(0.0, 0.0, 6.0);
        movement.road_motion(
            map,
            owner.into(),
            RoadUserKind::Truck,
            Some(Traversable {
                kind: TraverseKind::Lane(lane.id),
                dir: TraverseDirection::Forward,
            }),
            from,
            to,
            substep,
            None,
        );
    }

    #[test]
    fn p12_b1_followup_contact_coverage_matches_with_and_without_index() {
        let (sim, road, [lane, quiet], _) = city();
        {
            let mut map = sim.map_mut();
            let points = &mut map.lanes.get_mut(lane).unwrap().points;
            let (start, end) = (points.first(), points.last());
            *points = (0..=4096)
                .map(|i| start.lerp(end, i as f32 / 4096.0))
                .collect::<Vec<_>>()
                .into();
        }
        let stamp = ViewStamp {
            elapsed_tick: 0,
            ..sim.info_view_stamp()
        };
        let map = sim.map();
        let batch = |warm| {
            let mut observed = MovementObservation::default();
            if warm {
                observed.maintain_geometry(
                    &map,
                    stamp,
                    &mut WorkMeter::new(Work::uniform(100_000)),
                );
            }
            assert!(observed.begin(&map, stamp));
            emit_entry(&mut observed, &map, VehicleID::default(), quiet, 0);
            // A cold road can finish its point comparison on the first
            // movement capture, after the indexing grant has yielded.
            assert_eq!(observed.geometry.lanes[&lane].line.get().is_some(), warm);
            for substep in 1..=64 {
                emit_entry(&mut observed, &map, VehicleID::default(), lane, substep);
            }
            let spent = observed.producer_work.work().count(WorkKind::Projection);
            observed.finish();
            for elapsed_tick in 1..TICKS_PER_MINUTE {
                observed.begin(
                    &map,
                    ViewStamp {
                        elapsed_tick,
                        ..stamp
                    },
                );
                observed.finish();
            }
            let end = ViewStamp {
                elapsed_tick: TICKS_PER_MINUTE,
                ..stamp
            };
            let minutes = [
                FlowKey::Lane(forward(lane)),
                FlowKey::Lane(forward(quiet)),
                FlowKey::Road(DirectedRoad {
                    road,
                    direction: TraverseDirection::Forward,
                }),
            ]
            .map(|key| observed.minute(end, key, 0));
            (spent, minutes)
        };
        let cold = batch(false);
        assert_eq!(cold, batch(true));
        assert_eq!(cold.1[0].unwrap().totals.lane_entries, 64);
        assert_eq!(cold.1[1].unwrap().totals.lane_entries, 1);
        assert_eq!(cold.1[2].unwrap().totals.road_passages, 64);
    }

    #[test]
    fn p12_c1_contact_coverage_matches_across_prior_capture_histories() {
        let (mut sim, _, [lane, _], _) = city();
        let short_lane = {
            let mut map = sim.map_mut();
            let (_, road) = map
                .make_connection(
                    MapProject::ground(vec3(68.0, 270.0, 0.0)),
                    MapProject::ground(vec3(140.0, 270.0, 0.0)),
                    None,
                    &LanePatternBuilder::default().build(),
                )
                .unwrap();
            let lane = map
                .get(road)
                .unwrap()
                .lanes_iter()
                .find(|&(_, kind)| kind == LaneKind::Driving)
                .unwrap()
                .0;
            lane
        };
        let truck = spawn_driving_vehicle(
            &mut sim,
            VehicleKind::Truck,
            Transform::new(vec3(100.0, 100.0, 0.0)),
        )
        .unwrap();
        for points_len in [40_001, 4097] {
            {
                let mut map = sim.map_mut();
                let points = &mut map.lanes.get_mut(lane).unwrap().points;
                let (start, end) = (points.first(), points.last());
                *points = (0..points_len)
                    .map(|i| start.lerp(end, i as f32 / (points_len - 1) as f32))
                    .collect::<Vec<_>>()
                    .into();
                map.driving_graph_changed();
            }
            let mut cold = MovementObservation::default();
            let mut prior = MovementObservation::default();
            prior.maintain_geometry(
                &sim.map(),
                sim.info_view_stamp(),
                &mut WorkMeter::new(Work::uniform(500_000)),
            );
            {
                let mut map = sim.map_mut();
                let points = &mut map.lanes.get_mut(lane).unwrap().points;
                *points = points.iter().copied().collect::<Vec<_>>().into();
                map.driving_graph_changed();
            }
            let map = sim.map();
            let stamp = sim.info_view_stamp();
            let read = |state: &mut MovementObservation| {
                let mut spent = Vec::new();
                for step in 0..8 {
                    let elapsed_tick = stamp.elapsed_tick + step;
                    assert!(state.begin(
                        &map,
                        ViewStamp {
                            elapsed_tick,
                            ..stamp
                        }
                    ));
                    if step == 0 || step == 7 {
                        state.reset_route(truck.into());
                        emit_entry(state, &map, truck, lane, 0);
                    }
                    state.reset_route(truck.into());
                    emit_entry(state, &map, truck, short_lane, 1);
                    spent.push(state.producer_work.work().count(WorkKind::Projection));
                    state.finish();
                }
                let JournalRead::Changes(rows) = state.freight.read_after(0) else {
                    panic!("expected a freight movement");
                };
                let contacts: Vec<_> = rows
                    .map(|(_, event)| {
                        let MovementEvent::Road(motion) = event else {
                            panic!("expected a road movement");
                        };
                        (
                            motion.contact_coverage,
                            motion.lane_entered.is_some(),
                            motion.road_passage.is_some(),
                        )
                    })
                    .collect();
                (contacts, spent)
            };
            let result = read(&mut cold);
            let covered = (ContactCoverage::default(), true, true);
            assert_eq!(result.0.len(), 10);
            assert_eq!(
                result.0[1], covered,
                "short road behind {points_len} points"
            );
            assert_eq!(result.0[8], covered, "{points_len} points must complete");
            if points_len == 4097 {
                assert_eq!(result.0[0], covered, "the smaller road fits in one grant");
            }
            assert_eq!(result, read(&mut prior), "{points_len} points");
        }
    }

    #[test]
    fn p12_c1_deferred_nearest_coverage_matches_across_refresh_histories() {
        let (mut sim, _, [lane, _], _) = city();
        let pos = {
            let mut map = sim.map_mut();
            let points = &mut map.lanes.get_mut(lane).unwrap().points;
            let (start, end) = (points.first(), points.last());
            *points = (0..=32_768)
                .map(|i| start.lerp(end, i as f32 / 32_768.0))
                .collect::<Vec<_>>()
                .into();
            points.point_along(31.0)
        };
        let car = spawn_driving_vehicle(&mut sim, VehicleKind::Car, Transform::new(pos)).unwrap();
        let mut deferred = MovementObservation::default();
        let mut maintained = MovementObservation::default();
        for state in [&mut deferred, &mut maintained] {
            state.maintain_geometry(
                &sim.map(),
                sim.info_view_stamp(),
                &mut WorkMeter::new(Work::uniform(500_000)),
            );
        }
        {
            let mut map = sim.map_mut();
            let points = &mut map.lanes.get_mut(lane).unwrap().points;
            *points = points.iter().copied().collect::<Vec<_>>().into();
            map.driving_graph_changed();
        }
        let stamp = ViewStamp {
            elapsed_tick: (0..crate::info_views::TRAFFIC_SHARD_TICKS)
                .find(|&tick| in_shard(car, tick))
                .unwrap(),
            ..sim.info_view_stamp()
        };
        let map = sim.map();
        let transit = sim.read::<Transit>();
        maintained.maintain_geometry(&map, stamp, &mut WorkMeter::new(Work::uniform(500_000)));
        let run = |state: &mut MovementObservation| {
            state.sync(stamp);
            state.nearest_work = WorkMeter::new(Work::uniform(0));
            for _ in 0..2 {
                state.sample_vehicle(&map, &transit, car, &sim.world.vehicles[car]);
            }
            assert_eq!(state.nearest_pending.len(), 2);
            let mut pending = Vec::new();
            for _ in 0..4 {
                state.finish_nearest(0);
                pending.push(state.nearest_pending.len());
            }
            assert!(state
                .samples
                .iter()
                .all(|sample| { sample.key.1 == state.geometry.lanes[&lane].revision }));
            assert_eq!(state.samples.len(), 2);
            state.finish_samples();
            let key = (
                0,
                state.geometry.lanes[&lane].revision,
                FlowKey::Lane(forward(lane)),
            );
            assert_eq!(state.rows[&key].presence_samples, 2);
            pending
        };
        let cold = run(&mut deferred);
        assert_eq!(cold[0], 2, "the comparison must yield");
        assert_eq!(cold, run(&mut maintained));
    }

    #[test]
    fn p12_b1_followup_feeds_show_contact_gaps() {
        let (sim, _, [lane, _], _) = city();
        sim.set_info_observation(true);
        let stamp = sim.info_view_stamp();
        let mut traffic = sim.write::<TrafficObservation>();
        let observed = &mut traffic.movement;
        let map = sim.map();
        observed.begin(&map, stamp);
        let mut owners = slotmapd::HopSlotMap::<VehicleID, ()>::with_key();
        let truck = owners.insert(());
        let other_truck = owners.insert(());
        emit_entry(observed, &map, truck, lane, 0);
        let points = &map.get(lane).unwrap().points;
        let traversal = Traversable {
            kind: TraverseKind::Lane(lane),
            dir: TraverseDirection::Forward,
        };
        observed.road_motion(
            &map,
            truck.into(),
            RoadUserKind::Truck,
            Some(traversal),
            points.point_along(31.0),
            points.point_along(32.0),
            1,
            None,
        );
        observed.producer_work = WorkMeter::new(Work::uniform(0));
        emit_entry(observed, &map, other_truck, lane, 0);
        observed.finish();
        drop(traffic);
        fn check(read: JournalRead<'_, MovementEvent>) {
            let JournalRead::Changes(mut rows) = read else {
                panic!("expected delivered road records");
            };
            assert!(
                matches!(rows.next(), Some((_, MovementEvent::Road(motion))) if motion.lane_entered.is_some())
            );
            let Some((_, MovementEvent::Road(proved))) = rows.next() else {
                panic!("expected proved road motion")
            };
            let Some((_, MovementEvent::Road(gap))) = rows.next() else {
                panic!("expected a contact gap")
            };
            assert_eq!(proved.contact_coverage, ContactCoverage::default());
            assert_eq!(
                gap.contact_coverage,
                ContactCoverage {
                    lane_entry_missing: true,
                    road_passage_missing: true
                }
            );
            for motion in [proved, gap] {
                assert!(motion.lane_entered.is_none());
                assert!(motion.road_passage.is_none());
            }
            assert!(rows.next().is_none());
        }
        sim.movement_events(0, check);
        sim.freight_movement_events(0, check);
    }

    #[test]
    fn p12_b1_followup_yielded_equal_lane_rebuild_keeps_sample() {
        let (mut sim, road, [lane, _], _) = city();
        let pos = sim.map().get(lane).unwrap().points.point_along(31.0);
        let car = spawn_driving_vehicle(&mut sim, VehicleKind::Car, Transform::new(pos)).unwrap();
        sim.world.vehicles[car].speed = Speed(0.25);
        let stamp = ViewStamp {
            elapsed_tick: 0,
            ..sim.info_view_stamp()
        };
        let mut observed = MovementObservation::default();
        observed.maintain_geometry(
            &sim.map(),
            stamp,
            &mut WorkMeter::new(Work::uniform(100_000)),
        );
        let old = observed.geometry.lanes[&lane].clone();
        {
            let mut map = sim.map_mut();
            let points = &mut map.lanes.get_mut(lane).unwrap().points;
            *points = points.iter().copied().collect::<Vec<_>>().into();
            assert!(!old.points.shares_points(points));
            map.driving_graph_changed();
        }
        let stamp = ViewStamp {
            elapsed_tick: 0,
            ..sim.info_view_stamp()
        };
        let map = sim.map();
        let transit = sim.read::<Transit>();
        let tick = (0..crate::info_views::TRAFFIC_SHARD_TICKS)
            .find(|&tick| in_shard(car, tick))
            .unwrap();
        assert!(observed.sync(stamp));
        for elapsed_tick in 0..TICKS_PER_MINUTE {
            let at = ViewStamp {
                elapsed_tick,
                ..stamp
            };
            // Keep refresh paused until the cold lookup has taken its snapshot.
            if elapsed_tick > tick {
                observed.begin(&map, at);
            } else {
                observed.sync(at);
            }
            if elapsed_tick == tick {
                observed.nearest_work = WorkMeter::new(Work::uniform(0));
                observed.sample_vehicle(&map, &transit, car, &sim.world.vehicles[car]);
                assert_eq!(observed.nearest_pending.len(), 1);
                assert!(!observed.geometry_key_ready(road));
                observed.maintain_geometry(&map, at, &mut WorkMeter::new(Work::uniform(100_000)));
            }
            observed.finish();
        }
        assert_eq!(observed.geometry.lanes[&lane].revision, old.revision);
        let end = ViewStamp {
            elapsed_tick: TICKS_PER_MINUTE,
            ..stamp
        };
        for key in [FlowKey::Lane(forward(lane)), FlowKey::Bin(forward(lane), 0)] {
            let totals = observed.minute(end, key, 0).unwrap().totals;
            assert_eq!(totals.presence_samples, 1);
            assert_eq!(totals.stopped_samples, 1);
            assert_eq!(totals.speed_millionths, 250_000);
        }
    }

    #[test]
    fn p12_b1_followup_whole_road_read_survives_neighbor_refresh() {
        let (mut sim, road, [lane, _], _) = city();
        let (neighbor, neighbor_lane) = {
            let mut map = sim.map_mut();
            let (_, id) = map
                .make_connection(
                    MapProject::ground(vec3(68.0, 192.0, 0.0)),
                    MapProject::ground(vec3(420.0, 192.0, 0.0)),
                    None,
                    &LanePatternBuilder::default().build(),
                )
                .unwrap();
            let road = map.roads.get_mut(id).unwrap();
            let lane = road
                .lanes_iter()
                .find(|&(_, kind)| kind == LaneKind::Driving)
                .unwrap()
                .0;
            let (start, end) = (road.points.first(), road.points.last());
            road.points = (0..=256)
                .map(|i| start.lerp(end, i as f32 / 256.0))
                .collect::<Vec<_>>()
                .into();
            (id, lane)
        };
        let pos = sim.map().get(lane).unwrap().points.point_along(130.0);
        let car = spawn_driving_vehicle(&mut sim, VehicleKind::Car, Transform::new(pos)).unwrap();
        assert!(vehicle_pose(&sim.world.vehicles[car])
            .unwrap()
            .traversal
            .is_none());
        sim.set_info_observation(true);
        sim.maintain_info_views(&mut WorkMeter::new(Work::uniform(100_000)));
        {
            let mut map = sim.map_mut();
            map.lanes.get_mut(neighbor_lane).unwrap().speed_limit *= 0.8;
            map.driving_graph_changed();
        }
        sim.request_traffic_road(road);
        for _ in 0..1024 {
            sim.maintain_info_views(&mut WorkMeter::new(Work::uniform(1)));
            let movement = &sim.read::<TrafficObservation>().movement;
            if movement.geometry_refresh.ready(road, movement.revision) {
                break;
            }
        }
        let mut cursor = RoadReadCursor::default();
        let mut rows = Vec::new();
        let mut interleaved = false;
        for _ in 0..4096 {
            let page = sim.road_users(
                road,
                sim.info_view_stamp(),
                &mut cursor,
                &mut WorkMeter::new(
                    Work::uniform(32)
                        .with(WorkKind::Projection, 1)
                        .with(WorkKind::CopiedByte, 256),
                ),
            );
            rows.extend(page.rows);
            if page.status == ReadStatus::Ready {
                assert!(interleaved);
                assert_eq!(rows.len(), 1);
                assert_eq!(rows[0].owner, car.into());
                return;
            }
            let probing_neighbor = cursor.query.as_ref().and_then(|query| query.probe.as_ref())
                .is_some_and(|probe| matches!(&probe.contact, ContactProbe::Nearest(probe) if probe.road == Some(neighbor) && !probe.in_range));
            if probing_neighbor && !interleaved {
                for _ in 0..4096 {
                    sim.maintain_info_views(&mut WorkMeter::new(Work::uniform(1)));
                    let movement = &sim.read::<TrafficObservation>().movement;
                    if movement.geometry.roads[&neighbor].line.get().is_none() {
                        interleaved = true;
                        break;
                    }
                }
                assert!(
                    interleaved,
                    "expected the replacement road before its index is ready"
                );
            }
        }
        panic!("whole-road read did not finish");
    }

    #[test]
    fn p12_b1_round3_cold_contact_batch_marks_only_affected_series_partial() {
        let (sim, road, [lane, quiet], _) = city();
        {
            let mut map = sim.map_mut();
            let lane = &mut map.lanes.get_mut(lane).unwrap().points;
            let (start, end) = (lane.first(), lane.last());
            // Overlapping ranges need true segment visits even with bounds available.
            *lane = (0..=4096)
                .map(|i| if i % 2 == 0 { start } else { end })
                .collect::<Vec<_>>()
                .into();
        }
        let map = sim.map();
        let stamp = ViewStamp {
            elapsed_tick: 0,
            ..sim.info_view_stamp()
        };
        let mut observed = MovementObservation::default();
        assert!(observed.begin(&map, stamp));
        let owner = VehicleID::default();
        emit_entry(&mut observed, &map, owner, quiet, 0);
        let other = slotmapd::HopSlotMap::<VehicleID, ()>::with_key().insert(());
        for substep in 1..=64 {
            emit_entry(&mut observed, &map, other, lane, substep);
        }
        observed.finish();
        for feed in [&observed.events, &observed.freight] {
            let JournalRead::Changes(rows) = feed.read_after(0) else {
                panic!("expected the saturation batch to fit in the journal");
            };
            assert_eq!(rows.len(), 65);
            assert!(rows.into_iter().any(|(_, event)| matches!(event,
                MovementEvent::Road(motion) if motion.contact_coverage.lane_entry_missing
                    && motion.contact_coverage.road_passage_missing
            )));
        }
        let lane_key = (0, observed.revision, FlowKey::Lane(forward(lane)));
        let road_key = (
            0,
            observed.revision,
            FlowKey::Road(DirectedRoad {
                road,
                direction: TraverseDirection::Forward,
            }),
        );
        assert_eq!(
            observed.producer_work.work().count(WorkKind::Projection),
            MOVEMENT_WORK_PER_STREAM
        );
        assert!(observed.geometry.lanes[&lane].line.get().is_none());
        assert!(
            !observed.numeric_ready(lane_key),
            "the long batch exceeded the proof grant"
        );
        assert!(!observed.numeric_ready(road_key));
        let quiet_key = (0, observed.revision, FlowKey::Lane(forward(quiet)));
        assert!(observed.numeric_ready(quiet_key));
        assert_eq!(observed.rows[&quiet_key].lane_entries, 1);
        for elapsed_tick in 1..TICKS_PER_MINUTE {
            observed.begin(
                &map,
                ViewStamp {
                    elapsed_tick,
                    ..stamp
                },
            );
            observed.finish();
        }
        let end = ViewStamp {
            elapsed_tick: TICKS_PER_MINUTE,
            ..stamp
        };
        assert!(observed.minute(end, lane_key.2, 0).is_none());
        assert!(observed.minute(end, road_key.2, 0).is_none());
        assert_eq!(
            observed
                .minute(end, quiet_key.2, 0)
                .unwrap()
                .totals
                .lane_entries,
            1
        );
    }

    #[test]
    fn p12_b1_round3_reader_reports_accepted_items_waiting_for_delivery() {
        let mut feed = MovementFeed::default();
        feed.capture((0, 0, 0, 0), 42);
        feed.finish(0);
        assert!(
            matches!(feed.read_after(0), JournalRead::Pending { through: 0 }),
            "the reader reported a drained feed with an accepted item still pending"
        );
        feed.finish(1);
        assert!(
            matches!(feed.read_after(0), JournalRead::Changes(ref rows) if rows.clone().eq([&(1, 42)]))
        );
        assert!(
            matches!(feed.read_after(1), JournalRead::Changes(ref rows) if rows.clone().count() == 0)
        );
    }

    #[test]
    fn p12_b1_round2_sustained_capture_matches_reference() {
        let (sim, _, [lane, _], alternate) = city();
        single_segment_lanes(&sim, [lane, alternate]);
        let map = sim.map();
        let stamp = ViewStamp {
            elapsed_tick: 0,
            ..sim.info_view_stamp()
        };
        let owner = VehicleID::default();
        let count = MOVEMENT_WORK_PER_STREAM / 2;
        let mut observed = MovementObservation::default();
        let mut reference = MovementObservation::default();
        reference.begin(&map, stamp);
        for substep in 0..2 {
            let current = if substep == 0 { lane } else { alternate };
            emit_entry(&mut reference, &map, owner, current, substep);
        }
        reference.finish();
        let batches = 30;
        for offset in 0..batches {
            observed.begin(
                &map,
                ViewStamp {
                    elapsed_tick: stamp.elapsed_tick + offset,
                    ..stamp
                },
            );
            for substep in 0..count {
                let current = if substep % 2 == 0 { lane } else { alternate };
                emit_entry(&mut observed, &map, owner, current, substep);
            }
            // The item feed can overflow even while all contact proofs fit.
            for substep in count..=MOVEMENT_ITEM_CAPACITY as u32 {
                observed.road_motion(
                    &map,
                    owner.into(),
                    RoadUserKind::Truck,
                    None,
                    Vec3::ZERO,
                    Vec3::X,
                    substep,
                    None,
                );
            }
            observed.finish();
            assert!(observed.events.pending.len() <= MOVEMENT_ITEM_CAPACITY);
            assert!(observed.freight.pending.len() <= MOVEMENT_ITEM_CAPACITY);
            assert!(matches!(
                observed.events.read_after(0),
                JournalRead::Reseed { .. }
            ));
        }
        let scale = u64::from(count / 2) * batches;
        for (key, totals) in &reference.rows {
            let actual = observed.rows[key];
            assert_eq!(actual.lane_entries, totals.lane_entries * scale);
            assert_eq!(actual.road_passages, totals.road_passages * scale);
        }
    }

    #[test]
    fn p12_b1_round2_cold_and_paused_geometry_share_maintenance_grant() {
        let (sim, _, _, _) = city();
        let add_road = |y| {
            sim.map_mut()
                .make_connection(
                    MapProject::ground(vec3(68.0, y, 0.0)),
                    MapProject::ground(vec3(420.0, y, 0.0)),
                    None,
                    &LanePatternBuilder::default().build(),
                )
                .unwrap()
                .1
        };
        for i in 0..100 {
            add_road(500.0 + i as f32 * 25.0);
        }
        let road = add_road(260.0);
        let lane = sim.map().get(road).unwrap().lanes_iter().next().unwrap().0;
        sim.set_info_observation(true);
        let stamp = sim.info_view_stamp();
        sim.maintain_info_views(&mut WorkMeter::new(Work::uniform(0)));
        assert_eq!(
            sim.read::<TrafficObservation>().movement.geometry.roads.len,
            0
        );
        let piece = VisibleRoadPiece { road, bounds: None };
        let read = || {
            sim.road_live_speed(
                piece,
                sim.info_boundary(),
                &mut RoadReadCursor::default(),
                &mut WorkMeter::new(Work::uniform(256)),
            )
        };
        let assert_visible = || {
            assert_ne!(read().status, ReadStatus::Ready);
            for _ in 0..32 {
                let mut meter = WorkMeter::new(Work::uniform(8));
                sim.maintain_info_views(&mut meter);
                assert!(meter.work().count(WorkKind::Projection) <= 8);
                if read().status == ReadStatus::Ready {
                    return;
                }
            }
            panic!("the visible road waited for offscreen geometry");
        };
        assert_visible();
        let count = sim.read::<TrafficObservation>().movement.geometry.roads.len;
        assert!(count < sim.map().roads().len());
        {
            let mut map = sim.map_mut();
            map.lanes.get_mut(lane).unwrap().speed_limit *= 0.8;
            map.driving_graph_changed();
        }
        let before = sim.read::<TrafficObservation>().movement.geometry.lanes[&lane].revision;
        sim.maintain_info_views(&mut WorkMeter::new(Work::uniform(0)));
        assert_eq!(
            sim.read::<TrafficObservation>().movement.geometry.lanes[&lane].revision,
            before
        );
        assert_eq!(sim.info_view_stamp().elapsed_tick, stamp.elapsed_tick);
        assert_visible();
        assert!(sim.read::<TrafficObservation>().movement.geometry.lanes[&lane].revision > before);
    }

    #[test]
    fn p12_b1_round2_pending_lane_lookup_keeps_complete_road_minute() {
        let (sim, road, [lane, _], _) = city();
        let map = sim.map();
        let stamp = sim.info_view_stamp();
        let mut observed = MovementObservation::default();
        for tick in 0..TICKS_PER_MINUTE {
            observed.begin(
                &map,
                ViewStamp {
                    elapsed_tick: tick,
                    ..stamp
                },
            );
            if tick == 0 {
                emit_entry(&mut observed, &map, VehicleID::default(), lane, 0);
            }
            observed.finish();
        }
        let end = ViewStamp {
            elapsed_tick: TICKS_PER_MINUTE,
            ..stamp
        };
        observed.begin(&map, end);
        let pos = map.get(lane).unwrap().points.point_along(32.0);
        let mut nearest = NearestDriving::new(pos).unwrap();
        let version = (observed.geometry_tick, observed.revision);
        assert!(nearest
            .finish(
                map.spatial_map(),
                &observed.geometry,
                (map.roads(), map.lanes()),
                version,
                pos,
                &mut WorkMeter::new(Work::uniform(0)),
            )
            .is_pending());
        observed.nearest_pending.push_back(NearestSample {
            geometry: observed.geometry.clone(),
            spatial: map.spatial_map.clone(),
            network: map.traffic_network(),
            version,
            nearest,
            selected: None,
            comparison: CaptureComparison::default(),
            minute: 0,
            pos,
            speed: None,
        });
        observed.unattributed.insert(0, 1);
        let road = FlowKey::Road(DirectedRoad {
            road,
            direction: TraverseDirection::Forward,
        });
        assert_eq!(
            observed.minute(end, road, 0).unwrap().totals.road_passages,
            1
        );
        assert!(observed
            .minute(end, FlowKey::Lane(forward(lane)), 0)
            .is_none());
        assert!(observed
            .minute(end, FlowKey::Bin(forward(lane), 0), 0)
            .is_none());
    }

    #[test]
    fn p12_b1_fix_movement_grant_defers_complete_ordered_evidence() {
        let (sim, _, [lane, alternate], _) = city();
        single_segment_lanes(&sim, [lane, alternate]);
        let map = sim.map();
        let mut owners = slotmapd::HopSlotMap::<VehicleID, ()>::with_key();
        let owner = owners.insert(());
        let count = JOURNAL_CAPACITY as u32 + 1;
        let collect = |reverse: bool| {
            let mut observed = MovementObservation::default();
            let stamp = sim.info_view_stamp();
            let mut sequence = 0;
            let mut accepted = Vec::new();
            for tick in stamp.elapsed_tick..stamp.elapsed_tick + 100 {
                observed.begin(
                    &map,
                    ViewStamp {
                        elapsed_tick: tick,
                        ..stamp
                    },
                );
                if tick == stamp.elapsed_tick {
                    for index in 0..count {
                        let substep = if reverse { count - 1 - index } else { index };
                        let current = if substep % 2 == 0 { lane } else { alternate };
                        emit_entry(&mut observed, &map, owner, current, substep);
                    }
                }
                observed.finish();
                let JournalRead::Changes(events) = observed.events.read_after(sequence) else {
                    panic!("a reader at the previous seal overran the journal");
                };
                for (id, event) in events {
                    sequence = *id;
                    if let MovementEvent::Road(motion) = event {
                        assert!(
                            motion.lane_entered.is_some(),
                            "missing entry at {}",
                            motion.accepted.substep
                        );
                        accepted.push(motion.accepted.substep);
                    }
                }
                if accepted.len() == count as usize {
                    break;
                }
            }
            accepted
        };
        let expected = (0..count).collect::<Vec<_>>();
        assert_eq!(collect(false), expected);
        assert_eq!(collect(true), expected);
    }

    #[test]
    fn p12_b1_fix_road_backlog_leaves_freight_track_and_departure_delivery_available() {
        let (sim, _, [lane, _], _) = city();
        sim.set_info_observation(true);
        let stamp = sim.info_view_stamp();
        let map = sim.map();
        let mut traffic = sim.write::<TrafficObservation>();
        let movement = &mut traffic.movement;
        movement.begin(&map, stamp);
        let mut owners = slotmapd::HopSlotMap::<VehicleID, ()>::with_key();
        let car = owners.insert(());
        let truck = owners.insert(());
        let bus = owners.insert(());
        let from = vec3(15.0, 9.0, 0.0);
        let to = from + Vec3::X;
        let run = PassengerRun::Bus {
            line: Default::default(),
            next_call: 1,
            leg_started: stamp.elapsed_tick,
        };
        for substep in 0..=MOVEMENT_ITEM_CAPACITY as u32 {
            movement.road_motion(
                &map,
                car.into(),
                RoadUserKind::Car,
                None,
                from,
                to,
                substep,
                None,
            );
        }
        movement.road_motion(
            &map,
            bus.into(),
            RoadUserKind::Bus,
            None,
            from,
            to,
            0,
            Some(run),
        );
        emit_entry(movement, &map, truck, lane, 0);
        let train = TrainID::default();
        let activation = super::super::freight::RailActivation {
            call: crate::economy::cargo::FreightCallKey {
                terminal: crate::economy::cargo::Endpoint {
                    soul: crate::SoulID::FreightStation(crate::FreightStationID::default()),
                    building: crate::map::BuildingID::default(),
                },
                train,
                epoch: 1,
                outside_gate: crate::map::BuildingID::default(),
            },
            inbound: false,
        };
        movement.track_motion(
            train,
            Traversable {
                kind: TraverseKind::Lane(lane),
                dir: TraverseDirection::Forward,
            },
            from,
            to,
            0,
            Some(activation),
            None,
        );
        movement.finish();
        drop(traffic);
        sim.movement_events(0, |read| {
            assert!(matches!(read, JournalRead::Reseed { .. }))
        });
        sim.freight_movement_events(0, |read| {
            let JournalRead::Changes(mut events) = read else { panic!("freight gap") };
            assert!(matches!(events.next(), Some((_, MovementEvent::Road(motion))) if motion.road_passage.is_some()));
            assert!(matches!(events.next(), Some((_, MovementEvent::Track { accepted, activation: Some(delivered), .. })) if accepted.freight_departed && *delivered == activation));
            assert!(events.next().is_none());
        });
        sim.passenger_departures(0, |read| {
            let JournalRead::Changes(mut events) = read else {
                panic!("passenger gap")
            };
            assert_eq!(events.next().unwrap().1.run, run);
            assert!(events.next().is_none());
        });
        sim.track_activity(0, |read| {
            let JournalRead::Changes(events) = read else {
                panic!("track gap")
            };
            assert_eq!(events.count(), 1);
        });
    }

    #[test]
    fn p12_b1_fix_retained_lane_drops_obsolete_contact() {
        let (sim, _, [lane, _], _) = city();
        let mut movement = MovementObservation::default();
        let stamp = sim.info_view_stamp();
        let owner = VehicleID::default();
        for step in 0..4 {
            if step == 2 {
                let mut map = sim.map_mut();
                map.lanes.get_mut(lane).unwrap().speed_limit *= 0.8;
                map.driving_graph_changed();
            }
            let map = sim.map();
            let current = ViewStamp {
                elapsed_tick: stamp.elapsed_tick + step,
                topology_revision: map.directed_route_revision(),
                ..stamp
            };
            movement.begin(&map, current);
            if step == 3 {
                movement.reset_route(owner.into());
            }
            // Each accepted step follows relocation off the same retained lane.
            emit_entry(&mut movement, &map, owner, lane, 0);
            movement.finish();
        }
        let JournalRead::Changes(events) = movement.events.read_after(0) else {
            panic!("journal gap")
        };
        assert_eq!(
            events
                .filter(|(_, e)| matches!(e, MovementEvent::Road(m) if m.road_passage.is_some()))
                .count(),
            4
        );
    }

    #[test]
    fn p12_b1_fix_disconnected_edit_preserves_completed_lane_history() {
        let (sim, _, [lane, _], _) = city();
        sim.set_info_observation(true);
        let start = sim.info_boundary().elapsed_tick;
        let calendar = sim.get_tick();
        for step in 0..=2 * TICKS_PER_MINUTE {
            *sim.write::<prototypes::GameTime>() =
                prototypes::GameTime::new(prototypes::Tick(calendar + step));
            let stamp = sim.info_view_stamp();
            let mut traffic = sim.write::<TrafficObservation>();
            traffic.movement.begin(&sim.map(), stamp);
            traffic.movement.finish();
        }
        let end = sim.traffic_completed_through();
        assert!(end > start);
        let interval = ObservedInterval {
            start_tick: end - TICKS_PER_MINUTE,
            end_tick: end,
            resolution: Resolution::Numeric,
            completeness: super::super::Completeness::Complete,
        };
        let read = || {
            sim.lane_flow(
                forward(lane),
                interval,
                None,
                &mut WorkMeter::new(Work::uniform(1024)),
            )
        };
        let before = read();
        assert_eq!(before.status, ReadStatus::Ready);
        sim.map_mut()
            .make_connection(
                MapProject::ground(vec3(68.0, 370.0, 0.0)),
                MapProject::ground(vec3(420.0, 370.0, 0.0)),
                None,
                &LanePatternBuilder::default().build(),
            )
            .unwrap();
        let new_lane = sim
            .map()
            .lanes()
            .keys()
            .find(|&id| sim.map().get(id).unwrap().points.first().y > 340.0)
            .unwrap();
        let time = *sim.read::<prototypes::GameTime>();
        // An ordinary paused publication has to keep the surviving key ready.
        let mut sim = sim;
        sim.apply_commands([&crate::WorldCommand::SetGameTime(time)]);
        for step in 0..=1 {
            *sim.write::<prototypes::GameTime>() =
                prototypes::GameTime::new(prototypes::Tick(calendar + 2 * TICKS_PER_MINUTE + step));
            let stamp = sim.info_view_stamp();
            let mut traffic = sim.write::<TrafficObservation>();
            if traffic.movement.begin(&sim.map(), stamp) {
                traffic.movement.finish();
            }
            drop(traffic);
            let page = sim.lane_flow(
                forward(lane),
                interval,
                None,
                &mut WorkMeter::new(Work::uniform(1024)),
            );
            assert_eq!(page.status, ReadStatus::Ready);
            assert_eq!(page.rows, before.rows);
            let page = sim.lane_flow(
                forward(new_lane),
                interval,
                None,
                &mut WorkMeter::new(Work::uniform(1024)),
            );
            assert!(page.rows.is_empty());
        }
    }

    #[test]
    fn p12_b1_fix_contact_on_a_long_lane_before_index_publication() {
        let (sim, _, [lane, _], _) = city();
        // Keep a valid traversal ID while installing a densely sampled centerline.
        let mut map = sim.map_mut();
        let original = map.get(lane).unwrap();
        let mut dense = original.clone();
        let start = original.points.first();
        let end = original.points.last();
        dense.points = (0..=200)
            .map(|i| start.lerp(end, i as f32 / 200.0))
            .collect::<Vec<_>>()
            .into();
        *map.lanes.get_mut(lane).unwrap() = dense;
        drop(map);
        let map = sim.map();
        let mut observed = MovementObservation::default();
        let stamp = sim.info_view_stamp();
        observed.maintain_geometry(&map, stamp, &mut WorkMeter::new(Work::uniform(0)));
        assert!(observed.geometry.lanes.get(&lane).is_none());
        emit_entry(&mut observed, &map, VehicleID::default(), lane, 0);
        observed.finish();
        for tick in stamp.elapsed_tick + 1..stamp.elapsed_tick + 10 {
            observed.begin(
                &map,
                ViewStamp {
                    elapsed_tick: tick,
                    ..stamp
                },
            );
            observed.finish();
        }
        let JournalRead::Changes(events) = observed.events.read_after(0) else {
            panic!("journal gap")
        };
        assert_eq!(
            events
                .filter(|(_, e)| matches!(e, MovementEvent::Road(m) if m.lane_entered.is_some()))
                .count(),
            1
        );
    }

    #[test]
    fn p12_b1_fix_yielded_unrouted_lookup_recovers_minute_coverage() {
        let (mut sim, _, [lane, unrelated], _) = city();
        let pos = sim.map().get(lane).unwrap().points.point_along(32.0);
        let car = spawn_driving_vehicle(&mut sim, VehicleKind::Car, Transform::new(pos)).unwrap();
        let stamp = sim.info_view_stamp();
        let tick = (stamp.elapsed_tick..stamp.elapsed_tick + 10)
            .find(|&tick| in_shard(car, tick))
            .unwrap();
        let mut observed = MovementObservation::default();
        let map = sim.map();
        let transit = sim.read::<Transit>();
        let minute = tick / TICKS_PER_MINUTE;
        for elapsed_tick in minute * TICKS_PER_MINUTE..=(minute + 1) * TICKS_PER_MINUTE {
            let at = ViewStamp {
                elapsed_tick,
                ..stamp
            };
            observed.begin(&map, at);
            if elapsed_tick == tick {
                observed.nearest_work = WorkMeter::new(Work::uniform(0));
                observed.sample_vehicle(&map, &transit, car, &sim.world.vehicles[car]);
            }
            observed.finish();
        }
        let end = ViewStamp {
            elapsed_tick: (minute + 1) * TICKS_PER_MINUTE,
            ..stamp
        };
        let row = observed
            .minute(end, FlowKey::Lane(forward(lane)), minute)
            .unwrap();
        assert_eq!(row.totals.presence_samples, 1);
        let quiet = observed
            .minute(end, FlowKey::Lane(forward(unrelated)), minute)
            .unwrap();
        assert_eq!(quiet.totals, TrafficTotals::default());
    }

    fn read_visible_piece(
        extension: usize,
        cold: bool,
        interleave: bool,
    ) -> (usize, LiveRoadSpeed) {
        let (sim, road, [lane, _], _) = city();
        let pos = {
            let mut map = sim.map_mut();
            let extend = |points: &mut geom::PolyLine3| {
                let end = points.last();
                points.extend((1..=extension).map(|i| end + vec3(10.0 * i as f32, 0.0, 0.0)));
            };
            extend(&mut map.roads.get_mut(road).unwrap().points);
            let lanes: Vec<_> = map.get(road).unwrap().lanes_iter().collect();
            for (id, _) in lanes {
                let points = &mut map.lanes.get_mut(id).unwrap().points;
                if points.first().x < points.last().x {
                    extend(points);
                } else {
                    points.reverse();
                    extend(points);
                    points.reverse();
                }
            }
            map.get(lane).unwrap().points.point_along(31.0)
        };
        let mut sim = sim;
        let car = spawn_driving_vehicle(&mut sim, VehicleKind::Car, Transform::new(pos)).unwrap();
        let route = Itinerary::route_between_lanes(
            prototypes::Tick(0),
            &sim.map(),
            (lane, 31.0),
            (lane, 85.0),
        )
        .unwrap();
        sim.world.vehicles[car].it = route;
        sim.world.vehicles[car].speed = Speed(6.0);
        if interleave {
            for i in 0..96 {
                let y = 310.0 + i as f32 * 15.0;
                sim.map_mut()
                    .make_connection(
                        MapProject::ground(vec3(68.0, y, 0.0)),
                        MapProject::ground(vec3(95.0, y, 0.0)),
                        None,
                        &LanePatternBuilder::default().build(),
                    )
                    .unwrap();
            }
        }
        sim.set_info_observation(true);
        while !cold {
            let mut meter = WorkMeter::new(Work::uniform(if interleave { 1 } else { 1024 }));
            sim.maintain_info_views(&mut meter);
            let movement = &sim.read::<TrafficObservation>().movement;
            if movement.geometry_refresh.ready(road, movement.revision) {
                break;
            }
            assert!(meter.work().count(WorkKind::Projection) > 0);
        }
        let piece = VisibleRoadPiece {
            road,
            bounds: Some(AABB3::new(pos - Vec3::splat(2.0), pos + Vec3::splat(2.0))),
        };
        sim.maintain_info_views(&mut WorkMeter::new(
            Work::uniform(128).with(WorkKind::Projection, 0),
        ));
        let read = || {
            let mut cursor = RoadReadCursor::default();
            let mut rows = Vec::new();
            for pages in 1..=256 {
                if interleave {
                    let stamp = sim.info_view_stamp();
                    while sim.info_view_stamp() == stamp {
                        sim.maintain_info_views(&mut WorkMeter::new(Work::uniform(1)));
                        if sim
                            .read::<TrafficObservation>()
                            .movement
                            .geometry_refresh
                            .all_roads_visited
                        {
                            break;
                        }
                    }
                }
                let page = sim.road_live_speed(
                    piece,
                    sim.info_boundary(),
                    &mut cursor,
                    &mut WorkMeter::new(Work::uniform(2).with(WorkKind::CopiedByte, 256)),
                );
                rows.extend(page.rows);
                if page.status == ReadStatus::Ready {
                    assert_eq!(rows.len(), 1);
                    if interleave {
                        assert!(
                            !sim.read::<TrafficObservation>()
                                .movement
                                .geometry_refresh
                                .all_roads_visited
                        );
                    }
                    if cold {
                        let movement = &sim.read::<TrafficObservation>().movement;
                        assert!(!movement.geometry_refresh.ready(road, movement.revision));
                    }
                    return (pages, rows[0]);
                }
            }
            panic!("a fixed clip exceeded its page grant");
        };
        let initial = read();
        if cold {
            let mut map = sim.map_mut();
            map.lanes.get_mut(lane).unwrap().speed_limit *= 0.8;
            map.driving_graph_changed();
            drop(map);
            let edited = read();
            assert_eq!(edited.1.position, initial.1.position);
            assert_ne!(edited.1.speed.posted_ratio, initial.1.speed.posted_ratio);
        }
        initial
    }

    #[test]
    fn p12_b1_fix_visible_piece_pages_ignore_offscreen_length() {
        let (short, a) = read_visible_piece(0, false, false);
        let (long, b) = read_visible_piece(4096, false, false);
        assert_eq!(a, b);
        assert!(long <= short + 40, "{short} pages vs {long}");
    }

    #[test]
    fn p12_b1_round3_paused_visible_pages_survive_background_publications() {
        read_visible_piece(0, false, true);
    }

    #[test]
    fn p12_b1_round3_cold_and_edited_long_clips_publish_before_offscreen_geometry() {
        let (short, a) = read_visible_piece(0, true, false);
        let (long, b) = read_visible_piece(4096, true, false);
        assert_eq!(a, b);
        assert!(long <= short + 40, "{short} pages vs {long}");
    }

    #[test]
    fn p12_b1_fix_last_shard_owner_uses_normal_movement_pass() {
        let (mut sim, _, [lane, _], _) = city();
        let start = sim.info_boundary().elapsed_tick;
        let pos = sim.map().get(lane).unwrap().points.point_along(40.0);
        let car = loop {
            let spawn_pos = pos + vec3(0.0, 0.0, sim.world.vehicles.len() as f32 * 8.0);
            let car = spawn_driving_vehicle(&mut sim, VehicleKind::Car, Transform::new(spawn_pos))
                .unwrap();
            if in_shard(car, start + 9) {
                break car;
            }
            sim.world.vehicles[car].vehicle.state = VehicleState::ParkedOffRoad;
        };
        let route = Itinerary::route_between_lanes(
            prototypes::Tick(0),
            &sim.map(),
            (lane, 40.0),
            (lane, 100.0),
        )
        .unwrap();
        sim.world.vehicles[car].it = route;
        sim.world.vehicles[car].trans.pos = pos;
        sim.set_info_observation(true);
        let calendar = sim.get_tick();
        let mut schedule = Simulation::schedule();
        schedule.retain_systems(|name| name == "itinerary_update");
        for step in 0..=9 {
            *sim.write::<prototypes::GameTime>() =
                prototypes::GameTime::new(prototypes::Tick(calendar + step));
            schedule.execute(&mut sim);
            let sample = sim.lane_current_sample(forward(lane));
            if step < 9 {
                assert_eq!(sample, super::super::Sample::Missing);
            } else {
                assert!(
                    matches!(sample, super::super::Sample::Covered(row) if row.totals.presence_samples == 1)
                );
            }
        }
    }

    #[test]
    fn p12_b1_fix_scheduled_fire_indexes_late_crew_writes() {
        use crate::souls::service_dispatch::{service_station, ServiceTripPhase};
        let (mut ctx, station, _, crew) = crate::tests::p9_fire::staffed_fire_at_alarm();
        for _ in 0..400 {
            crate::transportation::spawn_fire_truck(
                &mut ctx.g,
                Transform::new(vec3(200.0, 280.0, 0.0)),
            );
        }
        ctx.g.set_info_observation(true);
        let before = ctx.g.info_boundary();
        ctx.g
            .maintain_info_views(&mut WorkMeter::new(Work::uniform(1)));
        assert_ne!(ctx.g.road_index_complete_through(), Some(before));
        let schedule = Simulation::schedule();
        let mut after_movement = false;
        let mut dispatched = false;
        schedule.execute_observed(&mut ctx.g, |system, sim| {
            if system == "itinerary_update" {
                after_movement = true;
                assert!(crew
                    .iter()
                    .all(|id| sim.world.humans[*id].location != Location::Outside));
            }
            if system == "dispatch_fire" {
                assert!(after_movement);
                assert_eq!(
                    service_station(sim, station).unwrap().phase,
                    Some(ServiceTripPhase::Boarding)
                );
                assert!(crew
                    .iter()
                    .all(|id| sim.world.humans[*id].location == Location::Outside));
                dispatched = true;
            }
        });
        assert!(dispatched);
        ctx.g
            .maintain_info_views(&mut WorkMeter::new(Work::uniform(1)));
        assert_ne!(
            ctx.g.road_index_complete_through(),
            Some(ctx.g.info_boundary())
        );
        ctx.g
            .maintain_info_views(&mut WorkMeter::new(Work::uniform(2048)));
        assert_eq!(
            ctx.g.road_index_complete_through(),
            Some(ctx.g.info_boundary())
        );
        let index = ctx.g.read::<TrafficObservation>();
        for id in crew {
            let owner = Owner::Human(id);
            let pose = owner.pose(&ctx.g.world).unwrap();
            assert!(index.poses.cells[&pose.cell].contains(&owner));
        }
    }

    #[test]
    fn p12_b1_committed_contacts_keep_road_passages_across_lane_changes() {
        let (mut sim, road, [inner, outer], opposite) = city();
        let start = sim.map().get(inner).unwrap().points.point_along(30.0);
        let id = spawn_driving_vehicle(&mut sim, VehicleKind::Car, Transform::new(start)).unwrap();
        let map = sim.map();
        let mut movement = MovementObservation::default();
        movement.begin(&map, sim.info_view_stamp());
        let traversal = |lane, dir| {
            Some(Traversable {
                kind: TraverseKind::Lane(lane),
                dir,
            })
        };
        let emit = |movement: &mut MovementObservation,
                    lane: LaneID,
                    dir,
                    substep,
                    distance: f32,
                    delta: f32| {
            let from = map.get(lane).unwrap().points.point_along(distance);
            let to = map.get(lane).unwrap().points.point_along(distance + delta);
            movement.road_motion(
                &map,
                id.into(),
                RoadUserKind::Car,
                traversal(lane, dir),
                from,
                to,
                substep,
                None,
            );
        };
        use TraverseDirection::{Backward, Forward};
        // Initial contact is seeded, and a stationary unpark emits nothing.
        emit(&mut movement, inner, Forward, 0, 30.0, 1.0);
        movement.arm_unpark(id);
        emit(&mut movement, inner, Forward, 1, 31.0, 0.0);
        emit(&mut movement, inner, Forward, 2, 31.0, 1.0);
        emit(&mut movement, outer, Forward, 3, 32.0, 1.0);
        emit(&mut movement, inner, Forward, 4, 33.0, 1.0);
        emit(&mut movement, opposite, Forward, 5, 33.0, 1.0);
        emit(&mut movement, opposite, Backward, 6, 34.0, -1.0);

        movement.finish();
        let JournalRead::Changes(events) = movement.events.read_after(0) else {
            panic!("journal gap")
        };
        let mut lanes = Vec::new();
        let mut roads = Vec::new();
        for (_, event) in events {
            if let MovementEvent::Road(motion) = event {
                lanes.extend(
                    motion
                        .lane_entered
                        .map(|entry| (entry.lane.lane, entry.lane.direction, entry.substep)),
                );
                roads.extend(
                    motion
                        .road_passage
                        .map(|entry| (entry.road.road, entry.road.direction, entry.substep)),
                );
            }
        }
        assert_eq!(
            lanes,
            [
                (inner, Forward, 2),
                (outer, Forward, 3),
                (inner, Forward, 4),
                (opposite, Forward, 5),
                (opposite, Backward, 6)
            ]
        );
        assert_eq!(
            roads,
            [(road, Forward, 2), (road, Backward, 5), (road, Forward, 6)]
        );
    }

    #[test]
    fn p12_b1_shards_keep_a_local_queue_next_to_fast_traffic() {
        let (mut sim, _, [stopped_lane, dwell_lane], fast_lane) = city();
        let actor = |sim: &mut Simulation, lane: LaneID, offset, kind| {
            let pos = {
                let map = sim.map();
                map.get(lane).unwrap().points.point_along(offset)
            };
            let v = spawn_driving_vehicle(sim, kind, Transform::new(pos)).unwrap();
            let car = &mut sim.world.vehicles[v];
            car.it = {
                let map = sim.resources.read::<Map>();
                Itinerary::route_between_lanes(
                    prototypes::Tick(0),
                    &map,
                    (lane, offset),
                    (lane, offset + 10.0),
                )
                .unwrap()
            };
            car.vehicle.max_speed_multiplier = 1.0;
            v
        };
        let stopped = actor(&mut sim, stopped_lane, 41.0, VehicleKind::Car);
        let fast = actor(&mut sim, fast_lane, 80.0, VehicleKind::Truck);
        let dwelling = actor(&mut sim, dwell_lane, 55.0, VehicleKind::Bus);
        let limit = sim.map().get(fast_lane).unwrap().speed_limit;
        sim.world.vehicles[fast].speed = Speed(1.25 * limit);
        sim.world.vehicles[dwelling].speed = Speed(f32::NAN);
        sim.write::<Transit>().runs.insert(
            dwelling,
            crate::map_dynamic::BusRun {
                line: Default::default(),
                next_stop_idx: 0,
                dwell_until: Some(prototypes::Tick(500)),
                leg_started: prototypes::Tick(0),
                failures: 0,
            },
        );
        sim.set_info_observation(true);
        let start = sim.info_boundary().elapsed_tick;
        let calendar = sim.get_tick();
        let directed = |lane| DirectedLane {
            lane,
            direction: TraverseDirection::Forward,
        };
        for step in 0..=300 {
            *sim.write::<prototypes::GameTime>() =
                prototypes::GameTime::new(prototypes::Tick(calendar + step));
            let stamp = sim.info_view_stamp();
            let map = sim.map();
            let transit = sim.read::<Transit>();
            let mut traffic = sim.write::<TrafficObservation>();
            traffic.movement.begin(&sim.map(), stamp);
            for id in [stopped, fast, dwelling] {
                traffic
                    .movement
                    .sample_vehicle(&map, &transit, id, &sim.world.vehicles[id]);
            }
            traffic.movement.finish();
            drop(traffic);
            // The lone stopped owner may be in the last shard.
            if step == 0 && !in_shard(stopped, start) {
                assert_eq!(
                    sim.lane_current_sample(directed(stopped_lane)),
                    super::super::Sample::Missing
                );
            }
        }
        let end = sim.traffic_completed_through();
        let window = ObservedInterval {
            start_tick: end - 200,
            end_tick: end,
            resolution: Resolution::Numeric,
            completeness: super::super::Completeness::Complete,
        };
        for (lane, motion, stopped_count, effective, posted) in [
            (stopped_lane, 10, 10, 0, 0),
            (fast_lane, 10, 0, 10_000_000, 12_500_000),
            (dwell_lane, 0, 0, 0, 0),
        ] {
            let rows = sim.lane_flow(
                directed(lane),
                window,
                None,
                &mut WorkMeter::new(Work::uniform(1024)),
            );
            assert_eq!(rows.status, ReadStatus::Ready);
            assert_eq!(rows.rows.len(), 2);
            for row in rows.rows {
                assert_eq!(row.covered_ticks, 100);
                assert_eq!(row.totals.presence(row.covered_ticks), Some(1.0));
                assert_eq!(row.totals.motion_samples, motion);
                assert_eq!(row.totals.stopped_samples, stopped_count);
                assert_eq!(row.totals.effective_ratio_millionths, effective);
                assert!((row.totals.posted_ratio_millionths as i128 - posted).abs() <= 10);
            }
        }
        let slow = sim.queue_bins(
            directed(stopped_lane),
            None,
            &mut WorkMeter::new(Work::uniform(1024)),
        );
        assert_eq!(
            slow.rows,
            [QueueBin {
                lane: directed(stopped_lane),
                from_meters: 32.0,
                to_meters: 64.0
            }]
        );
        let quick = sim.queue_bins(
            directed(fast_lane),
            None,
            &mut WorkMeter::new(Work::uniform(1024)),
        );
        assert!(quick.rows.is_empty());
    }
}
