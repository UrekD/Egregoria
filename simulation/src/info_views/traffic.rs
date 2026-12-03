//! Runtime movement observations and boundary-pinned reads of current road users.

use std::collections::{BTreeMap, BTreeSet};
use std::ops::Bound::{Excluded, Unbounded};
use std::task::Poll;

use geom::{Segment3, Vec3, AABB, AABB3};
use ordered_float::OrderedFloat;
use slotmapd::Key;

use super::{
    BoundaryStamp, CursorPosition, PartialReason, ReadCursor, ReadPage, ReadStatus, Resolution,
    UnavailableReason, ViewStamp, WorkKind, WorkMeter,
};
use crate::map::{
    Lane, LaneID, LaneKind, Map, ParkingSpotID, ProjectFilter, ProjectKind, Road, RoadID,
    SpatialPickCursor, Traversable, TraverseDirection, TraverseKind,
};
use crate::map_dynamic::Transit;
use crate::transportation::traffic_metrics::{
    is_dwelling, speed_observation, SpeedObservation, LANE_SEARCH_RADIUS,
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
        if traffic.movement.begin(stamp) {
            Some(traffic)
        } else {
            None
        }
    }

    pub(crate) fn maintain(
        &mut self,
        world: &World,
        stamp: ViewStamp,
        meter: &mut WorkMeter,
    ) -> bool {
        let before = self.poses.revision;
        let old_complete = self.poses.complete_through;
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
                return self.poses.revision != before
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

        self.movement.retire_old_contacts(meter);
        self.poses.complete_through = (self.poses.humans_seeded
            && self.poses.vehicles_seeded
            && humans.changed.is_empty()
            && vehicles.changed.is_empty())
        .then_some(stamp.boundary());
        self.poses.revision != before || self.poses.complete_through != old_complete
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
}

impl RoadUserCounts {
    fn add(&mut self, kind: RoadUserKind) {
        let count = match kind {
            RoadUserKind::Car => &mut self.cars,
            RoadUserKind::Truck => &mut self.trucks,
            RoadUserKind::Bus => &mut self.buses,
            RoadUserKind::Pedestrian => &mut self.pedestrians,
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

struct RoadQuery {
    stamp: ViewStamp,
    index_revision: u64,
    owner_revision: (u64, u64),
    parking_revision: u64,
    road: RoadID,
    piece: Option<AABB3>,
    speeds_only: bool,
    point: usize,
    bounds: Option<AABB>,
    lane_index: usize,
    lane: Option<(LaneID, LaneKind)>,
    segment: usize,
    slice: u32,
    slice_count: u32,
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
    ) -> Self {
        Self {
            stamp,
            index_revision,
            owner_revision,
            parking_revision,
            road,
            piece,
            speeds_only,
            point: 0,
            bounds: None,
            lane_index: 0,
            lane: None,
            segment: 0,
            slice: 0,
            slice_count: 0,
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
        index: &CurrentPoses,
        meter: &mut WorkMeter,
    ) -> Poll<Option<Owner>> {
        // Match the legacy road-bounds rejection for route-less drivers.
        while let Some(&point) = road.points.get(self.point) {
            if !meter.spend(WorkKind::Expansion, 1) {
                return Poll::Pending;
            }
            let at = AABB::new_ll_ur(point.xy(), point.xy());
            self.bounds = Some(self.bounds.map_or(at, |bounds| bounds.union(at)));
            self.point += 1;
        }

        loop {
            let (id, kind) = match self.lane {
                Some(lane) => lane,
                None => {
                    let Some(lane) = road.lanes_iter().nth(self.lane_index) else {
                        return Poll::Ready(None);
                    };
                    if !meter.spend(WorkKind::Expansion, 1) {
                        return Poll::Pending;
                    }
                    self.lane = Some(lane);
                    lane
                }
            };
            let Some(lane) = map.get(id) else {
                self.advance_lane();
                continue;
            };
            if kind == LaneKind::Parking {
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
            let n = lane.points.n_points();
            if self.segment >= n.saturating_sub(1).max(1) {
                self.advance_lane();
                continue;
            }
            if self.cells.is_none() {
                if !meter.spend(WorkKind::Projection, 1) {
                    return Poll::Pending;
                }
                let a = lane.points[self.segment];
                let b = lane.points[(self.segment + 1).min(n - 1)];
                let slices = (a.distance(b) / CELL_METERS).ceil().max(1.0) as u32;
                self.slice_count = slices;
                let start = a.lerp(b, self.slice as f32 / slices as f32);
                let end = a.lerp(b, (self.slice + 1) as f32 / slices as f32);
                self.cells = Some(Cells::new(start, end, kind.width() * 0.5, self.piece));
            }
            let cells = self.cells.as_mut().unwrap();
            let Some(key) = cells.current else {
                self.slice += 1;
                self.cells = None;
                if self.slice == self.slice_count {
                    self.advance_segment();
                }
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
    }
}

#[derive(Default)]
struct LaneProjection {
    segment: usize,
    distance_before: f32,
    best: Option<(OrderedFloat<f32>, f32, f32)>,
}

impl LaneProjection {
    /// Match PolyLine3's XY tie-break and its two-point 3D special case.
    fn finish(&mut self, lane: &Lane, pos: Vec3, meter: &mut WorkMeter) -> Poll<(f32, f32)> {
        let points = &lane.points;
        let n = points.n_points();
        while self.segment < n.saturating_sub(1).max(1) {
            if !meter.spend(WorkKind::Projection, 1) {
                return Poll::Pending;
            }
            let a = points[self.segment];
            let b = points[(self.segment + 1).min(n - 1)];
            let segment = Segment3::new(a, b);
            let projected = if n <= 2 {
                segment.project(pos)
            } else {
                a + (b - a) * segment.flatten().project_t(pos.xy())
            };
            let rank = OrderedFloat((pos - projected).xy().mag());
            if self.best.is_none_or(|(best, _, _)| rank < best) {
                self.best = Some((
                    rank,
                    pos.distance2(projected),
                    self.distance_before + a.distance(projected),
                ));
            }
            self.distance_before += a.distance(b);
            self.segment += 1;
        }
        let (_, distance, offset) = self.best.unwrap();
        Poll::Ready((distance, offset))
    }
}

struct NearestDriving {
    spatial: SpatialPickCursor,
    visited: BTreeSet<RoadID>,
    road: Option<RoadID>,
    point: usize,
    in_range: bool,
    lane_index: usize,
    lane: Option<(LaneID, LaneProjection)>,
    best: Option<(OrderedFloat<f32>, LaneID)>,
}

impl NearestDriving {
    fn new(pos: Vec3) -> Option<Self> {
        let bounds = AABB::new_ll_ur(pos.xy(), pos.xy()).expand(LANE_SEARCH_RADIUS);
        Some(Self {
            spatial: SpatialPickCursor::new(bounds)?,
            visited: BTreeSet::new(),
            road: None,
            point: 0,
            in_range: false,
            lane_index: 0,
            lane: None,
            best: None,
        })
    }

    fn finish(
        &mut self,
        map: &Map,
        pos: Vec3,
        meter: &mut WorkMeter,
    ) -> Poll<Option<(LaneID, f32)>> {
        loop {
            let Some(road_id) = self.road else {
                let next = match self
                    .spatial
                    .next(map.spatial_map(), ProjectFilter::ROAD, meter)
                {
                    Poll::Pending => return Poll::Pending,
                    Poll::Ready(Some(ProjectKind::Road(id))) => id,
                    Poll::Ready(_) => {
                        return Poll::Ready(self.best.map(|(distance, id)| (id, distance.0)));
                    }
                };
                if self.visited.insert(next) {
                    self.road = Some(next);
                    self.point = 0;
                    self.lane_index = 0;
                    self.in_range = false;
                }
                continue;
            };
            let Some(road) = map.get(road_id) else {
                self.road = None;
                continue;
            };
            // Same BoldLine/circle test as Map::nearest_lane, split into
            // primitive segment tests so very long roads cannot stall a page.
            let points = &road.points;
            let n = points.n_points();
            while !self.in_range && self.point < n.saturating_sub(1).max(1) {
                if !meter.spend(WorkKind::Projection, 1) {
                    return Poll::Pending;
                }
                let a = points[self.point].xy();
                let b = points[(self.point + 1).min(n - 1)].xy();
                let projected = geom::Segment { src: a, dst: b }.project(pos.xy());
                self.in_range = projected.is_close(pos.xy(), road.width * 0.5 + LANE_SEARCH_RADIUS);
                self.point += 1;
            }
            if !self.in_range {
                self.road = None;
                continue;
            }
            if let Some((id, projection)) = &mut self.lane {
                let Some(lane) = map.get(*id) else {
                    self.lane = None;
                    continue;
                };
                let Poll::Ready((distance, _)) = projection.finish(lane, pos, meter) else {
                    return Poll::Pending;
                };
                let candidate = (OrderedFloat(distance), *id);
                if self.best.is_none_or(|best| candidate < best) {
                    self.best = Some(candidate);
                }
                self.lane = None;
                continue;
            }
            let Some((id, kind)) = road.lanes_iter().nth(self.lane_index) else {
                self.road = None;
                continue;
            };
            if !meter.spend(WorkKind::Expansion, 1) {
                return Poll::Pending;
            }
            self.lane_index += 1;
            if kind == LaneKind::Driving {
                self.lane = Some((id, LaneProjection::default()));
            }
        }
    }
}

enum ContactProbe {
    Lane(LaneID, TraverseDirection, LaneProjection),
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
            ContactProbe::Lane(id, traversal.dir, LaneProjection::default())
        } else if matches!(owner, Owner::Vehicle(_))
            && query.bounds.is_some_and(|bounds| {
                bounds
                    .expand(road.width * 0.5)
                    .contains_within(pos.xy(), LANE_SEARCH_RADIUS)
            })
        {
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
        road: &Road,
        meter: &mut WorkMeter,
    ) -> Poll<Option<RoadUser>> {
        let (lane, direction) = match &mut self.contact {
            ContactProbe::Lane(id, direction, projection) => {
                let lane = map.get(*id).unwrap();
                let Poll::Ready((distance, _)) = projection.finish(lane, self.pos, meter) else {
                    return Poll::Pending;
                };
                if distance > (lane.kind.width() * 0.5).powi(2) || !distance.is_finite() {
                    return Poll::Ready(None);
                }
                (lane, *direction)
            }
            ContactProbe::Nearest(nearest) => {
                let Poll::Ready(selected) = nearest.finish(map, self.pos, meter) else {
                    return Poll::Pending;
                };
                let Some((id, distance)) = selected else {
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
    }
}

impl Simulation {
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
            query.stamp != stamp
                || query.road != piece.road
                || query.index_revision != index.revision
                || query.owner_revision != owner_revision
                || query.parking_revision != parking_revision
                || query.speeds_only != speeds_only
                || query.piece.map(|b| (b.ll, b.ur)) != piece.bounds.map(|b| (b.ll, b.ur))
        }) {
            cursor.query = Some(RoadQuery::new(
                stamp,
                index.revision,
                owner_revision,
                parking_revision,
                piece.road,
                piece.bounds,
                speeds_only,
            ));
        }
        let query = cursor.query.as_mut().unwrap();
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
                match probe.finish(self.world(), &map, &transit, road, meter) {
                    Poll::Pending => break,
                    Poll::Ready(row) => {
                        query.row = row;
                        query.probe = None;
                        continue;
                    }
                }
            }
            match query.next_owner(&map, road, index, meter) {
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

use super::history::{
    capture_credits, logical_chunk, COMPLETED_MINUTES, LOGICAL_CHUNKS, TICKS_PER_MINUTE,
};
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

#[derive(Default)]
struct Coverage {
    ticks: u64,
    gap: bool,
}

struct TrafficChunk {
    meter: WorkMeter,
    rows: BTreeMap<FlowKey, TrafficTotals>,
    lost: bool,
}

impl Default for TrafficChunk {
    fn default() -> Self {
        Self {
            meter: WorkMeter::new(Work::uniform(capture_credits(Resolution::Numeric))),
            rows: BTreeMap::new(),
            lost: false,
        }
    }
}

impl TrafficChunk {
    fn charge(&mut self, kind: WorkKind) -> bool {
        if self.lost {
            return false;
        }
        self.lost = !self.meter.spend(kind, 1);
        !self.lost
    }
}

#[derive(Clone, Copy)]
struct Contact {
    lane: DirectedLane,
    road: DirectedRoad,
    on_turn: bool,
}

pub(crate) struct MovementObservation {
    stamp: Option<ViewStamp>,
    valid_from: u64,
    epoch: u64,
    finished: Option<(u64, u64)>,
    contact_epoch: u64,
    contacts: BTreeMap<(u64, Owner), Contact>,
    armed: BTreeSet<(u64, VehicleID)>,
    events: ChangeJournal<MovementEvent>,
    tracks: ChangeJournal<TrackMotion>,
    coverage: BTreeMap<u64, Coverage>,
    rows: BTreeMap<(u64, u64, FlowKey), TrafficTotals>,
    chunks: BTreeMap<u16, TrafficChunk>,
}

impl Default for MovementObservation {
    fn default() -> Self {
        Self {
            stamp: None,
            valid_from: 0,
            epoch: 0,
            finished: None,
            contact_epoch: 0,
            contacts: BTreeMap::new(),
            armed: BTreeSet::new(),
            events: ChangeJournal::new(JOURNAL_CAPACITY),
            tracks: ChangeJournal::new(JOURNAL_CAPACITY),
            coverage: BTreeMap::new(),
            rows: BTreeMap::new(),
            chunks: BTreeMap::new(),
        }
    }
}

impl MovementObservation {
    fn sync(&mut self, stamp: ViewStamp) {
        let old = self.stamp.replace(stamp);
        if old.is_none_or(|old| {
            old.source_epoch != stamp.source_epoch
                || old.map_identity != stamp.map_identity
                || old.topology_revision != stamp.topology_revision
        }) {
            self.epoch += 1;
            self.valid_from = stamp.elapsed_tick;
            self.coverage.clear();
        }
        if old.is_some_and(|old| {
            old.source_epoch != stamp.source_epoch || old.map_identity != stamp.map_identity
        }) {
            self.contact_epoch += 1;
            self.events = ChangeJournal::new(JOURNAL_CAPACITY);
            self.tracks = ChangeJournal::new(JOURNAL_CAPACITY);
        }
    }

    fn chunk<K: Key>(&mut self, id: K) -> &mut TrafficChunk {
        let slot = id.data().as_ffi() as u32 as u64;
        self.chunks.entry(logical_chunk(slot)).or_default()
    }

    pub(crate) fn begin(&mut self, stamp: ViewStamp) -> bool {
        self.sync(stamp);
        debug_assert!(self.chunks.is_empty());
        self.finished != Some((self.epoch, stamp.elapsed_tick))
    }

    pub(crate) fn finish(&mut self) {
        let tick = self.stamp.unwrap().elapsed_tick;
        self.finished = Some((self.epoch, tick));
        let minute = tick / TICKS_PER_MINUTE;
        let cutoff = minute.saturating_sub(COMPLETED_MINUTES);
        self.coverage.retain(|number, _| *number >= cutoff);
        let covered = self.coverage.entry(minute).or_default();
        covered.ticks += 1;
        for chunk in std::mem::take(&mut self.chunks).into_values() {
            if chunk.lost {
                covered.gap = true;
                continue;
            }
            for (key, value) in chunk.rows {
                let total = self.rows.entry((self.epoch, minute, key)).or_default();
                if let Some(merged) = total.checked_merge(value) {
                    *total = merged;
                } else {
                    covered.gap = true;
                }
            }
        }
        // A sparse row costs one retirement credit regardless of city size.
        for _ in 0..(u32::from(LOGICAL_CHUNKS) * capture_credits(Resolution::Numeric)) {
            if self
                .rows
                .first_key_value()
                .is_none_or(|(&(epoch, number, _), _)| epoch == self.epoch && number >= cutoff)
            {
                break;
            }
            self.rows.pop_first();
        }
    }

    pub(crate) fn arm_unpark(&mut self, id: VehicleID) {
        self.contacts
            .remove(&(self.contact_epoch, Owner::Vehicle(id)));
        self.armed.insert((self.contact_epoch, id));
    }

    fn retire(&mut self, owner: Owner, world: &World) {
        if owner
            .pose(world)
            .is_none_or(|pose| pose.traversal.is_none() || pose.parking.is_some())
        {
            self.contacts.remove(&(self.contact_epoch, owner));
        }
        if let Owner::Vehicle(id) = owner {
            if !world.vehicles.contains_key(id) {
                self.armed.remove(&(self.contact_epoch, id));
            }
        }
    }

    fn retire_old_contacts(&mut self, meter: &mut WorkMeter) {
        while self
            .contacts
            .first_key_value()
            .is_some_and(|(&(epoch, _), _)| epoch < self.contact_epoch)
        {
            if !meter.spend(WorkKind::Retire, 1) {
                return;
            }
            self.contacts.pop_first();
        }
        while self
            .armed
            .first()
            .is_some_and(|&(epoch, _)| epoch < self.contact_epoch)
        {
            if !meter.spend(WorkKind::Retire, 1) {
                return;
            }
            self.armed.pop_first();
        }
    }

    pub(crate) fn road_motion(
        &mut self,
        map: &Map,
        owner: AnyEntity,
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
        let owner = match owner {
            AnyEntity::VehicleID(id) => Owner::Vehicle(id),
            AnyEntity::HumanID(id) => Owner::Human(id),
            _ => return,
        };
        let stamp = self.stamp.unwrap();
        let event = CommittedMovement {
            boundary: stamp.boundary(),
            owner: owner.entity(),
            traversal,
            substep,
            from,
            to,
            freight_departed: false,
        };

        let (lane_entered, road_passage) = self.road_contact(map, owner, mode, event);
        let departure = run.map(|run| DepartureMotion {
            run,
            accepted: event,
        });
        self.events.publish(MovementEvent::Road(RoadMotion {
            accepted: event,
            departure,
            lane_entered,
            road_passage,
        }));
    }

    fn road_contact(
        &mut self,
        map: &Map,
        owner: Owner,
        mode: RoadUserKind,
        event: CommittedMovement,
    ) -> (Option<LaneEntered>, Option<RoadPassage>) {
        let Some(traversal) = event.traversal else {
            // Local joins have no directed lane yet.
            return (None, None);
        };
        let owner_key = (self.contact_epoch, owner);
        let id = match traversal.kind {
            TraverseKind::Lane(id) => id,
            TraverseKind::Turn(turn) => {
                match self.contacts.entry(owner_key) {
                    std::collections::btree_map::Entry::Occupied(mut last) => {
                        last.get_mut().on_turn = true;
                    }
                    std::collections::btree_map::Entry::Vacant(slot) => {
                        let origin = if traversal.dir == TraverseDirection::Forward {
                            turn.src
                        } else {
                            turn.dst
                        };
                        if let Some(lane) = map.get(origin) {
                            let direction = if lane.dst == turn.parent {
                                TraverseDirection::Forward
                            } else {
                                TraverseDirection::Backward
                            };
                            slot.insert(Contact {
                                lane: DirectedLane {
                                    lane: origin,
                                    direction,
                                },
                                road: directed_road(map, lane, direction),
                                on_turn: true,
                            });
                        }
                    }
                }
                return (None, None);
            }
        };
        let Some(lane) = map.get(id) else {
            return (None, None);
        };
        let eligible = match mode {
            RoadUserKind::Pedestrian => lane.kind == LaneKind::Walking,
            _ => matches!(lane.kind, LaneKind::Driving | LaneKind::Bus),
        };
        if !eligible {
            return (None, None);
        }
        let directed = DirectedLane {
            lane: id,
            direction: traversal.dir,
        };
        let road = directed_road(map, lane, directed.direction);
        let previous = self
            .contacts
            .get(&owner_key)
            .copied()
            .filter(|contact| map.get(contact.lane.lane).is_some());
        if previous.is_some_and(|contact| contact.lane == directed && !contact.on_turn) {
            return (None, None);
        }
        let chunk = match owner {
            Owner::Human(id) => self.chunk(id),
            Owner::Vehicle(id) => self.chunk(id),
        };
        if !chunk.charge(WorkKind::Membership) {
            return (None, None);
        }
        let work = (lane.points.n_points() as u32).saturating_mul(4);
        if !chunk.meter.spend(WorkKind::Projection, work) {
            chunk.lost = true;
            return (None, None);
        }
        if !crate::map_dynamic::movement_reaches_lane(lane, event.from, event.to) {
            return (None, None);
        }
        let armed =
            matches!(owner, Owner::Vehicle(id) if self.armed.remove(&(self.contact_epoch, id)));
        let seed = previous.is_none()
            && !armed
            && crate::transportation::traffic_metrics::within_lane(lane, event.from);
        self.contacts.insert(
            owner_key,
            Contact {
                lane: directed,
                road,
                on_turn: false,
            },
        );
        if seed {
            return (None, None);
        }
        let tick = event.boundary.elapsed_tick;
        let entry = LaneEntered {
            owner: event.owner,
            lane: directed,
            mode,
            tick,
            substep: event.substep,
        };
        let passage = previous
            .is_none_or(|contact| {
                contact.road != road || (contact.on_turn && contact.lane == directed)
            })
            .then_some(RoadPassage {
                owner: event.owner,
                road,
                tick,
                substep: event.substep,
            });

        let chunk = match owner {
            Owner::Human(id) => self.chunk(id),
            Owner::Vehicle(id) => self.chunk(id),
        };
        chunk
            .rows
            .entry(FlowKey::Lane(directed))
            .or_default()
            .lane_entries += 1;
        if passage.is_some() {
            chunk
                .rows
                .entry(FlowKey::Road(road))
                .or_default()
                .road_passages += 1;
        }
        (Some(entry), passage)
    }

    pub(crate) fn track_motion(
        &mut self,
        train: TrainID,
        traversal: Traversable,
        from: Vec3,
        to: Vec3,
        substep: u32,
        freight_departed: bool,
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
        self.tracks.publish(motion);
        let accepted = CommittedMovement {
            boundary,
            owner: train.into(),
            traversal: Some(traversal),
            substep,
            from,
            to,
            freight_departed,
        };
        let departure = run.map(|run| DepartureMotion { run, accepted });
        self.events.publish(MovementEvent::Track {
            accepted,
            motion,
            departure,
        });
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
        let chunk = self.chunk(vehicle);
        if !chunk.charge(WorkKind::Membership) {
            return;
        }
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
            match nearest.finish(map, pos, &mut chunk.meter) {
                Poll::Pending => {
                    chunk.lost = true;
                    return;
                }
                Poll::Ready(None) => return,
                Poll::Ready(Some((id, _))) => (id, TraverseDirection::Forward),
            }
        };
        let Some(lane) = map
            .get(id)
            .filter(|lane| matches!(lane.kind, LaneKind::Driving | LaneKind::Bus))
        else {
            return;
        };
        let witness = match LaneProjection::default().finish(lane, pos, &mut chunk.meter) {
            Poll::Pending => {
                chunk.lost = true;
                return;
            }
            Poll::Ready((distance, offset)) if distance <= (lane.kind.width() * 0.5).powi(2) => {
                Some(offset)
            }
            // The reservation certifies lane presence even from an off-lane pose.
            Poll::Ready(_) if pose.parking.is_some() => None,
            Poll::Ready(_) => return,
        };
        let speed = (!is_dwelling(transit, vehicle, ent))
            .then(|| speed_observation(ent, lane))
            .flatten();
        let directed = DirectedLane {
            lane: id,
            direction: dir,
        };
        chunk.lost |= chunk
            .rows
            .entry(FlowKey::Lane(directed))
            .or_default()
            .observe(speed)
            .is_none();
        if let Some(offset) = witness {
            let offset = if dir == TraverseDirection::Forward {
                offset
            } else {
                lane.points.length() - offset
            };
            let bin = queue_bin_index(lane.points.length(), offset);
            chunk.lost |= chunk
                .rows
                .entry(FlowKey::Bin(directed, bin))
                .or_default()
                .observe(speed)
                .is_none();
        }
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
        let TraverseKind::Lane(id_lane) = traversal.kind else {
            return;
        };
        let Some(lane) = map
            .get(id_lane)
            .filter(|lane| lane.kind == LaneKind::Walking)
        else {
            return;
        };
        let chunk = self.chunk(id);
        if !chunk.charge(WorkKind::Membership) {
            return;
        }
        match LaneProjection::default().finish(lane, human.trans.pos, &mut chunk.meter) {
            Poll::Pending => chunk.lost = true,
            Poll::Ready((distance, _)) if distance <= (lane.kind.width() * 0.5).powi(2) => {
                let key = DirectedLane {
                    lane: id_lane,
                    direction: traversal.dir,
                };
                chunk
                    .rows
                    .entry(FlowKey::Lane(key))
                    .or_default()
                    .presence_samples += 1;
            }
            Poll::Ready(_) => {}
        }
    }

    fn minute(&self, stamp: ViewStamp, key: FlowKey, minute: u64) -> Option<TrafficMinute> {
        let current = stamp.elapsed_tick / TICKS_PER_MINUTE;
        if minute >= current
            || minute < current.saturating_sub(COMPLETED_MINUTES)
            || minute < self.valid_from.div_ceil(TICKS_PER_MINUTE)
        {
            return None;
        }
        let coverage = self.coverage.get(&minute)?;
        if coverage.gap || coverage.ticks != TICKS_PER_MINUTE {
            return None;
        }
        let totals = self
            .rows
            .get(&(self.epoch, minute, key))
            .copied()
            .unwrap_or_default();
        Some(TrafficMinute {
            start_tick: minute * TICKS_PER_MINUTE,
            covered_ticks: coverage.ticks,
            totals,
        })
    }
}

fn in_shard<K: Key>(id: K, tick: u64) -> bool {
    let slot = id.data().as_ffi() as u32;
    u64::from(slot) % super::TRAFFIC_SHARD_TICKS == tick % super::TRAFFIC_SHARD_TICKS
}

fn directed_road(map: &Map, lane: &Lane, travel: TraverseDirection) -> DirectedRoad {
    let road = map.get(lane.parent).unwrap();
    let forward = (lane.src == road.src) == (travel == TraverseDirection::Forward);
    DirectedRoad {
        road: road.id,
        direction: if forward {
            TraverseDirection::Forward
        } else {
            TraverseDirection::Backward
        },
    }
}

fn queue_bin_index(length: f32, offset: f32) -> u32 {
    let count = (length / QUEUE_BIN_METERS).ceil() as u32;
    ((offset / QUEUE_BIN_METERS) as u32).min(count.saturating_sub(1))
}

impl Simulation {
    /// Delivers committed road and track motion for freight and passenger
    /// subscribers. Resubscribe with the new source epoch after a world fence.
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
        let valid = match key {
            FlowKey::Road(road) => map.get(road.road).is_some(),
            FlowKey::Lane(lane) | FlowKey::Bin(lane, _) => map.get(lane.lane).is_some(),
        };
        if !valid {
            return ReadPage::pending(stamp, Some(UnavailableReason::InvalidKey));
        }
        let traffic = self.read::<TrafficObservation>();
        let movement = &traffic.movement;
        if !movement.same_topology(stamp) {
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
        let Some(coverage) = movement
            .coverage
            .get(&minute)
            .filter(|coverage| !coverage.gap)
        else {
            return super::Sample::Missing;
        };
        let totals = movement
            .rows
            .get(&(movement.epoch, minute, FlowKey::Lane(lane)))
            .copied()
            .unwrap_or_default();
        if totals == TrafficTotals::default() {
            if coverage.ticks >= super::TRAFFIC_SHARD_TICKS {
                return super::Sample::CoveredZero;
            }
            return super::Sample::Missing;
        }
        super::Sample::Covered(TrafficMinute {
            start_tick: (minute * TICKS_PER_MINUTE).max(movement.valid_from),
            covered_ticks: coverage.ticks,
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
        if !movement.same_topology(stamp)
            || (first..current).any(|minute| {
                movement
                    .minute(stamp, FlowKey::Lane(lane), minute)
                    .is_none()
            })
        {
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

    #[test]
    fn p12_b1_committed_contacts_keep_road_passages_across_lane_changes() {
        let (mut sim, road, [inner, outer], opposite) = city();
        let start = sim.map().get(inner).unwrap().points.point_along(30.0);
        let id = spawn_driving_vehicle(&mut sim, VehicleKind::Car, Transform::new(start)).unwrap();
        let map = sim.map();
        let mut movement = MovementObservation::default();
        movement.begin(sim.info_view_stamp());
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
            traffic.movement.begin(stamp);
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
