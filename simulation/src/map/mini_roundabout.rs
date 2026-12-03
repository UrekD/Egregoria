use std::collections::{BTreeMap, BTreeSet};

use geom::{Intersect, Polygon, Segment3, Vec2, Vec3, AABB};
use serde::{Deserialize, Serialize};
use slotmapd::Key;

use super::{
    spend_water_work, ConnectionError, Intersection, IntersectionID, Lane, LaneID, LaneKind, Map,
    ProjectFilter, ProjectKind, Road, RoadID, RoundaboutGeometry, RoundaboutPolicy, TurnKind,
};
use crate::transportation::{junction_admission::roundabout_exit_storage, VehicleKind};

pub const MINI_ROUNDABOUT_ENABLED: bool = false;
pub const MINI_GEOMETRY_REVISION: u32 = 1;
pub const MINI_SPEED_MPS: f32 = 15.0 / 3.6;
pub(crate) const MINI_RADII_M: [u8; 4] = [6, 8, 10, 12];
const MIN_ARM_ANGLE: f32 = std::f32::consts::FRAC_PI_4;
const DECK_SEPARATION: f32 = 3.0;
pub(super) const APPROACH_REACH: f32 = 16.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct MiniRoundaboutPolicy {
    pub radius_m: u8,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RingPolicy {
    Standard(RoundaboutPolicy),
    Mini(MiniRoundaboutPolicy),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum MiniRoundaboutAction {
    Install,
    Remove,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum MiniEditIntent {
    Preserve,
    Transition(IntersectionID),
}

/// Existing record keys are both the allocation plan and the output keys of a mini edit.
#[derive(Default)]
pub(crate) struct LocalTopologyDelta {
    pub(crate) roads: BTreeMap<RoadID, [Road; 2]>,
    pub(crate) lanes: BTreeMap<LaneID, [Lane; 2]>,
    pub(crate) junctions: BTreeMap<IntersectionID, [Intersection; 2]>,
    pub(crate) support: BTreeMap<IntersectionID, [Option<AABB>; 2]>,
}

pub(crate) struct ProjectedRingEdit {
    pub(crate) junction: IntersectionID,
    pub(crate) action: MiniRoundaboutAction,
    pub(crate) before: Option<RingPolicy>,
    pub(crate) after: Option<RingPolicy>,
    pub(crate) geometry: Option<RoundaboutGeometry>,
    pub(crate) outlines: [Polygon; 2],
    pub(crate) delta: LocalTopologyDelta,
    pub(crate) cut_chunks: BTreeSet<super::TerrainChunkID>,
    pub(crate) vacant_lots: BTreeSet<super::LotID>,
    pub(crate) trees: Vec<(flat_spatial::grid::GridHandle, super::Tree)>,
    pub(crate) revision: RingEditRevision,
}

impl std::fmt::Debug for ProjectedRingEdit {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ProjectedRingEdit")
            .field("junction", &self.junction)
            .field("action", &self.action)
            .field("before", &self.before)
            .field("after", &self.after)
            .finish_non_exhaustive()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct RingEditRevision {
    map: u64,
    routing: (u64, u64),
    junction: u64,
    water: u64,
    base: u64,
    cuts: u64,
    land: usize,
    parking: u64,
}

impl RingEditRevision {
    pub(crate) fn new(map: &Map) -> Self {
        Self {
            map: map.identity(),
            routing: map.directed_route_revision(),
            junction: map.junction_policy_revision(),
            water: map.environment().water_revision(),
            base: map.environment().base_revision,
            cuts: map.construction_cut_revision,
            land: map.land_ownership().revision(),
            parking: map.parking.revision(),
        }
    }
}

pub(crate) fn stage_ring_edit(
    map: &Map,
    inter: IntersectionID,
    action: MiniRoundaboutAction,
    work: &mut usize,
) -> Result<ProjectedRingEdit, ConnectionError> {
    spend_water_work(work, 1)?;
    let junction = map.get(inter).ok_or(ConnectionError::InvalidEndpoint)?;
    let before = junction.ring_policy();
    let mut budget = super::WaterTopologyWork::new();
    budget.remaining = *work;
    let result = match (action, before) {
        (_, Some(RingPolicy::Standard(_))) => Err(ConnectionError::MiniProfile),
        (MiniRoundaboutAction::Install, Some(RingPolicy::Mini(_)))
        | (MiniRoundaboutAction::Remove, None) => Ok(ProjectedRingEdit {
            junction: inter,
            action,
            before,
            after: before,
            geometry: junction.roundabout_geometry(),
            outlines: Default::default(),
            delta: LocalTopologyDelta::default(),
            cut_chunks: BTreeSet::new(),
            vacant_lots: BTreeSet::new(),
            trees: Vec::new(),
            revision: RingEditRevision::new(map),
        }),
        (MiniRoundaboutAction::Remove, Some(RingPolicy::Mini(_))) => {
            super::project_mini_ring(map, junction, action, None, &mut budget.geometry())
        }
        (MiniRoundaboutAction::Install, None) => (|| {
            validate_profile(map, junction, &mut budget.remaining)?;
            let mut last_fit_error = ConnectionError::RoundaboutGeometry;
            for radius_m in MINI_RADII_M {
                match super::project_mini_ring(
                    map,
                    junction,
                    action,
                    Some(MiniRoundaboutPolicy { radius_m }),
                    &mut budget.geometry(),
                ) {
                    Err(
                        error @ (ConnectionError::RoundaboutGeometry
                        | ConnectionError::RoundaboutArmShort(_)),
                    ) => {
                        last_fit_error = error;
                    }
                    result => return result,
                }
            }
            Err(last_fit_error)
        })(),
    };
    *work = budget.remaining;
    result
}

fn validate_profile(
    map: &Map,
    joint: &Intersection,
    work: &mut usize,
) -> Result<(), ConnectionError> {
    if !(3..=4).contains(&joint.roads.len())
        || joint.turn_policy != super::TurnPolicy::default()
        || map.junction_rules(joint.id).is_some()
        || !joint.pos.is_finite()
        || !map.environment().bounds().contains(joint.pos.xy())
    {
        return Err(ConnectionError::MiniProfile);
    }
    let mut arms = Vec::new();
    for &id in &joint.roads {
        let road = map.get(id).ok_or(ConnectionError::InvalidEndpoint)?;
        spend_water_work(work, 1 + road.points().len() + road.n_lanes())?;
        let direction = road.dir_from(joint.id);
        if road.elevated_span()
            || road
                .points()
                .iter()
                .any(|point| !point.is_finite() || !map.environment().bounds().contains(point.xy()))
            || !direction.is_finite()
            || road.length() > 65_536.0
            || !road.length().is_finite()
            || road.width > 19.0
            || !road.width.is_finite()
        {
            return Err(ConnectionError::MiniProfile);
        }
        let other = road
            .other_end(joint.id)
            .ok_or(ConnectionError::InvalidEndpoint)?;
        if map.junction_rules(other).is_some() || map.active_service_road(id) {
            return Err(ConnectionError::OccupiedServiceAccess);
        }
        if road.lanes_iter().any(|(_, kind)| kind.is_rail()) {
            return Err(ConnectionError::RoundaboutRailConflict);
        }
        let pattern = road.pattern(&map.lanes);
        let canonical = |side: &[(LaneKind, f32)]| {
            use LaneKind::{Driving, Parking, Walking};
            let mut kinds = side.iter().map(|&(kind, _)| kind);
            kinds.next() == Some(Driving)
                && matches!(
                    kinds.collect::<Vec<_>>().as_slice(),
                    [] | [Parking] | [Walking] | [Parking, Walking]
                )
                && side
                    .iter()
                    .all(|&(_, speed)| speed.is_finite() && speed > 0.0)
        };
        if !canonical(&pattern.lanes_forward) || !canonical(&pattern.lanes_backward) {
            return Err(ConnectionError::MiniProfile);
        }
        if arms
            .iter()
            .any(|&bearing: &Vec2| bearing.angle(direction).abs() < MIN_ARM_ANGLE)
        {
            return Err(ConnectionError::RoundaboutGeometry);
        }
        arms.push(direction);
    }
    Ok(())
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MiniApproach {
    pub lane: LaneID,
    /// Distance from the beginning of the incoming lane.
    pub brake_at: f32,
    pub hold_at: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MiniMovement {
    /// Distances along the fitted turn.
    pub merge_at: f32,
    pub exit_at: f32,
    /// Progress of the centre on the receiving lane when the longest tail clears the turn.
    pub tail_clear_at: f32,
    pub receiving: [f32; 2],
}

impl RoundaboutGeometry {
    pub fn mini_approach(self, lane: &Lane) -> Option<MiniApproach> {
        if !self.is_mini() || lane.kind != LaneKind::Driving {
            return None;
        }
        let bus = VehicleKind::Bus;
        let hold_at = lane.points.length() - bus.width() * 0.5;
        let brake_at = hold_at
            - (lane.speed_limit.powi(2) - MINI_SPEED_MPS.powi(2)).max(0.0)
                / (2.0 * bus.deceleration());
        (brake_at >= 0.0).then_some(MiniApproach {
            lane: lane.id,
            brake_at,
            hold_at,
        })
    }

    pub fn mini_movement(self, turn: &super::Turn) -> Option<MiniMovement> {
        if !self.is_mini() || turn.kind != TurnKind::Driving {
            return None;
        }
        let points = turn.points.as_slice();
        let steps = super::objects::MINI_TRANSITION_STEPS;
        if points.len() <= 2 * steps {
            return None;
        }
        let length = |points: &[Vec3]| points.windows(2).map(|p| p[0].distance(p[1])).sum::<f32>();
        Some(MiniMovement {
            merge_at: length(&points[..=steps]),
            exit_at: length(&points[..points.len() - steps]),
            tail_clear_at: VehicleKind::Bus.width() * 0.5,
            receiving: [0.0, roundabout_exit_storage()],
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub(crate) struct MiniGeometryRecord {
    pub(crate) inter: IntersectionID,
    pub(crate) policy: MiniRoundaboutPolicy,
    pub(crate) digest: u64,
}

/// Encode the fitted geometry using live generational keys and canonical float bytes.
pub(crate) fn mini_geometry_record<'a>(
    junction: &Intersection,
    road: impl Fn(RoadID) -> Option<&'a Road>,
    lane: impl Fn(LaneID) -> Option<&'a Lane>,
    outline: &Polygon,
    work: &mut usize,
) -> Result<MiniGeometryRecord, ConnectionError> {
    let policy = junction
        .mini_roundabout
        .ok_or(ConnectionError::MiniProfile)?;
    let ring = junction
        .roundabout_geometry()
        .ok_or(ConnectionError::RoundaboutGeometry)?;
    let mut bytes = Vec::new();
    let mut point = |p: Vec3, bytes: &mut Vec<u8>| {
        spend_water_work(work, 1)?;
        for component in [p.x, p.y, p.z] {
            if !component.is_finite() {
                return Err(ConnectionError::RoundaboutGeometry);
            }
            bytes.extend_from_slice(&(component + 0.0).to_le_bytes());
        }
        Ok(())
    };
    bytes.extend_from_slice(&MINI_GEOMETRY_REVISION.to_le_bytes());
    bytes.extend_from_slice(&junction.id.as_ffi().to_le_bytes());
    bytes.push(policy.radius_m);
    point(ring.center, &mut bytes)?;
    bytes.extend_from_slice(&(junction.roads.len() as u64).to_le_bytes());
    for &id in &junction.roads {
        let road = road(id).ok_or(ConnectionError::InvalidEndpoint)?;
        bytes.extend_from_slice(&id.data().as_ffi().to_le_bytes());
        bytes.extend_from_slice(&(road.interfaced_points().len() as u64).to_le_bytes());
        for &p in road.interfaced_points().iter() {
            point(p, &mut bytes)?;
        }
        bytes.extend_from_slice(&(road.n_lanes() as u64).to_le_bytes());
        for (id, _) in road.lanes_iter() {
            let lane = lane(id).ok_or(ConnectionError::InvalidEndpoint)?;
            bytes.extend_from_slice(&id.data().as_ffi().to_le_bytes());
            bytes.extend_from_slice(&(lane.points.len() as u64).to_le_bytes());
            for &p in lane.points.iter() {
                point(p, &mut bytes)?;
            }
        }
    }
    bytes.extend_from_slice(&(junction.raw_turns().len() as u64).to_le_bytes());
    for turn in junction.raw_turns() {
        bytes.extend_from_slice(&turn.id.parent.as_ffi().to_le_bytes());
        bytes.extend_from_slice(&turn.id.src.data().as_ffi().to_le_bytes());
        bytes.extend_from_slice(&turn.id.dst.data().as_ffi().to_le_bytes());
        bytes.push(u8::from(turn.id.bidirectional));
        bytes.push(turn.kind as u8);
        bytes.extend_from_slice(&(turn.points.len() as u64).to_le_bytes());
        for &p in turn.points.iter() {
            point(p, &mut bytes)?;
        }
    }
    bytes.extend_from_slice(&(outline.len() as u64).to_le_bytes());
    for &p in outline.iter() {
        point(p.z(ring.center.z), &mut bytes)?;
    }
    Ok(MiniGeometryRecord {
        inter: junction.id,
        policy,
        digest: common::hash_u64(bytes),
    })
}

impl Map {
    pub(crate) fn mini_geometry_record(
        &self,
        id: IntersectionID,
        work: &mut usize,
    ) -> Result<MiniGeometryRecord, ConnectionError> {
        let junction = self.get(id).ok_or(ConnectionError::InvalidEndpoint)?;
        let mut tiles = super::MAX_DECK_TILE_TESTS;
        let mut samples = 65_536;
        let outline = super::junction_outline(
            junction,
            &self.roads,
            &mut super::CrossingWork::new(work, &mut tiles, &mut samples),
        )?;
        mini_geometry_record(
            junction,
            |id| self.get(id),
            |id| self.get(id),
            &outline,
            work,
        )
    }

    /// The new codec calls this on its unpublished map, before refreshing stock rings.
    pub(crate) fn restore_mini_geometry(
        &mut self,
        record: MiniGeometryRecord,
        work: &mut usize,
    ) -> Result<(), ConnectionError> {
        let live = self
            .get(record.inter)
            .ok_or(ConnectionError::InvalidEndpoint)?;
        if live.ring_policy().is_some() {
            return Err(ConnectionError::MiniProfile);
        }
        validate_profile(self, live, work)?;
        let mut fitted = live.clone();
        fitted.mini_roundabout = Some(record.policy);
        fitted.sort_mini_arms(&self.roads, |id| id);
        spend_water_work(work, 64 * fitted.roads.len().pow(2))?;
        if fitted.roads != live.roads
            || !fitted.rebuild_mini_turns(&self.lanes, &self.roads)
            || fitted.raw_turns().len() != live.raw_turns().len()
        {
            return Err(ConnectionError::RoundaboutGeometry);
        }
        for (a, b) in fitted.raw_turns().zip(live.raw_turns()) {
            spend_water_work(work, 1 + a.points.len() + b.points.len())?;
            if a.id != b.id || a.kind != b.kind || a.points.as_slice() != b.points.as_slice() {
                return Err(ConnectionError::RoundaboutGeometry);
            }
        }
        let mut tiles = super::MAX_DECK_TILE_TESTS;
        let mut samples = 65_536;
        let outline = super::junction_outline(
            &fitted,
            &self.roads,
            &mut super::CrossingWork::new(work, &mut tiles, &mut samples),
        )?;
        if mini_geometry_record(
            &fitted,
            |id| self.get(id),
            |id| self.get(id),
            &outline,
            work,
        )? != record
        {
            return Err(ConnectionError::RoundaboutGeometry);
        }
        self.intersections[record.inter] = fitted;
        self.mini_roundabouts.insert(record.inter);
        self.roundabouts.insert(record.inter);
        Ok(())
    }
}

/// Spatial candidates use the stored junction support bounds plus the receiving/braking fringe.
pub(super) fn mini_candidates(
    map: &Map,
    bounds: AABB,
    work: &mut usize,
) -> Result<BTreeSet<IntersectionID>, ConnectionError> {
    if !map.has_mini_roundabouts() {
        return Ok(BTreeSet::new());
    }
    let query = bounds.expand(APPROACH_REACH);
    map.spatial_map.reserve_construction_query(query, work)?;
    let mut candidates = BTreeSet::new();
    for object in map
        .spatial_map
        .construction_candidates(query, ProjectFilter::INTER)
    {
        spend_water_work(work, 1)?;
        if let ProjectKind::Intersection(id) = object {
            if map.has_mini(id)
                && mini_bounds(map, id).is_some_and(|reach| reach.intersects(&bounds))
            {
                candidates.insert(id);
            }
        }
    }
    Ok(candidates)
}

pub(super) fn mini_bounds(map: &Map, id: IntersectionID) -> Option<AABB> {
    let joint = map.get(id)?;
    let geometry = joint.roundabout_geometry()?;
    let extent = joint.radius.max(geometry.curb_radius()) + APPROACH_REACH;
    Some(AABB::centered(
        geometry.center.xy(),
        Vec2::splat(extent * 2.0),
    ))
}

pub(super) fn guard_mini_deck(
    map: &Map,
    road: &Road,
    ignore: Option<IntersectionID>,
    work: &mut usize,
) -> Result<(), ConnectionError> {
    if !map.has_mini_roundabouts() {
        return Ok(());
    }
    let candidate = road.interfaced_points();
    let bounds = candidate.bbox().flatten().expand(road.width * 0.5);
    for id in mini_candidates(map, bounds, work)? {
        if Some(id) == ignore {
            continue;
        }
        let mini = &map.intersections[id];
        let geometry = mini
            .roundabout_geometry()
            .ok_or(ConnectionError::MiniProtected(id))?;
        let reach = mini.radius.max(geometry.curb_radius()) + road.width * 0.5;
        let mut approaches = Vec::new();
        for &arm in &mini.roads {
            let arm = &map.roads[arm];
            let path = arm.interfaced_points();
            spend_water_work(work, path.len())?;
            let limit = APPROACH_REACH.min(path.length());
            let approach = if arm.src == id {
                path.cut(0.0, path.length() - limit)
            } else {
                path.cut(path.length() - limit, 0.0)
            };
            approaches.push((arm.width, approach));
        }
        let scale = |p: Vec3, reach: f32| {
            let p = p - geometry.center;
            Vec3::new(p.x / reach, p.y / reach, p.z / DECK_SEPARATION)
        };
        for span in candidate.segments() {
            spend_water_work(work, 1)?;
            let probe = Segment3::new(scale(span.src, reach), scale(span.dst, reach));
            if probe.project(Vec3::ZERO).mag2() <= 1.0 {
                return Err(ConnectionError::MiniProtected(id));
            }
            for (width, approach) in &approaches {
                let reach = (road.width + width) * 0.5;
                let probe = Segment3::new(scale(span.src, reach), scale(span.dst, reach));
                for segment in approach.segments() {
                    spend_water_work(work, 1)?;
                    let envelope =
                        Segment3::new(scale(segment.src, reach), scale(segment.dst, reach));
                    if crate::transportation::junction_admission::segments_close(
                        probe, envelope, 1.0,
                    ) {
                        return Err(ConnectionError::MiniProtected(id));
                    }
                }
            }
        }
    }
    Ok(())
}

/// Compare mapped records before any writes to a protected topology.
pub(crate) fn guard_mini_effects(
    map: &Map,
    delta: &LocalTopologyDelta,
    intent: MiniEditIntent,
    work: &mut usize,
) -> Result<(), ConnectionError> {
    if !map.has_mini_roundabouts() {
        return Ok(());
    }
    let allowed = match intent {
        MiniEditIntent::Preserve => None,
        MiniEditIntent::Transition(id) => Some(id),
    };
    for (&id, [before, after]) in &delta.junctions {
        spend_water_work(work, 1 + before.roads.len() + after.roads.len())?;
        if map.has_mini(id) && Some(id) != allowed && !same_junction_geometry(before, after, work)?
        {
            return Err(ConnectionError::MiniProtected(id));
        }
    }
    for [before, after] in delta.roads.values() {
        spend_water_work(
            work,
            1 + before.interfaced_points().len() + after.interfaced_points().len(),
        )?;
        if same_road_geometry(before, after) {
            continue;
        }
        for joint in [before.src, before.dst] {
            if map.has_mini(joint) && Some(joint) != allowed {
                return Err(ConnectionError::MiniProtected(joint));
            }
        }
        if ![before.src, before.dst]
            .into_iter()
            .any(|id| map.has_mini(id))
        {
            guard_mini_deck(map, after, allowed, work)?;
        }
    }
    for [before, after] in delta.lanes.values() {
        spend_water_work(work, 1 + before.points.len() + after.points.len())?;
        if before.points.as_slice() != after.points.as_slice() || before.kind != after.kind {
            for id in [before.src, before.dst] {
                if map.has_mini(id) && Some(id) != allowed {
                    return Err(ConnectionError::MiniProtected(id));
                }
            }
        }
    }
    Ok(())
}

pub(super) fn same_road_geometry(before: &Road, after: &Road) -> bool {
    before.width == after.width
        && before.elevated_span() == after.elevated_span()
        && before.points().as_slice() == after.points().as_slice()
        && before.interfaced_points().as_slice() == after.interfaced_points().as_slice()
        && before.interface_from(before.src) == after.interface_from(after.src)
        && before.interface_from(before.dst) == after.interface_from(after.dst)
}

fn same_junction_geometry(
    before: &Intersection,
    after: &Intersection,
    work: &mut usize,
) -> Result<bool, ConnectionError> {
    if before.ring_policy() != after.ring_policy()
        || before.turn_policy != after.turn_policy
        || before.roads != after.roads
        || before.radius != after.radius
        || before.pos != after.pos
        || before.roundabout_geometry() != after.roundabout_geometry()
        || before.turns().len() != after.turns().len()
    {
        return Ok(false);
    }
    for (a, b) in before.turns().zip(after.turns()) {
        spend_water_work(work, 1 + a.points.len() + b.points.len())?;
        if a.id != b.id || a.kind != b.kind || a.points.as_slice() != b.points.as_slice() {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Compare the protected end of a shared approach, including the receiving
/// interval. A shallow extension can move the clip at its remote end.
pub(super) fn same_approach(
    before: &Road,
    after: &Road,
    live: IntersectionID,
    local: IntersectionID,
) -> bool {
    if before.width != after.width
        || before.elevated_span() != after.elevated_span()
        || before.interface_from(live) != after.interface_from(local)
    {
        return false;
    }
    let from_end = |road: &Road, id| {
        let mut path = road.interfaced_points().clone();
        if road.dst == id {
            path.reverse();
        }
        path
    };
    let a = from_end(before, live);
    let b = from_end(after, local);
    let end = APPROACH_REACH.min(a.length());
    if b.length() < end {
        return false;
    }
    let matches = |a: &geom::PolyLine3, b: &geom::PolyLine3| {
        let mut station = 0.0;
        for pair in a.as_slice().windows(2) {
            station += pair[0].distance(pair[1]);
            if station >= end {
                break;
            }
            if !pair[1].is_close(b.point_dir_along(station).0, 0.0001) {
                return false;
            }
        }
        a.first() == b.first()
            && a.point_dir_along(end)
                .0
                .is_close(b.point_dir_along(end).0, 0.0001)
    };
    matches(&a, &b) && matches(&b, &a)
}
