use crate::map::{
    BuildingID, IntersectionID, LaneID, LaneKind, Map, ProjectFilter, ProjectKind, Road, RoadID,
    RoundaboutGeometry, StaticEditRevision, StaticTopologyProjection, Traversable,
    TraverseDirection, TraverseKind, Turn, TurnKind,
};
use crate::map_dynamic::transit::{self, ScopedStops};
use crate::transportation::{train::TrainReservations, TransportGrid, TraversalOwner, VehicleKind};
use crate::world_command::Rejection;
use crate::Simulation;
use geom::{Intersect, Segment3, Shape, Vec2, Vec3, AABB};
use ordered_float::OrderedFloat;
use std::collections::BTreeSet;

const SEARCH_RADIUS: f32 = 1.25;
const DECK_TOLERANCE: f32 = 0.65;
const PEDESTRIAN_RADIUS: f32 = 0.3;
const LOCAL_WORK: usize = 1_024;
const MAX_CURB_EXIT: f32 = 6.0;
const MAX_RING_EXIT: f32 = 24.0;

#[derive(Debug)]
pub(super) enum PedestrianClearance {
    Clear,
    Hold,
    Crosswalk {
        traversal: Traversable,
        projection: Vec3,
        sidewalk: Vec3,
    },
    Curb {
        sidewalk: Traversable,
        exit: Vec3,
    },
}

pub(super) fn needs_local_recovery(map: &Map, position: Vec3) -> bool {
    if !map.needs_junction_entry_checks() {
        return false;
    }
    let controlled = |id| map.junction_rules(id).is_some() || map.is_yield_roundabout(id);
    if map.junction_rules_near(position, SEARCH_RADIUS)
        || map
            .spatial_map()
            .query_around(position.xy(), SEARCH_RADIUS, ProjectFilter::INTER)
            .any(|candidate| {
                matches!(candidate, ProjectKind::Intersection(id)
            if map.is_yield_roundabout(id)
                && map.get(id).is_some_and(|junction| (position.z - junction.pos.z).abs() < 1.0))
            })
    {
        return true;
    }
    // The road endpoint is the spatial anchor for a crossing clipped
    // beyond the junction's indexed circle.
    map.spatial_map()
        .query_around(position.xy(), SEARCH_RADIUS, ProjectFilter::ROAD)
        .any(|candidate| {
            let ProjectKind::Road(id) = candidate else {
                return false;
            };
            map.get(id).is_some_and(|road| {
                [road.src, road.dst].into_iter().any(|id| {
                    controlled(id)
                        && map.get(id).is_some_and(|junction| {
                            junction
                                .crosswalks()
                                .any(|turn| crosswalk_exit(map, turn, position).is_some())
                        })
                })
            })
        })
}

/// A stranded walker may leave on a crossing they already occupy. Preserve
/// their obstruction when no bounded, same-deck path can be established.
pub(super) fn pedestrian_clearance(map: &Map, position: Vec3) -> PedestrianClearance {
    find_clearance(map, position).unwrap_or(PedestrianClearance::Hold)
}

fn find_clearance(map: &Map, position: Vec3) -> Option<PedestrianClearance> {
    if !position.is_finite() {
        return None;
    }
    let spatial = map.spatial_map();
    let center = position.xy();
    let extent = Vec2::splat(SEARCH_RADIUS);
    let bounds = AABB::new_ll_ur(center - extent, center + extent);
    let mut work = LOCAL_WORK;
    spatial.reserve_construction_query(bounds, &mut work).ok()?;

    let mut intersections = BTreeSet::new();
    let mut roads = Vec::new();
    for candidate in spatial.query_around(
        center,
        SEARCH_RADIUS,
        ProjectFilter::INTER | ProjectFilter::ROAD,
    ) {
        work = work.checked_sub(1)?;
        match candidate {
            ProjectKind::Intersection(id) => {
                intersections.insert(id);
            }
            ProjectKind::Road(id) => {
                let road = map.get(id)?;
                intersections.extend([road.src, road.dst]);
                roads.push(road);
            }
            _ => {}
        }
    }

    let mut best = None;
    let mut nearby_junctions = Vec::new();
    for id in intersections {
        work = work.checked_sub(1)?;
        let junction = map.get(id)?;
        // A clipped road end and its crosswalk can sit outside the spatial
        // circle at a wide junction. The circle only bounds the sweep scan.
        if junction
            .pos
            .xy()
            .is_close(center, junction.radius + 2.0 * SEARCH_RADIUS)
        {
            nearby_junctions.push(junction);
        }
        for turn in junction.crosswalks() {
            work = work.checked_sub(1 + turn.points.len())?;
            if let Some((projection, sidewalk, dir)) = crosswalk_exit(map, turn, position) {
                let key = (
                    OrderedFloat(position.distance2(projection)),
                    OrderedFloat(projection.distance2(sidewalk)),
                    turn.id,
                );
                if best.as_ref().is_none_or(|(current, _)| key < *current) {
                    best = Some((
                        key,
                        PedestrianClearance::Crosswalk {
                            traversal: Traversable::new(TraverseKind::Turn(turn.id), dir),
                            projection,
                            sidewalk,
                        },
                    ));
                }
            }
        }
    }
    // A verified crossing already gives this walker a physical exit.
    // Only inspect the vehicle sweeps when deciding whether an unmarked
    // position can safely release its collider.
    if let Some((_, crossing)) = best {
        return Some(crossing);
    }
    // Where a sidewalk borders parking, a walker already in the curb half
    // of the outer driving lane can leave on that side without crossing
    // another travel lane. Use a marked crossing first at a junction.
    if nearby_junctions.is_empty() && roads.len() == 1 {
        if let Some(exit) = curb_exit(map, roads[0], position, &mut work)? {
            return Some(exit);
        }
    }
    for road in roads {
        for (lane, kind) in road.lanes_iter() {
            work = work.checked_sub(1)?;
            if !kind.vehicles() && kind != LaneKind::Rail {
                continue;
            }
            let lane = map.get(lane)?;
            work = work.checked_sub(lane.points.len())?;
            if occupies_path(&lane.points, kind.width() * 0.5, position) {
                return Some(PedestrianClearance::Hold);
            }
        }
    }
    for junction in nearby_junctions {
        for turn in junction.turns() {
            work = work.checked_sub(1)?;
            if matches!(turn.kind, TurnKind::Driving | TurnKind::Rail) {
                work = work.checked_sub(turn.points.len())?;
                if occupies_path(&turn.points, 2.0, position) {
                    if let Some(ring) = junction.roundabout_geometry() {
                        return ring_exit(junction, ring, position, &mut work);
                    }
                    return Some(PedestrianClearance::Hold);
                }
            }
        }
    }
    Some(PedestrianClearance::Clear)
}

fn ring_exit(
    junction: &crate::map::Intersection,
    ring: RoundaboutGeometry,
    position: Vec3,
    work: &mut usize,
) -> Option<PedestrianClearance> {
    let mut best = None;
    for turn in junction.turns() {
        *work = work.checked_sub(1)?;
        if turn.kind != TurnKind::WalkingCorner {
            continue;
        }
        *work = work.checked_sub(turn.points.len())?;
        let (exit, _) = turn.points.project_segment_2d(position.xy());
        if safe_ring_exit(ring, position, exit) {
            let key = (OrderedFloat(position.distance2(exit)), turn.id);
            if best.as_ref().is_none_or(|(current, _)| key < *current) {
                best = Some((
                    key,
                    PedestrianClearance::Curb {
                        sidewalk: Traversable::new(
                            TraverseKind::Turn(turn.id),
                            TraverseDirection::Forward,
                        ),
                        exit,
                    },
                ));
            }
        }
    }
    Some(best.map_or(PedestrianClearance::Hold, |(_, exit)| exit))
}

fn safe_ring_exit(ring: RoundaboutGeometry, position: Vec3, exit: Vec3) -> bool {
    let path = Segment3::new(position, exit).flatten();
    let island_clearance = ring.island_radius() + PEDESTRIAN_RADIUS;
    (position.z - exit.z).abs() <= DECK_TOLERANCE
        && position.is_close(exit, MAX_RING_EXIT)
        && path.project(ring.center.xy()).distance2(ring.center.xy()) >= island_clearance.powi(2)
}

fn curb_exit(
    map: &Map,
    road: &Road,
    position: Vec3,
    work: &mut usize,
) -> Option<Option<PedestrianClearance>> {
    let lanes = road.lanes_iter();
    let mut best = None;
    for side in [
        lanes.clone().take(3).collect::<Vec<_>>(),
        lanes.rev().take(3).collect(),
    ] {
        let &[(walk, LaneKind::Walking), (_, LaneKind::Parking), (drive, LaneKind::Driving)] =
            side.as_slice()
        else {
            continue;
        };
        let (sidewalk, driving) = (map.get(walk)?, map.get(drive)?);
        *work = work.checked_sub(sidewalk.points.len() + driving.points.len())?;
        let (center, _) = driving.points.project_segment_2d(position.xy());
        let (exit, segment) = sidewalk.points.project_segment_2d(position.xy());
        let curb = exit.xy() - center.xy();
        if segment == 0 && exit == sidewalk.points.first()
            || exit == sidewalk.points.last()
            || (center.z - position.z).abs() > DECK_TOLERANCE
            || (exit.z - position.z).abs() > DECK_TOLERANCE
            || !position.xy().is_close(center.xy(), LaneKind::Driving.width() * 0.5 + PEDESTRIAN_RADIUS)
            || !position.is_close(exit, MAX_CURB_EXIT)
            || (position.xy() - center.xy()).dot(curb) <= PEDESTRIAN_RADIUS * curb.mag()
        {
            continue;
        }
        let key = (OrderedFloat(position.distance2(exit)), walk);
        if best.as_ref().is_none_or(|(previous, _)| key < *previous) {
            best = Some((key, PedestrianClearance::Curb {
                sidewalk: Traversable::new(TraverseKind::Lane(walk), TraverseDirection::Forward),
                exit,
            }));
        }
    }
    Some(best.map(|(_, exit)| exit))
}

fn occupies_path(points: &geom::PolyLine3, half_width: f32, position: Vec3) -> bool {
    let (nearest, _) = points.project_segment_2d(position.xy());
    (position.z - nearest.z).abs() <= DECK_TOLERANCE
        && nearest
            .xy()
            .is_close(position.xy(), half_width + PEDESTRIAN_RADIUS)
}

fn crosswalk_exit(
    map: &Map,
    turn: &Turn,
    position: Vec3,
) -> Option<(Vec3, Vec3, TraverseDirection)> {
    if turn.kind != TurnKind::Crosswalk
        || turn.points.len() != 2
        || !turn.id.bidirectional
        || [turn.id.src, turn.id.dst].into_iter().any(|id| {
            map.get(id)
                .is_none_or(|lane| lane.kind != LaneKind::Walking)
        })
    {
        return None;
    }
    let first = turn.points.first();
    let last = turn.points.last();
    let (projection, _) = turn.points.project_segment_2d(position.xy());
    if (position.z - projection.z).abs() > DECK_TOLERANCE
        || !position.xy().is_close(projection.xy(), SEARCH_RADIUS)
        || projection.is_close(first, PEDESTRIAN_RADIUS)
        || projection.is_close(last, PEDESTRIAN_RADIUS)
    {
        return None;
    }
    let (sidewalk, direction) = if first.distance2(projection) < last.distance2(projection) {
        (first, TraverseDirection::Backward)
    } else {
        (last, TraverseDirection::Forward)
    };
    // Join the marked path diagonally so an offset walker can clear the
    // nose of a vehicle already stopped at the crossing.
    let offset = position.xy().distance(projection.xy());
    let projection = projection + (sidewalk - projection).cap_magnitude(2.0 * offset);
    Some((projection, sidewalk, direction))
}

pub(super) fn exit_path_still_valid(
    map: &Map,
    crossing: Traversable,
    position: Vec3,
    path: &[Vec3],
) -> bool {
    let id = match crossing.kind {
        TraverseKind::Lane(id) => {
            let [exit] = path else { return false };
            return map.get(id).is_some_and(|lane| {
                lane.kind == LaneKind::Walking
                    && lane.points.len() <= LOCAL_WORK
                    && lane.points.project_dist2(*exit) < 0.01
                    && position.is_close(*exit, MAX_CURB_EXIT)
            });
        }
        TraverseKind::Turn(id) => id,
    };
    let Some(junction) = map.get(id.parent) else {
        return false;
    };
    let Some(turn) = junction.find_turn(id) else {
        return false;
    };
    if turn.kind == TurnKind::WalkingCorner {
        let [exit] = path else { return false };
        return turn.points.len() <= LOCAL_WORK
            && turn.points.project_dist2(*exit) < 0.01
            && junction
                .roundabout_geometry()
                .is_some_and(|ring| safe_ring_exit(ring, position, *exit));
    }
    if turn.kind != TurnKind::Crosswalk || turn.points.len() != 2 || !id.bidirectional {
        return false;
    }
    let exit = match crossing.dir {
        TraverseDirection::Forward => turn.points.last(),
        TraverseDirection::Backward => turn.points.first(),
    };
    path.first() == Some(&exit)
        && {
            let (projection, _) = turn.points.project_segment_2d(position.xy());
            (position.z - projection.z).abs() <= DECK_TOLERANCE
                && position.xy().is_close(projection.xy(), SEARCH_RADIUS)
        }
        && path
            .iter()
            .all(|&point| turn.points.project_dist2(point) < 0.01)
}

#[cfg(test)]
#[test]
fn p7_life_dense_junction_can_clear_a_cancelled_walker() {
    use crate::map::{LanePatternBuilder, MapProject};
    use crate::tests::TestCtx;
    use geom::vec3;

    let ctx = TestCtx::new();
    let center = vec3(420.0, 420.0, 10.0);
    let mut map = ctx.g.map_mut();
    let pattern = LanePatternBuilder::new().n_lanes(3).build();
    let (_, first) = map
        .make_connection(
            MapProject::ground(center),
            MapProject::ground(center + vec3(275.0, 0.0, 0.0)),
            None,
            &pattern,
        )
        .unwrap();
    let id = map.roads()[first].src;
    for spoke in 1..12 {
        let angle = spoke as f32 * std::f32::consts::TAU / 12.0;
        let (sin, cos) = angle.sin_cos();
        map.make_connection(
            MapProject {
                kind: ProjectKind::Intersection(id),
                pos: center,
            },
            MapProject::ground(center + vec3(275.0 * cos, 275.0 * sin, 0.0)),
            None,
            &pattern,
        )
        .unwrap();
    }
    let junction = map.get(id).unwrap();
    assert!(junction.turns().len() > LOCAL_WORK);
    let crosswalk = junction
        .turns()
        .find(|turn| turn.kind == TurnKind::Crosswalk)
        .unwrap();
    let position = crosswalk.points.middle();
    let clearance = pedestrian_clearance(&map, position);
    assert!(matches!(
        clearance,
        PedestrianClearance::Crosswalk { traversal, .. }
            if traversal.kind == TraverseKind::Turn(crosswalk.id)
    ), "{clearance:?}");
}

fn debit(work: &mut usize, amount: usize) -> Result<(), Rejection> {
    crate::map::spend_water_work(work, amount).map_err(|_| Rejection::RoadWorkLimit)
}

/// The C projection is the source of changed paths. The old and projected
/// records share a coordinate system, even when their allocation keys differ.
#[derive(Default)]
pub(crate) struct LocalUseProof {
    pub(crate) junctions: BTreeSet<IntersectionID>,
    pub(crate) lanes: BTreeSet<LaneID>,
    pub(crate) traversals: BTreeSet<TraverseKind>,
    pub(crate) roads: BTreeSet<RoadID>,
    pub(crate) areas: Vec<AABB>,
    pub(crate) covered_owners: BTreeSet<TraversalOwner>,
    edit_epoch: u64,
    parked_claims: Vec<(crate::map::ParkingSpotID, Option<crate::VehicleID>)>,
}

impl LocalUseProof {
    pub(crate) fn prepare(
        sim: &Simulation,
        map: &Map,
        projection: &StaticTopologyProjection,
        work: &mut usize,
    ) -> Result<Self, Rejection> {
        use crate::transportation::junction_admission::{segments_close, JunctionAdmission};

        if StaticEditRevision::new(map) != projection.revision {
            return Err(Rejection::ConstructionChanged);
        }
        let mut proof = Self::default();
        let mut paths = Vec::new();
        let mut add_path =
            |path: &geom::PolyLine3, half_width: f32, work: &mut usize| -> Result<(), Rejection> {
                debit(work, path.len())?;
                paths.extend(path.segments().map(|segment| (segment, half_width)));
                Ok(())
            };

        for (&id, old) in &projection.before_lanes {
            debit(work, 1)?;
            let changed = projection.lanes.get(&id).is_none_or(|new| {
                new.kind != old.kind
                    || new.src != old.src
                    || new.dst != old.dst
                    || !new.points.iter().eq(old.points.iter())
            });
            if changed {
                proof.lanes.insert(id);
                proof.traversals.insert(TraverseKind::Lane(id));
                proof.roads.insert(old.parent);
                add_path(&old.points, old.kind.width() * 0.5, work)?;
            }
        }
        for (&id, new) in &projection.lanes {
            debit(work, 1)?;
            if proof.lanes.contains(&id) || !projection.before_lanes.contains_key(&id) {
                add_path(&new.points, new.kind.width() * 0.5, work)?;
            }
            proof.roads.insert(new.parent);
        }
        for (&id, [before, after]) in &projection.junctions {
            debit(work, 1)?;
            let same_path = |turn: &Turn, other: Option<&crate::map::Intersection>| {
                other
                    .and_then(|joint| joint.find_turn(turn.id))
                    .is_some_and(|other| {
                        other.kind == turn.kind && other.points.iter().eq(turn.points.iter())
                    })
            };
            for (record, other) in [
                (before.as_ref(), after.as_ref()),
                (after.as_ref(), before.as_ref()),
            ] {
                for turn in record.into_iter().flat_map(|joint| joint.turns()) {
                    debit(work, 1 + turn.points.len())?;
                    if !same_path(turn, other) {
                        proof.traversals.insert(TraverseKind::Turn(turn.id));
                        let lane = [turn.id.src, turn.id.dst]
                            .into_iter()
                            .filter_map(|lane| {
                                projection
                                    .lanes
                                    .get(&lane)
                                    .or_else(|| projection.before_lanes.get(&lane))
                                    .or_else(|| map.get(lane))
                            })
                            .map(|lane| lane.kind.width() * 0.5)
                            .fold(0.0, f32::max);
                        add_path(&turn.points, lane, work)?;
                    }
                }
            }
            proof.junctions.insert(id);
        }
        proof.roads.extend(projection.roads.keys().copied());
        for bounds in projection
            .support
            .values()
            .chain(projection.deck_support.values())
        {
            debit(work, 1)?;
            proof.areas.extend(bounds.iter().flatten().copied());
        }

        let claims = sim.read::<JunctionAdmission>();
        let trains = sim.read::<TrainReservations>();
        let grid = sim.read::<TransportGrid>();
        proof.edit_epoch = grid.edit_epoch();
        for &joint in &proof.junctions {
            debit(work, 1)?;
            if trains.reservations.contains_key(&joint)
                && proof
                    .traversals
                    .iter()
                    .any(|kind| matches!(kind, TraverseKind::Turn(turn) if turn.parent == joint))
            {
                return Err(Rejection::OccupiedTrack);
            }
            for turn in claims.standard_claims_at(joint) {
                debit(work, 1)?;
                if proof.traversals.contains(&TraverseKind::Turn(turn)) {
                    return Err(Rejection::BusyConflict);
                }
            }
            for claim in claims.mini_claims_at(joint) {
                debit(work, 1)?;
                let (turn, lanes) = claim.traversals();
                if proof.traversals.contains(&TraverseKind::Turn(turn))
                    || lanes.iter().any(|lane| proof.lanes.contains(lane))
                {
                    return Err(Rejection::BusyConflict);
                }
            }
        }
        for &traversal in &proof.traversals {
            debit(work, 1)?;
            if trains
                .localisations
                .get(&traversal)
                .is_some_and(|owners| !owners.is_empty())
            {
                return Err(Rejection::OccupiedTrack);
            }
            for owner in grid.remaining_routes().owners(traversal) {
                debit(work, 1)?;
                let itinerary = match owner {
                    TraversalOwner::Human(id) => sim
                        .world()
                        .humans
                        .get(id)
                        .filter(|human| human.location == crate::transportation::Location::Outside)
                        .map(|human| &human.it),
                    TraversalOwner::Vehicle(id) => sim
                        .world()
                        .vehicles
                        .get(id)
                        .filter(|vehicle| !vehicle.vehicle.state.is_parked())
                        .map(|vehicle| &vehicle.it),
                    TraversalOwner::Train(id) => sim.world().trains.get(id).map(|train| &train.it),
                };
                if let Some(itinerary) = itinerary {
                    let uses = itinerary
                        .get_travers()
                        .is_some_and(|step| step.kind == traversal);
                    let route = itinerary.get_route();
                    debit(work, route.map_or(0, |route| route.reversed_route.len()))?;
                    if uses
                        || route.is_some_and(|route| {
                            route
                                .reversed_route
                                .iter()
                                .any(|step| step.kind == traversal)
                        })
                    {
                        return Err(if matches!(owner, TraversalOwner::Train(_)) {
                            Rejection::OccupiedTrack
                        } else {
                            Rejection::BusyConflict
                        });
                    }
                    proof.covered_owners.insert(owner);
                }
            }
        }

        for (&id, roads) in &projection.roads {
            if roads[0]
                .as_ref()
                .zip(roads[1].as_ref())
                .is_some_and(|(old, new)| {
                    old.width == new.width
                        && old
                            .interfaced_points()
                            .iter()
                            .eq(new.interfaced_points().iter())
                })
            {
                continue;
            }
            if projection.deck_support.contains_key(&id) {
                for road in roads.iter().flatten() {
                    add_path(road.interfaced_points(), road.width * 0.5, work)?;
                }
            }
        }

        let parking = sim.read::<crate::map_dynamic::parking::ParkingManagement>();
        let mut parked = Vec::new();
        for &road in &proof.roads {
            debit(work, 1)?;
            let Some(road) = map.get(road) else { continue };
            for (lane, kind) in road.lanes_iter() {
                debit(work, 1)?;
                if kind != LaneKind::Parking {
                    continue;
                }
                for spot in map.apron_spots(lane) {
                    debit(work, 1)?;
                    let owner = parking.vehicle_claimant(spot);
                    proof.parked_claims.push((spot, owner));
                    if let Some(vehicle) = owner.and_then(|owner| sim.world().vehicles.get(owner)) {
                        if vehicle.collider.is_none() && vehicle.vehicle.state.is_parked() {
                            parked.push(edit_body_axis(
                                vehicle.trans.pos,
                                vehicle.trans.dir.xy(),
                                vehicle.vehicle.kind.width() * 0.5,
                            ));
                        }
                    }
                }
            }
        }

        // Test the body capsule on the same deck. The XY query includes the
        // longest body and visits only cells intersecting each changed envelope.
        let margin = VehicleKind::Bus.width() * 0.5;
        let cells = grid.storage();
        let mut occupied = |area: AABB, overlaps: &dyn Fn(Segment3, f32) -> bool| {
            let body_bounds = area.expand(margin);
            let query = body_bounds.expand(grid.edit_pose_drift());
            let (left, bottom) = cells.cell_id(query.ll);
            let (right, top) = cells.cell_id(query.ur);
            let width = left.abs_diff(right) as usize + 1;
            let height = bottom.abs_diff(top) as usize + 1;
            debit(work, width.saturating_mul(height))?;
            for (handle, pos) in grid.query(query.ll, query.ur) {
                debit(work, 1)?;
                let Some((_, body)) = grid.get(handle) else {
                    continue;
                };
                if !query.contains(pos) {
                    continue;
                }
                if body_bounds.contains(pos) {
                    let (axis, radius) = edit_body_axis(pos.z(body.height), body.dir, body.radius);
                    if overlaps(axis, radius) {
                        return Err(Rejection::BusyConflict);
                    }
                }
                let pose = match grid.bound_owner(sim.world(), handle, body.group) {
                    Some(TraversalOwner::Human(id)) => Some(&sim.world().humans[id].trans),
                    Some(TraversalOwner::Vehicle(id)) => Some(&sim.world().vehicles[id].trans),
                    _ => None,
                };
                if let Some(pose) = pose.filter(|pose| body_bounds.contains(pose.pos.xy())) {
                    if pose.pos != pos.z(body.height) || pose.dir.xy() != body.dir {
                        let (axis, radius) = edit_body_axis(pose.pos, pose.dir.xy(), body.radius);
                        if overlaps(axis, radius) {
                            return Err(Rejection::BusyConflict);
                        }
                    }
                }
            }
            for &(axis, radius) in &parked {
                debit(work, 1)?;
                if overlaps(axis, radius) {
                    return Err(Rejection::BusyConflict);
                }
            }
            Ok(())
        };
        for (path, half_width) in paths {
            let area = path.flatten().bbox().expand(half_width);
            occupied(area, &|axis, radius| {
                // Clip the grade to the body's deck before testing horizontal overlap.
                deck_segment_at_height(path, axis.src.z).is_some_and(|deck| {
                    segments_close(
                        Segment3::new(deck.src.xy().z0(), deck.dst.xy().z0()),
                        Segment3::new(axis.src.xy().z0(), axis.dst.xy().z0()),
                        (half_width + radius).powi(2),
                    )
                })
            })?;
        }
        for (&id, sides) in &projection.support {
            if sides[0] == sides[1] {
                continue;
            }
            for (bounds, joint) in sides.iter().zip(&projection.junctions[&id]) {
                let (Some(bounds), Some(joint)) = (bounds, joint) else {
                    continue;
                };
                occupied(*bounds, &|axis, radius| {
                    (axis.src.z - joint.pos.z).abs() <= 1.0
                        && bounds.expand(radius).intersects(&axis.flatten().bbox())
                })?;
            }
        }
        Ok(proof)
    }

    pub(crate) fn matches(&self, sim: &Simulation) -> bool {
        let parking = sim.read::<crate::map_dynamic::parking::ParkingManagement>();
        self.edit_epoch == sim.read::<TransportGrid>().edit_epoch()
            && self
                .parked_claims
                .iter()
                .all(|&(spot, owner)| parking.vehicle_claimant(spot) == owner)
    }
}

fn edit_body_axis(position: Vec3, heading: Vec2, half_extent: f32) -> (Segment3, f32) {
    let radius = half_extent.min(1.0);
    let extent = heading
        .try_normalize_to((half_extent - radius).max(0.0))
        .unwrap_or(Vec2::ZERO)
        .z0();
    (Segment3::new(position - extent, position + extent), radius)
}

fn deck_segment_at_height(path: Segment3, height: f32) -> Option<Segment3> {
    let (a, b) = if path.src.z <= path.dst.z {
        (path.src, path.dst)
    } else {
        (path.dst, path.src)
    };
    let (low, high) = (height - 1.0, height + 1.0);
    if b.z < low || a.z > high {
        return None;
    }
    let rise = b.z - a.z;
    if rise == 0.0 {
        return Some(path);
    }
    Some(Segment3::new(
        a.lerp(b, ((low - a.z) / rise).max(0.0)),
        a.lerp(b, ((high - a.z) / rise).min(1.0)),
    ))
}

/// A scoped commit publishes these resource effects before the next subedit.
/// The caller binds the staged map records and checks this plan before writes.
pub(crate) struct PreparedAccessEffects {
    before: StaticEditRevision,
    edit_epoch: u64,
    aprons: crate::souls::service_dispatch::ScopedAprons,
    stops: ScopedStops,
    bays: crate::map_dynamic::parking::ScopedBays,
    driving_changed: bool,
    walking_changed: bool,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) struct CoveredAccessRevisions {
    pub(crate) walking: u64,
    pub(crate) driving: u64,
}

impl PreparedAccessEffects {
    pub(crate) fn prepare(
        sim: &Simulation,
        map: &Map,
        projected: &Map,
        projection: &StaticTopologyProjection,
        proof: &LocalUseProof,
        work: &mut usize,
    ) -> Result<Self, Rejection> {
        if !proof.matches(sim) || StaticEditRevision::new(map) != projection.revision {
            return Err(Rejection::ConstructionChanged);
        }
        let mut roads = proof.roads.clone();
        let mut sites: BTreeSet<BuildingID> = projection
            .sites
            .iter()
            .filter_map(|site| match site {
                ProjectKind::Building(site) => Some(*site),
                _ => None,
            })
            .collect();

        for &area in &proof.areas {
            let area = area.expand(transit::STOP_ACCESS_REACH);
            map.spatial_map()
                .reserve_construction_query(area, work)
                .map_err(|_| Rejection::RoadWorkLimit)?;
            for item in map
                .spatial_map()
                .query(area, ProjectFilter::ROAD | ProjectFilter::BUILDING)
            {
                debit(work, 1)?;
                match item {
                    ProjectKind::Road(road) => {
                        roads.insert(road);
                    }
                    ProjectKind::Building(site) => {
                        sites.insert(site);
                    }
                    _ => {}
                }
            }
        }
        let aprons = crate::souls::service_dispatch::prepare_scoped_aprons(
            sim, map, projected, &roads, &sites, work,
        )?;
        let stops =
            transit::prepare_scoped_stops(sim, projected, &proof.lanes, &proof.areas, work)?;
        let bays = sim
            .read::<crate::map_dynamic::parking::ParkingManagement>()
            .prepare_scoped_bays(map, projected, &roads, &sites, work)?;
        let (old_walking, old_driving) = map.directed_route_revision();
        let (new_walking, new_driving) = projected.directed_route_revision();
        let walking_changed = old_walking != new_walking;
        let driving_changed = walking_changed || old_driving != new_driving;
        Ok(Self {
            before: StaticEditRevision::new(map),
            edit_epoch: proof.edit_epoch,
            aprons,
            stops,
            bays,
            driving_changed,
            walking_changed,
        })
    }

    pub(crate) fn matches(&self, sim: &Simulation, before: &Map) -> bool {
        self.before == StaticEditRevision::new(before)
            && self.edit_epoch == sim.read::<TransportGrid>().edit_epoch()
            && self.aprons.matches(sim)
            && self.stops.matches(sim)
            && self
                .bays
                .matches(&sim.read::<crate::map_dynamic::parking::ParkingManagement>())
    }

    pub(crate) fn apply(self, sim: &mut Simulation) -> CoveredAccessRevisions {
        crate::souls::service_dispatch::apply_scoped_aprons(sim, self.aprons);
        transit::apply_scoped_stops(sim, self.stops);
        sim.write::<crate::map_dynamic::parking::ParkingManagement>()
            .apply_scoped_bays(self.bays);
        if self.walking_changed || self.driving_changed {
            transit::scoped_transit_revision(&sim.resources, self.driving_changed);
        }
        if self.driving_changed {
            crate::economy::cargo::scoped_route_revision(sim);
        }
        let (walking, driving) = sim.map().directed_route_revision();
        CoveredAccessRevisions { walking, driving }
    }
}
