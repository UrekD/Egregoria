use crate::map::{
    LaneKind, Map, ProjectFilter, ProjectKind, Road, RoundaboutGeometry, Traversable,
    TraverseDirection, TraverseKind, Turn, TurnKind,
};
use geom::{Segment3, Vec2, Vec3, AABB};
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
            // TRAM-AUDIT: stranded walkers will also need tram lane clearance.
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
            // TRAM-AUDIT: stranded walkers will also need clearance from tram turns.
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
