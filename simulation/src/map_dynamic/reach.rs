//! The one reachability rule every destination choice shares (PI-HOTFIX-0161-H).
//!
//! A resident cut off by a road must not be shown "path not found" while some
//! mode still reaches the destination: walking, the household's own car (a
//! driving route from where it stands), or a transit line connecting the two
//! sides. Destination choice, retail credit and hiring all ask this one rule.

use geom::Vec3;

use crate::economy::WalkingComponents;
use crate::map::{Building, Map};
use crate::map_dynamic::{can_drive, Transit};

/// Whether a resident standing at `origin` can reach `target` by any mode the
/// household has: on foot, by its own car standing at `car`, or by a transit
/// line connecting the two sides.
pub(crate) fn any_mode_reaches(
    map: &Map,
    walking: &mut WalkingComponents,
    origin: Vec3,
    target: &Building,
    car: Option<Vec3>,
    transit: Option<&Transit>,
) -> bool {
    walk_reaches(map, walking, origin, target)
        || car.is_some_and(|pos| car_reaches(map, walking, origin, pos, target))
        || transit.is_some_and(|network| transit_connects(network, walking, map, origin, target))
}

/// The whole trip a car-using resident would actually take: walk to the car
/// where it stands, drive to the road the building fronts, and walk from the
/// drop-off point to the door. A car the resident cannot reach on foot, or a
/// frontage whose door no walk reaches, is not a usable trip (PI-HOTFIX-0161-H
/// review). Parking availability does not gate the trip: when no bay is free
/// the router drops the resident at the curb and walks them in, so the final
/// walk — not a spot — is what decides.
fn car_reaches(
    map: &Map,
    walking: &mut WalkingComponents,
    origin: Vec3,
    car: Vec3,
    target: &Building,
) -> bool {
    let Some(road) = target.connected_road.and_then(|road| map.get(road)) else {
        return false;
    };
    let anchor = road.points.project(target.door_pos);
    // Walk to the car where it stands.
    if !walk_leg_reaches(map, walking, origin, car) {
        return false;
    }
    // Drive to the frontage, then walk from the drop-off point to the door.
    // A door that happens to sit beside an unrelated stretch of asphalt must
    // not make a disconnected frontage car-reachable: the building is only
    // served by the road it is actually connected to, so the drive is aimed
    // at that road's frontage point, not at the door.
    let (Some(dropoff), Some(door)) = (
        walking.component_at(map, anchor),
        walking.door_component(map, target),
    ) else {
        return false;
    };
    dropoff == door && can_drive(map, car, anchor)
}

/// Whether a pedestrian leg exists between two positions: both sit on a
/// walking component and it is the same one. The cheap check every fallback
/// shares — the router's drive-to-walk drop-offs ask it before emitting a
/// `WalkTo` that could never complete.
pub(crate) fn walk_leg_reaches(
    map: &Map,
    walking: &mut WalkingComponents,
    from: Vec3,
    to: Vec3,
) -> bool {
    match (walking.component_at(map, from), walking.component_at(map, to)) {
        (Some(from), Some(to)) => from == to,
        _ => false,
    }
}

/// Whether the resident can walk to the target's door: same walking component
/// and a route on it.
pub(crate) fn walk_reaches(
    map: &Map,
    walking: &mut WalkingComponents,
    origin: Vec3,
    target: &Building,
) -> bool {
    walking
        .component_at(map, origin)
        .is_some_and(|start| walking.reaches_building(map, start, target))
}
/// Whether a line with RUNNING service connects a stop walkable from `origin`
/// with a stop walkable from the target's door. "Running" means scheduled
/// (not suspended, at least one vehicle) and at least one bus actually runs
/// it: an unsuspended line nobody drives carries nobody (PI-HOTFIX-0161-H
/// review).
pub(crate) fn transit_connects(
    transit: &Transit,
    walking: &mut WalkingComponents,
    map: &Map,
    origin: Vec3,
    target: &Building,
) -> bool {
    let (Some(from), Some(to)) = (
        walking.component_at(map, origin),
        walking.door_component(map, target),
    ) else {
        return false;
    };
    if from == to {
        // Walking already covers it; transit adds nothing.
        return false;
    }
    let served = |line: &crate::map_dynamic::transit::TransitLine| {
        line.target_vehicles > 0
            && transit.runs.values().any(|run| run.line == line.id)
    };
    transit.lines.values().any(|line| {
        if line.suspended || !served(line) {
            return false;
        }
        let mut has_from = false;
        let mut has_to = false;
        for &stop in &line.stops {
            let Some(stop) = transit.stops.get(stop) else {
                continue;
            };
            has_from |= walking.component_at(map, stop.walk_pos) == Some(from);
            has_to |= walking.component_at(map, stop.walk_pos) == Some(to);
            if has_from && has_to {
                return true;
            }
        }
        false
    })
}