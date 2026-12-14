//! The one reachability rule every destination choice shares (PI-HOTFIX-0161-H).
//!
//! A resident cut off by a road must not be shown "path not found" while some
//! mode still reaches the destination: walking, the household's own car (a
//! driving route from where it stands), or a transit line connecting the two
//! sides. Destination choice, retail credit and hiring all ask this one rule.
//!
//! PI-HOTFIX-0161-H-fallback: the walk||car||transit rule at the hiring,
//! retail-credit and destination-choice call sites is reverted to master
//! behaviour for v0.16.1 (the open-High review parts move to v0.17,
//! streams/POST-V016-PLAN.md V017-FOLLOWUPS). The helpers stay — including
//! the running-transit rule (a line counts only with running service) — and
//! are exercised directly by tests/hotfix0161.rs until the v0.17 work wires
//! them back in.
#![allow(dead_code)]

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
        || car.is_some_and(|pos| car_reaches(map, pos, target))
        || transit.is_some_and(|network| transit_connects(network, walking, map, origin, target))
}

/// Whether the household's car can drive to the building's frontage: the
/// building fronts a road the car can reach, aimed at that road's frontage
/// point so a door beside an unrelated stretch of asphalt does not make a
/// disconnected frontage car-reachable (PI-HOTFIX-0161-H). This is the metering
/// question every destination choice, retail credit and hiring gate shares:
/// *does the household own a car that reaches the door's street?* Getting the
/// resident to the car, a free bay and the curb-to-door walk are dispatch
/// concerns the router validates when a trip is committed — parking availability
/// deliberately does not gate this: when no bay is free the router drops the
/// resident at the curb and walks them in. A drivable commute therefore counts
/// even from a lot isolated on foot (the household's car is available to the
/// household wherever it stands).
fn car_reaches(map: &Map, car: Vec3, target: &Building) -> bool {
    let Some(road) = target.connected_road.and_then(|road| map.get(road)) else {
        return false;
    };
    let anchor = road.points.project(target.door_pos);
    can_drive(map, car, anchor)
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