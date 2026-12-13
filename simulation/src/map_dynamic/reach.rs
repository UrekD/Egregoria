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
        || car.is_some_and(|pos| car_reaches(map, pos, target))
        || transit.is_some_and(|network| transit_connects(network, walking, map, origin, target))
}

/// Whether the household's car, standing at `car`, can drive to the road the
/// building fronts. A door that happens to sit beside an unrelated stretch of
/// asphalt must not make a disconnected frontage car-reachable: the building is
/// only served by the road it is actually connected to, so the drive is aimed
/// at that road's frontage point, not at the door.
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

/// Whether an unsuspended line connects a stop walkable from `origin` with a
/// stop walkable from the target's door.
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
    transit.lines.values().any(|line| {
        if line.suspended {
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