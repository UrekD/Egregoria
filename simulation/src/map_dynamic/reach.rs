//! The one reachability rule every destination choice shares (PI-HOTFIX-0161-H).
//!
//! A resident cut off by a road must not be shown "path not found" while some
//! mode still reaches the destination: walking, the household's own car (a
//! driving route from where it stands), or a transit line connecting the two
//! sides. Destination choice, retail credit and hiring all ask this one rule.

use crate::map_dynamic::{
    curb_exit, ParkingManagement, NEAR_PARKING_RADIUS, PERSONAL_CAR_ACCESS_RADIUS,
};
use crate::utils::resources::Resources;
use crate::{HumanID, World};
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
    car: Option<(Vec3, &Resources)>,
    transit: Option<&Transit>,
) -> bool {
    walk_reaches(map, walking, origin, target)
        || car.is_some_and(|(pos, resources)| {
            car_reaches(map, walking, origin, pos, target, resources)
        })
        || transit.is_some_and(|network| transit_connects(network, walking, map, origin, target))
}

/// Check the walk to the car, the drive to a free curb and the walk from
/// that curb. Peeking neither reserves a bay nor changes parking statistics.
fn car_reaches(
    map: &Map,
    walking: &mut WalkingComponents,
    origin: Vec3,
    car: Vec3,
    target: &Building,
    resources: &Resources,
) -> bool {
    if target.connected_road.and_then(|id| map.get(id)).is_none()
        || !walking
            .component_at(map, origin)
            .is_some_and(|from| walking.component_at(map, car) == Some(from))
    {
        return false;
    }
    let mut parking = resources.write::<ParkingManagement>();
    let mut work = 128;
    let spot = [NEAR_PARKING_RADIUS, PERSONAL_CAR_ACCESS_RADIUS]
        .into_iter()
        .find_map(|radius| {
            parking.peek_near_radius(target.door_pos, map, radius, &mut work, |_| false)
        });
    spot.is_some_and(|id| {
        map.parking_to_drive_pos(id)
            .is_some_and(|pos| can_drive(map, car, pos))
            && map
                .parking
                .get(id)
                .is_some_and(|spot| walk_reaches(map, walking, curb_exit(spot.trans), target))
    })
}

pub(crate) fn applicant_reaches(
    map: &Map,
    world: &World,
    resources: &Resources,
    id: HumanID,
    target: &Building,
) -> bool {
    let Some(human) = world.humans.get(id) else {
        return false;
    };
    let Some(home) = map.get(human.home.house) else {
        return false;
    };
    let car = human
        .router
        .personal_car
        .and_then(|id| world.vehicles.get(id));
    any_mode_reaches(
        map,
        &mut resources.write::<WalkingComponents>(),
        home.door_pos,
        target,
        car.map(|car| (car.trans.pos, resources)),
        Some(&resources.read::<Transit>()),
    )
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