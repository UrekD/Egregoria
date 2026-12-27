//! Walking access and direct commutes by personal car or running transit.

use super::router::ServedStops;
use super::LineID;
use crate::map_dynamic::{
    curb_exit, ParkingManagement, NEAR_PARKING_RADIUS, PERSONAL_CAR_ACCESS_RADIUS,
};
use crate::utils::resources::Resources;
use crate::{HumanID, World};
use geom::Vec3;
#[cfg(test)]
use prototypes::Tick;

use crate::economy::WalkingComponents;
use crate::map::{Building, BuildingID, Map};
use crate::map_dynamic::{can_drive, Transit};
use std::collections::{BTreeMap, BTreeSet};

/// Whether a resident standing at `origin` can reach `target` by any mode the
/// household has: on foot, by its own car standing at `car`, or by a transit
/// line connecting the two sides.
#[cfg(test)]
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
#[cfg(test)]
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
    destination_curb(map, walking, target, resources, &mut 0)
        .is_some_and(|pos| can_drive(map, car, pos))
}

/// Scratch for one market update. No moves, parking changes or service edits
/// occur inside the matcher. Rebuild on every pass, including after reload.
#[derive(Default)]
pub(crate) struct HiringAccess {
    pub(crate) work: usize,
    shared: BTreeMap<(BuildingID, BuildingID), bool>,
    curbs: BTreeMap<BuildingID, Option<Vec3>>,
    stops: Option<ServedStops>,
    lines: BTreeMap<BuildingID, BTreeSet<LineID>>,
}

impl HiringAccess {
    pub(crate) fn reaches(
        &mut self,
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
        let origin = home.door_pos;
        let shared = *self.shared.entry((home.id, target.id)).or_insert_with(|| {
            let mut walking = resources.write::<WalkingComponents>();
            let Some(from) = walking.door_component(map, home) else {
                return false;
            };
            if walking.reaches_building(map, from, target) {
                return true;
            }
            let Some(to) = walking.door_component(map, target) else {
                return false;
            };
            if from == to {
                return false;
            }
            let transit = resources.read::<Transit>();
            if transit.runs.is_empty() {
                return false;
            }
            let stops = self.stops.get_or_insert_with(|| {
                ServedStops::new(
                    &transit,
                    super::transit::elapsed_ticks(resources),
                    &mut walking,
                    map,
                )
            });
            for (building, component, pos) in
                [(target.id, to, target.door_pos), (home.id, from, origin)]
            {
                let lines = self
                    .lines
                    .entry(building)
                    .or_insert_with(|| stops.at(&transit, component, pos, &mut self.work));
                if lines.is_empty() {
                    return false;
                }
            }
            !self.lines[&home.id].is_disjoint(&self.lines[&target.id])
        });
        if shared {
            return true;
        }
        let Some(car) = human
            .router
            .personal_car
            .and_then(|id| world.vehicles.get(id))
        else {
            return false;
        };
        let mut walking = resources.write::<WalkingComponents>();
        let drive = *self.curbs.entry(target.id).or_insert_with(|| {
            destination_curb(map, &mut walking, target, resources, &mut self.work)
        });
        drive.is_some_and(|to| {
            let from = car.trans.pos;
            walking
                .door_component(map, home)
                .is_some_and(|lane| walking.component_at(map, from) == Some(lane))
                && can_drive(map, from, to)
        })
    }
}

/// A peek leaves the bay free. The same curb and last walk apply to all
/// applicants for this vacancy, even if the lookup finds no space.
fn destination_curb(
    map: &Map,
    walking: &mut WalkingComponents,
    target: &Building,
    resources: &Resources,
    spent: &mut usize,
) -> Option<Vec3> {
    let mut parking = resources.write::<ParkingManagement>();
    let mut work = 128;
    let spot = [NEAR_PARKING_RADIUS, PERSONAL_CAR_ACCESS_RADIUS]
        .into_iter()
        .find_map(|radius| {
            parking.peek_near_radius(target.door_pos, map, radius, &mut work, |_| false)
        });
    *spent += 128 - work;
    let id = spot?;
    let exit = curb_exit(map.parking.get(id)?.trans);
    walk_reaches(map, walking, exit, target)
        .then(|| map.parking_to_drive_pos(id))
        .flatten()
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
#[cfg(test)]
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
    let index = ServedStops::new(transit, Tick(0), walking, map);
    let mut work = 0;
    !index
        .at(transit, from, origin, &mut work)
        .is_disjoint(&index.at(transit, to, target.door_pos, &mut work))
}
