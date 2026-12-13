use std::collections::{BTreeMap, BTreeSet};

use geom::{Intersect, Segment, Segment3, Shape, Transform, Vec2, Vec3, AABB};
use serde::{Deserialize, Serialize};

use crate::map_dynamic::Itinerary;
use crate::transportation::{
    put_pedestrian_in_transport_grid, put_vehicle_in_transport_grid, Location, TransportGrid,
    VehicleKind, VehicleState,
};
use crate::{HumanID, Simulation, VehicleID};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ServiceTripPhase {
    Boarding,
    Merging,
    Outbound,
    Parking,
    WalkingToSite,
    Working,
    WalkingToTruck,
    LeavingScene,
    Returning,
    Docking,
    LeavingTruck,
    Servicing,
    Unloading,
    Handover,
    Staging,
}

// A capsule around the whole truck (including front and rear) bounds its body
// throughout the sweep, independent of heading between waypoints.
pub(super) const SWEEP_RADIUS: f32 = 3.0;
const TRUCK_OVERHANG: f32 = 3.0;
pub(super) const SWEEP_DECK: f32 = 1.25;

#[derive(Clone, Copy, Debug)]
pub struct SweepClaim {
    pub(super) path: [Vec3; 17],
    pub(super) bounds: AABB,
    pub(super) pocket: Option<Vec3>,
}

impl SweepClaim {
    pub fn new(mut path: [Vec3; 17], pocket: Option<Vec3>) -> Self {
        path[0] -= (path[1] - path[0]).normalize() * TRUCK_OVERHANG;
        path[16] += (path[16] - path[15]).normalize() * TRUCK_OVERHANG;
        let mut bounds = Segment::new(path[0].xy(), path[16].xy()).bbox();
        for point in path.iter().chain(pocket.iter()) {
            bounds = bounds.union(AABB::new_ll_ur(point.xy(), point.xy()));
        }
        Self {
            path,
            bounds: bounds.expand(SWEEP_RADIUS),
            pocket,
        }
    }

    pub(super) fn blocks(&self, from: Vec3, to: Vec3, radius: f32) -> bool {
        let movement = Segment::new(from.xy(), to.xy());
        if !self.bounds.expand(radius).intersects(&movement.bbox()) {
            return false;
        }
        let same_deck = |z: f32| (from.z - z).abs().min((to.z - z).abs()) <= SWEEP_DECK;
        let hits = |segment: Segment, clearance: f32| {
            if movement.distance(&segment) >= clearance {
                return false;
            }
            let start_distance = segment.project(from.xy()).distance2(from.xy());
            start_distance >= clearance * clearance
                || segment.project(to.xy()).distance2(to.xy()) <= start_distance
        };
        self.path.windows(2).any(|pair| {
            same_deck(pair[0].z)
                && hits(
                    Segment::new(pair[0].xy(), pair[1].xy()),
                    SWEEP_RADIUS + radius,
                )
        }) || self.pocket.is_some_and(|pocket| {
            same_deck(pocket.z) && hits(Segment::new(pocket.xy(), pocket.xy()), 1.1 + radius)
        })
    }
}

/// Deterministic broad phase shared by sweep and frontage claims.
pub(super) struct ClaimGrid<Key> {
    rows: BTreeMap<i32, BTreeMap<i32, BTreeSet<Key>>>,
}

impl<Key> Default for ClaimGrid<Key> {
    fn default() -> Self {
        Self {
            rows: BTreeMap::new(),
        }
    }
}

fn cell(position: Vec2) -> (i32, i32) {
    const METRES: f32 = 64.0;
    (
        (position.x / METRES).floor() as i32,
        (position.y / METRES).floor() as i32,
    )
}

pub(super) fn valid_claim_bounds(bounds: AABB) -> bool {
    const MAX_CELLS: i64 = 64;
    if !bounds.ll.is_finite()
        || !bounds.ur.is_finite()
        || bounds.ll.x > bounds.ur.x
        || bounds.ll.y > bounds.ur.y
    {
        return false;
    }
    let (left, bottom) = cell(bounds.ll);
    let (right, top) = cell(bounds.ur);
    let columns = i64::from(right) - i64::from(left) + 1;
    let rows = i64::from(top) - i64::from(bottom) + 1;
    columns <= MAX_CELLS && rows <= MAX_CELLS && columns * rows <= MAX_CELLS
}

impl<Key: Copy + Ord> ClaimGrid<Key> {
    pub fn insert(&mut self, key: Key, bounds: AABB) {
        let (left, bottom) = cell(bounds.ll);
        let (right, top) = cell(bounds.ur);
        for y in bottom..=top {
            let row = self.rows.entry(y).or_default();
            for x in left..=right {
                row.entry(x).or_default().insert(key);
            }
        }
    }

    pub fn remove(&mut self, key: Key, bounds: AABB) {
        let (left, bottom) = cell(bounds.ll);
        let (right, top) = cell(bounds.ur);
        for y in bottom..=top {
            let row = self.rows.get_mut(&y).expect("indexed claim row");
            for x in left..=right {
                let cell = row.get_mut(&x).expect("indexed claim cell");
                cell.remove(&key);
                if cell.is_empty() {
                    row.remove(&x);
                }
            }
            if row.is_empty() {
                self.rows.remove(&y);
            }
        }
    }

    pub fn any<'a, Value: 'a>(
        &self,
        bounds: AABB,
        records: impl Fn(Key) -> &'a Value,
        record_bounds: impl Fn(&Value) -> AABB,
        work: &mut QueryWork,
        mut test: impl FnMut(Key, &Value) -> bool,
    ) -> bool {
        let (left, bottom) = cell(bounds.ll);
        let (right, top) = cell(bounds.ur);
        for (&y, row) in self.rows.range(bottom..=top) {
            for (&x, cell_keys) in row.range(left..=right) {
                if !work.charge() {
                    return false;
                }
                work.cells += 1;
                for &key in cell_keys {
                    if !work.charge() {
                        return false;
                    }
                    let record = records(key);
                    let (record_left, record_bottom) = cell(record_bounds(record).ll);
                    // The first shared cell owns the query.
                    if (x, y) != (record_left.max(left), record_bottom.max(bottom)) {
                        continue;
                    }
                    work.tested += 1;
                    if test(key, record) {
                        return true;
                    }
                }
            }
        }
        false
    }
}

#[derive(Default)]
pub(super) struct QueryWork {
    pub cells: usize,
    pub tested: usize,
    pub remaining: Option<usize>,
    pub exhausted: bool,
}

impl QueryWork {
    fn charge(&mut self) -> bool {
        if let Some(remaining) = &mut self.remaining {
            if *remaining == 0 {
                self.exhausted = true;
                return false;
            }
            *remaining -= 1;
        }
        true
    }
}

pub(super) fn start_sweep(sim: &mut Simulation, truck: VehicleID, path: &[Vec3]) {
    let vehicle = &sim.world.vehicles[truck];
    let collider = vehicle.collider.unwrap_or_else(|| {
        put_vehicle_in_transport_grid(sim, VehicleKind::Truck.width(), vehicle.trans)
    });
    sim.resources
        .write::<TransportGrid>()
        .get_mut(collider.0)
        .unwrap()
        .1
        .height = vehicle.trans.pos.z;
    let vehicle = &mut sim.world.vehicles[truck];
    vehicle.collider = Some(collider);
    vehicle.vehicle.state = VehicleState::Driving;
    vehicle.it = Itinerary::service_sweep(path);
}

pub(super) fn park_at(sim: &mut Simulation, truck: VehicleID, pose: Transform, obstacle: bool) {
    let collider = {
        let vehicle = &mut sim.world.vehicles[truck];
        vehicle.trans = pose;
        vehicle.speed.0 = 0.0;
        vehicle.it = Itinerary::NONE;
        vehicle.vehicle.state = VehicleState::ParkedAtDepot;
        if obstacle {
            // A temporary roadside stop keeps its collision body until
            // departure so passing traffic queues behind the engine.
            vehicle.collider
        } else {
            vehicle.collider.take()
        }
    };
    if !obstacle {
        if let Some(collider) = collider {
            sim.resources
                .write::<TransportGrid>()
                .remove_maintain(collider.0);
        }
    }
}

pub(super) fn board(sim: &mut Simulation, truck: VehicleID, id: HumanID) {
    let mut grid = sim.resources.write::<TransportGrid>();
    sim.world.edit_human(id, |human| {
        if let Some(collider) = human.collider.take() {
            grid.remove_maintain(collider.0);
        }
        human.speed.0 = 0.0;
        human.location = Location::Vehicle(truck);
        human.it = Itinerary::NONE;
    });
}

pub(super) fn exit_truck(sim: &mut Simulation, id: HumanID, position: Vec3, door: Vec3) {
    let mut grid = sim.resources.write::<TransportGrid>();
    sim.world.edit_human(id, |human| {
        human.trans.pos = position;
        human.location = Location::Outside;
        human.collider = Some(put_pedestrian_in_transport_grid(&mut grid, position));
        human.it = Itinerary::simple(vec![door]);
    });
}

/// Whether the sweep corridor is free of other actors. `ignore_behind` exempts
/// actors queued behind the path's start segment: a departing truck pulls out
/// forward, and traffic waiting at its tail must not hold it in place forever.
pub(super) fn sweep_clear<const N: usize>(
    sim: &Simulation,
    truck: VehicleID,
    claim: &SweepClaim,
    crew: [Option<HumanID>; N],
    ignore_behind: bool,
) -> bool {
    let own = sim
        .get(truck)
        .and_then(|vehicle| vehicle.collider)
        .map(|c| c.0);
    let responders = crew.map(|id| id.and_then(|id| sim.get(id)?.collider).map(|c| c.0));
    let grid = sim.read::<TransportGrid>();
    let bounds = claim.bounds.expand(VehicleKind::Bus.width() * 0.5);
    for (work, (handle, position)) in grid.query_aabb(bounds.ll, bounds.ur).enumerate() {
        if work >= 256 {
            return false;
        }
        if Some(handle) == own || responders.contains(&Some(handle)) {
            continue;
        }
        if grid.get(handle).is_some_and(|(_, actor)| {
            let pos = position.z(actor.height);
            let on_path = claim.path.windows(2).enumerate().any(|(window, pair)| {
                let nearest = Segment3::new(pair[0], pair[1]).project(pos);
                if (nearest.z - pos.z).abs() > SWEEP_DECK
                    || !nearest.xy().is_close(position, SWEEP_RADIUS + actor.radius)
                {
                    return false;
                }
                if ignore_behind && window == 0 {
                    let seg = pair[1] - pair[0];
                    return (pos - pair[0]).dot(seg) >= 0.0;
                }
                true
            });
            on_path
                || claim.pocket.is_some_and(|pocket| {
                    (pocket.z - pos.z).abs() <= SWEEP_DECK
                        && pocket.xy().is_close(position, 1.1 + actor.radius)
                })
        }) {
            return false;
        }
    }
    true
}

pub(super) fn board_from_building(
    sim: &mut Simulation,
    site: crate::map::BuildingID,
    vehicle: VehicleID,
    person: HumanID,
) {
    sim.write::<crate::map_dynamic::BuildingInfos>()
        .get_out(site, crate::SoulID::Human(person));
    crate::souls::lifecycle::hold_health_patient(sim, person);
    board(sim, vehicle, person);
}

pub(super) fn enter_building(sim: &mut Simulation, site: crate::map::BuildingID, person: HumanID) {
    let position = sim.map().get(site).unwrap().door_pos;
    sim.write::<crate::map_dynamic::BuildingInfos>()
        .get_in(site, crate::SoulID::Human(person));
    sim.world.edit_human(person, |human| {
        human.location = Location::Building(site);
        human.trans.pos = position;
    });
}

pub(super) fn detach_service_person(
    sim: &mut Simulation,
    vehicle: VehicleID,
    person: HumanID,
    position: Vec3,
) {
    if sim
        .get(person)
        .is_some_and(|human| human.location == Location::Vehicle(vehicle))
    {
        exit_truck(sim, person, position, position);
        sim.world
            .edit_human(person, |human| human.it = Itinerary::NONE);
    }
}

use super::access::{self, DirectedLaneAnchor};
use crate::map::{LaneKind, Map, TraverseKind};
use crate::VehicleEnt;

pub(super) fn road_stops(
    map: &Map,
    frontage: Option<crate::map::RoadID>,
    door: Vec3,
) -> Vec<DirectedLaneAnchor> {
    let Some(road) = frontage.and_then(|road| map.get(road)) else {
        return Vec::new();
    };
    // Preserve normal junction clearance in either direction. A two-way
    // frontage may have only one approach that can complete the round trip.
    let margin = VehicleKind::Truck.width() + 8.0;
    road.lanes_iter()
        .filter(|&(_, kind)| kind == LaneKind::Driving)
        .filter_map(|(id, _)| {
            let points = &map.get(id)?.points;
            if points.length() < 2.0 * margin {
                return None;
            }
            let offset = points
                .length_at_proj(points.project(door))
                .clamp(margin, points.length() - margin);
            if door.distance2(points.point_along(offset)) > 40.0 * 40.0 {
                return None;
            }
            Some(DirectedLaneAnchor {
                lane: id,
                offset_cm: (offset * 100.0).round() as u32,
            })
        })
        .collect()
}

pub(super) fn anchor_position(map: &Map, anchor: DirectedLaneAnchor) -> Option<Vec3> {
    let lane = map.get(anchor.lane)?;
    let offset = anchor.offset_cm as f32 / 100.0;
    (lane.kind == LaneKind::Driving && offset <= lane.points.length() + 0.01)
        .then(|| lane.points.point_along(offset))
}

pub(super) fn arrived(sim: &Simulation, vehicle: VehicleID, anchor: DirectedLaneAnchor) -> bool {
    let vehicle = &sim.world.vehicles[vehicle];
    vehicle
        .it
        .has_ended(sim.read::<prototypes::GameTime>().timestamp)
        && anchor_position(&sim.map(), anchor)
            .is_some_and(|end| vehicle.trans.pos.is_close(end, 1.0))
        && vehicle.speed.0 < 0.2
}

pub(super) fn vehicle_anchor(map: &Map, vehicle: &VehicleEnt) -> Option<DirectedLaneAnchor> {
    if let Some(traversable) = vehicle.it.get_travers() {
        if let TraverseKind::Lane(lane) = traversable.kind {
            if let Some(anchor) = access::current_anchor(map, lane, vehicle.trans.pos) {
                return Some(anchor);
            }
        } else if traversable.raw_points(map).is_some() && !vehicle.it.has_ended(0.0) {
            return None;
        }
    }
    let lane = map.nearest_lane(vehicle.trans.pos, LaneKind::Driving, Some(2.0))?;
    access::current_anchor(map, lane, vehicle.trans.pos)
}

pub(super) fn install_drive(sim: &mut Simulation, id: VehicleID, itinerary: Itinerary) {
    let vehicle = &mut sim.world.vehicles[id];
    vehicle.vehicle.state = VehicleState::Driving;
    vehicle.vehicle.wait_time = 0.0;
    vehicle.it = itinerary;
}
