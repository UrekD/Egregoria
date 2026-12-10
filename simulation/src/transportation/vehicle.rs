pub use pathpark_driveway::*;

use crate::map::{
    spend_water_work, BuildingID, Lane, LaneID, LaneKind, Map, ParkingSpotID, ProjectFilter,
    ProjectKind, MAX_WATER_BATCH_WORK,
};
use crate::map_dynamic::{Itinerary, ParkingManagement, SpotReservation};
use crate::transportation::{TransportGrid, TransportState, TransportationGroup, Transporter};
use crate::utils::rand_provider::RandProvider;
use crate::world::{VehicleEnt, VehicleID};
use crate::Simulation;
use egui_inspect::Inspect;
use geom::Transform;
use geom::{Color, Spline3, Vec2, Vec3};
use ordered_float::OrderedFloat;
use prototypes::GameInstant;
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

/// The duration for the parking animation.
pub const TIME_TO_PARK: f32 = 4.0;

#[derive(Debug, Serialize, Deserialize)]
pub enum VehicleState {
    Parked(SpotReservation),
    Driving,
    /// Panicked when it notices it's in a gridlock
    Panicking(GameInstant),
    RoadToPark(Spline3, f32, SpotReservation),
    ReturningToDepot {
        spot: SpotReservation,
        stopped_ticks: u16,
    },
    ParkedAtDepot,
    /// Stored off the street after an edit leaves no driving lane or bay.
    ParkedOffRoad,
}

impl VehicleState {
    pub(crate) fn curb_reservation(&self) -> Option<&SpotReservation> {
        match self {
            Self::Parked(spot)
            | Self::RoadToPark(_, _, spot)
            | Self::ReturningToDepot { spot, .. } => Some(spot),
            _ => None,
        }
    }

    pub fn is_parked(&self) -> bool {
        matches!(
            self,
            Self::Parked(_) | Self::ParkedAtDepot | Self::ParkedOffRoad
        )
    }
}

debug_inspect_impl!(VehicleState);

#[derive(Copy, Clone, Debug, Serialize, Deserialize, Inspect)]
pub enum VehicleKind {
    Car,
    Truck,
    Bus,
    Tram,
}

#[derive(Debug, Serialize, Deserialize, Inspect)]
pub struct Vehicle {
    pub ang_velocity: f32,
    pub wait_time: f32,
    pub max_speed_multiplier: f32,

    pub state: VehicleState,
    pub kind: VehicleKind,
    pub tint: Color,

    /// Used to detect gridlock
    pub flag: u64,
}

#[must_use]
pub fn put_vehicle_in_transport_grid(sim: &Simulation, w: f32, trans: Transform) -> Transporter {
    Transporter(sim.write::<TransportGrid>().insert(
        trans.pos.xy(),
        TransportState {
            dir: trans.dir.xy(),
            radius: w * 0.5,
            height: trans.pos.z,
            group: TransportationGroup::Vehicles,
            ..Default::default()
        },
    ))
}

impl VehicleKind {
    /// Longitudinal length of the body. Legacy road users use the diameter of
    /// their round collider for both dimensions.
    pub fn body_length(self) -> f32 {
        match self {
            Self::Tram => 22.0,
            _ => self.width(),
        }
    }

    pub fn width(self) -> f32 {
        match self {
            VehicleKind::Car => 4.5,
            VehicleKind::Truck => 6.0,
            VehicleKind::Bus => 9.0,
            VehicleKind::Tram => 3.0,
        }
    }

    pub fn acceleration(self) -> f32 {
        match self {
            VehicleKind::Car => 3.0,
            VehicleKind::Truck => 2.5,
            VehicleKind::Bus => 2.0,
            VehicleKind::Tram => 1.1,
        }
    }

    pub fn deceleration(self) -> f32 {
        match self {
            VehicleKind::Car | VehicleKind::Bus | VehicleKind::Truck => 6.0,
            VehicleKind::Tram => 2.4,
        }
    }

    pub fn min_turning_radius(self) -> f32 {
        match self {
            VehicleKind::Car => 0.5,
            VehicleKind::Truck => 3.0,
            VehicleKind::Bus => 4.0,
            VehicleKind::Tram => 14.0,
        }
    }

    pub fn speed_factor(self) -> f32 {
        match self {
            VehicleKind::Car => 1.0,
            VehicleKind::Truck | VehicleKind::Bus => 0.8,
            VehicleKind::Tram => 10.5 / 9.0,
        }
    }

    pub fn ang_acc(self) -> f32 {
        match self {
            VehicleKind::Car => 1.0,
            VehicleKind::Truck => 0.9,
            VehicleKind::Bus | VehicleKind::Tram => 0.8,
        }
    }
}

impl VehicleEnt {
    pub(crate) fn begin_parking(
        &mut self,
        id: VehicleID,
        trans: Transform,
        spot: SpotReservation,
        parking: &mut ParkingManagement,
    ) {
        parking.claim_vehicle(&spot, id);
        let spline = Spline3 {
            from: self.trans.pos,
            to: trans.pos,
            from_derivative: self.trans.dir * 2.0,
            to_derivative: trans.dir * 2.0,
        };
        self.vehicle.state = VehicleState::RoadToPark(spline, 0.0, spot);
        self.speed.0 = 0.0;
    }
}

pub fn unpark(sim: &mut Simulation, vehicle: VehicleID) {
    if sim.read::<DrivewayTraffic>().owns(vehicle) {
        return;
    }
    let v = unwrap_ret!(sim.world.vehicles.get(vehicle));
    let w = v.vehicle.kind.width();
    let trans = v.trans;
    if matches!(v.vehicle.kind, VehicleKind::Tram)
        || !super::tram_grant::placement_clear(
            &sim.resources,
            trans.pos,
            super::tram_footprint::Footprint::Disc(w * 0.5),
        )
    {
        return;
    }
    let v = &mut sim.world.vehicles[vehicle];

    match std::mem::replace(&mut v.vehicle.state, VehicleState::Driving) {
        VehicleState::Parked(spot) => sim.write::<ParkingManagement>().free(spot),
        VehicleState::ParkedAtDepot | VehicleState::ParkedOffRoad => {}
        state => {
            v.vehicle.state = state;
            log::warn!("Trying to unpark {:?} that wasn't parked", vehicle);
            return;
        }
    }

    let coll = put_vehicle_in_transport_grid(sim, w, trans);

    let v = unwrap_ret!(sim.world.vehicles.get_mut(vehicle));
    v.collider = Some(coll);
    crate::info_views::traffic::arm_unpark(sim, vehicle);
}

/// How far from its old bay a parked car looks for a new one after a map edit removed its spot.
const REANCHOR_RADIUS: f32 = 14.0;

/// A parked car whose spot was removed by a map edit (a road split, merge or lane change) moves to
/// the nearest free bay along the same curb. When there is none it is released onto the road, so
/// its owner can drive it away; it is never deleted.
pub(crate) fn reanchor_parked(sim: &mut Simulation, vehicle: VehicleID) {
    let mut remaining = MAX_WATER_BATCH_WORK;
    if !try_reanchor_parked(sim, vehicle, true, &mut remaining) {
        recover_edit_vehicles(sim, &[vehicle], &mut remaining);
    }
}

fn try_reanchor_parked(
    sim: &mut Simulation,
    vehicle: VehicleID,
    keep_curb_pose: bool,
    remaining: &mut usize,
) -> bool {
    if sim.read::<DrivewayTraffic>().owns(vehicle) {
        return true;
    }
    let Some(v) = sim.world.vehicles.get(vehicle) else {
        return true;
    };
    let VehicleState::Parked(old) = &v.vehicle.state else {
        return true;
    };
    let unchanged = sim
        .map()
        .parking
        .get(old.id())
        .map(|bay| bay.trans)
        .filter(|_| !sim.read::<ParkingManagement>().is_masked(old.id()));
    if let Some(at) = unchanged {
        sim.world.vehicles[vehicle].trans = at;
        return true;
    }
    let (trans, width) = (v.trans, v.vehicle.kind.width());
    let masked = sim.read::<ParkingManagement>().is_masked(old.id());
    let new_spot = {
        let map = sim.map();
        reserve_replacement_bay(
            &map,
            &mut sim.write::<ParkingManagement>(),
            trans,
            !masked,
            remaining,
        )
    };
    let release_pose = if new_spot.is_none() {
        let at_live_curb = keep_curb_pose && !masked && {
            let map = sim.map();
            live_curb_pose(&map, trans, remaining).unwrap_or(false)
        };
        let pose = if at_live_curb {
            Some(trans)
        } else {
            edit_lane_pose(
                &sim.map(),
                &sim.read::<TransportGrid>(),
                trans,
                LaneKind::Driving,
                width * 0.5,
                None,
                &[],
                remaining,
                |_, _| Some(true),
            )
        };
        let Some(pose) = pose else {
            return false;
        };
        Some(pose)
    } else {
        None
    };
    apply_parking_relocation(sim, vehicle, new_spot, None, release_pose);
    true
}

/// A topology edit detached this bay from the building it serves. Use the same
/// relocation as a removed curb spot, with the site's reanchored bays as targets.
pub(crate) fn reanchor_freight_truck(sim: &mut Simulation, vehicle: VehicleID, site: BuildingID) {
    let Some(trans) = sim.world.vehicles.get(vehicle).map(|actor| actor.trans) else {
        return;
    };
    let (new_spot, dock) = {
        let map = sim.map();
        let Some(building) = map.get(site) else {
            return;
        };
        let near = building.door_pos;
        let mut parking = sim.write::<ParkingManagement>();
        let spot = building.connected_road.and_then(|_| {
            parking.reserve_freight_curb(
                &map, site, near, None, crate::map_dynamic::FreightParking::PriorityReturn,
            ).ok()
        });
        let parked = spot.map(|spot| {
            let transform = spot.get(&map.parking).unwrap().trans;
            (spot, transform)
        });
        let dock = sim
            .read::<crate::map_dynamic::BuildingInfos>()
            .owner(site)
            .and_then(|owner| match owner {
                crate::SoulID::GoodsCompany(id) => sim.world.companies.get(id),
                _ => None,
            })
            .filter(|company| company.comp.trucks.contains(&vehicle))
            .map(|_| near);
        (parked, dock)
    };
    let release_pose = (new_spot.is_none() && dock.is_none()).then_some(trans);
    apply_parking_relocation(sim, vehicle, new_spot, dock, release_pose);
}

fn apply_parking_relocation(
    sim: &mut Simulation,
    vehicle: VehicleID,
    new_spot: Option<(SpotReservation, Transform)>,
    depot_door: Option<Vec3>,
    release_pose: Option<Transform>,
) {
    let v = &sim.world.vehicles[vehicle];
    let old = match &v.vehicle.state {
        VehicleState::Parked(spot) | VehicleState::RoadToPark(_, _, spot) => spot.id(),
        _ => return,
    };
    if matches!(v.vehicle.kind, VehicleKind::Truck) {
        if let Some((spot, _)) = &new_spot {
            sim.write::<ParkingManagement>()
                .track_truck_reservation(spot);
        }
        sim.write::<crate::economy::cargo::CargoBook>()
            .relocate_truck_parking(vehicle, old, new_spot.as_ref().map(|(spot, _)| spot.id()));
    }
    let width = v.vehicle.kind.width();
    let placement_held = release_pose.is_some_and(|pose| {
        !super::tram_grant::placement_clear(
            &sim.resources,
            pose.pos,
            super::tram_footprint::Footprint::Disc(width * 0.5),
        )
    });
    let release_pose = release_pose.filter(|_| !placement_held);
    if let Some(collider) = sim.world.vehicles[vehicle].collider.take() {
        sim.write::<TransportGrid>().remove_maintain(collider.0);
    }
    let released = release_pose.map(|pose| put_vehicle_in_transport_grid(sim, width, pose));
    let v = &mut sim.world.vehicles[vehicle];
    let previous = std::mem::replace(&mut v.vehicle.state, VehicleState::Driving);
    if let VehicleState::Parked(old) | VehicleState::RoadToPark(_, _, old) = previous {
        sim.resources.write::<ParkingManagement>().free(old);
    }
    v.speed.0 = 0.0;
    if let Some((spot, at)) = new_spot {
        sim.resources
            .write::<ParkingManagement>()
            .claim_vehicle(&spot, vehicle);
        v.vehicle.state = VehicleState::Parked(spot);
        v.trans = at;
    } else if let Some(door) = depot_door {
        v.vehicle.state = VehicleState::ParkedAtDepot;
        v.trans.pos = door;
    }
    v.collider = released;
    if placement_held {
        v.vehicle.state = if matches!(v.vehicle.kind, VehicleKind::Truck) {
            VehicleState::ParkedAtDepot
        } else {
            VehicleState::ParkedOffRoad
        };
        v.it = Itinerary::NONE;
    }
    if let Some(pose) = release_pose {
        v.trans = pose;
    }
}

/// Charge the spatial query before walking local roads and their lane lists.
fn nearby_edit_lanes<'a>(
    map: &'a Map,
    center: Vec2,
    radius: f32,
    kind: LaneKind,
    remaining: &mut usize,
) -> Option<Vec<&'a Lane>> {
    map.spatial_map()
        .reserve_circle_query(center, radius, remaining)
        .ok()?;
    let mut lanes = Vec::new();
    for project in map
        .spatial_map()
        .query_around(center, radius, ProjectFilter::ROAD)
    {
        let ProjectKind::Road(road) = project else {
            continue;
        };
        let Some(road) = map.get(road) else { continue };
        for (lane, lane_kind) in road.lanes_iter() {
            spend_water_work(remaining, 1).ok()?;
            if lane_kind == kind {
                lanes.push(&map.lanes()[lane]);
            }
        }
    }
    Some(lanes)
}

pub(crate) fn edit_return_route(
    map: &Map,
    from: Vec3,
    bay: ParkingSpotID,
    remaining: &mut usize,
) -> Option<Itinerary> {
    use crate::map_dynamic::{directed_at, DirectedSearch, DirectedSearchResult};

    let mut origin = None;
    for lane in nearby_edit_lanes(map, from.xy(), 5.0, LaneKind::Driving, remaining)? {
        spend_water_work(remaining, lane.points.len()).ok()?;
        let distance = lane.points.project_dist2(from);
        if distance <= 4.0 {
            let key = (OrderedFloat(distance), lane.id);
            origin = Some(origin.map_or(key, |best| key.min(best)));
        }
    }
    let (_, origin) = origin?;
    let target = map.parking_to_drive(bay)?;
    spend_water_work(
        remaining,
        map.lanes()[origin].points.len().saturating_mul(2)
            + map.lanes()[target].points.len().saturating_mul(3),
    )
    .ok()?;
    let from = directed_at(map, from, origin)?;
    let to = directed_at(map, map.parking_to_drive_pos(bay)?, target)?;
    match DirectedSearch::new(from, to).advance(map, remaining) {
        DirectedSearchResult::Feasible(plan) => Some(plan.into_itinerary()),
        _ => None,
    }
}

fn live_curb_pose(map: &Map, trans: Transform, remaining: &mut usize) -> Option<bool> {
    let mut closest: Option<((OrderedFloat<f32>, LaneID), Vec3, Vec3)> = None;
    for lane in nearby_edit_lanes(
        map,
        trans.pos.xy(),
        REANCHOR_RADIUS,
        LaneKind::Parking,
        remaining,
    )? {
        spend_water_work(remaining, lane.points.len()).ok()?;
        let (at, _, dir) = lane.points.project_segment_dir(trans.pos);
        let key = (OrderedFloat(at.distance2(trans.pos)), lane.id);
        if closest.is_none_or(|(best, ..)| key < best) {
            closest = Some((key, at, dir));
        }
    }
    let (_, at, dir) = closest?;
    let delta = at - trans.pos;
    Some(
        dir.dot(trans.dir) > 0.9
            && delta.z.abs() <= 2.0
            && delta.xy().perp_dot(dir.xy()).abs() <= 1.5
            && delta.mag2() <= REANCHOR_RADIUS.powi(2),
    )
}

pub(crate) fn reserve_replacement_bay(
    map: &Map,
    parking: &mut ParkingManagement,
    trans: Transform,
    same_curb: bool,
    remaining: &mut usize,
) -> Option<(SpotReservation, Transform)> {
    let near = trans.pos;
    let dir = trans.dir.xy().normalize();
    let mut best = None;
    for lane in nearby_edit_lanes(
        map,
        near.xy(),
        REANCHOR_RADIUS,
        LaneKind::Parking,
        remaining,
    )? {
        for id in map.apron_spots(lane.id) {
            spend_water_work(remaining, 1).ok()?;
            let at = map.parking.get(id)?.trans;
            let delta = at.pos.xy() - near.xy();
            let aligned = (delta.x * dir.y - delta.y * dir.x).abs() <= 1.5
                && at.dir.xy().normalize().dot(dir) >= 0.9;
            let distance = at.pos.distance2(near);
            let key = (OrderedFloat(distance), id);
            if (!same_curb || aligned)
                && distance <= REANCHOR_RADIUS.powi(2)
                && (at.pos.z - near.z).abs() <= 2.0
                && parking.is_spot_free(id)
                && best.is_none_or(|(previous, _)| key < previous)
            {
                best = Some((key, at));
            }
        }
    }
    let ((_, id), at) = best?;
    Some((parking.reserve_exact(id)?, at))
}

pub(crate) fn edit_lane_pose(
    map: &Map,
    grid: &TransportGrid,
    trans: Transform,
    kind: LaneKind,
    radius: f32,
    own: Option<Transporter>,
    reserved: &[(Vec3, f32)],
    remaining: &mut usize,
    fits: impl Fn(Transform, &mut usize) -> Option<bool>,
) -> Option<Transform> {
    // At a dead end several evacuees may share a projection. Search both directions
    // and the other nearby lanes on the same deck.
    const RELOCATION_RADIUS: f32 = 32.0;
    const LEVEL_TOLERANCE: f32 = 2.0;
    let mut lanes = Vec::new();
    for lane in nearby_edit_lanes(map, trans.pos.xy(), RELOCATION_RADIUS, kind, remaining)? {
        spend_water_work(remaining, lane.points.len()).ok()?;
        let (near, segment) = lane.points.project_segment(trans.pos);
        let distance = near.distance2(trans.pos);
        if distance <= RELOCATION_RADIUS.powi(2) {
            lanes.push((OrderedFloat(distance), lane, near, segment));
        }
    }
    lanes.sort_unstable_by_key(|&(distance, lane, ..)| (distance, lane.id));
    let spacing = 2.0 * radius + 0.5;
    let steps = (RELOCATION_RADIUS / spacing).ceil() as i32;
    let offsets = std::iter::once(0).chain((1..=steps).flat_map(|step| [step, -step]));
    for (_, lane, near, segment) in lanes {
        let points = &lane.points;
        spend_water_work(remaining, segment).ok()?;
        let at = segment.checked_sub(1).map_or(0.0, |before| {
            points
                .segments()
                .take(before)
                .map(|part| part.src.distance(part.dst))
                .sum::<f32>()
                + points[before].distance(near)
        });
        let end = points.length();
        let mut previous = [None, None];
        for offset in offsets.clone() {
            let station = (at + offset as f32 * spacing).clamp(0.0, end);
            let side = usize::from(offset < 0);
            if previous[side].replace(station) == Some(station) {
                continue;
            }
            spend_water_work(remaining, points.len()).ok()?;
            let (pos, dir) = points.point_dir_along(station);
            if (pos.z - trans.pos.z).abs() > LEVEL_TOLERANCE
                || pos.distance2(trans.pos) > RELOCATION_RADIUS.powi(2)
            {
                continue;
            }
            let overlaps = |other: Vec3, other_radius: f32| {
                (pos.z - other.z).abs() <= LEVEL_TOLERANCE
                    && pos.xy().distance2(other.xy()) < (radius + other_radius).powi(2)
            };
            spend_water_work(remaining, reserved.len()).ok()?;
            if reserved.iter().any(|&(other, size)| overlaps(other, size)) {
                continue;
            }
            let body = super::footprint(&TransportState {
                radius,
                dir: dir.xy(),
                ..Default::default()
            });
            let extent = Vec2::splat(body.bound() + grid.max_radius());
            let mut occupied = false;
            for (handle, point) in grid.query(pos.xy() - extent, pos.xy() + extent) {
                spend_water_work(remaining, 1).ok()?;
                if own.is_none_or(|own| own.0 != handle) {
                    occupied |= grid.get(handle).is_some_and(|(_, state)| {
                        if grid.max_radius() <= VehicleKind::Bus.width() * 0.5 {
                            overlaps(point.z(state.height), state.radius)
                        } else {
                            (pos.z - state.height).abs() <= LEVEL_TOLERANCE
                                && super::footprints_overlap(
                                    (pos.xy(), body),
                                    (point, grid.body(handle, state)),
                                )
                        }
                    });
                }
            }
            let pose = Transform::new_dir(pos, dir);
            if !occupied && fits(pose, remaining)? {
                return Some(pose);
            }
        }
    }
    None
}

pub(crate) fn move_vehicle_to_lane(sim: &mut Simulation, car: VehicleID, at: Transform) {
    let vehicle = &mut sim.world.vehicles[car];
    cancel_curb_manoeuvre(vehicle, &mut sim.resources.write::<ParkingManagement>());
    vehicle.trans = at;
    vehicle.speed.0 = 0.0;
    vehicle.it = Itinerary::NONE;
    if let Some(collider) = vehicle.collider {
        let mut grid = sim.resources.write::<TransportGrid>();
        grid.set_position(collider.0, at.pos.xy());
        if let Some((_, state)) = grid.get_mut(collider.0) {
            state.dir = at.dir.xy();
            state.height = at.pos.z;
            state.speed = 0.0;
        }
    }
}

fn cancel_curb_manoeuvre(vehicle: &mut VehicleEnt, parking: &mut ParkingManagement) {
    match std::mem::replace(&mut vehicle.vehicle.state, VehicleState::Driving) {
        VehicleState::RoadToPark(_, _, spot) => {
            parking.free(spot);
        }
        state => vehicle.vehicle.state = state,
    }
}

pub(crate) fn park_edited_vehicle(
    sim: &mut Simulation,
    id: VehicleID,
    at: Transform,
    parked: VehicleState,
) {
    let actor = &mut sim.world.vehicles[id];
    let previous = std::mem::replace(&mut actor.vehicle.state, parked);
    if let VehicleState::Parked(spot)
    | VehicleState::RoadToPark(_, _, spot)
    | VehicleState::ReturningToDepot { spot, .. } = previous
    {
        sim.resources.write::<ParkingManagement>().free(spot);
    }
    if let Some(spot) = actor.vehicle.state.curb_reservation() {
        sim.resources
            .write::<ParkingManagement>()
            .claim_vehicle(spot, id);
    }
    if let Some(collider) = actor.collider.take() {
        sim.resources
            .write::<TransportGrid>()
            .remove_maintain(collider.0);
    }
    actor.trans = at;
    actor.speed.0 = 0.0;
    actor.it = Itinerary::NONE;
}

/// Recover vehicles for which a topology change left no usable local lane.
pub(crate) fn recover_edit_vehicles(
    sim: &mut Simulation,
    cars: &[VehicleID],
    remaining: &mut usize,
) {
    for car in cars.iter().copied().collect::<BTreeSet<_>>() {
        if crate::souls::service_dispatch::recover_edited_truck(sim, car) {
            continue;
        }
        if matches!(
            sim.world.vehicles[car].vehicle.state,
            VehicleState::ReturningToDepot { .. }
        ) && crate::souls::lifecycle::reanchor_truck_return(sim, car, false, remaining)
        {
            continue;
        }
        let vehicle = &sim.world.vehicles[car];
        let trans = vehicle.trans;
        // TRAM-AUDIT: retire tram service through the tram lifecycle before ordinary relocation.
        if matches!(vehicle.vehicle.kind, VehicleKind::Bus) {
            sim.read::<crate::utils::par_command_buffer::ParCommandBuffer<VehicleEnt>>()
                .kill(car);
            continue;
        }
        let (driver, mut people) = sim.world.humans.vehicle_claimants(car);
        let owner = driver.map(|id| (id, sim.world.humans[id].home.house));
        let (fallback, bay) = {
            let map = sim.map();
            let home = owner
                .and_then(|(_, house)| map.get(house))
                .map(|home| home.door_pos);
            let side = trans
                .dir
                .xy()
                .try_normalize()
                .unwrap_or(Vec2::X)
                .perpendicular();
            let bounds = map.environment().bounds();
            let pos = (trans.pos.xy() + side * 9.0).max(bounds.ll).min(bounds.ur);
            let fallback =
                home.unwrap_or_else(|| pos.z(map.environment().height(pos).unwrap_or(trans.pos.z)));
            let bay = reserve_replacement_bay(
                &map,
                &mut sim.write::<ParkingManagement>(),
                Transform::new_dir(fallback, trans.dir),
                false,
                remaining,
            );
            (fallback, bay)
        };
        sim.write::<DrivewayTraffic>()
            .properties
            .release_arrival(car);
        let (at, parked) = bay.map_or(
            (
                Transform::new_dir(fallback, trans.dir),
                VehicleState::ParkedOffRoad,
            ),
            |(spot, at)| (at, VehicleState::Parked(spot)),
        );
        park_edited_vehicle(sim, car, at, parked);
        if let Some((driver, _)) = owner {
            if !people.contains(&driver) && sim.world.humans[driver].router.plans_with(car) {
                people.push(driver);
            }
        }
        for person in people {
            crate::souls::lifecycle::settle_transport_edit(sim, person, fallback);
        }
    }
}

/// Release ordinary parking users before clearing their facility or changing its access.
pub(crate) fn evacuate_site_parking(sim: &mut Simulation, site: crate::map::BuildingID) {
    let actors = sim
        .write::<DrivewayTraffic>()
        .properties
        .evacuate_site(site);
    let mut destinations = Vec::new();
    let mut remaining = MAX_WATER_BATCH_WORK;
    for (id, driver, was_stored) in actors {
        if let Some(car) = sim.world.vehicles.get(id) {
            // TRAM-AUDIT: tram bodies must stay out of driveway and parking recovery.
            let at_driveway = car.it.driveway_phase().is_some();
            if was_stored || at_driveway {
                let (trans, width, collider) = (car.trans, car.vehicle.kind.width(), car.collider);
                let bay = {
                    let map = sim.map();
                    reserve_replacement_bay(
                        &map,
                        &mut sim.write::<ParkingManagement>(),
                        trans,
                        false,
                        &mut remaining,
                    )
                };
                let release = if bay.is_none() {
                    edit_lane_pose(
                        &sim.map(),
                        &sim.read::<TransportGrid>(),
                        trans,
                        crate::map::LaneKind::Driving,
                        width * 0.5,
                        collider,
                        &destinations,
                        &mut remaining,
                        |pose, _| {
                            Some(super::tram_grant::placement_clear(
                                &sim.resources,
                                pose.pos,
                                super::tram_footprint::Footprint::Disc(width * 0.5),
                            ))
                        },
                    )
                } else {
                    None
                };
                if let Some((spot, at)) = bay {
                    if let Some(collider) = collider {
                        sim.write::<TransportGrid>().remove_maintain(collider.0);
                    }
                    sim.write::<ParkingManagement>().claim_vehicle(&spot, id);
                    let actor = &mut sim.world.vehicles[id];
                    actor.vehicle.state = VehicleState::Parked(spot);
                    actor.trans = at;
                    actor.collider = None;
                } else if let Some(at) = release {
                    let collider = match collider {
                        Some(collider) => {
                            let mut grid = sim.write::<TransportGrid>();
                            grid.set_position(collider.0, at.pos.xy());
                            if let Some((_, state)) = grid.get_mut(collider.0) {
                                state.dir = at.dir.xy();
                                state.height = at.pos.z;
                                state.speed = 0.0;
                            }
                            collider
                        }
                        None => put_vehicle_in_transport_grid(sim, width, at),
                    };
                    let actor = &mut sim.world.vehicles[id];
                    actor.vehicle.state = VehicleState::Driving;
                    actor.trans = at;
                    actor.collider = Some(collider);
                    destinations.push((at.pos, width * 0.5));
                } else {
                    recover_edit_vehicles(sim, &[id], &mut remaining);
                }
                sim.world.vehicles[id].speed.0 = 0.0;
            }
            sim.world.vehicles[id].it = Itinerary::NONE;
        }
        let parking = &mut sim.resources.write::<ParkingManagement>();
        sim.world
            .edit_human(driver, |human| human.router.cancel_route(parking));
    }
    if !destinations.is_empty() {
        sim.write::<TransportGrid>().maintain_deterministic();
    }
}

#[cfg(test)]
thread_local! {
    pub(crate) static CURB_CLAIM_LOOKUPS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// Reconcile curb reservations before a player edit can be saved or another edit can quote them.
pub(crate) fn reanchor_curb_parking(
    sim: &mut Simulation,
    bays: &BTreeSet<ParkingSpotID>,
    keep_curb_pose: bool,
    remaining: &mut usize,
) {
    if bays.is_empty() {
        return;
    }
    let (parked, approaching, invalid) = {
        let map = sim.map();
        let parking = sim.read::<ParkingManagement>();
        let mut parked = BTreeSet::new();
        let mut approaching = BTreeSet::new();
        let mut invalid = Vec::new();
        for &bay in bays {
            #[cfg(test)]
            CURB_CLAIM_LOOKUPS.with(|count| count.set(count.get() + 1));
            let unavailable = !map.parking.contains(bay) || parking.is_masked(bay);
            if unavailable {
                invalid.push(bay);
            }
            let Some(actor) = parking
                .vehicle_claimant(bay)
                .and_then(|id| sim.get(id).map(|actor| (id, actor)))
            else {
                continue;
            };
            let (id, car) = actor;
            match &car.vehicle.state {
                VehicleState::Parked(spot)
                    if spot.id() == bay
                        && (unavailable
                            || spot
                                .get(&map.parking)
                                .is_some_and(|bay| bay.trans != car.trans)) =>
                {
                    parked.insert(id);
                }
                VehicleState::RoadToPark(_, _, spot) | VehicleState::ReturningToDepot { spot, .. }
                    if spot.id() == bay && unavailable =>
                {
                    approaching.insert(id);
                }
                _ => {}
            }
        }
        (parked, approaching, invalid)
    };
    let reserved = if invalid.is_empty() {
        BTreeSet::new()
    } else {
        sim.world.humans.curb_claimants(invalid)
    };
    let displaced: Vec<_> = parked
        .into_iter()
        .filter(|&id| !try_reanchor_parked(sim, id, keep_curb_pose, remaining))
        .collect();
    recover_edit_vehicles(sim, &displaced, remaining);
    for id in approaching {
        if matches!(
            sim.world.vehicles[id].vehicle.state,
            VehicleState::ReturningToDepot { .. }
        ) {
            if !crate::souls::lifecycle::reanchor_truck_return(sim, id, true, remaining) {
                recover_edit_vehicles(sim, &[id], remaining);
            }
            continue;
        }
        let actor = &mut sim.world.vehicles[id];
        cancel_curb_manoeuvre(actor, &mut sim.resources.write::<ParkingManagement>());
        actor.it = Itinerary::NONE;
    }
    let parking = &mut sim.resources.write::<ParkingManagement>();
    for id in reserved {
        sim.world
            .edit_human(id, |human| human.router.cancel_route(parking));
    }
}

pub fn spawn_parked_vehicle(
    sim: &mut Simulation,
    kind: VehicleKind,
    near: Vec3,
) -> Option<VehicleID> {
    if matches!(kind, VehicleKind::Tram) {
        return None;
    }
    let map = sim.map();
    let mut pm = sim.write::<ParkingManagement>();
    let spot_id = pm.reserve_near(near, &map).ok()?;
    drop((map, pm));

    spawn_parked_vehicle_with_spot(sim, kind, spot_id)
}

/// A truck parked at the curb of `building`: in one of its bays when one is free.
pub(crate) fn spawn_parked_truck(
    sim: &mut Simulation,
    building: BuildingID,
    near: Vec3,
) -> Option<VehicleID> {
    let spot = {
        let map = sim.map();
        sim.write::<ParkingManagement>()
            .reserve_freight_curb(
                &map,
                building,
                near,
                None,
                crate::map_dynamic::FreightParking::PriorityReturn,
            )
            .ok()?
    };
    spawn_parked_vehicle_with_spot(sim, VehicleKind::Truck, spot)
}

pub fn spawn_parked_vehicle_with_spot(
    sim: &mut Simulation,
    kind: VehicleKind,
    spot_id: SpotReservation,
) -> Option<VehicleID> {
    if matches!(kind, VehicleKind::Tram) {
        sim.write::<ParkingManagement>().free(spot_id);
        return None;
    }
    if matches!(kind, VehicleKind::Truck) {
        sim.write::<ParkingManagement>()
            .track_truck_reservation(&spot_id);
    }
    let map = sim.map();
    let it = Itinerary::NONE;
    let pos = spot_id.get(&map.parking).unwrap().trans; // Unwrap ok: Gotten using reserve_near
    drop(map);

    let tint = match kind {
        VehicleKind::Car => get_random_car_color(&mut sim.write::<RandProvider>()),
        _ => Color::WHITE,
    };

    let vehicle = Vehicle::new(kind, spot_id, tint, &mut sim.write::<RandProvider>());

    Some(make_vehicle_entity(sim, pos, vehicle, it, false))
}

pub fn spawn_driving_vehicle(
    sim: &mut Simulation,
    kind: VehicleKind,
    trans: Transform,
) -> Option<VehicleID> {
    if matches!(kind, VehicleKind::Tram) {
        return None;
    }
    spawn_on_route(sim, kind, trans, Itinerary::NONE)
}

pub(super) fn spawn_on_route(
    sim: &mut Simulation,
    kind: VehicleKind,
    mut trans: Transform,
    itinerary: Itinerary,
) -> Option<VehicleID> {
    let length_sq = trans.dir.mag2();
    if !trans.pos.is_finite() || !length_sq.is_finite() || trans.dir.xy().mag2() < f32::EPSILON {
        return None;
    }
    trans.dir /= length_sq.sqrt();

    let tram = matches!(kind, VehicleKind::Tram);
    if tram {
        let map = sim.map();
        let traversal = itinerary.get_travers()?;
        let crate::map::TraverseKind::Lane(lane) = traversal.kind else {
            return None;
        };
        let lane = map.get(lane)?;
        if lane.kind != LaneKind::Tram
            || traversal.dir != crate::map::TraverseDirection::Forward
            || !itinerary.is_tram_route()
            || lane.points.len() < 2
        {
            return None;
        }
        let (position, _, direction) = lane.points.project_segment_dir(trans.pos);
        let offset = crate::map_dynamic::distance_on_path(&lane.points, trans.pos);
        let half = kind.body_length() * 0.5;
        if !trans.pos.is_close(position, 0.25)
            || trans.dir.dot(direction) <= 0.0
            || offset < half + super::tram_grant::CLEAR_MARGIN
            || offset + half > lane.points.length()
        {
            return None;
        }
    }
    let state = TransportState {
        radius: kind.body_length() * 0.5,
        dir: trans.dir.xy(),
        ..Default::default()
    };
    let body = if tram {
        super::footprint_on_route(&sim.map(), &itinerary, trans.pos, &state, None)
    } else {
        super::footprint(&state)
    };
    if !super::tram_grant::placement_clear(&sim.resources, trans.pos, body) {
        return None;
    }
    {
        let grid = sim.read::<TransportGrid>();
        let center = trans.pos.xy();
        let extent = Vec2::splat(body.bound() + grid.max_radius());
        if grid
            .query_aabb(center - extent, center + extent)
            .any(|(id, pos)| {
                grid.get(id).is_some_and(|(_, other)| {
                    (other.group == TransportationGroup::Vehicles || tram)
                        && (trans.pos.z - other.height).abs() <= 5.0
                        && super::footprints_overlap((center, body), (pos, grid.body(id, other)))
                })
            })
        {
            return None;
        }
    }

    let id = spawn_admitted_driving_vehicle(sim, kind, trans, itinerary);
    if tram {
        let handle = sim.world.vehicles[id].collider.unwrap().0;
        sim.write::<TransportGrid>().set_tram_body(handle, body);
    }
    Some(id)
}

/// Allocate a collider only after the caller has checked the spawn pose.
pub(super) fn spawn_admitted_driving_vehicle(
    sim: &mut Simulation,
    kind: VehicleKind,
    trans: Transform,
    itinerary: Itinerary,
) -> VehicleID {
    let mut rng = sim.write::<RandProvider>();
    let tint = match kind {
        VehicleKind::Car => get_random_car_color(&mut rng),
        VehicleKind::Truck | VehicleKind::Bus | VehicleKind::Tram => Color::WHITE,
    };
    let vehicle = Vehicle::with_state(kind, VehicleState::Driving, tint, &mut rng);
    drop(rng);

    insert_vehicle_entity(sim, trans, vehicle, itinerary, true)
}

pub(crate) fn spawn_fire_truck(sim: &mut Simulation, bay: Transform) -> VehicleID {
    let vehicle = Vehicle {
        ang_velocity: 0.0,
        wait_time: 0.0,
        max_speed_multiplier: 1.0,
        state: VehicleState::ParkedAtDepot,
        kind: VehicleKind::Truck,
        tint: Color::from_hex(0xb7_20_20),
        flag: 0,
    };
    make_vehicle_entity(sim, bay, vehicle, Itinerary::NONE, false)
}

pub(crate) fn spawn_truck_at_depot(sim: &mut Simulation, door: Vec3) -> VehicleID {
    let vehicle = Vehicle::with_state(
        VehicleKind::Truck,
        VehicleState::ParkedAtDepot,
        Color::WHITE,
        &mut sim.write::<RandProvider>(),
    );
    make_vehicle_entity(sim, Transform::new(door), vehicle, Itinerary::NONE, false)
}

pub(crate) fn make_vehicle_entity(
    sim: &mut Simulation,
    trans: Transform,
    vehicle: Vehicle,
    it: Itinerary,
    mk_collider: bool,
) -> VehicleID {
    assert!(
        !matches!(vehicle.kind, VehicleKind::Tram),
        "tram vehicles are disabled"
    );
    insert_vehicle_entity(sim, trans, vehicle, it, mk_collider)
}

fn insert_vehicle_entity(
    sim: &mut Simulation,
    trans: Transform,
    vehicle: Vehicle,
    it: Itinerary,
    mk_collider: bool,
) -> VehicleID {
    let w = vehicle.kind.body_length();
    let mut collider = None;
    if mk_collider {
        collider = Some(put_vehicle_in_transport_grid(sim, w, trans));
    }
    let id = sim.world.insert(VehicleEnt {
        trans,
        speed: Default::default(),
        vehicle,
        it,
        collider,
    });
    if let Some(spot) = sim.world.vehicles[id].vehicle.state.curb_reservation() {
        sim.write::<ParkingManagement>().claim_vehicle(spot, id);
    }
    id
}

/// Whether a tram fits inside a platform window, expressed in metres along its berth lane.
pub fn tram_berth_reached(
    map: &Map,
    itinerary: &Itinerary,
    pose: Transform,
    lane: LaneID,
    direction: Vec3,
    platform: std::ops::RangeInclusive<f32>,
    length: f32,
) -> bool {
    use crate::map::{TraverseDirection, TraverseKind};

    if !itinerary.get_travers().is_some_and(|step| {
        step.kind == TraverseKind::Lane(lane) && step.dir == TraverseDirection::Forward
    }) || !pose.pos.is_finite()
        || !pose.dir.is_finite()
        || !direction.is_finite()
        || pose.dir.dot(direction) <= 0.0
        || !length.is_finite()
        || length <= 0.0
    {
        return false;
    }
    let Some(lane) = map.get(lane).filter(|lane| lane.kind == LaneKind::Tram) else {
        return false;
    };
    if lane.points.len() < 2 {
        return false;
    }
    let (point, segment) = lane.points.project_segment(pose.pos);
    if !pose.pos.is_close(point, 0.25) {
        return false;
    }
    let Some(start) = segment.checked_sub(1) else {
        return false;
    };
    let offset = lane
        .points
        .segments()
        .take(start)
        .map(|edge| edge.src.distance(edge.dst))
        .sum::<f32>()
        + lane.points[start].distance(point);
    let rear = offset - length * 0.5;
    let front = offset + length * 0.5;
    rear >= 0.0
        && front <= lane.points.length()
        && platform.contains(&rear)
        && platform.contains(&front)
}

pub fn get_random_car_color(r: &mut RandProvider) -> Color {
    let car_colors: [(Color, f32); 9] = [
        (Color::from_hex(0x22_22_22), 0.22),  // Black
        (Color::from_hex(0xff_ff_ff), 0.19),  // White
        (Color::from_hex(0x66_66_66), 0.17),  // Gray
        (Color::from_hex(0xb8_b8_b8), 0.14),  // Silver
        (Color::from_hex(0x1a_3c_70), 0.1),   // Blue
        (Color::from_hex(0xd8_22_00), 0.1),   // Red
        (Color::from_hex(0x7c_4b_24), 0.02),  // Brown
        (Color::from_hex(0xd4_c6_78), 0.015), // Gold
        (Color::from_hex(0x72_cb_19), 0.015), // Green
    ];

    let total: f32 = car_colors.iter().map(|x| x.1).sum();

    let r = r.next_f32() * total;
    let mut partial = 0.0;
    for (col, freq) in &car_colors {
        partial += freq;
        if partial >= r {
            return *col;
        }
    }
    unreachable!();
}

impl Vehicle {
    pub fn new(
        kind: VehicleKind,
        spot: SpotReservation,
        tint: Color,
        rng: &mut RandProvider,
    ) -> Vehicle {
        Self::with_state(kind, VehicleState::Parked(spot), tint, rng)
    }

    pub(crate) fn with_state(
        kind: VehicleKind,
        state: VehicleState,
        tint: Color,
        rng: &mut RandProvider,
    ) -> Self {
        let speed_multiplier = 0.95 + 0.1 * rng.next_f32();
        Self {
            ang_velocity: 0.0,
            wait_time: 0.0,
            max_speed_multiplier: if matches!(kind, VehicleKind::Tram) {
                1.0
            } else {
                speed_multiplier
            },
            state,
            kind,
            tint,
            flag: 0,
        }
    }
}

mod pathpark_driveway {
    use super::{
        TransportGrid, TransportState, TransportationGroup, Transporter, VehicleKind, VehicleState,
    };
    use crate::map::{
        CurbAnchor, LaneKind, Map, PreparedWaterEdit, ProjectFilter, ProjectKind, RoadID, RoadSide,
        WaterEditError,
    };
    use crate::map_dynamic::{
        DirectedEndpoint, DirectedPlan, DirectedSearch, DirectedSearchResult, Itinerary,
    };
    use crate::utils::resources::Resources;
    use crate::world_command::bounded_command_vec;
    use crate::{Simulation, VehicleID, World};
    use common::saveload::{Bincode, Encoder};
    use flat_spatial::grid::GridHandle;
    use geom::{Intersect, Segment3, Shape, Spline3, Transform, Vec2, Vec3, AABB, OBB};
    use serde::{Deserialize, Serialize};
    use std::collections::{BTreeMap, BTreeSet};

    const MAX_PORTALS: usize = 8;
    const SWEEP_STEPS: usize = 16;
    const MAX_LOCAL_COLLIDERS: usize = 128;
    pub(crate) const MOTION_TICKS: u16 = 160;
    const EXIT_SEARCH_TICKS: u64 = 64;
    const TRAM_MAX_WAIT_TICKS: u64 = 120;
    const MAX_CROSSING_REQUESTS: usize = 4096;
    const EXIT_WORK_PER_TICK: usize = 32;
    const SAME_DECK: f32 = 1.25;

    #[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
    pub struct DrivewayPortal(u64);

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum DrivewayDirection {
        In,
        Out,
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct DrivewayBoundary {
        pub portal: DrivewayPortal,
        pub direction: DrivewayDirection,
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
    pub enum DrivewayPhase {
        Held,
        Entering,
        Stored,
        Exiting,
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
    pub enum DrivewayBlocker {
        ReceivingSpace,
        NoRoute,
        BudgetExhausted,
        TramApproaching,
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum DrivewayError {
        InvalidGeometry,
        Stale,
        Full,
        InvalidVehicle,
        InvalidRoute,
        Busy,
    }

    #[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
    pub(crate) struct Sweep {
        pub(crate) points: [Vec3; SWEEP_STEPS + 1],
        end_dir: Vec3,
    }

    impl Sweep {
        pub(crate) fn between(from: Transform, to: Transform) -> Self {
            Self::with_tangent(from, to, from.pos.distance(to.pos) * 0.9)
        }

        pub(crate) fn with_tangent(from: Transform, to: Transform, tangent_m: f32) -> Self {
            let curve = Spline3 {
                from: from.pos,
                to: to.pos,
                from_derivative: from.dir * tangent_m,
                to_derivative: to.dir * tangent_m,
            };
            Self {
                points: std::array::from_fn(|i| curve.get(i as f32 / SWEEP_STEPS as f32)),
                end_dir: to.dir,
            }
        }

        pub(crate) fn through(poses: &[Transform], end_dir: Vec3) -> Self {
            let lengths: Vec<_> = poses
                .windows(2)
                .map(|pair| pair[0].pos.distance(pair[1].pos))
                .collect();
            let total: f32 = lengths.iter().sum();
            let mut segment = 0;
            let mut passed = 0.0;
            let points = std::array::from_fn(|index| {
                if index == SWEEP_STEPS {
                    return poses.last().unwrap().pos;
                }
                let distance = total * index as f32 / SWEEP_STEPS as f32;
                while segment + 1 < lengths.len() && passed + lengths[segment] <= distance {
                    passed += lengths[segment];
                    segment += 1;
                }
                let a = poses[segment];
                let b = poses[segment + 1];
                let length = lengths[segment];
                let curve = Spline3 {
                    from: a.pos,
                    to: b.pos,
                    from_derivative: a.dir * (length * 0.8),
                    to_derivative: b.dir * (length * 0.8),
                };
                curve.get((distance - passed) / length)
            });
            Self { points, end_dir }
        }

        pub(crate) fn pose(self, tick: u16) -> Transform {
            let step = tick as usize * SWEEP_STEPS;
            let index = step / MOTION_TICKS as usize;
            if index == SWEEP_STEPS {
                return Transform::new_dir(self.points[index], self.end_dir);
            }
            let [a, b] = [self.points[index], self.points[index + 1]];
            let t = (step % MOTION_TICKS as usize) as f32 / MOTION_TICKS as f32;
            Transform::new_dir(a + (b - a) * t, (b - a).normalize())
        }

        pub(crate) fn segments(&self) -> impl Iterator<Item = Segment3> + '_ {
            self.points.windows(2).map(|p| Segment3::new(p[0], p[1]))
        }

        pub(crate) fn bounds(&self) -> AABB {
            let (ll, ur) = self.points.iter().fold(
                (self.points[0].xy(), self.points[0].xy()),
                |(ll, ur), &p| (ll.min(p.xy()), ur.max(p.xy())),
            );
            AABB { ll, ur }
        }

        pub(crate) fn occupied(&self, grid: &TransportGrid, actor: Option<Transporter>) -> bool {
            let Some(samples) = self.sample_grid(grid, actor, || true) else {
                return true;
            };
            samples
                .iter()
                .any(|sample| (0..SWEEP_STEPS).any(|segment| self.hits(segment, sample)))
        }

        fn sample_grid(
            &self,
            grid: &TransportGrid,
            actor: Option<Transporter>,
            mut charge: impl FnMut() -> bool,
        ) -> Option<Vec<SweepSample>> {
            let centerline = self.bounds();
            let bounds = centerline.expand(8.0);
            let mut nearby = grid.query(bounds.ll, bounds.ur);
            let mut samples = Vec::new();
            for index in 0..=MAX_LOCAL_COLLIDERS {
                if !charge() {
                    return None;
                }
                let Some((id, pos)) = nearby.next() else {
                    return Some(samples);
                };
                if index == MAX_LOCAL_COLLIDERS {
                    return None;
                }
                if !bounds.contains(pos) || actor == Some(Transporter(id)) || grid.is_tram(id) {
                    continue;
                }
                let Some((_, state)) = grid.get(id) else {
                    continue;
                };
                let radius = state.radius + car_extent() + 0.35;
                if centerline.expand(radius).contains(pos) {
                    samples.push(SweepSample {
                        id,
                        pos,
                        height: state.height,
                        radius,
                    });
                }
            }
            None
        }

        fn hits(&self, segment: usize, sample: &SweepSample) -> bool {
            let segment = Segment3::new(self.points[segment], self.points[segment + 1]);
            let point = segment.project(sample.pos.z(sample.height));
            (point.z - sample.height).abs() <= SAME_DECK
                && point.xy().distance2(sample.pos) < sample.radius * sample.radius
        }
    }

    #[derive(Clone, Debug, Serialize, Deserialize)]
    struct TramCrossingRequest {
        sweep: Sweep,
        since: u64,
        last: u64,
    }

    #[derive(Default)]
    pub(crate) struct TramCrossingRequests(BTreeMap<VehicleID, TramCrossingRequest>);

    #[derive(Deserialize)]
    #[serde(transparent)]
    struct SavedTramCrossingRequests(
        #[serde(deserialize_with = "bounded_command_vec::<_, _, MAX_CROSSING_REQUESTS>")]
        Vec<(VehicleID, TramCrossingRequest)>,
    );

    impl TramCrossingRequests {
        pub(crate) fn waiting(&self, car: VehicleID) -> bool {
            self.0.contains_key(&car)
        }

        fn prune(&mut self, now: u64) {
            self.0
                .retain(|_, request| now.saturating_sub(request.last) <= 1);
        }

        fn priority(now: u64, request: &TramCrossingRequest) -> bool {
            now.saturating_sub(request.since) >= TRAM_MAX_WAIT_TICKS
        }

        pub(crate) fn admit(
            &mut self,
            car: VehicleID,
            sweep: &Sweep,
            grid: &TransportGrid,
            grants: &crate::transportation::tram_grant::SweepIndex,
            now: u64,
        ) -> bool {
            if !self.check(car, sweep, grid, grants, now) {
                return false;
            }
            self.complete(car);
            true
        }

        fn complete(&mut self, car: VehicleID) {
            self.0.remove(&car);
        }

        fn refresh(&mut self, car: VehicleID, sweep: &Sweep, now: u64) {
            if let Some(request) = self
                .0
                .get_mut(&car)
                .filter(|request| request.sweep == *sweep)
            {
                request.last = now;
            }
        }

        /// A sliced portal clearance check can use the gap on a later tick.
        /// Keep refreshing the request until the maneuver commits or is abandoned.
        fn check(
            &mut self,
            car: VehicleID,
            sweep: &Sweep,
            grid: &TransportGrid,
            grants: &crate::transportation::tram_grant::SweepIndex,
            now: u64,
        ) -> bool {
            use crate::transportation::tram_grant::ClaimState::Active;
            let priority = self
                .0
                .get(&car)
                .is_some_and(|request| request.sweep == *sweep && Self::priority(now, request));
            let has_active_grant = sweep.segments().any(|segment| {
                grants
                    .along(segment.src, segment.dst, car_extent())
                    .any(|(_, state, grant)| {
                        *state == Active
                            && grant.blocks_driveway(segment.src, segment.dst, car_extent())
                    })
            });
            if has_active_grant || grid.tram_threat(sweep, priority) {
                if self.0.len() < MAX_CROSSING_REQUESTS || self.waiting(car) {
                    let request = self.0.entry(car).or_insert(TramCrossingRequest {
                        sweep: *sweep,
                        since: now,
                        last: now,
                    });
                    if request.sweep != *sweep {
                        request.sweep = *sweep;
                        request.since = now;
                    }
                    request.last = now;
                }
                return false;
            }
            self.refresh(car, sweep, now);
            true
        }
    }

    #[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
    struct SweepSample {
        id: GridHandle,
        pos: Vec2,
        height: f32,
        radius: f32,
    }

    #[derive(Clone, Debug, Serialize, Deserialize)]
    struct SweepCheck {
        #[serde(deserialize_with = "bounded_command_vec::<_, _, MAX_LOCAL_COLLIDERS>")]
        samples: Vec<SweepSample>,
        candidate: usize,
        segment: usize,
    }

    impl SweepCheck {
        fn advance(&mut self, sweep: &Sweep, mut charge: impl FnMut() -> bool) -> Option<bool> {
            while let Some(sample) = self.samples.get(self.candidate) {
                if !charge() {
                    return None;
                }
                if sweep.hits(self.segment, sample) {
                    return Some(true);
                }
                self.segment += 1;
                if self.segment == SWEEP_STEPS {
                    self.segment = 0;
                    self.candidate += 1;
                }
            }
            Some(false)
        }

        fn refresh(&mut self, samples: Vec<SweepSample>) {
            if self.samples == samples {
                return;
            }
            // The old view has been fully checked. Reuse unchanged samples
            // even when the grid has reordered its cell entries.
            let cleared: BTreeMap<_, _> = self
                .samples
                .iter()
                .map(|sample| (sample.id, sample))
                .collect();
            let (mut unchanged, changed): (Vec<_>, Vec<_>) = samples
                .into_iter()
                .partition(|sample| cleared.get(&sample.id) == Some(&sample));
            self.candidate = unchanged.len();
            unchanged.extend(changed);
            self.samples = unchanged;
        }

        fn valid(&self, sweep: &Sweep) -> bool {
            self.segment < SWEEP_STEPS
                && (self.candidate < self.samples.len()
                    || (self.candidate == self.samples.len() && self.segment == 0))
                && self.samples.iter().enumerate().all(|(candidate, sample)| {
                    let checked = match candidate.cmp(&self.candidate) {
                        std::cmp::Ordering::Less => SWEEP_STEPS,
                        std::cmp::Ordering::Equal => self.segment,
                        std::cmp::Ordering::Greater => 0,
                    };
                    sample.pos.x.is_finite()
                        && sample.pos.y.is_finite()
                        && sample.height.is_finite()
                        && sample.radius.is_finite()
                        && (0..checked).all(|segment| !sweep.hits(segment, sample))
                })
        }
    }

    #[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
    struct Geometry {
        approach: DirectedEndpoint,
        release: DirectedEndpoint,
        into: Sweep,
        out: Sweep,
        footprint: AABB,
    }

    type DrivewayMouth = (
        Vec3,
        DirectedEndpoint,
        DirectedEndpoint,
        Transform,
        Transform,
        Vec2,
        Vec2,
    );

    pub(crate) fn prepare_driveway_mouth(
        map: &Map,
        anchor: CurbAnchor,
    ) -> Result<DrivewayMouth, DrivewayError> {
        driveway_mouth(map, anchor, 0.99)
    }

    pub(crate) fn prepare_surface_driveway_mouth(
        map: &Map,
        anchor: CurbAnchor,
    ) -> Result<DrivewayMouth, DrivewayError> {
        driveway_mouth(map, anchor, 0.976)
    }

    fn driveway_mouth(
        map: &Map,
        anchor: CurbAnchor,
        chord_alignment: f32,
    ) -> Result<DrivewayMouth, DrivewayError> {
        use DrivewayError::*;
        let road = map.get(anchor.road).ok_or(Stale)?;
        if map.pick_curb(anchor.road, anchor.side, anchor.station_cm) != Some(anchor)
            || road.lanes_iter().any(|(_, kind)| kind.is_rail())
        {
            return Err(InvalidGeometry);
        }
        let (center, _) = map
            .path_station(road, anchor.station_cm)
            .ok_or(InvalidGeometry)?;
        let endpoint = match anchor.side {
            RoadSide::Right => road.dst,
            RoadSide::Left => road.src,
        };
        // A one-way street has no lane arriving on its second curb's side: the car then turns
        // across from the nearest lane, which is the first one of the other direction.
        let own = road
            .incoming_lanes_to(endpoint)
            .iter()
            .rev()
            .find(|(_, kind)| *kind == LaneKind::Driving);
        let across = own.is_none();
        let lane = own
            .or_else(|| {
                road.outgoing_lanes_from(endpoint)
                    .iter()
                    .find(|(_, kind)| *kind == LaneKind::Driving)
            })
            .and_then(|(lane, _)| map.get(*lane))
            .ok_or(InvalidGeometry)?;
        let (projection, index) = lane.points.project_segment_2d(center.xy());
        let segment_start = index.checked_sub(1).ok_or(InvalidGeometry)?;
        let offset = lane
            .points
            .segments()
            .take(segment_start)
            .map(|p| p.src.distance(p.dst))
            .sum::<f32>()
            + lane.points[segment_start].distance(projection);
        let along = (offset * 100.0).round() as u32;
        let before = along.checked_sub(550).ok_or(InvalidGeometry)?;
        let after = along.checked_add(850).ok_or(InvalidGeometry)?;
        let approach = DirectedEndpoint {
            lane: lane.id,
            offset_cm: before,
        };
        let release = DirectedEndpoint {
            lane: lane.id,
            offset_cm: after,
        };
        let a = approach.transform(map).ok_or(InvalidGeometry)?;
        let b = release.transform(map).ok_or(InvalidGeometry)?;
        let direction = (b.pos - a.pos)
            .xy()
            .try_normalize()
            .ok_or(InvalidGeometry)?;
        if a.dir.xy().dot(direction) < chord_alignment
            || b.dir.xy().dot(direction) < chord_alignment
            || (a.pos.z - b.pos.z).abs() > 0.35
        {
            return Err(InvalidGeometry);
        }
        // Toward the curb: to the right of the travel direction, unless the car crosses over.
        let outward = if across {
            -direction.perpendicular()
        } else {
            direction.perpendicular()
        };
        Ok((center, approach, release, a, b, direction, outward))
    }

    impl Geometry {
        fn prepare(map: &Map, anchor: CurbAnchor) -> Result<Self, DrivewayError> {
            use DrivewayError::*;
            let road = map.get(anchor.road).ok_or(Stale)?;
            if map.pick_curb(anchor.road, anchor.side, anchor.station_cm) != Some(anchor) {
                return Err(Stale);
            }
            // The proof uses a single passenger aisle and a curb without bays.
            if road
                .lanes_iter()
                .any(|(_, kind)| kind == LaneKind::Parking || kind.is_rail())
            {
                return Err(InvalidGeometry);
            }
            let (center, approach, release, a, b, direction, outward) =
                prepare_driveway_mouth(map, anchor)?;
            let storage = center + (outward * (road.width * 0.5 + 8.0)).z0();
            let park = Transform::new_dir(storage, direction.z0());
            let into = Sweep::between(a, park);
            let out = Sweep::between(park, b);

            let footprint = OBB::new(
                center.xy() + outward * (road.width * 0.25 + 4.0),
                direction,
                26.0,
                road.width * 0.5 + 20.0,
            );
            let env = map.environment();
            // The one pad authorization costs at most what its neighbourhood
            // does, so a driveway saved valid always reloads however much was
            // built beside it since.
            let mut pad_work = crate::map::building_parking::DRIVEWAY_PAD_WORK.saturating_add(
                crate::map::building_parking::query_work(map, footprint.bbox()),
            );
            if map
                .authorize_driveway_pad(&footprint.corners, &mut pad_work)
                .is_err()
                || map
                    .spatial_map()
                    .query(
                        footprint,
                        ProjectFilter::ROAD | ProjectFilter::INTER | ProjectFilter::BUILDING,
                    )
                    .any(|obj| obj != anchor.road.into())
                || footprint.corners.iter().any(|&p| {
                    !env.bounds().contains(p)
                        || env.is_water(p)
                        || env
                            .height(p)
                            .is_none_or(|z| (z + crate::map::ROAD_Z_OFFSET - center.z).abs() > 0.6)
                })
                || into.points.into_iter().chain(out.points).any(|p| {
                    env.is_water(p.xy())
                        || env
                            .height(p.xy())
                            .is_none_or(|z| (z + crate::map::ROAD_Z_OFFSET - p.z).abs() > 0.6)
                })
            {
                return Err(InvalidGeometry);
            }
            Ok(Self {
                approach,
                release,
                into,
                out,
                footprint: footprint.bbox(),
            })
        }
    }

    impl Geometry {
        fn conflicts(self, other: Self) -> bool {
            self.into
                .bounds()
                .expand(6.0)
                .intersects(&other.into.bounds())
        }
    }

    #[derive(Clone, Debug, Serialize, Deserialize)]
    struct ExitRequest {
        search: DirectedSearch,
        ready: Option<DirectedPlan>,
        cleanup_work: usize,
        deadline: u64,
        #[serde(skip)] // Stored in the optional driveway snapshot extension.
        sweep: Option<SweepCheck>,
    }

    impl ExitRequest {
        fn check_sweep(
            &mut self,
            sweep: &Sweep,
            grid: &TransportGrid,
            slice: &mut usize,
        ) -> Option<bool> {
            if *slice == 0 {
                return None;
            }
            // Enumerate one bounded local view atomically. Charge all cell records
            // to the request lifetime, with their own cap alongside the segment slice.
            let mut local = MAX_LOCAL_COLLIDERS + 1;
            let fresh = self.sweep.is_none();
            if fresh {
                let samples = sweep.sample_grid(grid, None, || self.search.charge(&mut local))?;
                self.sweep = Some(SweepCheck {
                    samples,
                    candidate: 0,
                    segment: 0,
                });
            }
            let check = self.sweep.as_mut().unwrap();
            let mut blocked = check.advance(sweep, || self.search.charge(slice))?;
            if !blocked && !fresh {
                // Across slices the grid can change. Only grant against a complete
                // current view, including new arrivals and changes in height or radius.
                let samples = sweep.sample_grid(grid, None, || self.search.charge(&mut local))?;
                check.refresh(samples);
                blocked = check.advance(sweep, || self.search.charge(slice))?;
            }
            if blocked {
                self.sweep = None;
            }
            Some(blocked)
        }
    }

    #[derive(Debug, Serialize, Deserialize)]
    enum Motion {
        Held,
        Entering(u16),
        Stored {
            exit: Option<ExitRequest>,
            blocker: Option<DrivewayBlocker>,
        },
        Exiting {
            tick: u16,
            route: DirectedPlan,
        },
    }

    impl Motion {
        fn phase(&self) -> DrivewayPhase {
            match self {
                Self::Held => DrivewayPhase::Held,
                Self::Entering(_) => DrivewayPhase::Entering,
                Self::Stored { .. } => DrivewayPhase::Stored,
                Self::Exiting { .. } => DrivewayPhase::Exiting,
            }
        }

        fn sweep<'a>(&self, geometry: &'a Geometry) -> Option<(DrivewayDirection, &'a Sweep)> {
            match self {
                Self::Entering(_) => Some((DrivewayDirection::In, &geometry.into)),
                Self::Exiting { .. } => Some((DrivewayDirection::Out, &geometry.out)),
                _ => None,
            }
        }
    }

    #[derive(Debug, Serialize, Deserialize)]
    struct Claim {
        vehicle: VehicleID,
        motion: Motion,
    }

    #[derive(Debug, Serialize, Deserialize)]
    struct Facility {
        id: DrivewayPortal,
        anchor: CurbAnchor,
        geometry: Geometry,
        claim: Option<Claim>,
    }

    #[derive(Default, Serialize, Deserialize)]
    pub struct DrivewayTraffic {
        next_id: u64,
        #[serde(deserialize_with = "bounded_command_vec::<_, _, MAX_PORTALS>")]
        facilities: Vec<Facility>,
        #[serde(skip)]
        pub(crate) properties: crate::map::building_parking::BuildingParking,
        #[serde(skip)]
        pub(crate) tram_crossings: TramCrossingRequests,
        /// The route-search revision a load decoded, for `into_sim` to reapply
        /// once the map rebuilds are done.
        #[serde(skip)]
        pub(crate) loaded_revision: Option<(u64, u64)>,
    }

    #[derive(Deserialize)]
    #[serde(transparent)]
    struct SavedSweepChecks(
        #[serde(deserialize_with = "bounded_command_vec::<_, _, MAX_PORTALS>")]
        Vec<(DrivewayPortal, SweepCheck)>,
    );

    impl DrivewayPortal {
        pub fn place(sim: &mut Simulation, anchor: CurbAnchor) -> Result<Self, DrivewayError> {
            let geometry = Geometry::prepare(&sim.map(), anchor)?;
            let mut traffic = sim.write::<DrivewayTraffic>();
            if traffic
                .properties
                .overlapping_road(&geometry.footprint)
                .is_some()
            {
                return Err(DrivewayError::InvalidGeometry);
            }
            if traffic.facilities.len() == MAX_PORTALS {
                return Err(DrivewayError::Full);
            }
            if traffic
                .facilities
                .iter()
                .any(|f| f.geometry.conflicts(geometry))
            {
                return Err(DrivewayError::InvalidGeometry);
            }
            let next_id = traffic.next_id.checked_add(1).ok_or(DrivewayError::Full)?;
            let id = Self(next_id);
            traffic.facilities.push(Facility {
                id,
                anchor,
                geometry,
                claim: None,
            });
            traffic.next_id = next_id;
            Ok(id)
        }

        pub fn remove(self, sim: &mut Simulation) -> Result<(), DrivewayError> {
            let mut traffic = sim.write::<DrivewayTraffic>();
            let index = traffic.index(self)?;
            if traffic.facilities[index].claim.is_some() {
                return Err(DrivewayError::Busy);
            }
            traffic.facilities.remove(index);
            Ok(())
        }

        pub fn approach(self, sim: &Simulation) -> Option<Transform> {
            let traffic = sim.read::<DrivewayTraffic>();
            traffic.facilities[traffic.index(self).ok()?]
                .geometry
                .approach
                .transform(&sim.map())
        }

        pub fn release(self, sim: &Simulation) -> Option<Transform> {
            let traffic = sim.read::<DrivewayTraffic>();
            traffic.facilities[traffic.index(self).ok()?]
                .geometry
                .release
                .transform(&sim.map())
        }

        pub fn hold(self, sim: &mut Simulation, vehicle: VehicleID) -> Result<(), DrivewayError> {
            let approach = self.approach(sim).ok_or(DrivewayError::Stale)?;
            let actor = sim
                .world
                .vehicles
                .get(vehicle)
                .ok_or(DrivewayError::InvalidVehicle)?;
            if !matches!(actor.vehicle.kind, VehicleKind::Car)
                || !matches!(actor.vehicle.state, VehicleState::Driving)
                || actor.collider.is_none()
                || !actor.it.is_inert()
                || actor.speed.0.abs() > 0.2
                || actor.trans.pos.distance2(approach.pos) > 0.15_f32.powi(2)
                || actor.trans.dir.dot(approach.dir) < 0.99
            {
                return Err(DrivewayError::InvalidVehicle);
            }
            let mut traffic = sim.write::<DrivewayTraffic>();
            if traffic.owns(vehicle) || traffic.properties.parked_at(vehicle).is_some() {
                return Err(DrivewayError::Busy);
            }
            let index = traffic.index(self)?;
            let facility = &mut traffic.facilities[index];
            if facility.claim.is_some() {
                return Err(DrivewayError::Full);
            }
            facility.claim = Some(Claim {
                vehicle,
                motion: Motion::Held,
            });
            drop(traffic);
            sim.world.vehicles[vehicle].it = Itinerary::at_driveway(DrivewayPhase::Held);
            Ok(())
        }

        pub fn cancel_hold(
            self,
            sim: &mut Simulation,
            vehicle: VehicleID,
        ) -> Result<(), DrivewayError> {
            let mut traffic = sim.write::<DrivewayTraffic>();
            let index = traffic.index(self)?;
            let facility = &mut traffic.facilities[index];
            if !facility
                .claim
                .as_ref()
                .is_some_and(|c| c.vehicle == vehicle && matches!(c.motion, Motion::Held))
            {
                return Err(DrivewayError::Busy);
            }
            facility.claim = None;
            drop(traffic);
            sim.world.vehicles[vehicle].it = Itinerary::NONE;
            Ok(())
        }

        pub fn depart(
            self,
            sim: &mut Simulation,
            vehicle: VehicleID,
            target: DirectedEndpoint,
        ) -> Result<(), DrivewayError> {
            target
                .transform(&sim.map())
                .ok_or(DrivewayError::InvalidRoute)?;
            let mut traffic = sim.write::<DrivewayTraffic>();
            let index = traffic.index(self)?;
            let facility = &mut traffic.facilities[index];
            let claim = facility
                .claim
                .as_mut()
                .filter(|c| c.vehicle == vehicle)
                .ok_or(DrivewayError::InvalidVehicle)?;
            let Motion::Stored { exit, blocker } = &mut claim.motion else {
                return Err(DrivewayError::Busy);
            };
            if exit.is_some() {
                return Err(DrivewayError::Busy);
            }
            *blocker = None;
            *exit = Some(ExitRequest {
                search: DirectedSearch::new(facility.geometry.release, target),
                ready: None,
                cleanup_work: 0,
                deadline: crate::map_dynamic::transit::elapsed_ticks(&sim.resources)
                    .0
                    .saturating_add(EXIT_SEARCH_TICKS),
                sweep: None,
            });
            Ok(())
        }
    }

    impl DrivewayTraffic {
        pub(crate) fn save(
            &self,
            revision: Option<(u64, u64)>,
            output: impl std::io::Write,
        ) -> std::io::Result<()> {
            let pending: Vec<_> = self
                .facilities
                .iter()
                .filter_map(|facility| {
                    let Motion::Stored {
                        exit: Some(request),
                        ..
                    } = &facility.claim.as_ref()?.motion
                    else {
                        return None;
                    };
                    Some((facility.id, request.sweep.as_ref()?))
                })
                .collect();
            if !self.tram_crossings.0.is_empty() {
                let crossings: Vec<_> = self.tram_crossings.0.iter().collect();
                Bincode::encode_writer(&(self, revision, pending, crossings), output)
            } else if pending.is_empty() {
                Bincode::encode_writer(&(self, revision), output)
            } else {
                Bincode::encode_writer(&(self, revision, pending), output)
            }
        }

        pub(crate) fn load(data: &[u8]) -> std::io::Result<(Self, Option<(u64, u64)>)> {
            if let Ok(legacy) = Bincode::decode(data) {
                return Ok(legacy);
            }
            let (mut traffic, revision, SavedSweepChecks(checks)) = if let Ok(existing) =
                Bincode::decode::<(Self, _, SavedSweepChecks)>(data)
            {
                existing
            } else {
                let (mut traffic, revision, checks, SavedTramCrossingRequests(crossings)): (
                    Self,
                    _,
                    SavedSweepChecks,
                    _,
                ) = Bincode::decode(data)?;
                for (car, request) in crossings {
                    if traffic.tram_crossings.0.insert(car, request).is_some() {
                        return Err(std::io::Error::other("duplicate driveway crossing request"));
                    }
                }
                (traffic, revision, checks)
            };
            for (portal, check) in checks {
                let index = traffic
                    .index(portal)
                    .map_err(|_| std::io::Error::other("unknown saved driveway sweep"))?;
                let facility = &mut traffic.facilities[index];
                let Some(Claim {
                    motion:
                        Motion::Stored {
                            exit: Some(request),
                            ..
                        },
                    ..
                }) = &mut facility.claim
                else {
                    return Err(std::io::Error::other(
                        "saved driveway sweep has no departure",
                    ));
                };
                if request.sweep.is_some()
                    || request.ready.is_none()
                    || !check.valid(&facility.geometry.out)
                {
                    return Err(std::io::Error::other("invalid saved driveway sweep"));
                }
                request.sweep = Some(check);
            }
            Ok((traffic, revision))
        }

        fn index(&self, portal: DrivewayPortal) -> Result<usize, DrivewayError> {
            self.facilities
                .binary_search_by_key(&portal, |f| f.id)
                .map_err(|_| DrivewayError::Stale)
        }

        pub fn phase(&self, portal: DrivewayPortal) -> Option<DrivewayPhase> {
            Some(
                self.facilities[self.index(portal).ok()?]
                    .claim
                    .as_ref()?
                    .motion
                    .phase(),
            )
        }

        pub fn blocker(&self, portal: DrivewayPortal) -> Option<DrivewayBlocker> {
            let claim = self.facilities[self.index(portal).ok()?].claim.as_ref()?;
            match claim.motion {
                Motion::Stored { blocker, .. } => blocker,
                _ => None,
            }
        }

        pub fn crossing(&self, portal: DrivewayPortal) -> Option<DrivewayBoundary> {
            let facility = &self.facilities[self.index(portal).ok()?];
            let (direction, _) = facility.claim.as_ref()?.motion.sweep(&facility.geometry)?;
            Some(DrivewayBoundary { portal, direction })
        }

        pub(crate) fn owns(&self, vehicle: VehicleID) -> bool {
            self.facilities
                .iter()
                .any(|f| f.claim.as_ref().is_some_and(|c| c.vehicle == vehicle))
        }

        pub(crate) fn proof_site_count(&self) -> usize {
            self.facilities.len()
        }

        pub(crate) fn site_count(&self) -> usize {
            self.proof_site_count() + self.properties.site_count()
        }

        pub(crate) fn protected_motion_roads(
            &self,
            map: &Map,
            remaining: &mut usize,
        ) -> Result<BTreeSet<RoadID>, WaterEditError> {
            let mut roads = self.proof_protected_roads(map, remaining)?;
            self.properties
                .protected_motion_roads(map, &mut roads, remaining)?;
            Ok(roads)
        }

        pub(crate) fn proof_protected_roads(
            &self,
            map: &Map,
            remaining: &mut usize,
        ) -> Result<BTreeSet<RoadID>, WaterEditError> {
            let mut roads = BTreeSet::new();
            crate::map::spend_water_work(remaining, self.facilities.len())?;
            for facility in &self.facilities {
                roads.insert(facility.anchor.road);
                if let Some(Claim {
                    motion: Motion::Exiting { route, .. },
                    ..
                }) = &facility.claim
                {
                    for road in route.roads(map) {
                        crate::map::spend_water_work(remaining, 1)?;
                        roads.insert(road);
                    }
                }
            }
            Ok(roads)
        }

        pub(crate) fn overlaps(&self, bounds: &AABB) -> bool {
            self.properties.overlapping_road(bounds).is_some() || self.overlaps_proof_pad(bounds)
        }

        pub(crate) fn overlaps_non_surface(&self, bounds: &AABB) -> bool {
            self.properties
                .overlapping_road_filtered(bounds, false)
                .is_some()
                || self.overlaps_proof_pad(bounds)
        }

        pub(crate) fn overlaps_proof_pad(&self, bounds: &AABB) -> bool {
            self.facilities
                .iter()
                .any(|f| f.geometry.footprint.intersects(bounds))
        }

        pub(crate) fn guard_water(
            &self,
            prepared: &PreparedWaterEdit,
            remaining: &mut usize,
        ) -> Result<(), WaterEditError> {
            if self.is_empty() || !prepared.changed() {
                return Ok(());
            }
            for tile in prepared.affected_tiles() {
                let ll = tile.corner();
                let bounds = AABB {
                    ll,
                    ur: tile.center() * 2.0 - ll,
                };
                crate::map::spend_water_work(remaining, self.properties.site_count())?;
                if let Some(road) = self.properties.overlapping_road(&bounds) {
                    return Err(WaterEditError::TopologyConflict {
                        object: ProjectKind::Road(road),
                        tile,
                    });
                }
                for facility in &self.facilities {
                    crate::map::spend_water_work(remaining, 1)?;
                    if facility.geometry.footprint.intersects(&bounds) {
                        return Err(WaterEditError::TopologyConflict {
                            object: ProjectKind::Road(facility.anchor.road),
                            tile,
                        });
                    }
                }
            }
            Ok(())
        }

        pub(crate) fn proof_is_empty(&self) -> bool {
            self.facilities.is_empty()
        }

        pub(crate) fn is_empty(&self) -> bool {
            self.proof_is_empty() && self.properties.is_empty()
        }

        pub(crate) fn has_crossing(&self) -> bool {
            self.properties.has_crossing()
                || self.facilities.iter().any(|facility| {
                    facility.claim.as_ref().is_some_and(|claim| {
                        matches!(claim.motion, Motion::Entering(_) | Motion::Exiting { .. })
                    })
                })
        }

        fn active_sweeps(&self) -> impl Iterator<Item = Sweep> + '_ {
            self.facilities
                .iter()
                .filter_map(|f| {
                    f.claim
                        .as_ref()?
                        .motion
                        .sweep(&f.geometry)
                        .map(|(_, sweep)| *sweep)
                })
                .chain(self.properties.active_sweeps().map(|(_, sweep)| sweep))
        }

        fn sweep_crosses_grant(
            sweep: &Sweep,
            grant: &crate::transportation::tram_grant::Sweep,
        ) -> bool {
            sweep
                .segments()
                .any(|segment| grant.blocks_driveway(segment.src, segment.dst, car_extent()))
        }

        pub(crate) fn crosses_tram_grant(
            &self,
            grant: &crate::transportation::tram_grant::Sweep,
        ) -> bool {
            self.active_sweeps()
                .any(|sweep| Self::sweep_crosses_grant(&sweep, grant))
        }

        fn priority_sweeps(&self, now: u64) -> impl Iterator<Item = &Sweep> + '_ {
            self.tram_crossings
                .0
                .values()
                .filter(move |request| {
                    TramCrossingRequests::priority(now, request)
                        && now.saturating_sub(request.last) <= 1
                })
                .map(|request| &request.sweep)
        }

        pub(crate) fn priority_crossing_before_grant(
            &self,
            map: &Map,
            it: &Itinerary,
            pos: Vec3,
            body: crate::transportation::Footprint,
            speed: f32,
            now: u64,
            grant: &crate::transportation::tram_grant::Sweep,
        ) -> bool {
            use crate::transportation::tram_crossing;

            let mut sweeps = self
                .priority_sweeps(now)
                .filter(|sweep| Self::sweep_crosses_grant(sweep, grant))
                .peekable();
            if sweeps.peek().is_none() {
                return false;
            }
            let half_length = body.bound();
            let braking = tram_crossing::stopping_distance(speed);
            let path = tram_crossing::approach(map, it, pos, half_length + braking + 6.0);
            sweeps.any(|sweep| {
                !tram_crossing::body_on_sweep(sweep, pos, body)
                    && tram_crossing::distance(sweep, &path, half_length)
                        .is_none_or(|distance| distance >= braking)
            })
        }

        pub(crate) fn tram_crossing_speed(
            &self,
            map: &Map,
            it: &Itinerary,
            pos: Vec3,
            body: crate::transportation::Footprint,
            speed: f32,
            now: u64,
            grant: Option<&crate::transportation::tram_grant::Sweep>,
        ) -> Option<f32> {
            use crate::transportation::tram_crossing;

            let pending = self
                .priority_sweeps(now)
                .filter(|sweep| grant.is_none_or(|grant| !Self::sweep_crosses_grant(sweep, grant)));
            let mut sweeps = self
                .active_sweeps()
                .map(|sweep| (sweep, true))
                .chain(pending.map(|sweep| (*sweep, false)))
                .peekable();
            sweeps.peek()?;
            let half_length = body.bound();
            let braking = tram_crossing::stopping_distance(speed);
            let path = tram_crossing::approach(map, it, pos, half_length + braking + 6.0);
            sweeps
                .filter_map(|(sweep, active)| {
                    if tram_crossing::body_on_sweep(&sweep, pos, body) {
                        return None; // A tram already on a waiting car's sweep clears it first.
                    }
                    let distance = tram_crossing::distance(&sweep, &path, half_length)?;
                    if !active && distance + 1.0 < braking {
                        return None; // This tram is too close to brake for the new priority.
                    }
                    Some(tram_crossing::speed_limit(distance))
                })
                .min_by(f32::total_cmp)
        }

        pub(crate) fn vehicle_removed(&mut self, vehicle: VehicleID) {
            self.properties.vehicle_removed(vehicle);
            self.tram_crossings.0.remove(&vehicle);
            for facility in &mut self.facilities {
                if facility
                    .claim
                    .as_ref()
                    .is_some_and(|claim| claim.vehicle == vehicle)
                {
                    facility.claim = None;
                }
            }
        }

        pub(crate) fn blocks_step(
            &self,
            actor: Option<VehicleID>,
            half_extent: f32,
            from: Vec3,
            to: Vec3,
        ) -> bool {
            let radius = car_extent() + half_extent + 0.35;
            let blocked = |sweep: &Sweep| {
                let min = from.xy().min(to.xy());
                let max = from.xy().max(to.xy());
                if !sweep
                    .bounds()
                    .expand(radius)
                    .intersects(&AABB { ll: min, ur: max })
                {
                    return false;
                }
                let movement = Segment3::new(from, to);
                sweep.segments().any(|segment| {
                    let near = |point: Vec3, swept: Segment3| {
                        let p = swept.project(point);
                        (point.z - p.z).abs() < SAME_DECK
                            && point.xy().distance2(p.xy()) < radius * radius
                    };
                    // Let an actor already on the edge move out under the retained grant.
                    !near(from, segment)
                        && (near(to, segment)
                            || near(segment.src, movement)
                            || near(segment.dst, movement)
                            || {
                                let a = movement.dst - movement.src;
                                let b = segment.dst - segment.src;
                                let delta = segment.src - movement.src;
                                let cross = |u: Vec3, v: Vec3| u.x * v.y - u.y * v.x;
                                let divisor = cross(a, b);
                                if divisor.abs() <= f32::EPSILON {
                                    false
                                } else {
                                    let t = cross(delta, b) / divisor;
                                    let u = cross(delta, a) / divisor;
                                    (0.0..=1.0).contains(&t)
                                        && (0.0..=1.0).contains(&u)
                                        && (from.z + a.z * t - segment.src.z - b.z * u).abs()
                                            < SAME_DECK
                                }
                            })
                })
            };
            self.facilities.iter().any(|f| {
                f.claim
                    .as_ref()
                    .filter(|c| Some(c.vehicle) != actor)
                    .and_then(|c| c.motion.sweep(&f.geometry))
                    .is_some_and(|(_, sweep)| blocked(sweep))
            }) || self
                .properties
                .active_sweeps()
                .any(|(car, sweep)| Some(car) != actor && blocked(&sweep))
        }

        pub(crate) fn update(world: &mut World, resources: &mut Resources) {
            let mut traffic = resources.write::<Self>();
            let now = crate::map_dynamic::transit::elapsed_ticks(resources).0;
            traffic.tram_crossings.prune(now);
            if traffic.proof_is_empty() && !traffic.properties.has_runtime_work() {
                return;
            }
            let map = resources.read::<Map>();
            let tram_reservations = resources.read::<crate::map_dynamic::transit::TramTransit>();
            let tram_sweeps = tram_reservations.grants.sweeps(&map);
            let mut grid = resources.write::<TransportGrid>();
            traffic.properties.update(world, &mut grid, |car, door| {
                let cbuf = resources.read::<crate::ParCommandBuffer<crate::VehicleEnt>>();
                cbuf.exec_ent(car, move |sim| {
                    crate::map_dynamic::recover_car_later(sim, car, Some(door));
                });
            });
            let Self {
                facilities,
                tram_crossings,
                ..
            } = &mut *traffic;
            for facility in facilities {
                if facility.advance(world, &map, &mut grid, now, &tram_sweeps, tram_crossings) {
                    facility.claim = None;
                }
            }
        }

        pub(crate) fn validate_loaded(
            &self,
            map: &Map,
            world: &World,
            grid: &TransportGrid,
            now: u64,
        ) -> Result<(), &'static str> {
            if self.tram_crossings.0.iter().any(|(&car, request)| {
                world
                    .vehicles
                    .get(car)
                    .is_none_or(|actor| !matches!(actor.vehicle.kind, VehicleKind::Car))
                    || request.since > request.last
                    || request.last > now
                    || now.saturating_sub(request.last) > 2
                    || !request.sweep.points.iter().all(|point| point.is_finite())
                    || !request.sweep.end_dir.is_finite()
            }) {
                return Err("invalid saved driveway tram wait");
            }
            let mut owners = BTreeSet::new();
            let mut claim_colliders = BTreeSet::new();
            if !self.facilities.windows(2).all(|p| p[0].id < p[1].id) {
                return Err("unordered driveway identities");
            }
            for (index, facility) in self.facilities.iter().enumerate() {
                if facility.id.0 == 0
                    || facility.id.0 > self.next_id
                    || Geometry::prepare(map, facility.anchor).ok() != Some(facility.geometry)
                    || self
                        .properties
                        .overlapping_road(&facility.geometry.footprint)
                        .is_some()
                {
                    return Err("invalid saved driveway geometry");
                }
                if self.facilities[..index]
                    .iter()
                    .any(|other| other.geometry.conflicts(facility.geometry))
                {
                    return Err("overlapping saved driveway pads");
                }
                let Some(claim) = &facility.claim else {
                    continue;
                };
                let actor = world
                    .vehicles
                    .get(claim.vehicle)
                    .ok_or("missing driveway vehicle")?;
                if !owners.insert(claim.vehicle)
                    || !matches!(actor.vehicle.kind, VehicleKind::Car)
                    || actor.it.driveway_phase() != Some(claim.motion.phase())
                {
                    return Err("invalid driveway vehicle");
                }

                let expected = match &claim.motion {
                    Motion::Held => facility.geometry.approach.transform(map),
                    Motion::Entering(tick) if *tick < MOTION_TICKS => {
                        Some(facility.geometry.into.pose(*tick))
                    }
                    Motion::Exiting { tick, route }
                        if *tick < MOTION_TICKS
                            && route.origin() == facility.geometry.release
                            && route.valid(map) =>
                    {
                        Some(facility.geometry.out.pose(*tick))
                    }
                    Motion::Stored { exit, blocker } => {
                        if exit.as_ref().is_some_and(|request| {
                            request.search.endpoints().0 != facility.geometry.release
                                || request.deadline <= now
                                || request.deadline.saturating_sub(now) > EXIT_SEARCH_TICKS
                                || request.search.exhausted()
                                || (request.cleanup_work != 0
                                    && (!request.search.stale(map)
                                        || request.ready.as_ref().is_none_or(|plan| {
                                            request.cleanup_work >= plan.retained_work()
                                        })))
                                || matches!(
                                    blocker,
                                    Some(
                                        DrivewayBlocker::NoRoute | DrivewayBlocker::BudgetExhausted
                                    )
                                )
                                || !request.search.validate_loaded(map, request.ready.as_ref())
                        }) {
                            return Err("invalid saved driveway departure");
                        }
                        if actor.collider.is_some()
                            || !matches!(actor.vehicle.state, VehicleState::ParkedAtDepot)
                            || actor.trans != facility.geometry.into.pose(MOTION_TICKS)
                            || !(actor.speed.0.abs() <= 0.001)
                        {
                            return Err("invalid stored driveway vehicle");
                        }
                        continue;
                    }
                    _ => None,
                };
                let expected = expected.ok_or("invalid saved driveway vehicle stage")?;
                let handle = actor.collider.ok_or("missing driveway collider")?.0;
                let (pos, collider) = grid.get(handle).ok_or("missing driveway collider")?;
                if !claim_colliders.insert(handle)
                    || !matches!(actor.vehicle.state, VehicleState::Driving)
                    || collider.group != TransportationGroup::Vehicles
                    || collider.radius != car_extent()
                    || !actor.speed.0.is_finite()
                    || actor.speed.0.abs() > 0.2
                    || !(actor.trans.pos.distance2(expected.pos) <= 0.15_f32.powi(2)
                        && actor.trans.dir.distance2(expected.dir) <= 0.02
                        && pos.distance2(actor.trans.pos.xy()) <= 0.15_f32.powi(2)
                        && (collider.height - actor.trans.pos.z).abs() <= 0.15
                        && collider.dir.distance2(actor.trans.dir.xy()) <= 0.02
                        && collider.speed.abs() <= 0.2)
                {
                    return Err("invalid saved driveway collider pose or owner");
                }
            }

            for (id, actor) in &world.vehicles {
                if owners.contains(&id) || self.properties.owns_stage(id, actor.it.driveway_phase())
                {
                    continue;
                }
                if actor.it.driveway_phase().is_some()
                    || (matches!(actor.vehicle.kind, VehicleKind::Car)
                        && matches!(actor.vehicle.state, VehicleState::ParkedAtDepot))
                    || (matches!(actor.vehicle.state, VehicleState::ParkedOffRoad)
                        && (actor.collider.is_some()
                            || !actor.it.is_missing()
                            || actor.speed.0 != 0.0))
                    || actor
                        .collider
                        .is_some_and(|handle| claim_colliders.contains(&handle.0))
                {
                    return Err("driveway vehicle or collider has no matching claim");
                }
            }
            if !claim_colliders.is_empty()
                && world.humans.values().any(|human| {
                    human
                        .collider
                        .is_some_and(|handle| claim_colliders.contains(&handle.0))
                })
            {
                return Err("driveway collider is shared with a pedestrian");
            }
            Ok(())
        }
    }

    impl Facility {
        fn advance(
            &mut self,
            world: &mut World,
            map: &Map,
            grid: &mut TransportGrid,
            now: u64,
            tram_sweeps: &crate::transportation::tram_grant::SweepIndex,
            crossings: &mut TramCrossingRequests,
        ) -> bool {
            use crate::transportation::tram_grant::ClaimState::Active;
            let Some(claim) = &mut self.claim else {
                return false;
            };
            let Some(actor) = world.vehicles.get_mut(claim.vehicle) else {
                return true;
            };
            let geometry = self.geometry;
            let position = actor.trans.pos;
            let blocked = |next| {
                tram_sweeps
                    .along(position, next, car_extent())
                    .any(|(_, state, sweep)| {
                        *state == Active && sweep.blocks_driveway(position, next, car_extent())
                    })
            };
            match &mut claim.motion {
                Motion::Held => {
                    if !blocked(geometry.into.pose(0).pos)
                        && !geometry.into.occupied(grid, actor.collider)
                        && crossings.admit(claim.vehicle, &geometry.into, grid, tram_sweeps, now)
                    {
                        actor.trans = geometry.into.pose(0);
                        actor.it = Itinerary::at_driveway(DrivewayPhase::Entering);
                        claim.motion = Motion::Entering(0);
                    }
                }
                Motion::Entering(tick) => {
                    if blocked(geometry.into.pose(*tick + 1).pos) {
                        return false;
                    }
                    *tick += 1;
                    actor.trans = geometry.into.pose(*tick);
                    if *tick == MOTION_TICKS {
                        if let Some(collider) = actor.collider.take() {
                            grid.remove_maintain(collider.0);
                        }
                        actor.vehicle.state = VehicleState::ParkedAtDepot;
                        actor.it = Itinerary::at_driveway(DrivewayPhase::Stored);
                        claim.motion = Motion::Stored {
                            exit: None,
                            blocker: None,
                        };
                    }
                }
                Motion::Stored { exit, blocker } => {
                    let Some(request) = exit else {
                        return false;
                    };
                    if *blocker == Some(DrivewayBlocker::TramApproaching) {
                        request.deadline = request.deadline.saturating_add(1);
                    }
                    if request.deadline <= now {
                        crossings.complete(claim.vehicle);
                        *exit = None;
                        *blocker = Some(DrivewayBlocker::BudgetExhausted);
                        return false;
                    }
                    // A stale route can take several slices to replace. Keep the existing
                    // crossing request live while the car still intends to use this exit.
                    crossings.refresh(claim.vehicle, &geometry.out, now);
                    let mut slice = EXIT_WORK_PER_TICK;
                    if request.search.stale(map) {
                        if let Some(plan) = &request.ready {
                            while request.cleanup_work < plan.retained_work() {
                                if !request.search.charge(&mut slice) {
                                    if request.search.exhausted() {
                                        crossings.complete(claim.vehicle);
                                        *exit = None;
                                        *blocker = Some(DrivewayBlocker::BudgetExhausted);
                                    }
                                    return false;
                                }
                                request.cleanup_work += 1;
                            }
                            request.ready = None;
                            request.cleanup_work = 0;
                        }
                        request.sweep = None;
                        *blocker = None;
                    }
                    if request.ready.is_none() {
                        match request.search.advance(map, &mut slice) {
                            DirectedSearchResult::Deferred => return false,
                            DirectedSearchResult::Unavailable => {
                                crossings.complete(claim.vehicle);
                                *exit = None;
                                *blocker = Some(DrivewayBlocker::NoRoute);
                                return false;
                            }
                            DirectedSearchResult::BudgetExhausted => {
                                crossings.complete(claim.vehicle);
                                *exit = None;
                                *blocker = Some(DrivewayBlocker::BudgetExhausted);
                                return false;
                            }
                            DirectedSearchResult::Feasible(plan) => request.ready = Some(plan),
                        }
                    }
                    if !crossings.check(claim.vehicle, &geometry.out, grid, tram_sweeps, now) {
                        *blocker = Some(DrivewayBlocker::TramApproaching);
                        return false;
                    }
                    *blocker = None;
                    match request.check_sweep(&geometry.out, grid, &mut slice) {
                        Some(false) => {
                            crossings.complete(claim.vehicle);
                            let route = request.ready.take().unwrap();
                            actor.trans = geometry.out.pose(0);
                            let collider = grid.insert(
                                actor.trans.pos.xy(),
                                TransportState {
                                    dir: actor.trans.dir.xy(),
                                    height: actor.trans.pos.z,
                                    radius: car_extent(),
                                    group: TransportationGroup::Vehicles,
                                    ..Default::default()
                                },
                            );
                            actor.collider = Some(Transporter(collider));
                            actor.vehicle.state = VehicleState::Driving;
                            actor.it = Itinerary::at_driveway(DrivewayPhase::Exiting);
                            claim.motion = Motion::Exiting { tick: 0, route };
                        }
                        _ if request.search.exhausted() => {
                            crossings.complete(claim.vehicle);
                            *exit = None;
                            *blocker = Some(DrivewayBlocker::BudgetExhausted);
                        }
                        Some(true) => *blocker = Some(DrivewayBlocker::ReceivingSpace),
                        None => {}
                    }
                }
                Motion::Exiting { tick, .. } => {
                    if blocked(geometry.out.pose(*tick + 1).pos) {
                        return false;
                    }
                    *tick += 1;
                    actor.trans = geometry.out.pose(*tick);
                    if *tick == MOTION_TICKS {
                        let Motion::Exiting { route, .. } =
                            std::mem::replace(&mut claim.motion, Motion::Held)
                        else {
                            unreachable!()
                        };
                        actor.it = route.into_itinerary();
                        actor.it.arm_parking_departure();
                        sync_actor(grid, actor);
                        // The receiving point includes a full car extent beyond the merge.
                        return true;
                    }
                }
            }
            sync_actor(grid, actor);
            false
        }
    }

    pub(crate) fn sync_actor(grid: &mut TransportGrid, car: &mut crate::world::VehicleEnt) {
        car.speed.0 = 0.0;
        if let Some(handle) = car.collider {
            grid.set_position(handle.0, car.trans.pos.xy());
            if let Some((_, state)) = grid.get_mut(handle.0) {
                state.dir = car.trans.dir.xy();
                state.height = car.trans.pos.z;
                state.speed = 0.0;
            }
            grid.maintain_deterministic();
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        use crate::tests::pathpark_lifecycle::road_chain;
        use common::saveload::{Bincode, Encoder};

        #[test]
        fn tram_street_portal_keeps_its_gap_through_sliced_clearance() {
            use crate::map::{LaneKind, LanePatternBuilder, MapProject, RoadSide, TurnKind};
            use crate::transportation::{footprint, spawn_driving_vehicle, tram_grant::TramGrants};
            use crate::world_command::{with_tram_commands_fixture, WorldCommand};
            use geom::{vec3, Segment3};

            crate::tests::init_test_simulation();
            let mut sim = Simulation::new_authored_flat(2, 55).unwrap();
            let track = LanePatternBuilder::tram(1).unwrap();
            with_tram_commands_fixture(|| {
                sim.apply_commands([&WorldCommand::MapMakeMultipleConnections(
                    [100.0, 300.0, 500.0]
                        .map(|x| MapProject::ground(vec3(x, 200.0, 10.0)))
                        .to_vec(),
                    vec![(0, 1, None, track.clone()), (1, 2, None, track)],
                )]);
            });
            let (anchor, turn, target) = {
                let map = sim.map();
                let (road, first) = map.roads().iter().next().unwrap();
                let turn = map.intersections()[first.dst]
                    .turns()
                    .find(|t| t.kind == TurnKind::Tram && map.lanes()[t.id.src].parent == road)
                    .unwrap()
                    .id;
                let next = &map.roads()[map.lanes()[turn.dst].parent];
                let lane = next
                    .outgoing_lanes_from(first.dst)
                    .iter()
                    .find(|&&(_, kind)| kind == LaneKind::Driving)
                    .unwrap()
                    .0;
                (
                    map.pick_curb(road, RoadSide::Right, 16_000).unwrap(),
                    turn,
                    DirectedEndpoint {
                        lane,
                        offset_cm: 8_000,
                    },
                )
            };
            let portal = DrivewayPortal::place(&mut sim, anchor).unwrap();
            let approach = portal.approach(&sim).unwrap();
            let car = spawn_driving_vehicle(&mut sim, VehicleKind::Car, approach).unwrap();
            portal.hold(&mut sim, car).unwrap();
            let mut crossings = TramCrossingRequests::default();
            let mut grants = TramGrants::default();
            {
                let map = sim.resources.read::<Map>();
                let mut traffic = sim.resources.write::<DrivewayTraffic>();
                let mut grid = sim.resources.write::<TransportGrid>();
                let index = traffic.index(portal).unwrap();
                let facility = &mut traffic.facilities[index];
                for now in 0..=u64::from(MOTION_TICKS) {
                    facility.advance(
                        &mut sim.world,
                        &map,
                        &mut grid,
                        now,
                        &grants.sweeps(&map),
                        &mut crossings,
                    );
                }
                assert!(matches!(
                    facility.claim.as_ref().unwrap().motion,
                    Motion::Stored { .. }
                ));
            }
            portal.depart(&mut sim, car, target).unwrap();
            let map = sim.resources.read::<Map>();
            let mut traffic = sim.resources.write::<DrivewayTraffic>();
            let mut grid = sim.resources.write::<TransportGrid>();
            let index = traffic.index(portal).unwrap();
            let facility = &mut traffic.facilities[index];
            let sweep = facility.geometry.out;
            let Motion::Stored {
                exit: Some(exit), ..
            } = &mut facility.claim.as_mut().unwrap().motion
            else {
                unreachable!()
            };
            let DirectedSearchResult::Feasible(plan) = exit.search.advance(&map, &mut 2_048) else {
                panic!("departure route");
            };
            exit.ready = Some(plan);

            // These stable colliders are in the broad phase on another deck.
            // Their 48 segment checks force at least two clearance slices.
            let sample = sweep.pose(MOTION_TICKS / 2).pos;
            for _ in 0..3 {
                grid.insert(
                    sample.xy(),
                    TransportState {
                        height: sample.z + 6.0,
                        ..Default::default()
                    },
                );
            }
            let (clear, direction) = map.lanes()[turn.dst].points.point_dir_along(22.0);
            let state = TransportState {
                dir: direction.xy(),
                height: clear.z,
                speed: 12.0,
                radius: VehicleKind::Tram.body_length() * 0.5,
                ..Default::default()
            };
            let mut tram_ids = slotmapd::HopSlotMap::<VehicleID, ()>::with_key();
            let first = tram_ids.insert(());
            let second = tram_ids.insert(());
            let step = state.speed * prototypes::DELTA;
            let first_start = clear - direction * (TRAM_MAX_WAIT_TICKS as f32 * step);
            let headway = (clear - sample).dot(direction) + 60.0;
            let first_handle = grid.insert(first_start.xy(), state);
            let second_handle = grid.insert((first_start - direction * headway).xy(), state);
            let third_handle = grid.insert((first_start - direction * (2.0 * headway)).xy(), state);
            let place_at = |grid: &mut TransportGrid, handle, pos: Vec3| {
                grid.set_position(handle, pos.xy());
                grid.set_tram_body(handle, footprint(&state));
                grid.tram_approaches
                    .insert(handle, vec![Segment3::new(pos, pos + direction * 80.0)]);
                grid.maintain_deterministic();
            };
            grants.reserve_fixture(&map, first, turn, 0);
            assert!(DrivewayTraffic::sweep_crosses_grant(
                &sweep,
                grants.sweeps(&map).active_sweep(first).unwrap()
            ));
            for now in 0..=TRAM_MAX_WAIT_TICKS {
                let at = first_start + direction * (now as f32 * step);
                place_at(&mut grid, first_handle, at);
                place_at(&mut grid, second_handle, at - direction * headway);
                if now == TRAM_MAX_WAIT_TICKS {
                    grants.cool_fixture(first);
                    assert!(grid.tram_threat(&sweep, false));
                    assert!(!grid.tram_threat(&sweep, true));
                }
                facility.advance(
                    &mut sim.world,
                    &map,
                    &mut grid,
                    now,
                    &grants.sweeps(&map),
                    &mut crossings,
                );
            }
            assert!(matches!(&facility.claim.as_ref().unwrap().motion,
                Motion::Stored { exit: Some(exit), blocker: None } if exit.sweep.is_some()));

            let next = TRAM_MAX_WAIT_TICKS + 1;
            grants.reserve_fixture(&map, second, turn, next);
            let tail_clear = TRAM_MAX_WAIT_TICKS + (headway / step).ceil() as u64;
            for now in next..=tail_clear {
                let at = first_start + direction * (now as f32 * step);
                place_at(&mut grid, first_handle, at);
                place_at(&mut grid, second_handle, at - direction * headway);
                place_at(&mut grid, third_handle, at - direction * (2.0 * headway));
                if now == tail_clear {
                    grants.cool_fixture(second);
                    assert!(grid.tram_threat(&sweep, false));
                    assert!(!grid.tram_threat(&sweep, true));
                }
                facility.advance(
                    &mut sim.world,
                    &map,
                    &mut grid,
                    now,
                    &grants.sweeps(&map),
                    &mut crossings,
                );
                if now == next {
                    assert_eq!(
                        crossings.0[&car].since, 0,
                        "the next grant must not restart the wait"
                    );
                }
            }
            assert!(matches!(
                facility.claim.as_ref().unwrap().motion,
                Motion::Exiting { .. }
            ));
            assert!(!crossings.waiting(car));
        }

        #[test]
        fn tram_street_portal_keeps_its_wait_through_replanning_and_reload() {
            use crate::map::{LanePatternBuilder, MapProject};
            use crate::tests::pathpark_lifecycle::{road_target, store_car};
            use crate::transportation::footprint;
            use crate::world_command::{CommandOutcomes, WorldCommand};
            use geom::vec3;
            use prototypes::{GameTime, Tick};

            let (mut ctx, roads, portal) = road_chain(5);
            let car = store_car(&mut ctx, portal);
            let target = road_target(&ctx.g, roads[4]);
            portal.depart(&mut ctx.g, car, target).unwrap();
            let sweep = {
                let traffic = ctx.g.read::<DrivewayTraffic>();
                traffic.facilities[traffic.index(portal).unwrap()]
                    .geometry
                    .out
            };
            let block = |sim: &Simulation| {
                let pose = sweep.pose(MOTION_TICKS / 2);
                let state = TransportState {
                    dir: pose.dir.xy(),
                    height: pose.pos.z,
                    radius: VehicleKind::Tram.body_length() * 0.5,
                    ..Default::default()
                };
                let mut grid = sim.write::<TransportGrid>();
                let handle = grid.insert(pose.pos.xy(), state);
                grid.set_tram_body(handle, footprint(&state));
                handle
            };
            // Advance the driveway system with a tram body on the crossing.
            let advance = |sim: &mut Simulation| {
                let tick = sim.read::<GameTime>().tick;
                *sim.write::<GameTime>() = GameTime::new(Tick(tick.0 + 1));
                DrivewayTraffic::update(&mut sim.world, &mut sim.resources);
            };
            let tram = block(&ctx.g);
            for _ in 0..EXIT_SEARCH_TICKS {
                advance(&mut ctx.g);
                if ctx.g.read::<DrivewayTraffic>().tram_crossings.waiting(car) {
                    break;
                }
            }
            let since = ctx.g.read::<DrivewayTraffic>().tram_crossings.0[&car].since;
            for _ in 0..TRAM_MAX_WAIT_TICKS {
                advance(&mut ctx.g);
            }
            let now = crate::map_dynamic::transit::simulation_elapsed_ticks(&ctx.g).0;
            assert_eq!(now - since, TRAM_MAX_WAIT_TICKS);
            assert_eq!(
                ctx.g.read::<DrivewayTraffic>().blocker(portal),
                Some(DrivewayBlocker::TramApproaching)
            );

            ctx.g
                .apply_commands([&WorldCommand::MapMakeMultipleConnections(
                    vec![
                        MapProject::ground(vec3(210., 260., 0.)),
                        MapProject::ground(vec3(380., 260., 0.)),
                    ],
                    vec![(0, 1, None, LanePatternBuilder::default().build())],
                )]);
            assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
            ctx.g.write::<TransportGrid>().remove_maintain(tram);
            advance(&mut ctx.g);
            {
                let traffic = ctx.g.read::<DrivewayTraffic>();
                assert_eq!(traffic.phase(portal), Some(DrivewayPhase::Stored));
                assert_eq!(traffic.blocker(portal), None);
            }
            let mut loaded: Simulation =
                Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
            assert_eq!(
                loaded.read::<DrivewayTraffic>().tram_crossings.0[&car].since,
                since
            );

            for sim in [&mut loaded, &mut ctx.g] {
                let tram = block(sim);
                advance(sim);
                {
                    let traffic = sim.read::<DrivewayTraffic>();
                    assert_eq!(
                        traffic.blocker(portal),
                        Some(DrivewayBlocker::TramApproaching)
                    );
                    assert_eq!(
                        traffic
                            .tram_crossings
                            .0
                            .get(&car)
                            .map(|request| request.since),
                        Some(since),
                        "replanning across two ticks must preserve the original wait"
                    );
                }
                sim.write::<TransportGrid>().remove_maintain(tram);
                advance(sim);
                let traffic = sim.read::<DrivewayTraffic>();
                assert_eq!(traffic.phase(portal), Some(DrivewayPhase::Exiting));
                assert!(!traffic.tram_crossings.waiting(car));
            }
        }

        #[test]
        fn pathpark_rejects_overlapping_saved_pads() {
            let (ctx, _, portal) = road_chain(1);
            let mut traffic = ctx.g.write::<DrivewayTraffic>();
            let original = &traffic.facilities[traffic.index(portal).unwrap()];
            let duplicate = Facility {
                id: DrivewayPortal(2),
                anchor: original.anchor,
                geometry: original.geometry,
                claim: None,
            };
            traffic.next_id = 2;
            traffic.facilities.push(duplicate);
            drop(traffic);
            assert!(Bincode::decode::<Simulation>(&Bincode::encode(&ctx.g).unwrap()).is_err());
        }

        #[test]
        fn pathpark_rejects_shared_maneuver_collider() {
            let (mut ctx, _, portal) = road_chain(1);
            let approach = portal.approach(&ctx.g).unwrap();
            let car = super::super::spawn_driving_vehicle(&mut ctx.g, VehicleKind::Car, approach)
                .unwrap();
            let other = super::super::spawn_driving_vehicle(
                &mut ctx.g,
                VehicleKind::Car,
                Transform::new_dir(approach.pos + approach.dir * 30., approach.dir),
            )
            .unwrap();
            portal.hold(&mut ctx.g, car).unwrap();
            ctx.tick_fast();
            assert_eq!(
                ctx.g.read::<DrivewayTraffic>().phase(portal),
                Some(DrivewayPhase::Entering)
            );
            ctx.g.world.vehicles[other].collider = ctx.g.world.vehicles[car].collider;
            assert!(Bincode::decode::<Simulation>(&Bincode::encode(&ctx.g).unwrap()).is_err());
        }

        #[test]
        fn pathpark_rejects_collider_displaced_from_maneuver() {
            let (mut ctx, _, portal) = road_chain(1);
            let approach = portal.approach(&ctx.g).unwrap();
            let car = super::super::spawn_driving_vehicle(&mut ctx.g, VehicleKind::Car, approach)
                .unwrap();
            portal.hold(&mut ctx.g, car).unwrap();
            ctx.tick_fast();
            assert_eq!(
                ctx.g.read::<DrivewayTraffic>().phase(portal),
                Some(DrivewayPhase::Entering)
            );
            let handle = ctx.g.world.vehicles[car].collider.unwrap();
            let mut grid = ctx.g.write::<TransportGrid>();
            grid.set_position(handle.0, (approach.pos - approach.dir * 25.).xy());
            grid.maintain_deterministic();
            drop(grid);
            assert!(Bincode::decode::<Simulation>(&Bincode::encode(&ctx.g).unwrap()).is_err());
        }
    }

    fn car_extent() -> f32 {
        VehicleKind::Car.width() * 0.5
    }
}

#[cfg(test)]
#[path = "../tests/p8_tram_motion.rs"]
mod p8_tram_motion;
