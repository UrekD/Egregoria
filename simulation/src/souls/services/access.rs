use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap};

use geom::{Intersect, PolyLine3, Segment3, Shape, Spline3, Transform, Vec3, AABB, OBB};
use ordered_float::OrderedFloat;
use serde::{Deserialize, Serialize};

use super::claims::{ClaimOwner, GeoClaim};
use crate::map::{
    BuildingID, Lane, LaneID, LaneKind, Map, ParkingSpotID, PreparedEffects, ProjectFilter, RoadID,
    Traversable, TraverseDirection, TraverseKind, TurnID, TurnKind, ROAD_Z_OFFSET,
};
use crate::map_dynamic::ParkingManagement;
use crate::transportation::{TransportGrid, VehicleKind};
use crate::Simulation;

const STEPS: usize = 16;
const CLEARANCE: f32 = 0.5;
const MAX_LOCAL_GRADE: f32 = 0.6;
pub(crate) const APRON_WORK: usize = 4096;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum AccessError {
    MissingStation,
    MissingFrontage,
    MissingSidewalk,
    NoTruckFit,
    NoReturnLoop,
    OccupiedCurb,
    WorkLimit,
    AlreadyCommissioned,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct DirectedLaneAnchor {
    pub lane: LaneID,
    pub offset_cm: u32,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct FireApronPreview {
    pub road: RoadID,
    pub arrival: DirectedLaneAnchor,
    pub departure: DirectedLaneAnchor,
    pub bay: Transform,
    pub pocket: Vec3,
    pub(crate) door: Vec3,
    pub(crate) envelope: OBB,
    #[serde(deserialize_with = "crate::world_command::bounded_command_vec::<_, _, 256>")]
    pub parking_displacements: Vec<ParkingSpotID>,
    pub return_drive_ms: u64,
    pub arrival_sweep: [Vec3; STEPS + 1],
    pub departure_sweep: [Vec3; STEPS + 1],
}

impl FireApronPreview {
    /// Truck and crew footprints reserved while the apron is commissioned.
    pub fn protected_footprints(&self) -> [OBB; 2] {
        [
            self.envelope,
            walking_corridor(self.bay, self.pocket, self.door),
        ]
    }

    /// Frontage claims for one bay. The vehicle envelope stays exclusive to
    /// the bay while the walking corridor is the shared pedestrian approach
    /// of the common frontage door.
    pub(crate) fn frontage_claims(&self, owner: ClaimOwner) -> [GeoClaim; 2] {
        let [envelope, corridor] = self.protected_footprints();
        [
            GeoClaim::Frontage {
                owner,
                shape: envelope,
                shared: false,
            },
            GeoClaim::Frontage {
                owner,
                shape: corridor,
                shared: true,
            },
        ]
    }
}

/// Covers the two pocket offsets and the paths converging on the door.
pub(crate) fn walking_corridor(bay: Transform, pocket: Vec3, door: Vec3) -> OBB {
    let direction = (door - pocket).xy().try_normalize().unwrap_or(bay.dir.xy());
    OBB::new(
        (pocket.xy() + door.xy()) * 0.5,
        direction,
        pocket.xy().distance(door.xy()) + 1.8,
        1.8,
    )
}

pub(crate) fn corridor_clear(map: &Map, site: Option<BuildingID>, corridor: OBB) -> bool {
    !map.spatial_map()
        .query(corridor, ProjectFilter::BUILDING)
        .any(|object| matches!(object, crate::map::ProjectKind::Building(id) if Some(id) != site))
}

pub(crate) fn check_truck_envelope(
    map: &Map,
    road: RoadID,
    envelope: OBB,
    work: &mut AccessBudget,
) -> Result<(), AccessError> {
    map.spatial_map()
        .reserve_apron_query(envelope.bbox(), &mut work.0)
        .map_err(|_| AccessError::WorkLimit)?;
    let objects: Vec<_> = map
        .spatial_map()
        .query(
            envelope,
            ProjectFilter::ROAD | ProjectFilter::INTER | ProjectFilter::BUILDING,
        )
        .collect();
    if objects.iter().any(|object| *object != road.into())
        || map
            .authorize_land_effects(PreparedEffects::Footprint(&envelope.corners))
            .is_err()
    {
        return Err(AccessError::NoTruckFit);
    }
    Ok(())
}

pub(crate) struct AccessBudget(pub(crate) usize);

impl AccessBudget {
    pub(super) fn charge(&mut self, work: usize) -> Result<(), AccessError> {
        self.0 = self.0.checked_sub(work).ok_or(AccessError::WorkLimit)?;
        Ok(())
    }
}

pub(crate) fn check_apron(
    sim: &Simulation,
    road: Option<RoadID>,
    door: Vec3,
    proposed_building: Option<OBB>,
    work: &mut AccessBudget,
) -> Result<FireApronPreview, AccessError> {
    check_apron_with_return(sim, road, door, proposed_building, work, true, None, false)
}

pub(crate) fn check_scene_apron(
    sim: &Simulation,
    road: Option<RoadID>,
    door: Vec3,
    work: &mut AccessBudget,
) -> Result<FireApronPreview, AccessError> {
    check_apron_with_return(sim, road, door, None, work, false, None, false)
}

/// Clamp the approach to the junction margins, then compare the exact
/// centimetres stored on the wire. The sweep still uses unrounded offsets.
fn roadside_anchors(length: f32, offset: f32, margin: f32) -> Option<[(f32, u32); 2]> {
    let pair = [offset - margin, offset + margin].map(|position| {
        let metres = position.clamp(margin, length - margin);
        (metres, (metres * 100.0).round() as u32)
    });
    (pair[0].1 < pair[1].1).then_some(pair)
}

#[test]
fn p9_rc_roadside_collapsed_anchor_pair_is_never_dispatched() {
    let margin = VehicleKind::Truck.width() + 8.0;
    assert_eq!(roadside_anchors(28.004, 14.002, margin), None);
    let [entry, exit] = roadside_anchors(28.006, 14.003, margin).unwrap();
    assert_eq!((entry.1, exit.1), (1400, 1401));
}

/// HOTFIX-J: a temporary roadside stop for a fire scene. A dense street has
/// no station-sized pull-off beside the door, so the truck claims exclusive
/// stopping space on the frontage lane instead: buildings may stand beside
/// the stop and the crew walks from the lane to the door. Candidates follow
/// the fixed lane order of the frontage; `skip` physically eligible lanes
/// were tried first and failed their round trip, so the caller can walk the
/// stable lane order until a lane yields a dispatchable stop.
pub(crate) fn check_scene_roadside_stop(
    sim: &Simulation,
    road: Option<RoadID>,
    door: Vec3,
    work: &mut AccessBudget,
    skip: usize,
) -> Result<FireApronPreview, AccessError> {
    let map = sim.map();
    let road = road.and_then(|road| map.get(road)).ok_or(AccessError::MissingFrontage)?;
    let (_, road_offset) = project_offset(road.points(), door, work)?;
    let (road_pos, road_direction) = road.points().point_dir_along(road_offset);
    let outward = road_direction.xy().perpendicular();
    let outward = outward * (door.xy() - road_pos.xy()).dot(outward).signum();
    if outward.mag2() == 0.0 {
        return Err(AccessError::NoTruckFit);
    }
    let accessed_site = match map.project(door, 0.0, ProjectFilter::BUILDING).kind {
        crate::map::ProjectKind::Building(site)
            if map.get(site).is_some_and(|site| site.door_pos == door) =>
        {
            Some(site)
        }
        // The door sits on the building's wall, so the zero-tolerance point
        // projection can miss the building by a rounding error. Find the
        // building whose door this is instead; its own walking corridors
        // must not be blocked by its wall.
        _ => map
            .spatial_map()
            .query_around(door.xy(), 0.5, ProjectFilter::BUILDING)
            .filter_map(|object| match object {
                crate::map::ProjectKind::Building(id) => Some(id),
                _ => None,
            })
            .find(|&site| map.get(site).is_some_and(|site| site.door_pos == door)),
    };
    let parking = sim.read::<ParkingManagement>();
    let traffic = sim.read::<TransportGrid>();
    let radius = VehicleKind::Truck.width() * 0.5 + CLEARANCE;
    // Junction clearance identical to the ambulance kerb check: the stop and
    // both approach anchors stay a truck width plus 8 m from the lane ends,
    // and the approach is that short too — 28 m of stopping space end to
    // end — so short blocks remain dispatchable.
    let margin = VehicleKind::Truck.width() + 8.0;
    let mut failure = AccessError::NoTruckFit;
    let mut eligible = 0;
    for (id, kind) in road.lanes_iter() {
        work.charge(1)?;
        if kind != LaneKind::Driving {
            continue;
        }
        let lane = map.get(id).ok_or(AccessError::MissingFrontage)?;
        if lane.points.length() < 2.0 * margin {
            continue;
        }
        let (_, offset) = project_offset(&lane.points, door, work)?;
        let offset = offset.clamp(margin, lane.points.length() - margin);
        let (stop, bay_dir) = lane.points.point_dir_along(offset);
        if door.distance2(stop) > 40.0 * 40.0 {
            continue;
        }
        let Some([(entry_offset, entry_cm), (exit_offset, exit_cm)]) =
            roadside_anchors(lane.points.length(), offset, margin)
        else {
            failure = AccessError::NoTruckFit;
            continue;
        };
        let (enter_pos, enter_dir) = lane.points.point_dir_along(entry_offset);
        let (leave_pos, leave_dir) = lane.points.point_dir_along(exit_offset);
        if enter_dir.dot(bay_dir) < 0.995
            || leave_dir.dot(bay_dir) < 0.995
            || (enter_pos.z - leave_pos.z).abs() > MAX_LOCAL_GRADE
        {
            failure = AccessError::NoTruckFit;
            continue;
        }
        let bay = Transform::new_dir(stop, bay_dir);
        let pocket = stop + (outward * (radius + 1.0)).z0();
        if (door.z - pocket.z).abs() > 1.25 || door.distance2(pocket) > 2500.0 {
            failure = AccessError::MissingSidewalk;
            continue;
        }
        // Exclusive stopping space on the lane; neighbours may stand beside it.
        let envelope = OBB::new(stop.xy(), bay_dir.xy(), 2.0 * (radius + 2.0), 2.0 * radius);
        match check_truck_envelope(&map, road.id, envelope, work) {
            Ok(()) => {}
            Err(AccessError::WorkLimit) => return Err(AccessError::WorkLimit),
            Err(_) => {
                failure = AccessError::NoTruckFit;
                continue;
            }
        }
        if map
            .service_apron_overlaps_metered(&envelope, &mut work.0)
            .map_err(|_| AccessError::WorkLimit)?
        {
            failure = AccessError::OccupiedCurb;
            continue;
        }
        let arrival_sweep = sweep(Transform::new_dir(enter_pos, enter_dir), bay);
        let departure_sweep = sweep(bay, Transform::new_dir(leave_pos, leave_dir));
        let environment = map.environment();
        let dry = |point: Vec3| {
            !environment.is_water(point.xy())
                && environment
                    .height(point.xy())
                    .is_some_and(|z| (z + ROAD_Z_OFFSET - point.z).abs() <= MAX_LOCAL_GRADE)
        };
        let mut bad = false;
        for point in arrival_sweep
            .iter()
            .chain(departure_sweep.iter())
            .chain([&pocket])
        {
            work.charge(1)?;
            if !dry(*point) || (point.z - stop.z).abs() > 1.25 {
                bad = true;
                break;
            }
        }
        for index in 0..=STEPS {
            work.charge(1)?;
            if !dry(pocket.lerp(door, index as f32 / STEPS as f32)) {
                bad = true;
                break;
            }
        }
        if bad {
            failure = AccessError::NoTruckFit;
            continue;
        }
        let corridor = walking_corridor(bay, pocket, door);
        map.spatial_map()
            .reserve_apron_query(corridor.bbox(), &mut work.0)
            .map_err(|_| AccessError::WorkLimit)?;
        if corridor_clear(&map, accessed_site, corridor)
            && !map
                .service_apron_overlaps_metered(&corridor, &mut work.0)
                .map_err(|_| AccessError::WorkLimit)?
            && map
                .authorize_land_effects(PreparedEffects::Footprint(&corridor.corners))
                .is_ok()
        {
            let intersects_sweep = |pos: Vec3, clearance: f32| {
                [&arrival_sweep, &departure_sweep].into_iter().any(|sweep| {
                    sweep.windows(2).any(|pair| {
                        let nearest = Segment3::new(pair[0], pair[1]).project(pos);
                        nearest.distance2(pos) < clearance * clearance
                    })
                })
            };
            let mut bounds = AABB::new_ll_ur(arrival_sweep[0].xy(), arrival_sweep[0].xy());
            for point in arrival_sweep
                .iter()
                .chain(departure_sweep.iter())
                .chain([&pocket])
            {
                bounds = bounds.union(AABB::new_ll_ur(point.xy(), point.xy()));
            }
            let bounds = bounds.expand(4.5);
            let mut occupied = false;
            for (id, pos) in traffic.query_aabb(bounds.ll, bounds.ur) {
                work.charge(STEPS * 2)?;
                if let Some((_, actor)) = traffic.get(id) {
                    if (actor.height - stop.z).abs() <= 1.25
                        && intersects_sweep(pos.z(actor.height), radius + actor.radius)
                    {
                        occupied = true;
                        break;
                    }
                }
            }
            let mut parking_displacements = Vec::new();
            if !occupied {
                if let Some(curb) = road.parking_next_to(lane) {
                    'spots: for spot in map.apron_spots(curb) {
                        work.charge(1)?;
                        let Some(geometry) = map.parking.get(spot) else {
                            continue;
                        };
                        if !bounds.contains(geometry.trans.pos.xy()) {
                            continue;
                        }
                        work.charge(STEPS * 2)?;
                        if intersects_sweep(
                            geometry.trans.pos,
                            radius + VehicleKind::Car.width() * 0.5,
                        ) {
                            if !parking.is_spot_free(spot) {
                                occupied = true;
                                break 'spots;
                            }
                            parking_displacements.push(spot);
                        }
                    }
                }
            }
            if occupied {
                failure = AccessError::OccupiedCurb;
                continue;
            }
            if eligible < skip {
                // This lane physically fits, but its round trip failed and
                // the caller is retrying the next eligible lane in order.
                eligible += 1;
                continue;
            }
            return Ok(FireApronPreview {
                road: road.id,
                arrival: DirectedLaneAnchor {
                    lane: lane.id,
                    offset_cm: entry_cm,
                },
                departure: DirectedLaneAnchor {
                    lane: lane.id,
                    offset_cm: exit_cm,
                },
                bay,
                pocket,
                door,
                envelope,
                parking_displacements,
                return_drive_ms: 0,
                arrival_sweep,
                departure_sweep,
            });
        }
        failure = AccessError::MissingSidewalk;
    }
    // A later blocked curb cannot hide the end of the eligible list.
    // Budget exhaustion returns early above and keeps the current cursor.
    if eligible > 0 {
        Err(AccessError::NoReturnLoop)
    } else {
        Err(failure)
    }
}

pub(super) fn check_garbage_apron(
    sim: &Simulation,
    road: Option<RoadID>,
    door: Vec3,
    reserved: &[OBB],
    work: &mut AccessBudget,
) -> Result<FireApronPreview, AccessError> {
    check_service_bay(
        sim,
        road,
        door,
        None,
        ReservedBays::from(reserved),
        ServiceBayDoor::Boarding,
        false,
        work,
    )
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum ServiceBayDoor {
    Building,
    Boarding,
}

/// Footprints already reserved by bays planned on the same frontage. The
/// vehicle envelope and the curb claim stay exclusive, while the walking
/// corridors are the shared pedestrian approach of the common door: every
/// bay of a clinic converges on that door, so a later bay may cross an
/// earlier bay's corridor but never its envelope.
#[derive(Clone, Copy)]
pub(super) struct ReservedBays<'a> {
    pub(super) exclusive: &'a [OBB],
    pub(super) shared: &'a [OBB],
}

impl<'a> From<&'a [OBB]> for ReservedBays<'a> {
    fn from(reserved: &'a [OBB]) -> Self {
        ReservedBays {
            exclusive: reserved,
            shared: &[],
        }
    }
}

pub(super) fn check_service_bay(
    sim: &Simulation,
    road: Option<RoadID>,
    door: Vec3,
    proposed_building: Option<OBB>,
    reserved: ReservedBays,
    bay_door: ServiceBayDoor,
    anchor_away: bool,
    work: &mut AccessBudget,
) -> Result<FireApronPreview, AccessError> {
    check_apron_with_return(
        sim,
        road,
        door,
        proposed_building,
        work,
        false,
        Some((reserved, bay_door)),
        anchor_away,
    )
}

fn check_apron_with_return(
    sim: &Simulation,
    road: Option<RoadID>,
    door: Vec3,
    proposed_building: Option<OBB>,
    work: &mut AccessBudget,
    prove_return: bool,
    service_bays: Option<(ReservedBays, ServiceBayDoor)>,
    anchor_away: bool,
) -> Result<FireApronPreview, AccessError> {
    let map = sim.map();
    let road = road
        .and_then(|road| map.get(road))
        .ok_or(AccessError::MissingFrontage)?;
    let (_, road_offset) = project_offset(road.points(), door, work)?;
    let (road_pos, road_direction) = road.points().point_dir_along(road_offset);
    let outward = road_direction.xy().perpendicular();
    let outward = outward * (door.xy() - road_pos.xy()).dot(outward).signum();
    if outward.mag2() == 0.0 {
        return Err(AccessError::NoTruckFit);
    }

    let mut drive = None;
    let mut walk = None;
    for (id, kind) in road.lanes_iter() {
        work.charge(1)?;
        let candidates = match kind {
            LaneKind::Driving => &mut drive,
            LaneKind::Walking => &mut walk,
            // TRAM-AUDIT: reserved transit lanes do not provide building access.
            LaneKind::Biking | LaneKind::Bus | LaneKind::Parking | LaneKind::Rail | LaneKind::Tram => continue,
        };
        let lane = map.get(id).ok_or(AccessError::MissingFrontage)?;
        let (nearest, offset) = project_offset(&lane.points, door, work)?;
        if kind == LaneKind::Walking && (nearest.xy() - road_pos.xy()).dot(outward) <= 0.0 {
            continue;
        }
        let rank = (OrderedFloat(nearest.distance2(door)), id);
        if candidates.as_ref().is_none_or(|(best, _, _)| rank < *best) {
            *candidates = Some((rank, lane, offset));
        }
    }
    let (_, driving, offset) = drive.ok_or(AccessError::NoTruckFit)?;
    let (_, sidewalk, _) = walk.ok_or(AccessError::MissingSidewalk)?;
    let frontage = Frontage {
        road: road.id,
        width: road.width,
        driving,
        sidewalk,
        door,
        outward,
    };
    let parking = sim.read::<ParkingManagement>();
    let traffic = sim.read::<TransportGrid>();
    let accessed_site = match map.project(door, 0.0, ProjectFilter::BUILDING).kind {
        crate::map::ProjectKind::Building(site)
            if map.get(site).is_some_and(|site| site.door_pos == door) =>
        {
            Some(site)
        }
        // The door sits on the building's wall, so the zero-tolerance point
        // projection can miss the building by a rounding error. Find the
        // building whose door this is instead; its own walking corridors
        // must not be blocked by its wall.
        _ => map
            .spatial_map()
            .query_around(door.xy(), 0.5, ProjectFilter::BUILDING)
            .filter_map(|object| match object {
                crate::map::ProjectKind::Building(id) => Some(id),
                _ => None,
            })
            .find(|&site| map.get(site).is_some_and(|site| site.door_pos == door)),
    };
    let mut failure = AccessError::NoTruckFit;
    let (reserved, bay_door) = service_bays.unzip();
    let more = reserved.map_or(0, |reserved| {
        (reserved.exclusive.len() + reserved.shared.len()) / 2
    });
    let additional = (0..more).flat_map(|index| {
        let offset = 60.0 * (index + 1) as f32;
        [-offset, offset]
    });
    let shifts: Vec<f32> = if anchor_away {
        // A multi-bay frontage anchors its first bay at the far end of the
        // walking-reach window. A berth centered on the shared door blocks
        // the corridors and envelopes of every other berth, so the first
        // bay tries the surrounding offsets from the outside in and only
        // then the door itself.
        [-43.0, 43.0, -32.0, 32.0, -16.0, 16.0]
            .into_iter()
            .chain([0.0])
            .chain(additional)
            .collect()
    } else {
        [0.0, -16.0, 16.0, -32.0, 32.0, -43.0, 43.0]
            .into_iter()
            .chain(additional)
            .collect()
    };
    for shift in shifts {
        let mut frontage = frontage;
        if bay_door == Some(ServiceBayDoor::Boarding) && shift != 0.0 {
            // Garbage crews board at the depot. Each bay can use its own
            // sidewalk approach along the same frontage.
            frontage.door += (driving.points.point_dir_along(offset).1 * shift).xy().z0();
        }
        match frontage.preview(&map, &parking, &traffic, offset + shift, work, prove_return) {
            Ok(apron) => {
                if proposed_building.is_some_and(|shape| shape.intersects(&apron.envelope))
                    || reserved.is_some_and(|reserved| {
                        reserved
                            .exclusive
                            .iter()
                            .chain(reserved.shared)
                            .any(|shape| shape.intersects(&apron.envelope))
                    })
                    || map
                        .service_apron_overlaps_metered(&apron.envelope, &mut work.0)
                        .map_err(|_| AccessError::WorkLimit)?
                {
                    failure = AccessError::OccupiedCurb;
                    continue;
                }
                let corridor = walking_corridor(apron.bay, apron.pocket, apron.door);
                map.spatial_map()
                    .reserve_apron_query(corridor.bbox(), &mut work.0)
                    .map_err(|_| AccessError::WorkLimit)?;
                if corridor_clear(&map, accessed_site, corridor)
                    && reserved.is_none_or(|reserved| {
                        !reserved
                            .exclusive
                            .iter()
                            .any(|shape| shape.intersects(&corridor))
                    })
                    && !map
                        .service_apron_overlaps_metered(&corridor, &mut work.0)
                        .map_err(|_| AccessError::WorkLimit)?
                    && map
                        .authorize_land_effects(PreparedEffects::Footprint(&corridor.corners))
                        .is_ok()
                {
                    return Ok(apron);
                }
                failure = AccessError::MissingSidewalk;
            }
            Err(AccessError::WorkLimit) => return Err(AccessError::WorkLimit),
            Err(reason) => failure = reason,
        }
    }
    Err(failure)
}

#[derive(Clone, Copy)]
struct Frontage<'a> {
    road: RoadID,
    width: f32,
    driving: &'a Lane,
    sidewalk: &'a Lane,
    door: Vec3,
    outward: geom::Vec2,
}

impl Frontage<'_> {
    fn preview(
        &self,
        map: &Map,
        parking: &ParkingManagement,
        traffic: &TransportGrid,
        offset: f32,
        work: &mut AccessBudget,
        prove_return: bool,
    ) -> Result<FireApronPreview, AccessError> {
        let lane = self.driving;
        let truck = VehicleKind::Truck;
        let radius = truck.width() * 0.5 + CLEARANCE;
        let apron_length = 4.0 * truck.min_turning_radius();
        let transition = 24.0;
        let entry = offset - transition;
        let exit = offset + transition;
        if entry < radius || exit + radius > lane.points.length() {
            return Err(AccessError::NoTruckFit);
        }
        let (enter_pos, enter_dir) = lane.points.point_dir_along(entry);
        let (leave_pos, leave_dir) = lane.points.point_dir_along(exit);
        let (drive_pos, bay_dir) = lane.points.point_dir_along(offset);
        if enter_dir.dot(bay_dir) < 0.995
            || leave_dir.dot(bay_dir) < 0.995
            || (enter_pos.z - leave_pos.z).abs() > MAX_LOCAL_GRADE
        {
            return Err(AccessError::NoTruckFit);
        }
        let road = map.get(self.road).ok_or(AccessError::MissingFrontage)?;
        let (road_pos, _) = project_offset(road.points(), drive_pos, work)?;
        let bay_pos = road_pos + (self.outward * (self.width * 0.5 + radius)).z0();
        let bay = Transform::new_dir(bay_pos, bay_dir);
        let pocket = bay_pos + (self.outward * (radius + 1.0)).z0();
        let (walk_pos, _) = project_offset(&self.sidewalk.points, pocket, work)?;
        if (self.door.z - pocket.z).abs() > 1.25
            || (walk_pos.z - pocket.z).abs() > MAX_LOCAL_GRADE
            || walk_pos.distance2(pocket) > 100.0
            || self.door.distance2(pocket) > 2500.0
        {
            return Err(AccessError::MissingSidewalk);
        }

        let arrival_sweep = sweep(Transform::new_dir(enter_pos, enter_dir), bay);
        let departure_sweep = sweep(bay, Transform::new_dir(leave_pos, leave_dir));
        let pad = OBB::new(bay_pos.xy(), bay_dir.xy(), apron_length, radius * 2.0);
        let envelope = OBB::new(
            (drive_pos.xy() + pocket.xy()) * 0.5,
            bay_dir.xy(),
            2.0 * (transition + radius),
            drive_pos.xy().distance(pocket.xy()) + 2.0 * radius,
        );
        check_truck_envelope(map, self.road, envelope, work)?;
        let environment = map.environment();
        let dry = |point: Vec3| {
            !environment.is_water(point.xy())
                && environment
                    .height(point.xy())
                    .is_some_and(|z| (z + ROAD_Z_OFFSET - point.z).abs() <= MAX_LOCAL_GRADE)
        };
        for point in pad
            .corners
            .map(|p| p.z(bay_pos.z))
            .into_iter()
            .chain(arrival_sweep)
            .chain(departure_sweep)
            .chain([pocket, walk_pos])
        {
            work.charge(1)?;
            if !dry(point) {
                return Err(AccessError::NoTruckFit);
            }
        }

        for index in 0..=STEPS {
            work.charge(1)?;
            let point = pocket.lerp(self.door, index as f32 / STEPS as f32);
            if !dry(point) {
                return Err(AccessError::MissingSidewalk);
            }
        }
        let intersects_sweep = |pos: Vec3, clearance: f32| {
            [&arrival_sweep, &departure_sweep].into_iter().any(|sweep| {
                sweep.windows(2).any(|pair| {
                    let nearest = Segment3::new(pair[0], pair[1]).project(pos);
                    nearest.distance2(pos) < clearance * clearance
                })
            })
        };
        let bounds = envelope.bbox().expand(4.5);
        for (id, pos) in traffic.query_aabb(bounds.ll, bounds.ur) {
            work.charge(STEPS * 2)?;
            if let Some((_, actor)) = traffic.get(id) {
                if (actor.height - bay_pos.z).abs() <= 1.25
                    && intersects_sweep(pos.z(actor.height), radius + actor.radius)
                {
                    return Err(AccessError::OccupiedCurb);
                }
            }
        }
        let mut parking_displacements = Vec::new();
        if let Some(curb) = road.parking_next_to(lane) {
            for spot in map.apron_spots(curb) {
                work.charge(1)?;
                let Some(geometry) = map.parking.get(spot) else {
                    continue;
                };
                if !bounds.contains(geometry.trans.pos.xy()) {
                    continue;
                }
                work.charge(STEPS * 2)?;
                if intersects_sweep(geometry.trans.pos, radius + VehicleKind::Car.width() * 0.5) {
                    if !parking.is_spot_free(spot) {
                        return Err(AccessError::OccupiedCurb);
                    }
                    parking_displacements.push(spot);
                }
            }
        }

        let anchor = |position: f32| DirectedLaneAnchor {
            lane: lane.id,
            offset_cm: (position * 100.0).round() as u32,
        };
        let arrival = anchor(entry);
        let departure = anchor(exit);
        let return_drive_ms = if prove_return {
            drive_route(map, departure, arrival, work)?.0
        } else {
            0
        };
        Ok(FireApronPreview {
            road: self.road,
            arrival,
            departure,
            bay,
            pocket,
            door: self.door,
            envelope,
            parking_displacements,
            return_drive_ms,
            arrival_sweep,
            departure_sweep,
        })
    }
}

fn project_offset(
    line: &PolyLine3,
    position: Vec3,
    work: &mut AccessBudget,
) -> Result<(Vec3, f32), AccessError> {
    if line.len() < 2 {
        return Err(AccessError::NoTruckFit);
    }
    work.charge(line.len().saturating_mul(2))?;
    let (point, segment) = line.project_segment_2d(position.xy());
    let Some(start) = segment.checked_sub(1) else {
        return Err(AccessError::NoTruckFit);
    };
    let offset = line
        .segments()
        .take(start)
        .map(|edge| edge.src.distance(edge.dst))
        .sum::<f32>()
        + point.distance(line[start]);
    Ok((point, offset))
}

fn sweep(from: Transform, to: Transform) -> [Vec3; STEPS + 1] {
    let tangent = 0.9 * from.pos.distance(to.pos);
    let spline = Spline3 {
        from: from.pos,
        to: to.pos,
        from_derivative: from.dir * tangent,
        to_derivative: to.dir * tangent,
    };
    std::array::from_fn(|i| spline.get(i as f32 / STEPS as f32))
}

pub(crate) fn drive_route(
    map: &Map,
    from: DirectedLaneAnchor,
    to: DirectedLaneAnchor,
    work: &mut AccessBudget,
) -> Result<(u64, Vec<Traversable>), AccessError> {
    DriveSearch::new(from, to).advance(map, work)
}

type SearchNode = (LaneID, bool);
type Predecessor = (u64, SearchNode, TurnID);
type SearchEntry = Reverse<(u64, SearchNode)>;

pub(crate) const MAX_FIRE_ROUTE: usize = 65_536;

#[derive(Serialize, Deserialize)]
pub(crate) struct DriveSearch {
    from: DirectedLaneAnchor,
    to: DirectedLaneAnchor,
    frontier: BinaryHeap<SearchEntry>,
    costs: BTreeMap<LaneID, Predecessor>,
    scan: Option<(u64, SearchNode, usize)>,
    route: Option<(u64, LaneID, Vec<Traversable>)>,
    started: bool,
    #[serde(skip)]
    reconstructed_metres: f32,
}

impl DriveSearch {
    pub(crate) fn new(from: DirectedLaneAnchor, to: DirectedLaneAnchor) -> Self {
        Self {
            from,
            to,
            frontier: BinaryHeap::new(),
            costs: BTreeMap::new(),
            scan: None,
            route: None,
            started: false,
            reconstructed_metres: 0.0,
        }
    }

    pub(super) fn has_cleanup(&self) -> bool {
        !self.costs.is_empty() || !self.frontier.is_empty()
    }

    pub(crate) fn discard_one(&mut self) -> bool {
        self.frontier.pop().is_some()
            || self.costs.pop_first().is_some()
            || self
                .route
                .as_mut()
                .is_some_and(|(_, _, legs)| legs.pop().is_some())
    }

    pub(crate) fn departure(&self) -> DirectedLaneAnchor {
        self.from
    }

    pub(crate) fn matches(&self, from: DirectedLaneAnchor, to: DirectedLaneAnchor) -> bool {
        self.from == from && self.to == to
    }

    pub(crate) fn valid_on(&self, map: &Map) -> bool {
        let driving = |id| {
            map.get(id)
                .is_some_and(|lane: &Lane| lane.kind == LaneKind::Driving)
        };
        let anchor_valid = |anchor: DirectedLaneAnchor| {
            map.get(anchor.lane).is_some_and(|lane| {
                lane.kind == LaneKind::Driving
                    && anchor.offset_cm as f32 / 100.0 <= lane.points.length()
            })
        };
        anchor_valid(self.from)
            && anchor_valid(self.to)
            && self.costs.len() <= map.lanes().len()
            && self.frontier.iter().all(|entry| driving(entry.0 .1 .0))
            && self.costs.iter().all(|(&dst, &(_, (src, _), turn))| {
                driving(src)
                    && driving(dst)
                    && turn.src == src
                    && turn.dst == dst
                    && map
                        .get(turn.parent)
                        .and_then(|junction| junction.find_turn(turn))
                        .is_some()
            })
            && self.scan.is_none_or(|(_, (lane, _), index)| {
                map.get(lane)
                    .and_then(|lane| map.get(lane.dst))
                    .is_some_and(|junction| index <= junction.turns().len())
            })
            && self.route.as_ref().is_none_or(|(_, lane, route)| {
                driving(*lane)
                    && route.len() <= MAX_FIRE_ROUTE
                    && route.iter().all(|leg| leg.raw_points(map).is_some())
            })
    }

    pub(crate) fn advance(
        &mut self,
        map: &Map,
        work: &mut AccessBudget,
    ) -> Result<(u64, Vec<Traversable>), AccessError> {
        self.advance_route(map, work, false, None)
    }

    pub(super) fn advance_avoiding(
        &mut self,
        map: &Map,
        work: &mut AccessBudget,
        rejected: Option<TurnID>,
    ) -> Result<(u64, Vec<Traversable>), AccessError> {
        self.advance_route(map, work, false, rejected)
    }

    pub(super) fn advance_measured(
        &mut self,
        map: &Map,
        work: &mut AccessBudget,
    ) -> Result<(u64, f32, Vec<Traversable>), AccessError> {
        let (ms, reversed) = self.advance_route(map, work, true, None)?;
        let start = self.from.offset_cm as f32 / 100.0;
        let end = self.to.offset_cm as f32 / 100.0;
        let metres = if reversed.is_empty() {
            end - start
        } else {
            let lane = map.get(self.from.lane).ok_or(AccessError::NoReturnLoop)?;
            lane.points.length() - start + end + self.reconstructed_metres
        };
        Ok((ms, metres, reversed))
    }

    pub(super) fn restore_distance(&mut self, map: &Map) {
        // The serialized reconstruction already contains the measured pieces.
        if let Some((_, _, route)) = &self.route {
            self.reconstructed_metres = route
                .iter()
                .skip(1)
                .map(|piece| piece_length(map, piece))
                .sum();
        }
    }

    fn advance_route(
        &mut self,
        map: &Map,
        work: &mut AccessBudget,
        measure_distance: bool,
        rejected: Option<TurnID>,
    ) -> Result<(u64, Vec<Traversable>), AccessError> {
        let start = map.get(self.from.lane).ok_or(AccessError::NoReturnLoop)?;
        let end = map.get(self.to.lane).ok_or(AccessError::NoReturnLoop)?;
        let from_m = self.from.offset_cm as f32 / 100.0;
        let to_m = self.to.offset_cm as f32 / 100.0;
        if from_m > start.points.length()
            || to_m > end.points.length()
            || start.kind != LaneKind::Driving
            || end.kind != LaneKind::Driving
        {
            return Err(AccessError::NoReturnLoop);
        }
        let speed = |lane: &Lane| lane.speed_limit * VehicleKind::Truck.speed_factor();
        let lane_ms = |meters: f32, speed: f32| (1000.0 * meters.max(0.0) / speed).ceil() as u64;
        let driving = |kind| Traversable::new(kind, TraverseDirection::Forward);
        if self.from.lane == self.to.lane && from_m <= to_m {
            return Ok((lane_ms(to_m - from_m, speed(start)), vec![]));
        }
        let initial = (self.from.lane, true);
        if !self.started {
            let tail = lane_ms(start.points.length() - from_m, speed(start));
            self.frontier.push(Reverse((tail, initial)));
            self.started = true;
        }
        loop {
            if let Some((ms, cursor, route)) = &mut self.route {
                let include_lane = !route.is_empty();
                let distance_work = if measure_distance {
                    1 + usize::from(include_lane)
                } else {
                    0
                };
                work.charge(1 + distance_work)?;
                if route.len() >= MAX_FIRE_ROUTE {
                    return Err(AccessError::NoReturnLoop);
                }
                let &(_, previous, turn) =
                    self.costs.get(cursor).ok_or(AccessError::NoReturnLoop)?;
                let lane = driving(TraverseKind::Lane(*cursor));
                let turn = driving(TraverseKind::Turn(turn));
                if measure_distance {
                    // The destination lane contributes only its anchor offset.
                    if include_lane {
                        self.reconstructed_metres += piece_length(map, &lane);
                    }
                    self.reconstructed_metres += piece_length(map, &turn);
                }
                route.push(lane);
                route.push(turn);
                if previous == initial {
                    return Ok((*ms, std::mem::take(route)));
                }
                *cursor = previous.0;
                continue;
            }
            if let Some((ms, (id, first), index)) = self.scan {
                let lane = map.get(id).ok_or(AccessError::NoReturnLoop)?;
                let junction = map.get(lane.dst).ok_or(AccessError::NoReturnLoop)?;
                let Some(turn) = junction.turns().nth(index) else {
                    self.scan = None;
                    continue;
                };
                work.charge(1)?;
                self.scan = Some((ms, (id, first), index + 1));
                if turn.id.src != id || turn.id.bidirectional || turn.kind != TurnKind::Driving
                    || rejected == Some(turn.id)
                {
                    continue;
                }
                let Some(next) = map
                    .get(turn.id.dst)
                    .filter(|next| next.kind == LaneKind::Driving)
                else {
                    continue;
                };
                let distance = if next.id == self.to.lane {
                    to_m
                } else {
                    next.points.length()
                };
                if !crate::transportation::junction_admission::feasible_exit(
                    map, next, distance, next.id == self.to.lane, VehicleKind::Truck.width(),
                ) {
                    continue;
                }
                let cost = ms
                    .saturating_add(lane_ms(turn.points.length(), speed(lane).min(speed(next))))
                    .saturating_add(lane_ms(distance, speed(next)));
                if self
                    .costs
                    .get(&next.id)
                    .is_none_or(|&(old, _, _)| cost < old)
                {
                    self.costs.insert(next.id, (cost, (id, first), turn.id));
                    self.frontier.push(Reverse((cost, (next.id, false))));
                }
                continue;
            }

            work.charge(1)?;
            let Reverse((ms, (id, first))) =
                self.frontier.pop().ok_or(AccessError::NoReturnLoop)?;
            if !first && self.costs.get(&id).is_none_or(|&(best, _, _)| best != ms) {
                continue;
            }
            if !first && id == self.to.lane {
                self.route = Some((ms, id, Vec::new()));
            } else {
                self.scan = Some((ms, (id, first), 0));
            }
        }
    }
}

fn piece_length(map: &Map, piece: &Traversable) -> f32 {
    piece.raw_points(map).map_or(0.0, |points| points.length())
}

pub(crate) fn current_anchor(
    map: &Map,
    lane: LaneID,
    position: Vec3,
) -> Option<DirectedLaneAnchor> {
    let lane = map.get(lane)?;
    let (nearest, offset) =
        project_offset(&lane.points, position, &mut AccessBudget(APRON_WORK)).ok()?;
    (nearest.distance2(position) <= 2.25).then_some(DirectedLaneAnchor {
        lane: lane.id,
        offset_cm: (offset * 100.0).round() as u32,
    })
}
