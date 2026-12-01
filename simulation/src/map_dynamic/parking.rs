use super::itinerary::RerouteFailures;
use crate::map::{
    Building, BuildingID, BuildingKind, Lane, LaneKind, Map, ParkingSpot, ParkingSpotID,
    ParkingSpots, RoadID,
};
use crate::souls::service_dispatch::ServiceCurbOwner;
use common::saveload::{Bincode, Encoder};
use common::AccessCmp;
use geom::Vec3;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::option::Option::None;

pub(crate) const NEAR_PARKING_RADIUS: f32 = 100.0;

/// A freight bay lies at most this far from the door of the building it
/// serves. A lot can leave the door a good way from the street; the curb search
/// a bay replaces had no limit and parked trucks hundreds of metres away.
pub(crate) const BAY_RADIUS: f32 = 150.0;
/// Bays one building can hold.
const BAY_LIMIT: usize = 8;
const BAY_SITE_LIMIT: usize = 65_536;
/// Curb inspections a claim may spend looking for bays.
const BAY_CLAIM_WORK: usize = 512;
/// Bays a building may add, above what it is meant to hold, when its trucks find
/// every bay busy.
const BAY_EXTRA: usize = 2;

#[derive(Debug, Serialize, Deserialize)]
#[repr(transparent)]
pub struct SpotReservation(ParkingSpotID);


#[derive(Default, Serialize, Deserialize)]
pub struct ParkingManagement {
    reserved_spots: BTreeSet<ParkingSpotID>,
    #[serde(skip)]
    service_spots: BTreeMap<ParkingSpotID, ServiceCurbOwner>,
    #[serde(skip)]
    tagged: bool,
    #[serde(skip)]
    masked_spots: BTreeMap<ParkingSpotID, u32>,
    #[serde(skip)]
    pub(crate) reroute_failures: RerouteFailures,
    #[serde(skip)]
    search_observations: ParkingSearchObservations,
    /// Curb bays kept for the trucks of a freight building, nearest its door
    /// first. Saved after the service curb.
    #[serde(skip)]
    bays: BTreeMap<BuildingID, Vec<ParkingSpotID>>,
    #[serde(skip)]
    bay_owner: BTreeMap<ParkingSpotID, BuildingID>,
    #[serde(skip)]
    bay_stats: BayStats,
}

/// Where freight trucks looked for a spot since the game started or was loaded:
/// parks reserved in a bay, and attempts on the curb, retries included.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BayStats {
    pub bay: u64,
    pub curb: u64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ParkingSearchStats {
    pub attempts: u64,
    pub exhausted: u64,
    pub other_road: u64,
}

#[derive(Default)]
struct ParkingSearchObservations {
    map_identity: u64,
    roads: BTreeMap<RoadID, ParkingSearchStats>,
}

#[derive(Copy, Clone, Debug, Serialize, Deserialize)]
pub enum ParkingReserveError {
    FindingNearestLane,
    FetchingLaneData,
    NoSpotFoundAfterSearch,
}

impl ParkingManagement {
    pub(crate) fn watch_search(&mut self, map: &Map, road: RoadID) -> bool {
        if self.search_observations.map_identity != map.identity() {
            self.search_observations = ParkingSearchObservations {
                map_identity: map.identity(),
                ..Default::default()
            };
        }
        let roads = &mut self.search_observations.roads;
        if roads.len() >= 16 || roads.contains_key(&road) {
            return false;
        }
        roads.insert(road, ParkingSearchStats::default());
        true
    }

    pub(crate) fn unwatch_search(&mut self, road: RoadID) {
        self.search_observations.roads.remove(&road);
    }

    pub(crate) fn search_stats(&self, map: &Map, road: RoadID) -> Option<ParkingSearchStats> {
        if self.search_observations.map_identity != map.identity() {
            return None;
        }
        self.search_observations.roads.get(&road).copied()
    }

    #[allow(unknown_lints)]
    #[allow(clippy::forget_non_drop)]
    pub fn free(&mut self, spot: SpotReservation) {
        if !self.reserved_spots.remove(&spot.0) {
            log::warn!("{:?} wasn't reserved", spot.0);
        }
        std::mem::forget(spot);
    }

    pub fn is_free(&self, spot: SpotReservation) -> bool {
        self.is_spot_free(spot.0)
    }

    pub fn is_spot_free(&self, spot: ParkingSpotID) -> bool {
        self.is_unreserved(spot) && !self.is_masked(spot)
    }

    /// Whether a vehicle that has no claim on the spot may take it. A curb
    /// spot kept as a freight bay is for the trucks of its building.
    pub(crate) fn is_curb_open(&self, spot: ParkingSpotID) -> bool {
        self.is_spot_free(spot) && !self.bay_owner.contains_key(&spot)
    }

    #[cfg(test)]
    pub(crate) fn bay_owner(&self, spot: ParkingSpotID) -> Option<BuildingID> {
        self.bay_owner.get(&spot).copied()
    }

    pub(crate) fn bays_of(&self, building: BuildingID) -> &[ParkingSpotID] {
        self.bays.get(&building).map_or(&[], Vec::as_slice)
    }

    pub fn bay_stats(&self) -> BayStats {
        self.bay_stats
    }

    /// The curb bays `building` holds for its trucks, and how many of them are free.
    pub fn bay_summary(&self, building: BuildingID) -> (usize, usize) {
        let bays = self.bays_of(building);
        let free = bays.iter().filter(|&&spot| self.is_spot_free(spot)).count();
        (bays.len(), free)
    }

    /// For each building that keeps bays: how many it holds and how many are free.
    pub fn bay_report(&self) -> Vec<(BuildingID, usize, usize)> {
        self.bays
            .iter()
            .map(|(&building, spots)| {
                let free = spots
                    .iter()
                    .filter(|&&spot| self.is_spot_free(spot))
                    .count();
                (building, spots.len(), free)
            })
            .collect()
    }

    pub(crate) fn is_masked(&self, spot: ParkingSpotID) -> bool {
        self.masked_spots.contains_key(&spot)
    }

    pub(crate) fn is_unreserved(&self, spot: ParkingSpotID) -> bool {
        !self.reserved_spots.contains(&spot) && !self.service_spots.contains_key(&spot)
    }

    pub(crate) fn save(&self, mut output: &mut dyn std::io::Write) -> std::io::Result<()> {
        Bincode::encode_writer(self, &mut output)?;
        Bincode::encode_writer(&self.service_spots, &mut output)?;
        // Appended last, and only when a building holds a bay: a game without
        // freight bays saves what it always did.
        if !self.bays.is_empty() {
            Bincode::encode_writer(&self.bays, output)?;
        }
        Ok(())
    }

    pub(crate) fn load(mut input: &[u8]) -> std::io::Result<Self> {
        let mut parking: Self = Bincode::decode_reader(&mut input)?;
        if !input.is_empty() {
            parking.service_spots = Bincode::decode_reader(&mut input)?;
            parking.tagged = true;
        }
        if !input.is_empty() {
            let bays: BTreeMap<BuildingID, Vec<ParkingSpotID>> =
                Bincode::decode_reader(&mut input)?;
            if !input.is_empty() {
                return Err(std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    "trailing parking data",
                ));
            }
            parking.restore_bays(bays)?;
        }
        Ok(parking)
    }

    fn restore_bays(
        &mut self,
        bays: BTreeMap<BuildingID, Vec<ParkingSpotID>>,
    ) -> std::io::Result<()> {
        let invalid = |what| std::io::Error::new(std::io::ErrorKind::InvalidData, what);
        if bays.len() > BAY_SITE_LIMIT {
            return Err(invalid("too many freight bay sites"));
        }
        for (&building, spots) in &bays {
            if spots.is_empty() || spots.len() > BAY_LIMIT {
                return Err(invalid("a building holds too many or no freight bays"));
            }
            for &spot in spots {
                if self.bay_owner.insert(spot, building).is_some() {
                    return Err(invalid("a curb spot is a bay twice"));
                }
            }
        }
        self.bays = bays;
        Ok(())
    }

    pub(crate) fn restore_service_curb(
        &mut self,
        expected: BTreeMap<ParkingSpotID, ServiceCurbOwner>,
        world: &crate::World,
    ) -> Result<(), &'static str> {
        if self.tagged && self.service_spots != expected {
            return Err("service curb ownership does not match fire aprons");
        }
        if expected.is_empty() {
            return Ok(());
        }
        if expected.keys().any(|spot| self.tagged == self.reserved_spots.contains(spot))
            || world.vehicles.values().any(|vehicle| {
                use crate::transportation::VehicleState::*;
                match &vehicle.vehicle.state {
                    Parked(spot) | RoadToPark(_, _, spot) | ReturningToDepot { spot, .. } =>
                        expected.contains_key(&spot.id()),
                    _ => false,
                }
            })
            || world.humans.values().any(|human| human.router.has_reserved_spot(|spot|
                expected.contains_key(&spot)))
        {
            return Err("service curb conflicts with ordinary parking");
        }
        if !self.tagged {
            for spot in expected.keys() {
                self.reserved_spots.remove(spot);
            }
            self.service_spots = expected;
        }
        self.tagged = true;
        Ok(())
    }

    pub(crate) fn reserve_service_curb(
        &mut self,
        owner: ServiceCurbOwner,
        spots: &[ParkingSpotID],
    ) -> bool {
        if spots.iter().any(|&spot| !self.is_spot_free(spot)) {
            return false;
        }
        self.service_spots.extend(spots.iter().map(|&spot| (spot, owner)));
        true
    }

    pub(crate) fn release_service_curb(&mut self, owner: ServiceCurbOwner, spots: &[ParkingSpotID]) {
        for spot in spots {
            if self.service_spots.get(spot) == Some(&owner) {
                self.service_spots.remove(spot);
            }
        }
    }

    pub(crate) fn reserve_exact(&mut self, spot: ParkingSpotID) -> Option<SpotReservation> {
        (self.is_curb_open(spot) && self.reserved_spots.insert(spot))
            .then_some(SpotReservation(spot))
    }

    pub(crate) fn property_curb_candidates(
        &self,
        map: &Map,
        near: Vec3,
        remaining: &mut usize,
    ) -> (Vec<ParkingSpotID>, Vec<ParkingSpotID>) {
        self.curb_candidates(map, near, remaining, false)
    }

    /// Curb spots around `near`, nearest first on each lane. `held` also lists
    /// spots a vehicle holds; spots kept as bays, covered by a driveway or kept
    /// for a service are never listed.
    fn curb_candidates(
        &self,
        map: &Map,
        near: Vec3,
        remaining: &mut usize,
        held: bool,
    ) -> (Vec<ParkingSpotID>, Vec<ParkingSpotID>) {
        use ordered_float::OrderedFloat;
        if *remaining == 0 {
            return (Vec::new(), Vec::new());
        }
        let radius = 400.0_f32;
        let mut lanes = Vec::new();
        let mut inspections = 48;
        let projection_limit = (*remaining).min(192);
        let mut projection_work = projection_limit;
        for hit in map
            .spatial_map()
            .parking_roads(near.xy(), radius)
            .take(16)
        {
            let Some(left) = projection_work.checked_sub(1) else {
                break;
            };
            projection_work = left;
            inspections -= 1;
            let Some(road) = map.get(hit) else { continue };
            for (lane, kind) in road.lanes_iter() {
                let Some(left) = projection_work.checked_sub(1) else {
                    break;
                };
                projection_work = left;
                if kind != LaneKind::Parking {
                    continue;
                }
                if let Some(spots) = map.parking.curb_spots_near(
                    &map.lanes()[lane],
                    near,
                    &mut projection_work,
                ) {
                    lanes.push(spots);
                }
            }
        }
        *remaining -= projection_limit - projection_work;
        // Interleave lanes so a full stretch of curb cannot consume the whole
        // inspection allowance before a different street is even considered.
        let mut curb = Vec::new();
        let mut street = Vec::new();
        while inspections > 0 && *remaining > 0 && !lanes.is_empty() {
            lanes.retain_mut(|spots| {
                if inspections == 0 || *remaining == 0 {
                    return false;
                }
                let Some(spot) = spots.next() else {
                    return false;
                };
                inspections -= 1;
                *remaining -= 1;
                let bay = map.parking.get(spot).unwrap();
                let distance = bay.trans.pos.distance2(near);
                let available = if held {
                    !self.is_masked(spot)
                        && !self.service_spots.contains_key(&spot)
                        && !self.bay_owner.contains_key(&spot)
                } else {
                    self.is_curb_open(spot)
                };
                if distance <= radius.powi(2) && (bay.trans.pos.z - near.z).abs() < 4.0 && available
                {
                    let candidates = if distance <= NEAR_PARKING_RADIUS.powi(2) {
                        &mut curb
                    } else {
                        &mut street
                    };
                    candidates.push((OrderedFloat(distance), spot, bay.parent));
                }
                true
            });
        }
        let ranked = |mut candidates: Vec<_>| {
            const LIMIT: usize = 8;
            candidates.sort_unstable();
            candidates.dedup();
            let mut lanes = BTreeSet::new();
            let mut first = Vec::new();
            let mut rest = Vec::new();
            for (_, spot, lane) in candidates {
                // A run of bays on an unreachable approach must not crowd out
                // the other direction before the feasibility checks begin.
                if lanes.insert(lane) {
                    first.push(spot);
                    if first.len() == LIMIT {
                        break;
                    }
                } else {
                    rest.push(spot);
                }
            }
            first.extend(rest.into_iter().take(LIMIT - first.len()));
            first
        };
        (ranked(curb), ranked(street))
    }

    pub(crate) fn mask(&mut self, spot: ParkingSpotID) {
        *self.masked_spots.entry(spot).or_default() += 1;
    }

    pub(crate) fn unmask(&mut self, spot: ParkingSpotID) {
        if let std::collections::btree_map::Entry::Occupied(mut count) =
            self.masked_spots.entry(spot)
        {
            *count.get_mut() -= 1;
            if *count.get() == 0 {
                count.remove();
            }
        }
    }

    pub fn reserve_random_free_spot(
        &mut self,
        spots: &ParkingSpots,
        rng: u64,
    ) -> Option<SpotReservation> {
        for i_try in 0..3 {
            let Some(spot) = spots.random_spot(rng.wrapping_add(i_try)) else {
                continue;
            };
            if self.is_curb_open(spot) && self.reserved_spots.insert(spot) {
                return Some(SpotReservation(spot));
            }
        }
        None
    }

    pub fn reserve_near(
        &mut self,
        near: Vec3,
        map: &Map,
    ) -> Result<SpotReservation, ParkingReserveError> {
        self.reserve_near_inner(near, map, None, 7)
    }

    pub fn reserve_near_radius(
        &mut self,
        near: Vec3,
        map: &Map,
        radius: f32,
    ) -> Result<SpotReservation, ParkingReserveError> {
        self.reserve_near_inner(near, map, Some(radius), usize::MAX)
    }

    fn reserve_near_inner(
        &mut self,
        near: Vec3,
        map: &Map,
        radius: Option<f32>,
        depth: usize,
    ) -> Result<SpotReservation, ParkingReserveError> {
        use ParkingReserveError as E;
        let lane = map
            .nearest_lane(near, LaneKind::Driving, radius)
            .ok_or(E::FindingNearestLane)?;
        let lane = map.lanes().get(lane).ok_or(E::FetchingLaneData)?;
        let start_road = lane.parent;
        let mut observation = if self.search_observations.map_identity == map.identity() {
            self.search_observations.roads.get_mut(&start_road)
        } else {
            None
        };
        if let Some(stats) = observation.as_deref_mut() {
            stats.attempts = stats.attempts.saturating_add(1);
        }

        let idget = |l: &Lane| l.id;
        let max_dist2 = radius.map(|radius| radius * radius);

        let mut potential = BTreeSet::new();
        potential.insert(AccessCmp(lane, idget));
        let mut next = BTreeSet::new();
        let mut visited = BTreeSet::new();
        let intersections = map.intersections();
        let roads = map.roads();
        for _ in 0..depth {
            if potential.is_empty() {
                break;
            }
            for lane in potential.iter() {
                let lane = lane.0;
                if !visited.insert(lane.id)
                    || max_dist2.is_some_and(|max| {
                        lane.points.project_2d(near.xy()).xy().distance2(near.xy()) > max
                    })
                {
                    continue;
                }

                let inter_dst = unwrap_or!(intersections.get(lane.dst), continue);
                let inter_src = unwrap_or!(intersections.get(lane.src), continue);

                next.extend(
                    inter_dst
                        .turns_from(lane.id)
                        .flat_map(|(turn, _)| Some(AccessCmp(map.lanes().get(turn.dst)?, idget))),
                );

                next.extend(
                    inter_src
                        .turns_to(lane.id)
                        .flat_map(|(turn, _)| Some(AccessCmp(map.lanes().get(turn.src)?, idget))),
                );

                let parent = unwrap_or!(roads.get(lane.parent), continue);
                let plane = unwrap_or!(parent.parking_next_to(lane), continue);

                if let Some(p_iter) = map.parking.closest_spots(plane, near) {
                    for spot in p_iter {
                        if max_dist2.is_none_or(|max| {
                            map.parking
                                .get(spot)
                                .is_some_and(|data| data.trans.pos.xy().distance2(near.xy()) <= max)
                        }) && !self.masked_spots.contains_key(&spot)
                            && !self.service_spots.contains_key(&spot)
                            && !self.bay_owner.contains_key(&spot)
                            && self.reserved_spots.insert(spot)
                        {
                            if let Some(stats) = observation {
                                if lane.parent != start_road {
                                    stats.other_road = stats.other_road.saturating_add(1);
                                }
                            }
                            return Ok(SpotReservation(spot));
                        }
                    }
                }
            }
            std::mem::swap(&mut potential, &mut next);
            next.clear();
        }
        if let Some(stats) = observation {
            stats.exhausted = stats.exhausted.saturating_add(1);
        }
        Err(E::NoSpotFoundAfterSearch)
    }
}

/// How a building takes part in road freight, for its curb bays.
#[derive(Clone, Copy, PartialEq, Eq)]
enum FreightRole {
    /// Does not send or take road freight.
    None,
    /// Takes road freight but sends none, like a store or a plant.
    Receiver,
    /// Owns trucks: a depot, a warehouse or a producer.
    Fleet {
        trucks: usize,
        depot: bool,
    },
    Station,
}

fn freight_role(kind: BuildingKind) -> FreightRole {
    match kind {
        BuildingKind::GoodsCompany(id) => {
            if prototypes::try_prototypes().is_none() {
                return FreightRole::None;
            }
            let Some(proto) = prototypes::try_prototype(id) else {
                return FreightRole::None;
            };
            let trucks = proto.n_trucks as usize;
            if proto.storage.is_some() {
                return FreightRole::Fleet {
                    trucks,
                    depot: true,
                };
            }
            if trucks > 0 {
                return FreightRole::Fleet {
                    trucks,
                    depot: false,
                };
            }
            let takes_freight = proto
                .recipe
                .as_ref()
                .is_some_and(|recipe| !recipe.consumption.is_empty());
            if takes_freight {
                FreightRole::Receiver
            } else {
                FreightRole::None
            }
        }
        BuildingKind::RailFreightStation(_) => FreightRole::Station,
        _ => FreightRole::None,
    }
}

/// Whether a building keeps curb bays at all: it sends or takes road freight.
pub(crate) fn freight_bays_eligible(kind: BuildingKind) -> bool {
    freight_role(kind) != FreightRole::None
}

/// The curb bays a building claims as it opens: one for a truck calling and one
/// for each of its own trucks that is back, up to three for a depot and two for
/// a producer. A freight station keeps two. A building that only takes road
/// freight claims none: the curb it has is enough until a truck finds no spot,
/// and then it claims bays (see `reserve_freight_curb`).
pub(crate) fn freight_bays_wanted(kind: BuildingKind) -> usize {
    match freight_role(kind) {
        FreightRole::None | FreightRole::Receiver => 0,
        FreightRole::Fleet { trucks, depot } => trucks.min(if depot { 3 } else { 2 }) + 1,
        FreightRole::Station => 2,
    }
}

/// The most bays a building keeps: what it claims as it opens, or one, and a few
/// more added on demand.
fn freight_bays_ceiling(kind: BuildingKind) -> usize {
    (freight_bays_wanted(kind).max(1) + BAY_EXTRA).min(BAY_LIMIT)
}

/// Whether a truck on the road network can drive to the curb bay and out of it
/// again: the bay's approach and the building's own road share a driving
/// component. This is the check the freight planner makes for a door.
fn truck_reaches_bay(map: &Map, site: &Building, spot: ParkingSpotID) -> bool {
    let Some(connected) = site.connected_road.and_then(|road| map.get(road)) else {
        return false;
    };
    let Some(component) = map
        .parking_to_drive_pos(spot)
        .and_then(|pos| map.nearest_lane(pos, LaneKind::Driving, None))
        .and_then(|lane| map.driving_component(lane))
    else {
        return false;
    };
    connected
        .lanes_iter()
        .any(|(lane, _)| map.driving_component(lane) == Some(component))
}

impl ParkingManagement {
    fn bay_usable(&self, map: &Map, spot: ParkingSpotID, door: Vec3) -> bool {
        map.parking.get(spot).is_some_and(|bay| {
            bay.trans.pos.distance(door) <= BAY_RADIUS && (bay.trans.pos.z - door.z).abs() < 4.0
        }) && !self.is_masked(spot)
            && !self.service_spots.contains_key(&spot)
    }

    /// Brings the bays of `building` to `wanted`: spots that no longer exist,
    /// moved away, or were taken by a driveway or a service are given up, and
    /// curb spots near the door that a truck can reach are claimed for the rest,
    /// free ones first. A spot a car holds is claimed too and is the truck's once
    /// the car leaves. Bays added on demand (see `reserve_freight_curb`) stay, up
    /// to a few above `wanted`. Returns the bays the building holds now.
    pub(crate) fn sync_bays(&mut self, map: &Map, building: BuildingID, wanted: usize) -> usize {
        let Some(site) = map.get(building) else {
            self.release_bays(building);
            return 0;
        };
        let door = site.door_pos;
        let wanted = wanted.min(BAY_LIMIT);
        let held = self.bays.remove(&building).unwrap_or_default();
        let (mut kept, given_up): (Vec<_>, Vec<_>) = held
            .into_iter()
            .partition(|&spot| self.bay_usable(map, spot, door));
        for spot in given_up {
            self.bay_owner.remove(&spot);
        }
        while kept.len() > freight_bays_ceiling(site.kind) {
            if let Some(spot) = kept.pop() {
                self.bay_owner.remove(&spot);
            }
        }
        // A spot a car holds is claimed too: the bay is the truck's once the car
        // leaves, and a crowded curb never frees a spot near the door for anyone
        // else.
        self.claim_bays(map, site, &mut kept, wanted, true);
        let count = kept.len();
        if count > 0 {
            self.bays.insert(building, kept);
        }
        count
    }

    /// Claims curb spots near the door of `site` until `kept` holds `target`:
    /// the free ones first, nearest first and a little preferring the building's
    /// own street, then, if `held` allows, those a car holds.
    fn claim_bays(
        &mut self,
        map: &Map,
        site: &Building,
        kept: &mut Vec<ParkingSpotID>,
        target: usize,
        held: bool,
    ) {
        if kept.len() >= target {
            return;
        }
        let door = site.door_pos;
        let mut work = BAY_CLAIM_WORK;
        let (curb, street) = self.curb_candidates(map, door, &mut work, held);
        let mut candidates: Vec<_> = curb
            .into_iter()
            .chain(street)
            .filter_map(|spot| {
                let bay = map.parking.get(spot)?;
                let distance = bay.trans.pos.distance(door);
                let own_road =
                    map.lanes().get(bay.parent).map(|lane| lane.parent) == site.connected_road;
                let score = distance + if own_road { 0.0 } else { 30.0 };
                (distance <= BAY_RADIUS).then_some((
                    !self.is_spot_free(spot),
                    ordered_float::OrderedFloat(score),
                    spot,
                ))
            })
            .collect();
        candidates.sort_unstable();
        for (_, _, spot) in candidates {
            if kept.len() == target {
                break;
            }
            if truck_reaches_bay(map, site, spot) && self.bay_owner.insert(spot, site.id).is_none()
            {
                kept.push(spot);
            }
        }
    }

    /// One more bay for `building`, near its door, when its trucks found every
    /// bay busy or no curb: at most `BAY_EXTRA` above what it is meant to hold.
    /// `held` lets it claim a spot a car holds when no spot is free.
    fn grow_bays(&mut self, map: &Map, building: BuildingID, held: bool) -> bool {
        let Some(site) = map.get(building) else {
            return false;
        };
        if !freight_bays_eligible(site.kind) {
            return false;
        }
        let mut kept = self.bays.remove(&building).unwrap_or_default();
        let target = kept.len() + 1;
        let mut grown = false;
        if kept.len() < freight_bays_ceiling(site.kind) {
            self.claim_bays(map, site, &mut kept, target, false);
            if kept.len() < target && held {
                self.claim_bays(map, site, &mut kept, target, true);
            }
            grown = kept.len() == target;
        }
        if !kept.is_empty() {
            self.bays.insert(building, kept);
        }
        grown
    }

    pub(crate) fn release_bays(&mut self, building: BuildingID) {
        for spot in self.bays.remove(&building).unwrap_or_default() {
            self.bay_owner.remove(&spot);
        }
    }

    /// Gives up the bays of buildings that are gone or no longer need any.
    pub(crate) fn prune_bays(&mut self, map: &Map) {
        let stale: Vec<_> = self
            .bays
            .keys()
            .copied()
            .filter(|&building| {
                map.get(building)
                    .is_none_or(|site| !freight_bays_eligible(site.kind))
            })
            .collect();
        for building in stale {
            self.release_bays(building);
        }
    }

    /// A free bay of `building`. A truck of the building's own, coming home,
    /// leaves the last free bay for a truck calling there.
    pub(crate) fn reserve_bay(
        &mut self,
        map: &Map,
        building: BuildingID,
        own: bool,
    ) -> Option<SpotReservation> {
        let mut free =
            self.bays.get(&building)?.iter().copied().filter(|&spot| {
                self.is_spot_free(spot) && map.parking_to_drive_pos(spot).is_some()
            });
        let spot = free.next()?;
        if own && free.next().is_none() {
            return None;
        }
        self.reserved_spots
            .insert(spot)
            .then_some(SpotReservation(spot))
    }

    /// The curb for a freight truck that calls at `building`: one of its bays
    /// when one is free, otherwise the nearest curb to `near`. `own` marks a
    /// truck of the building itself.
    ///
    /// A building whose bays are all busy claims one more for a truck calling,
    /// and a building that finds no curb for it claims a bay, even a spot a car
    /// holds, which is the truck's once the car leaves.
    pub(crate) fn reserve_freight_curb(
        &mut self,
        map: &Map,
        building: Option<BuildingID>,
        near: Vec3,
        own: bool,
    ) -> Result<SpotReservation, ParkingReserveError> {
        if let Some(building) = building {
            // A building that holds none yet (an older save, a curb that was
            // full) claims what it should before its first truck looks.
            if self.bays_of(building).is_empty() {
                if let Some(site) = map.get(building) {
                    let wanted = freight_bays_wanted(site.kind);
                    if wanted > 0 {
                        self.sync_bays(map, building, wanted);
                    }
                }
            }
            let mut spot = self.reserve_bay(map, building, own);
            if spot.is_none() && !own && !self.bays_of(building).is_empty() {
                if self.grow_bays(map, building, false) {
                    spot = self.reserve_bay(map, building, own);
                }
            }
            if let Some(spot) = spot {
                self.bay_stats.bay += 1;
                return Ok(spot);
            }
        }
        self.bay_stats.curb += 1;
        let reserved = self.reserve_near(near, map);
        if let (Err(_), Some(building), false) = (&reserved, building, own) {
            self.grow_bays(map, building, true);
        }
        reserved
    }
}

impl SpotReservation {
    pub(crate) fn id(&self) -> ParkingSpotID {
        self.0
    }

    pub fn exists(&self, spots: &ParkingSpots) -> bool {
        spots.contains(self.0)
    }

    pub fn get<'a>(&self, spots: &'a ParkingSpots) -> Option<&'a ParkingSpot> {
        spots.get(self.0)
    }

    pub fn park_pos(&self, map: &Map) -> Option<Vec3> {
        map.parking_to_drive_pos(self.0)
    }
}
