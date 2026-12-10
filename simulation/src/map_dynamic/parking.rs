use super::itinerary::RerouteFailures;
use super::{router::can_drive_to_lane, BuildingInfos};
use crate::map::{
    Building, BuildingID, BuildingKind, Lane, LaneKind, Map, ParkingSpot, ParkingSpotID,
    ParkingSpots, RoadID,
};
use crate::services::claims::ServiceCurbOwner;
use crate::transportation::VehicleState;
use crate::world_command::Rejection;
use crate::{CompanyID, SoulID, VehicleEnt, VehicleID, World};
use common::saveload::{Bincode, Encoder};
use common::{AccessCmp, FastMap};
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
/// Curb inspections a claim may spend looking for bays.
const BAY_CLAIM_WORK: usize = 512;
/// Bays a building may add, above what it is meant to hold, when its trucks find
/// every bay busy.
const BAY_EXTRA: usize = 2;
const BAY_IDLE_PERIOD: u64 = prototypes::TICKS_PER_HOUR;

#[derive(Debug, Serialize, Deserialize)]
#[repr(transparent)]
pub struct SpotReservation(ParkingSpotID);


#[derive(Default, Serialize, Deserialize)]
pub struct ParkingManagement {
    reserved_spots: BTreeSet<ParkingSpotID>,
    #[serde(skip)]
    vehicle_claims: BTreeMap<ParkingSpotID, VehicleID>,
    #[serde(skip)]
    return_depots: BTreeMap<ParkingSpotID, CompanyID>,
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
    #[serde(skip)]
    radius_searches: RadiusSearchCache,
    /// Curb bays kept for the trucks of a freight building, nearest its door
    /// first. Saved after the service curb.
    #[serde(skip)]
    bays: BTreeMap<BuildingID, Vec<ParkingSpotID>>,
    #[serde(skip)]
    bay_owner: BTreeMap<ParkingSpotID, BuildingID>,
    #[serde(skip)]
    idle_bays: BTreeMap<ParkingSpotID, u64>,
    #[serde(skip)]
    truck_reservations: BTreeSet<ParkingSpotID>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum FreightParking {
    Visitor,
    EmptyReturn,
    PriorityReturn,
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

// Keep geometry for recently exhausted radius searches. Curb ownership and
// reservations are checked again every time, including on a cache hit.
const MAX_RADIUS_SEARCHES: usize = 512;
const MAX_CACHED_CURBS: usize = 256;

#[derive(Default)]
struct RadiusSearchCache {
    revision: (u64, (u64, u64), u64),
    searches: FastMap<[u32; 4], RadiusSearch>,
    scratch: Vec<(ParkingSpotID, bool)>,
}

struct RadiusSearch {
    start_road: RoadID,
    curbs: Vec<(ParkingSpotID, bool)>,
}

enum CurbSearchWork<'a> {
    LaneVisits(&'a mut usize),
    Preview(&'a mut usize),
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
        self.truck_reservations.remove(&spot.0);
        if !self.reserved_spots.remove(&spot.0) {
            log::warn!("{:?} wasn't reserved", spot.0);
        }
        self.vehicle_claims.remove(&spot.0);
        self.return_depots.remove(&spot.0);
        std::mem::forget(spot);
    }

    pub(crate) fn claim_vehicle(&mut self, spot: &SpotReservation, vehicle: VehicleID) {
        debug_assert!(self.reserved_spots.contains(&spot.id()));
        self.vehicle_claims.insert(spot.id(), vehicle);
        self.return_depots.remove(&spot.id());
    }

    pub(crate) fn claim_truck_return(
        &mut self,
        spot: &SpotReservation,
        truck: VehicleID,
        company: CompanyID,
    ) {
        self.claim_vehicle(spot, truck);
        self.return_depots.insert(spot.id(), company);
    }

    pub(crate) fn return_depot(&self, spot: ParkingSpotID) -> Option<CompanyID> {
        self.return_depots.get(&spot).copied()
    }

    pub(crate) fn vehicle_claimant(&self, spot: ParkingSpotID) -> Option<VehicleID> {
        self.vehicle_claims.get(&spot).copied()
    }

    pub(crate) fn restore_vehicle_claims(&mut self, world: &crate::World) {
        self.vehicle_claims = world
            .vehicles
            .iter()
            .filter_map(|(id, actor)| Some((actor.vehicle.state.curb_reservation()?.id(), id)))
            .collect();
        self.return_depots.clear();
        for (company, actor) in world.companies.iter() {
            for &truck in &actor.comp.trucks {
                if let Some(crate::transportation::VehicleState::ReturningToDepot {
                    spot, ..
                }) = world.vehicles.get(truck).map(|actor| &actor.vehicle.state)
                {
                    self.return_depots.entry(spot.id()).or_insert(company);
                }
            }
        }
    }

    pub(crate) fn track_truck_reservation(&mut self, spot: &SpotReservation) {
        self.truck_reservations.insert(spot.id());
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

    /// The curb bays `building` holds for its trucks, and how many of them are free.
    pub fn bay_summary(&self, building: BuildingID) -> (usize, usize) {
        let bays = self.bays_of(building);
        let free = bays.iter().filter(|&&spot| self.is_spot_free(spot)).count();
        (bays.len(), free)
    }

    pub(crate) fn is_masked(&self, spot: ParkingSpotID) -> bool {
        self.masked_spots.contains_key(&spot)
    }

    pub(crate) fn is_service_reserved(&self, spot: ParkingSpotID) -> bool {
        self.service_spots.contains_key(&spot)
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
            Bincode::encode_writer(&self.bays, &mut *output)?;
            if !self.idle_bays.is_empty() {
                Bincode::encode_writer(&self.idle_bays, output)?;
            }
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
            parking.decode_bays(&mut input)?;
        }
        Ok(parking)
    }

    fn decode_bays(&mut self, input: &mut &[u8]) -> std::io::Result<()> {
        let invalid = |what| std::io::Error::new(std::io::ErrorKind::InvalidData, what);
        // Bincode encodes maps and vectors as a count followed by their entries.
        // Check each count before reading or allocating storage for the entries.
        let sites: usize = Bincode::decode_reader(&mut *input)?;
        // Each entry needs two variable-length integers for each slotmap key
        // (site and first spot), plus the spot count.
        const MIN_BYTES_PER_SITE: usize = 5;
        if sites > input.len() / MIN_BYTES_PER_SITE {
            return Err(invalid(
                "freight bay site count exceeds the remaining input",
            ));
        }
        for _ in 0..sites {
            let building = Bincode::decode_reader(&mut *input)?;
            let count: usize = Bincode::decode_reader(&mut *input)?;
            if !(1..=BAY_LIMIT).contains(&count) || self.bays.contains_key(&building) {
                return Err(invalid("invalid freight bay site or count"));
            }
            let mut spots = Vec::with_capacity(count);
            for _ in 0..count {
                let spot = Bincode::decode_reader(&mut *input)?;
                if self.bay_owner.insert(spot, building).is_some() {
                    return Err(invalid("a curb spot is a bay twice"));
                }
                spots.push(spot);
            }
            self.bays.insert(building, spots);
        }
        if !input.is_empty() {
            let count: usize = Bincode::decode_reader(&mut *input)?;
            if count == 0 || count > self.bay_owner.len() {
                return Err(invalid("too many freight bay idle timers"));
            }
            for _ in 0..count {
                let (spot, since) = Bincode::decode_reader(&mut *input)?;
                if !self.bay_owner.contains_key(&spot)
                    || self.idle_bays.insert(spot, since).is_some()
                {
                    return Err(invalid("invalid freight bay idle timer"));
                }
            }
        }
        if !input.is_empty() {
            return Err(invalid("trailing parking data"));
        }
        Ok(())
    }

    pub(crate) fn validate_bays(
        &mut self,
        map: &Map,
        world: &World,
        infos: &BuildingInfos,
        now: u64,
    ) -> Result<(), &'static str> {
        for (&building, spots) in &self.bays {
            let site = map.get(building).ok_or("missing freight bay site")?;
            if !live_freight_site(site, world, infos) {
                return Err("invalid freight bay owner");
            }
            if spots.iter().any(|&spot| !self.bay_usable(map, site, spot)) {
                return Err("ineligible freight bay spot");
            }
        }
        for vehicle in world
            .vehicles
            .values()
            .filter(|v| matches!(v.vehicle.kind, crate::transportation::VehicleKind::Truck))
        {
            match &vehicle.vehicle.state {
                VehicleState::Parked(spot)
                | VehicleState::RoadToPark(_, _, spot)
                | VehicleState::ReturningToDepot { spot, .. } => {
                    self.truck_reservations.insert(spot.id());
                }
                _ => {}
            }
        }
        for human in world.humans.values() {
            for (vehicle, spot) in human.router.reserved_parking() {
                if world.vehicles.get(vehicle).is_some_and(|v| {
                    matches!(v.vehicle.kind, crate::transportation::VehicleKind::Truck)
                }) {
                    self.truck_reservations.insert(spot);
                }
            }
        }
        if self.idle_bays.values().any(|&since| since > now) {
            return Err("freight bay idle timer is ahead of the simulation");
        }
        Ok(())
    }

    pub(crate) fn restore_service_curb(
        &mut self,
        expected: BTreeMap<ParkingSpotID, ServiceCurbOwner>,
        world: &crate::World,
    ) -> Result<(), &'static str> {
        if self.tagged && self.service_spots != expected {
            return Err("service curb ownership does not match fleet records");
        }
        if expected.is_empty() {
            return Ok(());
        }
        if expected.keys().any(|&spot| self.is_masked(spot) || self.tagged == self.reserved_spots.contains(&spot))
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

    pub(crate) fn can_reserve_service_curb(&self, spots: &[ParkingSpotID]) -> bool {
        self.can_replace_service_curb(spots, |_| false)
    }

    pub(crate) fn can_replace_service_curb(
        &self,
        spots: &[ParkingSpotID],
        releases: impl Fn(ServiceCurbOwner) -> bool,
    ) -> bool {
        spots.iter().all(|spot| {
            !self.is_masked(*spot)
                && !self.reserved_spots.contains(spot)
                && self.service_spots.get(spot).copied().is_none_or(&releases)
        })
    }

    /// Updates the parking projection after the claim transaction succeeds.
    pub(crate) fn install_service_curb(
        &mut self,
        owner: ServiceCurbOwner,
        spots: &[ParkingSpotID],
    ) {
        debug_assert!(self.can_reserve_service_curb(spots));
        for &spot in spots {
            self.release_bay(spot);
            self.service_spots.insert(spot, owner);
        }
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
        self.release_bay(spot);
        self.restore_mask(spot);
    }

    pub(crate) fn restore_mask(&mut self, spot: ParkingSpotID) {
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
        self.reserve_near_inner(near, map, None, 7, |_| true, None, None)
    }

    pub fn reserve_near_radius(
        &mut self,
        near: Vec3,
        map: &Map,
        radius: f32,
    ) -> Result<SpotReservation, ParkingReserveError> {
        let revision = (
            map.identity(),
            map.directed_route_revision(),
            map.parking.revision(),
        );
        let key = [
            near.x.to_bits(),
            near.y.to_bits(),
            near.z.to_bits(),
            radius.to_bits(),
        ];
        let mut cache = std::mem::take(&mut self.radius_searches);
        if cache.revision != revision {
            cache.searches.clear();
            cache.revision = revision;
        }
        let result = if let Some(search) = cache.searches.get(&key) {
            let reserved = search.curbs.iter().find_map(|&(spot, other_road)| {
                self.try_reserve_curb(spot, |_| true)
                    .then_some((spot, other_road))
            });
            self.finish_search(
                map,
                search.start_road,
                reserved.map(|(_, other_road)| other_road),
            );
            reserved
                .map(|(spot, _)| SpotReservation(spot))
                .ok_or(ParkingReserveError::NoSpotFoundAfterSearch)
        } else {
            let mut search = RadiusSearch {
                start_road: RoadID::default(),
                curbs: std::mem::take(&mut cache.scratch),
            };
            search.curbs.clear();
            let result = self.reserve_near_inner(
                near,
                map,
                Some(radius),
                usize::MAX,
                |_| true,
                Some(&mut search),
                None,
            );
            if matches!(result, Err(ParkingReserveError::NoSpotFoundAfterSearch))
                && search.curbs.len() <= MAX_CACHED_CURBS
            {
                if cache.searches.len() == MAX_RADIUS_SEARCHES {
                    cache.searches.clear();
                }
                cache.searches.insert(key, search);
            } else {
                cache.scratch = search.curbs;
            }
            result
        };
        self.radius_searches = cache;
        result
    }

    /// The curb bay [`Self::reserve_near_radius`] would reserve, left free and out of the search
    /// statistics. `skip` rules bays out. The router caps the number of lanes it inspects.
    pub(crate) fn peek_near_radius(
        &mut self,
        near: Vec3,
        map: &Map,
        radius: f32,
        lanes: &mut usize,
        skip: impl Fn(ParkingSpotID) -> bool,
    ) -> Option<ParkingSpotID> {
        self.reserve_near_inner(
            near,
            map,
            Some(radius),
            usize::MAX,
            |s| !skip(s),
            None,
            Some(CurbSearchWork::LaneVisits(lanes)),
        )
        .ok()
        .map(|spot| spot.id())
    }

    pub(crate) fn projected_parking_access(
        &mut self,
        near: Vec3,
        map: &Map,
        radius: f32,
        work: &mut usize,
        skip: impl Fn(ParkingSpotID) -> bool,
    ) -> Result<Option<ParkingSpotID>, Rejection> {
        // Never answered from `radius_searches`: it is not saved, so a hit would charge less work
        // than the same lookup after a load.
        self.peek_curb(near, map, Some(radius), usize::MAX, |s| !skip(s), work)
    }

    fn peek_curb(
        &mut self,
        near: Vec3,
        map: &Map,
        radius: Option<f32>,
        depth: usize,
        accept: impl Fn(ParkingSpotID) -> bool,
        work: &mut usize,
    ) -> Result<Option<ParkingSpotID>, Rejection> {
        match self.reserve_near_inner(
            near,
            map,
            radius,
            depth,
            accept,
            None,
            Some(CurbSearchWork::Preview(work)),
        ) {
            Ok(spot) => Ok(Some(spot.id())),
            Err(_) if *work == 0 => Err(Rejection::RoadWorkLimit),
            Err(_) => Ok(None),
        }
    }

    fn try_reserve_curb(
        &mut self,
        spot: ParkingSpotID,
        accept: impl FnOnce(ParkingSpotID) -> bool,
    ) -> bool {
        !self.masked_spots.contains_key(&spot)
            && !self.service_spots.contains_key(&spot)
            && !self.bay_owner.contains_key(&spot)
            && accept(spot)
            && self.reserved_spots.insert(spot)
    }

    fn finish_search(&mut self, map: &Map, road: RoadID, other_road: Option<bool>) {
        if self.search_observations.map_identity == map.identity() {
            if let Some(stats) = self.search_observations.roads.get_mut(&road) {
                stats.attempts = stats.attempts.saturating_add(1);
                match other_road {
                    None => stats.exhausted = stats.exhausted.saturating_add(1),
                    Some(true) => stats.other_road = stats.other_road.saturating_add(1),
                    Some(false) => {}
                }
            }
        }
    }

    fn reserve_near_inner(
        &mut self,
        near: Vec3,
        map: &Map,
        radius: Option<f32>,
        depth: usize,
        accept: impl Fn(ParkingSpotID) -> bool,
        mut search: Option<&mut RadiusSearch>,
        mut peek: Option<CurbSearchWork<'_>>,
    ) -> Result<SpotReservation, ParkingReserveError> {
        use ParkingReserveError as E;
        let lane = match &mut peek {
            Some(CurbSearchWork::Preview(work)) => map
                .nearest_driving_lane_metered(near, radius, work)
                .map_err(|_| {
                    **work = 0;
                    E::FindingNearestLane
                })?,
            _ => map.nearest_lane(near, LaneKind::Driving, radius),
        }
        .ok_or(E::FindingNearestLane)?;
        let peeking = peek.is_some();
        let mut charge = |units, lane_visit| {
            let work = match &mut peek {
                Some(CurbSearchWork::Preview(work)) => work,
                Some(CurbSearchWork::LaneVisits(work)) if lane_visit => work,
                _ => return Ok(()),
            };
            crate::map::spend_water_work(work, units).map_err(|_| E::NoSpotFoundAfterSearch)
        };
        let lane = map.lanes().get(lane).ok_or(E::FetchingLaneData)?;
        let start_road = lane.parent;
        if let Some(search) = search.as_deref_mut() {
            search.start_road = start_road;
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
                charge(1, true)?;
                let lane = lane.0;
                if !visited.insert(lane.id) {
                    continue;
                }
                if let Some(max) = max_dist2 {
                    charge(lane.points.len(), false)?;
                    if lane.points.project_2d(near.xy()).xy().distance2(near.xy()) > max {
                        continue;
                    }
                }

                let inter_dst = unwrap_or!(intersections.get(lane.dst), continue);
                let inter_src = unwrap_or!(intersections.get(lane.src), continue);
                charge(
                    inter_dst.raw_turns().len() + inter_src.raw_turns().len(),
                    false,
                )?;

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
                charge(parent.n_lanes(), false)?;
                let plane = unwrap_or!(parent.parking_next_to(lane), continue);

                // Finding the nearest bay scans the curb. The subsequent spiral
                // can inspect every bay again if it is masked or unreachable.
                charge(map.parking.lane_spots.get(plane).map_or(0, Vec::len), false)?;
                if let Some(p_iter) = map.parking.closest_spots(plane, near) {
                    let other_road = lane.parent != start_road;
                    for spot in p_iter {
                        charge(1, false)?;
                        if !max_dist2.is_none_or(|max| {
                            map.parking
                                .get(spot)
                                .is_some_and(|data| data.trans.pos.xy().distance2(near.xy()) <= max)
                        }) {
                            continue;
                        }
                        if let Some(search) = search.as_deref_mut() {
                            if search.curbs.len() <= MAX_CACHED_CURBS {
                                search.curbs.push((spot, other_road));
                            }
                        }
                        if peeking {
                            // A lookup: the bay is neither taken nor counted as a search.
                            if self.is_curb_open(spot) && accept(spot) {
                                return Ok(SpotReservation(spot));
                            }
                        } else if self.try_reserve_curb(spot, &accept) {
                            self.finish_search(map, start_road, Some(other_road));
                            return Ok(SpotReservation(spot));
                        }
                    }
                }
            }
            std::mem::swap(&mut potential, &mut next);
            next.clear();
        }
        if !peeking {
            self.finish_search(map, start_road, None);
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
                return FreightRole::Fleet { depot: true };
            }
            if trucks > 0 {
                return FreightRole::Fleet { depot: false };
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
pub(crate) fn freight_bays_wanted(kind: BuildingKind, fleet: usize) -> usize {
    match freight_role(kind) {
        FreightRole::None | FreightRole::Receiver => 0,
        FreightRole::Fleet { depot, .. } if fleet > 0 => fleet.min(if depot { 3 } else { 2 }) + 1,
        FreightRole::Fleet { .. } => 0,
        FreightRole::Station => 2,
    }
}

/// The most bays a building keeps: what it claims as it opens, or one, and a few
/// more added on demand.
fn freight_bays_ceiling(kind: BuildingKind) -> usize {
    let fleet = match kind {
        BuildingKind::GoodsCompany(id) => prototypes::try_prototype(id).map_or(0, |p| p.n_trucks as usize),
        _ => 0,
    };
    (freight_bays_wanted(kind, fleet).max(1) + BAY_EXTRA).min(BAY_LIMIT)
}

/// Whether a truck on the road network can drive to the curb bay and out of it
/// again: the bay's approach and the building's own road share a driving
/// component. This is the check the freight planner makes for a door.
fn truck_reaches_bay(map: &Map, site: &Building, spot: ParkingSpotID) -> bool {
    let Some(connected) = site.connected_road.and_then(|road| map.get(road)) else {
        return false;
    };
    let Some(approach) = map.parking_to_drive(spot) else {
        return false;
    };
    let component = map.driving_component(approach);
    connected.lanes_iter().any(|(lane, kind)| {
        kind == LaneKind::Driving
            && (lane == approach
                || (component.is_some() && map.driving_component(lane) == component))
    })
}

fn live_freight_site(site: &Building, world: &World, infos: &BuildingInfos) -> bool {
    if !freight_bays_eligible(site.kind) || site.is_abandoned_growable() {
        return false;
    }
    match (site.kind, infos.owner(site.id)) {
        (BuildingKind::GoodsCompany(proto), Some(SoulID::GoodsCompany(id))) => {
            site.development().is_none_or(|development| {
                development.business == Some(crate::map::GrowableBusinessState::Open)
            }) && world.companies.get(id).is_some_and(|company| {
                company.comp.building == site.id && company.comp.proto == proto
            })
        }
        (BuildingKind::RailFreightStation(_), Some(SoulID::FreightStation(id))) => world
            .freight_stations
            .get(id)
            .is_some_and(|station| station.f.building == site.id),
        _ => false,
    }
}

impl ParkingManagement {
    fn bay_usable(&self, map: &Map, site: &Building, spot: ParkingSpotID) -> bool {
        map.parking.get(spot).is_some_and(|bay| {
            let delta = bay.trans.pos - site.door_pos;
            delta.mag() <= BAY_RADIUS && delta.z.abs() < 4.0
        }) && !self.is_masked(spot)
            && !self.service_spots.contains_key(&spot)
            && truck_reaches_bay(map, site, spot)
    }

    pub(crate) fn truck_parked_at(
        &self,
        map: &Map,
        vehicle: &VehicleEnt,
        building: BuildingID,
        radius: f32,
    ) -> bool {
        let Some(site) = map.get(building) else {
            return false;
        };
        match &vehicle.vehicle.state {
            VehicleState::Parked(spot) => {
                let id = spot.id();
                spot.get(&map.parking).is_some_and(|spot| {
                    self.bay_owner.get(&id) == Some(&building)
                        || (!self.bay_owner.contains_key(&id)
                            && spot.trans.pos.distance(site.door_pos) <= radius)
                })
            }
            VehicleState::ParkedAtDepot => vehicle.trans.pos.distance(site.door_pos) <= radius,
            _ => false,
        }
    }

    /// Keep reachable bays, expire idle extras at an audit, and refill base capacity.
    pub(crate) fn sync_bays(&mut self, map: &Map, building: BuildingID, wanted: usize) -> usize {
        self.sync_bays_at(map, building, wanted, None)
    }

    pub(crate) fn sync_bays_at(
        &mut self,
        map: &Map,
        building: BuildingID,
        wanted: usize,
        now: Option<u64>,
    ) -> usize {
        let Some(site) = map.get(building) else {
            self.release_bays(building);
            return 0;
        };
        let held = self.bays.remove(&building).unwrap_or_default();
        let mut kept = Vec::with_capacity(held.len());
        for spot in held {
            let usable = self.bay_usable(map, site, spot);
            let expired = if kept.len() < wanted || self.truck_reservations.contains(&spot) {
                self.idle_bays.remove(&spot);
                false
            } else {
                now.is_some_and(|now| {
                    let since = self.idle_bays.entry(spot).or_insert(now);
                    now.saturating_sub(*since) >= BAY_IDLE_PERIOD
                })
            };
            if usable && !expired && kept.len() < (wanted.max(1) + BAY_EXTRA).min(BAY_LIMIT) {
                kept.push(spot);
            } else {
                self.bay_owner.remove(&spot);
                self.idle_bays.remove(&spot);
            }
        }
        self.claim_bays(map, site, &mut kept, wanted.min(BAY_LIMIT), true, |_| true);
        let count = kept.len();
        if count > 0 {
            self.bays.insert(building, kept);
        }
        count
    }

    /// Reanchor claims after driveway masks and road connectivity have been updated.
    pub(crate) fn reanchor_bays(
        &mut self,
        map: &Map,
        world: &World,
        infos: &BuildingInfos,
    ) -> BTreeMap<ParkingSpotID, BuildingID> {
        self.prune_bays(map, world, infos);
        let buildings: Vec<_> = self.bays.keys().copied().collect();
        let mut detached = BTreeMap::new();
        for building in buildings {
            let site = &map.buildings()[building];
            detached.extend(
                self.bays_of(building)
                    .iter()
                    .copied()
                    .filter(|&spot| !self.bay_usable(map, site, spot))
                    .map(|spot| (spot, building)),
            );
            let fleet = match infos.owner(building) {
                Some(SoulID::GoodsCompany(id)) => world.companies[id].comp.trucks.len(),
                _ => 0,
            };
            self.sync_bays(map, building, freight_bays_wanted(site.kind, fleet));
        }
        detached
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
        accept: impl Fn(ParkingSpotID) -> bool,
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
            if accept(spot)
                && self.bay_usable(map, site, spot)
                && self.bay_owner.insert(spot, site.id).is_none()
            {
                kept.push(spot);
            }
        }
    }

    /// One more bay for `building`, near its door, when its trucks found every
    /// bay busy or no curb: at most `BAY_EXTRA` above what it is meant to hold.
    /// `held` lets it claim a spot a car holds when no spot is free.
    fn grow_bays(
        &mut self,
        map: &Map,
        building: BuildingID,
        held: bool,
        accept: &impl Fn(ParkingSpotID) -> bool,
    ) -> bool {
        let Some(site) = map.get(building) else {
            return false;
        };
        if !freight_bays_eligible(site.kind)
            || site.is_abandoned_growable()
            || site
                .development()
                .is_some_and(|dev| dev.business != Some(crate::map::GrowableBusinessState::Open))
        {
            return false;
        }
        let mut kept = self.bays.remove(&building).unwrap_or_default();
        let target = kept.len() + 1;
        let mut grown = false;
        if kept.len() < freight_bays_ceiling(site.kind) {
            self.claim_bays(map, site, &mut kept, target, false, accept);
            if kept.len() < target
                && held
                && !kept.iter().any(|spot| {
                    self.reserved_spots.contains(spot) && !self.truck_reservations.contains(spot)
                })
            {
                self.claim_bays(map, site, &mut kept, target, true, accept);
            }
            grown = kept.len() == target;
        }
        if !kept.is_empty() {
            self.bays.insert(building, kept);
        }
        grown
    }

    fn release_bay(&mut self, spot: ParkingSpotID) {
        if let Some(building) = self.bay_owner.remove(&spot) {
            self.idle_bays.remove(&spot);
            self.bays
                .get_mut(&building)
                .unwrap()
                .retain(|&id| id != spot);
            if self.bays[&building].is_empty() {
                self.bays.remove(&building);
            }
        }
    }

    pub(crate) fn release_bays(&mut self, building: BuildingID) {
        for spot in self.bays.remove(&building).unwrap_or_default() {
            self.bay_owner.remove(&spot);
            self.idle_bays.remove(&spot);
        }
    }

    pub(crate) fn prune_bays(&mut self, map: &Map, world: &World, infos: &BuildingInfos) {
        let stale: Vec<_> = self
            .bays
            .keys()
            .copied()
            .filter(|&building| {
                map.get(building)
                    .is_none_or(|site| !live_freight_site(site, world, infos))
            })
            .collect();
        for building in stale {
            self.release_bays(building);
        }
    }

    #[cfg(test)]
    pub(crate) fn reserve_bay(
        &mut self,
        map: &Map,
        building: BuildingID,
        own: bool,
    ) -> Option<SpotReservation> {
        self.reserve_reachable_bay(map, building, own, &|_| true)
    }

    fn reserve_reachable_bay(
        &mut self,
        map: &Map,
        building: BuildingID,
        leave_last: bool,
        accept: &impl Fn(ParkingSpotID) -> bool,
    ) -> Option<SpotReservation> {
        let mut free = self
            .bays
            .get(&building)?
            .iter()
            .copied()
            .filter(|&spot| self.is_spot_free(spot) && map.parking_to_drive(spot).is_some());
        let spot = free.find(|&spot| accept(spot))?;
        if leave_last
            && !self.bays[&building].iter().any(|&other| {
                other != spot && self.is_spot_free(other) && map.parking_to_drive(other).is_some()
            })
        {
            return None;
        }
        self.idle_bays.remove(&spot);
        self.truck_reservations.insert(spot);
        self.reserved_spots.insert(spot);
        Some(SpotReservation(spot))
    }

    fn reserve_freight_frontage(
        &mut self,
        map: &Map,
        building: BuildingID,
        door: Vec3,
        can_reach: &impl Fn(ParkingSpotID) -> bool,
    ) -> Option<SpotReservation> {
        let road = map.get(map.get(building)?.connected_road?)?;
        let curb = road
            .lanes_iter()
            .filter(|&(_, kind)| kind == LaneKind::Parking)
            .filter_map(|(lane, _)| map.get(lane))
            .min_by_key(|lane| (ordered_float::OrderedFloat(lane.points.project_dist2(door)), lane.id))?;
        let on_frontage = |spot| {
            map.parking.get(spot).is_some_and(|bay| bay.parent == curb.id) && can_reach(spot)
        };
        if let Some(spot) = self.reserve_reachable_bay(map, building, false, &on_frontage) {
            return Some(spot);
        }
        if self.grow_bays(map, building, false, &on_frontage) {
            return self.reserve_reachable_bay(map, building, false, &on_frontage);
        }
        // Prefer ordinary parking on the building's side before trying a
        // bay across the road. Reversing direction can require a block loop,
        // followed by a walk back via a crossing.
        let mut work = BAY_CLAIM_WORK;
        let spots = map.parking.curb_spots_near(curb, door, &mut work)?;
        for spot in spots.take(work) {
            if map.parking.get(spot).is_some_and(|bay| {
                bay.trans.pos.distance2(door) <= BAY_RADIUS * BAY_RADIUS
                    && (bay.trans.pos.z - door.z).abs() < 4.0
            }) && self.try_reserve_curb(spot, can_reach)
            {
                self.truck_reservations.insert(spot);
                return Some(SpotReservation(spot));
            }
        }
        None
    }

    /// Finds loading access with the unoccupied-curb fallback used by truck arrivals.
    pub(crate) fn projected_loading_access(
        &mut self,
        map: &Map,
        site: &Building,
        work: &mut usize,
    ) -> Result<bool, Rejection> {
        self.peek_curb(
            site.door_pos,
            map,
            None,
            7,
            |spot| truck_reaches_bay(map, site, spot),
            work,
        )
        .map(|spot| spot.is_some())
    }

    pub(crate) fn reserve_freight_curb(
        &mut self,
        map: &Map,
        building: BuildingID,
        near: Vec3,
        from: Option<Vec3>,
        purpose: FreightParking,
    ) -> Result<SpotReservation, ParkingReserveError> {
        let origin = from.and_then(|from| map.nearest_lane(from, LaneKind::Driving, None));
        let accept = |spot| match from {
            None => map.get(building).is_some_and(|site| {
                if site.connected_road.is_some() {
                    truck_reaches_bay(map, site, spot)
                } else {
                    map.parking_to_drive(spot).is_some()
                }
            }),
            Some(_) => origin.is_some_and(|lane| {
                map.parking_to_drive(spot)
                    .is_some_and(|approach| can_drive_to_lane(map, lane, approach))
            }),
        };
        let visitor = purpose == FreightParking::Visitor;
        if visitor && from.is_some() && !self.bays_of(building).is_empty() {
            if let Some(spot) = self.reserve_freight_frontage(map, building, near, &accept) {
                return Ok(spot);
            }
        }
        if let Some(spot) = self.reserve_reachable_bay(map, building, !visitor, &accept) {
            return Ok(spot);
        }
        if visitor
            && !self.bays_of(building).is_empty()
            && self.grow_bays(map, building, false, &accept)
        {
            if let Some(spot) = self.reserve_reachable_bay(map, building, false, &accept) {
                return Ok(spot);
            }
        }
        let reserved = self.reserve_near_inner(near, map, None, 7, accept, None, None);
        if let Ok(spot) = &reserved {
            self.truck_reservations.insert(spot.id());
        } else {
            if purpose == FreightParking::PriorityReturn {
                if let Some(spot) = self.reserve_reachable_bay(map, building, false, &accept) {
                    return Ok(spot);
                }
            } else if visitor {
                self.grow_bays(map, building, true, &accept);
            }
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

#[cfg(test)]
#[test]
fn int015h_freight_bay_decode_scales_with_the_snapshot() {
    let mut sites = slotmapd::SlotMap::<BuildingID, ()>::with_key();
    let mut spots = slotmapd::SlotMap::<ParkingSpotID, ()>::with_key();
    let mut parking = ParkingManagement::default();
    for _ in 0..65_537 {
        parking
            .bays
            .insert(sites.insert(()), vec![spots.insert(())]);
    }
    let mut encoded = Vec::new();
    parking.save(&mut encoded).unwrap();
    let loaded = ParkingManagement::load(&encoded).unwrap();
    assert_eq!(loaded.bays, parking.bays);
    assert_eq!(loaded.bay_owner.len(), sites.len());
    assert!(ParkingManagement::load(&encoded[..encoded.len() - 1]).is_err());
}
