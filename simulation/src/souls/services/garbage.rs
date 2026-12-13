mod access_changes;
mod routing;
pub(crate) use access_changes::{reconcile_access, AccessDependency};
use access_changes::{AccessChanges, AccessIndex};
use routing::{attribute_requests, DepartureSearch, RoundTrip, RouteWork, SearchCleanup};

#[cfg(test)]
mod tests;

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};
use std::io;
use std::ops::Bound::{Excluded, Unbounded};
use std::sync::{Arc, Mutex, Weak};

use common::saveload::{Bincode, DecodeLimits, Encoder};
use common::FastSet;
use geom::{Vec2, Vec3, OBB};
use ordered_float::OrderedFloat;
use prototypes::{
    try_prototype, BuildingGen, GameTime, RecTimeInterval, ServiceID, ServiceKind, Tick,
    WasteServiceSpec, TICKS_PER_HOUR, TICKS_PER_MINUTE,
};
use serde::{Deserialize, Deserializer, Serialize};

use crate::map::{
    Building, BuildingID, BuildingKind, LaneID, LaneKind, Map, RoadID, Traversable, TraverseDirection,
    TraverseKind, TurnKind,
};
use crate::map_dynamic::active_business;
use crate::map_dynamic::{BuildingInfos, ElectricityFlow, Itinerary, ParkingManagement};
use crate::souls::events::elapsed_tick;
use crate::transportation::{Location, VehicleKind, VehicleState};
use crate::{HumanID, Simulation, VehicleID};

use super::access::{
    AccessBudget, AccessError, DirectedLaneAnchor, DriveSearch, FireApronPreview, ReservedBays,
    APRON_WORK,
};
use super::claims::{
    ClaimConflict, ClaimKey, ClaimOwner, ClaimRegistry, ClaimSet, ClaimTicket, GeoClaim,
    PersonRole, ServiceCurbOwner, TripClaim, TripId,
};
use super::demand::{decode_unique_map, eligible_for_waste, keyed_roll, ServiceDemand, Visit};
pub use super::kernel::ServiceTripPhase;
use super::kernel::{self, SweepClaim};

const Q8: u64 = 256;
pub const PICKUP_THRESHOLD_Q8: u32 = 10 * Q8 as u32;
pub const OVERFLOW_THRESHOLD_Q8: u32 = 2 * PICKUP_THRESHOLD_Q8;
pub const UNLOAD_TIMEOUT: u64 = 60 * TICKS_PER_MINUTE;
const COLLECTION_INTERVAL: u64 = 24 * TICKS_PER_HOUR;
const PERFORMANCE_WINDOW: u64 = 7 * COLLECTION_INTERVAL;
const MOTION_TIMEOUT: u64 = 15 * TICKS_PER_MINUTE;
const STOP_CANDIDATES: usize = 192;
const PROVIDER_CANDIDATES: usize = 16;
const ROUTE_WORK: usize = 768;
const TRIP_STEPS: usize = 128;
const DEPOT_STEPS: usize = 32;
const MAX_ATTEMPTS: usize = 8;
const REQUEST_STEPS: usize = 256;
const CELL: f32 = 512.0;
const SCAN_CELLS: usize = 64;
const WASTE_JITTER: u64 = 0x5741_5354_454a_4954;
const MAX_LIST: usize = u8::MAX as usize + 1;
const MAX_ROSTER: usize = 256 * 255 * 24;
const MAX_ROUTE_LEGS: usize = ROUTE_WORK * 2;

type Cell = (i32, i32);
type RequestKey = (u64, BuildingID);
type BayKey = (BuildingID, u8);

/// The clock used by garbage requests, trips and depot receipts.
pub fn elapsed_ticks(sim: &Simulation) -> u64 {
    elapsed_tick(sim).0
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct SiteWaste {
    pub units_q8: u32,
    pub accrued_to: u64,
    pub last_pickup: Option<u64>,
    pub last_pickup_delay: Option<u64>,
    pub request: Option<PickupRequest>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct PickupRequest {
    pub overdue_since: u64,
    pub due_by: u64,
    pub provider: Option<BuildingID>,
    pub attributed_by_route: bool,
    pub outcome_booked: bool,
    reachable: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct StopClaim {
    pub site: BuildingID,
    pub depot: BuildingID,
    pub bay: u8,
    pub vehicle: VehicleID,
    pub planned_q8: u32,
    pub claimed_at: u64,
    pub expires: u64,
    pub estimated_arrival: u64,
    pub anchor: DirectedLaneAnchor,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct WasteCounters {
    pub missed_pickups: u64,
    pub empty_stops: u64,
    pub pickups: u64,
    pub unserved_unreachable: u64,
    pub stop_loss_q8: u128,
    pub truck_loss_q8: u128,
    pub depot_loss_q8: u128,
    pub overflow_loss_q8: u128,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct WasteLedger {
    pub produced_q8: u128,
    pub on_site_q8: u128,
    pub onboard_q8: u128,
    pub stored_q8: u128,
    pub processed_q8: u128,
    pub lost_q8: u128,
}

impl WasteLedger {
    pub fn is_balanced(self) -> bool {
        [
            self.on_site_q8,
            self.onboard_q8,
            self.stored_q8,
            self.processed_q8,
            self.lost_q8,
        ]
        .into_iter()
        .try_fold(0u128, u128::checked_add)
            == Some(self.produced_q8)
    }
}

#[derive(Default, Serialize, Deserialize)]
pub struct WasteBook {
    #[serde(deserialize_with = "decode_sites")]
    sites: BTreeMap<BuildingID, SiteWaste>,
    enabled: bool,
    produced: u128,
    processed: u128,
    lost: u128,
    pub counters: WasteCounters,
    #[serde(skip)]
    request_cells: BTreeMap<Cell, BTreeSet<RequestKey>>,
    #[serde(skip)]
    deadlines: BTreeSet<RequestKey>,
    #[serde(skip)]
    claims: BTreeMap<BuildingID, StopClaim>,
    #[serde(skip)]
    anchors: BTreeSet<(LaneID, u32, BuildingID)>,
    #[serde(skip)]
    cells: BTreeMap<BuildingID, Cell>,
    #[serde(skip)]
    piles: BTreeMap<Cell, u64>,
    #[serde(skip)]
    overflowing_sites: FastSet<BuildingID>,
}

fn decode_sites<'de, D: Deserializer<'de>>(
    d: D,
) -> Result<BTreeMap<BuildingID, SiteWaste>, D::Error> {
    decode_unique_map(d, DecodeLimits::current().buildings)
}

fn cell(position: Vec2, width: f32) -> Cell {
    let v = (position / width).floor();
    (v.x as i32, v.y as i32)
}

impl WasteBook {
    pub fn site(&self, site: BuildingID) -> Option<&SiteWaste> {
        self.sites.get(&site)
    }

    pub fn sites(&self) -> impl Iterator<Item = (BuildingID, &SiteWaste)> {
        self.sites.iter().map(|(&site, waste)| (site, waste))
    }

    pub fn stop_claim(&self, site: BuildingID) -> Option<&StopClaim> {
        self.claims.get(&site)
    }

    #[cfg(test)]
    pub(super) fn overflow_fixture(site: BuildingID) -> Self {
        let mut waste = Self::default();
        waste.credit(site, u64::from(OVERFLOW_THRESHOLD_Q8) + 1);
        waste
    }

    pub fn overflow(&self, site: BuildingID) -> bool {
        self.units(site) > OVERFLOW_THRESHOLD_Q8
    }

    /// Membership in the display index of sites with a waste pile.
    pub fn has_overflow_pile(&self, site: BuildingID) -> bool {
        self.overflowing_sites.contains(&site)
    }

    pub fn sickness_multiplier(&self, site: BuildingID) -> f32 {
        if self.overflow(site) {
            1.5
        } else {
            1.0
        }
    }

    pub fn land_value_penalty(&self, position: Vec2) -> f32 {
        if self.piles.is_empty() {
            return 0.0;
        }
        let sample = (position / 16.0).round();
        self.piles
            .get(&(sample.x as i32, sample.y as i32))
            .copied()
            .unwrap_or(0)
            .min(1600) as f32
            / 100.0
    }

    pub fn ledger(&self, fleet: &GarbageFleet) -> WasteLedger {
        WasteLedger {
            produced_q8: self.produced,
            on_site_q8: self
                .sites
                .values()
                .map(|site| u128::from(site.units_q8))
                .sum(),
            onboard_q8: fleet
                .depots
                .values()
                .flat_map(|depot| &depot.bays)
                .filter_map(|bay| bay.trip.as_ref())
                .map(|trip| u128::from(trip.onboard_q8))
                .sum(),
            stored_q8: fleet
                .depots
                .values()
                .map(|depot| u128::from(depot.storage.stored))
                .sum(),
            processed_q8: self.processed,
            lost_q8: self.lost,
        }
    }

    pub(super) fn wire_empty(&self) -> bool {
        !self.enabled
    }

    fn units(&self, site: BuildingID) -> u32 {
        self.site(site).map_or(0, |waste| waste.units_q8)
    }

    fn credit(&mut self, site: BuildingID, units: u64) {
        let pile = &mut self.sites.entry(site).or_default().units_q8;
        let stored = units.min(u64::from(u32::MAX - *pile));
        *pile += stored as u32;
        self.produced += u128::from(units);
        self.lost += u128::from(units - stored);
    }

    fn update_pile(&mut self, building: &Building, add: bool) {
        if add {
            self.overflowing_sites.insert(building.id);
        } else {
            self.overflowing_sites.remove(&building.id);
        }
        let center = building.obb.center();
        let sample = (center / 16.0).round();
        let (column, row) = (sample.x as i32, sample.y as i32);
        for y in row - 6..=row + 6 {
            for x in column - 6..=column + 6 {
                let position = Vec2::new(x as f32 * 16.0, y as f32 * 16.0);
                let contribution =
                    (800.0 * (1.0 - position.distance(center) / 96.0)).max(0.0) as u64;
                if contribution == 0 {
                    continue;
                }
                let value = self.piles.entry((x, y)).or_default();
                if add {
                    *value += contribution;
                } else {
                    *value -= contribution;
                    if *value == 0 {
                        self.piles.remove(&(x, y));
                    }
                }
            }
        }
    }

    fn index_request(&mut self, site: BuildingID, request: PickupRequest) {
        if !self.claims.contains_key(&site) || !request.outcome_booked {
            self.deadlines.insert((request.due_by, site));
        }
        if !self.claims.contains_key(&site) {
            self.request_cells
                .entry(self.cells[&site])
                .or_default()
                .insert((request.overdue_since, site));
        }
    }

    fn unindex_request(&mut self, site: BuildingID, request: PickupRequest) {
        self.deadlines.remove(&(request.due_by, site));
        let position = self.cells[&site];
        if let Some(bucket) = self.request_cells.get_mut(&position) {
            bucket.remove(&(request.overdue_since, site));
            if bucket.is_empty() {
                self.request_cells.remove(&position);
            }
        }
    }

    fn remove_request(&mut self, site: BuildingID) -> Option<PickupRequest> {
        let request = self.sites.get_mut(&site)?.request.take()?;
        self.unindex_request(site, request);
        Some(request)
    }

    fn anchor_clear(&self, anchor: DirectedLaneAnchor) -> bool {
        anchor_clear(&self.anchors, anchor)
    }

    fn claim(&mut self, stop: StopClaim) {
        let request = self.sites[&stop.site]
            .request
            .expect("planned pickup request");
        self.unindex_request(stop.site, request);
        self.anchors
            .insert((stop.anchor.lane, stop.anchor.offset_cm, stop.site));
        assert!(self.claims.insert(stop.site, stop).is_none());
        if !request.outcome_booked {
            self.deadlines.insert((request.due_by, stop.site));
        }
    }

    fn release(&mut self, stop: StopClaim) {
        self.claims.remove(&stop.site);
        self.anchors
            .remove(&(stop.anchor.lane, stop.anchor.offset_cm, stop.site));
        if let Some(request) = self.site(stop.site).and_then(|waste| waste.request) {
            self.index_request(stop.site, request);
        }
    }

    fn lose_site(&mut self, building: &Building) -> Option<PickupRequest> {
        let site = building.id;
        let request = self.remove_request(site);
        if let Some(waste) = self.sites.remove(&site) {
            self.cells.remove(&site);
            if waste.units_q8 > OVERFLOW_THRESHOLD_Q8 {
                self.update_pile(building, false);
            }
            self.lost += u128::from(waste.units_q8);
            self.counters.stop_loss_q8 += u128::from(waste.units_q8);
        }
        request
    }
}

fn anchor_clear(anchors: &BTreeSet<(LaneID, u32, BuildingID)>, anchor: DirectedLaneAnchor) -> bool {
    let width_cm = (VehicleKind::Truck.width() * 100.0) as u32;
    let first = BuildingID::from(slotmapd::KeyData::from_ffi(0));
    let min = (
        anchor.lane,
        anchor.offset_cm.saturating_sub(width_cm),
        first,
    );
    anchors
        .range(min..)
        .next()
        .is_none_or(|&(lane, offset, _)| {
            lane != anchor.lane || offset > anchor.offset_cm.saturating_add(width_cm)
        })
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum GarbageBlocker {
    #[default]
    None,
    NoAccess,
    Staffing,
    Power,
    DepotFull,
    NoReachableStop,
    NoTruck,
}

#[derive(Default, Serialize, Deserialize)]
struct Storage {
    stored: u64,
    overflow_lost: u128,
    remainder: u64,
}

impl Storage {
    fn process(&mut self, rate: u64, elapsed: u64) -> u64 {
        if rate == 0 || self.stored == 0 {
            return 0;
        }
        let work = u128::from(rate) * u128::from(elapsed) + u128::from(self.remainder);
        let take = (work / u128::from(TICKS_PER_HOUR)).min(u128::from(self.stored)) as u64;
        self.stored -= take;
        self.remainder = if self.stored == 0 {
            0
        } else {
            (work % u128::from(TICKS_PER_HOUR)) as u64
        };
        take
    }

    fn unload(&mut self, cargo: &mut u64, capacity: u64, now: u64, deadline: u64) {
        let take = (*cargo).min(capacity - self.stored);
        self.stored += take;
        *cargo -= take;
        if now >= deadline {
            self.overflow_lost += u128::from(std::mem::take(cargo));
        }
    }
}

#[derive(Serialize, Deserialize)]
pub struct GarbageDepot {
    storage: Storage,
    #[serde(deserialize_with = "crate::world_command::bounded_command_vec::<_, _, MAX_LIST>")]
    bays: Vec<Bay>,
    #[serde(deserialize_with = "crate::world_command::bounded_command_vec::<_, _, MAX_ROSTER>")]
    roster: Vec<Option<HumanID>>,
    process_at: u64,
    next_attempt: u64,
    next_serial: u64,
    next_bay: u8,
    outcomes: BTreeMap<u64, [u64; 3]>,
    pub blocker: GarbageBlocker,
    pub last_unload_timeout: Option<u64>,
    pub unload_timeouts: u64,
    pub overtime_ticks: u64,
}

impl GarbageDepot {
    fn is_full(&self) -> bool {
        self.vehicles().any(|(_, _, trip)| {
            self.blocker == GarbageBlocker::DepotFull
                || trip.is_some_and(|trip| trip.blocker() == GarbageBlocker::DepotFull)
        })
    }

    /// Whether this depot has commissioned frontage. A bay can await a replacement truck.
    pub fn has_access(&self) -> bool {
        !self.bays.is_empty()
    }

    pub fn stored_q8(&self) -> u64 {
        self.storage.stored
    }
    pub fn overflow_lost_q8(&self) -> u128 {
        self.storage.overflow_lost
    }
    pub fn roster(&self) -> &[Option<HumanID>] {
        &self.roster
    }
    pub fn vehicles(&self) -> impl Iterator<Item = (u8, VehicleID, Option<&GarbageTrip>)> {
        self.bays
            .iter()
            .enumerate()
            .filter_map(|(i, bay)| Some((i as u8, bay.truck?, bay.trip.as_ref())))
    }
    fn book(&mut self, now: u64, outcome: Outcome) {
        self.outcomes.entry(now).or_default()[outcome as usize] += 1;
    }
    pub fn performance_permille(&self, now: u64) -> u16 {
        // A depot without commissioned frontage or a live truck performs nothing;
        // reporting full performance for it would credit collection that never runs.
        if !self.has_access() || self.vehicles().next().is_none() {
            return 0;
        }
        let first = now.saturating_sub(PERFORMANCE_WINDOW - 1);
        let (on_time, count) = self.outcomes.range(first..=now).fold(
            (0u128, 0u128),
            |(on_time, count), (_, outcome)| {
                (
                    on_time + u128::from(outcome[0]),
                    count + outcome.iter().copied().map(u128::from).sum::<u128>(),
                )
            },
        );
        if count < 8 {
            1000
        } else {
            (on_time * 1000 / count) as u16
        }
    }
}

#[derive(Clone, Copy)]
enum Outcome {
    OnTime,
    Late,
    Dropped,
}

#[derive(Serialize, Deserialize)]
struct Bay {
    apron: FireApronPreview,
    truck: Option<VehicleID>,
    trip: Option<GarbageTrip>,
}

#[derive(Serialize, Deserialize)]
pub struct GarbageTrip {
    serial: u64,
    pub phase: ServiceTripPhase,
    pub wake_at: u64,
    pub onboard_q8: u64,
    pub next_stop: u16,
    #[serde(deserialize_with = "crate::world_command::bounded_command_vec::<_, _, MAX_LIST>")]
    stops: Vec<PlannedStop>,
    #[serde(deserialize_with = "crate::world_command::bounded_command_vec::<_, _, MAX_LIST>")]
    crew: Vec<Option<HumanID>>,
    return_leg: Option<DriveLeg>,
    movement_deadline: u64,
    unloading_since: Option<u64>,
    unload_deadline: u64,
    recover: bool,
    returning_routed: bool,
    shift: u32,
    crew_at: u64,
}

impl GarbageTrip {
    fn driving_legs(&self) -> impl Iterator<Item = &DriveLeg> {
        use ServiceTripPhase::*;
        let driving = matches!(
            self.phase,
            Boarding | Merging | Outbound | Servicing | Returning
        );
        self.stops
            .iter()
            .skip(usize::from(self.next_stop))
            .map(|stop| &stop.leg)
            .chain(self.return_leg.iter().filter(move |_| driving))
    }

    pub fn stops(&self) -> impl Iterator<Item = &StopClaim> {
        self.stops.iter().map(|stop| &stop.claim)
    }

    pub fn crew(&self) -> &[Option<HumanID>] {
        &self.crew
    }

    pub fn unload_deadline(&self) -> Option<u64> {
        self.unloading_since.map(|_| self.unload_deadline)
    }

    pub fn blocker(&self) -> GarbageBlocker {
        if self.phase == ServiceTripPhase::Unloading && self.onboard_q8 != 0 {
            GarbageBlocker::DepotFull
        } else {
            GarbageBlocker::None
        }
    }

    /// Full lane-clipped geometry, or an empty path while any leg is invalid.
    pub fn route_polyline(&self, map: &Map) -> Vec<Vec3> {
        let mut points = Vec::new();
        for leg in self.driving_legs() {
            let Some(path) =
                Itinerary::service_drive_polyline(map, leg.from, leg.to, &leg.reversed)
            else {
                return Vec::new();
            };
            points.extend(path);
        }
        points.dedup();
        points
    }
}

#[derive(Serialize, Deserialize)]
struct PlannedStop {
    claim: StopClaim,
    leg: DriveLeg,
}

#[derive(Serialize, Deserialize)]
struct DriveLeg {
    from: DirectedLaneAnchor,
    to: DirectedLaneAnchor,
    #[serde(
        deserialize_with = "crate::world_command::bounded_command_vec::<_, _, MAX_ROUTE_LEGS>"
    )]
    reversed: Vec<Traversable>,
}

impl DriveLeg {
    fn new(
        from: DirectedLaneAnchor,
        to: DirectedLaneAnchor,
        reversed: Vec<Traversable>,
    ) -> Result<Self, AccessError> {
        if reversed.len() > MAX_ROUTE_LEGS {
            return Err(AccessError::NoReturnLoop);
        }
        Ok(Self { from, to, reversed })
    }

    fn dependencies(&self) -> impl Iterator<Item = AccessDependency> + '_ {
        [self.from.lane, self.to.lane]
            .into_iter()
            .map(AccessDependency::Lane)
            .chain(self.reversed.iter().map(|step| match step.kind {
                TraverseKind::Lane(lane) => AccessDependency::Lane(lane),
                TraverseKind::Turn(turn) => AccessDependency::Junction(turn.parent),
            }))
    }

    fn valid_shape(&self) -> bool {
        if self.reversed.is_empty() {
            return self.from.lane == self.to.lane && self.from.offset_cm <= self.to.offset_cm;
        }
        let mut current = self.from.lane;
        let mut pieces = self.reversed.rchunks_exact(2);
        for pair in &mut pieces {
            let [lane, turn] = pair else { unreachable!() };
            let (TraverseKind::Lane(lane_id), TraverseKind::Turn(turn_id)) = (lane.kind, turn.kind)
            else {
                return false;
            };
            if lane.dir != TraverseDirection::Forward
                || turn.dir != TraverseDirection::Forward
                || turn_id.bidirectional
                || turn_id.src != current
                || turn_id.dst != lane_id
            {
                return false;
            }
            current = lane_id;
        }
        pieces.remainder().is_empty() && current == self.to.lane
    }

    fn itinerary(&self, map: &Map) -> Option<Itinerary> {
        Itinerary::service_drive(map, self.from, self.to, self.reversed.clone())
    }
}

#[derive(Clone, Copy)]
pub struct GarbageDepotEvent {
    pub site: BuildingID,
    pub episode: u64,
    pub tick: u64,
    pub kind: GarbageDepotEventKind,
}

#[derive(Clone, Copy)]
pub enum GarbageDepotEventKind {
    Full,
    UnloadTimeout,
    Recovered,
}

type DepotEvents = Mutex<Vec<GarbageDepotEvent>>;

#[derive(Default)]
pub struct GarbageDepotEventReader(Arc<DepotEvents>);

impl GarbageDepotEventReader {
    pub fn take_events(&self) -> Vec<GarbageDepotEvent> {
        std::mem::take(&mut *self.0.lock().unwrap())
    }
}

#[derive(Default, Serialize, Deserialize)]
pub struct GarbageFleet {
    #[serde(deserialize_with = "decode_depots")]
    depots: BTreeMap<BuildingID, GarbageDepot>,
    depot_cursor: Option<BuildingID>,
    trip_cursor: Option<BayKey>,
    ledger_day: u64,
    #[serde(skip)]
    active: BTreeSet<BayKey>,
    #[serde(skip)]
    attempts: BTreeSet<(u64, BuildingID)>,
    #[serde(skip)]
    provider_cells: BTreeMap<Cell, BTreeSet<BuildingID>>,
    #[serde(skip)]
    access_changes: AccessChanges,
    #[serde(skip)]
    access_index: AccessIndex,
    #[serde(skip)]
    routes: RouteWork,
    #[serde(skip)]
    full_depots: BTreeMap<BuildingID, u64>,
    #[serde(skip)]
    next_episode: u64,
    #[serde(skip)]
    depot_event_readers: Mutex<Vec<Weak<DepotEvents>>>,
}

fn decode_depots<'de, D: Deserializer<'de>>(
    d: D,
) -> Result<BTreeMap<BuildingID, GarbageDepot>, D::Error> {
    decode_unique_map(d, DecodeLimits::current().buildings)
}

impl GarbageFleet {
    fn schedule_depot(&mut self, site: BuildingID, now: u64) {
        let depot = self.depots.get_mut(&site).unwrap();
        self.attempts.remove(&(depot.next_attempt, site));
        depot.blocker = GarbageBlocker::Staffing;
        depot.next_attempt = now;
        self.attempts.insert((now, site));
        self.update_depot_events(site, now, false);
    }

    pub fn depot(&self, id: BuildingID) -> Option<&GarbageDepot> {
        self.depots.get(&id)
    }

    pub fn blocker(&self, id: BuildingID) -> GarbageBlocker {
        self.depot(id).map_or(GarbageBlocker::NoAccess, |depot| {
            if depot.has_access() && depot.bays.iter().all(|bay| bay.truck.is_none()) {
                GarbageBlocker::NoTruck
            } else {
                depot.blocker
            }
        })
    }
    /// Live assignments that lost at least one of their stops to a competing depot.
    pub fn contested_assignments(&self) -> u64 {
        self.routes.contested_assignments
    }

    pub fn depots(&self) -> impl Iterator<Item = (BuildingID, &GarbageDepot)> {
        self.depots.iter().map(|(&site, depot)| (site, depot))
    }

    /// Membership in the display index of full depots.
    pub fn is_depot_full(&self, site: BuildingID) -> bool {
        self.full_depots.contains_key(&site)
    }

    /// Receive live transitions and timeout receipts from this boundary onward.
    pub fn subscribe_depot_events(&self) -> GarbageDepotEventReader {
        let reader = GarbageDepotEventReader::default();
        let mut readers = self.depot_event_readers.lock().unwrap();
        readers.retain(|reader| reader.strong_count() != 0);
        readers.push(Arc::downgrade(&reader.0));
        reader
    }

    /// Keep episode IDs and stage new events while a detached copy is prepared.
    pub fn depot_events_for_map_copy(&self) -> impl FnOnce(&mut Self) -> GarbageDepotEventReader {
        let full_depots = self.full_depots.clone();
        let next_episode = self.next_episode;
        move |copy| {
            copy.full_depots = full_depots;
            copy.next_episode = next_episode;
            copy.subscribe_depot_events()
        }
    }

    /// Move the live readers to the published copy and append its staged events.
    pub fn continue_depot_events(&mut self, source: &mut Self, staged: GarbageDepotEventReader) {
        let readers = self.depot_event_readers.get_mut().unwrap();
        *readers = std::mem::take(source.depot_event_readers.get_mut().unwrap());
        Self::append_depot_events(readers, &staged.take_events());
    }

    fn append_depot_events(readers: &mut Vec<Weak<DepotEvents>>, events: &[GarbageDepotEvent]) {
        if events.is_empty() {
            return;
        }
        readers.retain(|reader| {
            let Some(reader) = reader.upgrade() else {
                return false;
            };
            reader.lock().unwrap().extend_from_slice(events);
            true
        });
    }

    fn update_depot_events(&mut self, site: BuildingID, tick: u64, timed_out: bool) {
        use GarbageDepotEventKind::*;

        let full = self.depots.get(&site).is_some_and(GarbageDepot::is_full);
        let previous = self.full_depots.get(&site).copied();
        if full == previous.is_some() && !timed_out {
            return;
        }
        let episode = previous.unwrap_or_else(|| {
            self.next_episode += 1;
            self.next_episode
        });
        if full {
            self.full_depots.insert(site, episode);
        } else {
            self.full_depots.remove(&site);
        }
        let readers = self.depot_event_readers.get_mut().unwrap();
        let mut publish = |kind| {
            Self::append_depot_events(
                readers,
                &[GarbageDepotEvent {
                    site,
                    episode,
                    tick,
                    kind,
                }],
            );
        };
        if timed_out {
            publish(UnloadTimeout);
        } else if previous.is_none() {
            publish(Full);
        }
        if !full {
            publish(Recovered);
        }
    }

    pub fn vehicle_owner(sim: &Simulation, vehicle: VehicleID) -> Option<(BuildingID, u8)> {
        let registry = sim.read::<ClaimRegistry>();
        let claims = registry.read().unwrap();
        let owner = claims.owner(ClaimKey::Vehicle(vehicle))?;
        (owner.fleet == ServiceKind::Garbage).then_some((owner.site, owner.bay))
    }

    pub(crate) fn encode(&self, sim: &Simulation, output: &mut impl io::Write) -> io::Result<()> {
        if self.depots.is_empty()
            && self.routes.is_empty()
            && self.access_changes.is_empty()
            && self.ledger_day == 0
        {
            return Bincode::encode_writer(&0usize, output);
        }
        let map = sim.map();
        let changed = (!map.changed_garbage_access.is_empty()).then(|| {
            let mut changes = self.access_changes.clone();
            changes.note(&self.access_index, &map.changed_garbage_access);
            changes
        });
        let changes = changed.as_ref().unwrap_or(&self.access_changes);
        Bincode::encode_writer(self, &mut *output)?;
        if !changes.is_empty() || !self.routes.is_empty() {
            Bincode::encode_writer(changes, &mut *output)?;
            self.routes.encode(output)?;
        }
        Ok(())
    }

    pub(crate) fn decode(mut bytes: &[u8]) -> io::Result<Self> {
        if bytes == Bincode::encode(&0usize)?.as_slice() {
            return Ok(Self::default());
        }
        let mut fleet: Self = Bincode::decode_bounded_prefix(&mut bytes)?;
        if !bytes.is_empty() {
            fleet.access_changes = Bincode::decode_bounded_prefix(&mut bytes)?;
            fleet.routes = RouteWork::decode(bytes, &fleet.depots)?;
        }
        Ok(fleet)
    }

    fn sync_access_tracking(&mut self, sim: &Simulation) {
        let mut map = sim.map_mut();
        map.garbage_access_tracking = !self.depots.is_empty();
        if self.depots.is_empty() {
            self.depot_cursor = None;
            self.trip_cursor = None;
            self.access_changes = AccessChanges::default();
            map.changed_garbage_access.clear();
            self.routes.restart_attribution();
        }
    }
}

fn prototype(
    building: &Building,
) -> Option<(&'static prototypes::ServicePrototype, WasteServiceSpec)> {
    let proto = try_prototype(ServiceID::from(building.kind.as_goods_company()?))?;
    Some((proto, proto.waste?))
}

fn owner(site: BuildingID, bay: u8, serial: Option<u64>) -> ClaimOwner {
    ClaimOwner {
        fleet: ServiceKind::Garbage,
        site,
        bay,
        trip: serial.map(|serial| TripId { site, serial }),
        role: None,
    }
}

fn crew_owner(owner: ClaimOwner, seat: usize) -> ClaimOwner {
    ClaimOwner {
        role: Some(PersonRole::Crew { seat: seat as u8 }),
        ..owner
    }
}

fn curb_keys(apron: &FireApronPreview, owner: ClaimOwner) -> Vec<(ClaimKey, ClaimOwner)> {
    apron
        .parking_displacements
        .iter()
        .map(|&spot| (ClaimKey::Curb(spot), owner))
        .collect()
}

fn apron_key(apron: &FireApronPreview, owner: ClaimOwner) -> (crate::map::RoadID, BuildingID, u8) {
    (apron.road, owner.site, owner.bay)
}

#[derive(Serialize)]
pub(crate) struct GarbageAccess {
    pub(crate) bays: Vec<(u8, FireApronPreview)>,
    pub(crate) replacement: bool,
}

pub(crate) fn prepare_access(
    sim: &Simulation,
    site: BuildingID,
    work: &mut AccessBudget,
) -> Result<GarbageAccess, AccessError> {
    let (road, door, spec) = {
        let map = sim.map();
        let building = map
            .get(site)
            .filter(|_| map.is_open_site(site))
            .ok_or(AccessError::MissingStation)?;
        let (_, spec) = prototype(building).ok_or(AccessError::MissingStation)?;
        (building.connected_road, building.door_pos, spec)
    };
    if let Some(depot) = sim
        .read::<GarbageFleet>()
        .depot(site)
        .filter(|depot| depot.has_access())
    {
        let mut bays = Vec::new();
        let map = sim.map();
        for (index, bay) in depot.bays.iter().enumerate() {
            work.charge(1)?;
            if bay.truck.is_some() {
                continue;
            }
            let mut apron = bay.apron.clone();
            if !super::fire::reanchor_idle_apron(&map, site, &mut apron)
                || !super::fire::anchor_matches(&apron.arrival, &bay.apron.arrival)
                || !super::fire::anchor_matches(&apron.departure, &bay.apron.departure)
                || super::fire::validate_apron(&map, &apron, false).is_err()
            {
                return Err(AccessError::MissingFrontage);
            }
            bays.push((index as u8, apron));
        }
        if bays.is_empty() {
            return Err(AccessError::AlreadyCommissioned);
        }
        return Ok(GarbageAccess {
            bays,
            replacement: true,
        });
    }
    if let Some(road) = road {
        return prepare_frontage(sim, site, road, door, None, spec, work);
    }
    let roads = sim
        .map()
        .service_retrofit_roads(site, &mut work.0)
        .map_err(|_| AccessError::WorkLimit)?;
    let mut nearest_error = None;
    for road in roads {
        match prepare_frontage(sim, site, road, door, None, spec, work) {
            Ok(access) => return Ok(access),
            Err(AccessError::WorkLimit) => return Err(AccessError::WorkLimit),
            Err(error) => {
                nearest_error.get_or_insert(error);
            }
        }
    }
    Err(nearest_error.unwrap_or(AccessError::MissingFrontage))
}

fn prepare_frontage(
    sim: &Simulation,
    site: BuildingID,
    road: RoadID,
    door: Vec3,
    proposed_building: Option<OBB>,
    spec: WasteServiceSpec,
    work: &mut AccessBudget,
) -> Result<GarbageAccess, AccessError> {
    let mut aprons = Vec::new();
    let mut footprints = Vec::new();
    let mut geometry = Vec::new();
    let mut keys = Vec::new();
    for bay in 0..spec.vehicles {
        let apron = super::access::check_service_bay(
            sim,
            Some(road),
            door,
            proposed_building,
            ReservedBays::from(footprints.as_slice()),
            super::access::ServiceBayDoor::Boarding,
            false,
            work,
        )?;
        let owner = owner(site, bay as u8, None);
        let shapes = apron.protected_footprints();
        geometry.extend(apron.frontage_claims(owner));
        footprints.extend(shapes);
        keys.extend(curb_keys(&apron, owner));
        aprons.push((bay as u8, apron));
    }
    sim.read::<ClaimRegistry>()
        .read()
        .unwrap()
        .check(&keys, &geometry)
        .map_err(|_| AccessError::OccupiedCurb)?;
    Ok(GarbageAccess {
        bays: aprons,
        replacement: false,
    })
}

/// Preview the frontage a newly placed depot can commission for collection.
pub fn preview_new_depot_frontages(
    sim: &Simulation,
    footprint: OBB,
    kind: BuildingKind,
    gen: BuildingGen,
    road: RoadID,
) -> Option<Vec<OBB>> {
    let spec = kind
        .as_goods_company()
        .and_then(|id| try_prototype(ServiceID::from(id)))
        .and_then(|proto| proto.waste)?;
    let prepared = sim
        .map()
        .prepare_special_building(footprint, kind, gen, None, Some(road))
        .ok()?;
    let (road, door, footprint) = prepared.fire_frontage();
    let access = prepare_frontage(
        sim,
        BuildingID::default(),
        road?,
        door,
        Some(footprint),
        spec,
        &mut AccessBudget(APRON_WORK),
    )
    .ok()?;
    Some(
        access
            .bays
            .into_iter()
            .flat_map(|(_, apron)| apron.protected_footprints())
            .collect(),
    )
}

pub(crate) fn commission_new(sim: &mut Simulation, site: BuildingID) {
    if sim
        .map()
        .get(site)
        .filter(|site| site.connected_road.is_some())
        .and_then(prototype)
        .is_none()
    {
        return;
    }
    if let Ok(aprons) = prepare_access(sim, site, &mut AccessBudget(APRON_WORK)) {
        commission(sim, site, aprons);
    }
}

pub(crate) fn commission(sim: &mut Simulation, site: BuildingID, access: GarbageAccess) {
    let now = elapsed_tick(sim).0;
    if access.replacement {
        for (index, apron) in access.bays {
            let truck = spawn_truck(sim, &apron);
            let owner = owner(site, index, None);
            sim.read::<ClaimRegistry>()
                .write()
                .unwrap()
                .try_claim_all(&[(ClaimKey::Vehicle(truck), owner)], &[])
                .expect("new replacement garbage truck");
            sim.write::<GarbageFleet>()
                .depots
                .get_mut(&site)
                .unwrap()
                .bays[usize::from(index)]
            .truck = Some(truck);
        }
        let mut fleet = sim.write::<GarbageFleet>();
        fleet.schedule_depot(site, now);
        return;
    }
    let road = access.bays[0].1.road;
    sim.map_mut().connect_service_frontage(site, road);
    sim.map_mut().garbage_access_tracking = true;

    let (position, spec) = {
        let map = sim.map();
        let building = map.get(site).expect("prepared garbage depot");
        (building.door_pos.xy(), prototype(building).unwrap().1)
    };
    let mut bays = Vec::with_capacity(access.bays.len());
    for (bay, apron) in access.bays {
        let owner = owner(site, bay, None);
        let truck = spawn_truck(sim, &apron);
        let mut keys = curb_keys(&apron, owner);
        keys.push((ClaimKey::Vehicle(truck), owner));
        let shapes = apron.protected_footprints();
        sim.read::<ClaimRegistry>()
            .write()
            .unwrap()
            .try_claim_all(&keys, &apron.frontage_claims(owner))
            .expect("prepared garbage frontage");
        sim.write::<ParkingManagement>().install_service_curb(
            ServiceCurbOwner::Bay { site, bay },
            &apron.parking_displacements,
        );
        sim.map_mut()
            .guard_service_frontage(apron_key(&apron, owner), shapes);
        bays.push(Bay {
            apron,
            truck: Some(truck),
            trip: None,
        });
    }
    let mut fleet = sim.write::<GarbageFleet>();
    let GarbageFleet {
        depots,
        access_index,
        ..
    } = &mut *fleet;
    let depot = depots.entry(site).or_insert_with(|| GarbageDepot {
        storage: Storage::default(),
        bays: Vec::new(),
        roster: vec![None; (spec.vehicles * spec.shift_count * spec.crew_per_trip) as usize],
        process_at: now,
        next_attempt: now,
        next_serial: 0,
        next_bay: 0,
        outcomes: BTreeMap::new(),
        blocker: GarbageBlocker::NoAccess,
        last_unload_timeout: None,
        unload_timeouts: 0,
        overtime_ticks: 0,
    });
    assert!(!depot.has_access());
    depot.bays = bays;
    depot.process_at = now;
    access_index.refresh(site, Some(depot));
    fleet.schedule_depot(site, now);
    fleet
        .provider_cells
        .entry(cell(position, CELL))
        .or_default()
        .insert(site);
    drop(fleet);
    sim.write::<WasteBook>().enabled = true;
    ServiceDemand::enable(sim);
}

fn spawn_truck(sim: &mut Simulation, apron: &FireApronPreview) -> VehicleID {
    let truck = crate::transportation::spawn_fire_truck(sim, apron.bay);
    sim.world.vehicles[truck].vehicle.tint = geom::Color::from_hex(0x64_85_39);
    truck
}

fn anchor_position(map: &Map, anchor: DirectedLaneAnchor) -> Option<Vec3> {
    let points = &map.get(anchor.lane)?.points;
    let offset = anchor.offset_cm as f32 / 100.0;
    (offset <= points.length() + 0.01).then(|| points.point_along(offset))
}

fn dwell_anchor(map: &Map, door: Vec3, max_dwell_s: u32) -> Option<DirectedLaneAnchor> {
    // Candidate A's tested margin and queue storage from G0.
    let lane = map.nearest_lane(door, LaneKind::Driving, Some(40.0))?;
    let points = &map.get(lane)?.points;
    let front = VehicleKind::Truck.width() + 8.0;
    let rear = front + dwell_ticks(u64::MAX, max_dwell_s).div_ceil(45) as f32 * 6.0;
    if points.length() < rear + front {
        return None;
    }
    let offset = points
        .length_at_proj(points.project(door))
        .clamp(rear, points.length() - front);
    Some(DirectedLaneAnchor {
        lane,
        offset_cm: (offset * 100.0).round() as u32,
    })
}

fn dwell_ticks(units_q8: u64, max_seconds: u32) -> u64 {
    let per_minute_q8 = Q8 * 60;
    let cap = u64::from(max_seconds) * TICKS_PER_MINUTE / 60;
    (units_q8.saturating_mul(2 * TICKS_PER_MINUTE) / per_minute_q8).clamp(1, cap)
}

fn estimate_ticks(ms: u64) -> u64 {
    // A leg starts and ends at rest. Allow the nominal acceleration interval
    // in addition to the speed-limit travel time used by DriveSearch.
    ms.saturating_mul(prototypes::TICKS_PER_REALTIME_SECOND)
        .div_ceil(1000)
        .saturating_add((7.0 / VehicleKind::Truck.acceleration() / prototypes::DELTA) as u64)
}

fn leg(
    map: &Map,
    from: DirectedLaneAnchor,
    to: DirectedLaneAnchor,
    work: &mut AccessBudget,
) -> Option<(u64, f32, DriveLeg)> {
    work.charge(1).ok()?;
    let route = DriveSearch::new(from, to).advance_measured(map, work).ok()?;
    finish_leg(from, to, route).ok()
}

fn finish_leg(
    from: DirectedLaneAnchor,
    to: DirectedLaneAnchor,
    (ms, metres, reversed): (u64, f32, Vec<Traversable>),
) -> Result<(u64, f32, DriveLeg), AccessError> {
    Ok((estimate_ticks(ms), metres, DriveLeg::new(from, to, reversed)?))
}

fn capacity_q8(spec: WasteServiceSpec) -> u64 {
    u64::from(spec.storage_units) * Q8
}

fn payload_q8(spec: WasteServiceSpec) -> u64 {
    u64::from(spec.payload_units) * Q8
}

fn powered(sim: &Simulation, site: BuildingID) -> bool {
    sim.map()
        .electricity
        .net_id(site)
        .is_some_and(|net| !sim.read::<ElectricityFlow>().blackout(net))
}

fn worker_ids(sim: &Simulation, site: BuildingID) -> BTreeSet<HumanID> {
    let map = sim.map();
    let infos = sim.read::<BuildingInfos>();
    map.get(site)
        .and_then(|building| active_business(building, &infos, sim.world()))
        .and_then(|business| sim.get(business.company))
        .into_iter()
        .flat_map(|company| &company.workers.0)
        .copied()
        .filter(|&id| {
            sim.get(id)
                .and_then(|human| human.work.as_ref())
                .is_some_and(|work| work.workplace == site)
        })
        .collect()
}

fn refresh_roster(
    sim: &mut Simulation,
    site: BuildingID,
    depot: &mut GarbageDepot,
    spec: WasteServiceSpec,
) -> usize {
    let mut hired = worker_ids(sim, site);
    let count = hired.len();
    let per_shift = (spec.vehicles * spec.crew_per_trip) as usize;
    for seat in &mut depot.roster {
        if seat.is_some_and(|person| !hired.remove(&person)) {
            *seat = None;
        }
    }
    for (index, seat) in depot.roster.iter_mut().enumerate() {
        if seat.is_none() {
            *seat = hired.pop_first();
        }
        let Some(person) = *seat else { continue };
        let shift = index as i32 / per_shift as i32;
        let seconds = 24 * 3600;
        let shifts = spec.shift_count as i32;
        let interval =
            RecTimeInterval::new_daysec(shift * seconds / shifts, (shift + 1) * seconds / shifts);
        if sim
            .get(person)
            .and_then(|human| human.work.as_ref())
            .is_some_and(|work| work.work_inter != interval)
        {
            sim.world.edit_human(person, |human| {
                if let Some(work) = &mut human.work {
                    work.work_inter = interval;
                }
            });
        }
    }
    count
}

fn current_shift(sim: &Simulation, spec: WasteServiceSpec) -> u32 {
    let second = sim.read::<GameTime>().daytime.daysec() as u32;
    ((second + 1) * spec.shift_count - 1) / (24 * 3600)
}

fn crew(
    sim: &Simulation,
    spec: WasteServiceSpec,
    site: BuildingID,
    depot: &GarbageDepot,
    bay: u8,
) -> Option<Vec<Option<HumanID>>> {
    let shift = current_shift(sim, spec);
    let index = ((shift * spec.vehicles + u32::from(bay)) * spec.crew_per_trip) as usize;
    let crew = &depot.roster[index..index + spec.crew_per_trip as usize];
    let registry = sim.read::<ClaimRegistry>();
    let claims = registry.read().unwrap();
    crew.iter()
        .copied()
        .map(|person| {
            let person = person?;
            let human = sim.get(person)?;
            (human.location == Location::Building(site)
                && human
                    .work
                    .as_ref()
                    .is_some_and(|work| work.workplace == site)
                && !claims.deployed(person))
            .then_some(Some(person))
        })
        .collect()
}

fn processing_rate(
    sim: &Simulation,
    site: BuildingID,
    spec: WasteServiceSpec,
    hired: usize,
) -> u64 {
    if !powered(sim, site) {
        return 0;
    }
    let workers = sim.map().get(site).and_then(prototype).unwrap().0.n_workers;
    u64::from(spec.process_per_hour) * Q8 * hired.min(workers as usize) as u64 / u64::from(workers)
}

fn firm_waste_per_hour(building: &Building) -> u32 {
    building
        .kind
        .as_goods_company()
        .and_then(try_prototype)
        .map_or(0, |firm| firm.waste_per_hour_q8())
}

pub fn accepts_waste_collection(map: &Map, site: BuildingID) -> bool {
    map.get(site).is_some_and(|building| {
        map.is_open_site(site) && eligible_for_waste(building, firm_waste_per_hour(building))
    })
}

fn accrue(sim: &Simulation, fleet: &mut GarbageFleet, waste: &mut WasteBook, visit: Visit) {
    let now = visit.minute * TICKS_PER_MINUTE;
    let map = sim.map();
    let Some(building) = map.get(visit.site).filter(|site| map.is_open_site(site.id)) else {
        return;
    };
    let firm_q8 = firm_waste_per_hour(building);
    if !eligible_for_waste(building, firm_q8) {
        return;
    }
    let site = building.id;
    let from = waste
        .site(site)
        .map_or(visit.accrued_from.0, |site| site.accrued_to)
        .max(visit.accrued_from.0);
    let infos = sim.read::<BuildingInfos>();
    let people = crate::map_dynamic::site_occupants(building, &infos, sim, firm_q8 != 0);
    let occupants = sim.population_scale().persons(people);
    let rate = u128::from(occupants) * u128::from(Q8 / 4) + u128::from(firm_q8);
    if rate == 0 && waste.site(site).is_none() {
        return;
    }
    // Tolerates the options-less fast tick path like `health::accrue` does.
    let seed = sim
        .resources
        .try_read::<crate::SimulationOptions>()
        .map(|options| options.seed)
        .unwrap_or(0);
    let jitter = 90 + keyed_roll(seed, visit.minute / 60, site, WASTE_JITTER, 0) % 21;
    let units = (rate * u128::from(jitter) * u128::from(now.saturating_sub(from))
        / (100 * u128::from(TICKS_PER_HOUR)))
    .min(u128::from(u64::MAX)) as u64;
    waste.enabled = true;
    let overflow = waste.overflow(site);
    waste.credit(site, units);
    waste.sites.get_mut(&site).unwrap().accrued_to = now.max(from);
    if !overflow && waste.overflow(site) {
        waste.update_pile(building, true);
    }
    waste
        .cells
        .entry(site)
        .or_insert_with(|| cell(building.door_pos.xy(), CELL));
    if waste.units(site) >= PICKUP_THRESHOLD_Q8 && waste.sites[&site].request.is_none() {
        if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
            eprintln!("DIAG threshold site={site:?} units={} queued={}", waste.units(site), !fleet.provider_cells.is_empty());
        }
        let request = PickupRequest {
            overdue_since: now,
            due_by: now + 2 * COLLECTION_INTERVAL,
            provider: None,
            attributed_by_route: false,
            outcome_booked: false,
            reachable: false,
        };
        if !fleet.provider_cells.is_empty() {
            fleet
                .routes
                .requests
                .insert((request.overdue_since, site), ());
        }
        waste.sites.get_mut(&site).unwrap().request = Some(request);
        waste.index_request(site, request);
    }
}

fn book_outcome(
    fleet: &mut GarbageFleet,
    waste: &mut WasteBook,
    request: PickupRequest,
    now: u64,
    outcome: Outcome,
) {
    if request.outcome_booked {
        return;
    }
    if request.reachable {
        if let Some(depot) = request
            .provider
            .and_then(|site| fleet.depots.get_mut(&site))
        {
            depot.book(now, outcome);
        }
    } else {
        waste.counters.unserved_unreachable += 1;
    }
}

fn expire_requests(fleet: &mut GarbageFleet, waste: &mut WasteBook, now: u64) {
    for _ in 0..REQUEST_STEPS {
        let Some(&(due, site)) = waste.deadlines.first() else {
            break;
        };
        if due > now {
            break;
        }
        waste.deadlines.pop_first();
        fleet
            .routes
            .discard_request((waste.sites[&site].request.unwrap().overdue_since, site));
        if waste.claims.contains_key(&site) {
            let request = waste
                .sites
                .get_mut(&site)
                .unwrap()
                .request
                .as_mut()
                .unwrap();
            let previous = *request;
            request.outcome_booked = true;
            book_outcome(fleet, waste, previous, due, Outcome::Late);
        } else if let Some(request) = waste.sites.get(&site).and_then(|s| s.request) {
            if request.outcome_booked {
                // Already scored (a partial pickup after an earlier expiry left a
                // dispatchable leftover). Keep the request and its flag; do not
                // remove it or charge it a second time.
                continue;
            }
            waste.remove_request(site);
            book_outcome(fleet, waste, request, due, Outcome::Late);
        }
    }
}

struct RouteOffer {
    due: u64,
    stops: Vec<PlannedStop>,
    returning: DriveLeg,
    total_q8: u64,
    ticks: u64,
}

fn plan_route(
    map: &Map,
    waste: &WasteBook,
    depot: &Building,
    spec: WasteServiceSpec,
    apron: &FireApronPreview,
    identity: (u8, VehicleID),
    now: u64,
    search: &mut DepartureSearch,
    work: &mut AccessBudget,
    cleanup: &mut SearchCleanup,
) -> Option<RouteOffer> {
    let radius = prototype(depot)?.0.radius_m;
    let candidates = search.candidates(waste, depot.door_pos.xy(), radius);
    let mut pending = search.pending.take();
    let mut first_candidates = candidates.requests.clone();
    if let Some((key, _)) = &pending {
        first_candidates.retain(|candidate| candidate != key);
        first_candidates.insert(0, *key);
    }
    let bay_apron_dep = apron.departure;
    let bay_apron_arr = apron.arrival;
    let mut from = apron.departure;
    let mut stops: Vec<PlannedStop> = Vec::new();
    let mut returning = None;
    let mut due = 0;
    let mut used = 0;
    let mut ticks = 0u64;
    let mut distance = 0.0;
    while used < payload_q8(spec) && stops.len() < spec.stops_max as usize {
        let mut best: Option<((u64, BuildingID), u64, f32, DriveLeg, u64, DriveLeg)> = None;
        let choices = if stops.is_empty() {
            &first_candidates
        } else {
            &candidates.requests
        };
        for &(overdue, site) in choices {
            if work.0 == 0 {
                break;
            }
            let key = (overdue, site);
            let to = stop_anchor(map, waste, depot, spec, radius, key, now, &stops);
            let Some(to) = to else {
                if stops.is_empty() {
                    search.rejected(key);
                    if pending
                        .as_ref()
                        .is_some_and(|(candidate, _)| *candidate == key)
                    {
                        if let Some((_, proof)) = pending.take() {
                            proof.retire(cleanup);
                        }
                    }
                }
                continue;
            };
            if stops.is_empty() {
                let mut proof = match pending.take() {
                    Some((candidate, proof))
                        if candidate == key && proof.matches(from, to, apron.arrival) =>
                    {
                        proof
                    }
                    stale => {
                        if let Some((_, proof)) = stale {
                            proof.retire(cleanup);
                        }
                        RoundTrip::new(from, to)
                    }
                };
                match proof.advance(map, to, apron.arrival, radius, work, cleanup) {
                    Ok(((score, metres, going), (back_ticks, back))) => {
                        proof.retire(cleanup);
                        best = Some(((score, site), overdue, metres, going, back_ticks, back));
                        break;
                    }
                    Err(AccessError::WorkLimit) => {
                        search.pending = Some((key, proof));
                        return None;
                    }
                    Err(err) => {
                        if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
                            eprintln!(
                                "DIAG roundtrip-err key={key:?} err={err:?} from={from:?} to={to:?} apron_dep={:?} apron_arr={:?}",
                                bay_apron_dep, bay_apron_arr,
                            );
                            for lane in [from.lane, to.lane] {
                                if let Some(l) = map.get(lane) {
                                    eprintln!(
                                        "DIAG lane {lane:?} parent={:?} kind={:?} src={:?} dst={:?} len={}",
                                        l.parent, l.kind, l.src, l.dst, l.points.length(),
                                    );
                                    if let Some(j) = map.get(l.dst) {
                                        for t in j.turns() {
                                            eprintln!(
                                                "DIAG   turn {t:?}"
                                            );
                                        }
                                    }
                                }
                            }
                        }
                        proof.retire(cleanup);
                        search.rejected(key);
                        if work.0 == 0 {
                            return None;
                        }
                        continue;
                    }
                }
            }
            let Some((score, metres, going)) = leg(map, from, to, work) else {
                continue;
            };
            if distance + metres > radius {
                continue;
            }
            let rank = (score, site);
            if best
                .as_ref()
                .is_some_and(|(previous, ..)| rank >= *previous)
            {
                continue;
            }
            let Some((back_ticks, _, back)) = leg(map, to, apron.arrival, work) else {
                continue;
            };
            best = Some((rank, overdue, metres, going, back_ticks, back));
        }
        let Some(((score, site), overdue, metres, going, back_ticks, back)) = best else {
            break;
        };
        if stops.is_empty() {
            due = overdue;
        }
        let planned_q8 = u64::from(waste.units(site)).min(payload_q8(spec) - used) as u32;
        ticks += score;
        let dwell = dwell_ticks(u64::from(planned_q8), spec.max_stop_dwell_s);
        let claim = StopClaim {
            site,
            depot: depot.id,
            bay: identity.0,
            vehicle: identity.1,
            planned_q8,
            claimed_at: now,
            estimated_arrival: now + ticks,
            anchor: going.to,
            expires: now + 2 * ticks + dwell,
        };
        from = going.to;
        stops.push(PlannedStop { claim, leg: going });
        returning = Some((back_ticks, back));
        used += u64::from(planned_q8);
        ticks += dwell;
        distance += metres;
    }
    let Some((back_ticks, returning)) = returning else {
        search.finish_batch(&candidates);
        return None;
    };
    Some(RouteOffer {
        due,
        stops,
        returning,
        total_q8: used,
        ticks: ticks + back_ticks,
    })
}

fn stop_anchor(
    map: &Map,
    waste: &WasteBook,
    depot: &Building,
    spec: WasteServiceSpec,
    radius: f32,
    (overdue, site): RequestKey,
    now: u64,
    stops: &[PlannedStop],
) -> Option<DirectedLaneAnchor> {
    let request = waste.site(site)?.request?;
    if request.overdue_since != overdue
        || request.due_by <= now
        || waste.claims.contains_key(&site)
        || stops.iter().any(|stop| stop.claim.site == site)
    {
        if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
            eprintln!(
                "DIAG stop-anchor stale key={:?} overdue={} due_by={} now={} claimed={} already={}",
                (overdue, site), request.overdue_since, request.due_by, now,
                waste.claims.contains_key(&site),
                stops.iter().any(|stop| stop.claim.site == site),
            );
        }
        return None;
    }
    let building = map.get(site).filter(|site| map.is_open_site(site.id))?;
    if building.door_pos.xy().distance2(depot.door_pos.xy()) > radius * radius {
        if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
            eprintln!("DIAG stop-anchor too-far site={site:?}");
        }
        return None;
    }
    let Some(to) = dwell_anchor(map, building.door_pos, spec.max_stop_dwell_s) else {
        if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
            eprintln!("DIAG stop-anchor no-dwell site={site:?} door={:?}", building.door_pos);
        }
        return None;
    };
    if !(waste.anchor_clear(to)
        && !stops.iter().any(|stop| {
            let previous = stop.claim.anchor;
            previous.lane == to.lane
                && previous.offset_cm.abs_diff(to.offset_cm)
                    <= (VehicleKind::Truck.width() * 100.0) as u32
        }))
    {
        if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
            eprintln!("DIAG stop-anchor unclear site={site:?} anchor={to:?}");
        }
        return None;
    }
    Some(to)
}

struct Assignment {
    site: BuildingID,
    bay: u8,
    truck: VehicleID,
    crew: Vec<Option<HumanID>>,
    offer: RouteOffer,
    shift: u32,
}

fn dispatch(sim: &mut Simulation, fleet: &mut GarbageFleet, waste: &mut WasteBook, now: u64) {
    if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() && now != 0 && now % TICKS_PER_HOUR == 0 {
        eprintln!(
            "DIAG dispatch now={now} req_cells={} attempts={:?} providers={}",
            waste.request_cells.len(),
            fleet.attempts.iter().copied().take(3).collect::<Vec<_>>(),
            fleet.provider_cells.len(),
        );
    }
    if waste.request_cells.is_empty() {
        return;
    }
    let mut assignments = Vec::new();
    for _ in 0..MAX_ATTEMPTS {
        let Some(&(due, site)) = fleet.attempts.first() else {
            break;
        };
        if due > now {
            break;
        }
        fleet.attempts.pop_first();
        let mut depot = fleet.depots.remove(&site).expect("scheduled depot");
        depot.next_attempt = now + TICKS_PER_MINUTE;
        fleet.attempts.insert((depot.next_attempt, site));
        let map = sim.map();
        let building = map.get(site).expect("commissioned garbage site");
        let spec = prototype(building).unwrap().1;
        drop(map);
        let hired = refresh_roster(sim, site, &mut depot, spec);
        let rate = processing_rate(sim, site, spec, hired);
        if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() && now % TICKS_PER_HOUR == 0 {
            eprintln!(
                "DIAG attempt site={site:?} hired={hired} rate={rate} powered={} pending={}",
                powered(sim, site),
                fleet.access_changes.depot_pending(&fleet.access_index, site),
            );
        }
        let mut blocker = if powered(sim, site) {
            GarbageBlocker::Staffing
        } else {
            GarbageBlocker::Power
        };
        if rate != 0
            && !fleet
                .access_changes
                .depot_pending(&fleet.access_index, site)
        {
            let map = sim.map();
            let building = map.get(site).unwrap();
            let first = usize::from(depot.next_bay);
            depot.next_bay = ((first + 1) % depot.bays.len()) as u8;
            for index in (first..depot.bays.len()).chain(0..first) {
                let bay = &depot.bays[index];
                let index = index as u8;
                let Some(truck) = bay.truck.filter(|_| bay.trip.is_none()) else {
                    continue;
                };
                let Some(crew) = crew(sim, spec, site, &depot, index) else {
                    if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() && now % TICKS_PER_HOUR == 0 {
                        eprintln!("DIAG no-crew site={site:?} bay={index} roster={:?}", depot.roster);
                    }
                    continue;
                };
                blocker = GarbageBlocker::NoReachableStop;
                let search = fleet.routes.departures.entry((site, index)).or_default();
                if search.revision != fleet.access_changes.revision {
                    search.revision = fleet.access_changes.revision;
                    if let Some((_, proof)) = search.pending.take() {
                        proof.retire(&mut fleet.routes.cleanup);
                    }
                }
                let Some(offer) = plan_route(
                    &map,
                    waste,
                    building,
                    spec,
                    &bay.apron,
                    (index, truck),
                    now,
                    search,
                    &mut AccessBudget(ROUTE_WORK),
                    &mut fleet.routes.cleanup,
                ) else {
                    if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() && now % TICKS_PER_HOUR == 0 {
                        eprintln!("DIAG no-route site={site:?} bay={index} pending={}", search.pending.is_some());
                    }
                    if search.pending.is_some() {
                        depot.next_bay = index;
                    }
                    break;
                };
                let incoming: u64 = depot
                    .bays
                    .iter()
                    .filter_map(|bay| bay.trip.as_ref())
                    .map(|trip| {
                        trip.onboard_q8
                            + trip
                                .stops
                                .iter()
                                .skip(usize::from(trip.next_stop))
                                .map(|stop| u64::from(stop.claim.planned_q8))
                                .sum::<u64>()
                    })
                    .sum();
                let expected =
                    u128::from(rate) * u128::from(offer.ticks) / u128::from(TICKS_PER_HOUR);
                let free = u128::from(capacity_q8(spec) - depot.storage.stored) + expected;
                if u128::from(offer.total_q8) + u128::from(incoming) > free {
                    blocker = GarbageBlocker::DepotFull;
                    break;
                }
                fleet.routes.discard_departure((site, index));
                assignments.push(Assignment {
                    site,
                    bay: index,
                    truck,
                    crew,
                    offer,
                    shift: current_shift(sim, spec),
                });
                break;
            }
        }
        depot.blocker = blocker;
        fleet.depots.insert(site, depot);
        fleet.update_depot_events(site, now, false);
        if assignments.len() == MAX_ATTEMPTS {
            break;
        }
    }

    assignments.sort_unstable_by_key(|item| (item.offer.due, item.site, item.bay));
    // Attribute the first scored attempt once, using the best estimated route
    // to the stop among the competing plans in this dispatch batch.
    let mut scored = BTreeMap::new();
    for item in &assignments {
        for stop in &item.offer.stops {
            let rank = (stop.claim.estimated_arrival, item.site);
            scored
                .entry(stop.claim.site)
                .and_modify(|old: &mut (u64, BuildingID)| *old = (*old).min(rank))
                .or_insert(rank);
        }
    }
    for (site, (_, provider)) in scored {
        let request = waste
            .sites
            .get_mut(&site)
            .unwrap()
            .request
            .as_mut()
            .unwrap();
        fleet.routes.discard_request((request.overdue_since, site));
        request.reachable = true;
        if !request.attributed_by_route && !request.outcome_booked {
            request.provider = Some(provider);
            request.attributed_by_route = true;
        }
    }

    for assignment in assignments {
        assign(sim, fleet, waste, assignment, now);
    }
}

fn assign(
    sim: &mut Simulation,
    fleet: &mut GarbageFleet,
    waste: &mut WasteBook,
    item: Assignment,
    now: u64,
) -> bool {
    if item
        .offer
        .stops
        .iter()
        .any(|stop| !waste.anchor_clear(stop.claim.anchor))
    {
            if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
                eprintln!("DIAG assign anchor-blocked site={:?}", item.site);
            }
        if item
            .offer
            .stops
            .iter()
            .any(|stop| waste.claims.contains_key(&stop.claim.site))
        {
            fleet.routes.contested_assignments =
                fleet.routes.contested_assignments.saturating_add(1);
        }
        return false;
    }
    let depot = fleet.depots.get_mut(&item.site).unwrap();
    let bay = &mut depot.bays[usize::from(item.bay)];
    let serial = depot.next_serial + 1;
    let idle = owner(item.site, item.bay, None);
    let trip_owner = owner(item.site, item.bay, Some(serial));
    let sweep = SweepClaim::new(bay.apron.departure_sweep, None);
    if !kernel::sweep_clear(sim, item.truck, &sweep, [None; 0]) {
        if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
            eprintln!("DIAG assign sweep-blocked site={:?} truck={:?}", item.site, item.truck);
        }
        return false;
    }
    let mut keys = vec![(ClaimKey::Vehicle(item.truck), trip_owner)];
    keys.extend(item.crew.iter().enumerate().filter_map(|(seat, &person)| {
        Some((ClaimKey::Person(person?), crew_owner(trip_owner, seat)))
    }));
    keys.extend(
        item.offer
            .stops
            .iter()
            .map(|stop| (ClaimKey::Stop(stop.claim.site), trip_owner)),
    );
    if sim
        .read::<ClaimRegistry>()
        .write()
        .unwrap()
        .assign(
            item.truck,
            idle,
            &keys,
            &[GeoClaim::Sweep {
                vehicle: item.truck,
                claim: sweep,
            }],
        )
        .is_err()
    {
        if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
            eprintln!("DIAG assign kernel-rejected site={:?} truck={:?}", item.site, item.truck);
        }
        return false;
    }
    for stop in &item.offer.stops {
        waste.claim(stop.claim);
    }
    for person in item.crew.iter().flatten().copied() {
        kernel::board(sim, item.truck, person);
    }
    depot.next_serial = serial;
    depot.blocker = GarbageBlocker::None;
    if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
        eprintln!("DIAG assign trip-start site={:?} bay={} serial={} stops={}", item.site, item.bay, serial, item.offer.stops.len());
    }
    bay.trip = Some(GarbageTrip {
        serial,
        phase: ServiceTripPhase::Boarding,
        wake_at: now + 1,
        onboard_q8: 0,
        next_stop: 0,
        stops: item.offer.stops,
        crew: item.crew,
        return_leg: Some(item.offer.returning),
        movement_deadline: now + MOTION_TIMEOUT,
        unloading_since: None,
        unload_deadline: 0,
        recover: false,
        returning_routed: false,
        shift: item.shift,
        crew_at: now,
    });
    fleet.active.insert((item.site, item.bay));
    fleet.access_index.refresh(item.site, Some(depot));
    fleet.update_depot_events(item.site, now, false);
    true
}

fn release_stop(sim: &Simulation, waste: &mut WasteBook, stop: StopClaim, owner: ClaimOwner) {
    sim.read::<ClaimRegistry>()
        .write()
        .unwrap()
        .release_all(ClaimTicket::keys(vec![(ClaimKey::Stop(stop.site), owner)]));
    waste.release(stop);
}

fn release_remaining(
    sim: &Simulation,
    waste: &mut WasteBook,
    trip: &mut GarbageTrip,
    owner: ClaimOwner,
) {
    for stop in trip.stops.drain(usize::from(trip.next_stop)..) {
        release_stop(sim, waste, stop.claim, owner);
    }
}

fn current_anchor(map: &Map, vehicle: &crate::VehicleEnt) -> Option<DirectedLaneAnchor> {
    if let Some(traversable) = vehicle.it.get_travers() {
        if let TraverseKind::Lane(lane) = traversable.kind {
            if let Some(anchor) = super::access::current_anchor(map, lane, vehicle.trans.pos) {
                return Some(anchor);
            }
        } else if traversable.raw_points(map).is_some() && !vehicle.it.has_ended(0.0) {
            return None;
        }
    }
    let lane = map.nearest_lane(vehicle.trans.pos, LaneKind::Driving, Some(2.0))?;
    super::access::current_anchor(map, lane, vehicle.trans.pos)
}

fn arrived(sim: &Simulation, truck: VehicleID, anchor: DirectedLaneAnchor) -> bool {
    let vehicle = &sim.world.vehicles[truck];
    vehicle.it.has_ended(sim.read::<GameTime>().timestamp)
        && anchor_position(&sim.map(), anchor)
            .is_some_and(|end| vehicle.trans.pos.is_close(end, 1.0))
        && vehicle.speed.0 < 0.2
}

fn install_leg(sim: &mut Simulation, truck: VehicleID, leg: &DriveLeg) -> bool {
    let Some(itinerary) = leg.itinerary(&sim.map()) else {
        return false;
    };
    let vehicle = &mut sim.world.vehicles[truck];
    vehicle.vehicle.state = VehicleState::Driving;
    vehicle.vehicle.wait_time = 0.0;
    vehicle.it = itinerary;
    true
}

fn begin_recovery(
    sim: &Simulation,
    waste: &mut WasteBook,
    trip: &mut GarbageTrip,
    owner: ClaimOwner,
    now: u64,
) {
    release_remaining(sim, waste, trip, owner);
    trip.recover = true;
    trip.returning_routed = false;
    trip.return_leg = None;
    trip.wake_at = now;
    if matches!(
        trip.phase,
        ServiceTripPhase::Outbound | ServiceTripPhase::Servicing | ServiceTripPhase::Returning
    ) {
        trip.phase = ServiceTripPhase::Returning;
    }
}

fn take_units(
    waste: &WasteBook,
    trip: &GarbageTrip,
    spec: WasteServiceSpec,
    claim: StopClaim,
) -> u64 {
    u64::from(waste.units(claim.site))
        .min(u64::from(claim.planned_q8))
        .min(payload_q8(spec) - trip.onboard_q8)
}

fn pickup(
    sim: &Simulation,
    waste: &mut WasteBook,
    trip: &mut GarbageTrip,
    spec: WasteServiceSpec,
    owner: ClaimOwner,
    now: u64,
) -> Option<(PickupRequest, Outcome)> {
    let claim = trip.stops[usize::from(trip.next_stop)].claim;
    let take = take_units(waste, trip, spec, claim);
    let result = if take == 0 {
        waste.counters.empty_stops += 1;
        None
    } else {
        let overflow = waste.overflow(claim.site);
        let site = waste.sites.get_mut(&claim.site).unwrap();
        site.units_q8 -= take as u32;
        site.last_pickup = Some(now);
        site.last_pickup_delay = site
            .request
            .map(|request| now.saturating_sub(request.overdue_since));
        trip.onboard_q8 += take;
        waste.counters.pickups += 1;
        if overflow && !waste.overflow(claim.site) {
            let map = sim.map();
            if let Some(building) = map.get(claim.site) {
                if super::demand::eligible_for_health(building) {
                    sim.read::<super::demand::ServiceDemand>()
                        .overflow_ended(claim.site, Tick(now));
                }
                waste.update_pile(building, false);
            }
        }
        // Remaining waste keeps its request, original deadline and booking flag;
        // release reindexes it as dispatchable, and expiry will not score it twice.
        let remaining = waste.units(claim.site);
        if remaining < PICKUP_THRESHOLD_Q8 {
            // Waste cleared or below threshold: book the outcome.
            waste.remove_request(claim.site).map(|request| {
                let outcome = if now <= request.due_by {
                    Outcome::OnTime
                } else {
                    Outcome::Late
                };
                (request, outcome)
            })
        } else {
            None
        }
    };
    release_stop(sim, waste, claim, owner);
    trip.next_stop += 1;
    result
}

enum TripStep {
    Continue(Option<(PickupRequest, Outcome)>),
    Done,
    VehicleLost,
}

fn step_trip(
    sim: &mut Simulation,
    waste: &mut WasteBook,
    spec: WasteServiceSpec,
    storage: &mut Storage,
    (site, bay): BayKey,
    apron: &FireApronPreview,
    truck: VehicleID,
    trip: &mut GarbageTrip,
    unload_bay: Option<u8>,
    now: u64,
) -> TripStep {
    use ServiceTripPhase::*;
    let owner = owner(site, bay, Some(trip.serial));
    let noop = TripStep::Continue(None);
    if sim.get(truck).is_none() {
        if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
            let ph = trip.phase;
            eprintln!("DIAG trip-vehicle-lost site={site:?} bay={bay} phase={ph:?}");
        }
        return TripStep::VehicleLost;
    }

    if trip
        .stops
        .iter()
        .skip(usize::from(trip.next_stop))
        .any(|stop| now >= stop.claim.expires)
    {
        waste.counters.missed_pickups += trip
            .stops
            .iter()
            .skip(usize::from(trip.next_stop))
            .filter(|stop| now >= stop.claim.expires)
            .count() as u64;
        begin_recovery(sim, waste, trip, owner, now);
    }
    if trip.wake_at > now {
        return noop;
    }

    if matches!(trip.phase, Merging | Outbound | Returning | Docking) {
        let vehicle = &sim.world.vehicles[truck];
        if vehicle.speed.0 > 0.1
            && !(trip.phase == Returning && trip.recover && !trip.returning_routed)
        {
            trip.movement_deadline = now + MOTION_TIMEOUT;
        }
        if now >= trip.movement_deadline {
            if trip.phase == Outbound {
                begin_recovery(sim, waste, trip, owner, now);
                trip.movement_deadline = now + MOTION_TIMEOUT;
            } else {
                if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
                    let ph = trip.phase;
            eprintln!("DIAG trip-vehicle-lost site={site:?} bay={bay} phase={ph:?}");
                }
                return TripStep::VehicleLost;
            }
        }
    }

    match trip.phase {
        Boarding => {
            kernel::start_sweep(sim, truck, &apron.departure_sweep[1..]);
            trip.phase = Merging;
            if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
                let (w, ns) = (trip.wake_at, trip.next_stop);
                eprintln!("DIAG trip-phase key=({site:?},{bay}) Merging now={now} wake={w} next_stop={ns}");
            }
        }
        Merging if arrived(sim, truck, apron.departure) => {
            sim.read::<ClaimRegistry>()
                .write()
                .unwrap()
                .release_sweep(truck, owner);
            if !trip.recover
                && trip
                    .stops
                    .first()
                    .is_some_and(|stop| install_leg(sim, truck, &stop.leg))
            {
                trip.phase = Outbound;
                if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
                    let (w, ns) = (trip.wake_at, trip.next_stop);
                    eprintln!("DIAG trip-phase key=({site:?},{bay}) Outbound now={now} wake={w} next_stop={ns}");
                }
            } else {
                begin_recovery(sim, waste, trip, owner, now);
                trip.phase = Returning;
                if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
                    let (w, ns) = (trip.wake_at, trip.next_stop);
                    eprintln!("DIAG trip-phase key=({site:?},{bay}) Returning now={now} wake={w} next_stop={ns}");
                }
            }
        }
        Outbound => {
            let stop = &trip.stops[usize::from(trip.next_stop)];
            if arrived(sim, truck, stop.leg.to) {
                let take = take_units(waste, trip, spec, stop.claim);
                trip.phase = Servicing;
                if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
                    let (w, ns) = (trip.wake_at, trip.next_stop);
                    eprintln!("DIAG trip-phase key=({site:?},{bay}) Servicing now={now} wake={w} next_stop={ns}");
                }
                trip.wake_at = now + dwell_ticks(take, spec.max_stop_dwell_s);
            }
        }
        Servicing => {
            let outcome = pickup(sim, waste, trip, spec, owner, now);
            if let Some(stop) = trip.stops.get(usize::from(trip.next_stop)) {
                if install_leg(sim, truck, &stop.leg) {
                    trip.phase = Outbound;
                    if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
                        let (w, ns) = (trip.wake_at, trip.next_stop);
                        eprintln!("DIAG trip-phase key=({site:?},{bay}) Outbound now={now} wake={w} next_stop={ns}");
                    }
                } else {
                    begin_recovery(sim, waste, trip, owner, now);
                }
            } else {
                trip.phase = Returning;
                if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
                    let (w, ns) = (trip.wake_at, trip.next_stop);
                    eprintln!("DIAG trip-phase key=({site:?},{bay}) Returning now={now} wake={w} next_stop={ns}");
                }
            }
            trip.movement_deadline = now + MOTION_TIMEOUT;
            return TripStep::Continue(outcome);
        }
        Returning if !trip.returning_routed => {
            let next = if trip.recover {
                let map = sim.map();
                current_anchor(&map, &sim.world.vehicles[truck]).and_then(|from| {
                    let mut work = AccessBudget(ROUTE_WORK);
                    work.charge(1).ok()?;
                    let (_, reversed) = DriveSearch::new(from, apron.arrival)
                        .advance(&map, &mut work)
                        .ok()?;
                    DriveLeg::new(from, apron.arrival, reversed).ok()
                })
            } else {
                trip.return_leg.take()
            };
            if let Some(leg) = next.filter(|leg| install_leg(sim, truck, leg)) {
                trip.return_leg = Some(leg);
                trip.returning_routed = true;
                trip.movement_deadline = now + MOTION_TIMEOUT;
            } else {
                trip.recover = true;
                trip.wake_at = now + TICKS_PER_MINUTE;
            }
        }
        Returning if arrived(sim, truck, apron.arrival) => {
            let sweep = SweepClaim::new(apron.arrival_sweep, None);
            if kernel::sweep_clear(sim, truck, &sweep, [None; 0])
                && sim
                    .read::<ClaimRegistry>()
                    .write()
                    .unwrap()
                    .activate_sweep(truck, sweep)
            {
                kernel::start_sweep(sim, truck, &apron.arrival_sweep[1..]);
                trip.phase = Docking;
                if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
                    let (w, ns) = (trip.wake_at, trip.next_stop);
                    eprintln!("DIAG trip-phase key=({site:?},{bay}) Docking now={now} wake={w} next_stop={ns}");
                }
            }
        }
        Docking
            if sim.world.vehicles[truck]
                .it
                .has_ended(sim.read::<GameTime>().timestamp)
                && sim.world.vehicles[truck]
                    .trans
                    .pos
                    .is_close(apron.bay.pos, 1.0) =>
        {
            kernel::park_at(sim, truck, apron.bay);
            sim.read::<ClaimRegistry>()
                .write()
                .unwrap()
                .release_sweep(truck, owner);
            trip.unloading_since = Some(now);
            trip.unload_deadline = now + UNLOAD_TIMEOUT;
            trip.phase = Staging;
            if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
                let (w, ns) = (trip.wake_at, trip.next_stop);
                eprintln!("DIAG trip-phase key=({site:?},{bay}) Staging now={now} wake={w} next_stop={ns}");
            }
        }
        Staging | Unloading => {
            if unload_bay == Some(bay) {
                trip.phase = Unloading;
                if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
                    let (w, ns) = (trip.wake_at, trip.next_stop);
                    eprintln!("DIAG trip-phase key=({site:?},{bay}) Unloading now={now} wake={w} next_stop={ns}");
                }
                storage.unload(
                    &mut trip.onboard_q8,
                    capacity_q8(spec),
                    now,
                    trip.unload_deadline,
                );
            } else if now >= trip.unload_deadline {
                storage.overflow_lost += u128::from(std::mem::take(&mut trip.onboard_q8));
            }
            if trip.onboard_q8 == 0 {
                trip.phase = LeavingTruck;
                if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
                    let (w, ns) = (trip.wake_at, trip.next_stop);
                    eprintln!("DIAG trip-phase key=({site:?},{bay}) LeavingTruck now={now} wake={w} next_stop={ns}");
                }
            }
        }
        LeavingTruck => return TripStep::Done,
        _ => {}
    }
    noop
}

fn next_key<T: Copy + Ord>(keys: &BTreeSet<T>, after: &mut Option<T>) -> Option<T> {
    let next = keys
        .range((after.map_or(Unbounded, Excluded), Unbounded))
        .next()
        .or_else(|| keys.first())
        .copied();
    *after = next;
    next
}

fn advance_trips(sim: &mut Simulation, fleet: &mut GarbageFleet, waste: &mut WasteBook, now: u64) {
    for _ in 0..fleet.active.len().min(TRIP_STEPS) {
        let Some((site, index)) = next_key(&fleet.active, &mut fleet.trip_cursor) else {
            break;
        };
        if fleet
            .access_changes
            .depot_pending(&fleet.access_index, site)
        {
            continue;
        }
        let spec = prototype(sim.map().get(site).unwrap()).unwrap().1;
        let mut depot = fleet.depots.remove(&site).unwrap();
        let unloading = depot
            .bays
            .iter()
            .enumerate()
            .filter_map(|(i, bay)| {
                let trip = bay.trip.as_ref()?;
                matches!(
                    trip.phase,
                    ServiceTripPhase::Staging | ServiceTripPhase::Unloading
                )
                .then(|| (trip.unloading_since.unwrap(), i as u8))
            })
            .min()
            .map(|(_, i)| i);
        let bay = &mut depot.bays[usize::from(index)];
        let Some(mut trip) = bay.trip.take() else {
            unreachable!("active garbage trip")
        };
        let truck = bay.truck.unwrap();
        if trip.crew.iter().any(Option::is_some) && trip.shift != current_shift(sim, spec) {
            depot.overtime_ticks = depot
                .overtime_ticks
                .saturating_add(now.saturating_sub(trip.crew_at));
        }
        trip.crew_at = now;
        let overflow = depot.storage.overflow_lost;
        let route_progress = |trip: &GarbageTrip| {
            (
                trip.phase,
                trip.next_stop,
                trip.stops.len(),
                trip.returning_routed,
            )
        };
        let before = route_progress(&trip);
        let result = step_trip(
            sim,
            waste,
            spec,
            &mut depot.storage,
            (site, index),
            &bay.apron,
            truck,
            &mut trip,
            unloading,
            now,
        );
        let discarded = depot.storage.overflow_lost - overflow;
        if discarded != 0 {
            waste.lost += discarded;
            waste.counters.overflow_loss_q8 += discarded;
            depot.last_unload_timeout = Some(now);
            depot.unload_timeouts += 1;
            log::info!("Garbage depot {site:?} unload timed out with {discarded} q8 units aboard");
        }
        let changed = !matches!(&result, TripStep::Continue(_)) || before != route_progress(&trip);
        let outcome = match result {
            TripStep::Continue(outcome) => {
                bay.trip = Some(trip);
                outcome
            }
            TripStep::Done => {
                finish_trip(sim, waste, (site, index), truck, &mut trip, false, now);
                fleet.active.remove(&(site, index));
                None
            }
            TripStep::VehicleLost => {
                let pending = trip
                    .stops
                    .iter()
                    .skip(usize::from(trip.next_stop))
                    .map(|stop| stop.claim.site)
                    .collect::<Vec<_>>();
                finish_trip(sim, waste, (site, index), truck, &mut trip, true, now);
                bay.truck = None;
                fleet.active.remove(&(site, index));
                fleet.access_index.refresh(site, Some(&depot));
                fleet.depots.insert(site, depot);
                fleet.update_depot_events(site, now, discarded != 0);
                book_release(fleet, waste, pending, now);
                sim.read::<crate::ParCommandBuffer<crate::VehicleEnt>>()
                    .kill(truck);
                continue;
            }
        };
        if changed {
            fleet.access_index.refresh(site, Some(&depot));
        }
        fleet.depots.insert(site, depot);
        if changed || discarded != 0 {
            fleet.update_depot_events(site, now, discarded != 0);
        }
        if let Some((request, outcome)) = outcome {
            book_outcome(fleet, waste, request, now, outcome);
        }
    }
}

fn finish_trip(
    sim: &mut Simulation,
    waste: &mut WasteBook,
    (site, bay): BayKey,
    truck: VehicleID,
    trip: &mut GarbageTrip,
    vehicle_lost: bool,
    _now: u64,
) {
    let trip_owner = owner(site, bay, Some(trip.serial));
    release_remaining(sim, waste, trip, trip_owner);
    let at_depot = !vehicle_lost && sim.map().is_open_site(site);
    let position = sim.get(truck).map(|vehicle| vehicle.trans.pos);
    let people: Vec<_> = trip
        .crew
        .iter()
        .enumerate()
        .filter_map(|(seat, &person)| {
            Some((ClaimKey::Person(person?), crew_owner(trip_owner, seat)))
        })
        .collect();
    let registry = sim.read::<ClaimRegistry>();
    let mut claims = registry.write().unwrap();
    claims.release_all(ClaimTicket::keys(people));
    let idle = owner(site, bay, None);
    claims.finish_vehicle(truck, trip_owner, idle);
    if vehicle_lost {
        claims.release_all(ClaimTicket::keys(vec![(ClaimKey::Vehicle(truck), idle)]));
    }
    drop(claims);
    drop(registry);
    for person in trip.crew.iter().flatten().copied() {
        if at_depot {
            let door = sim.map().get(site).unwrap().door_pos;
            sim.world.edit_human(person, |human| {
                human.location = Location::Building(site);
                human.trans.pos = door;
                human.it = Itinerary::NONE;
            });
        } else if let Some(position) = position {
            if sim.get(person).is_some() {
                kernel::exit_truck(sim, person, position, position);
            }
        }
        // The entity's removal hook ejects riders if the vehicle is already absent.
    }
    if vehicle_lost {
        let cargo = u128::from(std::mem::take(&mut trip.onboard_q8));
        waste.lost += cargo;
        waste.counters.truck_loss_q8 += cargo;
    } else {
        assert_eq!(trip.onboard_q8, 0, "finished a garbage trip with cargo");
    }
}

fn book_release(fleet: &mut GarbageFleet, waste: &mut WasteBook, sites: Vec<BuildingID>, now: u64) {
    for site in sites {
        let Some(mut request) = waste.remove_request(site) else {
            continue;
        };
        let outcome = if now > request.due_by {
            Outcome::Late
        } else {
            Outcome::Dropped
        };
        book_outcome(fleet, waste, request, now, outcome);
        request.outcome_booked = true;
        waste.sites.get_mut(&site).unwrap().request = Some(request);
        waste.index_request(site, request);
    }
}

fn process_depots(sim: &mut Simulation, fleet: &mut GarbageFleet, waste: &mut WasteBook, now: u64) {
    for _ in 0..fleet.depots.len().min(DEPOT_STEPS) {
        let next = fleet
            .depots
            .range((fleet.depot_cursor.map_or(Unbounded, Excluded), Unbounded))
            .next()
            .or_else(|| fleet.depots.first_key_value())
            .map(|(&site, _)| site);
        let Some(site) = next else { break };
        fleet.depot_cursor = Some(site);
        let depot = fleet.depots.get_mut(&site).unwrap();
        let spec = prototype(sim.map().get(site).unwrap()).unwrap().1;
        let hired = refresh_roster(sim, site, depot, spec);
        let rate = processing_rate(sim, site, spec, hired);
        let processed = depot
            .storage
            .process(rate, now.saturating_sub(depot.process_at));
        depot.process_at = now;
        waste.processed += u128::from(processed);
        if depot
            .outcomes
            .first_key_value()
            .is_some_and(|(&at, _)| at < now.saturating_sub(PERFORMANCE_WINDOW - 1))
        {
            depot.outcomes = depot
                .outcomes
                .split_off(&now.saturating_sub(PERFORMANCE_WINDOW - 1));
        }
    }
}

fn with_state(
    sim: &mut Simulation,
    f: impl FnOnce(&mut Simulation, &mut GarbageFleet, &mut WasteBook),
) {
    let mut fleet = std::mem::take(&mut *sim.write::<GarbageFleet>());
    let mut waste = std::mem::take(&mut *sim.write::<WasteBook>());
    f(sim, &mut fleet, &mut waste);
    *sim.write::<GarbageFleet>() = fleet;
    *sim.write::<WasteBook>() = waste;
}

pub(super) fn accrue_demand(sim: &mut Simulation) {
    reconcile_access(sim);
    with_state(sim, |sim, fleet, waste| {
        super::health::accrue(sim, waste, |waste, visit| accrue(sim, fleet, waste, visit));
    });
    if std::env::var_os("EGREGORIA_GARBAGE_DIAG").is_some() {
        let waste = sim.read::<WasteBook>();
        let total: u64 = waste.sites.values().map(|site| u64::from(site.units_q8)).sum();
        eprintln!("DIAG accrue sites={} total_q8={} enabled={}", waste.sites.len(), total, waste.enabled);
    }
}

pub(crate) fn update(sim: &mut Simulation) {
    let now = elapsed_tick(sim).0;
    with_state(sim, |sim, fleet, waste| {
        attribute_requests(&sim.map(), fleet, waste, &mut AccessBudget(ROUTE_WORK));
        process_depots(sim, fleet, waste, now);
        // Arrival at the deadline is on time. Expiry runs after servicing.
        advance_trips(sim, fleet, waste, now);
        expire_requests(fleet, waste, now);
        dispatch(sim, fleet, waste, now);
        fleet.routes.cleanup.drain();
        let day = now / COLLECTION_INTERVAL;
        if fleet.ledger_day != day {
            assert!(
                waste.ledger(fleet).is_balanced(),
                "garbage ledger at day boundary"
            );
            fleet.ledger_day = day;
        }
    });
}

pub(crate) fn human_dropped(sim: &mut Simulation, person: HumanID, workplace: Option<BuildingID>) {
    let registry = sim.read::<ClaimRegistry>();
    let claim = registry
        .read()
        .unwrap()
        .owner(ClaimKey::Person(person))
        .copied()
        .filter(|claim| claim.fleet == ServiceKind::Garbage);
    drop(registry);
    if let Some(site) = workplace.or(claim.map(|owner| owner.site)) {
        if let Some(depot) = sim.write::<GarbageFleet>().depots.get_mut(&site) {
            for seat in &mut depot.roster {
                if *seat == Some(person) {
                    *seat = None;
                }
            }
        }
    }
    let Some(owner) = claim else { return };
    let Some(PersonRole::Crew { seat }) = owner.role else {
        return;
    };
    let now = elapsed_tick(sim).0;
    with_state(sim, |sim, fleet, waste| {
        let trip = fleet.depots.get_mut(&owner.site).unwrap().bays[usize::from(owner.bay)]
            .trip
            .as_mut()
            .unwrap();
        trip.crew[usize::from(seat)] = None;
        sim.read::<ClaimRegistry>()
            .write()
            .unwrap()
            .release_all(ClaimTicket::keys(vec![(ClaimKey::Person(person), owner)]));
        begin_recovery(
            sim,
            waste,
            trip,
            ClaimOwner {
                role: None,
                ..owner
            },
            now,
        );
        fleet
            .access_index
            .refresh(owner.site, fleet.depots.get(&owner.site));
    });
}

pub(crate) fn vehicle_dropped(sim: &mut Simulation, truck: VehicleID) {
    let Some((site, index)) = GarbageFleet::vehicle_owner(sim, truck) else {
        return;
    };
    let now = elapsed_tick(sim).0;
    with_state(sim, |sim, fleet, waste| {
        let bay = &mut fleet.depots.get_mut(&site).unwrap().bays[usize::from(index)];
        bay.truck = None;
        if let Some(mut trip) = bay.trip.take() {
            let pending = trip
                .stops
                .iter()
                .skip(usize::from(trip.next_stop))
                .map(|stop| stop.claim.site)
                .collect();
            finish_trip(sim, waste, (site, index), truck, &mut trip, true, now);
            fleet.active.remove(&(site, index));
            fleet.access_index.refresh(site, fleet.depots.get(&site));
            book_release(fleet, waste, pending, now);
        } else {
            sim.read::<ClaimRegistry>()
                .write()
                .unwrap()
                .release_all(ClaimTicket::keys(vec![(
                    ClaimKey::Vehicle(truck),
                    owner(site, index, None),
                )]));
        }
        fleet.update_depot_events(site, now, false);
    });
}

fn disable_depot(
    sim: &mut Simulation,
    fleet: &mut GarbageFleet,
    waste: &mut WasteBook,
    site: BuildingID,
    door: Vec3,
    now: u64,
) {
    let Some(depot) = fleet.depots.get_mut(&site) else {
        return;
    };
    depot.blocker = GarbageBlocker::NoAccess;
    depot.next_bay = 0;
    let bays = std::mem::take(&mut depot.bays);
    fleet.access_index.refresh(site, None);
    let position = cell(door.xy(), CELL);
    if let Some(sites) = fleet.provider_cells.get_mut(&position) {
        sites.remove(&site);
        if sites.is_empty() {
            fleet.provider_cells.remove(&position);
        }
    }
    fleet.attempts.remove(&(depot.next_attempt, site));
    fleet.update_depot_events(site, now, false);
    for (index, mut bay) in bays.into_iter().enumerate() {
        let index = index as u8;
        fleet.routes.discard_departure((site, index));
        let idle = owner(site, index, None);
        fleet.active.remove(&(site, index));
        if let Some(truck) = bay.truck {
            if let Some(mut trip) = bay.trip.take() {
                let pending = trip
                    .stops
                    .iter()
                    .skip(usize::from(trip.next_stop))
                    .map(|stop| stop.claim.site)
                    .collect();
                finish_trip(sim, waste, (site, index), truck, &mut trip, true, now);
                book_release(fleet, waste, pending, now);
            } else {
                sim.read::<ClaimRegistry>()
                    .write()
                    .unwrap()
                    .release_all(ClaimTicket::keys(vec![(ClaimKey::Vehicle(truck), idle)]));
            }
            sim.read::<crate::ParCommandBuffer<crate::VehicleEnt>>()
                .kill(truck);
        }
        sim.read::<ClaimRegistry>()
            .write()
            .unwrap()
            .release_all(ClaimTicket::frontage(idle, curb_keys(&bay.apron, idle)));
        sim.map_mut()
            .release_service_frontage(apron_key(&bay.apron, idle));
        sim.write::<ParkingManagement>().release_service_curb(
            ServiceCurbOwner::Bay { site, bay: index },
            &bay.apron.parking_displacements,
        );
    }
}

pub(crate) fn site_closed(sim: &mut Simulation, building: &Building) {
    if !sim.read::<WasteBook>().enabled {
        return;
    }
    let now = elapsed_tick(sim).0;
    with_state(sim, |sim, fleet, waste| {
        if let Some(request) = waste.lose_site(building) {
            fleet
                .routes
                .discard_request((request.overdue_since, building.id));
            let outcome = if now > request.due_by {
                Outcome::Late
            } else {
                Outcome::Dropped
            };
            book_outcome(fleet, waste, request, now, outcome);
        }
        if let Some(claim) = waste.stop_claim(building.id).copied() {
            let trip = fleet.depots.get_mut(&claim.depot).unwrap().bays[usize::from(claim.bay)]
                .trip
                .as_mut()
                .unwrap();
            let owner = owner(claim.depot, claim.bay, Some(trip.serial));
            begin_recovery(sim, waste, trip, owner, now);
            fleet
                .access_index
                .refresh(claim.depot, fleet.depots.get(&claim.depot));
        }
        disable_depot(sim, fleet, waste, building.id, building.door_pos, now);
        if let Some(depot) = fleet.depots.remove(&building.id) {
            let stored = u128::from(depot.storage.stored);
            waste.lost += stored;
            waste.counters.depot_loss_q8 += stored;
            if fleet.depots.is_empty() {
                fleet.sync_access_tracking(sim);
            }
        }
    });
}

fn valid_leg(map: &Map, leg: &DriveLeg) -> bool {
    leg.valid_shape()
        && [leg.from, leg.to].into_iter().all(|anchor| {
            map.get(anchor.lane)
                .is_some_and(|lane| lane.kind == LaneKind::Driving)
                && anchor_position(map, anchor).is_some()
        })
        && leg.reversed.iter().all(|piece| match piece.kind {
            TraverseKind::Lane(lane) => map
                .get(lane)
                .is_some_and(|lane| lane.kind == LaneKind::Driving),
            TraverseKind::Turn(turn) => map
                .get(turn.parent)
                .and_then(|junction| junction.find_turn(turn))
                .is_some_and(|turn| turn.kind == TurnKind::Driving),
        })
}

impl GarbageFleet {
    pub(super) fn collect_claims(
        &self,
        sim: &Simulation,
        claims: &mut ClaimSet,
    ) -> Result<(), &'static str> {
        use ServiceTripPhase::*;
        let map = sim.map();
        let now = elapsed_tick(sim).0;
        let waste = sim.read::<WasteBook>();
        if !self.depots.is_empty() && !waste.enabled {
            return Err("garbage depots require the enabled waste book");
        }
        if !self.routes.validate(self, &map) {
            return Err("invalid garbage route search");
        }
        let mut anchors = BTreeSet::new();
        for (&site, depot) in &self.depots {
            let building = map.get(site).ok_or("missing garbage depot")?;
            let spec = prototype(building)
                .ok_or("invalid garbage depot prototype")?
                .1;
            if (depot.has_access()
                && (depot.bays.len() != spec.vehicles as usize
                    || usize::from(depot.next_bay) >= depot.bays.len()))
                || (!depot.has_access()
                    && (depot.next_bay != 0 || depot.blocker != GarbageBlocker::NoAccess))
                || depot.storage.stored > capacity_q8(spec)
                || depot.storage.remainder >= TICKS_PER_HOUR
                || depot.process_at > now
                || depot.roster.len()
                    != (spec.vehicles * spec.shift_count * spec.crew_per_trip) as usize
                || depot
                    .roster
                    .iter()
                    .flatten()
                    .any(|&person| sim.get(person).is_none())
                || depot.outcomes.keys().any(|&at| at > now)
                || depot.last_unload_timeout.is_some_and(|at| at > now)
            {
                return Err("invalid garbage depot state");
            }
            let mut serials = BTreeSet::new();
            for (index, bay) in depot.bays.iter().enumerate() {
                let index = index as u8;
                let idle = owner(site, index, None);
                let pending = self
                    .access_changes
                    .pending(AccessDependency::Frontage(bay.apron.road), site);
                super::fire::validate_apron(&map, &bay.apron, pending)?;
                let apron = &bay.apron;
                if !pending {
                    let mut reanchored = apron.clone();
                    if !super::fire::reanchor_idle_apron(&map, site, &mut reanchored)
                        || !super::fire::anchor_matches(&apron.arrival, &reanchored.arrival)
                        || !super::fire::anchor_matches(&apron.departure, &reanchored.departure)
                    {
                        return Err("invalid garbage depot access");
                    }
                }
                claims
                    .frontage(apron.road, site, idle, apron.protected_footprints(), false)
                    .map_err(ClaimConflict::reason)?;
                for &spot in &apron.parking_displacements {
                    claims
                        .curb(spot, idle, ServiceCurbOwner::Bay { site, bay: index })
                        .map_err(ClaimConflict::reason)?;
                }
                let Some(truck) = bay.truck else {
                    if bay.trip.is_some() {
                        return Err("garbage trip has no vehicle");
                    }
                    continue;
                };
                let vehicle = sim
                    .get(truck)
                    .filter(|vehicle| matches!(vehicle.vehicle.kind, VehicleKind::Truck))
                    .ok_or("missing garbage truck")?;
                let Some(trip) = &bay.trip else {
                    if !matches!(vehicle.vehicle.state, VehicleState::ParkedAtDepot)
                        || vehicle.collider.is_some()
                        || vehicle.trans != bay.apron.bay
                    {
                        return Err("invalid idle garbage truck state");
                    }
                    claims
                        .insert(ClaimKey::Vehicle(truck), idle)
                        .map_err(ClaimConflict::reason)?;
                    continue;
                };
                let owner = owner(site, index, Some(trip.serial));
                let next = usize::from(trip.next_stop);
                let parked = matches!(trip.phase, Boarding | Staging | Unloading | LeavingTruck);
                let at_unload = matches!(trip.phase, Staging | Unloading | LeavingTruck);
                let collecting = matches!(trip.phase, Boarding | Merging | Outbound | Servicing);
                let leg_valid = |leg: &DriveLeg| {
                    valid_leg(&map, leg)
                        || (leg.valid_shape()
                            && leg
                                .dependencies()
                                .any(|dep| self.access_changes.pending(dep, site)))
                };
                if trip.serial == 0
                    || trip.serial > depot.next_serial
                    || !serials.insert(trip.serial)
                    || trip.stops.len() > spec.stops_max as usize
                    || next > trip.stops.len()
                    || trip.crew.len() != spec.crew_per_trip as usize
                    || trip.shift >= spec.shift_count
                    || trip.crew_at > now
                    || trip.onboard_q8 > payload_q8(spec)
                    || (matches!(trip.phase, Boarding | Merging)
                        && (next != 0 || trip.onboard_q8 != 0))
                    || (matches!(trip.phase, Outbound | Servicing)
                        && (trip.recover || next == trip.stops.len()))
                    || (!collecting && next != trip.stops.len())
                    || (trip.phase == LeavingTruck && trip.onboard_q8 != 0)
                    || (trip.phase == Unloading && trip.onboard_q8 == 0)
                    || (trip.returning_routed && (collecting || trip.return_leg.is_none()))
                    || (!trip.recover
                        && collecting
                        && (trip.return_leg.is_none() || trip.stops.is_empty()))
                    || trip.wake_at
                        > now.saturating_add(
                            TICKS_PER_MINUTE
                                .max(dwell_ticks(payload_q8(spec), spec.max_stop_dwell_s)),
                        )
                    || trip.movement_deadline > now.saturating_add(MOTION_TIMEOUT)
                    || trip
                        .return_leg
                        .as_ref()
                        .is_some_and(|leg| !at_unload && trip.phase != Docking && !leg_valid(leg))
                    || match trip.unloading_since {
                        Some(at) => {
                            !at_unload
                                || at > now
                                || at.checked_add(UNLOAD_TIMEOUT) != Some(trip.unload_deadline)
                        }
                        None => at_unload || trip.unload_deadline != 0,
                    }
                    || parked != matches!(vehicle.vehicle.state, VehicleState::ParkedAtDepot)
                    || (parked && (vehicle.collider.is_some() || vehicle.trans != bay.apron.bay))
                    || !matches!(
                        trip.phase,
                        Boarding
                            | Merging
                            | Outbound
                            | Servicing
                            | Returning
                            | Docking
                            | Staging
                            | Unloading
                            | LeavingTruck
                    )
                {
                    return Err("invalid garbage trip state");
                }
                let (completed, pending_stops) = trip.stops.split_at(next);
                let planned = |stops: &[PlannedStop]| {
                    stops
                        .iter()
                        .map(|stop| u64::from(stop.claim.planned_q8))
                        .sum::<u64>()
                };
                if trip.onboard_q8 > planned(completed)
                    || trip.onboard_q8 + planned(pending_stops) > payload_q8(spec)
                {
                    return Err("invalid garbage trip cargo");
                }
                claims
                    .insert(ClaimKey::Vehicle(truck), owner)
                    .map_err(ClaimConflict::reason)?;
                claims
                    .trip(TripClaim {
                        owner,
                        vehicle: truck,
                        boarded: true,
                        patient_transport: None,
                        crew_seats: spec.crew_per_trip as u8,
                    })
                    .map_err(ClaimConflict::reason)?;
                for (seat, &person) in trip.crew.iter().enumerate() {
                    if let Some(person) = person {
                        claims
                            .insert(ClaimKey::Person(person), crew_owner(owner, seat))
                            .map_err(ClaimConflict::reason)?;
                    }
                }
                match trip.phase {
                    Boarding | Merging => {
                        claims.sweep(truck, SweepClaim::new(apron.departure_sweep, None))
                    }
                    Docking => claims.sweep(truck, SweepClaim::new(apron.arrival_sweep, None)),
                    _ => {}
                }
                let mut from = completed
                    .last()
                    .map_or(apron.departure, |previous| previous.leg.to);
                for stop in pending_stops {
                    let claim = stop.claim;
                    if claim.depot != site
                        || claim.bay != index
                        || claim.vehicle != truck
                        || claim.planned_q8 == 0
                        || u64::from(claim.planned_q8) > payload_q8(spec)
                        || claim.claimed_at > now
                        || claim.estimated_arrival < claim.claimed_at
                        || claim.expires < claim.estimated_arrival
                        || !leg_valid(&stop.leg)
                        || stop.leg.from != from
                        || claim.anchor != stop.leg.to
                        || !anchor_clear(&anchors, claim.anchor)
                        || waste
                            .site(claim.site)
                            .and_then(|site| site.request)
                            .is_none()
                    {
                        return Err("invalid garbage stop claim");
                    }
                    from = stop.leg.to;
                    anchors.insert((claim.anchor.lane, claim.anchor.offset_cm, claim.site));
                    claims
                        .insert(ClaimKey::Stop(claim.site), owner)
                        .map_err(ClaimConflict::reason)?;
                }
                if (collecting || trip.phase == Returning)
                    && trip.return_leg.as_ref().is_some_and(|leg| {
                        (!pending && leg.to != apron.arrival) || (!trip.recover && leg.from != from)
                    })
                {
                    return Err("invalid garbage return leg");
                }
            }
        }
        if !waste.ledger(self).is_balanced() {
            return Err("garbage ledger does not balance");
        }
        Ok(())
    }

    pub(super) fn restore_indexes(&mut self, sim: &Simulation) {
        self.sync_access_tracking(sim);
        let map = sim.map();
        self.routes.restore_distances(&map, self.access_changes.revision);
        let mut waste = sim.write::<WasteBook>();
        for (&site, depot) in &self.depots {
            if depot.is_full() {
                // Loaded episodes have no live onset to publish.
                self.full_depots.insert(site, 0);
            }
            if !depot.has_access() {
                continue;
            }
            let position = map.get(site).unwrap().door_pos.xy();
            self.provider_cells
                .entry(cell(position, CELL))
                .or_default()
                .insert(site);
            self.attempts.insert((depot.next_attempt, site));
            self.access_index.refresh(site, Some(depot));
            for (index, bay) in depot.bays.iter().enumerate() {
                if let Some(trip) = &bay.trip {
                    self.active.insert((site, index as u8));
                    for stop in trip.stops.iter().skip(usize::from(trip.next_stop)) {
                        let claim = stop.claim;
                        waste.claims.insert(claim.site, claim);
                        waste.anchors.insert((
                            claim.anchor.lane,
                            claim.anchor.offset_cm,
                            claim.site,
                        ));
                    }
                }
            }
        }
        let records = waste
            .sites
            .iter()
            .map(|(&site, &record)| (site, record))
            .collect::<Vec<_>>();
        for (site, record) in records {
            let building = map.get(site).unwrap();
            waste.cells.insert(site, cell(building.door_pos.xy(), CELL));
            if let Some(request) = record.request {
                waste.index_request(site, request);
            }
            if record.units_q8 > OVERFLOW_THRESHOLD_Q8 {
                waste.update_pile(building, true);
            }
        }
    }
}

impl WasteBook {
    pub(super) fn validate(&self, sim: &Simulation) -> Result<(), &'static str> {
        let now = elapsed_tick(sim).0;
        let map = sim.map();
        if !self.enabled
            || self.sites.iter().any(|(&site, record)| {
                !map.is_open_site(site)
                    || record.accrued_to > now
                    || record.last_pickup.is_some_and(|at| at > now)
                    || record
                        .last_pickup_delay
                        .zip(record.last_pickup)
                        .is_some_and(|(age, at)| age > at)
                    || record.request.is_some_and(|request| {
                        record.units_q8 < PICKUP_THRESHOLD_Q8
                            || request.overdue_since > now
                            || request.overdue_since.checked_add(2 * COLLECTION_INTERVAL)
                                != Some(request.due_by)
                            || request.attributed_by_route && !request.reachable
                    })
            })
        {
            return Err("invalid waste demand records");
        }
        Ok(())
    }
}

/// Seed a replay-disabled scenario's storage and book the corresponding production.
pub fn seed_fixture_storage(
    sim: &Simulation,
    site: BuildingID,
    stored_q8: u64,
) -> Result<(), &'static str> {
    if sim.read::<crate::Replay>().enabled {
        return Err("garbage fixture storage requires a replay-disabled city");
    }
    let spec = sim
        .map()
        .get(site)
        .and_then(prototype)
        .ok_or("missing fixture depot")?
        .1;
    let mut fleet = sim.write::<GarbageFleet>();
    let depot = fleet
        .depots
        .get_mut(&site)
        .ok_or("uncommissioned fixture depot")?;
    if stored_q8 < depot.storage.stored || stored_q8 > capacity_q8(spec) {
        return Err("fixture storage is outside the depot capacity");
    }
    sim.write::<WasteBook>().produced += u128::from(stored_q8 - depot.storage.stored);
    depot.storage.stored = stored_q8;
    Ok(())
}

/// Commission garbage fleets for legacy depots that lack trucks. Legacy saves
/// carry no fleet data, so the eligible sites come from the map itself, in a
/// stable ID order; sites whose aprons cannot be placed are reported and left
/// for the depot blocker to surface as `NoAccess`/`NoTruck`.
pub(crate) fn migrate_legacy_fleets(sim: &mut Simulation) {
    let mut sites: Vec<BuildingID> = sim
        .map()
        .buildings()
        .iter()
        .filter(|(_, building)| {
            building.connected_road.is_some()
                && prototype(building).is_some()
                && !sim
                    .read::<GarbageFleet>()
                    .depot(building.id)
                    .is_some_and(|depot| depot.bays.iter().any(|bay| bay.truck.is_some()))
        })
        .map(|(site, _)| site)
        .collect();
    sites.sort_unstable();
    for site in sites {
        match prepare_access(sim, site, &mut AccessBudget(APRON_WORK)) {
            Ok(aprons) => commission(sim, site, aprons),
            Err(error) => {
                log::warn!("legacy garbage depot {site:?} was not commissioned: {error:?}");
            }
        }
    }
}
