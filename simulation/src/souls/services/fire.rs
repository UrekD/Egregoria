use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::ops::Bound::{Excluded, Included, Unbounded};

use common::saveload::{Bincode, DecodeLimits, Encoder};
use geom::{Shape, Vec2, Vec3};
use ordered_float::OrderedFloat;
use prototypes::{
    game_secs_to_ticks, try_prototype, FireServiceSpec, GameTime, Money, RecTimeInterval, ServiceID, ServiceKind, Tick, TICKS_PER_DAY,
    TICKS_PER_HOUR, TICKS_PER_MINUTE,
};
use serde::{Deserialize, Serialize};

use super::access::{
    check_apron, check_garbage_apron, check_scene_apron, check_scene_roadside_stop, check_truck_envelope,
    corridor_clear, current_anchor, walking_corridor, AccessBudget, AccessError, DirectedLaneAnchor,
    DriveSearch, FireApronPreview, APRON_WORK, MAX_FIRE_ROUTE,
};
use crate::economy::WalkingComponents;
use crate::map::{BuildingID, BuildingKind, Map, RecordPatch, RoadID, Traversable, TraverseKind};
use crate::map_dynamic::{
    active_business, BuildingInfos, ElectricityFlow, Itinerary, ParkingManagement,
};
use crate::souls::events::{elapsed_tick, fire_incident, FireIncidentView, ServiceIncidents};
use crate::transportation::{
    put_pedestrian_in_transport_grid, Location, TransportGrid, VehicleKind, VehicleState,
};
use crate::world::HumanStorage;
use crate::world_command::Rejection;
use crate::{HumanID, Simulation, VehicleID};

use super::claims::{
    ClaimConflict, ClaimKey, ClaimOwner, ClaimRegistry, ClaimSet, ClaimTicket, GeoClaim, PersonRole,
    ServiceCurbOwner, TripClaim, TripId,
};
use super::kernel::{
    board, exit_truck, park_at, start_sweep, sweep_clear, valid_claim_bounds, QueryWork,
    ServiceTripPhase, SweepClaim,
};

const DISPATCH_ROUTE_WORK: usize = 768;
const DISPATCH_SHARES: [usize; 3] = [2, 4, 2];
const DISPATCH_ATTEMPTS: usize = 8;
const STATION_CELL_METRES: f32 = 512.0;
const STATION_CELL_WORK: usize = 64;
const STATION_SCAN_WORK: usize = 256;
const STATION_CANDIDATES: usize = 16;
const RECOVERY_ROUTE_WORK: usize = 768;
const CANDIDATE_ROUTE_WORK: usize = 192;
const SWEEP_CHECKS_PER_TICK: usize = 4;
const TRIP_STEPS_PER_TICK: usize = 128;
const ROSTER_STEPS_PER_TICK: usize = 32;
const APRON_STEPS_PER_TICK: usize = 64;
const INDEX_WORK_PER_TICK: usize = 256;
const CLEANUP_WORK_PER_TICK: usize = 256;
const WAKE_COOLDOWN: u64 = 10;
const WATCHDOG: u64 = 15 * TICKS_PER_MINUTE;
const HOLD_DEADLINE: u64 = 30 * TICKS_PER_MINUTE;
const RETRY_TICKS: u64 = TICKS_PER_MINUTE;
const HISTORY_LIMIT: usize = 1024;
pub(crate) const SUPPRESSION_MINUTES: u64 = 6;
/// Patrol trips carry this bit in the trip's incident number, below which the
/// bay and the start tick keep every patrol of a station distinct.
const PATROL_MARK: u64 = 1 << 63;
const PATROL_INTERVAL: u64 = 30 * TICKS_PER_MINUTE;
const PATROL_STOP_ATTEMPTS: usize = 4;
const PATROL_RADIUS_M: f32 = 500.0;
const PATROL_RETRY: u64 = 5 * TICKS_PER_MINUTE;
const PATROL_STARTS_PER_TICK: usize = 1;
/// Prevention points a fresh visit adds to the cells around the stop. They
/// fade over `PATROL_FADE` and never add up past the cap.
const PATROL_GAIN: u32 = 12;
const PATROL_CAP: u32 = 20;
const PATROL_FADE: u64 = 4 * TICKS_PER_HOUR;
const PATROL_CELL_METRES: f32 = 64.0;
const PATROL_REACH_CELLS: i32 = 2;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct FireApronQuote {
    pub signature: u64,
    pub curb_spaces: u16,
    pub price: Money,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum FireResponseBlocker {
    Staffing,
    Power,
    SceneAccess(AccessError),
    Route(AccessError),
    CrewLost,
    Held,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum FireResponseEventKind {
    Assigned,
    Boarded,
    Arrived,
    Suppressed,
    Returned,
    Recovered,
    Held,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct FireResponseEvent {
    pub station: BuildingID,
    pub site: BuildingID,
    pub incident: u64,
    pub position: Vec3,
    pub tick: Tick,
    pub kind: FireResponseEventKind,
}

fn patrol_cell(position: Vec2) -> (i32, i32) {
    (
        (position.x / PATROL_CELL_METRES).floor() as i32,
        (position.y / PATROL_CELL_METRES).floor() as i32,
    )
}

impl PatrolCover {
    /// The points left after the linear fade.
    fn faded(&self, now: Tick) -> u32 {
        let age = now.0.saturating_sub(self.at.0);
        if age >= PATROL_FADE {
            return 0;
        }
        (u64::from(self.points) * (PATROL_FADE - age) / PATROL_FADE) as u32
    }
}

#[derive(Clone, Copy, Debug)]
pub struct FireUnitView {
    pub truck: VehicleID,
    pub phase: Option<ServiceTripPhase>,
    /// The burning building, or the stop of a patrol.
    pub incident: Option<BuildingID>,
    pub patrol: bool,
}

#[derive(Clone, Debug)]
pub struct FireStationView {
    /// The first truck out on a call, else the first truck. Per-truck state is in `units`.
    pub truck: VehicleID,
    pub phase: Option<ServiceTripPhase>,
    pub incident: Option<BuildingID>,
    pub blocker: Option<FireResponseBlocker>,
    pub crew: Vec<Option<HumanID>>,
    pub units: Vec<FireUnitView>,
    /// Complete crews indoors and ready to take a truck.
    pub crews_home: usize,
    /// Crews out on a call or a patrol, one per truck on the road.
    pub crews_out: usize,
    /// Alarms raised for buildings inside this station's response reach.
    pub open_calls: usize,
    pub overtime_ticks: u64,
    pub returned: u64,
    pub recovered: u64,
}

impl FireStationView {
    pub fn vehicles_out(&self) -> usize {
        self.units.iter().filter(|unit| unit.phase.is_some()).count()
    }

    pub fn vehicles_home(&self) -> usize {
        self.units.len() - self.vehicles_out()
    }
}

/// One truck, its apron bay and the call it is on.
#[derive(Serialize, Deserialize)]
struct Unit {
    apron: FireApronPreview,
    truck: VehicleID,
    trip: Option<Trip>,
}

/// A station keeps one crew pool and one `Unit` per truck. Unit 0 and the
/// first eight roster seats keep the v0.14 wire layout, so single-truck stock
/// stations encode exactly as before; the rest travels in `StationExtension`.
struct Station {
    roster: Vec<Option<HumanID>>,
    units: Vec<Unit>,
    overtime_ticks: u64,
    returned: u64,
    recovered: u64,
    standby_credit: Option<Standby>,
}

const WIRE_SEATS: usize = 8;
const MAX_ROSTER_SEATS: usize = 256;
const MAX_PATROL_CELLS: usize = 1 << 16;
const MAX_EXTRA_UNITS: usize = prototypes::MAX_FIRE_BAYS as usize - 1;

#[derive(Serialize)]
struct StationWireRef<'a> {
    apron: &'a FireApronPreview,
    truck: VehicleID,
    roster: [Option<HumanID>; WIRE_SEATS],
    trip: &'a Option<Trip>,
    overtime_ticks: u64,
    returned: u64,
    recovered: u64,
}

#[derive(Deserialize)]
struct StationWire {
    apron: FireApronPreview,
    truck: VehicleID,
    roster: [Option<HumanID>; WIRE_SEATS],
    trip: Option<Trip>,
    overtime_ticks: u64,
    returned: u64,
    recovered: u64,
}

impl Serialize for Station {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        let first = &self.units[0];
        let mut roster = [None; WIRE_SEATS];
        for (wire, seat) in roster.iter_mut().zip(&self.roster) {
            *wire = *seat;
        }
        StationWireRef {
            apron: &first.apron,
            truck: first.truck,
            roster,
            trip: &first.trip,
            overtime_ticks: self.overtime_ticks,
            returned: self.returned,
            recovered: self.recovered,
        }
        .serialize(serializer)
    }
}

impl<'de> Deserialize<'de> for Station {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let wire = StationWire::deserialize(deserializer)?;
        Ok(Self {
            roster: wire.roster.to_vec(),
            units: vec![Unit {
                apron: wire.apron,
                truck: wire.truck,
                trip: wire.trip,
            }],
            overtime_ticks: wire.overtime_ticks,
            returned: wire.returned,
            recovered: wire.recovered,
            standby_credit: None,
        })
    }
}

/// Seats past the wire layout and the trucks after the first, saved after the
/// route trailer only for stations that have them.
#[derive(Serialize, Deserialize)]
struct StationExtension {
    #[serde(
        deserialize_with = "crate::world_command::bounded_command_vec::<_, _, MAX_ROSTER_SEATS>"
    )]
    roster_tail: Vec<Option<HumanID>>,
    #[serde(
        deserialize_with = "crate::world_command::bounded_command_vec::<_, _, MAX_EXTRA_UNITS>"
    )]
    units: Vec<UnitExtension>,
    standby_credit: Option<Standby>,
}

#[derive(Serialize, Deserialize)]
struct UnitExtension {
    unit: Unit,
    current_route: bool,
    wake: Option<Tick>,
}

#[derive(Serialize)]
struct StationExtensionRef<'a> {
    roster_tail: &'a [Option<HumanID>],
    units: Vec<UnitExtensionRef<'a>>,
    standby_credit: Option<Standby>,
}

#[derive(Serialize)]
struct UnitExtensionRef<'a> {
    unit: &'a Unit,
    current_route: bool,
    wake: Option<Tick>,
}

#[derive(Serialize)]
struct FleetExtensionRef<'a> {
    stations: BTreeMap<BuildingID, StationExtensionRef<'a>>,
    patrol_next: &'a BTreeMap<BuildingID, Tick>,
    patrol_cover: &'a BTreeMap<(i32, i32), PatrolCover>,
}

/// Required trailer after the route state. Individual entries are sparse.
#[derive(Deserialize)]
struct FleetExtension {
    #[serde(deserialize_with = "decode_extensions")]
    stations: BTreeMap<BuildingID, StationExtension>,
    #[serde(deserialize_with = "decode_patrol_schedule")]
    patrol_next: BTreeMap<BuildingID, Tick>,
    #[serde(deserialize_with = "decode_patrol_cover")]
    patrol_cover: BTreeMap<(i32, i32), PatrolCover>,
}

/// Prevention points a patrol left in a map cell, and when.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
struct PatrolCover {
    points: u32,
    at: Tick,
}

fn decode_extensions<'de, D: serde::Deserializer<'de>>(
    d: D,
) -> Result<BTreeMap<BuildingID, StationExtension>, D::Error> {
    decode_map(d, DecodeLimits::current().buildings)
}

fn decode_patrol_schedule<'de, D: serde::Deserializer<'de>>(
    d: D,
) -> Result<BTreeMap<BuildingID, Tick>, D::Error> {
    decode_map(d, DecodeLimits::current().buildings)
}

fn decode_patrol_cover<'de, D: serde::Deserializer<'de>>(
    d: D,
) -> Result<BTreeMap<(i32, i32), PatrolCover>, D::Error> {
    decode_map(d, MAX_PATROL_CELLS)
}

/// A patrol is a trip to a stop and back that no fire called for.
fn is_patrol(trip: &Trip) -> bool {
    trip.incident & PATROL_MARK != 0
}

impl Unit {
    /// A patrol that can turn into a response from where it is. The last
    /// metres of a return, and the walk back to the door, finish first.
    fn recallable(&self) -> bool {
        self.trip.as_ref().is_some_and(|trip| {
            is_patrol(trip)
                && !trip.failed
                && matches!(
                    trip.phase,
                    ServiceTripPhase::Boarding
                        | ServiceTripPhase::Outbound
                        | ServiceTripPhase::Returning
                )
        })
    }
}

impl Station {
    fn apron(&self) -> &FireApronPreview {
        &self.units[0].apron
    }

    fn aprons(&self) -> Vec<FireApronPreview> {
        self.units.iter().map(|unit| unit.apron.clone()).collect()
    }

    /// Whether a call could take a truck here now.
    fn idle(&self) -> bool {
        self.units
            .iter()
            .any(|unit| unit.trip.is_none() || unit.recallable())
    }

    /// The apron of the truck a new call would take.
    fn dispatch_apron(&self) -> &FireApronPreview {
        let unit = self.units.iter().find(|unit| unit.trip.is_none());
        &unit.unwrap_or(&self.units[0]).apron
    }

    fn busy(&self) -> bool {
        self.units.iter().any(|unit| unit.trip.is_some())
    }
}

#[derive(Serialize, Deserialize)]
struct Trip {
    site: BuildingID,
    incident: u64,
    position: Vec3,
    scene: FireApronPreview,
    scene_reserved: bool,
    crew: [Option<HumanID>; 2],
    phase: ServiceTripPhase,
    phase_since: Tick,
    last_progress: Tick,
    last_positions: [Vec3; 3],
    #[serde(deserialize_with = "decode_route")]
    outbound: Option<Vec<Traversable>>,
    #[serde(deserialize_with = "decode_route")]
    inbound: Option<Vec<Traversable>>,
    #[serde(skip)]
    graph: Option<(u64, u64)>,
    failed: bool,
    suppressed: bool,
    hold_reported: bool,
    retry_at: Tick,
}

/// Opt-in wall-time samples for the scenario runner. These never affect simulation state.
#[derive(Default)]
pub struct FireWorkTiming {
    pub enabled: bool,
    pub movement: std::time::Duration,
    pub access_edits: std::time::Duration,
}

#[derive(Default, Serialize, Deserialize)]
pub struct FireFleet {
    #[serde(deserialize_with = "decode_stations")]
    stations: BTreeMap<BuildingID, Station>,
    #[serde(skip)]
    claims: ClaimRegistry,
    #[serde(skip)]
    outbound: BTreeMap<VehicleID, (BuildingID, u64, [HumanID; 2])>,
    #[serde(skip)]
    active_units: BTreeSet<UnitKey>,
    #[serde(skip)]
    trip_wakes: BTreeSet<(Tick, UnitKey)>,
    #[serde(skip)]
    unit_wake: BTreeMap<UnitKey, Tick>,
    #[serde(skip)]
    assignments: BTreeMap<u64, UnitKey>,
    #[serde(deserialize_with = "decode_history")]
    history: VecDeque<FireResponseEvent>,
    /// One past the highest response index ever written, so a trimmed tail still
    /// numbers its rows (P12-E1).
    #[serde(skip)]
    response_written: u64,
    /// Aprons in bay order, captured before a construction edit.
    #[serde(skip)]
    construction_before: Option<BTreeMap<BuildingID, Option<Vec<FireApronPreview>>>>,
    #[serde(deserialize_with = "decode_alarms")]
    alarms: BTreeMap<(Tick, BuildingID, u64), Alarm>,
    #[serde(skip)]
    due_alarms: [BTreeSet<(Tick, AlarmKey)>; 3],
    #[serde(skip)]
    invalidated_alarms: BTreeSet<(Tick, AlarmKey)>,
    #[serde(skip)]
    station_scan_after: BTreeMap<AlarmKey, StationScanCursor>,
    #[serde(skip)]
    station_scan_rank: BTreeMap<AlarmKey, StationScanRank>,
    /// Roadside lanes already tried for an alarm's scene stop, in stable
    /// frontage order; the alarm retries the next eligible lane when the
    /// first fit cannot complete its round trip.
    #[serde(skip)]
    roadside_lane: LaneProgressWire,
    #[serde(skip)]
    epoch_changed: bool,
    #[serde(skip)]
    maintenance_loaded: bool,
    #[serde(skip)]
    wake_overrides: BTreeMap<UnitKey, Tick>,
    /// When each patrolling station next sends a truck out. Carried by the fleet extension.
    #[serde(skip)]
    patrol_next: BTreeMap<BuildingID, Tick>,
    /// Where patrols have lately passed. Carried by the fleet extension.
    #[serde(skip)]
    patrol_cover: BTreeMap<(i32, i32), PatrolCover>,
    #[serde(skip)]
    alarm_wake_cursor: Option<Option<AlarmKey>>,
    #[serde(skip)]
    alarm_wakes: BTreeMap<AlarmKey, Tick>,
    #[serde(skip)]
    retired_route_work: VecDeque<RouteWork>,
    #[serde(skip)]
    retired_searches: VecDeque<DriveSearch>,
    #[serde(skip)]
    dispatch_work: DispatchWork,
    #[serde(skip)]
    station_grid: StationGrid,
    #[serde(skip)]
    idle_ready: BTreeSet<BuildingID>,
    #[serde(skip)]
    station_ranges: BTreeMap<BuildingID, u16>,
    dispatch_at: Tick,
    roster_at: Tick,
    #[serde(skip)]
    roster_dirty: BTreeSet<BuildingID>,
    #[serde(skip)]
    roster_cursor: Option<BuildingID>,
    #[serde(skip)]
    station_power: BTreeMap<BuildingID, bool>,
    #[serde(skip)]
    road_stations: BTreeMap<RoadID, BTreeSet<BuildingID>>,
    #[serde(skip)]
    changed_aprons: BTreeMap<RoadID, Option<BuildingID>>,
    #[serde(skip)]
    apron_meter: (Tick, usize),
    #[serde(skip)]
    routes: RouteWork,
}

type AlarmKey = (Tick, BuildingID, u64);
/// Wire form of the persisted roadside lane cursors (P1.1): their own
/// optional resource, so snapshots without the entry still decode.
pub(crate) type LaneProgressWire = BTreeMap<AlarmKey, LaneProgress>;

#[derive(Clone, Copy, Default, Serialize, Deserialize)]
pub(crate) struct LaneProgress {
    skipped: usize,
    /// A completed page tried a real crew on this lane and found no loop.
    /// Later pages can contain no candidates at all.
    failed_lane: Option<crate::map::LaneID>,
}

/// A station and the index of one of its trucks.
type UnitKey = (BuildingID, u8);
type StationScanCursor = ((i32, i32), Option<BuildingID>);
type StationScanRank = (f32, BuildingID);

#[derive(Default, Serialize, Deserialize)]
struct FireMaintenance {
    changed_aprons: BTreeMap<RoadID, Option<BuildingID>>,
    apron_meter: (Tick, usize),
    roster_dirty: BTreeSet<BuildingID>,
    roster_cursor: Option<BuildingID>,
    power_changes: BTreeMap<BuildingID, bool>,
    alarm_wake_cursor: Option<Option<AlarmKey>>,
    alarm_wakes: BTreeMap<AlarmKey, Tick>,
    station_scan_after: BTreeMap<AlarmKey, StationScanCursor>,
    /// Roadside lane cursors are persisted as the optional
    /// `fire_lane_progress` resource (P1.1), not inside this wire.
    epoch_changed: bool,
    wake_overrides: BTreeMap<BuildingID, Tick>,
}

impl FireMaintenance {
    fn is_empty(&self) -> bool {
        self.changed_aprons.is_empty()
            && self.roster_dirty.is_empty()
            && self.roster_cursor.is_none()
            && self.power_changes.is_empty()
            && self.alarm_wake_cursor.is_none()
            && self.alarm_wakes.is_empty()
            && self.station_scan_after.is_empty()
            && !self.epoch_changed
            && self.wake_overrides.is_empty()
    }
}

#[derive(Clone, Copy, Default, Debug)]
pub struct DispatchWork {
    pub attempts: usize,
    pub exhausted_geometry: usize,
    pub units: usize,
    pub dispatch_tick_units_max: usize,
    pub index_units: usize,
    pub cleanup_units: usize,
}

#[derive(Default)]
struct StationGrid {
    cells: BTreeMap<(i32, i32), BTreeSet<BuildingID>>,
    radii: BTreeMap<u16, usize>,
}

fn station_cell(position: Vec2) -> (i32, i32) {
    (
        (position.x / STATION_CELL_METRES).floor() as i32,
        (position.y / STATION_CELL_METRES).floor() as i32,
    )
}

fn fire_spec(map: &Map, site: BuildingID) -> Option<FireServiceSpec> {
    let kind = map.get(site)?.kind.as_goods_company()?;
    prototypes::try_prototype(ServiceID::from(kind))?.fire
}

fn station_range(map: &Map, site: BuildingID) -> Option<u16> {
    Some(fire_spec(map, site)?.max_response_m)
}

impl StationGrid {
    fn insert(&mut self, site: BuildingID, door: Vec3, radius: u16) {
        self.cells
            .entry(station_cell(door.xy()))
            .or_default()
            .insert(site);
        *self.radii.entry(radius).or_default() += 1;
    }

    fn remove(&mut self, site: BuildingID, door: Vec3, radius: u16) {
        let cell = station_cell(door.xy());
        if let Some(ids) = self.cells.get_mut(&cell) {
            ids.remove(&site);
            if ids.is_empty() {
                self.cells.remove(&cell);
            }
        }
        if let Some(count) = self.radii.get_mut(&radius) {
            *count -= 1;
            if *count == 0 {
                self.radii.remove(&radius);
            }
        }
    }

    fn scan(
        &self,
        fleet: &FireFleet,
        sim: &Simulation,
        target: Vec3,
        after: Option<StationScanCursor>,
        after_rank: Option<StationScanRank>,
        budget: &mut DispatchBudget,
    ) -> (
        Result<Vec<BuildingID>, FireResponseBlocker>,
        Option<StationScanCursor>,
        Option<StationScanRank>,
    ) {
        let Some((&radius, _)) = self.radii.last_key_value() else {
            return (Err(FireResponseBlocker::Staffing), None, None);
        };
        let min = station_cell(target.xy() - Vec2::splat(f32::from(radius)));
        let max = station_cell(target.xy() + Vec2::splat(f32::from(radius)));
        let after = after.filter(|&(cell, _)| (min.0..=max.0).contains(&cell.0));
        let after_rank = after_rank.map(|(distance, site)| (OrderedFloat(distance), site));
        let mut best = BTreeSet::new();
        let mut blocker = FireResponseBlocker::Staffing;
        let mut cursor = after;
        let mut exhausted = false;
        let mut more_candidates = false;
        let first = after.map_or(Included((min.0, i32::MIN)), |(cell, site)| {
            if site.is_some() {
                Included(cell)
            } else {
                Excluded(cell)
            }
        });

        'cells: for (&cell, ids) in self.cells.range((first, Included((max.0, i32::MAX)))) {
            if budget.cells_probed == STATION_CELL_WORK {
                exhausted = true;
                break;
            }
            budget.cells_probed += 1;
            if (min.1..=max.1).contains(&cell.1) {
                let first = after
                    .filter(|&(last, _)| last == cell)
                    .and_then(|(_, site)| site)
                    .map_or(Unbounded, Excluded);
                for &site in ids.range((first, Unbounded)) {
                    if budget.station_checks == STATION_SCAN_WORK {
                        exhausted = true;
                        break 'cells;
                    }
                    budget.station_checks += 1;
                    cursor = Some((cell, Some(site)));
                    let station = &fleet.stations[&site];
                    let radius = fleet.station_ranges[&site];
                    let distance_sq = station.apron().door.distance2(target);
                    if distance_sq > f32::from(radius).powi(2) {
                        continue;
                    }
                    let rank = (OrderedFloat(distance_sq), site);
                    if after_rank.is_some_and(|after| rank <= after) {
                        continue;
                    }
                    match dispatch_crew(sim, fleet, site, station) {
                        Ok(_) => {
                            best.insert(rank);
                            if best.len() > STATION_CANDIDATES {
                                best.pop_last();
                                more_candidates = true;
                            }
                        }
                        Err(FireResponseBlocker::Power) => blocker = FireResponseBlocker::Power,
                        Err(_) => {}
                    }
                }
            }
            cursor = Some((cell, None));
        }

        let next_rank = more_candidates.then(|| {
            let &(distance, site) = best.last().unwrap();
            (distance.into_inner(), site)
        });
        let result = if best.is_empty() {
            Err(blocker)
        } else {
            Ok(best.into_iter().rev().map(|(_, site)| site).collect())
        };
        (result, cursor.filter(|_| exhausted), next_rank)
    }
}

struct DispatchBudget {
    geometry: AccessBudget,
    route: AccessBudget,
    station_checks: usize,
    cells_probed: usize,
}

impl DispatchBudget {
    fn new() -> Self {
        Self {
            geometry: AccessBudget(APRON_WORK),
            route: AccessBudget(DISPATCH_ROUTE_WORK),
            station_checks: 0,
            cells_probed: 0,
        }
    }

    fn units(&self) -> usize {
        1 + self.station_checks + self.cells_probed + APRON_WORK - self.geometry.0
            + DISPATCH_ROUTE_WORK
            - self.route.0
    }
}

#[derive(Default, Serialize, Deserialize)]
struct RouteWork {
    #[serde(skip)]
    graph: Option<(u64, u64)>,
    #[serde(deserialize_with = "decode_current_routes")]
    current: BTreeSet<BuildingID>,
    /// Current routes of trucks after the first, carried by the station extension.
    #[serde(skip)]
    current_extra: BTreeSet<UnitKey>,
    #[serde(deserialize_with = "decode_payload_map")]
    dispatch: BTreeMap<AlarmKey, DispatchSearch>,
    #[serde(deserialize_with = "decode_recovery_searches")]
    recoveries: BTreeMap<VehicleID, DriveSearch>,
}

#[derive(Serialize, Deserialize)]
struct DispatchSearch {
    scene: FireApronPreview,
    #[serde(deserialize_with = "decode_station_candidates")]
    stations: Vec<BuildingID>,
    search: Option<DriveSearch>,
    #[serde(deserialize_with = "decode_outgoing")]
    outgoing: Option<(u64, Vec<Traversable>)>,
    best: Option<RouteOffer>,
}

#[derive(Serialize, Deserialize)]
struct RouteOffer {
    rank: (u64, BuildingID),
    #[serde(
        deserialize_with = "crate::world_command::bounded_command_vec::<_, _, MAX_FIRE_ROUTE>"
    )]
    outbound: Vec<Traversable>,
    #[serde(
        deserialize_with = "crate::world_command::bounded_command_vec::<_, _, MAX_FIRE_ROUTE>"
    )]
    inbound: Vec<Traversable>,
}

#[derive(Clone, Copy, Serialize, Deserialize)]
struct Alarm {
    due: Tick,
    blocker: Option<FireResponseBlocker>,
}

fn decode_stations<'de, D: serde::Deserializer<'de>>(
    d: D,
) -> Result<BTreeMap<BuildingID, Station>, D::Error> {
    decode_map(d, DecodeLimits::current().buildings)
}

fn decode_alarms<'de, D: serde::Deserializer<'de>>(
    d: D,
) -> Result<BTreeMap<AlarmKey, Alarm>, D::Error> {
    // Older dispatchers kept ended incidents in these maps until their next poll.
    decode_payload_map(d)
}

fn decode_payload_map<'de, D, K, V>(d: D) -> Result<BTreeMap<K, V>, D::Error>
where
    D: serde::Deserializer<'de>,
    K: Ord + Deserialize<'de>,
    V: Deserialize<'de>,
{
    decode_map(d, DecodeLimits::current().input_bytes)
}

fn decode_recovery_searches<'de, D: serde::Deserializer<'de>>(
    d: D,
) -> Result<BTreeMap<VehicleID, DriveSearch>, D::Error> {
    decode_map(d, DecodeLimits::current().buildings)
}

fn decode_map<'de, D, K, V>(d: D, limit: usize) -> Result<BTreeMap<K, V>, D::Error>
where
    D: serde::Deserializer<'de>,
    K: Ord + Deserialize<'de>,
    V: Deserialize<'de>,
{
    struct Visitor<K, V>(usize, std::marker::PhantomData<(K, V)>);
    impl<'de, K, V> serde::de::Visitor<'de> for Visitor<K, V>
    where
        K: Ord + Deserialize<'de>,
        V: Deserialize<'de>,
    {
        type Value = BTreeMap<K, V>;

        fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            write!(formatter, "at most {} unique fire fleet records", self.0)
        }

        fn visit_map<A: serde::de::MapAccess<'de>>(
            self,
            mut map: A,
        ) -> Result<Self::Value, A::Error> {
            if map.size_hint().is_some_and(|count| count > self.0) {
                return Err(serde::de::Error::custom("fire fleet entry limit exceeded"));
            }
            let mut out = BTreeMap::new();
            while let Some(key) = map.next_key()? {
                if out.len() == self.0 || out.contains_key(&key) {
                    return Err(serde::de::Error::custom("invalid fire fleet map"));
                }
                out.insert(key, map.next_value()?);
            }
            Ok(out)
        }
    }
    d.deserialize_map(Visitor(limit, std::marker::PhantomData))
}

fn decode_station_candidates<'de, D: serde::Deserializer<'de>>(
    d: D,
) -> Result<Vec<BuildingID>, D::Error> {
    // Legacy searches can contain candidates cleared before the save.
    decode_station_sites(d, DecodeLimits::current().input_bytes)
}

fn decode_current_routes<'de, D: serde::Deserializer<'de>>(
    d: D,
) -> Result<BTreeSet<BuildingID>, D::Error> {
    Ok(decode_station_sites(d, DecodeLimits::current().buildings)?
        .into_iter()
        .collect())
}

fn decode_station_sites<'de, D: serde::Deserializer<'de>>(
    d: D,
    limit: usize,
) -> Result<Vec<BuildingID>, D::Error> {
    struct Sites(usize);
    impl<'de> serde::de::Visitor<'de> for Sites {
        type Value = Vec<BuildingID>;
        fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            write!(formatter, "at most {} unique fire station sites", self.0)
        }
        fn visit_seq<A: serde::de::SeqAccess<'de>>(
            self,
            mut seq: A,
        ) -> Result<Self::Value, A::Error> {
            if seq.size_hint().is_some_and(|count| count > self.0) {
                return Err(serde::de::Error::custom("fire route site limit exceeded"));
            }
            let mut sites = Vec::new();
            let mut unique = BTreeSet::new();
            while let Some(site) = seq.next_element()? {
                if sites.len() == self.0 || !unique.insert(site) {
                    return Err(serde::de::Error::custom("invalid current fire route sites"));
                }
                sites.push(site);
            }
            Ok(sites)
        }
    }
    d.deserialize_seq(Sites(limit))
}

fn decode_outgoing<'de, D: serde::Deserializer<'de>>(
    d: D,
) -> Result<Option<(u64, Vec<Traversable>)>, D::Error> {
    #[derive(Deserialize)]
    struct Outgoing(
        u64,
        #[serde(
            deserialize_with = "crate::world_command::bounded_command_vec::<_, _, MAX_FIRE_ROUTE>"
        )]
        Vec<Traversable>,
    );
    Ok(Option::<Outgoing>::deserialize(d)?.map(|path| (path.0, path.1)))
}

fn decode_route<'de, D: serde::Deserializer<'de>>(
    d: D,
) -> Result<Option<Vec<Traversable>>, D::Error> {
    #[derive(Deserialize)]
    struct Route(
        #[serde(
            deserialize_with = "crate::world_command::bounded_command_vec::<_, _, MAX_FIRE_ROUTE>"
        )]
        Vec<Traversable>,
    );
    Ok(Option::<Route>::deserialize(d)?.map(|route| route.0))
}

fn decode_history<'de, D: serde::Deserializer<'de>>(
    d: D,
) -> Result<VecDeque<FireResponseEvent>, D::Error> {
    struct Visitor;
    impl<'de> serde::de::Visitor<'de> for Visitor {
        type Value = VecDeque<FireResponseEvent>;

        fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            write!(formatter, "at most {HISTORY_LIMIT} fire response events")
        }

        fn visit_seq<A: serde::de::SeqAccess<'de>>(
            self,
            mut seq: A,
        ) -> Result<Self::Value, A::Error> {
            let mut out = VecDeque::new();
            while let Some(event) = seq.next_element()? {
                if out.len() == HISTORY_LIMIT {
                    return Err(serde::de::Error::custom("too many fire response events"));
                }
                out.push_back(event);
            }
            Ok(out)
        }
    }
    d.deserialize_seq(Visitor)
}

impl FireFleet {
    pub(crate) fn save(
        sim: &Simulation,
        mut output: &mut dyn std::io::Write,
    ) -> std::io::Result<()> {
        let fleet = sim.read::<Self>();
        let revision = access_revision(&sim.map());
        Bincode::encode_writer(&*fleet, &mut output)?;
        let current: BTreeSet<_> = fleet
            .stations
            .iter()
            .filter_map(|(&site, station)| {
                (station.units[0].trip.as_ref()?.graph == Some(revision)).then_some(site)
            })
            .collect();
        let empty = RouteWork::default();
        let routes = if fleet.routes.graph == Some(revision) {
            &fleet.routes
        } else {
            &empty
        };
        Bincode::encode_writer(
            &(&current, &routes.dispatch, &routes.recoveries),
            &mut output,
        )?;
        // Always write the extension framing, even for an empty fleet. EOF at
        // the route boundary must never erase a station's standby credit.
        let stations: BTreeMap<_, _> = fleet
            .stations
            .iter()
            .filter(|(_, station)| {
                station.units.len() > 1
                    || station.roster.len() > WIRE_SEATS
                    || station.standby_credit.is_some()
            })
            .map(|(&site, station)| {
                let units = station.units[1..]
                    .iter()
                    .enumerate()
                    .map(|(index, unit)| UnitExtensionRef {
                        unit,
                        current_route: unit
                            .trip
                            .as_ref()
                            .is_some_and(|trip| trip.graph == Some(revision)),
                        wake: fleet.wake_override(sim, (site, index as u8 + 1)),
                    })
                    .collect();
                let tail = station.roster.get(WIRE_SEATS..).unwrap_or_default();
                (
                    site,
                    StationExtensionRef {
                        roster_tail: tail,
                        units,
                        standby_credit: station.standby_credit,
                    },
                )
            })
            .collect();
        Bincode::encode_writer(
            &FleetExtensionRef {
                stations,
                patrol_next: &fleet.patrol_next,
                patrol_cover: &fleet.patrol_cover,
            },
            output,
        )
    }

    pub(crate) fn load(mut input: &[u8]) -> std::io::Result<Self> {
        let mut fleet: Self = Bincode::decode_bounded_prefix(&mut input)?;
        fleet.routes = Bincode::decode_bounded_prefix(&mut input)?;
        fleet.apply_extension(Bincode::decode_bounded(input)?)?;
        Ok(fleet)
    }

    fn apply_extension(&mut self, extension: FleetExtension) -> std::io::Result<()> {
        let invalid = |reason| std::io::Error::new(std::io::ErrorKind::InvalidData, reason);
        if extension.patrol_next.keys().any(|site| !self.stations.contains_key(site)) {
            return Err(invalid("fire patrol schedule without a station"));
        }
        self.patrol_next = extension.patrol_next;
        self.patrol_cover = extension.patrol_cover;
        for (site, extension) in extension.stations {
            let station = self
                .stations
                .get_mut(&site)
                .ok_or_else(|| invalid("fire station extension without a station"))?;
            if station.units.len() != 1 || station.roster.len() != WIRE_SEATS {
                return Err(invalid("duplicate fire station extension"));
            }
            station.roster.extend(extension.roster_tail);
            station.standby_credit = extension.standby_credit;
            for extension in extension.units {
                let index = station.units.len() as u8;
                if extension.current_route {
                    self.routes.current_extra.insert((site, index));
                }
                if let Some(due) = extension.wake {
                    self.wake_overrides.insert((site, index), due);
                }
                station.units.push(extension.unit);
            }
        }
        Ok(())
    }

    /// The scheduled wake of a truck whose trip would otherwise wake on its own schedule.
    fn wake_override(&self, sim: &Simulation, key: UnitKey) -> Option<Tick> {
        let due = *self.unit_wake.get(&key)?;
        let trip = self.stations[&key.0].units[usize::from(key.1)]
            .trip
            .as_ref()?;
        let active = fire_incident(sim, trip.site).is_some_and(|fire| fire.id == trip.incident);
        (due != trip_wake_time(trip, active)).then_some(due)
    }

    pub(crate) fn save_maintenance(
        sim: &Simulation,
        output: &mut dyn std::io::Write,
    ) -> std::io::Result<()> {
        let fleet = sim.read::<Self>();
        let map = sim.map();
        let power = sim.read::<ElectricityFlow>();
        let now = elapsed_tick(sim);
        let mut changed_aprons = fleet.changed_aprons.clone();
        for road in map.changed_service_roads() {
            if fleet.road_stations.contains_key(&road) {
                changed_aprons.insert(road, None);
            }
        }
        let state = FireMaintenance {
            changed_aprons,
            apron_meter: if fleet.apron_meter.0 == now {
                fleet.apron_meter
            } else {
                (Tick(0), 0)
            },
            roster_dirty: fleet.roster_dirty.clone(),
            roster_cursor: fleet.roster_cursor,
            power_changes: fleet
                .station_power
                .iter()
                .filter_map(|(&site, &was_powered)| {
                    (station_powered(&map, &power, site) != was_powered)
                        .then_some((site, was_powered))
                })
                .collect(),
            alarm_wake_cursor: fleet.alarm_wake_cursor.filter(|_| !fleet.alarms.is_empty()),
            alarm_wakes: fleet
                .alarm_wakes
                .iter()
                .filter(|&(_, last)| now.0.saturating_sub(last.0) < WAKE_COOLDOWN)
                .map(|(&key, &last)| (key, last))
                .collect(),
            station_scan_after: fleet.station_scan_after.clone(),
            epoch_changed: !fleet.alarms.is_empty()
                && fleet.routes.graph != Some(access_revision(&map)),
            wake_overrides: fleet
                .unit_wake
                .keys()
                .filter(|key| key.1 == 0)
                .filter_map(|&key| Some((key.0, fleet.wake_override(sim, key)?)))
                .collect(),
        };
        if state.is_empty() && state.apron_meter.1 == 0 && fleet.station_scan_rank.is_empty() {
            return Ok(());
        }
        Bincode::encode_writer(&state, &mut *output)?;
        // Keep the existing maintenance prefix for snapshots without a ranked continuation.
        if !fleet.station_scan_rank.is_empty() {
            Bincode::encode_writer(&fleet.station_scan_rank, output)?;
        }
        Ok(())
    }

    pub(crate) fn load_maintenance(sim: &Simulation, mut input: &[u8]) -> std::io::Result<()> {
        if input.is_empty() {
            sim.write::<Self>().maintenance_loaded = true;
            return Ok(());
        }
        let state: FireMaintenance = Bincode::decode_bounded_prefix(&mut input)?;
        #[derive(Deserialize)]
        struct RankedCursors(
            #[serde(deserialize_with = "decode_payload_map")] BTreeMap<AlarmKey, StationScanRank>,
        );
        let ranks = if input.is_empty() {
            BTreeMap::new()
        } else {
            Bincode::decode_bounded::<RankedCursors>(input)?.0
        };
        let mut fleet = sim.write::<Self>();
        let buildings = DecodeLimits::current().buildings;
        let roads = DecodeLimits::current().roads;
        let now = elapsed_tick(sim);
        if state.apron_meter.0 > now
            || state.apron_meter.1 > APRON_STEPS_PER_TICK
            || state.changed_aprons.len() > roads.saturating_add(buildings)
            || state.wake_overrides.iter().any(|(site, due)| {
                due.0 > now.0.saturating_add(HOLD_DEADLINE)
                    || fleet
                        .stations
                        .get(site)
                        .is_none_or(|station| station.units[0].trip.is_none())
            })
            || state
                .roster_dirty
                .iter()
                .chain(state.roster_cursor.iter())
                .chain(state.power_changes.keys())
                .any(|site| !fleet.stations.contains_key(site))
            || state
                .alarm_wakes
                .iter()
                .any(|(key, &last)| !fleet.alarms.contains_key(key) || last > now)
            || state
                .station_scan_after
                .keys()
                .any(|key| !fleet.alarms.contains_key(key))
            || ranks.iter().any(|(key, &(distance, _))| {
                !fleet.alarms.contains_key(key) || !distance.is_finite() || distance < 0.0
            })
        {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "invalid fire maintenance state",
            ));
        }
        fleet.changed_aprons = state.changed_aprons;
        fleet.apron_meter = state.apron_meter;
        fleet.roster_dirty = state.roster_dirty;
        fleet.roster_cursor = state.roster_cursor;
        fleet.station_power = state.power_changes;
        fleet.alarm_wake_cursor = state.alarm_wake_cursor;
        fleet.alarm_wakes = state.alarm_wakes;
        fleet.station_scan_after = state.station_scan_after;
        fleet.station_scan_rank = ranks;
        fleet.epoch_changed = state.epoch_changed;
        fleet.maintenance_loaded = true;
        // Overrides of trucks after the first come from the fleet extension.
        fleet.wake_overrides.retain(|key, _| key.1 != 0);
        fleet
            .wake_overrides
            .extend(state.wake_overrides.into_iter().map(|(site, due)| ((site, 0), due)));
        Ok(())
    }

    pub(crate) fn save_lane_progress(
        sim: &Simulation,
        output: &mut dyn std::io::Write,
    ) -> std::io::Result<()> {
        let fleet = sim.read::<Self>();
        // An edit may be saved before dispatch observes it. Such a save
        // omits the stale searches and must also omit their lane indices.
        if fleet.routes.graph != Some(access_revision(&sim.map())) {
            return Bincode::encode_writer(&LaneProgressWire::new(), output);
        }
        Bincode::encode_writer(&fleet.roadside_lane, output)
    }

    pub(crate) fn load_lane_progress(sim: &Simulation, data: &[u8]) -> std::io::Result<()> {
        #[derive(Deserialize)]
        struct Cursors(#[serde(deserialize_with = "decode_payload_map")] LaneProgressWire);
        let wire = Bincode::decode_bounded::<Cursors>(data)?.0;
        let mut fleet = sim.write::<Self>();
        let map = sim.map();
        if wire.iter().any(|(key, progress)| {
            !fleet.alarms.contains_key(key)
                || (progress.skipped == 0 && progress.failed_lane.is_none())
                || progress.skipped > map.lanes().len()
                || progress.failed_lane.is_some_and(|lane| {
                    progress.skipped == map.lanes().len()
                        || map.get(lane).is_none_or(|l| l.kind != crate::map::LaneKind::Driving)
                })
        }) {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "invalid fire lane progress",
            ));
        }
        fleet.roadside_lane = wire;
        Ok(())
    }

    pub fn dispatch_work(&self) -> DispatchWork {
        self.dispatch_work
    }

    fn refresh_station_grid(&mut self, site: BuildingID) {
        let Some(station) = self.stations.get(&site) else {
            return;
        };
        let Some(&range) = self.station_ranges.get(&site) else {
            return;
        };
        let door = station.apron().door;
        let ready = station.idle() && station.roster.iter().flatten().count() >= 2;
        if ready && self.idle_ready.insert(site) {
            self.station_grid.insert(site, door, range);
        } else if !ready && self.idle_ready.remove(&site) {
            self.station_grid.remove(site, door, range);
        }
    }

    fn apron_pending(&self, road: RoadID, site: BuildingID) -> bool {
        self.changed_aprons
            .get(&road)
            .is_some_and(|after| after.is_none_or(|after| site > after))
    }

    fn alarm_class(&self, key: AlarmKey, alarm: Alarm) -> usize {
        if self.routes.dispatch.contains_key(&key) {
            0
        } else if alarm.blocker.is_none() {
            1
        } else {
            2
        }
    }

    fn enqueue(&mut self, key: AlarmKey, alarm: Alarm) {
        if let Some(previous) = self.alarms.insert(key, alarm) {
            for queue in &mut self.due_alarms {
                queue.remove(&(previous.due, key));
            }
            self.invalidated_alarms.remove(&(previous.due, key));
        }
        let class = self.alarm_class(key, alarm);
        self.due_alarms[class].insert((alarm.due, key));
    }

    fn dequeue(&mut self, key: AlarmKey) {
        if let Some(alarm) = self.alarms.remove(&key) {
            for queue in &mut self.due_alarms {
                queue.remove(&(alarm.due, key));
            }
            self.invalidated_alarms.remove(&(alarm.due, key));
        } else {
            self.due_alarms[1].remove(&(key.0, key));
        }
        self.alarm_wakes.remove(&key);
        self.station_scan_after.remove(&key);
        self.station_scan_rank.remove(&key);
        // Retries re-enqueue without dequeuing. Only a retired or assigned
        // alarm reaches this point.
        self.roadside_lane.remove(&key);
        if let Some(search) = self.routes.dispatch.remove(&key) {
            let mut work = RouteWork::default();
            work.dispatch.insert(key, search);
            self.retired_route_work.push_back(work);
        }
    }

    fn pop_due(&mut self, class: usize, now: Tick) -> Option<AlarmKey> {
        let queue = &mut self.due_alarms[class];
        if class == 2
            && self.invalidated_alarms.first().is_some_and(|retired| {
                retired.0 <= now && queue.first().is_none_or(|retry| retired < retry)
            })
        {
            return self.invalidated_alarms.pop_first().map(|(_, key)| key);
        }
        (queue.first()?.0 <= now).then(|| queue.pop_first().unwrap().1)
    }

    fn take_due_attempts(&mut self, now: Tick) -> Vec<AlarmKey> {
        if self
            .due_alarms
            .iter()
            .all(|queue| queue.first().is_none_or(|(due, _)| *due > now))
            && self
                .invalidated_alarms
                .first()
                .is_none_or(|(due, _)| *due > now)
        {
            return Vec::new();
        }
        let mut keys = Vec::with_capacity(DISPATCH_ATTEMPTS);
        for (class, share) in DISPATCH_SHARES.into_iter().enumerate() {
            for _ in 0..share {
                let Some(key) = self.pop_due(class, now) else {
                    break;
                };
                keys.push(key);
            }
        }
        for class in 0..DISPATCH_SHARES.len() {
            while keys.len() < DISPATCH_ATTEMPTS {
                let Some(key) = self.pop_due(class, now) else {
                    break;
                };
                keys.push(key);
            }
        }
        keys
    }

    pub(crate) fn incident_started(&mut self, fire: &FireIncidentView, now: Tick) {
        let key = (fire.alarm_tick, fire.site, fire.id);
        if !self.assignments.contains_key(&fire.id) && !self.alarms.contains_key(&key) {
            self.enqueue(
                key,
                Alarm {
                    due: now,
                    blocker: None,
                },
            );
        }
    }

    pub(crate) fn incident_ended(&mut self, fire: &FireIncidentView, now: Tick) {
        self.dequeue((fire.alarm_tick, fire.site, fire.id));
        if let Some(&unit) = self.assignments.get(&fire.id) {
            self.wake_trip(unit, now);
        }
    }

    fn wake_trip(&mut self, unit: UnitKey, due: Tick) {
        if let Some(old) = self.unit_wake.insert(unit, due) {
            self.trip_wakes.remove(&(old, unit));
        }
        self.trip_wakes.insert((due, unit));
    }

    fn unit(&self, key: UnitKey) -> Option<&Unit> {
        self.stations.get(&key.0)?.units.get(usize::from(key.1))
    }

    fn unit_mut(&mut self, key: UnitKey) -> Option<&mut Unit> {
        self.stations
            .get_mut(&key.0)?
            .units
            .get_mut(usize::from(key.1))
    }

    /// The truck that holds the response to an incident.
    fn assigned_unit(&self, incident: u64) -> Option<(UnitKey, &Unit)> {
        let &key = self.assignments.get(&incident)?;
        Some((key, self.unit(key)?))
    }

    fn request_alarm_wakes(&mut self) {
        if self.alarm_wake_cursor.is_none() {
            self.alarm_wake_cursor = Some(None);
        }
    }

    fn refresh_alarm_wakes(&mut self, now: Tick) {
        while let Some(after) = self.alarm_wake_cursor {
            if self.dispatch_work.index_units == INDEX_WORK_PER_TICK {
                break;
            }
            let next = self
                .alarms
                .range((after.map_or(Unbounded, Excluded), Unbounded))
                .next()
                .map(|(&key, &alarm)| (key, alarm));
            let Some((key, mut alarm)) = next else {
                self.alarm_wake_cursor = None;
                break;
            };
            self.dispatch_work.index_units += 1;
            self.alarm_wake_cursor = Some(Some(key));
            if alarm.blocker.is_none()
                || alarm.due <= now
                || self
                    .alarm_wakes
                    .get(&key)
                    .is_some_and(|last| now.0.saturating_sub(last.0) < WAKE_COOLDOWN)
            {
                continue;
            }
            let earliest = Tick(alarm.due.0.saturating_sub(RETRY_TICKS - WAKE_COOLDOWN));
            let due = now.max(earliest);
            if due < alarm.due {
                alarm.due = due;
                self.alarm_wakes.insert(key, now);
                self.enqueue(key, alarm);
            }
        }
    }

    fn finish_lane_scan(&mut self, key: AlarmKey) {
        if self.station_scan_rank.contains_key(&key) || self.station_scan_after.contains_key(&key) {
            return;
        }
        if let Some(progress) = self.roadside_lane.get_mut(&key) {
            if progress.failed_lane.take().is_some() {
                progress.skipped += 1;
            }
        }
    }

    fn restart_station_scan(&mut self, key: AlarmKey) {
        self.station_scan_rank.remove(&key);
        self.station_scan_after.remove(&key);
        if let Some(progress) = self.roadside_lane.get_mut(&key) {
            progress.failed_lane = None;
            if progress.skipped == 0 {
                self.roadside_lane.remove(&key);
            }
        }
    }

    fn invalidate_routes(&mut self) {
        let previous = std::mem::take(&mut self.routes);
        self.roadside_lane.clear();
        self.station_scan_after.clear();
        self.station_scan_rank.clear();
        let mut invalidated = std::mem::take(&mut self.due_alarms[0]);
        // Merge the smaller index into the larger one. A new search can be
        // retired only once, even if several edits arrive before its retry.
        if self.invalidated_alarms.len() < invalidated.len() {
            std::mem::swap(&mut self.invalidated_alarms, &mut invalidated);
        }
        self.invalidated_alarms.extend(invalidated);
        if !previous.dispatch.is_empty() || !previous.recoveries.is_empty() {
            self.retired_route_work.push_back(previous);
        }
        if !self.alarms.is_empty() {
            self.request_alarm_wakes();
        }
    }

    fn sync_routes(&mut self, revision: (u64, u64)) {
        if self.routes.graph != Some(revision) {
            self.invalidate_routes();
            self.routes.graph = Some(revision);
        }
    }

    fn retire_search(&mut self, search: Option<DriveSearch>) {
        if let Some(search) = search.filter(DriveSearch::has_cleanup) {
            self.retired_searches.push_back(search);
        }
    }

    fn cleanup_routes(&mut self) {
        for _ in 0..CLEANUP_WORK_PER_TICK {
            let Some(work) = self.retired_route_work.front_mut() else {
                let Some(search) = self.retired_searches.front_mut() else {
                    break;
                };
                if !search.discard_one() {
                    self.retired_searches.pop_front();
                }
                self.dispatch_work.cleanup_units += 1;
                continue;
            };
            if let Some(mut entry) = work.dispatch.first_entry() {
                if !entry.get_mut().discard_one() {
                    entry.remove_entry();
                }
            } else if let Some(mut entry) = work.recoveries.first_entry() {
                if !entry.get_mut().discard_one() {
                    entry.remove_entry();
                }
            } else {
                self.retired_route_work.pop_front();
            }
            self.dispatch_work.cleanup_units += 1;
        }
    }

    pub(super) fn set_claim_registry(&mut self, claims: ClaimRegistry) {
        self.claims = claims;
    }

    pub fn enable_sweep_work_samples(&mut self, enabled: bool) {
        self.claims
            .write()
            .unwrap()
            .enable_sweep_work_samples(enabled);
    }

    pub fn take_sweep_work_counts(&self) -> (u64, u64) {
        self.claims.read().unwrap().take_sweep_work_counts()
    }

    pub fn events(&self) -> impl Iterator<Item = &FireResponseEvent> {
        self.history.iter()
    }

    /// Response indices the retained tail covers, counting rows already evicted.
    pub(crate) fn retained_response_range(&self) -> std::ops::Range<u64> {
        let length = self.history.len() as u64;
        let end = self.response_written.max(length);
        end - length..end
    }

    pub(crate) fn response_event_at(&self, index: usize) -> Option<&FireResponseEvent> {
        self.history.get(index)
    }

    pub(crate) fn deployed(&self, id: HumanID) -> bool {
        self.claims.read().unwrap().deployed(id)
    }

    pub(crate) fn station_roster(&self, site: BuildingID) -> Option<&[Option<HumanID>]> {
        self.stations.get(&site).map(|station| station.roster.as_slice())
    }

    pub(crate) fn owns_truck(&self, truck: VehicleID) -> bool {
        self.stations
            .values()
            .any(|station| station.units.iter().any(|unit| unit.truck == truck))
    }

    pub(crate) fn conflicts_with_tram_sweep(
        &self,
        tram: &crate::transportation::tram_grant::Sweep,
    ) -> bool {
        use crate::transportation::tram_footprint::Footprint;
        use crate::transportation::tram_grant::ClaimState;
        self.claims
            .read()
            .unwrap()
            .sweep_claims()
            .any(|claim| {
                tram.overlaps(claim.path[0], Footprint::Disc(super::kernel::SWEEP_RADIUS))
                    || claim.path.windows(2).any(|pair| {
                        tram.blocks_step(
                            ClaimState::Active,
                            pair[0],
                            pair[1],
                            super::kernel::SWEEP_RADIUS,
                        )
                    })
                    || claim
                        .pocket
                        .is_some_and(|point| tram.overlaps(point, Footprint::Disc(1.1)))
            })
    }

    pub(crate) fn has_outbound(&self) -> bool {
        !self.outbound.is_empty()
    }

    pub(crate) fn is_live_outbound(
        &self,
        world: &crate::World,
        incidents: &ServiceIncidents,
        vehicle: VehicleID,
    ) -> bool {
        self.outbound
            .get(&vehicle)
            .is_some_and(|&(site, generation, crew)| {
                incidents
                    .incident(site)
                    .is_some_and(|fire| fire.id == generation)
                    && crew.iter().all(|&id| {
                        world
                            .humans
                            .get(id)
                            .is_some_and(|human| human.location == Location::Vehicle(vehicle))
                    })
            })
    }

    pub(crate) fn suppression_started(
        &self,
        sim: &Simulation,
        site: BuildingID,
        incident: u64,
    ) -> Option<Tick> {
        let trip = self.assigned_unit(incident)?.1.trip.as_ref()?;
        (trip.site == site
            && trip.incident == incident
            && trip.phase == ServiceTripPhase::Working
            && !trip.failed
            && crew_at_scene(sim, trip))
        .then_some(trip.phase_since)
    }

    pub(crate) fn wake_working_response(&mut self, incident: u64, now: Tick) {
        let Some((key, unit)) = self.assigned_unit(incident) else {
            return;
        };
        if unit
            .trip
            .as_ref()
            .is_some_and(|trip| trip.phase == ServiceTripPhase::Working)
        {
            self.wake_trip(key, now);
        }
    }

    /// Fire prevention points that patrols lately earned around a position.
    pub(crate) fn patrol_prevention(&self, position: Vec2, now: Tick) -> u64 {
        self.patrol_cover
            .get(&patrol_cell(position))
            .map_or(0, |cover| u64::from(cover.faded(now)))
    }

    fn patrol_visit(&mut self, position: Vec2, now: Tick) {
        let centre = patrol_cell(position);
        self.patrol_cover.retain(|_, cover| cover.faded(now) > 0);
        // A save must stay loadable: the oldest cells make room.
        let side = (2 * PATROL_REACH_CELLS + 1) as usize;
        let excess = (self.patrol_cover.len() + side * side).saturating_sub(MAX_PATROL_CELLS);
        if excess > 0 {
            // Clear some headroom, so that this runs once in many visits.
            let excess = excess + MAX_PATROL_CELLS / 16;
            let mut oldest: Vec<_> = self
                .patrol_cover
                .iter()
                .map(|(&cell, cover)| (cover.at, cell))
                .collect();
            oldest.sort_unstable();
            for (_, cell) in oldest.into_iter().take(excess) {
                self.patrol_cover.remove(&cell);
            }
        }
        for dx in -PATROL_REACH_CELLS..=PATROL_REACH_CELLS {
            for dy in -PATROL_REACH_CELLS..=PATROL_REACH_CELLS {
                let ring = dx.abs().max(dy.abs()) as u32;
                let cell = (centre.0 + dx, centre.1 + dy);
                let kept = self.patrol_cover.get(&cell).map_or(0, |cover| cover.faded(now));
                self.patrol_cover.insert(
                    cell,
                    PatrolCover {
                        points: (kept + PATROL_GAIN / (1 + ring)).min(PATROL_CAP),
                        at: now,
                    },
                );
            }
        }
    }

    fn record(&mut self, station: BuildingID, trip: &Trip, now: Tick, kind: FireResponseEventKind) {
        self.response_written = self.retained_response_range().end + 1;
        if self.history.len() == HISTORY_LIMIT {
            self.history.pop_front();
        }
        self.history.push_back(FireResponseEvent {
            station,
            site: trip.site,
            incident: trip.incident,
            position: trip.position,
            tick: now,
            kind,
        });
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FireResponseView {
    pub station: BuildingID,
    pub truck: VehicleID,
    pub phase: ServiceTripPhase,
    pub arrived: bool,
}

impl FireFleet {
    pub fn response(&self, site: BuildingID, incident: u64) -> Option<FireResponseView> {
        let ((id, _), unit) = self.assigned_unit(incident)?;
        let trip = unit.trip.as_ref()?;
        (trip.site == site && trip.incident == incident && !trip.failed).then_some(
            FireResponseView {
                station: id,
                truck: unit.truck,
                phase: trip.phase,
                arrived: trip.phase == ServiceTripPhase::Working || trip.suppressed,
            },
        )
    }

    pub fn station_ids(&self) -> impl Iterator<Item = BuildingID> + '_ {
        self.stations.keys().copied()
    }

    pub(crate) fn station_truck(&self, id: BuildingID) -> Option<VehicleID> {
        Some(self.stations.get(&id)?.units[0].truck)
    }

    pub(crate) fn incident_blocker(
        &self,
        incident: FireIncidentView,
    ) -> Option<FireResponseBlocker> {
        self.alarms
            .get(&(incident.alarm_tick, incident.site, incident.id))?
            .blocker
    }
}

#[cfg(test)]
pub(crate) fn cached_route_is_current(sim: &Simulation, station: BuildingID) -> bool {
    let fleet = sim.read::<FireFleet>();
    fleet.stations[&station].units[0]
        .trip
        .as_ref()
        .unwrap()
        .graph
        == Some(access_revision(&sim.map()))
}

pub fn service_station(sim: &Simulation, site: BuildingID) -> Option<FireStationView> {
    let fleet = sim.resources.read::<FireFleet>();
    let station = fleet.stations.get(&site)?;
    let lead = station
        .units
        .iter()
        .find(|unit| unit.trip.is_some())
        .unwrap_or(&station.units[0]);
    let trip = lead.trip.as_ref();
    Some(FireStationView {
        truck: lead.truck,
        phase: trip.map(|trip| trip.phase),
        incident: trip.map(|trip| trip.site),
        blocker: match trip {
            Some(trip) if trip.hold_reported => Some(FireResponseBlocker::Held),
            Some(trip) if trip.failed => Some(FireResponseBlocker::CrewLost),
            Some(_) => None,
            None => available_crew(sim, site, station).err(),
        },
        crew: station.roster.clone(),
        units: station
            .units
            .iter()
            .map(|unit| FireUnitView {
                truck: unit.truck,
                phase: unit.trip.as_ref().map(|trip| trip.phase),
                incident: unit.trip.as_ref().map(|trip| trip.site),
                patrol: unit.trip.as_ref().is_some_and(is_patrol),
            })
            .collect(),
        crews_home: home_crews(sim, site, station).map_or(0, |crews| crews.len()),
        crews_out: station.units.iter().filter(|unit| unit.trip.is_some()).count(),
        open_calls: fire_spec(&sim.map(), site).map_or(0, |spec| {
            let map = sim.map();
            let reach = f32::from(spec.max_response_m);
            fleet
                .alarms
                .keys()
                .filter_map(|(_, burning, _)| map.get(*burning))
                .filter(|building| {
                    building.door_pos.xy().distance(station.apron().door.xy()) <= reach
                })
                .count()
        }),
        overtime_ticks: station.overtime_ticks,
        returned: station.returned,
        recovered: station.recovered,
    })
}

pub fn fire_response_blocker(sim: &Simulation, site: BuildingID) -> Option<FireResponseBlocker> {
    let incident = fire_incident(sim, site)?;
    sim.resources
        .read::<FireFleet>()
        .alarms
        .get(&(incident.alarm_tick, site, incident.id))?
        .blocker
}

/// S0 telemetry (SERVICE-COVERAGE r3 §6): complete on-shift crews with a
/// live vehicle, counted once each. Seat-aligned crews pair first exactly as
/// dispatch does; workers left by roster gaps re-pair across the gaps instead
/// of vanishing, so one empty seat does not cliff U to zero. Committed crews
/// return, so they still count toward U — the score degrades through ρ.
/// Read-only; never feeds dispatch or scores.
pub(crate) fn telemetry_crews_complete(sim: &Simulation, station: BuildingID) -> u16 {
    let Ok(record) = sim.resources.try_read::<FireFleet>() else {
        return 0;
    };
    let Some(record) = record.stations.get(&station) else {
        return 0;
    };
    let Some(spec) = fire_spec(&sim.map(), station) else {
        return 0;
    };
    let daytime = sim.resources.read::<GameTime>().daytime;
    let size = usize::from(spec.crew_per_trip);
    if size == 0 {
        return 0;
    }
    // On-shift seat map: workplace and shift window decide presence.
    let on_shift: Vec<bool> = record
        .roster
        .iter()
        .enumerate()
        .map(|(seat, seat_id)| {
            seat_id.is_some_and(|human| {
                sim.get(human).is_some_and(|human| {
                    human.work.as_ref().is_some_and(|work| work.workplace == station)
                        && shift(seat, &spec, &daytime).is_active(&daytime)
                })
            })
        })
        .collect();
    // Mirror dispatch pairing: seat-aligned chunks first, everything else
    // pooled and re-paired (`crews`/`left` in the dispatch path).
    let mut crews = 0usize;
    let mut pooled: Vec<HumanID> = Vec::new();
    for (index, chunk) in record.roster.chunks(size).enumerate() {
        let seat_aligned = (index + 1) * size <= spec.shift_seats();
        let complete = chunk.len() == size
            && chunk
                .iter()
                .enumerate()
                .all(|(offset, _)| on_shift[index * size + offset]);
        if complete && seat_aligned {
            crews += 1;
        } else {
            pooled.extend(
                chunk
                    .iter()
                    .enumerate()
                    .filter(|(offset, _)| on_shift[index * size + *offset])
                    .filter_map(|(_, seat_id)| *seat_id),
            );
        }
    }
    crews += pooled.chunks_exact(size).count();
    // A crew needs a live vehicle: count bays whose truck still exists.
    let live_trucks = record
        .units
        .iter()
        .filter(|unit| sim.get(unit.truck).is_some())
        .count();
    crews.min(live_trucks).min(u16::MAX as usize) as u16
}

pub(crate) fn commissioned_apron(sim: &Simulation, site: BuildingID) -> Option<FireApronPreview> {
    Some(
        sim.resources
            .read::<FireFleet>()
            .stations
            .get(&site)?
            .apron()
            .clone(),
    )
}

/// Checks a candidate apron against the live frontage. The preview holds no reservation.
pub fn preview_fire_apron(
    sim: &Simulation,
    site: BuildingID,
) -> Result<FireApronPreview, AccessError> {
    if let Some(apron) = commissioned_apron(sim, site) {
        return Ok(apron);
    }
    let map = sim.map();
    let station = map
        .get(site)
        .filter(|building| is_fire_station(building.kind))
        .ok_or(AccessError::MissingStation)?;
    check_apron(
        sim,
        station.connected_road,
        station.door_pos,
        None,
        &mut AccessBudget(APRON_WORK),
    )
}

pub(crate) fn is_fire_station(kind: BuildingKind) -> bool {
    kind.as_goods_company()
        .and_then(|id| try_prototype(ServiceID::from(id)))
        .is_some_and(|proto| proto.service_kind == ServiceKind::Fire)
}

fn apron_quote(apron: &FireApronPreview) -> FireApronQuote {
    let signature =
        common::hash_iter(common::saveload::Bincode::encode(apron).expect("serializable apron"));
    let curb_spaces = apron.parking_displacements.len() as u16;
    FireApronQuote {
        signature,
        curb_spaces,
        price: Money::new_bucks(20 * i64::from(curb_spaces)),
    }
}

pub fn fire_apron_quote(sim: &Simulation, site: BuildingID) -> Result<FireApronQuote, AccessError> {
    if sim
        .resources
        .read::<FireFleet>()
        .stations
        .contains_key(&site)
    {
        return Err(AccessError::AlreadyCommissioned);
    }
    preview_fire_apron(sim, site).map(|apron| apron_quote(&apron))
}

pub(crate) fn prepare_new_apron(
    sim: &Simulation,
    road: Option<RoadID>,
    door: Vec3,
    footprint: geom::OBB,
    replacing: Option<BuildingID>,
    remaining: &mut usize,
) -> Result<(FireApronPreview, Money), Rejection> {
    let apron = prepare_apron(sim, road, door, Some(footprint), remaining)?;
    // Relocation checks all destination bays together once they have been selected.
    if replacing.is_none() {
        check_station_claims(sim, BuildingID::default(), &apron)?;
    }
    let quote = apron_quote(&apron);
    Ok((apron, quote.price))
}

pub(crate) fn prepare_retrofit(
    sim: &Simulation,
    site: BuildingID,
    quote: FireApronQuote,
    remaining: &mut usize,
) -> Result<FireApronPreview, Rejection> {
    if sim
        .resources
        .read::<FireFleet>()
        .stations
        .contains_key(&site)
    {
        return Err(Rejection::FireAccess(AccessError::AlreadyCommissioned));
    }
    let map = sim.map();
    let building = map
        .get(site)
        .filter(|building| is_fire_station(building.kind))
        .ok_or(Rejection::FireAccess(AccessError::MissingStation))?;
    let apron = prepare_apron(
        sim,
        building.connected_road,
        building.door_pos,
        None,
        remaining,
    )?;
    if apron_quote(&apron) != quote {
        return Err(Rejection::StaleFireApronQuote);
    }
    check_station_claims(sim, site, &apron)?;
    Ok(apron)
}

fn prepare_apron(
    sim: &Simulation,
    road: Option<RoadID>,
    door: Vec3,
    footprint: Option<geom::OBB>,
    remaining: &mut usize,
) -> Result<FireApronPreview, Rejection> {
    // P9B: the station-count admission cap is gone; decode bounds cover DoS.
    let allowance = (*remaining).min(APRON_WORK);
    let mut work = AccessBudget(allowance);
    let apron = check_apron(sim, road, door, footprint, &mut work);
    *remaining -= allowance - work.0;
    apron.map_err(Rejection::FireAccess)
}

fn bay_owner(site: BuildingID, bay: u8) -> ClaimOwner {
    ClaimOwner {
        fleet: ServiceKind::Fire,
        site,
        bay,
        trip: None,
        role: None,
    }
}

fn response_owner(site: BuildingID, bay: u8, incident: u64) -> ClaimOwner {
    ClaimOwner {
        trip: Some(TripId {
            site,
            serial: incident,
        }),
        ..bay_owner(site, bay)
    }
}

fn curb_owner(site: BuildingID, bay: u8) -> ServiceCurbOwner {
    if bay == 0 {
        ServiceCurbOwner::Station(site)
    } else {
        ServiceCurbOwner::Bay { site, bay }
    }
}

fn crew_owner(owner: ClaimOwner, seat: usize) -> ClaimOwner {
    ClaimOwner {
        role: Some(PersonRole::Crew { seat: seat as u8 }),
        ..owner
    }
}

fn curb_claims(apron: &FireApronPreview, owner: ClaimOwner) -> Vec<(ClaimKey, ClaimOwner)> {
    apron
        .parking_displacements
        .iter()
        .map(|&spot| (ClaimKey::Curb(spot), owner))
        .collect()
}

fn apron_claims(apron: &FireApronPreview, owner: ClaimOwner) -> [GeoClaim; 2] {
    apron.frontage_claims(owner)
}

fn check_station_claims(
    sim: &Simulation,
    site: BuildingID,
    apron: &FireApronPreview,
) -> Result<(), Rejection> {
    let owner = bay_owner(site, 0);
    sim.read::<ClaimRegistry>()
        .read()
        .unwrap()
        .check(&curb_claims(apron, owner), &apron_claims(apron, owner))
        .map_err(|_| Rejection::FireAccess(AccessError::OccupiedCurb))
}

fn guard_frontage(
    sim: &Simulation,
    site: BuildingID,
    bay: u8,
    apron: &FireApronPreview,
    curb: ServiceCurbOwner,
) {
    sim.write::<ParkingManagement>()
        .install_service_curb(curb, &apron.parking_displacements);
    sim.map_mut()
        .guard_service_frontage((apron.road, site, bay), apron.protected_footprints());
}

fn release_frontage(
    sim: &Simulation,
    site: BuildingID,
    apron: &FireApronPreview,
    curb: ServiceCurbOwner,
    owner: ClaimOwner,
) {
    sim.read::<ClaimRegistry>()
        .write()
        .unwrap()
        .release_all(ClaimTicket::frontage(owner, curb_claims(apron, owner)));
    sim.map_mut()
        .release_service_frontage((apron.road, site, owner.bay));
    sim.write::<ParkingManagement>()
        .release_service_curb(curb, &apron.parking_displacements);
}

/// Garbage and fire share the per-tick frontage reconciliation allowance.
pub(super) fn take_reconcile_step(sim: &Simulation, now: Tick) -> bool {
    let mut fleet = sim.write::<FireFleet>();
    if fleet.apron_meter.0 != now {
        fleet.apron_meter = (now, 0);
    }
    if fleet.apron_meter.1 >= APRON_STEPS_PER_TICK {
        return false;
    }
    fleet.apron_meter.1 += 1;
    true
}

/// Reanchor changed idle bays and release idle bays whose access was removed.
pub(crate) fn reconcile_idle_aprons(sim: &mut Simulation) {
    let now = elapsed_tick(sim);
    let changed = sim.map_mut().take_changed_service_roads();
    let timer = sim
        .read::<FireWorkTiming>()
        .enabled
        .then(std::time::Instant::now);
    {
        let mut fleet = sim.write::<FireFleet>();
        for road in changed {
            if fleet.road_stations.contains_key(&road) {
                fleet.changed_aprons.insert(road, None);
            }
        }
        if fleet.apron_meter.0 != now {
            fleet.apron_meter = (now, 0);
        }
    }
    loop {
        let (site, mut aprons) = {
            let mut fleet = sim.write::<FireFleet>();
            if fleet.apron_meter.1 == APRON_STEPS_PER_TICK {
                break;
            }
            let Some((&road, &after)) = fleet.changed_aprons.first_key_value() else {
                break;
            };
            let site = fleet
                .road_stations
                .get(&road)
                .and_then(|sites| next_site(sites, after));
            fleet.apron_meter.1 += 1;
            let Some(site) = site else {
                fleet.changed_aprons.remove(&road);
                continue;
            };
            fleet.changed_aprons.insert(road, Some(site));
            let station = &fleet.stations[&site];
            if station.busy() {
                continue;
            }
            let aprons = station.aprons();
            fleet.track_construction_apron(site);
            (site, aprons)
        };
        // The first bay that lost its frontage takes the later bays with it;
        // losing the first one closes the station.
        let mut kept = 0;
        for apron in &mut aprons {
            if !reanchor_idle_apron(&sim.map(), site, apron)
                || validate_apron(&sim.map(), apron, false, false).is_err()
            {
                break;
            }
            kept += 1;
        }
        if kept == 0 {
            release_station(sim, site);
            continue;
        }
        release_units_from(sim, site, kept);
        {
            let mut fleet = sim.write::<FireFleet>();
            for (unit, apron) in fleet.stations.get_mut(&site).unwrap().units.iter_mut().zip(aprons)
            {
                unit.apron = apron;
            }
        }
        regrow_bays(sim, site);
    }
    if let Some(start) = timer {
        sim.write::<FireWorkTiming>().access_edits += start.elapsed();
    }
}

/// An edit may have made room for the bays the station lost to an earlier
/// one, or never had room for.
fn regrow_bays(sim: &mut Simulation, site: BuildingID) {
    let Some(spec) = fire_spec(&sim.map(), site) else {
        return;
    };
    loop {
        let units = {
            let fleet = sim.read::<FireFleet>();
            let Some(station) = fleet.stations.get(&site).filter(|station| !station.busy()) else {
                return;
            };
            if station.units.len() >= usize::from(spec.bays) {
                return;
            }
            station.aprons()
        };
        let bay = units.len() as u8;
        let Some(unit) = add_bay(sim, site, bay, &units) else {
            return;
        };
        let mut fleet = sim.write::<FireFleet>();
        fleet.stations.get_mut(&site).unwrap().units.push(unit);
        fleet.invalidate_routes();
    }
}

fn next_site(sites: &BTreeSet<BuildingID>, after: Option<BuildingID>) -> Option<BuildingID> {
    sites
        .range((after.map_or(Unbounded, Excluded), Unbounded))
        .next()
        .copied()
}

pub(super) fn reanchor_idle_apron(map: &Map, site: BuildingID, apron: &mut FireApronPreview) -> bool {
    if map
        .get(site)
        .is_none_or(|site| site.connected_road != Some(apron.road))
        || apron
            .parking_displacements
            .iter()
            .any(|&spot| map.parking.get(spot).is_none())
        || map
            .spatial_map()
            .query(apron.envelope, crate::map::ProjectFilter::ALL)
            .any(|object| {
                matches!(object, crate::map::ProjectKind::Road(id) if id != apron.road)
                    || matches!(
                        object,
                        crate::map::ProjectKind::Intersection(_)
                            | crate::map::ProjectKind::Building(_)
                    )
            })
        || !corridor_clear(
            map,
            Some(site),
            walking_corridor(apron.bay, apron.pocket, apron.door),
        )
    {
        return false;
    }
    let reanchor = |lane, point| {
        let anchor = current_anchor(map, lane, point)?;
        let lane = map.get(lane)?;
        (lane.kind == crate::map::LaneKind::Driving
            && lane.parent == apron.road
            && lane
                .points
                .point_along(anchor.offset_cm as f32 / 100.0)
                .is_close(point, 0.04))
        .then_some(anchor)
    };
    let (Some(arrival), Some(departure)) = (
        reanchor(apron.arrival.lane, apron.arrival_sweep[0]),
        reanchor(apron.departure.lane, *apron.departure_sweep.last().unwrap()),
    ) else {
        return false;
    };
    if arrival.offset_cm >= departure.offset_cm {
        return false;
    }
    apron.arrival = arrival;
    apron.departure = departure;
    true
}

/// Whether a re-anchored lane anchor still matches the commissioned one.
/// Re-anchoring re-projects the apron's sweep endpoints, which can sit one
/// rounding step (1 cm) away from the commissioned entry/exit positions, so
/// allow that drift; a genuinely drifted anchor lands on a different lane or
/// a different segment, which this still rejects.
pub(super) fn anchor_matches(
    stored: &DirectedLaneAnchor,
    reanchored: &DirectedLaneAnchor,
) -> bool {
    stored.lane == reanchored.lane && stored.offset_cm.abs_diff(reanchored.offset_cm) <= 1
}

#[cfg(test)]
mod anchor_matches_tests {
    use super::*;
    use crate::map::LaneID;

    fn anchor(cm: u32) -> DirectedLaneAnchor {
        DirectedLaneAnchor {
            lane: LaneID::default(),
            offset_cm: cm,
        }
    }

    #[test]
    fn one_rounding_step_is_tolerated_two_are_not() {
        let stored = anchor(48581);
        assert!(anchor_matches(&stored, &anchor(48582)));
        assert!(anchor_matches(&stored, &anchor(48580)));
        assert!(anchor_matches(&stored, &anchor(48581)));
        assert!(!anchor_matches(&stored, &anchor(48583)));
    }
}

pub(crate) fn commission(
    sim: &mut Simulation,
    site: BuildingID,
    apron: FireApronPreview,
) -> Result<(), Rejection> {
    claim_apron(sim, site, 0, &apron)?;
    let mut units = vec![commission_unit(sim, bay_owner(site, 0), apron)];
    // Further trucks take their own bays along the same frontage. A frontage
    // too short for them leaves the station with the trucks that fit.
    let spec = fire_spec(&sim.map(), site).expect("commissioned fire prototype");
    for bay in 1..spec.bays {
        let aprons: Vec<_> = units.iter().map(|unit| unit.apron.clone()).collect();
        let Some(unit) = add_bay(sim, site, bay, &aprons) else {
            break;
        };
        units.push(unit);
    }
    install_station(sim, site, units);
    Ok(())
}

fn install_station(sim: &Simulation, site: BuildingID, units: Vec<Unit>) {
    let road = units[0].apron.road;
    let map = sim.map();
    let spec = fire_spec(&map, site).expect("commissioned fire prototype");
    let range = station_range(&map, site).expect("commissioned fire prototype");
    let mut fleet = sim.write::<FireFleet>();
    fleet.track_construction_apron(site);
    fleet.station_ranges.insert(site, range);
    fleet.station_power.insert(
        site,
        station_powered(&map, &sim.read::<ElectricityFlow>(), site),
    );
    fleet.road_stations.entry(road).or_default().insert(site);
    fleet.roster_dirty.insert(site);
    fleet.invalidate_routes();
    assert!(fleet
        .stations
        .insert(
            site,
            Station {
                roster: vec![None; spec.roster_seats()],
                units,
                overtime_ticks: 0,
                returned: 0,
                recovered: 0,
                standby_credit: None,
            }
        )
        .is_none());
    fleet.roster_at = Tick(0);
}

fn claim_apron(
    sim: &Simulation,
    site: BuildingID,
    bay: u8,
    apron: &FireApronPreview,
) -> Result<(), Rejection> {
    if !sim
        .read::<ParkingManagement>()
        .can_reserve_service_curb(&apron.parking_displacements)
    {
        return Err(Rejection::FireAccess(AccessError::OccupiedCurb));
    }
    let owner = bay_owner(site, bay);
    sim.read::<ClaimRegistry>()
        .write()
        .unwrap()
        .try_claim_all(&curb_claims(apron, owner), &apron_claims(apron, owner))
        .map_err(|_| Rejection::FireAccess(AccessError::OccupiedCurb))?;
    guard_frontage(sim, site, bay, apron, curb_owner(site, bay));
    Ok(())
}

/// Claims the next bay along the frontage of the station's first one and parks
/// a truck on it. `None` when the frontage has no room left.
fn add_bay(
    sim: &mut Simulation,
    site: BuildingID,
    bay: u8,
    aprons: &[FireApronPreview],
) -> Option<Unit> {
    let reserved: Vec<_> = aprons
        .iter()
        .flat_map(|apron| apron.protected_footprints())
        .collect();
    let first = &aprons[0];
    let extra = check_garbage_apron(
        sim,
        Some(first.road),
        first.door,
        &reserved,
        &mut AccessBudget(APRON_WORK),
    )
    .ok()?;
    claim_apron(sim, site, bay, &extra).ok()?;
    Some(commission_unit(sim, bay_owner(site, bay), extra))
}

/// Parks a new truck on an apron whose curb and frontage are already claimed.
fn commission_unit(sim: &mut Simulation, owner: ClaimOwner, apron: FireApronPreview) -> Unit {
    let truck = crate::transportation::spawn_fire_truck(sim, apron.bay);
    sim.read::<ClaimRegistry>()
        .write()
        .unwrap()
        .try_claim_all(&[(ClaimKey::Vehicle(truck), owner)], &[])
        .expect("new truck has no previous owner");
    Unit {
        apron,
        truck,
        trip: None,
    }
}

pub(crate) fn clearance_blocked(sim: &Simulation, site: BuildingID) -> bool {
    sim.map()
        .active_service_frontages
        .iter()
        .any(|&(_, occupied, _)| occupied == site)
}

pub(crate) fn release_station(sim: &mut Simulation, site: BuildingID) {
    let station = {
        let mut fleet = sim.write::<FireFleet>();
        fleet.track_construction_apron(site);
        fleet.stations.remove(&site)
    };
    let Some(station) = station else {
        return;
    };
    assert!(!station.busy(), "occupied station clearance");
    let road = station.apron().road;
    let door = station.apron().door;
    {
        let mut fleet = sim.write::<FireFleet>();
        let was_ready = fleet.idle_ready.remove(&site);
        fleet.patrol_next.remove(&site);
        fleet.roster_dirty.remove(&site);
        fleet.station_power.remove(&site);
        fleet.roster_cursor = None;
        fleet.roster_at = Tick(0);
        fleet.invalidate_routes();
        fleet.unindex_station_road(site, road);
        if let Some(range) = fleet.station_ranges.remove(&site) {
            if was_ready {
                fleet.station_grid.remove(site, door, range);
            }
        }
    }
    for (bay, unit) in station.units.into_iter().enumerate() {
        release_unit(sim, site, bay as u8, unit);
    }
}

/// Frees an idle truck's bay, claims and vehicle.
fn release_unit(sim: &mut Simulation, site: BuildingID, bay: u8, unit: Unit) {
    assert!(unit.trip.is_none(), "occupied station clearance");
    let owner = bay_owner(site, bay);
    release_frontage(sim, site, &unit.apron, curb_owner(site, bay), owner);
    sim.read::<ClaimRegistry>()
        .write()
        .unwrap()
        .release_all(ClaimTicket::keys(vec![(ClaimKey::Vehicle(unit.truck), owner)]));
    sim.world.vehicles.remove(unit.truck);
}

impl FireFleet {
    /// Whether an active response routes over a path the predicate rejects.
    pub(crate) fn construction_route_in_use(
        &self,
        affected: impl Fn(crate::map::TraverseKind) -> bool,
    ) -> bool {
        self.active_units.iter().any(|&(site, bay)| {
            self.stations
                .get(&site)
                .and_then(|station| station.units.get(bay as usize))
                .and_then(|unit| unit.trip.as_ref())
                .is_some_and(|trip| {
                    trip.outbound
                        .iter()
                        .chain(&trip.inbound)
                        .flatten()
                        .any(|path| affected(path.kind))
                })
        })
    }

    pub(crate) fn construction_apron(&self, id: BuildingID) -> Option<Vec<FireApronPreview>> {
        self.stations.get(&id).map(Station::aprons)
    }

    fn bay_owners(&self, site: BuildingID) -> impl Iterator<Item = ClaimOwner> {
        let count = self
            .stations
            .get(&site)
            .map_or(0, |station| station.units.len());
        (0..count).map(move |bay| bay_owner(site, bay as u8))
    }

    fn unindex_station_road(&mut self, site: BuildingID, road: RoadID) {
        if let Some(sites) = self.road_stations.get_mut(&road) {
            sites.remove(&site);
            if sites.is_empty() {
                self.road_stations.remove(&road);
                self.changed_aprons.remove(&road);
            }
        }
    }

    pub(crate) fn begin_construction_history(&mut self) {
        self.construction_before = Some(BTreeMap::new());
    }

    pub(crate) fn finish_construction_history(
        &mut self,
    ) -> RecordPatch<BuildingID, Vec<FireApronPreview>> {
        let changes = self.construction_before.take().unwrap();
        RecordPatch(
            changes
                .into_iter()
                .filter_map(|(id, before)| {
                    let after = self.construction_apron(id);
                    (!crate::map::same_record(before.as_ref(), after.as_ref()))
                        .then_some((id, [before, after]))
                })
                .collect(),
        )
    }

    fn track_construction_apron(&mut self, id: BuildingID) {
        if let Some(history) = &mut self.construction_before {
            history.entry(id).or_insert_with(|| {
                self.stations.get(&id).map(Station::aprons)
            });
        }
    }

    pub(crate) fn construction_busy(&self, site: BuildingID) -> bool {
        self.stations.get(&site).is_some_and(|station| {
            station.units.iter().any(|unit| unit.trip.is_some())
                || station.returned != 0
                || station.recovered != 0
                || station.overtime_ticks != 0
        })
    }
}

/// Checks the target aprons together, allowing the history entry to release
/// the frontage and curb claims it currently owns before restoring them.
pub(crate) fn check_construction_aprons(
    sim: &Simulation,
    patch: &RecordPatch<BuildingID, Vec<FireApronPreview>>,
    to: usize,
) -> Result<(), Rejection> {
    let fleet = sim.read::<FireFleet>();
    let mut released = BTreeSet::new();
    let mut keys = Vec::new();
    let mut geometry = Vec::new();
    for (&site, sides) in &patch.0 {
        released.extend(fleet.bay_owners(site));
        if let Some(aprons) = &sides[to] {
            for (bay, apron) in aprons.iter().enumerate() {
                let owner = bay_owner(site, bay as u8);
                keys.extend(curb_claims(apron, owner));
                geometry.extend(apron_claims(apron, owner));
            }
        }
    }
    sim.read::<ClaimRegistry>()
        .read()
        .unwrap()
        .check_replacing_frontages(&keys, &geometry, &released)
        .map_err(|_| Rejection::ConstructionTrafficInUse)
}

pub(crate) fn release_apron_claims(sim: &Simulation, site: BuildingID, aprons: &[FireApronPreview]) {
    for (bay, apron) in aprons.iter().enumerate() {
        let bay = bay as u8;
        release_frontage(sim, site, apron, curb_owner(site, bay), bay_owner(site, bay));
    }
}

pub(crate) fn prepare_relocation(
    sim: &Simulation,
    site: BuildingID,
    first: FireApronPreview,
    footprint: geom::OBB,
    remaining: &mut usize,
) -> Result<Vec<FireApronPreview>, Rejection> {
    let count = sim
        .read::<FireFleet>()
        .stations
        .get(&site)
        .map_or(1, |station| station.units.len());
    let mut aprons = vec![first];
    let mut reserved = vec![footprint];
    reserved.extend(aprons[0].protected_footprints());
    for _ in 1..count {
        // Later bays may need to search past the access already planned for the first bay.
        let allowance = (*remaining).min(2 * APRON_WORK);
        let mut work = AccessBudget(allowance);
        let first = &aprons[0];
        let apron = check_garbage_apron(sim, Some(first.road), first.door, &reserved, &mut work);
        *remaining -= allowance - work.0;
        let apron = apron.map_err(Rejection::FireAccess)?;
        reserved.extend(apron.protected_footprints());
        aprons.push(apron);
    }
    check_relocation(sim, site, &aprons)?;
    Ok(aprons)
}

/// Checks all destination bays against the current curb and frontage claims.
pub(crate) fn check_relocation(
    sim: &Simulation,
    site: BuildingID,
    aprons: &[FireApronPreview],
) -> Result<(), Rejection> {
    let released: BTreeSet<_> = sim.read::<FireFleet>().bay_owners(site).collect();
    let released_curbs: BTreeSet<_> = released
        .iter()
        .map(|owner| curb_owner(site, owner.bay))
        .collect();
    let parking = sim.read::<ParkingManagement>();
    let mut keys = Vec::new();
    let mut geometry = Vec::new();
    for (bay, apron) in aprons.iter().enumerate() {
        if !parking.can_replace_service_curb(&apron.parking_displacements, |owner| {
            released_curbs.contains(&owner)
        }) {
            return Err(Rejection::FireAccess(AccessError::OccupiedCurb));
        }
        let owner = bay_owner(site, bay as u8);
        keys.extend(curb_claims(apron, owner));
        geometry.extend(apron_claims(apron, owner));
    }
    sim.read::<ClaimRegistry>()
        .read()
        .unwrap()
        .check_replacing_frontages(&keys, &geometry, &released)
        .map_err(|_| Rejection::FireAccess(AccessError::OccupiedCurb))
}

/// Moves the existing trucks in bay order and records their original aprons.
pub(crate) fn relocate_station(sim: &mut Simulation, site: BuildingID, aprons: Vec<FireApronPreview>) {
    let previous = {
        let mut fleet = sim.write::<FireFleet>();
        fleet.track_construction_apron(site);
        fleet.construction_apron(site)
    };
    if let Some(previous) = previous {
        release_apron_claims(sim, site, &previous);
        restore_station_aprons(sim, site, aprons);
    } else {
        let [first]: [FireApronPreview; 1] = aprons.try_into().expect("uncommissioned station");
        commission(sim, site, first).expect("prepared frontage is still available");
    }
}

/// Installs exactly the recorded bays after the previous frontage was released.
pub(crate) fn restore_station_aprons(
    sim: &mut Simulation,
    site: BuildingID,
    aprons: Vec<FireApronPreview>,
) {
    let road = aprons[0].road;
    let previous = sim.write::<FireFleet>().stations.get_mut(&site).map(|station| {
        debug_assert!(!station.busy());
        std::mem::take(&mut station.units)
    });
    let old_frontage = previous
        .as_ref()
        .map(|units| (units[0].apron.road, units[0].apron.door));
    let mut previous = previous.unwrap_or_default().into_iter();
    let mut units = Vec::with_capacity(aprons.len());
    for (bay, apron) in aprons.into_iter().enumerate() {
        let bay = bay as u8;
        claim_apron(sim, site, bay, &apron).expect("prepared frontage is still available");
        let unit = if let Some(mut unit) = previous.next() {
            sim.world.vehicles[unit.truck].trans = apron.bay;
            unit.apron = apron;
            unit
        } else {
            commission_unit(sim, bay_owner(site, bay), apron)
        };
        units.push(unit);
    }
    for (offset, unit) in previous.enumerate() {
        release_unit(sim, site, (units.len() + offset) as u8, unit);
    }
    let Some((old_road, old_door)) = old_frontage else {
        install_station(sim, site, units);
        return;
    };
    let door = units[0].apron.door;
    let mut fleet = sim.write::<FireFleet>();
    fleet.stations.get_mut(&site).unwrap().units = units;
    if old_road != road {
        fleet.unindex_station_road(site, old_road);
        fleet.road_stations.entry(road).or_default().insert(site);
    }
    if old_door != door && fleet.idle_ready.remove(&site) {
        let range = fleet.station_ranges[&site];
        fleet.station_grid.remove(site, old_door, range);
        fleet.refresh_station_grid(site);
    }
    fleet.invalidate_routes();
}

pub(crate) fn recover_edited_truck(sim: &mut Simulation, truck: VehicleID) -> bool {
    let response = {
        let mut fleet = sim.write::<FireFleet>();
        if !fleet.owns_truck(truck) {
            return false;
        }
        fleet.stations.iter_mut().find_map(|(&site, station)| {
            let bay = station.units.iter().position(|unit| unit.truck == truck)?;
            Some((
                site,
                bay as u8,
                station.units[bay].apron.clone(),
                station.units[bay].trip.take()?,
            ))
        })
    };
    let Some((site, bay, apron, mut trip)) = response else {
        return true;
    };
    release_scene(sim, (site, bay), &mut trip);
    park_at(sim, truck, apron.bay, false);
    for (seat, driver) in trip.crew.into_iter().enumerate() {
        if let Some(driver) = driver.filter(|&id| sim.world().humans.contains_key(id)) {
            exit_crew_truck(sim, driver, &apron, seat);
        }
    }
    trip.failed = true;
    trip.outbound = None;
    trip.inbound = None;
    transition(&mut trip, elapsed_tick(sim), ServiceTripPhase::LeavingTruck);
    let mut fleet = sim.write::<FireFleet>();
    let owner = response_owner(site, bay, trip.incident);
    sim.read::<ClaimRegistry>()
        .write()
        .unwrap()
        .release_sweep(truck, owner);
    fleet.outbound.remove(&truck);
    fleet.routes.recoveries.remove(&truck);
    if fleet.assignments.get(&trip.incident) == Some(&(site, bay)) {
        fleet.assignments.remove(&trip.incident);
        if let Some(fire) = fire_incident(sim, trip.site).filter(|fire| fire.id == trip.incident) {
            fleet.incident_started(&fire, elapsed_tick(sim));
        }
    }
    let station = fleet.stations.get_mut(&site).unwrap();
    station.units[bay as usize].trip = Some(trip);
    // The wake-scheduled trip system has to pick the recovered trip up; without
    // a wake the unit would sleep with an active response.
    fleet.wake_trip((site, bay), elapsed_tick(sim));
    true
}

/// Releases the idle trucks from `from` on, keeping the bays of the earlier ones.
fn release_units_from(sim: &mut Simulation, site: BuildingID, from: usize) {
    let released = {
        let mut fleet = sim.write::<FireFleet>();
        let Some(station) = fleet.stations.get_mut(&site) else {
            return;
        };
        if from == 0 || from >= station.units.len() || station.units[from..].iter().any(|u| u.trip.is_some()) {
            return;
        }
        let released = station.units.split_off(from);
        fleet.invalidate_routes();
        released
    };
    for (offset, unit) in released.into_iter().enumerate() {
        release_unit(sim, site, (from + offset) as u8, unit);
    }
}

pub(crate) fn human_dropped(sim: &Simulation, id: HumanID, workplace: Option<BuildingID>) {
    if let Some(site) = workplace {
        staffing_changed(sim, site);
    }
    let registry = sim.read::<ClaimRegistry>();
    let mut claims = registry.write().unwrap();
    let Some(owner) = claims
        .owner(ClaimKey::Person(id))
        .copied()
        .filter(|owner| owner.fleet == ServiceKind::Fire)
    else {
        return;
    };
    let Some(PersonRole::Crew { seat }) = owner.role else {
        return;
    };
    claims.release_all(ClaimTicket::keys(vec![(ClaimKey::Person(id), owner)]));
    drop(claims);

    let now = elapsed_tick(sim);
    let mut fleet = sim.write::<FireFleet>();
    fleet.roster_dirty.insert(owner.site);
    let unit_key = (owner.site, owner.bay);
    let station = fleet
        .stations
        .get_mut(&owner.site)
        .expect("deployed crew has a station");
    for seat in &mut station.roster {
        if *seat == Some(id) {
            *seat = None;
        }
    }
    let unit = &mut station.units[usize::from(owner.bay)];
    let truck = unit.truck;
    let trip = unit.trip.as_mut().expect("deployed crew has a response");
    trip.crew[usize::from(seat)] = None;
    trip.failed = true;
    trip.retry_at = now;
    let (scene, incident) = (trip.site, trip.incident);
    fleet.refresh_station_grid(owner.site);
    fleet.outbound.remove(&truck);
    fleet.wake_trip(unit_key, now);
    if fleet.assignments.get(&incident) == Some(&unit_key) {
        fleet.assignments.remove(&incident);
        if let Some(fire) = fire_incident(sim, scene).filter(|fire| fire.id == incident) {
            fleet.incident_started(&fire, now);
        }
    }
}

pub(crate) fn vehicle_dropped(sim: &mut Simulation, truck: VehicleID) {
    let owner = sim
        .read::<ClaimRegistry>()
        .read()
        .unwrap()
        .owner(ClaimKey::Vehicle(truck))
        .copied()
        .filter(|owner| owner.fleet == ServiceKind::Fire);
    let Some(owner) = owner else {
        return;
    };
    let site = owner.site;
    let unit_key = (site, owner.bay);
    let now = elapsed_tick(sim);
    let trip = {
        let mut fleet = sim.write::<FireFleet>();
        let trip = fleet
            .unit_mut(unit_key)
            .expect("fire vehicle has a station")
            .trip
            .take();
        if let Some(due) = fleet.unit_wake.remove(&unit_key) {
            fleet.trip_wakes.remove(&(due, unit_key));
        }
        fleet.active_units.remove(&unit_key);
        fleet.outbound.remove(&truck);
        let recovery = fleet.routes.recoveries.remove(&truck);
        fleet.retire_search(recovery);
        trip
    };
    if let Some(mut trip) = trip {
        trip.failed = true;
        release_scene(sim, unit_key, &mut trip);
        let mut fleet = sim.write::<FireFleet>();
        if fleet.assignments.get(&trip.incident) == Some(&unit_key) {
            fleet.assignments.remove(&trip.incident);
            if let Some(fire) =
                fire_incident(sim, trip.site).filter(|fire| fire.id == trip.incident)
            {
                fleet.incident_started(&fire, now);
            }
        }
        if !is_patrol(&trip) {
            fleet.record(site, &trip, now, FireResponseEventKind::Recovered);
        }
        drop(fleet);
        for member in trip.crew.into_iter().flatten() {
            sim.world.edit_human(member, |human| {
                if human.location == Location::Outside {
                    human.it = Itinerary::NONE;
                }
            });
        }
        let registry = sim.read::<ClaimRegistry>();
        let mut claims = registry.write().unwrap();
        claims.release_all(ClaimTicket::keys(
            trip.crew
                .into_iter()
                .enumerate()
                .filter_map(|(seat, id)| Some((ClaimKey::Person(id?), crew_owner(owner, seat))))
                .collect(),
        ));
        claims.finish_vehicle(truck, owner, bay_owner(site, owner.bay));
    }
    // Trucks still out keep the station until they are back.
    if !sim.read::<FireFleet>().stations[&site].busy() {
        release_station(sim, site);
    }
}

/// The duty window of a roster seat. Shift seats group by shift, then by crew;
/// the seats after them cover the staggered turnover.
fn shift(seat: usize, spec: &FireServiceSpec, daytime: &prototypes::DayTime) -> RecTimeInterval {
    let shift_seats = spec.shift_seats();
    if seat < shift_seats {
        let per_shift = shift_seats / usize::from(spec.shift_count);
        let start = (seat / per_shift) as i32 * 8;
        // The official window only: a past-turnover seat holds over through
        // `holding_over`, so the extra minutes fall outside the window and
        // account as overtime.
        return RecTimeInterval::new((start, 0), ((start + 8) % 24, 0));
    }
    // The relief seats cover staggered windows at the next turnover.
    let relief = seat - shift_seats;
    if seat >= spec.roster_seats() {
        // A roster saved under a larger prototype: these seats are off duty
        // until the roster is resized.
        return RecTimeInterval::never();
    }
    let seconds = daytime.daysec();
    let start = (seconds + 45 * 60) / (8 * 3600) * (8 * 3600);
    let start_before = if relief == 0 { 45 } else { 30 };
    let end_after = if relief == 0 { 30 } else { 45 };
    RecTimeInterval::new_daysec(
        (start - start_before * 60).rem_euclid(24 * 3600),
        (start + end_after * 60).rem_euclid(24 * 3600),
    )
}

/// The seats of the crew replacing a shift seat's crew: the same crew
/// position in the next shift. None for relief seats.
fn incoming_crew(seat: usize, spec: &FireServiceSpec) -> Option<std::ops::Range<usize>> {
    let shift_seats = spec.shift_seats();
    if seat >= shift_seats || shift_seats == 0 {
        return None;
    }
    let crew = usize::from(spec.crew_per_trip);
    let per_shift = shift_seats / usize::from(spec.shift_count);
    let offset = seat % per_shift;
    let next = (seat / per_shift + 1) % usize::from(spec.shift_count);
    let base = next * per_shift + offset / crew * crew;
    Some(base..base + crew)
}

/// A shift seat past its official turnover holds the outgoing crew on duty
/// (and indoors) until the replacement pair has arrived at the station; a
/// pair still commuting keeps coverage alive. The hold never runs past the
/// replacement's own shift end, and its minutes account as overtime because
/// they fall outside the official window.
fn holding_over(
    seat: usize,
    spec: &FireServiceSpec,
    roster: &[Option<HumanID>],
    sim: &Simulation,
    site: BuildingID,
    daytime: &prototypes::DayTime,
) -> bool {
    let Some(replacement) = incoming_crew(seat, spec) else {
        return false;
    };
    let per_shift = spec.shift_seats() / usize::from(spec.shift_count);
    let seat_start = ((seat / per_shift) * 8 * 3600) as i32;
    let mut elapsed = daytime.daysec() - seat_start;
    if elapsed < 0 {
        elapsed += 24 * 3600;
    }
    if elapsed < 8 * 3600 || elapsed >= 16 * 3600 {
        return false;
    }
    !replacement.clone().all(|seat| {
        roster
            .get(seat)
            .copied()
            .flatten()
            .is_some_and(|id| {
                sim.get(id)
                    .is_some_and(|human| human.location == Location::Building(site))
            })
    })
}

/// The roster follows the calendar, while stamps use elapsed simulation
/// ticks. Convert only the age of this window between the two clocks.
fn standby_window_open(seat_start: i32, calendar: Tick, now: Tick) -> Tick {
    let turnover = (seat_start + 8 * 3600).rem_euclid(24 * 3600) as u64;
    let phase = (game_secs_to_ticks(turnover) + TICKS_PER_DAY - 8 * TICKS_PER_HOUR) % TICKS_PER_DAY;
    let age = (calendar.0 % TICKS_PER_DAY + TICKS_PER_DAY - phase) % TICKS_PER_DAY;
    Tick(now.0.saturating_sub(age))
}

/// Station time is the union of idle holds. A covered interval needs a
/// distinct persisted state so reopening it cannot charge the intervening gap.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
enum Standby {
    Idle(Tick),
    Covered,
    /// Last observation of an on-duty crew member idle at the station.
    /// A hold can begin between this observation and the next roster pass.
    Ready(Tick),
}

fn update_standby(sim: &Simulation, site: BuildingID, station: &mut Station, now: Tick) {
    let Some(spec) = fire_spec(&sim.map(), site) else {
        return;
    };
    let clock = sim.read::<GameTime>();
    let per_shift = spec.shift_seats() / usize::from(spec.shift_count);
    let mut window = None;
    let mut ready = false;
    let mut idle = false;
    for (seat, &member) in station.roster.iter().take(spec.shift_seats()).enumerate() {
        let Some(id) = member else { continue };
        let start = ((seat / per_shift) * 8 * 3600) as i32;
        let age = (clock.daytime.daysec() - start).rem_euclid(24 * 3600);
        let at_station = || {
            !on_a_call(station, id)
                && sim.get(id).is_some_and(|h| h.location == Location::Building(site))
        };
        if age < 8 * 3600 {
            ready = ready || at_station();
            continue;
        }
        if age >= 16 * 3600 {
            continue;
        }
        window = Some(standby_window_open(start, clock.tick, now));
        if holding_over(seat, &spec, &station.roster, sim, site, &clock.daytime) && at_station() {
            idle = true;
            break;
        }
    }

    let credit_from = match station.standby_credit {
        Some(Standby::Idle(last)) => Some(last),
        // Only backfill a turnover crossed since the last ready sample.
        // Losing cover during the same shift opens a hold at this pass.
        Some(Standby::Ready(last)) if idle => window.filter(|&open| open > last),
        None if idle => window,
        _ => None,
    };
    if let Some(from) = credit_from {
        station.overtime_ticks += now.0.saturating_sub(from.0);
    }
    station.standby_credit = if idle {
        Some(Standby::Idle(now))
    } else if window.is_none() && station.standby_credit.is_none() {
        None
    } else if ready {
        Some(Standby::Ready(now))
    } else {
        // Even a completely vacant roster closes an observed interval.
        Some(Standby::Covered)
    };
}

/// True when a crew member is out on a call, so their hold-over minutes are
/// already accounted for by the trip's own overtime.
fn on_a_call(station: &Station, id: HumanID) -> bool {
    station
        .units
        .iter()
        .any(|unit| unit.trip.as_ref().is_some_and(|trip| trip.crew.iter().any(|seat| seat.as_ref() == Some(&id))))
}

fn station_powered(map: &Map, power: &ElectricityFlow, site: BuildingID) -> bool {
    map.electricity
        .net_id(site)
        .is_some_and(|net| !power.blackout(net))
}

pub(crate) fn staffing_changed(sim: &Simulation, site: BuildingID) {
    let mut fleet = sim.write::<FireFleet>();
    if fleet.stations.contains_key(&site) {
        fleet.roster_dirty.insert(site);
    }
}

fn update_rosters(sim: &mut Simulation, now: Tick) {
    let daytime = sim.read::<GameTime>().daytime;
    let mut fleet = sim.resources.write::<FireFleet>();
    let map = sim.resources.read::<Map>();
    let infos = sim.resources.read::<BuildingInfos>();
    let power = sim.resources.read::<ElectricityFlow>();
    let mut walking = sim.resources.write::<WalkingComponents>();
    let dirty = !fleet.roster_dirty.is_empty();
    if dirty {
        fleet.roster_cursor = None;
        fleet.roster_at = fleet.roster_at.max(Tick(now.0 + 1));
    } else if fleet.roster_cursor.is_none() {
        if now < fleet.roster_at {
            return;
        }
        fleet.roster_at = now;
    }
    let mut missing_trucks = Vec::new();
    let mut patrols_due = Vec::new();
    for _ in 0..ROSTER_STEPS_PER_TICK {
        let site = if dirty {
            let Some(site) = fleet.roster_dirty.pop_first() else {
                break;
            };
            site
        } else {
            let next = fleet
                .stations
                .range((fleet.roster_cursor.map_or(Unbounded, Excluded), Unbounded))
                .next()
                .map(|(&site, _)| site);
            let Some(site) = next else {
                fleet.roster_cursor = None;
                fleet.roster_at = Tick(now.0 + TICKS_PER_MINUTE);
                break;
            };
            fleet.roster_cursor = Some(site);
            site
        };
        let powered = station_powered(&map, &power, site);
        if fleet
            .station_power
            .insert(site, powered)
            .is_some_and(|old| old != powered)
        {
            fleet.request_alarm_wakes();
        }
        let station = fleet.stations.get_mut(&site).expect("roster station");
        if !station.busy() && station.units.iter().any(|unit| sim.get(unit.truck).is_none()) {
            missing_trucks.push(site);
            continue;
        }
        let Some(spec) = fire_spec(&map, site) else {
            continue;
        };
        station.roster.resize(spec.roster_seats(), None);
        let previous = station.roster.clone();
        let Some(company) = map
            .get(site)
            .and_then(|building| active_business(building, &infos, &sim.world))
            .and_then(|business| sim.world.companies.get(business.company))
        else {
            continue;
        };
        let mut hired =
            reachable_hires(&company.workers.0, &sim.world.humans, &map, &mut walking, site);
        for seat in &mut station.roster {
            if seat.is_some_and(|id| !hired.remove(&id)) {
                *seat = None;
            }
        }
        for index in 0..station.roster.len() {
            if station.roster[index].is_none() {
                station.roster[index] = hired.pop_first();
            }
        }
        // All incoming seats must be known before deciding whether relief is in.
        update_standby(sim, site, station, now);
        for index in 0..station.roster.len() {
            if let Some(id) = station.roster[index] {
                // A held-over seat keeps its crew indoors until the
                // replacement pair arrives.
                let hold =
                    holding_over(index, &spec, &station.roster, sim, site, &daytime);
                set_worker_shift(
                    &mut sim.world.humans,
                    id,
                    if hold {
                        RecTimeInterval::always()
                    } else {
                        shift(index, &spec, &daytime)
                    },
                );
            }
        }
        if previous != station.roster {
            fleet.request_alarm_wakes();
        }
        fleet.refresh_station_grid(site);
        if spec.patrol {
            // Stations start their first patrol at staggered times.
            let first = Tick(now.0 + slotmapd::Key::data(&site).as_ffi() % PATROL_INTERVAL);
            if now >= *fleet.patrol_next.entry(site).or_insert(first) {
                patrols_due.push(site);
            }
        }
    }
    drop(fleet);
    drop(map);
    drop(infos);
    drop(power);
    drop(walking);
    for site in missing_trucks {
        release_station(sim, site);
    }
    for site in patrols_due.into_iter().take(PATROL_STARTS_PER_TICK) {
        start_patrol(sim, now, site);
    }
}

type PatrolPlan = (
    u8,
    [HumanID; 2],
    BuildingID,
    FireApronPreview,
    Vec<Traversable>,
    Vec<Traversable>,
);

/// Picks a free truck and crew, and a stop in the coverage area that a truck
/// can reach and come back from. One truck and one crew always stay home.
fn plan_patrol(sim: &Simulation, now: Tick, site: BuildingID) -> Option<PatrolPlan> {
    let map = sim.map();
    let spec = fire_spec(&map, site)?;
    let (bay, crew, apron) = {
        let fleet = sim.read::<FireFleet>();
        let station = fleet.stations.get(&site)?;
        let mut idle = station
            .units
            .iter()
            .enumerate()
            .filter(|(_, unit)| unit.trip.is_none() && sim.get(unit.truck).is_some())
            .map(|(bay, _)| bay);
        let (bay, _) = (idle.next()?, idle.next()?);
        if fleet.apron_pending(station.units[bay].apron.road, site) {
            return None;
        }
        let crews = home_crews(sim, site, station).ok()?;
        // The patrol rides one crew, so a second crew must be home to answer
        // calls while it is out: dispatch_crew cannot un-manned the station.
        let [crew, _, ..] = crews[..] else {
            return None;
        };
        (bay as u8, crew, station.units[bay].apron.clone())
    };
    let radius = f32::from(spec.max_response_m).min(PATROL_RADIUS_M);
    let area = geom::AABB::new_ll_ur(
        apron.door.xy() - Vec2::splat(radius),
        apron.door.xy() + Vec2::splat(radius),
    );
    let stops: BTreeSet<BuildingID> = map
        .spatial_map()
        .query(area, crate::map::ProjectFilter::BUILDING)
        .filter_map(|object| match object {
            crate::map::ProjectKind::Building(id) => Some(id),
            _ => None,
        })
        .filter(|&id| {
            id != site
                && map.get(id).is_some_and(|building| {
                    crate::souls::events::can_burn(building.kind)
                        && building.connected_road.is_some()
                        && building.door_pos.xy().distance(apron.door.xy()) <= radius
                })
        })
        .collect();
    let start = (now.0 / PATROL_INTERVAL) as usize;
    for offset in 0..PATROL_STOP_ATTEMPTS.min(stops.len()) {
        let stop = *stops.iter().nth((start + offset) % stops.len())?;
        let building = map.get(stop)?;
        let Ok(scene) = check_scene_apron(
            sim,
            building.connected_road,
            building.door_pos,
            &mut AccessBudget(APRON_WORK),
        ) else {
            continue;
        };
        let mut route = AccessBudget(DISPATCH_ROUTE_WORK);
        let Ok((_, outbound)) = DriveSearch::new(apron.departure, scene.arrival).advance(&map, &mut route)
        else {
            continue;
        };
        let Ok((_, inbound)) = DriveSearch::new(scene.departure, apron.arrival).advance(&map, &mut route)
        else {
            continue;
        };
        return Some((bay, crew, stop, scene, outbound, inbound));
    }
    None
}

/// Sends an idle truck and crew on a short loop. A failed attempt retries later.
fn start_patrol(sim: &mut Simulation, now: Tick, site: BuildingID) {
    sim.write::<FireFleet>()
        .patrol_next
        .insert(site, Tick(now.0 + PATROL_RETRY));
    let revision = access_revision(&sim.map());
    let Some((bay, crew, stop, scene, outbound, inbound)) = plan_patrol(sim, now, site) else {
        return;
    };
    let unit_key = (site, bay);
    let (truck, apron) = {
        let fleet = sim.read::<FireFleet>();
        let unit = fleet.unit(unit_key).expect("planned patrol truck");
        (unit.truck, unit.apron.clone())
    };
    let incident = PATROL_MARK | u64::from(bay) << 56 | now.0 & ((1 << 56) - 1);
    let owner = response_owner(site, bay, incident);
    let mut keys = vec![(ClaimKey::Vehicle(truck), owner)];
    keys.extend(
        crew.iter()
            .enumerate()
            .map(|(seat, &id)| (ClaimKey::Person(id), crew_owner(owner, seat))),
    );
    if sim
        .read::<ClaimRegistry>()
        .write()
        .unwrap()
        .assign(truck, bay_owner(site, bay), &keys, &[])
        .is_err()
    {
        return;
    }
    sim.map_mut()
        .active_service_frontages
        .insert((apron.road, site, bay));
    for (seat, &id) in crew.iter().enumerate() {
        walk_to_pocket(sim, id, &apron, seat);
    }
    let position = sim.map().get(stop).expect("planned patrol stop").door_pos;
    let trip = Trip {
        site: stop,
        incident,
        position,
        scene,
        scene_reserved: false,
        crew: crew.map(Some),
        phase: ServiceTripPhase::Boarding,
        phase_since: now,
        last_progress: now,
        last_positions: [Vec3::ZERO; 3],
        outbound: Some(outbound),
        inbound: Some(inbound),
        graph: Some(revision),
        failed: false,
        suppressed: false,
        hold_reported: false,
        retry_at: now,
    };
    let mut fleet = sim.write::<FireFleet>();
    fleet.patrol_next.insert(site, Tick(now.0 + PATROL_INTERVAL));
    fleet.active_units.insert(unit_key);
    fleet.wake_trip(unit_key, Tick(now.0 + 1));
    fleet.unit_mut(unit_key).unwrap().trip = Some(trip);
    update_standby(sim, site, fleet.stations.get_mut(&site).unwrap(), now);
    fleet.refresh_station_grid(site);
}

fn set_worker_shift(humans: &mut HumanStorage, worker: HumanID, interval: RecTimeInterval) {
    humans.edit(worker, |human| {
        if let Some(work) = &mut human.work {
            work.work_inter = interval;
        }
    });
}

fn reachable_hires(
    workers: &[HumanID],
    humans: &HumanStorage,
    map: &Map,
    walking: &mut WalkingComponents,
    site: BuildingID,
) -> BTreeSet<HumanID> {
    workers
        .iter()
        .copied()
        .filter(|&id| {
            humans.get(id).is_some_and(|human| {
                human
                    .work
                    .as_ref()
                    .is_some_and(|work| work.workplace == site)
                    && reaches_station(map, walking, human.home.house, site)
            })
        })
        .collect()
}

/// Whether a worker living in `home` has a way to the station: a walking
/// route, or a road their car can take.
fn reaches_station(
    map: &Map,
    walking: &mut WalkingComponents,
    home: BuildingID,
    site: BuildingID,
) -> bool {
    let (Some(home), Some(station)) = (map.get(home), map.get(site)) else {
        return false;
    };
    if walking
        .component_at(map, home.door_pos)
        .is_some_and(|origin| walking.reaches_building(map, origin, station))
    {
        return true;
    }
    let driving = |building: &crate::map::Building| {
        let road = building.connected_road.and_then(|road| map.get(road));
        road.into_iter()
            .flat_map(|road| road.lanes_iter())
            .filter(|&(_, kind)| kind == crate::map::LaneKind::Driving)
            .map(|(lane, _)| lane)
            .collect::<Vec<_>>()
    };
    let to = driving(station);
    driving(home)
        .into_iter()
        .any(|from| to.iter().any(|&to| map.can_drive_between(from, to)))
}

fn available_crew(
    sim: &Simulation,
    station: BuildingID,
    record: &Station,
) -> Result<[HumanID; 2], FireResponseBlocker> {
    home_crews(sim, station, record)?
        .into_iter()
        .next()
        .ok_or(FireResponseBlocker::Staffing)
}

/// Every crew that is indoors, on shift and free, best first. A whole crew
/// rides together; relief seats and gaps fill in by seat order.
fn home_crews(
    sim: &Simulation,
    station: BuildingID,
    record: &Station,
) -> Result<Vec<[HumanID; 2]>, FireResponseBlocker> {
    let map = sim.map();
    if map
        .get(station)
        .is_none_or(|building| !is_fire_station(building.kind))
    {
        return Err(FireResponseBlocker::Staffing);
    }
    if map
        .electricity
        .net_id(station)
        .is_none_or(|net| sim.resources.read::<ElectricityFlow>().blackout(net))
    {
        return Err(FireResponseBlocker::Power);
    }
    let spec = fire_spec(&map, station).ok_or(FireResponseBlocker::Staffing)?;
    let daytime = sim.resources.read::<GameTime>().daytime;
    let registry = sim.read::<ClaimRegistry>();
    let claims = registry.read().unwrap();
    let at_home: Vec<Option<HumanID>> = record
        .roster
        .iter()
        .enumerate()
        .map(|(seat, id)| {
            let id = (*id)?;
            let human = sim.get(id)?;
            (human.location == Location::Building(station)
                && human
                    .work
                    .as_ref()
                    .is_some_and(|work| work.workplace == station)
                && (shift(seat, &spec, &daytime).is_active(&daytime)
                    || holding_over(
                        seat,
                        &spec,
                        &record.roster,
                        sim,
                        station,
                        &daytime,
                    ))
                && !claims.deployed(id))
            .then_some(id)
        })
        .collect();
    let size = usize::from(spec.crew_per_trip);
    let mut crews = Vec::new();
    let mut left = Vec::new();
    for (index, chunk) in at_home.chunks(size).enumerate() {
        match *chunk {
            [Some(first), Some(second)] if (index + 1) * size <= spec.shift_seats() => {
                crews.push([first, second]);
            }
            _ => left.extend(chunk.iter().flatten().copied()),
        }
    }
    crews.extend(left.chunks_exact(size).map(|pair| [pair[0], pair[1]]));
    Ok(crews)
}

fn access_revision(map: &Map) -> (u64, u64) {
    (
        map.walking_topology_generation,
        map.driving_policy_generation,
    )
}

pub(crate) fn dispatch_fire(sim: &mut Simulation) {
    let now = elapsed_tick(sim);
    let revision = access_revision(&sim.map());
    {
        let mut fleet = sim.write::<FireFleet>();
        fleet.dispatch_work.attempts = 0;
        fleet.dispatch_work.exhausted_geometry = 0;
        fleet.dispatch_work.units = 0;
        fleet.dispatch_work.index_units = 0;
        fleet.dispatch_work.cleanup_units = 0;
        fleet.cleanup_routes();
        if (fleet.stations.is_empty()
            && fleet.due_alarms.iter().all(BTreeSet::is_empty)
            && fleet.invalidated_alarms.is_empty())
            || now < fleet.dispatch_at
        {
            return;
        }
        if !fleet.stations.is_empty() {
            fleet.dispatch_at = Tick(now.0 + 1);
        }
        fleet.sync_routes(revision);
    }
    reconcile_idle_aprons(sim);
    if !sim.read::<FireFleet>().stations.is_empty() {
        update_rosters(sim, now);
    }
    sim.write::<FireFleet>().refresh_alarm_wakes(now);

    let keys = sim.write::<FireFleet>().take_due_attempts(now);
    for key in keys {
        dispatch_one(sim, now, revision, key);
    }
}

fn dispatch_one(sim: &mut Simulation, now: Tick, revision: (u64, u64), key: AlarmKey) {
    let (_, site, incident) = key;
    let mut budget = DispatchBudget::new();
    let result = prepare_trip(sim, key, &mut budget).and_then(|assignment| {
        let (station, bay, crew, ref scene, _, _) = assignment;
        let truck = sim.read::<FireFleet>().stations[&station].units[usize::from(bay)].truck;
        // A recalled patrol hands its claims back before the call takes them.
        let patrol = release_patrol(sim, (station, bay));
        let acquired = acquire_response(
            sim,
            (station, bay),
            truck,
            incident,
            crew,
            scene,
            &mut budget.geometry,
        );
        if let (Err(_), Some(patrol)) = (&acquired, patrol) {
            restore_patrol(sim, (station, bay), truck, patrol);
        }
        acquired?;
        Ok(assignment)
    });
    {
        let mut fleet = sim.write::<FireFleet>();
        let work = &mut fleet.dispatch_work;
        work.attempts += 1;
        work.units += budget.units();
        work.dispatch_tick_units_max = work.dispatch_tick_units_max.max(work.units);
        if matches!(
            result,
            Err(FireResponseBlocker::SceneAccess(AccessError::WorkLimit))
        ) {
            work.exhausted_geometry += 1;
        }
    }
    let (station_id, bay, crew, scene, outbound, inbound) = match result {
        Ok(result) => result,
        Err(reason) => {
            retry_alarm(sim, key, now, reason);
            return;
        }
    };
    let unit_key = (station_id, bay);
    let station_apron = sim.read::<FireFleet>().stations[&station_id].units[usize::from(bay)]
        .apron
        .clone();
    guard_frontage(sim, site, bay, &scene, ServiceCurbOwner::Scene(site));
    sim.map_mut().active_service_frontages.extend([
        (scene.road, site, bay),
        (station_apron.road, station_id, bay),
    ]);
    let position = fire_incident(sim, site)
        .expect("active dispatch incident")
        .position;
    // A patrol on the road is already past boarding and reroutes from where it is.
    let recalled = sim
        .read::<FireFleet>()
        .unit(unit_key)
        .and_then(|unit| unit.trip.as_ref().map(|trip| trip.phase));
    let (phase, graph) = match recalled {
        None => (ServiceTripPhase::Boarding, Some(revision)),
        Some(ServiceTripPhase::Boarding) => (ServiceTripPhase::Boarding, Some(revision)),
        Some(_) => (ServiceTripPhase::Outbound, None),
    };
    if recalled.is_none() {
        for (seat, &id) in crew.iter().enumerate() {
            walk_to_pocket(sim, id, &station_apron, seat);
        }
    }
    let truck = sim.read::<FireFleet>().stations[&station_id].units[usize::from(bay)].truck;
    let trip = Trip {
        site,
        incident,
        position,
        scene,
        scene_reserved: true,
        crew: crew.map(Some),
        phase,
        phase_since: now,
        last_progress: now,
        last_positions: [Vec3::ZERO; 3],
        outbound,
        inbound,
        graph,
        failed: false,
        suppressed: false,
        hold_reported: false,
        retry_at: now,
    };
    let mut fleet = sim.resources.write::<FireFleet>();
    fleet.record(station_id, &trip, now, FireResponseEventKind::Assigned);
    fleet.active_units.insert(unit_key);
    fleet.wake_trip(unit_key, Tick(now.0 + 1));
    fleet.assignments.insert(incident, unit_key);
    if phase == ServiceTripPhase::Outbound {
        fleet.outbound.insert(truck, (site, incident, crew));
    }
    fleet.unit_mut(unit_key).unwrap().trip = Some(trip);
    update_standby(
        sim,
        station_id,
        fleet.stations.get_mut(&station_id).unwrap(),
        now,
    );
    fleet.refresh_station_grid(station_id);
    fleet.dequeue(key);
}

/// The claims of a patrol that a call is about to take over.
struct PatrolClaims {
    owner: ClaimOwner,
    keys: Vec<(ClaimKey, ClaimOwner)>,
}

fn release_patrol(sim: &Simulation, key: UnitKey) -> Option<PatrolClaims> {
    let (truck, crew, incident) = {
        let fleet = sim.read::<FireFleet>();
        let unit = fleet.unit(key).filter(|unit| unit.recallable())?;
        let trip = unit.trip.as_ref()?;
        (unit.truck, trip.crew, trip.incident)
    };
    let owner = response_owner(key.0, key.1, incident);
    let keys: Vec<_> = crew
        .into_iter()
        .enumerate()
        .filter_map(|(seat, id)| Some((ClaimKey::Person(id?), crew_owner(owner, seat))))
        .collect();
    let registry = sim.read::<ClaimRegistry>();
    let mut claims = registry.write().unwrap();
    claims.release_all(ClaimTicket::keys(keys.clone()));
    claims.finish_vehicle(truck, owner, bay_owner(key.0, key.1));
    Some(PatrolClaims { owner, keys })
}

/// Undoes `release_patrol` when the call could not take the truck after all.
fn restore_patrol(sim: &Simulation, key: UnitKey, truck: VehicleID, patrol: PatrolClaims) {
    let mut keys = patrol.keys;
    keys.push((ClaimKey::Vehicle(truck), patrol.owner));
    sim.read::<ClaimRegistry>()
        .write()
        .unwrap()
        .assign(truck, bay_owner(key.0, key.1), &keys, &[])
        .expect("a released patrol takes its own claims back");
}

fn acquire_response(
    sim: &Simulation,
    (station, bay): UnitKey,
    truck: VehicleID,
    incident: u64,
    crew: [HumanID; 2],
    scene: &FireApronPreview,
    geometry: &mut AccessBudget,
) -> Result<(), FireResponseBlocker> {
    let blocked = FireResponseBlocker::SceneAccess(AccessError::OccupiedCurb);
    if !sim
        .read::<ParkingManagement>()
        .can_reserve_service_curb(&scene.parking_displacements)
    {
        return Err(blocked);
    }
    let owner = response_owner(station, bay, incident);
    let mut keys = curb_claims(scene, owner);
    keys.push((ClaimKey::Vehicle(truck), owner));
    keys.extend(
        crew.into_iter()
            .enumerate()
            .map(|(seat, id)| (ClaimKey::Person(id), crew_owner(owner, seat))),
    );
    let mut work = QueryWork {
        remaining: Some(geometry.0),
        ..QueryWork::default()
    };
    let result = sim.read::<ClaimRegistry>()
        .write()
        .unwrap()
        .assign_metered(truck, bay_owner(station, bay), &keys, &apron_claims(scene, owner), &mut work);
    geometry.0 = work.remaining.unwrap();
    result.map(|_| ()).map_err(|conflict| match conflict {
        ClaimConflict::Key(ClaimKey::Person(_)) => FireResponseBlocker::Staffing,
        ClaimConflict::WorkLimit => FireResponseBlocker::SceneAccess(AccessError::WorkLimit),
        _ => blocked,
    })
}

fn retry_alarm(sim: &Simulation, key: AlarmKey, now: Tick, reason: FireResponseBlocker) {
    let mut fleet = sim.write::<FireFleet>();
    let delay = match reason {
        FireResponseBlocker::Route(AccessError::WorkLimit) => 1,
        FireResponseBlocker::Route(AccessError::NoReturnLoop)
            if fleet.station_scan_rank.contains_key(&key) =>
        {
            1
        }
        _ => {
            fleet.station_scan_rank.remove(&key);
            RETRY_TICKS
        }
    };
    fleet.enqueue(
        key,
        Alarm {
            due: Tick(now.0 + delay),
            blocker: Some(reason),
        },
    );
}

type Assignment = (
    BuildingID,
    u8,
    [HumanID; 2],
    FireApronPreview,
    Option<Vec<Traversable>>,
    Option<Vec<Traversable>>,
);

fn prepare_trip(
    sim: &Simulation,
    key: AlarmKey,
    budget: &mut DispatchBudget,
) -> Result<Assignment, FireResponseBlocker> {
    let (_, site, _) = key;
    let map = sim.map();
    let target = map.get(site).ok_or(FireResponseBlocker::SceneAccess(
        AccessError::MissingFrontage,
    ))?;
    let pending = sim.write::<FireFleet>().routes.dispatch.remove(&key);
    let resumed = pending.is_some();
    let mut search = match pending {
        Some(search) => search,
        None => {
            let (stations, after, next_rank) = {
                let fleet = sim.read::<FireFleet>();
                let rank = fleet.station_scan_rank.get(&key).copied().filter(|_| {
                    fleet.alarms.get(&key).and_then(|alarm| alarm.blocker)
                        == Some(FireResponseBlocker::Route(AccessError::NoReturnLoop))
                });
                fleet.station_grid.scan(
                    &fleet,
                    sim,
                    target.door_pos,
                    fleet.station_scan_after.get(&key).copied(),
                    rank,
                    budget,
                )
            };
            let mut fleet = sim.write::<FireFleet>();
            let commit_page = |fleet: &mut FireFleet| {
                if let Some(rank) = next_rank {
                    // Retry the same spatial page after this batch's last ranked candidate.
                    fleet.station_scan_rank.insert(key, rank);
                } else {
                    fleet.station_scan_rank.remove(&key);
                    if let Some(after) = after {
                        fleet.station_scan_after.insert(key, after);
                    } else {
                        fleet.station_scan_after.remove(&key);
                    }
                }
            };
            let stations = stations.inspect_err(|_| {
                commit_page(&mut fleet);
                fleet.finish_lane_scan(key);
            })?;
            let progress = fleet.roadside_lane.get(&key).copied().unwrap_or_default();
            let scene = check_scene_apron(
                sim,
                target.connected_road,
                target.door_pos,
                &mut budget.geometry,
            )
            .or_else(|reason| match reason {
                AccessError::WorkLimit => Err(reason),
                // Dense streets can use a temporary stop on a frontage lane.
                _ => check_scene_roadside_stop(
                    sim,
                    target.connected_road,
                    target.door_pos,
                    &mut budget.geometry,
                    progress.skipped,
                ),
            })
            .map_err(|reason| {
                if reason == AccessError::WorkLimit {
                    // No candidate on this page was tested. Retry the same page.
                    budget.geometry.0 = 0;
                } else {
                    fleet.restart_station_scan(key);
                    if reason == AccessError::NoReturnLoop {
                        fleet.roadside_lane.remove(&key);
                    }
                }
                FireResponseBlocker::SceneAccess(reason)
            })?;
            if progress.failed_lane.is_some_and(|lane| {
                !is_roadside_stop(&scene) || lane != scene.arrival.lane
            }) {
                // Traffic changed which stop fits at this index. The earlier
                // pages have not tried this stop.
                fleet.restart_station_scan(key);
                return Err(FireResponseBlocker::Route(AccessError::WorkLimit));
            }
            commit_page(&mut fleet);
            DispatchSearch {
                scene,
                stations,
                best: None,
                search: None,
                outgoing: None,
            }
        }
    };

    let fleet = sim.read::<FireFleet>();
    let mut retired = Vec::new();
    let result = search.advance(sim, &map, &fleet, &mut budget.route, &mut retired);
    drop(fleet);
    {
        let mut fleet = sim.write::<FireFleet>();
        for search in retired {
            fleet.retire_search(Some(search));
        }
        if result == Err(AccessError::WorkLimit) {
            fleet.routes.dispatch.insert(key, search);
            return Err(FireResponseBlocker::Route(AccessError::WorkLimit));
        }
        fleet.retire_search(search.search.take());
        if result.is_err() {
            // A crew changed while we yielded. Discard its search and
            // reconsider this lane from the beginning with a fresh roster.
            fleet.restart_station_scan(key);
            return Err(FireResponseBlocker::Staffing);
        }
        if search.best.is_none() && is_roadside_stop(&search.scene) {
            fleet.roadside_lane.entry(key).or_default().failed_lane =
                Some(search.scene.arrival.lane);
            fleet.finish_lane_scan(key);
        } else if search.best.is_some() {
            fleet.restart_station_scan(key);
        }
        // Keep the lane through geometry rechecks and claim acquisition.
        // Successful assignment retires it in dequeue.
    }
    let best = search
        .best
        .ok_or(FireResponseBlocker::Route(AccessError::NoReturnLoop))?;
    let id = best.rank.1;
    let fleet = sim.read::<FireFleet>();
    let station = fleet
        .stations
        .get(&id)
        .ok_or(FireResponseBlocker::Staffing)?;
    let (bay, crew) = dispatch_crew(sim, &fleet, id, station)?;
    let corridor = walking_corridor(search.scene.bay, search.scene.pocket, search.scene.door);
    // Buildings and competing aprons can appear while the route search yields.
    let geometry_work = &mut budget.geometry;
    if resumed {
        check_truck_envelope(
            &map,
            search.scene.road,
            search.scene.envelope,
            geometry_work,
        )
        .map_err(FireResponseBlocker::SceneAccess)?;
    }
    map.spatial_map()
        .reserve_apron_query(corridor.bbox(), &mut geometry_work.0)
        .map_err(|_| FireResponseBlocker::SceneAccess(AccessError::WorkLimit))?;
    if !corridor_clear(&map, Some(site), corridor) {
        return Err(FireResponseBlocker::SceneAccess(
            AccessError::MissingSidewalk,
        ));
    }
    let overlaps = |shape, work: &mut AccessBudget| {
        map.service_apron_overlaps_metered(shape, &mut work.0)
            .map_err(|_| FireResponseBlocker::SceneAccess(AccessError::WorkLimit))
    };
    if overlaps(&search.scene.envelope, geometry_work)? || overlaps(&corridor, geometry_work)? {
        return Err(FireResponseBlocker::SceneAccess(AccessError::OccupiedCurb));
    }
    // A route was searched from the first idle bay; another bay on the same
    // lane drives it unchanged, otherwise the truck finds its own way.
    let apron = &station.units[usize::from(bay)].apron;
    let recall = station.units[usize::from(bay)].trip.is_some();
    let (outbound, inbound) = if recall {
        // The truck is somewhere on the road: it routes from where it is.
        (None, None)
    } else {
        saved_routes(&map, apron, &search.scene, best.outbound, best.inbound)
    };
    Ok((id, bay, crew, search.scene, outbound, inbound))
}

/// The searched routes, if the bay's truck can drive them unchanged. The search
/// started from the first idle bay, which may not be the one that dispatches:
/// every bay checks them against its own anchors.
fn saved_routes(
    map: &Map,
    apron: &FireApronPreview,
    scene: &FireApronPreview,
    outbound: Vec<Traversable>,
    inbound: Vec<Traversable>,
) -> (Option<Vec<Traversable>>, Option<Vec<Traversable>>) {
    if valid_saved_route(map, apron.departure, scene.arrival, &outbound)
        && valid_saved_route(map, scene.departure, apron.arrival, &inbound)
    {
        (Some(outbound), Some(inbound))
    } else {
        (None, None)
    }
}

/// The first idle truck and the crew that would ride it.
fn dispatch_crew(
    sim: &Simulation,
    fleet: &FireFleet,
    id: BuildingID,
    station: &Station,
) -> Result<(u8, [HumanID; 2]), FireResponseBlocker> {
    let alive = |unit: &Unit| sim.get(unit.truck).is_some();
    // A patrol gives its truck up when no other one is free.
    let Some(bay) = station
        .units
        .iter()
        .position(|unit| unit.trip.is_none() && alive(unit))
        .or_else(|| {
            station
                .units
                .iter()
                .position(|unit| unit.recallable() && alive(unit))
        })
    else {
        return Err(FireResponseBlocker::Staffing);
    };
    if fleet.apron_pending(station.units[bay].apron.road, id) {
        return Err(FireResponseBlocker::Route(AccessError::MissingFrontage));
    }
    if let Some(trip) = &station.units[bay].trip {
        let [Some(first), Some(second)] = trip.crew else {
            return Err(FireResponseBlocker::Staffing);
        };
        return Ok((bay as u8, [first, second]));
    }
    available_crew(sim, id, station).map(|crew| (bay as u8, crew))
}

impl DispatchSearch {
    fn discard_one(&mut self) -> bool {
        self.stations.pop().is_some()
            || self.search.as_mut().is_some_and(DriveSearch::discard_one)
            || self
                .outgoing
                .as_mut()
                .is_some_and(|(_, legs)| legs.pop().is_some())
            || self.best.as_mut().is_some_and(|route| {
                route.outbound.pop().is_some() || route.inbound.pop().is_some()
            })
    }

    fn advance(
        &mut self,
        sim: &Simulation,
        map: &Map,
        fleet: &FireFleet,
        work: &mut AccessBudget,
        retired: &mut Vec<DriveSearch>,
    ) -> Result<(), AccessError> {
        if self.best.as_ref().is_some_and(|best| {
            let id = best.rank.1;
            fleet
                .stations
                .get(&id)
                .is_none_or(|s| dispatch_crew(sim, fleet, id, s).is_err())
        }) {
            return Err(AccessError::MissingStation);
        }
        let roadside = is_roadside_stop(&self.scene);
        if roadside && self.stations.is_empty() && self.best.is_none() {
            return Err(AccessError::MissingStation);
        }
        let mut skipped = false;
        let mut tried = false;
        while let Some(&id) = self.stations.last() {
            if work.0 == 0 {
                return Err(AccessError::WorkLimit);
            }
            work.0 -= 1;
            let result = match fleet.stations.get(&id) {
                Some(station) if dispatch_crew(sim, fleet, id, station).is_ok() => {
                    tried = true;
                    self.advance_candidate(map, id, station, work, retired)
                }
                // A missing candidate invalidates the proof that this
                // roadside lane is exhausted. Rescan with a fresh roster.
                _ if roadside => return Err(AccessError::MissingStation),
                _ => {
                    skipped = true;
                    Err(AccessError::MissingStation)
                }
            };
            if result == Err(AccessError::WorkLimit) {
                return result;
            }
            self.stations.pop();
            retired.extend(self.search.take());
            self.outgoing = None;
        }
        // A fixed pull-off has no lane alternatives. Preserve its
        // one-tick deferral when the entire page became unavailable.
        if skipped && !tried {
            return Err(AccessError::WorkLimit);
        }
        Ok(())
    }

    fn advance_candidate(
        &mut self,
        map: &Map,
        id: BuildingID,
        station: &Station,
        work: &mut AccessBudget,
        retired: &mut Vec<DriveSearch>,
    ) -> Result<(), AccessError> {
        if self.outgoing.is_none() {
            let search = self.search.get_or_insert_with(|| {
                DriveSearch::new(station.dispatch_apron().departure, self.scene.arrival)
            });
            let (ms, path) = search.advance(map, work)?;
            if self.best.as_ref().is_some_and(|best| best.rank <= (ms, id)) {
                return Ok(());
            }
            self.outgoing = Some((ms, path));
            retired.extend(self.search.take());
        }
        let search = self
            .search
            .get_or_insert_with(|| DriveSearch::new(self.scene.departure, station.dispatch_apron().arrival));
        let (_, inbound) = search.advance(map, work)?;
        let (ms, outbound) = self.outgoing.take().expect("outbound route checked");
        self.best = Some(RouteOffer {
            rank: (ms, id),
            outbound,
            inbound,
        });
        Ok(())
    }
}

fn pocket(apron: &FireApronPreview, seat: usize) -> Vec3 {
    apron.pocket + apron.bay.dir * if seat == 0 { -0.6 } else { 0.6 }
}

/// A guarded crew exit: a pocket blocked by a tram grant keeps the responder
/// in the truck until the placement clears.
fn exit_crew_truck(sim: &mut Simulation, id: HumanID, apron: &FireApronPreview, seat: usize) {
    let proposed = pocket(apron, seat);
    let Some(position) =
        crate::transportation::tram_grant::pedestrian_recovery_position(&sim.resources, proposed)
    else {
        return;
    };
    exit_truck(sim, id, position, apron.door);
}

fn at(sim: &Simulation, id: HumanID, position: Vec3) -> bool {
    sim.get(id).is_some_and(|human| {
        human.location == Location::Outside && human.trans.pos.is_close(position, 0.15)
    })
}

fn crew_at_scene(sim: &Simulation, trip: &Trip) -> bool {
    trip.crew
        .iter()
        .all(|id| id.is_some_and(|id| at(sim, id, trip.scene.door)))
}

fn walk_to_pocket(sim: &mut Simulation, id: HumanID, apron: &FireApronPreview, seat: usize) {
    let position = pocket(apron, seat);
    // A blocked door keeps the crew inside the station until the tram grant
    // clears: dispatch retries from there instead of stranding them at the door.
    if sim
        .get(id)
        .is_some_and(|human| matches!(human.location, Location::Building(_)))
        && !crate::transportation::tram_grant::pedestrian_placement_clear(
            &sim.resources,
            apron.door,
        )
    {
        return;
    }
    let mut parking = sim.resources.write::<ParkingManagement>();
    let mut grid = sim.resources.write::<TransportGrid>();
    sim.world.edit_human(id, |human| {
        human.router.cancel_route(&mut parking);
        human.decision = Default::default();
        if matches!(human.location, Location::Building(_)) {
            human.location = Location::Outside;
            human.trans.pos = apron.door;
            human.collider = Some(put_pedestrian_in_transport_grid(&mut grid, apron.door));
        }
        human.it = Itinerary::simple(vec![position]);
    });
}

fn claim_sweep(
    sim: &Simulation,
    truck: VehicleID,
    path: [Vec3; 17],
    pocket: Option<Vec3>,
    trip: &mut Trip,
    now: Tick,
    checks_left: &mut usize,
    ignore_behind: bool,
) -> bool {
    if now < trip.retry_at || *checks_left == 0 {
        return false;
    }
    *checks_left -= 1;
    let claim = SweepClaim::new(path, pocket);
    if sweep_clear(sim, truck, &claim, trip.crew, ignore_behind)
        && sim
            .read::<ClaimRegistry>()
            .write()
            .unwrap()
            .activate_sweep(truck, claim)
    {
        true
    } else {
        trip.retry_at = Tick(now.0 + 10);
        false
    }
}

fn transition(trip: &mut Trip, now: Tick, phase: ServiceTripPhase) {
    trip.phase = phase;
    trip.phase_since = now;
    trip.last_progress = now;
    trip.retry_at = now;
    trip.hold_reported = false;
}

fn event(
    sim: &Simulation,
    station: BuildingID,
    trip: &Trip,
    now: Tick,
    kind: FireResponseEventKind,
) {
    if is_patrol(trip) {
        return;
    }
    if kind == FireResponseEventKind::Arrived
        && sim.regional_mode_enabled(crate::info_views::fields::RegionalMode::Fire)
    {
        sim.initialize_fire_history();
        if let Some(incident) = fire_incident(sim, trip.site).filter(|i| i.id == trip.incident) {
            if let Some(mut history) = sim.fire_history_write() {
                history.arrive(incident, now);
            }
        }
    }
    sim.resources
        .write::<FireFleet>()
        .record(station, trip, now, kind);
}

fn trip_wake_time(trip: &Trip, incident_active: bool) -> Tick {
    if trip.phase == ServiceTripPhase::Working && incident_active && !trip.failed {
        Tick(
            trip.phase_since
                .0
                .saturating_add(SUPPRESSION_MINUTES * TICKS_PER_MINUTE),
        )
        .max(trip.retry_at)
    } else if trip.phase == ServiceTripPhase::Boarding && !trip.failed {
        trip.retry_at.max(Tick(trip.phase_since.0.saturating_add(1)))
    } else {
        trip.retry_at
    }
}

pub(crate) fn advance_fire_trips(sim: &mut Simulation) {
    if sim.read::<FireFleet>().trip_wakes.is_empty() {
        return;
    }
    let now = elapsed_tick(sim);
    let game_tick = sim.read::<GameTime>().tick;
    let revision = access_revision(&sim.map());
    sim.write::<FireFleet>().sync_routes(revision);
    let mut recovery_work = RECOVERY_ROUTE_WORK;
    let mut sweep_checks = SWEEP_CHECKS_PER_TICK;
    for _ in 0..TRIP_STEPS_PER_TICK {
        let (unit_key, truck, apron, mut trip, mut recovery) = {
            let mut fleet = sim.write::<FireFleet>();
            let Some(&(due, unit_key)) = fleet.trip_wakes.first() else {
                break;
            };
            if due > now {
                break;
            }
            fleet.trip_wakes.pop_first();
            fleet.unit_wake.remove(&unit_key);
            let record = fleet.unit_mut(unit_key).expect("active station");
            let truck = record.truck;
            let apron = record.apron.clone();
            let trip = record.trip.take().expect("active response");
            let recovery = fleet.routes.recoveries.remove(&truck);
            (unit_key, truck, apron, trip, recovery)
        };
        let site = unit_key.0;
        let old_phase = trip.phase;
        // Working trucks can sleep until suppression, crew loss, or incident removal.
        let worked_ticks = if old_phase == ServiceTripPhase::Working {
            now.0
                .saturating_sub(trip.retry_at.0.saturating_sub(1))
                .clamp(1, SUPPRESSION_MINUTES * TICKS_PER_MINUTE)
        } else {
            1
        };
        let allowance = recovery_work.min(CANDIDATE_ROUTE_WORK);
        let mut work = TripWork {
            route: AccessBudget(allowance),
            sweep_checks: &mut sweep_checks,
        };
        let finished = step_trip(
            sim,
            unit_key,
            truck,
            &apron,
            &mut trip,
            now,
            &mut recovery,
            &mut work,
        );
        recovery_work -= allowance - work.route.0;
        let active = fire_incident(sim, trip.site).filter(|fire| fire.id == trip.incident);
        let mut fleet = sim.write::<FireFleet>();
        if (finished || trip.failed) && fleet.assignments.get(&trip.incident) == Some(&unit_key) {
            fleet.assignments.remove(&trip.incident);
            if let Some(fire) = active {
                fleet.incident_started(&fire, now);
            }
        }
        if finished {
            fleet.retire_search(recovery);
            sim.map_mut()
                .active_service_frontages
                .remove(&(apron.road, site, unit_key.1));
            fleet.active_units.remove(&unit_key);
            update_standby(sim, site, fleet.stations.get_mut(&site).unwrap(), now);
            fleet.refresh_station_grid(site);
            fleet.outbound.remove(&truck);
            let owner = response_owner(site, unit_key.1, trip.incident);
            let registry = sim.read::<ClaimRegistry>();
            let mut claims = registry.write().unwrap();
            claims.release_all(ClaimTicket::keys(
                trip.crew
                    .into_iter()
                    .enumerate()
                    .filter_map(|(seat, id)| Some((ClaimKey::Person(id?), crew_owner(owner, seat))))
                    .collect(),
            ));
            claims.finish_vehicle(truck, owner, bay_owner(site, unit_key.1));
            drop(claims);
            drop(registry);
            if !is_patrol(&trip) {
                let station = fleet.stations.get_mut(&site).unwrap();
                let kind = if trip.failed {
                    station.recovered += 1;
                    FireResponseEventKind::Recovered
                } else {
                    station.returned += 1;
                    FireResponseEventKind::Returned
                };
                fleet.record(site, &trip, now, kind);
            }
            drop(fleet);
            if sim.get(truck).is_none() && !sim.read::<FireFleet>().stations[&site].busy() {
                release_station(sim, site);
            }
        } else {
            if let Some(recovery) = recovery {
                fleet.routes.recoveries.insert(truck, recovery);
            }
            trip.retry_at = trip.retry_at.max(Tick(now.0 + 1));
            fleet.wake_trip(unit_key, trip_wake_time(&trip, active.is_some()));
            let spec = fire_spec(&sim.map(), site);
            let station = fleet.stations.get_mut(&site).unwrap();
            if let Some(spec) = spec {
                station.overtime_ticks +=
                    overtime_after_wake(station, &spec, &trip, game_tick, worked_ticks);
            }
            station.units[usize::from(unit_key.1)].trip = Some(trip);
        }
    }
}

fn overtime_after_wake(
    station: &Station,
    spec: &FireServiceSpec,
    trip: &Trip,
    game_tick: Tick,
    ticks: u64,
) -> u64 {
    let seats = trip
        .crew
        .map(|id| id.and_then(|id| station.roster.iter().position(|seat| *seat == Some(id))));
    if seats.iter().all(Option::is_none) {
        return 0;
    }
    // A seat shift changes only at game-minute boundaries.
    let mut tick = game_tick.0.saturating_sub(ticks - 1);
    let mut overtime = 0;
    while tick <= game_tick.0 {
        let last = game_tick
            .0
            .min(tick - tick % TICKS_PER_MINUTE + TICKS_PER_MINUTE - 1);
        let daytime = GameTime::new(Tick(tick)).daytime;
        if seats
            .iter()
            .flatten()
            .any(|&seat| !shift(seat, spec, &daytime).is_active(&daytime))
        {
            overtime += last - tick + 1;
        }
        tick = last + 1;
    }
    overtime
}

struct TripWork<'a> {
    route: AccessBudget,
    sweep_checks: &'a mut usize,
}

fn step_trip(
    sim: &mut Simulation,
    unit_key: UnitKey,
    truck: VehicleID,
    apron: &FireApronPreview,
    trip: &mut Trip,
    now: Tick,
    recovery: &mut Option<DriveSearch>,
    work: &mut TripWork<'_>,
) -> bool {
    use ServiceTripPhase::*;

    let station = unit_key.0;
    let owner = response_owner(station, unit_key.1, trip.incident);
    for (seat, member) in trip.crew.iter_mut().enumerate() {
        if let Some(id) = *member {
            if sim.get(id).is_none() {
                sim.read::<ClaimRegistry>()
                    .write()
                    .unwrap()
                    .release_all(ClaimTicket::keys(vec![(
                        ClaimKey::Person(id),
                        crew_owner(owner, seat),
                    )]));
                *member = None;
                trip.failed = true;
            }
        }
    }
    let active = is_patrol(trip)
        || fire_incident(sim, trip.site).is_some_and(|fire| fire.id == trip.incident);
    if trip.phase == Outbound && (!active || trip.failed) {
        sim.resources.write::<FireFleet>().outbound.remove(&truck);
    }
    let Some(vehicle) = sim.get(truck) else {
        trip.failed = true;
        release_scene(sim, unit_key, trip);
        return true;
    };
    let crew = trip.crew;
    let positions = [
        vehicle.trans.pos,
        crew[0]
            .and_then(|id| sim.get(id))
            .map_or(Vec3::ZERO, |h| h.trans.pos),
        crew[1]
            .and_then(|id| sim.get(id))
            .map_or(Vec3::ZERO, |h| h.trans.pos),
    ];
    if positions
        .iter()
        .zip(trip.last_positions)
        .any(|(new, old)| !new.is_close(old, 0.15))
    {
        trip.last_positions = positions;
        trip.last_progress = now;
    }
    let stalled = now.0.saturating_sub(trip.last_progress.0) >= WATCHDOG;
    if now.0.saturating_sub(trip.last_progress.0) >= HOLD_DEADLINE && !trip.hold_reported {
        trip.hold_reported = true;
        trip.failed = true;
        sim.resources.write::<FireFleet>().outbound.remove(&truck);
        event(sim, station, trip, now, FireResponseEventKind::Held);
    }

    match trip.phase {
        Boarding => {
            if trip.failed || !active || stalled {
                for id in crew.into_iter().flatten() {
                    sim.world
                        .edit_human(id, |human| human.it = Itinerary::simple(vec![apron.door]));
                }
                trip.failed = true;
                sim.read::<ClaimRegistry>()
                    .write()
                    .unwrap()
                    .release_sweep(truck, owner);
                release_scene(sim, unit_key, trip);
                transition(trip, now, LeavingTruck);
            } else {
                // Crew a blocked door left inside the station walks out as soon
                // as the placement clears, instead of waiting for a new dispatch.
                for (seat, id) in crew.into_iter().enumerate() {
                    if let Some(id) = id.filter(|&id| {
                        sim.get(id)
                            .is_some_and(|human| human.location == Location::Building(station))
                    }) {
                        walk_to_pocket(sim, id, apron, seat);
                    }
                }
                if crew
                    .iter()
                    .enumerate()
                    .all(|(seat, id)| id.is_some_and(|id| at(sim, id, pocket(apron, seat))))
                {
                    // Leave the current crew on the pocket until a swept merge is clear.
                    if !claim_sweep(
                        sim,
                        truck,
                        apron.departure_sweep,
                        None,
                        trip,
                        now,
                        work.sweep_checks,
                        false,
                    ) {
                        return false;
                    }
                    for id in crew.into_iter().flatten() {
                        board(sim, truck, id);
                    }
                    event(sim, station, trip, now, FireResponseEventKind::Boarded);
                    start_sweep(sim, truck, &apron.departure_sweep[1..]);
                    transition(trip, now, Merging);
                }
            }
        }
        Merging | LeavingScene => {
            if !vehicle.it.has_ended(0.0) {
                return false;
            }
            let (from, to, outbound) = if trip.phase == Merging && active && !trip.failed {
                (apron.departure, trip.scene.arrival, true)
            } else {
                let from = if trip.phase == Merging {
                    apron.departure
                } else {
                    trip.scene.departure
                };
                (from, apron.arrival, false)
            };
            if !outbound && trip.phase == Merging {
                // The cached return starts at the scene. A sound engine keeps
                // both claims until the new route takes it out of Merging. A
                // failed one gives the curb to another station at once.
                trip.inbound = None;
                if trip.failed {
                    release_scene(sim, unit_key, trip);
                }
            }
            if route_from(
                sim,
                truck,
                trip,
                from,
                to,
                outbound,
                now,
                recovery,
                &mut work.route,
            ) {
                sim.read::<ClaimRegistry>()
                    .write()
                    .unwrap()
                    .release_sweep(truck, owner);
                if !outbound {
                    release_scene(sim, unit_key, trip);
                }
                transition(trip, now, if outbound { Outbound } else { Returning });
                if outbound && !is_patrol(trip) {
                    if let [Some(first), Some(second)] = crew {
                        sim.resources
                            .write::<FireFleet>()
                            .outbound
                            .insert(truck, (trip.site, trip.incident, [first, second]));
                    }
                }
            }
        }
        Outbound | Returning => {
            let outbound = trip.phase == Outbound && active && !trip.failed;
            let target = if outbound { &trip.scene } else { apron };
            let edit = trip.graph != Some(access_revision(&sim.map()));
            let needs_route = vehicle.it.is_wait_for_reroute().is_some()
                || (trip.phase == Outbound && !outbound)
                || edit;
            if needs_route {
                let current = recovery
                    .as_ref()
                    .map(DriveSearch::departure)
                    .or_else(|| {
                        vehicle
                            .it
                            .get_travers()
                            .and_then(|traversal| match traversal.kind {
                                TraverseKind::Lane(lane) => {
                                    current_anchor(&sim.map(), lane, positions[0])
                                }
                                TraverseKind::Turn(_) => None,
                            })
                    })
                    .or_else(|| {
                        vehicle.it.is_wait_for_reroute().and_then(|_| {
                            let map = sim.map();
                            let lane = map.nearest_lane(
                                positions[0],
                                crate::map::LaneKind::Driving,
                                Some(2.0),
                            )?;
                            current_anchor(&map, lane, positions[0])
                        })
                    });
                let to = target.arrival;
                if !outbound {
                    sim.resources.write::<FireFleet>().outbound.remove(&truck);
                }
                if let Some(from) = current {
                    trip.outbound = None;
                    trip.inbound = None;
                    if route_from(
                        sim,
                        truck,
                        trip,
                        from,
                        to,
                        outbound,
                        now,
                        recovery,
                        &mut work.route,
                    ) {
                        if !outbound {
                            release_scene(sim, unit_key, trip);
                            transition(trip, now, Returning);
                        }
                    }
                    return false;
                }
                // Continue clearing a valid turn under the ordinary junction controller.
                if !sim
                    .get(truck)
                    .is_some_and(|vehicle| vehicle.it.has_ended(0.0))
                {
                    return false;
                }
            }
            let vehicle = &sim.world.vehicles[truck];
            if vehicle.it.has_ended(0.0)
                && vehicle.trans.pos.is_close(target.arrival_sweep[0], 0.35)
            {
                if outbound && is_patrol(trip) {
                    // The stop is a point on the road: note the visit and turn back.
                    let position = vehicle.trans.pos.xy();
                    let from = trip.scene.arrival;
                    if route_from(
                        sim,
                        truck,
                        trip,
                        from,
                        apron.arrival,
                        false,
                        now,
                        recovery,
                        &mut work.route,
                    ) {
                        sim.write::<FireFleet>().patrol_visit(position, now);
                        transition(trip, now, Returning);
                    }
                    return false;
                }
                let sweep = target.arrival_sweep;
                if !claim_sweep(
                    sim,
                    truck,
                    sweep,
                    Some(target.pocket),
                    trip,
                    now,
                    work.sweep_checks,
                    false,
                ) {
                    return false;
                }
                sim.resources.write::<FireFleet>().outbound.remove(&truck);
                start_sweep(sim, truck, &sweep[1..]);
                transition(trip, now, if outbound { Parking } else { Docking });
            }
        }
        Parking | Docking => {
            // A crew loss can abort parking while the truck is still on the road.
            if trip.phase == ServiceTripPhase::Parking && trip.failed {
                let current = recovery
                    .as_ref()
                    .map(DriveSearch::departure)
                    .or_else(|| {
                        vehicle
                            .it
                            .get_travers()
                            .and_then(|traversal| match traversal.kind {
                                TraverseKind::Lane(lane) => {
                                    current_anchor(&sim.map(), lane, positions[0])
                                }
                                TraverseKind::Turn(_) => None,
                            })
                    })
                    .or_else(|| {
                        // The parking approach runs a simple sweep itinerary
                        // with no traversals: anchor on the nearest lane.
                        let map = sim.map();
                        let lane = map.nearest_lane(
                            positions[0],
                            crate::map::LaneKind::Driving,
                            Some(2.0),
                        )?;
                        current_anchor(&map, lane, positions[0])
                    });
                if let Some(from) = current {
                    trip.outbound = None;
                    trip.inbound = None;
                    let ok = route_from(
                        sim,
                        truck,
                        trip,
                        from,
                        apron.arrival,
                        false,
                        now,
                        recovery,
                        &mut work.route,
                    );
                    if ok {
                        // A deferred route still owns the parking manoeuvre.
                        // Once driving home, leave the truck free to claim docking.
                        sim.read::<ClaimRegistry>()
                            .write()
                            .unwrap()
                            .release_sweep(truck, owner);
                        release_scene(sim, unit_key, trip);
                        transition(trip, now, Returning);
                    }
                    return false;
                }
            }
            if !vehicle.it.has_ended(0.0) {
                return false;
            }
            let target = if trip.phase == Parking {
                &trip.scene
            } else {
                apron
            };
            if !vehicle.trans.pos.is_close(target.bay.pos, 0.15) {
                return false;
            }
            park_at(sim, truck, target.bay, trip.phase == ServiceTripPhase::Parking);
            sim.read::<ClaimRegistry>()
                .write()
                .unwrap()
                .release_sweep(truck, owner);
            for (seat, id) in crew.into_iter().enumerate() {
                if let Some(id) = id {
                    exit_crew_truck(sim, id, target, seat);
                }
            }
            transition(
                trip,
                now,
                if trip.phase == Parking {
                    WalkingToSite
                } else {
                    LeavingTruck
                },
            );
        }
        WalkingToSite => {
            if !active || trip.failed {
                walk_back(sim, trip, now);
            } else if crew_at_scene(sim, trip) {
                transition(trip, now, Working);
                event(sim, station, trip, now, FireResponseEventKind::Arrived);
            }
        }
        Working => {
            trip.failed |= !crew_at_scene(sim, trip);
            if !active || trip.failed {
                if !active
                    && !trip.failed
                    && now.0.saturating_sub(trip.phase_since.0)
                        >= SUPPRESSION_MINUTES * TICKS_PER_MINUTE
                {
                    trip.suppressed = true;
                    event(sim, station, trip, now, FireResponseEventKind::Suppressed);
                }
                walk_back(sim, trip, now);
            }
        }
        WalkingToTruck if trip.failed && !trip.scene_reserved => {
            let pose = vehicle.trans;
            if crew
                .into_iter()
                .flatten()
                .all(|id| at(sim, id, recovery_pickup(pose)))
            {
                for id in crew.into_iter().flatten() {
                    board(sim, truck, id);
                }
                resume_from_road(sim, truck, trip, apron.arrival, now);
            }
        }
        WalkingToTruck => {
            if crew
                .iter()
                .enumerate()
                .all(|(seat, id)| id.is_none_or(|id| at(sim, id, pocket(&trip.scene, seat))))
            {
                let sweep = trip.scene.departure_sweep;
                if !claim_sweep(sim, truck, sweep, None, trip, now, work.sweep_checks, true) {
                    return false;
                }
                for id in crew.into_iter().flatten() {
                    board(sim, truck, id);
                }
                start_sweep(sim, truck, &sweep[1..]);
                transition(trip, now, LeavingScene);
            }
        }
        LeavingTruck => {
            // A crew recovered into the truck walks out as soon as the pocket
            // clears, then returns to the station door.
            for (seat, id) in crew.into_iter().enumerate() {
                if let Some(id) = id.filter(|&id| {
                    sim.get(id)
                        .is_some_and(|human| human.location == Location::Vehicle(truck))
                }) {
                    exit_crew_truck(sim, id, apron, seat);
                }
            }
            if crew.into_iter().flatten().all(|id| {
                at(sim, id, apron.door)
                    || sim
                        .get(id)
                        .is_some_and(|human| human.location == Location::Building(station))
            }) {
                let still_open = sim
                    .map()
                    .get(station)
                    .is_some_and(|site| is_fire_station(site.kind));
                if still_open {
                    for id in crew.into_iter().flatten() {
                        let mut grid = sim.resources.write::<TransportGrid>();
                        sim.world.edit_human(id, |human| {
                            if let Some(collider) = human.collider.take() {
                                grid.remove_maintain(collider.0);
                            }
                            human.location = Location::Building(station);
                            human.it = Itinerary::NONE;
                        });
                    }
                }
                return true;
            }
        }
        Servicing | Unloading | Handover | Staging => unreachable!("fire trip phase"),
    }
    false
}

fn recovery_pickup(pose: geom::Transform) -> Vec3 {
    pose.pos + pose.dir.cross(Vec3::Z) * (VehicleKind::Truck.width() * 0.5 + 1.0)
}

fn resume_from_road(
    sim: &mut Simulation,
    truck: VehicleID,
    trip: &mut Trip,
    home: DirectedLaneAnchor,
    now: Tick,
) {
    let vehicle = &mut sim.world.vehicles[truck];
    vehicle.vehicle.state = VehicleState::Driving;
    vehicle.speed.0 = 0.0;
    vehicle.it = Itinerary::wait_for_reroute_to_lane(home.lane, home.offset_cm as f32 / 100.0);
    transition(trip, now, ServiceTripPhase::Returning);
}

// ClaimSet checked the original occupants and curb tags. No scene frontage
// or sweep was published for these units. Retire the tags once and replace
// every reference to the unusable stop before another save can be taken.
pub(super) fn recover_scenes(sim: &mut Simulation, dropped: BTreeSet<UnitKey>) {
    use ServiceTripPhase::*;

    let now = elapsed_tick(sim);
    for key @ (site, bay) in dropped {
        let (truck, apron, mut trip) = {
            let mut fleet = sim.write::<FireFleet>();
            let unit = fleet.unit_mut(key).unwrap();
            (unit.truck, unit.apron.clone(), unit.trip.take().unwrap())
        };
        if trip.scene_reserved {
            let owner = response_owner(site, bay, trip.incident);
            sim.read::<ClaimRegistry>()
                .write()
                .unwrap()
                .release_all(ClaimTicket::keys(curb_claims(&trip.scene, owner)));
            sim.write::<ParkingManagement>().release_service_curb(
                ServiceCurbOwner::Scene(trip.site),
                &trip.scene.parking_displacements,
            );
        }
        trip.scene_reserved = false;
        trip.failed = true;
        // The wire always carries an apron. Use the validated home bay
        // as the only remaining destination, never the rejected geometry.
        let home = apron.arrival;
        trip.scene = apron;
        trip.inbound = None;
        trip.outbound = None;
        trip.graph = None;
        trip.retry_at = now;

        let mut stranded = false;
        if matches!(
            trip.phase,
            Parking | WalkingToSite | Working | WalkingToTruck | LeavingScene
        ) {
            let pose = sim.world.vehicles[truck].trans;
            let anchor = {
                let map = sim.map();
                map.nearest_lane(pose.pos, crate::map::LaneKind::Driving, Some(2.0))
                    .and_then(|lane| current_anchor(&map, lane, pose.pos))
            };
            if anchor.is_none() {
                // There is no safe road under the engine. Use the same
                // recovery as a live edit that removes the truck's lane.
                stranded = true;
                for id in trip.crew.into_iter().flatten() {
                    board(sim, truck, id);
                }
            } else if matches!(trip.phase, Parking | LeavingScene) {
                resume_from_road(sim, truck, &mut trip, home, now);
            } else {
                for id in trip.crew.into_iter().flatten() {
                    sim.world.edit_human(id, |h| {
                        h.it = Itinerary::simple(vec![recovery_pickup(pose)])
                    });
                }
                transition(&mut trip, now, WalkingToTruck);
            }
        }
        let mut fleet = sim.write::<FireFleet>();
        fleet.routes.recoveries.remove(&truck);
        if let Some(fire) = fire_incident(sim, trip.site).filter(|f| f.id == trip.incident) {
            fleet.due_alarms[1].remove(&(fire.alarm_tick, (fire.alarm_tick, fire.site, fire.id)));
            fleet.incident_started(&fire, now);
        }
        fleet.unit_mut(key).unwrap().trip = Some(trip);
        fleet.wake_trip(key, now);
        drop(fleet);
        if stranded {
            recover_edited_truck(sim, truck);
        }
    }
}

fn walk_back(sim: &mut Simulation, trip: &mut Trip, now: Tick) {
    for (seat, id) in trip.crew.into_iter().enumerate() {
        if let Some(id) = id {
            walk_to_pocket(sim, id, &trip.scene, seat);
        }
    }
    transition(trip, now, ServiceTripPhase::WalkingToTruck);
}

fn release_scene(sim: &Simulation, (station, bay): UnitKey, trip: &mut Trip) {
    if trip.scene_reserved {
        trip.scene_reserved = false;
        release_frontage(
            sim,
            trip.site,
            &trip.scene,
            ServiceCurbOwner::Scene(trip.site),
            response_owner(station, bay, trip.incident),
        );
    }
}

fn route_from(
    sim: &mut Simulation,
    truck: VehicleID,
    trip: &mut Trip,
    from: DirectedLaneAnchor,
    to: DirectedLaneAnchor,
    outbound: bool,
    now: Tick,
    recovery: &mut Option<DriveSearch>,
    work: &mut AccessBudget,
) -> bool {
    if now < trip.retry_at {
        return false;
    }
    let map = sim.map();
    let revision = access_revision(&map);
    if trip.graph != Some(revision) {
        trip.outbound = None;
        trip.inbound = None;
    }
    let stored = if outbound {
        trip.outbound.take()
    } else {
        trip.inbound.take()
    };
    let plan = match stored {
        Some(route) => Ok(route),
        None => {
            if recovery
                .as_ref()
                .is_none_or(|search| !search.matches(from, to))
            {
                sim.write::<FireFleet>().retire_search(recovery.take());
                *recovery = Some(DriveSearch::new(from, to));
            }
            recovery
                .as_mut()
                .unwrap()
                .advance(&map, work)
                .map(|(_, path)| path)
        }
    };
    let incomplete = plan.as_ref().err() == Some(&AccessError::WorkLimit);
    let itinerary = plan
        .ok()
        .and_then(|route| Itinerary::service_drive(&map, from, to, route));
    drop(map);
    if !incomplete {
        sim.write::<FireFleet>().retire_search(recovery.take());
    }
    let vehicle = &mut sim.world.vehicles[truck];
    if let Some(itinerary) = itinerary {
        vehicle.it = itinerary;
        trip.graph = Some(revision);
        true
    } else {
        if matches!(
            trip.phase,
            ServiceTripPhase::Outbound | ServiceTripPhase::Returning
        ) {
            vehicle.it =
                Itinerary::wait_for_reroute_to_lane(from.lane, from.offset_cm as f32 / 100.0);
        }
        vehicle.speed.0 = 0.0;
        trip.retry_at = Tick(now.0 + if incomplete { 1 } else { RETRY_TICKS });
        false
    }
}

fn valid_saved_route(
    map: &Map,
    from: DirectedLaneAnchor,
    to: DirectedLaneAnchor,
    path: &[Traversable],
) -> bool {
    if path.is_empty() {
        return from.lane == to.lane && from.offset_cm <= to.offset_cm;
    }
    let mut lane = from.lane;
    let mut chunks = path.rchunks_exact(2);
    for pair in &mut chunks {
        let (TraverseKind::Lane(dst), TraverseKind::Turn(turn)) = (pair[0].kind, pair[1].kind)
        else {
            return false;
        };
        if turn.src != lane
            || turn.dst != dst
            || turn.bidirectional
            || pair.iter().any(|step| {
                step.dir != crate::map::TraverseDirection::Forward || step.raw_points(map).is_none()
            })
            || map
                .get(dst)
                .is_none_or(|lane| lane.kind != crate::map::LaneKind::Driving)
        {
            return false;
        }
        lane = dst;
    }
    chunks.remainder().is_empty() && lane == to.lane
}

/// Rebuild transient movement indexes from the saved claims and verify their live counterparts.
pub(super) struct FireRestore {
    active: BTreeSet<UnitKey>,
    outbound: BTreeMap<VehicleID, (BuildingID, u64, [HumanID; 2])>,
    assignments: BTreeMap<u64, UnitKey>,
    /// Units whose persisted scene failed validation on load: their trips are
    /// failed and their cached routes cleared so the trucks return home.
    dropped: BTreeSet<UnitKey>,
}

pub(super) fn validate_apron(
    map: &Map,
    apron: &FireApronPreview,
    pending_edit: bool,
    roadside: bool,
) -> Result<(), &'static str> {
    validate_geometry(Some(map), apron, pending_edit, roadside)
}

// A spent scene describes history. Its road, lane and curb may all be gone.
// Still bound the entire footprint, including the short roadside approaches.
fn validate_geometry(
    map: Option<&Map>,
    apron: &FireApronPreview,
    pending_edit: bool,
    roadside: bool,
) -> Result<(), &'static str> {
    let bad_anchor = |map: &Map, anchor: DirectedLaneAnchor, endpoint: Vec3| {
        map.get(anchor.lane).is_none_or(|lane| {
            let offset = anchor.offset_cm as f32 / 100.0;
            lane.kind != crate::map::LaneKind::Driving
                || lane.parent != apron.road
                || offset > lane.points.length()
                || !lane.points.point_along(offset).is_close(endpoint, 0.05)
        })
    };
    if apron.arrival.lane != apron.departure.lane
        || apron.arrival.offset_cm >= apron.departure.offset_cm
        || !apron.bay.pos.is_finite()
        || !(0.99..=1.01).contains(&apron.bay.dir.mag2())
        || !apron.pocket.is_finite()
        || apron.pocket.distance2(apron.bay.pos) > 36.0
        || !apron.door.is_finite()
        || apron
            .envelope
            .corners
            .iter()
            .any(|corner| !corner.is_finite())
        || (!pending_edit
            && map.is_some_and(|map| {
                map.get(apron.road).is_none()
                    || bad_anchor(map, apron.arrival, apron.arrival_sweep[0])
                    || bad_anchor(map, apron.departure, apron.departure_sweep[16])
                    || apron.parking_displacements.iter().any(|&spot| {
                        map.parking.get(spot).is_none_or(|p| {
                            map.get(p.parent)
                                .is_none_or(|lane| lane.parent != apron.road)
                        })
                    })
            }))
    {
        return Err("invalid persisted fire apron");
    }
    let shapes = apron.protected_footprints();
    let bounds = shapes[0].bbox().union(shapes[1].bbox());
    let max_edge = map
        .and_then(|m| m.get(apron.road))
        .map_or(128.0, |road| road.width + 128.0);
    let size = bounds.ur - bounds.ll;
    // A roadside stop drives its sweeps along the lane itself, far beyond the
    // bay envelope; validate those paths against their own lane footprint
    // instead of the envelope's neighbourhood.
    let lane_id = apron.arrival.lane;
    let entry_offset = apron.arrival.offset_cm as f32 / 100.0;
    let exit_offset = apron.departure.offset_cm as f32 / 100.0;
    let in_lane_corridor = |point: &Vec3| -> bool {
        let Some(map) = map else {
            return point.distance2(apron.bay.pos) <= 32.0 * 32.0;
        };
        let Some(lane) = map.get(lane_id) else {
            return false;
        };
        let along = lane.points.length_at_proj(lane.points.project(*point));
        along >= entry_offset - 4.0
            && along <= exit_offset + 4.0
            && lane.points.point_along(along).xy().distance(point.xy()) <= 8.0
    };
    if !valid_claim_bounds(bounds)
        || size.x > max_edge
        || size.y > max_edge
        || !bounds.expand(0.1).contains(apron.bay.pos.xy())
        || apron.door.distance2(apron.pocket) > 2500.1
    {
        return Err("fire apron exceeds its road geometry");
    }
    for (path, bay_end, pocket) in [
        (apron.arrival_sweep, 16, Some(apron.pocket)),
        (apron.departure_sweep, 0, None),
    ] {
        if !path[bay_end].is_close(apron.bay.pos, 0.05)
            || path.iter().any(|point| {
                !point.is_finite()
                    // The along-lane corridor exception belongs to roadside stops, whose
                    // sweeps run down the lane; a station bay must stay inside its envelope.
                    || !(bounds.expand(1.0).contains(point.xy())
                        || (roadside && in_lane_corridor(point)))
                    || (point.z - apron.bay.pos.z).abs() > 1.25
            })
            || !valid_claim_bounds(SweepClaim::new(path, pocket).bounds)
        {
            return Err("invalid persisted fire sweep");
        }
    }
    Ok(())
}

/// HOTFIX-J item 2: the along-lane corridor exception in [`validate_apron`]
/// belongs to roadside stops only — a stop whose apron envelope hugs its
/// frontage lane (along-lane extent 2·(transition + radius) ≈ 54 m, width
/// ~3·radius + 1). An ordinary pull-off or station bay spreads a long
/// envelope across the road edge and must keep its sweeps inside their
/// envelope. Derive the flag from the apron shape so no caller can widen
/// the exception by passing `true`.
fn is_roadside_stop(apron: &FireApronPreview) -> bool {
    let dir = apron.bay.dir.xy().normalize();
    let mut min = f32::MAX;
    let mut max = f32::MIN;
    for corner in apron.envelope.corners {
        let along = corner.dot(dir);
        min = min.min(along);
        max = max.max(along);
    }
    max - min <= 30.0
}

fn collect_apron(
    map: &Map,
    claims: &mut ClaimSet,
    site: BuildingID,
    owner: ClaimOwner,
    wire_owner: ServiceCurbOwner,
    apron: &FireApronPreview,
    active: bool,
    pending_edit: bool,
    roadside: bool,
) -> Result<(), &'static str> {
    // The apron type is explicit: the roadside lane-corridor exception applies
    // to roadside stops only, never to station bays (HOTFIX-J fallback).
    validate_apron(map, apron, pending_edit, roadside)?;
    for &spot in &apron.parking_displacements {
        claims
            .curb(spot, owner, wire_owner)
            .map_err(|error| error.reason())?;
    }
    claims
        .frontage(
            apron.road,
            site,
            owner,
            apron.protected_footprints(),
            active,
        )
        .map_err(|error| error.reason())
}

impl FireFleet {
    pub(super) fn collect_claims(
        &self,
        sim: &Simulation,
        claims: &mut ClaimSet,
    ) -> Result<FireRestore, &'static str> {
        let map = sim.map();
        let now = elapsed_tick(sim);
        // P12-E1: a response history the game could not have written is refused with
        // an error, never by aborting the process.
        if self
            .history
            .iter()
            .any(|event| event.tick > now || event.incident == 0 || !event.position.is_finite())
            || self
                .history
                .iter()
                .zip(self.history.iter().skip(1))
                .any(|(a, b)| a.tick > b.tick)
        {
            return Err("invalid persisted fire response history");
        }
        let current = &self.routes.current;
        let mut trucks = BTreeSet::new();
        let mut active: BTreeSet<UnitKey> = BTreeSet::new();
        let mut outbound = BTreeMap::new();
        let mut assignments: BTreeMap<u64, UnitKey> = BTreeMap::new();
        let mut dropped: BTreeSet<UnitKey> = BTreeSet::new();
        for (&site, station) in &self.stations {
            let building = map.get(site).ok_or("missing fire station")?;
            if station.units.is_empty()
                || station.units.len() > usize::from(prototypes::MAX_FIRE_BAYS)
                || station.roster.len() > MAX_ROSTER_SEATS
                || station
                    .roster
                    .iter()
                    .flatten()
                    .collect::<BTreeSet<_>>()
                    .len()
                    != station.roster.iter().flatten().count()
            {
                return Err("invalid persisted fire station");
            }
            for (bay, unit) in station.units.iter().enumerate() {
                let bay = bay as u8;
                let unit_key = (site, bay);
                // A truck lost while its siblings are out waits for the station to close.
                let vehicle = match sim.get(unit.truck) {
                    Some(vehicle) => Some(vehicle),
                    None if unit.trip.is_none() && station.units.len() > 1 => None,
                    None => return Err("missing fire truck"),
                };
                let pending_edit =
                    unit.trip.is_none() && self.apron_pending(unit.apron.road, site);
                if (!is_fire_station(building.kind)
                    && building.kind != crate::map::BuildingKind::SiteRemnant)
                    || (!pending_edit && building.connected_road != Some(unit.apron.road))
                    || vehicle.is_some() && !trucks.insert(unit.truck)
                    || vehicle.is_some_and(|vehicle| !matches!(vehicle.vehicle.kind, VehicleKind::Truck))
                {
                    return Err("invalid persisted fire station");
                }
                let idle_owner = bay_owner(site, bay);
                collect_apron(
                    &map,
                    claims,
                    site,
                    idle_owner,
                    curb_owner(site, bay),
                    &unit.apron,
                    unit.trip.is_some(),
                    pending_edit,
                    false,
                )?;
                // Extra bays use their own boarding point along the frontage.
                if bay == 0 && building.door_pos != unit.apron.door {
                    return Err("fire apron does not reach the station door");
                }
                let Some(trip) = &unit.trip else {
                    let Some(vehicle) = vehicle else {
                        continue;
                    };
                    claims
                        .insert(ClaimKey::Vehicle(unit.truck), idle_owner)
                        .map_err(|error| error.reason())?;
                    if !matches!(vehicle.vehicle.state, VehicleState::ParkedAtDepot)
                        || vehicle.trans != unit.apron.bay
                        || vehicle.collider.is_some()
                    {
                        return Err("idle fire truck is outside its apron");
                    }
                    continue;
                };
                let vehicle = vehicle.expect("a truck on a call exists");
                active.insert(unit_key);
                let needs_scene = matches!(
                    trip.phase,
                    ServiceTripPhase::Boarding
                        | ServiceTripPhase::Merging
                        | ServiceTripPhase::Outbound
                        | ServiceTripPhase::Parking
                        | ServiceTripPhase::WalkingToSite
                        | ServiceTripPhase::Working
                        | ServiceTripPhase::WalkingToTruck
                        | ServiceTripPhase::LeavingScene
                );
                if matches!(trip.phase, ServiceTripPhase::Servicing | ServiceTripPhase::Unloading
                    | ServiceTripPhase::Handover | ServiceTripPhase::Staging)
                    || trip.incident == 0
                    || trip.phase_since > now
                    || trip.last_progress > now
                    || trip.retry_at.0 > now.0.saturating_add(HOLD_DEADLINE)
                    || !trip.position.is_finite()
                    || trip.last_positions.iter().any(|pos| !pos.is_finite())
                    || needs_scene
                        && !trip.scene_reserved
                        && !is_patrol(trip)
                        && !(trip.failed
                            && matches!(
                                trip.phase,
                                ServiceTripPhase::Boarding
                                    | ServiceTripPhase::Merging
                                    | ServiceTripPhase::Outbound
                                    | ServiceTripPhase::WalkingToTruck
                            ))
                    || (!trip.failed && trip.crew.contains(&None))
                {
                    return Err("invalid persisted fire response");
                }
                let owner = response_owner(site, bay, trip.incident);
                // Patrols have no reservation even on the way out. Only the
                // homeward phases no longer consume any scene geometry.
                let spent = !trip.scene_reserved
                    && matches!(
                        trip.phase,
                        ServiceTripPhase::Returning
                            | ServiceTripPhase::Docking
                            | ServiceTripPhase::LeavingTruck
                    );
                let scene_error = validate_geometry(
                    (!spent).then_some(&map),
                    &trip.scene,
                    false,
                    is_roadside_stop(&trip.scene),
                )
                .err()
                .or((trip.scene_reserved
                    && map.get(trip.site).is_none_or(|scene| {
                        scene.door_pos != trip.scene.door
                            || scene.connected_road != Some(trip.scene.road)
                    }))
                .then_some("invalid persisted fire scene"));
                if scene_error.is_none()
                    && !trip.failed
                    && !is_patrol(trip)
                    && assignments.insert(trip.incident, unit_key).is_some()
                {
                    return Err("duplicate fire response assignment");
                }
                if let Some(error) = scene_error {
                    log::warn!(
                        "dropped invalid persisted fire scene: station={site:?} incident={} reason={error:?}",
                        trip.incident
                    );
                    dropped.insert(unit_key);
                    if trip.scene_reserved {
                        // Verify the saved curb tags against parking before
                        // recover_scenes releases them.
                        for spot in &trip.scene.parking_displacements {
                            claims
                                .curb(*spot, owner, ServiceCurbOwner::Scene(trip.site))
                                .map_err(|error| error.reason())?;
                        }
                    }
                }
                claims
                    .insert(ClaimKey::Vehicle(unit.truck), owner)
                    .map_err(|error| error.reason())?;
                claims
                    .trip(TripClaim {
                        owner,
                        vehicle: unit.truck,
                        crew_seats: 2,
                        patient_transport: None,
                        boarded: matches!(
                            trip.phase,
                            ServiceTripPhase::Merging
                                | ServiceTripPhase::Outbound
                                | ServiceTripPhase::Parking
                                | ServiceTripPhase::LeavingScene
                                | ServiceTripPhase::Returning
                                | ServiceTripPhase::Docking
                        ),
                    })
                    .map_err(|error| error.reason())?;
                for (seat, member) in trip.crew.iter().enumerate() {
                    if let Some(id) = member {
                        claims
                            .insert(ClaimKey::Person(*id), crew_owner(owner, seat))
                            .map_err(|error| error.reason())?;
                    }
                }
                let parked = match trip.phase {
                    ServiceTripPhase::Boarding | ServiceTripPhase::LeavingTruck => {
                        Some(unit.apron.bay)
                    }
                    ServiceTripPhase::WalkingToSite
                    | ServiceTripPhase::Working
                    | ServiceTripPhase::WalkingToTruck => {
                        // A rejected scene cannot tell us where the engine is.
                        Some(if scene_error.is_some() || !trip.scene_reserved {
                            if !vehicle.trans.pos.is_finite()
                                || !(0.99..=1.01).contains(&vehicle.trans.dir.mag2())
                            {
                                return Err("invalid stranded fire truck position");
                            }
                            vehicle.trans
                        } else {
                            trip.scene.bay
                        })
                    }
                    _ => None,
                };
                if let Some(parking) = parked {
                    // A scene stop keeps its lane obstacle until departure;
                    // a station bay must be clear of a collision body.
                    let scene_stop = matches!(
                        trip.phase,
                        ServiceTripPhase::WalkingToSite
                            | ServiceTripPhase::Working
                            | ServiceTripPhase::WalkingToTruck
                    );
                    if vehicle.trans != parking
                        || (!scene_stop && vehicle.collider.is_some())
                        || !matches!(vehicle.vehicle.state, VehicleState::ParkedAtDepot)
                    {
                        return Err("fire truck does not reciprocate the crew phase");
                    }
                }
                let has_current_route = if bay == 0 {
                    current.contains(&site)
                } else {
                    self.routes.current_extra.contains(&unit_key)
                };
                if has_current_route && trip.phase == ServiceTripPhase::Returning {
                    if let Some(route) = vehicle.it.get_route() {
                        let home = unit.apron.arrival;
                        if vehicle.it.target()
                            != Some(crate::map_dynamic::ItineraryTarget::DirectedLane(
                                home.lane,
                                home.offset_cm as f32 / 100.0,
                            ))
                            || route.cur.raw_points(&map).is_none()
                            || route
                                .reversed_route
                                .iter()
                                .any(|leg| leg.raw_points(&map).is_none())
                        {
                            return Err("invalid fire return route");
                        }
                    }
                }
                if has_current_route
                    && scene_error.is_none()
                    && (trip.outbound.as_ref().is_some_and(|route| {
                        !valid_saved_route(&map, unit.apron.departure, trip.scene.arrival, route)
                    }) || trip.inbound.as_ref().is_some_and(|route| {
                        !valid_saved_route(&map, trip.scene.departure, unit.apron.arrival, route)
                    }))
                {
                    return Err("invalid cached fire route");
                }
                if trip.scene_reserved && scene_error.is_none() {
                    collect_apron(
                        &map,
                        claims,
                        trip.site,
                        owner,
                        ServiceCurbOwner::Scene(trip.site),
                        &trip.scene,
                        true,
                        false,
                        is_roadside_stop(&trip.scene),
                    )?;
                }
                if trip.phase == ServiceTripPhase::Outbound
                    && !trip.failed
                    && scene_error.is_none()
                    && !is_patrol(trip)
                {
                    let [Some(first), Some(second)] = trip.crew else {
                        return Err("an outbound response is missing a crew member");
                    };
                    if fire_incident(sim, trip.site).is_some_and(|fire| fire.id == trip.incident) {
                        outbound.insert(unit.truck, (trip.site, trip.incident, [first, second]));
                    }
                }
                let sweep = match trip.phase {
                    ServiceTripPhase::Merging => {
                        Some(SweepClaim::new(unit.apron.departure_sweep, None))
                    }
                    ServiceTripPhase::Parking if scene_error.is_none() => Some(SweepClaim::new(
                        trip.scene.arrival_sweep,
                        Some(trip.scene.pocket),
                    )),
                    ServiceTripPhase::LeavingScene if scene_error.is_none() => {
                        Some(SweepClaim::new(trip.scene.departure_sweep, None))
                    }
                    ServiceTripPhase::Docking => Some(SweepClaim::new(
                        unit.apron.arrival_sweep,
                        Some(unit.apron.pocket),
                    )),
                    _ => None,
                };
                if let Some(sweep) = sweep {
                    claims.sweep(unit.truck, sweep);
                }
            }
        }
        if !current.iter().all(|&site| active.contains(&(site, 0)))
            || !self.routes.current_extra.is_subset(&active)
            || self
                .routes
                .dispatch
                .keys()
                .any(|key @ (alarm, site, id)| {
                    !self.alarms.contains_key(key)
                        && !assignments.contains_key(id)
                        && fire_incident(sim, *site)
                            .is_some_and(|fire| fire.id == *id && fire.alarm_tick == *alarm)
                })
            || self
                .routes
                .recoveries
                .keys()
                .any(|truck| !trucks.contains(truck))
        {
            return Err("orphaned fire route work");
        }
        if self
            .patrol_cover
            .values()
            .any(|cover| cover.points > PATROL_CAP || cover.at > now)
        {
            return Err("invalid fire patrol cover");
        }
        let horizon = now.0.saturating_add(HOLD_DEADLINE);
        let incidents = sim.read::<ServiceIncidents>();
        let mut live_alarms = 0;
        for (&(alarm_tick, site, id), alarm) in &self.alarms {
            let active = incidents.incident(site).filter(|fire| fire.id == id);
            if alarm.due.0 > horizon
                || alarm.due < alarm_tick
                || active.is_some_and(|fire| fire.alarm_tick != alarm_tick)
            {
                return Err("invalid persisted fire alarm");
            }
            live_alarms += usize::from(active.is_some() && !assignments.contains_key(&id));
        }
        // Every live dispatch search must have a matching alarm. Stale records
        // are discarded by restore_indexes and count only against the decode budget.
        if live_alarms > map.buildings().len() {
            return Err("too many live fire alarms");
        }
        // Stock v0.14.1 could retain station candidates after their buildings were cleared.
        // Require station ownership for candidate buildings that still exist.
        let invalid_candidate = |site: &BuildingID| {
            !self.stations.contains_key(site) && map.get(*site).is_some()
        };
        if self.routes.dispatch.iter().any(|(&(alarm_tick, site, id), search)| {
            if assignments.contains_key(&id)
                || fire_incident(sim, site).is_none_or(|fire| fire.id != id || fire.alarm_tick != alarm_tick)
            {
                return false;
            }
            validate_apron(&map, &search.scene, false, is_roadside_stop(&search.scene)).is_err()
                || search.stations.iter().any(invalid_candidate)
                || search
                    .search
                    .as_ref()
                    .is_some_and(|search| !search.valid_on(&map))
                || search
                    .outgoing
                    .as_ref()
                    .is_some_and(|(_, legs)| legs.iter().any(|leg| leg.raw_points(&map).is_none()))
                || search.best.as_ref().is_some_and(|best| {
                    invalid_candidate(&best.rank.1)
                        || best
                            .outbound
                            .iter()
                            .chain(&best.inbound)
                            .any(|leg| leg.raw_points(&map).is_none())
                })
        }) || self
            .routes
            .recoveries
            .values()
            .any(|search| !search.valid_on(&map))
        {
            return Err("invalid dispatch candidate ownership");
        }
        Ok(FireRestore {
            active,
            outbound,
            assignments,
            dropped,
        })
    }

    pub(super) fn restore_indexes(
        &mut self,
        sim: &Simulation,
        indexes: FireRestore,
    ) -> BTreeSet<UnitKey> {
        let FireRestore {
            active,
            outbound,
            assignments,
            dropped,
        } = indexes;
        let map = sim.map();
        let now = elapsed_tick(sim);
        let revision = access_revision(&map);
        // The prototype may have changed since the save: seat the roster by it.
        for (&site, station) in &mut self.stations {
            if let Some(spec) = fire_spec(&map, site) {
                station.roster.resize(spec.roster_seats(), None);
            }
        }
        let current = std::mem::take(&mut self.routes.current);
        let current_extra = std::mem::take(&mut self.routes.current_extra);
        self.routes.graph = (!std::mem::take(&mut self.epoch_changed)).then_some(revision);
        for (&site, station) in &mut self.stations {
            for (bay, unit) in station.units.iter_mut().enumerate() {
                if let Some(trip) = &mut unit.trip {
                    let current = if bay == 0 {
                        current.contains(&site)
                    } else {
                        current_extra.contains(&(site, bay as u8))
                    };
                    trip.graph = current.then_some(revision);
                }
            }
        }
        self.outbound = outbound;
        self.active_units = active;
        let wake_overrides = std::mem::take(&mut self.wake_overrides);
        let maintenance_loaded = std::mem::take(&mut self.maintenance_loaded);
        let wakes: Vec<_> = self
            .stations
            .iter()
            .flat_map(|(&site, station)| {
                station
                    .units
                    .iter()
                    .enumerate()
                    .map(move |(bay, unit)| ((site, bay as u8), unit))
            })
            .filter_map(|(key, unit)| {
                let trip = unit.trip.as_ref()?;
                let active =
                    fire_incident(sim, trip.site).is_some_and(|fire| fire.id == trip.incident);
                let due = wake_overrides.get(&key).copied().unwrap_or_else(|| {
                    if !maintenance_loaded
                        && trip.phase == ServiceTripPhase::Working
                        && !crew_at_scene(sim, trip)
                    {
                        now
                    } else {
                        trip_wake_time(trip, active)
                    }
                });
                Some((key, due))
            })
            .collect();
        for (key, due) in wakes {
            self.wake_trip(key, due);
        }
        self.assignments = assignments;
        self.alarms.retain(|&(alarm, site, id), _| {
            !self.assignments.contains_key(&id)
                && fire_incident(sim, site)
                    .is_some_and(|fire| fire.id == id && fire.alarm_tick == alarm)
        });
        self.routes.dispatch.retain(|key, search| {
            // Restart the search if a cleared winner may have ruled out other candidates.
            if !self.alarms.contains_key(key)
                || search
                    .best
                    .as_ref()
                    .is_some_and(|best| !self.stations.contains_key(&best.rank.1))
            {
                return false;
            }
            if search
                .stations
                .last()
                .is_some_and(|site| !self.stations.contains_key(site))
            {
                search.search = None;
                search.outgoing = None;
            }
            search.stations.retain(|site| self.stations.contains_key(site));
            true
        });
        self.roadside_lane
            .retain(|key, _| self.alarms.contains_key(key));
        self.alarm_wakes
            .retain(|key, _| self.alarms.contains_key(key));
        self.station_scan_after
            .retain(|key, _| self.alarms.contains_key(key));
        self.station_scan_rank
            .retain(|key, _| self.alarms.contains_key(key));
        let mut grid = StationGrid::default();
        let mut ranges = BTreeMap::new();
        let mut idle = BTreeSet::new();
        let mut road_stations = BTreeMap::<_, BTreeSet<_>>::new();
        for (&site, station) in &self.stations {
            road_stations
                .entry(station.apron().road)
                .or_default()
                .insert(site);
            if let Some(range) = station_range(&map, site) {
                ranges.insert(site, range);
                if station.idle() && station.roster.iter().flatten().count() >= 2 {
                    grid.insert(site, station.apron().door, range);
                    idle.insert(site);
                }
            }
        }
        self.road_stations = road_stations;
        self.station_grid = grid;
        self.station_ranges = ranges;
        self.idle_ready = idle;
        let power = sim.read::<ElectricityFlow>();
        for &site in self.stations.keys() {
            self.station_power
                .entry(site)
                .or_insert_with(|| station_powered(&map, &power, site));
        }
        let mut due_alarms: [BTreeSet<_>; 3] = Default::default();
        for (&key, &alarm) in &self.alarms {
            let class = self.alarm_class(key, alarm);
            due_alarms[class].insert((alarm.due, key));
        }
        self.due_alarms = due_alarms;
        for fire in sim.read::<ServiceIncidents>().active() {
            let key = (fire.alarm_tick, fire.site, fire.id);
            if !self.assignments.contains_key(&fire.id) && !self.alarms.contains_key(&key) {
                // Older snapshots can be taken between the incident start and the old dispatch poll.
                self.due_alarms[1].insert((fire.alarm_tick, key));
            }
        }
        dropped
    }
}

#[cfg(test)]
mod tests {
    use super::super::{
        claims::ServiceClaims,
        kernel::SWEEP_RADIUS,
    };
    use super::*;
    use crate::tests::p9_fire::{
        dense_street_fire, fire_station_on_parking_loop, fire_station_on_parking_loop_with,
        load_legacy_fire_prototypes, staff_fire_for_alarm, staffed_fire_at_alarm,
    };
    use crate::tests::p9_staff::{power_and_hire, seat_worker, two_crew_station, TwoCrewStation};
    use crate::transportation::junction_admission::EntryOwner;
    use crate::transportation::road::{vehicle_decision_system, vehicle_state_update_system};
    use geom::{vec2, vec3, Intersect, Transform, Vec2, OBB};
    use prototypes::{BuildingGen, DELTA};

    /// S0 fix round (COVERAGE-S0-f): crew pairing mirrors dispatch — seat
    /// -aligned chunks first, roster gaps pooled and re-paired. One emptied
    /// seat plus both relief seats on shift must still pair into two complete
    /// crews (the aligned-chunk count alone would report one).
    #[test]
    fn s0_fire_crews_pool_across_roster_gaps() {
        if !crate::tests::in_prototype_fixture_process(
            module_path!(),
            "s0_fire_crews_pool_across_roster_gaps",
        ) {
            return;
        }
        let TwoCrewStation { mut test, station, .. } = two_crew_station();
        // The roster fills on the first ticks; wait for both crews indoors.
        for _ in 0..40 {
            if crate::services::fire::service_station(&test.g, station)
                .is_some_and(|view| view.crews_home >= 2)
            {
                break;
            }
            test.tick_fast();
        }
        // Commission two trucks so the live-vehicle cap admits both crews.
        for bay in 0..2u8 {
            let apron =
                crate::souls::service_access::preview_fire_apron(&test.g, station).unwrap();
            let unit = commission_unit(&mut test.g, bay_owner(station, bay), apron);
            test.g
                .write::<FireFleet>()
                .stations
                .get_mut(&station)
                .unwrap()
                .units
                .push(unit);
        }
        assert_eq!(
            telemetry_crews_complete(&test.g, station), 2,
            "two commissioned bays with four on-shift workers report two crews"
        );
        // Empty one occupied seat: pooling must re-pair the remaining three
        // workers into one complete crew — U falls to one, never to zero.
        let seats: Vec<usize> = test.g
            .read::<FireFleet>()
            .stations[&station]
            .roster
            .iter()
            .enumerate()
            .filter(|(_, seat)| seat.is_some())
            .map(|(index, _)| index)
            .collect();
        assert_eq!(seats.len(), 4, "four seated crew members");
        let seat_one = test.g.read::<FireFleet>().stations[&station].roster[seats[1]];
        test.g
            .write::<FireFleet>()
            .stations
            .get_mut(&station)
            .unwrap()
            .roster[seats[1]] = None;
        assert_eq!(
            telemetry_crews_complete(&test.g, station), 1,
            "a roster gap re-pairs the remaining workers instead of collapsing U"
        );
        // Restore the seat and ground one truck: the live-vehicle cap binds.
        test.g
            .write::<FireFleet>()
            .stations
            .get_mut(&station)
            .unwrap()
            .roster[seats[1]] = seat_one;
        // Ground every truck but the first: the live-vehicle cap binds.
        let dead = VehicleID::from(slotmapd::KeyData::from_ffi(10_000));
        test.g
            .write::<FireFleet>()
            .stations
            .get_mut(&station)
            .unwrap()
            .units
            .iter_mut()
            .skip(1)
            .for_each(|unit| unit.truck = dead);
        assert_eq!(
            telemetry_crews_complete(&test.g, station), 1,
            "one grounded truck caps U at one crew"
        );
    }

    #[test]
    fn p9_fire_construction_undo_restores_the_second_bay_after_a_road_edit() {
        use crate::map::{LanePatternBuilder, MapProject, ProjectFilter, ProjectKind};
        use crate::souls::events::offer_fixture_fire;
        use crate::world_command::{CommandOutcomes, WorldCommand, WorldCommands};

        if !crate::tests::in_prototype_fixture_process(
            module_path!(),
            "p9_fire_construction_undo_restores_the_second_bay_after_a_road_edit",
        ) {
            return;
        }
        let TwoCrewStation {
            mut test,
            station: site,
            ..
        } = two_crew_station();
        test.tick_fast();
        let aprons = |sim: &Simulation| sim.read::<FireFleet>().construction_apron(site).unwrap();
        let before = aprons(&test.g);
        assert_eq!(before.len(), 2);
        let bay = before[1].bay.pos;
        let command = WorldCommand::MapMakeConnection {
            from: MapProject::ground(bay + vec3(0.0, 100.0, 0.0)),
            to: MapProject::ground(bay + vec3(0.0, 3.0, 0.0)),
            inter: None,
            pat: LanePatternBuilder::default()
                .one_way(true)
                .parking(false)
                .sidewalks(false)
                .build(),
        };
        let apply = |sim: &mut Simulation, command| {
            let mut batch = WorldCommands::from(vec![command]);
            batch.track_construction(sim);
            sim.apply_commands(batch.iter());
            assert_eq!(sim.read::<CommandOutcomes>().rejections_for(0), []);
        };
        apply(&mut test.g, command);
        {
            let map = test.g.map();
            let meets_new_road = |apron: &FireApronPreview| {
                map.spatial_map()
                    .query(apron.envelope, ProjectFilter::ROAD)
                    .any(|object| matches!(object, ProjectKind::Road(road) if road != apron.road))
            };
            assert!(!meets_new_road(&before[0]));
            assert!(meets_new_road(&before[1]));
        }
        let after = aprons(&test.g);
        assert!(crate::map::same_record(before.first(), after.first()));
        assert_eq!(after.len(), 2);
        assert_ne!(before[1].bay.pos, after[1].bay.pos);

        apply(&mut test.g, WorldCommand::UndoConstruction);
        assert!(crate::map::same_record(Some(&before), Some(&aprons(&test.g))));
        apply(&mut test.g, WorldCommand::RedoConstruction);
        assert!(crate::map::same_record(Some(&after), Some(&aprons(&test.g))));

        let target = test
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(330.0, 129.0), Vec2::Y, 20.0, 20.0),
                BuildingKind::House,
                BuildingGen::NoWalkway {
                    door_pos: vec2(0.0, -9.0),
                },
                None,
                Some(after[0].road),
            )
            .unwrap();
        assert!(offer_fixture_fire(&test.g, target));
        let phase = (0..1_000).find_map(|_| {
            test.tick_fast();
            service_station(&test.g, site).unwrap().phase
        });
        assert_eq!(
            phase,
            Some(ServiceTripPhase::Boarding),
            "response blocker: {:?}",
            fire_response_blocker(&test.g, target)
        );
        // Isolate the fleet check from the active frontage check.
        test.g
            .map_mut()
            .active_service_frontages
            .retain(|&(_, owner, _)| owner != site);
        let road_count = test.g.map().roads().len();
        let mut undo = WorldCommands::from(vec![WorldCommand::UndoConstruction]);
        undo.track_construction(&test.g);
        test.g.apply_commands(undo.iter());
        assert_eq!(
            test.g.read::<CommandOutcomes>().rejections_for(0),
            &[("UndoConstruction", Rejection::ConstructionSiteInUse)]
        );
        assert_eq!(test.g.map().roads().len(), road_count);
        assert!(crate::map::same_record(Some(&after), Some(&aprons(&test.g))));
        assert_eq!(
            service_station(&test.g, site).unwrap().phase,
            Some(ServiceTripPhase::Boarding)
        );
    }

    #[test]
    fn p9_fire_construction_moves_both_bays_and_their_trucks() {
        use crate::tests::p9_fire::fire_station_on_parking_loop_with;
        use crate::tests::p9_staff::two_crew_prototypes;
        use crate::world_command::{BuildingMove, CommandOutcomes, WorldCommand, WorldCommands};

        if !crate::tests::in_prototype_fixture_process(
            module_path!(),
            "p9_fire_construction_moves_both_bays_and_their_trucks",
        ) {
            return;
        }
        let test = crate::tests::TestCtx::new_fast();
        two_crew_prototypes(false);
        let (mut test, site) = fire_station_on_parking_loop_with(test, 1);
        let road = test
            .g
            .map()
            .roads()
            .values()
            .find(|road| road.points().first().y == 410.0 && road.points().last().y == 410.0)
            .unwrap()
            .id;
        let bays = |sim: &Simulation| {
            sim.read::<FireFleet>().stations[&site]
                .units
                .iter()
                .enumerate()
                .map(|(bay, unit)| {
                    let vehicle = &sim.world.vehicles[unit.truck];
                    assert_eq!(vehicle.trans.pos, unit.apron.bay.pos);
                    assert!(sim
                        .map()
                        .service_frontage_keys()
                        .any(|key| key == (unit.apron.road, site, bay as u8)));
                    (unit.truck, unit.apron.road, unit.apron.bay.pos)
                })
                .collect::<Vec<_>>()
        };
        let apply = |sim: &mut Simulation, command| {
            let mut batch = WorldCommands::from(vec![command]);
            batch.track_construction(sim);
            sim.apply_commands(batch.iter());
            assert_eq!(sim.read::<CommandOutcomes>().rejections_for(0), []);
        };
        let before = bays(&test.g);
        assert_eq!(before.len(), 2);
        // The batch's before image can predate the second bay's commission.
        let aprons = test.g.read::<FireFleet>().construction_apron(site).unwrap();
        let recorded = RecordPatch(BTreeMap::from([(
            site,
            [Some(vec![aprons[0].clone()]), Some(aprons)],
        )]));
        assert_eq!(check_construction_aprons(&test.g, &recorded, 1), Ok(()));
        apply(
            &mut test.g,
            WorldCommand::MoveBuilding {
                building: site,
                destination: BuildingMove::Site {
                    center: vec2(220.0, 378.0),
                    facing: -Vec2::Y,
                    frontage: Some(road),
                },
            },
        );
        let after = bays(&test.g);
        assert_eq!(after.len(), before.len());
        for (&(truck, old_road, old_bay), &(new_truck, new_road, new_bay)) in before.iter().zip(&after) {
            assert_eq!(truck, new_truck);
            assert_ne!(old_road, new_road);
            assert_eq!(new_road, road);
            assert_ne!(old_bay, new_bay);
        }
        apply(&mut test.g, WorldCommand::UndoConstruction);
        assert_eq!(bays(&test.g), before);
        apply(&mut test.g, WorldCommand::RedoConstruction);
        assert_eq!(bays(&test.g), after);
    }

    #[test]
    fn p9b_fix_stationless_alarm_gets_an_attempt() {
        let (mut test, station, target, _) = staffed_fire_at_alarm();
        release_station(&mut test.g, station);
        test.tick_fast();
        assert_eq!(
            fire_response_blocker(&test.g, target),
            Some(FireResponseBlocker::Staffing)
        );
    }

    #[test]
    fn p9b_fix_idle_apron_checks_lane_endpoints_on_restore() {
        let (test, station) = fire_station_on_parking_loop();
        test.g
            .write::<FireFleet>()
            .stations
            .get_mut(&station)
            .unwrap()
            .units[0]
            .apron
            .departure_sweep[16]
            .x += 12.0;
        let bytes = Bincode::encode(&test.g).unwrap();
        assert!(Simulation::decode_snapshot(&bytes).is_err());
    }

    #[test]
    fn fire2_invalid_scene_recovery_survives_immediate_resave() {
        use ServiceTripPhase::*;
        for phase in [
            Boarding,
            Merging,
            Outbound,
            Parking,
            WalkingToSite,
            Working,
            WalkingToTruck,
            LeavingScene,
        ] {
            let (mut test, station, target, _) = dense_street_fire();
            reach_phase(&mut test, station, phase);
            let (truck, incident) = {
                let mut fleet = test.g.write::<FireFleet>();
                let unit = &mut fleet.stations.get_mut(&station).unwrap().units[0];
                let trip = unit.trip.as_mut().unwrap();
                trip.scene.departure.lane = crate::map::LaneID::default();
                (unit.truck, trip.incident)
            };
            let reload = |sim: &Simulation| {
                Simulation::decode_snapshot(&Bincode::encode(sim).unwrap())
                    .unwrap_or_else(|e| panic!("{phase:?}: {e:?}"))
            };
            let mut live = reload(&test.g);
            {
                let fleet = live.read::<FireFleet>();
                let trip = fleet.stations[&station].units[0].trip.as_ref().unwrap();
                assert!(trip.failed && !trip.scene_reserved, "{phase:?}");
                assert!(!fleet.assignments.contains_key(&incident));
                assert!(!fleet.outbound.contains_key(&truck));
                assert!(!live
                    .map()
                    .service_frontage_keys()
                    .any(|key| key.1 == target));
            }
            let mut resumed = reload(&live);
            assert_eq!(live.hashes(), resumed.hashes(), "{phase:?}");
            for sim in [&live, &resumed] {
                crate::souls::events::remove_incident(sim, target);
            }
            let mut left = Simulation::schedule();
            let mut right = Simulation::schedule();
            for _ in 0..28_000 {
                live.tick(&mut left, []);
                resumed.tick(&mut right, []);
                if service_station(&live, station).unwrap().phase.is_none() {
                    break;
                }
            }
            assert_eq!(
                service_station(&live, station).unwrap().recovered,
                1,
                "{phase:?}"
            );
            assert_eq!(live.hashes(), resumed.hashes(), "{phase:?}");
        }
    }

    #[test]
    fn p9b_fix_dropped_crew_can_save_before_the_next_wake() {
        for cut in [ServiceTripPhase::Boarding, ServiceTripPhase::Merging, ServiceTripPhase::Working] {
            let (mut test, station, _, crew) = staffed_fire_at_alarm();
            for _ in 0..10_000 {
                if service_station(&test.g, station).unwrap().phase == Some(cut) {
                    break;
                }
                test.tick_fast();
            }
            assert_eq!(service_station(&test.g, station).unwrap().phase, Some(cut));
            test.g.read::<crate::ParCommandBuffer<crate::HumanEnt>>().kill(crew[0]);
            crate::utils::scheduler::drain_commands(&mut test.g);
            let bytes = Bincode::encode(&test.g).unwrap();
            let mut restored = Simulation::decode_snapshot(&bytes).unwrap();
            assert!(!restored.read::<FireFleet>().deployed(crew[0]));
            assert!(restored.read::<FireFleet>().stations[&station].units[0].trip.as_ref().unwrap().failed);
            let mut schedule = Simulation::schedule();
            for _ in 0..16 {
                test.tick_fast();
                restored.tick(&mut schedule, []);
            }
            assert_eq!(restored.hashes(), test.g.hashes(), "{cut:?}");
        }
    }

    fn reach_phase(test: &mut crate::tests::TestCtx, station: BuildingID, phase: ServiceTripPhase) {
        for _ in 0..28_000 {
            if service_station(&test.g, station).unwrap().phase == Some(phase) {
                return;
            }
            test.tick_fast();
        }
        panic!("never reached {phase:?}");
    }

    #[test]
    fn fire_fix_blackout_and_blocked_departure_resume_after_reload() {
        let (mut test, station) = fire_station_on_parking_loop();
        let road = test.g.map().get(station).unwrap().connected_road.unwrap();
        let homes = [185.0, 255.0].map(|x| test.build_house_near(vec2(x, 435.0)));
        staff_dispatch_station(&mut test, station, homes);
        let target = add_dispatch_home(&test, road, vec2(121.0, 129.0));
        test.g
            .apply_commands([&crate::world_command::WorldCommand::SetGameTime(
                GameTime::new(Tick(16 * TICKS_PER_HOUR + 1)),
            )]);
        assert!(crate::souls::events::offer_fixture_fire(&test.g, target));
        test.tick_fast();
        assert_eq!(
            fire_response_blocker(&test.g, target),
            Some(FireResponseBlocker::Power)
        );
        let reload =
            |sim: &Simulation| Simulation::decode_snapshot(&Bincode::encode(sim).unwrap()).unwrap();
        let mut resumed = reload(&test.g);
        let mut schedule = Simulation::schedule();
        let apron = commissioned_apron(&test.g, station).unwrap();
        let mut blockers = Vec::new();
        for sim in [&mut test.g, &mut resumed] {
            add_dispatch_generator(sim, road, vec2(365.0, 132.0));
            let (world, resources) = sim.world_res();
            crate::map_dynamic::refresh_electricity_flow_system(world, resources);
            staffing_changed(sim, station);
            blockers.push(
                crate::transportation::spawn_driving_vehicle(
                    sim,
                    VehicleKind::Car,
                    Transform::new_dir(apron.departure_sweep[16], apron.bay.dir),
                )
                .unwrap(),
            );
        }
        assert_eq!(blockers[0], blockers[1]);
        let waiting = |sim: &Simulation| {
            let fleet = sim.read::<FireFleet>();
            fleet.stations[&station].units[0]
                .trip
                .as_ref()
                .is_some_and(|trip| {
                    trip.phase == ServiceTripPhase::Boarding
                        && trip.retry_at.0 > elapsed_tick(sim).0 + 1
                })
        };
        for _ in 0..2_000 {
            test.tick_fast();
            resumed.tick(&mut schedule, []);
            if waiting(&test.g) {
                break;
            }
        }
        assert!(waiting(&test.g) && waiting(&resumed));
        assert_eq!(test.g.hashes(), resumed.hashes());
        resumed = reload(&resumed);
        for sim in [&mut test.g, &mut resumed] {
            sim.read::<crate::ParCommandBuffer<crate::VehicleEnt>>()
                .kill(blockers[0]);
            crate::utils::scheduler::drain_commands(sim);
        }
        for _ in 0..10 {
            test.tick_fast();
            resumed.tick(&mut schedule, []);
        }
        assert_eq!(
            service_station(&test.g, station).unwrap().phase,
            Some(ServiceTripPhase::Merging)
        );
        assert_eq!(test.g.hashes(), resumed.hashes());
    }

    #[test]
    fn fire_fix_turnback_during_merge_reopens_with_pending_route() {
        use ServiceTripPhase::*;

        let (mut test, station, target, crew) = dense_street_fire();
        // Side streets make the loop home take more than one recovery slice.
        for (x, end) in [(70.0, 15.0), (420.0, 480.0)] {
            for y in [145.0, 195.0, 245.0, 295.0, 345.0] {
                test.build_roads(&[vec3(x, y, 0.0), vec3(end, y, 0.0)]);
            }
        }
        reach_phase(&mut test, station, Merging);
        crate::souls::events::remove_incident(&test.g, target);
        let truck = service_station(&test.g, station).unwrap().truck;
        for _ in 0..2_000 {
            test.tick_fast();
            if test
                .g
                .read::<FireFleet>()
                .routes
                .recoveries
                .contains_key(&truck)
            {
                break;
            }
        }
        assert!(test
            .g
            .read::<FireFleet>()
            .routes
            .recoveries
            .contains_key(&truck));
        let mut resumed = Simulation::decode_snapshot(&Bincode::encode(&test.g).unwrap()).unwrap();
        assert_eq!(test.g.hashes(), resumed.hashes());
        for sim in [&test.g, &resumed] {
            let fleet = sim.read::<FireFleet>();
            let trip = fleet.stations[&station].units[0].trip.as_ref().unwrap();
            assert_eq!(trip.phase, Merging);
            assert!(trip.scene_reserved && !trip.failed);
            assert_eq!(trip.crew, [Some(crew[0]), Some(crew[1])]);
        }
        let mut schedule = Simulation::schedule();
        let mut docking = false;
        for _ in 0..28_000 {
            test.tick_fast();
            resumed.tick(&mut schedule, []);
            let phase = service_station(&test.g, station).unwrap().phase;
            docking |= phase == Some(Docking);
            if phase.is_none() {
                break;
            }
        }
        let view = service_station(&test.g, station).unwrap();
        assert!(docking);
        assert_eq!((view.returned, view.recovered), (1, 0));
        assert_eq!(test.g.hashes(), resumed.hashes());
    }

    #[test]
    fn fire_failed_merge_frees_the_scene_curb_while_the_way_home_is_pending() {
        use ServiceTripPhase::*;

        let (mut test, station, target, crew) = dense_street_fire();
        // Side streets make the loop home take more than one recovery slice.
        for (x, end) in [(70.0, 15.0), (420.0, 480.0)] {
            for y in [145.0, 195.0, 245.0, 295.0, 345.0] {
                test.build_roads(&[vec3(x, y, 0.0), vec3(end, y, 0.0)]);
            }
        }
        let curb_held = |sim: &Simulation| {
            let held = sim.map().service_frontage_keys().any(|key| key.1 == target);
            held
        };
        reach_phase(&mut test, station, Merging);
        assert!(curb_held(&test.g), "control: the engine reserved the curb");
        test.g
            .read::<crate::ParCommandBuffer<crate::HumanEnt>>()
            .kill(crew[0]);
        crate::utils::scheduler::drain_commands(&mut test.g);
        let truck = service_station(&test.g, station).unwrap().truck;
        let pending = |sim: &Simulation| {
            sim.read::<FireFleet>()
                .routes
                .recoveries
                .contains_key(&truck)
        };
        for _ in 0..2_000 {
            if pending(&test.g) {
                break;
            }
            test.tick_fast();
        }
        assert!(pending(&test.g));
        let mut resumed = Simulation::decode_snapshot(&Bincode::encode(&test.g).unwrap()).unwrap();
        assert_eq!(test.g.hashes(), resumed.hashes());
        for sim in [&test.g, &resumed] {
            let fleet = sim.read::<FireFleet>();
            let trip = fleet.stations[&station].units[0].trip.as_ref().unwrap();
            assert_eq!(trip.phase, Merging);
            assert!(trip.failed);
            assert!(!trip.scene_reserved, "a failed engine kept its scene");
            assert!(!curb_held(sim), "a failed engine kept the curb");
        }
        let mut schedule = Simulation::schedule();
        for _ in 0..28_000 {
            test.tick_fast();
            resumed.tick(&mut schedule, []);
            if service_station(&test.g, station).unwrap().phase != Some(Merging) {
                break;
            }
        }
        assert_ne!(
            service_station(&test.g, station).unwrap().phase,
            Some(Merging)
        );
        assert_eq!(test.g.hashes(), resumed.hashes());
    }

    #[test]
    fn fire2_aborted_parking_releases_sweep_before_docking() {
        use crate::souls::events::{offer_fixture_fire, remove_incident};

        let (mut test, station, target, crew) = dense_street_fire();
        reach_phase(&mut test, station, ServiceTripPhase::Parking);
        let truck = test.g.read::<FireFleet>().stations[&station].units[0].truck;
        let claimed = |sim: &Simulation| {
            sim.read::<ClaimRegistry>()
                .read()
                .unwrap()
                .sweeps()
                .any(|(id, _)| id == truck)
        };
        assert!(claimed(&test.g));
        test.g
            .read::<crate::ParCommandBuffer<crate::HumanEnt>>()
            .kill(crew[0]);
        crate::utils::scheduler::drain_commands(&mut test.g);
        remove_incident(&test.g, target);
        reach_phase(&mut test, station, ServiceTripPhase::Returning);
        let home = test.build_house_near(vec2(330.0, 435.0));
        let replacement = seat_worker(&mut test, station, home);
        let Some(crate::SoulID::GoodsCompany(company)) =
            test.g.read::<BuildingInfos>().owner(station)
        else {
            panic!("missing station company");
        };
        test.g.world.companies[company].workers.0 = vec![crew[1], replacement];
        crate::tests::reseat(&test.g);
        staffing_changed(&test.g, station);
        let mut resumed = Simulation::decode_snapshot(&Bincode::encode(&test.g).unwrap()).unwrap();
        assert!(!claimed(&resumed));
        assert_eq!(claimed(&test.g), claimed(&resumed));

        let mut schedule = Simulation::schedule();
        let mut docking = false;
        for _ in 0..28_000 {
            test.tick_fast();
            resumed.tick(&mut schedule, []);
            let phase = service_station(&test.g, station).unwrap().phase;
            docking |= phase == Some(ServiceTripPhase::Docking);
            if phase.is_none() {
                break;
            }
        }
        assert!(docking);
        assert_eq!(test.g.read::<FireFleet>().stations[&station].recovered, 1);
        assert_eq!(test.g.hashes(), resumed.hashes());
        assert!(offer_fixture_fire(&test.g, target));
        assert!(offer_fixture_fire(&resumed, target));
        for _ in 0..2_000 {
            test.tick_fast();
            resumed.tick(&mut schedule, []);
            if service_station(&test.g, station).unwrap().phase.is_some() {
                break;
            }
        }
        assert_eq!(
            service_station(&test.g, station).unwrap().phase,
            Some(ServiceTripPhase::Boarding)
        );
        assert_eq!(test.g.hashes(), resumed.hashes());
    }

    #[test]
    fn int_c5_edit_recovery_releases_the_active_sweep_before_reload() {
        let (mut test, station, target, _) = staffed_fire_at_alarm();
        for _ in 0..10_000 {
            if service_station(&test.g, station).unwrap().phase == Some(ServiceTripPhase::Merging) {
                break;
            }
            test.tick_fast();
        }
        assert_eq!(
            service_station(&test.g, station).unwrap().phase,
            Some(ServiceTripPhase::Merging)
        );
        let truck = test.g.read::<FireFleet>().stations[&station].units[0].truck;
        let claimed = |sim: &Simulation| {
            sim.read::<ClaimRegistry>()
                .read()
                .unwrap()
                .sweeps()
                .any(|(id, _)| id == truck)
        };
        assert!(claimed(&test.g));
        assert!(recover_edited_truck(&mut test.g, truck));
        let snapshot = Bincode::encode(&test.g).unwrap();
        let mut reloaded = Simulation::decode_snapshot(&snapshot).unwrap();
        assert!(!claimed(&reloaded));
        assert_eq!(claimed(&test.g), claimed(&reloaded));

        let fire = fire_incident(&test.g, target).unwrap();
        let mut schedule = Simulation::schedule();
        for _ in 0..2_000 {
            test.tick_fast();
            reloaded.tick(&mut schedule, []);
            if reloaded
                .read::<FireFleet>()
                .assignments
                .contains_key(&fire.id)
            {
                break;
            }
        }
        for sim in [&test.g, &reloaded] {
            assert!(sim.read::<FireFleet>().assignments.contains_key(&fire.id));
        }
        assert_eq!(test.g.hashes(), reloaded.hashes());
    }

    #[test]
    fn p9b_fix_boarding_restore_leaves_the_departure_sweep_available() {
        let (mut test, station, _, _) = staffed_fire_at_alarm();
        test.tick_fast();
        assert_eq!(service_station(&test.g, station).unwrap().phase, Some(ServiceTripPhase::Boarding));
        let snapshot = Bincode::encode(&test.g).unwrap();
        for city in [&test.g, &Simulation::decode_snapshot(&snapshot).unwrap()] {
            let registry = city.read::<ClaimRegistry>();
            assert_eq!(registry.read().unwrap().sweeps().count(), 0);
        }
    }

    #[test]
    fn p9b_fix_restore_rejects_duplicate_station_and_scene_frontage() {
        let (mut test, station, _, _) = staffed_fire_at_alarm();
        test.tick_fast();
        {
            let mut fleet = test.g.write::<FireFleet>();
            let record = fleet.stations.get_mut(&station).unwrap();
            let apron = record.units[0].apron.clone();
            let trip = record.units[0].trip.as_mut().unwrap();
            trip.site = station;
            trip.scene = apron;
            trip.scene.parking_displacements.clear();
            trip.outbound = None;
            trip.inbound = None;
            trip.graph = None;
        }
        let bytes = Bincode::encode(&test.g).unwrap();
        let error = Simulation::decode_snapshot(&bytes).err().expect("invalid frontage loaded");
        assert!(
            matches!(&error, crate::SaveLoadError::Corrupt { reason, .. } if reason.contains("overlapping service frontages")),
            "{error:?}"
        );
    }

    #[test]
    fn p9b_fix_stale_legacy_alarm_is_discarded() {
        let (test, _, target, _) = staffed_fire_at_alarm();
        let now = elapsed_tick(&test.g);
        test.g.write::<FireFleet>().enqueue(
            (now, target, 999),
            Alarm {
                due: now,
                blocker: Some(FireResponseBlocker::Staffing),
            },
        );
        let bytes = Bincode::encode(&test.g).unwrap();
        let restored = Simulation::decode_snapshot(&bytes).unwrap();
        assert!(restored.read::<FireFleet>().alarms.is_empty());
    }

    fn station_trailer<'a>(sim: &Simulation, mut data: &'a [u8]) -> &'a [u8] {
        let limits = DecodeLimits {
            buildings: sim.map().buildings().len(),
            ..DecodeLimits::default()
        };
        limits.scope(|| {
            let _: FireFleet = Bincode::decode_bounded_prefix(&mut data).unwrap();
            let _: RouteWork = Bincode::decode_bounded_prefix(&mut data).unwrap();
        });
        data
    }

    fn legacy_dispatch_snapshot(
        sim: &Simulation,
        key: AlarmKey,
        alarm: Alarm,
        search: DispatchSearch,
    ) -> Vec<u8> {
        let mut snapshot: crate::SimulationDeser =
            Bincode::decode(&Bincode::encode(sim).unwrap()).unwrap();
        assert_eq!(snapshot._header.version, crate::VERSION);
        let fleet = sim.read::<FireFleet>();
        let mut wire = Bincode::encode(&(
            &fleet.stations,
            &fleet.history,
            BTreeMap::from([(key, alarm)]),
            fleet.dispatch_at,
            fleet.roster_at,
        ))
        .unwrap();
        Bincode::encode_writer(
            &(
                &fleet.routes.current,
                BTreeMap::from([(key, search)]),
                &fleet.routes.recoveries,
            ),
            &mut wire,
        )
        .unwrap();
        // Preserve the actual station and patrol extension while replacing only the searches.
        wire.extend_from_slice(station_trailer(sim, &snapshot.res["fire_fleet"]));
        snapshot.res.insert("fire_fleet".into(), wire);
        Bincode::encode(&crate::SimulationSer {
            header: snapshot._header,
            world: &snapshot.world,
            res: snapshot.res,
        })
        .unwrap()
    }

    fn one_bay_fire_station(
        name: &str,
        terrain_chunks: u16,
    ) -> Option<(crate::tests::TestCtx, BuildingID)> {
        if !crate::tests::in_prototype_fixture_process(module_path!(), name) {
            return None;
        }
        let context = crate::tests::TestCtx::new_fast();
        load_legacy_fire_prototypes();
        Some(fire_station_on_parking_loop_with(context, terrain_chunks))
    }

    #[test]
    fn p9b_fix3_legacy_live_search_survives_candidate_clearance() {
        use crate::souls::demolition::{demolition_quote, demolition_update};
        use crate::souls::events::events_update;
        use crate::world_command::WorldCommand;
        use prototypes::{GameTime, TICKS_PER_MINUTE};

        let Some((test, station)) =
            one_bay_fire_station("p9b_fix3_legacy_live_search_survives_candidate_clearance", 1)
        else {
            return;
        };
        let (mut test, station, target, _) = staff_fire_for_alarm(test, station);
        events_update(&mut test.g);
        let road = test.g.map().get(station).unwrap().connected_road.unwrap();
        test.g
            .apply_commands([&WorldCommand::MapBuildSpecialBuilding {
                pos: OBB::new(vec2(331.0, 127.0), Vec2::Y, 20.0, 20.0),
                kind: BuildingKind::GoodsCompany(prototypes::GoodsCompanyID::new("fire-station")),
                gen: BuildingGen::NoWalkway {
                    door_pos: vec2(0.0, -9.0),
                },
                zone: None,
                connected_road: Some(road),
            }]);
        let cleared = *test.g.read::<FireFleet>().road_stations[&road]
            .iter()
            .find(|&&site| site != station)
            .unwrap();
        let quote = demolition_quote(&test.g, cleared).unwrap().quote;
        test.g.apply_commands([&WorldCommand::MapStartDemolition {
            site: cleared,
            quote,
        }]);
        test.g.write::<GameTime>().tick.0 += u64::from(quote.minutes) * TICKS_PER_MINUTE;

        let fire = fire_incident(&test.g, target).unwrap();
        let key = (fire.alarm_tick, target, fire.id);
        let door = test.g.map().get(target).unwrap().door_pos;
        let scene =
            check_scene_apron(&test.g, Some(road), door, &mut AccessBudget(APRON_WORK)).unwrap();
        let mut search = DispatchSearch {
            scene,
            stations: vec![cleared, station],
            search: None,
            outgoing: None,
            best: None,
        };
        assert_eq!(
            search.advance_candidate(
                &test.g.map(),
                station,
                &test.g.read::<FireFleet>().stations[&station],
                &mut AccessBudget(1),
                &mut Vec::new(),
            ),
            Err(AccessError::WorkLimit)
        );
        let due = elapsed_tick(&test.g);
        let alarm = Alarm {
            due,
            blocker: Some(FireResponseBlocker::Route(AccessError::WorkLimit)),
        };
        let revision = access_revision(&test.g.map());
        demolition_update(&mut test.g);
        assert!(test.g.map().get(cleared).is_none());
        assert!(!test.g.read::<FireFleet>().stations.contains_key(&cleared));
        assert_eq!(access_revision(&test.g.map()), revision);
        // Stock v0.14.1 retained this in-flight search over the clearance.
        let bytes = legacy_dispatch_snapshot(&test.g, key, alarm, search);
        let mut restored = Simulation::decode_snapshot(&bytes).unwrap();
        {
            let fleet = restored.read::<FireFleet>();
            assert_eq!(fleet.alarms[&key].due, due);
            assert_eq!(fleet.routes.dispatch[&key].stations, [station]);
            assert!(fleet.routes.dispatch[&key].search.is_some());
        }
        let (world, resources) = restored.world_res();
        crate::map_dynamic::refresh_electricity_flow_system(world, resources);
        dispatch_fire(&mut restored);
        assert_eq!(restored.read::<FireFleet>().assignments[&fire.id], (station, 0));
    }

    #[test]
    fn p9b_fix3_legacy_stale_search_loads_with_no_surviving_buildings() {
        use crate::souls::events::force_ignite;

        let (mut test, station) = fire_station_on_parking_loop();
        let road = test.g.map().get(station).unwrap().connected_road.unwrap();
        let target = test
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(121.0, 129.0), Vec2::Y, 20.0, 20.0),
                BuildingKind::House,
                BuildingGen::NoWalkway {
                    door_pos: vec2(0.0, -9.0),
                },
                None,
                Some(road),
            )
            .unwrap();
        force_ignite(&mut test.g, target);
        let fire = fire_incident(&test.g, target).unwrap();
        let key = (fire.alarm_tick, target, fire.id);
        let door = test.g.map().get(target).unwrap().door_pos;
        let scene =
            check_scene_apron(&test.g, Some(road), door, &mut AccessBudget(APRON_WORK)).unwrap();
        let search = DispatchSearch {
            scene,
            stations: vec![station],
            search: None,
            outgoing: None,
            best: None,
        };
        test.remove_fixture_building(target);
        test.remove_fixture_building(station);
        assert!(test.g.map().buildings().is_empty());
        assert!(fire_incident(&test.g, target).is_none());
        let alarm = Alarm {
            due: fire.alarm_tick,
            blocker: Some(FireResponseBlocker::Route(AccessError::WorkLimit)),
        };
        let bytes = legacy_dispatch_snapshot(&test.g, key, alarm, search);
        let restored = Simulation::decode_snapshot(&bytes).unwrap();
        let fleet = restored.read::<FireFleet>();
        assert!(fleet.alarms.is_empty());
        assert!(fleet.routes.dispatch.is_empty());
    }

    #[test]
    fn p9b_fix3_decode_rejects_duplicate_ranked_cursors() {
        let (mut test, station, target, _) = staffed_fire_at_alarm();
        crate::souls::events::events_update(&mut test.g);
        let fire = fire_incident(&test.g, target).unwrap();
        let key = (fire.alarm_tick, target, fire.id);
        let mut snapshot: crate::SimulationDeser =
            Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap();
        let prefix = Bincode::encode(&FireMaintenance::default()).unwrap();
        let valid_rank = (1.0_f32, station);
        let mut maintenance = prefix.clone();
        Bincode::encode_writer(&BTreeMap::from([(key, valid_rank)]), &mut maintenance).unwrap();
        snapshot.res.insert("fire_maintenance".into(), maintenance);
        let restored = Simulation::decode_snapshot(
            &Bincode::encode(&(&snapshot._header, &snapshot.world, &snapshot.res)).unwrap(),
        )
        .unwrap();
        assert_eq!(
            restored.read::<FireFleet>().station_scan_rank[&key],
            valid_rank
        );

        let mut maintenance = prefix;
        // A map's count is followed by alternating keys and values.
        Bincode::encode_writer(
            &(2_u64, key, (-1.0_f32, station), key, valid_rank),
            &mut maintenance,
        )
        .unwrap();
        snapshot.res.insert("fire_maintenance".into(), maintenance);
        let bytes = Bincode::encode(&(&snapshot._header, &snapshot.world, &snapshot.res)).unwrap();
        assert!(matches!(
            Simulation::decode_snapshot(&bytes),
            Err(crate::SaveLoadError::Corrupt { reason, .. })
                if reason.contains("invalid fire fleet map")
        ));
    }

    #[test]
    fn p9b_fix2_legacy_bulldoze_leaves_more_records_than_buildings() {
        use crate::souls::events::force_ignite;

        let Some((mut test, station)) =
            one_bay_fire_station("p9b_fix2_legacy_bulldoze_leaves_more_records_than_buildings", 1)
        else {
            return;
        };
        let (road, scene) = {
            let map = test.g.map();
            let road = map.get(station).unwrap().connected_road.unwrap();
            let scene = commissioned_apron(&test.g, station).unwrap();
            (road, scene)
        };
        let mut alarms = BTreeMap::new();
        let mut searches = BTreeMap::new();
        for x in [125.0, 330.0] {
            let target = test
                .g
                .map_mut()
                .build_special_building(
                    &OBB::new(vec2(x, 129.0), Vec2::Y, 20.0, 20.0),
                    BuildingKind::House,
                    BuildingGen::NoWalkway {
                        door_pos: vec2(0.0, -9.0),
                    },
                    None,
                    Some(road),
                )
                .unwrap();
            force_ignite(&mut test.g, target);
            let fire = fire_incident(&test.g, target).unwrap();
            let key = (fire.alarm_tick, target, fire.id);
            alarms.insert(
                key,
                Alarm {
                    due: fire.alarm_tick,
                    blocker: None,
                },
            );
            searches.insert(
                key,
                DispatchSearch {
                    scene: scene.clone(),
                    stations: vec![station],
                    search: None,
                    outgoing: None,
                    best: None,
                },
            );
            test.remove_fixture_building(target);
            assert!(test.g.map().get(target).is_none());
            assert!(fire_incident(&test.g, target).is_none());
        }
        assert_eq!(test.g.map().buildings().len(), 1);
        assert!(alarms.len() > test.g.map().buildings().len());
        let mut snapshot: crate::SimulationDeser =
            Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap();
        assert_eq!(snapshot._header.version, crate::VERSION);
        // The v0.14.1 dispatcher only removed these records on its next poll.
        let fleet = test.g.read::<FireFleet>();
        let mut wire = Bincode::encode(&(
            &fleet.stations,
            &fleet.history,
            &alarms,
            fleet.dispatch_at,
            fleet.roster_at,
        ))
        .unwrap();
        Bincode::encode_writer(
            &(&fleet.routes.current, &searches, &fleet.routes.recoveries),
            &mut wire,
        )
        .unwrap();
        // Preserve the actual station and patrol extension while replacing only the searches.
        wire.extend_from_slice(station_trailer(&test.g, &snapshot.res["fire_fleet"]));
        snapshot.res.insert("fire_fleet".into(), wire);
        let wire = Bincode::encode(&crate::SimulationSer {
            header: snapshot._header,
            world: &snapshot.world,
            res: snapshot.res,
        })
        .unwrap();
        let restored = Simulation::decode_snapshot(&wire).unwrap();
        let fleet = restored.read::<FireFleet>();
        assert!(fleet.alarms.is_empty());
        assert!(fleet.routes.dispatch.is_empty());
        assert_eq!(fleet.station_ids().collect::<Vec<_>>(), [station]);
    }

    #[test]
    fn p9b_fix2_dispatch_reaches_the_seventeenth_station_after_reload() {
        use crate::souls::events::{force_ignite, remove_incident};
        use crate::world_command::WorldCommand;
        use slotmapd::Key;

        // The isolated grid spaces one bay per station so the route search
        // visits sixteen staffed but unreachable stations before the last one.
        let Some((test, station)) =
            one_bay_fire_station("p9b_fix2_dispatch_reaches_the_seventeenth_station_after_reload", 4)
        else {
            return;
        };
        let (mut test, reachable, original_target, _) = staff_fire_for_alarm(test, station);
        remove_incident(&test.g, original_target);
        let road = |test: &crate::tests::TestCtx, y| {
            test.g
                .map()
                .roads()
                .values()
                .find(|road| road.points().first().y == y && road.points().last().y == y)
                .unwrap()
                .id
        };
        let scene_road = road(&test, 410.0);
        let target = test
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(365.0, 377.0), -Vec2::Y, 20.0, 20.0),
                BuildingKind::House,
                BuildingGen::NoWalkway {
                    door_pos: vec2(0.0, -9.0),
                },
                None,
                Some(scene_road),
            )
            .unwrap();
        test.build_roads(&[
            vec3(113.0, 500.0, 0.0),
            vec3(700.0, 500.0, 0.0),
            vec3(700.0, 625.0, 0.0),
            vec3(113.0, 625.0, 0.0),
            vec3(113.0, 500.0, 0.0),
        ]);
        let isolated_roads = [road(&test, 500.0), road(&test, 625.0)];
        for (power_road, center) in [
            (isolated_roads[0], vec2(635.0, 464.0)),
            (isolated_roads[1], vec2(635.0, 660.0)),
            (isolated_roads[1], vec2(125.0, 660.0)),
        ] {
            add_dispatch_generator(&mut test.g, power_road, center);
        }
        let kind = prototypes::GoodsCompanyID::new("fire-station");
        for index in 0..STATION_CANDIDATES {
            let side = index / 8;
            let x = 155.0 + (index % 8) as f32 * 60.0;
            let (y, inward) = [(532.0, Vec2::Y), (593.0, -Vec2::Y)][side];
            let isolated_road = isolated_roads[side];
            test.g
                .apply_commands([&WorldCommand::MapBuildSpecialBuilding {
                    pos: OBB::new(vec2(x, y), inward, 20.0, 20.0),
                    kind: BuildingKind::GoodsCompany(kind),
                    gen: BuildingGen::NoWalkway {
                        door_pos: vec2(0.0, -9.0),
                    },
                    zone: None,
                    connected_road: Some(isolated_road),
                }]);
            assert_eq!(
                test.g.read::<FireFleet>().stations.len(),
                index + 2,
                "{:?}",
                test.g.read::<crate::world_command::CommandOutcomes>().last
            );
            let station = test.g.read::<FireFleet>().road_stations[&isolated_road]
                .iter()
                .copied()
                .max_by_key(|id| id.data().as_ffi())
                .unwrap();
            // The crew lives on the station's own road: a worker must have a way to the station.
            let home = add_dispatch_home(&test, isolated_road, vec2(x + 30.0, y));
            staff_dispatch_station(&mut test, station, [home; 2]);
        }
        force_ignite(&mut test.g, target);
        let (world, resources) = test.g.world_res();
        crate::map_dynamic::refresh_electricity_flow_system(world, resources);
        update_rosters(&mut test.g, Tick(0));
        {
            let fleet = test.g.read::<FireFleet>();
            let map = test.g.map();
            let door = map.get(target).unwrap().door_pos;
            let mut candidates: Vec<_> = fleet
                .stations
                .iter()
                .filter(|&(&id, station)| dispatch_crew(&test.g, &fleet, id, station).is_ok())
                .map(|(&id, station)| (OrderedFloat(station.units[0].apron.door.distance2(door)), id))
                .collect();
            candidates.sort_unstable();
            assert_eq!(candidates.len(), STATION_CANDIDATES + 1);
            assert_eq!(candidates.last().unwrap().1, reachable);
            assert!(candidates.iter().all(|&(distance, id)| {
                distance.0 <= f32::from(fleet.station_ranges[&id]).powi(2)
            }));
            let scene = check_scene_apron(
                &test.g,
                Some(scene_road),
                door,
                &mut AccessBudget(APRON_WORK),
            )
            .unwrap();
            for &(_, station) in &candidates {
                let apron = &fleet.stations[&station].units[0].apron;
                let mut budget = AccessBudget(DISPATCH_ROUTE_WORK);
                let outbound =
                    DriveSearch::new(apron.departure, scene.arrival).advance(&map, &mut budget);
                assert_eq!(
                    outbound.is_ok(),
                    station == reachable,
                    "outbound from {station:?}"
                );
                if station == reachable {
                    DriveSearch::new(scene.departure, apron.arrival)
                        .advance(&map, &mut budget)
                        .unwrap();
                }
            }
        }
        let no_loop = Some(FireResponseBlocker::Route(AccessError::NoReturnLoop));
        for _ in 0..STATION_CANDIDATES {
            test.tick_fast();
            if fire_response_blocker(&test.g, target) == no_loop {
                break;
            }
        }
        assert_eq!(fire_response_blocker(&test.g, target), no_loop);
        let bytes = Bincode::encode(&test.g).unwrap();
        let mut reloaded = Simulation::decode_snapshot(&bytes).unwrap();
        let mut schedule = Simulation::schedule();
        for _ in 0..=2 * RETRY_TICKS {
            test.tick_fast();
            reloaded.tick(&mut schedule, []);
            if service_station(&test.g, reachable).unwrap().phase.is_some() {
                break;
            }
        }
        assert_eq!(
            service_station(&test.g, reachable).unwrap().phase,
            Some(ServiceTripPhase::Boarding),
            "remaining blocker: {:?}",
            fire_response_blocker(&test.g, target)
        );
        assert_eq!(test.g.hashes(), reloaded.hashes());
    }

    #[test]
    fn p9b_fix_invalidation_rekeys_due_continuations() {
        let mut fleet = FireFleet::default();
        let (test, site) = fire_station_on_parking_loop();
        let scene = commissioned_apron(&test.g, site).unwrap();
        let now = Tick(10);
        let key = (now, site, 1);
        fleet.routes.dispatch.insert(
            key,
            DispatchSearch {
                scene,
                stations: vec![site],
                search: None,
                outgoing: None,
                best: None,
            },
        );
        fleet.enqueue(
            key,
            Alarm {
                due: now,
                blocker: Some(FireResponseBlocker::Route(AccessError::WorkLimit)),
            },
        );
        fleet.invalidate_routes();
        assert_eq!(fleet.pop_due(0, now), None);
        assert_eq!(fleet.pop_due(2, now), Some(key));
    }

    #[test]
    fn p9b_fix2_saturated_invalidation_preserves_attempt_order_after_reload() {
        let mut test = geometry_burst(false);
        let now = elapsed_tick(&test.g);
        let scene = test
            .g
            .read::<FireFleet>()
            .stations
            .values()
            .next()
            .unwrap()
            .units[0]
            .apron
            .clone();
        let keys: Vec<_> = test.g.read::<FireFleet>().alarms.keys().copied().collect();
        let search = || DispatchSearch {
            scene: scene.clone(),
            stations: Vec::new(),
            search: None,
            outgoing: None,
            best: None,
        };
        let retry = Alarm {
            due: now,
            blocker: Some(FireResponseBlocker::Route(AccessError::WorkLimit)),
        };
        let revision = access_revision(&test.g.map());
        {
            let mut fleet = test.g.write::<FireFleet>();
            fleet.routes.graph = Some(revision);
            for &key in &keys[..16] {
                fleet.routes.dispatch.insert(key, search());
                fleet.enqueue(key, retry);
            }
        }
        test.build_roads(&[vec3(500.0, 500.0, 0.0), vec3(500.0, 650.0, 0.0)]);
        let edited = access_revision(&test.g.map());
        assert_ne!(revision, edited);
        {
            let mut fleet = test.g.write::<FireFleet>();
            fleet.sync_routes(edited);
            for &key in &keys[16..32] {
                fleet.routes.dispatch.insert(key, search());
                fleet.enqueue(key, retry);
            }
        }
        let bytes = Bincode::encode(&test.g).unwrap();
        let resumed = Simulation::decode_snapshot(&bytes).unwrap();
        let mut live = test.g.write::<FireFleet>();
        let mut restored = resumed.write::<FireFleet>();
        for batch in 0..8 {
            let attempts = live.take_due_attempts(now);
            assert_eq!(attempts, restored.take_due_attempts(now));
            let mut shares = [0; 3];
            for key in attempts {
                shares[live.alarm_class(key, live.alarms[&key])] += 1;
            }
            assert_eq!(shares, DISPATCH_SHARES, "batch {batch}");
        }
    }

    #[test]
    fn p9b_fix2_terminal_search_retires_a_large_graph_over_multiple_ticks() {
        use crate::map::{LanePatternBuilder, MapProject, ProjectKind};

        let (mut test, station, target, _) = crate::tests::p9_fire::staffed_fire_at_alarm_in(4);
        let segments = CLEANUP_WORK_PER_TICK + 2;
        let departure = {
            let mut map = test.g.map_mut();
            let pattern = LanePatternBuilder::default().parking(false).build();
            let point = |index: usize| {
                let row = index / 14;
                let column = if row % 2 == 0 {
                    index % 14
                } else {
                    13 - index % 14
                };
                vec3(600.0 + 65.0 * column as f32, 100.0 + 65.0 * row as f32, 0.0)
            };
            let mut joint = ProjectKind::Ground;
            let mut roads = Vec::new();
            for index in 0..segments {
                let from = map
                    .resolve_connection_endpoint(MapProject {
                        pos: point(index),
                        kind: joint,
                    })
                    .unwrap();
                let to = map
                    .resolve_connection_endpoint(MapProject::ground(point(index + 1)))
                    .unwrap();
                let placed = map.connect_projects(from, to, None, &pattern);
                joint = ProjectKind::Intersection(placed.dst);
                roads.push(placed.road);
            }
            let road = map.get(roads[0]).unwrap();
            let (lane, _) = road
                .lanes_iter()
                .find(|&(id, kind)| {
                    kind == crate::map::LaneKind::Driving && map.get(id).unwrap().src == road.src
                })
                .unwrap();
            DirectedLaneAnchor { lane, offset_cm: 0 }
        };
        let (world, resources) = test.g.world_res();
        crate::map_dynamic::refresh_electricity_flow_system(world, resources);
        let now = elapsed_tick(&test.g);
        update_rosters(&mut test.g, now);
        test.g
            .write::<FireFleet>()
            .stations
            .get_mut(&station)
            .unwrap()
            .units[0]
            .apron
            .departure = departure;
        crate::souls::events::events_update(&mut test.g);
        let fire = fire_incident(&test.g, target).unwrap();
        let key = (fire.alarm_tick, target, fire.id);
        let mut attempts = 0;
        loop {
            attempts += 1;
            assert!(attempts <= segments, "finite road search");
            let blocker = prepare_trip(&test.g, key, &mut DispatchBudget::new()).unwrap_err();
            if blocker == FireResponseBlocker::Route(AccessError::WorkLimit) {
                continue;
            }
            assert_eq!(
                blocker,
                FireResponseBlocker::Route(AccessError::NoReturnLoop)
            );
            break;
        }
        let mut fleet = test.g.write::<FireFleet>();
        assert!(fleet.routes.dispatch.is_empty());
        assert_eq!(fleet.retired_searches.len(), 1);
        fleet.cleanup_routes();
        assert_eq!(fleet.dispatch_work.cleanup_units, CLEANUP_WORK_PER_TICK);
        assert_eq!(fleet.retired_searches.len(), 1);
        let mut cleanup_ticks = 1;
        while !fleet.retired_searches.is_empty() {
            cleanup_ticks += 1;
            assert!(cleanup_ticks <= segments, "finite cleanup");
            fleet.dispatch_work.cleanup_units = 0;
            fleet.cleanup_routes();
            assert!(fleet.dispatch_work.cleanup_units <= CLEANUP_WORK_PER_TICK);
        }
    }

    #[test]
    fn p9b_fix_road_removal_over_the_paused_apron_allowance_resumes() {
        let (mut test, _, _, _) = crate::tests::p9_fire::staffed_fire_at_alarm_in(8);
        add_station_circuits(&mut test, 17, 7);
        let roads: Vec<_> = test
            .g
            .read::<FireFleet>()
            .road_stations
            .keys()
            .copied()
            .collect();
        let commands: Vec<_> = roads
            .into_iter()
            .map(crate::world_command::WorldCommand::MapRemoveRoad)
            .collect();
        test.g.apply_commands(commands.iter());
        let fleet = test.g.read::<FireFleet>();
        assert_eq!(fleet.apron_meter.1, APRON_STEPS_PER_TICK);
        assert!(fleet.stations.values().any(|station| test
            .g
            .map()
            .get(station.units[0].apron.road)
            .is_none()));
        drop(fleet);

        let bytes = Bincode::encode(&test.g).unwrap();
        let mut restored = Simulation::decode_snapshot(&bytes).unwrap();
        reconcile_idle_aprons(&mut restored);
        assert_eq!(test.g.hashes(), restored.hashes());
        let mut schedule = Simulation::schedule();
        for _ in 0..4 {
            test.tick_fast();
            restored.tick(&mut schedule, []);
            assert_eq!(test.g.hashes(), restored.hashes());
        }
        assert!(restored.read::<FireFleet>().stations.is_empty());
    }

    #[test]
    fn p9b_fix_partial_dirty_roster_and_waiting_alarm_resume() {
        let (mut test, _, target, _) = crate::tests::p9_fire::staffed_fire_at_alarm_in(4);
        add_station_circuits(&mut test, 10, 4);
        crate::souls::events::events_update(&mut test.g);
        assert!(fire_incident(&test.g, target).is_some());
        let now = elapsed_tick(&test.g);
        update_rosters(&mut test.g, now);
        let bytes = Bincode::encode(&test.g).unwrap();
        let mut restored = Simulation::decode_snapshot(&bytes).unwrap();
        let expected = test.g.read::<FireFleet>().roster_dirty.clone();
        assert!(!expected.is_empty());
        assert_eq!(restored.read::<FireFleet>().roster_dirty, expected);
        let mut schedule = Simulation::schedule();
        for _ in 0..4 {
            test.tick_fast();
            restored.tick(&mut schedule, []);
            assert_eq!(test.g.hashes(), restored.hashes());
        }
        assert!(restored.read::<FireFleet>().roster_dirty.is_empty());
    }

    #[test]
    fn p9b_fix_scan_resumes_at_late_ready_station_in_dense_cells() {
        let (mut test, station, target, crew) = staffed_fire_at_alarm();
        let door = test.g.map().get(target).unwrap().door_pos;
        let apron = commissioned_apron(&test.g, station).unwrap();
        let (world, resources) = test.g.world_res();
        crate::map_dynamic::refresh_electricity_flow_system(world, resources);
        let now = elapsed_tick(&test.g);
        update_rosters(&mut test.g, now);
        // Stage a stocked grid with workers who are on shift at a different
        // station. A scan must still reach the sole serviceable truck.
        let range = station_range(&test.g.map(), station).unwrap();
        {
            let mut fleet = test.g.write::<FireFleet>();
            for raw in 1000..1000 + STATION_SCAN_WORK as u64 {
                let id = BuildingID::from(slotmapd::KeyData::from_ffi(raw));
                let mut apron = apron.clone();
                apron.door.x -= STATION_CELL_METRES;
                let mut roster = [None; 8];
                roster[0] = Some(crew[0]);
                roster[1] = Some(crew[1]);
                let truck = fleet.stations[&station].units[0].truck;
                fleet.stations.insert(
                    id,
                    Station {
                        units: vec![Unit {
                            apron,
                            truck,
                            trip: None,
                        }],
                        roster: roster.to_vec(),
                        overtime_ticks: 0,
                        returned: 0,
                        recovered: 0,
                        standby_credit: None,
                    },
                );
                fleet.station_ranges.insert(id, range);
                fleet.refresh_station_grid(id);
            }
        }
        let fleet = test.g.read::<FireFleet>();
        assert_eq!(test.g.map().get(target).unwrap().door_pos, door);
        let (first, cursor, rank) = fleet.station_grid.scan(
            &fleet,
            &test.g,
            door,
            None,
            None,
            &mut DispatchBudget::new(),
        );
        assert!(first.is_err());
        assert!(cursor.is_some());
        assert!(rank.is_none());
        let (second, tail, rank) = fleet.station_grid.scan(
            &fleet,
            &test.g,
            door,
            cursor,
            None,
            &mut DispatchBudget::new(),
        );
        let brute_force: Vec<_> = fleet
            .stations
            .iter()
            .filter_map(|(&id, record)| dispatch_crew(&test.g, &fleet, id, record).ok().map(|_| id))
            .collect();
        assert_eq!(second, Ok(brute_force));
        assert_eq!(tail, None);
        assert!(rank.is_none());
    }

    #[test]
    fn p9b_claims_rejects_overlapping_persisted_frontages() {
        let (mut test, first) = fire_station_on_parking_loop();
        let road = test.g.map().get(first).unwrap().connected_road;
        test.g.apply_commands([
            &crate::world_command::WorldCommand::MapBuildSpecialBuilding {
                pos: OBB::new(vec2(331.0, 127.0), Vec2::Y, 20.0, 20.0),
                kind: crate::map::BuildingKind::GoodsCompany(prototypes::GoodsCompanyID::new(
                    "fire-station",
                )),
                gen: BuildingGen::NoWalkway {
                    door_pos: vec2(0.0, -9.0),
                },
                zone: None,
                connected_road: road,
            },
        ]);
        {
            let mut fleet = test.g.write::<FireFleet>();
            assert_eq!(fleet.stations.len(), 2);
            let midpoint = fleet
                .stations
                .values()
                .map(|station| station.units[0].apron.bay.pos.xy())
                .reduce(|first, second| first.lerp(second, 0.5))
                .unwrap();
            let shared = geom::AABB::new_ll_ur(midpoint - Vec2::splat(1.0), midpoint + Vec2::splat(1.0));
            for station in fleet.stations.values_mut() {
                let bounds = station.units[0].apron.envelope.bbox().union(shared);
                let size = bounds.ur - bounds.ll;
                station.units[0].apron.envelope =
                    OBB::new(bounds.ll.lerp(bounds.ur, 0.5), Vec2::X, size.x, size.y);
            }
        }
        let bytes = Bincode::encode(&test.g).unwrap();
        let error = Simulation::decode_snapshot(&bytes).err().expect("invalid frontage loaded");
        assert!(
            matches!(&error, crate::SaveLoadError::Corrupt { reason, .. } if reason.contains("overlapping service frontages")),
            "{error:?}"
        );
    }

    #[test]
    fn p9b_claims_assignment_is_atomic_when_frontage_work_expires() {
        let (mut test, station, target, crew) = staffed_fire_at_alarm();
        crate::souls::events::events_update(&mut test.g);
        let crew: [HumanID; 2] = crew.try_into().unwrap();
        let map = test.g.map();
        let site = map.get(target).unwrap();
        let scene = check_scene_apron(
            &test.g,
            site.connected_road,
            site.door_pos,
            &mut AccessBudget(APRON_WORK),
        )
        .unwrap();
        drop(map);
        let (truck, apron) = {
            let fleet = test.g.read::<FireFleet>();
            let record = &fleet.stations[&station];
            (record.units[0].truck, record.units[0].apron.clone())
        };
        let incumbent = VehicleID::from(slotmapd::KeyData::from_ffi(10_000));
        let owner = ClaimOwner {
            fleet: ServiceKind::Garbage,
            ..response_owner(target, 0, 1)
        };
        let registry = test.g.read::<ClaimRegistry>();
        registry
            .write()
            .unwrap()
            .try_claim_all(
                &[(ClaimKey::Vehicle(incumbent), owner)],
                &[
                    GeoClaim::Sweep {
                        vehicle: incumbent,
                        claim: SweepClaim::new(apron.departure_sweep, None),
                    },
                    GeoClaim::Frontage {
                        owner,
                        shape: scene.envelope,
                        shared: false,
                    },
                ],
            )
            .unwrap();
        let before = test.g.hashes();
        let incident = fire_incident(&test.g, target).unwrap().id;
        assert_eq!(
            acquire_response(
                &test.g,
                (station, 0),
                truck,
                incident,
                crew,
                &scene,
                &mut AccessBudget(0)
            ),
            Err(FireResponseBlocker::SceneAccess(AccessError::WorkLimit)),
        );
        let claims = registry.read().unwrap();
        assert_eq!(
            claims.owner(ClaimKey::Vehicle(truck)),
            Some(&bay_owner(station, 0))
        );
        assert_eq!(claims.owner(ClaimKey::Vehicle(incumbent)), Some(&owner));
        assert!(crew.into_iter().all(|id| !claims.deployed(id)));
        assert!(scene
            .parking_displacements
            .iter()
            .all(|&spot| claims.owner(ClaimKey::Curb(spot)).is_none()));
        assert_eq!(test.g.hashes(), before);
        assert!(test.g.read::<FireFleet>().stations[&station].units[0].trip.is_none());
    }

    #[test]
    fn p9b_claims_retrofit_rejects_another_fleets_frontage_before_charging() {
        use crate::economy::Government;
        use crate::world_command::{CommandOutcomes, WorldCommand};

        let (mut test, original) = fire_station_on_parking_loop();
        let road = test.g.map().get(original).unwrap().connected_road.unwrap();
        let site = test
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(338.0, 127.0), Vec2::Y, 20.0, 20.0),
                BuildingKind::GoodsCompany(prototypes::GoodsCompanyID::new("fire-station")),
                BuildingGen::NoWalkway {
                    door_pos: vec2(0.0, -9.0),
                },
                None,
                Some(road),
            )
            .unwrap();
        let preview = preview_fire_apron(&test.g, site).unwrap();
        let quote = fire_apron_quote(&test.g, site).unwrap();
        let owner = ClaimOwner {
            fleet: ServiceKind::Health,
            ..bay_owner(site, 0)
        };
        test.g
            .read::<ClaimRegistry>()
            .write()
            .unwrap()
            .try_claim_all(&[], &apron_claims(&preview, owner))
            .unwrap();

        let balance = test.g.read::<Government>().money;
        let vehicles = test.g.world.vehicles.len();
        test.g
            .apply_commands([&WorldCommand::MapRetrofitFireApron { site, quote }]);
        assert_eq!(
            test.g.read::<CommandOutcomes>().last[0].1,
            Rejection::FireAccess(AccessError::OccupiedCurb)
        );
        assert_eq!(test.g.read::<Government>().money, balance);
        assert_eq!(test.g.world.vehicles.len(), vehicles);
        assert!(service_station(&test.g, site).is_none());
    }

    #[test]
    fn p9b_claims_dropped_truck_releases_the_trip_and_bay_in_the_drop_transaction() {
        for in_trip in [false, true] {
            let (mut test, station, _, crew) = staffed_fire_at_alarm();
            if in_trip {
                test.tick_fast();
            }
            let truck = service_station(&test.g, station).unwrap().truck;
            test.g.read::<crate::ParCommandBuffer<crate::VehicleEnt>>().kill(truck);
            crate::utils::scheduler::drain_commands(&mut test.g);

            assert!(service_station(&test.g, station).is_none());
            let registry = test.g.read::<ClaimRegistry>();
            let claims = registry.read().unwrap();
            assert!(!claims.owns_vehicle(truck));
            assert!(crew.into_iter().all(|id| !claims.deployed(id)));
            drop(claims);
            drop(registry);
            assert!(Simulation::decode_snapshot(&Bincode::encode(&test.g).unwrap()).is_ok());
        }
    }

    #[test]
    fn p9b_dispatch_commissions_beyond_128_stations() {
        let (mut test, station) = fire_station_on_parking_loop();
        let apron = commissioned_apron(&test.g, station).unwrap();
        // Isolate the admission cap here. Each synthetic record has its own identity.
        use slotmapd::Key;
        {
            let mut fleet = test.g.write::<FireFleet>();
            for index in 1000..1127 {
                let id = BuildingID::from(slotmapd::KeyData::from_ffi(index));
                fleet.stations.insert(
                    id,
                    Station {
                        units: vec![Unit {
                            apron: apron.clone(),
                            truck: VehicleID::null(),
                            trip: None,
                        }],
                        roster: vec![None; 8],
                        overtime_ticks: 0,
                        returned: 0,
                        recovered: 0,
                        standby_credit: None,
                    },
                );
            }
        }
        test.g.apply_commands([
            &crate::world_command::WorldCommand::MapBuildSpecialBuilding {
                pos: OBB::new(vec2(331.0, 127.0), Vec2::Y, 20.0, 20.0),
                kind: crate::map::BuildingKind::GoodsCompany(prototypes::GoodsCompanyID::new(
                    "fire-station",
                )),
                gen: BuildingGen::NoWalkway {
                    door_pos: vec2(0.0, -9.0),
                },
                zone: None,
                connected_road: Some(apron.road),
            },
        ]);
        assert_eq!(
            test.g.read::<FireFleet>().stations.len(),
            129,
            "{:?}",
            test.g.read::<crate::world_command::CommandOutcomes>().last,
        );
    }

    fn insert_test_sweep(claims: &mut ServiceClaims, truck: VehicleID, claim: SweepClaim) {
        let owner = response_owner(BuildingID::default(), 0, 1);
        let keys = [(ClaimKey::Vehicle(truck), owner)];
        let geo = [GeoClaim::Sweep {
            vehicle: truck,
            claim,
        }];
        let result = if let Some(idle) = claims.owner(ClaimKey::Vehicle(truck)).copied() {
            claims.assign(truck, idle, &keys, &geo)
        } else {
            claims.try_claim_all(&keys, &geo)
        };
        result.unwrap();
        // The commissioned truck takes the trip's sweep immediately in this fixture.
        if !claims.has_sweeps() {
            assert!(claims.activate_sweep(truck, claim));
        }
    }

    /// Keep a full sample window independent of how fast the scheduler drains the burst.
    fn dense_sweep_samples() -> Vec<(usize, u128)> {
        let mut claims = ServiceClaims::default();
        for index in 0..40 {
            let truck = VehicleID::from(slotmapd::KeyData::from_ffi(index + 1));
            let x = index as f32 * 128.0;
            let path = std::array::from_fn(|point| vec3(x + point as f32, 0.0, 0.0));
            insert_test_sweep(&mut claims, truck, SweepClaim::new(path, None));
        }
        (0..256)
            .map(|tick| {
                let mut tests = 0;
                let start = std::time::Instant::now();
                for query in 0..1024 {
                    let x = ((tick + query) % 40) as f32 * 128.0;
                    let from = vec3(x + 24.0, -9.0, 0.0);
                    let to = vec3(x + 25.0, -9.0, 0.0);
                    let mut work = QueryWork::default();
                    let allowed = claims.sweep_allows_counted(
                        EntryOwner::Vehicle(VehicleID::default()),
                        from,
                        to,
                        1.0,
                        &mut work,
                    );
                    assert!(std::hint::black_box(allowed));
                    tests += work.tested;
                }
                (tests, start.elapsed().as_nanos())
            })
            .collect()
    }

    #[test]
    #[ignore = "opt-in wall-time measurement"]
    fn p9b_dispatch_sweep_gate_measurement() {
        let samples = dense_sweep_samples();
        let mut ns: Vec<_> = samples.iter().map(|sample| sample.1).collect();
        ns.sort_unstable();
        let tested_max = samples.iter().map(|sample| sample.0 / 1024).max().unwrap();
        eprintln!(
            "G-sweep candidate: tested/call {tested_max}, ns/tick p99 {}, peak {}",
            ns[(ns.len() * 99).div_ceil(100) - 1],
            ns.last().unwrap()
        );
    }

    fn geometry_burst(dense: bool) -> crate::tests::TestCtx {
        let chunks = if dense { 4 } else { 1 };
        let (mut test, station, _, _) = crate::tests::p9_fire::staffed_fire_at_alarm_in(chunks);
        if dense {
            add_station_circuits(&mut test, 10, 4);
        }
        let road = test.g.map().get(station).unwrap().connected_road.unwrap();
        let sites = {
            let mut map = test.g.map_mut();
            let sites: Vec<_> = (0..63)
                .map(|index| {
                    let center = vec2(
                        100.0 + (index % 16) as f32 * 18.0,
                        190.0 + (index / 16) as f32 * 18.0,
                    );
                    map.build_special_building(
                        &OBB::new(center, Vec2::Y, 12.0, 12.0),
                        crate::map::BuildingKind::House,
                        BuildingGen::NoWalkway {
                            door_pos: Vec2::ZERO,
                        },
                        None,
                        Some(road),
                    )
                    .unwrap()
                })
                .collect();
            let road = &mut map.roads[road];
            let from = road.points.first();
            let to = road.points.last();
            road.points = geom::PolyLine3::new(
                (0..2016)
                    .map(|i| from.lerp(to, i as f32 / 2015.0))
                    .collect(),
            );
            sites
        };
        for site in sites {
            assert!(crate::souls::events::offer_fixture_fire(&test.g, site));
        }
        crate::souls::events::events_update(&mut test.g);
        crate::souls::events::events_update(&mut test.g);
        assert_eq!(test.g.read::<ServiceIncidents>().active().count(), 64);
        test
    }

    fn add_station_circuits(test: &mut crate::tests::TestCtx, count: usize, columns: usize) {
        if count > 10 {
            test.g.write::<crate::economy::Government>().money = Money::new_bucks(1_000_000);
        }
        for index in 1..=count {
            let origin = vec2(
                (index % columns) as f32 * 420.0,
                (index / columns) as f32 * 430.0,
            );
            let corners = [
                origin + vec2(70.0, 95.0),
                origin + vec2(420.0, 95.0),
                origin + vec2(420.0, 410.0),
                origin + vec2(70.0, 410.0),
                origin + vec2(70.0, 95.0),
            ];
            test.build_roads(&corners.map(|point| point.z0()));
            for edge in corners.windows(2) {
                let center = edge[0].lerp(edge[1], 0.5);
                let along = (edge[1] - edge[0]).normalize();
                let inside = -along.perpendicular();
                let road = test
                    .g
                    .map()
                    .roads()
                    .values()
                    .find(|road| {
                        road.points().first().xy().is_close(edge[0], 1.0)
                            && road.points().last().xy().is_close(edge[1], 1.0)
                    })
                    .unwrap()
                    .id;
                let station_count = test.g.read::<FireFleet>().stations.len();
                test.g.apply_commands([
                    &crate::world_command::WorldCommand::MapBuildSpecialBuilding {
                        pos: OBB::new(center + 32.0 * inside, inside, 20.0, 20.0),
                        kind: crate::map::BuildingKind::GoodsCompany(
                            prototypes::GoodsCompanyID::new("fire-station"),
                        ),
                        gen: BuildingGen::NoWalkway {
                            door_pos: vec2(0.0, -9.0),
                        },
                        zone: None,
                        connected_road: Some(road),
                    },
                ]);
                assert_eq!(
                    test.g.read::<FireFleet>().stations.len(),
                    station_count + 1,
                    "{:?}",
                    test.g.read::<crate::world_command::CommandOutcomes>().last,
                );
            }
        }
    }

    fn staff_dispatch_station(
        test: &mut crate::tests::TestCtx,
        station: BuildingID,
        homes: [BuildingID; 2],
    ) -> [HumanID; 2] {
        use crate::souls::desire::{Work, WorkKind};
        use crate::souls::goods_company::company_soul;
        use crate::souls::human::spawn_human;

        let kind = prototypes::GoodsCompanyID::new("fire-station");
        let existing = test.g.read::<BuildingInfos>().owner(station);
        let Some(crate::SoulID::GoodsCompany(company)) =
            existing.or_else(|| company_soul(&mut test.g, station, kind))
        else {
            panic!("fixture station needs a company");
        };
        let crew = homes.map(|home| {
            let id = spawn_human(&mut test.g, home).unwrap();
            test.g.world.edit_human(id, |human| {
                human.location = Location::Building(station);
                human.work = Some(Work::new(station, WorkKind::Worker, 0.0));
                human.decision.wait = 100;
            });
            id
        });
        test.g.world.companies[company].workers.0 = crew.to_vec();
        crate::tests::reseat(&test.g);
        staffing_changed(&test.g, station);
        crew
    }

    fn add_dispatch_generator(sim: &mut Simulation, road: RoadID, center: Vec2) {
        let power = prototypes::GoodsCompanyID::new("solar-panel");
        let generator = sim
            .map_mut()
            .build_special_building(
                &OBB::new(center, Vec2::Y, 20.0, 20.0),
                BuildingKind::GoodsCompany(power),
                BuildingGen::NoWalkway {
                    door_pos: Vec2::ZERO,
                },
                None,
                Some(road),
            )
            .unwrap();
        crate::souls::goods_company::company_soul(sim, generator, power).unwrap();
    }

    fn add_dispatch_home(test: &crate::tests::TestCtx, road: RoadID, center: Vec2) -> BuildingID {
        let mut map = test.g.map_mut();
        let prepared = map
            .prepare_special_building(
                OBB::new(center, Vec2::Y, 20.0, 20.0),
                BuildingKind::House,
                BuildingGen::NoWalkway {
                    door_pos: Vec2::ZERO,
                },
                None,
                Some(road),
            )
            .unwrap_or_else(|reason| panic!("home at {center:?}: {reason:?}"));
        let home = map.commit_special_building(prepared);
        drop(map);
        test.g.write::<BuildingInfos>().insert(home);
        crate::souls::residence::on_house_built(&test.g, home);
        home
    }

    #[test]
    fn p9b_fix_dense_dispatch_sustains_assignment_during_edits_and_crew_churn() {
        use crate::souls::events::{force_ignite, remove_incident};
        use crate::utils::scheduler::drain_commands;
        use crate::world_command::WorldCommand;

        const WAVES: usize = 5;
        // Offers arrive in pairs while earlier crews are still out on calls.
        const TICKS_PER_WAVE: usize = 16;
        let (mut test, _, original_target, _) = crate::tests::p9_fire::staffed_fire_at_alarm_in(4);
        remove_incident(&test.g, original_target);
        crate::souls::events::FireScenarioRules {
            suppress_incidental_offers: true,
            ..Default::default()
        }
        .apply(&mut test.g)
        .unwrap();
        add_station_circuits(&mut test, WAVES * 2, 4);
        assert_eq!(test.g.read::<FireFleet>().stations.len(), 1 + WAVES * 8);

        let origin = |index: usize| vec2((index % 4) as f32 * 420.0, (index / 4) as f32 * 430.0);
        let circuit = |test: &crate::tests::TestCtx, index| {
            let origin = origin(index);
            let corners = [
                origin + vec2(70.0, 95.0),
                origin + vec2(420.0, 95.0),
                origin + vec2(420.0, 410.0),
                origin + vec2(70.0, 410.0),
            ];
            let map = test.g.map();
            std::array::from_fn::<_, 4, _>(|side| {
                let from = corners[side];
                let to = corners[(side + 1) % corners.len()];
                map.roads()
                    .values()
                    .find(|road| {
                        road.points().first().xy().is_close(from, 1.0)
                            && road.points().last().xy().is_close(to, 1.0)
                    })
                    .unwrap()
                    .id
            })
        };
        let mut latency = Vec::new();
        let mut samples = Vec::new();
        let mut peak_backlog_age = 0;
        let mut peak_active = 0;
        let mut schedule = Simulation::schedule();
        for wave in 1..=WAVES {
            let [south, east, north, west] = circuit(&test, wave);
            add_dispatch_generator(&mut test.g, west, origin(wave) + vec2(115.0, 175.0));
            let stations = [south, east, north].map(|road| {
                *test.g.read::<FireFleet>().road_stations[&road]
                    .first()
                    .unwrap()
            });
            let home_centers = [vec2(245.0, 57.0), vec2(457.0, 252.0), vec2(245.0, 450.0)];
            let crews = std::array::from_fn::<_, 3, _>(|index| {
                let station = stations[index];
                let road = test.g.map().get(station).unwrap().connected_road.unwrap();
                let home = add_dispatch_home(&test, road, origin(wave) + home_centers[index]);
                staff_dispatch_station(&mut test, station, [home; 2])
            });
            let sites = [
                (south, vec2(145.0, 128.0), Vec2::Y),
                (north, vec2(345.0, 377.0), -Vec2::Y),
            ]
            .map(|(road, center, inward)| {
                test.g
                    .map_mut()
                    .build_special_building(
                        &OBB::new(origin(wave) + center, inward, 20.0, 20.0),
                        BuildingKind::House,
                        BuildingGen::NoWalkway {
                            door_pos: vec2(0.0, -9.0),
                        },
                        None,
                        Some(road),
                    )
                    .unwrap()
            });
            let spare_road = circuit(&test, wave + WAVES)[0];
            test.g
                .apply_commands([&WorldCommand::MapRemoveRoad(spare_road)]);
            assert!(test.g.map().get(spare_road).is_none());
            test.g
                .read::<crate::ParCommandBuffer<crate::HumanEnt>>()
                .kill(crews[1][0]);
            drain_commands(&mut test.g);
            let (world, resources) = test.g.world_res();
            crate::map_dynamic::refresh_electricity_flow_system(world, resources);
            let offered_at = elapsed_tick(&test.g);
            update_rosters(&mut test.g, offered_at);
            update_rosters(&mut test.g, offered_at);
            {
                let fleet = test.g.read::<FireFleet>();
                assert!(
                    dispatch_crew(&test.g, &fleet, stations[1], &fleet.stations[&stations[1]])
                        .is_err()
                );
                let map = test.g.map();
                for site in sites {
                    let target = map.get(site).unwrap();
                    let scene = check_scene_apron(
                        &test.g,
                        target.connected_road,
                        target.door_pos,
                        &mut AccessBudget(APRON_WORK),
                    )
                    .unwrap();
                    for station in [stations[0], stations[2]] {
                        let station_record = &fleet.stations[&station];
                        assert_eq!(
                            dispatch_crew(&test.g, &fleet, station, station_record).map(|_| ()),
                            Ok(()),
                            "station {station:?} wave {wave}"
                        );
                        let apron = &station_record.units[0].apron;
                        let mut budget = AccessBudget(DISPATCH_ROUTE_WORK);
                        assert!(DriveSearch::new(apron.departure, scene.arrival)
                            .advance(&map, &mut budget)
                            .is_ok());
                        assert!(DriveSearch::new(scene.departure, apron.arrival)
                            .advance(&map, &mut budget)
                            .is_ok());
                    }
                }
            }
            for site in sites {
                force_ignite(&mut test.g, site);
            }
            for _ in 0..TICKS_PER_WAVE {
                let ns = test.g.tick(&mut schedule, []).as_nanos();
                let now = elapsed_tick(&test.g);
                let fleet = test.g.read::<FireFleet>();
                let work = fleet.dispatch_work();
                assert!(work.attempts <= DISPATCH_ATTEMPTS);
                assert!(
                    work.units
                        <= work.attempts
                            * (1 + STATION_SCAN_WORK
                                + STATION_CELL_WORK
                                + APRON_WORK
                                + DISPATCH_ROUTE_WORK)
                );
                samples.push(ns);
                peak_active = peak_active.max(fleet.active_units.len());
                for &(alarm, _, _) in fleet.alarms.keys() {
                    peak_backlog_age = peak_backlog_age.max(now.0 - alarm.0);
                }
            }
            let fleet = test.g.read::<FireFleet>();
            for site in sites {
                let assigned = fleet
                    .history
                    .iter()
                    .find(|event| {
                        event.site == site && event.kind == FireResponseEventKind::Assigned
                    })
                    .expect("each offered fire must receive an engine");
                assert!(stations.contains(&assigned.station));
                latency.push(assigned.tick.0 - offered_at.0);
            }
        }
        assert_eq!(latency.len(), 2 * WAVES);
        assert_eq!(peak_active, latency.len());
        latency.sort_unstable();
        samples.sort_unstable();
        eprintln!(
            "Dense dispatch: {} offers and assignments, {peak_active} concurrent, latency p50/p95/max {}/{}/{}, peak backlog age {peak_backlog_age}, tick p99/peak {}/{} ns",
            latency.len(), latency[latency.len().div_ceil(2) - 1],
            latency[(latency.len() * 95).div_ceil(100) - 1], latency.last().unwrap(),
            samples[(samples.len() * 99).div_ceil(100) - 1], samples.last().unwrap(),
        );
    }

    #[test]
    fn p9b_fix_dense_dispatch_assigns_during_edits_and_crew_churn() {
        use crate::souls::desire::{Work, WorkKind};
        use crate::souls::goods_company::company_soul;
        use crate::souls::human::spawn_human;
        use crate::world_command::WorldCommand;

        let (mut test, first, target, _) = crate::tests::p9_fire::staffed_fire_at_alarm_in(4);
        add_station_circuits(&mut test, 10, 4);
        let road = test.g.map().get(first).unwrap().connected_road.unwrap();
        let kind = prototypes::GoodsCompanyID::new("fire-station");
        test.g.apply_commands([&WorldCommand::MapBuildSpecialBuilding {
            pos: OBB::new(vec2(331.0, 127.0), Vec2::Y, 20.0, 20.0),
            kind: BuildingKind::GoodsCompany(kind),
            gen: BuildingGen::NoWalkway { door_pos: vec2(0.0, -9.0) },
            zone: None,
            connected_road: Some(road),
        }]);
        let second = *test.g.read::<FireFleet>().road_stations[&road]
            .iter().find(|&&site| site != first).unwrap();
        let spare_road = *test.g.read::<FireFleet>().road_stations.keys()
            .find(|&&id| id != road).unwrap();
        let Some(crate::SoulID::GoodsCompany(company)) = company_soul(&mut test.g, second, kind) else {
            panic!("second station needs a company");
        };
        let mut crew = Vec::new();
        for x in [125.0, 330.0] {
            let home = test.build_house_near(vec2(x, 435.0));
            let id = spawn_human(&mut test.g, home).unwrap();
            test.g.world.edit_human(id, |human| {
                human.location = Location::Building(second);
                human.work = Some(Work::new(second, WorkKind::Worker, 0.0));
                human.decision.wait = 100;
            });
            crew.push(id);
        }
        test.g.world.companies[company].workers.0 = crew.clone();
        crate::tests::reseat(&test.g);
        let (world, resources) = test.g.world_res();
        crate::map_dynamic::refresh_electricity_flow_system(world, resources);
        let now = elapsed_tick(&test.g);
        update_rosters(&mut test.g, now);
        update_rosters(&mut test.g, now);
        {
            let door = test.g.map().get(target).unwrap().door_pos;
            let fleet = test.g.read::<FireFleet>();
            let (candidates, cursor, rank) = fleet.station_grid.scan(
                &fleet, &test.g, door, None, None, &mut DispatchBudget::new(),
            );
            let candidates = candidates.unwrap();
            assert!(candidates.contains(&first) && candidates.contains(&second));
            assert!(cursor.is_none());
            assert!(rank.is_none());
            assert!(fleet.stations.len() >= 40);
        }
        test.g.apply_commands([&WorldCommand::MapRemoveRoad(spare_road)]);
        test.g.read::<crate::ParCommandBuffer<crate::HumanEnt>>().kill(crew[0]);
        crate::utils::scheduler::drain_commands(&mut test.g);
        test.tick_fast();
        let fleet = test.g.read::<FireFleet>();
        assert!(fleet.history.iter().any(|e| e.site == target
            && e.station == first && e.kind == FireResponseEventKind::Assigned));
        assert!(fleet.dispatch_work.units <= DISPATCH_ATTEMPTS * (1 + STATION_SCAN_WORK
            + STATION_CELL_WORK + APRON_WORK + DISPATCH_ROUTE_WORK));
    }

    #[test]
    fn p9b_dispatch_commissioned_station_counts_round_trip_at_three_scales() {
        for (circuits, chunks, columns) in [(0, 1, 1), (10, 4, 4), (32, 8, 7)] {
            let (mut test, _, _, _) = crate::tests::p9_fire::staffed_fire_at_alarm_in(chunks);
            add_station_circuits(&mut test, circuits, columns);
            let expected = 1 + circuits * 4;
            assert_eq!(test.g.read::<FireFleet>().station_ids().count(), expected);
            let bytes = Bincode::encode(&test.g).unwrap();
            let restored = Simulation::decode_snapshot(&bytes).unwrap();
            let fleet = restored.read::<FireFleet>();
            assert_eq!(fleet.station_ids().count(), expected);
            assert!(fleet.idle_ready.is_empty());
            assert_eq!(
                fleet
                    .station_grid
                    .cells
                    .values()
                    .map(BTreeSet::len)
                    .sum::<usize>(),
                0
            );
            assert!(fleet
                .station_ids()
                .all(|site| restored.map().get(site).is_some()));
        }
    }

    #[test]
    fn p9b_dispatch_resumes_a_partial_periodic_roster_after_reload() {
        let (mut test, _, _, _) = crate::tests::p9_fire::staffed_fire_at_alarm_in(4);
        add_station_circuits(&mut test, 10, 4);
        let start = Tick(test.g.get_tick() + 1);
        *test.g.write::<GameTime>() = GameTime::new(start);
        let now = elapsed_tick(&test.g);
        assert_ne!(now, Tick(0));
        test.g.write::<FireFleet>().roster_dirty.clear();
        update_rosters(&mut test.g, now);
        let cursor = test.g.read::<FireFleet>().roster_cursor;
        assert!(cursor.is_some());

        let bytes = Bincode::encode(&test.g).unwrap();
        let mut restored = Simulation::decode_snapshot(&bytes).unwrap();
        assert_eq!(restored.read::<FireFleet>().roster_cursor, cursor);
        for sim in [&mut test.g, &mut restored] {
            *sim.write::<GameTime>() = GameTime::new(Tick(start.0 + 1));
            update_rosters(sim, Tick(now.0 + 1));
            assert!(sim.read::<FireFleet>().roster_cursor.is_none());
        }
        assert_eq!(test.g.hashes(), restored.hashes());
    }

    #[test]
    fn p9b_dispatch_sweep_index_matches_the_reference_query() {
        let mut claims = ServiceClaims::default();
        let trucks = (1..=40).map(|id| VehicleID::from(slotmapd::KeyData::from_ffi(id)));
        for (index, truck) in trucks.enumerate() {
            let x = 68.0 * (index % 8) as f32 - 200.0;
            let y = 40.0 * (index / 8) as f32 - 86.0;
            let z = 2.0 * (index % 3) as f32;
            let path = std::array::from_fn(|p| vec3(x + p as f32 * 2.0, y + p as f32, z));
            insert_test_sweep(
                &mut claims,
                truck,
                SweepClaim::new(path, Some(vec3(x + 37.0, y + 18.0, z))),
            );
        }
        for index in 0..2048 {
            let from = vec3(
                ((index * 71) % 521) as f32 - 210.0,
                ((index * 29) % 225) as f32 - 101.0,
                (index % 9) as f32,
            );
            let to = from + vec3(24.0 - (index % 61) as f32, (index % 17) as f32, 0.0);
            let radius = (index % 8) as f32 * 0.5;
            let owner =
                EntryOwner::Vehicle(VehicleID::from(slotmapd::KeyData::from_ffi(index % 40 + 1)));
            let brute = claims.sweeps().all(|(truck, claim)| {
                owner == EntryOwner::Vehicle(truck) || !claim.blocks(from, to, radius)
            });
            let mut work = QueryWork::default();
            assert_eq!(
                claims.sweep_allows_counted(owner, from, to, radius, &mut work),
                brute
            );
            assert!(work.tested <= claims.sweeps().count());
        }
    }

    #[test]
    fn p9b_dispatch_reserved_shares_hold_with_all_classes_due() {
        let mut fleet = FireFleet::default();
        let first = Tick(10);
        for (class, queue) in fleet.due_alarms.iter_mut().enumerate() {
            for id in (1..=64).rev() {
                let site = BuildingID::from(slotmapd::KeyData::from_ffi(id));
                queue.insert((first, (first, site, class as u64)));
            }
        }
        for tick in first.0..first.0 + 16 {
            let keys = fleet.take_due_attempts(Tick(tick));
            let mut attempted = [0; 3];
            for (_, _, class) in keys {
                attempted[class as usize] += 1;
            }
            assert_eq!(attempted, DISPATCH_SHARES);
        }
        assert!(fleet.due_alarms[1].is_empty());
        let remaining = fleet.take_due_attempts(Tick(first.0 + 16));
        assert_eq!(remaining.iter().filter(|key| key.2 == 0).count(), 6);
        assert_eq!(remaining.iter().filter(|key| key.2 == 2).count(), 2);
    }

    #[test]
    fn p9b_dispatch_preserves_fire_fleet_wire_and_rebuilds_moving_wakes() {
        let Some((test, station)) =
            one_bay_fire_station("p9b_dispatch_preserves_fire_fleet_wire_and_rebuilds_moving_wakes", 1)
        else {
            return;
        };
        let (mut test, station, original, _) = staff_fire_for_alarm(test, station);
        let mut schedule = Simulation::schedule();
        for _ in 0..4000 {
            if service_station(&test.g, station).unwrap().phase == Some(ServiceTripPhase::Outbound)
            {
                break;
            }
            test.g.tick(&mut schedule, []);
        }
        assert_eq!(
            service_station(&test.g, station).unwrap().phase,
            Some(ServiceTripPhase::Outbound)
        );
        let apron = commissioned_apron(&test.g, station).unwrap();
        let scene_road = test
            .g
            .map()
            .roads()
            .values()
            .find(|road| road.points().first().y == 410.0 && road.points().last().y == 410.0)
            .unwrap()
            .id;
        let target = test
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(320.0, 378.0), -Vec2::Y, 20.0, 20.0),
                crate::map::BuildingKind::House,
                BuildingGen::NoWalkway {
                    door_pos: vec2(0.0, -9.0),
                },
                None,
                Some(scene_road),
            )
            .unwrap();
        crate::souls::events::force_ignite(&mut test.g, target);
        let now = elapsed_tick(&test.g);
        let fire = fire_incident(&test.g, target).unwrap();
        let key = (fire.alarm_tick, target, fire.id);
        let map = test.g.map();
        let scene = check_scene_apron(
            &test.g,
            Some(scene_road),
            map.get(target).unwrap().door_pos,
            &mut AccessBudget(APRON_WORK),
        )
        .unwrap();
        let mut search = DriveSearch::new(apron.departure, scene.arrival);
        assert_eq!(
            search.advance(&map, &mut AccessBudget(1)),
            Err(AccessError::WorkLimit)
        );
        let mut fleet = test.g.write::<FireFleet>();
        let moving = &fleet.stations[&station];
        let truck = moving.units[0].truck;
        let trip = moving.units[0].trip.as_ref().unwrap();
        assert_eq!(trip.site, original);
        let mut recovery = DriveSearch::new(apron.departure, apron.arrival);
        assert_eq!(
            recovery.advance(&map, &mut AccessBudget(1)),
            Err(AccessError::WorkLimit)
        );
        fleet.routes.dispatch.insert(
            key,
            DispatchSearch {
                scene,
                stations: vec![station],
                search: Some(search),
                outgoing: None,
                best: None,
            },
        );
        fleet.routes.recoveries.insert(truck, recovery);
        fleet.enqueue(
            key,
            Alarm {
                due: Tick(now.0 + 1),
                blocker: Some(FireResponseBlocker::Route(AccessError::WorkLimit)),
            },
        );
        let current = BTreeSet::from([station]);
        let mut expected = Bincode::encode(&(
            &fleet.stations,
            &fleet.history,
            &fleet.alarms,
            fleet.dispatch_at,
            fleet.roster_at,
        ))
        .unwrap();
        Bincode::encode_writer(
            &(&current, &fleet.routes.dispatch, &fleet.routes.recoveries),
            &mut expected,
        )
        .unwrap();
        Bincode::encode_writer(
            &FleetExtensionRef {
                stations: BTreeMap::new(),
                patrol_next: &fleet.patrol_next,
                patrol_cover: &fleet.patrol_cover,
            },
            &mut expected,
        )
        .unwrap();
        let wakes = fleet.trip_wakes.clone();
        drop(fleet);
        drop(map);

        let bytes = Bincode::encode(&test.g).unwrap();
        let restored = Simulation::decode_snapshot(&bytes).unwrap();
        let fleet = restored.read::<FireFleet>();
        assert!(fleet.routes.dispatch.contains_key(&key));
        assert!(fleet.routes.recoveries.contains_key(&truck));
        assert_eq!(fleet.trip_wakes, wakes);
        assert!(fleet.due_alarms[0].contains(&(Tick(now.0 + 1), key)));
        drop(fleet);
        let mut actual = Vec::new();
        FireFleet::save(&restored, &mut actual).unwrap();
        assert_eq!(actual, expected);
    }

    fn run_geometry_burst(ticks: usize, dense: bool) -> (usize, Vec<(u128, DispatchWork)>) {
        let mut test = geometry_burst(dense);
        let mut schedule = Simulation::schedule();
        let samples = (0..ticks)
            .map(|_| {
                let ns = test.g.tick(&mut schedule, []).as_nanos();
                (ns, test.g.read::<FireFleet>().dispatch_work())
            })
            .collect();
        let attempted = test
            .g
            .read::<FireFleet>()
            .alarms
            .values()
            .filter(|alarm| {
                alarm.blocker == Some(FireResponseBlocker::SceneAccess(AccessError::WorkLimit))
            })
            .count();
        (attempted, samples)
    }

    #[test]
    fn p9b_dispatch_geometry_exhaustion_cannot_starve_first_attempts() {
        let (attempted, _) = run_geometry_burst(17, false);
        assert_eq!(
            attempted, 64,
            "alarms that exhausted a scene-geometry allowance by tick 17"
        );
    }

    #[test]
    #[ignore = "opt-in wall-time measurement"]
    fn p9b_dispatch_attempt_gate_measurement() {
        let mut ns = Vec::new();
        let mut attempted = 0;
        let mut units_max = 0;
        let ceiling = DISPATCH_ATTEMPTS
            * (1 + APRON_WORK + DISPATCH_ROUTE_WORK + STATION_CELL_WORK + STATION_SCAN_WORK);
        for _ in 0..16 {
            let (count, samples) = run_geometry_burst(8, true);
            attempted += count;
            for (elapsed, work) in samples {
                ns.push(elapsed);
                assert_eq!(work.attempts, DISPATCH_ATTEMPTS, "{work:?}");
                assert_eq!(work.exhausted_geometry, DISPATCH_ATTEMPTS, "{work:?}");
                assert!(work.units <= ceiling, "{work:?}");
                units_max = units_max.max(work.dispatch_tick_units_max);
            }
        }
        ns.sort_unstable();
        eprintln!("G-attempt candidate: attempted {attempted}, ns/tick p99 {}, peak {}, dispatch_tick_units_max {units_max} / {ceiling}",
            ns[(ns.len() * 99).div_ceil(100) - 1], ns.last().unwrap());
    }

    #[test]
    fn p9_round2_stock_parking_yields_to_an_active_sweep() {
        use crate::transportation::{spawn_driving_vehicle, VehicleState, TIME_TO_PARK};

        let (mut test, station) = fire_station_on_parking_loop();
        let owner = service_station(&test.g, station).unwrap().truck;
        let (spot, destination) = {
            let map = test.g.map();
            let spot = test
                .g
                .write::<ParkingManagement>()
                .reserve_near(vec3(270.0, 104.0, 0.0), &map)
                .unwrap();
            let destination = spot.get(&map.parking).unwrap().trans;
            (spot, destination)
        };
        let start = destination.pos - 18.0 * destination.dir;
        let car = spawn_driving_vehicle(
            &mut test.g,
            VehicleKind::Car,
            Transform::new_dir(start, destination.dir),
        )
        .unwrap();
        test.g.world.vehicles[car].begin_parking(
            car,
            destination,
            spot,
            &mut test.g.resources.write::<ParkingManagement>(),
        );
        let crossing =
            start + (SWEEP_RADIUS + VehicleKind::Car.width() * 0.5 + 0.01) * destination.dir;
        let perpendicular = destination.dir.xy().perpendicular().z0();
        let path = std::array::from_fn(|i| crossing + (i as f32 - 8.0) * perpendicular);
        let registry = test.g.read::<ClaimRegistry>();
        let mut claims = registry.write().unwrap();
        insert_test_sweep(&mut claims, owner, SweepClaim::new(path, None));
        let VehicleState::RoadToPark(spline, _, _) = test.g.get(car).unwrap().vehicle.state else {
            unreachable!();
        };
        let next_progress = DELTA / TIME_TO_PARK;
        let radius = VehicleKind::Car.width() * 0.5;
        assert!(claims.sweep_allows(EntryOwner::Vehicle(car), start, start, radius));
        assert!(!claims.sweep_allows(
            EntryOwner::Vehicle(car),
            start,
            spline.get(next_progress),
            radius
        ));
        drop(claims);
        drop(registry);

        let (world, resources) = test.g.world_res();
        vehicle_state_update_system(world, resources);
        assert!(matches!(
            world.vehicles[car].vehicle.state,
            VehicleState::RoadToPark(_, 0.0, _)
        ));

        // A claim can also begin after the vehicle has advanced the spline clock.
        let VehicleState::RoadToPark(_, progress, _) = &mut world.vehicles[car].vehicle.state
        else {
            unreachable!();
        };
        *progress = next_progress;
        vehicle_decision_system(world, resources);
        assert_eq!(world.vehicles[car].trans.pos, start);
        resources
            .read::<ClaimRegistry>()
            .write()
            .unwrap()
            .release_sweep(owner, response_owner(BuildingID::default(), 0, 1));
        vehicle_decision_system(world, resources);
        assert_eq!(world.vehicles[car].trans.pos, spline.get(next_progress));
    }

    #[test]
    fn p9_round2_dispatch_rechecks_the_truck_envelope_after_yielding() {
        let (mut test, station, target, _) = staffed_fire_at_alarm();
        crate::souls::events::events_update(&mut test.g);
        let incident = fire_incident(&test.g, target).unwrap();
        let key = (incident.alarm_tick, target, incident.id);
        let now = elapsed_tick(&test.g);
        update_rosters(&mut test.g, now);
        let map = test.g.map();
        let revision = access_revision(&map);
        let target = map.get(target).unwrap();
        let scene = check_scene_apron(
            &test.g,
            target.connected_road,
            target.door_pos,
            &mut AccessBudget(APRON_WORK),
        )
        .unwrap();
        let corridor = walking_corridor(scene.bay, scene.pocket, scene.door);
        let footprint = OBB::new(
            scene.pocket.xy() + 18.0 * scene.bay.dir.xy(),
            Vec2::X,
            2.0,
            2.0,
        );
        assert!(scene.envelope.intersects(&footprint));
        assert!(!corridor.intersects(&footprint));
        let mut search = DispatchSearch {
            scene,
            stations: vec![station],
            best: None,
            search: None,
            outgoing: None,
        };
        let mut fleet = test.g.write::<FireFleet>();
        fleet.sync_routes(revision);
        assert_eq!(
            search.advance(&test.g, &map, &fleet, &mut AccessBudget(1), &mut Vec::new()),
            Err(AccessError::WorkLimit)
        );
        fleet.routes.dispatch.insert(key, search);
        drop(fleet);
        drop(map);

        test.g
            .map_mut()
            .build_special_building(
                &footprint,
                crate::map::BuildingKind::House,
                BuildingGen::NoWalkway {
                    door_pos: vec2(0.0, 0.0),
                },
                None,
                None,
            )
            .unwrap();
        assert_eq!(access_revision(&test.g.map()), revision);
        dispatch_fire(&mut test.g);
        assert_eq!(service_station(&test.g, station).unwrap().phase, None);
        assert_eq!(
            fire_response_blocker(&test.g, key.1),
            Some(FireResponseBlocker::SceneAccess(AccessError::NoTruckFit))
        );
    }

    #[test]
    fn p9b_staff_saved_routes_belong_to_the_dispatching_bay() {
        let (test, station) = fire_station_on_parking_loop();
        let apron = test.g.read::<FireFleet>().stations[&station].units[0].apron.clone();
        let map = test.g.map();
        let anchor = |offset_cm| DirectedLaneAnchor {
            lane: apron.departure.lane,
            offset_cm,
        };
        // A route searched from another bay's anchor, an empty one on this lane.
        let mut scene = apron.clone();
        scene.arrival = anchor(apron.departure.offset_cm + 100);
        scene.departure = anchor(apron.arrival.offset_cm + 100);
        let mut own = apron.clone();
        own.arrival = anchor(scene.departure.offset_cm + 100);
        assert_eq!(
            saved_routes(&map, &own, &scene, Vec::new(), Vec::new()),
            (Some(Vec::new()), Some(Vec::new()))
        );
        // The dispatching bay stands further down the lane than where the
        // search started: the same route does not fit it, bay 0 included.
        let mut later = own.clone();
        later.departure = anchor(scene.arrival.offset_cm + 100);
        assert_eq!(
            saved_routes(&map, &later, &scene, Vec::new(), Vec::new()),
            (None, None)
        );
    }

    #[test]
    fn p9b_staff_patrol_cover_stays_within_the_save_limit() {
        let (test, _) = fire_station_on_parking_loop();
        let now = elapsed_tick(&test.g);
        let mut fleet = test.g.write::<FireFleet>();
        // Visits five cells apart tile the map: nothing overlaps and nothing fades yet.
        for x in 0..60 {
            for y in 0..60 {
                fleet.patrol_visit(vec2(x as f32, y as f32) * 5.0 * PATROL_CELL_METRES, now);
                assert!(fleet.patrol_cover.len() <= MAX_PATROL_CELLS);
            }
        }
        assert!(
            fleet.patrol_cover.len() > MAX_PATROL_CELLS / 2,
            "the map must have filled up to its limit"
        );
        drop(fleet);
        // The save must still load.
        let bytes = Bincode::encode(&test.g).unwrap();
        Simulation::decode_snapshot(&bytes).unwrap();
    }

    #[test]
    fn identity_fire_credit_requires_a_complete_extension() {
        let (test, site) = fire_station_on_parking_loop();
        let now = elapsed_tick(&test.g);
        test.g
            .write::<FireFleet>()
            .stations
            .get_mut(&site)
            .unwrap()
            .standby_credit = Some(Standby::Idle(now));
        let bytes = Bincode::encode(&test.g).unwrap();
        let restored: Simulation = Bincode::decode(&bytes).unwrap();
        assert_eq!(
            restored.read::<FireFleet>().stations[&site].standby_credit,
            Some(Standby::Idle(now))
        );

        let mut snapshot: crate::SimulationDeser = Bincode::decode(&bytes).unwrap();
        let data = snapshot.res.get_mut("fire_fleet").unwrap();
        let boundary = data.len() - station_trailer(&test.g, data).len();
        assert!(boundary < data.len());
        data.truncate(boundary);
        assert!(matches!(
            snapshot.into_sim(),
            Err(crate::SaveLoadError::Corrupt { reason, .. }) if reason.contains("fire_fleet")
        ));
    }

    #[test]
    fn p9_hotfix_161j_holdover_covers_the_turnover_gap() {
        use crate::souls::desire::{Work, WorkKind};
        use crate::souls::human::spawn_human;
        use crate::transportation::Location;
        use prototypes::GameTime;

        let (mut test, station, target, crew) = staffed_fire_at_alarm();
        let crate::SoulID::GoodsCompany(company) =
            test.g.read::<BuildingInfos>().owner(station).unwrap()
        else {
            panic!("the fixture station must have an owner");
        };
        // Stage the turnover: the fixture crew holds the overnight seats
        // (shift [0,8)) and is still inside; a hired incoming pair holds the
        // morning seats (shift [8,16)) but is still at home, commuting.
        let mut incoming = Vec::new();
        for x in [185.0, 255.0] {
            let home = test.build_house_near(vec2(x, 435.0));
            let worker = spawn_human(&mut test.g, home).unwrap();
            test.g.world.edit_human(worker, |human| {
                human.work = Some(Work::new(station, WorkKind::Worker, 0.0));
                human.location = Location::Building(home);
                human.decision.wait = 100;
            });
            crate::tests::staff(&mut test.g, company, worker);
            incoming.push(worker);
        }
        {
            let mut fleet = test.g.write::<FireFleet>();
            let roster = &mut fleet.stations.get_mut(&station).unwrap().roster;
            roster[0] = Some(crew[0]);
            roster[1] = Some(crew[1]);
            // Seats 2-3 are the second overnight crew; the morning shift's
            // first crew sits in seats 4-5.
            roster[4] = Some(incoming[0]);
            roster[5] = Some(incoming[1]);
        }
        // Wall clock carries the +8 h calendar offset, so tick 5 min reads
        // 08:05 — five minutes past the overnight turnover.
        test.g.apply_commands([&crate::world_command::WorldCommand::SetGameTime(
            GameTime::new(Tick(5 * prototypes::TICKS_PER_MINUTE)),
        )]);
        test.tick_fast();
        let t0 = test.g.get_tick();
        let mut assigned = false;
        for _ in t0..t0 + 3000 {
            test.tick_fast();
            let phase = crate::souls::service_dispatch::service_station(&test.g, station)
                .unwrap()
                .phase;
            if matches!(
                phase,
                Some(ServiceTripPhase::Boarding | ServiceTripPhase::Outbound)
            ) {
                assigned = true;
                break;
            }
        }
        assert!(
            assigned,
            "the turnover gap left the station unstaffed: {:?}",
            crate::souls::service_dispatch::fire_response_blocker(&test.g, target)
        );

        // Once the commuting pair is indoors the hold-over ends: the
        // overnight window reverts to its official shape.
        for &worker in &incoming {
            test.g.world.edit_human(worker, |human| {
                human.location = Location::Building(station);
            });
        }
        let spec = fire_spec(&test.g.map(), station).unwrap();
        let daytime = test.g.read::<GameTime>().daytime;
        for _ in 0..2 * prototypes::TICKS_PER_MINUTE {
            test.tick_fast();
        }
        let roster = test.g.read::<FireFleet>().stations[&station].roster.clone();
        for &worker in &crew {
            let seat = roster.iter().position(|s| *s == Some(worker)).unwrap();
            let human = test.g.get(worker).unwrap();
            assert_eq!(
                human.work.as_ref().unwrap().work_inter,
                shift(seat, &spec, &daytime),
                "the held-over crew must leave once the pair has arrived"
            );
        }
    }

    /// HOTFIX-J blocker: a roadside response saved mid-flight used to make
    /// the city unloadable — the loader measured the long driving paths
    /// against the station-sized footprints and refused the sweep with
    /// "invalid persisted fire sweep". Saving during the route search,
    /// during boarding and after assignment must all reopen, and every
    /// reload must run on to the return with identical hashes.
    #[test]
    fn p9_hotfix_161j_roadside_response_reopens_during_search_boarding_and_assignment() {
        use crate::souls::service_dispatch::{service_station, ServiceTripPhase};
        use crate::tests::p9_fire::dense_street_fire;

        let (mut test, station, target, _crew) = dense_street_fire();

        // Phase 1 — a suspended roadside route search. The fixture's search
        // completes synchronously, so park one under the live alarm key: the
        // loader validates a suspended search's scene with the same rule.
        let mut incident = None;
        for _ in 0..64 {
            test.tick_fast();
            if let Some(view) = fire_incident(&test.g, target) {
                incident = Some(view);
                break;
            }
        }
        let incident = incident.expect("the fixture never raised an incident");
        let scene = {
            let map = test.g.map();
            let target_building = map.get(target).unwrap();
            check_scene_roadside_stop(
                &test.g,
                target_building.connected_road,
                target_building.door_pos,
                &mut AccessBudget(APRON_WORK),
                0,
            )
            .expect("the dense street must offer a roadside stop")
        };
        test.g.write::<FireFleet>().routes.dispatch.insert(
            (incident.alarm_tick, target, incident.id),
            DispatchSearch {
                scene,
                stations: vec![station],
                search: None,
                outgoing: None,
                best: None,
            },
        );
        let mut reloads: Vec<Simulation> = vec![
            Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap(),
        ];

        // Phases 2 and 3 are observed live; the flags prove each phase was
        // actually reached before the response returned.
        let mut saved_boarding = false;
        let mut saved_assigned = false;
        let mut returned = false;
        for _ in 0..28_000 {
            test.tick_fast();
            if let Some(view) = service_station(&test.g, station) {
                match view.phase {
                    Some(ServiceTripPhase::Boarding) if !saved_boarding => {
                        saved_boarding = true;
                        reloads.push(Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap());
                    }
                    Some(ServiceTripPhase::Outbound) if !saved_assigned => {
                        saved_assigned = true;
                        reloads.push(Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap());
                    }
                    _ => {}
                }
                if view.returned == 1 {
                    returned = true;
                    break;
                }
            }
        }
        assert!(saved_boarding, "the fixture never reached boarding");
        assert!(saved_assigned, "the fixture never reached an assigned trip");
        assert!(returned, "the response never returned to the door");
        assert_eq!(reloads.len(), 3);

        // Every reload reopens and runs on to the return with the same hashes
        // as the primary sim.
        let expected = test.g.hashes();
        for mut reload in reloads {
            let mut schedule = Simulation::schedule();
            let mut steps = 0;
            while service_station(&reload, station).map(|view| view.returned) != Some(1) {
                reload.tick(&mut schedule, []);
                steps += 1;
                assert!(steps < 28_000, "a reload never returned");
            }
            assert_eq!(reload.hashes(), expected);
        }
    }

    // A parked engine keeps its collision body until departure: following
    // traffic queues behind it instead of driving through, and the body
    // survives a save.
    #[test]
    fn p9_hotfix_161j_parked_engine_blocks_following_traffic_until_departure() {
        use crate::map_dynamic::Itinerary;
        use crate::souls::service_dispatch::{service_station, ServiceTripPhase};
        use crate::tests::p9_fire::dense_street_fire;
        use crate::transportation::{spawn_driving_vehicle, VehicleKind};

        let (mut test, station, target, _crew) = dense_street_fire();

        // Run until the engine is parked at its roadside stop.
        let mut parked = None;
        for _ in 0..28_000 {
            test.tick_fast();
            if let Some(view) = service_station(&test.g, station) {
                if matches!(
                    view.phase,
                    Some(
                        ServiceTripPhase::WalkingToSite
                            | ServiceTripPhase::Working
                            | ServiceTripPhase::WalkingToTruck
                    )
                ) {
                    let truck = view.truck;
                    assert!(
                        test.g.get(truck).unwrap().collider.is_some(),
                        "the parked engine has no collision body"
                    );
                    parked = Some((truck, test.g.get(truck).unwrap().trans));
                    break;
                }
            }
        }
        let (truck, stop) = parked.expect("the engine never parked at a roadside stop");

        // A follower ten metres behind the engine, heading past it.
        let dir = stop.dir.xy().normalize();
        let car = spawn_driving_vehicle(
            &mut test.g,
            VehicleKind::Car,
            Transform::new_dir(stop.pos - stop.dir * 10.0, stop.dir),
        )
        .expect("the follower could not spawn on the lane");
        test.g.world_mut_unchecked().vehicles[car].it =
            Itinerary::simple(vec![stop.pos + stop.dir * 30.0]);

        // The follower must queue behind the engine, never through it.
        let mut last_prog = f32::NEG_INFINITY;
        let mut stalled = 0;
        let mut blocked = false;
        for _ in 0..1200 {
            test.tick_fast();
            let car_ent = test.g.get(car).expect("the follower was despawned");
            let prog = (car_ent.trans.pos - stop.pos).xy().dot(dir);
            assert!(prog < 2.0, "the follower drove through the parked engine");
            if prog > last_prog + 0.01 {
                stalled = 0;
            } else {
                stalled += 1;
            }
            last_prog = prog;
            if stalled > 60 {
                blocked = true;
                break;
            }
        }
        assert!(blocked, "the follower never queued behind the engine; progress={last_prog:?}");

        // The collision body survives a save taken while the engine is out.
        let bytes = Bincode::encode(&test.g).unwrap();
        let mut restored = Simulation::decode_snapshot(&bytes).unwrap();
        assert!(
            restored.get(truck).unwrap().collider.is_some(),
            "the engine's collision body did not survive the save"
        );

        // On the reopen the follower still queues until the engine departs.
        let mut schedule = Simulation::schedule();
        let mut released = false;
        for i in 0..28_000 {
            restored.tick(&mut schedule, []);
            let Some(car_ent) = restored.get(car) else { break };
            if (car_ent.trans.pos - stop.pos).xy().dot(dir) > 5.0 {
                released = true;
                break;
            }
        }
        assert!(
            released,
            "the reopened follower never passed the departed engine"
        );
    }

    // Lane choice: each eligible lane is tried in stable order, the retry
    // cursor reaches the second lane and stops at exhaustion, a short block
    // shrinks its approach while keeping junction clearance, and an isolated
    // street fails the same way on every retry.
    #[test]
    fn p9_hotfix_161j_roadside_lane_choice_walks_eligible_lanes_in_stable_order() {
        use crate::tests::TestCtx;
        use crate::BuildingKind;

        let mut test = TestCtx::new();
        // An 80 m block: the 28 m approach cannot keep its full length near
        // the lane ends, so it shrinks instead of crossing them.
        test.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(180.0, 100.0, 0.0)]);
        let road = test
            .g
            .map()
            .roads()
            .values()
            .find(|r| r.points.first().x == 100.0)
            .unwrap()
            .id;
        let target = test
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(130.0, 127.0), Vec2::Y, 20.0, 20.0),
                BuildingKind::House,
                BuildingGen::NoWalkway {
                    door_pos: vec2(0.0, -9.0),
                },
                None,
                Some(road),
            )
            .unwrap();
        let door = test.g.map().get(target).unwrap().door_pos;

        // Short block: the stop fits near the lane end and the approach
        // shortens while staying clear of the junctions.
        let first = check_scene_roadside_stop(
            &test.g,
            Some(road),
            door,
            &mut AccessBudget(APRON_WORK),
            0,
        )
        .expect("a short block must remain dispatchable");
        assert!(
            first.arrival.offset_cm >= 1400,
            "the approach entered the junction clearance zone"
        );
        assert!(first.departure.offset_cm > first.arrival.offset_cm);
        assert!(
            first.departure.offset_cm - first.arrival.offset_cm < 2800,
            "the approach did not shorten on a short block"
        );

        // A reachable second lane: the next eligible lane in stable order,
        // then exhaustion reports no return loop.
        let second = check_scene_roadside_stop(
            &test.g,
            Some(road),
            door,
            &mut AccessBudget(APRON_WORK),
            1,
        )
        .expect("the second eligible lane must be reachable");
        assert_ne!(
            second.arrival.lane, first.arrival.lane,
            "the retry revisited the same lane"
        );
        assert!(
            matches!(
                check_scene_roadside_stop(
                    &test.g,
                    Some(road),
                    door,
                    &mut AccessBudget(APRON_WORK),
                    2
                ),
                Err(AccessError::NoReturnLoop)
            ),
            "exhausted lanes must report no return loop"
        );

        // Isolated street: no lane of another road can host this door, and
        // the failure is stable across retries.
        test.build_roads(&[vec3(300.0, 300.0, 0.0), vec3(340.0, 300.0, 0.0)]);
        let far = test
            .g
            .map()
            .roads()
            .values()
            .find(|r| r.points.first().x == 300.0)
            .unwrap()
            .id;
        let isolated = check_scene_roadside_stop(
            &test.g,
            Some(far),
            door,
            &mut AccessBudget(APRON_WORK),
            0,
        );
        let isolated_retry = check_scene_roadside_stop(
            &test.g,
            Some(far),
            door,
            &mut AccessBudget(APRON_WORK),
            1,
        );
        assert!(isolated.is_err(), "an isolated street must not host a stop");
        assert_eq!(
            format!("{isolated:?}"),
            format!("{isolated_retry:?}"),
            "the isolated-street failure must be stable"
        );
    }

    fn fire_on_spur(dense: bool, chunks: u16) -> (
        crate::tests::TestCtx,
        BuildingID,
        BuildingID,
        Vec<HumanID>,
        RoadID,
    ) {
        use crate::map::{LanePatternBuilder, ProjectFilter};
        use crate::souls::events::remove_incident;

        let (mut test, station, old_target, crew) =
            crate::tests::p9_fire::staffed_fire_at_alarm_in(chunks);
        remove_incident(&test.g, old_target);
        // The first lane runs south into a junction whose only other arm
        // is incoming. Its opposite lane can be reached via the feeder.
        test.build_roads(&[vec3(250.0, 410.0, 0.0), vec3(250.0, 250.0, 0.0)]);
        test.build_roads(&[vec3(70.0, 175.0, 0.0), vec3(250.0, 175.0, 0.0)]);
        {
            let mut map = test.g.map_mut();
            let from = map.project(vec3(250.0, 175.0, 0.0), 0.0, ProjectFilter::ALL);
            let to = map.project(vec3(250.0, 250.0, 0.0), 0.0, ProjectFilter::ALL);
            map.make_connection(
                from,
                to,
                None,
                &LanePatternBuilder::new().one_way(true).build(),
            )
            .unwrap();
        }
        let spur_road = test
            .g
            .map()
            .roads()
            .values()
            .find(|r| r.points.first().y == 410.0 && r.points.last().y == 250.0)
            .expect("the spur road")
            .id;
        let spur_target = test
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(277.0, 330.0), Vec2::Y, 20.0, 20.0),
                BuildingKind::House,
                BuildingGen::NoWalkway {
                    door_pos: vec2(-9.0, 0.0),
                },
                None,
                Some(spur_road),
            )
            .unwrap();
        if !dense {
            return (test, station, spur_target, crew, spur_road);
        }
        // Neighbours box the spur in the way the dense fixture boxes its
        // street: no station-sized pull-off fits, so the response has to walk
        // a temporary roadside stop and the lane cursor applies.
        for (x, y, door_x) in [
            (225.0, 305.0, 9.0),
            (225.0, 335.0, 9.0),
            (225.0, 365.0, 9.0),
            (275.0, 365.0, -9.0),
            (275.0, 295.0, -9.0),
        ] {
            test.g
                .map_mut()
                .build_special_building(
                    &OBB::new(vec2(x, y), Vec2::Y, 20.0, 20.0),
                    BuildingKind::House,
                    BuildingGen::NoWalkway {
                        door_pos: vec2(door_x, 0.0),
                    },
                    None,
                    Some(spur_road),
                )
                .unwrap();
        }
        (test, station, spur_target, crew, spur_road)
    }

    fn add_isolated_crew(test: &mut crate::tests::TestCtx) -> RoadID {
        add_station_circuits(test, 1, 2);
        let remote = *test
            .g
            .read::<FireFleet>()
            .stations
            .keys()
            .find(|&&id| {
                test.g.map().get(id).unwrap().door_pos.x > 512.0
                    && test.g.map().get(id).unwrap().door_pos.y < 150.0
            })
            .unwrap();
        let remote_road = test.g.map().get(remote).unwrap().connected_road.unwrap();
        let home = add_dispatch_home(test, remote_road, vec2(665.0, 57.0));
        staff_dispatch_station(test, remote, [home; 2]);
        remote_road
    }

    #[test]
    fn fire_fix_empty_last_station_page_advances_after_reload() {
        let (mut test, station, target, crew, road) = fire_on_spur(true, 2);
        // A staffed but unpowered station in the next cell makes the tail empty.
        add_isolated_crew(&mut test);
        test.tick_fast();
        let door = test.g.map().get(target).unwrap().door_pos;
        let second =
            check_scene_roadside_stop(&test.g, Some(road), door, &mut AccessBudget(APRON_WORK), 1)
                .unwrap();
        crate::souls::events::force_ignite(&mut test.g, target);
        let fire = fire_incident(&test.g, target).unwrap();
        let key = (fire.alarm_tick, target, fire.id);
        let now = elapsed_tick(&test.g);
        // Leave one cell in the first slice to exercise the page boundary
        // without building sixty-three more station circuits.
        let mut budget = DispatchBudget::new();
        budget.cells_probed = STATION_CELL_WORK - 1;
        assert!(matches!(
            prepare_trip(&test.g, key, &mut budget),
            Err(FireResponseBlocker::Route(AccessError::NoReturnLoop))
        ));
        retry_alarm(
            &test.g,
            key,
            now,
            FireResponseBlocker::Route(AccessError::NoReturnLoop),
        );
        assert!(test
            .g
            .read::<FireFleet>()
            .station_scan_after
            .contains_key(&key));
        let mut resumed = Simulation::decode_snapshot(&Bincode::encode(&test.g).unwrap()).unwrap();
        let mut schedule = Simulation::schedule();
        let mut saw_tail = false;
        for _ in 0..=2 * RETRY_TICKS {
            test.tick_fast();
            resumed.tick(&mut schedule, []);
            let fleet = test.g.read::<FireFleet>();
            if fleet.assignments.contains_key(&fire.id) {
                break;
            }
            if !saw_tail && !fleet.station_scan_after.contains_key(&key) {
                saw_tail = true;
                assert_eq!(fleet.roadside_lane[&key].skipped, 1);
                assert!(fleet.roadside_lane[&key].failed_lane.is_none());
                drop(fleet);
                assert_eq!(test.g.hashes(), resumed.hashes());
                resumed = Simulation::decode_snapshot(&Bincode::encode(&resumed).unwrap()).unwrap();
            }
        }
        assert!(saw_tail);
        for sim in [&test.g, &resumed] {
            let fleet = sim.read::<FireFleet>();
            let trip = fleet.stations[&station].units[0]
                .trip
                .as_ref()
                .expect("second lane must dispatch");
            assert_eq!(trip.scene.arrival, second.arrival);
            assert_eq!(trip.crew, [Some(crew[0]), Some(crew[1])]);
            assert!(!fleet.roadside_lane.contains_key(&key));
        }
        assert_eq!(test.g.hashes(), resumed.hashes());
    }

    #[test]
    fn p11_fire_exhausted_lane_advances_the_cursor_and_survives_reload() {
        use crate::souls::events::offer_fixture_fire;
        let (mut test, station, spur_target, crew, spur_road) = fire_on_spur(true, 1);
        // Two eligible frontage lanes, so the exhausted first lane has a
        // working second one to walk. Computed before the first tick: the
        // eligibility check reads live traffic.
        let (lane_a, lane_b) = {
            let map = test.g.map();
            let building = map.get(spur_target).unwrap();
            let (connected_road, door_pos) = (building.connected_road, building.door_pos);
            let stop = |skip| {
                check_scene_roadside_stop(
                    &test.g,
                    connected_road,
                    door_pos,
                    &mut AccessBudget(APRON_WORK),
                    skip,
                )
                .unwrap_or_else(|error| {
                    let lengths: Vec<_> = map
                        .get(spur_road)
                        .unwrap()
                        .lanes_iter()
                        .filter(|(_, kind)| *kind == crate::map::LaneKind::Driving)
                        .map(|(lane, _)| map.get(lane).unwrap().points.length())
                        .collect();
                    panic!("spur stop {skip}, door {door_pos:?}, lanes {lengths:?}: {error:?}")
                })
            };
            let a = stop(0);
            let b = stop(1);
            assert_ne!(a.arrival.lane, b.arrival.lane);
            (a, b)
        };

        assert!(check_scene_apron(
            &test.g,
            Some(spur_road),
            lane_a.door,
            &mut AccessBudget(APRON_WORK)
        )
        .is_err());
        let apron = test.g.read::<FireFleet>().stations[&station]
            .apron()
            .clone();
        let route = |from, to| {
            DriveSearch::new(from, to)
                .advance(&test.g.map(), &mut AccessBudget(DISPATCH_ROUTE_WORK))
        };
        route(apron.departure, lane_a.arrival).expect("outbound on first lane");
        assert!(matches!(
            route(lane_a.departure, apron.arrival),
            Err(AccessError::NoReturnLoop)
        ));
        route(apron.departure, lane_b.arrival).expect("outbound on second lane");
        route(lane_b.departure, apron.arrival).expect("return on second lane");

        assert!(offer_fixture_fire(&test.g, spur_target));
        test.tick_fast();
        let incident = fire_incident(&test.g, spur_target).unwrap();
        let key = (incident.alarm_tick, spur_target, incident.id);
        let reload = |sim: &Simulation| -> Simulation {
            Bincode::decode(&Bincode::encode(sim).unwrap()).unwrap()
        };
        assert_eq!(test.g.read::<FireFleet>().roadside_lane[&key].skipped, 1);
        let mut between = reload(&test.g);
        assert_eq!(between.read::<FireFleet>().roadside_lane[&key].skipped, 1);
        let edited = reload(&test.g);
        edited.write::<FireFleet>().invalidate_routes();
        assert!(edited.read::<FireFleet>().roadside_lane.is_empty());

        // Leave the baseline and between-attempt runs alone. In a third
        // run, yield inside the drive search on lane two. Keep the due
        // tick unchanged so the normal dispatch pass can finish it.
        let mut during = {
            let probe = reload(&between);
            let sim = &probe;
            let mut budget = DispatchBudget::new();
            budget.route = AccessBudget(2);
            assert!(matches!(
                prepare_trip(sim, key, &mut budget),
                Err(FireResponseBlocker::Route(AccessError::WorkLimit))
            ));
            let mut fleet = sim.write::<FireFleet>();
            assert!(fleet.routes.dispatch[&key].search.is_some());
            assert_eq!(fleet.roadside_lane[&key].skipped, 1);
            let alarm = fleet.alarms[&key];
            fleet.enqueue(key, alarm);
            drop(fleet);
            reload(sim)
        };
        assert!(during.read::<FireFleet>().routes.dispatch[&key]
            .search
            .is_some());
        let mut left = Simulation::schedule();
        let mut right = Simulation::schedule();
        for _ in 0..=RETRY_TICKS {
            test.tick_fast();
            between.tick(&mut left, []);
            during.tick(&mut right, []);
            if test
                .g
                .read::<FireFleet>()
                .assignments
                .contains_key(&incident.id)
            {
                break;
            }
        }
        let assignment = |sim: &Simulation| {
            let fleet = sim.read::<FireFleet>();
            assert!(!fleet.roadside_lane.contains_key(&key));
            let station = &fleet.stations[&station];
            let unit = &station.units[0];
            let trip = unit.trip.as_ref().expect("second lane must dispatch");
            assert_eq!(trip.incident, incident.id);
            assert_eq!(trip.scene.arrival, lane_b.arrival);
            assert_eq!(trip.crew, [Some(crew[0]), Some(crew[1])]);
            (
                trip.phase_since,
                unit.truck,
                sim.get(unit.truck).unwrap().collider.is_some(),
                trip.crew,
                trip.scene.arrival,
                station.overtime_ticks,
            )
        };
        for sim in [&between, &during] {
            assert_eq!(assignment(&test.g), assignment(sim));
            assert_eq!(test.g.hashes(), sim.hashes());
        }
    }

    #[test]
    fn fire_fix_new_crew_revisits_first_lane_with_second_occupied() {
        let (mut test, station, target, crew, road) = fire_on_spur(true, 2);
        // Allow a U-turn at the end of the spur. Both lanes now have a
        // loop to the local station, but only the isolated crew is home.
        let end = test.g.map().get(road).unwrap().dst;
        test.g
            .map_mut()
            .update_intersection(end, |j| j.turn_policy.back_turns = true);
        let remote = add_isolated_crew(&mut test);
        add_dispatch_generator(&mut test.g, remote, vec2(535.0, 130.0));
        assert!(crate::souls::events::offer_fixture_fire(&test.g, target));
        for &id in &crew {
            test.g
                .world
                .edit_human(id, |h| h.location = Location::Building(h.home.house));
        }
        let door = test.g.map().get(target).unwrap().door_pos;
        let stop = |sim: &Simulation, skip, work: &mut AccessBudget| {
            check_scene_roadside_stop(sim, Some(road), door, work, skip)
        };
        let first = stop(&test.g, 0, &mut AccessBudget(APRON_WORK)).unwrap();
        let second = stop(&test.g, 1, &mut AccessBudget(APRON_WORK)).unwrap();
        // Sit near the far curb so the car only intersects the second sweep.
        let mut parked = second.bay;
        parked.pos += (second.bay.pos - first.bay.pos).normalize() * 3.5;
        let car =
            crate::transportation::spawn_driving_vehicle(&mut test.g, VehicleKind::Car, parked)
                .unwrap();
        let mut work = AccessBudget(APRON_WORK);
        assert_eq!(stop(&test.g, 0, &mut work).unwrap().arrival, first.arrival);
        assert!(matches!(
            stop(&test.g, 1, &mut AccessBudget(APRON_WORK - work.0)),
            Err(AccessError::WorkLimit)
        ));
        assert!(matches!(
            stop(&test.g, 1, &mut AccessBudget(APRON_WORK)),
            Err(AccessError::NoReturnLoop)
        ));
        test.tick_fast();
        let fire = fire_incident(&test.g, target).unwrap();
        let key = (fire.alarm_tick, target, fire.id);
        assert_eq!(test.g.read::<FireFleet>().roadside_lane[&key].skipped, 1);
        let apron = commissioned_apron(&test.g, station).unwrap();
        for (from, to) in [
            (apron.departure, first.arrival),
            (first.departure, apron.arrival),
        ] {
            DriveSearch::new(from, to)
                .advance(&test.g.map(), &mut AccessBudget(DISPATCH_ROUTE_WORK))
                .unwrap();
        }
        for &id in &crew {
            test.g
                .world
                .edit_human(id, |h| h.location = Location::Building(station));
        }
        staffing_changed(&test.g, station);
        let mut resumed = Simulation::decode_snapshot(&Bincode::encode(&test.g).unwrap()).unwrap();
        let mut schedule = Simulation::schedule();
        for _ in 0..=2 * RETRY_TICKS {
            test.tick_fast();
            resumed.tick(&mut schedule, []);
            if test
                .g
                .read::<FireFleet>()
                .assignments
                .contains_key(&fire.id)
            {
                break;
            }
        }
        for sim in [&test.g, &resumed] {
            assert_eq!(sim.get(car).unwrap().trans.pos, parked.pos);
            let fleet = sim.read::<FireFleet>();
            let trip = fleet.stations[&station].units[0]
                .trip
                .as_ref()
                .expect("revisit lane one");
            assert_eq!(trip.scene.arrival, first.arrival);
            assert_eq!(trip.crew, [Some(crew[0]), Some(crew[1])]);
            assert!(!fleet.roadside_lane.contains_key(&key));
        }
        assert_eq!(test.g.hashes(), resumed.hashes());
    }

    #[test]
    fn fire2_retired_alarm_clears_real_lane_progress_before_save() {
        let (mut test, _, target, _, _) = fire_on_spur(true, 1);
        assert!(crate::souls::events::offer_fixture_fire(&test.g, target));
        test.tick_fast();
        let fire = fire_incident(&test.g, target).unwrap();
        let key = (fire.alarm_tick, target, fire.id);
        assert_eq!(test.g.read::<FireFleet>().roadside_lane[&key].skipped, 1);
        let reload =
            |sim: &Simulation| Simulation::decode_snapshot(&Bincode::encode(sim).unwrap()).unwrap();
        let resumed = reload(&test.g);
        for sim in [&test.g, &resumed] {
            crate::souls::events::remove_incident(sim, target);
            let fleet = sim.read::<FireFleet>();
            assert!(!fleet.alarms.contains_key(&key));
            assert!(!fleet.routes.dispatch.contains_key(&key));
            assert!(!fleet.roadside_lane.contains_key(&key));
        }
        let mut resumed = reload(&resumed);
        let mut schedule = Simulation::schedule();
        for _ in 0..=RETRY_TICKS {
            test.tick_fast();
            resumed.tick(&mut schedule, []);
        }
        assert_eq!(test.g.hashes(), resumed.hashes());
    }

    #[test]
    fn p11_lost_crew_and_retired_alarm_do_not_exhaust_a_lane() {
        let (mut test, station, target, crew) = dense_street_fire();
        crate::souls::events::events_update(&mut test.g);
        let incident = fire_incident(&test.g, target).unwrap();
        let key = (incident.alarm_tick, target, incident.id);
        let now = elapsed_tick(&test.g);
        update_rosters(&mut test.g, now);
        let mut budget = DispatchBudget::new();
        budget.route = AccessBudget(1);
        assert!(matches!(
            prepare_trip(&test.g, key, &mut budget),
            Err(FireResponseBlocker::Route(AccessError::WorkLimit))
        ));
        test.g
            .world
            .edit_human(crew[0], |h| h.location = Location::Outside);
        for _ in 0..2 {
            assert!(prepare_trip(&test.g, key, &mut DispatchBudget::new()).is_err());
            assert!(!test.g.read::<FireFleet>().roadside_lane.contains_key(&key));
        }
        test.g.write::<FireFleet>().roadside_lane.insert(
            key,
            LaneProgress {
                skipped: 1,
                failed_lane: None,
            },
        );
        crate::souls::events::remove_incident(&test.g, target);
        assert!(!test.g.read::<FireFleet>().roadside_lane.contains_key(&key));
        assert!(test.g.read::<FireFleet>().stations[&station].units[0]
            .trip
            .is_none());
    }

    #[test]
    fn fire2_overlapping_holds_and_relief_bill_only_idle_station_time() {
        let (mut test, site, target, crew) = staffed_fire_at_alarm();
        crate::souls::events::remove_incident(&test.g, target);
        let Some(crate::SoulID::GoodsCompany(company)) = test.g.read::<BuildingInfos>().owner(site)
        else {
            panic!("missing station company");
        };
        let mut workers = crew;
        for x in [125.0, 155.0, 215.0, 285.0, 315.0, 345.0] {
            let home = test.build_house_near(vec2(x, 435.0));
            let id = seat_worker(&mut test, site, home);
            crate::tests::staff(&mut test.g, company, id);
            workers.push(id);
        }
        let relief = &workers[4..];
        let set_cover = |sim: &mut Simulation, count: usize| {
            for (index, &id) in relief.iter().enumerate() {
                sim.world.edit_human(id, |h| {
                    h.location =
                        Location::Building(if index < count { site } else { h.home.house });
                });
            }
        };
        {
            let mut fleet = test.g.write::<FireFleet>();
            let roster = &mut fleet.stations.get_mut(&site).unwrap().roster;
            for (seat, &id) in roster.iter_mut().zip(&workers) {
                *seat = Some(id);
            }
        }
        test.g
            .apply_commands([&crate::world_command::WorldCommand::SetGameTime(
                GameTime::new(Tick(5 * TICKS_PER_MINUTE)),
            )]);
        let pass = |sim: &mut Simulation, count: usize| {
            set_cover(sim, count);
            staffing_changed(sim, site);
            update_rosters(sim, elapsed_tick(sim));
        };
        let credit = |sim: &Simulation| service_station(sim, site).unwrap().overtime_ticks;
        pass(&mut test.g, 0);
        let start = credit(&test.g);
        // Two pairs wait, then only one. Both shifts are covered at tick 10.
        for i in 1..=10 {
            test.tick_fast();
            pass(
                &mut test.g,
                if i < 5 {
                    0
                } else if i < 10 {
                    2
                } else {
                    4
                },
            );
        }
        assert_eq!(credit(&test.g) - start, 10);
        let mut resumed = Simulation::decode_snapshot(&Bincode::encode(&test.g).unwrap()).unwrap();
        let mut schedule = Simulation::schedule();
        for i in 1u64..=20 {
            test.tick_fast();
            resumed.tick(&mut schedule, []);
            for sim in [&mut test.g, &mut resumed] {
                pass(sim, if i < 15 { 4 } else { 0 });
                assert_eq!(credit(sim) - start, 10 + i.saturating_sub(15));
            }
        }
        assert_eq!(test.g.hashes(), resumed.hashes());
    }

    #[test]
    fn fire2_roster_vacancy_closes_the_idle_interval() {
        let (mut test, site, target, crew) = staffed_fire_at_alarm();
        crate::souls::events::remove_incident(&test.g, target);
        test.g.apply_commands([&crate::world_command::WorldCommand::SetGameTime(
            GameTime::new(Tick(5 * TICKS_PER_MINUTE)),
        )]);
        let pass = |sim: &Simulation, staffed: bool| {
            let mut fleet = sim.write::<FireFleet>();
            let station = fleet.stations.get_mut(&site).unwrap();
            station.roster[..2].copy_from_slice(&if staffed {
                [Some(crew[0]), Some(crew[1])]
            } else {
                [None, None]
            });
            update_standby(sim, site, station, elapsed_tick(sim));
            station.overtime_ticks
        };
        pass(&test.g, true);
        // Let the initial dirty pass and the scheduled roster scan both
        // finish before opening a vacancy between scans.
        for _ in 0..3 {
            test.tick_fast();
        }
        let closed = pass(&test.g, false);
        assert_eq!(closed, 3);
        let mut resumed = Simulation::decode_snapshot(&Bincode::encode(&test.g).unwrap()).unwrap();
        let mut schedule = Simulation::schedule();
        for _ in 0..10 {
            test.tick_fast();
            resumed.tick(&mut schedule, []);
        }
        for sim in [&test.g, &resumed] {
            assert_eq!(sim.read::<FireFleet>().stations[&site].roster[..2], [None, None]);
            assert_eq!(pass(sim, true), closed);
        }
        assert_eq!(test.g.hashes(), resumed.hashes());
    }

    #[test]
    fn fire2_standby_excludes_the_call_and_restarts_at_docking() {
        let (mut test, site, _, crew) = staffed_fire_at_alarm();
        test.g
            .write::<FireFleet>()
            .stations
            .get_mut(&site)
            .unwrap()
            .roster[..2]
            .copy_from_slice(&[Some(crew[0]), Some(crew[1])]);
        test.g
            .apply_commands([&crate::world_command::WorldCommand::SetGameTime(
                GameTime::new(Tick(5 * TICKS_PER_MINUTE)),
            )]);
        reach_phase(&mut test, site, ServiceTripPhase::Boarding);
        let mut resumed = Simulation::decode_snapshot(&Bincode::encode(&test.g).unwrap()).unwrap();
        let mut schedule = Simulation::schedule();
        for _ in 0..28_000 {
            test.tick_fast();
            resumed.tick(&mut schedule, []);
            if service_station(&test.g, site).unwrap().phase.is_none() {
                break;
            }
        }
        let view = service_station(&test.g, site).unwrap();
        assert_eq!(view.returned, 1);
        for sim in [&mut test.g, &mut resumed] {
            staffing_changed(sim, site);
        }
        test.tick_fast();
        resumed.tick(&mut schedule, []);
        assert_eq!(
            service_station(&test.g, site).unwrap().overtime_ticks,
            view.overtime_ticks + 1
        );
        assert_eq!(test.g.hashes(), resumed.hashes());
    }

    #[test]
    fn p11_standby_credit_uses_the_station_trailer() {
        let (test, site) = fire_station_on_parking_loop();
        let stamp = Standby::Idle(Tick(12345));
        test.g.write::<FireFleet>().stations.get_mut(&site).unwrap().standby_credit = Some(stamp);
        let mut bytes = Vec::new();
        FireFleet::save(&test.g, &mut bytes).unwrap();
        DecodeLimits {
            buildings: test.g.map().buildings().len(),
            input_bytes: bytes.len(),
            ..DecodeLimits::current()
        }
        .scope(|| {
            let restored = FireFleet::load(&bytes).unwrap();
            assert_eq!(restored.stations[&site].standby_credit, Some(stamp));

            // End the wire exactly after the route state, before FleetExtension.
            let mut tail = bytes.as_slice();
            let _: FireFleet = Bincode::decode_bounded_prefix(&mut tail).unwrap();
            let _: RouteWork = Bincode::decode_bounded_prefix(&mut tail).unwrap();
            assert!(!tail.is_empty());
            // A save without the trailer would silently lose the stamp: refuse it.
            assert!(FireFleet::load(&bytes[..bytes.len() - tail.len()]).is_err());
        });
    }

    #[test]
    fn fire_fix_covered_station_counts_turnover_before_the_next_scan() {
        let (mut test, site, target, crew) = staffed_fire_at_alarm();
        crate::souls::events::remove_incident(&test.g, target);
        let Some(crate::SoulID::GoodsCompany(company)) = test.g.read::<BuildingInfos>().owner(site)
        else {
            panic!("missing station company");
        };
        let morning = fire_spec(&test.g.map(), site).unwrap().shift_seats() / 3;
        for (seat, x) in [125.0, 315.0].into_iter().enumerate() {
            let home = test.build_house_near(vec2(x, 435.0));
            let id = seat_worker(&mut test, site, home);
            crate::tests::staff(&mut test.g, company, id);
            let mut fleet = test.g.write::<FireFleet>();
            let roster = &mut fleet.stations.get_mut(&site).unwrap().roster;
            roster[seat] = Some(crew[seat]);
            roster[morning + seat] = Some(id);
        }
        let turnover = 8 * TICKS_PER_HOUR;
        test.g
            .apply_commands([&crate::world_command::WorldCommand::SetGameTime(
                GameTime::new(Tick(turnover - 8)),
            )]);
        // The morning pair covered the overnight crew. The evening pair
        // is missing, and this station's next visit falls after 16:00.
        staffing_changed(&test.g, site);
        for _ in 0..4 {
            test.tick_fast();
        }
        let credit = |sim: &Simulation| service_station(sim, site).unwrap().overtime_ticks;
        assert_eq!(credit(&test.g), 0);
        let mut resumed = Simulation::decode_snapshot(&Bincode::encode(&test.g).unwrap()).unwrap();
        let mut schedule = Simulation::schedule();
        for _ in 0..11 {
            test.tick_fast();
            resumed.tick(&mut schedule, []);
        }
        for sim in [&mut test.g, &mut resumed] {
            staffing_changed(sim, site);
            update_rosters(sim, elapsed_tick(sim));
            assert_eq!(credit(sim), sim.get_tick() - turnover);
        }
        assert_eq!(test.g.hashes(), resumed.hashes());
    }

    #[test]
    fn fire2_first_turnover_and_clock_edits_use_elapsed_ticks() {
        let hour = TICKS_PER_HOUR;
        let turnover = 8 * hour;
        let morning = 8 * 3600;
        assert_eq!(
            standby_window_open(morning, Tick(turnover), Tick(turnover - 1)),
            Tick(turnover - 1)
        );
        assert_eq!(
            standby_window_open(morning, Tick(turnover + 1), Tick(turnover)),
            Tick(turnover - 1)
        );
        // A city younger than the new calendar window can only credit its lifetime.
        assert_eq!(
            standby_window_open(16 * 3600, Tick(18 * hour), Tick(10)),
            Tick(0)
        );
        assert_eq!(
            standby_window_open(morning, Tick(turnover + 4), Tick(11)),
            Tick(7)
        );

        let (mut test, site, target, crew) = staffed_fire_at_alarm();
        crate::souls::events::remove_incident(&test.g, target);
        let first = fire_spec(&test.g.map(), site).unwrap().shift_seats() / 3;
        test.g
            .write::<FireFleet>()
            .stations
            .get_mut(&site)
            .unwrap()
            .roster[first..first + 2]
            .copy_from_slice(&[Some(crew[0]), Some(crew[1])]);
        let mut resumed = Simulation::decode_snapshot(&Bincode::encode(&test.g).unwrap()).unwrap();
        let mut schedule = Simulation::schedule();
        for tick in [turnover - 1, turnover, 18 * hour, turnover + 3] {
            for sim in [&mut test.g, &mut resumed] {
                sim.apply_commands([&crate::world_command::WorldCommand::SetGameTime(
                    GameTime::new(Tick(tick)),
                )]);
                staffing_changed(sim, site);
            }
            test.tick_fast();
            resumed.tick(&mut schedule, []);
            assert_eq!(test.g.hashes(), resumed.hashes());
            resumed = Simulation::decode_snapshot(&Bincode::encode(&resumed).unwrap()).unwrap();
        }
    }

    #[test]
    fn p11_midnight_standby_resumes_once_per_elapsed_tick() {
        use crate::world_command::WorldCommand;

        let (mut test, site, target, crew) = staffed_fire_at_alarm();
        crate::souls::events::remove_incident(&test.g, target);
        let evening = fire_spec(&test.g.map(), site).unwrap().shift_seats() * 2 / 3;
        {
            let mut fleet = test.g.write::<FireFleet>();
            let roster = &mut fleet.stations.get_mut(&site).unwrap().roster;
            roster[evening..evening + 2].copy_from_slice(&[Some(crew[0]), Some(crew[1])]);
        }
        let midnight = 16 * TICKS_PER_HOUR;
        test.g
            .apply_commands([&WorldCommand::SetGameTime(GameTime::new(Tick(
                midnight - 3,
            )))]);
        let credit = |sim: &Simulation| sim.read::<FireFleet>().stations[&site].overtime_ticks;
        let pass = |sim: &mut Simulation| {
            staffing_changed(sim, site);
            let now = elapsed_tick(sim);
            update_rosters(sim, now);
        };
        pass(&mut test.g);
        let before = credit(&test.g);
        let mut resumed: Simulation = Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap();
        let mut schedule = Simulation::schedule();
        for _ in 0..10 {
            test.tick_fast();
            resumed.tick(&mut schedule, []);
            pass(&mut test.g);
            pass(&mut resumed);
            assert_eq!(
                credit(&test.g) - before,
                test.g.get_tick().saturating_sub(midnight)
            );
            assert_eq!(credit(&resumed), credit(&test.g));
            if test.g.get_tick() == midnight + 2 {
                resumed = Bincode::decode(&Bincode::encode(&resumed).unwrap()).unwrap();
            }
        }
        assert_eq!(test.g.hashes(), resumed.hashes());
    }

    /// HOTFIX-J review: an early arrival needs no hold-over. The morning pair,
    /// already indoors at the turnover, keeps its official window; the
    /// overnight crew is not extended and the call is answered on time.
    #[test]
    fn p9_hotfix_161j_an_early_arrival_needs_no_hold_over() {
        use crate::souls::desire::{Work, WorkKind};
        use crate::souls::human::spawn_human;
        use crate::transportation::Location;
        use prototypes::GameTime;

        let (mut test, station, target, crew) = staffed_fire_at_alarm();
        let crate::SoulID::GoodsCompany(company) =
            test.g.read::<BuildingInfos>().owner(station).unwrap()
        else {
            panic!("the fixture station must have an owner");
        };
        // A hired morning pair, already indoors before the turnover.
        let mut morning = Vec::new();
        for x in [185.0, 255.0] {
            let home = test.build_house_near(vec2(x, 435.0));
            let worker = spawn_human(&mut test.g, home).unwrap();
            test.g.world.edit_human(worker, |human| {
                human.work = Some(Work::new(station, WorkKind::Worker, 0.0));
                human.location = Location::Building(station);
                human.decision.wait = 100;
            });
            crate::tests::staff(&mut test.g, company, worker);
            morning.push(worker);
        }
        {
            let mut fleet = test.g.write::<FireFleet>();
            let roster = &mut fleet.stations.get_mut(&station).unwrap().roster;
            roster[0] = Some(crew[0]);
            roster[1] = Some(crew[1]);
            roster[4] = Some(morning[0]);
            roster[5] = Some(morning[1]);
        }
        test.g.apply_commands([&crate::world_command::WorldCommand::SetGameTime(
            GameTime::new(Tick(5 * prototypes::TICKS_PER_MINUTE)),
        )]);
        // The wall clock jumped backwards onto the turnover, so the roster
        // pass scheduled from the fixture's later time is not due: wake it
        // for this station the way a roster edit would, and let the dispatch
        // pass run again at the earlier wall clock.
        {
            let mut fleet = test.g.write::<FireFleet>();
            fleet.roster_dirty.insert(station);
            fleet.dispatch_at = Tick(0);
        }
        // The fixture's clock ran past the pair's official window, so put the
        // already-hired pair back indoors at the rewound turnover the way the
        // scenario intends.
        for worker in &morning {
            test.g.world.edit_human(*worker, |human| {
                human.location = Location::Building(station);
                human.decision.wait = u8::MAX;
            });
        }
        // Let the woken roster pass run once, then read the turnover window
        // before the dispatch pass walks the relieved pair out to its truck.
        for _ in 0..prototypes::TICKS_PER_MINUTE {
            test.tick_fast();
            if !test.g.read::<FireFleet>().roster_dirty.contains(&station) {
                break;
            }
        }
        assert!(
            !test.g.read::<FireFleet>().roster_dirty.contains(&station),
            "the woken roster pass never ran"
        );
        let spec = fire_spec(&test.g.map(), station).unwrap();
        let daytime = test.g.read::<GameTime>().daytime;
        let roster = test.g.read::<FireFleet>().stations[&station].roster.clone();
        for &worker in &crew {
            let seat = roster.iter().position(|s| *s == Some(worker)).unwrap();
            let human = test.g.get(worker).unwrap();
            assert_eq!(
                human.work.as_ref().unwrap().work_inter,
                shift(seat, &spec, &daytime),
                "an early arrival must not extend the overnight window"
            );
        }
        // ...and the call is answered by the pair already indoors.
        let mut assigned = false;
        for _ in 0..3000 {
            test.tick_fast();
            let phase = crate::souls::service_dispatch::service_station(&test.g, station)
                .unwrap()
                .phase;
            if matches!(
                phase,
                Some(ServiceTripPhase::Boarding | ServiceTripPhase::Outbound)
            ) {
                assigned = true;
                break;
            }
        }
        assert!(
            assigned,
            "the early pair did not cover the turnover: {:?}",
            crate::souls::service_dispatch::fire_response_blocker(&test.g, target)
        );
    }

    /// The hold-over minutes fall outside the official window and account as
    /// overtime; on-window minutes do not.
    #[test]
    fn p9_hotfix_161j_holdover_minutes_account_as_overtime() {
        let (test, station, _target, crew) = staffed_fire_at_alarm();
        // Seat the fixture crew on the overnight shift deterministically.
        {
            let mut fleet = test.g.write::<FireFleet>();
            let roster = &mut fleet.stations.get_mut(&station).unwrap().roster;
            roster[0] = Some(crew[0]);
            roster[1] = Some(crew[1]);
        }
        let spec = fire_spec(&test.g.map(), station).unwrap();
        let apron = test.g.read::<FireFleet>().stations[&station].apron().clone();
        let trip = Trip {
            site: station,
            incident: 0,
            position: vec3(0.0, 0.0, 0.0),
            scene: apron,
            scene_reserved: false,
            crew: [Some(crew[0]), Some(crew[1])],
            phase: ServiceTripPhase::Outbound,
            phase_since: Tick(0),
            last_progress: Tick(0),
            last_positions: [vec3(0.0, 0.0, 0.0); 3],
            outbound: None,
            inbound: None,
            graph: None,
            failed: false,
            suppressed: false,
            hold_reported: false,
            retry_at: Tick(0),
        };
        let fleet = test.g.read::<FireFleet>();
        let station_ref = &fleet.stations[&station];
        // 08:05 — five minutes past the overnight turnover: those minutes
        // fall outside the official window and must account as overtime.
        let over = overtime_after_wake(
            station_ref,
            &spec,
            &trip,
            Tick(5 * prototypes::TICKS_PER_MINUTE),
            5 * prototypes::TICKS_PER_MINUTE,
        );
        assert!(over > 0, "hold-over minutes must account as overtime");
        // 07:30 the next morning (+23.5 h) — inside the overnight window:
        // no overtime.
        let inside = overtime_after_wake(
            station_ref,
            &spec,
            &trip,
            Tick(1410 * prototypes::TICKS_PER_MINUTE),
            5 * prototypes::TICKS_PER_MINUTE,
        );
        assert_eq!(inside, 0, "on-window minutes are not overtime");
    }

    /// HOTFIX-J-f3: an idle late handoff accrues standby overtime. The
    /// overnight crew holds past its 08:00 turnover while no replacement pair
    /// has arrived; with no call to answer, those hold-over minutes must still
    /// account as overtime.
    #[test]
    fn p9_hotfix_161j_f3_idle_late_handoff_accrues_standby_overtime() {
        use crate::souls::events::remove_incident;
        use crate::world_command::WorldCommand;

        let (mut test, station, target, crew) = staffed_fire_at_alarm();
        // No call to answer: the crew stays idle at the station.
        remove_incident(&test.g, target);
        {
            let mut fleet = test.g.write::<FireFleet>();
            let roster = &mut fleet.stations.get_mut(&station).unwrap().roster;
            roster[0] = Some(crew[0]);
            roster[1] = Some(crew[1]);
        }
        // 08:05 — five minutes past the overnight turnover; no replacement
        // pair has arrived, so the seat holds over while idle.
        test.g.apply_commands([&WorldCommand::SetGameTime(prototypes::GameTime::new(
            Tick(5 * prototypes::TICKS_PER_MINUTE),
        ))]);
        let baseline = test.g.read::<FireFleet>().stations[&station].overtime_ticks;
        for _ in 0..3 * prototypes::TICKS_PER_MINUTE {
            test.tick_fast();
        }
        let after = test.g.read::<FireFleet>().stations[&station].overtime_ticks;
        assert!(
            after > baseline,
            "idle hold-over must accrue standby overtime ({baseline} -> {after})"
        );
    }

    /// HOTFIX-J fallback: standby overtime counts ELAPSED standby time. Extra
    /// roster passes — a dirty roster reprocessed a tick later — must not
    /// inflate the total beyond the ticks that actually elapsed.
    #[test]
    fn p9_hotfix_0161j_fallback_standby_overtime_counts_elapsed_standby_time() {
        use crate::souls::events::remove_incident;
        use crate::world_command::WorldCommand;

        let (mut test, station, target, crew) = staffed_fire_at_alarm();
        // No call to answer: the crew stays idle at the station.
        remove_incident(&test.g, target);
        {
            let mut fleet = test.g.write::<FireFleet>();
            let roster = &mut fleet.stations.get_mut(&station).unwrap().roster;
            roster[0] = Some(crew[0]);
            roster[1] = Some(crew[1]);
        }
        // 08:05 — five minutes past the overnight turnover; no replacement
        // pair has arrived, so the seat holds over while idle.
        test.g.apply_commands([&WorldCommand::SetGameTime(
            prototypes::GameTime::new(Tick(5 * prototypes::TICKS_PER_MINUTE)),
        )]);
        let overtime = |g: &Simulation| g.read::<FireFleet>().stations[&station].overtime_ticks;
        // The first pass establishes the standby baseline: the elapsed
        // standby time since the seat's window opened.
        staffing_changed(&test.g, station);
        test.tick_fast();
        let start = test.g.get_tick();
        let base = overtime(&test.g);
        // Run a window, dirtying the roster along the way to force extra
        // passes on top of the scheduled ones.
        for i in 0..7 * prototypes::TICKS_PER_MINUTE {
            test.tick_fast();
            if i % 11 == 3 {
                staffing_changed(&test.g, station);
            }
        }
        // The final pass credits every elapsed tick since the baseline.
        staffing_changed(&test.g, station);
        test.tick_fast();
        let end = test.g.get_tick();
        let total = overtime(&test.g);
        assert_eq!(
            total - base,
            end - start,
            "standby overtime must count elapsed standby time, not roster visits"
        );
    }

    #[test]
    fn fire2_removing_released_scene_road_preserves_success() {
        let (mut test, station, target, _, road) = fire_on_spur(false, 1);
        assert!(crate::souls::events::offer_fixture_fire(&test.g, target));
        reach_phase(&mut test, station, ServiceTripPhase::Returning);
        let (truck, lane) = {
            let fleet = test.g.read::<FireFleet>();
            let unit = &fleet.stations[&station].units[0];
            let trip = unit.trip.as_ref().unwrap();
            assert!(!trip.failed && !trip.scene_reserved);
            (unit.truck, unit.apron.arrival.lane)
        };
        for _ in 0..28_000 {
            if test.g.world.vehicles[truck]
                .it
                .get_travers()
                .is_some_and(|t| t.kind == TraverseKind::Lane(lane))
            {
                break;
            }
            test.tick_fast();
        }
        assert_eq!(
            test.g.world.vehicles[truck].it.get_travers().unwrap().kind,
            TraverseKind::Lane(lane)
        );
        assert_eq!(
            service_station(&test.g, station).unwrap().phase,
            Some(ServiceTripPhase::Returning)
        );
        test.g
            .apply_commands([&crate::world_command::WorldCommand::MapRemoveRoad(road)]);
        assert!(test.g.map().get(road).is_none());
        let mut resumed = Simulation::decode_snapshot(&Bincode::encode(&test.g).unwrap()).unwrap();
        let outcome = |sim: &Simulation| {
            let fleet = sim.read::<FireFleet>();
            let station = &fleet.stations[&station];
            (
                station.returned,
                station.recovered,
                fleet.events().copied().collect::<Vec<_>>(),
            )
        };
        assert_eq!(test.g.hashes(), resumed.hashes());
        let mut schedule = Simulation::schedule();
        for _ in 0..28_000 {
            test.tick_fast();
            resumed.tick(&mut schedule, []);
            if service_station(&test.g, station).unwrap().phase.is_none() {
                break;
            }
        }
        let (returned, recovered, events) = outcome(&test.g);
        assert_eq!((returned, recovered), (1, 0));
        assert_eq!(events.last().unwrap().kind, FireResponseEventKind::Returned);
        assert_eq!(outcome(&test.g), outcome(&resumed));
        assert_eq!(test.g.hashes(), resumed.hashes());
    }

    #[test]
    fn p9_hotfix_0161j_fallback_station_bay_sweep_outside_envelope_is_not_corridored() {
        let (mut test, station) = fire_station_on_parking_loop();
        let apron = test.g.read::<FireFleet>().stations[&station].apron().clone();
        let mut bad = apron.clone();
        // One sweep point far beyond the envelope, across the street and out
        // of any lane corridor.
        bad.arrival_sweep[8].y += 200.0;
        {
            let map = test.g.map();
            assert!(
                validate_apron(&map, &apron, false, false).is_ok(),
                "the fixture apron must validate as a station bay"
            );
            assert!(
                validate_apron(&map, &bad, false, false).is_err(),
                "a station bay sweep outside its envelope must fail without the roadside corridor"
            );
        }
        // Control: the healthy save keeps the station's frontage claim.
        let healthy: Simulation = Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap();
        assert!(
            healthy
                .map()
                .service_frontage_keys()
                .any(|key| key.1 == station),
            "control: the healthy apron claims its frontage"
        );
        {
            let mut fleet = test.g.write::<FireFleet>();
            let station = fleet.stations.get_mut(&station).unwrap();
            for unit in &mut station.units {
                let mut bad = unit.apron.clone();
                bad.arrival_sweep[8].y += 200.0;
                unit.apron = bad;
            }
        }
        assert!(Simulation::decode_snapshot(&Bincode::encode(&test.g).unwrap()).is_err());
    }

    #[test]
    fn p9b_staff_a_roster_from_a_larger_prototype_is_off_duty_then_resized() {
        let (mut test, station) = fire_station_on_parking_loop();
        let company = power_and_hire(&mut test, station);
        let home = test.build_house_near(vec2(185.0, 435.0));
        let worker = seat_worker(&mut test, station, home);
        test.g.world.companies[company].workers.0 = vec![worker];
        crate::tests::reseat(&test.g);
        // The save came from a station with three crews a shift: seat 18 is a
        // relief seat there, and past the end of the stock roster.
        {
            let mut fleet = test.g.write::<FireFleet>();
            let roster = &mut fleet.stations.get_mut(&station).unwrap().roster;
            roster.resize(20, None);
            roster[18] = Some(worker);
        }
        // Nothing resizes the roster yet; the stock prototype must not panic on it.
        assert_eq!(service_station(&test.g, station).unwrap().crew.len(), 20);
        let bytes = Bincode::encode(&test.g).unwrap();
        let restored = Simulation::decode_snapshot(&bytes).unwrap();
        // Loading seats the roster by the prototype in force.
        assert_eq!(service_station(&restored, station).unwrap().crew.len(), 14);
    }

    #[test]
    fn p9b_staff_a_lost_bay_comes_back_when_the_frontage_is_edited() {
        if !crate::tests::in_prototype_fixture_process(
            module_path!(),
            "p9b_staff_a_lost_bay_comes_back_when_the_frontage_is_edited",
        ) {
            return;
        }
        let TwoCrewStation { mut test, station, .. } = two_crew_station();
        let units = |test: &crate::tests::TestCtx| test.g.read::<FireFleet>().stations[&station].units.len();
        assert_eq!(units(&test), 2);
        // A road edit made the second bay fail to reanchor; it was given up.
        release_units_from(&mut test.g, station, 1);
        assert_eq!(units(&test), 1);
        let road = test.g.read::<FireFleet>().stations[&station].apron().road;
        test.g.write::<FireFleet>().changed_aprons.insert(road, None);
        reconcile_idle_aprons(&mut test.g);
        assert_eq!(units(&test), 2, "the frontage has room again");
        let fleet = test.g.read::<FireFleet>();
        let trucks: Vec<_> = fleet.stations[&station].units.iter().map(|unit| unit.truck).collect();
        assert!(trucks.iter().all(|&truck| test.g.get(truck).is_some()));
        assert_ne!(trucks[0], trucks[1]);
        drop(fleet);
        let bytes = Bincode::encode(&test.g).unwrap();
        Simulation::decode_snapshot(&bytes).unwrap();
    }

    // ---- Ported from the pre-split fire monolith (INT-C1): P12-E1 response history,
    // tram-sweep interaction and dispatch recheck tests. ----

    fn arrivals(sim: &Simulation, incident: u64) -> Vec<Tick> {
        sim.read::<FireFleet>()
            .events()
            .filter(|e| e.incident == incident && e.kind == FireResponseEventKind::Arrived)
            .map(|e| e.tick)
            .collect()
    }

    fn page_history(sim: &Simulation) {
        for _ in 0..64 {
            let mut meter = crate::info_views::WorkMeter::new(crate::info_views::Work::uniform(256));
            sim.maintain_regional_views(sim.info_view_stamp(), &mut meter);
            if !sim.fire_history().unwrap().paging {
                return;
            }
        }
        panic!("fire history paging did not finish");
    }

    /// Coordinator row E: a replacement arrival after a failed crew. The first arrival
    /// is the only provable one; its row leaves the saved tail before the reload, and
    /// the replacement the dispatcher sends after the reload must not certify anything.
    #[test]
    fn p12_e1_fire_replacement_after_evicted_arrival() {
        use crate::info_views::fields::RegionalMode;
        use prototypes::{TICKS_PER_HOUR, TICKS_PER_MINUTE};

        const WINDOW: u64 = 24 * TICKS_PER_HOUR;
        let (mut test, station, target, crew) = staffed_fire_at_alarm();
        test.g.set_regional_modes(&[RegionalMode::Fire]);
        test.g.set_info_observation(true);
        let mut working = false;
        for _ in 0..28_000 {
            crate::souls::events::hold_fixture_fire(&test.g, target);
            test.tick_fast();
            working = service_station(&test.g, station).unwrap().phase == Some(ServiceTripPhase::Working);
            if working {
                break;
            }
        }
        assert!(working, "the first crew reaches the fire");
        let incident = fire_incident(&test.g, target).unwrap();
        let first = arrivals(&test.g, incident.id);
        assert_eq!(first.len(), 1);
        let first_duration = first[0].0 - incident.alarm_tick.0;
        let live = test.g.fire_history().unwrap();
        assert_eq!(live.verified_arrivals, 1);
        assert_eq!(live.p50_ticks, Some(first_duration));

        // The failure is real: a responder leaves the door and the dispatcher releases the
        // crew. Once it is flagged, the first arrival leaves the retained tail.
        test.g.world.edit_human(crew[0], |human| human.trans.pos.y += 5.0);
        // A working crew sleeps between checks, so the dispatcher learns of the
        // displaced responder at its next wake, not on the next tick.
        for _ in 0..2 * TICKS_PER_MINUTE {
            test.tick_fast();
            let fleet = test.g.read::<FireFleet>();
            if fleet.stations[&station].units[0].trip.as_ref().is_some_and(|trip| trip.failed) {
                break;
            }
        }
        {
            let now = elapsed_tick(&test.g);
            let mut fleet = test.g.write::<FireFleet>();
            let trip = fleet.stations.get_mut(&station).unwrap().units[0].trip.take().unwrap();
            assert!(trip.failed, "the displaced responder fails the crew");
            for _ in 0..HISTORY_LIMIT {
                fleet.record(station, &trip, now, FireResponseEventKind::Held);
            }
            fleet.stations.get_mut(&station).unwrap().units[0].trip = Some(trip);
        }
        let mut recovered = false;
        for _ in 0..28_000 {
            crate::souls::events::hold_fixture_fire(&test.g, target);
            test.tick_fast();
            recovered = service_station(&test.g, station).unwrap().recovered == 1;
            if recovered {
                break;
            }
        }
        let trace = |sim: &Simulation| {
            let fleet = sim.read::<FireFleet>();
            let rows: Vec<_> = fleet.events().map(|e| (e.tick.0, e.kind)).skip(fleet.events().count().saturating_sub(6)).collect();
            let fires: Vec<_> = sim.read::<crate::souls::events::Fires>().events_since(0).map(|e| (e.tick.0, e.kind)).collect();
            format!("now {} station {:?} rows {rows:?} fires {fires:?}", elapsed_tick(sim).0, service_station(sim, station))
        };
        assert!(recovered, "the failed crew is recovered: {}", trace(&test.g));
        assert!(
            fire_incident(&test.g, target).is_some_and(|fire| fire.id == incident.id),
            "the fire still burns: {}",
            trace(&test.g)
        );
        assert!(arrivals(&test.g, incident.id).is_empty());

        let mut reopened: Simulation = Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap();
        reopened.set_info_observation(true);
        reopened.set_regional_modes(&[RegionalMode::Fire]);
        let epoch = elapsed_tick(&reopened).0;
        assert_eq!(reopened.fire_history().unwrap().verified_arrivals, 0);

        let mut schedule = Simulation::schedule();
        let mut second = None;
        for _ in 0..60_000 {
            crate::souls::events::hold_fixture_fire(&test.g, target);
            crate::souls::events::hold_fixture_fire(&reopened, target);
            test.tick_fast();
            reopened.tick(&mut schedule, []);
            if let [tick] = arrivals(&reopened, incident.id)[..] {
                second = Some(tick);
                break;
            }
        }
        let second = second.unwrap_or_else(|| {
            panic!(
                "the dispatcher sends a replacement after the reload: {} / source {}",
                trace(&reopened),
                trace(&test.g)
            )
        });
        assert!(second.0 > epoch);
        assert_eq!(arrivals(&test.g, incident.id), [second]);

        // Live, the incident keeps its first arrival; the replacement is not a second one.
        let source = test.g.fire_history().unwrap();
        assert_eq!(source.verified_arrivals, 1);
        assert_eq!(source.p50_ticks, Some(first_duration));
        assert_eq!(source.p95_ticks, Some(first_duration));

        // After the reload the first arrival is unprovable: the replacement renews the
        // gap, and the history is partial until that gap leaves the 24-hour window.
        page_history(&reopened);
        let history = reopened.fire_history().unwrap();
        assert_eq!((history.verified_arrivals, history.p50_ticks, history.p95_ticks), (0, None, None));
        assert!(!history.complete);
        let at = |sim: &Simulation, tick: u64| {
            let now = elapsed_tick(sim).0;
            sim.write::<prototypes::GameTime>().tick = Tick(sim.get_tick() + tick.saturating_sub(now));
            page_history(sim);
            sim.fire_history().unwrap()
        };
        assert!(
            !at(&reopened, epoch + WINDOW + 1).complete,
            "the replacement renewed the gap after the epoch"
        );
        assert!(!at(&reopened, second.0 + WINDOW).complete);
        let flipped = at(&reopened, second.0 + WINDOW + 1);
        assert!(flipped.complete && !flipped.paging);
        assert_eq!((flipped.verified_arrivals, flipped.p50_ticks), (0, None));
    }

    /// An incident already burning at the epoch is bound to the retained tail: a tail that
    /// covers its whole life proves its first arrival (or that none has happened yet).
    #[test]
    fn p12_e1_fire_epoch_binds_active_incidents_to_the_retained_tail() {
        use crate::info_views::fields::RegionalMode;

        let (mut test, station, target, _) = staffed_fire_at_alarm();
        for _ in 0..8 {
            test.tick_fast();
            if fire_incident(&test.g, target).is_some() {
                break;
            }
        }
        let incident = fire_incident(&test.g, target).unwrap();
        assert!(incident.alarm_tick.0 > 0, "an older row can precede the alarm");
        {
            // One older response keeps the retained tail from starting inside the incident.
            let mut fleet = test.g.write::<FireFleet>();
            fleet.history.push_front(FireResponseEvent {
                station,
                site: target,
                incident: 0,
                position: Vec3::ZERO,
                tick: Tick(0),
                kind: FireResponseEventKind::Held,
            });
        }
        let mut working = false;
        for _ in 0..28_000 {
            crate::souls::events::hold_fixture_fire(&test.g, target);
            test.tick_fast();
            working = service_station(&test.g, station).unwrap().phase == Some(ServiceTripPhase::Working);
            if working {
                break;
            }
        }
        assert!(working);
        let arrival = arrivals(&test.g, incident.id);
        assert_eq!(arrival.len(), 1);

        // Observation starts with the fire burning and its arrival already in the tail.
        test.g.set_info_observation(true);
        test.g.set_regional_modes(&[RegionalMode::Fire]);
        let history = test.g.fire_history().unwrap();
        assert_eq!(history.verified_arrivals, 1, "the tail proves the first arrival");
        assert_eq!(history.p50_ticks, Some(arrival[0].0 - incident.alarm_tick.0));
        assert!(history.paging, "the rest of the tail is still being read");
        page_history(&test.g);
        assert_eq!(test.g.fire_history().unwrap().verified_arrivals, 1);

        // With nothing retained about it yet, a fire that starts burning before the epoch
        // still has a provable first arrival.
        let (mut test, station, target, _) = staffed_fire_at_alarm();
        crate::souls::events::events_update(&mut test.g);
        let incident = fire_incident(&test.g, target).unwrap();
        test.g.set_info_observation(true);
        test.g.set_regional_modes(&[RegionalMode::Fire]);
        let mut working = false;
        for _ in 0..28_000 {
            crate::souls::events::hold_fixture_fire(&test.g, target);
            test.tick_fast();
            working = service_station(&test.g, station).unwrap().phase == Some(ServiceTripPhase::Working);
            if working {
                break;
            }
        }
        assert!(working);
        let arrival = arrivals(&test.g, incident.id)[0];
        let history = test.g.fire_history().unwrap();
        assert_eq!(history.verified_arrivals, 1);
        assert_eq!(history.p50_ticks, Some(arrival.0 - incident.alarm_tick.0));
    }

    /// A second fire at the same site is its own incident: its arrival is bound by ID, and
    /// the first fire's retained rows cannot stand in for it after a reload.
    #[test]
    fn p12_e1_fire_second_incident_at_one_site_binds_by_id_after_reload() {
        use crate::info_views::fields::RegionalMode;

        let (mut test, station, target, _) = staffed_fire_at_alarm();
        test.g.set_regional_modes(&[RegionalMode::Fire]);
        test.g.set_info_observation(true);
        let mut working = false;
        for _ in 0..28_000 {
            crate::souls::events::hold_fixture_fire(&test.g, target);
            test.tick_fast();
            working = service_station(&test.g, station).unwrap().phase == Some(ServiceTripPhase::Working);
            if working {
                break;
            }
        }
        assert!(working);
        let first = fire_incident(&test.g, target).unwrap();
        let first_arrival = arrivals(&test.g, first.id)[0];
        let first_duration = first_arrival.0 - first.alarm_tick.0;
        assert_eq!(test.g.fire_history().unwrap().verified_arrivals, 1);

        // The first fire ends and its rows leave the retained tail.
        crate::souls::events::remove_incident(&test.g, target);
        {
            let now = elapsed_tick(&test.g);
            let mut fleet = test.g.write::<FireFleet>();
            let trip = fleet.stations.get_mut(&station).unwrap().units[0].trip.take().unwrap();
            for _ in 0..HISTORY_LIMIT {
                fleet.record(station, &trip, now, FireResponseEventKind::Held);
            }
            fleet.stations.get_mut(&station).unwrap().units[0].trip = Some(trip);
        }
        assert!(arrivals(&test.g, first.id).is_empty());

        // The same building burns again.
        test.tick_fast();
        assert!(crate::souls::events::offer_fixture_fire(&test.g, target));
        let mut second = None;
        for _ in 0..16 {
            test.tick_fast();
            second = fire_incident(&test.g, target).filter(|fire| fire.id != first.id);
            if second.is_some() {
                break;
            }
        }
        let second = second.expect("the site burns a second time");

        let mut reopened: Simulation = Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap();
        reopened.set_info_observation(true);
        reopened.set_regional_modes(&[RegionalMode::Fire]);
        let mut schedule = Simulation::schedule();
        let mut arrived = None;
        for _ in 0..60_000 {
            crate::souls::events::hold_fixture_fire(&test.g, target);
            crate::souls::events::hold_fixture_fire(&reopened, target);
            test.tick_fast();
            reopened.tick(&mut schedule, []);
            if let [tick] = arrivals(&reopened, second.id)[..] {
                arrived = Some(tick);
                break;
            }
        }
        let arrived = arrived.unwrap_or_else(|| panic!("the second crew never arrived"));
        let second_duration = arrived.0 - second.alarm_tick.0;

        // Live, both incidents were certified once each, by their own alarm.
        let source = test.g.fire_history().unwrap();
        assert_eq!(source.verified_arrivals, 2);
        assert_eq!(source.p50_ticks, Some(first_duration.min(second_duration)));
        assert_eq!(source.p95_ticks, Some(first_duration.max(second_duration)));

        // After the reload the first fire is gone; the second one is read from its own alarm.
        page_history(&reopened);
        let history = reopened.fire_history().unwrap();
        assert_eq!(history.verified_arrivals, 1);
        assert_eq!(history.p50_ticks, Some(second_duration));
        assert_eq!(history.p95_ticks, Some(second_duration));
    }

    /// A save whose response history cannot have been written by the game is refused
    /// with an error, never by aborting the process.
    #[test]
    fn p12_e1_fire_history_refuses_rows_the_game_cannot_have_written() {
        let (mut test, station) = fire_station_on_parking_loop();
        test.g.write::<prototypes::GameTime>().tick.0 += 1_000;
        let now = elapsed_tick(&test.g);
        let row = |incident, tick: u64, position| FireResponseEvent {
            station,
            site: station,
            incident,
            position,
            tick: Tick(tick),
            kind: FireResponseEventKind::Held,
        };
        let reopens = |sim: &Simulation| Bincode::decode::<Simulation>(&Bincode::encode(sim).unwrap()).is_ok();
        let set = |sim: &Simulation, rows: &[FireResponseEvent]| {
            let mut fleet = sim.write::<FireFleet>();
            fleet.history = rows.iter().copied().collect();
            fleet.response_written = rows.len() as u64;
        };
        assert!(reopens(&test.g));
        set(&test.g, &[row(1, 400, Vec3::ZERO), row(2, 500, Vec3::ZERO)]);
        assert!(reopens(&test.g), "ordered rows with live incidents reopen");
        set(&test.g, &[row(0, 400, Vec3::ZERO)]);
        assert!(!reopens(&test.g), "incident 0 is never issued");
        set(&test.g, &[row(1, now.0 + 1, Vec3::ZERO)]);
        assert!(!reopens(&test.g), "a row cannot come from the future");
        set(&test.g, &[row(1, 500, Vec3::ZERO), row(2, 400, Vec3::ZERO)]);
        assert!(!reopens(&test.g), "rows are written in time order");
        set(&test.g, &[row(1, 400, Vec3::new(f32::NAN, 0.0, 0.0))]);
        assert!(!reopens(&test.g), "positions are finite");
    }

    #[test]
    fn p8_tram_spine_fire_crew_retries_blocked_dispatch_and_edit_recovery() {
        use crate::map::{LanePatternBuilder, RoadSegmentKind, TurnKind};
        use crate::map_dynamic::transit::TramTransit;
        use crate::transportation::tram_grant::{pedestrian_placement_clear, pedestrian_recovery_position};

        let (mut test, station, _, _) = staffed_fire_at_alarm();
        let sim = &mut test.g;
        let (turn, blocked) = {
            let mut map = sim.map_mut();
            let [a, b, c] = [120.0, 250.0, 380.0].map(|x| map.add_intersection(vec3(x, 220.0, 10.0)));
            let pattern = LanePatternBuilder::tram(0).unwrap();
            let west = map.connect(a, b, &pattern, RoadSegmentKind::Straight).unwrap();
            let east = map.connect(b, c, &pattern, RoadSegmentKind::Straight).unwrap();
            map.finalize_import(&[a, b, c], &[west, east]);
            let turn = map.intersections()[b].turns().find(|turn| turn.kind == TurnKind::Tram).unwrap();
            (turn.id, turn.points.first() + Vec3::Z * 3.5)
        };
        let truck = {
            let mut fleet = sim.write::<FireFleet>();
            let station = fleet.stations.get_mut(&station).unwrap();
            station.units[0].apron.door = blocked;
            station.units[0].truck
        };
        let claim = VehicleID::default();
        sim.write::<TramTransit>().grants.reserve_fixture(&sim.map(), claim, turn, 0);
        assert!(!pedestrian_placement_clear(&sim.resources, blocked));
        crate::souls::events::events_update(sim);
        dispatch_fire(sim);
        let crew = sim.read::<FireFleet>().stations[&station].units[0].trip.as_ref().unwrap().crew;
        assert!(crew.into_iter().flatten().all(|id| sim.get(id).unwrap().location == Location::Building(station)));

        sim.write::<TramTransit>().grants.release_all(claim);
        // The wake-scheduled trip system advances with the clock: give the
        // response its next tick before the trip pass runs.
        sim.write::<crate::GameTime>().tick.0 += 1;
        advance_fire_trips(sim);
        assert!(crew.into_iter().flatten().all(|id| sim.get(id).unwrap().location == Location::Outside));

        for id in crew.into_iter().flatten() {
            board(sim, truck, id);
        }
        sim.write::<FireFleet>().stations.get_mut(&station).unwrap().units[0].apron.pocket = blocked;
        sim.write::<TramTransit>().grants.reserve_fixture(&sim.map(), claim, turn, 0);
        let apron = commissioned_apron(sim, station).unwrap();
        assert!((0..2).all(|seat| pedestrian_recovery_position(&sim.resources, pocket(&apron, seat)).is_none()));
        assert!(recover_edited_truck(sim, truck));
        assert!(crew.into_iter().flatten().all(|id| sim.get(id).unwrap().location == Location::Vehicle(truck)));
        sim.write::<TramTransit>().grants.release_all(claim);
        advance_fire_trips(sim);
        assert!(crew.into_iter().flatten().all(|id| sim.get(id).unwrap().location == Location::Outside));
    }

    /// HOTFIX-J item 1: every invalid persisted scene goes through ONE drop
    /// path — active, released and reserved alike — and each bound truck and
    /// crew recovers regardless of the rejected geometry. A response saved
    /// while Parking keeps walking: the bay it was headed to no longer
    /// validates, so the drop flags the trip failed, clears the parking
    /// target and the truck walks home on a fresh route instead of waiting
    /// on the rejected bay; the recovered station then takes a new call.
    #[test]
    fn p9_hotfix_0161j_item1_dropped_parking_scene_walks_home_and_redispatches() {
        use crate::souls::events::{hold_fixture_fire, offer_fixture_fire, remove_incident};

        let (mut test, station, target, _crew) = dense_street_fire();

        // Drive the roadside response into the parking phase at the stop.
        let mut parked = false;
        for _ in 0..28_000 {
            hold_fixture_fire(&test.g, target);
            test.tick_fast();
            parked = test
                .g
                .read::<FireFleet>()
                .stations[&station]
                .units[0]
                .trip
                .as_ref()
                .is_some_and(|trip| trip.phase == ServiceTripPhase::Parking);
            if parked {
                break;
            }
        }
        assert!(
            parked,
            "the roadside response never reaches the parking phase"
        );
        let crew = test
            .g
            .read::<FireFleet>()
            .stations[&station]
            .units[0]
            .trip
            .as_ref()
            .unwrap()
            .crew;

        // Shift the recorded bay away from the arrival endpoint: the sweep no
        // longer validates, so the scene drops — the save must still load.
        {
            let mut fleet = test.g.write::<FireFleet>();
            let trip = fleet
                .stations
                .get_mut(&station)
                .unwrap()
                .units[0]
                .trip
                .as_mut()
                .unwrap();
            trip.scene.bay.pos.x += 50.0;
        }
        let bytes = Bincode::encode(&test.g).unwrap();
        test.g = Simulation::decode_snapshot(&bytes)
            .expect("a dropped scene must not refuse the save");
        {
            let fleet = test.g.read::<FireFleet>();
            let trip = fleet
                .stations[&station]
                .units[0]
                .trip
                .as_ref()
                .expect("the dropped trip survives the load");
            assert_eq!(trip.phase, ServiceTripPhase::Returning);
            assert!(!trip.scene_reserved);
            assert!(trip.failed, "the dropped scene flags the trip failed");
        }
        remove_incident(&test.g, target);

        // Continue from the actual lane without using the rejected bay.
        let mut home = false;
        for _ in 0..28_000 {
            test.tick_fast();
            home = test
                .g
                .read::<FireFleet>()
                .stations[&station]
                .units[0]
                .trip
                .is_none();
            if home {
                break;
            }
        }
        assert!(
            home,
            "the truck never walks home after its scene was dropped"
        );
        assert_eq!(
            test.g.read::<FireFleet>().stations[&station].recovered, 1
        );
        assert!(
            crew
                .into_iter()
                .flatten()
                .all(|id| test.g.get(id).unwrap().location == Location::Building(station)),
            "the crew walks home with the truck"
        );

        // The recovered station takes a new call.
        offer_fixture_fire(&mut test.g, target);
        test.tick_fast();
        let incident = fire_incident(&test.g, target)
            .expect("the new call is live")
            .id;
        let mut dispatched = false;
        for _ in 0..28_000 {
            test.tick_fast();
            dispatched = test
                .g
                .read::<FireFleet>()
                .stations[&station]
                .units[0]
                .trip
                .as_ref()
                .is_some_and(|trip| trip.incident == incident);
            if dispatched {
                break;
            }
        }
        assert!(
            dispatched,
            "the recovered station never re-dispatches after its scene was dropped"
        );
    }

    /// HOTFIX-J item 1: a reserved scene whose recorded door no longer matches
    /// the map building takes the same drop path — never an abort that refuses
    /// the save before the fallback can run.
    #[test]
    fn p9_hotfix_0161j_item1_reserved_scene_mismatch_drops_instead_of_aborting() {
        use crate::souls::events::hold_fixture_fire;

        let (mut test, station, target, _crew) = dense_street_fire();
        let mut parked = false;
        for _ in 0..28_000 {
            hold_fixture_fire(&test.g, target);
            test.tick_fast();
            parked = test
                .g
                .read::<FireFleet>()
                .stations[&station]
                .units[0]
                .trip
                .as_ref()
                .is_some_and(|trip| trip.phase == ServiceTripPhase::Parking);
            if parked {
                break;
            }
        }
        assert!(parked, "the roadside response never reaches the parking phase");

        // Shift the recorded door off the building's door: the reserved scene
        // must drop, and the save must load.
        {
            let mut fleet = test.g.write::<FireFleet>();
            let trip = fleet
                .stations
                .get_mut(&station)
                .unwrap()
                .units[0]
                .trip
                .as_mut()
                .unwrap();
            trip.scene.door.x += 25.0;
        }
        let bytes = Bincode::encode(&test.g).unwrap();
        test.g = Simulation::decode_snapshot(&bytes)
            .expect("a reserved-scene mismatch must drop, never abort the load");
        let fleet = test.g.read::<FireFleet>();
        let trip = fleet
            .stations[&station]
            .units[0]
            .trip
            .as_ref()
            .expect("the dropped trip survives the load");
        assert!(trip.failed, "the mismatched reserved scene drops the trip");
    }

    /// HOTFIX-J item 2: the along-lane corridor exception is derived from the
    /// apron shape — a compact roadside envelope hugs its frontage lane, an
    /// ordinary pull-off or station bay spreads a long envelope across the
    /// road edge. Ordinary scenes and station bays never qualify, and an
    /// ordinary sweep overrun beyond every bound stays rejected.
    #[test]
    fn p9_hotfix_0161j_item2_corridor_exception_is_derived_from_the_apron() {
        // A dense-street roadside stop derives the roadside flag.
        let (mut test, station, _target, _crew) = dense_street_fire();
        let mut roadside = None;
        for _ in 0..28_000 {
            test.tick_fast();
            roadside = test
                .g
                .read::<FireFleet>()
                .stations[&station]
                .units[0]
                .trip
                .as_ref()
                .filter(|trip| trip.phase == ServiceTripPhase::Parking)
                .map(|trip| is_roadside_stop(&trip.scene));
            if roadside.is_some() {
                break;
            }
        }
        assert_eq!(
            roadside,
            Some(true),
            "a roadside stop's derived corridor flag must be true"
        );

        // A sparse-street scene apron is an ordinary pull-off: never roadside.
        let (mut test, station, _target, _crew) = staffed_fire_at_alarm();
        let mut ordinary = None;
        for _ in 0..28_000 {
            test.tick_fast();
            ordinary = test
                .g
                .read::<FireFleet>()
                .stations[&station]
                .units[0]
                .trip
                .as_ref()
                .filter(|trip| trip.phase == ServiceTripPhase::Parking)
                .map(|trip| {
                    let scene = trip.scene.clone();
                    (is_roadside_stop(&scene), scene)
                });
            if ordinary.is_some() {
                break;
            }
        }
        let (flag, scene) = ordinary.expect("the scene response never reaches Parking");
        assert_eq!(
            flag, false,
            "an ordinary scene apron never qualifies for the corridor exception"
        );
        let rejected = {
            let map = test.g.map();
            let lane = map.get(scene.arrival.lane).expect("frontage lane");
            let entry = scene.arrival.offset_cm as f32 / 100.0;
            let mut bad = scene;
            bad.arrival_sweep[8] = lane.points.point_along(entry - 10.0);
            validate_apron(&map, &bad, false, is_roadside_stop(&bad)).is_err()
        };
        assert!(
            rejected,
            "an ordinary scene sweep overrun beyond every bound must be rejected"
        );

        // A station bay never qualifies either.
        let (test, station) = fire_station_on_parking_loop();
        let apron = test
            .g
            .read::<FireFleet>()
            .stations[&station]
            .apron()
            .clone();
        assert!(
            !is_roadside_stop(&apron),
            "a station bay never qualifies for the corridor exception"
        );
    }

    /// HOTFIX-J item 3: standby overtime sums the elapsed time of separate
    /// holds. The first credit is the elapsed time since the window opened;
    /// a second, later hold ADDS its own elapsed time — a maximum of
    /// cumulative overtime and window age would stall at the first window's
    /// total.
    #[test]
    fn p9_hotfix_0161j_item3_two_holds_sum_their_elapsed_time() {
        use crate::souls::events::remove_incident;
        use crate::world_command::WorldCommand;

        let (mut test, station, target, crew) = staffed_fire_at_alarm();
        // No call to answer: the crew stays idle at the station.
        remove_incident(&test.g, target);
        {
            let mut fleet = test.g.write::<FireFleet>();
            let roster = &mut fleet.stations.get_mut(&station).unwrap().roster;
            roster[0] = Some(crew[0]);
            roster[1] = Some(crew[1]);
        }
        // 08:05 — five minutes past the overnight turnover; no replacement
        // pair has arrived, so the seat holds over while idle.
        test.g.apply_commands([&WorldCommand::SetGameTime(
            prototypes::GameTime::new(Tick(5 * prototypes::TICKS_PER_MINUTE)),
        )]);
        let overtime = |g: &Simulation| g.read::<FireFleet>().stations[&station].overtime_ticks;
        staffing_changed(&test.g, station);
        test.tick_fast();
        let start = test.g.get_tick();
        let base = overtime(&test.g);
        assert!(
            base > 0,
            "the first pass credits the elapsed standby time ({base})"
        );
        for _ in 0..5 * prototypes::TICKS_PER_MINUTE {
            test.tick_fast();
        }
        staffing_changed(&test.g, station);
        test.tick_fast();
        let end = test.g.get_tick();
        let first_hold = overtime(&test.g);
        assert_eq!(
            first_hold - base,
            end - start,
            "the first hold credits its full elapsed time"
        );
        // Window two, next morning: a separate hold must ADD its own elapsed
        // time; a maximum of cumulative overtime and window age stalls.
        test.g.apply_commands([&WorldCommand::SetGameTime(
            prototypes::GameTime::new(Tick(
                5 * prototypes::TICKS_PER_MINUTE + prototypes::TICKS_PER_DAY,
            )),
        )]);
        let before_second = overtime(&test.g);
        staffing_changed(&test.g, station);
        test.tick_fast();
        for _ in 0..5 * prototypes::TICKS_PER_MINUTE {
            test.tick_fast();
        }
        staffing_changed(&test.g, station);
        test.tick_fast();
        let second_hold = overtime(&test.g) - before_second;
        assert!(
            second_hold >= 5 * prototypes::TICKS_PER_MINUTE,
            "a separate hold sums its own elapsed time, not a maximum ({second_hold})"
        );
    }
}
