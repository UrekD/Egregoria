//! Road freight owns stock from reservation through delivery. Market capital is on-hand stock.
//!
//! | Lane | Stock handoff | City budget and rail counter |
//! | --- | --- | --- |
//! | Virtual local (including growables with road freight disabled) | Market match | Neither |
//! | Virtual station export | Market match | Export credit + waiting units |
//! | Station import | Ordered by rail, unloaded into station stock by a train call, carried by a station truck, buyer credited at unload | Import debit (value + freight) at unload, wanted units until the train call |
//! | Producer export without a dispatchable truck or road route | Direct export at match, after local recipes keep a truckload (less when the output shelf is smaller) | Export credit + waiting units |
//! | Physical company → company | Source debited at reservation, destination credited at verified unload | Neither |
//! | Physical company → station | Source debited at reservation, station receives at verified unload | Export credit + waiting units at unload |
//!
//! Blocked routes release their stock first. A live station can then handle a
//! separate virtual trade. Cancellation never posts an import or export.
//! A recipe input that no truck brings is imported from the nearest station with
//! train service that reaches the buyer by road. Without one there is no import.
//! An outbound leg that keeps failing in the router suspends its route until the
//! cooldown ends or the road network changes. While the consumer is still in
//! reach, its source keeps the reorder on hand, so only stock an open route
//! would leave over takes another lane. Open routes are served before stock is
//! held for suspended ones. A loaded truck that stops moving releases its load,
//! and a load past its due time no longer keeps the recipient from importing.
//!
//! A source books departures ahead of its drivers that can still set out: two
//! per such driver for orders from recipes and one more for surplus bound for a
//! warehouse or a station, so store reorders cannot keep a warehouse empty. A
//! source that has cargo waiting for a truck and cannot book more, or finds no
//! departure time left, gets another truck, up to three times its configured
//! fleet, once a worker is free to drive it. A parked truck whose driver is
//! late goes to a worker already at the depot.
//!
//! A warehouse with a driver at its dock does not wait for a supplier that has
//! stock but no truck free (no driver at all, no driver at the depot, or no
//! departure left to book): it sends its own truck. The driver collects at the
//! supplier and unloads at the warehouse, which is the truck's depot, so no
//! empty return follows. Stock booked for the warehouse earlier is collected the
//! same way, and survives its supplier losing its driver. Such a load keeps the
//! supplier as its source and the warehouse as its destination; its driver
//! works at the destination. The truck loads where it parks at the supplier, so
//! the driver does not walk to its door. The way out and the way back have a
//! delivery window each. Once the truck is on its way back the supplier may be
//! gone: the load is the warehouse's.
//!
//! Deliveries come first. Pulls start after the update's dispatch has taken
//! the drivers it needs, and a warehouse with a booking still waiting keeps one
//! driver at its dock. A pickup that fails in the router suspends the leg from
//! the warehouse to its supplier, not the supplier's own route.
//!
//! A building that owns trucks claims curb bays near its door as it opens (see
//! `ParkingManagement::sync_bays`), and one that only takes road freight claims
//! them when a truck calling there finds no spot. Other vehicles cannot take a
//! bay, and a truck calling at the building parks in one before it competes for
//! the curb. A building whose bays are all busy claims another for the next
//! truck, a few at most. A truck whose stop keeps bays, all busy, waits for one,
//! in its depot, longer than for a full curb that may never clear. Without a
//! free bay the truck parks where the curb has room, often hundreds of metres
//! from the door. A driver on foot between a parked truck and a stop of the trip
//! gets as long again as the usual expiry before the load is released.
//!
//! A warehouse's driver is the worker who gets to the dock soonest, by car or
//! on foot, and sets out ahead of the shift by that long, so that a truck is not
//! waiting for a driver still on the road.

use std::collections::{BTreeMap, BTreeSet};

use ordered_float::OrderedFloat;
use prototypes::{
    game_secs_to_ticks, DayTime, GameTime, GoodsCompanyPrototype, ItemID, Money, Tick,
    WarehouseSpec, SECONDS_PER_HOUR, TICKS_PER_HOUR, TICKS_PER_MINUTE, TICKS_PER_REALTIME_SECOND,
};
use serde::{Deserialize, Serialize};

use super::{
    Budget, BudgetCategory, EcoStats, FreightDay, Market, Trade, TradeTarget, TICKS_PER_BUDGET_DAY,
};
use crate::map::{
    BuildingID, LaneID, LaneKind, Map, ParkingSpotID, PathKind, RoadID, TraverseKind,
};
use crate::map_dynamic::transit::elapsed_ticks;
use crate::map_dynamic::{
    active_business, freight_bays_wanted, ActiveBusiness, BuildingInfos, Destination, Itinerary,
    ParkingManagement, RouterError,
};
use crate::souls::desire::WorkKind;
use crate::souls::freight_station::{train_lane, train_stop};
use crate::souls::household::household_items;
use crate::souls::lifecycle::{Batch, ClosureSweeps, DriverRecall};
use crate::transportation::train::rear_clear_of_turns;
use crate::transportation::{
    spawn_truck_at_depot, unpark, Location, TransportGrid, VehicleKind, VehicleState,
};
use crate::utils::resources::Resources;
use crate::world::{CompanyEnt, FreightStationEnt, TrainEnt};
use crate::{
    CompanyID, HumanEnt, HumanID, ParCommandBuffer, Simulation, SoulID, VehicleEnt, VehicleID,
    World,
};

pub use prototypes::WarehousePolicy;

pub(crate) mod terminal;
mod trace;
pub use terminal::{DepotRestock, DepotRestockView, FreightTerminalPolicy, TerminalPolicyView};
pub(crate) use trace::{CallManifest, FreightSnapshotTail, RailAnchor, RailLeg};
pub use trace::{
    DemandKey, FreightCallKey, FreightCursor, FreightFailure, FreightFragment, FreightPage,
    FreightRecord, FreightStage, FreightTrace, RailShipment, StaleFreightCursor,
};

use crate::info_views::freight::{
    DriverIndex, LoadIndex, ManifestData, ManifestItems, ManifestState,
};
use crate::info_views::{WorkKind as ViewWorkKind, WorkMeter};

// Matching runs on game-minute boundaries, where the retry windows land (two real seconds).
const FREIGHT_MATCH_INTERVAL: u64 = TICKS_PER_MINUTE;
// Loading and parking slack is truck movement, so real time.
const DELIVERY_LEAD: u64 = 6 * 60 * TICKS_PER_REALTIME_SECOND;
// The standard ten-hour driver shift leaves a fourteen-hour replenishment gap.
const BETWEEN_DRIVER_SHIFTS: u64 = 14 * TICKS_PER_HOUR;
const DELIVERY_EXPIRY: u64 = 6 * TICKS_PER_HOUR;
// Trucks park where the curb has room, often hundreds of metres from the door,
// and drivers walk at pedestrian speed, so the walk alone can outlast a window
// that is meant for driving. A driver on foot to a stop of the trip gets as
// long again.
const WALKING_GRACE: u64 = DELIVERY_EXPIRY;
const FREIGHT_PACE_METERS_PER_SECOND: f32 = 8.0;
const HANDLING_TICKS: u64 = 30 * TICKS_PER_REALTIME_SECOND;
const DEPARTURES_PER_DRIVER: u32 = 2;
/// Departures a driver also keeps for surplus: stock bound for a warehouse or a
/// freight station. Orders from recipes cannot take them.
const SURPLUS_DEPARTURES_PER_DRIVER: u32 = 1;
const DEPARTURE_CUTOFF_MINUTES: i32 = 5;
const DEPARTURE_CUTOFF: u64 = DEPARTURE_CUTOFF_MINUTES as u64 * TICKS_PER_MINUTE;
// Router errors such as a full car park clear on their own. Give up on a leg
// only after it has failed continuously for this long.
const ROUTING_RETRY_WINDOW: u64 = 10 * TICKS_PER_MINUTE;
// A truck whose stop keeps curb bays, all busy, waits for one this long: the
// driver is still in the depot, and a bay frees up as the truck there leaves.
const BAY_WAIT_WINDOW: u64 = TICKS_PER_HOUR;
// A route whose outbound leg gave up is skipped by matching for this long.
const FAILED_ROUTE_COOLDOWN: u64 = 2 * TICKS_PER_HOUR;
const FREIGHT_DAYS_KEPT: u64 = 8;
// A loaded truck that has not moved this far for this long is stuck in a jam,
// and its load is released. Movement is real time: two real minutes.
const LOAD_STALL_TICKS: u64 = 60 * TICKS_PER_MINUTE;
const STALL_DISTANCE: f32 = 5.0;
/// Import units one freight train call unloads at a station.
/// A supplier that cannot book another departure gets one more truck for every
/// time this long its oldest cargo has waited for one.
const FLEET_STARVATION: u64 = 3 * TICKS_PER_HOUR;
/// Fleets grow to this many times the trucks their prototype configures.
const FLEET_GROWTH_FACTOR: usize = 3;
pub const TRAIN_CAPACITY: u32 = 100;
const STATION_TRUCKS: usize = 6;
// Round trips take three times the game time on the faster clock, so a truck
// carries three times as much, like the coal mine's.
const STATION_TRUCK_CAPACITY: u32 = 48;
/// The import lead time a reorder plans for: a train call, then a truck trip
/// in town traffic. Vehicles drive in real time while game time runs faster,
/// so this is real time: 24 real minutes, twelve game hours.
const IMPORT_LEAD: u64 = 24 * 60 * TICKS_PER_REALTIME_SECOND;
/// An import order open this long means imports do not keep up with demand.
/// The wait is train and truck travel, so real time: 12 real minutes, six game hours.
pub const IMPORT_WAIT_WARNING: u64 = 12 * 60 * TICKS_PER_REALTIME_SECOND;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct ShipmentId(pub u64);

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct LoadId(pub u64);

/// Progress of an explicitly observed road reservation, including split loads.
#[derive(Default)]
pub struct RoadShipmentProgress {
    pub active_loads: BTreeMap<LoadId, VehicleID>,
    pub unloaded_units: u32,
    pub cancelled: bool,
}

/// Optional observation data, carried separately from saves by comparison runs.
#[derive(Default)]
pub struct RoadFreightTracking {
    shipments: BTreeMap<ShipmentId, RoadShipmentProgress>,
    loads: BTreeMap<LoadId, Vec<(ShipmentId, u32)>>,
}

impl RoadFreightTracking {
    fn loaded(&mut self, load: LoadId, vehicle: VehicleID, mut portions: Vec<(ShipmentId, u32)>) {
        portions.retain(|(id, _)| self.shipments.contains_key(id));
        if !portions.is_empty() {
            for &(shipment, _) in &portions {
                self.shipments.get_mut(&shipment).unwrap().active_loads.insert(load, vehicle);
            }
            self.loads.insert(load, portions);
        }
    }

    fn finish_load(&mut self, load: LoadId, delivered: bool) {
        if let Some(portions) = self.loads.remove(&load) {
            for (shipment, units) in portions {
                let progress = self.shipments.get_mut(&shipment).unwrap();
                progress.active_loads.remove(&load);
                if delivered {
                    progress.unloaded_units += units;
                } else {
                    progress.cancelled = true;
                }
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ItemQuantity {
    pub item: ItemID,
    pub units: u32,
}

/// The current physical delivery or empty return of a road freight vehicle.
pub struct TruckLeg<'a> {
    pub depot: BuildingID,
    pub origin: Option<BuildingID>,
    pub destination: BuildingID,
    pub driver: Option<HumanID>,
    pub returning: bool,
    pub items: &'a [ItemQuantity],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct Endpoint {
    pub soul: SoulID,
    pub building: BuildingID,
}

impl Endpoint {
    fn live(self, world: &World, map: &Map, infos: &BuildingInfos) -> bool {
        // A closed site keeps its map record until it is demolished, and may keep its owner.
        if !map.is_open_site(self.building) {
            return false;
        }
        let Some(building) = map.get(self.building) else {
            return false;
        };
        match self.soul {
            SoulID::GoodsCompany(id) => active_business(building, infos, world)
                .is_some_and(|business| business.company == id),
            SoulID::FreightStation(id) => {
                infos.owner(self.building) == Some(self.soul)
                    && world
                        .freight_stations
                        .get(id)
                        .is_some_and(|entity| entity.f.building == self.building)
            }
            SoulID::Human(_) => false,
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
struct Shipment {
    source: Endpoint,
    destination: Endpoint,
    quantity: ItemQuantity,
    reserved_at: u64,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct TruckLoad {
    pub vehicle: VehicleID,
    pub items: Vec<ItemQuantity>,
    source: Endpoint,
    destination: Endpoint,
    driver: HumanID,
    departed_at: u64,
    due_at: u64,
    used_truck: bool,
    routing_error_since: Option<u64>,
    #[serde(skip)]
    parking: LoadParking,
    #[serde(skip)]
    accepted_departure: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
struct LoadParking {
    picked_up: bool,
    destination: Option<ParkingSpotID>,
}

impl TruckLoad {
    pub fn source(&self) -> BuildingID {
        self.source.building
    }

    pub fn destination(&self) -> BuildingID {
        self.destination.building
    }

    fn units(&self) -> u32 {
        self.items.iter().map(|line| line.units).sum()
    }

    /// Whether the driver is on foot between the parked truck and a stop of the trip.
    fn driver_on_foot(&self, human: &HumanEnt, collecting: bool) -> bool {
        let heading = |building: BuildingID| {
            human.router.target_dest == Some(Destination::Building(building))
        };
        self.used_truck
            && match human.location {
                Location::Outside => {
                    heading(self.destination()) || (collecting && heading(self.source()))
                }
                Location::Building(building) => building == self.destination(),
                _ => false,
            }
    }

    /// The tick from which the load is released unless it is unloaded. A truck
    /// that collects its load drives a leg out and a leg back, and each has a
    /// delivery window of its own.
    fn expires_at(&self, on_foot: bool, collecting: bool) -> u64 {
        let legs = if collecting { 2 } else { 1 };
        self.departed_at + legs * DELIVERY_EXPIRY + if on_foot { WALKING_GRACE } else { 0 }
    }

    fn picked_up(&self) -> bool {
        self.parking.picked_up
    }

    /// A load the destination collects with its own truck: its driver works at
    /// the destination and drives to the source first.
    fn collected_by_destination(&self, world: &World) -> bool {
        world
            .humans
            .get(self.driver)
            .and_then(|human| human.work.as_ref())
            .is_some_and(|work| work.workplace == self.destination.building)
    }

    /// The depot of the load's truck and driver.
    fn depot(&self, world: &World) -> Endpoint {
        if self.collected_by_destination(world) {
            self.destination
        } else {
            self.source
        }
    }

    /// Whether the driver holds this load as the depot's assignment.
    fn assigned(&self, world: &World) -> bool {
        let depot = self.depot(world);
        matches!(depot.soul, SoulID::GoodsCompany(company)
            if owns_assignment(world, depot, company, self.driver, self.vehicle))
    }
}

/// An empty truck driving back to its depot after a verified unload.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
struct EmptyReturn {
    driver: HumanID,
    depot: Endpoint,
    started_at: u64,
    routing_error_since: Option<u64>,
}

/// A route whose outbound leg failed in the router until the retry window ran out.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
struct SuspendedRoute {
    until: u64,
    // Unused: a road edit lifts every suspension instead, since the topology
    // generation restarts at load. Kept so the save layout does not change.
    topology: u64,
    roads: [Option<RoadID>; 2],
}

/// Where a loaded truck last moved on its way, and when.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub(crate) struct LoadProgress {
    at: geom::Vec3,
    since: u64,
}

/// Import stock and open orders at one freight station.
#[derive(Debug, Default, Serialize, Deserialize)]
struct ImportDesk {
    // Saves use Bincode varints. Values that fit in u32 retain their encoding.
    /// Units unloaded from trains that wait for a station truck.
    stock: BTreeMap<ItemID, u64>,
    /// Units ordered by rail that no train has unloaded yet.
    on_rail: BTreeMap<ItemID, u64>,
    /// Open orders, oldest first.
    orders: Vec<ImportOrder>,
}

impl ImportDesk {
    fn ordered(&self, item: ItemID) -> u64 {
        self.orders
            .iter()
            .filter(|order| order.quantity.item == item)
            .map(|order| u64::from(order.quantity.units))
            .sum()
    }

    /// Opens an order and puts any part the station will not hold on order by rail.
    fn place(&mut self, order: ImportOrder) {
        self.orders.push(order);
        let item = order.quantity.item;
        let covered = self.stock.get(&item).copied().unwrap_or(0)
            + self.on_rail.get(&item).copied().unwrap_or(0);
        let shortfall = self.ordered(item).saturating_sub(covered);
        if shortfall > 0 {
            *self.on_rail.entry(item).or_default() += shortfall;
        }
    }

    fn on_rail_units(&self) -> u64 {
        self.on_rail.values().sum()
    }

    fn wanted_cargo(&self) -> u32 {
        // FreightStation uses this as a dispatch hint. The desk owns the full backlog.
        bounded_transfer(self.on_rail_units(), u32::MAX)
    }

    fn restock(&mut self, items: &[ItemQuantity]) {
        for line in items {
            *self.stock.entry(line.item).or_default() += u64::from(line.units);
        }
    }
}

fn bounded_transfer(available: u64, capacity: u32) -> u32 {
    u32::try_from(available.min(u64::from(capacity))).unwrap()
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
struct ImportOrder {
    buyer: Endpoint,
    quantity: ItemQuantity,
    ordered_at: u64,
}

/// Within one terminal, matching opens at most one order per buyer and SKU
/// per elapsed tick. The tuple remains stable as quantities and vector slots change.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct ImportOrderKey {
    buyer: Endpoint,
    item: ItemID,
    opened_at: u64,
}

impl ImportOrder {
    fn key(&self) -> ImportOrderKey {
        ImportOrderKey {
            buyer: self.buyer,
            item: self.quantity.item,
            opened_at: self.ordered_at,
        }
    }
}

/// A truck of a station's own fleet. Stations drive their trucks themselves,
/// as they do their trains.
#[derive(Debug, Serialize, Deserialize)]
struct StationTruck {
    station: Endpoint,
    trip: Option<ImportTrip>,
}

#[derive(Debug, Serialize, Deserialize)]
struct ImportTrip {
    buyer: Endpoint,
    /// Empty on the way back to the station.
    items: Vec<ItemQuantity>,
    ordered_at: u64,
    departed_at: u64,
    returning: bool,
    routing_error_since: Option<u64>,
    /// Where the truck last moved on this leg, for the stall check loads use.
    progress: Option<LoadProgress>,
}

/// Why a company's recipe input is not here yet, as far as imports go.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ImportStatus {
    /// No freight station with train service reaches the company by road.
    NoRoute,
    /// An import has been on order since this elapsed tick.
    Waiting { since: u64 },
    /// A terminal with a working route has paused new imports.
    Held,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ImportBlocker {
    NoRoute,
    AdmissionHeld(Endpoint),
    RailDispatchHeld(Endpoint),
    TruckDispatchHeld(Endpoint),
}

#[derive(Clone, Copy, Debug)]
pub struct FreightDemand {
    pub on_hand: u32,
    pub batch_need: u32,
    pub target: u32,
    pub ordered: u64,
    pub on_trucks: u64,
    pub terminal_stock: u64,
    pub blocker: Option<ImportBlocker>,
}

/// Companies whose imports are failing, for the advisor.
#[derive(Debug, Default)]
pub struct ImportProblems {
    /// Short of an input with no import route.
    pub no_route: Vec<BuildingID>,
    /// Waiting longer than [`IMPORT_WAIT_WARNING`] for an import.
    pub slow: Vec<BuildingID>,
}

/// What a warehouse is doing, or why it is idle, as of the last freight match.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WarehouseActivity {
    /// One of its trucks or a delivery to it is on the road.
    Moving,
    /// Cargo to or from it waits for a driver at the loading dock.
    Queued,
    /// No worker is assigned to drive its trucks.
    NoWorkers,
    /// It is restocking, but no producer of a stored item reaches it by road.
    NoSupplierInReach,
    /// It is restocking, and the producers in reach have nothing to spare yet.
    WaitingForSupply,
    /// It is restocking, and a producer in reach has stock to spare but no
    /// truck free to bring it.
    WaitingForTrucks,
    /// Stock is above the restock level and no reachable recipe needs it.
    NothingBelowWatermark,
}

/// How a company's surplus can leave through a freight station, as of the last freight match.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExportAccess {
    /// The map has no freight station.
    NoStation,
    /// No freight station accepts exports.
    NotAccepted,
    /// A freight station that accepts exports is reachable by road for its trucks.
    ByTruck,
    /// A freight station accepts exports, but not by truck from here: the
    /// surplus is handed over at the station.
    Handoff,
    /// A warehouse has no way to send its surplus to a freight station that
    /// accepts exports. Unlike a producer, it cannot hand cargo over.
    Blocked(ExportBlocker),
}

/// Why a warehouse cannot truck its surplus to a freight station.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExportBlocker {
    /// No worker is assigned to drive its trucks.
    NoDriver,
    /// No road route leads from it to a freight station that accepts exports.
    NoRoute,
    /// Its policy keeps all stock for local recipes.
    ReservedLocally,
}

/// Whether the freight stations that accept a company's exports have a rail
/// route to the outside. A station may accept cargo and still have no rail
/// gate, so this is reported apart from admission.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RailService {
    /// No station has been checked for a rail gate yet. Stations check when
    /// they have cargo for a train or trains to unload.
    Unchecked,
    /// Every checked station accepting exports has no rail route to the outside.
    NoGate,
    /// A station accepting exports has a rail route to the outside.
    Connected,
}

/// Export cargo of one company that has not reached a freight station yet.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ExportFlow {
    /// Units booked for a truck that has not left.
    pub booked: u32,
    /// Units on a truck bound for a freight station.
    pub on_the_road: u32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RoadDeadlineCounts {
    pub due: u64,
    pub on_time: u64,
}

struct RoadDeadlineWindow {
    ticks: std::ops::Range<u64>,
    settled: RoadDeadlineCounts,
}

#[derive(Serialize, Deserialize)]
pub struct CargoBook {
    next_id: u64,
    #[serde(skip)]
    depot_departures: BTreeMap<CompanyID, DepotDepartures>,
    #[serde(skip)]
    has_parking_history: bool,
    shipments: BTreeMap<ShipmentId, Shipment>,
    loads: BTreeMap<LoadId, TruckLoad>,
    #[serde(skip)]
    load_index: LoadIndex,
    #[serde(skip)]
    pub(crate) manifest_drivers: std::sync::Mutex<DriverIndex>,
    policies: BTreeMap<CompanyID, WarehousePolicy>,
    restocking: BTreeSet<CompanyID>,
    #[serde(skip)]
    restock_cutoffs: BTreeMap<CompanyID, u64>,
    #[serde(skip)]
    restock_loads: BTreeSet<LoadId>,
    pub(crate) growable_freight: bool,
    returning: BTreeMap<VehicleID, EmptyReturn>,
    suspended: BTreeMap<(Endpoint, Endpoint), SuspendedRoute>,
    days: BTreeMap<u64, FreightDay>,
    imports: BTreeMap<Endpoint, ImportDesk>,
    station_trucks: BTreeMap<VehicleID, StationTruck>,
    /// The last import delivery of each recipe input, kept for a day.
    import_customers: BTreeMap<(Endpoint, ItemID), u64>,
    #[serde(skip)]
    routes: RouteCache,
    // Derived at every match, so a loaded game shows it after the first one.
    #[serde(skip)]
    activity: BTreeMap<CompanyID, WarehouseActivity>,
    // Destinations a supplier with stock to spare could not book a departure for in the last match.
    #[serde(skip)]
    truck_starved: BTreeSet<Endpoint>,
    #[serde(skip)]
    export_access: BTreeMap<CompanyID, ExportAccess>,
    #[serde(skip)]
    export_rail: BTreeMap<CompanyID, RailService>,
    // Sources that had stock to ship but no free departure in the last match.
    #[serde(skip)]
    source_starved: BTreeSet<Endpoint>,
    // Saved as its own `cargo_progress` entry so the book's encoding is unchanged.
    #[serde(skip)]
    pub(crate) progress: BTreeMap<LoadId, LoadProgress>,
    // Set by a road edit and taken by the next update, within the same tick.
    #[serde(skip)]
    topology_edited: bool,
    #[serde(skip)]
    no_import_route: BTreeSet<Endpoint>,
    #[serde(skip)]
    import_blockers: BTreeMap<(Endpoint, ItemID), ImportBlocker>,
    // Opt-in observation for acceptance scenarios. It does not affect freight or saves.
    #[serde(skip)]
    road_deadlines: Option<RoadDeadlineWindow>,
    #[serde(skip)]
    road_freight_tracking: RoadFreightTracking,
    // Derived from the shipments and loads. A decoded book starts stale and rebuilds on first use.
    #[serde(skip, default = "EndpointIndex::stale")]
    endpoints: EndpointIndex,
    #[serde(skip)]
    import_index: Option<ImportIndex>,
}

/// A shipment or load that names a building as an endpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum CargoKey {
    Shipment(ShipmentId),
    Load(LoadId),
}

/// What a shipment or load is indexed under.
struct Names {
    buildings: [BuildingID; 2],
    souls: [SoulID; 2],
    driver: Option<HumanID>,
    vehicle: Option<VehicleID>,
    shipment_source: Option<CompanyID>,
}

impl Names {
    fn of_shipment(shipment: &Shipment) -> Self {
        Self {
            buildings: [shipment.source.building, shipment.destination.building],
            souls: [shipment.source.soul, shipment.destination.soul],
            driver: None,
            vehicle: None,
            shipment_source: match shipment.source.soul {
                SoulID::GoodsCompany(source) => Some(source),
                _ => None,
            },
        }
    }

    fn of_load(load: &TruckLoad) -> Self {
        Self {
            buildings: [load.source.building, load.destination.building],
            souls: [load.source.soul, load.destination.soul],
            driver: Some(load.driver),
            vehicle: Some(load.vehicle),
            shipment_source: None,
        }
    }
}

/// Shipments and loads by the things that can be removed (an endpoint building or soul, a
/// driver, a truck), so a removal locates its cargo without a scan.
#[derive(Default)]
struct EndpointIndex {
    by_building: BTreeMap<BuildingID, BTreeSet<CargoKey>>,
    by_soul: BTreeMap<SoulID, BTreeSet<CargoKey>>,
    by_driver: BTreeMap<HumanID, BTreeSet<CargoKey>>,
    by_source: BTreeMap<CompanyID, BTreeSet<CargoKey>>,
    by_vehicle: BTreeMap<VehicleID, BTreeSet<CargoKey>>,
    stale: bool,
}

impl EndpointIndex {
    fn stale() -> Self {
        Self {
            stale: true,
            ..Self::default()
        }
    }

    fn add(&mut self, key: CargoKey, names: &Names) {
        if self.stale {
            return;
        }
        for building in names.buildings {
            self.by_building.entry(building).or_default().insert(key);
        }
        for soul in names.souls {
            self.by_soul.entry(soul).or_default().insert(key);
        }
        if let Some(driver) = names.driver {
            self.by_driver.entry(driver).or_default().insert(key);
        }
        if let Some(vehicle) = names.vehicle {
            self.by_vehicle.entry(vehicle).or_default().insert(key);
        }
        if let Some(source) = names.shipment_source {
            self.by_source.entry(source).or_default().insert(key);
        }
    }

    fn remove(&mut self, key: CargoKey, names: &Names) {
        fn forget<K: Ord>(map: &mut BTreeMap<K, BTreeSet<CargoKey>>, name: K, key: CargoKey) {
            if let Some(keys) = map.get_mut(&name) {
                keys.remove(&key);
                if keys.is_empty() {
                    map.remove(&name);
                }
            }
        }
        if self.stale {
            return;
        }
        for building in names.buildings {
            forget(&mut self.by_building, building, key);
        }
        for soul in names.souls {
            forget(&mut self.by_soul, soul, key);
        }
        if let Some(driver) = names.driver {
            forget(&mut self.by_driver, driver, key);
        }
        if let Some(vehicle) = names.vehicle {
            forget(&mut self.by_vehicle, vehicle, key);
        }
        if let Some(source) = names.shipment_source {
            forget(&mut self.by_source, source, key);
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum ImportKey {
    Order(Endpoint, usize, BuildingID),
    Truck(VehicleID),
}

#[derive(Default)]
struct ImportIndex {
    by_site: BTreeMap<BuildingID, BTreeSet<ImportKey>>,
    orders: BTreeMap<Endpoint, BTreeSet<(usize, BuildingID)>>,
}

impl ImportIndex {
    fn insert(&mut self, site: BuildingID, key: ImportKey) {
        self.by_site.entry(site).or_default().insert(key);
    }

    fn remove(&mut self, site: BuildingID, key: ImportKey) {
        if let Some(keys) = self.by_site.get_mut(&site) {
            keys.remove(&key);
            if keys.is_empty() {
                self.by_site.remove(&site);
            }
        }
    }

    fn reindex_orders(&mut self, station: Endpoint, desk: &ImportDesk) {
        for (position, buyer) in self.orders.remove(&station).into_iter().flatten() {
            let key = ImportKey::Order(station, position, buyer);
            self.remove(station.building, key);
            self.remove(buyer, key);
        }
        for (position, order) in desk
            .orders
            .iter()
            .enumerate()
            .filter(|(_, order)| order.quantity.units > 0)
        {
            let buyer = order.buyer.building;
            self.orders
                .entry(station)
                .or_default()
                .insert((position, buyer));
            let key = ImportKey::Order(station, position, buyer);
            self.insert(station.building, key);
            self.insert(buyer, key);
        }
    }

    fn remove_order(&mut self, station: Endpoint, position: usize, buyer: BuildingID) {
        let positions = self.orders.get_mut(&station).unwrap();
        positions.remove(&(position, buyer));
        if positions.is_empty() {
            self.orders.remove(&station);
        }
        let key = ImportKey::Order(station, position, buyer);
        self.remove(station.building, key);
        self.remove(buyer, key);
    }

    fn add_truck(&mut self, truck: VehicleID, fleet: &StationTruck) {
        self.insert(fleet.station.building, ImportKey::Truck(truck));
        if let Some(trip) = fleet.trip.as_ref().filter(|trip| !trip.returning) {
            self.insert(trip.buyer.building, ImportKey::Truck(truck));
        }
    }
}

impl Default for CargoBook {
    fn default() -> Self {
        Self {
            next_id: 0,
            depot_departures: BTreeMap::new(),
            has_parking_history: true,
            shipments: BTreeMap::new(),
            loads: BTreeMap::new(),
            load_index: LoadIndex::default(),
            manifest_drivers: Default::default(),
            policies: BTreeMap::new(),
            restocking: BTreeSet::new(),
            restock_cutoffs: BTreeMap::new(),
            restock_loads: BTreeSet::new(),
            // New games truck zoned industry's output. Saves keep their setting.
            growable_freight: true,
            returning: BTreeMap::new(),
            suspended: BTreeMap::new(),
            days: BTreeMap::new(),
            imports: BTreeMap::new(),
            station_trucks: BTreeMap::new(),
            import_customers: BTreeMap::new(),
            routes: RouteCache::default(),
            truck_starved: BTreeSet::new(),
            export_access: BTreeMap::new(),
            export_rail: BTreeMap::new(),
            source_starved: BTreeSet::new(),
            activity: BTreeMap::new(),
            progress: BTreeMap::new(),
            topology_edited: false,
            no_import_route: BTreeSet::new(),
            import_blockers: BTreeMap::new(),
            road_deadlines: None,
            road_freight_tracking: RoadFreightTracking::default(),
            endpoints: EndpointIndex::default(),
            import_index: None,
        }
    }
}

#[derive(Debug, Default)]
pub struct Stock {
    pub reserved: u32,
    pub incoming: u32,
}

#[derive(Default, Serialize, Deserialize)]
struct FreightProgressTail {
    parking: BTreeMap<LoadId, LoadParking>,
    restock_cutoffs: BTreeMap<CompanyID, u64>,
    restock_loads: BTreeSet<LoadId>,
}

impl CargoBook {
    pub(crate) fn save_progress_tail(
        &self,
        output: &mut dyn std::io::Write,
    ) -> std::io::Result<()> {
        use common::saveload::{Bincode, Encoder};
        let tail = FreightProgressTail {
            parking: self
                .loads
                .iter()
                .filter(|(_, load)| load.parking != LoadParking::default())
                .map(|(&id, load)| (id, load.parking))
                .collect(),
            restock_cutoffs: self.restock_cutoffs.clone(),
            restock_loads: self.restock_loads.clone(),
        };
        Bincode::encode_writer(&tail, &mut *output)?;
        let departed: Vec<_> = self
            .loads
            .iter()
            .filter_map(|(&id, load)| load.accepted_departure.then_some(id))
            .collect();
        if !departed.is_empty() {
            Bincode::encode_writer(&1u8, &mut *output)?;
            Bincode::encode_writer(&departed, output)?;
        }
        Ok(())
    }

    pub(crate) fn has_progress_tail(&self) -> bool {
        !self.restock_cutoffs.is_empty() || !self.restock_loads.is_empty() || !self.loads.is_empty()
    }

    pub(crate) fn restore_progress_tail(&mut self, mut input: &[u8]) -> std::io::Result<()> {
        use common::saveload::{Bincode, Encoder};
        let tail: FreightProgressTail = Bincode::decode_reader(&mut input)?;
        if !input.is_empty() {
            let invalid = || {
                std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    "invalid freight departure tail",
                )
            };
            let version: u8 = Bincode::decode_reader(&mut input)?;
            let count: usize = Bincode::decode_reader(&mut input)?;
            if version != 1 || count == 0 || count > self.loads.len() {
                return Err(invalid());
            }
            let mut last = None;
            for _ in 0..count {
                let id: LoadId = Bincode::decode_reader(&mut input)?;
                let load = self.loads.get_mut(&id).ok_or_else(invalid)?;
                if last.is_some_and(|last| last >= id) || !load.used_truck {
                    return Err(invalid());
                }
                last = Some(id);
                load.accepted_departure = true;
            }
            if !input.is_empty() {
                return Err(invalid());
            }
        }
        for (id, parking) in tail.parking {
            let Some(load) = self.loads.get_mut(&id) else {
                return Err(std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    "freight parking has no load",
                ));
            };
            load.parking = parking;
        }
        self.restock_cutoffs = tail.restock_cutoffs;
        self.restock_loads = tail.restock_loads;
        self.has_parking_history = true;
        Ok(())
    }

    pub(crate) fn restore_legacy_parking(
        &mut self,
        world: &World,
        map: &Map,
        parking: &ParkingManagement,
    ) {
        if self.has_parking_history {
            return;
        }
        self.has_parking_history = true;
        for load in self.loads.values_mut().filter(|load| load.used_truck) {
            let Some(human) = world.humans.get(load.driver) else {
                continue;
            };
            let Some(actor) = world.vehicles.get(load.vehicle) else {
                continue;
            };
            let VehicleState::Parked(spot) = &actor.vehicle.state else {
                continue;
            };
            if human.router.selected_vehicle() != Some(load.vehicle) {
                continue;
            }
            let at = |site| {
                (human.router.parked_at(site)
                    || (human.location == Location::Building(site)
                        && human.router.target_dest == Some(Destination::Building(site))))
                    && parking.truck_parked_at(map, actor, site, crate::map_dynamic::BAY_RADIUS)
            };
            if load.collected_by_destination(world) {
                load.parking.picked_up = at(load.source());
            } else if at(load.destination()) {
                load.parking.destination = Some(spot.id());
            }
        }
    }
}

/// Outbound departure opportunities observed since the simulation started or loaded.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DepotDepartures {
    pub dispatched: u64,
    pub missed_with_idle_truck: u64,
}

type StockKey = (Endpoint, ItemID);

/// Why an unload was refused. The load is then cancelled with this reason.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DeliveryRejection {
    /// The token was already settled or cancelled.
    UnknownLoad,
    /// The driver, truck or destination differ from the manifest.
    WrongTrip,
    /// The driver never rode the loaded truck.
    TruckNotUsed,
    Expired,
    /// The source or destination was removed or changed owner.
    EndpointGone,
    DriverNotAtDestination,
    /// The driver no longer holds this load for the source company.
    AssignmentChanged,
    CargoNotPickedUp,
    TruckNotParked,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Release {
    /// A missed delivery: removal, route failure, expiry or a refused unload.
    Cancelled,
    Closure,
    /// The batched departure callback handles the departing driver's vehicle.
    DriverDeparted,
    /// A player policy change recalled the stock.
    Withdrawn,
}

impl CargoBook {
    pub fn depot_departures(&self, company: CompanyID) -> DepotDepartures {
        self.depot_departures
            .get(&company)
            .copied()
            .unwrap_or_default()
    }

    fn insert_shipment(&mut self, id: ShipmentId, shipment: Shipment) {
        self.endpoints
            .add(CargoKey::Shipment(id), &Names::of_shipment(&shipment));
        self.shipments.insert(id, shipment);
    }

    fn remove_shipment(&mut self, id: &ShipmentId) -> Option<Shipment> {
        let shipment = self.shipments.remove(id)?;
        self.endpoints
            .remove(CargoKey::Shipment(*id), &Names::of_shipment(&shipment));
        Some(shipment)
    }

    fn insert_load(&mut self, id: LoadId, load: TruckLoad) {
        self.endpoints
            .add(CargoKey::Load(id), &Names::of_load(&load));
        self.load_index.insert(load.vehicle, id);
        self.loads.insert(id, load);
    }

    fn remove_load(&mut self, id: &LoadId) -> Option<TruckLoad> {
        let load = self.loads.remove(id)?;
        self.endpoints
            .remove(CargoKey::Load(*id), &Names::of_load(&load));
        self.load_index.remove(load.vehicle, *id);
        Some(load)
    }

    /// Rebuilds the endpoint index after a decode. Done once; mutations keep it current.
    pub(crate) fn refresh_endpoints(&mut self) {
        if self.import_index.is_none() {
            let mut imports = ImportIndex::default();
            for (&station, desk) in &self.imports {
                imports.reindex_orders(station, desk);
            }
            for (&truck, fleet) in &self.station_trucks {
                imports.add_truck(truck, fleet);
            }
            self.import_index = Some(imports);
        }
        if !self.endpoints.stale {
            return;
        }
        let mut index = EndpointIndex::default();
        for (&id, shipment) in &self.shipments {
            index.add(CargoKey::Shipment(id), &Names::of_shipment(shipment));
        }
        for (&id, load) in &self.loads {
            index.add(CargoKey::Load(id), &Names::of_load(load));
        }
        self.endpoints = index;
    }

    fn closure_import_keys<'a>(
        &'a self,
        batch: &'a Batch,
    ) -> impl Iterator<Item = &'a BTreeSet<ImportKey>> {
        let index = self.import_index.as_ref().unwrap();
        batch
            .sites
            .keys()
            .filter_map(|site| index.by_site.get(site))
    }

    fn closure_import_bound(&self, batch: &Batch, trace: &FreightTrace) -> usize {
        let indexed = self
            .closure_import_keys(batch)
            .map(BTreeSet::len)
            .sum::<usize>();
        indexed
            + batch
                .terminals
                .iter()
                .map(|(&building, &station)| {
                    let terminal = Endpoint {
                        building,
                        soul: SoulID::FreightStation(station),
                    };
                    let desk = self.imports.get(&terminal);
                    // Stock lines and their trace fragments stay in the desk until individually written off.
                    let desk_work = desk.map_or(0, |desk| {
                        desk.on_rail.len()
                            + desk.stock.len()
                            + 1
                            + desk
                                .stock
                                .keys()
                                .map(|&item| trace.terminal_stock_count(terminal, item))
                                .sum::<usize>()
                    });
                    desk_work + trace.terminal_export_count(terminal) + 1
                })
                .sum::<usize>()
    }

    /// Shipments and loads that name any of `sites`, in key order, at most `limit`. The per-site
    /// sets are merged lazily, so the work is bounded by `limit` and the number of sites, not by
    /// how many records the sites hold.
    #[cfg(test)]
    pub(crate) fn located(
        &self,
        sites: impl Iterator<Item = BuildingID>,
        limit: usize,
    ) -> Vec<CargoKey> {
        debug_assert!(!self.endpoints.stale);
        Self::merge_cargo_keys(
            sites.filter_map(|site| self.endpoints.by_building.get(&site)),
            limit,
        )
    }

    fn closure_keys<'a>(
        &'a self,
        batch: &'a Batch,
    ) -> impl Iterator<Item = &'a BTreeSet<CargoKey>> {
        let index = &self.endpoints;
        batch
            .sites
            .keys()
            .filter_map(|site| index.by_building.get(site))
            .chain(
                batch
                    .driver_recalls
                    .keys()
                    .filter_map(|driver| index.by_driver.get(driver)),
            )
            .chain(
                batch
                    .stranded_sources
                    .iter()
                    .filter_map(|source| index.by_source.get(source)),
            )
    }

    fn merge_cargo_keys<'a, K: Copy + Ord>(
        sets: impl Iterator<Item = &'a BTreeSet<K>>,
        limit: usize,
    ) -> Vec<K>
    where
        K: 'a,
    {
        use std::cmp::Reverse;
        use std::collections::BinaryHeap;
        let mut sets: Vec<_> = sets.map(BTreeSet::iter).collect();
        let mut heads = BinaryHeap::new();
        for (index, keys) in sets.iter_mut().enumerate() {
            if let Some(&key) = keys.next() {
                heads.push(Reverse((key, index)));
            }
        }
        let mut located = Vec::new();
        while located.len() < limit {
            let Some(Reverse((key, index))) = heads.pop() else {
                break;
            };
            if located.last() != Some(&key) {
                located.push(key);
            }
            if let Some(&next) = sets[index].next() {
                heads.push(Reverse((next, index)));
            }
        }
        located
    }

    /// Upper bound of what `located` can return for `sites`: a record that names two of them
    /// is counted twice. One lookup per site.
    #[cfg(test)]
    pub(crate) fn located_bound(&self, sites: impl Iterator<Item = BuildingID>) -> usize {
        debug_assert!(!self.endpoints.stale);
        sites
            .filter_map(|site| self.endpoints.by_building.get(&site))
            .map(BTreeSet::len)
            .sum()
    }

    /// A queued shipment between two endpoints, as matching would reserve it.
    #[cfg(test)]
    pub(crate) fn add_test_shipment(
        &mut self,
        source: Endpoint,
        destination: Endpoint,
    ) -> ShipmentId {
        let id = ShipmentId(self.next_token());
        let shipment = Shipment {
            source,
            destination,
            quantity: ItemQuantity {
                item: ItemID::new("flour"),
                units: 1,
            },
            reserved_at: 0,
        };
        self.insert_shipment(id, shipment);
        id
    }

    #[cfg(test)]
    pub(crate) fn add_test_load(&mut self, source: Endpoint, destination: Endpoint) -> LoadId {
        let id = LoadId(self.next_token());
        let load = TruckLoad {
            vehicle: VehicleID::default(),
            items: Vec::new(),
            source,
            destination,
            driver: HumanID::default(),
            departed_at: 0,
            due_at: u64::MAX,
            used_truck: false,
            routing_error_since: None,
            parking: LoadParking::default(),
            accepted_departure: false,
        };
        self.insert_load(id, load);
        id
    }

    #[cfg(test)]
    pub(crate) fn test_cargo_count(&self) -> usize {
        self.shipments.len() + self.loads.len()
    }

    /// Brute-force twin of `located` for tests.
    #[cfg(test)]
    pub(crate) fn located_by_scan(&self, sites: &BTreeSet<BuildingID>) -> BTreeSet<CargoKey> {
        let shipments = self.shipments.iter().filter_map(|(&id, s)| {
            (sites.contains(&s.source.building) || sites.contains(&s.destination.building))
                .then_some(CargoKey::Shipment(id))
        });
        let loads = self.loads.iter().filter_map(|(&id, l)| {
            (sites.contains(&l.source.building) || sites.contains(&l.destination.building))
                .then_some(CargoKey::Load(id))
        });
        shipments.chain(loads).collect()
    }

    pub fn road_shipment_progress(&self, id: ShipmentId) -> Option<&RoadShipmentProgress> {
        self.road_freight_tracking.shipments.get(&id)
    }

    pub fn swap_road_freight_tracking(&mut self, tracking: &mut RoadFreightTracking) {
        std::mem::swap(&mut self.road_freight_tracking, tracking);
    }

    fn stop_restocking(&mut self, warehouse: &Warehouse) {
        let was_refilling = self.restocking.remove(&warehouse.id);
        if warehouse.on_hand >= warehouse.restock.high {
            self.restock_cutoffs.remove(&warehouse.id);
        } else if was_refilling {
            // Every incoming booking and load counted at this point has an earlier token.
            self.restock_cutoffs.insert(warehouse.id, self.next_id);
        }
    }

    fn restock_booking(&self, depot: Endpoint, token: ShipmentId) -> bool {
        matches!(depot.soul, SoulID::GoodsCompany(id)
            if self.restock_cutoffs.get(&id).is_some_and(|&cutoff| token.0 < cutoff))
    }

    fn restock_load(&self, depot: Endpoint, token: LoadId) -> bool {
        matches!(depot.soul, SoulID::GoodsCompany(id)
            if self.restock_cutoffs.get(&id).is_some_and(|&cutoff|
                token.0 < cutoff || self.restock_loads.contains(&token)))
    }

    fn next_token(&mut self) -> u64 {
        let id = self.next_id;
        self.next_id += 1;
        id
    }

    pub(crate) fn maintain_manifests(
        &mut self,
        world: &World,
        infos: &BuildingInfos,
        epoch: u64,
        meter: &mut WorkMeter,
    ) -> bool {
        use std::ops::Bound::{Excluded, Unbounded};

        let drivers = self.manifest_drivers.get_mut().unwrap();
        // Share expansion credits with the road user index. Both freight
        // cursors get a turn even when the maintenance grant is one row.
        let grant = meter.remaining(ViewWorkKind::Expansion).div_ceil(2);
        let mut changed = false;
        for _ in 0..grant {
            if self.load_index.ready && drivers.ready(epoch) {
                break;
            }
            meter.spend(ViewWorkKind::Expansion, 1);
            if drivers.ready(epoch) || (!self.load_index.ready && !self.load_index.seed_driver_next)
            {
                let start = self.load_index.after.map_or(Unbounded, Excluded);
                if let Some((&id, load)) = self.loads.range((start, Unbounded)).next() {
                    changed |= self.load_index.insert(load.vehicle, id);
                    self.load_index.after = Some(id);
                } else {
                    self.load_index.ready = true;
                    changed = true;
                }
                self.load_index.seed_driver_next = true;
            } else {
                changed |= drivers.seed_one(epoch, world, infos);
                self.load_index.seed_driver_next = false;
            }
        }
        changed
    }

    pub(crate) fn live_truck_manifest<'a>(
        &'a self,
        trace: &'a FreightTrace,
        world: &World,
        map: &Map,
        infos: &BuildingInfos,
        parking: &ParkingManagement,
        truck: VehicleID,
        epoch: u64,
    ) -> ManifestData<'a> {
        if let Some(fleet) = self.station_trucks.get(&truck) {
            let Some(trip) = fleet
                .trip
                .as_ref()
                .filter(|_| fleet.station.live(world, map, infos))
            else {
                return ManifestData::default();
            };
            if trip.returning && trip.items.is_empty() {
                return ManifestData {
                    state: ManifestState::EmptyReturn,
                    destination: Some(fleet.station.building),
                    ..ManifestData::default()
                };
            }
            if let Some((buyer, fragments)) = trace.truck_shipment(self, truck) {
                if buyer.live(world, map, infos) && !fragments.is_empty() {
                    return ManifestData {
                        state: ManifestState::Loaded,
                        destination: Some(buyer.building),
                        items: ManifestItems::Fragments(fragments),
                        ..ManifestData::default()
                    };
                }
            }
            return ManifestData::default();
        }

        if let VehicleState::ReturningToDepot { spot, .. } = &world.vehicles[truck].vehicle.state {
            let depot = parking
                .return_depot(spot.id())
                .filter(|_| {
                    parking.vehicle_claimant(spot.id()) == Some(truck)
                        && spot.get(&map.parking).is_some()
                })
                .and_then(|company| {
                    let entity = world.companies.get(company)?;
                    entity.comp.trucks.contains(&truck).then_some(Endpoint {
                        soul: company.into(),
                        building: entity.comp.building,
                    })
                })
                .filter(|depot| depot.live(world, map, infos));
            return depot.map_or_else(ManifestData::default, |depot| ManifestData {
                state: ManifestState::EmptyReturn,
                destination: Some(depot.building),
                ..ManifestData::default()
            });
        }

        if let Some(returning) = self.returning.get(&truck) {
            let live = returning.depot.live(world, map, infos);
            let driver = manifest_driver(world, returning.depot, returning.driver, truck, None);
            return if let (true, Some(_)) = (live, driver) {
                ManifestData {
                    state: ManifestState::EmptyReturn,
                    driver: Some(returning.driver),
                    destination: Some(returning.depot.building),
                    ..ManifestData::default()
                }
            } else {
                ManifestData::default()
            };
        }

        if let Some(id) = self.load_index.get(truck) {
            let Some(load) = self.loads.get(&id).filter(|load| load.vehicle == truck) else {
                return ManifestData::default();
            };
            let depot = load.depot(world);
            let Some((human, Some(order))) =
                manifest_driver(world, depot, load.driver, truck, Some(id))
            else {
                return ManifestData::default();
            };
            if order != load.destination()
                || !load.destination.live(world, map, infos)
                || (!load.picked_up() && !load.source.live(world, map, infos))
            {
                return ManifestData::default();
            }
            let collecting = depot == load.destination;
            let (state, destination) = if collecting {
                if load.picked_up() {
                    (ManifestState::Loaded, load.destination())
                } else if load.used_truck
                    && human.router.target_dest != Some(Destination::Building(load.source()))
                {
                    (ManifestState::Unknown, load.source())
                } else {
                    (ManifestState::Collecting, load.source())
                }
            } else if load.accepted_departure || load.parking.destination.is_some() {
                (ManifestState::Loaded, load.destination())
            } else if load.used_truck {
                (ManifestState::Unknown, load.destination())
            } else {
                (ManifestState::Planned, load.destination())
            };
            return ManifestData {
                state,
                driver: Some(load.driver),
                destination: Some(destination),
                items: if state == ManifestState::Unknown {
                    ManifestItems::None
                } else {
                    ManifestItems::Quantities(&load.items)
                },
            };
        }

        let drivers = self.manifest_drivers.lock().unwrap();
        let mut result = ManifestData::default();
        if !self.load_index.ready || !drivers.ready(epoch) {
            result.state = ManifestState::IndexBuilding;
        }
        if let Some(assignment) = drivers.get(epoch, truck) {
            let depot = Endpoint {
                soul: assignment.company.into(),
                building: assignment.depot,
            };
            if depot.live(world, map, infos)
                && owns_truck_assignment(
                    &world.companies[assignment.company],
                    assignment.driver,
                    truck,
                )
            {
                if let Some((human, order)) =
                    manifest_driver(world, depot, assignment.driver, truck, None)
                {
                    result.driver = Some(assignment.driver);
                    result.destination = order.filter(|&order| {
                        human.router.selected_vehicle() == Some(truck)
                            && human.router.target_dest == Some(Destination::Building(order))
                            && map.get(order).is_some()
                    });
                }
            }
        }
        result
    }

    pub fn manifest_for(&self, vehicle: VehicleID) -> Option<&TruckLoad> {
        self.loads.values().find(|load| load.vehicle == vehicle)
    }

    /// Where the driver collects a load that the destination's own truck
    /// carries, if `depot` is that destination.
    pub(crate) fn pickup_for(&self, load: LoadId, depot: BuildingID) -> Option<BuildingID> {
        let manifest = self.loads.get(&load)?;
        (manifest.destination.building == depot).then_some(manifest.source.building)
    }

    pub(crate) fn record_truck_parking(
        &mut self,
        id: LoadId,
        driver: HumanID,
        truck: VehicleID,
        workplace: BuildingID,
        site: BuildingID,
        spot: ParkingSpotID,
    ) {
        let Some(load) = self.loads.get_mut(&id) else {
            return;
        };
        if (load.driver, load.vehicle) != (driver, truck) {
            return;
        }
        let pull = load.destination() == workplace;
        if pull && site == load.source() {
            load.used_truck = true;
            load.parking.picked_up = true;
        } else if site == load.destination() && (!pull || load.parking.picked_up) {
            load.used_truck = true;
            load.parking.destination = Some(spot);
        }
    }

    pub(crate) fn relocate_truck_parking(
        &mut self,
        truck: VehicleID,
        old: ParkingSpotID,
        new: Option<ParkingSpotID>,
    ) {
        if let Some(load) = self.loads.values_mut().find(|load| load.vehicle == truck) {
            if load.parking.destination == Some(old) {
                load.parking.destination = new;
            }
        }
    }

    pub fn truck_leg(&self, vehicle: VehicleID) -> Option<TruckLeg<'_>> {
        if let Some(fleet) = self.station_trucks.get(&vehicle) {
            let trip = fleet.trip.as_ref()?;
            let depot = fleet.station.building;
            let buyer = trip.buyer.building;
            let (origin, destination) = if trip.returning {
                (buyer, depot)
            } else {
                (depot, buyer)
            };
            return Some(TruckLeg {
                depot,
                origin: Some(origin),
                destination,
                driver: None,
                returning: trip.returning,
                items: &trip.items,
            });
        }
        if let Some(returning) = self.returning.get(&vehicle) {
            let depot = returning.depot.building;
            return Some(TruckLeg {
                depot,
                origin: None,
                destination: depot,
                driver: Some(returning.driver),
                returning: true,
                items: &[],
            });
        }
        let load = self.manifest_for(vehicle)?;
        Some(TruckLeg {
            depot: load.source(),
            origin: Some(load.source()),
            destination: load.destination(),
            driver: Some(load.driver),
            returning: false,
            items: &load.items,
        })
    }

    pub fn station_depot(&self, vehicle: VehicleID) -> Option<BuildingID> {
        self.station_trucks.get(&vehicle).map(|truck| truck.station.building)
    }

    /// Delivery outcomes and per-recipient receipts for an elapsed budget day.
    pub fn freight_day(&self, elapsed_day: u64) -> Option<&FreightDay> {
        self.days.get(&elapsed_day)
    }

    /// Begin tracking road loads due in this elapsed tick range. Begin before
    /// any of those loads can settle so early arrivals are included.
    pub fn observe_road_deadlines(&mut self, ticks: std::ops::Range<u64>) {
        self.road_deadlines = Some(RoadDeadlineWindow {
            ticks,
            settled: RoadDeadlineCounts::default(),
        });
    }

    /// Read after the window closes. A due load still in transit counts as a
    /// miss. Later settlement moves that same load to the settled counts.
    pub fn road_deadline_counts(&self) -> RoadDeadlineCounts {
        let Some(window) = &self.road_deadlines else {
            return RoadDeadlineCounts::default();
        };
        let outstanding = self
            .loads
            .values()
            .filter(|load| window.ticks.contains(&load.due_at))
            .count() as u64;
        RoadDeadlineCounts {
            due: window.settled.due + outstanding,
            on_time: window.settled.on_time,
        }
    }

    fn record_road_deadline(&mut self, due_at: u64, on_time: bool) {
        if let Some(window) = &mut self.road_deadlines {
            if window.ticks.contains(&due_at) {
                window.settled.due += 1;
                window.settled.on_time += u64::from(on_time);
            }
        }
    }

    fn day_mut(&mut self, now: u64) -> &mut FreightDay {
        let day = now / TICKS_PER_BUDGET_DAY;
        if !self.days.contains_key(&day) {
            self.days.retain(|&kept, _| kept + FREIGHT_DAYS_KEPT > day);
        }
        self.days.entry(day).or_default()
    }

    pub fn stock_for(&self, building: BuildingID) -> BTreeMap<ItemID, Stock> {
        let mut stock = BTreeMap::<_, Stock>::new();
        for shipment in self.shipments.values() {
            let ItemQuantity { item, units } = shipment.quantity;
            if shipment.source.building == building {
                stock.entry(item).or_default().reserved += units;
            }
            if shipment.destination.building == building {
                stock.entry(item).or_default().incoming += units;
            }
        }
        for load in self
            .loads
            .values()
            .filter(|load| load.destination() == building)
        {
            for &ItemQuantity { item, units } in &load.items {
                stock.entry(item).or_default().incoming += units;
            }
        }
        stock
    }

    pub fn incoming_loads(&self, building: BuildingID) -> impl Iterator<Item = &TruckLoad> {
        self.incoming_load_manifests(building).map(|(_, load)| load)
    }

    /// Active road manifests bound for this receiver in dispatch order.
    pub fn incoming_load_manifests(
        &self,
        building: BuildingID,
    ) -> impl Iterator<Item = (LoadId, &TruckLoad)> {
        self.loads.iter().filter_map(move |(&id, load)| {
            (load.destination.building == building).then_some((id, load))
        })
    }

    pub fn warehouse_policy(&self, company: CompanyID, storage: &WarehouseSpec) -> WarehousePolicy {
        self.policies
            .get(&company)
            .copied()
            .unwrap_or(storage.default_policy)
    }

    /// Units of shared warehouse space in use: on hand, queued or driving in,
    /// and outbound stock that returns if its trip is cancelled.
    pub fn warehouse_committed(
        &self,
        market: &Market,
        owner: SoulID,
        building: BuildingID,
        storage: &WarehouseSpec,
    ) -> u32 {
        let on_hand: u32 = stored_items(storage)
            .into_iter()
            .map(|item| market.capital(owner, item).max(0) as u32)
            .sum();
        let incoming: u32 = self
            .stock_for(building)
            .values()
            .map(|stock| stock.incoming + stock.reserved)
            .sum();
        let returnable: u32 = self.outgoing_loads(building).map(TruckLoad::units).sum();
        on_hand + incoming + returnable
    }

    /// Whether the warehouse is below its low watermark and refilling to high.
    pub fn is_restocking(&self, company: CompanyID) -> bool {
        self.restocking.contains(&company)
    }

    /// Recipients and items with a loaded truck on its way and not yet overdue,
    /// or an open import.
    pub(crate) fn inputs_in_transit(&self, now: u64) -> BTreeSet<(SoulID, ItemID)> {
        let loads = self
            .loads
            .values()
            .filter(|load| now < load.due_at)
            .flat_map(|load| {
                load.items
                    .iter()
                    .map(|line| (load.destination.soul, line.item))
            });
        let orders = self.imports.values().flat_map(|desk| {
            desk.orders
                .iter()
                .filter(|order| order.quantity.units > 0)
                .map(|order| (order.buyer.soul, order.quantity.item))
        });
        let trips = self
            .station_trucks
            .values()
            .filter_map(|truck| truck.trip.as_ref())
            .flat_map(|trip| trip.items.iter().map(|line| (trip.buyer.soul, line.item)));
        loads.chain(orders).chain(trips).collect()
    }

    /// Units imported for `(buyer, item)` that are on order or on a station truck.
    fn imports_pending(&self) -> BTreeMap<(Endpoint, ItemID), u64> {
        let mut units = BTreeMap::new();
        for order in self.imports.values().flat_map(|desk| &desk.orders) {
            *units.entry((order.buyer, order.quantity.item)).or_default() +=
                u64::from(order.quantity.units);
        }
        for trip in self
            .station_trucks
            .values()
            .filter_map(|truck| truck.trip.as_ref())
        {
            for line in &trip.items {
                *units.entry((trip.buyer, line.item)).or_default() += u64::from(line.units);
            }
        }
        units
    }

    pub(crate) fn can_dispatch_import(&self, trace: &FreightTrace, terminal: Endpoint) -> bool {
        trace.import_record_credit() != 0
            && self.imports.get(&terminal).is_some_and(|desk| {
                trace
                    .available_imports(terminal, desk)
                    .values()
                    .any(|&units| units > 0)
            })
    }

    pub(crate) fn rail_dispatch_gates(
        &mut self,
        map: &Map,
        station: BuildingID,
        stop: geom::Vec3,
    ) -> (&[RailGate], bool) {
        self.routes.refresh(map);
        let cached = self.routes.rail.contains_key(&station);
        (self.routes.rail_gates(map, station, stop), cached)
    }

    pub(crate) fn reserve_call(&self, trace: &mut FreightTrace, call: &mut CallManifest, now: u64) {
        if let Some(desk) = self.imports.get(&call.key.terminal) {
            trace.reserve_imports(call, desk, now);
        }
    }

    pub(crate) fn receive_call(
        &mut self,
        trace: &mut FreightTrace,
        call: &mut CallManifest,
        now: u64,
    ) -> u32 {
        let Some(desk) = self.imports.get_mut(&call.key.terminal) else {
            return 0;
        };
        trace.receive_imports(call, desk, now);
        desk.wanted_cargo()
    }

    pub(crate) fn close_call(
        &mut self,
        trace: &mut FreightTrace,
        call: CallManifest,
        terminal_live: bool,
        failure: Option<FreightFailure>,
        now: u64,
    ) {
        let terminal = call.key.terminal;
        let desk = self.imports.get_mut(&terminal);
        trace.close_call(call, desk, terminal_live, failure, now);
        if let (Some(index), Some(desk)) = (&mut self.import_index, self.imports.get(&terminal)) {
            index.reindex_orders(terminal, desk);
        }
    }

    #[cfg(test)]
    fn unload_train(&mut self, station: SoulID, capacity: u32) -> u32 {
        let Some(desk) = self
            .imports
            .iter_mut()
            .find_map(|(end, desk)| (end.soul == station).then_some(desk))
        else {
            return 0;
        };
        let mut room = capacity;
        for (&item, units) in &mut desk.on_rail {
            let unloaded = bounded_transfer(*units, room);
            *units -= u64::from(unloaded);
            room -= unloaded;
            *desk.stock.entry(item).or_default() += u64::from(unloaded);
            if room == 0 {
                break;
            }
        }
        desk.on_rail.retain(|_, units| *units > 0);
        desk.stock.retain(|_, units| *units > 0);
        desk.wanted_cargo()
    }

    /// Import stock waiting at a station for its trucks.
    pub fn import_stock(&self, station: BuildingID) -> BTreeMap<ItemID, u64> {
        self.imports
            .iter()
            .find_map(|(end, desk)| (end.building == station).then(|| desk.stock.clone()))
            .unwrap_or_default()
    }

    /// Live fleet assigned to this station, including trucks out on deliveries.
    pub fn station_fleet(&self, station: BuildingID) -> impl Iterator<Item = VehicleID> + '_ {
        self.station_trucks.iter().filter_map(move |(&id, truck)| {
            (truck.station.building == station).then_some(id)
        })
    }

    pub fn station_truck_runs(&self, endpoint: Endpoint) -> usize {
        self.station_trucks
            .values()
            .filter(|fleet| fleet.station == endpoint && fleet.trip.is_some())
            .count()
    }

    /// Why a company's input is not here yet, if imports are involved.
    pub fn import_status(&self, company: SoulID) -> Option<ImportStatus> {
        let ordered = self
            .imports
            .values()
            .flat_map(|desk| &desk.orders)
            .filter(|order| order.quantity.units > 0 && order.buyer.soul == company)
            .map(|order| order.ordered_at);
        let carried = self
            .station_trucks
            .values()
            .filter_map(|truck| truck.trip.as_ref())
            .filter(|trip| trip.buyer.soul == company && !trip.items.is_empty())
            .map(|trip| trip.ordered_at);
        if let Some(since) = ordered.chain(carried).min() {
            return Some(ImportStatus::Waiting { since });
        }
        if self.import_blockers.iter().any(|(&(end, _), blocker)| {
            end.soul == company && matches!(blocker, ImportBlocker::AdmissionHeld(_))
        }) {
            return Some(ImportStatus::Held);
        }
        self.no_import_route
            .iter()
            .any(|end| end.soul == company)
            .then_some(ImportStatus::NoRoute)
    }

    pub fn freight_demand(&self, sim: &Simulation, key: DemandKey) -> Option<FreightDemand> {
        let buyer = Endpoint {
            soul: SoulID::GoodsCompany(key.owner),
            building: key.building,
        };
        let map = sim.map();
        let infos = sim.read::<BuildingInfos>();
        let input = destination_input(sim.world(), &map, &infos, buyer, key.item)?;
        let market = sim.read::<Market>();
        let trace = sim.read::<FreightTrace>();
        let mut demand = FreightDemand {
            on_hand: on_hand(&market, buyer, key.item),
            batch_need: input.amount,
            target: import_target(input),
            ordered: 0,
            on_trucks: 0,
            terminal_stock: 0,
            blocker: self.import_blockers.get(&(buyer, key.item)).copied(),
        };
        for (&terminal, desk) in &self.imports {
            let units = desk
                .orders
                .iter()
                .filter(|order| order.buyer == buyer && order.quantity.item == key.item)
                .map(|order| u64::from(order.quantity.units))
                .sum::<u64>();
            if units == 0 {
                continue;
            }
            demand.ordered += units;
            let stock = desk.stock.get(&key.item).copied().unwrap_or(0);
            demand.terminal_stock += stock;
            let policy = trace.terminal_policy(terminal).policy;
            if stock > 0 && policy.max_truck_runs == 0 {
                demand.blocker = Some(ImportBlocker::TruckDispatchHeld(terminal));
            } else if stock == 0 && policy.max_calls == 0 {
                demand.blocker = Some(ImportBlocker::RailDispatchHeld(terminal));
            }
        }
        for trip in self
            .station_trucks
            .values()
            .filter_map(|fleet| fleet.trip.as_ref())
        {
            if trip.buyer == buyer {
                demand.on_trucks += trip
                    .items
                    .iter()
                    .filter(|line| line.item == key.item)
                    .map(|line| u64::from(line.units))
                    .sum::<u64>();
            }
        }
        for load in self.loads.values().filter(|load| load.destination == buyer) {
            demand.on_trucks += load
                .items
                .iter()
                .filter(|line| line.item == key.item)
                .map(|line| u64::from(line.units))
                .sum::<u64>();
        }
        Some(demand)
    }

    /// Companies with no import route, and those waiting too long for one.
    pub fn import_problems(&self, now: u64) -> ImportProblems {
        let mut slow = BTreeSet::new();
        for order in self.imports.values().flat_map(|desk| &desk.orders) {
            if order.quantity.units > 0 && now >= order.ordered_at + IMPORT_WAIT_WARNING {
                slow.insert(order.buyer.building);
            }
        }
        for trip in self
            .station_trucks
            .values()
            .filter_map(|truck| truck.trip.as_ref())
        {
            if !trip.items.is_empty() && now >= trip.ordered_at + IMPORT_WAIT_WARNING {
                slow.insert(trip.buyer.building);
            }
        }
        ImportProblems {
            no_route: self
                .no_import_route
                .iter()
                .map(|end| end.building)
                .collect(),
            slow: slow.into_iter().collect(),
        }
    }

    /// The warehouse's state at the last freight match, if it has been matched.
    pub fn warehouse_activity(&self, company: CompanyID) -> Option<WarehouseActivity> {
        self.activity.get(&company).copied()
    }

    /// Stores a warehouse policy. Queued exports return to the shelf and are
    /// matched again under the new policy. Reserve locally also recalls
    /// exports that are already on the road. Neither counts as a missed delivery.
    pub(crate) fn set_warehouse_policy(
        sim: &mut Simulation,
        company: CompanyID,
        policy: WarehousePolicy,
    ) {
        let (world, resources) = sim.world_res();
        let mut book = resources.write::<CargoBook>();
        // Compare with the policy in effect, which may be the prototype default.
        let current = world
            .companies
            .get(company)
            .and_then(|entity| entity.comp.proto.prototype().storage.as_ref())
            .map(|storage| book.warehouse_policy(company, storage));
        book.policies.insert(company, policy);
        if current == Some(policy) {
            return;
        }
        let exports = |source: Endpoint, dest: Endpoint| {
            source.soul == SoulID::GoodsCompany(company)
                && matches!(dest.soul, SoulID::FreightStation(_))
        };
        let shipments = book
            .shipments
            .iter()
            .filter_map(|(&id, shipment)| {
                exports(shipment.source, shipment.destination).then_some(id)
            })
            .collect();
        let loads = book
            .loads
            .iter()
            .filter(|_| policy == WarehousePolicy::ReserveLocally)
            .filter_map(|(&id, load)| exports(load.source, load.destination).then_some(id))
            .collect();
        release(
            &mut book,
            world,
            resources,
            shipments,
            loads,
            Release::Withdrawn,
        );
    }

    /// Whether any shipment or load exists.
    pub(crate) fn has_cargo(&self) -> bool {
        !self.shipments.is_empty() || !self.loads.is_empty()
    }

    pub(crate) fn forget_company(&mut self, company: CompanyID) {
        self.policies.remove(&company);
        self.restocking.remove(&company);
        self.restock_cutoffs.remove(&company);
        self.depot_departures.remove(&company);
        self.activity.remove(&company);
    }

    /// Whether the driver is bringing the empty truck back to its depot. A
    /// driver on a delivery holds the load in the assignment itself.
    pub(crate) fn is_returning(&self, driver: HumanID, truck: VehicleID) -> bool {
        self.returning
            .get(&truck)
            .is_some_and(|trip| trip.driver == driver)
    }

    /// How the company's output can leave by freight station. `None` for a
    /// company that exports nothing.
    pub fn export_access(&self, company: CompanyID) -> Option<ExportAccess> {
        self.export_access.get(&company).copied()
    }

    /// Rail service of the freight stations that accept the company's exports.
    /// `None` while none does.
    pub fn export_rail(&self, company: CompanyID) -> Option<RailService> {
        self.export_rail.get(&company).copied()
    }

    /// Units bound for a freight station from the building, booked or on the road.
    pub fn export_flow(&self, building: BuildingID) -> ExportFlow {
        let to_station =
            |destination: Endpoint| matches!(destination.soul, SoulID::FreightStation(_));
        ExportFlow {
            booked: self
                .shipments
                .values()
                .filter(|s| s.source.building == building && to_station(s.destination))
                .map(|s| s.quantity.units)
                .sum(),
            on_the_road: self
                .loads
                .values()
                .filter(|l| l.source.building == building && to_station(l.destination))
                .map(TruckLoad::units)
                .sum(),
        }
    }

    pub fn outgoing_loads(&self, building: BuildingID) -> impl Iterator<Item = &TruckLoad> {
        self.loads
            .values()
            .filter(move |load| load.source.building == building)
    }

    fn queued(&self) -> BTreeMap<StockKey, u32> {
        let mut units = BTreeMap::new();
        for shipment in self.shipments.values() {
            *units
                .entry((shipment.destination, shipment.quantity.item))
                .or_default() += shipment.quantity.units;
        }
        units
    }

    fn in_transit(&self) -> BTreeMap<StockKey, u32> {
        self.arriving(None)
    }

    /// Units on loaded trucks, only those not yet overdue at `now` if given.
    fn arriving(&self, now: Option<u64>) -> BTreeMap<StockKey, u32> {
        let mut units = BTreeMap::new();
        for load in self
            .loads
            .values()
            .filter(|load| now.is_none_or(|now| now < load.due_at))
        {
            for line in &load.items {
                *units.entry((load.destination, line.item)).or_default() += line.units;
            }
        }
        units
    }

    fn reserve(&mut self, market: &mut Market, shipment: Shipment) -> ShipmentId {
        let id = ShipmentId(self.next_token());
        let ItemQuantity { item, units } = shipment.quantity;
        market.produce(shipment.source.soul, item, -(units as i32));
        self.insert_shipment(id, shipment);
        id
    }

    /// A road route that matching may use: both ends reach the same driving
    /// component from their parking, and the route is not suspended.
    fn physical_route(&mut self, map: &Map, from: Endpoint, to: Endpoint, now: u64) -> bool {
        !self.is_suspended(map, from, to, now)
            && self.routes.reaches(map, from.building, to.building)
    }

    /// A reachable route whose outbound leg gave up and is cooling down.
    fn held_route(&mut self, map: &Map, from: Endpoint, to: Endpoint, now: u64) -> bool {
        self.is_suspended(map, from, to, now)
            && self.routes.reaches(map, from.building, to.building)
    }

    fn is_suspended(&self, map: &Map, from: Endpoint, to: Endpoint, now: u64) -> bool {
        leg_suspended(&self.suspended, map, from, to, now)
    }

    fn suspend_route(&mut self, map: &Map, from: Endpoint, to: Endpoint, now: u64) {
        self.suspended.insert(
            (from, to),
            SuspendedRoute {
                until: now + FAILED_ROUTE_COOLDOWN,
                topology: 0,
                roads: connected_roads(map, from, to),
            },
        );
    }
}

fn manifest_driver(
    world: &World,
    depot: Endpoint,
    driver: HumanID,
    truck: VehicleID,
    load: Option<LoadId>,
) -> Option<(&HumanEnt, Option<BuildingID>)> {
    let human = world.humans.get(driver)?;
    let work = human.work.as_ref()?;
    let WorkKind::Driver {
        truck: assigned,
        deliver_order,
        load: token,
    } = work.kind
    else {
        return None;
    };
    (work.workplace == depot.building
        && assigned == truck
        && token == load
        && work
            .employer
            .is_none_or(|company| depot.soul == SoulID::GoodsCompany(company)))
    .then_some((human, deliver_order))
}

/// A road edit may reopen any route. Suspended routes are matched again, and
/// queued shipments are checked on this tick's update instead of the next match.
pub(crate) fn on_topology_changed(sim: &mut Simulation) {
    {
        let mut book = sim.write::<CargoBook>();
        book.suspended.clear();
        book.topology_edited = true;
    }
    let lost = sim.write::<ParkingManagement>().reanchor_bays(
        &sim.map(),
        sim.world(),
        &sim.read::<BuildingInfos>(),
    );
    if lost.is_empty() {
        return;
    }
    sim.world.humans.edit_each(|_, human| {
        if human
            .router
            .has_reserved_spot(|spot| lost.contains_key(&spot))
        {
            human.router.reset_dest();
        }
    });
    let affected: Vec<_> = sim
        .world
        .vehicles
        .iter()
        .filter_map(|(id, vehicle)| {
            if !matches!(vehicle.vehicle.kind, VehicleKind::Truck) {
                return None;
            }
            let (spot, returning) = match &vehicle.vehicle.state {
                VehicleState::Parked(spot) | VehicleState::RoadToPark(_, _, spot) => (spot, false),
                VehicleState::ReturningToDepot { spot, .. } => (spot, true),
                _ => return None,
            };
            Some((id, *lost.get(&spot.id())?, returning))
        })
        .collect();
    for (truck, site, returning) in affected {
        if returning {
            crate::souls::lifecycle::reroute_truck_return(sim, truck);
        } else {
            crate::transportation::reanchor_freight_truck(sim, truck, site);
        }
    }
    crate::utils::scheduler::drain_commands(sim);
}

/// Whether the leg `from -> to` gave up and is cooling down on its current roads.
fn leg_suspended(
    suspended: &BTreeMap<(Endpoint, Endpoint), SuspendedRoute>,
    map: &Map,
    from: Endpoint,
    to: Endpoint,
    now: u64,
) -> bool {
    suspended
        .get(&(from, to))
        .is_some_and(|route| now < route.until && route.roads == connected_roads(map, from, to))
}

fn connected_roads(map: &Map, from: Endpoint, to: Endpoint) -> [Option<RoadID>; 2] {
    [from, to].map(|end| map.get(end.building).and_then(|b| b.connected_road))
}

#[derive(Clone, Copy)]
struct DispatchPolicy {
    capacity: u32,
    minimum: u32,
    max_wait: u64,
}

impl DispatchPolicy {
    fn for_prototype(proto: &GoodsCompanyPrototype) -> Option<Self> {
        if proto.n_trucks == 0 {
            return None;
        }
        let capacity = proto.cargo_capacity_units?;
        Some(Self {
            capacity,
            minimum: proto.dispatch_min_units.unwrap_or(capacity),
            max_wait: u64::from(
                proto
                    .dispatch_max_wait_ticks
                    .unwrap_or((2 * TICKS_PER_HOUR) as u32),
            ),
        })
    }

    fn quantity(self, reserved: u32, free: u32, age: u64, urgent: bool) -> u32 {
        let units = reserved.min(free).min(self.capacity);
        if urgent || age >= self.max_wait || units >= self.minimum.min(free) {
            units
        } else {
            0
        }
    }
}

pub(crate) fn uses_road_freight(
    proto: &GoodsCompanyPrototype,
    item: ItemID,
    growable_freight: bool,
) -> bool {
    (growable_freight || !proto.id.is_growable())
        && DispatchPolicy::for_prototype(proto).is_some()
        && !household_items().contains(&item)
}

/// Where a truck parks to serve a building, and the driving component it joins.
#[derive(Clone, Copy)]
struct ParkingAccess {
    component: usize,
    drive_pos: geom::Vec3,
}

/// Road reachability for freight, derived from the map and rebuilt when the
/// lane topology changes. Reachability compares the map's strongly connected
/// driving components, so reachability alone never runs a route search.
/// Driven lengths for warehouse placement and shift planning take one search
/// per ordered pair.
#[derive(Default)]
struct RouteCache {
    revision: (u64, u64),
    // Keyed by the building's road connection, which can change without a
    // lane topology change.
    access: BTreeMap<BuildingID, (Option<RoadID>, Option<ParkingAccess>)>,
    distances: BTreeMap<(BuildingID, BuildingID), Option<OrderedFloat<f32>>>,
    // Placing or removing the outside market does not change lane topology.
    rail_markets: Vec<BuildingID>,
    /// Stations whose platform has a rail route to the outside.
    rail: BTreeMap<BuildingID, Vec<RailGate>>,
    searches: u64,
}

#[derive(Clone, Copy)]
pub(crate) struct RailGate {
    pub outside: BuildingID,
    pub gate: RailAnchor,
    pub berth: RailAnchor,
}

impl RailGate {
    pub fn approach(
        self,
        tick: Tick,
        map: &Map,
        train: &TrainEnt,
        lane: LaneID,
    ) -> Option<(RailAnchor, Itinerary, RailLeg)> {
        let clearance = self.gate.clearance(map, train.locomotive.length)?;
        let departure = self.gate.departure_point(map, clearance)?;
        let (target, leg) = if lane == self.gate.lane
            && train.trans.pos.distance(clearance.position) <= 40.0
            && departure.before(train.trans.pos)
            && rear_clear_of_turns(&train.res)
        {
            (self.berth, RailLeg::Inbound)
        } else {
            (clearance, RailLeg::Positioning)
        };
        let route = target.route(tick, map, train.trans.pos, lane)?;
        Some((departure, route, leg))
    }
}

impl RouteCache {
    fn refresh(&mut self, map: &Map) {
        let revision = (map.identity(), map.walking_topology_generation);
        if self.revision != revision {
            *self = Self {
                revision,
                searches: self.searches,
                ..Self::default()
            };
        }
        if self.rail_markets != map.external_train_stations {
            self.rail_markets.clone_from(&map.external_train_stations);
            self.rail.clear();
        }
    }

    fn forget(&mut self, building: BuildingID) {
        self.access.remove(&building);
        self.rail.remove(&building);
        self.distances
            .retain(|&(from, to), _| from != building && to != building);
    }

    /// Mirrors the truck router: park near the door on a driving lane that is
    /// connected both ways with the building's own road.
    fn access(&mut self, map: &Map, id: BuildingID) -> Option<ParkingAccess> {
        self.refresh(map);
        let Some(building) = map.get(id) else {
            self.forget(id);
            return None;
        };
        let road = building.connected_road;
        if let Some(&(cached_road, access)) = self.access.get(&id) {
            if cached_road == road {
                return access;
            }
            self.forget(id);
        }
        let access = (|| {
            let connected = map.get(road?)?;
            let spot = ParkingManagement::default()
                .reserve_near(building.door_pos, map)
                .ok()?;
            let drive_pos = spot.park_pos(map)?;
            let lane = map.nearest_lane(drive_pos, LaneKind::Driving, None)?;
            let component = map.driving_component(lane)?;
            connected
                .lanes_iter()
                .any(|(lane, _)| map.driving_component(lane) == Some(component))
                .then_some(ParkingAccess {
                    component,
                    drive_pos,
                })
        })();
        self.access.insert(id, (road, access));
        access
    }

    /// Cache directed eligibility, including misses, for every live outside gate.
    fn rail_gates(&mut self, map: &Map, station: BuildingID, stop: geom::Vec3) -> &[RailGate] {
        self.refresh(map);
        self.rail.entry(station).or_insert_with(|| {
            let Some(station) = map.get(station) else {
                return Vec::new();
            };
            let berths = RailAnchor::for_platform(map, station, stop);
            if berths.is_empty() {
                return Vec::new();
            }
            let markets: Vec<_> = map.external_train_stations
                .iter()
                .filter_map(|&outside| {
                    let market = map.get(outside)?;
                    Some((outside, RailAnchor::for_market(map, market)))
                })
                .collect();
            for berth in berths {
                let gates: Vec<_> = markets
                    .iter()
                    .filter_map(|&(outside, ref anchors)| {
                        anchors.iter().find_map(|&gate| {
                            // Both legs must use the same directed rail network.
                            let departure = gate.departure_point(map, gate)?;
                            berth.route(Tick(0), map, departure.position, gate.lane)?;
                            gate.route(Tick(0), map, berth.position, berth.lane)?;
                            Some(RailGate { outside, gate, berth })
                        })
                    })
                    .collect();
                if !gates.is_empty() {
                    return gates;
                }
            }
            Vec::new()
        })
    }

    fn reaches(&mut self, map: &Map, from: BuildingID, to: BuildingID) -> bool {
        from != to
            && self
                .access(map, from)
                .zip(self.access(map, to))
                .is_some_and(|(from, to)| from.component == to.component)
    }

    fn distance(
        &mut self,
        map: &Map,
        from: BuildingID,
        to: BuildingID,
    ) -> Option<OrderedFloat<f32>> {
        if !self.reaches(map, from, to) {
            return None;
        }
        if let Some(&distance) = self.distances.get(&(from, to)) {
            return distance;
        }
        let (start, end) = (self.access[&from].1?, self.access[&to].1?);
        self.searches += 1;
        let distance = vehicle_distance(map, start.drive_pos, end.drive_pos);
        self.distances.insert((from, to), distance);
        distance
    }
}

fn vehicle_distance(map: &Map, start: geom::Vec3, end: geom::Vec3) -> Option<OrderedFloat<f32>> {
    let itinerary = Itinerary::route(Tick(0), start, end, map, PathKind::Vehicle)?;
    remaining_drive_distance(map, start, &itinerary).map(OrderedFloat)
}

fn remaining_drive_distance(map: &Map, start: geom::Vec3, itinerary: &Itinerary) -> Option<f32> {
    let route = itinerary.get_route()?;
    let local = itinerary.local_path();
    let mut length = local.last().map_or(0.0, |point| start.distance(*point))
        + local
            .windows(2)
            .map(|pair| pair[0].distance(pair[1]))
            .sum::<f32>();
    if let Some((last, intermediate)) = route.reversed_route.split_first() {
        for segment in intermediate {
            length += segment.raw_points(map)?.length();
        }
        let points = last.raw_points(map)?;
        let end = route.end_pos;
        let (projected, next_point) = points.project_segment(end);
        let segment = next_point.saturating_sub(1);
        length += points.as_slice()[..=segment]
            .windows(2)
            .map(|pair| pair[0].distance(pair[1]))
            .sum::<f32>();
        length += points.as_slice()[segment].distance(projected) + projected.distance(end);
    }
    Some(length)
}

#[derive(Clone, Copy)]
struct Input {
    destination: Endpoint,
    amount: u32,
    recipe_ticks: u64,
}

impl Input {
    fn new(destination: Endpoint, amount: i32, full_speed_batch_ticks: f64) -> Self {
        Self {
            destination,
            amount: amount as u32,
            recipe_ticks: full_speed_batch_ticks.ceil() as u64,
        }
    }

    fn target(self, policy: DispatchPolicy) -> u32 {
        // Recipes run around the clock. Carry stock through the gap in
        // driver coverage as well as through batching and travel.
        let during_lead = (BETWEEN_DRIVER_SHIFTS + policy.max_wait + DELIVERY_LEAD)
            .saturating_mul(u64::from(self.amount))
            .div_ceil(self.recipe_ticks.max(1));
        policy
            .capacity
            .saturating_add(during_lead.min(u64::from(u32::MAX)) as u32)
            .saturating_add(self.amount)
            .min(i32::MAX as u32)
    }

    fn storage_limit(self, policy: DispatchPolicy) -> u32 {
        // Leave unloading room above the reorder level so a small stock top-up
        // waits for more cargo instead of appearing to fill the destination.
        self.target(policy)
            .saturating_add(policy.capacity)
            .min(i32::MAX as u32)
    }
}

#[cfg(test)]
std::thread_local! {
    static TEST_BATCH_TICKS_SCALE: std::cell::Cell<f64> = const { std::cell::Cell::new(1.0) };
}

fn freight_batch_ticks(business: ActiveBusiness) -> Option<f64> {
    let ticks = business.rates().full_speed_batch_ticks;
    #[cfg(test)]
    let ticks = ticks.map(|ticks| ticks * TEST_BATCH_TICKS_SCALE.get());
    ticks
}

fn on_hand(market: &Market, endpoint: Endpoint, item: ItemID) -> u32 {
    market.capital(endpoint.soul, item).max(0) as u32
}

fn driver_truck(
    world: &World,
    source: Endpoint,
    company: CompanyID,
    driver: HumanID,
) -> Option<VehicleID> {
    let company = world.companies.get(company)?;
    let work = world.humans.get(driver)?.work.as_ref()?;
    let WorkKind::Driver { truck, .. } = work.kind else {
        return None;
    };
    (work.workplace == source.building
        && company.workers.0.contains(&driver)
        && owns_truck_assignment(company, driver, truck)
        && world
            .vehicles
            .get(truck)
            .is_some_and(|v| matches!(v.vehicle.kind, VehicleKind::Truck)))
    .then_some(truck)
}

fn assigned_drivers(
    world: &World,
    source: Endpoint,
    company: CompanyID,
) -> impl Iterator<Item = (HumanID, VehicleID)> + '_ {
    let entity = &world.companies[company];
    let proto = entity.comp.proto.prototype();
    let drivers = if proto.storage.is_some()
        || proto.n_trucks > 1
        || entity.comp.trucks.len() > 1
    {
        entity.workers.0.as_slice()
    } else {
        entity.comp.driver.as_slice()
    };
    drivers
        .iter()
        .filter_map(move |&driver| Some((driver, driver_truck(world, source, company, driver)?)))
}

fn assigned_driver(
    world: &World,
    source: Endpoint,
    company: CompanyID,
) -> Option<(HumanID, VehicleID)> {
    assigned_drivers(world, source, company).next()
}

/// A depot with an eligible collector whose pickup leg is open.
/// Booking retention and removals share this rule.
fn depot_can_collect(
    world: &World,
    suspended: &BTreeMap<(Endpoint, Endpoint), SuspendedRoute>,
    map: &Map,
    shipment: &Shipment,
    now: u64,
    eligible: impl FnMut((HumanID, VehicleID)) -> bool,
) -> bool {
    let SoulID::GoodsCompany(depot) = shipment.destination.soul else {
        return false;
    };
    let Some(entity) = world.companies.get(depot) else {
        return false;
    };
    entity.comp.proto.prototype().storage.is_some()
        && assigned_drivers(world, shipment.destination, depot).any(eligible)
        && !leg_suspended(suspended, map, shipment.destination, shipment.source, now)
}

fn can_start_delivery(
    world: &World,
    time: &GameTime,
    source: Endpoint,
    driver: HumanID,
    truck: VehicleID,
) -> bool {
    let human = &world.humans[driver];
    let work = human.work.as_ref().unwrap();
    matches!(
        work.kind,
        WorkKind::Driver {
            load: None,
            deliver_order: None,
            ..
        }
    ) && work.work_inter.is_active(&time.daytime)
        && !work.shift_ending(time, DEPARTURE_CUTOFF_MINUTES)
        && human.location == Location::Building(source.building)
        && world.vehicles[truck].vehicle.state.is_parked()
}

/// The company's drivers that can set out now, earliest shift end first.
fn ready_drivers(
    world: &World,
    time: &GameTime,
    depot: Endpoint,
    company: CompanyID,
) -> Vec<(HumanID, VehicleID)> {
    let mut drivers: Vec<_> = assigned_drivers(world, depot, company)
        .filter(|&(driver, truck)| can_start_delivery(world, time, depot, driver, truck))
        .collect();
    drivers.sort_unstable_by_key(|&(driver, _)| {
        let work = world.humans[driver].work.as_ref().unwrap();
        (DriverWindow::new(work, time, 0).shift_end, driver)
    });
    drivers
}

fn has_fleet(world: &World, company: CompanyID) -> bool {
    world.companies[company]
        .comp
        .trucks
        .iter()
        .any(|&truck| world.vehicles.contains_key(truck))
}

fn owns_assignment(
    world: &World,
    source: Endpoint,
    company: CompanyID,
    driver: HumanID,
    truck: VehicleID,
) -> bool {
    driver_truck(world, source, company, driver) == Some(truck)
}

pub(crate) fn owns_truck_assignment(
    company: &CompanyEnt,
    driver: HumanID,
    truck: VehicleID,
) -> bool {
    let proto = company.comp.proto.prototype();
    company.comp.trucks.contains(&truck)
        && (company.comp.driver == Some(driver)
            || proto.storage.is_some()
            || proto.n_trucks > 1
            || company.comp.trucks.len() > 1)
}

/// Physical items a warehouse can hold, without duplicates. Household items
/// never travel by road freight.
pub fn stored_items(spec: &WarehouseSpec) -> BTreeSet<ItemID> {
    spec.accepted_items
        .iter()
        .copied()
        .filter(|item| !household_items().contains(item))
        .collect()
}

struct Warehouse {
    id: CompanyID,
    endpoint: Endpoint,
    spec: &'static WarehouseSpec,
    restock: DepotRestock,
    items: BTreeSet<ItemID>,
    policy: WarehousePolicy,
    dispatch: DispatchPolicy,
    staffed: bool,
    on_hand: u32,
    /// On-hand plus incoming units, in total and per item.
    staged: u32,
    staged_items: BTreeMap<ItemID, u32>,
    /// Staged units plus outbound units that may return after a cancellation.
    committed: u32,
}

fn straight_distance(map: &Map, from: Endpoint, to: Endpoint) -> (OrderedFloat<f32>, Endpoint) {
    (
        OrderedFloat(
            map.buildings()[from.building]
                .door_pos
                .distance2(map.buildings()[to.building].door_pos),
        ),
        to,
    )
}

fn driving_ticks(metres: f32) -> u64 {
    (metres / FREIGHT_PACE_METERS_PER_SECOND * TICKS_PER_REALTIME_SECOND as f32).ceil() as u64
}

fn round_trip_ticks(
    routes: &mut RouteCache,
    map: &Map,
    source: Endpoint,
    dest: Endpoint,
) -> Option<u64> {
    let outbound = routes.distance(map, source.building, dest.building)?;
    let inbound = routes.distance(map, dest.building, source.building)?;
    Some(driving_ticks(outbound.0 + inbound.0) + HANDLING_TICKS)
}

#[derive(Clone)]
struct DriverWindow {
    ready_at: u64,
    shift_end: u64,
    departures: u32,
}

impl DriverWindow {
    fn can_depart(&self) -> bool {
        self.departures > 0 && self.shift_end.saturating_sub(self.ready_at) >= DEPARTURE_CUTOFF
    }

    // Start with the current shift, or the next one if the driver is off duty.
    // Ten hours also bounds the planning horizon for an always-active roster.
    fn new(work: &crate::souls::desire::Work, time: &GameTime, busy_ticks: u64) -> Self {
        let wait = work.work_inter.dist_start(&time.daytime);
        let start = time.daytime.gamesec() + wait;
        let (mut fits, mut limit) = (0, 10 * SECONDS_PER_HOUR + 1);
        while limit - fits > 1 {
            let middle = (fits + limit) / 2;
            if work.work_inter.is_active(&DayTime::new(start + middle)) {
                fits = middle;
            } else {
                limit = middle;
            }
        }
        let wait = game_secs_to_ticks(wait as u64);
        Self {
            ready_at: wait.max(busy_ticks),
            shift_end: wait + game_secs_to_ticks(fits as u64),
            departures: DEPARTURES_PER_DRIVER + SURPLUS_DEPARTURES_PER_DRIVER,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct DepartureOrder {
    routine: bool,
    oldest: ShipmentId,
}

struct QueuedRoute {
    order: DepartureOrder,
    units: u32,
    trip_ticks: u64,
    /// Bound for a warehouse or a freight station.
    surplus: bool,
}

struct DepartureQueue {
    capacity: u32,
    windows: Vec<DriverWindow>,
    queued: BTreeMap<Endpoint, QueuedRoute>,
    /// Departures booked in total, including surplus ones.
    queued_departures: u32,
    queued_surplus: u32,
}

impl DepartureQueue {
    /// Drivers with a window to set out in. One who is busy through the
    /// cutoff has no departure to keep, so none counts toward the quotas.
    fn usable_windows(&self) -> u32 {
        self.windows.iter().filter(|window| window.can_depart()).count() as u32
    }

    /// Departures the drivers keep for orders from recipes.
    fn departure_limit(&self) -> u32 {
        self.usable_windows() * DEPARTURES_PER_DRIVER
    }

    fn surplus_limit(&self) -> u32 {
        self.usable_windows() * SURPLUS_DEPARTURES_PER_DRIVER
    }

    /// Departures free for a route of its kind.
    fn free_departures(&self, surplus: bool) -> u32 {
        if surplus {
            self.surplus_limit().saturating_sub(self.queued_surplus)
        } else {
            self.departure_limit()
                .saturating_sub(self.queued_departures - self.queued_surplus)
        }
    }

    fn has_room(&self, destination: Endpoint, urgent: bool, surplus: bool) -> bool {
        let queued = self.queued.get(&destination).map_or(0, |route| route.units);
        if urgent && queued >= self.capacity {
            return false;
        }
        (queued % self.capacity != 0 || self.free_departures(surplus) > 0)
            && self.windows.iter().any(DriverWindow::can_depart)
    }

    fn plan(windows: &mut [DriverWindow], trip_ticks: u64, departures: u32) -> u32 {
        for planned in 0..departures {
            let Some(window) = windows
                .iter_mut()
                .filter(|window| window.can_depart())
                .min_by_key(|window| (window.ready_at, window.shift_end))
            else {
                return planned;
            };
            // The final trip can return after the shift if it leaves before cutoff.
            window.ready_at = window.ready_at.saturating_add(trip_ticks);
            window.departures -= 1;
        }
        departures
    }

    /// Books departures for up to `wanted` more units and returns the units
    /// booked. `None` means no departure time is left for any of them, which is
    /// a capacity refusal. `Some(0)` is a booking that already covers the order.
    fn reserve(
        &mut self,
        destination: Endpoint,
        wanted: u32,
        trip_ticks: u64,
        order: DepartureOrder,
        urgent: bool,
        surplus: bool,
    ) -> Option<u32> {
        let (queued, order) = self.queued.get(&destination).map_or((0, order), |route| {
            (
                route.units,
                DepartureOrder {
                    routine: route.order.routine && order.routine,
                    oldest: route.order.oldest,
                },
            )
        });
        let old_departures = queued.div_ceil(self.capacity);
        let extra_departures = self.free_departures(surplus);
        let max_units = self
            .capacity
            .saturating_mul(old_departures + extra_departures);
        let target = queued.saturating_add(wanted).min(max_units);
        let target = if urgent {
            target.min(self.capacity)
        } else {
            target
        };
        if target <= queued {
            // An urgent order that already has a truckload is covered. Any
            // other order that adds nothing found every departure taken.
            return (urgent && queued >= self.capacity).then_some(0);
        }

        // Inserting an urgent route ahead of a routine booking can let both
        // depart. A later route cannot use time an earlier one needs.
        let mut earlier: Vec<_> = self
            .queued
            .iter()
            .filter(|&(endpoint, route)| *endpoint != destination && route.order < order)
            .map(|(_, route)| route)
            .collect();
        earlier.sort_unstable_by_key(|route| route.order);
        let mut windows = self.windows.clone();
        let (mut earlier_departures, mut earlier_routine) = (0, 0);
        for route in earlier {
            let planned = Self::plan(
                &mut windows,
                route.trip_ticks,
                route.units.div_ceil(self.capacity),
            );
            earlier_departures += planned;
            if !route.surplus {
                earlier_routine += planned;
            }
        }
        let mut departures = target.div_ceil(self.capacity);
        if !surplus {
            // A short window counts as a full one in the quotas but can set out
            // fewer times. Recipes get their share of the departures that exist.
            let spare = Self::plan(&mut windows.clone(), trip_ticks, u32::MAX);
            let share = ((earlier_departures + spare) * DEPARTURES_PER_DRIVER)
                .div_ceil(DEPARTURES_PER_DRIVER + SURPLUS_DEPARTURES_PER_DRIVER);
            departures = departures.min(
                share
                    .min(self.departure_limit())
                    .saturating_sub(earlier_routine),
            );
        }
        let planned = Self::plan(&mut windows, trip_ticks, departures);
        let total = target.min(planned.saturating_mul(self.capacity));
        let units = total.saturating_sub(queued);
        if units == 0 {
            return None;
        }
        let added = total.div_ceil(self.capacity) - old_departures;
        self.queued_departures += added;
        if surplus {
            self.queued_surplus += added;
        }
        self.queued.insert(
            destination,
            QueuedRoute {
                order,
                units: total,
                trip_ticks,
                surplus,
            },
        );
        Some(units)
    }
}

struct Matching<'a> {
    book: &'a mut CargoBook,
    market: &'a mut Market,
    map: &'a Map,
    queued: BTreeMap<StockKey, u32>,
    in_transit: BTreeMap<StockKey, u32>,
    outbound: BTreeSet<StockKey>,
    departures: BTreeMap<Endpoint, DepartureQueue>,
    /// Warehouses and freight stations: what goes there is surplus.
    surplus_destinations: BTreeSet<Endpoint>,
    /// Warehouses with a driver ready to set out, by what their trucks carry.
    pullers: BTreeMap<Endpoint, Pullers>,
    /// Sources with a driver ready to set out.
    ready_sources: BTreeSet<Endpoint>,
    /// Trips warehouses make to a supplier, by warehouse and supplier. They
    /// start in the same update, after the dispatch that serves bookings, so
    /// none is kept between matches.
    pulls: BTreeMap<(Endpoint, Endpoint), PullTrip>,
    now: u64,
}

/// A warehouse's drivers that can set out now.
struct Pullers {
    capacity: u32,
    minimum: u32,
    /// Trips the drivers can still take. A trip is started with whichever
    /// driver is ready once bookings have taken theirs.
    drivers: usize,
}

/// A warehouse's own truck sent to load at a supplier.
struct PullTrip {
    trip_ticks: u64,
    /// The depot was refilling when the trip was planned. The match clears that
    /// once the trip fills the shelf to its high watermark; a trip that does not
    /// start gives the units back, and the depot must keep refilling.
    restocking: bool,
    items: BTreeMap<ItemID, u32>,
    /// Observed bookings the load takes units from.
    portions: Vec<(ShipmentId, u32)>,
}

impl PullTrip {
    fn units(&self) -> u32 {
        self.items.values().sum()
    }
}

impl Matching<'_> {
    fn queue(
        &mut self,
        source: Endpoint,
        destination: Endpoint,
        item: ItemID,
        wanted: u32,
        urgent: bool,
        stocked_out: bool,
    ) -> u32 {
        if wanted == 0 {
            return 0;
        }
        let surplus = self.surplus_destinations.contains(&destination);
        let room = self.departures[&source].has_room(destination, urgent, surplus);
        // A warehouse with a driver ready collects from a supplier that has no
        // truck free to bring the stock, or none to spare for the booking.
        let can_pull = self.pullers.contains_key(&destination);
        let pull_first = !room || !self.ready_sources.contains(&source);
        if can_pull && pull_first {
            let units = self.pull(source, destination, item, wanted);
            if units > 0 {
                return units;
            }
        }
        if !room {
            self.starved(source, destination);
            return 0;
        }
        let Some(ticks) = round_trip_ticks(&mut self.book.routes, self.map, source, destination)
        else {
            return 0;
        };
        let order = DepartureOrder {
            routine: !stocked_out,
            oldest: ShipmentId(self.book.next_id),
        };
        let queue = self.departures.get_mut(&source).unwrap();
        let units = match queue.reserve(destination, wanted, ticks, order, urgent, surplus) {
            Some(0) => return 0,
            Some(units) => units,
            None => {
                if can_pull && !pull_first {
                    let units = self.pull(source, destination, item, wanted);
                    if units > 0 {
                        return units;
                    }
                }
                self.starved(source, destination);
                return 0;
            }
        };
        self.book.reserve(
            self.market,
            Shipment {
                source,
                destination,
                quantity: ItemQuantity { item, units },
                reserved_at: self.now,
            },
        );
        *self.queued.entry((destination, item)).or_default() += units;
        units
    }

    /// Stock that could not get a departure: fleet growth and the inspector
    /// hear about the refusal.
    fn starved(&mut self, source: Endpoint, destination: Endpoint) {
        self.book.truck_starved.insert(destination);
        self.book.source_starved.insert(source);
    }

    /// Sends the warehouse's own truck to the supplier for up to `wanted`
    /// units, as many as the truck carries. Stock leaves the supplier now and
    /// counts as on its way to the warehouse.
    fn pull(&mut self, source: Endpoint, warehouse: Endpoint, item: ItemID, wanted: u32) -> u32 {
        let key = (warehouse, source);
        let carried = self.pulls.get(&key).map_or(0, PullTrip::units);
        // A leg that gave up is not driven again before its cooldown ends.
        if carried == 0 && !self.book.physical_route(self.map, warehouse, source, self.now) {
            return 0;
        }
        let Some(pullers) = self.pullers.get_mut(&warehouse) else {
            return 0;
        };
        let units = wanted.min(pullers.capacity.saturating_sub(carried));
        if carried == 0 {
            if units < pullers.minimum.min(pullers.capacity) || pullers.drivers == 0 {
                return 0;
            }
            let Some(trip_ticks) =
                round_trip_ticks(&mut self.book.routes, self.map, warehouse, source)
            else {
                return 0;
            };
            pullers.drivers -= 1;
            self.pulls.insert(
                key,
                PullTrip {
                    trip_ticks,
                    restocking: matches!(warehouse.soul, SoulID::GoodsCompany(depot)
                        if self.book.restocking.contains(&depot)),
                    items: BTreeMap::new(),
                    portions: Vec::new(),
                },
            );
        }
        if units == 0 {
            return 0;
        }
        *self
            .pulls
            .get_mut(&key)
            .unwrap()
            .items
            .entry(item)
            .or_default() += units;
        self.market.produce(source.soul, item, -(units as i32));
        *self.queued.entry((warehouse, item)).or_default() += units;
        units
    }

    fn incoming(&self, key: StockKey) -> u32 {
        self.queued.get(&key).copied().unwrap_or(0)
            + self.in_transit.get(&key).copied().unwrap_or(0)
    }

    /// The recipe cannot run even after the stock already on its way arrives.
    fn short(&self, input: Input, item: ItemID) -> bool {
        on_hand(self.market, input.destination, item) + self.incoming((input.destination, item))
            < input.amount
    }

    fn deficit(&self, policy: DispatchPolicy, input: Input, item: ItemID) -> u32 {
        let stock = on_hand(self.market, input.destination, item);
        input
            .target(policy)
            .saturating_sub(stock.saturating_add(self.incoming((input.destination, item))))
    }

    /// Units of `available` a reorder for the input would take now.
    fn wanted(&self, policy: DispatchPolicy, input: Input, item: ItemID, available: u32) -> u32 {
        let key = (input.destination, item);
        let pending = self.queued.get(&key).copied().unwrap_or(0);
        let stock = on_hand(self.market, input.destination, item);
        let deficit = self.deficit(policy, input, item);
        // Allow smaller orders when some stock is queued or the recipe cannot run.
        if pending == 0 && deficit < policy.minimum && stock >= input.amount {
            return 0;
        }
        deficit.min(available)
    }

    fn reserve_for_input(
        &mut self,
        policy: DispatchPolicy,
        source: Endpoint,
        input: Input,
        item: ItemID,
        available: u32,
        urgent: bool,
    ) -> u32 {
        let units = self.wanted(policy, input, item, available);
        let stocked_out = on_hand(self.market, input.destination, item) < input.amount;
        self.queue(source, input.destination, item, units, urgent, stocked_out)
    }

    fn route(&mut self, from: Endpoint, to: Endpoint) -> bool {
        self.book.physical_route(self.map, from, to, self.now)
    }

    /// A suspended route that still reaches its consumer. Its reorder stays
    /// on hand, so a failure that may be passing does not export it.
    fn held_route(&mut self, from: Endpoint, to: Endpoint) -> bool {
        self.book.held_route(self.map, from, to, self.now)
    }

    fn road_distance(&mut self, from: Endpoint, to: Endpoint) -> Option<OrderedFloat<f32>> {
        if !self.route(from, to) {
            return None;
        }
        self.book
            .routes
            .distance(self.map, from.building, to.building)
    }

    fn nearest_station(&mut self, from: Endpoint, stations: &[Endpoint]) -> Option<Endpoint> {
        stations
            .iter()
            .copied()
            .filter_map(|station| {
                self.road_distance(from, station)
                    .map(|distance| (distance, station))
            })
            .min()
            .map(|(_, station)| station)
    }

    /// A staffed producer at least as close as the warehouse already holds
    /// enough stock to cover the recipe's reorder.
    fn direct_supply_covers(
        &mut self,
        producers: &[Endpoint],
        policy: DispatchPolicy,
        input: Input,
        item: ItemID,
        warehouse_distance: OrderedFloat<f32>,
    ) -> bool {
        let destination = input.destination;
        if on_hand(self.market, destination, item) < input.amount {
            return false;
        }
        let deficit = self.deficit(policy, input, item).max(1);
        producers.iter().any(|&producer| {
            on_hand(self.market, producer, item) >= deficit
                && self
                    .road_distance(producer, destination)
                    .is_some_and(|distance| distance <= warehouse_distance)
        })
    }

    fn warehouse_output(
        &mut self,
        warehouse: &mut Warehouse,
        inputs: &BTreeMap<ItemID, Vec<Input>>,
        staffed_producers: &BTreeMap<ItemID, Vec<Endpoint>>,
        stations: &[Endpoint],
        urgent: bool,
    ) {
        if !warehouse.staffed {
            return;
        }
        let source = warehouse.endpoint;
        let policy = warehouse.dispatch;
        let before: BTreeMap<_, _> = warehouse
            .items
            .iter()
            .map(|&item| (item, on_hand(self.market, source, item)))
            .filter(|&(_, units)| units > 0)
            .collect();
        let mut stock = before.clone();

        // Local recipes claim stock for every item before anything is exported.
        // Open routes are served first, then suspended ones keep their reorder on site.
        let mut used_locally = BTreeSet::new();
        let mut kept = BTreeMap::<ItemID, u32>::new();
        for (&item, available) in &mut stock {
            let mut candidates = inputs.get(&item).cloned().unwrap_or_default();
            candidates.sort_unstable_by_key(|input| {
                (
                    on_hand(self.market, input.destination, item) >= input.amount,
                    straight_distance(self.map, source, input.destination),
                )
            });
            let mut held = Vec::new();
            for input in candidates {
                if urgent && !self.short(input, item) {
                    continue;
                }
                let Some(distance) = self.road_distance(source, input.destination) else {
                    if !urgent && self.held_route(source, input.destination) {
                        used_locally.insert(item);
                        held.push(input);
                    }
                    continue;
                };
                used_locally.insert(item);
                if *available == 0 {
                    break;
                }
                let producers = staffed_producers.get(&item).map_or(&[][..], Vec::as_slice);
                if self.direct_supply_covers(producers, policy, input, item, distance) {
                    continue;
                }
                *available -=
                    self.reserve_for_input(policy, source, input, item, *available, urgent);
            }
            for input in held {
                let units = self.wanted(policy, input, item, *available);
                *available -= units;
                *kept.entry(item).or_default() += units;
            }
        }

        // The watermarks apply to the shared space. Items no reachable recipe
        // uses are surplus down to the low watermark and leave first. Items
        // local recipes use leave only from above the high watermark.
        if !urgent && warehouse.policy != WarehousePolicy::ReserveLocally {
            let held: u32 = stock.values().sum();
            let mut above_low = held.saturating_sub(warehouse.restock.low);
            let mut above_high = held.saturating_sub(warehouse.restock.high);
            let station = (above_low > 0)
                .then(|| self.nearest_station(source, stations))
                .flatten();
            for local in [false, true] {
                let Some(station) = station else {
                    break;
                };
                for (&item, available) in &mut stock {
                    if used_locally.contains(&item) != local || item.prototype().optout_exttrade {
                        continue;
                    }
                    let budget = if local { above_high } else { above_low };
                    let units = (*available).min(budget).min(policy.capacity);
                    // Keep at most one unsent export batch per item.
                    if units == 0
                        || self.book.shipments.values().any(|s| {
                            s.source == source
                                && s.destination == station
                                && s.quantity.item == item
                        })
                    {
                        continue;
                    }
                    let units = self.queue(source, station, item, units, false, false);
                    *available -= units;
                    above_low -= units;
                    above_high = above_high.saturating_sub(units);
                }
            }
        }

        // Stock kept on site for a suspended route has not left.
        for (item, units) in before {
            let sent = units - stock[&item] - kept.get(&item).copied().unwrap_or(0);
            if sent > 0 {
                warehouse.on_hand -= sent;
                warehouse.staged -= sent;
                *warehouse.staged_items.entry(item).or_default() -= sent;
                self.outbound.insert((source, item));
            }
        }
    }

    fn warehouse_input(
        &mut self,
        source: Endpoint,
        item: ItemID,
        inputs: &[Input],
        warehouses: &mut [Warehouse],
        stations: &[Endpoint],
        mut available: u32,
    ) -> u32 {
        // An unstaffed warehouse could not pass the stock on.
        let mut candidates: Vec<_> = warehouses
            .iter_mut()
            .filter(|warehouse| {
                warehouse.staffed
                    && warehouse.items.contains(&item)
                    && !self.outbound.contains(&(warehouse.endpoint, item))
            })
            .collect();
        candidates.sort_unstable_by_key(|warehouse| {
            straight_distance(self.map, source, warehouse.endpoint)
        });
        for warehouse in candidates {
            let dest = warehouse.endpoint;
            let room = warehouse
                .spec
                .capacity_units
                .saturating_sub(warehouse.committed);
            if room == 0 {
                continue;
            }
            let Some(inbound) = self.road_distance(source, dest) else {
                continue;
            };
            // The warehouse helps a reachable recipe that is short or closer to it.
            let mut serves_local = false;
            for &input in inputs {
                let consumer = input.destination;
                let Some(local) = self.road_distance(dest, consumer) else {
                    continue;
                };
                if self.short(input, item)
                    || self
                        .road_distance(source, consumer)
                        .is_none_or(|direct| local < direct)
                {
                    serves_local = true;
                    break;
                }
            }
            let surplus = warehouse.policy == WarehousePolicy::ExportSurplus
                && !item.prototype().optout_exttrade
                && self.nearest_station(dest, stations).is_some_and(|station| {
                    let direct = self
                        .road_distance(source, station)
                        .unwrap_or(OrderedFloat(f32::INFINITY));
                    inbound < direct
                        && self
                            .road_distance(dest, station)
                            .is_some_and(|onward| onward < direct)
                });
            let missing = warehouse.staged_items.get(&item).copied().unwrap_or(0) == 0;
            let limit = if surplus {
                warehouse.spec.capacity_units
            } else if serves_local && self.book.restocking.contains(&warehouse.id) {
                warehouse.restock.high
            } else if serves_local && missing {
                // Space above the watermark still takes one load of a locally
                // used item the warehouse holds none of.
                warehouse.staged + warehouse.dispatch.capacity
            } else {
                continue;
            };
            let wanted = available
                .min(limit.saturating_sub(warehouse.staged))
                .min(room);
            let units = self.queue(source, dest, item, wanted, false, false);
            if units == 0 {
                continue;
            }
            warehouse.staged += units;
            *warehouse.staged_items.entry(item).or_default() += units;
            warehouse.committed += units;
            available -= units;
            if warehouse.staged >= warehouse.restock.high {
                self.book.stop_restocking(warehouse);
            }
            if available == 0 {
                break;
            }
        }
        available
    }
}

struct ShipmentRoute {
    order: DepartureOrder,
    source: Endpoint,
    destination: Endpoint,
    shipments: Vec<ShipmentId>,
}

fn ordered_shipment_routes(
    book: &CargoBook,
    world: &World,
    map: &Map,
    infos: &BuildingInfos,
    market: &Market,
) -> Vec<ShipmentRoute> {
    let mut routes = BTreeMap::<_, Vec<_>>::new();
    for (&id, shipment) in &book.shipments {
        routes
            .entry((shipment.source, shipment.destination))
            .or_default()
            .push(id);
    }
    let mut routes: Vec<_> = routes
        .into_iter()
        .map(|((source, destination), ids)| {
            let routine = ids.iter().all(|id| {
                let item = book.shipments[id].quantity.item;
                !input_stocked_out(world, map, infos, market, destination, item)
            });
            ShipmentRoute {
                order: DepartureOrder {
                    routine,
                    oldest: ids[0],
                },
                source,
                destination,
                shipments: ids,
            }
        })
        .collect();
    routes.sort_unstable_by_key(|route| route.order);
    routes
}

fn return_drive_ticks(
    routes: &mut RouteCache,
    map: &Map,
    source: Endpoint,
    truck: &VehicleEnt,
    driver_aboard: bool,
) -> u64 {
    let start = truck.trans.pos;
    let remaining = if driver_aboard {
        remaining_drive_distance(map, start, &truck.it)
    } else {
        None
    };
    let distance = remaining.or_else(|| {
        let end = routes.access(map, source.building)?.drive_pos;
        vehicle_distance(map, start, end).map(|distance| distance.0)
    });
    // A return without a viable route contributes no departure window until
    // routing recovers or the truck is recalled.
    distance.map_or(u64::MAX, |metres| driving_ticks(metres) + HANDLING_TICKS)
}

fn departure_queues(
    book: &mut CargoBook,
    world: &World,
    map: &Map,
    time: &GameTime,
    now: u64,
    routes: Vec<ShipmentRoute>,
    sources: impl Iterator<Item = (CompanyID, Endpoint, DispatchPolicy)>,
) -> BTreeMap<Endpoint, DepartureQueue> {
    let mut queued = BTreeMap::<_, BTreeMap<_, _>>::new();
    for ShipmentRoute {
        order,
        source,
        destination,
        shipments,
    } in routes
    {
        let units = shipments
            .iter()
            .map(|id| book.shipments[id].quantity.units)
            .sum();
        let trip_ticks =
            round_trip_ticks(&mut book.routes, map, source, destination).unwrap_or(DELIVERY_LEAD);
        let surplus = match destination.soul {
            SoulID::FreightStation(_) => true,
            SoulID::GoodsCompany(id) => world
                .companies
                .get(id)
                .is_some_and(|company| company.comp.proto.prototype().storage.is_some()),
            _ => false,
        };
        queued.entry(source).or_default().insert(
            destination,
            QueuedRoute {
                order,
                units,
                trip_ticks,
                surplus,
            },
        );
    }
    let loads: BTreeMap<_, _> = book
        .loads
        .values()
        .map(|load| (load.vehicle, load))
        .collect();
    sources
        .map(|(company, source, policy)| {
            let windows = assigned_drivers(world, source, company)
                .map(|(driver, truck)| {
                    let human = &world.humans[driver];
                    let work = human.work.as_ref().unwrap();
                    let busy = if let Some(load) = loads.get(&truck) {
                        let far = if load.destination == source {
                            load.source
                        } else {
                            load.destination
                        };
                        round_trip_ticks(&mut book.routes, map, source, far)
                            .unwrap_or(DELIVERY_LEAD)
                            .saturating_sub(now.saturating_sub(load.departed_at))
                    } else if book.returning.contains_key(&truck) {
                        return_drive_ticks(
                            &mut book.routes,
                            map,
                            source,
                            &world.vehicles[truck],
                            human.location == Location::Vehicle(truck),
                        )
                    } else {
                        0
                    };
                    DriverWindow::new(work, time, busy)
                })
                .collect();
            let queued = queued.remove(&source).unwrap_or_default();
            let departures = |surplus: bool| {
                queued
                    .values()
                    .filter(|route| route.surplus == surplus)
                    .map(|route| route.units.div_ceil(policy.capacity))
                    .sum::<u32>()
            };
            let (queued_surplus, routine) = (departures(true), departures(false));
            (
                source,
                DepartureQueue {
                    capacity: policy.capacity,
                    windows,
                    queued,
                    queued_departures: routine + queued_surplus,
                    queued_surplus,
                },
            )
        })
        .collect()
}

fn match_shipments(
    book: &mut CargoBook,
    world: &mut World,
    resources: &Resources,
    map: &Map,
    infos: &BuildingInfos,
    now: u64,
    released_sources: &BTreeSet<Endpoint>,
) -> Vec<PullOrder> {
    book.truck_starved.clear();
    book.source_starved.clear();
    let sweeps = resources.read::<ClosureSweeps>();
    let mut sources: Vec<_> = world
        .companies
        .iter()
        .filter_map(|(id, company)| {
            let proto = company.comp.proto.prototype();
            if proto.storage.is_some()
                || sweeps.stranded_source(id)
                || (proto.id.is_growable() && !book.growable_freight)
            {
                return None;
            }
            let policy = DispatchPolicy::for_prototype(proto)?;
            let recipe = proto.recipe.as_ref()?;
            let source = Endpoint {
                soul: SoulID::GoodsCompany(id),
                building: company.comp.building,
            };
            (source.live(world, map, infos) && !released_sources.contains(&source))
                .then_some((id, source, policy, recipe))
        })
        .collect();
    let freight = resources.read::<FreightTrace>();
    let warehouse_sites: Vec<_> = world
        .companies
        .iter()
        .filter_map(|(id, company)| {
            let proto = company.comp.proto.prototype();
            let spec = proto.storage.as_ref()?;
            let dispatch = DispatchPolicy::for_prototype(proto)?;
            let endpoint = Endpoint {
                soul: SoulID::GoodsCompany(id),
                building: company.comp.building,
            };
            endpoint.live(world, map, infos).then_some((
                id,
                endpoint,
                spec,
                dispatch,
                freight.depot_restock(id, spec).limits,
            ))
        })
        .collect();
    drop(freight);
    if sources.is_empty() && warehouse_sites.is_empty() {
        return Vec::new();
    }

    let items: BTreeSet<_> = sources
        .iter()
        .flat_map(|(_, _, _, recipe)| recipe.production.iter().map(|output| output.id))
        .chain(
            warehouse_sites
                .iter()
                .flat_map(|(_, _, spec, _, _)| stored_items(spec)),
        )
        .collect();
    let mut inputs = BTreeMap::<_, Vec<Input>>::new();
    for (id, company) in &world.companies {
        let proto = company.comp.proto.prototype();
        if proto.storage.is_some() {
            continue;
        }
        let Some(recipe) = proto.recipe.as_ref() else {
            continue;
        };
        let destination = Endpoint {
            soul: SoulID::GoodsCompany(id),
            building: company.comp.building,
        };
        let Some(batch_ticks) = map
            .get(destination.building)
            .and_then(|building| active_business(building, infos, world))
            .filter(|business| business.company == id)
            .and_then(freight_batch_ticks)
        else {
            continue;
        };
        for item in recipe
            .consumption
            .iter()
            .filter(|item| items.contains(&item.id))
        {
            inputs.entry(item.id).or_default().push(Input::new(
                destination,
                item.amount,
                batch_ticks,
            ));
        }
    }
    let trace = resources.read::<FreightTrace>();
    let stations: Vec<_> = world
        .freight_stations
        .iter()
        .filter_map(|(id, station)| {
            let endpoint = Endpoint {
                soul: SoulID::FreightStation(id),
                building: station.f.building,
            };
            (endpoint.live(world, map, infos) && trace.admit_export(endpoint)).then_some(endpoint)
        })
        .collect();
    drop(trace);
    let time = resources.read::<GameTime>();
    let ready_sources: BTreeSet<_> = sources
        .iter()
        .filter(|&&(id, source, _, _)| {
            assigned_drivers(world, source, id)
                .any(|(driver, truck)| can_start_delivery(world, &time, source, driver, truck))
        })
        .map(|&(_, source, _, _)| source)
        .collect();
    // Give immediate departures first claim on demand before booking future ones.
    sources.sort_by_cached_key(|&(_, source, _, _)| !ready_sources.contains(&source));
    // A depot whose load was just released has not got its driver back yet.
    let pullers: BTreeMap<_, _> = warehouse_sites
        .iter()
        .filter(|&&(_, endpoint, ..)| !released_sources.contains(&endpoint))
        .filter_map(|&(id, endpoint, _, dispatch, _)| {
            let drivers = ready_drivers(world, &time, endpoint, id).len();
            (drivers > 0).then_some((
                endpoint,
                Pullers {
                    capacity: dispatch.capacity,
                    minimum: dispatch.minimum,
                    drivers,
                },
            ))
        })
        .collect();
    let mut market = resources.write::<Market>();
    let routes = ordered_shipment_routes(book, world, map, infos, &market);
    let departures = departure_queues(
        book,
        world,
        map,
        &time,
        now,
        routes,
        sources
            .iter()
            .map(|&(id, source, policy, _)| (id, source, policy))
            .chain(
                warehouse_sites
                    .iter()
                    .map(|&(id, source, _, policy, _)| (id, source, policy)),
            ),
    );
    let warehouse_sites_endpoints: Vec<_> = warehouse_sites
        .iter()
        .map(|&(_, endpoint, ..)| endpoint)
        .collect();
    let mut matching = Matching {
        queued: book.queued(),
        in_transit: book.in_transit(),
        book,
        market: &mut market,
        map,
        outbound: BTreeSet::new(),
        departures,
        surplus_destinations: stations
            .iter()
            .copied()
            .chain(warehouse_sites_endpoints)
            .collect(),
        pullers,
        ready_sources,
        pulls: BTreeMap::new(),
        now,
    };
    let mut warehouses = Vec::with_capacity(warehouse_sites.len());
    let mut staffed_producers = BTreeMap::<_, Vec<_>>::new();
    if !warehouse_sites.is_empty() {
        for &(id, source, _, recipe) in &sources {
            if assigned_driver(world, source, id).is_some() {
                for item in &recipe.production {
                    staffed_producers.entry(item.id).or_default().push(source);
                }
            }
        }
        for (id, endpoint, spec, dispatch, restock) in warehouse_sites {
            let items = stored_items(spec);
            let mut on_hand_total = 0;
            let mut staged_items = BTreeMap::new();
            for &item in &items {
                let held = on_hand(matching.market, endpoint, item);
                on_hand_total += held;
                staged_items.insert(item, held + matching.incoming((endpoint, item)));
            }
            let staged = staged_items.values().sum();
            let committed = matching.book.warehouse_committed(
                matching.market,
                endpoint.soul,
                endpoint.building,
                spec,
            );
            warehouses.push(Warehouse {
                id,
                endpoint,
                spec,
                restock,
                items,
                policy: matching.book.warehouse_policy(id, spec),
                dispatch,
                staffed: assigned_driver(world, endpoint, id).is_some(),
                on_hand: on_hand_total,
                staged,
                staged_items,
                committed,
            });
        }
    }

    for urgent in [true, false] {
        for warehouse in &mut warehouses {
            if !released_sources.contains(&warehouse.endpoint) {
                matching.warehouse_output(
                    warehouse,
                    &inputs,
                    &staffed_producers,
                    &stations,
                    urgent,
                );
            }
            if !urgent {
                // A zero low watermark restocks once the warehouse is empty.
                if warehouse.staged < warehouse.restock.low.max(1) {
                    matching.book.restocking.insert(warehouse.id);
                    matching.book.restock_cutoffs.remove(&warehouse.id);
                } else if warehouse.staged >= warehouse.restock.high {
                    matching.book.stop_restocking(warehouse);
                }
            }
        }
        for &(id, source, policy, recipe) in &sources {
            let has_driver = assigned_driver(world, source, id).is_some();
            if urgent && !has_driver {
                continue;
            }
            let has_fleet = has_fleet(world, id);
            let distance = |dest| straight_distance(map, source, dest);
            for output in &recipe.production {
                let item = output.id;
                if household_items().contains(&item) {
                    continue;
                }
                // Drop any sell order carried into this version from the old instantaneous lane.
                if !urgent {
                    matching.market.hide_freight_stock(source.soul, item);
                }
                let mut available = on_hand(matching.market, source, item);
                if available == 0 {
                    continue;
                }
                let mut candidates = inputs.get(&item).cloned().unwrap_or_default();
                candidates.sort_unstable_by_key(|input| {
                    (
                        on_hand(matching.market, input.destination, item) >= input.amount,
                        distance(input.destination),
                    )
                });
                // Open routes are served first. Suspended routes that still reach their
                // consumer keep their reorder on hand from what is left.
                let mut local = false;
                let mut held = Vec::new();
                for input in candidates {
                    if urgent && !matching.short(input, item) {
                        continue;
                    }
                    if !matching.route(source, input.destination) {
                        if !urgent && matching.held_route(source, input.destination) {
                            local = true;
                            held.push(input);
                        }
                        continue;
                    }
                    local = true;
                    if !has_driver || available == 0 {
                        break;
                    }
                    available -=
                        matching.reserve_for_input(policy, source, input, item, available, urgent);
                }
                if urgent {
                    continue;
                }
                if has_driver {
                    for input in held {
                        available -= matching.wanted(policy, input, item, available);
                    }
                }

                // Keep stock on hand for the next local reorder.
                if local && has_fleet {
                    // The output shelf can hold less than a truckload. Keep a
                    // dispatchable batch of it free to export once it is full.
                    let buffer =
                        output.amount.saturating_mul(recipe.storage_multiplier + 1) as u32;
                    let keep = policy.capacity.min(buffer.saturating_sub(policy.minimum));
                    available = available.saturating_sub(keep);
                }
                // A producer without a driver cannot send its stock, but a
                // depot can still collect it.
                if available > 0
                    && !warehouses.is_empty()
                    && !recipe.consumption.iter().any(|input| input.id == item)
                {
                    available = matching.warehouse_input(
                        source,
                        item,
                        inputs.get(&item).map(Vec::as_slice).unwrap_or_default(),
                        &mut warehouses,
                        &stations,
                        available,
                    );
                }
                if available == 0 || item.prototype().optout_exttrade {
                    continue;
                }

                let physical_station = (has_driver
                    && !world.companies[id].comp.proto.is_growable())
                .then(|| {
                    stations
                        .iter()
                        .copied()
                        .filter(|&station| matching.route(source, station))
                        .min_by_key(|&station| distance(station))
                })
                .flatten();
                if let Some(station) = physical_station {
                    let pending: u32 = matching
                        .book
                        .shipments
                        .values()
                        .filter(|s| {
                            s.source == source
                                && s.destination == station
                                && s.quantity.item == item
                        })
                        .map(|s| s.quantity.units)
                        .sum();
                    let units = available.min(policy.capacity.saturating_sub(pending));
                    if units != 0 {
                        matching.queue(source, station, item, units, false, false);
                    }
                } else if let Some(station) = stations
                    .iter()
                    .copied()
                    .min_by_key(|&station| distance(station))
                    .filter(|_| available >= policy.minimum)
                {
                    let SoulID::FreightStation(id) = station.soul else {
                        unreachable!()
                    };
                    if !resources.write::<FreightTrace>().reserve_export_space(
                        station,
                        world.freight_stations[id].f.waiting_cargo,
                        u64::from(available),
                        1,
                    ) {
                        continue;
                    }
                    let trade =
                        matching
                            .market
                            .freight_export(source.soul, station.soul, item, available);
                    matching
                        .market
                        .produce(source.soul, item, -(available as i32));
                    post_freight_trade(world, resources, trade, None);
                }
            }
        }
    }
    let pulls = std::mem::take(&mut matching.pulls);
    drop(market);
    pulls
        .into_iter()
        .map(|((depot, source), trip)| PullOrder {
            depot,
            source,
            trip,
        })
        .collect()
}

/// A pull to start: the depot's truck collects at the supplier.
struct PullOrder {
    depot: Endpoint,
    source: Endpoint,
    trip: PullTrip,
}

/// A warehouse's driver at the dock collects the stock booked for the
/// warehouse at a supplier that has no truck free to bring it. The booking
/// stays as long as the load is below the truck's capacity, and waits for a
/// worthwhile load like any dispatch. Runs on the routes that `dispatch`
/// has just served, after it took the drivers they needed.
fn pull_waiting_shipments(
    book: &mut CargoBook,
    world: &World,
    resources: &Resources,
    map: &Map,
    now: u64,
    released_sources: &BTreeSet<Endpoint>,
    routes: &[ShipmentRoute],
) -> Vec<PullOrder> {
    let time = resources.read::<GameTime>();
    let booked = booked_sources(book);
    let mut ready = BTreeMap::<Endpoint, Vec<(HumanID, VehicleID)>>::new();
    let mut pulls = Vec::new();
    for ShipmentRoute {
        source,
        destination,
        shipments,
        ..
    } in routes
    {
        let (&source, &destination) = (source, destination);
        let (SoulID::GoodsCompany(source_company), SoulID::GoodsCompany(depot_company)) =
            (source.soul, destination.soul)
        else {
            continue;
        };
        let Some(proto) = world
            .companies
            .get(depot_company)
            .map(|company| company.comp.proto.prototype())
            .filter(|proto| proto.storage.is_some())
        else {
            continue;
        };
        let Some(policy) = DispatchPolicy::for_prototype(proto) else {
            continue;
        };
        if released_sources.contains(&source)
            || released_sources.contains(&destination)
            || assigned_drivers(world, source, source_company)
                .any(|(driver, truck)| can_start_delivery(world, &time, source, driver, truck))
        {
            continue;
        }
        let drivers = ready
            .entry(destination)
            .or_insert_with(|| pull_drivers(&booked, world, &time, destination, depot_company));
        if drivers.is_empty() || !book.physical_route(map, destination, source, now) {
            continue;
        }
        let ids: Vec<_> = shipments
            .iter()
            .copied()
            .filter(|id| book.shipments.contains_key(id))
            .collect();
        let Some(&oldest) = ids.first() else {
            continue;
        };
        let reserved = ids.iter().map(|id| book.shipments[id].quantity.units).sum();
        let age = now.saturating_sub(book.shipments[&oldest].reserved_at);
        let mut take = policy.quantity(reserved, u32::MAX, age, false);
        let Some(trip_ticks) = round_trip_ticks(&mut book.routes, map, destination, source) else {
            continue;
        };
        if take == 0 {
            continue;
        }
        drivers.remove(0);
        let mut items = BTreeMap::<_, u32>::new();
        let mut portions = Vec::new();
        for id in ids {
            let shipment = book.shipments.get_mut(&id).unwrap();
            let units = shipment.quantity.units.min(take);
            *items.entry(shipment.quantity.item).or_default() += units;
            portions.push((id, units));
            shipment.quantity.units -= units;
            take -= units;
            if shipment.quantity.units == 0 {
                book.remove_shipment(&id);
            }
            if take == 0 {
                break;
            }
        }
        pulls.push(PullOrder {
            depot: destination,
            source,
            trip: PullTrip {
                trip_ticks,
                restocking: false,
                items,
                portions,
            },
        });
    }
    pulls
}

/// Sources with a booking that has not left yet.
fn booked_sources(book: &CargoBook) -> BTreeSet<Endpoint> {
    book.shipments
        .values()
        .map(|shipment| shipment.source)
        .collect()
}

/// A depot's drivers a restocking pull may take, in the order they set out. A
/// depot with a booking still waiting to leave keeps one driver at the dock
/// for it, so a pull never delays the depot's own deliveries a round trip.
fn pull_drivers(
    booked: &BTreeSet<Endpoint>,
    world: &World,
    time: &GameTime,
    depot: Endpoint,
    company: CompanyID,
) -> Vec<(HumanID, VehicleID)> {
    let mut drivers = ready_drivers(world, time, depot, company);
    if booked.contains(&depot) && !drivers.is_empty() {
        drivers.remove(0);
    }
    drivers
}

/// Sends the warehouses' own trucks to their suppliers. The driver collects at
/// the supplier and unloads at the warehouse, which is also the depot, so the
/// truck needs no return leg. Deliveries from the depot have taken the drivers
/// they need by now. A pull that finds none leaves the supplier's stock where
/// it was.
fn start_pulls(
    book: &mut CargoBook,
    world: &mut World,
    resources: &Resources,
    now: u64,
    released_sources: &BTreeSet<Endpoint>,
    pulls: Vec<PullOrder>,
) {
    if pulls.is_empty() {
        return;
    }
    let booked = booked_sources(book);
    let mut ready = BTreeMap::<Endpoint, Vec<(HumanID, VehicleID)>>::new();
    for PullOrder {
        depot,
        source,
        trip,
    } in pulls
    {
        let drivers = ready.entry(depot).or_insert_with(|| {
            let SoulID::GoodsCompany(company) = depot.soul else {
                return Vec::new();
            };
            if released_sources.contains(&depot) {
                return Vec::new();
            }
            let time = resources.read::<GameTime>();
            pull_drivers(&booked, world, &time, depot, company)
        });
        if drivers.is_empty() {
            {
                let mut market = resources.write::<Market>();
                for (&item, &units) in &trip.items {
                    market.produce(source.soul, item, units as i32);
                }
            }
            // Pulls from bookings are planned from the drivers that are left, so
            // a driver is there for them. Were one to fail, the tracked
            // bookings it took from could never finish: cancel them.
            for (shipment, _) in &trip.portions {
                if let Some(progress) = book.road_freight_tracking.shipments.get_mut(shipment) {
                    progress.cancelled = true;
                }
            }
            if trip.restocking
                || trip
                    .portions
                    .iter()
                    .any(|&(id, _)| book.restock_booking(depot, id))
            {
                keep_restocking(book, world, resources, depot);
            }
            continue;
        }
        let (driver, truck) = drivers.remove(0);
        launch_pull(book, world, now, depot, source, driver, truck, trip);
    }
}

/// What a depot holds plus what is on its way, with its high watermark.
/// `None` for an endpoint that is not a live depot.
fn depot_staging(
    book: &CargoBook,
    world: &World,
    resources: &Resources,
    depot: Endpoint,
) -> Option<(CompanyID, u32, u32)> {
    let SoulID::GoodsCompany(company) = depot.soul else {
        return None;
    };
    let spec = world
        .companies
        .get(company)?
        .comp
        .proto
        .prototype()
        .storage
        .as_ref()?;
    let high = resources
        .read::<FreightTrace>()
        .depot_restock(company, spec)
        .limits
        .high;
    let market = resources.read::<Market>();
    let on_hand: u32 = stored_items(spec)
        .into_iter()
        .map(|item| self::on_hand(&market, depot, item))
        .sum();
    let incoming: u32 = book
        .stock_for(depot.building)
        .values()
        .map(|stock| stock.incoming)
        .sum();
    Some((company, on_hand + incoming, high))
}

/// Puts a depot back to refilling when stock that would have filled its shelf
/// did not arrive (a pull that did not start, a booking that was cancelled)
/// and what it holds, with what is on its way, is still short of the high
/// watermark.
fn keep_restocking(book: &mut CargoBook, world: &World, resources: &Resources, depot: Endpoint) {
    if let Some((company, staged, high)) = depot_staging(book, world, resources, depot) {
        if staged < high {
            book.restocking.insert(company);
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn launch_pull(
    book: &mut CargoBook,
    world: &mut World,
    now: u64,
    depot: Endpoint,
    source: Endpoint,
    driver: HumanID,
    truck: VehicleID,
    trip: PullTrip,
) {
    let PullTrip {
        trip_ticks,
        restocking,
        items,
        portions,
    } = trip;
    let load = LoadId(book.next_token());
    if (restocking
        && matches!(depot.soul, SoulID::GoodsCompany(id) if book.restock_cutoffs.contains_key(&id)))
        || portions
            .iter()
            .any(|&(id, _)| book.restock_booking(depot, id))
    {
        book.restock_loads.insert(load);
    }
    book.road_freight_tracking.loaded(load, truck, portions);
    book.returning.remove(&truck);
    book.insert_load(
        load,
        TruckLoad {
            vehicle: truck,
            source,
            destination: depot,
            driver,
            items: items
                .into_iter()
                .map(|(item, units)| ItemQuantity { item, units })
                .collect(),
            departed_at: now,
            due_at: now + (DELIVERY_LEAD + trip_ticks).min(2 * DELIVERY_EXPIRY),
            used_truck: false,
            routing_error_since: None,
            parking: LoadParking::default(),
            accepted_departure: false,
        },
    );
    world.edit_human(driver, |human| {
        let work = human.work.as_mut().unwrap();
        work.kind = WorkKind::Driver {
            truck,
            deliver_order: Some(depot.building),
            load: Some(load),
        };
    });
}

fn dispatch(
    book: &mut CargoBook,
    world: &mut World,
    resources: &Resources,
    map: &Map,
    now: u64,
    released_sources: &BTreeSet<Endpoint>,
    routes: &[ShipmentRoute],
) {
    let sweeps = resources.read::<ClosureSweeps>();
    let market = resources.read::<Market>();
    let time = resources.read::<prototypes::GameTime>();
    let infos = resources.read::<BuildingInfos>();
    let demography = resources.read::<crate::souls::demography::Demography>();
    let mut in_transit = book.in_transit();
    for ShipmentRoute {
        source,
        destination,
        shipments,
        ..
    } in routes
    {
        let (&source, &destination) = (source, destination);
        // An endpoint that is closed or gone can still own records until the closure sweep
        // releases them. They are not dispatched.
        if released_sources.contains(&source)
            || !source.live(world, map, &infos)
            || !destination.live(world, map, &infos)
        {
            continue;
        }
        let SoulID::GoodsCompany(company_id) = source.soul else {
            continue;
        };
        if sweeps.stranded_source(company_id) {
            continue;
        }
        let company = &world.companies[company_id];
        let proto = company.comp.proto.prototype();
        let Some(policy) = DispatchPolicy::for_prototype(proto) else {
            continue;
        };
        let depot = proto.storage.is_some();
        // P10-A: a driver the demography retires or marks pending retirement
        // does not set out; without a demography every driver may dispatch.
        let drivers: Vec<_> = ready_drivers(world, &time, source, company_id)
            .into_iter()
            .filter(|&(driver, _)| super::labor::may_dispatch(demography.lives.get(&driver)))
            .collect();
        let should_measure_missed = drivers.is_empty()
            && depot
            && company.workers.0.iter().any(|&worker| {
                world
                    .humans
                    .get(worker)
                    .and_then(|human| human.work.as_ref())
                    .is_some_and(|work| {
                        work.workplace == source.building
                            && work.work_inter.is_active(&time.daytime)
                            && !work.shift_ending(&time, DEPARTURE_CUTOFF_MINUTES)
                    })
            })
            && company.comp.trucks.iter().any(|&truck| {
                !book.returning.contains_key(&truck)
                    && book.manifest_for(truck).is_none()
                    && world.vehicles.get(truck).is_some_and(|vehicle| {
                        resources.read::<ParkingManagement>().truck_parked_at(
                            map,
                            vehicle,
                            source.building,
                            crate::map_dynamic::NEAR_PARKING_RADIUS,
                        )
                    })
            });

        let mut remaining = shipments.clone();
        let candidates = drivers
            .into_iter()
            .map(Some)
            .chain(should_measure_missed.then_some(None));
        for candidate in candidates {
            if remaining.is_empty() {
                break;
            }
            let ids = &remaining;
            let mut room = BTreeMap::new();
            let mut urgent = false;
            let mut reserved_by_item = BTreeMap::<_, u32>::new();
            for id in ids {
                let ItemQuantity { item, units } = book.shipments[id].quantity;
                room.entry(item).or_insert_with(|| {
                    let Some(input) = destination_input(world, map, &infos, destination, item)
                    else {
                        // Warehouses reserve shared capacity at match time, and
                        // stations have no per-item unloading limit.
                        return u32::MAX;
                    };
                    let stock = on_hand(&market, destination, item);
                    urgent |= stock < input.amount;
                    let incoming = in_transit.get(&(destination, item)).copied().unwrap_or(0);
                    input
                        .storage_limit(policy)
                        .saturating_sub(stock.saturating_add(incoming))
                });
                *reserved_by_item.entry(item).or_default() += units;
            }
            let reserved = reserved_by_item.iter().fold(0_u32, |sum, (item, &units)| {
                sum.saturating_add(units.min(room[item]))
            });
            let free = room
                .values()
                .fold(0_u32, |sum, &units| sum.saturating_add(units));
            let age = now.saturating_sub(book.shipments[&ids[0]].reserved_at);
            let mut take = policy.quantity(reserved, free, age, urgent);
            if take == 0 {
                break;
            }

            let Some((driver, truck)) = candidate else {
                book.depot_departures
                    .entry(company_id)
                    .or_default()
                    .missed_with_idle_truck += 1;
                break;
            };

            let mut items = BTreeMap::<_, u32>::new();
            let mut planned = Vec::new();
            for id in ids {
                let ItemQuantity { item, units } = book.shipments[id].quantity;
                let room = room.get_mut(&item).unwrap();
                let loaded = units.min(take).min(*room);
                if loaded == 0 {
                    continue;
                }
                planned.push((*id, loaded));
                *items.entry(item).or_default() += loaded;
                take -= loaded;
                *room -= loaded;
                if take == 0 {
                    break;
                }
            }
            if let SoulID::FreightStation(id) = destination.soul {
                let units = items.values().map(|&units| u64::from(units)).sum();
                if !resources.write::<FreightTrace>().reserve_export_space(
                    destination,
                    world.freight_stations[id].f.waiting_cargo,
                    units,
                    items.len(),
                ) {
                    break;
                }
            }
            let covers_restock = planned
                .iter()
                .any(|&(id, _)| book.restock_booking(destination, id));
            for &(id, loaded) in &planned {
                let shipment = book.shipments.get_mut(&id).unwrap();
                *in_transit
                    .entry((destination, shipment.quantity.item))
                    .or_default() += loaded;
                shipment.quantity.units -= loaded;
                if shipment.quantity.units == 0 {
                    book.remove_shipment(&id);
                }
            }
            if depot {
                book.depot_departures
                    .entry(company_id)
                    .or_default()
                    .dispatched += 1;
            }
            let from = map.buildings()[source.building].door_pos;
            let to = map.buildings()[destination.building].door_pos;
            let nominal_travel = driving_ticks(from.distance(to));
            // Allow for loading, parking and delays in addition to travel.
            let due_after = (DELIVERY_LEAD + nominal_travel).min(DELIVERY_EXPIRY);
            let load = LoadId(book.next_token());
            if covers_restock {
                book.restock_loads.insert(load);
            }
            book.road_freight_tracking.loaded(load, truck, planned);
            book.returning.remove(&truck);
            book.insert_load(
                load,
                TruckLoad {
                    vehicle: truck,
                    source,
                    destination,
                    driver,
                    items: items
                        .into_iter()
                        .map(|(item, units)| ItemQuantity { item, units })
                        .collect(),
                    departed_at: now,
                    due_at: now + due_after,
                    used_truck: false,
                    routing_error_since: None,
                    parking: LoadParking::default(),
                    accepted_departure: false,
                },
            );
            world.edit_human(driver, |human| {
                let work = human.work.as_mut().unwrap();
                work.kind = WorkKind::Driver {
                    truck,
                    deliver_order: Some(destination.building),
                    load: Some(load),
                };
            });
            // Do not replace an existing decision. The work scorer picks up this
            // assignment while the driver is at the depot.
            remaining.retain(|id| book.shipments.contains_key(id));
        }
    }
}

fn input_stocked_out(
    world: &World,
    map: &Map,
    infos: &BuildingInfos,
    market: &Market,
    destination: Endpoint,
    item: ItemID,
) -> bool {
    destination_input(world, map, infos, destination, item)
        .is_some_and(|input| on_hand(market, destination, item) < input.amount)
}

fn destination_input(
    world: &World,
    map: &Map,
    infos: &BuildingInfos,
    destination: Endpoint,
    item: ItemID,
) -> Option<Input> {
    let SoulID::GoodsCompany(id) = destination.soul else {
        return None;
    };
    let building = map.get(destination.building)?;
    let business =
        active_business(building, infos, world).filter(|business| business.company == id)?;
    let recipe = business.prototype.recipe.as_ref()?;
    let input = recipe.consumption.iter().find(|input| input.id == item)?;
    Some(Input::new(
        destination,
        input.amount,
        freight_batch_ticks(business)?,
    ))
}

/// Reserves an authored road shipment against real source inventory. Normal
/// dispatch still chooses a truck and driver and validates the physical unload.
pub fn reserve_road_freight(
    sim: &mut Simulation,
    sender: BuildingID,
    receiver: BuildingID,
    quantity: ItemQuantity,
) -> Option<ShipmentId> {
    if sender == receiver
        || !(1..=i32::MAX as u32).contains(&quantity.units)
        || prototypes::try_prototype(quantity.item).is_none()
    {
        return None;
    }
    let (world, resources) = sim.world_res();
    let map = resources.read::<Map>();
    let infos = resources.read::<BuildingInfos>();
    let now = elapsed_ticks(resources).0;
    let (source, destination) = infos.owner(sender).zip(infos.owner(receiver))?;
    let source = Endpoint {
        soul: source,
        building: sender,
    };
    let destination = Endpoint {
        soul: destination,
        building: receiver,
    };
    let SoulID::GoodsCompany(company) = source.soul else {
        return None;
    };
    if resources.read::<ClosureSweeps>().stranded_source(company) {
        return None;
    }
    let mut book = resources.write::<CargoBook>();
    let mut market = resources.write::<Market>();
    if !source.live(world, &map, &infos)
        || !destination.live(world, &map, &infos)
        || assigned_driver(world, source, company).is_none()
        || on_hand(&market, source, quantity.item) < quantity.units
        || !book.physical_route(&map, source, destination, now)
    {
        return None;
    }
    let id = book.reserve(
        &mut market,
        Shipment {
            source,
            destination,
            quantity,
            reserved_at: now,
        },
    );
    book.road_freight_tracking.shipments.insert(id, RoadShipmentProgress::default());
    Some(id)
}

/// Records the station side of a virtual export. The ordinary market still
/// owns its budget, stock and trade history. Imports never match at the market.
pub fn settle_physical_match(world: &mut World, resources: &Resources, trade: Trade) -> bool {
    record_rail_handoff(world, resources, trade, None);
    false
}

fn record_rail_handoff(
    world: &mut World,
    resources: &Resources,
    trade: Trade,
    load: Option<LoadId>,
) {
    if let SoulID::FreightStation(id) = trade.buyer.0 {
        if let Some(station) = world.freight_stations.get_mut(id) {
            station.f.accept_export(trade.qty as u32);
            let terminal = Endpoint {
                soul: trade.buyer.0,
                building: station.f.building,
            };
            let now = elapsed_ticks(resources).0;
            resources
                .write::<FreightTrace>()
                .stage_export(terminal, trade, load, now);
        }
    }
}

fn post_freight_trade(
    world: &mut World,
    resources: &Resources,
    trade: Trade,
    load: Option<LoadId>,
) {
    record_rail_handoff(world, resources, trade, load);
    if trade.money_delta != Money::ZERO {
        Budget::apply(resources, BudgetCategory::TradeExport, trade.money_delta);
    }
    resources.write::<EcoStats>().record_trade(&trade);
}

/// Every binding a verified unload requires, checked in order.
#[allow(clippy::too_many_arguments)]
fn check_unload(
    world: &World,
    resources: &Resources,
    manifest: &TruckLoad,
    load: LoadId,
    driver: HumanID,
    truck: VehicleID,
    at: BuildingID,
    now: u64,
) -> Result<(), DeliveryRejection> {
    use DeliveryRejection::*;

    let map = resources.read::<Map>();
    let infos = resources.read::<BuildingInfos>();
    let same_trip =
        manifest.driver == driver && manifest.vehicle == truck && manifest.destination() == at;
    let human = world.humans.get(driver);
    let collecting = manifest.collected_by_destination(world);
    // Stock a truck has collected no longer depends on its source.
    let picked_up = manifest.picked_up();
    let ends_live = manifest.destination.live(world, &map, &infos)
        && (picked_up || manifest.source.live(world, &map, &infos));
    let driver_inside = human.is_some_and(|human| {
        human.location == Location::Building(at) && human.router.selected_vehicle() == Some(truck)
    });
    let depot = manifest.depot(world);
    let holds_load = human
        .and_then(|human| human.work.as_ref())
        .is_some_and(|work| {
            work.workplace == depot.building
                && matches!(work.kind, WorkKind::Driver {
                    truck: assigned,
                    load: Some(token),
                    deliver_order: Some(dest),
                } if assigned == truck && token == load && dest == at)
        })
        && matches!(depot.soul, SoulID::GoodsCompany(id)
            if owns_assignment(world, depot, id, driver, truck));
    let truck_parked = world.vehicles.get(truck).is_some_and(|entity| {
        matches!(&entity.vehicle.state, VehicleState::Parked(spot)
            if manifest.parking.destination == Some(spot.id()) && spot.exists(&map.parking))
    });

    if !same_trip {
        Err(WrongTrip)
    } else if !manifest.used_truck {
        Err(TruckNotUsed)
    } else if now >= manifest.expires_at(true, collecting) {
        Err(Expired)
    } else if !ends_live {
        Err(EndpointGone)
    } else if !driver_inside {
        Err(DriverNotAtDestination)
    } else if !holds_load {
        Err(AssignmentChanged)
    } else if collecting && !picked_up {
        Err(CargoNotPickedUp)
    } else if !truck_parked {
        Err(TruckNotParked)
    } else {
        Ok(())
    }
}

/// Unload after the assigned driver rode the assigned truck to the live recipient.
pub fn complete_delivery(
    sim: &mut Simulation,
    load: LoadId,
    driver: HumanID,
    truck: VehicleID,
    at: BuildingID,
) -> Result<(), DeliveryRejection> {
    let (world, resources) = sim.world_res();
    let mut book = resources.write::<CargoBook>();
    let now = elapsed_ticks(resources).0;
    let manifest = book
        .loads
        .get(&load)
        .ok_or(DeliveryRejection::UnknownLoad)?;
    check_unload(world, resources, manifest, load, driver, truck, at, now)?;

    let manifest = book.remove_load(&load).unwrap();
    book.restock_loads.remove(&load);
    book.road_freight_tracking.finish_load(load, true);
    let at_depot = manifest.collected_by_destination(world);
    clear_assignment(world, &manifest, load);
    // A truck that collected its load has arrived at its depot.
    if !at_depot {
        book.returning.insert(
            truck,
            EmptyReturn {
                driver,
                depot: manifest.source,
                started_at: now,
                routing_error_since: None,
            },
        );
    }
    let mut market = resources.write::<Market>();
    let units = manifest.units();
    let late = now > manifest.due_at;
    for &ItemQuantity { item, units } in &manifest.items {
        let trade = if matches!(manifest.destination.soul, SoulID::FreightStation(_)) {
            market.freight_export(manifest.source.soul, manifest.destination.soul, item, units)
        } else {
            market.receive_freight(manifest.destination.soul, item, units);
            book.day_mut(now)
                .receipt_mut(manifest.destination.soul, item)
                .road_units += u64::from(units);
            Trade {
                buyer: TradeTarget(manifest.destination.soul),
                seller: TradeTarget(manifest.source.soul),
                kind: item,
                qty: units as i32,
                money_delta: Money::ZERO,
            }
        };
        post_freight_trade(world, resources, trade, Some(load));
    }
    book.record_road_deadline(manifest.due_at, !late);
    book.day_mut(now).record_delivery(units, late);
    super::record_freight_outcome(resources, now, units, late);
    Ok(())
}

/// Settles a load at its destination. A refused unload cancels the load: its
/// stock returns to the source, the truck goes back to its depot and the
/// reason is logged and counted.
pub(crate) fn deliver_load(
    sim: &mut Simulation,
    load: LoadId,
    driver: HumanID,
    truck: VehicleID,
    at: BuildingID,
) {
    {
        let sweeps = sim.read::<ClosureSweeps>();
        if sim
            .read::<CargoBook>()
            .loads
            .get(&load)
            .is_some_and(|manifest| {
                sweeps.pending_site(manifest.source.building)
                    || sweeps.pending_site(manifest.destination.building)
                    || sweeps.is_departed(SoulID::Human(manifest.driver))
            })
        {
            return;
        }
    }
    let reason = match complete_delivery(sim, load, driver, truck, at) {
        Ok(()) | Err(DeliveryRejection::UnknownLoad) => return,
        Err(reason) => reason,
    };
    log::warn!("freight load {load:?} refused at {at:?}: {reason:?}");
    let (world, resources) = sim.world_res();
    let mut book = resources.write::<CargoBook>();
    let now = elapsed_ticks(resources).0;
    book.day_mut(now).refused_unloads += 1;
    release(
        &mut book,
        world,
        resources,
        Vec::new(),
        vec![load],
        Release::Cancelled,
    );
}

#[derive(Clone, Copy)]
pub(crate) enum CargoRemoval {
    Building(BuildingID),
    Soul(SoulID),
    /// A driver, and the company they drove for.
    Driver(HumanID, Option<CompanyID>),
    /// A truck, and the company that owned it.
    Truck(VehicleID, Option<CompanyID>),
}

#[cfg(test)]
thread_local! {
    static REMOVAL_PASSES: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// The shipments and loads a removal cancels, found through the endpoint index.
fn removal_keys(
    book: &CargoBook,
    world: &World,
    resources: &Resources,
    removal: CargoRemoval,
) -> BTreeSet<CargoKey> {
    debug_assert!(!book.endpoints.stale);
    let index = &book.endpoints;
    let named = |keys: Option<&BTreeSet<CargoKey>>| keys.cloned().unwrap_or_default();
    // A company with one truck cannot dispatch its queued shipments without its driver or truck.
    let stranded = |company: Option<CompanyID>, affected: &dyn Fn(&CompanyEnt) -> bool| {
        let company = company?;
        let entity = world.companies.get(company)?;
        let proto = entity.comp.proto.prototype();
        (proto.storage.is_none()
            && proto.n_trucks == 1
            && entity.comp.trucks.len() <= 1
            && affected(entity))
            .then(|| {
                let map = resources.read::<Map>();
                let now = elapsed_ticks(resources).0;
                index
                    .by_soul
                    .get(&SoulID::GoodsCompany(company))
                    .into_iter()
                    .flatten()
                    .filter(|key| {
                        matches!(key, CargoKey::Shipment(id) if {
                            let shipment = &book.shipments[id];
                            shipment.source.soul == SoulID::GoodsCompany(company)
                                // A depot that can still collect the booking keeps it.
                                && !depot_can_collect(
                                    world,
                                    &book.suspended,
                                    &map,
                                    shipment,
                                    now,
                                    |(driver, truck)| {
                                        !matches!(removal, CargoRemoval::Driver(gone, _) if gone == driver)
                                            && !matches!(removal, CargoRemoval::Truck(gone, _) if gone == truck)
                                    },
                                )
                        })
                    })
                    .copied()
                    .collect::<BTreeSet<_>>()
            })
    };
    match removal {
        CargoRemoval::Building(id) => named(index.by_building.get(&id)),
        CargoRemoval::Soul(id) => named(index.by_soul.get(&id)),
        CargoRemoval::Driver(driver, company) => {
            let mut keys = named(index.by_driver.get(&driver));
            keys.extend(
                stranded(company, &|entity| entity.comp.driver == Some(driver))
                    .into_iter()
                    .flatten(),
            );
            keys
        }
        CargoRemoval::Truck(truck, company) => {
            let mut keys = named(index.by_vehicle.get(&truck));
            keys.extend(
                stranded(company, &|entity| entity.comp.trucks.contains(&truck))
                    .into_iter()
                    .flatten(),
            );
            keys
        }
    }
}

fn split_keys(keys: impl IntoIterator<Item = CargoKey>) -> (Vec<ShipmentId>, Vec<LoadId>) {
    let (mut shipments, mut loads) = (Vec::new(), Vec::new());
    for key in keys {
        match key {
            CargoKey::Shipment(id) => shipments.push(id),
            CargoKey::Load(id) => loads.push(id),
        }
    }
    (shipments, loads)
}

/// Cancels the cargo a removal strands. Nothing is scanned: the records are found through the
/// endpoint index, so the cost follows what the removed thing carried.
pub(crate) fn cancel_removed(sim: &mut Simulation, removal: CargoRemoval) {
    #[cfg(test)]
    REMOVAL_PASSES.set(REMOVAL_PASSES.get() + 1);
    let (world, resources) = sim.world_res();
    let mut book = resources.write::<CargoBook>();
    book.refresh_endpoints();
    // The regional lifecycle producer delivers site and owner teardown here
    // before the endpoint's identity is cleared from the city.
    match removal {
        CargoRemoval::Driver(driver, _) => book
            .manifest_drivers
            .get_mut()
            .unwrap()
            .forget_driver(driver),
        CargoRemoval::Truck(truck, _) => book.manifest_drivers.get_mut().unwrap().forget_truck(truck),
        _ => {}
    }
    if let CargoRemoval::Building(building) = removal {
        book.routes.forget(building);
    }
    let endpoint = |end: Endpoint| match removal {
        CargoRemoval::Building(id) => end.building == id,
        CargoRemoval::Soul(id) => end.soul == id,
        _ => false,
    };
    let sweeps = resources.read::<ClosureSweeps>();
    let pending = |source: Endpoint, destination: Endpoint| {
        sweeps.pending_site(source.building) || sweeps.pending_site(destination.building)
    };
    let (shipments, loads) = split_keys(
        removal_keys(&book, world, resources, removal)
            .into_iter()
            .filter(|key| {
        match key {
            CargoKey::Shipment(id) => {
                let shipment = &book.shipments[id];
                !pending(shipment.source, shipment.destination)
                    && !matches!(shipment.source.soul, SoulID::GoodsCompany(company) if sweeps.stranded_source(company))
            }
            CargoKey::Load(id) => {
                let load = &book.loads[id];
                if pending(load.source, load.destination)
                    || sweeps.is_departed(SoulID::Human(load.driver))
                {
                    false
                } else {
                    // A truck that already picked its load up keeps hauling
                    // it even when the source endpoint goes away; losing the
                    // destination still cancels.
                    match removal {
                        CargoRemoval::Building(id) if load.source.building == id => {
                            !load.picked_up()
                        }
                        CargoRemoval::Soul(id) if load.source.soul == id => !load.picked_up(),
                        _ => true,
                    }
                }
            }
        }
    }));
    // A driver owns no import desk, fleet or order, so the import side has nothing to settle.
    if !matches!(removal, CargoRemoval::Driver(..)) {
        cancel_removed_imports(&mut book, resources, removal, endpoint);
    }
    release(
        &mut book,
        world,
        resources,
        shipments,
        loads,
        Release::Cancelled,
    );
}

pub(crate) fn forget_site_routes(sim: &Simulation, building: BuildingID) {
    // Unevaluated routes cannot be used to closed endpoints. Access for this
    // building is still invalidated, while cached distances age with topology.
    let mut book = sim.write::<CargoBook>();
    book.routes.access.remove(&building);
    book.routes.rail.remove(&building);
}

/// Finds a departed driver's employer through the manifest if the work record omitted it.
pub(crate) fn closure_driver_work(
    sim: &Simulation,
    driver: HumanID,
    truck: Option<VehicleID>,
    employer: Option<CompanyID>,
) -> (DriverRecall, Option<CompanyID>) {
    let mut book = sim.write::<CargoBook>();
    book.refresh_endpoints();
    let load = book
        .endpoints
        .by_driver
        .get(&driver)
        .and_then(|keys| match keys.first()? {
            CargoKey::Load(id) => book.loads.get(id),
            CargoKey::Shipment(_) => None,
        });
    let employer = employer.or_else(|| match load?.source.soul {
        SoulID::GoodsCompany(company) => Some(company),
        _ => None,
    });
    let truck = truck.or_else(|| load.map(|load| load.vehicle));
    let stranded = employer.filter(|&company| {
        sim.get(company).is_some_and(|entity| {
            let proto = entity.comp.proto.prototype();
            proto.storage.is_none() && proto.n_trucks == 1 && entity.comp.driver == Some(driver)
        })
    });
    let away = load.is_some_and(|load| load.used_truck)
        || truck.is_some_and(|truck| {
            book.returning.get(&truck).is_some_and(|trip| {
                trip.driver == driver
                    && sim.get(truck).is_some_and(|vehicle| {
                        sim.map().get(trip.depot.building).is_some_and(|depot| {
                            depot.door_pos.distance(vehicle.trans.pos)
                                > crate::map_dynamic::NEAR_PARKING_RADIUS
                        })
                    })
            })
        });
    (
        DriverRecall {
            truck,
            employer,
            away,
        },
        stranded,
    )
}

pub(crate) fn forget_driver_return(sim: &Simulation, driver: HumanID, truck: VehicleID) {
    let mut book = sim.write::<CargoBook>();
    if book
        .returning
        .get(&truck)
        .is_some_and(|trip| trip.driver == driver)
    {
        book.returning.remove(&truck);
    }
}

/// Upper bound of pending cargo work, obtained from indexed set sizes.
pub(crate) fn located_cargo_bound(sim: &Simulation, batch: &Batch) -> usize {
    let mut book = sim.write::<CargoBook>();
    book.refresh_endpoints();
    let trace = sim.read::<FreightTrace>();
    book.closure_keys(batch).map(BTreeSet::len).sum::<usize>()
        + batch.driver_recalls.len()
        + trace.closed_call_work(&batch.terminal_trains)
        + book.closure_import_bound(batch, &trace)
}

pub(crate) fn has_located_cargo(sim: &Simulation, batch: &Batch) -> bool {
    if !batch.driver_recalls.is_empty()
        || !batch.terminal_trains.is_empty()
        || !batch.terminals.is_empty()
    {
        return true;
    }
    let mut book = sim.write::<CargoBook>();
    book.refresh_endpoints();
    let pending = book.closure_keys(batch).next().is_some()
        || book.closure_import_keys(batch).next().is_some();
    pending
}

/// Releases only the selected slice of road freight, import freight and driver recalls.
pub(crate) fn release_located(sim: &mut Simulation, batch: &mut Batch, budget: usize) -> usize {
    if budget == 0 {
        return 0;
    }
    let released = {
        let (world, resources) = sim.world_res();
        let mut book = resources.write::<CargoBook>();
        book.refresh_endpoints();
        let keys = CargoBook::merge_cargo_keys(book.closure_keys(batch), budget);
        let released = keys.len();
        let (shipments, loads) = split_keys(keys);
        release(
            &mut book,
            world,
            resources,
            shipments,
            loads,
            Release::Closure,
        );
        released
    };
    let mut used = released;
    if used < budget {
        used += release_closure_imports(sim, batch, budget - used);
    }
    if used < budget {
        while used < budget {
            let Some((driver, recall)) = batch.driver_recalls.pop_first() else {
                break;
            };
            crate::souls::lifecycle::recall_departed_driver(sim, driver, recall);
            used += 1;
        }
    }
    used
}

/// Releases staged import orders and truck trips, then the closed terminals' remaining stock.
fn release_closure_imports(sim: &mut Simulation, batch: &mut Batch, budget: usize) -> usize {
    use crate::map_dynamic::{DispatchID, Dispatcher};
    use crate::transportation::train::{cancel_train_route, TrainReservations};

    let (world, resources) = sim.world_res();
    let mut book = resources.write::<CargoBook>();
    let map = resources.read::<Map>();
    let infos = resources.read::<BuildingInfos>();
    let mut trace = resources.write::<FreightTrace>();
    let mut market = resources.write::<Market>();
    let now = elapsed_ticks(resources).0;
    let mut used = 0;
    // A terminal's rail commitments can still name its on-rail stock.
    while used < budget {
        let Some(train) = batch.terminal_trains.first().copied() else {
            break;
        };
        if !trace.write_off_closed_call(train, now) {
            batch.terminal_trains.remove(&train);
            resources
                .write::<Dispatcher>()
                .free(DispatchID::FreightTrain(train));
            if let Some(entity) = world.trains.get_mut(train) {
                cancel_train_route(train, entity, &mut resources.write::<TrainReservations>());
            }
        }
        used += 1;
    }
    let keys = CargoBook::merge_cargo_keys(book.closure_import_keys(batch), budget - used);
    for key in keys {
        match key {
            ImportKey::Order(station, position, buyer) => {
                book.import_index
                    .as_mut()
                    .unwrap()
                    .remove_order(station, position, buyer);
                // Preserve the position of other indexed orders until normal matching compacts
                // the vector. A zero-unit order owns no units and is never dispatched.
                book.imports.get_mut(&station).unwrap().orders[position]
                    .quantity
                    .units = 0;
            }
            ImportKey::Truck(truck) => {
                let mut fleet = book.station_trucks.remove(&truck).unwrap();
                let station = fleet.station;
                let live = station.live(world, &map, &infos);
                let index = book.import_index.as_mut().unwrap();
                if let Some(trip) = fleet.trip.take() {
                    index.remove(trip.buyer.building, key);
                    let stage = if live {
                        FreightStage::Returned
                    } else {
                        FreightStage::WrittenOff
                    };
                    trace.settle_truck(truck, station, trip.buyer, stage, &BTreeMap::new(), now);
                    if let Some(desk) = book.imports.get_mut(&station).filter(|_| live) {
                        desk.restock(&trip.items);
                    } else {
                        for line in trip.items {
                            market.record_freight_loss(line.item, line.units);
                        }
                    }
                }
                if live && world.vehicles.contains_key(truck) {
                    book.import_index.as_mut().unwrap().add_truck(truck, &fleet);
                    book.station_trucks.insert(truck, fleet);
                    park_station_truck(world, resources, &map, truck, station);
                } else {
                    book.import_index
                        .as_mut()
                        .unwrap()
                        .remove(station.building, key);
                    resources.write::<ClosureSweeps>().drop_import_truck(truck);
                    resources.read::<ParCommandBuffer<VehicleEnt>>().kill(truck);
                }
            }
        }
        used += 1;
    }
    while used < budget {
        let Some((&building, &station)) = batch.terminals.first_key_value() else {
            break;
        };
        let terminal = Endpoint {
            building,
            soul: SoulID::FreightStation(station),
        };
        if trace.write_off_terminal_export(terminal, now) {
            used += 1;
            continue;
        }
        if let Some(desk) = book.imports.get_mut(&terminal) {
            if let Some((&item, _)) = desk.stock.first_key_value() {
                if !trace.write_off_terminal_stock(terminal, item, now) {
                    let units = desk.stock.pop_first().unwrap().1;
                    market.record_wide_freight_loss(item, units);
                }
            } else if desk.on_rail.pop_first().is_none() {
                book.imports.remove(&terminal);
            }
        } else {
            trace.clear_terminal_policy(terminal);
            batch.terminals.remove(&building);
        }
        used += 1;
    }
    used
}

/// Cancel a batch of departing drivers while their companies still name them.
/// The caller drains their removals and recovers their trucks.
pub(crate) fn cancel_departing_drivers(sim: &mut Simulation, drivers: &BTreeSet<HumanID>) {
    if drivers.is_empty() {
        return;
    }
    #[cfg(test)]
    REMOVAL_PASSES.set(REMOVAL_PASSES.get() + 1);
    let (world, resources) = sim.world_res();
    let mut book = resources.write::<CargoBook>();
    let shipments = {
        let map = resources.read::<Map>();
        let now = elapsed_ticks(resources).0;
        book.shipments
            .iter()
            .filter_map(|(&id, shipment)| {
                let SoulID::GoodsCompany(company) = shipment.source.soul else {
                    return None;
                };
                let entity = world.companies.get(company)?;
                let driver = entity.comp.driver?;
                let proto = entity.comp.proto.prototype();
                (drivers.contains(&driver)
                    && proto.storage.is_none()
                    && proto.n_trucks == 1
                    && entity.comp.trucks.len() <= 1
                    && !depot_can_collect(
                        world,
                        &book.suspended,
                        &map,
                        shipment,
                        now,
                        |(driver, _)| !drivers.contains(&driver),
                    ))
                .then_some(id)
            })
            .collect()
    };
    let loads = book
        .loads
        .iter()
        .filter_map(|(&id, load)| drivers.contains(&load.driver).then_some(id))
        .collect();
    book.returning
        .retain(|_, trip| !drivers.contains(&trip.driver));
    release(
        &mut book,
        world,
        resources,
        shipments,
        loads,
        Release::DriverDeparted,
    );
}

/// A removed station loses its import stock and fleet. A removed buyer's open
/// orders close; its loaded trucks return their cargo to the station.
fn cancel_removed_imports(
    book: &mut CargoBook,
    resources: &Resources,
    removal: CargoRemoval,
    endpoint: impl Fn(Endpoint) -> bool,
) {
    let mut market = resources.write::<Market>();
    let mut trace = resources.write::<FreightTrace>();
    let now = elapsed_ticks(resources).0;
    let sweeps = resources.read::<ClosureSweeps>();
    if let CargoRemoval::Truck(truck, _) = removal {
        let Some(fleet) = book.station_trucks.remove(&truck) else {
            return;
        };
        // A vehicle can disappear from an ordinary road edit before its cargo settles.
        // Leave the indexed trip for the sweep and let it find the missing truck on release.
        if sweeps.pending_site(fleet.station.building)
            || fleet
                .trip
                .as_ref()
                .is_some_and(|trip| !trip.returning && sweeps.pending_site(trip.buyer.building))
        {
            book.station_trucks.insert(truck, fleet);
            return;
        }
        let station = fleet.station;
        if let Some(index) = &mut book.import_index {
            index.remove(station.building, ImportKey::Truck(truck));
            if let Some(trip) = &fleet.trip {
                index.remove(trip.buyer.building, ImportKey::Truck(truck));
            }
        }
        if let Some(trip) = fleet.trip {
            let stage = if book.imports.contains_key(&station) {
                FreightStage::Returned
            } else {
                FreightStage::WrittenOff
            };
            trace.settle_truck(truck, station, trip.buyer, stage, &BTreeMap::new(), now);
            match book.imports.get_mut(&station) {
                Some(desk) => desk.restock(&trip.items),
                None => trip
                    .items
                    .iter()
                    .for_each(|line| market.record_freight_loss(line.item, line.units)),
            }
        }
        return;
    }
    book.import_index = None;
    let removed: Vec<_> = book
        .imports
        .keys()
        .copied()
        .filter(|&station| endpoint(station) && !sweeps.pending_site(station.building))
        .collect();
    for station in removed {
        let desk = book.imports.remove(&station).unwrap();
        for (item, units) in desk.stock {
            market.record_wide_freight_loss(item, units);
        }
    }
    let commands = resources.read::<ParCommandBuffer<VehicleEnt>>();
    book.station_trucks.retain(|&truck, fleet| {
        if !endpoint(fleet.station) || sweeps.pending_site(fleet.station.building) {
            return true;
        }
        if let Some(trip) = &fleet.trip {
            trace.settle_truck(
                truck,
                fleet.station,
                trip.buyer,
                FreightStage::WrittenOff,
                &BTreeMap::new(),
                now,
            );
        }
        for line in fleet.trip.iter().flat_map(|trip| &trip.items) {
            market.record_freight_loss(line.item, line.units);
        }
        commands.kill(truck);
        false
    });
    for (&terminal, desk) in &mut book.imports {
        if !sweeps.pending_site(terminal.building) {
            desk.orders.retain(|order| {
                !endpoint(order.buyer) || sweeps.pending_site(order.buyer.building)
            });
            trace.detach_closed_orders(terminal, desk);
        }
    }
    book.refresh_endpoints();
}

fn clear_assignment(world: &mut World, manifest: &TruckLoad, token: LoadId) {
    world.edit_human(manifest.driver, |human| {
        let Some(WorkKind::Driver {
            load,
            deliver_order,
            ..
        }) = human.work.as_mut().map(|work| &mut work.kind)
        else {
            return;
        };
        if *load == Some(token) {
            *load = None;
            *deliver_order = None;
        }
    });
}

fn release(
    book: &mut CargoBook,
    world: &mut World,
    resources: &Resources,
    shipments: Vec<ShipmentId>,
    loads: Vec<LoadId>,
    reason: Release,
) {
    if shipments.is_empty() && loads.is_empty() {
        return;
    }
    let mut affected = BTreeMap::<Endpoint, (u32, bool)>::new();
    for &id in &shipments {
        let shipment = &book.shipments[&id];
        let (units, covered) = affected.entry(shipment.destination).or_default();
        *units += shipment.quantity.units;
        *covered |= book.restock_booking(shipment.destination, id);
    }
    for &id in &loads {
        let load = &book.loads[&id];
        let (units, covered) = affected.entry(load.destination).or_default();
        *units += load.units();
        *covered |= book.restock_load(load.destination, id);
    }
    let map = resources.read::<Map>();
    let infos = resources.read::<BuildingInfos>();
    let now = elapsed_ticks(resources).0;
    let mut market = resources.write::<Market>();
    let mut restore = |source: Endpoint, quantity: ItemQuantity, world: &World| {
        if source.live(world, &map, &infos) {
            market.produce(source.soul, quantity.item, quantity.units as i32);
        } else {
            market.record_freight_loss(quantity.item, quantity.units);
        }
    };
    for id in shipments {
        let shipment = book.remove_shipment(&id).unwrap();
        if let Some(progress) = book.road_freight_tracking.shipments.get_mut(&id) {
            progress.cancelled = true;
        }
        restore(shipment.source, shipment.quantity, world);
    }
    for id in loads {
        let load = book.remove_load(&id).unwrap();
        book.restock_loads.remove(&id);
        if matches!(load.destination.soul, SoulID::FreightStation(_)) {
            resources.write::<FreightTrace>().release_export_space(
                load.destination,
                u64::from(load.units()),
                load.items.len(),
            );
        }
        book.road_freight_tracking.finish_load(id, false);
        for &quantity in &load.items {
            restore(load.source, quantity, world);
        }
        clear_assignment(world, &load, id);
        let (driver, truck, used_truck) = (load.driver, load.vehicle, load.used_truck);
        if reason != Release::DriverDeparted
            && (reason != Release::Closure || world.humans.contains_key(driver))
        {
            resources
                .read::<ParCommandBuffer<HumanEnt>>()
                .exec_ent(driver, move |sim| {
                    crate::souls::lifecycle::abort_freight_trip(sim, driver, truck, id, used_truck);
                });
        }
        // A voluntary recall only excuses a load that has yet to miss its deadline.
        if reason != Release::Withdrawn || now > load.due_at {
            book.record_road_deadline(load.due_at, false);
        }
        let day = book.day_mut(now);
        match reason {
            Release::Cancelled | Release::Closure | Release::DriverDeparted => day.record_cancellation(load.units()),
            Release::Withdrawn => day.withdrawn_loads += 1,
        }
    }
    drop((market, map, infos));
    for (depot, (removed, covered)) in affected {
        if let Some((company, staged, high)) = depot_staging(book, world, resources, depot) {
            // Old snapshots have no restocking provenance. For them, a cancellation
            // that crosses the watermark immediately can still reopen the refill.
            if staged < high
                && (covered
                    || (!book.restock_cutoffs.contains_key(&company)
                        && staged.saturating_add(removed) >= high))
            {
                book.restocking.insert(company);
                book.restock_cutoffs.remove(&company);
            }
        }
    }
}

/// A route error, or the driver or the truck they ride waiting for a reroute.
/// The wait between reroute attempts counts down to zero for a tick before
/// each attempt, so the whole wait counts until a route is found.
fn routing_failed(human: &HumanEnt, vehicle: &crate::VehicleEnt, truck: VehicleID) -> bool {
    let rerouting = |it: &Itinerary| it.is_wait_for_reroute().is_some();
    human.router.last_error.is_some()
        || rerouting(&human.it)
        || (human.location == Location::Vehicle(truck) && rerouting(&vehicle.it))
}

/// Follows empty trucks home. A return leg that keeps failing, outlasts a
/// delivery window or loses its driver gives the truck back to its depot and
/// frees the driver.
fn track_returns(book: &mut CargoBook, world: &World, resources: &Resources, now: u64) {
    let sweeps = resources.read::<ClosureSweeps>();
    let mut stranded = Vec::new();
    book.returning.retain(|&truck, trip| {
        if sweeps.is_departed(SoulID::Human(trip.driver))
            || sweeps.pending_site(trip.depot.building)
        {
            return true;
        }
        let Some(vehicle) = world.vehicles.get(truck) else {
            return false;
        };
        let Some(human) = world.humans.get(trip.driver) else {
            stranded.push((trip.driver, truck));
            return false;
        };
        let still_assigned = human.work.as_ref().is_some_and(|work| {
            work.workplace == trip.depot.building
                && matches!(work.kind, WorkKind::Driver { truck: assigned, load: None, .. }
                    if assigned == truck)
        });
        let home = human.location == Location::Building(trip.depot.building)
            && vehicle.vehicle.state.is_parked();
        if home {
            return false;
        }
        if !still_assigned {
            // Nobody drives the truck back, so it is recalled.
            stranded.push((trip.driver, truck));
            return false;
        }
        let homebound =
            human.router.target_dest == Some(Destination::Building(trip.depot.building));
        if homebound && routing_failed(human, vehicle, truck) {
            trip.routing_error_since.get_or_insert(now);
        } else {
            trip.routing_error_since = None;
        }
        let gave_up = trip
            .routing_error_since
            .is_some_and(|since| now >= since + ROUTING_RETRY_WINDOW);
        if gave_up || now >= trip.started_at + DELIVERY_EXPIRY {
            stranded.push((trip.driver, truck));
            return false;
        }
        true
    });
    let commands = resources.read::<ParCommandBuffer<HumanEnt>>();
    for (driver, truck) in stranded {
        log::warn!("empty freight truck {truck:?} could not return to its depot; recalling it");
        commands.exec_ent(driver, move |sim| {
            crate::souls::lifecycle::recover_empty_truck(sim, driver, truck);
        });
    }
}

/// Every freight building is audited for its curb bays once in this many ticks,
/// staggered by identity so a city's buildings are not all audited at once.
const BAY_AUDIT_INTERVAL: u64 = TICKS_PER_HOUR;
/// Bays of removed buildings are given up this often.
const BAY_PRUNE_INTERVAL: u64 = 10 * TICKS_PER_MINUTE;

/// Gives freight buildings the curb bays their trucks call at: a building
/// that has none yet, because it is older than bays or its curb was full, claims
/// them as spots free up. Depends on the tick and the saved state only.
fn audit_freight_bays(world: &World, resources: &Resources, now: u64) {
    let rounds = BAY_AUDIT_INTERVAL / FREIGHT_MATCH_INTERVAL;
    let round = now / FREIGHT_MATCH_INTERVAL % rounds;
    let mut parking = resources.write::<ParkingManagement>();
    let map = resources.read::<Map>();
    if now % BAY_PRUNE_INTERVAL == 0 {
        parking.prune_bays(&map, world, &resources.read::<BuildingInfos>());
    }
    let due = |key: u64| common::hash_u64(key) % rounds == round;
    for (id, company) in world.companies.iter() {
        if due(common::hash_u64(id)) {
            if let Some(site) = map.get(company.comp.building) {
                let wanted = freight_bays_wanted(site.kind, company.comp.trucks.len());
                parking.sync_bays_at(&map, site.id, wanted, Some(now));
            }
        }
    }
    for (id, station) in world.freight_stations.iter() {
        if due(common::hash_u64(id)) {
            if let Some(site) = map.get(station.f.building) {
                parking.sync_bays_at(&map, site.id, freight_bays_wanted(site.kind, 0), Some(now));
            }
        }
    }
}

pub fn cargo_update(world: &mut World, resources: &mut Resources) {
    profiling::scope!("economy::cargo_update");
    let now = elapsed_ticks(resources).0;
    let mut book = resources.write::<CargoBook>();
    book.refresh_endpoints();
    let match_due = now % FREIGHT_MATCH_INTERVAL == 0;
    // Taken before any early return: the flag is not saved, so it must not outlive the tick.
    let topology_edited = std::mem::take(&mut book.topology_edited);
    if !match_due
        && book.loads.is_empty()
        && book.shipments.is_empty()
        && book.returning.is_empty()
        && book
            .station_trucks
            .values()
            .all(|truck| truck.trip.is_none())
    {
        return;
    }
    let map = resources.read::<Map>();
    let infos = resources.read::<BuildingInfos>();
    let sweeps = resources.read::<crate::souls::lifecycle::ClosureSweeps>();
    // Cargo that names a closed site waits for the closure sweep, which releases it within its
    // per-tick budget. Releasing it here would be a second, unmetered path.
    let settling = |endpoint: &[Endpoint; 2]| {
        endpoint
            .iter()
            .any(|endpoint| sweeps.pending_site(endpoint.building))
    };
    let book = &mut *book;

    let valid = |routes: &mut RouteCache, source: Endpoint, dest: Endpoint| {
        source.live(world, &map, &infos)
            && dest.live(world, &map, &infos)
            && routes.reaches(&map, source.building, dest.building)
    };
    // Not on a route cache rebuild: the cache is not saved, so a loaded game would
    // check off-cycle where the uninterrupted one does not.
    let check_queued = match_due || topology_edited;
    // A source without a driver cannot send its booking, but a depot that has
    // one collects stock booked for it, unless its trucks gave up on the road
    // to the source and are cooling down.
    let suspended = &book.suspended;
    let can_send = |shipment: &Shipment| {
        let SoulID::GoodsCompany(company) = shipment.source.soul else {
            return false;
        };
        assigned_driver(world, shipment.source, company).is_some()
            || depot_can_collect(world, suspended, &map, shipment, now, |_| true)
    };
    let mut shipments: BTreeSet<_> = book
        .shipments
        .iter()
        .filter(|_| check_queued)
        .filter_map(|(&id, shipment)| {
            if settling(&[shipment.source, shipment.destination])
                || matches!(shipment.source.soul, SoulID::GoodsCompany(company) if sweeps.stranded_source(company))
            {
                return None;
            }
            (now >= shipment.reserved_at + TICKS_PER_BUDGET_DAY
                || !valid(&mut book.routes, shipment.source, shipment.destination)
                || !can_send(shipment))
            .then_some(id)
        })
        .collect();
    let mut failed_routes = BTreeSet::new();
    let loads: Vec<_> = book
        .loads
        .iter_mut()
        .filter_map(|(&id, load)| {
            if settling(&[load.source, load.destination])
                || sweeps.is_departed(SoulID::Human(load.driver))
            {
                return None;
            }
            let Some(human) = world.humans.get(load.driver) else {
                return Some(id);
            };
            let Some(vehicle) = world.vehicles.get(load.vehicle) else {
                return Some(id);
            };
            load.used_truck |= human.location == Location::Vehicle(load.vehicle);
            let collecting = load.collected_by_destination(world);
            let to_destination = human.router.target_dest
                == Some(Destination::Building(load.destination()));
            let to_source = collecting
                && human.router.target_dest == Some(Destination::Building(load.source()));
            if (to_destination || to_source) && routing_failed(human, vehicle, load.vehicle) {
                let since = *load.routing_error_since.get_or_insert(now);
                // No curb spot, though the stop keeps bays for trucks: they are
                // busy, and wait their turn.
                let stop = if to_source {
                    load.source()
                } else {
                    load.destination()
                };
                let waits_for_bay = matches!(
                    human.router.last_error,
                    Some(RouterError::ReservingParkingSpot(_))
                ) && !resources
                    .read::<ParkingManagement>()
                    .bays_of(stop)
                    .is_empty();
                let window = if waits_for_bay {
                    BAY_WAIT_WINDOW
                } else {
                    ROUTING_RETRY_WINDOW
                };
                if now >= since + window {
                    // The leg that failed: a depot's truck failing to reach
                    // its supplier says nothing of the supplier's own route.
                    failed_routes.insert(if to_source {
                        (load.destination, load.source)
                    } else {
                        (load.source, load.destination)
                    });
                    return Some(id);
                }
            } else {
                load.routing_error_since = None;
            }
            let picked_up = load.picked_up();
            let holds_load = human.work.as_ref().is_some_and(|work| {
                matches!(work.kind, WorkKind::Driver {
                    load: Some(token),
                    deliver_order: Some(dest),
                    ..
                } if token == id && dest == load.destination())
            });
            let assigned = load.assigned(world);
            if !collecting
                && !load.accepted_departure
                && holds_load
                && assigned
                && to_destination
                && human.location == Location::Vehicle(load.vehicle)
                && vehicle.it.accepted_freight_motion_at(now)
            {
                load.accepted_departure = true;
            }
            let on_the_road = human.location == Location::Vehicle(load.vehicle)
                && matches!(
                    vehicle.vehicle.state,
                    VehicleState::Driving | VehicleState::Panicking(_)
                );
            let stalled = on_the_road && {
                let mut progress = book.progress.get(&id).copied();
                let stalled = stalled(&mut progress, vehicle.trans.pos, now);
                book.progress
                    .extend(progress.map(|progress| (id, progress)));
                stalled
            };
            if !on_the_road {
                book.progress.remove(&id);
            }
            if stalled {
                log::warn!("freight load {id:?} has not moved for an hour; releasing it");
            }
            // The source may be gone once its stock is on the truck.
            let viable = if picked_up {
                load.destination.live(world, &map, &infos)
            } else {
                valid(&mut book.routes, load.source, load.destination)
            };
            (now >= load.expires_at(load.driver_on_foot(human, collecting), collecting)
                || !viable
                || !assigned
                || !holds_load
                || stalled)
                .then_some(id)
        })
        .collect();
    // Stock queued on a route that gave up is released with it, and the route
    // waits out its cooldown so the next match can choose another lane.
    for &(source, destination) in &failed_routes {
        log::warn!("freight route {source:?} -> {destination:?} kept failing; suspending it");
        book.suspend_route(&map, source, destination, now);
        shipments.extend(book.shipments.iter().filter_map(|(&id, shipment)| {
            (shipment.source == source && shipment.destination == destination
                && !settling(&[shipment.source, shipment.destination])
                && !matches!(source.soul, SoulID::GoodsCompany(company) if sweeps.stranded_source(company)))
                .then_some(id)
        }));
    }
    // A load released from a depot's truck frees the depot's driver, not the
    // supplier's: the supplier's own trucks are unaffected.
    let released_sources = shipments
        .iter()
        .map(|id| book.shipments[id].source)
        .chain(loads.iter().map(|id| book.loads[id].depot(world)))
        .collect();
    release(
        book,
        world,
        resources,
        shipments.into_iter().collect(),
        loads,
        Release::Cancelled,
    );
    book.progress.retain(|id, _| book.loads.contains_key(id));
    track_returns(book, world, resources, now);
    track_station_trucks(book, world, resources, &map, &infos, now);
    if match_due {
        audit_freight_bays(world, resources, now);
        book.suspended.retain(|_, route| now < route.until);
        let pulls = match_shipments(book, world, resources, &map, &infos, now, &released_sources);
        // Deliveries claim drivers first. The depots' pulls take what is left.
        let routes = if book.shipments.is_empty() {
            Vec::new()
        } else {
            let routes =
                ordered_shipment_routes(book, world, &map, &infos, &resources.read::<Market>());
            dispatch(book, world, resources, &map, now, &released_sources, &routes);
            routes
        };
        start_pulls(book, world, resources, now, &released_sources, pulls);
        if !routes.is_empty() {
            let pulls = pull_waiting_shipments(
                book,
                world,
                resources,
                &map,
                now,
                &released_sources,
                &routes,
            );
            start_pulls(book, world, resources, now, &released_sources, pulls);
        }
        grow_starved_fleets(book, world, resources, &map, now);
        record_warehouse_activity(book, world, &map, &infos, now);
        record_export_access(book, world, resources, &map, &infos, now);
        order_imports(book, world, resources, &map, &infos, now);
        dispatch_station_trucks(book, world, resources, &map, now);
    }
}

/// Records a moving truck's position and whether it has stood still for
/// [`LOAD_STALL_TICKS`].
fn stalled(progress: &mut Option<LoadProgress>, pos: geom::Vec3, now: u64) -> bool {
    let last = progress.get_or_insert(LoadProgress {
        at: pos,
        since: now,
    });
    if last.at.distance(pos) >= STALL_DISTANCE {
        *last = LoadProgress {
            at: pos,
            since: now,
        };
    }
    now >= last.since + LOAD_STALL_TICKS
}

/// Live stations with a gate that at least one consist can serve.
fn import_stations(
    routes: &mut RouteCache,
    world: &World,
    map: &Map,
    infos: &BuildingInfos,
) -> Vec<Endpoint> {
    let trains: Vec<_> = world
        .trains
        .values()
        .filter_map(|train| train_lane(map, train).map(|lane| (train, lane)))
        .collect();
    if trains.is_empty() {
        return Vec::new();
    }
    world
        .freight_stations
        .iter()
        .filter_map(|(id, station)| {
            let endpoint = Endpoint {
                soul: SoulID::FreightStation(id),
                building: station.f.building,
            };
            if !endpoint.live(world, map, infos) {
                return None;
            }
            routes
                .rail_gates(map, endpoint.building, train_stop(&station.trans))
                .iter()
                .any(|gate| {
                    trains
                        .iter()
                        .any(|&(train, lane)| gate.approach(Tick(0), map, train, lane).is_some())
                })
                .then_some(endpoint)
        })
        .collect()
}

/// Units of the input the recipe uses during an import lead time.
fn lead_demand(input: Input) -> u64 {
    (IMPORT_LEAD * u64::from(input.amount)).div_ceil(input.recipe_ticks.max(1))
}

/// Stock an import reorder fills up to: one batch plus two lead times of
/// recipe runs. One truckload limits the lead-time buffer.
fn import_target(input: Input) -> u32 {
    (u64::from(input.amount) + 2 * lead_demand(input))
        .min(u64::from(STATION_TRUCK_CAPACITY))
        .max(u64::from(input.amount)) as u32
}

/// A buyer that imports reorders at this stock, before it runs out. The
/// reorder fills at least a quarter of the target, so trucks run well loaded.
fn import_reorder_point(input: Input) -> u32 {
    let target = import_target(input);
    (u64::from(input.amount) + lead_demand(input))
        .min(u64::from(target) * 3 / 4)
        .max(u64::from(input.amount)) as u32
}

/// Imports what local freight leaves short, from the nearest station with
/// train service that reaches the buyer by road, up to the import target.
/// A recipe input is ordered when its buy order is open and no truck on its
/// way brings enough. A buyer that imported it within a day and has no truck
/// coming reorders at the reorder point instead, so it need not run out first.
/// Orders that local deliveries made unnecessary close before loading.
fn order_imports(
    book: &mut CargoBook,
    world: &mut World,
    resources: &Resources,
    map: &Map,
    infos: &BuildingInfos,
    now: u64,
) {
    let sweeps = resources.read::<ClosureSweeps>();
    let market = resources.read::<Market>();
    for (station, desk) in &mut book.imports {
        if !station.live(world, map, infos) {
            continue;
        }
        desk.orders.retain(|order| {
            order.quantity.units > 0
                && (order.buyer.live(world, map, infos)
                    || sweeps.pending_site(order.buyer.building))
        });
    }
    // Only a truck on its way, and not overdue, defers an import. Stock queued
    // at a producer can wait hours for a driver or a full load.
    let local = book.arriving(Some(now));
    let local = |key| local.get(&key).copied().unwrap_or(0);

    // Close open orders that local stock already covers.
    for (terminal, desk) in &mut book.imports {
        if sweeps.pending_site(terminal.building) {
            continue;
        }
        desk.orders.retain(|order| {
            let (buyer, item) = (order.buyer, order.quantity.item);
            if sweeps.pending_site(buyer.building) {
                return true;
            }
            destination_input(world, map, infos, buyer, item).is_none_or(|input| {
                u64::from(on_hand(&market, buyer, item)) + u64::from(local((buyer, item)))
                    < u64::from(import_target(input))
            })
        });
    }
    // A road edit can leave an open order's station unable to reach its buyer
    // by road even though both records are intact. Release those reservations
    // so the shortfall is reordered from a reachable terminal; physical stock
    // and loaded trucks stay put.
    {
        let routes = &mut book.routes;
        for (&terminal, desk) in &mut book.imports {
            if sweeps.pending_site(terminal.building) {
                continue;
            }
            desk.orders.retain(|order| {
                sweeps.pending_site(order.buyer.building)
                    || routes.reaches(map, terminal.building, order.buyer.building)
            });
        }
    }
    {
        let mut trace = resources.write::<FreightTrace>();
        for (&terminal, desk) in &book.imports {
            if !sweeps.pending_site(terminal.building) {
                trace.detach_closed_orders(terminal, desk);
            }
        }
    }
    let mut pending = book.imports_pending();

    book.no_import_route.clear();
    book.import_blockers.clear();
    book.import_customers.retain(|&(buyer, _), &mut last| {
        now < last + TICKS_PER_BUDGET_DAY && buyer.live(world, map, infos)
    });
    // Open buy orders and recent import customers, with the order's quantity.
    let mut wants = BTreeMap::<(Endpoint, ItemID), Option<u32>>::new();
    for (&item, single) in market.iter() {
        if single.optout_exttrade() {
            continue;
        }
        for (buyer, order) in single.buy_orders() {
            let SoulID::GoodsCompany(id) = buyer else {
                continue;
            };
            let Some(company) = world.companies.get(id) else {
                continue;
            };
            let buyer = Endpoint {
                soul: buyer,
                building: company.comp.building,
            };
            if company.comp.proto.prototype().storage.is_none() && buyer.live(world, map, infos) {
                wants.insert((buyer, item), Some(order.qty));
            }
        }
    }
    for &key in book.import_customers.keys() {
        wants.entry(key).or_insert(None);
    }
    let mut stations = None;
    for ((buyer, item), ordered) in wants {
        let Some(input) = destination_input(world, map, infos, buyer, item) else {
            continue;
        };
        let key = (buyer, item);
        let stock = u64::from(on_hand(&market, buyer, item));
        let imported = pending.get(&key).copied().unwrap_or(0);
        let short = ordered.is_some_and(|qty| local(key) < qty);
        let running_low = book.import_customers.contains_key(&key)
            && local(key) == 0
            && stock + imported < u64::from(import_reorder_point(input));
        if !short && !running_low {
            continue;
        }
        let target = import_target(input);
        let covered = stock + u64::from(local(key)) + imported;
        let units = bounded_transfer(u64::from(target).saturating_sub(covered), target);
        if units == 0 {
            continue;
        }
        let trace = resources.read::<FreightTrace>();
        let mut reachable: Vec<_> = stations
            .get_or_insert_with(|| import_stations(&mut book.routes, world, map, infos))
            .iter()
            .copied()
            .filter(|station| book.routes.reaches(map, station.building, buyer.building))
            .collect();
        reachable
            .sort_unstable_by_key(|&station| (straight_distance(map, buyer, station), station));
        let station = reachable
            .iter()
            .copied()
            .find(|&station| trace.terminal_policy(station).policy.admit_imports);
        let Some(station) = station else {
            let blocker = if let Some(&held) = reachable.first() {
                ImportBlocker::AdmissionHeld(held)
            } else {
                book.no_import_route.insert(buyer);
                ImportBlocker::NoRoute
            };
            book.import_blockers.insert(key, blocker);
            continue;
        };
        drop(trace);
        book.imports.entry(station).or_default().place(ImportOrder {
            buyer,
            quantity: ItemQuantity { item, units },
            ordered_at: now,
        });
        *pending.entry(key).or_default() += u64::from(units);
    }
    drop(market);
    if let Some(index) = &mut book.import_index {
        for (&terminal, desk) in &book.imports {
            if !sweeps.pending_site(terminal.building) {
                index.reindex_orders(terminal, desk);
            }
        }
    }
    let spawn = resources.read::<ParCommandBuffer<FreightStationEnt>>();
    for (station, desk) in &book.imports {
        let SoulID::FreightStation(id) = station.soul else {
            continue;
        };
        if let Some(entity) = world.freight_stations.get_mut(id) {
            entity.f.wanted_cargo = desk.wanted_cargo();
        }
        let fleet = book
            .station_trucks
            .values()
            .filter(|truck| truck.station == *station)
            .count();
        if desk.orders.is_empty() || fleet >= STATION_TRUCKS || !station.live(world, map, infos) {
            continue;
        }
        let station = *station;
        spawn.exec_ent(id, move |sim| {
            let Some(door) = sim.map().get(station.building).map(|b| b.door_pos) else {
                return;
            };
            for _ in fleet..STATION_TRUCKS {
                let truck = spawn_truck_at_depot(sim, door);
                let mut book = sim.write::<CargoBook>();
                let fleet = StationTruck {
                    station,
                    trip: None,
                };
                if let Some(index) = &mut book.import_index {
                    index.add_truck(truck, &fleet);
                }
                book.station_trucks.insert(truck, fleet);
            }
        });
    }
}

/// Sends idle station trucks to reachable, stocked-out recipes first. Within
/// each priority class, the oldest available order gets the next truck.
fn dispatch_station_trucks(
    book: &mut CargoBook,
    world: &World,
    resources: &Resources,
    map: &Map,
    now: u64,
) {
    let tick = resources.read::<prototypes::GameTime>().tick;
    let commands = resources.read::<ParCommandBuffer<VehicleEnt>>();
    let market = resources.read::<Market>();
    let infos = resources.read::<BuildingInfos>();
    let CargoBook {
        imports,
        station_trucks,
        routes,
        import_index,
        ..
    } = book;
    let mut trace = resources.write::<FreightTrace>();
    let mut active = BTreeMap::<Endpoint, usize>::new();
    for fleet in station_trucks.values().filter(|fleet| fleet.trip.is_some()) {
        *active.entry(fleet.station).or_default() += 1;
    }
    for (&truck, fleet) in station_trucks.iter_mut() {
        if !fleet.station.live(world, map, &infos) {
            continue;
        }
        let Some(vehicle) = world.vehicles.get(truck) else {
            continue;
        };
        if fleet.trip.is_some() || !matches!(vehicle.vehicle.state, VehicleState::ParkedAtDepot) {
            continue;
        }
        if !crate::transportation::tram_grant::vehicle_placement_clear(
            resources,
            vehicle.trans,
            VehicleKind::Truck,
        ) {
            continue;
        }
        let runs = active.entry(fleet.station).or_default();
        if *runs >= usize::from(trace.terminal_policy(fleet.station).policy.max_truck_runs) {
            continue;
        }
        let Some(desk) = imports.get_mut(&fleet.station) else {
            continue;
        };
        let ImportDesk { stock, orders, .. } = desk;
        let mut ranked: Vec<_> = orders
            .iter()
            .enumerate()
            .filter_map(|(index, order)| {
                let item = order.quantity.item;
                (order.quantity.units > 0
                    && order.buyer.live(world, map, &infos)
                    && stock.get(&item).copied().unwrap_or(0) > 0)
                    .then(|| {
                        let routine =
                            !input_stocked_out(world, map, &infos, &market, order.buyer, item);
                        (routine, order.ordered_at, index)
                    })
            })
            .collect();
        ranked.sort_unstable();

        let mut attempted = BTreeSet::new();
        let Some((buyer, route, lane, position)) = ranked.iter().find_map(|&(_, _, index)| {
            let buyer = orders[index].buyer;
            if !attempted.insert(buyer)
                || !routes.reaches(map, fleet.station.building, buyer.building)
            {
                return None;
            }
            let access = routes.access(map, buyer.building)?;
            let route = Itinerary::route(
                tick,
                vehicle.trans.pos,
                access.drive_pos,
                map,
                PathKind::Vehicle,
            )?;
            let plan = route.get_route()?;
            let last = plan.reversed_route.first().unwrap_or(&plan.cur);
            let TraverseKind::Lane(lane) = last.kind else {
                return None;
            };
            let position = last.raw_points(map)?.project(access.drive_pos);
            Some((buyer, route, lane, position))
        }) else {
            continue;
        };

        let mut room = STATION_TRUCK_CAPACITY;
        let mut items = BTreeMap::<_, u32>::new();
        let mut ordered_at = now;
        let mut planned = Vec::new();
        let mut claimed = BTreeMap::<_, u64>::new();
        for (_, _, index) in ranked {
            let order = &orders[index];
            let ItemQuantity { item, units } = order.quantity;
            let held = stock[&item];
            let prior = claimed.entry(item).or_default();
            let available =
                held.saturating_sub(*prior + u64::from(items.get(&item).copied().unwrap_or(0)));
            if order.buyer != buyer {
                // An earlier reachable customer gets first claim on shared
                // stock even if its order must leave on a different truck.
                if !attempted.contains(&order.buyer)
                    && routes.reaches(map, fleet.station.building, order.buyer.building)
                {
                    *prior += u64::from(bounded_transfer(available, units));
                }
                continue;
            }
            let loaded = bounded_transfer(available, units.min(room));
            if loaded == 0 {
                continue;
            }
            planned.push((index, loaded));
            room -= loaded;
            *items.entry(item).or_default() += loaded;
            ordered_at = ordered_at.min(order.ordered_at);
            if room == 0 {
                break;
            }
        }
        if items.is_empty() || !trace.can_load_truck(fleet.station, &items, stock) {
            continue;
        }
        for (index, loaded) in planned {
            let order = &mut orders[index];
            order.quantity.units -= loaded;
            *stock.get_mut(&order.quantity.item).unwrap() -= u64::from(loaded);
        }
        orders.retain(|order| order.quantity.units > 0);
        stock.retain(|_, units| *units > 0);
        trace.load_truck(
            truck,
            fleet.station,
            buyer,
            &items,
            stock,
            lane,
            position,
            now,
        );
        trace.detach_closed_orders(fleet.station, desk);
        *runs += 1;
        fleet.trip = Some(ImportTrip {
            buyer,
            items: items
                .into_iter()
                .map(|(item, units)| ItemQuantity { item, units })
                .collect(),
            ordered_at,
            departed_at: now,
            returning: false,
            routing_error_since: None,
            progress: None,
        });
        if let Some(index) = import_index {
            index.reindex_orders(fleet.station, desk);
            index.add_truck(truck, fleet);
        }
        commands.exec_ent(truck, move |sim| {
            unpark(sim, truck);
            if let Some(vehicle) = sim.world.vehicles.get_mut(truck) {
                vehicle.it = route;
            }
        });
    }
}

enum StationLeg {
    Unload,
    Abort,
    Park,
}

/// Follows station trucks. A truck unloads at the buyer when its route ends
/// and drives back. A trip that keeps failing to route, or outlasts a delivery
/// window, returns its cargo to the station stock and the truck to the station.
fn track_station_trucks(
    book: &mut CargoBook,
    world: &mut World,
    resources: &Resources,
    map: &Map,
    infos: &BuildingInfos,
    now: u64,
) {
    let sweeps = resources.read::<ClosureSweeps>();
    let routes = &mut book.routes;
    let trace = resources.read::<FreightTrace>();
    let legs: Vec<_> = book
        .station_trucks
        .iter_mut()
        .filter_map(|(&truck, fleet)| {
            let trip = fleet.trip.as_mut()?;
            if sweeps.pending_site(fleet.station.building)
                || (!trip.returning && sweeps.pending_site(trip.buyer.building))
            {
                return None;
            }
            let vehicle = world.vehicles.get(truck)?;
            let moving = matches!(
                vehicle.vehicle.state,
                VehicleState::Driving | VehicleState::Panicking(_)
            );
            if moving && vehicle.it.is_wait_for_reroute().is_some() {
                trip.routing_error_since.get_or_insert(now);
            } else {
                trip.routing_error_since = None;
            }
            let stalled = moving && stalled(&mut trip.progress, vehicle.trans.pos, now);
            if !moving {
                trip.progress = None;
            }
            if stalled {
                log::warn!("station truck {truck:?} has not moved for an hour; calling it back");
            }
            let gave_up = trip
                .routing_error_since
                .is_some_and(|since| now >= since + ROUTING_RETRY_WINDOW)
                || now >= trip.departed_at + DELIVERY_EXPIRY
                || stalled;
            let destination = if trip.returning {
                fleet.station
            } else {
                trip.buyer
            };
            let arrived = moving
                && vehicle.it.has_ended(0.0)
                && (trip.returning || trace.truck_arrived(truck))
                && routes
                    .access(map, destination.building)
                    .is_some_and(|access| {
                        vehicle.it.end_pos() == Some(access.drive_pos)
                            && vehicle.it.get_travers().is_some_and(|traversal| {
                                traversal.raw_points(map).is_some_and(|points| {
                                    points.project(access.drive_pos).distance(vehicle.trans.pos)
                                        < 0.5
                                })
                            })
                    });
            match (trip.returning, arrived, gave_up) {
                (false, true, _) => Some((truck, StationLeg::Unload)),
                (false, false, true) => Some((truck, StationLeg::Abort)),
                (true, true, _) | (true, false, true) => Some((truck, StationLeg::Park)),
                _ => None,
            }
        })
        .collect();
    drop(trace);
    if legs.is_empty() {
        return;
    }
    let tick = resources.read::<prototypes::GameTime>().tick;
    for (truck, leg) in legs {
        let fleet = book.station_trucks.get_mut(&truck).unwrap();
        let station = fleet.station;
        let trip = fleet.trip.as_mut().unwrap();
        let items = std::mem::take(&mut trip.items);
        let buyer = trip.buyer;
        if !trip.returning {
            if let Some(index) = &mut book.import_index {
                if buyer.building != station.building {
                    index.remove(buyer.building, ImportKey::Truck(truck));
                }
            }
        }
        let restock = match leg {
            StationLeg::Unload if buyer.live(world, map, infos) => {
                let booked = unload_import(book, resources, station, buyer, &items, now);
                resources.write::<FreightTrace>().settle_truck(
                    truck,
                    station,
                    buyer,
                    FreightStage::Delivered,
                    &booked,
                    now,
                );
                false
            }
            StationLeg::Park => false,
            StationLeg::Unload | StationLeg::Abort => true,
        };
        if restock {
            let stage = if book.imports.contains_key(&station) {
                FreightStage::Returned
            } else {
                FreightStage::WrittenOff
            };
            resources.write::<FreightTrace>().settle_truck(
                truck,
                station,
                buyer,
                stage,
                &BTreeMap::new(),
                now,
            );
            match book.imports.get_mut(&station) {
                Some(desk) => desk.restock(&items),
                None => {
                    let mut market = resources.write::<Market>();
                    for line in &items {
                        market.record_freight_loss(line.item, line.units);
                    }
                }
            }
        }
        let home = match leg {
            StationLeg::Unload => book.routes.access(map, station.building).and_then(|home| {
                Itinerary::route(
                    tick,
                    world.vehicles[truck].trans.pos,
                    home.drive_pos,
                    map,
                    PathKind::Vehicle,
                )
            }),
            StationLeg::Abort | StationLeg::Park => None,
        };
        let fleet = book.station_trucks.get_mut(&truck).unwrap();
        if let Some(route) = home {
            let trip = fleet.trip.as_mut().unwrap();
            trip.returning = true;
            trip.routing_error_since = None;
            trip.progress = None;
            world.vehicles[truck].it = route;
        } else {
            fleet.trip = None;
            park_station_truck(world, resources, map, truck, station);
        }
    }
}

fn unload_import(
    book: &mut CargoBook,
    resources: &Resources,
    station: Endpoint,
    buyer: Endpoint,
    items: &[ItemQuantity],
    now: u64,
) -> BTreeMap<ItemID, Money> {
    let mut booked = BTreeMap::new();
    for &ItemQuantity { item, units } in items {
        let trade = {
            let mut market = resources.write::<Market>();
            market.receive_freight(buyer.soul, item, units);
            market.freight_import(station.soul, buyer.soul, item, units)
        };
        book.day_mut(now)
            .receipt_mut(buyer.soul, item)
            .station_units += u64::from(units);
        book.import_customers.insert((buyer, item), now);
        Budget::apply(resources, BudgetCategory::TradeImport, trade.money_delta);
        resources.write::<EcoStats>().record_trade(&trade);
        *booked.entry(item).or_default() += trade.money_delta;
    }
    booked
}

/// Puts a station truck back in the station's yard, off the road.
fn park_station_truck(
    world: &mut World,
    resources: &Resources,
    map: &Map,
    truck: VehicleID,
    station: Endpoint,
) {
    let Some(vehicle) = world.vehicles.get_mut(truck) else {
        return;
    };
    if let Some(collider) = vehicle.collider.take() {
        resources
            .write::<TransportGrid>()
            .remove_maintain(collider.0);
    }
    vehicle.vehicle.state = VehicleState::ParkedAtDepot;
    vehicle.it = Itinerary::NONE;
    vehicle.speed.0 = 0.0;
    if let Some(building) = map.get(station.building) {
        vehicle.trans = geom::Transform::new(building.door_pos);
    }
}

/// Records what each warehouse is doing after a match and dispatch, or the
/// first reason it is idle.
fn record_warehouse_activity(
    book: &mut CargoBook,
    world: &World,
    map: &Map,
    infos: &BuildingInfos,
    now: u64,
) {
    book.activity.clear();
    let live = |id: CompanyID, building: BuildingID| {
        let endpoint = Endpoint {
            soul: SoulID::GoodsCompany(id),
            building,
        };
        endpoint.live(world, map, infos).then_some(endpoint)
    };
    let producers: Vec<_> = world
        .companies
        .iter()
        .filter_map(|(id, company)| {
            let proto = company.comp.proto.prototype();
            if proto.storage.is_some() || (proto.id.is_growable() && !book.growable_freight) {
                return None;
            }
            DispatchPolicy::for_prototype(proto)?;
            let recipe = proto.recipe.as_ref()?;
            Some((live(id, company.comp.building)?, recipe))
        })
        .collect();
    for (id, company) in &world.companies {
        let Some(spec) = company.comp.proto.prototype().storage.as_ref() else {
            continue;
        };
        let Some(warehouse) = live(id, company.comp.building) else {
            continue;
        };
        let building = warehouse.building;
        let activity = if book
            .loads
            .values()
            .any(|load| load.source() == building || load.destination() == building)
            || book.returning.values().any(|trip| trip.depot == warehouse)
        {
            WarehouseActivity::Moving
        } else if book
            .shipments
            .values()
            .any(|s| s.source == warehouse || s.destination == warehouse)
        {
            WarehouseActivity::Queued
        } else if assigned_driver(world, warehouse, id).is_none() {
            WarehouseActivity::NoWorkers
        } else if book.restocking.contains(&id) {
            let items = stored_items(spec);
            let in_reach = producers.iter().any(|&(producer, recipe)| {
                recipe
                    .production
                    .iter()
                    .any(|output| items.contains(&output.id))
                    && book.physical_route(map, producer, warehouse, now)
            });
            if book.truck_starved.contains(&warehouse) {
                WarehouseActivity::WaitingForTrucks
            } else if in_reach {
                WarehouseActivity::WaitingForSupply
            } else {
                WarehouseActivity::NoSupplierInReach
            }
        } else {
            WarehouseActivity::NothingBelowWatermark
        };
        book.activity.insert(id, activity);
    }
}

/// Gives a source that cannot book another departure one more truck for every
/// [`FLEET_STARVATION`] its oldest cargo has waited for one while a driver was
/// on shift, as long as a worker is left to drive it. Fleets stop at [`FLEET_GROWTH_FACTOR`] times their
/// configured size. Only saved state decides: the cargo's age, not a timer.
/// Trucks a source should have once its oldest cargo has waited `waited` ticks.
fn fleet_target(configured: usize, waited: u64) -> usize {
    (configured + (waited / FLEET_STARVATION) as usize).min(configured * FLEET_GROWTH_FACTOR)
}

/// Game seconds the driver's shift has run, if it is on now.
fn shift_elapsed(work: &crate::souls::desire::Work, time: &GameTime) -> Option<i32> {
    let now = time.daytime.gamesec();
    if !work.work_inter.is_active(&time.daytime) {
        return None;
    }
    let (mut ran, mut over) = (0, 12 * SECONDS_PER_HOUR + 1);
    while over - ran > 1 {
        let middle = (ran + over) / 2;
        if work.work_inter.is_active(&DayTime::new(now - middle)) {
            ran = middle;
        } else {
            over = middle;
        }
    }
    Some(ran)
}

fn grow_starved_fleets(
    book: &CargoBook,
    world: &World,
    resources: &Resources,
    map: &Map,
    now: u64,
) {
    let time = resources.read::<GameTime>();
    let mut oldest = BTreeMap::<Endpoint, u64>::new();
    for shipment in book
        .shipments
        .values()
        .filter(|shipment| book.source_starved.contains(&shipment.source))
    {
        let since = oldest
            .entry(shipment.source)
            .or_insert(shipment.reserved_at);
        *since = (*since).min(shipment.reserved_at);
    }
    let commands = resources.read::<ParCommandBuffer<CompanyEnt>>();
    for (source, since) in oldest {
        let SoulID::GoodsCompany(company) = source.soul else {
            continue;
        };
        let (Some(entity), Some(door)) = (
            world.companies.get(company),
            map.get(source.building).map(|b| b.door_pos),
        ) else {
            continue;
        };
        let configured = entity.comp.proto.prototype().n_trucks as usize;
        let fleet = entity
            .comp
            .trucks
            .iter()
            .filter(|&&truck| world.vehicles.contains_key(truck))
            .count();
        // Cargo booked at night waits for the morning shift, not for a truck. Only
        // the time a driver has been on shift counts.
        let on_shift = assigned_drivers(world, source, company)
            .filter_map(|(driver, _)| shift_elapsed(world.humans[driver].work.as_ref()?, &time))
            .max()
            .map_or(0, |seconds| game_secs_to_ticks(seconds as u64));
        let target = fleet_target(configured, now.saturating_sub(since).min(on_shift));
        if fleet == 0 || fleet >= target || fleet >= entity.workers.0.len() {
            continue;
        }
        commands.exec_ent(company, move |sim| {
            if !sim.world.companies.contains_key(company) {
                return;
            }
            let truck = crate::transportation::spawn_truck_at_depot(sim, door);
            sim.world.companies[company].comp.trucks.push(truck);
        });
    }
}

/// Records how each company with a fleet can export, for the inspector.
fn record_export_access(
    book: &mut CargoBook,
    world: &World,
    resources: &Resources,
    map: &Map,
    infos: &BuildingInfos,
    now: u64,
) {
    book.export_access.clear();
    book.export_rail.clear();
    let trace = resources.read::<FreightTrace>();
    let stations: Vec<_> = world
        .freight_stations
        .iter()
        .filter_map(|(id, station)| {
            let endpoint = Endpoint {
                soul: SoulID::FreightStation(id),
                building: station.f.building,
            };
            endpoint
                .live(world, map, infos)
                .then(|| (endpoint, trace.admit_export(endpoint)))
        })
        .collect();
    drop(trace);
    // Only what a station has already looked up: asking would fill the cache
    // that the station's own dispatch reads, and the cache is not saved.
    let rail = |book: &CargoBook, station: Endpoint| match book.routes.rail.get(&station.building)
    {
        Some(gates) if !gates.is_empty() => RailService::Connected,
        Some(_) => RailService::NoGate,
        None => RailService::Unchecked,
    };
    let admitting: Vec<_> = stations
        .iter()
        .filter_map(|&(station, admits)| admits.then_some(station))
        .collect();
    let best_rail = admitting
        .iter()
        .map(|&station| rail(book, station))
        .max_by_key(|service| match service {
            RailService::NoGate => 0,
            RailService::Unchecked => 1,
            RailService::Connected => 2,
        });
    for (id, company) in &world.companies {
        let proto = company.comp.proto.prototype();
        if (proto.id.is_growable() && !book.growable_freight)
            || DispatchPolicy::for_prototype(proto).is_none()
        {
            continue;
        }
        let exports = proto.storage.is_some()
            || proto.recipe.as_ref().is_some_and(|recipe| {
                recipe.production.iter().any(|output| {
                    !output.id.prototype().optout_exttrade
                        && !household_items().contains(&output.id)
                })
            });
        let source = Endpoint {
            soul: SoulID::GoodsCompany(id),
            building: company.comp.building,
        };
        if !exports || !source.live(world, map, infos) {
            continue;
        }
        let has_driver = assigned_driver(world, source, id).is_some();
        let reaches = admitting
            .iter()
            .any(|&station| book.physical_route(map, source, station, now));
        let access = if stations.is_empty() {
            ExportAccess::NoStation
        } else if admitting.is_empty() {
            ExportAccess::NotAccepted
        } else if let Some(spec) = proto.storage.as_ref() {
            // A warehouse sends surplus by truck or not at all.
            if !has_driver {
                ExportAccess::Blocked(ExportBlocker::NoDriver)
            } else if !reaches {
                ExportAccess::Blocked(ExportBlocker::NoRoute)
            } else if book.warehouse_policy(id, spec) == WarehousePolicy::ReserveLocally {
                ExportAccess::Blocked(ExportBlocker::ReservedLocally)
            } else {
                ExportAccess::ByTruck
            }
        } else if !proto.id.is_growable() && has_driver && reaches {
            ExportAccess::ByTruck
        } else {
            ExportAccess::Handoff
        };
        book.export_access.insert(id, access);
        if let Some(service) = best_rail {
            book.export_rail.insert(id, service);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn z3_fix_wide_import_desk_preserves_legacy_bincode() {
        use common::saveload::{Bincode, Encoder};

        let item = ItemID::new("goods");
        let legacy = (
            BTreeMap::from([(item, u32::MAX)]),
            BTreeMap::from([(item, 1_u32)]),
            Vec::<ImportOrder>::new(),
        );
        let bytes = Bincode::encode(&legacy).unwrap();
        let mut desk: ImportDesk = Bincode::decode(&bytes).unwrap();
        assert_eq!(Bincode::encode(&desk).unwrap(), bytes);
        *desk.stock.get_mut(&item).unwrap() += 2;
        let bytes = Bincode::encode(&desk).unwrap();
        let restored: ImportDesk = Bincode::decode(&bytes).unwrap();
        assert_eq!(restored.stock[&item], u64::from(u32::MAX) + 2);
    }

    #[test]
    fn z3_accounting_large_batch_keeps_station_reorder_bounded() {
        let input = Input {
            destination: Endpoint {
                soul: SoulID::GoodsCompany(CompanyID::default()),
                building: BuildingID::default(),
            },
            amount: i32::MAX as u32,
            recipe_ticks: 1,
        };
        assert_eq!(import_target(input), input.amount);
        assert_eq!(import_reorder_point(input), input.amount);
    }

    #[test]
    fn z3_accounting_faster_batches_raise_road_and_station_targets() {
        let endpoint = Endpoint {
            soul: SoulID::GoodsCompany(CompanyID::default()),
            building: BuildingID::default(),
        };
        let policy = DispatchPolicy {
            capacity: 16,
            minimum: 8,
            max_wait: 2 * TICKS_PER_HOUR,
        };
        let normal = Input::new(endpoint, 2, 6.0 * TICKS_PER_HOUR as f64);
        let faster = Input::new(endpoint, 2, 3.0 * TICKS_PER_HOUR as f64);
        assert!(faster.target(policy) > normal.target(policy));
        assert!(import_target(faster) > import_target(normal));
        assert!(import_reorder_point(faster) > import_reorder_point(normal));
        assert!(import_target(faster) <= STATION_TRUCK_CAPACITY);
    }

    #[test]
    fn e2a_dispatch_full_partial_aged_and_urgent() {
        let policy = DispatchPolicy {
            capacity: 16,
            minimum: 8,
            max_wait: 2 * prototypes::TICKS_PER_HOUR,
        };
        assert_eq!(policy.quantity(25, 32, 0, false), 16);
        assert_eq!(policy.quantity(25, 5, 0, false), 5);
        assert_eq!(policy.quantity(7, 32, policy.max_wait - 1, false), 0);
        assert_eq!(policy.quantity(7, 32, policy.max_wait, false), 7);
        assert_eq!(policy.quantity(3, 32, 0, true), 3);
        assert_eq!(policy.quantity(16, 0, policy.max_wait, true), 0);
    }

    #[test]
    fn freight2_configured_fleets_cover_nominal_production() {
        let _fixture = crate::tests::TestCtx::new_fast();
        let round_trip = driving_ticks(2_000.0) + HANDLING_TICKS;
        let trips = 10 * TICKS_PER_HOUR / round_trip;
        assert_eq!(trips, 4);
        for proto in prototypes::prototypes_iter::<GoodsCompanyPrototype>() {
            let (Some(policy), Some(recipe)) =
                (DispatchPolicy::for_prototype(proto), proto.recipe.as_ref())
            else {
                continue;
            };
            let units: i32 = recipe
                .production
                .iter()
                .filter(|output| uses_road_freight(proto, output.id, true))
                .map(|output| output.amount)
                .sum();
            let daily_output = (TICKS_PER_BUDGET_DAY as f64 * f64::from(units)
                / recipe.batch_ticks())
            .ceil() as u64;
            let haulage = u64::from(proto.n_trucks) * u64::from(policy.capacity) * trips;
            assert!(
                haulage >= daily_output,
                "{}: {haulage} < {daily_output}",
                proto.name
            );
            assert!(proto.n_trucks <= proto.n_workers, "{}", proto.name);
        }
    }
}

#[cfg(test)]
mod lifecycle_tests {
    use super::*;
    use crate::economy::{DailyEconomyMetrics, FreightReceipt};
    use crate::info_views::freight::{ManifestPage, ManifestState};
    use crate::info_views::{ReadStatus, UnavailableReason, Work as ViewWork, WorkMeter};
    use crate::map::{BuildingKind, Pathfinder};
    use crate::map_dynamic::{freight_bays_eligible, RouterError, RoutingStep, SpotReservation};
    use crate::souls::desire::Work;
    use crate::souls::goods_company::company_soul;
    use crate::souls::human::spawn_human;
    use crate::tests::TestCtx;
    use crate::{HumanEnt, VehicleEnt, WorldCommand, INITIAL_TICK};
    use common::saveload::{Bincode, Encoder};
    use geom::{vec2, vec3, Vec2, OBB};
    use prototypes::{BuildingGen, GameTime, GoodsCompanyID, RecTimeInterval};

    fn p12_live_manifest(sim: &Simulation, truck: VehicleID) -> ManifestPage {
        sim.manifest_at(
            truck.into(),
            None,
            &mut WorkMeter::new(ViewWork::uniform(64)),
        )
    }

    fn p12_rail_manifest(sim: &Simulation, train: crate::TrainID) -> ManifestPage {
        sim.manifest_at(
            train.into(),
            None,
            &mut WorkMeter::new(ViewWork::uniform(64)),
        )
    }

    fn p12_resume_manifest(sim: &Simulation) -> Simulation {
        let bytes = sim
            .encode_slot(crate::SnapshotRevision::new(12))
            .unwrap()
            .into_snapshot_bytes();
        let resumed = Simulation::load_compressed_snapshot(&bytes, usize::MAX).unwrap();
        resumed.set_info_observation(true);
        resumed
    }

    fn p12_seed_manifests(sim: &Simulation) {
        sim.maintain_info_views(&mut WorkMeter::new(ViewWork::uniform(10_000)));
    }

    #[test]
    fn p12_c1_pickup_resume_pages_and_site_removal() {
        let (mut f, depot, driver, truck) = pull_fixture();
        mine_driver_is_late(&mut f);
        f.update(FREIGHT_MATCH_INTERVAL);
        let id = f.token();
        let site = f.source.building;
        let sim = p12_resume_manifest(&f.ctx.g);
        assert_eq!(
            p12_live_manifest(&sim, truck).state,
            ManifestState::IndexBuilding
        );
        p12_seed_manifests(&sim);
        assert_eq!(
            p12_live_manifest(&sim, truck).state,
            ManifestState::Collecting
        );
        assert_eq!(p12_live_manifest(&sim, truck).driver, Some(driver));

        // A legacy truck headed back to the depot may only have boarded.
        f.ctx
            .g
            .write::<CargoBook>()
            .loads
            .get_mut(&id)
            .unwrap()
            .used_truck = true;
        f.ctx.g.world.humans.edit(driver, |human| {
            human.router.target_dest = Some(Destination::Building(depot.building));
        });
        let ambiguous = p12_resume_manifest(&f.ctx.g);
        p12_seed_manifests(&ambiguous);
        assert_eq!(
            p12_live_manifest(&ambiguous, truck).state,
            ManifestState::Unknown
        );

        f.ctx.g.write::<CargoBook>().record_truck_parking(
            id,
            driver,
            truck,
            depot.building,
            site,
            ParkingSpotID::default(),
        );
        let sim = p12_resume_manifest(&f.ctx.g);
        p12_seed_manifests(&sim);
        let mut meter =
            WorkMeter::new(ViewWork::uniform(64).with(crate::info_views::WorkKind::Payload, 0));
        let page = sim.manifest_at(truck.into(), None, &mut meter);
        assert_eq!(page.state, ManifestState::Loaded);
        assert!(page.items.is_empty());
        let next = page.next.expect("payload should yield");
        let page = sim.manifest_at(
            truck.into(),
            Some(next),
            &mut WorkMeter::new(ViewWork::uniform(64)),
        );
        assert_eq!(page.status, ReadStatus::Ready);
        assert_eq!(page.items[0].item, Some(Fixture::coal()));
        assert_eq!(page.items[0].units, depot_policy().capacity);

        f.ctx.g.set_info_observation(true);
        p12_seed_manifests(&f.ctx.g);
        f.ctx.remove_fixture_building(site);
        assert_eq!(
            p12_live_manifest(&f.ctx.g, truck).state,
            ManifestState::Loaded
        );
        f.ctx.remove_fixture_building(depot.building);
        assert_eq!(
            p12_live_manifest(&f.ctx.g, truck).status,
            ReadStatus::Unavailable(UnavailableReason::InvalidKey)
        );
        assert_eq!(
            sim.manifest_at(
                f.truck.into(),
                Some(next),
                &mut WorkMeter::new(ViewWork::uniform(64))
            )
            .status,
            ReadStatus::Unavailable(UnavailableReason::InvalidKey)
        );
    }

    #[test]
    fn p12_c1_assigned_driver_and_company_return_are_live() {
        let mut f = Fixture::new();
        f.ctx.g.set_info_observation(true);
        p12_seed_manifests(&f.ctx.g);
        let page = p12_live_manifest(&f.ctx.g, f.truck);
        assert_eq!(page.state, ManifestState::Unknown);
        assert_eq!(page.driver, Some(f.driver));

        let SoulID::GoodsCompany(company) = f.source.soul else {
            unreachable!()
        };
        f.ctx.g.world.companies[company].comp.driver = None;
        f.ctx.g.world.humans.edit(f.driver, |human| {
            human.work.as_mut().unwrap().kind = WorkKind::Worker
        });
        assert_eq!(p12_live_manifest(&f.ctx.g, f.truck).driver, None);
        let (world, res) = f.ctx.g.world_res();
        crate::souls::goods_company::company_system(world, res);
        assert_eq!(p12_live_manifest(&f.ctx.g, f.truck).driver, Some(f.driver));

        let at = f.destination.building;
        f.ctx.g.world.humans.edit(f.driver, |human| {
            let WorkKind::Driver { deliver_order, .. } = &mut human.work.as_mut().unwrap().kind
            else {
                unreachable!()
            };
            *deliver_order = Some(at);
            human.router.use_vehicle(Some(f.truck));
        });
        assert_eq!(p12_live_manifest(&f.ctx.g, f.truck).destination, None);
        f.ctx.g.world.humans.edit(f.driver, |human| {
            human.router.target_dest = Some(Destination::Building(at))
        });
        assert_eq!(p12_live_manifest(&f.ctx.g, f.truck).destination, Some(at));
        f.ctx.g.world.humans.edit(f.driver, |human| {
            human.router.target_dest = None;
            human.work.as_mut().unwrap().kind = WorkKind::Driver {
                truck: f.truck,
                load: None,
                deliver_order: None,
            };
        });

        f.seed(16, 0);
        f.update(FREIGHT_MATCH_INTERVAL);
        let token = f.token();
        assert_eq!(
            p12_live_manifest(&f.ctx.g, f.truck).state,
            ManifestState::Planned
        );
        let (driver, truck, at) = (f.driver, f.truck, f.destination.building);
        unload_fixture(&mut f, driver, truck, at);
        assert!(!f.ctx.g.read::<CargoBook>().loads.contains_key(&token));
        let page = p12_live_manifest(&f.ctx.g, truck);
        assert_eq!(page.state, ManifestState::EmptyReturn);
        assert_eq!(page.driver, Some(driver));
        assert!(page.items.is_empty());

        f.ctx.g.world.humans.edit(driver, |human| human.work = None);
        p12_seed_manifests(&f.ctx.g);
        let page = p12_live_manifest(&f.ctx.g, truck);
        assert_eq!(page.state, ManifestState::Unknown);
        assert_eq!(page.driver, None);
    }

    #[test]
    fn p12_c1_manifest_bootstrap_checks_fleet_and_appointed_driver() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        let (other, _) = staff_depot(&mut f, depot);
        let SoulID::GoodsCompany(source) = f.source.soul else {
            unreachable!()
        };
        let mut wrong_job = f.ctx.g.world().humans[f.driver].work.clone().unwrap();
        wrong_job.workplace = depot.building;
        wrong_job.employer = None;
        f.ctx.g.world_mut_unchecked().humans[other].work = Some(wrong_job);

        let resumed = p12_resume_manifest(&f.ctx.g);
        p12_seed_manifests(&resumed);
        assert_eq!(p12_live_manifest(&resumed, f.truck).driver, Some(f.driver));

        let mut resumed = resumed;
        resumed.world.companies[source].comp.driver = None;
        assert_eq!(p12_live_manifest(&resumed, f.truck).driver, None);
        let resumed = p12_resume_manifest(&resumed);
        p12_seed_manifests(&resumed);
        assert_eq!(p12_live_manifest(&resumed, f.truck).driver, None);
    }

    #[test]
    fn p12_c1_seller_requires_accepted_motion_and_restores_departure() {
        let mut f = Fixture::new();
        f.seed(16, 0);
        f.update(FREIGHT_MATCH_INTERVAL);
        let id = f.token();
        let truck = f.truck;
        let resumed = p12_resume_manifest(&f.ctx.g);
        p12_seed_manifests(&resumed);
        assert_eq!(
            p12_live_manifest(&resumed, truck).state,
            ManifestState::Planned
        );

        // The legacy used-truck flag alone can mean the driver only boarded.
        f.ctx
            .g
            .write::<CargoBook>()
            .loads
            .get_mut(&id)
            .unwrap()
            .used_truck = true;
        f.ctx.g.set_info_observation(true);
        p12_seed_manifests(&f.ctx.g);
        assert_eq!(
            p12_live_manifest(&f.ctx.g, truck).state,
            ManifestState::Unknown
        );
        f.ctx.g.set_info_observation(false);
        for _ in 0..10_000 {
            f.ctx.tick_fast();
            if f.ctx
                .g
                .read::<CargoBook>()
                .loads
                .get(&id)
                .is_some_and(|load| load.accepted_departure)
            {
                break;
            }
        }
        let resumed = p12_resume_manifest(&f.ctx.g);
        p12_seed_manifests(&resumed);
        let page = p12_live_manifest(&resumed, truck);
        assert_eq!(page.state, ManifestState::Loaded);
        assert_eq!(page.items.iter().map(|line| line.units).sum::<u32>(), 16);
        assert_eq!(f.ctx.g.hashes(), resumed.hashes());

        let invalid =
            Bincode::encode(&(FreightProgressTail::default(), 1u8, vec![LoadId(u64::MAX)]))
                .unwrap();
        assert!(resumed
            .write::<CargoBook>()
            .restore_progress_tail(&invalid)
            .is_err());
    }

    #[test]
    fn p12_c1_terminal_items_return_and_pose_are_live() {
        let mut f = Fixture::with_companies("industrial-l1", "commercial-l1");
        let terminal = import_station(&mut f);
        let buyer = f.destination;
        let door = f.ctx.g.map().get(terminal.building).unwrap().door_pos;
        for _ in 0..=FREIGHT_MATCH_INTERVAL {
            f.ctx.tick_fast();
        }
        assert_eq!(
            f.ctx
                .g
                .write::<CargoBook>()
                .unload_train(terminal.soul, TRAIN_CAPACITY),
            0
        );
        f.ctx.g.set_info_observation(true);
        let mut loaded = None;
        for _ in 0..TRUCK_TRIP {
            f.ctx.tick_fast();
            loaded =
                f.ctx
                    .g
                    .read::<CargoBook>()
                    .station_trucks
                    .iter()
                    .find_map(|(&truck, fleet)| {
                        let trip = fleet.trip.as_ref()?;
                        (!trip.returning)
                            .then(|| (truck, trip.items.iter().map(|line| line.units).sum::<u32>()))
                    });
            if loaded.is_some() {
                break;
            }
        }
        let (truck, units) = loaded.expect("a station truck should dispatch");
        for sim in [&f.ctx.g, &p12_resume_manifest(&f.ctx.g)] {
            let page = p12_live_manifest(sim, truck);
            assert_eq!(page.state, ManifestState::Loaded);
            assert_eq!(page.driver, None);
            assert_eq!(page.destination, Some(buyer.building));
            assert_eq!(page.items.iter().map(|line| line.units).sum::<u32>(), units);
            assert!(page.items.iter().all(|line| line.fragment.is_some()));
        }
        for _ in 0..TRUCK_TRIP {
            f.ctx.tick_fast();
            if f.ctx.g.read::<CargoBook>().station_trucks[&truck]
                .trip
                .as_ref()
                .is_some_and(|trip| trip.returning)
            {
                break;
            }
        }
        let page = p12_live_manifest(&f.ctx.g, truck);
        assert_eq!(page.state, ManifestState::EmptyReturn);
        assert_eq!(page.destination, Some(terminal.building));
        assert!(page.items.is_empty());
        let resumed = p12_resume_manifest(&f.ctx.g);
        assert_eq!(
            p12_live_manifest(&resumed, truck).state,
            ManifestState::EmptyReturn
        );

        let (world, res) = f.ctx.g.world_res();
        world.vehicles.poses.lock().unwrap().changed.clear();
        park_station_truck(world, res, &res.read(), truck, terminal);
        assert!(world
            .vehicles
            .poses
            .lock()
            .unwrap()
            .changed
            .contains(&truck));
        assert_eq!(world.vehicles[truck].trans.pos, door);
    }

    fn p12_rail_call(
        sim: &mut Simulation,
        terminal: Endpoint,
        train: crate::TrainID,
        gate: RailAnchor,
        berth: RailAnchor,
        leg: RailLeg,
    ) -> FreightCallKey {
        use crate::souls::freight_station::FreightTrainState;

        let outside_gate = sim.map().external_train_stations[0];
        let now = crate::map_dynamic::transit::simulation_elapsed_ticks(sim).0;
        let mut trace = sim.write::<FreightTrace>();
        let key = FreightCallKey {
            terminal,
            train,
            outside_gate,
            epoch: trace.next_id(),
        };
        let mut call = CallManifest {
            key,
            gate,
            gate_departure: gate,
            berth,
            leg,
            departed: false,
            reached: false,
            departure_recorded: false,
            retry_at: 0,
            last_motion: now,
            imports: Vec::new(),
            exports: Vec::new(),
            exports_loaded: false,
        };
        if leg == RailLeg::Outbound {
            trace.reserve_exports(&mut call, 4);
            assert_eq!(trace.load_exports(&mut call, now), 4);
        }
        trace.calls.insert(train, call);
        drop(trace);

        let SoulID::FreightStation(station) = terminal.soul else {
            unreachable!()
        };
        let state = if leg == RailLeg::Outbound {
            FreightTrainState::Moving
        } else {
            FreightTrainState::Arriving
        };
        sim.world.freight_stations[station]
            .f
            .trains
            .push((train, state));
        key
    }

    fn p12_rail_tracks(sim: &Simulation) -> (LaneID, LaneID, crate::map::IntersectionID) {
        use crate::map::{LanePatternBuilder, MapProject, ProjectKind};

        let mut map = sim.map_mut();
        let rail = LanePatternBuilder::new().rail(true).one_way(true);
        let (junction, approach) = map
            .make_connection(
                MapProject::ground(vec3(620.0, 710.0, 0.0)),
                MapProject::ground(vec3(820.0, 710.0, 0.0)),
                None,
                &rail.speed_limit(30.0).build(),
            )
            .unwrap();
        let start = MapProject {
            kind: ProjectKind::Intersection(junction),
            pos: map.get(junction).unwrap().pos,
        };
        let (_, exit) = map
            .make_connection(
                start,
                MapProject::ground(vec3(1060.0, 710.0, 0.0)),
                None,
                &rail.speed_limit(25.0).build(),
            )
            .unwrap();
        let lane = |road: RoadID| map.get(road).unwrap().lanes_iter().next().unwrap().0;
        (lane(approach), lane(exit), junction)
    }

    fn p12_step_rail(
        sim: &mut Simulation,
        train: crate::TrainID,
        speed: f32,
        after: &mut u64,
    ) -> Vec<(
        crate::info_views::traffic::TrackMotion,
        Option<crate::info_views::freight::RailActivation>,
    )> {
        use crate::info_views::traffic::MovementEvent;
        use crate::info_views::JournalRead;

        *sim.write::<GameTime>() = GameTime::new(Tick(sim.get_tick() + 1));
        sim.world.trains[train].speed.0 = speed;
        let (world, resources) = sim.world_res();
        crate::map_dynamic::itinerary_update(world, resources);
        sim.freight_movement_events(*after, |read| {
            let JournalRead::Changes(rows) = read else {
                panic!("expected delivered freight movements");
            };
            let mut steps = Vec::new();
            for (sequence, event) in rows {
                *after = *sequence;
                let MovementEvent::Track {
                    accepted,
                    motion,
                    activation,
                    ..
                } = *event
                else {
                    continue;
                };
                assert_eq!(motion.train, train);
                assert_eq!(accepted.owner, train.into());
                assert_eq!(accepted.boundary.elapsed_tick, motion.tick);
                assert_eq!(accepted.traversal, Some(motion.directed_traversal));
                assert_eq!((accepted.from, accepted.to), (motion.from, motion.to));
                assert_ne!(motion.from, motion.to);
                assert_eq!(accepted.substep, steps.len() as u32);
                assert_eq!(motion.substep, accepted.substep);
                assert_eq!(accepted.freight_departed, activation.is_some());
                steps.push((motion, activation));
            }
            steps
        })
    }

    #[test]
    fn p12_c1_rail_activation_resume_keeps_the_call_and_real_motion() {
        use crate::map::TraverseKind;
        use crate::souls::freight_station::freight_station_system;
        use crate::transportation::train::{
            cancel_train_route, spawn_train, RailWagonKind, TrainReservations,
        };

        for interrupted in [false, true] {
            let mut f = Fixture::new();
            let terminal = station(&mut f, true);
            let sim = &mut f.ctx.g;
            let (approach, exit, junction) = p12_rail_tracks(sim);
            let (berth, gate, start_offset) = {
                let map = sim.map();
                let approach = map.get(approach).unwrap();
                let exit = map.get(exit).unwrap();
                let start_offset = approach.points.length() - if interrupted { 0.0 } else { 20.0 };
                (
                    RailAnchor::project(approach, approach.points.point_along(start_offset))
                        .unwrap(),
                    RailAnchor::project(exit, exit.points.point_along(75.0)).unwrap(),
                    start_offset,
                )
            };
            let train = spawn_train(
                sim,
                &[prototypes::RollingStockID::new("locomotive")],
                RailWagonKind::Freight,
                approach,
                start_offset,
            )
            .unwrap();
            let route = Itinerary::route_rail(
                Tick(sim.get_tick()),
                &sim.map(),
                berth.position,
                approach,
                exit,
                145.0,
            )
            .expect("connected outbound itinerary");
            sim.world.trains[train].it = route;
            let key = p12_rail_call(sim, terminal, train, gate, berth, RailLeg::Outbound);
            let mut sim = p12_resume_manifest(sim);
            let mut sequence = 0;
            let start = sim.world.trains[train].trans.pos;
            // At the turn the movement guard holds a moving train until it has the reservation.
            let held_speed = if interrupted { 30.0 } else { 0.0 };
            assert!(p12_step_rail(&mut sim, train, held_speed, &mut sequence).is_empty());
            assert_eq!(sim.world.trains[train].trans.pos, start);
            assert_eq!(p12_rail_manifest(&sim, train).state, ManifestState::Planned);

            sim.write::<TrainReservations>()
                .reservations
                .insert(junction, train);
            let steps = p12_step_rail(&mut sim, train, 30.0, &mut sequence);
            let (motion, activation) = steps.first().expect("first accepted outbound substep");
            if interrupted {
                assert!(
                    matches!(motion.directed_traversal.kind, TraverseKind::Turn(turn) if turn.src == approach && turn.dst == exit)
                );
            } else {
                assert_eq!(motion.directed_traversal.kind, TraverseKind::Lane(approach));
            }
            let activation = activation.unwrap();
            assert_eq!(activation.call, key);
            assert!(!activation.inbound);
            assert!(!sim.read::<FreightTrace>().calls[&train].reached);
            assert_eq!(p12_rail_manifest(&sim, train).state, ManifestState::Loaded);

            let mut sim = p12_resume_manifest(&sim);
            let page = p12_rail_manifest(&sim, train);
            assert_eq!(page.state, ManifestState::Loaded);
            assert_eq!(page.destination, Some(key.outside_gate));
            assert_eq!((page.items[0].item, page.items[0].units), (None, 4));
            assert_eq!(sim.read::<FreightTrace>().calls[&train].key, key);

            let mut sequence = 0;
            if interrupted {
                let (world, resources) = sim.world_res();
                cancel_train_route(
                    train,
                    &mut world.trains[train],
                    &mut resources.write::<TrainReservations>(),
                );
                assert!(p12_step_rail(&mut sim, train, 30.0, &mut sequence).is_empty());
                assert!(!sim.read::<FreightTrace>().calls[&train].reached);
                *sim.write::<GameTime>() = GameTime::new(Tick(sim.get_tick() + TICKS_PER_HOUR));
            } else {
                let mut crossed_gate = false;
                let speed = 30.0;
                let remaining = {
                    let actor = &sim.world.trains[train];
                    actor
                        .it
                        .remaining_path(&sim.map(), actor.trans.pos)
                        .unwrap()
                };
                let distance: f32 = remaining.windows(2).map(|p| p[0].distance(p[1])).sum();
                let ticks = (distance / (speed * prototypes::DELTA)).ceil() as usize + 1;
                for _ in 0..ticks {
                    for (motion, activation) in p12_step_rail(&mut sim, train, speed, &mut sequence)
                    {
                        assert!(activation.is_none(), "activation is already saved");
                        crossed_gate |= motion.directed_traversal.kind == TraverseKind::Lane(exit)
                            && gate.before(motion.from)
                            && !gate.before(motion.to);
                    }
                    if sim.world.trains[train].it.has_ended(0.0) {
                        break;
                    }
                }
                assert!(crossed_gate);
                assert!(sim.world.trains[train].it.has_ended(0.0));
                assert!(sim.read::<FreightTrace>().calls[&train].reached);
            }
            let (world, resources) = sim.world_res();
            freight_station_system(world, resources);
            assert!(!sim.read::<FreightTrace>().calls.contains_key(&train));
            assert_eq!(p12_rail_manifest(&sim, train).state, ManifestState::Unknown);
        }
    }

    #[test]
    fn p12_c1_same_lane_inbound_activates_only_on_forward_marker_crossing() {
        use crate::map::{TraverseDirection, TraverseKind};
        use crate::transportation::train::{spawn_train, RailWagonKind};

        let mut f = Fixture::new();
        let terminal = import_station(&mut f);
        let sim = &mut f.ctx.g;
        let (_, lane, _) = p12_rail_tracks(sim);
        let (gate, berth, before) = {
            let map = sim.map();
            let lane = map.get(lane).unwrap();
            let anchor =
                |offset| RailAnchor::project(lane, lane.points.point_along(offset)).unwrap();
            (anchor(75.0), anchor(150.0), lane.points.point_along(74.75))
        };
        let train = spawn_train(
            sim,
            &[prototypes::RollingStockID::new("locomotive")],
            RailWagonKind::Freight,
            lane,
            75.25,
        )
        .unwrap();
        let key = p12_rail_call(sim, terminal, train, gate, berth, RailLeg::Inbound);
        let route =
            Itinerary::route_rail(Tick(sim.get_tick()), &sim.map(), before, lane, lane, 150.0)
                .unwrap();
        sim.world.trains[train].it = route.clone();
        let mut sim = p12_resume_manifest(sim);
        let mut sequence = 0;
        assert!(p12_step_rail(&mut sim, train, 30.0, &mut sequence).is_empty());
        assert_eq!(p12_rail_manifest(&sim, train).state, ManifestState::Planned);

        // A started inbound call may move, but crossing the marker in reverse is not a departure.
        sim.write::<FreightTrace>()
            .calls
            .get_mut(&train)
            .unwrap()
            .leg = RailLeg::InboundStarted;
        sim.world.trains[train].it = Itinerary::rail_reverse_for_test(lane, before);
        let reverse = p12_step_rail(&mut sim, train, 30.0, &mut sequence);
        assert!(reverse
            .iter()
            .any(|(motion, _)| !gate.before(motion.from) && gate.before(motion.to)));
        for (motion, activation) in reverse {
            assert_eq!(motion.directed_traversal.kind, TraverseKind::Lane(lane));
            assert_eq!(motion.directed_traversal.dir, TraverseDirection::Backward);
            assert!(activation.is_none());
        }
        assert_eq!(p12_rail_manifest(&sim, train).state, ManifestState::Planned);

        sim.world.trains[train].it = route;
        let crossing = p12_step_rail(&mut sim, train, 30.0, &mut sequence);
        let departures: Vec<_> = crossing
            .iter()
            .filter_map(|(motion, activation)| activation.map(|activation| (motion, activation)))
            .collect();
        assert_eq!(departures.len(), 1);
        let (motion, activation) = departures[0];
        assert_eq!(motion.directed_traversal.kind, TraverseKind::Lane(lane));
        assert_eq!(motion.directed_traversal.dir, TraverseDirection::Forward);
        assert!(gate.before(motion.from) && !gate.before(motion.to));
        assert_eq!(activation.call, key);
        assert!(activation.inbound);
        assert_eq!(
            p12_rail_manifest(&sim, train).state,
            ManifestState::EmptyReturn
        );
        let mut resumed = p12_resume_manifest(&sim);
        assert_eq!(
            p12_rail_manifest(&resumed, train).state,
            ManifestState::EmptyReturn
        );
        let continued = p12_step_rail(&mut resumed, train, 30.0, &mut 0);
        assert!(!continued.is_empty() && continued.iter().all(|(_, token)| token.is_none()));
    }

    fn fixture_input(sim: &Simulation, destination: Endpoint, item: ItemID) -> Option<Input> {
        destination_input(
            sim.world(),
            &sim.map(),
            &sim.read::<BuildingInfos>(),
            destination,
            item,
        )
    }

    struct Fixture {
        ctx: TestCtx,
        source: Endpoint,
        destination: Endpoint,
        driver: HumanID,
        truck: VehicleID,
    }

    impl Fixture {
        fn new() -> Self {
            Self::with_companies("coal-mine", "coal-power-plant")
        }

        /// Seats workers by hand: the tests below pin the pre-P10 fleet
        /// mechanics, and a hand-staffed roster is not in the tiered job book,
        /// so the demography is switched off (P10-A).
        fn with_legacy_hiring(mut self) -> Self {
            self.ctx.g.deactivate_households();
            self
        }

        fn with_companies(source: &str, destination: &str) -> Self {
            Self::with_freight(source, destination, true)
        }

        fn with_freight(source: &str, destination: &str, growable_freight: bool) -> Self {
            Self::with_road_loop(source, destination, growable_freight, 500.0)
        }

        fn with_road_loop(
            source: &str,
            destination: &str,
            growable_freight: bool,
            south_y: f32,
        ) -> Self {
            let mut ctx = TestCtx::new_fast();
            ctx.g.write::<CargoBook>().growable_freight = growable_freight;
            let stations: Vec<_> = ctx
                .g
                .map()
                .buildings()
                .iter()
                .filter_map(|(id, b)| {
                    matches!(b.kind, BuildingKind::RailFreightStation(_))
                        .then_some(id)
                })
                .collect();
            for station in stations {
                ctx.remove_fixture_building(station);
            }
            ctx.build_roads(&[
                vec3(100.0, 100.0, 0.0),
                vec3(500.0, 100.0, 0.0),
                vec3(500.0, south_y, 0.0),
                vec3(100.0, south_y, 0.0),
                vec3(100.0, 100.0, 0.0),
            ]);
            let (north, south) = {
                let map = ctx.g.map();
                let road_at = |y| {
                    map.roads()
                        .iter()
                        .find(|(_, road)| {
                            road.points().first().y == y && road.points().last().y == y
                        })
                        .unwrap()
                        .0
                };
                (road_at(100.0), road_at(south_y))
            };
            let mut place = |name, position, road| {
                let proto = GoodsCompanyID::new(name);
                let building = ctx
                    .g
                    .map_mut()
                    .build_special_building(
                        &OBB::new(position, Vec2::X, 20.0, 20.0),
                        BuildingKind::GoodsCompany(proto),
                        BuildingGen::CenteredDoor {
                            vertical_factor: 1.0,
                        },
                        None,
                        Some(road),
                    )
                    .unwrap();
                ctx.g.write::<BuildingInfos>().insert(building);
                let soul = company_soul(&mut ctx.g, building, proto).unwrap();
                Endpoint { soul, building }
            };
            let source = place(source, vec2(250.0, 132.0), north);
            let destination = place(destination, vec2(300.0, south_y - 33.0), south);
            let house = ctx.build_house_near(vec2(100.0, 250.0));
            let driver = spawn_human(&mut ctx.g, house).unwrap();
            let SoulID::GoodsCompany(company) = source.soul else {
                unreachable!()
            };
            crate::tests::staff(&mut ctx.g, company, driver);
            let world = ctx.g.world_mut_unchecked();
            let source_company = &mut world.companies[company];
            let truck = source_company.comp.trucks[0];
            source_company.comp.driver = Some(driver);
            let human = &mut world.humans[driver];
            human.location = Location::Building(source.building);
            let mut work = Work::new(
                source.building,
                WorkKind::Driver {
                    truck,
                    deliver_order: None,
                    load: None,
                },
                0.0,
            );
            work.work_inter = RecTimeInterval::always();
            human.work = Some(work);
            {
                let mut infos = ctx.g.write::<BuildingInfos>();
                infos.get_out(house, SoulID::Human(driver));
                infos.get_in(source.building, SoulID::Human(driver));
            }
            Self {
                ctx,
                source,
                destination,
                driver,
                truck,
            }
        }

        fn coal() -> ItemID {
            ItemID::new("coal")
        }

        fn hand(&self, endpoint: Endpoint) -> i32 {
            self.ctx
                .g
                .read::<Market>()
                .capital(endpoint.soul, Self::coal())
        }

        fn seed(&mut self, source: i32, destination: i32) {
            let mut market = self.ctx.g.write::<Market>();
            market.produce(self.source.soul, Self::coal(), source);
            market.receive_freight(self.destination.soul, Self::coal(), destination as u32);
        }

        fn at_tick(&mut self, tick: u64) {
            *self.ctx.g.write::<GameTime>() = GameTime::new(Tick(INITIAL_TICK + tick));
        }

        fn update(&mut self, tick: u64) {
            self.at_tick(tick);
            let (world, resources) = self.ctx.g.world_res();
            cargo_update(world, resources);
        }

        fn token(&self) -> LoadId {
            let book = self.ctx.g.read::<CargoBook>();
            *book.loads.keys().next().unwrap()
        }

        fn manifest_units(&self) -> u32 {
            self.ctx
                .g
                .read::<CargoBook>()
                .manifest_for(self.truck)
                .map_or(0, |load| load.items.iter().map(|line| line.units).sum())
        }

        fn reserved(&self) -> u32 {
            self.ctx
                .g
                .read::<CargoBook>()
                .stock_for(self.source.building)
                .get(&Self::coal())
                .map_or(0, |stock| stock.reserved)
        }
    }

    fn park_load_at(f: &mut Fixture, driver: HumanID, truck: VehicleID, site: BuildingID) {
        let (spot, transform) = {
            let map = f.ctx.g.map();
            let door = map.get(site).unwrap().door_pos;
            let mut parking = f.ctx.g.write::<ParkingManagement>();
            let spot = parking
                .reserve_freight_curb(
                    &map,
                    site,
                    door,
                    None,
                    crate::map_dynamic::FreightParking::PriorityReturn,
                )
                .unwrap();
            let transform = spot.get(&map.parking).unwrap().trans;
            (spot, transform)
        };
        let actor = &mut f.ctx.g.world_mut_unchecked().vehicles[truck];
        actor.trans = transform;
        let old = std::mem::replace(&mut actor.vehicle.state, VehicleState::Parked(spot));
        if let VehicleState::Parked(old) = old {
            f.ctx.g.write::<ParkingManagement>().free(old);
        }
        let world = f.ctx.g.world_mut_unchecked();
        world.edit_human(driver, |human| {
            human.location = Location::Vehicle(truck);
            human.router.use_vehicle(Some(truck));
            human.router.set_test_route(
                Destination::Building(site),
                vec![RoutingStep::Park(truck, None)],
            );
        });
        let (world, resources) = f.ctx.g.world_res();
        crate::map_dynamic::routing_update_system(world, resources);
        f.ctx.g.world_mut_unchecked().edit_human(driver, |human| {
            human.location = Location::Building(site);
        });
    }

    fn p10_retirement_driver_fixture() -> Fixture {
        use crate::souls::demography::{Demography, EduLevel, EventId, LifeEvent, LIFE_YEAR_DAYS};

        let f = Fixture::new();
        {
            // The driver already has the life record a new game gave them. Age them
            // to retirement and move their retirement event to the first slice.
            let mut demo = f.ctx.g.write::<Demography>();
            let demo = &mut *demo;
            let life = demo.lives.get_mut(&f.driver).unwrap();
            if let Some(old) = life.retire_event.take() {
                demo.due.remove(&old);
            }
            if let Some(old) = life.senior_event.take() {
                demo.due.remove(&old);
            }
            let event = (0, EventId(demo.next_event));
            demo.next_event += 1;
            demo.due.insert(event, LifeEvent::Retire(f.driver));
            life.born_life_day = -65 * i64::from(LIFE_YEAR_DAYS);
            life.edu = EduLevel::None;
            life.flags = 0;
            life.retire_event = Some(event);
        }
        crate::economy::labor::withdraw_application(&f.ctx.g.resources, f.driver);
        crate::economy::jobtiers::migrate_filled_jobs(&f.ctx.g);
        f
    }

    #[test]
    fn p10_retirement_pending_driver_keeps_deadline_across_reload_and_cancels_cargo() {
        use crate::economy::jobtiers::JobTiers;
        use crate::souls::demography::{
            demography_update, Demography, RETIRED, RETIRE_GRACE_SLICES, RETIRE_PENDING,
            TICKS_PER_SLICE,
        };
        use crate::utils::scheduler::drain_commands;
        use common::saveload::SnapshotRevision;

        let mut f = p10_retirement_driver_fixture();
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert!(f.manifest_units() > 0);
        f.at_tick(FREIGHT_MATCH_INTERVAL.next_multiple_of(10));
        demography_update(&mut f.ctx.g);
        let deadline = f.ctx.g.read::<Demography>().retiring[&f.driver];
        assert_eq!(deadline, RETIRE_GRACE_SLICES);
        assert_eq!(
            f.ctx.g.read::<Demography>().lives[&f.driver].flags,
            RETIRE_PENDING
        );
        assert!(f.manifest_units() > 0);

        let snapshot = f
            .ctx
            .g
            .encode_slot(SnapshotRevision::new(1))
            .unwrap()
            .into_snapshot_bytes();
        let mut resumed =
            Simulation::load_compressed_snapshot(&snapshot, crate::MAX_SNAPSHOT_BYTES).unwrap();
        assert_eq!(resumed.read::<Demography>().retiring[&f.driver], deadline);
        let company = CompanyID::try_from(f.source.soul).unwrap();
        for sim in [&mut f.ctx.g, &mut resumed] {
            for slice in 1..deadline {
                sim.write::<GameTime>().tick = Tick(INITIAL_TICK + slice * TICKS_PER_SLICE);
                demography_update(sim);
                assert_eq!(sim.read::<Demography>().retiring[&f.driver], deadline);
            }
            sim.write::<GameTime>().tick = Tick(INITIAL_TICK + deadline * TICKS_PER_SLICE);
            demography_update(sim);
            drain_commands(sim);
            assert_eq!(sim.read::<Demography>().lives[&f.driver].flags, RETIRED);
            assert!(!sim.read::<Demography>().retiring.contains_key(&f.driver));
            assert!(sim.get(f.driver).unwrap().work.is_none());
            assert!(sim.world.companies[company].comp.driver.is_none());
            assert!(sim.world.companies[company].workers.0.is_empty());
            assert!(!sim.read::<JobTiers>().assign.contains_key(&f.driver));
            assert!(sim.read::<CargoBook>().manifest_for(f.truck).is_none());
            assert_eq!(
                sim.read::<Market>().capital(f.source.soul, Fixture::coal()),
                16
            );
        }
        assert_eq!(resumed.hashes(), f.ctx.g.hashes());
    }

    #[test]
    fn p10_retirement_pending_driver_cannot_take_a_second_cargo_dispatch() {
        use crate::souls::demography::{demography_update, Demography, RETIRED, TICKS_PER_SLICE};

        let mut f = p10_retirement_driver_fixture();
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        let (driver, truck, destination) = (f.driver, f.truck, f.destination.building);
        f.at_tick(FREIGHT_MATCH_INTERVAL.next_multiple_of(10));
        demography_update(&mut f.ctx.g);
        f.at_tick(FREIGHT_MATCH_INTERVAL + 1);
        unload_fixture(&mut f, driver, truck, destination);
        let mut market = f.ctx.g.write::<Market>();
        market.produce(f.source.soul, Fixture::coal(), 16);
        market.produce(f.destination.soul, Fixture::coal(), -16);
        drop(market);

        f.update(2 * FREIGHT_MATCH_INTERVAL);

        assert_eq!(
            f.manifest_units(),
            0,
            "a retiring driver cannot load fresh cargo"
        );
        f.at_tick(TICKS_PER_SLICE);
        demography_update(&mut f.ctx.g);
        assert_eq!(f.ctx.g.read::<Demography>().lives[&f.driver].flags, RETIRED);
    }

    #[test]
    fn p10_retirement_cargo_heavy_death_batch_scans_cargo_once() {
        use crate::map_dynamic::{Destination, RoutingStep};
        use crate::souls::demography::{demography_update, Demography};
        use crate::souls::lifecycle::DEPARTURE_ROUTE_CHECKS;

        let mut f = p10_retirement_driver_fixture();
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert!(f.manifest_units() > 0);
        let away = f.ctx.g.map().get(f.destination.building).unwrap().door_pos;
        f.ctx.g.world.vehicles.get_mut(f.truck).unwrap().trans.pos = away;
        let mut book = f.ctx.g.write::<CargoBook>();
        let shipment = ShipmentId(book.next_token());
        book.shipments.insert(
            shipment,
            Shipment {
                source: f.source,
                destination: f.destination,
                quantity: ItemQuantity {
                    item: Fixture::coal(),
                    units: 3,
                },
                reserved_at: FREIGHT_MATCH_INTERVAL,
            },
        );
        drop(book);
        let mine = GoodsCompanyID::new("coal-mine").prototype();
        let other_sources = [
            place_warehouse(&mut f, mine, vec2(165.0, 445.0)),
            place_warehouse(&mut f, mine, vec2(385.0, 445.0)),
        ];
        let [(other_driver, other_truck), (survivor, surviving_truck)] =
            other_sources.map(|source| {
                let (driver, truck) = warehouse_driver(&mut f, source);
                let company = CompanyID::try_from(source.soul).unwrap();
                f.ctx.g.world.companies[company].comp.driver = Some(driver);
                crate::economy::labor::withdraw_application(&f.ctx.g.resources, driver);
                (driver, truck)
            });
        crate::economy::jobtiers::migrate_filled_jobs(&f.ctx.g);
        let (world, resources) = f.ctx.g.world_res();
        let mut book = resources.write::<CargoBook>();
        for (source, driver, vehicle) in [
            (other_sources[0], other_driver, other_truck),
            (other_sources[1], survivor, surviving_truck),
        ] {
            let load = LoadId(book.next_token());
            book.loads.insert(
                load,
                TruckLoad {
                    vehicle,
                    items: vec![ItemQuantity {
                        item: Fixture::coal(),
                        units: 7,
                    }],
                    source,
                    destination: f.destination,
                    driver,
                    departed_at: FREIGHT_MATCH_INTERVAL,
                    due_at: FREIGHT_MATCH_INTERVAL * 2,
                    used_truck: true,
                    routing_error_since: None,
                    parking: LoadParking::default(),
                    accepted_departure: false,
                },
            );
            world.humans[driver].work.as_mut().unwrap().kind = WorkKind::Driver {
                truck: vehicle,
                load: Some(load),
                deliver_order: Some(f.destination.building),
            };
        }
        let surviving_shipment = ShipmentId(book.next_token());
        book.shipments.insert(
            surviving_shipment,
            Shipment {
                source: other_sources[1],
                destination: f.destination,
                quantity: ItemQuantity {
                    item: Fixture::coal(),
                    units: 2,
                },
                reserved_at: FREIGHT_MATCH_INTERVAL,
            },
        );
        drop(book);
        let away_from_other_depot = f.ctx.g.map().get(f.source.building).unwrap().door_pos;
        f.ctx.g.world.vehicles[other_truck].trans.pos = away_from_other_depot;
        let home = f.ctx.build_house_near(vec2(220.0, 130.0));
        let resident = spawn_human(&mut f.ctx.g, home).unwrap();
        let walkers: Vec<_> = [f.truck, other_truck, surviving_truck]
            .into_iter()
            .map(|truck| {
                let home = f.ctx.build_house_near(vec2(260.0, 130.0));
                let id = spawn_human(&mut f.ctx.g, home).unwrap();
                f.ctx.g.world.edit_human(id, |human| {
                    human.router.set_test_route(
                        Destination::Building(f.destination.building),
                        vec![RoutingStep::WalkTo(away), RoutingStep::GetInVehicle(truck)],
                    );
                });
                id
            })
            .collect();
        f.at_tick(FREIGHT_MATCH_INTERVAL.next_multiple_of(10));
        f.ctx
            .g
            .write::<Demography>()
            .departures
            .extend([f.driver, other_driver, resident]);
        REMOVAL_PASSES.set(0);
        DEPARTURE_ROUTE_CHECKS.set(0);

        demography_update(&mut f.ctx.g);

        assert!([f.driver, other_driver, resident]
            .into_iter()
            .all(|id| f.ctx.g.get(id).is_none()));
        assert_eq!(f.hand(f.source), 19);
        assert_eq!(f.hand(other_sources[0]), 7);
        let book = f.ctx.g.read::<CargoBook>();
        assert_eq!(
            book.shipments.keys().copied().collect::<Vec<_>>(),
            [surviving_shipment]
        );
        assert_eq!(book.loads.len(), 1);
        assert_eq!(book.manifest_for(surviving_truck).unwrap().driver, survivor);
        drop(book);
        let tiers = f.ctx.g.read::<crate::economy::jobtiers::JobTiers>();
        for (driver, truck, source) in [
            (f.driver, f.truck, f.source),
            (other_driver, other_truck, other_sources[0]),
        ] {
            let company = CompanyID::try_from(source.soul).unwrap();
            assert!(f.ctx.g.get(truck).is_none());
            assert_eq!(f.ctx.g.world.companies[company].comp.trucks.len(), 1);
            assert!(f.ctx.g.world.companies[company].workers.0.is_empty());
            assert!(!tiers.assign.contains_key(&driver));
        }
        assert!(f.ctx.g.get(surviving_truck).is_some());
        assert_eq!(REMOVAL_PASSES.get(), 1);
        assert!(walkers[..2].iter().all(|&id| f
            .ctx
            .g
            .get(id)
            .unwrap()
            .router
            .cur_step()
            .is_none()));
        assert!(f.ctx.g.get(walkers[2]).unwrap().router.cur_step().is_some());
        assert_eq!(DEPARTURE_ROUTE_CHECKS.get(), 2);
    }

    #[test]
    fn p10_retirement_non_driver_death_skips_cargo_scan() {
        use crate::souls::demography::{demography_update, Demography};

        let mut f = p10_retirement_driver_fixture();
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        let before = f.manifest_units();
        assert!(before > 0);
        let home = f.ctx.build_house_near(vec2(220.0, 130.0));
        let resident = spawn_human(&mut f.ctx.g, home).unwrap();
        f.at_tick(FREIGHT_MATCH_INTERVAL.next_multiple_of(10));
        f.ctx.g.write::<Demography>().departures.insert(resident);
        REMOVAL_PASSES.set(0);

        demography_update(&mut f.ctx.g);

        assert!(f.ctx.g.get(resident).is_none());
        assert_eq!(f.manifest_units(), before);
        assert_eq!(REMOVAL_PASSES.get(), 0);
    }

    fn warehouse(f: &mut Fixture, name: &str) -> Endpoint {
        let x = if name == "small-depot" { 205.0 } else { 180.0 };
        let proto = GoodsCompanyID::new(name);
        let spec = prototypes::try_prototype(proto).expect("built-in warehouse prototype");
        place_warehouse(f, spec, vec2(x, 450.0))
    }

    fn place_warehouse(f: &mut Fixture, spec: &GoodsCompanyPrototype, center: Vec2) -> Endpoint {
        let road = f.ctx.g.map().buildings()[f.destination.building].connected_road;
        place_warehouse_on(f, spec, center, road)
    }

    fn place_warehouse_on(
        f: &mut Fixture,
        spec: &GoodsCompanyPrototype,
        center: Vec2,
        road: Option<crate::map::RoadID>,
    ) -> Endpoint {
        let proto = spec.id;
        let building = f
            .ctx
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(center, Vec2::X, spec.size.w, spec.size.h),
                BuildingKind::GoodsCompany(proto),
                spec.bgen,
                None,
                road,
            )
            .unwrap();
        f.ctx.g.write::<BuildingInfos>().insert(building);
        let soul = company_soul(&mut f.ctx.g, building, proto).unwrap();
        Endpoint { soul, building }
    }

    fn warehouse_driver(f: &mut Fixture, endpoint: Endpoint) -> (HumanID, VehicleID) {
        let house = f.ctx.build_house_near(vec2(100.0, 380.0));
        let driver = spawn_human(&mut f.ctx.g, house).unwrap();
        let SoulID::GoodsCompany(company) = endpoint.soul else {
            unreachable!()
        };
        let truck = {
            let company = &f.ctx.g.world.companies[company];
            company.comp.trucks[company.workers.0.len()]
        };
        crate::tests::staff(&mut f.ctx.g, company, driver);
        let world = f.ctx.g.world_mut_unchecked();
        let human = &mut world.humans[driver];
        human.location = Location::Building(endpoint.building);
        let mut work = Work::new(
            endpoint.building,
            WorkKind::Driver {
                truck,
                deliver_order: None,
                load: None,
            },
            0.0,
        );
        work.work_inter = RecTimeInterval::always();
        human.work = Some(work);
        (driver, truck)
    }

    fn unload_fixture(f: &mut Fixture, driver: HumanID, truck: VehicleID, at: BuildingID) {
        let token = {
            let mut book = f.ctx.g.write::<CargoBook>();
            let (&token, load) = book
                .loads
                .iter_mut()
                .find(|(_, load)| load.vehicle == truck)
                .unwrap();
            load.used_truck = true;
            token
        };
        let human = &mut f.ctx.g.world_mut_unchecked().humans[driver];
        let Location::Building(origin) = human.location else {
            unreachable!()
        };
        human.location = Location::Building(at);
        human.router.use_vehicle(Some(truck));
        park_load_at(f, driver, truck, at);
        assert!(complete_delivery(&mut f.ctx.g, token, driver, truck, at).is_ok());
        assert!(complete_delivery(&mut f.ctx.g, token, driver, truck, at).is_err());
        f.ctx.g.world_mut_unchecked().humans[driver].location = Location::Building(origin);
    }

    #[test]
    fn e2b_both_warehouses_fill_to_high_and_drain_for_local_shortage() {
        for (name, capacity, fleet) in [("small-depot", 64, 2), ("large-warehouse", 256, 4)] {
            warehouse_fills_and_drains(name, capacity, fleet, None);
        }
    }

    #[test]
    fn p8_depot_new_watermarks_change_stock_and_keep_verified_deliveries() {
        warehouse_fills_and_drains(
            "small-depot",
            64,
            2,
            Some(DepotRestock { low: 8, high: 32 }),
        );
    }

    fn warehouse_fills_and_drains(
        name: &str,
        capacity: u32,
        fleet: u32,
        setting: Option<DepotRestock>,
    ) {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, name);
        let proto = GoodsCompanyID::new(name).prototype();
        let spec = proto.storage.as_ref().unwrap();
        assert_eq!((spec.capacity_units, proto.n_trucks), (capacity, fleet));
        let high = if let Some(limits) = setting {
            f.ctx.apply(&[WorldCommand::SetWarehouseRestock {
                depot,
                expected_revision: 0,
                limits,
            }]);
            limits.high
        } else {
            spec.high_water_units
        };
        let (driver, truck) = warehouse_driver(&mut f, depot);
        let input = fixture_input(&f.ctx.g, f.destination, Fixture::coal()).unwrap();
        let policy =
            DispatchPolicy::for_prototype(GoodsCompanyID::new("coal-mine").prototype()).unwrap();
        f.seed(1000, input.target(policy) as i32);
        for step in 1..=high.div_ceil(16) + 1 {
            f.update(u64::from(step) * FREIGHT_MATCH_INTERVAL);
            let incoming = f
                .ctx
                .g
                .read::<CargoBook>()
                .stock_for(depot.building)
                .get(&Fixture::coal())
                .map_or(0, |stock| stock.incoming);
            // Warehouse stock is surplus, which has one departure of its own per driver.
            let staged = ((SURPLUS_DEPARTURES_PER_DRIVER + step - 1) * policy.capacity).min(high);
            assert_eq!(f.hand(depot) as u32 + incoming, staged);
            if f.manifest_units() > 0 {
                let (driver, truck) = (f.driver, f.truck);
                unload_fixture(&mut f, driver, truck, depot.building);
            }
        }
        assert_eq!(f.hand(depot), high as i32);
        let destination_stock = f.hand(f.destination);
        let source_stock = f.hand(f.source);
        {
            let mut market = f.ctx.g.write::<Market>();
            market.produce(f.destination.soul, Fixture::coal(), -destination_stock);
            market.produce(f.source.soul, Fixture::coal(), -source_stock);
        }
        f.update(100 * FREIGHT_MATCH_INTERVAL);
        let at = f.destination.building;
        unload_fixture(&mut f, driver, truck, at);
        assert_eq!(f.hand(f.destination), 16);
        assert!(f.hand(depot) < high as i32);

        let mut direct = Fixture::new();
        direct.seed(16, 0);
        direct.update(FREIGHT_MATCH_INTERVAL);
        let (driver, truck, at) = (direct.driver, direct.truck, direct.destination.building);
        unload_fixture(&mut direct, driver, truck, at);
        assert_eq!(direct.hand(direct.destination), f.hand(f.destination));
    }

    #[test]
    fn e2b_surplus_loads_respect_policy_and_demolition() {
        for name in ["small-depot", "large-warehouse"] {
            let mut f = Fixture::new();
            let depot = warehouse(&mut f, name);
            let spec = GoodsCompanyID::new(name)
                .prototype()
                .storage
                .as_ref()
                .unwrap();
            let (driver, truck) = warehouse_driver(&mut f, depot);
            let terminal = station(&mut f, true);
            let SoulID::FreightStation(station) = terminal.soul else {
                unreachable!()
            };
            f.ctx.remove_fixture_building(f.destination.building);
            f.ctx.g.write::<Market>().produce(
                depot.soul,
                Fixture::coal(),
                spec.high_water_units as i32 + 16,
            );
            f.ctx.apply(&[WorldCommand::SetWarehousePolicy {
                building: depot.building,
                policy: WarehousePolicy::ExportSurplus,
            }]);
            f.update(FREIGHT_MATCH_INTERVAL);
            assert!(f.ctx.g.read::<CargoBook>().manifest_for(truck).is_some());
            f.ctx.apply(&[WorldCommand::SetWarehousePolicy {
                building: depot.building,
                policy: WarehousePolicy::ReserveLocally,
            }]);
            assert!(f.ctx.g.read::<CargoBook>().manifest_for(truck).is_none());
            assert_eq!(f.hand(depot), spec.high_water_units as i32 + 16);
            assert_eq!(f.ctx.g.get(station).unwrap().f.waiting_cargo, 0);
            f.update(2 * FREIGHT_MATCH_INTERVAL);
            assert!(f.ctx.g.read::<CargoBook>().manifest_for(truck).is_none());
            f.ctx.apply(&[WorldCommand::SetWarehousePolicy {
                building: depot.building,
                policy: WarehousePolicy::ExportSurplus,
            }]);
            f.update(3 * FREIGHT_MATCH_INTERVAL);
            unload_fixture(&mut f, driver, truck, terminal.building);
            assert_eq!(f.ctx.g.get(station).unwrap().f.waiting_cargo, 16);
            assert_eq!(f.hand(depot), spec.high_water_units as i32);
            f.ctx
                .g
                .write::<Market>()
                .produce(depot.soul, Fixture::coal(), 16);
            f.update(4 * FREIGHT_MATCH_INTERVAL);
            assert!(f.ctx.g.read::<CargoBook>().manifest_for(truck).is_some());
            f.ctx.remove_fixture_building(depot.building);
            f.ctx.tick_fast();
            assert!(f.ctx.g.get(truck).is_none());
            assert!(f.ctx.g.read::<CargoBook>().manifest_for(truck).is_none());
            assert_eq!(f.ctx.g.get(station).unwrap().f.waiting_cargo, 16);
            assert_eq!(
                f.ctx.g.read::<Market>().seller_losses()[&Fixture::coal()],
                u64::from(spec.high_water_units + 16)
            );
        }
    }

    #[test]
    fn e2b_surplus_respects_capacity_and_inbound_demolition_refunds() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        warehouse_driver(&mut f, depot);
        station(&mut f, true);
        let capacity = 64;
        let policy =
            DispatchPolicy::for_prototype(GoodsCompanyID::new("coal-mine").prototype()).unwrap();
        let input = fixture_input(&f.ctx.g, f.destination, Fixture::coal()).unwrap();
        f.seed(100, input.target(policy) as i32);
        f.ctx
            .g
            .write::<Market>()
            .produce(depot.soul, Fixture::coal(), 48);
        f.ctx.apply(&[WorldCommand::SetWarehousePolicy {
            building: depot.building,
            policy: WarehousePolicy::ExportSurplus,
        }]);
        for step in 1..=2 {
            f.update(step * FREIGHT_MATCH_INTERVAL);
            let book = f.ctx.g.read::<CargoBook>();
            let incoming = book.stock_for(depot.building)[&Fixture::coal()].incoming;
            assert_eq!(f.hand(depot) as u32 + incoming, capacity);
            assert_eq!(
                book.manifest_for(f.truck).unwrap().destination(),
                depot.building
            );
            assert!(book.outgoing_loads(depot.building).next().is_none());
        }
        let before = f.hand(f.source);
        f.ctx.remove_fixture_building(depot.building);
        assert_eq!(f.hand(f.source), before + 16);
        assert!(f
            .ctx
            .g
            .read::<CargoBook>()
            .stock_for(depot.building)
            .is_empty());
        assert!(f.ctx.g.read::<CargoBook>().manifest_for(f.truck).is_none());
        f.ctx.tick_fast();
        assert!(f.ctx.g.get(f.truck).is_some());
        assert_eq!(f.hand(f.source), before + 16);
    }

    #[test]
    fn e2b_warehouse_destinations_do_not_trade_with_each_other() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        let warehouse = place_warehouse(
            &mut f,
            GoodsCompanyID::new("large-warehouse").prototype(),
            vec2(410.0, 450.0),
        );
        warehouse_driver(&mut f, depot);
        let (driver, truck) = warehouse_driver(&mut f, warehouse);
        f.ctx
            .g
            .write::<Market>()
            .produce(warehouse.soul, Fixture::coal(), 224);
        f.update(FREIGHT_MATCH_INTERVAL);
        let (source, destination) = {
            let book = f.ctx.g.read::<CargoBook>();
            assert!(book.stock_for(depot.building).is_empty());
            let load = book.manifest_for(truck).unwrap();
            (load.source(), load.destination())
        };
        assert_eq!(
            (source, destination),
            (warehouse.building, f.destination.building)
        );
        let before = f.hand(warehouse);
        f.ctx.remove_fixture_building(destination);
        assert_eq!(f.hand(warehouse), 224);
        assert!(before < 224);
        assert!(f
            .ctx
            .g
            .read::<CargoBook>()
            .stock_for(destination)
            .is_empty());
        assert!(f.ctx.g.read::<CargoBook>().manifest_for(truck).is_none());
        assert!(f.ctx.g.get(driver).is_some());
    }

    #[test]
    fn e2b_industrial_firm_dispatches_goods_and_its_truck_is_removed_on_decline() {
        let mut f = Fixture::with_freight("industrial-l1", "commercial-l1", true);
        let item = ItemID::new("goods");
        let mut market = f.ctx.g.write::<Market>();
        market.produce(f.source.soul, item, 16);
        drop(market);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(f.manifest_units(), 16);
        let (driver, truck, at) = (f.driver, f.truck, f.destination.building);
        unload_fixture(&mut f, driver, truck, at);
        assert_eq!(
            f.ctx.g.read::<Market>().capital(f.destination.soul, item),
            16
        );
        f.ctx.remove_fixture_building(f.source.building);
        f.ctx.tick_fast();
        assert!(f.ctx.g.get(truck).is_none());
    }

    #[test]
    fn e2b_guided_warehouses_unlock_independently_and_policy_validates() {
        use crate::economy::progression::{ProgressionMode, ProgressionState};
        use crate::world_command::{CommandOutcomes, Rejection};

        let mut f = Fixture::new();
        f.ctx.g.write::<ProgressionState>().mode = ProgressionMode::Guided;
        for (name, milestone) in [("small-depot", 2), ("large-warehouse", 3)] {
            let proto = prototypes::try_prototype(GoodsCompanyID::new(name))
                .expect("built-in warehouse prototype");
            let road = f.ctx.g.map().buildings()[f.destination.building].connected_road;
            let x = if milestone == 2 { 165.0 } else { 400.0 };
            let command = WorldCommand::MapBuildSpecialBuilding {
                pos: OBB::new(vec2(x, 447.0), Vec2::X, proto.size.w, proto.size.h),
                kind: BuildingKind::GoodsCompany(proto.id),
                gen: proto.bgen,
                zone: None,
                connected_road: road,
            };
            f.ctx.g.write::<ProgressionState>().highest_milestone = milestone - 1;
            f.ctx.apply(&[command.clone()]);
            assert_eq!(
                f.ctx.g.read::<CommandOutcomes>().last,
                [("MapBuildSpecialBuilding", Rejection::Locked { milestone })]
            );
            f.ctx.g.write::<ProgressionState>().highest_milestone = milestone;
            f.ctx.apply(&[command]);
            assert!(f.ctx.g.read::<CommandOutcomes>().last.is_empty());
        }
        f.ctx.apply(&[WorldCommand::SetWarehousePolicy {
            building: f.destination.building,
            policy: WarehousePolicy::ReserveLocally,
        }]);
        assert_eq!(
            f.ctx.g.read::<CommandOutcomes>().last,
            [("SetWarehousePolicy", Rejection::InvalidWarehouse)]
        );
    }

    #[test]
    fn e2a_full_load_conserves_stock_and_unloads_once_after_a_real_drive() {
        let mut fixture = Fixture::new();
        let capacity = mine_policy().capacity;
        fixture.seed(capacity as i32 + 9, 1);
        fixture.update(FREIGHT_MATCH_INTERVAL);
        let load = fixture.token();
        let (driver, truck, destination) =
            (fixture.driver, fixture.truck, fixture.destination.building);
        assert_eq!(fixture.manifest_units(), capacity);
        assert_eq!(fixture.reserved(), 9);
        assert_eq!(fixture.hand(fixture.source), 0);
        assert_eq!(fixture.hand(fixture.destination), 1);
        assert_eq!(
            fixture.ctx.g.read::<CargoBook>().stock_for(destination)[&Fixture::coal()].incoming,
            capacity + 9
        );
        assert!(complete_delivery(&mut fixture.ctx.g, load, driver, truck, destination).is_err());

        for _ in 0..5_000 {
            fixture.ctx.tick_fast();
            if fixture
                .ctx
                .g
                .read::<CargoBook>()
                .loads
                .get(&load)
                .is_some_and(|load| load.used_truck)
            {
                break;
            }
        }
        let mut resumed: Simulation =
            Bincode::decode(&Bincode::encode(&fixture.ctx.g).unwrap()).unwrap();
        assert!(resumed.read::<CargoBook>().loads[&load].used_truck);
        assert_eq!(fixture.ctx.g.hashes(), resumed.hashes());
        let mut schedule = Simulation::schedule();
        for _ in 0..10_000 {
            fixture.ctx.tick_fast();
            resumed.tick(&mut schedule, &[]);
            if !fixture.ctx.g.read::<CargoBook>().loads.contains_key(&load) {
                break;
            }
        }
        assert_eq!(fixture.hand(fixture.destination), capacity as i32 + 1);
        assert_eq!(fixture.manifest_units(), 0);
        assert_eq!(fixture.reserved(), 9);
        assert_eq!(fixture.ctx.g.hashes(), resumed.hashes());
        assert!(complete_delivery(&mut fixture.ctx.g, load, driver, truck, destination).is_err());
        let metrics = fixture.ctx.g.read::<DailyEconomyMetrics>();
        assert_eq!(metrics.days[&0].loads, Some(1));
        assert_eq!(metrics.days[&0].load_units, Some(u64::from(capacity)));
        assert_eq!(metrics.days[&0].late_loads, Some(0));
    }

    #[test]
    fn zones2_road_deadline_counts_follow_the_due_day_across_settlement() {
        for late in [false, true] {
            let mut f = Fixture::new();
            f.seed(16, 1);
            f.update(FREIGHT_MATCH_INTERVAL);
            let due = f.ctx.g.read::<CargoBook>().loads[&f.token()].due_at;
            let close = due + 1;
            f.ctx.g.write::<CargoBook>().observe_road_deadlines(due..close);
            let expected = RoadDeadlineCounts {
                due: 1,
                on_time: u64::from(!late),
            };
            f.at_tick(if late { close } else { due - 1 });
            if late {
                assert_eq!(f.ctx.g.read::<CargoBook>().road_deadline_counts(), expected);
                f.at_tick(close + 1);
            }
            let (driver, truck, destination) = (f.driver, f.truck, f.destination.building);
            unload_fixture(&mut f, driver, truck, destination);
            assert_eq!(f.manifest_units(), 0);
            assert_eq!(f.ctx.g.read::<CargoBook>().road_deadline_counts(), expected);
        }
    }

    #[test]
    fn e2a_destination_reorder_and_aged_partial_dispatch_are_bounded() {
        let mut f = Fixture::new();
        let input = fixture_input(&f.ctx.g, f.destination, Fixture::coal()).unwrap();
        let policy =
            DispatchPolicy::for_prototype(GoodsCompanyID::new("coal-mine").prototype()).unwrap();
        f.seed(5, (input.target(policy) - policy.minimum) as i32);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(
            (f.manifest_units(), f.reserved(), f.hand(f.source)),
            (0, 5, 0)
        );
        // An independent delivery uses up the unloading headroom.
        f.seed(0, (policy.capacity + policy.minimum - 5) as i32);
        f.update(2 * FREIGHT_MATCH_INTERVAL);
        assert_eq!(
            (f.manifest_units(), f.reserved(), f.hand(f.source)),
            (5, 0, 0)
        );

        let mut f = Fixture::new();
        f.seed(7, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!((f.manifest_units(), f.reserved()), (0, 7));
        f.update(FREIGHT_MATCH_INTERVAL + policy.max_wait);
        assert_eq!((f.manifest_units(), f.reserved()), (7, 0));

        let mut f = Fixture::new();
        f.seed(3, 0);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(
            (f.manifest_units(), f.reserved(), f.hand(f.destination)),
            (3, 0, 0)
        );
    }

    #[test]
    fn e2a_cancel_on_demolition_before_and_after_dispatch() {
        for count in [5, 16] {
            let mut f = Fixture::new();
            f.seed(count, 1);
            f.update(FREIGHT_MATCH_INTERVAL);
            f.ctx.remove_fixture_building(f.destination.building);
            assert_eq!(
                (f.manifest_units(), f.reserved(), f.hand(f.source)),
                (0, 0, count)
            );
            f.ctx.tick_fast();
            assert_eq!(f.hand(f.source), count);
        }

        let mut f = Fixture::new();
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        f.ctx.remove_fixture_building(f.source.building);
        f.ctx.tick_fast();
        assert_eq!(f.hand(f.destination), 1);
        assert_eq!(
            f.ctx.g.read::<Market>().seller_losses()[&Fixture::coal()],
            16
        );
    }

    #[test]
    fn e2a_truck_destruction_driver_reassignment_road_removal_and_expiry_release() {
        for reason in ["truck", "driver", "road", "expiry"] {
            let mut f = Fixture::new();
            f.seed(16, 1);
            f.update(FREIGHT_MATCH_INTERVAL);
            assert_eq!(f.manifest_units(), 16);
            match reason {
                "truck" => {
                    f.ctx.g.read::<ParCommandBuffer<VehicleEnt>>().kill(f.truck);
                    f.ctx.tick_fast();
                }
                "driver" => {
                    f.ctx.g.world_mut_unchecked().humans[f.driver]
                        .work
                        .as_mut()
                        .unwrap()
                        .kind = WorkKind::Worker;
                    f.update(FREIGHT_MATCH_INTERVAL + 1);
                }
                "road" => {
                    let road = f.ctx.g.map().buildings()[f.destination.building]
                        .connected_road
                        .unwrap();
                    f.ctx.apply(&[WorldCommand::MapRemoveRoad(road)]);
                    f.update(FREIGHT_MATCH_INTERVAL + 1);
                }
                "expiry" => f.update(FREIGHT_MATCH_INTERVAL + DELIVERY_EXPIRY),
                _ => unreachable!(),
            }
            assert_eq!(
                (
                    f.manifest_units(),
                    f.reserved(),
                    f.hand(f.source),
                    f.hand(f.destination)
                ),
                (0, 0, 16, 1),
                "{reason}"
            );
            f.update(FREIGHT_MATCH_INTERVAL + DELIVERY_EXPIRY + 2);
            assert_eq!(f.hand(f.source), 16, "{reason}");
        }
    }

    fn station(f: &mut Fixture, connected: bool) -> Endpoint {
        let road = road_along(f, None, Some(500.0));
        station_at(f, vec2(370.0, 467.0), Some(road).filter(|_| connected))
    }

    fn station_at(f: &mut Fixture, position: Vec2, road: Option<crate::map::RoadID>) -> Endpoint {
        let proto = prototypes::FreightStationPrototypeID::new("freight-station");
        let building = f
            .ctx
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(position, Vec2::X, 12.0, 12.0),
                BuildingKind::RailFreightStation(proto),
                BuildingGen::CenteredDoor {
                    vertical_factor: 1.0,
                },
                None,
                road,
            )
            .unwrap();
        f.ctx.g.write::<BuildingInfos>().insert(building);
        let id = crate::souls::freight_station::freight_station_soul(&mut f.ctx.g, building, proto)
            .unwrap();
        Endpoint {
            soul: SoulID::FreightStation(id),
            building,
        }
    }

    #[test]
    fn e2a_startup_exports_when_mine_has_no_truck_or_road_route() {
        for no_truck in [false, true] {
            let mut f = Fixture::new();
            let terminal = station(&mut f, false);
            let SoulID::FreightStation(station) = terminal.soul else {
                unreachable!()
            };
            let road = f.ctx.g.map().buildings()[f.source.building]
                .connected_road
                .unwrap();
            if no_truck {
                f.ctx.g.read::<ParCommandBuffer<VehicleEnt>>().kill(f.truck);
                f.ctx.tick_fast();
            } else {
                f.ctx.apply(&[WorldCommand::MapRemoveRoad(road)]);
            }
            f.seed(16, 0);
            f.at_tick(FREIGHT_MATCH_INTERVAL - 1);
            f.ctx.tick_fast();
            assert_eq!((f.manifest_units(), f.reserved()), (0, 0));
            // The station has no road to the plant, so nothing is imported.
            assert_eq!(f.hand(f.destination), 0);
            let station = &f.ctx.g.get(station).unwrap().f;
            assert_eq!(station.wanted_cargo, 0);
            assert_eq!(station.waiting_cargo, 16);
            assert_eq!(f.hand(f.source), 0);
        }
    }

    #[test]
    fn e2a_station_waits_for_verified_unload_and_cancels_on_removal() {
        for remove in [false, true] {
            let mut f = Fixture::new();
            let terminal = station(&mut f, true);
            f.ctx.remove_fixture_building(f.destination.building);
            let SoulID::FreightStation(station) = terminal.soul else {
                unreachable!()
            };
            f.seed(16, 0);
            let export = |f: &Fixture| f.ctx.g.read::<Budget>().total(BudgetCategory::TradeExport);
            let before = export(&f);
            f.update(FREIGHT_MATCH_INTERVAL);
            let token = f.token();
            assert_eq!(f.manifest_units(), 16);
            assert_eq!(f.ctx.g.get(station).unwrap().f.waiting_cargo, 0);
            assert_eq!(export(&f), before);
            if remove {
                f.ctx.remove_fixture_building(terminal.building);
                assert_eq!(f.manifest_units(), 0);
                assert_eq!(f.hand(f.source), 16);
                assert_eq!(export(&f), before);
            } else {
                let (driver, truck, at) = (f.driver, f.truck, terminal.building);
                f.ctx
                    .g
                    .write::<CargoBook>()
                    .loads
                    .get_mut(&token)
                    .unwrap()
                    .used_truck = true;
                let human = &mut f.ctx.g.world_mut_unchecked().humans[driver];
                human.location = Location::Building(at);
                human.router.use_vehicle(Some(truck));
                assert!(
                    complete_delivery(&mut f.ctx.g, token, driver, VehicleID::default(), at)
                        .is_err()
                );
                f.ctx
                    .g
                    .write::<BuildingInfos>()
                    .set_owner(at, f.destination.soul);
                assert!(complete_delivery(&mut f.ctx.g, token, driver, truck, at).is_err());
                f.ctx
                    .g
                    .write::<BuildingInfos>()
                    .set_owner(at, terminal.soul);
                park_load_at(&mut f, driver, truck, at);
                assert!(complete_delivery(&mut f.ctx.g, token, driver, truck, at).is_ok());
                assert_eq!(f.ctx.g.get(station).unwrap().f.waiting_cargo, 16);
                let expected = f
                    .ctx
                    .g
                    .read::<Market>()
                    .freight_export(f.source.soul, terminal.soul, Fixture::coal(), 16)
                    .money_delta;
                assert_eq!(export(&f) - before, i128::from(expected.0));
                assert!(complete_delivery(&mut f.ctx.g, token, driver, truck, at).is_err());
                assert_eq!(f.ctx.g.get(station).unwrap().f.waiting_cargo, 16);
            }
        }
    }

    /// A terminal whose map record is closed but whose owner and station entity still exist is
    /// not an endpoint, so a stale load is refused at the unload.
    #[test]
    fn p9b_a_closed_terminal_is_no_endpoint_and_refuses_a_stale_unload() {
        let mut f = Fixture::new();
        let terminal = station(&mut f, true);
        f.ctx.remove_fixture_building(f.destination.building);
        let SoulID::FreightStation(station) = terminal.soul else {
            unreachable!()
        };
        f.seed(16, 0);
        f.update(FREIGHT_MATCH_INTERVAL);
        let token = f.token();
        assert_eq!(f.manifest_units(), 16);
        let live = |f: &Fixture| {
            terminal.live(
                f.ctx.g.world(),
                &f.ctx.g.map(),
                &f.ctx.g.read::<BuildingInfos>(),
            )
        };
        assert!(live(&f));
        assert!(f
            .ctx
            .g
            .map_mut()
            .close_building(terminal.building)
            .is_some());
        assert_eq!(
            f.ctx.g.read::<BuildingInfos>().owner(terminal.building),
            Some(terminal.soul),
            "the owner is retained"
        );
        assert!(
            f.ctx.g.get(station).is_some(),
            "the station entity is retained"
        );
        assert!(!live(&f), "a closed terminal passed the endpoint check");
        let (driver, truck, at) = (f.driver, f.truck, terminal.building);
        f.ctx
            .g
            .write::<CargoBook>()
            .loads
            .get_mut(&token)
            .unwrap()
            .used_truck = true;
        let human = &mut f.ctx.g.world_mut_unchecked().humans[driver];
        human.location = Location::Building(at);
        human.router.use_vehicle(Some(truck));
        assert!(
            complete_delivery(&mut f.ctx.g, token, driver, truck, at).is_err(),
            "a closed terminal accepted a delivery"
        );
        assert_eq!(f.ctx.g.get(station).unwrap().f.waiting_cargo, 0);
    }

    /// Cargo that names a closed destination waits for the closure sweep through the normal
    /// schedule, match ticks included, and is released in the sweep's budget. It is never
    /// dispatched, and the demolition of the closed site before the sweep does not panic.
    #[test]
    fn p9b_cargo_at_a_closed_site_waits_for_the_sweep_through_the_normal_schedule() {
        use crate::souls::demolition::{ruin_site, SiteRemnantCause};
        use crate::souls::lifecycle::{ClosureSweeps, SettleBudget};
        let mut f = Fixture::new();
        f.seed(40, 0);
        {
            let (world, resources) = f.ctx.g.world_res();
            let _ = world;
            let mut market = resources.write::<Market>();
            let mut book = resources.write::<CargoBook>();
            for reserved_at in 0..20 {
                book.reserve(
                    &mut market,
                    Shipment {
                        source: f.source,
                        destination: f.destination,
                        quantity: ItemQuantity {
                            item: Fixture::coal(),
                            units: 1,
                        },
                        reserved_at: INITIAL_TICK + reserved_at,
                    },
                );
            }
        }
        let stock_before = f.hand(f.source);
        ruin_site(
            &mut f.ctx.g,
            f.destination.building,
            SiteRemnantCause::Decline,
        )
        .unwrap();
        crate::utils::scheduler::drain_commands(&mut f.ctx.g);
        let count = |f: &Fixture| f.ctx.g.read::<CargoBook>().test_cargo_count();
        assert_eq!(count(&f), 20, "the loss tick released cargo the sweep owns");
        // The site is demolished before the sweep reaches it.
        assert!(f
            .ctx
            .g
            .map_mut()
            .remove_building(f.destination.building)
            .is_some());
        f.ctx.g.write::<ClosureSweeps>().budget = SettleBudget { units: 4, floor: 1 };
        // Run the real schedule across a match tick.
        f.at_tick(FREIGHT_MATCH_INTERVAL - 2);
        let mut last = count(&f);
        let mut ticks = 0;
        while last > 0 {
            f.ctx.tick_fast();
            ticks += 1;
            assert!(ticks < 200, "the sweep never released the cargo");
            let now = count(&f);
            assert!(
                last - now <= 4,
                "{} records were released in one tick against a budget of 4",
                last - now
            );
            assert!(
                f.ctx.g.read::<CargoBook>().loads.is_empty(),
                "closed cargo was dispatched"
            );
            last = now;
        }
        assert!(ticks >= 5, "the release was not staged: {ticks} ticks");
        assert_eq!(
            f.hand(f.source),
            stock_before + 20,
            "released stock goes back to its open source"
        );
    }

    /// A company that closes while its truck is loaded: the truck, the load and the driver are
    /// the sweep's to settle, not a scan's.
    #[test]
    fn p9b_a_closed_company_leaves_its_loaded_truck_to_the_sweep() {
        use crate::souls::demolition::{ruin_site, SiteRemnantCause};
        use crate::souls::lifecycle::{closure_update, ClosureSweeps};
        let mut f = Fixture::new();
        f.seed(16, 16);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(f.manifest_units(), 16, "a live manifest");
        let (truck, building) = (f.truck, f.source.building);
        ruin_site(&mut f.ctx.g, building, SiteRemnantCause::Decline).unwrap();
        crate::utils::scheduler::drain_commands(&mut f.ctx.g);
        assert_eq!(f.manifest_units(), 16, "the loss tick released the load");
        assert!(f.ctx.g.read::<ClosureSweeps>().is_departed_car(truck));
        // A match tick in between does not take the load from the sweep.
        f.update(2 * FREIGHT_MATCH_INTERVAL);
        assert_eq!(f.manifest_units(), 16);
        for _ in 0..1_000 {
            if f.ctx.g.read::<ClosureSweeps>().is_idle() {
                break;
            }
            closure_update(&mut f.ctx.g);
            crate::utils::scheduler::drain_commands(&mut f.ctx.g);
        }
        assert!(f.ctx.g.read::<ClosureSweeps>().is_idle());
        assert_eq!(f.manifest_units(), 0, "the sweep released the load");
        assert!(!f.ctx.g.read::<ClosureSweeps>().is_departed_car(truck));
    }

    #[test]
    fn p9b_a_departing_residential_driver_leaves_cargo_to_the_sweep() {
        use crate::souls::demolition::{ruin_site, SiteRemnantCause};
        use crate::souls::lifecycle::{ClosureSweeps, SettleBudget};
        // The fixture hand-staffs the fleet rosters (P10-A ruling: a hand-staffed
        // roster is not in the tiered job book), so the demography is switched off.
        let mut f = Fixture::new().with_legacy_hiring();
        f.seed(16, 16);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(f.manifest_units(), 16);
        for _ in 0..12 {
            f.ctx
                .g
                .write::<CargoBook>()
                .add_test_shipment(f.source, f.destination);
        }
        let home = f.ctx.g.world.humans[f.driver].home.house;
        ruin_site(&mut f.ctx.g, home, SiteRemnantCause::Decline).unwrap();
        crate::utils::scheduler::drain_commands(&mut f.ctx.g);
        assert!(f.ctx.g.get(f.driver).is_none());
        assert_eq!(f.manifest_units(), 16, "the loss tick cancelled the load");
        assert_eq!(
            f.ctx.g.read::<CargoBook>().shipments.len(),
            12,
            "the loss tick cancelled queued shipments"
        );
        f.at_tick(FREIGHT_MATCH_INTERVAL - 1);
        f.ctx.g.write::<ClosureSweeps>().budget = SettleBudget { units: 1, floor: 1 };
        for _ in 0..100 {
            if f.ctx.g.read::<ClosureSweeps>().is_idle() {
                break;
            }
            f.ctx.tick_fast();
        }
        let sweeps = f.ctx.g.read::<ClosureSweeps>();
        assert!(sweeps.is_idle());
        assert_eq!(f.manifest_units(), 0);
        assert_eq!(
            sweeps.meters.passes.last().unwrap().cargo_records_released,
            14
        );
    }

    #[test]
    fn p9b_a_stocked_terminal_and_its_import_fleet_wait_for_the_sweep() {
        use crate::souls::demolition::{ruin_site, SiteRemnantCause};
        use crate::souls::lifecycle::{ClosureSweeps, SettleBudget};
        let mut f = Fixture::new();
        let terminal = station(&mut f, true);
        let door = f.ctx.g.map().get(terminal.building).unwrap().door_pos;
        let truck = spawn_truck_at_depot(&mut f.ctx.g, door);
        let item = Fixture::coal();
        {
            let mut book = f.ctx.g.write::<CargoBook>();
            let desk = book.imports.entry(terminal).or_default();
            desk.stock.insert(item, 16);
            desk.place(ImportOrder {
                buyer: f.destination,
                quantity: ItemQuantity { item, units: 32 },
                ordered_at: 0,
            });
            book.station_trucks.insert(
                truck,
                StationTruck {
                    station: terminal,
                    trip: Some(ImportTrip {
                        buyer: f.destination,
                        items: vec![ItemQuantity { item, units: 4 }],
                        ordered_at: 0,
                        departed_at: 0,
                        returning: false,
                        routing_error_since: None,
                        progress: None,
                    }),
                },
            );
        }
        let lane = f.ctx.g.map().lanes().keys().next().unwrap();
        f.ctx.g.write::<FreightTrace>().load_truck(
            truck,
            terminal,
            f.destination,
            &BTreeMap::from([(item, 4)]),
            &BTreeMap::from([(item, 16)]),
            lane,
            door,
            0,
        );
        ruin_site(&mut f.ctx.g, terminal.building, SiteRemnantCause::Decline).unwrap();
        crate::utils::scheduler::drain_commands(&mut f.ctx.g);
        assert_eq!(
            f.ctx.g.read::<CargoBook>().import_stock(terminal.building)[&item],
            16
        );
        assert!(f.ctx.g.get(truck).is_some());
        let hash = f.ctx.g.hashes();
        f.ctx.g = Bincode::decode(&Bincode::encode(&f.ctx.g).unwrap()).unwrap();
        assert_eq!(f.ctx.g.hashes(), hash);
        f.ctx.g.write::<ClosureSweeps>().budget = SettleBudget { units: 1, floor: 1 };
        f.at_tick(FREIGHT_MATCH_INTERVAL - 1);
        for _ in 0..100 {
            if f.ctx.g.read::<ClosureSweeps>().is_idle() {
                break;
            }
            f.ctx.tick_fast();
        }
        let sweeps = f.ctx.g.read::<ClosureSweeps>();
        assert!(sweeps.is_idle());
        assert!(sweeps.meters.passes.last().unwrap().cargo_records_released >= 3);
        assert!(f.ctx.g.get(truck).is_none());
        assert!(!f.ctx.g.read::<CargoBook>().imports.contains_key(&terminal));
    }

    #[test]
    fn e2a_serves_one_destination_per_trip_and_chooses_the_oldest_ready_route() {
        let mut f = Fixture::with_companies("flour-factory", "bakery");
        let terminal = station(&mut f, true);
        let flour = ItemID::new("flour");
        {
            let mut market = f.ctx.g.write::<Market>();
            market.produce(f.source.soul, flour, 32);
            market.receive_freight(f.destination.soul, flour, 1);
            let mut book = f.ctx.g.write::<CargoBook>();
            for (destination, reserved_at) in [(f.destination, 0), (terminal, 1)] {
                book.reserve(
                    &mut market,
                    Shipment {
                        source: f.source,
                        destination,
                        quantity: ItemQuantity {
                            item: flour,
                            units: 16,
                        },
                        reserved_at,
                    },
                );
            }
        }
        f.update(FREIGHT_MATCH_INTERVAL);
        let book = f.ctx.g.read::<CargoBook>();
        let load = book.manifest_for(f.truck).unwrap();
        assert_eq!(
            load.items,
            vec![ItemQuantity {
                item: flour,
                units: 16
            }]
        );
        assert_eq!(load.destination(), f.destination.building);
        assert_eq!(book.stock_for(terminal.building)[&flour].incoming, 16);
    }

    fn road_along(f: &Fixture, x: Option<f32>, y: Option<f32>) -> crate::map::RoadID {
        let map = f.ctx.g.map();
        map.roads()
            .iter()
            .find(|(_, road)| {
                let (a, b) = (road.points().first(), road.points().last());
                x.is_none_or(|x| a.x == x && b.x == x) && y.is_none_or(|y| a.y == y && b.y == y)
            })
            .unwrap()
            .0
    }

    fn incoming(f: &Fixture, building: BuildingID, item: ItemID) -> u32 {
        f.ctx
            .g
            .read::<CargoBook>()
            .stock_for(building)
            .get(&item)
            .map_or(0, |stock| stock.incoming)
    }

    #[test]
    fn freight2_absent_mill_driver_has_a_first_load_for_each_empty_bakery() {
        let mut f = Fixture::with_companies("flour-factory", "bakery");
        let road = road_along(&f, None, Some(100.0));
        let near = place_warehouse_on(
            &mut f,
            GoodsCompanyID::new("bakery").prototype(),
            vec2(310.0, 132.0),
            Some(road),
        );
        let far = f.destination;
        let flour = ItemID::new("flour");
        let policy =
            DispatchPolicy::for_prototype(GoodsCompanyID::new("flour-factory").prototype())
                .unwrap();
        f.ctx.g.world_mut_unchecked().edit_human(f.driver, |human| {
            human.location = Location::Outside;
        });
        f.ctx.g.write::<Market>().produce(f.source.soul, flour, 60);
        f.update(FREIGHT_MATCH_INTERVAL);
        let near_units = incoming(&f, near.building, flour);
        let far_units = incoming(&f, far.building, flour);
        assert_eq!(f.manifest_units(), 0);
        assert!(
            (1..=policy.capacity).contains(&near_units)
                && (1..=policy.capacity).contains(&far_units),
            "expected a first load for each bakery, got near={near_units}, far={far_units}"
        );

        let home = f.source.building;
        f.ctx.g.world_mut_unchecked().edit_human(f.driver, |human| {
            human.location = Location::Building(home);
        });
        f.update(2 * FREIGHT_MATCH_INTERVAL);
        let first = f
            .ctx
            .g
            .read::<CargoBook>()
            .manifest_for(f.truck)
            .unwrap()
            .destination();
        assert_eq!(first, near.building);
        let (driver, truck) = (f.driver, f.truck);
        unload_fixture(&mut f, driver, truck, first);
        f.update(3 * FREIGHT_MATCH_INTERVAL);
        let second = f
            .ctx
            .g
            .read::<CargoBook>()
            .manifest_for(truck)
            .unwrap()
            .destination();
        assert_eq!(second, far.building);
    }

    #[test]
    fn freight_prefers_a_supplier_that_can_dispatch_now() {
        let mut f = Fixture::new();
        let road = road_along(&f, None, Some(100.0));
        let backup = place_warehouse_on(
            &mut f,
            GoodsCompanyID::new("coal-mine").prototype(),
            vec2(310.0, 132.0),
            Some(road),
        );
        let (backup_driver, backup_truck) = warehouse_driver(&mut f, backup);
        let SoulID::GoodsCompany(backup_company) = backup.soul else {
            unreachable!()
        };
        let world = f.ctx.g.world_mut_unchecked();
        world.companies[backup_company].comp.driver = Some(backup_driver);
        world.edit_human(f.driver, |human| human.location = Location::Outside);

        f.seed(200, 70);
        f.ctx.g.write::<Market>().produce(backup.soul, Fixture::coal(), 48);
        f.update(FREIGHT_MATCH_INTERVAL);

        let cargo = f.ctx.g.read::<CargoBook>();
        let load = cargo
            .manifest_for(backup_truck)
            .expect("the available coal supplier should deliver the reorder");
        assert_eq!(load.destination(), f.destination.building);
        assert_eq!(load.units(), mine_policy().capacity);
    }

    #[test]
    fn freight2_replenishment_respects_the_shift_and_departure_limit() {
        let mut f = Fixture::new();
        f.ctx.g.world_mut_unchecked().edit_human(f.driver, |human| {
            human.work.as_mut().unwrap().work_inter = RecTimeInterval::new((8, 0), (8, 5));
        });
        f.seed(1_000, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!((f.manifest_units(), f.reserved()), (0, 0));
        assert_eq!(f.hand(f.source), 1_000);

        f.ctx.g.world_mut_unchecked().edit_human(f.driver, |human| {
            human.work.as_mut().unwrap().work_inter = RecTimeInterval::new((8, 0), (8, 10));
            human.location = Location::Outside;
        });
        f.update(2 * FREIGHT_MATCH_INTERVAL);
        assert_eq!(f.manifest_units(), 0);
        assert_eq!(f.reserved(), mine_policy().capacity, "one departure fits");

        f.ctx.g.world_mut_unchecked().edit_human(f.driver, |human| {
            human.work.as_mut().unwrap().work_inter = RecTimeInterval::new((8, 0), (18, 0));
        });
        f.update(3 * FREIGHT_MATCH_INTERVAL);
        assert_eq!(f.manifest_units(), 0);
        assert_eq!(f.reserved(), DEPARTURES_PER_DRIVER * mine_policy().capacity);
        f.update(4 * FREIGHT_MATCH_INTERVAL);
        assert_eq!(f.reserved(), DEPARTURES_PER_DRIVER * mine_policy().capacity);
    }

    #[test]
    fn freight2_shift_does_not_top_up_a_restock_blocked_by_an_urgent_trip() {
        assert_freight2_cutoff_order(true);
    }

    #[test]
    fn freight2_shift_can_insert_a_short_urgent_trip_before_a_booked_restock() {
        assert_freight2_cutoff_order(false);
    }

    fn assert_freight2_cutoff_order(urgent_is_booked: bool) {
        let mut f = Fixture::with_companies("flour-factory", "bakery");
        let flour = ItemID::new("flour");
        let bakery = GoodsCompanyID::new("bakery").prototype();
        let capacity =
            DispatchPolicy::for_prototype(GoodsCompanyID::new("flour-factory").prototype())
                .unwrap()
                .capacity;
        let north = road_along(&f, None, Some(100.0));
        let south = road_along(&f, None, Some(500.0));
        let near = place_warehouse_on(&mut f, bakery, vec2(245.0, 157.0), Some(north));
        let far = place_warehouse_on(&mut f, bakery, vec2(350.0, 467.0), Some(south));
        let unused = f.destination.building;
        f.ctx.remove_fixture_building(unused);
        assert!(near < far, "the short route sorts first by destination ID");
        let (short, long) = {
            let map = f.ctx.g.map();
            let mut book = f.ctx.g.write::<CargoBook>();
            (
                round_trip_ticks(&mut book.routes, &map, f.source, near).unwrap(),
                round_trip_ticks(&mut book.routes, &map, f.source, far).unwrap(),
            )
        };
        let starts = 1;
        let closes = (short + DEPARTURE_CUTOFF).div_ceil(TICKS_PER_MINUTE) + 2;
        assert!(
            long + DEPARTURE_CUTOFF > (closes - starts) * TICKS_PER_MINUTE,
            "short={short}, long={long}, closes={closes}"
        );
        let (urgent, restock) = if urgent_is_booked {
            (far, near)
        } else {
            (near, far)
        };
        f.ctx.g.world_mut_unchecked().edit_human(f.driver, |human| {
            human.work.as_mut().unwrap().work_inter =
                RecTimeInterval::new((8, 0), (8 + (closes / 60) as i32, (closes % 60) as i32));
        });
        {
            let mut market = f.ctx.g.write::<Market>();
            let mut book = f.ctx.g.write::<CargoBook>();
            market.receive_freight(restock.soul, flour, 1);
            market.produce(f.source.soul, flour, 2 * capacity as i32);
            for (destination, units) in [(restock, 8), (urgent, capacity)] {
                if destination == urgent && !urgent_is_booked {
                    continue;
                }
                book.reserve(
                    &mut market,
                    Shipment {
                        source: f.source,
                        destination,
                        quantity: ItemQuantity { item: flour, units },
                        reserved_at: 0,
                    },
                );
            }
        }
        f.update(starts * TICKS_PER_MINUTE);
        let book = f.ctx.g.read::<CargoBook>();
        assert_eq!(
            book.manifest_for(f.truck).map(TruckLoad::destination),
            Some(urgent.building),
            "booked urgent route: {urgent_is_booked}"
        );
        assert_eq!(
            book.queued().get(&(restock, flour)).copied(),
            Some(if urgent_is_booked { 8 } else { capacity }),
            "booked urgent route: {urgent_is_booked}"
        );
    }

    #[test]
    fn freight2_empty_return_budgets_the_road_detour() {
        let mut f = Fixture::new();
        f.ctx
            .build_roads(&[vec3(240.0, 500.0, 0.0), vec3(240.0, 182.0, 0.0)]);
        let driver = f.driver;
        let truck = f.truck;
        let source = f.source;
        let start = {
            let map = f.ctx.g.map();
            let lane = PathKind::Vehicle
                .nearest_lane(&map, vec3(240.0, 195.0, 0.0))
                .unwrap();
            map.get(lane)
                .unwrap()
                .points
                .project(vec3(240.0, 195.0, 0.0))
        };
        let mut itinerary = Some({
            let map = f.ctx.g.map();
            let mut book = f.ctx.g.write::<CargoBook>();
            let end = book.routes.access(&map, source.building).unwrap().drive_pos;
            let routed = vehicle_distance(&map, start, end).unwrap();
            assert!(driving_ticks(routed.0) > 45 * TICKS_PER_MINUTE);
            assert!(driving_ticks(start.distance(end)) + HANDLING_TICKS < 45 * TICKS_PER_MINUTE);
            Itinerary::route(Tick(0), start, end, &map, PathKind::Vehicle).unwrap()
        });
        for driving in [false, true] {
            let world = f.ctx.g.world_mut_unchecked();
            world.edit_human(driver, |human| {
                human.location = if driving {
                    Location::Vehicle(truck)
                } else {
                    Location::Outside
                };
                human.work.as_mut().unwrap().work_inter = RecTimeInterval::new((8, 0), (8, 46));
            });
            world.vehicles[truck].trans.pos = start;
            if driving {
                world.vehicles[truck].it = itinerary.take().unwrap();
            }
            f.ctx.g.write::<CargoBook>().returning.insert(
                truck,
                EmptyReturn {
                    driver,
                    depot: source,
                    started_at: 0,
                    routing_error_since: None,
                },
            );
            if !driving {
                f.seed(16, 1);
            }
            f.update(FREIGHT_MATCH_INTERVAL);
            assert_eq!(f.reserved(), 0, "driver already in truck: {driving}");
        }
    }

    #[test]
    fn freight2_an_existing_mill_adds_a_truck_and_assigns_a_second_worker() {
        use crate::souls::goods_company::company_system;
        use crate::world::CompanyEnt;

        let mut f = Fixture::with_companies("flour-factory", "bakery");
        let SoulID::GoodsCompany(mill) = f.source.soul else {
            unreachable!()
        };
        let workplace = f.source.building;
        let old_fleet = &mut f.ctx.g.world_mut_unchecked().companies[mill].comp.trucks;
        assert_eq!(old_fleet.len(), 2);
        let extra = old_fleet.pop().unwrap();
        f.ctx.g.read::<ParCommandBuffer<VehicleEnt>>().kill(extra);
        ParCommandBuffer::<VehicleEnt>::apply(&mut f.ctx.g);
        f.ctx.g = Bincode::decode(&Bincode::encode(&f.ctx.g).unwrap()).unwrap();

        let house = f.ctx.build_house_near(vec2(100.0, 380.0));
        let second = spawn_human(&mut f.ctx.g, house).unwrap();
        crate::tests::staff(&mut f.ctx.g, mill, second);
        let world = f.ctx.g.world_mut_unchecked();
        world.edit_human(second, |human| {
            let mut work = Work::new(workplace, WorkKind::Worker, 0.0);
            work.work_inter = RecTimeInterval::always();
            human.work = Some(work);
            human.location = Location::Building(workplace);
        });
        for _ in 0..2 {
            let (world, resources) = f.ctx.g.world_res();
            company_system(world, resources);
            ParCommandBuffer::<CompanyEnt>::apply(&mut f.ctx.g);
        }
        let trucks = &f.ctx.g.world().companies[mill].comp.trucks;
        assert_eq!(trucks.len(), 2);
        assert_eq!(trucks[0], f.truck);
        assert!(matches!(
            f.ctx.g.world().humans[second].work.as_ref().unwrap().kind,
            WorkKind::Driver { truck, .. } if truck == trucks[1]
        ));

        f.ctx
            .g
            .write::<Market>()
            .produce(f.source.soul, ItemID::new("flour"), 108);
        f.update(FREIGHT_MATCH_INTERVAL);
        let book = f.ctx.g.read::<CargoBook>();
        assert_eq!(
            book.outgoing_loads(workplace)
                .map(TruckLoad::units)
                .collect::<Vec<_>>(),
            [54, 54]
        );
    }

    /// A plain worker of the source company, inside its building or outside.
    fn add_worker(f: &mut Fixture, house_at: Vec2, present: bool) -> HumanID {
        let house = f.ctx.build_house_near(house_at);
        let worker = spawn_human(&mut f.ctx.g, house).unwrap();
        let SoulID::GoodsCompany(company) = f.source.soul else {
            unreachable!()
        };
        let building = f.source.building;
        let world = f.ctx.g.world_mut_unchecked();
        world.companies[company].workers.0.push(worker);
        world.edit_human(worker, |human| {
            let mut work = Work::new(building, WorkKind::Worker, 0.0);
            work.work_inter = RecTimeInterval::always();
            human.work = Some(work);
            human.location = if present {
                Location::Building(building)
            } else {
                Location::Outside
            };
        });
        worker
    }

    fn run_company_system(f: &mut Fixture) {
        use crate::souls::goods_company::company_system;
        use crate::world::CompanyEnt;
        for _ in 0..2 {
            let (world, resources) = f.ctx.g.world_res();
            company_system(world, resources);
            ParCommandBuffer::<CompanyEnt>::apply(&mut f.ctx.g);
        }
    }

    fn truck_of(f: &Fixture, worker: HumanID) -> Option<VehicleID> {
        match f.ctx.g.world().humans[worker].work.as_ref()?.kind {
            WorkKind::Driver { truck, .. } => Some(truck),
            WorkKind::Worker => None,
        }
    }

    #[test]
    fn freight3_an_absent_driver_hands_the_truck_to_a_worker_at_the_depot() {
        let mut f = Fixture::new().with_legacy_hiring();
        let SoulID::GoodsCompany(company) = f.source.soul else {
            unreachable!()
        };
        let (driver, truck) = (f.driver, f.truck);
        let present = add_worker(&mut f, vec2(100.0, 300.0), true);
        // The driver is stuck on the way to work.
        f.ctx
            .g
            .world_mut_unchecked()
            .edit_human(driver, |human| human.location = Location::Outside);
        run_company_system(&mut f);

        assert_eq!(truck_of(&f, present), Some(truck));
        assert_eq!(truck_of(&f, driver), None);
        let world = f.ctx.g.world();
        assert_eq!(world.companies[company].comp.driver, Some(present));
        assert_eq!(
            assigned_driver(world, f.source, company),
            Some((present, truck))
        );

        // The freight match dispatches with the new driver at once.
        f.seed(16, 0);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(f.manifest_units(), 16);
    }

    #[test]
    fn freight3_a_driver_on_a_trip_or_still_commuting_keeps_the_truck() {
        let mut f = Fixture::new().with_legacy_hiring();
        let (driver, truck) = (f.driver, f.truck);
        let present = add_worker(&mut f, vec2(100.0, 300.0), true);
        // A driver on a delivery is away from the depot on purpose.
        f.seed(16, 0);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(f.manifest_units(), 16);
        f.ctx
            .g
            .world_mut_unchecked()
            .edit_human(driver, |human| human.location = Location::Vehicle(truck));
        run_company_system(&mut f);
        assert_eq!(truck_of(&f, driver), Some(truck));
        assert_eq!(truck_of(&f, present), None);

        // Nor is a driver who is early in his shift replaced.
        let mut f = Fixture::new().with_legacy_hiring();
        let (driver, truck) = (f.driver, f.truck);
        let present = add_worker(&mut f, vec2(100.0, 300.0), true);
        f.ctx.g.world_mut_unchecked().edit_human(driver, |human| {
            human.location = Location::Outside;
            human.work.as_mut().unwrap().work_inter = RecTimeInterval::new((8, 0), (18, 0));
        });
        f.at_tick(5 * TICKS_PER_MINUTE);
        run_company_system(&mut f);
        assert_eq!(truck_of(&f, driver), Some(truck));
        assert_eq!(truck_of(&f, present), None);
        f.at_tick(45 * TICKS_PER_MINUTE);
        run_company_system(&mut f);
        assert_eq!(truck_of(&f, driver), None);
        assert_eq!(truck_of(&f, present), Some(truck));
    }

    #[test]
    fn freight3_new_drivers_are_the_workers_at_the_depot_then_the_nearest_homes() {
        let near = vec2(100.0, 160.0);
        let far = vec2(500.0, 400.0);
        for (first_present, second_present, expected_near) in [
            (false, true, false),
            (true, true, true),
            (false, false, true),
        ] {
            let mut f = Fixture::with_companies("flour-factory", "bakery").with_legacy_hiring();
            let spare = f.ctx.g.world().companies[match f.source.soul {
                SoulID::GoodsCompany(company) => company,
                _ => unreachable!(),
            }]
            .comp
            .trucks[1];
            let (nearby, distant) = (
                add_worker(&mut f, near, first_present),
                add_worker(&mut f, far, second_present),
            );
            // Both walk, so only the distance of the homes tells them apart.
            commute_by(&mut f, nearby, false);
            commute_by(&mut f, distant, false);
            run_company_system(&mut f);
            let (chosen, left) = if expected_near {
                (nearby, distant)
            } else {
                (distant, nearby)
            };
            assert_eq!(
                truck_of(&f, chosen),
                Some(spare),
                "near present: {first_present}, far present: {second_present}"
            );
            assert_eq!(truck_of(&f, left), None);
        }
    }

    /// The first time of day with this hour and minute.
    fn time_of_day(hour: i32, minute: i32) -> GameTime {
        (0..24 * 60)
            .map(|step| GameTime::new(Tick(INITIAL_TICK + step * TICKS_PER_MINUTE)))
            .find(|time| time.daytime.hour == hour && time.daytime.minute == minute)
            .unwrap()
    }

    /// Whether the worker, at home a quarter of an hour before their shift,
    /// has set out for work after one decision pass.
    fn sets_out_before_the_shift(f: &mut Fixture, worker: HumanID, home: BuildingID) -> bool {
        use crate::souls::human::{update_decision_system, HumanDecisionKind};
        *f.ctx.g.write::<GameTime>() = time_of_day(7, 45);
        f.ctx.g.world_mut_unchecked().edit_human(worker, |human| {
            human.work.as_mut().unwrap().work_inter = RecTimeInterval::new((8, 0), (18, 0));
            human.location = Location::Building(home);
            human.decision.kind = HumanDecisionKind::Yield;
            human.decision.wait = 0;
        });
        let (world, resources) = f.ctx.g.world_res();
        update_decision_system(world, resources);
        fn heads_for_work(kind: &HumanDecisionKind) -> bool {
            match kind {
                HumanDecisionKind::GoWork { .. } => true,
                HumanDecisionKind::MultiStack(steps) => steps.iter().any(heads_for_work),
                _ => false,
            }
        }
        heads_for_work(&f.ctx.g.world().humans[worker].decision.kind)
    }

    #[test]
    fn freight9_a_depots_driver_sets_out_ahead_of_the_shift_and_a_producers_does_not() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        let (driver, _) = warehouse_driver(&mut f, depot);
        let home = f.ctx.g.world().humans[driver].home.house;
        assert!(
            sets_out_before_the_shift(&mut f, driver, home),
            "a depot's truck cannot leave without its driver at the dock"
        );
        // The mine's driver keeps to the shift.
        let (mine_driver, mine_home) = (f.driver, f.ctx.g.world().humans[f.driver].home.house);
        assert!(!sets_out_before_the_shift(&mut f, mine_driver, mine_home));
    }

    /// A worker's way to work: a car parked at home, or none and a walk.
    fn commute_by(f: &mut Fixture, worker: HumanID, car: bool) {
        use crate::map_dynamic::Router;
        let home = f.ctx.g.world().humans[worker].home.house;
        let door = f.ctx.g.map().get(home).unwrap().door_pos;
        let car = car.then(|| {
            crate::transportation::spawn_parked_vehicle(&mut f.ctx.g, VehicleKind::Car, door)
                .unwrap()
        });
        f.ctx
            .g
            .world_mut_unchecked()
            .edit_human(worker, |human| human.router = Router::new(car));
    }

    #[test]
    fn freight9_a_new_driver_is_the_worker_who_gets_to_the_depot_soonest() {
        let (near, far) = (vec2(100.0, 160.0), vec2(500.0, 400.0));
        for (near_has_car, far_has_car, expected_near) in [
            // The same way to work: the nearer home.
            (false, false, true),
            (true, true, true),
            // A car outpaces a walk of a third of the way.
            (false, true, false),
            (true, false, true),
        ] {
            let mut f = Fixture::with_companies("flour-factory", "bakery").with_legacy_hiring();
            let SoulID::GoodsCompany(company) = f.source.soul else {
                unreachable!()
            };
            let spare = f.ctx.g.world().companies[company].comp.trucks[1];
            let nearby = add_worker(&mut f, near, false);
            let distant = add_worker(&mut f, far, false);
            commute_by(&mut f, nearby, near_has_car);
            commute_by(&mut f, distant, far_has_car);
            run_company_system(&mut f);
            let (chosen, left) = if expected_near {
                (nearby, distant)
            } else {
                (distant, nearby)
            };
            assert_eq!(
                truck_of(&f, chosen),
                Some(spare),
                "near has a car: {near_has_car}, far has a car: {far_has_car}"
            );
            assert_eq!(truck_of(&f, left), None);
        }
    }

    /// Runs the freight match, then the commands it queued.
    fn match_and_apply(f: &mut Fixture, tick: u64) {
        use crate::world::CompanyEnt;
        f.update(tick);
        ParCommandBuffer::<CompanyEnt>::apply(&mut f.ctx.g);
    }

    fn fleet(f: &Fixture) -> usize {
        let SoulID::GoodsCompany(company) = f.source.soul else {
            unreachable!()
        };
        f.ctx.g.world().companies[company].comp.trucks.len()
    }

    /// The mine's driver never reaches work, so the plant's bookings wait for
    /// him and fill the mine's departures. More are refused.
    fn starve_the_mine(f: &mut Fixture) {
        f.seed(200, 0);
        f.ctx
            .g
            .world_mut_unchecked()
            .edit_human(f.driver, |human| human.location = Location::Outside);
    }

    #[test]
    fn freight3_a_starved_supplier_gets_another_truck_and_driver() {
        let mut f = Fixture::new().with_legacy_hiring();
        // The spare worker is not at the depot yet, so he cannot take the truck of the late driver.
        let spare = add_worker(&mut f, vec2(100.0, 300.0), false);
        starve_the_mine(&mut f);
        assert_eq!(fleet(&f), 1);
        // The first match books the plant's order; the next ones are refused.
        match_and_apply(&mut f, FREIGHT_MATCH_INTERVAL);
        match_and_apply(&mut f, 2 * TICKS_PER_HOUR);
        assert_eq!(fleet(&f), 1, "cargo has waited under three hours");
        match_and_apply(&mut f, 4 * TICKS_PER_HOUR);
        assert_eq!(fleet(&f), 2);

        // The spare worker drives it.
        f.at_tick(4 * TICKS_PER_HOUR);
        run_company_system(&mut f);
        let new_truck = f.ctx.g.world().companies[match f.source.soul {
            SoulID::GoodsCompany(company) => company,
            _ => unreachable!(),
        }]
        .comp
        .trucks[1];
        assert_eq!(truck_of(&f, spare), Some(new_truck));

        // Every worker has a truck now: no more growth.
        match_and_apply(&mut f, 12 * TICKS_PER_HOUR);
        assert_eq!(fleet(&f), 2);
    }

    #[test]
    fn freight3_a_depot_keeps_a_departure_when_the_plants_orders_fill_the_queue() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        warehouse_driver(&mut f, depot);
        let capacity = mine_policy().capacity;
        // The empty plant orders more than the mine's routine departures carry.
        f.seed(300, 0);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(
            incoming(&f, f.destination.building, Fixture::coal()),
            DEPARTURES_PER_DRIVER * capacity
        );
        // Surplus has a departure of its own, so the depot gets stock too.
        assert_eq!(incoming(&f, depot.building, Fixture::coal()), capacity);
    }

    /// The depot's driver at the dock, registered inside it like the mine's.
    fn staff_depot(f: &mut Fixture, depot: Endpoint) -> (HumanID, VehicleID) {
        let (driver, truck) = warehouse_driver(f, depot);
        let house = f.ctx.g.world().humans[driver].home.house;
        let mut infos = f.ctx.g.write::<BuildingInfos>();
        infos.get_out(house, SoulID::Human(driver));
        infos.get_in(depot.building, SoulID::Human(driver));
        (driver, truck)
    }

    fn depot_policy() -> DispatchPolicy {
        DispatchPolicy::for_prototype(GoodsCompanyID::new("small-depot").prototype()).unwrap()
    }

    /// A staffed depot, a mine with coal to spare and a plant that is stocked.
    fn pull_fixture() -> (Fixture, Endpoint, HumanID, VehicleID) {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        let (puller, depot_truck) = staff_depot(&mut f, depot);
        let input = fixture_input(&f.ctx.g, f.destination, Fixture::coal()).unwrap();
        f.seed(200, input.target(mine_policy()) as i32);
        (f, depot, puller, depot_truck)
    }

    fn mine_driver_is_late(f: &mut Fixture) {
        f.ctx
            .g
            .world_mut_unchecked()
            .edit_human(f.driver, |human| human.location = Location::Outside);
    }

    #[test]
    fn freight4_a_depot_collects_from_a_supplier_without_a_free_truck() {
        let (mut f, depot, puller, depot_truck) = pull_fixture();
        mine_driver_is_late(&mut f);
        f.update(FREIGHT_MATCH_INTERVAL);

        let capacity = depot_policy().capacity;
        let book = f.ctx.g.read::<CargoBook>();
        let load = book
            .manifest_for(depot_truck)
            .expect("the depot sent its own truck");
        assert_eq!(
            (load.source(), load.destination(), load.driver, load.units()),
            (f.source.building, depot.building, puller, capacity)
        );
        assert!(book.shipments.is_empty(), "no booking waits for the mine");
        assert_eq!(f.hand(f.source), 200 - capacity as i32);
        assert_eq!(incoming(&f, depot.building, Fixture::coal()), capacity);
        let token = *book.loads.keys().next().unwrap();
        let work = f.ctx.g.world().humans[puller].work.clone().unwrap();
        assert!(matches!(
            work.kind,
            WorkKind::Driver { truck, deliver_order: Some(to), load: Some(l) }
                if truck == depot_truck && to == depot.building && l == token
        ));
        // The mine's own truck stays where it is.
        assert!(book.manifest_for(f.truck).is_none());
    }

    #[test]
    fn freight4_a_supplier_with_a_free_truck_serves_the_depot_itself() {
        let (mut f, depot, _, depot_truck) = pull_fixture();
        f.update(FREIGHT_MATCH_INTERVAL);
        let book = f.ctx.g.read::<CargoBook>();
        assert_eq!(
            book.manifest_for(f.truck).map(TruckLoad::destination),
            Some(depot.building)
        );
        assert!(book.manifest_for(depot_truck).is_none());
    }

    #[test]
    fn freight4_the_pull_stack_collects_then_delivers_at_the_depot() {
        use crate::souls::human::HumanDecisionKind::*;
        let (mut f, depot, puller, depot_truck) = pull_fixture();
        mine_driver_is_late(&mut f);
        f.update(FREIGHT_MATCH_INTERVAL);
        let token = f.token();
        let human = &f.ctx.g.world().humans[puller];
        let mut work = human.work.clone().unwrap();
        let pickup = f
            .ctx
            .g
            .read::<CargoBook>()
            .pickup_for(token, depot.building);
        assert_eq!(pickup, Some(f.source.building));
        let MultiStack(steps) =
            work.apply(&Location::Building(depot.building), &human.router, pickup)
        else {
            panic!("a stack of steps");
        };
        // Steps run from the end: take the truck, drive to the mine, drive back,
        // unload, then take the personal car again.
        match steps.as_slice() {
            [SetVehicle(personal), DeliverLoad { destination, load }, GoTo(Destination::Building(back)), Collect(there), SetVehicle(Some(truck))] =>
            {
                assert_eq!(*personal, human.router.personal_car);
                assert_eq!((*destination, *load), (depot.building, token));
                assert_eq!(*back, depot.building);
                assert_eq!(*there, f.source.building);
                assert_eq!(*truck, depot_truck);
            }
            other => panic!("unexpected steps: {other:?}"),
        }
        // A delivery to another building keeps the driver's usual stack.
        let usual = work.apply(&Location::Building(depot.building), &human.router, None);
        assert!(matches!(usual, MultiStack(steps) if steps.len() == 5));
    }

    #[test]
    fn freight4_a_pulled_load_is_collected_and_unloaded_after_a_real_drive() {
        let (mut f, depot, puller, depot_truck) = pull_fixture();
        // The mine's shift is too short to depart, so its driver is not free.
        f.ctx.g.world_mut_unchecked().edit_human(f.driver, |human| {
            human.work.as_mut().unwrap().work_inter = RecTimeInterval::new((8, 0), (8, 2));
        });
        f.update(FREIGHT_MATCH_INTERVAL);
        let load = f.token();
        let capacity = depot_policy().capacity;
        assert_eq!(
            f.ctx.g.read::<CargoBook>().loads[&load].vehicle,
            depot_truck
        );
        let at = depot.building;
        assert!(complete_delivery(&mut f.ctx.g, load, puller, depot_truck, at).is_err());

        let mut walked_into_the_mine = false;
        for _ in 0..30_000 {
            f.ctx.tick_fast();
            walked_into_the_mine |=
                f.ctx.g.world().humans[puller].location == Location::Building(f.source.building);
            if f.ctx
                .g
                .read::<CargoBook>()
                .loads
                .get(&load)
                .is_some_and(TruckLoad::picked_up)
            {
                break;
            }
        }
        assert!(f.ctx.g.read::<CargoBook>().loads.get(&load).is_some_and(TruckLoad::picked_up));
        let mut resumed: Simulation = Bincode::decode(&Bincode::encode(&f.ctx.g).unwrap()).unwrap();
        assert!(resumed.read::<CargoBook>().loads[&load].picked_up());
        assert_eq!(f.ctx.g.hashes(), resumed.hashes());
        let mut schedule = Simulation::schedule();
        for _ in 0..30_000 {
            f.ctx.tick_fast();
            resumed.tick(&mut schedule, &[]);
            walked_into_the_mine |=
                f.ctx.g.world().humans[puller].location == Location::Building(f.source.building);
            if !f.ctx.g.read::<CargoBook>().loads.contains_key(&load) {
                break;
            }
        }
        // The truck loads where it parks; its driver does not walk to the door.
        assert!(!walked_into_the_mine);
        assert!(!f.ctx.g.read::<CargoBook>().loads.contains_key(&load));
        assert_eq!(f.hand(depot), capacity as i32);
        assert_eq!(f.ctx.g.hashes(), resumed.hashes());
        assert_eq!(f.ctx.g.read::<CargoBook>().returning.len(), 0);
        let world = f.ctx.g.world();
        assert_eq!(
            world.humans[puller].location,
            Location::Building(depot.building)
        );
        assert!(world.vehicles[depot_truck].vehicle.state.is_parked());
        assert!(matches!(
            world.humans[puller].work.as_ref().unwrap().kind,
            WorkKind::Driver {
                load: None,
                deliver_order: None,
                ..
            }
        ));
        let metrics = f.ctx.g.read::<DailyEconomyMetrics>();
        assert_eq!(metrics.days[&0].loads, Some(1));
        assert_eq!(metrics.days[&0].load_units, Some(u64::from(capacity)));
    }

    #[test]
    fn freight4_a_pulled_load_is_released_when_either_end_goes() {
        for depot_goes in [true, false] {
            let (mut f, depot, puller, depot_truck) = pull_fixture();
            mine_driver_is_late(&mut f);
            f.update(FREIGHT_MATCH_INTERVAL);
            assert!(f
                .ctx
                .g
                .read::<CargoBook>()
                .manifest_for(depot_truck)
                .is_some());
            let before = f.hand(f.source);
            let removed = if depot_goes {
                depot.building
            } else {
                f.source.building
            };
            f.ctx.remove_fixture_building(removed);
            f.ctx.tick_fast();
            assert!(f
                .ctx
                .g
                .read::<CargoBook>()
                .manifest_for(depot_truck)
                .is_none());
            if depot_goes {
                assert_eq!(f.hand(f.source), before + depot_policy().capacity as i32);
            } else {
                // The depot's driver and truck are free for the next trip.
                let world = f.ctx.g.world();
                assert!(world.vehicles.contains_key(depot_truck));
                assert!(matches!(
                    world.humans[puller].work.as_ref().unwrap().kind,
                    WorkKind::Driver {
                        load: None,
                        deliver_order: None,
                        ..
                    }
                ));
            }
        }
    }

    /// The depot's driver is away from the dock until `arrive` is called.
    fn depot_driver_is_away(f: &mut Fixture, puller: HumanID) {
        f.ctx
            .g
            .world_mut_unchecked()
            .edit_human(puller, |human| human.location = Location::Outside);
    }

    fn depot_driver_arrives(sim: &mut Simulation, puller: HumanID, depot: Endpoint) {
        sim.world_mut_unchecked().edit_human(puller, |human| {
            human.location = Location::Building(depot.building)
        });
    }

    #[test]
    fn freight4_a_depot_collects_what_waits_for_an_absent_supplier_driver() {
        let (mut f, depot, puller, depot_truck) = pull_fixture();
        mine_driver_is_late(&mut f);
        depot_driver_is_away(&mut f, puller);
        // Nobody can drive: the depot's stock is booked and waits at the mine.
        f.update(FREIGHT_MATCH_INTERVAL);
        let capacity = depot_policy().capacity;
        {
            let book = f.ctx.g.read::<CargoBook>();
            assert!(book.loads.is_empty());
            // One departure of the mine's truck.
            assert_eq!(
                book.queued().get(&(depot, Fixture::coal())).copied(),
                Some(mine_policy().capacity)
            );
        }
        let held = f.hand(f.source);

        // The depot's driver comes to the dock and takes the booked stock.
        depot_driver_arrives(&mut f.ctx.g, puller, depot);
        f.update(2 * FREIGHT_MATCH_INTERVAL);
        let book = f.ctx.g.read::<CargoBook>();
        let load = book
            .manifest_for(depot_truck)
            .expect("the depot collects the booked stock");
        assert_eq!(
            (load.source(), load.destination(), load.units()),
            (f.source.building, depot.building, capacity)
        );
        // The depot's truck carries what it can; the rest stays booked.
        assert_eq!(
            book.queued().get(&(depot, Fixture::coal())).copied(),
            Some(mine_policy().capacity - capacity)
        );
        assert_eq!(f.hand(f.source), held, "the stock was debited once");
        assert_eq!(
            incoming(&f, depot.building, Fixture::coal()),
            mine_policy().capacity
        );
    }

    #[test]
    fn freight4_a_booked_pull_waits_for_a_worthwhile_load_or_its_age() {
        let (mut f, depot, puller, depot_truck) = pull_fixture();
        mine_driver_is_late(&mut f);
        depot_driver_is_away(&mut f, puller);
        f.ctx.apply(&[WorldCommand::SetWarehouseRestock {
            depot,
            expected_revision: 0,
            limits: DepotRestock { low: 22, high: 26 },
        }]);
        f.ctx
            .g
            .write::<Market>()
            .produce(depot.soul, Fixture::coal(), 20);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(incoming(&f, depot.building, Fixture::coal()), 6);

        depot_driver_arrives(&mut f.ctx.g, puller, depot);
        f.update(2 * FREIGHT_MATCH_INTERVAL);
        assert!(f
            .ctx
            .g
            .read::<CargoBook>()
            .manifest_for(depot_truck)
            .is_none());
        f.update(FREIGHT_MATCH_INTERVAL + depot_policy().max_wait);
        let book = f.ctx.g.read::<CargoBook>();
        assert_eq!(
            book.manifest_for(depot_truck).map(TruckLoad::units),
            Some(6)
        );
    }

    #[test]
    fn freight4_collecting_booked_stock_does_not_depend_on_unsaved_state() {
        let (mut f, depot, puller, depot_truck) = pull_fixture();
        mine_driver_is_late(&mut f);
        depot_driver_is_away(&mut f, puller);
        f.update(FREIGHT_MATCH_INTERVAL);
        let mut resumed: Simulation = Bincode::decode(&Bincode::encode(&f.ctx.g).unwrap()).unwrap();
        depot_driver_arrives(&mut f.ctx.g, puller, depot);
        depot_driver_arrives(&mut resumed, puller, depot);
        f.update(2 * FREIGHT_MATCH_INTERVAL);
        update_sim(&mut resumed, 2 * FREIGHT_MATCH_INTERVAL);
        assert!(f
            .ctx
            .g
            .read::<CargoBook>()
            .manifest_for(depot_truck)
            .is_some());
        assert!(resumed
            .read::<CargoBook>()
            .manifest_for(depot_truck)
            .is_some());
        assert_eq!(f.ctx.g.hashes(), resumed.hashes());
    }

    /// The truck is parked away from the door and the driver walks to `building`.
    fn driver_walks_to(f: &mut Fixture, building: BuildingID) {
        f.ctx.g.world_mut_unchecked().edit_human(f.driver, |human| {
            human.location = Location::Outside;
            human.router.target_dest = Some(Destination::Building(building));
        });
        for load in f.ctx.g.write::<CargoBook>().loads.values_mut() {
            load.used_truck = true;
        }
    }

    #[test]
    fn freight4_a_driver_walking_from_a_parked_truck_gets_more_time() {
        let mut f = Fixture::new();
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        let destination = f.destination.building;
        driver_walks_to(&mut f, destination);
        f.update(FREIGHT_MATCH_INTERVAL + DELIVERY_EXPIRY);
        assert_eq!(f.manifest_units(), 16, "still walking at the usual expiry");
        f.update(FREIGHT_MATCH_INTERVAL + DELIVERY_EXPIRY + WALKING_GRACE - 1);
        assert_eq!(f.manifest_units(), 16);
        f.update(FREIGHT_MATCH_INTERVAL + DELIVERY_EXPIRY + WALKING_GRACE);
        assert_eq!((f.manifest_units(), f.hand(f.source)), (0, 16));
    }

    #[test]
    fn freight4_only_a_driver_walking_to_the_stop_gets_the_grace() {
        // Outside and heading nowhere, outside and heading for the source, in the source.
        for (inside, heading) in [(false, false), (false, true), (true, false)] {
            let mut f = Fixture::new();
            f.seed(16, 1);
            f.update(FREIGHT_MATCH_INTERVAL);
            let source = f.source.building;
            f.ctx.g.world_mut_unchecked().edit_human(f.driver, |human| {
                human.location = if inside {
                    Location::Building(source)
                } else {
                    Location::Outside
                };
                human.router.target_dest = heading.then_some(Destination::Building(source));
            });
            for load in f.ctx.g.write::<CargoBook>().loads.values_mut() {
                load.used_truck = true;
            }
            f.update(FREIGHT_MATCH_INTERVAL + DELIVERY_EXPIRY);
            assert_eq!(
                (f.manifest_units(), f.hand(f.source)),
                (0, 16),
                "inside {inside}, heading for the source {heading}"
            );
        }
    }

    #[test]
    fn freight4_a_pull_needs_a_worthwhile_load() {
        for (high, collected) in [(26, 0), (30, 10)] {
            let (mut f, depot, _, depot_truck) = pull_fixture();
            mine_driver_is_late(&mut f);
            f.ctx.apply(&[WorldCommand::SetWarehouseRestock {
                depot,
                expected_revision: 0,
                limits: DepotRestock { low: 22, high },
            }]);
            f.ctx
                .g
                .write::<Market>()
                .produce(depot.soul, Fixture::coal(), 20);
            f.update(FREIGHT_MATCH_INTERVAL);
            let book = f.ctx.g.read::<CargoBook>();
            assert_eq!(
                book.manifest_for(depot_truck).map_or(0, TruckLoad::units),
                collected,
                "high watermark {high}"
            );
        }
    }

    // --- freight5 tests (fix round) ---

    /// Books `units` of coal for `to` as an earlier match did, taking them from `from`.
    fn book_coal(f: &mut Fixture, from: Endpoint, to: Endpoint, units: u32) -> ShipmentId {
        let mut market = f.ctx.g.write::<Market>();
        f.ctx.g.write::<CargoBook>().reserve(
            &mut market,
            Shipment {
                source: from,
                destination: to,
                quantity: ItemQuantity {
                    item: Fixture::coal(),
                    units,
                },
                reserved_at: 0,
            },
        )
    }

    /// The mine loses its only worker and keeps its stock.
    fn remove_mine_driver(f: &mut Fixture) {
        let SoulID::GoodsCompany(company) = f.source.soul else {
            unreachable!()
        };
        let company = &mut f.ctx.g.world_mut_unchecked().companies[company];
        company.workers.0.clear();
        company.comp.driver = None;
    }

    /// A second driver and truck for the mine, on `shift`.
    fn add_driver(f: &mut Fixture, shift: RecTimeInterval) -> HumanID {
        let worker = add_worker(f, vec2(100.0, 300.0), true);
        let SoulID::GoodsCompany(company) = f.source.soul else {
            unreachable!()
        };
        let door = f.ctx.g.map().buildings()[f.source.building].door_pos;
        let truck = crate::transportation::spawn_truck_at_depot(&mut f.ctx.g, door);
        let world = f.ctx.g.world_mut_unchecked();
        world.companies[company].comp.trucks.push(truck);
        world.edit_human(worker, |human| {
            let work = human.work.as_mut().unwrap();
            work.kind = WorkKind::Driver {
                truck,
                deliver_order: None,
                load: None,
            };
            work.work_inter = shift;
        });
        worker
    }

    fn set_router_of(
        f: &mut Fixture,
        driver: HumanID,
        truck: VehicleID,
        to: BuildingID,
        error: Option<RouterError>,
    ) {
        let human = &mut f.ctx.g.world_mut_unchecked().humans[driver];
        human.router.use_vehicle(Some(truck));
        human.router.go_to(Destination::Building(to));
        human.router.last_error = error;
    }

    #[test]
    fn freight5_an_urgent_delivery_keeps_the_depots_only_driver_over_a_restocking_pull() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        let (puller, depot_truck) = staff_depot(&mut f, depot);
        let (plant, capacity) = (f.destination, depot_policy().capacity);
        // The depot holds one truckload, booked for the plant that has run out.
        // What is left of its shelf asks for a restock from the mine, whose
        // driver is late, and only the depot's one driver can fetch it.
        f.seed(200, 0);
        f.ctx
            .g
            .write::<Market>()
            .produce(depot.soul, Fixture::coal(), capacity as i32);
        book_coal(&mut f, depot, plant, capacity);
        mine_driver_is_late(&mut f);
        f.update(FREIGHT_MATCH_INTERVAL);

        let book = f.ctx.g.read::<CargoBook>();
        let load = book
            .manifest_for(depot_truck)
            .expect("the depot's truck left with the plant's coal");
        assert_eq!(
            (load.source(), load.destination(), load.driver),
            (depot.building, plant.building, puller)
        );
        assert_eq!(book.loads.len(), 1, "no pull took the driver");
        assert_eq!(incoming(&f, depot.building, Fixture::coal()), 0);
    }

    #[test]
    fn freight6_a_pull_displaced_by_a_booking_leaves_the_depot_restocking() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        staff_depot(&mut f, depot);
        let (plant, capacity) = (f.destination, depot_policy().capacity);
        let SoulID::GoodsCompany(company) = depot.soul else {
            unreachable!()
        };
        // The depot holds three truckloads and is refilling, one booked for a
        // plant that does not need it yet. The booking keeps the depot's only
        // driver at the dock, so the pull the shelf asks for never starts.
        let input = fixture_input(&f.ctx.g, plant, Fixture::coal()).unwrap();
        f.seed(200, input.target(mine_policy()) as i32 - capacity as i32);
        f.ctx
            .g
            .write::<Market>()
            .produce(depot.soul, Fixture::coal(), 3 * capacity as i32);
        book_coal(&mut f, depot, plant, capacity);
        f.ctx.g.write::<CargoBook>().restocking.insert(company);
        mine_driver_is_late(&mut f);
        f.update(FREIGHT_MATCH_INTERVAL);

        let book = f.ctx.g.read::<CargoBook>();
        assert!(book.loads.is_empty(), "no pull started");
        assert_eq!(incoming(&f, depot.building, Fixture::coal()), 0);
        assert_eq!(f.hand(f.source), 200, "the mine kept its stock");
        let high = GoodsCompanyID::new("small-depot")
            .prototype()
            .storage
            .as_ref()
            .unwrap()
            .high_water_units;
        let held = f.hand(depot);
        assert!(
            (held as u32) < high,
            "the shelf is below its high watermark ({held})"
        );
        assert!(
            book.is_restocking(company),
            "a pull that never started has not refilled the shelf"
        );
    }

    #[test]
    fn freight5_a_pull_keeps_a_driver_for_the_depots_waiting_booking() {
        let (mut f, depot, puller, depot_truck) = pull_fixture();
        mine_driver_is_late(&mut f);
        // A booking of the depot's own waits for a worthwhile load. Its driver
        // is the only one at the dock.
        f.ctx.g.write::<CargoBook>().reserve(
            &mut f.ctx.g.write::<Market>(),
            Shipment {
                source: depot,
                destination: f.destination,
                quantity: ItemQuantity {
                    item: Fixture::coal(),
                    units: 1,
                },
                reserved_at: 0,
            },
        );
        f.ctx
            .g
            .write::<Market>()
            .produce(depot.soul, Fixture::coal(), 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert!(
            f.ctx
                .g
                .read::<CargoBook>()
                .manifest_for(depot_truck)
                .is_none(),
            "the driver stays for the booking"
        );
        assert!(matches!(
            f.ctx.g.world().humans[puller].work.as_ref().unwrap().kind,
            WorkKind::Driver { load: None, .. }
        ));
    }

    #[test]
    fn freight5_a_failed_pickup_suspends_the_pickup_leg_and_spares_the_suppliers_bookings() {
        let (mut f, depot, puller, depot_truck) = pull_fixture();
        mine_driver_is_late(&mut f);
        f.update(FREIGHT_MATCH_INTERVAL);
        let load = f.token();
        let mine = f.source;
        // The mine has stock booked for the depot as well, for its own truck.
        let booking = book_coal(&mut f, mine, depot, 8);
        let full = Some(RouterError::ReservingParkingSpot(
            crate::map_dynamic::ParkingReserveError::NoSpotFoundAfterSearch,
        ));
        set_router_of(&mut f, puller, depot_truck, mine.building, full);
        // The mine keeps bays, so the full curb is a bay that is busy: the pull
        // waits for its turn before it gives up.
        let failing = 2 * FREIGHT_MATCH_INTERVAL;
        f.update(failing);
        assert!(f.ctx.g.read::<CargoBook>().loads.contains_key(&load));
        f.update(failing + BAY_WAIT_WINDOW + FREIGHT_MATCH_INTERVAL);
        drain_commands(&mut f);

        let book = f.ctx.g.read::<CargoBook>();
        assert!(!book.loads.contains_key(&load), "the pull gave up");
        assert!(
            book.shipments.contains_key(&booking),
            "the mine's own truck can still bring its booking"
        );
        assert!(book.suspended.contains_key(&(depot, mine)));
        assert!(!book.suspended.contains_key(&(mine, depot)));
        drop(book);

        // The depot does not drive to the mine again while the leg cools down;
        // the mine's own truck delivers.
        depot_driver_arrives(&mut f.ctx.g, puller, depot);
        let home = mine.building;
        f.ctx
            .g
            .world_mut_unchecked()
            .edit_human(f.driver, |human| human.location = Location::Building(home));
        f.update(failing + BAY_WAIT_WINDOW + 2 * FREIGHT_MATCH_INTERVAL);
        let book = f.ctx.g.read::<CargoBook>();
        assert!(book.manifest_for(depot_truck).is_none(), "no second pickup");
        assert_eq!(
            book.manifest_for(f.truck).map(TruckLoad::destination),
            Some(depot.building)
        );
    }

    #[test]
    fn freight5_a_depot_collects_from_a_stocked_producer_without_a_driver() {
        let (mut f, depot, _, depot_truck) = pull_fixture();
        remove_mine_driver(&mut f);
        f.update(FREIGHT_MATCH_INTERVAL);
        let book = f.ctx.g.read::<CargoBook>();
        let load = book
            .manifest_for(depot_truck)
            .expect("the depot collects the mine's coal");
        assert_eq!(
            (load.source(), load.destination(), load.units()),
            (f.source.building, depot.building, depot_policy().capacity)
        );
    }

    #[test]
    fn freight5_stock_booked_at_a_producer_that_lost_its_driver_is_collected() {
        let (mut f, depot, puller, depot_truck) = pull_fixture();
        let capacity = depot_policy().capacity;
        let mine = f.source;
        // Booked while the mine had its driver; the depot's driver is away.
        // The depot's shelf is above its low watermark, so it asks for no more.
        f.ctx
            .g
            .write::<Market>()
            .produce(depot.soul, Fixture::coal(), 40);
        let booking = book_coal(&mut f, mine, depot, capacity);
        let held = f.hand(mine);
        depot_driver_is_away(&mut f, puller);
        remove_mine_driver(&mut f);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert!(
            f.ctx.g.read::<CargoBook>().shipments.contains_key(&booking),
            "the booking outlives the mine's worker"
        );

        depot_driver_arrives(&mut f.ctx.g, puller, depot);
        f.update(2 * FREIGHT_MATCH_INTERVAL);
        let book = f.ctx.g.read::<CargoBook>();
        assert_eq!(
            book.manifest_for(depot_truck).map(TruckLoad::units),
            Some(capacity)
        );
        assert_eq!(f.hand(mine), held, "the stock was debited once");
    }

    /// Removes the mine's driver (or truck) the way the game does: through the
    /// entity's drop hook, with the company still pointing at it.
    fn remove_mine_worker(f: &mut Fixture, truck: bool) {
        use crate::utils::par_command_buffer::ParCommandBuffer;
        if truck {
            f.ctx.g.read::<ParCommandBuffer<VehicleEnt>>().kill(f.truck);
            ParCommandBuffer::<VehicleEnt>::apply(&mut f.ctx.g);
        } else {
            f.ctx.g.read::<ParCommandBuffer<HumanEnt>>().kill(f.driver);
            ParCommandBuffer::<HumanEnt>::apply(&mut f.ctx.g);
        }
    }

    fn booked_mine_loses_its_worker(truck: bool) {
        let (mut f, depot, puller, depot_truck) = pull_fixture();
        let capacity = depot_policy().capacity;
        let mine = f.source;
        // Above the low watermark: a fresh restock would not replace the booking.
        f.ctx
            .g
            .write::<Market>()
            .produce(depot.soul, Fixture::coal(), 40);
        let booking = book_coal(&mut f, mine, depot, capacity);
        depot_driver_is_away(&mut f, puller);
        remove_mine_worker(&mut f, truck);
        assert!(
            f.ctx.g.read::<CargoBook>().shipments.contains_key(&booking),
            "the removal keeps the booking a staffed depot can collect"
        );
        f.update(FREIGHT_MATCH_INTERVAL);
        assert!(f.ctx.g.read::<CargoBook>().shipments.contains_key(&booking));

        depot_driver_arrives(&mut f.ctx.g, puller, depot);
        f.update(2 * FREIGHT_MATCH_INTERVAL);
        assert_eq!(
            f.ctx
                .g
                .read::<CargoBook>()
                .manifest_for(depot_truck)
                .map(TruckLoad::units),
            Some(capacity)
        );
    }

    #[test]
    fn freight6_a_removed_mine_driver_keeps_the_booking_a_depot_collects() {
        booked_mine_loses_its_worker(false);
    }

    #[test]
    fn int_c5_depot_collects_after_the_mine_drivers_death() {
        use crate::souls::demography::{demography_update, Demography};

        for (depot_survives, pickup_open) in [(true, true), (false, true), (true, false)] {
            let (mut f, depot, puller, depot_truck) = pull_fixture();
            let mine = f.source;
            let capacity = depot_policy().capacity;
            f.ctx
                .g
                .write::<Market>()
                .produce(depot.soul, Fixture::coal(), 40);
            let booking = book_coal(&mut f, mine, depot, capacity);
            depot_driver_is_away(&mut f, puller);
            f.at_tick(FREIGHT_MATCH_INTERVAL.next_multiple_of(10));
            if !pickup_open {
                let map = f.ctx.g.map();
                f.ctx.g.write::<CargoBook>().suspend_route(&map, depot, mine, 0);
            }
            {
                let mut demo = f.ctx.g.write::<Demography>();
                demo.departures.insert(f.driver);
                if !depot_survives {
                    demo.departures.insert(puller);
                }
            }
            demography_update(&mut f.ctx.g);
            assert!(f.ctx.g.get(f.driver).is_none());
            assert_eq!(f.ctx.g.get(puller).is_some(), depot_survives);
            let should_collect = depot_survives && pickup_open;
            assert_eq!(
                f.ctx.g.read::<CargoBook>().shipments.contains_key(&booking),
                should_collect,
                "depot survives: {depot_survives}, pickup leg open: {pickup_open}"
            );
            if !should_collect {
                continue;
            }

            depot_driver_arrives(&mut f.ctx.g, puller, depot);
            f.update(2 * FREIGHT_MATCH_INTERVAL);
            let book = f.ctx.g.read::<CargoBook>();
            let load = book.manifest_for(depot_truck).expect("depot collecting the booking");
            assert_eq!(
                (load.source(), load.driver, load.units()),
                (mine.building, puller, capacity)
            );
        }
    }

    #[test]
    fn freight6_a_removed_mine_truck_keeps_the_booking_a_depot_collects() {
        booked_mine_loses_its_worker(true);
    }

    #[test]
    fn freight6_a_removed_mine_driver_still_cancels_what_only_it_could_send() {
        let mut f = Fixture::new();
        let plant = f.destination;
        f.seed(300, 0);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert!(!f.ctx.g.read::<CargoBook>().shipments.is_empty());
        remove_mine_worker(&mut f, false);
        let book = f.ctx.g.read::<CargoBook>();
        assert!(
            book.shipments.values().all(|s| s.destination != plant),
            "a booking for a plant dies with the only driver that could send it"
        );
    }

    #[test]
    fn freight6_a_booking_waits_for_a_depot_only_while_its_pickup_leg_is_open() {
        let (mut f, depot, puller, _) = pull_fixture();
        let capacity = depot_policy().capacity;
        let mine = f.source;
        f.ctx
            .g
            .write::<Market>()
            .produce(depot.soul, Fixture::coal(), 40);
        let booking = book_coal(&mut f, mine, depot, capacity);
        depot_driver_is_away(&mut f, puller);
        remove_mine_driver(&mut f);
        // The depot's trucks gave up on the road to the mine a while ago.
        {
            let map = f.ctx.g.map();
            f.ctx
                .g
                .write::<CargoBook>()
                .suspend_route(&map, depot, mine, 0);
        }
        f.update(FREIGHT_MATCH_INTERVAL);
        let book = f.ctx.g.read::<CargoBook>();
        assert!(
            !book.shipments.contains_key(&booking),
            "nobody can collect it while the leg cools down: the stock is released"
        );
    }

    #[test]
    fn freight7_a_removal_does_not_keep_a_booking_whose_pickup_leg_cools_down() {
        let (mut f, depot, puller, _) = pull_fixture();
        let capacity = depot_policy().capacity;
        let mine = f.source;
        f.ctx
            .g
            .write::<Market>()
            .produce(depot.soul, Fixture::coal(), 40);
        let booking = book_coal(&mut f, mine, depot, capacity);
        depot_driver_is_away(&mut f, puller);
        // The depot's trucks gave up on the road to the mine a while ago.
        {
            let map = f.ctx.g.map();
            let now = f.ctx.g.read::<GameTime>().tick.0;
            f.ctx
                .g
                .write::<CargoBook>()
                .suspend_route(&map, depot, mine, now);
        }
        remove_mine_worker(&mut f, false);
        assert!(
            !f.ctx.g.read::<CargoBook>().shipments.contains_key(&booking),
            "the removal releases what no depot truck can collect while its leg cools down"
        );
    }

    /// A booking brought the depot's shelf to its high watermark, so it stopped
    /// refilling. Whether the depot is refilling once the booking is cancelled.
    fn restocking_after_cancelled_booking(on_hand: i32) -> bool {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        staff_depot(&mut f, depot);
        let SoulID::GoodsCompany(company) = depot.soul else {
            unreachable!()
        };
        let mine = f.source;
        f.seed(200, 0);
        f.ctx
            .g
            .write::<Market>()
            .produce(depot.soul, Fixture::coal(), on_hand);
        let booking = book_coal(&mut f, mine, depot, depot_policy().capacity);
        assert!(!f.ctx.g.read::<CargoBook>().is_restocking(company));
        {
            let (world, resources) = f.ctx.g.world_res();
            let mut book = resources.write::<CargoBook>();
            release(
                &mut book,
                world,
                resources,
                vec![booking],
                Vec::new(),
                Release::Cancelled,
            );
        }
        let restocking = f.ctx.g.read::<CargoBook>().is_restocking(company);
        restocking
    }

    /// Reserves every curb spot a car could take around `building`, as parked
    /// cars would hold them.
    fn fill_the_curb_around(f: &mut Fixture, building: BuildingID) -> Vec<SpotReservation> {
        let map = f.ctx.g.map();
        let door = map.get(building).unwrap().door_pos;
        let mut parking = f.ctx.g.write::<ParkingManagement>();
        let mut held = Vec::new();
        loop {
            let mut work = 1_000_000;
            let (curb, street) = parking.property_curb_candidates(&map, door, &mut work);
            let before = held.len();
            held.extend(
                curb.into_iter()
                    .chain(street)
                    .filter_map(|spot| parking.reserve_exact(spot)),
            );
            while let Ok(spot) = parking.reserve_near(door, &map) {
                held.push(spot);
            }
            if held.len() == before {
                return held;
            }
        }
    }

    /// The mine's driver sets out for the plant in the truck, and the route is
    /// planned: the way the game does it, with the curb as it is.
    fn plan_the_trip_to_the_plant(f: &mut Fixture) -> (Vec<crate::map::ParkingSpotID>, bool) {
        use crate::map_dynamic::routing_changed_system;
        let (truck, plant) = (f.truck, f.destination.building);
        f.ctx.g.world_mut_unchecked().edit_human(f.driver, |human| {
            human.router.use_vehicle(Some(truck));
            human.router.go_to(Destination::Building(plant));
        });
        let (world, resources) = f.ctx.g.world_res();
        routing_changed_system(world, resources);
        let human = &f.ctx.g.world().humans[f.driver];
        let mut parked_at = Vec::new();
        human.router.has_reserved_spot(|spot| {
            parked_at.push(spot);
            false
        });
        let refused = matches!(
            human.router.last_error,
            Some(RouterError::ReservingParkingSpot(
                crate::map_dynamic::ParkingReserveError::NoSpotFoundAfterSearch
            ))
        );
        (parked_at, refused)
    }

    fn fixture_bays_wanted(kind: BuildingKind) -> usize {
        let fleet = match kind {
            BuildingKind::GoodsCompany(id) => id.prototype().n_trucks as usize,
            _ => 0,
        };
        freight_bays_wanted(kind, fleet)
    }

    #[test]
    fn freight8_a_fleet_owner_opens_with_curb_bays_that_cars_cannot_take() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        for company in [f.source, depot] {
            let parking = f.ctx.g.read::<ParkingManagement>();
            let map = f.ctx.g.map();
            let bays = parking.bays_of(company.building).to_vec();
            let wanted = fixture_bays_wanted(map.get(company.building).unwrap().kind);
            assert!(wanted > 0);
            assert_eq!(bays.len(), wanted, "{company:?} holds its bays");
            let door = map.get(company.building).unwrap().door_pos;
            for &bay in &bays {
                let pos = map.parking.get(bay).unwrap().trans.pos;
                assert!(pos.distance(door) <= crate::map_dynamic::BAY_RADIUS);
                assert_eq!(parking.bay_owner(bay), Some(company.building));
                assert!(!parking.is_curb_open(bay), "a bay is not open to a car");
            }
        }
        // A building that only takes freight keeps the curb until a truck is refused.
        let plant = f.destination.building;
        assert!(f
            .ctx
            .g
            .read::<ParkingManagement>()
            .bays_of(plant)
            .is_empty());
        // However many cars come, none of them takes a bay.
        let bays = f
            .ctx
            .g
            .read::<ParkingManagement>()
            .bays_of(depot.building)
            .to_vec();
        let held = fill_the_curb_around(&mut f, depot.building);
        assert!(!held.is_empty());
        let parking = f.ctx.g.read::<ParkingManagement>();
        assert!(bays.iter().all(|&bay| parking.is_spot_free(bay)));
    }

    /// What a bay is for: with the curb full the route to the plant cannot be
    /// planned, the driver stays in the depot and the load is given up. The
    /// plant claims a bay from the cars as the truck is refused, and has it as
    /// the car on it leaves.
    #[test]
    fn freight8_a_plant_refusing_a_truck_claims_a_bay_that_the_next_truck_takes() {
        let mut f = Fixture::new();
        let plant = f.destination.building;
        let mut cars = fill_the_curb_around(&mut f, plant);
        let (parked_at, refused) = plan_the_trip_to_the_plant(&mut f);
        assert!(parked_at.is_empty());
        assert!(refused, "no spot is found after the search");
        let bays = {
            let parking = f.ctx.g.read::<ParkingManagement>();
            let bays = parking.bays_of(plant).to_vec();
            assert_eq!(
                bays.len(),
                1,
                "the plant claimed a bay as the truck was refused"
            );
            assert!(!parking.is_spot_free(bays[0]), "a car is on it");
            bays
        };
        for _ in 0..2 {
            assert!(plan_the_trip_to_the_plant(&mut f).1);
        }
        assert_eq!(f.ctx.g.read::<ParkingManagement>().bays_of(plant), bays);
        let at = cars.iter().position(|spot| spot.id() == bays[0]).unwrap();
        f.ctx.g.write::<ParkingManagement>().free(cars.remove(at));

        let (parked_at, refused) = plan_the_trip_to_the_plant(&mut f);
        assert!(!refused, "the full curb no longer stops the truck");
        assert_eq!(parked_at, bays, "it parks in the plant's bay");
    }

    #[test]
    fn freight8_a_buildings_bays_follow_its_fleet() {
        let wanted =
            |name: &str| fixture_bays_wanted(BuildingKind::GoodsCompany(GoodsCompanyID::new(name)));
        let _loaded = Fixture::new();
        // One bay for a truck calling, one for each of its own that is back.
        assert_eq!(wanted("small-depot"), 3);
        assert_eq!(wanted("large-warehouse"), 4);
        assert_eq!(wanted("coal-mine"), 2);
        assert_eq!(wanted("flour-factory"), 3);
        assert_eq!(
            wanted("coal-power-plant"),
            0,
            "a plant only takes freight in"
        );
        assert_eq!(freight_bays_wanted(BuildingKind::House, 0), 0);
        let eligible = |name: &str| {
            freight_bays_eligible(BuildingKind::GoodsCompany(GoodsCompanyID::new(name)))
        };
        assert!(eligible("coal-power-plant") && eligible("small-depot"));
        assert!(!eligible("school") && !freight_bays_eligible(BuildingKind::House));
    }

    #[test]
    fn freight8_bays_are_given_up_with_their_building_and_replaced_when_covered() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot").building;
        let wanted = fixture_bays_wanted(f.ctx.g.map().get(depot).unwrap().kind);
        let covered = f.ctx.g.read::<ParkingManagement>().bays_of(depot)[0];
        // A driveway covers one of the bays.
        f.ctx.g.write::<ParkingManagement>().mask(covered);
        {
            let map = f.ctx.g.map();
            let mut parking = f.ctx.g.write::<ParkingManagement>();
            assert_eq!(parking.sync_bays(&map, depot, wanted), wanted);
            assert!(!parking.bays_of(depot).contains(&covered), "it is replaced");
            assert_eq!(parking.bay_owner(covered), None);
            // And it is not offered again while covered.
            assert!(parking.reserve_exact(covered).is_none());
        }
        f.ctx.remove_fixture_building(depot);
        let map = f.ctx.g.map();
        let mut parking = f.ctx.g.write::<ParkingManagement>();
        assert_eq!(parking.sync_bays(&map, depot, wanted), 0);
        assert!(parking.bays_of(depot).is_empty());
        parking.prune_bays(&map, f.ctx.g.world(), &f.ctx.g.read::<BuildingInfos>());
        assert!(
            !parking.bays_of(f.source.building).is_empty(),
            "the mine keeps its own"
        );
    }

    #[test]
    fn freight8_a_crowded_curb_is_claimed_and_opens_as_cars_leave() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot").building;
        let wanted = fixture_bays_wanted(f.ctx.g.map().get(depot).unwrap().kind);
        f.ctx.g.write::<ParkingManagement>().release_bays(depot);
        // Cars hold every spot a bay could be.
        let mut held = fill_the_curb_around(&mut f, depot);
        let map = f.ctx.g.map();
        let door = map.get(depot).unwrap().door_pos;
        let mut parking = f.ctx.g.write::<ParkingManagement>();
        assert_eq!(
            parking.sync_bays(&map, depot, wanted),
            wanted,
            "the depot claims the spots nearest its door although cars are on them"
        );
        let bays = parking.bays_of(depot).to_vec();
        assert!(
            parking.reserve_bay(&map, depot, false).is_none(),
            "none is free"
        );
        assert!(bays.iter().all(|&bay| !parking.is_curb_open(bay)));
        // The car on its bay leaves: now the truck has it, and the car cannot return.
        let at = held.iter().position(|spot| spot.id() == bays[0]).unwrap();
        parking.free(held.remove(at));
        assert!(!parking.is_curb_open(bays[0]));
        let spot = parking.reserve_bay(&map, depot, false).expect("a free bay");
        assert_eq!(spot.id(), bays[0]);
        let pos = |id| map.parking.get(id).unwrap().trans.pos;
        assert!(pos(bays[0]).distance(door) <= crate::map_dynamic::BAY_RADIUS);
    }

    #[test]
    fn freight8_a_truck_coming_home_leaves_the_last_free_bay_to_a_truck_calling() {
        let mut f = Fixture::new();
        let mine = f.source.building;
        let map = f.ctx.g.map();
        let mut parking = f.ctx.g.write::<ParkingManagement>();
        let bays = parking.bays_of(mine).to_vec();
        assert_eq!(bays.len(), 2);
        // The mine's own truck is in one bay already: one is free.
        assert_eq!(
            bays.iter()
                .filter(|&&bay| parking.is_spot_free(bay))
                .count(),
            1
        );
        assert!(
            parking.reserve_bay(&map, mine, true).is_none(),
            "the last free bay is not for a truck coming home"
        );
        let visitor = parking
            .reserve_bay(&map, mine, false)
            .expect("the last bay");
        assert!(bays.contains(&visitor.id()));
        assert!(parking.reserve_bay(&map, mine, false).is_none());
    }

    #[test]
    fn bays2_a_failed_factory_startup_releases_its_claims() {
        let mut f = Fixture::new();
        let road = f.ctx.g.map().get(f.source.building).unwrap().connected_road;
        let proto = GoodsCompanyID::new("coal-mine");
        let site = f
            .ctx
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(350.0, 130.0), Vec2::X, 20.0, 20.0),
                BuildingKind::GoodsCompany(proto),
                BuildingGen::CenteredDoor {
                    vertical_factor: 1.0,
                },
                None,
                road,
            )
            .unwrap();
        let _cars = fill_the_curb_around(&mut f, site);
        assert!(company_soul(&mut f.ctx.g, site, proto).is_none());
        assert!(f.ctx.g.read::<ParkingManagement>().bays_of(site).is_empty());
    }

    #[test]
    fn bays2_a_loaded_return_tries_the_curb_before_using_the_last_bay() {
        use crate::map_dynamic::FreightParking;
        let f = Fixture::new();
        let mine = f.source.building;
        let map = f.ctx.g.map();
        let door = map.get(mine).unwrap().door_pos;
        let mut parking = f.ctx.g.write::<ParkingManagement>();
        let curb = parking
            .reserve_freight_curb(&map, mine, door, None, FreightParking::PriorityReturn)
            .unwrap();
        assert_eq!(parking.bay_owner(curb.id()), None);
        let _held: Vec<_> = std::iter::from_fn(|| parking.reserve_near(door, &map).ok()).collect();
        assert!(parking
            .reserve_freight_curb(&map, mine, door, None, FreightParking::EmptyReturn)
            .is_err());
        let bay = parking
            .reserve_freight_curb(&map, mine, door, None, FreightParking::PriorityReturn)
            .unwrap();
        assert_eq!(parking.bay_owner(bay.id()), Some(mine));
    }

    #[test]
    fn bays2_a_startup_truck_can_take_the_only_free_bay() {
        let mut f = Fixture::new();
        let mine = f.source.building;
        let map = f.ctx.g.map();
        let door = map.get(mine).unwrap().door_pos;
        let mut parking = f.ctx.g.write::<ParkingManagement>();
        let _held: Vec<_> = std::iter::from_fn(|| parking.reserve_near(door, &map).ok()).collect();
        let last = parking
            .bays_of(mine)
            .iter()
            .copied()
            .find(|&spot| parking.is_spot_free(spot))
            .unwrap();
        drop((parking, map));
        let truck = crate::transportation::spawn_parked_truck(&mut f.ctx.g, mine, door)
            .expect("startup can take the last bay after the curb is exhausted");
        assert!(matches!(&f.ctx.g.world().vehicles[truck].vehicle.state,
            VehicleState::Parked(spot) if spot.id() == last));
    }

    #[test]
    fn bays2_a_driver_at_the_recipient_cannot_unload_a_truck_still_at_the_source() {
        let mut f = Fixture::new();
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        let id = f.token();
        let (driver, truck, at) = (f.driver, f.truck, f.destination.building);
        f.ctx
            .g
            .write::<CargoBook>()
            .loads
            .get_mut(&id)
            .unwrap()
            .used_truck = true;
        f.ctx.g.world_mut_unchecked().edit_human(driver, |human| {
            human.location = Location::Building(at);
            human.router.use_vehicle(Some(truck));
        });
        assert_eq!(
            complete_delivery(&mut f.ctx.g, id, driver, truck, at),
            Err(DeliveryRejection::TruckNotParked),
        );
        park_load_at(&mut f, driver, truck, at);
        assert!(complete_delivery(&mut f.ctx.g, id, driver, truck, at).is_ok());
    }

    #[test]
    fn bays2_an_idle_depot_truck_records_a_missed_departure_until_covered() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        let (driver, _) = staff_depot(&mut f, depot);
        let SoulID::GoodsCompany(company) = depot.soul else {
            unreachable!()
        };
        f.seed(0, 1);
        f.ctx
            .g
            .write::<Market>()
            .produce(depot.soul, Fixture::coal(), 16);
        let plant = f.destination;
        book_coal(&mut f, depot, plant, 16);

        depot_driver_is_away(&mut f, driver);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(
            f.ctx.g.read::<CargoBook>().depot_departures(company),
            DepotDepartures {
                dispatched: 0,
                missed_with_idle_truck: 1
            }
        );

        f.ctx.g.world_mut_unchecked().edit_human(driver, |human| {
            human.location = Location::Building(depot.building);
        });
        f.update(2 * FREIGHT_MATCH_INTERVAL);
        assert_eq!(
            f.ctx.g.read::<CargoBook>().depot_departures(company),
            DepotDepartures {
                dispatched: 1,
                missed_with_idle_truck: 1
            }
        );
    }

    #[test]
    fn bays2_boarding_then_losing_the_decision_does_not_collect_cargo() {
        let (mut f, _, driver, truck) = pull_fixture();
        mine_driver_is_late(&mut f);
        f.update(FREIGHT_MATCH_INTERVAL);
        let id = f.token();
        f.ctx.g.world_mut_unchecked().edit_human(driver, |human| {
            human.location = Location::Vehicle(truck);
            human.router.use_vehicle(Some(truck));
            human.decision.kind = crate::souls::human::HumanDecisionKind::Yield;
        });
        f.ctx
            .g
            .write::<CargoBook>()
            .loads
            .get_mut(&id)
            .unwrap()
            .used_truck = true;
        assert!(!f.ctx.g.read::<CargoBook>().loads[&id].picked_up());
    }

    #[test]
    fn freight8_a_building_whose_bays_are_all_busy_claims_one_more_for_a_truck_calling() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot").building;
        let map = f.ctx.g.map();
        let door = map.get(depot).unwrap().door_pos;
        let wanted = fixture_bays_wanted(map.get(depot).unwrap().kind);
        let mut parking = f.ctx.g.write::<ParkingManagement>();
        let base = parking.bays_of(depot).to_vec();
        assert_eq!(base.len(), wanted);
        // Trucks hold every bay.
        let mut trucks: Vec<_> = (0..wanted)
            .map(|_| parking.reserve_bay(&map, depot, false).unwrap())
            .collect();
        assert!(parking.reserve_bay(&map, depot, false).is_none());

        // A truck coming home goes to the curb instead of making the depot claim more.
        let home = parking
            .reserve_freight_curb(
                &map,
                depot,
                door,
                None,
                crate::map_dynamic::FreightParking::EmptyReturn,
            )
            .unwrap();
        assert_eq!(parking.bays_of(depot).len(), wanted);
        assert_eq!(parking.bay_owner(home.id()), None);

        // Trucks calling make it claim one more each, up to a few.
        for extra in 1..=2 {
            let spot = parking
                .reserve_freight_curb(
                    &map,
                    depot,
                    door,
                    None,
                    crate::map_dynamic::FreightParking::Visitor,
                )
                .unwrap();
            assert_eq!(
                parking.bay_owner(spot.id()),
                Some(depot),
                "extra bay {extra}"
            );
            assert!(!base.contains(&spot.id()));
            assert_eq!(parking.bays_of(depot).len(), wanted + extra);
            trucks.push(spot);
        }
        let curb = parking
            .reserve_freight_curb(
                &map,
                depot,
                door,
                None,
                crate::map_dynamic::FreightParking::Visitor,
            )
            .unwrap();
        assert_eq!(
            parking.bay_owner(curb.id()),
            None,
            "no more than a few extra"
        );
        assert_eq!(parking.bays_of(depot).len(), wanted + 2);

        // The audit keeps what was claimed, and a truck leaving frees its bay.
        assert_eq!(parking.sync_bays(&map, depot, wanted), wanted + 2);
        let leaves = trucks.pop().unwrap();
        let spot = leaves.id();
        parking.free(leaves);
        assert_eq!(parking.reserve_bay(&map, depot, false).unwrap().id(), spot);
    }

    #[test]
    fn freight8_bays_are_saved_after_the_service_curb_and_old_saves_load() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot").building;
        let parking = f.ctx.g.read::<ParkingManagement>();
        let mine = f.source.building;
        assert!(!parking.bays_of(mine).is_empty() && !parking.bays_of(depot).is_empty());
        let mut with_bays = Vec::new();
        parking.save(&mut with_bays).unwrap();
        let loaded = ParkingManagement::load(&with_bays).unwrap();
        for building in [mine, depot] {
            assert_eq!(loaded.bays_of(building), parking.bays_of(building));
            for &bay in loaded.bays_of(building) {
                assert_eq!(loaded.bay_owner(bay), Some(building));
            }
        }
        let mut again = Vec::new();
        loaded.save(&mut again).unwrap();
        assert_eq!(again, with_bays);
        drop(parking);

        // Without bays the payload is what it was before bays existed, and a
        // payload with bays only adds to it.
        let mut empty = f.ctx.g.write::<ParkingManagement>();
        empty.release_bays(mine);
        empty.release_bays(depot);
        let mut legacy = Vec::new();
        empty.save(&mut legacy).unwrap();
        assert!(with_bays.starts_with(&legacy));
        assert!(with_bays.len() > legacy.len());
        let old = ParkingManagement::load(&legacy).unwrap();
        assert!(old.bays_of(mine).is_empty() && old.bays_of(depot).is_empty());

        // A spot cannot be the bay of two buildings, and nothing trails.
        let spot = loaded.bays_of(depot)[0];
        let duplicated = BTreeMap::from([(mine, vec![spot]), (depot, vec![spot])]);
        let mut bad = legacy.clone();
        Bincode::encode_writer(&duplicated, &mut bad).unwrap();
        assert!(ParkingManagement::load(&bad).is_err());
        let mut trailing = with_bays.clone();
        trailing.push(0);
        assert!(ParkingManagement::load(&trailing).is_err());
    }

    #[test]
    fn bays2_a_refusal_bay_releases_after_its_saved_idle_period() {
        let mut f = Fixture::new();
        let plant = f.destination.building;
        let _cars = fill_the_curb_around(&mut f, plant);
        assert!(plan_the_trip_to_the_plant(&mut f).1);
        let map = f.ctx.g.map();
        let mut parking = f.ctx.g.write::<ParkingManagement>();
        let spot = parking.bays_of(plant)[0];
        let now = TICKS_PER_HOUR;
        assert_eq!(parking.sync_bays_at(&map, plant, 0, Some(now)), 1);
        let mut saved = Vec::new();
        parking.save(&mut saved).unwrap();
        let mut restored = ParkingManagement::load(&saved).unwrap();
        assert_eq!(
            restored.sync_bays_at(&map, plant, 0, Some(now + TICKS_PER_HOUR)),
            0
        );
        assert_eq!(restored.bay_owner(spot), None);
    }

    #[test]
    fn bays2_the_snapshot_rejects_an_unrelated_spot_and_a_missing_owner() {
        let f = Fixture::new();
        let map = f.ctx.g.map();
        let mine = f.source.building;
        let spot = f.ctx.g.read::<ParkingManagement>().bays_of(mine)[0];
        let mut legacy = Vec::new();
        ParkingManagement::default().save(&mut legacy).unwrap();
        for building in [BuildingID::default(), f.destination.building] {
            let mut corrupted = legacy.clone();
            Bincode::encode_writer(&BTreeMap::from([(building, vec![spot])]), &mut corrupted)
                .unwrap();
            let mut parking = ParkingManagement::load(&corrupted).unwrap();
            assert!(parking
                .validate_bays(&map, f.ctx.g.world(), &f.ctx.g.read::<BuildingInfos>(), 0,)
                .is_err());
        }
    }

    #[test]
    fn bays2_a_road_edit_reanchors_an_owned_bay_that_still_exists() {
        let mut f = Fixture::with_road_loop("coal-mine", "coal-power-plant", true, 250.0);
        let mine = f.source.building;
        let original = f.ctx.g.read::<ParkingManagement>().bays_of(mine)[0];
        assert!(matches!(&f.ctx.g.world().vehicles[f.truck].vehicle.state,
            VehicleState::Parked(spot) if spot.id() == original));
        let south = road_along(&f, None, Some(250.0));
        let east = road_along(&f, Some(500.0), None);
        let west = road_along(&f, Some(100.0), None);
        {
            let mut map = f.ctx.g.map_mut();
            map.remove_road(east).unwrap();
            map.remove_road(west).unwrap();
            // The door's road association follows its new frontage.
            map.buildings[mine].connected_road = Some(south);
            assert!(map.parking.get(original).is_some());
        }
        on_topology_changed(&mut f.ctx.g);
        let map = f.ctx.g.map();
        let parking = f.ctx.g.read::<ParkingManagement>();
        assert!(parking.bay_owner(original).is_none());
        assert!(!parking.bays_of(mine).is_empty());
        assert!(parking.bays_of(mine).iter().all(|&spot| {
            let lane = map.parking_to_drive(spot).unwrap();
            map.get(lane).unwrap().parent == south
        }));
        let VehicleState::Parked(truck_bay) = &f.ctx.g.world().vehicles[f.truck].vehicle.state else {
            panic!("the truck should move to a bay on the new frontage");
        };
        assert_eq!(parking.bay_owner(truck_bay.id()), Some(mine));
    }

    #[test]
    fn freight8_a_building_without_bays_claims_them_in_its_hourly_audit() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot").building;
        let mine = f.source.building;
        let mut parking = f.ctx.g.write::<ParkingManagement>();
        parking.release_bays(mine);
        parking.release_bays(depot);
        drop(parking);
        for round in 1..=BAY_AUDIT_INTERVAL / FREIGHT_MATCH_INTERVAL {
            f.update(round * FREIGHT_MATCH_INTERVAL);
        }
        let parking = f.ctx.g.read::<ParkingManagement>();
        assert!(!parking.bays_of(mine).is_empty());
        assert!(!parking.bays_of(depot).is_empty());
        // A plant that only takes freight keeps the curb until a truck is refused.
        assert!(parking.bays_of(f.destination.building).is_empty());
    }

    #[test]
    fn freight8_an_empty_truck_comes_home_to_a_bay_of_its_depot() {
        let mut f = Fixture::new();
        let (driver, truck, mine) = (f.driver, f.truck, f.source.building);
        let door = f.ctx.g.map().get(mine).unwrap().door_pos;
        // The truck set out from its bay and is back at the door.
        let parked = {
            let vehicle = &mut f.ctx.g.world_mut_unchecked().vehicles[truck];
            vehicle.trans.pos = door;
            std::mem::replace(&mut vehicle.vehicle.state, VehicleState::Driving)
        };
        let VehicleState::Parked(bay) = parked else {
            panic!("the mine's truck opened parked in its bay: {parked:?}");
        };
        assert_eq!(
            f.ctx.g.read::<ParkingManagement>().bay_owner(bay.id()),
            Some(mine)
        );
        f.ctx.g.write::<ParkingManagement>().free(bay);
        crate::souls::lifecycle::recover_empty_truck(&mut f.ctx.g, driver, truck);
        let vehicle = &f.ctx.g.world().vehicles[truck];
        let VehicleState::ReturningToDepot { spot, .. } = &vehicle.vehicle.state else {
            panic!(
                "the truck heads for a spot at its depot: {:?}",
                vehicle.vehicle.state
            );
        };
        let parking = f.ctx.g.read::<ParkingManagement>();
        assert_eq!(parking.bay_owner(spot.id()), Some(mine));
        drop(parking);
        f.ctx.g.set_info_observation(true);
        let resumed = p12_resume_manifest(&f.ctx.g);
        for sim in [&f.ctx.g, &resumed] {
            let page = p12_live_manifest(sim, truck);
            assert_eq!(page.status, ReadStatus::Ready);
            assert_eq!(page.state, ManifestState::EmptyReturn);
            assert_eq!(page.destination, Some(mine));
            assert!(page.items.is_empty());
        }
    }

    #[test]
    fn freight7_a_booking_cancelled_later_leaves_the_depot_restocking() {
        // 40 held + 16 booked reaches the high watermark of 48; without the
        // booking the shelf is short of it.
        assert!(
            restocking_after_cancelled_booking(40),
            "the shelf fell back below its high watermark"
        );
    }

    #[test]
    fn bays2_a_cancelled_booking_rearms_after_intervening_sales() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        let (driver, _) = staff_depot(&mut f, depot);
        let SoulID::GoodsCompany(company) = depot.soul else {
            unreachable!()
        };
        f.seed(16, 240);
        f.ctx
            .g
            .write::<Market>()
            .produce(depot.soul, Fixture::coal(), 40);
        let mine = f.source;
        let booking = book_coal(&mut f, mine, depot, 16);
        f.ctx.g.write::<CargoBook>().restocking.insert(company);
        mine_driver_is_late(&mut f);
        depot_driver_is_away(&mut f, driver);
        f.update(FREIGHT_MATCH_INTERVAL);
        {
            let book = f.ctx.g.read::<CargoBook>();
            assert!(!book.is_restocking(company));
            assert!(book.shipments.contains_key(&booking));
        }
        f.ctx
            .g
            .write::<Market>()
            .produce(depot.soul, Fixture::coal(), -12);
        let (world, resources) = f.ctx.g.world_res();
        let mut book = resources.write::<CargoBook>();
        release(
            &mut book,
            world,
            resources,
            vec![booking],
            Vec::new(),
            Release::Cancelled,
        );
        assert!(book.is_restocking(company));
    }

    #[test]
    fn freight7_a_cancelled_booking_does_not_rearm_a_depot_that_stays_full() {
        // 56 held is above the mark with or without the booking.
        assert!(!restocking_after_cancelled_booking(56));
        // 20 held + 16 booked never reached it, so the booking was not what
        // stopped the refill.
        assert!(!restocking_after_cancelled_booking(20));
    }

    #[test]
    fn freight6_a_pull_that_finds_no_driver_gives_back_the_stock_and_the_tracked_bookings() {
        let (mut f, depot, puller, _) = pull_fixture();
        depot_driver_is_away(&mut f, puller);
        let mine = f.source;
        let units = depot_policy().capacity;
        let held = f.hand(mine);
        // A booking the pull has already taken its units from.
        let booking = ShipmentId(7);
        {
            let mut book = f.ctx.g.write::<CargoBook>();
            book.road_freight_tracking
                .shipments
                .insert(booking, RoadShipmentProgress::default());
            book.next_id = 8;
        }
        f.ctx
            .g
            .write::<Market>()
            .produce(mine.soul, Fixture::coal(), -(units as i32));
        let trip = PullTrip {
            trip_ticks: 100,
            restocking: false,
            items: BTreeMap::from([(Fixture::coal(), units)]),
            portions: vec![(booking, units)],
        };
        let (world, resources) = f.ctx.g.world_res();
        let mut book = resources.write::<CargoBook>();
        start_pulls(
            &mut book,
            world,
            resources,
            FREIGHT_MATCH_INTERVAL,
            &BTreeSet::new(),
            vec![PullOrder {
                depot,
                source: mine,
                trip,
            }],
        );
        let progress = book.road_shipment_progress(booking).unwrap();
        assert!(progress.cancelled, "the booking is not left open for ever");
        assert!(book.loads.is_empty());
        drop(book);
        assert_eq!(f.hand(mine), held, "the supplier has its stock back");
    }

    #[test]
    fn freight5_routine_orders_leave_the_surplus_departure_when_a_driver_cannot_depart() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        warehouse_driver(&mut f, depot);
        // A second driver whose shift ends before the cutoff has no window.
        add_driver(&mut f, RecTimeInterval::new((8, 0), (8, 3)));
        let capacity = mine_policy().capacity;
        f.seed(300, 0);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(
            incoming(&f, f.destination.building, Fixture::coal()),
            DEPARTURES_PER_DRIVER * capacity,
            "one usable driver keeps two routine departures"
        );
        assert_eq!(incoming(&f, depot.building, Fixture::coal()), capacity);
    }

    #[test]
    fn freight6_a_short_driver_window_still_leaves_the_surplus_departure() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        let capacity = 10;
        let trip_ticks = 200;
        let window = |shift_end, departures| DriverWindow {
            ready_at: 0,
            shift_end,
            departures,
        };
        // One driver can set out three times. The other can set out once: a
        // second trip would return after the cutoff. Four trips in all.
        let mut queue = DepartureQueue {
            capacity,
            windows: vec![
                window(100 * DEPARTURE_CUTOFF, 3),
                window(DEPARTURE_CUTOFF + trip_ticks / 2, 3),
            ],
            queued: BTreeMap::new(),
            queued_departures: 0,
            queued_surplus: 0,
        };
        assert_eq!(queue.usable_windows(), 2);
        let order = DepartureOrder {
            routine: true,
            oldest: ShipmentId(0),
        };
        // Two drivers keep four routine departures, but only three of the four
        // that exist are theirs: the last one is the surplus departure.
        let routine = queue.reserve(
            f.destination,
            10 * capacity,
            trip_ticks,
            order,
            false,
            false,
        );
        assert_eq!(routine, Some(3 * capacity), "recipes take three of four");
        let surplus = queue.reserve(depot, capacity, trip_ticks, order, false, true);
        assert_eq!(surplus, Some(capacity), "the fourth goes to the depot");
    }

    /// Two windows with four departures in all: three for recipes, one surplus.
    fn three_plus_one_queue(capacity: u32, trip_ticks: u64) -> DepartureQueue {
        let window = |shift_end, departures| DriverWindow {
            ready_at: 0,
            shift_end,
            departures,
        };
        DepartureQueue {
            capacity,
            windows: vec![
                window(100 * DEPARTURE_CUTOFF, 3),
                window(DEPARTURE_CUTOFF + trip_ticks / 2, 3),
            ],
            queued: BTreeMap::new(),
            queued_departures: 0,
            queued_surplus: 0,
        }
    }

    /// A stocked-out recipe's order is not a routine one: it may take the
    /// last real departure, but only one truckload of it, and a routine order
    /// never can. The depot's surplus departure waits for the next planning
    /// round, and the refusal it hears sends its supplier's fleet growing.
    #[test]
    fn freight7_an_urgent_route_may_take_the_surplus_departure_but_a_routine_one_may_not() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        let (capacity, trip_ticks) = (10, 200);
        let routine = DepartureOrder {
            routine: true,
            oldest: ShipmentId(0),
        };
        let urgent = DepartureOrder {
            routine: false,
            oldest: ShipmentId(1),
        };
        let later = |id| DepartureOrder {
            routine: true,
            oldest: ShipmentId(id),
        };

        let mut queue = three_plus_one_queue(capacity, trip_ticks);
        let first = queue.reserve(
            f.destination,
            10 * capacity,
            trip_ticks,
            routine,
            false,
            false,
        );
        assert_eq!(first, Some(3 * capacity));
        let second = queue.reserve(f.source, capacity, trip_ticks, later(2), false, false);
        assert_eq!(second, None, "the fourth departure is not a recipe's");
        assert_eq!(
            queue.reserve(f.source, 10 * capacity, trip_ticks, urgent, true, false),
            Some(capacity),
            "an urgent order takes it, one truckload"
        );
        assert_eq!(
            queue.reserve(depot, capacity, trip_ticks, later(3), false, true),
            None,
            "the depot's departure was the last one"
        );

        // Booked before the urgent order, the depot's departure is still
        // pushed back: an urgent route goes ahead of every routine one.
        let mut queue = three_plus_one_queue(capacity, trip_ticks);
        queue.reserve(
            f.destination,
            10 * capacity,
            trip_ticks,
            routine,
            false,
            false,
        );
        assert_eq!(
            queue.reserve(depot, capacity, trip_ticks, later(2), false, true),
            Some(capacity)
        );
        assert_eq!(
            queue.reserve(f.source, capacity, trip_ticks, urgent, true, false),
            Some(capacity)
        );
    }

    #[test]
    fn freight5_a_booking_the_time_planner_refuses_counts_as_a_capacity_refusal() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        let (puller, _) = staff_depot(&mut f, depot);
        depot_driver_is_away(&mut f, puller);
        // One departure fits before the shift ends.
        f.ctx.g.world_mut_unchecked().edit_human(f.driver, |human| {
            human.work.as_mut().unwrap().work_inter = RecTimeInterval::new((8, 0), (8, 10));
        });
        f.seed(300, 0);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(
            incoming(&f, f.destination.building, Fixture::coal()),
            mine_policy().capacity
        );
        let book = f.ctx.g.read::<CargoBook>();
        assert_eq!(incoming(&f, depot.building, Fixture::coal()), 0);
        assert!(book.truck_starved.contains(&depot), "the inspector hears");
        assert!(book.source_starved.contains(&f.source), "fleet growth hears");
    }

    #[test]
    fn freight5_a_pull_has_a_window_for_the_round_trip() {
        let (mut f, _, puller, _) = pull_fixture();
        mine_driver_is_late(&mut f);
        // The depot's driver is off the dock; the truck is on the road.
        f.update(FREIGHT_MATCH_INTERVAL);
        let load = f.token();
        f.ctx
            .g
            .world_mut_unchecked()
            .edit_human(puller, |human| human.location = Location::Outside);
        f.update(FREIGHT_MATCH_INTERVAL + DELIVERY_EXPIRY);
        assert!(
            f.ctx.g.read::<CargoBook>().loads.contains_key(&load),
            "the way out has used one window; the way back has its own"
        );
        f.update(FREIGHT_MATCH_INTERVAL + 2 * DELIVERY_EXPIRY);
        assert!(!f.ctx.g.read::<CargoBook>().loads.contains_key(&load));
    }

    #[test]
    fn freight5_a_pulling_truck_keeps_its_depots_departure_windows_busy() {
        let (mut f, depot, _, _) = pull_fixture();
        mine_driver_is_late(&mut f);
        f.update(FREIGHT_MATCH_INTERVAL);
        let SoulID::GoodsCompany(company) = depot.soul else {
            unreachable!()
        };
        let (world, resources) = f.ctx.g.world_res();
        let mut book = resources.write::<CargoBook>();
        let map = resources.read::<Map>();
        let time = resources.read::<GameTime>();
        let expected = round_trip_ticks(&mut book.routes, &map, depot, f.source).unwrap();
        let queues = departure_queues(
            &mut book,
            world,
            &map,
            &time,
            FREIGHT_MATCH_INTERVAL,
            Vec::new(),
            std::iter::once((company, depot, depot_policy())),
        );
        // The truck is away for the trip to the supplier and back, not for the
        // time the depot's own deliveries would take.
        assert_eq!(queues[&depot].windows[0].ready_at, expected);
    }

    #[test]
    fn freight5_a_driver_walking_in_late_unloads_within_the_grace() {
        let mut f = Fixture::new();
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        let (driver, truck, at) = (f.driver, f.truck, f.destination.building);
        let token = f.token();
        f.ctx
            .g
            .write::<CargoBook>()
            .loads
            .get_mut(&token)
            .unwrap()
            .used_truck = true;
        {
            let human = &mut f.ctx.g.world_mut_unchecked().humans[driver];
            human.location = Location::Building(at);
            human.router.use_vehicle(Some(truck));
        }
        f.at_tick(FREIGHT_MATCH_INTERVAL + DELIVERY_EXPIRY + WALKING_GRACE);
        assert!(matches!(
            complete_delivery(&mut f.ctx.g, token, driver, truck, at),
            Err(DeliveryRejection::Expired)
        ));
        // After the usual window, the walk to the door still unloads.
        f.at_tick(FREIGHT_MATCH_INTERVAL + DELIVERY_EXPIRY + WALKING_GRACE - 1);
        park_load_at(&mut f, driver, truck, at);
        assert!(complete_delivery(&mut f.ctx.g, token, driver, truck, at).is_ok());
    }

    #[test]
    fn freight5_a_pulled_load_survives_its_supplier_once_it_is_collected() {
        let (mut f, depot, puller, depot_truck) = pull_fixture();
        mine_driver_is_late(&mut f);
        f.update(FREIGHT_MATCH_INTERVAL);
        let load = f.token();
        // The truck has collected and heads home.
        f.ctx.g.write::<CargoBook>().loads.get_mut(&load).unwrap().used_truck = true;
        f.ctx.g.world_mut_unchecked().edit_human(puller, |human| {
            human.location = Location::Outside;
            human.router.use_vehicle(Some(depot_truck));
            human.router.target_dest = Some(Destination::Building(depot.building));
        });
        let mine = f.source.building;
        park_load_at(&mut f, puller, depot_truck, mine);
        f.ctx.remove_fixture_building(f.source.building);
        f.update(2 * FREIGHT_MATCH_INTERVAL);
        assert!(
            f.ctx.g.read::<CargoBook>().loads.contains_key(&load),
            "the coal is on the truck"
        );

        f.ctx
            .g
            .world_mut_unchecked()
            .edit_human(puller, |human| {
                human.location = Location::Building(depot.building)
            });
        park_load_at(&mut f, puller, depot_truck, depot.building);
        assert!(
            complete_delivery(&mut f.ctx.g, load, puller, depot_truck, depot.building).is_ok()
        );
        assert_eq!(f.hand(depot), depot_policy().capacity as i32);
    }

    /// The pull's truck is parked at the mine and its driver walks to the door:
    /// `Collect` is done, and the decision that heads for the depot has not run.
    fn truck_parked_at_the_supplier(f: &mut Fixture, puller: HumanID, truck: VehicleID) {
        let mine = f.source.building;
        park_load_at(f, puller, truck, mine);
        f.ctx.g.world_mut_unchecked().edit_human(puller, |human| {
            human.location = Location::Outside;
            human.router.use_vehicle(Some(truck));
            human.router.set_test_route(
                Destination::Building(mine),
                vec![
                    RoutingStep::WalkTo(vec3(0.0, 0.0, 0.0)),
                    RoutingStep::GetInBuilding(mine),
                ],
            );
        });
    }

    #[test]
    fn freight6_a_pulled_load_survives_its_supplier_between_collect_and_the_return() {
        use crate::souls::human::{update_decision_system, HumanDecisionKind::*};
        let (mut f, depot, puller, depot_truck) = pull_fixture();
        mine_driver_is_late(&mut f);
        f.update(FREIGHT_MATCH_INTERVAL);
        let load = f.token();
        f.ctx
            .g
            .write::<CargoBook>()
            .loads
            .get_mut(&load)
            .unwrap()
            .used_truck = true;
        truck_parked_at_the_supplier(&mut f, puller, depot_truck);
        let (mine, back) = (f.source.building, depot.building);
        f.ctx.g.world_mut_unchecked().edit_human(puller, |human| {
            human.decision.kind =
                MultiStack(vec![GoTo(Destination::Building(back)), Collect(mine)]);
            human.decision.wait = 0;
        });
        // `Collect` completes with the truck parked; the way back is the next
        // decision, and the route still leads to the mine until then.
        let (world, resources) = f.ctx.g.world_res();
        update_decision_system(world, resources);
        let human = &f.ctx.g.world().humans[puller];
        assert!(matches!(&human.decision.kind, MultiStack(steps) if steps.len() == 1));
        assert_eq!(human.router.target_dest, Some(Destination::Building(mine)));

        f.ctx.remove_fixture_building(mine);
        f.update(2 * FREIGHT_MATCH_INTERVAL);
        assert!(
            f.ctx.g.read::<CargoBook>().loads.contains_key(&load),
            "the coal is aboard once the truck has parked at the mine"
        );
        f.ctx.g.world_mut_unchecked().edit_human(puller, |human| {
            human.location = Location::Building(depot.building)
        });
        park_load_at(&mut f, puller, depot_truck, depot.building);
        assert!(complete_delivery(&mut f.ctx.g, load, puller, depot_truck, depot.building).is_ok());
    }

    #[test]
    fn freight7_the_driver_brings_the_collected_load_home_after_its_supplier_is_demolished() {
        use crate::souls::human::{update_decision_system, HumanDecisionKind::*};
        let (mut f, depot, puller, depot_truck) = pull_fixture();
        mine_driver_is_late(&mut f);
        f.update(FREIGHT_MATCH_INTERVAL);
        let load = f.token();
        f.ctx
            .g
            .write::<CargoBook>()
            .loads
            .get_mut(&load)
            .unwrap()
            .used_truck = true;
        truck_parked_at_the_supplier(&mut f, puller, depot_truck);
        let (mine, back) = (f.source.building, depot.building);
        let car = f.ctx.g.world().humans[puller].router.personal_car;
        f.ctx.g.world_mut_unchecked().edit_human(puller, |human| {
            human.decision.kind = MultiStack(vec![
                SetVehicle(car),
                DeliverLoad {
                    destination: back,
                    load,
                },
                GoTo(Destination::Building(back)),
                Collect(mine),
            ]);
            human.decision.wait = 0;
        });
        let (world, resources) = f.ctx.g.world_res();
        update_decision_system(world, resources);

        f.ctx.remove_fixture_building(mine);

        // Cleanup took the route to the demolished supplier, not the way home.
        let human = &f.ctx.g.world().humans[puller];
        assert!(
            human.decision.kind.references_load(load),
            "the unload is still the driver's next job: {:?}",
            human.decision.kind
        );
        assert!(
            human
                .decision
                .kind
                .references_any_building(|site| site == back),
            "so is the drive back to the depot: {:?}",
            human.decision.kind
        );
        assert_eq!(human.router.selected_vehicle(), Some(depot_truck));

        // The driver goes on through ordinary decision updates and, once the
        // truck is back and parked at the depot, unloads.
        for _ in 0..3 {
            f.ctx.g.world_mut_unchecked().edit_human(puller, |human| {
                human.decision.wait = 0;
            });
            let (world, resources) = f.ctx.g.world_res();
            update_decision_system(world, resources);
        }
        let human = &f.ctx.g.world().humans[puller];
        assert_eq!(
            human.router.target_dest,
            Some(Destination::Building(back)),
            "the driver heads for the depot again"
        );
        f.ctx.g.world_mut_unchecked().edit_human(puller, |human| {
            human.location = Location::Building(back);
        });
        park_load_at(&mut f, puller, depot_truck, back);
        for _ in 0..3 {
            f.ctx.g.world_mut_unchecked().edit_human(puller, |human| {
                human.decision.wait = 0;
                // Arrival: the trip to the depot is over.
                human
                    .router
                    .set_test_route(Destination::Building(back), Vec::new());
            });
            let (world, resources) = f.ctx.g.world_res();
            update_decision_system(world, resources);
            crate::utils::scheduler::drain_commands(&mut f.ctx.g);
        }
        assert!(
            !f.ctx.g.read::<CargoBook>().loads.contains_key(&load),
            "the load was unloaded, not released"
        );
        assert_eq!(f.hand(depot), depot_policy().capacity as i32);
    }

    #[test]
    fn freight6_a_pulled_load_is_lost_with_its_supplier_while_the_truck_is_still_driving() {
        let (mut f, depot, puller, depot_truck) = pull_fixture();
        mine_driver_is_late(&mut f);
        f.update(FREIGHT_MATCH_INTERVAL);
        let load = f.token();
        f.ctx
            .g
            .write::<CargoBook>()
            .loads
            .get_mut(&load)
            .unwrap()
            .used_truck = true;
        // Still on the road: `Collect` has a drive left before it completes.
        let (mine, back) = (f.source.building, depot.building);
        f.ctx.g.world_mut_unchecked().edit_human(puller, |human| {
            human.decision.kind = crate::souls::human::HumanDecisionKind::MultiStack(vec![
                crate::souls::human::HumanDecisionKind::GoTo(Destination::Building(back)),
                crate::souls::human::HumanDecisionKind::Collect(mine),
            ]);
            human.location = Location::Outside;
            human.router.use_vehicle(Some(depot_truck));
            human.router.set_test_route(
                Destination::Building(mine),
                vec![
                    RoutingStep::DriveTo(depot_truck, vec3(0.0, 0.0, 0.0)),
                    RoutingStep::Park(depot_truck, None),
                    RoutingStep::GetOutVehicle(depot_truck),
                    RoutingStep::WalkTo(vec3(0.0, 0.0, 0.0)),
                ],
            );
        });
        f.ctx.remove_fixture_building(f.source.building);
        f.update(2 * FREIGHT_MATCH_INTERVAL);
        assert!(
            !f.ctx.g.read::<CargoBook>().loads.contains_key(&load),
            "nothing was collected yet"
        );
    }

    #[test]
    fn freight5_a_depot_names_what_blocks_its_exports() {
        let mut f = Fixture::new();
        let terminal = station(&mut f, true);
        let depot = warehouse(&mut f, "small-depot");
        let SoulID::GoodsCompany(depot_id) = depot.soul else {
            unreachable!()
        };
        let access = |f: &Fixture| f.ctx.g.read::<CargoBook>().export_access(depot_id);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(
            access(&f),
            Some(ExportAccess::Blocked(ExportBlocker::NoDriver)),
            "the terminal accepts exports, but nobody drives the depot's trucks"
        );

        staff_depot(&mut f, depot);
        f.ctx.apply(&[WorldCommand::SetWarehousePolicy {
            building: depot.building,
            policy: WarehousePolicy::ReserveLocally,
        }]);
        f.update(2 * FREIGHT_MATCH_INTERVAL);
        assert_eq!(
            access(&f),
            Some(ExportAccess::Blocked(ExportBlocker::ReservedLocally))
        );

        f.ctx.apply(&[WorldCommand::SetWarehousePolicy {
            building: depot.building,
            policy: WarehousePolicy::Balanced,
        }]);
        f.update(3 * FREIGHT_MATCH_INTERVAL);
        assert_eq!(access(&f), Some(ExportAccess::ByTruck));

        // A terminal off the road network cannot be reached by truck.
        f.ctx.remove_fixture_building(terminal.building);
        station(&mut f, false);
        f.update(4 * FREIGHT_MATCH_INTERVAL);
        assert_eq!(
            access(&f),
            Some(ExportAccess::Blocked(ExportBlocker::NoRoute))
        );
    }

    #[test]
    fn freight5_rail_service_is_reported_apart_from_terminal_admission() {
        let mut f = Fixture::new();
        let SoulID::GoodsCompany(mine) = f.source.soul else {
            unreachable!()
        };
        let terminal = station(&mut f, true);
        let rail = |f: &Fixture| f.ctx.g.read::<CargoBook>().export_rail(mine);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(
            f.ctx.g.read::<CargoBook>().export_access(mine),
            Some(ExportAccess::ByTruck)
        );
        assert_eq!(rail(&f), Some(RailService::Unchecked));

        // The station looked for a rail gate and found none.
        f.ctx
            .g
            .write::<CargoBook>()
            .routes
            .rail
            .insert(terminal.building, Vec::new());
        f.update(2 * FREIGHT_MATCH_INTERVAL);
        assert_eq!(rail(&f), Some(RailService::NoGate));
        assert_eq!(
            f.ctx.g.read::<CargoBook>().export_access(mine),
            Some(ExportAccess::ByTruck),
            "the terminal still accepts the cargo"
        );
    }

    #[test]
    fn freight5_a_returning_driver_is_told_from_one_on_a_delivery() {
        let mut f = Fixture::new();
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        let (driver, truck) = (f.driver, f.truck);
        assert!(
            !f.ctx.g.read::<CargoBook>().is_returning(driver, truck),
            "a delivery holds the load in the assignment itself"
        );
        unload_and_stay(&mut f);
        let book = f.ctx.g.read::<CargoBook>();
        assert!(book.is_returning(driver, truck));
        assert!(!book.is_returning(HumanID::default(), truck));
    }
    // --- end freight5 tests ---

    #[test]
    fn freight3_fleet_growth_does_not_depend_on_unsaved_state() {
        use crate::world::CompanyEnt;
        let mut f = Fixture::new().with_legacy_hiring();
        add_worker(&mut f, vec2(100.0, 300.0), false);
        starve_the_mine(&mut f);
        match_and_apply(&mut f, FREIGHT_MATCH_INTERVAL);
        match_and_apply(&mut f, 2 * TICKS_PER_HOUR);
        // A save made while the mine is starved resumes to the same fleet.
        let mut resumed: Simulation = Bincode::decode(&Bincode::encode(&f.ctx.g).unwrap()).unwrap();
        match_and_apply(&mut f, 4 * TICKS_PER_HOUR);
        update_sim(&mut resumed, 4 * TICKS_PER_HOUR);
        ParCommandBuffer::<CompanyEnt>::apply(&mut resumed);
        let SoulID::GoodsCompany(mine) = f.source.soul else {
            unreachable!()
        };
        assert_eq!(fleet(&f), 2);
        assert_eq!(resumed.world().companies[mine].comp.trucks.len(), fleet(&f));
    }

    #[test]
    fn freight3_a_refusal_without_waiting_cargo_does_not_grow_the_fleet() {
        let mut f = Fixture::new();
        add_worker(&mut f, vec2(100.0, 300.0), false);
        // The driver's shift is too short to depart, so bookings are refused,
        // but nothing is queued.
        f.seed(100, 0);
        f.ctx.g.world_mut_unchecked().edit_human(f.driver, |human| {
            human.work.as_mut().unwrap().work_inter = RecTimeInterval::new((8, 0), (8, 2));
        });
        match_and_apply(&mut f, FREIGHT_MATCH_INTERVAL);
        for hours in 1..=8 {
            match_and_apply(&mut f, hours * TICKS_PER_HOUR);
        }
        assert!(f
            .ctx
            .g
            .read::<CargoBook>()
            .source_starved
            .contains(&f.source));
        assert_eq!(fleet(&f), 1);
    }

    #[test]
    fn freight3_the_fleet_target_follows_the_wait_and_stops_at_three_times() {
        for (configured, waited, target) in [
            (1, 0, 1),
            (1, FLEET_STARVATION - 1, 1),
            (1, FLEET_STARVATION, 2),
            (1, 2 * FLEET_STARVATION, 3),
            (1, 9 * FLEET_STARVATION, 3),
            (2, FLEET_STARVATION, 3),
            (2, 9 * FLEET_STARVATION, 6),
        ] {
            assert_eq!(
                fleet_target(configured, waited),
                target,
                "{configured} {waited}"
            );
        }
    }

    #[test]
    fn freight3_cargo_that_waited_through_the_night_does_not_grow_the_fleet() {
        let mut f = Fixture::new();
        add_worker(&mut f, vec2(100.0, 300.0), false);
        starve_the_mine(&mut f);
        f.ctx.g.world_mut_unchecked().edit_human(f.driver, |human| {
            human.work.as_mut().unwrap().work_inter = RecTimeInterval::new((8, 0), (18, 0));
        });
        // The plant's order is booked late in the shift and waits out the night.
        match_and_apply(&mut f, 9 * TICKS_PER_HOUR);
        match_and_apply(&mut f, 9 * TICKS_PER_HOUR + FREIGHT_MATCH_INTERVAL);
        match_and_apply(&mut f, 21 * TICKS_PER_HOUR);
        match_and_apply(&mut f, 21 * TICKS_PER_HOUR + FREIGHT_MATCH_INTERVAL);
        assert!(f
            .ctx
            .g
            .read::<CargoBook>()
            .source_starved
            .contains(&f.source));
        // Ten minutes into the next shift the cargo has waited all night, but not for a truck.
        match_and_apply(&mut f, 24 * TICKS_PER_HOUR + 10 * TICKS_PER_MINUTE);
        assert_eq!(fleet(&f), 1);
        // Three hours into the shift it has.
        match_and_apply(&mut f, 27 * TICKS_PER_HOUR + 15 * TICKS_PER_MINUTE);
        assert_eq!(fleet(&f), 2);
    }

    #[test]
    fn freight3_a_full_mine_exports_what_its_plant_does_not_need() {
        let mut f = Fixture::new();
        let terminal = station(&mut f, true);
        let proto = prototypes::try_prototype(GoodsCompanyID::new("coal-mine")).unwrap();
        let shelf = proto.recipe.as_ref().unwrap().production[0].amount
            * (proto.recipe.as_ref().unwrap().storage_multiplier + 1);
        // The shelf holds less than a truckload, so keeping a truckload for the
        // plant would keep all of it.
        assert!(shelf < proto.cargo_capacity_units.unwrap() as i32);
        // The plant already holds more than it will order.
        f.seed(shelf, 1_000);
        f.update(FREIGHT_MATCH_INTERVAL);
        let book = f.ctx.g.read::<CargoBook>();
        let exported: u32 = book
            .outgoing_loads(f.source.building)
            .filter(|load| load.destination() == terminal.building)
            .map(TruckLoad::units)
            .sum();
        assert!(exported > 0, "nothing left a full mine");
        assert_eq!(f.hand(f.source) + exported as i32, shelf);
    }

    #[test]
    fn freight2_station_serves_an_empty_plant_before_an_older_restock() {
        let mut f = Fixture::new();
        let terminal = station(&mut f, true);
        let road = road_along(&f, None, Some(500.0));
        let store = place_warehouse_on(
            &mut f,
            GoodsCompanyID::new("commercial-l1").prototype(),
            vec2(425.0, 467.0),
            Some(road),
        );
        let plant = f.destination;
        let goods = ItemID::new("goods");
        f.ctx
            .g
            .write::<Market>()
            .receive_freight(store.soul, goods, 2);
        let door = f.ctx.g.map().buildings()[terminal.building].door_pos;
        let truck = spawn_truck_at_depot(&mut f.ctx.g, door);
        {
            let mut book = f.ctx.g.write::<CargoBook>();
            let desk = book.imports.entry(terminal).or_default();
            desk.stock.extend([(goods, 48), (Fixture::coal(), 39)]);
            for (buyer, item, units, ordered_at) in [
                (store, goods, 48, 1),
                (plant, Fixture::coal(), 13, 2),
                (plant, Fixture::coal(), 13, 3),
                (plant, Fixture::coal(), 13, 4),
            ] {
                desk.orders.push(ImportOrder {
                    buyer,
                    quantity: ItemQuantity { item, units },
                    ordered_at,
                });
            }
            book.station_trucks.insert(
                truck,
                StationTruck {
                    station: terminal,
                    trip: None,
                },
            );
        }
        let dispatch = |f: &Fixture, now| {
            dispatch_station_trucks(
                &mut f.ctx.g.write::<CargoBook>(),
                f.ctx.g.world(),
                &f.ctx.g.resources,
                &f.ctx.g.map(),
                now,
            );
        };
        dispatch(&f, FREIGHT_MATCH_INTERVAL);
        {
            let book = f.ctx.g.read::<CargoBook>();
            let trip = book.station_trucks[&truck].trip.as_ref().unwrap();
            assert_eq!(
                trip.buyer, plant,
                "the empty plant takes the first departure"
            );
            assert_eq!(
                trip.items,
                [ItemQuantity {
                    item: Fixture::coal(),
                    units: 39
                }]
            );
            assert_eq!(book.imports[&terminal].orders[0].buyer, store);
        }
        let next_truck = spawn_truck_at_depot(&mut f.ctx.g, door);
        f.ctx.g.write::<CargoBook>().station_trucks.insert(
            next_truck,
            StationTruck {
                station: terminal,
                trip: None,
            },
        );
        dispatch(&f, 2 * FREIGHT_MATCH_INTERVAL);
        let book = f.ctx.g.read::<CargoBook>();
        let trip = book.station_trucks[&next_truck].trip.as_ref().unwrap();
        assert_eq!(trip.buyer, store);
        assert_eq!(
            trip.items,
            [ItemQuantity {
                item: goods,
                units: 48
            }]
        );
        assert!(book.imports[&terminal].orders.is_empty());
    }

    #[test]
    fn freight2_station_bundling_protects_urgent_shared_stock() {
        assert_freight2_station_claims(true);
    }

    #[test]
    fn freight2_station_bundling_protects_older_urgent_orders() {
        assert_freight2_station_claims(false);
    }

    fn assert_freight2_station_claims(routine_bundle: bool) {
        let mut f = Fixture::with_companies("coal-mine", "supermarket");
        let cereal = ItemID::new("cereal");
        let meat = ItemID::new("meat");
        let mill_proto = GoodsCompanyID::new("flour-factory").prototype();
        let terminal = station(&mut f, true);
        let store = f.destination;
        let mill = place_warehouse(&mut f, mill_proto, vec2(435.0, 467.0));
        if routine_bundle {
            f.ctx
                .g
                .write::<Market>()
                .receive_freight(store.soul, cereal, 1);
        }
        let door = f.ctx.g.map().buildings()[terminal.building].door_pos;
        let first = spawn_truck_at_depot(&mut f.ctx.g, door);
        let second = spawn_truck_at_depot(&mut f.ctx.g, door);
        {
            let mut book = f.ctx.g.write::<CargoBook>();
            for truck in [first, second] {
                book.station_trucks.insert(
                    truck,
                    StationTruck {
                        station: terminal,
                        trip: None,
                    },
                );
            }
            let desk = book.imports.entry(terminal).or_default();
            desk.stock
                .extend([(meat, u64::from(u32::MAX) + 1), (cereal, 10)]);
            for (buyer, item, units, ordered_at) in [
                (store, meat, 1, 1),
                (mill, cereal, 7, 2),
                (store, cereal, 10, 3),
            ] {
                desk.orders.push(ImportOrder {
                    buyer,
                    quantity: ItemQuantity { item, units },
                    ordered_at,
                });
            }
        }
        dispatch_station_trucks(
            &mut f.ctx.g.write::<CargoBook>(),
            f.ctx.g.world(),
            &f.ctx.g.resources,
            &f.ctx.g.map(),
            FREIGHT_MATCH_INTERVAL,
        );
        let book = f.ctx.g.read::<CargoBook>();
        let first = book.station_trucks[&first].trip.as_ref().unwrap();
        assert_eq!(first.buyer, store);
        assert!(first.items.contains(&ItemQuantity {
            item: meat,
            units: 1
        }));
        assert!(
            first.items.contains(&ItemQuantity {
                item: cereal,
                units: 3
            }),
            "routine bundle: {routine_bundle}"
        );
        let second = book.station_trucks[&second].trip.as_ref().unwrap();
        assert_eq!(second.buyer, mill);
        assert_eq!(
            second.items,
            [ItemQuantity {
                item: cereal,
                units: 7
            }]
        );
        assert_eq!(book.imports[&terminal].stock[&meat], u64::from(u32::MAX));
        assert!(!book.imports[&terminal].stock.contains_key(&cereal));
    }

    #[test]
    fn freight2_vegetable_farm_delivers_nominal_output_over_staffed_days() {
        use crate::map_dynamic::{
            electricity_flow_system, itinerary_update, routing_changed_system,
            routing_update_system,
        };
        use crate::souls::{
            desire::Home, goods_company::company_system, human::update_decision_system,
        };
        use crate::transportation::road::{vehicle_decision_system, vehicle_state_update_system};
        use crate::transportation::{pedestrian_decision_system, transport_grid_synchronize};
        use crate::utils::scheduler::{RunnableFn, SeqSchedule};

        let mut f = Fixture::with_road_loop("vegetable-farm", "supermarket", true, 760.0);
        let SoulID::GoodsCompany(farm) = f.source.soul else {
            unreachable!()
        };
        let farm_proto = GoodsCompanyID::new("vegetable-farm").prototype();
        let vegetable = ItemID::new("vegetable");
        let north = road_along(&f, None, Some(100.0));
        place_warehouse_on(
            &mut f,
            GoodsCompanyID::new("solar-panel").prototype(),
            vec2(350.0, 166.0),
            Some(north),
        );
        let route_length = {
            let map = f.ctx.g.map();
            let mut book = f.ctx.g.write::<CargoBook>();
            book.routes
                .distance(&map, f.source.building, f.destination.building)
                .unwrap()
                .0
        };
        assert!(
            (900.0..=1_100.0).contains(&route_length),
            "{route_length} m"
        );
        let n_workers = farm_proto.n_workers;
        let shift = RecTimeInterval::new((8, 0), (18, 0));
        f.ctx.g.world_mut_unchecked().edit_human(f.driver, |human| {
            human.work.as_mut().unwrap().work_inter = shift;
            human.home = Home::new(f.source.building);
        });
        for i in 1..n_workers {
            let house = f.ctx.build_house_near(vec2(100.0, 210.0 + 10.0 * i as f32));
            let worker = spawn_human(&mut f.ctx.g, house).unwrap();
            crate::tests::staff(&mut f.ctx.g, farm, worker);
            let world = f.ctx.g.world_mut_unchecked();
            let truck = world.companies[farm].comp.trucks.get(i as usize).copied();
            world.edit_human(worker, |human| {
                let kind = truck.map_or(WorkKind::Worker, |truck| WorkKind::Driver {
                    truck,
                    load: None,
                    deliver_order: None,
                });
                let mut work = Work::new(f.source.building, kind, 0.0);
                work.work_inter = shift;
                human.work = Some(work);
                if truck.is_some() {
                    human.home = Home::new(f.source.building);
                    human.location = Location::Building(f.source.building);
                }
            });
            if truck.is_some() {
                let mut infos = f.ctx.g.write::<BuildingInfos>();
                infos.get_out(house, SoulID::Human(worker));
                infos.get_in(f.source.building, SoulID::Human(worker));
            }
        }
        // Exercise the production and real driving systems with a fixed roster.
        // The fixture supplies the buyer's consumption and keeps housing and jobs fixed.
        let (world, resources) = f.ctx.g.world_res();
        electricity_flow_system(world, resources);
        let produced = std::sync::Arc::new(std::sync::atomic::AtomicU64::new(0));
        let farm_endpoint = f.source;
        let mut schedule = SeqSchedule::default();
        for (name, system) in [
            (
                "decision",
                update_decision_system as fn(&mut World, &mut Resources),
            ),
            ("company", company_system),
            ("pedestrian", pedestrian_decision_system),
            ("transport grid", transport_grid_synchronize),
            ("vehicle decision", vehicle_decision_system),
            ("vehicle state", vehicle_state_update_system),
            ("routing changed", routing_changed_system),
            ("routing", routing_update_system),
            ("itinerary", itinerary_update),
            ("cargo", cargo_update),
        ] {
            let produced = produced.clone();
            schedule.add_system(Box::new(RunnableFn {
                name,
                f: move |sim: &mut Simulation| {
                    let measure_production = name == "company"
                        && (TICKS_PER_BUDGET_DAY..3 * TICKS_PER_BUDGET_DAY)
                            .contains(&elapsed_ticks(&sim.resources).0);
                    let before = measure_production.then(|| {
                        on_hand(&sim.read::<Market>(), farm_endpoint, vegetable)
                    });
                    let (world, resources) = sim.world_res();
                    system(world, resources);
                    if let Some(before) = before {
                        ParCommandBuffer::<CompanyEnt>::apply(sim);
                        let after = on_hand(&sim.read::<Market>(), farm_endpoint, vegetable);
                        produced.fetch_add(
                            u64::from(after - before), std::sync::atomic::Ordering::Relaxed,
                        );
                    }
                },
            }));
        }
        // This buyer represents aggregated demand at one drop-off. It needs six
        // units per game minute, the farm's full output.
        let accounted_at_farm = |f: &Fixture| {
            let held = on_hand(&f.ctx.g.read::<Market>(), f.source, vegetable);
            let stock = f.ctx.g.read::<CargoBook>().stock_for(f.source.building);
            let booked = stock.get(&vegetable).map_or(0, |row| row.reserved);
            let loaded: u32 = f
                .ctx
                .g
                .read::<CargoBook>()
                .outgoing_loads(f.source.building)
                .flat_map(|load| &load.items)
                .filter(|item| item.item == vegetable)
                .map(|item| item.units)
                .sum();
            u64::from(held + booked + loaded)
        };
        let mut opening_stock = 0;
        let mut closing_stock = 0;
        let previous = TEST_BATCH_TICKS_SCALE.with(|scale| scale.replace(1.0 / 360.0));
        for tick in 1..=3 * TICKS_PER_BUDGET_DAY {
            f.ctx.g.tick(&mut schedule, &[]);
            if tick % FREIGHT_MATCH_INTERVAL == 0 {
                let mut market = f.ctx.g.write::<Market>();
                let consumed = market.capital(f.destination.soul, vegetable).clamp(0, 6);
                if consumed > 0 {
                    market.produce(f.destination.soul, vegetable, -consumed);
                }
            }
            if tick == TICKS_PER_BUDGET_DAY - 1 {
                opening_stock = accounted_at_farm(&f);
            } else if tick == 3 * TICKS_PER_BUDGET_DAY - 1 {
                closing_stock = accounted_at_farm(&f);
            }
        }
        TEST_BATCH_TICKS_SCALE.with(|scale| scale.set(previous));
        let book = f.ctx.g.read::<CargoBook>();
        let delivered = [1, 2].map(|day| {
            book.freight_day(day).map_or(0, |day| {
                day.receipt(f.destination.soul, vegetable).road_units
            })
        });
        eprintln!("vegetables delivered on {route_length:.0} m route: {delivered:?}");
        // Truckloads may land on either side of the budget-day boundary.
        let recipe = farm_proto.recipe.as_ref().unwrap();
        let daily_output = (TICKS_PER_BUDGET_DAY as f64 * f64::from(recipe.production[0].amount)
            / recipe.batch_ticks())
        .round() as u64;
        let total_delivered = delivered.into_iter().sum::<u64>();
        let truckload = u64::from(farm_proto.cargo_capacity_units.unwrap());
        assert!(
            total_delivered + truckload >= 2 * daily_output,
            "{delivered:?} of 2 x {daily_output}"
        );
        let total_produced = produced.load(std::sync::atomic::Ordering::Relaxed);
        assert_eq!(
            total_delivered + closing_stock,
            total_produced + opening_stock,
            "delivered {total_delivered}, produced {total_produced}, opening {opening_stock}, closing {closing_stock}",
        );
    }

    fn mine_policy() -> DispatchPolicy {
        DispatchPolicy::for_prototype(GoodsCompanyID::new("coal-mine").prototype()).unwrap()
    }

    /// Stock a mine holds back for its plant: a truckload, or what its shelf
    /// leaves after a dispatchable batch.
    fn mine_keep() -> u32 {
        let proto = GoodsCompanyID::new("coal-mine").prototype();
        let recipe = proto.recipe.as_ref().unwrap();
        let shelf = (recipe.production[0].amount * (recipe.storage_multiplier + 1)) as u32;
        let policy = mine_policy();
        policy.capacity.min(shelf - policy.minimum)
    }

    fn plant_target(f: &Fixture) -> i32 {
        fixture_input(&f.ctx.g, f.destination, Fixture::coal())
            .unwrap()
            .target(mine_policy()) as i32
    }

    fn set_router(f: &mut Fixture, vehicle: VehicleID, to: BuildingID, error: Option<RouterError>) {
        let human = &mut f.ctx.g.world_mut_unchecked().humans[f.driver];
        human.router.use_vehicle(Some(vehicle));
        human.router.go_to(Destination::Building(to));
        human.router.last_error = error;
    }

    fn drain_commands(f: &mut Fixture) {
        ParCommandBuffer::<HumanEnt>::apply(&mut f.ctx.g);
        ParCommandBuffer::<VehicleEnt>::apply(&mut f.ctx.g);
    }

    #[test]
    fn e2fix_failed_empty_return_releases_the_driver_and_keeps_the_truck_usable() {
        use crate::souls::human::HumanDecisionKind;

        let mut f = Fixture::new();
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        let (driver, truck) = (f.driver, f.truck);
        let (source, destination) = (f.source.building, f.destination.building);
        let token = f.token();
        f.ctx
            .g
            .write::<CargoBook>()
            .loads
            .get_mut(&token)
            .unwrap()
            .used_truck = true;
        {
            let human = &mut f.ctx.g.world_mut_unchecked().humans[driver];
            human.location = Location::Building(destination);
            human.router.use_vehicle(Some(truck));
        }
        park_load_at(&mut f, driver, truck, destination);
        assert!(complete_delivery(&mut f.ctx.g, token, driver, truck, destination).is_ok());

        // The empty leg back to the depot cannot be planned.
        let personal = f.ctx.g.world().humans[driver].router.personal_car;
        f.ctx.g.world_mut_unchecked().humans[driver].decision.kind =
            HumanDecisionKind::MultiStack(vec![
                HumanDecisionKind::SetVehicle(personal),
                HumanDecisionKind::GoTo(Destination::Building(source)),
            ]);
        set_router(&mut f, truck, source, Some(RouterError::LocatingVehicle));
        let failed = 2 * FREIGHT_MATCH_INTERVAL;
        f.update(failed);
        f.update(failed + 30 * TICKS_PER_MINUTE);
        drain_commands(&mut f);
        let human = &f.ctx.g.world().humans[driver];
        assert!(
            !matches!(human.decision.kind, HumanDecisionKind::MultiStack(_)),
            "the stranded return is abandoned"
        );
        assert_ne!(human.router.selected_vehicle(), Some(truck));
        assert!(human.router.target_dest.is_none());

        // Once the driver is back at the depot, the fleet takes the next batch.
        f.ctx.g.world_mut_unchecked().humans[driver].location = Location::Building(source);
        let delivered = f.hand(f.destination);
        f.ctx
            .g
            .write::<Market>()
            .produce(f.destination.soul, Fixture::coal(), -delivered);
        f.seed(16, 0);
        f.update(failed + 31 * TICKS_PER_MINUTE);
        let book = f.ctx.g.read::<CargoBook>();
        assert_eq!(book.loads.len(), 1);
        assert!(book.loads.values().all(|load| load.source() == source));
    }

    /// The truck is held in its depot because every bay at the plant is busy.
    fn busy_bay_trip(f: &mut Fixture) -> (VehicleID, BuildingID) {
        let terminal = station(f, false);
        let SoulID::FreightStation(_) = terminal.soul else {
            unreachable!()
        };
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(f.manifest_units(), 16);
        (f.truck, f.destination.building)
    }

    fn no_curb_spot() -> Option<RouterError> {
        Some(RouterError::ReservingParkingSpot(
            crate::map_dynamic::ParkingReserveError::NoSpotFoundAfterSearch,
        ))
    }

    #[test]
    fn freight10_a_truck_waits_for_a_busy_bay_longer_than_for_a_curb_that_may_never_clear() {
        for (bays, outcome) in [(true, 16), (false, 0)] {
            let mut f = Fixture::new();
            let (truck, plant) = busy_bay_trip(&mut f);
            if bays {
                // Trucks have been refused here before: the plant claimed bays.
                let map = f.ctx.g.map();
                f.ctx
                    .g
                    .write::<ParkingManagement>()
                    .sync_bays(&map, plant, 2);
            }
            let start = FREIGHT_MATCH_INTERVAL + 1;
            set_router(&mut f, truck, plant, no_curb_spot());
            f.update(start);
            f.update(start + 2 * ROUTING_RETRY_WINDOW);
            assert_eq!(
                f.manifest_units(),
                outcome,
                "bays kept: {bays}; the load waits for a bay and gives up on a curb"
            );
            f.update(start + BAY_WAIT_WINDOW + TICKS_PER_MINUTE);
            assert_eq!(
                f.manifest_units(),
                0,
                "bays kept: {bays}; waiting has an end"
            );
        }
    }

    #[test]
    fn e2fix_outbound_router_errors_retry_before_cancelling_then_suspend_the_route() {
        use crate::map_dynamic::ParkingReserveError;

        let mut f = Fixture::new();
        let terminal = station(&mut f, false);
        let SoulID::FreightStation(station) = terminal.soul else {
            unreachable!()
        };
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(f.manifest_units(), 16);
        let (truck, destination) = (f.truck, f.destination.building);
        let full = Some(RouterError::ReservingParkingSpot(
            ParkingReserveError::NoSpotFoundAfterSearch,
        ));
        let start = FREIGHT_MATCH_INTERVAL + 1;
        set_router(&mut f, truck, destination, full);
        f.update(start);
        f.update(start + TICKS_PER_MINUTE);
        assert_eq!(f.manifest_units(), 16, "a full car park is retried");
        set_router(&mut f, truck, destination, None);
        f.update(start + 2 * TICKS_PER_MINUTE);
        set_router(&mut f, truck, destination, full);
        f.update(start + 3 * TICKS_PER_MINUTE);
        f.update(start + 6 * TICKS_PER_MINUTE);
        assert_eq!(
            f.manifest_units(),
            16,
            "a cleared error restarts the window"
        );
        f.update(start + 30 * TICKS_PER_MINUTE);
        assert_eq!((f.manifest_units(), f.hand(f.source)), (0, 16));

        // The failing route is not reserved again. The plant still needs the
        // batch, so it stays at the mine instead of leaving by rail.
        set_router(&mut f, truck, destination, None);
        f.update(FREIGHT_MATCH_INTERVAL + 31 * TICKS_PER_MINUTE);
        assert_eq!(
            (f.manifest_units(), f.reserved(), f.hand(f.source)),
            (0, 0, 16)
        );
        assert_eq!(f.ctx.g.get(station).unwrap().f.waiting_cargo, 0);
    }

    #[test]
    fn e2fix_demolition_writes_off_on_hand_queued_and_loaded_freight_once() {
        for destination_first in [true, false] {
            let mut f = Fixture::new();
            // More than the plant takes, so some stays on hand at the mine.
            let seeded = plant_target(&f) + 16;
            f.seed(seeded, 1);
            f.update(FREIGHT_MATCH_INTERVAL);
            assert_eq!(f.manifest_units(), mine_policy().capacity);
            assert!(f.reserved() > 0 && f.hand(f.source) > 0);
            let (mut first, mut second) = (f.destination.building, f.source.building);
            if !destination_first {
                std::mem::swap(&mut first, &mut second);
            }
            for building in [first, second] {
                f.ctx.remove_fixture_building(building);
                f.ctx.tick_fast();
            }
            f.ctx.tick_fast();
            let losses = f
                .ctx
                .g
                .read::<Market>()
                .seller_losses()
                .get(&Fixture::coal())
                .copied();
            assert_eq!(
                losses,
                Some(seeded as u64 + 1),
                "destination first: {destination_first}"
            );
        }
    }

    #[test]
    fn e2fix_exports_skip_a_closer_station_without_road_access() {
        let mut f = Fixture::new();
        f.ctx.remove_fixture_building(f.destination.building);
        let far = station(&mut f, true);
        let near = station_at(&mut f, vec2(330.0, 200.0), None);
        let SoulID::FreightStation(near_id) = near.soul else {
            unreachable!()
        };
        f.ctx
            .g
            .write::<Market>()
            .produce(f.source.soul, Fixture::coal(), 16);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(f.ctx.g.get(near_id).unwrap().f.waiting_cargo, 0);
        let book = f.ctx.g.read::<CargoBook>();
        assert_eq!(
            book.manifest_for(f.truck).map(TruckLoad::destination),
            Some(far.building)
        );
    }

    #[test]
    fn e2fix_dispatch_serves_a_stocked_out_destination_before_an_older_route() {
        let mut f = Fixture::with_companies("flour-factory", "bakery");
        let terminal = station(&mut f, true);
        let flour = ItemID::new("flour");
        {
            let mut market = f.ctx.g.write::<Market>();
            market.produce(f.source.soul, flour, 32);
            let mut book = f.ctx.g.write::<CargoBook>();
            for (destination, reserved_at) in [(terminal, 0), (f.destination, 1)] {
                book.reserve(
                    &mut market,
                    Shipment {
                        source: f.source,
                        destination,
                        quantity: ItemQuantity {
                            item: flour,
                            units: 16,
                        },
                        reserved_at,
                    },
                );
            }
        }
        f.update(FREIGHT_MATCH_INTERVAL);
        let book = f.ctx.g.read::<CargoBook>();
        assert_eq!(
            book.manifest_for(f.truck).map(TruckLoad::destination),
            Some(f.destination.building)
        );
    }

    #[test]
    fn e2fix_cancelled_loads_are_not_counted_as_delivered_volume() {
        let mut f = Fixture::new();
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        f.update(FREIGHT_MATCH_INTERVAL + DELIVERY_EXPIRY);
        assert_eq!((f.manifest_units(), f.hand(f.source)), (0, 16));
        let metrics = f.ctx.g.read::<DailyEconomyMetrics>();
        let day = metrics.days.get(&0);
        assert_eq!(day.and_then(|day| day.loads).unwrap_or(0), 0);
        assert_eq!(day.and_then(|day| day.load_units).unwrap_or(0), 0);
    }

    #[test]
    fn e2fix_route_cache_follows_a_changed_building_road_connection() {
        let mut f = Fixture::new();
        f.ctx
            .build_roads(&[vec3(700.0, 100.0, 0.0), vec3(900.0, 100.0, 0.0)]);
        let isolated = road_along(&f, None, Some(100.0));
        let isolated = if f.ctx.g.map().roads()[isolated].points().first().x >= 700.0 {
            isolated
        } else {
            let map = f.ctx.g.map();
            map.roads()
                .iter()
                .find(|(_, road)| road.points().first().x >= 700.0)
                .unwrap()
                .0
        };
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(f.manifest_units(), 16);
        f.ctx.g.map_mut().buildings[f.destination.building].connected_road = Some(isolated);
        f.update(FREIGHT_MATCH_INTERVAL + 1);
        assert_eq!((f.manifest_units(), f.hand(f.source)), (0, 16));
    }

    #[test]
    fn e2fix_balanced_depot_exports_unused_stock_before_locally_demanded_stock() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        warehouse_driver(&mut f, depot);
        let terminal = station(&mut f, true);
        let target = plant_target(&f);
        f.seed(0, target);
        let flour = ItemID::new("flour");
        {
            let mut market = f.ctx.g.write::<Market>();
            market.produce(depot.soul, Fixture::coal(), 40);
            market.produce(depot.soul, flour, 20);
        }
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(incoming(&f, terminal.building, Fixture::coal()), 0);
        assert_eq!(incoming(&f, terminal.building, flour), 16);
    }

    #[test]
    fn e2fix_depot_supplies_a_consumer_when_the_closer_producer_is_empty() {
        let mut f = Fixture::new();
        let north = f.ctx.g.map().buildings()[f.source.building].connected_road;
        let depot = place_warehouse_on(
            &mut f,
            GoodsCompanyID::new("small-depot").prototype(),
            vec2(310.0, 142.0),
            north,
        );
        warehouse_driver(&mut f, depot);
        f.ctx
            .g
            .write::<Market>()
            .produce(depot.soul, Fixture::coal(), 48);
        let amount = fixture_input(&f.ctx.g, f.destination, Fixture::coal())
            .unwrap()
            .amount;
        f.seed(0, amount as i32);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert!(incoming(&f, f.destination.building, Fixture::coal()) > 0);
    }

    #[test]
    fn e2fix_only_staffed_depots_take_producer_stock() {
        let mut f = Fixture::new();
        let depot = GoodsCompanyID::new("small-depot").prototype();
        // The idle depot is closer to the mine, and both sit upstream of the plant.
        let idle = place_warehouse(&mut f, depot, vec2(225.0, 450.0));
        let staffed = place_warehouse(&mut f, depot, vec2(150.0, 450.0));
        warehouse_driver(&mut f, staffed);
        let target = plant_target(&f);
        f.seed(100, target);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert!(f
            .ctx
            .g
            .read::<CargoBook>()
            .stock_for(idle.building)
            .is_empty());
        assert!(incoming(&f, staffed.building, Fixture::coal()) > 0);
    }

    #[test]
    fn e2fix_policy_withdrawal_is_not_a_late_delivery() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        let (_, truck) = warehouse_driver(&mut f, depot);
        station(&mut f, true);
        f.ctx.remove_fixture_building(f.destination.building);
        f.ctx
            .g
            .write::<Market>()
            .produce(depot.soul, Fixture::coal(), 64);
        f.ctx.apply(&[WorldCommand::SetWarehousePolicy {
            building: depot.building,
            policy: WarehousePolicy::ExportSurplus,
        }]);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert!(f.ctx.g.read::<CargoBook>().manifest_for(truck).is_some());
        f.ctx.apply(&[WorldCommand::SetWarehousePolicy {
            building: depot.building,
            policy: WarehousePolicy::ReserveLocally,
        }]);
        assert!(f.ctx.g.read::<CargoBook>().manifest_for(truck).is_none());
        let metrics = f.ctx.g.read::<DailyEconomyMetrics>();
        let day = metrics.days.get(&0);
        assert_eq!(day.and_then(|day| day.loads).unwrap_or(0), 0);
        assert_eq!(day.and_then(|day| day.late_loads).unwrap_or(0), 0);
    }

    #[test]
    fn e2fix_a_full_depot_still_takes_a_missing_locally_used_item() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        warehouse_driver(&mut f, depot);
        f.ctx.apply(&[WorldCommand::SetWarehousePolicy {
            building: depot.building,
            policy: WarehousePolicy::ReserveLocally,
        }]);
        f.seed(200, 0);
        f.ctx
            .g
            .write::<Market>()
            .produce(depot.soul, ItemID::new("goods"), 48);
        for step in 1..=4 {
            f.update(step * FREIGHT_MATCH_INTERVAL);
            if incoming(&f, depot.building, Fixture::coal()) > 0 {
                break;
            }
            let (driver, truck, plant) = (f.driver, f.truck, f.destination.building);
            unload_fixture(&mut f, driver, truck, plant);
        }
        assert_eq!(incoming(&f, depot.building, Fixture::coal()), 16);
    }

    #[test]
    fn e2fix_an_empty_export_depot_stages_a_terminal_only_route() {
        let mut f = Fixture::new();
        let west = road_along(&f, Some(100.0), None);
        f.ctx.remove_fixture_building(f.destination.building);
        station(&mut f, true);
        let depot = place_warehouse_on(
            &mut f,
            GoodsCompanyID::new("small-depot").prototype(),
            vec2(142.0, 315.0),
            Some(west),
        );
        warehouse_driver(&mut f, depot);
        f.ctx.apply(&[WorldCommand::SetWarehousePolicy {
            building: depot.building,
            policy: WarehousePolicy::ExportSurplus,
        }]);
        f.ctx
            .g
            .write::<Market>()
            .produce(f.source.soul, Fixture::coal(), 32);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(incoming(&f, depot.building, Fixture::coal()), 32);
    }

    #[test]
    fn e2fix_warehouse_policy_latch_and_loads_survive_a_save() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        warehouse_driver(&mut f, depot);
        station(&mut f, true);
        f.ctx.apply(&[WorldCommand::SetWarehousePolicy {
            building: depot.building,
            policy: WarehousePolicy::ExportSurplus,
        }]);
        let target = plant_target(&f);
        // The plant's share stays; the rest is surplus for the depot.
        f.seed(mine_keep() as i32 + 24, target);
        f.update(FREIGHT_MATCH_INTERVAL);
        let resumed: Simulation = Bincode::decode(&Bincode::encode(&f.ctx.g).unwrap()).unwrap();
        assert_eq!(f.ctx.g.hashes(), resumed.hashes());
        let (book, saved) = (f.ctx.g.read::<CargoBook>(), resumed.read::<CargoBook>());
        let SoulID::GoodsCompany(company) = depot.soul else {
            unreachable!()
        };
        assert!(book.restocking.contains(&company));
        assert_eq!(book.policies[&company], WarehousePolicy::ExportSurplus);
        assert!(!book.loads.is_empty());
        assert_eq!(book.policies, saved.policies);
        assert_eq!(book.restocking, saved.restocking);
        assert!(book.loads.keys().eq(saved.loads.keys()));
        assert!(book.shipments.keys().eq(saved.shipments.keys()));
    }

    #[test]
    fn e2fix_a_refused_unload_cancels_the_load_with_its_reason() {
        let mut f = Fixture::new();
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        let (driver, truck, destination) = (f.driver, f.truck, f.destination.building);
        let token = f.token();
        f.ctx
            .g
            .write::<CargoBook>()
            .loads
            .get_mut(&token)
            .unwrap()
            .used_truck = true;
        // The driver is still at the depot, so the unload is refused.
        assert_eq!(
            complete_delivery(&mut f.ctx.g, token, driver, truck, destination),
            Err(DeliveryRejection::DriverNotAtDestination)
        );
        assert_eq!(f.manifest_units(), 16);
        deliver_load(&mut f.ctx.g, token, driver, truck, destination);
        assert_eq!(
            (f.manifest_units(), f.hand(f.source), f.hand(f.destination)),
            (0, 16, 1)
        );
        assert_eq!(
            complete_delivery(&mut f.ctx.g, token, driver, truck, destination),
            Err(DeliveryRejection::UnknownLoad)
        );
        let book = f.ctx.g.read::<CargoBook>();
        let day = book.freight_day(0).unwrap();
        assert_eq!(
            (
                day.refused_unloads,
                day.cancelled_loads,
                day.delivered_loads
            ),
            (1, 1, 0)
        );
    }

    #[test]
    fn l1_activity_queued_late_cargo_refusal_then_driver_recovery() {
        let legacy = l1_cargo_refusal_trace(true);
        let indexed = l1_cargo_refusal_trace(false);
        for (phase, (expected, actual)) in [
            "decision",
            "unload refusal",
            "queued recovery",
            "itinerary update",
        ]
        .into_iter()
        .zip(legacy.into_iter().zip(indexed))
        {
            assert_eq!(expected, actual, "after {phase}");
        }
    }

    fn l1_cargo_refusal_trace(full_scan: bool) -> [BTreeMap<String, u64>; 4] {
        use crate::map_dynamic::{itinerary_update, Destination, RoutingStep};
        use crate::souls::human::{update_decision_system, HumanDecisionKind};
        use crate::HumanWork;

        let mut f = Fixture::new();
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        let load = f.token();
        let due = f.ctx.g.read::<CargoBook>().loads[&load].due_at;
        f.at_tick(due + 1);
        let sim = &mut f.ctx.g;
        if full_scan {
            sim.world.use_legacy_human_scan();
        }
        let (driver, truck, destination) = (f.driver, f.truck, f.destination.building);
        let pos = sim.get(truck).unwrap().trans.pos;
        let human = &mut sim.world.humans[driver];
        human.location = Location::Vehicle(truck);
        human.router.use_vehicle(Some(truck));
        human
            .router
            .set_test_route(Destination::Outside(pos), vec![RoutingStep::WalkTo(pos)]);
        human.it = Itinerary::simple(vec![pos]);
        human.decision.kind = HumanDecisionKind::DeliverLoad { destination, load };
        human.decision.wait = 0;

        let (world, resources) = sim.world_res();
        let mut candidates = Vec::new();
        if !full_scan {
            world.collect_active(HumanWork::Itinerary, &mut candidates);
            assert_eq!(candidates, [driver]);
        }
        update_decision_system(world, resources);
        assert!(sim.read::<CargoBook>().manifest_for(truck).is_some());
        let decision = sim.hashes();

        // The delivery callback refuses the unload and queues a second human
        // callback. Inspect the state before that recovery is allowed to run.
        assert!(ParCommandBuffer::<HumanEnt>::apply(sim));
        assert!(sim.read::<CargoBook>().manifest_for(truck).is_none());
        assert_eq!(sim.get(driver).unwrap().location, Location::Vehicle(truck));
        assert_eq!(
            sim.read::<Market>().capital(f.source.soul, Fixture::coal()),
            16
        );
        let refusal = sim.hashes();

        assert!(ParCommandBuffer::<HumanEnt>::apply(sim));
        let human = sim.get(driver).unwrap();
        assert_eq!(human.location, Location::Outside);
        assert_eq!(human.router.target_dest, None);
        assert!(human.collider.is_some());
        assert!(human.it.is_inert());
        let book = sim.read::<CargoBook>();
        let day = book.freight_day(0).unwrap();
        assert_eq!(
            (
                day.refused_unloads,
                day.cancelled_loads,
                day.delivered_loads
            ),
            (1, 1, 0)
        );
        drop(book);
        if !full_scan {
            sim.world
                .collect_active(HumanWork::Itinerary, &mut candidates);
            assert_eq!(candidates, [driver]);
            sim.world
                .collect_active(HumanWork::Outside, &mut candidates);
            assert_eq!(candidates, [driver]);
        }
        let recovery = sim.hashes();
        let (world, resources) = sim.world_res();
        itinerary_update(world, resources);
        assert!(sim.get(driver).unwrap().collider.is_none());
        [decision, refusal, recovery, sim.hashes()]
    }

    #[test]
    fn e2fix_reachability_runs_no_route_search_and_shift_distances_are_cached() {
        let mut f = Fixture::new();
        f.seed(100, 1);
        let target = plant_target(&f);
        {
            let map = f.ctx.g.map();
            let mut book = f.ctx.g.write::<CargoBook>();
            assert!(book.physical_route(&map, f.source, f.destination, 0));
            assert_eq!(book.routes.searches, 0);
        }
        for step in 1..=4 {
            f.update(step * FREIGHT_MATCH_INTERVAL);
        }
        assert!(f.reserved() > 0 && f.reserved() < target as u32);
        assert_eq!(f.ctx.g.read::<CargoBook>().routes.searches, 2);

        // A road edit relabels the components on the next check.
        let road = f.ctx.g.map().buildings()[f.destination.building]
            .connected_road
            .unwrap();
        f.ctx.apply(&[WorldCommand::MapRemoveRoad(road)]);
        f.update(5 * FREIGHT_MATCH_INTERVAL + 1);
        assert_eq!((f.manifest_units(), f.reserved()), (0, 0));
        assert_eq!(f.ctx.g.read::<CargoBook>().routes.searches, 2);
    }

    #[test]
    fn e2fix_receipts_separate_truck_unloads_from_station_imports() {
        let mut f = Fixture::new();
        f.seed(16, 0);
        f.update(FREIGHT_MATCH_INTERVAL);
        let (driver, truck, at) = (f.driver, f.truck, f.destination.building);
        unload_fixture(&mut f, driver, truck, at);
        let terminal = station(&mut f, false);
        let import = [ItemQuantity {
            item: Fixture::coal(),
            units: 3,
        }];
        {
            let (_, resources) = f.ctx.g.world_res();
            let mut book = resources.write::<CargoBook>();
            unload_import(&mut book, resources, terminal, f.destination, &import, 0);
        }
        let book = f.ctx.g.read::<CargoBook>();
        let day = book.freight_day(0).unwrap();
        assert_eq!(
            day.receipt(f.destination.soul, Fixture::coal()),
            FreightReceipt {
                road_units: 16,
                station_units: 3
            }
        );
        assert_eq!((day.delivered_loads, day.delivered_units), (1, 16));
    }

    #[test]
    fn p7_life_route_loss_preserves_original_freight_until_physical_unload() {
        let mut f = Fixture::new();
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        let token = f.token();
        let start = f.ctx.g.world.vehicles[f.truck].trans.pos;
        let mut trip = None;
        for _ in 0..6000 {
            f.ctx.tick_fast();
            let driver = f.ctx.g.get(f.driver).unwrap();
            let vehicle = &f.ctx.g.world.vehicles[f.truck];
            if driver.location != Location::Vehicle(f.truck)
                || vehicle.trans.pos.distance(start) <= 25.0
            {
                continue;
            }
            if let (
                Some(crate::map_dynamic::RoutingStep::DriveTo(car, target)),
                Some(crate::map::TraverseKind::Lane(lane)),
            ) = (driver.router.cur_step(), vehicle.it.get_travers().map(|step| step.kind))
            {
                assert_eq!(*car, f.truck);
                let map = f.ctx.g.map();
                let lane = map.get(lane).unwrap();
                trip = Some((lane.dst, lane.parent, *target));
                break;
            }
        }
        let (junction, road, target) = trip.expect("truck started its original delivery");
        f.ctx.g.map_mut().install_junction_rules(
            junction,
            crate::map::JunctionRules::new(vec![(road, crate::map::ApproachRole::Stop)], vec![])
                .unwrap(),
        );
        // A lost traversal keeps the original drive target while a new route is found.
        f.ctx.g.world.vehicles[f.truck].it = Itinerary::wait_for_reroute(PathKind::Vehicle, target);
        f.ctx.tick_fast();
        assert!(f.ctx.g.world.vehicles[f.truck].it.get_route().is_some());
        assert_eq!(f.token(), token);
        for _ in 0..20_000 {
            f.ctx.tick_fast();
            if !f.ctx.g.read::<CargoBook>().loads.contains_key(&token) {
                break;
            }
        }
        let book = f.ctx.g.read::<CargoBook>();
        assert!(!book.loads.contains_key(&token));
        assert_eq!(
            book.freight_day(0)
                .unwrap()
                .receipt(f.destination.soul, Fixture::coal())
                .road_units,
            16
        );
        assert_eq!(book.freight_day(0).unwrap().delivered_loads, 1);
        assert_eq!(f.hand(f.destination), 17);
    }

    #[test]
    fn e2fix_a_real_empty_return_finishes_without_recovery() {
        let mut f = Fixture::new();
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        let token = f.token();
        for _ in 0..20_000 {
            f.ctx.tick_fast();
            if !f.ctx.g.read::<CargoBook>().loads.contains_key(&token) {
                break;
            }
        }
        assert_eq!(f.hand(f.destination), 17);
        assert!(f.ctx.g.read::<CargoBook>().returning.contains_key(&f.truck));
        for _ in 0..20_000 {
            f.ctx.tick_fast();
            if f.ctx.g.read::<CargoBook>().returning.is_empty() {
                break;
            }
        }
        assert!(f.ctx.g.read::<CargoBook>().returning.is_empty());
        let human = &f.ctx.g.world().humans[f.driver];
        assert_eq!(human.location, Location::Building(f.source.building));
        assert!(f.ctx.g.get(f.truck).unwrap().vehicle.state.is_parked());
    }

    #[test]
    fn whfix_new_games_truck_zoned_goods_and_stores_wait_for_the_delivery() {
        assert!(
            TestCtx::new_fast().g.read::<CargoBook>().growable_freight,
            "new games truck zoned industry's output"
        );
        let mut f = Fixture::with_companies("industrial-l1", "commercial-l1");
        let goods = ItemID::new("goods");
        let SoulID::GoodsCompany(industry) = f.source.soul else {
            unreachable!()
        };
        // The factory finishes a batch. The store may only receive it by truck.
        f.ctx.g.world_mut_unchecked().companies[industry]
            .comp
            .progress = 1.0;
        for _ in 0..2 * FREIGHT_MATCH_INTERVAL {
            f.ctx.tick_fast();
        }
        let store_goods = |f: &Fixture| f.ctx.g.read::<Market>().capital(f.destination.soul, goods);
        assert_eq!(store_goods(&f), 0, "no virtual hand-off to the store");
        let loaded = f.manifest_units();
        assert!(loaded > 0, "the factory's truck carries the batch");
        assert_eq!(incoming(&f, f.destination.building, goods), loaded);
    }

    #[test]
    fn whfix_a_staffed_depot_takes_a_zoned_factory_surplus_once_stores_are_stocked() {
        let mut f = Fixture::with_companies("industrial-l1", "commercial-l1");
        let goods = ItemID::new("goods");
        let depot = warehouse(&mut f, "small-depot");
        warehouse_driver(&mut f, depot);
        let proto = GoodsCompanyID::new("industrial-l1").prototype();
        let recipe = proto.recipe.as_ref().unwrap();
        let output = &recipe.production[0];
        assert_eq!(output.id, goods);
        // The factory stops producing at this stock.
        let full = output.amount * (recipe.storage_multiplier + 1);
        let policy = DispatchPolicy::for_prototype(proto).unwrap();
        let input = fixture_input(&f.ctx.g, f.destination, goods).unwrap();
        {
            let mut market = f.ctx.g.write::<Market>();
            market.produce(f.source.soul, goods, full);
            market.receive_freight(f.destination.soul, goods, input.target(policy));
        }
        f.update(FREIGHT_MATCH_INTERVAL);
        assert!(
            incoming(&f, depot.building, goods) >= policy.minimum,
            "a full factory hands a dispatchable batch to the depot (holds {full})",
        );
        assert!(
            f.manifest_units() >= policy.minimum,
            "the batch leaves at once"
        );
    }

    #[test]
    fn freight3_depot_activity_tells_missing_trucks_from_missing_stock() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        let SoulID::GoodsCompany(id) = depot.soul else {
            unreachable!()
        };
        let (puller, _) = warehouse_driver(&mut f, depot);
        // The depot's own driver is not at the dock to collect it.
        f.ctx
            .g
            .world_mut_unchecked()
            .edit_human(puller, |human| human.location = Location::Outside);
        let target = plant_target(&f);
        // The mine holds coal to spare, but its driver's shift is too short to depart.
        f.seed(100, target);
        f.ctx.g.world_mut_unchecked().edit_human(f.driver, |human| {
            human.work.as_mut().unwrap().work_inter = RecTimeInterval::new((8, 0), (8, 2));
        });
        let activity = |f: &Fixture| f.ctx.g.read::<CargoBook>().warehouse_activity(id);
        f.update(2 * FREIGHT_MATCH_INTERVAL);
        assert_eq!(activity(&f), Some(WarehouseActivity::WaitingForTrucks));

        // With a driver on shift the depot is served.
        f.ctx.g.world_mut_unchecked().edit_human(f.driver, |human| {
            human.work.as_mut().unwrap().work_inter = RecTimeInterval::always();
        });
        f.update(3 * FREIGHT_MATCH_INTERVAL);
        assert_eq!(activity(&f), Some(WarehouseActivity::Moving));
    }

    #[test]
    fn freight3_exports_are_reported_per_company() {
        let mut f = Fixture::new();
        let SoulID::GoodsCompany(mine) = f.source.soul else {
            unreachable!()
        };
        let access = |f: &Fixture| f.ctx.g.read::<CargoBook>().export_access(mine);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(access(&f), Some(ExportAccess::NoStation));

        station(&mut f, false);
        f.update(2 * FREIGHT_MATCH_INTERVAL);
        assert_eq!(
            access(&f),
            Some(ExportAccess::Handoff),
            "no road to the station"
        );

        let mut f = Fixture::new();
        let terminal = station(&mut f, true);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(access(&f), Some(ExportAccess::ByTruck));
        // A full mine books and then sends an export truck.
        let plant = plant_target(&f);
        f.seed(32, plant);
        f.update(2 * FREIGHT_MATCH_INTERVAL);
        let flow = f.ctx.g.read::<CargoBook>().export_flow(f.source.building);
        assert!(flow.on_the_road > 0 && flow.booked == 0, "{flow:?}");

        let revision = f.ctx.g.read::<FreightTrace>().terminal_policy(terminal).revision;
        f.ctx.apply(&[WorldCommand::SetFreightTerminalPolicy {
            terminal,
            expected_policy_revision: revision,
            policy: FreightTerminalPolicy {
                admit_exports: false,
                ..FreightTerminalPolicy::default()
            },
        }]);
        f.update(3 * FREIGHT_MATCH_INTERVAL);
        assert_eq!(access(&f), Some(ExportAccess::NotAccepted));

        // A depot reports its exports too; a store that exports nothing does not.
        let depot = warehouse(&mut f, "small-depot");
        let SoulID::GoodsCompany(depot_id) = depot.soul else {
            unreachable!()
        };
        f.update(4 * FREIGHT_MATCH_INTERVAL);
        assert_eq!(
            f.ctx.g.read::<CargoBook>().export_access(depot_id),
            Some(ExportAccess::NotAccepted)
        );
        let plant = match f.destination.soul {
            SoulID::GoodsCompany(plant) => plant,
            _ => unreachable!(),
        };
        assert_eq!(f.ctx.g.read::<CargoBook>().export_access(plant), None);
    }

    #[test]
    fn whfix_depot_activity_names_why_it_is_idle() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        let SoulID::GoodsCompany(id) = depot.soul else {
            unreachable!()
        };
        let activity = |f: &Fixture, id| f.ctx.g.read::<CargoBook>().warehouse_activity(id);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(activity(&f, id), Some(WarehouseActivity::NoWorkers));

        warehouse_driver(&mut f, depot);
        f.update(2 * FREIGHT_MATCH_INTERVAL);
        assert_eq!(activity(&f, id), Some(WarehouseActivity::WaitingForSupply));

        let target = plant_target(&f);
        f.seed(100, target);
        f.update(3 * FREIGHT_MATCH_INTERVAL);
        assert_eq!(activity(&f, id), Some(WarehouseActivity::Moving));

        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        let SoulID::GoodsCompany(id) = depot.soul else {
            unreachable!()
        };
        warehouse_driver(&mut f, depot);
        let target = plant_target(&f);
        f.seed(0, target);
        f.ctx
            .g
            .write::<Market>()
            .produce(depot.soul, Fixture::coal(), 48);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(
            activity(&f, id),
            Some(WarehouseActivity::NothingBelowWatermark)
        );

        f.ctx
            .g
            .write::<Market>()
            .produce(depot.soul, Fixture::coal(), -48);
        f.ctx.remove_fixture_building(f.source.building);
        f.ctx.tick_fast();
        f.update(2 * FREIGHT_MATCH_INTERVAL);
        assert_eq!(activity(&f, id), Some(WarehouseActivity::NoSupplierInReach));
    }

    #[test]
    fn whfix_a_store_waits_for_its_truck_instead_of_importing_then_reorders() {
        let mut f = Fixture::with_companies("industrial-l1", "commercial-l1");
        let terminal = import_station(&mut f);
        let goods = ItemID::new("goods");
        let store = f.destination;
        let SoulID::GoodsCompany(store_id) = store.soul else {
            unreachable!()
        };
        {
            let mut market = f.ctx.g.write::<Market>();
            market.receive_freight(store.soul, goods, 2);
            market.produce(f.source.soul, goods, 16);
        }
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(f.manifest_units(), 16, "a truck is on its way to the store");

        // The store uses its last goods while the truck drives.
        f.ctx.g.world_mut_unchecked().companies[store_id]
            .comp
            .progress = 1.0;
        for _ in 0..10 {
            f.ctx.tick_fast();
        }
        let market = f.ctx.g.read::<Market>();
        assert_eq!(market.capital(store.soul, goods), 0, "no station import");
        assert!(market.inner()[&goods].buy_order(store.soul).is_none());
        drop(market);

        // Without the truck, the store orders an import and waits for it.
        f.ctx.remove_fixture_building(f.source.building);
        for _ in 0..=FREIGHT_MATCH_INTERVAL {
            f.ctx.tick_fast();
        }
        assert!(f.ctx.g.read::<CargoBook>().manifest_for(f.truck).is_none());
        assert_eq!(f.ctx.g.read::<Market>().capital(store.soul, goods), 0);
        let SoulID::FreightStation(station) = terminal.soul else {
            unreachable!()
        };
        assert!(
            f.ctx.g.get(station).unwrap().f.wanted_cargo > 0,
            "the station orders the store's goods once no truck is coming",
        );
    }

    /// Ticks until the driver rides the loaded truck on its planned route, and
    /// returns where that route ends.
    fn drive_off(f: &mut Fixture) -> geom::Vec3 {
        for _ in 0..5_000 {
            f.ctx.tick_fast();
            let world = f.ctx.g.world();
            let riding = world.humans[f.driver].location == Location::Vehicle(f.truck);
            if let Some(end) = world.vehicles[f.truck].it.end_pos().filter(|_| riding) {
                return end;
            }
        }
        panic!("the driver never drove off in the truck");
    }

    fn suspend(f: &mut Fixture, from: Endpoint, to: Endpoint, now: u64) {
        let map = f.ctx.g.map();
        f.ctx
            .g
            .write::<CargoBook>()
            .suspend_route(&map, from, to, now);
    }

    /// Unloads at the plant and leaves the driver there, so the empty return
    /// is still being tracked.
    fn unload_and_stay(f: &mut Fixture) -> u64 {
        let (driver, truck, destination) = (f.driver, f.truck, f.destination.building);
        let token = f.token();
        f.ctx
            .g
            .write::<CargoBook>()
            .loads
            .get_mut(&token)
            .unwrap()
            .used_truck = true;
        {
            let human = &mut f.ctx.g.world_mut_unchecked().humans[driver];
            human.location = Location::Building(destination);
            human.router.use_vehicle(Some(truck));
        }
        park_load_at(f, driver, truck, destination);
        assert!(complete_delivery(&mut f.ctx.g, token, driver, truck, destination).is_ok());
        assert!(f.ctx.g.read::<CargoBook>().returning.contains_key(&truck));
        elapsed_ticks(&f.ctx.g.resources).0
    }

    #[test]
    fn e2fix2_a_real_failed_reroute_gives_up_after_the_retry_window() {
        let mut f = Fixture::new();
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        let token = f.token();
        let end = drive_off(&mut f);

        // A road edit leaves the truck on a fragment that cannot reach the
        // plant, while the mine and the plant still reach each other.
        f.ctx
            .build_roads(&[vec3(700.0, 700.0, 0.0), vec3(900.0, 700.0, 0.0)]);
        let fragment = {
            let map = f.ctx.g.map();
            let (_, road) = map
                .roads()
                .iter()
                .find(|(_, road)| road.points().first().x >= 700.0)
                .unwrap();
            road.points().first().lerp(road.points().last(), 0.5)
        };
        {
            let truck = &mut f.ctx.g.world_mut_unchecked().vehicles[f.truck];
            truck.trans.pos = fragment;
            truck.it = Itinerary::wait_for_reroute(PathKind::Vehicle, end);
        }
        let mut retried = false;
        for _ in 0..ROUTING_RETRY_WINDOW + 2 * FREIGHT_MATCH_INTERVAL {
            f.ctx.tick_fast();
            if !f.ctx.g.read::<CargoBook>().loads.contains_key(&token) {
                break;
            }
            retried |= f.ctx.g.world().vehicles[f.truck]
                .it
                .is_wait_for_reroute()
                .is_some_and(|wait| wait > 0);
        }
        assert!(retried, "the router really tried and failed to reroute");
        let book = f.ctx.g.read::<CargoBook>();
        assert!(
            !book.loads.contains_key(&token),
            "a reroute that keeps failing gives up within the retry window"
        );
        assert!(book.suspended.contains_key(&(f.source, f.destination)));
    }

    #[test]
    fn e2fix2_recovering_an_empty_truck_leaves_the_drivers_other_trip_alone() {
        use crate::souls::human::HumanDecisionKind;

        let mut f = Fixture::new();
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        let started = unload_and_stay(&mut f);
        let elsewhere = f.ctx.build_house_near(vec2(100.0, 380.0));
        {
            let human = &mut f.ctx.g.world_mut_unchecked().humans[f.driver];
            let personal = human.router.personal_car;
            human.router.use_vehicle(personal);
            human.router.go_to(Destination::Building(elsewhere));
            human.decision.kind = HumanDecisionKind::GoTo(Destination::Building(elsewhere));
        }
        // The return outlasts a delivery window, so the truck is recovered.
        f.update(started + DELIVERY_EXPIRY);
        drain_commands(&mut f);
        assert!(f.ctx.g.read::<CargoBook>().returning.is_empty());
        let human = &f.ctx.g.world().humans[f.driver];
        assert_eq!(
            human.router.target_dest,
            Some(Destination::Building(elsewhere)),
            "an unrelated trip is not cancelled"
        );
        assert!(matches!(
            human.decision.kind,
            HumanDecisionKind::GoTo(Destination::Building(id)) if id == elsewhere
        ));
    }

    #[test]
    fn finalsim_replacing_a_truck_parked_away_leaves_the_drivers_other_trip_alone() {
        use crate::souls::human::HumanDecisionKind;

        let mut f = Fixture::new();
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        let started = unload_and_stay(&mut f);
        // The empty truck is parked at the plant, so recovery replaces it at the depot.
        let plant_door = f.ctx.g.map().buildings()[f.destination.building].door_pos;
        f.ctx.g.world_mut_unchecked().vehicles[f.truck].trans.pos = plant_door;
        let elsewhere = f.ctx.build_house_near(vec2(100.0, 380.0));
        {
            let human = &mut f.ctx.g.world_mut_unchecked().humans[f.driver];
            let personal = human.router.personal_car;
            human.router.use_vehicle(personal);
            human.router.go_to(Destination::Building(elsewhere));
            human.decision.kind = HumanDecisionKind::GoTo(Destination::Building(elsewhere));
        }
        f.ctx.g.set_info_observation(true);
        p12_seed_manifests(&f.ctx.g);
        let epoch = f.ctx.g.info_view_stamp().world_epoch;
        {
            let cargo = f.ctx.g.read::<CargoBook>();
            let drivers = cargo.manifest_drivers.lock().unwrap();
            assert!(drivers.ready(epoch));
            assert_eq!(drivers.get(epoch, f.truck).unwrap().driver, f.driver);
        }
        f.update(started + DELIVERY_EXPIRY);
        drain_commands(&mut f);
        drain_commands(&mut f);
        let SoulID::GoodsCompany(mine) = f.source.soul else {
            unreachable!()
        };
        let fleet = f.ctx.g.world().companies[mine].comp.trucks.clone();
        assert_ne!(fleet, vec![f.truck], "the truck was replaced");
        let human = &f.ctx.g.world().humans[f.driver];
        assert_eq!(
            human.router.target_dest,
            Some(Destination::Building(elsewhere)),
            "an unrelated trip is not cancelled"
        );
        assert!(
            matches!(
                human.work.as_ref().unwrap().kind,
                WorkKind::Driver { truck, .. } if fleet.contains(&truck)
            ),
            "the driver keeps the job with the replacement truck"
        );
        assert_eq!(p12_live_manifest(&f.ctx.g, fleet[0]).driver, Some(f.driver));
    }

    #[test]
    fn e2fix2_a_return_without_its_driver_brings_the_truck_back_to_the_depot() {
        for reason in ["despawned", "reassigned"] {
            let mut f = Fixture::new();
            f.seed(16, 1);
            f.update(FREIGHT_MATCH_INTERVAL);
            let started = unload_and_stay(&mut f);
            let (driver, truck) = (f.driver, f.truck);
            let plant_door = f.ctx.g.map().buildings()[f.destination.building].door_pos;
            // The empty truck is parked at the plant.
            f.ctx.g.world_mut_unchecked().vehicles[truck].trans.pos = plant_door;
            match reason {
                "despawned" => {
                    crate::souls::lifecycle::despawn_human(&mut f.ctx.g, driver);
                    drain_commands(&mut f);
                    assert!(f.ctx.g.get(driver).is_none());
                }
                "reassigned" => {
                    f.ctx.g.world_mut_unchecked().humans[driver]
                        .work
                        .as_mut()
                        .unwrap()
                        .kind = WorkKind::Worker;
                }
                _ => unreachable!(),
            }
            f.update(started + 1);
            drain_commands(&mut f);
            assert!(f.ctx.g.read::<CargoBook>().returning.is_empty(), "{reason}");
            let SoulID::GoodsCompany(mine) = f.source.soul else {
                unreachable!()
            };
            let depot_door = f.ctx.g.map().buildings()[f.source.building].door_pos;
            let fleet = f.ctx.g.world().companies[mine].comp.trucks.clone();
            assert_eq!(fleet.len(), 1, "{reason}");
            let at_depot = f.ctx.g.get(fleet[0]).is_some_and(|vehicle| {
                vehicle.trans.pos.distance(depot_door) <= crate::map_dynamic::NEAR_PARKING_RADIUS
            });
            assert!(at_depot, "{reason}: the truck is back at its depot");
        }
    }

    #[test]
    fn e2fix2_a_suspended_route_keeps_the_consumers_stock_back() {
        let mut f = Fixture::new();
        let terminal = station(&mut f, false);
        let SoulID::FreightStation(station_id) = terminal.soul else {
            unreachable!()
        };
        // The plant could take this much if its route were open.
        let wanted = plant_target(&f) as u32 - 1;
        let surplus = 16;
        f.seed((wanted + mine_keep() + surplus) as i32, 1);
        let (source, destination) = (f.source, f.destination);
        suspend(&mut f, source, destination, 0);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(f.reserved(), 0, "a suspended route is not reserved");
        assert_eq!(
            f.ctx.g.get(station_id).unwrap().f.waiting_cargo,
            surplus,
            "only stock an open route would leave over is exported"
        );
        assert_eq!(f.hand(f.source) as u32, wanted + mine_keep());

        // A depot keeps a locally used item below its high watermark.
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        warehouse_driver(&mut f, depot);
        let terminal = station(&mut f, true);
        let target = plant_target(&f);
        f.seed(0, target);
        f.ctx
            .g
            .write::<Market>()
            .produce(depot.soul, Fixture::coal(), 40);
        let destination = f.destination;
        suspend(&mut f, depot, destination, 0);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(incoming(&f, terminal.building, Fixture::coal()), 0);
        assert_eq!(f.hand(depot), 40);
    }

    #[test]
    fn e2fix2_setting_the_default_policy_explicitly_keeps_queued_exports() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        let (driver, _) = warehouse_driver(&mut f, depot);
        // The driver is away, so the export stays queued at the dock.
        f.ctx.g.world_mut_unchecked().humans[driver].location = Location::Outside;
        let terminal = station(&mut f, true);
        let flour = ItemID::new("flour");
        f.ctx.g.write::<Market>().produce(depot.soul, flour, 40);
        f.update(FREIGHT_MATCH_INTERVAL);
        let queued = |f: &Fixture| {
            f.ctx
                .g
                .read::<CargoBook>()
                .shipments
                .values()
                .filter(|s| s.destination == terminal)
                .count()
        };
        assert_eq!(queued(&f), 1);
        let default = GoodsCompanyID::new("small-depot")
            .prototype()
            .storage
            .as_ref()
            .unwrap()
            .default_policy;
        f.ctx.apply(&[WorldCommand::SetWarehousePolicy {
            building: depot.building,
            policy: default,
        }]);
        assert_eq!(queued(&f), 1, "an unchanged policy withdraws nothing");
        assert_eq!(f.ctx.g.read::<Market>().capital(depot.soul, flour), 24);
    }

    fn update_sim(sim: &mut Simulation, tick: u64) {
        *sim.write::<GameTime>() = GameTime::new(Tick(INITIAL_TICK + tick));
        let (world, resources) = sim.world_res();
        cargo_update(world, resources);
    }

    #[test]
    fn finalsim_a_suspended_route_stays_suspended_after_a_save() {
        let mut f = Fixture::new();
        // Road building elsewhere advances the topology generation, which a save does not keep.
        f.ctx
            .build_roads(&[vec3(700.0, 700.0, 0.0), vec3(900.0, 700.0, 0.0)]);
        assert!(f.ctx.g.map().walking_topology_generation > 0);
        let wanted = plant_target(&f) as u32 - 1;
        f.seed((wanted + mine_policy().capacity) as i32, 1);
        let (source, destination) = (f.source, f.destination);
        suspend(&mut f, source, destination, 0);

        let mut resumed: Simulation = Bincode::decode(&Bincode::encode(&f.ctx.g).unwrap()).unwrap();
        let held = |sim: &Simulation| {
            let map = sim.map();
            sim.write::<CargoBook>()
                .held_route(&map, source, destination, FREIGHT_MATCH_INTERVAL)
        };
        assert!(held(&f.ctx.g));
        assert!(held(&resumed), "the resumed run keeps the suspension");

        f.update(FREIGHT_MATCH_INTERVAL);
        update_sim(&mut resumed, FREIGHT_MATCH_INTERVAL);
        assert_eq!(
            f.reserved(),
            0,
            "the uninterrupted run holds the stock back"
        );
        assert_eq!(f.ctx.g.hashes(), resumed.hashes());
    }

    #[test]
    fn finalsim_a_road_edit_lifts_suspensions() {
        let mut f = Fixture::new();
        let (source, destination) = (f.source, f.destination);
        suspend(&mut f, source, destination, 0);
        // Building a new road is a topology edit that keeps both ends connected.
        f.ctx.apply(&[WorldCommand::MapMakeConnection {
            from: crate::map::MapProject::ground(vec3(700.0, 700.0, 0.0)),
            to: crate::map::MapProject::ground(vec3(900.0, 700.0, 0.0)),
            inter: None,
            pat: crate::map::LanePatternBuilder::default().build(),
        }]);
        let map = f.ctx.g.map();
        assert!(!f.ctx.g.write::<CargoBook>().held_route(
            &map,
            source,
            destination,
            FREIGHT_MATCH_INTERVAL
        ));
    }

    #[test]
    fn finalsim_queued_shipments_wait_for_the_match_after_a_load() {
        let mut f = Fixture::new();
        f.ctx.g.world_mut_unchecked().humans[f.driver].location = Location::Outside;
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert_eq!(f.reserved(), 16, "queued: the driver is away");
        // The driver loses the job between matches. The uninterrupted run only notices at the
        // next match, and so must the resumed one.
        f.ctx.g.world_mut_unchecked().companies[match f.source.soul {
            SoulID::GoodsCompany(id) => id,
            _ => unreachable!(),
        }]
        .comp
        .driver = None;
        let mut resumed: Simulation = Bincode::decode(&Bincode::encode(&f.ctx.g).unwrap()).unwrap();
        f.update(FREIGHT_MATCH_INTERVAL + 1);
        update_sim(&mut resumed, FREIGHT_MATCH_INTERVAL + 1);
        assert_eq!(f.reserved(), 16);
        assert_eq!(f.ctx.g.hashes(), resumed.hashes());
    }

    #[test]
    fn finalsim_a_truck_that_stops_moving_releases_its_load() {
        let mut f = Fixture::new();
        f.seed(16, 1);
        f.update(FREIGHT_MATCH_INTERVAL);
        let token = f.token();
        drive_off(&mut f);
        let start = elapsed_ticks(&f.ctx.g.resources).0;
        // The truck stands still from here on, without a routing error.
        f.update(start + 1);
        f.update(start + LOAD_STALL_TICKS / 2);
        let mut resumed: Simulation = Bincode::decode(&Bincode::encode(&f.ctx.g).unwrap()).unwrap();
        assert!(f.ctx.g.read::<CargoBook>().loads.contains_key(&token));
        f.update(start + 1 + LOAD_STALL_TICKS);
        update_sim(&mut resumed, start + 1 + LOAD_STALL_TICKS);
        assert_eq!(
            f.ctx.g.hashes(),
            resumed.hashes(),
            "the stall timer is saved"
        );
        drain_commands(&mut f);
        let book = f.ctx.g.read::<CargoBook>();
        assert!(
            !book.loads.contains_key(&token),
            "a stalled load is released"
        );
        assert!(
            book.suspended.is_empty(),
            "a jam does not suspend the route"
        );
        assert!(!book
            .inputs_in_transit(start + 1 + LOAD_STALL_TICKS)
            .contains(&(f.destination.soul, Fixture::coal())));
        drop(book);
        assert_eq!((f.hand(f.source), f.hand(f.destination)), (16, 1));
        assert!(f.ctx.g.world().humans[f.driver].location != Location::Vehicle(f.truck));
    }

    #[test]
    fn finalsim_a_store_imports_once_its_truck_is_overdue() {
        for overdue in [false, true] {
            let mut f = Fixture::with_companies("industrial-l1", "commercial-l1");
            import_station(&mut f);
            let goods = ItemID::new("goods");
            let store = f.destination;
            let SoulID::GoodsCompany(store_id) = store.soul else {
                unreachable!()
            };
            {
                let mut market = f.ctx.g.write::<Market>();
                market.receive_freight(store.soul, goods, 2);
                market.produce(f.source.soul, goods, 16);
            }
            f.update(FREIGHT_MATCH_INTERVAL);
            assert_eq!(f.manifest_units(), 16, "a truck is on its way to the store");
            if overdue {
                let now = elapsed_ticks(&f.ctx.g.resources).0;
                for load in f.ctx.g.write::<CargoBook>().loads.values_mut() {
                    load.due_at = now;
                }
            }
            f.ctx.g.world_mut_unchecked().companies[store_id]
                .comp
                .progress = 1.0;
            // The store uses its stock, then the next match decides on an import.
            for _ in 0..=FREIGHT_MATCH_INTERVAL {
                f.ctx.tick_fast();
            }
            assert_eq!(
                matches!(
                    f.ctx.g.read::<CargoBook>().import_status(store.soul),
                    Some(ImportStatus::Waiting { .. })
                ),
                overdue,
                "the station takes an order from the store only while its truck is overdue",
            );
        }
    }

    #[test]
    fn finalsim_held_stock_is_not_booked_as_shipped() {
        let mut f = Fixture::new();
        let depot = warehouse(&mut f, "small-depot");
        warehouse_driver(&mut f, depot);
        f.seed(0, 1);
        f.ctx
            .g
            .write::<Market>()
            .produce(depot.soul, Fixture::coal(), 40);
        let destination = f.destination;
        suspend(&mut f, depot, destination, 0);
        f.update(FREIGHT_MATCH_INTERVAL);
        let SoulID::GoodsCompany(id) = depot.soul else {
            unreachable!()
        };
        assert_eq!(f.hand(depot), 40);
        assert!(
            !f.ctx.g.read::<CargoBook>().is_restocking(id),
            "40 units held back on site are above the low watermark"
        );
    }

    #[test]
    fn finalsim_a_held_reorder_leaves_stock_for_an_open_consumer() {
        let mut f = Fixture::new();
        // A second plant on the plant's road, farther from the mine.
        let road = f.ctx.g.map().buildings()[f.destination.building].connected_road;
        let proto = GoodsCompanyID::new("coal-power-plant");
        let building = f
            .ctx
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(480.0, 467.0), Vec2::X, 20.0, 20.0),
                BuildingKind::GoodsCompany(proto),
                BuildingGen::CenteredDoor {
                    vertical_factor: 1.0,
                },
                None,
                road,
            )
            .unwrap();
        f.ctx.g.write::<BuildingInfos>().insert(building);
        let soul = company_soul(&mut f.ctx.g, building, proto).unwrap();
        let open = Endpoint { soul, building };
        let target = plant_target(&f);
        f.seed(target, 0);
        // The nearer plant's route failed and is cooling down.
        let (source, held) = (f.source, f.destination);
        suspend(&mut f, source, held, 0);
        f.update(FREIGHT_MATCH_INTERVAL);
        assert!(
            incoming(&f, open.building, Fixture::coal()) > 0,
            "the reachable plant is served before stock is held for the suspended one"
        );
        assert_eq!(incoming(&f, held.building, Fixture::coal()), 0);
    }

    fn import_spend(f: &Fixture) -> i128 {
        f.ctx.g.read::<Budget>().total(BudgetCategory::TradeImport)
    }

    #[test]
    fn imports_a_market_pass_leaves_the_store_order_open() {
        let mut f = Fixture::with_companies("industrial-l1", "commercial-l1");
        station(&mut f, true);
        let goods = ItemID::new("goods");
        let store = f.destination.soul;
        let before = import_spend(&f);
        let (world, resources) = f.ctx.g.world_res();
        crate::economy::market_update(world, resources);
        let market = f.ctx.g.read::<Market>();
        assert_eq!(market.capital(store, goods), 0, "no goods land instantly");
        assert_eq!(market.inner()[&goods].buy_order(store).unwrap().qty, 2);
        drop(market);
        assert_eq!(import_spend(&f), before, "nothing is paid before delivery");
    }

    #[test]
    fn imports_need_a_road_route_to_a_station() {
        let mut f = Fixture::new();
        let terminal = station(&mut f, false);
        let SoulID::FreightStation(station) = terminal.soul else {
            unreachable!()
        };
        let before = import_spend(&f);
        for _ in 0..=2 * FREIGHT_MATCH_INTERVAL {
            f.ctx.tick_fast();
        }
        assert_eq!(f.hand(f.destination), 0, "no import without a road route");
        assert_eq!(f.ctx.g.get(station).unwrap().f.wanted_cargo, 0);
        assert_eq!(import_spend(&f), before);
    }

    fn spawn_train(f: &mut Fixture) {
        let outside = {
            let map = f.ctx.g.map();
            map.buildings()[map.external_train_stations[0]]
                .obb
                .center()
                .z0()
        };
        let rail = f
            .ctx
            .g
            .map()
            .nearest_lane(outside, LaneKind::Rail, None)
            .unwrap();
        f.ctx.apply(&[WorldCommand::SpawnTrain {
            wagons: vec![prototypes::RollingStockID::new("locomotive")],
            lane: rail,
            dist: 32.0,
        }]);
    }

    /// A station inside the ring road with simulated rail service. Tests using
    /// this fixture unload orders directly so they can exercise the road leg.
    fn import_station(f: &mut Fixture) -> Endpoint {
        let terminal = station(f, true);
        spawn_train(f);
        rail_served(f, terminal)
    }

    /// A rail-served station at an explicit position and frontage road. The
    /// caller is responsible for having a train in play (see `spawn_train`).
    fn import_station_at(f: &mut Fixture, position: Vec2, road: RoadID) -> Endpoint {
        let terminal = station_at(f, position, Some(road));
        rail_served(f, terminal)
    }

    /// Simulated rail service for one station: no automatic train calls and a
    /// forced gate to the outside market, so tests unload orders directly.
    fn rail_served(f: &mut Fixture, terminal: Endpoint) -> Endpoint {
        f.ctx.apply(&[WorldCommand::SetFreightTerminalPolicy {
            terminal,
            expected_policy_revision: 0,
            policy: FreightTerminalPolicy {
                max_calls: 0,
                ..FreightTerminalPolicy::default()
            },
        }]);
        force_rail_gate(f, terminal);
        terminal
    }

    /// Re-points one station's rail gate at the outside market. Road edits drop
    /// the route cache, so a test that cuts a road re-inserts the gate for the
    /// stations it still expects to have rail service.
    fn force_rail_gate(f: &mut Fixture, terminal: Endpoint) {
        let map = f.ctx.g.map();
        let mut book = f.ctx.g.write::<CargoBook>();
        book.routes.refresh(&map);
        let outside = map.external_train_stations[0];
        let market = map.get(outside).unwrap();
        let gate = RailAnchor::for_market(&map, market)[0];
        book.routes.rail.insert(
            terminal.building,
            vec![RailGate {
                outside,
                gate,
                berth: gate,
            }],
        );
    }

    #[test]
    fn hotfix0161e_imports_release_an_unreachable_order_and_reroute_the_shortfall() {
        use crate::map::{LanePatternBuilder, ProjectFilter};

        let mut f = Fixture::with_companies("industrial-l1", "commercial-l1");
        let goods = ItemID::new("goods");
        let buyer = f.destination;
        let target = u64::from(import_target(
            fixture_input(&f.ctx.g, buyer, goods).unwrap(),
        ));

        // Station A hangs off a stub sprouting from the ring's south-east corner:
        // a link road runs from that corner out to A's frontage road Ra. Cutting
        // the link leaves both frontages intact but strands A's road component
        // away from the buyer. Station B sits on the far north road, reachable by
        // road and rail the whole time. A is the nearer terminal, so it wins the
        // order first.
        let (link, ra) = {
            let mut map = f.ctx.g.map_mut();
            let pat = LanePatternBuilder::default().build();
            let corner = map.project(vec3(500.0, 500.0, 0.0), 0.0, ProjectFilter::ALL);
            let knee = map.project(vec3(560.0, 500.0, 0.0), 0.0, ProjectFilter::ALL);
            let link = map
                .make_connection(corner, knee, None, &pat)
                .expect("link road")
                .1;
            let knee = map.project(vec3(560.0, 500.0, 0.0), 0.0, ProjectFilter::ALL);
            let tip = map.project(vec3(560.0, 580.0, 0.0), 0.0, ProjectFilter::ALL);
            let ra = map
                .make_connection(knee, tip, None, &pat)
                .expect("frontage road")
                .1;
            (link, ra)
        };
        let a = import_station_at(&mut f, vec2(560.0, 540.0), ra);
        let north = road_along(&f, None, Some(100.0));
        let b = import_station_at(&mut f, vec2(150.0, 132.0), north);
        spawn_train(&mut f);

        let ordered = |f: &Fixture, station: Endpoint| -> u64 {
            f.ctx
                .g
                .read::<CargoBook>()
                .imports
                .get(&station)
                .map_or(0, |desk| {
                    desk.orders
                        .iter()
                        .filter(|order| order.quantity.item == goods)
                        .map(|order| u64::from(order.quantity.units))
                        .sum()
                })
        };

        for _ in 0..=FREIGHT_MATCH_INTERVAL {
            f.ctx.tick_fast();
        }
        assert_eq!(ordered(&f, a), target, "the nearer terminal wins the order");
        assert_eq!(ordered(&f, b), 0);

        // Cut the link: A keeps its frontage record but can no longer reach the
        // buyer by road. The open reservation is released and the shortfall is
        // reordered from B.
        f.ctx.apply(&[WorldCommand::MapRemoveRoad(link)]);
        force_rail_gate(&mut f, b);
        for _ in 0..=FREIGHT_MATCH_INTERVAL {
            f.ctx.tick_fast();
        }
        assert_eq!(ordered(&f, a), 0, "the unreachable reservation is released");
        assert_eq!(ordered(&f, b), target, "the shortfall is reordered from B");

        // Restoring the link must not produce a second order or delivery.
        {
            let mut map = f.ctx.g.map_mut();
            let pat = LanePatternBuilder::default().build();
            let corner = map.project(vec3(500.0, 500.0, 0.0), 0.0, ProjectFilter::ALL);
            let knee = map.project(vec3(560.0, 500.0, 0.0), 0.0, ProjectFilter::ALL);
            map.make_connection(corner, knee, None, &pat)
                .expect("relink the cut stub");
        }
        force_rail_gate(&mut f, a);
        force_rail_gate(&mut f, b);
        for _ in 0..=FREIGHT_MATCH_INTERVAL {
            f.ctx.tick_fast();
        }
        assert_eq!(ordered(&f, a), 0, "restoring A adds no second order");
        assert_eq!(ordered(&f, b), target, "B keeps the single order");
    }

    /// A partial-load companion to the reroute test above: station A already
    /// holds part of the target as stock, so it covers that share itself and only
    /// the exact remainder goes on order by rail. The partial load must still
    /// reach the buyer.
    #[test]
    fn hotfix0161e_partial_load_at_a_station_keeps_the_remainder_and_delivers() {
        let mut f = Fixture::with_companies("industrial-l1", "commercial-l1");
        let goods = ItemID::new("goods");
        let buyer = f.destination;
        let target = import_target(fixture_input(&f.ctx.g, buyer, goods).unwrap());
        let a = import_station(&mut f);

        // Seed A with a strict subset of the target before any order is placed.
        let held = (target / 2).max(1);
        assert!(held < target, "a partial load must be a strict subset");
        f.ctx
            .g
            .write::<CargoBook>()
            .imports
            .entry(a)
            .or_default()
            .restock(&[ItemQuantity {
                item: goods,
                units: held,
            }]);

        let ordered = |f: &Fixture| -> u64 {
            f.ctx
                .g
                .read::<CargoBook>()
                .imports
                .get(&a)
                .map_or(0, |desk| {
                    desk.orders
                        .iter()
                        .filter(|order| order.quantity.item == goods)
                        .map(|order| u64::from(order.quantity.units))
                        .sum()
                })
        };
        let on_rail = |f: &Fixture| -> u64 {
            f.ctx
                .g
                .read::<CargoBook>()
                .imports
                .get(&a)
                .map_or(0, |desk| desk.on_rail.get(&goods).copied().unwrap_or(0))
        };
        let stock = |f: &Fixture| -> u64 {
            f.ctx
                .g
                .read::<CargoBook>()
                .import_stock(a.building)
                .get(&goods)
                .copied()
                .unwrap_or(0)
        };

        for _ in 0..=FREIGHT_MATCH_INTERVAL {
            f.ctx.tick_fast();
        }
        assert_eq!(
            ordered(&f),
            u64::from(target),
            "A's stock does not shrink the order itself"
        );
        assert_eq!(
            on_rail(&f),
            u64::from(target) - u64::from(held),
            "A covers its own stock; only the exact remainder is reordered"
        );

        // The partial load at A is carried to the buyer: delivery is eventual.
        let mut delivered = false;
        for _ in 0..TRUCK_TRIP {
            f.ctx.tick_fast();
            let credited = f.ctx.g.read::<Market>().capital(buyer.soul, goods) > 0;
            let drawn = stock(&f) < u64::from(held);
            if credited || drawn {
                delivered = true;
                break;
            }
        }
        assert!(
            delivered,
            "the partial load held at A is eventually delivered"
        );
    }

    #[test]
    fn z3_fix_station_aggregates_and_bounds_transfers() {
        let mut f = Fixture::with_companies("industrial-l1", "commercial-l1");
        let station = import_station(&mut f);
        let buyer = f.destination;
        let item = ItemID::new("goods");
        let other = ItemID::new("flour");
        let mut buyers = slotmapd::SlotMap::<CompanyID, ()>::with_key();
        let mut book = CargoBook::default();
        let desk = book.imports.entry(station).or_default();
        for buyer in std::iter::once(buyer).chain((0..4).map(|_| Endpoint {
            soul: SoulID::GoodsCompany(buyers.insert(())),
            building: BuildingID::default(),
        })) {
            desk.place(ImportOrder {
                buyer,
                quantity: ItemQuantity {
                    item,
                    units: 1_073_741_823,
                },
                ordered_at: 0,
            });
        }
        let order = desk.orders[0];
        desk.place(ImportOrder {
            quantity: ItemQuantity {
                item: other,
                units: 1_000_000_000,
            },
            ..order
        });
        assert_eq!(desk.ordered(item), 5_368_709_115);
        assert_eq!(desk.on_rail_units(), 6_368_709_115);
        assert_eq!(desk.wanted_cargo(), u32::MAX);
        assert_eq!(book.unload_train(station.soul, TRAIN_CAPACITY), u32::MAX);
        assert_eq!(
            book.import_stock(station.building).values().sum::<u64>(),
            100
        );
        assert_eq!(book.unload_train(station.soul, u32::MAX), 2_073_741_720);
        assert_eq!(book.unload_train(station.soul, u32::MAX), 0);
        let stock = book.import_stock(station.building);
        assert_eq!(stock[&item], 5_368_709_115);
        assert_eq!(stock[&other], 1_000_000_000);

        let door = f.ctx.g.map().get(station.building).unwrap().door_pos;
        let truck = spawn_truck_at_depot(&mut f.ctx.g, door);
        book.station_trucks.insert(
            truck,
            StationTruck {
                station,
                trip: None,
            },
        );
        let (world, resources) = f.ctx.g.world_res();
        let map = resources.read::<Map>();
        book.routes.refresh(&map);
        dispatch_station_trucks(&mut book, world, resources, &map, 1);
        let trip = book.station_trucks[&truck].trip.as_ref().unwrap();
        assert_eq!(trip.buyer, buyer);
        assert_eq!(trip.items.len(), 1);
        assert_eq!(trip.items[0].item, item);
        assert_eq!(trip.items[0].units, STATION_TRUCK_CAPACITY);
        let stock = book.import_stock(station.building);
        assert_eq!(
            stock[&item],
            5_368_709_115 - u64::from(STATION_TRUCK_CAPACITY)
        );
    }

    #[test]
    fn z3_fix_live_road_and_station_reorders_follow_effective_cadence() {
        let goods = ItemID::new("goods");
        let run = |scale| {
            TEST_BATCH_TICKS_SCALE.set(scale);
            let mut road = Fixture::with_companies("industrial-l1", "commercial-l1");
            road.ctx
                .g
                .write::<Market>()
                .produce(road.source.soul, goods, 120);
            let (world, resources) = road.ctx.g.world_res();
            let map = resources.read::<Map>();
            let infos = resources.read::<BuildingInfos>();
            let mut book = resources.write::<CargoBook>();
            match_shipments(
                &mut book,
                world,
                resources,
                &map,
                &infos,
                0,
                &BTreeSet::new(),
            );
            let road_order = book.queued()[&(road.destination, goods)];

            let mut rail = Fixture::with_companies("industrial-l1", "commercial-l1");
            let station = import_station(&mut rail);
            let buyer = rail.destination;
            let door = rail.ctx.g.map().get(buyer.building).unwrap().door_pos;
            rail.ctx
                .g
                .write::<Market>()
                .buy(buyer.soul, door.xy(), goods, 2);
            rail.update(FREIGHT_MATCH_INTERVAL);
            let station_order = rail.ctx.g.read::<CargoBook>().imports[&station].ordered(goods);
            TEST_BATCH_TICKS_SCALE.set(1.0);
            (road_order, station_order)
        };
        // Keep both station targets below the truck limit so the rate can affect them.
        let (road, station) = run(4.0);
        let (faster_road, faster_station) = run(2.0);
        assert!(faster_road > road, "{faster_road} vs {road}");
        assert!(faster_station > station, "{faster_station} vs {station}");
        assert!(faster_station <= u64::from(STATION_TRUCK_CAPACITY));
    }

    #[test]
    fn imports_need_platform_track_with_a_rail_route_outside() {
        let mut f = Fixture::new();
        let road = road_along(&f, None, Some(500.0));
        let terminal = station_at(&mut f, vec2(370.0, 533.0), Some(road));
        let SoulID::FreightStation(id) = terminal.soul else {
            unreachable!()
        };
        let stop = train_stop(&f.ctx.g.get(id).unwrap().trans);
        let served = |f: &Fixture| {
            let map = f.ctx.g.map();
            let served = f
                .ctx
                .g
                .write::<CargoBook>()
                .routes
                .rail_gates(&map, terminal.building, stop)
                .is_empty();
            !served
        };
        assert!(!served(&f), "no platform track");
        {
            let mut map = f.ctx.g.map_mut();
            let platform = map.project(stop, 0.0, crate::map::ProjectFilter::ALL);
            // The outside track's junction with the main line.
            let junction = map.project(
                vec3(3036.0, 222.0, 0.0),
                10.0,
                crate::map::ProjectFilter::INTER,
            );
            // Leave the junction straight on from the outside track, then
            // curve round to the platform, since trains cannot take sharp turns.
            let bend = vec2(3036.0, stop.y);
            let rail = crate::map::LanePatternBuilder::new().rail(true).build();
            map.make_connection(junction, platform, Some(bend), &rail)
                .unwrap();
        }
        assert!(served(&f), "a spur to the outside track");
    }

    fn platform_with_competing_track(parallel: bool) {
        use crate::map::{LanePatternBuilder, MapProject, ProjectKind};

        drop(TestCtx::new_fast());
        let sim = Simulation::new_authored_town(crate::AuthoredTownOptions::default()).unwrap();
        let mut map = sim.map_mut();
        let rail = LanePatternBuilder::new().rail(true).build();
        let (platform_end, platform) = map
            .make_connection(
                MapProject::ground(vec3(220.0, 800.0, 56.0)),
                MapProject::ground(vec3(1350.0, 800.0, 56.0)),
                None,
                &rail,
            )
            .unwrap();
        let (start, end) = if parallel {
            (vec3(500.0, 754.0, 10.0), vec3(1350.0, 754.0, 10.0))
        } else {
            (vec3(960.0, 570.0, 30.0), vec3(960.0, 1070.0, 30.0))
        };
        let (other_end, other) = map
            .make_connection(
                MapProject::ground(start),
                MapProject::ground(end),
                None,
                &rail,
            )
            .unwrap();
        let junction = |id| crate::map::MapProject {
            kind: ProjectKind::Intersection(id),
            pos: map.intersections()[id].pos,
        };
        let from = junction(platform_end);
        let to = junction(other_end);
        map.make_connection(from, to, Some(vec2(1570.0, 950.0)), &rail)
            .unwrap();

        let east = map.roads()[platform]
            .lanes_iter()
            .find_map(|(id, _)| {
                let lane = &map.lanes()[id];
                (lane.points.first().x < lane.points.last().x).then_some(id)
            })
            .unwrap();
        let market = map.lanes()[east].points.point_along(150.0);
        let gen = BuildingGen::CenteredDoor {
            vertical_factor: 1.0,
        };
        let outside = map
            .build_special_building(
                &OBB::new(market.xy(), Vec2::X, 30.0, 10.0),
                BuildingKind::ExternalTrading,
                gen,
                None,
                None,
            )
            .unwrap();
        let center = vec2(885.0, 760.0);
        let terminal = map
            .build_special_building(
                &OBB::new(center, Vec2::X, 30.0, 12.0),
                BuildingKind::RailFreightStation(prototypes::FreightStationPrototypeID::new(
                    "freight-station",
                )),
                gen,
                None,
                None,
            )
            .unwrap();
        let stop = train_stop(&geom::Transform::new_dir(
            center.z(map.buildings()[terminal].height),
            geom::Vec3::X,
        ));
        let decoy = RailAnchor::near(&map, stop).unwrap();
        assert_eq!(
            map.lanes()[decoy.lane].parent,
            other,
            "fixture needs a closer track"
        );
        let gate = RailAnchor::near(&map, market).unwrap();
        let departure = gate.departure_point(&map, gate).unwrap();
        assert!(decoy
            .route(Tick(0), &map, departure.position, gate.lane)
            .is_some());
        assert!(gate
            .route(Tick(0), &map, decoy.position, decoy.lane)
            .is_some());

        let mut cache = RouteCache::default();
        let gates = cache.rail_gates(&map, terminal, stop);
        assert_eq!(gates.len(), 1);
        assert_eq!(gates[0].outside, outside);
        assert_eq!(
            gates[0].berth.lane, east,
            "dispatch must use the platform track"
        );
    }

    #[test]
    fn rail_dispatch_ignores_connected_crossing_track() {
        platform_with_competing_track(false);
    }

    #[test]
    fn rail_dispatch_ignores_connected_parallel_track_on_the_wrong_side() {
        platform_with_competing_track(true);
    }

    #[test]
    fn p8_imports_see_an_authored_market_and_require_a_serving_train() {
        use crate::map::{LanePatternBuilder, MapProject, RailMarketSite};
        use crate::world_command::CommandOutcomes;
        use crate::AuthoredTownOptions;

        drop(TestCtx::new_fast());
        let mut sim = Simulation::new_authored_town(AuthoredTownOptions::default()).unwrap();
        let light_road = LanePatternBuilder::new().build();
        let railway = LanePatternBuilder::new().rail(true).build();
        sim.apply_commands([&WorldCommand::MapMakeConnection {
            from: MapProject::ground(vec3(350.0, 560.0, 10.0)),
            to: MapProject::ground(vec3(350.0, 855.0, 10.0)),
            inter: None,
            pat: LanePatternBuilder::new().rail(true).one_way(true).build(),
        }]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        let crossing = sim.map().lanes().values().next().unwrap().id;

        sim.apply_commands([
            &WorldCommand::MapMakeConnection {
                from: MapProject::ground(vec3(100.0, 625.0, 10.0)),
                to: MapProject::ground(vec3(1000.0, 625.0, 10.0)),
                inter: None,
                pat: light_road,
            },
            &WorldCommand::MapMakeConnection {
                from: MapProject::ground(vec3(100.0, 700.0, 10.0)),
                to: MapProject::ground(vec3(1000.0, 700.0, 10.0)),
                inter: None,
                pat: railway.clone(),
            },
        ]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0, 1]);
        sim.apply_commands([&WorldCommand::MapMakeConnection {
            from: MapProject::ground(vec3(150.0, 875.0, 10.0)),
            to: MapProject::ground(vec3(400.0, 875.0, 10.0)),
            inter: None,
            pat: railway,
        }]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        let (road, lane, crossing_offset, gate_offset, gate, dir, platform) = {
            let map = sim.map();
            let road = map
                .lanes()
                .values()
                .find(|lane| lane.kind == LaneKind::Driving)
                .unwrap()
                .parent;
            let rail = map
                .lanes()
                .values()
                .find(|lane| {
                    lane.kind == LaneKind::Rail && lane.points.first().x < lane.points.last().x
                })
                .unwrap();
            let crossing_x = map.get(crossing).unwrap().points.first().x;
            let mut on_crossing = rail.points.point_along(200.0);
            on_crossing.x = crossing_x;
            let crossing_offset = rail.points.length_at_proj(rail.points.project(on_crossing));
            let gate_offset = crossing_offset + 85.0;
            let (gate, dir) = rail.points.point_dir_along(gate_offset);
            (
                road,
                rail.id,
                crossing_offset,
                gate_offset,
                gate,
                dir,
                rail.points.point_along(600.0),
            )
        };
        let station_proto = prototypes::FreightStationPrototypeID::new("freight-station");
        let store_proto = GoodsCompanyID::new("commercial-l1");
        let station_centre = (platform - dir * 75.0 + dir.perp_up() * 40.0).xy();
        let store_centre = vec2(350.0, 660.0);
        let build = |centre, direction, kind| {
            let building = sim
                .map_mut()
                .build_special_building(
                    &OBB::new(centre, direction, 12.0, 12.0),
                    kind,
                    BuildingGen::CenteredDoor {
                        vertical_factor: 1.0,
                    },
                    None,
                    Some(road),
                )
                .unwrap();
            sim.write::<BuildingInfos>().insert(building);
            building
        };
        let terminal = build(
            station_centre,
            dir.xy(),
            BuildingKind::RailFreightStation(station_proto),
        );
        let store = build(
            store_centre,
            Vec2::X,
            BuildingKind::GoodsCompany(store_proto),
        );
        let station =
            crate::souls::freight_station::freight_station_soul(&mut sim, terminal, station_proto)
                .unwrap();
        let buyer = company_soul(&mut sim, store, store_proto).unwrap();
        sim.write::<Market>()
            .buy(buyer, store_centre, ItemID::new("goods"), 2);
        let stop = train_stop(&sim.get(station).unwrap().trans);
        let isolated_lane = sim
            .map()
            .lanes()
            .values()
            .find(|track| track.kind == LaneKind::Rail && track.points.first().y > 800.0)
            .unwrap()
            .id;
        sim.apply_commands([&WorldCommand::SpawnTrain {
            wagons: vec![prototypes::RollingStockID::new("locomotive")],
            lane: isolated_lane,
            dist: 100.0,
        }]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        let update = |sim: &mut Simulation, elapsed| {
            *sim.write::<GameTime>() = GameTime::new(Tick(INITIAL_TICK + elapsed));
            let (world, resources) = sim.world_res();
            cargo_update(world, resources);
        };
        update(&mut sim, FREIGHT_MATCH_INTERVAL);
        assert_eq!(sim.read::<CargoBook>().routes.rail[&terminal].len(), 0);
        assert!(sim.read::<CargoBook>().imports.is_empty());
        assert!(matches!(
            sim.read::<CargoBook>().import_status(buyer),
            Some(ImportStatus::NoRoute)
        ));

        let topology = sim.map().walking_topology_generation;
        sim.place_authored_rail_market(RailMarketSite {
            footprint: OBB::new(gate.xy(), dir.xy(), 100.0, 24.0),
            service_lane: lane,
            service_offset: gate_offset,
            platform_stop: stop,
            consist_length_m: 100.0,
        })
        .unwrap();
        assert_eq!(sim.map().walking_topology_generation, topology);
        let isolated = sim
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(250.0, 850.0), Vec2::X, 12.0, 12.0),
                BuildingKind::ExternalTrading,
                BuildingGen::CenteredDoor {
                    vertical_factor: 1.0,
                },
                None,
                None,
            )
            .unwrap();
        sim.map_mut().external_train_stations.rotate_right(1);
        assert_eq!(sim.map().external_train_stations[0], isolated);

        update(&mut sim, 2 * FREIGHT_MATCH_INTERVAL);
        {
            let book = sim.read::<CargoBook>();
            assert_eq!(book.routes.rail[&terminal].len(), 1);
            assert_eq!(book.import_status(buyer), Some(ImportStatus::NoRoute));
            assert!(book.imports.is_empty());
        }
        sim.apply_commands([&WorldCommand::SpawnTrain {
            wagons: vec![prototypes::RollingStockID::new("locomotive")],
            lane,
            dist: crossing_offset,
        }]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        let (serving_train, train) = sim.world().trains.iter().last().unwrap();
        assert_eq!(train_lane(&sim.map(), train), Some(lane));
        assert_eq!(
            sim.map()
                .nearest_lane(train.trans.pos, LaneKind::Rail, Some(50.0)),
            Some(crossing)
        );

        let endpoint = Endpoint {
            soul: SoulID::FreightStation(station),
            building: terminal,
        };
        let open = FreightTerminalPolicy::default();
        let policy = |revision, policy| WorldCommand::SetFreightTerminalPolicy {
            terminal: endpoint,
            expected_policy_revision: revision,
            policy,
        };
        sim.apply_commands([&policy(
            0,
            FreightTerminalPolicy {
                admit_imports: false,
                ..open
            },
        )]);
        update(&mut sim, 3 * FREIGHT_MATCH_INTERVAL);
        let book = sim.read::<CargoBook>();
        assert_eq!(book.routes.rail[&terminal].len(), 1);
        assert_eq!(book.import_status(buyer), Some(ImportStatus::Held));
        assert!(book
            .import_problems(3 * FREIGHT_MATCH_INTERVAL)
            .no_route
            .is_empty());
        let SoulID::GoodsCompany(owner) = buyer else {
            unreachable!()
        };
        let demand = DemandKey {
            building: store,
            owner,
            item: ItemID::new("goods"),
        };
        let view = book.freight_demand(&sim, demand).unwrap();
        assert_eq!(view.on_hand, 0);
        assert_eq!(view.ordered, 0);
        assert_eq!(view.blocker, Some(ImportBlocker::AdmissionHeld(endpoint)));
        drop(book);

        sim.apply_commands([&policy(1, open)]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        update(&mut sim, 4 * FREIGHT_MATCH_INTERVAL);
        let book = sim.read::<CargoBook>();
        assert!(matches!(
            book.import_status(buyer),
            Some(ImportStatus::Waiting { .. })
        ));
        assert!(book.freight_demand(&sim, demand).unwrap().ordered > 0);
        drop(book);

        let mut schedule = Simulation::schedule();
        assert!(
            (0..2000).any(|_| {
                sim.tick(&mut schedule, &[]);
                sim.world().freight_stations[station]
                    .f
                    .trains
                    .iter()
                    .any(|&(id, _)| id == serving_train)
            }),
            "the train on the service track was never assigned to the admitted import"
        );
    }

    /// Long enough for a station truck to drive across the fixture town. Vehicles
    /// move in real time.
    const TRUCK_TRIP: u64 = 6 * 60 * TICKS_PER_REALTIME_SECOND;

    fn station_trucks_parked(f: &Fixture) -> bool {
        let book = f.ctx.g.read::<CargoBook>();
        !book.station_trucks.is_empty()
            && book.station_trucks.iter().all(|(&truck, fleet)| {
                fleet.trip.is_none()
                    && matches!(
                        f.ctx.g.world().vehicles[truck].vehicle.state,
                        VehicleState::ParkedAtDepot
                    )
            })
    }

    #[test]
    fn imports_a_store_waits_for_goods_a_station_truck_brings() {
        let mut f = Fixture::with_companies("industrial-l1", "commercial-l1");
        let terminal = import_station(&mut f);
        assert!(!f.ctx.g.world().trains.is_empty());
        let SoulID::FreightStation(station) = terminal.soul else {
            unreachable!()
        };
        let goods = ItemID::new("goods");
        let store = f.destination;
        let hand = |f: &Fixture| f.ctx.g.read::<Market>().capital(store.soul, goods);
        let before = import_spend(&f);

        // The next match orders the goods by rail. Nothing arrives without a train call.
        for _ in 0..=FREIGHT_MATCH_INTERVAL {
            f.ctx.tick_fast();
        }
        let wanted = f.ctx.g.get(station).unwrap().f.wanted_cargo;
        let input = fixture_input(&f.ctx.g, store, goods).unwrap();
        assert_eq!(wanted, import_target(input));
        assert!(wanted > input.amount, "a reorder covers the lead time");
        assert!(matches!(
            f.ctx.g.read::<CargoBook>().import_status(store.soul),
            Some(ImportStatus::Waiting { .. })
        ));
        assert_eq!(hand(&f), 0);
        assert_eq!(import_spend(&f), before);

        // A train call puts the order in station stock. A station truck drives it over.
        let left = f
            .ctx
            .g
            .write::<CargoBook>()
            .unload_train(terminal.soul, TRAIN_CAPACITY);
        assert_eq!(left, 0);
        assert_eq!(
            f.ctx.g.read::<CargoBook>().import_stock(terminal.building)[&goods],
            u64::from(wanted)
        );
        let door = f.ctx.g.map().buildings()[terminal.building].door_pos;
        let mut drove = false;
        let mut ticks = 0;
        while hand(&f) == 0 {
            f.ctx.tick_fast();
            ticks += 1;
            assert!(ticks < TRUCK_TRIP, "the station truck never arrived");
            let book = f.ctx.g.read::<CargoBook>();
            drove |= book.station_trucks.keys().any(|&truck| {
                let vehicle = &f.ctx.g.world().vehicles[truck];
                matches!(vehicle.vehicle.state, VehicleState::Driving)
                    && vehicle.trans.pos.distance(door) > 20.0
            });
        }
        assert!(drove, "the goods came by road");
        let delivered = hand(&f) as u32;
        assert_eq!(delivered, wanted.min(STATION_TRUCK_CAPACITY));
        let value = f.ctx.g.read::<Market>().inner()[&goods].ext_value;
        let paid =
            value * (i64::from(delivered) * (100 + crate::economy::IMPORT_FREIGHT_PERCENT)) / 100;
        assert_eq!(import_spend(&f) - before, -i128::from(paid.inner()));
        assert!(
            paid > value * i64::from(delivered),
            "the price includes freight"
        );
        let receipt = f
            .ctx
            .g
            .read::<CargoBook>()
            .freight_day(0)
            .unwrap()
            .receipt(store.soul, goods);
        assert_eq!(receipt.station_units, u64::from(delivered));

        // The rest of the order follows, and the fleet returns to the station.
        for _ in 0..TRUCK_TRIP {
            f.ctx.tick_fast();
            if hand(&f) as u32 >= wanted && station_trucks_parked(&f) {
                break;
            }
        }
        assert!(hand(&f) as u32 >= wanted);
        assert!(station_trucks_parked(&f), "station trucks return");
        assert_eq!(f.ctx.g.read::<CargoBook>().import_status(store.soul), None);
    }

    #[test]
    fn imports_a_store_that_imports_reorders_before_running_out() {
        for above in [false, true] {
            let mut f = Fixture::with_companies("industrial-l1", "commercial-l1");
            let terminal = import_station(&mut f);
            let SoulID::FreightStation(station) = terminal.soul else {
                unreachable!()
            };
            let goods = ItemID::new("goods");
            let store = f.destination;
            let input = fixture_input(&f.ctx.g, store, goods).unwrap();
            let reorder = import_reorder_point(input);
            assert!(reorder > input.amount && reorder < import_target(input));
            // An earlier import left the store with stock on hand and no buy order.
            let held = if above { reorder } else { reorder - 1 };
            {
                let (_, resources) = f.ctx.g.world_res();
                let mut book = resources.write::<CargoBook>();
                let delivery = [ItemQuantity {
                    item: goods,
                    units: held,
                }];
                unload_import(&mut book, resources, terminal, store, &delivery, 0);
            }
            assert!(f.ctx.g.read::<Market>().inner()[&goods]
                .buy_order(store.soul)
                .is_none());
            for _ in 0..=FREIGHT_MATCH_INTERVAL {
                f.ctx.tick_fast();
            }
            let wanted = f.ctx.g.get(station).unwrap().f.wanted_cargo;
            if above {
                assert_eq!(wanted, 0, "no reorder above the reorder point");
            } else {
                assert_eq!(wanted, import_target(input) - held);
            }
        }
    }

    #[test]
    fn imports_stop_at_a_removed_station_and_name_the_missing_route() {
        let mut f = Fixture::new();
        let terminal = import_station(&mut f);
        for _ in 0..=FREIGHT_MATCH_INTERVAL {
            f.ctx.tick_fast();
        }
        assert!(f
            .ctx
            .g
            .read::<CargoBook>()
            .import_status(f.destination.soul)
            .is_some());
        f.ctx
            .g
            .write::<CargoBook>()
            .unload_train(terminal.soul, TRAIN_CAPACITY);
        f.ctx.tick_fast();
        f.ctx.remove_fixture_building(terminal.building);
        for _ in 0..=2 * FREIGHT_MATCH_INTERVAL {
            f.ctx.tick_fast();
        }
        let book = f.ctx.g.read::<CargoBook>();
        assert!(book.imports.is_empty() && book.station_trucks.is_empty());
        assert_eq!(
            book.import_status(f.destination.soul),
            Some(ImportStatus::NoRoute)
        );
        assert_eq!(
            book.import_problems(0).no_route,
            vec![f.destination.building]
        );
        drop(book);
        assert_eq!(f.hand(f.destination), 0);
    }

    #[test]
    fn imports_a_station_truck_that_stops_moving_returns_its_cargo() {
        let mut f = Fixture::with_companies("industrial-l1", "commercial-l1");
        let terminal = import_station(&mut f);
        let goods = ItemID::new("goods");
        for _ in 0..=FREIGHT_MATCH_INTERVAL {
            f.ctx.tick_fast();
        }
        f.ctx
            .g
            .write::<CargoBook>()
            .unload_train(terminal.soul, TRAIN_CAPACITY);
        let door = f.ctx.g.map().buildings()[terminal.building].door_pos;
        let loaded_truck = |f: &Fixture| {
            let book = f.ctx.g.read::<CargoBook>();
            book.station_trucks.iter().find_map(|(&truck, fleet)| {
                let trip = fleet.trip.as_ref()?;
                let vehicle = &f.ctx.g.world().vehicles[truck];
                (!trip.returning
                    && matches!(vehicle.vehicle.state, VehicleState::Driving)
                    && vehicle.trans.pos.distance(door) > 20.0)
                    .then(|| (truck, trip.items.iter().map(|line| line.units).sum::<u32>()))
            })
        };
        let mut on_the_road = None;
        for _ in 0..TRUCK_TRIP {
            f.ctx.tick_fast();
            on_the_road = loaded_truck(&f);
            if on_the_road.is_some() {
                break;
            }
        }
        let (truck, loaded) = on_the_road.expect("a station truck drove off loaded");
        assert!(loaded > 0);
        let stock = |f: &Fixture| {
            f.ctx
                .g
                .read::<CargoBook>()
                .import_stock(terminal.building)
                .get(&goods)
                .copied()
                .unwrap_or(0)
        };
        let before = stock(&f);
        let trip = |f: &Fixture| {
            f.ctx.g.read::<CargoBook>().station_trucks[&truck]
                .trip
                .is_some()
        };

        // The truck stands still from here on, without a routing error.
        let start = elapsed_ticks(&f.ctx.g.resources).0;
        f.update(start + 1);
        f.update(start + LOAD_STALL_TICKS / 2);
        assert!(trip(&f), "a short stop keeps the trip");
        let mut resumed: Simulation = Bincode::decode(&Bincode::encode(&f.ctx.g).unwrap()).unwrap();
        f.update(start + 1 + LOAD_STALL_TICKS);
        update_sim(&mut resumed, start + 1 + LOAD_STALL_TICKS);
        assert_eq!(
            f.ctx.g.hashes(),
            resumed.hashes(),
            "the stall timer is saved"
        );
        assert!(!trip(&f), "a stalled trip is called off");
        assert!(matches!(
            f.ctx.g.world().vehicles[truck].vehicle.state,
            VehicleState::ParkedAtDepot
        ));
        assert_eq!(
            stock(&f),
            before + u64::from(loaded),
            "the cargo is back in station stock"
        );
        assert_eq!(f.hand(f.destination), 0);
    }
}

#[cfg(test)]
mod endpoint_index_tests {
    use super::*;
    use common::saveload::{Bincode, Encoder};

    fn endpoint(n: u64) -> Endpoint {
        use slotmapd::Key;
        let building = BuildingID::from(slotmapd::KeyData::from_ffi((1 << 32) | n));
        assert_eq!(building.data().as_ffi() as u32 as u64, n);
        Endpoint {
            soul: SoulID::Human(HumanID::default()),
            building,
        }
    }

    fn sites(ids: &[u64]) -> BTreeSet<BuildingID> {
        ids.iter().map(|&n| endpoint(n).building).collect()
    }

    fn assert_matches_scan(book: &mut CargoBook, probe: &[u64]) {
        book.refresh_endpoints();
        for subset in [probe.to_vec(), probe[..1].to_vec(), probe[1..].to_vec()] {
            let wanted = sites(&subset);
            let found: BTreeSet<_> = book
                .located(wanted.iter().copied(), usize::MAX)
                .into_iter()
                .collect();
            let scanned = book.located_by_scan(&wanted);
            assert_eq!(found, scanned, "probe {subset:?}");
            // A limit takes the smallest keys, without building the rest.
            for limit in [0, 1, 3, found.len(), found.len() + 5] {
                let limited = book.located(wanted.iter().copied(), limit);
                let expected: Vec<_> = scanned.iter().copied().take(limit).collect();
                assert_eq!(limited, expected, "probe {subset:?} limit {limit}");
            }
            assert!(book.located_bound(wanted.iter().copied()) >= found.len());
        }
        // Every secondary index names exactly what a scan of the book finds.
        let mut by_soul: BTreeMap<SoulID, BTreeSet<CargoKey>> = BTreeMap::new();
        let mut by_driver: BTreeMap<HumanID, BTreeSet<CargoKey>> = BTreeMap::new();
        let mut by_vehicle: BTreeMap<VehicleID, BTreeSet<CargoKey>> = BTreeMap::new();
        for (&id, shipment) in &book.shipments {
            for soul in [shipment.source.soul, shipment.destination.soul] {
                by_soul
                    .entry(soul)
                    .or_default()
                    .insert(CargoKey::Shipment(id));
            }
        }
        for (&id, load) in &book.loads {
            for soul in [load.source.soul, load.destination.soul] {
                by_soul.entry(soul).or_default().insert(CargoKey::Load(id));
            }
            by_driver
                .entry(load.driver)
                .or_default()
                .insert(CargoKey::Load(id));
            by_vehicle
                .entry(load.vehicle)
                .or_default()
                .insert(CargoKey::Load(id));
        }
        assert_eq!(book.endpoints.by_soul, by_soul);
        assert_eq!(book.endpoints.by_driver, by_driver);
        assert_eq!(book.endpoints.by_vehicle, by_vehicle);
    }

    #[test]
    fn the_endpoint_index_equals_a_scan_through_every_mutation_and_a_reload() {
        let mut book = CargoBook::default();
        let mut shipments = Vec::new();
        let mut loads = Vec::new();
        for n in 0..12u64 {
            shipments.push(book.add_test_shipment(endpoint(n % 5), endpoint(5 + n % 4)));
            if n % 3 == 0 {
                loads.push(book.add_test_load(endpoint(n % 4), endpoint(2 + n % 6)));
            }
        }
        let probe = [0, 1, 2, 3, 4, 5, 6, 7, 8];
        assert_matches_scan(&mut book, &probe);
        for id in shipments.drain(..5) {
            book.remove_shipment(&id).unwrap();
        }
        book.remove_load(&loads.pop().unwrap()).unwrap();
        assert_matches_scan(&mut book, &probe);

        // A decoded book starts stale and rebuilds, with the same answers.
        let bytes = Bincode::encode(&book).unwrap();
        let mut decoded: CargoBook = Bincode::decode(&bytes).unwrap();
        assert!(decoded.endpoints.stale);
        assert_matches_scan(&mut decoded, &probe);
        assert!(!decoded.endpoints.stale);
        assert_eq!(decoded.test_cargo_count(), book.test_cargo_count());
        // The index drops empty entries, so removing everything leaves it empty.
        for id in shipments {
            decoded.remove_shipment(&id).unwrap();
        }
        for id in loads {
            decoded.remove_load(&id).unwrap();
        }
        assert!(decoded.endpoints.by_building.is_empty());
        assert!(decoded.endpoints.by_soul.is_empty());
        assert!(decoded.endpoints.by_driver.is_empty());
        assert!(decoded.endpoints.by_vehicle.is_empty());
    }
}
