use super::property_walk::{
    LegacyWalkPlan, LegacyWalkSearch, ParkingWalkPlan, ParkingWalkSearch, WalkResult,
};
use crate::economy::{on_arrival, on_cancel, on_start, TripMode, TripProgress, TripPurpose};
use crate::map::building_parking::BuildingParking;
use crate::map::{BuildingID, Map, ParkingSpotID, PathKind, Pathfinder, TraverseDirection};
use crate::map_dynamic::transit::{elapsed_ticks, WAIT_NOT_STARTED};
use crate::map_dynamic::{
    BuildingInfos, DirectedEndpoint, DirectedPlan, DirectedSearch, DirectedSearchResult, Itinerary,
    ItineraryTarget, LineID, ParkingManagement, ParkingReserveError, SpotReservation,
    StopID, Transit, NEAR_PARKING_RADIUS, OBJECTIVE_OK_DIST,
};
use crate::souls::desire::WorkKind;
use crate::souls::household::HouseholdStock;
use crate::souls::human::HumanDecisionKind;
use crate::transportation::TransportGrid;
use crate::transportation::{
    put_pedestrian_in_transport_grid, unpark, DrivewayTraffic, Location, VehicleKind, VehicleState,
};
use crate::utils::resources::Resources;
use crate::world::{CompanyID, HumanEnt, HumanID, VehicleEnt, VehicleID};
use crate::{HumanWork, ParCommandBuffer, SoulID, World};
use egui_inspect::Inspect;
use geom::{PolyLine3, Transform, Vec3};
use prototypes::{Tick, TICKS_PER_MINUTE};
use serde::{Deserialize, Serialize};
use slotmapd::HopSlotMap;
use std::cell::{Cell, OnceCell};
use std::collections::BTreeSet;

#[path = "transit_path.rs"]
mod transit_path;
pub(super) use transit_path::{PendingSearch, ServedStops};
use transit_path::{SearchSlice, TransitPaths, ValidatedWalk};

pub(crate) const PERSONAL_CAR_ACCESS_RADIUS: f32 = 4.0 * NEAR_PARKING_RADIUS;

const PASSENGER_WORK_PER_TICK: usize = 8192;
const RESUMED_REQUESTS_PER_TICK: usize = 40;

#[cfg(test)]
thread_local! {
    pub(crate) static PASSENGER_WORK_OVERRIDE: std::cell::Cell<Option<usize>> =
        const { std::cell::Cell::new(None) };
}

fn passenger_work_per_tick() -> usize {
    #[cfg(test)]
    if let Some(work) = PASSENGER_WORK_OVERRIDE.with(std::cell::Cell::get) {
        return work;
    }
    PASSENGER_WORK_PER_TICK
}
const PROPERTY_REQUESTS_PER_TICK: usize = 32;
const PROPERTY_FEASIBILITY_CHECKS: usize = 8;
// Thirty-two admitted parking searches can spend 32,768 units per tick.
// At most one curb pickup per admission gets a separate 1,024 units.
// A longer pickup can use the shared remainder without taking that floor
// from other requests. The maximum for all pickups together is 48,128.
const PROPERTY_WORK_PER_SLICE: usize = 1_024;
const CURB_PICKUP_EXTRA_PER_TICK: usize = 16_384 - PROPERTY_WORK_PER_SLICE;
const PROPERTY_WORK_PER_INTENT: usize = 2_048;
const PROPERTY_SEARCH_DEADLINE: u64 = 64;
// Lanes a rescue's radius lookup may visit. A lane costs one work unit. The near lookup covers
// 100 m of road network and the far one 400 m, which is a small multiple of the lanes there.
const RESCUE_NEAR_LANES: usize = 96;
const RESCUE_FAR_LANES: usize = 384;

#[derive(Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
enum ParkingCandidate {
    Facility(BuildingID),
    Bay(ParkingSpotID),
    SurfaceStall(BuildingID, u8),
}

#[derive(Serialize, Deserialize)]
pub(crate) struct PendingPropertySearch {
    target: Destination,
    car: VehicleID,
    expires: Tick,
    work_left: usize,
    #[serde(
        deserialize_with = "crate::world_command::bounded_command_vec::<_, _, PROPERTY_FEASIBILITY_CHECKS>"
    )]
    checked: Vec<ParkingCandidate>,
    pickup: Option<ParkingWalkPlan>,
    selection: ParkingSelection,
    stage: ParkingSearchStage,
}

#[derive(Deserialize)]
pub(crate) struct LegacyPendingPropertySearch {
    target: Destination,
    car: VehicleID,
    expires: Tick,
    work_left: usize,
    #[serde(
        deserialize_with = "crate::world_command::bounded_command_vec::<_, _, PROPERTY_FEASIBILITY_CHECKS>"
    )]
    checked: Vec<ParkingCandidate>,
    candidate: ParkingCandidate,
    drive: DirectedSearch,
}

impl From<LegacyPendingPropertySearch> for PendingPropertySearch {
    fn from(old: LegacyPendingPropertySearch) -> Self {
        Self {
            target: old.target,
            car: old.car,
            expires: old.expires,
            work_left: old.work_left,
            checked: old.checked,
            pickup: None,
            selection: ParkingSelection::default(),
            stage: ParkingSearchStage::Drive(old.candidate, old.drive, None),
        }
    }
}

#[derive(Deserialize)]
pub(crate) struct LegacyStagedPropertySearch {
    target: Destination,
    car: VehicleID,
    expires: Tick,
    work_left: usize,
    #[serde(
        deserialize_with = "crate::world_command::bounded_command_vec::<_, _, PROPERTY_FEASIBILITY_CHECKS>"
    )]
    checked: Vec<ParkingCandidate>,
    #[serde(rename = "pickup")]
    _pickup: Option<LegacyWalkPlan>,
    stage: LegacySearchStage,
}

#[derive(Deserialize)]
#[allow(dead_code)]
enum LegacySearchStage {
    Pickup(LegacyWalkSearch),
    Egress(ParkingCandidate, LegacyWalkSearch),
    Drive(ParkingCandidate, DirectedSearch, Option<LegacyWalkPlan>),
}

impl From<LegacyStagedPropertySearch> for PendingPropertySearch {
    fn from(old: LegacyStagedPropertySearch) -> Self {
        Self {
            target: old.target,
            car: old.car,
            expires: old.expires,
            work_left: old.work_left,
            checked: old.checked,
            pickup: None,
            selection: ParkingSelection::default(),
            stage: match old.stage {
                LegacySearchStage::Pickup(_) => ParkingSearchStage::Selection,
                LegacySearchStage::Egress(candidate, _) => ParkingSearchStage::Retry(candidate),
                LegacySearchStage::Drive(candidate, drive, _) => {
                    ParkingSearchStage::Drive(candidate, drive, None)
                }
            },
        }
    }
}

#[derive(Serialize, Deserialize)]
enum ParkingSearchStage {
    Pickup(ParkingWalkSearch),
    Egress(ParkingCandidate, ParkingWalkSearch),
    Drive(ParkingCandidate, DirectedSearch, Option<ParkingWalkPlan>),
    Selection,
    Retry(ParkingCandidate),
    Fallback(Vec3, Vec3, Option<Box<ExitSearch>>),
}

#[derive(Serialize, Deserialize)]
struct ExitSearch {
    revision: (u64, u64),
    frontier: crate::map::RouteSearch,
}

#[derive(Default, Serialize, Deserialize)]
struct ParkingSelection {
    allow_shared: Option<bool>,
    source: ParkingSource,
    #[serde(deserialize_with = "crate::world_command::bounded_command_vec::<_, _, 3>")]
    nearby: Vec<ParkingCandidate>,
    #[serde(deserialize_with = "crate::world_command::bounded_command_vec::<_, _, 8>")]
    street: Vec<ParkingSpotID>,
}

impl ParkingSelection {
    /// Whether the search has moved on to the curb rescue.
    fn rescuing(&self) -> bool {
        matches!(
            self.source,
            ParkingSource::RescueNear | ParkingSource::RescueFar
        )
    }

    fn valid(&self) -> bool {
        let shared = self.allow_shared == Some(true);
        (shared || self.street.is_empty())
            && match self.source {
                ParkingSource::Curb => {
                    shared
                        && self
                            .nearby
                            .iter()
                            .all(|candidate| matches!(candidate, ParkingCandidate::Bay(_)))
                }
                ParkingSource::Garages => self
                    .nearby
                    .iter()
                    .all(|candidate| matches!(candidate, ParkingCandidate::Facility(_))),
                _ => self.nearby.is_empty(),
            }
    }
}

#[derive(Default, Serialize, Deserialize)]
enum ParkingSource {
    #[default]
    Property,
    DiscoverCurb,
    Curb,
    DiscoverGarages,
    Garages,
    Street,
    Done,
    // Appended after `Done` to keep the saved variant numbers. The curb nearest the
    // destination, as the plain route would pick it, within the near and then the far radius.
    RescueNear,
    RescueFar,
}

/// Whether walking `path` from `gate` is not much longer than going straight to `destination`.
/// The path may begin before `gate`, as lane waypoints do.
fn is_direct_walk(path: Vec<Vec3>, gate: Vec3, destination: Vec3) -> bool {
    let line = PolyLine3::new(path);
    let (projected, _) = line.project_segment(gate);
    let walk = line.length() - line.length_at_proj(projected);
    walk <= 2.0 * gate.distance(destination) + 40.0
}

impl ParkingSearchStage {
    fn candidate(&self) -> Option<ParkingCandidate> {
        match *self {
            Self::Pickup(_) | Self::Selection | Self::Fallback(..) => None,
            Self::Egress(candidate, _) | Self::Drive(candidate, ..) | Self::Retry(candidate) => {
                Some(candidate)
            }
        }
    }
}

impl PendingPropertySearch {
    pub(crate) fn matches(&self, router: &Router) -> bool {
        router.target_dest == Some(self.target)
            && router.cur_dest != router.target_dest
            && router.vehicle == Some(self.car)
            && router.personal_car == Some(self.car)
            && !router.walk_only_pickup
    }

    pub(crate) fn validate(&mut self, map: &Map) -> bool {
        // The pickup walk was paid for by the search before the rescue.
        let pickup_work = self
            .pickup
            .as_ref()
            .filter(|_| !self.selection.rescuing())
            .map_or(0, ParkingWalkPlan::spent);
        let stage_work = match &self.stage {
            ParkingSearchStage::Pickup(walk) | ParkingSearchStage::Egress(_, walk) => walk.spent(),
            ParkingSearchStage::Drive(_, _, egress) => {
                egress.as_ref().map_or(0, ParkingWalkPlan::spent)
            }
            ParkingSearchStage::Selection
            | ParkingSearchStage::Retry(_)
            | ParkingSearchStage::Fallback(..) => 0,
        };
        if self.work_left > PROPERTY_WORK_PER_INTENT
            || !self.selection.valid()
            || pickup_work.saturating_add(stage_work) > PROPERTY_WORK_PER_INTENT - self.work_left
            || self
                .stage
                .candidate()
                .is_some_and(|candidate| !self.checked.contains(&candidate))
            || self
                .checked
                .iter()
                .enumerate()
                .any(|(i, candidate)| self.checked[..i].contains(candidate))
            || (matches!(self.stage, ParkingSearchStage::Pickup(_)) && self.pickup.is_some())
        {
            return false;
        }

        if self
            .pickup
            .as_mut()
            .is_some_and(|plan| !plan.validate_loaded(map))
        {
            self.pickup = None;
        }
        match &mut self.stage {
            ParkingSearchStage::Fallback(from, to, search) => {
                if !from.is_finite()
                    || !to.is_finite()
                    || search.as_ref().is_some_and(|s| {
                        s.frontier.kind() != PathKind::Pedestrian
                            || (s.revision == map.directed_route_revision()
                                && !s.frontier.belongs_to(map))
                    })
                {
                    return false;
                }
            }
            ParkingSearchStage::Pickup(walk) => {
                if !walk.validate_loaded(map) {
                    self.stage = ParkingSearchStage::Selection;
                }
            }
            ParkingSearchStage::Egress(candidate, walk) => {
                if !walk.validate_loaded(map) {
                    self.stage = ParkingSearchStage::Retry(*candidate);
                }
            }
            ParkingSearchStage::Drive(_, drive, egress) => {
                if !drive.validate_loaded(map, None) {
                    return false;
                }
                if egress
                    .as_mut()
                    .is_some_and(|plan| !plan.validate_loaded(map))
                {
                    *egress = None;
                }
            }
            _ => {}
        }
        true
    }
}

struct PropertyBudget {
    selection: ParkingSelection,
    checked: Vec<ParkingCandidate>,
    pickup: Option<ParkingWalkPlan>,
    work_left: usize,
    slice: usize,
    work: usize,
    expires: Tick,
    now: Tick,
    previous: Option<ParkingSearchStage>,
    deferred: Option<ParkingSearchStage>,
    exhausted: bool,
}

impl PropertyBudget {
    fn new(now: Tick, pending: Option<PendingPropertySearch>) -> Self {
        let expires = Tick(now.0.saturating_add(PROPERTY_SEARCH_DEADLINE));
        let Some(pending) = pending else {
            return Self {
                selection: ParkingSelection::default(),
                checked: Vec::new(),
                pickup: None,
                work_left: PROPERTY_WORK_PER_INTENT,
                slice: PROPERTY_WORK_PER_SLICE,
                work: PROPERTY_WORK_PER_SLICE,
                expires,
                now,
                previous: None,
                deferred: None,
                exhausted: false,
            };
        };
        let expired = now >= pending.expires;
        let slice = pending.work_left.min(PROPERTY_WORK_PER_SLICE);
        Self {
            selection: pending.selection,
            checked: pending.checked,
            pickup: pending.pickup,
            work_left: pending.work_left,
            slice,
            work: if expired { 0 } else { slice },
            expires: pending.expires,
            now,
            previous: (!expired).then_some(pending.stage),
            deferred: None,
            exhausted: expired,
        }
    }

    fn rescuing(&self) -> bool {
        self.selection.rescuing()
    }

    /// Starts the curb rescue after the search ran dry. The rescue is a search of its own, with
    /// a whole intent's work (the pickup walk is already paid for), a new deadline and no bays
    /// checked.
    /// It spends the work of the current slice that is left, never a slice of its own, and
    /// continues over later ticks like any other stage.
    fn start_rescue(&mut self) {
        self.exhausted = false;
        // The work this slice has spent so far is charged to the old search. Suspending charges
        // it again, so it is added here and the rescue keeps its whole allowance.
        self.work_left = PROPERTY_WORK_PER_INTENT + (self.slice - self.work);
        self.expires = Tick(self.now.0.saturating_add(PROPERTY_SEARCH_DEADLINE));
        self.checked.clear();
        self.selection.nearby.clear();
        self.selection.street.clear();
        self.selection.source = ParkingSource::RescueNear;
    }

    fn check(&mut self, candidate: ParkingCandidate) -> Option<()> {
        if self.deferred.is_some() {
            return None;
        }
        if self.previous_candidate() == Some(candidate) {
            return Some(());
        }
        if self.checked.contains(&candidate) {
            return None;
        }
        if self.checked.len() == PROPERTY_FEASIBILITY_CHECKS {
            self.exhausted = true;
            return None;
        }
        if self.work == 0 {
            self.defer(ParkingSearchStage::Selection);
            return None;
        }
        self.checked.push(candidate);
        self.work -= 1;
        Some(())
    }

    fn check_curb(
        &mut self,
        parking: &ParkingManagement,
        spot: crate::map::ParkingSpotID,
    ) -> Option<()> {
        parking.is_curb_open(spot).then_some(())?;
        self.check(ParkingCandidate::Bay(spot))
    }

    fn previous_candidate(&self) -> Option<ParkingCandidate> {
        self.previous.as_ref().and_then(ParkingSearchStage::candidate)
    }

    fn prepare_pickup(&mut self, map: &Map, from: Vec3, to: Vec3) -> Option<()> {
        if self.pickup.as_ref().is_some_and(|plan| plan.matches(map, from, to)) {
            return Some(());
        }
        self.pickup = None;
        let previous = if matches!(self.previous, Some(ParkingSearchStage::Pickup(_))) {
            match self.previous.take() {
                Some(ParkingSearchStage::Pickup(walk)) => Some(walk),
                _ => unreachable!(),
            }
        } else {
            None
        };
        self.pickup = Some(self.walk(map, from, to, previous, ParkingSearchStage::Pickup)?);
        Some(())
    }

    fn walk(
        &mut self,
        map: &Map,
        from: Vec3,
        to: Vec3,
        previous: Option<ParkingWalkSearch>,
        stage: impl FnOnce(ParkingWalkSearch) -> ParkingSearchStage,
    ) -> Option<ParkingWalkPlan> {
        let mut search = previous
            .filter(|walk| walk.matches(map, from, to))
            .unwrap_or_else(|| ParkingWalkSearch::new(map, from, to));
        match search.advance(map, &mut self.work) {
            WalkResult::Ready(plan) => Some(plan),
            WalkResult::Unavailable => None,
            WalkResult::Deferred => {
                self.defer(stage(search));
                None
            }
        }
    }

    fn defer(&mut self, stage: ParkingSearchStage) {
        if !self.exhausted && self.work_left > self.slice {
            self.deferred = Some(stage);
        } else {
            self.exhausted = true;
        }
    }

    fn candidate_route(
        &mut self,
        map: &Map,
        from: DirectedEndpoint,
        to: DirectedEndpoint,
        candidate: ParkingCandidate,
        gate: Vec3,
        destination: Vec3,
    ) -> Option<(DirectedPlan, ParkingWalkPlan)> {
        let (walk, drive, egress) = match self.previous.take() {
            Some(ParkingSearchStage::Egress(previous, walk)) if previous == candidate => {
                (Some(walk), None, None)
            }
            Some(ParkingSearchStage::Drive(previous, drive, egress)) if previous == candidate => {
                (None, Some(drive), egress)
            }
            _ => (None, None, None),
        };
        let egress = match egress.filter(|plan| plan.matches(map, gate, destination)) {
            Some(plan) => plan,
            None => self.walk(map, gate, destination, walk, |search| {
                ParkingSearchStage::Egress(candidate, search)
            })?,
        };
        let mut search = drive
            .filter(|route| route.endpoints() == (from, to))
            .unwrap_or_else(|| DirectedSearch::new(from, to));
        match search.advance(map, &mut self.work) {
            DirectedSearchResult::Feasible(plan) => Some((plan, egress)),
            DirectedSearchResult::Unavailable => None,
            DirectedSearchResult::Deferred => {
                self.defer(ParkingSearchStage::Drive(candidate, search, Some(egress)));
                None
            }
            DirectedSearchResult::BudgetExhausted => {
                self.exhausted = true;
                None
            }
        }
    }

    fn error(&self) -> Option<RouterError> {
        (self.exhausted || self.work == 0).then_some(RouterError::PropertyParkingBudgetExhausted)
    }

    fn suspend(
        &mut self,
        target: Destination,
        car: Option<VehicleID>,
    ) -> Option<PendingPropertySearch> {
        let stage = self.deferred.take()?;
        Some(PendingPropertySearch {
            target,
            car: car?,
            expires: self.expires,
            work_left: self.work_left - (self.slice - self.work),
            checked: std::mem::take(&mut self.checked),
            pickup: self.pickup.take(),
            selection: std::mem::take(&mut self.selection),
            stage,
        })
    }
}

/// Keep the departure point with the active journey. An employer may
/// also be recorded before departure or during a stay at work.
#[derive(Clone, Copy, Default, Serialize, Deserialize)]
enum TripContext {
    #[default]
    None,
    Employer(CompanyID),
    Travelling {
        origin: Destination,
        employer: Option<CompanyID>,
    },
}

impl TripContext {
    fn employer(self) -> Option<CompanyID> {
        match self {
            Self::None => None,
            Self::Employer(id) => Some(id),
            Self::Travelling { employer, .. } => employer,
        }
    }

    fn set_employer(&mut self, value: Option<CompanyID>) {
        if let Self::Travelling { employer, .. } = self {
            *employer = value;
        } else {
            *self = value.map_or(Self::None, Self::Employer);
        }
    }
}

#[derive(Inspect, Serialize, Deserialize)]
pub struct Router {
    steps: Vec<RoutingStep>,
    cur_step: Option<RoutingStep>,
    pub target_dest: Option<Destination>,
    cur_dest: Option<Destination>,
    vehicle: Option<VehicleID>,
    pub personal_car: Option<VehicleID>,
    pub last_error: Option<RouterError>,
    pub trip_start: Option<Tick>,
    #[inspect(skip)]
    pub(crate) trip_mode: TripProgress,
    pub(crate) walk_only_pickup: bool,
    replan_at_alight: bool,
    #[serde(default)]
    #[inspect(skip)]
    pub trip_purpose: TripPurpose,
    #[inspect(skip)]
    #[serde(default)]
    trip_context: TripContext,
    #[inspect(skip)]
    #[serde(skip)]
    transit_walks: Option<Box<[Option<ValidatedWalk>; 3]>>,
    #[inspect(skip)]
    #[serde(skip)]
    drive_check: Option<Box<DriveCheck>>,
}

/// The last `can_drive` answer for a car waiting for a route. It holds until the car or its
/// target moves or the map's lanes change.
struct DriveCheck {
    lanes: (u64, u64, u64),
    from: [u32; 3],
    to: [u32; 3],
    can_drive: bool,
}

#[derive(Debug, Copy, Clone, Serialize, Deserialize)]
pub enum RouterError {
    ReservingParkingSpot(ParkingReserveError),
    TranslatingParkingSpotToDrivePos,
    LocatingVehicle,
    PropertyParkingBlocked,
    PropertyParkingUnavailable(BuildingID),
    PropertyParkingBudgetExhausted,
    /// The drive to the destination failed and the walk from where the
    /// resident stands cannot complete either: no mode serves the trip
    /// (PI-HOTFIX-0161-H review).
    NoWalkingRoute,
}

debug_inspect_impl!(RouterError);

/// The destination building is gone or a closed remnant.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) struct DestinationClosed;

#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Destination {
    Outside(Vec3),
    Building(BuildingID),
}

debug_inspect_impl!(Destination);

#[derive(Debug, Serialize, Deserialize)]
pub enum RoutingStep {
    WalkTo(Vec3),
    DriveTo(VehicleID, Vec3),
    Park(VehicleID, Option<SpotReservation>),
    Unpark(VehicleID),
    GetInVehicle(VehicleID),
    GetOutVehicle(VehicleID),
    GetInBuilding(BuildingID),
    GetOutBuilding(BuildingID),
    WaitAtStop {
        stop: StopID,
        line: LineID,
        /// Stamped in elapsed ticks by the first transit_board_update of this step.
        since: Tick,
    },
    RideTransit {
        line: LineID,
        alight: StopID,
    },
    DriveProperty(VehicleID, Option<Box<DirectedPlan>>, Tick),
    ParkProperty(VehicleID, BuildingID, Tick),
    WalkProperty(Vec3, Box<Itinerary>),
    WalkFromParking(Vec3, Vec3, Box<Itinerary>),
}

debug_inspect_impl!(RoutingStep);

pub fn routing_changed_system(world: &mut World, resources: &mut Resources) {
    let now = elapsed_ticks(resources).0;
    if now % ABANDONED_CAR_SWEEP == 0 {
        recover_abandoned_cars(world, resources);
    }
    if now % 32 == 0 {
        let map = resources.read::<Map>();
        let mut traffic = resources.write::<DrivewayTraffic>();
        for _ in 0..traffic.properties.closing_car_count().min(32) {
            let Some((id, car, site, door)) = traffic.properties.next_closing_owner() else {
                break;
            };
            world.edit_human(id, |human| {
                let router = &mut human.router;
                if router.personal_car == Some(car)
                    && router.selected_vehicle() == Some(car)
                    && !human.household.on_errand()
                    && router.cur_step.is_none()
                    && router.steps.is_empty()
                    && router.target_dest == router.cur_dest
                    && !matches!(human.location, Location::Transit(_) | Location::Vehicle(_))
                {
                    let goal =
                        closing_car_goal(&map, human.home.house, &human.location, site, door);
                    router.walk_only_pickup = false;
                    router.reset_dest();
                    router.go_to(goal);
                    human.decision.wait = u8::MAX;
                }
            });
        }
    }
    routing_changed(world, resources, Transit::headway);
}

/// Where the owner of a car leaving a closing property goes: home when home is another open
/// site, otherwise just out of the property.
pub(crate) fn closing_car_goal(
    map: &Map,
    home: BuildingID,
    location: &Location,
    site: BuildingID,
    door: Vec3,
) -> Destination {
    if home != site && *location != Location::Building(home) && map.is_open_site(home) {
        Destination::Building(home)
    } else {
        Destination::Outside(door)
    }
}

pub(crate) fn parking_eligible(
    map: &Map,
    infos: &BuildingInfos,
    driver: HumanID,
    site: BuildingID,
    target: Option<Destination>,
    purpose: TripPurpose,
    workplace: Option<BuildingID>,
    basket: Option<SoulID>,
) -> bool {
    if !map.is_open_site(site) {
        return false;
    }
    let Some(building) = map.get(site) else {
        return false;
    };
    if matches!(
        building.kind,
        crate::map::BuildingKind::ParkingGarage(_) | crate::map::BuildingKind::ParkingLot { .. }
    ) {
        return true;
    }
    if target != Some(Destination::Building(site)) || building.is_abandoned_growable() {
        return false;
    }
    if infos.residence_of(SoulID::Human(driver)) == Some(site) {
        return true;
    }
    if building.development().is_some_and(|development| {
        matches!(
            development.business,
            Some(crate::map::GrowableBusinessState::ClosedUntil { .. })
        )
    }) {
        return false;
    }
    (purpose == TripPurpose::Work && workplace == Some(site))
        || (purpose == TripPurpose::Shopping
            && crate::souls::residence::is_retail_store(building.kind)
            && basket.is_some_and(|seller| infos.building_owned_by(seller) == Some(site)))
}

fn active_parking_basket(
    household: &HouseholdStock,
    driver: HumanID,
    resources: &Resources,
) -> Option<SoulID> {
    household
        .reservation
        .as_ref()
        .filter(|offer| offer.shopper == driver && offer.expires > elapsed_ticks(resources).0)
        .map(|offer| offer.seller)
}

fn routing_changed(
    world: &mut World,
    resources: &mut Resources,
    headway: impl Fn(&Transit, LineID) -> Option<u64>,
) {
    profiling::scope!("map_dynamic::routing_changed_system");
    let map: &Map = &resources.read();
    let parking: &mut ParkingManagement = &mut resources.write();
    let cbuf_human = resources.read::<ParCommandBuffer<HumanEnt>>();
    let cbuf_vehicle = resources.read::<ParCommandBuffer<VehicleEnt>>();
    let transit = resources.read::<Transit>();
    let rail = (!transit.lines.is_empty())
        .then(|| resources.read::<crate::map_dynamic::transit::RailTransit>());
    let active_service = !transit.runs.is_empty()
        || rail.as_ref().is_some_and(|rail| !rail.runs.is_empty());
    let mut transit_paths = None;
    let mut driveways = resources.write::<DrivewayTraffic>();
    let has_properties = !driveways.properties.is_empty();
    let now = elapsed_ticks(resources);
    let mut property_requests = 0;
    let pickup_extra = Cell::new(CURB_PICKUP_EXTRA_PER_TICK);
    let has_searches = driveways.properties.has_searches();
    let mut pending_requests = if has_searches {
        driveways.properties.retain_searches(world)
    } else {
        0
    };
    let has_public_parking = driveways.properties.has_public_parking();
    let mut passenger_work = passenger_work_per_tick();
    if !transit.lines.is_empty() {
        // Rail's refresh and the riders boarding were paid for first.
        passenger_work = passenger_work.saturating_sub(
            resources
                .read::<crate::map_dynamic::transit::RailRefresh>()
                .work_spent(),
        );
    }
    let mut new_requests = 24;
    // Most of the work goes to the waiting trips, split between the oldest by
    // age and then ID. Which of them the entity traversal reaches first decides
    // nothing, and a quarter stays with new requests so that they are not starved.
    let resumed_work = passenger_work - passenger_work.div_ceil(4);
    passenger_work -= resumed_work;
    let resumed_allotments = if transit.lines.is_empty() {
        std::collections::BTreeMap::new()
    } else {
        resources
            .read::<crate::map_dynamic::transit::JourneyStats>()
            .resume_allotments(RESUMED_REQUESTS_PER_TICK, resumed_work)
    };
    // The share no waiting trip is allotted goes to the new requests.
    passenger_work += resumed_work - resumed_allotments.values().sum::<usize>();

    world.humans.edit_active(HumanWork::RouteChanged, |id, h| {
        let h: &mut HumanEnt = h;
        let router = &mut h.router;
        let moving_in_driveway = router
            .personal_car
            .is_some_and(|car| driveways.properties.is_moving(car));
        if router.refuse_closed_destinations(map) {
            // Let the decision release any reservation or claim it owns.
            h.decision.wait = 0;
        }
        if h.location.is_transit()
            || h.it.is_pedestrian_egress()
            || moving_in_driveway
            || (router.replan_at_alight && h.it.is_simple() && !h.it.has_ended(0.0))
        {
            return;
        }
        if std::mem::take(&mut router.replan_at_alight) {
            if matches!(router.cur_step, Some(RoutingStep::RideTransit { .. })) {
                router.cur_step = None;
            }
            router.reset_dest();
            match router.target_dest {
                Some(Destination::Building(build)) if !map.is_open_site(build) => {
                    router.cancel_route(parking);
                    h.decision = Default::default();
                }
                None => router.clear_steps(parking),
                _ => {}
            }
        }
        if router.cur_dest == router.target_dest {
            if router.cur_step.is_none() && router.steps.is_empty() {
                // The trip was cancelled while driving: take the car off the road first.
                park_idle_car(
                    id,
                    h,
                    map,
                    parking,
                    &world.vehicles,
                    &cbuf_human,
                    &cbuf_vehicle,
                );
            }
            return;
        }
        let dest = unwrap_ret!(router.target_dest);
        let mut checked_property = false;
        let mut prefers_public = false;
        if has_properties || has_searches {
            if let Some(car) = router.personal_car {
                let destination_has_site = matches!(dest, Destination::Building(site)
                    if driveways.properties.has_site(site));
                let pending = has_searches && driveways.properties.has_search(id);
                let property_reason = pending
                    || destination_has_site
                    || driveways.properties.parked_at(car).is_some()
                    || matches!(
                        router.last_error,
                        Some(RouterError::PropertyParkingUnavailable(_))
                    );
                // A public garage or lot beside the destination is tried before the curb.
                let destination_pos = match dest {
                    Destination::Outside(pos) => Some(pos),
                    Destination::Building(site) => map.get(site).map(|site| site.door_pos),
                };
                prefers_public = !property_reason
                    && has_public_parking
                    && destination_pos.is_some_and(|pos| {
                        driveways.properties.preferred_public_parking(pos).is_some()
                    });
                checked_property = router.vehicle == Some(car)
                    && !router.walk_only_pickup
                    && (property_reason || prefers_public);
                prefers_public &= checked_property;
                if checked_property {
                    if pending {
                        pending_requests -= 1;
                    } else if property_requests + pending_requests >= PROPERTY_REQUESTS_PER_TICK {
                        return;
                    }
                    property_requests += 1;
                }
                driveways.properties.release_arrival(car);
            }
        }

        let router = &mut h.router;
        let (pos, building) = match dest {
            Destination::Outside(pos) => (pos, None),
            Destination::Building(build) => {
                if h.location == Location::Building(build) {
                    router.cur_dest = router.target_dest;
                    router.last_error = None;
                    router.trip_context.set_employer(None);
                    on_cancel(router);
                    return;
                }
                let building = &map.buildings()[build];
                (building.door_pos, Some(build))
            }
        };
        if router.trip_start.is_none() {
            if router.trip_purpose == TripPurpose::Home {
                let employer = return_home_employer(h, dest, resources);
                h.router.trip_context.set_employer(employer);
            }
            h.router.trip_start = Some(elapsed_ticks(resources));
            let origin = match h.location {
                Location::Building(building) => Destination::Building(building),
                Location::Vehicle(vehicle) => Destination::Outside(
                    world.vehicles.get(vehicle).map_or(h.trans.pos, |v| v.trans.pos),
                ),
                _ => Destination::Outside(h.trans.pos),
            };
            h.router.trip_context = TripContext::Travelling {
                origin,
                employer: h.router.trip_context.employer(),
            };
        }
        let router = &mut h.router;

        let mut origin = match h.location {
            Location::Building(id) => map.get(id).map_or(h.trans.pos, |b| b.door_pos),
            Location::Vehicle(car) => Router::get_out_pos(
                &world.vehicles,
                car,
                driveways.properties.pedestrian_gate(car),
                h.trans.pos,
            ),
            _ => h.trans.pos,
        };
        let parked_owner = match h.location {
            Location::Vehicle(car) if router.personal_car == Some(car)
                && world.vehicles.get(car).is_some_and(|v| v.vehicle.state.is_parked()) =>
            {
                Some(car)
            }
            _ => None,
        };
        let mut transit_steps = None;
        let mut prefer_car = false;
        if active_service
            && router.allows_transit(&h.household)
            && (!matches!(h.location, Location::Vehicle(_)) || parked_owner.is_some())
            && (router.vehicle.is_none() || router.vehicle == router.personal_car)
            && !h
                .work
                .as_ref()
                .is_some_and(|work| matches!(work.kind, WorkKind::Driver { .. }))
        {
            let car = router.vehicle.and_then(|id| world.vehicles.get(id));
            let recovering_car = matches!(h.decision.kind, HumanDecisionKind::DepositAtHome)
                && car
                    .is_some_and(|car| car.trans.pos.distance2(pos) > NEAR_PARKING_RADIUS.powi(2));
            if !recovering_car
                && car.is_none_or(|vehicle| matches!(vehicle.vehicle.kind, VehicleKind::Car))
            {
                let now = elapsed_ticks(resources);
                let paths = transit_paths.get_or_insert_with(|| {
                    let tram = resources.read::<crate::map_dynamic::transit::TramTransit>();
                    TransitPaths::with_modes(&transit, rail.as_deref(), Some(&tram), now, |transit, line, mode| {
                        if mode == crate::map_dynamic::transit::ServiceMode::Tram {
                            transit.headway_for(line, mode)
                        } else {
                            headway(transit, line)
                        }
                    })
                });
                if paths.has_service() {
                    let nearby_car = car.map(|car| car.trans.pos).filter(|&car_pos| {
                        car_pos.distance2(origin) <= PERSONAL_CAR_ACCESS_RADIUS.powi(2)
                    });
                    let walk_speed = f64::from(h.pedestrian.walking_speed);
                    let credit = resources
                        .read::<crate::map_dynamic::transit::JourneyStats>()
                        .credit(id, now);
                    let plan = |search| {
                        paths.winning_steps(
                            origin,
                            pos,
                            &h.location,
                            map,
                            now,
                            nearby_car,
                            walk_speed,
                            credit,
                            search,
                            |line| transit.allows_line_for_trip(id, router, line),
                        )
                    };
                    let mut stats = resources.write::<crate::map_dynamic::transit::JourneyStats>();
                    // A trip that waited out its deadline is planned without transit, and so
                    // is one that starts or ends nowhere: no search can say where to board.
                    if origin.is_finite() && pos.is_finite() && !stats.search_expired(id, now) {
                        let (mut pending, resuming) =
                            stats.take_search(id, now, transit.revision, origin, pos);
                        // A resumed search spends its own allotment only; what it
                        // leaves goes back to the new requests.
                        let allotment = if resuming {
                            resumed_allotments.get(&id).copied().unwrap_or(0)
                        } else {
                            usize::from(new_requests != 0) * passenger_work
                        };
                        let deferred = if allotment == 0 {
                            true
                        } else {
                            new_requests -= usize::from(!resuming);
                            let mut work = allotment;
                            let mut slice = SearchSlice::new(&mut pending, &mut work);
                            transit_steps = plan(Some(&mut slice));
                            prefer_car = slice.prefer_car;
                            let deferred = slice.deferred;
                            // A new request pays from the shared pool; a resumed one
                            // from its allotment and returns what is left.
                            if resuming {
                                passenger_work += work;
                            } else {
                                passenger_work -= allotment - work;
                            }
                            deferred
                        };
                        if deferred {
                            stats.defer_search(id, pending);
                            stats.discard_plan(id);
                            router.clear_steps(parking);
                            if h.location == Location::Outside {
                                // Keep the start position stable while the saved search advances.
                                if h.collider.is_none() {
                                    Router::restore_walking(h, origin, resources);
                                }
                                h.it = Itinerary::NONE;
                                h.speed.0 = 0.0;
                            }
                            return;
                        }
                    }
                }
            }
        }

        let replacing_wait = matches!(router.cur_step, Some(RoutingStep::WaitAtStop { .. }));
        router.clear_steps(parking);
        if replacing_wait && h.location == Location::Outside && h.collider.is_none() {
            Router::restore_walking(h, h.trans.pos, resources);
        }
        let router = &mut h.router;
        let pending = has_searches.then(|| driveways.properties.take_search(id)).flatten();
        let resuming_exit = parked_owner.is_some()
            && matches!(pending.as_ref().map(|p| &p.stage), Some(ParkingSearchStage::Fallback(..)));
        let mut parking_budget = checked_property.then(|| PropertyBudget::new(now, pending));
        // Set where an owner's drive is given up for a walk: the only walks that cost the
        // destination cell a penalty.
        let mut fell_back = false;
        let mut route = if transit_steps.is_some() && !prefer_car {
            // Install the ride below, once parking can no longer defer the choice.
            Ok(Vec::new())
        } else {
            if !transit.lines.is_empty() {
                let mut journeys = resources.write::<crate::map_dynamic::transit::JourneyStats>();
                journeys.forget_search(id);
                journeys.discard_plan(id);
            }
            let property_route = if let Some(car) = parked_owner.filter(|_| resuming_exit) {
                Some(vec![RoutingStep::GetOutVehicle(car), RoutingStep::WalkTo(pos)])
            } else if let Some(budget) = parking_budget.as_mut() {
                let eligible = building.filter(|&site| {
                    parking_eligible(
                        map,
                        &resources.read::<BuildingInfos>(),
                        id,
                        site,
                        router.target_dest,
                        router.trip_purpose,
                        h.work.as_ref().map(|work| work.workplace),
                        active_parking_basket(&h.household, id, resources),
                    )
                });
                router.property_steps(
                    id,
                    h.trans.pos,
                    pos,
                    eligible,
                    true,
                    parking,
                    map,
                    &h.location,
                    &world.vehicles,
                    &mut driveways.properties,
                    &pickup_extra,
                    budget,
                )
            } else {
                None
            };
            if let Some(steps) = property_route {
                fell_back = !drives(&steps);
                Ok(steps)
            } else if checked_property && !prefers_public {
                Err(RouterError::ReservingParkingSpot(
                    ParkingReserveError::NoSpotFoundAfterSearch,
                ))
            } else {
                // A deferred search must suspend before `steps_to` reserves a curb. Suspending
                // afterwards would drop the plan without freeing the serialized spot, draining
                // the street one trip at a time.
                if let Some(pending) = parking_budget
                    .as_mut()
                    .and_then(|budget| budget.suspend(dest, router.personal_car))
                {
                    suspend_property_route(id, h, &mut driveways.properties, pending);
                    return;
                }
                router.steps_to(
                    pos,
                    origin,
                    parking,
                    map,
                    &h.location,
                    &world.vehicles,
                    h.work.as_ref(),
                )
            }
        };
        if matches!(route, Err(RouterError::ReservingParkingSpot(_)))
            && !checked_property
            && has_public_parking
            && router.vehicle.is_some()
            && router.vehicle == router.personal_car
            && !router.walk_only_pickup
        {
            if property_requests + pending_requests >= PROPERTY_REQUESTS_PER_TICK {
                return;
            }
            property_requests += 1;
            if let Some(steps) = router.property_steps(
                id,
                h.trans.pos,
                pos,
                None,
                false,
                parking,
                map,
                &h.location,
                &world.vehicles,
                &mut driveways.properties,
                &pickup_extra,
                parking_budget.insert(PropertyBudget::new(now, None)),
            ) {
                fell_back = !drives(&steps);
                route = Ok(steps);
            }
        }
        if let Some(pending) = parking_budget
            .as_mut()
            .and_then(|budget| budget.suspend(dest, router.personal_car))
        {
            suspend_property_route(id, h, &mut driveways.properties, pending);
            return;
        }
        // A faster drive estimate did not include parking, pickup or the
        // last walk. Keep the metered ride until all three have succeeded.
        if let Some((mut steps, paths, ordinals)) =
            transit_steps.filter(|_| !route.as_ref().is_ok_and(|steps| drives(steps)))
        {
            if let Some(car) = parked_owner {
                steps.insert(0, RoutingStep::GetOutVehicle(car));
            }
            resources.write::<crate::map_dynamic::transit::JourneyStats>().install_plan(
                id, router.trip_start.unwrap_or(now), &steps, &transit, ordinals,
            );
            let mut paths = paths.into_iter();
            router.transit_walks = Some(Box::new(std::array::from_fn(|_| paths.next())));
            fell_back = false;
            route = Ok(steps);
        }
        if matches!(route, Err(RouterError::ReservingParkingSpot(_))) {
            if let Some(car) = router
                .personal_car
                .filter(|car| router.vehicle == Some(*car))
            {
                let truck = h.work.as_ref().is_some_and(
                    |work| matches!(work.kind, WorkKind::Driver { truck, .. } if truck == car),
                );
                if !truck {
                    crate::diagnostics::record_park_fail_walk();
                    fell_back = true;
                    if h.location == Location::Vehicle(car)
                        && world.vehicles.get(car).is_some_and(|v| on_road(v).is_some())
                    {
                        let recover_in_place = checked_property || has_public_parking;
                        let exit_pos = world.vehicles.get(car).map_or(h.trans.pos, |v| {
                            if recover_in_place {
                                exit_beside(map, v)
                            } else {
                                v.trans.pos
                            }
                        });
                        origin = exit_pos;
                        walk_outside(id, exit_pos, &cbuf_human, &mut h.location);
                        h.it = Itinerary::NONE;
                        if recover_in_place {
                            let home = map.get(h.home.house).map(|home| home.door_pos);
                            cbuf_vehicle.exec_ent(car, move |sim| recover_car_later(sim, car, home));
                        } else {
                            router.forget_vehicle(car);
                            cbuf_vehicle.kill(car);
                        }
                    }
                    let vehicle = router.vehicle.take();
                    route = router.steps_to(
                        pos,
                        origin,
                        parking,
                        map,
                        &h.location,
                        &world.vehicles,
                        h.work.as_ref(),
                    );
                    router.vehicle = vehicle;
                }
            }
        }

        let exit_walk = route.as_ref().is_ok_and(|steps| {
            matches!(steps.as_slice(), [RoutingStep::GetOutVehicle(_), RoutingStep::WalkTo(_)])
        });
        // A drive can queue Unpark during the spline. Only a fallback walk
        // needs to wait for the exit pose that GetOutVehicle will use.
        if exit_walk && matches!(h.location, Location::Vehicle(car) if Some(car) == router.personal_car
            && world.vehicles.get(car).is_some_and(|v| matches!(v.vehicle.state, VehicleState::RoadToPark(..))))
        {
            return;
        }
        // Curb failures share the property request cap. A suspended search
        // holds neither a destination bay nor a second copy of the path.
        if let Some(car) = parked_owner.filter(|_| exit_walk) {
            if parking_budget.is_none() {
                if property_requests + pending_requests >= PROPERTY_REQUESTS_PER_TICK {
                    return;
                }
                property_requests += 1;
            }
            // Start the fallback once, sharing what remains of this tick.
            // A map edit invalidates the frontier, never its debit or deadline.
            let mut budget = if resuming_exit {
                parking_budget.take().unwrap()
            } else {
                let mut exit = PropertyBudget::new(now, None);
                if let Some(previous) = parking_budget.as_ref() {
                    exit.slice = previous.work;
                    exit.work = previous.work;
                }
                exit
            };
            let revision = map.directed_route_revision();
            let mut search = match budget.previous.take() {
                Some(ParkingSearchStage::Fallback(from, to, Some(saved)))
                    if from == origin && to == pos && saved.revision == revision =>
                {
                    Some(saved.frontier)
                }
                _ => None,
            };
            match Itinerary::route_with_work(
                now, origin, None, ItineraryTarget::Position(pos), map, PathKind::Pedestrian,
                &mut search, &mut budget.work,
            ) {
                std::task::Poll::Ready(Some(plan)) => {
                    route = Ok(vec![RoutingStep::GetOutVehicle(car),
                        RoutingStep::WalkFromParking(origin, pos, Box::new(plan))]);
                }
                std::task::Poll::Ready(None) => route = Err(RouterError::NoWalkingRoute),
                std::task::Poll::Pending => {
                    budget.defer(ParkingSearchStage::Fallback(
                        origin, pos, search.map(|frontier| Box::new(ExitSearch { revision, frontier })),
                    ));
                    if let Some(pending) = budget.suspend(dest, Some(car)) {
                        suspend_property_route(id, h, &mut driveways.properties, pending);
                        return;
                    }
                    route = Err(RouterError::NoWalkingRoute);
                }
            }
        } else if (fell_back || (h.household.on_errand() && !router.walk_only_pickup))
            && route.as_ref().is_ok_and(|steps| steps.iter().all(|step| {
                matches!(step, RoutingStep::GetOutBuilding(_) | RoutingStep::GetOutVehicle(_) | RoutingStep::WalkTo(_))
            }))
            && !walk_exists(map, origin, pos)
        {
            route = Err(RouterError::NoWalkingRoute);
        }

        router.steps = match route {
            Ok(steps) => steps,
            Err(error) => {
                if matches!(error, RouterError::NoWalkingRoute) {
                    // End the trip once. Keep the cause for diagnostics
                    // until a new destination or a successful plan.
                    on_cancel(router);
                    router.clear_steps(parking);
                    router.target_dest = None;
                    router.cur_dest = None;
                    router.replan_at_alight = false;
                    router.last_error = Some(RouterError::NoWalkingRoute);
                    h.it = Itinerary::wait_for_reroute(PathKind::Pedestrian, pos);
                } else {
                    router.last_error = parking_budget.as_ref().and_then(PropertyBudget::error).or(Some(error));
                }
                return;
            }
        };
        let mode = if router
            .steps
            .iter()
            .any(|step| matches!(step, RoutingStep::RideTransit { .. }))
        {
            TripMode::Transit
        } else if router.steps.iter().any(|step| {
            matches!(
                step,
                RoutingStep::DriveTo(..) | RoutingStep::DriveProperty(..)
            )
        }) {
            TripMode::Car
        } else {
            TripMode::Walk
        };
        router.trip_mode.plan(mode);
        if mode != TripMode::Transit {
            let drives_own_car = router.personal_car.is_some()
                && router.vehicle == router.personal_car
                && !h.work.as_ref().is_some_and(|work| {
                    matches!(work.kind, WorkKind::Driver { truck, .. } if Some(truck) == router.personal_car)
                });
            let car_pos = router
                .personal_car
                .and_then(|car| world.vehicles.get(car))
                .map(|car| car.trans.pos.xy());
            crate::map_dynamic::mode_choice::on_plan(
                &mut resources.write(),
                id,
                router,
                mode,
                drives_own_car,
                fell_back,
                elapsed_ticks(resources),
                h.trans.pos.xy(),
                car_pos,
                matches!(h.location, Location::Vehicle(_)),
                pos.xy(),
                h.pedestrian.walking_speed,
            );
        }
        if let Some(building) = building {
            router.steps.push(RoutingStep::GetInBuilding(building));
        }

        // Callers use last_error to abort trips. A walking fallback is a committed route.
        router.last_error = None;
        router.cur_dest = router.target_dest;

        router.steps.reverse();
    });
    resources.write::<crate::map_dynamic::mode_choice::ModeCosts>().fold_samples();
}

fn drives(steps: &[RoutingStep]) -> bool {
    steps.iter().any(|step| {
        matches!(
            step,
            RoutingStep::DriveTo(..) | RoutingStep::DriveProperty(..)
        )
    })
}

fn suspend_property_route(
    id: HumanID,
    human: &mut HumanEnt,
    properties: &mut BuildingParking,
    pending: PendingPropertySearch,
) {
    if human.location == Location::Outside {
        // The itinerary phase follows routing. Stop the discarded route
        // before it can move the origin of the admitted pickup search.
        human.it = Itinerary::NONE;
        human.speed.0 = 0.0;
    }
    properties.suspend_search(id, pending);
}

// Both GoHome and DepositAtHome use the Home purpose.
fn return_home_employer(
    human: &HumanEnt,
    destination: Destination,
    resources: &Resources,
) -> Option<CompanyID> {
    if !matches!(human.decision.kind, HumanDecisionKind::GoHome(home)
        if destination == Destination::Building(home) && home == human.home.house)
    {
        return None;
    }
    let work = human.work.as_ref()?;
    let employer = human.router.trip_context.employer()?;
    (human.location == Location::Building(work.workplace)
        && work.employer.is_none_or(|assigned| assigned == employer)
        && resources.read::<BuildingInfos>().owner(work.workplace)
            == Some(SoulID::GoodsCompany(employer)))
    .then_some(employer)
}

pub fn routing_update_system(world: &mut World, resources: &mut Resources) {
    profiling::scope!("map_dynamic::routing_update_system");
    let map: &Map = &resources.read();
    let cbuf_human: &ParCommandBuffer<HumanEnt> = &resources.read();
    let cbuf_vehicle: &ParCommandBuffer<VehicleEnt> = &resources.read();

    world.humans.edit_active(HumanWork::RouteStep, |body, h| {
        if !h.router.has_route_step() || h.it.is_pedestrian_egress() {
            return;
        }

        if h.router.refuse_closed_destinations(map) {
            h.decision.wait = 0;
        }
        if h.router.replan_at_alight
            && h.router.target_dest.is_none()
            && !matches!(h.location, Location::Transit(_))
            && !h.router.personal_car.is_some_and(|car| {
                resources
                    .read::<DrivewayTraffic>()
                    .properties
                    .is_moving(car)
            })
        {
            return;
        }

        if matches!(
            h.router.cur_step,
            Some(RoutingStep::WalkTo(_) | RoutingStep::WalkProperty(..))
        ) && h.router.target_dest.is_some()
            && h.it.failed_walk()
        {
            // A positive retry delay means a search actually failed. A
            // zero delay is the normal first frame of a queued walk.
            let replan = h.household.on_errand()
                || h.router.personal_car.is_some()
                || matches!(h.router.steps.last(), Some(RoutingStep::WaitAtStop { .. }));
            if let Some(car) = h.router.personal_car {
                resources.write::<DrivewayTraffic>().properties.release_arrival(car);
            }
            let mut parking = resources.write::<ParkingManagement>();
            if replan {
                h.router.clear_steps(&mut parking);
                h.router.retry_walk();
            } else {
                h.router.cancel_route(&mut parking);
                h.router.last_error = Some(RouterError::NoWalkingRoute);
            }
            h.it = Itinerary::NONE;
            h.decision.wait = 0;
            return;
        }

        if let Some(RoutingStep::DriveTo(car, obj)) = h.router.cur_step {
            if h.location == Location::Vehicle(car) && map.has_junction_rules() {
                if let Some(vehicle) = world.vehicles.get_mut(car) {
                    if vehicle.it.is_missing()
                        && !vehicle.vehicle.state.is_parked()
                        && !vehicle.trans.pos.is_close(obj, OBJECTIVE_OK_DIST)
                        && map.junction_rules_near(vehicle.trans.pos, OBJECTIVE_OK_DIST)
                    {
                        // Keep the current step and any cargo manifest until the
                        // original vehicle reaches this drive objective.
                        vehicle.it = Itinerary::wait_for_reroute(PathKind::Vehicle, obj);
                        return;
                    }
                }
            }
            // Plan again when the personal car cannot reach its parking spot, e.g. after
            // loading a save or when its road lost its connection to the destination.
            if h.router.personal_car == Some(car)
                && world.vehicles.get(car).is_some_and(|v| {
                    v.it.is_wait_for_reroute().is_some()
                        && !h.router.can_drive_cached(map, v.trans.pos, obj)
                })
            {
                if h.router.target_dest.is_none() {
                    // A park plan has no destination to plan again for. Without steps,
                    // the idle car is parked beside its road or its owner gets out.
                    h.router
                        .clear_steps(&mut resources.write::<ParkingManagement>());
                } else {
                    h.router.reset_dest();
                }
                return;
            }
        }

        let itin: &Itinerary = &h.it;
        let mut cur_step_over = true;

        if let Some(ref step) = h.router.cur_step {
            cur_step_over = match *step {
                RoutingStep::WalkTo(_)
                | RoutingStep::WalkProperty(..)
                | RoutingStep::WalkFromParking(..) => itin.has_ended(0.0),
                RoutingStep::DriveProperty(car, ref plan, started) => {
                    let Some(actor) = world.vehicles.get_mut(car) else {
                        h.router.reset_dest();
                        return;
                    };
                    let mut traffic = resources.write::<DrivewayTraffic>();
                    let properties = &mut traffic.properties;
                    let held = properties.held_access(car);
                    if plan.is_some() {
                        let now = elapsed_ticks(resources);
                        if now.0.saturating_sub(started.0) > 240 {
                            h.router.last_error = Some(RouterError::PropertyParkingBlocked);
                            h.router.reset_dest();
                            return;
                        }
                        let Some(RoutingStep::DriveProperty(_, plan, _)) = &mut h.router.cur_step
                        else {
                            unreachable!()
                        };
                        let route = plan.as_ref().unwrap();
                        if !route.valid(map)
                            || held.is_some_and(|target| route.destination() != target)
                        {
                            let origin = properties.stored_access(car).or_else(|| {
                                let lane = PathKind::Vehicle.nearest_lane(map, actor.trans.pos)?;
                                directed_at(map, actor.trans.pos, lane)
                            });
                            let refreshed = origin.zip(held).and_then(|(origin, target)| {
                                let mut work = PROPERTY_WORK_PER_INTENT;
                                match DirectedSearch::new(origin, target).advance(map, &mut work) {
                                    DirectedSearchResult::Feasible(plan) => Some(Box::new(plan)),
                                    _ => None,
                                }
                            });
                            if let Some(refreshed) = refreshed {
                                *plan = Some(refreshed);
                            } else {
                                h.router.last_error = Some(RouterError::PropertyParkingBlocked);
                                h.router.reset_dest();
                                return;
                            }
                        }
                        let route = plan.as_ref().unwrap();
                        if properties.parked_at(car).is_some() {
                            if !properties.start_departure(
                                &mut resources.write::<TransportGrid>(),
                                car,
                                actor,
                                route.as_ref().clone(),
                            ) {
                                return;
                            }
                        } else {
                            actor.it = route.as_ref().clone().into_itinerary();
                        }
                        *plan = None;
                        h.router.trip_mode.drove();
                        return;
                    }
                    if properties.is_moving(car) {
                        return;
                    }
                    // A reroute that can no longer reach the reserved bay strands the
                    // driver: the drive step never completes while the queued parking
                    // step keeps the arrival claim alive. Propagate the failed reroute.
                    if actor.it.is_wait_for_reroute().is_some() {
                        let stranded = match actor.it.target() {
                            Some(ItineraryTarget::DirectedLane(lane, offset)) => DirectedEndpoint {
                                lane,
                                offset_cm: (offset * 100.0) as u32,
                            }
                            .transform(map)
                            .is_none_or(|target| !can_drive(map, actor.trans.pos, target.pos)),
                            _ => true,
                        };
                        if stranded {
                            h.router.reset_dest();
                            return;
                        }
                    }
                    if let Some(target) = held.filter(|target| {
                        actor.it.target()
                            != Some(ItineraryTarget::DirectedLane(target.lane, target.offset()))
                    }) {
                        actor.it =
                            Itinerary::wait_for_reroute_to_lane(target.lane, target.offset());
                        return;
                    }
                    actor.it.has_ended(0.0)
                }
                RoutingStep::ParkProperty(car, site, deadline) => {
                    let Some(actor) = world.vehicles.get_mut(car) else {
                        h.router.reset_dest();
                        return;
                    };
                    let mut traffic = resources.write::<DrivewayTraffic>();
                    let properties = &mut traffic.properties;
                    if properties.parked_at(car) == Some(site) {
                        true
                    } else if properties.is_moving(car) {
                        false
                    } else if elapsed_ticks(resources) >= deadline
                        || h.router.personal_car != Some(car)
                        || !properties.has_arrival(car, site, body)
                        || !parking_eligible(
                            map,
                            &resources.read::<BuildingInfos>(),
                            body,
                            site,
                            h.router.target_dest,
                            h.router.trip_purpose,
                            h.work.as_ref().map(|work| work.workplace),
                            active_parking_basket(&h.household, body, resources),
                        )
                    {
                        properties.release_arrival(car);
                        h.router.last_error = Some(RouterError::PropertyParkingUnavailable(site));
                        h.router.reset_dest();
                        return;
                    } else {
                        properties.start_arrival(
                            map,
                            &mut resources.write::<TransportGrid>(),
                            car,
                            actor,
                        );
                        false
                    }
                }
                RoutingStep::DriveTo(vehicle, _) => world
                    .vehicles
                    .get(vehicle)
                    .map(|x| &x.it)
                    .map(|x| x.has_ended(0.0))
                    .unwrap_or(true),
                RoutingStep::Park(vehicle, _) => world
                    .vehicles
                    .get(vehicle)
                    .map(|x| &x.vehicle)
                    .map(|x| x.state.is_parked())
                    .unwrap_or(true),
                RoutingStep::Unpark(_) => true,
                RoutingStep::GetInVehicle(_) => true,
                RoutingStep::GetOutVehicle(_) => true,
                RoutingStep::GetInBuilding(_) => true,
                RoutingStep::GetOutBuilding(_) => true,
                RoutingStep::WaitAtStop { .. } => h.location.is_transit(),
                RoutingStep::RideTransit { .. } => !h.location.is_transit(),
            };
        }
        if !cur_step_over {
            return;
        }
        if let (
            Some(RoutingStep::Park(truck, None)),
            Some(Destination::Building(site)),
            Some(work),
        ) = (&h.router.cur_step, h.router.cur_dest, &h.work)
        {
            if let crate::souls::desire::WorkKind::Driver {
                truck: assigned,
                load: Some(load),
                ..
            } = work.kind
            {
                if assigned == *truck
                    && h.location == Location::Vehicle(*truck)
                    && h.router.cur_dest == h.router.target_dest
                {
                    if let Some(actor) = world.vehicles.get(*truck) {
                        if let VehicleState::Parked(spot) = &actor.vehicle.state {
                            if spot.exists(&map.parking) {
                                resources
                                    .write::<crate::economy::cargo::CargoBook>()
                                    .record_truck_parking(
                                        load,
                                        body,
                                        *truck,
                                        work.workplace,
                                        site,
                                        spot.id(),
                                    );
                            }
                        }
                    }
                }
            }
        }
        let trans: &Transform = &h.trans;

        let pos = match h.location {
            Location::Outside | Location::TransitHeld => trans.pos,
            Location::RailTransit(id) => world
                .trains
                .get(id)
                .map_or(trans.pos, |train| train.trans.pos),
            Location::Vehicle(id) | Location::Transit(id) => world
                .vehicles
                .get(id)
                .map(|x| x.trans.pos)
                .unwrap_or_else(|| trans.pos),
            Location::Building(id) => map
                .buildings()
                .get(id)
                .map(|b| b.door_pos)
                .unwrap_or_else(|| trans.pos),
        };

        let mut next_step_ready = true;

        if let Some(step) = h.router.steps.last() {
            next_step_ready = match *step {
                RoutingStep::WalkTo(_)
                | RoutingStep::WalkProperty(..)
                | RoutingStep::WalkFromParking(..) => true,
                RoutingStep::DriveTo(_, _)
                | RoutingStep::DriveProperty(..)
                | RoutingStep::ParkProperty(..) => true,
                RoutingStep::Park(_, _) => true,
                // A parking manoeuvre finishes before the car can leave its spot.
                RoutingStep::Unpark(vehicle) => world.vehicles.get(vehicle).is_none_or(|v| {
                    !matches!(v.vehicle.state, VehicleState::RoadToPark(..))
                        && crate::transportation::tram_grant::vehicle_placement_clear(
                            resources,
                            v.trans,
                            v.vehicle.kind,
                        )
                }),
                RoutingStep::GetInVehicle(vehicle) => world
                    .vehicles
                    .get(vehicle)
                    .map(|v| {
                        let pickup = resources
                            .read::<DrivewayTraffic>()
                            .properties
                            .pedestrian_gate(vehicle)
                            .unwrap_or(v.trans.pos);
                        pickup.is_close(pos, 3.0)
                    })
                    .unwrap_or(true),
                RoutingStep::GetOutVehicle(_) => true,
                RoutingStep::GetInBuilding(build) => map
                    .buildings()
                    .get(build)
                    .map(|b| b.door_pos.is_close(pos, 3.0))
                    .unwrap_or(true),
                RoutingStep::GetOutBuilding(_) => true,
                RoutingStep::WaitAtStop { .. } => true,
                RoutingStep::RideTransit { .. } => h.location.is_transit(),
            };
        }

        if !next_step_ready {
            return;
        }

        let h: &mut HumanEnt = h;
        h.router.cur_step = h.router.steps.pop();

        let transit_walk = matches!(h.router.steps.last(), Some(RoutingStep::WaitAtStop { .. }))
            || matches!(h.router.trip_mode, TripProgress::RodeTransit);
        if let Some(ref mut next_step) = h.router.cur_step {
            match *next_step {
                RoutingStep::WalkTo(obj) => {
                    let mut route = None;
                    if transit_walk {
                        // Rebuild the same itinerary after loading or invalidating a cached walk.
                        route = h.router.transit_walks.as_deref_mut().and_then(|walks| {
                            walks.iter_mut().find_map(|path| {
                                if path
                                    .as_ref()
                                    .is_some_and(|path| path.matches(pos, obj, map))
                                {
                                    path.take().map(ValidatedWalk::into_itinerary)
                                } else {
                                    None
                                }
                            })
                        });
                    }
                    if (h.router.walk_only_pickup && h.household.on_errand()) || transit_walk {
                        route = route.or_else(|| {
                            Itinerary::route(
                                elapsed_ticks(resources),
                                pos,
                                obj,
                                map,
                                PathKind::Pedestrian,
                            )
                        });
                        if route.is_none() {
                            h.router.retry_walk();
                            h.it = Itinerary::NONE;
                            h.decision.wait = 0;
                            return;
                        }
                    }
                    // After Park and GetOutVehicle the itinerary phase can now
                    // plan from the settled exit. Keep the normal search tick.
                    // On failure the failed_walk branch reopens mode choice
                    // before any walking or countdown retry.
                    h.it = route
                        .unwrap_or_else(|| Itinerary::wait_for_reroute(PathKind::Pedestrian, obj));
                }
                RoutingStep::WalkFromParking(from, target, ref mut plan) => {
                    // Check the saved traversals against the live map, without
                    // running another path search. Replan if the exit moved.
                    if pos != from || !plan.proves_pedestrian_route(from, target, map) {
                        h.router.retry_walk();
                        h.it = Itinerary::NONE;
                        return;
                    }
                    h.it = std::mem::take(plan.as_mut());
                    h.router.cur_step = Some(RoutingStep::WalkTo(target));
                }
                RoutingStep::WalkProperty(target, ref mut plan) => {
                    // A curb pickup uses the ordinary search tick. Leave its
                    // answer on the step for the itinerary phase to consume.
                    if matches!(h.router.steps.last(), Some(RoutingStep::GetInVehicle(car))
                        if resources.read::<DrivewayTraffic>().properties.pedestrian_gate(*car).is_none())
                    {
                        h.it = Itinerary::wait_for_reroute(PathKind::Pedestrian, target);
                        return;
                    }
                    h.it = std::mem::take(plan.as_mut());
                    if h.it.is_none_or_wait() {
                        h.it = Itinerary::wait_for_reroute(PathKind::Pedestrian, target);
                    }
                }
                RoutingStep::DriveProperty(_, _, ref mut started) => {
                    *started = elapsed_ticks(resources);
                }
                RoutingStep::ParkProperty(_, _, ref mut deadline) => {
                    *deadline = Tick(elapsed_ticks(resources).0.saturating_add(240));
                }
                RoutingStep::DriveTo(vehicle, obj) => {
                    let route = Itinerary::wait_for_reroute(PathKind::Vehicle, obj);
                    if let Some(x) = world.vehicles.get_mut(vehicle) {
                        x.it = route;
                        if h.location == Location::Vehicle(vehicle) {
                            h.router.trip_mode.drove();
                        }
                    }
                }
                RoutingStep::Park(vehicle, ref mut spot) => {
                    if let Some(spot_resa) = spot.take() {
                        let Some(spot) = spot_resa.get(&map.parking) else {
                            resources.write::<ParkingManagement>().free(spot_resa);
                            h.router.reset_dest();
                            return;
                        };

                        let mut parking = resources.write::<ParkingManagement>();
                        if let Some(actor) = world.vehicles.get_mut(vehicle) {
                            actor.begin_parking(vehicle, spot.trans, spot_resa, &mut parking);
                        } else {
                            parking.free(spot_resa);
                        }
                    }
                }
                RoutingStep::Unpark(vehicle) => {
                    cbuf_vehicle.exec_ent(vehicle, move |sim| {
                        if sim
                            .world
                            .vehicles
                            .get(vehicle)
                            .is_some_and(|car| car.vehicle.state.is_parked())
                        {
                            unpark(sim, vehicle);
                        }
                    });
                }
                RoutingStep::GetInVehicle(vehicle) => {
                    if !world.vehicles.contains_key(vehicle) {
                        h.router.reset_dest();
                        return;
                    }
                    h.location = Location::Vehicle(vehicle);
                    walk_inside(body, h, cbuf_human);
                }
                RoutingStep::GetOutVehicle(vehicle) => {
                    let pos = Router::get_out_pos(
                        &world.vehicles,
                        vehicle,
                        resources
                            .read::<DrivewayTraffic>()
                            .properties
                            .pedestrian_gate(vehicle),
                        pos,
                    );
                    if h.router.personal_car == Some(vehicle) {
                        // Nobody would move a personal car left on the road again.
                        recover_abandoned_car(
                            &mut world.vehicles,
                            map,
                            &mut resources.write(),
                            resources,
                            vehicle,
                            map.get(h.home.house).map(|home| home.door_pos),
                        );
                    }
                    walk_outside(body, pos, cbuf_human, &mut h.location);
                }
                RoutingStep::GetInBuilding(build) => {
                    if !map.is_open_site(build) {
                        h.router.refuse_site(build);
                        return;
                    }
                    h.location = Location::Building(build);
                    resources
                        .write::<BuildingInfos>()
                        .get_in(build, SoulID::Human(body));
                    walk_inside(body, h, cbuf_human);
                    h.router.trip_context.set_employer(None);
                    match h.router.trip_purpose {
                        TripPurpose::Work => h.attend_work_for(
                            &resources.read::<prototypes::GameTime>(),
                            build,
                            &resources.read::<BuildingInfos>(),
                        ),
                        TripPurpose::Shopping | TripPurpose::Leisure => h.decision.wait = 0,
                        TripPurpose::Home if !h.household.carried.is_empty() => h.decision.wait = 0,
                        _ => {}
                    }
                    crate::map_dynamic::mode_choice::observe_trip_arrival(
                        resources,
                        body,
                        &h.router,
                        h.home.house,
                        h.pedestrian.walking_speed,
                        map,
                    );
                    on_arrival(&mut h.router, resources);
                }
                RoutingStep::GetOutBuilding(build) => {
                    let wpos = map
                        .buildings()
                        .get(build)
                        .map(|x| x.door_pos)
                        .unwrap_or(pos);
                    resources
                        .write::<BuildingInfos>()
                        .get_out(build, SoulID::Human(body));
                    walk_outside(body, wpos, cbuf_human, &mut h.location);
                }
                RoutingStep::WaitAtStop { ref mut since, .. } => *since = WAIT_NOT_STARTED,
                RoutingStep::RideTransit { .. } => {}
            }
        } else if matches!(h.router.cur_dest, Some(Destination::Outside(_))) {
            crate::map_dynamic::mode_choice::observe_trip_arrival(
                resources,
                body,
                &h.router,
                h.home.house,
                h.pedestrian.walking_speed,
                map,
            );
            on_arrival(&mut h.router, resources);
        }
    });
    resources.write::<crate::map_dynamic::mode_choice::ModeCosts>().fold_samples();
}

fn walk_inside(body: HumanID, h: &mut HumanEnt, cbuf: &ParCommandBuffer<HumanEnt>) {
    if let Some(coll) = h.collider.take() {
        cbuf.exec_ent(body, coll.destroy());
    }
    h.speed.0 = 0.0;
}

fn walk_outside(body: HumanID, pos: Vec3, cbuf: &ParCommandBuffer<HumanEnt>, loc: &mut Location) {
    *loc = Location::Outside;
    cbuf.exec_ent(body, move |sim| {
        let Some(pos) =
            crate::transportation::tram_grant::pedestrian_recovery_position(&sim.resources, pos)
        else {
            return;
        };
        let coll = put_pedestrian_in_transport_grid(&mut sim.write::<TransportGrid>(), pos);
        sim.world.edit_human(body, |h| {
            h.trans.pos = pos;
            h.collider = Some(coll);
        });
    });
}

/// Personal cars standing on the road with no route left and nobody inside or on the way to
/// them, with their owners. Nothing moves such a car, so it blocks its lane for good.
pub(crate) fn abandoned_cars(world: &World) -> Vec<(VehicleID, HumanID)> {
    let riding: BTreeSet<VehicleID> = world
        .humans
        .values()
        .filter_map(|h| match h.location {
            Location::Vehicle(id) => Some(id),
            _ => None,
        })
        .collect();
    world
        .humans
        .iter()
        .filter_map(|(owner, h)| {
            let car = h.router.personal_car?;
            let vehicle = world.vehicles.get(car)?;
            (on_road(vehicle).is_some()
                && vehicle.it.is_terminal()
                && vehicle.it.driveway_phase().is_none()
                && !riding.contains(&car)
                && !h.router.plans_with(car))
            .then_some((car, owner))
        })
        .collect()
}

/// How often personal cars left on the road are looked for, e.g. in saves from before cancelled
/// trips parked the car. Nothing in the simulation leaves one there otherwise.
const ABANDONED_CAR_SWEEP: u64 = TICKS_PER_MINUTE;

fn recover_abandoned_cars(world: &mut World, resources: &Resources) {
    let abandoned = abandoned_cars(world);
    if abandoned.is_empty() {
        return;
    }
    log::warn!(
        "taking {} abandoned personal cars off the road",
        abandoned.len()
    );
    let map = resources.read::<Map>();
    let mut parking = resources.write::<ParkingManagement>();
    for (car, owner) in abandoned {
        let home = world
            .humans
            .get(owner)
            .and_then(|owner| map.get(owner.home.house))
            .map(|home| home.door_pos);
        recover_abandoned_car(
            &mut world.vehicles,
            &map,
            &mut parking,
            resources,
            car,
            home,
        );
    }
}

/// Takes a personal car nobody drives off the road: it parks in a spot near where it stands,
/// otherwise it is moved to a spot near its owner's home. A car with neither is removed.
fn recover_abandoned_car(
    vehicles: &mut crate::VehicleStorage,
    map: &Map,
    parking: &mut ParkingManagement,
    resources: &Resources,
    car: VehicleID,
    home: Option<Vec3>,
) {
    let Some(vehicle) = vehicles.get_mut(car) else {
        return;
    };
    let Some(pos) = on_road(vehicle) else {
        return;
    };
    vehicle.it = Itinerary::NONE;
    if let Some(spot) = reserve_beside(pos, parking, map) {
        if let Some(trans) = spot.get(&map.parking).map(|spot| spot.trans) {
            vehicle.begin_parking(car, trans, spot, parking);
            return;
        }
        parking.free(spot);
    }
    if let Some(spot) = home.and_then(|door| parking.reserve_near(door, map).ok()) {
        if let Some(trans) = spot.get(&map.parking).map(|spot| spot.trans) {
            if let Some(collider) = vehicle.collider.take() {
                resources
                    .write::<TransportGrid>()
                    .remove_maintain(collider.0);
            }
            vehicle.trans = trans;
            vehicle.speed.0 = 0.0;
            parking.claim_vehicle(&spot, car);
            vehicle.vehicle.state = VehicleState::Parked(spot);
            return;
        }
        parking.free(spot);
    }
    resources.read::<ParCommandBuffer<VehicleEnt>>().kill(car);
}

/// A free spot within [`NEAR_PARKING_RADIUS`] beside the road a car stands on. Parking glides
/// the car straight into its spot, so a spot on another road would take it across a block.
fn reserve_beside(
    pos: Vec3,
    parking: &mut ParkingManagement,
    map: &Map,
) -> Option<SpotReservation> {
    let road = map.get(PathKind::Vehicle.nearest_lane(map, pos)?)?.parent;
    let spot = parking
        .reserve_near_radius(pos, map, NEAR_PARKING_RADIUS)
        .ok()?;
    let beside = spot
        .get(&map.parking)
        .and_then(|spot| map.get(spot.parent))
        .is_some_and(|lane| lane.parent == road);
    if beside {
        Some(spot)
    } else {
        parking.free(spot);
        None
    }
}

/// Steps that park a personal car in a spot beside its road and let its driver out.
fn park_beside(
    car: VehicleID,
    pos: Vec3,
    parking: &mut ParkingManagement,
    map: &Map,
) -> Option<Vec<RoutingStep>> {
    let here = reserve_beside(pos, parking, map)?;
    Some(vec![
        RoutingStep::Park(car, Some(here)),
        RoutingStep::GetOutVehicle(car),
    ])
}

/// Steps that take a personal car off the road near where it stands and let its driver out.
/// A spot beside its road is parked in directly; otherwise the car drives to the nearest spot
/// it can reach. Only trips with a destination use the drive: a stuck drive replans for it.
fn park_where_it_stands(
    car: VehicleID,
    pos: Vec3,
    parking: &mut ParkingManagement,
    map: &Map,
) -> Option<Vec<RoutingStep>> {
    if let Some(steps) = park_beside(car, pos, parking, map) {
        return Some(steps);
    }
    let spot = parking.reserve_near(pos, map).ok()?;
    match spot.park_pos(map).filter(|&to| can_drive(map, pos, to)) {
        Some(to) => Some(vec![
            RoutingStep::DriveTo(car, to),
            RoutingStep::Park(car, Some(spot)),
            RoutingStep::GetOutVehicle(car),
        ]),
        None => {
            parking.free(spot);
            None
        }
    }
}

/// Parks the personal car a human sits in once their trip is cancelled. Without a spot beside
/// its road the human gets out and the car is taken off the road like an abandoned one.
fn park_idle_car(
    id: HumanID,
    h: &mut HumanEnt,
    map: &Map,
    parking: &mut ParkingManagement,
    vehicles: &HopSlotMap<VehicleID, VehicleEnt>,
    cbuf_human: &ParCommandBuffer<HumanEnt>,
    cbuf_vehicle: &ParCommandBuffer<VehicleEnt>,
) {
    let Location::Vehicle(car) = h.location else {
        return;
    };
    if h.router.personal_car != Some(car) {
        return;
    }
    let Some(vehicle) = vehicles
        .get(car)
        .filter(|vehicle| on_road(vehicle).is_some())
    else {
        return;
    };
    if let Some(mut steps) = park_beside(car, vehicle.trans.pos, parking, map) {
        steps.reverse();
        h.router.steps = steps;
        return;
    }
    walk_outside(id, exit_beside(map, vehicle), cbuf_human, &mut h.location);
    h.it = Itinerary::NONE;
    let home = map.get(h.home.house).map(|home| home.door_pos);
    cbuf_vehicle.exec_ent(car, move |sim| recover_car_later(sim, car, home));
}

pub(crate) fn recover_car_later(sim: &mut crate::Simulation, car: VehicleID, home: Option<Vec3>) {
    let (world, resources) = sim.world_res();
    recover_abandoned_car(
        &mut world.vehicles,
        &resources.read::<Map>(),
        &mut resources.write::<ParkingManagement>(),
        resources,
        car,
        home,
    );
}

/// Where a driver steps out of a car: on the nearest sidewalk, otherwise beside the car.
fn exit_beside(map: &Map, car: &VehicleEnt) -> Vec3 {
    let pos = curb_exit(car.trans);
    map.nearest_lane(
        pos,
        crate::map::LaneKind::Walking,
        Some(NEAR_PARKING_RADIUS),
    )
    .and_then(|lane| map.get(lane))
    .map_or(pos, |lane| lane.points.project_segment(pos).0)
}

/// Position of a car that is on a driving lane, as opposed to parked or parking.
fn on_road(vehicle: &VehicleEnt) -> Option<Vec3> {
    (matches!(vehicle.vehicle.kind, VehicleKind::Car)
        && vehicle.it.driveway_phase().is_none()
        && matches!(
            vehicle.vehicle.state,
            VehicleState::Driving | VehicleState::Panicking(_)
        ))
    .then_some(vehicle.trans.pos)
}

pub(crate) type WalkingReach = crate::economy::WalkingComponents;

#[cfg(test)]
thread_local! {
    static CAN_DRIVE_CHECKS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// Whether a vehicle route can exist between the driving lanes nearest to both positions.
pub(crate) fn can_drive(map: &Map, from: Vec3, to: Vec3) -> bool {
    #[cfg(test)]
    CAN_DRIVE_CHECKS.set(CAN_DRIVE_CHECKS.get() + 1);
    let nearest = |pos| PathKind::Vehicle.nearest_lane(map, pos);
    match (nearest(from), nearest(to)) {
        // Same-lane trips may only need a local path — unless the target sits behind the
        // car: driving backwards along a lane needs a loop, which only a cyclic component
        // of the lane's component proves.
        (Some(start), Some(end)) if start == end => match (
            directed_at(map, from, start),
            directed_at(map, to, end),
        ) {
            (Some(a), Some(b)) if b.offset_cm < a.offset_cm => {
                map.driving_component(start).is_some()
            }
            _ => true,
        },
        (Some(start), Some(end)) => can_drive_to_lane(map, start, end),
        _ => false,
    }
}

pub(super) fn can_drive_to_lane(
    map: &Map,
    start: crate::map::LaneID,
    end: crate::map::LaneID,
) -> bool {
    start == end || map.can_drive_between(start, end)
}

pub(crate) fn directed_at(
    map: &Map,
    pos: Vec3,
    lane: crate::map::LaneID,
) -> Option<DirectedEndpoint> {
    let points = &map.get(lane)?.points;
    let (projection, end) = points.project_segment_2d(pos.xy());
    let start = end.checked_sub(1)?;
    let offset = points
        .segments()
        .take(start)
        .map(|segment| segment.src.distance(segment.dst))
        .sum::<f32>()
        + points[start].distance(projection);
    Some(DirectedEndpoint {
        lane,
        offset_cm: (offset * 100.0).floor() as u32,
    })
}

fn walk_exists(map: &Map, from: Vec3, to: Vec3) -> bool {
    Itinerary::route(Tick(0), from, to, map, PathKind::Pedestrian).is_some()
}

pub(crate) fn curb_exit(trans: Transform) -> Vec3 {
    trans.pos + trans.dir.cross(Vec3::Z) * 2.0
}

pub(crate) fn walking_route_distance(map: &Map, start: Vec3, end: Vec3) -> Option<f32> {
    let route = Itinerary::route(Tick(0), start, end, map, PathKind::Pedestrian)?;
    let mut pos = start;
    let mut distance = 0.0;
    for &point in route.local_path().iter().rev() {
        distance += pos.distance(point);
        pos = point;
    }
    if let Some(route) = route.get_route() {
        for (index, step) in route.reversed_route.iter().enumerate().rev() {
            if index == 0 {
                let points =
                    PathKind::Pedestrian.local_route(map, step.destination_lane(), pos, end)?;
                distance += pos.distance(points.first()) + points.length();
            } else {
                let points = step.raw_points(map)?;
                let (first, last) = match step.dir {
                    TraverseDirection::Forward => (points.first(), points.last()),
                    TraverseDirection::Backward => (points.last(), points.first()),
                };
                distance += pos.distance(first) + points.length();
                pos = last;
            }
        }
    }
    Some(distance)
}

impl Router {
    pub fn new(personal_car: Option<VehicleID>) -> Self {
        Self {
            steps: vec![],
            cur_step: None,
            target_dest: None,
            personal_car,
            vehicle: personal_car,
            cur_dest: None,
            last_error: None,
            trip_start: None,
            trip_mode: TripProgress::Walk,
            trip_purpose: TripPurpose::Other,
            trip_context: TripContext::None,
            walk_only_pickup: false,
            replan_at_alight: false,
            transit_walks: None,
            drive_check: None,
        }
    }

    /// Where `GetOutVehicle` puts the pedestrian: the site's pedestrian gate
    /// when the building lays one out, else a car-width beside the vehicle,
    /// else the position the step started from. The parked-occupant walk check
    /// validates from here so it tests the walk the resident actually walks
    /// (PI-COMPAT-P1.2).
    fn get_out_pos(
        cars: &HopSlotMap<VehicleID, VehicleEnt>,
        vehicle: VehicleID,
        gate: Option<Vec3>,
        fallback: Vec3,
    ) -> Vec3 {
        gate.or_else(|| cars.get(vehicle).map(|v| curb_exit(v.trans)))
            .unwrap_or(fallback)
    }

    pub fn cur_step(&self) -> Option<&RoutingStep> {
        self.cur_step.as_ref()
    }

    /// Whether the vehicle has parked and only the walk to the destination is left.
    pub(crate) fn parked_and_walking(&self) -> bool {
        matches!(self.cur_step, Some(RoutingStep::WalkTo(_)))
            && !self.steps.iter().any(|step| {
                matches!(
                    step,
                    RoutingStep::Unpark(_)
                        | RoutingStep::GetInVehicle(_)
                        | RoutingStep::DriveTo(..)
                        | RoutingStep::Park(..)
                        | RoutingStep::GetOutVehicle(_)
                )
            })
    }

    /// Whether the vehicle has parked for `site` and only the walk to its door
    /// is left: a truck sent to collect there has arrived.
    pub(crate) fn parked_at(&self, site: BuildingID) -> bool {
        self.target_dest == Some(Destination::Building(site)) && self.parked_and_walking()
    }

    pub fn trip_origin(&self) -> Option<Destination> {
        match self.trip_context {
            TripContext::Travelling { origin, .. } => Some(origin),
            _ => None,
        }
    }

    pub(crate) fn clear_trip_origin(&mut self) {
        if let TripContext::Travelling { employer, .. } = self.trip_context {
            self.trip_context = employer.map_or(TripContext::None, TripContext::Employer);
        }
    }

    /// `can_drive` for a car that keeps waiting for a route, evaluated again only when its
    /// inputs change: the nearest lanes and their reachability are fixed between lane edits.
    fn can_drive_cached(&mut self, map: &Map, from: Vec3, to: Vec3) -> bool {
        let key = DriveCheck {
            lanes: (
                map.identity(),
                map.walking_topology_generation,
                map.driving_policy_generation,
            ),
            from: <[f32; 3]>::from(from).map(f32::to_bits),
            to: <[f32; 3]>::from(to).map(f32::to_bits),
            can_drive: false,
        };
        if let Some(check) = self
            .drive_check
            .as_deref()
            .filter(|c| c.lanes == key.lanes && c.from == key.from && c.to == key.to)
        {
            return check.can_drive;
        }
        let can_drive = can_drive(map, from, to);
        self.drive_check = Some(Box::new(DriveCheck { can_drive, ..key }));
        can_drive
    }

    /// Legacy goods pickups and errands of car owners stay on foot. A household without a
    /// car may take the bus for its errands.
    pub(crate) fn allows_transit(&self, household: &HouseholdStock) -> bool {
        !self.walk_only_pickup || (self.personal_car.is_none() && household.on_errand())
    }

    pub(super) fn take_pickup_walk(&mut self, pos: Vec3, map: &Map) -> Option<(Vec3, Itinerary)> {
        let RoutingStep::WalkProperty(target, plan) = self.cur_step.as_mut()? else {
            return None;
        };
        let walk = std::mem::take(plan.as_mut());
        walk.proves_pedestrian_route(pos, *target, map).then_some((*target, walk))
    }

    pub(crate) fn has_route_step(&self) -> bool {
        self.cur_step.is_some() || !self.steps.is_empty()
    }

    pub(crate) fn needs_route_change(&self, location: &Location) -> bool {
        if location.is_transit() {
            return false;
        }
        if self.replan_at_alight {
            return true;
        }
        if self.cur_dest != self.target_dest {
            return self.target_dest.is_some();
        }
        // Keep the car-state check in the routing pass. Vehicle edits can
        // make a cancelled driver eligible without mutating the human.
        !self.has_route_step()
            && matches!(location, Location::Vehicle(car) if Some(*car) == self.personal_car)
    }

    pub(crate) fn stamp_wait_start(&mut self, now: Tick) {
        if let Some(RoutingStep::WaitAtStop { since, .. }) = &mut self.cur_step {
            if *since == WAIT_NOT_STARTED {
                *since = now;
            }
        }
    }

    pub(super) fn has_ridden_transit(&self) -> bool {
        matches!(self.trip_mode, TripProgress::RodeTransit)
    }

    pub(super) fn waiting_alight(
        &self,
        line: LineID,
        stop: StopID,
        calls: &[StopID],
    ) -> Option<StopID> {
        match (self.cur_step.as_ref(), self.steps.last()) {
            (
                Some(RoutingStep::WaitAtStop {
                    line: waiting,
                    stop: boarding,
                    ..
                }),
                Some(RoutingStep::RideTransit {
                    line: riding,
                    alight,
                }),
            ) if *waiting == line
                && *boarding == stop
                && *riding == line
                && *alight != stop
                && calls.contains(alight) =>
            {
                Some(*alight)
            }
            _ => None,
        }
    }

    /// Start the next ride after the boarding system has checked the bus and stop.
    #[cfg(test)]
    pub(crate) fn board(human: &mut HumanEnt, bus: VehicleID, resources: &Resources) -> bool {
        Self::board_transit(human, Location::Transit(bus), resources)
    }

    pub(crate) fn board_transit(
        human: &mut HumanEnt,
        vehicle: Location,
        resources: &Resources,
    ) -> bool {
        let router = &mut human.router;
        if human.location != Location::Outside || !router.allows_transit(&human.household) {
            return false;
        }
        let Some(RoutingStep::WaitAtStop { line, .. }) = router.cur_step else {
            return false;
        };
        if !matches!(router.steps.last(), Some(RoutingStep::RideTransit { line: next, .. }) if *next == line)
        {
            return false;
        }

        router.cur_step = router.steps.pop();
        human.location = vehicle;
        human.it = Itinerary::NONE;
        human.speed.0 = 0.0;
        if let Some(collider) = human.collider.take() {
            resources
                .write::<TransportGrid>()
                .remove_maintain(collider.0);
        }
        true
    }

    /// End a ride at a walkable stop position, keeping the remaining route.
    pub(crate) fn alight(human: &mut HumanEnt, stop_pos: Vec3, resources: &Resources) {
        if !human.location.is_transit() {
            return;
        }
        human.router.cur_step = None;
        Self::restore_walking(human, stop_pos, resources);
    }

    pub(super) fn walk_from_platform(human: &mut HumanEnt, door: Vec3, sidewalk: Vec3) {
        human.router.cur_step = Some(RoutingStep::WalkTo(sidewalk));
        human.it = Itinerary::simple(vec![door, sidewalk]);
    }

    /// Leave transit at a walkable position and plan again from there.
    pub(crate) fn force_detach(human: &mut HumanEnt, pos: Vec3, resources: &Resources) {
        if !human.location.is_transit()
            && !matches!(human.router.cur_step, Some(RoutingStep::WaitAtStop { .. }))
        {
            return;
        }
        human.router.cur_step = None;
        human.router.defer_replan();
        Self::restore_walking(human, pos, resources);
    }

    pub(crate) fn cancel_at_alight(&mut self) {
        on_cancel(self);
        self.target_dest = None;
        self.trip_context.set_employer(None);
        self.defer_replan();
    }

    /// Leaves the vehicle of an aborted trip. A personal car on the road is parked first, beside
    /// its road, so that it does not block the lane once its driver is gone. The trip was aborted
    /// because routing failed, so the car is not driven to a farther spot: it is recovered.
    pub(crate) fn exit_aborted_vehicle(
        human: &mut HumanEnt,
        id: VehicleID,
        vehicles: &HopSlotMap<VehicleID, VehicleEnt>,
        map: &Map,
        resources: &Resources,
    ) {
        let personal = human.router.personal_car == Some(id);
        if let Some(pos) = vehicles.get(id).and_then(on_road).filter(|_| personal) {
            let parking = &mut resources.write::<ParkingManagement>();
            if let Some(mut steps) = park_beside(id, pos, parking, map) {
                human.router.clear_steps(parking);
                steps.reverse();
                human.router.steps = steps;
                return;
            }
        }
        let home = map.get(human.home.house).map(|home| home.door_pos);
        let exit = vehicles
            .get(id)
            .map_or(human.trans.pos, |car| exit_beside(map, car));
        resources
            .read::<ParCommandBuffer<VehicleEnt>>()
            .exec_ent(id, move |sim| {
                // Parking owns this itinerary until the car leaves its driveway or garage.
                if sim.world.vehicles.get(id).is_some_and(|vehicle| {
                    sim.read::<DrivewayTraffic>()
                        .properties
                        .owns_stage(id, vehicle.it.driveway_phase())
                }) {
                    return;
                }
                if let Some(vehicle) = sim.world.vehicles.get_mut(id) {
                    vehicle.it = Itinerary::NONE;
                }
                if personal {
                    recover_car_later(sim, id, home);
                }
            });
        Self::restore_walking(human, exit, resources);
    }

    pub(crate) fn defer_replan(&mut self) {
        self.replan_at_alight = true;
    }

    fn restore_walking(human: &mut HumanEnt, pos: Vec3, resources: &Resources) {
        let recovered =
            crate::transportation::tram_grant::pedestrian_recovery_position(resources, pos);
        let mut grid = resources.write::<TransportGrid>();
        if let Some(collider) = human.collider.take() {
            grid.remove_maintain(collider.0);
        }
        human.collider = recovered.map(|pos| {
            let collider = put_pedestrian_in_transport_grid(&mut grid, pos);
            grid.get_mut(collider.0).unwrap().1.height = pos.z;
            human.trans.pos = pos;
            collider
        });
        human.location = Location::Outside;
        human.it = Itinerary::NONE;
        human.speed.0 = 0.0;
    }

    #[cfg(test)]
    pub(crate) fn set_test_route(&mut self, dest: Destination, steps: Vec<RoutingStep>) {
        self.target_dest = Some(dest);
        self.cur_dest = Some(dest);
        self.steps = steps.into_iter().rev().collect();
        self.cur_step = self.steps.pop();
    }

    pub fn references_stop(&self, stop: StopID) -> bool {
        self.steps
            .iter()
            .chain(self.cur_step())
            .any(|step| match *step {
                RoutingStep::WaitAtStop { stop: id, .. }
                | RoutingStep::RideTransit { alight: id, .. } => id == stop,
                _ => false,
            })
    }

    pub fn use_vehicle(&mut self, v: Option<VehicleID>) {
        self.vehicle = v;
    }

    pub(crate) fn selected_vehicle(&self) -> Option<VehicleID> {
        self.vehicle
    }

    pub(crate) fn clear_steps(&mut self, parking: &mut ParkingManagement) {
        self.transit_walks = None;
        for s in self.steps.drain(..).chain(self.cur_step.take()) {
            if let RoutingStep::Park(_, Some(spot)) = s {
                parking.free(spot);
            }
        }
    }

    pub fn is_returning_home_from_work(&self, employer: CompanyID, home: BuildingID) -> bool {
        self.trip_purpose == TripPurpose::Home
            && self.trip_context.employer() == Some(employer)
            && self.target_dest == Some(Destination::Building(home))
            && self.cur_dest == self.target_dest
            && self.last_error.is_none()
            && self.has_route_step()
    }

    pub(crate) fn commutes_for(&self, employer: CompanyID) -> bool {
        self.target_dest.is_some()
            && self.trip_purpose == TripPurpose::Work
            && self.trip_context.employer() == Some(employer)
    }

    #[cfg(test)]
    pub(crate) fn references_building(&self, building: BuildingID) -> bool {
        self.references_any_building(|id| id == building)
    }

    pub(crate) fn references_any_building(&self, includes: impl Fn(BuildingID) -> bool) -> bool {
        self.target_dest.into_iter().chain(self.cur_dest).any(|dest| {
            matches!(dest, Destination::Building(id) if includes(id))
        }) || self.steps.iter().chain(self.cur_step.iter()).any(|step| {
            matches!(step, RoutingStep::GetInBuilding(id) | RoutingStep::GetOutBuilding(id) if includes(*id))
        })
    }

    /// Whether a planned or current step uses the vehicle.
    pub(crate) fn plans_with(&self, id: VehicleID) -> bool {
        self.step_vehicles().any(|vehicle| vehicle == id)
    }

    pub(crate) fn step_vehicles(&self) -> impl Iterator<Item = VehicleID> + '_ {
        self.steps
            .iter()
            .chain(self.cur_step.iter())
            .filter_map(|step| match *step {
                RoutingStep::DriveTo(vehicle, _)
                | RoutingStep::DriveProperty(vehicle, ..)
                | RoutingStep::ParkProperty(vehicle, ..)
                | RoutingStep::Park(vehicle, _)
                | RoutingStep::Unpark(vehicle)
                | RoutingStep::GetInVehicle(vehicle)
                | RoutingStep::GetOutVehicle(vehicle) => Some(vehicle),
                _ => None,
            })
    }

    pub(crate) fn references_vehicle(&self, id: VehicleID) -> bool {
        self.personal_car == Some(id) || self.vehicle == Some(id) || self.plans_with(id)
    }

    pub(crate) fn forget_vehicle(&mut self, id: VehicleID) -> bool {
        if self.personal_car == Some(id) {
            self.personal_car = None;
        }
        let selected = self.vehicle == Some(id);
        if selected {
            self.vehicle = self.personal_car;
        }
        selected || self.plans_with(id)
    }

    pub(crate) fn reserved_parking(
        &self,
    ) -> impl Iterator<Item = (VehicleID, crate::map::ParkingSpotID)> + '_ {
        self.cur_step
            .iter()
            .chain(&self.steps)
            .filter_map(|step| match step {
                RoutingStep::Park(vehicle, Some(spot)) => Some((*vehicle, spot.id())),
                _ => None,
            })
    }

    pub(crate) fn has_reserved_spot(
        &self,
        mut matches: impl FnMut(crate::map::ParkingSpotID) -> bool,
    ) -> bool {
        self.reserved_parking().any(|(_, spot)| matches(spot))
    }

    pub(crate) fn reserved_spots(&self) -> impl Iterator<Item = crate::map::ParkingSpotID> + '_ {
        self.reserved_parking().map(|(_, spot)| spot)
    }

    pub(crate) fn reserved_spots_match(&self, mut indexed: &[crate::map::ParkingSpotID]) -> bool {
        if let Some(RoutingStep::Park(_, Some(spot))) = &self.cur_step {
            match indexed.split_first() {
                Some((first, rest)) if *first == spot.id() => indexed = rest,
                _ => return false,
            }
        }
        for step in &self.steps {
            if let RoutingStep::Park(_, Some(spot)) = step {
                match indexed.split_first() {
                    Some((first, rest)) if *first == spot.id() => indexed = rest,
                    _ => return false,
                }
            }
        }
        indexed.is_empty()
    }

    pub fn cancel_route(&mut self, parking: &mut ParkingManagement) {
        if matches!(self.cur_step, Some(RoutingStep::RideTransit { .. })) {
            self.defer_replan();
            return;
        }
        on_cancel(self);
        self.clear_steps(parking);
        self.cur_dest = None;
        self.target_dest = None;
        self.trip_context.set_employer(None);
        if !matches!(self.last_error, Some(RouterError::NoWalkingRoute)) {
            self.last_error = None;
        }
        self.replan_at_alight = false;
    }

    /// These fields survive deferred planning and save/load. Keep the
    /// destination and original trip clock while reopening all modes.
    fn retry_walk(&mut self) {
        self.walk_only_pickup = false;
        self.vehicle = self.vehicle.or(self.personal_car);
        self.reset_dest();
    }

    pub fn reset_dest(&mut self) {
        self.cur_dest = None;
    }

    /// Backstop for every refusal of a closed site. Needs neither a map nor parking access:
    /// step and parking-reservation cleanup is left to the router's own pass, which takes
    /// `replan_at_alight` once the human is on foot (a rider or an egress waits for alighting).
    pub(crate) fn refuse_site(&mut self, site: BuildingID) {
        let refused = Some(Destination::Building(site));
        if self.target_dest == refused || self.cur_dest == refused {
            // The trip is over: its purpose, start, mode and origin must not outlive it.
            on_cancel(self);
        }
        // A human already awaiting a replan keeps the refused destination until
        // the replan pass cancels the route: the replan match needs the closed
        // building to release the decision as yielded.
        if !self.replan_at_alight {
            if self.target_dest == refused {
                self.target_dest = None;
            }
            if self.cur_dest == refused {
                self.cur_dest = None;
            }
        }
        self.trip_context.set_employer(None);
        self.last_error = None;
        self.replan_at_alight = true;
    }

    fn refuse_closed_destinations(&mut self, map: &Map) -> bool {
        let closed = [self.target_dest, self.cur_dest].map(|dest| match dest {
            Some(Destination::Building(site)) if !map.is_open_site(site) => Some(site),
            _ => None,
        });
        for site in closed.into_iter().flatten() {
            self.refuse_site(site);
        }
        closed.iter().any(Option::is_some)
    }

    /// Producer entry for destinations. `Err` leaves the router untouched.
    pub(crate) fn go_to_open(
        &mut self,
        map: &Map,
        dest: Destination,
        purpose: TripPurpose,
    ) -> Result<bool, DestinationClosed> {
        if matches!(dest, Destination::Building(site) if !map.is_open_site(site)) {
            return Err(DestinationClosed);
        }
        Ok(self.go_to_for(dest, purpose))
    }

    /// Returns wheter or not the destination was already attained
    pub fn go_to(&mut self, dest: Destination) -> bool {
        self.go_to_for(dest, TripPurpose::Other)
    }

    pub(crate) fn go_to_work(
        &mut self,
        workplace: BuildingID,
        employer: Option<CompanyID>,
    ) -> bool {
        let dest = Destination::Building(workplace);
        if self.target_dest == Some(dest)
            && self.cur_dest == Some(dest)
            && self.trip_start.is_none()
        {
            // Work arrival has already recorded whether this stay includes attendance.
            return !self.has_route_step();
        }
        let arrived = self.go_to_for(dest, TripPurpose::Work);
        self.trip_context.set_employer(employer);
        arrived
    }

    pub(crate) fn record_work_stay(&mut self, employer: CompanyID) {
        self.trip_context.set_employer(Some(employer));
    }

    pub(crate) fn go_home(&mut self, home: BuildingID) -> bool {
        let stay_employer = self.trip_context.employer().filter(|_| {
            self.trip_start.is_none()
                && matches!(self.trip_purpose, TripPurpose::Other | TripPurpose::Work)
        });
        let arrived = self.go_to_for(Destination::Building(home), TripPurpose::Home);
        if stay_employer.is_some() {
            self.trip_context.set_employer(stay_employer);
        }
        arrived
    }

    pub(crate) fn go_to_for(&mut self, dest: Destination, purpose: TripPurpose) -> bool {
        if self.target_dest == Some(dest) {
            if self.trip_purpose != purpose
                && matches!(purpose, TripPurpose::Home | TripPurpose::Work)
            {
                self.trip_purpose = purpose;
                self.trip_context.set_employer(None);
            }
            return self.cur_dest == Some(dest) && self.steps.is_empty() && self.cur_step.is_none();
        }
        if self.cur_dest == Some(dest) {
            self.cur_dest = None;
        }
        self.target_dest = Some(dest);
        self.trip_purpose = purpose;
        self.trip_context.set_employer(None);
        if matches!(self.last_error, Some(RouterError::NoWalkingRoute)) {
            self.last_error = None;
        }
        crate::diagnostics::record_trip_offer(purpose);
        on_start(self);
        false
    }

    pub(crate) fn has_property_arrival(&self, car: VehicleID, site: BuildingID) -> bool {
        self.steps.iter().chain(self.cur_step.iter()).any(
            |step| matches!(step, RoutingStep::ParkProperty(v, b, _) if *v == car && *b == site),
        )
    }

    fn property_steps(
        &self,
        driver: HumanID,
        pedestrian: Vec3,
        destination: Vec3,
        building: Option<BuildingID>,
        allow_shared: bool,
        parking: &mut ParkingManagement,
        map: &Map,
        location: &Location,
        cars: &HopSlotMap<VehicleID, VehicleEnt>,
        properties: &mut BuildingParking,
        pickup_extra: &Cell<usize>,
        budget: &mut PropertyBudget,
    ) -> Option<Vec<RoutingStep>> {
        let car = self
            .personal_car
            .filter(|car| self.vehicle == Some(*car) && !self.walk_only_pickup)?;
        let actor = cars.get(car)?;
        let source = properties.parked_at(car);
        let allow_shared = *budget.selection.allow_shared.get_or_insert(allow_shared);
        let mut steps = Vec::new();
        let pedestrian = if let Location::Building(id) = *location {
            steps.push(RoutingStep::GetOutBuilding(id));
            map.get(id)?.door_pos
        } else {
            pedestrian
        };
        let walk = || {
            let mut steps = Vec::new();
            if let Location::Building(id) = *location {
                steps.push(RoutingStep::GetOutBuilding(id));
            } else if *location == Location::Vehicle(car) {
                steps.push(RoutingStep::GetOutVehicle(car));
            }
            steps.push(RoutingStep::WalkTo(destination));
            steps
        };
        // A search that is only deferred has not given up on driving: its walk is discarded.
        let fallback = |budget: &PropertyBudget| {
            source.filter(|_| allow_shared).map(|_| {
                if budget.deferred.is_none() {
                    crate::diagnostics::record_property_walk();
                }
                walk()
            })
        };
        let retry = matches!(self.last_error, Some(RouterError::PropertyParkingBlocked));
        let from = properties
            .release(car)
            .or_else(|| match &actor.vehicle.state {
                VehicleState::Parked(spot) | VehicleState::RoadToPark(_, _, spot) => {
                    directed_at(map, spot.park_pos(map)?, map.parking_to_drive(spot.id())?)
                }
                _ => {
                    let pos = actor.trans.pos;
                    directed_at(
                        map,
                        pos,
                        map.nearest_lane(pos, crate::map::LaneKind::Driving, Some(32.0))?,
                    )
                }
            });
        let Some(origin) = from else {
            return fallback(budget);
        };

        // A car already standing at the destination's own site has nowhere to be driven to.
        let at_destination = source.is_some()
            && matches!(self.target_dest, Some(Destination::Building(site)) if Some(site) == source);
        let needs_pickup = *location != Location::Vehicle(car);
        let pickup_gate = needs_pickup.then(|| properties.pedestrian_gate(car)).flatten();
        if pickup_gate.is_some_and(|gate| budget.prepare_pickup(map, pedestrian, gate).is_none()) {
            return fallback(budget);
        }

        // A curb uses the ordinary pedestrian planner. Check it once, just
        // before taking a bay, with a separate bounded slice so pickup does
        // not displace parking candidates or spend work on deferred drives.
        let now = budget.now;
        let curb_walk = OnceCell::new();
        let can_pick_up = || {
            if !needs_pickup || pickup_gate.is_some() {
                return true;
            }
            curb_walk.get_or_init(|| {
                let extra = pickup_extra.get();
                let mut work = PROPERTY_WORK_PER_SLICE + extra;
                let result = Itinerary::route_with_work(
                    now, pedestrian, None, ItineraryTarget::Position(actor.trans.pos),
                    map, PathKind::Pedestrian, &mut None, &mut work,
                );
                pickup_extra.set(extra.min(work));
                match result {
                    std::task::Poll::Ready(plan) => plan,
                    std::task::Poll::Pending => None,
                }
            }).is_some()
        };

        // A public site tried ahead of the curb must also be a short walk, not a trip around the
        // block because a road lies between it and the destination.
        let direct_walk = |gate: Vec3, egress: &Itinerary| {
            egress
                .remaining_path(map, gate)
                .is_none_or(|path| is_direct_walk(path, gate, destination))
        };
        let garage = |site,
                      resume_slot: Option<u8>,
                      preferred: bool,
                      properties: &mut BuildingParking,
                      budget: &mut PropertyBudget| {
            if Some(site) == source
                || matches!(self.last_error, Some(RouterError::PropertyParkingUnavailable(id)) if id == site)
            {
                return None;
            }
            let free = properties.surface_free_slots(site);
            let mut select = |candidate, stall| {
                budget.check(candidate)?;
                let (slot, target, gate) = properties.arrival_target(site, car, stall)?;
                let (drive, egress) =
                    budget.candidate_route(map, origin, target, candidate, gate, destination)?;
                let egress = egress.into_itinerary(map)?;
                if preferred && !direct_walk(gate, &egress) {
                    return None;
                }
                can_pick_up().then_some(())?;
                properties.hold(site, slot, driver, car).then_some((
                    drive,
                    RoutingStep::ParkProperty(car, site, Tick(0)),
                    RoutingStep::WalkProperty(destination, Box::new(egress)),
                ))
            };
            if let Some(free) = free {
                free.into_iter()
                    .filter(|&slot| slot >= resume_slot.unwrap_or(0))
                    .find_map(|slot| select(ParkingCandidate::SurfaceStall(site, slot), Some(slot)))
            } else {
                select(ParkingCandidate::Facility(site), None)
            }
        };
        let bay = |spot, parking: &mut ParkingManagement, budget: &mut PropertyBudget| {
            let candidate = ParkingCandidate::Bay(spot);
            budget.check_curb(parking, spot)?;
            let target = directed_at(
                map,
                map.parking_to_drive_pos(spot)?,
                map.parking_to_drive(spot)?,
            )?;
            let park = map.parking.get(spot)?.trans;
            let gate = park.pos + park.dir.cross(Vec3::Z) * 2.0;
            let (drive, egress) =
                budget.candidate_route(map, origin, target, candidate, gate, destination)?;
            let egress = egress.into_itinerary(map)?;
            can_pick_up().then_some(())?;
            Some((
                drive,
                RoutingStep::Park(car, Some(parking.reserve_exact(spot)?)),
                RoutingStep::WalkProperty(destination, Box::new(egress)),
            ))
        };
        let preferred_site = allow_shared
            .then(|| properties.preferred_public_parking(destination))
            .flatten();
        let mut selected = match budget.previous_candidate() {
            Some(ParkingCandidate::Facility(site))
                if Some(site) == building || properties.is_public_parking(site) =>
            {
                garage(site, None, Some(site) == preferred_site, properties, budget)
            }
            Some(ParkingCandidate::SurfaceStall(site, slot))
                if properties.is_public_parking(site) =>
            {
                garage(
                    site,
                    Some(slot),
                    Some(site) == preferred_site,
                    properties,
                    budget,
                )
            }
            Some(ParkingCandidate::Bay(spot)) if allow_shared => bay(spot, parking, budget),
            _ => None,
        };
        budget.previous = None;
        loop {
            while selected.is_none() && budget.deferred.is_none() && !budget.exhausted {
                if budget.work == 0 {
                    budget.defer(ParkingSearchStage::Selection);
                    break;
                }
                match budget.selection.source {
                    ParkingSource::Property => {
                        budget.selection.source = if allow_shared {
                            ParkingSource::DiscoverCurb
                        } else {
                            ParkingSource::DiscoverGarages
                        };
                        selected = building
                            .filter(|_| !retry)
                            .and_then(|site| garage(site, None, false, properties, budget));
                        if selected.is_none() && allow_shared && !retry && budget.deferred.is_none() {
                            selected = preferred_site
                                .filter(|&site| Some(site) != building)
                                .and_then(|site| garage(site, None, true, properties, budget));
                        }
                    }
                    ParkingSource::DiscoverCurb => {
                        // The bounded curb scan uses up to 192 projection and 48
                        // bay units. Keep its ranking whole when another slice exists.
                        if budget.work < 240 && budget.work_left > budget.slice {
                            budget.defer(ParkingSearchStage::Selection);
                            break;
                        }
                        let (curb, street) =
                            parking.property_curb_candidates(map, destination, &mut budget.work);
                        budget.selection.nearby = curb
                            .into_iter()
                            .take(3)
                            .map(ParkingCandidate::Bay)
                            .collect();
                        budget.selection.nearby.reverse();
                        budget.selection.street = street;
                        budget.selection.street.reverse();
                        budget.selection.source = ParkingSource::Curb;
                    }
                    ParkingSource::Curb | ParkingSource::Garages => {
                        match budget.selection.nearby.pop() {
                            Some(ParkingCandidate::Bay(spot)) => selected = bay(spot, parking, budget),
                            Some(ParkingCandidate::Facility(site)) => {
                                if properties.is_public_parking(site) {
                                    selected = garage(site, None, false, properties, budget);
                                }
                            }
                            Some(ParkingCandidate::SurfaceStall(..)) => {
                                unreachable!("only facilities are queued")
                            }
                            None => {
                                budget.selection.source =
                                    if matches!(budget.selection.source, ParkingSource::Curb) {
                                        ParkingSource::DiscoverGarages
                                    } else {
                                        ParkingSource::Street
                                    };
                            }
                        }
                    }
                    ParkingSource::DiscoverGarages => {
                        let limit = if allow_shared { 16 } else { 64 };
                        budget.selection.nearby = properties
                            .nearby_public_parking(destination, limit)
                            .into_iter()
                            .filter(|&site| Some(site) != building)
                            .take(3)
                            .map(ParkingCandidate::Facility)
                            .collect();
                        budget.selection.nearby.reverse();
                        budget.selection.source = ParkingSource::Garages;
                    }
                    ParkingSource::Street => {
                        if let Some(spot) = budget.selection.street.pop() {
                            selected = bay(spot, parking, budget);
                        } else {
                            budget.selection.source = ParkingSource::Done;
                        }
                    }
                    ParkingSource::Done => break,
                    ParkingSource::RescueNear | ParkingSource::RescueFar => {
                        let near = matches!(budget.selection.source, ParkingSource::RescueNear);
                        let (radius, cap) = if near {
                            (NEAR_PARKING_RADIUS, RESCUE_NEAR_LANES)
                        } else {
                            (PERSONAL_CAR_ACCESS_RADIUS, RESCUE_FAR_LANES)
                        };
                        // Keep the lookup whole when another slice exists.
                        if budget.work < cap && budget.work_left > budget.slice {
                            budget.defer(ParkingSearchStage::Selection);
                            break;
                        }
                        let mut lanes = cap.min(budget.work);
                        let allowed = lanes;
                        let found =
                            parking.peek_near_radius(destination, map, radius, &mut lanes, |spot| {
                                budget.checked.contains(&ParkingCandidate::Bay(spot))
                            });
                        budget.work -= allowed - lanes;
                        match found {
                            Some(spot) => {
                                selected = bay(spot, parking, budget);
                                let candidate = ParkingCandidate::Bay(spot);
                                if selected.is_none() && !budget.checked.contains(&candidate) {
                                    // Never offer the same bay twice.
                                    budget.checked.push(candidate);
                                }
                            }
                            None if near => budget.selection.source = ParkingSource::RescueFar,
                            None => budget.exhausted = true,
                        }
                    }
                }
            }
            // The search ran dry. The curb nearest the destination, as the plain route would pick
            // it, is tried before the owner walks. It is a search stage like the others, so it
            // shares their work per tick.
            if selected.is_none()
                && allow_shared
                && !at_destination
                && budget.deferred.is_none()
                && !budget.rescuing()
            {
                budget.start_rescue();
                continue;
            }
            break;
        }
        let Some((plan, park, egress)) = selected else {
            return fallback(budget);
        };
        if needs_pickup {
            let plan = if pickup_gate.is_some() {
                budget.pickup.take().and_then(|plan| plan.into_itinerary(map))
            } else {
                curb_walk.into_inner().flatten()
            };
            let Some(plan) = plan else {
                match park {
                    RoutingStep::Park(_, Some(reservation)) => parking.free(reservation),
                    RoutingStep::ParkProperty(..) => properties.release_arrival(car),
                    _ => unreachable!(),
                }
                return fallback(budget);
            };
            let point = pickup_gate.unwrap_or(actor.trans.pos);
            steps.push(RoutingStep::WalkProperty(point, Box::new(plan)));
            steps.push(RoutingStep::GetInVehicle(car));
        }
        if source.is_none()
            && matches!(
                actor.vehicle.state,
                VehicleState::Parked(_) | VehicleState::RoadToPark(..) | VehicleState::ParkedOffRoad
            )
        {
            steps.push(RoutingStep::Unpark(car));
        }
        steps.push(RoutingStep::DriveProperty(
            car,
            Some(Box::new(plan)),
            Tick(0),
        ));
        steps.push(park);
        steps.push(RoutingStep::GetOutVehicle(car));
        steps.push(egress);
        if budget.rescuing() {
            crate::diagnostics::record_property_curb_rescue();
        }
        Some(steps)
    }

    /// The building a truck is on its way to.
    fn freight_stop(
        &self,
        vehicle: VehicleID,
        cars: &HopSlotMap<VehicleID, VehicleEnt>,
    ) -> Option<BuildingID> {
        match self.target_dest {
            Some(Destination::Building(site))
                if cars
                    .get(vehicle)
                    .is_some_and(|car| matches!(car.vehicle.kind, VehicleKind::Truck)) =>
            {
                Some(site)
            }
            _ => None,
        }
    }

    fn steps_to(
        &mut self,
        obj: Vec3,
        start: Vec3,
        parking: &mut ParkingManagement,
        map: &Map,
        loc: &Location,
        cars: &HopSlotMap<VehicleID, VehicleEnt>,
        work: Option<&crate::souls::desire::Work>,
    ) -> Result<Vec<RoutingStep>, RouterError> {
        let mut steps = vec![];
        let planned = self.push_steps_to(&mut steps, obj, start, parking, map, loc, cars, work);
        match planned {
            Ok(()) => Ok(steps),
            Err(error) => {
                for step in steps {
                    if let RoutingStep::Park(_, Some(spot)) = step {
                        parking.free(spot);
                    }
                }
                Err(error)
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn push_steps_to(
        &mut self,
        steps: &mut Vec<RoutingStep>,
        obj: Vec3,
        start: Vec3,
        parking: &mut ParkingManagement,
        map: &Map,
        loc: &Location,
        cars: &HopSlotMap<VehicleID, VehicleEnt>,
        work: Option<&crate::souls::desire::Work>,
    ) -> Result<(), RouterError> {
        if let Location::Building(cur_build) = loc {
            steps.push(RoutingStep::GetOutBuilding(*cur_build));
        }

        let vehicle = if self.walk_only_pickup {
            None
        } else {
            self.vehicle
        };
        if let Location::Vehicle(current) = *loc {
            if vehicle != Some(current) {
                // Park a personal car before leaving it, so it does not block the lane.
                let park = cars
                    .get(current)
                    .and_then(on_road)
                    .filter(|_| self.personal_car == Some(current))
                    .and_then(|pos| park_where_it_stands(current, pos, parking, map));
                match park {
                    Some(park) => steps.extend(park),
                    None => steps.push(RoutingStep::GetOutVehicle(current)),
                }
            }
        }

        if let Some(car) = vehicle {
            let spot_resa = if self.personal_car == Some(car) {
                parking
                    .reserve_near_radius(obj, map, NEAR_PARKING_RADIUS)
                    .or_else(|_| parking.reserve_near_radius(obj, map, PERSONAL_CAR_ACCESS_RADIUS))
            } else if let Some(site) = self.freight_stop(car, cars) {
                // A freight truck calling at a building uses one of the bays
                // kept for it before it competes for the curb.
                use super::FreightParking;
                let purpose = if self.trip_purpose != TripPurpose::FreightReturn {
                    FreightParking::Visitor
                } else if work.is_some_and(|work| matches!(work.kind,
                    crate::souls::desire::WorkKind::Driver { truck, load: Some(_), .. } if truck == car))
                {
                    FreightParking::PriorityReturn
                } else {
                    FreightParking::EmptyReturn
                };
                let from = cars[car].trans.pos;
                parking.reserve_freight_curb(map, site, obj, Some(from), purpose)
            } else {
                parking.reserve_near(obj, map)
            }
            .map_err(RouterError::ReservingParkingSpot)?;
            if cars
                .get(car)
                .is_some_and(|actor| matches!(actor.vehicle.kind, VehicleKind::Truck))
            {
                parking.track_truck_reservation(&spot_resa);
            }
            let parking_pos = match spot_resa.park_pos(map) {
                Some(x) => x,
                None => {
                    parking.free(spot_resa);
                    return Err(RouterError::TranslatingParkingSpotToDrivePos);
                }
            };

            let aboard = *loc == Location::Vehicle(car);
            if let Some(actor) = cars.get(car).filter(|actor| {
                self.personal_car == Some(car)
                    && (!aboard
                        || actor.vehicle.state.is_parked()
                        || matches!(actor.vehicle.state, VehicleState::RoadToPark(..)))
            }) {
                let can_board = aboard || walk_exists(map, start, actor.trans.pos);
                let can_arrive = can_board
                    && can_drive(map, actor.trans.pos, parking_pos)
                    && spot_resa
                        .get(&map.parking)
                        .is_some_and(|spot| walk_exists(map, curb_exit(spot.trans), obj));
                if !can_arrive {
                    parking.free(spot_resa);
                    if !aboard && !walk_exists(map, start, obj) {
                        return Err(RouterError::NoWalkingRoute);
                    }
                    if aboard {
                        steps.push(RoutingStep::GetOutVehicle(car));
                    }
                    steps.push(RoutingStep::WalkTo(obj));
                    return Ok(());
                }
            }

            if !aboard {
                if let Some(pos) = cars.get(car).map(|x| x.trans.pos) {
                    steps.push(RoutingStep::WalkTo(pos));
                    steps.push(RoutingStep::GetInVehicle(car));
                    steps.push(RoutingStep::Unpark(car));
                } else {
                    parking.free(spot_resa);
                    self.vehicle = None;
                    return Err(RouterError::LocatingVehicle);
                }
            } else if cars.get(car).is_some_and(|v| {
                matches!(
                    v.vehicle.state,
                    VehicleState::Parked(_) | VehicleState::RoadToPark(..)
                )
            }) {
                // Replanned while parking or before getting out: leave the spot first.
                steps.push(RoutingStep::Unpark(car));
            } else if let Some(pos) = cars
                .get(car)
                .filter(|v| {
                    matches!(
                        v.vehicle.state,
                        VehicleState::Driving | VehicleState::Panicking(_)
                    )
                })
                .map(|v| v.trans.pos)
                .filter(|&pos| self.personal_car == Some(car) && !can_drive(map, pos, parking_pos))
            {
                // Park where the car stands instead of waiting on the road for a route.
                parking.free(spot_resa);
                let park = park_where_it_stands(car, pos, parking, map).ok_or(
                    RouterError::ReservingParkingSpot(ParkingReserveError::NoSpotFoundAfterSearch),
                )?;
                steps.extend(park);
                steps.push(RoutingStep::WalkTo(obj));
                return Ok(());
            }

            steps.push(RoutingStep::DriveTo(car, parking_pos));
            steps.push(RoutingStep::Park(car, Some(spot_resa)));
            steps.push(RoutingStep::GetOutVehicle(car));
        }

        steps.push(RoutingStep::WalkTo(obj));
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map::LaneKind;
    use crate::map_dynamic::{BusRun, TransitLine, TransitStop};
    use crate::souls::desire::Work;
    use crate::souls::household::BasketId;
    use crate::souls::human::spawn_human;
    use crate::tests::TestCtx;
    use crate::transportation::{spawn_driving_vehicle, VehicleKind};
    use crate::world_command::WorldCommand;
    use common::saveload::{Bincode, Encoder};
    use geom::{vec2, vec3, Color};

    #[test]
    fn a_walk_around_a_road_is_not_direct() {
        // A lane runs from x = 0 to x = 300 along the street; the gate is at x = 150 and the
        // destination 40 m across the street.
        let gate = vec3(150.0, 108.0, 0.0);
        let destination = vec3(150.0, 68.0, 0.0);
        let around = vec![
            vec3(0.0, 108.0, 0.0),
            vec3(300.0, 108.0, 0.0),
            vec3(300.0, 68.0, 0.0),
            vec3(150.0, 68.0, 0.0),
        ];
        assert!(!super::is_direct_walk(around, gate, destination));
        let straight = vec![
            vec3(0.0, 108.0, 0.0),
            vec3(150.0, 108.0, 0.0),
            vec3(150.0, 68.0, 0.0),
        ];
        assert!(super::is_direct_walk(straight, gate, destination));
        let short_hop = vec![
            gate,
            vec3(170.0, 108.0, 0.0),
            vec3(170.0, 68.0, 0.0),
            destination,
        ];
        assert!(super::is_direct_walk(short_hop, gate, destination));
    }
    use prototypes::{ItemID, Money};

    #[test]
    fn pathpark_fix_candidate_boundary_preserves_lifetime_budget() {
        let (ctx, roads, _) = crate::tests::pathpark_lifecycle::road_chain(1);
        let map = ctx.g.map();
        let sidewalk = map.roads()[roads[0]]
            .lanes_iter()
            .find(|&(_, kind)| kind == LaneKind::Walking)
            .unwrap()
            .0;
        let door = map.lanes()[sidewalk].points.middle();
        let unreachable = door + Vec3::Y * 1_000.0;
        let lane = map.roads()[roads[0]]
            .lanes_iter()
            .find(|&(_, kind)| kind == LaneKind::Driving)
            .unwrap()
            .0;
        let from = DirectedEndpoint {
            lane,
            offset_cm: 100,
        };
        let to = DirectedEndpoint {
            lane,
            offset_cm: 200,
        };
        let target = Destination::Outside(door);
        let first = ParkingCandidate::Facility(BuildingID::default());
        let second = ParkingCandidate::Bay(ParkingSpotID::default());
        let mut budget = PropertyBudget::new(Tick(20), None);
        let mut work = PROPERTY_WORK_PER_SLICE;
        assert!(matches!(
            ParkingWalkSearch::new(&map, door, unreachable).advance(&map, &mut work),
            WalkResult::Unavailable
        ));
        budget.slice = PROPERTY_WORK_PER_SLICE - work + 1;
        budget.work = budget.slice;
        budget.check(first).unwrap();
        assert!(budget
            .candidate_route(&map, from, to, first, door, unreachable)
            .is_none());
        assert_eq!(budget.work, 0);
        assert!(budget.check(second).is_none());
        let pending = budget
            .suspend(target, Some(VehicleID::default()))
            .expect("the next candidate must survive the slice boundary");
        let mut pending: PendingPropertySearch =
            Bincode::decode(&Bincode::encode(&pending).unwrap()).unwrap();
        assert!(pending.validate(&map));
        assert_eq!(pending.expires, Tick(84));
        let mut resumed = PropertyBudget::new(Tick(21), Some(pending));
        assert!(resumed.check(first).is_none());
        resumed.check(second).unwrap();
        assert!(resumed
            .candidate_route(&map, from, to, second, door, door)
            .is_some());
    }

    #[test]
    fn pathpark_fix_moving_pickup_resumes_across_itinerary_phase() {
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(100., 100., 0.), vec3(350., 100., 0.)]);
        let house = ctx.build_house_near(vec2(220., 120.));
        let id = spawn_human(&mut ctx.g, house).unwrap();
        let (start, gate, full_cost) = {
            let map = ctx.g.map();
            let points = &map
                .lanes()
                .values()
                .find(|lane| lane.kind == LaneKind::Walking)
                .unwrap()
                .points;
            let start = points.middle();
            let gate = start + Vec3::X;
            let mut budget = PropertyBudget::new(Tick(20), None);
            budget.prepare_pickup(&map, start, gate).unwrap();
            (start, gate, PROPERTY_WORK_PER_SLICE - budget.work)
        };

        let mut first = PropertyBudget::new(Tick(20), None);
        // Yield while assembling the pickup, after both ends are known.
        first.slice = full_cost - 1;
        first.work = first.slice;
        assert!(first.prepare_pickup(&ctx.g.map(), start, gate).is_none());
        assert_eq!(first.work, 0);
        let pending = first
            .suspend(Destination::Outside(gate), Some(VehicleID::default()))
            .unwrap();
        let (world, resources) = ctx.g.world_res();
        world.edit_human(id, |human| {
            human.location = Location::Outside;
            human.trans.pos = start;
            human.trans.dir = Vec3::X;
            human.speed.0 = 1.0;
            human.it = Itinerary::simple(vec![start + Vec3::X * 30.0]);
            let mut traffic = resources.write::<DrivewayTraffic>();
            suspend_property_route(id, human, &mut traffic.properties, pending);
        });
        crate::map_dynamic::itinerary_update(world, resources);
        let position = world.humans[id].trans.pos;
        assert_eq!(position, start, "the old itinerary moved the pickup origin");

        let pending = ctx
            .g
            .write::<DrivewayTraffic>()
            .properties
            .take_search(id)
            .unwrap();
        let mut resumed = PropertyBudget::new(Tick(21), Some(pending));
        let before = resumed.work;
        assert!(resumed
            .prepare_pickup(&ctx.g.map(), position, gate)
            .is_some());
        assert_eq!(
            before - resumed.work,
            1,
            "the second slice must reuse the paid pickup work"
        );
    }

    #[test]
    fn pathpark_fix_legacy_directed_cursor_migration() {
        use std::collections::BTreeMap;
        let (ctx, roads, _) = crate::tests::pathpark_lifecycle::road_chain(1);
        let map = ctx.g.map();
        let lane = map.roads()[roads[0]]
            .lanes_iter()
            .find(|&(_, kind)| kind == LaneKind::Driving)
            .unwrap()
            .0;
        let from = DirectedEndpoint {
            lane,
            offset_cm: 100,
        };
        let to = DirectedEndpoint {
            lane,
            offset_cm: 200,
        };
        let mut drive = DirectedSearch::new(from, to);
        assert!(matches!(
            drive.advance(&map, &mut 1),
            DirectedSearchResult::Deferred
        ));
        let driver = HumanID::default();
        let car = VehicleID::default();
        let candidate = ParkingCandidate::Bay(ParkingSpotID::default());
        let target = Destination::Outside(Vec3::X);
        // Binary layout of the untagged Wave 2 extension.
        let legacy = Bincode::encode(&(
            BuildingParking::default(),
            (
                Some(car),
                BTreeMap::from([(
                    driver,
                    (
                        target,
                        car,
                        Tick(84),
                        73usize,
                        vec![candidate],
                        candidate,
                        drive,
                    ),
                )]),
            ),
        ))
        .unwrap();
        let mut parking = BuildingParking::load(&legacy).unwrap();
        let mut pending = parking.take_search(driver).unwrap();
        assert!(pending.validate(&map));
        assert_eq!(pending.expires, Tick(84));
        assert_eq!(pending.work_left, 73);
        let ParkingSearchStage::Drive(_, mut drive, None) = pending.stage else {
            panic!("the migration must retain directed progress");
        };
        let mut work = 73;
        assert!(matches!(
            drive.advance(&map, &mut work),
            DirectedSearchResult::Feasible(_)
        ));
        let mut fresh_work = 73;
        let _ = DirectedSearch::new(from, to).advance(&map, &mut fresh_work);
        assert!(
            work > fresh_work,
            "the migrated search must use its existing progress"
        );
    }

    #[test]
    fn pathpark_directed_parking_search_resumes_saved_work_and_expires() {
        let ctx = TestCtx::new();
        ctx.build_roads(&[vec3(100., 100., 0.), vec3(400., 100., 0.)]);
        let map = ctx.g.map();
        let lane = map
            .lanes()
            .values()
            .find(|lane| lane.kind == LaneKind::Driving && lane.points.length() >= 100.0)
            .expect("test road has a driving lane at least 100 m long")
            .id;
        let from = DirectedEndpoint {
            lane,
            offset_cm: 1_000,
        };
        let to = DirectedEndpoint {
            lane,
            offset_cm: 10_000,
        };
        let candidate = ParkingCandidate::Facility(BuildingID::default());
        let target = Destination::Outside(to.transform(&map).unwrap().pos);
        let car = VehicleID::default();
        let gate = map
            .lanes()
            .values()
            .find(|lane| lane.kind == LaneKind::Walking)
            .unwrap()
            .points
            .middle();
        let door = gate + Vec3::X;
        let mut budget = PropertyBudget::new(Tick(20), None);
        budget.prepare_pickup(&map, door, gate).unwrap();
        let mut walk_work = PROPERTY_WORK_PER_SLICE;
        assert!(matches!(
            ParkingWalkSearch::new(&map, gate, door).advance(&map, &mut walk_work),
            WalkResult::Ready(_)
        ));
        budget.slice = PROPERTY_WORK_PER_SLICE - walk_work + 2;
        budget.work = budget.slice;
        budget.work_left = PROPERTY_WORK_PER_SLICE + budget.slice;
        budget.check(candidate).unwrap();
        assert!(budget.candidate_route(&map, from, to, candidate, gate, door).is_none());
        let pending = budget.suspend(target, Some(car)).unwrap();
        let driver = HumanID::default();
        ctx.g
            .write::<DrivewayTraffic>()
            .properties
            .suspend_search(driver, pending);
        let bytes = Bincode::encode(&ctx.g).unwrap();
        let reload: crate::Simulation = Bincode::decode(&bytes).unwrap();
        let restored_map = reload.map();
        assert_eq!(
            restored_map.directed_route_revision(),
            map.directed_route_revision()
        );
        let load_search = || {
            let reload: crate::Simulation = Bincode::decode(&bytes).unwrap();
            let pending = reload
                .write::<DrivewayTraffic>()
                .properties
                .take_search(driver)
                .unwrap();
            pending
        };
        let mut pending = load_search();
        assert!(pending.validate(&restored_map));
        assert_eq!(pending.work_left, PROPERTY_WORK_PER_SLICE);

        let ParkingSearchStage::Drive(_, mut drive, Some(_)) = load_search().stage else {
            panic!("the directed cursor must carry the completed egress");
        };
        let mut drive_work = PROPERTY_WORK_PER_SLICE;
        assert!(matches!(
            drive.advance(&restored_map, &mut drive_work),
            DirectedSearchResult::Feasible(_)
        ));
        let mut resumed = PropertyBudget::new(Tick(21), Some(pending));
        resumed.prepare_pickup(&restored_map, door, gate).unwrap();
        resumed.check(candidate).unwrap();
        assert!(resumed
            .candidate_route(&restored_map, from, to, candidate, gate, door)
            .is_some());
        assert_eq!(resumed.work, drive_work, "only directed work can be charged after reload");
        assert_eq!(resumed.checked.len(), 1);

        let mut expired = PropertyBudget::new(Tick(84), Some(load_search()));
        assert!(expired.check(candidate).is_none());
        assert!(matches!(
            expired.error(),
            Some(RouterError::PropertyParkingBudgetExhausted)
        ));
    }

    #[test]
    fn homebound_groceries_arrive_on_foot_after_parking_search_expires() {
        use crate::map::{Density, Lot, ZoneCell, ZoneKind};
        use crate::souls::household::HOMEBOUND_TRAVEL_LIMIT;
        use crate::souls::human::HumanDecisionKind;

        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(75.0, 100.0, 0.0), vec3(450.0, 100.0, 0.0)]);
        let trip_origin = ctx.build_house_near(vec2(180.0, 135.0));
        let lot = {
            let map = ctx.g.map();
            map.lots()
                .values()
                .filter(|lot| !Lot::footprint_obstructed(&map, lot.shape, false))
                .min_by_key(|lot| lot.shape.center().distance2(vec2(280.0, 135.0)) as i32)
                .unwrap()
                .id
        };
        let home = ctx
            .g
            .place_zoned_growable(
                lot,
                ZoneCell {
                    kind: ZoneKind::Residential,
                    density: Density::Low,
                },
            )
            .unwrap()
            .building;
        let human = spawn_human(&mut ctx.g, home).unwrap();
        let car = ctx.g.world.humans[human].router.personal_car.unwrap();
        assert_eq!(ctx.g.building_parking(home).unwrap().occupied, 1);

        let target = Destination::Building(home);
        let groceries = ItemID::new("groceries");
        let now = elapsed_ticks(ctx.g.world_res().1);
        ctx.g.world.edit_human(human, |h| {
            h.location = Location::Building(trip_origin);
            h.household.carried.insert(groceries, 3);
            h.household.homebound_until = Some(now.0 + HOMEBOUND_TRAVEL_LIMIT);
            h.decision.kind = HumanDecisionKind::DepositAtHome;
            h.decision.wait = 1;
            h.router.go_to_for(target, TripPurpose::Home);
        });
        {
            let mut infos = ctx.g.write::<BuildingInfos>();
            infos.get_out(home, SoulID::Human(human));
            infos.get_in(trip_origin, SoulID::Human(human));
        }
        ctx.g.write::<DrivewayTraffic>().properties.suspend_search(
            human,
            PendingPropertySearch {
                target,
                car,
                expires: now,
                work_left: 1,
                checked: Vec::new(),
                pickup: None,
                selection: ParkingSelection::default(),
                stage: ParkingSearchStage::Selection,
            },
        );

        ctx.tick_fast();
        let h = &ctx.g.world.humans[human];
        assert_eq!(h.router.cur_dest, Some(target));
        assert!(
            h.router.last_error.is_none(),
            "the walking fallback was marked as failed: {:?}",
            h.router.last_error
        );
        assert!((0..8_000).any(|_| {
            ctx.tick_fast();
            let h = &ctx.g.world.humans[human];
            h.location == Location::Building(home)
                && h.household.on_hand.get(&groceries) == Some(&3)
        }));
        assert_eq!(ctx.g.building_parking(home).unwrap().occupied, 1);
    }

    #[test]
    fn vehicle_destination_mid_commute_origin_survives_save() {
        let (mut ctx, human, car, workplace) = traffic1_stranded_driver();
        let origin = Destination::Outside(vec3(85.0, 100.0, 0.0));
        ctx.g.world.edit_human(human, |citizen| {
            citizen.location = Location::Vehicle(car);
            citizen.router.trip_start = Some(Tick(5));
            citizen.router.trip_context = TripContext::Travelling {
                origin,
                employer: None,
            };
            citizen.router.target_dest = Some(Destination::Outside(workplace));
            citizen.router.trip_purpose = TripPurpose::Work;
        });

        let bytes = Bincode::encode(&ctx.g).unwrap();
        let saved: crate::SimulationDeser = Bincode::decode(&bytes).unwrap();
        assert!(!saved.res.contains_key("trip_origins"));
        let restored = saved.into_sim().unwrap();
        let citizen = restored.get(human).unwrap();
        assert_eq!(citizen.location, Location::Vehicle(car));
        assert_eq!(
            citizen.router.target_dest,
            Some(Destination::Outside(workplace))
        );
        assert_eq!(citizen.router.trip_origin(), Some(origin));
    }

    #[test]
    fn freight4_a_trip_is_parked_and_walking_only_once_the_vehicle_has_parked() {
        let car = VehicleID::default();
        let door = Destination::Outside(vec3(10.0, 10.0, 0.0));
        let walk = || RoutingStep::WalkTo(vec3(10.0, 10.0, 0.0));
        let mut router = Router::new(None);
        // The walk to the truck comes first, then the drive.
        router.set_test_route(
            door,
            vec![
                walk(),
                RoutingStep::GetInVehicle(car),
                RoutingStep::Unpark(car),
                RoutingStep::DriveTo(car, vec3(10.0, 10.0, 0.0)),
                RoutingStep::Park(car, None),
                RoutingStep::GetOutVehicle(car),
                walk(),
            ],
        );
        assert!(!router.parked_and_walking());
        // Walking to the door after parking, with nothing but the door left.
        router.set_test_route(
            door,
            vec![walk(), RoutingStep::GetInBuilding(BuildingID::default())],
        );
        assert!(router.parked_and_walking());
        router.set_test_route(door, vec![RoutingStep::GetOutVehicle(car), walk()]);
        assert!(!router.parked_and_walking());
    }

    #[test]
    fn e1_fix_replacing_a_pending_destination_resets_trip_purpose() {
        let mut router = Router::new(None);
        let first = Destination::Outside(vec3(10.0, 10.0, 0.0));
        let second = Destination::Outside(vec3(20.0, 20.0, 0.0));
        router.set_test_route(first, vec![RoutingStep::WalkTo(vec3(10.0, 10.0, 0.0))]);
        router.go_to_for(second, TripPurpose::Shopping);
        router.trip_start = Some(Tick(15));
        router.go_to(first);
        assert_eq!(router.target_dest, Some(first));
        assert_eq!(router.trip_purpose, TripPurpose::Other);
        assert!(router.trip_start.is_none());
        assert!(router.cur_dest.is_none());
    }

    struct RouteFixture {
        ctx: TestCtx,
        human: HumanID,
        line: LineID,
        stops: [StopID; 2],
        origin: Vec3,
        destination: Vec3,
    }

    impl RouteFixture {
        fn new(distance: f32) -> Self {
            let ctx = TestCtx::new();
            ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(900.0, 100.0, 0.0)]);
            Self::serving(ctx, |_, origin| origin + Vec3::X * distance)
        }

        /// A two-stop line from the sidewalk at (200, 100) to `destination(origin)`.
        fn serving(mut ctx: TestCtx, destination: impl FnOnce(&TestCtx, Vec3) -> Vec3) -> Self {
            let house = ctx.build_house_near(vec2(200.0, 100.0));
            let human = spawn_human(&mut ctx.g, house).unwrap();
            let origin = Self::sidewalk_at(&ctx, vec3(200.0, 100.0, 0.0));
            let destination = destination(&ctx, origin);
            let berths = [origin, destination].map(|pos| {
                let map = ctx.g.map();
                map.get(map.nearest_lane(pos, LaneKind::Driving, None).unwrap())
                    .unwrap()
                    .points
                    .project_segment_dir(pos)
            });
            let (line, stops) = {
                let mut transit = ctx.g.write::<Transit>();
                let stops = [(origin, berths[0]), (destination, berths[1])].map(
                    |(walk_pos, (berth, _, dir))| {
                        transit.stops.insert_with_key(|id| TransitStop {
                            id,
                            pos: berth,
                            dir: dir.xy(),
                            walk_pos,
                            berth,
                        })
                    },
                );
                let line = transit.lines.insert_with_key(|id| TransitLine {
                    id,
                    stops: stops.to_vec(),
                    target_vehicles: 1,
                    fare: Money::ZERO,
                    color: Color::WHITE,
                    suspended: false,
                });
                (line, stops)
            };
            let (berth, _, dir) = berths[0];
            let bus =
                spawn_driving_vehicle(&mut ctx.g, VehicleKind::Bus, Transform { pos: berth, dir })
                    .unwrap();
            ctx.g.write::<Transit>().runs.insert(
                bus,
                BusRun {
                    line,
                    next_stop_idx: 1,
                    dwell_until: None,
                    leg_started: Tick(0),
                    failures: 0,
                },
            );

            let traveler = &mut ctx.g.world.humans[human];
            traveler.location = Location::Outside;
            traveler.trans.pos = origin;
            traveler.router = Router::new(None);
            traveler.pedestrian.walking_speed = 1.2;
            Self {
                ctx,
                human,
                line,
                stops,
                origin,
                destination,
            }
        }

        fn sidewalk_at(ctx: &TestCtx, pos: Vec3) -> Vec3 {
            let map = ctx.g.map();
            map.get(map.nearest_lane(pos, LaneKind::Walking, None).unwrap())
                .unwrap()
                .points
                .project(pos)
        }

        fn assign_car(&mut self, position: Vec3) -> VehicleID {
            let car =
                spawn_driving_vehicle(&mut self.ctx.g, VehicleKind::Car, Transform::new(position))
                    .unwrap();
            self.ctx.g.world.humans[self.human].router = Router::new(Some(car));
            car
        }

        // Analytical cost and fallback cases use a fixed service interval.
        fn plan(&mut self, headway: u64) -> &[RoutingStep] {
            let (world, resources) = self.ctx.g.world_res();
            world.humans[self.human]
                .router
                .go_to(Destination::Outside(self.destination));
            routing_changed(world, resources, |_, line| {
                (line == self.line).then_some(headway)
            });
            &world.humans[self.human].router.steps
        }

        fn assert_ride(&mut self, headway: u64) {
            let [board, alight] = self.stops;
            let line = self.line;
            let origin = self.origin;
            let destination = self.destination;
            assert!(matches!(
                self.plan(headway),
                [RoutingStep::WalkTo(end), RoutingStep::RideTransit { line: ride, alight: off },
                    RoutingStep::WaitAtStop { stop: on, line: wait, since }, RoutingStep::WalkTo(start)]
                    if *end == destination && *start == origin
                        && *ride == line && *wait == line && *on == board && *off == alight
                        && *since == WAIT_NOT_STARTED
            ));
        }
    }

    #[test]
    fn bays2_a_freight_bay_costs_no_property_parking_budget() {
        let f = RouteFixture::new(500.0);
        let building = f.ctx.g.world.humans[f.human].home.house;
        let mut parking = f.ctx.g.write::<ParkingManagement>();
        assert_eq!(parking.sync_bays(&f.ctx.g.map(), building, 1), 1);
        let spot = parking.bays_of(building)[0];
        assert!(parking.is_spot_free(spot));
        let mut budget = PropertyBudget::new(Tick(0), None);
        let before = budget.work;
        assert!(budget.check_curb(&parking, spot).is_none());
        assert_eq!(budget.work, before);
        assert!(budget.checked.is_empty());
    }

    #[test]
    fn p3b_zero_running_buses_preserve_legacy_steps() {
        let mut f = RouteFixture::new(500.0);
        let car = f.assign_car(f.origin + Vec3::X * 350.0);
        f.ctx.g.write::<Transit>().runs.clear();
        let mut expected = {
            let map = f.ctx.g.map();
            let parking = Bincode::encode(&*f.ctx.g.read::<ParkingManagement>()).unwrap();
            Router::new(Some(car))
                .steps_to(
                    f.destination,
                    f.origin,
                    &mut Bincode::decode(&parking).unwrap(),
                    &map,
                    &Location::Outside,
                    &f.ctx.g.world.vehicles,
                    None,
                )
                .unwrap()
        };
        assert!(expected
            .iter()
            .any(|step| matches!(step, RoutingStep::DriveTo(..))));
        expected.reverse();
        assert_eq!(
            Bincode::encode(&f.plan(400)).unwrap(),
            Bincode::encode(&expected).unwrap(),
        );
    }

    /// A personal car parked on a road that has no driving connection to the destination.
    fn traffic1_owner_with_car_on(
        car_road_y: f32,
        destination_y: f32,
    ) -> (TestCtx, HumanID, VehicleID, Vec3) {
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(900.0, 100.0, 0.0)]);
        ctx.build_roads(&[vec3(100.0, 400.0, 0.0), vec3(900.0, 400.0, 0.0)]);
        let house = ctx.build_house_near(vec2(300.0, 100.0));
        let human = spawn_human(&mut ctx.g, house).unwrap();
        let car = crate::transportation::spawn_parked_vehicle(
            &mut ctx.g,
            VehicleKind::Car,
            vec3(300.0, car_road_y, 0.0),
        )
        .unwrap();
        let destination = RouteFixture::sidewalk_at(&ctx, vec3(500.0, destination_y, 0.0));
        let start = RouteFixture::sidewalk_at(&ctx, vec3(300.0, car_road_y, 0.0));
        let h = &mut ctx.g.world.humans[human];
        h.location = Location::Outside;
        h.trans.pos = start;
        h.router = Router::new(Some(car));
        (ctx, human, car, destination)
    }

    #[test]
    fn lots_ux_demolishing_a_booked_bay_cancels_the_claim_after_reload() {
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(100., 100., 0.), vec3(500., 100., 0.)]);
        ctx.build_roads(&[vec3(100., 350., 0.), vec3(500., 350., 0.)]);
        let home = ctx.build_house_near(vec2(300., 100.));
        let human = spawn_human(&mut ctx.g, home).unwrap();
        let car = crate::transportation::spawn_parked_vehicle(
            &mut ctx.g,
            VehicleKind::Car,
            vec3(300., 100., 0.),
        )
        .unwrap();
        let (road, claim) = {
            let map = ctx.g.map();
            let claim = ctx
                .g
                .write::<ParkingManagement>()
                .reserve_near(vec3(300., 350., 0.), &map)
                .unwrap();
            let lane = claim.get(&map.parking).unwrap().parent;
            (map.lanes()[lane].parent, claim)
        };
        let bay = claim.id();
        ctx.g.world.edit_human(human, |actor| {
            actor.router = Router::new(Some(car));
            actor.router.steps.push(RoutingStep::Park(car, Some(claim)));
        });
        let mut loaded: crate::Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        loaded.apply_commands([&crate::world_command::WorldCommand::MapRemoveRoad(road)]);
        assert!(loaded.map().get(road).is_none());
        assert!(loaded.read::<ParkingManagement>().is_unreserved(bay));
        assert!(!loaded.world().humans[human]
            .router
            .has_reserved_spot(|id| id == bay));
        assert!(loaded.world().vehicles[car].vehicle.state.is_parked());
        let restored: crate::Simulation = Bincode::decode(&Bincode::encode(&loaded).unwrap()).unwrap();
        assert_eq!(loaded.hashes(), restored.hashes());
    }

    fn traffic1_plan(ctx: &mut TestCtx, human: HumanID, destination: Vec3) -> Vec<RoutingStep> {
        let (world, resources) = ctx.g.world_res();
        world.humans[human]
            .router
            .go_to(Destination::Outside(destination));
        routing_changed(world, resources, |_, _| None);
        std::mem::take(&mut world.humans[human].router.steps)
    }

    #[test]
    fn traffic1_car_on_a_disconnected_road_is_left_parked() {
        let (mut ctx, human, car, destination) = traffic1_owner_with_car_on(100.0, 400.0);
        let reserved = Bincode::encode(&*ctx.g.read::<ParkingManagement>()).unwrap();
        let steps = traffic1_plan(&mut ctx, human, destination);
        // The car cannot reach the destination's frontage and the walk from
        // where the resident stands cannot complete either: the plan fails
        // instead of emitting an impossible WalkTo (PI-HOTFIX-0161-H review).
        assert!(steps.is_empty(), "{steps:?}");
        // PI-COMPAT-P1.2: the terminal cause persists with the router so the
        // diagnostics keep their reason; the transient-only workaround that hid
        // it from old readers is retired (OWNER 12-14 ruling).
        assert!(matches!(
            ctx.g.world.humans[human].router.last_error,
            Some(RouterError::NoWalkingRoute)
        ));
        let bytes = ctx
            .g
            .encode_slot(crate::SnapshotRevision::new(1))
            .unwrap()
            .into_snapshot_bytes();
        let reopened =
            crate::Simulation::load_compressed_snapshot(&bytes, crate::MAX_SNAPSHOT_BYTES).unwrap();
        assert_eq!(ctx.g.hashes(), reopened.hashes());
        assert!(matches!(
            reopened.world().humans[human].router.last_error,
            Some(RouterError::NoWalkingRoute)
        ));
        // The parking spot reserved near the destination was released.
        assert_eq!(
            Bincode::encode(&*ctx.g.read::<ParkingManagement>()).unwrap(),
            reserved
        );
        for _ in 0..50 {
            ctx.tick_fast();
        }
        assert!(ctx.g.world.vehicles[car].vehicle.state.is_parked());
    }

    /// PI-COMPAT-P1.2: a terminal `NoWalkingRoute` ends the trip (cancelled
    /// destination, idle reroute wait) and persists the cause; a new
    /// destination clears it explicitly so the next trip is not aborted by the
    /// previous trip's failure.
    #[test]
    fn no_walking_route_cause_resets_on_destination_change() {
        let (mut ctx, human, _car, destination) = traffic1_owner_with_car_on(100.0, 400.0);
        traffic1_plan(&mut ctx, human, destination);
        assert!(matches!(
            ctx.g.world.humans[human].router.last_error,
            Some(RouterError::NoWalkingRoute)
        ));
        assert!(ctx.g.world.humans[human].router.target_dest.is_none());
        assert!(ctx.g.world.humans[human].it.is_wait_for_reroute().is_some());
        ctx.g.world.humans[human]
            .router
            .go_to(Destination::Outside(destination));
        assert!(ctx.g.world.humans[human].router.last_error.is_none());
    }

    /// HOTFIX-0161-D item 2: on a one-way street without a return loop, the curb bays near
    /// the destination lie behind the car against the flow. Driving there would strand the
    /// car in its lane, so the owner walks, the car stays parked and no bay is held.
    #[test]
    fn traffic1_a_bay_behind_the_car_on_a_one_way_street_is_walked_to() {
        use crate::map::{LanePatternBuilder, ProjectFilter};
        let mut ctx = TestCtx::new();
        {
            let mut map = ctx.g.map_mut();
            let from = map.project(vec3(100.0, 100.0, 0.0), 0.0, ProjectFilter::ALL);
            let to = map.project(vec3(900.0, 100.0, 0.0), 0.0, ProjectFilter::ALL);
            let pattern = LanePatternBuilder::new().one_way(true).build();
            map.make_connection(from, to, None, &pattern)
                .expect("the one-way street connects");
        }
        let house = ctx.build_house_near(vec2(650.0, 100.0));
        let human = spawn_human(&mut ctx.g, house).unwrap();
        let car = crate::transportation::spawn_parked_vehicle(
            &mut ctx.g,
            VehicleKind::Car,
            vec3(600.0, 100.0, 0.0),
        )
        .unwrap();
        let destination = RouteFixture::sidewalk_at(&ctx, vec3(300.0, 100.0, 0.0));
        let start = RouteFixture::sidewalk_at(&ctx, vec3(650.0, 100.0, 0.0));
        let h = &mut ctx.g.world.humans[human];
        h.location = Location::Outside;
        h.trans.pos = start;
        h.router = Router::new(Some(car));

        let reserved = Bincode::encode(&*ctx.g.read::<ParkingManagement>()).unwrap();
        let steps = traffic1_plan(&mut ctx, human, destination);
        assert!(
            !mse_drives(&steps),
            "the plan drives to a bay the car cannot reach: {steps:?}"
        );
        assert!(
            matches!(steps.as_slice(), [RoutingStep::WalkTo(end)] if *end == destination),
            "{steps:?}"
        );
        assert_eq!(
            Bincode::encode(&*ctx.g.read::<ParkingManagement>()).unwrap(),
            reserved,
            "no bay is held for an unreachable trip"
        );
        for _ in 0..50 {
            ctx.tick_fast();
        }
        assert!(ctx.g.world.vehicles[car].vehicle.state.is_parked());
    }

    /// HOTFIX-0161-D item 2: same-lane trips obey the lane direction. Forward travel needs no
    /// proof; a bay behind the car needs a loop the one-way street does not have.
    #[test]
    fn can_drive_checks_directions_on_the_same_lane() {
        use crate::map::{LanePatternBuilder, MapProject, ProjectKind};
        let mut map = Map::empty();
        let a = map.add_intersection(vec3(0.0, 0.0, 0.0));
        let b = map.add_intersection(vec3(200.0, 0.0, 0.0));
        let project = |id| MapProject {
            pos: map.intersections[id].pos,
            kind: ProjectKind::Intersection(id),
        };
        let road = map
            .make_connection(
                project(a),
                project(b),
                None,
                &LanePatternBuilder::new().one_way(true).build(),
            )
            .unwrap()
            .1;
        let lane = map.roads[road]
            .lanes_iter()
            .find(|&(_, kind)| kind == LaneKind::Driving)
            .unwrap()
            .0;
        let flat = map.lanes[lane].points.flatten();
        let pos = |along: f32| {
            let p = flat.point_along(along);
            vec3(p.x, p.y, 0.0)
        };
        assert!(can_drive(&map, pos(30.0), pos(80.0)), "forward travel drives");
        assert!(
            !can_drive(&map, pos(80.0), pos(30.0)),
            "a bay behind the car on a one-way lane needs a loop"
        );
        assert!(can_drive(&map, pos(80.0), pos(80.0)), "staying put drives");
    }

    /// HOTFIX-D item 3: removing the only middle road while the released property plan
    /// drives must not strand the driver. DriveProperty propagates the failed reroute,
    /// cancels the arrival and recovers the occupied car, like the DriveTo reachability
    /// check does. Both endpoints and the pedestrian network on the kept roads survive.
    #[test]
    fn traffic1_a_road_edit_mid_drive_recovers_the_property_driver() {
        use crate::world_command::WorldCommand;
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(400.0, 100.0, 0.0)]);
        ctx.build_roads(&[vec3(400.0, 100.0, 0.0), vec3(700.0, 100.0, 0.0)]);
        ctx.build_roads(&[vec3(700.0, 100.0, 0.0), vec3(1000.0, 100.0, 0.0)]);
        // Spurs keep both endpoint intersections alive when the middle road goes,
        // so the edit cannot cascade into a network-wide replan.
        ctx.build_roads(&[vec3(400.0, 100.0, 0.0), vec3(400.0, 160.0, 0.0)]);
        ctx.build_roads(&[vec3(700.0, 100.0, 0.0), vec3(700.0, 160.0, 0.0)]);
        let middle = {
            let map = ctx.g.map();
            let lane = map
                .nearest_lane(vec3(550.0, 100.0, 0.0), LaneKind::Driving, Some(32.0))
                .unwrap();
            map.lanes()[lane].parent
        };
        let (first, third) = {
            let map = ctx.g.map();
            let lane = map
                .nearest_lane(vec3(200.0, 100.0, 0.0), LaneKind::Driving, Some(32.0))
                .unwrap();
            let first = map.lanes()[lane].parent;
            let lane = map
                .nearest_lane(vec3(900.0, 100.0, 0.0), LaneKind::Driving, Some(32.0))
                .unwrap();
            let third = map.lanes()[lane].parent;
            (first, third)
        };
        let lot = {
            let map = ctx.g.map();
            map.lots()
                .values()
                .filter(|lot| !crate::map::Lot::footprint_obstructed(&map, lot.shape, false))
                .min_by_key(|lot| lot.shape.center().distance2(vec2(200.0, 135.0)) as i32)
                .unwrap()
                .id
        };
        let house = ctx
            .g
            .place_zoned_growable(
                lot,
                crate::map::ZoneCell {
                    kind: crate::map::ZoneKind::Residential,
                    density: crate::map::Density::Low,
                },
            )
            .unwrap()
            .building;
        let human = spawn_human(&mut ctx.g, house).unwrap();
        let car = crate::map::building_parking::spawn_at_home(&mut ctx.g, house, human)
            .or_else(|| ctx.g.world.humans[human].router.personal_car)
            .expect("the house has a driveway slot");
        ctx.g.world.humans[human].router = Router::new(Some(car));
        let destination = RouteFixture::sidewalk_at(&ctx, vec3(950.0, 100.0, 0.0));
        mse_spend_search(&mut ctx, human, car, destination);
        let steps = mse_plan(&mut ctx, human, destination).0;
        assert!(mse_drives(&steps), "{steps:?}");
        ctx.g.world.humans[human].router.steps = steps;
        // Run until the plan is released and the car drives it on the first road.
        let driving = (0..6_000).any(|_| {
            parkfix_tick(&mut ctx, human);
            let h = &ctx.g.world.humans[human];
            matches!(h.router.cur_step(), Some(RoutingStep::DriveProperty(_, None, _)))
                && ctx.g.world.vehicles[car].speed.0 > 0.5
                && (280.0..395.0).contains(&ctx.g.world.vehicles[car].trans.pos.x)
        });
        assert!(driving, "the trip never drove its property plan");
        ctx.g
            .apply_commands([&WorldCommand::MapRemoveRoad(middle)]);
        assert!(ctx.g.map().get(middle).is_none());
        assert!(ctx.g.map().get(first).is_some(), "the origin road must survive");
        assert!(ctx.g.map().get(third).is_some(), "the destination road must survive");
        // The stranded drive step must end: cancel the arrival and recover.
        let mut resolved_at = None;
        for i in 0..3_000 {
            parkfix_tick(&mut ctx, human);
            if !matches!(
                ctx.g.world.humans[human].router.cur_step(),
                Some(RoutingStep::DriveProperty(..))
            ) {
                resolved_at = Some(i);
                break;
            }
        }
        assert!(
            resolved_at.is_some(),
            "the road edit stranded the driver: {:?} {:?}",
            ctx.g.world.humans[human].router.cur_step(),
            ctx.g.world.vehicles[car].vehicle.state,
        );
        // A drive that can no longer complete must not keep its arrival hold.
        let held_released = (0..1_000).any(|_| {
            parkfix_tick(&mut ctx, human);
            ctx.g
                .read::<DrivewayTraffic>()
                .properties
                .held_access(car)
                .is_none()
        });
        assert!(
            held_released,
            "the cancelled drive still holds its arrival: {:?} {:?}",
            ctx.g
                .read::<DrivewayTraffic>()
                .properties
                .held_access(car),
            ctx.g.world.vehicles[car].vehicle.state,
        );
    }

    fn traffic1_stranded_driver() -> (TestCtx, HumanID, VehicleID, Vec3) {
        let (mut ctx, human, car, destination) = traffic1_owner_with_car_on(100.0, 400.0);
        crate::transportation::unpark(&mut ctx.g, car);
        let h = &mut ctx.g.world.humans[human];
        h.location = Location::Vehicle(car);
        if let Some(collider) = h.collider.take() {
            ctx.g.write::<TransportGrid>().remove_maintain(collider.0);
        }
        (ctx, human, car, destination)
    }

    fn assert_parks_and_walks(steps: &[RoutingStep], car: VehicleID, destination: Vec3) {
        assert!(
            matches!(steps, [RoutingStep::WalkTo(end), RoutingStep::GetOutVehicle(out),
                RoutingStep::Park(parked, Some(_))]
                if *end == destination && *out == car && *parked == car),
            "{steps:?}"
        );
    }

    #[test]
    fn traffic1_driver_on_a_disconnected_road_parks_and_walks() {
        let (mut ctx, human, car, destination) = traffic1_stranded_driver();
        let (world, resources) = ctx.g.world_res();
        world.humans[human]
            .router
            .go_to(Destination::Outside(destination));
        routing_changed(world, resources, |_, _| None);
        assert_parks_and_walks(&world.humans[human].router.steps, car, destination);
        // Later trips may use the car again, but it must not stay stranded with its driver.
        let settled = (0..3000).any(|_| {
            ctx.tick_fast();
            ctx.g.world.vehicles[car].vehicle.state.is_parked()
                && ctx.g.world.humans[human].location != Location::Vehicle(car)
        });
        assert!(settled);
    }

    #[test]
    fn traffic1_replanning_while_parking_unparks_before_driving() {
        let (mut ctx, human, car, _) = traffic1_owner_with_car_on(100.0, 100.0);
        crate::transportation::unpark(&mut ctx.g, car);
        let spot = {
            let map = ctx.g.map();
            ctx.g
                .write::<ParkingManagement>()
                .reserve_near(vec3(600.0, 100.0, 0.0), &map)
                .unwrap()
        };
        let spot_trans = spot.get(&ctx.g.map().parking).unwrap().trans;
        ctx.g.world.vehicles[car].begin_parking(
            car,
            spot_trans,
            spot,
            &mut ctx.g.resources.write::<ParkingManagement>(),
        );
        let h = &mut ctx.g.world.humans[human];
        h.location = Location::Vehicle(car);
        if let Some(collider) = h.collider.take() {
            ctx.g.write::<TransportGrid>().remove_maintain(collider.0);
        }
        let destination = RouteFixture::sidewalk_at(&ctx, vec3(800.0, 100.0, 0.0));
        let steps = traffic1_plan(&mut ctx, human, destination);
        assert!(
            matches!(steps.as_slice(), [.., RoutingStep::DriveTo(driven, _), RoutingStep::Unpark(unparked)]
                if *driven == car && *unparked == car),
            "{steps:?}"
        );
        let h = &mut ctx.g.world.humans[human];
        h.router.steps = steps;
        h.router.cur_dest = h.router.target_dest;
        let drove = (0..1000).any(|_| {
            ctx.tick_fast();
            let v = &ctx.g.world.vehicles[car];
            v.collider.is_some() && v.speed.0 > 1.0
        });
        assert!(drove);
    }

    #[test]
    fn traffic1_driver_waiting_for_an_impossible_route_replans() {
        let (mut ctx, human, car, destination) = traffic1_stranded_driver();
        let park_pos = destination - Vec3::Y * 6.0;
        ctx.g.world.vehicles[car].it = Itinerary::wait_for_reroute(PathKind::Vehicle, park_pos);
        ctx.g.world.humans[human].router.set_test_route(
            Destination::Outside(destination),
            vec![
                RoutingStep::DriveTo(car, park_pos),
                RoutingStep::Park(car, None),
                RoutingStep::GetOutVehicle(car),
                RoutingStep::WalkTo(destination),
            ],
        );
        let (world, resources) = ctx.g.world_res();
        routing_update_system(world, resources);
        routing_changed(world, resources, |_, _| None);
        let steps = std::mem::take(&mut world.humans[human].router.steps);
        assert_parks_and_walks(&steps, car, destination);
    }

    #[test]
    fn traffic1_car_on_a_connected_road_still_drives() {
        let (mut ctx, human, car, destination) = traffic1_owner_with_car_on(100.0, 100.0);
        let steps = traffic1_plan(&mut ctx, human, destination + Vec3::X * 300.0);
        assert!(steps
            .iter()
            .any(|step| matches!(step, RoutingStep::DriveTo(vehicle, _) if *vehicle == car)));
    }

    fn parkfix_tick(ctx: &mut TestCtx, human: HumanID) {
        // Keep decisions from planning a new trip in the middle of the test.
        ctx.g.world.humans[human].decision.wait = u8::MAX;
        ctx.tick_fast();
    }

    /// An owner driving their personal car along a connected road.
    fn parkfix_driving_owner() -> (TestCtx, HumanID, VehicleID) {
        let (mut ctx, human, car, _) = traffic1_owner_with_car_on(100.0, 100.0);
        crate::transportation::unpark(&mut ctx.g, car);
        let h = &mut ctx.g.world.humans[human];
        h.location = Location::Vehicle(car);
        if let Some(collider) = h.collider.take() {
            ctx.g.write::<TransportGrid>().remove_maintain(collider.0);
        }
        let destination = RouteFixture::sidewalk_at(&ctx, vec3(850.0, 100.0, 0.0));
        ctx.g.world.humans[human]
            .router
            .go_to(Destination::Outside(destination));
        let driving = (0..3000).any(|_| {
            parkfix_tick(&mut ctx, human);
            ctx.g.world.humans[human].location == Location::Vehicle(car)
                && ctx.g.world.vehicles[car].speed.0 > 1.0
        });
        let h = &ctx.g.world.humans[human];
        assert!(
            driving,
            "the owner never drove off: {:?} {:?} {:?} {:?} car {:?} {:?}",
            h.location,
            h.router.cur_step(),
            h.router.steps,
            h.router.last_error,
            ctx.g.world.vehicles[car].vehicle.state,
            ctx.g.world.vehicles[car].speed.0
        );
        (ctx, human, car)
    }

    /// The car ends up parked with its owner out of it, and nothing is left on the lane.
    fn parkfix_assert_parked(ctx: &mut TestCtx, human: HumanID, car: VehicleID) {
        let parked = (0..1500).any(|_| {
            parkfix_tick(ctx, human);
            ctx.g.world.vehicles[car].vehicle.state.is_parked()
                && ctx.g.world.humans[human].location != Location::Vehicle(car)
        });
        let v = &ctx.g.world.vehicles[car];
        assert!(
            parked,
            "the car is still on the road: {:?} at {:?}, owner {:?}",
            v.vehicle.state, v.trans.pos, ctx.g.world.humans[human].location
        );
        assert!(v.collider.is_none());
        assert!(abandoned_cars(&ctx.g.world).is_empty());
    }

    #[test]
    fn parkfix_cancelling_a_drive_parks_the_car_where_it_stands() {
        let (mut ctx, human, car) = parkfix_driving_owner();
        let start = ctx.g.world.vehicles[car].trans.pos;
        let (world, resources) = ctx.g.world_res();
        let h = &mut world.humans[human];
        h.router
            .cancel_route(&mut resources.write::<ParkingManagement>());
        h.it = Itinerary::NONE;
        parkfix_assert_parked(&mut ctx, human, car);
        let parked_at = ctx.g.world.vehicles[car].trans.pos;
        assert!(
            parked_at.distance(start) <= NEAR_PARKING_RADIUS + 10.0,
            "parked at {parked_at:?}, the drive was cancelled at {start:?}"
        );
    }

    #[test]
    fn parkfix_walking_on_from_a_moving_car_parks_it_first() {
        let (mut ctx, human, car) = parkfix_driving_owner();
        let destination = RouteFixture::sidewalk_at(&ctx, vec3(500.0, 100.0, 0.0));
        let (world, resources) = ctx.g.world_res();
        let router = &mut world.humans[human].router;
        router.walk_only_pickup = true;
        router.go_to(Destination::Outside(destination));
        routing_changed(world, resources, |_, _| None);
        assert_parks_and_walks(&world.humans[human].router.steps, car, destination);
        parkfix_assert_parked(&mut ctx, human, car);
    }

    #[test]
    fn parkfix_aborting_a_drive_parks_the_car_before_the_owner_leaves() {
        let (mut ctx, human, car) = parkfix_driving_owner();
        let (world, resources) = ctx.g.world_res();
        let map = resources.read::<Map>();
        let h = &mut world.humans[human];
        h.router
            .cancel_route(&mut resources.write::<ParkingManagement>());
        h.it = Itinerary::NONE;
        Router::exit_aborted_vehicle(h, car, &world.vehicles, &map, resources);
        drop(map);
        parkfix_assert_parked(&mut ctx, human, car);
    }

    #[test]
    fn aborting_a_trip_after_parking_preserves_the_saved_property_occupancy() {
        let (mut ctx, human, car, _) = mse_driveway_owner();
        let home = ctx.g.world.humans[human].home.house;
        let (world, resources) = ctx.g.world_res();
        let _ = resources
            .write::<DrivewayTraffic>()
            .properties
            .take_search(human);
        let h = &mut world.humans[human];
        h.location = Location::Vehicle(car);
        assert!(world.vehicles[car].it.is_property_stored());
        Router::exit_aborted_vehicle(h, car, &world.vehicles, &resources.read::<Map>(), resources);
        crate::utils::scheduler::drain_commands(&mut ctx.g);

        let resumed: crate::Simulation =
            Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        assert_eq!(resumed.hashes(), ctx.g.hashes());
        assert_eq!(resumed.world.humans[human].location, Location::Outside);
        assert!(resumed.world.vehicles[car].it.is_property_stored());
        assert_eq!(resumed.building_parking(home).unwrap().occupied, 1);
    }

    /// A car left driving with no route and nobody inside, as older saves may contain.
    fn parkfix_abandoned_car(at_x: f32) -> (TestCtx, HumanID, VehicleID) {
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(1500.0, 100.0, 0.0)]);
        let house = ctx.build_house_near(vec2(300.0, 100.0));
        let human = spawn_human(&mut ctx.g, house).unwrap();
        let pos = {
            let map = ctx.g.map();
            let pos = vec3(at_x, 100.0, 0.0);
            map.get(map.nearest_lane(pos, LaneKind::Driving, None).unwrap())
                .unwrap()
                .points
                .project_segment_dir(pos)
        };
        let car = spawn_driving_vehicle(
            &mut ctx.g,
            VehicleKind::Car,
            Transform {
                pos: pos.0,
                dir: pos.2,
            },
        )
        .unwrap();
        ctx.g.world.humans[human].router = Router::new(Some(car));
        assert_eq!(abandoned_cars(&ctx.g.world), vec![(car, human)]);
        (ctx, human, car)
    }

    #[test]
    fn parkfix_an_abandoned_car_is_parked_near_where_it_stands() {
        let (mut ctx, human, car) = parkfix_abandoned_car(900.0);
        let start = ctx.g.world.vehicles[car].trans.pos;
        parkfix_assert_parked(&mut ctx, human, car);
        assert!(ctx.g.world.vehicles[car].trans.pos.distance(start) <= NEAR_PARKING_RADIUS + 10.0);
    }

    #[test]
    fn parkfix_an_abandoned_car_without_a_spot_nearby_is_parked_at_home() {
        let (mut ctx, human, car) = parkfix_abandoned_car(1200.0);
        let start = ctx.g.world.vehicles[car].trans.pos;
        {
            let map = ctx.g.map();
            let mut parking = ctx.g.write::<ParkingManagement>();
            while parking
                .reserve_near_radius(start, &map, NEAR_PARKING_RADIUS)
                .is_ok()
            {}
        }
        parkfix_assert_parked(&mut ctx, human, car);
        let home = ctx.g.world.humans[human].home.house;
        let door = ctx.g.map().get(home).unwrap().door_pos;
        let parked_at = ctx.g.world.vehicles[car].trans.pos;
        assert!(
            parked_at.distance(door) < parked_at.distance(start),
            "parked at {parked_at:?}, home {door:?}, abandoned at {start:?}"
        );
    }

    #[test]
    fn p3b_carless_commuter_near_stops_chooses_transit() {
        RouteFixture::new(500.0).assert_ride(400);
    }

    #[test]
    fn p3b_owner_far_from_car_chooses_transit_without_reserving_parking() {
        let mut f = RouteFixture::new(500.0);
        let car = f.assign_car(f.origin + Vec3::X * 401.0);
        let before = Bincode::encode(&*f.ctx.g.read::<ParkingManagement>()).unwrap();
        f.assert_ride(400);
        let after = Bincode::encode(&*f.ctx.g.read::<ParkingManagement>()).unwrap();
        assert_eq!(after, before);
        assert_eq!(
            f.ctx.g.world.humans[f.human].router.selected_vehicle(),
            Some(car)
        );
    }

    #[test]
    fn p3b_pickup_stays_walk_only() {
        let mut f = RouteFixture::new(500.0);
        f.ctx.g.world.humans[f.human].router.walk_only_pickup = true;
        let destination = f.destination;
        assert!(matches!(f.plan(400), [RoutingStep::WalkTo(end)] if *end == destination));
    }

    #[test]
    fn transitfix_carless_household_errands_may_ride() {
        let errands: [fn(&mut HumanEnt); 3] = [
            |h| h.household.basket = Some(BasketId(1)),
            |h| h.household.leisure_visit = Some(h.home.house),
            |h| {
                h.household.carried.insert(ItemID::new("bread"), 1);
            },
        ];
        for errand in errands {
            let mut f = RouteFixture::new(500.0);
            let human = &mut f.ctx.g.world.humans[f.human];
            human.router.walk_only_pickup = true;
            errand(human);
            f.assert_ride(400);

            // A car owner's errand stays on foot, without the car.
            let mut f = RouteFixture::new(500.0);
            f.assign_car(f.origin + Vec3::X * 401.0);
            let human = &mut f.ctx.g.world.humans[f.human];
            human.router.walk_only_pickup = true;
            errand(human);
            let destination = f.destination;
            assert!(matches!(f.plan(400), [RoutingStep::WalkTo(end)] if *end == destination));
        }
    }

    #[test]
    fn p3b_driver_truck_and_in_vehicle_trips_keep_legacy_routes() {
        let mut driver = RouteFixture::new(500.0);
        let human = &mut driver.ctx.g.world.humans[driver.human];
        human.work = Some(Work::new(
            human.home.house,
            WorkKind::Driver {
                deliver_order: None,
                truck: VehicleID::default(),
                load: None,
            },
            0.0,
        ));
        assert!(matches!(driver.plan(400), [RoutingStep::WalkTo(_)]));

        let mut truck = RouteFixture::new(500.0);
        let vehicle = truck.assign_car(truck.origin + Vec3::X * 50.0);
        truck.ctx.g.world.vehicles[vehicle].vehicle.kind = VehicleKind::Truck;
        assert!(truck
            .plan(400)
            .iter()
            .any(|step| matches!(step, RoutingStep::DriveTo(..))));

        let mut occupied = RouteFixture::new(500.0);
        let vehicle = occupied.assign_car(occupied.origin + Vec3::X * 50.0);
        occupied.ctx.g.world.humans[occupied.human].location = Location::Vehicle(vehicle);
        assert!(occupied
            .plan(400)
            .iter()
            .any(|step| matches!(step, RoutingStep::DriveTo(..))));
    }

    #[test]
    fn p3b_replacing_a_wait_restores_the_walking_collider() {
        let mut f = RouteFixture::new(500.0);
        let human = &mut f.ctx.g.world.humans[f.human];
        human.router.set_test_route(
            Destination::Outside(f.destination),
            vec![RoutingStep::WaitAtStop {
                stop: f.stops[0],
                line: f.line,
                since: Tick(0),
            }],
        );
        let collider = human.collider.take();
        if let Some(collider) = collider {
            f.ctx.g.write::<TransportGrid>().remove_maintain(collider.0);
        }
        f.destination = f.origin + Vec3::X * 20.0;
        assert!(matches!(f.plan(400), [RoutingStep::WalkTo(_)]));
        assert!(f.ctx.g.world.humans[f.human].collider.is_some());
    }

    #[test]
    fn p3b_unreachable_access_or_egress_falls_back_to_legacy() {
        for stop_index in 0..2 {
            let mut f = RouteFixture::new(500.0);
            f.ctx
                .build_roads(&[vec3(100.0, 200.0, 0.0), vec3(900.0, 200.0, 0.0)]);
            let endpoint = [f.origin, f.destination][stop_index];
            let disconnected = RouteFixture::sidewalk_at(&f.ctx, endpoint + Vec3::Y * 100.0);
            let result = Itinerary::route(
                Tick(0),
                endpoint,
                disconnected,
                &f.ctx.g.map(),
                PathKind::Pedestrian,
            );
            assert!(result.is_none(), "fixture must have disconnected sidewalks");
            f.ctx.g.write::<Transit>().stops[f.stops[stop_index]].walk_pos = disconnected;
            let destination = f.destination;
            assert!(matches!(f.plan(400), [RoutingStep::WalkTo(end)] if *end == destination));
        }
    }

    #[test]
    fn p3b_transit_must_beat_walking_by_the_savings_margin() {
        let mut tie = RouteFixture::new(240.0);
        let destination = tie.destination;
        // Walking is about 10,000 ticks. Riding takes 1,500 ticks plus half the headway.
        assert!(matches!(tie.plan(17_000), [RoutingStep::WalkTo(end)] if *end == destination));
        let mut near_tie = RouteFixture::new(240.0);
        assert!(matches!(near_tie.plan(15_600), [RoutingStep::WalkTo(end)] if *end == destination));
        RouteFixture::new(240.0).assert_ride(15_599);
    }

    #[test]
    fn transitfix_carless_walk_is_costed_on_the_sidewalk_route() {
        // A U-shaped street: the far side is 200 m across but about 1.6 km on foot.
        let detour = || {
            let ctx = TestCtx::new();
            ctx.build_roads(&[
                vec3(100.0, 100.0, 0.0),
                vec3(900.0, 100.0, 0.0),
                vec3(900.0, 300.0, 0.0),
                vec3(100.0, 300.0, 0.0),
            ]);
            RouteFixture::serving(ctx, |ctx, _| {
                RouteFixture::sidewalk_at(ctx, vec3(200.0, 300.0, 0.0))
            })
        };
        let mut f = detour();
        let walk = Itinerary::route(
            Tick(0),
            f.origin,
            f.destination,
            &f.ctx.g.map(),
            PathKind::Pedestrian,
        )
        .and_then(|it| transit_path::walking_distance(&it, f.origin, f.destination, &f.ctx.g.map()))
        .unwrap();
        let across = f.origin.distance(f.destination);
        assert!(walk > 5.0 * across, "walk {walk} m, across {across} m");
        // Riding beats the straight line only with a short wait, and the sidewalk route
        // even with a long one.
        let walk_ticks = f64::from(across) / 1.2 * prototypes::TICKS_PER_REALTIME_SECOND as f64;
        let headway = (2.0 * walk_ticks) as u64;
        f.assert_ride(headway);
        let mut close = RouteFixture::new(across);
        let destination = close.destination;
        assert!(matches!(close.plan(headway), [RoutingStep::WalkTo(end)] if *end == destination));
    }

    #[test]
    fn p3b_fractional_tick_tie_prefers_legacy() {
        let mut f = RouteFixture::new(454.0);
        for (stop, offset) in f.stops.into_iter().zip([41.0, 413.0]) {
            let mut transit = f.ctx.g.write::<Transit>();
            transit.stops[stop].walk_pos = f.origin + Vec3::X * offset;
            transit.stops[stop].berth = f.origin + Vec3::X * offset;
        }
        let destination = f.destination;
        // Both estimates are exactly 56,750 / 3 ticks.
        assert!(matches!(f.plan(26_350), [RoutingStep::WalkTo(end)] if *end == destination));
    }

    #[test]
    fn p3b_active_service_without_a_winning_ride_preserves_parked_car() {
        let mut f = RouteFixture::new(500.0);
        let car = f.assign_car(f.origin + Vec3::X * 350.0);
        {
            let mut transit = f.ctx.g.write::<Transit>();
            for stop in transit.stops.values_mut() {
                stop.walk_pos += Vec3::Y * 700.0;
            }
        }
        assert!(f
            .plan(400)
            .iter()
            .any(|step| { matches!(step, RoutingStep::DriveTo(vehicle, _) if *vehicle == car) }));
        assert_eq!(
            f.ctx.g.world.humans[f.human].router.trip_mode.mode(),
            TripMode::Car
        );
    }

    #[test]
    fn p3b_ride_cost_follows_the_order_around_the_loop() {
        let mut f = RouteFixture::new(240.0);
        // Walk along the sidewalk's direction; the ride must go round by the far stop.
        let [board, alight] = f.stops;
        {
            let mut transit = f.ctx.g.write::<Transit>();
            let far = f.origin + Vec3::Y * 1_000.0;
            let via = transit.stops.insert_with_key(|id| TransitStop {
                id,
                pos: far,
                walk_pos: far,
                berth: far,
                dir: vec2(1.0, 0.0),
            });
            transit.lines[f.line].stops = vec![alight, board, via];
        }
        let destination = f.destination;
        assert!(matches!(f.plan(400), [RoutingStep::WalkTo(end)] if *end == destination));
    }

    #[test]
    fn p3b_carless_commuter_uses_scheduled_headway() {
        let mut f = RouteFixture::new(500.0);
        let old_bus = *f.ctx.g.read::<Transit>().runs.keys().next().unwrap();
        let old_vehicle = f.ctx.g.world.vehicles.remove(old_bus).unwrap();
        f.ctx
            .g
            .write::<TransportGrid>()
            .remove_maintain(old_vehicle.collider.unwrap().0);
        *f.ctx.g.write::<Transit>() = Transit::default();
        let commands = {
            let map = f.ctx.g.map();
            let lane = map
                .lanes()
                .values()
                .find(|lane| {
                    lane.kind == LaneKind::Driving && lane.points.first().x < lane.points.last().x
                })
                .unwrap();
            [f.origin, f.destination].map(|pos| {
                let (pos, _, dir) = lane.points.project_segment_dir(pos);
                WorldCommand::TransitAddStop { pos, dir: dir.xy() }
            })
        };
        f.ctx.apply(&commands);
        let stops: Vec<_> = f.ctx.g.read::<Transit>().stops.keys().collect();
        assert_eq!(stops.len(), 2);
        f.ctx.apply(&[WorldCommand::TransitCreateLine { stops }]);
        let line = f.ctx.g.read::<Transit>().lines.keys().next().unwrap();
        f.ctx
            .apply(&[WorldCommand::TransitSetVehicles { line, n: 1 }]);
        f.ctx.tick_fast();
        {
            let transit = f.ctx.g.read::<Transit>();
            let (legs, dwell) = transit.directed_leg_times(line).unwrap();
            assert_eq!(
                transit.headway(line),
                Some(legs.iter().sum::<u64>() + legs.len() as u64 * dwell)
            );
        }

        let (world, resources) = f.ctx.g.world_res();
        let human = &mut world.humans[f.human];
        human.router.go_to(Destination::Outside(f.destination));
        routing_changed_system(world, resources);
        let router = &world.humans[f.human].router;
        assert!(router
            .steps
            .iter()
            .any(|step| matches!(step, RoutingStep::RideTransit { line: id, .. } if *id == line)));
        assert_eq!(router.trip_mode.mode(), TripMode::Transit);
    }

    #[test]
    fn p3b_carless_commute_does_not_chase_a_departing_bus() {
        let trip = |with_service| {
            let mut ctx = TestCtx::new();
            ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(900.0, 100.0, 0.0)]);
            let house = ctx.build_house_near(vec2(200.0, 100.0));
            let human = spawn_human(&mut ctx.g, house).unwrap();
            let stops = {
                let map = ctx.g.map();
                let lane = map
                    .lanes()
                    .values()
                    .find(|lane| {
                        lane.kind == LaneKind::Driving
                            && lane.points.first().x < lane.points.last().x
                    })
                    .unwrap();
                [200.0, 390.0].map(|x| {
                    let (pos, _, dir) = lane.points.project_segment_dir(vec3(x, 100.0, 0.0));
                    WorldCommand::TransitAddStop { pos, dir: dir.xy() }
                })
            };
            ctx.apply(&stops);
            let stops: Vec<_> = ctx.g.read::<Transit>().stops.keys().collect();
            let (board, destination) = {
                let transit = ctx.g.read::<Transit>();
                (
                    transit.stops[stops[0]].walk_pos,
                    transit.stops[stops[1]].walk_pos,
                )
            };
            let origin = board - Vec3::X * 1.2;
            ctx.apply(&[WorldCommand::TransitCreateLine { stops }]);
            let line = ctx.g.read::<Transit>().lines.keys().next().unwrap();
            ctx.apply(&[WorldCommand::TransitSetVehicles {
                line,
                n: u8::from(with_service),
            }]);
            parkfix_tick(&mut ctx, human);
            let (world, resources) = ctx.g.world_res();
            let now = elapsed_ticks(resources);
            if with_service {
                let mut transit = resources.write::<Transit>();
                // At 1.2 m/s the stop is 50 ticks away at full speed. The
                // pedestrian starting from rest needs longer than 52 ticks.
                transit.runs.values_mut().next().unwrap().dwell_until = Some(Tick(now.0 + 52));
            }
            world.edit_human(human, |h| {
                h.location = Location::Outside;
                h.trans.pos = origin;
                h.speed.0 = 0.0;
                h.it = Itinerary::NONE;
                h.router = Router::new(None);
                h.pedestrian.walking_speed = 1.2;
                h.router.go_to(Destination::Outside(destination));
            });
            routing_changed_system(world, resources);
            let mode = world.humans[human].router.trip_mode.mode();
            let duration = (1..=crate::map_dynamic::transit::GIVE_UP_TICKS + 10_000)
                .find(|_| {
                    parkfix_tick(&mut ctx, human);
                    ctx.g.world.humans[human].router.trip_start.is_none()
                })
                .unwrap_or_else(|| panic!("{mode:?} trip did not finish"));
            assert!(ctx.g.world.humans[human]
                .trans
                .pos
                .is_close(destination, 1.0));
            (mode, duration)
        };

        let (_, walk_ticks) = trip(false);
        let (mode, with_service_ticks) = trip(true);
        assert!(
            with_service_ticks <= walk_ticks,
            "{mode:?} took {with_service_ticks} ticks, walking took {walk_ticks}"
        );
        assert_eq!(mode, TripMode::Walk);
    }

    fn finalsim_fill_spots_near(ctx: &TestCtx, pos: Vec3) {
        let map = ctx.g.map();
        let mut parking = ctx.g.write::<ParkingManagement>();
        while parking
            .reserve_near_radius(pos, &map, NEAR_PARKING_RADIUS)
            .is_ok()
        {}
    }

    fn finalsim_road_of_spot(map: &Map, spot: &SpotReservation) -> Option<crate::map::RoadID> {
        let spot = spot.get(&map.parking)?;
        Some(map.get(spot.parent)?.parent)
    }

    #[test]
    fn finalsim_a_stuck_park_plan_without_a_destination_is_dropped() {
        let (mut ctx, human, car, destination) = traffic1_stranded_driver();
        let park_pos = destination - Vec3::Y * 6.0;
        ctx.g.world.vehicles[car].it = Itinerary::wait_for_reroute(PathKind::Vehicle, park_pos);
        {
            let router = &mut ctx.g.world.humans[human].router;
            router.set_test_route(
                Destination::Outside(destination),
                vec![
                    RoutingStep::DriveTo(car, park_pos),
                    RoutingStep::Park(car, None),
                    RoutingStep::GetOutVehicle(car),
                ],
            );
            // Park plans run after the trip was stopped.
            router.target_dest = None;
            router.cur_dest = None;
        }
        let (world, resources) = ctx.g.world_res();
        routing_update_system(world, resources);
        assert!(
            !matches!(
                world.humans[human].router.cur_step,
                Some(RoutingStep::DriveTo(..))
            ),
            "the drive that cannot reach its spot is dropped"
        );
        parkfix_assert_parked(&mut ctx, human, car);
    }

    #[test]
    fn finalsim_an_aborted_drive_without_a_spot_beside_the_car_lets_the_owner_out() {
        let (mut ctx, human, car) = parkfix_driving_owner();
        let at = ctx.g.world.vehicles[car].trans.pos;
        finalsim_fill_spots_near(&ctx, at);
        let (world, resources) = ctx.g.world_res();
        let map = resources.read::<Map>();
        let h = &mut world.humans[human];
        h.router
            .cancel_route(&mut resources.write::<ParkingManagement>());
        h.it = Itinerary::NONE;
        Router::exit_aborted_vehicle(h, car, &world.vehicles, &map, resources);
        drop(map);
        let h = &world.humans[human];
        assert_eq!(h.location, Location::Outside, "{:?}", h.router.steps);
        assert!(!h.router.plans_with(car), "{:?}", h.router.steps);
        for _ in 0..5 {
            parkfix_tick(&mut ctx, human);
        }
        assert!(abandoned_cars(&ctx.g.world).is_empty());
        assert!(ctx
            .g
            .world
            .vehicles
            .get(car)
            .is_none_or(|v| on_road(v).is_none()));
    }

    #[test]
    fn finalsim_an_idle_car_without_a_spot_beside_it_lets_the_owner_out_on_the_sidewalk() {
        let (mut ctx, human, car) = parkfix_driving_owner();
        let at = ctx.g.world.vehicles[car].trans.pos;
        finalsim_fill_spots_near(&ctx, at);
        {
            let (world, resources) = ctx.g.world_res();
            let h = &mut world.humans[human];
            h.router
                .cancel_route(&mut resources.write::<ParkingManagement>());
            h.it = Itinerary::NONE;
        }
        parkfix_tick(&mut ctx, human);
        parkfix_tick(&mut ctx, human);
        let h = &ctx.g.world.humans[human];
        assert_eq!(h.location, Location::Outside, "{:?}", h.router.steps);
        let map = ctx.g.map();
        let sidewalk = map
            .get(
                map.nearest_lane(h.trans.pos, LaneKind::Walking, None)
                    .unwrap(),
            )
            .unwrap()
            .points
            .project(h.trans.pos);
        assert!(
            sidewalk.distance(h.trans.pos) < 0.5,
            "the owner stands at {:?}, the sidewalk is at {sidewalk:?}",
            h.trans.pos
        );
    }

    #[test]
    fn finalsim_a_car_parks_in_place_only_beside_its_own_road() {
        let ctx = TestCtx::new();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(900.0, 100.0, 0.0)]);
        ctx.build_roads(&[vec3(500.0, 100.0, 0.0), vec3(500.0, 400.0, 0.0)]);
        let pos = {
            let map = ctx.g.map();
            let pos = vec3(470.0, 100.0, 0.0);
            map.get(map.nearest_lane(pos, LaneKind::Driving, None).unwrap())
                .unwrap()
                .points
                .project(pos)
        };
        let map = ctx.g.map();
        let own = map
            .get(PathKind::Vehicle.nearest_lane(&map, pos).unwrap())
            .unwrap()
            .parent;
        let mut parking = ctx.g.write::<ParkingManagement>();
        // Fill the spots beside the car's road that an in-place search finds first.
        loop {
            let spot = parking
                .reserve_near_radius(pos, &map, NEAR_PARKING_RADIUS)
                .unwrap();
            if finalsim_road_of_spot(&map, &spot) != Some(own) {
                parking.free(spot);
                break;
            }
            std::mem::forget(spot);
        }
        let car = VehicleID::default();
        let steps = park_where_it_stands(car, pos, &mut parking, &map).unwrap_or_default();
        if let Some(RoutingStep::Park(_, Some(spot))) = steps.first() {
            assert_eq!(
                finalsim_road_of_spot(&map, spot),
                Some(own),
                "a car only glides into a spot beside its own road: {steps:?}"
            );
        }
    }

    #[test]
    fn finalsim_parked_occupant_on_disconnected_roads_has_no_route() {
        let (mut ctx, human, car, destination) = traffic1_owner_with_car_on(100.0, 400.0);
        let h = &mut ctx.g.world.humans[human];
        h.location = Location::Vehicle(car);
        if let Some(collider) = h.collider.take() {
            ctx.g.write::<TransportGrid>().remove_maintain(collider.0);
        }
        assert!(ctx.g.world.vehicles[car].vehicle.state.is_parked());
        let reserved = Bincode::encode(&*ctx.g.read::<ParkingManagement>()).unwrap();
        let steps = traffic1_plan(&mut ctx, human, destination);
        // v0.17 H follow-up: the parked-occupant fallback validates the walk
        // from the vehicle exit position; in this geometry (two parallel roads,
        // no connector) even that walk does not exist, so the plan fails
        // instead of stranding the resident with "path not found".
        let router = &ctx.g.world.humans[human].router;
        assert!(router.target_dest.is_none() && router.cur_dest.is_none());
        assert!(matches!(
            router.last_error,
            Some(RouterError::NoWalkingRoute)
        ));
        assert!(steps.is_empty(), "{steps:?}");
        assert_eq!(
            Bincode::encode(&*ctx.g.read::<ParkingManagement>()).unwrap(),
            reserved,
            "the spot reserved near the destination was released"
        );
    }

    #[test]
    fn p12_parked_occupant_walks_from_exit_despite_disconnected_boarding_point() {
        use crate::map::{LanePatternBuilder, ProjectFilter};
        let mut ctx = TestCtx::new();
        {
            let mut map = ctx.g.map_mut();
            let from = map.project(vec3(100.0, 100.0, 0.0), 0.0, ProjectFilter::ALL);
            let to = map.project(vec3(900.0, 100.0, 0.0), 0.0, ProjectFilter::ALL);
            map.make_connection(
                from,
                to,
                None,
                &LanePatternBuilder::new().one_way(true).build(),
            )
            .unwrap();
        }
        ctx.build_roads(&[vec3(100.0, 400.0, 0.0), vec3(900.0, 400.0, 0.0)]);
        let house = ctx.build_house_near(vec2(650.0, 100.0));
        let human = spawn_human(&mut ctx.g, house).unwrap();
        let car = crate::transportation::spawn_parked_vehicle(
            &mut ctx.g,
            VehicleKind::Car,
            vec3(600.0, 100.0, 0.0),
        )
        .unwrap();
        let destination = RouteFixture::sidewalk_at(&ctx, vec3(300.0, 100.0, 0.0));
        let boarding = RouteFixture::sidewalk_at(&ctx, vec3(300.0, 400.0, 0.0));
        assert!(walking_route_distance(&ctx.g.map(), boarding, destination).is_none());
        let h = &mut ctx.g.world.humans[human];
        h.location = Location::Vehicle(car);
        h.trans.pos = boarding;
        h.router = Router::new(Some(car));
        if let Some(collider) = h.collider.take() {
            ctx.g.write::<TransportGrid>().remove_maintain(collider.0);
        }
        let reserved = Bincode::encode(&*ctx.g.read::<ParkingManagement>()).unwrap();
        let steps = traffic1_plan(&mut ctx, human, destination);
        assert!(
            matches!(steps.as_slice(),
                [RoutingStep::WalkFromParking(from, end, plan), RoutingStep::GetOutVehicle(out)]
                    if *end == destination && *out == car && *from == curb_exit(ctx.g.world.vehicles[car].trans)
                        && plan.proves_pedestrian_route(*from, *end, &ctx.g.map())
            ),
            "{steps:?}"
        );
        assert_eq!(
            Bincode::encode(&*ctx.g.read::<ParkingManagement>()).unwrap(),
            reserved
        );
        let gate = curb_exit(ctx.g.world.vehicles[car].trans);
        assert_parking_walk_arrival(&mut ctx, human, steps, gate, destination);
    }

    #[test]
    fn finalsim_an_owner_in_a_parked_car_with_no_walk_fails_the_plan() {
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(900.0, 100.0, 0.0)]);
        ctx.build_roads(&[vec3(100.0, 400.0, 0.0), vec3(900.0, 400.0, 0.0)]);
        let house = ctx.build_house_near(vec2(300.0, 100.0));
        let human = spawn_human(&mut ctx.g, house).unwrap();
        let car = crate::transportation::spawn_parked_vehicle(
            &mut ctx.g,
            VehicleKind::Car,
            vec3(300.0, 100.0, 0.0),
        )
        .unwrap();
        let destination = RouteFixture::sidewalk_at(&ctx, vec3(500.0, 400.0, 0.0));
        let h = &mut ctx.g.world.humans[human];
        // A stale boarding position on the destination sidewalk would
        // incorrectly validate the walk if used instead of the car exit.
        h.trans.pos = destination;
        h.location = Location::Vehicle(car);
        h.router = Router::new(Some(car));
        if let Some(collider) = h.collider.take() {
            ctx.g.write::<TransportGrid>().remove_maintain(collider.0);
        }
        assert!(ctx.g.world.vehicles[car].vehicle.state.is_parked());
        let reserved = Bincode::encode(&*ctx.g.read::<ParkingManagement>()).unwrap();
        let steps = traffic1_plan(&mut ctx, human, destination);
        assert!(steps.is_empty(), "{steps:?}");
        assert!(matches!(
            ctx.g.world.humans[human].router.last_error,
            Some(RouterError::NoWalkingRoute)
        ));
        assert_eq!(
            Bincode::encode(&*ctx.g.read::<ParkingManagement>()).unwrap(),
            reserved,
            "the spot reserved near the destination was released"
        );
    }

    #[test]
    fn get_out_pos_prefers_the_gate_then_a_position_beside_the_car() {
        let (ctx, _human, car, _) = traffic1_owner_with_car_on(100.0, 400.0);
        let cars = &ctx.g.world.vehicles;
        let car_ent = &cars[car];
        let beside = car_ent.trans.pos + car_ent.trans.dir.cross(Vec3::Z) * 2.0;
        // No gate: a position beside the car; no car either: the fallback.
        assert_eq!(Router::get_out_pos(cars, car, None, vec3(9.0, 9.0, 0.0)), beside);
        assert_eq!(
            Router::get_out_pos(cars, VehicleID::default(), None, vec3(9.0, 9.0, 0.0)),
            vec3(9.0, 9.0, 0.0)
        );
        // A site gate wins over the beside-the-car position.
        assert_eq!(
            Router::get_out_pos(cars, car, Some(vec3(1.0, 2.0, 0.0)), vec3(9.0, 9.0, 0.0)),
            vec3(1.0, 2.0, 0.0)
        );
    }

    #[test]
    fn finalsim_a_failed_walk_only_pickup_replans_before_it_cancels() {
        let (mut ctx, human, _car, destination) = traffic1_owner_with_car_on(100.0, 400.0);
        let dest = Destination::Outside(destination);
        {
            let h = &mut ctx.g.world.humans[human];
            h.household.carried.insert(ItemID::new("goods"), 1);
            h.router.walk_only_pickup = true;
            h.router.cur_dest = Some(dest);
            h.router.target_dest = Some(dest);
            h.router.steps = vec![RoutingStep::WalkTo(destination)];
            h.decision.wait = 0;
        }
        // A walk-only errand pickup whose walk cannot complete must not die at
        // activation: the routing pass replans the trip with every mode before
        // anything cancels (PI-COMPAT-P1.2, pre-fallback HIGH-1 behaviour).
        // cancel_route drops the trip silently; reset_dest leaves it for the
        // replan.
        let (world, resources) = ctx.g.world_res();
        routing_update_system(world, resources);
        let h = &ctx.g.world.humans[human];
        assert_eq!(h.router.target_dest, Some(dest));
        assert_eq!(h.router.cur_dest, None);

        let mut resumed: crate::Simulation =
            Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        for sim in [&mut ctx.g, &mut resumed] {
            let (world, resources) = sim.world_res();
            routing_changed_system(world, resources);
            let h = &world.humans[human];
            assert!(h.router.target_dest.is_none());
            assert!(h.router.steps.is_empty());
            assert!(matches!(
                h.router.last_error,
                Some(RouterError::NoWalkingRoute)
            ));
        }
        assert_eq!(ctx.g.hashes(), resumed.hashes());
    }

    #[test]
    fn p12_final_walk_from_a_reachable_curb_must_reach_the_door() {
        use crate::map::{LanePatternBuilder, ProjectFilter};
        let (mut ctx, human, car, _) = traffic1_owner_with_car_on(100.0, 400.0);
        {
            let mut map = ctx.g.map_mut();
            let from = map.project(vec3(100.0, 175.0, 0.0), 0.0, ProjectFilter::ALL);
            let to = map.project(vec3(900.0, 175.0, 0.0), 0.0, ProjectFilter::ALL);
            map.make_connection(
                from,
                to,
                None,
                &LanePatternBuilder::new().parking(false).build(),
            )
            .unwrap();
        }
        // The curb search can follow a vehicle-only link onto the lower
        // street, but walking back across that link is impossible.
        {
            let mut map = ctx.g.map_mut();
            let from = map.project(vec3(350.0, 100.0, 0.0), 0.0, ProjectFilter::ALL);
            let to = map.project(vec3(350.0, 175.0, 0.0), 0.0, ProjectFilter::ALL);
            let pattern = LanePatternBuilder::new()
                .sidewalks(false)
                .parking(false)
                .build();
            map.make_connection(from, to, None, &pattern).unwrap();
        }
        let dest = RouteFixture::sidewalk_at(&ctx, vec3(500.0, 175.0, 0.0));
        {
            let map = ctx.g.map();
            let mut parking = ctx.g.write::<ParkingManagement>();
            let spot = parking
                .reserve_near_radius(dest, &map, PERSONAL_CAR_ACCESS_RADIUS)
                .unwrap();
            let exit = spot.get(&map.parking).unwrap().trans;
            assert!(can_drive(
                &map,
                ctx.g.world.vehicles[car].trans.pos,
                spot.park_pos(&map).unwrap()
            ));
            assert!(
                walking_route_distance(&map, exit.pos + exit.dir.cross(Vec3::Z) * 2.0, dest)
                    .is_none()
            );
            parking.free(spot);
        }
        let reserved = Bincode::encode(&*ctx.g.read::<ParkingManagement>()).unwrap();
        let steps = traffic1_plan(&mut ctx, human, dest);
        assert!(steps.is_empty(), "{steps:?}");
        assert!(ctx.g.world.vehicles[car].vehicle.state.is_parked());
        assert!(matches!(
            ctx.g.world.humans[human].router.last_error,
            Some(RouterError::NoWalkingRoute)
        ));
        assert_eq!(
            reserved,
            Bincode::encode(&*ctx.g.read::<ParkingManagement>()).unwrap()
        );
    }

    #[test]
    fn p12_repaired_access_clears_the_saved_failure() {
        let (mut ctx, human, _, dest) = traffic1_owner_with_car_on(100.0, 400.0);
        assert!(traffic1_plan(&mut ctx, human, dest).is_empty());
        ctx.g = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        ctx.build_roads(&[vec3(900.0, 100.0, 0.0), vec3(900.0, 400.0, 0.0)]);
        let steps = traffic1_plan(&mut ctx, human, dest);
        assert!(mse_drives(&steps));
        assert!(ctx.g.world.humans[human].router.last_error.is_none());
        let mut parking = ctx.g.write::<ParkingManagement>();
        for step in steps {
            if let RoutingStep::Park(_, Some(reservation)) = step {
                parking.free(reservation);
            }
        }
    }

    #[test]
    fn p12_no_parking_cannot_commit_a_disconnected_walk() {
        let (mut ctx, human, car, destination) = traffic1_owner_with_car_on(100.0, 400.0);
        let mut held = Vec::new();
        {
            let map = ctx.g.map();
            let mut parking = ctx.g.write::<ParkingManagement>();
            while let Ok(spot) =
                parking.reserve_near_radius(destination, &map, PERSONAL_CAR_ACCESS_RADIUS)
            {
                held.push(spot);
            }
        }
        assert!(!held.is_empty());
        let steps = traffic1_plan(&mut ctx, human, destination);
        assert!(steps.is_empty(), "{steps:?}");
        assert!(ctx.g.world.vehicles[car].vehicle.state.is_parked());
        assert!(matches!(
            ctx.g.world.humans[human].router.last_error,
            Some(RouterError::NoWalkingRoute)
        ));
        for spot in held {
            ctx.g.write::<ParkingManagement>().free(spot);
        }
    }

    #[test]
    fn routing_fix_full_curbs_keep_the_slower_ride() {
        for running in [false, true] {
            let ctx = TestCtx::new();
            for y in [100., 400.] {
                ctx.build_roads(&[vec3(100., y, 0.), vec3(900., y, 0.)]);
            }
            {
                use crate::map::{LanePatternBuilder, ProjectFilter};
                let mut m = ctx.g.map_mut();
                let a = m.project(vec3(500., 100., 0.), 0., ProjectFilter::ALL);
                let b = m.project(vec3(500., 400., 0.), 0., ProjectFilter::ALL);
                m.make_connection(
                    a,
                    b,
                    None,
                    &LanePatternBuilder::new()
                        .sidewalks(false)
                        .parking(false)
                        .build(),
                );
            }
            let mut f = RouteFixture::serving(ctx, |ctx, _| {
                RouteFixture::sidewalk_at(ctx, vec3(700., 400., 0.))
            });
            let sim = &mut f.ctx.g;
            let car = crate::transportation::spawn_parked_vehicle(sim, VehicleKind::Car, f.origin)
                .unwrap();
            let start = sim.world.vehicles[car].trans.pos;
            assert!(can_drive(&sim.map(), start, f.destination));
            assert!(!walk_exists(&sim.map(), f.origin, f.destination));
            sim.world.edit_human(f.human, |h| {
                h.router = Router::new(Some(car));
                h.location = Location::Vehicle(car);
                h.router.go_to(Destination::Outside(f.destination));
            });
            sim.write::<Transit>().lines[f.line].suspended = !running;
            let mut copy: crate::Simulation =
                Bincode::decode(&Bincode::encode(sim).unwrap()).unwrap();
            for sim in [sim, &mut copy] {
                let (world, res) = sim.world_res();
                let mut holds = Vec::new();
                while let Ok(spot) = res.write::<ParkingManagement>().reserve_near_radius(
                    f.destination,
                    &res.read(),
                    PERSONAL_CAR_ACCESS_RADIUS,
                ) {
                    holds.push(spot);
                }
                assert!(!holds.is_empty());
                routing_changed(world, res, |_, _| Some(50_000));
                let r = &world.humans[f.human].router;
                assert_eq!(
                    r.steps
                        .iter()
                        .any(|s| matches!(s, RoutingStep::RideTransit { .. })),
                    running,
                    "{:?}",
                    r.steps
                );
                assert_eq!(
                    matches!(r.last_error, Some(RouterError::NoWalkingRoute)),
                    !running
                );
                assert!(!r.has_reserved_spot(|_| true));
                for spot in holds {
                    res.write::<ParkingManagement>().free(spot);
                }
            }
            assert_eq!(f.ctx.g.hashes(), copy.hashes());
        }
    }

    #[test]
    fn routing_fix_unreachable_curb_pickup_cannot_hold_property_bay() {
        let (mut ctx, human, car, _) = traffic1_owner_with_car_on(400., 400.);
        let lot = {
            let map = ctx.g.map();
            map.lots()
                .values()
                .filter(|lot| !crate::map::Lot::footprint_obstructed(&map, lot.shape, false))
                .min_by_key(|lot| lot.shape.center().distance2(vec2(650., 435.)) as i32)
                .unwrap()
                .id
        };
        let site = ctx
            .g
            .place_zoned_growable(
                lot,
                crate::map::ZoneCell {
                    kind: crate::map::ZoneKind::Commercial,
                    density: crate::map::Density::Low,
                },
            )
            .unwrap()
            .building;
        assert!(ctx
            .g
            .read::<DrivewayTraffic>()
            .properties
            .arrival_target(site, car, None)
            .is_some());
        let start = RouteFixture::sidewalk_at(&ctx, vec3(300., 100., 0.));
        ctx.g.world.edit_human(human, |h| {
            h.trans.pos = start;
            h.work = Some(Work::new(site, WorkKind::Worker, 0.));
            h.router.go_to_work(site, None);
        });
        let mut copy: crate::Simulation =
            Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        for sim in [&mut ctx.g, &mut copy] {
            let (world, res) = sim.world_res();
            for _ in 0..10 {
                routing_changed_system(world, res);
                assert!(!res
                    .read::<DrivewayTraffic>()
                    .properties
                    .has_arrival(car, site, human));
            }
            let r = &world.humans[human].router;
            assert!(
                matches!(r.last_error, Some(RouterError::NoWalkingRoute)),
                "{:?}",
                r.steps
            );
            assert!(!r.has_reserved_spot(|_| true));
        }
        assert_eq!(ctx.g.hashes(), copy.hashes());
    }

    #[test]
    fn routing_fix_stranded_driver_finishes_after_parking_checkpoint() {
        let (mut ctx, human, car, destination) = traffic1_stranded_driver();
        ctx.g.world.humans[human]
            .router
            .go_to(Destination::Outside(destination));
        assert!((0..100).any(|_| {
            parkfix_tick(&mut ctx, human);
            matches!(
                ctx.g.world.vehicles[car].vehicle.state,
                VehicleState::RoadToPark(..)
            )
        }));
        let mut copy: crate::Simulation =
            Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        let mut schedule = crate::Simulation::schedule();
        for _ in 0..500 {
            parkfix_tick(&mut ctx, human);
            copy.world.humans[human].decision.wait = u8::MAX;
            copy.tick(&mut schedule, []);
            if ctx.g.world.humans[human].router.last_error.is_some() {
                break;
            }
        }
        assert_eq!(ctx.g.hashes(), copy.hashes());
        let h = &ctx.g.world.humans[human];
        assert!(ctx.g.world.vehicles[car].vehicle.state.is_parked());
        assert!(matches!(
            h.router.last_error,
            Some(RouterError::NoWalkingRoute)
        ));
        assert!(h.router.target_dest.is_none() && !h.router.has_route_step());
        assert!(!h.router.has_reserved_spot(|_| true));
    }

    #[test]
    fn routing_fix_carless_commute_ends_after_failed_walk() {
        let (mut ctx, human, _, destination) = traffic1_owner_with_car_on(100., 400.);
        ctx.g.world.edit_human(human, |h| {
            h.router = Router::new(None);
            h.router
                .go_to_for(Destination::Outside(destination), TripPurpose::Work);
        });
        parkfix_tick(&mut ctx, human);
        let mut copy: crate::Simulation =
            Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        let mut schedule = crate::Simulation::schedule();
        for _ in 0..30 {
            parkfix_tick(&mut ctx, human);
            copy.world.humans[human].decision.wait = u8::MAX;
            copy.tick(&mut schedule, []);
        }
        assert_eq!(ctx.g.hashes(), copy.hashes());
        let r = &ctx.g.world.humans[human].router;
        assert!(r.target_dest.is_none() && !r.has_route_step());
        assert!(matches!(r.last_error, Some(RouterError::NoWalkingRoute)));
    }

    #[test]
    fn routing_fix_expired_exit_does_not_restart_the_search() {
        let (mut ctx, human, car, destination) = mse_driveway_owner();
        let from = ctx
            .g
            .read::<DrivewayTraffic>()
            .properties
            .pedestrian_gate(car)
            .unwrap_or_else(|| curb_exit(ctx.g.world.vehicles[car].trans));
        let dest = Destination::Outside(destination);
        let h = &mut ctx.g.world.humans[human];
        h.location = Location::Vehicle(car);
        h.router.go_to(dest);
        let mut budget = PropertyBudget::new(Tick(0), None);
        budget.expires = Tick(0);
        budget.deferred = Some(ParkingSearchStage::Fallback(from, destination, None));
        ctx.g
            .write::<DrivewayTraffic>()
            .properties
            .suspend_search(human, budget.suspend(dest, Some(car)).unwrap());
        let mut copy: crate::Simulation =
            Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        for sim in [&mut ctx.g, &mut copy] {
            let (world, res) = sim.world_res();
            routing_changed_system(world, res);
            let r = &world.humans[human].router;
            assert!(r.target_dest.is_none() && !r.has_route_step());
            assert!(!res.read::<DrivewayTraffic>().properties.has_search(human));
        }
        assert_eq!(ctx.g.hashes(), copy.hashes());
    }

    #[test]
    fn routing_fix_saved_exit_with_live_frontier() {
        let (mut ctx, human, car, destination) = traffic1_owner_with_car_on(100., 400.);
        let from = curb_exit(ctx.g.world.vehicles[car].trans);
        let target = Destination::Outside(destination);
        let h = &mut ctx.g.world.humans[human];
        h.location = Location::Vehicle(car);
        h.router.go_to(target);
        if let Some(collider) = h.collider.take() {
            ctx.g.write::<TransportGrid>().remove_maintain(collider.0);
        }
        let mut budget = PropertyBudget::new(Tick(0), None);
        budget.work = 1;
        let mut search = None;
        assert!(Itinerary::route_with_work(
            Tick(0),
            from,
            None,
            ItineraryTarget::Position(destination),
            &ctx.g.map(),
            PathKind::Pedestrian,
            &mut search,
            &mut budget.work
        )
        .is_pending());
        let search = ExitSearch {
            revision: ctx.g.map().directed_route_revision(),
            frontier: search.unwrap(),
        };
        budget.defer(ParkingSearchStage::Fallback(
            from,
            destination,
            Some(Box::new(search)),
        ));
        let pending = budget.suspend(target, Some(car)).unwrap();
        assert_eq!(
            pending.work_left,
            PROPERTY_WORK_PER_INTENT - PROPERTY_WORK_PER_SLICE
        );
        ctx.g
            .write::<DrivewayTraffic>()
            .properties
            .suspend_search(human, pending);
        let mut copy: crate::Simulation =
            Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        assert_eq!(ctx.g.hashes(), copy.hashes());
        for sim in [&mut ctx.g, &mut copy] {
            let (world, res) = sim.world_res();
            routing_changed_system(world, res);
            let r = &world.humans[human].router;
            assert!(matches!(r.last_error, Some(RouterError::NoWalkingRoute)));
            assert!(!r.has_reserved_spot(|_| true));
            assert!(!res.read::<DrivewayTraffic>().properties.has_search(human));
        }
        assert_eq!(ctx.g.hashes(), copy.hashes());
    }

    #[test]
    fn fire2_parked_owner_can_leave_for_running_transit() {
        for running in [false, true] {
            let ctx = TestCtx::new();
            for y in [100.0, 400.0] {
                ctx.build_roads(&[vec3(100.0, y, 0.0), vec3(900.0, y, 0.0)]);
            }
            let mut f = RouteFixture::serving(ctx, |ctx, _| {
                RouteFixture::sidewalk_at(ctx, vec3(700.0, 400.0, 0.0))
            });
            let car = crate::transportation::spawn_parked_vehicle(
                &mut f.ctx.g,
                VehicleKind::Car,
                f.origin,
            )
            .unwrap();
            let h = &mut f.ctx.g.world.humans[f.human];
            h.router = Router::new(Some(car));
            h.location = Location::Vehicle(car);
            h.trans.pos = f.destination;
            if let Some(collider) = h.collider.take() {
                f.ctx.g.write::<TransportGrid>().remove_maintain(collider.0);
            }
            f.ctx.g.write::<Transit>().lines[f.line].suspended = !running;
            let reserved = Bincode::encode(&*f.ctx.g.read::<ParkingManagement>()).unwrap();
            let steps = f.plan(400);
            if running {
                assert!(
                    matches!(steps.last(), Some(RoutingStep::GetOutVehicle(v)) if *v == car),
                    "{steps:?}"
                );
                assert!(steps
                    .iter()
                    .any(|s| matches!(s, RoutingStep::RideTransit { .. })));
            } else {
                assert!(steps.is_empty());
                let router = &f.ctx.g.world.humans[f.human].router;
                assert!(matches!(
                    router.last_error,
                    Some(RouterError::NoWalkingRoute)
                ));
                assert!(router.target_dest.is_none() && router.cur_dest.is_none());
            }
            assert_eq!(
                reserved,
                Bincode::encode(&*f.ctx.g.read::<ParkingManagement>()).unwrap()
            );
            assert!(f.ctx.g.world.vehicles[car].vehicle.state.is_parked());
            let mut resumed: crate::Simulation =
                Bincode::decode(&Bincode::encode(&f.ctx.g).unwrap()).unwrap();
            assert_eq!(f.ctx.g.hashes(), resumed.hashes());
            for sim in [&mut f.ctx.g, &mut resumed] {
                if !running {
                    assert!(matches!(
                        sim.world.humans[f.human].router.last_error,
                        Some(RouterError::NoWalkingRoute)
                    ));
                    sim.write::<Transit>().lines[f.line].suspended = false;
                    let (world, resources) = sim.world_res();
                    world.humans[f.human]
                        .router
                        .go_to(Destination::Outside(f.destination));
                    routing_changed(world, resources, |_, _| Some(400));
                }
                let (world, resources) = sim.world_res();
                routing_update_system(world, resources);
                crate::utils::scheduler::drain_commands(sim);
                assert_eq!(sim.world.humans[f.human].location, Location::Outside);
                assert!(sim.world.humans[f.human].router.last_error.is_none());
            }
            assert_eq!(f.ctx.g.hashes(), resumed.hashes());
        }
    }

    #[test]
    fn p12_failed_walk_replans_with_live_service_only() {
        for running in [false, true] {
            let ctx = TestCtx::new();
            for y in [100.0, 400.0] {
                ctx.build_roads(&[vec3(100.0, y, 0.0), vec3(900.0, y, 0.0)]);
            }
            let mut f = RouteFixture::serving(ctx, |ctx, _| {
                RouteFixture::sidewalk_at(ctx, vec3(700.0, 400.0, 0.0))
            });
            if !running {
                f.ctx.g.write::<Transit>().runs.clear();
            }
            let h = &mut f.ctx.g.world.humans[f.human];
            h.router.walk_only_pickup = true;
            h.household.carried.insert(ItemID::new("bread"), 1);
            h.router.go_to(Destination::Outside(f.destination));
            h.router.cur_dest = h.router.target_dest;
            h.router.steps.push(RoutingStep::WalkTo(f.destination));
            let (world, resources) = f.ctx.g.world_res();
            routing_update_system(world, resources);
            assert!(world.humans[f.human].router.cur_dest.is_none());
            if running {
                f.assert_ride(400);
            } else {
                assert!(f.plan(400).is_empty());
                assert!(matches!(
                    f.ctx.g.world.humans[f.human].router.last_error,
                    Some(RouterError::NoWalkingRoute)
                ));
            }
        }
    }

    #[test]
    fn p12_cannot_board_a_car_across_a_gap() {
        let (mut ctx, human, _car, destination) = traffic1_owner_with_car_on(400.0, 400.0);
        let start = RouteFixture::sidewalk_at(&ctx, vec3(300.0, 100.0, 0.0));
        ctx.g.world.humans[human].trans.pos = start;
        let reserved = Bincode::encode(&*ctx.g.read::<ParkingManagement>()).unwrap();
        let steps = traffic1_plan(&mut ctx, human, destination);
        assert!(steps.is_empty(), "{steps:?}");
        assert!(matches!(
            ctx.g.world.humans[human].router.last_error,
            Some(RouterError::NoWalkingRoute)
        ));
        assert_eq!(
            reserved,
            Bincode::encode(&*ctx.g.read::<ParkingManagement>()).unwrap()
        );
    }

    #[test]
    fn perf6_a_waiting_driver_checks_its_road_again_only_after_a_lane_change() {
        let (mut ctx, human, car, destination) = traffic1_stranded_driver();
        // A connector between both roads makes the destination reachable by car.
        ctx.build_roads(&[vec3(900.0, 100.0, 0.0), vec3(900.0, 400.0, 0.0)]);
        let connector = ctx
            .g
            .map()
            .roads()
            .iter()
            .find(|(_, road)| {
                [road.points.first(), road.points.last()]
                    == [vec3(900.0, 100.0, 0.3), vec3(900.0, 400.0, 0.3)]
            })
            .map(|(id, _)| id)
            .unwrap();
        let park_pos = destination - Vec3::Y * 6.0;
        ctx.g.world.vehicles[car].it = Itinerary::wait_for_reroute(PathKind::Vehicle, park_pos);
        ctx.g.world.humans[human].router.set_test_route(
            Destination::Outside(destination),
            vec![
                RoutingStep::DriveTo(car, park_pos),
                RoutingStep::Park(car, None),
                RoutingStep::GetOutVehicle(car),
                RoutingStep::WalkTo(destination),
            ],
        );
        // The trip is planned again from scratch once its destination is reset.
        let driving = |ctx: &TestCtx| {
            let router = &ctx.g.world.humans[human].router;
            matches!(router.cur_step, Some(RoutingStep::DriveTo(..))) && router.cur_dest.is_some()
        };

        CAN_DRIVE_CHECKS.set(0);
        for _ in 0..5 {
            let (world, resources) = ctx.g.world_res();
            routing_update_system(world, resources);
            assert!(driving(&ctx), "the car can still reach its spot");
        }
        assert_eq!(
            CAN_DRIVE_CHECKS.get(),
            1,
            "the unchanged road is checked once"
        );

        ctx.g.map_mut().remove_road(connector);
        let (world, resources) = ctx.g.world_res();
        routing_update_system(world, resources);
        assert_eq!(
            CAN_DRIVE_CHECKS.get(),
            2,
            "a lane change checks the road again"
        );
        assert!(
            !driving(&ctx),
            "the drive that lost its road is planned again"
        );
        let (world, resources) = ctx.g.world_res();
        routing_changed(world, resources, |_, _| None);
        let steps = std::mem::take(&mut world.humans[human].router.steps);
        assert_parks_and_walks(&steps, car, destination);
    }

    /// An owner at home whose car stands in the house's driveway. The property search budget of
    /// the trip is already spent, so only the curb is left to try.
    fn mse_driveway_owner() -> (TestCtx, HumanID, VehicleID, Vec3) {
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(900.0, 100.0, 0.0)]);
        let lot = {
            let map = ctx.g.map();
            map.lots()
                .values()
                .filter(|lot| !crate::map::Lot::footprint_obstructed(&map, lot.shape, false))
                .min_by_key(|lot| lot.shape.center().distance2(vec2(300.0, 135.0)) as i32)
                .unwrap()
                .id
        };
        let house = ctx
            .g
            .place_zoned_growable(
                lot,
                crate::map::ZoneCell {
                    kind: crate::map::ZoneKind::Residential,
                    density: crate::map::Density::Low,
                },
            )
            .unwrap()
            .building;
        let human = spawn_human(&mut ctx.g, house).unwrap();
        let car = crate::map::building_parking::spawn_at_home(&mut ctx.g, house, human)
            .or_else(|| ctx.g.world.humans[human].router.personal_car)
            .expect("the house has a driveway slot");
        ctx.g.world.humans[human].router = Router::new(Some(car));
        assert!(ctx
            .g
            .read::<DrivewayTraffic>()
            .properties
            .parked_at(car)
            .is_some());
        let destination = RouteFixture::sidewalk_at(&ctx, vec3(550.0, 100.0, 0.0));
        mse_spend_search(&mut ctx, human, car, destination);
        (ctx, human, car, destination)
    }

    /// Hands `human` a property search whose deadline has passed.
    fn mse_spend_search(ctx: &mut TestCtx, human: HumanID, car: VehicleID, destination: Vec3) {
        mse_suspend(ctx, human, car, destination, Tick(0), Vec::new(), ParkingSource::Property);
    }

    fn mse_suspend(
        ctx: &mut TestCtx,
        human: HumanID,
        car: VehicleID,
        destination: Vec3,
        expires: Tick,
        checked: Vec<ParkingCandidate>,
        source: ParkingSource,
    ) {
        let search = PendingPropertySearch {
            target: Destination::Outside(destination),
            car,
            expires,
            work_left: PROPERTY_WORK_PER_INTENT,
            checked,
            pickup: None,
            selection: ParkingSelection {
                source,
                ..ParkingSelection::default()
            },
            stage: ParkingSearchStage::Selection,
        };
        ctx.g
            .write::<DrivewayTraffic>()
            .properties
            .suspend_search(human, search);
    }

    /// Plans the trip, resuming the owner's search over as many ticks as it takes. Returns the
    /// steps and how many planning passes it needed.
    fn mse_plan(ctx: &mut TestCtx, human: HumanID, destination: Vec3) -> (Vec<RoutingStep>, usize) {
        ctx.g.world.humans[human]
            .router
            .go_to(Destination::Outside(destination));
        for pass in 1..=8 {
            let (world, resources) = ctx.g.world_res();
            routing_changed(world, resources, |_, _| None);
            let steps = std::mem::take(&mut world.humans[human].router.steps);
            if !steps.is_empty() {
                return (steps, pass);
            }
        }
        panic!(
            "no plan after 8 passes: {:?}",
            ctx.g.world.humans[human].router.last_error
        );
    }

    fn mse_drives(steps: &[RoutingStep]) -> bool {
        steps.iter().any(|step| {
            matches!(
                step,
                RoutingStep::DriveTo(..) | RoutingStep::DriveProperty(..)
            )
        })
    }

    #[test]
    fn fire2_road_to_park_waits_for_the_actual_exit() {
        let (mut ctx, human, car, destination) = traffic1_stranded_driver();
        let pos = ctx.g.world.vehicles[car].trans.pos;
        {
            let (world, res) = ctx.g.world_res();
            let map = res.read::<Map>();
            let mut parking = res.write::<ParkingManagement>();
            let spot = parking.reserve_near(pos, &map).unwrap();
            let trans = spot.get(&map.parking).unwrap().trans;
            world.vehicles[car].begin_parking(car, trans, spot, &mut parking);
            world.humans[human]
                .router
                .go_to(Destination::Outside(destination));
        }
        let (world, resources) = ctx.g.world_res();
        routing_changed(world, resources, |_, _| None);
        let router = &world.humans[human].router;
        assert_eq!(router.target_dest, Some(Destination::Outside(destination)));
        assert!(router.last_error.is_none() && router.steps.is_empty());
        let mut resumed: crate::Simulation =
            Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        let mut schedule = crate::Simulation::schedule();
        for _ in 0..500 {
            parkfix_tick(&mut ctx, human);
            resumed.world.humans[human].decision.wait = u8::MAX;
            resumed.tick(&mut schedule, []);
            if ctx.g.world.humans[human].router.last_error.is_some() {
                break;
            }
        }
        assert!(ctx.g.world.vehicles[car].vehicle.state.is_parked());
        assert!(matches!(
            ctx.g.world.humans[human].router.last_error,
            Some(RouterError::NoWalkingRoute)
        ));
        assert_eq!(ctx.g.hashes(), resumed.hashes());
    }

    #[test]
    fn fire2_saved_exit_search_resumes_before_trying_another_bay() {
        let (mut ctx, human, car, destination) = mse_driveway_owner();
        let from = ctx
            .g
            .read::<DrivewayTraffic>()
            .properties
            .pedestrian_gate(car)
            .unwrap_or_else(|| curb_exit(ctx.g.world.vehicles[car].trans));
        let target = Destination::Outside(destination);
        let h = &mut ctx.g.world.humans[human];
        h.location = Location::Vehicle(car);
        h.router.go_to(target);
        if let Some(collider) = h.collider.take() {
            ctx.g.write::<TransportGrid>().remove_maintain(collider.0);
        }
        // The last candidate consumed the slice. The next pass must
        // resume the walk even though a bay is available again.
        let mut budget = PropertyBudget::new(Tick(0), None);
        budget.deferred = Some(ParkingSearchStage::Fallback(from, destination, None));
        ctx.g.write::<DrivewayTraffic>().properties.suspend_search(
            human,
            budget.suspend(target, Some(car)).unwrap(),
        );
        let mut resumed: crate::Simulation =
            Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        let parking = Bincode::encode(&*ctx.g.read::<ParkingManagement>()).unwrap();
        for sim in [&mut ctx.g, &mut resumed] {
            let (world, res) = sim.world_res();
            routing_changed(world, res, |_, _| None);
            assert!(matches!(
                world.humans[human].router.steps.as_slice(),
                [RoutingStep::WalkFromParking(start, end, _), RoutingStep::GetOutVehicle(v)]
                    if *start == from && *end == destination && *v == car
            ));
            assert!(!res.read::<DrivewayTraffic>().properties.has_search(human));
            assert_eq!(Bincode::encode(&*res.read::<ParkingManagement>()).unwrap(), parking);
        }
        assert_eq!(ctx.g.hashes(), resumed.hashes());
    }

    #[test]
    fn fire2_driveway_gate_cannot_reach_the_boarding_side() {
        let (mut ctx, human, car, _) = mse_driveway_owner();
        ctx.build_roads(&[vec3(100.0, 400.0, 0.0), vec3(900.0, 400.0, 0.0)]);
        let destination = RouteFixture::sidewalk_at(&ctx, vec3(500.0, 400.0, 0.0));
        let h = &mut ctx.g.world.humans[human];
        h.location = Location::Vehicle(car);
        h.trans.pos = destination;
        if let Some(collider) = h.collider.take() {
            ctx.g.write::<TransportGrid>().remove_maintain(collider.0);
        }
        let home = ctx.g.world.humans[human].home.house;
        ctx.g.world.humans[human]
            .router
            .go_to(Destination::Outside(destination));
        for _ in 0..8 {
            let (world, res) = ctx.g.world_res();
            routing_changed(world, res, |_, _| None);
            if world.humans[human].router.target_dest.is_none() {
                break;
            }
        }
        let router = &ctx.g.world.humans[human].router;
        assert!(matches!(
            router.last_error,
            Some(RouterError::NoWalkingRoute)
        ));
        assert!(
            router.steps.is_empty() && router.target_dest.is_none() && router.cur_dest.is_none()
        );
        assert_eq!(
            ctx.g.read::<DrivewayTraffic>().properties.parked_at(car),
            Some(home)
        );
    }

    #[test]
    fn fire2_driveway_fallback_executes_the_validated_walk() {
        let (mut ctx, human, car, _) = mse_driveway_owner();
        let gate = ctx
            .g
            .read::<DrivewayTraffic>()
            .properties
            .pedestrian_gate(car)
            .unwrap_or_else(|| curb_exit(ctx.g.world.vehicles[car].trans));
        let destination = RouteFixture::sidewalk_at(&ctx, gate + Vec3::X * 90.0);
        mse_spend_search(&mut ctx, human, car, destination);
        let h = &mut ctx.g.world.humans[human];
        h.location = Location::Vehicle(car);
        h.trans.pos = vec3(500.0, 400.0, 0.0);
        if let Some(collider) = h.collider.take() {
            ctx.g.write::<TransportGrid>().remove_maintain(collider.0);
        }
        mse_fill_curbs(&mut ctx, destination, 400.0);
        let steps = mse_plan(&mut ctx, human, destination).0;
        assert!(matches!(steps.last(), Some(RoutingStep::GetOutVehicle(v)) if *v == car));
        assert_parking_walk_arrival(&mut ctx, human, steps, gate, destination);
    }

    fn assert_parking_walk_arrival(
        ctx: &mut TestCtx,
        human: HumanID,
        steps: Vec<RoutingStep>,
        gate: Vec3,
        destination: Vec3,
    ) {
        ctx.g.world.humans[human].router.steps = steps;
        let mut resumed: crate::Simulation =
            Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        for sim in [&mut ctx.g, &mut resumed] {
            for _ in 0..2 {
                let (world, resources) = sim.world_res();
                routing_update_system(world, resources);
                crate::utils::scheduler::drain_commands(sim);
            }
            let h = &sim.world.humans[human];
            assert_eq!(h.location, Location::Outside);
            assert_eq!(h.trans.pos, gate);
            assert!(
                !h.it.is_none_or_wait() && h.it.is_wait_for_reroute().is_none(),
                "the validated walk should start immediately"
            );
        }
        let mut schedule = crate::Simulation::schedule();
        // A one-way block can require walking to the far crossing
        // before turning back along the destination sidewalk.
        let metres = walking_route_distance(&ctx.g.map(), gate, destination).unwrap();
        let speed = ctx.g.world.humans[human].pedestrian.walking_speed;
        let walk_ticks = (metres / (speed * prototypes::DELTA)).ceil() as usize;
        for _ in 0..walk_ticks + 5_000 {
            parkfix_tick(ctx, human);
            resumed.world.humans[human].decision.wait = u8::MAX;
            resumed.tick(&mut schedule, []);
            if ctx.g.world.humans[human]
                .trans
                .pos
                .is_close(destination, 1.0)
            {
                break;
            }
        }
        assert!(ctx.g.world.humans[human].trans.pos.is_close(destination, 1.0));
        assert_eq!(ctx.g.hashes(), resumed.hashes());
    }

    #[test]
    fn mse_an_owner_whose_property_search_ran_out_drives_to_a_free_curb() {
        let (mut ctx, human, _, destination) = mse_driveway_owner();
        let steps = mse_plan(&mut ctx, human, destination).0;
        assert!(mse_drives(&steps), "walked although the curb is free: {steps:?}");
    }

    #[test]
    fn mse_an_owner_walks_when_no_curb_is_free() {
        let (mut ctx, human, _, destination) = mse_driveway_owner();
        {
            let map = ctx.g.map();
            let mut parking = ctx.g.write::<ParkingManagement>();
            while let Ok(spot) = parking.reserve_near_radius(destination, &map, 400.0) {
                std::mem::forget(spot);
            }
        }
        let steps = mse_plan(&mut ctx, human, destination).0;
        assert!(!mse_drives(&steps), "{steps:?}");
        assert!(
            matches!(steps.first(), Some(RoutingStep::WalkTo(end)) if *end == destination),
            "{steps:?}"
        );
    }

    #[test]
    fn mse_a_carless_resident_still_walks() {
        let (mut ctx, human, _, destination) = mse_driveway_owner();
        ctx.g.world.humans[human].router = Router::new(None);
        let steps = mse_plan(&mut ctx, human, destination).0;
        assert!(!mse_drives(&steps), "{steps:?}");
    }

    #[test]
    fn mse_the_rescued_trip_counts_as_a_car_trip() {
        let (mut ctx, human, _, destination) = mse_driveway_owner();
        ctx.g.world.humans[human]
            .router
            .go_to(Destination::Outside(destination));
        let before = ctx.g.read::<crate::economy::TripStats>().car.completed;
        let arrived = (0..6000).any(|_| {
            parkfix_tick(&mut ctx, human);
            ctx.g.read::<crate::economy::TripStats>().car.completed > before
        });
        assert!(
            arrived,
            "no car trip completed: {:?} {:?} {:?}",
            ctx.g.world.humans[human].location,
            ctx.g.world.humans[human].router.cur_step(),
            ctx.g.world.humans[human].router.last_error,
        );
    }

    fn mse_work() -> crate::diagnostics::BenchmarkWork {
        crate::diagnostics::end_benchmark_work()
    }

    #[test]
    fn mse_the_rescue_is_counted_once_and_the_walk_not_at_all() {
        let (mut ctx, human, _, destination) = mse_driveway_owner();
        crate::diagnostics::begin_benchmark_work();
        let steps = mse_plan(&mut ctx, human, destination).0;
        let work = mse_work();
        assert!(mse_drives(&steps), "{steps:?}");
        assert_eq!(work.property_curb_rescues, 1);
        assert_eq!(work.property_walks, 0);
        assert_eq!(work.park_fail_walks, 0);
    }

    #[test]
    fn mse_a_walk_is_not_counted_as_a_rescue() {
        let (mut ctx, human, _, destination) = mse_driveway_owner();
        mse_fill_curbs(&mut ctx, destination, 400.0);
        crate::diagnostics::begin_benchmark_work();
        let steps = mse_plan(&mut ctx, human, destination).0;
        let work = mse_work();
        assert!(!mse_drives(&steps), "{steps:?}");
        assert_eq!(work.property_curb_rescues, 0);
        assert_eq!(work.property_walks, 1);
    }

    /// Takes every free curb bay within `radius` of `near`.
    fn mse_fill_curbs(ctx: &mut TestCtx, near: Vec3, radius: f32) {
        let map = ctx.g.map();
        let mut parking = ctx.g.write::<ParkingManagement>();
        while let Ok(spot) = parking.reserve_near_radius(near, &map, radius) {
            std::mem::forget(spot);
        }
    }

    /// The lookup charges the same lanes and finds the same bay with a warm radius cache as
    /// after a load, where the cache is gone.
    #[test]
    fn mse_a_lookup_is_the_same_before_and_after_a_save() {
        let (mut ctx, _, _, destination) = mse_driveway_owner();
        let map = ctx.g.map();
        let mut parking = ctx.g.write::<ParkingManagement>();
        let mut taken = vec![];
        while let Ok(spot) = parking.reserve_near_radius(destination, &map, NEAR_PARKING_RADIUS) {
            taken.push(spot);
        }
        assert!(!taken.is_empty());
        // Warm: the search above stored its curbs. Free one bay for the lookup to find.
        parking.free(taken.pop().unwrap());
        let mut resumed: ParkingManagement =
            Bincode::decode(&Bincode::encode(&*parking).unwrap()).unwrap();
        let mut look = |parking: &mut ParkingManagement| {
            let mut lanes = RESCUE_NEAR_LANES;
            let spot = parking.peek_near_radius(
                destination,
                &map,
                NEAR_PARKING_RADIUS,
                &mut lanes,
                |_| false,
            );
            (spot, lanes)
        };
        let uninterrupted = look(&mut parking);
        assert!(uninterrupted.0.is_some());
        assert_eq!(uninterrupted, look(&mut resumed));
        std::mem::forget(taken);
    }

    #[test]
    fn mse_a_rescue_shares_the_per_tick_property_work() {
        let (mut ctx, human, _, destination) = mse_driveway_owner();
        ctx.g.world.humans[human]
            .router
            .go_to(Destination::Outside(destination));
        let (world, resources) = ctx.g.world_res();
        routing_changed(world, resources, |_, _| None);
        assert!(
            world.humans[human].router.steps.is_empty(),
            "the rescue was planned in the same tick as the spent search"
        );
        assert!(
            resources.read::<DrivewayTraffic>().properties.has_search(human),
            "the rescue is not kept as a pending search"
        );
    }

    #[test]
    fn mse_the_far_curb_is_tried_when_the_near_curbs_are_taken() {
        let (mut ctx, human, _, destination) = mse_driveway_owner();
        mse_fill_curbs(&mut ctx, destination, NEAR_PARKING_RADIUS);
        let steps = mse_plan(&mut ctx, human, destination).0;
        assert!(mse_drives(&steps), "{steps:?}");
    }

    #[test]
    fn mse_a_curb_parked_owner_with_a_spent_search_is_rescued_too() {
        let (mut ctx, human, car, destination) = traffic1_owner_with_car_on(100.0, 100.0);
        mse_spend_search(&mut ctx, human, car, destination);
        let steps = mse_plan(&mut ctx, human, destination).0;
        assert!(mse_drives(&steps), "{steps:?}");
        assert!(
            steps.iter().any(|step| matches!(step, RoutingStep::Unpark(c) if *c == car)),
            "{steps:?}"
        );
    }

    #[test]
    fn mse_an_owner_in_the_car_with_a_spent_search_is_rescued_too() {
        let (mut ctx, human, car, destination) = traffic1_owner_with_car_on(100.0, 100.0);
        crate::transportation::unpark(&mut ctx.g, car);
        ctx.g.world.humans[human].location = Location::Vehicle(car);
        mse_spend_search(&mut ctx, human, car, destination);
        let steps = mse_plan(&mut ctx, human, destination).0;
        assert!(mse_drives(&steps), "{steps:?}");
    }

    #[test]
    fn mse_a_search_that_used_its_eight_checks_still_gets_the_rescue() {
        let (mut ctx, human, car, destination) = mse_driveway_owner();
        ctx.g.write::<DrivewayTraffic>().properties.take_search(human);
        let spots = {
            let map = ctx.g.map();
            let mut parking = ctx.g.write::<ParkingManagement>();
            let held: Vec<_> = (0..PROPERTY_FEASIBILITY_CHECKS)
                .map(|_| parking.reserve_near_radius(destination, &map, 400.0).unwrap())
                .collect();
            let ids: Vec<_> = held.iter().map(|spot| spot.id()).collect();
            for spot in held {
                parking.free(spot);
            }
            ids
        };
        // Eight other bays were tried and failed. The search is still in date.
        let checked = spots.into_iter().map(ParkingCandidate::Bay).collect();
        mse_suspend(&mut ctx, human, car, destination, Tick(u64::MAX), checked, ParkingSource::Curb);
        crate::diagnostics::begin_benchmark_work();
        let steps = mse_plan(&mut ctx, human, destination).0;
        assert!(mse_drives(&steps), "{steps:?}");
        assert_eq!(mse_work().property_curb_rescues, 1);
    }

    #[test]
    fn mse_a_search_that_ran_through_every_source_gets_the_rescue() {
        let (mut ctx, human, car, destination) = mse_driveway_owner();
        ctx.g.write::<DrivewayTraffic>().properties.take_search(human);
        mse_suspend(&mut ctx, human, car, destination, Tick(u64::MAX), Vec::new(), ParkingSource::Done);
        crate::diagnostics::begin_benchmark_work();
        let steps = mse_plan(&mut ctx, human, destination).0;
        assert!(mse_drives(&steps), "{steps:?}");
        assert_eq!(mse_work().property_curb_rescues, 1);
    }

    #[test]
    fn mse_a_rescue_finds_nothing_on_a_road_with_every_curb_taken() {
        let (mut ctx, human, car, destination) = mse_driveway_owner();
        ctx.g.write::<DrivewayTraffic>().properties.take_search(human);
        mse_fill_curbs(&mut ctx, destination, 400.0);
        mse_suspend(&mut ctx, human, car, destination, Tick(u64::MAX), Vec::new(), ParkingSource::Done);
        let (steps, passes) = mse_plan(&mut ctx, human, destination);
        assert!(!mse_drives(&steps), "{steps:?}");
        assert!(passes <= 3, "the rescue kept the owner waiting for {passes} passes");
    }

    #[test]
    fn mse_a_lookup_leaves_the_curb_free_and_the_search_statistics_alone() {
        let (mut ctx, _, _, destination) = mse_driveway_owner();
        let map = ctx.g.map();
        let road = {
            let lane = map
                .nearest_lane(destination, crate::map::LaneKind::Driving, None)
                .unwrap();
            map.lanes()[lane].parent
        };
        let mut parking = ctx.g.write::<ParkingManagement>();
        assert!(parking.watch_search(&map, road));
        let mut lanes = RESCUE_NEAR_LANES;
        let spot = parking
            .peek_near_radius(destination, &map, NEAR_PARKING_RADIUS, &mut lanes, |_| false)
            .expect("a free curb within 100 m");
        assert!(lanes < RESCUE_NEAR_LANES, "the lookup was not charged");
        assert!(parking.is_curb_open(spot), "the lookup took the bay");
        assert_eq!(parking.search_stats(&map, road).unwrap().attempts, 0);
        let skipped = parking
            .peek_near_radius(destination, &map, NEAR_PARKING_RADIUS, &mut { RESCUE_NEAR_LANES }, |s| s == spot)
            .unwrap();
        assert_ne!(skipped, spot);
        let reserved = parking
            .reserve_near_radius(destination, &map, NEAR_PARKING_RADIUS)
            .unwrap();
        assert_eq!(reserved.id(), spot, "the lookup names the bay a search would take");
        assert_eq!(parking.search_stats(&map, road).unwrap().attempts, 1);
    }

    #[test]
    fn mse_a_lookup_visits_no_more_lanes_than_it_is_given() {
        let (mut ctx, _, _, destination) = mse_driveway_owner();
        let map = ctx.g.map();
        let mut parking = ctx.g.write::<ParkingManagement>();
        let mut none = 0;
        assert!(parking
            .peek_near_radius(destination, &map, PERSONAL_CAR_ACCESS_RADIUS, &mut none, |_| false)
            .is_none());
        assert_eq!(none, 0);
    }

    #[test]
    fn mse_a_rescue_continues_inside_the_slice_that_is_left() {
        let mut budget = PropertyBudget::new(Tick(100), None);
        budget.exhausted = true;
        budget.work = 7;
        budget.checked = vec![ParkingCandidate::Facility(BuildingID::default())];
        budget.start_rescue();
        assert_eq!(budget.work, 7, "the rescue got work beyond the current slice");
        assert_eq!(budget.slice, PROPERTY_WORK_PER_SLICE);
        // Suspending charges the slice's spent work once more: the rescue keeps a whole intent.
        let charged = budget.slice - budget.work;
        assert_eq!(budget.work_left - charged, PROPERTY_WORK_PER_INTENT);
        assert_eq!(budget.expires, Tick(100 + PROPERTY_SEARCH_DEADLINE));
        assert!(!budget.exhausted && budget.checked.is_empty() && budget.rescuing());
    }

    #[test]
    fn mse_a_car_stored_on_an_ineligible_destination_site_stays_there() {
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(900.0, 100.0, 0.0)]);
        let mut house = |x: f32| {
            let lot = {
                let map = ctx.g.map();
                map.lots()
                    .values()
                    .filter(|lot| !crate::map::Lot::footprint_obstructed(&map, lot.shape, false))
                    .min_by_key(|lot| lot.shape.center().distance2(vec2(x, 135.0)) as i32)
                    .unwrap()
                    .id
            };
            let zone = crate::map::ZoneCell {
                kind: crate::map::ZoneKind::Residential,
                density: crate::map::Density::Low,
            };
            ctx.g.place_zoned_growable(lot, zone).unwrap().building
        };
        let (home, other) = (house(300.0), house(700.0));
        let human = spawn_human(&mut ctx.g, home).unwrap();
        // The car is a neighbour's visitor: stored at a house that is not the owner's home, on a
        // trip that is not to work or shopping there, so the site is not eligible for it.
        let car = crate::map::building_parking::spawn_at_home(&mut ctx.g, other, human)
            .expect("the house has a driveway slot");
        ctx.g.world.humans[human].router = Router::new(Some(car));
        let search = PendingPropertySearch {
            target: Destination::Building(other),
            car,
            expires: Tick(0),
            work_left: PROPERTY_WORK_PER_INTENT,
            checked: Vec::new(),
            pickup: None,
            selection: ParkingSelection::default(),
            stage: ParkingSearchStage::Selection,
        };
        ctx.g.write::<DrivewayTraffic>().properties.suspend_search(human, search);
        ctx.g.world.humans[human].router.go_to(Destination::Building(other));
        crate::diagnostics::begin_benchmark_work();
        for _ in 0..4 {
            let (world, resources) = ctx.g.world_res();
            routing_changed(world, resources, |_, _| None);
        }
        let work = mse_work();
        let steps = &ctx.g.world.humans[human].router.steps;
        assert!(!mse_drives(steps), "the car was driven off its own site: {steps:?}");
        assert_eq!(work.property_curb_rescues, 0);
    }

    fn msk_costs(ctx: &TestCtx) -> crate::map_dynamic::mode_choice::ModeCosts {
        ctx.g.read::<crate::map_dynamic::mode_choice::ModeCosts>().clone()
    }

    fn msk_replan(ctx: &mut TestCtx, human: HumanID) -> Vec<RoutingStep> {
        let (world, resources) = ctx.g.world_res();
        world.humans[human].router.reset_dest();
        routing_changed(world, resources, |_, _| None);
        std::mem::take(&mut world.humans[human].router.steps)
    }

    #[test]
    fn msk_a_park_fail_walk_charges_the_destination_cell() {
        let (mut ctx, human, _) = parkfix_driving_owner();
        let destination = RouteFixture::sidewalk_at(&ctx, vec3(850.0, 100.0, 0.0));
        assert!(msk_costs(&ctx).pending.contains_key(&human), "the Car plan was not timed");
        {
            // The bay the plan holds is released by a replan: take everything else first.
            let (world, resources) = ctx.g.world_res();
            let router = &mut world.humans[human].router;
            router.clear_steps(&mut resources.write::<ParkingManagement>());
        }
        mse_fill_curbs(&mut ctx, destination, 400.0);
        crate::diagnostics::begin_benchmark_work();
        let steps = msk_replan(&mut ctx, human);
        let work = mse_work();
        assert_eq!(work.park_fail_walks, 1);
        assert!(!mse_drives(&steps), "{steps:?}");
        let costs = msk_costs(&ctx);
        let cell = crate::map_dynamic::mode_choice::cell_of(
            destination.xy(),
            crate::map_dynamic::mode_choice::OVERHEAD_CELL_M,
        );
        assert_eq!(costs.overhead[&cell].n, 1, "{:?}", costs.overhead);
        assert!(!costs.pending.contains_key(&human));
    }

    #[test]
    fn msk_a_walk_relabel_that_is_not_a_fallback_charges_nothing() {
        let (mut ctx, human, _) = parkfix_driving_owner();
        assert!(msk_costs(&ctx).pending.contains_key(&human), "the Car plan was not timed");
        ctx.g.world.humans[human].router.walk_only_pickup = true;
        let steps = msk_replan(&mut ctx, human);
        assert!(!mse_drives(&steps), "{steps:?}");
        let costs = msk_costs(&ctx);
        assert!(costs.overhead.is_empty(), "{:?}", costs.overhead);
        assert!(costs.pending.contains_key(&human), "the timing is kept until arrival");
    }

    #[test]
    fn msk_a_property_walk_fallback_charges_the_destination_cell() {
        let (mut ctx, human, _, destination) = mse_driveway_owner();
        // The trip was timed as a Car trip when it was first planned.
        let start = crate::map_dynamic::transit::elapsed_ticks(&ctx.g.resources);
        ctx.g.write::<crate::map_dynamic::mode_choice::ModeCosts>().commit_car(
            human,
            start,
            start,
            0,
            crate::map_dynamic::mode_choice::cell_of(
                destination.xy(),
                crate::map_dynamic::mode_choice::OVERHEAD_CELL_M,
            ),
        );
        mse_fill_curbs(&mut ctx, destination, 400.0);
        crate::diagnostics::begin_benchmark_work();
        let steps = mse_plan(&mut ctx, human, destination).0;
        let work = mse_work();
        assert_eq!(work.property_walks, 1);
        assert!(!mse_drives(&steps), "{steps:?}");
        let costs = msk_costs(&ctx);
        assert_eq!(costs.overhead.len(), 1, "{:?}", costs.overhead);
        assert!(!costs.pending.contains_key(&human));
    }

    /// The owner's property search is still in flight when the game is saved: the timing starts
    /// after the load exactly as it does without one.
    #[test]
    fn msk_a_save_with_a_deferred_property_search_resumes_hash_equal() {
        use crate::map_dynamic::mode_choice::ModeCosts;
        let (mut live, human, car, destination) = mse_driveway_owner();
        mse_suspend(
            &mut live,
            human,
            car,
            destination,
            Tick(u64::MAX / 4),
            Vec::new(),
            ParkingSource::Property,
        );
        live.g.world.humans[human]
            .router
            .go_to(Destination::Outside(destination));
        assert!(live.g.read::<DrivewayTraffic>().properties.has_search(human));
        assert!(live.g.read::<ModeCosts>().pending.is_empty());
        let mut resumed: crate::Simulation =
            Bincode::decode(&Bincode::encode(&live.g).unwrap()).unwrap();
        assert_eq!(live.g.hashes(), resumed.hashes());
        assert!(resumed.read::<DrivewayTraffic>().properties.has_search(human));
        let mut schedule = crate::Simulation::schedule();
        let mut timed = false;
        for tick in 0..3000 {
            parkfix_tick(&mut live, human);
            resumed.world.humans[human].decision.wait = u8::MAX;
            resumed.tick(&mut schedule, []);
            assert_eq!(
                live.g.hashes(),
                resumed.hashes(),
                "diverged {tick} ticks after the save"
            );
            timed |= live.g.read::<ModeCosts>().pending.contains_key(&human);
        }
        assert!(timed, "the Car plan was never timed");
        assert_eq!(*live.g.read::<ModeCosts>(), *resumed.read::<ModeCosts>());
    }

    /// The owner drives out to a curb and comes back into their own driveway: the outbound
    /// arrival is a sample, the arrival in the driveway is not.
    #[test]
    fn msk_a_return_into_the_own_driveway_is_not_sampled() {
        use crate::map_dynamic::mode_choice::ModeCosts;
        let (mut ctx, human, car, destination) = mse_driveway_owner();
        let home = ctx.g.world.humans[human].home.house;
        let trips = |ctx: &TestCtx| ctx.g.read::<crate::economy::TripStats>().car.completed;
        let before = trips(&ctx);
        ctx.g.world.humans[human]
            .router
            .go_to(Destination::Outside(destination));
        let out = (0..9000).any(|_| {
            parkfix_tick(&mut ctx, human);
            trips(&ctx) > before
        });
        assert!(out, "the outbound trip never arrived");
        assert_eq!(ctx.g.read::<ModeCosts>().global.n, 1, "the curb arrival is a sample");

        ctx.g.world.humans[human]
            .router
            .go_to_for(Destination::Building(home), TripPurpose::Home);
        let back = (0..9000).any(|_| {
            parkfix_tick(&mut ctx, human);
            trips(&ctx) > before + 1
        });
        assert!(back, "the return trip never arrived");
        assert_eq!(
            ctx.g.read::<DrivewayTraffic>().properties.parked_at(car),
            Some(home),
            "the car did not end in the driveway"
        );
        let costs = msk_costs(&ctx);
        assert_eq!(costs.global.n, 1, "the driveway arrival must not be sampled");
        assert!(costs.pending.is_empty());
    }
}
