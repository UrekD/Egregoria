use std::collections::{BTreeMap, BTreeSet};

use geom::{Transform, Vec3};
use prototypes::{Money, TICKS_PER_REALTIME_SECOND};
use serde::de::{Error, SeqAccess, Visitor};
use serde::{Deserialize, Deserializer, Serialize};

use super::{bounded_map, Berth, LineID, RailTransit, StopID, Transit};
use crate::economy::Government;
use crate::map::{
    spend_water_work, LaneID, LaneKind, Map, PathKind, TramRouteError,
    TraverseDirection, TraverseKind,
};
use crate::map::tram_routes::TramRoutes;
use crate::map_dynamic::Itinerary;
use crate::transportation::tram_grant::TramGrants;
use crate::transportation::{spawn_driving_tram, tram_berth_reached, VehicleKind};
use crate::utils::resources::Resources;
use crate::world_command::Rejection;
use crate::{Simulation, VehicleEnt, VehicleID};

// Opt in at build time for native development and screenshots. Stock builds omit this setting.
pub(crate) const TRAM_ENABLED: bool = match option_env!("EGREGORIA_DEV_TRAMS") {
    Some(value) => matches!(value.as_bytes(), b"1"),
    None => false,
};
pub const MAX_TRAM_STOPS: usize = 256;
pub const MAX_TRAM_LINES: usize = 64;
pub const MAX_TRAM_RUNS: usize = MAX_TRAM_LINES * 10;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ServiceMode {
    Bus,
    Tram,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LineMode {
    Bus,
    Tram,
    Rail,
}

#[derive(Clone, Copy, Debug)]
pub struct ModeSpec {
    pub capacity: u16,
    pub speed: f32,
    pub dwell_ticks: u64,
    pub purchase: Money,
    pub upkeep_per_day: Money,
    pub max_fleet: u8,
}

impl ServiceMode {
    pub const fn spec(self) -> ModeSpec {
        match self {
            Self::Bus => ModeSpec {
                capacity: 40,
                speed: 8.0,
                dwell_ticks: 3 * TICKS_PER_REALTIME_SECOND,
                purchase: Money::ZERO,
                upkeep_per_day: Money::new_bucks(25),
                max_fleet: 10,
            },
            Self::Tram => ModeSpec {
                capacity: 90,
                speed: 10.5,
                dwell_ticks: 5 * TICKS_PER_REALTIME_SECOND,
                purchase: Money::new_bucks(600),
                upkeep_per_day: Money::new_bucks(60),
                max_fleet: 10,
            },
        }
    }

    pub fn estimate_speed(self) -> f32 {
        self.spec().speed
    }
}

#[derive(Clone, Default, Serialize, Deserialize)]
pub struct TramTransit {
    #[serde(deserialize_with = "bounded_stop_set")]
    pub stops: BTreeSet<StopID>,
    pub tram_pending: u64,
    #[serde(deserialize_with = "bounded_map::<_, _, _, MAX_TRAM_LINES>")]
    pub spawn_retry: BTreeMap<LineID, u64>,
    pub grants: TramGrants,
}

impl TramTransit {
    pub fn is_empty(&self) -> bool {
        self.stops.is_empty()
            && self.tram_pending == 0
            && self.spawn_retry.is_empty()
            && self.grants.is_empty()
    }
}

impl Transit {
    pub fn line_mode(&self, tram: &TramTransit, rail: &RailTransit, line: LineID) -> LineMode {
        self.line_mode_with_overlays(Some(tram), Some(rail), line)
    }

    pub(crate) fn line_mode_with_overlays(
        &self, tram: Option<&TramTransit>, rail: Option<&RailTransit>, line: LineID,
    ) -> LineMode {
        if rail.is_some_and(|rail| rail.lines.contains_key(&line)) {
            LineMode::Rail
        } else if tram.is_some_and(|tram| {
            !tram.stops.is_empty() && self
                .lines
                .get(line)
                .is_some_and(|line| line.stops.iter().any(|stop| tram.stops.contains(stop)))
        })
        {
            LineMode::Tram
        } else {
            LineMode::Bus
        }
    }
}

fn bounded_stop_set<'de, D: Deserializer<'de>>(
    deserializer: D,
) -> Result<BTreeSet<StopID>, D::Error> {
    struct Stops;

    impl<'de> Visitor<'de> for Stops {
        type Value = BTreeSet<StopID>;

        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            write!(f, "a set of at most {MAX_TRAM_STOPS} distinct tram stops")
        }

        fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<Self::Value, A::Error> {
            let mut stops = BTreeSet::new();
            if seq.size_hint().is_some_and(|len| len > MAX_TRAM_STOPS) {
                return Err(A::Error::custom("too many tram stops"));
            }
            while let Some(stop) = seq.next_element()? {
                if stops.len() == MAX_TRAM_STOPS || !stops.insert(stop) {
                    return Err(A::Error::custom("too many or duplicate tram stops"));
                }
            }
            Ok(stops)
        }
    }

    deserializer.deserialize_seq(Stops)
}

pub(super) const BERTH_DECK_TOLERANCE: f32 = 0.01;
const PLATFORM_MARGIN: f32 = 4.0;

impl LineMode {
    pub fn road(self) -> Option<ServiceMode> {
        match self {
            Self::Bus => Some(ServiceMode::Bus),
            Self::Tram => Some(ServiceMode::Tram),
            Self::Rail => None,
        }
    }
}

impl ServiceMode {
    pub(super) fn lane_kind(self) -> LaneKind {
        match self {
            Self::Bus => LaneKind::Driving,
            Self::Tram => LaneKind::Tram,
        }
    }

    pub(super) fn berth_limits(self) -> (f32, f32) {
        match self {
            Self::Bus => (30.0, 15.0),
            Self::Tram => (40.0, (VehicleKind::Tram.body_length() * 0.5 + PLATFORM_MARGIN).max(15.0)),
        }
    }
}

impl TramTransit {
    pub(crate) fn road_stop_mode(&self, id: StopID) -> ServiceMode {
        if self.stops.contains(&id) {
            ServiceMode::Tram
        } else {
            ServiceMode::Bus
        }
    }

    pub fn stop_mode(&self, rail: &RailTransit, id: StopID) -> LineMode {
        if rail.platforms.contains_key(&id) {
            LineMode::Rail
        } else if self.stops.contains(&id) {
            LineMode::Tram
        } else {
            LineMode::Bus
        }
    }

    pub fn purchase_deferred(sim: &Simulation) -> bool {
        sim.read::<Government>().money < ServiceMode::Tram.spec().purchase
    }
}

pub(super) fn route_rejection(error: TramRouteError) -> Rejection {
    match error {
        TramRouteError::Budget => Rejection::TransitWorkLimit,
        TramRouteError::EndpointNotTram | TramRouteError::NoRoute => Rejection::InvalidConnection,
    }
}

/// Both bounded command proofs and dispatch install the same directed route.
pub(super) fn route_from(
    map: &Map,
    from: LaneID,
    start: Vec3,
    to: Berth,
    work: &mut usize,
) -> Result<Itinerary, TramRouteError> {
    route_from_with_graph(map, from, start, to, work, &mut None)
}

pub(super) fn route_from_with_graph<'a>(
    map: &'a Map,
    from: LaneID,
    start: Vec3,
    to: Berth,
    work: &mut usize,
    graph: &mut Option<&'a TramRoutes>,
) -> Result<Itinerary, TramRouteError> {
    let source = map
        .get(from)
        .filter(|lane| lane.kind.is_tram())
        .ok_or(TramRouteError::EndpointNotTram)?;
    if !map.get(to.lane).is_some_and(|lane| lane.kind.is_tram()) {
        return Err(TramRouteError::EndpointNotTram);
    }
    spend_water_work(work, source.points.len()).map_err(|_| TramRouteError::Budget)?;
    let mut result = Ok(());
    let it = Itinerary::route_from_lanes(
        start,
        from,
        to.lane,
        to.pos,
        to.target(),
        map,
        PathKind::Tram,
        |traversal| match crate::map::tram_path_with_graph(map, traversal, to.lane, work, graph) {
            Ok(path) => Some(path),
            Err(error) => {
                result = Err(error);
                None
            }
        },
    );
    result?;
    it.ok_or(TramRouteError::NoRoute)
}

pub(super) fn wait_for_service_route(berth: Berth, mode: ServiceMode) -> Itinerary {
    match mode {
        ServiceMode::Bus => Itinerary::wait_for_reroute_to_lane(berth.lane, berth.offset),
        ServiceMode::Tram => Itinerary::wait_for_tram_berth(berth.lane, berth.offset),
    }
}

pub(super) fn spawn_at_berth(
    sim: &mut Simulation,
    pose: Transform,
    it: Itinerary,
) -> Option<VehicleID> {
    spawn_driving_tram(sim, pose, it)
}

pub(super) fn at_platform(map: &Map, vehicle: &VehicleEnt, berth: Berth) -> bool {
    let length = VehicleKind::Tram.body_length();
    let half_window = length * 0.5 + PLATFORM_MARGIN;
    tram_berth_reached(
        map, &vehicle.it, vehicle.trans, berth.lane, berth.dir,
        berth.offset - half_window..=berth.offset + half_window, length,
    )
}

pub(super) fn platform_access_clear(resources: &Resources, pos: Vec3) -> bool {
    use crate::transportation::tram_grant::{pedestrian_body, placement_clear};
    placement_clear(resources, pos, pedestrian_body())
}

pub(super) fn has_grant(resources: &Resources, tram: VehicleID) -> bool {
    use crate::transportation::tram_grant::ClaimState;
    resources.read::<TramTransit>().grants.claim(tram)
        .is_some_and(|claim| claim.state != ClaimState::Cooldown)
}

/// Validates the service overlay before the spine restores motion and riders.
pub(crate) fn validate_tram_service_snapshot(sim: &Simulation) -> Result<(), String> {
    use crate::map::TurnKind;
    use crate::transportation::Location;
    use prototypes::TICKS_PER_HOUR;

    let overlay = sim.read::<TramTransit>();
    if overlay.stops.len() > MAX_TRAM_STOPS
        || overlay.spawn_retry.len() > MAX_TRAM_LINES
        || overlay.tram_pending > MAX_TRAM_RUNS as u64 * TICKS_PER_HOUR
    {
        return Err("Invalid saved tram service totals".into());
    }
    let transit = sim.read::<Transit>();
    let rail = sim.read::<RailTransit>();
    let mut lines = BTreeSet::new();
    for (id, line) in &transit.lines {
        if line.stops.iter().any(|stop| overlay.stops.contains(stop)) {
            if lines.len() == MAX_TRAM_LINES
                || rail.lines.contains_key(&id)
                || !(2..=30).contains(&line.stops.len())
                || line.target_vehicles > ServiceMode::Tram.spec().max_fleet
                || line.stops.iter().any(|stop| !overlay.stops.contains(stop))
                || line.stops.iter().collect::<BTreeSet<_>>().len() != line.stops.len()
            {
                return Err("Invalid saved tram line".into());
            }
            lines.insert(id);
        }
    }
    if overlay
        .stops
        .iter()
        .any(|stop| !transit.stops.contains_key(*stop) || rail.platforms.contains_key(stop))
    {
        return Err("Invalid saved tram stops".into());
    }

    let now = super::simulation_elapsed_ticks(sim).0;
    if overlay.spawn_retry.iter().any(|(line, &retry)| {
        !lines.contains(line) || retry > now.saturating_add(super::service::SPAWN_RETRY_TICKS)
    }) {
        return Err("Invalid saved tram dispatch retry".into());
    }

    let world = sim.world();
    let map = sim.map();
    let mut counts = BTreeMap::<LineID, usize>::new();
    let mut tram_runs = 0;
    for (&id, run) in &transit.runs {
        let expected = lines.contains(&run.line);
        let is_tram = world
            .vehicles
            .get(id)
            .is_some_and(|v| matches!(v.vehicle.kind, VehicleKind::Tram));
        if expected != is_tram {
            return Err("Invalid saved tram run vehicle".into());
        }
        if expected {
            tram_runs += 1;
            let count = counts.entry(run.line).or_default();
            *count += 1;
            if tram_runs > MAX_TRAM_RUNS
                || *count > usize::from(ServiceMode::Tram.spec().max_fleet)
                || run.next_stop_idx >= transit.lines[run.line].stops.len()
            {
                return Err("Invalid saved tram run".into());
            }
        }
    }
    for (id, vehicle) in &world.vehicles {
        let tram = matches!(vehicle.vehicle.kind, VehicleKind::Tram);
        if tram != (vehicle.it.road_path_kind() == Some(PathKind::Tram)) {
            return Err("Invalid saved tram itinerary mode".into());
        }
        if tram {
            let run = transit.runs.get(&id).ok_or("Missing saved tram run")?;
            let stop = transit.lines[run.line].stops[run.next_stop_idx];
            let berth = transit.berth(&map, stop).ok_or("Missing saved tram berth")?;
            if !vehicle.it.tram_itinerary_matches_berth(
                &map, vehicle.trans.pos, berth.lane, berth.offset,
            ) {
                return Err("Invalid saved tram route or berth target".into());
            }
        }
        let on_track = |id| {
            map.get(id)
                .is_some_and(|lane: &crate::map::Lane| lane.kind.is_tram())
        };
        if let Some(route) = vehicle.it.get_route() {
            for step in std::iter::once(&route.cur).chain(&route.reversed_route) {
                let valid = match step.kind {
                    TraverseKind::Lane(lane) => {
                        on_track(lane) == tram && (!tram || step.dir == TraverseDirection::Forward)
                    }
                    TraverseKind::Turn(id) => {
                        let track_turn = map
                            .get(id.parent)
                            .and_then(|joint| joint.find_turn(id))
                            .is_some_and(|turn| turn.kind == TurnKind::Tram);
                        track_turn == tram
                            && on_track(id.src) == tram
                            && on_track(id.dst) == tram
                            && (!tram || step.dir == TraverseDirection::Forward)
                    }
                };
                if !valid {
                    return Err("Invalid saved tram traversal".into());
                }
            }
        }
        if let Some(crate::map_dynamic::itinerary::ItineraryTarget::DirectedLane(lane, _)) =
            vehicle.it.target()
        {
            if on_track(lane) != tram {
                return Err("Invalid saved tram route target".into());
            }
        }
    }
    for human in world.humans.values() {
        let Location::Transit(vehicle) = human.location else {
            if let Some(crate::map_dynamic::RoutingStep::WaitAtStop { stop, line, .. }) =
                human.router.cur_step()
            {
                if lines.contains(line)
                    && (!overlay.stops.contains(stop) || !transit.lines[*line].stops.contains(stop))
                {
                    return Err("Invalid saved tram waiting stop".into());
                }
            }
            continue;
        };
        let vehicle_is_tram = world
            .vehicles
            .get(vehicle)
            .is_some_and(|v| matches!(v.vehicle.kind, VehicleKind::Tram));
        let step = human.router.cur_step();
        let tram_ride = matches!(step, Some(crate::map_dynamic::RoutingStep::RideTransit { line, .. })
            if lines.contains(line));
        if !vehicle_is_tram && !tram_ride {
            continue;
        }
        let Some(run) = transit.runs.get(&vehicle).filter(|_| vehicle_is_tram && tram_ride) else {
            return Err("Invalid saved tram rider vehicle".into());
        };
        if !matches!(step,
            Some(crate::map_dynamic::RoutingStep::RideTransit { line, alight })
                if *line == run.line && transit.lines[*line].stops.contains(alight))
        {
            return Err("Invalid saved tram rider".into());
        }
    }
    super::validate_saved_land_stops(sim)
}
