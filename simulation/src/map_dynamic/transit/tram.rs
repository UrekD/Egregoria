use std::collections::{BTreeMap, BTreeSet};

use geom::{Transform, Vec3};
use prototypes::{Money, Tick, TICKS_PER_REALTIME_SECOND};
use serde::de::{Error, SeqAccess, Visitor};
use serde::{Deserialize, Deserializer, Serialize};

use super::{bounded_map, Berth, LineID, RailTransit, StopID, Transit};
use crate::economy::Government;
use crate::map::{
    spend_water_work, LaneID, LaneKind, Map, PathKind, Pathfinder, TramRouteError, Traversable,
    TraverseDirection, TraverseKind,
};
use crate::map_dynamic::Itinerary;
use crate::transportation::tram_grant::TramGrants;
use crate::transportation::{spawn_driving_vehicle, VehicleKind};
use crate::utils::resources::Resources;
use crate::world_command::Rejection;
use crate::{Simulation, VehicleEnt, VehicleID};

pub(crate) const TRAM_ENABLED: bool = false;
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
        if rail.lines.contains_key(&line) {
            LineMode::Rail
        } else if !tram.stops.is_empty()
            && self
                .lines
                .get(line)
                .is_some_and(|line| line.stops.iter().any(|stop| tram.stops.contains(stop)))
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
const TRAM_LENGTH: f32 = 22.0;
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
            Self::Tram => (40.0, (TRAM_LENGTH * 0.5 + PLATFORM_MARGIN).max(15.0)),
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

    pub(super) fn stop_mode(&self, rail: &RailTransit, id: StopID) -> LineMode {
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
        |traversal| match track_path(map, traversal, to.lane, work) {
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

// The spine replaces the A0 path stub with TR-A's metered graph query.
fn track_path(
    map: &Map,
    start: Traversable,
    end: LaneID,
    work: &mut usize,
) -> Result<Vec<Traversable>, TramRouteError> {
    spend_water_work(work, 1).map_err(|_| TramRouteError::Budget)?;
    PathKind::Tram
        .path(map, Tick(0), start, end)
        .ok_or(TramRouteError::NoRoute)
}

pub(super) fn wait_for_service_route(berth: Berth, mode: ServiceMode) -> Itinerary {
    match mode {
        ServiceMode::Bus => Itinerary::wait_for_reroute_to_lane(berth.lane, berth.offset),
        // The spine handoff installs a directed Tram retry using the same target as dispatch.
        ServiceMode::Tram => Itinerary::wait_for_reroute(PathKind::Tram, berth.pos),
    }
}

pub(super) fn spawn_at_berth(
    sim: &mut Simulation,
    pose: Transform,
    it: Itinerary,
) -> Option<VehicleID> {
    // A0 refuses tram placement. The spine handoff installs TR-B's articulated spawn.
    let id = spawn_driving_vehicle(sim, VehicleKind::Tram, pose)?;
    sim.world.vehicles[id].it = it;
    Some(id)
}

pub(super) fn at_platform(map: &Map, vehicle: &VehicleEnt, berth: Berth) -> bool {
    if !vehicle.it.get_travers().is_some_and(|step| {
        step.kind == TraverseKind::Lane(berth.lane) && step.dir == TraverseDirection::Forward
    }) || vehicle.trans.dir.dot(berth.dir) <= 0.0
    {
        return false;
    }
    let Some(lane) = map.get(berth.lane).filter(|lane| lane.kind.is_tram()) else {
        return false;
    };
    let (pos, segment) = lane.points.project_segment(vehicle.trans.pos);
    if !pos.is_close(vehicle.trans.pos, 0.25) {
        return false;
    }
    let Some(start) = segment.checked_sub(1) else {
        return false;
    };
    let offset = lane
        .points
        .segments()
        .take(start)
        .map(|s| s.src.distance(s.dst))
        .sum::<f32>()
        + lane.points[start].distance(pos);
    (offset - berth.offset).abs() <= PLATFORM_MARGIN
        && (TRAM_LENGTH * 0.5..=lane.points.length() - TRAM_LENGTH * 0.5).contains(&offset)
}

pub(super) fn platform_access_clear(resources: &Resources, _pos: Vec3) -> bool {
    // The spine hands this query to TR-B's placement guard.
    resources.read::<TramTransit>().grants.is_empty()
}

pub(super) fn has_grant(resources: &Resources, _tram: VehicleID) -> bool {
    // A0 has no grant creation path. Conservatively hold service if one exists.
    !resources.read::<TramTransit>().grants.is_empty()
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
        if tram && !transit.runs.contains_key(&id) {
            return Err("Missing saved tram run".into());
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
            continue;
        };
        if !world
            .vehicles
            .get(vehicle)
            .is_some_and(|v| matches!(v.vehicle.kind, VehicleKind::Tram))
        {
            continue;
        }
        let run = &transit.runs[&vehicle];
        if !matches!(human.router.cur_step(),
            Some(crate::map_dynamic::RoutingStep::RideTransit { line, alight })
                if *line == run.line && transit.lines[*line].stops.contains(alight))
        {
            return Err("Invalid saved tram rider".into());
        }
    }
    super::validate_saved_land_stops(sim)
}
