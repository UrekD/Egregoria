use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::sync::{Arc, Mutex};

use geom::{Color, Vec2, Vec3, AABB};
use ordered_float::OrderedFloat;
use prototypes::{Money, Tick};
use serde::{Deserialize, Serialize};
use slotmapd::{new_key_type, HopSlotMap, Key};

use crate::economy::{Budget, Government};
use crate::map::{
    spend_water_work, ConnectionError, LaneID, LaneKind, Map, ProjectFilter, ProjectKind, Road,
    RoadID, WaterTopologyWork,
};
use crate::map_dynamic::itinerary::ItineraryTarget;
use crate::map_dynamic::{Destination, Itinerary, Router, RoutingStep};
use crate::transportation::Location;
use crate::utils::resources::Resources;
use crate::world_command::{Rejection, WorldCommand};
use crate::{HumanEnt, HumanID, ParCommandBuffer, Simulation, VehicleEnt, VehicleID, World};

mod journey;
mod rail;
mod service;

pub(crate) use journey::{validate_journey_snapshot, PENDING_DEADLINE_TICKS};
pub use journey::{JourneyStats, LineJourneyStats};
pub(crate) use rail::{
    forget_rail_rider, platforms_edited, rail_train_dropped, station_closed, validate_rail_snapshot,
    RailRefresh, MAX_PASSENGER_STOCK,
};
pub use rail::{
    rail_service_update, PassengerRailLine, PassengerRailRun, RailPlatformSpec, RailSchedule,
    RailTransit,
};

#[cfg(test)]
pub(super) use service::tests::recovery_leg_fixture;
pub use service::{
    bus_line_statuses, transit_board_update, transit_dispatch_update, BusLineStatus, BUS_CAPACITY,
};

pub(crate) const WAIT_NOT_STARTED: Tick = Tick(u64::MAX);
/// Waiting for a bus is bounded by bus movement, so real time (12 real minutes,
/// two game hours at the old 10× clock).
pub const GIVE_UP_TICKS: u64 = 12 * 60 * prototypes::TICKS_PER_REALTIME_SECOND;
const STOP_RECHECK_TICKS: u64 = 600;
const BERTH_REACH: f32 = 4.0;
const SUSPENSION_HISTORY_LIMIT: usize = 256;

new_key_type! {
    pub struct StopID;
    pub struct LineID;
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TransitStop {
    pub id: StopID,
    pub pos: Vec3,
    pub dir: Vec2,
    pub walk_pos: Vec3,
    pub berth: Vec3,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TransitLine {
    pub id: LineID,
    pub stops: Vec<StopID>,
    pub target_vehicles: u8,
    pub fare: Money,
    pub color: Color,
    pub suspended: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BusRun {
    pub line: LineID,
    pub next_stop_idx: usize,
    /// Elapsed tick when dwelling ends.
    pub dwell_until: Option<Tick>,
    /// Elapsed tick when the current leg began.
    pub leg_started: Tick,
    pub failures: u8,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct LineSuspension {
    pub seq: u64,
    pub tick: Tick,
    pub line: LineID,
}

// Kept in an optional snapshot section so existing Transit data keeps its wire format.
#[derive(Default, Serialize, Deserialize)]
pub(crate) struct BusRecovery {
    last_call: BTreeMap<LineID, Tick>,
    retries: BTreeMap<LineID, BusRetry>,
}

#[derive(Clone, Copy, Serialize, Deserialize)]
struct BusRetry {
    backoff: u8,
    phase: RetryPhase,
}

#[derive(Clone, Copy, Serialize, Deserialize)]
enum RetryPhase {
    Cooldown(Tick),
    Testing { calls: usize },
}

impl BusRecovery {
    fn phase(&self, line: LineID) -> Option<RetryPhase> {
        self.retries.get(&line).map(|retry| retry.phase)
    }

    fn defer(&mut self, line: LineID, now: Tick, headway: u64) {
        const MAX_BACKOFF: u8 = 3;
        let backoff = self
            .retries
            .get(&line)
            .map_or(0, |retry| retry.backoff.saturating_add(1).min(MAX_BACKOFF));
        let delay = headway.saturating_mul(1 << backoff);
        self.retries.insert(
            line,
            BusRetry {
                backoff,
                phase: RetryPhase::Cooldown(Tick(now.0.saturating_add(delay))),
            },
        );
    }

    fn record_test_call(&mut self, line: LineID, scheduled: bool) -> usize {
        let RetryPhase::Testing { calls } = &mut self.retries.get_mut(&line).unwrap().phase else {
            unreachable!("only a test bus records test calls");
        };
        *calls = if scheduled {
            calls.saturating_add(1)
        } else {
            0
        };
        *calls
    }

    fn retain_lines(&mut self, lines: &HopSlotMap<LineID, TransitLine>) {
        if self.last_call.is_empty() && self.retries.is_empty() {
            return;
        }
        self.last_call.retain(|line, _| lines.contains_key(*line));
        self.retries.retain(|line, _| lines.contains_key(*line));
    }

    fn forget(&mut self, line: LineID) {
        self.last_call.remove(&line);
        self.retries.remove(&line);
    }
}

#[derive(Clone, Copy, PartialEq, Serialize, Deserialize)]
struct Berth {
    lane: LaneID,
    offset: f32,
    pos: Vec3,
    dir: Vec3,
}

impl Berth {
    fn lane_offset(self) -> (LaneID, f32) {
        (self.lane, self.offset)
    }

    fn target(self) -> ItineraryTarget {
        ItineraryTarget::DirectedLane(self.lane, self.offset)
    }
}

#[derive(Default, Serialize, Deserialize)]
struct Leg {
    from: Option<StopID>,
    expected_ticks: u64,
    skipped: BTreeSet<StopID>,
}

#[derive(Clone, Default, Serialize, Deserialize)]
#[serde(from = "Vec<u64>", into = "Vec<u64>")]
struct LineTimes {
    learned: Vec<u64>,
    nominal: Vec<u64>,
    epoch: u64,
}

impl LineTimes {
    fn new(nominal: Vec<u64>) -> Self {
        Self {
            learned: nominal.clone(),
            nominal,
            epoch: 0,
        }
    }

    fn refresh(&mut self, nominal: Vec<u64>) {
        if self.learned.len() != nominal.len() {
            self.learned.clone_from(&nominal);
        } else {
            for ((learned, &old), &new) in self.learned.iter_mut().zip(&self.nominal).zip(&nominal)
            {
                if old > 0 && old != new {
                    let old = u128::from(old);
                    let scaled = (u128::from(*learned) * u128::from(new) + old / 2) / old;
                    *learned = u64::try_from(scaled.max(1)).unwrap_or(u64::MAX);
                }
            }
        }
        self.nominal = nominal;
    }
}

// Older saves hold only positive learned times. Zero tags vectors that carry
// the learned times followed by their nominal baselines.
const LINE_TIMES_WITH_NOMINAL: u64 = 0;

impl From<Vec<u64>> for LineTimes {
    fn from(mut ticks: Vec<u64>) -> Self {
        let mut epoch = 0;
        let nominal = if ticks.first() == Some(&LINE_TIMES_WITH_NOMINAL) {
            ticks.remove(0);
            if ticks.len() % 2 == 1 {
                epoch = ticks.remove(0);
            }
            ticks.split_off(ticks.len().div_ceil(2))
        } else {
            Vec::new()
        };
        Self {
            learned: ticks,
            nominal,
            epoch,
        }
    }
}

impl From<LineTimes> for Vec<u64> {
    fn from(times: LineTimes) -> Self {
        if times.epoch == 0 && times.nominal.is_empty() {
            return times.learned;
        }
        let mut ticks = Vec::with_capacity(2 + times.learned.len() + times.nominal.len());
        ticks.push(LINE_TIMES_WITH_NOMINAL);
        if times.epoch != 0 {
            ticks.push(times.epoch);
        }
        ticks.extend(times.learned);
        ticks.extend(times.nominal);
        ticks
    }
}

#[derive(Clone, Default, Serialize, Deserialize)]
struct ScopedLineTiming {
    nominal: Vec<u64>,
    search: Option<crate::map::RouteSearch>,
    goal: Option<crate::map::Traversable>,
    path: Vec<crate::map::Traversable>,
    segment: usize,
    distance: f32,
}

/// The null key is unavailable to live lines. It stores the scoped graph epoch
/// and refresh cursor in the existing timing map, so cold loads preserve which
/// estimates are ready while stock cities keep their original representation.
#[derive(Clone, Default, Serialize, Deserialize)]
#[serde(
    try_from = "BTreeMap<LineID, LineTimes>",
    into = "BTreeMap<LineID, LineTimes>"
)]
struct LineTimeBook {
    times: BTreeMap<LineID, LineTimes>,
    epoch: u64,
    next: Option<LineID>,
    progress: Option<(LineID, ScopedLineTiming)>,
    progress_revision: Option<(u64, (u64, u64))>,
    progress_work: usize,
}

impl TryFrom<BTreeMap<LineID, LineTimes>> for LineTimeBook {
    type Error = &'static str;

    fn try_from(mut times: BTreeMap<LineID, LineTimes>) -> Result<Self, Self::Error> {
        use common::saveload::{Bincode, Encoder};
        use slotmapd::KeyData;

        let Some(marker) = times.remove(&LineID::null()) else {
            return Ok(Self { times, ..Self::default() });
        };
        let invalid = "invalid saved bus timing marker";
        if marker.epoch == 0 || marker.learned != marker.nominal {
            return Err(invalid);
        }
        let mut book = Self {
            times,
            epoch: marker.epoch,
            ..Self::default()
        };
        match marker.nominal.as_slice() {
            [] => {}
            [cursor] => book.next = Some(LineID::from(KeyData::from_ffi(*cursor))),
            [cursor, len, data @ ..] => {
                let len = usize::try_from(*len).map_err(|_| invalid)?;
                let words = len.div_ceil(8);
                let payload = data.get(..words).ok_or(invalid)?;
                let bytes: Vec<_> = payload.iter().flat_map(|word| word.to_le_bytes()).collect();
                if bytes[len..].iter().any(|&byte| byte != 0) {
                    return Err(invalid);
                }
                book.next = Some(LineID::from(KeyData::from_ffi(*cursor)));
                book.progress = Some(Bincode::decode(&bytes[..len]).map_err(|_| invalid)?);
                match &data[words..] {
                    // Unreleased builds omitted these fields. The joint v0.16 save
                    // identity bump retires those unsupported saves.
                    [] => {}
                    [work, transit, topology, policy] => {
                        book.progress_work = usize::try_from(*work).map_err(|_| invalid)?;
                        book.progress_revision = Some((*transit, (*topology, *policy)));
                    }
                    _ => return Err(invalid),
                }
            }
        }
        if book.next == Some(LineID::null()) {
            return Err(invalid);
        }
        Ok(book)
    }
}

impl From<LineTimeBook> for BTreeMap<LineID, LineTimes> {
    fn from(book: LineTimeBook) -> Self {
        let mut times = book.times;
        if book.epoch != 0 {
            let cursor = book
                .next
                .map(|line| line.data().as_ffi())
                .unwrap_or_default();
            use common::saveload::{Bincode, Encoder};
            let mut values = book.next.map_or_else(Vec::new, |_| vec![cursor]);
            if let Some(progress) = book.progress.filter(|_| book.next.is_some()) {
                let bytes = Bincode::encode(&progress).expect("serializable transit timing");
                values.push(bytes.len() as u64);
                for chunk in bytes.chunks(8) {
                    let mut word = [0; 8];
                    word[..chunk.len()].copy_from_slice(chunk);
                    values.push(u64::from_le_bytes(word));
                }
            }
            if values.len() > 1 {
                if let Some((transit, (topology, policy))) = book.progress_revision {
                    values.extend([book.progress_work as u64, transit, topology, policy]);
                }
            }
            times.insert(
                LineID::null(),
                LineTimes {
                    learned: values.clone(),
                    nominal: values,
                    epoch: book.epoch,
                },
            );
        }
        times
    }
}

impl std::ops::Deref for LineTimeBook {
    type Target = BTreeMap<LineID, LineTimes>;

    fn deref(&self) -> &Self::Target {
        &self.times
    }
}

impl std::ops::DerefMut for LineTimeBook {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.times
    }
}

#[derive(Serialize, Deserialize)]
struct TripExclusions {
    destination: Destination,
    started: Option<Tick>,
    all_lines: bool,
    lines: BTreeSet<LineID>,
}

impl TripExclusions {
    fn matches(&self, router: &Router) -> bool {
        router.target_dest == Some(self.destination)
            && self
                .started
                .is_none_or(|tick| router.trip_start == Some(tick))
    }
}

#[derive(Default, Serialize, Deserialize)]
pub struct Transit {
    pub stops: HopSlotMap<StopID, TransitStop>,
    pub lines: HopSlotMap<LineID, TransitLine>,
    pub runs: BTreeMap<VehicleID, BusRun>,
    /// Increment when stop or line data changes, including while paused.
    pub revision: u64,
    // Lane IDs are a cache of the geometry anchors and are rebuilt on map edits.
    berths: BTreeMap<StopID, Berth>,
    // Only stops using a removed or reclipped lane can lose their current berth.
    #[serde(skip)]
    stops_by_lane: BTreeMap<LaneID, BTreeSet<StopID>>,
    #[serde(skip)]
    stops_by_cell: BTreeMap<(i32, i32), BTreeSet<StopID>>,
    leg_times: LineTimeBook,
    legs: BTreeMap<VehicleID, Leg>,
    trip_exclusions: BTreeMap<HumanID, TripExclusions>,
    suspensions: VecDeque<LineSuspension>,
    suspension_seq: u64,
    #[serde(skip)]
    links: LineLinks,
}

/// Which lines have stops within a transfer walk of one another, kept for the
/// revision of the stops and lines it was worked out from.
#[derive(Default)]
struct LineLinks(Mutex<Option<(u64, Arc<BTreeSet<(LineID, LineID)>>)>>);

impl Transit {
    pub(crate) const FARE_WINDOW_TICKS: u64 = 9_000;

    /// The ordered pairs of lines (a line is linked to itself) with a stop of
    /// each no farther apart than `radius` in a straight line. A passenger can
    /// only change from one line to another where this holds.
    pub(crate) fn line_links(&self, radius: f32) -> Arc<BTreeSet<(LineID, LineID)>> {
        let mut cached = self.links.0.lock().unwrap();
        if let Some((revision, links)) = &*cached {
            if *revision == self.revision {
                return Arc::clone(links);
            }
        }
        let mut lines_at = BTreeMap::<StopID, Vec<LineID>>::new();
        for (id, line) in &self.lines {
            for &stop in &line.stops {
                lines_at.entry(stop).or_default().push(id);
            }
        }
        let stops: Vec<_> = lines_at
            .iter()
            .filter_map(|(&stop, lines)| Some((self.stops.get(stop)?.walk_pos, lines)))
            .collect();
        let mut links = BTreeSet::new();
        for (index, &(pos, lines)) in stops.iter().enumerate() {
            for &(other, other_lines) in &stops[index..] {
                if pos.distance2(other) <= radius * radius {
                    links.extend(lines.iter().flat_map(|&a| other_lines.iter().flat_map(move |&b| [(a, b), (b, a)])));
                }
            }
        }
        let links = Arc::new(links);
        *cached = Some((self.revision, Arc::clone(&links)));
        links
    }

    pub fn bus_leg_origin(&self, vehicle: VehicleID) -> Option<StopID> {
        self.legs.get(&vehicle)?.from
    }

    pub(crate) fn rebuild_berth_index(&mut self) {
        self.stops_by_lane.clear();
        for (&stop, berth) in &self.berths {
            self.stops_by_lane
                .entry(berth.lane)
                .or_default()
                .insert(stop);
        }
        self.stops_by_cell.clear();
        for (id, stop) in &self.stops {
            self.stops_by_cell
                .entry(stop_cell(stop.pos.xy()))
                .or_default()
                .insert(id);
        }
    }

    fn index_stop(&mut self, stop: StopID) {
        let cell = stop_cell(self.stops[stop].pos.xy());
        self.stops_by_cell.entry(cell).or_default().insert(stop);
    }

    fn unindex_stop(&mut self, stop: StopID) {
        if let Some(record) = self.stops.get(stop) {
            let cell = stop_cell(record.pos.xy());
            if let Some(stops) = self.stops_by_cell.get_mut(&cell) {
                stops.remove(&stop);
                if stops.is_empty() {
                    self.stops_by_cell.remove(&cell);
                }
            }
        }
    }

    /// Estimated interval between buses, in elapsed ticks.
    pub fn headway(&self, line: LineID) -> Option<u64> {
        let info = self.lines.get(line)?;
        if info.suspended || info.target_vehicles == 0 {
            return None;
        }

        let buses = self
            .runs
            .values()
            .filter(|run| run.line == line)
            .take(info.target_vehicles as usize)
            .count() as u64;
        let (times, dwell) = self.directed_leg_times(line)?;
        (buses > 0).then(|| {
            let loop_ticks = times.iter().sum::<u64>() + times.len() as u64 * dwell;
            loop_ticks.div_ceil(buses)
        })
    }

    fn nominal_bus_headway(&self, line: LineID) -> u64 {
        let info = &self.lines[line];
        let dwell = info.stops.len() as u64 * service::DWELL_TICKS;
        let times = self.leg_times.get(&line).map_or(&[][..], |times| {
            if times.nominal.is_empty() {
                &times.learned
            } else {
                &times.nominal
            }
        });
        times
            .iter()
            .copied()
            .fold(dwell, u64::saturating_add)
            .div_ceil(u64::from(info.target_vehicles.max(1)))
            .max(service::DWELL_TICKS)
    }

    /// Estimated elapsed ticks for the directed legs in stop order, and the stop dwell.
    fn timing_ready(&self, line: LineID) -> bool {
        self.leg_times.epoch == 0 || self.directed_leg_times(line).is_some()
    }

    pub fn directed_leg_times(&self, line: LineID) -> Option<(&[u64], u64)> {
        let count = self.lines.get(line)?.stops.len();
        let times = self
            .leg_times
            .get(&line)
            .filter(|times| times.epoch == self.leg_times.epoch)
            .map(|times| times.learned.as_slice())
            .filter(|times| times.len() == count)?;
        Some((times, service::DWELL_TICKS))
    }

    pub(super) fn recovery_leg_ticks(&self, bus: VehicleID, run: &BusRun) -> Option<u64> {
        let leg = self.legs.get(&bus)?;
        let stops = &self.lines.get(run.line)?.stops;
        let previous = if run.next_stop_idx == 0 {
            stops.last()
        } else {
            stops.get(run.next_stop_idx - 1)
        }?;
        (leg.from != Some(*previous) && leg.expected_ticks > 0).then_some(leg.expected_ticks)
    }

    /// Whether this line may be considered when (re)planning the human's current trip.
    pub fn allows_line_for_trip(&self, human: HumanID, router: &Router, line: LineID) -> bool {
        self.trip_exclusions.get(&human).is_none_or(|excluded| {
            !excluded.matches(router) || (!excluded.all_lines && !excluded.lines.contains(&line))
        })
    }

    /// Yields retained suspension events newer than the given sequence, oldest first.
    pub fn suspensions_since(&self, seq: u64) -> impl Iterator<Item = &LineSuspension> {
        self.suspensions.iter().filter(move |event| event.seq > seq)
    }

    fn suspend(&mut self, line: LineID, tick: Tick) {
        if self.lines[line].suspended {
            return;
        }
        self.lines[line].suspended = true;
        self.revision += 1;
        self.suspension_seq += 1;
        if self.suspensions.len() == SUSPENSION_HISTORY_LIMIT {
            self.suspensions.pop_front();
        }
        self.suspensions.push_back(LineSuspension {
            seq: self.suspension_seq,
            tick,
            line,
        });
        log::warn!("Transit line {line:?} suspended after losing scheduled service");
    }

    pub(crate) fn stored_stop_lane(&self, stop: StopID) -> Option<(LaneID, f32)> {
        self.berths.get(&stop).copied().map(Berth::lane_offset)
    }

    fn berth(&self, map: &Map, stop: StopID) -> Option<Berth> {
        if let Some(berth) = self.berths.get(&stop) {
            return Some(*berth);
        }
        let stop = self.stops.get(stop)?;
        resolve_stop(map, stop.pos, stop.dir).map(|(_, berth)| berth)
    }
}

/// Clock for transit leg, dwell, waiting, and trip timestamps. SetGameTime only
/// shifts the calendar clock. This clock advances by one tick per simulation step.
pub fn elapsed_ticks(resources: &Resources) -> Tick {
    let calendar_tick = resources.tick();
    Tick(resources.read::<Budget>().elapsed_ticks(calendar_tick))
}

pub fn simulation_elapsed_ticks(sim: &Simulation) -> Tick {
    elapsed_ticks(&sim.resources)
}

pub(crate) fn is_command(command: &WorldCommand) -> bool {
    use WorldCommand::*;

    matches!(
        command,
        TransitAddStop { .. }
            | TransitAddRailPlatform { .. }
            | TransitCreateRailLine { .. }
            | TransitSetRailSchedule { .. }
            | TransitRemoveStop { .. }
            | TransitCreateLine { .. }
            | TransitEditLine { .. }
            | TransitRemoveLine { .. }
            | TransitSetVehicles { .. }
            | TransitSetFare { .. }
    )
}

pub fn validate(sim: &Simulation, command: &WorldCommand) -> Result<(), Rejection> {
    let mut work = crate::map::MAX_WATER_BATCH_WORK;
    if is_command(command) {
        prepare_command(sim, command, &mut work)?;
    }
    Ok(())
}

/// A transit command that passed its checks, with what they worked out.
pub(crate) struct PreparedTransit(Prepared);

/// Prepares against the work left to the command batch, which rail routing spends.
/// Committing the result repeats none of it.
pub(crate) fn prepare_with_work(
    sim: &Simulation,
    command: &WorldCommand,
    work: &mut usize,
) -> Result<PreparedTransit, Rejection> {
    prepare_command(sim, command, work).map(PreparedTransit)
}

enum Prepared {
    Stop(Vec2, Vec3, Berth),
    Line(Vec<u64>),
    RailPlatform(rail::PlatformPose),
    RailLine(rail::RailLoop, usize),
    Edit,
}

fn prepare_command(
    sim: &Simulation,
    command: &WorldCommand,
    work: &mut usize,
) -> Result<Prepared, Rejection> {
    use WorldCommand::*;

    let transit = sim.read::<Transit>();
    let rail = sim.read::<RailTransit>();
    let prepared = match command {
        TransitAddRailPlatform { platform } => {
            if rail.platforms.len() == rail::MAX_RAIL_PLATFORMS {
                return Err(Rejection::RoadWorkLimit);
            }
            if rail.platforms.values().any(|bound| {
                bound.lane == platform.lane
                    && (bound.offset - platform.offset).abs() < bound.length.max(platform.length)
            }) {
                return Err(Rejection::InvalidConnection);
            }
            Prepared::RailPlatform(rail::platform_pose(&sim.map(), *platform)?)
        }
        TransitCreateRailLine {
            calls,
            consist,
            schedule,
        } => {
            if rail.lines.len() == rail::MAX_RAIL_LINES {
                return Err(Rejection::RoadWorkLimit);
            }
            if !schedule.valid() {
                return Err(Rejection::InvalidConnection);
            }
            let (seats, _, _) = rail::fleet_spec(consist).ok_or(Rejection::InvalidTrain)?;
            Prepared::RailLine(
                rail::validate_loop(&sim.map(), &rail.platforms, calls, consist, work)?,
                seats,
            )
        }
        TransitSetRailSchedule {
            line,
            expected_pattern,
            schedule,
        } => {
            let config = rail.lines.get(line).ok_or(Rejection::MissingReference)?;
            if !schedule.valid()
                || config.pattern_revision != *expected_pattern
                || config.is_retiring()
            {
                return Err(Rejection::InvalidConnection);
            }
            Prepared::Edit
        }
        TransitEditLine { line, stops } if rail.lines.contains_key(line) => {
            let config = &rail.lines[line];
            if config.is_retiring() || rail.runs.values().any(|run| run.line == *line) {
                return Err(Rejection::OccupiedTrack);
            }
            Prepared::RailLine(
                rail::validate_loop(&sim.map(), &rail.platforms, stops, &config.consist, work)?,
                config.capacity,
            )
        }
        TransitRemoveStop { stop } if rail.platforms.contains_key(stop) => {
            if transit.lines.values().any(|line| line.stops.contains(stop)) {
                return Err(Rejection::OccupiedTrack);
            }
            Prepared::Edit
        }
        TransitAddStop { pos, dir } => {
            if !pos.is_finite() {
                return Err(Rejection::InvalidConnection);
            }
            let dir = stop_direction(*dir).ok_or(Rejection::InvalidConnection)?;
            sim.map()
                .authorize_land_effects(crate::map::PreparedEffects::Point(pos.xy()))?;
            let (walk, berth) =
                resolve_stop_checked(&sim.map(), *pos, dir)?.ok_or(Rejection::MissingReference)?;
            Prepared::Stop(dir, walk, berth)
        }
        TransitRemoveStop { stop } => {
            let site = transit
                .stops
                .get(*stop)
                .ok_or(Rejection::MissingReference)?;
            let map = sim.map();
            if map.land_ownership().is_tiled() {
                let berth = transit
                    .berths
                    .get(stop)
                    .ok_or(Rejection::MissingReference)?;
                let lane = map.get(berth.lane).ok_or(Rejection::MissingReference)?;
                map.authorize_transit_site(
                    site.pos,
                    site.walk_pos,
                    berth.pos,
                    berth.dir.xy(),
                    lane.parent,
                )?;
            }
            Prepared::Edit
        }
        TransitEditLine { line, .. }
        | TransitRemoveLine { line }
        | TransitSetVehicles { line, .. }
        | TransitSetFare { line, .. }
            if !transit.lines.contains_key(*line) =>
        {
            return Err(Rejection::MissingReference);
        }
        TransitCreateLine { stops } | TransitEditLine { stops, .. } => {
            if !(2..=30).contains(&stops.len()) {
                return Err(Rejection::InvalidConnection);
            }
            let map = sim.map();
            let berths = stops
                .iter()
                .map(|id| {
                    let stop = transit.stops.get(*id).ok_or(Rejection::MissingReference)?;
                    resolve_stop_checked(&map, stop.pos, stop.dir)?
                        .map(|(_, berth)| berth)
                        .ok_or(Rejection::InvalidConnection)
                })
                .collect::<Result<Vec<_>, _>>()?;
            Prepared::Line(
                line_times(&map, &berths)
                    .collect::<Option<Vec<_>>>()
                    .ok_or(Rejection::InvalidConnection)?,
            )
        }
        TransitSetVehicles { line, n }
            if *n > 10 || rail.lines.get(line).is_some_and(|line| line.is_retiring()) =>
        {
            return Err(Rejection::InvalidConnection);
        }
        TransitSetFare { fare, .. } if !(Money::ZERO..=Money::new_bucks(10)).contains(fare) => {
            return Err(Rejection::InvalidConnection);
        }
        _ => Prepared::Edit,
    };

    let cost = Government::checked_action_cost(command, sim).ok_or(Rejection::CostOverflow)?;
    let balance = sim.read::<Government>().money;
    if cost > Money::ZERO && balance < cost {
        return Err(Rejection::InsufficientFunds);
    }
    balance
        .inner()
        .checked_sub(cost.inner())
        .ok_or(Rejection::CostOverflow)?;
    Ok(prepared)
}

fn stop_direction(dir: Vec2) -> Option<Vec2> {
    let scale = dir.x.abs().max(dir.y.abs());
    (dir.is_finite() && scale > 0.0).then(|| (dir / scale).normalize())
}

fn resolve_stop(map: &Map, pos: Vec3, dir: Vec2) -> Option<(Vec3, Berth)> {
    resolve_stop_checked(map, pos, dir).ok().flatten()
}

/// Preview the same walking point and vehicle berth resolved for a placed stop.
pub fn preview_stop(
    sim: &Simulation,
    pos: Vec3,
    dir: Vec2,
) -> Result<(Vec3, Vec3, Vec2), Rejection> {
    let Prepared::Stop(_, walk, berth) =
        prepare_command(sim, &WorldCommand::TransitAddStop { pos, dir }, &mut 0)?
    else {
        return Err(Rejection::InvalidConnection);
    };
    Ok((walk, berth.pos, berth.dir.xy()))
}

/// Report stops whose berth would disappear after the accepted road edits.
pub fn stops_removed_by_demolition(
    sim: &Simulation,
    edits: &[ProjectKind],
) -> Result<Vec<(StopID, Vec3)>, ConnectionError> {
    let transit = sim.read::<Transit>();
    if edits.is_empty() || transit.stops.is_empty() {
        return Ok(Vec::new());
    }
    let map = sim.map();
    let mut work = WaterTopologyWork::new();
    let clips = crate::map::demolition_road_clips(&map, edits, &mut work.geometry())?;
    let remaining = &mut work.remaining;
    let mut affected = BTreeSet::new();
    for &road in clips.keys() {
        for (lane, _) in map.roads()[road].lanes_iter() {
            if let Some(stops) = transit.stops_by_lane.get(&lane) {
                spend_water_work(remaining, stops.len())?;
                affected.extend(stops.iter().copied());
            }
        }
    }

    let mut removed = Vec::new();
    let mut roads = Vec::new();
    for id in affected {
        let Some(stop) = transit.stops.get(id) else {
            continue;
        };
        let bounds = AABB::centered(stop.pos.xy(), Vec2::splat(BERTH_REACH * 2.0));
        map.spatial_map()
            .reserve_construction_query(bounds, remaining)?;
        for road in stop_roads(&map, stop.pos) {
            let clip_points = clips
                .get(&road.id)
                .and_then(Option::as_ref)
                .map_or(0, |clip| clip.len());
            let units = (road.points().len() + clip_points).saturating_mul(road.n_lanes());
            spend_water_work(remaining, units)?;
            roads.push(road);
        }
        if resolve_stop_on_roads(&map, stop.pos, stop.dir, roads.drain(..), Some(&clips))
            .ok()
            .flatten()
            .is_none()
        {
            removed.push((id, stop.pos));
        }
    }
    Ok(removed)
}

fn resolve_stop_checked(
    map: &Map,
    pos: Vec3,
    dir: Vec2,
) -> Result<Option<(Vec3, Berth)>, crate::map::LandDenial> {
    resolve_stop_on_roads(map, pos, dir, stop_roads(map, pos), None)
}

fn stop_roads(map: &Map, pos: Vec3) -> impl Iterator<Item = &Road> {
    map.spatial_map()
        .query_around(pos.xy(), BERTH_REACH, ProjectFilter::ROAD)
        .filter_map(|project| match project {
            ProjectKind::Road(id) => map.get(id),
            _ => None,
        })
}

fn resolve_stop_on_roads<'a>(
    map: &Map,
    pos: Vec3,
    dir: Vec2,
    roads: impl Iterator<Item = &'a Road>,
    clips: Option<&BTreeMap<RoadID, Option<geom::PolyLine3>>>,
) -> Result<Option<(Vec3, Berth)>, crate::map::LandDenial> {
    roads
        .flat_map(|road| {
            [road.src, road.dst].into_iter().filter_map(move |src| {
                // Lane order runs from the center line toward the curb.
                let &(lane, _) = road
                    .outgoing_lanes_from(src)
                    .iter()
                    .rfind(|(_, kind)| *kind == LaneKind::Driving)?;
                Some((road, lane, road.sidewalks(src).outgoing?))
            })
        })
        .filter_map(|(road, id, sidewalk)| {
            let lane = map.get(id)?;
            let sidewalk = map.get(sidewalk)?;
            let rebased;
            let (lane, sidewalk) = if let Some(clip) = clips.and_then(|clips| clips.get(&road.id)) {
                let mut road = road.clone();
                road.interfaced_points = clip.as_ref()?.clone();
                rebased = [lane, sidewalk].map(|lane| {
                    let mut lane = lane.clone();
                    lane.gen_pos(&road);
                    lane
                });
                (&rebased[0], &rebased[1])
            } else {
                (lane, sidewalk)
            };
            if lane.points.len() < 2 || lane.points.length() < 30.0 {
                return None;
            }
            let (projected, segment, lane_dir) = lane.points.project_segment_dir(pos);
            let distance = pos.distance2(projected);
            if distance > BERTH_REACH * BERTH_REACH || dir.dot(lane_dir.xy()) <= 0.0 {
                return None;
            }
            let prefix = lane
                .points
                .segments()
                .take(segment - 1)
                .map(|s| s.src.distance(s.dst))
                .sum::<f32>();
            let offset = prefix + lane.points[segment - 1].distance(projected);
            if !(15.0..=lane.points.length() - 15.0).contains(&offset) {
                return None;
            }
            let walk = sidewalk.points.project_segment(pos).0;
            if walk.distance2(pos) > 10.0 * 10.0 {
                return None;
            }
            let (vehicle_pos, dir) = lane.points.point_dir_along(offset);
            let berth = Berth {
                lane: id,
                offset,
                pos: vehicle_pos,
                dir,
            };
            let resolved = map
                .authorize_transit_site(pos, walk, berth.pos, berth.dir.xy(), lane.parent)
                .map(|()| (walk, berth));
            Some(((resolved.is_err(), OrderedFloat(distance), id), resolved))
        })
        .min_by_key(|(key, _)| *key)
        .map(|(_, resolved)| resolved)
        .transpose()
}

pub(crate) fn validate_saved_land_stops(sim: &Simulation) -> Result<(), String> {
    let map = sim.map();
    let transit = sim.read::<Transit>();
    let rail = sim.read::<RailTransit>();
    for (id, stop) in transit.stops.iter() {
        if rail.platforms.contains_key(&id) {
            continue;
        }
        let berth = transit
            .berths
            .get(&id)
            .ok_or("Missing saved transit berth")?;
        let lane = map.get(berth.lane).ok_or("Missing saved transit lane")?;
        map.authorize_transit_site(
            stop.pos,
            stop.walk_pos,
            berth.pos,
            berth.dir.xy(),
            lane.parent,
        )
        .map_err(|error| format!("Invalid saved transit stop: {error:?}"))?;
    }
    Ok(())
}

fn line_times<'a>(map: &'a Map, berths: &'a [Berth]) -> impl Iterator<Item = Option<u64>> + 'a {
    berths
        .iter()
        .zip(berths.iter().cycle().skip(1))
        .map(move |(from, to)| {
            // Use the same route-selection seed whenever estimating a leg.
            let it =
                Itinerary::route_between_lanes(Tick(0), map, from.lane_offset(), to.lane_offset())?;
            Some(service::route_ticks(map, &it, from.pos, *to))
        })
}

/// Applies a validated edit. The command dispatcher handles construction charges and replay.
pub(crate) fn apply(
    sim: &mut Simulation,
    command: &WorldCommand,
    PreparedTransit(prepared): PreparedTransit,
) -> Result<(), Rejection> {
    use WorldCommand::*;

    let (world, resources) = sim.world_res();
    let mut transit = resources.write::<Transit>();
    let now = elapsed_ticks(resources);
    let mut rail = resources.write::<RailTransit>();

    match (command, prepared) {
        (TransitAddRailPlatform { platform }, Prepared::RailPlatform(pose)) => {
            let id = transit.stops.insert_with_key(|id| TransitStop {
                id,
                pos: pose.berth,
                dir: pose.direction.xy(),
                walk_pos: pose.sidewalk,
                berth: pose.berth,
            });
            transit.index_stop(id);
            rail.platforms.insert(id, *platform);
            rail.poses.insert(id, pose);
        }
        (
            TransitCreateRailLine {
                calls,
                consist,
                schedule,
            },
            Prepared::RailLine(times, capacity),
        ) => {
            let id = insert_line(&mut transit, calls.clone(), 1);
            rail.lines.insert(
                id,
                rail::new_line(*schedule, capacity, consist.clone(), times, now),
            );
        }
        (TransitSetRailSchedule { line, schedule, .. }, _) => {
            let booked = rail
                .runs
                .values()
                .filter(|run| run.line == *line)
                .filter_map(|run| run.slot)
                .max();
            rail.lines
                .get_mut(line)
                .unwrap()
                .set_schedule(*schedule, now, booked);
        }
        (TransitEditLine { line, stops }, Prepared::RailLine(times, _)) => {
            if transit.lines[*line].stops != *stops {
                resources.write::<JourneyStats>().pattern_changed(*line);
            }
            let config = rail.lines.get_mut(line).unwrap();
            config.pattern_revision += 1;
            config.install_loop(times);
            transit.lines[*line].stops.clone_from(stops);
            transit.lines[*line].suspended = false;
            rail.pending_lines.remove(line);
            resources.write::<RailRefresh>().line_changed(*line);
        }
        (TransitRemoveLine { line }, _) if rail.lines.contains_key(line) => {
            if rail.runs.values().any(|run| run.line == *line) {
                rail.lines.get_mut(line).unwrap().remove();
                transit.lines[*line].target_vehicles = 0;
            } else {
                rail.lines.remove(line);
                rail.pending_lines.remove(line);
                resources.write::<RailRefresh>().line_changed(*line);
                transit.lines.remove(*line);
                resources.write::<JourneyStats>().remove_line(*line);
            }
        }
        (TransitRemoveStop { stop }, _) if rail.platforms.remove(stop).is_some() => {
            rail.poses.remove(stop);
            transit.unindex_stop(*stop);
            transit.stops.remove(*stop);
        }
        (TransitAddStop { pos, .. }, Prepared::Stop(dir, walk_pos, berth)) => {
            let id = transit.stops.insert_with_key(|id| TransitStop {
                id,
                pos: *pos,
                dir,
                walk_pos,
                berth: berth.pos,
            });
            transit.index_stop(id);
            transit.berths.insert(id, berth);
            transit
                .stops_by_lane
                .entry(berth.lane)
                .or_default()
                .insert(id);
        }
        (TransitRemoveStop { stop }, _) => {
            let map = resources.read::<Map>();
            remove_stops(
                world,
                resources,
                &map,
                &mut transit,
                &BTreeSet::from([*stop]),
                now,
            );
        }
        (TransitCreateLine { stops }, Prepared::Line(times)) => {
            let id = insert_line(&mut transit, stops.clone(), 0);
            publish_line_times(&mut transit, id, times);
        }
        (TransitEditLine { line, stops }, Prepared::Line(times)) => {
            let map = resources.read::<Map>();
            if transit.lines[*line].stops == *stops {
                publish_line_times(&mut transit, *line, times);
            } else {
                resources.write::<JourneyStats>().pattern_changed(*line);
                transit.leg_times.remove(line);
                publish_line_times(&mut transit, *line, times);
            }
            let removed = replace_stops(world, &map, &mut transit, *line, stops.clone(), now);
            transit.lines[*line].suspended = false;
            resources.write::<BusRecovery>().forget(*line);
            world.humans.edit_each(|id, human| {
                if matches!(human.router.cur_step(), Some(RoutingStep::WaitAtStop { line: waiting, .. }) if waiting == line)
                    && removed
                        .iter()
                        .any(|&stop| human.router.references_stop(stop))
                {
                    let pos = walkable_egress(&map, human.trans.pos);
                    detach_for_replan(&mut transit, id, human, pos, resources, Some(*line));
                }
            });
        }
        (TransitRemoveLine { line }, _) => {
            let map = resources.read::<Map>();
            remove_line(world, resources, &map, &mut transit, *line);
        }
        (TransitSetVehicles { line, n }, _) => {
            transit.lines[*line].target_vehicles = *n;
            if *n == 0 {
                let mut recovery = resources.write::<BusRecovery>();
                if let Some(retry) = recovery.retries.get_mut(line) {
                    if matches!(retry.phase, RetryPhase::Testing { .. }) {
                        retry.phase = RetryPhase::Cooldown(now);
                    }
                }
            }
        }
        (TransitSetFare { line, fare }, _) => transit.lines[*line].fare = *fare,
        _ => return Err(Rejection::TransitNotImplemented),
    }
    transit.revision += 1;
    Ok(())
}

fn insert_line(transit: &mut Transit, stops: Vec<StopID>, target_vehicles: u8) -> LineID {
    transit.lines.insert_with_key(|id| TransitLine {
        id,
        stops,
        target_vehicles,
        fare: Money::ZERO,
        color: Color::hsv(
            (id.data().as_ffi() as u32 % 360) as f32 * 137.5 % 360.0,
            0.7,
            0.9,
            1.0,
        ),
        suspended: false,
    })
}

fn replace_stops(
    world: &mut World,
    map: &Map,
    transit: &mut Transit,
    line: LineID,
    new_stops: Vec<StopID>,
    now: Tick,
) -> BTreeSet<StopID> {
    let old = std::mem::replace(&mut transit.lines[line].stops, new_stops);
    let new = &transit.lines[line].stops;
    let removed: BTreeSet<_> = old
        .iter()
        .copied()
        .filter(|stop| !new.contains(stop))
        .collect();

    let mut retarget = Vec::new();
    for (&bus, run) in transit.runs.iter_mut().filter(|(_, run)| run.line == line) {
        let index = run.next_stop_idx;
        if new.get(index) == old.get(index) && new.get(index).is_some() {
            // Preserve the same occurrence when a loop visits this stop more than once.
        } else if let Some(next) = old
            .get(index)
            .and_then(|stop| new.iter().position(|s| s == stop))
        {
            run.next_stop_idx = next;
        } else {
            run.next_stop_idx = old
                .iter()
                .cycle()
                .skip(index)
                .take(old.len())
                .find_map(|stop| new.iter().position(|s| s == stop))
                .unwrap_or(0);
            run.dwell_until = None;
            retarget.push(bus);
        }
        run.failures = 0;
        if !removed.is_empty() {
            transit
                .legs
                .entry(bus)
                .or_default()
                .skipped
                .extend(&removed);
        }
    }
    for bus in retarget {
        if let Some(vehicle) = world.vehicles.get_mut(bus) {
            service::begin_leg(transit, map, bus, vehicle, now, None);
        }
    }
    removed
}

fn remove_stops(
    world: &mut World,
    resources: &Resources,
    map: &Map,
    transit: &mut Transit,
    removed: &BTreeSet<StopID>,
    now: Tick,
) {
    for stop in removed {
        transit.unindex_stop(*stop);
        transit.stops.remove(*stop);
        if let Some(berth) = transit.berths.remove(stop) {
            if let Some(stops) = transit.stops_by_lane.get_mut(&berth.lane) {
                stops.remove(stop);
                if stops.is_empty() {
                    transit.stops_by_lane.remove(&berth.lane);
                }
            }
        }
    }
    let updates: Vec<_> = transit
        .lines
        .iter()
        .filter(|(_, line)| line.stops.iter().any(|stop| removed.contains(stop)))
        .map(|(id, line)| {
            let kept: Vec<_> = line
                .stops
                .iter()
                .copied()
                .filter(|stop| !removed.contains(stop))
                .collect();
            (id, kept)
        })
        .collect();
    for (line, kept) in updates {
        if kept.len() < 2 {
            remove_line(world, resources, map, transit, line);
        } else {
            resources.write::<JourneyStats>().pattern_changed(line);
            replace_stops(world, map, transit, line, kept, now);
            refresh_line_times(map, transit, line);
            let mut recovery = resources.write::<BusRecovery>();
            recovery.last_call.remove(&line);
            if let Some(retry) = recovery.retries.get_mut(&line) {
                if matches!(retry.phase, RetryPhase::Testing { .. }) {
                    retry.phase = RetryPhase::Testing { calls: 0 };
                }
            }
        }
    }

    world.humans.edit_each(|id, human| {
        if human.location.is_transit()
            || !removed
                .iter()
                .any(|&stop| human.router.references_stop(stop))
        {
            return;
        }
        if let Some(RoutingStep::WaitAtStop { line, .. }) = human.router.cur_step() {
            let line = *line;
            let pos = walkable_egress(map, human.trans.pos);
            detach_for_replan(transit, id, human, pos, resources, Some(line));
        } else {
            human.router.defer_replan();
        }
    });
}

fn remove_line(
    world: &mut World,
    resources: &Resources,
    map: &Map,
    transit: &mut Transit,
    line: LineID,
) {
    transit.lines.remove(line);
    resources.write::<BusRecovery>().forget(line);
    resources.write::<JourneyStats>().remove_line(line);
    transit.leg_times.remove(&line);
    if transit.leg_times.progress.as_ref().is_some_and(|(id, _)| *id == line) {
        transit.leg_times.progress = None;
    }
    let vehicles = resources.read::<ParCommandBuffer<VehicleEnt>>();
    for (&id, _) in transit.runs.iter().filter(|(_, run)| run.line == line) {
        vehicles.kill(id);
    }
    world.humans.edit_each(|id, human| {
        if matches!(human.router.cur_step(), Some(RoutingStep::WaitAtStop { line: waiting, .. }) if *waiting == line)
            && human.location == Location::Outside
        {
            let pos = walkable_egress(map, human.trans.pos);
            detach_for_replan(transit, id, human, pos, resources, Some(line));
        }
    });
}

fn refresh_line_times(map: &Map, transit: &mut Transit, line: LineID) {
    let berths: Vec<_> = transit.lines[line]
        .stops
        .iter()
        .filter_map(|&stop| transit.berth(map, stop))
        .collect();
    let nominal = line_times(map, &berths)
        .zip(berths.iter().zip(berths.iter().cycle().skip(1)))
        .map(|(time, (from, to))| {
            time.unwrap_or_else(|| service::direct_travel_ticks(from.pos, to.pos))
        })
        .collect();
    publish_line_times(transit, line, nominal);
}

fn publish_line_times(transit: &mut Transit, line: LineID, nominal: Vec<u64>) {
    if transit.leg_times.progress.as_ref().is_some_and(|(id, _)| *id == line) {
        transit.leg_times.progress = None;
    }
    let epoch = transit.leg_times.epoch;
    let times = transit.leg_times.entry(line).or_default();
    times.refresh(nominal);
    times.epoch = epoch;
}

/// A new link can improve a leg which did not use any of the changed lanes.
/// Invalidate the graph epoch in constant time and defer route work to queries
/// or the metered transit update.
pub(crate) fn scoped_transit_revision(resources: &Resources, driving_changed: bool) {
    resources.write::<JourneyStats>().topology_changed();
    if driving_changed {
        let mut transit = resources.write::<Transit>();
        if !transit.leg_times.is_empty() {
            transit.leg_times.epoch += 1;
            transit.leg_times.progress = None;
            transit.leg_times.next = transit.leg_times.first_key_value().map(|(&id, _)| id);
        }
    }
}

impl Transit {
    pub(crate) fn refresh_scoped_leg_times(
        &mut self,
        map: &Map,
        line: LineID,
        work: &mut usize,
    ) -> Result<bool, ConnectionError> {
        if self.directed_leg_times(line).is_some() {
            return Ok(true);
        }
        let Some(info) = self.lines.get(line) else {
            return Ok(false);
        };
        let revision = (self.revision, map.directed_route_revision());
        let saved = self
            .leg_times
            .progress
            .take()
            .filter(|(id, _)| *id == line && self.leg_times.progress_revision == Some(revision));
        let spent = if saved.is_some() { self.leg_times.progress_work } else { 0 };
        let mut progress = saved.map_or_else(ScopedLineTiming::default, |(_, progress)| progress);
        let before = *work;
        let result = self.advance_scoped_timing(map, info, &mut progress, work);
        match result {
            Ok(true) => publish_line_times(self, line, progress.nominal),
            Err(ConnectionError::WorkLimit) => {
                self.leg_times.progress = Some((line, progress));
                self.leg_times.progress_revision = Some(revision);
                self.leg_times.progress_work = spent + (before - *work);
            }
            _ => {}
        }
        result
    }

    fn advance_scoped_timing(
        &self,
        map: &Map,
        info: &TransitLine,
        progress: &mut ScopedLineTiming,
        work: &mut usize,
    ) -> Result<bool, ConnectionError> {
        use crate::map::{PathKind, RouteSearch, Traversable, TraverseDirection, TraverseKind};
        use std::task::Poll;

        while progress.nominal.len() < info.stops.len() {
            let leg = progress.nominal.len();
            let Some(from) = self.berth(map, info.stops[leg]) else {
                return Ok(false);
            };
            let Some(to) = self.berth(map, info.stops[(leg + 1) % info.stops.len()]) else {
                return Ok(false);
            };
            if progress.search.is_none() && progress.path.is_empty() {
                spend_water_work(work, 1)?;
                if from.lane == to.lane && from.offset <= to.offset {
                    progress.nominal.push(
                        service::travel_ticks(to.offset - from.offset).saturating_add(50),
                    );
                    continue;
                }
                let start =
                    Traversable::new(TraverseKind::Lane(from.lane), TraverseDirection::Forward);
                progress.search = Some(
                    RouteSearch::new(map, Tick(0), PathKind::Vehicle, start, to.lane)
                        .ok_or(ConnectionError::InvalidEndpoint)?,
                );
            }
            if let Some(search) = &mut progress.search {
                if search.kind() != PathKind::Vehicle
                    || search.start_lane() != from.lane
                    || search.end_lane() != to.lane
                {
                    return Err(ConnectionError::InvalidEndpoint);
                }
                if progress.goal.is_none() {
                    match search.advance_goal(map, work) {
                        Poll::Pending => return Err(ConnectionError::WorkLimit),
                        Poll::Ready(None) => {
                            progress.search = None;
                            progress
                                .nominal
                                .push(service::direct_travel_ticks(from.pos, to.pos));
                            continue;
                        }
                        Poll::Ready(Some(goal)) => {
                            progress.goal = Some(goal);
                            progress.path.push(goal);
                        }
                    }
                }
                while let Some(step) = progress.goal {
                    spend_water_work(work, 1)?;
                    let lane = step.destination_lane();
                    let prev = search
                        .predecessor(step)
                        .ok_or(ConnectionError::InvalidEndpoint)?;
                    let root = prev.destination_lane().is_null();
                    let incoming = if root {
                        from.lane
                    } else {
                        prev.destination_lane()
                    };
                    let joint = map.get(lane).ok_or(ConnectionError::InvalidEndpoint)?.src;
                    let turn = crate::map::TurnID::new(joint, incoming, lane, false);
                    let turn =
                        Traversable::new(TraverseKind::Turn(turn), TraverseDirection::Forward);
                    if turn.raw_points(map).is_none() {
                        return Err(ConnectionError::InvalidEndpoint);
                    }
                    progress.path.push(turn);
                    if root {
                        progress.goal = None;
                        progress.path.push(prev);
                    } else {
                        progress.goal = Some(prev);
                        progress.path.push(prev);
                    }
                }
                progress.search = None;
                progress.segment = 1;
                progress.distance = 0.0;
            }
            while progress.segment + 1 < progress.path.len() {
                spend_water_work(work, 1)?;
                let step = progress.path[progress.path.len() - 1 - progress.segment];
                let points = step
                    .raw_points(map)
                    .ok_or(ConnectionError::InvalidEndpoint)?;
                progress.distance += points.length();
                progress.segment += 1;
            }
            let from_lane = map.get(from.lane).ok_or(ConnectionError::InvalidEndpoint)?;
            let distance =
                from_lane.points.length() - from.offset + to.offset + progress.distance;
            progress
                .nominal
                .push(service::travel_ticks(distance).saturating_add(50));
            progress.path.clear();
            progress.segment = 0;
        }
        Ok(true)
    }

    pub(crate) fn restore_scoped_timing(&mut self, map: &Map) {
        let line = self.leg_times.progress.as_ref().map(|(line, _)| *line);
        if let Err(reason) = self.try_restore_scoped_timing(map) {
            log::warn!("Discarding unfinished bus timing for {line:?}: {reason}");
            self.leg_times.progress = None;
            self.leg_times.progress_revision = None;
            self.leg_times.progress_work = 0;
            self.leg_times.next = self.leg_times.keys().copied()
                .find(|&line| self.has_unfinished_timing(map, line));
        }
    }

    fn has_unfinished_timing(&self, map: &Map, line: LineID) -> bool {
        !self.timing_ready(line)
            && self.lines.get(line).is_some_and(|info| {
                !info.stops.is_empty()
                    && info.stops.iter().all(|&stop| self.berth(map, stop).is_some())
            })
    }

    fn try_restore_scoped_timing(&mut self, map: &Map) -> Result<(), &'static str> {
        let invalid = "invalid saved bus timing work";
        let cursor = self.leg_times.next;
        let skipped = self.leg_times.keys().copied()
            .take_while(|&line| cursor.is_none_or(|cursor| line < cursor))
            .any(|line| self.has_unfinished_timing(map, line));
        if skipped {
            return Err(invalid);
        }
        let Some((line, saved)) = self.leg_times.progress.take() else {
            return Ok(());
        };
        let revision = (self.revision, map.directed_route_revision());
        let info = self.lines.get(line).ok_or(invalid)?;
        let cursor = cursor.ok_or(invalid)?;
        if self.leg_times.range(cursor..).next().map(|(&id, _)| id) != Some(line)
            || saved.nominal.len() >= info.stops.len()
        {
            return Err(invalid);
        }
        if self.leg_times.progress_revision.is_some_and(|saved| saved != revision) {
            // Edits can supersede an unfinished line before the next timing update.
            return Ok(());
        }
        if self.timing_ready(line) {
            return Err(invalid);
        }

        // Independently verify the saved prefix against the current graph and
        // berths. A matching prefix includes the heap order, partial trace,
        // distance and all completed legs. Keep the saved work for the next tick.
        let mut expected = ScopedLineTiming::default();
        let same = |expected: &ScopedLineTiming| {
            saved.nominal == expected.nominal
                && saved.goal == expected.goal
                && saved.path == expected.path
                && saved.segment == expected.segment
                && saved.distance.to_bits() == expected.distance.to_bits()
                && match (&saved.search, &expected.search) {
                    (None, None) => true,
                    (Some(a), Some(b)) => a.same_frontier(b),
                    _ => false,
                }
        };
        if self.leg_times.progress_revision.is_some() {
            let mut work = self.leg_times.progress_work;
            if self.advance_scoped_timing(map, info, &mut expected, &mut work)
                != Err(ConnectionError::WorkLimit)
                || !same(&expected)
            {
                return Err(invalid);
            }
        } else {
            // Older markers have no work count. Find the checkpoint by advancing
            // the trusted search one unit at a time until it matches or finishes.
            let mut spent = 0;
            loop {
                let mut work = usize::from(spent != 0);
                if self.advance_scoped_timing(map, info, &mut expected, &mut work)
                    != Err(ConnectionError::WorkLimit)
                {
                    return Err(invalid);
                }
                if same(&expected) {
                    self.leg_times.progress_work = spent;
                    break;
                }
                spent += 1;
            }
        }
        self.leg_times.progress_revision = Some(revision);
        self.leg_times.progress = Some((line, saved));
        Ok(())
    }
}

const SCOPED_TIMING_WORK_PER_UPDATE: usize = 16_384;

fn update_scoped_leg_times(map: &Map, transit: &mut Transit, mut work: usize) {
    use std::ops::Bound::{Excluded, Included, Unbounded};
    while let Some(start) = transit.leg_times.next {
        if spend_water_work(&mut work, 1).is_err() {
            break;
        }
        let Some((&line, _)) = transit.leg_times.range((Included(start), Unbounded)).next() else {
            transit.leg_times.next = None;
            break;
        };
        if transit.refresh_scoped_leg_times(map, line, &mut work) == Err(ConnectionError::WorkLimit)
        {
            break;
        }
        transit.leg_times.next = transit
            .leg_times
            .range((Excluded(line), Unbounded))
            .next()
            .map(|(&line, _)| line);
    }
}

/// Returns whether transit took over cancellation. An onboard rider keeps the
/// ride and decision until alighting, even when the destination is demolished.
pub fn on_route_cancelled(human: &mut HumanEnt, resources: &Resources) -> bool {
    if human.location.is_transit() {
        if let Some(Destination::Building(id)) = human.router.target_dest {
            if resources.read::<Map>().get(id).is_none() {
                human.router.defer_replan();
            }
        }
        return true;
    }
    if matches!(
        human.router.cur_step(),
        Some(RoutingStep::WaitAtStop { .. })
    ) && human.collider.is_none()
    {
        Router::force_detach(None, human, human.trans.pos, resources);
    }
    false
}

fn walkable_egress(map: &Map, position: Vec3) -> Vec3 {
    map.nearest_lane(position, LaneKind::Walking, None)
        .and_then(|lane| map.get(lane))
        .map(|lane| lane.points.project_segment(position).0)
        .unwrap_or_else(|| {
            let z = map
                .environment()
                .height(position.xy())
                .unwrap_or(position.z);
            position.xy().z(z)
        })
}

fn detach_for_replan(
    transit: &mut Transit,
    id: HumanID,
    human: &mut HumanEnt,
    position: Vec3,
    resources: &Resources,
    excluded_line: Option<LineID>,
) {
    resources.write::<JourneyStats>().discard_plan(id);
    if let Some(destination) = human.router.target_dest {
        let started = human.router.trip_start;
        let exclusions = transit
            .trip_exclusions
            .entry(id)
            .or_insert_with(|| TripExclusions {
                destination,
                started,
                all_lines: false,
                lines: BTreeSet::new(),
            });
        if !exclusions.matches(&human.router) {
            *exclusions = TripExclusions {
                destination,
                started,
                all_lines: false,
                lines: BTreeSet::new(),
            };
        }
        match excluded_line {
            Some(line) => {
                exclusions.lines.insert(line);
            }
            None => exclusions.all_lines = true,
        }
    }
    Router::force_detach(Some(id), human, position, resources);
}

pub fn on_vehicle_dropped(sim: &mut Simulation, vehicle: VehicleID, position: Vec3) {
    let (world, resources) = sim.world_res();
    let mut transit = resources.write::<Transit>();
    let Some(run) = transit.runs.remove(&vehicle) else {
        return;
    };
    transit.legs.remove(&vehicle);
    let mut egress = None;
    world.humans.edit_each(|id, human| {
        if human.location == Location::Transit(vehicle) {
            let egress =
                *egress.get_or_insert_with(|| walkable_egress(&resources.read::<Map>(), position));
            detach_for_replan(&mut transit, id, human, egress, resources, Some(run.line));
        }
    });
}

pub fn on_topology_changed(sim: &mut Simulation) {
    if sim.read::<Transit>().stops.is_empty() {
        return;
    }
    let (world, resources) = sim.world_res();
    resources.write::<JourneyStats>().topology_changed();
    revalidate_stops(world, resources, true);
    rail::revalidate_rail(resources);
    crate::utils::scheduler::drain_commands(sim);
}

/// Junction rules or turn policy changed the driving graph. The walking graph and
/// the stops stay as they were, but every saved search frontier was grown on the
/// old turns: passenger searches start again, and rail work is checked again, so
/// that nothing saved describes turns the map no longer allows.
pub fn on_driving_policy_changed(sim: &mut Simulation) {
    if sim.read::<Transit>().leg_times.epoch != 0 {
        scoped_transit_revision(&sim.resources, true);
    }
    sim.resources.write::<JourneyStats>().topology_changed();
    rail::revalidate_rail(&sim.resources);
}

pub fn transit_stop_update(world: &mut World, resources: &mut Resources) {
    if resources.read::<Transit>().leg_times.next.is_some() {
        update_scoped_leg_times(
            &resources.read::<Map>(),
            &mut resources.write::<Transit>(),
            SCOPED_TIMING_WORK_PER_UPDATE,
        );
    }
    if !resources.read::<Transit>().stops.is_empty()
        && elapsed_ticks(resources).0 % STOP_RECHECK_TICKS == 0
    {
        revalidate_stops(world, resources, false);
    }
}

fn revalidate_stops(world: &mut World, resources: &Resources, topology_edited: bool) {
    let mut transit = resources.write::<Transit>();
    if transit.stops.is_empty() {
        return;
    }
    let map = resources.read::<Map>();
    let now = elapsed_ticks(resources);
    let mut moved = BTreeSet::new();
    let mut removed = BTreeSet::new();
    let mut changed_lanes = false;
    let rail = resources.read::<RailTransit>();
    let Transit { stops, berths, .. } = &mut *transit;
    for (id, stop) in stops.iter_mut() {
        if rail.platforms.contains_key(&id) {
            continue;
        }
        let Some((walk, berth)) = resolve_stop(&map, stop.pos, stop.dir) else {
            removed.insert(id);
            continue;
        };
        let previous = berths.insert(id, berth);
        changed_lanes |= previous.is_none_or(|previous| previous.lane != berth.lane);
        if previous != Some(berth) || stop.walk_pos != walk || stop.berth != berth.pos {
            stop.walk_pos = walk;
            stop.berth = berth.pos;
            moved.insert(id);
        }
    }
    if !removed.is_empty() {
        remove_stops(world, resources, &map, &mut transit, &removed, now);
    }
    if changed_lanes {
        transit.rebuild_berth_index();
    }
    if !moved.is_empty() || !removed.is_empty() {
        transit.revision += 1;
    }
    if topology_edited || !moved.is_empty() {
        let lines: Vec<_> = transit
            .lines
            .iter()
            .filter(|(_, line)| {
                !rail.lines.contains_key(&line.id)
                    && (topology_edited || line.stops.iter().any(|stop| moved.contains(stop)))
            })
            .map(|(id, _)| id)
            .collect();
        for line in lines {
            if transit.lines[line].stops.iter().any(|stop| moved.contains(stop)) {
                resources.write::<JourneyStats>().pattern_changed(line);
            }
            refresh_line_times(&map, &mut transit, line);
        }
    }

    let mut reroute = Vec::new();
    for (&id, run) in &transit.runs {
        let Some(vehicle) = world.vehicles.get(id) else {
            continue;
        };
        let Some(&target) = transit
            .lines
            .get(run.line)
            .and_then(|line| line.stops.get(run.next_stop_idx))
        else {
            continue;
        };
        let bad_route = vehicle.it.get_route().is_some_and(|route| {
            route.cur.raw_points(&map).is_none()
                || route
                    .reversed_route
                    .iter()
                    .any(|traversal| traversal.raw_points(&map).is_none())
        });
        let moved_origin = transit
            .legs
            .get(&id)
            .and_then(|leg| leg.from)
            .is_some_and(|start| moved.contains(&start) || removed.contains(&start));
        let changed_target = vehicle
            .it
            .target()
            .zip(transit.berths.get(&target))
            .is_some_and(|(current, berth)| current != berth.target());
        if moved.contains(&target)
            || (run.dwell_until.is_none()
                && (moved_origin
                    || bad_route
                    || changed_target
                    || (topology_edited && vehicle.it.is_wait_for_reroute().is_some())))
        {
            reroute.push(id);
        }
    }
    for id in reroute {
        transit.runs.get_mut(&id).unwrap().dwell_until = None;
        service::begin_leg(&mut transit, &map, id, &mut world.vehicles[id], now, None);
    }
}

#[cfg(test)]
mod scoped_timing_tests {
    use super::*;
    use crate::tests::TestCtx;
    use common::saveload::{Bincode, Encoder};
    use geom::vec3;

    #[test]
    fn p11_mini_idle_line_picks_up_a_shortcut_without_moving_either_berth() {
        let mut ctx = TestCtx::new();
        let west = vec3(130.0, 130.0, 0.0);
        let east = vec3(330.0, 130.0, 0.0);
        ctx.build_roads(&[west, vec3(130.0, 350.0, 0.0), vec3(330.0, 350.0, 0.0), east]);
        ctx.build_roads(&[vec3(60.0, 130.0, 0.0), west]);
        ctx.build_roads(&[east, vec3(420.0, 130.0, 0.0)]);
        let add_stops = {
            let map = ctx.g.map();
            [90.0, 390.0].map(|x| {
                let lane = map
                    .lanes()
                    .values()
                    .find(|lane| {
                        lane.kind == LaneKind::Driving
                            && lane.points.first().x < lane.points.last().x
                            && lane.points.first().x < x
                            && lane.points.last().x > x
                            && (lane.points.first().y - west.y).abs() < 5.0
                    })
                    .unwrap();
                let (pos, dir) = lane.points.point_dir_along(lane.points.length() * 0.5);
                WorldCommand::TransitAddStop { pos, dir: dir.xy() }
            })
        };
        ctx.apply(&add_stops);
        let stops = ctx.g.read::<Transit>().stops.keys().collect::<Vec<_>>();
        assert_eq!(stops.len(), 2);
        ctx.apply(&[WorldCommand::TransitCreateLine {
            stops: stops.clone(),
        }]);
        let (line, previous, berths) = {
            let transit = ctx.g.read::<Transit>();
            let line = transit.lines.keys().next().unwrap();
            let previous = transit.directed_leg_times(line).unwrap().0.to_vec();
            (
                line,
                previous,
                stops
                    .iter()
                    .map(|stop| transit.berths[stop])
                    .collect::<Vec<_>>(),
            )
        };
        let shortcut = {
            let mut map = ctx.g.map_mut();
            let from = map.project(west, 0.0, ProjectFilter::INTER);
            let to = map.project(east, 0.0, ProjectFilter::INTER);
            let (_, road) = map
                .make_connection(
                    from,
                    to,
                    None,
                    &crate::map::LanePatternBuilder::new().build(),
                )
                .unwrap();
            road
        };
        let fresh = line_times(&ctx.g.map(), &berths).next().flatten().unwrap();
        assert!(fresh < previous[0]);
        scoped_transit_revision(&ctx.g.resources, true);
        assert!(ctx.g.read::<Transit>().directed_leg_times(line).is_none());
        ctx.g.write::<Transit>().lines[line].target_vehicles = 1;
        let dispatch = |sim: &mut Simulation| {
            let (world, resources) = sim.world_res();
            transit_dispatch_update(world, resources);
            crate::utils::scheduler::drain_commands(sim);
        };
        dispatch(&mut ctx.g);
        assert!(ctx.g.read::<Transit>().runs.is_empty());
        let refresh = |sim: &Simulation| {
            let mut transit = sim.write::<Transit>();
            // A scaled slice exercises the production cursor and frontier without
            // building thousands of road segments in a unit fixture.
            update_scoped_leg_times(&sim.map(), &mut transit, 3);
            transit.timing_ready(line)
        };
        assert!(!refresh(&ctx.g));
        let mut pending: Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        assert!(pending.read::<Transit>().directed_leg_times(line).is_none());
        let check_restart = |saved: &[u8], clean: &[u8]| {
            let mut reopened: Simulation =
                Bincode::decode(saved).expect("city with invalid timing work loads");
            let mut control: Simulation = Bincode::decode(clean).unwrap();
            assert!(reopened.read::<Transit>().leg_times.progress.is_none());
            assert!(reopened.read::<Transit>().directed_leg_times(line).is_none());
            assert_eq!(
                reopened.read::<Transit>().leg_times.next,
                control.read::<Transit>().leg_times.next,
            );
            let start = reopened.get_tick();
            for tick in start + 1..=start + 10_000 {
                for sim in [&mut reopened, &mut control] {
                    *sim.write::<crate::GameTime>() = crate::GameTime::new(Tick(tick));
                }
                let ready = refresh(&reopened);
                assert_eq!(ready, refresh(&control));
                dispatch(&mut reopened);
                dispatch(&mut control);
                if ready {
                    let reopened = reopened.read::<Transit>();
                    let control = control.read::<Transit>();
                    let times = reopened.directed_leg_times(line).unwrap();
                    assert_eq!(times.0[0], fresh);
                    assert_eq!(Some(times), control.directed_leg_times(line));
                    assert_eq!(reopened.runs.len(), 1);
                    assert_eq!(control.runs.len(), 1);
                    return;
                }
                assert!(reopened.read::<Transit>().runs.is_empty());
            }
            panic!("restarted timing never dispatched the line");
        };
        for invalid in [
            ScopedLineTiming {
                nominal: vec![1; stops.len()],
                ..Default::default()
            },
            ScopedLineTiming {
                path: vec![
                    crate::map::Traversable::new(
                        crate::map::TraverseKind::Lane(crate::map::LaneID::null()),
                        crate::map::TraverseDirection::Forward,
                    );
                    3
                ],
                segment: 1,
                ..Default::default()
            },
        ] {
            let (saved, clean) = {
                let progress = pending.write::<Transit>().leg_times.progress.take();
                let clean = Bincode::encode(&pending).unwrap();
                let mut transit = pending.write::<Transit>();
                transit.leg_times.progress = Some((line, invalid));
                drop(transit);
                let bytes = Bincode::encode(&pending).unwrap();
                pending.write::<Transit>().leg_times.progress = progress;
                (bytes, clean)
            };
            check_restart(&saved, &clean);
        }
        let mut last_pending = Bincode::encode(&ctx.g).unwrap();
        let mut completed_legs = false;
        let mut dispatch_tick = 0;
        let start = ctx.g.get_tick();
        for tick in start + 1..=start + 10_000 {
            *ctx.g.write::<crate::GameTime>() = crate::GameTime::new(Tick(tick));
            let ready = refresh(&ctx.g);
            dispatch(&mut ctx.g);
            if ready {
                dispatch_tick = tick;
                break;
            }
            completed_legs |= ctx.g.read::<Transit>().leg_times.progress.as_ref()
                .is_some_and(|(_, progress)| !progress.nominal.is_empty());
            last_pending = Bincode::encode(&ctx.g).unwrap();
        }
        assert!(completed_legs && dispatch_tick > start + 1);
        assert_eq!(ctx.g.read::<Transit>().runs.len(), 1);
        pending = Bincode::decode(&last_pending).unwrap();
        let mut legacy: Simulation = {
            pending.write::<Transit>().leg_times.progress_revision = None;
            let bytes = Bincode::encode(&pending).unwrap();
            Bincode::decode(&bytes).unwrap()
        };
        pending = Bincode::decode(&last_pending).unwrap();
        {
            let mut transit = pending.write::<Transit>();
            let (_, progress) = transit.leg_times.progress.as_mut().unwrap();
            progress.nominal[0] = 1;
        }
        let saved = Bincode::encode(&pending).unwrap();
        pending.write::<Transit>().leg_times.progress = None;
        check_restart(&saved, &Bincode::encode(&pending).unwrap());
        pending = Bincode::decode(&last_pending).unwrap();
        *legacy.write::<crate::GameTime>() = crate::GameTime::new(Tick(dispatch_tick));
        assert!(refresh(&legacy), "reloading an older valid marker delayed publication");
        dispatch(&mut legacy);
        *pending.write::<crate::GameTime>() = crate::GameTime::new(Tick(dispatch_tick));
        assert!(refresh(&pending), "reloading delayed timing publication");
        dispatch(&mut pending);
        for sim in [&ctx.g, &pending, &legacy] {
            let transit = sim.read::<Transit>();
            assert_eq!(transit.runs.len(), 1);
            assert!(transit.headway(line).is_some());
        }
        let timings = |sim: &Simulation| {
            let transit = sim.read::<Transit>();
            assert!(stops
                .iter()
                .map(|stop| transit.berths[stop])
                .eq(berths.iter().copied()));
            transit.directed_leg_times(line).unwrap().0[0]
        };
        assert_eq!(timings(&ctx.g), fresh);
        assert_eq!(timings(&pending), fresh);
        let resumed: Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        assert_eq!(timings(&resumed), fresh);
        ctx.g.map_mut().remove_road(shortcut);
        scoped_transit_revision(&ctx.g.resources, true);
        assert!(ctx
            .g
            .write::<Transit>()
            .refresh_scoped_leg_times(&ctx.g.map(), line, &mut 10_000)
            .unwrap());
        assert_eq!(timings(&ctx.g), previous[0]);
    }
}

pub(crate) const STOP_ACCESS_REACH: f32 = 12.0;
const STOP_INDEX_CELL: f32 = 32.0;

fn stop_cell(pos: Vec2) -> (i32, i32) {
    (
        (pos.x / STOP_INDEX_CELL).floor() as i32,
        (pos.y / STOP_INDEX_CELL).floor() as i32,
    )
}

pub(crate) struct ScopedStops {
    revision: u64,
    before: Vec<(StopID, Vec3, Vec2, Vec3, Berth)>,
    patches: Vec<(StopID, Vec3, Berth)>,
}

impl ScopedStops {
    pub(crate) fn matches(&self, sim: &Simulation) -> bool {
        let transit = sim.read::<Transit>();
        self.revision == transit.revision
            && self.before.iter().all(|&(id, pos, dir, walk, berth)| {
                transit
                    .stops
                    .get(id)
                    .is_some_and(|stop| stop.pos == pos && stop.dir == dir && stop.walk_pos == walk)
                    && transit.berths.get(&id) == Some(&berth)
            })
    }
}

pub(crate) fn prepare_scoped_stops(
    sim: &Simulation,
    projected: &Map,
    lanes: &BTreeSet<LaneID>,
    areas: &[AABB],
    work: &mut usize,
) -> Result<ScopedStops, Rejection> {
    let charge = |work: &mut usize, amount: usize| {
        spend_water_work(work, amount).map_err(|_| Rejection::RoadWorkLimit)
    };
    let transit = sim.read::<Transit>();
    let rail = sim.read::<RailTransit>();
    let mut ids = BTreeSet::new();
    for lane in lanes {
        charge(work, 1)?;
        if let Some(stops) = transit.stops_by_lane.get(lane) {
            charge(work, stops.len())?;
            ids.extend(stops);
        }
    }
    for bounds in areas {
        let bounds = bounds.expand(STOP_ACCESS_REACH.max(rail::SCOPED_EGRESS_REACH));
        let (left, bottom) = stop_cell(bounds.ll);
        let (right, top) = stop_cell(bounds.ur);
        charge(
            work,
            (left.abs_diff(right) as usize + 1).saturating_mul(bottom.abs_diff(top) as usize + 1),
        )?;
        for x in left..=right {
            for y in bottom..=top {
                if let Some(stops) = transit.stops_by_cell.get(&(x, y)) {
                    charge(work, stops.len())?;
                    ids.extend(stops);
                }
            }
        }
    }
    let mut patches = Vec::new();
    let mut before = Vec::new();
    for id in ids {
        charge(work, 1)?;
        if rail.platforms.contains_key(&id) {
            rail.check_scoped_egress(projected, id, work)?;
            continue;
        }
        let stop = transit.stops.get(id).ok_or(Rejection::MissingReference)?;
        let current = transit.berths.get(&id).ok_or(Rejection::BusyConflict)?;
        before.push((id, stop.pos, stop.dir, stop.walk_pos, *current));
        let bounds = AABB::centered(stop.pos.xy(), Vec2::splat(2.0 * BERTH_REACH));
        projected
            .spatial_map()
            .reserve_construction_query(bounds, work)
            .map_err(|_| Rejection::RoadWorkLimit)?;
        let mut roads = Vec::new();
        for road in stop_roads(projected, stop.pos) {
            charge(work, 1 + road.n_lanes())?;
            for (lane, _) in road.lanes_iter() {
                if let Some(lane) = projected.get(lane) {
                    charge(work, lane.points.len())?;
                }
            }
            roads.push(road);
        }
        let (walk, berth) =
            resolve_stop_on_roads(projected, stop.pos, stop.dir, roads.into_iter(), None)
                .map_err(Rejection::LandDenied)?
                .ok_or(Rejection::BusyConflict)?;
        // An existing rider or active run may depend on the exact bay and
        // egress. Offset changes on the same physical approach are admissible.
        if !walk.is_close(stop.walk_pos, 0.01)
            || !berth.pos.is_close(current.pos, 0.01)
            || berth.dir.dot(current.dir) < 0.999
        {
            return Err(Rejection::BusyConflict);
        }
        if *current != berth || stop.walk_pos != walk {
            patches.push((id, walk, berth));
        }
    }
    Ok(ScopedStops {
        revision: transit.revision,
        before,
        patches,
    })
}

pub(crate) fn apply_scoped_stops(sim: &Simulation, ScopedStops { patches, .. }: ScopedStops) {
    if patches.is_empty() {
        return;
    }
    let mut transit = sim.write::<Transit>();
    for (id, walk, berth) in patches {
        let old = transit
            .berths
            .insert(id, berth)
            .expect("prepared transit berth");
        if let Some(stops) = transit.stops_by_lane.get_mut(&old.lane) {
            stops.remove(&id);
        }
        transit
            .stops_by_lane
            .entry(berth.lane)
            .or_default()
            .insert(id);
        let stop = &mut transit.stops[id];
        stop.walk_pos = walk;
        stop.berth = berth.pos;
    }
    transit.revision += 1;
}
