use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};
use std::ops::Bound::{Excluded, Unbounded};

use geom::{Vec2, Vec3};
use ordered_float::OrderedFloat;
use prototypes::{Money, Tick, TICKS_PER_HOUR, TICKS_PER_REALTIME_SECOND};
use serde::{Deserialize, Serialize};

use super::{LineID, RoutingStep, StopID, Transit};
use crate::map::{Map, PathKind, Pathfinder, RouteSearch, TraverseDirection};
use crate::map_dynamic::transit::{
    RailSchedule, RailTransit, ServiceMode, TramTransit, TransitLine, TransitStop, GIVE_UP_TICKS,
    WAIT_NOT_STARTED,
};
use crate::map_dynamic::{BusRun, Itinerary, ItineraryTarget};
use crate::transportation::Location;

const NEAREST_STOPS: usize = 3;
const TRANSFER_STOPS: usize = 8;
const TRANSFER_RADIUS: f32 = 250.0;
const MAX_TRANSFER_LABELS: usize = 256;
const ROUTE_EXPANSIONS_PER_SLICE: usize = 512;
const ROUTE_CANDIDATES_PER_SLICE: usize = 64;
const MAX_CACHED_TRANSFERS: usize = 1_024;
const STOP_ACCESS_RADIUS: f32 = 600.0;
const CAR_SPEED: f64 = 10.0;
const PARKING_SECONDS: f64 = 120.0;
const VALUE_OF_TIME_PER_GAME_HOUR: Money = Money::new_bucks(20);
// Allow the pedestrian to accelerate and the router to enter the queue.
const BOARDING_SETUP_TICKS: f64 = TICKS_PER_REALTIME_SECOND as f64;
// Require a meaningful saving over the routed walk even if the traveler has a car.
const MIN_WALK_SAVINGS: f64 = 0.07;
const COST_EPSILON: f64 = 0.01;

type TransferWalks = BTreeMap<(StopID, StopID), Option<(f32, ValidatedWalk)>>;

type RideOrdinals = [Option<(u8, u8)>; 2];

type StopWalks<'a> = Vec<(f64, &'a TransitStop, ValidatedWalk)>;

#[derive(Serialize, Deserialize)]
pub(in crate::map_dynamic) struct PendingSearch {
    pub born: Tick,
    /// When the trip first had to wait for a search. Restarts keep it.
    enqueued: Tick,
    pub revision: (u64, u64),
    pub origin: Vec3,
    pub destination: Vec3,
    endpoints: [EndpointProgress; 2],
    transfer_graph: u64,
    transfer: TransferProgress,
    best_transfer: Option<StoredTransfer>,
    work: SearchWork,
}

#[derive(Default, Serialize, Deserialize)]
struct EndpointProgress {
    checked: usize,
    #[serde(
        deserialize_with = "crate::world_command::bounded_command_vec::<_, _, TRANSFER_STOPS>"
    )]
    walks: Vec<(StopID, f64, ValidatedWalk)>,
}

#[derive(Clone, Copy, Default, Eq, Ord, PartialEq, PartialOrd, Serialize, Deserialize)]
struct TransferPosition {
    access: usize,
    line: usize,
    call: usize,
    neighbor: usize,
}

#[derive(Default, Serialize, Deserialize)]
struct TransferProgress {
    position: TransferPosition,
    reachable: usize,
    scored_labels: usize,
}

impl PendingSearch {
    pub fn new(born: Tick, revision: (u64, u64), origin: Vec3, destination: Vec3) -> Self {
        Self {
            born,
            enqueued: born,
            revision,
            origin,
            destination,
            endpoints: Default::default(),
            transfer_graph: 0,
            transfer: TransferProgress::default(),
            best_transfer: None,
            work: SearchWork::default(),
        }
    }

    pub fn enqueued(&self) -> Tick {
        self.enqueued
    }

    pub fn aged_from(mut self, enqueued: Tick) -> Self {
        self.enqueued = enqueued.min(self.born);
        self
    }

    pub fn valid(&self) -> bool {
        self.enqueued <= self.born
            && self.origin.is_finite()
            && self.destination.is_finite()
            && self.endpoints.iter().enumerate().all(|(end, progress)| {
                progress.walks.len() <= progress.checked
                    && progress.walks.iter().all(|(_, ticks, walk)| {
                        ticks.is_finite()
                            && *ticks >= 0.0
                            && walk.start.is_finite()
                            && walk.end.is_finite()
                            && if end == 0 {
                                walk.start == self.origin
                            } else {
                                walk.end == self.destination
                            }
                    })
            })
            && self.work.valid()
            && self.transfer.position.access < TRANSFER_STOPS
            && self.transfer.position.call < 30
            && self.transfer.reachable < TRANSFER_STOPS
            && self.best_transfer.as_ref().is_none_or(|best| {
                [best.ticks, best.first.ticks, best.second.ticks]
                    .into_iter().all(|ticks| ticks.is_finite() && ticks >= 0.0)
                    && [best.first.board_ordinal, best.first.alight_ordinal,
                        best.second.board_ordinal, best.second.alight_ordinal]
                        .into_iter().all(|ordinal| ordinal < 30)
            })
    }

    /// `served` holds the stops of every line that is running.
    pub fn prove_work(&self, transit: &Transit, served: &BTreeSet<StopID>, map: &Map) -> bool {
        self.work.prove(transit, served, map)
    }

    pub fn prove_walks(&self, transit: &Transit, map: &Map) -> bool {
        let valid_stop_walks = self.endpoints.iter().enumerate().all(|(end, progress)| {
            progress.walks.iter().all(|(id, _, walk)| {
                transit.stops.get(*id).is_some_and(|stop| {
                    let (from, to) = if end == 0 {
                        (self.origin, stop.walk_pos)
                    } else {
                        (stop.walk_pos, self.destination)
                    };
                    walk.proves(from, to, map)
                })
            })
        });
        valid_stop_walks
            && self.best_transfer.as_ref().is_none_or(|best| {
                let stops = transit
                    .stops
                    .get(best.first.alight)
                    .zip(transit.stops.get(best.second.board));
                stops.is_some_and(|(from, to)| best.walk.proves(from.walk_pos, to.walk_pos, map))
            })
    }
}

#[cfg(test)]
impl SearchWork {
    fn is_idle(&self) -> bool {
        self.endpoints.iter().all(Neighborhood::is_idle)
            && self.interchange.is_none()
            && self.route.is_none()
            && !self.transfer_complete
            && self.comparisons.is_none()
    }
}

#[cfg(test)]
impl Neighborhood {
    fn is_idle(&self) -> bool {
        self.cell == 0 && self.after.is_none() && self.ranked.is_empty() && self.ordered.is_empty()
    }
}

#[cfg(test)]
impl PendingSearch {
    pub(in crate::map_dynamic) fn has_work(&self) -> bool {
        !self.work.is_idle()
    }
}

/// The frontier of the metered search, saved so that a resumed search
/// spends its allowance exactly like the uninterrupted one.
#[derive(Default, Serialize, Deserialize)]
struct SearchWork {
    endpoints: [Neighborhood; 2],
    interchange: Option<(TransferPosition, Neighborhood)>,
    route: Option<((Vec3, Vec3, PathKind), Option<RouteSearch>)>,
    transfer_complete: bool,
    comparisons: Option<(Option<Vec3>, [Option<f64>; 3])>,
}

const MAX_SAVED_NEIGHBORS: usize = 1 << 18;

#[derive(Default, Serialize, Deserialize)]
struct Neighborhood {
    cell: usize,
    after: Option<StopID>,
    #[serde(with = "ranked_stops")]
    ranked: BTreeSet<(OrderedFloat<f32>, StopID)>,
    #[serde(
        deserialize_with = "crate::world_command::bounded_command_vec::<_, _, MAX_SAVED_NEIGHBORS>"
    )]
    ordered: Vec<StopID>,
}

mod ranked_stops {
    use super::{BTreeSet, OrderedFloat, StopID, MAX_SAVED_NEIGHBORS};
    use serde::de::Error;

    pub fn serialize<S: serde::Serializer>(
        ranked: &BTreeSet<(OrderedFloat<f32>, StopID)>,
        serializer: S,
    ) -> Result<S::Ok, S::Error> {
        serializer.collect_seq(ranked.iter().map(|&(distance, id)| (distance.0, id)))
    }

    pub fn deserialize<'de, D: serde::Deserializer<'de>>(
        deserializer: D,
    ) -> Result<BTreeSet<(OrderedFloat<f32>, StopID)>, D::Error> {
        let saved: Vec<(f32, StopID)> =
            crate::world_command::bounded_command_vec::<_, _, MAX_SAVED_NEIGHBORS>(deserializer)?;
        let count = saved.len();
        let ranked: BTreeSet<_> = saved
            .into_iter()
            .map(|(distance, id)| (OrderedFloat(distance), id))
            .collect();
        if ranked.len() != count || ranked.iter().any(|(distance, _)| !distance.is_finite()) {
            return Err(D::Error::custom("saved stop ranking is inconsistent"));
        }
        Ok(ranked)
    }
}

impl Neighborhood {
    fn stops(&self) -> impl Iterator<Item = StopID> + '_ {
        self.after
            .into_iter()
            .chain(self.ranked.iter().map(|&(_, id)| id))
            .chain(self.ordered.iter().copied())
    }
}

impl SearchWork {
    fn valid(&self) -> bool {
        let neighborhoods = || {
            self.endpoints
                .iter()
                .chain(self.interchange.iter().map(|(_, progress)| progress))
        };
        neighborhoods().all(|progress| {
            progress.ordered.iter().collect::<BTreeSet<_>>().len() == progress.ordered.len()
        }) && self.interchange.as_ref().is_none_or(|(key, _)| {
            key.access < TRANSFER_STOPS && key.call < 30
        }) && self.route.as_ref().is_none_or(|((from, to, _), _)| {
            from.is_finite() && to.is_finite()
        }) && self.comparisons.as_ref().is_none_or(|(car, distances)| {
            car.is_none_or(Vec3::is_finite) && distances.iter().flatten().all(|d| !d.is_nan())
        })
    }

    fn prove(&self, transit: &Transit, served: &BTreeSet<StopID>, map: &Map) -> bool {
        self.valid()
            && self
                .endpoints
                .iter()
                .chain(self.interchange.iter().map(|(_, progress)| progress))
                .flat_map(Neighborhood::stops)
                .all(|id| transit.stops.contains_key(id) && served.contains(&id))
            && self.route.as_ref().is_none_or(|((_, _, kind), search)| {
                search
                    .as_ref()
                    .is_none_or(|search| search.kind() == *kind && search.belongs_to(map))
            })
    }
}

pub(super) struct SearchSlice<'a> {
    pending: &'a mut PendingSearch,
    shared_work: &'a mut usize,
    route_work: usize,
    candidates: usize,
    /// No ride that starts or ends with a longer walk than this is of any use.
    walk_cutoff: f64,
    pub deferred: bool,
    /// The ride still beats walking. Only a confirmed drive can displace it.
    pub prefer_car: bool,
}

impl<'a> SearchSlice<'a> {
    pub fn new(pending: &'a mut PendingSearch, shared_work: &'a mut usize) -> Self {
        Self {
            pending,
            shared_work,
            route_work: ROUTE_EXPANSIONS_PER_SLICE,
            candidates: ROUTE_CANDIDATES_PER_SLICE,
            walk_cutoff: f64::INFINITY,
            deferred: false,
            prefer_car: false,
        }
    }

    fn visit_candidate(&mut self) -> bool {
        if self.candidates == 0 || *self.shared_work == 0 {
            self.deferred = true;
            return false;
        }
        self.candidates -= 1;
        *self.shared_work -= 1;
        true
    }

    fn route(&mut self, from: Vec3, to: Vec3, map: &Map, kind: PathKind) -> Option<Itinerary> {
        let key = (from, to, kind);
        let (old_key, search) = self.pending.work.route.get_or_insert((key, None));
        if *old_key != key {
            *old_key = key;
            *search = None;
        }
        let allowance = self.route_work.min(*self.shared_work);
        let mut remaining = allowance;
        let result = Itinerary::route_with_work(
            self.pending.born,
            from,
            None,
            ItineraryTarget::Position(to),
            map,
            kind,
            search,
            &mut remaining,
        );
        let spent = allowance - remaining;
        self.route_work -= spent;
        *self.shared_work -= spent;
        match result {
            std::task::Poll::Pending => {
                self.deferred = true;
                None
            }
            std::task::Poll::Ready(route) => route,
        }
    }

    fn compare_distance(
        &mut self,
        index: usize,
        car: Option<Vec3>,
        from: Vec3,
        to: Vec3,
        map: &Map,
        kind: PathKind,
    ) -> Option<f64> {
        let (old_car, distances) = self
            .pending
            .work
            .comparisons
            .get_or_insert((car, [None; 3]));
        if *old_car != car {
            *old_car = car;
            distances[1..].fill(None);
        }
        if let Some(distance) = distances[index] {
            return Some(distance);
        }
        let distance = self
            .route(from, to, map, kind)
            .and_then(|it| itinerary_distance(&it, from, to, map, kind))
            .map_or(f64::INFINITY, f64::from);
        if self.deferred {
            return None;
        }
        self.pending.work.comparisons.as_mut().unwrap().1[index] = Some(distance);
        Some(distance)
    }
}

#[derive(Clone, Copy, Default)]
struct FareQuote {
    until: f64,
    paid: f64,
}

impl FareQuote {
    fn from_credit(now: Tick, credit: Option<(Tick, Money)>) -> Self {
        credit.map_or_else(Self::default, |(started, paid)| Self {
            until: started
                .0
                .saturating_add(Transit::FARE_WINDOW_TICKS)
                .saturating_sub(now.0) as f64,
            paid: fare_ticks(paid),
        })
    }

    fn charge(self, boarding: f64, fare: f64) -> (f64, Self) {
        if boarding < self.until {
            (
                (fare - self.paid).max(0.0),
                Self {
                    paid: fare.max(self.paid),
                    ..self
                },
            )
        } else {
            (
                fare,
                Self {
                    until: boarding + Transit::FARE_WINDOW_TICKS as f64,
                    paid: fare,
                },
            )
        }
    }
}

fn fare_ticks(fare: Money) -> f64 {
    fare.inner() as f64 / VALUE_OF_TIME_PER_GAME_HOUR.inner() as f64 * TICKS_PER_HOUR as f64
}

/// A single market pass can compare thousands of applicants to the same
/// vacancy. Build the running-service index only on the first walking gap.
#[derive(Default)]
pub(in crate::map_dynamic) struct ServedStops {
    cells: BTreeMap<(crate::map::LaneID, i32, i32), Vec<StopID>>,
    lines: BTreeMap<StopID, Vec<LineID>>,
    limit: usize,
}

impl ServedStops {
    pub(in crate::map_dynamic) fn new(
        transit: &Transit,
        now: Tick,
        walking: &mut crate::economy::WalkingComponents,
        map: &Map,
    ) -> Self {
        if transit.runs.is_empty() {
            return Self::default();
        }
        // Group runs once. Use the planner's timetable, including its
        // rejection of suspended, missing and overdue departures.
        let mut counts = BTreeMap::new();
        for run in transit.runs.values() {
            *counts.entry(run.line).or_insert(0_u64) += 1;
        }
        let paths = TransitPaths::with_rail(transit, None, now, |network, id| {
            let count = (*counts.get(&id)?).min(u64::from(network.lines[id].target_vehicles));
            let (times, dwell) = network.directed_leg_times(id)?;
            (count > 0)
                .then(|| (times.iter().sum::<u64>() + times.len() as u64 * dwell).div_ceil(count))
        });
        let mut index = Self {
            limit: if paths.has_interchanges() {
                TRANSFER_STOPS
            } else {
                NEAREST_STOPS
            },
            ..Self::default()
        };
        for (&id, stop) in &paths.stops_by_id {
            let Some(component) = walking.component_at(map, stop.walk_pos) else {
                continue;
            };
            let (x, y) = TransitPaths::cell(stop.walk_pos.xy());
            index.cells.entry((component, x, y)).or_default().push(id);
            index.lines.insert(
                id,
                paths.stop_lines[&id]
                    .iter()
                    .map(|&(line, _)| line)
                    .collect(),
            );
        }
        index
    }

    pub(in crate::map_dynamic) fn at(
        &self,
        transit: &Transit,
        component: crate::map::LaneID,
        pos: Vec3,
        work: &mut usize,
    ) -> BTreeSet<LineID> {
        if self.limit == 0 {
            return BTreeSet::new();
        }
        let bound = Vec2::splat(STOP_ACCESS_RADIUS);
        let (left, bottom) = TransitPaths::cell(pos.xy() - bound);
        let (right, top) = TransitPaths::cell(pos.xy() + bound);
        let mut nearest = Vec::with_capacity(self.limit);
        for x in left..=right {
            for y in bottom..=top {
                for &id in self.cells.get(&(component, x, y)).into_iter().flatten() {
                    *work += 1;
                    let distance = pos.distance2(transit.stops[id].walk_pos);
                    if distance > STOP_ACCESS_RADIUS.powi(2) {
                        continue;
                    }
                    let key = (OrderedFloat(distance), id);
                    let at = nearest.partition_point(|entry| *entry < key);
                    if at < self.limit {
                        if nearest.len() == self.limit {
                            nearest.pop();
                        }
                        nearest.insert(at, key);
                    }
                }
            }
        }
        let mut lines = BTreeSet::new();
        for (_, stop) in nearest {
            *work += self.lines[&stop].len();
            lines.extend(self.lines[&stop].iter().copied());
        }
        lines
    }
}

pub(super) struct TransitPaths<'a> {
    transit: &'a Transit,
    lines: BTreeMap<LineID, ServiceLine<'a>>,
    stop_lines: BTreeMap<StopID, Vec<(LineID, usize)>>,
    stops: BTreeMap<(i32, i32), BTreeMap<StopID, &'a TransitStop>>,
    transfer_walks: RefCell<TransferWalks>,
    stops_by_id: BTreeMap<StopID, &'a TransitStop>,
    platform_walks: BTreeMap<StopID, f32>,
}

impl<'a> TransitPaths<'a> {
    #[cfg(test)]
    pub(super) fn new(
        transit: &'a Transit,
        now: Tick,
        headway: impl Fn(&Transit, LineID) -> Option<u64>,
    ) -> Self {
        Self::with_rail(transit, None, now, headway)
    }

    pub(super) fn with_rail(
        transit: &'a Transit,
        rail: Option<&RailTransit>,
        now: Tick,
        headway: impl Fn(&Transit, LineID) -> Option<u64>,
    ) -> Self {
        Self::with_modes(transit, rail, None, now, |transit, id, _| {
            headway(transit, id)
        })
    }

    pub(super) fn with_modes(
        transit: &'a Transit,
        rail: Option<&RailTransit>,
        tram: Option<&TramTransit>,
        now: Tick,
        headway: impl Fn(&Transit, LineID, ServiceMode) -> Option<u64>,
    ) -> Self {
        let mut paths = Self {
            transit,
            lines: BTreeMap::new(),
            stop_lines: BTreeMap::new(),
            stops: BTreeMap::new(),
            transfer_walks: RefCell::new(BTreeMap::new()),
            stops_by_id: BTreeMap::new(),
            platform_walks: BTreeMap::new(),
        };
        let mut runs = BTreeMap::<_, Vec<_>>::new();
        for (&bus, run) in &transit.runs {
            runs.entry(run.line).or_default().push((bus, run));
        }
        for (id, line) in &transit.lines {
            if line.suspended {
                continue;
            }
            let rail_line = rail.and_then(|rail| rail.lines.get(&id).map(|line| (rail, line)));
            let mode = transit.line_mode_with_overlays(tram, rail, id).road().unwrap_or(ServiceMode::Bus);
            let headway = if let Some((rail, config)) = rail_line {
                if rail.topology_dirty || line.target_vehicles == 0 || config.is_retiring() {
                    continue;
                }
                let cycle = config.leg_ticks.iter().sum::<u64>()
                    + config.leg_ticks.len() as u64 * config.schedule.dwell_ticks;
                config
                    .schedule
                    .headway_ticks
                    .max(cycle.div_ceil(u64::from(line.target_vehicles)))
            } else {
                let Some(headway) = headway(transit, id, mode) else {
                    continue;
                };
                headway
            };
            let Some(stops) = line
                .stops
                .iter()
                .map(|&id| transit.stops.get(id))
                .collect::<Option<Vec<_>>>()
            else {
                continue;
            };
            let (leg_ticks, dwell_ticks, departures) = if let Some((rail, config)) = rail_line {
                let predictions: Vec<_> = rail
                    .runs
                    .values()
                    .filter(|run| run.line == id)
                    .take(usize::from(line.target_vehicles))
                    .map(|run| run.forecast(config, now))
                    .collect();
                let Some(mut departures) = Departures::new(
                    now,
                    &config.leg_ticks,
                    config.schedule.dwell_ticks,
                    predictions.iter().map(|run| (run, None)),
                ) else {
                    continue;
                };
                departures.rail_calendar = Some((now, config.schedule, config.next_slot));
                (
                    config.leg_ticks.iter().map(|&ticks| ticks as f64).collect(),
                    config.schedule.dwell_ticks,
                    Some(departures),
                )
            } else {
                match transit.directed_leg_times_for(id, mode) {
                    Some((times, dwell)) => {
                        let active_runs = runs
                            .get(&id)
                            .into_iter()
                            .flatten()
                            .take(usize::from(line.target_vehicles))
                            .map(|&(bus, run)| (run, transit.recovery_leg_ticks(bus, run)));
                        let Some(departures) = Departures::new(now, times, dwell, active_runs)
                        else {
                            continue;
                        };
                        (
                            times.iter().map(|&ticks| ticks as f64).collect(),
                            dwell,
                            Some(departures),
                        )
                    }
                    None => (
                        stops
                            .iter()
                            .zip(stops.iter().cycle().skip(1))
                            .map(|(from, to)| {
                                travel_ticks(
                                    from.berth.distance(to.berth),
                                    f64::from(mode.estimate_speed()),
                                )
                            })
                            .collect(),
                        if mode == ServiceMode::Tram {
                            mode.spec().dwell_ticks
                        } else {
                            0
                        },
                        None,
                    ),
                }
            };
            let fare_ticks = fare_ticks(line.fare);
            paths.lines.insert(
                id,
                ServiceLine {
                    line,
                    leg_ticks,
                    dwell_ticks: dwell_ticks as f64,
                    departures,
                    half_headway: headway as f64 * 0.5,
                    fare_ticks,
                },
            );
            for (index, stop) in stops.into_iter().enumerate() {
                let lines = paths.stop_lines.entry(stop.id).or_default();
                if lines.is_empty() {
                    paths
                        .stops
                        .entry(Self::cell(stop.walk_pos.xy()))
                        .or_default()
                        .insert(stop.id, stop);
                    paths.stops_by_id.insert(stop.id, stop);
                    if let Some((rail, _)) = rail_line {
                        paths.platform_walks.insert(stop.id, rail.platform_walk_metres(stop.id));
                    }
                }
                lines.push((id, index));
            }
        }
        paths
    }

    pub(super) fn has_service(&self) -> bool {
        !self.lines.is_empty()
    }

    pub(super) fn has_interchanges(&self) -> bool {
        self.lines.len() > 1
    }

    pub(super) fn needs_search_budget(&self) -> bool {
        self.has_interchanges()
            || self
                .lines
                .first_key_value()
                .is_some_and(|(_, service)| service.line.stops.len() > NEAREST_STOPS)
    }

    pub(super) fn winning_steps(
        &self,
        origin: Vec3,
        destination: Vec3,
        location: &Location,
        map: &Map,
        now: Tick,
        car_pos: Option<Vec3>,
        walk_speed: f64,
        credit: Option<(Tick, Money)>,
        mut search: Option<&mut SearchSlice<'_>>,
        allows_line: impl Fn(LineID) -> bool,
    ) -> Option<(Vec<RoutingStep>, Vec<ValidatedWalk>, RideOrdinals)> {
        if let Some(search) = search.as_deref_mut() {
            let graph = common::hash_u64(
                self.lines
                    .keys()
                    .copied()
                    .filter(|&line| allows_line(line))
                    .collect::<Vec<_>>(),
            );
            if search.pending.transfer_graph != graph {
                search.pending.transfer_graph = graph;
                search.pending.endpoints = Default::default();
                search.pending.transfer = TransferProgress::default();
                search.pending.best_transfer = None;
                search.pending.work = SearchWork::default();
            }
        }
        let credit = FareQuote::from_credit(now, credit);
        let distance = |search: Option<&mut SearchSlice<'_>>, index, from, to, kind| {
            if let Some(search) = search {
                search.compare_distance(index, car_pos, from, to, map, kind)
            } else {
                Some(
                    Itinerary::route(now, from, to, map, kind)
                        .and_then(|it| itinerary_distance(&it, from, to, map, kind))
                        .map_or(f64::INFINITY, f64::from),
                )
            }
        };
        let seconds = |metres: f64, speed: f64| metres / speed * TICKS_PER_REALTIME_SECOND as f64;
        let walk_ticks_for = |walk_distance: f64| {
            // An impossible walk stays infinite (PI-HOTFIX-0161-H review): a
            // straight-line estimate must never reject the only ride across
            // the gap — the bus is then the route, not an upgrade.
            if walk_distance.is_infinite() {
                f64::INFINITY
            } else {
                seconds(walk_distance, walk_speed)
            }
        };
        // A metered search learns what walking costs first. It is one route, and
        // a ride that cannot beat it is not worth routing the stops for.
        let early_walk = if search.is_some() {
            Some(walk_ticks_for(distance(
                search.as_deref_mut(),
                0,
                origin,
                destination,
                PathKind::Pedestrian,
            )?))
        } else {
            None
        };
        if let (Some(slice), Some(walk)) = (search.as_deref_mut(), early_walk) {
            slice.walk_cutoff = walk * (1.0 - MIN_WALK_SAVINGS);
        }
        let (mut access, mut egress) = if search.is_none() && !self.needs_search_budget() {
            self.route_stop_walks(
                self.nearest(origin, &allows_line),
                self.nearest(destination, &allows_line),
                origin,
                destination,
                |from, to| ValidatedWalk::route(now, from, to, map, walk_speed),
                &allows_line,
            )?
        } else {
            let mut endpoint = |end| {
                self.route_endpoint(
                    origin,
                    destination,
                    map,
                    now,
                    walk_speed,
                    end,
                    search.as_deref_mut(),
                    &allows_line,
                )
            };
            let access = endpoint(0)?;
            let egress = endpoint(1)?;
            (access, egress)
        };
        if search.as_ref().is_some_and(|search| search.deferred) {
            return None;
        }
        for (ticks, stop, _) in access.iter_mut().chain(&mut egress) {
            *ticks += self.platform_walk_ticks(stop.id, walk_speed);
        }
        let direct = self.best_ride(
            access.iter().map(|&(ticks, stop, _)| (ticks, stop)),
            egress.iter().map(|&(ticks, stop, _)| (ticks, stop)),
            credit,
            &allows_line,
        );
        // A change that cannot beat the ride or walking is of no use either.
        let cap = direct
            .as_ref()
            .map_or(f64::INFINITY, |ride| ride.ticks - COST_EPSILON)
            .min(early_walk.map_or(f64::INFINITY, |walk| walk * (1.0 - MIN_WALK_SAVINGS)));
        let transfer = (self.lines.len() > 1)
            .then(|| {
                self.best_transfer(&access, &egress, map, now, walk_speed, credit, cap, search.as_deref_mut(), &allows_line)
            })
            .flatten()
            .filter(|trip| {
                direct
                    .as_ref()
                    .is_none_or(|ride| trip.ticks + COST_EPSILON < ride.ticks)
            });
        if search.as_ref().is_some_and(|search| search.deferred) {
            return None;
        }
        let ticks = transfer
            .as_ref()
            .map(|trip| trip.ticks)
            .or_else(|| direct.as_ref().map(|ride| ride.ticks))?;
        let walk_ticks = match early_walk {
            Some(walk_ticks) => walk_ticks,
            None => walk_ticks_for(distance(
                search.as_deref_mut(),
                0,
                origin,
                destination,
                PathKind::Pedestrian,
            )?),
        };
        if ticks >= walk_ticks * (1.0 - MIN_WALK_SAVINGS) {
            return None;
        }
        if let Some(car) = car_pos {
            let access = distance(search.as_deref_mut(), 1, origin, car, PathKind::Pedestrian)?;
            let drive = distance(
                search.as_deref_mut(),
                2,
                car,
                destination,
                PathKind::Vehicle,
            )?;
            // A car nobody can walk to, or that cannot be driven to the
            // destination, is no alternative to the ride.
            if access.is_finite() && drive.is_finite() {
                let car_ticks = seconds(access, walk_speed)
                    + seconds(drive, CAR_SPEED)
                    + PARKING_SECONDS * TICKS_PER_REALTIME_SECOND as f64;
                if ticks + COST_EPSILON >= car_ticks {
                    // The live router will try the car first. Standalone cost
                    // queries have no parking phase and only want the winner.
                    search?.prefer_car = true;
                }
            }
        }
        let (first, second) = match transfer {
            Some(trip) => (trip.first, Some((trip.second, trip.walk))),
            None => (direct?, None),
        };
        let last_stop = second
            .as_ref()
            .map_or(first.alight.id, |(ride, _)| ride.alight.id);
        let access_path = access
            .into_iter()
            .find(|(_, stop, _)| stop.id == first.board.id)?
            .2;
        let egress_path = egress
            .into_iter()
            .find(|(_, stop, _)| stop.id == last_stop)?
            .2;

        let mut steps = Vec::with_capacity(8);
        let mut walks = vec![access_path];
        if let Location::Building(building) = *location {
            steps.push(RoutingStep::GetOutBuilding(building));
        }
        first.append_steps(&mut steps);
        let mut ordinals = [Some(first.ordinals()), None];
        if let Some((second, walk)) = second {
            second.append_steps(&mut steps);
            ordinals[1] = Some(second.ordinals());
            walks.push(walk);
        }
        steps.push(RoutingStep::WalkTo(destination));
        walks.push(egress_path);
        Some((steps, walks, ordinals))
    }

    fn best_transfer(
        &self,
        access: &StopWalks<'a>,
        egress: &StopWalks<'a>,
        map: &Map,
        now: Tick,
        walk_speed: f64,
        credit: FareQuote,
        cap: f64,
        mut search: Option<&mut SearchSlice<'_>>,
        allows_line: &impl Fn(LineID) -> bool,
    ) -> Option<Transfer<'a>> {
        let mut best = None;
        let mut resume = TransferPosition::default();
        if let Some(search) = search.as_deref_mut() {
            resume = search.pending.transfer.position;
            best = search
                .pending
                .best_transfer
                .as_ref()
                .and_then(|saved| saved.resolve(&self.stops_by_id, map));
        }
        if search
            .as_ref()
            .is_some_and(|slice| slice.pending.work.transfer_complete)
        {
            return best;
        }
        let mut paths = self.transfer_walks.borrow_mut();
        let mut labels = 0;
        let destination_lines: BTreeSet<_> = egress
            .iter()
            .flat_map(|(_, stop, _)| self.stop_lines[&stop.id].iter().map(|&(id, _)| id))
            .filter(|&id| allows_line(id))
            .collect();
        if destination_lines.is_empty() {
            return None;
        }
        // Changing lines takes a stop of the next one within walking range, so
        // without one for any line that boards here there is nothing to search.
        let links = self.transit.line_links(TRANSFER_RADIUS);
        let can_change = access.iter().any(|&(_, board, _)| {
            self.stop_lines[&board.id].iter().any(|&(first, _)| {
                allows_line(first)
                    && destination_lines
                        .iter()
                        .any(|&second| second != first && links.contains(&(first, second)))
            })
        });
        if !can_change {
            return None;
        }
        // No change ends faster than its first ride plus the last leg of a second.
        let second_floor = egress
            .iter()
            .flat_map(|&(egress_ticks, stop, _)| {
                self.stop_lines[&stop.id]
                    .iter()
                    .filter(|&&(id, _)| allows_line(id) && destination_lines.contains(&id))
                    .map(move |&(id, index)| {
                        let legs = &self.lines[&id].leg_ticks;
                        egress_ticks + legs[(index + legs.len() - 1) % legs.len()]
                    })
            })
            .fold(f64::INFINITY, f64::min);
        'search: for (access_index, &(access_ticks, board, _)) in
            access.iter().enumerate().skip(resume.access)
        {
            for (line_index, &(first_id, from)) in self.stop_lines[&board.id].iter().enumerate() {
                if access_index == resume.access && line_index < resume.line {
                    continue;
                }
                if !allows_line(first_id) || destination_lines.iter().all(|&id| id == first_id) {
                    continue;
                }
                let first = &self.lines[&first_id];
                let first_board_ordinal = from;
                let wait = first.wait_ticks(from, access_ticks);
                // No label of a line nobody waits for would be scored, however far it goes.
                if wait.is_none() {
                    continue;
                }
                let first_board = (access_ticks + wait.unwrap_or(0.0) - first.dwell_ticks).max(access_ticks);
                let (first_fare, credit) = credit.charge(first_board, first.fare_ticks);
                for (alight_offset, &alight) in first
                    .line
                    .stops
                    .iter()
                    .cycle()
                    .skip(from + 1)
                    .take(first.line.stops.len() - 1)
                    .enumerate()
                {
                    let prefix = TransferPosition {
                        access: access_index,
                        line: line_index,
                        call: alight_offset,
                        neighbor: 0,
                    };
                    if prefix
                        < (TransferPosition {
                            neighbor: 0,
                            ..resume
                        })
                    {
                        continue;
                    }
                    let first_alight = (from + 1 + alight_offset) % first.line.stops.len();
                    if alight == board.id {
                        continue;
                    }
                    let alight = self.stops_by_id[&alight];
                    let Some(first_ride) = first.ride_ticks(from, alight.id) else {
                        continue;
                    };
                    let first_arrival = access_ticks + wait.unwrap_or(0.0) + first_ride;
                    if first_arrival + second_floor >= cap {
                        continue;
                    }
                    let filter = |stop: &TransitStop| {
                        self.stop_lines[&stop.id]
                            .iter()
                            .any(|&(id, _)| id != first_id && destination_lines.contains(&id))
                    };
                    let mut unmetered = Vec::new();
                    if let Some(slice) = search.as_deref_mut() {
                        let mut neighborhood = slice
                            .pending
                            .work
                            .interchange
                            .take()
                            .filter(|(key, _)| *key == prefix)
                            .map_or_else(Neighborhood::default, |(_, progress)| progress);
                        if prefix
                            > (TransferPosition {
                                neighbor: 0,
                                ..resume
                            })
                        {
                            slice.pending.transfer = TransferProgress {
                                position: prefix,
                                ..Default::default()
                            };
                        }
                        self.collect_nearby(
                            alight.walk_pos,
                            TRANSFER_RADIUS,
                            &filter,
                            &mut neighborhood,
                            slice,
                        );
                        slice.pending.work.interchange = Some((prefix, neighborhood));
                        if slice.deferred {
                            return None;
                        }
                    } else {
                        unmetered.extend(
                            self.nearby(alight.walk_pos, TRANSFER_RADIUS, usize::MAX, filter)
                                .into_iter()
                                .map(|(_, stop)| stop.id),
                        );
                    }
                    let neighbors = |slice: Option<&SearchSlice<'_>>, index| {
                        slice
                            .map_or(unmetered.as_slice(), |slice| {
                                slice
                                    .pending
                                    .work
                                    .interchange
                                    .as_ref()
                                    .unwrap()
                                    .1
                                    .ordered
                                    .as_slice()
                            })
                            .get(index)
                            .copied()
                    };
                    let mut reachable = 0;
                    let first_neighbor = if prefix
                        == (TransferPosition {
                            neighbor: 0,
                            ..resume
                        }) {
                        resume.neighbor
                    } else {
                        0
                    };
                    for neighbor in first_neighbor.. {
                        let Some(id) = neighbors(search.as_deref(), neighbor) else {
                            break;
                        };
                        // A saved frontier can name a stop that no active line serves now.
                        let Some(&interchange) = self.stops_by_id.get(&id) else {
                            continue;
                        };
                        let position = TransferPosition { neighbor, ..prefix };
                        if position < resume {
                            continue;
                        }
                        let mut already_scored = 0;
                        if let Some(search) = search.as_deref_mut() {
                            let progress = &mut search.pending.transfer;
                            if position == resume {
                                reachable = progress.reachable;
                                already_scored = progress.scored_labels;
                            }
                            *progress = TransferProgress {
                                position,
                                reachable,
                                scored_labels: already_scored,
                            };
                            if !search.visit_candidate() {
                                return None;
                            }
                        }
                        let walk_key = (alight.id, interchange.id);
                        let uncached;
                        let walk = if let Some(walk) = paths.get(&walk_key) {
                            walk.as_ref()
                        } else {
                            let walk = ValidatedWalk::route_with_slice(
                                now,
                                alight.walk_pos,
                                interchange.walk_pos,
                                map,
                                1.0,
                                search.as_deref_mut(),
                            )
                            .map(|(ticks, walk)| {
                                ((ticks / TICKS_PER_REALTIME_SECOND as f64) as f32, walk)
                            })
                            .filter(|(distance, _)| *distance <= TRANSFER_RADIUS);
                            if search.as_ref().is_some_and(|slice| slice.deferred) {
                                return None;
                            }
                            if paths.len() < MAX_CACHED_TRANSFERS {
                                paths.entry(walk_key).or_insert(walk).as_ref()
                            } else {
                                uncached = walk;
                                uncached.as_ref()
                            }
                        };
                        let Some((distance, walk)) = walk else {
                            continue;
                        };
                        reachable += 1;
                        let mut neighbor_labels = 0;
                        let ready = first_arrival
                            + travel_ticks(*distance, walk_speed)
                            + self.platform_walk_ticks(alight.id, walk_speed)
                            + self.platform_walk_ticks(interchange.id, walk_speed);
                        for &(second_id, from) in &self.stop_lines[&interchange.id] {
                            if first_id == second_id || !destination_lines.contains(&second_id) {
                                continue;
                            }
                            let second = &self.lines[&second_id];
                            let second_wait = second.wait_at(from, ready, *distance > 0.0);
                            for &(egress_ticks, destination, _) in egress {
                                if destination.id == interchange.id {
                                    continue;
                                }
                                let Some(second_ride) = second.ride_ticks(from, destination.id)
                                else {
                                    continue;
                                };
                                neighbor_labels += 1;
                                if neighbor_labels <= already_scored {
                                    continue;
                                }
                                labels += 1;
                                if labels > MAX_TRANSFER_LABELS {
                                    if let Some(search) = search.as_deref_mut() {
                                        search.deferred = true;
                                        return None;
                                    }
                                    break 'search;
                                }
                                if let Some(search) = search.as_deref_mut() {
                                    search.pending.transfer.scored_labels = neighbor_labels;
                                }
                                let (Some(_), Some(second_wait)) = (wait, second_wait) else {
                                    continue;
                                };
                                let second_board =
                                    (ready + second_wait - second.dwell_ticks).max(ready);
                                let (second_fare, _) =
                                    credit.charge(second_board, second.fare_ticks);
                                let ticks = ready
                                    + second_wait
                                    + second_ride
                                    + egress_ticks
                                    + first_fare
                                    + second_fare;
                                let key = (
                                    OrderedFloat(ticks),
                                    first_id,
                                    board.id,
                                    alight.id,
                                    second_id,
                                    interchange.id,
                                    destination.id,
                                );
                                if best.as_ref().is_some_and(|trip| key >= trip.key()) {
                                    continue;
                                }
                                best = Some(Transfer {
                                    first: Ride {
                                        line: first_id,
                                        board,
                                        board_ordinal: first_board_ordinal,
                                        alight,
                                        alight_ordinal: first_alight,
                                        ticks: first_arrival,
                                    },
                                    second: Ride {
                                        line: second_id,
                                        board: interchange,
                                        board_ordinal: from,
                                        alight: destination,
                                        alight_ordinal: second.downstream(from, destination.id).unwrap(),
                                        ticks,
                                    },
                                    ticks,
                                    walk: walk.clone(),
                                });
                                if let Some(search) = search.as_deref_mut() {
                                    search.pending.best_transfer = best.as_ref().map(StoredTransfer::from);
                                }
                            }
                        }
                        if reachable == TRANSFER_STOPS {
                            break;
                        }
                    }
                }
            }
        }
        if let Some(search) = search {
            search.pending.work.transfer_complete = true;
        }
        best
    }

    fn route_stop_walks(
        &self,
        mut access: Vec<(OrderedFloat<f32>, &'a TransitStop)>,
        mut egress: Vec<(OrderedFloat<f32>, &'a TransitStop)>,
        origin: Vec3,
        destination: Vec3,
        mut route: impl FnMut(Vec3, Vec3) -> Option<(f64, ValidatedWalk)>,
        allows_line: &impl Fn(LineID) -> bool,
    ) -> Option<(StopWalks<'a>, StopWalks<'a>)> {
        // Check for a shared line first. Dynamic boarding times still need the
        // real access walk because a detour can change the next departure.
        let usable = |board: &TransitStop, alight: &TransitStop| {
            board.id != alight.id
                && self.stop_lines[&board.id].iter().any(|&(id, _)| {
                    allows_line(id)
                        && self.stop_lines[&alight.id]
                            .iter()
                            .any(|&(line, _)| line == id)
                        && self.lines[&id].can_board()
                })
        };
        access.retain(|&(_, board)| egress.iter().any(|&(_, alight)| usable(board, alight)));
        if access.is_empty() {
            return None;
        }
        egress.retain(|&(_, alight)| access.iter().any(|&(_, board)| usable(board, alight)));
        // Route each remaining walk once before ranking the pairs.
        let access: Vec<_> = access
            .into_iter()
            .filter_map(|(_, stop)| {
                let (ticks, path) = route(origin, stop.walk_pos)?;
                Some((ticks, stop, path))
            })
            .collect();
        let egress: Vec<_> = egress
            .into_iter()
            .filter_map(|(_, stop)| {
                let (ticks, path) = route(stop.walk_pos, destination)?;
                Some((ticks, stop, path))
            })
            .collect();
        Some((access, egress))
    }

    fn best_ride(
        &self,
        access: impl Iterator<Item = (f64, &'a TransitStop)>,
        egress: impl Iterator<Item = (f64, &'a TransitStop)> + Clone,
        credit: FareQuote,
        allows_line: impl Fn(LineID) -> bool,
    ) -> Option<Ride<'a>> {
        let mut best: Option<Ride<'a>> = None;
        for (walk_to_stop, board) in access {
            for &(id, from) in &self.stop_lines[&board.id] {
                if !allows_line(id) {
                    continue;
                }
                let line = &self.lines[&id];
                let Some(wait) = line.wait_ticks(from, walk_to_stop) else {
                    continue;
                };
                let boarding = (walk_to_stop + wait - line.dwell_ticks).max(walk_to_stop);
                let (fare, _) = credit.charge(boarding, line.fare_ticks);
                for (walk_from_stop, alight) in egress.clone() {
                    if board.id == alight.id {
                        continue;
                    }
                    let Some(bus_ticks) = line.ride_ticks(from, alight.id) else {
                        continue;
                    };
                    let ride = Ride {
                        line: id,
                        board,
                        board_ordinal: from,
                        alight,
                        alight_ordinal: line.downstream(from, alight.id).unwrap(),
                        ticks: walk_to_stop + wait + bus_ticks + fare + walk_from_stop,
                    };
                    if best.as_ref().is_none_or(|other| ride.key() < other.key()) {
                        best = Some(ride);
                    }
                }
            }
        }
        best
    }

    fn route_endpoint(
        &self,
        origin: Vec3,
        destination: Vec3,
        map: &Map,
        now: Tick,
        speed: f64,
        end: usize,
        mut search: Option<&mut SearchSlice<'_>>,
        allows_line: &impl Fn(LineID) -> bool,
    ) -> Option<StopWalks<'a>> {
        let pos = [origin, destination][end];
        let limit = if self.has_interchanges() {
            TRANSFER_STOPS
        } else {
            NEAREST_STOPS
        };
        let filter = |stop: &TransitStop| {
            self.stop_lines[&stop.id]
                .iter()
                .any(|&(line, _)| allows_line(line))
        };
        let mut unmetered = Vec::new();
        if let Some(slice) = search.as_deref_mut() {
            let mut neighborhood = std::mem::take(&mut slice.pending.work.endpoints[end]);
            self.collect_nearby(pos, STOP_ACCESS_RADIUS, &filter, &mut neighborhood, slice);
            slice.pending.work.endpoints[end] = neighborhood;
            if slice.deferred {
                return None;
            }
        } else {
            unmetered.extend(
                self.nearby(pos, STOP_ACCESS_RADIUS, usize::MAX, filter)
                    .into_iter()
                    .map(|(_, stop)| stop.id),
            );
        }
        let (checked, cached) = search.as_ref().map_or((0, &[][..]), |search| {
            let endpoint = &search.pending.endpoints[end];
            (endpoint.checked, endpoint.walks.as_slice())
        });
        let mut reachable = cached
            .iter()
            .filter_map(|(stop, ticks, walk)| {
                let &stop = self.stops_by_id.get(stop)?;
                let mut walk = walk.clone();
                walk.topology = map.walking_topology_generation;
                Some((*ticks, stop, walk))
            })
            .collect::<Vec<_>>();
        let candidate_at = |search: Option<&SearchSlice<'_>>, index| {
            search
                .map_or(unmetered.as_slice(), |slice| {
                    &slice.pending.work.endpoints[end].ordered
                })
                .get(index)
                .copied()
        };
        for index in checked.. {
            let Some(id) = candidate_at(search.as_deref(), index) else {
                break;
            };
            if reachable.len() == limit {
                break;
            }
            // The candidates come nearest first, and a ride that opens or ends with
            // a walk as long as the walk it would save is never taken.
            let cutoff = search.as_ref().map_or(f64::INFINITY, |search| search.walk_cutoff);
            if self.stops_by_id.get(&id).is_some_and(|stop| {
                travel_ticks(pos.distance(stop.walk_pos), speed) >= cutoff
            }) {
                break;
            }
            if search
                .as_mut()
                .is_some_and(|search| !search.visit_candidate())
            {
                return None;
            }
            let Some(&stop) = self.stops_by_id.get(&id) else {
                // A saved frontier can name a stop that no active line serves now.
                if let Some(search) = search.as_mut() {
                    search.pending.endpoints[end].checked = index + 1;
                }
                continue;
            };
            let (from, to) = if end == 0 {
                (origin, stop.walk_pos)
            } else {
                (stop.walk_pos, destination)
            };
            let walk =
                ValidatedWalk::route_with_slice(now, from, to, map, speed, search.as_deref_mut());
            if search.as_ref().is_some_and(|search| search.deferred) {
                return None;
            }
            if let Some(search) = search.as_mut() {
                let endpoint = &mut search.pending.endpoints[end];
                endpoint.checked = index + 1;
                if let Some((ticks, walk)) = &walk {
                    endpoint.walks.push((stop.id, *ticks, walk.clone().unstamped()));
                }
            }
            if let Some((ticks, walk)) = walk {
                reachable.push((ticks, stop, walk));
            }
        }
        Some(reachable)
    }

    #[cfg(test)]
    fn reachable_nearby(
        &self,
        pos: Vec3,
        filter: impl Fn(&TransitStop) -> bool,
        mut route: impl FnMut(&TransitStop) -> Option<(f64, ValidatedWalk)>,
    ) -> StopWalks<'a> {
        self.nearby(pos, STOP_ACCESS_RADIUS, usize::MAX, filter)
            .into_iter()
            .filter_map(|(_, stop)| {
                let (ticks, path) = route(stop)?;
                Some((ticks, stop, path))
            })
            .take(TRANSFER_STOPS)
            .collect()
    }

    fn nearest(
        &self,
        pos: Vec3,
        allows_line: &impl Fn(LineID) -> bool,
    ) -> Vec<(OrderedFloat<f32>, &'a TransitStop)> {
        self.nearby(pos, STOP_ACCESS_RADIUS, NEAREST_STOPS, |stop| {
            self.stop_lines[&stop.id]
                .iter()
                .any(|&(line, _)| allows_line(line))
        })
    }

    fn platform_walk_ticks(&self, stop: StopID, walk_speed: f64) -> f64 {
        self.platform_walks.get(&stop).map_or(0.0, |&metres| travel_ticks(metres, walk_speed))
    }

    fn cell(pos: Vec2) -> (i32, i32) {
        (
            (pos.x / STOP_ACCESS_RADIUS).floor() as i32,
            (pos.y / STOP_ACCESS_RADIUS).floor() as i32,
        )
    }

    fn collect_nearby(
        &self,
        pos: Vec3,
        radius: f32,
        filter: &impl Fn(&TransitStop) -> bool,
        progress: &mut Neighborhood,
        search: &mut SearchSlice<'_>,
    ) {
        let (left, bottom) = Self::cell(pos.xy() - Vec2::splat(radius));
        let (right, top) = Self::cell(pos.xy() + Vec2::splat(radius));
        let columns = (left..=right).flat_map(|x| (bottom..=top).map(move |y| (x, y)));
        for cell in columns.skip(progress.cell) {
            if let Some(stops) = self.stops.get(&cell) {
                let lower = progress.after.map_or(Unbounded, Excluded);
                for (&id, &stop) in stops.range((lower, Unbounded)) {
                    if !search.visit_candidate() {
                        return;
                    }
                    progress.after = Some(id);
                    let distance = pos.distance2(stop.walk_pos);
                    if distance <= radius * radius && filter(stop) {
                        progress.ranked.insert((OrderedFloat(distance), id));
                    }
                }
            }
            progress.cell += 1;
            progress.after = None;
        }
        while !progress.ranked.is_empty() {
            if !search.visit_candidate() {
                return;
            }
            let (_, id) = progress.ranked.pop_first().unwrap();
            progress.ordered.push(id);
        }
    }

    fn nearby(
        &self,
        pos: Vec3,
        radius: f32,
        limit: usize,
        filter: impl Fn(&TransitStop) -> bool,
    ) -> Vec<(OrderedFloat<f32>, &'a TransitStop)> {
        let mut stops = Vec::with_capacity(limit.min(TRANSFER_STOPS));
        let bound = Vec2::splat(radius);
        let (left, bottom) = Self::cell(pos.xy() - bound);
        let (right, top) = Self::cell(pos.xy() + bound);
        let cells = (left..=right).flat_map(|x| (bottom..=top).map(move |y| (x, y)));
        for &stop in cells
            .filter_map(|cell| self.stops.get(&cell))
            .flat_map(|stops| stops.values())
        {
            let distance = OrderedFloat(pos.distance2(stop.walk_pos));
            if distance.0 > radius * radius || !filter(stop) {
                continue;
            }
            if limit == usize::MAX {
                stops.push((distance, stop));
                continue;
            }
            let index = stops.partition_point(|&(d, s): &(OrderedFloat<f32>, &TransitStop)| {
                (d, s.id) < (distance, stop.id)
            });
            if index < limit {
                if stops.len() == limit {
                    stops.pop();
                }
                stops.insert(index, (distance, stop));
            }
        }
        if limit == usize::MAX {
            stops.sort_unstable_by_key(|&(distance, stop)| (distance, stop.id));
        }
        stops
    }
}

struct ServiceLine<'a> {
    line: &'a TransitLine,
    leg_ticks: Vec<f64>,
    dwell_ticks: f64,
    departures: Option<Departures>,
    half_headway: f64,
    fare_ticks: f64,
}

impl ServiceLine<'_> {
    fn downstream(&self, from: usize, stop: StopID) -> Option<usize> {
        let len = self.line.stops.len();
        (1..len).map(|offset| (from + offset) % len)
            .find(|&ordinal| self.line.stops[ordinal] == stop)
    }

    fn ride_ticks(&self, from: usize, alight: StopID) -> Option<f64> {
        let len = self.line.stops.len();
        // The wait includes any dwell before departure.
        let mut ticks = 0.0;
        for offset in 0..len - 1 {
            let index = (from + offset) % len;
            ticks += self.leg_ticks[index];
            if self.line.stops[(index + 1) % len] == alight {
                return Some(ticks);
            }
            ticks += self.dwell_ticks;
        }
        None
    }

    fn can_board(&self) -> bool {
        self.departures.is_some()
            || (self.half_headway - self.dwell_ticks).max(0.0) <= GIVE_UP_TICKS as f64
    }

    fn wait_ticks(&self, stop_index: usize, access_ticks: f64) -> Option<f64> {
        self.wait_at(stop_index, access_ticks, access_ticks > 0.0)
    }

    fn wait_at(&self, stop_index: usize, ready_after: f64, on_foot: bool) -> Option<f64> {
        let Some(departures) = &self.departures else {
            return self.can_board().then_some(self.half_headway);
        };
        let setup = if on_foot { BOARDING_SETUP_TICKS } else { 0.0 };
        let ready = ready_after + setup;
        let wait = departures.wait_ticks(stop_index, ready);
        // The wait deadline is for boarding, which opens at the start of dwell.
        if wait - self.dwell_ticks > GIVE_UP_TICKS as f64 {
            return None;
        }
        // Keep the departure time of a bus already dwelling at this stop.
        // For other calls, shift the forecast toward the expected residual wait
        // as the access walk grows. At two headways we rely on the gap estimate.
        let wait = if departures.rail_calendar.is_some()
            || departures.can_catch_dwelling_bus(stop_index, ready)
        {
            wait
        } else {
            let phase_uncertainty = (ready / (4.0 * self.half_headway)).clamp(0.0, 1.0);
            wait + (departures.mean_wait_ticks - wait) * phase_uncertainty
        };
        Some(setup + wait)
    }
}

struct Departures {
    loop_ticks: u64,
    stop_offsets: Vec<u64>,
    first_departures: Vec<Departure>,
    mean_wait_ticks: f64,
    rail_calendar: Option<(Tick, RailSchedule, u64)>,
}

struct Departure {
    stop_offset: u64,
    until_departure: u64,
    dwelling: bool,
}

impl Departures {
    fn new<'a>(
        now: Tick,
        leg_ticks: &[u64],
        dwell: u64,
        runs: impl Iterator<Item = (&'a BusRun, Option<u64>)>,
    ) -> Option<Self> {
        let mut stop_offsets = Vec::with_capacity(leg_ticks.len());
        let mut loop_ticks = 0;
        for leg in leg_ticks {
            stop_offsets.push(loop_ticks);
            loop_ticks += leg + dwell;
        }
        let first_departures: Vec<_> = runs
            .filter_map(|(run, recovery_ticks)| {
                let index = run.next_stop_idx;
                let offset = *stop_offsets.get(index)?;
                let until_departure = if let Some(until) = run.dwell_until {
                    until.0.saturating_sub(now.0)
                } else {
                    let previous = (index + leg_ticks.len() - 1) % leg_ticks.len();
                    let expected = recovery_ticks.unwrap_or(leg_ticks[previous]);
                    let elapsed = now.0.saturating_sub(run.leg_started.0);
                    // An overdue bus has no reliable arrival forecast until it
                    // reaches a berth. Counting it as imminent hides the wait.
                    expected.checked_sub(elapsed)? + dwell
                };
                Some(Departure {
                    stop_offset: offset,
                    until_departure,
                    dwelling: run.dwell_until.is_some(),
                })
            })
            .collect();
        // Estimate the residual wait for an uncertain arrival phase. A long
        // gap is more likely to contain the arrival and costs half its length
        // on average. The gaps reflect bunching and exclude overdue buses.
        let mut phases: Vec<_> = first_departures
            .iter()
            .map(|departure| {
                let time = departure.until_departure % loop_ticks;
                if time >= departure.stop_offset {
                    time - departure.stop_offset
                } else {
                    loop_ticks - departure.stop_offset + time
                }
            })
            .collect();
        phases.sort_unstable();
        let (&first, &last) = phases.first().zip(phases.last())?;
        let wrap_gap = loop_ticks - last + first;
        let squared_gaps = phases
            .windows(2)
            .fold((wrap_gap as f64).powi(2), |sum, pair| {
                sum + ((pair[1] - pair[0]) as f64).powi(2)
            });
        let mean_wait_ticks = squared_gaps / (2.0 * loop_ticks as f64);
        Some(Self {
            loop_ticks,
            stop_offsets,
            first_departures,
            mean_wait_ticks,
            rail_calendar: None,
        })
    }

    fn can_catch_dwelling_bus(&self, stop_index: usize, ready_ticks: f64) -> bool {
        self.first_departures.iter().any(|departure| {
            departure.dwelling
                && departure.stop_offset == self.stop_offsets[stop_index]
                && ready_ticks < departure.until_departure as f64
        })
    }

    fn rail_wait(
        &self,
        now: Tick,
        schedule: RailSchedule,
        mut next_slot: u64,
        mut ready: u64,
        offset: u64,
        access_ticks: f64,
    ) -> f64 {
        if !access_ticks.is_finite() {
            return f64::INFINITY;
        }
        let mut departures_by_lateness = BTreeMap::new();
        loop {
            let slot = schedule.service_slot(next_slot, ready);
            let Some(Tick(departure)) = schedule.departure_in_slot(slot, ready) else {
                return f64::INFINITY;
            };
            let wait = departure.saturating_sub(now.0).saturating_add(offset) as f64 - access_ticks;
            if wait >= 0.0 || departure == u64::MAX {
                return wait.max(0.0);
            }
            // Once the lateness repeats, the slot rule repeats with the same
            // period. Skip whole cycles while keeping the first catchable call.
            if let Some(previous) = departures_by_lateness.insert(departure - slot, departure) {
                let period = departure - previous;
                if period != 0 {
                    let remainder = wait.rem_euclid(period as f64);
                    if remainder == 0.0 {
                        return 0.0;
                    }
                    let skip = ((-wait / period as f64).floor() as u64).saturating_mul(period);
                    next_slot = slot
                        .saturating_add(skip)
                        .saturating_add(schedule.headway_ticks);
                    ready = departure
                        .saturating_add(skip)
                        .saturating_add(self.loop_ticks);
                    departures_by_lateness.clear();
                    continue;
                }
            }
            next_slot = slot.saturating_add(schedule.headway_ticks);
            ready = departure.saturating_add(self.loop_ticks);
        }
    }

    fn wait_ticks(&self, stop_index: usize, access_ticks: f64) -> f64 {
        let offset = self.stop_offsets[stop_index];
        self.first_departures
            .iter()
            .map(
                |&Departure {
                     stop_offset: target_offset,
                     until_departure,
                     ..
                 }| {
                    if let Some((now, schedule, next_slot)) = self.rail_calendar {
                        if let Some(on_this_lap) = offset.checked_sub(target_offset) {
                            let wait =
                                until_departure.saturating_add(on_this_lap) as f64 - access_ticks;
                            if wait >= 0.0 {
                                return wait;
                            }
                        }
                        let departure = now.0.saturating_add(until_departure);
                        let return_ready =
                            departure.saturating_add(self.loop_ticks - target_offset);
                        let next_slot = if target_offset == 0 && departure >= next_slot {
                            schedule
                                .service_slot(next_slot, departure)
                                .saturating_add(schedule.headway_ticks)
                        } else {
                            next_slot
                        };
                        return self.rail_wait(
                            now,
                            schedule,
                            next_slot,
                            return_ready,
                            offset,
                            access_ticks,
                        );
                    }
                    let after_target = if offset >= target_offset {
                        offset - target_offset
                    } else {
                        self.loop_ticks - target_offset + offset
                    };
                    let wait = until_departure as f64 + after_target as f64 - access_ticks;
                    // Only repeat the schedule after the first reachable call.
                    if wait < 0.0 {
                        wait.rem_euclid(self.loop_ticks as f64)
                    } else {
                        wait
                    }
                },
            )
            .reduce(f64::min)
            .unwrap_or_default()
    }
}

struct Ride<'a> {
    line: LineID,
    board: &'a TransitStop,
    board_ordinal: usize,
    alight: &'a TransitStop,
    alight_ordinal: usize,
    ticks: f64,
}

struct Transfer<'a> {
    first: Ride<'a>,
    second: Ride<'a>,
    ticks: f64,
    walk: ValidatedWalk,
}

#[derive(Serialize, Deserialize)]
struct StoredRide {
    line: LineID,
    board: StopID,
    board_ordinal: usize,
    alight: StopID,
    alight_ordinal: usize,
    ticks: f64,
}

impl From<&Ride<'_>> for StoredRide {
    fn from(ride: &Ride<'_>) -> Self {
        Self {
            line: ride.line,
            board: ride.board.id,
            board_ordinal: ride.board_ordinal,
            alight: ride.alight.id,
            alight_ordinal: ride.alight_ordinal,
            ticks: ride.ticks,
        }
    }
}

impl StoredRide {
    fn resolve<'a>(&self, stops: &BTreeMap<StopID, &'a TransitStop>) -> Option<Ride<'a>> {
        Some(Ride {
            line: self.line,
            board: stops.get(&self.board)?,
            board_ordinal: self.board_ordinal,
            alight: stops.get(&self.alight)?,
            alight_ordinal: self.alight_ordinal,
            ticks: self.ticks,
        })
    }
}

#[derive(Serialize, Deserialize)]
struct StoredTransfer {
    first: StoredRide,
    second: StoredRide,
    ticks: f64,
    walk: ValidatedWalk,
}

impl From<&Transfer<'_>> for StoredTransfer {
    fn from(transfer: &Transfer<'_>) -> Self {
        Self {
            first: StoredRide::from(&transfer.first),
            second: StoredRide::from(&transfer.second),
            ticks: transfer.ticks,
            walk: transfer.walk.clone().unstamped(),
        }
    }
}

impl StoredTransfer {
    fn resolve<'a>(&self, stops: &BTreeMap<StopID, &'a TransitStop>, map: &Map) -> Option<Transfer<'a>> {
        let mut walk = self.walk.clone();
        walk.topology = map.walking_topology_generation;
        Some(Transfer {
            first: self.first.resolve(stops)?,
            second: self.second.resolve(stops)?,
            ticks: self.ticks,
            walk,
        })
    }
}

impl Transfer<'_> {
    fn key(
        &self,
    ) -> (
        OrderedFloat<f64>,
        LineID,
        StopID,
        StopID,
        LineID,
        StopID,
        StopID,
    ) {
        (
            OrderedFloat(self.ticks),
            self.first.line,
            self.first.board.id,
            self.first.alight.id,
            self.second.line,
            self.second.board.id,
            self.second.alight.id,
        )
    }
}

impl Ride<'_> {
    fn ordinals(&self) -> (u8, u8) {
        (self.board_ordinal as u8, self.alight_ordinal as u8)
    }

    fn append_steps(&self, steps: &mut Vec<RoutingStep>) {
        steps.extend([
            RoutingStep::WalkTo(self.board.walk_pos),
            RoutingStep::WaitAtStop {
                stop: self.board.id,
                line: self.line,
                since: WAIT_NOT_STARTED,
            },
            RoutingStep::RideTransit {
                line: self.line,
                alight: self.alight.id,
            },
        ]);
    }

    fn key(&self) -> (OrderedFloat<f64>, LineID, StopID, StopID) {
        (
            OrderedFloat(self.ticks),
            self.line,
            self.board.id,
            self.alight.id,
        )
    }
}

#[derive(Clone, Serialize, Deserialize)]
pub(super) struct ValidatedWalk {
    start: Vec3,
    end: Vec3,
    topology: u64,
    itinerary: Itinerary,
}

impl ValidatedWalk {
    fn route(now: Tick, start: Vec3, end: Vec3, map: &Map, speed: f64) -> Option<(f64, Self)> {
        Self::route_with_slice(now, start, end, map, speed, None)
    }

    fn route_with_slice(
        now: Tick,
        start: Vec3,
        end: Vec3,
        map: &Map,
        speed: f64,
        search: Option<&mut SearchSlice<'_>>,
    ) -> Option<(f64, Self)> {
        let itinerary = if let Some(search) = search {
            search.route(start, end, map, PathKind::Pedestrian)
        } else {
            Itinerary::route(now, start, end, map, PathKind::Pedestrian)
        }?;
        let ticks = travel_ticks(walking_distance(&itinerary, start, end, map)?, speed);
        Some((
            ticks,
            Self {
                start,
                end,
                topology: map.walking_topology_generation,
                itinerary,
            },
        ))
    }

    fn proves(&self, start: Vec3, end: Vec3, map: &Map) -> bool {
        self.start == start
            && self.end == end
            && start.is_finite()
            && end.is_finite()
            && self.itinerary.proves_pedestrian_route(start, end, map)
    }

    /// Saved walks are stamped again with the live topology when they are reused.
    /// The generation counter is not part of a snapshot, so keep it out of them.
    fn unstamped(mut self) -> Self {
        self.topology = 0;
        self
    }

    pub(super) fn matches(&self, start: Vec3, end: Vec3, map: &Map) -> bool {
        self.start == start && self.end == end && self.topology == map.walking_topology_generation
    }

    pub(super) fn into_itinerary(self) -> Itinerary {
        self.itinerary
    }
}

pub(super) fn walking_distance(it: &Itinerary, start: Vec3, end: Vec3, map: &Map) -> Option<f32> {
    itinerary_distance(it, start, end, map, PathKind::Pedestrian)
}

fn itinerary_distance(
    it: &Itinerary,
    start: Vec3,
    end: Vec3,
    map: &Map,
    pathkind: PathKind,
) -> Option<f32> {
    let mut position = start;
    let mut distance = 0.0;
    for &point in it.local_path().iter().rev() {
        distance += position.distance(point);
        position = point;
    }
    if let Some(route) = it.get_route() {
        for (index, traversal) in route.reversed_route.iter().enumerate().rev() {
            if index == 0 {
                let points =
                    pathkind.local_route(map, traversal.destination_lane(), position, end)?;
                distance += position.distance(points.first()) + points.length();
            } else {
                let points = traversal.raw_points(map)?;
                let (first, last) = match traversal.dir {
                    TraverseDirection::Forward => (points.first(), points.last()),
                    TraverseDirection::Backward => (points.last(), points.first()),
                };
                distance += position.distance(first) + points.length();
                position = last;
            }
        }
    }
    Some(distance)
}

fn travel_ticks(distance: f32, meters_per_second: f64) -> f64 {
    f64::from(distance) / meters_per_second * TICKS_PER_REALTIME_SECOND as f64
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map_dynamic::transit::recovery_leg_fixture;
    use crate::tests::TestCtx;
    use geom::{vec3, Color};

    #[test]
    fn p8_w2_reachable_ninth_stop_survives_disconnected_closer_stops() {
        let mut transit = Transit::default();
        let mut stops = Vec::new();
        for i in 1..=9 {
            let pos = Vec3::X * i as f32;
            stops.push(transit.stops.insert_with_key(|id| TransitStop {
                id,
                pos,
                walk_pos: pos,
                berth: pos,
                dir: Vec2::X,
            }));
        }
        transit.lines.insert_with_key(|id| TransitLine {
            id,
            stops: stops.clone(),
            target_vehicles: 1,
            fare: Money::ZERO,
            color: Color::WHITE,
            suspended: false,
        });
        let index = TransitPaths::new(&transit, Tick(0), |_, _| Some(400));
        let reachable = index.reachable_nearby(
            Vec3::ZERO,
            |_| true,
            |stop| {
                (stop.id == stops[8]).then(|| {
                    (
                        9.0,
                        ValidatedWalk {
                            start: Vec3::ZERO,
                            end: stop.walk_pos,
                            topology: 0,
                            itinerary: Itinerary::simple(vec![stop.walk_pos]),
                        },
                    )
                })
            },
        );
        assert_eq!(
            reachable
                .iter()
                .map(|(_, stop, _)| stop.id)
                .collect::<Vec<_>>(),
            stops[8..]
        );
    }

    #[test]
    fn p8_w2_r3_recurring_forecast_keeps_legal_late_departures() {
        let departures = Departures {
            loop_ticks: 1_050,
            stop_offsets: vec![0, 450],
            first_departures: vec![Departure {
                stop_offset: 0,
                until_departure: 1_000,
                dwelling: false,
            }],
            mean_wait_ticks: 0.0,
            rail_calendar: Some((Tick(0), RailSchedule::default(), 2_000)),
        };
        assert_eq!(departures.wait_ticks(0, 3_000.0), 100.0);
        assert_eq!(departures.wait_ticks(1, 3_500.0), 50.0);
        assert_eq!(departures.wait_ticks(0, 6_000.0), 250.0);
        assert_eq!(departures.wait_ticks(0, 6_251.0), 1749.0);
    }

    #[test]
    fn p8_w2_r3_pending_walk_cannot_load_an_unrelated_itinerary() {
        use crate::map_dynamic::transit::JourneyStats;
        use crate::souls::human::spawn_human;

        let mut ctx = TestCtx::new_fast();
        ctx.build_roads(&[vec3(100.0, 500.0, 0.0), vec3(900.0, 500.0, 0.0)]);
        let home = ctx.build_house_near(Vec2::new(300.0, 500.0));
        let human = spawn_human(&mut ctx.g, home).unwrap();
        let origin = vec3(250.0, 510.0, 0.0);
        let destination = vec3(650.0, 510.0, 0.0);
        let stop = ctx
            .g
            .write::<Transit>()
            .stops
            .insert_with_key(|id| TransitStop {
                id,
                pos: destination,
                walk_pos: destination,
                berth: destination,
                dir: Vec2::X,
            });
        let mut pending = PendingSearch::new(Tick(0), (0, 0), origin, destination);
        let (ticks, mut walk) =
            ValidatedWalk::route(Tick(0), origin, destination, &ctx.g.map(), 1.0).unwrap();
        pending.endpoints[0].checked = 1;
        pending.endpoints[0].walks.push((stop, ticks, walk.clone()));
        ctx.g.write::<JourneyStats>().defer_search(human, pending);
        let snapshot = |sim: &crate::Simulation| {
            sim.encode_slot(crate::SnapshotRevision::new(1))
                .unwrap()
                .into_snapshot_bytes()
        };
        assert!(crate::Simulation::load_compressed_snapshot(&snapshot(&ctx.g), 32 << 20).is_ok());

        let (mut pending, _) =
            ctx.g
                .write::<JourneyStats>()
                .take_search(human, Tick(0), 0, origin, destination);
        walk.itinerary = Itinerary::simple(vec![origin + Vec3::Y * 500.0]);
        pending.endpoints[0].walks[0].2 = walk;
        ctx.g.write::<JourneyStats>().defer_search(human, pending);
        assert!(crate::Simulation::load_compressed_snapshot(&snapshot(&ctx.g), 32 << 20).is_err());
    }

    #[test]
    fn p8_w2_pending_search_frontier_cannot_name_a_missing_stop() {
        use crate::map_dynamic::transit::JourneyStats;
        use crate::souls::human::spawn_human;
        use slotmapd::Key;

        let mut ctx = TestCtx::new_fast();
        ctx.build_roads(&[vec3(100.0, 500.0, 0.0), vec3(900.0, 500.0, 0.0)]);
        let home = ctx.build_house_near(Vec2::new(300.0, 500.0));
        let human = spawn_human(&mut ctx.g, home).unwrap();
        let (origin, destination) = (vec3(250.0, 510.0, 0.0), vec3(650.0, 510.0, 0.0));
        let snapshot = |sim: &crate::Simulation| {
            sim.encode_slot(crate::SnapshotRevision::new(1))
                .unwrap()
                .into_snapshot_bytes()
        };
        let pending = PendingSearch::new(Tick(0), (0, 0), origin, destination);
        ctx.g.write::<JourneyStats>().defer_search(human, pending);
        assert!(crate::Simulation::load_compressed_snapshot(&snapshot(&ctx.g), 32 << 20).is_ok());

        let (mut pending, _) =
            ctx.g
                .write::<JourneyStats>()
                .take_search(human, Tick(0), 0, origin, destination);
        pending.work.endpoints[0].ordered.push(StopID::null());
        ctx.g.write::<JourneyStats>().defer_search(human, pending);
        assert!(crate::Simulation::load_compressed_snapshot(&snapshot(&ctx.g), 32 << 20).is_err());
    }

    #[test]
    fn p8_resume_candidate_without_an_active_line_is_skipped() {
        let ctx = TestCtx::new_fast();
        let mut transit = wait_limit_line([Vec3::X * 20.0, Vec3::X * 30.0]);
        let orphan = transit.stops.insert_with_key(|id| TransitStop {
            id,
            pos: Vec3::X * 25.0,
            walk_pos: Vec3::X * 25.0,
            berth: Vec3::X * 25.0,
            dir: Vec2::X,
        });
        let paths = TransitPaths::new(&transit, Tick(0), |_, _| Some(400));
        let mut pending = PendingSearch::new(Tick(0), (0, 0), Vec3::ZERO, Vec3::X);
        // A saved frontier can name a live stop that no active line serves.
        pending.work.endpoints[0].ordered.push(orphan);
        let mut allowance = 100;
        let mut slice = SearchSlice::new(&mut pending, &mut allowance);
        let walks = paths.route_endpoint(
            Vec3::ZERO,
            Vec3::X,
            &ctx.g.map(),
            Tick(0),
            1.0,
            0,
            Some(&mut slice),
            &|_| true,
        );
        assert!(walks.is_some());
        assert!(pending.endpoints[0].checked >= 1);
    }

    #[test]
    fn p8_resume_candidate_on_a_line_the_planner_leaves_out_is_skipped() {
        let ctx = TestCtx::new_fast();
        let mut transit = wait_limit_line([Vec3::X * 20.0, Vec3::X * 30.0]);
        let running = transit.lines.keys().next().unwrap();
        // Not suspended, so a load accepts its stops, but with no vehicles the planner has no use for it.
        let idle_stop = transit.stops.insert_with_key(|id| TransitStop {
            id,
            pos: Vec3::X * 25.0,
            walk_pos: Vec3::X * 25.0,
            berth: Vec3::X * 25.0,
            dir: Vec2::X,
        });
        transit.lines.insert_with_key(|id| TransitLine {
            id,
            stops: vec![idle_stop],
            target_vehicles: 0,
            fare: Money::ZERO,
            color: Color::WHITE,
            suspended: false,
        });
        let paths = TransitPaths::new(&transit, Tick(0), |_, line| (line == running).then_some(400));
        assert!(paths.stops_by_id.contains_key(&transit.lines[running].stops[0]));
        assert!(!paths.stops_by_id.contains_key(&idle_stop));
        let mut pending = PendingSearch::new(Tick(0), (0, 0), Vec3::ZERO, Vec3::X);
        pending.work.endpoints[0].ordered.push(idle_stop);
        let mut allowance = 100;
        let mut slice = SearchSlice::new(&mut pending, &mut allowance);
        let walks = paths.route_endpoint(
            Vec3::ZERO,
            Vec3::X,
            &ctx.g.map(),
            Tick(0),
            1.0,
            0,
            Some(&mut slice),
            &|_| true,
        );
        assert!(walks.is_some());
        assert!(pending.endpoints[0].checked >= 1, "the skipped candidate was never passed over");
    }

    #[test]
    fn p8_resume_saved_search_may_name_a_stop_of_a_line_that_stopped_running() {
        use crate::map_dynamic::transit::JourneyStats;
        use crate::souls::human::spawn_human;

        let mut ctx = TestCtx::new_fast();
        ctx.build_roads(&[vec3(100.0, 500.0, 0.0), vec3(900.0, 500.0, 0.0)]);
        let home = ctx.build_house_near(Vec2::new(300.0, 500.0));
        let human = spawn_human(&mut ctx.g, home).unwrap();
        let (origin, destination) = (vec3(250.0, 510.0, 0.0), vec3(650.0, 510.0, 0.0));
        let idle_stop = {
            let mut transit = ctx.g.write::<Transit>();
            let stop = transit.stops.insert_with_key(|id| TransitStop {
                id,
                pos: destination,
                walk_pos: destination,
                berth: destination,
                dir: Vec2::X,
            });
            transit.lines.insert_with_key(|id| TransitLine {
                id,
                stops: vec![stop],
                target_vehicles: 0,
                fare: Money::ZERO,
                color: Color::WHITE,
                suspended: false,
            });
            stop
        };
        let snapshot = |sim: &crate::Simulation| {
            sim.encode_slot(crate::SnapshotRevision::new(1))
                .unwrap()
                .into_snapshot_bytes()
        };
        let mut pending = PendingSearch::new(Tick(0), (0, 0), origin, destination);
        pending.work.endpoints[0].ordered.push(idle_stop);
        ctx.g.write::<JourneyStats>().defer_search(human, pending);
        // Vehicles come and go without the search's revision moving, so a line the planner
        // leaves out is a state the live run can be in. Both runs skip the stop alike.
        let loaded = crate::Simulation::load_compressed_snapshot(&snapshot(&ctx.g), 32 << 20);
        assert!(loaded.is_ok(), "{:?}", loaded.err());
    }

    #[test]
    fn p8_resume_pending_search_frontier_cannot_name_a_stop_no_line_serves() {
        use crate::map_dynamic::transit::JourneyStats;
        use crate::souls::human::spawn_human;

        let mut ctx = TestCtx::new_fast();
        ctx.build_roads(&[vec3(100.0, 500.0, 0.0), vec3(900.0, 500.0, 0.0)]);
        let home = ctx.build_house_near(Vec2::new(300.0, 500.0));
        let human = spawn_human(&mut ctx.g, home).unwrap();
        let (origin, destination) = (vec3(250.0, 510.0, 0.0), vec3(650.0, 510.0, 0.0));
        let orphan = ctx.g.write::<Transit>().stops.insert_with_key(|id| TransitStop {
            id,
            pos: destination,
            walk_pos: destination,
            berth: destination,
            dir: Vec2::X,
        });
        let snapshot = |sim: &crate::Simulation| {
            sim.encode_slot(crate::SnapshotRevision::new(1))
                .unwrap()
                .into_snapshot_bytes()
        };
        let pending = PendingSearch::new(Tick(0), (0, 0), origin, destination);
        ctx.g.write::<JourneyStats>().defer_search(human, pending);
        assert!(crate::Simulation::load_compressed_snapshot(&snapshot(&ctx.g), 32 << 20).is_ok());

        let (mut pending, _) =
            ctx.g
                .write::<JourneyStats>()
                .take_search(human, Tick(0), 0, origin, destination);
        pending.work.endpoints[0].ordered.push(orphan);
        ctx.g.write::<JourneyStats>().defer_search(human, pending);
        assert!(crate::Simulation::load_compressed_snapshot(&snapshot(&ctx.g), 32 << 20).is_err());
    }

    #[test]
    fn p8_resume_a_junction_rule_edit_cannot_make_a_live_frontier_unloadable() {
        use crate::map::road_edit::{
            junction_edit_stamp, preview_road_edit, RoadEditPreview, RoadEditRequest,
        };
        use crate::map::{
            JunctionRules, LightPolicy, Traversable, TraverseDirection, TraverseKind, TurnKind,
        };
        use crate::map_dynamic::transit::JourneyStats;
        use crate::souls::human::spawn_human;
        use crate::world_command::{PrepareBudget, WorldCommand};

        let mut ctx = TestCtx::new_fast();
        let position = vec3(270.0, 180.0, 0.0);
        ctx.build_roads(&[vec3(70.0, 180.0, 0.0), position, vec3(470.0, 180.0, 0.0)]);
        ctx.build_roads(&[position, vec3(270.0, 390.0, 0.0)]);
        let home = ctx.build_house_near(Vec2::new(150.0, 180.0));
        let human = spawn_human(&mut ctx.g, home).unwrap();
        let (junction, turn, end) = {
            let map = ctx.g.map();
            let junction = map
                .intersections()
                .values()
                .find(|intersection| intersection.pos.xy() == position.xy())
                .unwrap();
            let turn = junction
                .turns()
                .find(|turn| turn.kind == TurnKind::Driving)
                .unwrap()
                .id;
            let end = map
                .lanes()
                .values()
                .filter(|lane| lane.kind == crate::map::LaneKind::Driving && lane.id != turn.src)
                .max_by_key(|lane| ordered_float::OrderedFloat(lane.points.last().distance(position)))
                .unwrap()
                .id;
            (junction.id, turn, end)
        };
        ctx.g
            .map_mut()
            .update_intersection(junction, |inter| inter.light_policy = LightPolicy::NoLights);
        let (origin, destination) = (vec3(150.0, 190.0, 0.0), vec3(450.0, 190.0, 0.0));
        let mut pending = PendingSearch::new(Tick(0), (0, 0), origin, destination);
        {
            let map = ctx.g.map();
            let mut search = RouteSearch::new(
                &map,
                Tick(0),
                PathKind::Vehicle,
                Traversable::new(TraverseKind::Lane(turn.src), TraverseDirection::Forward),
                end,
            )
            .unwrap();
            // Pops the start, then pays for part of its successors: every turn the
            // lane can take is in the frontier.
            let mut work = 2;
            assert!(search.advance(&map, &mut work).is_pending());
            pending.work.route = Some(((origin, destination, PathKind::Vehicle), Some(search)));
        }
        ctx.g.write::<JourneyStats>().defer_search(human, pending);
        let snapshot = |sim: &crate::Simulation| {
            sim.encode_slot(crate::SnapshotRevision::new(1))
                .unwrap()
                .into_snapshot_bytes()
        };
        assert!(crate::Simulation::load_compressed_snapshot(&snapshot(&ctx.g), 32 << 20).is_ok());

        // The player bans a turn the frontier has already taken. The walking graph
        // stays as it was, so the search is not otherwise invalidated.
        let topology = ctx.g.map().walking_topology_generation;
        let rules = JunctionRules::new(vec![], vec![turn]).unwrap();
        let expected =
            junction_edit_stamp(&ctx.g, junction, &mut PrepareBudget::for_preview(10_000)).unwrap();
        let RoadEditPreview::JunctionRules(preview) = preview_road_edit(
            &ctx.g,
            &RoadEditRequest::JunctionRules {
                junction,
                expected,
                rules: rules.clone(),
            },
            &mut PrepareBudget::for_preview(10_000),
        )
        .unwrap() else {
            panic!("expected a junction preview");
        };
        ctx.g.apply_commands(&[WorldCommand::MapSetJunctionRules {
            junction,
            expected,
            rules,
            quote: preview.quote,
        }]);
        assert_eq!(ctx.g.read::<crate::world_command::CommandOutcomes>().accepted, [0]);
        assert!(!ctx.g.map().allows_turn(turn));
        assert_eq!(ctx.g.map().walking_topology_generation, topology);

        // The live game wrote this state, so it loads. The frontier belonged to the old rules.
        let loaded = crate::Simulation::load_compressed_snapshot(&snapshot(&ctx.g), 32 << 20);
        assert!(loaded.is_ok(), "{:?}", loaded.err());
        assert_eq!(ctx.g.hashes(), loaded.unwrap().hashes());
    }

    #[test]
    fn p8_resume_unreachable_car_does_not_veto_transit() {
        let ctx = TestCtx::new_fast();
        ctx.build_roads(&[vec3(100.0, 500.0, 0.0), vec3(1_600.0, 500.0, 0.0)]);
        // A second road that no walking or driving route connects to the first.
        ctx.build_roads(&[vec3(200.0, 590.0, 0.0), vec3(320.0, 590.0, 0.0)]);
        let map = ctx.g.map();
        let sidewalk = |x: f32| {
            let pos = vec3(x, 520.0, 0.0);
            let lane = map
                .nearest_lane(pos, crate::map::LaneKind::Walking, None)
                .unwrap();
            map.get(lane).unwrap().points.project_segment(pos).0
        };
        let (origin, board, destination) = (sidewalk(250.0), sidewalk(300.0), sidewalk(1_500.0));
        let transit = wait_limit_line([board, destination]);
        // A slow line: it only beats walking, so any usable car beats it.
        let paths = TransitPaths::new(&transit, Tick(0), |_, _| Some(40_000));
        let plan = |car: Vec3| {
            paths.winning_steps(
                origin,
                destination,
                &Location::Outside,
                &map,
                Tick(0),
                Some(car),
                1.0,
                None,
                None,
                |_| true,
            )
        };
        assert!(plan(origin).is_none(), "a car on the same roads is quicker");
        assert!(
            plan(vec3(260.0, 590.0, 0.0)).is_some(),
            "a car that cannot reach the origin or destination was compared as if it could"
        );
    }

    #[test]
    fn p8_w2_r3_endpoint_collection_spends_its_own_work() {
        let ctx = TestCtx::new_fast();
        let transit = wait_limit_line([Vec3::X * 20.0, Vec3::X * 30.0]);
        let paths = TransitPaths::new(&transit, Tick(0), |_, _| Some(400));
        let mut pending = PendingSearch::new(Tick(0), (0, 0), Vec3::ZERO, Vec3::X);
        let mut allowance = 1;
        let mut slice = SearchSlice::new(&mut pending, &mut allowance);
        assert!(paths
            .route_endpoint(
                Vec3::ZERO,
                Vec3::X,
                &ctx.g.map(),
                Tick(0),
                1.0,
                0,
                Some(&mut slice),
                &|_| true
            )
            .is_none());
        assert!(slice.deferred);
        assert_eq!(pending.endpoints[0].checked, 0);
    }

    #[test]
    fn p8_w2_r3_walking_comparator_resumes_graph_expansions() {
        use crate::map::{LaneKind, LanePatternBuilder, RoadSegmentKind};

        let mut map = Map::empty();
        let intersections = [100.0, 400.0, 700.0, 1_000.0]
            .map(|x| map.add_intersection(vec3(x, 500.0, 0.3)));
        let pattern = LanePatternBuilder::new().build();
        for [from, to] in intersections.windows(2).map(|pair| [pair[0], pair[1]]) {
            map.connect(from, to, &pattern, RoadSegmentKind::Straight).unwrap();
        }
        for id in intersections {
            map.update_intersection(id, |_| {});
        }
        let origin = vec3(250.0, 510.0, 0.3);
        let destination = vec3(850.0, 510.0, 0.3);
        assert_ne!(
            map.nearest_lane(origin, LaneKind::Walking, None).unwrap(),
            map.nearest_lane(destination, LaneKind::Walking, None).unwrap(),
        );
        let mut pending = PendingSearch::new(Tick(0), (0, 0), origin, destination);
        let successful =
            Itinerary::route(Tick(0), origin, destination, &map, PathKind::Pedestrian).unwrap();
        let distance = f64::from(walking_distance(&successful, origin, destination, &map).unwrap());
        // Each expansion now pays for the successors it enumerates as well.
        for pass in 0..400 {
            let mut work = 1;
            let mut slice = SearchSlice::new(&mut pending, &mut work);
            let result =
                slice.compare_distance(0, None, origin, destination, &map, PathKind::Pedestrian);
            if let Some(result) = result {
                assert!(pass > 1);
                assert_eq!(result, distance);
                return;
            }
            assert!(slice.deferred);
            assert_eq!(work, 0);
        }
        panic!("the walking graph search did not advance");
    }

    #[test]
    fn p8_resume_saved_endpoint_search_from_its_saved_frontier() {
        use common::saveload::{Bincode, Encoder};

        let ctx = TestCtx::new_fast();
        ctx.build_roads(&[vec3(100.0, 500.0, 0.0), vec3(1_600.0, 500.0, 0.0)]);
        let map = ctx.g.map();
        let sidewalk = |x: f32| {
            let pos = vec3(x, 520.0, 0.0);
            let lane = map
                .nearest_lane(pos, crate::map::LaneKind::Walking, None)
                .unwrap();
            map.get(lane).unwrap().points.project(pos)
        };
        let origin = sidewalk(230.0);
        let destination = sidewalk(1_500.0);
        let mut transit = wait_limit_line([sidewalk(280.0), destination]);
        let line = transit.lines.keys().next().unwrap();
        for x in [330.0, 380.0, 430.0] {
            let pos = sidewalk(x);
            let id = transit.stops.insert_with_key(|id| TransitStop {
                id,
                pos,
                walk_pos: pos,
                berth: pos,
                dir: Vec2::X,
            });
            transit.lines[line].stops.push(id);
        }
        let index = TransitPaths::new(&transit, Tick(0), |_, _| Some(400));
        let mut pending = PendingSearch::new(Tick(0), (0, 0), origin, destination);
        let mut allowance = 10;
        let mut slice = SearchSlice::new(&mut pending, &mut allowance);
        assert!(index
            .route_endpoint(
                origin,
                destination,
                &map,
                Tick(0),
                1.0,
                0,
                Some(&mut slice),
                &|_| true
            )
            .is_none());
        assert!(slice.deferred);
        let mut pending: PendingSearch =
            Bincode::decode(&Bincode::encode(&pending).unwrap()).unwrap();
        assert!(pending.valid());

        let mut allowance = 12;
        let mut slice = SearchSlice::new(&mut pending, &mut allowance);
        let stops = index
            .route_endpoint(
                origin,
                destination,
                &map,
                Tick(1),
                1.0,
                0,
                Some(&mut slice),
                &|_| true,
            )
            .unwrap();
        assert_eq!(
            stops.iter().map(|(_, stop, _)| stop.id).collect::<Vec<_>>(),
            [
                transit.lines[line].stops[0],
                transit.lines[line].stops[2],
                transit.lines[line].stops[3],
            ]
        );
        assert!(!slice.deferred);

        // The interruption must not change the total work the search needs.
        let mut fresh = PendingSearch::new(Tick(0), (0, 0), origin, destination);
        let mut uninterrupted = 1_000;
        let mut slice = SearchSlice::new(&mut fresh, &mut uninterrupted);
        index
            .route_endpoint(origin, destination, &map, Tick(0), 1.0, 0, Some(&mut slice), &|_| true)
            .unwrap();
        assert_eq!(10 + (12 - allowance), 1_000 - uninterrupted);
    }

    #[test]
    fn p3b_wait_prediction_accounts_for_boarding_stop_and_access_time() {
        let run = BusRun {
            line: LineID::default(),
            next_stop_idx: 0,
            dwell_until: Some(Tick(30)),
            leg_started: Tick(0),
            failures: 0,
        };
        let departures =
            Departures::new(Tick(20), &[100, 200], 10, [(&run, None)].into_iter()).unwrap();
        assert_eq!(departures.wait_ticks(0, 8.0), 2.0);
        assert_eq!(departures.wait_ticks(0, 12.0), 318.0);
        assert_eq!(departures.wait_ticks(1, 110.0), 10.0);
    }

    #[test]
    fn p3b_wait_prediction_excludes_overdue_departures() {
        let late = BusRun {
            line: LineID::default(),
            next_stop_idx: 1,
            dwell_until: None,
            leg_started: Tick(0),
            failures: 0,
        };
        let dwelling = BusRun {
            dwell_until: Some(Tick(170)),
            ..late.clone()
        };
        let now = Tick(120);
        let legs = [100, 200];
        let departures = Departures::new(
            now,
            &legs,
            10,
            [(&late, None), (&dwelling, None)].into_iter(),
        )
        .unwrap();
        assert_eq!(departures.wait_ticks(1, 0.0), 50.0);

        assert!(Departures::new(now, &legs, 10, [(&late, None)].into_iter()).is_none());
    }

    #[test]
    fn p3b_wait_prediction_keeps_a_single_bus_on_a_recovery_leg() {
        let (ctx, expected) = recovery_leg_fixture();
        let transit = ctx.g.read::<Transit>();
        let run = transit.runs.values().next().unwrap();
        let line = run.line;
        let (legs, dwell) = transit.directed_leg_times(line).unwrap();
        let now = Tick(120);
        let paths = TransitPaths::new(&transit, now, Transit::headway);
        assert!(paths.has_service());
        let departures = paths.lines[&line].departures.as_ref().unwrap();
        let until_departure = expected - now.0 + dwell;
        assert_eq!(
            departures.wait_ticks(run.next_stop_idx, 0.0),
            until_departure as f64
        );
        assert_eq!(
            departures.wait_ticks(0, 0.0),
            (until_departure + legs[1] + dwell) as f64
        );
        assert!(!TransitPaths::new(&transit, Tick(expected + 1), Transit::headway).has_service());
    }

    fn wait_limit_line(positions: [Vec3; 2]) -> Transit {
        let mut transit = Transit::default();
        let stops = positions.map(|pos| {
            transit.stops.insert_with_key(|id| TransitStop {
                id,
                pos,
                dir: Vec2::X,
                walk_pos: pos,
                berth: pos,
            })
        });
        transit.lines.insert_with_key(|id| TransitLine {
            id,
            stops: stops.to_vec(),
            target_vehicles: 2,
            fare: Money::ZERO,
            color: Color::WHITE,
            suspended: false,
        });
        transit
    }

    #[test]
    fn p3b_wait_limit_filters_candidates_by_when_boarding_opens() {
        let origin = Vec3::ZERO;
        let destination = Vec3::X * 2_000.0;
        let transit = wait_limit_line([origin, destination]);
        let line = transit.lines.keys().next().unwrap();
        let [board, alight] = [
            &transit.stops[transit.lines[line].stops[0]],
            &transit.stops[transit.lines[line].stops[1]],
        ];
        let now = Tick(120);
        let mut paths = TransitPaths::new(&transit, now, |_, _| Some(20_000));
        let late = BusRun {
            line,
            next_stop_idx: 1,
            dwell_until: None,
            leg_started: Tick(0),
            failures: 0,
        };
        let next = BusRun {
            next_stop_idx: 0,
            ..late.clone()
        };
        let dwell = 150;
        for extra in [0, 1] {
            let service = paths.lines.get_mut(&line).unwrap();
            service.dwell_ticks = dwell as f64;
            service.departures = Departures::new(
                now,
                &[100, GIVE_UP_TICKS + now.0 + extra],
                dwell,
                [(&late, None), (&next, None)].into_iter(),
            );
            assert!(service.departures.is_some());
            assert_eq!(
                paths
                    .best_ride(
                        [(0.0, board)].into_iter(),
                        [(0.0, alight)].into_iter(),
                        FareQuote::default(),
                        |_| true
                    )
                    .is_some(),
                extra == 0,
                "the boarding window opens {} ticks after reaching the stop",
                GIVE_UP_TICKS + extra,
            );
        }
    }

    #[test]
    fn p3b_wait_limit_rechecks_actual_access_walk() {
        let ctx = TestCtx::new_fast();
        ctx.build_roads(&[vec3(100.0, 500.0, 0.0), vec3(1_600.0, 500.0, 0.0)]);
        let map = ctx.g.map();
        let sidewalk = |pos| {
            map.get(
                map.nearest_lane(pos, crate::map::LaneKind::Walking, None)
                    .unwrap(),
            )
            .unwrap()
            .points
            .project_segment(pos)
            .0
        };
        let origin = sidewalk(vec3(250.0, 505.0, 0.0)) + Vec3::Y * 15.0;
        let board = sidewalk(vec3(300.0, 505.0, 0.0)) + Vec3::Y * 15.0;
        let destination = sidewalk(vec3(1_500.0, 505.0, 0.0));
        let transit = wait_limit_line([board, destination]);
        let line = transit.lines.keys().next().unwrap();
        let now = Tick(76_150);
        let mut paths = TransitPaths::new(&transit, now, |_, _| Some(80_000));
        let service = paths.lines.get_mut(&line).unwrap();
        let departure = 3_000;
        service.dwell_ticks = 150.0;
        service.departures = Departures::new(
            now,
            &[1_000, 79_000],
            150,
            [(
                &BusRun {
                    line,
                    next_stop_idx: 0,
                    dwell_until: None,
                    leg_started: Tick(0),
                    failures: 0,
                },
                None,
            )]
            .into_iter(),
        );
        let walk_speed = 1.0;
        let direct_access = travel_ticks(origin.distance(board), walk_speed);
        assert!(direct_access < departure as f64);
        assert!(service.wait_ticks(0, direct_access).is_some());
        let (access, _) = ValidatedWalk::route(now, origin, board, &map, walk_speed).unwrap();
        assert!(
            access > departure as f64,
            "routed access took {access} ticks"
        );
        let wait = service.departures.as_ref().unwrap().wait_ticks(0, access);
        assert!(wait - service.dwell_ticks > GIVE_UP_TICKS as f64);
        assert!(paths
            .winning_steps(
                origin,
                destination,
                &Location::Outside,
                &map,
                now,
                Some(origin + Vec3::Y * 3_000.0),
                walk_speed,
                None,
                None,
                |_| true
            )
            .is_none());
    }

    #[test]
    fn p3b_ranks_boarding_stops_by_the_routed_access_walk() {
        let ctx = TestCtx::new_fast();
        ctx.build_roads(&[vec3(100.0, 500.0, 0.0), vec3(1_600.0, 500.0, 0.0)]);
        let map = ctx.g.map();
        let sidewalk = |x, y| {
            let pos = vec3(x, y, 0.0);
            let lane = map
                .nearest_lane(pos, crate::map::LaneKind::Walking, None)
                .unwrap();
            map.get(lane).unwrap().points.project_segment(pos).0
        };
        let origin = sidewalk(300.0, 520.0);
        let across_road = sidewalk(300.0, 480.0);
        let same_side = sidewalk(380.0, 520.0);
        let destination = sidewalk(1_500.0, 520.0);
        let mut transit = wait_limit_line([across_road, destination]);
        let line = transit.lines.keys().next().unwrap();
        let other_stop = transit.stops.insert_with_key(|id| TransitStop {
            id,
            pos: same_side,
            dir: Vec2::X,
            walk_pos: same_side,
            berth: same_side,
        });
        transit.lines[line].stops.insert(1, other_stop);

        let now = Tick(0);
        let paths = TransitPaths::new(&transit, now, |_, _| Some(400));
        assert!(origin.distance(across_road) < origin.distance(same_side));

        let (steps, _, _) = paths
            .winning_steps(
                origin,
                destination,
                &Location::Outside,
                &map,
                now,
                Some(origin),
                1.0,
                None,
                None,
                |_| true,
            )
            .expect("the same-side stop offers a faster trip than driving");
        assert!(steps.iter().any(|step| matches!(
            step,
            RoutingStep::WaitAtStop { stop, .. } if *stop == other_stop
        )));
    }

    #[test]
    fn p3b_stop_index_bounds_the_candidates_and_matches_their_lines() {
        let mut transit = Transit::default();
        let mut line_through = |positions: &[f32]| {
            let stops = positions
                .iter()
                .map(|&x| {
                    let pos = Vec3::X * x;
                    transit.stops.insert_with_key(|id| TransitStop {
                        id,
                        pos,
                        dir: Vec2::X,
                        walk_pos: pos,
                        berth: pos,
                    })
                })
                .collect();
            transit.lines.insert_with_key(|id| TransitLine {
                id,
                stops,
                target_vehicles: 1,
                fare: Money::ZERO,
                color: Color::WHITE,
                suspended: false,
            })
        };
        let first = line_through(&[600.0, -600.0, 601.0]);
        let second = line_through(&[2_000.0, 2_001.0, 2_002.0, 2_003.0]);
        let origin = Vec3::ZERO;
        let destination = Vec3::X * 2_000.0;
        let index = TransitPaths::new(&transit, Tick(0), |_, _| Some(400));
        let near_origin: Vec<_> = index
            .nearest(origin, &|_| true)
            .into_iter()
            .map(|(_, stop)| stop.id)
            .collect();
        assert_eq!(near_origin, transit.lines[first].stops[..2]);
        let near_destination: Vec<_> = index
            .nearest(destination, &|_| true)
            .into_iter()
            .map(|(_, stop)| stop.id)
            .collect();
        assert_eq!(near_destination, transit.lines[second].stops[..3]);
        assert!(index
            .best_ride(
                near_origin.iter().map(|&stop| (0.0, &transit.stops[stop])),
                near_destination
                    .iter()
                    .map(|&stop| (0.0, &transit.stops[stop])),
                FareQuote::default(),
                |_| true,
            )
            .is_none());
        assert!(index
            .route_stop_walks(
                index.nearest(origin, &|_| true),
                index.nearest(destination, &|_| true),
                origin,
                destination,
                |_, _| panic!("unconnected line shortlists must not route sidewalks"),
                &|_| true,
            )
            .is_none());
        assert!(index.nearest(origin, &|id| id == second).is_empty());

        drop(index);
        transit.lines[second].suspended = true;
        let index = TransitPaths::new(&transit, Tick(0), |_, _| Some(400));
        assert!(index.nearest(destination, &|_| true).is_empty());
        let index = TransitPaths::new(&transit, Tick(0), |_, _| None);
        assert!(!index.has_service());
    }

    fn line_over(transit: &mut Transit, at: &[Vec3]) -> LineID {
        let stops: Vec<_> = at
            .iter()
            .map(|&pos| {
                transit.stops.insert_with_key(|id| TransitStop {
                    id,
                    pos,
                    walk_pos: pos,
                    berth: pos,
                    dir: Vec2::X,
                })
            })
            .collect();
        transit.lines.insert_with_key(|id| TransitLine {
            id,
            stops,
            target_vehicles: 2,
            fare: Money::ZERO,
            color: Color::WHITE,
            suspended: false,
        })
    }

    fn sidewalk_at(map: &Map, x: f32) -> Vec3 {
        let pos = vec3(x, 520.0, 0.0);
        let lane = map.nearest_lane(pos, crate::map::LaneKind::Walking, None).unwrap();
        map.get(lane).unwrap().points.project_segment(pos).0
    }

    /// Plans the trip with a slice of `work` at a time until the search ends.
    fn plan_to_the_end(
        paths: &TransitPaths<'_>,
        map: &Map,
        origin: Vec3,
        destination: Vec3,
        work: usize,
    ) -> (Option<(Vec<RoutingStep>, Vec<ValidatedWalk>, RideOrdinals)>, PendingSearch) {
        let mut pending = PendingSearch::new(Tick(0), (0, 0), origin, destination);
        for _ in 0..100_000 {
            let mut allowance = work;
            let mut slice = SearchSlice::new(&mut pending, &mut allowance);
            let plan = paths.winning_steps(
                origin,
                destination,
                &Location::Outside,
                map,
                Tick(0),
                None,
                1.25,
                None,
                Some(&mut slice),
                |_| true,
            );
            if !slice.deferred {
                return (plan, pending);
            }
        }
        panic!("the search never ended");
    }

    #[test]
    fn p8perf_lines_no_stop_of_which_is_in_walking_range_are_not_searched_for_a_change() {
        let ctx = TestCtx::new_fast();
        ctx.build_roads(&[vec3(100.0, 500.0, 0.0), vec3(1_900.0, 500.0, 0.0)]);
        let map = ctx.g.map();
        let mut transit = Transit::default();
        line_over(&mut transit, &[sidewalk_at(&map, 200.0), sidewalk_at(&map, 400.0)]);
        line_over(&mut transit, &[sidewalk_at(&map, 1_500.0), sidewalk_at(&map, 1_700.0)]);
        let paths = TransitPaths::new(&transit, Tick(0), |_, _| Some(400));
        let (plan, pending) = plan_to_the_end(
            &paths,
            &map,
            sidewalk_at(&map, 250.0),
            sidewalk_at(&map, 1_650.0),
            512,
        );
        assert!(plan.is_none());
        assert!(
            pending.work.interchange.is_none(),
            "the stops around an alighting stop were collected for a change that no line offers"
        );
    }

    /// Two lines that meet, a trip from the first towards the second, and a
    /// headway that sets what waiting costs.
    fn change_trip(headway: u64, to: f32) -> (Option<Vec<RoutingStep>>, bool) {
        let ctx = TestCtx::new_fast();
        ctx.build_roads(&[vec3(100.0, 500.0, 0.0), vec3(1_900.0, 500.0, 0.0)]);
        let map = ctx.g.map();
        let mut transit = Transit::default();
        line_over(&mut transit, &[sidewalk_at(&map, 200.0), sidewalk_at(&map, 600.0)]);
        line_over(&mut transit, &[sidewalk_at(&map, 700.0), sidewalk_at(&map, 1_100.0)]);
        let paths = TransitPaths::new(&transit, Tick(0), |_, _| Some(headway));
        let (plan, pending) = plan_to_the_end(
            &paths,
            &map,
            sidewalk_at(&map, 250.0),
            sidewalk_at(&map, to),
            512,
        );
        (plan.map(|(steps, ..)| steps), pending.work.interchange.is_some())
    }

    #[test]
    fn p8perf_a_change_that_cannot_beat_walking_is_not_searched() {
        // Waiting alone for the first bus takes longer than the walk.
        let (plan, searched) = change_trip(2 * GIVE_UP_TICKS, 650.0);
        assert!(plan.is_none());
        assert!(!searched, "interchange stops were collected for a ride that walking beats");
    }

    #[test]
    fn p8perf_a_change_that_beats_walking_is_still_found() {
        let (plan, searched) = change_trip(400, 850.0);
        assert!(searched);
        let steps = plan.expect("two quick lines should beat a walk");
        let rides = steps
            .iter()
            .filter(|step| matches!(step, RoutingStep::RideTransit { .. }))
            .count();
        assert_eq!(rides, 2);
    }

    #[test]
    fn p8perf_lines_link_where_a_stop_of_each_is_within_walking_range() {
        let mut transit = Transit::default();
        let near = line_over(&mut transit, &[Vec3::ZERO, Vec3::X * 400.0]);
        let meets = line_over(&mut transit, &[Vec3::X * 500.0, Vec3::X * 900.0]);
        let far = line_over(&mut transit, &[Vec3::X * 2_000.0, Vec3::X * 2_400.0]);
        let links = transit.line_links(TRANSFER_RADIUS);
        assert!(links.contains(&(near, meets)) && links.contains(&(meets, near)));
        assert!(links.contains(&(far, far)));
        assert!(!links.contains(&(near, far)) && !links.contains(&(far, meets)));
        // Moving a stop is a new revision, and the links follow it.
        let stop = transit.lines[far].stops[0];
        transit.stops[stop].walk_pos = Vec3::X * 1_000.0;
        transit.revision += 1;
        let links = transit.line_links(TRANSFER_RADIUS);
        assert!(links.contains(&(far, meets)) && links.contains(&(meets, far)));
    }

    #[test]
    fn p8perf_stops_beyond_the_walk_a_ride_would_save_are_not_routed_to() {
        let ctx = TestCtx::new_fast();
        ctx.build_roads(&[vec3(100.0, 500.0, 0.0), vec3(1_900.0, 500.0, 0.0)]);
        let map = ctx.g.map();
        let mut transit = Transit::default();
        // The near stop is 50 m from either end of a 150 m walk, the far one at least 150 m.
        line_over(&mut transit, &[sidewalk_at(&map, 300.0), sidewalk_at(&map, 500.0)]);
        let paths = TransitPaths::new(&transit, Tick(0), |_, _| Some(400));
        let (_, pending) = plan_to_the_end(
            &paths,
            &map,
            sidewalk_at(&map, 450.0),
            sidewalk_at(&map, 600.0),
            512,
        );
        for end in 0..2 {
            assert_eq!(pending.endpoints[end].walks.len(), 1, "the far stop was routed to at end {end}");
        }
    }
}

#[test]
fn p8_tram_service_planner_picks_a_bus_to_tram_transfer_over_walking() {
    use crate::map::LaneKind;
    use crate::tests::TestCtx;
    use geom::{vec3, Color};

    let ctx = TestCtx::new_fast();
    ctx.build_roads(&[vec3(100., 500., 0.), vec3(1_650., 500., 0.)]);
    let map = ctx.g.map();
    let on_sidewalk = |x| {
        let point = vec3(x, 510., 0.);
        let lane = map.nearest_lane(point, LaneKind::Walking, None).unwrap();
        map.lanes()[lane].points.project(point)
    };
    let mut transit = Transit::default();
    let mut overlay = TramTransit::default();
    let mut insert = |a, b, mode| {
        let stops = [a, b].map(|x| {
            let pos = on_sidewalk(x);
            let stop = transit.stops.insert_with_key(|id| TransitStop {
                id,
                pos,
                dir: Vec2::X,
                walk_pos: pos,
                berth: pos,
            });
            if mode == ServiceMode::Tram {
                overlay.stops.insert(stop);
            }
            stop
        });
        transit.lines.insert_with_key(|id| TransitLine {
            id,
            stops: stops.to_vec(),
            target_vehicles: 1,
            fare: Money::ZERO,
            color: Color::WHITE,
            suspended: false,
        })
    };
    let bus = insert(220., 850., ServiceMode::Bus);
    let tram = insert(870., 1_490., ServiceMode::Tram);
    let paths = TransitPaths::with_modes(&transit, None, Some(&overlay), Tick(0), |_, _, _| Some(200));
    let (steps, _, _) = paths.winning_steps(
        on_sidewalk(220.),
        on_sidewalk(1_490.),
        &Location::Outside,
        &map,
        Tick(0),
        None,
        1.4,
        None,
        None,
        |_| true,
    ).unwrap();
    let rides: Vec<_> = steps.iter().filter_map(|step| match step {
        RoutingStep::RideTransit { line, .. } => Some(*line),
        _ => None,
    }).collect();
    assert_eq!(rides, [bus, tram]);
}
