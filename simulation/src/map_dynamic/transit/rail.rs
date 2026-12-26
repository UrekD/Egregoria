use std::collections::{BTreeMap, BTreeSet};

use geom::{Segment, Shape, Vec2, Vec3};
use prototypes::{try_prototype, Money, RollingStockID, Tick, TICKS_PER_HOUR};
use serde::de::{Error as _, MapAccess, Visitor};
use serde::{Deserialize, Serialize};

use crate::economy::{Budget, BudgetCategory, Government, TICKS_PER_BUDGET_DAY};
use crate::map::{
    BuildingID, BuildingKind, LaneID, LaneKind, Map, ProjectFilter, ProjectKind, Traversable, TraverseKind,
};
use crate::map_dynamic::Itinerary;
use crate::transportation::train::{occupied_lanes, spawn_train, train_length, RailWagonKind};
use crate::transportation::Location;
use crate::world::{HumanID, TrainEnt, TrainID};
use crate::world_command::{PrepareBudget, Rejection};
use crate::{ParCommandBuffer, Simulation};

use super::{elapsed_ticks, BusRun, LineID, Router, StopID, Transit};

pub const MAX_PASSENGER_STOCK: usize = 12;
pub const MAX_RAIL_PLATFORM_M: f32 = 250.0;
pub(super) const MAX_RAIL_PLATFORMS: usize = 1_024;
pub(super) const MAX_RAIL_LINES: usize = 256;
const MAX_RAIL_RUNS: usize = MAX_RAIL_LINES * 10;
const MAX_HELD_RIDERS: usize = super::journey::MAX_SAVED_PASSENGERS;
const MAX_LOOP_TRAVERSALS: usize = 4096;
const MAX_CONNECTOR_M: f32 = 60.0;
/// How far from the berth a platform's boarding point lies, across the track.
const PLATFORM_SETBACK: f32 = 0.5 * LaneKind::Rail.width() + 1.0;
const PLATFORM_HEIGHT_TOLERANCE: f32 = 2.5;
const BERTH_TOLERANCE: f32 = 1.0;
const STOPPED_SPEED: f32 = 0.25;
const AREA_MARGIN_M: f32 = 4.0;

/// Lower and upper corner of a ground rectangle.
pub(crate) type Bounds = (Vec2, Vec2);

pub(crate) fn overlaps(a: Bounds, b: Bounds) -> bool {
    a.0.x <= b.1.x && b.0.x <= a.1.x && a.0.y <= b.1.y && b.0.y <= a.1.y
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct RailPlatformSpec {
    pub station: BuildingID,
    pub lane: LaneID,
    /// Directed metres from the lane entry to the stopping point for the lead.
    pub offset: f32,
    /// Usable platform extends this far behind the stopping point.
    pub length: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct RailSchedule {
    pub anchor_elapsed: Tick,
    pub headway_ticks: u64,
    pub dwell_ticks: u64,
    pub max_late_ticks: u64,
}

impl Default for RailSchedule {
    fn default() -> Self {
        Self {
            anchor_elapsed: Tick(0),
            headway_ticks: 1_000,
            dwell_ticks: 100,
            max_late_ticks: 250,
        }
    }
}

impl RailSchedule {
    pub(super) fn valid(self) -> bool {
        (300..=6_000).contains(&self.headway_ticks)
            && (50..=600).contains(&self.dwell_ticks)
            && self.max_late_ticks < self.headway_ticks
            && self.max_late_ticks <= 600
    }

    pub(crate) fn slot_at_or_after(self, tick: u64) -> u64 {
        let n = tick
            .saturating_sub(self.anchor_elapsed.0)
            .div_ceil(self.headway_ticks);
        self.anchor_elapsed
            .0
            .saturating_add(n.saturating_mul(self.headway_ticks))
    }

    pub(crate) fn service_slot(self, next_slot: u64, ready: u64) -> u64 {
        next_slot.max(self.slot_at_or_after(ready.saturating_sub(self.max_late_ticks)))
    }

    /// Earliest legal departure after a train can finish boarding.
    pub(crate) fn departure_in_slot(self, slot: u64, ready: u64) -> Option<Tick> {
        let departure = slot.max(ready);
        (departure <= slot.saturating_add(self.max_late_ticks)).then_some(Tick(departure))
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PassengerRailLine {
    pub schedule: RailSchedule,
    pub pattern_revision: u64,
    pub capacity: usize,
    pub missed_slots: u64,
    daily_upkeep: Money,
    #[serde(deserialize_with = "crate::world_command::bounded_command_vec::<_, _, MAX_PASSENGER_STOCK>")]
    pub(crate) consist: Vec<RollingStockID>,
    #[serde(deserialize_with = "crate::world_command::bounded_command_vec::<_, _, 30>")]
    pub(crate) leg_ticks: Vec<u64>,
    pub(crate) next_slot: u64,
    removing: bool,
    #[serde(deserialize_with = "crate::world_command::bounded_command_vec::<_, _, MAX_LOOP_TRAVERSALS>")]
    paths: Vec<(Traversable, u64)>,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct PassengerRailRun {
    pub line: LineID,
    pub(super) next_call: usize,
    pub(super) close_at: Option<Tick>,
    // A completed directed route has reached the measured berth. Clearing its
    // movement target lets the locomotive settle to zero before opening doors.
    braking_at_berth: bool,
    pub(super) leg_started: Tick,
    pub(super) call_sequence: u64,
    pub(crate) slot: Option<u64>,
}

impl PassengerRailRun {
    pub fn next_platform_index(&self) -> usize {
        self.next_call
    }

    pub fn dwell_until(&self) -> Option<Tick> {
        self.close_at
    }

    pub(crate) fn forecast(&self, config: &PassengerRailLine, now: Tick) -> BusRun {
        let mut close = self.close_at;
        if self.next_call == 0 && self.slot.is_none() {
            let schedule = config.schedule;
            let arrival = if close.is_some() {
                Some(now.0)
            } else {
                config
                    .leg_ticks
                    .last()
                    .and_then(|expected| {
                        expected.checked_sub(now.0.saturating_sub(self.leg_started.0))
                    })
                    .map(|remaining| now.0.saturating_add(remaining))
            };
            close = arrival.and_then(|arrival| {
                let ready = arrival.saturating_add(schedule.dwell_ticks);
                schedule.departure_in_slot(config.next_service_slot(ready), ready)
            });
        }
        BusRun {
            line: self.line,
            next_stop_idx: self.next_call,
            dwell_until: close,
            leg_started: self.leg_started,
            failures: 0,
        }
    }
}

#[derive(Default, Serialize, Deserialize)]
pub struct RailTransit {
    #[serde(deserialize_with = "bounded_map::<_, _, _, MAX_RAIL_PLATFORMS>")]
    pub platforms: BTreeMap<StopID, RailPlatformSpec>,
    #[serde(deserialize_with = "bounded_map::<_, _, _, MAX_RAIL_LINES>")]
    pub lines: BTreeMap<LineID, PassengerRailLine>,
    #[serde(deserialize_with = "bounded_map::<_, _, _, MAX_RAIL_RUNS>")]
    pub runs: BTreeMap<TrainID, PassengerRailRun>,
    #[serde(deserialize_with = "bounded_map::<_, _, _, MAX_HELD_RIDERS>")]
    held: BTreeMap<HumanID, HeldRider>,
    /// Metered departure searches, one per train waiting to leave its platform.
    #[serde(deserialize_with = "bounded_map::<_, _, _, MAX_RAIL_RUNS>")]
    departures: BTreeMap<TrainID, crate::map::RouteSearch>,
    #[serde(skip)]
    riders: BTreeMap<TrainID, BTreeSet<HumanID>>,
    /// Saved with the platforms: whether a pose exists is the state that
    /// tells a scan the connector came back, so a reload must not recompute it.
    #[serde(deserialize_with = "bounded_map::<_, _, _, MAX_RAIL_PLATFORMS>")]
    pub(super) poses: BTreeMap<StopID, PlatformPose>,
    #[serde(skip)]
    pub(crate) topology_dirty: bool,
    upkeep_pending: i128,
    #[serde(deserialize_with = "bounded_map::<_, _, _, MAX_RAIL_LINES>")]
    pub(super) pending_lines: BTreeMap<LineID, ()>,
}

pub(crate) fn bounded_map<'de, D, K, V, const LIMIT: usize>(
    deserializer: D,
) -> Result<BTreeMap<K, V>, D::Error>
where
    D: serde::Deserializer<'de>,
    K: Ord + Deserialize<'de>,
    V: Deserialize<'de>,
{
    struct Bounded<K, V, const LIMIT: usize>(std::marker::PhantomData<(K, V)>);

    impl<'de, K, V, const LIMIT: usize> Visitor<'de> for Bounded<K, V, LIMIT>
    where
        K: Ord + Deserialize<'de>,
        V: Deserialize<'de>,
    {
        type Value = BTreeMap<K, V>;

        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            write!(f, "a passenger map with at most {LIMIT} entries")
        }

        fn visit_map<A: MapAccess<'de>>(self, mut input: A) -> Result<Self::Value, A::Error> {
            if input.size_hint().is_some_and(|len| len > LIMIT) {
                return Err(A::Error::custom("passenger map exceeds its limit"));
            }
            let mut entries = BTreeMap::new();
            while let Some(key) = input.next_key()? {
                if entries.len() == LIMIT {
                    return Err(A::Error::custom("passenger map exceeds its limit"));
                }
                if entries.insert(key, input.next_value()?).is_some() {
                    return Err(A::Error::custom("duplicate passenger map key"));
                }
            }
            Ok(entries)
        }
    }

    deserializer.deserialize_map(Bounded::<K, V, LIMIT>(std::marker::PhantomData))
}

#[derive(Serialize, Deserialize)]
struct HeldRider {
    position: Vec3,
    lane: Option<LaneID>,
    deadline: Tick,
}

#[derive(Clone, Copy, PartialEq, Serialize, Deserialize)]
pub(super) struct PlatformPose {
    pub sidewalk: Vec3,
    pub door: Vec3,
    pub boarding: Vec3,
    pub berth: Vec3,
    pub direction: Vec3,
}

impl PlatformPose {
    fn is_finite(&self) -> bool {
        [self.sidewalk, self.door, self.boarding, self.berth, self.direction]
            .iter()
            .all(|point| point.is_finite())
    }

    /// Whether `platform_pose` could have produced this pose on some earlier map:
    /// the boarding point lies a rail setback from the berth, across the track
    /// from the door, and neither connector leg is longer than a connector may be.
    fn is_plausible(&self) -> bool {
        let normal = self.direction.xy().normalize().perpendicular();
        let side = normal.dot(self.door.xy() - self.berth.xy());
        self.is_finite()
            && normal.is_finite()
            && side.abs() >= PLATFORM_SETBACK
            && self.boarding.is_close(
                self.berth + (normal * (PLATFORM_SETBACK * side.signum())).z0(),
                0.01,
            )
            && self.door.distance(self.berth) <= MAX_CONNECTOR_M
            && self.sidewalk.distance(self.door) <= MAX_CONNECTOR_M
    }
}

pub(super) fn platform_pose(map: &Map, spec: RailPlatformSpec) -> Result<PlatformPose, Rejection> {
    let station = map.get(spec.station).ok_or(Rejection::MissingReference)?;
    let track = map.get(spec.lane).ok_or(Rejection::MissingReference)?;
    let sidewalk = station
        .connected_road
        .and_then(|road| map.get(road))
        .into_iter()
        .flat_map(|road| road.lanes_iter())
        .filter(|&(_, kind)| kind == LaneKind::Walking)
        .filter_map(|(lane, _)| {
            let pos = map.get(lane)?.points.project(station.door_pos);
            Some((ordered_float::OrderedFloat(pos.distance2(station.door_pos)), lane, pos))
        })
        .min_by_key(|&(distance, lane, _)| (distance, lane))
        .map(|(_, _, pos)| pos);
    if station.kind != BuildingKind::TrainStation
        || track.kind != LaneKind::Rail
        || !spec.offset.is_finite()
        || !spec.length.is_finite()
        || !(10.0..=MAX_RAIL_PLATFORM_M).contains(&spec.length)
        || spec.offset < spec.length
        || spec.offset + BERTH_TOLERANCE > track.points.length()
    {
        return Err(Rejection::InvalidConnection);
    }
    let (berth, direction) = track.points.point_dir_along(spec.offset);
    let door = station.door_pos;
    let sidewalk = sidewalk.ok_or(Rejection::InvalidConnection)?;
    let normal = direction.xy().normalize().perpendicular();
    let side = normal.dot(door.xy() - berth.xy());
    let boarding = berth + (normal * (PLATFORM_SETBACK * side.signum())).z0();
    if door.distance(berth) > MAX_CONNECTOR_M
        || sidewalk.distance(door) > MAX_CONNECTOR_M
        || side.abs() < PLATFORM_SETBACK
        || !dry_walk_connector(map, sidewalk, door)
        || !dry_walk_connector(map, door, boarding)
    {
        return Err(Rejection::InvalidConnection);
    }

    // Sample each clipped segment of the directed deck, including every bend.
    let deck = track
        .points
        .cut(spec.offset - spec.length, track.points.length() - spec.offset);
    for segment in deck.segments() {
        if !segment_samples(segment.src, segment.dst).all(|point| {
            dry(map, point) && (point.z - boarding.z).abs() <= PLATFORM_HEIGHT_TOLERANCE
        }) {
            return Err(Rejection::InvalidConnection);
        }
        map.authorize_transit_site(
            segment.src,
            segment.src,
            segment.dst,
            direction.xy(),
            track.parent,
        )?;
    }
    map.authorize_transit_site(door, door, berth, direction.xy(), track.parent)?;
    Ok(PlatformPose {
        sidewalk,
        door,
        boarding,
        berth,
        direction,
    })
}

fn segment_samples(from: Vec3, to: Vec3) -> impl Iterator<Item = Vec3> {
    let samples = (from.distance(to) / 0.75).ceil().max(1.0) as u32;
    (0..=samples).map(move |sample| from + (to - from) * (sample as f32 / samples as f32))
}

fn dry(map: &Map, point: Vec3) -> bool {
    point.is_finite()
        && map.environment().water_surface_elevation(point.xy())
            .is_none_or(|height| point.z > height)
}

fn dry_walk_connector(map: &Map, from: Vec3, to: Vec3) -> bool {
    if (to.z - from.z).abs() > 0.25 * to.xy().distance(from.xy()) + 0.25
        || !segment_samples(from, to).all(|point| {
            dry(map, point)
                && map.environment().height(point.xy())
                    .is_some_and(|height| (height - point.z).abs() <= 1.0)
        })
    {
        return false;
    }
    let bounds = Segment::new(from.xy(), to.xy()).bbox().expand(4.0);
    for road in map.spatial_map.query(bounds, ProjectFilter::ROAD) {
        let ProjectKind::Road(road) = road else {
            continue;
        };
        for (lane, kind) in map.get(road).into_iter().flat_map(|road| road.lanes_iter()) {
            if kind == LaneKind::Walking {
                continue;
            }
            let Some(lane) = map.get(lane) else {
                continue;
            };
            if segment_samples(from, to).any(|point| {
                let near = lane.points.project_2d(point.xy());
                (near.z - point.z).abs() < PLATFORM_HEIGHT_TOLERANCE
                    && near.xy().distance2(point.xy()) <= (0.5 * kind.width() + 0.25).powi(2)
            }) {
                return false;
            }
        }
    }
    true
}

pub(super) fn fleet_spec(consist: &[RollingStockID]) -> Option<(usize, Money, Money)> {
    if !(1..=MAX_PASSENGER_STOCK).contains(&consist.len()) {
        return None;
    }
    let mut seats = 0usize;
    let mut price = 0i64;
    let mut upkeep = 0i64;
    let mut mass = 0u32;
    let mut acceleration = 0.0;
    let mut braking = 0.0;
    let mut length = 0.0;
    for &id in consist {
        let stock = try_prototype(id)?;
        if !stock.length.is_finite()
            || stock.length <= 0.0
            || !stock.max_speed.is_finite()
            || stock.max_speed <= 0.0
            || !stock.acc_force.is_finite()
            || stock.acc_force < 0.0
            || !stock.dec_force.is_finite()
            || stock.dec_force <= 0.0
            || stock.price < Money::ZERO
        {
            return None;
        }
        seats += usize::from(stock.passenger_seats);
        mass = mass.checked_add(stock.mass)?;
        price = price.checked_add(stock.price.inner())?;
        upkeep = upkeep.checked_add(stock.passenger_upkeep_per_day.inner())?;
        acceleration += stock.acc_force;
        braking += stock.dec_force;
        length += stock.length;
    }
    (seats > 0
        && mass > 0
        && acceleration.is_finite()
        && acceleration > 0.0
        && braking.is_finite()
        && length.is_finite())
    .then_some((seats, Money::new_inner(price), Money::new_inner(upkeep)))
}

pub(super) struct RailLoop {
    pub times: Vec<u64>,
    paths: Vec<(Traversable, u64)>,
}

fn traversal_stamp(map: &Map, traversal: Traversable) -> Option<u64> {
    let points = traversal.raw_points(map)?;
    use std::hash::{Hash, Hasher};
    let mut hasher = std::hash::DefaultHasher::new();
    traversal.hash(&mut hasher);
    for point in points.iter() {
        [point.x.to_bits(), point.y.to_bits(), point.z.to_bits()].hash(&mut hasher);
    }
    Some(hasher.finish())
}

#[cfg(test)]
thread_local! {
    /// How many loops were checked and routed, for tests of repeated work.
    pub(crate) static LOOP_VALIDATIONS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// Checks a loop of platform calls and routes every leg of it. The routing,
/// stamping and platform checks all spend `work`, the work left to the batch
/// the command arrived in: the loop is rejected once that is gone.
pub(super) fn validate_loop(
    map: &Map,
    platforms: &BTreeMap<StopID, RailPlatformSpec>,
    calls: &[StopID],
    consist: &[RollingStockID],
    work: &mut usize,
) -> Result<RailLoop, Rejection> {
    #[cfg(test)]
    LOOP_VALIDATIONS.with(|count| count.set(count.get() + 1));
    let spend = |work: &mut usize, units: usize| {
        crate::map::spend_water_work(work, units).map_err(|_| Rejection::RoadWorkLimit)
    };
    if !(2..=30).contains(&calls.len())
        || calls.iter().copied().collect::<BTreeSet<_>>().len() != calls.len()
    {
        return Err(Rejection::InvalidConnection);
    }
    fleet_spec(consist).ok_or(Rejection::InvalidTrain)?;
    let length = train_length(consist);
    let stops = calls
        .iter()
        .map(|call| {
            let spec = platforms.get(call).ok_or(Rejection::MissingReference)?;
            spend(work, PLATFORM_REFRESH_WORK)?;
            let pose = platform_pose(map, *spec)?;
            if spec.length < length {
                return Err(Rejection::InvalidTrain);
            }
            Ok((spec, pose))
        })
        .collect::<Result<Vec<_>, _>>()?;
    let mut paths = Vec::new();
    let mut times = Vec::with_capacity(stops.len());
    for ((from, pose), (to, _)) in stops.iter().zip(stops.iter().cycle().skip(1)) {
        if from.lane == to.lane && from.offset >= to.offset {
            return Err(Rejection::InvalidConnection);
        }
        let mut search = None;
        let route = match Itinerary::route_with_work(
            Tick(0),
            pose.berth,
            Some(from.lane),
            crate::map_dynamic::ItineraryTarget::DirectedLane(to.lane, to.offset),
            map,
            crate::map::PathKind::Rail,
            &mut search,
            work,
        ) {
            std::task::Poll::Pending => return Err(Rejection::RoadWorkLimit),
            std::task::Poll::Ready(None) => return Err(Rejection::InvalidConnection),
            std::task::Poll::Ready(Some(route)) => route,
        };
        if let Some(path) = route.get_route() {
            for &step in std::iter::once(&path.cur).chain(&path.reversed_route) {
                if paths.len() == MAX_LOOP_TRAVERSALS {
                    return Err(Rejection::RoadWorkLimit);
                }
                spend(work, 1)?;
                let stamp = traversal_stamp(map, step).ok_or(Rejection::InvalidConnection)?;
                paths.push((step, stamp));
            }
        }
        times.push(rail_leg_time(map, **from, **to, &route).ok_or(Rejection::InvalidConnection)?);
    }
    Ok(RailLoop { times, paths })
}

fn rail_leg_time(
    map: &Map,
    from: RailPlatformSpec,
    to: RailPlatformSpec,
    route: &Itinerary,
) -> Option<u64> {
    let metres = if from.lane == to.lane {
        to.offset - from.offset
    } else {
        let track = map.get(from.lane)?;
        let path = route.get_route()?;
        let mut distance = track.points.length() - from.offset + to.offset;
        for step in path.reversed_route.iter().skip(1) {
            distance += step.raw_points(map)?.length();
        }
        distance
    };
    // Include acceleration and braking in the initial timetable estimate.
    Some((metres / (16.0 * prototypes::DELTA)).ceil() as u64 + 80)
}

pub(super) fn new_line(
    schedule: RailSchedule,
    capacity: usize,
    consist: Vec<RollingStockID>,
    route: RailLoop,
    now: Tick,
) -> PassengerRailLine {
    let (_, _, daily_upkeep) = fleet_spec(&consist).unwrap();
    PassengerRailLine {
        schedule,
        pattern_revision: 0,
        capacity,
        missed_slots: 0,
        daily_upkeep,
        consist,
        leg_ticks: route.times,
        paths: route.paths,
        next_slot: schedule.slot_at_or_after(now.0.saturating_add(schedule.dwell_ticks)),
        removing: false,
    }
}

impl PassengerRailLine {
    pub(super) fn set_schedule(&mut self, schedule: RailSchedule, now: Tick, booked: Option<u64>) {
        self.schedule = schedule;
        let ready = now.0.saturating_add(schedule.dwell_ticks);
        let after_booked = booked.map_or(ready, |slot| ready.max(slot.saturating_add(1)));
        self.next_slot = schedule.slot_at_or_after(after_booked);
    }

    fn next_service_slot(&self, ready: u64) -> u64 {
        self.schedule.service_slot(self.next_slot, ready)
    }

    pub(super) fn install_loop(&mut self, route: RailLoop) {
        self.leg_ticks = route.times;
        self.paths = route.paths;
    }

    pub(super) fn remove(&mut self) {
        self.removing = true;
    }

    pub fn is_retiring(&self) -> bool {
        self.removing
    }
}

fn measured_berth(train: &TrainEnt, spec: RailPlatformSpec, berth: Vec3) -> bool {
    train.trans.pos.distance2(berth) <= BERTH_TOLERANCE.powi(2)
        && occupied_lanes(&train.res).any(|lane| lane == spec.lane)
        && (train.res.cur_travers_dist - spec.offset).abs() <= BERTH_TOLERANCE
}

fn at_platform(train: &TrainEnt, spec: RailPlatformSpec, berth: Vec3) -> bool {
    train.speed.0 <= STOPPED_SPEED && measured_berth(train, spec, berth)
}

pub(super) fn can_serve(
    train: &TrainEnt,
    run: &PassengerRailRun,
    rail: &RailTransit,
    line: &super::TransitLine,
    stop: &super::TransitStop,
) -> bool {
    run.close_at.is_some()
        && line.stops.get(run.next_call) == Some(&stop.id)
        && rail.platforms.get(&stop.id).is_some_and(|&spec| {
            rail.poses.get(&stop.id).is_some_and(|pose| {
                pose.sidewalk == stop.walk_pos && at_platform(train, spec, pose.berth)
            })
        })
}

impl RailTransit {
    pub(crate) fn at_saved_rail_departure(
        &self,
        transit: &Transit,
        run: &PassengerRailRun,
        train: &TrainEnt,
    ) -> bool {
        let Some(line) = transit
            .lines
            .get(run.line)
            .filter(|line| !line.stops.is_empty())
        else {
            return false;
        };
        let previous = run.next_call.checked_sub(1).unwrap_or(line.stops.len() - 1);
        let Some(stop) = line.stops.get(previous) else {
            return false;
        };
        let Some((pose, platform)) = self.poses.get(stop).zip(self.platforms.get(stop)) else {
            return false;
        };
        train.trans.pos == pose.berth
            && train.it.get_travers().is_some_and(|traversal| {
                traversal.kind == crate::map::TraverseKind::Lane(platform.lane)
                    && traversal.dir == crate::map::TraverseDirection::Forward
            })
    }

    /// Whether `train` has riders aboard and stands at the berth of the platform
    /// it is bound for, which no longer has a pose.
    pub(super) fn stands_at_closed_platform(
        &self,
        id: TrainID,
        train: &TrainEnt,
        run: &PassengerRailRun,
        line: &super::TransitLine,
        stop: &super::TransitStop,
    ) -> bool {
        line.stops.get(run.next_call) == Some(&stop.id)
            && !self.poses.contains_key(&stop.id)
            && self.riders.contains_key(&id)
            && self
                .platforms
                .get(&stop.id)
                .is_some_and(|&spec| at_platform(train, spec, stop.berth))
    }
}

pub fn rail_service_update(sim: &mut Simulation) {
    // The passenger budget of this tick subtracts what rail spends below. A
    // charge left from an earlier tick is not saved, so a resumed run would
    // plan with more work than the run it continues.
    sim.write::<RailRefresh>().spent = 0;
    {
        let rail = sim.read::<RailTransit>();
        if rail.lines.is_empty() && rail.held.is_empty() && !rail.topology_dirty {
            return;
        }
    }
    let now = elapsed_ticks(&sim.resources);
    let budget = rail_refresh_work_per_tick();
    let starts = {
        let (world, resources) = sim.world_res();
        let map = resources.read::<Map>();
        // Refreshing goes first; departing trains search with what it leaves.
        let mut remaining = budget;
        refresh_rail(world, resources, &map, now, &mut remaining);
        let mut transit = resources.write::<Transit>();
        let mut rail = resources.write::<RailTransit>();
        let RailTransit {
            platforms,
            poses,
            lines,
            runs,
            riders,
            held,
            departures,
            upkeep_pending,
            pending_lines,
            topology_dirty,
            ..
        } = &mut *rail;
        if *topology_dirty {
            // A saved frontier belongs to the network it was started on.
            departures.clear();
        }
        let trains = resources.read::<ParCommandBuffer<TrainEnt>>();
        let mut counts = BTreeMap::<LineID, usize>::new();
        let mut starts = Vec::new();
        let mut suspend = BTreeSet::new();
        let mut ready = BTreeMap::<LineID, TrainID>::new();

        // Seen after shared boarding so the closing elapsed tick has its boarding pass.
        for (&id, run) in runs.iter_mut() {
            let (Some(train), Some(line), Some(config)) = (
                world.trains.get_mut(id),
                transit.lines.get(run.line),
                lines.get_mut(&run.line),
            ) else {
                continue;
            };
            let count = counts.entry(run.line).or_default();
            *count += 1;
            let retiring = config.removing || *count > usize::from(line.target_vehicles);
            let Some(stop) = line.stops.get(run.next_call) else {
                continue;
            };
            let platform = platforms[stop];
            if retiring && line.suspended && !riders.contains_key(&id) {
                trains.kill(id);
                continue;
            }
            if run.close_at.is_none() && !train.it.has_ended(0.0) {
                let previous = (run.next_call + line.stops.len() - 1) % line.stops.len();
                if now.0.saturating_sub(run.leg_started.0)
                    > config.leg_ticks[previous]
                        .saturating_mul(3)
                        .max(super::GIVE_UP_TICKS)
                {
                    suspend.insert(run.line);
                }
                continue;
            }
            let Some(pose) = poses.get(stop) else {
                // The platform lost its pose while a train with riders aboard ran for
                // its berth. The train stops at the berth, so that service can let the
                // riders off there; it would roll on at the speed it arrived with.
                if run.close_at.is_none()
                    && !run.braking_at_berth
                    && riders.contains_key(&id)
                    && train.it.has_ended(0.0)
                    && transit
                        .stops
                        .get(*stop)
                        .is_some_and(|site| measured_berth(train, platform, site.berth))
                {
                    train.it = Itinerary::NONE;
                    run.braking_at_berth = true;
                }
                suspend.insert(run.line);
                continue;
            };
            if run.close_at.is_none() {
                if !run.braking_at_berth {
                    let target = crate::map_dynamic::ItineraryTarget::DirectedLane(
                        platform.lane,
                        platform.offset,
                    );
                    if train.it.target() != Some(target)
                        || !measured_berth(train, platform, pose.berth)
                    {
                        suspend.insert(run.line);
                        continue;
                    }
                    train.it = Itinerary::NONE;
                    run.braking_at_berth = true;
                }
                if !at_platform(train, platform, pose.berth) {
                    continue;
                }
                run.braking_at_berth = false;
                let previous = (run.next_call + line.stops.len() - 1) % line.stops.len();
                let observed = now.0.saturating_sub(run.leg_started.0);
                let estimate = &mut config.leg_ticks[previous];
                *estimate = (7 * u128::from(*estimate) + u128::from(observed)).div_ceil(8) as u64;
                run.close_at = Some(Tick(now.0.saturating_add(config.schedule.dwell_ticks)));
                if run.next_call == 0 && !retiring && !line.suspended {
                    ready.entry(run.line).or_insert(id);
                }
                continue;
            }
            let close_at = run.close_at.unwrap();
            if !at_platform(train, platform, pose.berth) {
                continue;
            }
            if run.next_call == 0 && run.slot.is_none() && !retiring && !line.suspended {
                ready.entry(run.line).or_insert(id);
                continue;
            }
            if now < close_at {
                continue;
            }
            if retiring {
                // The service pass just gave every aboard rider this safe exit.
                trains.kill(id);
                continue;
            }
            if *topology_dirty || line.suspended {
                continue;
            }
            let next_call = (run.next_call + 1) % line.stops.len();
            let Some(target) = platforms
                .get(&line.stops[next_call])
                .filter(|_| poses.contains_key(&line.stops[next_call]))
            else {
                suspend.insert(run.line);
                continue;
            };
            // The search spends the shared rail work and resumes next tick when
            // it runs out, with its frontier saved.
            let mut search = departures.remove(&id);
            let route = match Itinerary::route_with_work(
                now,
                train.trans.pos,
                Some(platform.lane),
                crate::map_dynamic::ItineraryTarget::DirectedLane(target.lane, target.offset),
                &map,
                crate::map::PathKind::Rail,
                &mut search,
                &mut remaining,
            ) {
                std::task::Poll::Pending => {
                    if let Some(search) = search {
                        departures.insert(id, search);
                    }
                    continue;
                }
                std::task::Poll::Ready(None) => {
                    suspend.insert(run.line);
                    continue;
                }
                std::task::Poll::Ready(Some(route)) => route,
            };
            train.it = route;
            run.next_call = next_call;
            run.call_sequence = run.call_sequence.saturating_add(1);
            run.close_at = None;
            run.leg_started = now;
            if next_call == 0 {
                run.slot = None;
            }
        }

        // Audit HOTFIX-D item 7: apply pending suspensions before slot
        // allocation, so a line suspended this tick cannot buy a replacement
        // train on its stale eligibility flag.
        for line in suspend {
            transit.suspend(line, now);
        }
        // A ready train has priority over a purchase. Once a full dwell no
        // longer fits before the deadline, advance to the next available slot.
        for (&id, config) in lines.iter_mut() {
            let Some(line) = transit.lines.get(id) else {
                continue;
            };
            if *topology_dirty || config.removing || line.suspended || line.target_vehicles == 0 {
                continue;
            }
            let schedule = config.schedule;
            let dwell_end = now.0.saturating_add(schedule.dwell_ticks);
            let next = config.next_service_slot(dwell_end);
            config.missed_slots = config
                .missed_slots
                .saturating_add((next - config.next_slot) / schedule.headway_ticks);
            config.next_slot = next;
            if dwell_end < config.next_slot {
                continue;
            }
            if let Some(&train) = ready.get(&id) {
                let run = runs.get_mut(&train).unwrap();
                run.slot = Some(config.next_slot);
                run.close_at = Some(Tick(dwell_end));
                config.next_slot = config.next_slot.saturating_add(schedule.headway_ticks);
                continue;
            }
            if counts.get(&id).copied().unwrap_or(0) < usize::from(line.target_vehicles) {
                let spec = platforms[&line.stops[0]];
                if poses.contains_key(&line.stops[0]) {
                    starts.push((id, spec, config.consist.clone()));
                }
            }
        }
        resources.write::<RailRefresh>().spent = budget - remaining;
        for run in runs.values() {
            if let Some(config) = lines.get(&run.line) {
                *upkeep_pending += i128::from(config.daily_upkeep.inner());
            }
        }
        if now.0 % TICKS_PER_HOUR == 0 && *upkeep_pending != 0 {
            let charge = (*upkeep_pending / i128::from(TICKS_PER_BUDGET_DAY)) as i64;
            *upkeep_pending %= i128::from(TICKS_PER_BUDGET_DAY);
            Budget::apply(
                resources,
                BudgetCategory::TransitUpkeep,
                -Money::new_inner(charge),
            );
        }
        held.retain(|&id, hold| {
            world.edit_human(id, |human| {
                if now >= hold.deadline && human.router.target_dest.is_some() {
                    human.router.cancel_at_alight();
                }
                if now.0 % 256 == 0 {
                    let exit = platforms
                        .values()
                        .filter(|platform| Some(platform.lane) == hold.lane)
                        .filter_map(|&platform| platform_pose(&map, platform).ok())
                        .find(|pose| {
                            pose.berth.distance2(hold.position) <= BERTH_TOLERANCE.powi(2)
                        });
                    if let Some(pose) = exit {
                        Router::force_detach(human, pose.boarding, resources);
                        Router::walk_from_platform(human, pose.door, pose.sidewalk);
                    }
                }
            });
            world
                .humans
                .get(id)
                .is_some_and(|human| human.location == Location::TransitHeld)
        });
        let finished: Vec<_> = lines
            .iter()
            .filter(|(id, config)| config.removing && !counts.contains_key(id))
            .map(|(&id, _)| id)
            .collect();
        let mut refresh = resources.write::<RailRefresh>();
        for id in finished {
            lines.remove(&id);
            refresh.line_changed(id);
            pending_lines.remove(&id);
            transit.lines.remove(id);
            resources.write::<super::JourneyStats>().remove_line(id);
            transit.revision += 1;
        }
        drop(refresh);
        starts
    };

    for (line, platform, consist) in starts {
        // Recheck eligibility before charging: a suspension applied while the
        // purchase list was built must not buy a train.
        if sim
            .read::<Transit>()
            .lines
            .get(line)
            .is_some_and(|line| line.suspended)
        {
            continue;
        }
        let Some((_, price, _)) = fleet_spec(&consist) else {
            continue;
        };
        if sim.read::<Government>().money < price {
            continue;
        }
        let Some(train) = spawn_train(
            sim,
            &consist,
            RailWagonKind::Passenger,
            platform.lane,
            platform.offset,
        ) else {
            continue;
        };
        let mut rail = sim.write::<RailTransit>();
        let config = rail.lines.get_mut(&line).unwrap();
        let slot = config.next_slot;
        config.next_slot = slot.saturating_add(config.schedule.headway_ticks);
        let close_at = Tick(slot.max(now.0.saturating_add(config.schedule.dwell_ticks)));
        rail.runs.insert(
            train,
            PassengerRailRun {
                line,
                next_call: 0,
                close_at: Some(close_at),
                braking_at_berth: false,
                leg_started: now,
                call_sequence: 0,
                slot: Some(slot),
            },
        );
        drop(rail);
        Budget::apply(&sim.resources, BudgetCategory::Construction, -price);
    }
}

pub(crate) fn rail_train_dropped(sim: &mut Simulation, id: TrainID, train: &TrainEnt) {
    let (world, resources) = sim.world_res();
    let mut rail = resources.write::<RailTransit>();
    let Some(run) = rail.runs.remove(&id) else {
        return;
    };
    rail.departures.remove(&id);
    let riders = rail.riders.remove(&id).unwrap_or_default();
    let map = resources.read::<Map>();
    let transit = resources.read::<Transit>();
    let exit = transit
        .lines
        .get(run.line)
        .and_then(|line| line.stops.get(run.next_call))
        .and_then(|stop| rail.platforms.get(stop).copied())
        .and_then(|spec| Some((spec, platform_pose(&map, spec).ok()?)))
        .filter(|(spec, pose)| at_platform(train, *spec, pose.berth))
        .map(|(_, pose)| pose);
    let now = elapsed_ticks(resources);
    for id_human in riders {
        world.edit_human(id_human, |human| {
            if let Some(pose) = exit {
                Router::force_detach(human, pose.boarding, resources);
                Router::walk_from_platform(human, pose.door, pose.sidewalk);
            } else {
                human.location = Location::TransitHeld;
                human.trans.pos = train.trans.pos;
                rail.held.insert(
                    id_human,
                    HeldRider {
                        position: train.trans.pos,
                        lane: crate::souls::freight_station::train_lane(&map, train),
                        deadline: Tick(now.0.saturating_add(super::GIVE_UP_TICKS)),
                    },
                );
            }
            resources.write::<super::JourneyStats>().discard_plan(id_human);
        });
    }
}

impl PassengerRailRun {
    pub(super) fn boarding_open(&self, now: Tick) -> bool {
        self.close_at.is_some_and(|close| now <= close) && self.slot.is_some()
    }
}

const RAIL_REFRESH_WORK_PER_TICK: usize = 2048;

#[cfg(test)]
thread_local! {
    pub(crate) static RAIL_REFRESH_WORK_OVERRIDE: std::cell::Cell<Option<usize>> =
        const { std::cell::Cell::new(None) };
}

fn rail_refresh_work_per_tick() -> usize {
    #[cfg(test)]
    if let Some(work) = RAIL_REFRESH_WORK_OVERRIDE.with(std::cell::Cell::get) {
        return work;
    }
    RAIL_REFRESH_WORK_PER_TICK
}
const PLATFORM_REFRESH_WORK: usize = 32;

#[derive(Default, Serialize, Deserialize)]
pub(crate) struct RailRefresh {
    dirty: bool,
    #[serde(deserialize_with = "bounded_map::<_, _, _, MAX_RAIL_PLATFORMS>")]
    changed: BTreeMap<StopID, ()>,
    scan: DependencyScan,
    build: Option<(LineID, LoopRefresh)>,
    #[serde(skip)]
    pub(crate) spent: usize,
    /// What boarding spent of this tick's passenger work.
    #[serde(skip)]
    pub(crate) boarding: usize,
}

impl RailRefresh {
    /// The passenger work this tick has spent before routing takes its turn.
    pub(crate) fn work_spent(&self) -> usize {
        self.spent.saturating_add(self.boarding)
    }
}

#[cfg(test)]
impl RailRefresh {
    pub(crate) fn scanning(&self) -> Option<LineID> {
        self.scan.scanning
    }

    pub(crate) fn work_in_progress(&self) -> (bool, bool) {
        (
            self.scan.platform.is_some() || self.scan.line.is_some() || self.scan.scanning.is_some(),
            self.build.is_some(),
        )
    }
}

#[derive(Default, Serialize, Deserialize)]
struct DependencyScan {
    platform: Option<StopID>,
    platforms_done: bool,
    line: Option<LineID>,
    scanning: Option<LineID>,
    traversal: usize,
}

#[derive(Default, Serialize, Deserialize)]
struct LoopRefresh {
    #[serde(deserialize_with = "crate::world_command::bounded_command_vec::<_, _, 30>")]
    times: Vec<u64>,
    #[serde(
        deserialize_with = "crate::world_command::bounded_command_vec::<_, _, MAX_LOOP_TRAVERSALS>"
    )]
    paths: Vec<(Traversable, u64)>,
    search: Option<crate::map::RouteSearch>,
    leg: Option<Itinerary>,
    stamp_index: usize,
    train: Option<TrainID>,
    recovering: Option<TrainID>,
    #[serde(deserialize_with = "crate::world_command::bounded_command_vec::<_, _, MAX_RAIL_RUNS>")]
    recovered: Vec<(TrainID, Itinerary)>,
}

impl RailRefresh {
    /// A line was replaced or removed: its saved scan cursor and rebuild no
    /// longer describe it. The scan starts that line again.
    pub(super) fn line_changed(&mut self, line: LineID) {
        if self.scan.scanning == Some(line) {
            self.scan.scanning = None;
            self.scan.traversal = 0;
        }
        if self.build.as_ref().is_some_and(|(id, _)| *id == line) {
            self.build = None;
        }
    }

    /// Check the interrupted scan and rebuild against the loaded rail network.
    fn prove_work(&self, rail: &RailTransit, transit: &Transit, map: &Map) -> bool {
        let scan = &self.scan;
        let scan_fits = scan.scanning.is_none_or(|id| {
            rail.lines
                .get(&id)
                .is_some_and(|line| scan.traversal <= line.paths.len())
        }) && (self.dirty || scan.scanning.is_none());
        let build_fits = self
            .build
            .as_ref()
            .is_none_or(|(id, build)| build.fits(*id, rail, transit, map));
        scan_fits && build_fits
    }
}

impl LoopRefresh {
    /// Whether this saved rebuild can be the state of an interrupted `advance`.
    fn fits(&self, id: LineID, rail: &RailTransit, transit: &Transit, map: &Map) -> bool {
        use crate::map::PathKind;

        // The line may have been removed since the last refresh step. Then
        // the next step discards this work.
        let Some(line) = transit.lines.get(id).filter(|_| rail.lines.contains_key(&id)) else {
            return true;
        };
        let stops = line.stops.len();
        let platform_lane = |call: usize| Some(rail.platforms.get(line.stops.get(call)?)?.lane);
        let route_steps = |leg: &Itinerary| leg.get_route().map(|route| 1 + route.reversed_route.len());
        // A leg has a step cursor, and the cursor never passes the steps stamped.
        let leg_fits = match &self.leg {
            None => self.stamp_index == 0,
            Some(leg) => {
                self.times.len() < stops
                    && self.search.is_none()
                    && route_steps(leg).is_some_and(|steps| self.stamp_index <= steps)
            }
        };
        let search_fits = self.search.as_ref().is_none_or(|search| {
            // Leg `n` runs from call `n` to the next; recovery heads for a train's next call.
            let lanes = match self.recovering {
                None if self.times.len() < stops => platform_lane(self.times.len())
                    .zip(platform_lane((self.times.len() + 1) % stops))
                    .map(|(from, to)| (Some(from), to)),
                None => None,
                Some(train) => rail
                    .runs
                    .get(&train)
                    .filter(|run| run.line == id)
                    .and_then(|run| platform_lane(run.next_call))
                    .map(|to| (None, to)),
            };
            search.kind() == PathKind::Rail
                && search.belongs_to(map)
                && lanes.is_some_and(|(from, to)| {
                    from.is_none_or(|from| search.start_lane() == from) && search.end_lane() == to
                })
        });
        self.times.len() <= stops
            && self.paths.len() >= self.stamp_index
            && leg_fits
            && search_fits
            && self.recovering.is_none_or(|train| {
                self.times.len() == stops && self.leg.is_none() && rail.runs.contains_key(&train)
            })
            && self
                .recovered
                .iter()
                .all(|(train, leg)| rail.runs.contains_key(train) && leg.get_route().is_some())
    }
}

/// The edited ground may have changed what a platform stands on: have every
/// platform in `areas` checked again.
pub(crate) fn platforms_edited(
    resources: &crate::utils::resources::Resources,
    areas: impl IntoIterator<Item = Bounds>,
) {
    let touched = {
        let rail = resources.read::<RailTransit>();
        let transit = resources.read::<Transit>();
        let areas: Vec<_> = areas.into_iter().collect();
        let touched = rail
            .platform_areas(&transit)
            .any(|platform| areas.iter().any(|&area| overlaps(platform, area)));
        touched
    };
    if touched {
        revalidate_rail(resources);
    }
}

/// A station stopped being a station: every platform of it needs checking.
pub(crate) fn station_closed(resources: &crate::utils::resources::Resources, station: BuildingID) {
    let served = resources
        .read::<RailTransit>()
        .platforms
        .values()
        .any(|platform| platform.station == station);
    if served {
        revalidate_rail(resources);
    }
}

pub(super) fn revalidate_rail(resources: &crate::utils::resources::Resources) {
    let mut rail = resources.write::<RailTransit>();
    if rail.platforms.is_empty() {
        return;
    }
    rail.topology_dirty = true;
    // A frontier belongs to the network it was started on. Waiting for the next
    // service pass would let a save in between keep it.
    rail.departures.clear();
    let mut refresh = resources.write::<RailRefresh>();
    // Keep bindings already changed by an interrupted scan until the lines
    // which use those bindings have been checked.
    refresh.dirty = true;
    refresh.scan = DependencyScan::default();
    refresh.build = None;
}

fn refresh_platform(
    rail: &mut RailTransit,
    transit: &mut Transit,
    map: &Map,
    id: StopID,
    platform: RailPlatformSpec,
) -> bool {
    let Some(stop) = transit.stops.get_mut(id) else {
        return false;
    };
    let binding = platform_pose(map, platform)
        .ok()
        .map(|pose| (platform, pose))
        .or_else(|| {
            // Reconnect a retired track ID only to its same physical directed berth.
            let lane = map.nearest_lane(stop.berth, LaneKind::Rail, Some(BERTH_TOLERANCE))?;
            let track = map.get(lane)?;
            let offset = track
                .points
                .length_at_proj(track.points.project(stop.berth));
            let spec = RailPlatformSpec {
                lane,
                offset,
                ..platform
            };
            let pose = platform_pose(map, spec).ok()?;
            (pose.berth.is_close(stop.berth, BERTH_TOLERANCE)
                && pose.direction.xy().dot(stop.dir) >= 0.99)
                .then_some((spec, pose))
        });
    let Some((binding, pose)) = binding else {
        rail.poses.remove(&id);
        return true;
    };
    rail.platforms.insert(id, binding);
    let had_pose = rail.poses.insert(id, pose).is_some();
    let changed =
        (stop.berth, stop.walk_pos, stop.dir) != (pose.berth, pose.sidewalk, pose.direction.xy());
    if changed {
        stop.pos = pose.berth;
        stop.berth = pose.berth;
        stop.walk_pos = pose.sidewalk;
        stop.dir = pose.direction.xy();
    }
    changed || binding != platform || !had_pose
}

fn refresh_dependencies(
    refresh: &mut RailRefresh,
    rail: &mut RailTransit,
    transit: &mut Transit,
    map: &Map,
    now: Tick,
    remaining: &mut usize,
) {
    use std::ops::Bound::{Excluded, Unbounded};

    let scan = &mut refresh.scan;
    if !scan.platforms_done {
        loop {
            let lower = scan.platform.map_or(Unbounded, Excluded);
            let Some((&id, &spec)) = rail.platforms.range((lower, Unbounded)).next() else {
                scan.platforms_done = true;
                break;
            };
            if *remaining < PLATFORM_REFRESH_WORK {
                return;
            }
            *remaining -= PLATFORM_REFRESH_WORK;
            scan.platform = Some(id);
            if refresh_platform(rail, transit, map, id, spec) {
                refresh.changed.insert(id, ());
            }
        }
    }

    while *remaining != 0 {
        let lower = scan.line.map_or(Unbounded, Excluded);
        let Some((&id, line)) = rail.lines.range((lower, Unbounded)).next() else {
            refresh.dirty = false;
            refresh.changed.clear();
            rail.topology_dirty = false;
            break;
        };
        let rebound = if scan.scanning != Some(id) {
            scan.scanning = Some(id);
            scan.traversal = 0;
            *remaining -= 1;
            transit.lines[id]
                .stops
                .iter()
                .any(|stop| refresh.changed.contains_key(stop))
        } else {
            false
        };
        let mut stale = false;
        if !rebound {
            for &(traversal, stamp) in line.paths.get(scan.traversal..).unwrap_or_default() {
                if *remaining == 0 {
                    return;
                }
                *remaining -= 1;
                scan.traversal += 1;
                if traversal_stamp(map, traversal) != Some(stamp) {
                    stale = true;
                    break;
                }
            }
        }
        if rebound || stale {
            rail.pending_lines.insert(id, ());
            transit.suspend(id, now);
        }
        scan.line = Some(id);
        scan.scanning = None;
    }
}

impl LoopRefresh {
    fn advance(
        &mut self,
        world: &crate::World,
        map: &Map,
        rail: &RailTransit,
        line: &super::TransitLine,
        now: Tick,
        remaining: &mut usize,
    ) -> std::task::Poll<Result<(), Rejection>> {
        use std::ops::Bound::{Excluded, Unbounded};
        use std::task::Poll;

        let config = &rail.lines[&line.id];
        while self.times.len() < line.stops.len() {
            let index = self.times.len();
            let from = line.stops[index];
            let to = line.stops[(index + 1) % line.stops.len()];
            let (Some(pose), Some(_)) = (rail.poses.get(&from), rail.poses.get(&to)) else {
                return Poll::Ready(Err(Rejection::InvalidConnection));
            };
            let (from, to) = (rail.platforms[&from], rail.platforms[&to]);
            if from.length < train_length(&config.consist)
                || (from.lane == to.lane && from.offset >= to.offset)
            {
                return Poll::Ready(Err(Rejection::InvalidConnection));
            }
            if self.leg.is_none() {
                let target = crate::map_dynamic::ItineraryTarget::DirectedLane(to.lane, to.offset);
                match Itinerary::route_with_work(
                    Tick(0),
                    pose.berth,
                    Some(from.lane),
                    target,
                    map,
                    crate::map::PathKind::Rail,
                    &mut self.search,
                    remaining,
                ) {
                    Poll::Pending => return Poll::Pending,
                    Poll::Ready(None) => return Poll::Ready(Err(Rejection::InvalidConnection)),
                    Poll::Ready(Some(route)) => self.leg = Some(route),
                }
            }
            let path = self.leg.as_ref().and_then(Itinerary::get_route).unwrap();
            let steps = std::iter::once(&path.cur)
                .chain(&path.reversed_route)
                .skip(self.stamp_index);
            for &step in steps {
                if *remaining == 0 {
                    return Poll::Pending;
                }
                *remaining -= 1;
                if self.paths.len() == MAX_LOOP_TRAVERSALS {
                    return Poll::Ready(Err(Rejection::RoadWorkLimit));
                }
                let Some(stamp) = traversal_stamp(map, step) else {
                    return Poll::Ready(Err(Rejection::InvalidConnection));
                };
                self.paths.push((step, stamp));
                self.stamp_index += 1;
            }
            let Some(time) = rail_leg_time(map, from, to, self.leg.as_ref().unwrap()) else {
                return Poll::Ready(Err(Rejection::InvalidConnection));
            };
            self.times.push(time);
            self.leg = None;
            self.stamp_index = 0;
        }

        let lower = self.train.map_or(Unbounded, Excluded);
        for (&id, run) in rail.runs.range((lower, Unbounded)) {
            if *remaining == 0 {
                return Poll::Pending;
            }
            if self.recovering != Some(id) {
                self.search = None;
                self.recovering = Some(id);
            }
            if run.line == line.id && run.close_at.is_none() && !run.braking_at_berth {
                if let Some(train) = world.trains.get(id).filter(|train| train.it.is_missing()) {
                    if let Some(from) = crate::souls::freight_station::train_lane(map, train) {
                        let platform = rail.platforms[&line.stops[run.next_call]];
                        let target = crate::map_dynamic::ItineraryTarget::DirectedLane(
                            platform.lane,
                            platform.offset,
                        );
                        match Itinerary::route_with_work(
                            now,
                            train.trans.pos,
                            Some(from),
                            target,
                            map,
                            crate::map::PathKind::Rail,
                            &mut self.search,
                            remaining,
                        ) {
                            Poll::Pending => return Poll::Pending,
                            Poll::Ready(Some(route)) => self.recovered.push((id, route)),
                            Poll::Ready(None) => {}
                        }
                    }
                }
            }
            *remaining = remaining.saturating_sub(1);
            self.train = Some(id);
        }
        Poll::Ready(Ok(()))
    }
}

fn refresh_rail(
    world: &mut crate::World,
    resources: &crate::utils::resources::Resources,
    map: &Map,
    now: Tick,
    remaining: &mut usize,
) {
    let mut refresh = resources.write::<RailRefresh>();
    let mut rail = resources.write::<RailTransit>();
    if !refresh.dirty && rail.pending_lines.is_empty() {
        refresh.build = None;
        return;
    }
    let mut transit = resources.write::<Transit>();
    if refresh.dirty {
        refresh_dependencies(&mut refresh, &mut rail, &mut transit, map, now, remaining);
    }
    if !refresh.dirty {
        while *remaining != 0 {
            let Some((&id, ())) = rail.pending_lines.first_key_value() else {
                break;
            };
            let (_, mut build) = refresh
                .build
                .take()
                .filter(|(previous, _)| *previous == id)
                .unwrap_or_else(|| (id, LoopRefresh::default()));
            match build.advance(world, map, &rail, &transit.lines[id], now, remaining) {
                std::task::Poll::Pending => {
                    refresh.build = Some((id, build));
                    break;
                }
                std::task::Poll::Ready(result) => {
                    rail.pending_lines.remove(&id);
                    if result.is_err() {
                        continue;
                    }
                }
            }
            let config = rail.lines.get_mut(&id).unwrap();
            config.pattern_revision += 1;
            config.install_loop(RailLoop {
                times: build.times,
                paths: build.paths,
            });
            resources.write::<super::JourneyStats>().pattern_changed(id);
            transit.lines[id].suspended = false;
            transit.revision += 1;
            for (train, itinerary) in build.recovered {
                if let (Some(run), Some(entity)) = (
                    rail.runs.get_mut(&train),
                    world
                        .trains
                        .get_mut(train)
                        .filter(|train| train.it.is_missing()),
                ) {
                    entity.it = itinerary;
                    run.leg_started = now;
                }
            }
        }
    }
}

impl RailTransit {
    #[cfg(test)]
    pub(crate) fn searching_departures(&self) -> usize {
        self.departures.len()
    }

    pub(crate) fn has_occupied_runs(&self) -> bool {
        !self.riders.is_empty()
    }

    pub(crate) fn check_egress_crossing(
        &self,
        transit: &Transit,
        road: &geom::PolyLine3,
        width: f32,
        budget: &mut PrepareBudget,
    ) -> Result<(), Rejection> {
        for id in self.riders.keys() {
            budget.spend_road_work(1)?;
            let exit = self
                .runs
                .get(id)
                .and_then(|run| transit.lines.get(run.line)?.stops.get(run.next_call))
                .and_then(|stop| self.poses.get(stop))
                .ok_or(Rejection::OccupiedTrack)?;
            for (start, end) in [(exit.sidewalk, exit.door), (exit.door, exit.boarding)] {
                let connector = Segment::new(start.xy(), end.xy());
                let min_z = start.z.min(end.z) - PLATFORM_HEIGHT_TOLERANCE;
                let max_z = start.z.max(end.z) + PLATFORM_HEIGHT_TOLERANCE;
                for segment in road.segments() {
                    budget.spend_road_work(1)?;
                    if segment.src.z.min(segment.dst.z) <= max_z
                        && segment.src.z.max(segment.dst.z) >= min_z
                        && connector.distance(&Segment::new(segment.src.xy(), segment.dst.xy()))
                            <= width * 0.5 + 0.25
                    {
                        return Err(Rejection::OccupiedTrack);
                    }
                }
            }
        }
        Ok(())
    }

    /// Where a platform's deck and passenger connectors lie, with a margin.
    fn platform_area(&self, stop: StopID) -> Option<(BuildingID, Bounds)> {
        let spec = self.platforms.get(&stop)?;
        let pose = self.poses.get(&stop)?;
        let tail = pose.berth - pose.direction * spec.length;
        let points = [pose.sidewalk, pose.door, pose.boarding, pose.berth, tail];
        let low = points.iter().fold(Vec2::splat(f32::INFINITY), |low, p| low.min(p.xy()));
        let high = points.iter().fold(Vec2::splat(f32::NEG_INFINITY), |high, p| high.max(p.xy()));
        Some((spec.station, (low - Vec2::splat(AREA_MARGIN_M), high + Vec2::splat(AREA_MARGIN_M))))
    }

    /// The exit every train with riders aboard is heading for. `None` when one
    /// of those trains has no known exit, so nothing can be proved safe.
    pub(crate) fn exit_areas(&self, transit: &Transit) -> Option<Vec<(BuildingID, Bounds)>> {
        self.riders
            .keys()
            .map(|id| {
                let run = self.runs.get(id)?;
                let stop = *transit.lines.get(run.line)?.stops.get(run.next_call)?;
                self.platform_area(stop)
            })
            .collect()
    }

    /// Rejects a water edit that would disturb the exit of a train with riders.
    pub(crate) fn guard_water(
        &self,
        transit: &Transit,
        prepared: &crate::map::PreparedWaterEdit,
        remaining: &mut usize,
    ) -> Result<(), crate::map::WaterEditError> {
        use crate::map::{spend_water_work, WaterEditError};

        if self.riders.is_empty() || !prepared.changed() {
            return Ok(());
        }
        let exits = self.exit_areas(transit);
        for tile in prepared.affected_tiles() {
            spend_water_work(remaining, exits.as_ref().map_or(1, Vec::len).max(1))?;
            let corner = tile.corner();
            let area = (corner, tile.center() * 2.0 - corner);
            let Some(exits) = &exits else {
                // An aboard train without a known exit cannot be proved safe.
                return Err(WaterEditError::TopologyConflict { object: ProjectKind::Ground, tile });
            };
            if let Some(&(station, _)) = exits.iter().find(|&&(_, exit)| overlaps(exit, area)) {
                return Err(WaterEditError::TopologyConflict {
                    object: ProjectKind::Building(station),
                    tile,
                });
            }
        }
        Ok(())
    }

    /// Rejects a terrain edit over the exit of a train with riders.
    pub(crate) fn guard_terrain(&self, transit: &Transit, area: Bounds) -> Result<(), Rejection> {
        if self.riders.is_empty() {
            return Ok(());
        }
        match self.exit_areas(transit) {
            Some(exits) if !exits.iter().any(|&(_, exit)| overlaps(exit, area)) => Ok(()),
            _ => Err(Rejection::OccupiedTrack),
        }
    }

    /// The areas an edit must avoid to leave every platform alone. A platform
    /// that lost its pose is placed from its stop, with room for the connector
    /// that would bring it back: an edit there may be the repair.
    pub(crate) fn platform_areas<'a>(
        &'a self,
        transit: &'a Transit,
    ) -> impl Iterator<Item = Bounds> + 'a {
        self.platforms.iter().filter_map(move |(&stop, spec)| {
            if let Some((_, area)) = self.platform_area(stop) {
                return Some(area);
            }
            let site = transit.stops.get(stop)?;
            let tail = site.berth - site.dir.z0() * spec.length;
            let points = [site.berth, tail, site.walk_pos];
            let low = points.iter().fold(Vec2::splat(f32::INFINITY), |low, p| low.min(p.xy()));
            let high = points.iter().fold(Vec2::splat(f32::NEG_INFINITY), |high, p| high.max(p.xy()));
            let reach = Vec2::splat(AREA_MARGIN_M + 2.0 * MAX_CONNECTOR_M);
            Some((low - reach, high + reach))
        })
    }

    pub(crate) fn platform_walk_metres(&self, stop: StopID) -> f32 {
        self.poses.get(&stop).map_or(0.0, |pose| {
            pose.sidewalk.distance(pose.door) + pose.door.distance(pose.boarding)
        })
    }

    pub fn riders(&self, train: TrainID) -> impl Iterator<Item = HumanID> + '_ {
        self.riders
            .get(&train)
            .into_iter()
            .flat_map(|ids| ids.iter().copied())
    }

    pub(super) fn board(&mut self, train: TrainID, rider: HumanID) {
        self.riders.entry(train).or_default().insert(rider);
    }

    pub(super) fn alight(&mut self, train: TrainID, rider: HumanID) {
        if let Some(riders) = self.riders.get_mut(&train) {
            riders.remove(&rider);
            if riders.is_empty() {
                self.riders.remove(&train);
            }
        }
    }

    pub(crate) fn protects_station(&self, transit: &Transit, station: BuildingID) -> bool {
        self.runs.values().any(|run| {
            transit.lines.get(run.line).is_some_and(|line| {
                line.stops.iter().any(|stop| {
                    self.platforms
                        .get(stop)
                        .is_some_and(|platform| platform.station == station)
                })
            })
        })
    }

    /// Reject edits that can invalidate the installed path to the next safe exit.
    /// The edited junctions include both ends of any road the edit may reclip.
    pub(crate) fn check_occupied_egress(
        &self,
        transit: &Transit,
        world: &crate::World,
        map: &Map,
        affected: &[ProjectKind],
        budget: &mut PrepareBudget,
    ) -> Result<(), Rejection> {
        if self.riders.is_empty() {
            return Ok(());
        }
        let mut junctions = BTreeSet::new();
        for &project in affected {
            match project {
                ProjectKind::Road(id) => {
                    if let Some(road) = map.get(id) {
                        junctions.extend([road.src, road.dst]);
                    }
                }
                ProjectKind::Intersection(id) => {
                    junctions.insert(id);
                }
                _ => {}
            }
        }
        if junctions.is_empty() {
            return Ok(());
        }
        let affected_road = |id| {
            map.get(id).is_some_and(|road: &crate::map::Road| {
                junctions.contains(&road.src) || junctions.contains(&road.dst)
            })
        };
        let affected_lane = |id| map.get(id).is_some_and(|lane: &crate::map::Lane| affected_road(lane.parent));
        for &id in self.riders.keys() {
            budget.spend_road_work(1)?;
            let (Some(run), Some(train)) = (self.runs.get(&id), world.trains.get(id)) else {
                return Err(Rejection::OccupiedTrack);
            };
            let target = transit.lines.get(run.line)
                .and_then(|line| line.stops.get(run.next_call))
                .and_then(|stop| self.platforms.get(stop))
                .ok_or(Rejection::OccupiedTrack)?;
            if affected_lane(target.lane)
                || map.get(target.station)
                    .and_then(|station| station.connected_road)
                    .is_some_and(affected_road)
            {
                return Err(Rejection::OccupiedTrack);
            }
            for lane in occupied_lanes(&train.res) {
                budget.spend_road_work(1)?;
                if affected_lane(lane) {
                    return Err(Rejection::OccupiedTrack);
                }
            }
            if let Some(route) = train.it.get_route() {
                for traversal in std::iter::once(&route.cur).chain(&route.reversed_route) {
                    budget.spend_road_work(1)?;
                    let affected = match traversal.kind {
                        TraverseKind::Lane(lane) => affected_lane(lane),
                        TraverseKind::Turn(turn) => junctions.contains(&turn.parent),
                    };
                    if affected {
                        return Err(Rejection::OccupiedTrack);
                    }
                }
            }
        }
        Ok(())
    }
}

pub(crate) fn forget_rail_rider(sim: &Simulation, id: HumanID, location: &Location) {
    match *location {
        Location::RailTransit(train) => sim.write::<RailTransit>().alight(train, id),
        Location::TransitHeld => {
            sim.write::<RailTransit>().held.remove(&id);
        }
        _ => {}
    }
}

pub(crate) fn validate_rail_snapshot(sim: &Simulation) -> Result<(), &'static str> {
    let mut rail = sim.write::<RailTransit>();
    let transit = sim.read::<Transit>();
    let map = sim.map();
    let now = elapsed_ticks(&sim.resources);
    let day = i128::from(TICKS_PER_BUDGET_DAY);
    let max_upkeep = i128::from(Money::new_bucks(10_000).inner())
        * MAX_PASSENGER_STOCK as i128
        * MAX_RAIL_RUNS as i128;
    if !(0..=day - 1 + i128::from(TICKS_PER_HOUR) * max_upkeep).contains(&rail.upkeep_pending) {
        return Err("Invalid saved passenger rail upkeep");
    }
    if rail.pending_lines.keys().any(|&id| {
        !rail.lines.contains_key(&id) || transit.lines.get(id).is_none_or(|line| !line.suspended)
    }) {
        return Err("Invalid saved passenger rail refresh");
    }
    if !sim.read::<RailRefresh>().prove_work(&rail, &transit, &map) {
        return Err("Invalid saved passenger rail refresh work");
    }
    let refresh = sim.read::<RailRefresh>();
    rail.topology_dirty = refresh.dirty;
    // A pending scan has yet to look at the platforms after its cursor.
    let unscanned = |stop: StopID| {
        refresh.dirty
            && !refresh.scan.platforms_done
            && refresh.scan.platform.is_none_or(|checked| stop > checked)
    };
    if rail.topology_dirty {
        // A frontier belongs to the network it was started on, and the next
        // service pass drops it. The live run never saves one while a scan waits.
        rail.departures.clear();
    }
    let saved_poses = std::mem::take(&mut rail.poses);
    if saved_poses.keys().any(|stop| !rail.platforms.contains_key(stop)) {
        return Err("Orphaned saved passenger platform pose");
    }
    let mut poses = BTreeMap::new();
    for (&stop, platform) in &rail.platforms {
        let site = transit.stops.get(stop).ok_or("Missing saved passenger rail stop")?;
        if site.id != stop
            || !site.walk_pos.is_finite()
            || !site.berth.is_finite()
            || !platform.offset.is_finite()
            || !platform.length.is_finite()
            || platform.offset < platform.length
            || !(10.0..=MAX_RAIL_PLATFORM_M).contains(&platform.length)
        {
            return Err("Invalid saved passenger rail platform");
        }
        // Whether the pose existed is saved state. Recomputing it here would hide
        // a connector restored since the last scan, which is what queues its repair.
        match (saved_poses.get(&stop), platform_pose(&map, *platform)) {
            (Some(saved), Ok(pose))
                if *saved == pose
                    && (site.pos, site.berth, site.walk_pos, site.dir)
                        == (pose.berth, pose.berth, pose.sidewalk, pose.direction.xy()) =>
            {
                poses.insert(stop, pose);
            }
            // A scan still to come replaces a pose the ground no longer fits. Until
            // then the live run uses it (waiters walk to it), so a resumed run keeps it.
            // It was computed on an earlier map: its connector has to be one that
            // could have been, and it has to leave from the station's own door.
            (Some(saved), _)
                if unscanned(stop)
                    && saved.is_plausible()
                    && (site.pos, site.berth, site.walk_pos, site.dir)
                        == (saved.berth, saved.berth, saved.sidewalk, saved.direction.xy())
                    && map.get(platform.station).is_none_or(|station| {
                        station.kind != BuildingKind::TrainStation
                            || station.door_pos.xy().is_close(saved.door.xy(), 0.01)
                    }) =>
            {
                poses.insert(stop, *saved);
            }
            // The scan has checked this platform already, or the pose is no pose a
            // platform ever had: the live run cannot have written it.
            (Some(_), _) if rail.topology_dirty => {
                return Err("Invalid saved passenger platform pose");
            }
            _ if !rail.topology_dirty && rail.lines.keys().any(|&id| {
                transit.lines.get(id).is_some_and(|line| !line.suspended && line.stops.contains(&stop))
            }) => return Err("Invalid or unauthorized active passenger platform"),
            // A scan still to come recomputes whatever no longer fits.
            _ => {}
        }
    }
    for (&id, config) in &rail.lines {
        let Some(line) = transit.lines.get(id) else {
            return Err("Missing saved passenger rail line");
        };
        if line.id != id
            || !(2..=30).contains(&line.stops.len())
            || line.stops.iter().copied().collect::<BTreeSet<_>>().len() != line.stops.len()
            || line.target_vehicles > 10
            || (config.removing && line.target_vehicles != 0)
            || !(Money::ZERO..=Money::new_bucks(10)).contains(&line.fare)
            || !config.schedule.valid()
            || config.next_slot < config.schedule.anchor_elapsed.0
            || (config.next_slot - config.schedule.anchor_elapsed.0)
                % config.schedule.headway_ticks
                != 0
            || config.leg_ticks.len() != line.stops.len()
            || config.leg_ticks.iter().any(|&ticks| !(1..=10_000_000).contains(&ticks))
            || !line
                .stops
                .iter()
                .all(|stop| rail.platforms.contains_key(stop))
            || fleet_spec(&config.consist).is_none_or(|(seats, _, upkeep)| {
                seats != config.capacity || upkeep != config.daily_upkeep
            })
        {
            return Err("Invalid saved passenger rail line");
        }
        // A pending track edit can invalidate a pose, but never changes the
        // declared platform length. Check fit without rerouting the saved loop.
        if !line.suspended {
            let length = train_length(&config.consist);
            if line.stops.iter().any(|stop| rail.platforms[stop].length < length) {
                return Err("Saved passenger train exceeds platform length");
            }
        }
    }
    let mut stock = BTreeMap::<TrainID, Vec<_>>::new();
    if !rail.runs.is_empty() {
        for wagon in sim.world().wagons.values() {
            let leader = wagon.itfollower.leader;
            if rail.runs.contains_key(&leader) {
                let wagons = stock.entry(leader).or_default();
                if wagons.len() == MAX_PASSENGER_STOCK {
                    return Err("Oversized saved passenger consist");
                }
                wagons.push((wagon.wagon.kind, wagon.wagon.rolling_stock));
            }
        }
    }
    let mut run_counts = BTreeMap::<LineID, usize>::new();
    let mut assigned_slots = BTreeSet::new();
    for (&id, run) in &rail.runs {
        let (Some(train), Some(config), Some(line), Some(wagons)) = (
            sim.world().trains.get(id), rail.lines.get(&run.line), transit.lines.get(run.line), stock.get_mut(&id),
        ) else {
            return Err("Missing saved passenger rail run owner or consist");
        };
        let count = run_counts.entry(run.line).or_default();
        *count += 1;
        let locomotive = crate::transportation::train::calculate_locomotive(&config.consist);
        let mut expected = config.consist.clone();
        expected.sort_unstable();
        let mut actual: Vec<_> = wagons.iter().map(|&(_, stock)| stock).collect();
        actual.sort_unstable();
        if line.stops.get(run.next_call).is_none()
            || *count > 10
            || run.leg_started > now
            || run.braking_at_berth && run.close_at.is_some()
            || run.call_sequence > now.0
            || run.slot.is_some_and(|slot| {
                !assigned_slots.insert((run.line, slot))
                    || slot > now.0.saturating_add(600)
                    || (run.next_call == 0
                        && run.close_at.is_none_or(|close| {
                            !(slot..=slot.saturating_add(600)).contains(&close.0)
                        }))
            })
            || (run.next_call != 0 && run.slot.is_none())
            || run
                .close_at
                .is_some_and(|close| close.0 > now.0.saturating_add(600))
            || train.locomotive.length != locomotive.length
            || train.locomotive.max_speed != locomotive.max_speed
            || train.locomotive.acc_force != locomotive.acc_force
            || train.locomotive.dec_force != locomotive.dec_force
            || actual != expected
            || !wagons.iter().any(|&(kind, stock)| matches!(kind, RailWagonKind::Locomotive) && stock == config.consist[0])
            || wagons.iter().filter(|&&(kind, _)| matches!(kind, RailWagonKind::Locomotive)).count() != 1
            || wagons.iter().any(|&(kind, _)| matches!(kind, RailWagonKind::Freight))
        {
            return Err("Invalid saved passenger rail run");
        }
    }
    for (&id, search) in &rail.departures {
        let lanes = rail.runs.get(&id).filter(|run| run.close_at.is_some()).and_then(|run| {
            let line = transit.lines.get(run.line)?;
            let lane = |call: usize| Some(rail.platforms.get(line.stops.get(call)?)?.lane);
            Some((lane(run.next_call)?, lane((run.next_call + 1) % line.stops.len())?))
        });
        if lanes.is_none_or(|(from, to)| {
            search.kind() != crate::map::PathKind::Rail
                || !search.belongs_to(&map)
                || search.start_lane() != from
                || search.end_lane() != to
        }) {
            return Err("Invalid saved passenger rail departure search");
        }
    }
    let mut riders = BTreeMap::<TrainID, BTreeSet<HumanID>>::new();
    let mut held_count = 0;
    for (id, human) in sim.world().humans.iter() {
        match human.location {
            Location::RailTransit(train) => {
                let Some(run) = rail.runs.get(&train) else {
                    return Err("Missing rider's passenger train");
                };
                let aboard = riders.entry(train).or_default();
                aboard.insert(id);
                let line = &transit.lines[run.line];
                let stop = line.stops[run.next_call];
                let platform = rail.platforms[&stop];
                let train = &sim.world().trains[train];
                // A platform that lost its pose is still where the train is bound for:
                // riders are let off at its berth, which the stop remembers.
                let berth = poses.get(&stop).map_or(transit.stops[stop].berth, |pose| pose.berth);
                let has_exit = if run.close_at.is_some() {
                    at_platform(train, platform, berth)
                } else if run.braking_at_berth {
                    measured_berth(train, platform, berth)
                } else {
                    train.it.target()
                        == Some(crate::map_dynamic::ItineraryTarget::DirectedLane(
                            platform.lane,
                            platform.offset,
                        ))
                };
                if human.collider.is_some()
                    || aboard.len() > rail.lines[&run.line].capacity
                    || !has_exit
                    || !matches!(human.router.cur_step(),
                        Some(crate::map_dynamic::RoutingStep::RideTransit { line: riding, alight })
                        if *riding == run.line && line.stops.contains(alight))
                {
                    return Err("Invalid saved passenger train occupancy");
                }
            }
            Location::TransitHeld => {
                held_count += 1;
                if human.collider.is_some()
                    || rail.held.get(&id).is_none_or(|hold| {
                        !hold.position.is_finite() || hold.position != human.trans.pos
                    })
                {
                    return Err("Invalid saved passenger rail recovery");
                }
            }
            _ => {}
        }
    }
    if held_count != rail.held.len() {
        return Err("Orphaned saved passenger rail recovery");
    }
    rail.riders = riders;
    rail.poses = poses;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::world_command::WorldCommand;
    use common::saveload::{Bincode, Encoder};

    /// The fleet-spec gate and the decode bound must agree on the cap: a
    /// 12-vehicle passenger consist clears it, a 13th vehicle does not.
    #[test]
    fn fleet_spec_pins_the_consist_cap_at_twelve() {
        crate::tests::init_test_simulation();
        let mut consist = vec![RollingStockID::new("locomotive")];
        for _ in 1..12 {
            consist.push(RollingStockID::new("passenger-wagon"));
        }
        assert!(fleet_spec(&consist).is_some());
        consist.push(RollingStockID::new("passenger-wagon"));
        assert!(fleet_spec(&consist).is_none());
    }

    fn rail_platforms(length: f32, switch: bool) -> (Simulation, Vec<StopID>) {
        use crate::map::LanePatternBuilder;
        use crate::world_command::WorldCommand;
        use geom::{vec2, Vec2, OBB};
        use prototypes::BuildingGen;

        crate::tests::init_test_simulation();
        let mut sim = Simulation::new_authored_flat(10, 0).unwrap();
        let apply = |sim: &mut Simulation, command: WorldCommand| {
            sim.apply_commands([&command]);
            let outcomes = sim.read::<crate::world_command::CommandOutcomes>();
            assert!(outcomes.last.is_empty(), "{:?}", outcomes.last);
        };
        let project = |sim: &Simulation, point: Vec2, radius: f32, filter: ProjectFilter| {
            let map = sim.map();
            let elevation = map.environment().height(point).unwrap();
            map.project(point.z(elevation), radius, filter)
        };
        let (west, east, south, north) = (550.0, 1_150.0, 600.0, 1_000.0);
        let road = LanePatternBuilder::new().build();
        let rail = LanePatternBuilder::new().rail(true).one_way(true).build();
        let connect = |sim: &mut Simulation, from: Vec2, to: Vec2, pattern: &crate::map::LanePattern| {
            let command = WorldCommand::MapMakeConnection {
                from: project(sim, from, 1.0, ProjectFilter::INTER),
                to: project(sim, to, 1.0, ProjectFilter::INTER),
                inter: None,
                pat: pattern.clone(),
            };
            apply(sim, command);
        };
        for y in [south, north] {
            connect(&mut sim, vec2(west + 25.0, y), vec2(east - 25.0, y), &road);
        }
        let setback = 50.0;
        let corners = [
            vec2(west, south + setback),
            vec2(east, south + setback),
            vec2(east, north - setback),
            vec2(west, north - setback),
        ];
        for (&from, &to) in corners.iter().zip(corners.iter().cycle().skip(1)) {
            connect(&mut sim, from, to, &rail);
        }
        if switch {
            // Split the existing track. Two collinear connections would merge.
            let junction = vec2(east, (south + north) * 0.5);
            let spur = WorldCommand::MapMakeConnection {
                from: project(&sim, junction + Vec2::X * 180.0, 1.0, ProjectFilter::INTER),
                to: project(&sim, junction, 2.0, ProjectFilter::ROAD),
                inter: None,
                pat: rail,
            };
            apply(&mut sim, spur);
        }
        let mut platforms = Vec::new();
        for (road_y, track_y, side) in [(south, south + setback, 1.0), (north, north - setback, -1.0)] {
            let x = 850.0;
            let parent = {
                let map = sim.map();
                let lane = map
                    .nearest_lane(vec2(x, road_y).z0(), LaneKind::Walking, Some(30.0))
                    .unwrap();
                map.lanes()[lane].parent
            };
            apply(
                &mut sim,
                WorldCommand::MapBuildSpecialBuilding {
                    pos: OBB::new(vec2(x, road_y + side * 16.0), Vec2::Y * side, 12.0, 20.0),
                    kind: BuildingKind::TrainStation,
                    gen: BuildingGen::House,
                    zone: None,
                    connected_road: Some(parent),
                },
            );
            let spec = {
                let map = sim.map();
                let station = map
                    .buildings()
                    .values()
                    .filter(|building| building.kind == BuildingKind::TrainStation)
                    .min_by_key(|building| ((building.door_pos.y - road_y).abs() as u32, building.id))
                    .unwrap()
                    .id;
                let lane = map
                    .nearest_lane(vec2(x, track_y).z0(), LaneKind::Rail, Some(30.0))
                    .unwrap();
                let track = &map.lanes()[lane];
                RailPlatformSpec {
                    station,
                    lane,
                    length,
                    offset: track
                        .points
                        .length_at_proj(track.points.project(vec2(x, track_y).z0())),
                }
            };
            apply(&mut sim, WorldCommand::TransitAddRailPlatform { platform: spec });
            platforms.push(*sim.read::<RailTransit>().platforms.keys().last().unwrap());
        }
        (sim, platforms)
    }

    fn passenger_rail_loop() -> (Simulation, LineID) {
        let (mut sim, calls) = rail_platforms(50.0, false);
        sim.apply_commands([&WorldCommand::TransitCreateRailLine {
            calls,
            consist: vec![RollingStockID::new("passenger-emu-front")],
            schedule: RailSchedule::default(),
        }]);
        assert_eq!(rejections(&sim), []);
        let line = *sim.read::<RailTransit>().lines.keys().next().unwrap();
        (sim, line)
    }

    fn assert_resumes_alike(live: &mut Simulation, ticks: usize, until: impl Fn(&Simulation) -> bool) {
        let mut resumed: Simulation = Bincode::decode(&Bincode::encode(&*live).unwrap()).unwrap();
        let (mut live_schedule, mut resumed_schedule) = (Simulation::schedule(), Simulation::schedule());
        assert_eq!(live.hashes(), resumed.hashes());
        for tick in 0..ticks {
            live.tick(&mut live_schedule, []);
            resumed.tick(&mut resumed_schedule, []);
            let (a, b) = (live.hashes(), resumed.hashes());
            let differing: Vec<_> = a
                .iter()
                .filter(|(name, hash)| b.get(*name) != Some(hash))
                .map(|(name, _)| name.as_str())
                .collect();
            assert!(differing.is_empty(), "{differing:?} diverged {tick} ticks after resume");
            if until(live) {
                return;
            }
        }
        panic!("the interrupted work never finished");
    }

    #[test]
    fn p8_resume_saved_rail_refresh_scan_like_the_uninterrupted_run() {
        let (mut sim, _) = passenger_rail_loop();
        let mut schedule = Simulation::schedule();
        for _ in 0..5 {
            sim.tick(&mut schedule, []);
        }
        RAIL_REFRESH_WORK_OVERRIDE.with(|work| work.set(Some(40)));
        revalidate_rail(&sim.resources);
        for _ in 0..40 {
            sim.tick(&mut schedule, []);
            if sim.read::<RailRefresh>().work_in_progress().0 {
                break;
            }
        }
        assert!(sim.read::<RailRefresh>().work_in_progress().0, "the dependency scan finished at once");
        assert!(sim.read::<RailRefresh>().dirty);
        assert_resumes_alike(&mut sim, 400, |sim| !sim.read::<RailRefresh>().dirty);
        RAIL_REFRESH_WORK_OVERRIDE.with(|work| work.set(None));
    }

    #[test]
    fn p8_resume_saved_rail_loop_rebuild_like_the_uninterrupted_run() {
        let (mut sim, line) = passenger_rail_loop();
        let mut schedule = Simulation::schedule();
        for _ in 0..5 {
            sim.tick(&mut schedule, []);
        }
        RAIL_REFRESH_WORK_OVERRIDE.with(|work| work.set(Some(6)));
        let now = elapsed_ticks(&sim.resources);
        sim.write::<RailTransit>().pending_lines.insert(line, ());
        sim.write::<Transit>().suspend(line, now);
        for _ in 0..40 {
            sim.tick(&mut schedule, []);
            if sim.read::<RailRefresh>().work_in_progress().1 {
                break;
            }
        }
        assert!(sim.read::<RailRefresh>().work_in_progress().1, "the loop rebuild finished at once");
        assert_resumes_alike(&mut sim, 400, |sim| sim.read::<RailTransit>().pending_lines.is_empty());
        RAIL_REFRESH_WORK_OVERRIDE.with(|work| work.set(None));
    }

    /// Restores the default refresh budget when a test ends, even by panic.
    struct RefreshBudget;

    impl RefreshBudget {
        fn limit(work: usize) -> Self {
            RAIL_REFRESH_WORK_OVERRIDE.with(|knob| knob.set(Some(work)));
            Self
        }
    }

    impl Drop for RefreshBudget {
        fn drop(&mut self) {
            RAIL_REFRESH_WORK_OVERRIDE.with(|knob| knob.set(None));
        }
    }

    fn tick_while(sim: &mut Simulation, limit: usize, mut keep_going: impl FnMut(&Simulation) -> bool) {
        let mut schedule = Simulation::schedule();
        for _ in 0..limit {
            if !keep_going(sim) {
                return;
            }
            sim.tick(&mut schedule, []);
        }
        panic!("the awaited state was never reached");
    }

    fn run_ticks(sim: &mut Simulation, count: usize) {
        let mut schedule = Simulation::schedule();
        for _ in 0..count {
            sim.tick(&mut schedule, []);
        }
    }

    fn reloads(sim: &Simulation) -> Result<Simulation, String> {
        Bincode::decode::<Simulation>(&Bincode::encode(sim).unwrap()).map_err(|error| error.to_string())
    }

    /// Puts a train of the line at its first platform, as a start would.
    fn start_train(sim: &mut Simulation, line: LineID) -> TrainID {
        let (stop, consist) = {
            let transit = sim.read::<Transit>();
            let rail = sim.read::<RailTransit>();
            (transit.lines[line].stops[0], rail.lines[&line].consist.clone())
        };
        let platform = sim.read::<RailTransit>().platforms[&stop];
        let train = spawn_train(sim, &consist, RailWagonKind::Passenger, platform.lane, platform.offset).unwrap();
        let now = elapsed_ticks(&sim.resources);
        sim.write::<RailTransit>().runs.insert(
            train,
            PassengerRailRun {
                line,
                next_call: 0,
                close_at: Some(Tick(now.0 + 100)),
                braking_at_berth: false,
                leg_started: now,
                call_sequence: 0,
                slot: Some(now.0),
            },
        );
        train
    }

    fn first_station(sim: &Simulation, line: LineID) -> BuildingID {
        let stop = sim.read::<Transit>().lines[line].stops[0];
        sim.read::<RailTransit>().platforms[&stop].station
    }

    fn rejections(sim: &Simulation) -> Vec<Rejection> {
        sim.read::<crate::world_command::CommandOutcomes>()
            .last
            .iter()
            .map(|&(_, reason)| reason)
            .collect()
    }

    #[test]
    fn p8_resume_idle_rail_work_charge_does_not_outlive_its_tick() {
        let (mut sim, line) = passenger_rail_loop();
        sim.apply_commands([&WorldCommand::TransitRemoveLine { line }]);
        assert!(sim.read::<RailTransit>().lines.is_empty());
        // The last refresh's cost used to stay behind once service stopped, so a
        // resumed run (which decodes zero) planned with a larger passenger budget.
        sim.write::<RailRefresh>().spent = 64;
        run_ticks(&mut sim, 1);
        assert_eq!(sim.read::<RailRefresh>().spent, 0);
    }

    #[test]
    fn p8_resume_removing_a_line_mid_scan_drops_its_cursor() {
        let (mut sim, line) = passenger_rail_loop();
        let _budget = RefreshBudget::limit(40);
        revalidate_rail(&sim.resources);
        tick_while(&mut sim, 200, |sim| sim.read::<RailRefresh>().scanning() != Some(line));
        sim.apply_commands([&WorldCommand::TransitRemoveLine { line }]);
        assert_eq!(rejections(&sim), []);
        assert!(sim.read::<RailTransit>().lines.is_empty());
        let reloaded = reloads(&sim);
        assert!(reloaded.is_ok(), "{:?}", reloaded.err());
        run_ticks(&mut sim, 50);
    }

    #[test]
    fn p8_resume_editing_a_line_mid_scan_restarts_its_scan_and_build() {
        let (mut sim, line) = passenger_rail_loop();
        let _budget = RefreshBudget::limit(40);
        revalidate_rail(&sim.resources);
        tick_while(&mut sim, 200, |sim| sim.read::<RailRefresh>().scanning() != Some(line));
        sim.write::<RailRefresh>().build =
            Some((line, LoopRefresh { times: vec![7], ..LoopRefresh::default() }));
        let stops: Vec<_> = sim.read::<Transit>().lines[line].stops.iter().rev().copied().collect();
        sim.apply_commands([&WorldCommand::TransitEditLine { line, stops }]);
        assert_eq!(rejections(&sim), []);
        assert_eq!(sim.read::<RailRefresh>().scanning(), None);
        assert!(!sim.read::<RailRefresh>().work_in_progress().1);
        // A cursor left beyond a shorter replacement route must not index past it.
        sim.write::<RailRefresh>().scan.scanning = Some(line);
        sim.write::<RailRefresh>().scan.traversal = usize::MAX;
        run_ticks(&mut sim, 50);
    }

    #[test]
    fn p8_resume_reload_cannot_hide_a_restored_connector() {
        let (mut sim, line) = passenger_rail_loop();
        let stop = *sim.read::<RailTransit>().platforms.keys().next().unwrap();
        run_ticks(&mut sim, 3);
        let intact = sim.read::<RailTransit>().platforms[&stop];
        // A platform shorter than the minimum fails its connector check.
        sim.write::<RailTransit>().platforms.get_mut(&stop).unwrap().length = 5.0;
        revalidate_rail(&sim.resources);
        tick_while(&mut sim, 100, |sim| {
            sim.read::<RailRefresh>().dirty || !sim.read::<RailTransit>().pending_lines.is_empty()
        });
        assert!(sim.read::<Transit>().lines[line].suspended);
        assert!(!sim.read::<RailTransit>().poses.contains_key(&stop));

        // Restore the connector and save before the next scan can notice.
        sim.write::<RailTransit>().platforms.insert(stop, intact);
        revalidate_rail(&sim.resources);
        assert_resumes_alike(&mut sim, 400, |sim| !sim.read::<Transit>().lines[line].suspended);
    }

    #[test]
    fn p8_rail_authoring_routes_the_loop_once_per_command() {
        let (mut sim, line) = passenger_rail_loop();
        let (calls, consist) = {
            let transit = sim.read::<Transit>();
            let rail = sim.read::<RailTransit>();
            (transit.lines[line].stops.clone(), rail.lines[&line].consist.clone())
        };
        let routed = || LOOP_VALIDATIONS.with(std::cell::Cell::get);
        let before = routed();
        sim.apply_commands([&WorldCommand::TransitCreateRailLine {
            calls: calls.clone(),
            consist,
            schedule: RailSchedule::default(),
        }]);
        assert_eq!(rejections(&sim), []);
        assert_eq!(sim.read::<RailTransit>().lines.len(), 2);
        assert_eq!(routed() - before, 1, "the committed command routed its loop again");

        let before = routed();
        sim.apply_commands([&WorldCommand::TransitEditLine {
            line,
            stops: calls.iter().rev().copied().collect(),
        }]);
        assert_eq!(rejections(&sim), []);
        assert_eq!(routed() - before, 1, "the committed edit routed its loop again");
    }

    #[test]
    fn p8_rail_terraform_repair_reaches_a_platform_that_lost_its_pose() {
        use crate::map::TerraformKind;

        let (mut sim, line) = passenger_rail_loop();
        let stop = sim.read::<Transit>().lines[line].stops[0];
        run_ticks(&mut sim, 3);
        let intact = sim.read::<RailTransit>().platforms[&stop];
        let door = sim.read::<RailTransit>().poses[&stop].door;
        // A platform shorter than the minimum fails its connector check: the scan
        // drops its pose and suspends the line.
        sim.write::<RailTransit>().platforms.get_mut(&stop).unwrap().length = 5.0;
        revalidate_rail(&sim.resources);
        tick_while(&mut sim, 200, |sim| {
            sim.read::<RailRefresh>().dirty || !sim.read::<RailTransit>().pending_lines.is_empty()
        });
        assert!(sim.read::<Transit>().lines[line].suspended);
        assert!(!sim.read::<RailTransit>().poses.contains_key(&stop));

        // The fault goes away, and the next thing to happen near the platform is a
        // terrain edit. It has to queue the repair although no pose marks the platform.
        sim.write::<RailTransit>().platforms.insert(stop, intact);
        assert!(!sim.read::<RailTransit>().topology_dirty);
        sim.apply_commands([&WorldCommand::Terraform {
            kind: TerraformKind::Elevation,
            center: door.xy(),
            radius: 10.0,
            amount: 0.2,
            level: 0.0,
            slope: None,
        }]);
        assert_eq!(rejections(&sim), []);
        assert!(
            sim.read::<RailTransit>().topology_dirty,
            "a terrain edit beside a pose-less platform queued no repair"
        );
        tick_while(&mut sim, 400, |sim| sim.read::<Transit>().lines[line].suspended);
    }

    #[test]
    fn p8_resume_a_save_before_the_scan_keeps_the_pose_the_live_run_still_uses() {
        let (mut sim, line) = passenger_rail_loop();
        let stop = sim.read::<Transit>().lines[line].stops[0];
        run_ticks(&mut sim, 3);
        let pose = sim.read::<RailTransit>().poses[&stop];
        // The station burns down and the platform stops fitting it; the scan has not looked yet.
        let station = sim.read::<RailTransit>().platforms[&stop].station;
        crate::souls::demolition::ruin_site(&mut sim, station, crate::souls::demolition::SiteRemnantCause::Fire).unwrap();
        assert!(sim.read::<RailRefresh>().dirty);
        let resumed = reloads(&sim).unwrap();
        assert!(
            resumed.read::<RailTransit>().poses.get(&stop) == Some(&pose),
            "the resumed run lost a pose the live run still serves waiters with"
        );
        assert_resumes_alike(&mut sim, 400, |sim| {
            !sim.read::<RailRefresh>().dirty && sim.read::<Transit>().lines[line].suspended
        });
    }

    #[test]
    fn p8_rail_closed_station_lets_the_riders_aboard_off_at_its_berth() {
        use crate::souls::demolition::{ruin_site, SiteRemnantCause};
        use crate::souls::human::spawn_human;

        let (mut sim, line) = passenger_rail_loop();
        let train = start_train(&mut sim, line);
        let station = first_station(&sim, line);
        let rider = {
            let lot = sim.map().lots().values().next().unwrap().id;
            let house = sim.map_mut().build_house(lot).unwrap();
            sim.write::<crate::map_dynamic::BuildingInfos>().insert(house);
            crate::souls::residence::on_house_built(&sim, house);
            spawn_human(&mut sim, house).unwrap()
        };
        sim.world_res().0.edit_human(rider, |human| {
            human.location = Location::RailTransit(train);
            human.router = Router::new(None);
        });
        sim.write::<RailTransit>().board(train, rider);
        assert_eq!(sim.get(rider).unwrap().location, Location::RailTransit(train));

        // Fire closes the station: it cannot be refused, so the rider must not be stranded.
        ruin_site(&mut sim, station, SiteRemnantCause::Fire).unwrap();
        tick_while(&mut sim, 600, |sim| {
            sim.get(rider).is_some_and(|human| human.location == Location::RailTransit(train))
        });
        assert_eq!(sim.get(rider).unwrap().location, Location::Outside);
        assert!(sim.read::<RailTransit>().riders(train).next().is_none());
    }

    /// A resident aboard `train`, booked on the ride from call `board` to call `alight`.
    fn seat_rider(
        sim: &mut Simulation, line: LineID, train: TrainID, board: usize, alight: usize, sequence: u64,
    ) -> HumanID {
        use crate::map_dynamic::{BuildingInfos, RoutingStep};
        use crate::souls::human::spawn_human;
        use crate::SoulID;

        let house = {
            let lot = sim.map().lots().values().next().unwrap().id;
            let house = sim.map_mut().build_house(lot).unwrap();
            sim.write::<BuildingInfos>().insert(house);
            crate::souls::residence::on_house_built(sim, house);
            house
        };
        let rider = spawn_human(sim, house).unwrap();
        sim.write::<BuildingInfos>().get_out(house, SoulID::Human(rider));
        let now = elapsed_ticks(&sim.resources);
        let (from, to, walk_pos, slot) = {
            let transit = sim.read::<Transit>();
            let rail = sim.read::<RailTransit>();
            let run = &rail.runs[&train];
            let stops = &transit.lines[line].stops;
            (stops[board], stops[alight], transit.stops[stops[alight]].walk_pos, run.slot)
        };
        let booked = [
            RoutingStep::WaitAtStop { stop: from, line, since: now },
            RoutingStep::RideTransit { line, alight: to },
        ];
        {
            let transit = sim.read::<Transit>();
            sim.write::<super::super::JourneyStats>()
                .install_plan(rider, now, &booked, &transit, [Some((board as u8, alight as u8)), None]);
        }
        sim.world_res().0.edit_human(rider, |human| {
            human.location = Location::RailTransit(train);
            human.router = Router::new(None);
            human.router.set_test_route(
                crate::map_dynamic::Destination::Outside(walk_pos),
                vec![RoutingStep::RideTransit { line, alight: to }, RoutingStep::WalkTo(walk_pos)],
            );
        });
        super::super::journey::record_board(
            &sim.resources,
            rider,
            &sim.get(rider).unwrap().router,
            line,
            Money::ZERO,
            now,
            now,
            super::super::journey::ServiceOccurrence {
                vehicle: super::super::service::ServiceVehicle::Rail(train),
                sequence,
                ordinal: board as u8,
                scheduled_slot: slot,
            },
        );
        sim.write::<RailTransit>().board(train, rider);
        rider
    }

    /// A train with a booked rider aboard, on its way from the first call to the second.
    fn occupied_train_under_way() -> (Simulation, LineID, TrainID, HumanID) {
        let (mut sim, line) = passenger_rail_loop();
        let train = start_train(&mut sim, line);
        sim.write::<Transit>().lines[line].target_vehicles = 1;
        let rider = seat_rider(&mut sim, line, train, 0, 1, 0);
        tick_while(&mut sim, 3_000, |sim| sim.read::<RailTransit>().runs[&train].next_call == 0);
        assert!(sim.read::<RailTransit>().runs[&train].close_at.is_none());
        assert_eq!(sim.get(rider).unwrap().location, Location::RailTransit(train));
        (sim, line, train, rider)
    }

    /// HOTFIX-D item 7: a leg timeout suspends the line on this tick. The slot
    /// allocation still reads the stale flag and buys a spare train for the
    /// suspended line, which then stands with no service to run.
    #[test]
    fn a_line_suspended_this_tick_does_not_buy_a_replacement_train() {
        let (mut sim, line) = passenger_rail_loop();
        let train = start_train(&mut sim, line);
        // Run until the train is under way between platforms.
        tick_while(&mut sim, 3_000, |sim| {
            sim.read::<RailTransit>()
                .runs
                .get(&train)
                .is_some_and(|run| run.close_at.is_some())
        });
        assert!(sim.read::<RailTransit>().runs[&train].close_at.is_none());
        // Let the departed train clear the first berth so a replacement could start there.
        let berth = {
            let rail = sim.read::<RailTransit>();
            let stop = sim.read::<Transit>().lines[line].stops[0];
            let spec = rail.platforms.get(&stop).copied().unwrap();
            platform_pose(&sim.map(), spec).unwrap().berth
        };
        let mut clear_schedule = Simulation::schedule();
        for _ in 0..2_000 {
            sim.tick(&mut clear_schedule, []);
            let pos = sim.world.trains[train].trans.pos;
            if pos.distance2(berth) > 80.0 * 80.0 {
                break;
            }
        }
        assert!(
            sim.world.trains[train].trans.pos.distance2(berth) > 40.0 * 40.0,
            "the train must clear the berth for the purchase to be possible"
        );
        // The leg blew its give-up budget: the next service tick suspends the line.
        // Move the clock past the budget floor so the backdate below cannot saturate.
        use prototypes::GameTime;
        sim.write::<GameTime>().tick =
            Tick(crate::INITIAL_TICK + super::super::GIVE_UP_TICKS + 2);
        let now = elapsed_ticks(&sim.resources);
        sim.write::<RailTransit>()
            .runs
            .get_mut(&train)
            .unwrap()
            .leg_started = Tick(now.0.saturating_sub(super::super::GIVE_UP_TICKS + 1));
        // One spare slot of fleet capacity, and a service slot due this tick.
        sim.write::<Transit>().lines[line].target_vehicles = 2;
        {
            let mut rail = sim.write::<RailTransit>();
            let config = rail.lines.get_mut(&line).unwrap();
            config.next_slot = 0;
            config.schedule.anchor_elapsed = Tick(now.0);
        }
        let money = sim.read::<crate::economy::Government>().money;
        let price = {
            let rail = sim.read::<RailTransit>();
            fleet_spec(&rail.lines[&line].consist).unwrap().1
        };
        assert!(money >= price, "the fixture must afford the purchase");
        let mut schedule = Simulation::schedule();
        schedule.retain_systems(|name| name == "transit_board_update");
        sim.tick(&mut schedule, []);
        assert!(sim.read::<Transit>().lines[line].suspended);
        assert_eq!(
            sim.read::<RailTransit>().runs.len(),
            1,
            "a line suspended this tick must not buy a train"
        );
        assert_eq!(sim.read::<crate::economy::Government>().money, money);
    }

    fn twelve_car_command(calls: Vec<StopID>) -> WorldCommand {
        let mut consist = vec![RollingStockID::new("passenger-wagon"); 12];
        consist[0] = RollingStockID::new("locomotive");
        assert_eq!(train_length(&consist), 201.0);
        WorldCommand::TransitCreateRailLine {
            calls,
            consist,
            schedule: RailSchedule {
                anchor_elapsed: Tick(120),
                ..RailSchedule::default()
            },
        }
    }

    #[test]
    fn twelve_car_short_platform_rejected_on_creation_and_reopen() {
        let (mut short, calls) = rail_platforms(200.0, false);
        short.apply_commands([&twelve_car_command(calls)]);
        assert_eq!(rejections(&short), [Rejection::InvalidTrain]);
        assert!(short.read::<RailTransit>().lines.is_empty());

        let (mut sim, calls) = rail_platforms(201.0, false);
        sim.apply_commands([&twelve_car_command(calls.clone())]);
        assert_eq!(rejections(&sim), []);
        assert!(reloads(&sim).is_ok());
        sim.write::<RailTransit>()
            .platforms
            .get_mut(&calls[1])
            .unwrap()
            .length = 200.0;
        assert!(
            reloads(&sim).is_err(),
            "active line cannot fit its second platform"
        );
    }

    #[test]
    fn twelve_car_frame_and_switch_resume_at_and_over_the_cap() {
        use crate::transportation::train::TrainReservations;
        use crate::world_command::WorldCommands;

        let (mut sim, calls) = rail_platforms(210.0, true);
        let mut frame = WorldCommands::default();
        frame.push(twelve_car_command(calls));
        let bytes = Bincode::encode(&frame).unwrap();
        let decoded: WorldCommands = Bincode::decode(&bytes).unwrap();
        assert_eq!(Bincode::encode(&decoded).unwrap(), bytes);
        let WorldCommand::TransitCreateRailLine { consist, .. } = &mut frame.commands[0] else {
            unreachable!()
        };
        consist.push(RollingStockID::new("passenger-wagon"));
        assert!(Bincode::decode::<WorldCommands>(&Bincode::encode(&frame).unwrap()).is_err());

        sim.apply_commands(decoded.iter());
        assert_eq!(rejections(&sim), []);
        let line = *sim.read::<RailTransit>().lines.keys().next().unwrap();
        tick_while(&mut sim, 130, |sim| {
            sim.read::<RailTransit>().runs.is_empty()
        });
        let train = *sim.read::<RailTransit>().runs.keys().next().unwrap();
        let rider = seat_rider(&mut sim, line, train, 0, 1, 0);
        let switch = sim
            .map()
            .intersections()
            .values()
            .find(|i| i.roads.len() == 3)
            .unwrap()
            .id;
        let on_switch = |sim: &Simulation| {
            let claims = sim.read::<TrainReservations>();
            claims.localisations.iter().any(|(track, owners)| {
                matches!(track, TraverseKind::Turn(turn) if turn.parent == switch)
                    && owners.contains_key(&train)
            })
        };
        tick_while(&mut sim, 3000, |sim| !on_switch(sim));
        assert_eq!(sim.read::<TrainReservations>().reservations[&switch], train);
        let mut resumed = reloads(&sim).unwrap();
        let compare = |a: &Simulation, b: &Simulation| {
            let left = a.read::<TrainReservations>();
            let right = b.read::<TrainReservations>();
            assert_eq!(left.localisations, right.localisations);
            assert_eq!(left.reservations, right.reservations);
            assert_eq!(
                a.get(rider).unwrap().location,
                b.get(rider).unwrap().location
            );
            let run = |s: &Simulation| {
                let rail = s.read::<RailTransit>();
                let r = &rail.runs[&train];
                let passengers = rail.riders(train).collect::<Vec<_>>();
                (
                    r.next_call,
                    r.close_at,
                    r.slot,
                    r.call_sequence,
                    r.leg_started,
                    passengers,
                )
            };
            assert_eq!(run(a), run(b));
        };
        compare(&sim, &resumed);
        assert_eq!(sim.hashes(), resumed.hashes());
        assert_eq!(
            sim.read::<RailTransit>().riders(train).collect::<Vec<_>>(),
            [rider]
        );
        assert_eq!(
            sim.get(rider).unwrap().location,
            Location::RailTransit(train)
        );
        let (mut live_schedule, mut loaded_schedule) =
            (Simulation::schedule(), Simulation::schedule());
        for _ in 0..3000 {
            sim.tick(&mut live_schedule, []);
            resumed.tick(&mut loaded_schedule, []);
            compare(&sim, &resumed);
            if sim.read::<RailTransit>().runs[&train].call_sequence == 2 {
                break;
            }
        }
        assert!(!on_switch(&sim));
        assert_ne!(
            sim.get(rider).unwrap().location,
            Location::RailTransit(train)
        );
        assert_eq!(sim.read::<RailTransit>().riders(train).count(), 0);
        assert_eq!(sim.read::<RailTransit>().runs[&train].call_sequence, 2);
        assert_eq!(sim.hashes(), resumed.hashes());
        let at_cap = sim
            .world()
            .wagons
            .values()
            .filter(|w| w.itfollower.leader == train)
            .count();
        assert_eq!(at_cap, MAX_PASSENGER_STOCK);
        assert!(validate_rail_snapshot(&sim).is_ok());

        let follower = {
            let mut found = None;
            for (id, w) in sim.world().wagons.iter() {
                if w.itfollower.leader == train {
                    found = Some(id);
                    break;
                }
            }
            found.unwrap()
        };
        let src = sim.world().wagons.get(follower).unwrap();
        let extra = crate::world::WagonEnt {
            trans: src.trans,
            speed: src.speed.clone(),
            wagon: crate::transportation::train::RailWagon {
                kind: src.wagon.kind,
                rolling_stock: src.wagon.rolling_stock,
            },
            itfollower: crate::map_dynamic::ItineraryFollower {
                leader: src.itfollower.leader,
                head: src.itfollower.head,
                tail: src.itfollower.tail,
            },
        };
        sim.world.wagons.insert(extra);
        assert!(matches!(
            validate_rail_snapshot(&sim),
            Err("Oversized saved passenger consist")
        ));
    }

    #[test]
    fn p12_b1_fix_rail_departure_survives_held_save_and_does_not_repeat() {
        use crate::info_views::traffic::PassengerRun;
        use crate::info_views::JournalRead;

        let (mut sim, _, train, _) = occupied_train_under_way();
        let initial = sim.world.trains[train].trans.pos;
        let mut schedule = Simulation::schedule();
        schedule.retain_systems(|name| name == "itinerary_update");
        let advance =
            |sim: &mut Simulation, schedule: &mut crate::utils::scheduler::SeqSchedule, speed| {
                sim.world.trains[train].speed.0 = speed;
                sim.tick(schedule, []);
            };
        for _ in 0..3 {
            advance(&mut sim, &mut schedule, 0.0);
        }
        assert_eq!(sim.world.trains[train].trans.pos, initial);
        let mut loaded = reloads(&sim).unwrap();
        let read = |sim: &Simulation| {
            sim.passenger_departures(0, |read| {
                let JournalRead::Changes(events) = read else {
                    panic!("journal gap")
                };
                events
                    .map(|(_, event)| (event.run, event.accepted.owner, event.accepted.substep))
                    .collect::<Vec<_>>()
            })
        };
        for candidate in [&mut sim, &mut loaded] {
            candidate.set_info_observation(true);
            advance(candidate, &mut schedule, 2.0);
        }
        let departures = read(&sim);
        assert!(matches!(
            departures.as_slice(),
            [(PassengerRun::Rail { .. }, _, 0)]
        ));
        assert_eq!(read(&loaded), departures);
        let mut progressed = reloads(&loaded).unwrap();
        progressed.set_info_observation(true);
        advance(&mut progressed, &mut schedule, 2.0);
        assert!(read(&progressed).is_empty());
    }

    /// Fire takes the second call's station, and the scan drops its platform pose
    /// while the train is still running to its berth.
    fn burn_the_destination(sim: &mut Simulation, line: LineID, train: TrainID) -> StopID {
        use crate::souls::demolition::{ruin_site, SiteRemnantCause};

        let stop = sim.read::<Transit>().lines[line].stops[1];
        let station = sim.read::<RailTransit>().platforms[&stop].station;
        ruin_site(sim, station, SiteRemnantCause::Fire).unwrap();
        tick_while(sim, 400, |sim| sim.read::<RailRefresh>().dirty);
        assert!(!sim.read::<RailTransit>().poses.contains_key(&stop));
        let rail = sim.read::<RailTransit>();
        let run = &rail.runs[&train];
        assert!(run.next_call == 1 && run.close_at.is_none(), "the train reached the closed platform already");
        stop
    }

    #[test]
    fn p8_rail_save_while_an_occupied_train_nears_a_closed_platform_loads() {
        let (mut sim, _, train, rider) = occupied_train_under_way();
        let line = sim.read::<RailTransit>().runs[&train].line;
        burn_the_destination(&mut sim, line, train);
        // The live game wrote this state, so it has to load, and resume alike.
        let reloaded = reloads(&sim);
        assert!(reloaded.is_ok(), "{:?}", reloaded.err());
        assert_resumes_alike(&mut sim, 6_000, |sim| {
            sim.get(rider).is_some_and(|human| human.location != Location::RailTransit(train))
        });
    }

    #[test]
    fn p8_rail_rider_booked_to_alight_at_a_closed_station_plans_again() {
        use crate::souls::demolition::{ruin_site, SiteRemnantCause};

        let (mut sim, line) = passenger_rail_loop();
        let (stop, consist) = {
            let transit = sim.read::<Transit>();
            (transit.lines[line].stops[1], sim.read::<RailTransit>().lines[&line].consist.clone())
        };
        let platform = sim.read::<RailTransit>().platforms[&stop];
        let train = spawn_train(&mut sim, &consist, RailWagonKind::Passenger, platform.lane, platform.offset).unwrap();
        let now = elapsed_ticks(&sim.resources);
        sim.write::<Transit>().lines[line].target_vehicles = 1;
        sim.write::<RailTransit>().runs.insert(
            train,
            PassengerRailRun {
                line,
                next_call: 1,
                close_at: Some(Tick(now.0 + 100)),
                braking_at_berth: false,
                leg_started: now,
                call_sequence: 1,
                slot: Some(now.0),
            },
        );
        // Booked at the first call to get off here, at the closed station.
        let rider = seat_rider(&mut sim, line, train, 0, 1, 0);
        let station = sim.read::<RailTransit>().platforms[&stop].station;
        ruin_site(&mut sim, station, SiteRemnantCause::Fire).unwrap();
        tick_while(&mut sim, 600, |sim| {
            sim.get(rider).is_some_and(|human| human.location == Location::RailTransit(train))
        });
        assert_eq!(sim.get(rider).unwrap().location, Location::Outside);
        // The plan booked past the closed station does not hold: the trip is planned again.
        assert!(
            sim.read::<Transit>().trip_exclusions.contains_key(&rider),
            "the rider kept the itinerary booked at the closed station"
        );
    }

    #[test]
    fn p8_resume_a_dirty_save_keeps_only_the_poses_the_scan_still_has_to_check() {
        let (mut sim, line) = passenger_rail_loop();
        run_ticks(&mut sim, 3);
        let stops = sim.read::<Transit>().lines[line].stops.clone();
        let _budget = RefreshBudget::limit(PLATFORM_REFRESH_WORK);
        revalidate_rail(&sim.resources);
        // A pose a pending scan will replace may be stale, but never inconsistent.
        for tamper in [
            (|pose: &mut PlatformPose| pose.boarding.y += 5.0) as fn(&mut PlatformPose),
            |pose| pose.door.x += 3.0,
        ] {
            let pose = sim.read::<RailTransit>().poses[&stops[0]];
            tamper(sim.write::<RailTransit>().poses.get_mut(&stops[0]).unwrap());
            assert!(reloads(&sim).is_err(), "a pose with a moved connector point was accepted");
            sim.write::<RailTransit>().poses.insert(stops[0], pose);
        }
        // One platform is checked per tick. A pose the scan has already checked
        // must be the one the map gives, or the save is corrupt.
        tick_while(&mut sim, 20, |sim| sim.read::<RailRefresh>().scan.platform.is_none());
        let checked = sim.read::<RailRefresh>().scan.platform.unwrap();
        assert!(sim.read::<RailRefresh>().dirty && !sim.read::<RailRefresh>().scan.platforms_done);
        assert!(reloads(&sim).is_ok());
        let pose = sim.read::<RailTransit>().poses[&checked];
        sim.write::<RailTransit>().poses.get_mut(&checked).unwrap().door.x += 3.0;
        assert!(reloads(&sim).is_err(), "a pose the scan already checked was kept stale");
        sim.write::<RailTransit>().poses.insert(checked, pose);
        assert!(reloads(&sim).is_ok());
    }

    #[test]
    fn p8_rail_revalidation_discards_departure_frontiers_at_once() {
        use crate::map::TerraformKind;

        let (mut sim, line) = passenger_rail_loop();
        start_train(&mut sim, line);
        sim.write::<Transit>().lines[line].target_vehicles = 1;
        let _budget = RefreshBudget::limit(4);
        tick_while(&mut sim, 3_000, |sim| sim.read::<RailTransit>().searching_departures() == 0);
        let stop = sim.read::<Transit>().lines[line].stops[0];
        let door = sim.read::<RailTransit>().poses[&stop].door;
        // A terrain edit beside the platform, then a save before the next tick.
        sim.apply_commands([&WorldCommand::Terraform {
            kind: TerraformKind::Elevation,
            center: door.xy(),
            radius: 10.0,
            amount: 0.2,
            level: 0.0,
            slope: None,
        }]);
        assert_eq!(rejections(&sim), []);
        assert!(sim.read::<RailTransit>().topology_dirty);
        assert_eq!(
            sim.read::<RailTransit>().searching_departures(),
            0,
            "a frontier started on the old network was kept"
        );
        let reloaded = reloads(&sim);
        assert!(reloaded.is_ok(), "{:?}", reloaded.err());
    }

    #[test]
    fn p8_resume_saved_rail_frontier_interior_is_proved_against_the_map() {
        let (mut sim, line) = passenger_rail_loop();
        let _budget = RefreshBudget::limit(5);
        let now = elapsed_ticks(&sim.resources);
        sim.write::<RailTransit>().pending_lines.insert(line, ());
        sim.write::<Transit>().suspend(line, now);
        tick_while(&mut sim, 400, |sim| {
            !sim.read::<RailRefresh>()
                .build
                .as_ref()
                .is_some_and(|(_, build)| build.search.as_ref().is_some_and(|search| search.visited() >= 3))
        });
        assert!(reloads(&sim).is_ok());
        {
            let map = sim.map();
            let mut refresh = sim.write::<RailRefresh>();
            let search = refresh.build.as_mut().unwrap().1.search.as_mut().unwrap();
            assert!(search.reparent_illegally(&map));
        }
        // Endpoints, keys and parents all still check out; only a step no
        // expansion could have taken is wrong.
        assert!(reloads(&sim).is_err(), "a rebuild frontier with an impossible step was accepted");
    }

    #[test]
    fn p8_resume_saved_departure_frontier_interior_is_proved_against_the_map() {
        let (mut sim, line) = passenger_rail_loop();
        let train = start_train(&mut sim, line);
        sim.write::<Transit>().lines[line].target_vehicles = 1;
        let _budget = RefreshBudget::limit(4);
        let mut schedule = Simulation::schedule();
        let mut most = 0;
        for _ in 0..3_000 {
            sim.tick(&mut schedule, []);
            let visited = sim.read::<RailTransit>().departures.get(&train).map_or(0, |search| search.visited());
            most = most.max(visited);
            if visited >= 3 {
                break;
            }
        }
        assert!(most >= 3, "the departure frontier never grew past {most} steps");
        assert!(reloads(&sim).is_ok());
        {
            let map = sim.map();
            let mut rail = sim.write::<RailTransit>();
            assert!(rail.departures.get_mut(&train).unwrap().reparent_illegally(&map));
        }
        assert!(reloads(&sim).is_err(), "a departure frontier with an impossible step was accepted");
    }

    #[test]
    fn p8_rail_station_serving_a_train_cannot_be_demolished() {
        let (mut sim, line) = passenger_rail_loop();
        start_train(&mut sim, line);
        let station = first_station(&sim, line);
        let quote = crate::souls::demolition::demolition_quote(&sim, station).unwrap().quote;
        sim.apply_commands([&WorldCommand::MapStartDemolition { site: station, quote }]);
        assert_eq!(rejections(&sim), [Rejection::OccupiedTrack]);
        assert_eq!(sim.map().get(station).unwrap().kind, BuildingKind::TrainStation);
    }

    #[test]
    fn p8_rail_station_demolition_invalidates_its_platforms() {
        let (mut sim, line) = passenger_rail_loop();
        let station = first_station(&sim, line);
        let quote = crate::souls::demolition::demolition_quote(&sim, station).unwrap().quote;
        sim.apply_commands([&WorldCommand::MapStartDemolition { site: station, quote }]);
        assert_eq!(rejections(&sim), []);
        assert_eq!(sim.map().get(station).unwrap().kind, BuildingKind::SiteRemnant);
        // Without this the service keeps a platform whose station is gone.
        assert!(sim.read::<RailTransit>().topology_dirty);
        tick_while(&mut sim, 400, |sim| sim.read::<RailRefresh>().dirty);
        assert!(sim.read::<Transit>().lines[line].suspended);
    }

    #[test]
    fn p8_rail_water_edits_over_an_exit_are_rejected_and_far_ones_leave_service_alone() {
        use crate::map::{WaterBasin, WaterEdit};

        let (mut sim, line) = passenger_rail_loop();
        let train = start_train(&mut sim, line);
        let stop = sim.read::<Transit>().lines[line].stops[0];
        let pose = sim.read::<RailTransit>().poses[&stop];
        let transit = sim.read::<Transit>();
        sim.write::<RailTransit>().board(train, <HumanID as slotmapd::Key>::null());
        let rail = sim.read::<RailTransit>();
        let exits = rail.exit_areas(&transit).unwrap();
        assert_eq!(exits.len(), 1);
        let on_exit = (pose.door.xy() - Vec2::splat(1.0), pose.door.xy() + Vec2::splat(1.0));
        let far = (pose.door.xy() + Vec2::splat(500.0), pose.door.xy() + Vec2::splat(520.0));
        assert!(overlaps(exits[0].1, on_exit));
        assert!(!overlaps(exits[0].1, far));
        drop((rail, transit));

        // A lake far from every platform neither collides with an exit nor
        // makes the platforms recompute.
        let lake = WaterEdit::FillLake {
            basin: WaterBasin::new(&[
                geom::vec2(100.0, 100.0),
                geom::vec2(164.0, 100.0),
                geom::vec2(164.0, 164.0),
                geom::vec2(100.0, 164.0),
            ])
            .unwrap(),
            level_dm: 0,
            depth_m: 5.0,
        };
        sim.apply_commands([&WorldCommand::EditWater(lake)]);
        assert_eq!(rejections(&sim), []);
        assert!(!sim.read::<RailTransit>().topology_dirty);
    }

    #[test]
    fn p8_rail_water_guard_protects_the_exit_of_a_train_with_riders() {
        use crate::map::{WaterBasin, WaterEdit, WaterEditError};

        let (mut sim, line) = passenger_rail_loop();
        let train = start_train(&mut sim, line);
        let stop = sim.read::<Transit>().lines[line].stops[0];
        let pose = sim.read::<RailTransit>().poses[&stop];
        let station = first_station(&sim, line);
        let prepare = |sim: &Simulation, centre: Vec2| {
            let corner = |x: f32, y: f32| centre + geom::vec2(x, y);
            let edit = WaterEdit::FillLake {
                basin: WaterBasin::new(&[
                    corner(-10.0, -10.0),
                    corner(10.0, -10.0),
                    corner(10.0, 10.0),
                    corner(-10.0, 10.0),
                ])
                .unwrap(),
                level_dm: 0,
                depth_m: 5.0,
            };
            sim.map().environment().prepare_water_edit(&edit).unwrap()
        };
        let over_exit = prepare(&sim, pose.door.xy());
        let far = prepare(&sim, geom::vec2(130.0, 130.0));
        let guard = |sim: &Simulation, prepared| {
            let (rail, transit) = (sim.read::<RailTransit>(), sim.read::<Transit>());
            rail.guard_water(&transit, prepared, &mut 1_000_000)
        };

        // Nobody is aboard yet, so nothing needs protecting.
        assert_eq!(guard(&sim, &over_exit), Ok(()));
        sim.write::<RailTransit>().board(train, <HumanID as slotmapd::Key>::null());
        assert!(matches!(
            guard(&sim, &over_exit),
            Err(WaterEditError::TopologyConflict { object: ProjectKind::Building(site), .. }) if site == station
        ));
        assert_eq!(guard(&sim, &far), Ok(()));
        // The projected exit work is metered like the rest of the edit.
        let (rail, transit) = (sim.read::<RailTransit>(), sim.read::<Transit>());
        assert_eq!(rail.guard_water(&transit, &far, &mut 0), Err(WaterEditError::Limit));
        // Terrain edits over the exit are refused the same way.
        let around = |centre: Vec2| (centre - Vec2::splat(5.0), centre + Vec2::splat(5.0));
        assert_eq!(
            rail.guard_terrain(&transit, around(pose.door.xy())),
            Err(Rejection::OccupiedTrack)
        );
        assert_eq!(rail.guard_terrain(&transit, around(geom::vec2(130.0, 130.0))), Ok(()));
    }

    #[test]
    fn p8_rail_terraforming_beside_a_platform_recomputes_it() {
        use crate::map::TerraformKind;

        let (mut sim, line) = passenger_rail_loop();
        let stop = sim.read::<Transit>().lines[line].stops[0];
        let door = sim.read::<RailTransit>().poses[&stop].door;
        sim.apply_commands([&WorldCommand::Terraform {
            kind: TerraformKind::Elevation,
            center: door.xy(),
            radius: 20.0,
            amount: 3.0,
            level: 0.0,
            slope: None,
        }]);
        assert_eq!(rejections(&sim), []);
        assert!(sim.read::<RailTransit>().topology_dirty);
    }

    #[test]
    fn p8_rail_authoring_spends_the_batch_work_and_is_rejected_when_it_runs_out() {
        let (sim, line) = passenger_rail_loop();
        let (calls, consist) = {
            let transit = sim.read::<Transit>();
            let rail = sim.read::<RailTransit>();
            (transit.lines[line].stops.clone(), rail.lines[&line].consist.clone())
        };
        let (map, rail) = (sim.map(), sim.read::<RailTransit>());
        let mut tiny = 40;
        assert_eq!(
            validate_loop(&map, &rail.platforms, &calls, &consist, &mut tiny).err(),
            Some(Rejection::RoadWorkLimit)
        );
        assert_eq!(tiny, 0);
        let mut plenty = 1_000_000;
        let route = validate_loop(&map, &rail.platforms, &calls, &consist, &mut plenty).unwrap();
        assert!(!route.paths.is_empty());
        // Every platform, route step and expanded successor was paid for.
        assert!(1_000_000 - plenty >= calls.len() * PLATFORM_REFRESH_WORK + route.paths.len());
    }

    #[test]
    fn p8_rail_departure_search_is_metered_saved_and_resumes_alike() {
        let (mut sim, line) = passenger_rail_loop();
        let train = start_train(&mut sim, line);
        // The first call is a hard-closed dwell: nothing else may start a train.
        sim.write::<Transit>().lines[line].target_vehicles = 1;
        let _budget = RefreshBudget::limit(4);
        // Wait for a departure whose route search cannot finish in one tick.
        tick_while(&mut sim, 3_000, |sim| sim.read::<RailTransit>().searching_departures() == 0);
        assert_eq!(sim.read::<RailTransit>().runs[&train].next_call, 0);
        assert_resumes_alike(&mut sim, 600, |sim| {
            sim.read::<RailTransit>().runs.get(&train).is_none_or(|run| run.next_call == 1)
        });
    }

    #[test]
    fn p8_resume_saved_rail_work_is_proved_against_its_line() {
        let (mut sim, line) = passenger_rail_loop();
        let _budget = RefreshBudget::limit(6);
        let now = elapsed_ticks(&sim.resources);
        sim.write::<RailTransit>().pending_lines.insert(line, ());
        sim.write::<Transit>().suspend(line, now);
        tick_while(&mut sim, 60, |sim| !sim.read::<RailRefresh>().work_in_progress().1);
        assert!(reloads(&sim).is_ok());
        let mut tamper = |change: &dyn Fn(&mut LoopRefresh)| {
            let mut refresh = sim.write::<RailRefresh>();
            change(&mut refresh.build.as_mut().unwrap().1);
        };
        // Progress through a leg's steps needs a leg.
        tamper(&|build| {
            build.leg = None;
            build.stamp_index = 3;
        });
        assert!(reloads(&sim).is_err(), "a step cursor without a leg was accepted");
        tamper(&|build| build.stamp_index = 0);
        // A train that does not exist cannot be recovering.
        tamper(&|build| build.recovering = Some(<TrainID as slotmapd::Key>::null()));
        assert!(reloads(&sim).is_err(), "an unknown recovering train was accepted");
    }

    /// A snapshot as the stock v0.14.0 build, which had no passenger resources, wrote it.
    fn stock_pre_passenger_snapshot(keep_passenger_state: bool) -> crate::SimulationDeser {
        let ctx = crate::tests::TestCtx::new_fast();
        let bytes = Bincode::encode(&ctx.g).unwrap();
        let mut older: crate::SimulationDeser = Bincode::decode(&bytes).unwrap();
        older.res.remove("passenger_tram").unwrap();
        // INT-C1: the new service resources postdate v0.14.0 — the stock build
        // could not have written them, and the legacy schema refuses them.
        for name in crate::NEW_SERVICE_RESOURCES {
            older.res.remove(name);
        }
        if !keep_passenger_state {
            for name in ["passenger_rail", "passenger_journey_stats", "passenger_rail_refresh"] {
                older.res.remove(name).unwrap();
            }
        }
        for name in crate::HOUSEHOLD_RESOURCES {
            older.res.remove(name).unwrap();
        }
        older._header.version = crate::PRE_PASSENGER_VERSION.to_owned();
        older.res.insert(
            "prototype_registry".to_owned(),
            Bincode::encode(&crate::STOCK_PRE_PASSENGER_REGISTRY).unwrap(),
        );
        let mut replay = crate::Replay::default();
        replay.version = format!("{}+commands.7", crate::PRE_PASSENGER_VERSION);
        older
            .res
            .insert("replay".to_owned(), common::saveload::JSON::encode(&replay).unwrap());
        older
    }

    #[test]
    fn p8_w2_pre_passenger_snapshot_loads_with_empty_passenger_state() {
        let migrated = stock_pre_passenger_snapshot(false).into_sim().unwrap();
        assert!(migrated.read::<RailTransit>().lines.is_empty());
        assert!(migrated.read::<crate::map_dynamic::transit::JourneyStats>().pending_with_work() == 0);
        assert_eq!(migrated.read::<RailRefresh>().work_in_progress(), (false, false));
        assert!(migrated.read::<crate::Replay>().migrated_city());
    }

    #[test]
    fn p8_pre_passenger_snapshot_rejects_passenger_resources() {
        // The stock registry never came with passenger state.
        assert!(matches!(
            stock_pre_passenger_snapshot(true).into_sim().err(),
            Some(crate::SaveLoadError::Corrupt { reason, .. })
                if reason.contains("resource passenger_journey_stats")
                    || reason.contains("resource passenger_rail")
        ));
    }

    #[test]
    fn p8_pre_passenger_registry_is_the_stock_v0140_registry() {
        crate::tests::init_test_simulation();
        assert_eq!(
            prototypes::prototypes().pre_passenger_fingerprint(),
            crate::STOCK_PRE_PASSENGER_REGISTRY
        );
    }

    #[test]
    fn p8_snapshot_identity_separates_the_passenger_build_from_stock_v0140() {
        let ctx = crate::tests::TestCtx::new_fast();
        let mut dev_build: crate::SimulationDeser = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        assert_ne!(dev_build._header.version, crate::PRE_PASSENGER_VERSION);
        // The passenger build's registry under the stock label is an unreleased dev save.
        dev_build._header.version = crate::PRE_PASSENGER_VERSION.to_owned();
        assert!(matches!(
            dev_build.into_sim().err(),
            Some(crate::SaveLoadError::PrototypeRegistry)
        ));
    }

    #[test]
    fn p8_w2_snapshot_rejects_rail_refresh_work_beyond_its_line() {
        let (sim, line) = passenger_rail_loop();
        let reload = |sim: &Simulation| Bincode::decode::<Simulation>(&Bincode::encode(sim).unwrap());
        {
            let mut refresh = sim.write::<RailRefresh>();
            refresh.dirty = true;
            refresh.scan.scanning = Some(line);
        }
        assert!(reload(&sim).is_ok());
        sim.write::<RailRefresh>().scan.traversal = usize::MAX;
        let error = reload(&sim).err().expect("scan position past the line was accepted");
        assert!(error.to_string().contains("rail refresh work"), "{error}");
    }

    #[test]
    fn p8_w2_forecast_requires_full_boarding_window_on_return() {
        let _ctx = crate::tests::TestCtx::new_fast();
        let schedule = RailSchedule {
            max_late_ticks: 10,
            ..RailSchedule::default()
        };
        let mut line = new_line(
            schedule,
            1,
            vec![RollingStockID::new("passenger-emu-front")],
            RailLoop {
                times: vec![200, 200],
                paths: Vec::new(),
            },
            Tick(0),
        );
        line.next_slot = 1_000;
        let run = PassengerRailRun {
            line: LineID::default(),
            next_call: 0,
            close_at: Some(Tick(950)),
            braking_at_berth: false,
            leg_started: Tick(650),
            call_sequence: 2,
            slot: None,
        };

        // There are only 20 ticks before the deadline, so the doors must open
        // for the next slot instead of offering a partial 100-tick dwell.
        assert_eq!(
            run.forecast(&line, Tick(990)).dwell_until,
            Some(Tick(2_000))
        );
    }

    #[test]
    fn p8_w2_rejects_invalid_saved_upkeep_accumulator() {
        let ctx = crate::tests::TestCtx::new_fast();
        ctx.g.write::<RailTransit>().upkeep_pending = i128::MAX;
        let bytes = ctx
            .g
            .encode_slot(crate::SnapshotRevision::new(1))
            .unwrap()
            .into_snapshot_bytes();
        assert!(Simulation::load_compressed_snapshot(&bytes, 32 * 1024 * 1024).is_err());
    }

    #[test]
    fn p8_w2_rejects_empty_saved_pattern() {
        let ctx = crate::tests::TestCtx::new_fast();
        let sim = &ctx.g;
        let line = super::super::insert_line(&mut sim.write::<Transit>(), Vec::new(), 1);
        let consist = vec![RollingStockID::new("passenger-emu-front")];
        let (capacity, _, _) = fleet_spec(&consist).unwrap();
        sim.write::<RailTransit>().lines.insert(
            line,
            new_line(RailSchedule::default(), capacity, consist, RailLoop { times: Vec::new(), paths: Vec::new() }, Tick(0)),
        );
        let bytes = sim
            .encode_slot(crate::SnapshotRevision::new(1))
            .unwrap()
            .into_snapshot_bytes();
        assert!(Simulation::load_compressed_snapshot(&bytes, 32 * 1024 * 1024).is_err());
    }
}
