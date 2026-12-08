use std::collections::BTreeMap;
use std::fs;
use std::io::ErrorKind;
use std::sync::atomic::{AtomicUsize, Ordering};

use geom::vec2;
use prototypes::{Money, Tick, TICKS_PER_HOUR};
use simulation::economy::{
    Budget, BudgetCategory, DailyEconomyMetrics, TransitStats, TripPurpose, TripStats,
    TICKS_PER_BUDGET_DAY,
};
use simulation::map::{BuildingID, LaneKind};
use simulation::map_dynamic::transit::GIVE_UP_TICKS;
use simulation::map_dynamic::{Destination, LineID, RoutingStep, Transit};
use simulation::souls::desire::WorkKind;
use simulation::transportation::Location;
use simulation::world_command::{CommandOutcomes, WorldCommand};
use simulation::{HumanID, Simulation, SimulationOptions};

use super::modeshare::{self, PairedTape};
use crate::{Scenario, ScenarioCtx};

pub const SCENARIO: (Scenario, SimulationOptions) = (
    Scenario {
        name: "transit_basic",
        run,
    },
    super::growth_basic::SCENARIO.1,
);

// Commute durations are agent movement: cap at 12 real minutes.
const COMMUTE_TIMEOUT: u64 = 12 * 60 * prototypes::TICKS_PER_REALTIME_SECOND;
const FLEET_SIZE: u8 = 3;
// Changes in jobs and fire losses can shift which departures have a match.
const MAX_ALL_ATTEMPT_COMMUTE_RATIO: f64 = 1.05;
// Residents' car trips are about 390 a day. Walkers, not drivers, are the ones who take the bus:
// a ride must beat the walk to the car, the drive and the parking time, and on trips under
// 500 m one average wait already costs more than that. The car trips of the two branches
// therefore agree up to sampling noise (+3 and 0 trips on two days), and the line is judged by
// not adding cars. Two days together decide, so a single day cannot land on the noise.
const CAR_TRIP_DAYS: u64 = 2;
/// Car trips are counted events, so two branches of the same demand differ by about the square
/// root of the count, and the difference of two independent counts by a further 1.4: twice the
/// root of the control's trips is about 1.4 standard deviations of that difference. It scales
/// with the scenario. The branches share their history up to the fork and differ far less than
/// that (+3 and 0 trips against an allowance of about 56), so the gate catches a line that adds
/// about 7 % cars, not one that removes none. MS-PLAN should replace it with a gate on the
/// trips that cross the line's catchment, where the effect is not diluted by the rest.
const CAR_TRIP_NOISE_SIGMAS: u64 = 2;
/// Residents' trips by all modes must stay this close to the control's: the
/// comparison is between branches with the same passenger demand.
const PASSENGER_DEMAND_TOLERANCE_PERCENT: u64 = 3;

fn run(ctx: &mut ScenarioCtx) -> Result<(), String> {
    compare_branches(ctx).map(|_| ())
}

fn compare_branches(ctx: &mut ScenarioCtx) -> Result<Simulation, String> {
    // The report window opens on the empty city, so it covers the growth run: the baseline
    // before any line exists.
    let growth_window = modeshare::Window::begin(&ctx.sim);
    (super::growth_basic::SCENARIO.0.run)(ctx)?;
    modeshare::emit(&growth_window.finish(&ctx.sim, "transit_basic", None, false))?;
    let start_tick = ctx.sim.get_tick();
    let start = elapsed_tick(&mut ctx.sim);
    let from_day = start / TICKS_PER_BUDGET_DAY;
    let mut branches = fork(&ctx.sim, 2)?;
    ctx.sim = branches.pop().unwrap();
    let mut with_line = Commutes::new(&ctx.sim);
    let mut without_line = with_line.clone();
    let line = install_loop(&mut ctx.sim)?;

    let mut control = ScenarioCtx::new(SCENARIO.1);
    control.sim = branches.pop().unwrap();
    // G-MS4: the same catchment, the line's stops, on both branches. The control has no stops.
    let stops = modeshare::line_stops(&ctx.sim);
    modeshare::install_catchment(&ctx.sim, &stops);
    modeshare::install_catchment(&control.sim, &stops);
    let mut tape = PairedTape::begin(&ctx.sim, &control.sim);
    let control_start = totals(&control.sim, from_day);
    for now in start + 1..=start + TICKS_PER_BUDGET_DAY {
        control.run_ticks(1);
        without_line.observe(&control.sim, now, true);
    }
    let control_totals = totals(&control.sim, from_day).since(control_start);
    let control_sample = control.sample("without_transit");
    ctx.samples.push(control_sample);
    without_line.finish(&mut control, start + TICKS_PER_BUDGET_DAY);

    let transit_start = totals(&ctx.sim, from_day);
    let mut resume = None;
    let mut running_buses = 0;
    let mut bus_ticks = 0;
    let mut settled_bus_ticks = 0;
    for day_tick in 1..=TICKS_PER_BUDGET_DAY {
        ctx.run_ticks(1);
        let now = start + day_tick;
        with_line.observe(&ctx.sim, now, true);
        let buses = ctx.sim.read::<Transit>().runs.len();
        running_buses = running_buses.max(buses);
        bus_ticks += buses as u64;
        if now % TICKS_PER_HOUR == 0 {
            settled_bus_ticks = bus_ticks;
        }
        if resume.is_none()
            && day_tick < TICKS_PER_BUDGET_DAY
            && occupied_and_waiting(&ctx.sim, line)
        {
            resume = Some((day_tick, fork(&ctx.sim, 1)?.pop().unwrap()));
        }
    }
    let transit = totals(&ctx.sim, from_day).since(transit_start);
    tape.close_day(&ctx.sim, &control.sim);
    let (boards, max_wait) = {
        let stats = ctx.sim.read::<TransitStats>();
        (
            stats.boardings.get(&line).copied().unwrap_or_default(),
            stats.max_wait_ticks,
        )
    };
    let day_end_hashes = ctx.sim.hashes();
    // A suspension that recovers within the day is fine; one still standing is not.
    let (suspended_at_end, suspensions) = {
        let transit = ctx.sim.read::<Transit>();
        (
            transit.lines[line].suspended,
            transit.suspensions_since(0).count(),
        )
    };
    ctx.sample("with_transit");
    let transit_sample = ctx.samples.len() - 1;
    with_line.finish(ctx, start + TICKS_PER_BUDGET_DAY);
    let comparison = without_line.compare(&with_line)?;
    let [commute_a, commute_b] = comparison.means;
    let [matched_a, matched_b] = comparison.matched_means;
    let [missing_a, missing_b] = comparison.missing;
    let [pending_a, pending_b] = comparison.pending;
    let [expired_a, expired_b] = comparison.expired;
    let matched = comparison.matched;
    let wait_attempts = boards + transit.give_ups;
    let expected_upkeep = -i128::from(settled_bus_ticks) * i128::from(Money::new_bucks(25).inner())
        / i128::from(TICKS_PER_BUDGET_DAY);
    let summary = format!(
        "bus trips={} car trips={}/{} carless commute={commute_b:.1}/{commute_a:.1} ticks (matched={matched}, matched means={matched_b:.1}/{matched_a:.1}, missing={missing_b}/{missing_a}, pending={pending_b}/{pending_a}, expired={expired_b}/{expired_a}) boardings={boards} max wait={max_wait} give-ups={}/{wait_attempts} upkeep={}/{} (inner units) suspensions={suspensions} suspended at day end={suspended_at_end}",
        transit.bus, transit.car, control_totals.car, transit.give_ups, transit.upkeep, expected_upkeep,
    );
    if running_buses != usize::from(FLEET_SIZE)
        || suspended_at_end
        || transit.bus < 50
        || commute_b > commute_a * MAX_ALL_ATTEMPT_COMMUTE_RATIO
        || matched_b >= matched_a
        || boards == 0
        || boards < transit.bus
        || max_wait == 0
        || max_wait >= GIVE_UP_TICKS
        || transit.give_ups * 20 > wait_attempts
        || transit.upkeep >= 0
        || transit.upkeep != expected_upkeep
    {
        return Err(format!(
            "transit gate failed with {running_buses} buses ({summary})"
        ));
    }
    let (resume_tick, saved) = resume.ok_or("no checkpoint had both riders and a stop queue")?;
    let mut resumed = ScenarioCtx::new(SCENARIO.1);
    resumed.sim = saved;
    resumed.run_ticks(TICKS_PER_BUDGET_DAY - resume_tick);
    if resumed.sim.hashes() != day_end_hashes {
        return Err(format!(
            "transit continuation diverged after tick {}",
            start_tick + resume_tick
        ));
    }
    println!(
        "transit_basic: {summary} resumed from tick {}",
        start_tick + resume_tick
    );
    // Both branches go on from where the day ended.
    let mut days = vec![(transit, control_totals)];
    for _ in 1..CAR_TRIP_DAYS {
        let before = (totals(&ctx.sim, from_day), totals(&control.sim, from_day));
        ctx.run_ticks(TICKS_PER_BUDGET_DAY);
        control.run_ticks(TICKS_PER_BUDGET_DAY);
        days.push((
            totals(&ctx.sim, from_day).since(before.0),
            totals(&control.sim, from_day).since(before.1),
        ));
        tape.close_day(&ctx.sim, &control.sim);
    }
    let trips: Vec<_> = days
        .iter()
        .map(|(with, without)| (with.trips(), without.trips()))
        .collect();
    println!("transit_basic: car trips and passenger trips per day with/without the line {trips:?}");
    judge_car_trips(&trips)?;
    // G-MS4 sits beside MS-E's judge, report-only until part C arms it.
    let catchment = tape.pooled();
    let verdict = modeshare::judge_catchment(catchment, false, false);
    println!(
        "transit_basic: catchment trips per tape day {:?}; {}",
        tape.days.iter().map(|day| day.n).collect::<Vec<_>>(),
        verdict.text()
    );
    for report in tape.reports(&ctx.sim, &control.sim, "transit_basic") {
        modeshare::emit(&report)?;
    }
    ctx.samples[transit_sample].extra.extend([
        ("bus_trips".into(), transit.bus as f64),
        ("car_trips".into(), transit.car as f64),
        (
            "car_trips_without_transit".into(),
            control_totals.car as f64,
        ),
        (
            "pooled_car_trips".into(),
            days.iter().map(|(with, _)| with.car).sum::<u64>() as f64,
        ),
        (
            "pooled_car_trips_without_transit".into(),
            days.iter().map(|(_, without)| without.car).sum::<u64>() as f64,
        ),
        ("truck_trips".into(), transit.trucks as f64),
        (
            "truck_trips_without_transit".into(),
            control_totals.trucks as f64,
        ),
        ("matched_carless_commutes".into(), matched as f64),
        ("mean_matched_carless_commute_ticks".into(), matched_b),
        (
            "mean_matched_carless_commute_ticks_without_transit".into(),
            matched_a,
        ),
        ("missing_carless_commutes".into(), missing_b as f64),
        (
            "missing_carless_commutes_without_transit".into(),
            missing_a as f64,
        ),
        ("pending_carless_commutes".into(), pending_b as f64),
        (
            "pending_carless_commutes_without_transit".into(),
            pending_a as f64,
        ),
        ("expired_carless_commutes".into(), expired_b as f64),
        (
            "expired_carless_commutes_without_transit".into(),
            expired_a as f64,
        ),
        ("mean_carless_commute_ticks".into(), commute_b),
        (
            "mean_carless_commute_ticks_without_transit".into(),
            commute_a,
        ),
        ("max_wait_ticks".into(), max_wait as f64),
        ("boardings".into(), boards as f64),
        ("transit_upkeep".into(), transit.upkeep as f64),
        ("give_ups".into(), transit.give_ups as f64),
        ("line_suspensions".into(), suspensions as f64),
        ("wait_attempts".into(), wait_attempts as f64),
        ("catchment_trips".into(), catchment.n as f64),
        (
            "catchment_trips_per_day".into(),
            catchment.n as f64 / tape.days.len().max(1) as f64,
        ),
        ("catchment_owner_car_trips".into(), catchment.owner_car as f64),
        (
            "catchment_owner_car_trips_without_transit".into(),
            catchment.control_owner_car as f64,
        ),
        ("catchment_carless_trips".into(), catchment.carless_total as f64),
        (
            "catchment_carless_transit_trips".into(),
            catchment.carless_transit as f64,
        ),
    ]);
    Ok(control.sim)
}

/// Residents' completed trips on one day of one branch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Trips {
    /// By car, trucks left out.
    car: u64,
    /// By every mode.
    passengers: u64,
}

/// The line must not put cars on the road: over the days together, its residents make no more
/// car trips than the control's car share of the same passenger demand gives, plus
/// [`CAR_TRIP_NOISE_SIGMAS`] standard deviations of the count, for passenger demand within
/// [`PASSENGER_DEMAND_TOLERANCE_PERCENT`] of the control's.
fn judge_car_trips(days: &[(Trips, Trips)]) -> Result<(), String> {
    let pooled = |pick: fn(&Trips) -> u64| -> (u64, u64) {
        days.iter().fold((0, 0), |(with, without), (a, b)| {
            (with + pick(a), without + pick(b))
        })
    };
    let ((car, control_car), (passengers, control_passengers)) =
        (pooled(|trips| trips.car), pooled(|trips| trips.passengers));
    if control_passengers == 0 {
        return Err(format!(
            "the control branch made no trips, so there is no demand to compare (days: {days:?})"
        ));
    }
    let tolerance = PASSENGER_DEMAND_TOLERANCE_PERCENT;
    if passengers * 100 < control_passengers * (100 - tolerance)
        || passengers * 100 > control_passengers * (100 + tolerance)
    {
        return Err(format!(
            "the branches did not see the same passenger demand: {passengers} trips with the line, {control_passengers} without (days: {days:?})"
        ));
    }
    let noise = CAR_TRIP_NOISE_SIGMAS as f64 * (control_car as f64).sqrt();
    let allowed = control_car as f64 * passengers as f64 / control_passengers as f64 + noise;
    if car as f64 > allowed {
        return Err(format!(
            "the line added car trips over {} days: {car} with, {control_car} without, at most {allowed:.0} allowed for {passengers}/{control_passengers} trips (days: {days:?})",
            days.len()
        ));
    }
    Ok(())
}

fn elapsed_tick(sim: &mut Simulation) -> u64 {
    let (_, resources) = sim.unrestricted_world_res().unwrap();
    simulation::map_dynamic::transit::elapsed_ticks(resources).0
}

fn install_loop(sim: &mut Simulation) -> Result<LineID, String> {
    // Cross the west residential blocks and the occupied jobs along rows 2 and 3.
    let legs = [
        ((0, 2), (1, 2)),
        ((2, 2), (3, 2)),
        ((4, 2), (4, 3)),
        ((4, 3), (3, 3)),
        ((3, 3), (2, 3)),
        ((1, 3), (0, 3)),
    ];
    let commands = {
        let map = sim.map();
        let junction = |(x, y): (u32, u32)| {
            let point = vec2(704.0 + 100.0 * x as f32, 704.0 + 100.0 * y as f32);
            map.intersections()
                .values()
                .find(|inter| inter.pos.xy().is_close(point, 1.0))
                .map(|inter| inter.id)
        };
        legs.into_iter()
            .map(|(src, dst)| {
                let lane = junction(src).zip(junction(dst)).and_then(|(src, dst)| {
                    let road = map
                        .find_road(src, dst)
                        .or_else(|| map.find_road(dst, src))?;
                    map.roads()[road].lanes_iter().find_map(|(id, kind)| {
                        let lane = &map.lanes()[id];
                        (kind == LaneKind::Driving && lane.src == src && lane.dst == dst)
                            .then_some(lane)
                    })
                });
                let lane =
                    lane.ok_or_else(|| format!("missing directed stop lane {src:?} to {dst:?}"))?;
                let (pos, dir) = lane.points.point_dir_along(lane.points.length() / 2.0);
                Ok(WorldCommand::TransitAddStop { pos, dir: dir.xy() })
            })
            .collect::<Result<Vec<_>, String>>()?
    };

    let mut stops = Vec::with_capacity(commands.len());
    for command in commands {
        sim.apply_commands([&command]);
        check_commands(sim)?;
        let stop = sim
            .read::<Transit>()
            .stops
            .keys()
            .find(|id| !stops.contains(id))
            .ok_or("accepted stop command did not create a stop")?;
        stops.push(stop);
    }
    sim.apply_commands([&WorldCommand::TransitCreateLine { stops }]);
    check_commands(sim)?;
    let line = sim
        .read::<Transit>()
        .lines
        .keys()
        .next()
        .ok_or("line was not created")?;
    sim.apply_commands([
        &WorldCommand::TransitSetVehicles {
            line,
            n: FLEET_SIZE,
        },
        &WorldCommand::TransitSetFare {
            line,
            fare: Money::ZERO,
        },
    ]);
    check_commands(sim)?;
    Ok(line)
}

fn check_commands(sim: &Simulation) -> Result<(), String> {
    let outcomes = sim.read::<CommandOutcomes>();
    if outcomes.last.is_empty() {
        Ok(())
    } else {
        Err(format!("transit command rejected: {:?}", outcomes.last))
    }
}

fn occupied_and_waiting(sim: &Simulation, line: LineID) -> bool {
    let mut occupied = false;
    let mut waiting = false;
    for human in sim.world().humans.values() {
        occupied |= matches!(human.location, Location::Transit(_));
        waiting |= matches!(human.router.cur_step(), Some(RoutingStep::WaitAtStop { line: id, .. }) if *id == line);
        if occupied && waiting {
            return true;
        }
    }
    false
}

pub(super) fn fork(sim: &Simulation, count: usize) -> Result<Vec<Simulation>, String> {
    static NEXT: AtomicUsize = AtomicUsize::new(0);
    let root = simulation::save_dir();
    fs::create_dir_all(root).map_err(|err| err.to_string())?;
    let (directory, path) = loop {
        let run = NEXT.fetch_add(1, Ordering::Relaxed);
        let directory = format!("transit-basic-{}-{run}", std::process::id());
        let path = root.join(&directory);
        match fs::create_dir(&path) {
            Ok(()) => break (directory, path),
            Err(err) if err.kind() == ErrorKind::AlreadyExists => continue,
            Err(err) => return Err(err.to_string()),
        }
    };
    let name = format!("{directory}/snapshot");
    sim.save_to_disk(&name);
    let loaded = (0..count)
        .map(|_| Simulation::load_from_disk(&name))
        .collect::<Result<Vec<_>, _>>();
    fs::remove_dir_all(path).map_err(|err| err.to_string())?;
    let loaded = loaded.map_err(|err| err.to_string())?;
    let hashes = sim.hashes();
    if loaded.iter().any(|branch| branch.hashes() != hashes) {
        return Err(format!(
            "transit snapshot changed at tick {}",
            sim.get_tick()
        ));
    }
    Ok(loaded)
}

#[derive(Clone, Copy)]
struct Totals {
    /// Completed car trips of residents. Trucks on freight runs drive through
    /// the same router and are counted apart: freight and employment differ
    /// between the branches, and the line is only about passengers.
    car: u64,
    trucks: u64,
    /// Completed trips of residents by every mode.
    passenger_trips: u64,
    bus: u64,
    give_ups: u64,
    upkeep: i128,
}

/// Completed truck trips of freight drivers on `from_day` or later. Older
/// days are dropped from the metrics as time passes, so a total over all kept
/// days would shrink between two readings.
fn freight_trips(sim: &Simulation, from_day: u64) -> u64 {
    sim.read::<DailyEconomyMetrics>()
        .days
        .range(from_day..)
        .flat_map(|(_, day)| {
            [TripPurpose::FreightOutbound, TripPurpose::FreightReturn]
                .into_iter()
                .filter_map(|purpose| day.trips_by_purpose.get(&purpose))
        })
        .map(|stats| stats.completed)
        .sum()
}

/// Readings since `from_day`: the day the branches forked, whose earlier trips
/// are the same in both.
fn totals(sim: &Simulation, from_day: u64) -> Totals {
    let stats = sim.read::<TripStats>();
    let trucks = freight_trips(sim, from_day);
    let car = stats.car.completed.saturating_sub(trucks);
    Totals {
        car,
        trucks,
        passenger_trips: car + stats.walk.completed + stats.transit.completed,
        bus: stats.transit.completed,
        give_ups: stats.give_ups,
        upkeep: sim.read::<Budget>().total(BudgetCategory::TransitUpkeep),
    }
}

impl Totals {
    fn trips(self) -> Trips {
        Trips {
            car: self.car,
            passengers: self.passenger_trips,
        }
    }

    fn since(self, before: Self) -> Self {
        Self {
            car: self.car - before.car,
            trucks: self.trucks - before.trucks,
            passenger_trips: self.passenger_trips - before.passenger_trips,
            bus: self.bus - before.bus,
            give_ups: self.give_ups - before.give_ups,
            upkeep: self.upkeep - before.upkeep,
        }
    }
}

#[derive(Clone)]
struct Commute {
    home: BuildingID,
    job: BuildingID,
    was_home: bool,
    attempts: Vec<Attempt>,
}

#[derive(Clone, Copy)]
enum Attempt {
    Pending(Tick),
    Completed(u64),
    Expired,
}

#[derive(Default)]
struct CommuteComparison {
    means: [f64; 2],
    matched_means: [f64; 2],
    missing: [u64; 2],
    pending: [u64; 2],
    expired: [u64; 2],
    matched: u64,
}

#[derive(Clone)]
struct Commutes(BTreeMap<HumanID, Commute>);

impl Commutes {
    fn new(sim: &Simulation) -> Self {
        Self(
            sim.world()
                .humans
                .iter()
                .filter_map(|(id, human)| {
                    let work = human.work.as_ref()?;
                    (human.router.personal_car.is_none() && matches!(work.kind, WorkKind::Worker))
                        .then(|| {
                            let home = human.home.house;
                            (
                                id,
                                Commute {
                                    home,
                                    job: work.workplace,
                                    was_home: human.location == Location::Building(home),
                                    attempts: Vec::new(),
                                },
                            )
                        })
                })
                .collect(),
        )
    }

    /// Follows open attempts and, while `departures` is set, records new ones.
    fn observe(&mut self, sim: &Simulation, now: u64, departures: bool) {
        for (&id, commute) in &mut self.0 {
            let human = sim.get(id);
            if let Some((attempt, start)) =
                commute
                    .attempts
                    .last_mut()
                    .and_then(|attempt| match *attempt {
                        Attempt::Pending(start) => Some((attempt, start)),
                        _ => None,
                    })
            {
                let duration = now - start.0;
                if human.is_some_and(|human| human.location == Location::Building(commute.job)) {
                    *attempt = Attempt::Completed(duration.min(COMMUTE_TIMEOUT));
                } else if duration >= COMMUTE_TIMEOUT
                    || !human.is_some_and(|human| human.router.trip_start == Some(start))
                {
                    *attempt = Attempt::Expired;
                }
            }
            let dest = Some(Destination::Building(commute.job));
            if let Some(human) = human {
                if departures
                    && commute.was_home
                    && human.router.target_dest == dest
                    && human.router.trip_start == Some(Tick(now))
                {
                    commute.attempts.push(Attempt::Pending(Tick(now)));
                }
                commute.was_home = human.location == Location::Building(commute.home);
            }
        }
    }

    fn pending(&self) -> bool {
        self.0
            .values()
            .any(|commute| matches!(commute.attempts.last(), Some(Attempt::Pending(_))))
    }

    /// Runs past the end of the day until every attempt has finished or timed out. The
    /// morning shift starts in the last game hours of the day, about 8 real minutes at the
    /// 3x clock, so stopping at the day's end would score late departures as timeouts.
    fn finish(&mut self, branch: &mut ScenarioCtx, end: u64) {
        for now in end + 1..=end + COMMUTE_TIMEOUT {
            if !self.pending() {
                break;
            }
            branch.run_ticks(1);
            self.observe(&branch.sim, now, false);
        }
    }

    fn compare(&self, other: &Self) -> Result<CommuteComparison, String> {
        let mut comparison = CommuteComparison::default();
        let mut durations = [0, 0];
        let mut matched_durations = [0, 0];
        let mut count = 0;
        for (id, commute) in &self.0 {
            let branches = [&commute.attempts, &other.0[id].attempts];
            // Keep attempt indices aligned even when one branch has no departure.
            for index in 0..branches[0].len().max(branches[1].len()) {
                let pair = branches.map(|attempts| attempts.get(index));
                count += 1;
                let matched = pair.iter().all(Option::is_some);
                comparison.matched += u64::from(matched);
                for (branch, attempt) in pair.into_iter().enumerate() {
                    let duration = match attempt {
                        Some(Attempt::Completed(duration)) => *duration,
                        Some(Attempt::Expired) => {
                            comparison.expired[branch] += 1;
                            COMMUTE_TIMEOUT
                        }
                        Some(Attempt::Pending(_)) => {
                            comparison.pending[branch] += 1;
                            COMMUTE_TIMEOUT
                        }
                        None => {
                            comparison.missing[branch] += 1;
                            COMMUTE_TIMEOUT
                        }
                    };
                    durations[branch] += duration;
                    if matched {
                        matched_durations[branch] += duration;
                    }
                }
            }
        }
        if comparison.matched == 0 {
            return Err(format!(
                "no matched carless home-to-work commute attempts (missing {:?}, pending {:?})",
                comparison.missing, comparison.pending
            ));
        }
        comparison.means = durations.map(|ticks| ticks as f64 / count as f64);
        comparison.matched_means =
            matched_durations.map(|ticks| ticks as f64 / comparison.matched as f64);
        Ok(comparison)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Feeds the observers of two empty cities the arrivals of a tape day and reads them back
    /// through the paired tape: only trips that cross the stops of the line, at least two
    /// crossovers long, count, and they count by what the traveller's car allowed.
    #[test]
    fn transit_basic_catchment_gate_classifies_trips() {
        use simulation::economy::TripMode;
        use simulation::map_dynamic::mode_choice::{Arrival, Holding, TripObserver};

        let stops = [vec2(0.0, 0.0), vec2(1_000.0, 0.0)];
        let with = ScenarioCtx::new(SCENARIO.1);
        let control = ScenarioCtx::new(SCENARIO.1);
        modeshare::install_catchment(&with.sim, &stops);
        modeshare::install_catchment(&control.sim, &stops);
        let mut tape = PairedTape::begin(&with.sim, &control.sim);

        let trip = |sim: &Simulation, mode, holding, from: f32, to: f32, n| {
            for _ in 0..n {
                sim.write::<TripObserver>().observe_arrival(Arrival {
                    human: HumanID::default(),
                    mode,
                    purpose: TripPurpose::Work,
                    origin: Some(vec2(from, 0.0)),
                    dest: Some(vec2(to, 0.0)),
                    walk_speed: 1.2,
                    holding,
                });
            }
        };
        // Day 1. Across the line (100 m from one stop to 100 m from the other): counted.
        trip(&with.sim, TripMode::Car, Holding::Owner, 100.0, 900.0, 3);
        trip(
            &with.sim,
            TripMode::Transit,
            Holding::Carless,
            100.0,
            900.0,
            2,
        );
        trip(&with.sim, TripMode::Walk, Holding::Carless, 900.0, 100.0, 1);
        trip(
            &with.sim,
            TripMode::Walk,
            Holding::OwnerWalkOnly,
            100.0,
            900.0,
            1,
        );
        // A truck driver (no personal car) crossing the line's catchment is freight, not a
        // passenger.
        with.sim.write::<TripObserver>().observe_arrival(Arrival {
            human: HumanID::default(),
            mode: TripMode::Car,
            purpose: TripPurpose::FreightOutbound,
            origin: Some(vec2(100.0, 0.0)),
            dest: Some(vec2(900.0, 0.0)),
            walk_speed: 1.2,
            holding: Holding::Carless,
        });
        // Outside the catchment: both ends at one stop, a stop too far (800 m), too short.
        trip(&with.sim, TripMode::Car, Holding::Owner, 100.0, 300.0, 5);
        trip(&with.sim, TripMode::Car, Holding::Owner, 100.0, 1_800.0, 5);
        trip(&with.sim, TripMode::Car, Holding::Owner, 400.0, 600.0, 5);
        trip(&control.sim, TripMode::Car, Holding::Owner, 100.0, 900.0, 4);
        tape.close_day(&with.sim, &control.sim);
        assert_eq!(
            tape.days[0],
            modeshare::CatchmentTape {
                owner_car: 3,
                carless_transit: 2,
                carless_total: 3,
                control_owner_car: 4,
                n: 3 + 1 + 3,
            }
        );

        // Day 2 counts that day only.
        trip(&with.sim, TripMode::Car, Holding::Owner, 100.0, 900.0, 1);
        tape.close_day(&with.sim, &control.sim);
        assert_eq!(tape.days[1].owner_car, 1);
        assert_eq!(tape.days[1].carless_total, 0);
        assert_eq!(tape.days[1].control_owner_car, 0);
        let pooled = tape.pooled();
        assert_eq!(
            (pooled.owner_car, pooled.control_owner_car, pooled.n),
            (4, 4, 8)
        );
        assert_eq!(tape.n_per_day(), 4.0);

        // Too few trips: the gate is report-only now and fails as "insufficient" once armed.
        assert!(!modeshare::judge_catchment(pooled, true, false).failed());
        assert!(modeshare::judge_catchment(pooled, true, true)
            .text()
            .contains("insufficient catchment trips"));
    }

    #[test]
    fn p3c_commute_comparison_counts_missing_pending_and_expired_attempts() {
        let resident = HumanID::default();
        let branch = |attempts| {
            Commutes(BTreeMap::from([(
                resident,
                Commute {
                    home: BuildingID::default(),
                    job: BuildingID::default(),
                    was_home: true,
                    attempts,
                },
            )]))
        };
        let control = branch(vec![Attempt::Completed(100), Attempt::Expired]);
        let transit = branch(vec![
            Attempt::Completed(80),
            Attempt::Completed(200),
            Attempt::Pending(Tick(720)),
        ]);
        let pair = control.compare(&transit).unwrap();
        assert_eq!(pair.matched, 2);
        assert_eq!(pair.missing, [1, 0]);
        assert_eq!(pair.pending, [0, 1]);
        assert_eq!(pair.expired, [1, 0]);
        assert_eq!(
            pair.matched_means,
            [(100 + COMMUTE_TIMEOUT) as f64 / 2.0, 140.0]
        );
        assert_eq!(pair.means[0], (100 + 2 * COMMUTE_TIMEOUT) as f64 / 3.0);
    }

    fn day(car: u64, passengers: u64) -> Trips {
        Trips { car, passengers }
    }

    #[test]
    fn p3c_car_trips_are_judged_over_the_days_together() {
        // Measured with the rescue of owners walking from a spent property search: with and
        // without the line on the first two days.
        let measured = [
            (day(391, 1389), day(388, 1377)),
            (day(390, 1380), day(390, 1383)),
        ];
        assert_eq!(judge_car_trips(&measured), Ok(()));
        // No trips at all is a broken run, not a pass.
        assert!(judge_car_trips(&[(day(0, 0), day(0, 0))])
            .unwrap_err()
            .contains("no trips"));
        // A line that fewer residents drive past is fine, however few cars it removes.
        assert_eq!(
            judge_car_trips(&[(day(300, 1400), day(300, 1400))]),
            Ok(())
        );
        // A line that adds cars is not: 800 control trips allow about 57 more.
        let adds = [(day(470, 1400), day(400, 1400)), (day(470, 1400), day(400, 1400))];
        assert!(judge_car_trips(&adds).unwrap_err().contains("added car trips"));
        // Fewer cars because fewer people travelled is not the line's doing.
        let fewer_people = [(day(250, 1000), day(300, 1400))];
        assert!(judge_car_trips(&fewer_people)
            .unwrap_err()
            .contains("passenger demand"));
    }

    #[test]
    fn bays2_more_people_travelling_allow_proportionally_more_cars() {
        // The same car share at 3% more trips is not an added car.
        assert_eq!(
            judge_car_trips(&[(day(309, 1442), day(300, 1400))]),
            Ok(())
        );
        // A higher share at the same demand beyond the noise is.
        assert!(judge_car_trips(&[(day(340, 1400), day(300, 1400))]).is_err());
    }

    #[test]
    fn p3c_trucks_are_not_residents_car_trips() {
        use simulation::economy::DailyEconomyMetrics;
        let ctx = ScenarioCtx::new(SCENARIO.1);
        ctx.sim.write::<TripStats>().car.completed = 10;
        {
            let mut metrics = ctx.sim.write::<DailyEconomyMetrics>();
            // Two truck trips before the comparison starts, five after.
            metrics.record_arrival(2, TripPurpose::FreightOutbound, 5);
            metrics.record_arrival(2, TripPurpose::FreightReturn, 5);
            metrics.record_arrival(5, TripPurpose::FreightOutbound, 5);
            metrics.record_arrival(5, TripPurpose::FreightOutbound, 5);
            metrics.record_arrival(6, TripPurpose::FreightReturn, 5);
            metrics.record_arrival(6, TripPurpose::FreightReturn, 5);
            metrics.record_arrival(6, TripPurpose::FreightReturn, 5);
            // A resident's trip to work is a car trip of residents.
            metrics.record_arrival(6, TripPurpose::Work, 5);
        }
        let at_start = totals(&ctx.sim, 5);
        assert_eq!((at_start.car, at_start.trucks), (5, 5));
        // Old days dropping out of the metrics does not move the count.
        ctx.sim.write::<DailyEconomyMetrics>().days.remove(&2);
        assert_eq!(totals(&ctx.sim, 5).car, 5);
    }

    #[test]
    fn p3c_transit_basic_is_deterministic() {
        let mut ctx = ScenarioCtx::new(SCENARIO.1);
        let mut first = None;
        ctx.verify_twice(|ctx| {
            let control = compare_branches(ctx)?;
            let hashes = control.hashes();
            if let Some(first) = &first {
                assert_eq!(first, &hashes, "no-line branch diverged");
            } else {
                first = Some(hashes);
            }
            Ok(())
        })
        .unwrap();
    }
}
