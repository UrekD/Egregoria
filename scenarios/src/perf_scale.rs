use crate::builders::{fill_houses, grant_money, place_company, seed_households};
use crate::builtin::perf;
use crate::runner::{
    PerfTimings, MEAN_MS_PER_TICK, P50_MS_PER_TICK, P95_MS_PER_TICK, P99_MS_PER_TICK,
};
use crate::{MetricSample, ScenarioCtx};
use geom::{vec2, OBB};
use prototypes::{
    try_prototype, GameTime, GoodsCompanyID, GoodsCompanyPrototype, Money, Tick, TICKS_PER_MINUTE,
};
use serde::{Deserialize, Serialize};
use simulation::economy::population::PopulationScale;
use simulation::economy::ZoneDemand;
use simulation::map::{
    BuildingKind, IntersectionID, LanePatternBuilder, LotLayout, MapProject, ProjectKind, ZoneKind,
};
use simulation::map_dynamic::transit::{LineID, LineMode, RailTransit, ServiceMode, TramTransit, Transit};
use simulation::map_dynamic::BuildingInfos;
use simulation::transportation::junction_work::{self, JunctionWork};
use simulation::transportation::{Location, VehicleKind};
use simulation::utils::scheduler::ThreadSetting;
use simulation::world_command::{CommandOutcomes, WorldCommand};
use simulation::{HumanEnt, MapPreset, Simulation, SimulationOptions, SlotId, SnapshotRevision};
use std::collections::{BTreeMap, BTreeSet};
use std::io::Read;
use std::num::NonZeroUsize;
use std::path::Path;
use std::process::{Command, Stdio};
use std::time::Instant;

pub mod memory;

#[derive(Clone, Copy, Debug, Serialize)]
pub struct PerfCase {
    pub agents: usize,
    pub warmup_ticks: u64,
    pub measured_ticks: u64,
    pub workers: usize,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "kebab-case")]
pub enum BenchmarkArm {
    #[default]
    ZeroTram,
    ControlBus,
    Tram,
}

#[derive(Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TramArm {
    pub arm: BenchmarkArm,
    pub corridor_spec: Vec<geom::Vec3>,
    pub fleet: u8,
    pub junctions: Vec<IntersectionID>,
    pub tape: Vec<Vec<WorldCommand>>,
}

#[derive(Default, Serialize)]
pub struct TramArmReport {
    arm: BenchmarkArm,
    corridor_spec: Vec<geom::Vec3>,
    fleet: u8,
    junctions: Vec<IntersectionID>,
    tape_digests: Vec<String>,
    #[serde(skip)]
    service: Option<(LineID, VehicleKind)>,
}

impl TramArmReport {
    fn commission_fleet(&self, sim: &mut Simulation) -> Result<(), String> {
        let Some((line, kind)) = self.service else {
            return Ok(());
        };
        let (_, mut active) = active_vehicle_counts(sim, Some(kind));
        if active <= usize::from(self.fleet) {
            let dispatch_ticks = {
                let mode = if matches!(kind, VehicleKind::Tram) {
                    ServiceMode::Tram
                } else {
                    ServiceMode::Bus
                };
                let transit = sim.read::<Transit>();
                let (legs, dwell) = transit
                    .directed_leg_times_for(line, mode)
                    .unwrap_or((&[], mode.spec().dwell_ticks));
                // Each vehicle dwells at the shared spawn berth before departing.
                // Budget the first leg for clearance, with a floor of one body
                // length from rest, plus one circuit for traffic and retry delays.
                let clearance_seconds = (2.0 * kind.body_length() / kind.acceleration()).sqrt();
                let clearance_ticks = (clearance_seconds / prototypes::DELTA).ceil() as u64;
                let berth_clear_ticks = legs.first().copied().unwrap_or(0).max(clearance_ticks);
                let circuit = legs.iter().copied().fold(
                    dwell.saturating_mul(transit.lines[line].stops.len() as u64),
                    u64::saturating_add,
                );
                u64::from(self.fleet)
                    .saturating_mul(dwell.saturating_add(berth_clear_ticks))
                    .saturating_add(circuit)
            };
            let mut schedule = Simulation::schedule();
            for _ in 0..dispatch_ticks.min(u64::MAX - sim.get_tick()) {
                sim.tick(&mut schedule, []);
                (_, active) = active_vehicle_counts(sim, Some(kind));
                if active >= usize::from(self.fleet) {
                    break;
                }
            }
        }
        self.validate_running_fleet(sim, active, "after setup")
    }

    fn validate_running_fleet(
        &self,
        sim: &Simulation,
        active: usize,
        phase: &str,
    ) -> Result<(), String> {
        let Some((line, kind)) = self.service else {
            return Ok(());
        };
        let fleet = usize::from(self.fleet);
        if active != fleet {
            return Err(format!(
                "{kind:?} benchmark fleet {phase} at tick {}: city has {active} active vehicles, expected {fleet}",
                sim.get_tick(),
            ));
        }
        let transit = sim.read::<Transit>();
        let running = transit
            .runs
            .iter()
            .filter(|(id, run)| {
                run.line == line
                    && sim.get(**id).is_some_and(|vehicle| {
                        !vehicle.vehicle.state.is_parked()
                            && std::mem::discriminant(&vehicle.vehicle.kind)
                                == std::mem::discriminant(&kind)
                    })
            })
            .count();
        if running != fleet || !transit.lines.get(line).is_some_and(|line| !line.suspended) {
            return Err(format!(
                "{kind:?} benchmark fleet {phase} at tick {}: selected line has {running} active vehicles, expected {fleet} on an active line",
                sim.get_tick(),
            ));
        }
        Ok(())
    }
}

/// Apply ordered setup batches and commission the matched arm's fleet.
pub fn configure_tram_arm(sim: &mut Simulation, config: &TramArm) -> Result<TramArmReport, String> {
    run_tram_arm(config.arm, || {
        if config.arm != BenchmarkArm::ZeroTram
            && (config.corridor_spec.len() < 2 || config.fleet == 0 || config.junctions.is_empty()
                || config.corridor_spec.iter().any(|position| !position.is_finite()))
        {
            return Err("matched transit arms require a corridor, fleet and measured junctions".into());
        }
        let mut tape_digests = Vec::new();
        for batch in &config.tape {
            let bytes = serde_json::to_vec(batch).map_err(|error| error.to_string())?;
            tape_digests.push(sha256(bytes.as_slice())?);
            sim.apply_commands(batch.iter());
            let outcomes = sim.read::<CommandOutcomes>();
            for index in 0..batch.len() {
                if !outcomes.accepted.contains(&index)
                    || !outcomes.rejections_for(index).is_empty()
                    || outcomes.link_outcomes(index).iter().any(|(_, outcome)| outcome.is_err())
                {
                    return Err(format!("benchmark arm command {index} was refused: {:?}", outcomes.rejections_for(index)));
                }
            }
        }
        {
            let map = sim.map();
            if config.junctions.iter().any(|&id| map.get(id).is_none()) {
                return Err("benchmark arm references a missing measured junction".into());
            }
            if map.lanes().values().any(|lane| lane.kind.is_tram()) != (config.arm == BenchmarkArm::Tram) {
                return Err("benchmark arm does not match the city's tram tracks".into());
            }
        }
        let report = TramArmReport {
            arm: config.arm,
            corridor_spec: config.corridor_spec.clone(),
            fleet: config.fleet,
            junctions: config.junctions.clone(),
            tape_digests,
            service: matched_service(sim, config)?,
        };
        report.commission_fleet(sim)?;
        Ok(report)
    })
}

fn matched_service(
    sim: &Simulation,
    config: &TramArm,
) -> Result<Option<(LineID, VehicleKind)>, String> {
    let (mode, kind) = match config.arm {
        BenchmarkArm::ZeroTram => return Ok(None),
        BenchmarkArm::ControlBus => (LineMode::Bus, VehicleKind::Bus),
        BenchmarkArm::Tram => (LineMode::Tram, VehicleKind::Tram),
    };
    if config.tape.iter().all(Vec::is_empty) {
        return Err("matched service requires a setup tape".into());
    }

    let transit = sim.read::<Transit>();
    let trams = sim.read::<TramTransit>();
    let rail = sim.read::<RailTransit>();
    let corridor = &config.corridor_spec;
    let service = transit.lines.iter().find_map(|(id, line)| {
        if line.target_vehicles != config.fleet
            || line.suspended
            || line.stops.len() != corridor.len()
            || transit.line_mode(&trams, &rail, id) != mode
        {
            return None;
        }
        // A loop may start at any of the declared stops.
        let serves_corridor = (0..line.stops.len()).any(|start| {
            line.stops
                .iter()
                .cycle()
                .skip(start)
                .zip(corridor)
                .all(|(&stop, &pos)| transit.stops.get(stop).is_some_and(|stop| stop.pos == pos))
        });
        serves_corridor.then_some((id, kind))
    });
    service.map(Some).ok_or_else(|| {
        format!(
            "{mode:?} service must serve the declared corridor with target fleet {}",
            config.fleet
        )
    })
}

fn run_tram_arm<T>(arm: BenchmarkArm, run: impl FnOnce() -> Result<T, String>) -> Result<T, String> {
    if arm == BenchmarkArm::Tram {
        #[cfg(feature = "tram-benchmark")]
        return simulation::map_dynamic::transit::with_tram_benchmark(run);
        #[cfg(not(feature = "tram-benchmark"))]
        return Err("tram arm requires the tram-benchmark feature".into());
    }
    run()
}

/// Set up the Paris commute in a fresh context using `perf::OPTIONS` and record
/// setup, warm-up and measured samples in `ctx.samples`.
pub fn run_perf_case(ctx: &mut ScenarioCtx, case: PerfCase) -> Result<(), String> {
    run_paris(ctx, case).map(|_| ())
}

fn run_paris(ctx: &mut ScenarioCtx, case: PerfCase) -> Result<MeasuredWindow, String> {
    ctx.set_sim_threads(validate_case(case)?)?;
    setup_paris(ctx, case.agents)?;
    measure_windows(
        ctx,
        case.warmup_ticks,
        case.measured_ticks,
        Some(ExpectedAgents::exactly(case.agents)),
        false,
        false,
        None,
        TramArmReport::default(),
    )
}

pub fn benchmark_paris(case: PerfCase) -> Result<BenchmarkReport, String> {
    validate_case(case)?;
    let mut ctx = ScenarioCtx::new(perf::OPTIONS);
    let window = run_paris(&mut ctx, case)?;
    report(ctx, Workload::Paris { case }, window)
}

pub fn configure_background_fire(sim: &mut Simulation) -> Result<(), &'static str> {
    simulation::souls::events::FireScenarioRules {
        suppress_incidental_offers: true,
        ..Default::default()
    }.apply(sim)
}

pub fn bench_slot(
    root: &Path,
    id: &SlotId,
    warmup_ticks: u64,
    measured_ticks: u64,
) -> Result<BenchmarkReport, String> {
    bench_slot_with_workers(root, id, warmup_ticks, measured_ticks, 1)
}

pub fn bench_slot_with_workers(
    root: &Path,
    id: &SlotId,
    warmup_ticks: u64,
    measured_ticks: u64,
    workers: usize,
) -> Result<BenchmarkReport, String> {
    bench_slot_with_fire_profile(root, id, warmup_ticks, measured_ticks, workers, false)
}

pub fn bench_slot_with_fire_profile(
    root: &Path,
    id: &SlotId,
    warmup_ticks: u64,
    measured_ticks: u64,
    workers: usize,
    background_fire: bool,
) -> Result<BenchmarkReport, String> {
    bench_slot_with_tram_arm(root, id, warmup_ticks, measured_ticks, workers, background_fire, &TramArm::default())
}

pub fn bench_slot_with_tram_arm(
    root: &Path,
    id: &SlotId,
    warmup_ticks: u64,
    measured_ticks: u64,
    workers: usize,
    background_fire: bool,
    config: &TramArm,
) -> Result<BenchmarkReport, String> {
    run_tram_arm(config.arm, || {
        run_slot(root, id, warmup_ticks, measured_ticks, workers, background_fire, config)
    })
}

fn run_slot(
    root: &Path,
    id: &SlotId,
    warmup_ticks: u64,
    measured_ticks: u64,
    workers: usize,
    background_fire: bool,
    config: &TramArm,
) -> Result<BenchmarkReport, String> {
    let sim_workers = validate_workers(workers)?;
    validate_window(measured_ticks)?;
    // Resolve paths before initialization changes the current working directory.
    let root = std::path::absolute(root).map_err(|error| error.to_string())?;
    ScenarioCtx::initialize();
    let start = Instant::now();
    let mut sim = Simulation::load_from_slot(&root, id)
        .map_err(|error| format!("{} ({id}): {error}", root.display()))?;
    if background_fire {
        configure_background_fire(&mut sim)?;
    }
    let load_ms = milliseconds(start.elapsed());
    let paths = simulation::slot_paths(&root, id).map_err(|error| error.to_string())?;
    let slot_digest = match std::fs::File::open(&paths.zip) {
        Ok(file) => Some(sha256(file)?),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound && config.arm == BenchmarkArm::ZeroTram => None,
        Err(error) => return Err(format!("{}: {error}", paths.zip.display())),
    };
    let arm = configure_tram_arm(&mut sim, config)?;
    let opening = crate::runner::ParkingOpening::capture(&sim);
    let slot_revision = if opening.is_some() {
        let header =
            Simulation::read_slot_snapshot_header(&paths.zip, simulation::SnapshotKind::Zip)
                .map_err(|error| error.to_string())?;
        Some(
            header
                .revision
                .ok_or("missing benchmark slot revision")?
                .get(),
        )
    } else {
        None
    };
    let mut ctx = ScenarioCtx::from_sim(sim);
    if opening.is_some() && id.as_str() == "lesce_osm" {
        ctx.sim.use_curb_only_benchmark_parking();
    }
    ctx.set_sim_threads(sim_workers)?;
    let window = measure_windows(
        &mut ctx,
        warmup_ticks,
        measured_ticks,
        None,
        false,
        id.as_str() == "lesce_osm",
        opening.zip(slot_revision),
        arm,
    )?;

    let start = Instant::now();
    let encoded = ctx
        .sim
        .encode_slot(SnapshotRevision::new(0))
        .map_err(|error| format!("{id}: {error}"))?;
    let save_encode_ms = milliseconds(start.elapsed());
    drop(encoded);

    report(
        ctx,
        Workload::Slot {
            slot: id.to_string(),
            warmup_ticks,
            measured_ticks,
            workers,
            load_ms,
            save_encode_ms,
            slot_digest,
        },
        window,
    )
}

fn validate_case(case: PerfCase) -> Result<ThreadSetting, String> {
    let workers = validate_workers(case.workers)?;
    validate_window(case.measured_ticks)?;
    if case.agents == 0 {
        return Err("benchmark requires at least one resident".into());
    }
    Ok(workers)
}

/// A worker count of 0 asks for the calibrated, adaptive setting.
pub fn thread_setting(workers: usize) -> ThreadSetting {
    NonZeroUsize::new(workers).map_or(ThreadSetting::Auto, ThreadSetting::Fixed)
}

fn validate_workers(workers: usize) -> Result<ThreadSetting, String> {
    Ok(thread_setting(workers))
}

fn validate_window(measured_ticks: u64) -> Result<(), String> {
    if measured_ticks == 0 {
        return Err("--ticks must be greater than zero".into());
    }
    Ok(())
}

fn setup_paris(ctx: &mut ScenarioCtx, houses: usize) -> Result<(), String> {
    ctx.submit(&[WorldCommand::MapLoadParis]);
    ctx.run_ticks(1);

    // Match the perf_10k employer placement and allowance at every scale.
    let proto = employer()?;
    let mut sites: Vec<_> = ctx
        .sim
        .map()
        .lots()
        .values()
        .map(|lot| (lot.id, lot.shape.center()))
        .collect();
    if houses > sites.len() {
        return Err(format!(
            "Paris has {} lots for {houses} houses",
            sites.len()
        ));
    }
    sites.sort_unstable_by_key(|&(id, _)| id);
    let company_count = employer_count(houses, proto.n_workers);
    grant_money(ctx, proto.price * company_count as i64);

    let stride = (houses / company_count).max(1);
    let companies = sites
        .into_iter()
        .step_by(stride)
        .filter_map(|(_, near)| place_company(ctx, EMPLOYER, near))
        .take(company_count)
        .count();
    if companies != company_count {
        return Err(format!("built {companies} of {company_count} employers"));
    }

    setup_houses(ctx, houses)
}

fn employer() -> Result<&'static GoodsCompanyPrototype, String> {
    try_prototype(GoodsCompanyID::new(EMPLOYER))
        .filter(|proto| proto.n_workers > 0)
        .ok_or_else(|| format!("missing {EMPLOYER} employer with jobs"))
}

fn employer_count(agents: usize, workers_per_company: u32) -> usize {
    let minimum_jobs = agents.div_ceil(2);
    (minimum_jobs + minimum_jobs.div_ceil(10)).div_ceil(workers_per_company as usize)
}

fn setup_houses(ctx: &mut ScenarioCtx, houses: usize) -> Result<(), String> {
    // Keep the existing $1M allowance at 10k and below, and fund larger fixtures.
    grant_money(ctx, Money::new_bucks(100 * houses.max(10_000) as i64));
    let mut built = fill_houses(ctx, houses);
    if built.len() != houses {
        return Err(format!("built {} of {houses} houses", built.len()));
    }

    // Employer placement can leave positive demand from when the city had no residents.
    // Keep anyone already added on the construction tick, seed the empty houses, and
    // let the next demand update use the populated city.
    {
        let mut demand = ctx.sim.write::<ZoneDemand>();
        if let Some(value) = demand.values.get_mut(&ZoneKind::Residential) {
            if *value > 0.0 {
                *value = 0.0;
            }
        }
        let infos = ctx.sim.read::<BuildingInfos>();
        built.retain(|&house| {
            infos
                .get(house)
                .is_none_or(|info| info.residents.is_empty())
        });
    }
    seed_households(&mut ctx.sim, &built)
}

#[derive(Serialize)]
struct MeasuredWindow {
    completed_steps: u64,
    measured_wall_seconds: f64,
    peak_agents: usize,
    /// City clock at the start and the end of the measured window.
    clock_start: String,
    clock_end: String,
    /// Residents with an active trip, over `active_trip_samples`.
    mean_active_trips: f64,
    min_active_trips: usize,
    /// In order: every `ACTIVE_TRIP_SAMPLE_INTERVAL` measured ticks and after
    /// the last one. Nothing from before the first measured tick.
    active_trip_samples: Vec<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    peak_active_vehicles: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    peak_active_passenger_vehicles: Option<usize>,
    rss_after_warmup_kib: Option<u64>,
    junction_work: Option<JunctionWork>,
    #[serde(flatten)]
    arm: TramArmReport,
}

impl MeasuredWindow {
    /// The commute must fill the whole window: its quietest sample decides, so
    /// a peak at one end cannot stand for hours without traffic.
    fn validate_active_trips(&self, real_residents: usize) -> Result<(), String> {
        if real_residents == 0 {
            return Err("workload calibration: rush hour had no real residents".into());
        }
        let minimum = real_residents.div_ceil(20);
        if self.min_active_trips < minimum {
            return Err(format!(
                "workload calibration: {} to {} is not a rush hour: at least {} and on average {:.0} active trips for {real_residents} real residents; expected at least {minimum} (5%) at every sample",
                self.clock_start, self.clock_end, self.min_active_trips, self.mean_active_trips,
            ));
        }
        Ok(())
    }
}

/// Resident count a calibrated workload must keep, and how far it may move
/// after setup.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct ExpectedAgents {
    count: usize,
    drift: usize,
}

impl ExpectedAgents {
    fn exactly(count: usize) -> Self {
        Self { count, drift: 0 }
    }
}

fn active_vehicle_counts(sim: &Simulation, kind: Option<VehicleKind>) -> (usize, usize) {
    let kind = kind.as_ref().map(std::mem::discriminant);
    let mut total = 0;
    let mut matching = 0;
    for actor in sim.world().vehicles.values() {
        let vehicle = &actor.vehicle;
        if !vehicle.state.is_parked() {
            total += 1;
            if kind.is_some_and(|kind| std::mem::discriminant(&vehicle.kind) == kind) {
                matching += 1;
            }
        }
    }
    (total, matching)
}

fn active_trip_count(sim: &Simulation) -> usize {
    sim.world()
        .humans
        .values()
        .filter(|human| human.router.trip_start.is_some())
        .count()
}

fn clock(sim: &Simulation) -> String {
    GameTime::new(Tick(sim.get_tick())).daytime.to_string()
}

fn measure_windows(
    ctx: &mut ScenarioCtx,
    warmup_ticks: u64,
    measured_ticks: u64,
    expected_agents: Option<ExpectedAgents>,
    track_traffic: bool,
    track_parking_work: bool,
    opening: Option<(crate::runner::ParkingOpening, u128)>,
    arm: TramArmReport,
) -> Result<MeasuredWindow, String> {
    let start_tick = ctx.sim.get_tick();
    if start_tick
        .checked_add(warmup_ticks)
        .and_then(|tick| tick.checked_add(measured_ticks))
        .is_none()
    {
        return Err("benchmark window exceeds the simulation tick range".into());
    }
    let setup_agents = expected_agents.map(|agents| ExpectedAgents::exactly(agents.count));
    sample_workload(ctx, "setup", setup_agents)?;
    let mut peak_agents = ctx.sim.world().humans.len();
    ctx.run_ticks_observed(warmup_ticks, |sim| {
        peak_agents = peak_agents.max(sim.world().humans.len())
    });
    let kind = arm.service.map(|(_, kind)| kind);
    let (active, matching) = if track_traffic || kind.is_some() {
        active_vehicle_counts(&ctx.sim, kind)
    } else {
        (0, 0)
    };
    arm.validate_running_fleet(&ctx.sim, matching, "after warm-up")?;
    let rss_after_warmup_kib = memory_kib("VmRSS");
    sample_workload(ctx, "warmup", expected_agents)?;
    if let Some((opening, revision)) = opening {
        let world = ctx.sim.world_mut_unchecked();
        let terminal = world
            .freight_stations
            .keys()
            .min()
            .ok_or("missing Lesce freight terminal")?;
        world.freight_stations[terminal].f.waiting_cargo = 100;
        opening.write(&ctx.sim, Some(revision), warmup_ticks, measured_ticks)?;
    }
    let mut peak_active_vehicles = track_traffic.then_some(active);
    let mut peak_active_passenger_vehicles = kind.map(|_| 0);
    let mut fleet_error = None;
    let mut parking_work =
        track_parking_work.then(|| crate::runner::ParkingWorkload::new(&ctx.sim));
    let clock_start = clock(&ctx.sim);
    let mut measured_tick = 0;
    let mut active_trip_samples = Vec::new();
    ctx.enable_perf_timings();
    junction_work::begin(&arm.junctions);
    let start = Instant::now();
    let completed_steps = ctx.run_ticks_observed(measured_ticks, |sim| {
        peak_agents = peak_agents.max(sim.world().humans.len());
        measured_tick += 1;
        if measured_tick % ACTIVE_TRIP_SAMPLE_INTERVAL == 0 || measured_tick == measured_ticks {
            active_trip_samples.push(active_trip_count(sim));
        }
        if track_traffic || kind.is_some() {
            let (active, matching) = active_vehicle_counts(sim, kind);
            if let Some(peak) = &mut peak_active_vehicles {
                *peak = (*peak).max(active);
            }
            if let Some(peak) = &mut peak_active_passenger_vehicles {
                *peak = (*peak).max(matching);
                if fleet_error.is_none() {
                    fleet_error = arm.validate_running_fleet(sim, matching, "during measurement").err();
                }
            }
        }
        if let Some(workload) = &mut parking_work {
            workload.observe(sim);
        }
    });
    let measured_wall_seconds = start.elapsed().as_secs_f64();
    let junction_work = junction_work::finish();
    if let Some(error) = fleet_error {
        return Err(error);
    }
    sample_workload(ctx, "measured", expected_agents)?;
    if let Some(workload) = parking_work {
        ctx.samples
            .last_mut()
            .unwrap()
            .extra
            .extend(workload.finish(&ctx.sim));
    }
    let sample_count = active_trip_samples.len().max(1);
    Ok(MeasuredWindow {
        completed_steps,
        measured_wall_seconds,
        peak_agents,
        clock_start,
        clock_end: clock(&ctx.sim),
        mean_active_trips: active_trip_samples.iter().sum::<usize>() as f64 / sample_count as f64,
        min_active_trips: active_trip_samples.iter().copied().min().unwrap_or(0),
        active_trip_samples,
        peak_active_vehicles,
        peak_active_passenger_vehicles,
        rss_after_warmup_kib,
        junction_work,
        arm,
    })
}

fn sample_workload(
    ctx: &mut ScenarioCtx,
    label: &str,
    expected_agents: Option<ExpectedAgents>,
) -> Result<(), String> {
    let mut extra = BTreeMap::new();
    if let Ok(load_avg) = std::fs::read_to_string("/proc/loadavg") {
        for (name, value) in ["load_avg_1m", "load_avg_5m", "load_avg_15m"]
            .into_iter()
            .zip(load_avg.split_whitespace())
        {
            if let Ok(value) = value.parse::<f64>() {
                extra.insert(name.to_string(), value);
            }
        }
    }

    let map = ctx.sim.map();
    let houses = map
        .buildings()
        .values()
        .filter(|building| building.kind == BuildingKind::House)
        .count();
    extra.insert("roads".into(), map.roads().len() as f64);
    drop(map);

    let world = ctx.sim.world();
    if let Some(ExpectedAgents { count, drift }) = expected_agents {
        let actual = world.humans.len();
        if actual.abs_diff(count) > drift {
            return Err(format!(
                "workload calibration: {label} had {actual} residents, expected {count} (up to {drift} more or fewer)"
            ));
        }
    }
    let mut locations = [0; 4];
    let mut human_colliders = 0;
    let mut active_trips = 0;
    for human in world.humans.values() {
        let index = match human.location {
            Location::Outside => 0,
            Location::Building(_) => 1,
            Location::Vehicle(_) => 2,
            Location::Transit(_) | Location::RailTransit(_) | Location::TransitHeld => 3,
        };
        locations[index] += 1;
        human_colliders += usize::from(human.collider.is_some());
        active_trips += usize::from(human.router.trip_start.is_some());
    }
    let vehicle_colliders = world
        .vehicles
        .values()
        .filter(|vehicle| vehicle.collider.is_some())
        .count();
    let jobs: usize = world
        .companies
        .values()
        .map(|company| company.comp.max_workers as usize)
        .sum();
    extra.extend([
        ("humans_outside".into(), locations[0] as f64),
        ("humans_in_buildings".into(), locations[1] as f64),
        ("humans_in_vehicles".into(), locations[2] as f64),
        ("humans_in_transit".into(), locations[3] as f64),
        ("human_colliders".into(), human_colliders as f64),
        ("vehicle_colliders".into(), vehicle_colliders as f64),
        ("active_trips".into(), active_trips as f64),
        ("real_residents".into(), world.humans.len() as f64),
        ("job_capacity".into(), jobs as f64),
    ]);
    ctx.sample_perf_with_extra(label, houses, extra, true);
    Ok(())
}

const MAX_LAYOUT_AGENTS: usize = 40_000;
const MAX_UNGUARDED_AGENTS: usize = MAX_LAYOUT_AGENTS;
const MAX_GUARDED_AGENTS: usize = 100_000;
const GRID_SPACING_M: f32 = 280.0;
const GRID_ORIGIN: geom::Vec2 = vec2(5_200.0, 900.0);
const CHUNK_M: f32 = 512.0;
const MAX_TERRAIN_CHUNKS: u16 = 80;
/// Windows from this length on are calibrated benchmark results, not smoke runs.
const ACTIVITY_WARMUP_TICKS: u64 = 2_000;
const ACTIVITY_MEASURED_TICKS: u64 = 10_000;
const ACTIVE_TRIP_SAMPLE_INTERVAL: u64 = 100;
const LAYOUT_START_TICK: u64 = 5 * TICKS_PER_MINUTE;
const EMPLOYER: &str = "clothes-store";

#[derive(Clone, Copy, Debug, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum PerfLayout {
    Compact,
    Growing,
}

#[derive(Serialize)]
struct GridFixture {
    layout: PerfLayout,
    grid_side: usize,
    grid_spacing_m: f32,
    road_footprint_m2: f64,
    workload_revision: u32,
    minimum_employed: usize,
    minimum_peak_active_vehicles: usize,
    activity_floors_checked: bool,
}

impl GridFixture {
    fn new(layout: PerfLayout, case: PerfCase) -> Self {
        // Use a small comparison family for smoke runs. Every normal compact
        // case uses the same road network independent of population.
        let grid_side = match layout {
            PerfLayout::Compact if case.agents <= 64 => 4,
            PerfLayout::Compact => side_for_lots(44, case.agents),
            PerfLayout::Growing => side_for_lots(2, case.agents),
        };
        Self {
            layout,
            grid_side,
            grid_spacing_m: GRID_SPACING_M,
            road_footprint_m2: ((grid_side - 1) as f64 * f64::from(GRID_SPACING_M)).powi(2),
            workload_revision: 1,
            minimum_employed: case.agents.div_ceil(2),
            minimum_peak_active_vehicles: case.agents.div_ceil(20),
            activity_floors_checked: case.warmup_ticks >= ACTIVITY_WARMUP_TICKS
                && case.measured_ticks >= ACTIVITY_MEASURED_TICKS,
        }
    }
}

/// A long-running city may gain or lose 1% of its residents naturally. Short
/// smoke windows retain the exact-count calibration check.
fn expected_layout_agents(fixture: &GridFixture, case: PerfCase) -> ExpectedAgents {
    ExpectedAgents {
        count: case.agents,
        drift: if fixture.activity_floors_checked {
            case.agents.div_ceil(100)
        } else {
            0
        },
    }
}

/// Smallest grid side from `min_side` whose roads have `lots` lots.
fn side_for_lots(min_side: usize, lots: usize) -> usize {
    (min_side..)
        .find(|&side| 24 * side * (side - 1) >= lots)
        .unwrap()
}

/// Terrain chunks needed by a grid, including its origin and a 1 km margin.
fn terrain_chunks(side: usize) -> Result<u16, String> {
    let extent = GRID_ORIGIN.x + (side - 1) as f32 * GRID_SPACING_M + 1_000.0;
    let needed = (extent / CHUNK_M).ceil() as usize;
    match needed {
        ..=36 => Ok(36),
        n if n <= usize::from(MAX_TERRAIN_CHUNKS) => Ok(n as u16),
        _ => Err(format!(
            "a {side}-junction grid does not fit the {MAX_TERRAIN_CHUNKS}-chunk terrain"
        )),
    }
}

/// Build a flat, connected commute fixture with the same setup clock across populations.
pub fn benchmark_layout(case: PerfCase, layout: PerfLayout) -> Result<BenchmarkReport, String> {
    benchmark_layout_with_scale(case, layout, PopulationScale::REALISTIC)
}

pub fn benchmark_layout_with_scale(
    case: PerfCase,
    layout: PerfLayout,
    scale: PopulationScale,
) -> Result<BenchmarkReport, String> {
    benchmark_layout_with_tram_arm(case, layout, scale, &TramArm::default())
}

pub fn benchmark_layout_with_tram_arm(
    case: PerfCase,
    layout: PerfLayout,
    scale: PopulationScale,
    config: &TramArm,
) -> Result<BenchmarkReport, String> {
    run_tram_arm(config.arm, || run_layout(case, layout, scale, config))
}

fn run_layout(
    case: PerfCase,
    layout: PerfLayout,
    scale: PopulationScale,
    config: &TramArm,
) -> Result<BenchmarkReport, String> {
    let (mut ctx, fixture) = grid_fixture(case, layout, scale)?;
    let arm = configure_tram_arm(&mut ctx.sim, config)?;
    let window = measure_windows(
        &mut ctx,
        case.warmup_ticks,
        case.measured_ticks,
        Some(expected_layout_agents(&fixture, case)),
        true,
        false,
        None,
        arm,
    )?;
    if fixture.activity_floors_checked {
        // Final real residents, not the display-scaled population.
        window.validate_active_trips(ctx.sim.world().humans.len())?;
        validate_activity(&ctx.samples, &fixture, window.peak_active_vehicles.unwrap())?;
    }
    report(ctx, Workload::Grid { case, fixture }, window)
}

fn grid_fixture(
    case: PerfCase,
    layout: PerfLayout,
    scale: PopulationScale,
) -> Result<(ScenarioCtx, GridFixture), String> {
    let workers = validate_case(case)?;
    if case.agents > MAX_GUARDED_AGENTS {
        return Err(format!("--agents must be at most {MAX_GUARDED_AGENTS}"));
    }
    if case.agents > MAX_UNGUARDED_AGENTS && memory::guard_limit_gib().is_none() {
        return Err(format!(
            "--agents above {MAX_UNGUARDED_AGENTS} requires --rss-limit-gib so the run stops before the host runs out of memory"
        ));
    }
    memory::check_guard()?;
    let fixture = GridFixture::new(layout, case);
    let terrain_size = if case.agents <= 64 {
        16
    } else {
        terrain_chunks(fixture.grid_side)?
    };
    let mut ctx = ScenarioCtx::new(SimulationOptions {
        terrain_size,
        preset: MapPreset::Flat,
        persons_per_agent: scale.persons_per_agent(),
        ..perf::OPTIONS
    });
    ctx.set_sim_threads(workers)?;
    setup_grid(&mut ctx, fixture.grid_side, case.agents)?;
    Ok((ctx, fixture))
}

/// Build the same populated grid for renderer measurements, without running a timing window.
pub fn render_grid_fixture(agents: usize, scale: PopulationScale) -> Result<Simulation, String> {
    let case = PerfCase {
        agents,
        warmup_ticks: 0,
        measured_ticks: 1,
        workers: 1,
    };
    let (ctx, _) = grid_fixture(case, PerfLayout::Growing, scale)?;
    Ok(ctx.sim)
}

/// Stock compact pilot for the P12 slot and receipt seams.
pub fn p12_stock_fixture() -> Result<Simulation, String> {
    let mut ctx = ScenarioCtx::new(SimulationOptions {
        terrain_size: 16,
        preset: MapPreset::Flat,
        persons_per_agent: PopulationScale::REALISTIC.persons_per_agent(),
        ..perf::OPTIONS
    });
    setup_grid(&mut ctx, 4, 16)?;
    if ctx.sim.world().humans.len() != 16 {
        return Err("P12 pilot expected 16 simulated residents".into());
    }
    Ok(ctx.sim)
}

fn setup_grid(ctx: &mut ScenarioCtx, side: usize, agents: usize) -> Result<(), String> {
    let origin = GRID_ORIGIN;
    let pattern = LanePatternBuilder::new().build();
    let mut points = Vec::with_capacity(side * side);
    let mut links = Vec::with_capacity(2 * side * (side - 1));
    let before = {
        let map = ctx.sim.map();
        for y in 0..side {
            for x in 0..side {
                let pos = origin + vec2(x as f32, y as f32) * GRID_SPACING_M;
                let height = map
                    .environment()
                    .height(pos)
                    .ok_or("grid outside terrain")?;
                let i = points.len();
                points.push(MapProject {
                    pos: pos.z(height),
                    kind: ProjectKind::Ground,
                });
                if x > 0 {
                    links.push((i - 1, i, None, pattern.clone()));
                }
                if y > 0 {
                    links.push((i - side, i, None, pattern.clone()));
                }
            }
        }
        map.roads().keys().collect::<BTreeSet<_>>()
    };
    let road_count = links.len();
    grant_money(ctx, Money::new_bucks(250 * road_count as i64));
    ctx.sim.apply_commands(&[
        WorldCommand::SetLotLayout(LotLayout::Uniform),
        WorldCommand::MapMakeMultipleConnections(points, links),
    ]);
    let mut roads = {
        let map = ctx.sim.map();
        let roads: Vec<_> = map
            .roads()
            .keys()
            .filter(|id| !before.contains(id))
            .collect();
        let junctions: BTreeSet<_> = roads
            .iter()
            .flat_map(|&id| [map.roads()[id].src, map.roads()[id].dst])
            .collect();
        if roads.len() != road_count
            || junctions.len() != side * side
            || !ctx.sim.read::<CommandOutcomes>().last.is_empty()
        {
            return Err(format!(
                "grid built {} of {road_count} road links and {} of {} junctions",
                roads.len(),
                junctions.len(),
                side * side
            ));
        }
        roads
    };
    roads.sort_unstable();

    let proto = employer()?;
    let employers = employer_count(agents, proto.n_workers);
    grant_money(ctx, proto.price * employers as i64);
    grant_money(ctx, Money::new_bucks(100 * agents as i64));
    let companies: Vec<_> = {
        let map = ctx.sim.map();
        spread(&roads, employers)
            .map(|id| {
                let road = &map.roads()[id];
                let points = road.points();
                let (mid, dir) = points.point_dir_along(points.length() * 0.5);
                let outward = dir.xy().normalize().perpendicular();
                let center = mid.xy() + outward * ((road.width + proto.size.w) * 0.5 + 1.0);
                WorldCommand::MapBuildSpecialBuilding {
                    pos: OBB::new(center, outward, proto.size.w, proto.size.h),
                    kind: BuildingKind::GoodsCompany(proto.id),
                    gen: proto.bgen,
                    zone: None,
                    connected_road: Some(id),
                }
            })
            .collect()
    };
    ctx.sim.apply_commands(&companies);
    require_accepted(&ctx.sim, "employers", employers)?;

    let homes: Vec<_> = {
        let map = ctx.sim.map();
        let mut lots: Vec<_> = map
            .lots()
            .values()
            .filter(|lot| roads.binary_search(&lot.parent).is_ok())
            .map(|lot| (lot.parent, lot.id))
            .collect();
        if lots.len() < agents {
            return Err(format!("grid has {} lots for {agents} houses", lots.len()));
        }
        lots.sort_unstable();
        spread(&lots, agents)
            .map(|(_, id)| WorldCommand::MapBuildHouse(id))
            .collect()
    };
    apply_house_commands(&mut ctx.sim, &homes)?;
    let mut houses: Vec<_> = ctx
        .sim
        .map()
        .buildings()
        .iter()
        .filter_map(|(id, building)| (building.kind == BuildingKind::House).then_some(id))
        .collect();
    houses.sort_unstable();
    seed_households(&mut ctx.sim, &houses)?;
    ctx.sim
        .apply_commands(&[WorldCommand::SetGameTime(GameTime::new(Tick(
            LAYOUT_START_TICK - 1,
        )))]);
    ctx.run_ticks(1);
    if ctx.sim.world().companies.len() != employers {
        return Err(format!(
            "grid spawned {} of {employers} employers",
            ctx.sim.world().companies.len()
        ));
    }
    Ok(())
}

fn apply_house_commands(sim: &mut Simulation, homes: &[WorldCommand]) -> Result<(), String> {
    // Preparation uses one shared water-work budget per command batch. Keep
    // large fixture loads below that budget so every house is actually built.
    const HOUSE_BATCH_SIZE: usize = 128;
    let mut accepted = 0;
    for batch in homes.chunks(HOUSE_BATCH_SIZE) {
        sim.apply_commands(batch);
        let outcomes = sim.read::<CommandOutcomes>();
        if outcomes.accepted.len() != batch.len() {
            return Err(format!(
                "grid built {} of {} houses: {:?}",
                accepted + outcomes.accepted.len(),
                homes.len(),
                outcomes.last.first()
            ));
        }
        accepted += outcomes.accepted.len();
    }
    Ok(())
}

fn require_accepted(sim: &Simulation, kind: &str, expected: usize) -> Result<(), String> {
    let outcomes = sim.read::<CommandOutcomes>();
    if outcomes.accepted.len() != expected {
        return Err(format!(
            "grid built {} of {expected} {kind}: {:?}",
            outcomes.accepted.len(),
            outcomes.last.first()
        ));
    }
    Ok(())
}

/// Spread occupied sites across the full ordered footprint, including its ends.
fn spread<T: Copy>(sites: &[T], count: usize) -> impl Iterator<Item = T> + '_ {
    (0..count).map(move |i| {
        let index = if count == 1 {
            sites.len() / 2
        } else {
            i * (sites.len() - 1) / (count - 1)
        };
        sites[index]
    })
}

fn validate_activity(
    samples: &[MetricSample],
    fixture: &GridFixture,
    peak: usize,
) -> Result<(), String> {
    let minimum_employed = fixture.minimum_employed;
    for sample in &samples[1..] {
        let employed = sample.extra["employed"] as usize;
        if employed < minimum_employed {
            return Err(format!("workload calibration: {} had {employed} employed residents, expected at least {minimum_employed}", sample.label));
        }
    }
    let minimum_traffic = fixture.minimum_peak_active_vehicles;
    if peak < minimum_traffic {
        return Err(format!("workload calibration: measured peak had {peak} active vehicles, expected at least {minimum_traffic}"));
    }
    Ok(())
}

#[derive(Serialize)]
#[serde(tag = "benchmark")]
enum Workload {
    #[serde(rename = "perf_scale")]
    Paris {
        #[serde(flatten)]
        case: PerfCase,
    },
    #[serde(rename = "perf-scale")]
    Grid {
        #[serde(flatten)]
        case: PerfCase,
        #[serde(flatten)]
        fixture: GridFixture,
    },
    #[serde(rename = "bench-slot")]
    Slot {
        slot: String,
        warmup_ticks: u64,
        measured_ticks: u64,
        workers: usize,
        load_ms: f64,
        save_encode_ms: f64,
        #[serde(skip)]
        slot_digest: Option<String>,
    },
}

#[derive(Serialize)]
pub struct BenchmarkReport {
    #[serde(flatten)]
    workload: Workload,
    human_entity_bytes: usize,
    simulation_options: SimulationOptions,
    lot_layout: LotLayout,
    generator_version: Option<u32>,
    seed: u64,
    slot_digest: Option<String>,
    save_ms: f64,
    /// Before the closing save of the grid and Paris benchmarks, as in reports
    /// from before that save existed. `bench-slot` has always included its save.
    peak_rss_kib: Option<u64>,
    /// The whole run, with the save.
    peak_memory_bytes: Option<u64>,
    work_units: Option<f64>,
    capped_query_rate: Option<f64>,
    initial_agents: usize,
    actual_agents: usize,
    real_residents: usize,
    persons_per_agent: u16,
    initial_population: u64,
    peak_population: u64,
    actual_population: u64,
    employed_population: u64,
    #[serde(flatten)]
    window: MeasuredWindow,
    tick_duration_ticks_per_sec: f64,
    setup: MetricSample,
    warmup: MetricSample,
    #[serde(flatten)]
    measured: MetricSample,
    mean_ms_per_tick: f64,
    p50_ms_per_tick: f64,
    p95_ms_per_tick: f64,
    p99_ms_per_tick: f64,
    #[serde(flatten)]
    timings: PerfTimings,
}

fn report(
    mut ctx: ScenarioCtx,
    workload: Workload,
    window: MeasuredWindow,
) -> Result<BenchmarkReport, String> {
    let peak_rss_kib = memory_kib("VmHWM");
    let save_ms = match &workload {
        Workload::Slot { save_encode_ms, .. } => *save_encode_ms,
        _ => measure_save(&ctx.sim)?,
    };
    let peak_memory_bytes = memory_kib("VmHWM").map(|kib| kib.saturating_mul(1024));
    let timings = ctx
        .take_measured_timings()
        .ok_or("missing measured timings")?;
    let [setup, warmup, mut measured]: [MetricSample; 3] = ctx
        .samples
        .try_into()
        .map_err(|_| "missing benchmark samples")?;
    let tick_duration_ticks_per_sec = measured.ticks_per_sec;
    let scale = ctx.sim.population_scale();
    let simulation_options = *ctx.sim.read::<SimulationOptions>();
    let generator_version = match &workload {
        Workload::Grid { fixture, .. } => Some(fixture.workload_revision),
        Workload::Paris { .. } | Workload::Slot { .. } => None,
    };
    let slot_digest = match &workload {
        Workload::Slot { slot_digest, .. } => slot_digest.clone(),
        _ => None,
    };
    let work_units = window.junction_work.map(|work| work.units() as f64 / window.completed_steps as f64);
    let capped_query_rate = window.junction_work.filter(|work| work.queries != 0)
        .map(|work| work.capped_queries as f64 / work.queries as f64);
    let employed = ctx
        .sim
        .world()
        .humans
        .values()
        .filter(|human| human.work.is_some())
        .count();
    measured.ticks_per_sec = if window.measured_wall_seconds > 0.0 {
        window.completed_steps as f64 / window.measured_wall_seconds
    } else {
        0.0
    };
    Ok(BenchmarkReport {
        workload,
        simulation_options,
        generator_version,
        seed: simulation_options.seed,
        slot_digest,
        save_ms,
        peak_rss_kib,
        peak_memory_bytes,
        work_units,
        capped_query_rate,
        lot_layout: ctx.sim.map().lot_layout(),
        initial_agents: setup.humans,
        actual_agents: measured.humans,
        real_residents: measured.humans,
        persons_per_agent: scale.persons_per_agent(),
        initial_population: scale.persons(setup.humans),
        peak_population: scale.persons(window.peak_agents),
        actual_population: scale.persons(measured.humans),
        employed_population: scale.persons(employed),
        window,
        tick_duration_ticks_per_sec,
        human_entity_bytes: std::mem::size_of::<HumanEnt>(),
        setup,
        warmup,
        mean_ms_per_tick: measured
            .extra
            .remove(MEAN_MS_PER_TICK)
            .ok_or("missing measured mean")?,
        p50_ms_per_tick: measured
            .extra
            .remove(P50_MS_PER_TICK)
            .ok_or("missing measured p50")?,
        p95_ms_per_tick: measured
            .extra
            .remove(P95_MS_PER_TICK)
            .ok_or("missing measured p95")?,
        // Also stays in `extra`, where scripts/perf reads it.
        p99_ms_per_tick: measured
            .extra
            .get(P99_MS_PER_TICK)
            .copied()
            .ok_or("missing measured p99")?,
        measured,
        timings,
    })
}

fn milliseconds(duration: std::time::Duration) -> f64 {
    duration.as_secs_f64() * 1_000.0
}

/// Measure the headless slot save encoding without publishing a user save.
fn measure_save(sim: &Simulation) -> Result<f64, String> {
    let start = Instant::now();
    let encoded = sim
        .encode_slot(SnapshotRevision::new(0))
        .map_err(|error| format!("benchmark save: {error}"))?;
    let elapsed = milliseconds(start.elapsed());
    drop(encoded);
    Ok(elapsed)
}

fn memory_kib(_field: &str) -> Option<u64> {
    #[cfg(target_os = "linux")]
    {
        let status = std::fs::read_to_string("/proc/self/status").ok()?;
        status.lines().find_map(|line| {
            let (field, value) = line.split_once(':')?;
            if field == _field {
                value.split_whitespace().next()?.parse().ok()
            } else {
                None
            }
        })
    }
    #[cfg(not(target_os = "linux"))]
    None
}

fn sha256(mut input: impl Read) -> Result<String, String> {
    let mut child = Command::new("sha256sum")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .map_err(|error| format!("start sha256sum: {error}"))?;
    let mut stdin = child.stdin.take().ok_or("missing sha256sum input")?;
    let written = std::io::copy(&mut input, &mut stdin);
    drop(stdin);
    let output = child.wait_with_output().map_err(|error| error.to_string())?;
    written.map_err(|error| error.to_string())?;
    let digest = String::from_utf8_lossy(&output.stdout)
        .split_whitespace().next().unwrap_or_default().to_owned();
    if output.status.success() && digest.len() == 64 && digest.bytes().all(|byte| byte.is_ascii_hexdigit()) {
        Ok(digest)
    } else {
        Err("sha256sum failed to record the benchmark input".into())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::builders::grid_city;
    use crate::builtin::smoke;
    use geom::vec2;
    use simulation::utils::scheduler::KernelStats;

    /// Run alone in release mode with --ignored --nocapture so VmHWM describes
    /// this city and setup avoids debug-only map checks on each house.
    #[test]
    #[ignore = "large city publication benchmark"]
    fn measure_max_grid_publication() {
        let case = PerfCase {
            agents: MAX_LAYOUT_AGENTS,
            warmup_ticks: 0,
            measured_ticks: 1,
            workers: 4,
        };
        let mut ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 36,
            preset: MapPreset::Flat,
            persons_per_agent: PopulationScale::REALISTIC.persons_per_agent(),
            ..perf::OPTIONS
        });
        ctx.set_sim_threads(thread_setting(case.workers)).unwrap();
        let grid = GridFixture::new(PerfLayout::Compact, case);
        setup_grid(&mut ctx, grid.grid_side, case.agents).unwrap();
        assert_eq!(ctx.sim.world().humans.len(), case.agents);
        let root = std::env::temp_dir().join(format!("grid-publish-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let slot = SlotId::new("bench").unwrap();
        struct TimedGuard<'a> {
            _lock: std::sync::MutexGuard<'a, ()>,
            start: Instant,
            elapsed: &'a mut std::time::Duration,
        }
        impl Drop for TimedGuard<'_> {
            fn drop(&mut self) {
                *self.elapsed = self.start.elapsed();
            }
        }
        let gate = std::sync::Mutex::new(());
        eprintln!(
            "agents={} rss_kib={:?} peak_kib={:?}",
            case.agents,
            memory_kib("VmRSS"),
            memory_kib("VmHWM")
        );
        for revision in 1..=4 {
            let start = Instant::now();
            let capture = ctx
                .sim
                .capture_slot(SnapshotRevision::new(revision))
                .unwrap();
            let captured = Instant::now();
            let encoded = capture.encode().unwrap();
            let publish = Instant::now();
            let mut locked = std::time::Duration::ZERO;
            let phase = encoded
                .publish_with_gate(&root, &slot, || {
                    Some(TimedGuard {
                        _lock: gate.lock().unwrap(),
                        start: Instant::now(),
                        elapsed: &mut locked,
                    })
                })
                .unwrap()
                .unwrap();
            let end = Instant::now();
            assert!(matches!(phase, simulation::SavePhase::Complete));
            eprintln!(
                "rev={revision} capture_ms={:.1} encode_ms={:.1} publish_ms={:.1} \
                 gate_ms={:.1} total_ms={:.1} peak_kib={:?}",
                milliseconds(captured - start),
                milliseconds(publish - captured),
                milliseconds(end - publish),
                milliseconds(locked),
                milliseconds(end - start),
                memory_kib("VmHWM")
            );
        }
        let restored = Simulation::load_from_slot(&root, &slot).unwrap();
        assert_eq!(restored.hashes(), ctx.sim.hashes());
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn scale_l3_parallel_benchmark_preserves_world_checkpoints() {
        use simulation::utils::scheduler::ParPolicy;

        let case = PerfCase {
            agents: 1_500,
            warmup_ticks: 500,
            measured_ticks: 1_500,
            workers: 1,
        };
        let mut serial = ScenarioCtx::new(perf::OPTIONS);
        let mut parallel = ScenarioCtx::new(perf::OPTIONS);
        let mut expected = Vec::new();
        let mut actual = Vec::new();
        serial
            .run_with_hashes("parallel-paris", &mut expected, |ctx| {
                run_perf_case(ctx, case)
            })
            .unwrap();
        // Forced pooled: under the Auto policy this size is below the agent
        // floor and every kernel would run serial, proving nothing.
        parallel.set_sim_policy(ParPolicy::Always);
        parallel
            .run_with_hashes("parallel-paris", &mut actual, |ctx| {
                run_perf_case(ctx, PerfCase { workers: 4, ..case })
            })
            .unwrap();
        assert_eq!(
            String::from_utf8(actual).unwrap(),
            String::from_utf8(expected).unwrap()
        );
        assert_kernels_pooled(
            "parallel-paris",
            &parallel.kernel_stats(),
            &["pedestrian_decision_system", "reroute_batch", "transport_grid_synchronize"],
        );
    }

    /// Kernels with no pooled path: the movement pass shares its sinks across
    /// users (region 5 of the plan, not done).
    const SERIAL_BY_DESIGN: [&str; 1] = ["itinerary_update"];

    /// Each kernel in `pooled` ran pooled at least once, so no region is only
    /// proved by the others, and the serial-by-design kernels never did.
    /// Paris at 1,500 agents never has more than `MIN_POOLED_ITEMS` vehicles
    /// moving (vehicle_decision_system: 2,085 fallback runs, no pooled one) and
    /// asks for no route search in 400 ticks, so those two are proved by
    /// `scale_l3_decision_phases_match_legacy_order_with_reused_slots` and the
    /// perf_10k hash gate instead.
    fn assert_kernels_pooled(
        name: &str,
        kernels: &BTreeMap<&'static str, KernelStats>,
        pooled: &[&str],
    ) {
        for kernel in pooled {
            let stat = kernels
                .get(kernel)
                .unwrap_or_else(|| panic!("{name}: no kernel {kernel}"));
            assert!(
                stat.parallel_runs > 0,
                "{name}: {kernel} never ran pooled ({stat:?})"
            );
        }
        for kernel in SERIAL_BY_DESIGN {
            assert_eq!(kernels[kernel].parallel_runs, 0, "{name}: {kernel}");
        }
    }

    type Case = (usize, simulation::utils::scheduler::ParPolicy, Option<usize>);

    /// Every worker count and both forced policies, each also with one
    /// save/resume on another worker count.
    fn full_matrix() -> Vec<Case> {
        use simulation::utils::scheduler::ParPolicy;

        const WORKERS: [usize; 6] = [1, 2, 3, 5, 8, 16];
        let mut cases = Vec::new();
        for (index, &workers) in WORKERS.iter().enumerate() {
            let resume_on = WORKERS[(index + 1) % WORKERS.len()];
            for policy in [ParPolicy::Always, ParPolicy::Never, ParPolicy::Auto] {
                for resume in [None, Some(resume_on)] {
                    cases.push((workers, policy, resume));
                }
            }
        }
        cases
    }

    /// Each case against the serial run: world hashes at every checkpoint,
    /// and the road throughput windows when the run is not reloaded (the
    /// windows are not part of a save). `ticks` is a multiple of 200.
    fn assert_matches_across_workers_and_policies(
        name: &str,
        ticks: u64,
        cases: &[Case],
        fresh: impl Fn() -> ScenarioCtx,
    ) {
        use simulation::transportation::RoadThroughput;
        use simulation::utils::scheduler::ParPolicy;

        let trace = |workers: usize, policy: ParPolicy, resume_on: Option<usize>| {
            let mut ctx = fresh();
            ctx.set_sim_workers(NonZeroUsize::new(workers).unwrap())
                .unwrap();
            ctx.set_sim_policy(policy);
            let mut checkpoints = Vec::new();
            // A resume builds a new schedule, whose kernel counters start at zero.
            let mut kernels = Vec::new();
            for step in 1..=ticks / 100 {
                ctx.run_ticks(100);
                if let Some(resume_on) = resume_on.filter(|_| step == ticks / 200) {
                    kernels.push((workers, ctx.kernel_stats()));
                    ctx.set_sim_workers(NonZeroUsize::new(resume_on).unwrap())
                        .unwrap();
                    ctx.reload().unwrap();
                }
                let roads: BTreeMap<_, _> = if resume_on.is_some() {
                    BTreeMap::new()
                } else {
                    let throughput = ctx.sim.read::<RoadThroughput>();
                    let map = ctx.sim.map();
                    map.roads()
                        .keys()
                        .map(|road| (road, throughput.current_window(road)))
                        .collect()
                };
                checkpoints.push((ctx.sim.get_tick(), ctx.sim.hashes(), roads));
            }
            kernels.push((resume_on.unwrap_or(workers), ctx.kernel_stats()));
            (checkpoints, kernels)
        };
        let (expected, serial) = trace(1, ParPolicy::Never, None);
        assert!(serial[0].1.values().all(|stat| stat.parallel_runs == 0), "{name}");
        // Apart for the parts before and after a resume, so neither is only
        // proved by the other.
        let mut pooled: BTreeMap<&str, BTreeMap<&'static str, KernelStats>> = BTreeMap::new();
        for &(workers, policy, resume) in cases {
            let (actual, kernels) = trace(workers, policy, resume);
            assert_eq!(actual.len(), expected.len());
            for (actual, expected) in actual.iter().zip(&expected) {
                let label = format!(
                    "{name}: {workers} workers, {policy:?}, resume on {resume:?}, tick {}",
                    expected.0
                );
                assert_eq!(actual.0, expected.0, "{label}");
                assert_eq!(actual.1, expected.1, "{label}");
                if resume.is_none() {
                    assert_eq!(actual.2, expected.2, "{label}");
                }
            }
            for (part, (workers, kernels)) in ["first part", "after resume"].into_iter().zip(kernels) {
                // One worker has no pool, and Never/Auto need not use it.
                if policy == ParPolicy::Always && workers > 1 {
                    let pooled = pooled.entry(part).or_default();
                    for (kernel, stat) in kernels {
                        pooled.entry(kernel).or_default().parallel_runs += stat.parallel_runs;
                    }
                }
            }
        }
        for (part, kernels) in &pooled {
            assert_kernels_pooled(
                &format!("{name}, {part}"),
                kernels,
                &["pedestrian_decision_system", "transport_grid_synchronize"],
            );
        }
    }

    fn run_s6_paris_case(case: Case) {
        let (workers, policy, resume) = case;
        let name = format!("paris: {workers} workers, {policy:?}, resume on {resume:?}");
        assert_matches_across_workers_and_policies(&name, 400, &[case], || {
            let mut ctx = ScenarioCtx::new(perf::OPTIONS);
            setup_paris(&mut ctx, 1_500).unwrap();
            ctx
        });
    }

    /// Expand the original comparison list into independent tests. Keeping the
    /// rows and test names together makes a missing or duplicated comparison
    /// visible in the coverage test below.
    macro_rules! s6_paris_tests {
        ($(($name:ident, ($workers:expr, $policy:expr, $resume:expr))),+ $(,)?) => {
            const S6_PARIS_COMPARISON_LIST: &[Case] =
                &[$(($workers, $policy, $resume)),+];

            $(
                #[test]
                fn $name() {
                    run_s6_paris_case(($workers, $policy, $resume));
                }
            )+

            #[test]
            fn scale_s6_paris_hashes_comparison_list_is_complete() {
                let expected: [Case; 10] = [
                    (2, Always, None),
                    (3, Always, None),
                    (5, Always, None),
                    (8, Always, None),
                    (16, Always, None),
                    (16, Never, None),
                    (3, Always, Some(8)),
                    (16, Always, Some(1)),
                    (2, Never, Some(5)),
                    (4, Auto, Some(2)),
                ];
                assert_eq!(S6_PARIS_COMPARISON_LIST, expected.as_slice());
                let mut seen = BTreeSet::new();
                for &case in S6_PARIS_COMPARISON_LIST {
                    assert!(
                        seen.insert(format!("{case:?}")),
                        "duplicate comparison: {case:?}"
                    );
                }
                assert!(S6_PARIS_COMPARISON_LIST.iter().any(|&(workers, policy, _)| {
                    policy == simulation::utils::scheduler::ParPolicy::Always && workers > 1
                }));
            }
        };
    }

    use simulation::utils::scheduler::ParPolicy::{Always, Auto, Never};

    // This is the original ten-case matrix, in its original order. The macro
    // gives every row its own test; no row is only represented indirectly.
    s6_paris_tests!(
        (scale_s6_paris_hashes_ignore_workers_2_always, (2, Always, None)),
        (scale_s6_paris_hashes_ignore_workers_3_always, (3, Always, None)),
        (scale_s6_paris_hashes_ignore_workers_5_always, (5, Always, None)),
        (scale_s6_paris_hashes_ignore_workers_8_always, (8, Always, None)),
        (scale_s6_paris_hashes_ignore_workers_16_always, (16, Always, None)),
        (scale_s6_paris_hashes_ignore_workers_16_never, (16, Never, None)),
        (scale_s6_paris_hashes_ignore_workers_3_always_resume_8, (3, Always, Some(8))),
        (scale_s6_paris_hashes_ignore_workers_16_always_resume_1, (16, Always, Some(1))),
        (scale_s6_paris_hashes_ignore_workers_2_never_resume_5, (2, Never, Some(5))),
        (scale_s6_paris_hashes_ignore_workers_4_auto_resume_2, (4, Auto, Some(2))),
    );

    #[test]
    #[ignore = "requires generated showcase_city, lesce_osm and lesce_town slots in EGR_L3_SLOT_ROOT; EGR_S6_TICKS sets the length (multiple of 200)"]
    fn scale_mt_saved_worlds_match_across_worker_counts() {
        let root = std::path::absolute(
            std::env::var_os("EGR_L3_SLOT_ROOT")
                .expect("set EGR_L3_SLOT_ROOT to the slot directory"),
        )
        .unwrap();
        let ticks = std::env::var("EGR_S6_TICKS")
            .ok()
            .and_then(|ticks| ticks.parse().ok())
            .unwrap_or(2_000);
        ScenarioCtx::initialize();
        for name in ["showcase_city", "lesce_osm", "lesce_town"] {
            let slot = SlotId::new(name).unwrap();
            assert_matches_across_workers_and_policies(name, ticks, &full_matrix(), || {
                ScenarioCtx::from_sim(Simulation::load_from_slot(&root, &slot).unwrap())
            });
        }
    }

    #[test]
    fn scale_m0_positive_demand_seeds_one_resident_per_house() {
        let mut ctx = ScenarioCtx::new(smoke::OPTIONS);
        grid_city(&mut ctx, vec2(700.0, 700.0), 2, 2, 160.0);
        ctx.sim
            .write::<ZoneDemand>()
            .values
            .insert(ZoneKind::Residential, 100.0);

        setup_houses(&mut ctx, 4).unwrap();
        assert_eq!(ctx.sim.world().humans.len(), 4);
        ctx.run_ticks(1);
        assert_eq!(ctx.sim.world().humans.len(), 4);
    }

    #[test]
    fn scale_m0_measures_only_the_requested_window() {
        let mut ctx = ScenarioCtx::new(smoke::OPTIONS);
        ctx.run_ticks(3);
        let setup_tick = ctx.sim.get_tick();
        let window = measure_windows(
            &mut ctx, 2, 1, None, false, false, None, TramArmReport::default(),
        ).unwrap();
        let case = PerfCase {
            agents: 1,
            warmup_ticks: 2,
            measured_ticks: 1,
            workers: 1,
        };
        let report =
            serde_json::to_value(report(ctx, Workload::Paris { case }, window).unwrap()).unwrap();
        assert_eq!(report["benchmark"], "perf_scale");
        assert_eq!(report["arm"], "zero-tram");
        assert!(report.get("work_units").is_some());
        assert!(report.get("slot_digest").is_some());
        #[cfg(feature = "junction-work")]
        assert!(report["work_units"].as_f64().unwrap() >= 0.0);
        #[cfg(target_os = "linux")]
        {
            assert!(report["rss_after_warmup_kib"].as_u64().unwrap() > 0);
            assert!(report["peak_rss_kib"].as_u64().unwrap() > 0);
        }
        assert_eq!(report["agents"], 1);
        assert_eq!(report["setup"]["tick"], setup_tick);
        assert_eq!(report["warmup"]["tick"], setup_tick + 2);
        assert_eq!(report["tick"], setup_tick + 3);
        let p50 = report["p50_ms_per_tick"].as_f64().unwrap();
        let p95 = report["p95_ms_per_tick"].as_f64().unwrap();
        let max = report["max_ms_per_tick"].as_f64().unwrap();
        assert_eq!(p50, p95);
        assert_eq!(p95, max);
        assert!(report["ticks_per_sec"].as_f64().unwrap() > 0.0);
        assert_eq!(report["completed_steps"], 1);
        let wall = report["measured_wall_seconds"].as_f64().unwrap();
        assert_eq!(report["ticks_per_sec"].as_f64().unwrap(), wall.recip());
        let tick_rate = report["tick_duration_ticks_per_sec"].as_f64().unwrap();
        assert!(tick_rate >= wall.recip());
    }

    #[test]
    fn scale_m0_rejects_the_empty_bus_control() {
        let config: TramArm = serde_json::from_str(r#"{
            "arm":"control-bus",
            "corridor_spec":[[5200.0,900.0,10.0],[5300.0,900.0,10.0]],
            "fleet":4,
            "junctions":[{"idx":1,"version":1}],
            "tape":[]
        }"#).unwrap();
        let case = PerfCase {
            agents: 1,
            warmup_ticks: 1,
            measured_ticks: 1,
            workers: 1,
        };
        match benchmark_layout_with_tram_arm(
            case, PerfLayout::Compact, PopulationScale::default(), &config,
        ) {
            Ok(_) => panic!("the empty tape produced a matched bus report"),
            Err(error) => assert!(error.contains("service"), "{error}"),
        }
    }

    #[test]
    fn scale_m0_rejects_extra_corridor_service() {
        assert_extra_corridor_service_rejected(&[2, 1]);
    }

    #[test]
    fn scale_m0_rejects_extra_corridor_service_on_an_extended_line() {
        assert_extra_corridor_service_rejected(&[2, 1, 3]);
    }

    #[test]
    fn scale_m0_rejects_extra_corridor_service_on_the_loop_closing_leg() {
        assert_extra_corridor_service_rejected(&[2, 3, 1]);
    }

    #[test]
    fn scale_m0_rejects_extra_corridor_service_with_an_intermediate_stop() {
        assert_extra_corridor_service_rejected(&[4, 2, 3, 1]);
    }

    #[test]
    fn scale_m0_rejects_extra_service_without_corridor_stops() {
        assert_extra_corridor_service_rejected(&[3, 4]);
    }

    #[test]
    fn scale_m0_commissions_two_buses_on_one_line() {
        assert_bus_fleet_commissioned(2, 0);
    }

    #[test]
    fn scale_m0_commissions_three_buses_on_one_line() {
        assert_bus_fleet_commissioned(3, 1);
    }

    fn assert_bus_fleet_commissioned(fleet: u8, warmup_ticks: u64) {
        let report = benchmark_layout_with_tram_arm(
            PerfCase {
                agents: 1,
                warmup_ticks,
                measured_ticks: 2,
                workers: 1,
            },
            PerfLayout::Compact,
            PopulationScale::default(),
            &compact_bus_arm(fleet),
        ).unwrap();
        assert_eq!(report.window.arm.fleet, fleet);
        assert_eq!(report.window.peak_active_vehicles, Some(usize::from(fleet)));
        assert_eq!(report.window.peak_active_passenger_vehicles, Some(usize::from(fleet)));
    }

    fn compact_bus_arm(fleet: u8) -> TramArm {
        let east = vec2(1.0, 0.0);
        serde_json::from_value(serde_json::json!({
            "arm": "control-bus",
            "corridor_spec": [[5250, 896, 10], [5320, 896, 10]],
            "fleet": fleet,
            "junctions": [{"idx": 1, "version": 1}],
            "tape": [
                [
                    {"TransitAddStop": {"pos": [5250, 896, 10], "dir": east}},
                    {"TransitAddStop": {"pos": [5320, 896, 10], "dir": east}},
                    {"TransitAddStop": {"pos": [5390, 896, 10], "dir": east}},
                    {"TransitAddStop": {"pos": [5285, 896, 10], "dir": east}}
                ],
                [{"TransitCreateLine": {"stops": [{"idx": 1, "version": 1}, {"idx": 2, "version": 1}]}}],
                [{"TransitSetVehicles": {"line": {"idx": 1, "version": 1}, "n": fleet}}]
            ]
        })).unwrap()
    }

    fn assert_extra_corridor_service_rejected(extra_stops: &[u32]) {
        let mut config = compact_bus_arm(1);
        let run = |config: &TramArm| {
            benchmark_layout_with_tram_arm(
                PerfCase {
                    agents: 1,
                    warmup_ticks: 1,
                    measured_ticks: 1,
                    workers: 1,
                },
                PerfLayout::Compact,
                PopulationScale::default(),
                config,
            )
        };
        let report = run(&config).unwrap();
        assert_eq!(report.window.arm.fleet, 1);
        assert_eq!(report.window.peak_active_vehicles, Some(1));
        assert_eq!(report.window.peak_active_passenger_vehicles, Some(1));

        let stops: Vec<_> = extra_stops
            .iter()
            .map(|&idx| serde_json::json!({ "idx": idx, "version": 1 }))
            .collect();
        config.tape[1].push(
            serde_json::from_value(serde_json::json!({ "TransitCreateLine": { "stops": stops } }))
                .unwrap(),
        );
        config.tape[2].push(serde_json::from_str(r#"{
            "TransitSetVehicles": {"line": {"idx": 2, "version": 1}, "n": 1}
        }"#).unwrap());
        match run(&config) {
            Ok(report) => panic!(
                "accepted extra line {extra_stops:?} with fleet {} and peak {:?}",
                report.window.arm.fleet, report.window.peak_active_vehicles,
            ),
            Err(error) => assert!(
                error.contains("after setup") && error.contains("2 active") && error.contains("expected 1"),
                "{error}"
            ),
        }
    }

    fn bus_arm_fixture() -> (ScenarioCtx, TramArm, LineID) {
        let mut ctx = ScenarioCtx::new(smoke::OPTIONS);
        let city = grid_city(&mut ctx, vec2(700.0, 700.0), 2, 2, 160.0);
        let (junction, positions, dir) = {
            let map = ctx.sim.map();
            let road = &map.roads()[city.roads[0]];
            let &(lane, _) = road
                .outgoing_lanes_from(road.src)
                .iter()
                .find(|(_, kind)| *kind == simulation::map::LaneKind::Driving)
                .unwrap();
            let lane = &map.lanes()[lane];
            let (first, dir) = lane.points.point_dir_along(30.0);
            let (second, _) = lane.points.point_dir_along(80.0);
            (road.src, vec![first, second], dir.xy())
        };
        let stops = positions
            .iter()
            .map(|&pos| WorldCommand::TransitAddStop { pos, dir })
            .collect::<Vec<_>>();
        ctx.sim.apply_commands(&stops);
        assert_eq!(ctx.sim.read::<CommandOutcomes>().accepted, [0, 1]);
        let stops = ctx.sim.read::<Transit>().stops.keys().collect();
        ctx.sim.apply_commands([&WorldCommand::TransitCreateLine { stops }]);
        assert_eq!(ctx.sim.read::<CommandOutcomes>().accepted, [0]);
        let line = ctx.sim.read::<Transit>().lines.keys().next().unwrap();
        let config = TramArm {
            arm: BenchmarkArm::ControlBus,
            corridor_spec: positions,
            fleet: 1,
            junctions: vec![junction],
            tape: vec![vec![WorldCommand::TransitSetVehicles { line, n: 1 }]],
        };
        (ctx, config, line)
    }

    #[test]
    fn scale_m0_bus_arm_requires_the_corridor_and_running_fleet() {
        let (mut ctx, mut config, _) = bus_arm_fixture();
        let second = config.corridor_spec[1];
        config.corridor_spec[1].z += 1.0;
        assert!(configure_tram_arm(&mut ctx.sim, &config).is_err());
        config.corridor_spec[1] = second;
        config.fleet = 2;
        assert!(configure_tram_arm(&mut ctx.sim, &config).is_err());
        config.fleet = 1;
        let arm = configure_tram_arm(&mut ctx.sim, &config).unwrap();
        let (_, active) = active_vehicle_counts(&ctx.sim, Some(VehicleKind::Bus));
        assert_eq!(active, 1);
        assert_eq!(arm.fleet, 1);
    }

    #[test]
    fn scale_m0_rejects_fleet_loss_during_warmup_and_measurement() {
        for (warmup, phase) in [(1, "after warm-up"), (0, "during measurement")] {
            let (mut ctx, config, line) = bus_arm_fixture();
            let arm = configure_tram_arm(&mut ctx.sim, &config).unwrap();
            let failed_tick = ctx.sim.get_tick() + 1;
            ctx.submit(&[WorldCommand::TransitRemoveLine { line }]);
            match measure_windows(&mut ctx, warmup, 2, None, false, false, None, arm) {
                Ok(_) => panic!("accepted a fleet deficit {phase}"),
                Err(error) => assert!(
                    error.contains(phase)
                        && error.contains(&format!("tick {failed_tick}:"))
                        && error.contains("0 active")
                        && error.contains("expected 1"),
                    "{error}"
                ),
            }
        }
    }

    #[cfg(feature = "tram-benchmark")]
    #[test]
    fn scale_m0_accepts_a_single_tram_line() {
        assert_tram_fleet_commissioned(1);
    }

    #[cfg(feature = "tram-benchmark")]
    #[test]
    fn scale_m0_commissions_two_trams_on_one_line() {
        assert_tram_fleet_commissioned(2);
    }

    #[cfg(feature = "tram-benchmark")]
    fn assert_tram_fleet_commissioned(fleet: u8) {
        use simulation::map::import::{ImportedCity, ImportedJunction, ImportedLink};
        use simulation::map::LightPolicy;
        use simulation::NewGameOptions;

        run_tram_arm(BenchmarkArm::Tram, || {
            ScenarioCtx::initialize();
            let center = vec2(500.0, 500.0);
            let ring: Vec<_> = (0..6)
                .map(|index| {
                    let (sin, cos) = (index as f32 * std::f32::consts::TAU / 6.0).sin_cos();
                    (center + vec2(cos, sin) * 260.0, vec2(-sin, cos))
                })
                .collect();
            let mut city = ImportedCity::default();
            for (index, &(start, entry)) in ring.iter().enumerate() {
                let next = (index + 1) % ring.len();
                let (end, exit) = ring[next];
                city.junctions.push(ImportedJunction {
                    id: index,
                    position: start,
                    roundabout_radius: None,
                    light_policy: LightPolicy::Auto,
                });
                // Straight approaches keep the junction turn within the curve limit.
                let from = start + 40.0 * entry;
                let to = end - 40.0 * exit;
                let chord = from.distance(to);
                let curve = geom::Spline {
                    from,
                    to,
                    from_derivative: entry * chord,
                    to_derivative: exit * chord,
                };
                city.links.push(ImportedLink {
                    source_way_ids: vec![],
                    from: index,
                    to: next,
                    points: std::iter::once(start)
                        .chain(curve.smart_points(0.1, 0.0, 1.0))
                        .chain(std::iter::once(end))
                        .collect(),
                    pattern: LanePatternBuilder::tram(0).unwrap(),
                    frontage: false,
                });
            }
            let (sim, network) = Simulation::from_imported_city(
                &city,
                &NewGameOptions { preset: MapPreset::Flat, terrain_chunks: 16, ..Default::default() },
            )?;
            let mut ctx = ScenarioCtx::from_sim(sim);
            let platforms: Vec<_> = {
                let map = ctx.sim.map();
                [0, 1]
                    .into_iter()
                    .map(|index| {
                        let road = &map.roads()[network.roads[&index]];
                        let &(lane, _) = road.outgoing_lanes_from(road.src).iter()
                            .find(|(_, kind)| kind.is_tram()).unwrap();
                        map.lanes()[lane].points.point_dir_along(80.0)
                    })
                    .collect()
            };
            let stops: Vec<_> = platforms.iter()
                .map(|&(pos, dir)| WorldCommand::TransitAddTramStop { pos, dir })
                .collect();
            ctx.sim.apply_commands(&stops);
            assert_eq!(ctx.sim.read::<CommandOutcomes>().accepted, [0, 1]);
            let stops = ctx.sim.read::<Transit>().stops.keys().collect();
            ctx.sim.apply_commands([&WorldCommand::TransitCreateLine { stops }]);
            {
                let outcomes = ctx.sim.read::<CommandOutcomes>();
                assert_eq!(outcomes.accepted, [0], "{:?}", outcomes.rejections_for(0));
            }
            let line = ctx.sim.read::<Transit>().lines.keys().next().unwrap();
            let config = TramArm {
                arm: BenchmarkArm::Tram,
                corridor_spec: platforms.iter().map(|&(pos, _)| pos).collect(),
                fleet,
                junctions: vec![network.junctions[&0]],
                tape: vec![vec![WorldCommand::TransitSetVehicles { line, n: fleet }]],
            };
            let arm = configure_tram_arm(&mut ctx.sim, &config)?;
            let window = measure_windows(&mut ctx, 1, 2, None, true, false, None, arm)?;
            assert_eq!(window.arm.fleet, fleet);
            assert_eq!(window.peak_active_vehicles, Some(usize::from(fleet)));
            assert_eq!(window.peak_active_passenger_vehicles, Some(usize::from(fleet)));
            Ok(())
        }).unwrap();
    }

    #[cfg(feature = "tram-benchmark")]
    #[test]
    fn scale_m0_rejects_a_track_only_tram_arm() {
        let mut ctx = ScenarioCtx::new(smoke::OPTIONS);
        grid_city(&mut ctx, vec2(700.0, 700.0), 2, 2, 160.0);
        let junction = ctx.sim.map().intersections().keys().next().unwrap();
        let ground = |x| {
            let xy = vec2(x, 400.0);
            xy.z(ctx.sim.map().environment().height(xy).unwrap())
        };
        let from = ground(700.0);
        let to = ground(1_100.0);
        let config = TramArm {
            arm: BenchmarkArm::Tram,
            corridor_spec: vec![from, to],
            fleet: 4,
            junctions: vec![junction],
            tape: vec![vec![WorldCommand::MapMakeConnection {
                from: MapProject::ground(from),
                to: MapProject::ground(to),
                inter: None,
                pat: LanePatternBuilder::tram(0).unwrap(),
            }]],
        };
        match configure_tram_arm(&mut ctx.sim, &config) {
            Ok(_) => panic!("a track-only city passed tram service validation"),
            Err(error) => assert!(error.contains("service"), "{error}"),
        }
    }

    #[cfg(feature = "junction-work")]
    #[test]
    fn scale_m0_counts_shared_junction_queries_at_the_candidate_cap() {
        use simulation::map::road_edit::{junction_edit_stamp, preview_junction_edit};
        use simulation::map::{ApproachRole, JunctionRules};
        use simulation::transportation::{TransportGrid, TransportState};
        use simulation::world_command::PrepareBudget;

        // A non-roundabout admission query accepts 256 candidates and caps on the next.
        for (candidates, capped) in [(257, 1), (256, 0)] {
            let mut ctx = ScenarioCtx::new(smoke::OPTIONS);
            let city = grid_city(&mut ctx, vec2(700.0, 700.0), 2, 2, 160.0);
            let road = city.roads[0];
            let (junction, center) = {
                let map = ctx.sim.map();
                let junction = map.roads()[road].src;
                (junction, map.intersections()[junction].pos.xy())
            };
            let rules = JunctionRules::new(vec![(road, ApproachRole::Stop)], vec![]).unwrap();
            let budget = &mut PrepareBudget::for_preview(4_194_304);
            let expected = junction_edit_stamp(&ctx.sim, junction, budget).unwrap();
            let quote = preview_junction_edit(&ctx.sim, junction, expected, &rules, budget)
                .unwrap()
                .quote;
            ctx.sim.apply_commands([&WorldCommand::MapSetJunctionRules {
                junction,
                expected,
                rules,
                quote,
            }]);
            assert_eq!(ctx.sim.read::<CommandOutcomes>().accepted, [0]);
            for _ in 0..candidates {
                ctx.sim.write::<TransportGrid>().insert(center, TransportState::default());
            }
            let arm = TramArmReport {
                junctions: vec![junction],
                ..TramArmReport::default()
            };
            let window = measure_windows(&mut ctx, 0, 1, None, false, false, None, arm).unwrap();
            let case = PerfCase {
                agents: 1,
                warmup_ticks: 0,
                measured_ticks: 1,
                workers: 1,
            };
            let report = report(ctx, Workload::Paris { case }, window).unwrap();
            let work = report.window.junction_work.unwrap();
            assert_eq!(work.queries, 1, "{candidates} candidates");
            assert_eq!(work.capped_queries, capped, "{candidates} candidates");
            assert_eq!(report.capped_query_rate, Some(capped as f64));
        }
    }

    #[test]
    fn scale_m0_staged_slot_records_its_digest_and_tape() {
        let ctx = ScenarioCtx::new(smoke::OPTIONS);
        let root = std::env::temp_dir().join(format!("tram-benchmark-slot-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let slot = SlotId::new("bench-arm").unwrap();
        let result = (|| {
            ctx.sim.save_to_slot(&root, &slot, SnapshotRevision::new(1)).unwrap();
            let path = simulation::slot_paths(&root, &slot).unwrap().zip;
            let expected = Command::new("sha256sum").arg(path).output().unwrap();
            assert!(expected.status.success());
            let expected = std::str::from_utf8(&expected.stdout).unwrap().split_whitespace().next().unwrap();
            let config = TramArm {
                tape: vec![vec![WorldCommand::SetGameTime(GameTime::new(Tick(100)))]],
                ..TramArm::default()
            };
            let report = bench_slot_with_tram_arm(&root, &slot, 0, 1, 1, false, &config)?;
            let report = serde_json::to_value(report).unwrap();
            assert_eq!(report["slot_digest"], expected);
            assert_eq!(report["arm"], "zero-tram");
            assert_eq!(report["tape_digests"].as_array().unwrap().len(), 1);
            // scripts/perf reads the bench-slot p99 from `extra`.
            assert!(report["p99_ms_per_tick"].is_number(), "{report}");
            assert_eq!(report["extra"]["p99_ms_per_tick"], report["p99_ms_per_tick"]);
            Ok::<_, String>(())
        })();
        std::fs::remove_dir_all(&root).unwrap();
        result.unwrap();
    }

    #[test]
    fn scale_m0_reports_options_and_peak_agents() {
        let mut ctx = ScenarioCtx::new(SimulationOptions {
            persons_per_agent: 4,
            ..smoke::OPTIONS
        });
        grid_city(&mut ctx, vec2(700.0, 700.0), 2, 2, 160.0);
        setup_houses(&mut ctx, 4).unwrap();
        let window = measure_windows(
            &mut ctx, 1, 1, None, false, false, None, TramArmReport::default(),
        ).unwrap();
        let case = PerfCase {
            agents: 4,
            warmup_ticks: 1,
            measured_ticks: 1,
            workers: 1,
        };
        let report =
            serde_json::to_value(report(ctx, Workload::Paris { case }, window).unwrap()).unwrap();
        assert_eq!(
            report["simulation_options"]["terrain_size"],
            smoke::OPTIONS.terrain_size
        );
        assert_eq!(report["initial_agents"], 4);
        assert_eq!(report["peak_agents"], 4);
        assert_eq!(report["actual_agents"], 4);
        assert_eq!(report["persons_per_agent"], 4);
        assert_eq!(report["initial_population"], 16);
        assert_eq!(report["peak_population"], 16);
        assert_eq!(report["actual_population"], 16);
    }

    #[test]
    fn scale_m0_rejects_population_drift() {
        let case = PerfCase {
            agents: 1,
            warmup_ticks: 1_000,
            measured_ticks: 1,
            workers: 1,
        };
        let err = benchmark_paris(case)
            .err()
            .expect("accepted a drifted population");
        assert!(err.contains("warmup had 2 residents, expected 1"), "{err}");
    }

    #[test]
    fn scale_m0_paris_preserves_the_tiny_checkpoint() {
        let mut ctx = ScenarioCtx::new(perf::OPTIONS);
        let case = PerfCase {
            agents: 4,
            warmup_ticks: 0,
            measured_ticks: 1,
            workers: 1,
        };
        let mut hashes = Vec::new();
        ctx.run_with_hashes("paris-smoke", &mut hashes, |ctx| run_perf_case(ctx, case))
            .unwrap();
        let checkpoint: serde_json::Value = serde_json::from_slice(&hashes).unwrap();
        // Keep the M0 gameplay projection and pin the v0.16 serialized state.
        assert_eq!(checkpoint["tick"], 5);
        assert_eq!(checkpoint["projection"], 7_202_952_127_034_493_285_u64);
        assert_eq!(
            checkpoint["hashes"]["world"],
            11_565_526_013_175_337_537_u64
        );
        assert_eq!(checkpoint["hashes"]["map"], 3_669_403_163_363_644_132_u64);
    }

    #[test]
    #[ignore = "full Paris comparator, run on a quiet host"]
    fn scale_m0_paris_matches_frozen_perf_10k() {
        let mut legacy = ScenarioCtx::new(perf::OPTIONS);
        let mut paris = ScenarioCtx::new(perf::OPTIONS);
        let mut expected = Vec::new();
        let mut actual = Vec::new();
        legacy
            .run_with_hashes("perf_10k", &mut expected, perf::run_10k)
            .unwrap();
        let case = PerfCase {
            agents: 10_000,
            warmup_ticks: 2_000,
            measured_ticks: 10_000,
            workers: 1,
        };
        paris
            .run_with_hashes("perf_10k", &mut actual, |ctx| run_perf_case(ctx, case))
            .unwrap();
        assert_eq!(
            String::from_utf8(actual).unwrap(),
            String::from_utf8(expected).unwrap()
        );
    }

    #[test]
    fn scale_baseline_rush_hour_population_drift_is_measured() {
        let mut case = PerfCase {
            agents: 4,
            warmup_ticks: 2_000,
            measured_ticks: 10_000,
            workers: 1,
        };
        let fixture = GridFixture::new(PerfLayout::Compact, case);
        assert_eq!(
            expected_layout_agents(&fixture, case),
            ExpectedAgents { count: 4, drift: 1 }
        );
        case.agents = 40_000;
        let fixture = GridFixture::new(PerfLayout::Compact, case);
        assert_eq!(
            expected_layout_agents(&fixture, case),
            ExpectedAgents { count: 40_000, drift: 400 }
        );
        case.measured_ticks = 1;
        let fixture = GridFixture::new(PerfLayout::Compact, case);
        assert_eq!(
            expected_layout_agents(&fixture, case),
            ExpectedAgents::exactly(40_000)
        );
    }

    #[test]
    fn scale_baseline_window_bounds_the_resident_drift() {
        let mut ctx = ScenarioCtx::new(smoke::OPTIONS);
        grid_city(&mut ctx, vec2(700.0, 700.0), 2, 2, 160.0);
        setup_houses(&mut ctx, 4).unwrap();
        let mut sample = |count, drift| {
            sample_workload(&mut ctx, "measured", Some(ExpectedAgents { count, drift }))
        };
        assert!(sample(5, 1).is_ok());
        assert!(sample(3, 1).is_ok());
        for count in [2, 6] {
            let error = sample(count, 1).unwrap_err();
            assert!(error.contains("measured had 4 residents"), "{error}");
        }
    }

    #[test]
    fn scale_baseline_100k_requires_a_memory_guard_and_grows_the_grid() {
        let case = PerfCase {
            agents: 100_000,
            warmup_ticks: 0,
            measured_ticks: 1,
            workers: 1,
        };
        let error = benchmark_layout(case, PerfLayout::Compact)
            .err()
            .expect("unguarded 100k city was accepted");
        assert!(error.contains("--rss-limit-gib"), "{error}");
        let fixture = GridFixture::new(PerfLayout::Compact, case);
        assert!(fixture.grid_side > 44);
        assert!(terrain_chunks(fixture.grid_side).is_ok());
        assert!(terrain_chunks(1_000).is_err());
    }

    #[test]
    fn scale_baseline_reports_real_activity_and_complete_timings() {
        let case = PerfCase {
            agents: 4,
            warmup_ticks: 0,
            measured_ticks: 1,
            workers: 1,
        };
        let report = serde_json::to_value(
            benchmark_layout(case, PerfLayout::Compact).unwrap(),
        )
        .unwrap();
        assert_eq!(report["real_residents"], 4);
        assert_eq!(report["active_trip_samples"].as_array().unwrap().len(), 1);
        assert_eq!(report["clock_start"], "1d 08:05");
        assert_eq!(report["clock_end"], "1d 08:05");
        for key in [
            "mean_active_trips",
            "min_active_trips",
            "ticks_per_sec",
            "mean_ms_per_tick",
            "p95_ms_per_tick",
            "p99_ms_per_tick",
            "save_ms",
            "peak_memory_bytes",
        ] {
            assert!(report.get(key).is_some(), "missing {key}: {report}");
        }
        assert_eq!(report["extra"]["p99_ms_per_tick"], report["p99_ms_per_tick"]);
    }

    /// A saved city may be measured at any hour: the commute floor is for the
    /// grid benchmark, whose clock the benchmark sets itself.
    #[test]
    fn scale_baseline_saved_city_reports_a_quiet_night() {
        let mut ctx = ScenarioCtx::new(smoke::OPTIONS);
        grid_city(&mut ctx, vec2(700.0, 700.0), 2, 2, 160.0);
        setup_houses(&mut ctx, 4).unwrap();
        ctx.sim.apply_commands(&[WorldCommand::SetGameTime(GameTime::new(Tick(
            15 * prototypes::TICKS_PER_HOUR,
        )))]);
        let root = std::env::temp_dir().join(format!("scale-night-slot-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let slot = SlotId::new("night").unwrap();
        let report = ctx
            .sim
            .save_to_slot(&root, &slot, SnapshotRevision::new(1))
            .map_err(|error| error.to_string())
            .and_then(|_| bench_slot(&root, &slot, 2_000, 10_000));
        std::fs::remove_dir_all(&root).unwrap();
        let report = serde_json::to_value(report.unwrap()).unwrap();
        assert_eq!(report["completed_steps"], 10_000);
        assert_eq!(report["warmup"]["tick"], 15 * prototypes::TICKS_PER_HOUR + 2_000);
    }

    /// The peak of the first sample must not carry a window that runs on into
    /// the quiet late morning.
    #[test]
    fn scale_baseline_refuses_a_window_after_the_commute() {
        let run = |warmup_ticks| {
            let case = PerfCase {
                agents: 200,
                warmup_ticks,
                measured_ticks: 10_000,
                workers: 1,
            };
            benchmark_layout(case, PerfLayout::Growing)
        };
        let error = run(10_000).err().expect("accepted a window after the commute");
        assert!(error.contains("not a rush hour"), "{error}");
        assert!(error.contains("1d 09:45 to 1d 11:25"), "{error}");

        let report = serde_json::to_value(run(3_000).unwrap()).unwrap();
        assert_eq!(report["clock_start"], "1d 08:35");
        assert_eq!(report["clock_end"], "1d 10:15");
        assert_eq!(report["active_trip_samples"].as_array().unwrap().len(), 100);
        let minimum = report["min_active_trips"].as_u64().unwrap();
        assert!(minimum >= 10, "{report}");
        assert!(report["mean_active_trips"].as_f64().unwrap() >= minimum as f64);
    }

    #[test]
    fn scale_baseline_rush_hour_floor_uses_the_quietest_sample() {
        let mut ctx = ScenarioCtx::new(smoke::OPTIONS);
        let mut window = measure_windows(
            &mut ctx, 0, 1, None, false, false, None, TramArmReport::default(),
        ).unwrap();
        window.mean_active_trips = 50.0;
        window.min_active_trips = 5;
        assert!(window.validate_active_trips(100).is_ok());
        assert!(window.validate_active_trips(101).is_err());
        assert!(window.validate_active_trips(0).is_err());
        window.min_active_trips = 4;
        let error = window.validate_active_trips(100).unwrap_err();
        assert!(error.contains("5%"), "{error}");
    }

    #[test]
    fn scale_m0_layouts_hold_or_grow_the_network_and_align_the_clock() {
        let mut case = PerfCase {
            agents: 16,
            warmup_ticks: 2,
            measured_ticks: 1,
            workers: 1,
        };
        for layout in [PerfLayout::Compact, PerfLayout::Growing] {
            let first = serde_json::to_value(benchmark_layout(case, layout).unwrap()).unwrap();
            case.agents = 64;
            let second = serde_json::to_value(benchmark_layout(case, layout).unwrap()).unwrap();
            case.agents = 16;
            assert_eq!(first["setup"]["tick"], LAYOUT_START_TICK);
            assert_eq!(
                first["warmup"]["tick"],
                LAYOUT_START_TICK + case.warmup_ticks
            );
            assert_eq!(first["warmup"]["tick"], second["warmup"]["tick"]);
            assert_eq!(first["initial_agents"], 16);
            assert_eq!(second["initial_agents"], 64);
            assert_eq!(first["actual_agents"], 16);
            assert_eq!(second["actual_agents"], 64);
            let first_roads = first["extra"]["roads"].as_f64().unwrap();
            let second_roads = second["extra"]["roads"].as_f64().unwrap();
            match layout {
                PerfLayout::Compact => {
                    assert_eq!(first["road_footprint_m2"], second["road_footprint_m2"]);
                    assert_eq!(first_roads, second_roads);
                }
                PerfLayout::Growing => {
                    assert!(
                        first["road_footprint_m2"].as_f64().unwrap()
                            < second["road_footprint_m2"].as_f64().unwrap()
                    );
                    assert!(first_roads < second_roads);
                }
            }
        }
    }
}
