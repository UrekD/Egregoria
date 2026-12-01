use crate::builders::{
    fill_houses, grant_money, grid_city, paint_zone_blocks, place_company, place_service_sites,
    seed_households, SCHOOL_SITE, UTILITY_SITES,
};
use crate::builtin::perf;
use crate::runner::{PerfTimings, MEAN_MS_PER_TICK, P50_MS_PER_TICK, P95_MS_PER_TICK};
use crate::{MetricSample, ScenarioCtx};
use geom::{vec2, OBB};
use prototypes::{
    try_prototype, GameTime, GoodsCompanyID, GoodsCompanyPrototype, Money, Tick, TICKS_PER_MINUTE,
};
use serde::Serialize;
use simulation::economy::population::PopulationScale;
use simulation::economy::ZoneDemand;
use simulation::map::{
    BuildingKind, Density, LanePatternBuilder, LotLayout, MapProject, ProjectKind, ZoneGrid,
    ZoneKind,
};
use simulation::map_dynamic::BuildingInfos;
use simulation::transportation::Location;
use simulation::world_command::{CommandOutcomes, WorldCommand};
use simulation::{HumanEnt, MapPreset, Simulation, SimulationOptions, SlotId, SnapshotRevision};
use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;
use std::time::Instant;

pub mod memory;
pub use memory::CountingAlloc;
use memory::{ResourceReport, StageLog, StageRecord};

#[derive(Clone, Copy, Debug, Serialize)]
pub struct PerfCase {
    pub agents: usize,
    pub warmup_ticks: u64,
    pub measured_ticks: u64,
    pub workers: usize,
}

/// Set up the Paris commute in a fresh context using `perf::OPTIONS` and record
/// setup, warm-up and measured samples in `ctx.samples`.
pub fn run_perf_case(ctx: &mut ScenarioCtx, case: PerfCase) -> Result<(), String> {
    run_paris(ctx, case).map(|_| ())
}

fn run_paris(ctx: &mut ScenarioCtx, case: PerfCase) -> Result<MeasuredWindow, String> {
    validate_case(case)?;
    setup_paris(ctx, case.agents)?;
    measure_windows(
        ctx,
        case.warmup_ticks,
        case.measured_ticks,
        Some(case.agents),
        false,
        false,
        None,
        Probe::default(),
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
    validate_workers(workers)?;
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
    let opening = crate::runner::ParkingOpening::capture(&sim);
    let slot_revision = if opening.is_some() {
        let paths = simulation::slot_paths(&root, id).map_err(|error| error.to_string())?;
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
    let window = measure_windows(
        &mut ctx,
        warmup_ticks,
        measured_ticks,
        None,
        false,
        id.as_str() == "lesce_osm",
        opening.zip(slot_revision),
        Probe::default(),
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
        },
        window,
    )
}

fn validate_case(case: PerfCase) -> Result<(), String> {
    validate_workers(case.workers)?;
    validate_window(case.measured_ticks)?;
    if case.agents == 0 {
        return Err("benchmark requires at least one resident".into());
    }
    Ok(())
}

fn validate_workers(workers: usize) -> Result<(), String> {
    match workers {
        1 => Ok(()),
        0 => Err("--sim-threads must be greater than zero".into()),
        _ => {
            Err("only one simulation worker is available until parallel schedules are wired".into())
        }
    }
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
    #[serde(skip_serializing_if = "Option::is_none")]
    peak_active_vehicles: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    rss_limit_gib: Option<f64>,
    stages: Vec<StageRecord>,
    resources_setup: ResourceReport,
    resources_end: ResourceReport,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    snapshots: Vec<SnapshotSize>,
}

/// Instrumentation carried through a run: the stage log that setup already wrote
/// to, and whether to measure snapshot size at the setup and measured boundaries.
#[derive(Default)]
struct Probe {
    stages: StageLog,
    snapshot_size: bool,
}

/// Size of one save of the world, the quantity `MAX_SNAPSHOT_BYTES` in
/// `simulation/src/lib.rs` limits.
#[derive(Serialize)]
pub struct SnapshotSize {
    label: &'static str,
    /// Zlib-compressed bytes a save writes; absent when the save was refused.
    compressed_bytes: Option<usize>,
    encode_ms: f64,
    /// Serialized world and resources before compression, found by bisecting the
    /// capture limit to within 1 % (upper bound). The embedded replay is not included.
    uncompressed_bytes: usize,
    limit_bytes: usize,
    limit_fraction: f64,
}

/// Mirrors `MAX_SNAPSHOT_BYTES` (private to `simulation`).
const SNAPSHOT_LIMIT_BYTES: usize = 256 * 1024 * 1024;

fn snapshot_size(sim: &Simulation, label: &'static str) -> Result<SnapshotSize, String> {
    use simulation::SaveLoadError;
    let revision = SnapshotRevision::new(0);
    let start = Instant::now();
    let compressed_bytes = match sim.encode_slot(revision) {
        Ok(encoded) => Some(encoded.into_snapshot_bytes().len()),
        Err(SaveLoadError::SnapshotTooLarge { .. }) => None,
        Err(error) => return Err(format!("{label} snapshot: {error}")),
    };
    let encode_ms = milliseconds(start.elapsed());
    let fits = |limit: usize| match sim.capture_slot_with_limit(revision, limit) {
        Ok(_) => Ok(true),
        Err(SaveLoadError::SnapshotTooLarge { .. }) => Ok(false),
        Err(error) => Err(format!("{label} snapshot: {error}")),
    };
    let mut hi = 1usize << 20;
    while !fits(hi)? {
        hi *= 2;
        if hi > 16 << 30 {
            return Err(format!("{label} snapshot exceeds 16 GiB"));
        }
    }
    let mut lo = if hi == 1 << 20 { 0 } else { hi / 2 };
    while hi - lo > hi / 100 {
        let mid = lo + (hi - lo) / 2;
        if fits(mid)? {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    Ok(SnapshotSize {
        label,
        compressed_bytes,
        encode_ms,
        uncompressed_bytes: hi,
        limit_bytes: SNAPSHOT_LIMIT_BYTES,
        limit_fraction: hi as f64 / SNAPSHOT_LIMIT_BYTES as f64,
    })
}

fn measure_windows(
    ctx: &mut ScenarioCtx,
    warmup_ticks: u64,
    measured_ticks: u64,
    expected_agents: Option<usize>,
    track_traffic: bool,
    track_parking_work: bool,
    opening: Option<(crate::runner::ParkingOpening, u128)>,
    mut probe: Probe,
) -> Result<MeasuredWindow, String> {
    let start_tick = ctx.sim.get_tick();
    if start_tick
        .checked_add(warmup_ticks)
        .and_then(|tick| tick.checked_add(measured_ticks))
        .is_none()
    {
        return Err("benchmark window exceeds the simulation tick range".into());
    }
    probe.stages.mark("setup_complete")?;
    sample_workload(ctx, "setup", expected_agents)?;
    let resources_setup = memory::account_resources(&ctx.sim);
    let mut snapshots = Vec::new();
    if probe.snapshot_size {
        snapshots.push(snapshot_size(&ctx.sim, "setup")?);
    }
    let mut peak_agents = ctx.sim.world().humans.len();
    probe.stages.enter("warmup")?;
    ctx.run_ticks_observed(warmup_ticks, |sim| {
        peak_agents = peak_agents.max(sim.world().humans.len())
    });
    probe.stages.mark("warmup_complete")?;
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
    let count_active_vehicles = |sim: &Simulation| {
        sim.world()
            .vehicles
            .values()
            .filter(|vehicle| !vehicle.vehicle.state.is_parked())
            .count()
    };
    let mut peak_active_vehicles = track_traffic.then(|| count_active_vehicles(&ctx.sim));
    let mut parking_work =
        track_parking_work.then(|| crate::runner::ParkingWorkload::new(&ctx.sim));
    ctx.enable_perf_timings();
    probe.stages.enter("measured")?;
    let start = Instant::now();
    let completed_steps = ctx.run_ticks_observed(measured_ticks, |sim| {
        peak_agents = peak_agents.max(sim.world().humans.len());
        if let Some(peak) = &mut peak_active_vehicles {
            *peak = (*peak).max(count_active_vehicles(sim));
        }
        if let Some(workload) = &mut parking_work {
            workload.observe(sim);
        }
    });
    let measured_wall_seconds = start.elapsed().as_secs_f64();
    probe.stages.mark("measured_complete")?;
    sample_workload(ctx, "measured", expected_agents)?;
    if let Some(workload) = parking_work {
        ctx.samples
            .last_mut()
            .unwrap()
            .extra
            .extend(workload.finish(&ctx.sim));
    }
    let resources_end = memory::account_resources(&ctx.sim);
    if probe.snapshot_size {
        probe.stages.enter("snapshot")?;
        snapshots.push(snapshot_size(&ctx.sim, "measured")?);
        probe.stages.mark("snapshot_complete")?;
    }
    Ok(MeasuredWindow {
        completed_steps,
        measured_wall_seconds,
        peak_agents,
        peak_active_vehicles,
        rss_limit_gib: memory::guard_limit_gib(),
        stages: probe.stages.into_records(),
        resources_setup,
        resources_end,
        snapshots,
    })
}

fn sample_workload(
    ctx: &mut ScenarioCtx,
    label: &str,
    expected_agents: Option<usize>,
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
    {
        let zones = ctx.sim.read::<ZoneGrid>();
        extra.extend([
            ("buildings".into(), map.buildings().len() as f64),
            ("lots".into(), map.lots().len() as f64),
            (
                "zoned_lots".into(),
                map.lots()
                    .values()
                    .filter(|lot| zones.lot_zone(&lot.shape).is_some())
                    .count() as f64,
            ),
        ]);
    }
    drop(map);
    const MIB: f64 = (1u64 << 20) as f64;
    for (name, bytes) in [
        ("rss_mib", memory::rss_bytes()),
        ("rss_peak_mib", memory::rss_peak_bytes()),
    ] {
        extra.extend(bytes.map(|bytes| (name.to_string(), bytes as f64 / MIB)));
    }

    let world = ctx.sim.world();
    if let Some(expected) = expected_agents {
        let actual = world.humans.len();
        if actual != expected {
            return Err(format!(
                "workload calibration: {label} had {actual} residents, expected {expected}"
            ));
        }
    }
    let mut locations = [0; 4];
    let mut human_colliders = 0;
    for human in world.humans.values() {
        let index = match human.location {
            Location::Outside => 0,
            Location::Building(_) => 1,
            Location::Vehicle(_) => 2,
            Location::Transit(_) | Location::RailTransit(_) | Location::TransitHeld => 3,
        };
        locations[index] += 1;
        human_colliders += usize::from(human.collider.is_some());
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
        ("job_capacity".into(), jobs as f64),
    ]);
    ctx.sample_perf_with_extra(label, houses, extra, true);
    Ok(())
}

/// Largest city built without a memory guard; bigger ones need `--rss-limit-gib`.
const MAX_UNGUARDED_AGENTS: usize = 40_000;
const GRID_SPACING_M: f32 = 280.0;
/// The power spur and service sites sit along the third junction of the first column.
const MIN_ZONED_SIDE: usize = 4;
const GRID_ORIGIN: geom::Vec2 = vec2(5_200.0, 900.0);
/// Terrain chunk edge in meters and the chunk count the simulation accepts.
const CHUNK_M: f32 = 512.0;
const MAX_TERRAIN_CHUNKS: u16 = 80;
/// A measured window this long sees every hourly pass at least once.
const HOURLY_WINDOW_TICKS: u64 = 6_100;
const LAYOUT_START_TICK: u64 = 5 * TICKS_PER_MINUTE;
const EMPLOYER: &str = "clothes-store";

#[derive(Clone, Copy, Debug, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum PerfLayout {
    Compact,
    Growing,
    /// The growing network with services and zones over twice as many lots as
    /// residents, so growth, demand and the hourly passes have work to do.
    Zoned,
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
    covers_hourly_passes: bool,
}

impl GridFixture {
    fn new(layout: PerfLayout, case: PerfCase) -> Self {
        // Use a small comparison family for smoke runs. Every normal compact
        // case uses the same road network independent of population.
        let grid_side = match layout {
            PerfLayout::Compact if case.agents <= 64 => 4,
            PerfLayout::Compact => side_for_lots(44, case.agents),
            PerfLayout::Growing => side_for_lots(2, case.agents),
            PerfLayout::Zoned => side_for_lots(MIN_ZONED_SIDE, 2 * case.agents),
        };
        Self {
            layout,
            grid_side,
            grid_spacing_m: GRID_SPACING_M,
            road_footprint_m2: ((grid_side - 1) as f64 * f64::from(GRID_SPACING_M)).powi(2),
            workload_revision: 1,
            minimum_employed: case.agents.div_ceil(2),
            minimum_peak_active_vehicles: case.agents.div_ceil(20),
            activity_floors_checked: case.warmup_ticks >= 2_000 && case.measured_ticks >= 10_000,
            covers_hourly_passes: case.measured_ticks >= HOURLY_WINDOW_TICKS,
        }
    }
}

/// Smallest grid side from `min_side` whose roads have `lots` lots.
fn side_for_lots(min_side: usize, lots: usize) -> usize {
    (min_side..)
        .find(|&side| 24 * side * (side - 1) >= lots)
        .unwrap()
}

/// Terrain chunks that hold a grid of `side` junctions, as the fixture always had
/// for the 44-side grid and grown only when a larger grid needs it.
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

/// Extras for the layout benchmarks.
#[derive(Clone, Copy, Debug, Default)]
pub struct HarnessOptions {
    /// Measure the snapshot size after setup and after the measured window.
    pub snapshot_size: bool,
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
    benchmark_layout_with_options(case, layout, scale, HarnessOptions::default())
}

pub fn benchmark_layout_with_options(
    case: PerfCase,
    layout: PerfLayout,
    scale: PopulationScale,
    options: HarnessOptions,
) -> Result<BenchmarkReport, String> {
    validate_case(case)?;
    if case.agents > MAX_UNGUARDED_AGENTS && memory::guard_limit_gib().is_none() {
        return Err(format!(
            "--agents above {MAX_UNGUARDED_AGENTS} requires --rss-limit-gib so the run stops before the host runs out of memory"
        ));
    }
    let fixture = GridFixture::new(layout, case);
    let terrain_size = if case.agents <= 64 {
        16
    } else {
        terrain_chunks(fixture.grid_side)?
    };
    let mut stages = StageLog::new();
    stages.enter("sim_new")?;
    let mut ctx = ScenarioCtx::new(SimulationOptions {
        terrain_size,
        preset: MapPreset::Flat,
        persons_per_agent: scale.persons_per_agent(),
        ..perf::OPTIONS
    });
    stages.mark("sim_new_complete")?;
    setup_grid(&mut ctx, &fixture, case.agents, &mut stages)?;
    // The zoned city grows by design, so only the city built here has a fixed size.
    let expected_agents = (!matches!(layout, PerfLayout::Zoned)).then_some(case.agents);
    let window = measure_windows(
        &mut ctx,
        case.warmup_ticks,
        case.measured_ticks,
        expected_agents,
        true,
        false,
        None,
        Probe {
            stages,
            snapshot_size: options.snapshot_size,
        },
    )?;
    if fixture.activity_floors_checked {
        validate_activity(&ctx.samples, &fixture, window.peak_active_vehicles.unwrap())?;
    }
    report(ctx, Workload::Grid { case, fixture }, window)
}

fn setup_grid(
    ctx: &mut ScenarioCtx,
    fixture: &GridFixture,
    agents: usize,
    stages: &mut StageLog,
) -> Result<(), String> {
    let side = fixture.grid_side;
    let origin = GRID_ORIGIN;
    stages.enter("roads")?;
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
    stages.mark("roads_complete")?;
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

    if matches!(fixture.layout, PerfLayout::Zoned) {
        stages.enter("services")?;
        let price = ["coal-power-plant", UTILITY_SITES[0].0, UTILITY_SITES[1].0, SCHOOL_SITE.0]
            .into_iter()
            .filter_map(|name| try_prototype(GoodsCompanyID::new(name)))
            .fold(Money::ZERO, |total, proto| total + proto.price);
        grant_money(ctx, price);
        // The power spur joins a grid road, so take the roads again afterwards.
        place_power_plant(ctx, origin)?;
        place_service_sites(ctx, origin, UTILITY_SITES.into_iter().chain([SCHOOL_SITE]))?;
        roads = {
            let map = ctx.sim.map();
            map.roads().keys().filter(|id| !before.contains(id)).collect()
        };
        roads.sort_unstable();
        stages.mark("services_complete")?;
    }

    stages.enter("employers")?;
    let proto = employer()?;
    let employers = employer_count(agents, proto.n_workers);
    grant_money(ctx, proto.price * employers as i64);
    grant_money(ctx, Money::new_bucks(100 * agents as i64));
    let companies: Vec<_> = {
        let map = ctx.sim.map();
        // Keep employers off the roads that already carry the power plant and services.
        let occupied: BTreeSet<_> = map
            .buildings()
            .values()
            .filter_map(|building| building.connected_road)
            .collect();
        let sites: Vec<_> = roads.iter().copied().filter(|id| !occupied.contains(id)).collect();
        spread(&sites, employers)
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
    stages.mark("employers_complete")?;

    stages.enter("houses")?;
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
    ctx.sim.apply_commands(&homes);
    require_accepted(&ctx.sim, "houses", agents)?;
    stages.mark("houses_complete")?;
    let mut houses: Vec<_> = ctx
        .sim
        .map()
        .buildings()
        .iter()
        .filter_map(|(id, building)| (building.kind == BuildingKind::House).then_some(id))
        .collect();
    houses.sort_unstable();
    stages.enter("households")?;
    seed_households(&mut ctx.sim, &houses)?;
    stages.mark("households_complete")?;
    if matches!(fixture.layout, PerfLayout::Zoned) {
        stages.enter("zones")?;
        paint_zone_blocks(ctx, origin, GRID_SPACING_M, zone_blocks(side));
        stages.mark("zones_complete")?;
    }
    stages.enter("first_tick_start")?;
    ctx.sim
        .apply_commands(&[WorldCommand::SetGameTime(GameTime::new(Tick(
            LAYOUT_START_TICK - 1,
        )))]);
    ctx.run_ticks(1);
    // Report which systems made the first tick expensive; it builds the lazy indexes.
    stages.mark("first_tick")?;
    stages.annotate_slowest(ctx.latest_system_samples(), 6);
    // The zoned city also has the power plant and service sites.
    let spawned = ctx.sim.world().companies.len();
    let zoned = matches!(fixture.layout, PerfLayout::Zoned);
    if spawned < employers || (!zoned && spawned != employers) {
        return Err(format!("grid spawned {spawned} of {employers} employers"));
    }
    Ok(())
}

/// Build a coal plant on a spur that joins the grid at the third junction of its
/// first column (the shared `place_grid_power_plant` assumes 100 m spacing).
fn place_power_plant(ctx: &mut ScenarioCtx, origin: geom::Vec2) -> Result<(), String> {
    let junction = origin + vec2(0.0, 2.0 * GRID_SPACING_M);
    let spur = grid_city(ctx, junction + vec2(-260.0, 0.0), 2, 1, 260.0);
    let Some(&road) = spur.roads.first().filter(|_| spur.roads.len() == 1) else {
        return Err("could not connect a power spur to the grid".into());
    };
    place_company(ctx, "coal-power-plant", junction + vec2(-130.0, -100.0))
        .filter(|&id| ctx.sim.map().buildings()[id].connected_road == Some(road))
        .map(|_| ())
        .ok_or_else(|| "could not connect a power plant to the grid".into())
}

/// One zone per block: about 60 % residential, 25 % commercial and 15 % industrial,
/// interleaved so every district has jobs, shops and homes within reach.
fn zone_blocks(side: usize) -> impl Iterator<Item = (u32, u32, ZoneKind, Density)> {
    (0..side as u32 - 1).flat_map(move |y| {
        (0..side as u32 - 1).map(move |x| match (x + 3 * y) % 20 {
            0..=11 => (x, y, ZoneKind::Residential, Density::High),
            12..=16 => (x, y, ZoneKind::Commercial, Density::Low),
            _ => (x, y, ZoneKind::Industrial, Density::Low),
        })
    })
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
    },
}

#[derive(Serialize)]
pub struct BenchmarkReport {
    #[serde(flatten)]
    workload: Workload,
    human_entity_bytes: usize,
    simulation_options: SimulationOptions,
    lot_layout: LotLayout,
    initial_agents: usize,
    actual_agents: usize,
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
    p50_ms_per_tick: f64,
    p95_ms_per_tick: f64,
    per_agent: PerAgentCosts,
    #[serde(flatten)]
    timings: PerfTimings,
}

/// Costs divided by the resident count they were measured at, so sizes compare.
#[derive(Serialize)]
struct PerAgentCosts {
    initial_agents: usize,
    final_agents: usize,
    mean_tick_ns_per_agent: Option<f64>,
    p50_tick_ns_per_agent: Option<f64>,
    setup_rss_bytes_per_initial_agent: Option<f64>,
    end_rss_bytes_per_final_agent: Option<f64>,
    peak_rss_bytes_per_final_agent: Option<f64>,
    /// Accounted resource bytes per agent at the end of the run, by resource.
    resource_bytes_per_final_agent: BTreeMap<&'static str, f64>,
    snapshot_uncompressed_bytes_per_final_agent: Option<f64>,
    snapshot_compressed_bytes_per_final_agent: Option<f64>,
    /// Mean time per tick spent in each system, per agent.
    system_mean_ns_per_agent: BTreeMap<&'static str, f64>,
}

fn per_agent_costs(
    setup: &MetricSample,
    measured: &MetricSample,
    window: &MeasuredWindow,
    timings: &PerfTimings,
) -> PerAgentCosts {
    const MIB: f64 = (1u64 << 20) as f64;
    let initial = setup.humans.max(1) as f64;
    let end = measured.humans.max(1) as f64;
    let ns_per_agent = |ms: f64| ms * 1e6 / end;
    let rss = |sample: &MetricSample, key: &str| sample.extra.get(key).map(|mib| mib * MIB);
    let last_snapshot = window.snapshots.last();
    PerAgentCosts {
        initial_agents: setup.humans,
        final_agents: measured.humans,
        mean_tick_ns_per_agent: measured
            .extra
            .get(MEAN_MS_PER_TICK)
            .map(|&ms| ns_per_agent(ms)),
        p50_tick_ns_per_agent: measured
            .extra
            .get(P50_MS_PER_TICK)
            .map(|&ms| ns_per_agent(ms)),
        setup_rss_bytes_per_initial_agent: rss(setup, "rss_mib").map(|bytes| bytes / initial),
        end_rss_bytes_per_final_agent: rss(measured, "rss_mib").map(|bytes| bytes / end),
        peak_rss_bytes_per_final_agent: rss(measured, "rss_peak_mib").map(|bytes| bytes / end),
        resource_bytes_per_final_agent: window
            .resources_end
            .resources
            .iter()
            .map(|(&name, row)| (name, row.bytes as f64 / end))
            .collect(),
        snapshot_uncompressed_bytes_per_final_agent: last_snapshot
            .map(|snapshot| snapshot.uncompressed_bytes as f64 / end),
        snapshot_compressed_bytes_per_final_agent: last_snapshot
            .and_then(|snapshot| snapshot.compressed_bytes)
            .map(|bytes| bytes as f64 / end),
        system_mean_ns_per_agent: timings
            .system_mean_ms()
            .map(|(system, ms)| (system, ns_per_agent(ms)))
            .collect(),
    }
}

fn report(
    mut ctx: ScenarioCtx,
    workload: Workload,
    window: MeasuredWindow,
) -> Result<BenchmarkReport, String> {
    let timings = ctx
        .take_measured_timings()
        .ok_or("missing measured timings")?;
    let [setup, warmup, mut measured]: [MetricSample; 3] = ctx
        .samples
        .try_into()
        .map_err(|_| "missing benchmark samples")?;
    let tick_duration_ticks_per_sec = measured.ticks_per_sec;
    let scale = ctx.sim.population_scale();
    let employed = ctx
        .sim
        .world()
        .humans
        .values()
        .filter(|human| human.work.is_some())
        .count();
    let per_agent = per_agent_costs(&setup, &measured, &window, &timings);
    measured.ticks_per_sec = if window.measured_wall_seconds > 0.0 {
        window.completed_steps as f64 / window.measured_wall_seconds
    } else {
        0.0
    };
    Ok(BenchmarkReport {
        workload,
        simulation_options: *ctx.sim.read::<SimulationOptions>(),
        lot_layout: ctx.sim.map().lot_layout(),
        initial_agents: setup.humans,
        actual_agents: measured.humans,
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
        p50_ms_per_tick: measured
            .extra
            .remove(P50_MS_PER_TICK)
            .ok_or("missing measured p50")?,
        p95_ms_per_tick: measured
            .extra
            .remove(P95_MS_PER_TICK)
            .ok_or("missing measured p95")?,
        measured,
        per_agent,
        timings,
    })
}

fn milliseconds(duration: std::time::Duration) -> f64 {
    duration.as_secs_f64() * 1_000.0
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::builders::grid_city;
    use crate::builtin::smoke;
    use geom::vec2;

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
        let window =
            measure_windows(&mut ctx, 2, 1, None, false, false, None, Probe::default()).unwrap();
        let case = PerfCase {
            agents: 1,
            warmup_ticks: 2,
            measured_ticks: 1,
            workers: 1,
        };
        let report =
            serde_json::to_value(report(ctx, Workload::Paris { case }, window).unwrap()).unwrap();
        assert_eq!(report["benchmark"], "perf_scale");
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
    fn scale_m0_reports_options_and_peak_agents() {
        let mut ctx = ScenarioCtx::new(SimulationOptions {
            persons_per_agent: 4,
            ..smoke::OPTIONS
        });
        grid_city(&mut ctx, vec2(700.0, 700.0), 2, 2, 160.0);
        setup_houses(&mut ctx, 4).unwrap();
        let window =
            measure_windows(&mut ctx, 1, 1, None, false, false, None, Probe::default()).unwrap();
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
        // Keep the M0 gameplay projection. The 0.11.0 world format also
        // serializes each resident's education hours.
        assert_eq!(checkpoint["tick"], 5);
        assert_eq!(checkpoint["projection"], 7_202_952_127_034_493_285_u64);
        assert_eq!(
            checkpoint["hashes"]["world"],
            14_091_543_823_439_975_702_u64
        );
        // Procedural roofs serialize the completed face boundaries in canonical order.
        assert_eq!(checkpoint["hashes"]["map"], 10_765_074_735_981_337_578_u64);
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
                PerfLayout::Zoned => unreachable!(),
            }
        }
    }

    fn case(agents: usize, warmup_ticks: u64, measured_ticks: u64) -> PerfCase {
        PerfCase {
            agents,
            warmup_ticks,
            measured_ticks,
            workers: 1,
        }
    }

    #[test]
    fn scale_s1_zoned_layout_zones_lots_and_grows_buildings() {
        // Growth runs at tick 0 of every 1,000 and the city starts at tick 500.
        let report = serde_json::to_value(
            benchmark_layout_with_options(
                case(16, 0, 1_200),
                PerfLayout::Zoned,
                PopulationScale::default(),
                HarnessOptions { snapshot_size: true },
            )
            .unwrap(),
        )
        .unwrap();
        assert_eq!(report["layout"], "zoned");
        assert_eq!(report["initial_agents"], 16);
        let setup = &report["setup"]["extra"];
        let end = &report["extra"];
        assert!(setup["zoned_lots"].as_f64().unwrap() > 0.0, "{setup}");
        assert!(setup["lots"].as_f64().unwrap() >= 32.0, "{setup}");
        assert!(
            end["buildings"].as_f64().unwrap() > setup["buildings"].as_f64().unwrap(),
            "growth placed nothing: {setup} -> {end}"
        );
        // Services and zones were set up before the first tick of the window.
        let stages: Vec<_> = report["stages"]
            .as_array()
            .unwrap()
            .iter()
            .map(|stage| stage["label"].as_str().unwrap())
            .collect();
        for pair in [("services", "employers"), ("households", "zones"), ("zones", "first_tick")] {
            let at = |label| stages.iter().position(|&stage| stage == label).unwrap();
            assert!(at(pair.0) < at(pair.1), "{stages:?}");
        }
        assert_eq!(report["covers_hourly_passes"], false);
    }

    #[test]
    fn scale_s1_reports_system_phases_memory_and_snapshots() {
        let report = serde_json::to_value(
            benchmark_layout_with_options(
                case(16, 2, 3),
                PerfLayout::Growing,
                PopulationScale::default(),
                HarnessOptions { snapshot_size: true },
            )
            .unwrap(),
        )
        .unwrap();
        let system = report["system_timings"].as_object().unwrap().values().next().unwrap();
        for key in ["mean_ms", "max_ms", "max_tick", "max_phase_1000", "max_phase_hour"] {
            assert!(system[key].is_number(), "{key}: {system}");
        }
        let per_agent = &report["per_agent"];
        assert!(!per_agent["system_mean_ns_per_agent"].as_object().unwrap().is_empty());
        assert!(per_agent["mean_tick_ns_per_agent"].as_f64().unwrap() > 0.0);
        let resources = &report["resources_end"]["resources"];
        for name in ["map.lanes", "map.turns", "entities.humans", "routes.vehicles"] {
            assert!(resources[name]["count"].is_u64(), "{name}: {resources}");
        }
        assert!(resources["map.lanes"]["bytes"].as_u64().unwrap() > 0);
        assert_eq!(resources["entities.humans"]["count"], 16);
        let snapshots = report["snapshots"].as_array().unwrap();
        assert_eq!(snapshots.len(), 2);
        for snapshot in snapshots {
            let plain = snapshot["uncompressed_bytes"].as_u64().unwrap();
            let zipped = snapshot["compressed_bytes"].as_u64().unwrap();
            assert!(0 < zipped && zipped < plain, "{snapshot}");
            assert!(snapshot["limit_fraction"].as_f64().unwrap() < 1.0);
        }
        if cfg!(target_os = "linux") {
            assert!(report["setup"]["extra"]["rss_mib"].as_f64().unwrap() > 0.0);
            assert!(report["extra"]["rss_peak_mib"].as_f64().unwrap() > 0.0);
        }
    }

    #[test]
    fn scale_s1_large_cities_require_a_memory_guard() {
        let err = benchmark_layout(case(MAX_UNGUARDED_AGENTS + 1, 0, 1), PerfLayout::Compact)
            .err()
            .expect("accepted a large city without a guard");
        assert!(err.contains("--rss-limit-gib"), "{err}");
    }

    #[test]
    fn scale_s1_grids_grow_past_the_old_44_side_cap() {
        assert_eq!(side_for_lots(44, MAX_UNGUARDED_AGENTS), 44);
        assert!(side_for_lots(44, 100_000) > 44);
        assert_eq!(terrain_chunks(44), Ok(36));
        assert!(terrain_chunks(100).unwrap() > 36);
        assert!(terrain_chunks(1_000).is_err());
        let big = case(100_000, 0, 1);
        let zoned = GridFixture::new(PerfLayout::Zoned, big);
        assert!(24 * zoned.grid_side * (zoned.grid_side - 1) >= 2 * big.agents);
        assert!(terrain_chunks(zoned.grid_side).is_ok());
    }

    #[test]
    fn scale_s1_hourly_coverage_needs_a_6100_tick_window() {
        let fixture = |ticks| GridFixture::new(PerfLayout::Growing, case(16, 0, ticks));
        assert!(!fixture(HOURLY_WINDOW_TICKS - 1).covers_hourly_passes);
        assert!(fixture(HOURLY_WINDOW_TICKS).covers_hourly_passes);
    }
}
