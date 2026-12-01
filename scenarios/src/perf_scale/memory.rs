//! Host safety and memory instrumentation for the scale harness: an RSS guard that
//! aborts before the host runs out of memory, per-stage RSS/heap records, an opt-in
//! counting allocator, and a per-resource byte account of the simulation.

use geom::Vec3;
use serde::Serialize;
use simulation::map::{Building, Intersection, Lane, Lot, Road, Traversable, Turn};
use simulation::{HumanEnt, Simulation, TrainEnt, VehicleEnt};
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, AtomicI64, AtomicU64, AtomicUsize, Ordering::Relaxed};
use std::sync::Mutex;
use std::time::{Duration, Instant};

const GIB: f64 = (1u64 << 30) as f64;
/// The guard also trips when the host has this little memory left, so a run never
/// takes the memory other runs on the same machine depend on.
pub const HOST_MIN_AVAILABLE_BYTES: u64 = 2 << 30;
const POLL_INTERVAL: Duration = Duration::from_millis(20);
/// Exit status of a run stopped by the guard.
pub const GUARD_EXIT_CODE: i32 = 3;

/// Live-heap counter. Install with `#[global_allocator]` in a binary and call
/// [`enable_heap_accounting`]; until then every call costs one relaxed load.
pub struct CountingAlloc;

static COUNTING: AtomicBool = AtomicBool::new(false);
static LIVE: AtomicI64 = AtomicI64::new(0);
static STAGE_PEAK: AtomicI64 = AtomicI64::new(0);
static RUN_PEAK: AtomicI64 = AtomicI64::new(0);

fn add_live(bytes: i64) {
    let live = LIVE.fetch_add(bytes, Relaxed) + bytes;
    STAGE_PEAK.fetch_max(live, Relaxed);
}

/// Allocations of at least this many bytes print their call stack; 0 is off.
static TRACE_BYTES: AtomicUsize = AtomicUsize::new(0);
static TRACES_LEFT: AtomicUsize = AtomicUsize::new(0);
const MAX_TRACES: usize = 8;

thread_local! {
    static TRACING: Cell<bool> = const { Cell::new(false) };
}

/// Print the call stack of every allocation (or growth) of `mib` MiB or more, up to
/// a few times, to find which code asks for a large block. Needs heap accounting.
pub fn trace_large_allocations(mib: usize) {
    TRACES_LEFT.store(MAX_TRACES, Relaxed);
    TRACE_BYTES.store(mib << 20, Relaxed);
}

#[cold]
fn trace_large(bytes: usize) {
    let first = TRACING.with(|tracing| !tracing.replace(true));
    if first
        && TRACES_LEFT
            .fetch_update(Relaxed, Relaxed, |n| n.checked_sub(1))
            .is_ok()
    {
        let phase = PHASE
            .try_lock()
            .map(|phase| phase.clone())
            .unwrap_or_default();
        eprintln!(
            "large-alloc: {:.1} MiB requested during `{phase}`\n{}",
            bytes as f64 / (1u64 << 20) as f64,
            std::backtrace::Backtrace::force_capture()
        );
    }
    if first {
        TRACING.with(|tracing| tracing.set(false));
    }
}

fn check_large(bytes: usize) {
    let threshold = TRACE_BYTES.load(Relaxed);
    if threshold != 0 && bytes >= threshold {
        trace_large(bytes);
    }
}

unsafe impl GlobalAlloc for CountingAlloc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let ptr = System.alloc(layout);
        if !ptr.is_null() && COUNTING.load(Relaxed) {
            add_live(layout.size() as i64);
            check_large(layout.size());
        }
        ptr
    }

    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        let ptr = System.alloc_zeroed(layout);
        if !ptr.is_null() && COUNTING.load(Relaxed) {
            add_live(layout.size() as i64);
            check_large(layout.size());
        }
        ptr
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        System.dealloc(ptr, layout);
        if COUNTING.load(Relaxed) {
            LIVE.fetch_sub(layout.size() as i64, Relaxed);
        }
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        let new = System.realloc(ptr, layout, new_size);
        if !new.is_null() && COUNTING.load(Relaxed) {
            add_live(new_size as i64 - layout.size() as i64);
            check_large(new_size);
        }
        new
    }
}

/// Start counting. Call before the first simulation allocation so frees never
/// outnumber counted allocations.
pub fn enable_heap_accounting() {
    COUNTING.store(true, Relaxed);
}

#[derive(Clone, Copy, Debug, Serialize)]
pub struct HeapUse {
    pub live_bytes: i64,
    /// Highest live size since the previous stage mark.
    pub stage_peak_bytes: i64,
    pub run_peak_bytes: i64,
}

fn heap_use(reset_stage_peak: bool) -> Option<HeapUse> {
    if !COUNTING.load(Relaxed) {
        return None;
    }
    let live = LIVE.load(Relaxed);
    let stage_peak = if reset_stage_peak {
        STAGE_PEAK.swap(live, Relaxed)
    } else {
        STAGE_PEAK.load(Relaxed)
    }
    .max(live);
    let run_peak = RUN_PEAK.fetch_max(stage_peak, Relaxed).max(stage_peak);
    Some(HeapUse {
        live_bytes: live,
        stage_peak_bytes: stage_peak,
        run_peak_bytes: run_peak,
    })
}

fn status_kib(text: &str, key: &str) -> Option<u64> {
    let rest = text.lines().find_map(|line| line.strip_prefix(key))?;
    rest.strip_prefix(':')?
        .split_whitespace()
        .next()?
        .parse::<u64>()
        .ok()
        .map(|kib| kib << 10)
}

fn proc_status(key: &str) -> Option<u64> {
    status_kib(&std::fs::read_to_string("/proc/self/status").ok()?, key)
}

/// Resident set size of this process in bytes (Linux only).
pub fn rss_bytes() -> Option<u64> {
    proc_status("VmRSS")
}

/// Peak resident set size of this process in bytes (Linux only).
pub fn rss_peak_bytes() -> Option<u64> {
    proc_status("VmHWM")
}

fn available_bytes() -> Option<u64> {
    status_kib(
        &std::fs::read_to_string("/proc/meminfo").ok()?,
        "MemAvailable",
    )
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Breach {
    Rss { rss: u64, limit: u64 },
    Host { available: u64, minimum: u64 },
}

impl std::fmt::Display for Breach {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match *self {
            Self::Rss { rss, limit } => write!(
                f,
                "RSS {:.2} GiB exceeds --rss-limit-gib {:.2}",
                rss as f64 / GIB,
                limit as f64 / GIB
            ),
            Self::Host { available, minimum } => write!(
                f,
                "host has {:.2} GiB available, below the {:.2} GiB floor",
                available as f64 / GIB,
                minimum as f64 / GIB
            ),
        }
    }
}

/// Decide whether a run must stop. Unknown readings never trip the guard.
pub fn breach(limit: u64, rss: Option<u64>, available: Option<u64>) -> Option<Breach> {
    if let Some(rss) = rss.filter(|&rss| rss > limit) {
        return Some(Breach::Rss { rss, limit });
    }
    available
        .filter(|&available| available < HOST_MIN_AVAILABLE_BYTES)
        .map(|available| Breach::Host {
            available,
            minimum: HOST_MIN_AVAILABLE_BYTES,
        })
}

static LIMIT_BYTES: AtomicU64 = AtomicU64::new(0);
static WATCHDOG: std::sync::Once = std::sync::Once::new();
static PHASE: Mutex<String> = Mutex::new(String::new());
static TRAIL: Mutex<Vec<String>> = Mutex::new(Vec::new());

/// Arm the process-wide guard. A watchdog thread polls RSS and host memory and
/// exits the process with [`GUARD_EXIT_CODE`] and a message on a breach, even in
/// the middle of one long simulation call.
pub fn arm_guard(limit_gib: f64) -> Result<(), String> {
    if !limit_gib.is_finite() || limit_gib <= 0.0 {
        return Err("--rss-limit-gib requires a positive number".into());
    }
    LIMIT_BYTES.store((limit_gib * GIB) as u64, Relaxed);
    WATCHDOG.call_once(|| {
        std::thread::Builder::new()
            .name("rss-guard".into())
            .spawn(|| loop {
                std::thread::sleep(POLL_INTERVAL);
                if let Some(breach) =
                    breach(LIMIT_BYTES.load(Relaxed), rss_bytes(), available_bytes())
                {
                    abort_run(&breach);
                }
            })
            .expect("could not start the RSS guard");
    });
    Ok(())
}

pub fn guard_limit_gib() -> Option<f64> {
    match LIMIT_BYTES.load(Relaxed) {
        0 => None,
        bytes => Some(bytes as f64 / GIB),
    }
}

fn abort_run(breach: &Breach) -> ! {
    let phase = PHASE.lock().map(|phase| phase.clone()).unwrap_or_default();
    eprintln!("rss-guard: {breach} during `{phase}`; stopping before the host runs out of memory");
    if let Ok(trail) = TRAIL.lock() {
        for line in trail.iter() {
            eprintln!("rss-guard: stage {line}");
        }
    }
    std::process::exit(GUARD_EXIT_CODE);
}

#[derive(Clone, Debug, Serialize)]
pub struct StageRecord {
    pub label: String,
    pub elapsed_s: f64,
    pub rss_bytes: Option<u64>,
    pub rss_peak_bytes: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub heap: Option<HeapUse>,
    /// Slowest systems of the tick that ended at this stage, in milliseconds.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub slowest_systems: Vec<(&'static str, f32)>,
}

/// Memory at named points of a run, so the setup RSS can be attributed to a step.
pub struct StageLog {
    start: Instant,
    records: Vec<StageRecord>,
}

impl Default for StageLog {
    fn default() -> Self {
        Self::new()
    }
}

impl StageLog {
    pub fn new() -> Self {
        if let Ok(mut trail) = TRAIL.lock() {
            trail.clear();
        }
        Self {
            start: Instant::now(),
            records: Vec::new(),
        }
    }

    /// Record the stage that is about to start running and fail if the guard is
    /// already breached. Call it before each long step so a trip names that step.
    pub fn enter(&mut self, label: &str) -> Result<(), String> {
        if let Ok(mut phase) = PHASE.lock() {
            phase.clear();
            phase.push_str(label);
        }
        self.mark(label)
    }

    /// Record memory now under `label`.
    pub fn mark(&mut self, label: &str) -> Result<(), String> {
        let record = StageRecord {
            label: label.to_string(),
            elapsed_s: self.start.elapsed().as_secs_f64(),
            rss_bytes: rss_bytes(),
            rss_peak_bytes: rss_peak_bytes(),
            heap: heap_use(true),
            slowest_systems: Vec::new(),
        };
        if guard_limit_gib().is_some() {
            if let Ok(mut trail) = TRAIL.lock() {
                trail.push(format!(
                    "{label}: t={:.1}s rss={:.2} GiB",
                    record.elapsed_s,
                    record.rss_bytes.unwrap_or_default() as f64 / GIB
                ));
            }
            if let Some(breach) = breach(LIMIT_BYTES.load(Relaxed), record.rss_bytes, None) {
                return Err(format!("rss-guard: {breach} at stage `{label}`"));
            }
        }
        self.records.push(record);
        Ok(())
    }

    /// Attach the slowest of `samples` to the stage recorded last.
    pub fn annotate_slowest(
        &mut self,
        samples: impl IntoIterator<Item = (&'static str, f32)>,
        keep: usize,
    ) {
        let mut slowest: Vec<_> = samples.into_iter().collect();
        slowest.sort_by(|a, b| b.1.total_cmp(&a.1));
        slowest.truncate(keep);
        if let Some(record) = self.records.last_mut() {
            record.slowest_systems = slowest;
        }
    }

    pub fn into_records(self) -> Vec<StageRecord> {
        self.records
    }
}

#[derive(Clone, Copy, Debug, Default, Serialize)]
pub struct ResourceBytes {
    pub count: u64,
    /// Lower bound: `size_of` plus owned polyline/route storage; no slab, tree
    /// node or allocator overhead.
    pub bytes: u64,
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct ResourceReport {
    pub resources: BTreeMap<&'static str, ResourceBytes>,
    pub accounted_bytes: u64,
    /// Live heap minus the accounted bytes: caches, indexes and other resources the
    /// harness cannot reach. Only present when heap accounting is on.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub unaccounted_heap_bytes: Option<i64>,
}

fn points_bytes(len: usize) -> u64 {
    (len * size_of::<Vec3>()) as u64
}

/// Byte account of the map, entity slabs and itineraries, by resource.
pub fn account_resources(sim: &Simulation) -> ResourceReport {
    let mut rows: BTreeMap<&'static str, ResourceBytes> = BTreeMap::new();
    let mut add = |name, count: usize, bytes: u64| {
        let row: &mut ResourceBytes = rows.entry(name).or_default();
        row.count += count as u64;
        row.bytes += bytes;
    };

    let map = sim.map();
    let lanes = map.lanes();
    add(
        "map.lanes",
        lanes.len(),
        lanes
            .values()
            .map(|lane| size_of::<Lane>() as u64 + points_bytes(lane.points.len()))
            .sum(),
    );
    let (mut turns, mut turn_bytes) = (0, 0);
    for inter in map.intersections().values() {
        for turn in inter.turns() {
            turns += 1;
            turn_bytes += size_of::<Turn>() as u64 + points_bytes(turn.points.len());
        }
    }
    add("map.turns", turns, turn_bytes);
    add(
        "map.intersections",
        map.intersections().len(),
        (map.intersections().len() * size_of::<Intersection>()) as u64,
    );
    add(
        "map.roads",
        map.roads().len(),
        map.roads()
            .values()
            .map(|road| {
                size_of::<Road>() as u64
                    + points_bytes(road.points().len() + road.interfaced_points().len())
                    + (road.connected_buildings.capacity()
                        * size_of::<simulation::map::BuildingID>()) as u64
            })
            .sum(),
    );
    add(
        "map.buildings",
        map.buildings().len(),
        map.buildings()
            .values()
            .map(|building| {
                size_of::<Building>() as u64
                    + building
                        .mesh
                        .faces
                        .iter()
                        .map(|(face, _)| {
                            points_bytes(face.len()) + size_of::<(Vec<Vec3>, [f32; 4])>() as u64
                        })
                        .sum::<u64>()
            })
            .sum(),
    );
    add(
        "map.lots",
        map.lots().len(),
        (map.lots().len() * size_of::<Lot>()) as u64,
    );
    drop(map);

    let world = sim.world();
    let route_bytes = |it: &simulation::map_dynamic::Itinerary| {
        let route = it.get_route().map_or(0, |route| {
            route.reversed_route.capacity() * size_of::<Traversable>()
        });
        (route + it.local_path().len() * size_of::<Vec3>()) as u64
    };
    add(
        "entities.humans",
        world.humans.len(),
        world
            .humans
            .values()
            .map(|human| {
                (size_of::<HumanEnt>()
                    + size_of_val(&*human.personal_info)
                    + size_of_val(&*human.household)) as u64
            })
            .sum(),
    );
    add(
        "entities.vehicles",
        world.vehicles.len(),
        (world.vehicles.len() * size_of::<VehicleEnt>()) as u64,
    );
    add(
        "entities.trains",
        world.trains.len(),
        (world.trains.len() * size_of::<TrainEnt>()) as u64,
    );
    for (name, count, bytes) in [
        (
            "routes.humans",
            world
                .humans
                .values()
                .filter(|h| h.it.get_route().is_some())
                .count(),
            world
                .humans
                .values()
                .map(|human| route_bytes(&human.it))
                .sum::<u64>(),
        ),
        (
            "routes.vehicles",
            world
                .vehicles
                .values()
                .filter(|v| v.it.get_route().is_some())
                .count(),
            world
                .vehicles
                .values()
                .map(|vehicle| route_bytes(&vehicle.it))
                .sum::<u64>(),
        ),
        (
            "routes.trains",
            world
                .trains
                .values()
                .filter(|t| t.it.get_route().is_some())
                .count(),
            world
                .trains
                .values()
                .map(|train| route_bytes(&train.it))
                .sum::<u64>(),
        ),
    ] {
        add(name, count, bytes);
    }

    let accounted_bytes = rows.values().map(|row| row.bytes).sum();
    ResourceReport {
        resources: rows,
        accounted_bytes,
        unaccounted_heap_bytes: heap_use(false)
            .map(|heap| heap.live_bytes - accounted_bytes as i64),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scale_s1_reads_kib_fields_as_bytes() {
        let status = "Name:\tscenarios\nVmHWM:\t  2048 kB\nVmRSS:\t  1024 kB\n";
        assert_eq!(status_kib(status, "VmRSS"), Some(1 << 20));
        assert_eq!(status_kib(status, "VmHWM"), Some(2 << 20));
        assert_eq!(status_kib(status, "VmSwap"), None);
        // A longer key sharing the prefix must not match.
        assert_eq!(status_kib("VmRSSAnon:\t5 kB\n", "VmRSS"), None);
    }

    #[test]
    fn scale_s1_guard_trips_on_rss_or_low_host_memory_only() {
        let limit = 8 << 30;
        let plenty = Some(HOST_MIN_AVAILABLE_BYTES);
        assert_eq!(breach(limit, Some(limit), plenty), None);
        assert_eq!(
            breach(limit, Some(limit + 1), plenty),
            Some(Breach::Rss {
                rss: limit + 1,
                limit
            })
        );
        assert!(matches!(
            breach(limit, Some(1 << 30), Some(HOST_MIN_AVAILABLE_BYTES - 1)),
            Some(Breach::Host { .. })
        ));
        // Unreadable counters (non-Linux) never stop a run.
        assert_eq!(breach(limit, None, None), None);
        assert!(Breach::Rss {
            rss: 9 << 30,
            limit
        }
        .to_string()
        .contains("--rss-limit-gib 8.00"));
    }

    #[test]
    fn scale_s1_guard_rejects_unusable_limits() {
        for limit in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(arm_guard(limit).is_err(), "{limit}");
        }
    }

    #[test]
    fn scale_s1_stage_log_records_rss() {
        let mut log = StageLog::new();
        log.mark("first").unwrap();
        log.mark("second").unwrap();
        let records = log.into_records();
        assert_eq!(records.len(), 2);
        assert_eq!(records[1].label, "second");
        if cfg!(target_os = "linux") {
            assert!(records[0].rss_bytes.unwrap() > 0);
            assert!(records[0].rss_peak_bytes >= records[0].rss_bytes);
        }
        assert!(records[1].elapsed_s >= records[0].elapsed_s);
    }
}
