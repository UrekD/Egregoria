use rayon::ThreadPool;
use serde::Serialize;
use std::time::Duration;

#[derive(Clone, Copy)]
pub(crate) enum KernelCtx<'a> {
    Serial,
    Pool(&'a ThreadPool),
}

/// How a kernel ran and over how many items. Serial runs report their item
/// count too: the controller prices a kernel per item whichever path ran.
pub(crate) enum KernelRun {
    Serial {
        items: usize,
    },
    /// Offered a pool but the batch fit one chunk, so it ran on the caller.
    Fallback {
        items: usize,
    },
    Parallel {
        items: usize,
        driving_cache_prime: Option<Duration>,
    },
}

impl KernelRun {
    pub(crate) fn serial(items: usize) -> Self {
        Self::Serial { items }
    }

    pub(crate) fn parallel(items: usize) -> Self {
        Self::Parallel {
            items,
            driving_cache_prime: None,
        }
    }

    pub(crate) fn items(&self) -> usize {
        match *self {
            Self::Serial { items } | Self::Fallback { items } | Self::Parallel { items, .. } => {
                items
            }
        }
    }
}

#[derive(Clone, Copy, Debug, Default, Serialize)]
pub struct KernelStats {
    pub serial_runs: u64,
    pub fallback_runs: u64,
    pub parallel_runs: u64,
    pub parallel_items: u64,
    pub driving_cache_primes: u64,
    pub driving_cache_prime_ns: u64,
}

impl KernelStats {
    pub(crate) fn record(&mut self, run: KernelRun) {
        match run {
            KernelRun::Serial { .. } => self.serial_runs += 1,
            KernelRun::Fallback { .. } => self.fallback_runs += 1,
            KernelRun::Parallel {
                items,
                driving_cache_prime,
            } => {
                self.parallel_runs += 1;
                self.parallel_items += items as u64;
                if let Some(elapsed) = driving_cache_prime {
                    self.driving_cache_primes += 1;
                    self.driving_cache_prime_ns += elapsed.as_nanos() as u64;
                }
            }
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) struct WorkKey<Id, Producer> {
    pub full_id: Id,
    pub producer: Producer,
    pub legacy_enqueue_ordinal: usize,
}

/// Tick costs the controller prices a kernel by, and how it moves between
/// modes. Timing only ever picks serial or parallel; the data is the same.
pub(crate) mod adaptive {
    /// A kernel goes parallel once its estimated serial cost is at least this
    /// many dispatch costs (overhead at most about 12 %).
    pub(crate) const K: f64 = 8.0;
    /// A serial kernel that has already been timed pooled re-enters only when
    /// the pooled cost per item was at most this fraction of the serial one; a
    /// pooled kernel stays until it is no faster than serial.
    pub(crate) const HYSTERESIS: f64 = 0.7;
    /// Ticks a kernel stays in a mode before it may change.
    pub(crate) const MIN_DWELL: u32 = 3;
    /// Below this many agents every kernel stays serial. Derived from the
    /// measured per-item costs: a region needs about 0.5 to 1.2 ms of serial
    /// work to repay K dispatches, which is roughly 8,000 agents. The EWMA
    /// rule decides above it; the floor only keeps calibration noise out.
    pub(crate) const AGENTS_FLOOR: usize = 8_000;
    /// Weight of the newest sample in the per-item cost.
    pub(crate) const EWMA_ALPHA: f64 = 0.2;
    /// A pooled kernel runs one tick serial this often, so the serial cost it
    /// is compared with does not go stale (about 1.5 % of its ticks).
    pub(crate) const PROBE_INTERVAL: u32 = 64;
    /// A pooled cost older than this many serial ticks is forgotten, so a
    /// kernel that lost to serial is tried again after the workload changed.
    pub(crate) const POOLED_EXPIRY: u32 = 256;
}

#[derive(Default)]
struct KernelControl {
    /// Serial nanoseconds per item.
    serial: Option<f64>,
    /// Wall nanoseconds per item of a pooled run, dispatch included.
    pooled: Option<f64>,
    items: usize,
    parallel: bool,
    dwell: u32,
    /// Pooled ticks since the last serial sample.
    pooled_ticks: u32,
    /// Serial ticks since the last pooled sample.
    serial_ticks: u32,
}

/// Per-kernel serial/parallel controller. It owns no clock: the scheduler
/// passes in the elapsed time of whichever path ran, so tests drive it with
/// made-up numbers. Each mode keeps its own EWMA of what a run really cost;
/// nothing is converted between them, so the comparison holds whatever speed-up
/// the kernel actually gets.
pub(crate) struct Adaptive {
    dispatch_ns: f64,
    agents_floor: usize,
    kernels: std::collections::BTreeMap<&'static str, KernelControl>,
}

impl Adaptive {
    pub(crate) fn new(dispatch_ns: u64) -> Self {
        Self {
            dispatch_ns: dispatch_ns as f64,
            agents_floor: adaptive::AGENTS_FLOOR,
            kernels: Default::default(),
        }
    }

    #[cfg(test)]
    pub(crate) fn with_agents_floor(mut self, agents: usize) -> Self {
        self.agents_floor = agents;
        self
    }

    /// The mode `name` is in, apart from the single serial probe ticks.
    #[cfg(test)]
    pub(crate) fn mode(&self, name: &'static str) -> bool {
        self.kernels.get(name).is_some_and(|control| control.parallel)
    }

    /// Whether `name` should run pooled this tick, given the agent count.
    pub(crate) fn decide(&mut self, name: &'static str, agents: usize) -> bool {
        let control = self.kernels.entry(name).or_default();
        let enter = adaptive::K * self.dispatch_ns;
        let below_floor = agents < self.agents_floor;
        let serial = control.serial.unwrap_or(0.0);
        let want = !below_floor
            && if control.parallel {
                control.pooled.map_or(true, |pooled| pooled <= serial)
            } else {
                control.items as f64 * serial >= enter
                    && control
                        .pooled
                        .map_or(true, |pooled| pooled <= adaptive::HYSTERESIS * serial)
            };
        // Falling under the agent floor is a regime change, not a flap.
        if want != control.parallel && (below_floor || control.dwell >= adaptive::MIN_DWELL) {
            control.parallel = want;
            control.dwell = 0;
            control.pooled_ticks = 0;
        }
        control.dwell = control.dwell.saturating_add(1);
        if control.parallel {
            if control.pooled_ticks >= adaptive::PROBE_INTERVAL {
                control.pooled_ticks = 0;
                return false;
            }
            control.pooled_ticks += 1;
        } else {
            control.serial_ticks = control.serial_ticks.saturating_add(1);
            if control.serial_ticks >= adaptive::POOLED_EXPIRY {
                control.pooled = None;
            }
        }
        control.parallel
    }

    /// Fold in a run's wall cost, per item, into the EWMA of the path it took.
    pub(crate) fn observe(&mut self, name: &'static str, run: &KernelRun, elapsed_ns: u64) {
        let items = run.items();
        let control = self.kernels.entry(name).or_default();
        control.items = items;
        if items == 0 {
            return;
        }
        let sample = elapsed_ns as f64 / items as f64;
        let fold = |ewma: Option<f64>| {
            Some(match ewma {
                Some(previous) => previous + adaptive::EWMA_ALPHA * (sample - previous),
                None => sample,
            })
        };
        if matches!(run, KernelRun::Parallel { .. }) {
            control.pooled = fold(control.pooled);
            control.serial_ticks = 0;
        } else if control.parallel {
            // A probe of a pooled kernel: the old serial cost is stale, so the
            // fresh sample replaces it.
            control.serial = Some(sample);
        } else {
            control.serial = fold(control.serial);
        }
    }
}

/// One worker count tried by calibration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct WorkerSample {
    pub workers: usize,
    /// Fixed work on `workers` tasks, against the same work run serially.
    pub speedup: f64,
    /// Slowest task over fastest task.
    pub imbalance: f64,
}

/// The largest worker count whose marginal speed-up over the previous
/// accepted count is at least 1.15x and whose tasks finish within 1.6x of
/// each other. A count that fails ends the search: on a hybrid CPU the
/// slow cores show up as imbalance and the counts past them are dropped.
pub(crate) fn choose_workers(samples: &[WorkerSample]) -> usize {
    let mut chosen = (1, 1.0);
    for sample in samples {
        if sample.speedup / chosen.1 < 1.15 || sample.imbalance > 1.6 {
            break;
        }
        chosen = (sample.workers, sample.speedup);
    }
    chosen.0
}

/// Startup measurements for one pool, kept in memory only.
#[derive(Clone, Copy, Debug)]
pub(crate) struct PoolCost {
    pub dispatch_ns: u64,
    pub speedup: f64,
    pub imbalance: f64,
}

fn spin(iterations: u64) -> u64 {
    let mut value = 0x9E37_79B9_7F4A_7C15u64;
    for index in 0..iterations {
        value = std::hint::black_box(value.rotate_left(5) ^ index).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    }
    value
}

/// Iterations of `spin` that take about `target` on this core.
fn spin_iterations(target: std::time::Duration) -> u64 {
    const PROBE: u64 = 20_000;
    let start = std::time::Instant::now();
    std::hint::black_box(spin(PROBE));
    let per_iteration = start.elapsed().as_secs_f64() / PROBE as f64;
    ((target.as_secs_f64() / per_iteration.max(1e-10)) as u64).max(PROBE)
}

/// Median empty-scope dispatch cost and fixed-kernel speed-up on `workers`
/// tasks (the owner runs one). Stops sampling at `deadline`.
pub(crate) fn measure_pool(
    pool: &ThreadPool,
    workers: usize,
    iterations: u64,
    serial: std::time::Duration,
    deadline: std::time::Instant,
) -> PoolCost {
    use std::time::Instant;

    let mut dispatch = Vec::with_capacity(200);
    for _ in 0..200 {
        let start = Instant::now();
        pool.in_place_scope(|scope| {
            for _ in 1..workers {
                scope.spawn(|_| {});
            }
        });
        dispatch.push(start.elapsed().as_nanos() as u64);
        if dispatch.len() >= 20 && Instant::now() >= deadline {
            break;
        }
    }
    dispatch.sort_unstable();
    let dispatch_ns = dispatch[dispatch.len() / 2];

    let times: Vec<std::sync::atomic::AtomicU64> = (0..workers)
        .map(|_| std::sync::atomic::AtomicU64::new(0))
        .collect();
    let task = |index: usize| {
        let start = Instant::now();
        std::hint::black_box(spin(iterations));
        times[index].store(
            start.elapsed().as_nanos() as u64,
            std::sync::atomic::Ordering::Relaxed,
        );
    };
    let start = Instant::now();
    pool.in_place_scope(|scope| {
        let task = &task;
        for index in 1..workers {
            scope.spawn(move |_| task(index));
        }
        task(0);
    });
    let wall = start.elapsed();
    let times: Vec<u64> = times
        .iter()
        .map(|time| time.load(std::sync::atomic::Ordering::Relaxed).max(1))
        .collect();
    let slowest = *times.iter().max().unwrap() as f64;
    let fastest = *times.iter().min().unwrap() as f64;
    PoolCost {
        dispatch_ns,
        // `workers` tasks of fixed work, against doing all of them serially.
        speedup: serial.as_secs_f64() * workers as f64 / wall.as_secs_f64(),
        imbalance: slowest / fastest,
    }
}

/// Costs of an existing pool, measured within about 25 ms.
pub(crate) fn pool_cost(pool: &ThreadPool, workers: usize) -> PoolCost {
    use std::time::{Duration, Instant};

    let iterations = spin_iterations(Duration::from_micros(2_000));
    let begin = Instant::now();
    std::hint::black_box(spin(iterations));
    let serial = begin.elapsed();
    measure_pool(pool, workers, iterations, serial, Instant::now() + Duration::from_millis(25))
}

/// The worker counts calibration tries: 2, 4, 8, ... and `max_workers` itself,
/// so a limit that is not a power of two (6) is reached too.
fn calibration_counts(max_workers: usize) -> Vec<usize> {
    let mut counts: Vec<usize> = std::iter::successors(Some(2usize), |&count| count.checked_mul(2))
        .take_while(|&count| count < max_workers)
        .collect();
    if max_workers >= 2 {
        counts.push(max_workers);
    }
    counts
}

/// The worker count and pool costs to use, measured within `budget`.
pub(crate) fn calibrate(max_workers: usize, budget: std::time::Duration) -> (usize, PoolCost) {
    use rayon::ThreadPoolBuilder;
    use std::time::Instant;

    let start = Instant::now();
    let deadline = start + budget;
    let target = std::time::Duration::from_micros(2_000);
    let iterations = spin_iterations(target);
    let serial = {
        let begin = Instant::now();
        std::hint::black_box(spin(iterations));
        begin.elapsed()
    };
    let mut samples = Vec::new();
    let mut costs = Vec::new();
    for workers in calibration_counts(max_workers) {
        let Ok(pool) = ThreadPoolBuilder::new().num_threads(workers - 1).build() else {
            break;
        };
        let cost = measure_pool(&pool, workers, iterations, serial, deadline);
        samples.push(WorkerSample {
            workers,
            speedup: cost.speedup,
            imbalance: cost.imbalance,
        });
        costs.push(cost);
        if Instant::now() >= deadline {
            break;
        }
    }
    let chosen = choose_workers(&samples);
    let cost = costs
        .get(samples.iter().position(|sample| sample.workers == chosen).unwrap_or(usize::MAX))
        .copied()
        .unwrap_or(PoolCost {
            dispatch_ns: 0,
            speedup: 1.0,
            imbalance: 1.0,
        });
    (chosen, cost)
}

static OVERRIDE: std::sync::OnceLock<ThreadSetting> = std::sync::OnceLock::new();

/// `EGREGORIA_SIM_THREADS` and `--threads`: how many simulation threads.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThreadSetting {
    /// Exactly this many (1 is inline serial), with the controller choosing
    /// serial or parallel per kernel.
    Fixed(std::num::NonZeroUsize),
    /// Calibrate at startup and let the controller choose.
    Auto,
}

impl ThreadSetting {
    pub const ENV: &'static str = "EGREGORIA_SIM_THREADS";

    pub fn parse(text: &str) -> Result<Self, String> {
        let text = text.trim();
        if text.eq_ignore_ascii_case("auto") {
            return Ok(Self::Auto);
        }
        text.parse::<usize>()
            .ok()
            .and_then(std::num::NonZeroUsize::new)
            .map(Self::Fixed)
            .ok_or_else(|| format!("simulation threads must be auto or a positive count, got {text:?}"))
    }

    /// The command line's setting overrides the environment's.
    pub fn set_override(setting: Self) -> Result<(), String> {
        OVERRIDE
            .set(setting)
            .map_err(|_| "simulation threads were already set".to_string())
    }

    /// The command-line override, else the environment's, if any.
    pub fn configured() -> Result<Option<Self>, String> {
        match OVERRIDE.get() {
            Some(setting) => Ok(Some(*setting)),
            None => Self::from_env(),
        }
    }

    /// The environment's setting, if any. An invalid value is an error; the
    /// caller decides what to do with it (scenarios stop, the native app warns
    /// and uses `Auto`).
    pub fn from_env() -> Result<Option<Self>, String> {
        match std::env::var(Self::ENV) {
            Ok(text) => Self::parse(&text).map(Some),
            Err(std::env::VarError::NotPresent) => Ok(None),
            Err(error) => Err(format!("{}: {error}", Self::ENV)),
        }
    }
}

/// Items per chunk of every pooled pass. Chunks are cut by item count alone, so
/// the partition, the order outputs are merged in and the order effects are
/// tagged in never depend on the worker count, the policy or timing.
pub(crate) const CHUNK_ITEMS: usize = 64;

/// A batch of this many items or fewer is not offered to the pool: under about
/// two chunks there is nothing to balance, and the dispatch would cost more
/// than it saves. Separate from `CHUNK_ITEMS` so the partition can be finer
/// than the point where pooling starts to pay. Every mode takes the same path
/// for a batch of a given size, so this cannot make results depend on workers.
pub(crate) const MIN_POOLED_ITEMS: usize = 2 * CHUNK_ITEMS;

/// Whether the scheduler may hand kernels a pool. `Auto` is the adaptive
/// controller; the other two force a mode for tests and `--threads`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ParPolicy {
    #[default]
    Auto,
    Always,
    Never,
}

/// Run `run(chunk_index, chunk)` over consecutive `CHUNK_ITEMS` chunks of the
/// caller's ordered batch. Serial and pooled runs cut the same chunks and tag
/// effects with the same producer, so completion order is irrelevant: each
/// task owns its chunk until the join.
pub(crate) fn for_each_chunk<T: Send>(
    kernel: KernelCtx<'_>,
    items: &mut [T],
    run: impl Fn(usize, &mut [T]) + Send + Sync,
) {
    let mut tasks: Vec<_> = items.chunks_mut(CHUNK_ITEMS).collect();
    run_tasks(kernel, &mut tasks, |index, chunk| run(index, chunk));
}

/// `for_each_chunk` for read-only inputs: each chunk's output lands at its own
/// index and the caller merges `out[0..]` serially.
pub(crate) fn map_chunks<T: Sync, O: Send>(
    kernel: KernelCtx<'_>,
    items: &[T],
    run: impl Fn(usize, &[T]) -> O + Send + Sync,
) -> Vec<O> {
    map_chunks_of(kernel, CHUNK_ITEMS, items, run)
}

/// `map_chunks` with a chunk size fixed per region, for items that cost far
/// more than an entity step (a route search is milliseconds).
pub(crate) fn map_chunks_of<T: Sync, O: Send>(
    kernel: KernelCtx<'_>,
    chunk_items: usize,
    items: &[T],
    run: impl Fn(usize, &[T]) -> O + Send + Sync,
) -> Vec<O> {
    let mut out: Vec<Option<O>> = items.chunks(chunk_items).map(|_| None).collect();
    let mut tasks: Vec<_> = items.chunks(chunk_items).zip(out.iter_mut()).collect();
    run_tasks(kernel, &mut tasks, |index, (chunk, slot)| {
        **slot = Some(run(index, chunk));
    });
    out.into_iter().flatten().collect()
}

/// One task per element, in index order on the serial path. The owner runs
/// task 0 itself and the pool steals the rest.
fn run_tasks<T: Send>(
    kernel: KernelCtx<'_>,
    tasks: &mut [T],
    run: impl Fn(usize, &mut T) + Send + Sync,
) {
    let mut tasks = tasks.iter_mut().enumerate();
    let KernelCtx::Pool(pool) = kernel else {
        for (index, task) in tasks {
            let _producer = super::par_command_buffer::enter_chunk(index);
            run(index, task);
        }
        return;
    };
    let Some((first, local)) = tasks.next() else {
        return;
    };
    // Start workers from the owner thread and keep a partition local. This
    // avoids handing the whole dispatch off before any work can begin.
    pool.in_place_scope(|scope| {
        let run = &run;
        for (index, task) in tasks {
            scope.spawn(move |_| {
                let _producer = super::par_command_buffer::enter_chunk(index);
                run(index, task)
            });
        }
        let _producer = super::par_command_buffer::enter_chunk(first);
        run(first, local);
    });
}

#[cfg(test)]
mod tests {
    use super::{
        adaptive, calibration_counts, choose_workers, for_each_chunk, map_chunks, Adaptive, KernelCtx, KernelRun,
        ThreadSetting, WorkerSample, CHUNK_ITEMS,
    };
    use crate::tests::TestCtx;
    use crate::world::{VehicleEnt, VehicleID};
    use crate::ParCommandBuffer;
    use rayon::ThreadPoolBuilder;
    use slotmapd::HopSlotMap;
    use std::time::Duration;

    const ITEMS: usize = CHUNK_ITEMS * 9 + 5;

    fn ids() -> [VehicleID; 3] {
        let mut ids = HopSlotMap::<VehicleID, ()>::with_key();
        [ids.insert(()), ids.insert(()), ids.insert(())]
    }

    /// Every chunk enqueues callbacks for the same few entities, then the
    /// buffer is applied. Returns the order they ran in: (entity, chunk, item).
    fn applied_order(
        kernel: KernelCtx<'_>,
        delay: impl Fn(usize) -> Duration + Sync,
    ) -> Vec<(usize, usize, usize)> {
        let ids = ids();
        let mut sim = TestCtx::new().g;
        sim.insert(Vec::<(usize, usize, usize)>::new());
        let mut items: Vec<usize> = (0..ITEMS).collect();
        {
            let buffer = sim.read::<ParCommandBuffer<VehicleEnt>>();
            let buffer = &*buffer;
            for_each_chunk(kernel, &mut items, |chunk, items| {
                std::thread::sleep(delay(chunk));
                for &item in items.iter().step_by(7) {
                    let which = item % ids.len();
                    buffer.exec_on(ids[which], move |trace: &mut Vec<_>| {
                        trace.push((which, chunk, item))
                    });
                }
            });
        }
        sim.apply_commands([]);
        let order = sim.read::<Vec<(usize, usize, usize)>>().clone();
        order
    }

    #[test]
    fn scale_s6_effects_apply_in_chunk_order_for_shuffled_completion() {
        let serial = applied_order(KernelCtx::Serial, |_| Duration::ZERO);
        assert!(!serial.is_empty());
        // Per entity: chunks ascend, and items ascend within a chunk.
        let mut by_entity = [Vec::new(), Vec::new(), Vec::new()];
        for &(which, chunk, item) in &serial {
            by_entity[which].push((chunk, item));
        }
        for trace in &by_entity {
            assert!(trace.windows(2).all(|pair| pair[0] < pair[1]));
        }
        let chunks = ITEMS.div_ceil(CHUNK_ITEMS);
        let patterns: [&(dyn Fn(usize) -> Duration + Sync); 3] = [
            // Later chunks finish first.
            &|chunk| Duration::from_millis(2 * (chunks - chunk) as u64),
            // The owner's chunk finishes last.
            &|chunk| Duration::from_millis(if chunk == 0 { 30 } else { 0 }),
            &|chunk| Duration::from_millis((chunk * 7 % 5) as u64 * 3),
        ];
        for workers in [2, 3, 8] {
            let pool = ThreadPoolBuilder::new().num_threads(workers).build().unwrap();
            for delay in patterns {
                assert_eq!(applied_order(KernelCtx::Pool(&pool), delay), serial, "{workers}");
            }
        }
    }

    #[test]
    fn scale_s6_chunks_are_cut_by_item_count_for_every_worker_count() {
        let items: Vec<usize> = (0..ITEMS).collect();
        let cuts = |kernel: KernelCtx<'_>| {
            map_chunks(kernel, &items, |index, chunk| (index, chunk[0], chunk.len()))
        };
        let serial = cuts(KernelCtx::Serial);
        assert_eq!(serial.len(), ITEMS.div_ceil(CHUNK_ITEMS));
        assert_eq!(serial[1], (1, CHUNK_ITEMS, CHUNK_ITEMS));
        assert_eq!(serial.last().unwrap().2, ITEMS % CHUNK_ITEMS);
        for workers in [1, 2, 3, 5, 8, 16] {
            let pool = ThreadPoolBuilder::new().num_threads(workers).build().unwrap();
            assert_eq!(cuts(KernelCtx::Pool(&pool)), serial, "{workers}");
        }
    }

    const DISPATCH_NS: u64 = 50_000;
    const SPEEDUP: f64 = 4.0;

    fn controller() -> Adaptive {
        Adaptive::new(DISPATCH_NS).with_agents_floor(0)
    }

    /// Drive the controller with a cost model instead of a clock: `cost_ns`
    /// is the serial cost per item on each tick and `speedup` is what a pooled
    /// run really gets, whatever the calibration measured. Returns the mode
    /// per tick.
    fn drive(
        controller: &mut Adaptive,
        ticks: usize,
        items: usize,
        agents: usize,
        speedup: f64,
        cost_ns: impl Fn(usize) -> f64,
    ) -> Vec<bool> {
        (0..ticks)
            .map(|tick| {
                let parallel = controller.decide("kernel", agents);
                let serial = items as f64 * cost_ns(tick);
                let run = if parallel {
                    let elapsed = DISPATCH_NS as f64 + serial / speedup;
                    (KernelRun::parallel(items), elapsed)
                } else {
                    (KernelRun::serial(items), serial)
                };
                controller.observe("kernel", &run.0, run.1 as u64);
                parallel
            })
            .collect()
    }

    /// A pooled kernel runs one serial probe tick now and then; fold those
    /// single ticks back into the mode they interrupt.
    fn without_probes(modes: &[bool]) -> Vec<bool> {
        let mut out = modes.to_vec();
        for index in 1..modes.len().saturating_sub(1) {
            if !modes[index] && modes[index - 1] && modes[index + 1] {
                out[index] = true;
            }
        }
        out
    }

    fn switches(modes: &[bool]) -> usize {
        modes.windows(2).filter(|pair| pair[0] != pair[1]).count()
    }

    #[test]
    fn scale_s6_controller_keeps_cheap_kernels_serial_and_moves_costly_ones_after_dwell() {
        let enter = adaptive::K * DISPATCH_NS as f64;
        let mut cheap = controller();
        // 1,000 items at 0.3 of the entry cost per tick.
        let modes = drive(&mut cheap, 100, 1_000, 20_000, SPEEDUP, |_| 0.3 * enter / 1_000.0);
        assert!(modes.iter().all(|&parallel| !parallel));

        let mut costly = controller();
        let modes = drive(&mut costly, 100, 1_000, 20_000, SPEEDUP, |_| 4.0 * enter / 1_000.0);
        let modes = without_probes(&modes);
        // The first tick has no estimate, then the mode waits out its dwell.
        let first_parallel = modes.iter().position(|&parallel| parallel).unwrap();
        assert_eq!(first_parallel, adaptive::MIN_DWELL as usize);
        assert_eq!(switches(&modes), 1);
    }

    #[test]
    fn scale_s6_controller_does_not_flap_inside_the_hysteresis_band() {
        let enter = adaptive::K * DISPATCH_NS as f64;
        // Serial cost wobbles between 0.8 and 1.2 times the entry threshold.
        let wobble = |tick: usize| enter * if tick % 2 == 0 { 0.8 } else { 1.2 } / 1_000.0;
        let mut controller = controller();
        let modes = drive(&mut controller, 400, 1_000, 20_000, SPEEDUP, wobble);
        let modes = without_probes(&modes);
        assert!(switches(&modes) <= 2, "{} switches", switches(&modes));

        // A kernel that ran parallel and settles at 0.8 of entry stays there.
        let mut controller = self::controller();
        drive(&mut controller, 20, 1_000, 20_000, SPEEDUP, |_| 3.0 * enter / 1_000.0);
        let modes = drive(&mut controller, 200, 1_000, 20_000, SPEEDUP, |_| 0.8 * enter / 1_000.0);
        assert!(without_probes(&modes).iter().skip(40).all(|&parallel| parallel));
        // Where a pooled run is no faster than serial (cost under dispatch / (1 - 1 / 4)) it leaves.
        let modes = drive(&mut controller, 300, 1_000, 20_000, SPEEDUP, |_| 0.1 * enter / 1_000.0);
        assert!(modes.last() == Some(&false));
    }

    #[test]
    fn scale_s6_controller_leaves_pooled_when_serial_beats_the_real_speedup() {
        let enter = adaptive::K * DISPATCH_NS as f64;
        // The kernel really gets 1.5x, far from the 4x of an ideal spin.
        let mut controller = controller();
        drive(&mut controller, 30, 1_000, 20_000, 1.5, |_| 4.0 * enter / 1_000.0);
        assert!(controller.decide("kernel", 20_000));
        // Serial costs 2 dispatches: pooled is 2.33, so serial wins.
        let cost = |_| 2.0 * DISPATCH_NS as f64 / 1_000.0;
        let modes = drive(&mut controller, 300, 1_000, 20_000, 1.5, cost);
        let modes = without_probes(&modes);
        assert!(modes.iter().skip(100).all(|&parallel| !parallel), "still pooled");
    }

    #[test]
    fn scale_s6_controller_does_not_flap_while_pooled_stays_ahead() {
        let enter = adaptive::K * DISPATCH_NS as f64;
        // Cost 10 dispatches serial, 3.5 pooled: pooled stays ahead throughout.
        let mut controller = controller();
        let modes = drive(&mut controller, 400, 1_000, 20_000, 4.0, |_| 1.25 * enter / 1_000.0);
        let modes = without_probes(&modes);
        assert!(switches(&modes) <= 1, "{} switches", switches(&modes));
        assert!(modes.last() == Some(&true));
    }

    #[test]
    fn scale_s6_controller_retries_a_kernel_that_lost_to_serial_only_rarely() {
        let enter = adaptive::K * DISPATCH_NS as f64;
        // Pooled is slower than serial at every cost: 0.8x.
        let mut controller = controller();
        let modes = drive(&mut controller, 1_000, 1_000, 20_000, 0.8, |_| 1.25 * enter / 1_000.0);
        let pooled = modes.iter().filter(|&&parallel| parallel).count();
        assert!(pooled * 20 < modes.len(), "pooled {pooled} of {} ticks", modes.len());
    }

    #[test]
    fn scale_s6_controller_holds_every_mode_for_the_minimum_dwell() {
        let enter = adaptive::K * DISPATCH_NS as f64;
        // Cost alternates far above and far below the threshold each tick.
        let swing = |tick: usize| enter * if tick % 2 == 0 { 20.0 } else { 0.01 } / 1_000.0;
        let mut controller = controller();
        let modes = drive(&mut controller, 300, 1_000, 20_000, SPEEDUP, swing);
        let modes = without_probes(&modes);
        let mut run = 0;
        for pair in modes.windows(2) {
            run += 1;
            if pair[0] != pair[1] {
                assert!(run >= adaptive::MIN_DWELL as usize, "mode held {run} ticks");
                run = 0;
            }
        }
    }

    #[test]
    fn scale_s6_controller_stays_serial_below_the_agent_floor() {
        let enter = adaptive::K * DISPATCH_NS as f64;
        let mut controller = Adaptive::new(DISPATCH_NS);
        let costly = |_| 50.0 * enter / 1_000.0;
        let modes = drive(&mut controller, 50, 1_000, adaptive::AGENTS_FLOOR - 1, SPEEDUP, costly);
        assert!(modes.iter().all(|&parallel| !parallel));
        let modes = drive(&mut controller, 50, 1_000, adaptive::AGENTS_FLOOR, SPEEDUP, costly);
        assert!(modes.last() == Some(&true));
        // Dropping under the floor leaves at once, without waiting out a dwell.
        let modes = drive(&mut controller, 1, 1_000, adaptive::AGENTS_FLOOR - 1, SPEEDUP, costly);
        assert_eq!(modes, [false]);
    }

    #[test]
    #[cfg(debug_assertions)]
    #[should_panic(expected = "do not nest")]
    fn scale_s6_nested_chunk_passes_are_rejected() {
        let _outer = crate::utils::par_command_buffer::enter_chunk(0);
        let _inner = crate::utils::par_command_buffer::enter_chunk(1);
    }

    #[test]
    fn scale_s6_calibration_drops_slow_cores_and_flat_scaling() {
        let sample = |workers, speedup, imbalance| WorkerSample {
            workers,
            speedup,
            imbalance,
        };
        // Clean scaling up to a diminishing step.
        let samples = [
            sample(2, 1.9, 1.1),
            sample(4, 3.4, 1.2),
            sample(8, 4.1, 1.3),
            sample(16, 4.3, 1.3),
        ];
        assert_eq!(choose_workers(&samples), 8);
        // Efficiency cores: eight tasks finish far apart.
        let hybrid = [sample(2, 1.9, 1.1), sample(4, 3.5, 1.2), sample(8, 5.0, 2.0)];
        assert_eq!(choose_workers(&hybrid), 4);
        assert_eq!(choose_workers(&[sample(2, 1.05, 1.0)]), 1);
        assert_eq!(choose_workers(&[]), 1);
    }

    #[test]
    fn scale_s6_calibration_tries_every_doubling_and_the_limit() {
        assert_eq!(calibration_counts(0), Vec::<usize>::new());
        assert_eq!(calibration_counts(1), Vec::<usize>::new());
        assert_eq!(calibration_counts(2), [2]);
        assert_eq!(calibration_counts(6), [2, 4, 6]);
        assert_eq!(calibration_counts(8), [2, 4, 8]);
        assert_eq!(calibration_counts(14), [2, 4, 8, 14]);
    }

    #[test]
    fn scale_s6_thread_setting_parses_counts_and_auto() {
        assert_eq!(ThreadSetting::parse("auto"), Ok(ThreadSetting::Auto));
        assert_eq!(ThreadSetting::parse(" AUTO "), Ok(ThreadSetting::Auto));
        assert_eq!(
            ThreadSetting::parse("1"),
            Ok(ThreadSetting::Fixed(std::num::NonZeroUsize::MIN))
        );
        assert!(ThreadSetting::parse("0").is_err());
        assert!(ThreadSetting::parse("-3").is_err());
        assert!(ThreadSetting::parse("many").is_err());
    }
}
