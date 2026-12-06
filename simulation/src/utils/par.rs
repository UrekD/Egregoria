use rayon::ThreadPool;
use serde::Serialize;
use std::time::Duration;

#[derive(Clone, Copy)]
pub(crate) enum KernelCtx<'a> {
    Serial,
    Pool(&'a ThreadPool),
}

pub(crate) enum KernelRun {
    Serial,
    Fallback,
    Parallel {
        items: usize,
        driving_cache_prime: Option<Duration>,
    },
}

impl KernelRun {
    pub(crate) fn parallel(items: usize) -> Self {
        Self::Parallel {
            items,
            driving_cache_prime: None,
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
            KernelRun::Serial => self.serial_runs += 1,
            KernelRun::Fallback => self.fallback_runs += 1,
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

/// Items per chunk of every pooled pass. Chunks are cut by item count alone, so
/// the partition, the order outputs are merged in and the order effects are
/// tagged in never depend on the worker count, the policy or timing.
pub(crate) const CHUNK_ITEMS: usize = 256;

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
    let mut out: Vec<Option<O>> = items.chunks(CHUNK_ITEMS).map(|_| None).collect();
    let mut tasks: Vec<_> = items.chunks(CHUNK_ITEMS).zip(out.iter_mut()).collect();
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
    use super::{for_each_chunk, map_chunks, KernelCtx, CHUNK_ITEMS};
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
}
