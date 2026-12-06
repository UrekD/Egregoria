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

/// Partition the caller's ordered batch at fixed offsets for every pool size.
/// Completion order is irrelevant: each task owns its chunk until the join.
pub(crate) fn for_each_chunk<T: Send>(
    pool: &ThreadPool,
    items: &mut [T],
    chunk_size: usize,
    run: impl Fn(&mut [T]) + Send + Sync,
) {
    let mut chunks = items.chunks_mut(chunk_size);
    let Some(local) = chunks.next() else {
        return;
    };
    // Start workers from the owner thread and keep a partition local. This
    // avoids handing the whole dispatch off before any work can begin.
    pool.in_place_scope(|scope| {
        let run = &run;
        for chunk in chunks {
            scope.spawn(move |_| run(chunk));
        }
        run(local);
    });
}
