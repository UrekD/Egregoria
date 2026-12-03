use crate::map::IntersectionID;
use serde::Serialize;

#[derive(Clone, Copy, Debug, Default, Serialize)]
pub struct JunctionWork {
    pub entry_decisions: u64,
    pub neighbour_candidates: u64,
    pub grant_probes: u64,
    pub queries: u64,
    pub capped_queries: u64,
}

impl JunctionWork {
    pub fn units(self) -> u64 {
        self.entry_decisions + self.neighbour_candidates + self.grant_probes
    }
}

#[cfg(feature = "junction-work")]
mod counters {
    use super::*;
    use std::cell::RefCell;
    use std::collections::BTreeSet;

    struct Measurement {
        junctions: BTreeSet<IntersectionID>,
        work: JunctionWork,
    }

    thread_local! {
        static MEASUREMENT: RefCell<Option<Measurement>> = const { RefCell::new(None) };
    }

    pub(super) fn begin(junctions: &[IntersectionID]) {
        MEASUREMENT.replace(Some(Measurement {
            junctions: junctions.iter().copied().collect(),
            work: JunctionWork::default(),
        }));
    }

    pub(super) fn finish() -> Option<JunctionWork> {
        MEASUREMENT.take().map(|measurement| measurement.work)
    }

    pub(crate) fn watches(junction: Option<IntersectionID>) -> bool {
        MEASUREMENT.with_borrow(|measurement| measurement.as_ref().is_some_and(|measurement| {
            measurement.junctions.is_empty()
                || junction.is_some_and(|id| measurement.junctions.contains(&id))
        }))
    }

    pub(crate) fn record(update: impl FnOnce(&mut JunctionWork)) {
        MEASUREMENT.with_borrow_mut(|measurement| {
            if let Some(measurement) = measurement {
                update(&mut measurement.work);
            }
        });
    }

    pub(crate) fn query(capped: bool) {
        record(|work| {
            work.queries += 1;
            work.capped_queries += u64::from(capped);
        });
    }
}

#[cfg(feature = "junction-work")]
pub(crate) use counters::{query, record, watches};

/// Measure the calling thread's scheduled simulation work at the given junctions.
/// An empty list measures the full simulation. The benchmark runs one worker.
pub fn begin(_junctions: &[IntersectionID]) {
    #[cfg(feature = "junction-work")]
    counters::begin(_junctions);
}

pub fn finish() -> Option<JunctionWork> {
    #[cfg(feature = "junction-work")]
    return counters::finish();
    #[cfg(not(feature = "junction-work"))]
    None
}
