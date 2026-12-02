use std::collections::{BTreeMap, BTreeSet, VecDeque};

use super::{Completeness, ObservedInterval, Resolution, Sample};

pub const TICKS_PER_MINUTE: u64 = prototypes::TICKS_PER_MINUTE;
pub const COMPLETED_MINUTES: u64 = 10;

/// An executor may schedule these chunks on any worker. Capacities belong
/// to the logical chunk and resolution, and are never replenished by a worker.
pub const LOGICAL_CHUNKS: u16 = 64;
pub const fn logical_chunk(stable_key: u64) -> u16 {
    (stable_key % LOGICAL_CHUNKS as u64) as u16
}

/// Initial capture credits per source, logical chunk, tick and resolution.
/// Each producer passes descriptor/payload work in the unit it actually visits.
pub const fn capture_credits(resolution: Resolution) -> u32 {
    match resolution {
        Resolution::Coarse => 256,
        Resolution::Numeric => 512,
        Resolution::Items => 256,
    }
}

/// Stable event order comes from the source rather than worker scheduling.
/// The owner and traversal keys include the generation where applicable.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct EventId {
    pub source: u16,
    pub scope: u64,
    pub tick: u64,
    pub owner: u64,
    pub traversal: u64,
    pub substep: u32,
    pub discriminator: u16,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct ItemEventId {
    pub event: EventId,
    pub fragment: u64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GrantLoss {
    WorkLimit,
    ConflictingDuplicate,
    SumOverflow,
}

pub struct CaptureGrant<I, T> {
    remaining: u32,
    overflow: bool,
    rows: Vec<(I, T)>,
}

impl<I: Ord, T: Eq> CaptureGrant<I, T> {
    pub fn new(credits: u32) -> Self {
        Self {
            remaining: credits,
            overflow: false,
            rows: Vec::new(),
        }
    }

    /// The caller can stop observing as soon as the grant first overflows.
    pub fn push(&mut self, work: u32, id: I, value: T) -> bool {
        let work = work.max(1);
        if self.overflow || work > self.remaining {
            self.overflow = true;
            return false;
        }
        self.remaining -= work;
        self.rows.push((id, value));
        true
    }

    pub fn seal(mut self) -> Result<Vec<(I, T)>, GrantLoss> {
        if self.overflow {
            return Err(GrantLoss::WorkLimit);
        }
        self.rows.sort_unstable_by(|a, b| a.0.cmp(&b.0));
        if self
            .rows
            .windows(2)
            .any(|pair| pair[0].0 == pair[1].0 && pair[0].1 != pair[1].1)
        {
            return Err(GrantLoss::ConflictingDuplicate);
        }
        self.rows.dedup();
        Ok(self.rows)
    }
}

/// Fixed-point sample totals for weighted reductions across buckets and LODs.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FixedSum {
    pub numerator: i64,
    pub denominator: u64,
}

impl FixedSum {
    pub fn checked_merge(self, other: Self) -> Result<Self, GrantLoss> {
        Ok(Self {
            numerator: self
                .numerator
                .checked_add(other.numerator)
                .ok_or(GrantLoss::SumOverflow)?,
            denominator: self
                .denominator
                .checked_add(other.denominator)
                .ok_or(GrantLoss::SumOverflow)?,
        })
    }
}

/// Categories are ranked by stable item ID. A caller supplies an independent
/// known total and only calls this for a completely verified breakdown.
pub fn item_categories<I: Ord>(
    items: BTreeMap<I, u64>,
    known_total: u64,
    max_categories: usize,
) -> Option<(Vec<(I, u64)>, u64)> {
    let residual = items
        .values()
        .try_fold(known_total, |units, &item| units.checked_sub(item))?;
    if residual != 0 {
        return None;
    }
    let mut other = known_total;
    let visible = items
        .into_iter()
        .take(max_categories)
        .map(|(id, units)| {
            other -= units;
            (id, units)
        })
        .collect();
    Some((visible, other))
}

struct Minute<K, V> {
    number: u64,
    covered: bool,
    source_gap: bool,
    gaps: BTreeSet<K>,
    values: BTreeMap<K, V>,
}

impl<K, V> Minute<K, V> {
    fn new(number: u64) -> Self {
        Self {
            number,
            covered: false,
            source_gap: false,
            gaps: BTreeSet::new(),
            values: BTreeMap::new(),
        }
    }
}

/// Sparse capture storage for one source and resolution. Delivery cursors
/// never add history gaps. The producer explicitly certifies source coverage
/// and records gaps before the minute is closed.
pub struct MinuteHistory<K, V> {
    first_full: u64,
    gap_capacity: usize,
    current: Minute<K, V>,
    completed: VecDeque<Minute<K, V>>,
}

impl<K: Ord, V> MinuteHistory<K, V> {
    pub fn new(start_tick: u64, gap_capacity: usize) -> Self {
        Self {
            first_full: start_tick.div_ceil(TICKS_PER_MINUTE),
            gap_capacity,
            current: Minute::new(start_tick / TICKS_PER_MINUTE),
            completed: VecDeque::new(),
        }
    }

    pub fn advance(&mut self, elapsed_tick: u64) {
        let number = elapsed_tick / TICKS_PER_MINUTE;
        if number <= self.current.number {
            return;
        }
        let cutoff = number.saturating_sub(COMPLETED_MINUTES);
        self.completed.retain(|minute| minute.number >= cutoff);
        let old = std::mem::replace(&mut self.current, Minute::new(number));
        // Skipped minutes are absent and therefore missing.
        if old.number >= cutoff && old.number >= self.first_full {
            self.completed.push_back(old);
        }
    }

    pub fn prove_current_coverage(&mut self) {
        self.current.covered = true;
    }

    pub fn set_current_value(&mut self, key: K, value: V) {
        self.current.values.insert(key, value);
    }

    /// An unknown key scope or a saturated gap table degrades the resolution
    /// for the whole source and keeps all retained values hidden.
    pub fn mark_current_gap(&mut self, key: Option<K>) {
        if self.current.source_gap {
            return;
        }
        if let Some(key) = key {
            if self.current.gaps.contains(&key) {
                return;
            }
            if self.current.gaps.len() < self.gap_capacity {
                self.current.gaps.insert(key);
                return;
            }
        }
        self.current.source_gap = true;
    }

    pub fn completed_through(&self) -> u64 {
        self.current.number * TICKS_PER_MINUTE
    }

    /// `valid_since` is None for an invalid key, otherwise its elapsed tick
    /// of creation or last revision.
    pub fn sample(&self, minute: u64, key: &K, valid_since: Option<u64>) -> Sample<&V> {
        let Some(valid_since) = valid_since else {
            return Sample::InvalidKey;
        };
        if minute < valid_since.div_ceil(TICKS_PER_MINUTE) {
            return Sample::Missing;
        }
        let Some(row) = self.completed.iter().find(|row| row.number == minute) else {
            return Sample::Missing;
        };
        if !row.covered || row.source_gap || row.gaps.contains(key) {
            Sample::Missing
        } else {
            row.values
                .get(key)
                .map_or(Sample::CoveredZero, Sample::Covered)
        }
    }

    pub fn interval(
        &self,
        key: &K,
        valid_since: Option<u64>,
        resolution: Resolution,
    ) -> ObservedInterval {
        let end = self.current.number;
        let start = end
            .saturating_sub(COMPLETED_MINUTES)
            .max(self.first_full)
            .max(valid_since.unwrap_or(0).div_ceil(TICKS_PER_MINUTE))
            .min(end);
        let complete = start < end
            && (start..end).all(|minute| {
                matches!(
                    self.sample(minute, key, valid_since),
                    Sample::Covered(_) | Sample::CoveredZero
                )
            });
        ObservedInterval {
            start_tick: start * TICKS_PER_MINUTE,
            end_tick: self.completed_through(),
            resolution,
            completeness: if complete {
                Completeness::Complete
            } else {
                Completeness::Partial
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::info_views::{ChangeJournal, JournalRead};

    #[test]
    fn p12_obs_logical_grants_drop_whole_scopes_and_keep_stable_item_remainder() {
        let events = [(11, 1), (12, 4), (11, 1), (13, 9), (24, 2), (25, 3)];
        for workers in [1, 4, 8] {
            let capture = |events: &[(u64, u64)]| {
                let mut grants: Vec<_> =
                    (0..LOGICAL_CHUNKS).map(|_| CaptureGrant::new(4)).collect();
                for worker in 0..workers {
                    for &(id, units) in events {
                        let chunk = logical_chunk(id % 2);
                        if chunk % workers == worker {
                            grants[usize::from(chunk)].push(1, id, units);
                        }
                    }
                }
                grants
                    .into_iter()
                    .take(2)
                    .map(CaptureGrant::seal)
                    .collect::<Vec<_>>()
            };
            let mut shuffled = events;
            shuffled.reverse();
            assert_eq!(capture(&events), capture(&shuffled));
            assert_eq!(
                capture(&events),
                [
                    Ok(vec![(12, 4), (24, 2)]),
                    Ok(vec![(11, 1), (13, 9), (25, 3)])
                ]
            );
        }

        for resolution in [Resolution::Coarse, Resolution::Numeric, Resolution::Items] {
            let credits = capture_credits(resolution);
            for order in [[1, 2], [2, 1]] {
                let mut grant = CaptureGrant::new(credits);
                assert!(grant.push(credits, order[0], 9));
                assert!(!grant.push(1, order[1], 3));
                assert_eq!(grant.seal(), Err(GrantLoss::WorkLimit));
            }
        }
        let mut tied = CaptureGrant::new(2);
        tied.push(1, 7, 1);
        tied.push(1, 7, 2);
        assert_eq!(tied.seal(), Err(GrantLoss::ConflictingDuplicate));
        let items = BTreeMap::from([(41, 5), (11, 3), (18, 7)]);
        assert_eq!(
            item_categories(items.clone(), 15, 2),
            Some((vec![(11, 3), (18, 7)], 5))
        );
        assert_eq!(item_categories(items, 16, 2), None);
    }

    #[test]
    fn p12_obs_mixed_capture_preserves_numeric_coverage_and_item_remainder() {
        use Resolution::{Coarse, Items, Numeric};
        let trace = [
            (Coarse, 1, 21, 100, 256),
            (Coarse, 1, 22, 200, 1),
            (Coarse, 7, 23, 3, 1),
            (Numeric, 1, 41, 5, 1),
            (Numeric, 1, 42, 17, 1),
            (Numeric, 1, 41, 5, 1),
            (Items, 1, 41, 5, 1),
            (Items, 1, 11, 3, 1),
            (Items, 1, 18, 7, 1),
        ];
        for (workers, shift) in [(1, 0), (4, 3), (8, 6)] {
            let mut scheduled = trace;
            scheduled.rotate_left(shift);
            if workers > 1 {
                scheduled.reverse();
            }
            let mut grants = BTreeMap::new();
            for worker in (0..workers).rev() {
                for (resolution, scope, id, units, work) in scheduled {
                    let chunk = logical_chunk(scope);
                    if chunk % workers == worker {
                        grants
                            .entry((resolution, scope))
                            .or_insert_with(|| CaptureGrant::new(capture_credits(resolution)))
                            .push(work, id, units);
                    }
                }
            }

            let mut histories = BTreeMap::new();
            for ((resolution, scope), grant) in grants {
                let history = histories
                    .entry(resolution)
                    .or_insert_with(|| MinuteHistory::new(0, 4));
                history.prove_current_coverage();
                match grant.seal() {
                    Ok(rows) => history.set_current_value(scope, rows),
                    Err(GrantLoss::WorkLimit) => history.mark_current_gap(Some(scope)),
                    Err(reason) => panic!("unexpected grant loss: {reason:?}"),
                }
            }
            for history in histories.values_mut() {
                history.advance(TICKS_PER_MINUTE);
            }
            assert_eq!(histories[&Coarse].sample(0, &1, Some(0)), Sample::Missing);
            assert_eq!(
                histories[&Coarse].sample(0, &7, Some(0)),
                Sample::Covered(&vec![(23, 3)])
            );
            for (resolution, completeness) in [
                (Coarse, Completeness::Partial),
                (Numeric, Completeness::Complete),
                (Items, Completeness::Complete),
            ] {
                assert_eq!(
                    histories[&resolution]
                        .interval(&1, Some(0), resolution)
                        .completeness,
                    completeness
                );
            }
            let Sample::Covered(numeric) = histories[&Numeric].sample(0, &1, Some(0)) else {
                panic!("numeric coverage was lost with coarse data");
            };
            assert_eq!(numeric, &[(41, 5), (42, 17)]);
            assert_eq!(numeric.iter().map(|(_, units)| units).sum::<u64>(), 22);
            let Sample::Covered(items) = histories[&Items].sample(0, &1, Some(0)) else {
                panic!("item coverage was lost with coarse data");
            };
            assert_eq!(
                item_categories(items.iter().copied().collect(), 15, 2),
                Some((vec![(11, 3), (18, 7)], 5))
            );
        }
    }

    #[test]
    fn p12_obs_journal_reseed_is_independent_of_history_gap_expiry() {
        let mut journal = ChangeJournal::new(1);
        let mut detail = MinuteHistory::new(50, 1);
        let mut coarse = MinuteHistory::<u32, u64>::new(50, 1);
        detail.prove_current_coverage();
        detail.advance(100);
        coarse.advance(100);
        assert_eq!(detail.sample(0, &9, Some(0)), Sample::Missing);
        detail.prove_current_coverage();
        detail.set_current_value(9, 17);
        journal.publish(9);
        journal.publish(10);
        assert!(matches!(
            journal.read_after(0),
            JournalRead::Reseed { through: 2 }
        ));
        let JournalRead::Changes(mut rows) = journal.read_after(1) else {
            panic!("current journal cursor should resume");
        };
        assert_eq!(rows.next(), Some(&(2, 10)));
        detail.advance(200);
        assert_eq!(detail.sample(1, &9, Some(50)), Sample::Covered(&17));
        assert_eq!(detail.sample(1, &10, Some(50)), Sample::CoveredZero);
        assert_eq!(detail.sample(1, &10, None), Sample::InvalidKey);
        coarse.advance(200);
        detail.prove_current_coverage();
        coarse.prove_current_coverage();
        detail.mark_current_gap(Some(9));
        detail.set_current_value(9, 23);
        detail.advance(300);
        coarse.advance(300);
        assert_eq!(detail.sample(2, &9, Some(50)), Sample::Missing);
        assert_eq!(detail.sample(2, &10, Some(50)), Sample::CoveredZero);
        assert_eq!(coarse.sample(2, &9, Some(50)), Sample::CoveredZero);
        for minute in 3..13 {
            detail.prove_current_coverage();
            detail.advance((minute + 1) * 100);
            let coverage = detail
                .interval(&9, Some(50), Resolution::Numeric)
                .completeness;
            assert_eq!(
                coverage,
                if minute == 12 {
                    Completeness::Complete
                } else {
                    Completeness::Partial
                }
            );
        }
    }
}
