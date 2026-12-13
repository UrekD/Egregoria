pub mod fields;
pub mod freight;
pub mod history;
pub mod traffic;

use std::collections::VecDeque;
use std::sync::atomic::{AtomicU64, Ordering};

use geom::Vec3;

use crate::map::Traversable;
use crate::AnyEntity;

pub const TRAFFIC_SHARD_TICKS: u64 = 10;

/// An identity for a live world. Neither this nor a publication stamp is persisted.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct WorldToken {
    pub map_identity: u64,
    pub world_epoch: u64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct ViewStamp {
    pub map_identity: u64,
    pub world_epoch: u64,
    pub source_epoch: u64,
    /// Walking/geometry generation and driving-policy generation.
    pub topology_revision: (u64, u64),
    pub elapsed_tick: u64,
    pub publication_seq: u64,
    pub edit_seq: u64,
}

impl ViewStamp {
    pub fn world(self) -> WorldToken {
        WorldToken {
            map_identity: self.map_identity,
            world_epoch: self.world_epoch,
        }
    }

    pub fn boundary(self) -> BoundaryStamp {
        BoundaryStamp {
            source_epoch: self.source_epoch,
            elapsed_tick: self.elapsed_tick,
            edit_seq: self.edit_seq,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct BoundaryStamp {
    pub source_epoch: u64,
    pub elapsed_tick: u64,
    pub edit_seq: u64,
}

impl BoundaryStamp {
    pub fn covers(self, prior: Self) -> bool {
        self.source_epoch == prior.source_epoch
            && self.elapsed_tick >= prior.elapsed_tick
            && self.edit_seq >= prior.edit_seq
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Resolution {
    Coarse,
    Numeric,
    Items,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Completeness {
    Complete,
    Partial,
}

/// Half-open interval on the Budget elapsed clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ObservedInterval {
    pub start_tick: u64,
    pub end_tick: u64,
    pub resolution: Resolution,
    pub completeness: Completeness,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReadStatus {
    Loading,
    Partial {
        reason: PartialReason,
        scope: Resolution,
    },
    Ready,
    Unavailable(UnavailableReason),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PartialReason {
    WorkLimit,
    MissingCoverage,
    WarmingUp,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UnavailableReason {
    Disabled,
    Unsupported,
    InvalidKey,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sample<T> {
    Covered(T),
    CoveredZero,
    Missing,
    InvalidKey,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CursorPosition {
    Key(u64),
    CellSlot { cell: [i32; 3], slot: u32 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ReadCursor {
    pub stamp: ViewStamp,
    pub position: CursorPosition,
}

pub struct ReadPage<T> {
    pub stamp: ViewStamp,
    pub rows: Vec<T>,
    pub cursor: Option<ReadCursor>,
    pub status: ReadStatus,
    pub work: Work,
}

impl<T> ReadPage<T> {
    pub fn pending(stamp: ViewStamp, unavailable: Option<UnavailableReason>) -> Self {
        Self {
            stamp,
            rows: Vec::new(),
            cursor: None,
            status: unavailable.map_or(ReadStatus::Loading, ReadStatus::Unavailable),
            work: Work::default(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum WorkKind {
    RawCell,
    Membership,
    Projection,
    Expansion,
    Payload,
    CopiedByte,
    Vertex,
    Upload,
    Retire,
}

const WORK_KINDS: usize = WorkKind::Retire as usize + 1;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Work([u32; WORK_KINDS]);

impl Work {
    pub const fn uniform(limit: u32) -> Self {
        Self([limit; WORK_KINDS])
    }

    pub const fn with(mut self, kind: WorkKind, amount: u32) -> Self {
        self.0[kind as usize] = amount;
        self
    }

    pub(crate) fn since(self, before: Self) -> Self {
        Self(std::array::from_fn(|i| self.0[i] - before.0[i]))
    }

    pub fn count(self, kind: WorkKind) -> u32 {
        self.0[kind as usize]
    }
}

pub struct WorkMeter {
    limit: Work,
    spent: Work,
}

impl WorkMeter {
    pub fn new(limit: Work) -> Self {
        Self {
            limit,
            spent: Work::default(),
        }
    }

    /// Charge before visiting, testing or copying. A failed charge leaves the
    /// continuation at the unvisited position.
    pub fn spend(&mut self, kind: WorkKind, units: u32) -> bool {
        let spent = &mut self.spent.0[kind as usize];
        if units > self.limit.0[kind as usize] - *spent {
            return false;
        }
        *spent += units;
        true
    }

    pub fn work(&self) -> Work {
        self.spent
    }

    pub fn limit(&self, kind: WorkKind) -> u32 {
        self.limit.count(kind)
    }

    pub(crate) fn remaining(&self, kind: WorkKind) -> u32 {
        self.limit.count(kind) - self.spent.count(kind)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct CommittedMovement {
    pub boundary: BoundaryStamp,
    pub owner: AnyEntity,
    pub traversal: Option<Traversable>,
    pub substep: u32,
    pub from: Vec3,
    pub to: Vec3,
    /// True only when this accepted substep flipped the authoritative freight trace.
    pub freight_departed: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct PoseNotice {
    pub boundary: BoundaryStamp,
    pub owner: AnyEntity,
}

/// A bounded delivery journal. When a subscriber falls behind it must reseed
/// the latest publication. Capture history lives independently of delivery.
pub struct ChangeJournal<T> {
    capacity: usize,
    sequence: u64,
    changes: VecDeque<(u64, T)>,
}

pub enum JournalRead<'a, T> {
    Changes(std::iter::Skip<std::collections::vec_deque::Iter<'a, (u64, T)>>),
    /// The reader has caught up to delivery, and the producer still holds accepted items.
    Pending {
        through: u64,
    },
    Reseed {
        through: u64,
    },
}

impl<T> ChangeJournal<T> {
    pub fn new(capacity: usize) -> Self {
        Self {
            capacity,
            sequence: 0,
            changes: VecDeque::new(),
        }
    }

    pub fn publish(&mut self, change: T) -> u64 {
        self.sequence += 1;
        if self.capacity != 0 {
            if self.changes.len() == self.capacity {
                self.changes.pop_front();
            }
            self.changes.push_back((self.sequence, change));
        }
        self.sequence
    }

    pub(crate) fn mark_gap(&mut self) {
        self.sequence += 1;
        self.changes.clear();
    }

    pub fn read_after(&self, sequence: u64) -> JournalRead<'_, T> {
        let first = self.sequence - self.changes.len() as u64;
        if sequence < first || sequence > self.sequence {
            return JournalRead::Reseed {
                through: self.sequence,
            };
        }
        JournalRead::Changes(self.changes.iter().skip((sequence - first) as usize))
    }
}

pub(crate) struct Observation {
    pub enabled: bool,
    pub world_epoch: u64,
    pub source_epoch: u64,
    pub edit_seq: u64,
    pub publication_seq: u64,
    pub started_at: u64,
}

impl Default for Observation {
    fn default() -> Self {
        static NEXT_EPOCH: AtomicU64 = AtomicU64::new(1);
        Self {
            enabled: false,
            world_epoch: NEXT_EPOCH.fetch_add(1, Ordering::Relaxed),
            source_epoch: NEXT_EPOCH.fetch_add(1, Ordering::Relaxed),
            edit_seq: 0,
            publication_seq: 0,
            started_at: 0,
        }
    }
}

impl Observation {
    pub fn reset(&mut self, started_at: u64, enabled: bool, replace_world: bool) {
        let mut next = Self {
            enabled,
            started_at,
            ..Self::default()
        };
        if !replace_world {
            next.world_epoch = self.world_epoch;
        }
        *self = next;
    }
}

#[cfg(test)]
mod tests {
    use crate::{Simulation, WorldCommand};

    #[test]
    fn p12_obs_toggle_fences_publications_but_preserves_world_identity() {
        crate::tests::init_test_simulation();
        let mut sim = Simulation::new_authored_flat(1, 41).unwrap();
        let world = sim.info_world_token();
        let source = sim.info_view_stamp();
        sim.set_info_observation(true);
        assert_eq!(sim.info_world_token(), world);
        assert_ne!(sim.info_view_stamp(), source);
        sim.set_info_observation(false);
        assert_eq!(sim.info_world_token(), world);
        sim.world_mut_unchecked();
        assert_ne!(sim.info_world_token(), world);
    }

    #[test]
    fn p12_obs_runtime_fences_paused_edits_and_preserves_hashes() {
        crate::tests::init_test_simulation();
        let mut off = Simulation::new_authored_flat(1, 41).unwrap();
        let mut on = Simulation::new_authored_flat(1, 41).unwrap();
        on.set_info_observation(true);
        let before = on.info_boundary();
        let command = WorldCommand::SetGameTime(prototypes::GameTime::new(prototypes::Tick(300)));
        off.apply_commands([&command]);
        on.apply_commands([&command]);
        let after = on.info_boundary();
        assert_eq!(before.elapsed_tick, after.elapsed_tick);
        assert!(after.edit_seq > before.edit_seq);
        assert_eq!(on.hashes(), off.hashes());
        off.tick(&mut Simulation::schedule(), []);
        on.tick(&mut Simulation::schedule(), []);
        assert_eq!(on.info_boundary().elapsed_tick, after.elapsed_tick + 1);
        assert_eq!(on.hashes(), off.hashes());
        let bytes = on
            .encode_slot(crate::SnapshotRevision::new(41))
            .unwrap()
            .into_snapshot_bytes();
        let mut resumed = Simulation::load_compressed_snapshot(&bytes, usize::MAX).unwrap();
        let mut resumed_off = Simulation::load_compressed_snapshot(&bytes, usize::MAX).unwrap();
        assert_ne!(resumed.info_world_token(), on.info_world_token());
        assert!(!resumed.info_observation_enabled());
        resumed.set_info_observation(true);
        assert_eq!(
            resumed.info_observation_started_at(),
            Some(on.info_boundary().elapsed_tick)
        );
        resumed.tick(&mut Simulation::schedule(), []);
        resumed_off.tick(&mut Simulation::schedule(), []);
        assert_eq!(resumed.hashes(), resumed_off.hashes());

        on.world_mut_unchecked();
        assert_ne!(on.info_boundary().source_epoch, after.source_epoch);
    }
}
