use std::task::Poll;

use geom::Intersect;
use simulation::info_views::{
    history, Completeness, ObservedInterval, ReadPage, UnavailableReason, ViewStamp, Work,
    WorkKind, WorkMeter, WorldToken,
};
use simulation::map::UpdateType;

use super::OverlayMode;

thread_local! {
    pub(crate) static HUD_PAGE_PENDING: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct ViewTicket {
    pub session_generation: u64,
    pub render_map_generation: u64,
    pub mode: OverlayMode,
    pub filter: u64,
    pub selection_revision: u64,
    /// Stable generational key and domain revision for the selected object.
    pub target: Option<(u64, u64)>,
    pub source: ViewStamp,
}

impl ViewTicket {
    fn same_focus(self, other: Self) -> bool {
        self.session_generation == other.session_generation
            && self.source.world() == other.source.world()
            && self.source.source_epoch == other.source.source_epoch
            && self.mode == other.mode
            && self.filter == other.filter
            && self.selection_revision == other.selection_revision
            && self.target.map(|(key, _)| key) == other.target.map(|(key, _)| key)
    }

    #[cfg(test)]
    fn test_ticket(generation: u64) -> Self {
        Self {
            session_generation: generation,
            render_map_generation: generation,
            mode: OverlayMode::Traffic,
            filter: 1,
            selection_revision: 23,
            target: Some((61, 1)),
            source: ViewStamp {
                map_identity: generation,
                world_epoch: generation,
                source_epoch: generation,
                ..Default::default()
            },
        }
    }
}

/// A missing or retired world never authorizes reuse of a copied page.
#[derive(Default)]
pub(crate) struct ViewFence(Option<ViewTicket>);

impl ViewFence {
    pub fn observe(&mut self, current: Option<ViewTicket>) {
        self.0 = current;
    }

    pub fn accepts(&self, ticket: ViewTicket) -> bool {
        self.0 == Some(ticket)
    }
}

/// P0 reference credits. Candidate, byte, expansion and retirement caps
/// are provisional until the paired adapter sweep.
pub fn reference_frame_meter() -> WorkMeter {
    WorkMeter::new(reference_work())
}

pub(crate) fn reference_work() -> Work {
    Work::uniform(0)
        .with(WorkKind::RawCell, 64)
        .with(WorkKind::Membership, 8192)
        .with(WorkKind::Projection, 8192)
        .with(WorkKind::Expansion, 1024)
        .with(WorkKind::Payload, 8)
        .with(WorkKind::CopiedByte, 512 * 512 * 4)
        .with(WorkKind::Vertex, 32_000)
        .with(WorkKind::Upload, 1)
        .with(WorkKind::Retire, 64)
}

pub(super) fn stub_page(ticket: ViewTicket, fence: &ViewFence) -> ReadPage<()> {
    let unavailable = fence
        .accepts(ticket)
        .then_some(UnavailableReason::Unsupported);
    ReadPage::pending(ticket.source, unavailable)
}

pub(super) fn utility_display(
    sim: &simulation::Simulation,
    mode: OverlayMode,
    network: Option<simulation::map::ElectricityNetworkID>,
) -> simulation::map_dynamic::UtilityNetworkState {
    use prototypes::Power;
    use simulation::map_dynamic::{ElectricityFlow, UtilityNetworkState::*};
    let Some(network) = network else {
        return Disconnected;
    };
    if mode != OverlayMode::Power {
        // The native consumer waits for E's topology- and site-stamped pipe rows.
        return Updating;
    }
    let stats = sim.read::<ElectricityFlow>().network_stats(network);
    if stats.consumed_power == Power::ZERO && stats.produced_power == Power::ZERO {
        Idle
    } else if stats.blackout || stats.produced_power <= Power::ZERO {
        Shortage
    } else {
        Ok
    }
}

/// Utility readouts proven against the published rows, one network at a time.
/// A proof that ran out of grant stays `Proving`; only a finished proof is kept.
#[derive(Default)]
pub(crate) struct UtilitySamples {
    key: Option<(u64, u64, u64)>,
    entries: common::FastMap<simulation::map::ElectricityNetworkID, SampleEntry>,
    pumps: common::FastMap<simulation::map::ElectricityNetworkID, PumpScan>,
}

/// A resumable sum of what the pumps of one network deliver with power.
#[derive(Default)]
struct PumpScan {
    last: Option<simulation::map::BuildingID>,
    production: f64,
    done: bool,
}

enum SampleEntry {
    Proving(simulation::map::UtilityProof),
    Done(Option<simulation::map_dynamic::UtilityNetworkReadout>),
}

impl UtilitySamples {
    /// `Pending` is not an answer: ask again next frame under a fresh grant.
    /// `Ready(None)` proves the published rows are stale for this network.
    pub fn sample(
        &mut self,
        sim: &simulation::Simulation,
        map: &simulation::map::Map,
        network: simulation::map::ElectricityNetworkID,
        meter: &mut WorkMeter,
    ) -> Poll<Option<simulation::map_dynamic::UtilityNetworkReadout>> {
        use simulation::map::UtilityProofStatus;
        use simulation::map_dynamic::{utility_network_readout, ElectricityFlow, UtilityFlow};
        let flow = sim.read::<UtilityFlow>();
        let key = (
            flow.publication(),
            map.electricity.generation(),
            map.environment().water_revision(),
        );
        if self.key != Some(key) {
            self.key = Some(key);
            self.entries.clear();
            self.pumps.clear();
        }
        let entry = self
            .entries
            .entry(network)
            .or_insert_with(|| SampleEntry::Proving(Default::default()));
        let SampleEntry::Proving(proof) = entry else {
            let SampleEntry::Done(readout) = entry else {
                unreachable!()
            };
            return Poll::Ready(readout.clone());
        };
        let readout = match map.prove_utility_sample(&flow, network, proof, meter) {
            UtilityProofStatus::Pending => return Poll::Pending,
            UtilityProofStatus::Match => Some(utility_network_readout(
                map,
                &sim.read::<ElectricityFlow>(),
                &flow,
                Some(network),
            )),
            UtilityProofStatus::Mismatch => None,
        };
        *entry = SampleEntry::Done(readout.clone());
        Poll::Ready(readout)
    }

    /// Whether the pumps of `network` would cover the sampled demand if they had power.
    /// Call it after [`Self::sample`], which drops the scans of an older sample.
    pub fn pumps_cover(
        &mut self,
        sim: &simulation::Simulation,
        map: &simulation::map::Map,
        network: simulation::map::ElectricityNetworkID,
        sampled: simulation::map_dynamic::UtilityTotals,
        meter: &mut WorkMeter,
    ) -> Poll<bool> {
        use simulation::map::river_site_summary;
        use simulation::map_dynamic::{active_business, effective_load, BuildingInfos};
        use std::ops::Bound::{Excluded, Unbounded};

        let scan = self.pumps.entry(network).or_default();
        if !scan.done {
            let infos = sim.read::<BuildingInfos>();
            let sites = map
                .environment()
                .strict_water_siting()
                .then(|| river_site_summary(map));
            let members = map.electricity.networks().find(|net| net.id == network);
            let from = scan.last.map_or(Unbounded, Excluded);
            for &id in members
                .into_iter()
                .flat_map(|net| net.buildings.range((from, Unbounded)))
            {
                if !meter.spend(WorkKind::Membership, 1) {
                    return Poll::Pending;
                }
                scan.last = Some(id);
                let Some(building) = map.get(id).filter(|building| !building.is_orphaned()) else {
                    continue;
                };
                let business = active_business(building, &infos, sim.world());
                let production = effective_load(building, None, business).water_production;
                if production > 0.0
                    && sites.as_ref().is_none_or(|sites| {
                        sites.provider_site(id).is_some_and(|site| site.is_ok())
                    })
                {
                    scan.production += production;
                }
            }
            scan.done = true;
        }
        let powered = simulation::map_dynamic::UtilityTotals {
            water_production: scan.production,
            ..sampled
        };
        Poll::Ready(powered.has_water())
    }
}

/// Map edits drained by one reader. Pages and picks are invalidated by the
/// dirty buckets inside their own bounds, never by a world-wide revision.
pub(crate) struct DirtyWatch {
    identity: u64,
    changes: simulation::map::MapSubscriber,
}

pub(crate) enum Dirty {
    Clean,
    All,
    Chunks(std::collections::BTreeMap<simulation::map::SubscriberChunkID, UpdateType>),
}

/// Edits that move what a page reads from the map's geometry.
pub(crate) const GEOMETRY_EDITS: UpdateType = UpdateType::Road
    .union(UpdateType::Building)
    .union(UpdateType::Terrain)
    .union(UpdateType::Water);

/// A building belongs to the bucket of its centre, so a footprint may reach this far over.
const DIRTY_REACH: f32 = 128.0;

impl DirtyWatch {
    pub fn new(map: &simulation::map::Map) -> Self {
        Self {
            identity: map.identity(),
            changes: map.subscribe(GEOMETRY_EDITS),
        }
    }

    pub fn drain(&mut self, map: &simulation::map::Map) -> Dirty {
        if self.identity != map.identity() {
            *self = Self::new(map);
            return Dirty::All;
        }
        let (cleared, chunks) = self.changes.take_typed_changes(usize::MAX);
        if cleared {
            Dirty::All
        } else if chunks.is_empty() {
            Dirty::Clean
        } else {
            Dirty::Chunks(chunks)
        }
    }
}

impl Dirty {
    /// Any edit of these kinds anywhere in the world.
    pub fn any(&self, kinds: UpdateType) -> bool {
        match self {
            Self::Clean => false,
            Self::All => true,
            Self::Chunks(chunks) => chunks.values().any(|changed| changed.intersects(kinds)),
        }
    }

    pub fn touches(&self, bounds: geom::AABB, kinds: UpdateType) -> bool {
        match self {
            Self::Clean => false,
            Self::All => true,
            Self::Chunks(chunks) => chunks.iter().any(|(chunk, changed)| {
                changed.intersects(kinds) && chunk.bbox().expand(DIRTY_REACH).intersects(&bounds)
            }),
        }
    }
}

/// A complete readout carries the stamp from the page that produced it.
pub(crate) struct ComparisonPage<T> {
    ticket: ViewTicket,
    interval: ObservedInterval,
    value: T,
}

impl<T> ComparisonPage<T> {
    pub fn from_read(
        ticket: ViewTicket,
        mut page: ReadPage<(ObservedInterval, T)>,
    ) -> Option<Self> {
        if page.stamp != ticket.source
            || page.status != simulation::info_views::ReadStatus::Ready
            || page.cursor.is_some()
            || page.rows.len() != 1
        {
            return None;
        }
        let (interval, value) = page.rows.pop()?;
        if ticket.target.is_none()
            || !full_window(interval)
            || interval.end_tick > page.stamp.elapsed_tick
        {
            return None;
        }
        Some(Self {
            ticket,
            interval,
            value,
        })
    }
}

/// Baselines survive rolling history and same-target revisions. The after
/// page must prove the most recent edit, even for multiple edits at pause.
pub(crate) struct Comparison<T> {
    before: Option<ComparisonPage<T>>,
    edited: Option<ViewTicket>,
}

impl<T> Default for Comparison<T> {
    fn default() -> Self {
        Self {
            before: None,
            edited: None,
        }
    }
}

impl<T> Comparison<T> {
    pub fn pin(&mut self, page: ComparisonPage<T>) {
        self.before = Some(page);
        self.edited = None;
    }

    pub fn before_value(&self) -> Option<&T> {
        self.before.as_ref().map(|page| &page.value)
    }

    pub fn observe_focus(&mut self, ticket: Option<ViewTicket>) {
        if self
            .before
            .as_ref()
            .is_some_and(|before| ticket.is_none_or(|current| !before.ticket.same_focus(current)))
        {
            *self = Self::default();
        }
    }

    pub fn mark_edit(&mut self, ticket: ViewTicket) {
        let Some(before) = self.before.as_ref() else {
            return;
        };
        if !before.ticket.same_focus(ticket) {
            *self = Self::default();
            return;
        }
        let boundary = ticket.source.boundary();
        if boundary.covers(before.ticket.source.boundary())
            && ticket.source.publication_seq > before.ticket.source.publication_seq
            && self.edited.is_none_or(|prior| {
                boundary.covers(prior.source.boundary())
                    && ticket.source.publication_seq >= prior.source.publication_seq
            })
        {
            self.edited = Some(ticket);
        }
    }

    pub fn accepts_after(&self, page: &ComparisonPage<T>) -> bool {
        self.before
            .as_ref()
            .zip(self.edited)
            .is_some_and(|(before, edited)| {
                let at = edited.source.boundary();
                let read = page.ticket.source;
                before.ticket.same_focus(page.ticket)
                    && edited.target == page.ticket.target
                    && read.boundary().covers(at)
                    && read.publication_seq >= edited.source.publication_seq
                    && page.interval.resolution == before.interval.resolution
                    && page.interval.start_tick >= at.elapsed_tick
                    && page.ticket.render_map_generation >= edited.render_map_generation
            })
    }
}

fn full_window(interval: ObservedInterval) -> bool {
    let minute = history::TICKS_PER_MINUTE;
    interval.completeness == Completeness::Complete
        && interval.end_tick.checked_sub(interval.start_tick)
            == Some(history::COMPLETED_MINUTES * minute)
        && interval.start_tick.is_multiple_of(minute)
}

/// One guarded repair can be appended at its original index in a UI frame.
#[derive(Default)]
pub(crate) struct FrameGuard(pub Option<(usize, GuardedAction)>);

pub(crate) fn queue_guarded_repair(
    uiw: &crate::uiworld::UiWorld,
    world: WorldToken,
    command: simulation::world_command::WorldCommand,
) -> bool {
    let Some(action) = GuardedAction::for_command(world, &command) else {
        return false;
    };
    let mut guard = uiw.write::<FrameGuard>();
    if guard.0.is_some() {
        return false;
    }
    let mut commands = uiw.commands();
    guard.0 = Some((commands.as_ref().len(), action));
    commands.push(command);
    true
}

#[derive(Clone, Copy)]
pub(crate) struct GuardedAction {
    pub world_token: WorldToken,
    pub target: RepairTarget,
}

#[derive(Clone, Copy)]
pub(crate) enum RepairTarget {
    Road(
        simulation::map::RoadID,
        simulation::map::road_edit::RoadEditStamp,
    ),
    Junction(
        simulation::map::IntersectionID,
        simulation::map::road_edit::JunctionEditStamp,
    ),
}

impl GuardedAction {
    pub(crate) fn for_command(
        world_token: WorldToken,
        command: &simulation::world_command::WorldCommand,
    ) -> Option<Self> {
        use simulation::world_command::WorldCommand::*;
        let target = match command {
            MapUpgradeRoad { road, expected, .. } => RepairTarget::Road(*road, *expected),
            MapSetJunctionRules {
                junction, expected, ..
            } => RepairTarget::Junction(*junction, *expected),
            _ => return None,
        };
        Some(Self {
            world_token,
            target,
        })
    }

    pub(crate) fn matches(
        &self,
        sim: &simulation::Simulation,
        command: &simulation::world_command::WorldCommand,
    ) -> bool {
        use simulation::map::road_edit::{junction_edit_stamp, road_edit_stamp};
        use simulation::world_command::PrepareBudget;
        use simulation::world_command::WorldCommand::*;
        if sim.info_world_token() != self.world_token {
            return false;
        }
        let mut budget = PrepareBudget::for_preview(65_536);
        match (self.target, command) {
            (RepairTarget::Road(id, revision), MapUpgradeRoad { road, expected, .. })
                if id == *road && revision == *expected =>
            {
                road_edit_stamp(sim, id, &mut budget) == Ok(revision)
            }
            (
                RepairTarget::Junction(id, revision),
                MapSetJunctionRules {
                    junction, expected, ..
                },
            ) if id == *junction && revision == *expected => {
                junction_edit_stamp(sim, id, &mut budget) == Ok(revision)
            }
            _ => false,
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use simulation::info_views::{Completeness, ObservedInterval, Resolution};

    #[test]
    fn p12_native_replacement_and_same_tick_edits_fence_copied_pages() {
        let ticket = ViewTicket::test_ticket(4);
        let mut fence = ViewFence::default();
        fence.observe(Some(ticket));
        assert!(fence.accepts(ticket));
        fence.observe(None);
        assert!(!fence.accepts(ticket));
        fence.observe(Some(ViewTicket::test_ticket(5)));
        assert!(!fence.accepts(ticket));

        let mut comparison = Comparison::default();
        let before = ObservedInterval {
            start_tick: 100,
            end_tick: 1100,
            resolution: Resolution::Numeric,
            completeness: Completeness::Complete,
        };
        let page = |elapsed_tick, edit_seq, publication_seq, revision| ViewTicket {
            render_map_generation: ticket.render_map_generation + edit_seq,
            target: Some((61, revision)),
            source: ViewStamp {
                elapsed_tick,
                edit_seq,
                publication_seq,
                ..ticket.source
            },
            ..ticket
        };
        let interval = |start_tick| ObservedInterval {
            start_tick,
            end_tick: start_tick + 1000,
            ..before
        };
        let read = |stamp, interval, value| ReadPage {
            stamp,
            rows: vec![(interval, value)],
            cursor: None,
            status: simulation::info_views::ReadStatus::Ready,
            work: Work::default(),
        };
        let baseline = page(1100, 0, 1, 1);
        comparison
            .pin(ComparisonPage::from_read(baseline, read(baseline.source, before, 17)).unwrap());
        comparison.mark_edit(page(1150, 1, 2, 2));
        comparison.mark_edit(page(1150, 2, 3, 3));
        assert_eq!(comparison.before_value(), Some(&17));

        // A delivery cursor must keep the original stamp even when the caller
        // has already received a fresh ticket for this target.
        let stale = page(2200, 1, 2, 3);
        let current = page(2200, 2, 4, 3);
        assert!(
            ComparisonPage::from_read(current, read(stale.source, interval(1200), 22)).is_none()
        );
        let stale =
            ComparisonPage::from_read(stale, read(stale.source, interval(1200), 22)).unwrap();
        assert!(!comparison.accepts_after(&stale));
        let capture = |start_tick| {
            ComparisonPage::from_read(current, read(current.source, interval(start_tick), 22))
                .unwrap()
        };
        assert!(!comparison.accepts_after(&capture(1100)));
        assert!(comparison.accepts_after(&capture(1200)));
        comparison.observe_focus(Some(ViewTicket::test_ticket(5)));
        assert_eq!(comparison.before_value(), None);
    }
}

#[cfg(test)]
mod guard_tests {
    use super::*;
    use crate::sim_thread::{ReplyKind, Request, SimThread};
    use simulation::world_command::{
        CommandGuard, CommandOutcomes, Rejection, WorldCommand, WorldCommands,
    };
    use simulation::Simulation;
    use std::sync::{Arc, RwLock};
    use std::time::{Duration, Instant};

    fn world() -> Simulation {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        Simulation::new_authored_flat(1, 41).unwrap()
    }

    fn receive(driver: &mut SimThread) -> crate::sim_thread::Reply {
        let start = Instant::now();
        loop {
            if let Some(reply) = driver.poll_reply() {
                return reply;
            }
            assert!(start.elapsed() < Duration::from_secs(10));
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    #[test]
    fn p12_native_guard_expires_on_queued_same_id_replacement() {
        let original = world();
        let (road, command) = crate::gui::traffic_repair::test_road_upgrade(&original);
        let action = GuardedAction::for_command(original.info_world_token(), &command).unwrap();
        let replacement = world();
        let (replacement_road, _) = crate::gui::traffic_repair::test_road_upgrade(&replacement);
        assert_eq!(road, replacement_road);
        let before = replacement.hashes();

        let shared = Arc::new(RwLock::new(original));
        let mut driver = SimThread::from_world(shared.clone(), Simulation::schedule(), 1);
        let mut lease = shared.write().unwrap();
        let id = driver
            .submit(Request::GuardedBatch {
                commands: WorldCommands::from(vec![command]),
                index: 0,
                action,
            })
            .ok()
            .unwrap();
        *lease = replacement;
        drop(lease);

        let reply = receive(&mut driver);
        assert_eq!(reply.id, id);
        let ReplyKind::Applied(batch) = reply.kind else {
            panic!("missing indexed batch")
        };
        assert_eq!(
            batch.rejections,
            [(0, "InfoViewGuard", Rejection::StaleRoadEdit)]
        );
        assert!(!batch.advanced);
        assert_eq!(shared.read().unwrap().hashes(), before);
    }

    #[test]
    fn p12_native_expired_repair_and_undo_match_saved_replay() {
        for undo_first in [false, true] {
            check_expired_repair_and_undo(undo_first);
        }
    }

    fn check_expired_repair_and_undo(undo_first: bool) {
        let uiw = {
            scenarios::ensure_repo_root_cwd();
            crate::init::init();
            crate::uiworld::UiWorld::with_defaults()
        };
        let mut sim = Simulation::new_with_options(simulation::SimulationOptions {
            terrain_size: 16,
            preset: simulation::MapPreset::Flat,
            seed: 41,
            ..simulation::SimulationOptions::LEGACY
        });
        let endpoint = |x| {
            let xy = geom::vec2(x, 360.0);
            let z = sim.map().environment().height(xy).unwrap();
            simulation::map::MapProject::ground(xy.z(z))
        };
        let initial_roads = sim.map().roads().len();
        let mut build = WorldCommands::from(vec![WorldCommand::MapMakeConnection {
            from: endpoint(120.0),
            to: endpoint(280.0),
            inter: None,
            pat: simulation::map::LanePatternBuilder::default().build(),
        }]);
        build.track_construction(&sim);
        sim.tick(&mut Simulation::schedule(), build.iter());
        assert_eq!(sim.map().roads().len(), initial_roads + 1);

        // A quote from another world remains queued behind the worker's write lease.
        let other = world();
        let (_, repair) = crate::gui::traffic_repair::test_road_upgrade(&other);
        if undo_first {
            uiw.commands().push(WorldCommand::UndoConstruction);
        }
        assert!(queue_guarded_repair(&uiw, other.info_world_token(), repair));
        if !undo_first {
            uiw.commands().push(WorldCommand::UndoConstruction);
        }
        let request = crate::game_loop::stage_frame_commands(&uiw)
            .ok()
            .flatten()
            .unwrap();
        let shared = Arc::new(RwLock::new(sim));
        let mut driver = SimThread::from_world(shared.clone(), Simulation::schedule(), 1);
        let lease = shared.write().unwrap();
        let mut queued = 0;
        while driver.submit(Request::SetWarp(0)).is_ok() {
            queued += 1;
        }
        let Err(crate::sim_thread::SubmitErrorWithRequest(
            crate::sim_thread::SubmitError::Full,
            request,
        )) = driver.submit(request)
        else {
            panic!("guarded frame should wait for a worker credit");
        };
        drop(lease);
        for _ in 0..queued {
            receive(&mut driver);
        }
        driver.submit(request).ok().unwrap();
        let ReplyKind::Applied(live) = receive(&mut driver).kind else {
            panic!("missing indexed batch")
        };
        let sim = shared.read().unwrap();
        let root = std::env::temp_dir().join(format!("p12-guard-replay-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let slot = simulation::SlotId::new("guard-parity").unwrap();
        sim.encode_slot(simulation::SnapshotRevision::new(1))
            .unwrap()
            .publish(&root, &slot)
            .unwrap();
        let replay = Simulation::load_replay_from_slot(&root, &slot);
        std::fs::remove_dir_all(&root).unwrap();
        let replay = replay.unwrap();
        let (mut replayed, mut cursor) = Simulation::from_replay(replay);
        let mut schedule = Simulation::schedule();
        while !cursor.advance_tick(&mut replayed, &mut schedule) {}
        assert_eq!(sim.hashes(), replayed.hashes());
        assert_eq!(sim.map().roads().len(), initial_roads);
        assert_eq!(
            live.rejections,
            [(
                usize::from(undo_first),
                "InfoViewGuard",
                Rejection::StaleRoadEdit
            )]
        );
        assert!(!live.advanced);
    }

    #[test]
    fn p12_native_guarded_batch_preserves_order_step_and_undo() {
        let mut sim = world();
        let (road, command) = crate::gui::traffic_repair::test_road_upgrade(&sim);
        let mut ordinary = world();
        let (ordinary_road, _) = crate::gui::traffic_repair::test_road_upgrade(&ordinary);
        assert_eq!(road, ordinary_road);
        let action = GuardedAction::for_command(sim.info_world_token(), &command).unwrap();
        let endpoint = |x| {
            let xy = geom::vec2(x, 360.0);
            let z = sim.map().environment().height(xy).unwrap();
            simulation::map::MapProject {
                pos: xy.z(z),
                kind: simulation::map::ProjectKind::Ground,
            }
        };
        let mut batch = WorldCommands::from(vec![
            WorldCommand::SetTaxRate {
                zone: prototypes::ZoneKind::Residential,
                rate_permille: 71,
            },
            command,
            WorldCommand::MapMakeConnection {
                from: endpoint(120.0),
                to: endpoint(280.0),
                inter: None,
                pat: simulation::map::LanePatternBuilder::default().build(),
            },
        ]);
        let mut replayed = world();
        crate::gui::traffic_repair::test_road_upgrade(&replayed);
        batch.track_construction(&sim);
        let guard = CommandGuard {
            index: 1,
            check: &|sim, command| action.matches(sim, command),
        };
        let mut schedule = Simulation::schedule();
        let mut ordinary_schedule = Simulation::schedule();
        let start = sim.get_tick();
        sim.set_info_observation(true);
        sim.tick_with_command_guard(&mut schedule, batch.as_ref(), Some(&guard));
        ordinary.tick(&mut ordinary_schedule, batch.as_ref());
        assert_eq!(sim.get_tick(), start + 1);
        assert_eq!(sim.hashes(), ordinary.hashes());
        let mut replay = simulation::SimulationReplayLoader::checkpoint_playback(
            prototypes::Tick(start),
            simulation::SnapshotRevision::new(1),
            1,
            [(0, true, batch.as_ref())],
        )
        .unwrap();
        let mut budget = simulation::ReplayBudget::new(1);
        let operation = replay.advance_one(&mut replayed, &mut Simulation::schedule(), &mut budget);
        assert!(matches!(
            operation,
            simulation::ReplayAdvance::Operation { advanced: true, .. }
        ));
        assert_eq!(sim.hashes(), replayed.hashes());
        {
            let observed = sim.read::<CommandOutcomes>();
            let expected = ordinary.read::<CommandOutcomes>();
            assert_eq!(observed.accepted, [0, 1, 2]);
            assert_eq!(observed.accepted, expected.accepted);
            assert!(observed.road_edit(1).is_some_and(Result::is_ok));
            assert_eq!(observed.road_edit(1), expected.road_edit(1));
        }
        let outdated = &batch.as_ref()[1];
        let before_expiry = sim.hashes();
        sim.apply_commands_with_guard(
            [outdated],
            Some(&CommandGuard {
                index: 0,
                check: &|sim, command| action.matches(sim, command),
            }),
        );
        assert_eq!(sim.read::<CommandOutcomes>().expired_guards(), [0]);
        assert_eq!(sim.hashes(), before_expiry);

        let undo = WorldCommand::UndoConstruction;
        sim.apply_commands([&undo]);
        ordinary.apply_commands([&undo]);
        replayed.apply_commands([&undo]);
        assert_eq!(sim.map().roads().len(), 1);
        assert_eq!(sim.hashes(), ordinary.hashes());
        assert_eq!(sim.hashes(), replayed.hashes());
    }
}

#[cfg(test)]
pub(crate) mod fixtures {
    use geom::{vec2, vec3, Camera, Radians, Vec2};
    use scenarios::builders::{grid_city, place_company};
    use scenarios::ScenarioCtx;

    use super::OverlayMode;
    use crate::rendering::OrbitCamera;
    use crate::uiworld::UiWorld;

    /// A UI whose camera looks down on `center` from `dist` metres.
    pub(crate) fn view_ui(center: Vec2, dist: f32, mode: OverlayMode) -> UiWorld {
        let mut camera = Camera::new(vec3(center.x, center.y, 0.0), 1600.0, 900.0);
        camera.yaw = Radians(0.0);
        camera.pitch = Radians(1.3);
        camera.dist = dist;
        camera.update();
        let mut ui = UiWorld::with_defaults();
        ui.insert(OrbitCamera::from_camera(camera));
        *ui.write::<OverlayMode>() = mode;
        ui
    }

    /// A small street grid far from the viewed area, and a way to build on it.
    pub(crate) struct FarGrowth {
        placed: usize,
    }

    impl FarGrowth {
        pub(crate) fn new(ctx: &mut ScenarioCtx) -> Self {
            grid_city(ctx, vec2(1500.0, 1500.0), 3, 3, 200.0);
            Self { placed: 0 }
        }

        /// One more building on the far grid. Returns whether it was built.
        pub(crate) fn grow(&mut self, ctx: &mut ScenarioCtx) -> bool {
            let near = vec2(
                1500.0 + 36.0 * (self.placed % 10) as f32,
                1500.0 + 200.0 * ((self.placed / 10) % 3) as f32,
            );
            let built = place_company(ctx, "bakery", near).is_some();
            self.placed += usize::from(built);
            built
        }
    }
}

#[cfg(test)]
mod f1_tests {
    use std::collections::BTreeMap;

    use geom::{vec2, AABB};
    use prototypes::{GameTime, Tick};
    use scenarios::builders::{grid_city, place_company};
    use scenarios::ScenarioCtx;
    use simulation::economy::balance::DEMAND_INTERVAL_TICKS;
    use simulation::info_views::Work;
    use simulation::map::SubscriberChunkID;
    use simulation::map_dynamic::utility_flow_update;
    use simulation::SimulationOptions;

    use super::*;

    #[test]
    fn p12_f1_dirty_only_touches_bounds_with_a_matching_edit() {
        let around =
            |x: f32| AABB::new_ll_ur(vec2(x - 100.0, x - 100.0), vec2(x + 100.0, x + 100.0));
        let chunks = BTreeMap::from([(
            SubscriberChunkID::new(vec2(5000.0, 5000.0)),
            UpdateType::Building,
        )]);
        let dirty = Dirty::Chunks(chunks);
        assert!(dirty.touches(around(5000.0), GEOMETRY_EDITS));
        assert!(!dirty.touches(around(1500.0), GEOMETRY_EDITS));
        assert!(!dirty.touches(around(5000.0), UpdateType::Land));
        assert!(dirty.any(UpdateType::Building) && !dirty.any(UpdateType::Road));
        assert!(Dirty::All.touches(around(1500.0), UpdateType::Land));
        assert!(
            !Dirty::Clean.touches(around(1500.0), GEOMETRY_EDITS)
                && !Dirty::Clean.any(UpdateType::all())
        );
    }

    #[test]
    fn p12_f1_dirty_watch_sees_a_building_only_near_it() {
        let mut ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            ..SimulationOptions::LEGACY
        });
        grid_city(&mut ctx, vec2(600.0, 600.0), 2, 2, 200.0);
        let mut watch = DirtyWatch::new(&ctx.sim.map());
        assert!(matches!(watch.drain(&ctx.sim.map()), Dirty::Clean));
        let id = place_company(&mut ctx, "bakery", vec2(650.0, 600.0)).unwrap();
        let center = ctx.sim.map().buildings()[id].obb.center();
        let dirty = watch.drain(&ctx.sim.map());
        let around = |at: geom::Vec2| AABB::new_ll_ur(at - vec2(64.0, 64.0), at + vec2(64.0, 64.0));
        assert!(dirty.touches(around(center), GEOMETRY_EDITS));
        assert!(!dirty.touches(around(vec2(3500.0, 3500.0)), GEOMETRY_EDITS));
        assert!(matches!(watch.drain(&ctx.sim.map()), Dirty::Clean));
    }

    #[test]
    fn p12_f1_utility_samples_prove_a_4000_object_network_across_frames() {
        let mut ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            ..SimulationOptions::LEGACY
        });
        let road = grid_city(&mut ctx, vec2(40.0, 40.0), 45, 45, 43.0).roads[0];
        let network = ctx.sim.map().electricity.net_id(road).unwrap();
        let objects = ctx
            .sim
            .map()
            .electricity
            .networks()
            .find(|n| n.id == network)
            .unwrap()
            .objects
            .len();
        assert!(objects > 2048, "{objects} objects fit one 8192 grant");
        *ctx.sim.write::<GameTime>() = GameTime::new(Tick(DEMAND_INTERVAL_TICKS + 1));
        utility_flow_update(&mut ctx.sim);
        // A lone building on no road changes the graph generation, not this network.
        ctx.sim
            .write::<simulation::map::Map>()
            .build_special_building(
                &geom::OBB::new(vec2(2000.0, 60.0), geom::Vec2::X, 20.0, 20.0),
                simulation::map::BuildingKind::House,
                prototypes::BuildingGen::House,
                None,
                None,
            )
            .unwrap();
        let map = ctx.sim.map();

        let mut starved = UtilitySamples::default();
        assert!(starved
            .sample(
                &ctx.sim,
                &map,
                network,
                &mut WorkMeter::new(Work::uniform(0))
            )
            .is_pending());
        let mut frames = 0;
        let readout = loop {
            frames += 1;
            assert!(frames < 64, "the proof never finished");
            if let Poll::Ready(readout) =
                starved.sample(&ctx.sim, &map, network, &mut reference_frame_meter())
            {
                break readout;
            }
        };
        assert!(readout.is_some());
        assert!(frames >= 2, "{objects} objects cannot prove in one frame");
        // Done is kept: asking again costs nothing.
        assert!(starved
            .sample(
                &ctx.sim,
                &map,
                network,
                &mut WorkMeter::new(Work::uniform(0))
            )
            .is_ready());
        drop(map);

        // Cutting a street changes the network, so the published rows are
        // stale: proven so, not pending.
        ctx.sim
            .apply_commands([&simulation::world_command::WorldCommand::MapRemoveRoad(
                road,
            )]);
        let map = ctx.sim.map();
        let mut after = UtilitySamples::default();
        let mut frames = 0;
        let stale = loop {
            frames += 1;
            assert!(frames < 64, "a stale network stayed pending");
            if let Poll::Ready(readout) =
                after.sample(&ctx.sim, &map, network, &mut reference_frame_meter())
            {
                break readout;
            }
        };
        assert!(stale.is_none());
    }
}
