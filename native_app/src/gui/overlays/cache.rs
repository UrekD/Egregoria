use simulation::info_views::{
    history, BoundaryStamp, Completeness, ObservedInterval, ReadPage, UnavailableReason, ViewStamp,
    Work, WorkKind, WorkMeter, WorldToken,
};

use super::OverlayMode;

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
            && self.render_map_generation == other.render_map_generation
            && self.source.world() == other.source.world()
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
    WorkMeter::new(
        Work::uniform(0)
            .with(WorkKind::RawCell, 64)
            .with(WorkKind::Membership, 8192)
            .with(WorkKind::Projection, 8192)
            .with(WorkKind::Expansion, 1024)
            .with(WorkKind::Payload, 8)
            .with(WorkKind::CopiedByte, 512 * 512 * 4)
            .with(WorkKind::Vertex, 32_000)
            .with(WorkKind::Upload, 1)
            .with(WorkKind::Retire, 64),
    )
}

pub(super) fn stub_page(ticket: ViewTicket, fence: &ViewFence) -> ReadPage<()> {
    let unavailable = fence
        .accepts(ticket)
        .then_some(UnavailableReason::Unsupported);
    ReadPage::pending(ticket.source, unavailable)
}

/// Baselines survive rolling history and same-target revisions. The after
/// page must prove the most recent edit, even for multiple edits at pause.
#[allow(dead_code)] // Road/stop/facility readouts attach in later parts.
pub(crate) struct Comparison<T> {
    before: Option<(ViewTicket, ObservedInterval, T)>,
    edited: Option<(ViewTicket, BoundaryStamp)>,
}

impl<T> Default for Comparison<T> {
    fn default() -> Self {
        Self {
            before: None,
            edited: None,
        }
    }
}

#[allow(dead_code)]
impl<T> Comparison<T> {
    pub fn pin(&mut self, ticket: ViewTicket, interval: ObservedInterval, value: T) -> Option<()> {
        if ticket.target.is_none() || !full_window(interval) {
            return None;
        }
        self.before = Some((ticket, interval, value));
        self.edited = None;
        Some(())
    }

    pub fn before_value(&self) -> Option<&T> {
        self.before.as_ref().map(|(_, _, value)| value)
    }

    pub fn mark_edit(&mut self, ticket: ViewTicket, boundary: BoundaryStamp) {
        let Some((before, frozen, _)) = self.before.as_ref() else {
            return;
        };
        if !before.same_focus(ticket) {
            *self = Self::default();
            return;
        }
        if boundary.source_epoch == ticket.source.source_epoch
            && boundary.elapsed_tick >= frozen.end_tick
            && self.edited.is_none_or(|(_, prior)| boundary.covers(prior))
        {
            self.edited = Some((ticket, boundary));
        }
    }

    pub fn accepts_after(
        &self,
        ticket: ViewTicket,
        read: BoundaryStamp,
        interval: ObservedInterval,
    ) -> bool {
        self.before.as_ref().zip(self.edited.as_ref()).is_some_and(
            |((before, frozen, _), (edited, at))| {
                before.same_focus(ticket)
                    && edited.target == ticket.target
                    && read.covers(*at)
                    && full_window(interval)
                    && interval.resolution == frozen.resolution
                    && interval.start_tick >= at.elapsed_tick
                    && interval.end_tick <= read.elapsed_tick
            },
        )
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

#[allow(dead_code)] // P1 quote UI calls this after accepting a player action.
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
    use simulation::info_views::{BoundaryStamp, Completeness, ObservedInterval, Resolution};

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
        comparison.pin(ticket, before, 17).unwrap();
        let edit = BoundaryStamp {
            source_epoch: ticket.source.source_epoch,
            elapsed_tick: 1150,
            edit_seq: 2,
        };
        comparison.mark_edit(
            ticket,
            BoundaryStamp {
                edit_seq: 1,
                ..edit
            },
        );
        comparison.mark_edit(ticket, edit);
        let interval = |start_tick| ObservedInterval {
            start_tick,
            end_tick: start_tick + 1000,
            ..before
        };
        assert_eq!(comparison.before_value(), Some(&17));
        let read = BoundaryStamp {
            elapsed_tick: 2200,
            ..edit
        };
        assert!(!comparison.accepts_after(
            ticket,
            BoundaryStamp {
                edit_seq: 1,
                ..read
            },
            interval(1200)
        ));
        assert!(!comparison.accepts_after(ticket, read, interval(1100)));
        assert!(comparison.accepts_after(ticket, read, interval(1200)));
    }
}

#[cfg(test)]
mod guard_tests {
    use super::*;
    use crate::sim_thread::{ReplyKind, Request, SimThread};
    use simulation::world_command::{CommandOutcomes, Rejection, WorldCommand, WorldCommands};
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
        let guard = |sim: &Simulation, index, command: &WorldCommand| {
            index != 1 || action.matches(sim, command)
        };
        let mut schedule = Simulation::schedule();
        let mut ordinary_schedule = Simulation::schedule();
        let start = sim.get_tick();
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
            Some(&|sim, _, command| action.matches(sim, command)),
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
