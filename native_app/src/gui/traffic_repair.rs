use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc};
use std::time::{Duration, Instant};

use geom::{vec2, Camera, LinearColor, PolyLine3, Vec2, Vec3};
use goryak::{
    button_primary, button_secondary, mincolumn, minrow, on_primary_container,
    on_secondary_container, textc,
};
use scenarios::traffic_repair::{
    compare_builtin_repair, compare_captured_city, Cohort, FixtureArm, NaturalRepairComparison,
    RepairComparison,
};
use simulation::map::road_edit::{
    junction_edit_stamp, preview_road_edit, road_edit_stamp, EditReceipt, JunctionEditReceipt,
    RoadEditPreview, RoadEditRequest, RoadEditStamp, RoadEditStatus, RoadQuote, RoadUpgrade,
};
use simulation::map::{
    ApproachRole, IntersectionID, JunctionRules, LaneID, LaneKind, LanePattern, Map, Road, RoadID,
    RoadSides, TurnID, TurnKind,
};
use simulation::transportation::queue_diagnostics::{
    explain_queue, parking_pressure, BlockerChainEnd, ParkingAvailability, ParkingPressure,
    QueueCoverage, QueueExplanation, QueueHoldReason, QueueLimits, QueueRevision,
};
use simulation::info_views::ViewStamp;
use simulation::world_command::{
    CommandOutcomes, PrepareBudget, Rejection, WorldCommand, WorldCommands,
};
use simulation::{Simulation, SlotCapture};
use slotmapd::Key;
use yakui::{constrained, Constraints, Vec2 as UiVec2};

use crate::gui::inspect::inspect_road::{
    current_flow, current_ticket, direction_lines, heading_name, road_heading, FlowSnapshot, RoadFlow,
};
use crate::gui::overlays::cache::{Comparison as FlowComparison, ComparisonPage, ViewTicket};
use crate::gui::road_options::{curb_change_summary, draw_curb_preview, sides_picker};
use crate::gui::{notifications::command_message, InspectedRoad};
use crate::rendering::immediate::ImmediateDraw;
use crate::session::SessionState;
use crate::sim_thread::{AppliedBatch, BatchId, Request, SimThread};
use crate::uiworld::UiWorld;

const PREVIEW_WORK: usize = 65_536;
const SAMPLE_INTERVAL: Duration = Duration::from_millis(250);

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum EditTarget {
    Road(RoadID),
    Junction(IntersectionID),
}

impl EditTarget {
    fn command_name(self) -> &'static str {
        match self {
            Self::Road(_) => "MapUpgradeRoad",
            Self::Junction(_) => "MapSetJunctionRules",
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct EditKey {
    target: EditTarget,
    quote: RoadQuote,
}

impl EditKey {
    fn of(command: &WorldCommand) -> Option<Self> {
        match *command {
            WorldCommand::MapUpgradeRoad { road, quote, .. } => Some(Self {
                target: EditTarget::Road(road),
                quote,
            }),
            WorldCommand::MapSetJunctionRules {
                junction, quote, ..
            } => Some(Self {
                target: EditTarget::Junction(junction),
                quote,
            }),
            _ => None,
        }
    }
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub(crate) enum TrafficEditResult {
    Road(EditReceipt),
    Junction(JunctionEditReceipt),
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub(crate) struct TrafficEditReceipt {
    pub generation: u64,
    pub frame: u64,
    pub sender: Option<u32>,
    pub command_index: usize,
    pub sequence: u64,
    pub local: bool,
    key: EditKey,
    pub result: Result<TrafficEditResult, Rejection>,
}

impl TrafficEditReceipt {
    pub(crate) fn from_outcome(
        generation: u64,
        frame: u64,
        sender: Option<u32>,
        command_index: usize,
        local: bool,
        flattened_index: usize,
        command: &WorldCommand,
        outcomes: &CommandOutcomes,
    ) -> Option<Self> {
        let key = EditKey::of(command)?;
        let result = match key.target {
            EditTarget::Road(_) => outcomes
                .road_edit(flattened_index)
                .map(|result| result.clone().map(TrafficEditResult::Road)),
            EditTarget::Junction(_) => outcomes
                .junction_edit(flattened_index)
                .map(|result| result.map(TrafficEditResult::Junction)),
        }
        .or_else(|| {
            outcomes
                .batch_rejection()
                .or_else(|| {
                    outcomes
                        .rejections_for(flattened_index)
                        .first()
                        .map(|&(_, reason)| reason)
                })
                .map(Err)
        })?;
        Some(Self {
            generation,
            frame,
            sender,
            command_index,
            sequence: outcomes.batch_seq(),
            local,
            key,
            result,
        })
    }
}

#[cfg(feature = "multiplayer")]
pub(crate) fn network_reset(uiw: &UiWorld, generation: u64) {
    let watch = uiw.write::<TrafficRepairUi>().watch.take();
    reset(uiw, generation);
    uiw.write::<TrafficRepairUi>().watch = watch;
}

#[derive(Clone, Copy)]
struct CurbIntent {
    src: IntersectionID,
    dst: IntersectionID,
    parking: Option<RoadSides>,
    sidewalks: Option<RoadSides>,
    one_way: bool,
}

impl CurbIntent {
    fn quote(
        self,
        sim: &Simulation,
        road: RoadID,
        expected: RoadEditStamp,
    ) -> Result<Quote, Rejection> {
        let map = sim.map();
        let segment = map.get(road).ok_or(Rejection::MissingReference)?;
        let live = segment.pattern(map.lanes());
        let (parking, sidewalks) = live.curb_sides();
        let orient = |sides: RoadSides| {
            if (self.src, self.dst) == (segment.dst, segment.src) {
                sides.mirrored()
            } else {
                sides
            }
        };
        let parking = self.parking.map_or(parking, |requested| {
            let sides = orient(requested);
            // Reversing traffic can move the driving lane while keeping the endpoints.
            if self.one_way && !live.allows_curb_parking(sides) {
                sides.mirrored()
            } else {
                sides
            }
        });
        let sidewalks = self.sidewalks.map_or(sidewalks, orient);
        let pattern = live
            .with_curbs(parking, sidewalks)
            .ok_or(Rejection::InvalidRoadPattern)?;
        let frontage_revision = map.frontage_revision();
        drop(map);
        let mut quote = Quote::new(
            sim,
            RoadEditRequest::Upgrade {
                road,
                expected,
                change: RoadUpgrade::Replace(pattern),
            },
        )?;
        quote.curbs = Some(CurbQuote {
            intent: self,
            frontage_revision,
        });
        Ok(quote)
    }
}

struct CurbQuote {
    intent: CurbIntent,
    frontage_revision: (u64, u64, u64),
}

struct Quote {
    summary: String,
    command: WorldCommand,
    preview: RoadEditPreview,
    curbs: Option<CurbQuote>,
}

impl Quote {
    fn new(sim: &Simulation, request: RoadEditRequest) -> Result<Self, Rejection> {
        let preview =
            preview_road_edit(sim, &request, &mut PrepareBudget::for_preview(PREVIEW_WORK))?;
        let command = match (request, &preview) {
            (RoadEditRequest::Upgrade { change, .. }, RoadEditPreview::Upgrade(p)) => {
                WorldCommand::MapUpgradeRoad {
                    road: p.road,
                    expected: p.stamp,
                    change,
                    quote: p.quote,
                }
            }
            (RoadEditRequest::JunctionRules { rules, .. }, RoadEditPreview::JunctionRules(p)) => {
                WorldCommand::MapSetJunctionRules {
                    junction: p.junction,
                    expected: p.stamp,
                    rules,
                    quote: p.quote,
                }
            }
            _ => unreachable!("road edit preview corresponds to its request"),
        };
        let summary = match (&command, &preview) {
            (WorldCommand::MapUpgradeRoad { road, change, .. }, RoadEditPreview::Upgrade(p)) => {
                let map = sim.map();
                let live = map
                    .get(*road)
                    .ok_or(Rejection::MissingReference)?
                    .pattern(map.lanes());
                let pattern = &p.pattern;
                let curbs = curb_change_summary(&live, pattern);
                if matches!(change, RoadUpgrade::ReverseOneWay) {
                    format!("Reverse driving direction · {curbs}")
                } else {
                    let driving = |side: &[(LaneKind, f32)]| {
                        side.iter()
                            .filter(|&&(kind, _)| kind == LaneKind::Driving)
                            .count()
                    };
                    let forward = driving(&pattern.lanes_forward);
                    let backward = driving(&pattern.lanes_backward);
                    let (min, max) = pattern
                        .lanes()
                        .filter(|(kind, _, _)| *kind == LaneKind::Driving)
                        .fold((f32::INFINITY, 0.0_f32), |(min, max), (_, _, speed)| {
                            (min.min(speed), max.max(speed))
                        });
                    let speed = if min == max {
                        format!("{:.0} km/h", max * 3.6)
                    } else {
                        format!("{:.0}–{:.0} km/h", min * 3.6, max * 3.6)
                    };
                    format!(
                        "Driving lanes {forward} forward · {backward} backward · {speed} · {curbs}"
                    )
                }
            }
            (
                WorldCommand::MapSetJunctionRules {
                    junction, rules, ..
                },
                RoadEditPreview::JunctionRules(_),
            ) => {
                let map = sim.map();
                junction_rules_summary(&map, *junction, map.junction_rules(*junction), rules)
            }
            _ => unreachable!("traffic repair quote command"),
        };
        Ok(Self {
            command,
            preview,
            summary,
            curbs: None,
        })
    }

    fn committable(&self) -> bool {
        match &self.preview {
            RoadEditPreview::Upgrade(p) => p.projected_topology.is_none(),
            RoadEditPreview::JunctionRules(_) => true,
        }
    }
}

#[derive(Clone, Copy)]
struct Pending {
    generation: u64,
    after_sequence: u64,
    index: usize,
    key: EditKey,
    batch: Option<BatchId>,
}

impl Pending {
    fn queued_in(self, commands: &WorldCommands) -> bool {
        self.batch.is_none()
            && commands.as_ref().get(self.index).and_then(EditKey::of) == Some(self.key)
    }

    fn matches(self, receipt: &TrafficEditReceipt, batch: Option<BatchId>) -> bool {
        receipt.local
            && receipt.generation == self.generation
            && receipt.sequence > self.after_sequence
            && receipt.key == self.key
            && self.batch == batch
            && (batch.is_none() || receipt.command_index == self.index)
    }
}

struct DirectedSample {
    road: RoadID,
    lane: LaneID,
    revision: QueueRevision,
    sampled: Instant,
    queue: QueueExplanation,
    parking: Option<ParkingPressure>,
}

/// The pinned before readout of the open road and the comparison against its
/// first complete window after an edit.
#[derive(Default)]
pub(crate) struct FlowCompare {
    comparison: FlowComparison<FlowSnapshot>,
    /// Key of the road the before readout was pinned on.
    pinned: Option<u64>,
    /// A receipt arrived at this stamp; the edit counts from the next captured boundary.
    edited_at: Option<ViewStamp>,
    /// A receipt arrived while no road window was open to stamp it; the first
    /// boundary captured afterwards is already past the edit and starts the after window.
    unstamped: bool,
    edited: bool,
}

impl FlowCompare {
    pub(crate) fn before(&self) -> Option<&FlowSnapshot> {
        self.comparison.before_value()
    }

    /// Called every frame with the open road's ticket. A different road or a
    /// replaced world drops the baseline rather than comparing across them.
    pub(crate) fn observe(&mut self, ticket: Option<ViewTicket>) {
        self.comparison.observe_focus(ticket);
        let Some(ticket) = ticket.filter(|_| self.before().is_some()) else {
            *self = Self::default();
            return;
        };
        if std::mem::take(&mut self.unstamped) {
            self.comparison.mark_edit(ticket);
        }
        if let Some(at) = self.edited_at {
            let now = ticket.source;
            if now.edit_seq > at.edit_seq || now.elapsed_tick > at.elapsed_tick {
                self.comparison.mark_edit(ticket);
                self.edited_at = None;
            }
        }
    }

    /// Freeze the complete window as the before readout.
    pub(crate) fn pin(&mut self, ticket: ViewTicket, flow: &RoadFlow) -> bool {
        let Some(page) = ComparisonPage::from_read(ticket, flow.page()) else {
            return false;
        };
        self.comparison.pin(page);
        self.pinned = ticket.target.map(|(key, _)| key);
        self.edited_at = None;
        self.unstamped = false;
        self.edited = false;
        true
    }

    /// The receipt of an applied edit of `road` arrived; `ticket` is the open
    /// road window's, when there is one. It counts once a newer boundary is
    /// captured, so a window the edit only partly covers is never an after. A
    /// receipt for any other road than the pinned one is not this readout's edit.
    pub(crate) fn note_edit(&mut self, road: RoadID, ticket: Option<ViewTicket>) {
        if self.before().is_none() || self.pinned != Some(road.data().as_ffi()) {
            return;
        }
        self.edited = true;
        self.edited_at = ticket.map(|ticket| ticket.source);
        self.unstamped = ticket.is_none();
    }

    pub(crate) fn edited(&self) -> bool {
        self.edited
    }

    /// The current window, only when it is complete, equally covered and
    /// entirely after the edit.
    pub(crate) fn after(&self, ticket: ViewTicket, flow: &RoadFlow) -> Option<FlowSnapshot> {
        let page = ComparisonPage::from_read(ticket, flow.page())?;
        self.comparison.accepts_after(&page).then(|| flow.snapshot())
    }
}

#[derive(Default)]
pub(crate) struct TrafficRepairUi {
    target: Option<EditTarget>,
    quote: Option<Quote>,
    pending: Option<Pending>,
    receipt: Option<TrafficEditReceipt>,
    error: Option<(EditTarget, String)>,
    selected_lane: Option<LaneID>,
    approach: usize,
    movement: usize,
    sample: Option<DirectedSample>,
    watch: Option<(RoadID, LaneID)>,
    comparison: Comparison,
    selected_comparison: SelectedComparison,
    /// The camera was moved beside the junction window for the current target.
    framed: bool,
    flow: FlowCompare,
}

impl TrafficRepairUi {
    pub(crate) fn select(&mut self, target: Option<EditTarget>) {
        if self.target != target {
            self.target = target;
            self.quote = None;
            self.selected_comparison.invalidate();
            self.selected_lane = None;
            self.approach = 0;
            self.movement = 0;
            self.sample = None;
            self.framed = false;
        }
    }

    fn request(
        &mut self,
        sim: &Simulation,
        target: EditTarget,
        request: Result<RoadEditRequest, Rejection>,
    ) {
        self.set_quote(target, request.and_then(|request| Quote::new(sim, request)));
    }

    fn quoted_curbs(&self) -> Option<(CurbIntent, (RoadSides, RoadSides))> {
        let Quote {
            curbs: Some(curbs),
            preview: RoadEditPreview::Upgrade(preview),
            ..
        } = self.quote.as_ref()?
        else {
            return None;
        };
        Some((curbs.intent, preview.pattern.curb_sides()))
    }

    fn request_curbs(
        &mut self,
        sim: &Simulation,
        road: &Road,
        live: &LanePattern,
        picked: (Option<RoadSides>, Option<RoadSides>),
    ) {
        // Keep only explicit choices, using the sides shown in the refreshed quote.
        let (parking, sidewalks) = self.quoted_curbs().map_or_else(
            || (None, None),
            |(intent, (parking, sidewalks))| {
                (
                    intent.parking.map(|_| parking),
                    intent.sidewalks.map(|_| sidewalks),
                )
            },
        );
        let intent = CurbIntent {
            src: road.src,
            dst: road.dst,
            parking: picked.0.or(parking),
            sidewalks: picked.1.or(sidewalks),
            one_way: !live.allows_curb_parking(RoadSides::Both),
        };
        let stamp = road_edit_stamp(sim, road.id, &mut PrepareBudget::for_preview(PREVIEW_WORK));
        self.set_quote(
            EditTarget::Road(road.id),
            stamp.and_then(|stamp| intent.quote(sim, road.id, stamp)),
        );
    }

    fn set_quote(&mut self, target: EditTarget, result: Result<Quote, Rejection>) {
        self.quote = None;
        self.selected_comparison.invalidate();
        self.receipt = None;
        self.error = None;
        match result {
            Ok(quote) => self.quote = Some(quote),
            Err(reason) => {
                self.error = Some((
                    target,
                    command_message(target.command_name(), reason).into_owned(),
                ))
            }
        }
    }

    fn refresh_curb_quote(&mut self, sim: &Simulation, revalidate: bool) -> bool {
        let Some(
            previous @ Quote {
                command: WorldCommand::MapUpgradeRoad { road, expected, .. },
                curbs: Some(curbs),
                ..
            },
        ) = &self.quote
        else {
            return false;
        };
        let current = road_edit_stamp(sim, *road, &mut PrepareBudget::for_preview(PREVIEW_WORK));
        if !revalidate
            && current == Ok(*expected)
            && sim.map().frontage_revision() == curbs.frontage_revision
        {
            return false;
        }
        // Frontage and projected material can change while the target stamp stays equal.
        let target = EditTarget::Road(*road);
        let fresh = current.and_then(|stamp| curbs.intent.quote(sim, *road, stamp));
        match fresh {
            Ok(quote) if EditKey::of(&quote.command) == EditKey::of(&previous.command) => {
                self.quote = Some(quote);
                false
            }
            result => {
                self.set_quote(target, result);
                true
            }
        }
    }

    fn confirm(&mut self, sim: &Simulation, uiw: &UiWorld) {
        if self.pending.is_some() || !uiw.can_author() || !crate::session::world_interaction(uiw) {
            return;
        }
        if self.refresh_curb_quote(sim, true) {
            return;
        }
        let Some(quote) = self.quote.take() else {
            return;
        };
        if !quote.committable() {
            self.quote = Some(quote);
            return;
        }
        let key = EditKey::of(&quote.command).expect("traffic repair quote command");
        let index = uiw.commands().as_ref().len();
        // A local repair carries a guard: the driver re-checks the live world and
        // the quoted target revision immediately before applying it. A networked
        // session keeps the synchronized editor and its material-stamp checks.
        let queued = if uiw
            .try_read::<crate::network::NetworkState>()
            .is_none_or(|state| matches!(*state, crate::network::NetworkState::Singleplayer(_)))
        {
            crate::gui::overlays::cache::queue_guarded_repair(
                uiw,
                sim.info_world_token(),
                quote.command.clone(),
            )
        } else {
            uiw.commands().push(quote.command.clone());
            true
        };
        if !queued {
            // The frame's guard slot is taken; the quote stays for the next frame.
            self.quote = Some(quote);
            return;
        }
        self.pending = Some(Pending {
            generation: uiw.read::<SessionState>().generation,
            after_sequence: sim.read::<CommandOutcomes>().batch_seq(),
            index,
            key,
            batch: None,
        });
    }

    fn compare_quote(&mut self, sim: &Simulation) {
        if self.refresh_curb_quote(sim, true) {
            return;
        }
        self.selected_comparison.result = None;
        self.selected_comparison.request = self.quote.as_ref().map(|quote| quote.command.clone());
    }

    fn receive(&mut self, receipts: &[TrafficEditReceipt], batch: Option<BatchId>) {
        let Some(pending) = self.pending else { return };
        if let Some(receipt) = receipts
            .iter()
            .find(|receipt| pending.matches(receipt, batch))
        {
            self.pending = None;
            if let (EditTarget::Road(road), Ok(TrafficEditResult::Road(applied))) =
                (receipt.key.target, &receipt.result)
            {
                if applied.status == RoadEditStatus::Applied {
                    self.flow
                        .note_edit(road, crate::gui::inspect::inspect_road::current_ticket(road));
                }
            }
            self.receipt = Some(receipt.clone());
            self.sample = None;
        }
    }

    fn reject(&mut self, message: &str) {
        if let Some(pending) = self.pending.take() {
            self.error = Some((pending.key.target, message.to_owned()));
        }
    }

    fn show_result(
        &mut self,
        sim: &Simulation,
        uiw: &UiWorld,
        target: EditTarget,
        refreshed: bool,
    ) {
        if let Some((_, error)) = self.error.as_ref().filter(|(edit, _)| *edit == target) {
            textc(goryak::error(), error.clone());
        }
        if let Some(receipt) = self
            .receipt
            .as_ref()
            .filter(|receipt| receipt.key.target == target)
        {
            match &receipt.result {
                Ok(TrafficEditResult::Road(r)) => {
                    let status = status_text(r.status);
                    textc(
                        on_primary_container(),
                        format!(
                            "{status} · Charged {} · {} lane IDs retained",
                            r.debit,
                            r.retained_lanes.len()
                        ),
                    );
                }
                Ok(TrafficEditResult::Junction(r)) => {
                    textc(on_primary_container(), status_text(r.status))
                }
                Err(reason) => textc(
                    goryak::error(),
                    command_message(target.command_name(), *reason),
                ),
            }
        }
        if self
            .pending
            .is_some_and(|pending| pending.key.target == target)
        {
            textc(on_secondary_container(), "Waiting for simulation receipt");
        }
        if let Some(quote) = &self.quote {
            if !quote.summary.is_empty() {
                textc(on_primary_container(), quote.summary.clone());
            }
            match &quote.preview {
                RoadEditPreview::Upgrade(p) => {
                    textc(
                        on_primary_container(),
                        format!(
                            "Cost {} · {} lane IDs retained",
                            p.cost,
                            p.retained_lanes.len()
                        ),
                    );
                    textc(
                        on_secondary_container(),
                        format!(
                            "{} connected buildings · {} frontage lots · {} lane speed changes",
                            p.attached_buildings, p.attached_lots, p.changed_lane_costs
                        ),
                    );
                    if let Some(projection) = &p.projected_topology {
                        textc(
                            on_secondary_container(),
                            format!(
                                "{} nearby roads · {} additional roads{}",
                                projection.affected_roads.len(),
                                projection.omitted_roads,
                                if projection.crosses_water {
                                    " · Water crossing"
                                } else {
                                    ""
                                },
                            ),
                        );
                        textc(
                            goryak::error(),
                            "Live changes to road width are unavailable in this session.",
                        );
                    }
                }
                RoadEditPreview::JunctionRules(p) => {
                    textc(on_primary_container(), format!("Cost {}", p.cost));
                    if !p.changed {
                        textc(on_secondary_container(), "Rules already match");
                    }
                }
            }
            let enabled =
                !refreshed && quote.committable() && uiw.can_author() && self.pending.is_none();
            let mut compare_clicked = false;
            minrow(8.0, || {
                if enabled
                    && self.comparison.current.is_none()
                    && !self.selected_comparison.is_running()
                    && button_secondary("Compare quoted edit").show().clicked
                {
                    compare_clicked = true;
                }
                if enabled && button_primary("Confirm edit").show().clicked {
                    self.confirm(sim, uiw);
                }
                if button_secondary("Discard quote").show().clicked {
                    self.quote = None;
                }
            });
            if compare_clicked {
                self.compare_quote(sim);
            }
        }
        self.selected_comparison.render(uiw.read::<SessionState>().generation);
    }
}

/// A lane in player words: its heading and its place among the road's traffic lanes.
fn lane_name(map: &Map, lane: LaneID) -> String {
    let Some(entity) = map.get(lane) else {
        return "a lane that no longer exists".to_owned();
    };
    let heading = heading_name(entity.points.last().xy() - entity.points.first().xy());
    let place = map.get(entity.parent).and_then(|road| {
        road.lanes_iter()
            .filter(|&(_, kind)| matches!(kind, LaneKind::Driving | LaneKind::Bus))
            .position(|(id, _)| id == lane)
    });
    place.map_or_else(
        || format!("{heading} lane"),
        |place| format!("{heading} lane {}", place + 1),
    )
}

fn owner_label(owner: simulation::transportation::TraversalOwner) -> &'static str {
    use simulation::transportation::TraversalOwner::*;
    match owner {
        Human(_) => "a pedestrian",
        Vehicle(_) => "another vehicle",
        Train(_) => "a train",
    }
}

impl TrafficRepairUi {
    /// The before readout, the edit, and the first complete window after it.
    fn render_flow(&mut self, road: &Road) {
        let ticket = current_ticket(road.id);
        self.flow.observe(ticket);
        let flow = current_flow(road.id);
        mincolumn(3.0, || {
            textc(on_primary_container(), "Before and after");
            let (Some(ticket), Some(flow)) = (ticket, flow.as_ref()) else {
                textc(on_secondary_container(), "Reading traffic…");
                return;
            };
            let Some(before) = self.flow.before().copied() else {
                let ready = ComparisonPage::from_read(ticket, flow.page()).is_some();
                textc(
                    on_secondary_container(),
                    if ready {
                        "Ten complete game minutes are ready to pin"
                    } else {
                        "Needs ten complete game minutes of coverage"
                    },
                );
                if ready && button_secondary("Pin traffic readout as before").show().clicked {
                    self.flow.pin(ticket, flow);
                }
                return;
            };
            for line in comparison_lines("Before", &before, road) {
                textc(on_secondary_container(), line);
            }
            match self.flow.after(ticket, flow) {
                Some(after) => {
                    for line in comparison_lines("After the edit", &after, road) {
                        textc(on_secondary_container(), line);
                    }
                    for line in delta_lines(&before, &after, road) {
                        textc(on_primary_container(), line);
                    }
                }
                None if self.flow.edited() => textc(
                    on_secondary_container(),
                    "After the edit · waiting for ten complete game minutes since it",
                ),
                None => textc(on_secondary_container(), "Edit the road to compare"),
            }
            if button_secondary("Discard before readout").show().clicked {
                self.flow = FlowCompare::default();
            }
        });
    }
}

fn comparison_lines(label: &str, snapshot: &FlowSnapshot, road: &Road) -> Vec<String> {
    let minutes = (snapshot.interval.end_tick - snapshot.interval.start_tick)
        / prototypes::TICKS_PER_MINUTE;
    let mut lines = vec![format!("{label} · {minutes} game min")];
    lines.extend(direction_lines(snapshot.directions, snapshot.lanes, road));
    lines
}

/// Speed and volume change per direction, only where both sides measured it.
fn delta_lines(before: &FlowSnapshot, after: &FlowSnapshot, road: &Road) -> Vec<String> {
    let forward = road_heading(road);
    let mut lines = Vec::new();
    for (side, heading) in [forward, -forward].into_iter().enumerate() {
        if before.lanes[side] == 0 {
            continue;
        }
        let (was, now) = (before.directions[side], after.directions[side]);
        let mut parts = Vec::new();
        if let Some((was, now)) = was.speed_percent().zip(now.speed_percent()) {
            parts.push(format!("speed {was:.0}% → {now:.0}% of limit"));
        }
        if let Some((was, now)) = was.entries_per_minute().zip(now.entries_per_minute()) {
            parts.push(format!("entries {was:.1} → {now:.1} per min"));
        }
        if !parts.is_empty() {
            lines.push(format!("{}: {}", heading_name(heading), parts.join(" · ")));
        }
    }
    lines
}

fn status_text(status: RoadEditStatus) -> &'static str {
    match status {
        RoadEditStatus::Applied => "Applied",
        RoadEditStatus::NoChange => "No change",
    }
}

pub(crate) fn reset(uiw: &UiWorld, _: u64) {
    let mut state = uiw.write::<TrafficRepairUi>();
    let current = state.comparison.current.take();
    if let Some(job) = &current {
        job.cancel.store(true, Ordering::Relaxed);
    }
    let selected = state.selected_comparison.job.take();
    if let Some(job) = &selected {
        job.cancel.store(true, Ordering::Relaxed);
    }
    *state = TrafficRepairUi {
        comparison: Comparison {
            current,
            result: None,
        },
        selected_comparison: SelectedComparison { job: selected, ..Default::default() },
        ..Default::default()
    };
}

pub(crate) fn worker_batch_queued(uiw: &UiWorld, commands: &WorldCommands) -> bool {
    uiw.read::<TrafficRepairUi>()
        .pending
        .is_some_and(|p| p.queued_in(commands))
}

pub(crate) fn bind_worker_batch(uiw: &UiWorld, id: BatchId) {
    if let Some(pending) = &mut uiw.write::<TrafficRepairUi>().pending {
        if pending.batch.is_none() && pending.generation == id.generation {
            pending.batch = Some(id);
        }
    }
}

pub(crate) fn receive_worker_batch(uiw: &UiWorld, batch: &AppliedBatch) {
    uiw.write::<TrafficRepairUi>()
        .receive(&batch.traffic_edits, Some(batch.id));
}

#[cfg(feature = "multiplayer")]
pub(crate) fn receive_network(uiw: &UiWorld, receipts: &[TrafficEditReceipt]) {
    uiw.write::<TrafficRepairUi>().receive(receipts, None);
}

pub(crate) fn reject_local_batch(uiw: &UiWorld, commands: &WorldCommands) {
    if worker_batch_queued(uiw, commands) {
        uiw.write::<TrafficRepairUi>()
            .reject("The edit exceeds the simulation's batch limit.");
    }
}

/// The worker would not take a staged batch (stopped, or the world was
/// replaced): the repair is not coming back with a receipt.
pub(crate) fn reject_unsent_batch(uiw: &UiWorld, commands: &WorldCommands) {
    if worker_batch_queued(uiw, commands) {
        uiw.write::<TrafficRepairUi>()
            .reject("The simulation did not take the edit. Preview it again to retry.");
    }
}

pub(crate) fn reject_worker_batch(uiw: &UiWorld, id: BatchId, error: &str) {
    let mut state = uiw.write::<TrafficRepairUi>();
    if state.pending.is_some_and(|p| p.batch == Some(id)) {
        state.reject(error);
    }
}

pub(crate) fn render_road(uiw: &UiWorld, sim: &Simulation, map: &Map, road: &Road) {
    let target = EditTarget::Road(road.id);
    let mut state = uiw.write::<TrafficRepairUi>();
    state.select(Some(target));
    let refreshed = state.refresh_curb_quote(sim, false);
    let lanes: Vec<_> = road
        .lanes_iter()
        .filter_map(|(lane, kind)| (kind == LaneKind::Driving).then_some(lane))
        .take(32)
        .collect();

    if lanes.is_empty() {
        return;
    }
    let selected = state
        .selected_lane
        .and_then(|lane| lanes.iter().position(|&id| id == lane))
        .unwrap_or(0);
    mincolumn(4.0, || {
        minrow(8.0, || {
            textc(on_primary_container(), "Directed traffic");
            if lanes.len() > 1 && button_secondary("Next lane").show().clicked {
                state.selected_lane = Some(lanes[(selected + 1) % lanes.len()]);
            } else {
                state.selected_lane = Some(lanes[selected]);
            }
        });
        let lane = state.selected_lane.unwrap();
        if let Some(lane) = map.get(lane) {
            textc(
                on_secondary_container(),
                format!(
                    "Lane {} of {} · heading {}",
                    selected + 1,
                    lanes.len(),
                    compass_name(lane.points.last_dir().map_or(Vec2::Y, |dir| dir.xy())),
                ),
            );
        }
        if let Some(sample) = &state.sample {
            if sample.lane == lane && sample.revision == QueueRevision::current(map) {
                render_diagnostics(uiw, sim, sample);
            }
        }
    });

    if road.lanes_iter().any(|(_, kind)| kind == LaneKind::Tram) {
        textc(
            on_secondary_container(),
            "Road repair edits are unavailable on streets with tram tracks.",
        );
        return;
    }

    mincolumn(4.0, || {
        textc(on_primary_container(), "Road repair");
        if state.pending.is_none() && uiw.can_author() {
            let pattern = road.pattern(map.lanes());
            minrow(6.0, || {
                let one_way = pattern
                    .lanes_forward
                    .iter()
                    .any(|&(kind, _)| kind == LaneKind::Driving)
                    != pattern
                        .lanes_backward
                        .iter()
                        .any(|&(kind, _)| kind == LaneKind::Driving);
                for (change, label) in [(-2.0, "Lower speed"), (2.0, "Raise speed")] {
                    if button_secondary(label).show().clicked {
                        state.request(
                            sim,
                            target,
                            road_request(sim, road.id, speed_upgrade(road, map, change)),
                        );
                    }
                }
                if one_way && button_secondary("Reverse traffic").show().clicked {
                    state.request(
                        sim,
                        target,
                        road_request(sim, road.id, RoadUpgrade::ReverseOneWay),
                    );
                }
            });
            // Parking and sidewalks can be switched per side without touching the traffic lanes.
            if road.allows_motor_access() && !pattern.lanes().any(|(kind, _, _)| kind.is_rail()) {
                textc(
                    on_secondary_container(),
                    "Left and right face along the green map arrow",
                );
                let (parking, sidewalks) = state
                    .quoted_curbs()
                    .map_or_else(|| pattern.curb_sides(), |(_, sides)| sides);
                // A local one-way street keeps a sidewalk on both sides: its layout has no other.
                let fixed_sidewalks = pattern.local_one_way;
                let picked = (
                    // Parking goes beside a driving lane, on whichever side that is.
                    sides_picker("Parking", parking, |sides| pattern.allows_curb_parking(sides)),
                    if fixed_sidewalks {
                        textc(
                            on_secondary_container(),
                            "Local one-way streets keep both sidewalks",
                        );
                        None
                    } else {
                        sides_picker("Sidewalks", sidewalks, |_| true)
                    },
                );
                if picked.0.is_some() || picked.1.is_some() {
                    state.request_curbs(sim, road, &pattern, picked);
                }
            }
            minrow(6.0, || {
                for (widen, label) in [
                    (false, "Preview narrower road"),
                    (true, "Preview wider road"),
                ] {
                    if let Some(change) = change_width(&pattern, widen) {
                        if button_secondary(label).show().clicked {
                            state.request(sim, target, road_request(sim, road.id, change));
                        }
                    }
                }
            });
        }
        state.show_result(sim, uiw, target, refreshed);
        state.render_flow(road);
        let can_start = !state.selected_comparison.is_running();
        state
            .comparison
            .render(uiw.read::<SessionState>().generation, can_start);
    });
}

fn change_width(pattern: &LanePattern, widen: bool) -> Option<RoadUpgrade> {
    let mut next = pattern.clone();
    for side in [&mut next.lanes_forward, &mut next.lanes_backward] {
        let count = side
            .iter()
            .take_while(|&&(kind, _)| kind == LaneKind::Driving)
            .count();
        if count == 0 {
            continue;
        }
        if widen && count < 3 {
            side.insert(0, side[0]);
        } else if !widen && count > 1 {
            side.remove(0);
        } else {
            return None;
        }
    }
    Some(RoadUpgrade::Replace(next))
}

fn speed_upgrade(road: &Road, map: &Map, delta: f32) -> RoadUpgrade {
    let mut pattern = road.pattern(map.lanes());
    for (kind, speed) in pattern
        .lanes_forward
        .iter_mut()
        .chain(&mut pattern.lanes_backward)
    {
        if *kind == LaneKind::Driving {
            *speed = (*speed + delta).clamp(4.0, 40.0);
        }
    }
    RoadUpgrade::Replace(pattern)
}

fn road_request(
    sim: &Simulation,
    road: RoadID,
    change: RoadUpgrade,
) -> Result<RoadEditRequest, Rejection> {
    let expected = road_edit_stamp(sim, road, &mut PrepareBudget::for_preview(PREVIEW_WORK))?;
    Ok(RoadEditRequest::Upgrade {
        road,
        expected,
        change,
    })
}

fn junction_request(
    sim: &Simulation,
    junction: IntersectionID,
    approaches: Vec<(RoadID, ApproachRole)>,
    forbidden: Vec<TurnID>,
) -> Result<RoadEditRequest, Rejection> {
    let rules =
        JunctionRules::new(approaches, forbidden).map_err(Rejection::InvalidJunctionRules)?;
    let expected =
        junction_edit_stamp(sim, junction, &mut PrepareBudget::for_preview(PREVIEW_WORK))?;
    Ok(RoadEditRequest::JunctionRules {
        junction,
        expected,
        rules,
    })
}

/// What a rules change does, in the names the player sees in the window.
fn junction_rules_summary(
    map: &Map,
    junction: IntersectionID,
    current: Option<&JunctionRules>,
    rules: &JunctionRules,
) -> String {
    let mut changes = Vec::new();
    for (road, role) in rules.approaches() {
        if current.and_then(|previous| previous.role(*road)) != Some(*role) {
            changes.push(format!(
                "{} approach becomes {role:?}",
                approach_side(map, junction, *road)
            ));
        }
    }
    for (road, _) in current.into_iter().flat_map(JunctionRules::approaches) {
        if rules.role(*road).is_none() {
            changes.push(format!(
                "{} approach returns to Default",
                approach_side(map, junction, *road)
            ));
        }
    }
    for turn in rules.forbidden() {
        if current.is_none_or(|previous| previous.allows(*turn)) {
            changes.push(format!("Restrict {}", turn_label(map, *turn)));
        }
    }
    for turn in current.into_iter().flat_map(JunctionRules::forbidden) {
        if rules.allows(*turn) {
            changes.push(format!("Restore {}", turn_label(map, *turn)));
        }
    }
    changes.join(" · ")
}

/// Compass side of the junction a road leaves on, or a neutral word for a road that is gone.
fn approach_side(map: &Map, junction: IntersectionID, road: RoadID) -> &'static str {
    match map.get(road) {
        Some(road) if road.src == junction || road.dst == junction => {
            compass_name(road.dir_from(junction))
        }
        _ => "Removed",
    }
}

/// "Turn: East to North, lane 1 of 2": the side the traffic comes from, the side it leaves
/// on, and the position of its lane among the driving lanes entering from that side.
fn turn_label(map: &Map, turn: TurnID) -> String {
    let (Some(from), Some(to)) = (map.get(turn.src), map.get(turn.dst)) else {
        return "Turn (road changed)".to_string();
    };
    let (from_side, to_side) = (
        approach_side(map, turn.parent, from.parent),
        approach_side(map, turn.parent, to.parent),
    );
    let lane = map
        .get(from.parent)
        .filter(|road| road.src == turn.parent || road.dst == turn.parent)
        .map(|road| {
            let driving: Vec<_> = road
                .incoming_lanes_to(turn.parent)
                .iter()
                .filter(|&&(_, kind)| kind == LaneKind::Driving)
                .collect();
            let at = driving.iter().position(|&&(id, _)| id == turn.src);
            format!(
                ", lane {} of {}",
                at.map_or(1, |at| at + 1),
                driving.len().max(1)
            )
        });
    let u_turn = if from.parent == to.parent {
        " (U-turn)"
    } else {
        ""
    };
    format!(
        "Turn: {from_side} to {to_side}{u_turn}{}",
        lane.unwrap_or_default()
    )
}

/// Roads that carry traffic into the junction, in the order the rules window cycles them.
fn junction_approaches(map: &Map, id: IntersectionID) -> Vec<RoadID> {
    let Some(junction) = map.get(id) else {
        return Vec::new();
    };
    junction
        .roads
        .iter()
        .copied()
        .filter(|&road| {
            map.get(road).is_some_and(|road| {
                road.incoming_lanes_to(id)
                    .iter()
                    .any(|&(_, kind)| kind == LaneKind::Driving)
            })
        })
        .take(32)
        .collect()
}

/// Eight-point compass name of a direction on the map, where +y is north.
fn compass_name(dir: Vec2) -> &'static str {
    const NAMES: [&str; 8] = [
        "North",
        "Northeast",
        "East",
        "Southeast",
        "South",
        "Southwest",
        "West",
        "Northwest",
    ];
    let bearing = dir.x.atan2(dir.y).to_degrees().rem_euclid(360.0);
    NAMES[((bearing + 22.5) / 45.0) as usize % 8]
}

/// "North — Street (2 lanes)": where the road leaves the junction, what it is and how wide.
/// Roads carry no names, so the kind stands in for one.
fn approach_label(map: &Map, junction: IntersectionID, road: &Road) -> String {
    let details = crate::gui::inspect::inspect_road::RoadDetails::new(map, road);
    let lanes = match details.driving {
        0 => String::new(),
        1 => " (1 lane)".to_string(),
        n if road.is_one_way() => format!(" ({n} lanes, one-way)"),
        n => format!(" ({n} lanes)"),
    };
    format!(
        "{} — {}{lanes}",
        compass_name(road.dir_from(junction)),
        details.kind
    )
}

/// Tint the road being edited, outline its edges and point an arrow into the junction at
/// the mouth, where the road meets the junction surface.
fn draw_approach(draw: &mut ImmediateDraw, map: &Map, junction: IntersectionID, road: RoadID) {
    let Some(road) = map.get(road) else {
        return;
    };
    let color: LinearColor = simulation::colors().gui_primary.into();
    let points = road.interfaced_points();
    let width = road.width.max(2.0);
    draw_path(draw, points, width, color.a(0.5));
    draw_edges(draw, points, width * 0.5, 0.9, color);
    let away = road.dir_from(junction);
    let mouth = if road.src == junction {
        points.first()
    } else {
        points.last()
    };
    let size = (road.width * 0.6).clamp(3.0, 8.0);
    let tip = mouth;
    let tail = tip + away.z0() * (size * 3.0);
    let side = away.perpendicular().z0() * size * 0.7;
    let head = tip + away.z0() * size;
    draw.line(tail.up(0.9), tip.up(0.9), 1.0).color(color);
    draw.line((head - side).up(0.9), tip.up(0.9), 1.0)
        .color(color);
    draw.line((head + side).up(0.9), tip.up(0.9), 1.0)
        .color(color);
}

/// Opaque lines `half` metres either side of `points`.
fn draw_edges(
    draw: &mut ImmediateDraw,
    points: &PolyLine3,
    half: f32,
    width: f32,
    color: LinearColor,
) {
    let stride = points.len().div_ceil(127).max(1);
    let mut sample: Vec<_> = points.iter().step_by(stride).copied().collect();
    let last = points.last();
    if sample.last().copied() != Some(last) {
        sample.push(last);
    }
    if sample.len() < 2 {
        return;
    }
    let normals: Vec<_> = (0..sample.len())
        .map(|i| {
            let before = sample[i.saturating_sub(1)];
            let after = sample[(i + 1).min(sample.len() - 1)];
            (after - before)
                .xy()
                .try_normalize()
                .unwrap_or(Vec2::X)
                .perpendicular()
                .z0()
        })
        .collect();
    for side in [-half, half] {
        let edge: Vec<_> = sample
            .iter()
            .zip(&normals)
            .map(|(&p, &n)| (p + n * side).up(0.7))
            .collect();
        draw.polyline(edge, width, false).color(color);
    }
}

/// Fraction of the screen where the junction is put, beside the centered rules window.
const FRAME_AT: Vec2 = Vec2::new(0.15, 0.42);
/// The rules window keeps this width, so its buttons do not move as its text changes.
const WINDOW_WIDTH: f32 = 520.0;

/// Camera target that shows `focus` at `FRAME_AT` on screen, for the camera as it will be
/// once it reaches its target.
fn junction_frame_target(camera: &Camera, focus: Vec3) -> Option<Vec3> {
    let mut at_focus = *camera;
    at_focus.pos = focus;
    at_focus.update();
    let ray = at_focus.unproj_ray(vec2(
        at_focus.viewport_w * FRAME_AT.x,
        at_focus.viewport_h * FRAME_AT.y,
    ))?;
    if ray.dir.z.abs() < 1e-3 {
        return None;
    }
    let t = (focus.z - ray.from.z) / ray.dir.z;
    if t <= 0.0 {
        return None;
    }
    // The ground point now at `FRAME_AT` has to move to the focus.
    Some(focus * 2.0 - (ray.from + ray.dir * t))
}

fn frame_junction_beside_window(uiw: &UiWorld, focus: Vec3) {
    let mut orbit = uiw.camera_mut();
    orbit.targetdist = orbit.targetdist.clamp(40.0, 220.0);
    let mut target = orbit.camera;
    target.pos = orbit.targetpos;
    target.yaw = orbit.targetyaw;
    target.pitch = orbit.targetpitch;
    target.dist = orbit.targetdist;
    if let Some(pos) = junction_frame_target(&target, focus) {
        orbit.targetpos = pos;
    }
}

pub(crate) fn render_junction(uiw: &UiWorld, sim: &Simulation, id: IntersectionID) -> bool {
    let map = sim.map();
    let Some(junction) = map.get(id) else {
        return false;
    };
    let target = EditTarget::Junction(id);
    let mut state = uiw.write::<TrafficRepairUi>();
    state.select(Some(target));
    if !state.framed {
        state.framed = true;
        frame_junction_beside_window(uiw, junction.pos);
    }
    let rules = map.junction_rules(id).cloned().unwrap_or_default();
    let approaches = junction_approaches(&map, id);
    let turns: Vec<_> = junction
        .turns()
        .filter(|turn| turn.kind == TurnKind::Driving)
        .map(|turn| turn.id)
        .chain(rules.forbidden().iter().copied())
        .take(256)
        .collect();

    let mut opened = true;
    goryak::Window {
        title: "Junction rules (Experimental)".into(),
        pad: yakui::widgets::Pad::all(14.0),
        radius: 10.0,
        opened: &mut opened,
        child_spacing: 10.0,
    }
    .show(|| {
        constrained(
            Constraints {
                min: UiVec2::new(WINDOW_WIDTH, 0.0),
                max: UiVec2::new(WINDOW_WIDTH, f32::INFINITY),
            },
            || {
                mincolumn(10.0, || {
                    let author = uiw.can_author() && state.pending.is_none();
                    if let Some(&road) = approaches.get(state.approach % approaches.len().max(1)) {
                        mincolumn(4.0, || {
                            let role = match rules.role(road) {
                                Some(ApproachRole::Priority) => "Priority",
                                Some(ApproachRole::Yield) => "Yield",
                                Some(ApproachRole::Stop) => "Stop",
                                None => "Default",
                            };
                            let name = map.get(road).map_or_else(
                                || "Removed road".to_string(),
                                |r| approach_label(&map, id, r),
                            );
                            textc(
                                on_primary_container(),
                                format!(
                                    "Approach {} of {} · {name} · {role}",
                                    state.approach % approaches.len() + 1,
                                    approaches.len()
                                ),
                            );
                            if approaches.len() > 1
                                && button_secondary("Next approach").show().clicked
                            {
                                state.approach = (state.approach + 1) % approaches.len();
                            }
                            if author {
                                minrow(6.0, || {
                                    for (role, label) in [
                                        (None, "Default"),
                                        (Some(ApproachRole::Priority), "Priority"),
                                        (Some(ApproachRole::Yield), "Yield"),
                                        (Some(ApproachRole::Stop), "Stop"),
                                    ] {
                                        if button_secondary(label).show().clicked {
                                            let mut approaches = rules.approaches().to_vec();
                                            approaches.retain(|&(approach, _)| approach != road);
                                            if let Some(role) = role {
                                                approaches.push((road, role));
                                            }
                                            state.request(
                                                sim,
                                                target,
                                                junction_request(
                                                    sim,
                                                    id,
                                                    approaches,
                                                    rules.forbidden().to_vec(),
                                                ),
                                            );
                                        }
                                    }
                                });
                            }
                        });
                    }
                    if let Some(&turn) = turns.get(state.movement % turns.len().max(1)) {
                        mincolumn(4.0, || {
                            let allowed = rules.allows(turn);
                            textc(
                                on_primary_container(),
                                format!(
                                    "{} · {}",
                                    turn_label(&map, turn),
                                    if allowed { "Allowed" } else { "Restricted" }
                                ),
                            );
                            minrow(6.0, || {
                                if turns.len() > 1 && button_secondary("Next turn").show().clicked {
                                    state.movement = (state.movement + 1) % turns.len();
                                }
                                let action = if allowed {
                                    "Restrict turn"
                                } else {
                                    "Restore turn"
                                };
                                if author && button_secondary(action).show().clicked {
                                    let mut forbidden = rules.forbidden().to_vec();
                                    if allowed {
                                        forbidden.push(turn);
                                    } else {
                                        forbidden.retain(|&old| old != turn);
                                    }
                                    state.request(
                                        sim,
                                        target,
                                        junction_request(
                                            sim,
                                            id,
                                            rules.approaches().to_vec(),
                                            forbidden,
                                        ),
                                    );
                                }
                            });
                        });
                    }
                    state.show_result(sim, uiw, target, false);
                    let can_start = !state.selected_comparison.is_running();
                    state
                        .comparison
                        .render(uiw.read::<SessionState>().generation, can_start);
                });
            },
        );
    });
    opened
}

fn render_diagnostics(uiw: &UiWorld, sim: &Simulation, sample: &DirectedSample) {
    let queue = &sample.queue;
    match queue.coverage {
        QueueCoverage::Complete | QueueCoverage::Truncated => {
            textc(
                on_secondary_container(),
                format!(
                    "{} at stop line · {} standing midblock",
                    queue.stop_line.len(),
                    queue.midblock
                ),
            );
        }
        _ => textc(
            on_secondary_container(),
            "Waiting for a directed traffic sample",
        ),
    }
    if let Some(&id) = queue.stop_line.first().filter(|&&id| sim.get(id).is_some()) {
        if button_secondary("Inspect lead vehicle").show().clicked {
            crate::gui::inspect::focus_entity(uiw, sim, id.into());
        }
    }
    let map = sim.map();
    if let Some(turn) = queue.requested_turn {
        textc(
            on_secondary_container(),
            format!("Requested {}", turn_label(&sim.map(), turn)),
        );
    }
    if let Some(reason) = queue.reason {
        let time = queue.hold_age_ticks.map_or(String::new(), |ticks| {
            format!(
                " · {:.1} game min",
                ticks as f64 / prototypes::TICKS_PER_MINUTE as f64
            )
        });
        textc(
            on_primary_container(),
            format!("{}{time}", hold_label(reason)),
        );
    }
    for (place, hop) in queue.chain.iter().enumerate() {
        if let Some(blocker) = hop.blocker {
            textc(
                on_secondary_container(),
                format!(
                    "Vehicle {} in the chain · {} · held by {}",
                    place + 1,
                    hold_label(hop.reason),
                    owner_label(blocker)
                ),
            );
        }
    }
    match queue.chain_end {
        BlockerChainEnd::Cycle(_) => textc(goryak::error(), "Blockers form a cycle"),
        BlockerChainEnd::Truncated => textc(
            on_secondary_container(),
            "Blocker chain exceeds the read limit",
        ),
        BlockerChainEnd::Unseen if !queue.stop_line.is_empty() => textc(
            on_secondary_container(),
            "Waiting for a blocker observation",
        ),
        _ => {}
    }
    if queue.coverage == QueueCoverage::Truncated || queue.omitted_holds > 0 {
        textc(
            on_secondary_container(),
            format!(
                "Partial observation · {} occupants, {} holds, {} alternatives omitted",
                queue.omitted_occupants, queue.omitted_holds, queue.omitted_alternatives
            ),
        );
    }
    for turn in &queue.alternatives {
        textc(
            on_secondary_container(),
            format!("Open alternative · {}", turn_label(&sim.map(), *turn)),
        );
    }
    if let Some(parking) = sample.parking {
        let label = match parking.availability {
            ParkingAvailability::NoCurb => "No curb parking",
            ParkingAvailability::NoLocalAccess => "No curb access",
            ParkingAvailability::Free => "Curb space available",
            ParkingAvailability::Full => "Curb parking full",
            ParkingAvailability::Truncated => "Partial curb count",
        };
        textc(on_primary_container(), label);
        if parking.total > 0 {
            textc(
                on_secondary_container(),
                format!(
                    "{} parked · {} reserved ({} inbound) · {} free",
                    parking.parked, parking.reserved, parking.reserved_inbound, parking.free
                ),
            );
        }
        if let Some(search) = parking.search.filter(|search| search.attempts > 0) {
            textc(
                on_secondary_container(),
                format!(
                    "{} observed parking searches · {} exhausted · {} found another road",
                    search.attempts, search.exhausted, search.other_road
                ),
            );
        }
        if parking.omitted_spots + parking.omitted_lanes + parking.unclassified_reservations > 0 {
            textc(
                on_secondary_container(),
                format!(
                    "{} spaces, {} lanes omitted · {} unclassified reservations",
                    parking.omitted_spots, parking.omitted_lanes, parking.unclassified_reservations
                ),
            );
        }
    }
}

pub(crate) fn hold_label(reason: QueueHoldReason) -> &'static str {
    match reason {
        QueueHoldReason::Leader(_) => "Vehicle ahead",
        QueueHoldReason::Pedestrian(_) => "Pedestrian crossing",
        QueueHoldReason::Conflict(_) => "Conflicting movement",
        QueueHoldReason::ExitFull => "Receiving lane full",
        QueueHoldReason::Signal => "Traffic signal",
        QueueHoldReason::Grant => "Tram crossing reserved",
        QueueHoldReason::StopDwell => "Stop sign dwell",
        QueueHoldReason::BusDwell => "Bus stop dwell",
        QueueHoldReason::InvalidTraversal => "Movement changed",
        QueueHoldReason::NoRoute => "Route unavailable",
        QueueHoldReason::Unknown => "Hold reason unknown",
    }
}

pub(crate) fn draw_arrow(draw: &mut ImmediateDraw, points: &PolyLine3, color: LinearColor) {
    draw_arrow_at(draw, points, 0.72, color);
}

fn draw_arrow_at(draw: &mut ImmediateDraw, points: &PolyLine3, along: f32, color: LinearColor) {
    let length = points.length();
    let (tip, heading) = points.point_dir_along(length * along);
    let Some(dir) = heading.xy().try_normalize() else {
        return;
    };
    let size = (length * 0.15).clamp(0.6, 2.8);
    let back = tip - dir.z0() * size;
    let side = dir.perpendicular().z0() * (size * 0.55);
    draw.line((back - side).up(0.65), tip.up(0.65), 0.38)
        .color(color);
    draw.line((back + side).up(0.65), tip.up(0.65), 0.38)
        .color(color);
}

pub(crate) fn draw_selected(sim: &Simulation, uiw: &UiWorld, draw: &mut ImmediateDraw) {
    profiling::scope!("traffic repair overlay");
    use crate::gui::{roadeditor::RoadEditorResource, InspectedBuilding, InspectedEntity, Tool};
    use simulation::transportation::queue_diagnostics::{
        unwatch_parking, unwatch_queue, watch_parking, watch_queue,
    };

    let Some(mut state) = uiw.try_write::<TrafficRepairUi>() else {
        return;
    };
    let map = sim.map();
    let hidden = uiw.read::<crate::gui::GuiState>().hidden;
    let selected = match *uiw.read::<Tool>() {
        _ if hidden => None,
        Tool::Hand
            if uiw.read::<InspectedBuilding>().e.is_none()
                && uiw.read::<InspectedEntity>().e.is_none() =>
        {
            uiw.read::<InspectedRoad>()
                .0
                .filter(|&id| map.get(id).is_some())
                .map(EditTarget::Road)
        }
        Tool::RoadEditor => uiw
            .read::<RoadEditorResource>()
            .inspect
            .as_ref()
            .map(|intersection| intersection.id)
            .filter(|&id| map.get(id).is_some())
            .map(EditTarget::Junction),
        _ => None,
    };
    state.select(selected);
    if let Some(EditTarget::Junction(id)) = selected {
        let approaches = junction_approaches(&map, id);
        if let Some(&road) = approaches.get(state.approach % approaches.len().max(1)) {
            draw_approach(draw, &map, id, road);
        }
    }
    let requested = selected.and_then(|target| {
        let EditTarget::Road(id) = target else {
            return None;
        };
        let road = map.get(id)?;
        let lane = state
            .selected_lane
            .filter(|&lane| {
                map.get(lane)
                    .is_some_and(|lane| lane.parent == id && lane.kind == LaneKind::Driving)
            })
            .or_else(|| {
                road.lanes_iter()
                    .find_map(|(lane, kind)| (kind == LaneKind::Driving).then_some(lane))
            })?;
        Some((id, lane))
    });
    if state.watch.is_some_and(|watch| Some(watch) != requested) {
        let (road, lane) = state.watch.take().unwrap();
        unwatch_queue(sim, lane);
        if requested.is_none_or(|(id, _)| id != road) {
            unwatch_parking(sim, road);
        }
    }
    if let Some((road, lane)) = requested {
        if state.watch.is_none() {
            watch_queue(sim, lane);
            watch_parking(sim, road);
            state.watch = Some((road, lane));
        }
        state.selected_lane = Some(lane);
        let now = Instant::now();
        let revision = QueueRevision::current(&map);
        if state.sample.as_ref().is_none_or(|sample| {
            sample.road != road
                || sample.lane != lane
                || sample.revision != revision
                || now - sample.sampled >= SAMPLE_INTERVAL
        }) {
            state.sample = Some(DirectedSample {
                road,
                lane,
                revision,
                sampled: now,
                queue: explain_queue(sim, lane, revision, QueueLimits::default()),
                parking: parking_pressure(sim, road, QueueLimits::default()),
            });
        }
        let queue = &state.sample.as_ref().unwrap().queue;
        if let Some(lane) = map.get(lane) {
            let color = if queue.stop_line.is_empty() {
                simulation::colors().gui_primary
            } else {
                simulation::colors().gui_danger
            };
            draw_path(draw, &lane.points, 0.85, color.into());
            draw_arrow(draw, &lane.points, color.into());
            if let Some(offset) = queue.head_offset {
                draw.stroke_circle(lane.points.point_along(offset).up(0.75), 2.5, 0.55)
                    .color(color);
            }
        }
        for &turn in &queue.alternatives {
            if let Some(turn) = map
                .get(turn.parent)
                .and_then(|junction| junction.find_turn(turn))
            {
                let color = simulation::colors().gui_success.into();
                draw_path(draw, &turn.points, 0.50, color);
                draw_arrow(draw, &turn.points, color);
            }
        }
    }
    let color = simulation::colors().gui_success;
    let projected = state.quote.as_ref().and_then(|quote| {
        let RoadEditPreview::Upgrade(preview) = &quote.preview else {
            return None;
        };
        draw_curb_preview(draw, &preview.pattern, &preview.deck, color);
        Some(&preview.deck)
    });
    let deck = projected.or_else(|| {
        let (road, _) = requested?;
        let road = map.get(road)?;
        road.lanes_iter()
            .all(|(_, kind)| !kind.is_rail() && !kind.is_tram())
            .then(|| road.interfaced_points())
    });
    if let Some(deck) = deck {
        draw_arrow_at(draw, deck, 0.4, color.into());
    }
}

fn draw_path(draw: &mut ImmediateDraw, points: &PolyLine3, width: f32, color: LinearColor) {
    // At most 128 vertices per observed path, including both endpoints.
    let stride = points.len().div_ceil(127).max(1);
    let mut sample: Vec<_> = points.iter().step_by(stride).map(|p| p.up(0.6)).collect();
    let last = points.last().up(0.6);
    if sample.last().copied() != Some(last) {
        sample.push(last);
    }
    if sample.len() >= 2 {
        draw.polyline(sample, width, false).color(color);
    }
}

#[derive(Default)]
struct Comparison {
    current: Option<ComparisonJob<RepairComparison>>,
    result: Option<Result<RepairComparison, String>>,
}

struct ComparisonJob<R> {
    generation: u64,
    cancel: Arc<AtomicBool>,
    reply: mpsc::Receiver<Result<R, String>>,
}

impl ComparisonJob<RepairComparison> {
    fn start(generation: u64) -> std::io::Result<Self> {
        Self::spawn(generation, |cancelled| {
            compare_builtin_repair(FixtureArm::Repair, cancelled).map_err(|err| err.to_string())
        })
    }
}

impl<R: Send + 'static> ComparisonJob<R> {
    fn spawn(
        generation: u64,
        evaluate: impl FnOnce(&AtomicBool) -> Result<R, String> + Send + 'static,
    ) -> std::io::Result<Self> {
        let cancel = Arc::new(AtomicBool::new(false));
        let (sender, reply) = mpsc::sync_channel(1);
        let cancellation = Arc::clone(&cancel);
        std::thread::Builder::new()
            .name("traffic-comparison".into())
            .spawn(move || {
                let result = rayon::ThreadPoolBuilder::new()
                    .num_threads(1)
                    .build()
                    .map_err(|error| error.to_string())
                    .and_then(|pool| pool.install(|| evaluate(&cancellation)));
                let _ = sender.send(result);
            })?;
        Ok(Self {
            generation,
            cancel,
            reply,
        })
    }
}

impl<R> Drop for ComparisonJob<R> {
    fn drop(&mut self) {
        self.cancel.store(true, Ordering::Relaxed);
    }
}

#[derive(Default)]
struct SelectedComparison {
    request: Option<WorldCommand>,
    pending: Option<(BatchId, WorldCommand)>,
    job: Option<ComparisonJob<NaturalRepairComparison>>,
    result: Option<Result<NaturalRepairComparison, String>>,
}

impl SelectedComparison {
    fn invalidate(&mut self) {
        self.result = None;
        self.request = None;
        self.pending = None;
        if let Some(job) = &self.job {
            job.cancel.store(true, Ordering::Relaxed);
        }
    }

    fn is_running(&self) -> bool {
        self.request.is_some() || self.pending.is_some() || self.job.is_some()
    }

    fn render(&mut self, generation: u64) {
        if let Some(job) = &self.job {
            let result = match job.reply.try_recv() {
                Ok(result) => Some(result),
                Err(mpsc::TryRecvError::Empty) => None,
                Err(mpsc::TryRecvError::Disconnected) => Some(Err("Comparison worker stopped.".into())),
            };
            if let Some(result) = result {
                if job.generation == generation && !job.cancel.load(Ordering::Relaxed) {
                    self.result = Some(result);
                }
                self.job = None;
            }
        }
        if let Some(job) = &self.job {
            minrow(8.0, || {
                textc(on_secondary_container(), "Comparing the quoted edit");
                if button_secondary("Cancel comparison").show().clicked {
                    job.cancel.store(true, Ordering::Relaxed);
                }
            });
        } else if self.is_running() {
            textc(on_secondary_container(), "Waiting for a city snapshot");
        }
        match &self.result {
            Some(Ok(report)) => {
                textc(
                    on_secondary_container(),
                    format!(
                        "Driving arrivals · {} to {}",
                        report.control.journeys_by_mode["car"].completed,
                        report.treatment.journeys_by_mode["car"].completed,
                    ),
                );
                textc(
                    on_secondary_container(),
                    format!(
                        "Road freight units unloaded · {} to {}",
                        report.control.road_freight_unloaded_units,
                        report.treatment.road_freight_unloaded_units,
                    ),
                );
                textc(
                    on_secondary_container(),
                    format!(
                        "Peak vehicles stopped for five game minutes · {} to {}",
                        report.control.peak_stationary, report.treatment.peak_stationary,
                    ),
                );
            }
            Some(Err(err)) => textc(goryak::error(), err.clone()),
            None => {}
        }
    }
}

pub(crate) fn submit_comparison_capture(uiw: &UiWorld, driver: Option<&mut SimThread>) {
    let mut state = uiw.write::<TrafficRepairUi>();
    let selected = &mut state.selected_comparison;
    let Some(edit) = selected.request.take() else { return };
    let Some(driver) = driver else {
        selected.result = Some(Err("City comparison is available in local play.".into()));
        return;
    };
    let capture = Request::CaptureComparison {
        revision: crate::session::snapshot_revision(),
        limit: scenarios::traffic_repair::COMPARISON_CAPTURE_LIMIT,
    };
    match driver.submit(capture) {
        Ok(id) => selected.pending = Some((id, edit)),
        Err(_) => selected.result = Some(Err("The simulation could not queue a city snapshot.".into())),
    }
}

pub(crate) fn receive_comparison_capture(
    uiw: &UiWorld, id: BatchId, captured: Result<SlotCapture, String>,
) {
    let generation = uiw.read::<SessionState>().generation;
    let mut state = uiw.write::<TrafficRepairUi>();
    let selected = &mut state.selected_comparison;
    if !selected.pending.as_ref().is_some_and(|(request, _)| *request == id) {
        return;
    }
    let (_, edit) = selected.pending.take().unwrap();
    if id.generation != generation {
        return;
    }
    match captured.and_then(|capture| ComparisonJob::spawn(generation, move |cancelled| {
        compare_captured_city(capture, &edit, cancelled).map_err(|err| err.to_string())
    }).map_err(|err| err.to_string())) {
        Ok(job) => selected.job = Some(job),
        Err(err) => selected.result = Some(Err(err)),
    }
}

impl Comparison {
    fn poll(&mut self, generation: u64) {
        let Some(job) = &self.current else { return };
        let result = match job.reply.try_recv() {
            Ok(result) => result,
            Err(mpsc::TryRecvError::Empty) => return,
            Err(mpsc::TryRecvError::Disconnected) => Err("Comparison worker stopped.".to_owned()),
        };
        if job.generation == generation && !job.cancel.load(Ordering::Relaxed) {
            self.result = Some(result);
        }
        self.current = None;
    }

    fn start(&mut self, generation: u64) {
        if self.current.is_some() {
            return;
        }
        self.result = None;
        match ComparisonJob::start(generation) {
            Ok(job) => self.current = Some(job),
            Err(error) => self.result = Some(Err(error.to_string())),
        }
    }

    fn render(&mut self, generation: u64, can_start: bool) {
        self.poll(generation);
        mincolumn(4.0, || {
            textc(on_primary_container(), "Matched corridor comparison");
            match &self.current {
                Some(job) if job.cancel.load(Ordering::Relaxed) => {
                    textc(on_secondary_container(), "Stopping comparison");
                }
                Some(job) => {
                    textc(
                        on_secondary_container(),
                        "Comparing the built-in tagged corridor",
                    );
                    if button_secondary("Cancel comparison").show().clicked {
                        job.cancel.store(true, Ordering::Relaxed);
                    }
                }
                None => {
                    if can_start && button_secondary("Compare built-in corridor").show().clicked {
                        self.start(generation);
                    }
                }
            }
            if let Some(result) = &self.result {
                match result {
                    Ok(comparison) => {
                        for (cohort, label) in [
                            (Cohort::Person, "Person arrivals"),
                            (Cohort::Freight, "Freight units unloaded"),
                        ] {
                            let stock = &comparison.primary.control[&cohort];
                            let edited = &comparison.primary.treatment[&cohort];
                            let minutes =
                                |ticks: u64| ticks as f64 / prototypes::TICKS_PER_MINUTE as f64;
                            textc(
                                on_secondary_container(),
                                format!(
                                    "{label} · {} to {} · p95 offered delay {:.1} to {:.1} game min",
                                    stock.credited,
                                    edited.credited,
                                    minutes(stock.p95_delay_ticks),
                                    minutes(edited.p95_delay_ticks),
                                ),
                            );
                        }
                        textc(
                            on_primary_container(),
                            format!(
                                "{} · {}",
                                if comparison.primary.passes_improvement {
                                    "Delay target passed"
                                } else {
                                    "Delay target missed"
                                },
                                if comparison.tail.preserves_credit {
                                    "Tail arrivals and unloads preserved"
                                } else {
                                    "Tail arrivals or unloads fell"
                                },
                            ),
                        );
                    }
                    Err(error) => textc(goryak::error(), error.clone()),
                }
            }
        });
    }
}

#[cfg(test)]
pub(crate) fn test_road_upgrade(sim: &Simulation) -> (RoadID, WorldCommand) {
    use geom::vec3;
    use simulation::map::{LanePatternBuilder, MapProject, ProjectKind};

    let road = {
        let mut map = sim.write::<Map>();
        let endpoint = |x| {
            let xy = geom::vec2(x, 180.0);
            let z = map.environment().height(xy).unwrap();
            MapProject {
                pos: vec3(x, 180.0, z),
                kind: ProjectKind::Ground,
            }
        };
        let from = endpoint(120.0);
        let to = endpoint(280.0);
        map.make_connection(from, to, None, &LanePatternBuilder::default().build())
            .unwrap()
            .1
    };
    let map = sim.map();
    let change = speed_upgrade(map.get(road).unwrap(), &map, 2.0);
    drop(map);
    let request = road_request(sim, road, change).unwrap();
    (road, Quote::new(sim, request).unwrap().command)
}

#[cfg(test)]
mod tests {
    use super::*;
    use geom::vec3;
    use simulation::map::{LanePatternBuilder, MapProject};

    #[test]
    fn p7_native_builtin_comparison_matches_headless() {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();

        let job = ComparisonJob::start(7).unwrap();
        let native = job
            .reply
            .recv_timeout(Duration::from_secs(120))
            .expect("native comparison worker timed out")
            .expect("native comparison failed");
        let headless = compare_builtin_repair(FixtureArm::Repair, &AtomicBool::new(false))
            .expect("headless comparison failed");
        assert_eq!(native, headless);
        assert!(native.primary.passes_improvement);
        assert!(native.tail.preserves_credit);
    }

    #[test]
    fn p7_native_quoted_city_comparison_uses_worker_capture() {
        use crate::sim_thread::ReplyKind;

        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let sim = Simulation::new_authored_flat(1, 6042).unwrap();
        let (_, edit) = test_road_upgrade(&sim);
        let expected = sim.capture_slot(crate::session::snapshot_revision()).unwrap();
        let uiw = UiWorld::with_defaults();
        uiw.write::<SessionState>().generation = 7;
        uiw.write::<TrafficRepairUi>().selected_comparison.request = Some(edit.clone());
        let mut driver = SimThread::start(sim, Simulation::schedule(), 7, None);
        submit_comparison_capture(&uiw, Some(&mut driver));
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            if let Some(reply) = driver.poll_reply() {
                if let ReplyKind::Captured(capture) = reply.kind {
                    receive_comparison_capture(&uiw, reply.id, capture.map(|(capture, _)| capture));
                    break;
                }
            }
            assert!(Instant::now() < deadline, "missing comparison capture");
            std::thread::sleep(Duration::from_millis(2));
        }
        let job = uiw.write::<TrafficRepairUi>().selected_comparison.job.take().unwrap();
        let native = job.reply.recv_timeout(Duration::from_secs(120)).unwrap().unwrap();
        let headless = compare_captured_city(expected, &edit, &AtomicBool::new(false)).unwrap();
        assert_eq!(native, headless);
    }

    fn p11_road(one_way: bool, parking: bool) -> (Simulation, RoadID) {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let mut sim = Simulation::new_authored_flat(1, 6042).unwrap();
        sim.apply_commands([&WorldCommand::MapMakeConnection {
            from: MapProject::ground(vec3(120.0, 180.0, 0.0)),
            to: MapProject::ground(vec3(280.0, 180.0, 0.0)),
            inter: None,
            pat: LanePatternBuilder::new()
                .one_way(one_way)
                .parking(parking)
                .build(),
        }]);
        let road = sim.map().roads().keys().next().unwrap();
        (sim, road)
    }

    fn curb_request(
        sim: &Simulation,
        road: RoadID,
        parking: RoadSides,
        sidewalks: RoadSides,
    ) -> Result<RoadEditRequest, Rejection> {
        let pattern = {
            let map = sim.map();
            map.get(road)
                .unwrap()
                .pattern(map.lanes())
                .with_curbs(parking, sidewalks)
                .unwrap()
        };
        road_request(sim, road, RoadUpgrade::Replace(pattern))
    }

    fn pick_curbs(
        state: &mut TrafficRepairUi,
        sim: &Simulation,
        road: RoadID,
        parking: Option<RoadSides>,
        sidewalks: Option<RoadSides>,
    ) {
        let map = sim.map();
        let segment = map.get(road).unwrap();
        state.request_curbs(
            sim,
            segment,
            &segment.pattern(map.lanes()),
            (parking, sidewalks),
        );
    }

    #[test]
    fn p11_curb_quote_requotes_frontage_changes_before_comparing_or_confirming() {
        let (mut sim, road) = p11_road(false, true);
        let uiw = local_ui(7);
        let target = EditTarget::Road(road);
        let mut state = uiw.write::<TrafficRepairUi>();
        let mut passive = TrafficRepairUi::default();
        let mut confirm = TrafficRepairUi::default();
        for state in [&mut *state, &mut passive, &mut confirm] {
            state.select(Some(target));
            pick_curbs(state, &sim, road, Some(RoadSides::Left), None);
        }
        let old = state.quote.as_ref().unwrap();
        let key = EditKey::of(&old.command);
        let WorldCommand::MapUpgradeRoad { expected, .. } = old.command else {
            unreachable!();
        };
        let lot = sim.map().lots().keys().next().unwrap();
        sim.apply_commands([&WorldCommand::MapBuildHouse(lot)]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        assert_eq!(
            road_edit_stamp(&sim, road, &mut PrepareBudget::for_preview(PREVIEW_WORK)),
            Ok(expected)
        );
        assert_eq!(
            state.quote.as_ref().unwrap().command.preview(&sim).err(),
            Some(Rejection::StaleRoadQuote)
        );

        state.compare_quote(&sim);
        assert!(
            state.selected_comparison.request.is_none(),
            "queued a comparison with the stale curb quote"
        );
        let fresh = state.quote.as_ref().expect("a fresh curb quote");
        let fresh_key = EditKey::of(&fresh.command);
        assert_ne!(fresh_key, key);
        let RoadEditPreview::Upgrade(preview) = &fresh.preview else {
            unreachable!();
        };
        assert_eq!(preview.attached_buildings, 1);
        state.compare_quote(&sim);
        assert_eq!(
            state
                .selected_comparison
                .request
                .take()
                .as_ref()
                .and_then(EditKey::of),
            fresh_key
        );

        assert!(passive.refresh_curb_quote(&sim, false));
        assert_eq!(
            EditKey::of(&passive.quote.as_ref().unwrap().command),
            fresh_key
        );
        assert!(!passive.refresh_curb_quote(&sim, false));

        confirm.confirm(&sim, &uiw);
        assert!(
            uiw.commands().as_ref().is_empty(),
            "queued the stale curb quote"
        );
        assert_eq!(
            EditKey::of(&confirm.quote.as_ref().unwrap().command),
            fresh_key
        );
        confirm.confirm(&sim, &uiw);
        let commands = std::mem::take(&mut *uiw.commands());
        assert_eq!(commands.as_ref().len(), 1);
        sim.apply_commands(commands.iter());
        assert!(sim.read::<CommandOutcomes>().road_edit(0).unwrap().is_ok());
    }

    #[test]
    fn p11_curb_quote_preserves_requested_masks_through_successive_refreshes() {
        let (mut sim, road) = p11_road(false, true);
        let target = EditTarget::Road(road);
        let mut state = TrafficRepairUi::default();
        state.select(Some(target));
        pick_curbs(
            &mut state,
            &sim,
            road,
            Some(RoadSides::Right),
            Some(RoadSides::Left),
        );
        for parking in [RoadSides::Right, RoadSides::None] {
            let live = Quote::new(
                &sim,
                curb_request(&sim, road, parking, RoadSides::Both).unwrap(),
            )
            .unwrap();
            sim.apply_commands([&live.command]);
            assert!(sim.read::<CommandOutcomes>().road_edit(0).unwrap().is_ok());
            assert!(state.refresh_curb_quote(&sim, false));
        }
        let (_, curbs) = state.quoted_curbs().expect("a fresh curb quote");
        assert_eq!(curbs, (RoadSides::Right, RoadSides::Left));
    }

    #[test]
    fn p11_curb_quote_refreshes_after_live_reversal() {
        let (mut sim, road) = p11_road(true, false);
        let uiw = local_ui(7);
        let target = EditTarget::Road(road);
        let mut state = uiw.write::<TrafficRepairUi>();
        state.select(Some(target));
        pick_curbs(
            &mut state,
            &sim,
            road,
            Some(RoadSides::Right),
            Some(RoadSides::Left),
        );
        let old_key = EditKey::of(&state.quote.as_ref().unwrap().command);
        let reverse = Quote::new(
            &sim,
            road_request(&sim, road, RoadUpgrade::ReverseOneWay).unwrap(),
        )
        .unwrap();
        sim.apply_commands([&reverse.command]);
        assert!(sim.read::<CommandOutcomes>().road_edit(0).unwrap().is_ok());

        state.confirm(&sim, &uiw);
        assert!(
            uiw.commands().as_ref().is_empty(),
            "the stale quote was queued"
        );
        let updated = state
            .quote
            .as_ref()
            .expect("a fresh quote for the same selected road");
        assert_ne!(old_key, EditKey::of(&updated.command));
        assert!(updated.summary.contains("Parking Left"));
        let WorldCommand::MapUpgradeRoad {
            change: RoadUpgrade::Replace(pattern),
            ..
        } = &updated.command
        else {
            panic!("expected a curb replacement");
        };
        assert_eq!(pattern.curb_sides(), (RoadSides::Left, RoadSides::Left));
        assert!(pattern
            .lanes_backward
            .iter()
            .any(|&(kind, _)| kind == LaneKind::Driving));

        state.confirm(&sim, &uiw);
        let commands = std::mem::take(&mut *uiw.commands());
        assert_eq!(commands.as_ref().len(), 1);
        sim.apply_commands(commands.iter());
        let outcomes = sim.read::<CommandOutcomes>();
        assert_eq!(
            outcomes.road_edit(0).unwrap().as_ref().unwrap().status,
            RoadEditStatus::Applied
        );
        let map = sim.map();
        assert_eq!(
            map.get(road).unwrap().pattern(map.lanes()).curb_sides(),
            (RoadSides::Left, RoadSides::Left)
        );
    }

    #[test]
    fn p11_curb_quote_stripes_reversed_parking_in_the_inspector_overlay() {
        use crate::rendering::immediate::OrderKind;

        let (sim, road) = p11_road(true, true);
        let uiw = UiWorld::with_defaults();
        uiw.write::<InspectedRoad>().0 = Some(road);
        {
            let mut state = uiw.write::<TrafficRepairUi>();
            let target = EditTarget::Road(road);
            state.select(Some(target));
            state.request(
                &sim,
                target,
                road_request(&sim, road, RoadUpgrade::ReverseOneWay),
            );
            assert!(state.quote.is_some());
        }
        let mut draw = ImmediateDraw::default();
        draw_selected(&sim, &uiw, &mut draw);
        assert!(
            draw.orders.iter().any(|order| {
                matches!(&order.kind, OrderKind::PolyLine { points, thickness, .. }
                if *thickness == LaneKind::Parking.width() * 0.9
                    && points.iter().all(|point| point.y > 180.0))
            }),
            "reversed parking must be striped on the physical left"
        );
    }

    fn local_ui(generation: u64) -> UiWorld {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let uiw = UiWorld::with_defaults();
        *uiw.write::<crate::session::SessionScreen>() = crate::session::SessionScreen::Playing;
        uiw.write::<SessionState>().generation = generation;
        uiw
    }

    fn quoted(sim: &Simulation, uiw: &UiWorld) -> (RoadID, WorldCommand) {
        let (road, command) = test_road_upgrade(sim);
        let target = EditTarget::Road(road);
        let WorldCommand::MapUpgradeRoad {
            expected, change, ..
        } = command.clone()
        else {
            unreachable!()
        };
        let mut state = uiw.write::<TrafficRepairUi>();
        state.select(Some(target));
        state.request(
            sim,
            target,
            Ok(RoadEditRequest::Upgrade {
                road,
                expected,
                change,
            }),
        );
        (road, command)
    }

    #[test]
    fn p12_g1_confirm_binds_the_quote_to_its_world_and_target_revision() {
        use crate::gui::overlays::cache::{FrameGuard, RepairTarget};
        let uiw = local_ui(7);
        let sim = Simulation::new_game(&simulation::NewGameOptions {
            preset: simulation::MapPreset::Flat,
            ..Default::default()
        })
        .unwrap();
        let (road, command) = quoted(&sim, &uiw);
        let WorldCommand::MapUpgradeRoad { expected, .. } = command else {
            unreachable!()
        };
        {
            let mut state = uiw.write::<TrafficRepairUi>();
            state.confirm(&sim, &uiw);
            state.confirm(&sim, &uiw);
        }
        assert_eq!(uiw.commands().as_ref().len(), 1);
        let guard = uiw.write::<FrameGuard>().0;
        let (index, action) = guard.expect("a local repair carries its guard");
        assert_eq!(index, 0);
        assert_eq!(action.world_token, sim.info_world_token());
        assert!(
            matches!(action.target, RepairTarget::Road(id, revision) if id == road && revision == expected)
        );
    }

    #[test]
    fn p12_g1_a_replacement_world_expires_the_guarded_quote_and_asks_for_a_new_one() {
        use crate::gui::overlays::cache::FrameGuard;
        use simulation::world_command::CommandGuard;
        let uiw = local_ui(7);
        let original = Simulation::new_game(&simulation::NewGameOptions {
            preset: simulation::MapPreset::Flat,
            ..Default::default()
        })
        .unwrap();
        let (road, _) = quoted(&original, &uiw);
        uiw.write::<TrafficRepairUi>().confirm(&original, &uiw);
        let commands = std::mem::take(&mut *uiw.commands());
        let (index, action) = uiw.write::<FrameGuard>().0.take().unwrap();
        // A load replaces the world; the same road ID exists in the replacement.
        let mut replacement = Simulation::new_game(&simulation::NewGameOptions {
            preset: simulation::MapPreset::Flat,
            ..Default::default()
        })
        .unwrap();
        let (same_id, _) = test_road_upgrade(&replacement);
        assert_eq!(same_id, road);
        let check =
            |sim: &Simulation, command: &WorldCommand| action.matches(sim, command);
        let guard = CommandGuard {
            index,
            check: &check,
        };
        replacement.apply_commands_with_guard(commands.as_ref(), Some(&guard));
        let outcomes = replacement.read::<CommandOutcomes>();
        assert_eq!(outcomes.expired_guards(), [0]);
        let receipt = TrafficEditReceipt::from_outcome(
            7,
            replacement.get_tick(),
            None,
            0,
            true,
            0,
            &commands.as_ref()[0],
            &outcomes,
        )
        .unwrap();
        assert_eq!(receipt.result, Err(Rejection::StaleRoadEdit));
        let mut state = uiw.write::<TrafficRepairUi>();
        state.receive(&[receipt], None);
        assert!(state.pending.is_none(), "the expired quote stopped waiting");
        let message = command_message("MapUpgradeRoad", Rejection::StaleRoadEdit);
        assert!(message.contains("Preview the edit again"), "{message}");
        assert!(replacement.map().get(road).is_some_and(|road| road.lanes_iter().count() > 0));
    }

    /// A one-road city with a car on it, the road window open on it, and a way
    /// to run whole game minutes with the road reads captured every tick group.
    struct FlowFixture {
        ctx: scenarios::ScenarioCtx,
        uiw: UiWorld,
        road: RoadID,
    }

    impl FlowFixture {
        fn new() -> Self {
            use geom::{vec2, Transform};
            use scenarios::{builders::grid_city, ScenarioCtx};
            use simulation::transportation::{spawn_driving_vehicle, VehicleKind};
            use simulation::SimulationOptions;

            let mut ctx = ScenarioCtx::new(SimulationOptions {
                terrain_size: 4,
                save_replay: false,
                ..SimulationOptions::LEGACY
            });
            let road = grid_city(&mut ctx, vec2(700.0, 700.0), 2, 1, 160.0).roads[0];
            let pos = {
                let map = ctx.sim.map();
                let lane = map
                    .get(road)
                    .unwrap()
                    .lanes_iter()
                    .find(|&(_, kind)| kind == LaneKind::Driving)
                    .unwrap()
                    .0;
                map.get(lane).unwrap().points.point_along(55.0)
            };
            spawn_driving_vehicle(&mut ctx.sim, VehicleKind::Car, Transform::new(pos)).unwrap();
            let uiw = local_ui(1);
            uiw.write::<InspectedRoad>().0 = Some(road);
            ctx.sim.set_info_observation(true);
            Self { ctx, uiw, road }
        }

        fn minutes(&mut self, count: u64) -> (ViewTicket, crate::gui::inspect::inspect_road::RoadFlow) {
            use crate::gui::inspect::inspect_road::{capture, current_flow, current_ticket};
            use crate::gui::overlays::cache::reference_frame_meter;
            for _ in 0..count * 10 {
                let mut meter = reference_frame_meter();
                self.ctx.sim.maintain_info_views(&mut meter);
                capture(&self.uiw, &self.ctx.sim, 1, 1, &mut meter);
                self.ctx.run_ticks(10);
            }
            let mut meter = reference_frame_meter();
            self.ctx.sim.maintain_info_views(&mut meter);
            capture(&self.uiw, &self.ctx.sim, 1, 1, &mut meter);
            (
                current_ticket(self.road).unwrap(),
                current_flow(self.road).unwrap(),
            )
        }
    }

    #[test]
    fn p12_g1_before_readout_survives_rollover_and_compares_only_a_post_edit_window() {
        let mut fixture = FlowFixture::new();
        let road = fixture.road;

        let mut compare = FlowCompare::default();
        let (ticket, flow) = fixture.minutes(13);
        compare.observe(Some(ticket));
        assert!(compare.pin(ticket, &flow), "a complete window pins");
        let pinned = *compare.before().unwrap();
        assert_eq!(pinned, flow.snapshot());
        assert!(pinned.directions.iter().any(|side| side.presence > 0));

        // History rolls past the pinned window; the readout stays as it was.
        let (ticket, flow) = fixture.minutes(3);
        compare.observe(Some(ticket));
        assert_ne!(flow.interval, pinned.interval);
        assert_eq!(compare.before(), Some(&pinned));
        assert_eq!(compare.after(ticket, &flow), None, "no edit yet");

        // The receipt lands; the edit counts from the next captured boundary.
        compare.note_edit(road, Some(ticket));
        let (ticket, flow) = fixture.minutes(1);
        compare.observe(Some(ticket));
        assert_eq!(
            compare.after(ticket, &flow),
            None,
            "a window that still holds pre-edit minutes is not an after"
        );
        let (ticket, flow) = fixture.minutes(11);
        compare.observe(Some(ticket));
        let after = compare.after(ticket, &flow).expect("a full post-edit window");
        assert_eq!(after.interval.end_tick - after.interval.start_tick, 1000);
        assert!(after.interval.start_tick > pinned.interval.end_tick);

        // Another road, or a replaced world, drops the baseline.
        let mut other = ticket;
        other.target = Some((ticket.target.unwrap().0 + 1, 0));
        compare.observe(Some(other));
        assert_eq!(compare.before(), None);
    }

    #[test]
    fn p12_g1_a_receipt_with_no_road_window_open_still_starts_the_after_window() {
        let mut fixture = FlowFixture::new();
        let mut compare = FlowCompare::default();
        let (ticket, flow) = fixture.minutes(13);
        compare.observe(Some(ticket));
        assert!(compare.pin(ticket, &flow));
        // The window is hidden when the receipt lands, so there is no ticket.
        compare.note_edit(fixture.road, None);
        let (ticket, _) = fixture.minutes(1);
        compare.observe(Some(ticket));
        let (ticket, flow) = fixture.minutes(11);
        compare.observe(Some(ticket));
        assert!(
            compare.after(ticket, &flow).is_some(),
            "the readout waited forever for a boundary that was never stamped"
        );
    }

    #[test]
    fn p12_g1_a_receipt_for_another_road_does_not_mark_the_pinned_one_edited() {
        let mut fixture = FlowFixture::new();
        let mut compare = FlowCompare::default();
        let (ticket, flow) = fixture.minutes(13);
        compare.observe(Some(ticket));
        assert!(compare.pin(ticket, &flow));
        let other = RoadID::from(slotmapd::KeyData::from_ffi(fixture.road.data().as_ffi() + 1));
        compare.note_edit(other, Some(ticket));
        assert!(!compare.edited(), "road A's receipt marked road B's readout");
        compare.note_edit(fixture.road, Some(ticket));
        assert!(compare.edited());
    }

    #[test]
    fn road_options_quote_names_the_curb_change_and_is_committable() {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let sim = Simulation::new_authored_flat(1, 6042).unwrap();
        let (road, _) = test_road_upgrade(&sim);
        let pattern = {
            let map = sim.map();
            map.get(road).unwrap().pattern(map.lanes())
        };
        let (_, sidewalks) = pattern.curb_sides();
        let next = pattern
            .with_curbs(RoadSides::Left, sidewalks)
            .expect("a two-way road parks on one side");
        let quote = Quote::new(&sim, road_request(&sim, road, RoadUpgrade::Replace(next)).unwrap())
            .expect("a curb edit quotes");
        assert!(quote.summary.contains("Parking Left"), "{}", quote.summary);
        assert!(quote.committable());
        let RoadEditPreview::Upgrade(preview) = &quote.preview else {
            unreachable!()
        };
        assert!(preview.cost > prototypes::Money::ZERO);
        assert!(preview.projected_topology.is_none());
    }

    #[test]
    fn p12_g1_a_batch_the_worker_would_not_take_clears_the_waiting_state() {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let sim = Simulation::new_game(&simulation::NewGameOptions {
            preset: simulation::MapPreset::Flat,
            ..Default::default()
        })
        .unwrap();
        let uiw = local_ui(7);
        let (road, command) = test_road_upgrade(&sim);
        let target = EditTarget::Road(road);
        let WorldCommand::MapUpgradeRoad {
            expected, change, ..
        } = command
        else {
            unreachable!()
        };
        {
            let mut state = uiw.write::<TrafficRepairUi>();
            state.select(Some(target));
            state.request(
                &sim,
                target,
                Ok(RoadEditRequest::Upgrade {
                    road,
                    expected,
                    change,
                }),
            );
            state.confirm(&sim, &uiw);
            assert!(state.pending.is_some(), "the repair is waiting for a receipt");
        }
        let commands = std::mem::take(&mut *uiw.commands());
        reject_unsent_batch(&uiw, &commands);
        let state = uiw.read::<TrafficRepairUi>();
        assert!(state.pending.is_none(), "the waiting state never cleared");
        assert!(state.error.as_ref().is_some_and(|(edit, _)| *edit == target));
    }

    #[test]
    fn p7_receipt_confirmation_queues_once_and_discards_old_generation() {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let mut sim = Simulation::new_game(&simulation::NewGameOptions {
            preset: simulation::MapPreset::Flat,
            ..Default::default()
        })
        .unwrap();
        let uiw = UiWorld::with_defaults();
        *uiw.write::<crate::session::SessionScreen>() = crate::session::SessionScreen::Playing;
        uiw.write::<SessionState>().generation = 7;
        let (road, command) = test_road_upgrade(&sim);
        let target = EditTarget::Road(road);
        let WorldCommand::MapUpgradeRoad {
            expected, change, ..
        } = command
        else {
            unreachable!()
        };
        {
            let mut state = uiw.write::<TrafficRepairUi>();
            state.select(Some(target));
            state.request(
                &sim,
                target,
                Ok(RoadEditRequest::Upgrade {
                    road,
                    expected,
                    change,
                }),
            );
            state.confirm(&sim, &uiw);
            state.confirm(&sim, &uiw);
        }
        let commands = std::mem::take(&mut *uiw.commands());
        assert_eq!(commands.as_ref().len(), 1);
        let batch = BatchId {
            generation: 7,
            sequence: 13,
        };
        assert!(worker_batch_queued(&uiw, &commands));
        bind_worker_batch(&uiw, batch);
        sim.apply_commands(commands.iter());
        let mut receipt = TrafficEditReceipt::from_outcome(
            7,
            sim.get_tick(),
            None,
            0,
            true,
            0,
            &commands.as_ref()[0],
            &sim.read::<CommandOutcomes>(),
        )
        .unwrap();
        assert!(
            matches!(&receipt.result, Ok(TrafficEditResult::Road(e)) if e.road == road && e.status == RoadEditStatus::Applied)
        );
        let mut state = uiw.write::<TrafficRepairUi>();
        receipt.generation = 6;
        state.receive(std::slice::from_ref(&receipt), Some(batch));
        assert!(state.pending.is_some() && state.receipt.is_none());
        receipt.generation = 7;
        receipt.command_index = 1;
        state.receive(std::slice::from_ref(&receipt), Some(batch));
        assert!(state.pending.is_some() && state.receipt.is_none());
        receipt.command_index = 0;
        state.receive(&[receipt], Some(batch));
        assert!(state.pending.is_none() && state.receipt.is_some());
        drop(state);
        reset(&uiw, 8);
        assert!(uiw.read::<TrafficRepairUi>().receipt.is_none());
    }
}

#[derive(serde::Serialize)]
pub(crate) struct TrafficRepairScriptState {
    pub road: Option<RoadID>,
    pub lane: Option<LaneID>,
    pub junction: Option<IntersectionID>,
    pub legal_turns: usize,
    pub speed_limit: Option<f32>,
    pub quote_cost: Option<i64>,
    pub pending: bool,
    pub applied: bool,
    pub debit: Option<i64>,
    pub outcome_frame: Option<u64>,
    pub outcome_sequence: Option<u64>,
    pub outcome_generation: Option<u64>,
    pub error: Option<String>,
    pub queue_coverage: Option<String>,
    pub stop_line_vehicles: Option<usize>,
    pub requested_turn: Option<TurnID>,
    pub hold_reason: Option<&'static str>,
    pub parked: Option<usize>,
    pub parking_reserved: Option<usize>,
    pub parking_free: Option<usize>,
    pub comparison_passed: Option<bool>,
}

impl TrafficRepairUi {
    pub(crate) fn completed_comparison(&self) -> Option<&RepairComparison> {
        self.comparison.result.as_ref()?.as_ref().ok()
    }

    pub(crate) fn script_state(&self, sim: &Simulation) -> TrafficRepairScriptState {
        let map = sim.map();
        let road = self.target.and_then(|target| match target {
            EditTarget::Road(id) => Some(id),
            EditTarget::Junction(_) => None,
        });
        let junction = self.target.and_then(|target| match target {
            EditTarget::Junction(id) => Some(id),
            EditTarget::Road(_) => None,
        });
        let receipt = self
            .receipt
            .as_ref()
            .filter(|receipt| Some(receipt.key.target) == self.target);
        let success = receipt.and_then(|receipt| receipt.result.as_ref().ok());
        let (applied, debit) = match success {
            Some(TrafficEditResult::Road(result)) => (
                result.status == RoadEditStatus::Applied,
                Some(result.debit.inner()),
            ),
            Some(TrafficEditResult::Junction(result)) => {
                (result.status == RoadEditStatus::Applied, Some(0))
            }
            None => (false, None),
        };
        let sample = self.sample.as_ref();
        let parking = sample.and_then(|sample| sample.parking);
        TrafficRepairScriptState {
            road,
            lane: self.selected_lane,
            junction,
            legal_turns: junction.and_then(|id| map.get(id)).map_or(0, |junction| {
                junction
                    .turns()
                    .filter(|turn| turn.kind == TurnKind::Driving)
                    .count()
            }),
            speed_limit: self
                .selected_lane
                .and_then(|id| map.get(id))
                .map(|lane| lane.speed_limit),
            quote_cost: self.quote.as_ref().map(|quote| match &quote.preview {
                RoadEditPreview::Upgrade(quote) => quote.cost.inner(),
                RoadEditPreview::JunctionRules(quote) => quote.cost.inner(),
            }),
            pending: self.pending.is_some(),
            applied,
            debit,
            outcome_frame: receipt.map(|receipt| receipt.frame),
            outcome_sequence: receipt.map(|receipt| receipt.sequence),
            outcome_generation: receipt.map(|receipt| receipt.generation),
            error: self
                .error
                .as_ref()
                .filter(|(target, _)| Some(*target) == self.target)
                .map(|(_, message)| message.clone())
                .or_else(|| {
                    receipt.and_then(|receipt| {
                        receipt.result.as_ref().err().map(|&reason| {
                            command_message(receipt.key.target.command_name(), reason).into_owned()
                        })
                    })
                }),
            queue_coverage: sample.map(|sample| format!("{:?}", sample.queue.coverage)),
            stop_line_vehicles: sample.map(|sample| sample.queue.stop_line.len()),
            requested_turn: sample.and_then(|sample| sample.queue.requested_turn),
            hold_reason: sample.and_then(|sample| sample.queue.reason.map(hold_label)),
            parked: parking.map(|parking| parking.parked),
            parking_reserved: parking.map(|parking| parking.reserved),
            parking_free: parking.map(|parking| parking.free),
            comparison_passed: self
                .comparison
                .result
                .as_ref()
                .and_then(|result| result.as_ref().ok())
                .map(|report| report.primary.passes_improvement && report.tail.preserves_credit),
        }
    }

    pub(crate) fn confirm_script(&mut self, sim: &Simulation, uiw: &UiWorld) -> Result<(), String> {
        self.confirm(sim, uiw);
        if self.pending.is_some() {
            Ok(())
        } else {
            Err("No authorizable traffic quote was submitted".into())
        }
    }

    pub(crate) fn start_script_comparison(&mut self, generation: u64) {
        self.comparison.start(generation);
    }

    pub(crate) fn script_comparison_ready(&mut self, generation: u64) -> Result<bool, String> {
        self.comparison.poll(generation);
        match self.comparison.result.as_ref() {
            Some(Ok(_)) => Ok(true),
            Some(Err(error)) => Err(error.clone()),
            None if self.comparison.current.is_some() => Ok(false),
            None => Err("The comparison is no longer running".into()),
        }
    }
}

pub(crate) fn script_preview_road(
    uiw: &UiWorld,
    sim: &Simulation,
    anchor: [f32; 2],
    denied: bool,
) -> Result<(), String> {
    use crate::gui::{selectable::pick_road, InspectedBuilding, InspectedEntity, Tool};
    let map = sim.map();
    let point = geom::Vec2::from(anchor);
    let mut roads: Vec<_> = map
        .roads()
        .values()
        .filter(|road| road.lanes_iter().any(|(_, kind)| kind == LaneKind::Driving))
        .collect();
    roads.sort_by(|a, b| {
        let score = |road: &Road| road.interfaced_points().middle().xy().distance2(point);
        score(a).total_cmp(&score(b)).then_with(|| a.id.cmp(&b.id))
    });
    let (road, focus, quote) = roads
        .into_iter()
        .take(128)
        .find_map(|road| {
            let change = if denied {
                change_width(&road.pattern(map.lanes()), true)?
            } else {
                speed_upgrade(road, &map, 2.0)
            };
            let quote =
                road_request(sim, road.id, change).and_then(|request| Quote::new(sim, request));
            let eligible = if denied {
                matches!(
                    &quote,
                    Err(Rejection::LandDenied(_)
                        | Rejection::WaterConnection(_)
                        | Rejection::BusyConflict)
                )
            } else {
                quote.as_ref().is_ok_and(Quote::committable)
            };
            if !eligible {
                return None;
            }
            let focus = road.interfaced_points().middle();
            let terrain = map
                .environment()
                .height(focus.xy())
                .map(|z| focus.xy().z(z));
            let ray = geom::Ray3::new(focus.up(80.0), -geom::Vec3::Z);
            (pick_road(&map, ray, terrain) == Some(road.id)).then_some((road.id, focus, quote))
        })
        .ok_or_else(|| {
            format!(
                "No {} visible road near {anchor:?}",
                if denied { "denied" } else { "editable" }
            )
        })?;
    *uiw.write::<Tool>() = Tool::Hand;
    uiw.write::<InspectedRoad>().0 = Some(road);
    uiw.write::<InspectedBuilding>().e = None;
    uiw.write::<InspectedEntity>().e = None;
    frame_traffic_detail(uiw, focus);
    let target = EditTarget::Road(road);
    let mut state = uiw.write::<TrafficRepairUi>();
    state.select(Some(target));
    state.receipt = None;
    state.error = None;
    match quote {
        Ok(quote) => state.quote = Some(quote),
        Err(reason) => {
            state.error = Some((
                target,
                command_message(target.command_name(), reason).into_owned(),
            ))
        }
    }
    Ok(())
}

pub(crate) fn script_select_junction(uiw: &UiWorld, sim: &Simulation) -> Result<(), String> {
    use crate::gui::{
        roadeditor::{IntersectionComponent, RoadEditorResource},
        Tool,
    };
    let road = uiw
        .read::<InspectedRoad>()
        .0
        .ok_or("Inspect a road first")?;
    let map = sim.map();
    let road = map.get(road).ok_or("The inspected road no longer exists")?;
    let junction = [road.dst, road.src]
        .into_iter()
        .filter_map(|id| map.get(id))
        .find(|intersection| {
            intersection
                .turns()
                .any(|turn| turn.kind == TurnKind::Driving)
        })
        .ok_or("The inspected road has no live driving turns")?;
    *uiw.write::<Tool>() = Tool::RoadEditor;
    uiw.write::<RoadEditorResource>().inspect = Some(IntersectionComponent {
        id: junction.id,
        turn_policy: junction.turn_policy,
        light_policy: junction.light_policy,
    });
    // A scripted run has no frame time for the camera to glide, so it jumps to the framing
    // the window asks for.
    uiw.camera_mut().targetdist = 155.0;
    frame_junction_beside_window(uiw, junction.pos);
    let mut orbit = uiw.camera_mut();
    orbit.camera.pos = orbit.targetpos;
    orbit.camera.dist = orbit.targetdist;
    Ok(())
}

fn frame_traffic_detail(uiw: &UiWorld, focus: geom::Vec3) {
    let mut orbit = uiw.camera_mut();
    // Keep the selected geometry beside the centered inspector in scripted captures.
    let side = orbit.camera.yaw.vec2().perpendicular().z0();
    orbit.targetpos = focus + side * 95.0;
    orbit.camera.pos = orbit.targetpos;
    orbit.targetdist = 155.0;
    orbit.camera.dist = 155.0;
}

#[cfg(test)]
mod ux1516_tests {
    use super::*;
    use crate::gui::roadeditor::{IntersectionComponent, RoadEditorResource};
    use crate::gui::Tool;
    use crate::rendering::immediate::OrderKind;
    use crate::uiworld::UiWorld;
    use geom::{vec2, vec3};
    use scenarios::ScenarioCtx;
    use simulation::map::{LanePatternBuilder, MapProject, ProjectKind};
    use simulation::SimulationOptions;

    #[test]
    fn ux1516_compass_names_follow_the_map_axes() {
        assert_eq!(compass_name(Vec2::Y), "North");
        assert_eq!(compass_name(Vec2::X), "East");
        assert_eq!(compass_name(-Vec2::Y), "South");
        assert_eq!(compass_name(-Vec2::X), "West");
        assert_eq!(compass_name(vec2(1.0, 1.0)), "Northeast");
        assert_eq!(compass_name(vec2(-1.0, -1.0)), "Southwest");
    }

    #[test]
    fn ux1516_junction_window_names_and_highlights_the_edited_arm() {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            ..SimulationOptions::LEGACY
        });
        let junction = {
            let mut map = ctx.sim.write::<Map>();
            let center = vec3(1500.0, 1500.0, 0.0);
            let endpoint = |pos: geom::Vec3| MapProject {
                pos: pos.xy().z(map.environment().height(pos.xy()).unwrap()),
                kind: ProjectKind::Ground,
            };
            let center = endpoint(center);
            let east = endpoint(center.pos + vec3(140.0, 0.0, 0.0));
            let north = endpoint(center.pos + vec3(0.0, 140.0, 0.0));
            let pattern = LanePatternBuilder::default().build();
            let (junction, _) = map.make_connection(east, center, None, &pattern).unwrap();
            let center = MapProject {
                pos: center.pos,
                kind: ProjectKind::Intersection(junction),
            };
            map.make_connection(north, center, None, &pattern).unwrap();
            junction
        };
        let uiw = UiWorld::with_defaults();
        *uiw.write::<Tool>() = Tool::RoadEditor;
        let map = ctx.sim.map();
        let inter = &map.intersections()[junction];
        uiw.write::<RoadEditorResource>().inspect = Some(IntersectionComponent {
            id: junction,
            turn_policy: inter.turn_policy,
            light_policy: inter.light_policy,
        });
        let approaches = junction_approaches(&map, junction);
        assert_eq!(approaches.len(), 2);
        let centre = inter.pos.xy();

        let mut named = Vec::new();
        for (index, &road) in approaches.iter().enumerate() {
            uiw.write::<TrafficRepairUi>().approach = index;
            let mut draw = ImmediateDraw::default();
            draw_selected(&ctx.sim, &uiw, &mut draw);
            let road = map.get(road).unwrap();
            let label = approach_label(&map, junction, road);
            let tint: Vec<_> = draw
                .orders
                .iter()
                .filter_map(|order| match &order.kind {
                    OrderKind::PolyLine { points, .. } if order.color.a < 1.0 => Some(points),
                    _ => None,
                })
                .collect();
            assert_eq!(tint.len(), 1, "exactly the edited arm is tinted: {label}");
            // The tint is the road between its junction mouths, edged by two opaque outlines.
            let outlines = draw
                .orders
                .iter()
                .filter(|order| {
                    matches!(order.kind, OrderKind::PolyLine { .. }) && order.color.a == 1.0
                })
                .count();
            assert_eq!(outlines, 2, "{label}");
            assert!(
                tint[0].iter().all(|p| road
                    .interfaced_points()
                    .iter()
                    .any(|q| q.xy().distance(p.xy()) < 0.01)),
                "{label}: tint follows the interfaced points"
            );
            let far = tint[0]
                .iter()
                .map(|p| p.xy())
                .max_by(|a, b| a.distance(centre).total_cmp(&b.distance(centre)))
                .unwrap();
            assert_eq!(
                far,
                road.interfaced_points()
                    .iter()
                    .map(|p| p.xy())
                    .max_by(|a, b| a.distance(centre).total_cmp(&b.distance(centre)))
                    .unwrap()
            );
            assert!(
                label.starts_with(compass_name(far - centre)),
                "{label} must name the side the tinted road leaves on"
            );
            assert!(label.contains("Street"), "{label}");
            assert!(label.contains("lanes") || label.contains("lane"), "{label}");
            // An arrow into the junction accompanies the tint, its tip at the road's interface
            // with the junction and not at the junction centre.
            let tips: Vec<_> = draw
                .orders
                .iter()
                .filter_map(|order| match &order.kind {
                    OrderKind::Line { to, .. } => Some(to.xy()),
                    _ => None,
                })
                .collect();
            assert_eq!(tips.len(), 3);
            let interface = road.interface_from(junction);
            assert!(interface > 3.0, "the fixture has a real interface");
            for tip in tips {
                assert!(
                    (tip.distance(centre) - interface).abs() < 0.5,
                    "{label}: arrow tip {} m out, interface {interface}",
                    tip.distance(centre)
                );
            }
            named.push(label);
        }
        named.sort();
        assert!(
            named[0].starts_with("East") && named[1].starts_with("North"),
            "{named:?}"
        );
    }

    /// The raw slotmap ids print as `4v3`: never in player text.
    fn assert_no_raw_ids(text: &str) {
        let bytes: Vec<char> = text.chars().collect();
        let raw = bytes
            .windows(3)
            .any(|w| w[0].is_ascii_digit() && w[1] == 'v' && w[2].is_ascii_digit());
        assert!(!raw, "raw id in player text: {text}");
    }

    fn east_north_junction(ctx: &ScenarioCtx) -> IntersectionID {
        let mut map = ctx.sim.write::<Map>();
        let endpoint = |pos: geom::Vec3| MapProject {
            pos: pos.xy().z(map.environment().height(pos.xy()).unwrap()),
            kind: ProjectKind::Ground,
        };
        let center = endpoint(vec3(1500.0, 1500.0, 0.0));
        let east = endpoint(center.pos + vec3(140.0, 0.0, 0.0));
        let north = endpoint(center.pos + vec3(0.0, 140.0, 0.0));
        let pattern = LanePatternBuilder::default().build();
        let (junction, _) = map.make_connection(east, center, None, &pattern).unwrap();
        let center = MapProject {
            pos: center.pos,
            kind: ProjectKind::Intersection(junction),
        };
        map.make_connection(north, center, None, &pattern).unwrap();
        junction
    }

    #[test]
    fn ux1516_turns_and_rule_changes_use_player_names_not_ids() {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            ..SimulationOptions::LEGACY
        });
        let junction = east_north_junction(&ctx);
        let map = ctx.sim.map();
        let turns: Vec<_> = map.intersections()[junction]
            .turns()
            .filter(|turn| turn.kind == TurnKind::Driving)
            .map(|turn| turn.id)
            .collect();
        assert!(!turns.is_empty());
        let labels: Vec<_> = turns.iter().map(|&turn| turn_label(&map, turn)).collect();
        for label in &labels {
            assert_no_raw_ids(label);
            assert!(label.starts_with("Turn: "), "{label}");
            assert!(
                label.contains(" to ") && label.contains(", lane 1 of 1"),
                "{label}"
            );
        }
        assert!(
            labels.contains(&"Turn: East to North, lane 1 of 1".to_string())
                || labels.contains(&"Turn: North to East, lane 1 of 1".to_string()),
            "{labels:?}"
        );

        let road = junction_approaches(&map, junction)[0];
        let rules = JunctionRules::new(vec![(road, ApproachRole::Yield)], vec![turns[0]]).unwrap();
        let summary = junction_rules_summary(&map, junction, None, &rules);
        assert_no_raw_ids(&summary);
        assert!(summary.contains("approach becomes Yield"), "{summary}");
        assert!(summary.contains("Restrict Turn: "), "{summary}");
        let back = junction_rules_summary(&map, junction, Some(&rules), &JunctionRules::default());
        assert_no_raw_ids(&back);
        assert!(
            back.contains("returns to Default") && back.contains("Restore Turn: "),
            "{back}"
        );
    }

    #[test]
    fn ux1516_junction_is_framed_beside_the_window_above_the_toolbar() {
        for (w, h) in [(1024.0, 576.0), (1280.0, 720.0), (1920.0, 1080.0)] {
            let mut camera = Camera::new(vec3(300.0, 300.0, 0.0), w, h);
            camera.dist = 150.0;
            camera.pitch = geom::Radians(0.9);
            camera.update();
            let focus = vec3(1500.0, 1500.0, 0.0);
            let target = junction_frame_target(&camera, focus).expect("a target");
            camera.pos = target;
            camera.update();
            let (screen, _) = camera.project(focus);
            let want = vec2(w * FRAME_AT.x, h * FRAME_AT.y);
            assert!(
                screen.distance(want) < 1.5,
                "{w}x{h}: {screen:?} vs {want:?}"
            );
            // Left of the centered window, below the HUD and above the toolbar.
            assert!(screen.x < (w - WINDOW_WIDTH) * 0.5, "{w}x{h}: {screen:?}");
            assert!(
                screen.y > 0.25 * h && screen.y < 0.6 * h,
                "{w}x{h}: {screen:?}"
            );
        }
    }

    #[test]
    fn ux1516_opening_the_window_moves_the_camera_once_beside_it() {
        use crate::rendering::OrbitCamera;
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            ..SimulationOptions::LEGACY
        });
        let junction = east_north_junction(&ctx);
        let mut uiw = UiWorld::with_defaults();
        uiw.insert(OrbitCamera::from_camera(Camera::new(
            vec3(300.0, 300.0, 0.0),
            1024.0,
            576.0,
        )));
        *uiw.write::<Tool>() = Tool::RoadEditor;
        let focus = ctx.sim.map().intersections()[junction].pos;
        let mut ui = yakui::Yakui::new();
        ui.set_surface_size(yakui::Vec2::new(1024.0, 576.0));
        ui.set_unscaled_viewport(yakui::Rect::from_pos_size(
            yakui::Vec2::ZERO,
            yakui::Vec2::new(1024.0, 576.0),
        ));
        let mut frame = |ui: &mut yakui::Yakui| {
            ui.start();
            assert!(render_junction(&uiw, &ctx.sim, junction));
            ui.finish();
        };
        frame(&mut ui);
        let moved = uiw.camera().targetpos;
        assert!(uiw.read::<TrafficRepairUi>().framed);
        assert!(
            moved.xy().distance(focus.xy()) > 1.0,
            "{moved:?} vs {focus:?}"
        );
        // The target shows the junction where the framing wants it.
        let mut at_target = uiw.camera().camera;
        at_target.pos = moved;
        at_target.dist = uiw.camera().targetdist;
        at_target.yaw = uiw.camera().targetyaw;
        at_target.pitch = uiw.camera().targetpitch;
        at_target.update();
        let (screen, _) = at_target.project(focus);
        assert!(
            screen.distance(vec2(1024.0 * FRAME_AT.x, 576.0 * FRAME_AT.y)) < 2.0,
            "{screen:?}"
        );
        // The player can move the camera afterwards: the next frames leave it alone.
        uiw.camera_mut().targetpos = vec3(10.0, 10.0, 0.0);
        frame(&mut ui);
        assert_eq!(uiw.camera().targetpos, vec3(10.0, 10.0, 0.0));
    }
}
