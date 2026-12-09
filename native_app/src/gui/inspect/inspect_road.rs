//! The road drilldown: who is on the road now, what recently passed in each
//! direction, and where the trucks are going. Everything is read from the
//! published traffic rows and one local current-pose query, a bounded slice per
//! frame, never from a scan of the fleet.

use std::cell::RefCell;
use std::task::Poll;

use geom::Vec2;
use goryak::{
    button_secondary, mincolumn, minrow, on_primary_container, on_secondary_container, textc,
    VertScrollSize, Window,
};
use prototypes::{try_prototype, TICKS_PER_MINUTE};
use simulation::info_views::freight::{ManifestPage, ManifestState};
use simulation::info_views::history::COMPLETED_MINUTES;
use simulation::info_views::traffic::{
    DirectedLane, DirectedRoad, RoadReadCursor, RoadUser, RoadUserCounts, TrafficMinute,
};
use simulation::info_views::{
    BoundaryStamp, Completeness, ObservedInterval, PartialReason, ReadCursor, ReadPage, ReadStatus,
    Resolution, UnavailableReason, ViewStamp, WorkMeter, WorldToken,
};
use simulation::map::{BuildingKind, LaneKind, Map, Road, RoadID, TraverseDirection};
use simulation::transportation::road_throughput::RoadUserKind;
use simulation::transportation::road_throughput::ROAD_HISTORY_TICKS;
use simulation::transportation::traffic_metrics::{road_is_elevated, RoadUsers, TruckCargo};
use simulation::transportation::RoadThroughput;
use simulation::{AnyEntity, Simulation};
use slotmapd::Key;
use yakui::widgets::Pad;

use super::inspect_utility;
use crate::gui::overlays::cache::ViewTicket;
use crate::gui::overlays::{traffic::unavailable_text, OverlayMode};
use crate::uiworld::UiWorld;

/// Vehicles listed with their own links and cargo. Counts cover every user.
const MAX_ROWS: usize = 16;

/// Pooled traffic of one road direction, kept as numerators and denominators so
/// minutes and directions combine without losing weight.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct DirectionSummary {
    pub entries: u64,
    pub passages: u64,
    pub presence: u64,
    pub motion: u64,
    pub stopped: u64,
    pub effective_millionths: u128,
    pub covered_ticks: u64,
}

impl DirectionSummary {
    pub(crate) fn pool(rows: &[TrafficMinute]) -> Option<Self> {
        let mut summary = Self::default();
        for row in rows {
            let totals = row.totals;
            summary.entries = summary.entries.checked_add(totals.lane_entries)?;
            summary.passages = summary.passages.checked_add(totals.road_passages)?;
            summary.presence = summary.presence.checked_add(totals.presence_samples)?;
            summary.motion = summary.motion.checked_add(totals.motion_samples)?;
            summary.stopped = summary.stopped.checked_add(totals.stopped_samples)?;
            summary.effective_millionths = summary
                .effective_millionths
                .checked_add(totals.effective_ratio_millionths)?;
            summary.covered_ticks = summary.covered_ticks.checked_add(row.covered_ticks)?;
        }
        Some(summary)
    }

    /// Add another series of the same direction. Coverage is shared time, so the
    /// longer of the two stands for both.
    pub(crate) fn merge(self, other: Self) -> Option<Self> {
        Some(Self {
            entries: self.entries.checked_add(other.entries)?,
            passages: self.passages.checked_add(other.passages)?,
            presence: self.presence.checked_add(other.presence)?,
            motion: self.motion.checked_add(other.motion)?,
            stopped: self.stopped.checked_add(other.stopped)?,
            effective_millionths: self
                .effective_millionths
                .checked_add(other.effective_millionths)?,
            covered_ticks: self.covered_ticks.max(other.covered_ticks),
        })
    }

    /// Mean effective speed over the moving samples, as a percentage of the limit.
    pub(crate) fn speed_percent(self) -> Option<f64> {
        (self.motion != 0)
            .then(|| 100.0 * self.effective_millionths as f64 / (self.motion as f64 * 1e6))
    }

    pub(crate) fn stopped_percent(self) -> Option<f64> {
        (self.motion != 0).then(|| 100.0 * self.stopped as f64 / self.motion as f64)
    }

    /// Lane entries per covered game minute.
    pub(crate) fn entries_per_minute(self) -> Option<f64> {
        (self.covered_ticks != 0)
            .then(|| self.entries as f64 * TICKS_PER_MINUTE as f64 / self.covered_ticks as f64)
    }
}

/// Both directions of one road over a stated interval.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct RoadFlow {
    pub stamp: ViewStamp,
    pub interval: ObservedInterval,
    /// Forward then backward along the road.
    pub directions: [DirectionSummary; 2],
    /// Driving lanes running each way.
    pub lanes: [u32; 2],
    pub status: ReadStatus,
}

/// A pinned or compared readout: the interval it covers and its pooled values.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct FlowSnapshot {
    pub interval: ObservedInterval,
    pub directions: [DirectionSummary; 2],
    pub lanes: [u32; 2],
}

impl RoadFlow {
    pub(crate) fn snapshot(&self) -> FlowSnapshot {
        FlowSnapshot {
            interval: self.interval,
            directions: self.directions,
            lanes: self.lanes,
        }
    }

    /// The complete-window page the shared comparison state accepts.
    pub(crate) fn page(&self) -> ReadPage<(ObservedInterval, FlowSnapshot)> {
        let ready = self.status == ReadStatus::Ready;
        ReadPage {
            stamp: self.stamp,
            rows: if ready {
                vec![(self.interval, self.snapshot())]
            } else {
                Vec::new()
            },
            cursor: None,
            status: self.status,
            work: Default::default(),
        }
    }
}

/// One published series of a road: its directed passage count, or one of its
/// lanes' entries and speed samples.
#[derive(Clone, Copy)]
enum Series {
    Road(DirectedRoad),
    Lane(DirectedLane),
}

/// Reads the last completed ten game minutes of both directions, resuming
/// from its cursor when a grant runs out. Passages come from the road series;
/// entries and speeds pool the lanes that run each way.
#[derive(Default)]
struct FlowRead {
    stamp: Option<ViewStamp>,
    plan: Option<Vec<(usize, Series)>>,
    lanes: [u32; 2],
    index: usize,
    cursor: Option<ReadCursor>,
    rows: Vec<TrafficMinute>,
    sums: [DirectionSummary; 2],
    status: Option<ReadStatus>,
}

fn rank(status: ReadStatus) -> u8 {
    match status {
        ReadStatus::Ready => 0,
        ReadStatus::Partial { .. } => 1,
        ReadStatus::Loading => 2,
        ReadStatus::Unavailable(_) => 3,
    }
}

impl FlowRead {
    fn resume(&mut self, sim: &Simulation, road: RoadID, meter: &mut WorkMeter) -> Poll<RoadFlow> {
        let stamp = sim.info_view_stamp();
        if self.stamp != Some(stamp) {
            // A cursor is only good for the stamp that issued it.
            *self = Self {
                stamp: Some(stamp),
                ..Self::default()
            };
        }
        if self.plan.is_none() {
            let map = sim.map();
            let Some(segment) = map.get(road) else {
                return Poll::Ready(RoadFlow {
                    stamp,
                    interval: ObservedInterval {
                        start_tick: 0,
                        end_tick: 0,
                        resolution: Resolution::Numeric,
                        completeness: Completeness::Partial,
                    },
                    directions: Default::default(),
                    lanes: [0; 2],
                    status: ReadStatus::Unavailable(UnavailableReason::InvalidKey),
                });
            };
            let mut plan = vec![
                (
                    0,
                    Series::Road(DirectedRoad {
                        road,
                        direction: TraverseDirection::Forward,
                    }),
                ),
                (
                    1,
                    Series::Road(DirectedRoad {
                        road,
                        direction: TraverseDirection::Backward,
                    }),
                ),
            ];
            for (id, kind) in segment.lanes_iter() {
                let Some(lane) = map.get(id) else { continue };
                if matches!(kind, LaneKind::Driving | LaneKind::Bus) {
                    let slot = usize::from(lane.src != segment.src);
                    self.lanes[slot] += 1;
                    plan.push((
                        slot,
                        Series::Lane(DirectedLane {
                            lane: id,
                            direction: TraverseDirection::Forward,
                        }),
                    ));
                }
            }
            self.plan = Some(plan);
        }
        let end = sim.traffic_completed_through();
        let interval = ObservedInterval {
            start_tick: end.saturating_sub(COMPLETED_MINUTES * TICKS_PER_MINUTE),
            end_tick: end,
            resolution: Resolution::Numeric,
            completeness: Completeness::Complete,
        };
        let plan = self.plan.clone().unwrap();
        while let Some(&(slot, series)) = plan.get(self.index) {
            let page = match series {
                Series::Road(directed) => sim.road_flow(directed, interval, self.cursor, meter),
                Series::Lane(directed) => sim.lane_flow(directed, interval, self.cursor, meter),
            };
            self.rows.extend(page.rows);
            if page.cursor.is_some() {
                self.cursor = page.cursor;
                return Poll::Pending;
            }
            let rows = std::mem::take(&mut self.rows);
            self.cursor = None;
            let pooled =
                DirectionSummary::pool(&rows).and_then(|pooled| self.sums[slot].merge(pooled));
            self.sums[slot] = pooled.unwrap_or_default();
            if self
                .status
                .is_none_or(|worst| rank(page.status) > rank(worst))
            {
                self.status = Some(page.status);
            }
            self.index += 1;
        }
        let status = self.status.unwrap_or(ReadStatus::Loading);
        Poll::Ready(RoadFlow {
            stamp,
            interval: ObservedInterval {
                completeness: if status == ReadStatus::Ready {
                    Completeness::Complete
                } else {
                    Completeness::Partial
                },
                ..interval
            },
            directions: self.sums,
            lanes: self.lanes,
            status,
        })
    }
}

#[derive(Clone, Debug, Default)]
pub(crate) struct UsersView {
    pub status: Option<ReadStatus>,
    pub counts: Option<RoadUserCounts>,
    /// The counts are complete for the stamp they were read at.
    pub exact: bool,
    pub rows: Vec<RoadUser>,
    pub last_exact: Option<(RoadUserCounts, u64)>,
}

#[derive(Default)]
struct Inspection {
    road: Option<RoadID>,
    world: Option<WorldToken>,
    session_generation: u64,
    render_map_generation: u64,
    stamp: ViewStamp,
    cursor: RoadReadCursor,
    rows_for: Option<BoundaryStamp>,
    users: UsersView,
    flow: Option<RoadFlow>,
    flow_read: FlowRead,
    manifests: ManifestCache,
}

/// Append newly paged vehicle rows to the listed ones. A restarted query can
/// page the same vehicle again inside one boundary.
fn append_users(rows: &mut Vec<RoadUser>, page: Vec<RoadUser>) {
    for row in page {
        if rows.len() < MAX_ROWS
            && matches!(row.owner, AnyEntity::VehicleID(_))
            && !rows.iter().any(|listed| listed.owner == row.owner)
        {
            rows.push(row);
        }
    }
}

/// The cargo of the listed trucks. Each truck keeps its last page across
/// boundaries; the frame's grant goes to trucks never read, then to partial
/// pages and pages from an older boundary, least recently tried first.
#[derive(Default)]
struct ManifestCache {
    entries: Vec<ManifestEntry>,
    attempts: u64,
}

struct ManifestEntry {
    owner: AnyEntity,
    page: ManifestPage,
    boundary: BoundaryStamp,
    tried: u64,
}

impl ManifestCache {
    /// `read` returns `None` when the frame's grant is spent.
    fn refresh(
        &mut self,
        boundary: BoundaryStamp,
        trucks: &[AnyEntity],
        mut read: impl FnMut(AnyEntity) -> Option<ManifestPage>,
    ) {
        self.entries.retain(|entry| trucks.contains(&entry.owner));
        let mut due: Vec<(Option<u64>, AnyEntity)> = trucks
            .iter()
            .filter_map(|&owner| {
                match self.entries.iter().find(|entry| entry.owner == owner) {
                    None => Some((None, owner)),
                    Some(entry)
                        if entry.boundary != boundary
                            || matches!(entry.page.status, ReadStatus::Partial { .. }) =>
                    {
                        Some((Some(entry.tried), owner))
                    }
                    Some(_) => None,
                }
            })
            .collect();
        due.sort_by_key(|&(tried, _)| tried);
        for (_, owner) in due {
            let Some(page) = read(owner) else { break };
            self.attempts += 1;
            let fresh = ManifestEntry {
                owner,
                page,
                boundary,
                tried: self.attempts,
            };
            match self.entries.iter_mut().find(|entry| entry.owner == owner) {
                Some(entry) => *entry = fresh,
                None => self.entries.push(fresh),
            }
        }
    }

    fn page(&self, owner: AnyEntity) -> Option<&ManifestPage> {
        self.entries
            .iter()
            .find(|entry| entry.owner == owner)
            .map(|entry| &entry.page)
    }
}

thread_local! {
    static INSPECTION: RefCell<Inspection> = RefCell::default();
}

/// Advance the open road's reads by one frame's grant. Called from the capture
/// seam, so the reads share the frame meter and stop with the selection.
pub(crate) fn capture(
    uiworld: &UiWorld,
    sim: &Simulation,
    session_generation: u64,
    render_map_generation: u64,
    meter: &mut WorkMeter,
) {
    // A hidden interface cancels the reads along with a deselection.
    let hidden = uiworld
        .try_read::<crate::gui::GuiState>()
        .is_some_and(|gui| gui.hidden);
    let road = uiworld
        .read::<crate::gui::InspectedRoad>()
        .0
        .filter(|&road| !hidden && sim.map().get(road).is_some());
    INSPECTION.with_borrow_mut(|inspection| {
        let Some(road) = road else {
            *inspection = Inspection::default();
            return;
        };
        inspection.advance(sim, road, session_generation, render_map_generation, meter);
    });
}

/// The latest flow of the open road, for the before/after comparison.
pub(crate) fn current_flow(road: RoadID) -> Option<RoadFlow> {
    INSPECTION.with_borrow(|inspection| {
        (inspection.road == Some(road)).then(|| inspection.flow.clone())?
    })
}

/// The ticket binding a readout of the open road to this frame's sources.
pub(crate) fn current_ticket(road: RoadID) -> Option<ViewTicket> {
    INSPECTION.with_borrow(|inspection| {
        (inspection.road == Some(road)).then(|| ViewTicket {
            session_generation: inspection.session_generation,
            render_map_generation: inspection.render_map_generation,
            mode: OverlayMode::Traffic,
            filter: 0,
            selection_revision: road.data().as_ffi(),
            target: Some((road.data().as_ffi(), inspection.stamp.edit_seq)),
            source: inspection.stamp,
        })
    })
}

impl Inspection {
    fn advance(
        &mut self,
        sim: &Simulation,
        road: RoadID,
        session_generation: u64,
        render_map_generation: u64,
        meter: &mut WorkMeter,
    ) {
        let stamp = sim.info_view_stamp();
        if self.road != Some(road) || self.world != Some(stamp.world()) {
            *self = Self {
                road: Some(road),
                world: Some(stamp.world()),
                ..Self::default()
            };
        }
        self.session_generation = session_generation;
        self.render_map_generation = render_map_generation;
        self.stamp = stamp;

        // Who is here: one local current-pose query, paged by the grant.
        let page = sim.road_users(road, stamp, &mut self.cursor, meter);
        if self.rows_for != Some(stamp.boundary()) {
            self.rows_for = Some(stamp.boundary());
            self.users.rows.clear();
        }
        self.users.status = Some(page.status);
        append_users(&mut self.users.rows, page.rows);
        let counts = self
            .cursor
            .counts()
            .filter(|(counted, _, _)| counted.boundary() == stamp.boundary());
        self.users.counts = counts.map(|(_, counts, _)| counts);
        self.users.exact = counts
            .is_some_and(|(counted, _, status)| counted == stamp && status == ReadStatus::Ready);
        if let (true, Some(counts)) = (self.users.exact, self.users.counts) {
            self.users.last_exact = Some((counts, stamp.elapsed_tick));
        }

        // What recently passed, by direction.
        let stale = self.flow.as_ref().is_none_or(|flow| {
            flow.status != ReadStatus::Ready
                || flow.interval.end_tick != sim.traffic_completed_through()
                || flow.stamp.edit_seq != stamp.edit_seq
                || flow.stamp.topology_revision != stamp.topology_revision
        });
        if stale {
            if let Poll::Ready(flow) = self.flow_read.resume(sim, road, meter) {
                self.flow = Some(flow);
                self.flow_read = FlowRead::default();
            }
        }

        // What the trucks carry: the listed rows only.
        let trucks: Vec<AnyEntity> = self
            .users
            .rows
            .iter()
            .filter(|row| row.kind == RoadUserKind::Truck)
            .map(|row| row.owner)
            .collect();
        self.manifests.refresh(stamp.boundary(), &trucks, |owner| {
            let page = sim.manifest_at(owner, None, meter);
            // Out of grant: the next frame resumes here.
            (!matches!(page.status, ReadStatus::Partial { .. }) || !page.items.is_empty())
                .then_some(page)
        });
    }
}

pub(crate) fn inspect_road(uiw: &UiWorld, sim: &Simulation, road: RoadID) -> bool {
    let map = sim.map();
    let Some(segment) = map.get(road) else {
        return false;
    };
    let details = RoadDetails::new(&map, segment);
    let has_vehicles = details.driving > 0 || details.tram > 0;
    let has_pedestrians = details.walking > 0;
    let readout = INSPECTION.with_borrow(|inspection| {
        (inspection.road == Some(road))
            .then(|| inspection.readout(&map, segment, has_vehicles, has_pedestrians))
    });
    let history = has_vehicles || has_pedestrians;

    let mut opened = true;
    Window {
        title: details.kind.into(),
        pad: Pad::all(14.0),
        radius: 10.0,
        opened: &mut opened,
        child_spacing: 0.0,
    }
    .show(|| {
        VertScrollSize::Fixed(465.0).show(|| {
            mincolumn(12.0, || {
                details.render();
                if let Some(readout) = &readout {
                    readout.render_summary();
                }
                crate::gui::traffic_repair::render_road(uiw, sim, &map, segment);
                if let Some(readout) = &readout {
                    readout.render_vehicles(uiw, sim);
                }
                if history {
                    // INT-B (tram-tre port): trams count separately from buses here.
                    let throughput = sim.read::<RoadThroughput>();
                    let (mut entries, duration) = throughput.current_window(road);
                    let trams = (details.tram > 0).then(|| {
                        throughput.recent_count(
                            road,
                            RoadUserKind::Tram,
                            simulation::map_dynamic::transit::simulation_elapsed_ticks(sim).0,
                        )
                    });
                    if let Some(trams) = trams {
                        entries[2] = entries[2].saturating_sub(trams);
                    }
                    mincolumn(3.0, || {
                        textc(on_primary_container(), history_label(duration));
                        traffic_counts(entries, has_vehicles, has_pedestrians);
                        if let Some(trams) = trams {
                            textc(on_secondary_container(), format!("Trams {trams}"));
                        }
                    });
                }
                inspect_utility::render(sim, road);
            });
        });
    });
    opened
}

/// What the window shows, as text and links, built before any widget is.
#[derive(Debug, Default)]
pub(crate) struct Readout {
    pub users: Vec<String>,
    pub vehicles: Vec<VehicleRow>,
    pub flow: Vec<String>,
}

#[derive(Debug)]
pub(crate) struct VehicleRow {
    pub entity: AnyEntity,
    pub label: String,
    pub detail: String,
    pub cargo: Vec<String>,
}

impl Inspection {
    fn readout(
        &self,
        map: &Map,
        road: &Road,
        has_vehicles: bool,
        has_pedestrians: bool,
    ) -> Readout {
        let users = users_lines(
            &self.users,
            has_vehicles,
            has_pedestrians,
            self.stamp.elapsed_tick,
        );
        let vehicles = self
            .users
            .rows
            .iter()
            .map(|row| {
                let heading = lane_heading(map, row.lane, row.direction);
                let kind = match row.kind {
                    RoadUserKind::Car => "Car",
                    RoadUserKind::Truck => "Truck",
                    RoadUserKind::Bus => "Bus",
                    RoadUserKind::Pedestrian => "Pedestrian",
                    RoadUserKind::Tram => "Tram",
                };
                let detail = row.speed.map_or_else(
                    || format!("{heading} · stopped at a stop or speed unknown"),
                    |speed| {
                        format!(
                            "{heading} · {:.0}% of limit",
                            (100.0 * speed.effective_ratio).clamp(0.0, 100.0)
                        )
                    },
                );
                let cargo = self
                    .manifests
                    .page(row.owner)
                    .map_or_else(Vec::new, |page| manifest_lines(map, page));
                VehicleRow {
                    entity: row.owner,
                    label: kind.to_owned(),
                    detail,
                    cargo,
                }
            })
            .collect();
        let flow = self.flow.as_ref().map_or_else(
            || vec!["Recent traffic · reading…".to_owned()],
            |flow| flow_lines(flow, road),
        );
        Readout {
            users,
            vehicles,
            flow,
        }
    }
}

fn count_line(counts: RoadUserCounts, vehicles: bool, pedestrians: bool) -> String {
    let mut parts = Vec::new();
    if vehicles {
        parts.push(format!(
            "Cars {} · Trucks {} · Buses {}",
            counts.cars, counts.trucks, counts.buses
        ));
        // INT-B (tram-tre port): trams read out separately from buses.
        if counts.trams > 0 {
            parts.push(format!("Trams {}", counts.trams));
        }
    }
    if pedestrians {
        parts.push(format!("Pedestrians {}", counts.pedestrians));
    }
    parts.join(" · ")
}

fn users_lines(view: &UsersView, vehicles: bool, pedestrians: bool, now: u64) -> Vec<String> {
    let mut lines = vec!["On this road now".to_owned()];
    match (view.exact, view.counts, view.status) {
        (true, Some(counts), _) => {
            lines.push(count_line(counts, vehicles, pedestrians));
            lines.push("Exact for this moment".to_owned());
        }
        (_, Some(counts), _) => {
            lines.push(format!(
                "Counting… {} so far",
                count_line(counts, vehicles, pedestrians)
            ));
        }
        (_, None, Some(ReadStatus::Unavailable(reason))) => {
            lines.push(format!("Unavailable · {}", unavailable_text(reason)));
        }
        _ => lines.push("Counting…".to_owned()),
    }
    if !view.exact {
        if let Some((counts, tick)) = view.last_exact {
            let age = (now.saturating_sub(tick) as f64 / prototypes::TICKS_PER_SECOND_F64).round();
            lines.push(format!(
                "Last complete count {age:.0} game s ago · {}",
                count_line(counts, vehicles, pedestrians)
            ));
        }
    }
    if let Some(counts) = view.counts.filter(|_| view.exact) {
        let listed = view.rows.len() as u64;
        let vehicles = counts.cars + counts.trucks + counts.buses + counts.trams;
        if vehicles > listed {
            lines.push(format!("Listing the first {listed} of {vehicles} vehicles"));
        }
    }
    lines
}

fn flow_lines(flow: &RoadFlow, road: &Road) -> Vec<String> {
    let minutes = interval_minutes(flow.interval);
    let header = match flow.status {
        ReadStatus::Ready if minutes >= COMPLETED_MINUTES => {
            format!("Observed traffic · last {minutes} game min")
        }
        ReadStatus::Ready => format!("Observed traffic · last {minutes} game min · warming up"),
        ReadStatus::Loading => "Observed traffic · reading…".to_owned(),
        ReadStatus::Partial { reason, .. } => format!(
            "Observed traffic · last {minutes} game min · partial ({})",
            match reason {
                PartialReason::WorkLimit => "work limit",
                PartialReason::MissingCoverage => "coverage still filling",
                PartialReason::WarmingUp => "warming up",
            }
        ),
        ReadStatus::Unavailable(reason) => {
            return vec![format!(
                "Observed traffic · unavailable · {}",
                unavailable_text(reason)
            )];
        }
    };
    let mut lines = vec![header];
    lines.extend(direction_lines(flow.directions, flow.lanes, road));
    lines
}

/// One line per direction: entries, speed against the limit, and how many stood still.
pub(crate) fn direction_lines(
    directions: [DirectionSummary; 2],
    lanes: [u32; 2],
    road: &Road,
) -> Vec<String> {
    let forward = road_heading(road);
    let mut lines = Vec::new();
    for ((summary, lanes), heading) in directions.into_iter().zip(lanes).zip([forward, -forward]) {
        let name = heading_name(heading);
        if lanes == 0 {
            lines.push(format!("{name}: no traffic lane"));
            continue;
        }
        if summary.covered_ticks == 0 {
            lines.push(format!("{name}: no coverage yet"));
            continue;
        }
        let entries = summary.entries_per_minute().unwrap_or(0.0);
        let speed = summary
            .speed_percent()
            .map_or("no moving samples".to_owned(), |speed| {
                format!("{speed:.0}% of limit")
            });
        let stopped = summary
            .stopped_percent()
            .map_or(String::new(), |stopped| format!(" · {stopped:.0}% stopped"));
        lines.push(format!(
            "{name}: {} entries ({entries:.1}/min) · {speed}{stopped}",
            summary.entries
        ));
    }
    lines
}

pub(crate) fn road_heading(road: &Road) -> Vec2 {
    let points = road.interfaced_points();
    let (first, last) = (points.first().xy(), points.last().xy());
    if first.distance(last) > 1.0 {
        last - first
    } else {
        points.first_dir().map_or(Vec2::Y, |dir| dir.xy())
    }
}

fn lane_heading(
    map: &Map,
    lane: simulation::map::LaneID,
    direction: TraverseDirection,
) -> &'static str {
    let Some(lane) = map.get(lane) else {
        return "Travelling";
    };
    let toward = lane.points.last().xy() - lane.points.first().xy();
    heading_name(if direction == TraverseDirection::Forward {
        toward
    } else {
        -toward
    })
}

impl Readout {
    /// Who is here and what recently passed: the first thing the window answers.
    fn render_summary(&self) {
        mincolumn(3.0, || {
            for (index, line) in self.users.iter().enumerate() {
                let color = if index == 0 {
                    on_primary_container()
                } else {
                    on_secondary_container()
                };
                textc(color, line.clone());
            }
        });
        mincolumn(3.0, || {
            for (index, line) in self.flow.iter().enumerate() {
                let color = if index == 0 {
                    on_primary_container()
                } else {
                    on_secondary_container()
                };
                textc(color, line.clone());
            }
        });
    }

    /// The listed vehicles with their links and cargo.
    fn render_vehicles(&self, uiw: &UiWorld, sim: &Simulation) {
        if self.vehicles.is_empty() {
            return;
        }
        mincolumn(4.0, || {
            textc(on_primary_container(), "Vehicles here");
            for row in &self.vehicles {
                mincolumn(2.0, || {
                    minrow(6.0, || {
                        textc(
                            on_secondary_container(),
                            format!("{} · {}", row.label, row.detail),
                        );
                        if button_secondary("Inspect").show().clicked {
                            super::focus_entity(uiw, sim, row.entity);
                        }
                    });
                    for line in &row.cargo {
                        textc(on_secondary_container(), line.clone());
                    }
                });
            }
        });
    }
}

fn history_label(duration: u64) -> String {
    if duration >= ROAD_HISTORY_TICKS {
        "Entered in last 10 game minutes".to_owned()
    } else {
        let tenths = duration * 10 / TICKS_PER_MINUTE;
        format!("Entered in last {}.{} game min", tenths / 10, tenths % 10)
    }
}

/// A compass heading in player words. The map's +X is east and +Y north.
pub(crate) fn heading_name(direction: Vec2) -> &'static str {
    const NAMES: [&str; 8] = [
        "Northbound",
        "Northeastbound",
        "Eastbound",
        "Southeastbound",
        "Southbound",
        "Southwestbound",
        "Westbound",
        "Northwestbound",
    ];
    let degrees = direction
        .x
        .atan2(direction.y)
        .to_degrees()
        .rem_euclid(360.0);
    NAMES[((degrees + 22.5) / 45.0) as usize % 8]
}

pub(crate) struct RoadDetails {
    pub(crate) kind: &'static str,
    pub(crate) driving: u32,
    biking: u32,
    rail: u32,
    tram: u32,
    walking: u32,
    limit: f32,
}

impl RoadDetails {
    pub(crate) fn new(map: &Map, road: &Road) -> Self {
        let mut driving = 0;
        let mut biking = 0;
        let mut rail = 0;
        let mut tram = 0;
        let mut walking = 0;
        let mut driving_limit: f32 = 0.0;
        let mut other_limit: f32 = 0.0;
        for (id, kind) in road.lanes_iter() {
            let limit = map.get(id).map_or(0.0, |lane| lane.speed_limit);
            match kind {
                LaneKind::Driving | LaneKind::Bus => {
                    driving += 1;
                    driving_limit = driving_limit.max(limit);
                }
                LaneKind::Biking => {
                    biking += 1;
                    other_limit = other_limit.max(limit);
                }
                LaneKind::Rail => {
                    rail += 1;
                    other_limit = other_limit.max(limit);
                }
                LaneKind::Walking => walking += 1,
                LaneKind::Tram => {
                    tram += 1;
                    other_limit = other_limit.max(limit);
                }
                LaneKind::Parking => {}
            }
        }
        let kind = match (
            driving + biking > 0,
            rail > 0,
            tram > 0,
            road_is_elevated(road),
        ) {
            (true, _, true, false) => "Street-running tram track",
            (true, _, true, true) => "Road bridge with tram tracks",
            (false, _, true, false) => "Dedicated tram track",
            (false, _, true, true) => "Tram bridge",
            (true, _, false, false) => "Street",
            (true, _, false, true) => "Road bridge",
            (false, true, false, false) => "Railway",
            (false, true, false, true) => "Rail bridge",
            (false, false, false, false) => "Footpath",
            (false, false, false, true) => "Footbridge",
        };
        let limit = if driving > 0 {
            driving_limit
        } else {
            other_limit
        };
        Self {
            kind,
            driving,
            biking,
            rail,
            tram,
            walking,
            limit,
        }
    }

    fn render(&self) {
        let lanes = [
            (self.driving, "traffic"),
            (self.biking, "biking"),
            (self.rail, "rail"),
            (self.tram, "tram"),
            (self.walking, "walking"),
        ]
        .into_iter()
        .filter(|&(count, _)| count > 0)
        .map(|(count, lane)| format!("{count} {lane}"))
        .collect::<Vec<_>>()
        .join(" · ");
        mincolumn(3.0, || {
            textc(on_primary_container(), self.kind);
            textc(on_secondary_container(), format!("Lanes · {lanes}"));
            if self.limit > 0.0 {
                textc(
                    on_secondary_container(),
                    format!("Speed limit · {:.0} km/h", 3.6 * self.limit),
                );
            }
        });
    }
}

fn traffic_counts(
    [cars, trucks, buses, pedestrians]: [u32; 4],
    has_vehicles: bool,
    has_pedestrians: bool,
) {
    if has_vehicles {
        textc(
            on_secondary_container(),
            format!("Cars {cars}  ·  Trucks {trucks}  ·  Buses {buses}"),
        );
    }
    if has_pedestrians {
        textc(
            on_secondary_container(),
            format!("Pedestrians {pedestrians}"),
        );
    }
}

/// What a truck carries, as player words. Only a verified manifest names items.
fn manifest_lines(map: &Map, page: &ManifestPage) -> Vec<String> {
    let destination =
        page.destination
            .and_then(|id| map.get(id))
            .map(|building| match building.kind {
                BuildingKind::GoodsCompany(id) => id.prototype().label.as_str(),
                BuildingKind::RailFreightStation(id) => id.prototype().label.as_str(),
                BuildingKind::House => "House",
                BuildingKind::TrainStation => "Train station",
                BuildingKind::ExternalTrading => "External trading",
                BuildingKind::SiteRemnant => "Closed site",
                BuildingKind::ParkingGarage(kind) => kind.label(),
                BuildingKind::ParkingLot { .. } => "Surface parking lot",
            });
    let to = destination.map_or(String::new(), |name| format!(" · To {name}"));
    let state = match page.state {
        ManifestState::Planned => "Pickup planned",
        ManifestState::Collecting => "Collecting cargo",
        ManifestState::Loaded => "Carrying cargo",
        ManifestState::EmptyReturn => "Returning empty",
        ManifestState::Unknown => "Cargo unknown",
        ManifestState::IndexBuilding => "Loading cargo details…",
    };
    let mut lines = vec![format!("{state}{to}")];
    for item in &page.items {
        let name = item
            .item
            .and_then(try_prototype)
            .map_or("Unknown item", |item| &item.label);
        lines.push(format!("{name} × {}", item.units));
    }
    if page.next.is_some() {
        lines.push("Showing the first cargo items".to_owned());
    } else if page.breakdown == Completeness::Partial && page.state == ManifestState::Loaded {
        lines.push("Cargo breakdown incomplete".to_owned());
    }
    lines
}

/// Interval over which a flow was read, in whole game minutes.
fn interval_minutes(interval: ObservedInterval) -> u64 {
    interval.end_tick.saturating_sub(interval.start_tick) / TICKS_PER_MINUTE
}

fn window_ready(interval: ObservedInterval) -> bool {
    interval_minutes(interval) >= COMPLETED_MINUTES && interval.resolution == Resolution::Numeric
}

/// INT-B: kept from tram-tre for reference; the p12 info-view architecture renders
/// cargo through manifest_lines instead, so this has no call site on this branch.
#[allow(dead_code)]
fn truck_cargo(map: &Map, users: &RoadUsers, track_road: bool) {
    if users.cargo.is_empty() {
        return;
    }
    mincolumn(4.0, || {
        textc(on_primary_container(), "Truck cargo");
        for (index, row) in users.cargo.iter().enumerate() {
            let destination =
                row.destination
                    .and_then(|id| map.get(id))
                    .map(|building| match building.kind {
                        BuildingKind::GoodsCompany(id) => id.prototype().label.as_str(),
                        BuildingKind::RailFreightStation(id) => id.prototype().label.as_str(),
                        BuildingKind::House => "House",
                        BuildingKind::TrainStation => "Train station",
                        BuildingKind::ExternalTrading => "External trading",
                        BuildingKind::SiteRemnant => "Closed site",
                        BuildingKind::ParkingGarage(kind) => kind.label(),
                        BuildingKind::ParkingLot { .. } => "Surface parking lot",
                    });
            let truck = if track_road {
                format!("Truck {}", index + 1)
            } else {
                format!("Truck {:?}", row.truck.data())
            };
            match &row.cargo {
                TruckCargo::Manifest(items) => {
                    textc(on_secondary_container(), truck);
                    for item in items {
                        let name =
                            try_prototype(item.item).map_or("Unknown item", |item| &item.label);
                        let destination = destination.unwrap_or("destination unknown");
                        textc(
                            on_secondary_container(),
                            format!("{name} × {} to {destination}", item.units),
                        );
                    }
                }
                TruckCargo::EmptyReturn => {
                    textc(on_secondary_container(), format!("{truck} · Empty return"))
                }
                TruckCargo::Unknown => {
                    let text = destination.map_or_else(
                        || format!("{truck} · Cargo unknown"),
                        |destination| format!("{truck} · Cargo unknown · To {destination}"),
                    );
                    textc(on_secondary_container(), text);
                }
            }
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gui::overlays::cache::reference_frame_meter;
    use geom::{vec2, vec3, Transform};
    use scenarios::{builders::grid_city, ScenarioCtx};
    use simulation::info_views::WorkKind;
    use simulation::map::{LaneID, LanePatternBuilder, MapProject, ProjectKind};
    use simulation::transportation::{spawn_driving_vehicle, VehicleKind};
    use simulation::{SimulationOptions, VehicleID};

    fn city() -> (ScenarioCtx, RoadID, LaneID, VehicleID) {
        let mut ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        let road = grid_city(&mut ctx, vec2(700.0, 700.0), 2, 1, 160.0).roads[0];
        let (lane, pos) = {
            let map = ctx.sim.map();
            let lane = map
                .get(road)
                .unwrap()
                .lanes_iter()
                .find(|&(_, kind)| kind == LaneKind::Driving)
                .unwrap()
                .0;
            (lane, map.get(lane).unwrap().points.point_along(55.0))
        };
        let car =
            spawn_driving_vehicle(&mut ctx.sim, VehicleKind::Car, Transform::new(pos)).unwrap();
        (ctx, road, lane, car)
    }

    fn open(ctx: &ScenarioCtx, road: RoadID) -> UiWorld {
        crate::init::init();
        let uiw = UiWorld::with_defaults();
        uiw.write::<crate::gui::InspectedRoad>().0 = Some(road);
        ctx.sim.set_info_observation(true);
        uiw
    }

    /// One frame of the capture seam.
    fn frame(ctx: &ScenarioCtx, uiw: &UiWorld) {
        let mut meter = reference_frame_meter();
        ctx.sim.maintain_info_views(&mut meter);
        capture(uiw, &ctx.sim, 1, 1, &mut meter);
    }

    fn view() -> UsersView {
        INSPECTION.with_borrow(|inspection| inspection.users.clone())
    }

    fn vehicle(n: u64) -> AnyEntity {
        AnyEntity::VehicleID(VehicleID::from(slotmapd::KeyData::from_ffi((1 << 32) | n)))
    }

    fn user(owner: AnyEntity, kind: RoadUserKind) -> RoadUser {
        RoadUser {
            owner,
            kind,
            lane: LaneID::default(),
            direction: TraverseDirection::Forward,
            position: geom::Vec3::ZERO,
            speed: None,
        }
    }

    fn manifest(status: ReadStatus, items: usize) -> ManifestPage {
        ManifestPage {
            stamp: ViewStamp::default(),
            status,
            state: ManifestState::Loaded,
            driver: None,
            destination: None,
            items: vec![
                simulation::info_views::freight::ManifestItem {
                    item: None,
                    units: 1,
                    fragment: None,
                };
                items
            ],
            breakdown: Completeness::Complete,
            next: None,
            work: Default::default(),
        }
    }

    fn boundary(tick: u64) -> BoundaryStamp {
        BoundaryStamp {
            source_epoch: 1,
            elapsed_tick: tick,
            edit_seq: 0,
        }
    }

    #[test]
    fn p12_g1_a_restarted_road_query_never_lists_a_vehicle_twice() {
        // `road_users` restarts its query when the pose index revises inside one
        // boundary, so the same vehicle can arrive on two pages.
        let mut rows = Vec::new();
        append_users(
            &mut rows,
            vec![user(vehicle(1), RoadUserKind::Car), user(vehicle(2), RoadUserKind::Car)],
        );
        append_users(
            &mut rows,
            vec![user(vehicle(2), RoadUserKind::Car), user(vehicle(3), RoadUserKind::Truck)],
        );
        let owners: Vec<_> = rows.iter().map(|row| row.owner).collect();
        assert_eq!(owners, [vehicle(1), vehicle(2), vehicle(3)]);
    }

    #[test]
    fn p12_g1_cargo_reaches_every_listed_truck_when_the_grant_covers_one_per_frame() {
        let trucks = [vehicle(1), vehicle(2), vehicle(3)];
        let done = ReadStatus::Ready;
        let mut cache = ManifestCache::default();
        // A running game moves to a new boundary every frame, and the grant
        // reads a single truck: later trucks must not starve behind the first.
        for tick in 1..=3 {
            let mut reads = 0;
            cache.refresh(boundary(tick), &trucks, |_| {
                reads += 1;
                (reads == 1).then(|| manifest(done, 1))
            });
        }
        for truck in trucks {
            assert!(cache.page(truck).is_some(), "{truck:?} never showed its cargo");
        }
    }

    #[test]
    fn p12_g1_a_partial_cargo_page_is_retried_not_cached_for_the_boundary() {
        let truck = [vehicle(1)];
        let partial = ReadStatus::Partial {
            reason: PartialReason::WorkLimit,
            scope: Resolution::Items,
        };
        let mut cache = ManifestCache::default();
        cache.refresh(boundary(1), &truck, |_| Some(manifest(partial, 2)));
        assert!(cache.page(truck[0]).is_some_and(|page| page.status == partial));
        // Paused: the boundary does not move, yet the next frame completes it.
        cache.refresh(boundary(1), &truck, |_| Some(manifest(ReadStatus::Ready, 5)));
        assert_eq!(cache.page(truck[0]).unwrap().items.len(), 5);
    }

    #[test]
    fn p12_g1_inspection_counts_exact_users_and_lists_the_first_rows() {
        let (ctx, road, _, car) = city();
        let uiw = open(&ctx, road);
        for _ in 0..200 {
            frame(&ctx, &uiw);
            if view().exact {
                break;
            }
        }
        let users = view();
        assert!(
            users.exact,
            "a paused road must reach an exact count: {users:?}"
        );
        assert_eq!(users.counts.unwrap().cars, 1);
        assert_eq!(users.rows.len(), 1);
        assert_eq!(users.rows[0].owner, AnyEntity::VehicleID(car));
        assert!(current_ticket(road).is_some());
        // A hidden interface cancels the reads without losing the selection.
        uiw.write::<crate::gui::GuiState>().hidden = true;
        frame(&ctx, &uiw);
        assert!(current_ticket(road).is_none());
        uiw.write::<crate::gui::GuiState>().hidden = false;
        frame(&ctx, &uiw);
        assert!(current_ticket(road).is_some());
        // Closing the window drops the reads with the selection.
        uiw.write::<crate::gui::InspectedRoad>().0 = None;
        frame(&ctx, &uiw);
        assert!(current_ticket(road).is_none());
        assert!(view().rows.is_empty());
    }

    #[test]
    fn p12_g1_inspection_reports_directed_flow_over_a_full_window() {
        let (mut ctx, road, lane, _) = city();
        let uiw = open(&ctx, road);
        for _ in 0..130 {
            frame(&ctx, &uiw);
            ctx.run_ticks(10);
        }
        frame(&ctx, &uiw);
        let flow = current_flow(road).expect("a flow after thirteen game minutes");
        assert_eq!(flow.status, ReadStatus::Ready);
        assert_eq!(
            flow.interval.end_tick - flow.interval.start_tick,
            COMPLETED_MINUTES * TICKS_PER_MINUTE
        );
        assert!(window_ready(flow.interval));
        let [forward, backward] = flow.directions;
        let stopped = {
            let map = ctx.sim.map();
            let lane = map.get(lane).unwrap();
            let road = map.get(road).unwrap();
            if lane.src == road.src {
                forward
            } else {
                backward
            }
        };
        let other = if stopped == forward {
            backward
        } else {
            forward
        };
        assert!(stopped.presence > 0, "{flow:?}");
        assert_eq!(stopped.stopped_percent(), Some(100.0));
        assert_eq!(stopped.speed_percent(), Some(0.0));
        assert_eq!(other.presence, 0);
        assert!(
            other.covered_ticks > 0,
            "a quiet direction is covered, not missing"
        );
        assert_eq!(stopped.covered_ticks, other.covered_ticks);
    }

    #[test]
    fn p12_g1_inspection_reads_the_road_not_the_fleet() {
        let spent = |far_cars: usize| {
            let (mut ctx, road, _, _) = city();
            let far = grid_city(&mut ctx, vec2(1300.0, 1300.0), 6, 6, 120.0).roads;
            for index in 0..far_cars {
                let road = far[index % far.len()];
                let pos = {
                    let map = ctx.sim.map();
                    let lane = map
                        .get(road)
                        .unwrap()
                        .lanes_iter()
                        .find(|&(_, kind)| kind == LaneKind::Driving)
                        .unwrap()
                        .0;
                    let along = 12.0 + 15.0 * (index / far.len()) as f32;
                    map.get(lane).unwrap().points.point_along(along)
                };
                spawn_driving_vehicle(&mut ctx.sim, VehicleKind::Car, Transform::new(pos)).unwrap();
            }
            let uiw = open(&ctx, road);
            for _ in 0..200 {
                frame(&ctx, &uiw);
                if view().exact {
                    break;
                }
            }
            assert!(view().exact);
            let mut meter = reference_frame_meter();
            capture(&uiw, &ctx.sim, 1, 1, &mut meter);
            let work = meter.work();
            [
                WorkKind::Membership,
                WorkKind::RawCell,
                WorkKind::Projection,
            ]
            .map(|kind| work.count(kind))
        };
        assert_eq!(
            spent(0),
            spent(180),
            "a fleet elsewhere changed the road's read work"
        );
    }

    #[test]
    fn p12_g1_flow_pools_numerators_and_denominators_across_minutes() {
        let minute = |motion, effective, covered| TrafficMinute {
            start_tick: 0,
            covered_ticks: covered,
            totals: simulation::info_views::traffic::TrafficTotals {
                lane_entries: 3,
                presence_samples: motion,
                motion_samples: motion,
                stopped_samples: motion / 2,
                effective_ratio_millionths: effective,
                ..Default::default()
            },
        };
        let pooled =
            DirectionSummary::pool(&[minute(10, 10_000_000, 100), minute(30, 0, 100)]).unwrap();
        assert_eq!(pooled.speed_percent(), Some(25.0));
        assert_eq!(pooled.stopped_percent(), Some(50.0));
        assert_eq!(pooled.entries_per_minute(), Some(3.0));
        assert_eq!(DirectionSummary::pool(&[]).unwrap().speed_percent(), None);
    }

    #[test]
    fn p12_g1_heading_names_cover_the_compass() {
        assert_eq!(heading_name(vec2(1.0, 0.0)), "Eastbound");
        assert_eq!(heading_name(vec2(0.0, 1.0)), "Northbound");
        assert_eq!(heading_name(vec2(-1.0, 0.0)), "Westbound");
        assert_eq!(heading_name(vec2(0.0, -1.0)), "Southbound");
        assert_eq!(heading_name(vec2(1.0, 1.0)), "Northeastbound");
        assert_eq!(heading_name(vec2(-1.0, -1.0)), "Southwestbound");
        assert_eq!(heading_name(vec2(1.0, -0.2)), "Eastbound");
    }

    #[test]
    fn p12_g1_readout_text_names_refusals_and_never_prints_ids() {
        let (ctx, road, _, car) = city();
        let uiw = open(&ctx, road);
        INSPECTION.with_borrow_mut(|inspection| *inspection = Inspection::default());
        // Observation off: the refusal reason is the text.
        ctx.sim.set_info_observation(false);
        frame(&ctx, &uiw);
        let map = ctx.sim.map();
        let segment = map.get(road).unwrap();
        let text = |has_pedestrians| {
            INSPECTION
                .with_borrow(|inspection| inspection.readout(&map, segment, true, has_pedestrians))
        };
        let refused = text(false);
        assert!(
            refused
                .users
                .iter()
                .any(|line| line.contains("observation is off")),
            "{:?}",
            refused.users
        );
        drop(map);
        ctx.sim.set_info_observation(true);
        for _ in 0..200 {
            frame(&ctx, &uiw);
            if view().exact {
                break;
            }
        }
        let map = ctx.sim.map();
        let segment = map.get(road).unwrap();
        let readout =
            INSPECTION.with_borrow(|inspection| inspection.readout(&map, segment, true, true));
        assert!(
            readout.users.iter().any(|line| line.contains("Cars 1")),
            "{:?}",
            readout.users
        );
        assert_eq!(readout.vehicles.len(), 1);
        assert_eq!(readout.vehicles[0].entity, AnyEntity::VehicleID(car));
        let all: Vec<&String> = readout
            .users
            .iter()
            .chain(&readout.flow)
            .chain(readout.vehicles.iter().flat_map(|row| &row.cargo))
            .chain(readout.vehicles.iter().map(|row| &row.label))
            .chain(readout.vehicles.iter().map(|row| &row.detail))
            .collect();
        for line in all {
            let digits = line.chars().filter(char::is_ascii_digit).count();
            assert!(
                ["Key(", "ID(", "v1v", "data()", "Road ", "Lane "]
                    .iter()
                    .all(|raw| !line.contains(raw))
                    && digits < 12,
                "raw identity in player text: {line}"
            );
        }
    }

    #[test]
    fn p12_g1_a_road_edit_elsewhere_keeps_the_open_reads() {
        let (ctx, road, _, _) = city();
        let uiw = open(&ctx, road);
        for _ in 0..200 {
            frame(&ctx, &uiw);
            if view().exact {
                break;
            }
        }
        let ground = |pos| MapProject {
            pos,
            kind: ProjectKind::Ground,
        };
        ctx.sim
            .write::<Map>()
            .make_connection(
                ground(vec3(1600.0, 1600.0, 0.0)),
                ground(vec3(1700.0, 1600.0, 0.0)),
                None,
                &LanePatternBuilder::default().build(),
            )
            .unwrap();
        for _ in 0..200 {
            frame(&ctx, &uiw);
            if view().exact {
                break;
            }
        }
        assert!(view().exact && view().counts.unwrap().cars == 1);
    }
}
