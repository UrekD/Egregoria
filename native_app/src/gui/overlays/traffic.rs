use std::cell::RefCell;
use std::collections::BTreeMap;
use std::ops::Range;
use std::task::Poll;
use std::time::{Duration, Instant};

use geom::{Camera, InfiniteFrustrum, Intersect3, PolyLine3, Vec3, AABB3};
use goryak::{
    blur_bg, fixed_spacer, mincolumn, minrow, on_secondary_container, padxy, secondary_container,
    textc,
};
use simulation::info_views::history::TICKS_PER_MINUTE;
use simulation::info_views::traffic::{
    DirectedLane, LiveRoadSpeed, RoadReadCursor, TrafficMinute, TrafficTotals, VisibleRoadPiece,
};
use simulation::info_views::{
    BoundaryStamp, Completeness, ObservedInterval, ReadCursor, ReadStatus, Resolution, Sample,
    UnavailableReason, ViewStamp, WorkKind, WorkMeter,
};
use simulation::map::{
    LaneKind, Map, ProjectFilter, ProjectKind, Road, RoadID, TraverseDirection, TurnID, TurnKind,
};
use simulation::transportation::traffic_metrics::road_network_revision;
use simulation::Simulation;
use yakui::{colored_box_container, reflow, Alignment, Color, Dim2, Pivot, Vec4};

use super::view;
use crate::rendering::immediate::{ImmediateDraw, ImmediateOrder, OrderKind};
use crate::uiworld::UiWorld;

pub(super) const AVAILABLE: bool = true;

/// Real time between passes over the visible lanes. A pass reads published
/// rows and point queries only, so its cost follows the visible lanes.
const PASS_INTERVAL: Duration = Duration::from_millis(500);
/// Completed game minutes pooled with the current partial minute.
const HISTORY_MINUTES: u64 = 2;
const ROAD_LIFT: f32 = 0.55;
const QUEUE_LIFT: f32 = 0.75;
const NO_DATA: [f32; 4] = [0.35, 0.38, 0.42, 1.0];
const IDLE: [f32; 4] = [0.52, 0.68, 0.80, 1.0];
const QUEUE: [f32; 4] = [0.55, 0.0, 0.12, 1.0];
/// Directed entries per game minute at which a lane is drawn at full width.
const FULL_WIDTH_ENTRIES: f32 = 12.0;
const THIN: f32 = 2.5;
const WIDE: f32 = 8.0;

/// What one directed lane shows, with the three "nothing to report" cases kept apart.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum LaneState {
    /// Warm-up, an unpublished lane, or an incomplete read: nothing is proven.
    Unknown,
    /// The producer covered the lane and nobody entered or stood on it.
    Idle,
    /// Observed traffic. `ratio` pools effective speed over moving samples, `volume`
    /// is directed lane entries per covered game minute. `live` marks a current-pose
    /// read standing in for history.
    Busy {
        ratio: Option<f32>,
        volume: f32,
        live: bool,
    },
    Unavailable(UnavailableReason),
}

/// Pool whole minutes by numerator and denominator, never by averaging averages.
pub(crate) fn pool(rows: &[TrafficMinute], current: Sample<TrafficMinute>) -> LaneState {
    let covered_zero = current == Sample::CoveredZero;
    let current = match current {
        Sample::Covered(row) => Some(row),
        _ => None,
    };
    let mut totals = TrafficTotals::default();
    let mut covered = 0u64;
    let mut seen = false;
    for row in rows.iter().copied().chain(current) {
        let Some(merged) = totals.checked_merge(row.totals) else {
            return LaneState::Unknown;
        };
        totals = merged;
        covered += row.covered_ticks;
        seen = true;
    }
    if !seen {
        return if covered_zero {
            LaneState::Idle
        } else {
            LaneState::Unknown
        };
    }
    if totals == TrafficTotals::default() {
        return LaneState::Idle;
    }
    let ratio = (totals.motion_samples != 0).then(|| {
        let mean =
            totals.effective_ratio_millionths as f64 / (totals.motion_samples as f64 * 1_000_000.0);
        mean.clamp(0.0, 1.0) as f32
    });
    let minutes = covered as f64 / TICKS_PER_MINUTE as f64;
    let volume = if minutes > 0.0 {
        (totals.lane_entries as f64 / minutes) as f32
    } else {
        0.0
    };
    LaneState::Busy {
        ratio,
        volume,
        live: false,
    }
}

pub(crate) fn lane_color(state: LaneState) -> [f32; 4] {
    match state {
        LaneState::Busy {
            ratio: Some(ratio), ..
        } => speed_color(ratio),
        LaneState::Idle => IDLE,
        _ => NO_DATA,
    }
}

/// Width follows directed volume only, so speed and volume read independently.
pub(crate) fn lane_width(state: LaneState) -> f32 {
    match state {
        LaneState::Busy { volume, .. } => {
            THIN + (WIDE - THIN) * (volume / FULL_WIDTH_ENTRIES).clamp(0.0, 1.0)
        }
        _ => THIN,
    }
}

struct Signature {
    road_points: Vec<Vec3>,
    turns: Vec<TurnID>,
}

struct LaneRow {
    lane: DirectedLane,
    points: Vec<Vec3>,
    /// What a retained state was proven against.
    signature: Signature,
    state: LaneState,
    /// Sustained queue extents along the lane, in meters from its start.
    queue: Vec<[f32; 2]>,
}

#[derive(Clone)]
struct Group {
    road: RoadID,
    lanes: Range<usize>,
}

/// A current-pose read of one road, kept across frames while the boundary holds.
struct LivePage {
    road: RoadID,
    boundary: BoundaryStamp,
    cursor: RoadReadCursor,
    rows: Vec<LiveRoadSpeed>,
}

#[derive(Default)]
struct Pass {
    group: usize,
    lane: Option<usize>,
    live: Option<LivePage>,
    /// Lanes of this group whose history read proved nothing.
    unknown: Vec<usize>,
    read: LaneRead,
}

#[derive(Clone, Copy, Default)]
struct Status {
    total: usize,
    measured: usize,
    unavailable: Option<UnavailableReason>,
    live: usize,
}

#[derive(Default)]
struct TrafficOverlay {
    revision: (u64, u64),
    road_bounds: Option<AABB3>,
    projection: [f32; 16],
    visible: Vec<RoadID>,
    rows: Vec<LaneRow>,
    groups: Vec<Group>,
    /// Orders for `rows[..built]`, drawn once the whole set is built.
    staging: Vec<ImmediateOrder>,
    built: usize,
    shown: bool,
    pass: Option<Pass>,
    dirty: bool,
    queues_changed: bool,
    last_pass: Option<Instant>,
    status: Status,
}

fn road_turns<'a>(map: &'a Map, road: &'a Road) -> impl Iterator<Item = TurnID> + 'a {
    [road.src, road.dst]
        .into_iter()
        .filter_map(|id| map.get(id))
        .flat_map(|intersection| intersection.turns())
        .filter(|turn| {
            turn.kind == TurnKind::Driving
                && road
                    .lanes_iter()
                    .any(|(lane, _)| lane == turn.id.src || lane == turn.id.dst)
        })
        .map(|turn| turn.id)
}

thread_local! {
    static TRAFFIC: RefCell<TrafficOverlay> = RefCell::default();
}

pub(super) fn draw(
    sim: &Simulation,
    map: &Map,
    uiw: &UiWorld,
    draw: &mut ImmediateDraw,
    rebuild: bool,
    meter: &mut WorkMeter,
) {
    let camera = uiw.camera().camera;
    TRAFFIC.with_borrow_mut(|traffic| {
        traffic.update(sim, map, &camera, draw, rebuild, Instant::now(), meter);
    });
}

impl TrafficOverlay {
    #[allow(clippy::too_many_arguments)]
    fn update(
        &mut self,
        sim: &Simulation,
        map: &Map,
        camera: &Camera,
        draw: &mut ImmediateDraw,
        rebuild: bool,
        now: Instant,
        meter: &mut WorkMeter,
    ) {
        let revision = road_network_revision(map);
        if self.revision.0 != revision.0 {
            *self = Self::default();
        }
        let roads_changed = self.revision != revision;
        if roads_changed {
            self.revision = revision;
            self.road_bounds = road_geometry_bounds(map);
        }
        let projection = *camera.proj_cache.as_ref();
        let forced = rebuild || roads_changed;
        if forced || self.projection != projection {
            self.projection = projection;
            let visible = visible_roads(camera, map, self.road_bounds);
            self.rebuild_rows(map, visible, forced);
        }
        if self.shown && draw.persistent_orders.len() < self.rows.len() {
            // Something cleared the marks under us.
            self.shown = false;
            self.built = 0;
            self.staging.clear();
        }
        self.build_orders(draw, meter);
        self.advance(sim, draw, now, meter);
    }

    /// Lay out the visible directed lanes. A lane keeps what it has proven while
    /// its road and the turns at its ends are unchanged.
    fn rebuild_rows(&mut self, map: &Map, visible: Vec<RoadID>, forced: bool) {
        if !forced && visible == self.visible && !self.rows.is_empty() {
            return;
        }
        let mut retained: BTreeMap<DirectedLane, LaneRow> = std::mem::take(&mut self.rows)
            .into_iter()
            .map(|row| (row.lane, row))
            .collect();
        self.groups.clear();
        for &id in &visible {
            let Some(road) = map.get(id) else { continue };
            let start = self.rows.len();
            let signature = Signature {
                road_points: road.interfaced_points.as_slice().to_vec(),
                turns: road_turns(map, road).collect(),
            };
            for (lane_id, kind) in road.lanes_iter() {
                if !matches!(kind, LaneKind::Driving | LaneKind::Bus) {
                    continue;
                }
                let Some(lane) = map.get(lane_id) else {
                    continue;
                };
                let directed = DirectedLane {
                    lane: lane_id,
                    direction: TraverseDirection::Forward,
                };
                let points: Vec<Vec3> = lane.points.iter().map(|p| p.up(ROAD_LIFT)).collect();
                let kept = retained.remove(&directed).filter(|row| {
                    row.signature.road_points == signature.road_points
                        && row.signature.turns == signature.turns
                });
                let (state, queue) = kept.map_or((LaneState::Unknown, Vec::new()), |row| {
                    (row.state, row.queue)
                });
                self.rows.push(LaneRow {
                    lane: directed,
                    points,
                    signature: Signature {
                        road_points: signature.road_points.clone(),
                        turns: signature.turns.clone(),
                    },
                    state,
                    queue,
                });
            }
            if self.rows.len() > start {
                self.groups.push(Group {
                    road: road.id,
                    lanes: start..self.rows.len(),
                });
            }
        }
        self.visible = visible;
        // What is on screen stays until the replacement is whole.
        self.shown = false;
        self.staging.clear();
        self.built = 0;
        self.pass = None;
        self.dirty = true;
        self.refresh_status();
    }

    /// Build the order list beside the one on screen and swap it in whole.
    fn build_orders(&mut self, draw: &mut ImmediateDraw, meter: &mut WorkMeter) {
        if self.shown {
            return;
        }
        while self.built < self.rows.len() {
            let row = &self.rows[self.built];
            if !meter.spend(WorkKind::Vertex, row.points.len() as u32) {
                return;
            }
            self.staging.push(ImmediateOrder {
                kind: OrderKind::PolyLine {
                    points: row.points.clone(),
                    thickness: lane_width(row.state),
                    loops: false,
                },
                color: lane_color(row.state).into(),
            });
            self.built += 1;
        }
        draw.persistent_orders = std::mem::take(&mut self.staging);
        self.shown = true;
        // Lanes read while the set was being built carry their newest state.
        for index in 0..self.rows.len() {
            self.paint_row(draw, index);
        }
        self.paint_queues(draw);
    }

    fn paint_row(&self, draw: &mut ImmediateDraw, index: usize) {
        if !self.shown {
            return;
        }
        let row = &self.rows[index];
        let order = &mut draw.persistent_orders[index];
        order.color = lane_color(row.state).into();
        if let OrderKind::PolyLine { thickness, .. } = &mut order.kind {
            *thickness = lane_width(row.state);
        }
    }

    fn paint_queues(&self, draw: &mut ImmediateDraw) {
        if !self.shown {
            return;
        }
        draw.persistent_orders.truncate(self.rows.len());
        for row in &self.rows {
            for &[from, to] in &row.queue {
                let lane = PolyLine3::new(row.points.clone());
                let length = lane.length();
                if to <= from || from >= length {
                    continue;
                }
                let extent = lane.cut(from, (length - to).max(0.0));
                draw.polyline(
                    extent
                        .iter()
                        .map(|p| p.up(QUEUE_LIFT - ROAD_LIFT))
                        .collect::<Vec<_>>(),
                    WIDE + 2.0,
                    false,
                )
                .color(QUEUE)
                .persistent();
            }
        }
    }

    fn refresh_status(&mut self) {
        let mut status = Status {
            total: self.rows.len(),
            ..Status::default()
        };
        for row in &self.rows {
            match row.state {
                LaneState::Unknown => {}
                LaneState::Unavailable(reason) => status.unavailable = Some(reason),
                LaneState::Idle => status.measured += 1,
                LaneState::Busy { live, .. } => {
                    status.measured += 1;
                    status.live += usize::from(live);
                }
            }
        }
        self.status = status;
    }

    fn advance(
        &mut self,
        sim: &Simulation,
        draw: &mut ImmediateDraw,
        now: Instant,
        meter: &mut WorkMeter,
    ) {
        let due = self.dirty
            || self
                .last_pass
                .is_none_or(|at| now.saturating_duration_since(at) >= PASS_INTERVAL);
        if self.pass.is_none() && !self.rows.is_empty() && due {
            self.pass = Some(Pass::default());
            self.last_pass = Some(now);
            self.dirty = false;
        }
        let Some(mut pass) = self.pass.take() else {
            return;
        };
        let stamp = sim.info_view_stamp();
        let finished = loop {
            let Some(group) = self.groups.get(pass.group).cloned() else {
                break true;
            };
            let mut index = *pass.lane.get_or_insert(group.lanes.start);
            let mut stalled = false;
            while index < group.lanes.end {
                let lane = self.rows[index].lane;
                let Poll::Ready((state, queue)) = pass.read.resume(sim, lane, stamp, meter) else {
                    stalled = true;
                    break;
                };
                pass.read = LaneRead::default();
                if state == LaneState::Unknown {
                    pass.unknown.push(index);
                } else {
                    self.set_lane(draw, index, state, queue);
                }
                index += 1;
                pass.lane = Some(index);
            }
            if stalled {
                break false;
            }
            if !pass.unknown.is_empty()
                && self
                    .read_live(sim, draw, &group, &mut pass, stamp, meter)
                    .is_pending()
            {
                break false;
            }
            pass.group += 1;
            pass.lane = None;
            pass.live = None;
            pass.unknown.clear();
        };
        // The legend counts what is measured so far, not only after a whole pass.
        self.refresh_status();
        if finished {
            if std::mem::take(&mut self.queues_changed) {
                self.paint_queues(draw);
            }
        } else {
            self.pass = Some(pass);
        }
    }

    fn set_lane(
        &mut self,
        draw: &mut ImmediateDraw,
        index: usize,
        state: LaneState,
        queue: Vec<[f32; 2]>,
    ) {
        let row = &mut self.rows[index];
        if row.queue != queue {
            self.queues_changed = true;
        }
        if row.state != state || row.queue != queue {
            row.state = state;
            row.queue = queue;
            self.paint_row(draw, index);
        }
    }

    /// Lanes without published history take a current-pose read of their road. A
    /// complete read proves a lane empty now; a partial one paints what it saw.
    fn read_live(
        &mut self,
        sim: &Simulation,
        draw: &mut ImmediateDraw,
        group: &Group,
        pass: &mut Pass,
        stamp: ViewStamp,
        meter: &mut WorkMeter,
    ) -> Poll<()> {
        let boundary = stamp.boundary();
        if pass
            .live
            .as_ref()
            .is_none_or(|live| live.road != group.road || live.boundary != boundary)
        {
            pass.live = Some(LivePage {
                road: group.road,
                boundary,
                cursor: RoadReadCursor::default(),
                rows: Vec::new(),
            });
        }
        let live = pass.live.as_mut().unwrap();
        let page = sim.road_live_speed(
            VisibleRoadPiece {
                road: group.road,
                bounds: None,
            },
            boundary,
            &mut live.cursor,
            meter,
        );
        live.rows.extend(page.rows);
        if page.cursor.is_some() {
            return Poll::Pending;
        }
        let complete = page.status == ReadStatus::Ready;
        for &index in &pass.unknown {
            let lane = self.rows[index].lane.lane;
            let (sum, count) = live
                .rows
                .iter()
                .filter(|row| row.lane == lane)
                .fold((0.0f64, 0u32), |(sum, count), row| {
                    (sum + row.speed.effective_ratio, count + 1)
                });
            let state = if count > 0 {
                LaneState::Busy {
                    ratio: Some((sum / f64::from(count)).clamp(0.0, 1.0) as f32),
                    volume: 0.0,
                    live: true,
                }
            } else if complete {
                LaneState::Idle
            } else {
                continue;
            };
            let queue = std::mem::take(&mut self.rows[index].queue);
            self.set_lane(draw, index, state, queue);
        }
        Poll::Ready(())
    }
}

/// One directed lane from published rows, with the extent of any sustained queue.
/// Each stage resumes from its cursor, so no grant has to cover a whole lane.
#[derive(Default)]
struct LaneRead {
    stamp: Option<ViewStamp>,
    history: Option<ReadCursor>,
    rows: Vec<TrafficMinute>,
    state: Option<LaneState>,
    queue: Option<ReadCursor>,
    bins: Vec<[f32; 2]>,
}

impl LaneRead {
    fn resume(
        &mut self,
        sim: &Simulation,
        lane: DirectedLane,
        stamp: ViewStamp,
        meter: &mut WorkMeter,
    ) -> Poll<(LaneState, Vec<[f32; 2]>)> {
        if self.stamp != Some(stamp) {
            // A cursor is only good for the stamp that issued it.
            *self = Self {
                stamp: Some(stamp),
                ..Self::default()
            };
        }
        if self.state.is_none() {
            if !meter.spend(WorkKind::Membership, 1) {
                return Poll::Pending;
            }
            let end = sim.traffic_completed_through();
            let start = end.saturating_sub(HISTORY_MINUTES * TICKS_PER_MINUTE);
            if end > start {
                let page = sim.lane_flow(
                    lane,
                    ObservedInterval {
                        start_tick: start,
                        end_tick: end,
                        resolution: Resolution::Numeric,
                        completeness: Completeness::Complete,
                    },
                    self.history,
                    meter,
                );
                if let ReadStatus::Unavailable(reason) = page.status {
                    return Poll::Ready((LaneState::Unavailable(reason), Vec::new()));
                }
                self.rows.extend(page.rows);
                if page.cursor.is_some() {
                    self.history = page.cursor;
                    return Poll::Pending;
                }
            }
            self.state = Some(pool(&self.rows, sim.lane_current_sample(lane)));
        }
        let state = self.state.unwrap();
        if matches!(
            state,
            LaneState::Busy {
                ratio: Some(ratio), ..
            } if ratio < 0.5
        ) {
            let page = sim.queue_bins(lane, self.queue, meter);
            self.bins
                .extend(page.rows.iter().map(|bin| [bin.from_meters, bin.to_meters]));
            if page.cursor.is_some() {
                self.queue = page.cursor;
                return Poll::Pending;
            }
        }
        Poll::Ready((state, extents(self.bins.drain(..))))
    }
}

/// Adjacent flagged bins draw as one stretch.
fn extents(bins: impl Iterator<Item = [f32; 2]>) -> Vec<[f32; 2]> {
    let mut merged: Vec<[f32; 2]> = Vec::new();
    for [from, to] in bins {
        match merged.last_mut() {
            Some(last) if from <= last[1] + 0.01 => last[1] = last[1].max(to),
            _ => merged.push([from, to]),
        }
    }
    merged
}

fn road_geometry_bounds(map: &Map) -> Option<AABB3> {
    map.roads()
        .values()
        .map(|road| {
            let bounds = road.interfaced_points.bbox();
            AABB3::new(bounds.ll.up(ROAD_LIFT), bounds.ur.up(ROAD_LIFT))
        })
        .reduce(AABB3::union)
}

fn visible_roads(camera: &Camera, map: &Map, road_bounds: Option<AABB3>) -> Vec<RoadID> {
    let Some(bounds) = road_bounds.and_then(|bounds| view::geometry_bounds(camera, bounds)) else {
        return Vec::new();
    };
    let frustum = InfiniteFrustrum::from_reversez_invviewproj(camera.eye(), camera.inv_proj_cache);
    let mut roads: Vec<_> = map
        .spatial_map()
        .query(bounds, ProjectFilter::ROAD)
        .filter_map(|kind| match kind {
            ProjectKind::Road(id) => map.get(id),
            _ => None,
        })
        .filter(|road| {
            road.interfaced_points.segments().any(|segment| {
                let from = segment.src.up(ROAD_LIFT);
                let to = segment.dst.up(ROAD_LIFT);
                frustum.intersects(&AABB3::new(from.min(to), from.max(to)))
            })
        })
        .map(|road| road.id)
        .collect();
    roads.sort_unstable();
    roads.dedup();
    roads
}

fn speed_color(speed: f32) -> [f32; 4] {
    const RED: [f32; 3] = [0.92, 0.045, 0.07];
    const AMBER: [f32; 3] = [0.98, 0.50, 0.025];
    const GREEN: [f32; 3] = [0.025, 0.78, 0.24];

    let (from, to, t) = if speed <= 0.5 {
        (RED, AMBER, speed * 2.0)
    } else {
        (AMBER, GREEN, speed * 2.0 - 1.0)
    };
    let channel = |i: usize| from[i] + (to[i] - from[i]) * t;
    [channel(0), channel(1), channel(2), 1.0]
}

pub(super) fn legend(_uiw: &UiWorld) {
    let status = TRAFFIC.with_borrow(|traffic| traffic.status);
    reflow(
        Alignment::TOP_LEFT,
        Pivot::TOP_LEFT,
        Dim2::pixels(12.0, 112.0),
        || {
            blur_bg(secondary_container().with_alpha(0.94), 8.0, || {
                padxy(10.0, 6.0, || {
                    mincolumn(4.0, || {
                        let color = on_secondary_container();
                        textc(color, "Lane speed relative to limit");
                        minrow(0.0, || {
                            for step in 0..=10 {
                                swatch(speed_color(step as f32 / 10.0), 16.0);
                            }
                        });
                        minrow(0.0, || {
                            textc(color, "Stopped");
                            fixed_spacer((64.0, 0.0));
                            textc(color, "At limit");
                        });
                        minrow(6.0, || {
                            swatch(IDLE, 12.0);
                            textc(color, "Covered, no traffic");
                        });
                        minrow(6.0, || {
                            swatch(NO_DATA, 12.0);
                            textc(color, "No measurement yet");
                        });
                        minrow(6.0, || {
                            swatch(QUEUE, 12.0);
                            textc(color, "Sustained queue");
                        });
                        textc(color, "Width · vehicles entering per game minute");
                        textc(color, status_line(status));
                    });
                });
            });
        },
    );
}

fn status_line(status: Status) -> String {
    if let Some(reason) = status.unavailable {
        return format!(
            "Traffic measurement unavailable · {}",
            unavailable_text(reason)
        );
    }
    if status.total == 0 {
        return "No lanes in view".to_owned();
    }
    let mut line = format!(
        "{} of {} lanes measured · last {HISTORY_MINUTES} game min",
        status.measured, status.total
    );
    if status.live > 0 {
        line.push_str(&format!(" · {} read live", status.live));
    }
    line
}

pub(crate) fn unavailable_text(reason: UnavailableReason) -> &'static str {
    match reason {
        UnavailableReason::Disabled => "observation is off",
        UnavailableReason::Unsupported => "not supported here",
        UnavailableReason::InvalidKey => "the road no longer exists",
    }
}

fn swatch([r, g, b, a]: [f32; 4], width: f32) {
    colored_box_container(Color::from_linear(Vec4::new(r, g, b, a)), || {
        fixed_spacer((width, 9.0));
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gui::overlays::cache::reference_frame_meter;
    use crate::gui::{overlays::OverlayMode, Tool};
    use crate::rendering::OrbitCamera;
    use geom::{vec2, vec3, Camera, Radians, Transform};
    use scenarios::{builders::grid_city, ScenarioCtx};
    use simulation::info_views::Work;
    use simulation::map::{LaneID, LanePatternBuilder, LotKind, MapProject};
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

    fn camera(x: f32, y: f32) -> OrbitCamera {
        let mut camera = Camera::new(vec3(x, y, 0.0), 1600.0, 900.0);
        camera.pitch = Radians(1.3);
        camera.dist = 200.0;
        camera.update();
        OrbitCamera::from_camera(camera)
    }

    fn traffic_ui() -> UiWorld {
        let mut uiw = UiWorld::default();
        uiw.insert(Tool::Hand);
        uiw.insert(OverlayMode::Traffic);
        uiw.insert(ImmediateDraw::default());
        uiw.insert(camera(780.0, 700.0));
        uiw
    }

    fn minute(motion: u64, effective: u128, entries: u64, covered: u64) -> TrafficMinute {
        TrafficMinute {
            start_tick: 0,
            covered_ticks: covered,
            totals: TrafficTotals {
                lane_entries: entries,
                presence_samples: motion,
                motion_samples: motion,
                effective_ratio_millionths: effective,
                ..TrafficTotals::default()
            },
        }
    }

    /// Update until the pass over the visible lanes has finished.
    fn settle(
        overlay: &mut TrafficOverlay,
        sim: &Simulation,
        draw: &mut ImmediateDraw,
        camera: &Camera,
        mut now: Instant,
        mut meter: impl FnMut() -> WorkMeter,
    ) -> Instant {
        // Force a pass: `due` otherwise waits for real time.
        overlay.dirty = true;
        for _ in 0..400 {
            // The capture seam serves pending requests before the overlay draws.
            sim.maintain_info_views(&mut reference_frame_meter());
            let map = sim.map();
            overlay.update(sim, &map, camera, draw, false, now, &mut meter());
            if overlay.pass.is_none() && overlay.shown && !overlay.dirty {
                return now;
            }
            now += PASS_INTERVAL;
        }
        panic!("the lane pass never finished");
    }

    fn lanes_of(overlay: &TrafficOverlay, road: RoadID) -> &[LaneRow] {
        let group = overlay
            .groups
            .iter()
            .find(|group| group.road == road)
            .unwrap();
        &overlay.rows[group.lanes.clone()]
    }

    fn row(overlay: &TrafficOverlay, lane: LaneID) -> &LaneRow {
        overlay
            .rows
            .iter()
            .find(|row| row.lane.lane == lane)
            .unwrap()
    }

    #[test]
    fn p12_g1_pooling_merges_numerators_and_denominators() {
        // Ten samples at full speed and thirty stopped are 25% overall, not the
        // 50% a mean of the two minute means would give.
        let rows = [minute(10, 10_000_000, 6, 100), minute(30, 0, 6, 100)];
        let LaneState::Busy {
            ratio,
            volume,
            live,
        } = pool(&rows, Sample::Missing)
        else {
            panic!("two observed minutes must be busy");
        };
        assert_eq!(ratio, Some(0.25));
        assert_eq!(volume, 6.0);
        assert!(!live);
        // The current partial minute joins by the same rule.
        let LaneState::Busy { ratio, volume, .. } =
            pool(&rows, Sample::Covered(minute(40, 30_000_000, 12, 100)))
        else {
            panic!("a current minute keeps the lane busy");
        };
        assert_eq!(ratio, Some(0.5));
        assert_eq!(volume, 8.0);
    }

    #[test]
    fn p12_g1_pooling_keeps_unknown_idle_and_busy_apart() {
        assert_eq!(pool(&[], Sample::Missing), LaneState::Unknown);
        assert_eq!(pool(&[], Sample::InvalidKey), LaneState::Unknown);
        assert_eq!(pool(&[], Sample::CoveredZero), LaneState::Idle);
        let empty = minute(0, 0, 0, 100);
        assert_eq!(pool(&[empty, empty], Sample::Missing), LaneState::Idle);
        // Presence without a speed observation is traffic, but has no speed.
        let mut dwell = minute(0, 0, 1, 100);
        dwell.totals.presence_samples = 5;
        assert_eq!(
            pool(&[dwell], Sample::Missing),
            LaneState::Busy {
                ratio: None,
                volume: 1.0,
                live: false
            }
        );
        let colors = [
            lane_color(LaneState::Unknown),
            lane_color(LaneState::Idle),
            lane_color(LaneState::Unavailable(UnavailableReason::Disabled)),
        ];
        assert_ne!(colors[0], colors[1]);
        assert_eq!(colors[0], colors[2]);
    }

    #[test]
    fn p12_g1_width_follows_volume_and_color_follows_speed() {
        let busy = |ratio, volume| LaneState::Busy {
            ratio: Some(ratio),
            volume,
            live: false,
        };
        assert_eq!(lane_color(busy(0.2, 1.0)), lane_color(busy(0.2, 30.0)));
        assert!(lane_width(busy(0.2, 1.0)) < lane_width(busy(0.2, 30.0)));
        assert_eq!(lane_width(busy(0.1, 6.0)), lane_width(busy(0.9, 6.0)));
        assert_ne!(lane_color(busy(0.1, 6.0)), lane_color(busy(0.9, 6.0)));
        assert_eq!(lane_width(busy(0.5, 1e9)), WIDE);
        assert_eq!(lane_width(LaneState::Idle), THIN);
    }

    #[test]
    fn p12_g1_overlay_paints_measured_lane_speed_from_published_rows() {
        let (mut ctx, road, lane, _) = city();
        ctx.sim.set_info_observation(true);
        let camera = camera(780.0, 700.0).camera;
        let mut overlay = TrafficOverlay::default();
        let mut draw = ImmediateDraw::default();
        let mut now = Instant::now();
        // Geometry requests raised by the first reads are served while ticks run.
        for _ in 0..40 {
            now = settle(
                &mut overlay,
                &ctx.sim,
                &mut draw,
                &camera,
                now,
                reference_frame_meter,
            );
            ctx.run_ticks(10);
        }
        now = settle(
            &mut overlay,
            &ctx.sim,
            &mut draw,
            &camera,
            now,
            reference_frame_meter,
        );
        let _ = now;
        let stopped = row(&overlay, lane);
        assert_eq!(
            stopped.state,
            LaneState::Busy {
                ratio: Some(0.0),
                volume: 0.0,
                live: false
            },
            "a car that never moves is measured at zero speed"
        );
        let index = overlay
            .rows
            .iter()
            .position(|row| row.lane.lane == lane)
            .unwrap();
        assert_eq!(
            <[f32; 4]>::from(draw.persistent_orders[index].color),
            speed_color(0.0)
        );
        let opposite = lanes_of(&overlay, road)
            .iter()
            .find(|row| row.lane.lane != lane)
            .unwrap();
        assert_eq!(opposite.state, LaneState::Idle);
        let status = overlay.status;
        assert_eq!(status.measured, status.total);
        assert!(status.total >= 2);
    }

    #[test]
    fn p12_g1_overlay_pages_its_reads_and_resumes_to_the_same_result() {
        let (mut ctx, _, _, _) = city();
        ctx.sim.set_info_observation(true);
        let camera = camera(780.0, 700.0).camera;
        let mut warm = (TrafficOverlay::default(), ImmediateDraw::default());
        let mut now = Instant::now();
        for _ in 0..40 {
            now = settle(
                &mut warm.0,
                &ctx.sim,
                &mut warm.1,
                &camera,
                now,
                reference_frame_meter,
            );
            ctx.run_ticks(10);
        }
        now = settle(
            &mut warm.0,
            &ctx.sim,
            &mut warm.1,
            &camera,
            now,
            reference_frame_meter,
        );
        // A fresh overlay with a few credits per frame reaches the same states.
        let small = || {
            WorkMeter::new(
                Work::uniform(4096)
                    .with(WorkKind::Membership, 6)
                    .with(WorkKind::Vertex, 64),
            )
        };
        let mut paged = (TrafficOverlay::default(), ImmediateDraw::default());
        let map = ctx.sim.map();
        paged.0.update(
            &ctx.sim,
            &map,
            &camera,
            &mut paged.1,
            false,
            now,
            &mut small(),
        );
        assert!(
            paged.0.pass.is_some() || !paged.0.shown,
            "a small grant must not finish the whole pass in one frame"
        );
        drop(map);
        settle(&mut paged.0, &ctx.sim, &mut paged.1, &camera, now, small);
        let states = |overlay: &TrafficOverlay| {
            overlay
                .rows
                .iter()
                .map(|row| (row.lane, row.state))
                .collect::<Vec<_>>()
        };
        assert_eq!(states(&paged.0), states(&warm.0));
        assert!(paged.0.rows.len() >= 2);
    }

    #[test]
    fn p12_g1_overlay_paints_a_cold_paused_city_from_current_poses() {
        let (ctx, road, lane, _) = city();
        ctx.sim.set_info_observation(true);
        let camera = camera(780.0, 700.0).camera;
        let mut overlay = TrafficOverlay::default();
        let mut draw = ImmediateDraw::default();
        let mut now = Instant::now();
        let tick = ctx.sim.get_tick();
        let map = ctx.sim.map();
        // No tick runs. Bounded maintenance at the pause serves the requests.
        for _ in 0..200 {
            ctx.sim.maintain_info_views(&mut reference_frame_meter());
            overlay.update(
                &ctx.sim,
                &map,
                &camera,
                &mut draw,
                false,
                now,
                &mut reference_frame_meter(),
            );
            now += PASS_INTERVAL;
            if matches!(
                row(&overlay, lane).state,
                LaneState::Busy { live: true, .. }
            ) {
                break;
            }
        }
        assert_eq!(
            ctx.sim.get_tick(),
            tick,
            "the cold read stepped the simulation"
        );
        assert_eq!(
            row(&overlay, lane).state,
            LaneState::Busy {
                ratio: Some(0.0),
                volume: 0.0,
                live: true
            }
        );
        // A proven-complete read of a lane nobody stands on is idle, not unknown.
        let other = lanes_of(&overlay, road)
            .iter()
            .find(|row| row.lane.lane != lane)
            .unwrap();
        assert_eq!(other.state, LaneState::Idle);
        assert!(overlay.status.live >= 1);
    }

    #[test]
    fn p12_g1_overlay_keeps_lane_state_through_unrelated_edits() {
        let (ctx, road, lane, _) = city();
        ctx.sim.set_info_observation(true);
        let camera = camera(780.0, 700.0).camera;
        let mut overlay = TrafficOverlay::default();
        let mut draw = ImmediateDraw::default();
        let mut now = Instant::now();
        let map = ctx.sim.map();
        for _ in 0..200 {
            ctx.sim.maintain_info_views(&mut reference_frame_meter());
            overlay.update(
                &ctx.sim,
                &map,
                &camera,
                &mut draw,
                false,
                now,
                &mut reference_frame_meter(),
            );
            now += PASS_INTERVAL;
            if row(&overlay, lane).state != LaneState::Unknown {
                break;
            }
        }
        drop(map);
        let proven = row(&overlay, lane).state;
        assert_ne!(proven, LaneState::Unknown);
        let update = |overlay: &mut TrafficOverlay, draw: &mut ImmediateDraw, now| {
            let map = ctx.sim.map();
            overlay.update(
                &ctx.sim,
                &map,
                &camera,
                draw,
                false,
                now,
                &mut reference_frame_meter(),
            );
        };
        {
            let mut map = ctx.sim.write::<Map>();
            let lot = map.lots().keys().next().unwrap();
            map.set_lot_kind(lot, LotKind::Residential);
        }
        update(&mut overlay, &mut draw, now);
        assert_eq!(row(&overlay, lane).state, proven);

        let pattern = LanePatternBuilder::default().build();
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
                &pattern,
            )
            .unwrap();
        update(&mut overlay, &mut draw, now);
        assert_eq!(row(&overlay, lane).state, proven);

        {
            let mut map = ctx.sim.write::<Map>();
            let src = map.get(road).unwrap().src;
            let pos = map.get(src).unwrap().pos;
            map.make_connection(
                MapProject {
                    pos,
                    kind: ProjectKind::Intersection(src),
                },
                ground(pos - vec3(0.0, 100.0, 0.0)),
                None,
                &pattern,
            )
            .unwrap();
            assert!(map.get(road).is_some());
        }
        update(&mut overlay, &mut draw, now);
        assert!(
            lanes_of(&overlay, road)
                .iter()
                .all(|row| row.state == LaneState::Unknown),
            "a road whose junction changed must be measured again"
        );
    }

    #[test]
    fn p12_g1_overlay_includes_a_visible_elevated_road() {
        let (ctx, _, _, _) = city();
        let mut map = ctx.sim.write::<Map>();
        let ground = |pos| MapProject {
            pos,
            kind: ProjectKind::Ground,
        };
        let (_, bridge) = map
            .make_connection(
                ground(vec3(900.0, 850.0, 100.0)),
                ground(vec3(900.0, 950.0, 100.0)),
                None,
                &LanePatternBuilder::default().build(),
            )
            .unwrap();
        let mut camera = Camera::new(vec3(900.0, 900.0, 95.0), 1600.0, 900.0);
        camera.yaw = Radians(0.0);
        camera.pitch = Radians(0.28);
        camera.dist = 35.0;
        camera.update();

        assert!(visible_roads(&camera, &map, road_geometry_bounds(&map)).contains(&bridge));
    }

    #[test]
    fn p12_g1_overlay_refreshes_when_the_camera_or_topology_changes() {
        let (ctx, road, _, _) = city();
        super::super::reset_world_cache();
        let uiw = traffic_ui();
        let lanes = {
            let map = ctx.sim.map();
            map.get(road)
                .unwrap()
                .lanes_iter()
                .filter(|&(_, kind)| matches!(kind, LaneKind::Driving | LaneKind::Bus))
                .count()
        };
        let orders = || {
            super::super::draw(&ctx.sim, &uiw);
            uiw.read::<ImmediateDraw>().persistent_orders.len()
        };
        assert_eq!(orders(), lanes);
        *uiw.camera_mut() = camera(1500.0, 1500.0);
        assert_eq!(orders(), 0);
        *uiw.camera_mut() = camera(780.0, 700.0);
        assert_eq!(orders(), lanes);
        *uiw.write::<OverlayMode>() = OverlayMode::Off;
        assert_eq!(orders(), 0);
        *uiw.write::<OverlayMode>() = OverlayMode::Traffic;
        assert_eq!(orders(), lanes);
        ctx.sim.write::<Map>().remove_road(road).unwrap();
        assert_eq!(orders(), 0);
    }

    #[test]
    fn p12_g1_overlay_reads_leave_simulation_hashes_unchanged() {
        let (mut sampled, _, _, _) = city();
        let (mut control, _, _, _) = city();
        sampled.sim.set_info_observation(true);
        control.sim.set_info_observation(true);
        let camera = camera(780.0, 700.0).camera;
        let mut overlay = TrafficOverlay::default();
        let mut draw = ImmediateDraw::default();
        let paused = sampled.sim.hashes();
        assert_eq!(paused, control.sim.hashes());
        let now = Instant::now();
        for step in 0..20u32 {
            sampled.run_ticks(5);
            control.run_ticks(5);
            let map = sampled.sim.map();
            overlay.update(
                &sampled.sim,
                &map,
                &camera,
                &mut draw,
                false,
                now + step * PASS_INTERVAL,
                &mut reference_frame_meter(),
            );
        }
        assert!(overlay.shown && !overlay.rows.is_empty());
        assert_eq!(sampled.sim.hashes(), control.sim.hashes());
    }

    #[test]
    fn p12_g1_overlay_work_follows_visible_lanes_not_the_fleet() {
        let spent = |far_cars: usize| {
            let (mut ctx, _, _, _) = city();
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
            ctx.sim.set_info_observation(true);
            let camera = camera(780.0, 700.0).camera;
            let mut overlay = TrafficOverlay::default();
            let mut draw = ImmediateDraw::default();
            let mut now = Instant::now();
            for _ in 0..30 {
                now = settle(
                    &mut overlay,
                    &ctx.sim,
                    &mut draw,
                    &camera,
                    now,
                    reference_frame_meter,
                );
                ctx.run_ticks(10);
            }
            let map = ctx.sim.map();
            let mut meter = reference_frame_meter();
            overlay.dirty = true;
            overlay.update(
                &ctx.sim,
                &map,
                &camera,
                &mut draw,
                false,
                now + PASS_INTERVAL,
                &mut meter,
            );
            assert!(
                overlay.pass.is_none(),
                "one full grant finishes a small pass"
            );
            meter.work().count(WorkKind::Membership)
        };
        let alone = spent(0);
        let crowded = spent(180);
        assert!(alone > 0);
        assert_eq!(
            alone, crowded,
            "a fleet outside the view changed the read work"
        );
    }
}
