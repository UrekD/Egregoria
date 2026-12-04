use std::cell::RefCell;
use std::collections::{BTreeMap, VecDeque};
use std::sync::OnceLock;
use std::task::Poll;

use common::ChunkID_256;
use geom::{LinearColor, Vec2, AABB};
use prototypes::{ServiceKind, TICKS_PER_MINUTE};
use simulation::info_views::fields::{
    FieldCursor, FieldLayer, FireCursor, FireMarker, ProviderCursor, RegionalCandidates,
    RegionalMode, RegionalRevision, UtilityTarget,
};
use simulation::info_views::{ReadCursor, ReadStatus, WorkKind, WorkMeter};
use simulation::map::{BuildingID, Map, ProjectFilter, ProjectKind, RoadID};
use simulation::Simulation;

use super::ground::{alpha_byte, encode, Atlas, AtlasLayout, PITCH, SCORE_RADIUS};
use super::{cache, legend, OverlayMode};
use crate::gui::InspectedBuilding;
use crate::rendering::immediate::ImmediateDraw;
use crate::uiworld::UiWorld;

thread_local! {
    static FRAME_WORK: RefCell<WorkMeter> = RefCell::new(cache::reference_frame_meter());
}

pub(crate) fn with_render_meter<R>(read: impl FnOnce(&mut WorkMeter) -> R) -> R {
    FRAME_WORK.with_borrow_mut(read)
}

pub(super) fn configure(sim: &Simulation) {
    FRAME_WORK.set(cache::reference_frame_meter());
    static MODES: OnceLock<Vec<RegionalMode>> = OnceLock::new();
    let modes = MODES.get_or_init(|| {
        let value = std::env::var("EGR_REGIONAL_VIEWS").unwrap_or_default();
        if value == "all" {
            return RegionalMode::ALL.to_vec();
        }
        value
            .split(',')
            .filter_map(|mode| match mode.trim() {
                "environment" => Some(RegionalMode::Environment),
                "coverage" => Some(RegionalMode::Coverage),
                "fire" => Some(RegionalMode::Fire),
                "utilities" => Some(RegionalMode::Utilities),
                "hydrology" => Some(RegionalMode::Hydrology),
                "placement" => Some(RegionalMode::Placement),
                _ => None,
            })
            .collect()
    });
    if !modes.is_empty() {
        sim.set_regional_modes(modes);
        sim.set_info_observation(true);
        sim.maintain_regional_views(sim.info_view_stamp(), &mut cache::reference_frame_meter());
    }
}

pub(super) fn layer(mode: OverlayMode) -> Option<FieldLayer> {
    match mode {
        OverlayMode::Pollution => Some(FieldLayer::Pollution),
        OverlayMode::LandValue => Some(FieldLayer::LandValue),
        OverlayMode::Happiness => Some(FieldLayer::Happiness),
        _ => None,
    }
}

pub(super) fn ground_revision(sim: &Simulation, mode: OverlayMode) -> Option<RegionalRevision> {
    if let Some(layer) = layer(mode) {
        return sim
            .regional_mode_enabled(RegionalMode::Environment)
            .then(|| sim.regional_field_revision(layer));
    }
    if let OverlayMode::Coverage(kind) = mode {
        return sim
            .regional_mode_enabled(RegionalMode::Coverage)
            .then(|| sim.regional_coverage_revision(kind));
    }
    if mode.is_utility() && sim.regional_mode_enabled(RegionalMode::Utilities) {
        return Some(sim.regional_utility_revision());
    }
    None
}

#[derive(Clone, Copy, PartialEq)]
pub(super) struct RasterKey {
    pub mode: OverlayMode,
    pub source: RegionalRevision,
    pub bounds: AABB,
    pub focus: Option<simulation::map::ElectricityNetworkID>,
}

impl RasterKey {
    pub fn new(
        mode: OverlayMode,
        source: RegionalRevision,
        bounds: AABB,
        map: &Map,
        focus: Option<simulation::map::ElectricityNetworkID>,
    ) -> Self {
        let world = map.environment().bounds();
        let tile = ChunkID_256::SIZE_F32;
        let bounds = AABB {
            ll: ((bounds.ll / tile).floor() * tile).max(world.ll),
            ur: ((bounds.ur / tile).ceil() * tile).min(world.ur),
        };
        Self {
            mode,
            source,
            bounds,
            focus,
        }
    }
}

pub(super) struct RegionalRaster {
    pub key: RasterKey,
    atlas: Atlas,
    scores: Vec<[f32; 2]>,
    queue: VecDeque<Paint>,
    tasks: Sources,
    finishing: Option<usize>,
    pending_providers: bool,
}

enum Sources {
    Scalar {
        layer: FieldLayer,
        last: ChunkID_256,
        chunk: ChunkID_256,
        cursor: Option<FieldCursor>,
        done: bool,
    },
    Coverage {
        bounds: AABB,
        cursor: Option<ProviderCursor>,
        done: bool,
    },
    Utilities {
        candidates: Option<RegionalCandidates>,
        road: Option<(RoadID, usize)>,
    },
}

struct Paint {
    // All coordinates are clipped to the atlas before the first texel visit.
    min: [u32; 2],
    max: [u32; 2],
    xy: [u32; 2],
    brush: Brush,
}

enum Brush {
    Sample(f32),
    Score {
        center: Vec2,
        value: f32,
    },
    Reach {
        center: Vec2,
        radius: f32,
    },
    Road {
        start: Vec2,
        end: Vec2,
        radius: f32,
        color: [f32; 4],
        opacity: f32,
    },
}

impl Paint {
    fn new(layout: &AtlasLayout, bounds: AABB, brush: Brush) -> Option<Self> {
        let first = ((bounds.ll - layout.origin) / layout.pitch - Vec2::splat(0.5)).ceil();
        let last = ((bounds.ur - layout.origin) / layout.pitch - Vec2::splat(0.5)).floor();
        let min = [first.x.max(0.0) as u32, first.y.max(0.0) as u32];
        let last = [last.x as i32, last.y as i32];
        if last[0] < min[0] as i32 || last[1] < min[1] as i32 || layout.size.contains(&0) {
            return None;
        }
        let max = [
            layout.size[0].saturating_sub(1).min(last[0] as u32),
            layout.size[1].saturating_sub(1).min(last[1] as u32),
        ];
        (min[0] <= max[0] && min[1] <= max[1]).then_some(Self {
            min,
            max,
            xy: min,
            brush,
        })
    }

    fn next(&mut self, layout: &AtlasLayout) -> Option<(usize, Vec2)> {
        let [x, y] = self.xy;
        if y > self.max[1] {
            return None;
        }
        self.xy = if x < self.max[0] {
            [x + 1, y]
        } else {
            [self.min[0], y + 1]
        };
        Some((
            y as usize * layout.size[0] as usize + x as usize,
            layout.center(x as i32, y as i32),
        ))
    }
}

impl RegionalRaster {
    pub fn start(key: RasterKey, meter: &mut WorkMeter) -> Option<Self> {
        let mut pitch = PITCH;
        let extent = key.bounds.ur - key.bounds.ll;
        let weighted = matches!(key.mode, OverlayMode::Happiness | OverlayMode::LandValue);
        let bytes_per_pixel = if weighted { 12 } else { 4 };
        let mut size = [
            (extent.x / pitch).ceil() as u32,
            (extent.y / pitch).ceil() as u32,
        ];
        // The shared renderer's frame copy grant is 1 MiB. Choose the coarsest
        // required lattice only when the viewport exceeds that grant.
        while u64::from(size[0]) * u64::from(size[1]) * u64::from(bytes_per_pixel) > 512 * 512 * 4 {
            pitch *= 2.0;
            size = [
                (extent.x / pitch).ceil() as u32,
                (extent.y / pitch).ceil() as u32,
            ];
        }
        let layout = AtlasLayout {
            origin: key.bounds.ll,
            extent,
            size,
            pitch,
        };
        let len = layout.len();
        if !meter.spend(WorkKind::CopiedByte, len as u32 * bytes_per_pixel) {
            return None;
        }
        let tasks = if let Some(layer) = layer(key.mode) {
            let bounds = if weighted {
                key.bounds.expand(SCORE_RADIUS)
            } else {
                key.bounds
            };
            Sources::Scalar {
                layer,
                chunk: ChunkID_256::new(bounds.ll),
                last: ChunkID_256::new(bounds.ur - Vec2::splat(0.125)),
                cursor: None,
                done: len == 0,
            }
        } else if let OverlayMode::Coverage(kind) = key.mode {
            let reach = crate::gui::overlays::fields::max_service_radius(kind);
            Sources::Coverage {
                bounds: key.bounds.expand(reach),
                cursor: None,
                done: len == 0,
            }
        } else {
            Sources::Utilities {
                candidates: RegionalCandidates::new(key.bounds.expand(128.0)),
                road: None,
            }
        };
        Some(Self {
            key,
            tasks,
            atlas: Atlas {
                layout,
                rgba: vec![0; len * 4],
            },
            scores: if weighted {
                vec![[0.0; 2]; len]
            } else {
                Vec::new()
            },
            queue: VecDeque::new(),
            finishing: None,
            pending_providers: false,
        })
    }

    pub fn advance(&mut self, sim: &Simulation, map: &Map, meter: &mut WorkMeter) -> bool {
        let scale = self.key.mode.scale().unwrap();
        let layout = &self.atlas.layout;
        loop {
            while let Some(paint) = self.queue.front_mut() {
                if paint.xy[1] > paint.max[1] {
                    self.queue.pop_front();
                    continue;
                }
                if !meter.spend(WorkKind::Projection, 1) {
                    return false;
                }
                let (index, pos) = paint.next(layout).unwrap();
                let pixel = &mut self.atlas.rgba[index * 4..index * 4 + 4];
                match paint.brush {
                    Brush::Sample(pollution) => encode(
                        pixel,
                        scale.color(pollution),
                        (pollution / 18.0).sqrt().min(1.0),
                    ),
                    Brush::Score { center, value } => {
                        let weight = (1.0 - pos.distance(center) / SCORE_RADIUS).max(0.0).powi(2);
                        self.scores[index][0] += weight * value;
                        self.scores[index][1] += weight;
                    }
                    Brush::Reach { center, radius } => {
                        let weight = 1.0 - pos.distance(center) / radius;
                        if alpha_byte(legend::REACH_COLOR[3] * weight) > pixel[3]
                            && !map.environment().is_water(pos)
                        {
                            encode(pixel, legend::REACH_COLOR, weight);
                        }
                    }
                    Brush::Road {
                        start,
                        end,
                        radius,
                        color,
                        opacity,
                    } => {
                        let span = end - start;
                        let along = ((pos - start).dot(span) / span.mag2().max(f32::EPSILON))
                            .clamp(0.0, 1.0);
                        let distance = pos.distance(start + along * span);
                        let fade = ((radius - distance) / PITCH).clamp(0.0, 1.0);
                        if alpha_byte(color[3] * opacity * fade) > pixel[3] {
                            encode(pixel, color, opacity * fade);
                        }
                    }
                }
            }

            match &mut self.tasks {
                Sources::Scalar {
                    layer,
                    chunk,
                    last,
                    cursor,
                    done,
                } if !*done => {
                    let lod = (layout.pitch / PITCH).log2() as u8;
                    let page = sim.field_chunk(*layer, *chunk, lod, cursor, meter);
                    for row in page.rows {
                        let (bounds, brush) = if *layer == FieldLayer::Pollution {
                            let pitch = layout.pitch;
                            let local = ((row.position - layout.origin) / pitch).floor() * pitch
                                + Vec2::splat(pitch * 0.5);
                            let center = layout.origin + local;
                            (
                                AABB {
                                    ll: center,
                                    ur: center,
                                },
                                Brush::Sample(row.value),
                            )
                        } else {
                            let margin = Vec2::splat(SCORE_RADIUS);
                            (
                                AABB {
                                    ll: row.position - margin,
                                    ur: row.position + margin,
                                },
                                Brush::Score {
                                    center: row.position,
                                    value: row.value,
                                },
                            )
                        };
                        self.queue.extend(Paint::new(layout, bounds, brush));
                    }
                    if page.status == ReadStatus::Ready {
                        if *chunk == *last {
                            *done = true;
                        } else if chunk.0 < last.0 {
                            chunk.0 += 1;
                        } else {
                            chunk.0 = ChunkID_256::new(if *layer == FieldLayer::Pollution {
                                self.key.bounds.ll
                            } else {
                                self.key.bounds.ll - Vec2::splat(SCORE_RADIUS)
                            })
                            .0;
                            chunk.1 += 1;
                        }
                    } else if self.queue.is_empty() {
                        return false;
                    }
                }
                Sources::Coverage {
                    bounds,
                    cursor,
                    done,
                } if !*done => {
                    let OverlayMode::Coverage(kind) = self.key.mode else {
                        unreachable!()
                    };
                    let page = sim.provider_page(kind, *bounds, cursor, meter);
                    for row in page.rows {
                        self.pending_providers |= row.pending;
                        let center = row.source.center;
                        let radius = row.source.served_distance_m;
                        if radius > 0.0 && row.source.effective_capacity > 0.0 {
                            let margin = Vec2::splat(radius);
                            self.queue.extend(Paint::new(
                                layout,
                                AABB {
                                    ll: center - margin,
                                    ur: center + margin,
                                },
                                Brush::Reach { center, radius },
                            ));
                        }
                    }
                    *done = page.status == ReadStatus::Ready;
                    if !*done && self.queue.is_empty() {
                        return false;
                    }
                }
                Sources::Utilities { candidates, road } => {
                    if let Some((id, next)) = road.as_mut() {
                        let Some(value) = map.get(*id) else {
                            *road = None;
                            continue;
                        };
                        let Some(points) = value.points().as_slice().get(*next..*next + 2) else {
                            *road = None;
                            continue;
                        };
                        if !meter.spend(WorkKind::Expansion, 1) {
                            return false;
                        }
                        *next += 1;
                        let [start, end] = [points[0].xy(), points[1].xy()];
                        let Some(readout) = sim.utility_display_at(UtilityTarget::Road(*id)) else {
                            continue;
                        };
                        let focused = self.key.focus.is_some() && self.key.focus == readout.network;
                        let radius = value.width * 0.5 + if focused { 52.0 } else { 36.0 };
                        let opacity = match self.key.focus {
                            Some(_) if focused => 1.0,
                            Some(_) => 0.34,
                            None => 0.75,
                        };
                        let color = legend::utility_color(self.key.mode.utility_state(&readout));
                        let margin = Vec2::splat(radius);
                        self.queue.extend(Paint::new(
                            layout,
                            AABB {
                                ll: start.min(end) - margin,
                                ur: start.max(end) + margin,
                            },
                            Brush::Road {
                                start,
                                end,
                                radius,
                                color,
                                opacity,
                            },
                        ));
                    } else if let Some(cursor) = candidates.as_mut() {
                        match cursor.next(map, ProjectFilter::ROAD, meter) {
                            Poll::Ready(Some(ProjectKind::Road(id))) => *road = Some((id, 0)),
                            Poll::Ready(Some(_)) => {}
                            Poll::Ready(None) => *candidates = None,
                            Poll::Pending => return false,
                        }
                    } else {
                        break;
                    }
                }
                _ => break,
            }
        }
        let offset = self.finishing.get_or_insert(0);
        while let Some(&[sum, weight]) = self.scores.get(*offset) {
            if !meter.spend(WorkKind::Projection, 1) {
                return false;
            }
            if weight > 0.0 {
                encode(
                    &mut self.atlas.rgba[*offset * 4..*offset * 4 + 4],
                    scale.color(sum / weight),
                    weight.min(1.0),
                );
            }
            *offset += 1;
        }
        true
    }

    pub fn finish(self) -> (Atlas, bool) {
        (self.atlas, self.pending_providers)
    }
}

fn max_service_radius(kind: ServiceKind) -> f32 {
    prototypes::ServicePrototype::iter()
        .filter(|proto| proto.service_kind == kind)
        .map(|proto| proto.radius_m)
        .fold(0.0, f32::max)
}

#[derive(Default)]
struct FireDraw {
    revision: Option<(RegionalRevision, AABB)>,
    cursor: Option<FireCursor>,
    markers: BTreeMap<(BuildingID, bool), FireMarker>,
    route: Option<ReadCursor>,
    route_site: Option<BuildingID>,
}

thread_local! {
    static FIRE: RefCell<FireDraw> = RefCell::default();
}

pub(super) fn reset() {
    FIRE.with_borrow_mut(|state| *state = FireDraw::default());
    reset_markers();
}

pub(super) fn draw_fire(
    sim: &Simulation,
    ui: &UiWorld,
    bounds: AABB,
    draw: &mut ImmediateDraw,
    meter: &mut WorkMeter,
) -> String {
    let source = sim.regional_map_revision();
    FIRE.with_borrow_mut(|state| {
        if state.revision != Some((source, bounds)) {
            *state = FireDraw {
                revision: Some((source, bounds)),
                ..FireDraw::default()
            };
        }
        let page = sim.fire_page(bounds, &mut state.cursor, meter);
        for row in page.rows {
            let id = match row {
                FireMarker::Incident { incident, .. } => (incident.site, false),
                FireMarker::Station { site, .. } => (site, true),
            };
            state.markers.insert(id, row);
        }
        let colors = simulation::colors();
        for row in state.markers.values() {
            if !meter.spend(WorkKind::Vertex, 32) {
                break;
            }
            match *row {
                FireMarker::Incident {
                    incident, arrived, ..
                } => {
                    if sim
                        .read::<simulation::souls::events::ServiceIncidents>()
                        .incident(incident.site)
                        .is_some_and(|live| live.id == incident.id)
                    {
                        let color = if arrived {
                            colors.gui_success
                        } else {
                            colors.gui_danger
                        };
                        draw.stroke_circle(incident.position.up(0.4), 4.0, 1.0)
                            .color(color);
                    }
                }
                FireMarker::Station {
                    position,
                    busy,
                    blocked,
                    ..
                } => {
                    let color = if blocked {
                        colors.gui_danger.into()
                    } else if busy {
                        LinearColor::new(1.0, 0.70, 0.20, 1.0)
                    } else {
                        colors.gui_success.into()
                    };
                    draw.stroke_circle(position.up(0.5), 2.5, 0.7).color(color);
                }
            }
        }
        let site = ui.read::<InspectedBuilding>().e;
        if state.route_site != site {
            state.route_site = site;
            state.route = None;
        }
        if let Some(site) = site {
            let page = sim.fire_route_page(site, state.route, meter);
            state.route = page.cursor;
            for [from, to] in page.rows {
                draw.line(from.up(0.5), to.up(0.5), 0.7)
                    .color(LinearColor::new(1.0, 0.70, 0.20, 1.0));
            }
        }
    });
    let minutes = |ticks| ticks as f64 / TICKS_PER_MINUTE as f64;
    let mut label = sim.active_fire_summary(meter).map_or_else(
        || "Fire response updating".to_owned(),
        |current| {
            let mut active = format!(
                "{} active fires · {} crews on scene · {} awaiting arrival",
                current.active, current.on_scene, current.awaiting
            );
            if current.awaiting != 0 {
                active.push_str(&format!(
                    " · Oldest wait {:.1} min",
                    minutes(current.oldest_pending_ticks)
                ));
            }
            active
        },
    );
    if let Some(history) = sim.fire_history() {
        let coverage = if history.complete {
            "24 game hours"
        } else {
            "Partial 24-hour history"
        };
        label.push_str(&format!(
            "\n{coverage} · {} fire losses · {} verified arrivals",
            history.losses, history.verified_arrivals
        ));
        if let (Some(p50), Some(p95)) = (history.p50_ticks, history.p95_ticks) {
            label.push_str(&format!(
                " · First arrival p50 {:.1} / p95 {:.1} min",
                minutes(p50),
                minutes(p95)
            ));
        }
        if history.paging {
            label.push_str(" · Reading retained events");
        }
    }
    label
}

#[derive(Default)]
struct MarkerDraw {
    key: Option<(OverlayMode, RegionalRevision, AABB)>,
    candidates: Option<RegionalCandidates>,
    rows: BTreeMap<BuildingID, Marker>,
    paint_after: Option<BuildingID>,
}

struct Marker {
    footprint: geom::OBB,
    height: f32,
    color: Option<[f32; 4]>,
    outline: Option<[f32; 4]>,
}

thread_local! {
    static MARKERS: RefCell<MarkerDraw> = RefCell::default();
}

pub(super) fn reset_markers() {
    MARKERS.with_borrow_mut(|state| *state = MarkerDraw::default());
}

pub(super) fn draw_markers(
    sim: &Simulation,
    map: &Map,
    mode: OverlayMode,
    bounds: AABB,
    draw: &mut ImmediateDraw,
    meter: &mut WorkMeter,
) {
    if !matches!(mode, OverlayMode::Coverage(_)) && !mode.is_utility() {
        return;
    }
    let source = ground_revision(sim, mode).unwrap();
    let bounds = RasterKey::new(mode, source, bounds, map, None).bounds;
    MARKERS.with_borrow_mut(|state| {
        let key = (mode, source, bounds);
        if state.key != Some(key) {
            draw.clear_persistent();
            *state = MarkerDraw {
                key: Some(key),
                candidates: RegionalCandidates::new(bounds),
                ..MarkerDraw::default()
            };
        }
        if let Some(candidates) = &mut state.candidates {
            loop {
                if !meter.spend(WorkKind::Expansion, 1) {
                    break;
                }
                let id = match candidates.next(map, ProjectFilter::BUILDING, meter) {
                    Poll::Ready(Some(ProjectKind::Building(id))) => id,
                    Poll::Ready(Some(_)) => continue,
                    Poll::Ready(None) => {
                        state.candidates = None;
                        break;
                    }
                    Poll::Pending => break,
                };
                let Some(building) = map
                    .get(id)
                    .filter(|building| bounds.contains(building.obb.center()))
                else {
                    continue;
                };
                let marker = if let OverlayMode::Coverage(kind) = mode {
                    let source = sim.service_display_at(kind, id);
                    let color = if super::is_coverage_receiver(building.kind) {
                        use simulation::info_views::Sample;
                        match sim.service_coverage_at(kind, id) {
                            Sample::Covered(score) => Some(mode.scale().unwrap().color(score)),
                            Sample::CoveredZero => Some(mode.scale().unwrap().color(0.0)),
                            _ => None,
                        }
                    } else {
                        None
                    };
                    let outline = source.map(|row| {
                        if row.source.effective_capacity > 0.0 {
                            legend::COVERAGE_PROVIDER_COLOR
                        } else {
                            legend::INACTIVE_PROVIDER_COLOR
                        }
                    });
                    Marker {
                        footprint: building.obb.expand(super::FOOTPRINT_PADDING),
                        height: building.height + 0.35,
                        color,
                        outline,
                    }
                } else {
                    let Some((footprint, provider, network)) =
                        super::utility_marker(sim, map, mode, building)
                    else {
                        continue;
                    };
                    let readout = sim.regional_network_readout(network);
                    Marker {
                        footprint,
                        height: building.height + 0.35,
                        color: Some(legend::utility_color(mode.utility_state(&readout))),
                        outline: provider.then_some(legend::COVERAGE_PROVIDER_COLOR),
                    }
                };
                if marker.color.is_some() || marker.outline.is_some() {
                    state.rows.insert(id, marker);
                }
            }
        }
        // Keep the accepted geometry, and reserve enough work for each marker
        // before extending the retained list.
        if state.candidates.is_some() {
            return;
        }
        let lower = state
            .paint_after
            .map_or(std::ops::Bound::Unbounded, std::ops::Bound::Excluded);
        for (&id, marker) in state.rows.range((lower, std::ops::Bound::Unbounded)) {
            if !meter.spend(WorkKind::Vertex, 24) {
                break;
            }
            if let Some(color) = marker.color {
                draw.obb(marker.footprint, marker.height)
                    .color(color)
                    .persistent();
            }
            if let Some(color) = marker.outline {
                let footprint = marker.footprint.expand(super::FOOTPRINT_PADDING);
                for edge in footprint.segments() {
                    draw.line(edge.src.z(marker.height), edge.dst.z(marker.height), 0.75)
                        .color(color)
                        .persistent();
                }
            }
            state.paint_after = Some(id);
        }
    });
}
