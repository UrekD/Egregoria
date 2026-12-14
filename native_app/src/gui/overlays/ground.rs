use std::cell::RefCell;
#[cfg(test)]
use std::collections::BTreeMap;
use std::collections::BTreeSet;
use std::sync::Arc;
use std::task::Poll;

#[cfg(test)]
use crate::rendering::immediate::{ImmediateDraw, OrderKind};
use engine::heightmap::{GroundOverlayDisc, GroundOverlayImage};
use engine::{GfxContext, WaterOverviewAtlas};
use geom::{vec2, LinearColor, Vec2, OBB};
use prototypes::{try_prototype, ServiceID, ServiceKind, ServicePrototype};
use simulation::info_views::{WorkKind, WorkMeter};
use simulation::map::{Building, Map, ProjectFilter, ProjectKind, RoadID, SpatialPickCursor};
use simulation::map_dynamic::{
    active_business, BuildingInfos, CoverageGrid, ElectricityFlow, EnvGrid, UtilityNetworkReadout,
    POLLUTION_RADIUS,
};
use simulation::souls::happiness::Happiness;
use simulation::Simulation;

use super::cache::GEOMETRY_EDITS;
use super::{current_overlay, fields, legend, placement_overlay, OverlayMode};
use crate::gui::{PlacementPreview, Tool};
use crate::rendering::MapRenderer;
use crate::uiworld::UiWorld;

pub(super) const PITCH: f32 = EnvGrid::CELL_SIZE;
pub(super) const SCORE_RADIUS: f32 = 128.0;

#[derive(Default)]
struct GroundCache {
    world: Option<(u64, u64)>,
    scalar_job: Option<ScalarJob>,
    scalar_image: Option<(ScalarKey, Arc<Atlas>, u64)>,
    scalar_uploaded: Option<u64>,
    /// The shown image read geometry that has since changed under it.
    scalar_stale: bool,
    watch: Option<super::cache::DirtyWatch>,
    placement_samples: super::cache::UtilitySamples,
    preview: Option<PreviewJob>,
    mode: OverlayMode,
    revision: u64,
    empty: bool,
    placement_network: Option<UtilityNetworkReadout>,
    regional: Option<fields::RegionalRaster>,
    regional_key: Option<fields::RasterKey>,
    regional_image: Option<(FieldKey, Arc<Atlas>, u64)>,
    regional_loading: bool,
}

#[derive(PartialEq)]
struct FieldKey {
    topology: u64,
    data: u64,
    focus: Option<simulation::map::ElectricityNetworkID>,
    regional: fields::RasterKey,
}

thread_local! {
    static CACHE: RefCell<GroundCache> = RefCell::new(GroundCache::default());
}

pub(super) fn reset_world_cache() {
    CACHE.with_borrow_mut(|cache| *cache = GroundCache::default());
}

/// An atlas computed against the previous geometry cannot accompany a new map.
pub(crate) fn invalidate_ground_epoch() -> bool {
    CACHE.with_borrow_mut(|cache| {
        cache.scalar_uploaded = None;
        cache.regional = None;
        cache.regional_key = None;
        cache.regional_image = None;
        cache.mode.scale().is_some()
    })
}

#[cfg(test)]
pub(super) fn world_cache_is_clear() -> bool {
    CACHE.with_borrow(|cache| cache.world.is_none() && cache.scalar_job.is_none())
}

pub(super) fn is_empty(mode: OverlayMode) -> bool {
    CACHE.with_borrow(|cache| cache.mode == mode && cache.empty)
}

pub(super) fn regional_loading(mode: OverlayMode) -> bool {
    CACHE.with_borrow(|cache| cache.mode == mode && cache.regional_loading)
}

/// Whether `mode` is drawn from the regional replacements rather than the legacy fields.
pub(super) fn regional_active(mode: OverlayMode) -> bool {
    CACHE.with_borrow(|cache| cache.mode == mode && cache.regional_key.is_some())
}

pub(super) fn placement_network() -> Option<UtilityNetworkReadout> {
    CACHE.with_borrow(|cache| cache.placement_network.clone())
}

#[derive(Default)]
pub(crate) struct GroundPrep {
    water: Option<Arc<WaterOverviewAtlas>>,
    clear: bool,
    scalar: Option<(Arc<Atlas>, u64, bool)>,
    retired: Option<ScalarJob>,
}

impl GroundPrep {
    pub(crate) fn apply(self, renderer: &mut MapRenderer, gfx: &mut GfxContext) {
        renderer.set_water_overview(self.water);
        renderer.set_overlay_preview(gfx, None);
        if self.clear {
            renderer.set_ground_overlay(gfx, None, true);
        }
        if let Some((atlas, revision, first)) = self.scalar {
            if renderer.set_ground_overlay(gfx, Some(atlas.image(revision)), first) {
                CACHE.with_borrow_mut(|cache| cache.scalar_uploaded = Some(revision));
            }
        }
    }
}

pub(crate) fn prepare_ground(
    uiw: &UiWorld,
    sim: &Simulation,
    world_generation: u64,
    meter: &mut WorkMeter,
) -> GroundPrep {
    let mode = current_overlay(*uiw.read::<OverlayMode>(), uiw);
    let map = sim.map();
    let visible = super::view::bounds(&uiw.camera().camera, &map);
    let mut prep = GroundPrep {
        water: (mode == OverlayMode::WaterBodies)
            .then(|| super::water_bodies::prepare_page(&map, world_generation, visible, meter))
            .flatten(),
        ..GroundPrep::default()
    };
    if mode != OverlayMode::Off {
        super::view::prepare(&map, meter);
    }
    let preview = (*uiw.read::<Tool>() == Tool::SpecialBuilding && !crate::session::modal(uiw))
        .then(|| uiw.read::<PlacementPreview>());
    let preview = preview.as_deref();
    let placement_road = preview
        .filter(|_| mode.is_utility())
        .and_then(|preview| preview.ghost.map(|(_, road)| road))
        .filter(|&road| map.get(road).is_some());
    CACHE.with_borrow_mut(|cache| {
        let world = Some((world_generation, map.identity()));
        let new_world = cache.world != world;
        let mode_changed = cache.mode != mode || new_world;
        if new_world {
            *cache = GroundCache {
                world,
                ..GroundCache::default()
            };
        }
        cache.placement_network = placement_road.map(|road| {
            let network = map.electricity.net_id(road);
            let sample =
                network.and_then(
                    |id| match cache.placement_samples.sample(sim, &map, id, meter) {
                        Poll::Ready(sample) => sample,
                        Poll::Pending => None,
                    },
                );
            sample.unwrap_or_else(|| UtilityNetworkReadout {
                network,
                electricity: super::cache::utility_display(sim, OverlayMode::Power, network),
                water: super::cache::utility_display(sim, OverlayMode::Water, network),
                sewage: super::cache::utility_display(sim, OverlayMode::Sewage, network),
                power_totals: network.map(|id| sim.read::<ElectricityFlow>().network_stats(id)),
                utility_totals: None,
            })
        });
        if let Some(disc) = preview.and_then(preview_disc) {
            let revision = map.terrain_view_revision();
            if cache.preview.as_ref().is_none_or(|job| {
                job.disc.center != disc.center
                    || job.disc.radius != disc.radius
                    || job.disc.color.r != disc.color.r
                    || job.revision != revision
            }) {
                cache.preview = Some(PreviewJob::new(disc, revision, &map));
            }
            // The preview re-emits its cached patches every frame, which on a
            // big disc can spend the whole vertex budget and starve the base
            // scan and the marker pass. draw_page keeps half of each kind's
            // remaining credit for those layers (the full-share rebuild belongs
            // to the caching item).
            cache.preview.as_mut().unwrap().draw_page(
                &map,
                &mut uiw.write::<crate::rendering::immediate::ImmediateDraw>(),
                meter,
            );
        } else {
            cache.preview = None;
        }
        if mode_changed {
            prep.clear = true;
            cache.scalar_uploaded = None;
            cache.scalar_image = None;
            prep.retired = cache.scalar_job.take();
        }
        cache.mode = mode;
        if let Some(source) = fields::ground_revision(sim, mode) {
            let focus = cache
                .placement_network
                .as_ref()
                .and_then(|network| network.network);
            cache.prepare_regional(sim, &map, visible, source, focus, meter, &mut prep);
        } else {
            cache.regional_loading = false;
            cache.regional = None;
            cache.regional_key = None;
            cache.regional_image = None;
            if scalar_mode(mode) {
                cache.prepare_scalar(sim, &map, visible, meter, &mut prep);
            }
        }
    });
    prep
}

/// Draw dry, tile-aligned patches, so filtering across a wet texel cannot
/// tint a river or erase a narrow strip of land alongside it.
struct PreviewJob {
    disc: GroundOverlayDisc,
    revision: (u64, u64),
    first: [i32; 2],
    last: [i32; 2],
    next: [i32; 2],
    patches: Vec<(Vec2, f32, f32)>,
    sorted: bool,
    /// Runs emitted so far in an over-cap pass, so a pathological map finishes
    /// across frames without permanent holes.
    emitted: usize,
}

impl PreviewJob {
    const PITCH: f32 = 16.0;

    fn new(disc: GroundOverlayDisc, revision: (u64, u64), map: &Map) -> Self {
        let env = map.environment().bounds();
        let extent = Vec2::splat(disc.radius);
        let lower = (disc.center - extent).max(env.ll) / Self::PITCH;
        let upper = (disc.center + extent).min(env.ur) / Self::PITCH;
        let first = [lower.x.floor() as i32, lower.y.floor() as i32];
        let last = [upper.x.ceil() as i32, upper.y.ceil() as i32];
        Self {
            disc,
            revision,
            first,
            last,
            next: first,
            patches: Vec::new(),
            sorted: false,
            emitted: 0,
        }
    }

    fn draw_page(
        &mut self,
        map: &Map,
        draw: &mut crate::rendering::immediate::ImmediateDraw,
        meter: &mut WorkMeter,
    ) {
        // Keep half of each kind's *remaining* credit for the layers that share
        // the frame budget, so a big preview cannot starve the base scan or the
        // marker pass even after earlier work has drawn the meter down.
        let projection_cap = meter.remaining(WorkKind::Projection) / 2;
        let vertex_cap = meter.remaining(WorkKind::Vertex) / 2;
        // With fewer than four vertices left no patch fits, so scanning would
        // only burn projection credit; return before emission instead of
        // striding over a zero budget.
        if vertex_cap < 4 {
            return;
        }
        let env = map.environment();
        let mut projected = 0u32;
        while self.next[0] < self.last[0] && self.next[1] < self.last[1] {
            // Charge before advancing, so a failed charge leaves the scan put
            // instead of silently dropping patches.
            if projected >= projection_cap || !meter.spend(WorkKind::Projection, 1) {
                break;
            }
            let [x, y] = self.next;
            self.next = if x + 1 < self.last[0] {
                [x + 1, y]
            } else {
                [self.first[0], y + 1]
            };
            projected += 1;
            let center = vec2(x as f32 + 0.5, y as f32 + 0.5) * Self::PITCH;
            let distance = center.distance(self.disc.center);
            if distance <= self.disc.radius && !env.is_water(center) {
                if let Some(height) = env.height(center) {
                    let opacity = if self.disc.radius - distance < Self::PITCH {
                        1.0
                    } else {
                        0.30
                    };
                    self.patches.push((center, height + 0.12, opacity));
                }
            }
        }
        // Completion is by Y only: every row ends by resetting X to the first
        // column, so X never reaches the last column at the end of a scan and
        // an `x >= last_x` test never fires.
        if !self.sorted && self.next[1] >= self.last[1] {
            self.sorted = true;
        }
        // Emit the coverage as merged runs: horizontally adjacent dry tiles of
        // the same opacity whose heights stay within ±0.25 m of the run's first
        // tile collapse into one wide quad, drawn at the run's maximum height.
        // A 900 m flat disc is then a few hundred quads instead of ~10 000 tile
        // quads, so the whole disc draws every frame within the vertex cap — no
        // striding, no holes; a slope splits into short stepped quads that each
        // stay above the ground they cover. Water tiles simply break runs. Runs
        // are ordered nearest-row-first so a pathological map that still exceeds
        // the cap degrades from the centre out, and a cursor retains completed
        // runs across frames.
        let mut runs: Vec<(Vec2, f32, f32, f32)> = Vec::new();
        let total = self.patches.len();
        let mut index = 0usize;
        while index < total {
            let (start, start_height, start_opacity) = self.patches[index];
            let mut end_center = start;
            // The run's draw height climbs with its tiles: a quad drawn at
            // the run's maximum stays above every tile it spans.
            let mut run_height = start_height;
            let mut end = index + 1;
            while end < total {
                let (next_center, next_height, next_opacity) = self.patches[end];
                // A run may only extend while the next tile stays within
                // ±0.25 m of the run's first tile and the opacity matches;
                // a steeper step starts a new run, so a slope draws as short
                // stepped quads instead of one slab buried under the climb.
                if next_opacity == start_opacity
                    && (next_height - start_height).abs() <= 0.25
                    && (next_center - end_center - vec2(Self::PITCH, 0.0)).mag() < 0.5
                {
                    end_center = next_center;
                    run_height = run_height.max(next_height);
                    end += 1;
                } else {
                    break;
                }
            }
            let width = (end_center - start).mag() + Self::PITCH;
            runs.push(((start + end_center) * 0.5, width, run_height, start_opacity));
            index = end;
        }
        let disc_center = self.disc.center;
        runs.sort_by(|a, b| {
            a.0
                .distance(disc_center)
                .total_cmp(&b.0.distance(disc_center))
        });
        // A completed pass that fits restarts from the nearest run so the whole
        // disc redraws every frame; only an over-cap pass keeps a cursor.
        let budget_runs = (vertex_cap / 4) as usize;
        let capping = self.sorted && runs.len() > budget_runs;
        let mut emitted = if capping {
            self.emitted % runs.len().max(1)
        } else {
            0
        };
        if emitted >= runs.len() {
            emitted = 0;
        }
        let mut vertices = 0u32;
        while emitted < runs.len() {
            // Charge before emitting, so a failed charge skips the run rather
            // than drawing work the meter already refused.
            if vertices + 4 > vertex_cap || !meter.spend(WorkKind::Vertex, 4) {
                break;
            }
            vertices += 4;
            let (center, width, height, opacity) = runs[emitted];
            let mut color = self.disc.color;
            color.a *= opacity;
            draw.obb(OBB::new(center, Vec2::X, width, Self::PITCH), height)
                .color(color);
            emitted += 1;
        }
        self.emitted = if capping { emitted } else { 0 };
    }
}

#[derive(PartialEq)]
struct ScalarKey {
    mode: OverlayMode,
    data: u64,
    clip: [i32; 4],
}

impl ScalarKey {
    /// The clip with the distance a source outside it can still paint inside it.
    fn reach(&self) -> geom::AABB {
        let [left, bottom, right, top] = self.clip;
        geom::AABB::new_ll_ur(
            vec2(left as f32, bottom as f32) * 256.0,
            vec2(right as f32, top as f32) * 256.0,
        )
        .expand(self.mode.reach())
    }
}

impl OverlayMode {
    fn reach(self) -> f32 {
        match self {
            Self::Pollution => 0.0,
            mode if mode.is_utility() => 96.0,
            Self::Coverage(kind) => ServicePrototype::iter()
                .filter(|proto| proto.service_kind == kind)
                .map(|proto| proto.radius_m)
                .fold(0.0, f32::max),
            _ => SCORE_RADIUS,
        }
    }
}

impl GroundCache {
    /// The regional replacement for the legacy fields: one paged raster per
    /// visible region and source revision, shown until its successor is whole.
    #[allow(clippy::too_many_arguments)]
    fn prepare_regional(
        &mut self,
        sim: &Simulation,
        map: &Map,
        visible: Option<geom::AABB>,
        source: simulation::info_views::fields::RegionalRevision,
        focus: Option<simulation::map::ElectricityNetworkID>,
        meter: &mut WorkMeter,
        prep: &mut GroundPrep,
    ) {
        let Some(bounds) = visible.filter(|visible| visible.area() > 0.0) else {
            prep.clear = true;
            self.scalar_uploaded = None;
            self.regional = None;
            self.regional_image = None;
            return;
        };
        let region = fields::RasterKey::new(self.mode, source, bounds, map, focus);
        let key = FieldKey {
            topology: source.graph,
            data: source.data,
            focus,
            regional: region,
        };
        if self.regional_key != Some(region) {
            prep.clear = true;
            self.scalar_uploaded = None;
            self.regional = None;
            self.regional_key = Some(region);
            self.regional_image = None;
        }
        if self
            .regional_image
            .as_ref()
            .is_none_or(|(shown, _, _)| *shown != key)
        {
            self.regional_loading = true;
            if self.regional.is_none() {
                self.regional = fields::RegionalRaster::start(region, meter);
            }
            if self
                .regional
                .as_mut()
                .is_some_and(|job| job.advance(sim, map, meter))
            {
                let (atlas, pending) = self.regional.take().unwrap().finish();
                self.regional_loading = pending;
                self.revision = self.revision.wrapping_add(1);
                self.empty = atlas.rgba.chunks_exact(4).all(|pixel| pixel[3] == 0);
                self.regional_image = Some((key, Arc::new(atlas), self.revision));
            }
        }
        if let Some((_, atlas, revision)) = &self.regional_image {
            if atlas.len() == 0 {
                prep.clear = true;
            } else if self.scalar_uploaded != Some(*revision)
                && meter.spend(WorkKind::Upload, 1)
                && meter.spend(WorkKind::CopiedByte, atlas.rgba.len() as u32)
            {
                prep.scalar = Some((atlas.clone(), *revision, self.scalar_uploaded.is_none()));
            }
        }
    }

    fn prepare_scalar(
        &mut self,
        sim: &Simulation,
        map: &Map,
        visible: Option<geom::AABB>,
        meter: &mut WorkMeter,
        prep: &mut GroundPrep,
    ) {
        let Some(visible) = visible.filter(|visible| visible.area() > 0.0) else {
            prep.clear = true;
            self.scalar_uploaded = None;
            return;
        };
        let key = scalar_key(sim, map, self.mode, visible);
        // Only edits inside what the page reads restart it, and the shown
        // image stays up until its replacement is complete.
        let dirty = self
            .watch
            .get_or_insert_with(|| super::cache::DirtyWatch::new(map))
            .drain(map);
        if self
            .scalar_image
            .as_ref()
            .is_some_and(|(shown, _, _)| dirty.touches(shown.reach(), GEOMETRY_EDITS))
        {
            self.scalar_stale = true;
        }
        if let Some(job) = self.scalar_job.as_mut() {
            // An edit under a running job cannot starve it: it finishes, is
            // shown, and the next job starts from the edited map.
            job.dirtied |= dirty.touches(job.key.reach(), GEOMETRY_EDITS);
        }
        let needs_update = self.scalar_stale
            || self
                .scalar_image
                .as_ref()
                .is_none_or(|(shown, _, _)| *shown != key);
        if needs_update {
            // A data-only change lets the running job finish: the next job then
            // starts from the newer rows, and the page can never be starved.
            if self
                .scalar_job
                .as_ref()
                .is_none_or(|job| job.key.mode != key.mode || job.key.clip != key.clip)
            {
                if prep.retired.is_none() {
                    prep.retired = self.scalar_job.take();
                }
                self.scalar_job = Some(ScalarJob::new(key));
            }
            if self.scalar_job.as_mut().unwrap().resume(sim, map, meter) {
                let job = self.scalar_job.take().unwrap();
                self.revision = self.revision.wrapping_add(1);
                self.empty = !job.has_color;
                self.scalar_stale = job.dirtied;
                let ScalarJob { key, atlas, .. } = job;
                self.scalar_image = Some((key, Arc::new(atlas), self.revision));
            }
        }
        if let Some((_, atlas, revision)) = &self.scalar_image {
            if self.scalar_uploaded != Some(*revision)
                && meter.spend(WorkKind::Upload, 1)
                && meter.spend(WorkKind::CopiedByte, atlas.rgba.len() as u32)
            {
                prep.scalar = Some((atlas.clone(), *revision, self.scalar_uploaded.is_none()));
            }
        }
    }
}

pub(super) fn scalar_pending(mode: OverlayMode) -> bool {
    scalar_mode(mode)
        && CACHE.with_borrow(|cache| {
            // A replacement job under a shown image is not a loading state.
            cache.mode != mode || cache.scalar_uploaded.is_none()
        })
}

struct ScalarJob {
    key: ScalarKey,
    atlas: Atlas,
    candidates: Option<SpatialPickCursor>,
    seen: BTreeSet<ProjectKind>,
    road: Option<RoadPaint>,
    dirtied: bool,
    samples: super::cache::UtilitySamples,
    /// A road whose utility sample is still being proven.
    waiting: Option<RoadID>,
    painted: common::FastMap<usize, [u8; 4]>,
    contribution: Option<Contribution>,
    values: common::FastMap<usize, [f32; 2]>,
    pixel: usize,
    has_color: bool,
}

struct RoadPaint {
    id: RoadID,
    segment: usize,
    color: [f32; 4],
}

struct Contribution {
    segment: [Vec2; 2],
    color: Option<[f32; 4]>,
    inverse_length_squared: f32,
    radius: f32,
    score: f32,
    first: [i32; 2],
    last: [i32; 2],
    next: [i32; 2],
}

impl Contribution {
    fn new(
        layout: &AtlasLayout,
        segment: [Vec2; 2],
        radius: f32,
        score: f32,
        color: Option<[f32; 4]>,
    ) -> Self {
        let [start, end] = segment;
        let grid = |p: Vec2| (p - layout.origin) / layout.pitch - Vec2::splat(0.5);
        let margin = Vec2::splat(radius);
        let min = grid(start.min(end) - margin);
        let max = grid(start.max(end) + margin);
        let first = [(min.x.ceil() as i32).max(0), (min.y.ceil() as i32).max(0)];
        let last = [
            (max.x.floor() as i32).min(layout.size[0] as i32 - 1),
            (max.y.floor() as i32).min(layout.size[1] as i32 - 1),
        ];
        Self {
            segment,
            color,
            inverse_length_squared: start.distance2(end).max(f32::EPSILON).recip(),
            radius,
            score,
            first,
            last,
            next: first,
        }
    }

    fn next_pixel(&mut self, layout: &AtlasLayout) -> Option<(usize, f32)> {
        let [x, y] = self.next;
        if x > self.last[0] || y > self.last[1] {
            return None;
        }
        self.next = if x < self.last[0] {
            [x + 1, y]
        } else {
            [self.first[0], y + 1]
        };
        let index = y as usize * layout.size[0] as usize + x as usize;
        let point = layout.center(x, y);
        let [start, end] = self.segment;
        let delta = end - start;
        let along = ((point - start).dot(delta) * self.inverse_length_squared).clamp(0.0, 1.0);
        let distance = point.distance(start + delta * along);
        let width = if self.color.is_some() {
            layout.pitch
        } else {
            self.radius
        };
        let weight = ((self.radius - distance) / width).clamp(0.0, 1.0);
        Some((index, weight.max(0.0)))
    }
}

fn scalar_mode(mode: OverlayMode) -> bool {
    matches!(
        mode,
        OverlayMode::LandValue
            | OverlayMode::Happiness
            | OverlayMode::Pollution
            | OverlayMode::Coverage(_)
            | OverlayMode::Power
            | OverlayMode::Water
            | OverlayMode::Sewage
    )
}

fn scalar_key(sim: &Simulation, map: &Map, mode: OverlayMode, visible: geom::AABB) -> ScalarKey {
    let aligned = |v: f32| v / 256.0;
    let clip = [
        aligned(visible.ll.x).floor() as i32,
        aligned(visible.ll.y).floor() as i32,
        aligned(visible.ur.x).ceil() as i32,
        aligned(visible.ur.y).ceil() as i32,
    ];
    let data = match mode {
        OverlayMode::Coverage(kind) => sim.read::<CoverageGrid>().revision(kind),
        OverlayMode::Water | OverlayMode::Sewage => {
            simulation::map_dynamic::city_field_tick(sim).saturating_sub(1)
                / simulation::economy::balance::DEMAND_INTERVAL_TICKS
        }
        _ => mode.data_version(sim, map),
    };
    ScalarKey { mode, data, clip }
}

impl ScalarJob {
    fn new(key: ScalarKey) -> Self {
        let [left, bottom, right, top] = key.clip;
        let origin = vec2(left as f32, bottom as f32) * 256.0;
        let extent = vec2((right - left) as f32, (top - bottom) as f32) * 256.0;
        let pitch = (extent.x.max(extent.y) / (512.0 * PITCH)).ceil().max(1.0) * PITCH;
        let layout = AtlasLayout {
            origin,
            extent,
            pitch,
            size: [
                (extent.x / pitch).ceil() as u32,
                (extent.y / pitch).ceil() as u32,
            ],
        };
        let pad = key.mode.reach();
        let candidates = if key.mode == OverlayMode::Pollution {
            None
        } else {
            SpatialPickCursor::new(geom::AABB::new_ll_ur(origin, origin + extent).expand(pad))
        };
        let rgba = Vec::with_capacity(layout.len() * 4);
        Self {
            key,
            atlas: Atlas { layout, rgba },
            candidates,
            seen: BTreeSet::new(),
            road: None,
            dirtied: false,
            samples: Default::default(),
            waiting: None,
            painted: common::FastMap::default(),
            contribution: None,
            values: common::FastMap::default(),
            pixel: 0,
            has_color: false,
        }
    }

    fn resume(&mut self, sim: &Simulation, map: &Map, meter: &mut WorkMeter) -> bool {
        let env = sim.read::<EnvGrid>();
        let happiness = sim.read::<Happiness>();
        let coverage = sim.read::<CoverageGrid>();
        let mode = self.key.mode;
        let reached = matches!(mode, OverlayMode::Coverage(_));
        let layout = &self.atlas.layout;
        while let Some(cursor) = &mut self.candidates {
            if let Some(contribution) = &mut self.contribution {
                while meter.spend(WorkKind::Projection, 1) {
                    let Some((index, weight)) = contribution.next_pixel(layout) else {
                        self.contribution = None;
                        break;
                    };
                    if weight == 0.0 {
                        continue;
                    }
                    if let Some(color) = contribution.color {
                        let pixel = self.painted.entry(index).or_default();
                        let opacity = weight * contribution.score;
                        if alpha_byte(color[3] * opacity) > pixel[3] {
                            encode(pixel, color, opacity);
                        }
                        continue;
                    }
                    let value = self.values.entry(index).or_default();
                    if reached {
                        value[0] = value[0].max(weight);
                    } else {
                        let weight = weight * weight;
                        value[0] += weight * contribution.score;
                        value[1] += weight;
                    }
                }
                if self.contribution.is_some() {
                    return false;
                }
            }
            if let Some(active) = &mut self.road {
                let road = &map.roads()[active.id];
                let points = road.interfaced_points().as_slice();
                if let Some(seg) = points.get(active.segment..active.segment + 2) {
                    if !meter.spend(WorkKind::Projection, 1) {
                        return false;
                    }
                    active.segment += 1;
                    self.contribution = Some(Contribution::new(
                        layout,
                        [seg[0].xy(), seg[1].xy()],
                        road.width * 0.5 + 36.0,
                        0.75,
                        Some(active.color),
                    ));
                    continue;
                }
                self.road = None;
            }
            if let Some(id) = self.waiting {
                let network = map.electricity.net_id(id);
                let state = if mode == OverlayMode::Power {
                    super::cache::utility_display(sim, mode, network)
                } else {
                    let sample = match network {
                        Some(network) => match self.samples.sample(sim, map, network, meter) {
                            Poll::Ready(sample) => sample,
                            // Still proving: resume here with the next grant.
                            Poll::Pending => return false,
                        },
                        None => None,
                    };
                    sample.map_or_else(
                        || super::cache::utility_display(sim, mode, network),
                        |sample| mode.utility_state(&sample),
                    )
                };
                self.waiting = None;
                self.road = Some(RoadPaint {
                    id,
                    segment: 0,
                    color: legend::utility_color(state),
                });
                continue;
            }
            let filter = if mode.is_utility() {
                ProjectFilter::ROAD
            } else {
                ProjectFilter::BUILDING
            };
            match cursor.next(map.spatial_map(), filter, meter) {
                Poll::Pending => return false,
                Poll::Ready(None) => self.candidates = None,
                Poll::Ready(Some(kind @ ProjectKind::Road(id))) if self.seen.insert(kind) => {
                    self.waiting = Some(id);
                }
                Poll::Ready(Some(kind @ ProjectKind::Building(id))) if self.seen.insert(kind) => {
                    let building = &map.buildings()[id];
                    let sample = match mode {
                        OverlayMode::LandValue => env
                            .land_value_sample(id)
                            .map(|score| (f32::from(score), SCORE_RADIUS)),
                        OverlayMode::Happiness => happiness
                            .by_building
                            .get(&id)
                            .map(|&score| (f32::from(score), SCORE_RADIUS)),
                        OverlayMode::Coverage(kind) => service_capacity(sim, map, building, kind)
                            .filter(|active| *active)
                            .and_then(|_| coverage.served_distance(id, kind))
                            .map(|distance| (1.0, distance)),
                        _ => None,
                    };
                    if let Some((score, radius)) = sample.filter(|(_, radius)| *radius > 0.0) {
                        self.contribution = Some(Contribution::new(
                            layout,
                            [building.obb.center(); 2],
                            radius,
                            score,
                            None,
                        ));
                    }
                }
                Poll::Ready(Some(_)) => {}
            }
        }

        let scale = mode.scale().unwrap();
        while self.pixel < layout.len() {
            let mask_tiles = if reached
                && self.values.contains_key(&self.pixel)
                && map.environment().has_water_configuration()
            {
                let side = (layout.pitch * 2.0 / 16.0).ceil() as u32 + 2;
                side * side
            } else {
                0
            };
            if !meter.spend(WorkKind::Projection, 1 + mask_tiles)
                || !meter.spend(WorkKind::CopiedByte, 4)
            {
                return false;
            }
            let point = layout.center(
                (self.pixel % layout.size[0] as usize) as i32,
                (self.pixel / layout.size[0] as usize) as i32,
            );
            let mut pixel = self.painted.remove(&self.pixel).unwrap_or_default();
            if mode == OverlayMode::Pollution {
                let pollution = env.pollution_at(point);
                encode(
                    &mut pixel,
                    scale.color(pollution),
                    (pollution / 18.0).sqrt().min(1.0),
                );
            } else if let Some([sum, weight]) = self.values.remove(&self.pixel) {
                if reached {
                    // Mask the linear sampler's footprint, including a one-texel
                    // margin around wet cells.
                    let corner = Vec2::splat(layout.pitch);
                    let mask = geom::AABB::new_ll_ur(point - corner, point + corner);
                    if !map
                        .environment()
                        .intersects_water(&geom::Polygon::centered_rect(
                            mask.center(),
                            mask.w(),
                            mask.h(),
                        ))
                    {
                        encode_reach(&mut pixel, sum);
                    }
                } else if weight > 0.0 {
                    encode(&mut pixel, scale.color(sum / weight), weight.min(1.0));
                }
            }
            self.has_color |= pixel[3] != 0;
            self.atlas.rgba.extend_from_slice(&pixel);
            self.pixel += 1;
        }
        true
    }
}

pub(super) fn service_capacity(
    sim: &Simulation,
    map: &Map,
    building: &Building,
    kind: ServiceKind,
) -> Option<bool> {
    let service = try_prototype(ServiceID::from(building.kind.as_goods_company()?))
        .filter(|service| service.service_kind == kind)?;
    let power = sim.read::<ElectricityFlow>();
    let infos = sim.read::<BuildingInfos>();
    let active = building.connected_road.is_some()
        && !map
            .electricity
            .net_id(building.id)
            .is_some_and(|net| power.blackout(net))
        && active_business(building, &infos, sim.world()).is_some_and(|business| {
            sim.get(business.company).is_some_and(|company| {
                if building.development().is_some() {
                    business.rates().staffed_fraction > 0.0
                } else {
                    company.raw_productivity(service, building.zone.as_ref()) > 0.0
                }
            })
        });
    Some(active)
}

pub(super) fn preview_disc(preview: &PlacementPreview) -> Option<GroundOverlayDisc> {
    let company = preview.company?;
    let (obb, _) = preview.ghost?;
    let (radius, color) = match placement_overlay(company)? {
        OverlayMode::Coverage(_) => {
            let [r, g, b, a] = legend::MAX_REACH_COLOR;
            (
                try_prototype(ServiceID::from(company))?.radius_m,
                LinearColor::new(r, g, b, a),
            )
        }
        OverlayMode::Pollution => (POLLUTION_RADIUS, LinearColor::new(0.95, 0.28, 0.08, 0.5)),
        _ => return None,
    };
    Some(GroundOverlayDisc {
        center: obb.center(),
        radius,
        color,
    })
}

pub(super) struct Atlas {
    pub(super) layout: AtlasLayout,
    pub(super) rgba: Vec<u8>,
}

pub(super) struct AtlasLayout {
    pub(super) origin: Vec2,
    pub(super) extent: Vec2,
    pub(super) size: [u32; 2],
    pub(super) pitch: f32,
}

impl AtlasLayout {
    pub(super) fn len(&self) -> usize {
        self.size[0] as usize * self.size[1] as usize
    }

    pub(super) fn center(&self, x: i32, y: i32) -> Vec2 {
        self.origin + vec2(x as f32 + 0.5, y as f32 + 0.5) * self.pitch
    }

    #[cfg(test)]
    fn visit(&self, min: Vec2, max: Vec2, mut sample: impl FnMut(usize, Vec2)) {
        let to_texel = |pos: Vec2| (pos - self.origin) / self.pitch - Vec2::splat(0.5);
        let min = to_texel(min);
        let max = to_texel(max);
        let x0 = (min.x.ceil() as i32).max(0);
        let y0 = (min.y.ceil() as i32).max(0);
        let x1 = (max.x.floor() as i32).min(self.size[0] as i32 - 1);
        let y1 = (max.y.floor() as i32).min(self.size[1] as i32 - 1);
        for y in y0..=y1 {
            for x in x0..=x1 {
                let index = y as usize * self.size[0] as usize + x as usize;
                sample(index, self.center(x, y));
            }
        }
    }
}

impl Atlas {
    #[cfg(test)]
    fn new(origin: Vec2, extent: Vec2) -> Self {
        let size = [
            (extent.x / PITCH).ceil() as u32,
            (extent.y / PITCH).ceil() as u32,
        ];
        let layout = AtlasLayout {
            origin,
            extent,
            pitch: PITCH,
            size,
        };
        let rgba = vec![0; layout.len() * 4];
        Self { layout, rgba }
    }

    fn len(&self) -> usize {
        self.layout.len()
    }

    fn image(&self, revision: u64) -> GroundOverlayImage<'_> {
        GroundOverlayImage {
            origin: self.layout.origin,
            extent: self.layout.extent,
            size: self.layout.size,
            rgba: &self.rgba,
            revision,
        }
    }

    #[cfg(test)]
    fn paint_roads(
        &mut self,
        sim: &Simulation,
        map: &Map,
        mode: OverlayMode,
        focus: Option<simulation::map::ElectricityNetworkID>,
    ) {
        let mut utilities = simulation::map_dynamic::SiteUtilityReader::for_display(sim);
        let mut colors = BTreeMap::new();
        for (id, road) in map.roads() {
            let network = map.electricity.net_id(id);
            let color = *colors.entry(network).or_insert_with(|| {
                let readout = utilities.network_readout(network);
                legend::utility_color(mode.utility_state(&readout))
            });
            let focused = focus.is_some() && focus == network;
            // Extend onto the shoulders so the tint is visible beside the road mesh.
            let radius = road.width * 0.5 + if focused { 52.0 } else { 36.0 };
            let opacity = match focus {
                Some(_) if focused => 1.0,
                Some(_) => 0.34,
                None => 0.75,
            };
            for segment in road.points().as_slice().windows(2) {
                let [start, end] = [segment[0].xy(), segment[1].xy()];
                let span = end - start;
                let length_squared = span.mag2().max(f32::EPSILON);
                let margin = Vec2::splat(radius);
                self.layout.visit(
                    start.min(end) - margin,
                    start.max(end) + margin,
                    |i, pos| {
                        let along = ((pos - start).dot(span) / length_squared).clamp(0.0, 1.0);
                        let distance = pos.distance(start + along * span);
                        let fade = ((radius - distance) / PITCH).clamp(0.0, 1.0);
                        let pixel = &mut self.rgba[i * 4..i * 4 + 4];
                        if alpha_byte(color[3] * opacity * fade) > pixel[3] {
                            encode(pixel, color, opacity * fade);
                        }
                    },
                );
            }
        }
    }
}

pub(super) fn alpha_byte(alpha: f32) -> u8 {
    (255.0 * alpha.clamp(0.0, 1.0)).round() as u8
}

pub(super) fn encode(out: &mut [u8], [r, g, b, opacity]: [f32; 4], weight: f32) {
    let alpha = (opacity * weight).clamp(0.0, 1.0);
    out.copy_from_slice(&[
        alpha_byte(r * alpha),
        alpha_byte(g * alpha),
        alpha_byte(b * alpha),
        alpha_byte(alpha),
    ]);
}

fn encode_reach(pixel: &mut [u8], reach: f32) {
    encode(pixel, legend::REACH_COLOR, reach);
}

#[cfg(test)]
fn radial_field(
    layout: &AtlasLayout,
    sources: &[simulation::map_dynamic::ServiceReachSource],
) -> Vec<f32> {
    let mut field = vec![0.0_f32; layout.len()];
    for source in sources {
        if source.effective_capacity <= 0.0 || source.served_distance_m <= 0.0 {
            continue;
        }
        let (center, radius) = (source.center, source.served_distance_m);
        let margin = Vec2::splat(radius);
        layout.visit(center - margin, center + margin, |i, pos| {
            field[i] = field[i].max(1.0 - pos.distance(center) / radius);
        });
    }
    field
}

#[cfg(test)]
fn pollution_field(layout: &AtlasLayout, grid: &EnvGrid) -> Vec<f32> {
    let mut field = vec![0.0; layout.len()];
    let first_cell = layout.origin / PITCH;
    for (&(x, y), cell) in &grid.cells {
        let x = x - first_cell.x as i32;
        let y = y - first_cell.y as i32;
        if (0..layout.size[0] as i32).contains(&x) && (0..layout.size[1] as i32).contains(&y) {
            field[y as usize * layout.size[0] as usize + x as usize] = cell.pollution;
        }
    }
    field
}

#[cfg(test)]
fn land_value_samples<'a>(
    map: &'a Map,
    env: &'a EnvGrid,
) -> impl Iterator<Item = (Vec2, f32)> + 'a {
    map.buildings().values().filter_map(move |building| {
        let score = env.land_value_sample(building.id)?;
        Some((building.obb.center(), f32::from(score)))
    })
}

#[cfg(test)]
fn score_field(layout: &AtlasLayout, scores: impl Iterator<Item = (Vec2, f32)>) -> Vec<[f32; 2]> {
    let mut field = vec![[0.0; 2]; layout.len()];
    for (center, score) in scores {
        let margin = Vec2::splat(SCORE_RADIUS);
        layout.visit(center - margin, center + margin, |i, pos| {
            let weight = (1.0 - pos.distance(center) / SCORE_RADIUS).max(0.0).powi(2);
            field[i][0] += weight * score;
            field[i][1] += weight;
        });
    }
    field
}
#[cfg(test)]
mod tests {
    use geom::{vec2, Vec2};
    use simulation::economy::balance::DEMAND_INTERVAL_TICKS;
    use simulation::map_dynamic::{EnvCell, EnvGrid, ServiceReachSource};

    use super::*;

    #[test]
    fn p12_native_pipe_sample_turns_pending_on_a_water_edit() {
        use prototypes::{GameTime, Tick};
        use scenarios::{builders::grid_city, ScenarioCtx};
        use simulation::map_dynamic::utility_flow_update;
        use simulation::SimulationOptions;

        let mut fixture = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            ..SimulationOptions::LEGACY
        });
        let road = grid_city(&mut fixture, vec2(580.0, 720.0), 2, 1, 200.0).roads[0];
        let network = fixture.sim.map().electricity.net_id(road).unwrap();
        let sample = |sim: &Simulation| {
            // Each ask is a new page, as when the overlay is first opened.
            let mut samples = super::super::cache::UtilitySamples::default();
            match samples.sample(
                sim,
                &sim.map(),
                network,
                &mut super::super::cache::reference_frame_meter(),
            ) {
                Poll::Ready(sample) => sample,
                Poll::Pending => panic!("a two-road network proves in one frame"),
            }
        };
        assert!(sample(&fixture.sim).is_none());
        *fixture.sim.write::<GameTime>() = GameTime::new(Tick(DEMAND_INTERVAL_TICKS + 1));
        utility_flow_update(&mut fixture.sim);
        assert!(sample(&fixture.sim).is_some());

        fixture
            .sim
            .fill_lake(
                &geom::Polygon::centered_rect(vec2(1760.0, 1760.0), 128.0, 128.0),
                -10,
                4.0,
            )
            .unwrap();
        assert!(sample(&fixture.sim).is_none());
        *fixture.sim.write::<GameTime>() = GameTime::new(Tick(2 * DEMAND_INTERVAL_TICKS + 1));
        utility_flow_update(&mut fixture.sim);
        assert!(sample(&fixture.sim).is_some());
    }

    #[test]
    fn p12_f1_scalar_overlay_completes_while_the_city_grows_elsewhere() {
        use scenarios::ScenarioCtx;
        use simulation::SimulationOptions;

        use super::super::cache::fixtures::{view_ui, FarGrowth};

        // Must pass alone (nextest): set the cwd and init the registries.
        crate::init::ensure_test_env();
        let mut ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            ..SimulationOptions::LEGACY
        });
        let mut growth = FarGrowth::new(&mut ctx);
        let mode = OverlayMode::LandValue;
        let ui = view_ui(vec2(700.0, 700.0), 250.0, mode);
        reset_world_cache();
        let mut grown = 0;
        let mut ready = None;
        for frame in 0..400 {
            if grown < 30 {
                grown += usize::from(growth.grow(&mut ctx));
            }
            let prep = prepare_ground(
                &ui,
                &ctx.sim,
                1,
                &mut super::super::cache::reference_frame_meter(),
            );
            if prep.scalar.is_some() {
                ready = Some((frame, grown));
                break;
            }
        }
        let (frame, grown) = ready.expect("the page never reached Ready");
        assert!(
            (4..30).contains(&grown),
            "{grown} buildings were added during {frame} frames: the page waited for growth to stop"
        );
    }

    #[test]
    fn p12_f1_scalar_overlay_keeps_its_image_until_the_replacement_is_whole() {
        use scenarios::builders::{grid_city, place_company};
        use scenarios::ScenarioCtx;
        use simulation::SimulationOptions;

        use super::super::cache::fixtures::view_ui;

        // Must pass alone (nextest): set the cwd and init the registries.
        crate::init::ensure_test_env();
        let mut ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            ..SimulationOptions::LEGACY
        });
        grid_city(&mut ctx, vec2(700.0, 700.0), 2, 2, 200.0);
        let mode = OverlayMode::LandValue;
        let ui = view_ui(vec2(800.0, 800.0), 300.0, mode);
        reset_world_cache();
        let mut frame = |ctx: &ScenarioCtx| {
            prepare_ground(
                &ui,
                &ctx.sim,
                1,
                &mut super::super::cache::reference_frame_meter(),
            )
        };
        let first = (0..400)
            .find_map(|_| frame(&ctx).scalar.map(|(_, revision, _)| revision))
            .expect("the first image never completed");
        CACHE.with_borrow_mut(|cache| cache.scalar_uploaded = Some(first));
        place_company(&mut ctx, "bakery", vec2(760.0, 700.0)).unwrap();
        let mut replaced = None;
        for _ in 0..400 {
            let prep = frame(&ctx);
            assert!(!prep.clear, "the shown image was wiped by an edit under it");
            if let Some((_, revision, _)) = prep.scalar {
                replaced = Some(revision);
                break;
            }
        }
        assert_ne!(replaced.expect("the replacement never completed"), first);
    }

    #[test]
    fn p12_native_wet_preview_keeps_dry_shore_patches() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let mut sim = Simulation::new_authored_flat(2, 41).unwrap();
        sim.fill_lake(
            &geom::Polygon::centered_rect(vec2(416.0, 256.0), 128.0, 128.0),
            -10,
            4.0,
        )
        .unwrap();
        let map = sim.map();
        let disc = GroundOverlayDisc {
            center: vec2(352.0, 256.0),
            radius: 64.0,
            color: LinearColor::new(1.0, 1.0, 1.0, 1.0),
        };
        let mut preview = PreviewJob::new(disc, map.terrain_view_revision(), &map);
        preview.draw_page(
            &map,
            &mut crate::rendering::immediate::ImmediateDraw::default(),
            &mut super::super::cache::reference_frame_meter(),
        );
        assert!(preview.patches.iter().any(|(point, _, _)| point.x >= 336.0));
        assert!(preview
            .patches
            .iter()
            .all(|(point, _, _)| !map.environment().is_water(*point)));
    }

    #[test]
    fn u3_radial_falloff_overlap_and_inactive_source() {
        let atlas = Atlas::new(Vec2::ZERO, Vec2::splat(160.0));
        let left = ServiceReachSource {
            building: Default::default(),
            center: vec2(16.0, 16.0),
            served_distance_m: 128.0,
            effective_capacity: 1.0,
        };
        let right = ServiceReachSource {
            center: vec2(112.0, 16.0),
            ..left
        };
        let inactive = ServiceReachSource {
            center: vec2(144.0, 144.0),
            effective_capacity: 0.0,
            ..left
        };
        assert!(radial_field(&atlas.layout, &[])
            .iter()
            .all(|&value| value == 0.0));
        assert!(radial_field(&atlas.layout, &[inactive])
            .iter()
            .all(|&value| value == 0.0));
        let field = radial_field(&atlas.layout, &[left, right, inactive]);
        assert_eq!(&field[..5], &[1.0, 0.75, 0.75, 1.0, 0.75]);
        assert_eq!(field[5], 0.75);
        assert_eq!(field[24], 0.0);
    }

    #[test]
    fn u3_coverage_field_has_linear_alpha() {
        let mut pixel = [0; 4];
        encode_reach(&mut pixel, 0.5);
        assert_eq!(pixel[3], alpha_byte(0.5 * legend::REACH_COLOR[3]));
    }

    #[test]
    fn u3_land_value_uses_measured_zero_and_skips_a_new_building() {
        use geom::OBB;
        use prototypes::{BuildingGen, GameTime, Tick};
        use scenarios::ScenarioCtx;
        use simulation::map::BuildingKind;
        use simulation::map_dynamic::env_update;
        use simulation::SimulationOptions;

        let mut fixture = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            ..SimulationOptions::LEGACY
        });
        let build = |sim: &Simulation, center| {
            sim.write::<Map>()
                .build_special_building(
                    &OBB::new(center, Vec2::X, 20.0, 20.0),
                    BuildingKind::House,
                    BuildingGen::House,
                    None,
                    None,
                )
                .unwrap();
        };
        let measured = vec2(720.0, 720.0);
        build(&fixture.sim, measured);
        fixture
            .sim
            .write::<EnvGrid>()
            .cells
            .insert((22, 22), EnvCell { pollution: 200.0 });
        *fixture.sim.write::<GameTime>() = GameTime::new(Tick(DEMAND_INTERVAL_TICKS + 2));
        env_update(&mut fixture.sim);
        build(&fixture.sim, vec2(784.0, 720.0));

        let samples: Vec<_> =
            land_value_samples(&fixture.sim.map(), &fixture.sim.read::<EnvGrid>()).collect();
        assert_eq!(samples, [(measured, 0.0)]);
    }

    #[test]
    fn zones2_ground_water_tint_updates_when_a_pump_closes() {
        use prototypes::{GameTime, Tick, TICKS_PER_HOUR, TICKS_PER_REALTIME_SECOND};
        use scenarios::builders::{grid_city, place_company};
        use scenarios::ScenarioCtx;
        use simulation::map::BuildingKind;
        use simulation::map_dynamic::{
            electricity_flow_system, utility_flow_update, utility_network_at_road, UtilityFlow,
            UtilityNetworkState,
        };
        use simulation::souls::{human::spawn_human, lifecycle::despawn_company};
        use simulation::world_command::WorldCommand;
        use simulation::SimulationOptions;

        let mut ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        let road = grid_city(&mut ctx, vec2(580.0, 720.0), 2, 1, 440.0).roads[0];
        let lot = ctx
            .sim
            .map()
            .lots()
            .values()
            .find(|lot| lot.parent == road)
            .unwrap()
            .id;
        ctx.sim.apply_commands([&WorldCommand::MapBuildHouse(lot)]);
        let pump_site = place_company(&mut ctx, "water-pump", vec2(850.0, 685.0)).unwrap();
        place_company(&mut ctx, "solar-panel", vec2(900.0, 815.0)).unwrap();
        let sim = &mut ctx.sim;
        let home = sim
            .map()
            .buildings()
            .values()
            .find(|building| building.kind == BuildingKind::House)
            .unwrap()
            .id;
        let worker = spawn_human(sim, home).unwrap();
        let pump = sim
            .world()
            .companies
            .iter()
            .find(|(_, company)| company.comp.building == pump_site)
            .unwrap()
            .0;
        sim.world_mut_unchecked().companies[pump].workers.0.push(worker);
        *sim.write::<GameTime>() = GameTime::new(Tick(TICKS_PER_HOUR + 1));
        let (world, resources) = sim.unrestricted_world_res().unwrap();
        electricity_flow_system(world, resources);
        utility_flow_update(sim);

        let mode = OverlayMode::Water;
        let tint = |sim: &Simulation, state| {
            let map = sim.map();
            let mut atlas = Atlas::new(vec2(768.0, 704.0), vec2(64.0, 32.0));
            atlas.paint_roads(sim, &map, mode, None);
            let mut expected = [0; 4];
            encode(&mut expected, legend::utility_color(state), 0.75);
            assert_eq!(&atlas.rgba[..4], &expected);
        };
        let stamp = |sim: &Simulation| {
            let map = sim.map();
            (
                map.electricity.net_id(road).unwrap(),
                UtilityFlow::topology_revision(&map),
                map.environment().water_revision(),
            )
        };
        let before = stamp(sim);
        let before_data = mode.data_version(sim, &sim.map());
        assert_eq!(
            utility_network_at_road(sim, road).unwrap().water,
            UtilityNetworkState::Ok
        );
        tint(sim, UtilityNetworkState::Ok);

        despawn_company(sim, pump);
        sim.apply_commands([]);
        assert!(sim.get(pump).is_none());
        assert_eq!(stamp(sim), before);
        // Advance the overlay refresh key while retaining the same hourly sample.
        let tick = sim.get_tick() + TICKS_PER_REALTIME_SECOND / 2;
        *sim.write::<GameTime>() = GameTime::new(Tick(tick));
        assert_ne!(mode.data_version(sim, &sim.map()), before_data);
        assert!(sim.read::<UtilityFlow>().has_water(home));
        assert_eq!(
            utility_network_at_road(sim, road).unwrap().water,
            UtilityNetworkState::Shortage
        );
        tint(sim, UtilityNetworkState::Shortage);
    }

    #[test]
    fn u3_scores_interpolate_only_within_reach_of_samples() {
        let atlas = Atlas::new(Vec2::ZERO, vec2(320.0, 32.0));
        let field = score_field(
            &atlas.layout,
            [(vec2(16.0, 16.0), 20.0), (vec2(80.0, 16.0), 80.0)].into_iter(),
        );
        let [sum, weight] = field[1];
        assert_eq!(sum / weight, 50.0);
        assert_eq!(field[9], [0.0, 0.0]);
    }

    #[test]
    fn u3_pollution_matches_cell_centres_and_leaves_gaps_clear() {
        let atlas = Atlas::new(vec2(32.0, 64.0), vec2(96.0, 32.0));
        let mut grid = EnvGrid::default();
        grid.cells.insert((1, 2), EnvCell { pollution: 2.5 });
        grid.cells.insert((2, 2), EnvCell { pollution: 71.0 });
        grid.cells.insert((4, 2), EnvCell { pollution: 30.0 });
        assert_eq!(pollution_field(&atlas.layout, &grid), vec![2.5, 71.0, 0.0]);
    }

    #[test]
    fn paused_fire_preview_progress() {
        use geom::OBB;
        use prototypes::{BuildingGen, GoodsCompanyID};
        use simulation::map::BuildingKind;
        use scenarios::ScenarioCtx;
        use simulation::SimulationOptions;

        use super::super::cache::fixtures::view_ui;
        use crate::gui::{PlacementPreview, Tool};
        use crate::rendering::immediate::{ImmediateDraw, OrderKind};
        use crate::uiworld::UiWorld;

        let mut ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 50,
            ..SimulationOptions::LEGACY
        });
        crate::init::init();
        ctx.sim
            .set_regional_modes(&[simulation::info_views::fields::RegionalMode::Fire]);
        ctx.sim.set_info_observation(true);
        // One station and two receivers on a small clip around the view centre.
        let build = |sim: &mut Simulation, at: Vec2, proto: GoodsCompanyID| {
            sim.write::<Map>().build_special_building(
                &OBB::new(at, Vec2::X, 20.0, 20.0),
                BuildingKind::GoodsCompany(proto),
                BuildingGen::NoWalkway {
                    door_pos: Vec2::ZERO,
                },
                None,
                None,
            )
        };
        build(&mut ctx.sim, vec2(700.0, 700.0), GoodsCompanyID::new("fire-station"))
            .expect("the station placed");
        // A dense block of receivers inside the 900 m disc: the fire view
        // rescans every company every frame, so the marker layer always has
        // work while any budget is left.
        for row in 0..7 {
            for col in 0..7 {
                let at = vec2(
                    700.0 + col as f32 * 90.0 - 270.0,
                    700.0 + row as f32 * 90.0 - 270.0,
                );
                let _ = build(&mut ctx.sim, at, GoodsCompanyID::new("bakery"));
            }
        }
        let ui = view_ui(vec2(700.0, 700.0), 900.0, OverlayMode::Coverage(ServiceKind::Fire));
        *ui.write::<Tool>() = Tool::SpecialBuilding;
        *ui.write::<PlacementPreview>() = PlacementPreview {
            company: Some(GoodsCompanyID::new("fire-station")),
            ghost: Some((OBB::new(vec2(700.0, 700.0), Vec2::X, 20.0, 20.0), RoadID::default())),
            pending: None,
        };
        reset_world_cache();

        // Paused: the world never ticks and every frame gets one fresh shared
        // budget, as in the game loop. Transient orders belong to a single
        // frame, so clear them and judge each frame on what it published.
        let center = vec2(700.0, 700.0);
        let radius = 900.0f32;
        let pitch = super::PreviewJob::PITCH;
        // The dry interior tile indices the preview must cover: the same
        // dryness test draw_page applies (inside the disc, not water, with a
        // height), enumerated over the disc's tile grid.
        let dry_tiles: Vec<(i32, i32)> = {
            let map = ctx.sim.map();
            let env = map.environment();
            let bounds = env.bounds();
            let lower = ((center - Vec2::splat(radius)).max(bounds.ll)) / pitch;
            let upper = ((center + Vec2::splat(radius)).min(bounds.ur)) / pitch;
            let x0 = lower.x.floor() as i32;
            let x1 = upper.x.ceil() as i32;
            let y0 = lower.y.floor() as i32;
            let y1 = upper.y.ceil() as i32;
            let mut tiles = Vec::new();
            for y in y0..y1 {
                for x in x0..x1 {
                    let at = vec2(x as f32 + 0.5, y as f32 + 0.5) * pitch;
                    if at.distance(center) <= radius
                        && !env.is_water(at)
                        && env.height(at).is_some()
                    {
                        tiles.push((x, y));
                    }
                }
            }
            tiles
        };
        assert!(
            !dry_tiles.is_empty(),
            "the fixture has no dry preview tiles to cover"
        );
        // The preview quads this frame, decoded to the tile spans they cover:
        // OBB orders one tile row tall (the row axis is PITCH). Building
        // footprints are 20 m and never match, so only the preview does.
        let emitted_runs = |ui: &UiWorld| -> Vec<(i32, i32, i32)> {
            ui.read::<ImmediateDraw>()
                .orders
                .iter()
                .filter_map(|order| match &order.kind {
                    OrderKind::OBB { obb, .. } => {
                        let [row_axis, width_axis] = obb.axis();
                        if (row_axis.mag() - pitch).abs() >= 0.5 {
                            return None;
                        }
                        let at = obb.center();
                        if at.distance(center) > radius + pitch {
                            return None;
                        }
                        let width = width_axis.mag();
                        // Run edges land on exact tile boundaries; round so a
                        // float nudge cannot shift a span by one tile.
                        let y = ((at.y - pitch * 0.5) / pitch).round() as i32;
                        let x_lo = ((at.x - width * 0.5) / pitch).round() as i32;
                        let x_hi = ((at.x + width * 0.5) / pitch).round() as i32 - 1;
                        Some((y, x_lo, x_hi))
                    }
                    _ => None,
                })
                .collect()
        };
        // The sorted set of tile indices a group of emitted runs covers.
        let coverage = |runs: &[(i32, i32, i32)]| -> Vec<(i32, i32)> {
            let mut covered: Vec<(i32, i32)> = runs
                .iter()
                .flat_map(|&(y, x_lo, x_hi)| (x_lo..=x_hi).map(move |x| (x, y)))
                .collect();
            covered.sort_unstable();
            covered.dedup();
            covered
        };
        // One frame of the paused game loop: a fresh meter, cleared transient
        // orders, then what the frame published.
        let frame = |ctx: &ScenarioCtx| {
            let mut meter = super::super::cache::reference_frame_meter();
            ui.write::<ImmediateDraw>().orders.clear();
            prepare_ground(&ui, &ctx.sim, 1, &mut meter);
            let runs = emitted_runs(&ui);
            let scanned_whole = CACHE.with_borrow(|cache| {
                cache
                    .preview
                    .as_ref()
                    .is_some_and(|job| job.next[1] >= job.last[1])
            });
            super::super::draw_frame(&ctx.sim, &ui, &mut meter);
            (
                runs,
                scanned_whole,
                !ui.read::<ImmediateDraw>().persistent_orders.is_empty(),
                CACHE.with_borrow(|cache| cache.scalar_image.is_some()),
            )
        };
        // Every completed frame must cover every dry interior tile centre; an
        // empty or strided frame leaves holes and fails here unconditionally.
        let assert_covers = |frame: usize, runs: &[(i32, i32, i32)]| {
            let covered = coverage(runs);
            let missing = dry_tiles
                .iter()
                .filter(|tile| covered.binary_search(tile).is_err())
                .count();
            assert!(
                missing == 0,
                "frame {frame}: {missing} of {} dry tile centres are not covered by {} preview quads",
                dry_tiles.len(),
                runs.len()
            );
        };

        let mut preview_drawn = false;
        let mut completed_frame = None;
        let mut marker_frame = None;
        let mut atlas_frame = None;
        // Coverage must be identical across consecutive completed frames
        // (stability): the first completed frame's covered set is the reference.
        let mut reference_coverage: Option<Vec<(i32, i32)>> = None;
        for frame_no in 0..200 {
            let (runs, scanned_whole, markers, atlas) = frame(&ctx);
            preview_drawn |= !runs.is_empty();
            if scanned_whole {
                if completed_frame.is_none() {
                    completed_frame = Some(frame_no);
                }
                assert_covers(frame_no, &runs);
                let covered = coverage(&runs);
                match &reference_coverage {
                    Some(reference) => assert_eq!(
                        covered,
                        *reference,
                        "frame {frame_no}: the completed preview's coverage changed between frames"
                    ),
                    None => reference_coverage = Some(covered),
                }
            }
            if marker_frame.is_none() && markers {
                marker_frame = Some(frame_no);
            }
            if atlas_frame.is_none() && atlas {
                atlas_frame = Some(frame_no);
            }
        }

        assert!(preview_drawn, "the preview published no quads");
        assert!(
            completed_frame.is_some_and(|frame| frame <= 6),
            "the dry preview never completed its scan: {completed_frame:?}"
        );
        assert!(
            marker_frame.is_some_and(|frame| frame <= 200),
            "the fire markers never published: {marker_frame:?}"
        );
        assert!(
            atlas_frame.is_some_and(|frame| frame <= 200),
            "the fire atlas never published: {atlas_frame:?}"
        );

        // Continued frames must keep the completed preview whole and covering
        // every dry tile, not re-driving it from the first row.
        for frame_no in 200..205 {
            let (runs, scanned_whole, _, _) = frame(&ctx);
            assert!(
                scanned_whole,
                "the preview lost completion on a continued frame"
            );
            assert_covers(frame_no, &runs);
        }
        assert_eq!(
            CACHE.with_borrow(|cache| cache.preview.as_ref().map(|job| job.sorted)),
            Some(true),
            "the preview lost completion on continued frames"
        );

        // At 1× the world ticks. Coverage is asserted unconditionally on every
        // completed frame, so a frame that emits nothing (the hole the old
        // striding left, or an empty cached frame) fails here rather than
        // passing on stale publication flags.
        ctx.run_ticks(4);
        let mut completed_1x = false;
        for frame_no in 0..60 {
            let (runs, scanned_whole, _, _) = frame(&ctx);
            completed_1x |= scanned_whole;
            if scanned_whole {
                assert_covers(frame_no, &runs);
            }
        }
        assert!(completed_1x, "the preview never completed at 1×");
    }

    #[test]
    fn preview_charges_against_the_remaining_meter() {
        use geom::OBB;
        use prototypes::{BuildingGen, GoodsCompanyID};
        use simulation::info_views::WorkKind;
        use simulation::map::BuildingKind;
        use scenarios::ScenarioCtx;
        use simulation::SimulationOptions;

        use super::super::cache::fixtures::view_ui;
        use crate::gui::{PlacementPreview, Tool};

        // Lone-test setup: nextest runs one test per process, so this test must
        // pin the repo-root cwd itself before the prototype registry loads
        // (serial runs inherit it from earlier tests).
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let fixture = |spend_projection: bool| {
            let mut ctx = ScenarioCtx::new(SimulationOptions {
                terrain_size: 50,
                ..SimulationOptions::LEGACY
            });
            ctx.sim
                .set_regional_modes(&[simulation::info_views::fields::RegionalMode::Fire]);
            ctx.sim.set_info_observation(true);
            ctx.sim
                .write::<Map>()
                .build_special_building(
                    &OBB::new(vec2(700.0, 700.0), Vec2::X, 20.0, 20.0),
                    BuildingKind::GoodsCompany(GoodsCompanyID::new("fire-station")),
                    BuildingGen::NoWalkway {
                        door_pos: Vec2::ZERO,
                    },
                    None,
                    None,
                )
                .expect("the station placed");
            let ui = view_ui(vec2(700.0, 700.0), 900.0, OverlayMode::Coverage(ServiceKind::Fire));
            *ui.write::<Tool>() = Tool::SpecialBuilding;
            *ui.write::<PlacementPreview>() = PlacementPreview {
                company: Some(GoodsCompanyID::new("fire-station")),
                ghost: Some((OBB::new(vec2(700.0, 700.0), Vec2::X, 20.0, 20.0), RoadID::default())),
                pending: None,
            };
            reset_world_cache();
            let mut meter = super::super::cache::reference_frame_meter();
            if spend_projection {
                let limit = meter.limit(WorkKind::Projection);
                assert!(meter.spend(WorkKind::Projection, limit - limit / 4));
            }
            prepare_ground(&ui, &ctx.sim, 1, &mut meter);
            let used = meter.work().count(WorkKind::Projection);
            let patches = CACHE.with_borrow(|cache| {
                cache.preview.as_ref().map_or(0, |job| job.patches.len())
            });
            (used, patches)
        };

        let (full_used, full_patches) = fixture(false);
        let (spent_used, spent_patches) = fixture(true);
        let projection_limit =
            super::super::cache::reference_frame_meter().limit(WorkKind::Projection);

        // A partially spent meter caps the preview at half of what is left, so
        // it collects strictly fewer patches than on a full meter, and neither
        // run ever charges past the total limit.
        assert!(
            spent_patches < full_patches,
            "the preview ignored the spent budget: {spent_patches} vs {full_patches}"
        );
        assert!(
            full_used <= projection_limit,
            "over-charged projection: {full_used}"
        );
        assert!(
            spent_used <= projection_limit,
            "over-charged projection: {spent_used}"
        );
    }

    #[test]
    fn preview_returns_before_emission_when_the_vertex_budget_is_empty() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let sim = Simulation::new_authored_flat(2, 41).unwrap();
        let map = sim.map();
        let disc = GroundOverlayDisc {
            center: vec2(352.0, 256.0),
            radius: 64.0,
            color: LinearColor::new(1.0, 1.0, 1.0, 1.0),
        };
        let mut preview = PreviewJob::new(disc, map.terrain_view_revision(), &map);
        let mut meter = super::super::cache::reference_frame_meter();
        // Empty the vertex budget so the half-budget fits zero patches; the
        // old striding divided by this zero budget and panicked.
        let left = meter.remaining(WorkKind::Vertex);
        assert!(meter.spend(WorkKind::Vertex, left));
        let mut draw = crate::rendering::immediate::ImmediateDraw::default();
        // Must return before emission instead of panicking, and emit nothing.
        preview.draw_page(&map, &mut draw, &mut meter);
        assert!(
            draw.orders.is_empty(),
            "emitted {} orders into an empty vertex budget",
            draw.orders.len()
        );
    }

    #[test]
    fn preview_merges_runs_around_a_flooded_ring_and_islands() {
        use crate::rendering::immediate::{ImmediateDraw, OrderKind};

        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let mut sim = Simulation::new_authored_flat(2, 41).unwrap();
        // Four basins form a water frame around a dry central island: the tile
        // centres in x[320,384] y[224,288] stay dry, the frame floods.
        for basin in [
            geom::Polygon::centered_rect(vec2(304.0, 256.0), 32.0, 128.0),
            geom::Polygon::centered_rect(vec2(400.0, 256.0), 32.0, 128.0),
            geom::Polygon::centered_rect(vec2(352.0, 208.0), 64.0, 32.0),
            geom::Polygon::centered_rect(vec2(352.0, 304.0), 64.0, 32.0),
        ] {
            sim.fill_lake(&basin, -10, 4.0).expect("lake filled");
        }
        let map = sim.map();
        let env = map.environment();
        let center = vec2(352.0, 256.0);
        let radius = 96.0;
        let disc = GroundOverlayDisc {
            center,
            radius,
            color: LinearColor::new(1.0, 1.0, 1.0, 1.0),
        };
        let mut preview = PreviewJob::new(disc, map.terrain_view_revision(), &map);
        let mut draw = ImmediateDraw::default();
        let mut meter = super::super::cache::reference_frame_meter();
        // The disc is small enough for one page to scan it whole.
        preview.draw_page(&map, &mut draw, &mut meter);
        assert!(preview.sorted, "the flooded preview did not complete its scan");

        let pitch = PreviewJob::PITCH;
        let runs: Vec<(i32, i32, i32)> = draw
            .orders
            .iter()
            .filter_map(|order| match &order.kind {
                OrderKind::OBB { obb, .. } => {
                    let [row_axis, width_axis] = obb.axis();
                    if (row_axis.mag() - pitch).abs() >= 0.5 {
                        return None;
                    }
                    let at = obb.center();
                    let width = width_axis.mag();
                    let y = ((at.y - pitch * 0.5) / pitch).round() as i32;
                    let x_lo = ((at.x - width * 0.5) / pitch).round() as i32;
                    let x_hi = ((at.x + width * 0.5) / pitch).round() as i32 - 1;
                    Some((y, x_lo, x_hi))
                }
                _ => None,
            })
            .collect();
        assert!(!runs.is_empty(), "the flooded preview emitted no runs");

        // Every dry tile centre in the disc is covered; no run spans water; the
        // island interior is covered despite being ringed by flood.
        let mut dry = 0usize;
        let mut water = 0usize;
        let mut island_covered = false;
        let y0 = ((center.y - radius) / pitch).floor() as i32;
        let y1 = ((center.y + radius) / pitch).ceil() as i32;
        let x0 = ((center.x - radius) / pitch).floor() as i32;
        let x1 = ((center.x + radius) / pitch).ceil() as i32;
        for y in y0..y1 {
            for x in x0..x1 {
                let at = vec2(x as f32 + 0.5, y as f32 + 0.5) * pitch;
                if at.distance(center) > radius || env.height(at).is_none() {
                    continue;
                }
                let covered = runs
                    .iter()
                    .any(|&(ry, x_lo, x_hi)| ry == y && x_lo <= x && x <= x_hi);
                if env.is_water(at) {
                    water += 1;
                    assert!(!covered, "a run spans the flooded tile ({x},{y})");
                } else {
                    dry += 1;
                    assert!(covered, "dry tile ({x},{y}) is not covered");
                    if (320.0..384.0).contains(&at.x) && (224.0..288.0).contains(&at.y) {
                        island_covered = true;
                    }
                }
            }
        }
        assert!(
            dry > 0 && water > 0,
            "the fixture has no flooded ring and dry land: dry {dry}, water {water}"
        );
        assert!(island_covered, "the dry island was not covered");
    }

    /// The emitted preview quads decoded to `(row, x_lo, x_hi, z)`. Building
    /// footprints never match the PITCH row axis, so only the preview does.
    fn preview_quads(draw: &ImmediateDraw) -> Vec<(i32, i32, i32, f32)> {
        let pitch = PreviewJob::PITCH;
        draw.orders
            .iter()
            .filter_map(|order| match &order.kind {
                OrderKind::OBB { obb, z } => {
                    let [row_axis, width_axis] = obb.axis();
                    if (row_axis.mag() - pitch).abs() >= 0.5 {
                        return None;
                    }
                    let at = obb.center();
                    let width = width_axis.mag();
                    // Run edges land on exact tile boundaries; round so a
                    // float nudge cannot shift a span by one tile.
                    let y = ((at.y - pitch * 0.5) / pitch).round() as i32;
                    let x_lo = ((at.x - width * 0.5) / pitch).round() as i32;
                    let x_hi = ((at.x + width * 0.5) / pitch).round() as i32 - 1;
                    Some((y, x_lo, x_hi, *z))
                }
                _ => None,
            })
            .collect()
    }

    /// Paused-preview frames: a fresh meter and draw list per frame, as the
    /// game loop hands `draw_page` its budget. Returns `(completed, quads)`.
    fn preview_frames(
        map: &Map,
        disc: GroundOverlayDisc,
        frames: usize,
    ) -> Vec<(bool, Vec<(i32, i32, i32, f32)>)> {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let mut preview = PreviewJob::new(disc, map.terrain_view_revision(), map);
        (0..frames)
            .map(|_| {
                let mut draw = ImmediateDraw::default();
                let mut meter = super::super::cache::reference_frame_meter();
                preview.draw_page(map, &mut draw, &mut meter);
                (preview.sorted, preview_quads(&draw))
            })
            .collect()
    }

    /// The dry tile centres the preview must cover: the same dryness test
    /// `draw_page` applies (inside the disc, not water, with a height).
    fn dry_tile_centres(map: &Map, center: Vec2, radius: f32) -> Vec<(i32, i32, f32)> {
        let env = map.environment();
        let bounds = env.bounds();
        let pitch = PreviewJob::PITCH;
        let lower = ((center - Vec2::splat(radius)).max(bounds.ll)) / pitch;
        let upper = ((center + Vec2::splat(radius)).min(bounds.ur)) / pitch;
        let x0 = lower.x.floor() as i32;
        let x1 = upper.x.ceil() as i32;
        let y0 = lower.y.floor() as i32;
        let y1 = upper.y.ceil() as i32;
        let mut tiles = Vec::new();
        for y in y0..y1 {
            for x in x0..x1 {
                let at = vec2(x as f32 + 0.5, y as f32 + 0.5) * pitch;
                if let Some(height) = env.height(at) {
                    if at.distance(center) <= radius && !env.is_water(at) {
                        tiles.push((x, y, height));
                    }
                }
            }
        }
        tiles
    }

    /// Tile centre -> quad height of the run covering it, for one frame.
    fn covered_heights(quads: &[(i32, i32, i32, f32)]) -> BTreeMap<(i32, i32), f32> {
        let mut covered = BTreeMap::new();
        for &(y, x_lo, x_hi, z) in quads {
            for x in x_lo..=x_hi {
                covered.insert((x, y), z);
            }
        }
        covered
    }

    #[test]
    fn preview_rising_strip_draws_every_run_above_the_terrain() {
        use crate::rendering::immediate::ImmediateDraw;
        use simulation::map::Environment;

        // A dry map whose ground rises from a 10 m plain through a steep ramp
        // (1.25 m per tile) to a 15 m plateau: runs may not hide the climb.
        let mut env = Environment::new(4, 4);
        env.terrain_apply(env.bounds(), |pos| {
            let x = pos.xy().x;
            if x < 896.0 {
                10.0
            } else if x < 960.0 {
                10.0 + 5.0 * (x - 896.0) / 64.0
            } else {
                15.0
            }
        });
        let mut map = Map::empty();
        assert!(map.install_environment(env));
        let center = vec2(1024.0, 1024.0);
        let radius = 900.0;
        let disc = GroundOverlayDisc {
            center,
            radius,
            color: LinearColor::new(1.0, 1.0, 1.0, 1.0),
        };
        let dry = dry_tile_centres(&map, center, radius);
        assert!(
            !dry.is_empty(),
            "the fixture has no dry preview tiles to cover"
        );
        let mut completed = 0usize;
        for (frame, (sorted, quads)) in preview_frames(&map, disc, 8).into_iter().enumerate() {
            if !sorted {
                continue;
            }
            completed += 1;
            assert!(
                !quads.is_empty(),
                "frame {frame}: the completed preview emitted no quads"
            );
            let covered = covered_heights(&quads);
            for &(x, y, terrain) in &dry {
                let z = covered.get(&(x, y)).unwrap_or_else(|| {
                    panic!("frame {frame}: dry tile ({x},{y}) at {terrain} m is not covered")
                });
                assert!(
                    *z >= terrain,
                    "frame {frame}: tile ({x},{y}) terrain {terrain} m is buried under quad z {z}"
                );
            }
        }
        assert!(
            completed > 0,
            "the rising preview never completed its scan in 8 frames"
        );
    }

    #[test]
    fn preview_flat_disc_fits_the_vertex_cap_in_one_frame() {
        use crate::rendering::immediate::ImmediateDraw;
        use simulation::map::Environment;

        // The same 900 m disc on flat ground: the merged runs must still fit
        // the vertex cap in the first completed frame, with no cursor.
        let mut env = Environment::new(4, 4);
        env.terrain_apply(env.bounds(), |_| 12.0);
        let mut map = Map::empty();
        assert!(map.install_environment(env));
        let center = vec2(1024.0, 1024.0);
        let radius = 900.0;
        let disc = GroundOverlayDisc {
            center,
            radius,
            color: LinearColor::new(1.0, 1.0, 1.0, 1.0),
        };
        let dry = dry_tile_centres(&map, center, radius);
        let (_, quads) = preview_frames(&map, disc, 8)
            .into_iter()
            .find(|(sorted, _)| *sorted)
            .expect("the flat disc never completed its scan in 8 frames");
        let covered = covered_heights(&quads);
        for &(x, y, terrain) in &dry {
            assert!(
                covered.contains_key(&(x, y)),
                "the first completed frame leaves dry tile ({x},{y}) at {terrain} m uncovered"
            );
        }
    }
}
