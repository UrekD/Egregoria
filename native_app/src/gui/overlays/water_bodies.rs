use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;
use std::task::Poll;

use engine::WaterOverviewAtlas;
use geom::{Camera, InfiniteFrustrum, Intersect3, LinearColor, Vec2, Vec3, AABB, AABB3};
use goryak::{blur_bg, mincolumn, on_secondary_container, padxy, secondary_container, textc};
use simulation::info_views::{WorkKind, WorkMeter};
use simulation::map::{
    Environment, Heightmap, Map, MapSubscriber, TerrainChunkID, UpdateType, WaterBodyId, WaterKind,
    WaterTileCoord,
};

use yakui::{reflow, Alignment, Dim2, Pivot};

use crate::rendering::immediate::ImmediateDraw;
use crate::rendering::{water_color, WATER_OVERVIEW_POOL};

const POOLS_PER_CHUNK: usize = Heightmap::RESOLUTION / WATER_OVERVIEW_POOL;
const PIXEL_BYTES: u32 = (POOLS_PER_CHUNK * POOLS_PER_CHUNK * 4) as u32;
const ARROW_INTERVAL: f32 = 224.0;
const JOURNAL_CAPACITY: usize = 64;
const ARROW_COLOR: LinearColor = LinearColor {
    r: 0.78,
    g: 0.95,
    b: 1.0,
    a: 1.0,
};

thread_local! {
    static OVERVIEW: RefCell<Option<WaterOverview>> = const { RefCell::new(None) };
}

struct WaterOverview {
    identity: (u64, u64),
    water_revision: u64,
    atlas: Option<Arc<WaterOverviewAtlas>>,
    wet_chunks: BTreeMap<TerrainChunkID, BTreeSet<WaterBodyId>>,
    changes: MapSubscriber,
    scanned: BTreeSet<TerrainChunkID>,
    background: ChunkWalk,
    visible: Option<ChunkWalk>,
    dirty: BTreeSet<TerrainChunkID>,
    current: Option<WaterChunk>,
    editing: bool,
    arrow_dirty: BTreeSet<WaterBodyId>,
    river: Option<RiverJob>,
    arrows: BTreeMap<WaterBodyId, BTreeMap<TerrainChunkID, Vec<RiverArrow>>>,
    arrow_revision: u64,
    arrow_draw: ArrowDraw,
}

#[derive(Clone, Copy, PartialEq, Eq)]
struct ChunkRect {
    first: TerrainChunkID,
    last: TerrainChunkID,
}

struct ChunkWalk {
    rect: ChunkRect,
    next: Option<TerrainChunkID>,
}

impl ChunkWalk {
    fn new(env: &Environment, bounds: AABB) -> Self {
        let (width, height) = env.size();
        let first = TerrainChunkID::new(bounds.ll);
        let last = TerrainChunkID::new(bounds.ur);
        let rect = ChunkRect {
            first: TerrainChunkID::new_i16(first.0.max(0), first.1.max(0)),
            last: TerrainChunkID::new_i16(
                last.0.min(width as i16 - 1),
                last.1.min(height as i16 - 1),
            ),
        };
        let next =
            (rect.first.0 <= rect.last.0 && rect.first.1 <= rect.last.1).then_some(rect.first);
        Self { rect, next }
    }

    fn next(&mut self) -> Option<TerrainChunkID> {
        let id = self.next?;
        self.next = if id.0 < self.rect.last.0 {
            Some(TerrainChunkID::new_i16(id.0 + 1, id.1))
        } else if id.1 < self.rect.last.1 {
            Some(TerrainChunkID::new_i16(self.rect.first.0, id.1 + 1))
        } else {
            None
        };
        Some(id)
    }
}

struct WaterChunk {
    id: TerrainChunkID,
    tile: usize,
    pools: [[[u8; 3]; POOLS_PER_CHUNK]; POOLS_PER_CHUNK],
    bodies: BTreeSet<WaterBodyId>,
}

impl WaterChunk {
    fn new(id: TerrainChunkID) -> Self {
        Self {
            id,
            tile: 0,
            pools: Default::default(),
            bodies: BTreeSet::new(),
        }
    }

    fn resume(&mut self, map: &Map, meter: &mut WorkMeter) -> Poll<()> {
        let side = Heightmap::RESOLUTION;
        if !map.water_chunk_may_be_wet(self.id) {
            return Poll::Ready(());
        }
        while self.tile < side * side {
            if !meter.spend(WorkKind::Projection, 1) {
                return Poll::Pending;
            }
            let x = self.tile % side;
            let y = self.tile / side;
            self.tile += 1;
            let coord = WaterTileCoord(
                self.id.0 * side as i16 + x as i16,
                self.id.1 * side as i16 + y as i16,
            );
            if let Some(sample) = map.environment().water_at(coord.center()) {
                self.pools[y / WATER_OVERVIEW_POOL][x / WATER_OVERVIEW_POOL]
                    [kind_index(sample.kind)] += 1;
                self.bodies.insert(sample.body);
            }
        }
        Poll::Ready(())
    }
}

struct RiverArrow {
    point: Vec3,
    direction: Vec2,
}

pub(super) fn reset() {
    OVERVIEW.set(None);
}

#[cfg(test)]
pub(super) fn world_cache_is_clear() -> bool {
    OVERVIEW.with_borrow(Option::is_none)
}

#[cfg(test)]
pub(super) fn test_subscriber() -> MapSubscriber {
    OVERVIEW.with_borrow(|cache| cache.as_ref().unwrap().changes.clone())
}

pub(super) fn prepare_page(
    map: &Map,
    world: u64,
    visible: Option<AABB>,
    meter: &mut WorkMeter,
) -> Option<Arc<WaterOverviewAtlas>> {
    OVERVIEW.with_borrow_mut(|cached| {
        let identity = (world, map.identity());
        let env = map.environment();
        let overview = if let Some(overview) = cached.as_mut().filter(|c| c.identity == identity) {
            overview
        } else {
            cached.insert(WaterOverview::new(
                map,
                identity,
                map.subscribers
                    .subscribe_limited(UpdateType::Water, JOURNAL_CAPACITY),
            ))
        };
        overview.refresh(map);
        if env.has_water_configuration() {
            overview.resume(map, visible, meter);
        } else {
            overview.background.next = None;
        }
        (!overview.editing)
            .then(|| overview.atlas.clone())
            .flatten()
    })
}

#[cfg(test)]
pub(super) fn prepare(map: &Map, world: u64) -> Option<Arc<WaterOverviewAtlas>> {
    prepare_page(map, world, None, &mut super::cache::reference_frame_meter())
}

impl WaterOverview {
    fn new(map: &Map, identity: (u64, u64), changes: MapSubscriber) -> Self {
        let env = map.environment();
        Self {
            identity,
            water_revision: env.water_revision(),
            atlas: None,
            wet_chunks: BTreeMap::new(),
            changes,
            scanned: BTreeSet::new(),
            background: ChunkWalk::new(env, env.bounds()),
            visible: None,
            dirty: BTreeSet::new(),
            current: None,
            editing: false,
            arrow_dirty: BTreeSet::new(),
            river: None,
            arrows: BTreeMap::new(),
            arrow_revision: 0,
            arrow_draw: ArrowDraw::default(),
        }
    }

    fn refresh(&mut self, map: &Map) {
        let env = map.environment();
        let (cleared, buckets) = self.changes.take_typed_changes(JOURNAL_CAPACITY);
        let revision = env.water_revision();
        if !cleared && self.water_revision == revision {
            return;
        }
        if cleared || buckets.is_empty() || !env.has_water_configuration() {
            let changes = self.changes.clone();
            *self = Self::new(map, self.identity, changes);
            return;
        }
        self.water_revision = revision;
        self.editing = true;
        if let Some(chunk) = self.current.take() {
            self.dirty.insert(chunk.id);
        }
        if let Some(river) = self.river.take() {
            self.arrow_dirty.insert(river.id);
        }
        for bucket in buckets.into_keys() {
            for id in bucket.convert() {
                if env.get_chunk(id).is_some() {
                    self.dirty.insert(id);
                }
            }
        }
    }

    fn resume(&mut self, map: &Map, visible: Option<AABB>, meter: &mut WorkMeter) {
        let env = map.environment();
        let visible = visible.map(|bounds| ChunkWalk::new(env, bounds));
        if self.visible.as_ref().map(|walk| walk.rect) != visible.as_ref().map(|walk| walk.rect) {
            self.visible = visible;
        }

        let mut upload = false;
        loop {
            if self.current.is_none() {
                if self.dirty.is_empty() {
                    self.editing = false;
                }
                let more = !self.dirty.is_empty()
                    || self.background.next.is_some()
                    || self
                        .visible
                        .as_ref()
                        .is_some_and(|walk| walk.next.is_some());
                if !more || !meter.spend(WorkKind::RawCell, 1) {
                    break;
                }
                // The first page goes to the viewport. Keep a share for the rest
                // of the map so a moving camera cannot reset all progress.
                let prefer_background = meter.work().count(WorkKind::RawCell).is_multiple_of(4);
                let id = self
                    .dirty
                    .pop_first()
                    .or_else(|| {
                        if prefer_background {
                            self.background
                                .next()
                                .or_else(|| self.visible.as_mut()?.next())
                        } else {
                            self.visible
                                .as_mut()
                                .and_then(ChunkWalk::next)
                                .or_else(|| self.background.next())
                        }
                    })
                    .unwrap();
                if !self.editing && self.scanned.contains(&id) {
                    continue;
                }
                self.current = Some(WaterChunk::new(id));
            }
            let chunk = self.current.as_mut().unwrap();
            if chunk.resume(map, meter).is_pending() {
                break;
            }
            let has_pixels = !chunk.bodies.is_empty() || self.wet_chunks.contains_key(&chunk.id);
            if has_pixels {
                if !meter.spend(WorkKind::Payload, 1) {
                    break;
                }
                if !upload {
                    upload = meter.spend(WorkKind::Upload, 1);
                }
                if !upload || !meter.spend(WorkKind::CopiedByte, PIXEL_BYTES) {
                    break;
                }
            }
            self.finish_chunk(env, has_pixels);
        }
        self.resume_arrows(env, meter);
    }

    fn finish_chunk(&mut self, env: &Environment, has_pixels: bool) {
        let chunk = self.current.take().unwrap();
        self.scanned.insert(chunk.id);
        if !has_pixels {
            return;
        }
        if self.editing {
            if let Some(previous) = self.wet_chunks.remove(&chunk.id) {
                self.arrow_dirty.extend(previous);
            }
        }
        for &body in &chunk.bodies {
            if !self.arrows.contains_key(&body) {
                self.arrow_dirty.insert(body);
            }
        }
        if !chunk.bodies.is_empty() {
            self.wet_chunks.insert(chunk.id, chunk.bodies);
        }

        let side = POOLS_PER_CHUNK as u32;
        let atlas = self.atlas.get_or_insert_with(|| {
            let (w, h) = env.size();
            Arc::new(WaterOverviewAtlas::new(
                [u32::from(w) * side, u32::from(h) * side],
                side,
            ))
        });
        atlas.stage(
            [chunk.id.0 as u32 * side, chunk.id.1 as u32 * side],
            chunk
                .pools
                .into_iter()
                .flatten()
                .flat_map(pool_pixel)
                .collect(),
        );
    }

    fn resume_arrows(&mut self, env: &Environment, meter: &mut WorkMeter) {
        loop {
            if self.river.is_none() {
                let Some(&id) = self.arrow_dirty.first() else {
                    return;
                };
                if !meter.spend(WorkKind::Retire, 1) {
                    return;
                }
                self.arrow_dirty.pop_first();
                if env.river_centerline(id).is_none() {
                    if self.arrows.remove(&id).is_some() {
                        self.arrow_revision = self.arrow_revision.wrapping_add(1);
                    }
                    continue;
                }
                // A retained river keeps its original centerline. Removal is
                // reflected by the missing generational body above.
                if self.arrows.contains_key(&id) {
                    continue;
                }
                self.river = Some(RiverJob::new(id));
            }
            if self.river.as_mut().unwrap().resume(env, meter).is_pending() {
                return;
            }
            let river = self.river.take().unwrap();
            self.arrows.insert(river.id, river.arrows);
            self.arrow_revision = self.arrow_revision.wrapping_add(1);
        }
    }

    fn pending(&self) -> bool {
        self.editing || (self.background.next.is_some() || self.current.is_some())
    }
}

fn kind_index(kind: WaterKind) -> usize {
    match kind {
        WaterKind::Sea => 0,
        WaterKind::Lake => 1,
        WaterKind::River => 2,
    }
}

fn pool_pixel(coverage: [u8; 3]) -> [u8; 4] {
    // Keep a narrow river visible when its mouth shares a texel with the sea.
    for kind in [WaterKind::River, WaterKind::Lake, WaterKind::Sea] {
        let count = coverage[kind_index(kind)];
        if count > 0 {
            let color = water_color(kind);
            let opacity = (0.57 + 0.024 * f32::from(count)).min(0.95);
            return [color.r, color.g, color.b, opacity].map(|c| (c * 255.0).round() as u8);
        }
    }
    [0; 4]
}

struct RiverJob {
    id: WaterBodyId,
    segment: usize,
    remaining: f32,
    longest: (f32, Vec2, Vec2),
    arrows: BTreeMap<TerrainChunkID, Vec<RiverArrow>>,
}

impl RiverJob {
    fn new(id: WaterBodyId) -> Self {
        Self {
            id,
            segment: 0,
            remaining: ARROW_INTERVAL * 0.5,
            longest: (0.0, Vec2::ZERO, Vec2::ZERO),
            arrows: BTreeMap::new(),
        }
    }

    fn resume(&mut self, env: &Environment, meter: &mut WorkMeter) -> Poll<()> {
        let Some(line) = env.river_centerline(self.id) else {
            return Poll::Ready(());
        };
        while let Some(segment) = line.get(self.segment..self.segment + 2) {
            if !meter.spend(WorkKind::Membership, 1) {
                return Poll::Pending;
            }
            let delta = segment[1] - segment[0];
            let length = delta.mag();
            if length > 0.0 {
                let direction = delta / length;
                if length > self.longest.0 {
                    self.longest = (length, segment[0] + delta * 0.5, direction);
                }
                while self.remaining < length {
                    if !meter.spend(WorkKind::Projection, 1) {
                        return Poll::Pending;
                    }
                    self.push(env, segment[0] + self.remaining * direction, direction);
                    self.remaining += ARROW_INTERVAL;
                }
                self.remaining -= length;
            }
            self.segment += 1;
        }
        if self.arrows.is_empty() && self.longest.0 > 0.0 {
            if !meter.spend(WorkKind::Projection, 1) {
                return Poll::Pending;
            }
            self.push(env, self.longest.1, self.longest.2);
        }
        Poll::Ready(())
    }

    fn push(&mut self, env: &Environment, point: Vec2, direction: Vec2) {
        let Some(sample) = env.water_at(point).filter(|sample| sample.body == self.id) else {
            return;
        };
        self.arrows
            .entry(TerrainChunkID::new(point))
            .or_default()
            .push(RiverArrow {
                point: point.z(sample.surface_z + 0.35),
                direction,
            });
    }
}

#[derive(Default)]
struct ArrowDraw {
    key: Option<([f32; 16], u64)>,
    body: Option<WaterBodyId>,
    chunk: Option<TerrainChunkID>,
    index: usize,
    exposed: bool,
    done: bool,
}

pub(super) fn draw(
    camera: &Camera,
    draw: &mut ImmediateDraw,
    mode_changed: bool,
    meter: &mut WorkMeter,
) {
    use std::ops::Bound::{Excluded, Unbounded};
    OVERVIEW.with_borrow_mut(|overview| {
        let Some(overview) = overview.as_mut() else {
            return;
        };
        let key = Some((*camera.proj_cache.as_ref(), overview.arrow_revision));
        if overview.editing {
            draw.clear_persistent();
            overview.arrow_draw = ArrowDraw::default();
            return;
        }
        let state = &mut overview.arrow_draw;
        if mode_changed || state.key != key {
            draw.clear_persistent();
            *state = ArrowDraw {
                key,
                ..ArrowDraw::default()
            };
        }
        if state.done {
            return;
        }
        let frustum =
            InfiniteFrustrum::from_reversez_invviewproj(camera.eye(), camera.inv_proj_cache);
        let length = (camera.dist * 0.045).clamp(12.0, 75.0);
        let width = (length * 0.10).max(1.0);
        let mut body = state
            .body
            .or_else(|| overview.arrows.first_key_value().map(|(&id, _)| id));
        while let Some(id) = body {
            let regions = &overview.arrows[&id];
            let mut chunk = state
                .chunk
                .or_else(|| regions.first_key_value().map(|(&id, _)| id));
            while let Some(region) = chunk {
                let arrows = &regions[&region];
                if state.index == 0 {
                    if !meter.spend(WorkKind::Membership, 1) {
                        state.body = Some(id);
                        state.chunk = Some(region);
                        return;
                    }
                    let xy = region.bbox().expand(length);
                    let height = arrows[0].point.z;
                    state.exposed = frustum.intersects(&AABB3 {
                        ll: xy.ll.z(height),
                        ur: xy.ur.z(height),
                    });
                }
                if state.exposed {
                    while let Some(arrow) = arrows.get(state.index) {
                        if !meter.spend(WorkKind::Vertex, 12) {
                            state.body = Some(id);
                            state.chunk = Some(region);
                            return;
                        }
                        let tip = arrow.point + arrow.direction.z0() * (length * 0.5);
                        let tail = tip - arrow.direction.z0() * length;
                        let wing = arrow.direction.perpendicular().z0() * (length * 0.22);
                        let head_base = tip - arrow.direction.z0() * (length * 0.34);
                        draw.line(tail, tip, width).color(ARROW_COLOR).persistent();
                        draw.line(head_base + wing, tip, width)
                            .color(ARROW_COLOR)
                            .persistent();
                        draw.line(head_base - wing, tip, width)
                            .color(ARROW_COLOR)
                            .persistent();
                        state.index += 1;
                    }
                }
                state.index = 0;
                chunk = regions
                    .range((Excluded(region), Unbounded))
                    .next()
                    .map(|(&id, _)| id);
            }
            state.chunk = None;
            body = overview
                .arrows
                .range((Excluded(id), Unbounded))
                .next()
                .map(|(&id, _)| id);
        }
        state.done = true;
    });
}

pub(super) fn legend() {
    reflow(
        Alignment::TOP_LEFT,
        Pivot::TOP_LEFT,
        Dim2::pixels(12.0, 112.0),
        || {
            blur_bg(secondary_container().with_alpha(0.94), 8.0, || {
                padxy(10.0, 6.0, || {
                    mincolumn(4.0, || {
                        textc(on_secondary_container(), "Water bodies");
                        for (kind, label) in [
                            (WaterKind::Sea, "Sea"),
                            (WaterKind::River, "River"),
                            (WaterKind::Lake, "Lake"),
                        ] {
                            let color = water_color(kind);
                            super::legend::legend_item([color.r, color.g, color.b, 1.0], label);
                        }
                        super::legend::legend_item(
                            [ARROW_COLOR.r, ARROW_COLOR.g, ARROW_COLOR.b, 1.0],
                            "Downstream",
                        );
                        OVERVIEW.with_borrow(|overview| match overview.as_ref() {
                            None => textc(on_secondary_container(), "Loading…"),
                            Some(overview) if overview.pending() => {
                                textc(on_secondary_container(), "Updating water coverage…");
                            }
                            Some(overview) if overview.wet_chunks.is_empty() => {
                                textc(on_secondary_container(), "No water bodies");
                            }
                            Some(_) => {}
                        });
                    });
                });
            });
        },
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use geom::vec2;

    #[test]
    fn p12_native_water_overview_resumes_cold_coverage() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let mut sim = simulation::Simulation::new_authored_flat(8, 41).unwrap();
        let lake = |center| geom::Polygon::centered_rect(center, 160.0, 160.0);
        sim.fill_lake(&lake(vec2(256.0, 256.0)), -10, 4.0).unwrap();
        sim.fill_lake(&lake(vec2(3840.0, 3840.0)), -10, 4.0)
            .unwrap();
        let map = sim.map();
        let page = || {
            let mut meter = WorkMeter::new(
                simulation::info_views::Work::uniform(4096).with(WorkKind::RawCell, 1),
            );
            prepare_page(&map, 1, None, &mut meter);
            assert!(meter.work().count(WorkKind::RawCell) <= 1);
        };
        page();
        let covered = || OVERVIEW.with_borrow(|cache| cache.as_ref().unwrap().wet_chunks.len());
        assert_eq!(
            covered(),
            1,
            "cold work should yield before the distant chunk"
        );
        for _ in 0..64 {
            page();
        }
        assert_eq!(covered(), 2);
    }

    #[test]
    fn water_w4_overview_preserves_narrow_river_at_a_mouth() {
        assert_eq!(pool_pixel([0, 0, 0]), [0; 4]);
        assert_eq!(pool_pixel([14, 1, 1]), pool_pixel([0, 0, 1]));
        assert_ne!(pool_pixel([0, 0, 1]), pool_pixel([1, 0, 0]));
    }

    #[test]
    fn water_w4_local_refresh_and_dry_replacement() {
        use simulation::map::{WaterEdit, WaterStroke};
        use simulation::Simulation;

        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let mut sim = Simulation::new_authored_flat(5, 0).unwrap();
        let river = |x| WaterEdit::CarveRiver {
            polyline: WaterStroke::new(&[vec2(x, 96.0), vec2(x, 450.0)]).unwrap(),
            width_m: 64.0,
            depth_m: 5.0,
            level_dm: Some(-10),
        };
        let near = sim.edit_water(river(200.0)).unwrap().body.unwrap();
        let far = sim.edit_water(river(1500.0)).unwrap().body.unwrap();
        let atlas = prepare(&sim.map(), 1).unwrap();
        let far_arrow = || {
            OVERVIEW.with_borrow(|cache| {
                cache.as_ref().unwrap().arrows[&far]
                    .values()
                    .next()
                    .unwrap()
                    .as_ptr()
            })
        };
        let existing_far = far_arrow();
        sim.edit_water(WaterEdit::RemoveFreshWater { body: near })
            .unwrap();
        assert!(Arc::ptr_eq(&atlas, &prepare(&sim.map(), 1).unwrap()));
        assert_eq!(existing_far, far_arrow(), "unrelated river arrows rebuilt");
        assert!(OVERVIEW.with_borrow(|cache| !cache.as_ref().unwrap().arrows.contains_key(&near)));

        let dry = Simulation::new_authored_flat(5, 0).unwrap();
        assert!(prepare(&dry.map(), 2).is_none());
        assert!(OVERVIEW.with_borrow(|cache| cache.as_ref().unwrap().arrows.is_empty()));
        reset();
        assert!(world_cache_is_clear());
    }

    #[test]
    fn water_w4_arrows_use_persisted_direction() {
        let mut env = Environment::new(1, 1);
        env.carve_river_at_level(&[vec2(450.0, 240.0), vec2(50.0, 240.0)], 64.0, 4.0, Some(0))
            .unwrap();
        let (id, _, _) = env.freshwater_bodies().next().unwrap();
        let mut river = RiverJob::new(id);
        while river
            .resume(
                &env,
                &mut WorkMeter::new(simulation::info_views::Work::uniform(1)),
            )
            .is_pending()
        {}
        let points: Vec<_> = river.arrows.values().flatten().collect();
        assert_eq!(points.len(), 2);
        for arrow in points {
            assert_eq!(arrow.direction, -Vec2::X);
            assert_eq!(arrow.point.z, 0.35);
        }
    }
}
