use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use engine::{FrameContext, MeshBuilder, MeshVertex, Water, WaterFieldAtlas, WaterOverviewAtlas};
use geom::{vec2, Intersect3, LinearColor, AABB3};
use simulation::map::{
    Environment, Heightmap, MapSubscriber, MapSubscribers, TerrainChunkID, UpdateType, WaterKind,
    WaterTile,
};

const RES: usize = Heightmap::RESOLUTION;
pub(crate) const WATER_TILE_PITCH: f32 = Heightmap::SIZE as f32 / RES as f32;
pub(crate) const WATER_OVERVIEW_POOL: usize = 4;
const OVERVIEW_PITCH: f32 = WATER_TILE_PITCH * WATER_OVERVIEW_POOL as f32;

pub(crate) fn water_color(kind: WaterKind) -> LinearColor {
    match kind {
        WaterKind::Sea => LinearColor::new(0.035, 0.19, 0.43, 1.0),
        WaterKind::River => LinearColor::new(0.035, 0.39, 0.51, 1.0),
        WaterKind::Lake => LinearColor::new(0.045, 0.29, 0.32, 1.0),
    }
}

pub(super) struct WaterRender {
    updates: MapSubscriber,
    revision: Option<u64>,
    level_range: Option<(f32, f32)>,
    pending: BTreeSet<TerrainChunkID>,
    meshes: BTreeMap<TerrainChunkID, (AABB3, Water)>,
    overview: Option<Arc<WaterOverviewAtlas>>,
    /// PI-WATERVIS-1: per-tile water field (depth/shore/flow), one texel per water tile.
    field: Option<Arc<WaterFieldAtlas>>,
}

impl WaterRender {
    pub(super) fn new(changes: &MapSubscribers) -> Self {
        Self {
            // Bed changes publish as Terrain buckets while surface changes publish as
            // Water; a Water-only filter drops the bed buckets when a Water bucket in the
            // same batch suppresses the capture's full refresh (WATERVIS-1 review, MEDIUM).
            updates: changes.subscribe(
                UpdateType::Water | UpdateType::Terrain | UpdateType::RoadSupport,
            ),
            revision: None,
            level_range: None,
            pending: BTreeSet::new(),
            meshes: BTreeMap::new(),
            overview: None,
            field: None,
        }
    }

    /// Consume one published batch: a water-revision change re-arms the level ranges,
    /// and every dirty bucket (Water, Terrain or RoadSupport) re-arms its chunk's mesh
    /// rebuild and field staging.
    fn route(&mut self, env: &Environment) {
        let revision = env.water_revision();
        let dirty = self.updates.take_updated_chunks();
        let cleared = self.updates.take_cleared();
        if cleared || self.revision.is_none() {
            self.reset(env);
        } else if self.revision != Some(revision) {
            let mut dirty = dirty.peekable();
            if dirty.peek().is_none() {
                // A terrain-only fixture can use W1's Environment methods before publishing.
                self.reset(env);
            }
            for bucket in dirty {
                for chunk in bucket.convert() {
                    self.meshes.remove(&chunk);
                    if env.get_chunk(chunk).is_some() {
                        self.pending.insert(chunk);
                    }
                }
            }
        }
        if self.revision != Some(revision) || cleared {
            self.level_range = env
                .sea_level_dm()
                .into_iter()
                .chain(env.freshwater_bodies().map(|(_, _, level)| level))
                .map(|level| f32::from(level) / 10.0)
                .fold(None, |range: Option<(f32, f32)>, z| {
                    Some(range.map_or((z, z), |(min, max)| (min.min(z), max.max(z))))
                });
        }
        self.revision = Some(revision);
    }

    /// Whether recording the upcoming water draws can allocate or write the atlas they
    /// bind. Only the selected atlas counts (WATERVIS-1 review, MEDIUM): the overview
    /// overlay draws bind coverage, so a field atlas that is never allocated (and vice
    /// versa) must not defer the main pass every frame.
    fn selected_needs_upload(&self) -> bool {
        match self.overview.as_ref() {
            Some(atlas) => atlas.needs_upload(),
            None => self.field.as_ref().is_some_and(|atlas| atlas.needs_upload()),
        }
    }

    pub(super) fn draw(&mut self, env: &Environment, ctx: &mut FrameContext<'_>) {
        self.route(env);
        let Some((low, high)) = self.level_range else {
            self.pending.clear();
            self.meshes.clear();
            return;
        };

        let visible: Vec<_> = self
            .pending
            .iter()
            .copied()
            .filter(|chunk| {
                let xy = chunk.bbox();
                let bounds = AABB3 {
                    ll: xy.ll.z(low),
                    ur: xy.ur.z(high),
                };
                ctx.gfx.frustrum.intersects(&bounds)
            })
            .collect();
        let world_origin = env.bounds().ll;
        if env.has_water_configuration() && self.field.is_none() {
            let (w, h) = env.size();
            self.field = Some(Arc::new(WaterFieldAtlas::new(
                [u32::from(w) * RES as u32, u32::from(h) * RES as u32],
                RES as u32,
            )));
        }
        for chunk in visible {
            self.pending.remove(&chunk);
            let tiles: Vec<WaterTile> = env.water_tiles(chunk).collect();
            let mut mesh = MeshBuilder::<false>::new_without_mat();
            let mut bounds: Option<AABB3> = None;
            let origin = chunk.bbox().ll;
            for_each_rect(tiles.iter().copied(), |rect| {
                let ll = origin + vec2(rect.x as f32, rect.y as f32) * WATER_TILE_PITCH;
                let ur = ll + vec2(rect.width as f32, rect.height as f32) * WATER_TILE_PITCH;
                let z = rect.surface.z;
                let rect_bounds = AABB3 {
                    ll: ll.z(z),
                    ur: ur.z(z),
                };
                bounds = Some(bounds.map_or(rect_bounds, |bounds| bounds.union(rect_bounds)));
                let color = water_color(rect.surface.kind).into();
                let vertex = |xy: geom::Vec2| MeshVertex {
                    position: xy.z(z).into(),
                    normal: geom::Vec3::Z,
                    color,
                    uv: ((xy - world_origin) / OVERVIEW_PITCH).into(),
                    ..MeshVertex::default()
                };
                mesh.extend(
                    None,
                    &[
                        vertex(ll),
                        vertex(vec2(ur.x, ll.y)),
                        vertex(ur),
                        vertex(vec2(ll.x, ur.y)),
                    ],
                    &[0, 1, 2, 2, 3, 0],
                );
            });
            if let Some(bounds) = bounds {
                self.meshes.insert(chunk, (bounds, Water::prepare(mesh)));
                // PI-WATERVIS-1: stage the field only for chunks with a drawable mesh.
                // Dry regions are never sampled, so skipping them saves the 4 KiB
                // staging copy per dry chunk (WATERVIS-1 review, MEDIUM).
                if let Some(field) = &self.field {
                    field.stage(
                        [chunk.0 as u32 * RES as u32, chunk.1 as u32 * RES as u32],
                        field_region(&tiles),
                    );
                }
            }
        }

        let mut upload_pending = self.selected_needs_upload();
        for (bounds, mesh) in self.meshes.values() {
            if ctx.gfx.frustrum.intersects(bounds) {
                if upload_pending {
                    ctx.defer_main_pass();
                    upload_pending = false;
                }
                ctx.draw(
                    mesh.clone()
                        .with_overview(self.overview.as_ref())
                        .with_field(self.field.as_ref()),
                );
            }
        }
    }

    pub(super) fn pending_chunks(&self) -> usize {
        self.pending.len()
    }

    fn reset(&mut self, env: &Environment) {
        self.meshes.clear();
        self.pending.clear();
        if env.has_water_configuration() {
            self.pending.extend(env.chunks().map(|(chunk, _)| chunk));
        }
    }
}

impl super::MapRenderer {
    pub(crate) fn set_water_overview(&mut self, overview: Option<Arc<WaterOverviewAtlas>>) {
        self.water.overview = overview;
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Surface {
    kind: WaterKind,
    z: f32,
}

#[derive(Debug, PartialEq)]
struct SurfaceRect {
    x: usize,
    y: usize,
    width: usize,
    height: usize,
    surface: Surface,
    /// Minimum `depth_m` over the rect's tiles (PI-WATERVIS-1 field atlas R channel).
    depth_m: f32,
}

/// Per-tile water field for one chunk: R = depth/32 m, G = shore flag (any dry 4-neighbour
/// inside the chunk), B/A = flow vector (stage 2, zero for now). Tile-adjacency only: a tile
/// at the chunk border is never flagged from outside the chunk, so stage 2 refines the distance.
fn field_region(tiles: &[WaterTile]) -> Vec<u8> {
    let mut wet = [false; RES * RES];
    let mut depth = [0.0f32; RES * RES];
    for WaterTile { tile, sample } in tiles {
        let i = tile.local_index();
        wet[i] = true;
        depth[i] = sample.depth_m;
    }
    let mut rgba = vec![0u8; RES * RES * 4];
    for y in 0..RES {
        for x in 0..RES {
            let i = y * RES + x;
            if !wet[i] {
                continue;
            }
            let shore = (x > 0 && !wet[i - 1])
                || (x + 1 < RES && !wet[i + 1])
                || (y > 0 && !wet[i - RES])
                || (y + 1 < RES && !wet[i + RES]);
            let d = (depth[i] / 32.0).clamp(0.0, 1.0);
            let o = i * 4;
            rgba[o] = (d * 255.0 + 0.5) as u8;
            rgba[o + 1] = if shore { 255 } else { 0 };
        }
    }
    rgba
}

fn for_each_rect(tiles: impl Iterator<Item = WaterTile>, mut emit: impl FnMut(SurfaceRect)) {
    let mut tiles = tiles.peekable();
    if tiles.peek().is_none() {
        return;
    }
    let mut cells = [None; RES * RES];
    let mut depths = [f32::MAX; RES * RES];
    for WaterTile { tile, sample } in tiles {
        let i = tile.local_index();
        cells[i] = Some(Surface {
            kind: sample.kind,
            z: sample.surface_z,
        });
        depths[i] = sample.depth_m;
    }
    for y in 0..RES {
        for x in 0..RES {
            let Some(surface) = cells[y * RES + x] else {
                continue;
            };
            let right = (x..RES)
                .find(|&col| cells[y * RES + col] != Some(surface))
                .unwrap_or(RES);
            let top = (y + 1..RES)
                .find(|&row| {
                    cells[row * RES + x..row * RES + right]
                        .iter()
                        .any(|cell| *cell != Some(surface))
                })
                .unwrap_or(RES);
            let depth_m = (y..top)
                .flat_map(|row| depths[row * RES + x..row * RES + right].iter().copied())
                .fold(f32::MAX, f32::min);
            for row in y..top {
                cells[row * RES + x..row * RES + right].fill(None);
            }
            emit(SurfaceRect {
                x,
                y,
                width: right - x,
                height: top - y,
                surface,
                depth_m,
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use simulation::map::{WaterBodyId, WaterSample, WaterTileCoord};

    #[test]
    fn water_w4_mesh_merges_matching_tiles_and_preserves_holes_kind_and_height() {
        let tile = |x, y, kind, surface_z, depth_m| WaterTile {
            tile: WaterTileCoord(x, y),
            sample: WaterSample {
                body: WaterBodyId(1),
                kind,
                surface_z,
                depth_m,
                reach_m: None,
            },
        };
        let tiles = [
            tile(30, 0, WaterKind::River, 1.0, 1.0),
            tile(31, 0, WaterKind::River, 1.0, 2.0),
            tile(30, 1, WaterKind::River, 1.0, 3.0),
            tile(31, 1, WaterKind::River, 1.0, 4.0),
            tile(29, 1, WaterKind::Lake, 1.0, 5.0),
            tile(31, 3, WaterKind::River, 2.0, 6.0),
        ];
        let mut rects = Vec::new();
        for_each_rect(tiles.into_iter(), |rect| rects.push(rect));
        let coverage: BTreeMap<_, _> = rects
            .iter()
            .flat_map(|rect| {
                (rect.y..rect.y + rect.height).flat_map(move |y| {
                    (rect.x..rect.x + rect.width)
                        .map(move |x| ((x as i16, y as i16), (rect.surface.kind, rect.surface.z)))
                })
            })
            .collect();
        let expected: BTreeMap<_, _> = tiles
            .into_iter()
            .map(|tile| {
                (
                    (tile.tile.0, tile.tile.1),
                    (tile.sample.kind, tile.sample.surface_z),
                )
            })
            .collect();

        assert_eq!(coverage, expected);
        assert_eq!(rects.len(), 3);

        // PI-WATERVIS-1: each rect keeps the minimum depth_m of the tiles it covers.
        let depth_of: BTreeMap<_, _> = tiles
            .iter()
            .map(|tile| ((tile.tile.0, tile.tile.1), tile.sample.depth_m))
            .collect();
        for rect in &rects {
            let mut min_depth = f32::MAX;
            for y in rect.y..rect.y + rect.height {
                for x in rect.x..rect.x + rect.width {
                    min_depth = min_depth.min(depth_of[&(x as i16, y as i16)]);
                }
            }
            assert_eq!(rect.depth_m, min_depth, "rect depth mismatch");
        }
    }

    /// WATERVIS-1 review (MEDIUM): a capture batch can carry a bed change (Terrain
    /// bucket) and a surface change (Water bucket) together. The Water-only subscription
    /// dropped the bed bucket when a Water bucket in the same batch suppressed the
    /// capture's full refresh, so the atlas never re-staged the submerged bed. Both
    /// regions must refresh in one batch.
    #[test]
    fn water_render_refreshes_terrain_and_water_buckets_in_one_batch() {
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
        // Establish water config and advance the revision up front (both edits happen
        // before we take the environment borrow below).
        sim.edit_water(river(200.0)).unwrap();
        sim.edit_water(river(1500.0)).unwrap();

        let map = sim.map(); // keep the shared Ref alive for the `&Environment` borrow
        let env = map.environment();

        // Dispatch through a local subscriber set we own, so `&mut` dispatch is allowed.
        let mut changes = MapSubscribers::default();
        let mut water = WaterRender::new(&changes);
        water.revision = Some(0); // force the bucket-routing path in `route`
        water.pending.clear();

        let chunks: Vec<_> = env.chunks().map(|(c, _)| c).collect();
        let (a, b) = (chunks[0], *chunks.last().unwrap());
        assert_ne!(a, b);
        // One batch: a bed change in region A (Terrain bucket) and a surface change in
        // region B (Water bucket). The Water-only filter dropped the Terrain bucket.
        changes.dispatch_chunks(UpdateType::Terrain, std::iter::once(a.convert_up()));
        changes.dispatch_chunks(UpdateType::Water, std::iter::once(b.convert_up()));

        water.route(env);
        assert!(
            water.pending.contains(&a),
            "bed change (Terrain bucket) must re-arm region A"
        );
        assert!(
            water.pending.contains(&b),
            "surface change (Water bucket) must re-arm region B"
        );
    }

    /// WATERVIS-1 review (MEDIUM): deferral must consult only the atlas the next draws
    /// actually bind. A staged-but-unselected field atlas must not defer the main pass
    /// once the overview overlay is installed, and a dry chunk must not allocate a
    /// 4 KiB staging copy.
    #[test]
    fn water_deferral_checks_only_the_selected_atlas_and_skips_dry_regions() {
        let mut water = WaterRender::new(&MapSubscribers::default());
        assert!(
            !water.selected_needs_upload(),
            "no atlas: nothing to defer"
        );

        let field = Arc::new(WaterFieldAtlas::new([64, 64], 32));
        field.stage([0, 0], vec![0; 32 * 32 * 4]);
        water.field = Some(field.clone());
        assert!(
            water.selected_needs_upload(),
            "a staged field atlas defers the main pass"
        );

        // The overview overlay draws bind coverage: an uploaded overview stops deferral
        // even while the field atlas still has pending regions.
        let (device, _queue) = engine::headless_test_device();
        let overview = Arc::new(WaterOverviewAtlas::new([64, 64], 8));
        overview.mark_uploaded_for_test(&device);
        water.overview = Some(overview);
        assert!(
            !water.selected_needs_upload(),
            "only the selected atlas defers the main pass"
        );
        assert!(
            field.needs_upload(),
            "the unselected field atlas stays pending"
        );
    }
}
