use super::frontage::FrontageRoads;
use crate::gui::zoning::{density_name, zone_cell_color, zone_color, zone_name, ZoningPreview};
use crate::rendering::building_models::{
    self, BuildingModels, ChunkBuildingSites, RenderedBuildingSites, RenderedModel, RenderedSite,
};
use crate::rendering::building_props::{
    self, ChunkProps, PropCounts, PropKinds, PropLayer, PropPick, PropPoint,
    OPTIONAL_PROP_DISTANCE_M, PROP_LOD_DISTANCES_M, PROP_SHADOW_CASCADES,
};
use crate::rendering::immediate::ImmediateDraw;
use crate::rendering::map_rendering::placeholder_color::placeholder_color;
use crate::rendering::service_mesh::{instance_dir, render_asset};
use crate::rendering::world_snapshot::TransitStopMarker;
use crate::rendering::MapRenderOptions;
use crate::rendering::{BUILDING_LOD2_DISTANCE, BUILDING_LOD_DISTANCE};
use crate::service_icon::ServiceIcon;
use common::{ChunkID_32, FastMap, FastSet};
use engine::earcut::earcut;
use engine::MeshBuilder;
use engine::{
    Drawable, FrameContext, GfxContext, InstancedMesh, InstancedMeshBuilder, LodSelect, Material,
    Mesh, MeshInstance, MeshVertex, MetallicRoughness, SpriteBatch, SpriteBatchBuilder, Tesselator,
};
use geom::{
    minmax, vec2, vec3, Camera, Circle, Color, Intersect, LinearColor, PolyLine3, Polygon, Radians,
    Shape, Vec2, Vec3, AABB, AABB3, OBB,
};
use itertools::{EitherOrBoth, Itertools};
use prototypes::{
    try_prototype, FreightStationPrototype, GoodsCompanyID, GoodsCompanyPrototype,
    GrowableCompanyID, GrowableCompanyPrototype, RenderAsset,
};
use simulation::map::{
    Building, BuildingKind, CanonicalPosition, Density, EligiblePaintCells, Environment,
    Intersection, LaneKind, Lanes, LotID, LotKind, Map, MapSubscriber, MapSubscribers,
    ProjectFilter, ProjectKind, PylonPosition, RemovedProps, RenderMap, Road, Roads,
    SubscriberChunkID, Turn, TurnKind, UpdateType, ZoneCell, ZoneGrid, ZoneKind, CROSSWALK_WIDTH,
    ROAD_Z_OFFSET, ZONE_CELL_SIZE,
};
use simulation::souls::growth::{check_growable_lot, GrowableLotError};
use slotmapd::Key;
use std::borrow::Cow;
use std::cell::RefCell;
use std::collections::hash_map::Entry;
use std::collections::BTreeMap;
use std::ops::{Mul, Neg, Range};
use std::path::Path;
use std::sync::Arc;
use std::time::{Duration, Instant};

#[path = "growable_mesh.rs"]
mod growable_mesh;

// A true result consumes the building before the legacy renderer.
fn append_profiled_building(mesh: &mut MeshBuilder<false>, building: &Building) -> bool {
    let Some(site) = building.development() else {
        return false;
    };
    if let Some(shell) = crate::gui::selectable::PreparedShell::new(building) {
        growable_mesh::append(mesh, &shell, site);
    }
    true
}

fn append_building_face(
    face: &[Vec3],
    color: LinearColor,
    vertices: &mut Vec<MeshVertex>,
    add_index: &mut dyn FnMut(u32),
) {
    let Some((start, &origin)) = face.iter().enumerate().min_by(|(_, a), (_, b)| {
        a.x.total_cmp(&b.x)
            .then_with(|| a.y.total_cmp(&b.y))
            .then_with(|| a.z.total_cmp(&b.z))
    }) else {
        return;
    };
    let ring = || face[start..].iter().chain(&face[..start]).copied();
    // Sum from the same vertex for every rotation. Reverse the boundary normal
    // to preserve the wall winding.
    let area_normal = ring()
        .zip(ring().cycle().skip(1))
        .map(|(a, b)| (b - origin).cross(a - origin))
        .sum::<Vec3>();
    let mut normal = unwrap_ret!(area_normal.try_normalize());
    if normal.z < 0.0 {
        normal = -normal;
    }
    let axis = if normal.x.abs() > 0.8 {
        Vec3::Y
    } else {
        Vec3::X
    };
    let u = unwrap_ret!(axis.cross(normal).try_normalize());
    let v = normal.cross(u);

    // Keep one projected point per mesh vertex so Earcut indices match.
    let mut projected = Vec::with_capacity(face.len());
    for &position in face {
        let offset = position - origin;
        projected.push(vec2(offset.dot(u), offset.dot(v)));

        vertices.push(MeshVertex {
            position: position.into(),
            normal,
            uv: [0.0; 2],
            color: color.into(),
            tangent: [0.0; 4],
            attrs: [0.0; 4],
        });
    }

    earcut(&projected, &[], |a, b, c| {
        add_index(a as u32);
        add_index(b as u32);
        add_index(c as u32);
    });
}

#[cfg(test)]
mod house_mesh_tests {
    use super::*;

    #[test]
    fn merged_house_roof_keeps_rendered_area_after_vertex_rotation() {
        // The merged roof face of the 30 m house at (131, 150), seed 1041579720.
        let mut face = [
            vec3(128.31593, 148.32973, 10.643467),
            vec3(128.31593, 150.95515, 10.643467),
            vec3(128.31593, 157.91232, 10.643467),
            vec3(134.558, 157.91232, 4.4014063),
            vec3(134.558, 151.47673, 4.4014063),
            vec3(129.86346, 146.7822, 9.095937),
        ];
        // This 45-degree roof face covers 57.2582 square metres in plan.
        let expected_area = 57.2582 * 2.0_f32.sqrt();
        for shift in 0..face.len() {
            let mut vertices = Vec::new();
            let mut indices = Vec::new();
            append_building_face(&face, LinearColor::WHITE, &mut vertices, &mut |index| {
                indices.push(index as usize);
            });
            let mut area = 0.0;
            for triangle in indices.chunks(3) {
                let [a, b, c] = [triangle[0], triangle[1], triangle[2]].map(|i| vertices[i]);
                let cross = (Vec3::from(b.position) - Vec3::from(a.position))
                    .cross(Vec3::from(c.position) - Vec3::from(a.position));
                assert!(a.normal.z > 0.0 && cross.dot(a.normal) >= 0.0);
                area += cross.mag() * 0.5;
            }
            assert!(
                (area - expected_area).abs() < 1e-3,
                "rotation {shift} rendered {area} square metres, expected {expected_area}"
            );
            face.rotate_left(1);
        }
    }
}

/// This is the main struct that handles the map rendering.
/// It is responsible for generating the meshes and sprites for the map
/// That is, the mostly static things (roads, intersections, lights, buildings).
pub struct MapMeshHandler {
    builders: MapBuilders,
    cache: FastMap<SubscriberChunkID, CachedObj>,
    staged: FastMap<SubscriberChunkID, CachedObj>,
    rendered_sites: RenderedBuildingSites,
    rebuilt_version: Option<u64>,
    zoning: ZoningMeshes,
    bus_stop_builder: SpriteBatchBuilder<false>,
    bus_stop_batch: Option<SpriteBatch>,
    bus_stop_revision: Option<u64>,
    /// The props the player removed that the cached cells were built without.
    removed: RemovedProps,
    tram_stop_builder: MeshBuilder<false>,
    tram_stop_mesh: Option<Mesh>,
}

type PropCell = (i32, i32);

#[derive(Clone, Default)]
struct CachedObj {
    road: Vec<Arc<Mesh>>,
    build: Vec<Arc<dyn Drawable>>,
    sites: Arc<ChunkBuildingSites>,
    /// The props the chunk places, and what the batches in `prop_cells` were built from.
    props: Arc<ChunkProps>,
    /// One batch set per prop cell, apart from `build`: a removed prop rebuilds its cell only.
    prop_cells: BTreeMap<PropCell, Arc<Vec<InstancedMesh>>>,
    lots: Option<Mesh>,
    arrows: Option<SpriteBatch>,
    /// Tram rails, wire and poles, one mesh per width tier. See `TRAM_LINE_SCALES`.
    tram: [Option<Arc<Mesh>>; TRAM_LINE_SCALES.len()],
}

impl CachedObj {
    fn is_empty(&self) -> bool {
        self.road.is_empty()
            && self.tram.iter().all(Option::is_none)
            && self.lots.is_none()
            && self.arrows.is_none()
            && self.build.is_empty()
            && self.prop_cells.is_empty()
    }
}

/// The instances of one prop model in a chunk, in square cells of `PROP_CELL_M`: a cell is one
/// batch, which is culled and given its LOD by its distance to the camera, so the optional props
/// of a cell are dropped once the cell is `OPTIONAL_PROP_DISTANCE_M` away and a prop is only
/// drawn at full detail when it is near, not when any prop of the 1 km chunk is.
struct PropBuilders {
    mesh: Mesh,
    /// The prop model's own bounds.
    local: AABB3,
    cells: BTreeMap<(i32, i32), CellBuilders>,
}

/// The props of a cell that stay drawn at any distance, and the optional ones.
struct CellBuilders {
    always: InstancedMeshBuilder<false>,
    optional: InstancedMeshBuilder<false>,
}

impl PropBuilders {
    /// The builder the prop at `pos` goes to.
    fn builder(&mut self, pos: Vec3, optional: bool) -> &mut InstancedMeshBuilder<false> {
        let mesh = &self.mesh;
        let cell = self
            .cells
            .entry(building_props::prop_cell(pos))
            .or_insert_with(|| {
                let batch = || {
                    InstancedMeshBuilder::new_ref(mesh)
                        .with_lod(LodSelect::Batch(PROP_LOD_DISTANCES_M.to_vec()))
                        .with_shadow_cascades(PROP_SHADOW_CASCADES)
                };
                CellBuilders {
                    always: batch(),
                    optional: batch().with_max_distance(OPTIONAL_PROP_DISTANCE_M),
                }
            });
        if optional {
            &mut cell.optional
        } else {
            &mut cell.always
        }
    }
}

struct MapBuilders {
    power_markers: SpriteBatchBuilder<false>,
    power_marker_heights: FastMap<BuildingKind, f32>,
    buildsprites: FastMap<BuildingKind, SpriteBatchBuilder<false>>,
    buildmeshes: FastMap<BuildingKind, InstancedMeshBuilder<false>>,
    /// The zoned lots' generated models: this chunk's instances by model, and the builders of
    /// the models loaded so far (a model is read when a chunk first places it).
    model_instances: FastMap<usize, Vec<MeshInstance>>,
    model_builders: FastMap<usize, LoadedBuildingModel>,
    /// One per prop model, `None` when its file did not load. This chunk's prop instances sit in
    /// the builders' cells, and what a hover needs to find them in `prop_picks`.
    prop_builders: Vec<Option<PropBuilders>>,
    prop_picks: Vec<PropPick>,
    prop_counts: PropCounts,
    houses_mesh: MeshBuilder<false>,
    zonemeshes: FastMap<BuildingKind, (MeshBuilder<false>, InstancedMeshBuilder<false>, bool)>,
    arrow_builder: SpriteBatchBuilder<false>,
    crosswalk_builder: MeshBuilder<false>,
    mesh_map: MeshBuilder<false>,
    mesh_lots: MeshBuilder<false>,
    tram_lines: [MeshBuilder<false>; TRAM_LINE_SCALES.len()],
}

/// Widths of tram rails, overhead wire and poles are multiplied by one of these. Every tier is
/// built once per chunk and `tram_line_tier` picks which one is drawn, so the lines never drop
/// below `TRAM_LINE_MIN_PIXELS` on screen without rebuilding anything when the camera moves.
const TRAM_LINE_SCALES: [f32; 5] = [1.0, 1.6, 2.6, 4.2, 6.8];
const TRAM_LINE_MIN_PIXELS: f32 = 1.6;
/// The thinnest tram line feature, the overhead wire.
const TRAM_LINE_BASE_WIDTH: f32 = 0.34;

fn tram_line_tier(cam: &Camera) -> usize {
    let fovy = cam.fovy.to_radians();
    let meters_per_pixel = 2.0 * (cam.dist / fovy.sin()) * (fovy * 0.5).tan() / cam.viewport_h;
    let wanted = TRAM_LINE_MIN_PIXELS * meters_per_pixel / TRAM_LINE_BASE_WIDTH;
    TRAM_LINE_SCALES
        .iter()
        .position(|&scale| scale >= wanted)
        .unwrap_or(TRAM_LINE_SCALES.len() - 1)
}

const ZONING_OVERVIEW_DISTANCE: f32 = 900.0;
const ZONING_FILL_LIFT: f32 = 0.20;
const ZONING_REBUILD_BUDGET: Duration = Duration::from_millis(2);
// Leave time for the last small chunk's tessellation and buffer uploads.
const ZONING_CHUNK_HEADROOM: Duration = Duration::from_millis(1);

type ZoningChunk = ChunkID_32;
type ZonedLot = (ZoneCell, Result<(), GrowableLotError>);

#[derive(Clone, PartialEq)]
struct ZoningPreviewMesh {
    fill: Option<ZoningPreviewFill>,
    outlines: Vec<LotOutline>,
}

#[derive(Clone, PartialEq)]
struct ZoningPreviewFill {
    tiles: Vec<AABB>,
    color: [f32; 4],
}

#[derive(Default)]
struct PreviewLots {
    outlines: Vec<LotOutline>,
    replaced: FastSet<LotID>,
}

#[derive(Clone, PartialEq)]
struct LotOutline {
    corners: [Vec2; 4],
    width: f32,
    color: [f32; 4],
}

#[derive(Clone)]
struct ZoningFrame {
    world: u64,
    grid: Arc<ZoneGrid>,
    view: ZoningView,
    preview: ZoningPreviewMesh,
    replaced_lots: FastSet<LotID>,
}

/// What the UI asked the renderer to draw this frame. A fresh request carries a
/// complete frame; a reuse request keeps drawing the retained frame while the
/// command queue blocks new ones. An absent request (no request at all) draws
/// nothing.
enum ZoningRequest {
    Fresh(ZoningFrame),
    Reuse,
}

/// Identifies the prepared snapshot a zoning frame was drawn for. A retained
/// frame is only reused while the prepared stamp still matches, so a world
/// replacement or a new snapshot never resurrects a stale overlay.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ZoningStamp {
    pub generation: u64,
    pub map_epoch: u64,
}

/// The last drawn zoning frame and the stamp it was drawn for. While a command
/// batch is in flight the UI cannot queue a fresh frame, so the renderer reuses
/// this one to keep painted areas stable. It is replaced by every fresh request
/// and cleared whenever reuse is not allowed.
#[derive(Default)]
struct ZoningRetention {
    frame: Option<Arc<ZoningFrame>>,
    stamp: Option<ZoningStamp>,
}

impl ZoningRetention {
    /// Pick the frame to draw and update the retention. Returns the frame to
    /// draw and whether it was reused. A fresh request is drawn and retained
    /// under the current stamp. A reuse request redraws the retained frame only
    /// while its stamp still matches; otherwise the retention is cleared. An
    /// absent request clears the retention and draws nothing.
    fn select(
        &mut self,
        request: Option<ZoningRequest>,
        stamp: Option<ZoningStamp>,
    ) -> Option<(Arc<ZoningFrame>, bool)> {
        match request {
            Some(ZoningRequest::Fresh(frame)) => {
                let frame = Arc::new(frame);
                self.frame = Some(frame.clone());
                self.stamp = stamp;
                Some((frame, false))
            }
            Some(ZoningRequest::Reuse) => match (&self.frame, self.stamp, stamp) {
                (Some(frame), Some(retained), Some(current)) if retained == current => {
                    Some((frame.clone(), true))
                }
                _ => {
                    self.frame = None;
                    self.stamp = None;
                    None
                }
            },
            None => {
                self.frame = None;
                self.stamp = None;
                None
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum ZoningMode {
    Overview,
    Coarse,
    Detail,
}

impl ZoningMode {
    fn new(distance: f32, detail: bool) -> Self {
        if distance >= ZONING_OVERVIEW_DISTANCE {
            Self::Overview
        } else if detail {
            Self::Detail
        } else {
            Self::Coarse
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
struct ZoningView {
    center: ZoningChunk,
    bounds: AABB,
    mode: ZoningMode,
}

impl ZoningView {
    fn new(center: Vec2, distance: f32, map_bounds: AABB, mode: ZoningMode) -> Self {
        let radius = Vec2::splat(distance * 1.5);
        let size = ZoningChunk::SIZE_F32;
        let bounds = AABB::new_ll_ur(
            ((center - radius) / size).floor() * size,
            ((center + radius) / size).ceil() * size,
        )
        .intersection(map_bounds);
        Self {
            center: ZoningChunk::new(center),
            bounds,
            mode,
        }
    }

    fn chunks(self) -> impl Iterator<Item = ZoningChunk> {
        zoning_tiles(self.bounds, ZoningChunk::SIZE_F32)
            .map(|(x, y)| ZoningChunk::new_i16(x as i16, y as i16))
    }
}

thread_local! {
    // UI systems have the simulation and pointer. The renderer consumes their latest request
    // on the same thread, where it has access to the GPU. No request means no zoning mesh.
    static ZONING_FRAME: RefCell<Option<ZoningRequest>> = const { RefCell::new(None) };
}

#[derive(Default)]
struct ZoningChunkState {
    cells: usize,
    grid_revision: u64,
    lot_revision: u64,
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
struct ZoningChunkRevision {
    grid: u64,
    lots: u64,
    map: u64,
}

struct ZoningChunkMesh {
    revision: ZoningChunkRevision,
    fill: Option<Arc<Mesh>>,
    lots: Option<Arc<Mesh>>,
    lot_ranges: Vec<(LotID, Range<u32>)>,
}

impl ZoningChunkMesh {
    fn visible_lots(&self, replaced: &FastSet<LotID>) -> Option<Arc<Mesh>> {
        let mesh = self.lots.as_ref()?;
        if replaced.is_empty() {
            return Some(mesh.clone());
        }
        let mut excluded = self
            .lot_ranges
            .iter()
            .filter(|(id, _)| replaced.contains(id))
            .map(|(_, range)| range.clone())
            .peekable();
        if excluded.peek().is_none() {
            return Some(mesh.clone());
        }

        // Restrict the cached index ranges while retaining the same GPU buffers.
        let mut mesh = (**mesh).clone();
        let (material, all) = mesh.lods[0].primitives[0].clone();
        mesh.lods[0].primitives = zoning_visible_ranges(all, excluded)
            .map(|range| (material, range))
            .collect();
        (!mesh.lods[0].primitives.is_empty()).then(|| Arc::new(mesh))
    }
}

fn zoning_visible_ranges(
    all: Range<u32>,
    excluded: impl Iterator<Item = Range<u32>>,
) -> impl Iterator<Item = Range<u32>> {
    let mut start = all.start;
    excluded
        .chain(std::iter::once(all.end..all.end))
        .filter_map(move |range| {
            let visible = start..range.start;
            start = range.end;
            (!visible.is_empty()).then_some(visible)
        })
}

struct ZoningMeshes {
    updates: MapSubscriber,
    world: Option<u64>,
    grid: Option<Arc<ZoneGrid>>,
    chunk_states: FastMap<ZoningChunk, ZoningChunkState>,
    map_revision: u64,
    view: Option<ZoningView>,
    visible: Vec<ZoningChunk>,
    /// Chunks touched by the latest zone-grid diff: the live paint of an
    /// in-progress stroke, rebuilt before farther cold chunks — and rebuilt
    /// even with a spent budget, so an extending stroke never loses its fill.
    stroke_dirty: FastSet<ZoningChunk>,
    chunks: FastMap<(ZoningChunk, ZoningMode), ZoningChunkMesh>,
    preview: Option<Arc<Mesh>>,
    preview_key: Option<ZoningPreviewMesh>,
    builder: MeshBuilder<false>,
    retention: ZoningRetention,
}

impl ZoningMeshes {
    fn draw(
        &mut self,
        map: &RenderMap,
        cam: &Camera,
        options: MapRenderOptions,
        ctx: &mut FrameContext<'_>,
    ) {
        let Some((frame, reused)) =
            self.retention.select(ZONING_FRAME.take(), options.zoning_stamp)
        else {
            return;
        };
        profiling::scope!("zoning_overlay");
        // The retained frame is shared through an Arc; a reuse only refreshes
        // the camera view.
        let view = if reused {
            // Keep the committed fills covering the viewport while the camera
            // moves during a batch. The preview is world-anchored, so only the
            // view bounds need the fresh camera.
            ZoningView::new(
                cam.pos.xy(),
                cam.dist,
                map.environment().bounds(),
                frame.view.mode,
            )
        } else {
            frame.view
        };
        let cleared = self.updates.take_cleared();
        let updated = self.updates.take_updated_chunks().next().is_some();
        if self.world != Some(frame.world) || cleared {
            self.world = Some(frame.world);
            self.grid = None;
            self.chunk_states.clear();
            self.chunks.clear();
            self.stroke_dirty.clear();
            self.preview_key = None;
        }
        if updated {
            // Subscriber locations are canonical positions. Long roads and building zones can
            // affect clipping or eligibility well beyond their subscriber chunk.
            self.map_revision = self.map_revision.wrapping_add(1);
            self.preview_key = None;
        }

        let grid_changed = !self
            .grid
            .as_ref()
            .is_some_and(|grid| Arc::ptr_eq(grid, &frame.grid));
        if grid_changed {
            update_zone_chunks(
                map,
                &mut self.chunk_states,
                self.grid.as_deref(),
                &frame.grid,
                &mut self.stroke_dirty,
            );
            self.grid = Some(frame.grid.clone());
        }

        if self.view != Some(view) || (grid_changed && view.mode == ZoningMode::Overview) {
            self.visible.clear();
            if view.mode == ZoningMode::Overview {
                self.visible
                    .extend(self.chunk_states.iter().filter_map(|(&chunk, state)| {
                        (state.cells != 0 && view.bounds.intersection(chunk.bbox()).area() > 0.0)
                            .then_some(chunk)
                    }));
            } else {
                self.visible.extend(view.chunks());
            }
            self.visible.sort_unstable_by_key(|chunk| {
                let dx = i32::from(chunk.0) - i32::from(view.center.0);
                let dy = i32::from(chunk.1) - i32::from(view.center.1);
                dx * dx + dy * dy
            });
            self.view = Some(view);
        }

        self.draw_chunks(map, &frame, view, ctx);
        self.draw_preview(map, &frame.preview, ctx);
    }

    fn draw_chunks(
        &mut self,
        map: &RenderMap,
        frame: &ZoningFrame,
        view: ZoningView,
        ctx: &mut FrameContext<'_>,
    ) {
        if frame.grid.cells().is_empty() {
            return;
        }
        profiling::scope!("zoning chunks");
        let rebuild_until = Instant::now() + ZONING_REBUILD_BUDGET - ZONING_CHUNK_HEADROOM;
        let mode = view.mode;
        let mut lots = Vec::new();
        for chunk in stroke_priority(&self.visible, &self.stroke_dirty) {
            let state = self.chunk_states.get(&chunk);
            let has_cells = state.is_some_and(|state| state.cells != 0);
            if mode == ZoningMode::Overview && !has_cells {
                continue;
            }
            let revision = ZoningChunkRevision {
                grid: state.map_or(0, |state| state.grid_revision),
                lots: if mode == ZoningMode::Overview {
                    0
                } else {
                    state.map_or(0, |state| state.lot_revision)
                },
                map: self.map_revision,
            };
            let key = (chunk, mode);
            // A stale chunk the latest diff touched rebuilds even with a spent
            // budget: its previous fill must not vanish for a frame (the
            // flicker the owner reported) and an erase/recolor must not linger
            // as a stale mesh. An untouched chunk never bypasses the budget —
            // it keeps its cell-safe cached fill or waits for the next frame.
            let action = zoning_chunk_action(
                Instant::now() < rebuild_until,
                revision,
                self.chunks.get(&key).map(|cached| &cached.revision),
                state.map_or(0, |state| state.grid_revision),
                &self.stroke_dirty,
                chunk,
            );
            let cached = match action {
                ZoningChunkAction::Skip => continue,
                ZoningChunkAction::DrawCached | ZoningChunkAction::DrawFillOnly => {
                    self.chunks.get_mut(&key).expect("a drawn cached mesh")
                }
                ZoningChunkAction::Rebuild => {
                    let rebuilt = build_zoning_chunk(
                        &mut self.builder,
                        map,
                        frame,
                        chunk,
                        revision,
                        has_cells,
                        mode,
                        ctx.gfx,
                    );
                    self.chunks.entry(key).insert_entry(rebuilt).into_mut()
                }
            };
            if let Some(fill) = &cached.fill {
                ctx.draw(fill.clone());
            }
            if action != ZoningChunkAction::DrawFillOnly {
                lots.extend(cached.visible_lots(&frame.replaced_lots));
            }
        }
        // A lot outline can extend into its neighbors' fills. Draw all marks last.
        if !lots.is_empty() {
            ctx.draw(lots);
        }
    }

    fn draw_preview(
        &mut self,
        map: &RenderMap,
        preview: &ZoningPreviewMesh,
        ctx: &mut FrameContext<'_>,
    ) {
        if self.preview_key.as_ref() != Some(preview) {
            self.builder.clear();
            if let Some(fill) = &preview.fill {
                for &tile in &fill.tiles {
                    add_zoning_tile(
                        map,
                        tile,
                        fill.color,
                        ZONING_FILL_LIFT + 0.04,
                        &mut self.builder,
                    );
                }
            }
            let mut tess = self.builder.mk_tess();
            for mark in &preview.outlines {
                draw_lot_outline(
                    map.environment(),
                    &mut tess,
                    mark.corners,
                    mark.width,
                    mark.color,
                );
            }
            self.preview = build_zoning_mesh(&mut self.builder, ctx.gfx).map(Arc::new);
            self.preview_key = Some(preview.clone());
        }
        if let Some(mesh) = &self.preview {
            ctx.draw(mesh.clone());
        }
    }
}

fn update_zone_chunks(
    map: &RenderMap,
    chunks: &mut FastMap<ZoningChunk, ZoningChunkState>,
    previous: Option<&ZoneGrid>,
    grid: &ZoneGrid,
    stroke: &mut FastSet<ZoningChunk>,
) {
    let Some(previous) = previous else {
        for &(x, y) in grid.cells().keys() {
            let chunk = ZoningChunk::new(zone_cell_center(x, y));
            chunks.entry(chunk).or_default().cells += 1;
        }
        return;
    };

    // The simulation exposes a global generation. Diff its sorted cells to recover exact
    // chunk revisions, including unzones and paints received while the tool was closed.
    let mut changed: FastMap<ZoningChunk, Vec<Vec2>> = FastMap::default();
    for change in previous
        .cells()
        .iter()
        .merge_join_by(grid.cells(), |a, b| a.0.cmp(b.0))
    {
        let ((x, y), delta) = match change {
            EitherOrBoth::Left((&key, _)) => (key, -1),
            EitherOrBoth::Right((&key, _)) => (key, 1),
            EitherOrBoth::Both((&key, old), (_, new)) if old != new => (key, 0),
            EitherOrBoth::Both(_, _) => continue,
        };
        let center = zone_cell_center(x, y);
        let chunk = ZoningChunk::new(center);
        let state = chunks.entry(chunk).or_default();
        state.cells = state
            .cells
            .checked_add_signed(delta)
            .expect("zone chunk cell count");
        state.grid_revision = grid.generation();
        changed.entry(chunk).or_default().push(center);
    }
    stroke.clear();
    stroke.extend(changed.keys().copied());

    // A lot is drawn in its center chunk, but its vote can use cells across the boundary.
    for (chunk, cells) in changed {
        for id in map
            .spatial_map()
            .query(chunk.bbox(), ProjectFilter::LOT)
            .filter_map(ProjectKind::to_lot)
        {
            let lot = &map.lots()[id];
            let owner = ZoningChunk::new(lot.shape.center());
            if owner != chunk && cells.iter().any(|&cell| lot.shape.contains(cell)) {
                chunks.entry(owner).or_default().lot_revision = grid.generation();
                stroke.insert(owner);
            }
        }
    }
}

fn zone_cell_center(x: i32, y: i32) -> Vec2 {
    (vec2(x as f32, y as f32) + Vec2::splat(0.5)) * ZONE_CELL_SIZE
}

/// What a visible chunk does on this frame. The rebuild budget caps how many
/// cold chunks rebuild per frame; the latest zone-grid diff is exempt, so an
/// extending stroke keeps its fill on every frame instead of flickering.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ZoningChunkAction {
    /// Build the chunk's mesh from the current grid this frame, even with a
    /// spent budget: the latest diff added cells there (coverage that must not
    /// blink) or erased/recolored them (a stale mesh would show erased cells
    /// or the old colour).
    Rebuild,
    /// Draw the cached mesh: it is current, or the chunk is untouched by the
    /// latest diff and its cells still match the grid, so its fill stays on
    /// screen without spending the budget.
    DrawCached,
    /// The cells still match, but a neighboring edit changed the lot vote.
    DrawFillOnly,
    /// Skip until the budget returns: the cached mesh is behind the grid in a
    /// way that may show stale content, and the chunk is not in the latest
    /// diff. Never promoted — a cold viewport must not rebuild at zero budget.
    Skip,
}

/// The rebuild + draw decision for one visible chunk, shared by the render
/// loop and its tests. `cached` is the revision of the chunk's built mesh (if
/// any); `state_grid_revision` is the grid revision of its latest diff.
fn zoning_chunk_action(
    budget_live: bool,
    revision: ZoningChunkRevision,
    cached: Option<&ZoningChunkRevision>,
    state_grid_revision: u64,
    stroke_dirty: &FastSet<ZoningChunk>,
    chunk: ZoningChunk,
) -> ZoningChunkAction {
    match cached {
        Some(cached) if *cached == revision => ZoningChunkAction::DrawCached,
        // Outstanding stroke work: the diff touched the chunk, so its mesh is
        // coverage or a correctness update, never a cold-chunk luxury.
        _ if budget_live || stroke_dirty.contains(&chunk) => ZoningChunkAction::Rebuild,
        // Untouched: keep the fill only while the cached mesh still matches
        // the chunk's cells; a mesh from before an unrebuilt diff could show
        // stale content, and the budget stays spent.
        Some(cached) if cached.grid == state_grid_revision && cached.lots != revision.lots => {
            ZoningChunkAction::DrawFillOnly
        }
        Some(cached) if cached.grid == state_grid_revision => ZoningChunkAction::DrawCached,
        _ => ZoningChunkAction::Skip,
    }
}

/// Rebuild order over the visible chunks: chunks touched by the latest zone-grid
/// diff first — they carry the live paint whose coverage must not blink while the
/// preview moves on — then the rest, each group keeping the distance order of
/// `visible`.
fn stroke_priority<'a>(
    visible: &'a [ZoningChunk],
    dirty: &'a FastSet<ZoningChunk>,
) -> impl Iterator<Item = ZoningChunk> + 'a {
    visible
        .iter()
        .copied()
        .filter(|chunk| dirty.contains(chunk))
        .chain(
            visible
                .iter()
                .copied()
                .filter(move |chunk| !dirty.contains(chunk)),
        )
}

fn build_zoning_chunk(
    builder: &mut MeshBuilder<false>,
    map: &RenderMap,
    frame: &ZoningFrame,
    chunk: ZoningChunk,
    revision: ZoningChunkRevision,
    has_cells: bool,
    mode: ZoningMode,
    gfx: &GfxContext,
) -> ZoningChunkMesh {
    profiling::scope!("build zoning chunk");
    builder.clear();
    if has_cells {
        build_painted_cells(map, &frame.grid, chunk, mode, builder);
    }

    let mut lot_ranges = Vec::new();
    if mode != ZoningMode::Overview {
        let mut tess = builder.mk_tess();
        for id in map
            .spatial_map()
            .query(chunk.bbox(), ProjectFilter::LOT)
            .filter_map(ProjectKind::to_lot)
        {
            let lot = &map.lots()[id];
            if ZoningChunk::new(lot.shape.center()) != chunk {
                continue;
            }
            let zoned = frame
                .grid
                .lot_zone(&lot.shape)
                .map(|zone| (zone, map.check_growable_lot(lot, zone)));
            if let Some((width, color)) = lot_outline(zoned, false) {
                let start = tess.indices.len() as u32;
                draw_lot_outline(
                    map.environment(),
                    &mut tess,
                    lot.shape.corners,
                    width,
                    color.into(),
                );
                let end = tess.indices.len() as u32;
                if start < end {
                    lot_ranges.push((id, start..end));
                }
            }
        }
    }
    // Both layers share one upload and retain their original blending order.
    let (fill, lots) = match (build_zoning_mesh(builder, gfx), lot_ranges.first()) {
        (Some(mut mesh), Some((_, indices))) if indices.start > 0 => {
            let mut fill = mesh.clone();
            fill.lods[0].primitives[0].1.end = indices.start;
            mesh.lods[0].primitives[0].1.start = indices.start;
            (Some(Arc::new(fill)), Some(Arc::new(mesh)))
        }
        (mesh, Some(_)) => (None, mesh.map(Arc::new)),
        (mesh, None) => (mesh.map(Arc::new), None),
    };
    ZoningChunkMesh {
        revision,
        fill,
        lots,
        lot_ranges,
    }
}

fn build_zoning_mesh(builder: &mut MeshBuilder<false>, gfx: &GfxContext) -> Option<Mesh> {
    let mut mesh = builder.build(gfx)?;
    mesh.skip_depth = true;
    Some(mesh)
}

impl super::MapRenderer {
    pub(crate) fn discard_zoning_preview() {
        ZONING_FRAME.take();
    }

    /// Keep drawing the retained zoning frame this frame without queuing a new
    /// one. Used while a command batch is in flight so the painted area does not
    /// blink; the renderer validates the stamp and clears the retention when it
    /// is no longer valid.
    pub(crate) fn reuse_zoning_overlay() {
        ZONING_FRAME.replace(Some(ZoningRequest::Reuse));
    }

    /// A blocked frame queues a reuse request before the HUD runs, and a
    /// toolbar click can close zoning after that while the stamp still matches.
    /// Drop the pending request when it is no longer valid to draw — the tool
    /// left zoning or the interaction ended — so the departed tool cannot draw
    /// the retained frame for one extra frame.
    pub(crate) fn discard_stale_zoning_request(uiw: &crate::uiworld::UiWorld) {
        if !uiw.read::<crate::gui::Tool>().shows_zoning() || !crate::session::world_interaction(uiw)
        {
            ZONING_FRAME.take();
        }
    }

    #[cfg(test)]
    /// PI-UX-ROADS-ZONES-3 test hook (render-only): whether a zoning overlay frame is
    /// queued for the renderer this frame.
    pub(crate) fn zoning_overlay_queued() -> bool {
        ZONING_FRAME.with(|frame| frame.borrow().is_some())
    }

    pub(crate) fn queue_zoning_overlay(
        map: &Map,
        grid: Arc<ZoneGrid>,
        world: u64,
        center: Vec2,
        distance: f32,
        stroke: ZoningPreview<'_>,
    ) -> Option<String> {
        let ZoningPreview {
            stamp,
            pointer,
            hover_radius,
            pitch,
            held,
        } = stroke;
        profiling::scope!("zoning_preview");
        let mode = ZoningMode::new(distance, pitch == ZONE_CELL_SIZE);
        let overview = mode == ZoningMode::Overview;
        let view = ZoningView::new(center, distance, map.environment().bounds(), mode);
        let fill = (!stamp.cells().is_empty()).then(|| ZoningPreviewFill {
            tiles: preview_tiles(stamp, mode),
            color: stamp
                .replacement()
                .map_or(LinearColor::new(0.96, 0.28, 0.28, 1.0), |zone| {
                    zone_cell_color(zone.kind, zone.density)
                })
                .a(if held { 0.66 } else { 0.50 })
                .into(),
        });
        let (lots, warning) = pointer.map_or_else(
            || (PreviewLots::default(), None),
            |pointer| preview_lots(map, &grid, stamp, pointer, hover_radius, overview),
        );
        ZONING_FRAME.replace(Some(ZoningRequest::Fresh(ZoningFrame {
            world,
            grid,
            view,
            preview: ZoningPreviewMesh {
                fill,
                outlines: lots.outlines,
            },
            replaced_lots: lots.replaced,
        })));
        warning
    }

    pub(crate) fn draw_zoned_lots(
        map: &Map,
        zones: &ZoneGrid,
        draw: &mut ImmediateDraw,
        center: Vec2,
        distance: f32,
    ) {
        if zones.cells().is_empty() {
            return;
        }
        for project in map
            .spatial_map()
            .query_around(center, distance * 1.5, ProjectFilter::LOT)
        {
            let ProjectKind::Lot(id) = project else {
                continue;
            };
            let lot = &map.lots()[id];
            if let Some(zone) = zones.lot_zone(&lot.shape) {
                draw.obb(lot.shape, lot.height + 0.32)
                    .color(zone_color(zone.kind).a(0.65));
            }
        }
    }
}

fn preview_lots(
    map: &Map,
    grid: &ZoneGrid,
    stamp: &EligiblePaintCells,
    pointer: Vec2,
    hover_radius: f32,
    overview: bool,
) -> (PreviewLots, Option<String>) {
    let hover = Circle::new(pointer, hover_radius);
    let affected = stamp
        .cells()
        .iter()
        .map(|&(x, y)| tile_bounds(x, y, ZONE_CELL_SIZE))
        .reduce(AABB::union);
    let pointer_bounds = if overview {
        AABB::new_ll_ur(pointer, pointer)
    } else {
        hover.bbox()
    };
    let lots_in = |bounds| map.spatial_map().query(bounds, ProjectFilter::LOT);
    let nearby = lots_in(pointer_bounds).filter(|&project| match project {
        ProjectKind::Lot(id) => {
            !affected.is_some_and(|area| area.intersects(&map.lots()[id].shape))
        }
        _ => false,
    });
    let mut marks = PreviewLots::default();
    let mut hovered = None;
    let mut blocked = None;
    let mut frontage = false;
    let mut eligible = false;
    for project in affected.into_iter().flat_map(lots_in).chain(nearby) {
        let ProjectKind::Lot(id) = project else {
            continue;
        };
        let lot = &map.lots()[id];
        let under_pointer = lot.shape.contains(pointer);
        let near_brush = !overview && lot.shape.intersects(&hover);
        let intersects_paint = affected.is_some_and(|area| area.intersects(&lot.shape));
        if !intersects_paint && !under_pointer && !near_brush {
            continue;
        }
        let before = grid.lot_zone(&lot.shape);
        let (touched, zone) = if intersects_paint {
            grid.lot_zone_after_prepared_paint(&lot.shape, stamp)
        } else {
            (false, before)
        };
        let zoned = zone
            .filter(|_| touched || under_pointer)
            .map(|zone| (zone, check_growable_lot(map, lot, zone).map(|_| ())));
        if touched {
            frontage |= map.get(lot.parent).is_some();
            eligible |= zoned.is_some_and(|(_, status)| status.is_ok());
            if blocked.is_none() {
                blocked = zoned.filter(|(_, status)| status.is_err());
            }
        }
        if under_pointer && hovered.is_none() {
            hovered = zoned.filter(|(_, status)| status.is_err());
        }
        if !overview && (zone != before || zone.is_none()) {
            if before.is_some() {
                marks.replaced.insert(id);
            }
            if let Some((width, color)) = lot_outline(zoned, near_brush) {
                marks.outlines.push(LotOutline {
                    corners: lot.shape.corners,
                    width,
                    color: color.into(),
                });
            }
        }
    }
    let warning = hovered.map(lot_warning).or_else(|| {
        if stamp.replacement().is_none() || stamp.cells().is_empty() || eligible {
            return None;
        }
        if let Some(blocked) = blocked {
            return Some(lot_warning(blocked));
        }
        Some(if frontage {
            "Cover at least half of a roadside lot to zone it".into()
        } else {
            "Zones need road frontage to grow".into()
        })
    });
    (marks, warning)
}

fn lot_warning((zone, status): ZonedLot) -> String {
    match status.expect_err("only blocked lots produce warnings") {
        GrowableLotError::MissingLot => "Lot is no longer available".into(),
        GrowableLotError::MissingRoad => "Lot needs road frontage to grow".into(),
        GrowableLotError::UnsupportedDensity => "Mixed Use requires Medium or High density".into(),
        GrowableLotError::MixedUseDisabled => "Mixed Use development is unavailable".into(),
        GrowableLotError::Wet => "Lot must be dry to grow".into(),
        GrowableLotError::InfeasibleGrade => "Lot grade is too steep to grow".into(),
        GrowableLotError::TooSmall => format!(
            "Lot too small for {} {}",
            density_name(zone.density),
            zone_name(zone.kind),
        ),
        GrowableLotError::Obstructed => "Lot is obstructed".into(),
        GrowableLotError::MissingPrototype => "No growable for this zone and density".into(),
        GrowableLotError::LandDenied(_) => "This lot requires editable land and access".into(),
    }
}

fn lot_outline(zone: Option<ZonedLot>, near_brush: bool) -> Option<(f32, LinearColor)> {
    match zone {
        None => near_brush.then_some((0.3, LinearColor::gray(0.6).a(0.45))),
        Some((_, Ok(()))) => Some((0.35, LinearColor::new(0.05, 0.05, 0.05, 0.45))),
        Some((_, Err(GrowableLotError::MissingRoad))) => {
            Some((0.9, LinearColor::new(1.0, 0.22, 0.36, 0.95)))
        }
        Some((_, Err(_))) => Some((0.9, LinearColor::new(1.0, 0.55, 0.10, 0.95))),
    }
}

fn draw_lot_outline(
    terrain: &Environment,
    tess: &mut Tesselator<'_>,
    corners: [Vec2; 4],
    width: f32,
    color: [f32; 4],
) {
    let mut points = [Vec3::ZERO; 25];
    let mut len = 0;
    for i in 0..4 {
        let from = corners[i];
        let to = corners[(i + 1) % 4];
        let steps = ((to - from).mag() / ZONE_CELL_SIZE).ceil().clamp(1.0, 6.0) as usize;
        for step in 0..steps {
            let xy = from + (to - from) * (step as f32 / steps as f32);
            let Some(height) = terrain.true_height(xy) else {
                return;
            };
            points[len] = xy.z(height + ROAD_Z_OFFSET * 0.85);
            len += 1;
        }
    }
    points[len] = points[0];
    let [r, g, b, a] = color;
    tess.set_color(LinearColor::new(r, g, b, a));
    tess.draw_polyline(&points[..=len], width, true);
}

fn density_inset(density: Density) -> f32 {
    match density {
        Density::Low => 1.2,
        Density::Medium => 0.5,
        Density::High => 0.1,
    }
}

fn zoning_tiles(bounds: AABB, pitch: f32) -> impl Iterator<Item = (i32, i32)> {
    let min = (bounds.ll / pitch).floor();
    let max = (bounds.ur / pitch).ceil();
    (min.x as i32..max.x as i32)
        .flat_map(move |x| (min.y as i32..max.y as i32).map(move |y| (x, y)))
}

fn tile_bounds(x: i32, y: i32, pitch: f32) -> AABB {
    AABB::new_ll_size(vec2(x as f32, y as f32) * pitch, Vec2::splat(pitch))
}

fn inset_tile(tile: AABB, inset: f32) -> AABB {
    AABB::new_ll_ur(tile.ll + Vec2::splat(inset), tile.ur - Vec2::splat(inset))
}

fn uniform_block(zones: &ZoneGrid, x: i32, y: i32, zone: ZoneCell) -> bool {
    [(x, y), (x + 1, y), (x, y + 1), (x + 1, y + 1)]
        .iter()
        .all(|key| zones.cells().get(key) == Some(&zone))
}

fn preview_tiles(stamp: &EligiblePaintCells, mode: ZoningMode) -> Vec<AABB> {
    let cells = stamp.cells();
    let density = stamp
        .replacement()
        .map_or(Density::Low, |zone| zone.density);
    let inset = if mode == ZoningMode::Overview {
        0.0
    } else {
        density_inset(density)
    };
    cells
        .iter()
        .filter_map(|&(x, y)| {
            if mode == ZoningMode::Coarse {
                let (left, bottom) = (x & !1, y & !1);
                if [
                    (left, bottom),
                    (left + 1, bottom),
                    (left, bottom + 1),
                    (left + 1, bottom + 1),
                ]
                .iter()
                .all(|key| cells.binary_search(key).is_ok())
                {
                    return ((x, y) == (left, bottom)).then(|| {
                        inset_tile(
                            tile_bounds(left / 2, bottom / 2, 2.0 * ZONE_CELL_SIZE),
                            inset,
                        )
                    });
                }
            }
            Some(inset_tile(tile_bounds(x, y, ZONE_CELL_SIZE), inset))
        })
        .collect()
}

fn build_painted_cells(
    map: &RenderMap,
    grid: &ZoneGrid,
    chunk: ZoningChunk,
    mode: ZoningMode,
    mesh: &mut MeshBuilder<false>,
) {
    let min = chunk.corner() / ZONE_CELL_SIZE;
    let side = (ZoningChunk::SIZE_F32 / ZONE_CELL_SIZE) as i32;
    let (min_x, min_y) = (min.x as i32, min.y as i32);
    for x in min_x..min_x + side {
        for (&(x, y), &zone) in grid.cells().range((x, min_y)..(x, min_y + side)) {
            let color = zone_cell_color(zone.kind, zone.density).a(0.88);
            let tile = painted_tile(grid, mode, x, y, zone);
            add_zoning_tile(map, tile, color.into(), ZONING_FILL_LIFT, mesh);
        }
    }
}

fn painted_tile(grid: &ZoneGrid, mode: ZoningMode, x: i32, y: i32, zone: ZoneCell) -> AABB {
    let tile = tile_bounds(x, y, ZONE_CELL_SIZE);
    let inset = density_inset(zone.density);
    if mode == ZoningMode::Overview {
        // Shared XY boundaries are sampled at exactly the same positions in overview.
        tile
    } else if mode == ZoningMode::Coarse && uniform_block(grid, x & !1, y & !1, zone) {
        // Keep the terrain samples at 8 m pitch even inside a visually solid 16 m tile.
        let block = inset_tile(
            tile_bounds(x.div_euclid(2), y.div_euclid(2), 2.0 * ZONE_CELL_SIZE),
            inset,
        );
        tile.intersection(block)
    } else {
        inset_tile(tile, inset)
    }
}

fn add_zoning_tile(
    map: &RenderMap,
    tile: AABB,
    color: [f32; 4],
    lift: f32,
    mesh: &mut MeshBuilder<false>,
) {
    let roads = ProjectFilter::ROAD | ProjectFilter::INTER;
    if map.spatial_map().query(tile, roads).next().is_some() {
        // Trim at the road footprint on slopes too, where terrain and road heights can diverge.
        let size = tile.size();
        if size.x.max(size.y) <= 2.0 {
            return;
        }
        let center = tile.center();
        for (ll, ur) in [
            (tile.ll, center),
            (vec2(center.x, tile.ll.y), vec2(tile.ur.x, center.y)),
            (vec2(tile.ll.x, center.y), vec2(center.x, tile.ur.y)),
            (center, tile.ur),
        ] {
            add_zoning_tile(map, AABB::new_ll_ur(ll, ur), color, lift, mesh);
        }
        return;
    }

    // Use the same 8 m terrain sampling for coarse preview tiles and committed cells.
    for (x, y) in zoning_tiles(tile, ZONE_CELL_SIZE) {
        let part = tile.intersection(tile_bounds(x, y, ZONE_CELL_SIZE));
        let [ll, lr, ur, ul] = [
            part.ll,
            vec2(part.ur.x, part.ll.y),
            part.ur,
            vec2(part.ll.x, part.ur.y),
        ];
        let bounds = map.environment().bounds();
        let sample = |p: Vec2| {
            map.environment()
                .true_height(p.min(bounds.ur - Vec2::splat(0.01)))
        };
        let [Some(hll), Some(hlr), Some(hur), Some(hul)] = [ll, lr, ur, ul].map(sample) else {
            continue;
        };
        mesh.extend(
            None,
            &[(ll, hll), (lr, hlr), (ur, hur), (ul, hul)].map(|(p, height)| MeshVertex {
                position: p.z(height + lift).into(),
                color,
                ..Default::default()
            }),
            &[0, 1, 3, 1, 2, 3],
        );
    }
}

#[cfg(test)]
mod zoning_tests {
    use super::*;

    /// Consume the thread-local zoning request, returning the fresh frame.
    fn take_fresh() -> ZoningFrame {
        match ZONING_FRAME.take().unwrap() {
            ZoningRequest::Fresh(frame) => frame,
            ZoningRequest::Reuse => panic!("expected a fresh zoning request"),
        }
    }

    fn frame(world: u64) -> ZoningFrame {
        ZoningFrame {
            world,
            grid: Arc::new(ZoneGrid::default()),
            view: ZoningView::new(
                Vec2::splat(64.0),
                300.0,
                AABB::new_ll_ur(Vec2::ZERO, Vec2::splat(2048.0)),
                ZoningMode::Coarse,
            ),
            preview: ZoningPreviewMesh {
                fill: None,
                outlines: Vec::new(),
            },
            replaced_lots: FastSet::default(),
        }
    }

    const STAMP_A: ZoningStamp = ZoningStamp {
        generation: 1,
        map_epoch: 1,
    };
    const STAMP_B: ZoningStamp = ZoningStamp {
        generation: 2,
        map_epoch: 1,
    };

    /// A fresh request is drawn and retained; while the stamp still matches a
    /// reuse request redraws the retained frame instead of drawing nothing.
    #[test]
    fn zoning_retention_reuses_last_frame_while_stamp_matches() {
        let mut retention = ZoningRetention::default();
        let (drawn, reused) = retention
            .select(Some(ZoningRequest::Fresh(frame(1))), Some(STAMP_A))
            .unwrap();
        assert_eq!(drawn.world, 1);
        assert!(!reused);
        let (drawn, reused) = retention
            .select(Some(ZoningRequest::Reuse), Some(STAMP_A))
            .unwrap();
        assert_eq!(drawn.world, 1);
        assert!(reused);
    }

    /// A new snapshot must not resurrect the previous world's overlay, and the
    /// retention is cleared so later reuse cannot draw the stale frame either.
    #[test]
    fn zoning_retention_clears_when_stamp_changes() {
        let mut retention = ZoningRetention::default();
        retention.select(Some(ZoningRequest::Fresh(frame(1))), Some(STAMP_A));
        assert!(retention
            .select(Some(ZoningRequest::Reuse), Some(STAMP_B))
            .is_none());
        assert!(retention
            .select(Some(ZoningRequest::Reuse), Some(STAMP_A))
            .is_none());
    }

    /// An absent request (tool inactive, discarded, or not drawn) draws nothing
    /// and clears the retention.
    #[test]
    fn zoning_retention_cleared_by_absent_request() {
        let mut retention = ZoningRetention::default();
        retention.select(Some(ZoningRequest::Fresh(frame(1))), Some(STAMP_A));
        assert!(retention.select(None, Some(STAMP_A)).is_none());
        assert!(retention
            .select(Some(ZoningRequest::Reuse), Some(STAMP_A))
            .is_none());
    }

    /// A newer fresh request replaces the retained frame.
    #[test]
    fn zoning_retention_fresh_request_replaces_retained_frame() {
        let mut retention = ZoningRetention::default();
        retention.select(Some(ZoningRequest::Fresh(frame(1))), Some(STAMP_A));
        let (drawn, reused) = retention
            .select(Some(ZoningRequest::Fresh(frame(2))), Some(STAMP_A))
            .unwrap();
        assert_eq!(drawn.world, 2);
        assert!(!reused);
        let (drawn, _) = retention
            .select(Some(ZoningRequest::Reuse), Some(STAMP_A))
            .unwrap();
        assert_eq!(drawn.world, 2);
    }

    /// The blocked-input path queues a reuse request the renderer consumes once.
    #[test]
    fn reuse_request_is_queued_for_the_renderer() {
        ZONING_FRAME.take();
        super::super::MapRenderer::reuse_zoning_overlay();
        assert!(matches!(
            ZONING_FRAME.take(),
            Some(ZoningRequest::Reuse)
        ));
        assert!(ZONING_FRAME.take().is_none());
    }

    /// Closing the tool after a blocked frame queued reuse must drop the pending
    /// request immediately before rendering: the departed tool must not draw the
    /// retained frame for one extra frame, even while the stamp still matches.
    #[test]
    fn closing_tool_after_queued_reuse_discards_request() {
        let run = DragRun::new();
        ZONING_FRAME.take();
        super::super::MapRenderer::reuse_zoning_overlay();

        // The request is still valid: the tool is zoning and interaction lives.
        super::super::MapRenderer::discard_stale_zoning_request(&run.uiw);
        assert!(matches!(
            ZONING_FRAME.take(),
            Some(ZoningRequest::Reuse)
        ));

        // Closing the tool drops the pending request even though the stamp matches.
        *run.uiw.write::<Tool>() = Tool::Hand;
        super::super::MapRenderer::discard_stale_zoning_request(&run.uiw);
        assert!(ZONING_FRAME.take().is_none());
    }

    // --- State-level drag through an in-flight command batch -----------------

    use crate::gui::zoning::{zoning, ZoningState};
    use crate::gui::Tool;
    use crate::inputmap::{InputAction, InputMap};
    use crate::rendering::OrbitCamera;
    use crate::session::SessionState;
    use crate::uiworld::{SaveLoadState, UiWorld};

    /// The single-cell paint area a radius-zero brush stamps at `cell`, matching
    /// `paint_area` in the zoning UI.
    fn brush_cell_area(cell: Vec2) -> OBB {
        OBB::new(
            (cell + Vec2::splat(0.5)) * ZONE_CELL_SIZE,
            Vec2::X,
            ZONE_CELL_SIZE,
            ZONE_CELL_SIZE,
        )
    }

    fn paintable_cells(sim: &simulation::Simulation, area: &OBB) -> Vec<(i32, i32)> {
        let map = sim.map();
        ZoneGrid::eligible_paint_stroke(&map, std::slice::from_ref(area), Some(ZoneKind::Residential), Density::Low)
            .unwrap()
            .cells()
            .to_vec()
    }

    /// One presented frame: the frame the selector picked (None draws an empty
    /// layer) and the zoning commands the UI queued this frame.
    struct Presented {
        frame: Option<Arc<ZoningFrame>>,
        commands: Vec<simulation::world_command::WorldCommand>,
    }

    impl Presented {
        /// The cells this frame covers: committed grid cells plus preview tiles.
        /// A missing request counts as an empty layer.
        fn cells(&self) -> Vec<(i32, i32)> {
            let mut cells: Vec<(i32, i32)> = self
                .frame
                .iter()
                .flat_map(|frame| frame.grid.cells().keys().copied())
                .collect();
            if let Some(fill) = self.frame.as_ref().and_then(|frame| frame.preview.fill.as_ref()) {
                cells.extend(fill.tiles.iter().map(|tile| {
                    (
                        (tile.ll.x / ZONE_CELL_SIZE) as i32,
                        (tile.ll.y / ZONE_CELL_SIZE) as i32,
                    )
                }));
            }
            cells.sort_unstable();
            cells.dedup();
            cells
        }
    }

    /// State-level replay of a zoning drag: every presented frame goes through
    /// the production dispatch gate (`zoning_display_reuse`) and the production
    /// frame selector (`ZoningRetention::select`).
    struct DragRun {
        sim: simulation::Simulation,
        uiw: UiWorld,
        retention: ZoningRetention,
        stamp: ZoningStamp,
    }

    impl DragRun {
        fn new() -> Self {
            scenarios::ensure_repo_root_cwd();
            crate::init::init();
            let ctx = scenarios::ScenarioCtx::new(simulation::SimulationOptions {
                terrain_size: 4,
                ..simulation::SimulationOptions::LEGACY
            });
            let mut uiw = UiWorld::with_defaults();
            let mut camera = geom::Camera::new(geom::vec3(1500.0, 1500.0, 0.0), 1280.0, 720.0);
            camera.dist = 600.0; // below ZONING_OVERVIEW_DISTANCE: detail mode
            uiw.insert(OrbitCamera::from_camera(camera));
            *uiw.write::<Tool>() = Tool::Zoning;
            uiw.write::<ZoningState>().start_detail_brush();
            let generation = uiw.read::<SessionState>().generation;
            Self {
                sim: ctx.sim,
                uiw,
                retention: ZoningRetention::default(),
                stamp: ZoningStamp {
                    generation,
                    map_epoch: 1,
                },
            }
        }

        /// A frame with authoring allowed: the zoning UI runs and queues a fresh
        /// request; the frame selector consumes it.
        fn presented(&mut self, fresh_press: bool, at: Vec2) -> Presented {
            self.uiw.write::<SaveLoadState>().authoring_blocked = false;
            let mut input = self.uiw.write::<InputMap>();
            let was_left = input.act.contains(&InputAction::Select);
            input.just_act.clear();
            input.act.clear();
            input.act.insert(InputAction::Select);
            if !was_left || fresh_press {
                input.just_act.insert(InputAction::Select);
            }
            input.screen = vec2(640.0, 360.0);
            input.unprojected = Some(geom::vec3(at.x, at.y, 0.0));
            drop(input);
            zoning(&self.sim, &self.uiw);
            let commands = self.uiw.commands().as_ref().to_vec();
            *self.uiw.commands() = Default::default();
            Presented {
                frame: self
                    .retention
                    .select(ZONING_FRAME.take(), Some(self.stamp))
                    .map(|(frame, _)| frame),
                commands,
            }
        }

        /// An erase frame (right button): same gate and selector, `kind: None`.
        fn presented_erase(&mut self, _fresh_press: bool, at: Vec2) -> Presented {
            self.uiw.write::<SaveLoadState>().authoring_blocked = false;
            let mut input = self.uiw.write::<InputMap>();
            input.act.clear();
            input.just_act.clear();
            input.secondary_held = true;
            input.screen = vec2(640.0, 360.0);
            input.unprojected = Some(geom::vec3(at.x, at.y, 0.0));
            drop(input);
            zoning(&self.sim, &self.uiw);
            let commands = self.uiw.commands().as_ref().to_vec();
            *self.uiw.commands() = Default::default();
            Presented {
                frame: self
                    .retention
                    .select(ZONING_FRAME.take(), Some(self.stamp))
                    .map(|(frame, _)| frame),
                commands,
            }
        }

        /// Release every button so the next press starts a fresh stroke.
        fn release(&mut self) -> Presented {
            self.uiw.write::<SaveLoadState>().authoring_blocked = false;
            let mut input = self.uiw.write::<InputMap>();
            input.act.clear();
            input.just_act.clear();
            input.secondary_held = false;
            input.screen = vec2(640.0, 360.0);
            input.unprojected = Some(geom::vec3(8.0, 8.0, 0.0));
            drop(input);
            zoning(&self.sim, &self.uiw);
            let commands = self.uiw.commands().as_ref().to_vec();
            *self.uiw.commands() = Default::default();
            Presented {
                frame: self
                    .retention
                    .select(ZONING_FRAME.take(), Some(self.stamp))
                    .map(|(frame, _)| frame),
                commands,
            }
        }

        /// A live frame while a command batch blocks authoring: input is
        /// deferred, the production dispatch branch (`blocked_frame_zoning_reuse`,
        /// the same function the game loop calls) decides whether the retained
        /// frame keeps drawing. `at` samples pointer motion while blocked — the
        /// display must not redispatch input, advance the brush or queue commands.
        fn blocked(&mut self, at: Vec2) -> Presented {
            self.uiw.write::<SaveLoadState>().authoring_blocked = true;
            let mut input = self.uiw.write::<InputMap>();
            input.act.clear();
            input.act.insert(InputAction::Select);
            input.just_act.clear();
            input.screen = vec2(640.0, 360.0);
            input.unprojected = Some(geom::vec3(at.x, at.y, 0.0));
            drop(input);
            crate::game_loop::blocked_frame_zoning_reuse(&self.uiw, true);
            Presented {
                frame: self
                    .retention
                    .select(ZONING_FRAME.take(), Some(self.stamp))
                    .map(|(frame, _)| frame),
                commands: self.uiw.commands().as_ref().to_vec(),
            }
        }

        fn apply(&mut self, commands: &[simulation::world_command::WorldCommand]) {
            self.sim.apply_commands(commands.iter());
        }
    }

    /// A drag through an in-flight batch must keep the union of committed zones
    /// and preview stable across consecutive frames: the blocked frame redraws
    /// the retained frame instead of dropping the whole zoning layer. Run twice,
    /// with the press acknowledged before or after the blocked sample.
    #[test]
    fn zoning_drag_survives_in_flight_frame() {
        use simulation::world_command::WorldCommand;
        let cell_p = Vec2::splat(120.0);
        let cell_a = Vec2::splat(187.0);
        let cell_b = Vec2::new(188.0, 187.0);
        let centre = |cell: Vec2| (cell + Vec2::splat(0.5)) * ZONE_CELL_SIZE;
        for a_applied_first in [false, true] {
            let mut run = DragRun::new();
            // A distant pre-existing zone P, far from the drag.
            run.apply(&[WorldCommand::ZonePaint {
                area: brush_cell_area(cell_p),
                kind: Some(ZoneKind::Residential),
                density: Density::Low,
            }]);
            let p = run.sim.read::<ZoneGrid>().cells().keys().copied().collect::<Vec<_>>();
            assert_eq!(p.len(), 1, "the pre-existing zone P is painted");

            // Frame 1: press at A while authoring is allowed.
            let f1 = run.presented(true, centre(cell_a));
            assert_eq!(f1.commands.len(), 1, "the press stamps exactly one cell");
            assert!(matches!(
                &f1.commands[0],
                WorldCommand::ZonePaint {
                    kind: Some(ZoneKind::Residential),
                    density: Density::Low,
                    ..
                }
            ));
            let a = paintable_cells(&run.sim, &brush_cell_area(cell_a));
            assert_eq!(a, [(187, 187)], "anchor: the radius-zero area is one cell");
            let mut union_pa = p.clone();
            union_pa.extend(a.iter().copied());
            union_pa.sort_unstable();
            union_pa.dedup();
            assert_eq!(f1.cells(), union_pa, "frame 1 draws P plus the A preview");

            // The batch is sealed. A may land before or after the next sample.
            if a_applied_first {
                run.apply(&f1.commands);
            }

            // Frame 2: a blocked live frame with motion toward B. The display
            // must not blink, redispatch or advance the brush.
            let f2 = run.blocked(centre(cell_b));
            assert!(f2.commands.is_empty(), "a blocked frame must not queue commands");
            assert_eq!(
                run.uiw.read::<ZoningState>().test_cursor(),
                Some(cell_a),
                "the brush cursor must not advance while blocked"
            );
            assert_eq!(f2.cells(), union_pa, "the blocked frame still draws P plus A");

            if !a_applied_first {
                run.apply(&f1.commands);
            }

            // Frame 3: acknowledged; the drag moves to the adjacent cell B.
            let f3 = run.presented(false, centre(cell_b));
            let b = paintable_cells(&run.sim, &brush_cell_area(cell_b));
            assert_eq!(b, [(188, 187)], "anchor: B is the adjacent cell");
            assert_eq!(f3.commands.len(), 1, "only the B segment is queued, no duplicate");
            let mut union_pab = union_pa;
            union_pab.extend(b.iter().copied());
            union_pab.sort_unstable();
            union_pab.dedup();
            assert_eq!(f3.cells(), union_pab, "frame 3 draws P, A and the B preview");
        }
    }

    /// Retention must not outlive its validity at state level: erased cells
    /// never ghost back, an expired stamp draws nothing, and leaving the tool
    /// leaves no coverage behind.
    #[test]
    fn zoning_reuse_expires() {
        use simulation::world_command::WorldCommand;
        let centre = |cell: Vec2| (cell + Vec2::splat(0.5)) * ZONE_CELL_SIZE;
        let cell_x = Vec2::splat(200.0);
        let cell_y = Vec2::new(201.0, 200.0);
        let cell_z = Vec2::new(200.0, 201.0);

        // Paint a drag across X and Y, then erase it with a right-button drag.
        let mut run = DragRun::new();
        let paint = run.presented(true, centre(cell_x));
        let paint_move = run.presented(false, centre(cell_y));
        run.release();
        let mut commands = paint.commands;
        commands.extend(paint_move.commands);
        run.apply(&commands);
        let grid = run.sim.read::<ZoneGrid>();
        assert!(grid.cells().contains_key(&(200, 200)), "X painted");
        assert!(grid.cells().contains_key(&(201, 200)), "Y painted");
        drop(grid);

        let erase = run.presented_erase(true, centre(cell_x));
        assert!(matches!(
            erase.commands.as_slice(),
            [WorldCommand::ZonePaint { kind: None, .. }]
        ));
        let erase_move = run.presented_erase(false, centre(cell_y));
        run.release();
        let mut commands = erase.commands;
        commands.extend(erase_move.commands);
        run.apply(&commands);
        let grid = run.sim.read::<ZoneGrid>();
        assert!(grid.cells().is_empty(), "the erase removed both cells");
        drop(grid);

        // A fresh paint at Z after the erase ack: only Z is covered, and the
        // blocked frame that follows redraws exactly that frame.
        let fresh = run.presented(true, centre(cell_z));
        assert_eq!(fresh.commands.len(), 1);
        assert_eq!(fresh.cells(), [(200, 201)], "no ghost of the erased cells");
        let blocked = run.blocked(centre(cell_z));
        assert_eq!(blocked.cells(), [(200, 201)], "the blocked frame keeps Z only");

        // An expired stamp (map epoch change) clears the retention instead of
        // drawing stale coverage, and the old stamp cannot revive it.
        let foreign = ZoningStamp {
            generation: run.stamp.generation,
            map_epoch: run.stamp.map_epoch + 1,
        };
        assert!(run
            .retention
            .select(Some(ZoningRequest::Reuse), Some(foreign))
            .is_none());
        assert!(run
            .retention
            .select(Some(ZoningRequest::Reuse), Some(run.stamp))
            .is_none());

        // The probe above emptied retention. Seed a visible preview again so
        // the exit assertion tests a live retention leaving, not an empty one.
        let cell_w = Vec2::new(202.0, 200.0);
        let seeded = run.presented(true, centre(cell_w));
        assert!(!seeded.cells().is_empty(), "the seed paints a visible preview");
        assert!(run
            .retention
            .select(Some(ZoningRequest::Reuse), Some(run.stamp))
            .is_some());

        // Leaving the tool draws nothing, stale or not.
        *run.uiw.write::<Tool>() = Tool::Hand;
        assert!(run.blocked(centre(cell_w)).frame.is_none());
    }

    /// A rejected stroke still queues its frame (grid only): the empty stamp
    /// never resurrects coverage, and a blocked frame afterwards redraws the
    /// grid-only frame.
    #[test]
    fn zoning_rejected_stroke_draws_grid_only() {
        let mut run = DragRun::new();
        let bounds = run.sim.map().environment().bounds();
        let lake_cell = ((bounds.ll + bounds.ur) * 0.5 / ZONE_CELL_SIZE).floor();
        let lake_centre = (lake_cell + Vec2::splat(0.5)) * ZONE_CELL_SIZE;
        let height = run.sim.map().environment().height(lake_centre).unwrap();
        run.sim
            .fill_lake(
                &geom::Polygon::centered_rect(lake_centre, 24.0, 24.0),
                (height * 10.0).ceil() as i16 + 1,
                4.0,
            )
            .unwrap();
        let eligible = ZoneGrid::eligible_paint_stroke(
            &run.sim.map(),
            std::slice::from_ref(&brush_cell_area(lake_cell)),
            Some(ZoneKind::Residential),
            Density::Low,
        );
        assert!(
            eligible.as_ref().map_or(true, |stamp| stamp.cells().is_empty()),
            "anchor: the lake cell is not paintable"
        );

        // Seed committed coverage away from the lake so the rejection is tested
        // against a live layer with an unchanged generation, not an empty one.
        let seed = Vec2::splat(120.0);
        let seeded = run.presented(true, (seed + Vec2::splat(0.5)) * ZONE_CELL_SIZE);
        let seed_cells = paintable_cells(&run.sim, &brush_cell_area(seed));
        assert_eq!(seeded.cells(), seed_cells, "the seed paints one cell");
        run.apply(&seeded.commands);

        let rejected = run.presented(true, lake_centre);
        assert_eq!(rejected.commands.len(), 1, "the command is still queued");
        assert_eq!(
            rejected.cells(),
            seed_cells,
            "a rejected stroke draws the committed seed only"
        );
        let blocked = run.blocked(lake_centre);
        assert!(blocked.frame.is_some(), "the grid-only frame is retained");
        assert_eq!(blocked.cells(), seed_cells, "the blocked frame keeps the seed");
    }

    /// The chunk carrying the live stroke is rebuilt before nearer cold chunks,
    /// and an erase advances the grid revision so a mesh cached before it is a
    /// miss — never drawn stale.
    #[test]
    fn zoning_dirty_chunk_keeps_coverage() {
        let centre = |cell: Vec2| (cell + Vec2::splat(0.5)) * ZONE_CELL_SIZE;
        let cell_a = Vec2::splat(187.0);
        let cell_b = Vec2::new(188.0, 187.0);
        let chunk_a = ZoningChunk::new(centre(cell_a));
        let chunk_b = ZoningChunk::new(centre(cell_b));
        assert_ne!(chunk_a, chunk_b, "the stroke crosses a chunk boundary");

        let view = ZoningView::new(
            centre(cell_a),
            600.0,
            AABB::new_ll_ur(Vec2::ZERO, Vec2::splat(2048.0)),
            ZoningMode::Detail,
        );
        let mut visible: Vec<ZoningChunk> = view.chunks().collect();
        visible.sort_unstable_by_key(|chunk| {
            let dx = i32::from(chunk.0) - i32::from(view.center.0);
            let dy = i32::from(chunk.1) - i32::from(view.center.1);
            dx * dx + dy * dy
        });
        let dirty: FastSet<ZoningChunk> = [chunk_b].into_iter().collect();
        let order: Vec<ZoningChunk> = stroke_priority(&visible, &dirty).collect();
        assert_eq!(order.len(), visible.len(), "nothing dropped or duplicated");
        let pos_b = order.iter().position(|c| *c == chunk_b).unwrap();
        let pos_a = order
            .iter()
            .position(|c| *c == chunk_a)
            .expect("the centre chunk is visible");
        assert!(
            pos_b < pos_a,
            "the stroke chunk is rebuilt before the nearer cold chunk"
        );

        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let ctx = scenarios::ScenarioCtx::new(simulation::SimulationOptions {
            terrain_size: 4,
            ..simulation::SimulationOptions::LEGACY
        });
        let sim = ctx.sim;
        let map = sim.map();
        let mut grid = ZoneGrid::default();
        grid.paint_on_map(
            &map,
            &brush_cell_area(cell_a),
            Some(ZoneKind::Residential),
            Density::Low,
        )
        .unwrap();
        let mut chunks = FastMap::default();
        let mut stroke = FastSet::default();
        update_zone_chunks(
            &map.render_snapshot(),
            &mut chunks,
            None,
            &grid,
            &mut stroke,
        );
        assert_eq!(chunks[&chunk_a].cells, 1);

        let previous = grid.clone();
        grid.paint_on_map(&map, &brush_cell_area(cell_a), None, Density::Low)
            .unwrap();
        let cached_revision = chunks[&chunk_a].grid_revision;
        update_zone_chunks(
            &map.render_snapshot(),
            &mut chunks,
            Some(&previous),
            &grid,
            &mut stroke,
        );
        assert_eq!(stroke, [chunk_a].into_iter().collect(), "the erase marks the chunk dirty");
        assert_eq!(chunks[&chunk_a].cells, 0);
        assert_ne!(
            chunks[&chunk_a].grid_revision,
            cached_revision,
            "the erase advanced the revision: a mesh cached before it is a miss"
        );
    }

    /// HOTFIX-G-f2: the production rebuild + draw decision across consecutive
    /// zero-budget revisions while a stroke extends. Every frame the extending
    /// chunk rebuilds and every painted cell is covered by the drawn mesh — no
    /// frame without the chunk, no frame one addition behind (the flicker the
    /// owner reported). An erase or recolor rebuilds instead of keeping a
    /// stale mesh, and an untouched chunk is never promoted: it keeps its
    /// cell-safe cached fill or waits for the budget, so a cold viewport never
    /// rebuilds at zero budget.
    #[test]
    fn zero_budget_stroke_coverage_holds_on_every_revision() {
        let mut map = Map::default();
        assert!(map.install_environment(Environment::new(1, 1)));
        // Five cells of one run inside chunk (1, 0): 32 m chunks, 8 m cells.
        let cells = [
            vec2(5.0, 1.0),
            vec2(6.0, 1.0),
            vec2(7.0, 1.0),
            vec2(5.0, 2.0),
            vec2(6.0, 2.0),
        ];
        let chunk = ZoningChunk::new(vec2(48.0, 16.0));
        assert!(
            cells
                .iter()
                .all(|&cell| ZoningChunk::new((cell + Vec2::splat(0.5)) * ZONE_CELL_SIZE) == chunk),
            "the whole stroke extends one chunk"
        );

        let mut grid = ZoneGrid::default();
        let mut states = FastMap::default();
        let mut stroke = FastSet::default();
        update_zone_chunks(&map.render_snapshot(), &mut states, None, &grid, &mut stroke);
        // The revision of the mesh drawn last frame; None = no mesh yet.
        let mut built: Option<ZoningChunkRevision> = None;
        let decide = |stroke: &FastSet<ZoningChunk>,
                      states: &FastMap<ZoningChunk, ZoningChunkState>,
                      chunk: ZoningChunk,
                      built: Option<&ZoningChunkRevision>| {
            let state = &states[&chunk];
            let revision = ZoningChunkRevision {
                grid: state.grid_revision,
                lots: 0,
                map: 0,
            };
            zoning_chunk_action(
                false, // the rebuild deadline is in the past: zero budget
                revision,
                built,
                state.grid_revision,
                stroke,
                chunk,
            )
        };

        // Five consecutive revisions, one more cell each.
        for (frame, &cell) in cells.iter().enumerate() {
            let previous = grid.clone();
            grid.paint_on_map(
                &map,
                &brush_cell_area(cell),
                Some(ZoneKind::Residential),
                Density::Low,
            )
            .unwrap();
            update_zone_chunks(
                &map.render_snapshot(),
                &mut states,
                Some(&previous),
                &grid,
                &mut stroke,
            );
            let action = decide(&stroke, &states, chunk, built.as_ref());
            assert_ne!(
                action,
                ZoningChunkAction::Skip,
                "frame {}: the extending stroke chunk must not vanish for a frame",
                frame + 1
            );
            // The decision's coverage: a rebuild draws the current grid, a
            // cached draw only what its mesh was built with.
            let covered = match action {
                ZoningChunkAction::Rebuild => states[&chunk].grid_revision,
                ZoningChunkAction::DrawCached | ZoningChunkAction::DrawFillOnly => {
                    built.expect("a cached mesh").grid
                }
                ZoningChunkAction::Skip => unreachable!("asserted above"),
            };
            assert_eq!(
                covered,
                states[&chunk].grid_revision,
                "frame {}: the newest painted cell is not visibly covered",
                frame + 1
            );
            let state = &states[&chunk];
            assert_eq!(state.cells, frame + 1);
            built = Some(ZoningChunkRevision {
                grid: state.grid_revision,
                lots: 0,
                map: 0,
            });
        }

        // An erase revision: the cached mesh would show the erased cell.
        let previous = grid.clone();
        grid.paint_on_map(&map, &brush_cell_area(cells[4]), None, Density::Low)
            .unwrap();
        update_zone_chunks(
            &map.render_snapshot(),
            &mut states,
            Some(&previous),
            &grid,
            &mut stroke,
        );
        assert_eq!(
            decide(&stroke, &states, chunk, built.as_ref()),
            ZoningChunkAction::Rebuild,
            "an erase must not keep a mesh showing the erased cell"
        );

        // A recolor revision: the cached mesh would keep the old colour.
        let previous = grid.clone();
        grid.paint_on_map(
            &map,
            &brush_cell_area(cells[4]),
            Some(ZoneKind::Industrial),
            Density::Low,
        )
        .unwrap();
        update_zone_chunks(
            &map.render_snapshot(),
            &mut states,
            Some(&previous),
            &grid,
            &mut stroke,
        );
        assert_eq!(
            decide(&stroke, &states, chunk, built.as_ref()),
            ZoningChunkAction::Rebuild,
            "a recolor must not keep the stale colour"
        );

        // An untouched chunk whose mesh predates an unrebuilt diff: the stale
        // mesh may show wrong content, and the chunk is not promoted — the
        // budget stays spent so a cold viewport never rebuilds at zero budget.
        let cold = ZoningChunk::new(vec2(112.0, 112.0));
        let stale = ZoningChunkRevision {
            grid: 3,
            lots: 0,
            map: 0,
        };
        assert_eq!(
            zoning_chunk_action(
                false,
                ZoningChunkRevision {
                    grid: 7,
                    lots: 0,
                    map: 0
                },
                Some(&stale),
                7,
                &stroke,
                cold
            ),
            ZoningChunkAction::Skip
        );
        // Cell-safe: the world moved (map revision) but the chunk's cells did
        // not — the fill stays on screen without spending the budget.
        assert_eq!(
            zoning_chunk_action(
                false,
                ZoningChunkRevision {
                    grid: 3,
                    lots: 0,
                    map: 5
                },
                Some(&stale),
                3,
                &stroke,
                cold
            ),
            ZoningChunkAction::DrawCached
        );
        // A fresh mesh simply draws its cache.
        assert_eq!(
            zoning_chunk_action(false, stale, Some(&stale), 3, &stroke, cold),
            ZoningChunkAction::DrawCached
        );
    }

    /// The diff tracker marks every chunk the latest diff changed — a fresh
    /// paint, a recolor and an erase alike — so each rebuilds on the stroke
    /// path even with a spent budget.
    #[test]
    fn zone_diff_marks_every_changed_chunk_on_the_stroke_path() {
        let mut map = Map::default();
        assert!(map.install_environment(Environment::new(1, 1)));
        let mut grid = ZoneGrid::default();
        let area_a = OBB::new(vec2(60.0, 4.0), Vec2::X, 8.0, 8.0);
        let chunk_a = ZoningChunk::new(area_a.center());
        let mut chunks = FastMap::default();
        let mut stroke = FastSet::default();
        update_zone_chunks(&map.render_snapshot(), &mut chunks, None, &grid, &mut stroke);
        assert!(stroke.is_empty(), "the first grid has no diff");

        let previous = grid.clone();
        grid.paint_on_map(&map, &area_a, Some(ZoneKind::Office), Density::Low)
            .unwrap();
        update_zone_chunks(
            &map.render_snapshot(),
            &mut chunks,
            Some(&previous),
            &grid,
            &mut stroke,
        );
        assert_eq!(stroke, [chunk_a].into_iter().collect());

        let previous = grid.clone();
        grid.paint_on_map(&map, &area_a, Some(ZoneKind::Residential), Density::Low)
            .unwrap();
        update_zone_chunks(
            &map.render_snapshot(),
            &mut chunks,
            Some(&previous),
            &grid,
            &mut stroke,
        );
        assert_eq!(
            stroke,
            [chunk_a].into_iter().collect(),
            "a recolor is a correctness update on the stroke path"
        );

        let previous = grid.clone();
        grid.paint_on_map(&map, &area_a, None, Density::Low).unwrap();
        update_zone_chunks(
            &map.render_snapshot(),
            &mut chunks,
            Some(&previous),
            &grid,
            &mut stroke,
        );
        assert_eq!(
            stroke,
            [chunk_a].into_iter().collect(),
            "an erase is a correctness update on the stroke path"
        );
    }

    #[test]
    fn u1_zoning_pan_reuses_an_overlapping_chunk() {
        let map = AABB::new_ll_ur(Vec2::ZERO, Vec2::splat(2048.0));
        let first = ZoningView::new(Vec2::splat(128.0), 300.0, map, ZoningMode::Coarse);
        let panned = ZoningView::new(vec2(256.0, 128.0), 300.0, map, ZoningMode::Coarse);
        assert!(first.bounds != panned.bounds);
        let keys = |view: ZoningView| {
            view.chunks()
                .map(|chunk| (chunk, view.mode))
                .collect::<FastSet<_>>()
        };
        let (first, panned) = (keys(first), keys(panned));
        assert!(first.intersection(&panned).count() > 0);
        assert!(panned.difference(&first).count() > 0);
    }

    #[test]
    fn w0_water_coarse_zoning_ghost_covers_every_prepared_cell() {
        let mut terrain = Environment::new(1, 1);
        terrain
            .fill_lake(
                &geom::Polygon::centered_rect(vec2(8.0, 8.0), 14.0, 14.0),
                50,
                1.0,
            )
            .unwrap();
        let mut map = Map::default();
        assert!(map.install_environment(terrain));
        let area = OBB::new(vec2(16.0, 8.0), Vec2::X, 32.0, 16.0);
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let mut sim = simulation::Simulation::new_authored_flat(1, 0).unwrap();
        *sim.write::<Map>() = map;
        for (kind, expected) in [(Some(ZoneKind::MixedUse), 4), (None, 8)] {
            let map = sim.map();
            let grid = sim.read::<ZoneGrid>();
            let stamp =
                ZoneGrid::eligible_paint_stroke(&map, &[area], kind, Density::Medium).unwrap();
            let vote = grid.lot_zone_after_prepared_paint(&area, &stamp);
            super::super::MapRenderer::queue_zoning_overlay(
                &map,
                Arc::new((*grid).clone()),
                1,
                Vec2::ZERO,
                300.0,
                ZoningPreview {
                    stamp: &stamp,
                    pointer: None,
                    hover_radius: 32.0,
                    pitch: 16.0,
                    held: true,
                },
            );
            let fill = take_fresh().preview.fill.unwrap();
            assert_eq!(stamp.cells().len(), expected);
            for x in 0..4 {
                for y in 0..2 {
                    assert_eq!(
                        fill.tiles
                            .iter()
                            .any(|tile| tile.contains(tile_bounds(x, y, 8.0).center())),
                        stamp.cells().contains(&(x, y)),
                    );
                }
            }
            drop(grid);
            drop(map);
            sim.apply_commands([&simulation::world_command::WorldCommand::ZonePaint {
                area,
                kind,
                density: Density::Medium,
            }]);
            let grid = sim.read::<ZoneGrid>();
            assert_eq!(grid.lot_zone(&area), vote.1);
            assert_eq!(grid.cells().len(), if kind.is_some() { 4 } else { 0 });
        }
    }

    #[test]
    fn u1_zoning_preview_covers_interpolated_stamps_without_filling_the_gap() {
        let paints = [
            OBB::new(vec2(24.0, 24.0), Vec2::X, 16.0, 16.0),
            OBB::new(vec2(40.0, 24.0), Vec2::X, 16.0, 16.0),
            OBB::new(vec2(40.0, 40.0), Vec2::X, 16.0, 16.0),
        ];
        let mut map = Map::default();
        assert!(map.install_environment(Environment::new(1, 1)));
        let stamp = ZoneGrid::eligible_paint_stroke(
            &map,
            &paints,
            Some(ZoneKind::Residential),
            Density::Low,
        )
        .unwrap();
        super::super::MapRenderer::queue_zoning_overlay(
            &map,
            Arc::new(ZoneGrid::default()),
            1,
            Vec2::ZERO,
            300.0,
            ZoningPreview {
                stamp: &stamp,
                pointer: None,
                hover_radius: 32.0,
                pitch: 16.0,
                held: true,
            },
        );
        let fill = take_fresh().preview.fill.unwrap();
        let covers = |point| fill.tiles.iter().any(|tile| tile.contains(point));
        assert!(covers(vec2(24.0, 24.0)), "first stamp is visible");
        assert!(covers(vec2(40.0, 24.0)));
        assert!(covers(vec2(40.0, 40.0)));
        assert!(!covers(vec2(24.0, 40.0)));
        assert_eq!(
            ZoneGrid::eligible_paint_stroke(&map, &[paints[0]; 2], None, Density::Low)
                .unwrap()
                .cells()
                .len(),
            4
        );
    }

    #[test]
    fn u1_zoning_paint_revises_only_changed_chunks() {
        let mut map = Map::default();
        assert!(map.install_environment(Environment::new(1, 1)));
        let mut grid = ZoneGrid::default();
        let left = OBB::new(vec2(60.0, 4.0), Vec2::X, 8.0, 8.0);
        let right = OBB::new(vec2(68.0, 4.0), Vec2::X, 8.0, 8.0);
        let left_chunk = ZoningChunk::new(left.center());
        let right_chunk = ZoningChunk::new(right.center());
        grid.paint_on_map(&map, &left, Some(ZoneKind::Office), Density::Low)
            .unwrap();
        grid.paint_on_map(&map, &right, Some(ZoneKind::Office), Density::Low)
            .unwrap();
        let mut chunks = FastMap::default();
        let mut stroke = FastSet::default();
        update_zone_chunks(
            &map.render_snapshot(),
            &mut chunks,
            None,
            &grid,
            &mut stroke,
        );

        let previous = grid.clone();
        grid.paint_on_map(&map, &left, Some(ZoneKind::Office), Density::High)
            .unwrap();
        grid.paint_on_map(&map, &right, Some(ZoneKind::Office), Density::Low)
            .unwrap();
        update_zone_chunks(
            &map.render_snapshot(),
            &mut chunks,
            Some(&previous),
            &grid,
            &mut stroke,
        );
        assert_eq!(chunks[&left_chunk].grid_revision, grid.generation());
        assert_eq!(chunks[&left_chunk].cells, 1);
        assert_eq!(chunks[&right_chunk].grid_revision, 0);

        let previous = grid.clone();
        grid.paint_on_map(&map, &left, None, Density::Low).unwrap();
        update_zone_chunks(
            &map.render_snapshot(),
            &mut chunks,
            Some(&previous),
            &grid,
            &mut stroke,
        );
        assert_eq!(chunks[&left_chunk].grid_revision, grid.generation());
        assert_eq!(chunks[&left_chunk].cells, 0);
        assert_eq!(chunks[&right_chunk].grid_revision, 0);
    }

    #[test]
    fn u1_zoning_prospective_marks_exclude_committed_lot_indices() {
        assert_eq!(
            zoning_visible_ranges(0..60, [12..24, 24..36, 48..60].into_iter()).collect::<Vec<_>>(),
            [0..12, 36..48]
        );
        assert_eq!(zoning_visible_ranges(0..24, [0..24].into_iter()).count(), 0);
    }

    #[test]
    fn u1_zoning_cross_chunk_lot_and_erase_preview() {
        use simulation::map::{LanePatternBuilder, LotLayout, MapProject};

        let mut map = Map::default();
        assert!(map.install_environment(Environment::new(1, 1)));
        map.set_lot_layout(LotLayout::Uniform);
        let ground = |y| {
            let point = vec2(49.0, y);
            MapProject::ground(point.z(map.environment().height(point).unwrap()))
        };
        let (from, to) = (ground(16.0), ground(176.0));
        let (_, road) = map
            .make_connection(from, to, None, &LanePatternBuilder::new().build())
            .unwrap();
        let area = OBB::new(vec2(60.0, 52.0), Vec2::X, 8.0, 8.0);
        let lot = map
            .lots()
            .values()
            .find(|lot| lot.parent == road && lot.shape.contains(area.center()))
            .expect("the road provides frontage across the chunk boundary");
        let owner = ZoningChunk::new(lot.shape.center());
        let painted = ZoningChunk::new(area.center());
        assert_ne!(painted, owner);

        let mut grid = ZoneGrid::default();
        grid.paint_on_map(&map, &lot.shape, Some(ZoneKind::Commercial), Density::High)
            .unwrap();
        assert!(grid.lot_zone(&lot.shape).is_some());
        let stamp =
            ZoneGrid::eligible_paint_stroke(&map, &[lot.shape], None, Density::High).unwrap();
        let (preview, _) = preview_lots(&map, &grid, &stamp, lot.shape.center(), 2.0, false);
        assert!(preview.replaced.contains(&lot.id));
        assert_eq!(preview.outlines.len(), 1);
        assert_eq!(preview.outlines[0].width, 0.3);

        // Leave the lot one vote away from losing its outline. Keep the
        // cross-boundary cell for the last erase and leave other fill visible.
        let cells = grid.cells().keys().copied().collect::<Vec<_>>();
        for (x, y) in cells {
            let center = zone_cell_center(x, y);
            if area.contains(center) {
                continue;
            }
            let mut next = grid.clone();
            next.paint_on_map(&map, &OBB::new(center, Vec2::X, 8., 8.), None, Density::Low)
                .unwrap();
            if next.lot_zone(&lot.shape).is_none() {
                break;
            }
            grid = next;
        }
        assert!(grid.lot_zone(&lot.shape).is_some());
        let mut chunks = FastMap::default();
        let mut stroke = FastSet::default();
        update_zone_chunks(
            &map.render_snapshot(),
            &mut chunks,
            None,
            &grid,
            &mut stroke,
        );
        let previous = grid.clone();
        grid.paint_on_map(&map, &area, None, Density::Low).unwrap();
        update_zone_chunks(
            &map.render_snapshot(),
            &mut chunks,
            Some(&previous),
            &grid,
            &mut stroke,
        );
        assert_eq!(chunks[&painted].grid_revision, grid.generation());
        assert_eq!(chunks[&owner].lot_revision, grid.generation());
        assert_eq!(chunks[&owner].grid_revision, 0);
        assert!(grid.lot_zone(&lot.shape).is_none());
        assert!(!grid.cells().is_empty());
        let cached = ZoningChunkRevision::default();
        let current = ZoningChunkRevision {
            lots: chunks[&owner].lot_revision,
            ..cached
        };
        let draw = |dirty| zoning_chunk_action(false, current, Some(&cached), 0, dirty, owner);
        assert_eq!(draw(&stroke), ZoningChunkAction::Rebuild);
        // After another stroke the owner may no longer be dirty.
        assert_eq!(draw(&FastSet::default()), ZoningChunkAction::DrawFillOnly);
    }

    #[test]
    fn u1_zoning_outlines_distinguish_blocked_lots_from_hover_halos() {
        let zone = ZoneCell {
            kind: ZoneKind::Industrial,
            density: Density::High,
        };
        assert!(lot_outline(None, false).is_none());
        assert_eq!(lot_outline(None, true).unwrap().0, 0.3);
        assert_eq!(lot_outline(Some((zone, Ok(()))), false).unwrap().0, 0.35);
        let (width, amber) =
            lot_outline(Some((zone, Err(GrowableLotError::TooSmall))), false).unwrap();
        let (_, rose) =
            lot_outline(Some((zone, Err(GrowableLotError::MissingRoad))), false).unwrap();
        assert_eq!(width, 0.9);
        assert_eq!(amber.g, 0.55);
        assert!(rose.g < amber.g);
        assert_eq!(
            lot_warning((zone, Err(GrowableLotError::TooSmall))),
            "Lot too small for High Industrial"
        );
    }

    #[test]
    fn u1_zoning_tiles_share_edges_in_overview_and_uniform_coarse_blocks() {
        let zone = ZoneCell {
            kind: ZoneKind::Residential,
            density: Density::Low,
        };
        let mut grid = ZoneGrid::default();
        let mut map = Map::default();
        assert!(map.install_environment(Environment::new(1, 1)));
        grid.paint_on_map(
            &map,
            &OBB::new(Vec2::splat(8.0), Vec2::X, 16.0, 16.0),
            Some(zone.kind),
            zone.density,
        )
        .unwrap();
        let coarse = ZoningMode::Coarse;
        let detail = ZoningMode::Detail;
        let overview = ZoningMode::Overview;
        for key in [coarse, overview] {
            assert_eq!(
                painted_tile(&grid, key, 0, 0, zone).ur.x,
                painted_tile(&grid, key, 1, 0, zone).ll.x
            );
        }
        assert_eq!(painted_tile(&grid, coarse, 0, 0, zone).ll.x, 1.2);
        assert_eq!(painted_tile(&grid, overview, 0, 0, zone).ll.x, 0.0);
        assert!(painted_tile(&grid, detail, 0, 0, zone).ur.x < 8.0);

        let cell = OBB::new(vec2(12.0, 4.0), Vec2::X, 8.0, 8.0);
        grid.paint_on_map(&map, &cell, Some(zone.kind), Density::High)
            .unwrap();
        assert!(painted_tile(&grid, coarse, 0, 0, zone).ur.x < 8.0);
    }
}

/// Sprite direction and size so that its top faces the top of the screen as closely as
/// the footprint allows at the default camera yaw.
fn upright_sprite([a, b]: [Vec2; 2]) -> (Vec2, (f32, f32)) {
    let screen_up = -Camera::new(Vec3::ZERO, 1.0, 1.0).yaw.vec2();
    let (up, across) = [(a, b), (-a, b), (b, a), (-b, a)]
        .into_iter()
        .max_by(|(p, _), (q, _)| {
            let p = p.normalize().dot(screen_up);
            p.total_cmp(&q.normalize().dot(screen_up))
        })
        .unwrap();
    let right = vec2(up.y, -up.x).normalize();
    (right, (across.mag(), up.mag()))
}

fn growable_company(id: GoodsCompanyID) -> Option<&'static GrowableCompanyPrototype> {
    try_prototype(GrowableCompanyID::from(id)).filter(|proto| proto.growable)
}

fn mesh_height(mesh: &Mesh) -> f32 {
    mesh.lods
        .iter()
        .map(|lod| lod.aabb3.ur.z)
        .fold(0.0, f32::max)
}

fn zone_exclusion_hull(building: &Building) -> Option<Polygon> {
    let mut hull = building
        .mesh
        .faces
        .iter()
        .flat_map(|x| x.0.iter())
        .map(|x| x.xy())
        .collect::<Polygon>()
        .convex_hull();
    hull.simplify();
    if hull.len() < 3 {
        return None;
    }
    hull.scale_from(hull.barycenter(), 1.8);
    Some(hull)
}

fn building_badge(descr: &GoodsCompanyPrototype) -> Option<ServiceIcon> {
    if growable_company(descr.id).is_some() {
        return None;
    }
    if descr.power_production.is_some() {
        return Some(ServiceIcon::Power);
    }
    if descr.zone.is_some() || !render_asset(descr).is_sprite() {
        return None;
    }
    ServiceIcon::for_company(descr).filter(|_| placeholder_color(descr.id).is_some())
}

#[cfg(test)]
mod service_badge_tests {
    use super::*;

    #[test]
    fn svcvis_zone_without_solid_mesh_does_not_exclude_filler() {
        use scenarios::builders::{fill_houses, grid_city};
        use scenarios::ScenarioCtx;
        use simulation::SimulationOptions;

        let mut fixture = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        grid_city(&mut fixture, vec2(700.0, 700.0), 3, 3, 160.0);
        let home = fill_houses(&mut fixture, 1)[0];
        let mut building = fixture.sim.map().get(home).unwrap().clone();
        building.mesh.faces.clear();
        assert!(zone_exclusion_hull(&building).is_none());
    }

    #[test]
    fn svcvis_world_badges_include_mesh_and_zoned_power_sites() {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        for (name, expected) in [
            // Modelled services carry no roof badge; the mesh is the marker.
            ("fire-station", None),
            ("police-station", None),
            ("clinic", None),
            ("school", None),
            ("park", None),
            ("coal-power-plant", Some(ServiceIcon::Power)),
            ("solar-panel", Some(ServiceIcon::Power)),
            ("cereal-farm", None),
        ] {
            assert!(
                building_badge(GoodsCompanyID::new(name).prototype()) == expected,
                "wrong world badge for {name}",
            );
        }
    }
}

struct LoadedBuildingModel {
    builder: InstancedMeshBuilder<false>,
    props: Option<Vec<PropPoint>>,
    rendered: RenderedModel,
}

/// Loads the building model `index`: its mesh, and the props its file leaves to the renderer
/// (`building_props::props_of`). A file that does not load is logged
/// once and recorded in the index: its lots keep the simulation's massing. A model whose props
/// cannot all be drawn is drawn from its baked file instead, so its yard is never left empty.
fn load_model(
    gfx: &mut GfxContext,
    index: usize,
    prop_builders: &[Option<PropBuilders>],
) -> Option<LoadedBuildingModel> {
    use engine::meshload::load_mesh_with_properties;

    let models = BuildingModels::get();
    let model = models.model(index);
    let load =
        |gfx: &mut GfxContext, file: &str| load_mesh_with_properties(gfx, Path::new(file), false);
    let loaded = match load(gfx, &model.file) {
        Ok((mesh, cpu)) => {
            let drawable = |kind| matches!(prop_builders.get(kind), Some(Some(_)));
            match building_props::props_of(&cpu.gltf_doc, PropKinds::get(), drawable) {
                Ok(points) => Ok((mesh, cpu, points, false)),
                Err(reason) => {
                    log::error!(
                        "{}: {reason}; drawing it with its props baked in",
                        model.file
                    );
                    load(gfx, &model.baked_file()).map(|(mesh, cpu)| (mesh, cpu, None, true))
                }
            }
        }
        Err(error) => Err(error),
    };
    match loaded {
        Ok((mesh, cpu, props, baked)) => {
            let lod = LodSelect::Batch(vec![BUILDING_LOD_DISTANCE, BUILDING_LOD2_DISTANCE]);
            Some(LoadedBuildingModel {
                builder: InstancedMeshBuilder::new(mesh).with_lod(lod),
                props,
                rendered: RenderedModel {
                    baked,
                    pick_bounds: cpu.base_bounds(),
                },
            })
        }
        Err(error) => {
            if models.mark_failed(index) {
                log::error!("Failed to load building model {}: {error:?}", model.file);
            }
            None
        }
    }
}

/// Loads the prop models once, with the handler. A file that does not load is logged once; its
/// props are left out (and a building model that has some is drawn baked).
fn prewarm_props(gfx: &mut GfxContext) -> Vec<Option<PropBuilders>> {
    PropKinds::get()
        .files()
        .iter()
        .map(|file| match gfx.mesh(Path::new(file)) {
            Ok(mesh) => Some(PropBuilders {
                mesh: (*mesh).clone(),
                local: mesh.lods[0].aabb3,
                cells: BTreeMap::new(),
            }),
            Err(error) => {
                log::error!("Failed to load prop model {file}: {error:?}");
                None
            }
        })
        .collect()
}

/// The buildings a chunk draws: those whose canonical position is in it.
fn chunk_buildings<'a>(
    map: &'a RenderMap,
    chunk: SubscriberChunkID,
) -> impl Iterator<Item = &'a Building> {
    let buildings = map.buildings();
    map.spatial_map()
        .query(chunk.bbox(), ProjectFilter::BUILDING)
        .map(move |p| {
            if let ProjectKind::Building(b) = p {
                &buildings[b]
            } else {
                unreachable!()
            }
        })
        .filter(move |building| SubscriberChunkID::new(building.canonical_position()) == chunk)
}

impl MapMeshHandler {
    pub fn new(gfx: &mut GfxContext, changes: &MapSubscribers) -> Self {
        let arrow_builder = SpriteBatchBuilder::from_path(gfx, "assets/sprites/arrow_one_way.png");

        let mut buildsprites = FastMap::default();
        let mut buildmeshes = FastMap::default();
        let mut zonemeshes = FastMap::default();

        let mut roof_icons = FastMap::default();
        let mut power_marker_heights = FastMap::default();
        for descr in GoodsCompanyPrototype::iter() {
            let badge = building_badge(descr);
            let kind = BuildingKind::GoodsCompany(descr.id);
            if badge == Some(ServiceIcon::Power) {
                power_marker_heights.insert(kind, 0.0_f32);
            }
            if descr.zone.is_some() || growable_company(descr.id).is_some() {
                continue;
            }
            let asset = render_asset(descr);
            let RenderAsset::Sprite { path } = asset.as_ref() else {
                continue;
            };

            let sprite = if let Some(icon) = badge.filter(|icon| *icon != ServiceIcon::Power) {
                let texture = roof_icons.entry(icon).or_insert_with(|| icon.texture(gfx));
                SpriteBatchBuilder::new(texture, gfx)
            } else {
                SpriteBatchBuilder::new(&gfx.texture(path, "goods_company_tex"), gfx)
            };
            buildsprites.insert(kind, sprite);
        }

        for (asset, bkind) in GoodsCompanyPrototype::iter()
            .filter(|descr| growable_company(descr.id).is_none())
            .map(|descr| (render_asset(descr), BuildingKind::GoodsCompany(descr.id)))
            .chain(FreightStationPrototype::iter().map(|descr| {
                (
                    Cow::Borrowed(&descr.asset),
                    BuildingKind::RailFreightStation(descr.id),
                )
            }))
            .chain([(
                Cow::Owned(RenderAsset::Mesh {
                    path: "external_trading.glb".into(),
                }),
                BuildingKind::ExternalTrading,
            )])
        {
            let RenderAsset::Mesh { path } = asset.as_ref() else {
                continue;
            };
            let m = match gfx.mesh(path) {
                Ok(m) => m,
                Err(e) => {
                    log::error!("Failed to load mesh {}: {:?}", asset, e);
                    continue;
                }
            };

            if let Some(height) = power_marker_heights.get_mut(&bkind) {
                *height = mesh_height(&m);
            }
            buildmeshes.insert(
                bkind,
                InstancedMeshBuilder::new_ref(&m).with_lod(LodSelect::Batch(vec![
                    BUILDING_LOD_DISTANCE,
                    BUILDING_LOD2_DISTANCE,
                ])),
            );
        }

        for descr in GoodsCompanyPrototype::iter() {
            let Some(ref z) = descr.zone else { continue };
            let floor = &z.floor;
            let filler = &z.filler;

            let floor_tex = gfx.texture(floor, "zone_floor_tex");
            let floor_mat = gfx.register_material(Material::new(
                gfx,
                &floor_tex,
                MetallicRoughness {
                    metallic: 0.0,
                    roughness: 1.0,
                    tex: None,
                },
                None,
            ));
            let floor_mesh = MeshBuilder::new(floor_mat);

            let m = match gfx.mesh(filler.as_ref()) {
                Ok(m) => m,
                Err(e) => {
                    log::error!("Failed to load mesh for zone {}: {:?}", filler, e);
                    continue;
                }
            };

            let filler_mesh = InstancedMeshBuilder::new_ref(&m);

            let kind = BuildingKind::GoodsCompany(descr.id);
            if let Some(height) = power_marker_heights.get_mut(&kind) {
                *height = height.max(mesh_height(&m));
            }
            zonemeshes.insert(kind, (floor_mesh, filler_mesh, z.randomize_filler));
        }

        let crosswalk_tex = gfx.texture("assets/sprites/crosswalk.png", "crosswalk");
        let crosswalk_mat = gfx.register_material(Material::new(
            gfx,
            &crosswalk_tex,
            MetallicRoughness {
                metallic: 0.0,
                roughness: 1.0,
                tex: None,
            },
            None,
        ));
        let houses_mat = gfx.register_material(Material::new(
            gfx,
            &gfx.palette(),
            MetallicRoughness {
                metallic: 0.0,
                roughness: 1.0,
                tex: None,
            },
            None,
        ));
        let power_texture = ServiceIcon::Power.texture(gfx);
        let builders = MapBuilders {
            power_markers: SpriteBatchBuilder::new(&power_texture, gfx),
            power_marker_heights,
            arrow_builder,
            buildsprites,
            crosswalk_builder: MeshBuilder::new(crosswalk_mat),
            mesh_map: MeshBuilder::new(gfx.tess_material),
            houses_mesh: MeshBuilder::new(houses_mat),
            buildmeshes,
            model_instances: FastMap::default(),
            model_builders: FastMap::default(),
            prop_builders: prewarm_props(gfx),
            prop_picks: Vec::new(),
            prop_counts: PropCounts::default(),
            zonemeshes,
            mesh_lots: MeshBuilder::new(gfx.tess_material),
            tram_lines: std::array::from_fn(|_| MeshBuilder::new(gfx.tess_material)),
        };

        let bus_stop_texture = ServiceIcon::BusStop.texture(gfx);
        Self {
            builders,
            bus_stop_builder: SpriteBatchBuilder::new(&bus_stop_texture, gfx),
            bus_stop_batch: None,
            bus_stop_revision: None,
            removed: RemovedProps::default(),
            tram_stop_builder: MeshBuilder::new(gfx.tess_material),
            tram_stop_mesh: None,
            cache: Default::default(),
            staged: Default::default(),
            rendered_sites: Default::default(),
            rebuilt_version: None,
            zoning: ZoningMeshes {
                updates: changes.subscribe(
                    UpdateType::Road
                        | UpdateType::Building
                        | UpdateType::Terrain
                        | UpdateType::Land,
                ),
                world: None,
                grid: None,
                chunk_states: Default::default(),
                map_revision: 0,
                view: None,
                visible: Vec::new(),
                stroke_dirty: Default::default(),
                chunks: Default::default(),
                preview: None,
                preview_key: None,
                builder: MeshBuilder::new(gfx.tess_material),
                retention: ZoningRetention::default(),
            },
        }
    }

    pub(crate) fn draw_transit_stops(
        &mut self,
        stops: &[TransitStopMarker],
        revision: u64,
        ctx: &mut FrameContext<'_>,
    ) {
        if self.bus_stop_revision != Some(revision) {
            self.bus_stop_builder.clear();
            self.tram_stop_builder.clear();
            let dir = upright_sprite([Vec2::X, Vec2::Y]).0.z0();
            let mut tram = self.tram_stop_builder.mk_tess();
            for stop in stops {
                if stop.tram {
                    let top = stop.pos.up(3.2);
                    tram.set_color(LinearColor::gray(0.55));
                    tram.draw_stroke_full(stop.pos, top, Vec2::X, 0.18);
                    tram.draw_stroke_full(stop.pos, top, Vec2::Y, 0.18);
                    tram.set_color(crate::gui::road_options::TRAM_TRACK_COLOR);
                    tram.draw_stroke_full(top.up(-0.9), top.up(0.8), Vec2::X, 1.65);
                    tram.draw_stroke_full(top.up(-0.9), top.up(0.8), Vec2::Y, 1.65);
                } else {
                    self.bus_stop_builder.push(
                        stop.pos.up(1.2),
                        dir,
                        LinearColor::WHITE,
                        (12.0, 12.0),
                    );
                }
            }
            self.bus_stop_batch = self.bus_stop_builder.build(ctx.gfx);
            self.tram_stop_mesh = self.tram_stop_builder.build(ctx.gfx);
            self.bus_stop_revision = Some(revision);
        }
        if let Some(batch) = &self.bus_stop_batch {
            ctx.draw(batch.clone());
        }
        if let Some(mesh) = &self.tram_stop_mesh {
            ctx.draw(mesh.clone());
        }
    }

    /// The props every drawn chunk places, with the box of each: for hovering and removing a
    /// single prop. What is removed is not left out of them, see `ChunkProps`.
    pub(crate) fn chunk_props(&self) -> impl Iterator<Item = &Arc<ChunkProps>> + Clone + '_ {
        self.cache
            .values()
            .map(|cached| &cached.props)
            .filter(|props| !props.cells.is_empty())
    }

    /// Catches the drawn props up with the props the player removed: only the cells whose props
    /// changed are rebuilt, once each, in the drawn chunks and in the ones being staged (a staged
    /// chunk that still has the drawn one's props takes its cells). Returns how many were built.
    pub(crate) fn set_removed(&mut self, removed: &RemovedProps, gfx: &mut GfxContext) -> usize {
        if self.removed.is_same_set(removed) {
            return 0;
        }
        let before = std::mem::replace(&mut self.removed, removed.clone());
        let plan = building_props::plan_set_removed(
            self.cache
                .iter()
                .map(|(&key, cached)| (key, &*cached.props)),
            self.staged.iter().map(|(&key, staged)| {
                let shares = self
                    .cache
                    .get(&key)
                    .is_some_and(|cached| Arc::ptr_eq(&cached.props, &staged.props));
                (key, &*staged.props, shares)
            }),
            &before,
            removed,
        );
        for &(layer, key, cell) in &plan.builds {
            let chunks = match layer {
                PropLayer::Cache => &mut self.cache,
                PropLayer::Staged => &mut self.staged,
            };
            let Some(cached) = chunks.get_mut(&key) else {
                continue;
            };
            match self
                .builders
                .build_prop_cell(gfx, &cached.props, cell, removed)
            {
                Some(batches) => cached.prop_cells.insert(cell, batches),
                None => cached.prop_cells.remove(&cell),
            };
        }
        for key in plan.copies {
            if let (Some(cached), Some(staged)) = (self.cache.get(&key), self.staged.get_mut(&key))
            {
                staged.prop_cells = cached.prop_cells.clone();
            }
        }
        log::debug!(
            "removed props changed: {} prop cells rebuilt",
            plan.builds.len()
        );
        plan.builds.len()
    }

    /// What the drawn chunks made of their models' prop empties.
    #[allow(dead_code)] // Read by the prop render tests and the screenshots' log line.
    pub fn prop_counts(&self) -> PropCounts {
        let mut total = PropCounts::default();
        for cached in self.cache.values() {
            total += cached.props.counts;
        }
        total
    }

    /// Tag this frame's map snapshot for the automation barrier.
    pub fn set_map_version(&mut self, tick: u64) {
        self.rebuilt_version = Some(tick);
    }

    pub fn rebuilt_version(&self) -> Option<u64> {
        self.rebuilt_version
    }

    pub(super) fn stage_chunk(
        &mut self,
        map: &RenderMap,
        chunk: SubscriberChunkID,
        kinds: UpdateType,
        gfx: &mut GfxContext,
    ) {
        let cached = self
            .staged
            .entry(chunk)
            .or_insert_with(|| self.cache.get(&chunk).cloned().unwrap_or_default());
        if kinds.intersects(UpdateType::Road | UpdateType::RoadSupport) {
            profiling::scope!("build road chunk");
            let b = &mut self.builders;
            b.map_mesh(map, chunk);

            cached.road.clear();
            cached.road.reserve(2);

            if let Some(mesh) = b.mesh_map.build(gfx) {
                cached.road.push(Arc::new(mesh));
            }
            if let Some(mesh) = b.crosswalk_builder.build(gfx) {
                cached.road.push(Arc::new(mesh));
            }

            cached.lots = b.mesh_lots.build(gfx);
            for (slot, builder) in cached.tram.iter_mut().zip(&mut b.tram_lines) {
                *slot = builder.build(gfx).map(Arc::new);
            }
            cached.arrows = b.arrow_builder.build(gfx);
        }

        if kinds.contains(UpdateType::Building) {
            profiling::scope!("build building chunk");

            let b = &mut self.builders;
            let (buildings, sites) =
                stage_building_sites(map, BuildingModels::get(), chunk, |index| {
                    b.ensure_model(gfx, index)
                });
            b.buildings_mesh(map, &buildings, &sites);
            cached.sites = Arc::new(sites);

            cached.build.clear();
            cached.build.reserve(4);

            let mut buildmeshes = b
                .buildmeshes
                .values_mut()
                .flat_map(|x| x.build(gfx))
                .collect::<Vec<_>>();
            buildmeshes.extend(b.build_models(gfx));
            cached.props = Arc::new(ChunkProps::new(
                std::mem::take(&mut b.prop_picks),
                b.prop_counts,
            ));
            cached.prop_cells = cached
                .props
                .cells
                .keys()
                .filter_map(|&cell| {
                    let batches = b.build_prop_cell(gfx, &cached.props, cell, &self.removed)?;
                    Some((cell, batches))
                })
                .collect();

            if !buildmeshes.is_empty() {
                cached.build.push(Arc::new(buildmeshes));
            }

            if let Some(mesh) = b.houses_mesh.build(gfx) {
                cached.build.push(Arc::new(mesh));
            }

            // Sprites don't write depth, so they go after the placeholder boxes they sit on.
            let sprites = b
                .buildsprites
                .values_mut()
                .filter_map(|x| x.build(gfx))
                .chain(b.power_markers.build(gfx))
                .collect::<Vec<_>>();

            if !sprites.is_empty() {
                cached.build.push(Arc::new(sprites));
            }

            let zonemeshes = b
                .zonemeshes
                .values_mut()
                .flat_map(|(a, b, _)| a.build(gfx).zip(b.build(gfx)))
                .collect::<Vec<_>>();
            if !zonemeshes.is_empty() {
                cached.build.push(Arc::new(zonemeshes));
            }
        }
    }

    pub(super) fn promote(&mut self) {
        for (chunk, cached) in self.staged.drain() {
            self.rendered_sites.replace(chunk, cached.sites.clone());
            if cached.is_empty() {
                self.cache.remove(&chunk);
            } else {
                self.cache.insert(chunk, cached);
            }
        }
    }

    pub(crate) fn rendered_sites(&self) -> RenderedBuildingSites {
        self.rendered_sites.clone()
    }

    pub fn draw(
        &mut self,
        map: &RenderMap,
        cam: &Camera,
        options: MapRenderOptions,
        ctx: &mut FrameContext<'_>,
    ) {
        profiling::scope!("prepare map mesh");
        let tram_tier = tram_line_tier(cam);
        for v in self.cache.values() {
            ctx.draw(v.build.clone());
            for batches in v.prop_cells.values() {
                ctx.draw(batches.clone());
            }
            ctx.draw(v.road.clone());
            if let Some(ref x) = v.tram[tram_tier] {
                ctx.draw(x.clone());
            }
            if options.show_arrows {
                if let Some(ref x) = v.arrows {
                    ctx.draw(x.clone());
                }
            }
            if options.show_lots {
                if let Some(ref x) = v.lots {
                    ctx.draw(x.clone());
                }
            }
        }
        self.zoning.draw(map, cam, options, ctx);
    }
}

#[cfg(test)]
thread_local! {
    static SITE_PLACEMENT_CALLS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
    static SITE_SEGMENTS_EXAMINED: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// Select and load each site's models before any mesh or prop is drawn. A failed
/// unit leaves the entire building to the shell path in `buildings_mesh`.
fn stage_building_sites<'a>(
    map: &'a RenderMap,
    models: &BuildingModels,
    chunk: SubscriberChunkID,
    mut load: impl FnMut(usize) -> Option<RenderedModel>,
) -> (Vec<&'a Building>, ChunkBuildingSites) {
    let buildings: Vec<_> = chunk_buildings(map, chunk).collect();
    let mut sites = ChunkBuildingSites::default();
    let eligible = || {
        buildings.iter().copied().filter(|building| {
            building.kind != BuildingKind::SiteRemnant
                && building.obb.corners.iter().all(|corner| corner.is_finite())
        })
    };
    let bounds = eligible()
        .map(|building| building.obb.bbox())
        .reduce(AABB::union);
    if let Some(bounds) = bounds {
        let roads = FrontageRoads::new(map, bounds);
        let mut segments = Vec::new();
        for building in eligible() {
            roads.query(building.obb.bbox(), &mut segments);
            #[cfg(test)]
            {
                SITE_PLACEMENT_CALLS.with(|count| count.set(count.get() + 1));
                SITE_SEGMENTS_EXAMINED.with(|count| count.set(count.get() + segments.len()));
            }
            let info = building_models::site_info_from_segments(&building.obb, &segments);
            let placements = building_models::placements_on_site(models, building, &info);
            if let Some(site) = RenderedSite::load(models, placements, &mut load) {
                sites.insert(building.id, site);
            }
        }
    }
    (buildings, sites)
}

impl MapBuilders {
    fn arrows(arrow_builder: &mut SpriteBatchBuilder<false>, road: &Road, lanes: &Lanes) {
        let has_forward = road
            .outgoing_lanes_from(road.src)
            .iter()
            .filter(|(_, kind)| kind.needs_arrows())
            .count()
            > 0;
        let has_backward = road
            .outgoing_lanes_from(road.dst)
            .iter()
            .filter(|(_, kind)| kind.needs_arrows())
            .count()
            > 0;
        let is_two_way = has_forward && has_backward;

        if is_two_way {
            return;
        }

        let n_arrows = ((road.length() / 50.0) as i32).max(1);

        let fade =
            (road.length() - 5.0 - road.interface_from(road.src) - road.interface_from(road.dst))
                .mul(0.2)
                .clamp(0.0, 1.0);

        for (id, _) in road.lanes_iter().filter(|(_, kind)| kind.needs_arrows()) {
            let lane = &lanes[id];
            let l = lane.points.length();
            for i in 0..n_arrows {
                let (mid, dir) = lane
                    .points
                    .point_dir_along(l * (1.0 + i as f32) / (1.0 + n_arrows as f32));

                arrow_builder.push(
                    mid.up(0.03),
                    dir,
                    LinearColor::gray(0.3 + fade * 0.1),
                    (4.0, 4.0),
                );
            }
        }
    }

    fn crosswalks(crosswalk_builder: &mut MeshBuilder<false>, inter: &Intersection, lanes: &Lanes) {
        const WALKING_W: f32 = LaneKind::Walking.width();

        for turn in inter.turns() {
            let id = turn.id;

            if matches!(turn.kind, TurnKind::Crosswalk) {
                let from = lanes[id.src].get_inter_node_pos(inter.id).up(0.01);
                let to = lanes[id.dst].get_inter_node_pos(inter.id).up(0.01);

                let l = (to - from).mag();

                if l < WALKING_W {
                    continue;
                }

                let dir = (to - from) / l;
                let perp = dir.perp_up() * CROSSWALK_WIDTH * 0.5;
                let pos = from + dir * WALKING_W * 0.5;
                let height = l - WALKING_W;

                crosswalk_builder.extend_with(None, |vertices, add_index| {
                    let mk_v = |position: Vec3, uv: Vec2| MeshVertex {
                        position: position.into(),
                        uv: uv.into(),
                        normal: Vec3::Z,
                        color: [1.0; 4],
                        tangent: [0.0; 4],
                        attrs: [0.0; 4],
                    };

                    vertices.push(mk_v(pos - perp, Vec2::ZERO));
                    vertices.push(mk_v(pos + perp, Vec2::ZERO));
                    vertices.push(mk_v(pos + perp + dir * height, Vec2::x(height)));
                    vertices.push(mk_v(pos - perp + dir * height, Vec2::x(height)));

                    add_index(0);
                    add_index(1);
                    add_index(2);

                    add_index(0);
                    add_index(2);
                    add_index(3);
                });
            }
        }
    }

    /// Reuse a model across chunks and remember which file supplied its mesh.
    fn ensure_model(&mut self, gfx: &mut GfxContext, index: usize) -> Option<RenderedModel> {
        match self.model_builders.entry(index) {
            Entry::Occupied(entry) => Some(entry.get().rendered),
            Entry::Vacant(entry) => {
                let model = load_model(gfx, index, &self.prop_builders)?;
                Some(entry.insert(model).rendered)
            }
        }
    }

    fn buildings_mesh(
        &mut self,
        map: &RenderMap,
        buildings: &[&Building],
        sites: &ChunkBuildingSites,
    ) {
        self.power_markers.clear();
        for v in self.buildsprites.values_mut() {
            v.clear();
        }
        for v in self.buildmeshes.values_mut() {
            v.instances.clear();
        }
        for v in self.zonemeshes.values_mut() {
            v.0.clear();
            v.1.instances.clear();
        }
        self.houses_mesh.clear();
        self.model_instances.clear();
        for builders in self.prop_builders.iter_mut().flatten() {
            builders.cells.clear();
        }
        self.prop_picks.clear();
        self.prop_counts = PropCounts::default();

        for &building in buildings {
            if building.kind == BuildingKind::SiteRemnant {
                if map.is_ruined(building.id) {
                    self.building_prism(building, Color::from_hex(0x64594d).into(), 0.65);
                } else if !append_profiled_building(&mut self.houses_mesh, building) {
                    self.building_box(building, Color::from_hex(0x866748).into(), 1);
                }
                continue;
            }
            for &[from, to] in map.parking_pavement(building.id) {
                let Some(dir) = (to - from).xy().try_normalize() else {
                    continue;
                };
                let offset = dir.perpendicular().z0() * 1.6;
                let a = from.up(0.035);
                let b = to.up(0.035);
                let face = [a + offset, a - offset, b - offset, b + offset];
                self.houses_mesh.extend_with(None, |vertices, indices| {
                    append_building_face(&face, LinearColor::gray(0.24), vertices, indices);
                });
            }
            if let Some(site) = sites.get(&building.id) {
                if site.placements[0].placement.keeps_ground {
                    if let Some(shell) = crate::gui::selectable::PreparedShell::new(building) {
                        growable_mesh::append_ground(&mut self.houses_mesh, &shell);
                    }
                }
                for (unit, rendered) in site.placements.iter().enumerate() {
                    let placed = rendered.placement;
                    self.model_instances
                        .entry(placed.model)
                        .or_default()
                        .push(MeshInstance {
                            pos: placed.pos,
                            dir: placed.dir,
                            tint: placed.tint,
                            occ: map.occupancy(building.id),
                        });
                    if let Some(points) = &self.model_builders[&placed.model].props {
                        let (props, counts) = building_props::place(
                            points,
                            &site.prop_key,
                            building.id,
                            placed.pos,
                            placed.dir,
                            placed.tint,
                        );
                        self.prop_counts += counts;
                        for prop in props {
                            let Some(Some(builders)) = self.prop_builders.get_mut(prop.kind) else {
                                continue;
                            };
                            self.prop_picks.push(PropPick {
                                building: prop.building,
                                model: prop.model,
                                name: if site.placements.len() > 1 {
                                    building_props::terrace_prop_name(unit, &prop.name)
                                } else {
                                    prop.name
                                },
                                kind: prop.kind,
                                optional: prop.optional,
                                aabb: building_props::world_aabb(&prop.instance, &builders.local),
                                local: builders.local,
                                instance: prop.instance,
                            });
                        }
                    }
                }
                continue;
            }
            if append_profiled_building(&mut self.houses_mesh, building) {
                continue;
            }
            let model_height = self.power_marker_heights.get(&building.kind).copied();
            let power_zone = model_height.is_some()
                && building.zone.is_some()
                && self.zonemeshes.contains_key(&building.kind);
            let mut sprite_z = building.height;
            let mut placeholder = false;
            if let BuildingKind::GoodsCompany(id) = building.kind {
                if let Some(proto) = growable_company(id) {
                    let tint = zone_color(proto.zone_kind);
                    self.building_box(building, tint, proto.level);
                    continue;
                }
                // Service and warehouse shells carry their icon on the roof.
                if self.buildsprites.contains_key(&building.kind) {
                    if let Some(color) = placeholder_color(id) {
                        sprite_z = self.building_box(building, color, 1);
                        placeholder = true;
                    }
                }
            }
            if !placeholder {
                self.zone_mesh(building, map.occupancy(building.id));
                self.houses_mesh(building);
            }

            if let Some(x) = self.buildsprites.get_mut(&building.kind) {
                let axis = building.obb.axis();
                let c = building.obb.center();
                let (dir, scale) = if placeholder {
                    let (dir, (width, height)) = upright_sprite(axis);
                    let size = width.min(height);
                    (dir, (size, size))
                } else {
                    let w = axis[0].mag();
                    (axis[0] / w, (w, axis[1].mag()))
                };
                x.push(c.z(sprite_z + 0.1), dir.z0(), LinearColor::WHITE, scale);
            } else if let Some(x) = self.buildmeshes.get_mut(&building.kind) {
                let pos = building.obb.center().z(building.height);
                // A degenerate lot has no frontage: no mesh, and its marker would be sized from
                // the same zero-length axes, so it is skipped with the rest.
                let Some(dir) = instance_dir(&building.obb) else {
                    continue;
                };

                x.instances.push(MeshInstance {
                    pos,
                    dir,
                    tint: LinearColor::WHITE,
                    occ: map.occupancy(building.id),
                });
            } else if !power_zone
                && !matches!(
                    building.kind,
                    BuildingKind::ParkingGarage(_) | BuildingKind::ParkingLot { .. }
                )
                && !building
                    .mesh
                    .faces
                    .iter()
                    .flat_map(|(face, _)| face)
                    .any(|point| point.z > building.height + 0.2)
            {
                sprite_z = self.building_box(building, LinearColor::new(0.55, 0.48, 0.40, 1.0), 1);
            }

            if let Some(model_height) = model_height {
                let top = building
                    .mesh
                    .faces
                    .iter()
                    .flat_map(|(face, _)| face)
                    .map(|point| point.z)
                    .fold(sprite_z.max(building.height + model_height), f32::max);
                let (dir, (width, depth)) = upright_sprite(building.obb.axis());
                let size = (width.min(depth) * 0.5).min(40.0);
                // Zoned fillers can extend above their model-space mesh bounds.
                let lift = if power_zone { 3.0 } else { 0.4 };
                self.power_markers.push(
                    building.obb.center().z(top + lift),
                    dir.z0(),
                    LinearColor::WHITE,
                    (size, size),
                );
            }
        }
    }

    /// The meshes of this chunk's zoned-lot models, which `load_chunk_models` loaded: nothing is
    /// read from disk while drawing; a lot whose model did not load never gets an instance
    /// (`placement`) and keeps the simulation's massing.
    fn build_models(&mut self, gfx: &mut GfxContext) -> Vec<InstancedMesh> {
        let mut built = Vec::with_capacity(self.model_instances.len());
        for (index, instances) in &mut self.model_instances {
            let builder = &mut self.model_builders.get_mut(index).unwrap().builder;
            std::mem::swap(&mut builder.instances, instances);
            built.extend(builder.build(gfx));
            builder.instances.clear();
        }
        built
    }

    /// The batches of one prop cell of a chunk, one per prop model and distance class, left
    /// without the props `removed` has: what `buildings_mesh` placed, drawn.
    fn build_prop_cell(
        &mut self,
        gfx: &mut GfxContext,
        props: &ChunkProps,
        cell: PropCell,
        removed: &RemovedProps,
    ) -> Option<Arc<Vec<InstancedMesh>>> {
        for pick in props.drawn(cell, removed) {
            let Some(Some(builders)) = self.prop_builders.get_mut(pick.kind) else {
                continue;
            };
            builders
                .builder(pick.instance.pos, pick.optional)
                .instances
                .push(pick.instance);
        }
        let mut built = Vec::new();
        for builders in self.prop_builders.iter_mut().flatten() {
            for batches in builders.cells.values_mut() {
                built.extend(batches.always.build(gfx));
                built.extend(batches.optional.build(gfx));
            }
            builders.cells.clear();
        }
        (!built.is_empty()).then(|| Arc::new(built))
    }

    /// Returns the roof height.
    fn building_box(&mut self, building: &Building, tint: LinearColor, level: u8) -> f32 {
        let [width, depth] = building.obb.axis().map(Vec2::mag);
        let height = (width.min(depth) * 0.45).clamp(3.0, 18.0)
            * (1.0 + f32::from(level.saturating_sub(1)) * 0.45);
        self.building_prism(building, tint, height)
    }

    fn building_prism(&mut self, building: &Building, tint: LinearColor, height: f32) -> f32 {
        let mut corners = building.obb.corners;
        if (corners[1] - corners[0])
            .z0()
            .cross((corners[2] - corners[0]).z0())
            .z
            < 0.0
        {
            corners.reverse();
        }
        let base = corners.map(|p| p.z(building.height));
        let roof = corners.map(|p| p.z(building.height + height));
        let mut push_face = |face: [Vec3; 4], color: LinearColor| {
            let Some(normal) = (face[1] - face[0]).cross(face[2] - face[0]).try_normalize() else {
                return;
            };
            self.houses_mesh.extend_with(None, |vertices, add_index| {
                vertices.extend(face.map(|position| MeshVertex {
                    position: position.into(),
                    normal,
                    uv: [0.0; 2],
                    color: color.into(),
                    tangent: [0.0; 4],
                    attrs: [0.0; 4],
                }));
                for index in [0, 1, 2, 0, 2, 3] {
                    add_index(index);
                }
            });
        };
        push_face(roof, tint);
        for i in 0..4 {
            let next = (i + 1) % 4;
            push_face(
                [base[i], base[next], roof[next], roof[i]],
                LinearColor::new(tint.r * 0.78, tint.g * 0.75, tint.b * 0.73, tint.a),
            );
        }
        building.height + height
    }

    fn zone_mesh(&mut self, building: &Building, occ: f32) {
        let Some(bzone) = &building.zone else {
            return;
        };
        let Some((zone_mesh, filler, randomize)) = self.zonemeshes.get_mut(&building.kind) else {
            return;
        };
        let zone = &bzone.poly;
        let randomize = *randomize;

        let hull = zone_exclusion_hull(building);

        let Some(filldir) = bzone.unit_fill_direction() else {
            return;
        };
        let principal_axis = building.obb.axis()[0].normalize().rotated_by(filldir);

        let Some((min, max)) = minmax(zone.iter().map(|x| x.rotated_by(principal_axis.flipy())))
        else {
            return;
        };
        let extent = max - min;
        if !extent.is_finite() {
            return;
        }
        let min = min.rotated_by(principal_axis);
        let secondary_axis = -principal_axis.perpendicular();

        // No valid zone can span more than half its perimeter in any direction.
        let limit = simulation::map::MAX_ZONE_PERIMETER * 0.5;
        for principal_offset in (0..=extent.x.min(limit) as i32).step_by(4) {
            for secondary_offset in (0..=extent.y.min(limit) as i32).step_by(4) {
                let mut pos = min
                    + principal_axis * principal_offset as f32
                    + secondary_axis * secondary_offset as f32;
                if randomize {
                    pos = pos
                        + vec2(
                            common::rand::rand3(pos.x, pos.y, 10.0),
                            common::rand::rand3(pos.x, pos.y, 20.0),
                        ) * 2.0
                        - 1.0 * Vec2::XY;
                }

                if !zone.contains(pos) {
                    continue;
                }
                if zone.distance(pos) < 3.0 {
                    continue;
                }
                if hull.as_ref().is_some_and(|hull| hull.contains(pos)) {
                    continue;
                }

                filler.instances.push(MeshInstance {
                    pos: pos.z(building.height),
                    dir: principal_axis.perpendicular().z0(),
                    tint: LinearColor::WHITE,
                    occ,
                });
            }
        }

        let avg = -zone.0.iter().sum::<Vec2>() / zone.len() as f32;

        zone_mesh.extend_with(None, |vertices, add_index| {
            for p in &zone.0 {
                vertices.push(MeshVertex {
                    position: p.z(building.height + 0.05).into(),
                    normal: Vec3::Z,
                    uv: ((*p + avg) * 0.05).into(),
                    color: [1.0; 4],
                    tangent: [0.0; 4],
                    attrs: [0.0; 4],
                });
            }

            earcut(&zone.0, &[], |a, b, c| {
                add_index(a as u32);
                add_index(b as u32);
                add_index(c as u32);
            });
        })
    }

    fn houses_mesh(&mut self, building: &Building) {
        let tint =
            (building.kind == BuildingKind::House).then(|| zone_color(ZoneKind::Residential));
        for (face, col) in &building.mesh.faces {
            let mut color: LinearColor = (*col).into();
            if let Some(tint) = tint {
                color.r = color.r * 0.65 + tint.r * 0.35;
                color.g = color.g * 0.65 + tint.g * 0.35;
                color.b = color.b * 0.65 + tint.b * 0.35;
            }
            self.houses_mesh.extend_with(None, |vertices, add_index| {
                append_building_face(face, color, vertices, add_index);
            });
        }
    }

    fn draw_rail(tess: &mut Tesselator, cut: &PolyLine3, off: f32, _limits: bool) {
        tess.set_color(Color::gray(0.5));
        tess.draw_polyline_full(
            cut.as_slice().iter().map(|v| vec3(v.x, v.y, v.z + 0.02)),
            unwrap_ret!(cut.first_dir()).xy(),
            unwrap_ret!(cut.last_dir()).xy(),
            0.1,
            off + 0.6,
        );
        tess.draw_polyline_full(
            cut.as_slice().iter().map(|v| vec3(v.x, v.y, v.z + 0.02)),
            unwrap_ret!(cut.first_dir()).xy(),
            unwrap_ret!(cut.last_dir()).xy(),
            0.1,
            off - 0.6,
        );
        //for (v, dir) in cut.equipoints_dir(1.0, !limits) {
        //    let up = vec3(v.x, v.y, v.z + 0.04);
        //    tess.draw_polyline_full(
        //        [up, up + dir * 0.1].into_iter(),
        //        dir.xy(),
        //        dir.xy(),
        //        2.0,
        //        off,
        //    );
        //}
    }

    fn draw_tram_track(tess: &mut Tesselator, points: &PolyLine3, poles: bool, scale: f32) {
        let Some(first) = points.first_dir() else {
            return;
        };
        let Some(last) = points.last_dir() else {
            return;
        };
        // Keep the rail pair legible against both asphalt and the track bed at city zoom.
        let rail_width = 0.38 * scale;
        // Widen outwards so the gap between the rails stays the same.
        let rail_offset = 0.66 + (rail_width - 0.38) * 0.5;
        tess.set_color(LinearColor::new(0.66, 0.70, 0.69, 1.0));
        for offset in [-rail_offset, rail_offset] {
            tess.draw_polyline_full(
                points.iter().map(|p| p.up(0.075)),
                first.xy(),
                last.xy(),
                rail_width,
                offset,
            );
        }
        // Pale copper stands out against both the dark asphalt and the grass.
        tess.set_color(LinearColor::new(0.92, 0.72, 0.38, 1.0));
        let wire_height = 5.2;
        tess.draw_polyline_full(
            points.iter().map(|p| p.up(wire_height)),
            first.xy(),
            last.xy(),
            TRAM_LINE_BASE_WIDTH * scale,
            0.0,
        );
        if poles {
            // Poles are fat enough already, only grow them half as fast.
            let scale = scale.sqrt();
            for (p, dir) in points.equipoints_dir(32.0, true) {
                let Some(dir) = dir.xy().try_normalize() else {
                    continue;
                };
                let mast = p + dir.perpendicular().z0() * -2.35;
                let top = mast.up(wire_height + 0.24);
                tess.draw_stroke_full(mast, top, dir, 0.38 * scale);
                tess.draw_stroke_full(mast, top, dir.perpendicular(), 0.38 * scale);
                tess.draw_stroke(top, p.up(wire_height), 0.33 * scale);
            }
        }
    }

    fn map_mesh(&mut self, map: &RenderMap, chunk: SubscriberChunkID) {
        self.arrow_builder.clear();
        self.crosswalk_builder.clear();
        self.mesh_map.clear();
        self.mesh_lots.clear();
        self.tram_lines.iter_mut().for_each(MeshBuilder::clear);
        let tram_lines = &mut self.tram_lines;

        let mut tess_map = self.mesh_map.mk_tess();
        let mut tess_lots = self.mesh_lots.mk_tess();

        let low_col: LinearColor = simulation::colors().road_low_col.into();
        let mid_col: LinearColor = simulation::colors().road_mid_col.into();
        let hig_col: LinearColor = simulation::colors().road_hig_col.into();
        let line_col: LinearColor = simulation::colors().road_line_col.into();

        let objs = map.spatial_map().query(
            chunk.bbox(),
            ProjectFilter::ROAD | ProjectFilter::LOT | ProjectFilter::INTER,
        );

        let mut chunk_roads = Vec::new();
        let mut chunk_lots = Vec::new();
        let mut chunk_inters = Vec::new();

        for obj in objs {
            if SubscriberChunkID::new(map.canonical_position(obj)) != chunk {
                continue;
            }
            match obj {
                ProjectKind::Road(road) => chunk_roads.push(road),
                ProjectKind::Lot(lot) => chunk_lots.push(lot),
                ProjectKind::Intersection(inter) => chunk_inters.push(inter),
                _ => {}
            }
        }

        let inters = map.intersections();
        let lanes = map.lanes();
        let roads = map.roads();
        let lots = map.lots();
        let env = map.environment();

        for road in chunk_roads {
            let road = &roads[road];

            Self::arrows(&mut self.arrow_builder, road, lanes);

            let cut = road.interfaced_points();
            let first_dir = unwrap_cont!(cut.first_dir());
            let last_dir = unwrap_cont!(cut.last_dir());

            road_pylons(&mut tess_map, env, road);

            tess_map.normal.z = -1.0;
            tess_map.draw_polyline_full(
                cut.iter().map(|x| x.up(-0.3)),
                first_dir.xy(),
                last_dir.xy(),
                road.width,
                0.0,
            );
            tess_map.normal.z = 1.0;

            let draw_off = |tess: &mut Tesselator, col: LinearColor, w, off| {
                tess.set_color(col);
                tess.draw_polyline_full(
                    cut.as_slice().iter().copied(),
                    first_dir.xy(),
                    last_dir.xy(),
                    w,
                    off,
                );
            };

            let mut start = true;
            for l in road.lanes_iter().flat_map(|(l, _)| lanes.get(l)) {
                if l.kind.is_rail() {
                    let off = l.dist_from_bottom - road.width * 0.5 + LaneKind::Rail.width() * 0.5;
                    draw_off(&mut tess_map, mid_col, LaneKind::Rail.width(), off);
                    Self::draw_rail(&mut tess_map, cut, off, true);
                    start = true;
                    continue;
                }
                if start {
                    draw_off(
                        &mut tess_map,
                        line_col,
                        0.25,
                        l.dist_from_bottom - road.width * 0.5,
                    );
                    start = false;
                }
                draw_off(
                    &mut tess_map,
                    match l.kind {
                        LaneKind::Walking => hig_col,
                        LaneKind::Parking => low_col,
                        LaneKind::Tram => LinearColor::new(0.12, 0.15, 0.14, 1.0),
                        _ => mid_col,
                    },
                    l.kind.width() - 0.25,
                    l.dist_from_bottom - road.width * 0.5 + l.kind.width() * 0.5,
                );
                draw_off(
                    &mut tess_map,
                    line_col,
                    0.25,
                    l.dist_from_bottom - road.width * 0.5 + l.kind.width(),
                );
                if l.kind == LaneKind::Tram {
                    for (builder, scale) in tram_lines.iter_mut().zip(TRAM_LINE_SCALES) {
                        Self::draw_tram_track(&mut builder.mk_tess(), &l.points, true, scale);
                    }
                }
            }
        }

        // Intersections
        let mut p = Vec::with_capacity(8);
        let mut ppoly = unsafe { PolyLine3::new_unchecked(vec![]) };
        for inter in chunk_inters {
            let inter = &inters[inter];

            let interpos = inter.pos.up(ROAD_Z_OFFSET);

            if inter.roads.is_empty() {
                tess_map.set_color(line_col);
                tess_map.draw_circle(interpos, 5.5);

                tess_map.set_color(mid_col);
                tess_map.draw_circle(interpos, 5.0);
                continue;
            }

            Self::crosswalks(&mut self.crosswalk_builder, inter, lanes);

            inter_pylon(&mut tess_map, env, inter, roads);
            intersection_mesh(&mut tess_map, &hig_col, inter, roads);

            // Walking corners
            for turn in inter
                .turns()
                .filter(|turn| matches!(turn.kind, TurnKind::WalkingCorner))
            {
                tess_map.set_color(line_col);
                let id = turn.id;

                let w = lanes[id.src].kind.width();

                let first_dir = -lanes[id.src].orientation_from(id.parent);
                let last_dir = lanes[id.dst].orientation_from(id.parent);

                p.clear();
                p.extend_from_slice(turn.points.as_slice());

                tess_map.draw_polyline_full(p.iter().copied(), first_dir, last_dir, 0.25, w * 0.5);
                tess_map.draw_polyline_full(p.iter().copied(), first_dir, last_dir, 0.25, -w * 0.5);

                tess_map.set_color(hig_col);

                p.clear();
                p.extend_from_slice(turn.points.as_slice());

                tess_map.draw_polyline_with_dir(&p, first_dir, last_dir, w - 0.25);
            }

            for turn in inter
                .turns()
                .filter(|turn| matches!(turn.kind, TurnKind::Rail | TurnKind::Tram))
            {
                if turn.kind == TurnKind::Tram {
                    for (builder, scale) in tram_lines.iter_mut().zip(TRAM_LINE_SCALES) {
                        Self::draw_tram_track(&mut builder.mk_tess(), &turn.points, false, scale);
                    }
                } else {
                    ppoly.clear_extend(turn.points.as_slice());
                    Self::draw_rail(&mut tess_map, &ppoly, 0.0, false);
                }
            }
        }

        // Lots
        for lot in chunk_lots {
            let lot = &lots[lot];
            let col = match lot.kind {
                LotKind::Unassigned => simulation::colors().lot_unassigned_col,
                LotKind::Residential => simulation::colors().lot_residential_col,
            };
            tess_lots.set_color(col);
            tess_lots.draw_filled_polygon(&lot.shape.corners, lot.height + 0.28);
        }
    }
}

fn add_polyon(
    mut tess: &mut Tesselator,
    w: f32,
    PylonPosition {
        terrain_height,
        pos,
        dir,
    }: PylonPosition,
) {
    let color = LinearColor::from(simulation::colors().road_pylon_col);
    let color: [f32; 4] = color.into();

    let up = pos.up(-0.2);
    let down = pos.xy().z(terrain_height - 20.0);
    let dirp = dir.perp_up();
    let d2 = dir.xy().z0();
    let d2p = d2.perp_up();
    let d2 = d2 * w * 0.5;
    let d2p = d2p * w * 0.5;
    let dir = dir * w * 0.5;
    let dirp = dirp * w * 0.5;
    // down rect
    // 2 --- 1 -> dir
    // |     |
    // |     |
    // 3-----0
    // | dirp
    // v

    // up rect
    // 6 --- 5
    // |     |
    // |     |
    // 7-----4
    let verts = [
        down + d2 + d2p, // 0
        down + d2 - d2p, // 1
        down - d2 - d2p, // 2
        down - d2 + d2p, // 3
        up + dir + dirp, // 4
        up + dir - dirp, // 5
        up - dir - dirp, // 6
        up - dir + dirp, // 7
    ];

    let mr = &mut tess;
    let mut quad = move |a, b, c, d, nor| {
        mr.extend_with(move |vertices, add_idx| {
            let mut pvert = move |p: Vec3, normal: Vec3| {
                vertices.push(MeshVertex {
                    position: p.into(),
                    normal,
                    uv: [0.0; 2],
                    color,
                    tangent: [0.0; 4],
                    attrs: [0.0; 4],
                })
            };

            pvert(verts[a], nor);
            pvert(verts[b], nor);
            pvert(verts[c], nor);
            pvert(verts[d], nor);

            add_idx(0);
            add_idx(1);
            add_idx(2);

            add_idx(1);
            add_idx(3);
            add_idx(2);
        });
    };
    quad(0, 1, 4, 5, d2);
    quad(1, 2, 5, 6, -d2p);
    quad(2, 3, 6, 7, -d2);
    quad(3, 0, 7, 4, d2p);
}

fn road_pylons(meshb: &mut Tesselator, env: &Environment, road: &Road) {
    for pylon in Road::pylons_positions(road.interfaced_points(), env) {
        add_polyon(meshb, road.width * 0.5, pylon);
    }
}

fn inter_pylon(tess: &mut Tesselator, env: &Environment, inter: &Intersection, roads: &Roads) {
    let interpos = inter.pos.up(ROAD_Z_OFFSET);

    let h = unwrap_ret!(env.true_height(inter.pos.xy()));
    if (h - interpos.z).abs() <= 2.0 {
        return;
    }

    let mut maxw = 3.0f32;
    let mut avgp = Vec3::ZERO;

    for &road in &inter.roads {
        let r = &roads[road];
        maxw = maxw.max(r.width * 0.5);
        avgp += r.interface_point(inter.id);
    }
    if !inter.roads.is_empty() {
        avgp /= inter.roads.len() as f32;
    } else {
        avgp = interpos;
    }

    add_polyon(
        tess,
        maxw,
        PylonPosition {
            terrain_height: h,
            pos: avgp,
            dir: Vec3::X,
        },
    );
}

pub(crate) fn intersection_mesh(
    tess: &mut Tesselator,
    center_col: &LinearColor,
    inter: &Intersection,
    roads: &Roads,
) {
    let interpos = inter.pos.up(ROAD_Z_OFFSET);
    let id = inter.id;

    if let Some(ring) = inter.roundabout_geometry() {
        let mut deck = Vec::new();
        for (&a, &b) in inter.roads.iter().zip(inter.roads.iter().cycle().skip(1)) {
            if let Some(corner) = ring.road_corner(id, &roads[a], &roads[b], false) {
                deck.extend(corner);
            }
        }
        if deck.len() < 3 {
            return;
        }
        let island = deck.len();
        for i in 0..96 {
            let angle = Radians::TAU * (i as f32 / 96.0);
            deck.push(ring.center + (angle.vec2() * ring.island_radius()).z0());
        }
        let polygon: Vec<_> = deck.iter().map(|p| p.xy()).collect();
        let colors = simulation::colors();
        let asphalt: [f32; 4] = LinearColor::from(colors.road_mid_col).into();
        let curb: [f32; 4] = (*center_col).into();
        tess.extend_with(move |vertices, add_idx| {
            vertices.extend(deck.iter().map(|&pos| MeshVertex {
                position: pos.into(),
                normal: Vec3::Z,
                uv: [0.0; 2],
                color: asphalt,
                tangent: [0.0; 4],
                attrs: [0.0; 4],
            }));
            earcut(&polygon, &[island], |a, b, c| {
                for index in [a, b, c, c, b, a] {
                    add_idx(index as u32);
                }
            });
            // Fill the island with a separate surface at the inner curb.
            vertices.extend(deck[island..].iter().map(|&pos| MeshVertex {
                position: pos.into(),
                normal: Vec3::Z,
                uv: [0.0; 2],
                color: curb,
                tangent: [0.0; 4],
                attrs: [0.0; 4],
            }));
            for i in 1..deck.len() - island - 1 {
                for index in [deck.len(), deck.len() + i, deck.len() + i + 1] {
                    add_idx(index as u32);
                }
            }
        });
        return;
    }

    let getw = |road: &Road| {
        if road.sidewalks(id).outgoing.is_some() {
            road.width * 0.5 - LaneKind::Walking.width()
        } else {
            road.width * 0.5
        }
    };

    let mut polygon = Polygon::default();

    for (i, &road) in inter.roads.iter().enumerate() {
        #[allow(clippy::indexing_slicing)]
        let road = &roads[road];

        #[allow(clippy::indexing_slicing)]
        let next_road = &roads[inter.roads[(i + 1) % inter.roads.len()]];

        let ip = road.interfaced_points();

        let firstp;
        let firstdir;
        if road.dst == inter.id {
            firstp = ip.last();
            firstdir = ip.last_dir().map(Vec3::neg);
        } else {
            firstp = ip.first();
            firstdir = ip.first_dir();
        }

        let src_orient = -unwrap_cont!(firstdir).xy();

        let left = firstp.xy() + src_orient.perpendicular() * getw(road);

        let ip = next_road.interfaced_points();

        let firstp;
        let firstdir;
        if next_road.dst == inter.id {
            firstp = ip.last();
            firstdir = ip.last_dir().map(Vec3::neg);
        } else {
            firstp = ip.first();
            firstdir = ip.first_dir();
        }

        let dst_orient = unwrap_cont!(firstdir).xy();
        let next_right = firstp.xy() + dst_orient.perpendicular() * getw(next_road);

        let spline = Turn::spline(left, next_right, src_orient, dst_orient);

        polygon.extend(spline.smart_points(1.0, 0.0, 1.0));
    }

    polygon.simplify();

    let col = LinearColor::from(simulation::colors().road_mid_col).into();
    tess.extend_with(move |vertices, add_idx| {
        vertices.extend(polygon.iter().map(|pos| MeshVertex {
            position: pos.z(interpos.z - 0.001).into(),
            normal: Vec3::Z,
            uv: [0.0; 2],
            color: col,
            tangent: [0.0; 4],
            attrs: [0.0; 4],
        }));
        earcut(&polygon.0, &[], |a, b, c| {
            add_idx(a as u32);
            add_idx(b as u32);
            add_idx(c as u32);
            add_idx(c as u32);
            add_idx(b as u32);
            add_idx(a as u32);
        });
    });
}

#[cfg(test)]
mod tram_line_tests {
    use super::*;

    fn camera_at(dist: f32) -> Camera {
        let mut cam = Camera::new(Vec3::ZERO, 1280.0, 720.0);
        cam.dist = dist;
        cam
    }

    #[test]
    fn tram_lines_keep_a_minimum_screen_width() {
        let mut previous = 0;
        for dist in [20.0, 100.0, 175.0, 300.0, 490.0, 900.0] {
            let cam = camera_at(dist);
            let tier = tram_line_tier(&cam);
            assert!(
                tier >= previous,
                "tier must not shrink as the camera pulls back"
            );
            previous = tier;

            let fovy = cam.fovy.to_radians();
            let meters_per_pixel = 2.0 * (dist / fovy.sin()) * (fovy * 0.5).tan() / 720.0;
            let pixels = TRAM_LINE_BASE_WIDTH * TRAM_LINE_SCALES[tier] / meters_per_pixel;
            if tier + 1 < TRAM_LINE_SCALES.len() {
                assert!(pixels >= TRAM_LINE_MIN_PIXELS, "{dist}: {pixels} px");
            }
        }
        assert_eq!(tram_line_tier(&camera_at(20.0)), 0);
        assert_eq!(tram_line_tier(&camera_at(100.0)), 0);
        assert!(tram_line_tier(&camera_at(490.0)) >= 3);
    }
}

#[cfg(test)]
mod site_tests {
    use super::*;

    #[test]
    fn a_road_only_edit_rebuilds_the_corner_across_a_chunk_border() {
        use crate::gui::selectable::tests::map_with_buildings;
        use crate::rendering::building_models::tests::{house_at, row_models};
        use simulation::map::{Buildings, LanePatternBuilder, MapProject};

        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let lot = OBB::new(vec2(1030.0, 200.0), Vec2::Y, 20.0, 20.0);
        let mut buildings = Buildings::default();
        let house = buildings.insert_with_key(|id| house_at(lot, id.data().as_ffi()));
        let mut env = Environment::new(4, 4);
        env.terrain_apply(env.bounds(), |_| 25.0);
        let mut map = map_with_buildings(env, buildings);

        let pattern = LanePatternBuilder::default().build();
        let setback = pattern.width() * 0.5 + 1.0;
        let endpoint = |x, y| MapProject {
            pos: vec3(x, y, 25.0),
            kind: ProjectKind::Ground,
        };
        map.make_connection(
            endpoint(1030.0, 190.0 - setback),
            endpoint(1200.0, 190.0 - setback),
            None,
            &pattern,
        )
        .unwrap();
        let before = Arc::new(map.render_snapshot());
        let side_x = 1020.0 - setback;
        let (_, side) = map
            .make_connection(
                endpoint(side_x, 155.0),
                endpoint(side_x, 260.0),
                None,
                &pattern,
            )
            .unwrap();
        let corner = Arc::new(map.render_snapshot());
        let road_chunk = SubscriberChunkID::new(corner.roads()[side].canonical_position());
        let building_chunk = SubscriberChunkID::new(lot.center());
        assert_ne!(road_chunk, building_chunk);

        let models = row_models();
        let picked = |render| {
            let (_, sites) = stage_building_sites(render, &models, building_chunk, |_| {
                Some(RenderedModel::default())
            });
            let model = sites[&house].placements[0].placement.model;
            models.model(model).name()
        };
        assert_eq!(picked(&before), "plain_low");
        assert!(picked(&corner).starts_with("corner_low"));
        map.remove_road(side).unwrap();
        let after = map.render_snapshot();
        assert_eq!(picked(&after), "plain_low");

        for (old, new) in [(before, corner.as_ref()), (corner.clone(), &after)] {
            let dirty = BTreeMap::from([(road_chunk, UpdateType::Road)]);
            let mut staging = super::super::MapStaging::new(dirty, Some(old));
            let mut completed = BTreeMap::new();
            assert!(staging.resume(new, &mut completed, || true, |_, _| {}));
            assert!(completed[&road_chunk].contains(UpdateType::Road));
            assert!(completed[&building_chunk].contains(UpdateType::Building));
        }
    }

    #[test]
    fn a_large_road_edit_uses_multiple_staging_grants() {
        use crate::gui::selectable::tests::map_with_buildings;
        use simulation::map::{Buildings, LanePatternBuilder, MapProject};

        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let mut env = Environment::new(4, 4);
        env.terrain_apply(env.bounds(), |_| 25.0);
        let mut map = map_with_buildings(env, Buildings::default());
        let before = Arc::new(map.render_snapshot());
        let pattern = LanePatternBuilder::default().build();
        for i in 0..48 {
            let endpoint = |x| MapProject {
                pos: vec3(x, 100.0 + 30.0 * i as f32, 25.0),
                kind: ProjectKind::Ground,
            };
            map.make_connection(endpoint(100.0), endpoint(240.0), None, &pattern)
                .unwrap();
        }
        let after = map.render_snapshot();
        assert_eq!(after.roads().len(), 48);
        let chunk =
            SubscriberChunkID::new(after.roads().values().next().unwrap().canonical_position());
        let dirty = BTreeMap::from([(chunk, UpdateType::Road)]);
        let mut staging = super::super::MapStaging::new(dirty.clone(), Some(before));
        let mut completed = BTreeMap::new();
        let mut frames = 0;
        loop {
            frames += 1;
            assert!(frames < 256, "staging should finish");
            let mut grant = 32usize;
            if staging.resume(
                &after,
                &mut completed,
                || {
                    let available = grant > 0;
                    grant = grant.saturating_sub(1);
                    available
                },
                |_, _| {},
            ) {
                break;
            }
            assert!(
                completed.is_empty(),
                "chunks must wait for frontage invalidation"
            );
        }
        assert!(frames > 1, "the road scan must yield to later frames");
        assert_eq!(completed.len(), 1);
        assert_eq!(completed[&chunk].bits(), UpdateType::Road.bits());
    }

    #[test]
    fn a_single_long_imported_segment_yields_during_frontage_invalidation() {
        use simulation::map::import::{ImportedCity, ImportedJunction, ImportedLink};
        use simulation::map::{LanePatternBuilder, LightPolicy};
        use simulation::world_command::WorldCommand;
        use simulation::{MapPreset, NewGameOptions, Simulation};

        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let points = [Vec2::splat(100.0), Vec2::splat(4100.0)];
        let city = ImportedCity {
            junctions: points
                .into_iter()
                .enumerate()
                .map(|(id, position)| ImportedJunction {
                    id,
                    position,
                    roundabout_radius: None,
                    light_policy: LightPolicy::Auto,
                })
                .collect(),
            links: vec![ImportedLink {
                source_way_ids: vec![],
                from: 0,
                to: 1,
                points: points.to_vec(),
                pattern: LanePatternBuilder::default().sidewalks(false).build(),
                frontage: false,
            }],
            boundary_stubs: vec![],
        };
        let options = NewGameOptions {
            preset: MapPreset::Flat,
            terrain_chunks: NewGameOptions::MIN_TERRAIN_CHUNKS,
            ..NewGameOptions::default()
        };
        let (mut sim, network) = Simulation::from_imported_city(&city, &options).unwrap();
        let road = network.roads[&0];
        let before = Arc::new(sim.map().render_snapshot());
        assert_eq!(before.roads().len(), 1);
        assert_eq!(before.roads()[road].points().len(), 2);
        let chunk = SubscriberChunkID::new(before.roads()[road].canonical_position());
        sim.apply_commands([&WorldCommand::MapRemoveRoad(road)]);
        let after = sim.map().render_snapshot();
        assert!(after.roads().is_empty());

        let dirty = BTreeMap::from([(chunk, UpdateType::Road)]);
        let mut staging = super::super::MapStaging::new(dirty, Some(before));
        let mut completed = BTreeMap::new();
        for frame in 0..128 {
            let mut grant = 128usize;
            if staging.resume(
                &after,
                &mut completed,
                || {
                    let available = grant > 0;
                    grant = grant.saturating_sub(1);
                    available
                },
                |_, _| {},
            ) {
                assert!(frame > 0, "one grant must not drain the segment query");
                assert_eq!(completed.len(), 1);
                assert_eq!(completed[&chunk].bits(), UpdateType::Road.bits());
                return;
            }
            assert!(
                completed.is_empty(),
                "chunk staging must wait for the query"
            );
        }
        panic!("the segment query must resume where it paused");
    }

    /// A chunk rebuild computes each building's site placements once, shared between the model
    /// loading and the draw — the two passes used to run the query and `site_info` each.
    #[test]
    fn a_chunk_rebuild_computes_each_buildings_site_placements_once() {
        use scenarios::builders::{fill_houses, grid_city};
        use scenarios::ScenarioCtx;
        use simulation::SimulationOptions;

        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let mut fixture = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        grid_city(&mut fixture, vec2(700.0, 700.0), 3, 3, 160.0);
        let homes = fill_houses(&mut fixture, 8);
        assert!(!homes.is_empty());
        let render = fixture.sim.map().render_snapshot();
        let house = fixture.sim.map().get(homes[0]).unwrap().clone();
        let chunk = SubscriberChunkID::new(house.canonical_position());
        SITE_PLACEMENT_CALLS.with(|count| count.set(0));
        SITE_SEGMENTS_EXAMINED.with(|count| count.set(0));
        let mut loads = 0;
        let (buildings, sites) =
            stage_building_sites(&render, BuildingModels::get(), chunk, |_| {
                loads += 1;
                Some(RenderedModel::default())
            });
        let eligible = buildings
            .iter()
            .filter(|building| building.kind != BuildingKind::SiteRemnant)
            .count();
        assert!(eligible > 0);
        assert!(sites.contains_key(&house.id));
        assert_eq!(SITE_PLACEMENT_CALLS.with(|count| count.get()), eligible);
        assert_eq!(
            loads,
            sites.values().map(|site| site.placements.len()).sum::<usize>()
        );
        let total_segments: usize = render
            .roads()
            .values()
            .map(|road| road.points().len() - 1)
            .sum();
        let examined = SITE_SEGMENTS_EXAMINED.with(|count| count.get());
        assert!(examined > 0 && examined < eligible * total_segments);
        let (_, failed) = stage_building_sites(&render, BuildingModels::get(), chunk, |_| None);
        assert!(failed.is_empty());
    }
}
