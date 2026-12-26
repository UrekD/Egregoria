use crate::gui::notifications::command_message;
use crate::gui::{ErrorTooltip, GuiState, Tool};
use crate::inputmap::{InputAction, InputMap, UnitInput};
use crate::rendering::immediate::{ImmediateDraw, SurfaceBatch};
use crate::rendering::GroundCell;
use crate::uiworld::UiWorld;
use geom::{vec2, LinearColor, Vec2, Vec3, OBB};
use goryak::{
    button_secondary, minrow, on_secondary_container, padxy, selectable_label_primary, textc,
};
use prototypes::Money;
use simulation::economy::Government;
use simulation::map::districts::{
    DCell, DistrictID, DistrictMeter, DistrictState, Districts, DISTRICT_CELL_M, PALETTE_LEN,
};
use simulation::map::{Environment, TerrainChunkID};
use simulation::world_command::{Rejection, WorldCommand};
use simulation::Simulation;
use std::collections::BTreeMap;
use std::sync::Arc;
use yakui::Color;

pub(crate) const PALETTE: [(&str, Color); PALETTE_LEN as usize] = [
    ("Blue", Color::rgb(74, 153, 230)),
    ("Orange", Color::rgb(240, 151, 66)),
    ("Green", Color::rgb(80, 175, 101)),
    ("Purple", Color::rgb(165, 121, 218)),
    ("Red", Color::rgb(226, 89, 92)),
    ("Teal", Color::rgb(54, 185, 171)),
    ("Yellow", Color::rgb(231, 193, 72)),
    ("Rose", Color::rgb(222, 131, 171)),
    ("Indigo", Color::rgb(110, 125, 219)),
    ("Rust", Color::rgb(188, 107, 76)),
    ("Lime", Color::rgb(146, 177, 68)),
    ("Mint", Color::rgb(107, 203, 151)),
    ("Sky", Color::rgb(99, 194, 221)),
    ("Plum", Color::rgb(170, 88, 154)),
    ("Sand", Color::rgb(199, 171, 130)),
    ("Slate", Color::rgb(137, 155, 175)),
];

pub(crate) fn swatch(index: u8) -> Color {
    PALETTE
        .get(usize::from(index))
        .map_or(Color::WHITE, |&(_, color)| color)
}

pub(crate) fn display_name(id: DistrictID, name: &str) -> String {
    if name.trim().is_empty() {
        format!("District {}", id.0)
    } else {
        name.to_owned()
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Brush {
    Paint,
    Unpaint,
}

struct Drag {
    start: Vec2,
    primary: UnitInput,
}

enum StrokeStart {
    Ray(geom::Ray3),
    Cell(Vec2),
}

pub(crate) struct DeferredStroke {
    start: StrokeStart,
    primary: UnitInput,
    target: Option<DistrictID>,
    end: Option<geom::Ray3>,
}

impl DeferredStroke {
    pub(crate) fn complete(&self) -> bool {
        self.end.is_some()
    }

    pub(crate) fn allowed(&self, input: &InputMap) -> bool {
        input.select_input_allowed(&self.primary)
    }

    pub(crate) fn released(&self, input: &InputMap, pointer: &engine::PointerFrame) -> bool {
        released(&self.primary, input, pointer)
    }

    pub(crate) fn finish(&mut self, ray: geom::Ray3) {
        self.end = Some(ray);
    }

    pub(crate) fn submit(self, sim: &Simulation, uiw: &UiWorld) {
        let districts = sim.read::<Districts>();
        let mut gui = uiw.write::<GuiState>();
        let panel = &mut gui.windows.districts;
        panel.refresh(uiw, &districts);
        draw_districts(sim, uiw, &districts, &mut panel.tool.overlay);
        drop(gui);
        let map = sim.map();
        let cell = |ray| {
            crate::inputmap::SurfaceHits::cast(map.environment(), ray)
                .nearest()
                .map(|hit| (hit.xy() / DISTRICT_CELL_M).floor())
        };
        let start = match self.start {
            StrokeStart::Ray(ray) => cell(ray),
            StrokeStart::Cell(start) => Some(start),
        };
        if let (Some(start), Some(end)) = (start, self.end.and_then(cell)) {
            quote_stroke(
                sim,
                uiw,
                &districts,
                paint_area(start, end),
                self.target,
                true,
            );
        } else {
            crate::session::notify(uiw, "The district stroke is outside the map.");
        }
    }
}

fn released(primary: &UnitInput, input: &InputMap, pointer: &engine::PointerFrame) -> bool {
    match primary {
        UnitInput::Mouse(button) => pointer.released_buttons.contains(button),
        _ => !input.select_input_held(primary),
    }
}

#[derive(Default)]
pub(crate) struct DistrictTool {
    pub(crate) selected: Option<DistrictID>,
    brush: Option<Brush>,
    drag: Option<Drag>,
    overlay: Option<DistrictOverlay>,
}

// Keep each surface batch within 65,536 vertices.
const MAX_BATCH_QUADS: usize = 16_384;

#[derive(Clone, Copy, PartialEq)]
struct OverlayKey {
    map: u64,
    terrain: (u64, u64),
    revision: u64,
}

struct DistrictOverlay {
    key: OverlayKey,
    view: Option<(geom::AABB, Option<Vec3>)>,
    chunks: BTreeMap<TerrainChunkID, DistrictChunk>,
}

#[derive(Clone, Copy, PartialEq)]
enum Detail {
    Ground,
    Tile,
}

impl Detail {
    fn at(eye: Option<Vec3>, chunk: TerrainChunkID) -> Self {
        // HeightmapRender switches away from the 4 m mesh at 2^(9+1) m
        // from the chunk center. Without a camera we show the whole map.
        if eye.is_some_and(|eye| eye.distance(chunk.center().z0()) < 1024.) {
            Self::Ground
        } else {
            Self::Tile
        }
    }
}

#[derive(PartialEq)]
struct ChunkKey {
    low: DCell,
    high: DCell,
    detail: Detail,
}

struct DistrictChunk {
    key: ChunkKey,
    fills: Vec<(OBB, f32, LinearColor)>,
    surfaces: Vec<Arc<SurfaceBatch>>,
}

impl DistrictTool {
    fn target(&self) -> Option<Option<DistrictID>> {
        match self.brush? {
            Brush::Paint => self.selected.map(Some),
            Brush::Unpaint => Some(None),
        }
    }

    pub(crate) fn defer(
        &mut self,
        input: &InputMap,
        pointer: &engine::PointerFrame,
        ray: geom::Ray3,
    ) -> Option<DeferredStroke> {
        let target = self.target()?;
        if let Some(drag) = &self.drag {
            if !released(&drag.primary, input, pointer) {
                return None;
            }
            let drag = self.drag.take()?;
            return Some(DeferredStroke {
                start: StrokeStart::Cell(drag.start),
                primary: drag.primary,
                target,
                end: Some(ray),
            });
        }
        Some(DeferredStroke {
            start: StrokeStart::Ray(ray),
            primary: input.select_press()?,
            target,
            end: None,
        })
    }

    pub(crate) fn unpaint(&mut self) {
        self.arm(Some(Brush::Unpaint));
    }

    pub(crate) fn activate(&mut self) {
        self.arm(self.selected.map(|_| Brush::Paint));
    }

    pub(crate) fn cancel(&mut self) {
        self.arm(None);
    }

    pub(crate) fn observe_input(
        &mut self,
        input: &InputMap,
        pointer: &engine::PointerFrame,
        owns_world_input: bool,
    ) -> bool {
        let blocked = !owns_world_input
            || pointer_blocked(input, pointer)
            || self
                .drag
                .as_ref()
                .is_some_and(|drag| !input.select_input_allowed(&drag.primary));
        if blocked {
            self.drag = None;
        }
        blocked
    }

    pub(crate) fn select(&mut self, id: DistrictID) {
        if self.selected != Some(id) {
            self.selected = Some(id);
            self.arm(Some(Brush::Paint));
        }
    }

    pub(crate) fn revalidate(&mut self, districts: &Districts) -> Result<(), Rejection> {
        let Some(id) = self.selected else {
            return Ok(());
        };
        let reason = match districts.defs.get(&id) {
            Some(district) if district.state == DistrictState::Active => return Ok(()),
            Some(_) => Rejection::DistrictRemoving,
            None => Rejection::UnknownDistrict,
        };
        self.selected = None;
        self.cancel();
        Err(reason)
    }

    fn arm(&mut self, brush: Option<Brush>) {
        self.brush = brush;
        self.drag = None;
    }
}

pub(crate) fn properties(uiw: &UiWorld, sim: &Simulation) {
    let districts = sim.read::<Districts>();
    let mut gui = uiw.write::<GuiState>();
    let panel = &mut gui.windows.districts;
    panel.refresh(uiw, &districts);
    let state = &mut panel.tool;
    let selected = state.selected.map(|id| (id, &districts.defs[&id]));
    padxy(12.0, 8.0, || {
        minrow(8.0, || {
            if button_secondary("Manage districts").show().clicked {
                panel.open ^= true;
            }
            if selected.is_some()
                && selectable_label_primary(state.brush == Some(Brush::Paint), "Paint").clicked
            {
                state.arm(Some(Brush::Paint));
            }
            if selectable_label_primary(state.brush == Some(Brush::Unpaint), "Unpaint").clicked {
                state.unpaint();
            }
            let hint = match (state.brush, selected) {
                (Some(Brush::Paint), Some((id, district))) => {
                    format!("Drag to paint {}", display_name(id, &district.name))
                }
                (Some(Brush::Unpaint), _) => "Drag to clear district cells".into(),
                (None, Some(_)) => "Choose Paint or Unpaint".into(),
                _ => "Select a district to paint".into(),
            };
            textc(on_secondary_container(), hint);
        });
    });
}

pub(crate) fn update(sim: &Simulation, uiw: &UiWorld) {
    let active = *uiw.read::<Tool>() == Tool::District;
    let districts = sim.read::<Districts>();
    let mut gui = uiw.write::<GuiState>();
    let panel = &mut gui.windows.districts;
    panel.refresh(uiw, &districts);
    let state = &mut panel.tool;
    if active || panel.open {
        draw_districts(sim, uiw, &districts, &mut state.overlay);
    } else {
        state.overlay = None;
    }
    if !active {
        state.cancel();
        return;
    }
    update_brush(sim, uiw, &districts, state);
}

// The district index is sorted by (x, y). Query only the visible rows of
// each visible column, even when the map is painted to its edges.
fn draw_districts(
    sim: &Simulation,
    uiw: &UiWorld,
    districts: &Districts,
    cache: &mut Option<DistrictOverlay>,
) {
    if districts.cells.is_empty() {
        *cache = None;
        return;
    }
    let map = sim.map();
    let env = map.environment();
    let (bounds, eye) = match uiw.try_read::<crate::rendering::OrbitCamera>() {
        Some(orbit) => {
            let Some(bounds) = crate::gui::overlays::view::bounds(&orbit.camera, &map) else {
                return;
            };
            (bounds, Some(orbit.camera.eye()))
        }
        None => (env.bounds(), None),
    };
    let key = OverlayKey {
        map: map.identity(),
        terrain: map.terrain_view_revision(),
        revision: districts.revision,
    };
    let overlay = cache.get_or_insert_with(|| DistrictOverlay {
        key,
        view: None,
        chunks: BTreeMap::new(),
    });
    if overlay.key != key {
        overlay.key = key;
        overlay.chunks.clear();
        overlay.view = None;
    }
    if overlay.view != Some((bounds, eye)) {
        overlay.refresh(bounds, eye, districts, env);
        overlay.view = Some((bounds, eye));
    }
    overlay.draw(&mut uiw.write::<ImmediateDraw>());
}

pub(crate) fn reuse_overlay(uiw: &UiWorld) {
    let gui = uiw.read::<GuiState>();
    let panel = &gui.windows.districts;
    if panel.open || *uiw.read::<Tool>() == Tool::District {
        if let Some(overlay) = &panel.tool.overlay {
            overlay.draw(&mut uiw.write::<ImmediateDraw>());
        }
    }
}

impl DistrictOverlay {
    fn refresh(
        &mut self,
        bounds: geom::AABB,
        eye: Option<Vec3>,
        districts: &Districts,
        env: &Environment,
    ) {
        // Clip boundary chunks to the visible cells. Interior chunks retain
        // their SurfaceBatch Arcs (and GPU buffers) through camera movement.
        self.chunks
            .retain(|id, _| id.bbox().intersection(bounds).area() > 0.);
        let cell = |p: Vec2| {
            let p = (p / DISTRICT_CELL_M).floor();
            (p.x as i32, p.y as i32)
        };
        let high = cell(bounds.ur);
        for id in env.covered_chunks(bounds) {
            let b = id.bbox();
            let last = cell(b.ur);
            let key = ChunkKey {
                low: cell(b.ll.max(bounds.ll)),
                high: (high.0.min(last.0 - 1), high.1.min(last.1 - 1)),
                detail: Detail::at(eye, id),
            };
            if self.chunks.get(&id).is_none_or(|chunk| chunk.key != key) {
                self.chunks
                    .insert(id, DistrictChunk::build(key, districts, env));
            }
        }
    }

    fn draw(&self, draw: &mut ImmediateDraw) {
        for chunk in self.chunks.values() {
            chunk.draw(draw);
        }
    }
}

impl DistrictChunk {
    fn draw(&self, draw: &mut ImmediateDraw) {
        for &(area, z, color) in &self.fills {
            draw.obb(area, z).color(color);
        }
        for batch in &self.surfaces {
            draw.surface(batch.clone());
        }
    }

    fn build(key: ChunkKey, districts: &Districts, env: &Environment) -> Self {
        let mut fills = Vec::new();
        let mut slopes = BTreeMap::<u8, Vec<[Vec3; 4]>>::new();
        let mut surfaces = Vec::new();
        let mut tiles = Vec::new();
        let m = DISTRICT_CELL_M;
        for x in key.low.0..=key.high.0 {
            let column = (x, key.low.1)..=(x, key.high.1);
            let mut cells = districts
                .cells
                .range(column)
                .filter_map(|(&(x, y), &id)| {
                    let district = districts.defs.get(&id)?;
                    if district.state != DistrictState::Active {
                        return None;
                    }
                    let center = vec2(x as f32 + 0.5, y as f32 + 0.5) * m;
                    cell_tiles(env, center, 0.4, key.detail, &mut tiles);
                    if let Some(z) = level(&tiles) {
                        Some((y, id, z))
                    } else {
                        let quads = slopes.entry(district.color).or_default();
                        if quads.len() + tiles.len() > MAX_BATCH_QUADS {
                            let color = linear_color(swatch(district.color)).a(0.35);
                            surfaces.push(SurfaceBatch::new(std::mem::take(quads), color));
                        }
                        quads.extend_from_slice(&tiles);
                        None
                    }
                })
                .peekable();

            // Merge only contiguous cells of the same district and height.
            while let Some((start, id, z)) = cells.next() {
                let mut end = start + 1;
                while cells.next_if_eq(&(end, id, z)).is_some() {
                    end += 1;
                }
                let center = vec2(x as f32 + 0.5, (start + end) as f32 * 0.5) * m;
                let area = OBB::new(center, Vec2::X, m, (end - start) as f32 * m);
                let color = linear_color(swatch(districts.defs[&id].color)).a(0.35);
                fills.push((area, z, color));
            }
        }
        for (index, quads) in slopes {
            if !quads.is_empty() {
                let color = linear_color(swatch(index)).a(0.35);
                surfaces.push(SurfaceBatch::new(quads, color));
            }
        }
        Self {
            key,
            fills,
            surfaces,
        }
    }
}

pub(crate) fn pointer_blocked(input: &InputMap, pointer: &engine::PointerFrame) -> bool {
    pointer.blocked
        || pointer.interrupted
        || input.act.contains(&InputAction::CameraRotate)
        || goryak::pointer_over_ui(input.screen.x, input.screen.y)
        || engine::pointer_over_egui(input.screen)
}

pub(crate) fn update_brush(
    sim: &Simulation,
    uiw: &UiWorld,
    districts: &Districts,
    state: &mut DistrictTool,
) {
    let input = uiw.read::<InputMap>();
    let pointer = engine::pointer_frame();
    if pointer_blocked(&input, &pointer) {
        state.drag = None;
        return;
    }

    let Some(target) = state.target() else { return };
    let map = sim.map();
    let env = map.environment();
    let hit = input
        .surface_hits(env)
        .water
        .map(|hit| hit.point)
        .or(input.unprojected);
    let Some(hit) = hit.filter(|p| p.is_finite()) else {
        state.drag = None;
        return;
    };
    let cell = (hit.xy() / DISTRICT_CELL_M).floor();
    let can_author = uiw.can_author();
    let (start, commit) = match state.drag.take() {
        Some(drag) if can_author && input.select_input_allowed(&drag.primary) => {
            let held = match &drag.primary {
                UnitInput::Mouse(button) => pointer.held_buttons.contains(button),
                primary => input.select_input_held(primary),
            };
            let released = released(&drag.primary, &input, &pointer);
            let start = if held || released { drag.start } else { cell };
            if held && !released {
                state.drag = Some(drag);
            }
            (start, released)
        }
        None if can_author => {
            state.drag = input.select_press().map(|primary| Drag {
                start: cell,
                primary,
            });
            (cell, false)
        }
        _ => (cell, false),
    };
    quote_stroke(sim, uiw, districts, paint_area(start, cell), target, commit);
}

fn quote_stroke(
    sim: &Simulation,
    uiw: &UiWorld,
    districts: &Districts,
    area: OBB,
    target: Option<DistrictID>,
    commit: bool,
) {
    let map = sim.map();
    let env = map.environment();
    let treasury = sim.read::<Government>().money;
    let mut draw = uiw.write::<ImmediateDraw>();
    let tooltip = match districts.prepare_paint(&map, &area, target, &mut DistrictMeter::default())
    {
        Ok(prepared) => {
            let refusal = affordability(prepared.cost, treasury).err();
            let brush_color = target.map_or(Color::rgb(237, 230, 215), |id| {
                swatch(districts.defs[&id].color)
            });
            let eye = uiw
                .try_read::<crate::rendering::OrbitCamera>()
                .map(|orbit| orbit.camera.eye());
            if refusal.is_some() {
                draw_preview(&mut draw, env, eye, &prepared.cells, refused_color());
            } else {
                let (unchanged, changed): (Vec<_>, Vec<_>) = prepared
                    .cells
                    .iter()
                    .copied()
                    .partition(|cell| districts.cells.get(cell).copied() == target);
                draw_preview(&mut draw, env, eye, &unchanged, LinearColor::gray(0.65));
                draw_preview(&mut draw, env, eye, &changed, linear_color(brush_color));
            }
            if commit && refusal.is_none() && !prepared.cells.is_empty() {
                uiw.commands().push(WorldCommand::DistrictPaint {
                    area,
                    district: target,
                });
            }
            let (action, overlap) = if target.is_some() {
                ("Paint", "replaced")
            } else {
                ("Unpaint", "cleared")
            };
            let count = prepared.cells.len();
            let unit = if count == 1 { "cell" } else { "cells" };
            let mut detail = format!("{action} {count} {unit} · {}", prepared.cost);
            if prepared.replaced != 0 {
                detail.push_str(&format!(" · {} {overlap}", prepared.replaced));
            }
            if prepared.freed != 0 {
                detail.push_str(&format!(" · {} free from removal", prepared.freed));
            }
            ErrorTooltip {
                detail: Some(detail),
                msg: refusal.map(|reason| command_message("DistrictPaint", reason)),
                isworld: true,
            }
        }
        Err(reason) => {
            draw_outline(
                &mut draw,
                env,
                &area,
                water_floor(env, &area),
                refused_color(),
            );
            ErrorTooltip::new(command_message("DistrictPaint", reason))
        }
    };
    if commit {
        if let Some(reason) = &tooltip.msg {
            crate::session::notify(uiw, reason.to_string());
        }
    }
    *uiw.write::<ErrorTooltip>() = tooltip;
}

/// Each gesture previews one grid-aligned command. P10-5 validates its maximum
/// side before rasterization, so even a drag across the map does bounded work.
fn paint_area(start: Vec2, end: Vec2) -> OBB {
    let ll = start.min(end) * DISTRICT_CELL_M;
    let ur = (start.max(end) + Vec2::splat(1.0)) * DISTRICT_CELL_M;
    let size = ur - ll;
    OBB::new((ll + ur) * 0.5, Vec2::X, size.x, size.y)
}

pub(crate) fn affordability(cost: Money, treasury: Money) -> Result<(), Rejection> {
    if cost > Money::ZERO && cost > treasury {
        Err(Rejection::InsufficientFunds)
    } else {
        Ok(())
    }
}

fn linear_color(color: Color) -> LinearColor {
    let color = color.to_linear();
    LinearColor::new(color.x, color.y, color.z, color.w)
}

fn refused_color() -> LinearColor {
    linear_color(Color::rgb(255, 104, 100))
}

// A district cell covers four 16 m terrain tiles. Sample the nine
// shared terrain nodes, but take water from inside each half-open tile.
fn cell_tiles(
    env: &Environment,
    center: Vec2,
    lift: f32,
    detail: Detail,
    tiles: &mut Vec<[Vec3; 4]>,
) {
    tiles.clear();
    let pitch = DISTRICT_CELL_M * 0.5;
    let origin = center - Vec2::splat(pitch);
    let upper = env.bounds().ur - Vec2::splat(0.01);
    let nodes: [Vec3; 9] = std::array::from_fn(|i| {
        let p = origin + vec2((i % 3) as f32, (i / 3) as f32) * pitch;
        p.z(env.true_height(p.min(upper)).unwrap_or_default())
    });
    for k in [0, 1, 3, 4] {
        let inside = nodes[k].xy() + Vec2::splat(pitch * 0.5);
        let water = env
            .water_surface_elevation(inside)
            .unwrap_or(f32::NEG_INFINITY);
        let corners = [k, k + 1, k + 4, k + 3].map(|n| nodes[n]);
        let [ll, lr, ur, ul] = corners;
        // A planar tile needs no subdivision unless it crosses the waterline.
        if detail == Detail::Tile
            || corners.iter().all(|p| p.z <= water)
            || (ll.z - lr.z == ul.z - ur.z && corners.iter().all(|p| p.z >= water))
        {
            // At distance emit exactly four quads (16 vertices) per cell.
            // Use the higher diagonal so the coarse triangles clear saddles.
            let mut quad = corners.map(|p| p.xy().z(p.z.max(water) + lift));
            if detail == Detail::Tile && quad[0].z + quad[2].z > quad[1].z + quad[3].z {
                quad.rotate_left(1);
            }
            tiles.push(quad);
            continue;
        }

        // Match the yards' LOD0 squares and diagonals. SurfaceBatch splits
        // corners 1 and 3, so rotate when the terrain splits 0 and 2.
        let step = GroundCell::SIZE;
        let count = (pitch / step) as usize;
        for y in 0..count {
            for x in 0..count {
                let base = ll.xy() + vec2(x as f32, y as f32) * step;
                let square = geom::AABB::new_ll_size(base, Vec2::splat(step));
                let mut quad = square.points().map(|p| {
                    let z = env.true_height(p.min(upper)).unwrap_or_default();
                    p.z(z.max(water) + lift)
                });
                if GroundCell::indices_at(base)[2] == 2 {
                    quad.rotate_left(1);
                }
                tiles.push(quad);
            }
        }
    }
}

fn level(tiles: &[[Vec3; 4]]) -> Option<f32> {
    let z = tiles[0][0].z;
    tiles.iter().flatten().all(|p| p.z == z).then_some(z)
}

fn draw_preview(
    draw: &mut ImmediateDraw,
    env: &Environment,
    eye: Option<Vec3>,
    cells: &[DCell],
    color: LinearColor,
) {
    let side = DISTRICT_CELL_M - 1.0;
    let mut tiles = Vec::new();
    let mut quads = Vec::new();
    let fill = color.a(0.38);
    for &(x, y) in cells {
        let center = vec2(x as f32 + 0.5, y as f32 + 0.5) * DISTRICT_CELL_M;
        let area = OBB::new(center, Vec2::X, side, side);
        let detail = Detail::at(eye, TerrainChunkID::new(center));
        cell_tiles(env, center, 0.55, detail, &mut tiles);
        if let Some(height) = level(&tiles) {
            draw.obb(area, height).color(fill);
        } else {
            if quads.len() + tiles.len() > MAX_BATCH_QUADS {
                draw.surface(SurfaceBatch::transient(std::mem::take(&mut quads), fill));
            }
            quads.extend_from_slice(&tiles);
        }
        draw_outline(draw, env, &area, water_floor(env, &area), color);
    }
    if !quads.is_empty() {
        draw.surface(SurfaceBatch::transient(quads, fill));
    }
}

fn water_floor(env: &Environment, area: &OBB) -> f32 {
    area.corners
        .iter()
        .filter_map(|&p| env.water_surface_elevation(p + (area.center() - p).normalize() * 0.5))
        .fold(f32::NEG_INFINITY, f32::max)
}

fn draw_outline(
    draw: &mut ImmediateDraw,
    env: &Environment,
    area: &OBB,
    water: f32,
    color: LinearColor,
) {
    let points = area
        .corners
        .map(|p| p.z(env.true_height(p).unwrap_or_default().max(water) + 0.8));
    draw.polyline(Vec::from(points), 1.3, true).color(color);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::inputmap::Bindings;
    use crate::rendering::immediate::OrderKind;
    use engine::{InputContext, Key, MouseButton};
    use geom::Polygon;
    use simulation::map::districts::District;

    fn fixture() -> (UiWorld, Simulation) {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let uiw = UiWorld::with_defaults();
        uiw.write::<InputMap>()
            .build_input_tree(&mut Bindings::default());
        (uiw, Simulation::new_authored_flat(1, 0).unwrap())
    }

    fn set_pointer(uiw: &UiWorld, x: f32, held: bool) {
        let mut raw = InputContext::default();
        raw.observe_mouse_button(MouseButton::Left, held);
        if held {
            raw.mouse.pressed.insert(MouseButton::Left);
        }
        pointer_frame(uiw, &raw, x, false);
    }

    fn pointer_frame(uiw: &UiWorld, raw: &InputContext, x: f32, captured: bool) {
        let mut input = uiw.write::<InputMap>();
        input.prepare_frame(raw, true, !captured);
        input.unprojected = Some(vec2(x, 48.0).z0());
        raw.pointer_frame(captured).publish();
    }

    fn district(state: DistrictState) -> District {
        District {
            name: "Riverside".into(),
            color: 2,
            policy: Default::default(),
            state,
        }
    }

    #[test]
    fn p10_7a_ctrl_changes_keep_the_original_drag_until_release() {
        let (uiw, sim) = fixture();
        let id = DistrictID(0);
        sim.write::<Districts>()
            .defs
            .insert(id, district(DistrictState::Active));
        let districts = sim.read::<Districts>();
        let mut state = DistrictTool::default();
        state.select(id);
        let mut raw = InputContext::default();
        raw.observe_mouse_button(MouseButton::Left, true);
        raw.mouse.pressed.insert(MouseButton::Left);
        pointer_frame(&uiw, &raw, 48.0, false);
        update_brush(&sim, &uiw, &districts, &mut state);
        assert!(uiw.commands().is_empty());

        raw.keyboard.pressed.insert(Key::Control);
        pointer_frame(&uiw, &raw, 80.0, false);
        assert!(uiw
            .read::<InputMap>()
            .act
            .contains(&InputAction::SecondarySelect));
        update_brush(&sim, &uiw, &districts, &mut state);
        assert!(uiw.commands().is_empty(), "Ctrl pressed during drag");

        raw.keyboard.pressed.remove(&Key::Control);
        pointer_frame(&uiw, &raw, 112.0, false);
        update_brush(&sim, &uiw, &districts, &mut state);
        assert!(uiw.commands().is_empty(), "Ctrl released during drag");

        raw.observe_mouse_button(MouseButton::Left, false);
        pointer_frame(&uiw, &raw, 144.0, false);
        update_brush(&sim, &uiw, &districts, &mut state);
        raw.end_frame();
        pointer_frame(&uiw, &raw, 144.0, false);
        update_brush(&sim, &uiw, &districts, &mut state);
        let commands = uiw.commands();
        let [WorldCommand::DistrictPaint { area, district }] = commands.as_ref() else {
            panic!("expected exactly one paint on release");
        };
        assert_eq!(*district, Some(id));
        assert_eq!(area.corners, paint_area(Vec2::XY, vec2(4.0, 1.0)).corners);
    }

    #[test]
    fn p10_7a_interrupted_drag_is_cancelled_even_with_a_release() {
        let (uiw, sim) = fixture();
        let id = DistrictID(0);
        sim.write::<Districts>()
            .defs
            .insert(id, district(DistrictState::Active));
        let districts = sim.read::<Districts>();
        let mut state = DistrictTool::default();
        state.select(id);
        set_pointer(&uiw, 48.0, true);
        update_brush(&sim, &uiw, &districts, &mut state);
        assert!(state.drag.is_some());
        let mut raw = InputContext::default();
        raw.focus_lost = true;
        raw.observe_mouse_button(MouseButton::Left, false);
        pointer_frame(&uiw, &raw, 80.0, false);
        update_brush(&sim, &uiw, &districts, &mut state);
        assert!(state.drag.is_none());
        assert!(uiw.commands().is_empty(), "committed an interrupted drag");
        raw.end_frame();
        pointer_frame(&uiw, &raw, 80.0, false);
        update_brush(&sim, &uiw, &districts, &mut state);
        assert!(uiw.commands().is_empty());
    }

    #[test]
    fn p10_7a_captured_release_is_cancelled() {
        let (uiw, sim) = fixture();
        let id = DistrictID(0);
        sim.write::<Districts>()
            .defs
            .insert(id, district(DistrictState::Active));
        let districts = sim.read::<Districts>();
        let mut state = DistrictTool::default();
        state.select(id);
        set_pointer(&uiw, 48.0, true);
        update_brush(&sim, &uiw, &districts, &mut state);
        let mut raw = InputContext::default();
        raw.observe_mouse_button(MouseButton::Left, false);
        pointer_frame(&uiw, &raw, 80.0, true);
        update_brush(&sim, &uiw, &districts, &mut state);
        assert!(state.drag.is_none());
        assert!(uiw.commands().is_empty(), "committed a captured release");
    }

    fn uneven_fixture(chunks: u16) -> (UiWorld, Simulation) {
        let (uiw, sim) = fixture();
        let mut env = Environment::new(chunks, chunks);
        env.terrain_apply(env.bounds(), |p| {
            if ((p.x / 16.) as i32 + (p.y / 16.) as i32) % 2 == 0 {
                10.
            } else {
                14.
            }
        });
        let mut map = simulation::map::Map::empty();
        assert!(map.install_environment(env));
        *sim.write::<simulation::map::Map>() = map;
        sim.write::<Districts>()
            .defs
            .insert(DistrictID(0), district(DistrictState::Active));
        (uiw, sim)
    }

    #[test]
    fn polish_district_zoom_changes_both_surfaces_without_moving_the_brush() {
        use crate::rendering::OrbitCamera;
        let (mut uiw, sim) = uneven_fixture(1);
        let id = DistrictID(0);
        sim.write::<Districts>().cells.insert((2, 2), id);
        let mut camera = geom::Camera::new(vec2(80., 80.).z(12.), 1280., 720.);
        camera.pitch = geom::Radians(1.5);
        let mut cache = None;
        let districts = sim.read::<Districts>();
        for (dist, expected) in [(200., 256), (1500., 16), (200., 256)] {
            camera.dist = dist;
            camera.update();
            uiw.insert(OrbitCamera::from_camera(camera));
            uiw.write::<ImmediateDraw>().orders.clear();
            draw_districts(&sim, &uiw, &districts, &mut cache);
            let area = paint_area(Vec2::splat(2.), Vec2::splat(2.));
            quote_stroke(&sim, &uiw, &districts, area, Some(id), false);
            let mut counts = Vec::new();
            for order in &uiw.read::<ImmediateDraw>().orders {
                if let OrderKind::Surface(batch) = &order.kind {
                    let (mut vertices, mut indices) = (Vec::new(), Vec::new());
                    batch.tessellate(&mut engine::Tesselator::new(
                        &mut vertices,
                        &mut indices,
                        None,
                        1.,
                    ));
                    counts.push(vertices.len());
                }
            }
            assert_eq!(counts, [expected; 2], "distance {dist}");
        }
    }

    #[test]
    fn polish_district_zoomed_out_pan_reuses_meshes_and_bounds_vertices() {
        // Near the normal zoom limit, then a synthetic overview of 57,600 cells.
        check_pan(64, 1480., 1.56, 65_536, 16_384);
        check_pan(240, 5700., 1.5707, 921_600, 61_440);
    }

    fn check_pan(side: i32, distance: f32, pitch: f32, cap: usize, new_vertices: usize) {
        use crate::rendering::OrbitCamera;
        let (mut uiw, sim) = uneven_fixture((side / 16 + 1) as u16);
        {
            let mut districts = sim.write::<Districts>();
            for x in 0..=side {
                for y in 0..side {
                    districts.cells.insert((x, y), DistrictID(0));
                }
            }
        }
        // Center the view inside a square of painted cells, with one extra
        // painted column ready to come into view on the second frame.
        let center = Vec2::splat(side as f32 * DISTRICT_CELL_M * 0.5);
        let mut camera = geom::Camera::new(center.z0(), 1080., 1080.);
        camera.yaw = geom::Radians(0.);
        camera.pitch = geom::Radians(pitch);
        camera.dist = distance;
        camera.update();
        uiw.insert(OrbitCamera::from_camera(camera));
        uiw.write::<GuiState>().windows.districts.open = true;
        let mut previous = Vec::new();
        let mut counts = Vec::new();
        let (mut vertices, mut indices) = (Vec::new(), Vec::new());
        for shift in [0., DISTRICT_CELL_M] {
            {
                let mut orbit = uiw.write::<OrbitCamera>();
                orbit.camera.pos.x += shift;
                orbit.camera.update();
                let bounds = crate::gui::overlays::view::bounds(&orbit.camera, &sim.map()).unwrap();
                assert_eq!(
                    (bounds.ll / DISTRICT_CELL_M).floor(),
                    vec2(shift / DISTRICT_CELL_M, 0.)
                );
                assert_eq!(
                    (bounds.ur / DISTRICT_CELL_M).floor(),
                    Vec2::splat((side - 1) as f32) + vec2(shift / DISTRICT_CELL_M, 0.)
                );
            }
            uiw.write::<ImmediateDraw>().orders.clear();
            update(&sim, &uiw);
            let mut current = Vec::new();
            let (mut total, mut fresh, mut uploads) = (0, 0, 0);
            for order in &uiw.read::<ImmediateDraw>().orders {
                let OrderKind::Surface(batch) = &order.kind else {
                    panic!("expected fully uneven terrain");
                };
                vertices.clear();
                indices.clear();
                batch.tessellate(&mut engine::Tesselator::new(
                    &mut vertices,
                    &mut indices,
                    None,
                    1.,
                ));
                assert!((17..=65_536).contains(&vertices.len()));
                total += vertices.len();
                // SurfaceBatch owns the OnceLock mesh. A new Arc allocation
                // means a new vertex/index upload on its first draw.
                if !previous.iter().any(|old| Arc::ptr_eq(old, batch)) {
                    fresh += vertices.len();
                    uploads += 1;
                }
                current.push(batch.clone());
            }
            eprintln!(
                "{side}x{side}, pan {shift} m: {total} vertices, {fresh} new, {uploads} uploads"
            );
            counts.push((total, fresh));
            previous = current;
        }
        assert_eq!(counts[0], (cap, cap));
        assert_eq!(counts[1], (cap, new_vertices));
    }

    #[test]
    fn polish_district_preview_batches_uneven_cells_by_color() {
        let (mut uiw, sim) = uneven_fixture(1);
        let mut camera = geom::Camera::new(vec2(80., 80.).z0(), 1280., 720.);
        camera.dist = 200.;
        camera.update();
        uiw.insert(crate::rendering::OrbitCamera::from_camera(camera));
        let id = DistrictID(0);
        for x in [1, 3] {
            sim.write::<Districts>().cells.insert((x, 1), id);
        }
        let area = paint_area(Vec2::XY, vec2(6., 1.));
        quote_stroke(&sim, &uiw, &sim.read::<Districts>(), area, Some(id), false);
        assert!(uiw.read::<ErrorTooltip>().msg.is_none());
        let mut batches = Vec::new();
        let mut outlines = 0;
        for order in &uiw.read::<ImmediateDraw>().orders {
            match &order.kind {
                OrderKind::Surface(batch) => {
                    let (mut vertices, mut indices) = (Vec::new(), Vec::new());
                    batch.tessellate(&mut engine::Tesselator::new(
                        &mut vertices,
                        &mut indices,
                        None,
                        1.,
                    ));
                    batches.push((vertices.len(), vertices[0].color));
                }
                OrderKind::PolyLine { .. } => outlines += 1,
                _ => panic!("expected preview surfaces and outlines"),
            }
        }
        assert_eq!(outlines, 6);
        assert_eq!(batches.len(), 2);
        batches.sort_by_key(|b| b.0);
        assert_eq!(
            batches[0],
            (2 * 64 * 4, LinearColor::gray(0.65).a(0.38).into())
        );
        assert_eq!(
            batches[1],
            (4 * 64 * 4, linear_color(swatch(2)).a(0.38).into())
        );
    }

    #[test]
    fn p10_7a_preview_fill_and_outline_clear_lake_surface() {
        let mut env = Environment::new(1, 1);
        env.terrain_apply(env.bounds(), |_| 0.0);
        let center = vec2(80.0, 80.0);
        env.fill_lake(&Polygon::centered_rect(center, 64.0, 64.0), 60, 4.0)
            .unwrap();
        let surface = env.water_surface_elevation(center).unwrap();
        assert!(surface > env.height(center).unwrap());
        let mut draw = ImmediateDraw::default();
        draw_preview(
            &mut draw,
            &env,
            Some(center.z0()),
            &[(2, 2)],
            LinearColor::gray(0.65),
        );
        let [fill, outline] = draw.orders.as_slice() else {
            panic!("expected a cell fill and outline");
        };
        assert!(matches!(fill.kind, OrderKind::OBB { z, .. } if z > surface));
        assert!(matches!(&outline.kind, OrderKind::PolyLine { points, .. }
            if points.iter().all(|p| p.z > surface)));
    }

    #[test]
    fn p10_7a_missing_district_clears_selection_and_reports_why() {
        let (uiw, sim) = fixture();
        let id = DistrictID(0);
        let mut districts = sim.write::<Districts>();
        districts.defs.insert(id, district(DistrictState::Active));
        let mut gui = uiw.write::<GuiState>();
        let panel = &mut gui.windows.districts;
        panel.tool.select(id);
        panel.tool.drag = Some(Drag {
            start: Vec2::XY,
            primary: UnitInput::Mouse(MouseButton::Left),
        });
        panel.refresh(&uiw, &districts);
        assert_eq!(panel.tool.selected, Some(id));
        assert!(panel.tool.drag.is_some());
        districts.defs.remove(&id);
        districts.revision += 1;
        panel.refresh(&uiw, &districts);
        assert!(panel.tool.selected.is_none());
        assert!(panel.tool.brush.is_none());
        assert!(panel.tool.drag.is_none());
        let io = uiw.read::<crate::uiworld::SaveLoadState>();
        assert_eq!(
            io.notice.as_ref().map(|(_, text)| text.as_str()),
            Some("The selected district no longer exists")
        );
    }

    #[test]
    fn district_tool_opens_panel_and_displays_active_cells() {
        let (uiw, sim) = fixture();
        let mut districts = sim.write::<Districts>();
        for (i, state) in [
            DistrictState::Active,
            DistrictState::Active,
            DistrictState::Removing,
        ]
        .into_iter()
        .enumerate()
        {
            let id = DistrictID(i as u32);
            districts.defs.insert(
                id,
                District {
                    color: i as u8,
                    ..district(state)
                },
            );
            districts.cells.insert((i as i32, 1), id);
        }
        drop(districts);
        crate::gui::toolbox::select_tool(
            &uiw,
            &sim,
            crate::gui::ToolSelection::parse("districts").unwrap(),
        );
        assert!(*uiw.read::<Tool>() == Tool::District);
        assert!(uiw.read::<GuiState>().windows.districts.open);
        update(&sim, &uiw);
        assert!(*uiw.read::<Tool>() == Tool::District);
        assert!(uiw.commands().is_empty());
        let draw = uiw.read::<ImmediateDraw>();
        let colors: Vec<_> = draw
            .orders
            .iter()
            .filter_map(|order| matches!(order.kind, OrderKind::OBB { .. }).then_some(order.color))
            .collect();
        assert_eq!(colors.len(), 2);
        assert_ne!(colors[0].r, colors[1].r);
    }

    #[test]
    fn district_overlay_survives_consecutive_drawable_blocked_frames() {
        let (uiw, sim) = fixture();
        let id = DistrictID(0);
        {
            let mut districts = sim.write::<Districts>();
            districts.defs.insert(id, district(DistrictState::Active));
            districts.cells.insert((1, 1), id);
        }
        uiw.write::<GuiState>().windows.districts.open = true;
        update(&sim, &uiw);
        assert_eq!(uiw.read::<ImmediateDraw>().orders.len(), 1);
        uiw.write::<crate::uiworld::SaveLoadState>()
            .authoring_blocked = true;
        set_pointer(&uiw, 48., true);
        for (active, open, drawable, expected) in [
            (false, true, true, 1),
            (false, true, true, 1),
            (true, false, true, 1),
            (true, false, true, 1),
            (true, false, false, 0),
            (false, false, true, 0),
        ] {
            *uiw.write::<Tool>() = if active { Tool::District } else { Tool::Hand };
            uiw.write::<GuiState>().windows.districts.open = open;
            uiw.write::<ImmediateDraw>().orders.clear();
            crate::game_loop::blocked_frame_zoning_reuse(&uiw, drawable);
            assert_eq!(uiw.read::<ImmediateDraw>().orders.len(), expected);
            assert!(uiw.read::<GuiState>().windows.districts.tool.drag.is_none());
            assert!(uiw.commands().is_empty());
        }
    }

    #[test]
    fn district_water_height_uses_the_four_interior_tiles() {
        let mut env = Environment::new(1, 1);
        env.terrain_apply(env.bounds(), |_| 0.);
        env.fill_lake(&Polygon::centered_rect(vec2(128., 80.), 64., 64.), 60, 4.)
            .unwrap();
        assert!(env.is_water(vec2(96., 80.)));
        assert!(!env.is_water(vec2(88., 80.)));
        for center in [vec2(80., 80.), vec2(112., 80.)] {
            let mut tiles = Vec::new();
            cell_tiles(&env, center, 0.4, Detail::Ground, &mut tiles);
            for tile in tiles {
                let inside = (tile[0].xy() + tile[2].xy()) * 0.5;
                let water = env
                    .water_surface_elevation(inside)
                    .unwrap_or(f32::NEG_INFINITY);
                for p in tile {
                    let z = env.true_height(p.xy()).unwrap().max(water) + 0.4;
                    assert_eq!(p.z, z);
                }
            }
        }
    }

    #[test]
    fn district_fill_and_preview_follow_four_metre_slope() {
        let mut env = Environment::new(1, 1);
        env.terrain_apply(env.bounds(), |p| 10. + p.x / 8.);
        check_district_surface(&env, 24);
    }

    #[test]
    fn polish_district_raised_center_follows_ground_triangles() {
        let mut env = Environment::new(1, 1);
        env.terrain_apply(env.bounds(), |p| {
            if p.xy() == vec2(80., 80.) {
                14.
            } else {
                10.
            }
        });
        // The heightmap stores quantized heights.
        let low = env.true_height(vec2(64., 64.)).unwrap();
        let high = env.true_height(vec2(80., 80.)).unwrap();
        assert!(high - low > 3.9);
        assert_eq!(
            env.true_height(vec2(72., 72.)),
            Some(low + (high - low) * 0.25)
        );
        check_district_surface(&env, 4 * 16 * 6);
    }

    fn check_district_surface(env: &Environment, expected_indices: usize) {
        let mut districts = Districts::default();
        let id = DistrictID(0);
        districts.defs.insert(id, district(DistrictState::Active));
        districts.cells.insert((2, 2), id);
        let key = ChunkKey {
            detail: Detail::Ground,
            low: (2, 2),
            high: (2, 2),
        };
        let overlay = DistrictChunk::build(key, &districts, env);
        let mut draw = ImmediateDraw::default();
        overlay.draw(&mut draw);
        draw_preview(
            &mut draw,
            env,
            Some(Vec3::ZERO),
            &[(2, 2)],
            LinearColor::WHITE,
        );
        let mut fills = 0;
        for order in draw.orders {
            let lift = if fills == 0 { 0.4 } else { 0.55 };
            let check = |p: Vec3| {
                assert!(
                    (p.z - env.true_height(p.xy()).unwrap() - lift).abs() < 0.01,
                    "fill at {p:?}"
                );
            };
            match order.kind {
                OrderKind::OBB { obb, z } => {
                    for p in obb.corners {
                        check(p.z(z));
                    }
                }
                OrderKind::Surface(batch) => {
                    let (mut vertices, mut indices) = (Vec::new(), Vec::new());
                    batch.tessellate(&mut engine::Tesselator::new(
                        &mut vertices,
                        &mut indices,
                        None,
                        1.,
                    ));
                    let mut cache = None;
                    let mut area = 0.;
                    for tri in indices.chunks_exact(3) {
                        let [a, b, c] =
                            [0, 1, 2].map(|i| Vec3::from(vertices[tri[i] as usize].position));
                        for p in [a, b, c] {
                            check(p);
                        }
                        let mid = (a + b + c) / 3.;
                        let ground =
                            GroundCell::at(&mut cache, mid.xy(), &|p| env.true_height(p)).unwrap();
                        assert!(
                            (mid.z - ground.height(mid.xy()) - lift).abs() < 0.001,
                            "triangle center {mid:?}, lift {lift}"
                        );
                        let twice_area = (b - a).cross(c - a).z;
                        assert!(twice_area > 0.);
                        area += twice_area / 2.;
                    }
                    assert_eq!(area, 32. * 32.);
                    assert_eq!(indices.len(), expected_indices);
                }
                _ => continue,
            }
            fills += 1;
        }
        assert_eq!(fills, 2);
    }

    #[test]
    #[ignore = "large populated city rendering measurement"]
    fn district_zoomed_out_100k_render_cost() {
        use std::time::Instant;
        let (uiw, _) = fixture();
        let scale = simulation::PopulationScale::try_new(16).unwrap();
        let mut sim = scenarios::perf_scale::render_grid_fixture(6250, scale).unwrap();
        assert_eq!(
            sim.population_scale().persons(sim.world().humans.len()),
            100_000
        );
        sim.write::<Government>().money = Money::new_bucks(100_000_000);
        for x in [0, 1, 2] {
            for y in [0, 1, 2] {
                WorldCommand::Terraform {
                    kind: simulation::map::TerraformKind::Elevation,
                    center: vec2(x as f32 + 0.5, y as f32 + 0.5) * 2560.,
                    radius: 2000.,
                    amount: 1900.,
                    level: 0.,
                    slope: None,
                }
                .apply(&mut sim);
                assert!(sim
                    .read::<simulation::world_command::CommandOutcomes>()
                    .last
                    .is_empty());
            }
        }
        WorldCommand::DistrictCreate {
            name: "Hill".into(),
            color: 2,
        }
        .apply(&mut sim);
        for x in (0..240).step_by(10) {
            for y in (0..240).step_by(10) {
                let start = vec2(x as f32, y as f32);
                WorldCommand::DistrictPaint {
                    area: paint_area(start, start + Vec2::splat(9.)),
                    district: Some(DistrictID(0)),
                }
                .apply(&mut sim);
            }
        }
        assert_eq!(sim.read::<Districts>().cells.len(), 57_600);
        // No camera in the test UI means the entire painted map is visible.
        uiw.write::<GuiState>().windows.districts.open = true;
        let start = Instant::now();
        update(&sim, &uiw);
        let cold = start.elapsed();
        let mut quads = 0;
        let mut vertices = Vec::new();
        let mut indices = Vec::new();
        let start = Instant::now();
        let orders = uiw.read::<ImmediateDraw>().orders.len();
        for order in &uiw.read::<ImmediateDraw>().orders {
            if let OrderKind::Surface(batch) = &order.kind {
                vertices.clear();
                indices.clear();
                batch.tessellate(&mut engine::Tesselator::new(
                    &mut vertices,
                    &mut indices,
                    None,
                    1.,
                ));
                quads += indices.len() / 6;
            }
        }
        let build = start.elapsed();
        let start = Instant::now();
        for _ in 0..100 {
            uiw.write::<ImmediateDraw>().orders.clear();
            update(&sim, &uiw);
            assert_eq!(uiw.read::<ImmediateDraw>().orders.len(), orders);
        }
        let warm = start.elapsed() / 100;
        eprintln!("100k residents, 57600 cells, {orders} orders, {quads} uneven quads, cold {cold:?}, mesh CPU {build:?}, cached {warm:?}/frame");
        assert!(quads > 4 * 50_000);
        assert!(orders < 1000);
    }

    #[test]
    fn district_overlay_batches_level_cells_and_refreshes_after_erase() {
        let (uiw, sim) = fixture();
        let id = DistrictID(0);
        let mut districts = sim.write::<Districts>();
        districts.defs.insert(id, district(DistrictState::Active));
        for x in 0..16 {
            for y in 0..16 {
                districts.cells.insert((x, y), id);
            }
        }
        drop(districts);
        uiw.write::<GuiState>().windows.districts.open = true;
        update(&sim, &uiw);
        assert_eq!(uiw.read::<ImmediateDraw>().orders.len(), 16);
        uiw.write::<ImmediateDraw>().orders.clear();
        {
            let mut districts = sim.write::<Districts>();
            districts.cells.remove(&(2, 4));
            districts.revision += 1;
        }
        update(&sim, &uiw);
        let draw = uiw.read::<ImmediateDraw>();
        assert_eq!(draw.orders.len(), 17);
        let erased = vec2(2.5, 4.5) * DISTRICT_CELL_M;
        assert!(draw.orders.iter().all(|order| matches!(&order.kind,
            OrderKind::OBB { obb, .. } if !obb.contains(erased))));
    }

    #[test]
    fn p10_7a_hover_quotes_overlap_and_emits_only_the_released_area() {
        let (uiw, sim) = fixture();
        let target = DistrictID(0);
        let other = DistrictID(1);
        let removing = DistrictID(2);
        {
            let mut districts = sim.write::<Districts>();
            districts
                .defs
                .insert(target, district(DistrictState::Active));
            districts
                .defs
                .insert(other, district(DistrictState::Active));
            districts
                .defs
                .insert(removing, district(DistrictState::Removing));
            districts.cells.insert((1, 1), other);
            districts.cells.insert((2, 1), removing);
        }
        let districts = sim.read::<Districts>();
        let mut state = DistrictTool::default();
        state.select(target);

        set_pointer(&uiw, 48.0, false);
        update_brush(&sim, &uiw, &districts, &mut state);
        assert_eq!(
            uiw.read::<ErrorTooltip>().detail.as_deref(),
            Some("Paint 1 cell · 1$ · 1 replaced")
        );
        assert!(!uiw.read::<ImmediateDraw>().orders.is_empty());
        assert!(uiw.commands().is_empty());

        set_pointer(&uiw, 48.0, true);
        update_brush(&sim, &uiw, &districts, &mut state);
        set_pointer(&uiw, 112.0, true);
        update_brush(&sim, &uiw, &districts, &mut state);
        assert_eq!(
            uiw.read::<ErrorTooltip>().detail.as_deref(),
            Some("Paint 3 cells · 2$ · 1 replaced · 1 free from removal")
        );
        assert!(uiw.commands().is_empty());

        set_pointer(&uiw, 112.0, false);
        update_brush(&sim, &uiw, &districts, &mut state);
        let commands = uiw.commands();
        let mut commands = commands.iter();
        let Some(command @ WorldCommand::DistrictPaint { area, district }) = commands.next() else {
            panic!("expected district paint");
        };
        assert_eq!(*district, Some(target));
        assert_eq!(
            area.corners,
            paint_area(Vec2::splat(1.0), vec2(3.0, 1.0)).corners
        );
        assert!(commands.next().is_none());
        assert_eq!(
            Government::quote_district_edit(command, &sim),
            Ok(Money::new_bucks(2))
        );
    }

    #[test]
    fn p10_7a_oversize_drag_and_unaffordable_unpaint_are_refused() {
        let (uiw, sim) = fixture();
        let id = DistrictID(0);
        {
            let mut districts = sim.write::<Districts>();
            districts.defs.insert(id, district(DistrictState::Active));
            districts.cells.insert((1, 1), id);
        }
        let districts = sim.read::<Districts>();
        let map = sim.map();
        let enormous = paint_area(Vec2::ZERO, Vec2::splat(1_000.0));
        let mut meter = DistrictMeter::default();
        assert_eq!(
            districts
                .prepare_paint(&map, &enormous, None, &mut meter)
                .err(),
            Some(Rejection::InvalidZone)
        );
        assert_eq!(meter.spent, 0);
        drop(map);

        sim.write::<Government>().money = Money::ZERO;
        let mut state = DistrictTool::default();
        state.arm(Some(Brush::Unpaint));
        set_pointer(&uiw, 48.0, true);
        update_brush(&sim, &uiw, &districts, &mut state);
        set_pointer(&uiw, 48.0, false);
        update_brush(&sim, &uiw, &districts, &mut state);
        assert_eq!(
            uiw.read::<ErrorTooltip>().detail.as_deref(),
            Some("Unpaint 1 cell · 1$ · 1 cleared")
        );
        assert_eq!(
            uiw.read::<ErrorTooltip>().msg.as_deref(),
            Some("Not enough money")
        );
        assert!(uiw.commands().is_empty());
        assert_eq!(
            uiw.read::<crate::uiworld::SaveLoadState>()
                .notice
                .as_ref()
                .map(|(_, msg)| msg.as_str()),
            Some("Not enough money"),
            "the reason should survive a cursor move"
        );

        sim.write::<Government>().money = Money::new_bucks(1);
        set_pointer(&uiw, 48.0, true);
        update_brush(&sim, &uiw, &districts, &mut state);
        set_pointer(&uiw, 48.0, false);
        update_brush(&sim, &uiw, &districts, &mut state);
        assert!(matches!(
            uiw.commands().as_ref(),
            [WorldCommand::DistrictPaint { district: None, .. }]
        ));
    }

    #[test]
    fn p10_7a_escape_and_removal_clear_in_flight_paint() {
        let (uiw, sim) = fixture();
        let id = DistrictID(0);
        sim.write::<Districts>()
            .defs
            .insert(id, district(DistrictState::Active));
        {
            let mut gui = uiw.write::<GuiState>();
            let tool = &mut gui.windows.districts.tool;
            tool.select(id);
            tool.drag = Some(Drag {
                start: Vec2::XY,
                primary: UnitInput::Mouse(MouseButton::Left),
            });
        }
        *uiw.write::<Tool>() = Tool::District;
        assert!(super::super::cancel_interaction(&uiw));
        {
            let mut gui = uiw.write::<GuiState>();
            let tool = &mut gui.windows.districts.tool;
            assert!(tool.brush.is_none());
            assert!(tool.drag.is_none());
            tool.activate();
            tool.drag = Some(Drag {
                start: Vec2::XY,
                primary: UnitInput::Mouse(MouseButton::Left),
            });
        }
        sim.write::<Districts>().defs.get_mut(&id).unwrap().state = DistrictState::Removing;
        let mut gui = uiw.write::<GuiState>();
        let panel = &mut gui.windows.districts;
        panel.refresh(&uiw, &sim.read::<Districts>());
        assert!(panel.tool.selected.is_none());
        assert!(panel.tool.brush.is_none());
        assert!(panel.tool.drag.is_none());
        let io = uiw.read::<crate::uiworld::SaveLoadState>();
        assert_eq!(
            io.notice.as_ref().map(|(_, text)| text.as_str()),
            Some("The selected district is being removed")
        );
    }
}
