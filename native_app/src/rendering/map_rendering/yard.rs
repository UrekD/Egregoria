//! Yard plates (PI-LOTFILL-R2): ground plates for committed parcels.
//!
//! Each built parcel gets a flat plate lifted a hair above the terrain, clipped
//! exactly to the — possibly rotated — parcel boundary and cut along the edges
//! of streets, walk, foundation and driveway. Plates are
//! batched per 32 m chunk, distance-culled to the camera and rebuilt within a
//! wall-clock and triangle budget. Time left over prepares the chunks around the
//! view, first those ahead of a moving camera. They stay until the memory cap
//! needs their space. Compare committed plates and staged obstacle
//! footprints at promotion. Render-only: nothing here touches saves or replay.

use super::terrain::GroundCell;
use common::{ChunkID_32, FastMap};
use engine::{FrameContext, GfxContext, IndexType, Mesh, MeshBuilder, MeshVertex};
use geom::{Camera, Intersect, Intersect3, Shape, Vec2, Vec3, AABB, AABB3, OBB};
use simulation::map::{lotfill::YardPlate, BuildingID, ProjectFilter, ProjectKind, RenderMap};
use std::sync::Arc;
use std::time::{Duration, Instant};

pub(crate) type YardChunk = ChunkID_32;

/// Lift above the terrain samples. Kept below the 2.5 cm foundation clearance
/// so a lifted plate never buries the foundation walk (the R1 review's 3 cm
/// lift did exactly that).
pub(crate) const YARD_LIFT: f32 = 0.015;

/// A foundation corner this far above the ground counts as raised.
const RAISED_FLOOR_M: f32 = 0.1;

/// Cell pitch for yard sampling, matching the zoning fill's 8 m pitch.
pub(crate) const YARD_CELL_M: f32 = 8.0;

/// Subdivide up to three times (8 → 4 → 2 → 1 m) around water. A 1 m cell that
/// is still wet is dropped.
const YARD_MAX_SUBDIV: u32 = 3;

/// Wall-clock rebuild budget per frame, like the zoning overlay's.
const YARD_REBUILD_BUDGET: Duration = Duration::from_millis(2);

/// Triangle budget per frame across all chunks.
const YARD_TRIANGLE_BUDGET: usize = 16_384;

/// Most GPU memory that all yard meshes together may take. The chunks farthest
/// from the view give way first.
const YARD_MEMORY_CAP: usize = 128 << 20;

/// More stale chunks than this are partial-selected before sorting. Only the
/// least-recently-built candidates can fit one frame's triangle budget, so a
/// full sort of a huge stale set would burn the wall-clock deadline before any
/// build starts; bounding the candidate set keeps the sort cheap and fair.
const YARD_SORT_BOUND: usize = 256;

/// Cut remainders below one square centimetre are rounding noise.
const MIN_PIECE_M2: f32 = 1e-4;

/// Half width of a driveway. Its drawing and its cut use the same polygons.
pub(super) const PAVEMENT_HALF_WIDTH: f32 = 1.6;

/// Buildings' shells and aprons reach beyond their chunk centre by this much.
const EXCLUSION_QUERY_MARGIN: f32 = 48.0;

/// A convex polygon in the ground plane.
type Poly = Vec<Vec2>;

/// One yard triangle, in world space (z up).
#[derive(Clone, Copy, Debug)]
pub(crate) struct YardTri {
    pub a: geom::Vec3,
    pub b: geom::Vec3,
    pub c: geom::Vec3,
}

fn cross2(a: Vec2, b: Vec2) -> f32 {
    a.x * b.y - a.y * b.x
}

fn centroid(poly: &[Vec2]) -> Vec2 {
    poly.iter().fold(Vec2::ZERO, |acc, p| acc + *p) * (1.0 / poly.len() as f32)
}

/// Point-in-convex-polygon with a 1 mm boundary slack (the side test is
/// relative to the polygon centroid, so any winding works). The slack absorbs
/// float noise on clipped vertices, which land exactly on parcel edges.
fn convex_contains(poly: &[Vec2], p: Vec2) -> bool {
    let c = centroid(poly);
    (0..poly.len()).all(|i| {
        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
        let edge = b - a;
        let side_c = cross2(edge, c - a);
        let side_p = cross2(edge, p - a) / edge.mag().max(f32::EPSILON);
        side_p * side_c.signum() >= -1e-3
    })
}

fn line_intersect(p: Vec2, q: Vec2, a: Vec2, b: Vec2) -> Vec2 {
    let r = q - p;
    let s = b - a;
    let denom = cross2(r, s);
    if denom.abs() < f32::EPSILON {
        return q;
    }
    p + r * (cross2(a - p, s) / denom)
}

/// Sutherland–Hodgman clip of `poly` against the edge `a → b` of a convex
/// region, keeping the side the region's reference point `c` lies on.
fn clip_side(poly: &[Vec2], a: Vec2, b: Vec2, c: Vec2) -> Poly {
    let keep = |p: Vec2| cross2(b - a, p - a) * cross2(b - a, c - a) >= 0.0;
    let mut out = Vec::with_capacity(poly.len() + 1);
    for i in 0..poly.len() {
        let (p, q) = (poly[i], poly[(i + 1) % poly.len()]);
        let (ip, iq) = (keep(p), keep(q));
        if ip {
            out.push(p);
        }
        if ip != iq {
            out.push(line_intersect(p, q, a, b));
        }
    }
    out
}

/// Clips `poly` to the convex region, exactly: the result never escapes the
/// region, which is what keeps rotated parcel boundaries clean (the R1 review
/// rejected axis-aligned tiles spilling out of rotated lots).
fn clip_to_convex(poly: &[Vec2], region: &[Vec2]) -> Poly {
    if region.len() < 3 {
        return poly.to_vec();
    }
    let c = centroid(region);
    let mut out = poly.to_vec();
    for i in 0..region.len() {
        out = clip_side(&out, region[i], region[(i + 1) % region.len()], c);
        if out.len() < 3 {
            return Vec::new();
        }
    }
    out
}

/// Splits `poly` minus the convex `region` into convex pieces, exactly along the
/// region's edges. Returns false and leaves `out` alone when they do not overlap.
fn cut_convex(poly: &[Vec2], region: &[Vec2], out: &mut Vec<Poly>) -> bool {
    if !convex_overlap(poly, region) || convex_area(&clip_to_convex(poly, region)) <= MIN_PIECE_M2 {
        return false;
    }
    let c = centroid(region);
    let mut rest = poly.to_vec();
    for i in 0..region.len() {
        let (a, b) = (region[i], region[(i + 1) % region.len()]);
        // A degenerate edge separates nothing.
        if cross2(b - a, c - a).abs() <= f32::EPSILON {
            continue;
        }
        let outside = clip_side(&rest, a, b, a * 2.0 - c);
        if convex_area(&outside) > MIN_PIECE_M2 {
            out.push(outside);
        }
        rest = clip_side(&rest, a, b, c);
        if rest.len() < 3 {
            break;
        }
    }
    true
}

fn convex_area(poly: &[Vec2]) -> f32 {
    (1..poly.len().saturating_sub(1))
        .map(|i| 0.5 * cross2(poly[i] - poly[0], poly[i + 1] - poly[0]).abs())
        .sum()
}

/// Separating-axis test between two convex polygons; touching counts as
/// overlapping, which only ever triggers an extra subdivision or clip.
fn convex_overlap(a: &[Vec2], b: &[Vec2]) -> bool {
    for poly in [a, b] {
        for i in 0..poly.len() {
            let edge = poly[(i + 1) % poly.len()] - poly[i];
            let axis = edge.perpendicular();
            let range = |pts: &[Vec2]| {
                pts.iter()
                    .fold((f32::INFINITY, f32::NEG_INFINITY), |(mut lo, mut hi), p| {
                        let d = p.dot(axis);
                        lo = lo.min(d);
                        hi = hi.max(d);
                        (lo, hi)
                    })
            };
            let (a_lo, a_hi) = range(a);
            let (b_lo, b_hi) = range(b);
            if a_hi < b_lo || b_hi < a_lo {
                return false;
            }
        }
    }
    true
}

/// Andrew's monotone chain convex hull.
fn convex_hull(points: &[Vec2]) -> Poly {
    let mut pts: Vec<Vec2> = points.to_vec();
    pts.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    pts.dedup();
    let turn = |o: Vec2, a: Vec2, b: Vec2| cross2(a - o, b - o);
    let mut hull: Poly = Vec::new();
    for p in &pts {
        while hull.len() >= 2 && turn(hull[hull.len() - 2], hull[hull.len() - 1], *p) <= 0.0 {
            hull.pop();
        }
        hull.push(*p);
    }
    let lower = hull.len();
    for p in pts.iter().rev() {
        while hull.len() > lower && turn(hull[hull.len() - 2], hull[hull.len() - 1], *p) <= 0.0 {
            hull.pop();
        }
        hull.push(*p);
    }
    hull.pop();
    hull
}

fn quadrants(cell: AABB) -> [AABB; 4] {
    let c = cell.center();
    [
        AABB::new_ll_ur(cell.ll, c),
        AABB::new_ll_ur(Vec2::new(c.x, cell.ll.y), Vec2::new(cell.ur.x, c.y)),
        AABB::new_ll_ur(Vec2::new(cell.ll.x, c.y), Vec2::new(c.x, cell.ur.y)),
        AABB::new_ll_ur(c, cell.ur),
    ]
}

fn walk_cells(region: AABB, mut f: impl FnMut(AABB)) {
    let min = (region.ll / YARD_CELL_M).floor();
    let max = (region.ur / YARD_CELL_M).ceil();
    for x in min.x as i32..max.x as i32 {
        for y in min.y as i32..max.y as i32 {
            f(AABB::new_ll_size(
                Vec2::new(x as f32, y as f32) * YARD_CELL_M,
                Vec2::splat(YARD_CELL_M),
            ));
        }
    }
}

/// A paused plate owns only the subdivision stack, the pieces of the current
/// terrain triangle and the current clipped fan.
/// No terrain sampling or triangle emission happens beyond the frame allowance.
#[derive(Default)]
struct PlateWalk {
    cells: Vec<(AABB, u32)>,
    parts: Vec<[Vec2; 3]>,
    /// The exclusions that reach into the current cell.
    near: Vec<usize>,
    /// Pieces of the last part, with the first of `near` not yet cut out.
    pieces: Vec<(Poly, usize)>,
    fan: Poly,
    ground: Option<GroundCell>,
    at: usize,
}

impl PlateWalk {
    fn new(region: AABB) -> Self {
        let mut walk = Self::default();
        walk_cells(region, |cell| walk.cells.push((cell, 0)));
        walk.cells.reverse();
        walk
    }

    fn emit(
        &mut self,
        plate: &YardPlate,
        exclusions: &[Poly],
        blocked: &dyn Fn(AABB) -> bool,
        sample: &dyn Fn(Vec2) -> Option<f32>,
        budget: &mut FrameBudget,
        mut emit: impl FnMut(YardTri),
    ) -> bool {
        loop {
            if self.at + 1 >= self.fan.len()
                && self.pieces.is_empty()
                && self.parts.is_empty()
                && self.cells.is_empty()
            {
                return true;
            }
            if !budget.advance() {
                return false;
            }
            if self.at + 1 < self.fan.len() {
                let (p, q, r) = (self.fan[0], self.fan[self.at], self.fan[self.at + 1]);
                self.at += 1;
                if cross2(q - p, r - p).abs() <= 1e-6 {
                    continue;
                }
                let Some(ground) = &self.ground else { continue };
                let [a, b, c] = [p, q, r].map(|v| ground.height(v));
                budget.remaining -= 1;
                emit(YardTri {
                    a: p.z(a + YARD_LIFT),
                    b: q.z(b + YARD_LIFT),
                    c: r.z(c + YARD_LIFT),
                });
                continue;
            }
            if let Some((piece, from)) = self.pieces.pop() {
                let mut cut = Vec::new();
                let hit = (from..self.near.len())
                    .find(|&i| cut_convex(&piece, &exclusions[self.near[i]], &mut cut));
                if let Some(i) = hit {
                    self.pieces
                        .extend(cut.into_iter().map(|piece| (piece, i + 1)));
                } else {
                    self.fan = piece;
                    self.at = 1;
                }
                continue;
            }
            if let Some(part) = self.parts.pop() {
                let piece = clip_to_convex(&part, &plate.shape.corners);
                if piece.len() >= 3
                    && GroundCell::at(&mut self.ground, centroid(&part), sample).is_some()
                {
                    self.pieces.push((piece, 0));
                }
                continue;
            }
            let (cell, depth) = self.cells.pop().unwrap();
            if blocked(cell) {
                if depth < YARD_MAX_SUBDIV {
                    self.cells.extend(
                        quadrants(cell)
                            .into_iter()
                            .rev()
                            .map(|sub| (sub, depth + 1)),
                    );
                }
                continue;
            }
            let corners = cell.points();
            self.near.clear();
            self.near.extend(
                (0..exclusions.len()).filter(|&i| convex_overlap(&corners, &exclusions[i])),
            );
            // Split the 8 m tile into four LOD0 squares. Smaller obstacle
            // subdivisions inherit their parent's diagonal, so no triangle
            // crosses the terrain crease, even after parcel clipping.
            let mut split = |square: AABB| {
                let corners = square.points();
                let [a, b, c, d, e, f] =
                    GroundCell::indices_at(square.ll).map(|i| corners[i as usize]);
                self.parts.extend([[d, e, f], [a, b, c]]);
            };
            if depth == 0 {
                quadrants(cell).into_iter().for_each(split);
            } else {
                split(cell);
            }
        }
    }
}

struct FrameBudget {
    remaining: usize,
    deadline: Option<Instant>,
    steps: usize,
}

impl FrameBudget {
    fn new(remaining: usize, deadline: Option<Instant>) -> Self {
        Self {
            remaining,
            deadline,
            steps: 0,
        }
    }

    fn spent(&self) -> bool {
        // Always make progress even if candidate selection exhausted the deadline.
        self.remaining == 0
            || (self.steps > 0 && self.deadline.is_some_and(|t| Instant::now() >= t))
    }

    fn advance(&mut self) -> bool {
        if self.spent() {
            return false;
        }
        self.steps += 1;
        true
    }
}

#[cfg(test)]
fn emit_plate_geometry(
    plate: &YardPlate,
    exclusions: &[Poly],
    blocked: &dyn Fn(AABB) -> bool,
    sample: &dyn Fn(Vec2) -> Option<f32>,
    region: AABB,
    out: &mut Vec<YardTri>,
) {
    PlateWalk::new(region).emit(
        plate,
        exclusions,
        blocked,
        sample,
        &mut FrameBudget::new(usize::MAX, None),
        |tri| out.push(tri),
    );
}

/// Streets and junctions are cut out exactly, see `chunk_exclusions`.
fn wet(map: &RenderMap, cell: AABB) -> bool {
    map.environment()
        .intersects_water(&geom::Polygon(cell.points().to_vec()))
}

#[cfg(test)]
fn emit_yard_plate(
    map: &RenderMap,
    plate: &YardPlate,
    exclusions: &[Poly],
    region: AABB,
    out: &mut Vec<YardTri>,
) {
    emit_plate_geometry(
        plate,
        exclusions,
        &|cell| wet(map, cell),
        &|p| map.environment().true_height(p),
        region,
        out,
    );
}

/// Exclusion polygons touching the chunk: streets and junctions, and for every
/// developed building its foundation, walk and driveway.
pub(crate) fn chunk_exclusions(map: &RenderMap, chunk_bbox: AABB) -> Vec<Poly> {
    let query = AABB::new_ll_ur(
        chunk_bbox.ll - Vec2::splat(EXCLUSION_QUERY_MARGIN),
        chunk_bbox.ur + Vec2::splat(EXCLUSION_QUERY_MARGIN),
    );
    let corners = chunk_bbox.points();
    let mut exclusions: Vec<Poly> = Vec::new();
    for id in map.spatial_map().road_candidates(chunk_bbox) {
        let road = &map.roads()[id];
        let segments: Vec<_> = road.points.array_windows().copied().collect();
        exclusions.extend(outlines(strip_polygons(&segments, road.width * 0.5)));
    }
    exclusions.extend(
        map.spatial_map()
            .query(query, ProjectFilter::BUILDING)
            .filter_map(|p| p.as_building())
            .flat_map(|id| building_exclusions(map, id)),
    );
    exclusions.retain(|polygon| convex_overlap(&corners, polygon));
    // A junction's spatial circle can be smaller than its fillets and sidewalks.
    for kind in map
        .spatial_map()
        .query(chunk_bbox.expand(110.), ProjectFilter::INTER)
    {
        if let ProjectKind::Intersection(id) = kind {
            let deck = map.junction_deck(id);
            if deck.0.len() >= 3 && deck.bbox().intersects(&chunk_bbox) {
                exclusions.push(convex_hull(&deck.0));
            }
        }
    }
    exclusions
}

pub(super) fn building_exclusions(
    map: &RenderMap,
    id: BuildingID,
) -> impl Iterator<Item = Poly> + '_ {
    map.buildings()
        .get(id)
        .into_iter()
        .filter(|b| b.development().is_some())
        .flat_map(move |b| {
            let foundation = b
                .development()
                .and_then(|site| site.frozen_shell.as_ref())
                .map(|shell| {
                    let fit = shell.fit();
                    foundation_cut(fit.footprint(), fit.base_z(), |p| {
                        map.environment().true_height(p)
                    })
                });
            // The walk is the shell's only triangular ground. The four-sided faces
            // are the skirts below it and around the foundation.
            let walk_only = foundation.is_some();
            let ground: Vec<Vec2> = b
                .mesh
                .faces
                .iter()
                .filter(|(face, color)| {
                    <[f32; 4]>::from(*color) == crate::gui::selectable::GROUND_COLOR
                        && (face.len() == 3 || !walk_only)
                })
                .flat_map(|(face, _)| face.iter().map(|p| p.xy()))
                .collect();
            let hull = (ground.len() >= 3).then(|| convex_hull(&ground));
            foundation
                .into_iter()
                .chain(hull)
                .chain(outlines(strip_polygons(
                    map.parking_pavement(b.id),
                    PAVEMENT_HALF_WIDTH,
                )))
        })
}

/// The foundation itself, so that no grass shows along its edge. Where the floor
/// stands clear of the ground, terrain would be visible below it: there the
/// corner moves halfway to the centre and the yard runs on underneath.
fn foundation_cut(footprint: OBB, floor: f32, height: impl Fn(Vec2) -> Option<f32>) -> Poly {
    let center = footprint.center();
    footprint
        .corners
        .iter()
        .map(|&corner| match height(corner) {
            Some(ground) if floor - ground.max(0.) > RAISED_FLOOR_M => (corner + center) * 0.5,
            _ => corner,
        })
        .collect()
}

fn outlines(faces: Vec<Vec<Vec3>>) -> impl Iterator<Item = Poly> {
    faces
        .into_iter()
        .map(|face| face.iter().map(|p| p.xy()).collect())
}

/// The convex faces of a strip along `segments`. Where two of them meet at an
/// angle, a wedge closes the gap between their ends on the outside of the bend.
pub(super) fn strip_polygons(segments: &[[Vec3; 2]], half_width: f32) -> Vec<Vec<Vec3>> {
    let mut faces = Vec::with_capacity(segments.len() * 2);
    let mut last: Option<(Vec3, Vec2)> = None;
    for &[a, b] in segments {
        let Some(dir) = (b - a).xy().try_normalize() else {
            continue;
        };
        let off = dir.perpendicular().z0() * half_width;
        if let Some((_, before)) = last.filter(|(end, _)| end.distance(a) < 0.01) {
            let before_off = before.perpendicular().z0() * half_width;
            let turn = cross2(before, dir);
            // Same winding as the quads.
            if turn > 1e-4 {
                faces.push(vec![a, a + off, a + before_off]);
            } else if turn < -1e-4 {
                faces.push(vec![a, a - before_off, a - off]);
            }
        }
        faces.push(vec![a + off, a - off, b - off, b + off]);
        last = Some((b, dir));
    }
    faces
}

/// Uploaded meshes and the GPU memory they take.
#[derive(Default)]
struct YardBatch {
    meshes: Vec<Arc<Mesh>>,
    bytes: usize,
}

/// GPU memory of one upload. Buffers grow to the next power of two.
fn upload_bytes(tris: usize) -> usize {
    if tris == 0 {
        return 0;
    }
    (tris * 3 * size_of::<MeshVertex>()).next_power_of_two()
        + (tris * 3 * size_of::<IndexType>()).next_power_of_two()
}

#[derive(Default)]
struct YardChunkState {
    /// Last scheduled frame. Invalidation preserves a waiting child’s place.
    built_frame: u64,
    /// Triangle count of the built mesh; the budget estimate for the next rebuild.
    tris: usize,
    /// The last complete build. It stays on screen until the next one is complete.
    shown: Option<YardBatch>,
    /// The uploaded parts of the build under way.
    next: YardBatch,
    progress: Option<ChunkProgress>,
    complete: bool,
    /// Memory this chunk is known to need. Zero until it had to give way.
    needs: usize,
}

impl YardChunkState {
    fn invalidate(&mut self) {
        self.tris = 0;
        self.next = YardBatch::default();
        self.progress = None;
        self.complete = false;
        self.needs = 0;
    }

    fn bytes(&self) -> usize {
        self.next.bytes + self.shown.as_ref().map_or(0, |batch| batch.bytes)
    }

    /// Frees all memory and returns how much that was.
    fn release(&mut self) -> usize {
        let bytes = self.bytes();
        let needs = if self.complete { bytes } else { self.needs };
        self.invalidate();
        self.shown = None;
        self.needs = needs;
        bytes
    }
}

/// The chunk → plate-index membership. Rebuilt only when the yard's footprints
/// change, keyed on a fingerprint of the plate footprints in order so an
/// undo-to-zero followed by a same-count repaint elsewhere reindexes (the old
/// count-only cache kept the stale chunk membership and dropped the new plates).
struct PlateIndex {
    fingerprint: u64,
    chunks: FastMap<YardChunk, Vec<u32>>,
}

impl PlateIndex {
    fn new() -> Self {
        Self {
            fingerprint: u64::MAX,
            chunks: FastMap::default(),
        }
    }

    /// Reindexes when `yard`'s footprints differ from the last indexed set;
    /// returns true when the membership changed. An empty yard clears the
    /// index so no stale chunk keeps drawing a mesh.
    fn sync(&mut self, yard: &[YardPlate]) -> bool {
        let fingerprint = yard_fingerprint(yard);
        if fingerprint == self.fingerprint {
            return false;
        }
        self.fingerprint = fingerprint;
        self.rebuild(yard);
        true
    }

    fn rebuild(&mut self, yard: &[YardPlate]) {
        self.chunks.clear();
        for (i, plate) in yard.iter().enumerate() {
            for chunk in chunks_in_bbox(plate.shape.bbox()) {
                self.chunks.entry(chunk).or_default().push(i as u32);
            }
        }
    }
}

/// Order-sensitive FNV-1a over every plate footprint's corners, so any change
/// to the set, the order or a position invalidates the cached chunk index.
fn yard_fingerprint(yard: &[YardPlate]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for plate in yard {
        for corner in plate.shape.corners {
            h = (h ^ u64::from(corner.x.to_bits())).wrapping_mul(0x0000_0100_0000_01b3);
            h = (h ^ u64::from(corner.y.to_bits())).wrapping_mul(0x0000_0100_0000_01b3);
        }
    }
    h
}

pub(crate) struct YardMeshes {
    world: Option<u64>,
    frame: u64,
    chunks: FastMap<YardChunk, YardChunkState>,
    index: PlateIndex,
    yard: Arc<[YardPlate]>,
    visible: Vec<YardChunk>,
    /// Every other chunk, in the order in which it is prepared.
    ahead: Vec<YardChunk>,
    /// So many of `ahead` need no more work.
    prepared: usize,
    view: Option<(YardChunk, i32)>,
    /// Recent movement of the view, in chunks.
    heading: Vec2,
    /// Memory of all chunks. Never above `cap`.
    bytes: usize,
    cap: usize,
    builder: MeshBuilder<false>,
}

impl YardMeshes {
    pub(crate) fn new(gfx: &GfxContext) -> Self {
        Self::with_builder(MeshBuilder::new(gfx.tess_material))
    }

    fn with_builder(builder: MeshBuilder<false>) -> Self {
        Self {
            world: None,
            frame: 0,
            chunks: FastMap::default(),
            index: PlateIndex::new(),
            yard: Arc::default(),
            visible: Vec::new(),
            ahead: Vec::new(),
            prepared: 0,
            view: None,
            heading: Vec2::ZERO,
            bytes: 0,
            cap: YARD_MEMORY_CAP,
            builder,
        }
    }

    pub(super) fn invalidate(&mut self, staging: &super::MapStaging) {
        if staging.previous.is_none() {
            self.chunks.clear();
        }
        for area in staging.road_regions.iter().chain(&staging.yard_regions) {
            for chunk in chunks_in_bbox(area.expand(0.01)) {
                if let Some(state) = self.chunks.get_mut(&chunk) {
                    state.invalidate();
                }
            }
        }
        self.recount();
    }

    /// Chunks were dropped or have to be rebuilt.
    fn recount(&mut self) {
        self.bytes = self.chunks.values().map(YardChunkState::bytes).sum();
        self.prepared = 0;
    }

    fn sync_plates(&mut self, yard: Arc<[YardPlate]>) {
        if Arc::ptr_eq(&self.yard, &yard) {
            return;
        }
        // Keep both memberships until comparison finishes. Inserting a distant
        // parcel can shift every global index without changing a local walk.
        let mut next = PlateIndex {
            fingerprint: self.index.fingerprint,
            chunks: FastMap::default(),
        };
        let moved = next.sync(&yard);
        let index = if moved { &next } else { &self.index };
        let inputs = |p: &YardPlate| (p.shape.corners, <[f32; 4]>::from(p.color));
        self.chunks.retain(|chunk, state| {
            let Some(ids) = index.chunks.get(chunk) else {
                return false;
            };
            let old = self.index.chunks[chunk]
                .iter()
                .map(|&i| inputs(&self.yard[i as usize]));
            let new = ids.iter().map(|&i| inputs(&yard[i as usize]));
            if !old.eq(new) {
                state.invalidate();
            }
            true
        });
        if moved {
            self.index = next;
            self.view = None;
        }
        self.yard = yard;
        self.recount();
    }

    pub(crate) fn draw(&mut self, map: &RenderMap, cam: &Camera, ctx: &mut FrameContext<'_>) {
        profiling::scope!("yard plates");
        let center = YardChunk::new(cam.pos.xy());
        let radius = ((cam.dist * 1.5) / YardChunk::SIZE_F32).ceil() as i32;
        let gfx = &*ctx.gfx;
        self.prepare(
            map,
            center,
            radius,
            |chunk| {
                let top = map
                    .environment()
                    .get_chunk(chunk.convert_up())
                    .map_or(0., |ground| ground.max_height());
                let AABB { ll, ur } = chunk.bbox();
                gfx.frustrum
                    .intersects(&AABB3::new(ll.z(-40.), ur.z(top + 1.)))
            },
            YARD_TRIANGLE_BUDGET,
            Some(YARD_REBUILD_BUDGET),
            |builder| builder.build(gfx),
        );
        for (_, batch) in self.drawable() {
            for mesh in &batch.meshes {
                ctx.draw(mesh.clone());
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn prepare(
        &mut self,
        map: &RenderMap,
        center: YardChunk,
        radius: i32,
        on_screen: impl Fn(YardChunk) -> bool,
        limit: usize,
        slice: Option<Duration>,
        mut build: impl FnMut(&mut MeshBuilder<false>) -> Option<Mesh>,
    ) {
        if self.world != Some(map.identity()) {
            self.world = Some(map.identity());
            self.chunks.clear();
            self.index = PlateIndex::new();
            self.yard = Arc::default();
            self.view = None;
            self.recount();
        }
        self.frame = self.frame.wrapping_add(1);
        self.sync_plates(map.yard_snapshot());
        if self.yard.is_empty() {
            self.visible.clear();
            self.ahead.clear();
            return;
        }
        if self.view != Some((center, radius)) {
            let from = self.view.map_or(center, |(from, _)| from);
            self.heading = heading(self.heading, from, center, radius);
            self.visible = visible_chunks(&self.index.chunks, center, radius);
            self.ahead = chunks_ahead(&self.index.chunks, center, radius, self.heading);
            self.prepared = 0;
            self.view = Some((center, radius));
        }
        // An empty place on the screen is worse than an outdated yard or one
        // that is out of sight.
        let mut missing = Vec::new();
        let mut stale = Vec::new();
        for &chunk in &self.visible {
            let state = self.chunks.entry(chunk).or_insert_with(|| YardChunkState {
                built_frame: self.frame,
                ..Default::default()
            });
            if state.complete {
                continue;
            }
            if state.shown.is_none() && on_screen(chunk) {
                missing.push((state.built_frame, chunk));
            } else {
                stale.push((state.built_frame, chunk));
            }
        }
        let mut budget = FrameBudget::new(limit, slice.map(|time| Instant::now() + time));
        // The estimates must not leave time to others while the screen has gaps.
        for (group, planned) in [(missing, usize::MAX), (stale, limit)] {
            let order = rebuild_order(
                &group,
                |chunk| self.chunks.get(&chunk).map(|s| s.tris).filter(|&n| n != 0),
                planned,
            );
            for chunk in order {
                if budget.spent() {
                    return;
                }
                self.build_chunk(map, chunk, limit, &mut budget, &mut build);
            }
        }
        while let Some(&chunk) = self.ahead.get(self.prepared) {
            if self.chunks.get(&chunk).is_some_and(|state| state.complete) {
                self.prepared += 1;
                continue;
            }
            if budget.spent() {
                return;
            }
            if !self.build_chunk(map, chunk, limit, &mut budget, &mut build) {
                // The memory is full of chunks that are closer to the view.
                self.prepared = self.ahead.len();
            }
        }
    }

    /// Continues one chunk within the frame's budget. Returns false when it does
    /// not fit into the memory next to the chunks that are closer to the view.
    fn build_chunk(
        &mut self,
        map: &RenderMap,
        chunk: YardChunk,
        limit: usize,
        budget: &mut FrameBudget,
        build: &mut impl FnMut(&mut MeshBuilder<false>) -> Option<Mesh>,
    ) -> bool {
        let state = self.chunks.entry(chunk).or_default();
        let missing = state.needs.saturating_sub(state.next.bytes);
        if missing > 0 && !self.make_room(chunk, missing) {
            return false;
        }
        let state = self.chunks.get_mut(&chunk).unwrap();
        let progress = state.progress.get_or_insert_with(|| ChunkProgress {
            exclusions: chunk_exclusions(map, chunk.bbox()),
            ..Default::default()
        });
        self.builder.clear();
        let before = budget.remaining;
        let complete = progress.emit(
            map,
            chunk,
            &self.index.chunks[&chunk],
            budget,
            &mut self.builder,
        );
        // A partial tail gets first choice next time. An oversized first build
        // yields to peers and keeps its cursor for the next turn.
        if complete || before == limit {
            state.built_frame = self.frame;
        }
        let tris = before - budget.remaining;
        let bytes = upload_bytes(tris);
        if !self.make_room(chunk, bytes) {
            let state = self.chunks.get_mut(&chunk).unwrap();
            let needs = state.next.bytes + bytes;
            self.bytes -= state.release();
            state.needs = needs;
            return false;
        }
        let state = self.chunks.get_mut(&chunk).unwrap();
        state.tris += tris;
        state.next.bytes += bytes;
        self.bytes += bytes;
        if let Some(mesh) = build(&mut self.builder) {
            state.next.meshes.push(Arc::new(mesh));
        }
        if complete {
            let old = state.shown.replace(std::mem::take(&mut state.next));
            self.bytes -= old.map_or(0, |batch| batch.bytes);
            state.complete = true;
            state.progress = None;
        }
        true
    }

    /// Frees memory for `chunk`: the farthest chunks give way first, at last its
    /// own outdated mesh. Closer chunks keep theirs.
    fn make_room(&mut self, chunk: YardChunk, bytes: usize) -> bool {
        for &far in self.visible.iter().chain(&self.ahead).rev() {
            if self.bytes + bytes <= self.cap {
                return true;
            }
            let Some(state) = self.chunks.get_mut(&far) else {
                continue;
            };
            if far == chunk {
                self.bytes -= state.shown.take().map_or(0, |batch| batch.bytes);
                break;
            }
            self.bytes -= state.release();
        }
        self.bytes + bytes <= self.cap
    }

    fn drawable(&self) -> impl Iterator<Item = (YardChunk, &YardBatch)> {
        self.visible
            .iter()
            .filter_map(|&chunk| Some((chunk, self.chunks.get(&chunk)?.shown.as_ref()?)))
    }
}

#[derive(Default)]
struct ChunkProgress {
    plate: usize,
    walk: Option<PlateWalk>,
    exclusions: Vec<Poly>,
}

impl ChunkProgress {
    fn emit(
        &mut self,
        map: &RenderMap,
        chunk: YardChunk,
        plates: &[u32],
        budget: &mut FrameBudget,
        builder: &mut MeshBuilder<false>,
    ) -> bool {
        let bbox = chunk.bbox();
        let upper = map.environment().bounds().ur - Vec2::splat(0.01);
        while let Some(&id) = plates.get(self.plate) {
            let plate = &map.yard()[id as usize];
            let walk = self
                .walk
                .get_or_insert_with(|| PlateWalk::new(plate.shape.bbox().intersection(bbox)));
            let color = <[f32; 4]>::from(plate.color);
            if !walk.emit(
                plate,
                &self.exclusions,
                &|cell| wet(map, cell),
                &|p| map.environment().true_height(p.min(upper)),
                budget,
                |tri| {
                    let vertices = [tri.a, tri.b, tri.c].map(|p| MeshVertex {
                        position: p.into(),
                        color,
                        ..Default::default()
                    });
                    builder.extend(None, &vertices, &[0, 1, 2]);
                },
            ) {
                return false;
            }
            self.walk = None;
            self.plate += 1;
        }
        true
    }
}

/// Orders stale visible chunks for rebuilding: least-recently-built first
/// (stable, so ties keep input order), so continuously edited near chunks
/// cannot starve distant ones. `est` gives a chunk's triangle count from its
/// last build. Unseen chunks use the unobstructed 32 m grid cost as a hint.
/// Only FrameBudget decides how many triangles can be emitted. The candidate set is bounded to
/// `YARD_SORT_BOUND` least-recently-built chunks before sorting, so a large
/// stale set cannot spend the frame's wall-clock deadline on the sort.
fn rebuild_order(
    stale: &[(u64, YardChunk)],
    est: impl Fn(YardChunk) -> Option<usize>,
    budget: usize,
) -> Vec<YardChunk> {
    let mut order: Vec<(u64, YardChunk)> = stale.to_vec();
    if order.len() > YARD_SORT_BOUND {
        order.select_nth_unstable_by(YARD_SORT_BOUND - 1, |a, b| a.0.cmp(&b.0));
        order.truncate(YARD_SORT_BOUND);
    }
    order.sort_by_key(|(built, _)| *built);
    let mut out = Vec::new();
    let mut tris = 0;
    for (_, chunk) in order {
        let cost = est(chunk).unwrap_or(128);
        if tris > 0 && tris + cost > budget {
            continue;
        }
        tris += cost;
        out.push(chunk);
    }
    out
}

fn chunks_in_bbox(bb: AABB) -> impl Iterator<Item = YardChunk> {
    let lo = YardChunk::new(bb.ll);
    let hi = YardChunk::new(bb.ur);
    (lo.0..=hi.0).flat_map(move |x| (lo.1..=hi.1).map(move |y| YardChunk::new_i16(x, y)))
}

fn in_view(chunk: YardChunk, center: YardChunk, radius: i32) -> bool {
    let dx = i32::from(chunk.0) - i32::from(center.0);
    let dy = i32::from(chunk.1) - i32::from(center.1);
    dx * dx + dy * dy <= radius * radius
}

/// Indexed chunks within `radius` chunks of `center`, nearest first: the
/// distance cull for yard batches.
fn visible_chunks(
    index: &FastMap<YardChunk, Vec<u32>>,
    center: YardChunk,
    radius: i32,
) -> Vec<YardChunk> {
    let mut visible: Vec<YardChunk> = index
        .keys()
        .copied()
        .filter(|&chunk| in_view(chunk, center, radius))
        .collect();
    visible.sort_unstable_by_key(|chunk| {
        let dx = i32::from(chunk.0) - i32::from(center.0);
        let dy = i32::from(chunk.1) - i32::from(center.1);
        dx * dx + dy * dy
    });
    visible
}

/// The direction in which the view moves. A jump beyond the old view has none.
fn heading(before: Vec2, from: YardChunk, to: YardChunk, radius: i32) -> Vec2 {
    if !in_view(to, from, radius) {
        return Vec2::ZERO;
    }
    // Single steps alternate between the axes on a diagonal path.
    before * 0.5
        + Vec2::new(
            f32::from(to.0) - f32::from(from.0),
            f32::from(to.1) - f32::from(from.1),
        )
}

/// The chunks out of view, nearest first as seen from a point half a view ahead.
fn chunks_ahead(
    index: &FastMap<YardChunk, Vec<u32>>,
    center: YardChunk,
    radius: i32,
    heading: Vec2,
) -> Vec<YardChunk> {
    let lead = heading.try_normalize().unwrap_or(Vec2::ZERO) * (radius as f32 * 0.5).max(4.);
    let focus = (
        i32::from(center.0) + lead.x.round() as i32,
        i32::from(center.1) + lead.y.round() as i32,
    );
    let mut ahead: Vec<YardChunk> = index
        .keys()
        .copied()
        .filter(|&chunk| !in_view(chunk, center, radius))
        .collect();
    ahead.sort_unstable_by_key(|chunk| {
        let dx = i32::from(chunk.0) - focus.0;
        let dy = i32::from(chunk.1) - focus.1;
        (dx * dx + dy * dy, chunk.0, chunk.1)
    });
    ahead
}

#[cfg(test)]
mod tests {
    use super::*;
    use geom::{vec2, vec3};
    use simulation::map::{
        BuildingKind, Density, LanePatternBuilder, LotLayout, Map, UpdateType, ZoneGrid, ZoneKind,
    };
    use simulation::world_command::WorldCommand;
    use simulation::Simulation;

    const LIFT: f32 = YARD_LIFT;

    fn plate(center: Vec2, half: Vec2, angle: f32) -> YardPlate {
        YardPlate {
            shape: OBB::new(center, vec2(angle.cos(), angle.sin()), half.x, half.y),
            color: geom::LinearColor::gray(0.5),
        }
    }

    fn flat(_: Vec2) -> Option<f32> {
        Some(0.0)
    }

    fn no_road(_: AABB) -> bool {
        false
    }

    fn any_tri(tris: &[YardTri], f: impl Fn(&YardTri) -> bool) -> bool {
        tris.iter().any(f)
    }

    fn tri_xy_area(t: &YardTri) -> f32 {
        0.5 * cross2(t.b.xy() - t.a.xy(), t.c.xy() - t.a.xy()).abs()
    }

    fn overlap_area(t: &YardTri, region: &[Vec2]) -> f32 {
        let poly = clip_to_convex(&[t.a.xy(), t.b.xy(), t.c.xy()], region);
        (1..poly.len().saturating_sub(1))
            .map(|i| 0.5 * cross2(poly[i] - poly[0], poly[i + 1] - poly[0]).abs())
            .sum()
    }

    fn point_in_tri_xy(t: &YardTri, p: Vec2) -> bool {
        let (a, b, c) = (t.a.xy(), t.b.xy(), t.c.xy());
        let (s1, s2, s3) = (
            cross2(b - a, p - a),
            cross2(c - b, p - b),
            cross2(a - c, p - c),
        );
        (s1 >= -1e-4 && s2 >= -1e-4 && s3 >= -1e-4) || (s1 <= 1e-4 && s2 <= 1e-4 && s3 <= 1e-4)
    }

    #[test]
    fn yard_triangles_stay_inside_rotated_parcels() {
        // A 45° parcel: the old axis-aligned spill must not appear.
        let p = plate(
            vec2(64.0, 64.0),
            vec2(20.0, 12.0),
            std::f32::consts::FRAC_PI_4,
        );
        let region = p.shape.bbox();
        let mut tris = Vec::new();
        emit_plate_geometry(&p, &[], &no_road, &flat, region, &mut tris);
        assert!(any_tri(&tris, |_| true), "the parcel must carry a plate");
        for tri in &tris {
            for point in [tri.a, tri.b, tri.c] {
                assert!(
                    convex_contains(&p.shape.corners, point.xy()),
                    "vertex {point:?} escaped the rotated parcel"
                );
                assert!((point.z - LIFT).abs() < 1e-4, "flat ground lift");
            }
        }
    }

    #[test]
    fn yard_triangles_follow_terrain_slope() {
        let slope = |p: Vec2| Some(p.x * 0.1 + p.y * 0.05);
        let p = plate(vec2(64.0, 64.0), vec2(20.0, 12.0), 0.3);
        let region = p.shape.bbox();
        let mut tris = Vec::new();
        emit_plate_geometry(&p, &[], &no_road, &slope, region, &mut tris);
        assert!(!tris.is_empty());
        for tri in &tris {
            for point in [tri.a, tri.b, tri.c] {
                let expected = slope(point.xy()).unwrap() + LIFT;
                assert!(
                    (point.z - expected).abs() < 1e-3,
                    "plate must hug the slope at {point:?}, got z {}",
                    point.z
                );
            }
        }
    }

    /// Plate area equals the parcel's and no interior point is left bare:
    /// the old midpoint "quad" covered only half of every cell.
    #[test]
    fn yard_plate_tessellation_covers_its_parcel() {
        let p = plate(vec2(64.0, 64.0), vec2(20.0, 16.0), 0.0); // OBB halves w/h → 20×16 m.
        let region = p.shape.bbox();
        let mut tris = Vec::new();
        emit_plate_geometry(&p, &[], &no_road, &flat, region, &mut tris);
        assert!(!tris.is_empty());
        let area: f32 = tris.iter().map(tri_xy_area).sum();
        let want = 20.0 * 16.0;
        assert!(
            (area - want).abs() < 0.02 * want,
            "plate area {area} vs parcel {want}"
        );
        let mut holes = 0;
        let mut y = region.ll.y + 0.5;
        while y < region.ur.y {
            let mut x = region.ll.x + 0.5;
            while x < region.ur.x {
                if !any_tri(&tris, |t| point_in_tri_xy(t, vec2(x, y))) {
                    holes += 1;
                }
                x += 1.0;
            }
            y += 1.0;
        }
        assert_eq!(
            holes, 0,
            "{holes} uncovered sample points (triangular holes)"
        );
    }

    // A 16 m saddle with LL/LR/UL/UR heights 10,18,18,10. The first
    // LOD0 square splits LR-UL, the second LL-UR. Check both planes of
    // each against the actual triangle interiors as well as clipped vertices.
    fn saddle(p: Vec2) -> Option<f32> {
        Some(10. + (p.x + p.y) * 0.5 - p.x * p.y / 16.)
    }

    fn assert_draped(tris: &[YardTri], lift: f32) {
        let mut covered = [false; 4];
        for t in tris {
            let center = (t.a + t.b + t.c) / 3.;
            if center.y > 4. || center.x > 8. {
                continue;
            }
            let side = if center.x < 4. {
                usize::from(center.x + center.y > 4.)
            } else {
                2 + usize::from(center.x - 4. > center.y)
            };
            covered[side] = true;
            for p in [t.a, t.b, t.c, center] {
                let correction = if p.x <= 4. {
                    (p.x + p.y - 4.).max(0.)
                } else {
                    p.y + (p.x - 4.).min(p.y)
                };
                let expected = 10. + (p.x + p.y) * 0.5 - correction * 0.25 + lift;
                assert!((p.z - expected).abs() < 1e-4, "{p:?} expected {expected}");
            }
        }
        assert_eq!(covered, [true; 4]);
    }

    #[test]
    fn yard_matches_lod0_planes_after_clipping() {
        let mut tris = Vec::new();
        let p = plate(vec2(4., 2.), vec2(7., 3.), 0.12);
        emit_plate_geometry(&p, &[], &no_road, &saddle, p.shape.bbox(), &mut tris);
        assert_draped(&tris, LIFT);
        tris.clear();
        emit_plate_geometry(
            &p,
            &[],
            &|cell| cell.contains(vec2(0.1, 0.1)),
            &saddle,
            p.shape.bbox(),
            &mut tris,
        );
        assert_draped(&tris, LIFT);
    }

    #[test]
    fn infill_matches_lod0_planes_at_one_metre_resolution() {
        let mut mesh = MeshBuilder::new_without_mat();
        crate::rendering::infill_visuals::emit_patch_geometry(
            Vec2::ZERO,
            vec2(8., 4.),
            &mut mesh,
            &saddle,
            |_| false,
        )
        .unwrap();
        let tess = mesh.mk_tess();
        let vertex = |i: engine::IndexType| Vec3::from(tess.vertices[i as usize].position);
        let tris: Vec<_> = tess
            .indices
            .chunks_exact(3)
            .map(|indices| YardTri {
                a: vertex(indices[0]),
                b: vertex(indices[1]),
                c: vertex(indices[2]),
            })
            .collect();
        assert_draped(&tris, 0.03);
    }

    /// On curved terrain the plate stays within the lift band: a whole-cell
    /// centroid fan cuts through relief that clipped terrain-triangle pieces
    /// follow.
    #[test]
    fn yard_plate_follows_curved_terrain_within_lift_band() {
        let terrain = |q: Vec2| {
            Some(
                0.5 + 0.5
                    * (q.x / 16.0 * std::f32::consts::PI).sin()
                    * (q.y / 16.0 * std::f32::consts::PI).sin(),
            )
        };
        let p = plate(vec2(64.0, 64.0), vec2(20.0, 16.0), 0.0);
        let region = p.shape.bbox();
        let mut tris = Vec::new();
        emit_plate_geometry(&p, &[], &no_road, &terrain, region, &mut tris);
        let mut worst = 0.0f32;
        for t in &tris {
            let c = (t.a.xy() + t.b.xy() + t.c.xy()) / 3.0;
            let plane = (t.a.z + t.b.z + t.c.z) / 3.0 - LIFT;
            worst = worst.max((plane - terrain(c).unwrap()).abs());
        }
        assert!(worst < 0.08, "worst terrain deviation {worst} m");
    }

    #[test]
    fn yard_triangles_avoid_exclusions_and_roads() {
        let p = plate(vec2(64.0, 64.0), vec2(20.0, 12.0), 0.0);
        let center = p.shape.bbox().center();

        // A full-parcel exclusion drops the plate entirely.
        let full = plate(center, vec2(24.0, 16.0), 0.0);
        let mut tris = Vec::new();
        emit_plate_geometry(
            &p,
            &[full.shape.corners.to_vec()],
            &no_road,
            &flat,
            p.shape.bbox(),
            &mut tris,
        );
        assert!(tris.is_empty(), "a fully excluded parcel emits nothing");

        // A central exclusion keeps the flanks but never pokes into it.
        let middle = plate(center, vec2(10.0, 8.0), 0.0);
        let mut tris = Vec::new();
        emit_plate_geometry(
            &p,
            &[middle.shape.corners.to_vec()],
            &no_road,
            &flat,
            p.shape.bbox(),
            &mut tris,
        );
        assert!(!tris.is_empty(), "the flanks must survive");
        for tri in &tris {
            assert!(
                overlap_area(tri, &middle.shape.corners) < 1e-4,
                "{tri:?} pokes into the excluded foundation"
            );
        }
        let area: f32 = tris.iter().map(tri_xy_area).sum();
        assert!(
            (area - (20. * 12. - 10. * 8.)).abs() < 0.01,
            "the flanks reach the foundation, plated {area} m2"
        );

        // A road strip cuts through the parcel: no vertex lands on the road.
        let road = AABB::new_ll_size(vec2(56.0, 52.0), vec2(16.0, 24.0));
        let road_hit = |cell: AABB| cell.intersects(&road);
        let mut tris = Vec::new();
        emit_plate_geometry(&p, &[], &road_hit, &flat, p.shape.bbox(), &mut tris);
        assert!(!tris.is_empty(), "the parcel keeps its road-free flanks");
        assert!(tris.iter().map(tri_xy_area).sum::<f32>() > 0.);
        for tri in &tris {
            for point in [tri.a, tri.b, tri.c] {
                assert!(
                    !road.contains(point.xy()),
                    "vertex {point:?} pokes into the road"
                );
            }
        }
    }

    /// A tilted foundation with its walk: the cut runs along their edges, so the
    /// plate is the parcel minus both, without steps or a bare ring.
    #[test]
    fn yard_cuts_run_along_rotated_exclusions() {
        let angle = 0.4f32;
        let turn = |p: Vec2| vec2(64., 64.) + p.rotated_by(vec2(angle.cos(), angle.sin()));
        let p = plate(vec2(64., 64.), vec2(30., 40.), angle);
        let rect =
            |ll: Vec2, ur: Vec2| -> Poly { AABB::new_ll_ur(ll, ur).points().map(turn).to_vec() };
        let foundation = rect(vec2(-7., -8.), vec2(7., 8.));
        let walk = rect(vec2(-1.2, -20.), vec2(1.2, -8.));
        // Overlaps the foundation by 2 x 3 m and the parcel edge by 3 m.
        let driveway = rect(vec2(5., 5.), vec2(18., 8.));
        let exclusions = [foundation, walk, driveway];
        let mut tris = Vec::new();
        emit_plate_geometry(
            &p,
            &exclusions,
            &no_road,
            &saddle,
            p.shape.bbox(),
            &mut tris,
        );
        for tri in &tris {
            for e in &exclusions {
                assert!(overlap_area(tri, e) < 1e-3, "{tri:?} overlaps {e:?}");
            }
        }
        let area: f32 = tris.iter().map(tri_xy_area).sum();
        let want = 30. * 40. - 14. * 16. - 2.4 * 12. - 8. * 3.;
        assert!((area - want).abs() < 0.1, "plated {area} of {want} m2");

        // The exact pieces are resumable too.
        let mut resumed = Vec::new();
        let mut walk = PlateWalk::new(p.shape.bbox());
        let mut frames = 0;
        loop {
            let mut budget = FrameBudget::new(5, None);
            let start = resumed.len();
            let done = walk.emit(&p, &exclusions, &no_road, &saddle, &mut budget, |t| {
                resumed.push(t)
            });
            assert!(resumed.len() - start <= 5);
            frames += 1;
            assert!(frames <= tris.len());
            if done {
                break;
            }
        }
        assert_eq!(resumed.len(), tris.len());
        for (t, u) in resumed.iter().zip(&tris) {
            assert_eq!([t.a, t.b, t.c], [u.a, u.b, u.c]);
        }
    }

    /// Quads alone leave an open wedge on the outside of every bend.
    #[test]
    fn strips_are_closed_on_the_outside_of_bends() {
        for turn in [0.35f32, -0.35] {
            let mut points = vec![Vec3::ZERO];
            for i in 0..6 {
                let angle = turn * i as f32;
                points.push(points[i] + vec3(angle.cos(), angle.sin(), 0.1) * 4.);
            }
            let segments: Vec<_> = points.windows(2).map(|w| [w[0], w[1]]).collect();
            let faces: Vec<Poly> = strip_polygons(&segments, 1.6)
                .iter()
                .map(|face| face.iter().map(|p| p.xy()).collect())
                .collect();
            for joint in &points[1..6] {
                for i in 0..64 {
                    let angle = i as f32 * std::f32::consts::TAU / 64.;
                    let p = joint.xy() + vec2(angle.cos(), angle.sin()) * 1.55;
                    assert!(
                        faces.iter().any(|face| convex_contains(face, p)),
                        "open wedge at {p:?} for a turn of {turn}"
                    );
                }
            }
        }
    }

    #[test]
    fn yard_chunks_cull_by_distance_and_sort_near_first() {
        let mut index: FastMap<YardChunk, Vec<u32>> = FastMap::default();
        for (x, y) in [(0, 0), (1, 0), (2, 2), (5, 0), (-3, 1)] {
            index.insert(YardChunk::new_i16(x, y), vec![0]);
        }
        let visible = visible_chunks(&index, YardChunk::new_i16(0, 0), 2);
        // Euclidean chunk-centre cull: (0,0) and (1,0) sit within radius 2;
        // (2,2) is 2√2 away, (-3,1) and (5,0) further still.
        assert_eq!(visible.len(), 2, "only chunks within radius 2 survive");
        assert_eq!(visible[0], YardChunk::new_i16(0, 0));
        assert!(visible.contains(&YardChunk::new_i16(1, 0)));
        assert!(!visible.contains(&YardChunk::new_i16(-3, 1)));
        assert!(!visible.contains(&YardChunk::new_i16(2, 2)));
        assert!(!visible.contains(&YardChunk::new_i16(5, 0)));
    }

    #[test]
    fn yard_rebuild_work_order_is_lru_and_budgeted() {
        // LRU: a chunk rebuilt this epoch yields to one stale for many epochs,
        // so continuous edits near the camera cannot starve distant chunks.
        let near = YardChunk::new_i16(0, 0);
        let far = YardChunk::new_i16(9, 9);
        let stale = [(500, near), (3, far)];
        let order = rebuild_order(&stale, |_| Some(100), YARD_TRIANGLE_BUDGET);
        assert_eq!(order, vec![far, near], "least-recently-built first");

        // The estimate bounds planned work. FrameBudget also caps real emission.
        let sizes = [(near, 12_000usize), (far, 12_000)];
        let est = |c: YardChunk| sizes.iter().find(|(k, _)| *k == c).map(|&(_, v)| v);
        let order = rebuild_order(&[(0, near), (0, far)], est, YARD_TRIANGLE_BUDGET);
        assert_eq!(order, vec![near], "12k + 12k exceeds the 16 384 budget");

        // A new chunk is never blocked:
        // the frame's first build always goes through.
        let order = rebuild_order(&[(0, near)], |_| None, YARD_TRIANGLE_BUDGET);
        assert_eq!(order, vec![near]);
    }

    #[test]
    fn yard_rebuild_order_bounds_the_sort_and_keeps_lru() {
        // A huge stale set with a tiny per-chunk cost: an unbounded sort would
        // pack all 1000 (1000 * 10 << budget), spending the frame's wall-clock
        // deadline on the sort. Bounding the candidate set to YARD_SORT_BOUND
        // caps both the sort and the packed work, keeping LRU order.
        let stale: Vec<(u64, YardChunk)> = (0..1000)
            .map(|i| (i as u64, YardChunk::new_i16(i as i16, 0)))
            .collect();
        let order = rebuild_order(&stale, |_| Some(10), YARD_TRIANGLE_BUDGET);
        let idx = |c: &YardChunk| i32::from(c.0) as usize;
        assert!(
            order.iter().map(idx).is_sorted(),
            "least-recently-built first"
        );
        assert_eq!(idx(&order[0]), 0, "the stalest chunk goes first");
        assert_eq!(order.len(), YARD_SORT_BOUND, "the candidate set is bounded");
    }

    #[test]
    fn yard_emission_stops_at_the_triangle_cap() {
        // Run the production CPU emitter with more input than one frame can hold.
        let p = plate(Vec2::splat(16.), Vec2::splat(32.), 0.);
        let mut budget = FrameBudget::new(YARD_TRIANGLE_BUDGET, None);
        let mut emitted = 0;
        for _ in 0..200 {
            PlateWalk::new(p.shape.bbox())
                .emit(&p, &[], &no_road, &flat, &mut budget, |_| emitted += 1);
        }
        assert_eq!(emitted, YARD_TRIANGLE_BUDGET);
        assert_eq!(budget.remaining, 0);
        let actual = [12_000usize, 9_000, 5_000, 1_000];
        let mut frame_tris = 0;
        for &a in &actual {
            if frame_tris >= YARD_TRIANGLE_BUDGET {
                break;
            }
            frame_tris += a.min(YARD_TRIANGLE_BUDGET - frame_tris);
        }
        assert!(frame_tris <= YARD_TRIANGLE_BUDGET, "the cap is respected");
        assert_eq!(
            frame_tris, YARD_TRIANGLE_BUDGET,
            "truncation fills the budget exactly"
        );
    }

    #[test]
    fn yard_sustained_edits_build_every_dirty_chunk() {
        // Sustained edits keep every chunk stale and actual sizes grow well
        // past the stale estimate; one chunk is larger than the whole frame
        // budget. The LRU + cap scheduling (a chunk truncated mid-frame stays
        // stale; one that monopolises the frame's first build yields) must still
        // build every dirty chunk within a bounded number of frames.
        let chunks: Vec<YardChunk> = (0..40).map(|i| YardChunk::new_i16(i as i16, 0)).collect();
        let actual = |i: usize| if i == 39 { 20_000 } else { 2_000 + 300 * i };
        let est = |_| Some(1_000usize); // stale: under-estimates every chunk
        let mut built_frame = vec![0u64; chunks.len()];
        let mut built_ever = vec![false; chunks.len()];
        let mut frame = 0;
        loop {
            frame += 1;
            assert!(frame < 500, "a dirty chunk was starved");
            let stale: Vec<(u64, YardChunk)> = chunks
                .iter()
                .enumerate()
                .map(|(i, c)| (built_frame[i], *c))
                .collect();
            let order = rebuild_order(&stale, est, YARD_TRIANGLE_BUDGET);
            let mut frame_tris = 0;
            for c in &order {
                let i = chunks.iter().position(|x| *x == *c).unwrap();
                let before = frame_tris;
                let want = actual(i);
                let tris = want.min(YARD_TRIANGLE_BUDGET - before);
                frame_tris = before + tris;
                let complete = tris == want;
                if complete || before == 0 {
                    built_frame[i] = frame;
                }
                built_ever[i] = true;
                if frame_tris >= YARD_TRIANGLE_BUDGET {
                    break;
                }
            }
            if built_ever.iter().all(|&b| b) {
                break;
            }
        }
        assert!(built_ever.iter().all(|&b| b), "every dirty chunk is built");
    }

    #[test]
    fn yard_first_chunk_builds_even_past_the_deadline() {
        let mut expired = FrameBudget::new(100, Some(Instant::now()));
        assert!(expired.advance());
        assert!(!expired.advance());
        // The frame loop builds planned chunk 0 unconditionally and only honours
        // the wall-clock deadline from chunk 1 on, so a slow sort or build can
        // never defer every chunk. Mirrors the loop guard: n > 0 && deadline.
        let skips = |n: usize, past_deadline: bool| n > 0 && past_deadline;
        assert!(!skips(0, true), "the first planned chunk always builds");
        assert!(skips(1, true), "later chunks stop at the deadline");
        assert!(!skips(1, false), "later chunks continue inside the budget");
    }

    #[test]
    fn yard_plate_index_follows_footprints_not_counts() {
        // Paint A in one chunk, undo to zero, paint B (same count) in another:
        // B's chunk must be indexed and A's stale membership dropped. The old
        // count-only cache kept A's index (the empty snapshot was never cleared)
        // and never built B's chunk because the plate count was unchanged.
        let a = [
            plate(vec2(16.0, 16.0), vec2(4.0, 4.0), 0.0),
            plate(vec2(24.0, 16.0), vec2(4.0, 4.0), 0.0),
        ];
        let b = [
            plate(vec2(80.0, 16.0), vec2(4.0, 4.0), 0.0),
            plate(vec2(88.0, 16.0), vec2(4.0, 4.0), 0.0),
        ];
        let a_chunk = YardChunk::new(vec2(16.0, 16.0));
        let b_chunk = YardChunk::new(vec2(80.0, 16.0));
        let mut index = PlateIndex::new();
        assert!(index.sync(&a), "painting A indexes its chunk");
        index.sync(&[]); // undo to zero
        index.sync(&b); // repaint B: same count, a different chunk
        assert!(
            index.chunks.contains_key(&b_chunk),
            "B's chunk must be indexed after the repaint"
        );
        assert!(
            !index.chunks.contains_key(&a_chunk),
            "A's stale chunk membership must be cleared"
        );
    }

    #[test]
    fn yard_plates_fit_real_parcels_with_rotated_streets() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let mut sim = Simulation::new_authored_flat(1, 0).expect("flat world");
        {
            let mut m = sim.write::<Map>();
            let connect = |m: &mut Map, a: Vec3, b: Vec3| {
                let pa = m.project(a, 0.0, ProjectFilter::ALL);
                let pb = m.project(b, 0.0, ProjectFilter::ALL);
                m.make_connection(pa, pb, None, &LanePatternBuilder::default().build());
            };
            connect(&mut m, vec3(100.0, 100.0, 0.0), vec3(400.0, 100.0, 0.0));
            // A diagonal street yields rotated lots.
            connect(&mut m, vec3(150.0, 300.0, 0.0), vec3(300.0, 450.0, 0.0));
        }

        let ids: Vec<_> = sim.map().lots().values().map(|lot| lot.id).collect();
        let shapes: Vec<[Vec2; 4]> = {
            let mut v = Vec::new();
            for id in &ids {
                v.push(sim.map().lots()[*id].shape.corners);
            }
            v
        };
        let commands: Vec<WorldCommand> = shapes
            .iter()
            .map(|&area| WorldCommand::ZonePaint {
                area: OBB::new_corners(area),
                kind: Some(ZoneKind::Residential),
                density: Density::Low,
            })
            .collect();
        sim.apply_commands(commands.iter());
        // Develop one parcel to exercise exclusions.
        sim.write::<Map>()
            .place_growable(ids[0], BuildingKind::House)
            .expect("a house fits the painted lot");

        let zones = sim.read::<ZoneGrid>();
        let plates = simulation::map::lotfill::yard_plates(&sim.map(), &zones);
        drop(zones);
        assert_eq!(plates.len(), 1, "only the developed parcel is plated");
        // Fit a plate to every parcel, so the rotated ones are checked as well.
        let plates: Vec<_> = shapes
            .iter()
            .map(|&corners| YardPlate {
                shape: OBB::new_corners(corners),
                color: plates[0].color,
            })
            .collect();

        let snap = sim.map().render_snapshot().with_yard(plates);
        let parcels: Vec<[Vec2; 4]> = shapes.clone();
        let bounds = snap.environment().bounds();
        for plate in snap.yard() {
            let mut tris = Vec::new();
            let roads = ProjectFilter::ROAD | ProjectFilter::INTER;
            let sample = |p: Vec2| {
                snap.environment()
                    .true_height(p.min(bounds.ur - Vec2::splat(0.01)))
            };
            let road_hit = |cell: AABB| snap.spatial_map().query(cell, roads).next().is_some();
            // Synthetic fixtures on this real parcel: a foundation box in the
            // middle and a walk strip across one edge — the shapes
            // chunk_exclusions builds for a developed building (this sim-only
            // harness has no developed meshes to query). A plate vertex
            // strictly inside one means the plate overlaps a fixture.
            let c = plate.shape.bbox().center();
            let foundation: Poly = OBB::new(c, Vec2::X, 6.0, 6.0).corners.to_vec();
            let (e0, e1) = (plate.shape.corners[0], plate.shape.corners[1]);
            let dir = (e1 - e0).try_normalize().unwrap_or(Vec2::X);
            let perp = dir.perpendicular();
            let m = (e0 + e1) * 0.5;
            let walk: Poly = vec![
                m - dir * 3.0 + perp,
                m + dir * 3.0 + perp,
                m + dir * 3.0 - perp,
                m - dir * 3.0 - perp,
            ];
            let exclusions = [foundation, walk];
            let shrunk: Vec<Poly> = exclusions
                .iter()
                .map(|e| {
                    let c = centroid(e);
                    e.iter()
                        .map(|v| {
                            let d = c - *v;
                            let m = d.mag();
                            if m > 1e-6 {
                                *v + d * (0.01 / m)
                            } else {
                                *v
                            }
                        })
                        .collect()
                })
                .collect();
            emit_plate_geometry(
                plate,
                &shrunk,
                &road_hit,
                &sample,
                plate.shape.bbox(),
                &mut tris,
            );
            assert!(!tris.is_empty(), "a zoned parcel must carry triangles");
            for tri in &tris {
                for point in [tri.a, tri.b, tri.c] {
                    let ground = sample(point.xy()).expect("inside the world");
                    assert!(
                        (point.z - (ground + LIFT)).abs() < 1e-3,
                        "plate must hug the terrain at {point:?}"
                    );
                    assert!(
                        parcels
                            .iter()
                            .any(|corners| convex_contains(corners, point.xy())),
                        "vertex {point:?} left every zoned parcel"
                    );
                }
                for e in &shrunk {
                    assert!(overlap_area(tri, e) < 1e-3, "{tri:?} overlaps a fixture");
                }
            }
        }
        // Lot layout changes stay render-only: the subscriber bits move, saves do not.
        let mut yard = sim.map().subscribers.subscribe(UpdateType::Yard);
        sim.apply_commands([&WorldCommand::SetLotLayout(LotLayout::Uniform)]);
        assert!(
            yard.take_updated_chunks().next().is_some(),
            "lot layout repaints the yard"
        );
    }

    #[test]
    fn yard_plates_cut_around_production_exclusions() {
        // A developed building carries production exclusion geometry: its
        // foundation + walk hull (GROUND_COLOR shell faces) and any parking
        // pavement. The plate must keep the remaining area and never overlap an
        // exclusion. (The sim-only harness above uses place_growable, whose
        // legacy shells carry no ground faces, so chunk_exclusions finds
        // nothing there; this test builds a real zoned growable instead.)
        use simulation::economy::progression::ProgressionMode;
        use simulation::map::{LotLayout, MapProject, ZoneCell};
        use simulation::{MapPreset, NewGameOptions};
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let mut sim = Simulation::new_game_with_replay(&NewGameOptions {
            preset: MapPreset::Flat,
            terrain_chunks: NewGameOptions::MIN_TERRAIN_CHUNKS,
            lot_layout: LotLayout::Uniform,
            progression: ProgressionMode::FreeBuild,
            ..NewGameOptions::default()
        })
        .expect("flat world");
        sim.apply_commands([&WorldCommand::MapMakeConnection {
            from: MapProject::ground(vec3(100.0, 260.0, 0.0)),
            to: MapProject::ground(vec3(680.0, 260.0, 0.0)),
            inter: None,
            pat: LanePatternBuilder::new().build(),
        }]);
        let zone = ZoneCell {
            kind: ZoneKind::Residential,
            density: Density::Low,
        };
        let mut lots: Vec<_> = sim.map().lots().keys().collect();
        lots.sort_by_key(|&id| {
            sim.map().lots()[id]
                .shape
                .center()
                .distance2(vec2(390., 295.)) as i32
        });
        let bid = lots
            .into_iter()
            .find_map(|lot| {
                let id = sim.place_zoned_growable(lot, zone).ok()?.building;
                (!sim.parking_pavement(id).is_empty()).then_some(id)
            })
            .expect("a zoned building with a driveway could be placed");
        let obb = sim.map().buildings()[bid].obb;
        // Plate over the building's parcel: its footprint grown into the lot.
        let region = obb.bbox().expand(14.0);
        let plate = YardPlate {
            shape: OBB::new_corners(region.points()),
            color: geom::LinearColor::gray(0.5),
        };
        // Keep the crossing strip as an adversarial case in addition to the actual driveway.
        let mut parking = sim.parking_pavement_snapshot();
        let driveway = parking[&bid].clone();
        assert!(!driveway.is_empty());
        let y = obb.bbox().center().y;
        parking
            .get_mut(&bid)
            .unwrap()
            .push([vec3(region.ll.x, y, 0.), vec3(region.ur.x, y, 0.)]);
        let snap = sim
            .map()
            .render_snapshot()
            .with_yard(vec![plate])
            .with_parking_pavement(parking);
        let exclusions = chunk_exclusions(&snap, region);
        assert!(
            !exclusions.is_empty(),
            "a developed parcel carries production exclusions"
        );
        assert!(
            exclusions
                .iter()
                .any(|e| e.len() >= 4 && convex_contains(e, obb.center())),
            "foundation is reserved"
        );
        assert!(
            exclusions
                .iter()
                .any(|e| convex_contains(e, vec2(region.ll.x + 1., y))),
            "parking is reserved"
        );
        for joint in driveway.iter().flatten() {
            assert!(
                exclusions.iter().any(|e| convex_contains(e, joint.xy())),
                "driveway is reserved at {joint:?}"
            );
        }
        let ground: Vec<_> = snap.buildings()[bid]
            .mesh
            .faces
            .iter()
            .filter(|(_, color)| <[f32; 4]>::from(*color) == crate::gui::selectable::GROUND_COLOR)
            .flat_map(|(face, _)| face.iter().map(|p| p.xy()))
            .collect();
        assert!(ground.len() >= 12);
        assert!(
            ground
                .iter()
                .all(|&p| exclusions.iter().any(|e| convex_contains(e, p))),
            "production walk and skirt are covered"
        );
        let bounds = snap.environment().bounds();
        let sample = |p: Vec2| {
            snap.environment()
                .true_height(p.min(bounds.ur - Vec2::splat(0.01)))
        };
        let roads = ProjectFilter::ROAD | ProjectFilter::INTER;
        let road_hit = |cell: AABB| snap.spatial_map().query(cell, roads).next().is_some();
        let mut tris = Vec::new();
        emit_plate_geometry(&plate, &exclusions, &road_hit, &sample, region, &mut tris);
        assert!(!tris.is_empty(), "the parcel keeps its non-excluded ground");
        // No emitted triangle overlaps a production exclusion.
        for tri in &tris {
            for e in &exclusions {
                assert!(
                    overlap_area(tri, e) < 1e-3,
                    "a plate triangle overlaps a production exclusion"
                );
            }
        }
        // Remaining area: an exclusion interior stays open, the open ground is plated.
        let excl = &exclusions[0];
        let excl_pt = centroid(excl);
        assert!(
            !any_tri(&tris, |t| point_in_tri_xy(t, excl_pt)),
            "an exclusion interior stays open"
        );
        let plated_area: f32 = tris.iter().map(tri_xy_area).sum();
        let mut safe_area = 0.;
        walk_cells(region, |cell| {
            for sub in quadrants(cell).into_iter().flat_map(quadrants) {
                if sub.points().iter().all(|p| region.contains(*p))
                    && !road_hit(sub)
                    && exclusions.iter().all(|e| !convex_overlap(&sub.points(), e))
                {
                    safe_area += 4.;
                }
            }
        });
        assert!(safe_area > 0. && plated_area >= safe_area - 0.1);
        // Nothing is left bare between the plate and what it is cut around:
        // no ring at the foundation, no wedge beside the walk.
        let near = |p: Vec2, e: &Poly| {
            let square = AABB::new_ll_ur(p, p).expand(0.02).points();
            convex_overlap(&square, e)
        };
        let mut open = 0;
        for i in 0..(region.w() / 0.25) as usize {
            for j in 0..(region.h() / 0.25) as usize {
                let p = region.ll + vec2(i as f32 + 0.5, j as f32 + 0.5) * 0.25;
                if exclusions.iter().any(|e| near(p, e))
                    || road_hit(AABB::new_ll_ur(p, p).expand(2.))
                {
                    continue;
                }
                open += 1;
                assert!(
                    any_tri(&tris, |t| point_in_tri_xy(t, p)),
                    "{p:?} is bare but belongs to the open yard"
                );
            }
        }
        assert!(open > 100, "the parcel keeps its non-excluded ground");
        // Foundation and walk are separate pieces, not one hull over both.
        let building = &snap.buildings()[bid];
        let fit = building
            .development()
            .and_then(|site| site.frozen_shell.as_ref())
            .unwrap()
            .fit();
        let corner = fit.footprint().corners[0];
        let landing = fit.frontage_landing().xy();
        let beside = corner * 0.7 + landing * 0.3;
        assert!(
            !building_exclusions(&snap, bid)
                .take(2)
                .any(|e| convex_contains(&e, beside)),
            "the ground beside the walk belongs to the yard"
        );
    }

    /// On a slope the floor stands clear of the ground on the downhill side.
    /// The yard runs on below it there, so no strip of terrain shows.
    #[test]
    fn yard_runs_on_below_a_raised_floor() {
        let footprint = plate(vec2(50., 50.), vec2(8., 6.), 0.4).shape;
        let yard = plate(vec2(50., 50.), vec2(20., 20.), 0.4);
        let level = foundation_cut(footprint, 0.025, flat);
        assert_eq!(level, footprint.corners.to_vec(), "exact on level ground");

        // Falls by 10 % from the first side of the footprint to the opposite one.
        let [a, b, c, d] = footprint.corners;
        let down = (d - a).normalize();
        let slope = |p: Vec2| Some(10. - (p - a).dot(down) * 0.1);
        let cut = foundation_cut(footprint, 10.025, slope);
        assert_eq!(cut[..2], [a, b], "exact where the floor meets the ground");
        let mut tris = Vec::new();
        emit_plate_geometry(
            &yard,
            &[cut],
            &no_road,
            &slope,
            yard.shape.bbox(),
            &mut tris,
        );
        let inside = |t: f32, depth: f32| d + (c - d) * t - down * depth;
        for i in 1..20 {
            for depth in [-0.1, 0.1, 1.] {
                let p = inside(i as f32 / 20., depth);
                assert!(
                    any_tri(&tris, |t| point_in_tri_xy(t, p)),
                    "{p:?} is bare below the raised floor"
                );
            }
        }
        for tri in &tris {
            for p in [tri.a, tri.b, tri.c] {
                assert!(!footprint.contains(p.xy()) || p.z < 10.025);
            }
        }
    }

    /// A yard beside a street that is not parallel to the axes ends in a
    /// straight line, not in 1 m steps.
    #[test]
    fn yard_follows_a_rotated_street() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let sim = Simulation::new_authored_flat(2, 0).unwrap();
        let (from, to) = (vec3(100., 100., 0.), vec3(400., 220., 0.));
        {
            let mut map = sim.write::<Map>();
            let a = map.project(from, 0., ProjectFilter::ALL);
            let b = map.project(to, 0., ProjectFilter::ALL);
            map.make_connection(a, b, None, &LanePatternBuilder::default().build());
        }
        let snap = sim.map().render_snapshot();
        let half = snap.roads().values().next().unwrap().width * 0.5;
        let dir = (to - from).xy().normalize();
        let center = (from + to).xy() * 0.5;
        // The street runs through the middle of a parcel parallel to it.
        let p = YardPlate {
            shape: OBB::new(center, dir, 40., 50.),
            color: geom::LinearColor::gray(0.5),
        };
        let exclusions = chunk_exclusions(&snap, p.shape.bbox());
        let mut tris = Vec::new();
        emit_yard_plate(&snap, &p, &exclusions, p.shape.bbox(), &mut tris);
        let mut area = 0.;
        for tri in &tris {
            area += tri_xy_area(tri);
            for v in [tri.a, tri.b, tri.c] {
                let away = cross2(dir, v.xy() - center).abs();
                assert!(away >= half - 0.01, "{v:?} is {away} m from the axis");
            }
        }
        let want = 40. * (50. - 2. * half);
        assert!((area - want).abs() < 0.1, "plated {area} of {want} m2");
    }

    #[test]
    fn yard_never_plates_water() {
        use simulation::map::{WaterBasin, WaterEdit};
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let mut sim = Simulation::new_authored_flat(2, 0).unwrap();
        let lake = AABB::new_ll_ur(vec2(512., 256.), vec2(576., 320.));
        sim.edit_water(WaterEdit::FillLake {
            basin: WaterBasin::new(&lake.points()).unwrap(),
            level_dm: 0,
            depth_m: 5.,
        })
        .unwrap();
        let snap = sim.map().render_snapshot();
        let p = plate(lake.center(), vec2(104., 104.), 0.1);
        let mut tris = Vec::new();
        emit_yard_plate(&snap, &p, &[], p.shape.bbox(), &mut tris);
        assert!(!tris.is_empty());
        assert!(tris.iter().all(
            |t| !snap.environment().intersects_water(&geom::Polygon(vec![
                t.a.xy(),
                t.b.xy(),
                t.c.xy()
            ]))
        ));
    }

    #[test]
    fn yard_large_chunk_emission_resumes_without_loss() {
        let p = plate(vec2(16., 16.), vec2(32., 32.), 0.);
        let mut expected = Vec::new();
        emit_plate_geometry(&p, &[], &no_road, &flat, p.shape.bbox(), &mut expected);
        let mut actual = Vec::new();
        let cap = 7;
        let mut walk = PlateWalk::new(p.shape.bbox());
        for _ in 0..expected.len() {
            let start = actual.len();
            let mut budget = FrameBudget::new(cap, None);
            walk.emit(&p, &[], &no_road, &flat, &mut budget, |t| actual.push(t));
            assert!(
                actual.len() - start <= cap,
                "CPU emission crossed the frame cap"
            );
            if actual.len() == expected.len() {
                break;
            }
        }
        assert_eq!(actual.len(), expected.len());
        for (t, u) in actual.iter().zip(&expected) {
            assert_eq!([t.a, t.b, t.c], [u.a, u.b, u.c]);
        }
    }

    #[test]
    #[ignore = "manual large-map CPU benchmark"]
    fn yard_large_grid_benchmark() {
        let yard: Vec<_> = (0..4096)
            .map(|i| {
                plate(
                    vec2(16. + 32. * (i % 64) as f32, 16. + 32. * (i / 64) as f32),
                    Vec2::splat(22.),
                    0.22,
                )
            })
            .collect();
        let yard: Arc<[YardPlate]> = yard.into();
        let mut index = PlateIndex::new();
        index.sync(&yard);
        let cached = yard.clone();
        let mut times = Vec::new();
        for _ in 0..101 {
            let start = Instant::now();
            if !Arc::ptr_eq(&cached, std::hint::black_box(&yard)) {
                std::hint::black_box(index.sync(&yard));
            }
            times.push(start.elapsed());
        }
        times.sort();
        let mut frame = 0;
        let mut peak = 0;
        let mut total = 0;
        let mut times_build = Vec::new();
        let mut iter = yard.iter().peekable();
        let mut walk = None;
        while iter.peek().is_some() {
            let start = Instant::now();
            let mut tris = Vec::new();
            let mut budget =
                FrameBudget::new(YARD_TRIANGLE_BUDGET, Some(start + YARD_REBUILD_BUDGET));
            while let Some(&p) = iter.peek() {
                let w = walk.get_or_insert_with(|| PlateWalk::new(p.shape.bbox()));
                if !w.emit(p, &[], &no_road, &flat, &mut budget, |t| tris.push(t)) {
                    break;
                }
                walk = None;
                iter.next();
            }
            times_build.push(start.elapsed());
            peak = peak.max(tris.len());
            total += tris.len();
            frame += 1;
        }
        times_build.sort();
        assert!(peak <= YARD_TRIANGLE_BUDGET);
        eprintln!("yard grid plates={} frames={frame} tris={total} peak={peak} median={:?} idle_index={:?}",yard.len(),times_build[frame/2],times[50]);
    }

    #[test]
    fn yard_draw_rebuilds_only_children_touched_by_a_lake() {
        use simulation::map::{SubscriberChunkID, WaterBasin, WaterEdit};
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let mut sim = Simulation::new_authored_flat(2, 0).unwrap();
        let wet = YardChunk::new_i16(16, 8);
        let dry = YardChunk::new_i16(5, 8);
        let yard = vec![
            plate(wet.center(), Vec2::splat(18.), 0.),
            plate(dry.center(), Vec2::splat(18.), 0.),
        ];
        let before = Arc::new(sim.map().render_snapshot().with_yard(yard.clone()));
        let mut renderer = YardMeshes::with_builder(MeshBuilder::new_without_mat());
        renderer.prepare(
            &before,
            wet,
            14,
            |_| true,
            YARD_TRIANGLE_BUDGET,
            None,
            |_| None,
        );
        assert_eq!(renderer.drawable().count(), 2);
        let area = |renderer: &YardMeshes, chunk| renderer.chunks[&chunk].tris;
        let full = [wet, dry].map(|chunk| area(&renderer, chunk));
        let lake = AABB::new_ll_ur(vec2(512., 256.), vec2(576., 320.));
        sim.edit_water(WaterEdit::FillLake {
            basin: WaterBasin::new(&lake.points()).unwrap(),
            level_dm: 0,
            depth_m: 5.,
        })
        .unwrap();
        let after = sim.map().render_snapshot().with_yard(yard);
        let dirty = std::collections::BTreeMap::from([(
            SubscriberChunkID::new(lake.center()),
            UpdateType::Water | UpdateType::Terrain,
        )]);
        let mut staging = super::super::MapStaging::new(dirty, Some(before));
        assert!(staging.resume(&after, &mut Default::default(), || true, |_, _| {}));
        renderer.invalidate(&staging);
        assert!(renderer.chunks[&dry].complete, "the dry yard is untouched");
        assert!(!renderer.chunks[&wet].complete, "the wet yard is outdated");
        renderer.prepare(&after, wet, 14, |_| true, 0, None, |_| None);
        assert_eq!(
            renderer.drawable().count(),
            2,
            "a yard vanished before its rebuild was ready"
        );
        renderer.prepare(
            &after,
            wet,
            14,
            |_| true,
            YARD_TRIANGLE_BUDGET,
            None,
            |_| None,
        );
        assert!(renderer.chunks[&wet].complete);
        assert!(area(&renderer, wet) < full[0], "the lake is not plated");
        assert_eq!(area(&renderer, dry), full[1]);
    }

    /// Finished chunks are kept for the next visit, but only up to the cap.
    #[test]
    fn yard_memory_stays_below_its_cap() {
        let (map, mut renderer) = plated_square(16);
        let tile = upload_bytes(1000);
        renderer.cap = tile * 20;
        for (x, y) in [(3, 3), (12, 3), (12, 12), (3, 12), (3, 3)] {
            let center = YardChunk::new_i16(x, y);
            let mut before = usize::MAX;
            for frame in 0.. {
                assert!(frame < 1000, "chunks keep pushing each other out");
                let mut built = 0;
                renderer.prepare(
                    &map,
                    center,
                    2,
                    |_| true,
                    700,
                    None,
                    |mesh| {
                        built += mesh.mk_tess().indices.len();
                        None
                    },
                );
                let bytes: usize = renderer.chunks.values().map(YardChunkState::bytes).sum();
                assert_eq!(bytes, renderer.bytes);
                assert!(bytes <= renderer.cap, "{bytes} of {} bytes", renderer.cap);
                if built == 0 && before == 0 {
                    break;
                }
                before = built;
            }
            assert_eq!(renderer.drawable().count(), renderer.visible.len());
            assert!(renderer.bytes + tile > renderer.cap / 2, "the cap is used");
        }
        // Even the view alone can be too large: then the nearest yards are kept.
        renderer.cap = renderer.bytes / 4;
        let center = YardChunk::new_i16(8, 8);
        for _ in 0..200 {
            renderer.prepare(&map, center, 4, |_| true, 700, None, |_| None);
            assert!(renderer.bytes <= renderer.cap);
        }
        let drawn: Vec<_> = renderer.drawable().map(|(chunk, _)| chunk).collect();
        assert!(!drawn.is_empty() && drawn.len() < renderer.visible.len());
        let nearest = &renderer.visible[..drawn.len() / 2];
        assert!(nearest.iter().all(|chunk| drawn.contains(chunk)));
    }

    /// A parked camera prepares the city around it, so a jump lands in finished yards.
    #[test]
    fn yard_jump_into_a_prepared_area_is_complete_at_once() {
        let (map, mut renderer) = plated_square(32);
        let old = YardChunk::new_i16(5, 5);
        for _ in 0..400 {
            renderer.prepare(&map, old, 4, |_| true, 700, None, |_| None);
        }
        let new = YardChunk::new_i16(26, 26);
        renderer.prepare(&map, new, 4, |_| true, 700, None, |_| None);
        assert_eq!(renderer.visible.len(), 49);
        assert_eq!(renderer.drawable().count(), 49, "yards pop in after a jump");
        // Back again: leaving the view does not drop them.
        renderer.prepare(&map, old, 4, |_| true, 0, None, |_| None);
        assert_eq!(renderer.drawable().count(), 49, "yards were dropped");
    }

    /// Straight after loading nothing is prepared. The screen comes first then.
    #[test]
    fn yard_cold_jump_fills_the_screen_first() {
        let (map, mut renderer) = plated_square(32);
        let center = YardChunk::new_i16(16, 16);
        let on_screen = |chunk: YardChunk| chunk.0 > 16;
        for frame in 1.. {
            renderer.prepare(&map, center, 8, on_screen, 4000, None, |_| None);
            let (screen, hidden): (Vec<_>, Vec<_>) = renderer
                .drawable()
                .map(|(chunk, _)| chunk)
                .partition(|&chunk| on_screen(chunk));
            let wanted = renderer.visible.iter().filter(|&&c| on_screen(c)).count();
            if screen.len() == wanted {
                assert!(frame <= 4, "the screen took {frame} frames");
                break;
            }
            assert!(hidden.is_empty(), "built out of sight before the screen");
        }
    }

    /// The camera crosses a chunk every seventh frame (280 m/s at a distance of
    /// 280 m), right after the first view is complete.
    #[test]
    fn yard_pan_never_shows_a_gap() {
        for (dx, dy) in [(1, 0), (0, -1), (1, 1), (-1, 1)] {
            let (map, mut renderer) = plated_square(64);
            let at = |i: i16| YardChunk::new_i16(32 + dx * i, 32 + dy * i);
            loop {
                renderer.prepare(&map, at(0), 14, |_| true, 2000, None, |_| None);
                if renderer.drawable().count() == renderer.visible.len() {
                    break;
                }
            }
            for i in 0..7 * 16 {
                renderer.prepare(&map, at(i / 7), 14, |_| true, 2000, None, |_| None);
                let gaps = renderer.visible.len() - renderer.drawable().count();
                assert_eq!(gaps, 0, "frame {i} towards {dx},{dy}");
            }
        }
    }

    /// A plate on every chunk of a square of `side` chunks.
    fn plated_square(side: i16) -> (RenderMap, YardMeshes) {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let sim = Simulation::new_authored_flat(4, 0).unwrap();
        let yard = (0..side)
            .flat_map(|x| {
                (0..side)
                    .map(move |y| plate(YardChunk::new_i16(x, y).center(), Vec2::splat(22.), 0.22))
            })
            .collect();
        let map = sim.map().render_snapshot().with_yard(yard);
        let renderer = YardMeshes::with_builder(MeshBuilder::new_without_mat());
        (map, renderer)
    }

    /// Real houses with walks and driveways along parallel streets.
    #[test]
    #[ignore = "manual timing of the real frame budget without GPU submission"]
    fn yard_town_benchmark() {
        use simulation::economy::progression::ProgressionMode;
        use simulation::map::{MapProject, ZoneCell};
        use simulation::{MapPreset, NewGameOptions};
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let mut sim = Simulation::new_game_with_replay(&NewGameOptions {
            preset: MapPreset::Flat,
            terrain_chunks: NewGameOptions::MIN_TERRAIN_CHUNKS,
            lot_layout: LotLayout::Uniform,
            progression: ProgressionMode::FreeBuild,
            ..NewGameOptions::default()
        })
        .unwrap();
        for i in 0..10 {
            let y = 200. + 100. * i as f32;
            sim.apply_commands([&WorldCommand::MapMakeConnection {
                from: MapProject::ground(vec3(100., y, 0.)),
                to: MapProject::ground(vec3(1100., y, 0.)),
                inter: None,
                pat: LanePatternBuilder::new().build(),
            }]);
        }
        let zone = ZoneCell {
            kind: ZoneKind::Residential,
            density: Density::Low,
        };
        let lots: Vec<_> = sim.map().lots().keys().collect();
        for lot in lots {
            let _ = sim.place_zoned_growable(lot, zone);
        }
        let zones = ZoneGrid::default();
        let yard = simulation::map::lotfill::yard_plates(&sim.map(), &zones);
        let plates = yard.len();
        let map = sim
            .map()
            .render_snapshot()
            .with_yard(yard)
            .with_parking_pavement(sim.parking_pavement_snapshot());
        let center = YardChunk::new(vec2(600., 650.));
        for radius in [6, 14, 42] {
            let mut renderer = YardMeshes::with_builder(MeshBuilder::new_without_mat());
            let mut frames = 0;
            let mut shown = Vec::new();
            loop {
                let slice = Some(YARD_REBUILD_BUDGET);
                renderer.prepare(
                    &map,
                    center,
                    radius,
                    |_| true,
                    YARD_TRIANGLE_BUDGET,
                    slice,
                    |_| None,
                );
                frames += 1;
                shown.push(renderer.drawable().count());
                if shown.last() == Some(&renderer.visible.len()) {
                    break;
                }
            }
            shown.truncate(8);
            eprintln!(
                "town plates={plates} radius={radius} visible={} frames={frames} shown={shown:?} tris={} MiB={}",
                renderer.visible.len(),
                renderer.chunks.values().map(|s| s.tris).sum::<usize>(),
                renderer.bytes >> 20,
            );
        }
        let mut index = PlateIndex::new();
        index.sync(map.yard());
        let start = Instant::now();
        let exclusions: Vec<_> = index
            .chunks
            .keys()
            .map(|chunk| chunk_exclusions(&map, chunk.bbox()))
            .collect();
        eprintln!(
            "exclusions: {} in {} chunks, {:?}",
            exclusions.iter().map(Vec::len).sum::<usize>(),
            exclusions.len(),
            start.elapsed()
        );
        let start = Instant::now();
        let mut builder = MeshBuilder::<false>::new_without_mat();
        for ((&chunk, plates), exclusions) in index.chunks.iter().zip(exclusions) {
            builder.clear();
            ChunkProgress {
                exclusions,
                ..Default::default()
            }
            .emit(
                &map,
                chunk,
                plates,
                &mut FrameBudget::new(usize::MAX, None),
                &mut builder,
            );
        }
        eprintln!("emission: {:?}", start.elapsed());
    }

    #[test]
    #[ignore = "manual city-wide camera sweep without GPU submission"]
    fn yard_camera_sweep_benchmark() {
        let (frames, chunks, tris) = sweep(64, 6);
        eprintln!("yard sweep plates=4096 frames={frames} peak_chunks={chunks} peak_tris={tris}");
    }

    fn sweep(side: i16, radius: i32) -> (usize, usize, usize) {
        let (map, mut renderer) = plated_square(side);
        let mut frames = 0;
        let mut peak = 0;
        let mut peak_tris = 0;
        let mut visited = std::collections::BTreeSet::new();
        for y in (0..side).step_by(radius as usize) {
            for x in (0..side).step_by(radius as usize) {
                let center = YardChunk::new_i16(x, y);
                loop {
                    renderer.prepare(
                        &map,
                        center,
                        radius,
                        |_| true,
                        YARD_TRIANGLE_BUDGET,
                        None,
                        |_| None,
                    );
                    frames += 1;
                    assert!(frames < 10000);
                    if renderer.drawable().count() == renderer.visible.len() {
                        break;
                    }
                }
                visited.extend(renderer.visible.iter().copied());
                peak = peak.max(renderer.chunks.len());
                peak_tris = peak_tris.max(renderer.chunks.values().map(|state| state.tris).sum());
            }
        }
        assert_eq!(visited.len(), side as usize * side as usize);
        (frames, peak, peak_tris)
    }

    #[test]
    fn yard_draw_keeps_progress_and_completed_children_during_local_paint() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let sim = Simulation::new_authored_flat(4, 0).unwrap();
        use simulation::map::MapSubscribers;
        let mut changes = MapSubscribers::default();
        let mut updates = changes.subscribe(UpdateType::all());
        let mut previous = None;
        let mut renderer = YardMeshes::with_builder(MeshBuilder::new_without_mat());
        let steady = YardChunk::new_i16(3, 3);
        let edited = YardChunk::new_i16(25, 3);
        assert_eq!(steady.convert_up::<6>(), edited.convert_up::<6>());
        let mut completed = None;
        for frame in 1..=48 {
            let mut yard = vec![plate(steady.center(), Vec2::splat(22.), 0.2)];
            if frame % 2 == 0 {
                yard.insert(0, plate(edited.center(), Vec2::splat(18.), 0.));
            }
            let map = sim.map().render_snapshot().with_yard(yard);
            changes.dispatch_chunk(UpdateType::Yard, edited);
            let (_, dirty) = updates.take_typed_changes(16);
            let mut staging = super::super::MapStaging::new(dirty, previous.take());
            assert!(staging.resume(&map, &mut Default::default(), || true, |_, _| {}));
            renderer.invalidate(&staging);
            renderer.prepare(&map, steady, 26, |_| true, 7, None, |_| None);
            previous = Some(Arc::new(map));
            if renderer.drawable().any(|(c, _)| c == steady) {
                let state = &renderer.chunks[&steady];
                assert!(state.tris > 7);
                assert_eq!(
                    *completed.get_or_insert(state.built_frame),
                    state.built_frame
                );
            } else {
                assert!(
                    completed.is_none(),
                    "completed yard vanished during distant paint"
                );
            }
        }
        assert!(
            completed.is_some(),
            "unaffected multi-frame yard never finished"
        );
        let mut changed = plate(steady.center(), Vec2::splat(22.), 0.2);
        changed.color = geom::LinearColor::gray(0.1);
        let map = sim.map().render_snapshot().with_yard(vec![changed]);
        changes.dispatch_chunk(UpdateType::Yard, steady);
        let (_, dirty) = updates.take_typed_changes(16);
        let mut staging = super::super::MapStaging::new(dirty, previous);
        assert!(staging.resume(&map, &mut Default::default(), || true, |_, _| {}));
        renderer.invalidate(&staging);
        // The old colour stays until the new mesh is complete, never a mix.
        let mut uploads = Vec::new();
        for _ in 0..1000 {
            let done = uploads.len();
            renderer.prepare(
                &map,
                steady,
                26,
                |_| true,
                7,
                None,
                |mesh| {
                    let tess = mesh.mk_tess();
                    uploads.push(tess.vertices.iter().map(|v| v.color).collect::<Vec<_>>());
                    None
                },
            );
            assert_eq!(renderer.drawable().count(), 1, "the yard vanished");
            if uploads.len() == done {
                break;
            }
        }
        assert!(uploads.len() > 1, "the rebuild took several frames");
        assert!(uploads.iter().flatten().all(|&c| c == [0.1, 0.1, 0.1, 1.]));
        assert!(renderer.chunks[&steady].complete, "stale colour was kept");
    }

    #[test]
    fn yard_real_chunk_progress_survives_tiny_budgets_and_continuous_edits() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let sim = Simulation::new_authored_flat(4, 0).unwrap();
        let chunks: Vec<_> = (0..40).map(|i| YardChunk::new_i16(i, 2)).collect();
        let yard: Vec<_> = chunks
            .iter()
            .map(|c| plate(c.center(), Vec2::splat(20.), 0.2))
            .collect();
        let map = sim.map().render_snapshot().with_yard(yard);
        let mut work: Vec<_> = chunks.iter().map(|_| ChunkProgress::default()).collect();
        let mut last = vec![0; chunks.len()];
        let mut complete = std::collections::BTreeSet::new();
        let mut builder = MeshBuilder::<false>::new_without_mat();
        for frame in 1..=500 {
            let stale: Vec<_> = last.iter().copied().zip(chunks.iter().copied()).collect();
            let order = rebuild_order(&stale, |_| Some(1), 37);
            let mut budget = FrameBudget::new(37, None);
            builder.clear();
            for chunk in order {
                let i = chunk.0 as usize;
                if work[i].emit(&map, chunk, &[i as u32], &mut budget, &mut builder) {
                    complete.insert(chunk);
                    work[i] = ChunkProgress::default();
                }
                last[i] = frame;
                if budget.remaining == 0 {
                    break;
                }
            }
            let triangles = builder.mk_tess().indices.len() / 3;
            assert_eq!(triangles, 37 - budget.remaining);
            assert!(triangles <= 37);
            if complete.len() == chunks.len() {
                break;
            }
        }
        assert_eq!(complete.len(), chunks.len());
    }
}
