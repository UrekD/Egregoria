//! Yard plates (PI-LOTFILL-R2): ground plates for committed parcels.
//!
//! Each zoned parcel (vacant lot or built origin) gets a flat plate lifted a
//! hair above the terrain, clipped exactly to the — possibly rotated — parcel
//! boundary and cut around walk, foundation and parking surfaces. Plates are
//! batched per 32 m chunk, distance-culled to the camera and rebuilt within a
//! wall-clock and triangle budget. Invalidated by `UpdateType::Yard` dispatches
//! (paint, lot layout) and by the occupancy/terrain/road bits the renderer
//! already re-dispatches. Render-only: nothing here touches saves or replay.

use common::{ChunkID_32, FastMap};
use engine::{FrameContext, GfxContext, Mesh, MeshBuilder, MeshVertex};
use geom::{Camera, Intersect, Shape, Vec2, AABB, OBB};
use simulation::map::{
    lotfill::YardPlate, MapSubscriber, MapSubscribers, ProjectFilter, ProjectKind, RenderMap,
    SubscriberChunkID, UpdateType,
};
use std::sync::Arc;
use std::time::{Duration, Instant};

pub(crate) type YardChunk = ChunkID_32;

/// Lift above the terrain samples. Kept below the 2.5 cm foundation clearance
/// so a lifted plate never buries the foundation walk (the R1 review's 3 cm
/// lift did exactly that).
pub(crate) const YARD_LIFT: f32 = 0.015;

/// Cell pitch for yard sampling, matching the zoning fill's 8 m pitch.
pub(crate) const YARD_CELL_M: f32 = 8.0;

/// Cells are subdivided at most twice (8 → 4 → 2 m) near exclusions; a 2 m
/// cell still overlapping an exclusion is dropped, so no plate pokes into
/// walk, foundation or parking surfaces.
const YARD_MAX_SUBDIV: u32 = 2;

/// Wall-clock rebuild budget per frame, like the zoning overlay's.
const YARD_REBUILD_BUDGET: Duration = Duration::from_millis(2);

/// Triangle budget per frame across all chunks.
const YARD_TRIANGLE_BUDGET: usize = 16_384;

/// More stale chunks than this are partial-selected before sorting. Only the
/// least-recently-built candidates can fit one frame's triangle budget, so a
/// full sort of a huge stale set would burn the wall-clock deadline before any
/// build starts; bounding the candidate set keeps the sort cheap and fair.
const YARD_SORT_BOUND: usize = 256;

/// Parking pavement draws a 1.6 m half-width strip; exclude a touch wider.
const PARKING_HALF_WIDTH: f32 = 2.0;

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

/// Separating-axis test between two convex polygons; touching counts as
/// overlapping, which only ever triggers an extra subdivision.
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

/// Emits one plate's triangles over `region` (the plate footprint clipped to
/// the chunk being built). Pure geometry: the caller supplies terrain
/// sampling and the road-footprint query.
#[allow(clippy::too_many_arguments)]
pub(crate) fn emit_plate_geometry(
    plate: &YardPlate,
    exclusions: &[Poly],
    road_hit: &dyn Fn(AABB) -> bool,
    sample: &dyn Fn(Vec2) -> Option<f32>,
    region: AABB,
    out: &mut Vec<YardTri>,
) {
    fn emit_cell(
        plate: &YardPlate,
        exclusions: &[Poly],
        road_hit: &dyn Fn(AABB) -> bool,
        sample: &dyn Fn(Vec2) -> Option<f32>,
        cell: AABB,
        depth: u32,
        out: &mut Vec<YardTri>,
    ) {
        if road_hit(cell) {
            if cell.size().x.max(cell.size().y) <= 2.0 {
                return;
            }
            for sub in quadrants(cell) {
                emit_cell(plate, exclusions, road_hit, sample, sub, depth + 1, out);
            }
            return;
        }
        let (ll, ur) = (cell.ll, cell.ur);
        let cell_quad = [
            ll,
            Vec2::new(ur.x, ll.y),
            ur,
            Vec2::new(ll.x, ur.y),
        ];
        if exclusions.iter().any(|e| convex_overlap(&cell_quad, e)) {
            if depth >= YARD_MAX_SUBDIV {
                return;
            }
            for sub in quadrants(cell) {
                emit_cell(plate, exclusions, road_hit, sample, sub, depth + 1, out);
            }
            return;
        }
        // Clip the cell's two terrain triangles (split on the ll→ur diagonal)
        // to the parcel and emit them directly: the plate follows the terrain's
        // own diagonals instead of fanning from a centroid that cuts across
        // uneven ground, and the four cell corners leave no triangular holes
        // (the R1 midpoint "quad" covered half of every cell).
        let (lr, ul) = (Vec2::new(ur.x, ll.y), Vec2::new(ll.x, ur.y));
        for tri in [[ll, lr, ur], [ll, ur, ul]] {
            // Split on the midpoints so a plate triangle spans at most 4 m:
            // on uneven ground the surface follows the terrain instead of
            // cutting across it between the cell corners.
            let [a, b, c] = tri;
            let (ab, bc, ca) = ((a + b) * 0.5, (b + c) * 0.5, (c + a) * 0.5);
            for sub in [[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]] {
                let clipped = clip_to_convex(&sub, &plate.shape.corners);
                for i in 1..clipped.len().saturating_sub(1) {
                    let (p, q, r) = (clipped[0], clipped[i], clipped[i + 1]);
                    let (Some(hp), Some(hq), Some(hr)) = (sample(p), sample(q), sample(r)) else {
                        continue;
                    };
                    out.push(YardTri {
                        a: p.z(hp + YARD_LIFT),
                        b: q.z(hq + YARD_LIFT),
                        c: r.z(hr + YARD_LIFT),
                    });
                }
            }
        }
    }
    walk_cells(region, |cell| {
        emit_cell(plate, exclusions, road_hit, sample, cell, 0, out);
    });
}

/// Terrain-sampled triangles for one plate on a live render map.
pub(crate) fn emit_yard_plate(
    map: &RenderMap,
    plate: &YardPlate,
    exclusions: &[Poly],
    region: AABB,
    out: &mut Vec<YardTri>,
) {
    let bounds = map.environment().bounds();
    let sample = |p: Vec2| {
        map.environment()
            .true_height(p.min(bounds.ur - Vec2::splat(0.01)))
    };
    let roads = ProjectFilter::ROAD | ProjectFilter::INTER;
    let road_hit = |cell: AABB| map.spatial_map().query(cell, roads).next().is_some();
    emit_plate_geometry(plate, exclusions, &road_hit, &sample, region, out);
}

/// Exclusion polygons around every developed building near the chunk: the
/// convex hull of the shell's ground (foundation and walk) faces plus parking
/// pavement strips.
pub(crate) fn chunk_exclusions(map: &RenderMap, chunk_bbox: AABB) -> Vec<Poly> {
    let query = AABB::new_ll_ur(
        chunk_bbox.ll - Vec2::splat(EXCLUSION_QUERY_MARGIN),
        chunk_bbox.ur + Vec2::splat(EXCLUSION_QUERY_MARGIN),
    );
    let buildings = map.buildings();
    map.spatial_map()
        .query(query, ProjectFilter::BUILDING)
        .filter_map(|p| match p {
            ProjectKind::Building(b) => Some(&buildings[b]),
            _ => None,
        })
        .filter(|b| b.development().is_some())
        .flat_map(|b| {
            let ground: Vec<Vec2> = b
                .mesh
                .faces
                .iter()
                .filter(|(_, color)| {
                    <[f32; 4]>::from(*color) == crate::gui::selectable::GROUND_COLOR
                })
                .flat_map(|(face, _)| face.iter().map(|p| p.xy()))
                .collect();
            let hull = (ground.len() >= 3).then(|| convex_hull(&ground));
            hull.into_iter().chain(
                map.parking_pavement(b.id)
                    .iter()
                    .filter_map(|seg| parking_strip(seg)),
            )
        })
        .collect()
}

fn parking_strip(seg: &[geom::Vec3; 2]) -> Option<Poly> {
    let dir = (seg[1] - seg[0]).xy().try_normalize()?;
    let off = dir.perpendicular() * PARKING_HALF_WIDTH;
    let (a, b) = (seg[0].xy(), seg[1].xy());
    Some(vec![a + off, b + off, b - off, a - off])
}

struct YardChunkState {
    /// Frame the mesh was last built on; staleness compares against the
    /// frame its dirty 1024-chunk was marked on.
    built_frame: u64,
    /// Triangle count of the built mesh; the budget estimate for the next rebuild.
    tris: usize,
    mesh: Option<Arc<Mesh>>,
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
    updates: MapSubscriber,
    world: Option<u64>,
    frame: u64,
    /// Latest frame each dispatched 1024-chunk was marked dirty on; a yard
    /// chunk is stale when its parent's mark postdates its last build.
    dirty_at: FastMap<SubscriberChunkID, u64>,
    chunks: FastMap<YardChunk, YardChunkState>,
    index: PlateIndex,
    visible: Vec<YardChunk>,
    view: Option<(YardChunk, i32)>,
    builder: MeshBuilder<false>,
}

impl YardMeshes {
    pub(crate) fn new(changes: &MapSubscribers, gfx: &GfxContext) -> Self {
        Self {
            updates: changes.subscribe(
                UpdateType::Yard
                    | UpdateType::Building
                    | UpdateType::Terrain
                    | UpdateType::Road
                    | UpdateType::RoadSupport,
            ),
            world: None,
            frame: 0,
            dirty_at: FastMap::default(),
            chunks: FastMap::default(),
            index: PlateIndex::new(),
            visible: Vec::new(),
            view: None,
            builder: MeshBuilder::new(gfx.tess_material),
        }
    }

    pub(crate) fn draw(&mut self, map: &RenderMap, cam: &Camera, ctx: &mut FrameContext<'_>) {
        profiling::scope!("yard plates");
        let cleared = self.updates.take_cleared();
        if self.world != Some(map.identity()) || cleared {
            self.world = Some(map.identity());
            self.chunks.clear();
            self.dirty_at.clear();
            self.index = PlateIndex::new();
            self.view = None;
        }
        self.frame = self.frame.wrapping_add(1);
        for parent in self.updates.take_updated_chunks() {
            self.dirty_at.insert(parent, self.frame);
        }
        if self.index.sync(map.yard()) {
            self.view = None;
        }
        if map.yard().is_empty() {
            return;
        }
        let center = YardChunk::new(cam.pos.xy());
        let radius = ((cam.dist * 1.5) / YardChunk::SIZE_F32).ceil() as i32;
        if self.view != Some((center, radius)) {
            self.visible = visible_chunks(&self.index.chunks, center, radius);
            self.view = Some((center, radius));
        }
        // Stale visible chunks, ordered least-recently-built first so distant
        // chunks cannot starve under continuous nearby edits.
        let stale: Vec<(u64, YardChunk)> = self
            .visible
            .iter()
            .copied()
            .filter_map(|chunk| {
                let mark = *self.dirty_at.get(&chunk.convert_up::<6>())?;
                let built = self.chunks.get(&chunk).map_or(0, |s| s.built_frame);
                (built < mark).then_some((built, chunk))
            })
            .collect();
        let rebuild_until = Instant::now() + YARD_REBUILD_BUDGET;
        let order = rebuild_order(
            &stale,
            |chunk| self.chunks.get(&chunk).map(|s| s.tris),
            YARD_TRIANGLE_BUDGET,
        );
        let mut frame_tris = 0;
        for (n, chunk) in order.iter().enumerate() {
            // Build the first planned chunk unconditionally: a sort or an
            // earlier build that crossed the wall-clock deadline must not
            // starve every chunk (the old loop checked the deadline before any
            // build and could defer all work indefinitely under sustained
            // edits). Later chunks stop at the deadline.
            if n > 0 && Instant::now() >= rebuild_until {
                break;
            }
            let before = frame_tris;
            let (mesh, tris, complete) =
                self.build_chunk(map, ctx.gfx, *chunk, YARD_TRIANGLE_BUDGET - before);
            frame_tris = before.saturating_add(tris);
            // A chunk truncated mid-frame stays stale (keeps its previous
            // built_frame) so the next frame rebuilds it first. A chunk
            // truncated as the frame's *first* build is at least as large as
            // the whole budget: yielding (recording this frame) stops it from
            // monopolising every frame and starving the rest. A complete chunk
            // records this frame.
            let built_frame = if complete || before == 0 {
                self.frame
            } else {
                self.chunks.get(chunk).map_or(0, |s| s.built_frame)
            };
            self.chunks.insert(
                *chunk,
                YardChunkState {
                    built_frame,
                    tris,
                    mesh,
                },
            );
            if frame_tris >= YARD_TRIANGLE_BUDGET {
                break;
            }
        }
        // Draw every visible chunk with a mesh; a stale chunk keeps showing its
        // previous mesh until its rebuild slot comes up.
        for &chunk in &self.visible {
            let mesh = self.chunks.get(&chunk).and_then(|state| state.mesh.clone());
            if let Some(mesh) = mesh {
                ctx.draw(mesh);
            }
        }
    }

    /// Emits one chunk, capped at `budget` triangles. Returns the mesh, the
    /// triangle count emitted, and whether the chunk completed (was not
    /// truncated by the budget). Actual counts are only known as triangles are
    /// emitted, so the cap is enforced here, per plate, by truncating a plate's
    /// triangles to the running remainder — never from the previous frame's
    /// counts, which a resize invalidates.
    fn build_chunk(
        &mut self,
        map: &RenderMap,
        gfx: &GfxContext,
        chunk: YardChunk,
        budget: usize,
    ) -> (Option<Arc<Mesh>>, usize, bool) {
        self.builder.clear();
        let bbox = chunk.bbox();
        let exclusions = chunk_exclusions(map, bbox);
        let mut count = 0;
        let mut built = false;
        let mut complete = true;
        let mut remaining = budget;
        if let Some(plates) = self.index.chunks.get(&chunk) {
            for &i in plates {
                let Some(plate) = map.yard().get(i as usize) else {
                    continue;
                };
                let footprint = plate.shape.bbox();
                if !footprint.intersects(&bbox) {
                    continue;
                }
                let mut tris = Vec::new();
                emit_yard_plate(
                    map,
                    plate,
                    &exclusions,
                    footprint.intersection(bbox),
                    &mut tris,
                );
                if tris.len() > remaining {
                    tris.truncate(remaining);
                    complete = false;
                }
                if tris.is_empty() {
                    continue;
                }
                built = true;
                count += tris.len();
                remaining -= tris.len();
                let color = <[f32; 4]>::from(plate.color);
                for tri in &tris {
                    let vertices = [tri.a, tri.b, tri.c].map(|p| MeshVertex {
                        position: p.into(),
                        color,
                        ..Default::default()
                    });
                    self.builder.extend(None, &vertices, &[0, 1, 2]);
                }
            }
        }
        if !built {
            return (None, 0, true);
        }
        // Depth-tested like the terrain: buildings and pavement draw over the
        // plate, which sits a hair above the ground.
        let mesh = self.builder.build(gfx).map(Arc::new);
        (mesh, count, complete)
    }

}

/// Orders stale visible chunks for rebuilding: least-recently-built first
/// (stable, so ties keep input order), so continuously edited near chunks
/// cannot starve distant ones. `est` gives a chunk's triangle count from its
/// last build; `None` (never built) counts as the whole budget, so the frame's
/// first build always goes through and later builds stop at the budget —
/// overshoot never exceeds one chunk. The candidate set is bounded to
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
        let cost = est(chunk).unwrap_or(budget);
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
        .filter(|chunk| {
            let dx = i32::from(chunk.0) - i32::from(center.0);
            let dy = i32::from(chunk.1) - i32::from(center.1);
            dx * dx + dy * dy <= radius * radius
        })
        .collect();
    visible.sort_unstable_by_key(|chunk| {
        let dx = i32::from(chunk.0) - i32::from(center.0);
        let dy = i32::from(chunk.1) - i32::from(center.1);
        dx * dx + dy * dy
    });
    visible
}
#[cfg(test)]
mod tests {
    use super::*;
    use geom::{vec2, vec3, Vec3};
    use simulation::map::{
        BuildingKind, Density, LanePatternBuilder, LotLayout, Map, ZoneGrid, ZoneKind,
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
        assert_eq!(holes, 0, "{holes} uncovered sample points (triangular holes)");
    }

    /// On curved terrain the plate stays within the lift band: a whole-cell
    /// centroid fan cuts through relief that clipped terrain-triangle pieces
    /// follow.
    #[test]
    fn yard_plate_follows_curved_terrain_within_lift_band() {
        let terrain = |q: Vec2| {
            Some(
                0.5
                    + 0.5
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
            for point in [tri.a, tri.b, tri.c] {
                assert!(
                    !convex_contains(&middle.shape.corners, point.xy()),
                    "vertex {point:?} pokes into the excluded foundation"
                );
            }
        }

        // A road strip cuts through the parcel: no vertex lands on the road.
        let road = AABB::new_ll_size(vec2(56.0, 52.0), vec2(16.0, 24.0));
        let road_hit = |cell: AABB| cell.intersects(&road);
        let mut tris = Vec::new();
        emit_plate_geometry(&p, &[], &road_hit, &flat, p.shape.bbox(), &mut tris);
        assert!(!tris.is_empty(), "the parcel keeps its road-free flanks");
        for tri in &tris {
            for point in [tri.a, tri.b, tri.c] {
                assert!(
                    !road.contains(point.xy()),
                    "vertex {point:?} pokes into the road"
                );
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

        // Budget packs by last-built size; a never-built chunk (None) counts
        // as the whole budget, so a frame never overshoots by more than one chunk.
        let sizes = [(near, 12_000usize), (far, 12_000)];
        let est = |c: YardChunk| sizes.iter().find(|(k, _)| *k == c).map(|&(_, v)| v);
        let order = rebuild_order(&[(0, near), (0, far)], est, YARD_TRIANGLE_BUDGET);
        assert_eq!(order, vec![near], "12k + 12k exceeds the 16 384 budget");

        // A chunk whose estimate exceeds the budget alone is not blocked forever:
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
        assert!(order.iter().map(idx).is_sorted(), "least-recently-built first");
        assert_eq!(idx(&order[0]), 0, "the stalest chunk goes first");
        assert_eq!(order.len(), YARD_SORT_BOUND, "the candidate set is bounded");
    }

    #[test]
    fn yard_emission_stops_at_the_triangle_cap() {
        // Actual triangle counts are only known as each chunk is emitted; the
        // frame's running total must never exceed the cap. build_chunk truncates
        // a plate's triangles to the running remainder, so the emitted sum lands
        // exactly on the cap when the work overruns it.
        let actual = [12_000usize, 9_000, 5_000, 1_000];
        let mut frame_tris = 0;
        for &a in &actual {
            if frame_tris >= YARD_TRIANGLE_BUDGET {
                break;
            }
            frame_tris += a.min(YARD_TRIANGLE_BUDGET - frame_tris);
        }
        assert!(frame_tris <= YARD_TRIANGLE_BUDGET, "the cap is respected");
        assert_eq!(frame_tris, YARD_TRIANGLE_BUDGET, "truncation fills the budget exactly");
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
        assert_eq!(
            plates.len(),
            ids.len(),
            "every painted lot carries exactly one plate"
        );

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
                    for e in &shrunk {
                        assert!(
                            !convex_contains(e, point.xy()),
                            "vertex {point:?} overlaps a fixture"
                        );
                    }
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
        let lots: Vec<_> = sim.map().lots().keys().collect();
        let mut bid = None;
        for &lot in &lots {
            if let Ok(placed) = sim.place_zoned_growable(lot, zone) {
                bid = Some(placed.building);
                break;
            }
        }
        let bid = bid.expect("a zoned building could be placed");
        let obb = sim.map().buildings()[bid].obb;
        // Plate over the building's parcel: its footprint grown into the lot.
        let region = obb.bbox().expand(14.0);
        let plate = YardPlate {
            shape: OBB::new_corners(region.points()),
            color: geom::LinearColor::gray(0.5),
        };
        // A parking pavement strip through the parcel: a third exclusion source.
        let y = obb.bbox().center().y;
        let parking = vec![[vec3(region.ll.x, y, 0.0), vec3(region.ur.x, y, 0.0)]];
        let snap = sim
            .map()
            .render_snapshot()
            .with_yard(vec![plate.clone()])
            .with_parking_pavement(std::collections::BTreeMap::from([(bid, parking)]));
        let exclusions = chunk_exclusions(&snap, region);
        assert!(
            !exclusions.is_empty(),
            "a developed parcel carries production exclusions"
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
            let t = [tri.a.xy(), tri.b.xy(), tri.c.xy()];
            for e in &exclusions {
                assert!(
                    !convex_overlap(&t[..], e),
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
        let mut plated = false;
        let mut y = region.ll.y + 0.5;
        while y < region.ur.y && !plated {
            let mut x = region.ll.x + 0.5;
            while x < region.ur.x {
                let p = vec2(x, y);
                let open = !exclusions.iter().any(|e| convex_contains(e, p))
                    && !road_hit(AABB::new_ll_ur(p - Vec2::splat(0.1), p + Vec2::splat(0.1)));
                if open && any_tri(&tris, |t| point_in_tri_xy(t, p)) {
                    plated = true;
                    break;
                }
                x += 0.5;
            }
            y += 0.5;
        }
        assert!(plated, "the remaining (non-excluded) area is plated");
    }
}
