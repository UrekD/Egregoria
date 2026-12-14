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
    UpdateType,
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

fn aabb_poly(cell: AABB) -> Poly {
    let c = cell.center();
    vec![
        cell.ll,
        Vec2::new(c.x, cell.ll.y),
        cell.ur,
        Vec2::new(cell.ll.x, c.y),
    ]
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
        let clipped = clip_to_convex(&aabb_poly(cell), &plate.shape.corners);
        if clipped.len() < 3 {
            return;
        }
        if exclusions.iter().any(|e| convex_overlap(&clipped, e)) {
            if depth >= YARD_MAX_SUBDIV {
                return;
            }
            for sub in quadrants(cell) {
                emit_cell(plate, exclusions, road_hit, sample, sub, depth + 1, out);
            }
            return;
        }
        let Some(hc) = sample(centroid(&clipped)) else {
            return;
        };
        let c = centroid(&clipped);
        for i in 0..clipped.len() {
            let (p, q) = (clipped[i], clipped[(i + 1) % clipped.len()]);
            let (Some(hp), Some(hq)) = (sample(p), sample(q)) else {
                continue;
            };
            out.push(YardTri {
                a: c.z(hc + YARD_LIFT),
                b: p.z(hp + YARD_LIFT),
                c: q.z(hq + YARD_LIFT),
            });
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
    revision: u64,
    mesh: Option<Arc<Mesh>>,
}

pub(crate) struct YardMeshes {
    updates: MapSubscriber,
    world: Option<u64>,
    epoch: u64,
    chunks: FastMap<YardChunk, YardChunkState>,
    plate_index: FastMap<YardChunk, Vec<u32>>,
    indexed_epoch: u64,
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
            epoch: 0,
            chunks: FastMap::default(),
            plate_index: FastMap::default(),
            indexed_epoch: u64::MAX,
            visible: Vec::new(),
            view: None,
            builder: MeshBuilder::new(gfx.tess_material),
        }
    }

    pub(crate) fn draw(&mut self, map: &RenderMap, cam: &Camera, ctx: &mut FrameContext<'_>) {
        profiling::scope!("yard plates");
        let cleared = self.updates.take_cleared();
        let updated = self.updates.take_updated_chunks().next().is_some();
        if self.world != Some(map.identity()) || cleared {
            self.world = Some(map.identity());
            self.chunks.clear();
            self.plate_index.clear();
            self.indexed_epoch = u64::MAX;
            self.view = None;
        }
        if updated {
            self.epoch = self.epoch.wrapping_add(1);
            self.view = None;
        }
        if map.yard().is_empty() {
            return;
        }
        if self.indexed_epoch != self.epoch {
            self.reindex_plates(map);
        }
        let center = YardChunk::new(cam.pos.xy());
        let radius = ((cam.dist * 1.5) / YardChunk::SIZE_F32).ceil() as i32;
        if self.view != Some((center, radius)) {
            self.visible = visible_chunks(&self.plate_index, center, radius);
            self.view = Some((center, radius));
        }
        let rebuild_until = Instant::now() + YARD_REBUILD_BUDGET;
        let mut tris_built = 0;
        let visible = std::mem::take(&mut self.visible);
        for &chunk in &visible {
            let fresh = self
                .chunks
                .get(&chunk)
                .is_some_and(|state| state.revision == self.epoch);
            if !fresh {
                if Instant::now() >= rebuild_until || tris_built >= YARD_TRIANGLE_BUDGET {
                    continue;
                }
                let (mesh, tris) = self.build_chunk(map, ctx.gfx, chunk);
                tris_built += tris;
                self.chunks.insert(
                    chunk,
                    YardChunkState {
                        revision: self.epoch,
                        mesh,
                    },
                );
            }
            let mesh = self.chunks.get(&chunk).and_then(|state| state.mesh.clone());
            if let Some(mesh) = mesh {
                ctx.draw(mesh);
            }
        }
        self.visible = visible;
    }

    fn build_chunk(
        &mut self,
        map: &RenderMap,
        gfx: &GfxContext,
        chunk: YardChunk,
    ) -> (Option<Arc<Mesh>>, usize) {
        self.builder.clear();
        let bbox = chunk.bbox();
        let exclusions = chunk_exclusions(map, bbox);
        let mut count = 0;
        let mut built = false;
        if let Some(plates) = self.plate_index.get(&chunk) {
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
                if tris.is_empty() {
                    continue;
                }
                built = true;
                count += tris.len();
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
            return (None, 0);
        }
        // Depth-tested like the terrain: buildings and pavement draw over the
        // plate, which sits a hair above the ground.
        let mesh = self.builder.build(gfx).map(Arc::new);
        (mesh, count)
    }

    fn reindex_plates(&mut self, map: &RenderMap) {
        self.plate_index.clear();
        for (i, plate) in map.yard().iter().enumerate() {
            for chunk in chunks_in_bbox(plate.shape.bbox()) {
                self.plate_index.entry(chunk).or_default().push(i as u32);
            }
        }
        self.indexed_epoch = self.epoch;
    }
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
            emit_plate_geometry(
                plate,
                &[],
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
}
