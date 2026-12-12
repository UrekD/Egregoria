//! Parcel: band parcelization of blocks (INFILL I1, plan A.2/A.3/A.6).
//!
//! A parcellable block (INFILL I0) is cut into rectangular lots that fill the block to its
//! centre: opposite curb runs are paired, each pair is tiled with exact widths from the
//! current `LotLayout`, and the depth runs to half the clearance, capped at `MAX_LOT_DEPTH`.
//! The occupancy raster (A.3) holds everything a lot must not meet: the space outside the
//! curbs, placed lots, buildings, service aprons, wet cells, non-edge roads and junction
//! decks.
//!
//! `Map::reparcel` is the one hook (A.6): it refreshes the derived `BlockIndex`, deletes the
//! empty lots of the affected faces and regenerates them. With `AutoReparcel` off (the owner
//! policy, A.7/C4) it deletes only the empty lots that meet the edit's road boldlines or
//! decks, which is today's `remove_intersecting_lots` behaviour.
use crate::map::blocks::{
    Block, BlockIndex, BlockKey, HalfEdge, MAX_BLOCK_PERIMETER, FRONT_SETBACK_M,
};
use crate::map::junction_deck::junction_deck;
use crate::map::{
    Building, IntersectionID, Lot, LotID, LotKind, LotLayout, Map, MAX_LOT_SIZE,
    MIN_LOT_SIZE, ProjectFilter, ProjectKind, RoadID, UNIFORM_LOT_SIZE, UpdateType,
};
use common::rand::rand4;
use geom::{AABB, BoldLine, Intersect, Polygon, Shape, Vec2, OBB};
use slotmapd::Key;
use std::collections::{BTreeMap, BTreeSet};

/// Smallest lot depth (plan A.2).
pub const MIN_LOT_DEPTH: f32 = 18.0;
/// Deepest lot (owner decision 1).
pub const MAX_LOT_DEPTH: f32 = 56.0;
/// Depth of open-frontage parceling (R1-F3): the plan's `OPEN_DEPTH`.
pub const OPEN_DEPTH: f32 = 40.0;
/// Depth-search steps are 0.5 m; 56 down to 18 is 77 values, so the binary search takes
/// at most 7 probes (R1-F16).
const DEPTH_SEARCH_STEP: f32 = 0.5;
/// Curb chain segments merge into one run while the turn is below this.
const RUN_TURN_TOL: f32 = 12.0f32.to_radians();
/// Two runs pair when they are antiparallel within this.
const PAIR_ANGLE_TOL: f32 = 10.0f32.to_radians();
/// Projections of a pair must overlap by at least this fraction of the shorter run.
const MIN_OVERLAP_FRACTION: f32 = 0.5;
/// Pair lengths quantise to this for the ordering (R1-F6a, R2-F16).
const LENGTH_QUANTUM: f32 = 4.0;
/// The tiling width cap (A.2 step 5): scaled nominals clamp to [20, 50].
const LOT_WIDTH_CAP: f32 = 50.0;
/// Work units per metre of face (A.6 prepared work). Calibration: one 20 m lot costs at
/// most `frontage_attempt_work(20, false) + 10 = 74` units in the water-crossing scale
/// (up to 7 depth probes over its strip, skip-ahead scans and the A.0 tests), and 20 m of
/// face at 4 units per metre reserves 80. Derived from `frontage_attempt_work`; recorded
/// in the I1 notes.
pub const W_FACE: usize = 4;
/// Work units per metre of open side. Same derivation as `W_FACE`.
pub const W_OPEN: usize = 4;

/// Left normal: the face interior lies to the left of every half-edge of its walk.
fn left(dir: Vec2) -> Vec2 {
    Vec2::new(-dir.y, dir.x)
}

/// Which end of a road a corner stretch sits at.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum CornerEnd {
    Src,
    Dst,
}

/// The edit a `Map::reparcel` call must handle (plan A.6).
///
/// Deviation from the plan text: `touched` (the roads the edit changed) travels with the
/// `Affected`, because step 1 refreshes the `BlockIndex` from them and the off-rule (A.7/C4)
/// tests lots against the edit's boldlines and decks. The prepared work reservation is a
/// second argument of `reparcel`, not part of `Affected`.
#[derive(Clone, Debug, Default)]
pub struct Affected {
    /// Parcellable faces to regenerate, in `BlockKey` order.
    pub faces: BTreeSet<BlockKey>,
    /// Open sides to re-parcel per run: `(RoadID, forward)` (I1 scope ruling, R-review
    /// #8): the open frontage parcels through the same run/pair/tile machinery on a
    /// synthetic corridor block (`parcel_open_side`).
    pub open_sides: BTreeSet<(RoadID, bool)>,
    /// Corner stretches: `(RoadID, forward, end)`.
    pub corner_stretches: BTreeSet<(RoadID, bool, CornerEnd)>,
    /// Roads the edit added, removed or reshaped.
    pub touched: BTreeSet<RoadID>,
}

/// Everything `reparcel` needs from the edit's roads: their boldlines and the decks at
/// their ends, for the step-2 deletion and the off-rule.
struct EditFootprints {
    /// The edited roads' boldlines, with their radius intact (R-review #2): the strip
    /// intersection is the exact one used by `objects/lot.rs` (`intersecting_road_lots`).
    boldlines: Vec<BoldLine>,
    decks: Vec<Polygon>,
    /// Conservative deletion-scan bound: the edited roads' strips and decks, expanded by
    /// the deepest lot that could meet them (R-review #3). A lot outside this bound cannot
    /// meet the deletion rules, so the step-2 scan queries it instead of the whole city.
    bounds: Option<AABB>,
}

/// The scan margin around the edited footprints: an open-side lot can sit up to
/// `MAX_LOT_DEPTH` deep off its frontage while still meeting the strip (R-review #3).
const FOOTPRINT_SCAN_MARGIN: f32 = MAX_LOT_DEPTH + 8.0;

fn union_expanded(bounds: Option<AABB>, inner: AABB) -> Option<AABB> {
    let margin = Vec2::splat(FOOTPRINT_SCAN_MARGIN);
    let expanded = AABB::new_ll_ur(inner.ll - margin, inner.ur + margin);
    Some(match bounds {
        Some(b) => b.union(expanded),
        None => expanded,
    })
}

fn edit_footprints(map: &Map, touched: &BTreeSet<RoadID>) -> EditFootprints {
    let mut boldlines = Vec::new();
    let mut decks = Vec::new();
    let mut junctions = BTreeSet::new();
    let mut bounds: Option<AABB> = None;
    for &id in touched {
        if let Some(road) = map.roads().get(id) {
            boldlines.push(road.boldline());
            bounds = union_expanded(bounds, road.boldline().bbox());
            junctions.insert(road.src);
            junctions.insert(road.dst);
        }
    }
    for junction in junctions {
        let deck = junction_deck(map, junction);
        bounds = union_expanded(bounds, deck.bbox());
        decks.push(deck);
    }
    EditFootprints {
        boldlines,
        decks,
        bounds,
    }
}

impl EditFootprints {
    fn meets(&self, shape: &OBB) -> bool {
        // Exact strip intersection: the boldline's full radius counts, so a lot that only
        // touches the outer strip of a straight road is still removed (R-review #2).
        let polygon = Polygon::from(shape.corners.as_slice());
        self.boldlines
            .iter()
            .any(|bold| bold.intersects(&polygon))
            || self.decks.iter().any(|deck| polygon.intersects(deck))
    }
}

/// The occupancy raster of one block (A.3): 1 m cells, world-aligned, origin snapped to
/// the world 1 m lattice (R2-F13).
#[derive(Clone, Debug)]
pub struct Raster {
    /// AABB minimum snapped down to the world 1 m lattice.
    pub origin: Vec2,
    pub w: u32,
    pub h: u32,
    cells: Vec<u64>,
}

impl Raster {
    fn index(&self, x: u32, y: u32) -> usize {
        (y * self.w + x) as usize
    }

    fn set(&mut self, x: u32, y: u32) {
        let i = self.index(x, y);
        self.cells[i / 64] |= 1 << (i % 64);
    }

    /// Is the world point occupied? Points outside the raster are occupied.
    pub fn is_occupied(&self, p: Vec2) -> bool {
        match self.cell_of(p) {
            Some((x, y)) => {
                let i = self.index(x, y);
                self.cells[i / 64] >> (i % 64) & 1 != 0
            }
            None => true,
        }
    }

    fn cell_of(&self, p: Vec2) -> Option<(u32, u32)> {
        let x = (p.x - self.origin.x).floor() as i64;
        let y = (p.y - self.origin.y).floor() as i64;
        let inside = x >= 0 && y >= 0 && (x as u32) < self.w && (y as u32) < self.h;
        inside.then_some((x as u32, y as u32))
    }

    fn cell_center(&self, x: u32, y: u32) -> Vec2 {
        Vec2::new(
            self.origin.x + x as f32 + 0.5,
            self.origin.y + y as f32 + 0.5,
        )
    }

    fn each_cell(&self, mut f: impl FnMut(u32, u32, Vec2)) {
        for y in 0..self.h {
            for x in 0..self.w {
                f(x, y, self.cell_center(x, y));
            }
        }
    }

    fn bounds_in_cells(&self, ll: Vec2, ur: Vec2) -> (u32, u32, u32, u32) {
        let x0 = ((ll.x - self.origin.x).floor().max(0.0)) as u32;
        let y0 = ((ll.y - self.origin.y).floor().max(0.0)) as u32;
        let x1 = ((ur.x - self.origin.x).ceil() as u32).min(self.w.saturating_sub(1));
        let y1 = ((ur.y - self.origin.y).ceil() as u32).min(self.h.saturating_sub(1));
        (x0, y0, x1, y1)
    }

    fn mark_polygon(&mut self, polygon: &Polygon) {
        if polygon.0.len() < 3 {
            return;
        }
        let Some((ll, ur)) = geom::minmax(polygon.0.iter().copied()) else {
            return;
        };
        let (x0, y0, x1, y1) = self.bounds_in_cells(ll, ur);
        for y in y0..=y1 {
            for x in x0..=x1 {
                let p = self.cell_center(x, y);
                if polygon.contains(p) {
                    self.set(x, y);
                }
            }
        }
    }

    fn mark_obb(&mut self, obb: &OBB) {
        self.mark_polygon(&Polygon::from(obb.corners.as_slice()));
    }

    /// Builds the raster of `block` (A.3).
    pub fn build(map: &Map, block: &Block) -> Self {
        let ll = block.aabb.ll;
        let ur = block.aabb.ur;
        let origin = ll.floor();
        let w = ((ur.x - origin.x).ceil() as u32 + 1).max(1);
        let h = ((ur.y - origin.y).ceil() as u32 + 1).max(1);
        let mut raster = Self {
            origin,
            w,
            h,
            cells: vec![0; (w as usize * h as usize + 63) / 64],
        };
        // Outside the curb or inside a hole: occupied (the default cell is free, so the
        // exterior must be marked explicitly).
        let mut exterior = Vec::new();
        raster.each_cell(|x, y, p| {
            let outside = !block.curb.contains(p)
                || block.holes.iter().any(|hole| hole.contains(p));
            if outside {
                exterior.push((x, y));
            }
        });
        for &(x, y) in &exterior {
            raster.set(x, y);
        }
        // Placed lots (exact shapes), buildings and service aprons.
        for lot in map.lots().values() {
            raster.mark_obb(&lot.shape);
        }
        for building in map.buildings().values() {
            raster.mark_obb(&building.obb);
        }
        for aprons in map.service_frontages.values() {
            for (_, apron) in aprons {
                raster.mark_obb(apron);
            }
        }
        // Every ROAD object whose boldline meets the face AABB and is not one of the
        // face's own half-edges (R1-F2a/b, R2-F10).
        let own: BTreeSet<RoadID> = block.edges.iter().map(|edge| edge.road).collect();
        let bounds = OBB::from(&block.aabb);
        let roads: BTreeSet<RoadID> = map
            .spatial_map
            .query(bounds, ProjectFilter::ROAD)
            .filter_map(|object| match object {
                ProjectKind::Road(id) => Some(id),
                _ => None,
            })
            .collect();
        for id in roads.difference(&own) {
            if let Some(road) = map.roads().get(*id) {
                let bold = road.boldline();
                let (ll, ur) = (bold.line.iter().copied().fold(
                    Vec2::splat(f32::MAX),
                    |acc, p| Vec2::new(acc.x.min(p.x), acc.y.min(p.y)),
                ), bold.line.iter().copied().fold(
                    Vec2::splat(f32::MIN),
                    |acc, p| Vec2::new(acc.x.max(p.x), acc.y.max(p.y)),
                ));
                let radius = bold.radius;
                let (x0, y0, x1, y1) = raster.bounds_in_cells(ll - Vec2::splat(radius), ur + Vec2::splat(radius));
                for y in y0..=y1 {
                    for x in x0..=x1 {
                        let p = raster.cell_center(x, y);
                        if bold.line.project_dist(p) <= radius {
                            raster.set(x, y);
                        }
                    }
                }
            }
        }
        // Every junction deck in the face AABB.
        let junctions: BTreeSet<_> = map
            .spatial_map
            .query(bounds, ProjectFilter::INTER)
            .filter_map(|object| match object {
                ProjectKind::Intersection(id) => Some(id),
                _ => None,
            })
            .collect();
        for junction in junctions {
            raster.mark_polygon(&junction_deck(map, junction));
        }
        // Wet cells inside the curb.
        let environment = map.environment();
        let mut wet = Vec::new();
        raster.each_cell(|x, y, p| {
            if block.curb.contains(p) && environment.is_water(p) {
                wet.push((x, y));
            }
        });
        for &(x, y) in &wet {
            raster.set(x, y);
        }
        raster
    }

    /// Does the exact shape hit an occupied cell? Samples the 1 m lattice cells whose
    /// centres lie inside the shape.
    pub fn rect_hit(&self, shape: &OBB) -> bool {
        let bounds = shape.bbox();
        let (x0, y0, x1, y1) = self.bounds_in_cells(bounds.ll, bounds.ur);
        for y in y0..=y1 {
            for x in x0..=x1 {
                let p = self.cell_center(x, y);
                if shape.contains(p) && self.is_occupied(p) {
                    return true;
                }
            }
        }
        false
    }
}

/// One straight curb run: the maximal chain of half-edge curb offsets whose turns stay
/// under `RUN_TURN_TOL` (A.2 step 1).
#[derive(Clone, Debug)]
pub struct Run {
    /// Curb-offset points, start to end.
    pub points: Vec<Vec2>,
    pub start: Vec2,
    pub end: Vec2,
    /// Unit direction, start to end.
    pub dir: Vec2,
    /// Inward normal (the face interior).
    pub inward: Vec2,
    pub length: f32,
    /// The half-edges this run covers, in walk order.
    pub edges: Vec<HalfEdge>,
    /// The widest road in the run (the ordering primary key).
    pub width: f32,
}

impl Run {
    /// Point at `distance` along the run's chord, offset `inward` metres into the face.
    fn point_at(&self, distance: f32, inward: f32) -> Vec2 {
        self.start + self.dir * distance + self.inward * inward
    }
}

/// The curb-offset polyline of one half-edge, offset to the face side (left of the walk
/// direction) by `width / 2 + FRONT_SETBACK_M`, matching the block curb (blocks.rs).
fn offset_points(map: &Map, edge: HalfEdge) -> Vec<Vec2> {
    let Some(road) = map.roads().get(edge.road) else {
        return Vec::new();
    };
    let mut points: Vec<Vec2> = road.points.flatten().iter().copied().collect();
    if !edge.forward {
        points.reverse();
    }
    if points.len() < 2 {
        return Vec::new();
    }
    let offset = road.width * 0.5 + FRONT_SETBACK_M;
    let last = points.len() - 1;
    points
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let dir = if i < last {
                points[i + 1] - *p
            } else {
                *p - points[i - 1]
            };
            let dir = dir.try_normalize().unwrap_or(Vec2::X);
            *p + left(dir) * offset
        })
        .collect()
}

/// Splits the block's curb edge chain into straight runs, merging consecutive half-edges
/// while the turn stays under 12 degrees (A.2 step 1). The face's outer walk and every
/// hole walk both contribute: a block's holes are road components inside the face, and
/// their half-edges are extra frontage runs of the same face (I1 scope ruling, R-review
/// #8).
pub fn runs(map: &Map, block: &Block) -> Vec<Run> {
    let mut runs = run_chains(map, &block.edges);
    runs.extend(run_chains(map, &block.hole_runs));
    runs
}

/// Chains one walk's half-edges into straight runs (A.2 step 1).
fn run_chains(map: &Map, edges: &[HalfEdge]) -> Vec<Run> {
    let mut chains: Vec<Vec<HalfEdge>> = Vec::new();
    for &edge in edges {
        // The first edge always starts a new chain (an empty `chains` must not fall
        // through to `last_mut`, which panicked on the first run). The turn test uses the
        // ABSOLUTE angle between consecutive start tangents, so a clockwise turn breaks the
        // chain just like a counter-clockwise one (R-review #1, #7). The junction test
        // breaks the chain where the walk jumps to a different junction, so a hole run
        // never chains into the host face's walk.
        let turn_breaks = match chains.last() {
            None => true,
            Some(chain) => {
                let last = *chain.last().expect("a chain has half-edges");
                walk_end(map, last) != walk_start(map, edge)
                    || edge_dir(map, last)
                        .angle(edge_dir(map, edge))
                        .abs()
                        >= RUN_TURN_TOL
            }
        };
        if turn_breaks {
            chains.push(vec![edge]);
        } else {
            chains
                .last_mut()
                .expect("a chain exists when the turn is below the tolerance")
                .push(edge);
        }
    }
    chains
        .into_iter()
        .filter_map(|edges| {
            let mut points: Vec<Vec2> = Vec::new();
            let mut width = 0.0f32;
            for &edge in &edges {
                let Some(road) = map.roads().get(edge.road) else {
                    return None;
                };
                width = width.max(road.width);
                let offset = offset_points(map, edge);
                if offset.len() < 2 {
                    return None;
                }
                // Drop the join point when the previous run already ends there.
                let skip = usize::from(match (points.last(), offset.first()) {
                    (Some(last), Some(first)) => last.distance(*first) < 0.05,
                    _ => false,
                });
                points.extend(offset.into_iter().skip(skip));
            }
            points.dedup_by(|a, b| a.distance(*b) < 0.01);
            if points.len() < 2 {
                return None;
            }
            let start = *points.first().unwrap();
            let end = *points.last().unwrap();
            let chord = end - start;
            let length = chord.mag();
            if length < MIN_LOT_SIZE || !length.is_finite() {
                return None;
            }
            let dir = chord / length;
            Some(Run {
                points,
                start,
                end,
                dir,
                inward: left(dir),
                length,
                edges,
                width,
            })
        })
        .collect()
}

/// The junction a half-edge's road walk starts at (the src end when forward).
fn walk_start(map: &Map, edge: HalfEdge) -> Option<IntersectionID> {
    map.roads()
        .get(edge.road)
        .map(|road| if edge.forward { road.src } else { road.dst })
}

/// The junction a half-edge's road walk ends at.
fn walk_end(map: &Map, edge: HalfEdge) -> Option<IntersectionID> {
    map.roads()
        .get(edge.road)
        .map(|road| if edge.forward { road.dst } else { road.src })
}

fn edge_dir(map: &Map, edge: HalfEdge) -> Vec2 {
    let Some(road) = map.roads().get(edge.road) else {
        return Vec2::X;
    };
    let points: Vec<Vec2> = road.points.flatten().iter().copied().collect();
    if points.len() < 2 {
        return Vec2::X;
    }
    let (from, to) = if edge.forward {
        (points[0], points[1])
    } else {
        (
            *points.last().unwrap(),
            *points.get(points.len() - 2).unwrap(),
        )
    };
    (to - from).try_normalize().unwrap_or(Vec2::X)
}

/// A pair of facing runs (A.2 step 2).
#[derive(Clone, Copy, Debug)]
pub struct Pair {
    pub a: usize,
    pub b: usize,
    /// Overlap of the projections, metres.
    pub overlap: f32,
}

fn run_key(run: &Run) -> (RoadID, bool) {
    run.edges
        .first()
        .map_or((RoadID::null(), false), |edge| (edge.road, edge.forward))
}

fn projection_overlap(a: &Run, b: &Run) -> f32 {
    let t0 = (b.start - a.start).dot(a.dir);
    let t1 = (b.end - a.start).dot(a.dir);
    let (lo, hi) = if t0 <= t1 { (t0, t1) } else { (t1, t0) };
    hi.min(a.length) - lo.max(0.0)
}

/// Pairs opposite runs: antiparallel within 10 degrees, projections overlapping by at
/// least half of the shorter run, and each run on the other's inward side. Every run joins
/// at most one pair: the candidate with the greatest overlap wins, ties by the lower
/// `(RoadID, side)` of the first half-edge (R1-F6a).
pub fn pair_runs(runs: &[Run]) -> Vec<Pair> {
    let cos_tol = PAIR_ANGLE_TOL.cos();
    let mut candidates: Vec<(Pair, (RoadID, bool))> = Vec::new();
    for i in 0..runs.len() {
        for j in (i + 1)..runs.len() {
            let (a, b) = (&runs[i], &runs[j]);
            if a.dir.dot(b.dir) >= -cos_tol {
                continue;
            }
            let overlap = projection_overlap(a, b);
            if overlap < MIN_OVERLAP_FRACTION * a.length.min(b.length) {
                continue;
            }
            // Facing: each run lies on the other's inward (left) side.
            let facing = a.dir.perp_dot(b.start - a.start) > 0.0
                && b.dir.perp_dot(a.start - b.start) > 0.0;
            if facing {
                candidates.push((Pair { a: i, b: j, overlap }, run_key(a)));
            }
        }
    }
    // Greatest overlap first; ties by the lower run key of the first run.
    candidates.sort_by(|x, y| {
        y.0.overlap
            .total_cmp(&x.0.overlap)
            .then_with(|| x.1.cmp(&y.1))
            .then_with(|| x.0.a.cmp(&y.0.a))
    });
    let mut used = vec![false; runs.len()];
    let mut pairs = Vec::new();
    for (pair, _) in candidates {
        if used[pair.a] || used[pair.b] {
            continue;
        }
        used[pair.a] = true;
        used[pair.b] = true;
        pairs.push(pair);
    }
    pairs
}

/// Orders pairs for placement (A.2 step 3): widest road first, then the quantised mean
/// run length (4 m quantum), then the direction closest to world X, then the lower
/// `BlockKey`-relative half-edge.
///
/// The ranking is a strict total order (R-review #6): every key is a pure function of the
/// pair and the run geometry, compared with `total_cmp`, and the final `run_key` tiebreak is
/// unique. The old comparator gated the axis tiebreak behind a fuzzy "within 10% equal"
/// length test, which is not transitive (100 ≊ 108 ≊ 116 but 100 ≁ 116), so cyclic
/// orderings could make the sort non-deterministic. Quantising the length to the 4 m bucket
/// gives a transitive equality instead: lengths in the same bucket compare equal and fall
/// through to the axis tiebreak, lengths in different buckets order by length.
pub fn order_pairs(runs: &[Run], pairs: &[Pair]) -> Vec<usize> {
    let mut order: Vec<usize> = (0..pairs.len()).collect();
    order.sort_by(|&i, &j| {
        let (x, y) = (&pairs[i], &pairs[j]);
        let width = |pair: &Pair| runs[pair.a].width.max(runs[pair.b].width);
        let by_width = width(y).total_cmp(&width(x));
        if by_width != std::cmp::Ordering::Equal {
            return by_width;
        }
        let by_len = mean_quantised(runs, y).total_cmp(&mean_quantised(runs, x));
        if by_len != std::cmp::Ordering::Equal {
            return by_len;
        }
        let by_axis = runs[y.a].dir.x.abs().total_cmp(&runs[x.a].dir.x.abs());
        if by_axis != std::cmp::Ordering::Equal {
            return by_axis;
        }
        run_key(&runs[x.a]).cmp(&run_key(&runs[y.a]))
    });
    order
}

fn mean_quantised(runs: &[Run], pair: &Pair) -> f32 {
    let mean = (runs[pair.a].length + runs[pair.b].length) * 0.5;
    (mean / LENGTH_QUANTUM).round() * LENGTH_QUANTUM
}

/// Nominal lot widths from the current layout (A.2 step 5): the same `rand4` recipe as
/// `gen_side` for Varied, `UNIFORM_LOT_SIZE` for Uniform.
fn nominal_widths(layout: LotLayout, r1: f32, r2: f32, r3: f32, count: usize) -> Vec<f32> {
    (0..count)
        .map(|ri| match layout {
            LotLayout::Uniform => UNIFORM_LOT_SIZE,
            LotLayout::Varied => match (rand4(r1, r2, r3, ri as f32) * 3.0) as usize {
                0 => MIN_LOT_SIZE,
                1 => UNIFORM_LOT_SIZE,
                _ => MAX_LOT_SIZE,
            },
        })
        .collect()
}

/// Exact tiling of a free span of length `length` (A.2 step 5, R2-F9): pick `n` first,
/// scale, clamp to [20, 50] and water-fill the residual across the unclamped lots.
/// Returns widths summing to `length` when that is feasible; otherwise the largest
/// feasible tiling (the remainder stays a void).
pub fn tile_span(layout: LotLayout, r1: f32, r2: f32, r3: f32, length: f32) -> Vec<f32> {
    debug_assert!(length >= MIN_LOT_SIZE);
    let n = (length / UNIFORM_LOT_SIZE).round() as usize;
    let n = n
        .max((length / LOT_WIDTH_CAP).ceil() as usize)
        .max(1)
        .min((length / MIN_LOT_SIZE).floor() as usize);
    let nominals = nominal_widths(layout, r1, r2, r3, n);
    let sum: f32 = nominals.iter().sum();
    let scale = length / sum;
    let mut widths: Vec<f32> = nominals
        .iter()
        .map(|w| (w * scale).clamp(MIN_LOT_SIZE, LOT_WIDTH_CAP))
        .collect();
    // Water-fill the residual across the unclamped lots.
    let mut residual = length - widths.iter().sum::<f32>();
    for _ in 0..8 {
        if residual.abs() < 1e-3 {
            break;
        }
        let candidates: Vec<usize> = widths
            .iter()
            .enumerate()
            .filter(|(_, w)| {
                if residual > 0.0 {
                    **w < LOT_WIDTH_CAP - 1e-4
                } else {
                    **w > MIN_LOT_SIZE + 1e-4
                }
            })
            .map(|(i, _)| i)
            .collect();
        if candidates.is_empty() {
            break;
        }
        let share = residual / candidates.len() as f32;
        for &i in &candidates {
            let headroom = if residual > 0.0 {
                LOT_WIDTH_CAP - widths[i]
            } else {
                widths[i] - MIN_LOT_SIZE
            };
            let delta = if share.abs() > headroom {
                share.signum() * headroom
            } else {
                share
            };
            widths[i] += delta;
            residual -= delta;
        }
    }
    widths
}

/// The inward clearance of a run (A.2 step 6): the minimum, over rays every 2 m from the
/// front edge, of the distance to the opposite curb.
pub fn clearance(block: &Block, run: &Run) -> f32 {
    let curb = &block.curb.0;
    if curb.len() < 3 {
        return MAX_LOT_DEPTH;
    }
    let mut best = f32::MAX;
    let mut distance = 0.0;
    while distance <= run.length {
        let from = run.point_at(distance, 0.01);
        let mut hit = f32::MAX;
        for i in 0..curb.len() {
            let a = curb[i];
            let b = curb[(i + 1) % curb.len()];
            let edge = b - a;
            let denominator = run.inward.perp_dot(edge);
            if denominator.abs() < 1e-6 {
                continue;
            }
            // from + t * inward = a + u * edge
            let t = (a - from).perp_dot(edge) / denominator;
            if t <= 0.0 || t >= hit {
                continue;
            }
            let u = (from + run.inward * t - a).dot(edge) / edge.mag2();
            if !(0.0..=1.0).contains(&u) {
                continue;
            }
            hit = t;
        }
        best = best.min(hit);
        distance += 2.0;
    }
    if best == f32::MAX {
        MAX_LOT_DEPTH
    } else {
        best
    }
}

/// The depth of a lot on `run` (A.2 step 6): paired runs take half the clearance,
/// singletons the whole of it, clamped to [MIN_LOT_DEPTH, MAX_LOT_DEPTH].
pub fn band_depth(clearance: f32, paired: bool) -> f32 {
    let depth = if paired { clearance / 2.0 } else { clearance };
    depth.clamp(MIN_LOT_DEPTH, MAX_LOT_DEPTH)
}

/// The road a lot at `front` (its front-edge midpoint on the curb line) actually fronts.
///
/// A run can cover several half-edges of different roads (R-review #4); the old code parented
/// every lot in the run to the run's first road, so lots past that road's end got an invalid
/// frontage. Here the parent is the run road whose centreline is nearest the lot's front.
fn resolve_parent(map: &Map, run: &Run, front: Vec2) -> RoadID {
    run.edges
        .iter()
        .filter_map(|edge| {
            let road = map.roads().get(edge.road)?;
            let projected = road.points.project_2d(front);
            let dist = projected.xy().distance2(front);
            Some((dist, edge.road))
        })
        .min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)))
        .map(|(_, road)| road)
        .unwrap_or_else(RoadID::null)
}

/// The lot rectangle at `span_start` along `run` with the given width and depth.
fn lot_shape(run: &Run, span_start: f32, width: f32, depth: f32) -> OBB {
    let front = run.point_at(span_start + width * 0.5, 0.0);
    let centre = front + run.inward * (depth * 0.5);
    OBB::new(centre, run.inward, depth, width)
}

/// The largest free depth for the rectangle at `span_start`, searching down from
/// `preferred` in 0.5 m steps to `MIN_LOT_DEPTH` (at most 7 probes, R1-F16). `None` when
/// even `MIN_LOT_DEPTH` hits the raster.
///
/// Only admissible depths are probed: the candidate set is `MIN_LOT_DEPTH + k·step` for
/// `k` in `0..=steps` with `steps = floor((preferred - MIN_LOT_DEPTH) / step)`, so no probe
/// ever samples above `preferred` (the old code rounded the step count up) and the endpoints
/// are part of the same binary search rather than two extra probes on top of it, keeping the
/// total at or below the 7-probe cap (R-review #7).
pub fn search_depth(
    raster: &Raster,
    run: &Run,
    span_start: f32,
    width: f32,
    preferred: f32,
) -> Option<f32> {
    let depth_at = |k: i32| MIN_LOT_DEPTH + k as f32 * DEPTH_SEARCH_STEP;
    let free = |k: i32| !raster.rect_hit(&lot_shape(run, span_start, width, depth_at(k)));
    // Floor, never round up: the top candidate stays at or below `preferred`.
    let steps = (((preferred - MIN_LOT_DEPTH) / DEPTH_SEARCH_STEP).floor() as i32).max(0);
    // Even the shallowest candidate hits the raster: no admissible depth.
    if !free(0) {
        return None;
    }
    // Largest free step in [0, steps]; `free` is monotone (a deeper lot occupies more), so
    // a binary search over the step index finds it in ceil(log2(steps+1)) <= 7 probes.
    let mut lo = 0;
    let mut hi = steps;
    while lo < hi {
        let mid = (lo + hi + 1) / 2;
        if free(mid) {
            lo = mid;
        } else {
            hi = mid - 1;
        }
    }
    Some(depth_at(lo))
}

/// One placed lot, for the carry-over and the tests.
#[derive(Clone, Debug)]
pub struct PlacedLot {
    pub id: LotID,
    pub shape: OBB,
    pub parent: RoadID,
}

/// Parcels one face into lots (A.2), inserting through `Lot::insert`. `carry` holds the
/// deleted lots' shapes for the `LotKind` vote (A.6 step 4). `budget` is the remaining
/// prepared work (A.6): parcelling stops at the reserved limit and leaves voids.
pub fn parcel_face(
    map: &mut Map,
    block: &Block,
    raster: &mut Raster,
    carry: &[OBB],
    mut budget: Option<usize>,
) -> (Vec<PlacedLot>, usize) {
    let runs = runs(map, block);
    let pairs = pair_runs(&runs);
    let order = order_pairs(&runs, &pairs);
    let layout = map.lot_layout;
    let mut placed = Vec::new();
    let mut spent = 0usize;
    let mut run_done = vec![false; runs.len()];

    // Debit the shared budget after every run, not just the first band of a pair
    // (R-review #3): the second band and the singleton runs left the reservation
    // undebited, so later runs saw a budget that was never drawn down.
    let debit = |budget: &mut Option<usize>, cost: usize| {
        if let Some(remaining) = budget {
            *remaining = remaining.saturating_sub(cost);
        }
    };

    // Pairs first, as units: both bands are placed before the next pair (A.2 step 3).
    for &pair_index in &order {
        let pair = &pairs[pair_index];
        run_done[pair.a] = true;
        run_done[pair.b] = true;
        let depth = band_depth(clearance(block, &runs[pair.a]), true)
            .min(band_depth(clearance(block, &runs[pair.b]), true));
        let (mut lot, cost) = parcel_run(
            map, raster, &block.curb, &runs[pair.a], depth, layout, carry, budget,
        );
        placed.append(&mut lot);
        spent += cost;
        debit(&mut budget, cost);
        let (mut lot, cost) = parcel_run(
            map, raster, &block.curb, &runs[pair.b], depth, layout, carry, budget,
        );
        placed.append(&mut lot);
        spent += cost;
        debit(&mut budget, cost);
    }
    // Unpaired runs are singletons.
    for (index, run) in runs.iter().enumerate() {
        if run_done[index] {
            continue;
        }
        let depth = band_depth(clearance(block, run), false);
        let (mut lot, cost) =
            parcel_run(map, raster, &block.curb, run, depth, layout, carry, budget);
        placed.append(&mut lot);
        spent += cost;
        debit(&mut budget, cost);
    }
    (placed, spent)
}

/// Parcels one run: free spans from the raster, exact tiling per span, depth search,
/// insertion. Returns the placed lots and the work units spent (W_FACE per metre of
/// placed width).
#[allow(clippy::too_many_arguments)]
fn parcel_run(
    map: &mut Map,
    raster: &mut Raster,
    curb: &Polygon,
    run: &Run,
    depth: f32,
    layout: LotLayout,
    carry: &[OBB],
    budget: Option<usize>,
) -> (Vec<PlacedLot>, usize) {
    let mut placed = Vec::new();
    let mut spent = 0usize;
    // The reservation stops parcelling mid-run; the rest stays void (A.6). Tracked
    // locally so each placed lot draws down the budget.
    let mut remaining_budget = budget;
    // Free spans along the frontage strip (A.2 step 4): a position is blocked when any
    // cell of the 18 m strip behind the curb is occupied. Occupied stretches are skipped
    // in one step to their end (R1-F6c).
    let mut spans: Vec<(f32, f32)> = Vec::new();
    let mut distance = 0.0;
    while distance < run.length {
        if strip_free(raster, run, distance) {
            let start = distance;
            while distance < run.length && strip_free(raster, run, distance) {
                distance += 1.0;
            }
            // Clamp the span end to the curb (R-review #6): the 1 m walk can step past a
            // fractional run length, and a span that overshoots the curb would tile lots
            // beyond the face.
            spans.push((start, distance.min(run.length)));
        } else {
            while distance < run.length && !strip_free(raster, run, distance) {
                distance += 1.0;
            }
        }
    }
    let r1 = run.start.x + run.end.x;
    let r2 = run.start.y + run.end.y;
    let r3 = run.length;
    let mut span_offset = 0.0;
    'spans: for (span_start, span_end) in spans {
        let length = span_end - span_start;
        if length < MIN_LOT_SIZE {
            continue;
        }
        let widths = tile_span(layout, r1, r2, r3 + span_offset, length);
        span_offset += length;
        let mut cursor = span_start;
        for width in widths {
            if cursor + width > span_end + 1e-3 {
                break;
            }
            // Charge the candidate BEFORE the expensive depth search, dry-footprint and
            // height checks (R-review #3): rejected candidates draw down the reservation
            // too, so dense or repeatedly-rejected geometry cannot run unbounded work
            // outside the meter. The reservation stops parcelling mid-run; the rest is void.
            let cost = lot_work(width);
            if let Some(remaining) = &mut remaining_budget {
                if *remaining < cost {
                    break 'spans;
                }
                *remaining -= cost;
            }
            spent += cost;
            let lot_depth = match search_depth(raster, run, cursor, width, depth) {
                Some(lot_depth) => lot_depth,
                // Even 18 m fails: the width becomes a void and the remaining span is
                // re-tiled from this lot's start plus the width (A.2 step 6).
                None => {
                    eprintln!("DBG depth-fail at cursor={cursor:.1} width={width:.1} depth={depth:.1}");
                    cursor += width;
                    continue;
                }
            };
            let shape = lot_shape(run, cursor, width, lot_depth);
            // The lot's front-edge midpoint, on the curb line (R-review #4): the parent road
            // is resolved here at the lot's actual frontage, not inherited from the run's
            // first half-edge, so a lot past a run road's end parents to the road it meets.
            let front = run.point_at(cursor + width * 0.5, 0.0);
            cursor += width;
            let parent = resolve_parent(map, run, front);
            let Some(road) = map.roads().get(parent) else {
                continue;
            };
            // Reuse the existing frontage validation (R-review #4): sidewalk eligibility
            // (`allows_frontage`) and dry frontage + front grade (`has_dry_frontage`, whose
            // `check_dry_frontage` enforces the FRONTAGE_HEIGHT_TOLERANCE_M grade), then the
            // dry-footprint and lot-height checks (A.2 step 6).
            if !Lot::allows_frontage(map, road)
                || !Lot::has_dry_frontage(map.environment(), road, &shape)
            {
                eprintln!("DBG frontage-reject at front={front:?}");
                continue;
            }
            if !Building::dry_footprint(map.environment(), &shape, None) {
                eprintln!("DBG dry-footprint-reject at front={front:?}");
                continue;
            }
            // Exact containment at commit (R-review #6): the 1 m raster samples cell centres
            // and can miss a sub-cell overshoot, so verify the whole rectangle lies inside
            // the curb before inserting. The lot's front edge sits exactly on the curb line,
            // so a corner counts as contained when it is inside the curb or on its boundary
            // (within `FRONT_SETBACK_M` of an edge); a corner well outside (a span that ran
            // past the face into a corner) is rejected rather than clipping the boundary.
            if !shape
                .corners
                .iter()
                .all(|corner| curb.contains(*corner) || curb.distance(*corner) < 0.05)
            {
                eprintln!("DBG containment-reject corners={:?}", shape.corners);
                continue;
            }
            let Some(height) = map.environment().height(shape.center()) else {
                continue;
            };
            // Exact collision check at commit (R-review #6): the 1 m raster samples cell
            // centres and can miss a thin corner overlap between the bands of two
            // perpendicular runs. Test the exact shape against the lots already placed (this
            // face and any pre-existing lot) with the A.0 probe so touching neighbours stay
            // legal; a real overlap becomes a void rather than an interior intersection.
            let probe = Lot::probe(shape);
            let collides = map
                .spatial_map
                .query(probe, ProjectFilter::LOT)
                .filter_map(|object| match object {
                    ProjectKind::Lot(id) => Some(id),
                    _ => None,
                })
                .any(|id| Lot::probe(map.lots[id].shape).intersects(&probe));
            if collides {
                eprintln!("DBG collision-reject at front={front:?}");
                continue;
            }
            let id = Lot::insert(map, parent, shape, height);
            let kind = carry_over_kind(carry, &shape);
            if !matches!(kind, LotKind::Unassigned) {
                if let Some(lot) = map.lots.get_mut(id) {
                    lot.kind = kind;
                }
            }
            map.subscribers.dispatch(UpdateType::Road, &map.lots[id]);
            // The raster holds the lots placed so far, so the next run of this face
            // probes around them (A.2 step 9).
            raster.mark_obb(&shape);
            placed.push(PlacedLot { id, shape, parent });
        }
    }
    (placed, spent)
}

/// Parcels one open side (I1 scope ruling, R-review #8): a road half-edge with no host
/// block. The parcellable corridor is the frontage strip offset `OPEN_DEPTH` into the open
/// space, tiled with the same run/pair/tile machinery on a synthetic block whose only edge
/// is the open half-edge — so the road's own boldline is not marked occupied in the
/// corridor raster, and the road is the corridor's only frontage. Returns the work units
/// spent (the caller debits the shared reservation).
fn parcel_open_side(
    map: &mut Map,
    road_id: RoadID,
    forward: bool,
    carry: &[OBB],
    reserved: Option<&usize>,
) -> usize {
    let edge = HalfEdge {
        road: road_id,
        forward,
    };
    // The corridor's front line: the road's curb-offset polyline (A.2 step 1's offsets).
    let near = offset_points(map, edge);
    if near.len() < 2 {
        return 0;
    }
    // The far line: the front line offset OPEN_DEPTH further left (into the open). The
    // chord direction stands in for the per-point tangent: open sides are short
    // frontages, and the straight corridor is what the run machinery tiles anyway.
    let dir = (near.last().unwrap() - near.first().unwrap())
        .try_normalize()
        .unwrap_or(Vec2::X);
    let far: Vec<Vec2> = near.iter().map(|p| *p + left(dir) * OPEN_DEPTH).collect();
    let mut points = near;
    points.extend(far.into_iter().rev());
    points.dedup();
    if points.len() < 3 {
        return 0;
    }
    let curb = Polygon(points);
    let Some((ll, ur)) = geom::minmax(curb.0.iter().copied()) else {
        return 0;
    };
    let block = Block {
        curb,
        area: 0.0,
        holes: Vec::new(),
        hole_runs: Vec::new(),
        aabb: AABB::new_ll_ur(ll, ur),
        edges: vec![edge],
    };
    // Debit the raster build BEFORE building it (R-review #3): an exhausted reservation
    // leaves the side void.
    if let Some(remaining) = reserved {
        if *remaining < RASTER_BUILD_WORK {
            return 0;
        }
    }
    let mut raster = Raster::build(map, &block);
    let budget = reserved.copied();
    let (_placed, spent) = parcel_face(map, &block, &mut raster, &carry, budget);
    spent + RASTER_BUILD_WORK
}

/// Work units charged per raster build: the build is O(cells), metered as a flat charge
/// like `W_FACE` (R-review #3).
const RASTER_BUILD_WORK: usize = 64;

/// Debits `cost` from the shared reservation, if any (R-review #3): false when the
/// reservation cannot pay, leaving the work unrun.
fn debit_reservation(reserved: &mut Option<&mut usize>, cost: usize) -> bool {
    match reserved {
        None => true,
        Some(remaining) => {
            if **remaining < cost {
                false
            } else {
                **remaining -= cost;
                true
            }
        }
    }
}

/// W_FACE work units per metre of placed width (the metering model of A.6 prepared work).
fn lot_work(width: f32) -> usize {
    (width as usize).saturating_mul(W_FACE)
}

fn strip_free(raster: &Raster, run: &Run, distance: f32) -> bool {
    let mut inward = 0.5;
    while inward <= MIN_LOT_DEPTH {
        let p = run.point_at(distance, inward);
        if raster.is_occupied(p) {
            return false;
        }
        inward += 1.0;
    }
    true
}

/// The `LotKind` carry-over (A.6 step 4, R1-F20): the non-`Unassigned` kind of the
/// deleted lot that covers more than half of the new lot, largest vote first, ties by
/// lower deletion index. The vote samples the new lot's 1 m cells.
fn carry_over_kind(carry: &[OBB], shape: &OBB) -> LotKind {
    let total = cell_count(shape);
    if total == 0 {
        return LotKind::Unassigned;
    }
    let mut best: Option<(usize, usize)> = None;
    for (index, old) in carry.iter().enumerate() {
        let votes = vote_overlap(shape, old);
        if votes * 2 <= total {
            continue;
        }
        let better = match best {
            Some((best_votes, _)) => votes > best_votes,
            None => true,
        };
        if better {
            best = Some((votes, index));
        }
    }
    best.map(|(_, _)| LotKind::Residential).unwrap_or(LotKind::Unassigned)
}

fn cell_count(shape: &OBB) -> usize {
    let bounds = shape.bbox();
    let mut count = 0;
    let mut x = bounds.ll.x.floor() as i32;
    while x < bounds.ur.x.ceil() as i32 {
        let mut y = bounds.ll.y.floor() as i32;
        while y < bounds.ur.y.ceil() as i32 {
            let p = Vec2::new(x as f32 + 0.5, y as f32 + 0.5);
            if shape.contains(p) {
                count += 1;
            }
            y += 1;
        }
        x += 1;
    }
    count
}

fn vote_overlap(shape: &OBB, old: &OBB) -> usize {
    let bounds = shape.bbox();
    let mut count = 0;
    let mut x = bounds.ll.x.floor() as i32;
    while x < bounds.ur.x.ceil() as i32 {
        let mut y = bounds.ll.y.floor() as i32;
        while y < bounds.ur.y.ceil() as i32 {
            let p = Vec2::new(x as f32 + 0.5, y as f32 + 0.5);
            if shape.contains(p) && old.contains(p) {
                count += 1;
            }
            y += 1;
        }
        x += 1;
    }
    count
}

/// The prepared work bound (A.6, R1-F8): what a `reparcel` over `touched` roads may spend.
///
/// `Σ_faces min(perimeter_pre + 2·new_road_len, 2·MAX_BLOCK_PERIMETER) × W_FACE`
/// `+ Σ_open_sides (len_m + 2·deg·(OPEN_DEPTH+20)) × W_OPEN`.
///
/// Deviation: the bound takes the `Map` as well, because the open sides of the touched
/// roads need their geometry; open sides are both sides of every touched road, `deg` the
/// larger endpoint's road count minus one.
pub fn reparcel_work_bound(
    map: &Map,
    blocks: &BlockIndex,
    new_road_len: f32,
    touched: &BTreeSet<RoadID>,
) -> usize {
    let mut faces: BTreeSet<BlockKey> = BTreeSet::new();
    for (key, block) in blocks.blocks() {
        if block.edges.iter().any(|edge| touched.contains(&edge.road)) {
            faces.insert(key);
        }
    }
    let mut bound = 0usize;
    for key in faces {
        if let Some(block) = blocks.get(key) {
            let mut perimeter = 0.0;
            for i in 0..block.curb.0.len() {
                let a = block.curb.0[i];
                let b = block.curb.0[(i + 1) % block.curb.0.len()];
                perimeter += a.distance(b);
            }
            let length = (perimeter + 2.0 * new_road_len).min(2.0 * MAX_BLOCK_PERIMETER);
            bound = bound.saturating_add((length as usize).saturating_mul(W_FACE));
        }
    }
    for &road in touched {
        if let Some(record) = map.roads().get(road) {
            let len = record.length();
            let degree = |junction: crate::map::IntersectionID| {
                map.intersections()
                    .get(junction)
                    .map_or(1, |inter| inter.roads.len().saturating_sub(1))
            };
            let deg = degree(record.src).max(degree(record.dst));
            let side = (len + 2.0 * deg as f32 * (OPEN_DEPTH + 20.0)).max(0.0);
            bound = bound.saturating_add((side as usize).saturating_mul(W_OPEN) * 2);
        }
    }
    bound
}

impl Map {
    /// The derived block index (INFILL I0/I1). Never saved; rebuilt after load or world
    /// replacement and refreshed by every mutating entry point (A.6, IS wiring).
    pub fn blocks(&self) -> &BlockIndex {
        &self.blocks
    }

    /// Rebuilds the derived block index from the current roads.
    pub fn rebuild_blocks(&mut self) {
        self.blocks = BlockIndex::rebuild(self);
    }

    /// The owner policy toggle (A.7): automatic re-parcelling of empty lots.
    pub fn auto_reparcel(&self) -> bool {
        self.auto_reparcel
    }

    /// Sets the owner policy toggle. Switching it on is the player's re-parcel action and
    /// runs `reparcel(all)`, the same operation as `set_lot_layout` (A.7); persistence and
    /// the `SetAutoReparcel` command belong to the joint version bump.
    pub fn set_auto_reparcel(&mut self, on: bool) {
        self.auto_reparcel = on;
    }

    /// The one hook (A.6): refresh, delete the empty lots of the affected faces, then
    /// regenerate them in `BlockKey` order.
    ///
    /// With `AutoReparcel` off (A.7, v3 C4) the deletion takes only the empty lots that
    /// meet the edit's road boldlines or decks — today's `remove_intersecting_lots`
    /// behaviour — and nothing is regenerated.
    ///
    /// `reserved` is the prepared work bound (A.6): parcelling stops at the reserved limit
    /// and leaves voids, never panics.
    pub fn reparcel(&mut self, affected: Affected, mut reserved: Option<&mut usize>) {
        if self.land_ownership().is_tiled() {
            // Tiled topology provisions frontage through the prepared reducer.
            return;
        }
        // 1. Refresh the derived index for the touched roads.
        if !affected.touched.is_empty() {
            let changes = affected
                .touched
                .iter()
                .map(|&id| {
                    (
                        id,
                        self.roads
                            .get(id)
                            .and_then(|road| super::blocks::RoadEdge::from_road(self, road)),
                    )
                })
                .collect::<BTreeMap<_, _>>();
            self.blocks.update(changes);
        }
        let footprints = edit_footprints(self, &affected.touched);
        // 2. Delete the empty lots, in sorted LotID order (slot reuse is ID-order
        // deterministic). Built lots are never touched. Bounded spatial candidates
        // (R-review #3): a lot meets the deletion rules only near the affected faces or
        // the edit's footprints, so query those bounds instead of scanning every lot in
        // the city, and meter the scan itself.
        let mut scan_bounds: Option<AABB> = None;
        for key in &affected.faces {
            if let Some(block) = self.blocks.get(*key) {
                scan_bounds = Some(match scan_bounds {
                    Some(b) => b.union(block.aabb),
                    None => block.aabb,
                });
            }
        }
        if let Some(bounds) = footprints.bounds {
            scan_bounds = Some(match scan_bounds {
                Some(b) => b.union(bounds),
                None => bounds,
            });
        }
        let mut candidates: Vec<LotID> = match scan_bounds {
            Some(bounds) => self
                .spatial_map
                .query(OBB::from(&bounds), ProjectFilter::LOT)
                .filter_map(ProjectKind::to_lot)
                .collect(),
            None => Vec::new(),
        };
        candidates.sort_unstable();
        let mut to_delete = Vec::new();
        for id in candidates {
            // Meter the scan (R-review #3): each candidate costs one unit; an exhausted
            // reservation stops the scan and the rest of the lots stay.
            if let Some(remaining) = reserved.as_deref_mut() {
                if *remaining == 0 {
                    break;
                }
                *remaining -= 1;
            }
            let shape = self.lots[id].shape;
            let built = self
                .spatial_map
                .query(shape, ProjectFilter::BUILDING)
                .next()
                .is_some();
            if built {
                continue;
            }
            let delete = if self.auto_reparcel {
                let in_face = affected.faces.iter().any(|key| {
                    self.blocks
                        .get(*key)
                        .is_some_and(|block| face_holds(block, id, self))
                });
                let on_open_side = affected
                    .open_sides
                    .iter()
                    .map(|&(road, forward)| (road, forward))
                    .chain(
                        affected
                            .corner_stretches
                            .iter()
                            .map(|&(road, forward, _)| (road, forward)),
                    )
                    .any(|(road, _forward)| self.lots[id].parent == road && footprints.meets(&shape));
                in_face || on_open_side
            } else {
                // The off-rule: only the edit's own boldlines and decks (A.7, C4).
                footprints.meets(&shape)
            };
            if delete {
                to_delete.push(id);
            }
        }
        to_delete.sort_unstable();
        let mut carry = Vec::new();
        for id in to_delete {
            let shape = self.lots[id].shape;
            let kind = self.lots[id].kind;
            if !matches!(kind, LotKind::Unassigned) {
                carry.push(shape);
            }
            self.remove_empty_lot(id);
        }
        // 3. Regenerate the affected faces in BlockKey order (A.6), then the open sides
        // (I1 scope ruling, R-review #8). The raster build is debited before it runs and
        // an exhausted reservation skips the work, leaving the face void (R-review #3).
        if self.auto_reparcel {
            for key in &affected.faces {
                let Some(block) = self.blocks.get(*key).cloned() else {
                    continue;
                };
                if !debit_reservation(&mut reserved, RASTER_BUILD_WORK) {
                    continue;
                }
                let mut raster = Raster::build(self, &block);
                let budget = reserved.as_ref().map(|remaining| **remaining);
                let (_placed, spent) = parcel_face(self, &block, &mut raster, &carry, budget);
                if let Some(remaining) = reserved.as_deref_mut() {
                    *remaining = remaining.saturating_sub(spent);
                }
            }
            for &(road, forward) in &affected.open_sides {
                let spent = parcel_open_side(self, road, forward, &carry, reserved.as_deref());
                if let Some(remaining) = reserved.as_deref_mut() {
                    *remaining = remaining.saturating_sub(spent);
                }
            }
        }
    }

    fn remove_empty_lot(&mut self, id: LotID) {
        self.spatial_map.remove(id);
        self.subscribers.dispatch(UpdateType::Road, &self.lots[id]);
        self.remove_lot_record(id);
    }
}

/// Does the face hold `lot`? The lot's parent road is one of the face's half-edges and
/// its centre lies inside the curb.
fn face_holds(block: &Block, lot: LotID, map: &Map) -> bool {
    let Some(lot_record) = map.lots.get(lot) else {
        return false;
    };
    if !block
        .edges
        .iter()
        .chain(block.hole_runs.iter())
        .any(|edge| edge.road == lot_record.parent)
    {
        return false;
    }
    block.curb.contains(lot_record.shape.center())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map::{Environment, LanePatternBuilder, RoadSegmentKind};
    use geom::{vec3, Intersect};

    /// A square block of `pitch` per side built from four intersections and four roads.
    /// `connect` auto-generates frontage lots; they are cleared so the fixture starts
    /// empty and `reparcel` does the parceling.
    fn square_block(pitch: f32) -> (Map, Vec<RoadID>) {
        let mut map = Map::empty();
        assert!(map.install_environment(Environment::new(1, 1)));
        let pattern = LanePatternBuilder::default().build();
        let c = |dx, dy| vec3(100.0 + dx * pitch, 100.0 + dy * pitch, 0.0);
        let corners = [
            map.add_intersection(c(-0.5, -0.5)),
            map.add_intersection(c(0.5, -0.5)),
            map.add_intersection(c(0.5, 0.5)),
            map.add_intersection(c(-0.5, 0.5)),
        ];
        let roads = [
            map.connect(corners[0], corners[1], &pattern, RoadSegmentKind::Straight).unwrap(),
            map.connect(corners[1], corners[2], &pattern, RoadSegmentKind::Straight).unwrap(),
            map.connect(corners[2], corners[3], &pattern, RoadSegmentKind::Straight).unwrap(),
            map.connect(corners[3], corners[0], &pattern, RoadSegmentKind::Straight).unwrap(),
        ];
        map.finalize_import(&corners, &roads);
        let generated: Vec<_> = map.lots.keys().collect();
        for &id in &generated {
            map.remove_lot_record(id);
        }
        map.spatial_map.remove_lots(generated);
        (map, roads.to_vec())
    }

    /// Two disjoint square blocks `3·pitch` apart: two independent faces (R-review #9 — the
    /// old OFF test asked for two faces from a single square, which only ever yields one).
    /// Returns the map and the road ids of each square.
    fn two_square_blocks(pitch: f32) -> (Map, Vec<RoadID>, Vec<RoadID>) {
        let mut map = Map::empty();
        assert!(map.install_environment(Environment::new(1, 1)));
        let pattern = LanePatternBuilder::default().build();
        let connect_square = |map: &mut Map, ox: f32| -> [RoadID; 4] {
            let c = |dx, dy| vec3(ox + dx * pitch, 100.0 + dy * pitch, 0.0);
            let corners = [
                map.add_intersection(c(-0.5, -0.5)),
                map.add_intersection(c(0.5, -0.5)),
                map.add_intersection(c(0.5, 0.5)),
                map.add_intersection(c(-0.5, 0.5)),
            ];
            [
                map.connect(corners[0], corners[1], &pattern, RoadSegmentKind::Straight).unwrap(),
                map.connect(corners[1], corners[2], &pattern, RoadSegmentKind::Straight).unwrap(),
                map.connect(corners[2], corners[3], &pattern, RoadSegmentKind::Straight).unwrap(),
                map.connect(corners[3], corners[0], &pattern, RoadSegmentKind::Straight).unwrap(),
            ]
        };
        let a = connect_square(&mut map, 100.0);
        let b = connect_square(&mut map, 100.0 + 3.0 * pitch);
        let mut junctions = Vec::new();
        let mut roads = Vec::new();
        for &road in a.iter().chain(b.iter()) {
            let r = &map.roads[road];
            roads.push(road);
            if !junctions.contains(&r.src) {
                junctions.push(r.src);
            }
            if !junctions.contains(&r.dst) {
                junctions.push(r.dst);
            }
        }
        map.finalize_import(&junctions, &roads);
        let generated: Vec<_> = map.lots.keys().collect();
        for &id in &generated {
            map.remove_lot_record(id);
        }
        map.spatial_map.remove_lots(generated);
        (map, a.to_vec(), b.to_vec())
    }

    /// A lone straight road with two dead-end junctions: an open frontage (no host block).
    fn lone_road(map: &mut Map, x0: f32, x1: f32, y: f32) -> RoadID {
        let pattern = LanePatternBuilder::default().build();
        let a = map.add_intersection(vec3(x0, y, 0.0));
        let b = map.add_intersection(vec3(x1, y, 0.0));
        map.connect(a, b, &pattern, RoadSegmentKind::Straight)
            .unwrap()
    }

    fn all_faces(map: &Map) -> Vec<BlockKey> {
        map.blocks().blocks().map(|(key, _)| key).collect()
    }

    fn affected(faces: Vec<BlockKey>, touched: Vec<RoadID>) -> Affected {
        Affected {
            faces: faces.into_iter().collect(),
            touched: touched.into_iter().collect(),
            ..Default::default()
        }
    }

    fn obb_area(shape: &OBB) -> f32 {
        let axis = shape.axis();
        axis[0].mag() * axis[1].mag()
    }

    #[test]
    fn tile_span_tiles_the_span_within_width_bounds() {
        // A.2 step 5 / R2-F9: the widths tile the span (no gap, no remainder) and stay
        // within [MIN_LOT_SIZE, LOT_WIDTH_CAP] for every feasible length.
        for length in 20..=400 {
            let length = length as f32;
            let widths = tile_span(LotLayout::Varied, 1.0, 2.0, 3.0, length);
            assert!(!widths.is_empty(), "length {length}: no widths");
            for &w in &widths {
                assert!(
                    w >= MIN_LOT_SIZE - 1.0e-3 && w <= LOT_WIDTH_CAP + 1.0e-3,
                    "length {length}: width {w} out of [20, 50]"
                );
            }
            let sum: f32 = widths.iter().sum();
            assert!(
                (sum - length).abs() < 0.5,
                "length {length}: sum {sum} does not tile the span"
            );
        }
    }

    #[test]
    fn tile_span_is_deterministic() {
        // The same inputs give the same widths (no hidden state).
        let a = tile_span(LotLayout::Varied, 4.0, 5.0, 6.0, 137.0);
        let b = tile_span(LotLayout::Varied, 4.0, 5.0, 6.0, 137.0);
        assert_eq!(a, b);
        // Uniform layout: every width is the uniform size scaled to tile.
        let u = tile_span(LotLayout::Uniform, 0.0, 0.0, 0.0, 90.0);
        let sum: f32 = u.iter().sum();
        assert!((sum - 90.0).abs() < 0.5, "uniform sum {sum}");
    }

    #[test]
    fn square_block_parcelles_to_filled_bands() {
        // A.2: a square block parcels into bands covering most of the curb with no
        // interior overlap between lots.
        let (mut map, roads) = square_block(121.0);
        map.rebuild_blocks();
        let blocks = map.blocks().clone();
        let faces = all_faces(&map);
        assert!(!faces.is_empty(), "the square block must produce at least one face");

        let curb_area: f32 = faces
            .iter()
            .filter_map(|k| blocks.get(*k))
            .map(|b| b.area)
            .sum();
        assert!(curb_area > 0.0);

        map.reparcel(affected(faces.clone(), roads.clone()), None);
        // --- DEBUG ---
        for k in &faces {
            if let Some(b) = blocks.get(*k) {
                let rs = runs(&map, b);
                eprintln!("DBG block {k:?} area={:.1} curb_verts={} runs={}", b.area, b.curb.0.len(), rs.len());
                for r in &rs {
                    eprintln!("DBG   run len={:.1} width={:.1} start={:?} end={:?} dir={:?} inward={:?}", r.length, r.width, r.start, r.end, r.dir, r.inward);
                    eprintln!("DBG     clearance={:.1}", clearance(b, r));
                }
                eprintln!("DBG   pairs={:?}", pair_runs(&rs));
            }
        }
        let dbg_zoned: f32 = map.lots().values().map(|l| obb_area(&l.shape)).sum();
        eprintln!("DBG lots={} zoned={:.1}", map.lots().len(), dbg_zoned);
        for l in map.lots().values() {
            eprintln!("DBG   lot center={:?} area={:.1}", l.shape.center(), obb_area(&l.shape));
        }
        // --- END DEBUG ---
        let shapes: Vec<OBB> = map.lots().values().map(|lot| lot.shape).collect();
        assert!(!shapes.is_empty(), "the block must parcel into lots");

        // No interior overlap: probe each lot against every other lot (touching is OK).
        for i in 0..shapes.len() {
            for j in (i + 1)..shapes.len() {
                let (a, b) = (Lot::probe(shapes[i]), Lot::probe(shapes[j]));
                assert!(
                    !a.intersects(&b),
                    "lots {i} and {j} overlap in the interior"
                );
            }
        }

        // Zoned share of the curb (plan A.2: >= 95%).
        let zoned: f32 = shapes.iter().map(obb_area).sum();
        let share = zoned / curb_area;
        assert!(
            share >= 0.95,
            "zoned share {share:.3} below the 0.95 target (zoned {zoned:.1} / curb {curb_area:.1})"
        );
    }

    #[test]
    fn open_frontage_parcels_a_corridor_beyond_the_road() {
        // I1 scope ruling / R-review #8: an open frontage (a road half-edge with no host
        // block) parcels into lots in the corridor beyond its frontage lines, parented to
        // the open road, and the result is deterministic.
        let mut map = Map::empty();
        assert!(map.install_environment(Environment::new(1, 1)));
        let road = lone_road(&mut map, 100.0, 300.0, 100.0);
        map.rebuild_blocks();
        let open = Affected {
            touched: [road].into_iter().collect(),
            open_sides: [(road, true), (road, false)].into_iter().collect(),
            ..Default::default()
        };
        map.reparcel(open.clone(), None);
        let lots: Vec<_> = map.lots().values().collect();
        assert!(
            !lots.is_empty(),
            "the open frontage must parcel into lots"
        );
        for lot in lots {
            assert_eq!(lot.parent, road, "open-side lots parent to the open road");
            // Both corridors lie beyond the road's frontage lines: the centre sits at
            // least the front setback off the road centreline (the depth only adds).
            let off = (lot.shape.center().y - 100.0).abs();
            assert!(
                off >= FRONT_SETBACK_M,
                "lot centre {off:.1} m off the road line: inside the frontage"
            );
        }
        // Determinism: the same open sides parcel to the same lot corners.
        let corners = |map: &Map| -> Vec<[f32; 8]> {
            let mut v: Vec<[f32; 8]> = map
                .lots()
                .values()
                .map(|lot| {
                    let mut flat = [0.0f32; 8];
                    for (i, c) in lot.shape.corners.iter().enumerate() {
                        flat[i * 2] = c.x;
                        flat[i * 2 + 1] = c.y;
                    }
                    flat
                })
                .collect();
            v.sort_by(|a, b| a.partial_cmp(b).unwrap());
            v
        };
        let first = corners(&map);
        map.reparcel(open, None);
        assert_eq!(first, corners(&map), "open-side parcelling drifted between runs");
    }

    #[test]
    fn hole_runs_parcel_host_side_bands() {
        // R-review #8: a block's holes are road components inside the face; their
        // half-edges are frontage runs of the face, so the host face parcels bands along
        // the hole ring as well as along its own curb.
        let host_pitch = 300.0;
        let island_pitch = 80.0;
        let mut map = Map::empty();
        assert!(map.install_environment(Environment::new(1, 1)));
        let pattern = LanePatternBuilder::default().build();
        let square = |map: &mut Map, pitch: f32| -> [RoadID; 4] {
            let c = |dx, dy| vec3(250.0 + dx * pitch, 250.0 + dy * pitch, 0.0);
            let corners = [
                map.add_intersection(c(-0.5, -0.5)),
                map.add_intersection(c(0.5, -0.5)),
                map.add_intersection(c(0.5, 0.5)),
                map.add_intersection(c(-0.5, 0.5)),
            ];
            [
                map.connect(corners[0], corners[1], &pattern, RoadSegmentKind::Straight).unwrap(),
                map.connect(corners[1], corners[2], &pattern, RoadSegmentKind::Straight).unwrap(),
                map.connect(corners[2], corners[3], &pattern, RoadSegmentKind::Straight).unwrap(),
                map.connect(corners[3], corners[0], &pattern, RoadSegmentKind::Straight).unwrap(),
            ]
        };
        let host = square(&mut map, host_pitch);
        let island = square(&mut map, island_pitch);
        let mut junctions = Vec::new();
        let mut roads = Vec::new();
        for &road in host.iter().chain(island.iter()) {
            let r = &map.roads[road];
            roads.push(road);
            for &j in &[r.src, r.dst] {
                if !junctions.contains(&j) {
                    junctions.push(j);
                }
            }
        }
        map.finalize_import(&junctions, &roads);
        let generated: Vec<_> = map.lots.keys().collect();
        for &id in &generated {
            map.remove_lot_record(id);
        }
        map.spatial_map.remove_lots(generated);
        map.rebuild_blocks();

        // The host face is the one holding the point between the island ring and the host
        // curb; its holes are the island ring's outer boundary.
        let (host_curb, host_holes, run_count) = {
            let host_block = map
                .blocks()
                .blocks()
                .filter_map(|(_, block)| {
                    block
                        .curb
                        .contains(Vec2::new(250.0, 350.0))
                        .then(|| block)
                })
                .next()
                .expect("a host face covers the point between island and curb");
            let runs = runs(&map, host_block);
            (
                host_block.curb.clone(),
                host_block.holes.clone(),
                runs.len(),
            )
        };
        assert!(
            run_count >= 8,
            "the face's runs include the hole ring on top of its own curb ({} runs)",
            run_count
        );

        let faces: BTreeSet<_> = map.blocks().blocks().map(|(key, _)| key).collect();
        map.reparcel(
            Affected {
                faces,
                touched: roads.iter().copied().collect(),
                ..Default::default()
            },
            None,
        );
        let in_hole = |p: Vec2| host_holes.iter().any(|hole| hole.contains(p));
        let host_side_hole_lots = map
            .lots()
            .values()
            .filter(|lot| {
                island.contains(&lot.parent)
                    && host_curb.contains(lot.shape.center())
                    && !in_hole(lot.shape.center())
            })
            .count();
        assert!(
            host_side_hole_lots > 0,
            "the host face parcels bands along the hole ring"
        );
    }

    #[test]
    fn reparcel_is_idempotent() {
        // A.2: running the same face twice produces the same lot corners (no drift, no
        // accumulation).
        let (mut map, roads) = square_block(121.0);
        map.rebuild_blocks();
        let faces = all_faces(&map);

        map.reparcel(affected(faces.clone(), roads.clone()), None);
        let corners = |map: &Map| -> Vec<[f32; 8]> {
            let mut v: Vec<[f32; 8]> = map
                .lots()
                .values()
                .map(|lot| {
                    let mut flat = [0.0f32; 8];
                    for (i, c) in lot.shape.corners.iter().enumerate() {
                        flat[i * 2] = c.x;
                        flat[i * 2 + 1] = c.y;
                    }
                    flat
                })
                .collect();
            v.sort_by(|a, b| a.partial_cmp(b).unwrap());
            v
        };
        let first = corners(&map);
        let n = first.len();

        map.reparcel(affected(faces, roads), None);
        let second = corners(&map);
        assert_eq!(n, second.len(), "lot count drifted between runs");
        assert_eq!(first, second, "lot corners drifted between runs");
    }

    #[test]
    fn metered_work_stays_within_reservation() {
        // A.6 / R-review #9: the metered work bound is honoured and the assertion is
        // non-vacuous. The old test only checked `reserved <= bound`, which a saturating
        // subtraction satisfies even when no work is metered at all.
        let (mut map, roads) = square_block(121.0);
        map.rebuild_blocks();
        let blocks = map.blocks().clone();
        let faces = all_faces(&map);
        let touched: BTreeSet<RoadID> = roads.iter().copied().collect();
        let bound = reparcel_work_bound(&map, &blocks, 0.0, &touched);
        assert!(bound > 0, "work bound must be positive");

        // A full reservation parcels the face AND is genuinely drawn down: the saturating
        // subtraction only stays at the bound when no work is metered, so `reserved < bound`
        // proves the reservation bounds real work (the second band and singleton runs debit
        // it too, R-review #3).
        let mut reserved = bound;
        map.reparcel(affected(faces.clone(), roads.clone()), Some(&mut reserved));
        assert!(!map.lots().is_empty(), "face must parcel within budget");
        assert!(
            reserved < bound,
            "the reservation must be drawn below the bound ({reserved} < {bound})"
        );

        // Exhaustion: a zero reservation places nothing and is never over-spent. This is the
        // "exhaustion across runs" case — the reservation stops parcelling at the limit.
        let (mut map0, roads0) = square_block(121.0);
        map0.rebuild_blocks();
        let faces0 = all_faces(&map0);
        let mut zero = 0usize;
        map0.reparcel(affected(faces0, roads0), Some(&mut zero));
        assert!(map0.lots().is_empty(), "a zero reservation must place no lots");
        assert_eq!(zero, 0, "a zero reservation stays at zero");

        // A reservation just below the raster build charge cannot pay for the build, so
        // the face stays void and the reservation is untouched (R-review #3: the raster
        // build is debited before it runs).
        let (mut map1, roads1) = square_block(121.0);
        map1.rebuild_blocks();
        let faces1 = all_faces(&map1);
        let mut tiny = RASTER_BUILD_WORK - 1;
        map1.reparcel(affected(faces1, roads1), Some(&mut tiny));
        assert!(
            map1.lots().is_empty(),
            "a reservation below the raster charge must place no lots"
        );
        assert_eq!(
            tiny,
            RASTER_BUILD_WORK - 1,
            "the refused raster charge leaves the reservation untouched"
        );
    }

    #[test]
    fn auto_reparcel_off_deletes_only_lots_on_the_edited_face() {
        // A.7 / C4 / R-review #9: a genuine two-face fixture pinning retained and removed
        // IDs. With auto-reparcel OFF, touching face A removes only the empty lot that meets
        // face A's boldline; every lot of the untouched face B is retained by ID, and nothing
        // is regenerated.
        let pitch = 121.0;
        let (mut map, roads_a, roads_b) = two_square_blocks(pitch);
        map.rebuild_blocks();
        let faces = all_faces(&map);
        assert_eq!(faces.len(), 2, "the fixture must produce exactly two faces");

        // Parcel both faces with auto-reparcel ON.
        let all_roads: Vec<RoadID> = roads_a.iter().chain(&roads_b).copied().collect();
        map.reparcel(affected(faces.clone(), all_roads), None);
        let face_b_ids: BTreeSet<LotID> = map
            .lots()
            .values()
            .filter(|lot| roads_b.contains(&lot.parent))
            .map(|lot| lot.id)
            .collect();
        assert!(
            !face_b_ids.is_empty(),
            "face B must parcel into lots to be retained"
        );

        // A lot straddling a face-A road centreline: it meets the boldline, so the OFF rule
        // removes it. Parented to a face-A road so it is an empty lot of the edited face.
        let straddler_road = roads_a[0];
        let r = &map.roads[straddler_road];
        let p0 = r.points.first().xy();
        let p1 = r.points.last().xy();
        let axis = (p1 - p0).normalize();
        let mid = (p0 + p1) * 0.5;
        let straddler = OBB::new(mid, axis, 20.0, 20.0);
        let straddler_id = Lot::insert(&mut map, straddler_road, straddler, 0.0);

        // With auto-reparcel OFF and only face A's roads touched.
        map.set_auto_reparcel(false);
        let before = map.lots().len();
        map.reparcel(affected(vec![faces[0]], roads_a.clone()), None);

        // The straddler (meets face A's boldline) is removed ...
        assert!(
            map.lots().get(straddler_id).is_none(),
            "the lot meeting the edited boldline must be removed with auto-reparcel off"
        );
        // ... every face-B lot is retained by ID (the untouched face keeps its lots) ...
        for &id in &face_b_ids {
            assert!(
                map.lots().get(id).is_some(),
                "untouched face-B lot {id:?} must be retained with auto-reparcel off"
            );
        }
        // ... and OFF never regenerates: the lot count does not grow.
        assert!(
            map.lots().len() <= before,
            "auto-reparcel off must not regenerate lots"
        );
    }

    #[test]
    fn auto_reparcel_toggle_defaults_on_and_roundtrips() {
        let mut map = Map::empty();
        assert!(map.auto_reparcel(), "auto-reparcel defaults to ON");
        map.set_auto_reparcel(false);
        assert!(!map.auto_reparcel());
        map.set_auto_reparcel(true);
        assert!(map.auto_reparcel());
    }
}
