//! Voids: the space lots leave over, found on an integer occupancy raster (INFILL I3, plan B.1).
//!
//! Everything here is pure and synthetic-raster friendly: callers hand in a [`Raster`] whose cells
//! are already marked occupied, plus curb runs, existing trees and a zone sampler.
//!
//! Determinism notes:
//! - cells are 1 m, the frame is built from a unit vector (never an angle) and is anchored at the
//!   world origin (a point of the world 1 m lattice), so a cell's world position does not depend on
//!   the AABB the raster happens to cover (an edit that moves the AABB moves no cell);
//! - tie-breaks (pole, curb run, zone majority) use world cells or indices, never scan order of a
//!   particular raster extent;
//! - `VoidKey` is a cache key only. No seed ever reads it.
use crate::map::blocks::BlockKey;
use crate::map::infill::policy::VoidCause;
use crate::map::{BuildingID, ZoneCell};
use geom::{vec2, Polygon, Vec2, OBB};
use prototypes::ZoneKind;

pub const CELL_M: f32 = 1.0;
/// Voids smaller than this are verge (grass only).
pub const MIN_VOID_AREA_M2: u32 = 12;
/// Voids whose inscribed radius is smaller than this are verge (grass only).
pub const MIN_INSCRIBED_RADIUS_M: f32 = 0.75;
/// A free cell whose centre is this close to a curb run touches the curb.
pub const CURB_TOUCH_M: f32 = 1.0;
/// Existing tree disc radius: `TREE_BASE_RADIUS_M + TREE_SIZE_RADIUS_M * size`.
pub const TREE_BASE_RADIUS_M: f32 = 0.5;
pub const TREE_SIZE_RADIUS_M: f32 = 0.25;
/// Chamfer 3-4 weights: one cell step costs `CHAMFER_ORTHO`, one diagonal `CHAMFER_DIAG`.
pub const CHAMFER_ORTHO: u16 = 3;
pub const CHAMFER_DIAG: u16 = 4;
/// Minimum yard area worth a fill (m^2).
pub const MIN_YARD_AREA_M2: u32 = 4;
/// Depth of the front verge strip (`FRONT_SETBACK_M`, lot.rs).
pub const VERGE_STRIP_M: f32 = 1.0;
/// Render-path cap: a block face whose rounded raster extent needs more cells than this is
/// skipped and logged instead of allocated (INFILL-1, H6). Pure void consumers are unaffected.
pub const RASTER_MAX_CELLS: usize = 40_000;

/// Decimetre quantisation of a world coordinate, as `GrowableForm::seeded` does.
#[inline]
pub fn dm(axis: f32) -> i32 {
    (f64::from(axis) * 10.0).round() as i32
}

/// The world 1 m lattice cell containing `p`.
#[inline]
pub fn world_cell(p: Vec2) -> (i32, i32) {
    (p.x.floor() as i32, p.y.floor() as i32)
}

/// Tie-break key of a world cell: a hash, so no end of a plateau is preferred and the winner
/// depends only on the cell's own position.
#[inline]
pub fn cell_hash(c: (i32, i32)) -> u64 {
    let packed = (u64::from(c.0 as u32) << 32) | u64::from(c.1 as u32);
    common::mix64(packed, 0x901e_5eed)
}

/// Orders world cells by `cell_hash`, then by `(y, x)` in the (vanishingly rare) case of a collision.
#[inline]
pub fn cell_order(c: (i32, i32)) -> (u64, i32, i32) {
    (cell_hash(c), c.1, c.0)
}

#[inline]
fn quantised(p: Vec2) -> Vec2 {
    vec2(dm(p.x) as f32 / 10.0, dm(p.y) as f32 / 10.0)
}

/// Cache key only (plan R1-F10): never an input of any seed.
pub type VoidKey = (BlockKey, (i32, i32));

/// An existing tree of the environment. Kept in place by the composer.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ExistingTree {
    pub pos: Vec2,
    pub size: f32,
}

impl ExistingTree {
    pub fn radius(&self) -> f32 {
        TREE_BASE_RADIUS_M + TREE_SIZE_RADIUS_M * self.size
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cell {
    Free,
    Occupied,
    /// Free ground that an existing tree stands on. Part of the void, but props keep clear.
    Tree,
}

impl Cell {
    #[inline]
    pub fn is_void(self) -> bool {
        !matches!(self, Cell::Occupied)
    }
}

/// Raster axes from a unit vector. `ay` is `ax` rotated +90 degrees.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    pub ax: Vec2,
}

impl Frame {
    pub const WORLD: Frame = Frame {
        ax: Vec2::new(1.0, 0.0),
    };

    pub fn new(dir: Vec2) -> Frame {
        Frame {
            ax: dir.try_normalize().unwrap_or(Vec2::new(1.0, 0.0)),
        }
    }

    #[inline]
    pub fn ay(&self) -> Vec2 {
        vec2(-self.ax.y, self.ax.x)
    }

    #[inline]
    pub fn to_world(&self, l: Vec2) -> Vec2 {
        self.ax * l.x + self.ay() * l.y
    }

    #[inline]
    pub fn to_local(&self, w: Vec2) -> Vec2 {
        vec2(w.dot(self.ax), w.dot(self.ay()))
    }
}

/// 1 m occupancy raster. Cell `(i, j)` is frame cell `(i + off.0, j + off.1)`.
#[derive(Clone, Debug, PartialEq)]
pub struct Raster {
    pub frame: Frame,
    pub off: (i32, i32),
    pub w: u32,
    pub h: u32,
    cells: Vec<Cell>,
}

impl Raster {
    pub fn new(frame: Frame, off: (i32, i32), w: u32, h: u32, fill: Cell) -> Raster {
        Raster {
            frame,
            off,
            w,
            h,
            cells: vec![fill; (w * h) as usize],
        }
    }

    /// Raster covering the world AABB `[min, max]` in the frame of `dir`, all cells free.
    pub fn covering(dir: Vec2, min: Vec2, max: Vec2, fill: Cell) -> Raster {
        Self::covering_bounded(dir, min, max, fill, usize::MAX)
            .expect("an unbounded covering always fits")
    }

    /// Like [`Raster::covering`], but returns `None` when the rounded extent would need more
    /// than `max_cells` cells. The dimensions are checked before any allocation, so a huge
    /// face never allocates (INFILL-1, H6).
    pub fn covering_bounded(
        dir: Vec2,
        min: Vec2,
        max: Vec2,
        fill: Cell,
        max_cells: usize,
    ) -> Option<Raster> {
        let frame = Frame::new(dir);
        let corners = [min, vec2(max.x, min.y), max, vec2(min.x, max.y)];
        let (mut lo, mut hi) = (vec2(f32::MAX, f32::MAX), vec2(f32::MIN, f32::MIN));
        for c in corners {
            let l = frame.to_local(quantised(c));
            lo = lo.min(l);
            hi = hi.max(l);
        }
        let (i0, j0) = (lo.x.floor() as i32, lo.y.floor() as i32);
        let (i1, j1) = (hi.x.ceil() as i32, hi.y.ceil() as i32);
        // Widen to i64 before subtracting: an extreme span saturates the i32 casts to
        // i32::MIN/MAX, and the i32 difference would overflow (panic in debug, wrap in release).
        // The i64 difference always fits; the cell-count check below then rejects huge spans.
        let w = ((i1 as i64) - (i0 as i64)).max(1);
        let h = ((j1 as i64) - (j0 as i64)).max(1);
        if (w as usize).checked_mul(h as usize)? > max_cells {
            return None;
        }
        Some(Raster::new(frame, (i0, j0), w as u32, h as u32, fill))
    }

    #[inline]
    fn idx(&self, i: i32, j: i32) -> Option<usize> {
        if i < 0 || j < 0 || i >= self.w as i32 || j >= self.h as i32 {
            None
        } else {
            Some((j as u32 * self.w + i as u32) as usize)
        }
    }

    /// Out-of-range cells read as occupied.
    #[inline]
    pub fn get(&self, i: i32, j: i32) -> Cell {
        self.idx(i, j).map_or(Cell::Occupied, |k| self.cells[k])
    }

    #[inline]
    pub fn set(&mut self, i: i32, j: i32, c: Cell) {
        if let Some(k) = self.idx(i, j) {
            self.cells[k] = c;
        }
    }

    /// World position of the centre of cell `(i, j)`.
    #[inline]
    pub fn center(&self, i: i32, j: i32) -> Vec2 {
        self.frame.to_world(vec2(
            (i + self.off.0) as f32 + 0.5,
            (j + self.off.1) as f32 + 0.5,
        ))
    }

    /// The raster cell containing world point `p` (may be out of range).
    #[inline]
    pub fn cell_at(&self, p: Vec2) -> (i32, i32) {
        let l = self.frame.to_local(p);
        (
            l.x.floor() as i32 - self.off.0,
            l.y.floor() as i32 - self.off.1,
        )
    }

    /// Cell state under a world point (out of range reads occupied).
    pub fn get_at(&self, p: Vec2) -> Cell {
        let (i, j) = self.cell_at(p);
        self.get(i, j)
    }

    pub fn cell_count(&self, c: Cell) -> usize {
        self.cells.iter().filter(|&&x| x == c).count()
    }

    pub fn is_empty(&self) -> bool {
        self.w == 0 || self.h == 0
    }

    /// Mark every free cell whose centre is outside `poly` occupied (the curb polygon).
    pub fn mark_outside(&mut self, poly: &Polygon) {
        for j in 0..self.h as i32 {
            for i in 0..self.w as i32 {
                if self.get(i, j).is_void() && !inside(&poly.0, quantised(self.center(i, j))) {
                    self.set(i, j, Cell::Occupied);
                }
            }
        }
    }

    /// Mark every cell whose centre is inside `poly` occupied (lots, buildings, aprons, decks...).
    pub fn mark_inside(&mut self, poly: &Polygon) {
        let Some((i0, j0, i1, j1)) = self.local_range(&poly.0) else {
            return;
        };
        for j in j0..=j1 {
            for i in i0..=i1 {
                if self.get(i, j).is_void() && inside(&poly.0, quantised(self.center(i, j))) {
                    self.set(i, j, Cell::Occupied);
                }
            }
        }
    }

    /// Mark every cell whose unit square intersects `obb` (lots, buildings, aprons...). The
    /// test is exact (INFILL-1, H2): separateness on the OBB's two axes and the world axes
    /// (separating axis theorem for two rectangles). A cell counts when its square touches the
    /// OBB, so a rotated corner is never hidden and no inflation is applied.
    pub fn mark_obb(&mut self, obb: &OBB) {
        let Some((i0, j0, i1, j1)) = self.local_range(&obb.corners) else {
            return;
        };
        // A cell's corners reach sqrt(2)/2 < 1 beyond its centre, so grow the OBB's own cell
        // range by one cell on each side before the exact test.
        let (i0, j0) = (i0.saturating_sub(1), j0.saturating_sub(1));
        let (i1, j1) = (
            (i1 + 1).min(self.w as i32 - 1),
            (j1 + 1).min(self.h as i32 - 1),
        );
        for j in j0..=j1 {
            for i in i0..=i1 {
                if self.get(i, j).is_void() && square_intersects_obb(self.center(i, j), obb, &self.frame) {
                    self.set(i, j, Cell::Occupied);
                }
            }
        }
    }

    /// Mark every cell whose unit square comes within `radius` of the polyline (road boldlines,
    /// strokes). Exact (INFILL-1, H2 parity for strokes): the square-to-segment distance is the
    /// minimum over the square's four edges, so a cell counts when a corner reaches the stroke
    /// even though its centre is further than `radius` away.
    pub fn mark_stroke(&mut self, line: &[Vec2], radius: f32) {
        for w in line.windows(2) {
            let (a, b) = (w[0], w[1]);
            // Candidate cells: the segment's own LOCAL bounds grown by the radius plus the
            // corner reach of a cell. A rotated frame's world-space AABB corners project to a
            // different local range and can hide the endpoint cells, so the range comes from
            // the endpoints themselves (INFILL-2, 0b); rotation preserves distance, so growing
            // the local bounds by radius + corner reach is exact. Every candidate then gets
            // the exact test below.
            let grow = radius + 0.75;
            let la = self.frame.to_local(a);
            let lb = self.frame.to_local(b);
            let Some((i0, j0, i1, j1)) = self.cell_range(
                vec2(la.x.min(lb.x) - grow, la.y.min(lb.y) - grow),
                vec2(la.x.max(lb.x) + grow, la.y.max(lb.y) + grow),
            ) else {
                continue;
            };
            for j in j0..=j1 {
                for i in i0..=i1 {
                    if !self.get(i, j).is_void() {
                        continue;
                    }
                    let c = self.center(i, j);
                    if point_seg_distance(c, a, b) <= radius + 0.75
                        && square_seg_distance(c, a, b, &self.frame) <= radius + 1e-4
                    {
                        self.set(i, j, Cell::Occupied);
                    }
                }
            }
        }
    }

    /// Clamped inclusive cell range covering the points, if it intersects the raster.
    fn local_range(&self, pts: &[Vec2]) -> Option<(i32, i32, i32, i32)> {
        let (mut lo, mut hi) = (vec2(f32::MAX, f32::MAX), vec2(f32::MIN, f32::MIN));
        for &p in pts {
            let l = self.frame.to_local(p);
            lo = lo.min(l);
            hi = hi.max(l);
        }
        if pts.is_empty() {
            return None;
        }
        self.cell_range(lo, hi)
    }

    /// Clamped inclusive cell range for a local-space box, if it intersects the raster.
    fn cell_range(&self, lo: Vec2, hi: Vec2) -> Option<(i32, i32, i32, i32)> {
        let i0 = (lo.x.floor() as i32 - self.off.0).max(0);
        let j0 = (lo.y.floor() as i32 - self.off.1).max(0);
        let i1 = (hi.x.ceil() as i32 - self.off.0).min(self.w as i32 - 1);
        let j1 = (hi.y.ceil() as i32 - self.off.1).min(self.h as i32 - 1);
        (i0 <= i1 && j0 <= j1).then_some((i0, j0, i1, j1))
    }

    /// Mark free cells under existing trees' discs as `Tree`.
    pub fn mark_trees(&mut self, trees: &[ExistingTree]) {
        for t in trees {
            let r = t.radius();
            for (i, j) in self.disc_cells(t.pos, r) {
                if self.get(i, j) == Cell::Free {
                    self.set(i, j, Cell::Tree);
                }
            }
        }
    }

    /// Raster cells whose centre lies within `r` of `pos`, in scan order.
    pub fn disc_cells(&self, pos: Vec2, r: f32) -> Vec<(i32, i32)> {
        let corners = [
            pos + vec2(-r, -r),
            pos + vec2(r, -r),
            pos + vec2(r, r),
            pos + vec2(-r, r),
        ];
        let mut out = Vec::new();
        if let Some((i0, j0, i1, j1)) = self.local_range(&corners) {
            for j in j0..=j1 {
                for i in i0..=i1 {
                    if self.center(i, j).distance2(pos) <= r * r {
                        out.push((i, j));
                    }
                }
            }
        }
        out
    }
}

/// Which side of a lot a line is and who borders it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Neighbour {
    /// A built lot. Its building draws the shared line only if its id is lower.
    Built(BuildingID),
    /// Empty lot, void or curb. The line is always drawn.
    Open,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LineRole {
    Front,
    Side,
    Rear,
}

/// A parcel boundary line a yard may have to fence.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoundaryLine {
    pub a: Vec2,
    pub b: Vec2,
    pub role: LineRole,
    pub neighbour: Neighbour,
}

impl BoundaryLine {
    /// Shared-line ownership (plan B.2): a line next to anything but a built lot is always drawn;
    /// between two built lots only the lower `BuildingID` draws it, so there is never a double fence.
    pub fn drawn_by(&self, owner: BuildingID) -> bool {
        match self.neighbour {
            Neighbour::Open => true,
            Neighbour::Built(other) => owner < other,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum YardRole {
    Front,
    Back,
}

#[derive(Clone, Debug)]
pub struct YardInfo {
    pub role: YardRole,
    pub zone: ZoneCell,
    pub building: BuildingID,
    /// Unit vector from the lot towards the street.
    pub front_dir: Vec2,
    pub lines: Vec<BoundaryLine>,
    /// Middle of the rear wall and its outward direction (back yards only).
    pub rear_wall: Option<(Vec2, Vec2)>,
    /// Door position (front yards only).
    pub door: Option<Vec2>,
}

#[derive(Clone, Debug)]
pub enum VoidKind {
    Block,
    Yard(YardInfo),
    Verge,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VoidClass {
    /// Grass only.
    Verge,
    Fill,
}

/// Zone vote of the lots around a void: counts per `ZoneKind` ordinal.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ZoneVote {
    pub counts: [u32; 5],
}

impl ZoneVote {
    pub fn total(&self) -> u32 {
        self.counts.iter().sum()
    }

    pub fn count(&self, kind: ZoneKind) -> u32 {
        self.counts[kind.ordinal() as usize]
    }

    /// Share (0..=1) of the votes cast for any of `kinds`. Zero when nobody voted.
    pub fn share(&self, kinds: &[ZoneKind]) -> f32 {
        let total = self.total();
        if total == 0 {
            return 0.0;
        }
        let n: u32 = kinds.iter().map(|&k| self.count(k)).sum();
        n as f32 / total as f32
    }

    /// Most voted kind, ties to the lower ordinal. `None` when nobody voted.
    pub fn majority(&self) -> Option<ZoneKind> {
        let mut best: Option<(u32, ZoneKind)> = None;
        for kind in ZoneKind::ALL {
            let c = self.count(kind);
            if c > 0 && best.map_or(true, |(b, _)| c > b) {
                best = Some((c, kind));
            }
        }
        best.map(|(_, k)| k)
    }

    /// More than half of the neighbours are residential.
    pub fn mostly_residential(&self) -> bool {
        self.share(&[ZoneKind::Residential]) > 0.5
    }

    /// More than half of the neighbours are commercial, mixed use or office.
    pub fn mostly_urban(&self) -> bool {
        self.share(&[ZoneKind::Commercial, ZoneKind::MixedUse, ZoneKind::Office]) > 0.5
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CurbContact {
    /// Index into the curb runs handed to the builder.
    pub run: usize,
    /// Number of void cells touching that run.
    pub cells: u32,
}

/// One void: a connected set of free cells (blocks) or the cells of one yard.
#[derive(Clone, Debug)]
pub struct Void {
    pub key: Option<VoidKey>,
    pub kind: VoidKind,
    /// Cropped raster: `Free`/`Tree` cells belong to this void, `Occupied` to anything else.
    pub raster: Raster,
    /// Chamfer 3-4 distance to the nearest non-void cell, in thirds of a cell (0 outside).
    pub dist: Vec<u16>,
    pub area_m2: u32,
    pub inscribed_m: f32,
    /// Pole of inaccessibility cell (raster coordinates) and its world cell and position.
    pub pole: (i32, i32),
    pub pole_cell: (i32, i32),
    pub pole_pos: Vec2,
    pub curb: Option<CurbContact>,
    /// Void cells (indexed like the raster) that touch a curb run.
    pub curb_cells: Vec<bool>,
    pub curb_runs: Vec<(Vec2, Vec2)>,
    pub votes: ZoneVote,
    pub class: VoidClass,
    pub cause: Option<VoidCause>,
    /// Existing trees whose disc touches the void.
    pub trees: Vec<ExistingTree>,
}

impl Void {
    #[inline]
    pub fn cell(&self, i: i32, j: i32) -> Cell {
        self.raster.get(i, j)
    }

    /// Inscribed radius in metres around the centre of cell `(i, j)` (0 outside the void).
    pub fn radius_at(&self, i: i32, j: i32) -> f32 {
        if i < 0 || j < 0 || i >= self.raster.w as i32 || j >= self.raster.h as i32 {
            return 0.0;
        }
        match self.dist[(j as u32 * self.raster.w + i as u32) as usize] {
            0 => 0.0,
            d => f32::from(d) / f32::from(CHAMFER_ORTHO) - 0.5,
        }
    }

    /// Is the world point over a free (non-tree) void cell?
    pub fn free_at(&self, p: Vec2) -> bool {
        let (i, j) = self.raster.cell_at(p);
        self.raster.get(i, j) == Cell::Free
    }

    /// Radius at the cell under `p`.
    pub fn radius_at_pos(&self, p: Vec2) -> f32 {
        let (i, j) = self.raster.cell_at(p);
        self.radius_at(i, j)
    }

    pub fn touches_curb(&self) -> bool {
        self.curb.is_some()
    }

    /// Side of the largest axis-aligned (in the raster frame) free square, in cells.
    pub fn max_free_square(&self) -> u32 {
        let (w, h) = (self.raster.w as usize, self.raster.h as usize);
        let mut prev = vec![0u32; w + 1];
        let mut best = 0;
        for j in 0..h {
            let mut cur = vec![0u32; w + 1];
            for i in 0..w {
                if self.raster.get(i as i32, j as i32).is_void() {
                    cur[i + 1] = 1 + prev[i].min(prev[i + 1]).min(cur[i]);
                    best = best.max(cur[i + 1]);
                }
            }
            prev = cur;
        }
        best
    }
}

/// Input of [`block_voids`].
pub struct BlockVoidInput<'a> {
    pub block: BlockKey,
    /// Free/occupied raster of the block (curb polygon, lots, roads, decks already marked).
    pub raster: &'a Raster,
    /// World segments of the block's curb runs (index = run id).
    pub curb_runs: &'a [(Vec2, Vec2)],
    pub trees: &'a [ExistingTree],
    pub zone_at: &'a dyn Fn(Vec2) -> Option<ZoneKind>,
}

/// 4-connected components of the void cells in scan order, classified. Scan order is row by row,
/// so the order is a function of the raster only.
pub fn block_voids(input: &BlockVoidInput) -> Vec<Void> {
    let mut r = input.raster.clone();
    r.mark_trees(input.trees);
    let (w, h) = (r.w as i32, r.h as i32);
    // 4-connected labelling in scan order (row by row).
    let mut label = vec![-1i32; (w * h).max(0) as usize];
    let at = |i: i32, j: i32| (j * w + i) as usize;
    let mut comps: Vec<Vec<(i32, i32)>> = Vec::new();
    for j in 0..h {
        for i in 0..w {
            if !r.get(i, j).is_void() || label[at(i, j)] >= 0 {
                continue;
            }
            let id = comps.len() as i32;
            let mut cells = Vec::new();
            let mut stack = vec![(i, j)];
            label[at(i, j)] = id;
            while let Some((ci, cj)) = stack.pop() {
                cells.push((ci, cj));
                for (ni, nj) in [(ci - 1, cj), (ci + 1, cj), (ci, cj - 1), (ci, cj + 1)] {
                    if r.get(ni, nj).is_void() && label[at(ni, nj)] < 0 {
                        label[at(ni, nj)] = id;
                        stack.push((ni, nj));
                    }
                }
            }
            comps.push(cells);
        }
    }
    let mut voids: Vec<Void> = comps
        .iter()
        .map(|cells| {
            let (mut i0, mut j0, mut i1, mut j1) = (i32::MAX, i32::MAX, i32::MIN, i32::MIN);
            for &(i, j) in cells {
                i0 = i0.min(i);
                j0 = j0.min(j);
                i1 = i1.max(i);
                j1 = j1.max(j);
            }
            let mut crop = Raster::new(
                r.frame,
                (r.off.0 + i0, r.off.1 + j0),
                (i1 - i0 + 1) as u32,
                (j1 - j0 + 1) as u32,
                Cell::Occupied,
            );
            for &(i, j) in cells {
                crop.set(i - i0, j - j0, r.get(i, j));
            }
            let mut v = finish_void(crop, VoidKind::Block, input.curb_runs, Some(input.block));
            v.votes = vote(&v, input.zone_at);
            v
        })
        .collect();
    // Existing trees belong to every void whose cells their disc covers.
    for t in input.trees {
        for (i, j) in r.disc_cells(t.pos, t.radius()) {
            let l = label[at(i, j)];
            if l >= 0 && !voids[l as usize].trees.contains(t) {
                voids[l as usize].trees.push(*t);
            }
        }
    }
    voids
}

/// Even-odd point in polygon.
fn inside(poly: &[Vec2], p: Vec2) -> bool {
    let mut c = false;
    let mut j = poly.len().wrapping_sub(1);
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[j]);
        if (a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x {
            c = !c;
        }
        j = i;
    }
    c
}

/// The four corners of the unit cell square centred on `c`.
#[inline]
/// The unit cell square centred on world point `c`, aligned with the raster frame (not the
/// world axes). For [`Frame::WORLD`] this is the world-aligned square; for a rotated/offset
/// frame the square turns with it, so marking honours the configured frame.
fn cell_square(c: Vec2, frame: &Frame) -> [Vec2; 4] {
    let ax = frame.ax * 0.5;
    let ay = frame.ay() * 0.5;
    [c - ax - ay, c + ax - ay, c + ax + ay, c - ax + ay]
}

/// True when world point `p` lies inside the unit cell square centred on `c` (frame-aligned).
fn point_in_cell_square(p: Vec2, c: Vec2, frame: &Frame) -> bool {
    let d = p - c;
    d.dot(frame.ax).abs() <= 0.5 && d.dot(frame.ay()).abs() <= 0.5
}

/// Exact rectangle-rectangle intersection test (separating axis theorem): the cell square and
/// the OBB intersect unless they are separable on one of the four candidate axes. Touching
/// counts as intersecting, matching the conservative rule of the render path. The cell square's
/// axes follow the raster frame, so a rotated frame is honoured.
fn square_intersects_obb(c: Vec2, obb: &OBB, frame: &Frame) -> bool {
    let square = cell_square(c, frame);
    let axes = [obb.axis()[0], obb.axis()[1], frame.ax, frame.ay()];
    axes.iter().all(|&a| {
        let (mut clo, mut chi) = (f32::MAX, f32::MIN);
        for &p in &square {
            let d = p.dot(a);
            clo = clo.min(d);
            chi = chi.max(d);
        }
        let (mut olo, mut ohi) = (f32::MAX, f32::MIN);
        for p in obb.corners {
            let d = p.dot(a);
            olo = olo.min(d);
            ohi = ohi.max(d);
        }
        clo <= ohi && olo <= chi
    })
}

/// Distance from point `p` to segment `a..b`.
fn point_seg_distance(p: Vec2, a: Vec2, b: Vec2) -> f32 {
    let ab = b - a;
    let len2 = ab.mag2();
    if len2 <= f32::EPSILON {
        return (p - a).mag();
    }
    let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
    (p - (a + ab * t)).mag()
}

fn cross_sign(a: Vec2, b: Vec2, c: Vec2) -> f32 {
    (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
}

fn on_segment(a: Vec2, b: Vec2, p: Vec2) -> bool {
    p.x.min(a.x).max(b.x) >= p.x
        && p.x.max(a.x).min(b.x) <= p.x
        && p.y.min(a.y).max(b.y) >= p.y
        && p.y.max(a.y).min(b.y) <= p.y
}

/// True when segments `a..b` and `c..d` share at least one point (crossings included).
fn segments_intersect(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool {
    const EPS: f32 = 1e-6;
    let o1 = cross_sign(a, b, c);
    let o2 = cross_sign(a, b, d);
    let o3 = cross_sign(c, d, a);
    let o4 = cross_sign(c, d, b);
    (o1.abs() > EPS
        && o2.abs() > EPS
        && o1.signum() != o2.signum()
        && o3.abs() > EPS
        && o4.abs() > EPS
        && o3.signum() != o4.signum())
        || (o1.abs() <= EPS && on_segment(a, b, c))
        || (o2.abs() <= EPS && on_segment(a, b, d))
        || (o3.abs() <= EPS && on_segment(c, d, a))
        || (o4.abs() <= EPS && on_segment(c, d, b))
}

/// Distance between segments `a..b` and `c..d`: zero when they cross, otherwise the minimum
/// over the four endpoint-to-opposite-segment distances (exact for disjoint segments).
fn seg_seg_distance(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> f32 {
    if segments_intersect(a, b, c, d) {
        return 0.0;
    }
    point_seg_distance(a, c, d)
        .min(point_seg_distance(b, c, d))
        .min(point_seg_distance(c, a, b))
        .min(point_seg_distance(d, a, b))
}

/// Distance from the unit cell square centred on `c` to segment `a..b`. A segment wholly inside
/// the cell never meets the square's edges, so endpoint containment is checked first: an endpoint
/// inside the square means the stroke reaches the cell interior and the distance is zero.
fn square_seg_distance(c: Vec2, a: Vec2, b: Vec2, frame: &Frame) -> f32 {
    if point_in_cell_square(a, c, frame) || point_in_cell_square(b, c, frame) {
        return 0.0;
    }
    let square = cell_square(c, frame);
    (0..4)
        .map(|k| seg_seg_distance(square[k], square[(k + 1) % 4], a, b))
        .fold(f32::MAX, f32::min)
}

fn seg_distance(p: Vec2, a: Vec2, b: Vec2) -> f32 {
    let ab = b - a;
    let l2 = ab.mag2();
    let t = if l2 <= 1e-9 {
        0.0
    } else {
        ((p - a).dot(ab) / l2).clamp(0.0, 1.0)
    };
    p.distance(a + ab * t)
}

/// Chamfer 3-4 distance of every void cell to the nearest non-void cell, two passes.
fn chamfer(r: &Raster) -> Vec<u16> {
    let (w, h) = (r.w as i32, r.h as i32);
    let mut d = vec![0u16; (w * h) as usize];
    for j in 0..h {
        for i in 0..w {
            if r.get(i, j).is_void() {
                d[(j * w + i) as usize] = u16::MAX / 2;
            }
        }
    }
    let get = |d: &Vec<u16>, i: i32, j: i32| -> u16 {
        if i < 0 || j < 0 || i >= w || j >= h {
            0
        } else {
            d[(j * w + i) as usize]
        }
    };
    for j in 0..h {
        for i in 0..w {
            let k = (j * w + i) as usize;
            if d[k] == 0 {
                continue;
            }
            let m = (get(&d, i - 1, j) + CHAMFER_ORTHO)
                .min(get(&d, i - 1, j - 1) + CHAMFER_DIAG)
                .min(get(&d, i, j - 1) + CHAMFER_ORTHO)
                .min(get(&d, i + 1, j - 1) + CHAMFER_DIAG);
            d[k] = d[k].min(m);
        }
    }
    for j in (0..h).rev() {
        for i in (0..w).rev() {
            let k = (j * w + i) as usize;
            if d[k] == 0 {
                continue;
            }
            let m = (get(&d, i + 1, j) + CHAMFER_ORTHO)
                .min(get(&d, i + 1, j + 1) + CHAMFER_DIAG)
                .min(get(&d, i, j + 1) + CHAMFER_ORTHO)
                .min(get(&d, i - 1, j + 1) + CHAMFER_DIAG);
            d[k] = d[k].min(m);
        }
    }
    d
}

/// Fills in distance, pole, area, curb contact and classification of a cropped void raster.
fn finish_void(
    raster: Raster,
    kind: VoidKind,
    curb_runs: &[(Vec2, Vec2)],
    block: Option<BlockKey>,
) -> Void {
    let dist = chamfer(&raster);
    let (w, h) = (raster.w as i32, raster.h as i32);
    let mut area = 0u32;
    let mut best: Option<(u16, (i32, i32), (i32, i32))> = None;
    for j in 0..h {
        for i in 0..w {
            if !raster.get(i, j).is_void() {
                continue;
            }
            area += 1;
            let d = dist[(j * w + i) as usize];
            let wc = world_cell(raster.center(i, j));
            // Highest distance wins; ties go to the world cell with the smallest hash, so the pole
            // depends neither on the raster extent nor its scan order, and does not sit at the
            // min end of a plateau.
            let better = match best {
                None => true,
                Some((bd, _, bw)) => d > bd || (d == bd && cell_order(wc) < cell_order(bw)),
            };
            if better {
                best = Some((d, (i, j), wc));
            }
        }
    }
    let (pd, pole, pole_cell) = best.unwrap_or((0, (0, 0), (0, 0)));
    let inscribed_m = if pd == 0 {
        0.0
    } else {
        f32::from(pd) / f32::from(CHAMFER_ORTHO) - 0.5
    };
    // Curb contact: free cells within CURB_TOUCH_M of a run. A run whose world AABB lies farther
    // than CURB_TOUCH_M from the raster AABB cannot touch any cell centre (the AABB gap is a lower
    // bound on the distance from a cell centre to the run), so such runs are culled before the
    // per-cell loop; the output is identical to the unculled double loop.
    let mut curb_cells = vec![false; (w * h) as usize];
    let mut per_run = vec![0u32; curb_runs.len()];
    let corners = [
        raster
            .frame
            .to_world(vec2(raster.off.0 as f32, raster.off.1 as f32)),
        raster.frame.to_world(vec2(
            (raster.off.0 + raster.w as i32) as f32,
            raster.off.1 as f32,
        )),
        raster.frame.to_world(vec2(
            raster.off.0 as f32,
            (raster.off.1 + raster.h as i32) as f32,
        )),
        raster.frame.to_world(vec2(
            (raster.off.0 + raster.w as i32) as f32,
            (raster.off.1 + raster.h as i32) as f32,
        )),
    ];
    let rx = corners
        .iter()
        .fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), p| {
            (lo.min(p.x), hi.max(p.x))
        });
    let ry = corners
        .iter()
        .fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), p| {
            (lo.min(p.y), hi.max(p.y))
        });
    let live: Vec<usize> = (0..curb_runs.len())
        .filter(|&n| {
            let (a, b) = curb_runs[n];
            let gap_x = (a.x.min(b.x) - rx.1).max(rx.0 - a.x.max(b.x)).max(0.0);
            let gap_y = (a.y.min(b.y) - ry.1).max(ry.0 - a.y.max(b.y)).max(0.0);
            (gap_x * gap_x + gap_y * gap_y).sqrt() <= CURB_TOUCH_M
        })
        .collect();
    for j in 0..h {
        for i in 0..w {
            if !raster.get(i, j).is_void() {
                continue;
            }
            let c = raster.center(i, j);
            let mut touched = false;
            for &n in &live {
                let (a, b) = curb_runs[n];
                if seg_distance(c, a, b) <= CURB_TOUCH_M {
                    per_run[n] += 1;
                    touched = true;
                }
            }
            curb_cells[(j * w + i) as usize] = touched;
        }
    }
    let mut curb = None;
    for (run, &cells) in per_run.iter().enumerate() {
        if cells > 0 && curb.map_or(true, |c: CurbContact| cells > c.cells) {
            curb = Some(CurbContact { run, cells });
        }
    }
    let (class, cause) = match kind {
        VoidKind::Verge => (VoidClass::Verge, None),
        _ if area < MIN_VOID_AREA_M2 || inscribed_m < MIN_INSCRIBED_RADIUS_M => (
            VoidClass::Verge,
            matches!(kind, VoidKind::Block).then_some(VoidCause::Sliver),
        ),
        VoidKind::Block if curb.is_none() => (VoidClass::Fill, Some(VoidCause::Core)),
        _ => (VoidClass::Fill, None),
    };
    let pole_pos = raster.center(pole.0, pole.1);
    Void {
        key: block.map(|b| (b, pole_cell)),
        kind,
        raster,
        dist,
        area_m2: area,
        inscribed_m,
        pole,
        pole_cell,
        pole_pos,
        curb,
        curb_cells,
        curb_runs: curb_runs.to_vec(),
        votes: ZoneVote::default(),
        class,
        cause,
        trees: Vec::new(),
    }
}

/// Zone vote: one sample 2.5 m outside every boundary side of every void cell.
fn vote(v: &Void, zone_at: &dyn Fn(Vec2) -> Option<ZoneKind>) -> ZoneVote {
    let mut votes = ZoneVote::default();
    let (ax, ay) = (v.raster.frame.ax, v.raster.frame.ay());
    for j in 0..v.raster.h as i32 {
        for i in 0..v.raster.w as i32 {
            if !v.raster.get(i, j).is_void() {
                continue;
            }
            let c = v.raster.center(i, j);
            for (di, dj, dir) in [(-1, 0, -ax), (1, 0, ax), (0, -1, -ay), (0, 1, ay)] {
                if !v.raster.get(i + di, j + dj).is_void() {
                    if let Some(k) = zone_at(c + dir * 2.5) {
                        votes.counts[k.ordinal() as usize] += 1;
                    }
                }
            }
        }
    }
    votes
}

/// One built growable lot, in world space, for yard extraction.
pub struct LotYardInput<'a> {
    pub building: BuildingID,
    pub zone: ZoneCell,
    pub center: Vec2,
    /// Unit vector from the lot towards the street.
    pub front_dir: Vec2,
    pub width: f32,
    pub depth: f32,
    pub footprint: &'a Polygon,
    /// Shell ground, walkway, landing and parking pavement.
    pub pavements: &'a [Polygon],
    pub door: Option<Vec2>,
    /// Neighbour across the `+perp(front_dir)` side line, where `perp` rotates +90 degrees.
    pub neighbour_plus: Neighbour,
    pub neighbour_minus: Neighbour,
    pub neighbour_rear: Neighbour,
    pub trees: &'a [ExistingTree],
}

/// Back and front yard of a lot: parcel minus footprint and pavements, split at the building
/// centre. Empty yards (below `MIN_YARD_AREA_M2`) are dropped.
pub fn lot_yards(input: &LotYardInput) -> Vec<Void> {
    let front = input.front_dir.try_normalize().unwrap_or(vec2(0.0, -1.0));
    // Across-the-lot axis: front rotated +90 degrees. The raster is lot aligned.
    let u = vec2(-front.y, front.x);
    let (hw, hd) = (input.width * 0.5, input.depth * 0.5);
    let corner = |su: f32, sv: f32| input.center + u * (su * hw) + front * (sv * hd);
    let corners = [
        corner(-1.0, -1.0),
        corner(1.0, -1.0),
        corner(1.0, 1.0),
        corner(-1.0, 1.0),
    ];
    let (mut lo, mut hi) = (vec2(f32::MAX, f32::MAX), vec2(f32::MIN, f32::MIN));
    for c in corners {
        lo = lo.min(c);
        hi = hi.max(c);
    }
    let mut base = Raster::covering(u, lo, hi, Cell::Free);
    for j in 0..base.h as i32 {
        for i in 0..base.w as i32 {
            let d = quantised(base.center(i, j)) - input.center;
            if d.dot(u).abs() > hw || d.dot(front).abs() > hd {
                base.set(i, j, Cell::Occupied);
            }
        }
    }
    base.mark_inside(input.footprint);
    for p in input.pavements {
        base.mark_inside(p);
    }
    base.mark_trees(input.trees);
    let fp = &input.footprint.0;
    let centroid = if fp.is_empty() {
        input.center
    } else {
        fp.iter().fold(Vec2::ZERO, |a, &p| a + p) / fp.len() as f32
    };
    let line = |a, b, role, neighbour| BoundaryLine {
        a,
        b,
        role,
        neighbour,
    };
    let lines = vec![
        line(
            corner(-1.0, 1.0),
            corner(1.0, 1.0),
            LineRole::Front,
            Neighbour::Open,
        ),
        line(
            corner(-1.0, -1.0),
            corner(1.0, -1.0),
            LineRole::Rear,
            input.neighbour_rear,
        ),
        line(
            corner(1.0, -1.0),
            corner(1.0, 1.0),
            LineRole::Side,
            input.neighbour_plus,
        ),
        line(
            corner(-1.0, -1.0),
            corner(-1.0, 1.0),
            LineRole::Side,
            input.neighbour_minus,
        ),
    ];
    let back_extent = fp
        .iter()
        .map(|&p| (p - centroid).dot(-front))
        .fold(0.0f32, f32::max);
    let rear_wall = Some((centroid - front * back_extent, -front));
    let mut out = Vec::new();
    for role in [YardRole::Back, YardRole::Front] {
        let mut r = base.clone();
        for j in 0..r.h as i32 {
            for i in 0..r.w as i32 {
                if r.get(i, j).is_void() {
                    let is_front = (r.center(i, j) - centroid).dot(front) > 0.0;
                    if is_front != (role == YardRole::Front) {
                        r.set(i, j, Cell::Occupied);
                    }
                }
            }
        }
        // Crop to the bounding box of the role's cells.
        let cells: Vec<(i32, i32)> = (0..r.h as i32)
            .flat_map(|j| (0..r.w as i32).map(move |i| (i, j)))
            .filter(|&(i, j)| r.get(i, j).is_void())
            .collect();
        if (cells.len() as u32) < MIN_YARD_AREA_M2 {
            continue;
        }
        let i0 = cells.iter().map(|c| c.0).min().unwrap();
        let i1 = cells.iter().map(|c| c.0).max().unwrap();
        let j0 = cells.iter().map(|c| c.1).min().unwrap();
        let j1 = cells.iter().map(|c| c.1).max().unwrap();
        let mut crop = Raster::new(
            r.frame,
            (r.off.0 + i0, r.off.1 + j0),
            (i1 - i0 + 1) as u32,
            (j1 - j0 + 1) as u32,
            Cell::Occupied,
        );
        for &(i, j) in &cells {
            crop.set(i - i0, j - j0, r.get(i, j));
        }
        let info = YardInfo {
            role,
            zone: input.zone,
            building: input.building,
            front_dir: front,
            lines: lines.clone(),
            rear_wall: (role == YardRole::Back).then_some(rear_wall).flatten(),
            door: if role == YardRole::Front {
                input.door
            } else {
                None
            },
        };
        let mut v = finish_void(crop, VoidKind::Yard(info), &[], None);
        v.trees = input
            .trees
            .iter()
            .copied()
            .filter(|t| !v.raster.disc_cells(t.pos, t.radius()).is_empty())
            .collect();
        out.push(v);
    }
    out
}

/// The 1 m strip along a lot's front edge `a -> b`, extending towards `inward`.
pub fn verge_strip(a: Vec2, b: Vec2, inward: Vec2) -> Option<Void> {
    let (u, len) = (b - a).dir_dist()?;
    if len < CELL_M {
        return None;
    }
    let v = (inward - u * inward.dot(u)).try_normalize()?;
    let pts = [a, b, a + v * VERGE_STRIP_M, b + v * VERGE_STRIP_M];
    let (mut lo, mut hi) = (vec2(f32::MAX, f32::MAX), vec2(f32::MIN, f32::MIN));
    for p in pts {
        lo = lo.min(p);
        hi = hi.max(p);
    }
    let mut r = Raster::covering(u, lo, hi, Cell::Free);
    for j in 0..r.h as i32 {
        for i in 0..r.w as i32 {
            let d = quantised(r.center(i, j)) - a;
            let (s, t) = (d.dot(u), d.dot(v));
            if !(0.0..=len).contains(&s) || !(0.0..=VERGE_STRIP_M).contains(&t) {
                r.set(i, j, Cell::Occupied);
            }
        }
    }
    let out = finish_void(r, VoidKind::Verge, &[], None);
    (out.area_m2 > 0).then_some(out)
}

#[cfg(test)]
pub(crate) mod testkit {
    use super::*;
    use crate::map::blocks::HalfEdge;
    use crate::map::RoadID;
    use slotmapd::HopSlotMap;

    pub(crate) fn road_ids(n: usize) -> Vec<RoadID> {
        let mut m: HopSlotMap<RoadID, ()> = HopSlotMap::with_key();
        (0..n).map(|_| m.insert(())).collect()
    }

    pub(crate) fn building_ids(n: usize) -> Vec<BuildingID> {
        let mut m: HopSlotMap<BuildingID, ()> = HopSlotMap::with_key();
        (0..n).map(|_| m.insert(())).collect()
    }

    pub(crate) fn block_key() -> BlockKey {
        BlockKey(HalfEdge {
            road: road_ids(1)[0],
            forward: true,
        })
    }

    /// Builds a world-axis raster from ASCII rows (row 0 first). `#` occupied, `.` free.
    pub(crate) fn ascii(origin: (i32, i32), rows: &[&str]) -> Raster {
        let h = rows.len() as u32;
        let w = rows[0].len() as u32;
        let mut r = Raster::new(Frame::WORLD, origin, w, h, Cell::Occupied);
        for (j, row) in rows.iter().enumerate() {
            for (i, ch) in row.chars().enumerate() {
                if ch == '.' {
                    r.set(i as i32, j as i32, Cell::Free);
                }
            }
        }
        r
    }

    pub(crate) fn rect_raster(origin: (i32, i32), w: u32, h: u32) -> Raster {
        let mut r = Raster::new(Frame::WORLD, origin, w, h, Cell::Occupied);
        for j in 0..h as i32 {
            for i in 0..w as i32 {
                r.set(i, j, Cell::Free);
            }
        }
        r
    }
}

#[cfg(test)]
mod tests {
    use super::testkit::*;
    use super::*;
    use prototypes::Density;

    fn no_zone(_: Vec2) -> Option<ZoneKind> {
        None
    }

    fn voids_of(r: &Raster, runs: &[(Vec2, Vec2)], trees: &[ExistingTree]) -> Vec<Void> {
        block_voids(&BlockVoidInput {
            block: block_key(),
            raster: r,
            curb_runs: runs,
            trees,
            zone_at: &no_zone,
        })
    }

    #[test]
    fn dm_quantises_like_the_shell_seed() {
        assert_eq!(dm(12.34), 123);
        assert_eq!(dm(-0.06), -1);
        assert_eq!(dm(12.34), dm(12.3401));
        assert_eq!(world_cell(vec2(-0.5, 2.9)), (-1, 2));
    }

    #[test]
    fn covering_raster_is_anchored_to_the_world_lattice_and_unit_frame() {
        let r = Raster::covering(
            vec2(3.0, 4.0),
            vec2(10.3, 20.7),
            vec2(40.2, 50.9),
            Cell::Free,
        );
        assert!((r.frame.ax.mag() - 1.0).abs() < 1e-6);
        assert!((r.frame.ax - vec2(0.6, 0.8)).mag() < 1e-6);
        // Every corner of the AABB lies inside the raster.
        for p in [
            vec2(10.3, 20.7),
            vec2(40.2, 20.7),
            vec2(10.3, 50.9),
            vec2(40.2, 50.9),
        ] {
            let (i, j) = r.cell_at(p);
            assert!(
                i >= 0 && j >= 0 && i < r.w as i32 && j < r.h as i32,
                "{p:?} -> {i},{j}"
            );
        }
        // Cell centres do not depend on the covered AABB.
        let big = Raster::covering(
            vec2(3.0, 4.0),
            vec2(-5.0, 0.0),
            vec2(80.0, 90.0),
            Cell::Free,
        );
        let (i, j) = r.cell_at(vec2(25.0, 30.0));
        let (bi, bj) = big.cell_at(vec2(25.0, 30.0));
        assert!((r.center(i, j) - big.center(bi, bj)).mag() < 1e-4);
        // World-axis rasters sit exactly on whole metres.
        let w = Raster::covering(
            vec2(1.0, 0.0),
            vec2(10.3, 20.7),
            vec2(14.0, 25.0),
            Cell::Free,
        );
        assert_eq!(w.center(0, 0).x.fract().abs(), 0.5);
        assert_eq!(w.off, (10, 20));
    }

    #[test]
    fn mark_outside_and_inside_follow_polygon() {
        let mut r = Raster::covering(vec2(1.0, 0.0), vec2(0.0, 0.0), vec2(10.0, 10.0), Cell::Free);
        r.mark_outside(&Polygon::rect(6.0, 4.0));
        assert_eq!(r.cell_count(Cell::Free), 24);
        r.mark_inside(&Polygon::rect(3.0, 4.0));
        assert_eq!(r.cell_count(Cell::Free), 12);
    }

    #[test]
    fn components_are_four_connected_and_labelled_in_scan_order() {
        let r = ascii(
            (100, 200),
            &[
                "...##..", //
                "...##..", //
                "###..##", //
                "#.#....",
            ],
        );
        let v = voids_of(&r, &[], &[]);
        // Scan order of first cells: (0,0), (5,0), (3,2), (1,3).
        let areas: Vec<u32> = v.iter().map(|v| v.area_m2).collect();
        assert_eq!(areas, vec![6, 4, 6, 1]);
        assert!((202..=203).contains(&v[2].pole_cell.1));
        assert_eq!(v[3].pole_cell, (101, 203));
    }

    #[test]
    fn diagonal_neighbours_are_separate_components() {
        let r = ascii((0, 0), &[".#", "#."]);
        let v = voids_of(&r, &[], &[]);
        assert_eq!(v.len(), 2);
        assert!(v.iter().all(|v| v.area_m2 == 1));
        // Scan order: the cell at row 0 comes first.
        assert_eq!(v[0].pole_cell, (0, 0));
        assert_eq!(v[1].pole_cell, (1, 1));
    }

    #[test]
    fn component_area_counts_cells() {
        let r = rect_raster((10, 10), 7, 5);
        let v = voids_of(&r, &[], &[]);
        assert_eq!(v.len(), 1);
        assert_eq!(v[0].area_m2, 35);
    }

    #[test]
    fn chamfer_radius_of_a_square_is_half_its_side() {
        let r = rect_raster((50, 60), 9, 9);
        let v = voids_of(&r, &[], &[]);
        assert_eq!(v.len(), 1);
        assert!(
            (v[0].inscribed_m - 4.5).abs() < 1e-5,
            "{}",
            v[0].inscribed_m
        );
        assert_eq!(v[0].pole_cell, (54, 64));
        assert_eq!(v[0].pole, (4, 4));
        assert!((v[0].pole_pos - vec2(54.5, 64.5)).mag() < 1e-5);
    }

    #[test]
    fn chamfer_radius_of_a_strip_is_half_its_width() {
        let r = rect_raster((0, 0), 30, 3);
        let v = voids_of(&r, &[], &[]);
        assert!((v[0].inscribed_m - 1.5).abs() < 1e-5);
        let r = rect_raster((0, 0), 30, 2);
        let v = voids_of(&r, &[], &[]);
        assert!((v[0].inscribed_m - 0.5).abs() < 1e-5);
    }

    #[test]
    fn pole_ties_break_on_world_cell_not_on_raster_extent() {
        // A plateau of equal distances: the same free shape in two rasters with different offsets
        // (same world cells) gives the same pole.
        let a = rect_raster((20, 30), 24, 8);
        let mut b = Raster::new(Frame::WORLD, (14, 27), 40, 20, Cell::Occupied);
        for j in 0..8 {
            for i in 0..24 {
                b.set(i + 6, j + 3, Cell::Free);
            }
        }
        let va = voids_of(&a, &[], &[]);
        let vb = voids_of(&b, &[], &[]);
        assert_eq!(va[0].pole_cell, vb[0].pole_cell);
        assert_eq!(va[0].inscribed_m, vb[0].inscribed_m);
    }

    #[test]
    fn pole_tie_break_does_not_favour_the_min_end_of_a_plateau() {
        // A 40 x 8 strip has a long plateau of equal distances. Slid along the world lattice, the
        // pole must land on many different offsets (never always the lowest cell).
        let offsets: std::collections::BTreeSet<i32> = (0..40)
            .map(|k| {
                let sx = k * 7;
                let v = voids_of(&rect_raster((sx, 30), 40, 8), &[], &[]);
                v[0].pole_cell.0 - sx
            })
            .collect();
        assert!(offsets.len() >= 8, "{offsets:?}");
        // And not hugging one end either: both halves of the plateau are used.
        assert!(offsets.iter().any(|&o| o < 14) && offsets.iter().any(|&o| o > 25));
    }

    #[test]
    fn pole_survives_a_min_end_edit_that_leaves_it_on_the_plateau() {
        // An edit that leaves the winning cell at maximum distance cannot move the pole.
        let base = rect_raster((100, 200), 48, 24);
        let v0 = voids_of(&base, &[], &[]);
        let mut built = base.clone();
        for j in 0..6 {
            for i in 0..4 {
                built.set(i, j, Cell::Occupied);
            }
        }
        let v1 = voids_of(&built, &[], &[]);
        assert_eq!(v0[0].inscribed_m, v1[0].inscribed_m);
        let still_top = v1[0].radius_at_pos(v0[0].pole_pos) == v0[0].inscribed_m;
        assert!(still_top, "pole {:?} fell off the plateau", v0[0].pole_cell);
        assert_eq!(v0[0].pole_cell, v1[0].pole_cell);
    }

    #[test]
    fn classification_verge_core_and_curb_causes() {
        // 3 x 3 = 9 m2: below the area minimum.
        let tiny = voids_of(&rect_raster((0, 0), 3, 3), &[], &[]);
        assert_eq!(tiny[0].class, VoidClass::Verge);
        assert_eq!(tiny[0].cause, Some(VoidCause::Sliver));
        // 2 m wide strip: area fine, radius 0.5 < 0.75.
        let sliver = voids_of(&rect_raster((0, 0), 30, 2), &[], &[]);
        assert_eq!(sliver[0].class, VoidClass::Verge);
        assert_eq!(sliver[0].cause, Some(VoidCause::Sliver));
        // 4 x 4 = 16 m2 and r = 2: a fill. No curb -> core.
        let core = voids_of(&rect_raster((0, 0), 4, 4), &[], &[]);
        assert_eq!(core[0].class, VoidClass::Fill);
        assert_eq!(core[0].cause, Some(VoidCause::Core));
        assert!(!core[0].touches_curb());
        // Same void next to a curb run -> fill, no void cause.
        let run = [(vec2(0.0, 0.0), vec2(0.0, 4.0))];
        let street = voids_of(&rect_raster((0, 0), 4, 4), &run, &[]);
        assert_eq!(street[0].class, VoidClass::Fill);
        assert_eq!(street[0].cause, None);
        assert!(street[0].touches_curb());
    }

    #[test]
    fn exactly_twelve_cells_and_three_wide_is_not_verge() {
        let v = voids_of(&rect_raster((0, 0), 4, 3), &[], &[]);
        assert_eq!(v[0].area_m2, 12);
        assert!((v[0].inscribed_m - 1.5).abs() < 1e-5);
        assert_eq!(v[0].class, VoidClass::Fill);
    }

    #[test]
    fn curb_contact_picks_the_run_with_most_touching_cells() {
        let r = rect_raster((0, 0), 20, 10);
        let runs = [
            (vec2(0.0, 0.0), vec2(0.0, 3.0)),    // west, 3 cells
            (vec2(0.0, 0.0), vec2(20.0, 0.0)),   // south, 20 cells
            (vec2(0.0, 10.0), vec2(20.0, 10.0)), // north, 20 cells: tie, lower index wins
        ];
        let v = voids_of(&r, &runs, &[]);
        let c = v[0].curb.unwrap();
        assert_eq!(c.run, 1);
        assert_eq!(c.cells, 20);
        assert!(v[0].curb_cells.iter().filter(|&&b| b).count() >= 40);
    }

    #[test]
    fn curb_run_culling_matches_the_unculled_double_loop() {
        // Reference: the original double loop over every run and every void cell.
        let reference = |r: &Raster, runs: &[(Vec2, Vec2)]| -> (Vec<bool>, Option<CurbContact>) {
            let (w, h) = (r.w as i32, r.h as i32);
            let mut cells = vec![false; (w * h) as usize];
            let mut per_run = vec![0u32; runs.len()];
            for j in 0..h {
                for i in 0..w {
                    if !r.get(i, j).is_void() {
                        continue;
                    }
                    let c = r.center(i, j);
                    for (n, &(a, b)) in runs.iter().enumerate() {
                        if seg_distance(c, a, b) <= CURB_TOUCH_M {
                            per_run[n] += 1;
                            cells[(j * w + i) as usize] = true;
                        }
                    }
                }
            }
            // Same selection as finish_void: most touching cells, ties go to the lower index.
            let curb = per_run
                .iter()
                .enumerate()
                .filter(|&(_, &c)| c > 0)
                .reduce(|best, cur| if cur.1 > best.1 { cur } else { best })
                .map(|(run, cells)| CurbContact { run, cells: *cells });
            (cells, curb)
        };
        let check = |r: &Raster, runs: &[(Vec2, Vec2)]| {
            let v = voids_of(r, runs, &[]);
            assert_eq!(v.len(), 1);
            let (cells, curb) = reference(r, runs);
            assert_eq!(v[0].curb_cells, cells);
            assert_eq!(v[0].curb, curb);
        };
        // An existing curb fixture: three runs hugging the raster edges.
        check(
            &rect_raster((0, 0), 20, 10),
            &[
                (vec2(0.0, 0.0), vec2(0.0, 3.0)),
                (vec2(0.0, 0.0), vec2(20.0, 0.0)),
                (vec2(0.0, 10.0), vec2(20.0, 10.0)),
            ],
        );
        // A big core with far, near, exactly-1 m, just-culled and straddling runs.
        let big = rect_raster((0, 0), 300, 300);
        check(
            &big,
            &[
                (vec2(1000.0, 1000.0), vec2(1010.0, 1010.0)), // far: culled, touches nothing
                (vec2(300.5, 0.0), vec2(300.5, 300.0)),       // near: kept, touches the last column
                (vec2(301.0, 0.0), vec2(301.0, 300.0)), // gap exactly CURB_TOUCH_M: kept, touches nothing
                (vec2(301.5, 0.0), vec2(301.5, 300.0)), // just past the cull radius
                (vec2(-50.0, 150.0), vec2(400.0, 150.0)), // straddles the whole core
            ],
        );
        // The culled far run alone: no contact, no curb.
        check(&big, &[(vec2(1000.0, 1000.0), vec2(1010.0, 1010.0))]);
    }

    #[test]
    fn zone_vote_counts_neighbour_samples() {
        let r = rect_raster((0, 0), 10, 10);
        let zone = |p: Vec2| {
            Some(if p.x < 5.0 {
                ZoneKind::Residential
            } else {
                ZoneKind::Commercial
            })
        };
        let v = block_voids(&BlockVoidInput {
            block: block_key(),
            raster: &r,
            curb_runs: &[],
            trees: &[],
            zone_at: &zone,
        });
        let votes = v[0].votes;
        assert!(votes.total() > 0);
        assert!(votes.count(ZoneKind::Residential) > 0 && votes.count(ZoneKind::Commercial) > 0);
        assert_eq!(votes.count(ZoneKind::Industrial), 0);
        let only_r = ZoneVote {
            counts: [3, 1, 0, 0, 0],
        };
        assert!(only_r.mostly_residential() && !only_r.mostly_urban());
        assert_eq!(only_r.majority(), Some(ZoneKind::Residential));
        let urban = ZoneVote {
            counts: [1, 1, 0, 1, 1],
        };
        assert!(urban.mostly_urban() && !urban.mostly_residential());
        assert_eq!(ZoneVote::default().majority(), None);
        assert_eq!(ZoneVote::default().share(&[ZoneKind::Office]), 0.0);
    }

    #[test]
    fn existing_trees_are_marked_and_attached() {
        let r = rect_raster((0, 0), 20, 20);
        let t = ExistingTree {
            pos: vec2(10.0, 10.0),
            size: 2.0,
        };
        assert!((t.radius() - 1.0).abs() < 1e-6);
        let far = ExistingTree {
            pos: vec2(500.0, 500.0),
            size: 1.0,
        };
        let v = voids_of(&r, &[], &[t, far]);
        assert_eq!(v[0].trees, vec![t]);
        let n = v[0].raster.cell_count(Cell::Tree);
        assert!((3..=9).contains(&n), "{n}");
        // Tree cells are still part of the void.
        assert_eq!(v[0].area_m2, 400);
        assert_eq!(v[0].cell(10, 10), Cell::Tree);
        assert!(!v[0].free_at(vec2(10.5, 10.5)));
        assert!(v[0].free_at(vec2(3.5, 3.5)));
    }

    #[test]
    fn void_raster_is_cropped_and_keeps_world_cells() {
        let r = ascii(
            (100, 200),
            &["#########", "####..###", "####..###", "#########"],
        );
        let v = voids_of(&r, &[], &[]);
        assert_eq!(v[0].area_m2, 4);
        assert!(v[0].raster.w <= 4 && v[0].raster.h <= 4);
        assert!((104..=105).contains(&v[0].pole_cell.0));
        assert!(v[0].pole_cell.1 == 201 || v[0].pole_cell.1 == 202);
    }

    #[test]
    fn max_free_square_is_the_largest_axis_square() {
        let v = voids_of(&rect_raster((0, 0), 23, 21), &[], &[]);
        assert_eq!(v[0].max_free_square(), 21);
        let r = ascii(
            (0, 0),
            &["....#....", "....#....", "....#....", "....#...."],
        );
        let v = voids_of(&r, &[], &[]);
        assert_eq!(v[0].max_free_square(), 4);
    }

    fn yard_input<'a>(
        footprint: &'a Polygon,
        pavements: &'a [Polygon],
        bs: &[BuildingID],
    ) -> LotYardInput<'a> {
        LotYardInput {
            building: bs[0],
            zone: ZoneCell {
                kind: ZoneKind::Residential,
                density: Density::Low,
            },
            // Lot 20 wide (x) and 30 deep (y), street to the south (front_dir = -y).
            center: vec2(110.0, 215.0),
            front_dir: vec2(0.0, -1.0),
            width: 20.0,
            depth: 30.0,
            footprint,
            pavements,
            door: Some(vec2(110.0, 205.0)),
            neighbour_plus: Neighbour::Built(bs[1]),
            neighbour_minus: Neighbour::Open,
            neighbour_rear: Neighbour::Built(bs[2]),
            trees: &[],
        }
    }

    #[test]
    fn lot_yards_split_front_and_back_minus_pavements() {
        let bs = building_ids(3);
        // Footprint 12 x 8 centred on the lot centre.
        let fp = Polygon(vec![
            vec2(104.0, 211.0),
            vec2(116.0, 211.0),
            vec2(116.0, 219.0),
            vec2(104.0, 219.0),
        ]);
        // A 2 x 6 walkway in the front yard.
        let walk = Polygon(vec![
            vec2(109.0, 200.0),
            vec2(111.0, 200.0),
            vec2(111.0, 211.0),
            vec2(109.0, 211.0),
        ]);
        let paved = [walk];
        let input = yard_input(&fp, &paved, &bs);
        let yards = lot_yards(&input);
        assert_eq!(yards.len(), 2);
        let area = |role| {
            yards
                .iter()
                .find(|y| matches!(&y.kind, VoidKind::Yard(i) if i.role == role))
                .map(|y| y.area_m2)
                .unwrap()
        };
        let back = area(YardRole::Back);
        let front = area(YardRole::Front);
        // Parcel 600 m2, footprint 96, walkway 22 (11 long): about 480 yard cells in total, with
        // 1 m rasterisation slack. World-axis lot so this is exact on cell centres.
        assert!((470..=490).contains(&(back + front)), "{back}+{front}");
        // Front (street side, y < centre) is the smaller side of the 15 m: 200..215 minus walkway.
        assert!(back > 150 && front > 150);
        // No yard cell lies on the walkway or in the footprint.
        for y in &yards {
            for j in 0..y.raster.h as i32 {
                for i in 0..y.raster.w as i32 {
                    if y.cell(i, j).is_void() {
                        let c = y.raster.center(i, j);
                        assert!(!input.footprint.contains(c));
                        assert!(!input.pavements[0].contains(c));
                    }
                }
            }
        }
        // Yards carry the boundary lines with their neighbours.
        let back_info = yards
            .iter()
            .find_map(|y| match &y.kind {
                VoidKind::Yard(i) if i.role == YardRole::Back => Some(i.clone()),
                _ => None,
            })
            .unwrap();
        assert!(back_info.rear_wall.is_some());
        assert!(back_info
            .lines
            .iter()
            .any(|l| l.role == LineRole::Rear && l.neighbour == Neighbour::Built(bs[2])));
        assert_eq!(
            back_info
                .lines
                .iter()
                .filter(|l| l.role == LineRole::Side)
                .count(),
            2
        );
    }

    #[test]
    fn unpaved_yards_cover_parcel_minus_footprint() {
        let bs = building_ids(3);
        let fp = Polygon(vec![
            vec2(104.0, 211.0),
            vec2(116.0, 211.0),
            vec2(116.0, 219.0),
            vec2(104.0, 219.0),
        ]);
        let input = yard_input(&fp, &[], &bs);
        let total: u32 = lot_yards(&input).iter().map(|y| y.area_m2).sum();
        assert!((495..=510).contains(&total), "{total}");
    }

    #[test]
    fn tiny_yards_are_dropped() {
        let bs = building_ids(3);
        // Footprint fills the whole parcel.
        let fp = Polygon(vec![
            vec2(100.0, 200.0),
            vec2(120.0, 200.0),
            vec2(120.0, 230.0),
            vec2(100.0, 230.0),
        ]);
        assert!(lot_yards(&yard_input(&fp, &[], &bs)).is_empty());
    }

    #[test]
    fn verge_strip_is_one_metre_deep() {
        let v = verge_strip(vec2(100.0, 200.0), vec2(120.0, 200.0), vec2(0.0, 1.0)).unwrap();
        assert!(matches!(v.kind, VoidKind::Verge));
        assert!((18..=22).contains(&(v.area_m2)), "{}", v.area_m2);
        assert_eq!(v.class, VoidClass::Verge);
        // A degenerate edge gives nothing.
        assert!(verge_strip(vec2(1.0, 1.0), vec2(1.0, 1.0), vec2(0.0, 1.0)).is_none());
    }

    #[test]
    fn boundary_line_ownership_never_double_draws() {
        let bs = building_ids(2);
        let line = |n| BoundaryLine {
            a: Vec2::ZERO,
            b: vec2(10.0, 0.0),
            role: LineRole::Side,
            neighbour: n,
        };
        let (lo, hi) = (bs[0].min(bs[1]), bs[0].max(bs[1]));
        // Between two built lots exactly one side draws it.
        assert!(line(Neighbour::Built(hi)).drawn_by(lo));
        assert!(!line(Neighbour::Built(lo)).drawn_by(hi));
        // Open neighbours (empty lot, void, curb): always drawn.
        assert!(line(Neighbour::Open).drawn_by(lo));
        assert!(line(Neighbour::Open).drawn_by(hi));
    }

    #[test]
    fn void_key_is_only_a_cache_key() {
        // A key is (BlockKey, pole world cell) and can be used in an ordered map.
        let k: VoidKey = (block_key(), (3, 4));
        let mut m = std::collections::BTreeMap::new();
        m.insert(k, 1);
        assert_eq!(m[&k], 1);
        let v = voids_of(&rect_raster((0, 0), 6, 6), &[], &[]);
        assert!(v[0].key.is_some());
        assert_eq!(v[0].key.unwrap().1, v[0].pole_cell);
    }

    #[test]
    fn covering_bounded_checks_the_rounded_dims_before_allocating() {
        let small =
            Raster::covering_bounded(Vec2::X, vec2(0.0, 0.0), vec2(9.4, 4.2), Cell::Free, 100);
        let expected = Raster::covering(Vec2::X, vec2(0.0, 0.0), vec2(9.4, 4.2), Cell::Free);
        assert_eq!(small, Some(expected));
        // A zero cap never fits, even a single cell.
        assert_eq!(
            Raster::covering_bounded(Vec2::X, vec2(0.0, 0.0), vec2(0.0, 0.0), Cell::Free, 0),
            None
        );
        // The cap counts cells: exactly max fits, one more does not.
        assert!(Raster::covering_bounded(
            Vec2::X,
            vec2(0.0, 0.0),
            vec2(200.0, 200.0),
            Cell::Free,
            200 * 200
        )
        .is_some());
        assert!(Raster::covering_bounded(
            Vec2::X,
            vec2(0.0, 0.0),
            vec2(200.0, 200.0),
            Cell::Free,
            200 * 200 - 1
        )
        .is_none());
    }

    #[test]
    fn mark_obb_matches_exact_interval_overlap_when_axis_aligned() {
        let obb = OBB::new(vec2(3.0, 4.55), Vec2::X, 3.4, 4.7);
        let mut raster = rect_raster((0, 0), 10, 10);
        raster.mark_obb(&obb);
        // Independent reference: interval overlap of the cell square with the OBB extents.
        let (x0, x1) = (3.0 - 1.7, 3.0 + 1.7);
        let (y0, y1) = (4.55 - 2.35, 4.55 + 2.35);
        for j in 0..10 {
            for i in 0..10 {
                let (cx, cy) = (i as f32 + 0.5, j as f32 + 0.5);
                let hit = cx - 0.5 <= x1 && x0 <= cx + 0.5 && cy - 0.5 <= y1 && y0 <= cy + 0.5;
                assert_eq!(raster.get(i, j) == Cell::Occupied, hit, "cell ({i},{j})");
            }
        }
    }

    #[test]
    fn mark_obb_marks_corner_touching_cells_and_never_inflates() {
        // 45-degree diamond centred (5.5, 5.5), half-extent 2: |dx| + |dy| <= 2*sqrt(2).
        let dir = vec2(1.0, 1.0).try_normalize().unwrap();
        let obb = OBB::new(vec2(5.5, 5.5), dir, 4.0, 4.0);
        let mut raster = rect_raster((0, 0), 10, 10);
        raster.mark_obb(&obb);
        // Centre cell: inside the diamond.
        assert_eq!(raster.get(5, 5), Cell::Occupied);
        // (3,4): centre (3.5,4.5) is outside (2 + 1 > 2*sqrt(2)), but the corner (4,5)
        // reaches in (1.5 + 0.5 <= 2*sqrt(2)) — the H2 case a centre-only test misses.
        assert_eq!(raster.get(3, 4), Cell::Occupied);
        // (3,3): the nearest corner (4,4) sits 3.0 from the centre, beyond 2*sqrt(2):
        // no inflation may mark it.
        assert_eq!(raster.get(3, 3), Cell::Free);
    }

    #[test]
    fn mark_stroke_marks_cells_reached_by_a_corner_but_not_further() {
        // Horizontal stroke along y = 0.5, radius 0.6; row centres sit at y = 0.5, 1.5, 2.5.
        let mut raster = rect_raster((0, 0), 12, 4);
        raster.mark_stroke(&[vec2(-0.5, 0.5), vec2(11.5, 0.5)], 0.6);
        for i in 0..12 {
            assert_eq!(raster.get(i, 0), Cell::Occupied, "centre row ({i},0)");
            // Centre 1.0 away: the corner reaches 0.5 <= 0.6.
            assert_eq!(raster.get(i, 1), Cell::Occupied, "corner-reach row ({i},1)");
            // Centre 2.0 away: even the nearest square edge sits 1.5 > 0.6 away.
            assert_eq!(raster.get(i, 2), Cell::Free, "far row ({i},2)");
        }
        // Vertical stroke x = 5.5, y in [0.5, 2.5]: side reach and capped ends.
        let mut raster = rect_raster((0, 0), 10, 5);
        raster.mark_stroke(&[vec2(5.5, 0.5), vec2(5.5, 2.5)], 0.6);
        for j in 0..3 {
            for i in 4..=6 {
                assert_eq!(raster.get(i, j), Cell::Occupied, "({i},{j})");
            }
        }
        // One column further out: the square reaches x = 4.0 / x = 7.0, 1.5 from the stroke.
        assert_eq!(raster.get(3, 1), Cell::Free);
        assert_eq!(raster.get(7, 1), Cell::Free);
        // Past the capped end the corner reach no longer fits: the cell straight above the
        // end counts (0.5 <= 0.6), the diagonal neighbours miss (0.71 > 0.6).
        assert_eq!(raster.get(4, 3), Cell::Free);
        assert_eq!(raster.get(5, 3), Cell::Occupied);
        assert_eq!(raster.get(6, 3), Cell::Free);
    }

    #[test]
    fn covering_bounded_widens_to_i64_before_subtracting() {
        // An extreme span saturates the i32 floor/ceil casts to i32::MIN/MAX; the width must be
        // formed in i64 so the subtraction cannot overflow (panic in debug, wrap in release).
        // The cell cap then rejects the span instead of allocating.
        assert!(
            Raster::covering_bounded(
                Vec2::X,
                vec2(-1e30, -1e30),
                vec2(1e30, 1e30),
                Cell::Free,
                RASTER_MAX_CELLS
            )
            .is_none(),
            "an extreme span must be rejected, not panicked on"
        );
        // A span whose i32 difference would overflow (2e9 - (-2e9) = 4e9 > i32::MAX) is also
        // rejected cleanly; the y extent stays a single cell so only x overflows.
        assert!(
            Raster::covering_bounded(
                Vec2::X,
                vec2(-2e9, 0.0),
                vec2(2e9, 1.0),
                Cell::Free,
                RASTER_MAX_CELLS
            )
            .is_none()
        );
    }

    #[test]
    fn mark_stroke_marks_a_short_segment_wholly_inside_one_cell() {
        // A stroke shorter than a cell, wholly inside one cell, never meets that cell's edges;
        // the endpoint-containment check must still mark it.
        let mut raster = rect_raster((0, 0), 6, 6);
        // Cell (2,2) spans [2,3]x[2,3]; the segment (2.4,2.5)-(2.6,2.5) lies wholly inside.
        raster.mark_stroke(&[vec2(2.4, 2.5), vec2(2.6, 2.5)], 0.1);
        assert_eq!(raster.get(2, 2), Cell::Occupied);
        // Neighbours stay free: their centres are further than the corner reach from the stroke.
        assert_eq!(raster.get(1, 2), Cell::Free);
        assert_eq!(raster.get(3, 2), Cell::Free);
    }

    #[test]
    fn mark_obb_honours_a_rotated_frame() {
        // An OBB that is axis-aligned in the raster's LOCAL frame must mark the cells its local
        // footprint covers, not a world-axis-aligned reading of the same world OBB.
        let frame = Frame::new(vec2(1.0, 1.0)); // 45 degrees
        let mut raster = Raster::new(frame, (0, 0), 8, 8, Cell::Free);
        // Local footprint [1.9, 3.1] x [1.9, 3.1] -> cells (1..=3, 1..=3). OBB::new takes the
        // FULL width/height, so 1.2 gives a 0.6 half-extent about the local centre (2.5, 2.5).
        let side = 1.2;
        let world_center = frame.to_world(vec2(2.5, 2.5));
        let obb = OBB::new(world_center, frame.ax, side, side);
        raster.mark_obb(&obb);
        for j in 0..8 {
            for i in 0..8 {
                let expected = (1..=3).contains(&i) && (1..=3).contains(&j);
                assert_eq!(
                    raster.get(i, j) == Cell::Occupied,
                    expected,
                    "cell ({i},{j})"
                );
            }
        }
    }

    #[test]
    fn mark_stroke_covers_its_endpoints_in_a_rotated_frame() {
        // A stroke running along the raster's LOCAL y axis must mark the cells around both of
        // its endpoints. The candidate range has to come from the endpoints' own local bounds
        // grown by the margin: in a rotated frame the world-space AABB's corners project to a
        // different local range and hide the endpoint cells (INFILL-2, 0b).
        let frame = Frame::new(vec2(1.0, 1.0)); // 45 degrees
        let mut raster = Raster::new(frame, (0, 0), 16, 16, Cell::Free);
        let a = frame.to_world(vec2(10.5, 2.5));
        let b = frame.to_world(vec2(10.5, 8.5));
        raster.mark_stroke(&[a, b], 0.5);
        // Radius-0.5 capsule around local x = 10.5, y in [2.5, 8.5]: columns 9..=11 and rows
        // 1..=9, minus the four diagonal corners, whose square-to-segment distance is
        // sqrt(2)/2 > 0.5.
        for j in 0..16 {
            for i in 0..16 {
                let in_capsule = (9..=11).contains(&i)
                    && (1..=9).contains(&j)
                    && ![(9, 1), (11, 1), (9, 9), (11, 9)].contains(&(i, j));
                assert_eq!(
                    raster.get(i, j) == Cell::Occupied,
                    in_capsule,
                    "cell ({i},{j})"
                );
            }
        }
    }
}
