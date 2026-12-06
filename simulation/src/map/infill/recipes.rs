//! Fill recipes and the layered composer (INFILL I3, plan B.2).
//!
//! Layers run in order: ground -> edges -> paths -> furniture -> trees, each writing into a
//! [`Reserved`] raster that later layers respect.
//!
//! Provenance (plan section 0 table). Adapted from, with the upstream cited where an algorithm is
//! adapted closely:
//! - object budget per hectare: Placemaker `Core/Layers/Common/ObjectBudget.cs:20-28`
//!   (we use our own numbers: 250 props per ha, 400 per fill);
//! - leftover becomes a fill if it is big enough, else grass: Placemaker
//!   `Core/Layers/Commercial/Mall.cs:540-575`;
//! - bench cadence along the path spine and the litter bin at the gate / every 2nd bench: the idea
//!   of `ParkLayer.cs:115,509-511` (ParkManager, tomkpunkt), re-expressed with our own spacing;
//! - jittered scatter with an edge clearance: the idea of ParkingLotTool `Scatter.cs`, but our
//!   jitter lattice is anchored to the world axes and hashed by position (a stricter rule).
//!
//! The v1 recipes themselves (perimeter hedge with gaps, path spine from the curb gap to the pole,
//! jittered 6 m tree grid, bench every 25 m, bollards every 1.5 m, planter grids) are our own
//! rules. No GPL source was copied.
use crate::map::infill::kit::PropKind;
use crate::map::infill::policy::{InfillDensity, InfillMode, InfillPolicy, InfillStyle};
use crate::map::infill::voids::{
    dm, world_cell, Cell, LineRole, Void, VoidClass, VoidKind, YardRole,
};
use common::mix64;
use geom::{vec2, Polygon, Vec2, Vec3};
use prototypes::{Density, ZoneKind};
use std::collections::BTreeMap;

/// Props per hectare of void.
pub const PROPS_PER_HA: f32 = 250.0;
/// Hard cap per fill.
pub const MAX_PROPS_PER_FILL: usize = 400;
/// Floor of the per-fill cap (80 = 250 per ha at 0.32 ha), so a 150 m^2 pocket park is not stripped
/// to a handful of props. Deviation from the literal 250 per ha, flagged in the I3 report.
pub const MIN_PROPS_PER_FILL: usize = 80;
/// Side of the square park the Develop button builds (`services.lua:43`).
pub const PARK_SIZE_M: u32 = 20;
/// Smallest free square a suggested surface parking lot needs (heuristic: 10 stalls).
pub const PARKING_MIN_SQUARE_M: u32 = 12;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum GroundKind {
    Grass,
    Paving,
    Gravel,
    Soil,
    Path,
}

impl GroundKind {
    pub fn id(self) -> u8 {
        self as u8
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum FillType {
    Backyard,
    ServiceYard,
    FrontGarden,
    Verge,
    PocketPark,
    Plaza,
    CommunityGarden,
}

impl FillType {
    pub fn id(self) -> u8 {
        self as u8
    }
}

/// One placed prop. `dir` is the facing of the prop's `-y` front, horizontal and unit. Segment
/// props (fence, hedge) instead carry their long axis in `dir`, with the pitch in `dir.z`, and
/// `scale` is the length factor along it. `pos.z` of a segment is the mean of its end heights.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PropPlacement {
    pub kind: PropKind,
    pub pos: Vec3,
    pub dir: Vec3,
    pub scale: f32,
}

#[derive(Clone, Debug, Default)]
pub struct InfillLayout {
    pub ground: Vec<(Polygon, GroundKind)>,
    pub props: Vec<PropPlacement>,
}

/// `geom::Polygon` has no `PartialEq`; layouts compare vertex by vertex.
impl PartialEq for InfillLayout {
    fn eq(&self, other: &Self) -> bool {
        self.props == other.props
            && self.ground.len() == other.ground.len()
            && self
                .ground
                .iter()
                .zip(&other.ground)
                .all(|(a, b)| a.1 == b.1 && a.0 .0 == b.0 .0)
    }
}

pub struct ComposeCtx<'a> {
    /// Terrain height under a world point.
    pub height: &'a dyn Fn(Vec2) -> f32,
    /// District id once P10 lands, else 0.
    pub salt: u64,
    /// Painted mode after the mask vote. `None` is Auto.
    pub mode: Option<InfillMode>,
}

/// Position-only decision seed: `mix64`-chained hash of (recipe, ground kind, dm(x), dm(y), salt).
/// Nothing else (no void key, no raster extent, no scan order) ever enters a seed.
pub fn decision_seed(recipe_id: u8, ground_kind: u8, x: f32, y: f32, salt: u64) -> u64 {
    let xy = pack(dm(x), dm(y));
    mix64(
        mix64(xy, (u64::from(recipe_id) << 8) | u64::from(ground_kind)),
        salt,
    )
}

/// Two's complement pack of two signed ints, as `GrowableForm::seeded` packs decimetres.
#[inline]
fn pack(x: i32, y: i32) -> u64 {
    (u64::from(x as u32) << 32) | u64::from(y as u32)
}

/// Uniform in [0, 1) from a hash.
#[inline]
fn unit(h: u64) -> f32 {
    (h >> 40) as f32 / (1u64 << 24) as f32
}

/// Per-fill cap on props for a void of `area_m2`: 250 per hectare of void, floored at
/// `MIN_PROPS_PER_FILL`, never above `MAX_PROPS_PER_FILL`.
/// Adapted in spirit from Placemaker `ObjectBudget.cs:20-28` (per-ha budget with a minimum cap).
pub fn budget_cap(area_m2: u32) -> usize {
    let per_ha = (u64::from(area_m2) * PROPS_PER_HA as u64).div_ceil(10_000) as usize;
    per_ha.clamp(MIN_PROPS_PER_FILL, MAX_PROPS_PER_FILL)
}

/// Stable thinning rank of a placement: higher is thinned first. Position-only.
pub fn thin_rank(p: &PropPlacement) -> u64 {
    mix64(pack(dm(p.pos.x), dm(p.pos.y)), p.kind as u64 + 1)
}

/// Thin `props` to `cap`: trees first (highest rank first), then every 2nd hedge (odd ordinals,
/// one at a time), then optional furniture (highest rank first), then, as a last resort, the tail
/// of the list. The order of the survivors is kept.
pub fn thin_to_budget(props: &mut Vec<PropPlacement>, cap: usize) {
    if props.len() <= cap {
        return;
    }
    let mut excess = props.len() - cap;
    let mut removed = vec![false; props.len()];
    let take = |idx: usize, excess: &mut usize, removed: &mut Vec<bool>| {
        if *excess > 0 && !removed[idx] {
            removed[idx] = true;
            *excess -= 1;
        }
    };
    let by_rank = |kind_filter: &dyn Fn(PropKind) -> bool| {
        let mut v: Vec<usize> = (0..props.len())
            .filter(|&i| kind_filter(props[i].kind))
            .collect();
        v.sort_by_key(|&i| (std::cmp::Reverse(thin_rank(&props[i])), i));
        v
    };
    for i in by_rank(&|k| k == PropKind::SmallTree) {
        take(i, &mut excess, &mut removed);
    }
    let hedges: Vec<usize> = (0..props.len())
        .filter(|&i| props[i].kind == PropKind::HedgeSegment)
        .collect();
    for (n, &i) in hedges.iter().enumerate() {
        if n % 2 == 1 {
            take(i, &mut excess, &mut removed);
        }
    }
    for i in by_rank(&|k| k.is_optional_furniture()) {
        take(i, &mut excess, &mut removed);
    }
    for i in (0..props.len()).rev() {
        take(i, &mut excess, &mut removed);
    }
    let mut n = 0;
    props.retain(|_| {
        n += 1;
        !removed[n - 1]
    });
}

// ---------------------------------------------------------------------------------------------
// Fill choice.

const PARK_MIN_AREA: u32 = 150;
const PARK_MIN_RADIUS_M: f32 = 4.0;
const PLAZA_MIN_AREA: u32 = 100;
const GARDEN_MIN_AREA: u32 = 200;
const GARDEN_MIN_RADIUS_M: f32 = 3.0;
const BACKYARD_MIN_AREA: u32 = 20;

fn park_ok(v: &Void) -> bool {
    v.touches_curb() && v.area_m2 >= PARK_MIN_AREA && v.inscribed_m >= PARK_MIN_RADIUS_M
}

fn plaza_ok(v: &Void) -> bool {
    v.touches_curb() && v.area_m2 >= PLAZA_MIN_AREA
}

fn garden_ok(v: &Void) -> bool {
    v.area_m2 >= GARDEN_MIN_AREA && v.inscribed_m >= GARDEN_MIN_RADIUS_M
}

/// Where the path spine starts: the curb-touching cell nearest the pole (ties to the lower world
/// cell). `None` for voids without curb contact.
pub fn entrance_pos(void: &Void) -> Option<Vec2> {
    let mut best: Option<(f32, (i32, i32), Vec2)> = None;
    for j in 0..void.raster.h as i32 {
        for i in 0..void.raster.w as i32 {
            if void.cell(i, j) != Cell::Free
                || !void.curb_cells[(j as u32 * void.raster.w + i as u32) as usize]
            {
                continue;
            }
            let c = void.raster.center(i, j);
            let key = (c.distance2(void.pole_pos), {
                let w = world_cell(c);
                (w.1, w.0)
            });
            if best.map_or(true, |(d, w, _)| key.0 < d || (key.0 == d && key.1 < w)) {
                best = Some((key.0, key.1, c));
            }
        }
    }
    best.map(|(_, _, c)| c)
}

/// Which fill a void gets under a policy and painted mode. `None` means bare (policy or mode Off).
/// Yards and verges honour only Off.
pub fn select_fill(
    void: &Void,
    policy: &InfillPolicy,
    mode: Option<InfillMode>,
    salt: u64,
) -> Option<FillType> {
    if policy.style == InfillStyle::Off || mode == Some(InfillMode::Off) {
        return None;
    }
    match &void.kind {
        VoidKind::Verge => Some(FillType::Verge),
        VoidKind::Yard(info) => Some(if void.class == VoidClass::Verge {
            FillType::Verge
        } else {
            match info.role {
                YardRole::Front => FillType::FrontGarden,
                YardRole::Back if void.area_m2 < BACKYARD_MIN_AREA => FillType::Verge,
                YardRole::Back => match info.zone.kind {
                    ZoneKind::Residential | ZoneKind::MixedUse => FillType::Backyard,
                    _ => FillType::ServiceYard,
                },
            }
        }),
        VoidKind::Block if void.class == VoidClass::Verge => Some(FillType::Verge),
        VoidKind::Block => Some(match mode {
            Some(InfillMode::Park) if park_ok(void) => FillType::PocketPark,
            Some(InfillMode::Plaza) if plaza_ok(void) => FillType::Plaza,
            Some(InfillMode::Garden) if garden_ok(void) => FillType::CommunityGarden,
            Some(_) => FillType::Verge,
            None => auto_block_fill(void, policy, salt),
        }),
    }
}

/// Style weights of (park, plaza, garden). Pocket parks and gardens are Green, plazas Urban.
fn style_weights(style: InfillStyle) -> (u64, u64, u64) {
    match style {
        InfillStyle::Green => (4, 1, 4),
        InfillStyle::Urban => (1, 4, 1),
        InfillStyle::Balanced | InfillStyle::Off => (2, 2, 2),
    }
}

fn auto_block_fill(void: &Void, policy: &InfillPolicy, salt: u64) -> FillType {
    let (wp, wl, wg) = style_weights(policy.style);
    let mut cands: Vec<(FillType, u64)> = Vec::new();
    if park_ok(void) && void.votes.mostly_residential() {
        cands.push((FillType::PocketPark, wp));
    }
    if plaza_ok(void) && void.votes.mostly_urban() {
        cands.push((FillType::Plaza, wl));
    }
    if !void.touches_curb() && garden_ok(void) && void.votes.mostly_residential() {
        cands.push((FillType::CommunityGarden, wg));
    }
    let total: u64 = cands.iter().map(|c| c.1).sum();
    if total == 0 {
        return FillType::Verge;
    }
    // The recipe is chosen by hashing the pole's world cell: position-only.
    let mut roll = mix64(pack(void.pole_cell.0, void.pole_cell.1), salt ^ 0x5eed) % total;
    for (f, w) in cands {
        if roll < w {
            return f;
        }
        roll -= w;
    }
    FillType::Verge
}

// ---------------------------------------------------------------------------------------------
// Develop eligibility (inspector only; nothing here builds anything).

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Develop {
    Eligible,
    /// Interior core: no road access.
    NoStreetAccess,
    TooSmall,
    /// Yards and verges are never developed.
    NotABlockVoid,
}

fn develop(void: &Void, min_square: u32) -> Develop {
    if !matches!(void.kind, VoidKind::Block) {
        Develop::NotABlockVoid
    } else if !void.touches_curb() {
        Develop::NoStreetAccess
    } else if void.max_free_square() < min_square {
        Develop::TooSmall
    } else {
        Develop::Eligible
    }
}

/// Develop -> Park: a curb-touching block void that fits the 20 m park. Interior cores are
/// disabled ("No street access").
pub fn develop_park(void: &Void) -> Develop {
    develop(void, PARK_SIZE_M)
}

/// Develop -> Parking: a curb-touching block void that fits a surface lot. A free square is a
/// heuristic stand-in for fitting a `SurfaceLotDraft` (10 stalls).
pub fn develop_parking(void: &Void) -> Develop {
    develop(void, PARKING_MIN_SQUARE_M)
}

// ---------------------------------------------------------------------------------------------
// Reserved space.

/// Reserved space shared by the layers: a bucketed set of discs (capsules are stamped as rows of
/// discs). Later layers refuse positions whose clearance disc overlaps anything reserved.
struct Reserved {
    buckets: BTreeMap<(i32, i32), Vec<(Vec2, f32)>>,
}

const BUCKET_M: f32 = 4.0;

impl Reserved {
    fn new() -> Reserved {
        Reserved {
            buckets: BTreeMap::new(),
        }
    }

    fn range(p: Vec2, r: f32) -> (i32, i32, i32, i32) {
        (
            ((p.x - r) / BUCKET_M).floor() as i32,
            ((p.y - r) / BUCKET_M).floor() as i32,
            ((p.x + r) / BUCKET_M).floor() as i32,
            ((p.y + r) / BUCKET_M).floor() as i32,
        )
    }

    fn stamp_disc(&mut self, p: Vec2, r: f32) {
        let (x0, y0, x1, y1) = Self::range(p, r);
        for by in y0..=y1 {
            for bx in x0..=x1 {
                self.buckets.entry((bx, by)).or_default().push((p, r));
            }
        }
    }

    fn stamp_capsule(&mut self, a: Vec2, b: Vec2, r: f32) {
        let len = a.distance(b);
        let n = (len / 0.5).ceil().max(1.0) as usize;
        for k in 0..=n {
            self.stamp_disc(a.lerp(b, k as f32 / n as f32), r);
        }
    }

    fn is_free(&self, p: Vec2, r: f32) -> bool {
        let (x0, y0, x1, y1) = Self::range(p, r);
        for by in y0..=y1 {
            for bx in x0..=x1 {
                if let Some(v) = self.buckets.get(&(bx, by)) {
                    if v.iter().any(|&(q, rq)| p.distance(q) < r + rq - 1e-4) {
                        return false;
                    }
                }
            }
        }
        true
    }
}

const DIRS8: [Vec2; 8] = [
    Vec2::new(1.0, 0.0),
    Vec2::new(0.707_106_77, 0.707_106_77),
    Vec2::new(0.0, 1.0),
    Vec2::new(-0.707_106_77, 0.707_106_77),
    Vec2::new(-1.0, 0.0),
    Vec2::new(-0.707_106_77, -0.707_106_77),
    Vec2::new(0.0, -1.0),
    Vec2::new(0.707_106_77, -0.707_106_77),
];

/// One maximal straight run of void boundary on a raster axis.
struct EdgeRun {
    a: Vec2,
    b: Vec2,
    /// Unit vector from the boundary into the void.
    inward: Vec2,
    /// Every cell of the run touches the curb.
    curb: bool,
}

impl EdgeRun {
    fn mid(&self) -> Vec2 {
        (self.a + self.b) * 0.5
    }
}

fn edge_runs(v: &Void) -> Vec<EdgeRun> {
    let r = &v.raster;
    let (w, h) = (r.w as i32, r.h as i32);
    let (ax, ay) = (r.frame.ax, r.frame.ay());
    let corner = |x: i32, y: i32| {
        r.frame
            .to_world(vec2((x + r.off.0) as f32, (y + r.off.1) as f32))
    };
    let curb_at = |i: i32, j: i32| v.curb_cells[(j * w + i) as usize];
    let mut out = Vec::new();
    // (di, dj): side of the cell that faces outside the void.
    for (di, dj, inward) in [(-1, 0, ax), (1, 0, -ax), (0, -1, ay), (0, 1, -ay)] {
        let (lines, steps) = if di != 0 { (w, h) } else { (h, w) };
        for line in 0..lines {
            let mut run: Option<(i32, bool)> = None;
            for t in 0..=steps {
                let (i, j) = if di != 0 { (line, t) } else { (t, line) };
                let edge = t < steps && r.get(i, j).is_void() && !r.get(i + di, j + dj).is_void();
                let curb = edge && curb_at(i, j);
                match (run, edge) {
                    (Some((t0, c)), true) if c == curb => {
                        run = Some((t0, c));
                    }
                    (Some((t0, c)), _) => {
                        // Close the run [t0, t).
                        let (p0, p1) = if di != 0 {
                            let x = if di < 0 { line } else { line + 1 };
                            (corner(x, t0), corner(x, t))
                        } else {
                            let y = if dj < 0 { line } else { line + 1 };
                            (corner(t0, y), corner(t, y))
                        };
                        out.push(EdgeRun {
                            a: p0,
                            b: p1,
                            inward,
                            curb: c,
                        });
                        run = if edge { Some((t, curb)) } else { None };
                    }
                    (None, true) => run = Some((t, curb)),
                    (None, false) => {}
                }
            }
        }
    }
    out
}

/// Pieces of a segment prop laid along `a -> b` on a lattice anchored to the world (multiples of
/// `piece` along the run's own axis), so a piece's identity does not depend on where the run starts.
/// Pieces shorter than 0.75 of a full piece are dropped.
fn lattice_pieces(a: Vec2, b: Vec2, piece: f32) -> Vec<(Vec2, Vec2)> {
    let Some((u, len)) = (b - a).dir_dist() else {
        return Vec::new();
    };
    let q = |x: f32| dm(x) as f32 / 10.0;
    let t0 = q(a.dot(u));
    let t1 = t0 + len;
    let mut out = Vec::new();
    let k0 = (t0 / piece).floor() as i32;
    let k1 = (t1 / piece).ceil() as i32 - 1;
    for k in k0..=k1 {
        let s0 = (k as f32 * piece).max(t0);
        let s1 = ((k + 1) as f32 * piece).min(t1);
        if s1 - s0 >= 0.75 * piece - 1e-4 {
            out.push((a + u * (s0 - t0), a + u * (s1 - t0)));
        }
    }
    out
}

/// Points at the centres of a world-anchored lattice of pitch `pitch` along `a -> b`.
fn lattice_points(a: Vec2, b: Vec2, pitch: f32) -> Vec<Vec2> {
    let Some((u, len)) = (b - a).dir_dist() else {
        return Vec::new();
    };
    let t0 = dm(a.dot(u)) as f32 / 10.0;
    let t1 = t0 + len;
    let mut out = Vec::new();
    let mut k = ((t0 / pitch) - 0.5).ceil() as i32;
    loop {
        let t = (k as f32 + 0.5) * pitch;
        if t > t1 {
            break;
        }
        if t >= t0 {
            out.push(a + u * (t - t0));
        }
        k += 1;
    }
    out
}

/// Row-run rectangles of the void cells that pass `pred`, vertically merged. World polygons.
fn cell_polygons(v: &Void, pred: &dyn Fn(i32, i32) -> bool) -> Vec<Polygon> {
    let r = &v.raster;
    let mut out = Vec::new();
    let rect = |i0: i32, i1: i32, j0: i32, j1: i32| {
        let c = |i: i32, j: i32| {
            r.frame
                .to_world(vec2((i + r.off.0) as f32, (j + r.off.1) as f32))
        };
        Polygon(vec![c(i0, j0), c(i1, j0), c(i1, j1), c(i0, j1)])
    };
    let mut open: BTreeMap<(i32, i32), i32> = BTreeMap::new();
    for j in 0..=r.h as i32 {
        let mut runs: Vec<(i32, i32)> = Vec::new();
        if j < r.h as i32 {
            let mut start = None;
            for i in 0..=r.w as i32 {
                let on = i < r.w as i32 && r.get(i, j).is_void() && pred(i, j);
                match (start, on) {
                    (None, true) => start = Some(i),
                    (Some(s), false) => {
                        runs.push((s, i));
                        start = None;
                    }
                    _ => {}
                }
            }
        }
        let mut next = BTreeMap::new();
        for run in &runs {
            next.insert(*run, open.remove(run).unwrap_or(j));
        }
        for ((i0, i1), j0) in std::mem::take(&mut open) {
            out.push(rect(i0, i1, j0, j));
        }
        open = next;
    }
    out
}

fn square_polygon(c: Vec2, ax: Vec2, ay: Vec2, half: f32) -> Polygon {
    Polygon(vec![
        c - ax * half - ay * half,
        c + ax * half - ay * half,
        c + ax * half + ay * half,
        c - ax * half + ay * half,
    ])
}

// ---------------------------------------------------------------------------------------------
// Composer.

struct Composer<'a> {
    void: &'a Void,
    ctx: &'a ComposeCtx<'a>,
    density: InfillDensity,
    fill: FillType,
    ground_id: u8,
    reserved: Reserved,
    ground: Vec<(Polygon, GroundKind)>,
    props: Vec<PropPlacement>,
}

impl<'a> Composer<'a> {
    fn seed(&self, p: Vec2) -> u64 {
        decision_seed(self.fill.id(), self.ground_id, p.x, p.y, self.ctx.salt)
    }

    fn base_ground(&mut self, kind: GroundKind) {
        self.ground_id = kind.id();
        for poly in cell_polygons(self.void, &|_, _| true) {
            self.ground.push((poly, kind));
        }
    }

    fn overlay(&mut self, poly: Polygon, kind: GroundKind) {
        self.ground.push((poly, kind));
    }

    /// Is a prop of clearance `r` allowed at `p`: inside the void on free ground and clear of
    /// everything reserved.
    fn fits(&self, p: Vec2, r: f32) -> bool {
        let v = self.void;
        let (ax, ay) = (v.raster.frame.ax, v.raster.frame.ay());
        let d = r * 0.8;
        v.free_at(p)
            && (r < 0.3
                || [ax, -ax, ay, -ay]
                    .iter()
                    .all(|&dir| v.raster.get_at(p + dir * d).is_void()))
            && self.reserved.is_free(p, r)
    }

    fn put(&mut self, kind: PropKind, p: Vec2, facing: Vec2, scale: f32) {
        let f = facing.try_normalize().unwrap_or(vec2(0.0, -1.0));
        let z = (self.ctx.height)(p);
        self.reserved.stamp_disc(p, kind.clearance_radius());
        self.props.push(PropPlacement {
            kind,
            pos: Vec3::new(p.x, p.y, z),
            dir: Vec3::new(f.x, f.y, 0.0),
            scale,
        });
    }

    /// A fence or hedge piece from `a` to `b`: both end heights come from the height closure,
    /// `dir` is the pitched long axis, `pos.z` the mean of the two.
    fn put_segment(&mut self, kind: PropKind, a: Vec2, b: Vec2) {
        let (ha, hb) = ((self.ctx.height)(a), (self.ctx.height)(b));
        let a3 = Vec3::new(a.x, a.y, ha);
        let b3 = Vec3::new(b.x, b.y, hb);
        let dir = (b3 - a3)
            .try_normalize()
            .unwrap_or(Vec3::new(1.0, 0.0, 0.0));
        let len = a.distance(b);
        let entry = kind.entry();
        self.reserved
            .stamp_capsule(a, b, (entry.size_m[1] * 0.5).max(0.2));
        self.props.push(PropPlacement {
            kind,
            pos: Vec3::new((a.x + b.x) * 0.5, (a.y + b.y) * 0.5, (ha + hb) * 0.5),
            dir,
            scale: len / entry.size_m[0],
        });
    }

    fn near_existing_tree(&self, p: Vec2, within: f32) -> bool {
        self.void.trees.iter().any(|t| t.pos.distance(p) < within)
    }

    /// Jittered scatter on a world-anchored lattice of `pitch` (frame axes, from the world
    /// origin), clearance `edge_clear` from the void edge. Candidates are visited in lattice order
    /// and each one's jitter, scale and facing come from its own position seed.
    fn scatter_trees(&mut self, pitch: f32, jitter: f32, edge_clear: f32, keep: f32, max: usize) {
        let v = self.void;
        let (ax, ay) = (v.raster.frame.ax, v.raster.frame.ay());
        let (off, w, h) = (v.raster.off, v.raster.w as f32, v.raster.h as f32);
        let (i0, i1) = (
            (off.0 as f32 / pitch).floor() as i32,
            ((off.0 as f32 + w) / pitch).ceil() as i32,
        );
        let (j0, j1) = (
            (off.1 as f32 / pitch).floor() as i32,
            ((off.1 as f32 + h) / pitch).ceil() as i32,
        );
        let r = PropKind::SmallTree.clearance_radius();
        let mut placed = 0;
        for j in j0..=j1 {
            for i in i0..=i1 {
                if placed >= max {
                    return;
                }
                let base = ax * ((i as f32 + 0.5) * pitch) + ay * ((j as f32 + 0.5) * pitch);
                let seed = self.seed(base);
                if unit(mix64(seed, 4)) >= keep {
                    continue;
                }
                let jx = (unit(mix64(seed, 1)) * 2.0 - 1.0) * jitter;
                let jy = (unit(mix64(seed, 2)) * 2.0 - 1.0) * jitter;
                let p = base + ax * jx + ay * jy;
                if v.radius_at_pos(p) < edge_clear
                    || self.near_existing_tree(p, 4.0)
                    || !self.fits(p, r)
                {
                    continue;
                }
                let scale = 0.85 + unit(mix64(seed, 3)) * 0.3;
                let facing = DIRS8[(mix64(seed, 5) % 8) as usize];
                self.put(PropKind::SmallTree, p, facing, scale);
                placed += 1;
            }
        }
    }

    /// Hedge or fence pieces along void boundary runs, skipping `gate` and random gaps.
    fn run_pieces(
        &mut self,
        kind: PropKind,
        runs: &[&EdgeRun],
        inset: f32,
        gate: Option<Vec2>,
        gap_in: u64,
    ) {
        let len = kind.entry().size_m[0];
        for run in runs {
            let (a, b) = (run.a + run.inward * inset, run.b + run.inward * inset);
            for (pa, pb) in lattice_pieces(a, b, len) {
                let mid = (pa + pb) * 0.5;
                if gate.map_or(false, |g| g.distance(mid) < 1.5) {
                    continue;
                }
                if gap_in > 0 && mix64(self.seed(mid), 10) % gap_in == 0 {
                    continue;
                }
                if !self.void.free_at(mid) {
                    continue;
                }
                self.put_segment(kind, pa, pb);
            }
        }
    }
}

fn hedge_gap(density: InfillDensity) -> u64 {
    match density {
        InfillDensity::High => 6,
        _ => 3,
    }
}

fn tree_keep(density: InfillDensity) -> f32 {
    match density {
        InfillDensity::Low => 0.5,
        _ => 1.0,
    }
}

pub fn compose(void: &Void, ctx: &ComposeCtx, policy: &InfillPolicy) -> InfillLayout {
    let Some(fill) = select_fill(void, policy, ctx.mode, ctx.salt) else {
        return InfillLayout::default();
    };
    let mut c = Composer {
        void,
        ctx,
        density: policy.density,
        fill,
        ground_id: GroundKind::Grass.id(),
        reserved: Reserved::new(),
        ground: Vec::new(),
        props: Vec::new(),
    };
    // Existing trees stay: everything keeps clear of their discs.
    for t in &void.trees {
        c.reserved.stamp_disc(t.pos, t.radius());
    }
    match fill {
        FillType::Verge => c.base_ground(GroundKind::Grass),
        FillType::PocketPark => pocket_park(&mut c),
        FillType::Plaza => plaza(&mut c),
        FillType::CommunityGarden => community_garden(&mut c),
        FillType::Backyard | FillType::ServiceYard | FillType::FrontGarden => yard(&mut c),
    }
    let mut props = std::mem::take(&mut c.props);
    thin_to_budget(&mut props, budget_cap(void.area_m2));
    InfillLayout {
        ground: c.ground,
        props,
    }
}

/// Pocket park. Our own rules: perimeter hedge with gaps (and a gap at the gate), a path spine
/// from the curb gap to the pole of inaccessibility, a bench every 25 m of path alternating sides,
/// a litter bin at the gate and beside every 2nd bench, and a jittered 6 m tree grid with a 4 m
/// edge clearance that skips cells near existing trees.
fn pocket_park(c: &mut Composer) {
    c.base_ground(GroundKind::Grass);
    let v = c.void;
    let gate = entrance_pos(v);
    // Edges: perimeter hedge.
    let runs = edge_runs(v);
    let refs: Vec<&EdgeRun> = runs.iter().collect();
    c.run_pieces(
        PropKind::HedgeSegment,
        &refs,
        0.35,
        gate,
        hedge_gap(c.density),
    );
    // Paths: straight spine gate -> pole, cut where it would leave the void.
    let mut path: Option<(Vec2, Vec2, Vec2)> = None;
    if let Some(g) = gate {
        if let Some((dir, len)) = (v.pole_pos - g).dir_dist() {
            let mut reach = 0.0;
            while reach + 0.5 <= len && v.raster.get_at(g + dir * (reach + 0.5)).is_void() {
                reach += 0.5;
            }
            if reach >= 2.0 {
                let end = g + dir * reach;
                let n = vec2(-dir.y, dir.x);
                let half = 0.8;
                c.overlay(
                    Polygon(vec![
                        g + n * half,
                        end + n * half,
                        end - n * half,
                        g - n * half,
                    ]),
                    GroundKind::Path,
                );
                c.reserved.stamp_capsule(g, end, half);
                path = Some((g, end, dir));
            }
        }
    }
    // Furniture along the spine.
    if let Some((g, end, dir)) = path {
        let n = vec2(-dir.y, dir.x);
        let len = g.distance(end);
        let bench_r = PropKind::Bench.clearance_radius();
        let bin_r = PropKind::LitterBin.clearance_radius();
        let mut k = 0;
        let mut s = 6.0;
        while s < len - 1.0 {
            let side = if k % 2 == 0 { 1.0 } else { -1.0 };
            let p = g + dir * s + n * (side * 1.9);
            if c.fits(p, bench_r) {
                c.put(PropKind::Bench, p, -n * side, 1.0);
                if k % 2 == 1 {
                    let bp = p + dir * 1.4;
                    if c.fits(bp, bin_r) {
                        c.put(PropKind::LitterBin, bp, -n * side, 1.0);
                    }
                }
            }
            k += 1;
            s += 25.0;
        }
        let bin = g + dir * 1.5 + n * 1.4;
        if c.fits(bin, bin_r) {
            c.put(PropKind::LitterBin, bin, -n, 1.0);
        }
    }
    let keep = tree_keep(c.density);
    c.scatter_trees(6.0, 1.5, 4.0, keep, usize::MAX);
}

/// Plaza: paving; bollards every 1.5 m along the curb; a planter ring along the other edges; a
/// bench pair and a bin at the pole; tree pits on a 7 m grid when the inscribed radius is 7 m.
fn plaza(c: &mut Composer) {
    c.base_ground(GroundKind::Paving);
    let v = c.void;
    let runs = edge_runs(v);
    let bollard_r = PropKind::Bollard.clearance_radius();
    for run in runs.iter().filter(|r| r.curb) {
        for p in lattice_points(run.a + run.inward * 0.3, run.b + run.inward * 0.3, 1.5) {
            if c.fits(p, bollard_r) {
                c.put(PropKind::Bollard, p, run.inward, 1.0);
            }
        }
    }
    let planter_r = PropKind::Planter.clearance_radius();
    for run in runs.iter().filter(|r| !r.curb) {
        for p in lattice_points(run.a + run.inward * 0.9, run.b + run.inward * 0.9, 4.0) {
            if c.fits(p, planter_r) {
                c.put(PropKind::Planter, p, run.inward, 1.0);
            }
        }
    }
    let (ax, ay) = (v.raster.frame.ax, v.raster.frame.ay());
    let bench_r = PropKind::Bench.clearance_radius();
    for side in [1.0f32, -1.0] {
        let p = v.pole_pos + ay * (side * 1.6);
        if c.fits(p, bench_r) {
            c.put(PropKind::Bench, p, -ay * side, 1.0);
        }
    }
    let bin = v.pole_pos + ax * 2.5;
    if c.fits(bin, PropKind::LitterBin.clearance_radius()) {
        c.put(PropKind::LitterBin, bin, -ax, 1.0);
    }
    if v.inscribed_m >= 7.0 {
        let tree_r = PropKind::SmallTree.clearance_radius();
        let pitch = 7.0;
        let (off, w, h) = (v.raster.off, v.raster.w as f32, v.raster.h as f32);
        for j in (off.1 as f32 / pitch).floor() as i32..=((off.1 as f32 + h) / pitch).ceil() as i32
        {
            for i in
                (off.0 as f32 / pitch).floor() as i32..=((off.0 as f32 + w) / pitch).ceil() as i32
            {
                let p = ax * ((i as f32 + 0.5) * pitch) + ay * ((j as f32 + 0.5) * pitch);
                if v.radius_at_pos(p) < 3.0 || c.near_existing_tree(p, 4.0) || !c.fits(p, tree_r) {
                    continue;
                }
                let seed = c.seed(p);
                c.overlay(square_polygon(p, ax, ay, 0.6), GroundKind::Soil);
                c.put(
                    PropKind::SmallTree,
                    p,
                    DIRS8[(mix64(seed, 5) % 8) as usize],
                    0.85 + unit(mix64(seed, 3)) * 0.3,
                );
            }
        }
    }
}

/// Community garden: grass with a soil interior, a fence with a gate gap, one bench at the pole,
/// planters on a 3 x 1.5 m grid.
fn community_garden(c: &mut Composer) {
    c.base_ground(GroundKind::Grass);
    let v = c.void;
    for poly in cell_polygons(v, &|i, j| v.radius_at(i, j) >= 2.0) {
        c.overlay(poly, GroundKind::Soil);
    }
    let gate = entrance_pos(v);
    let runs = edge_runs(v);
    let refs: Vec<&EdgeRun> = runs.iter().collect();
    c.run_pieces(PropKind::FenceSegment, &refs, 0.3, gate, 0);
    let (ax, ay) = (v.raster.frame.ax, v.raster.frame.ay());
    if c.fits(v.pole_pos, PropKind::Bench.clearance_radius()) {
        c.put(PropKind::Bench, v.pole_pos, -ay, 1.0);
    }
    let r = PropKind::Planter.clearance_radius();
    let (px, py) = (3.0f32, 1.5f32);
    let (off, w, h) = (v.raster.off, v.raster.w as f32, v.raster.h as f32);
    for j in (off.1 as f32 / py).floor() as i32..=((off.1 as f32 + h) / py).ceil() as i32 {
        for i in (off.0 as f32 / px).floor() as i32..=((off.0 as f32 + w) / px).ceil() as i32 {
            let p = ax * ((i as f32 + 0.5) * px) + ay * ((j as f32 + 0.5) * py);
            if v.radius_at_pos(p) >= 2.0 && c.fits(p, r) {
                c.put(PropKind::Planter, p, -ay, 1.0);
            }
        }
    }
}

/// Backyard, service yard and front garden of one lot.
fn yard(c: &mut Composer) {
    let v = c.void;
    let VoidKind::Yard(info) = &v.kind else {
        return;
    };
    let (ax, ay) = (v.raster.frame.ax, v.raster.frame.ay());
    let zone = info.zone;
    let dense = !matches!(zone.density, Density::Low);
    let ground = match c.fill {
        FillType::Backyard => GroundKind::Grass,
        FillType::ServiceYard => {
            if mix64(pack(v.pole_cell.0, v.pole_cell.1), c.ctx.salt ^ 0x9a) % 2 == 0 {
                GroundKind::Gravel
            } else {
                GroundKind::Paving
            }
        }
        _ => match zone.kind {
            ZoneKind::Residential => GroundKind::Grass,
            _ => GroundKind::Paving,
        },
    };
    c.base_ground(ground);
    // Edges: owned lines only (shared-line rule), hedges or fences on a world-anchored lattice.
    let runs = edge_runs(v);
    for (li, line) in info.lines.iter().enumerate() {
        let wanted = match (c.fill, line.role) {
            (FillType::FrontGarden, LineRole::Front) => zone.kind == ZoneKind::Residential,
            (FillType::FrontGarden, _) => false,
            (_, LineRole::Front) => false,
            _ => true,
        };
        if !wanted || !line.drawn_by(info.building) {
            continue;
        }
        let kind = match (c.fill, line.role) {
            (FillType::ServiceYard, _) => PropKind::FenceSegment,
            (FillType::FrontGarden, _) => PropKind::HedgeSegment,
            _ if dense => PropKind::FenceSegment,
            _ => PropKind::HedgeSegment,
        };
        let Some((u, line_len)) = (line.b - line.a).dir_dist() else {
            continue;
        };
        // Parameter intervals of the boundary runs that lie on this line.
        let mut spans: Vec<(f32, f32)> = Vec::new();
        let mut inward = Vec2::ZERO;
        for run in &runs {
            let nearest = info
                .lines
                .iter()
                .enumerate()
                .map(|(i, l)| (i, point_segment_distance(run.mid(), l.a, l.b)))
                .filter(|&(_, d)| d <= 0.9)
                .min_by(|a, b| a.1.total_cmp(&b.1).then(a.0.cmp(&b.0)));
            let parallel = (run.b - run.a)
                .try_normalize()
                .map_or(false, |d| d.dot(u).abs() > 0.95);
            if nearest.map(|n| n.0) == Some(li) && parallel {
                let (s0, s1) = ((run.a - line.a).dot(u), (run.b - line.a).dot(u));
                spans.push((s0.min(s1).max(0.0), s0.max(s1).min(line_len)));
                inward = run.inward;
            }
        }
        spans.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut merged: Vec<(f32, f32)> = Vec::new();
        for s in spans {
            match merged.last_mut() {
                Some(l) if s.0 <= l.1 + 0.01 => l.1 = l.1.max(s.1),
                _ => merged.push(s),
            }
        }
        let len = kind.entry().size_m[0];
        for (s0, s1) in merged {
            let (a, b) = (
                line.a + u * s0 + inward * 0.3,
                line.a + u * s1 + inward * 0.3,
            );
            for (pa, pb) in lattice_pieces(a, b, len) {
                let mid = (pa + pb) * 0.5;
                if let (FillType::FrontGarden, Some(door)) = (c.fill, info.door) {
                    if (mid - door).dot(u).abs() < 1.5 {
                        continue;
                    }
                }
                if v.free_at(mid) {
                    c.put_segment(kind, pa, pb);
                }
            }
        }
    }
    // Furniture and trees.
    let area_seed = c.seed(v.pole_pos);
    match c.fill {
        FillType::Backyard => {
            if dense {
                if let Some((wall, out)) = info.rear_wall {
                    let p = wall + out * 1.05;
                    if c.fits(p, PropKind::AcUnit.clearance_radius()) {
                        c.put(PropKind::AcUnit, p, out, 1.0);
                    }
                }
            }
            if mix64(area_seed, 20) % 2 == 0
                && c.fits(v.pole_pos, PropKind::Planter.clearance_radius())
            {
                c.put(PropKind::Planter, v.pole_pos, info.front_dir, 1.0);
            }
            c.scatter_trees(5.0, 0.0, 2.0, 0.34, 2);
        }
        FillType::ServiceYard => {
            let wall = info.rear_wall;
            if let Some((wall, out)) = wall {
                let perp = vec2(-out.y, out.x);
                let ac = wall + out * 1.05;
                if c.fits(ac, PropKind::AcUnit.clearance_radius()) {
                    c.put(PropKind::AcUnit, ac, out, 1.0);
                }
                for side in [1.0f32, -1.0] {
                    let p = wall + out * 1.5 + perp * (side * 2.5);
                    if c.fits(p, PropKind::Bollard.clearance_radius()) {
                        c.put(PropKind::Bollard, p, out, 1.0);
                    }
                }
                if matches!(zone.kind, ZoneKind::Commercial | ZoneKind::Office) {
                    let p = wall + out * 2.0 + perp * -5.0;
                    if c.fits(p, PropKind::BikeRack.clearance_radius()) {
                        c.put(PropKind::BikeRack, p, out, 1.0);
                    }
                }
            }
            // Dumpsters at the rear line, one or two.
            if let Some(rear) = info.lines.iter().find(|l| l.role == LineRole::Rear) {
                let (ru, _) = (rear.b - rear.a).dir_dist().unwrap_or((ax, 0.0));
                let mid = (rear.a + rear.b) * 0.5;
                let toward_lot = info.front_dir;
                let want = 1 + (mix64(area_seed, 21) % 2) as usize;
                let mut placed = 0;
                for side in [-1.0f32, 1.0, -2.2, 2.2] {
                    if placed >= want {
                        break;
                    }
                    let p = mid + ru * (side * 3.0) + toward_lot * 1.6;
                    if c.fits(p, PropKind::Dumpster.clearance_radius()) {
                        c.put(PropKind::Dumpster, p, toward_lot, 1.0);
                        placed += 1;
                    }
                }
            }
        }
        FillType::FrontGarden => {
            if let (Some(door), true) = (
                info.door,
                matches!(zone.kind, ZoneKind::MixedUse | ZoneKind::Commercial),
            ) {
                for side in [1.0f32, -1.0] {
                    let p = door + info.front_dir * 1.0 + ax * (side * 1.2);
                    if c.fits(p, PropKind::Planter.clearance_radius()) {
                        c.put(PropKind::Planter, p, info.front_dir, 1.0);
                    }
                }
            }
        }
        _ => {}
    }
    let _ = ay;
}

fn point_segment_distance(p: Vec2, a: Vec2, b: Vec2) -> f32 {
    let ab = b - a;
    let l2 = ab.mag2();
    let t = if l2 <= 1e-9 {
        0.0
    } else {
        ((p - a).dot(ab) / l2).clamp(0.0, 1.0)
    };
    p.distance(a + ab * t)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map::infill::policy::{InfillDensity, InfillStyle};
    use crate::map::infill::voids::testkit::*;
    use crate::map::infill::voids::*;
    use crate::map::ZoneCell;
    use geom::vec2;
    use prototypes::{Density, ZoneKind};

    fn flat(_: Vec2) -> f32 {
        0.0
    }

    fn ctx<'a>(h: &'a dyn Fn(Vec2) -> f32) -> ComposeCtx<'a> {
        ComposeCtx {
            height: h,
            salt: 0,
            mode: None,
        }
    }

    fn green() -> InfillPolicy {
        InfillPolicy {
            style: InfillStyle::Green,
            density: InfillDensity::Normal,
        }
    }

    fn residential(_: Vec2) -> Option<ZoneKind> {
        Some(ZoneKind::Residential)
    }

    fn commercial(_: Vec2) -> Option<ZoneKind> {
        Some(ZoneKind::Commercial)
    }

    fn one_void(
        r: &Raster,
        runs: &[(Vec2, Vec2)],
        trees: &[ExistingTree],
        z: &dyn Fn(Vec2) -> Option<ZoneKind>,
    ) -> Void {
        let v = block_voids(&BlockVoidInput {
            block: block_key(),
            raster: r,
            curb_runs: runs,
            trees,
            zone_at: z,
        });
        assert_eq!(v.len(), 1);
        v.into_iter().next().unwrap()
    }

    /// 48 x 24 residential void with its curb along the west side, at world (100, 200).
    fn park_raster(min: Vec2, max: Vec2) -> Raster {
        let mut r = Raster::covering(vec2(1.0, 0.0), min, max, Cell::Free);
        r.mark_outside(&Polygon(vec![
            vec2(100.0, 200.0),
            vec2(148.0, 200.0),
            vec2(148.0, 224.0),
            vec2(100.0, 224.0),
        ]));
        r
    }

    const WEST_CURB: [(Vec2, Vec2); 1] = [(Vec2::new(100.0, 200.0), Vec2::new(100.0, 224.0))];

    fn park_void(r: &Raster, trees: &[ExistingTree]) -> Void {
        one_void(r, &WEST_CURB, trees, &residential)
    }

    fn far(l: &InfillLayout, x: f32) -> Vec<(PropKind, i32, i32)> {
        let mut v: Vec<_> = l
            .props
            .iter()
            .filter(|p| p.pos.x >= x)
            .map(|p| (p.kind, dm(p.pos.x), dm(p.pos.y)))
            .collect();
        v.sort();
        v
    }

    fn count(l: &InfillLayout, k: PropKind) -> usize {
        l.props.iter().filter(|p| p.kind == k).count()
    }

    #[test]
    fn decision_seed_is_position_only_and_dm_quantised() {
        let a = decision_seed(3, 1, 123.41, -77.07, 0);
        assert_eq!(a, decision_seed(3, 1, 123.4, -77.1, 0));
        assert_ne!(a, decision_seed(3, 1, 123.5, -77.1, 0));
        assert_ne!(a, decision_seed(4, 1, 123.4, -77.1, 0));
        assert_ne!(a, decision_seed(3, 2, 123.4, -77.1, 0));
        assert_ne!(a, decision_seed(3, 1, 123.4, -77.1, 1));
        // x and y are not interchangeable.
        assert_ne!(
            decision_seed(0, 0, 1.0, 2.0, 0),
            decision_seed(0, 0, 2.0, 1.0, 0)
        );
        // Chained from mix64 (not a fresh hasher): spot-check against the building blocks.
        let xy = (u64::from(dm(5.0) as u32) << 32) | u64::from(dm(6.0) as u32);
        let expect = common::mix64(common::mix64(xy, (7u64 << 8) | 2), 9);
        assert_eq!(decision_seed(7, 2, 5.0, 6.0, 9), expect);
    }

    #[test]
    fn budget_cap_is_per_hectare_with_a_floor_and_a_ceiling() {
        // Floor 80 holds up to 0.32 ha.
        assert_eq!(budget_cap(10_000), 250);
        assert_eq!(budget_cap(20_000), 400);
        assert_eq!(budget_cap(1_000_000), 400);
        assert_eq!(budget_cap(100), MIN_PROPS_PER_FILL);
        assert_eq!(budget_cap(6_400), 160);
        assert_eq!(budget_cap(3_200), 80);
    }

    fn prop(kind: PropKind, i: usize) -> PropPlacement {
        PropPlacement {
            kind,
            pos: vec3_of(i as f32 * 3.1, i as f32 * 1.7),
            dir: Vec3::new(1.0, 0.0, 0.0),
            scale: 1.0,
        }
    }

    fn vec3_of(x: f32, y: f32) -> Vec3 {
        Vec3::new(x, y, 0.0)
    }

    fn sample_props() -> Vec<PropPlacement> {
        // 6 trees, 8 hedges, 3 bins, 2 benches, interleaved by layer order.
        let mut v = Vec::new();
        let mut n = 0;
        for _ in 0..8 {
            v.push(prop(PropKind::HedgeSegment, n));
            n += 1;
        }
        for _ in 0..3 {
            v.push(prop(PropKind::LitterBin, n));
            n += 1;
        }
        for _ in 0..2 {
            v.push(prop(PropKind::Bench, n));
            n += 1;
        }
        for _ in 0..6 {
            v.push(prop(PropKind::SmallTree, n));
            n += 1;
        }
        v
    }

    fn kinds(v: &[PropPlacement], k: PropKind) -> usize {
        v.iter().filter(|p| p.kind == k).count()
    }

    #[test]
    fn thinning_drops_trees_first_by_rank() {
        let orig = sample_props();
        assert_eq!(orig.len(), 19);
        let mut v = orig.clone();
        thin_to_budget(&mut v, 15);
        assert_eq!(v.len(), 15);
        assert_eq!(kinds(&v, PropKind::SmallTree), 2);
        assert_eq!(kinds(&v, PropKind::HedgeSegment), 8);
        // The survivors are the two lowest-ranked trees.
        let mut trees: Vec<_> = orig
            .iter()
            .filter(|p| p.kind == PropKind::SmallTree)
            .collect();
        trees.sort_by_key(|p| thin_rank(p));
        for t in &trees[..2] {
            assert!(v.contains(t));
        }
        // Nothing is reordered.
        let kept: Vec<_> = orig.iter().filter(|p| v.contains(p)).copied().collect();
        assert_eq!(kept, v);
    }

    #[test]
    fn thinning_then_drops_every_second_hedge_then_optional_furniture() {
        // After the 6 trees (13 left), hedges 1, 3, ... go one at a time.
        let mut v = sample_props();
        thin_to_budget(&mut v, 11);
        assert_eq!(kinds(&v, PropKind::SmallTree), 0);
        assert_eq!(kinds(&v, PropKind::HedgeSegment), 6);
        assert_eq!(kinds(&v, PropKind::LitterBin), 3);
        let orig = sample_props();
        let hedges: Vec<_> = orig
            .iter()
            .filter(|p| p.kind == PropKind::HedgeSegment)
            .collect();
        assert!(!v.contains(hedges[1]) && !v.contains(hedges[3]));
        assert!(v.contains(hedges[0]) && v.contains(hedges[2]) && v.contains(hedges[4]));
        // Down to 7: all odd hedges gone (4), then optional furniture goes before benches.
        let mut v = sample_props();
        thin_to_budget(&mut v, 7);
        assert_eq!(kinds(&v, PropKind::HedgeSegment), 4);
        assert_eq!(kinds(&v, PropKind::LitterBin), 1);
        assert_eq!(kinds(&v, PropKind::Bench), 2);
        // Last resort: the tail is cut and the cap holds.
        let mut v = sample_props();
        thin_to_budget(&mut v, 3);
        assert_eq!(v.len(), 3);
        // Within budget: untouched.
        let mut v = sample_props();
        thin_to_budget(&mut v, 100);
        assert_eq!(v, sample_props());
    }

    #[test]
    fn develop_is_disabled_for_interior_cores() {
        let core = one_void(&rect_raster((0, 0), 25, 25), &[], &[], &residential);
        assert_eq!(develop_park(&core), Develop::NoStreetAccess);
        assert_eq!(develop_parking(&core), Develop::NoStreetAccess);
        let run = [(vec2(0.0, 0.0), vec2(0.0, 25.0))];
        let street = one_void(&rect_raster((0, 0), 25, 25), &run, &[], &residential);
        assert_eq!(develop_park(&street), Develop::Eligible);
        assert_eq!(develop_parking(&street), Develop::Eligible);
        let small = one_void(&rect_raster((0, 0), 15, 15), &run, &[], &residential);
        assert_eq!(develop_park(&small), Develop::TooSmall);
        assert_eq!(develop_parking(&small), Develop::Eligible);
        let tiny = one_void(&rect_raster((0, 0), 8, 8), &run, &[], &residential);
        assert_eq!(develop_parking(&tiny), Develop::TooSmall);
        let verge = verge_strip(vec2(0.0, 0.0), vec2(30.0, 0.0), vec2(0.0, 1.0)).unwrap();
        assert_eq!(develop_park(&verge), Develop::NotABlockVoid);
    }

    #[test]
    fn fill_selection_follows_style_mode_and_neighbours() {
        let run = [(vec2(0.0, 0.0), vec2(0.0, 30.0))];
        let res_street = one_void(&rect_raster((0, 0), 30, 30), &run, &[], &residential);
        let res_core = one_void(&rect_raster((0, 0), 30, 30), &[], &[], &residential);
        let com_street = one_void(&rect_raster((0, 0), 30, 30), &run, &[], &commercial);
        let urban = InfillPolicy {
            style: InfillStyle::Urban,
            density: InfillDensity::Normal,
        };
        let off = InfillPolicy {
            style: InfillStyle::Off,
            density: InfillDensity::Normal,
        };
        // Only one candidate is eligible in each case, so style weights cannot change it.
        assert_eq!(
            select_fill(&res_street, &green(), None, 0),
            Some(FillType::PocketPark)
        );
        assert_eq!(
            select_fill(&res_core, &green(), None, 0),
            Some(FillType::CommunityGarden)
        );
        assert_eq!(
            select_fill(&com_street, &urban, None, 0),
            Some(FillType::Plaza)
        );
        // Off style or Off mode: bare.
        assert_eq!(select_fill(&res_street, &off, None, 0), None);
        assert_eq!(
            select_fill(&res_street, &green(), Some(InfillMode::Off), 0),
            None
        );
        // Painted modes steer the choice.
        assert_eq!(
            select_fill(&res_street, &green(), Some(InfillMode::Plaza), 0),
            Some(FillType::Plaza)
        );
        assert_eq!(
            select_fill(&res_street, &green(), Some(InfillMode::Garden), 0),
            Some(FillType::CommunityGarden)
        );
        // A plaza needs the curb: a painted plaza on a core falls back to grass.
        assert_eq!(
            select_fill(&res_core, &green(), Some(InfillMode::Plaza), 0),
            Some(FillType::Verge)
        );
        // Small fill-class void: grass.
        let small = one_void(&rect_raster((0, 0), 8, 8), &run, &[], &residential);
        assert_eq!(
            select_fill(&small, &green(), None, 0),
            Some(FillType::Verge)
        );
        // Verges and slivers honour only Off.
        let sliver = one_void(&rect_raster((0, 0), 30, 2), &run, &[], &residential);
        assert_eq!(
            select_fill(&sliver, &green(), Some(InfillMode::Park), 0),
            Some(FillType::Verge)
        );
        assert_eq!(select_fill(&sliver, &off, None, 0), None);
    }

    #[test]
    fn park_layers_ground_edges_path_furniture_trees() {
        let r = park_raster(vec2(100.0, 200.0), vec2(148.0, 224.0));
        let v = park_void(&r, &[]);
        let h = flat;
        let l = compose(&v, &ctx(&h), &green());
        // Ground: grass covers the whole void; a path polygon lies on top.
        let grass: f32 = l
            .ground
            .iter()
            .filter(|(_, k)| *k == GroundKind::Grass)
            .map(|(p, _)| p.area().abs())
            .sum();
        assert!(
            (grass - v.area_m2 as f32).abs() < 1e-2,
            "{grass} vs {}",
            v.area_m2
        );
        assert!(l.ground.iter().any(|(_, k)| *k == GroundKind::Path));
        // Edges, furniture, trees.
        assert!(count(&l, PropKind::HedgeSegment) > 10);
        assert!(count(&l, PropKind::Bench) >= 1);
        assert!(count(&l, PropKind::LitterBin) >= 1);
        assert!(count(&l, PropKind::SmallTree) >= 6);
        // Everything is inside the void and respects its budget.
        assert!(l.props.len() <= budget_cap(v.area_m2));
        for p in &l.props {
            let q = vec2(p.pos.x, p.pos.y);
            assert!(
                q.x > 99.0 && q.x < 149.0 && q.y > 199.0 && q.y < 225.0,
                "{p:?}"
            );
            assert!((p.dir.mag() - 1.0).abs() < 1e-4, "{p:?}");
        }
        // Trees keep a 4 m edge clearance.
        for p in l.props.iter().filter(|p| p.kind == PropKind::SmallTree) {
            assert!(
                v.radius_at_pos(vec2(p.pos.x, p.pos.y)) >= 4.0 - 1e-3,
                "{p:?}"
            );
        }
        // The curb gap: no hedge piece across the entrance, and the path starts there.
        let gate = entrance_pos(&v).unwrap();
        assert!(gate.x < 101.5);
        assert!(l
            .props
            .iter()
            .filter(|p| p.kind == PropKind::HedgeSegment)
            .all(|p| vec2(p.pos.x - gate.x, p.pos.y - gate.y).mag() > 1.5));
        // No two non-segment props overlap their clearance discs.
        let solid: Vec<_> = l.props.iter().filter(|p| !p.kind.is_segment()).collect();
        for (i, a) in solid.iter().enumerate() {
            for b in &solid[i + 1..] {
                let d = vec2(a.pos.x - b.pos.x, a.pos.y - b.pos.y).mag();
                let min = a.kind.clearance_radius() + b.kind.clearance_radius();
                assert!(d >= min - 1e-3, "{a:?} {b:?} d={d}");
            }
        }
    }

    #[test]
    fn placements_are_byte_identical_across_runs() {
        let r = park_raster(vec2(100.0, 200.0), vec2(148.0, 224.0));
        let h = |p: Vec2| 0.05 * p.x - 0.02 * p.y;
        let a = compose(&park_void(&r, &[]), &ctx(&h), &green());
        let b = compose(&park_void(&r, &[]), &ctx(&h), &green());
        assert_eq!(format!("{a:?}"), format!("{b:?}"));
        assert_eq!(a, b);
        assert!(!a.props.is_empty());
    }

    #[test]
    fn far_end_is_unchanged_by_occupying_the_min_cell_end() {
        let r = park_raster(vec2(100.0, 200.0), vec2(148.0, 224.0));
        let h = flat;
        let base = compose(&park_void(&r, &[]), &ctx(&h), &green());
        // Occupy a block of cells at the min end (south-west corner area).
        let mut built = r.clone();
        for j in 0..6 {
            for i in 0..4 {
                built.set(i, j, Cell::Occupied);
            }
        }
        let after = compose(&park_void(&built, &[]), &ctx(&h), &green());
        assert_ne!(base, after);
        assert!(
            base.props.len() < budget_cap(1152),
            "test void must be under budget: {}",
            base.props.len()
        );
        let f0 = far(&base, 128.0);
        assert!(f0.len() > 8, "{}", f0.len());
        assert_eq!(f0, far(&after, 128.0));
    }

    #[test]
    fn far_end_is_unchanged_by_a_boundary_edit_that_moves_the_aabb() {
        let tight = park_raster(vec2(100.0, 200.0), vec2(148.0, 224.0));
        // The boundary edit grows the AABB at the min end (and beyond), same free cells.
        let wide = park_raster(vec2(86.3, 177.8), vec2(171.2, 260.4));
        assert_ne!((tight.off, tight.w, tight.h), (wide.off, wide.w, wide.h));
        let h = flat;
        let a = compose(&park_void(&tight, &[]), &ctx(&h), &green());
        let b = compose(&park_void(&wide, &[]), &ctx(&h), &green());
        assert_eq!(a, b);
        assert!(!a.props.is_empty());
        // A different VoidKey makes no difference either: it is a cache key, never a seed.
        let mut other = park_void(&wide, &[]);
        other.key = None;
        assert_eq!(compose(&other, &ctx(&h), &green()), a);
    }

    #[test]
    fn world_axis_decisions_do_not_depend_on_the_district_free_cell_scan() {
        // The salt is the only extra input of a seed: changing it reshuffles, same salt repeats.
        let r = park_raster(vec2(100.0, 200.0), vec2(148.0, 224.0));
        let v = park_void(&r, &[]);
        let h = flat;
        let a = compose(&v, &ctx(&h), &green());
        let salted = ComposeCtx {
            height: &h,
            salt: 5,
            mode: None,
        };
        let b = compose(&v, &salted, &green());
        assert_ne!(far(&a, 0.0), far(&b, 0.0));
        assert_eq!(b, compose(&v, &salted, &green()));
    }

    #[test]
    fn existing_trees_are_kept_and_not_overlapped() {
        let r = park_raster(vec2(100.0, 200.0), vec2(148.0, 224.0));
        let h = flat;
        let base = compose(&park_void(&r, &[]), &ctx(&h), &green());
        let planted = base
            .props
            .iter()
            .find(|p| p.kind == PropKind::SmallTree && p.pos.x > 115.0 && p.pos.x < 135.0)
            .unwrap();
        let tree = ExistingTree {
            pos: vec2(planted.pos.x + 0.5, planted.pos.y),
            size: 3.0,
        };
        let v = park_void(&r, &[tree]);
        assert_eq!(v.trees, vec![tree]);
        let l = compose(&v, &ctx(&h), &green());
        for p in &l.props {
            let d = vec2(p.pos.x - tree.pos.x, p.pos.y - tree.pos.y).mag();
            if p.kind == PropKind::SmallTree {
                assert!(
                    d >= 4.0 - 1e-3,
                    "grid tree within 4 m of an existing tree: {d}"
                );
            }
            if !p.kind.is_segment() {
                assert!(
                    d >= tree.radius() + p.kind.clearance_radius() - 1e-3,
                    "{p:?} d={d}"
                );
            }
        }
        // Grid trees far from the kept one are untouched.
        assert_eq!(far(&base, 140.0), far(&l, 140.0));
    }

    #[test]
    fn segment_props_follow_the_slope_with_pitch_in_dir() {
        let r = park_raster(vec2(100.0, 200.0), vec2(148.0, 224.0));
        let h = |p: Vec2| 0.1 * p.x;
        let l = compose(&park_void(&r, &[]), &ctx(&h), &green());
        let segs: Vec<_> = l.props.iter().filter(|p| p.kind.is_segment()).collect();
        assert!(segs.len() > 10);
        let mut uphill = 0;
        for s in &segs {
            assert!((s.dir.mag() - 1.0).abs() < 1e-4);
            // Mean of the end heights = height at the middle (linear terrain).
            assert!((s.pos.z - 0.1 * s.pos.x).abs() < 1e-3, "{s:?}");
            if s.dir.x.abs() > 0.5 {
                uphill += 1;
                assert!((s.dir.z / s.dir.x - 0.1).abs() < 1e-3, "{s:?}");
            } else {
                assert!(s.dir.z.abs() < 1e-3, "{s:?}");
            }
        }
        assert!(uphill > 3);
        // Ordinary props stand on the terrain and face horizontally (front = -y).
        for p in l.props.iter().filter(|p| !p.kind.is_segment()) {
            assert!((p.pos.z - 0.1 * p.pos.x).abs() < 1e-3);
            assert_eq!(p.dir.z, 0.0);
        }
    }

    #[test]
    fn compose_into_a_huge_void_respects_the_budget() {
        let mut r = Raster::covering(vec2(1.0, 0.0), vec2(0.0, 0.0), vec2(90.0, 90.0), Cell::Free);
        r.mark_outside(&Polygon::rect(90.0, 90.0));
        let v = one_void(&r, &[(vec2(0.0, 0.0), vec2(0.0, 90.0))], &[], &residential);
        let h = flat;
        let l = compose(&v, &ctx(&h), &green());
        assert!(
            l.props.len() <= budget_cap(v.area_m2),
            "{} > {}",
            l.props.len(),
            budget_cap(v.area_m2)
        );
        assert!(l.props.len() <= MAX_PROPS_PER_FILL);
        assert!(l.props.len() > 50);
        // Thinning started with trees: hedges of the whole perimeter are all there.
        let uncapped = 4 * 90 / 2;
        assert!(count(&l, PropKind::HedgeSegment) > uncapped / 2 - 10);
    }

    #[test]
    fn plaza_has_curb_bollards_and_tree_pits() {
        let mut r = Raster::covering(vec2(1.0, 0.0), vec2(0.0, 0.0), vec2(24.0, 24.0), Cell::Free);
        r.mark_outside(&Polygon::rect(24.0, 24.0));
        let run = [(vec2(0.0, 0.0), vec2(24.0, 0.0))]; // south curb
        let v = one_void(&r, &run, &[], &commercial);
        let urban = InfillPolicy {
            style: InfillStyle::Urban,
            density: InfillDensity::Normal,
        };
        let h = flat;
        let l = compose(&v, &ctx(&h), &urban);
        assert_eq!(select_fill(&v, &urban, None, 0), Some(FillType::Plaza));
        let bollards: Vec<_> = l
            .props
            .iter()
            .filter(|p| p.kind == PropKind::Bollard)
            .collect();
        assert!(bollards.len() >= 12, "{}", bollards.len());
        assert!(bollards.iter().all(|b| b.pos.y < 1.5));
        assert!(l
            .ground
            .iter()
            .all(|(_, k)| matches!(k, GroundKind::Paving | GroundKind::Soil)));
        assert!(count(&l, PropKind::Bench) >= 2);
        assert!(count(&l, PropKind::SmallTree) >= 1);
        assert!(
            l.ground.iter().any(|(_, k)| *k == GroundKind::Soil),
            "tree pits"
        );
        assert!(count(&l, PropKind::HedgeSegment) == 0);
    }

    #[test]
    fn community_garden_has_a_planter_grid_fence_and_one_bench() {
        let mut r = Raster::covering(vec2(1.0, 0.0), vec2(0.0, 0.0), vec2(24.0, 24.0), Cell::Free);
        r.mark_outside(&Polygon::rect(24.0, 24.0));
        let v = one_void(&r, &[], &[], &residential);
        let h = flat;
        let l = compose(&v, &ctx(&h), &green());
        assert_eq!(
            select_fill(&v, &green(), None, 0),
            Some(FillType::CommunityGarden)
        );
        assert!(
            count(&l, PropKind::Planter) >= 20,
            "{}",
            count(&l, PropKind::Planter)
        );
        assert_eq!(count(&l, PropKind::Bench), 1);
        assert!(count(&l, PropKind::FenceSegment) > 15);
        assert_eq!(count(&l, PropKind::SmallTree), 0);
        assert!(l.ground.iter().any(|(_, k)| *k == GroundKind::Soil));
    }

    #[test]
    fn verge_is_grass_only() {
        let v = verge_strip(vec2(100.0, 200.0), vec2(120.0, 200.0), vec2(0.0, 1.0)).unwrap();
        let h = flat;
        let l = compose(&v, &ctx(&h), &green());
        assert!(l.props.is_empty());
        assert!(!l.ground.is_empty() && l.ground.iter().all(|(_, k)| *k == GroundKind::Grass));
        let off = InfillPolicy {
            style: InfillStyle::Off,
            density: InfillDensity::Normal,
        };
        assert_eq!(compose(&v, &ctx(&h), &off), InfillLayout::default());
    }

    fn lot(
        bs: &[crate::map::BuildingID],
        center: Vec2,
        plus: Neighbour,
        minus: Neighbour,
        rear: Neighbour,
        zone: ZoneKind,
        density: Density,
    ) -> Vec<Void> {
        let fp = Polygon(vec![
            center + vec2(-6.0, -4.0),
            center + vec2(6.0, -4.0),
            center + vec2(6.0, 4.0),
            center + vec2(-6.0, 4.0),
        ]);
        lot_yards(&LotYardInput {
            building: bs[0],
            zone: ZoneCell {
                kind: zone,
                density,
            },
            center,
            front_dir: vec2(0.0, -1.0),
            width: 20.0,
            depth: 30.0,
            footprint: &fp,
            pavements: &[],
            door: Some(center + vec2(0.0, -10.0)),
            neighbour_plus: plus,
            neighbour_minus: minus,
            neighbour_rear: rear,
            trees: &[],
        })
    }

    fn back_yard(vs: &[Void]) -> &Void {
        vs.iter()
            .find(|v| matches!(&v.kind, VoidKind::Yard(i) if i.role == YardRole::Back))
            .unwrap()
    }

    fn front_yard(vs: &[Void]) -> &Void {
        vs.iter()
            .find(|v| matches!(&v.kind, VoidKind::Yard(i) if i.role == YardRole::Front))
            .unwrap()
    }

    /// Line pieces (fence/hedge) within 0.8 m of the vertical line `x`.
    fn along_x(l: &InfillLayout, x: f32) -> usize {
        l.props
            .iter()
            .filter(|p| p.kind.is_segment() && (p.pos.x - x).abs() < 0.8 && p.dir.x.abs() < 0.2)
            .count()
    }

    #[test]
    fn shared_side_line_is_drawn_once_by_the_lower_building() {
        let bs = building_ids(3);
        let (lo, hi) = (bs[0].min(bs[1]), bs[0].max(bs[1]));
        // Two lots side by side, shared line at x = 120 (a's +perp is +x, b's -perp is -x).
        let a = lot(
            &[lo],
            vec2(110.0, 215.0),
            Neighbour::Built(hi),
            Neighbour::Open,
            Neighbour::Open,
            ZoneKind::Residential,
            Density::Medium,
        );
        let b = lot(
            &[hi],
            vec2(130.0, 215.0),
            Neighbour::Open,
            Neighbour::Built(lo),
            Neighbour::Open,
            ZoneKind::Residential,
            Density::Medium,
        );
        let h = flat;
        let la = compose(back_yard(&a), &ctx(&h), &green());
        let lb = compose(back_yard(&b), &ctx(&h), &green());
        let shared_a = along_x(&la, 120.0);
        let shared_b = along_x(&lb, 120.0);
        assert!(shared_a >= 3, "lower id draws the shared line: {shared_a}");
        assert_eq!(shared_b, 0, "higher id must not draw it");
        // The open outer sides are always drawn.
        assert!(along_x(&la, 100.0) >= 3);
        assert!(along_x(&lb, 140.0) >= 3);
        // Swap the ids: now b draws it.
        let a2 = lot(
            &[hi],
            vec2(110.0, 215.0),
            Neighbour::Built(lo),
            Neighbour::Open,
            Neighbour::Open,
            ZoneKind::Residential,
            Density::Medium,
        );
        let la2 = compose(back_yard(&a2), &ctx(&h), &green());
        assert_eq!(along_x(&la2, 120.0), 0);
    }

    #[test]
    fn rear_line_between_bands_is_owned_by_the_lower_building() {
        let bs = building_ids(2);
        let (lo, hi) = (bs[0].min(bs[1]), bs[0].max(bs[1]));
        let h = flat;
        let rear_pieces = |me, other| {
            let v = lot(
                &[me],
                vec2(110.0, 215.0),
                Neighbour::Open,
                Neighbour::Open,
                Neighbour::Built(other),
                ZoneKind::Residential,
                Density::High,
            );
            let l = compose(back_yard(&v), &ctx(&h), &green());
            l.props
                .iter()
                .filter(|p| {
                    p.kind.is_segment() && (p.pos.y - 230.0).abs() < 0.8 && p.dir.y.abs() < 0.2
                })
                .count()
        };
        assert!(rear_pieces(lo, hi) >= 3);
        assert_eq!(rear_pieces(hi, lo), 0);
    }

    #[test]
    fn backyard_and_service_yard_compositions() {
        let bs = building_ids(3);
        let h = flat;
        // Residential backyard, medium density: grass, fence, <= 2 trees, <= 1 planter, ac unit.
        let r = lot(
            &bs,
            vec2(110.0, 215.0),
            Neighbour::Open,
            Neighbour::Open,
            Neighbour::Open,
            ZoneKind::Residential,
            Density::Medium,
        );
        let l = compose(back_yard(&r), &ctx(&h), &green());
        assert!(l.ground.iter().all(|(_, k)| *k == GroundKind::Grass));
        assert!(count(&l, PropKind::FenceSegment) + count(&l, PropKind::HedgeSegment) > 0);
        assert!(count(&l, PropKind::SmallTree) <= 2);
        assert!(count(&l, PropKind::Planter) <= 1);
        assert_eq!(count(&l, PropKind::AcUnit), 1);
        // Low density: no ac unit.
        let r = lot(
            &bs,
            vec2(110.0, 215.0),
            Neighbour::Open,
            Neighbour::Open,
            Neighbour::Open,
            ZoneKind::Residential,
            Density::Low,
        );
        let l = compose(back_yard(&r), &ctx(&h), &green());
        assert_eq!(count(&l, PropKind::AcUnit), 0);
        // Commercial back yard is a service yard.
        let c = lot(
            &bs,
            vec2(110.0, 215.0),
            Neighbour::Open,
            Neighbour::Open,
            Neighbour::Open,
            ZoneKind::Commercial,
            Density::Medium,
        );
        let l = compose(back_yard(&c), &ctx(&h), &green());
        assert!(l
            .ground
            .iter()
            .all(|(_, k)| matches!(k, GroundKind::Gravel | GroundKind::Paving)));
        assert!((1..=2).contains(&count(&l, PropKind::Dumpster)));
        assert_eq!(count(&l, PropKind::Bollard), 2);
        assert_eq!(count(&l, PropKind::BikeRack), 1);
        assert!(count(&l, PropKind::FenceSegment) > 3);
        assert_eq!(count(&l, PropKind::HedgeSegment), 0);
        // Industrial: no bike rack.
        let i = lot(
            &bs,
            vec2(110.0, 215.0),
            Neighbour::Open,
            Neighbour::Open,
            Neighbour::Open,
            ZoneKind::Industrial,
            Density::Medium,
        );
        let l = compose(back_yard(&i), &ctx(&h), &green());
        assert_eq!(count(&l, PropKind::BikeRack), 0);
    }

    #[test]
    fn front_garden_is_grass_with_hedge_for_residential_and_paving_for_mixed_use() {
        let bs = building_ids(3);
        let h = flat;
        let r = lot(
            &bs,
            vec2(110.0, 215.0),
            Neighbour::Open,
            Neighbour::Open,
            Neighbour::Open,
            ZoneKind::Residential,
            Density::Low,
        );
        let l = compose(front_yard(&r), &ctx(&h), &green());
        assert!(l.ground.iter().all(|(_, k)| *k == GroundKind::Grass));
        assert!(count(&l, PropKind::HedgeSegment) >= 3);
        assert_eq!(count(&l, PropKind::Planter), 0);
        let m = lot(
            &bs,
            vec2(110.0, 215.0),
            Neighbour::Open,
            Neighbour::Open,
            Neighbour::Open,
            ZoneKind::MixedUse,
            Density::Medium,
        );
        let l = compose(front_yard(&m), &ctx(&h), &green());
        assert!(l.ground.iter().all(|(_, k)| *k == GroundKind::Paving));
        assert_eq!(
            count(&l, PropKind::Planter),
            2,
            "planter pair at the door path"
        );
    }

    #[test]
    fn yards_honour_only_off_in_the_policy() {
        let bs = building_ids(3);
        let h = flat;
        let r = lot(
            &bs,
            vec2(110.0, 215.0),
            Neighbour::Open,
            Neighbour::Open,
            Neighbour::Open,
            ZoneKind::Residential,
            Density::Low,
        );
        let by = back_yard(&r);
        let plaza = ComposeCtx {
            height: &h,
            salt: 0,
            mode: Some(InfillMode::Plaza),
        };
        // A painted plaza does not turn a yard into one.
        assert_eq!(
            compose(by, &plaza, &green()),
            compose(by, &ctx(&h), &green())
        );
        let off = ComposeCtx {
            height: &h,
            salt: 0,
            mode: Some(InfillMode::Off),
        };
        assert_eq!(compose(by, &off, &green()), InfillLayout::default());
        assert_eq!(select_fill(by, &green(), None, 0), Some(FillType::Backyard));
    }
}
