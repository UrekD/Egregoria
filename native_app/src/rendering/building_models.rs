//! The generated building models (`assets/models/buildings`) that stand in for zoned lots.
//!
//! The choice is render-side only: the simulation keeps its lot, shell, door and grade, and a
//! model is drawn inside the footprint the simulation already reserved. The index is built once
//! from `manifest.tsv`, which lists each model's zone, density and footprint.
use crate::rendering::service_mesh::instance_dir;
use common::FastMap;
use geom::{LinearColor, Segment, Vec2, Vec3, AABB3, OBB};
use prototypes::{try_prototype, GrowableCompanyID, GrowableZoneKind};
use simulation::map::{
    Building, BuildingID, BuildingKind, CanonicalPosition, Density, RemovedProps,
    SubscriberChunkID, ZoneKind,
};
use slotmapd::Key;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, OnceLock};

const MANIFEST: &str = include_str!("../../../assets/models/buildings/manifest.tsv");

/// A model fits a footprint it matches to this much, in meters.
const FIT_EPSILON_M: f32 = 0.01;
const TERRACE_FIT_EPSILON_M: f32 = 0.001;

/// How far a model may be shrunk to fit the ground the simulation graded for it. The shell is
/// inset from the lot by the terrain, so the largest models only fit by a few percent.
pub const PROFILED_MIN_SCALE: f32 = 0.85;

/// Walls are darkened like the shell's own when the site is abandoned.
const ABANDONED_TINT: f32 = 0.34;

#[derive(Debug, Clone, Default, PartialEq)]
pub struct BuildingModel {
    /// Under `assets/models`: the `.noprops.glb` when the model has one.
    pub file: String,
    /// Along the frontage, then away from the street, in meters.
    pub width: f32,
    pub depth: f32,
    pub height: f32,
    /// The procedural style tag (`style` column: brick / industrial / modern / postwar /
    /// traditional), `None` for a hand-made model or a row without the column. The frontage
    /// roads choose which style to prefer among fitting candidates.
    pub style: Option<String>,
    /// The `row` column: `mid` or `end` for the pieces of a row house, `None` otherwise.
    pub row: Option<String>,
    /// The `open_side` column (`-x` / `+x`) of a row end: which side has no neighbour.
    pub open_side: Option<String>,
    /// The `frontages` column: the street sides a corner model faces (`-y`, `+x`), empty for a
    /// model with one frontage.
    pub frontages: Vec<String>,
}

impl BuildingModel {
    /// The manifest name, which a re-sync keeps: `office_high` for
    /// `buildings/office_high.noprops.glb`.
    pub fn name(&self) -> &str {
        let file = self.file.strip_prefix("buildings/").unwrap_or(&self.file);
        file.strip_suffix(".noprops.glb")
            .or_else(|| file.strip_suffix(".glb"))
            .unwrap_or(file)
    }

    /// The file with the props baked in, which is `file` itself for a model without a
    /// `.noprops.glb`.
    pub fn baked_file(&self) -> String {
        format!("buildings/{}.glb", self.name())
    }

    /// True for a model a single lot may take. A row piece or a corner model fronts several
    /// lots or two streets: only the corner and row detection of MODELS-10b may place one, and
    /// the generic single-lot pick stays out of their way until it exists.
    pub fn is_single_lot(&self) -> bool {
        self.row.is_none() && self.frontages.is_empty()
    }
}

#[derive(Debug, Default)]
pub struct BuildingModels {
    models: Vec<BuildingModel>,
    cells: BTreeMap<(ZoneKind, u8), Vec<usize>>,
    styles: BTreeSet<String>,
    /// Models whose file did not load: their lots keep the simulation's massing.
    failed: Vec<AtomicBool>,
}

fn zone_kind(name: &str) -> Option<ZoneKind> {
    Some(match name {
        "residential" => ZoneKind::Residential,
        "commercial" => ZoneKind::Commercial,
        "industrial" => ZoneKind::Industrial,
        "office" => ZoneKind::Office,
        "mixed_use" => ZoneKind::MixedUse,
        _ => return None,
    })
}

fn density(name: &str) -> Option<Density> {
    Some(match name {
        "low" => Density::Low,
        "medium" => Density::Medium,
        "high" => Density::High,
        _ => return None,
    })
}

/// SplitMix64's finalizer: the same lot gets the same model in every session and every build.
pub(crate) fn mix(key: u64) -> u64 {
    let mut bits = key.wrapping_add(0x9e37_79b9_7f4a_7c15);
    bits = (bits ^ (bits >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    bits = (bits ^ (bits >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    bits ^ (bits >> 31)
}

/// How often a lot whose frontage tiles exactly draws a terrace: a terrace appears when
/// `mix(building id) % TERRACE_EVERY == 0`. A third of the tiling lots keeps the cities varied;
/// the share is a decision, change it deliberately.
pub const TERRACE_EVERY: u64 = 3;

/// Salts keeping the terrace's tiling pick, its style family and its unit variants apart from
/// the frequency check's, so one hash does not decide them all alike.
const TERRACE_TILING_SALT: u64 = 0x7465_7272_6163_65;
const TERRACE_FAMILY_SALT: u64 = 0x6661_6d69_6c79;
const TERRACE_UNIT_SALT: u64 = 0x756e_6974;

/// How far past a road's own half width its centre line may run from a lot edge and still
/// touch it: the curb gap between the lot line and the asphalt.
pub(super) const EDGE_TOUCH_MARGIN_M: f32 = 1.5;

pub(super) fn road_reach(width: f32) -> f32 {
    width * 0.5 + EDGE_TOUCH_MARGIN_M
}

/// How much of a lot edge a road segment must run ALONG to touch it — the overlap of their
/// projections, at least this many metres or this share of the edge, whichever is smaller: a
/// parallel road that stops short of the lot, even with its end near a corner, fronts nothing.
const EDGE_MIN_RUN_M: f32 = 4.0;
const EDGE_RUN_SHARE: f32 = 0.3;

/// How parallel a road's segment must run to a lot edge (as a cosine) to touch it: the corner's
/// two streets run along their edges, not across them, and a road crossing an edge at an angle
/// touches none.
const EDGE_PARALLEL_DOT: f32 = 0.7;

/// A road near a lot for the site pick: its key (the deterministic order), its width and its
/// centre line, z ignored.
#[cfg(test)]
#[derive(Debug, Clone, Copy)]
pub struct RoadProbe<'a> {
    pub id: u64,
    pub width: f32,
    pub points: &'a [Vec3],
}

/// What the roads around a lot say about it.
#[derive(Debug, Default, PartialEq)]
pub struct SiteInfo {
    /// The roads touching the frontage edge (corners[0]..corners[1]), sorted by key: the
    /// block's front roads, whose mix keys the block's style.
    pub front_roads: Vec<u64>,
    /// The corner facing as the two OBB edge indices `(primary, secondary)` the corner
    /// model's `-Y` and `+X` frontages land on, when two different roads touch two adjacent
    /// edges and no single road accounts for both. Edges run corners[0]..corners[1] (the
    /// frontage), corners[1]..corners[2], corners[2]..corners[3], corners[3]..corners[0].
    pub corner: Option<(usize, usize)>,
}

/// The outward normal of an OBB edge, edges numbered corners[0]..corners[1] round.
fn edge_normal(lot: &OBB, edge: usize) -> Option<Vec2> {
    let a = lot.corners[edge];
    let b = lot.corners[(edge + 1) % 4];
    let normal = (a + b) * 0.5 - lot.center();
    normal.try_normalize()
}

/// A centre-line segment with its position in the original polyline. Gaps in the
/// sequence break a frontage run when the spatial query leaves out distant segments.
#[derive(Clone, Copy)]
pub(super) struct FrontageSegment {
    pub road: u64,
    pub index: usize,
    pub reach: f32,
    pub line: Segment,
}

/// Clip a parallel segment to the strip alongside an edge and project that part onto it.
fn edge_overlap(
    segment: FrontageSegment,
    edge: Segment,
    along: Vec2,
    length: f32,
) -> Option<(f32, f32, bool, bool)> {
    let delta = segment.line.vec();
    if along.dot(delta.try_normalize()?).abs() < EDGE_PARALLEL_DOT {
        return None;
    }
    let perpendicular = along.rotated_by(Vec2::Y);
    let offset = segment.line.src - edge.src;
    let x = offset.dot(along);
    let dx = delta.dot(along);
    let mut lo: f32 = 0.0;
    let mut hi: f32 = 1.0;
    for (from, span, min, max) in [
        (x, dx, 0.0, length),
        (
            offset.dot(perpendicular),
            delta.dot(perpendicular),
            -segment.reach,
            segment.reach,
        ),
    ] {
        if span.abs() <= f32::EPSILON {
            if !(min..=max).contains(&from) {
                return None;
            }
        } else {
            let a = (min - from) / span;
            let b = (max - from) / span;
            lo = lo.max(a.min(b));
            hi = hi.min(a.max(b));
        }
    }
    if lo > hi {
        return None;
    }
    let a = x + dx * lo;
    let b = x + dx * hi;
    Some((a.min(b), a.max(b), lo == 0.0, hi == 1.0))
}

fn touches(segments: impl Iterator<Item = FrontageSegment>, edge: Segment) -> bool {
    let edge_vec = edge.vec();
    let Some(along) = edge_vec.try_normalize() else {
        return false;
    };
    let length = edge_vec.mag();
    let min_run = EDGE_MIN_RUN_M.min(length * EDGE_RUN_SHARE);
    let mut previous: Option<(usize, f32, f32)> = None;
    for segment in segments {
        let Some((mut lo, mut hi, joins_start, joins_end)) =
            edge_overlap(segment, edge, along, length)
        else {
            // A repeated sample at the join does not interrupt the run.
            if segment.line.src == segment.line.dst {
                if let Some((index, lo, hi)) =
                    previous.filter(|(index, _, _)| *index + 1 == segment.index)
                {
                    previous = Some((index + 1, lo, hi));
                }
            } else {
                previous = None;
            }
            continue;
        };
        if joins_start {
            if let Some((index, prior_lo, prior_hi)) = previous {
                if index + 1 == segment.index {
                    lo = lo.min(prior_lo);
                    hi = hi.max(prior_hi);
                }
            }
        }
        if hi - lo >= min_run {
            return true;
        }
        previous = joins_end.then_some((segment.index, lo, hi));
    }
    false
}

#[cfg(test)]
fn site_info(lot: &OBB, probes: &[RoadProbe<'_>]) -> SiteInfo {
    let mut segments: Vec<_> = probes
        .iter()
        .flat_map(|probe| {
            probe
                .points
                .windows(2)
                .enumerate()
                .map(|(index, pair)| FrontageSegment {
                    road: probe.id,
                    index,
                    reach: road_reach(probe.width),
                    line: Segment::new(pair[0].xy(), pair[1].xy()),
                })
        })
        .collect();
    segments.sort_by_key(|segment| (segment.road, segment.index));
    site_info_from_segments(lot, &segments)
}

/// Describe a lot's frontage from centre-line segments ordered by road and polyline index.
pub(super) fn site_info_from_segments(lot: &OBB, segments: &[FrontageSegment]) -> SiteInfo {
    let edges = lot.segments();
    let mut touched: [BTreeSet<u64>; 4] = Default::default();
    for (index, edge) in edges.into_iter().enumerate() {
        for road in segments.chunk_by(|a, b| a.road == b.road) {
            if touches(road.iter().copied(), edge) {
                touched[index].insert(road[0].road);
            }
        }
    }
    let front_roads = touched[0].iter().copied().collect();
    // A corner lot: the corner model's frontages (`-y`, `+x`) cover an edge and the next one
    // round it, so the facing is a consecutive edge pair. The pair must involve the frontage
    // edge (0): a lot whose frontage lost its road to a road edit is not a corner even when
    // its back and side edges touch roads — the corner model would then face the back corner
    // while the sim door faces edge 0. The lot's own frontage edge comes first, so a lot
    // fronting its street keeps the street as the primary frontage; the side street takes
    // `-Y` only where that is the single quarter turn the frontages allow.
    let corner = [(0, 1), (3, 0)].into_iter().find(|&(primary, secondary)| {
        let front = &touched[primary];
        let side = &touched[secondary];
        if front.is_empty() || side.is_empty() {
            return false;
        }
        front.iter().any(|road| !side.contains(road))
            || side.iter().any(|road| !front.contains(road))
    });
    SiteInfo {
        front_roads,
        corner,
    }
}

/// The corner model's direction on the lot: its `-Y` on the primary edge's outward normal,
/// its `+X` on the secondary one — the normal turned a quarter turn counter-clockwise is the
/// model's +X, which lands it on the edge after the primary one, matching `frontages: -y, +x`.
fn corner_dir(lot: &OBB, corner: (usize, usize)) -> Option<Vec3> {
    let normal = edge_normal(lot, corner.0)?;
    Some(normal.rotated_by(Vec2::Y).z0())
}

/// One unit of a terrace: the model, and how far along the frontage (`+X` of the drawn
/// direction) its centre stands from the lot's centre.
#[derive(Debug, Clone, Copy, PartialEq)]
struct TerraceUnit {
    model: usize,
    lateral: f32,
}

/// The compositions of `target` into the given parts, every ordering of each multiset, so the
/// tilings can be sorted into one deterministic order.
fn compose(target: u32, widths: &[u32], current: &mut Vec<u32>, out: &mut Vec<Vec<u32>>) {
    if target == 0 {
        out.push(current.clone());
        return;
    }
    for &width in widths {
        if width <= target {
            current.push(width);
            compose(target - width, widths, current, out);
            current.pop();
        }
    }
}

impl BuildingModels {
    /// The models of the repository's manifest, indexed on first use.
    pub fn get() -> &'static Self {
        static MODELS: OnceLock<BuildingModels> = OnceLock::new();
        MODELS.get_or_init(|| {
            Self::parse(MANIFEST).unwrap_or_else(|error| {
                log::error!("building model manifest: {error}");
                Self::default()
            })
        })
    }

    /// Tab separated `name zone density width depth height sha256 noprops_sha256` lines, with
    /// the optional trailing columns `style row open_side frontages` of the MODELS-10 assets;
    /// `#` starts a comment. The checksums belong to `scripts/sync_building_models.py`, which
    /// keeps the files in sync with the Blender output; they are only checked for being present.
    /// The noprops one is `-` for a model without a `.noprops.glb`, whose props are baked into
    /// it: the unbaked variant is the one drawn, its props instanced by `building_props`. An
    /// optional column is `-` when the model has no value for it, and a line stops at the last
    /// column it has: the old 8-field lines still parse.
    pub fn parse(manifest: &str) -> Result<Self, String> {
        let mut index = Self::default();
        for (number, line) in manifest.lines().enumerate() {
            if line.trim().is_empty() || line.starts_with('#') {
                continue;
            }
            let at = |what: &str| format!("line {}: {what}", number + 1);
            let fields: Vec<_> = line.split('\t').collect();
            if !(8..=12).contains(&fields.len()) {
                return Err(at("expected 8 to 12 fields"));
            }
            let [name, zone, dens, width, depth, height, sha, noprops] = fields[..8] else {
                unreachable!("the field count was just checked")
            };
            // The optional trailing columns, in order, `-` or absent for no value.
            let rest = &fields[8..];
            let column = |at: usize| {
                rest.get(at)
                    .copied()
                    .map(str::to_owned)
                    .filter(|value| !value.is_empty() && value != "-")
            };
            let is_sha =
                |sha: &str| sha.len() == 64 && sha.bytes().all(|byte| byte.is_ascii_hexdigit());
            if !is_sha(sha) {
                return Err(at("sha256 is not 64 hex digits"));
            }
            if noprops != "-" && !is_sha(noprops) {
                return Err(at("noprops sha256 is neither 64 hex digits nor -"));
            }
            let zone = zone_kind(zone).ok_or_else(|| at("unknown zone"))?;
            let dens = density(dens).ok_or_else(|| at("unknown density"))?;
            let size = |value: &str| {
                value
                    .parse::<f32>()
                    .ok()
                    .filter(|size| size.is_finite() && *size > 0.0)
                    .ok_or_else(|| at("size is not a positive number"))
            };
            let style = column(0);
            let row = column(1);
            if let Some(row) = &row {
                if row != "mid" && row != "end" {
                    return Err(at("row is neither mid nor end"));
                }
            }
            let open_side = column(2);
            if open_side.is_some() && row.is_none() {
                return Err(at("open_side without a row"));
            }
            if let Some(side) = &open_side {
                if side != "-x" && side != "+x" {
                    return Err(at("open_side is neither -x nor +x"));
                }
            }
            let frontages: Vec<String> = column(3)
                .map(|list| list.split(',').map(str::to_owned).collect())
                .unwrap_or_default();
            for side in &frontages {
                if !matches!(side.as_str(), "-x" | "+x" | "-y" | "+y") {
                    return Err(at("frontage is not a side (-x, +x, -y, +y)"));
                }
            }
            index
                .cells
                .entry((zone, dens.ordinal()))
                .or_default()
                .push(index.models.len());
            index.styles.extend(style.iter().cloned());
            index.failed.push(AtomicBool::new(false));
            index.models.push(BuildingModel {
                file: if noprops == "-" {
                    format!("buildings/{name}.glb")
                } else {
                    format!("buildings/{name}.noprops.glb")
                },
                width: size(width)?,
                depth: size(depth)?,
                height: size(height)?,
                style,
                row,
                open_side,
                frontages,
            });
        }
        Ok(index)
    }

    pub fn model(&self, index: usize) -> &BuildingModel {
        &self.models[index]
    }

    pub fn models(&self) -> &[BuildingModel] {
        &self.models
    }

    /// Records that a model's file did not load. True the first time, so the caller logs once.
    pub fn mark_failed(&self, index: usize) -> bool {
        self.failed
            .get(index)
            .is_some_and(|failed| !failed.swap(true, Ordering::Relaxed))
    }

    pub fn is_failed(&self, index: usize) -> bool {
        self.failed
            .get(index)
            .is_some_and(|failed| failed.load(Ordering::Relaxed))
    }

    /// The model for a `width` (frontage) by `depth` footprint of this zone. A model fits when
    /// it is no larger than the footprint, or shrinks uniformly to it by no more than
    /// `min_scale` (1 for no shrinking). Of the models that fit, the one covering the most
    /// ground wins, then the one closest to the footprint's proportions; models of that same
    /// footprint are told apart by `key`.
    pub fn select(
        &self,
        zone: ZoneKind,
        density: Density,
        width: f32,
        depth: f32,
        min_scale: f32,
        key: u64,
    ) -> Option<Choice> {
        // Row pieces and corner models stay out: the corner and terrace picks of MODELS-10b
        // draw them, and a plain lot keeps drawing the plain models.
        self.pick(zone, density, width, depth, min_scale, key, None, |model| {
            model.is_single_lot()
        })
    }

    /// One palette for every frontage key, shared across zone and density cells.
    fn block_style(&self, front_roads: &[u64]) -> Option<&str> {
        if front_roads.is_empty() || self.styles.is_empty() {
            return None;
        }
        let key = front_roads.iter().fold(mix(0), |key, road| mix(key ^ road));
        self.styles
            .iter()
            .nth((key % self.styles.len() as u64) as usize)
            .map(String::as_str)
    }

    /// The corner model of a corner lot: the models of the cell that front two streets
    /// (`frontages`), picked by the same footprint ranking as [`select`], narrowed to the
    /// block's style when any candidate wears it.
    fn select_corner(
        &self,
        zone: ZoneKind,
        density: Density,
        width: f32,
        depth: f32,
        min_scale: f32,
        key: u64,
        style: Option<&str>,
    ) -> Option<Choice> {
        self.pick(
            zone,
            density,
            width,
            depth,
            min_scale,
            key,
            style,
            |model| !model.frontages.is_empty(),
        )
    }

    /// Of the candidates of the (zone, density) cell [`wanted`] accepts and (when `style` is
    /// given) wearing, the one fitting `width` by `depth` best; a style no candidate wears
    /// leaves the pick unconstrained, so hand-made buildings without a style keep drawing.
    fn pick(
        &self,
        zone: ZoneKind,
        density: Density,
        width: f32,
        depth: f32,
        min_scale: f32,
        key: u64,
        style: Option<&str>,
        wanted: impl Fn(&BuildingModel) -> bool,
    ) -> Option<Choice> {
        let scale_of = |model: &BuildingModel| {
            let fit = |room: f32, size: f32| {
                if size <= room + FIT_EPSILON_M {
                    1.0
                } else {
                    room / size
                }
            };
            fit(width, model.width).min(fit(depth, model.depth))
        };
        let eligible = self
            .cells
            .get(&(zone, density.ordinal()))?
            .iter()
            .copied()
            .filter(|&index| {
                let model = &self.models[index];
                wanted(model) && scale_of(model) >= min_scale
            });
        let wears_style = |index: usize| self.models[index].style.as_deref() == style;
        let prefer_style = style.is_some() && eligible.clone().any(wears_style);
        let candidates = eligible.filter(|&index| !prefer_style || wears_style(index));
        let proportion = (width / depth).ln();
        let rank = |model: &BuildingModel| {
            let scale = scale_of(model);
            (
                model.width * model.depth * scale * scale,
                -((model.width / model.depth).ln() - proportion).abs(),
            )
        };
        let best = candidates
            .clone()
            .map(|index| &self.models[index])
            .max_by(|a, b| {
                let (a, b) = (rank(a), rank(b));
                a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1))
            })?;
        let same: Vec<_> = candidates
            .filter(|&index| {
                let model = &self.models[index];
                model.width == best.width && model.depth == best.depth
            })
            .collect();
        Some(Choice {
            index: same[(mix(key) % same.len() as u64) as usize],
            scale: scale_of(best),
        })
    }

    /// The row units of a terrace tiling one lot's frontage, or None when the lot does not
    /// terrace: a residential medium lot whose frontage tiles exactly by the row widths the
    /// cell's pieces come in, and only every `TERRACE_EVERY`-th one, so the cities keep their
    /// variety. The units are end (open side outward) + mids + end of one style family, at the
    /// largest depth the pieces come in that the lot is deep enough for.
    fn terrace(
        &self,
        zone: ZoneKind,
        density: Density,
        lot: &OBB,
        key: u64,
        style: Option<&str>,
    ) -> Option<Vec<TerraceUnit>> {
        if zone != ZoneKind::Residential || density != Density::Medium {
            return None;
        }
        if mix(key) % TERRACE_EVERY != 0 {
            return None;
        }
        let [front, lot_depth] = lot.axis().map(Vec2::mag);
        if !(front.is_finite() && lot_depth.is_finite()) || front < 12.0 || front > 64.0 {
            return None;
        }
        let target = front.round() as u32;
        if front - target as f32 > 0.15 || target as f32 > front + TERRACE_FIT_EPSILON_M {
            return None;
        }
        // Group the pieces by family, then depth and width. A complete size supplies the
        // middle and both handed ends, so every composition can use matching pieces.
        #[derive(Default)]
        struct Roles {
            mids: Vec<usize>,
            neg: Vec<usize>,
            pos: Vec<usize>,
        }
        let mut families = BTreeMap::<Option<&str>, BTreeMap<(u32, u32), Roles>>::new();
        for &index in self.cells.get(&(zone, density.ordinal()))? {
            let model = &self.models[index];
            let Some(row) = &model.row else { continue };
            let (width, depth) = (model.width.round(), model.depth.round());
            if width < 1.0
                || (model.width - width).abs() > FIT_EPSILON_M
                || (model.depth - depth).abs() > FIT_EPSILON_M
                || model.depth > lot_depth + TERRACE_FIT_EPSILON_M
            {
                continue;
            }
            let roles = families
                .entry(model.style.as_deref())
                .or_default()
                .entry((depth as u32, width as u32))
                .or_default();
            match (row.as_str(), model.open_side.as_deref()) {
                ("mid", _) => roles.mids.push(index),
                ("end", Some("-x")) => roles.neg.push(index),
                ("end", Some("+x")) => roles.pos.push(index),
                _ => {}
            }
        }
        let preferred = style.and_then(|style| families.remove(&Some(style)));
        let mut alternatives: Vec<_> = families.into_values().collect();
        if !alternatives.is_empty() {
            let start = (mix(key ^ TERRACE_FAMILY_SALT) % alternatives.len() as u64) as usize;
            alternatives.rotate_left(start);
        }
        for sizes in preferred.into_iter().chain(alternatives) {
            let mut by_depth: BTreeMap<u32, Vec<u32>> = BTreeMap::new();
            for (&(depth, width), roles) in &sizes {
                if !roles.mids.is_empty() && !roles.neg.is_empty() && !roles.pos.is_empty() {
                    by_depth.entry(depth).or_default().push(width);
                }
            }
            for (depth, widths) in by_depth.into_iter().rev() {
                let mut tilings = Vec::new();
                compose(target, &widths, &mut Vec::new(), &mut tilings);
                tilings.retain(|tiling| tiling.len() >= 2);
                if tilings.is_empty() {
                    continue;
                }
                let start = (mix(key ^ TERRACE_TILING_SALT) % tilings.len() as u64) as usize;
                tilings.rotate_left(start);
                for tiling in tilings {
                    let mut units: Vec<_> = tiling
                        .iter()
                        .enumerate()
                        .map(|(position, &width)| {
                            let roles = &sizes[&(depth, width)];
                            let (variants, salt) = match position {
                                0 => (&roles.neg, TERRACE_UNIT_SALT),
                                position if position + 1 == tiling.len() => {
                                    (&roles.pos, TERRACE_UNIT_SALT + 1)
                                }
                                _ => (&roles.mids, TERRACE_UNIT_SALT + 2 + position as u64),
                            };
                            let model =
                                variants[(mix(key ^ salt) % variants.len() as u64) as usize];
                            TerraceUnit {
                                model,
                                lateral: 0.0,
                            }
                        })
                        .collect();
                    let width: f32 = units.iter().map(|unit| self.models[unit.model].width).sum();
                    if width > front + TERRACE_FIT_EPSILON_M {
                        continue;
                    }
                    let mut edge = -width * 0.5;
                    for unit in &mut units {
                        let width = self.models[unit.model].width;
                        unit.lateral = edge + width * 0.5;
                        edge += width;
                    }
                    return Some(units);
                }
            }
        }
        None
    }
}

/// A model chosen for a footprint, and how much it is shrunk to fit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Choice {
    pub index: usize,
    pub scale: f32,
}

/// Where and how to draw a model for a building.
#[derive(Debug, Clone, Copy)]
pub struct Placement {
    pub model: usize,
    pub pos: Vec3,
    /// The model's +X along the frontage; its length is the uniform scale the model is drawn at.
    pub dir: Vec3,
    pub tint: LinearColor,
    /// The simulation's own shell stays under the model: its walkway and retaining skirts.
    pub keeps_ground: bool,
}

/// Picking metadata from the file actually loaded for rendering.
#[derive(Clone, Copy, Default)]
pub(crate) struct RenderedModel {
    pub baked: bool,
    pub pick_bounds: Option<AABB3>,
}

/// A placement whose mesh loaded during chunk staging.
#[derive(Clone, Copy)]
pub(crate) struct RenderedPlacement {
    pub placement: Placement,
    pub model: RenderedModel,
}

pub(crate) struct RenderedSite {
    pub placements: Vec<RenderedPlacement>,
    pub prop_key: Arc<str>,
}

impl RenderedSite {
    /// Commit the layout only after every model loaded. The empty layout uses the shell.
    pub(crate) fn load(
        models: &BuildingModels,
        placements: Vec<Placement>,
        mut load_model: impl FnMut(usize) -> Option<RenderedModel>,
    ) -> Option<Self> {
        if placements.is_empty() {
            return None;
        }
        let placements = placements
            .into_iter()
            .map(|placement| {
                let model = load_model(placement.model)?;
                Some(RenderedPlacement { placement, model })
            })
            .collect::<Option<Vec<_>>>()?;
        let prop_key = match placements.as_slice() {
            [unit] => models.model(unit.placement.model).name().into(),
            units => {
                // Use manifest names so adding models or reordering the index preserves removals.
                let key = units.iter().fold(0, |key, unit| {
                    let name = models.model(unit.placement.model).name();
                    mix(key ^ crate::rendering::building_props::name_hash(name))
                });
                format!("terrace-{key:016x}").into()
            }
        };
        Some(Self {
            placements,
            prop_key,
        })
    }
}

pub(crate) type ChunkBuildingSites = FastMap<BuildingID, RenderedSite>;

/// Promoted placements, shared with hit-testing for the lifetime of a displayed frame.
#[derive(Default, Clone)]
pub(crate) struct RenderedBuildingSites(Arc<FastMap<SubscriberChunkID, Arc<ChunkBuildingSites>>>);

impl RenderedBuildingSites {
    pub(crate) fn replace(&mut self, chunk: SubscriberChunkID, sites: Arc<ChunkBuildingSites>) {
        if sites.is_empty() {
            if self.0.contains_key(&chunk) {
                Arc::make_mut(&mut self.0).remove(&chunk);
            }
        } else if !self
            .0
            .get(&chunk)
            .is_some_and(|old| Arc::ptr_eq(old, &sites))
        {
            Arc::make_mut(&mut self.0).insert(chunk, sites);
        }
    }

    pub(crate) fn get(&self, building: &Building) -> Option<&RenderedSite> {
        let chunk = SubscriberChunkID::new(building.canonical_position());
        self.0.get(&chunk)?.get(&building.id)
    }

    pub(crate) fn removed_count(&self, building: &Building, removed: &RemovedProps) -> usize {
        self.get(building)
            .map_or(0, |site| removed.count(building.id, &site.prop_key))
    }
}

/// The direction that turns a model's +X along `footprint`'s first axis with its street side
/// (-Y) towards `door`. Without a door, the footprint's first axis alone.
pub fn dir_towards(footprint: &OBB, door: Vec2) -> Option<Vec3> {
    let across = footprint.axis()[0].try_normalize()?;
    let outward = door - footprint.center();
    let street_side = Vec2::new(0.0, -1.0).rotated_by(across);
    let across = if street_side.dot(outward) < 0.0 {
        -across
    } else {
        across
    };
    Some(across.z0())
}

/// Ground width and depth measured along a model's +X and +Y axes.
fn ground_dimensions(ground: &OBB, along: Vec2) -> [f32; 2] {
    let [a, b] = ground.axis();
    let across = along.rotated_by(Vec2::Y);
    [
        a.dot(along).abs() + b.dot(along).abs(),
        a.dot(across).abs() + b.dot(across).abs(),
    ]
}

/// Where a model smaller than `ground` stands on it: on the street edge, as near the door as
/// the ground's width allows, so its entrance meets the simulation's walkway.
fn seated(ground: &OBB, dir: Vec3, door: Vec2, model: &BuildingModel, scale: f32) -> Vec2 {
    let along = dir.xy();
    let [width, depth] = ground_dimensions(ground, along);
    let street = Vec2::new(0.0, -1.0).rotated_by(along);
    let slack = ((width - model.width * scale) * 0.5).max(0.0);
    let lateral = (door - ground.center()).dot(along).clamp(-slack, slack);
    let forward = ((depth - model.depth * scale) * 0.5).max(0.0);
    ground.center() + street * forward + along * lateral
}

/// A building's model. A lot the simulation reserves as a plain rectangle takes the model of
/// the largest footprint that fits it, facing the street like the services do. A grown, profiled
/// site takes the model that fits the ground its shell was graded for: the lot is larger, and
/// the shell, door and walkway stay the simulation's. The plain pick, without the site: the
/// map draws its lots with [`placements_on_site`], which the roads around them shape.
pub fn placement(models: &BuildingModels, building: &Building) -> Option<Placement> {
    place(models, building, None)
        .and_then(|placed| placed.into_iter().next_back())
        .filter(|placed| {
            !models.is_failed(placed.model) && placed.pos.is_finite() && placed.dir.is_finite()
        })
}

/// The instances a building draws on its site, from what its roads say about it
/// the corner model of a corner lot, the row units of a terrace tiling its
/// frontage, or the single model of the plain pick — narrowed to the block's style when the
/// front roads wear one.
pub fn placements_on_site(
    models: &BuildingModels,
    building: &Building,
    site: &SiteInfo,
) -> Vec<Placement> {
    place(models, building, Some(site))
        .filter(|placements| {
            placements.iter().all(|placed| {
                !models.is_failed(placed.model) && placed.pos.is_finite() && placed.dir.is_finite()
            })
        })
        .unwrap_or_default()
}

fn place(
    models: &BuildingModels,
    building: &Building,
    site: Option<&SiteInfo>,
) -> Option<Vec<Placement>> {
    let key = building.id.data().as_ffi();
    // The ground the model is drawn on, the door's side of it, the base height and the frame
    // it is drawn in: a profiled site the shell the simulation froze for it, a plain lot the
    // lot itself facing its street like the services do.
    let (zone, density, ground, base_z, min_scale, door, tint, keeps_ground, dir) =
        if let Some(site) = building.development() {
            let fit = site.frozen_shell.as_ref()?.fit();
            let ground = fit.footprint();
            // A save can carry anything: `seated` would panic on a NaN and the instance would
            // vanish into one.
            if !(fit.door().is_finite()
                && fit.base_z().is_finite()
                && ground.corners.iter().all(|corner| corner.is_finite()))
            {
                return None;
            }
            let abandoned = matches!(
                site.site,
                simulation::map::GrowableSiteState::Abandoned { .. }
            );
            let tint = if abandoned {
                LinearColor::new(ABANDONED_TINT, ABANDONED_TINT, ABANDONED_TINT, 1.0)
            } else {
                LinearColor::WHITE
            };
            (
                site.zone.kind,
                site.zone.density,
                ground,
                fit.base_z(),
                PROFILED_MIN_SCALE,
                fit.door().xy(),
                tint,
                true,
                dir_towards(&ground, fit.door().xy())?,
            )
        } else {
            let (zone, density) = match building.kind {
                BuildingKind::House => (ZoneKind::Residential, Density::Low),
                BuildingKind::GoodsCompany(id) => {
                    let growable =
                        try_prototype(GrowableCompanyID::from(id)).filter(|p| p.growable)?;
                    let zone = match growable.chain_key().zone_kind {
                        GrowableZoneKind::Pure(kind) => kind,
                        GrowableZoneKind::MixedUse => ZoneKind::MixedUse,
                    };
                    (zone, growable.density)
                }
                _ => return None,
            };
            if !(building.height.is_finite()
                && building.obb.corners.iter().all(|corner| corner.is_finite()))
            {
                return None;
            }
            (
                zone,
                density,
                building.obb,
                building.height,
                1.0,
                building.door_pos.xy(),
                LinearColor::WHITE,
                false,
                instance_dir(&building.obb)?,
            )
        };
    let [width, depth] = ground.axis().map(Vec2::mag);
    let style = site.and_then(|site| models.block_style(&site.front_roads));
    // The corner lot: two streets on two lot edges draw the corner model, its `-Y` on the
    // primary frontage and its `+X` on the secondary one.
    if let Some(corner) = site.and_then(|site| site.corner) {
        let dir = corner_dir(&building.obb, corner)?;
        let [corner_width, corner_depth] = ground_dimensions(&ground, dir.xy());
        if let Some(chosen) = models.select_corner(
            zone,
            density,
            corner_width,
            corner_depth,
            min_scale,
            key,
            style,
        ) {
            let pos = if keeps_ground {
                seated(&ground, dir, door, models.model(chosen.index), chosen.scale)
            } else {
                ground.center()
            };
            return Some(vec![Placement {
                model: chosen.index,
                pos: pos.z(base_z),
                dir: dir * chosen.scale,
                tint,
                keeps_ground,
            }]);
        }
    }
    // The terrace: a residential medium lot whose drawn frontage tiles exactly draws a row of
    // end + mid + end units instead of the single model. On a profiled site the row tiles the
    // shell ground the simulation froze for it — the inset is respected, so no unit footprint
    // overhangs it — and stands on that ground's street edge at scale 1, which fits by
    // construction and so respects the minimum scale.
    if site.is_some() {
        if let Some(units) = models.terrace(zone, density, &ground, key, style) {
            let across = dir_towards(&ground, door)?.xy();
            let street = Vec2::new(0.0, -1.0).rotated_by(across);
            let [_, ground_depth] = ground.axis().map(Vec2::mag);
            return Some(
                units
                    .into_iter()
                    .map(|unit| {
                        let model = models.model(unit.model);
                        let forward = ((ground_depth - model.depth) * 0.5).max(0.0);
                        Placement {
                            model: unit.model,
                            pos: (ground.center() + across * unit.lateral + street * forward)
                                .z(base_z),
                            dir: across.z0(),
                            tint,
                            keeps_ground,
                        }
                    })
                    .collect(),
            );
        }
    }
    // The plain single-model pick, narrowed to the block's style when it has one.
    let chosen = models.pick(
        zone,
        density,
        width,
        depth,
        min_scale,
        key,
        style,
        |model| model.is_single_lot(),
    )?;
    let pos = if keeps_ground {
        seated(&ground, dir, door, models.model(chosen.index), chosen.scale)
    } else {
        ground.center()
    };
    Some(vec![Placement {
        model: chosen.index,
        pos: pos.z(base_z),
        dir: dir * chosen.scale,
        tint,
        keeps_ground,
    }])
}

#[cfg(test)]
pub(crate) mod tests {
    #[test]
    fn a_model_knows_its_manifest_name_and_its_baked_file() {
        let unbaked = BuildingModel {
            file: "buildings/office_high.noprops.glb".into(),
            width: 1.0,
            depth: 1.0,
            height: 1.0,
            ..Default::default()
        };
        assert_eq!(unbaked.name(), "office_high");
        assert_eq!(unbaked.baked_file(), "buildings/office_high.glb");
        let baked = BuildingModel {
            file: "buildings/park_small.glb".into(),
            ..unbaked
        };
        assert_eq!(baked.name(), "park_small");
        assert_eq!(baked.baked_file(), baked.file);
    }

    use super::*;
    use geom::{vec2, vec3};
    use std::collections::BTreeMap;

    const FIXTURE: &str = "\
# name\tzone\tdensity\twidth_m\tdepth_m\theight_m\tsha256
low_12\tresidential\tlow\t12\t12\t8
low_16\tresidential\tlow\t16\t16\t9
low_20_a\tresidential\tlow\t20\t20\t10
low_20_b\tresidential\tlow\t20\t20\t11
low_20_c\tresidential\tlow\t20\t20\t12
low_16x24\tresidential\tlow\t16\t24\t10
low_24x16\tresidential\tlow\t24\t16\t10
shop\tcommercial\tlow\t20\t20\t7
tower\toffice\thigh\t30\t30\t40
";

    const SHA: &str = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";

    /// `FIXTURE` rows end in the checksum column.
    fn with_sha(rows: &str) -> String {
        rows.lines()
            .map(|row| {
                if row.starts_with('#') || row.is_empty() {
                    format!("{row}\n")
                } else {
                    format!("{row}\t{SHA}\t-\n")
                }
            })
            .collect()
    }

    fn fixture() -> BuildingModels {
        BuildingModels::parse(&with_sha(FIXTURE)).unwrap()
    }

    fn pick(models: &BuildingModels, w: f32, d: f32, key: u64) -> Option<&str> {
        models
            .select(ZoneKind::Residential, Density::Low, w, d, 1.0, key)
            .map(|choice| models.model(choice.index).file.as_str())
    }

    #[test]
    fn the_repository_manifest_indexes_every_model_file() {
        let models = BuildingModels::parse(MANIFEST).unwrap();
        // Every row of the manifest `scripts/sync_building_models.py` writes is a model.
        let rows = MANIFEST
            .lines()
            .filter(|row| !row.is_empty() && !row.starts_with('#'))
            .count();
        assert_eq!(models.models().len(), rows);
        assert!(rows > 0);
        let assets = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../assets/models");
        for model in models.models() {
            assert!(assets.join(&model.file).is_file(), "{}", model.file);
        }
    }

    #[test]
    fn a_model_with_an_unbaked_variant_is_drawn_from_it() {
        let models = BuildingModels::parse(&format!(
            "baked\tresidential\tlow\t12\t12\t8\t{SHA}\t-\nyard\tresidential\tlow\t12\t12\t8\t{SHA}\t{SHA}\n"
        ))
        .unwrap();
        let files: Vec<_> = models.models().iter().map(|m| m.file.as_str()).collect();
        assert_eq!(files, ["buildings/baked.glb", "buildings/yard.noprops.glb"]);
    }

    #[test]
    fn a_malformed_manifest_names_the_line() {
        for (text, error) in [
            (
                "a\tresidential\tlow\t1\t1\t1",
                "line 1: expected 8 to 12 fields",
            ),
            (
                "a\toffice\thigh\t1\t1\t1\tSHA",
                "line 1: expected 8 to 12 fields",
            ),
            (
                "a\toffice\thigh\t1\t1\t1\tSHA\t-\tm\tmid\t-x\t-y\t+\textra",
                "line 1: expected 8 to 12 fields",
            ),
            ("\na\tgarden\tlow\t1\t1\t1\tSHA\t-", "line 2: unknown zone"),
            (
                "a\toffice\tdense\t1\t1\t1\tSHA\t-",
                "line 1: unknown density",
            ),
            (
                "a\toffice\thigh\t0\t1\t1\tSHA\t-",
                "line 1: size is not a positive number",
            ),
            (
                "a\toffice\thigh\tx\t1\t1\tSHA\t-",
                "line 1: size is not a positive number",
            ),
            (
                "a\toffice\thigh\t1\t1\t1\tSHA\tabc",
                "line 1: noprops sha256 is neither 64 hex digits nor -",
            ),
            (
                "a\toffice\thigh\t1\t1\t1\tabc\t-",
                "line 1: sha256 is not 64 hex digits",
            ),
        ] {
            let text = text.replace("SHA", SHA);
            assert_eq!(BuildingModels::parse(&text).unwrap_err(), error);
        }
    }

    /// The optional `style row open_side frontages` columns of the MODELS-10 assets: a line
    /// carries them up to the last one it has a value for, `-` for a gap, and the old 8-field
    /// lines still parse.
    #[test]
    fn the_optional_columns_parse() {
        let models = BuildingModels::parse(&format!(
            "plain\tresidential\tlow\t12\t12\t8\t{SHA}\t-\n\
             styled\tresidential\tlow\t12\t12\t8\t{SHA}\t-\tmodern\n\
             mid\tresidential\tmedium\t6\t20\t9\t{SHA}\t-\ttraditional\tmid\n\
             end\tresidential\tmedium\t6\t20\t9\t{SHA}\t-\tbrick\tend\t-x\n\
             corner\tcommercial\tlow\t20\t20\t9\t{SHA}\t-\tpostwar\t-\t-\t-y,+x\n"
        ))
        .unwrap();
        let none = (None, None, None, Vec::<String>::new());
        let [plain, styled, mid, end, corner] = &models.models()[..5] else {
            unreachable!("the manifest above has five rows")
        };
        let columns = |model: &BuildingModel| {
            (
                model.style.clone(),
                model.row.clone(),
                model.open_side.clone(),
                model.frontages.clone(),
            )
        };
        assert_eq!(columns(plain), none);
        assert!(plain.is_single_lot());
        assert_eq!(
            columns(styled),
            (Some("modern".to_owned()), None, None, vec![])
        );
        assert!(styled.is_single_lot());
        assert_eq!(
            columns(mid),
            (
                Some("traditional".to_owned()),
                Some("mid".to_owned()),
                None,
                vec![]
            )
        );
        assert!(!mid.is_single_lot());
        assert_eq!(
            columns(end),
            (
                Some("brick".to_owned()),
                Some("end".to_owned()),
                Some("-x".to_owned()),
                vec![]
            )
        );
        assert!(!end.is_single_lot());
        assert_eq!(
            columns(corner),
            (
                Some("postwar".to_owned()),
                None,
                None,
                vec!["-y".to_owned(), "+x".to_owned()]
            )
        );
        assert!(!corner.is_single_lot());
    }

    #[test]
    fn the_optional_columns_are_checked() {
        for (text, error) in [
            (
                "a\tresidential\tlow\t1\t1\t1\tSHA\t-\tmodern\tside",
                "line 1: row is neither mid nor end",
            ),
            (
                "a\tresidential\tlow\t1\t1\t1\tSHA\t-\t-\t-\t-x",
                "line 1: open_side without a row",
            ),
            (
                "a\tresidential\tlow\t1\t1\t1\tSHA\t-\t-\tend\t+z",
                "line 1: open_side is neither -x nor +x",
            ),
            (
                "a\tresidential\tlow\t1\t1\t1\tSHA\t-\t-\t-\t-\t-y,+z",
                "line 1: frontage is not a side (-x, +x, -y, +y)",
            ),
        ] {
            let text = text.replace("SHA", SHA);
            assert_eq!(BuildingModels::parse(&text).unwrap_err(), error);
        }
    }

    /// Row pieces and corner models are indexed, but the generic single-lot pick must not draw
    /// them: they need the corner and row detection of MODELS-10b.
    #[test]
    fn row_and_corner_models_stay_out_of_the_single_lot_pick() {
        let models = BuildingModels::parse(&format!(
            "plain\tresidential\tlow\t16\t16\t9\t{SHA}\t-\n\
             mid\tresidential\tlow\t8\t20\t9\t{SHA}\t-\ttraditional\tmid\n\
             end\tresidential\tlow\t8\t20\t9\t{SHA}\t-\ttraditional\tend\t-x\n\
             corner\tresidential\tlow\t20\t20\t9\t{SHA}\t-\ttraditional\t-\t-\t-y,+x\n"
        ))
        .unwrap();
        assert_eq!(models.models().len(), 4);
        let pick = |w: f32, d: f32| {
            models
                .select(ZoneKind::Residential, Density::Low, w, d, 1.0, 0)
                .map(|choice| models.model(choice.index).name().to_owned())
        };
        // The 16 m lot takes the plain model, not the bigger corner one.
        assert_eq!(pick(16.0, 16.0).as_deref(), Some("plain"));
        // A narrow lot that only the row pieces would fit stays undrawn until MODELS-10b.
        assert_eq!(pick(8.0, 20.0), None);
        // A cell of nothing but corner models picks nothing.
        let corners = BuildingModels::parse(&format!(
            "corner\tresidential\tlow\t20\t20\t9\t{SHA}\t-\ttraditional\t-\t-\t-y,+x\n"
        ))
        .unwrap();
        assert!(corners
            .select(ZoneKind::Residential, Density::Low, 20.0, 20.0, 1.0, 0)
            .is_none());
    }

    /// Pinned before the MODELS-10a sync brought in the row, row-end and corner models: the
    /// generic single-lot pick draws exactly the models it drew before the sync, for the same
    /// building id. A change here is a change of every city's skyline.
    #[test]
    fn the_row_and_corner_sync_leaves_the_single_lot_picks_alike() {
        let models = BuildingModels::get();
        let pick = |zone, density, width, depth, min_scale, key| {
            models
                .select(zone, density, width, depth, min_scale, key)
                .map(|choice| models.model(choice.index).name().to_owned())
        };
        let (r, c, o, i, m) = (
            ZoneKind::Residential,
            ZoneKind::Commercial,
            ZoneKind::Office,
            ZoneKind::Industrial,
            ZoneKind::MixedUse,
        );
        assert_eq!(
            [0, 1, 2, 3].map(|key| pick(r, Density::Low, 16.0, 16.0, 1.0, key)),
            [
                Some("residential_low_16x16_s015".to_owned()),
                Some("residential_low_16x16_s001".to_owned()),
                Some("residential_low_16x16_s014".to_owned()),
                Some("residential_low_16x16_s013".to_owned()),
            ]
        );
        assert_eq!(
            [0, 1, 2, 5].map(|key| pick(r, Density::Low, 20.0, 20.0, 1.0, key)),
            [
                Some("residential_low_20x20_s015".to_owned()),
                Some("residential_low_20x20_s008".to_owned()),
                Some("residential_low_20x20_s001".to_owned()),
                Some("residential_low_20x20_s004".to_owned()),
            ]
        );
        assert_eq!(
            [4, 9].map(|key| pick(r, Density::Low, 30.0, 30.0, 1.0, key)),
            [
                Some("residential_low_20x20_s010".to_owned()),
                Some("residential_low_20x20_s007".to_owned()),
            ]
        );
        assert_eq!(
            [3, 7].map(|key| pick(r, Density::Medium, 20.0, 20.0, PROFILED_MIN_SCALE, key)),
            [
                Some("residential_medium_20x20_s008".to_owned()),
                Some("residential_medium_20x20_s008".to_owned()),
            ]
        );
        assert_eq!(
            [0, 2, 6].map(|key| pick(c, Density::Low, 20.0, 20.0, 1.0, key)),
            [
                Some("commercial_low_20x20_s004".to_owned()),
                Some("commercial_low".to_owned()),
                Some("commercial_low_20x20_s001".to_owned()),
            ]
        );
        assert_eq!(
            [1, 8].map(|key| pick(c, Density::High, 30.0, 30.0, 1.0, key)),
            [
                Some("commercial_high_v2".to_owned()),
                Some("commercial_high".to_owned()),
            ]
        );
        assert_eq!(
            [2, 11].map(|key| pick(o, Density::High, 30.0, 30.0, 1.0, key)),
            [
                Some("office_high".to_owned()),
                Some("office_high_v2".to_owned()),
            ]
        );
        assert_eq!(
            [0, 3].map(|key| pick(i, Density::Low, 20.0, 20.0, 1.0, key)),
            [
                Some("industrial_low_v2".to_owned()),
                Some("industrial_low_v2".to_owned()),
            ]
        );
        assert_eq!(
            [1, 4].map(|key| pick(m, Density::Medium, 20.0, 20.0, 1.0, key)),
            [
                Some("mixed_use_v2".to_owned()),
                Some("mixed_use".to_owned()),
            ]
        );
        assert_eq!(
            [5, 13].map(|key| pick(r, Density::High, 18.0, 18.0, PROFILED_MIN_SCALE, key)),
            [
                Some("residential_high_20x18_s002".to_owned()),
                Some("residential_high_20x18_s007".to_owned()),
            ]
        );
        // The new 6-8 m wide row pieces would fit a narrow lot; they must not leak into it.
        for key in 0..3u64 {
            assert_eq!(pick(r, Density::Medium, 8.0, 20.0, 1.0, key), None);
        }
    }

    #[test]
    fn the_largest_footprint_that_fits_wins() {
        let models = fixture();
        assert_eq!(pick(&models, 17.0, 17.0, 0), Some("buildings/low_16.glb"));
        assert_eq!(pick(&models, 12.0, 12.0, 0), Some("buildings/low_12.glb"));
        assert_eq!(
            pick(&models, 100.0, 100.0, 0).map(|f| f.contains("low_20")),
            Some(true)
        );
        // A hair under the footprint is the same lot, a visible amount is not.
        assert_eq!(pick(&models, 15.995, 16.0, 0), Some("buildings/low_16.glb"));
        assert_eq!(pick(&models, 15.9, 16.0, 0), Some("buildings/low_12.glb"));
    }

    #[test]
    fn a_footprint_never_exceeds_the_lot_in_either_axis() {
        let models = fixture();
        // 16x24 has the larger area than 16x16 but the lot is only 20 deep.
        assert_eq!(pick(&models, 16.0, 20.0, 0), Some("buildings/low_16.glb"));
        assert_eq!(
            pick(&models, 16.0, 24.0, 0),
            Some("buildings/low_16x24.glb")
        );
        assert_eq!(
            pick(&models, 24.0, 16.0, 0),
            Some("buildings/low_24x16.glb")
        );
        assert_eq!(pick(&models, 11.9, 40.0, 0), None);
        assert_eq!(pick(&models, 40.0, 11.9, 0), None);
    }

    #[test]
    fn a_model_shrinks_to_fit_by_no_more_than_the_minimum_scale() {
        let models = fixture();
        let scaled = |w: f32, d: f32, min: f32| {
            models
                .select(ZoneKind::Residential, Density::Low, w, d, min, 0)
                .map(|choice| (models.model(choice.index).width, choice.scale))
        };
        // The 20 m models shrink to 0.9 for an 18 m footprint, when that is allowed...
        let (width, scale) = scaled(18.0, 18.0, 0.85).unwrap();
        assert_eq!(width, 20.0);
        assert!((scale - 0.9).abs() < 1e-6);
        // ...and the 16 m model at full size otherwise.
        assert_eq!(scaled(18.0, 18.0, 1.0), Some((16.0, 1.0)));
        // 0.85 of 20 m is 17 m: 17.1 shrinks, 16.9 does not.
        assert!(scaled(17.1, 17.1, 0.85).unwrap().0 == 20.0);
        assert_eq!(scaled(16.9, 16.9, 0.85), Some((16.0, 1.0)));
        // The tighter axis sets the scale of both.
        let (width, scale) = scaled(20.0, 18.0, 0.85).unwrap();
        assert_eq!(width, 20.0);
        assert!((scale - 0.9).abs() < 1e-6);
        // A model that fits is never scaled up.
        assert_eq!(
            scaled(100.0, 100.0, 0.85).map(|(_, scale)| scale),
            Some(1.0)
        );
    }

    #[test]
    fn equal_areas_prefer_the_lot_proportions() {
        let models = BuildingModels::parse(&with_sha(
            "wide\tresidential\tlow\t24\t16\t10\ntall\tresidential\tlow\t16\t24\t10\n",
        ))
        .unwrap();
        // Same area: the footprint closer to the lot's proportions wins, whatever the order.
        assert_eq!(pick(&models, 30.0, 26.0, 0), Some("buildings/wide.glb"));
        assert_eq!(pick(&models, 26.0, 30.0, 0), Some("buildings/tall.glb"));
        assert_eq!(pick(&models, 24.0, 24.0, 0).is_some(), true);
    }

    #[test]
    fn zone_and_density_select_the_set() {
        let models = fixture();
        let office = |zone, density| {
            models
                .select(zone, density, 50.0, 50.0, 1.0, 0)
                .map(|choice| choice.index)
        };
        assert!(office(ZoneKind::Office, Density::High).is_some());
        assert!(office(ZoneKind::Office, Density::Low).is_none());
        assert!(office(ZoneKind::Industrial, Density::Low).is_none());
        assert_eq!(
            models
                .model(office(ZoneKind::Commercial, Density::Low).unwrap())
                .file,
            "buildings/shop.glb"
        );
        assert!(models
            .select(ZoneKind::Office, Density::High, 29.9, 30.0, 1.0, 0)
            .is_none());
    }

    #[test]
    fn the_key_picks_the_variant_deterministically() {
        let models = fixture();
        let chosen: Vec<_> = (0..64)
            .map(|key| pick(&models, 20.0, 20.0, key).unwrap().to_string())
            .collect();
        let again: Vec<_> = (0..64)
            .map(|key| pick(&models, 20.0, 20.0, key).unwrap().to_string())
            .collect();
        assert_eq!(chosen, again);
        // Every variant of the footprint is used, and nothing else.
        let mut used: Vec<_> = chosen.clone();
        used.sort();
        used.dedup();
        assert_eq!(
            used,
            [
                "buildings/low_20_a.glb",
                "buildings/low_20_b.glb",
                "buildings/low_20_c.glb"
            ]
        );
        // A different index built from the same text agrees.
        let other = fixture();
        assert_eq!(pick(&other, 20.0, 20.0, 7), pick(&models, 20.0, 20.0, 7));
        // Pinned, so a change of the hash (and every city's skyline) is a decision.
        assert_eq!(
            [0, 1, 2, 3, 4, 5].map(|key| pick(&models, 20.0, 20.0, key).unwrap().to_string()),
            [
                "buildings/low_20_b.glb",
                "buildings/low_20_c.glb",
                "buildings/low_20_b.glb",
                "buildings/low_20_a.glb",
                "buildings/low_20_b.glb",
                "buildings/low_20_c.glb",
            ]
        );
    }

    #[test]
    fn neighbouring_keys_do_not_all_pick_alike() {
        let models = BuildingModels::parse(MANIFEST).unwrap();
        let picks: std::collections::BTreeSet<_> = (0..200u64)
            .filter_map(|id| {
                models
                    .select(
                        ZoneKind::Residential,
                        Density::Low,
                        16.0,
                        16.0,
                        1.0,
                        id << 32 | 1,
                    )
                    .map(|choice| choice.index)
            })
            .collect();
        assert!(picks.len() >= 8, "{} variants of 16", picks.len());
    }

    #[test]
    fn the_street_side_faces_the_door() {
        // The footprint's first axis runs along the frontage, but which way is the street
        // is the door's: the model turns by half a turn when the door is on the other side.
        for turn in [0.0_f32, 0.7, 2.0, -1.3, 3.0] {
            let facing = Vec2::new(turn.cos(), turn.sin());
            for side in [-1.0, 1.0] {
                let centre = vec2(40.0, -10.0);
                // 14 m deep along `facing`, 18 m of frontage across it.
                let lot = OBB::new(centre, facing, 14.0, 18.0);
                let door = centre + facing * side * 7.0;
                let dir = dir_towards(&lot, door).unwrap();
                let street_side = Vec2::new(0.0, -1.0).rotated_by(dir.xy());
                assert!(
                    street_side.distance(facing * side) < 1e-4,
                    "turn {turn} side {side}: -Y maps to {street_side:?}"
                );
                assert_eq!(dir.z, 0.0);
                // +X stays along the frontage.
                assert!(dir.xy().dot(facing.perpendicular()).abs() > 0.999);
            }
        }
    }

    fn init() {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
    }

    #[test]
    fn a_legacy_house_takes_the_model_of_its_lot() {
        use common::saveload::{Bincode, Encoder};
        use scenarios::builders::{fill_houses, grid_city};
        use scenarios::ScenarioCtx;
        use simulation::SimulationOptions;

        init();
        let mut fixture = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        grid_city(&mut fixture, vec2(700.0, 700.0), 3, 3, 160.0);
        let homes = fill_houses(&mut fixture, 8);
        assert!(!homes.is_empty());
        let models = BuildingModels::get();
        let map = fixture.sim.map();
        for home in homes {
            let house = map.get(home).unwrap();
            let [width, depth] = house.obb.axis().map(Vec2::mag);
            let placed = placement(models, house).unwrap_or_else(|| {
                panic!("no model for a {width} x {depth} lot");
            });
            let model = models.model(placed.model);
            assert!(model.width <= width + 0.01 && model.depth <= depth + 0.01);
            assert_eq!(placed.pos, house.obb.center().z(house.height));
            // The model's -Y, its street side, faces the door whatever way the lot is turned.
            let street_side = Vec2::new(0.0, -1.0).rotated_by(placed.dir.xy().normalize());
            let outward = house.door_pos.xy() - house.obb.center();
            assert!(
                street_side.dot(outward) > 0.0,
                "{street_side:?} vs {outward:?} for {:?}",
                house.obb.corners
            );
            assert!((placed.dir.mag() - 1.0).abs() < 1e-6);
            assert!(!placed.keeps_ground);
            assert_eq!(<[f32; 4]>::from(placed.tint), [1.0; 4]);
            // The choice belongs to the building: asking again, or after a save and load, agrees.
            let reloaded: Building = Bincode::decode(&Bincode::encode(house).unwrap()).unwrap();
            for building in [house, &reloaded] {
                let again = placement(models, building).unwrap();
                assert_eq!(again.model, placed.model);
                assert_eq!((again.pos, again.dir), (placed.pos, placed.dir));
            }
        }
    }

    #[test]
    fn a_service_building_is_not_a_zoned_lot() {
        use scenarios::ScenarioCtx;
        use simulation::Simulation;

        init();
        let mut ctx = ScenarioCtx::new(simulation::SimulationOptions {
            terrain_size: 2,
            save_replay: false,
            ..simulation::SimulationOptions::LEGACY
        });
        ctx.sim = Simulation::new_authored_flat(2, 0).unwrap();
        let station = scenarios::builtin::commissioned_station(&mut ctx).unwrap();
        let map = ctx.sim.map();
        assert!(placement(BuildingModels::get(), map.get(station).unwrap()).is_none());
    }

    /// A building grown on a profiled parcel, with the shell the simulation froze for it.
    pub(crate) fn profiled(
        zone: ZoneKind,
        density: Density,
        site: simulation::map::GrowableSiteState,
    ) -> Building {
        profiled_at(zone, density, site, vec3(12.0, 50.0, 3.0), 3.0)
    }

    pub(crate) fn profiled_at(
        zone: ZoneKind,
        density: Density,
        site: simulation::map::GrowableSiteState,
        door: Vec3,
        base_z: f32,
    ) -> Building {
        use common::saveload::{Bincode, Encoder};
        use prototypes::GrowableMassingStyle;
        use simulation::map::{
            procgen::ColoredMesh, BuildingID, GrowableDevelopment, RoadID, ZoneCell,
        };
        use slotmapd::KeyData;

        // 20 m of frontage along +Y, 18 m deep along -X: the street is on the -X side, and the
        // parcel is a metre larger all round.
        let ground = OBB::new_corners([
            vec2(30.0, 41.0),
            vec2(30.0, 59.0),
            vec2(12.0, 59.0),
            vec2(12.0, 41.0),
        ]);
        // `FrozenGrowableShell`, field by field, as the save format has it.
        let shell = Bincode::encode(&(
            0u32,
            ground,
            ground,
            base_z,
            door,
            [door; 4],
            door,
            GrowableMassingStyle::House,
            Vec::<f32>::new(),
        ))
        .unwrap();
        let development = GrowableDevelopment {
            zone: ZoneCell {
                kind: zone,
                density,
            },
            level: 1,
            floors: 2,
            roof_z: 9.0,
            approved_value_band: 0,
            frozen_shell: Some(Bincode::decode(&shell).unwrap()),
            home: None,
            planned_jobs: 0,
            site,
            business: None,
        };
        let lot = OBB::new(vec2(21.0, 50.0), Vec2::X, 20.0, 22.0);
        Bincode::decode(
            &Bincode::encode(&(
                BuildingID::from(KeyData::from_ffi(7 << 32 | 3)),
                door,
                BuildingKind::House,
                ColoredMesh::default(),
                lot,
                base_z,
                None::<simulation::map::Zone>,
                None::<RoadID>,
                Some(development),
            ))
            .unwrap(),
        )
        .unwrap()
    }

    #[test]
    fn a_profiled_site_takes_the_model_that_fits_its_graded_ground() {
        use simulation::map::GrowableSiteState;

        init();
        let models = BuildingModels::get();
        let site = GrowableSiteState::Active;
        let building = profiled(ZoneKind::Residential, Density::Low, site);
        let placed = placement(models, &building).unwrap();
        let model = models.model(placed.model);
        // 18 x 18 m of ground, not the 20 m lot the parcel reserves: the 20 m models shrink to
        // 0.9 rather than leave it to the 16 m ones.
        assert_eq!((model.width, model.depth), (20.0, 20.0));
        assert!(
            (placed.dir.mag() - 0.9).abs() < 1e-6,
            "{}",
            placed.dir.mag()
        );
        assert!(placed.keeps_ground);
        // The shrunk model fills the ground exactly, so it stands on its centre.
        assert!(
            placed.pos.distance(vec2(21.0, 50.0).z(3.0)) < 1e-4,
            "{:?}",
            placed.pos
        );
        // The street (and the door) is on the -X side: -Y turns to -X.
        let street_side = Vec2::new(0.0, -1.0).rotated_by(placed.dir.xy().normalize());
        assert!(street_side.distance(-Vec2::X) < 1e-4, "{street_side:?}");
        assert_eq!(<[f32; 4]>::from(placed.tint), [1.0; 4]);

        // Abandonment darkens the model the way it darkens the shell.
        let abandoned = GrowableSiteState::Abandoned {
            since_elapsed_tick: 9,
        };
        let dark = placement(
            models,
            &profiled(ZoneKind::Residential, Density::Low, abandoned),
        )
        .unwrap();
        assert_eq!(dark.model, placed.model);
        assert!(dark.tint.r < 0.4 && dark.tint.r == dark.tint.g && dark.tint.g == dark.tint.b);

        // The 30 m towers do not fit 18 x 18 m: what is drawn fits it, shrunk by no more than
        // the minimum scale.
        let fits = |zone, density| {
            let placed = placement(models, &profiled(zone, density, site)).unwrap();
            let model = models.model(placed.model);
            let scale = placed.dir.mag();
            assert!(
                scale >= PROFILED_MIN_SCALE - 1e-6 && scale <= 1.0,
                "{model:?} {scale}"
            );
            assert!(model.width * scale <= 18.0 + 1e-3, "{model:?} {scale}");
            assert!(model.depth * scale <= 18.0 + 1e-3, "{model:?} {scale}");
        };
        fits(ZoneKind::Residential, Density::High);
        // The mixed-use sets are inset-sized too.
        fits(ZoneKind::MixedUse, Density::High);
    }

    #[test]
    fn a_legacy_growable_takes_the_model_of_its_zone_and_density() {
        use common::saveload::{Bincode, Encoder};
        use prototypes::GoodsCompanyID;
        use simulation::map::{procgen::ColoredMesh, BuildingID, RoadID};
        use slotmapd::KeyData;

        init();
        let models = BuildingModels::get();
        let growable = |name: &str, side: f32| -> Building {
            let lot = OBB::new(vec2(100.0, 100.0), Vec2::Y, side, side);
            Bincode::decode(
                &Bincode::encode(&(
                    BuildingID::from(KeyData::from_ffi(2 << 32 | 5)),
                    lot.center().z(1.0),
                    BuildingKind::GoodsCompany(GoodsCompanyID::new(name)),
                    ColoredMesh::default(),
                    lot,
                    1.5f32,
                    None::<simulation::map::Zone>,
                    None::<RoadID>,
                    None::<simulation::map::GrowableDevelopment>,
                ))
                .unwrap(),
            )
            .unwrap()
        };
        let file = |name, side| {
            let building = growable(name, side);
            let placed = placement(models, &building)?;
            assert_eq!(placed.pos, vec2(100.0, 100.0).z(1.5));
            assert_eq!(placed.dir, instance_dir(&building.obb).unwrap());
            Some(models.model(placed.model).file.clone())
        };
        let stem = |file: Option<String>| {
            file.map(|file| file.trim_start_matches("buildings/").to_string())
        };
        // industrial-l1, commercial-l1 and office-l1 are the low-density sectors; the medium
        // ones ask for the medium sets.
        assert!(stem(file("industrial-l1", 20.0))
            .unwrap()
            .starts_with("industrial_low"));
        assert!(stem(file("commercial-l1", 20.0))
            .unwrap()
            .starts_with("commercial_low"));
        assert!(stem(file("office-l1", 20.0))
            .unwrap()
            .starts_with("office_low"));
        assert!(stem(file("industrial-medium-l1", 20.0))
            .unwrap()
            .starts_with("industrial_medium"));
        // Nothing fits a lot smaller than the smallest model of the zone.
        assert!(file("industrial-l1", 10.0).is_none());
    }

    #[test]
    fn a_smaller_model_stands_on_the_street_edge_by_the_door() {
        let ground = OBB::new_corners([
            vec2(30.0, 41.0),
            vec2(30.0, 59.0),
            vec2(12.0, 59.0),
            vec2(12.0, 41.0),
        ]);
        let model = |side| BuildingModel {
            file: String::new(),
            width: side,
            depth: side,
            height: 8.0,
            ..Default::default()
        };
        let door = vec2(12.0, 55.0);
        let dir = dir_towards(&ground, door).unwrap();
        // 12 m of 18: 3 m to spare each way. Street edge, and as far towards the door as it goes.
        let pos = seated(&ground, dir, door, &model(12.0), 1.0);
        assert!(pos.distance(vec2(18.0, 53.0)) < 1e-4, "{pos:?}");
        // The door within reach is met exactly.
        let pos = seated(&ground, dir, vec2(12.0, 51.5), &model(12.0), 1.0);
        assert!(pos.distance(vec2(18.0, 51.5)) < 1e-4, "{pos:?}");
        // No room to spare: the ground's centre.
        let pos = seated(&ground, dir, door, &model(18.0), 1.0);
        assert!(pos.distance(vec2(21.0, 50.0)) < 1e-4, "{pos:?}");
        // A shrunk model counts at the size it is drawn: 20 m at 0.9 is the whole 18.
        let pos = seated(&ground, dir, door, &model(20.0), 0.9);
        assert!(pos.distance(vec2(21.0, 50.0)) < 1e-4, "{pos:?}");
    }

    #[test]
    fn a_profiled_site_without_a_frozen_shell_keeps_its_massing() {
        use crate::gui::selectable::tests::profiled_house;
        use simulation::map::BuildingID;
        use slotmapd::KeyData;

        init();
        let lot = OBB::new(vec2(21.0, 50.0), Vec2::X, 20.0, 22.0);
        let building = profiled_house(
            BuildingID::from(KeyData::from_ffi(1 << 32 | 1)),
            lot,
            Default::default(),
            3.0,
            9.0,
        );
        assert!(building.development().is_some());
        assert!(placement(BuildingModels::get(), &building).is_none());
    }

    #[test]
    fn a_model_that_did_not_load_leaves_its_lot_to_the_massing() {
        use simulation::map::GrowableSiteState;

        init();
        // Not the shared index: marking a model failed is for good.
        let models = BuildingModels::parse(MANIFEST).unwrap();
        let building = profiled(
            ZoneKind::Residential,
            Density::Low,
            GrowableSiteState::Active,
        );
        let placed = placement(&models, &building).unwrap();
        assert!(!models.is_failed(placed.model));
        // True once, so the load error is logged once however often the chunk is rebuilt.
        assert!(models.mark_failed(placed.model));
        assert!(!models.mark_failed(placed.model));
        assert!(models.is_failed(placed.model));
        assert!(placement(&models, &building).is_none());
        // The same variant stays out for every lot it was chosen for; other models are not
        // affected by it.
        let other = profiled(
            ZoneKind::Commercial,
            Density::Low,
            GrowableSiteState::Active,
        );
        assert!(placement(&models, &other).is_none_or(|other| other.model != placed.model));
    }

    #[test]
    fn corrupt_save_data_never_places_a_non_finite_instance() {
        use simulation::map::GrowableSiteState;

        init();
        let models = BuildingModels::get();
        let site = GrowableSiteState::Active;
        let at = |door, base_z| {
            placement(
                models,
                &profiled_at(ZoneKind::Residential, Density::Low, site, door, base_z),
            )
        };
        let door = vec3(12.0, 50.0, 3.0);
        assert!(at(door, 3.0).is_some());
        assert!(at(door, f32::NAN).is_none());
        assert!(at(door, f32::INFINITY).is_none());
        assert!(at(vec3(f32::NAN, 50.0, 3.0), 3.0).is_none());
        assert!(at(vec3(12.0, f32::INFINITY, 3.0), 3.0).is_none());
        assert!(at(vec3(12.0, 50.0, f32::NAN), 3.0).is_none());
    }

    /// Measures how many of a saved city's profiled buildings the manifest covers, and prints
    /// the (width, depth) histogram of their graded grounds, rounded to a metre, by zone and
    /// density: what the Blender sets still have to cover. Not a check:
    /// `EGR_SLOT_ROOT=<dir with the slots> EGR_SLOTS=showcase_city,zones2_city cargo test -p
    /// native_app report_model_coverage -- --ignored --nocapture`.
    #[test]
    #[ignore = "reads saved cities from EGR_SLOT_ROOT"]
    fn report_model_coverage() {
        use common::saveload::SlotId;
        use simulation::Simulation;

        init();
        let root = std::env::var("EGR_SLOT_ROOT").expect("EGR_SLOT_ROOT");
        let slots = std::env::var("EGR_SLOTS").expect("EGR_SLOTS");
        let models = BuildingModels::get();
        for slot in slots.split(',') {
            let sim = Simulation::load_from_slot(
                std::path::Path::new(&root),
                &SlotId::new(slot).unwrap(),
            )
            .unwrap();
            let map = sim.map();
            // (zone, density) -> (covered, total), and the grounds by (zone, density, w, d).
            let mut coverage: BTreeMap<(String, u8), (u32, u32)> = BTreeMap::new();
            let mut grounds: BTreeMap<(String, u8, i32, i32), (u32, bool)> = BTreeMap::new();
            let (mut profiled, mut shells) = (0, 0);
            for building in map.buildings().values() {
                let Some(site) = building.development() else {
                    continue;
                };
                profiled += 1;
                let Some(shell) = site.frozen_shell.as_ref() else {
                    continue;
                };
                shells += 1;
                let [width, depth] = shell.fit().footprint().axis().map(Vec2::mag);
                let zone = format!("{:?}", site.zone.kind);
                let density = site.zone.density.ordinal();
                let key = building.id.data().as_ffi();
                let covered = models
                    .select(
                        site.zone.kind,
                        site.zone.density,
                        width,
                        depth,
                        PROFILED_MIN_SCALE,
                        key,
                    )
                    .is_some();
                let cell = coverage.entry((zone.clone(), density)).or_default();
                cell.0 += u32::from(covered);
                cell.1 += 1;
                // Depth along the frontage's perpendicular, so 16 x 18 and 18 x 16 are both
                // seen as the model's frontage by depth.
                let at = grounds
                    .entry((zone, density, width.round() as i32, depth.round() as i32))
                    .or_insert((0, covered));
                at.0 += 1;
                at.1 &= covered;
            }
            println!("== {slot}: {profiled} profiled buildings, {shells} with a frozen shell");
            for ((zone, density), (covered, total)) in &coverage {
                println!("coverage {zone} density={density}: {covered}/{total}");
            }
            for ((zone, density, width, depth), (count, covered)) in &grounds {
                let mark = if *covered { "" } else { "  <- not all covered" };
                println!("ground {zone} density={density} {width}x{depth} m: {count}{mark}");
            }
        }
    }

    /// The MODELS-10 fixture: a corner lot's two models, the medium row pieces in two styles
    /// and three widths, and the plain models the picks fall back to.
    const ROW_FIXTURE: &str = "\
plain_low	residential	low	16	16	9	{SHA}	-
corner_low_traditional	residential	low	20	20	10	{SHA}	-	traditional	-	-	-y,+x
corner_low_brick	residential	low	20	20	10	{SHA}	-	brick	-	-	-y,+x
shop_low	commercial	low	20	20	7	{SHA}	-	modern	-	-	-y,+x
plain_med	residential	medium	20	20	9	{SHA}	-
row_6x20_traditional	residential	medium	6	20	9	{SHA}	-	traditional	mid
row_6x20_end_traditional_l	residential	medium	6	20	9	{SHA}	-	traditional	end	-x
row_6x20_end_traditional_r	residential	medium	6	20	9	{SHA}	-	traditional	end	+x
row_8x20_traditional	residential	medium	8	20	9	{SHA}	-	traditional	mid
row_8x20_end_traditional_l	residential	medium	8	20	9	{SHA}	-	traditional	end	-x
row_8x20_end_traditional_r	residential	medium	8	20	9	{SHA}	-	traditional	end	+x
row_10x20_traditional	residential	medium	10	20	9	{SHA}	-	traditional	mid
row_10x20_end_traditional_l	residential	medium	10	20	9	{SHA}	-	traditional	end	-x
row_10x20_end_traditional_r	residential	medium	10	20	9	{SHA}	-	traditional	end	+x
row_10x20_brick	residential	medium	10	20	9	{SHA}	-	brick	mid
row_10x20_end_brick_l	residential	medium	10	20	9	{SHA}	-	brick	end	-x
row_10x20_end_brick_r	residential	medium	10	20	9	{SHA}	-	brick	end	+x
row_10x16_traditional	residential	medium	10	16	9	{SHA}	-	traditional	mid
row_10x16_end_traditional_l	residential	medium	10	16	9	{SHA}	-	traditional	end	-x
row_10x16_end_traditional_r	residential	medium	10	16	9	{SHA}	-	traditional	end	+x
industrial_low	industrial	low	20	20	9	{SHA}	-
";

    pub(crate) fn row_models() -> BuildingModels {
        BuildingModels::parse(&ROW_FIXTURE.replace("{SHA}", SHA)).unwrap()
    }

    /// A lot with its frontage edge (corners[0]..corners[1]) along +X and the street side on
    /// -Y: the front edge at `center.y - depth / 2`, the +X edge at `center.x + width / 2`.
    fn lot_at(center: Vec2, width: f32, depth: f32) -> OBB {
        OBB::new(center, Vec2::Y, depth, width)
    }

    /// Straight road probes over a shared point buffer, each road two points long: the probes
    /// borrow their points from `points`, which must outlive them.
    fn straight_probes<'a>(
        points: &'a mut Vec<Vec3>,
        roads: &[(u64, Vec2, Vec2, f32)],
    ) -> Vec<RoadProbe<'a>> {
        for &(_, from, to, _) in roads {
            points.push(from.z0());
            points.push(to.z0());
        }
        roads
            .iter()
            .zip(points.chunks_exact(2))
            .map(|(&(id, _, _, width), pair)| RoadProbe {
                id,
                width,
                points: pair,
            })
            .collect()
    }

    #[derive(Clone, Copy)]
    enum Side {
        PlusX,
        MinusX,
    }

    /// A road along the lot's front edge and one along a side edge, the fixture's corners.
    fn corner_roads(center: Vec2, side: Side) -> [(u64, Vec2, Vec2, f32); 2] {
        let front = (
            7u64,
            vec2(center.x - 40.0, center.y - 14.0),
            vec2(center.x + 40.0, center.y - 14.0),
            8.0,
        );
        let side = match side {
            Side::PlusX => (
                8u64,
                vec2(center.x + 14.0, center.y - 40.0),
                vec2(center.x + 14.0, center.y + 40.0),
                8.0,
            ),
            Side::MinusX => (
                9u64,
                vec2(center.x - 14.0, center.y - 40.0),
                vec2(center.x - 14.0, center.y + 40.0),
                8.0,
            ),
        };
        [front, side]
    }

    /// The site info of a lot with the two corner roads, probes over `points`.
    fn corner_site(lot: &OBB, center: Vec2, side: Side, points: &mut Vec<Vec3>) -> SiteInfo {
        let probes = straight_probes(points, &corner_roads(center, side));
        site_info(lot, &probes)
    }

    /// A legacy house on `lot`, the simulation's own record round-tripped through its save
    /// format.
    pub(crate) fn house_at(lot: OBB, key: u64) -> Building {
        use common::saveload::{Bincode, Encoder};
        use simulation::map::{procgen::ColoredMesh, BuildingID, RoadID};
        use slotmapd::KeyData;
        Bincode::decode(
            &Bincode::encode(&(
                BuildingID::from(KeyData::from_ffi(key)),
                lot.center().z(1.0),
                BuildingKind::House,
                ColoredMesh::default(),
                lot,
                1.5f32,
                None::<simulation::map::Zone>,
                None::<RoadID>,
                None::<simulation::map::GrowableDevelopment>,
            ))
            .unwrap(),
        )
        .unwrap()
    }

    /// The front road alone is no corner; the side street makes one, on the +X side the lot's
    /// own frontage stays primary, on the -X side the model turns a quarter turn.
    #[test]
    fn the_site_info_finds_front_roads_and_corner_facings() {
        let lot = lot_at(vec2(0.0, 0.0), 20.0, 20.0);
        let front = (7u64, vec2(-40.0, -14.0), vec2(40.0, -14.0), 8.0);
        let plus = (8u64, vec2(14.0, -40.0), vec2(14.0, 40.0), 8.0);
        let minus = (9u64, vec2(-14.0, -40.0), vec2(-14.0, 40.0), 8.0);
        let back = (10u64, vec2(-40.0, 14.0), vec2(40.0, 14.0), 8.0);
        let site_of = |roads: &[(u64, Vec2, Vec2, f32)]| {
            let mut points = Vec::new();
            let probes = straight_probes(&mut points, roads);
            site_info(&lot, &probes)
        };
        // The front road alone: a front road, no corner.
        let info = site_of(&[front]);
        assert_eq!(info.front_roads, [7]);
        assert_eq!(info.corner, None);
        // Front + the +X side: the facing keeps the frontage primary.
        assert_eq!(site_of(&[front, plus]).corner, Some((0, 1)));
        // Front + the -X side: the side street takes -Y, the frontage +X.
        assert_eq!(site_of(&[front, minus]).corner, Some((3, 0)));
        // The back street is not a corner: the corner model's frontages never land there.
        assert_eq!(site_of(&[front, back]).corner, None);
        // Two roads on the front edge: still no corner.
        assert_eq!(
            site_of(&[front, (11u64, vec2(-40.0, -22.0), vec2(40.0, -22.0), 8.0)]).corner,
            None
        );
        // A road too far from every edge touches none.
        let info = site_of(&[(12u64, vec2(-40.0, -30.0), vec2(40.0, -30.0), 8.0)]);
        assert_eq!(info.front_roads, Vec::<u64>::new());
        assert_eq!(info.corner, None);
        // The frontage lost its road (a road edit) but the back and side edges still touch
        // roads: NOT a corner — the corner model's frontages must involve the frontage edge,
        // or it would face the back corner while the sim door faces edge 0.
        let info = site_of(&[plus, minus, back]);
        assert_eq!(info.front_roads, Vec::<u64>::new());
        assert_eq!(info.corner, None);
        // A parallel road that stops short of the lot: its end is near the lot corner, but it
        // never runs ALONG the edge — not a front road, and so no corner.
        let info = site_of(&[(13u64, vec2(11.0, -13.0), vec2(60.0, -13.0), 8.0)]);
        assert!(info.front_roads.is_empty());
        assert_eq!(info.corner, None);
        // Short of the minimum run along the edge (3.5 m of the 20 m edge): still no touch.
        let info = site_of(&[(15u64, vec2(6.5, -13.0), vec2(60.0, -13.0), 8.0)]);
        assert!(info.front_roads.is_empty());
        // At the minimum run (4 m along the edge) the road touches it.
        let info = site_of(&[(14u64, vec2(6.0, -13.0), vec2(60.0, -13.0), 8.0)]);
        assert_eq!(info.front_roads, [14]);
    }

    /// The pick never depends on the order the spatial index hands the roads out in.
    #[test]
    fn the_site_info_ignores_the_probe_order() {
        let center = vec2(30.0, -12.0);
        let lot = lot_at(center, 30.0, 20.0);
        let mut points = Vec::new();
        let mut probes = straight_probes(&mut points, &corner_roads(center, Side::MinusX));
        let forward = site_info(&lot, &probes);
        probes.reverse();
        let backward = site_info(&lot, &probes);
        assert_eq!(forward, backward);
        assert_eq!(forward.corner, Some((3, 0)));
        assert_eq!(forward.front_roads, [7]);
    }

    /// The corner lot draws the corner model, its -Y on the primary frontage and its +X on
    /// the secondary one — both handings of the side street.
    #[test]
    fn a_corner_lot_draws_a_corner_model() {
        let models = row_models();
        let lot = lot_at(vec2(100.0, 100.0), 20.0, 20.0);
        let house = house_at(lot, 4242);
        // The +X side street: the model stands as the plain pick would, -Y on the frontage.
        let mut points = Vec::new();
        let site = corner_site(&lot, vec2(100.0, 100.0), Side::PlusX, &mut points);
        assert_eq!(site.corner, Some((0, 1)));
        let placements = placements_on_site(&models, &house, &site);
        assert_eq!(placements.len(), 1);
        let placed = placements[0];
        assert!(models.model(placed.model).name().starts_with("corner_low"));
        let street = Vec2::new(0.0, -1.0).rotated_by(placed.dir.xy().normalize());
        assert!(street.distance(-Vec2::Y) < 1e-4, "{street:?}");
        assert!(
            placed.dir.xy().normalize().distance(Vec2::X) < 1e-4,
            "{placed:?}"
        );
        assert_eq!(placed.pos, lot.center().z(1.5));
        assert!(!placed.keeps_ground);
        // The -X side street: the quarter turn puts -Y on the side street and +X on the
        // frontage — the one turn the `[-y, +x]` frontages allow there.
        let mut points = Vec::new();
        let site = corner_site(&lot, vec2(100.0, 100.0), Side::MinusX, &mut points);
        assert_eq!(site.corner, Some((3, 0)));
        let placed = placements_on_site(&models, &house, &site)[0];
        assert!(models.model(placed.model).name().starts_with("corner_low"));
        let street = Vec2::new(0.0, -1.0).rotated_by(placed.dir.xy().normalize());
        assert!(street.distance(-Vec2::X) < 1e-4, "{street:?}");
        assert!(
            placed.dir.xy().normalize().distance(-Vec2::Y) < 1e-4,
            "{placed:?}"
        );
        // A lot without the side street keeps its plain model.
        let mut points = Vec::new();
        let probes = straight_probes(
            &mut points,
            &[(7u64, vec2(60.0, 86.0), vec2(140.0, 86.0), 8.0)],
        );
        let site = site_info(&lot, &probes);
        let placed = placements_on_site(&models, &house, &site)[0];
        assert_eq!(models.model(placed.model).name(), "plain_low");
    }

    /// The terrace tiles a tiling frontage: end (open side outward) + mids + end, at the
    /// largest depth the pieces come in, in one style family.
    #[test]
    fn the_terrace_tiles_a_tiling_frontage() {
        let models = row_models();
        let key = (0..1000u64)
            .find(|key| mix(*key) % TERRACE_EVERY == 0)
            .unwrap();
        let terrace = |width: f32, depth: f32| {
            models.terrace(
                ZoneKind::Residential,
                Density::Medium,
                &lot_at(Vec2::ZERO, width, depth),
                key,
                None,
            )
        };
        // 30 m tiles: the units cover the frontage exactly, the ends face outward.
        let units = terrace(30.0, 20.0).unwrap();
        assert!(units.len() >= 2);
        let widths: Vec<f32> = units
            .iter()
            .map(|unit| models.model(unit.model).width)
            .collect();
        assert_eq!(widths.iter().sum::<f32>(), 30.0);
        assert!(widths.iter().all(|width| [6.0, 8.0, 10.0].contains(width)));
        assert_eq!(
            models.model(units[0].model).open_side.as_deref(),
            Some("-x")
        );
        assert_eq!(
            models
                .model(units.last().unwrap().model)
                .open_side
                .as_deref(),
            Some("+x")
        );
        assert!(units[1..units.len() - 1].iter().all(|unit| models
            .model(unit.model)
            .row
            .as_deref()
            == Some("mid")));
        // The whole terrace stands at the lot's deepest fitting depth, on the street edge.
        assert!(units
            .iter()
            .all(|unit| models.model(unit.model).depth == 20.0));
        // The units run along the frontage from its left edge, centre by centre.
        let mut lateral = -15.0;
        for (unit, width) in units.iter().zip(&widths) {
            assert!(
                (unit.lateral - (lateral + width / 2.0)).abs() < 1e-4,
                "{unit:?}"
            );
            lateral += width;
        }
        // A shallower lot takes the deepest pieces that fit it.
        let units = terrace(30.0, 17.0).unwrap();
        assert!(units
            .iter()
            .all(|unit| models.model(unit.model).depth == 16.0));
        // 40 m tiles too.
        assert!(terrace(40.0, 20.0).is_some());
    }

    /// A frontage no arrangement of the available widths tiles falls back to the single-model
    /// pick, and the share const keeps most tiling lots plain.
    #[test]
    fn a_frontage_that_does_not_tile_falls_back() {
        let models = row_models();
        let key = (0..1000u64)
            .find(|key| mix(*key) % TERRACE_EVERY == 0)
            .unwrap();
        let terrace = |width: f32| {
            models.terrace(
                ZoneKind::Residential,
                Density::Medium,
                &lot_at(Vec2::ZERO, width, 20.0),
                key,
                None,
            )
        };
        // 23 m tiles by nothing in 6, 8, 10: no terrace.
        assert!(terrace(23.0).is_none());
        // And the share: only every TERRACE_EVERY-th tiling lot terraces — the 20 m lot tiles
        // by 2 x 10 alone, so the count is exactly the share's.
        let terraced = (0..300u64)
            .filter(|key| {
                models
                    .terrace(
                        ZoneKind::Residential,
                        Density::Medium,
                        &lot_at(Vec2::ZERO, 20.0, 20.0),
                        *key,
                        None,
                    )
                    .is_some()
            })
            .count();
        let share = (0..300u64)
            .filter(|key| mix(*key) % TERRACE_EVERY == 0)
            .count();
        assert_eq!(terraced, share);
        assert!((75..=125).contains(&share), "{share}");
        // Not every zone and density terraces.
        assert!(models
            .terrace(
                ZoneKind::Residential,
                Density::Low,
                &lot_at(Vec2::ZERO, 20.0, 20.0),
                key,
                None
            )
            .is_none());
        assert!(models
            .terrace(
                ZoneKind::Commercial,
                Density::Medium,
                &lot_at(Vec2::ZERO, 20.0, 20.0),
                key,
                None
            )
            .is_none());
    }

    /// The terrace's units share one style family: the block's style when the pieces wear it,
    /// else one hashed from the building.
    #[test]
    fn the_terrace_units_share_one_style_family() {
        let models = row_models();
        let key = (0..1000u64)
            .find(|key| mix(*key) % TERRACE_EVERY == 0)
            .unwrap();
        let units = models
            .terrace(
                ZoneKind::Residential,
                Density::Medium,
                &lot_at(Vec2::ZERO, 20.0, 20.0),
                key,
                Some("brick"),
            )
            .unwrap();
        assert!(units
            .iter()
            .all(|unit| models.model(unit.model).style.as_deref() == Some("brick")));
        // A style no piece wears: the family falls back to one the pieces do wear, the same
        // along the whole terrace.
        let units = models
            .terrace(
                ZoneKind::Residential,
                Density::Medium,
                &lot_at(Vec2::ZERO, 20.0, 20.0),
                key,
                Some("postwar"),
            )
            .unwrap();
        let styles: BTreeSet<_> = units
            .iter()
            .map(|unit| models.model(unit.model).style.as_deref().unwrap())
            .collect();
        let style = styles.iter().next().unwrap();
        assert_eq!(styles.len(), 1);
        assert!(["traditional", "brick"].contains(style));
    }

    #[test]
    fn frontage_palette_is_shared_across_cells() {
        let models = row_models();
        let style = models.block_style(&[3, 9]).unwrap();
        assert!(["traditional", "brick", "modern"].contains(&style));
        let carves = |zone| {
            let corner = models
                .select_corner(zone, Density::Low, 20.0, 20.0, 1.0, 0, Some(style))
                .unwrap();
            models.model(corner.index).style.as_deref().unwrap()
        };
        assert_eq!(carves(ZoneKind::Commercial), "modern");
        if style != "modern" {
            assert_eq!(carves(ZoneKind::Residential), style);
        }
        assert_eq!(models.block_style(&[]), None);
    }

    #[test]
    fn corner_falls_back_when_its_frontage_style_cannot_fit() {
        let models = BuildingModels::parse(&format!(
            "brick\tcommercial\tlow\t30\t30\t10\t{SHA}\t-\tbrick\t-\t-\t-y,+x\n\
             modern\tcommercial\tlow\t20\t20\t10\t{SHA}\t-\tmodern\t-\t-\t-y,+x"
        ))
        .unwrap();
        let choice = models
            .select_corner(
                ZoneKind::Commercial,
                Density::Low,
                20.0,
                20.0,
                0.85,
                0,
                Some("brick"),
            )
            .unwrap();
        assert_eq!(models.model(choice.index).name(), "modern");
    }

    #[test]
    fn terrace_tries_shallower_families_and_rejects_an_overhang() {
        let base = ROW_FIXTURE.replace("{SHA}", SHA);
        let mut fixture = base.clone();
        for line in base
            .lines()
            .filter(|line| line.starts_with("row_10x20") && line.contains("brick"))
        {
            fixture.push_str(
                &line
                    .replace("10x20", "8x12")
                    .replace("\t10\t20\t", "\t8\t12\t"),
            );
            fixture.push('\n');
        }
        let models = BuildingModels::parse(&fixture).unwrap();
        let key = (0..1000)
            .find(|key| mix(*key) % TERRACE_EVERY == 0)
            .unwrap();
        let units = |width| {
            models.terrace(
                ZoneKind::Residential,
                Density::Medium,
                &lot_at(Vec2::ZERO, width, 20.0),
                key,
                Some("brick"),
            )
        };
        let shallow = units(24.0).unwrap();
        assert_eq!(shallow.len(), 3);
        assert!(shallow
            .iter()
            .all(|unit| models.model(unit.model).depth == 12.0));
        assert!(units(19.9).is_none());
    }

    #[test]
    fn failed_terrace_unit_falls_back_for_the_whole_lot() {
        init();
        let models = row_models();
        let key = (0..1000)
            .find(|key| mix(*key) % TERRACE_EVERY == 0)
            .unwrap();
        let lot = lot_at(vec2(100.0, 100.0), 30.0, 22.0);
        let house = profiled_lot(ZoneKind::Residential, Density::Medium, lot, key);
        let site = SiteInfo::default();
        let chosen = placements_on_site(&models, &house, &site);
        assert!(chosen.len() > 2);
        let mut attempted = 0;
        assert!(RenderedSite::load(&models, chosen.clone(), |_| {
            attempted += 1;
            (attempted != 2).then(RenderedModel::default)
        })
        .is_none());
        assert_eq!(attempted, 2);
        models.mark_failed(chosen[1].model);
        assert!(placements_on_site(&models, &house, &site).is_empty());
    }

    #[test]
    fn quarter_turned_profiled_corner_fits_and_meets_the_frontage() {
        init();
        let models = BuildingModels::parse(&format!(
            "corner\tresidential\tlow\t16\t16\t10\t{SHA}\t-\tbrick\t-\t-\t-y,+x"
        ))
        .unwrap();
        let lot = lot_at(vec2(100.0, 100.0), 21.0, 18.0);
        let house = profiled_lot(ZoneKind::Residential, Density::Low, lot, 1);
        let site = SiteInfo {
            front_roads: vec![1],
            corner: Some((3, 0)),
        };
        let placed = placements_on_site(&models, &house, &site)[0];
        let ground = lot.expand(-1.0);
        let primary = placed.pos.xy() - Vec2::X * 8.0;
        let frontage = placed.pos.xy() - Vec2::Y * 8.0;
        assert!((primary.x - ground.corners[0].x).abs() < 1e-4);
        assert!((frontage.y - ground.corners[0].y).abs() < 1e-4);
        let door = house
            .development()
            .unwrap()
            .frozen_shell
            .as_ref()
            .unwrap()
            .fit()
            .door();
        assert!((frontage.y - door.y).abs() < 0.11);
        assert!((frontage.x - door.x).abs() <= 8.0);
    }

    #[test]
    fn frontage_is_independent_of_polyline_sampling() {
        let lot = lot_at(Vec2::ZERO, 20.0, 20.0);
        let points: Vec<_> = (-5..=5).map(|x| vec2(x as f32 * 2.0, -13.0).z0()).collect();
        let probe = |points| RoadProbe {
            id: 1,
            width: 6.0,
            points,
        };
        let coarse = [points[0], points[10]];
        assert_eq!(
            site_info(&lot, &[probe(&points)]),
            site_info(&lot, &[probe(&coarse)])
        );
        assert_eq!(site_info(&lot, &[probe(&coarse)]).front_roads, vec![1]);
        let disjoint = [
            vec2(-9.0, -13.0).z0(),
            vec2(-7.0, -13.0).z0(),
            vec2(-7.0, -20.0).z0(),
            vec2(7.0, -20.0).z0(),
            vec2(7.0, -13.0).z0(),
            vec2(9.0, -13.0).z0(),
        ];
        assert!(site_info(&lot, &[probe(&disjoint)]).front_roads.is_empty());
    }

    /// The style narrows the single-model pick when any candidate wears it, and leaves it
    /// unconstrained otherwise.
    #[test]
    fn the_style_filters_the_single_pick() {
        let models = BuildingModels::parse(&ROW_FIXTURE.replace("{SHA}", SHA)).unwrap();
        // The medium cell's plain model wears no style: a block style cannot touch it.
        let pick = |style: Option<&str>| {
            models
                .pick(
                    ZoneKind::Residential,
                    Density::Medium,
                    20.0,
                    20.0,
                    1.0,
                    0,
                    style,
                    |model| model.is_single_lot(),
                )
                .map(|choice| models.model(choice.index).name().to_owned())
        };
        assert_eq!(pick(None).as_deref(), Some("plain_med"));
        assert_eq!(pick(Some("brick")).as_deref(), Some("plain_med"));
        // The corner cell wears traditional and brick: the style picks between them, and a
        // style none wears falls back to the unconstrained pick.
        let corner = |style: Option<&str>| {
            models
                .select_corner(
                    ZoneKind::Residential,
                    Density::Low,
                    20.0,
                    20.0,
                    1.0,
                    0,
                    style,
                )
                .map(|choice| models.model(choice.index).style.clone().unwrap())
        };
        assert_eq!(corner(Some("brick")).as_deref(), Some("brick"));
        assert_eq!(corner(Some("traditional")).as_deref(), Some("traditional"));
        assert!(["traditional", "brick"].contains(&corner(Some("postwar")).unwrap().as_str()));
        assert!(["traditional", "brick"].contains(&corner(None).unwrap().as_str()));
    }

    /// A profiled medium residential lot on the site path draws its terrace units inside the
    /// shell ground the simulation froze for it: several instances, the ends' open sides
    /// outward, standing on the ground's street edge, and no unit footprint past the inset.
    #[test]
    fn a_medium_lot_tiles_its_terrace_on_site() {
        init();
        let models = row_models();
        let key = (0..1000u64)
            .find(|key| mix(*key) % TERRACE_EVERY == 0)
            .unwrap();
        let lot = lot_at(vec2(100.0, 100.0), 30.0, 22.0);
        let building = profiled_lot(ZoneKind::Residential, Density::Medium, lot, key);
        let site = SiteInfo::default();
        let placements = placements_on_site(&models, &building, &site);
        assert!(placements.len() >= 2);
        let widths: Vec<f32> = placements
            .iter()
            .map(|placed| models.model(placed.model).width)
            .collect();
        // The row tiles the shell ground — the lot minus the 1 m inset all round — not the lot:
        // 28 m, not the lot's 30 m frontage.
        assert_eq!(widths.iter().sum::<f32>(), 28.0);
        assert_eq!(
            models.model(placements[0].model).open_side.as_deref(),
            Some("-x")
        );
        assert_eq!(
            models
                .model(placements.last().unwrap().model)
                .open_side
                .as_deref(),
            Some("+x")
        );
        // No unit footprint exceeds the shell ground: the inset is respected.
        let ground = lot.expand(-1.0);
        let [ground_width, ground_depth] = ground.axis().map(Vec2::mag);
        for placed in &placements {
            let depth = models.model(placed.model).depth;
            assert!(
                (placed.pos.x - 100.0).abs() + models.model(placed.model).width / 2.0
                    <= ground_width / 2.0 + 1e-3,
                "{placed:?}"
            );
            assert!(
                (placed.pos.y - 100.0).abs() + depth / 2.0 <= ground_depth / 2.0 + 1e-3,
                "{placed:?}"
            );
        }
        for placed in &placements {
            // The units run along the frontage (+X), their -Y on the street (-Y), standing on
            // the ground at the base height.
            assert!(
                placed.dir.xy().normalize().distance(Vec2::X) < 1e-4,
                "{placed:?}"
            );
            assert!((placed.pos.z - 3.0).abs() < 1e-4, "{:?}", placed.pos);
            assert!(placed.keeps_ground);
        }
        // In order along the ground's frontage, from its left edge.
        let mut x = 100.0 - 14.0;
        for (placed, width) in placements.iter().zip(&widths) {
            assert!(
                (placed.pos.x - (x + width / 2.0)).abs() < 1e-4,
                "{placed:?}"
            );
            x += width;
        }
        // The plain site pick keeps drawing the single model: no terrace without a site.
        let single = placement(&models, &building).unwrap();
        assert_eq!(models.model(single.model).name(), "plain_med");
    }

    /// A grown building on `lot`, the shell graded for a ground a metre inside it, the door on
    /// the lot's front edge.
    pub(crate) fn profiled_lot(zone: ZoneKind, density: Density, lot: OBB, key: u64) -> Building {
        use common::saveload::{Bincode, Encoder};
        use prototypes::GrowableMassingStyle;
        use simulation::map::{
            procgen::ColoredMesh, BuildingID, GrowableDevelopment, GrowableSiteState, RoadID,
            ZoneCell,
        };
        use slotmapd::KeyData;
        let ground = lot.expand(-1.0);
        let door = lot.corners[0] + (lot.corners[1] - lot.corners[0]) * 0.5;
        let door = (door - lot.center()) * 0.9 + lot.center();
        let shell = Bincode::encode(&(
            0u32,
            ground,
            ground,
            3.0f32,
            door.z(3.0),
            [door.z(3.0); 4],
            door.z(3.0),
            GrowableMassingStyle::House,
            Vec::<f32>::new(),
        ))
        .unwrap();
        let development = GrowableDevelopment {
            zone: ZoneCell {
                kind: zone,
                density,
            },
            level: 1,
            floors: 2,
            roof_z: 9.0,
            approved_value_band: 0,
            frozen_shell: Some(Bincode::decode(&shell).unwrap()),
            home: None,
            planned_jobs: 0,
            site: GrowableSiteState::Active,
            business: None,
        };
        Bincode::decode(
            &Bincode::encode(&(
                BuildingID::from(KeyData::from_ffi(key)),
                door.z(3.0),
                BuildingKind::House,
                ColoredMesh::default(),
                lot,
                3.0f32,
                None::<simulation::map::Zone>,
                None::<RoadID>,
                Some(development),
            ))
            .unwrap(),
        )
        .unwrap()
    }

    /// Without a site the pick stays the plain one: no corner, no terrace, no style.
    #[test]
    fn the_plain_site_leaves_the_single_pick_alone() {
        let models = row_models();
        let lot = lot_at(vec2(100.0, 100.0), 20.0, 20.0);
        let house = house_at(lot, 4242);
        let expected = placement(&models, &house).unwrap();
        let placed = placements_on_site(&models, &house, &SiteInfo::default());
        assert_eq!(placed.len(), 1);
        assert_eq!(placed[0].model, expected.model);
        assert_eq!(placed[0].dir, expected.dir);
        assert_eq!(placed[0].pos, expected.pos);
    }

    #[test]
    fn a_degenerate_footprint_has_no_direction() {
        assert!(dir_towards(&OBB::new(Vec2::ZERO, Vec2::X, 20.0, 0.0), Vec2::Y).is_none());
    }
}
