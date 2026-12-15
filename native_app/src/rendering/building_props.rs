//! Props instanced around the generated building models.
//!
//! An unbaked building model (`.noprops.glb`, `props_baked: false`) carries `prop_<kind>_<nn>`
//! empties where the baked one has the props in its meshes. The renderer draws each of them as
//! an instance of the prop kind's own model, so the props share one mesh per kind, get LODs and
//! culling, and can be told apart: a prop is identified by its building and the name of its empty
//! (`prop_<kind>_<nn>`: the `nn` counts per kind, so it is the whole name that is unique).
//!
//! A prop the player removed is only left out when its cell is built: the simulation keeps the
//! set of removed (building, model, name), see `simulation::map::RemovedProps`.
//!
//! Everything here is render-only and pure: the placement is a function of the building's pose,
//! its id and the model's empties, so a chunk rebuilt on a building change draws the same props.
use crate::gui::selectable::box_depth;
use crate::rendering::building_models::mix;
use engine::meshload::PropAttachment;
use engine::MeshInstance;
use geom::{LinearColor, Ray3, Vec2, Vec3, AABB3};
use simulation::map::{BuildingID, RemovedProps};
use slotmapd::Key;
use std::collections::BTreeMap;
use std::ops::RangeInclusive;
use std::sync::{Arc, OnceLock};

const MANIFEST: &str = include_str!("../../../assets/models/props/manifest.tsv");

/// Optional props further from the camera than this are not drawn, in meters.
pub const OPTIONAL_PROP_DISTANCE_M: f32 = 300.0;

/// Distances at which a prop batch drops to its next LOD, in meters. The props are two meters
/// across at most: their LODs go well before a building's (`BUILDING_LOD_DISTANCE`).
pub const PROP_LOD_DISTANCES_M: [f32; 2] = [100.0, 220.0];

/// How many optional props of a thinnable kind a building keeps, in percent.
const KEPT_PERCENT: u64 = 85;

/// The height the tree models are modelled at: a tree of `height` scales by `height / 6`.
const TREE_MODEL_HEIGHT_M: f32 = 6.0;

/// The length a fence segment is modelled at: a fence of `length` scales by `length / 2`.
const FENCE_MODEL_LENGTH_M: f32 = 2.0;

/// Props only cast shadows in the nearest cascade: they are small, and the farther cascades
/// would pay a draw per prop kind per chunk for a shadow a pixel wide.
pub const PROP_SHADOW_CASCADES: u8 = 0b1;

/// The prop kinds of `assets/models/props/manifest.tsv`: several keys (`tree`, `tree_round`) can
/// share one model, which is then one kind.
#[derive(Debug, Default)]
pub struct PropKinds {
    /// Under `assets/models`, one per model.
    files: Vec<String>,
    by_key: BTreeMap<String, usize>,
}

impl PropKinds {
    pub fn get() -> &'static Self {
        static KINDS: OnceLock<PropKinds> = OnceLock::new();
        KINDS.get_or_init(|| {
            Self::parse(MANIFEST).unwrap_or_else(|error| {
                log::error!("prop manifest: {error}");
                Self::default()
            })
        })
    }

    /// Tab separated `key file sha256` lines; `#` starts a comment.
    pub fn parse(manifest: &str) -> Result<Self, String> {
        let mut kinds = Self::default();
        for (number, line) in manifest.lines().enumerate() {
            if line.trim().is_empty() || line.starts_with('#') {
                continue;
            }
            let at = |what: &str| format!("line {}: {what}", number + 1);
            let fields: Vec<_> = line.split('\t').collect();
            let [key, file, sha] = fields[..] else {
                return Err(at("expected 3 fields"));
            };
            if sha.len() != 64 || !sha.bytes().all(|byte| byte.is_ascii_hexdigit()) {
                return Err(at("sha256 is not 64 hex digits"));
            }
            let kind = match kinds.files.iter().position(|known| known == file) {
                Some(kind) => kind,
                None => {
                    kinds.files.push(file.to_owned());
                    kinds.files.len() - 1
                }
            };
            if kinds.by_key.insert(key.to_owned(), kind).is_some() {
                return Err(at("duplicate key"));
            }
        }
        Ok(kinds)
    }

    /// The model files, by kind.
    pub fn files(&self) -> &[String] {
        &self.files
    }

    pub fn kind(&self, key: &str) -> Option<usize> {
        self.by_key.get(key).copied()
    }
}

/// Kinds that are runs or landmarks of a building: dropping one would leave a hole in a fence or
/// take a slide off a playground, so they are never thinned.
fn always_kept(kind: &str) -> bool {
    matches!(
        kind,
        "fence_segment"
            | "hedge_segment"
            | "log_pile"
            | "plank_stack"
            | "fountain"
            | "basketball_hoop"
            | "climbing_frame"
            | "slide"
            | "swing_set"
            | "sandbox"
    )
}

/// An empty of a building model, resolved to a prop model and a scale.
#[derive(Debug, Clone, PartialEq)]
pub struct PropPoint {
    /// The empty's name, `prop_<kind>_<nn>`: with the building, the prop's identity.
    pub name: Arc<str>,
    /// The `nn` of the name; it counts per kind.
    pub index: u32,
    /// The prop model, as `PropKinds::files` index.
    pub kind: usize,
    pub optional: bool,
    /// May be left out by `kept`: optional, and not part of a run or a landmark.
    pub thinnable: bool,
    /// In the building model's frame.
    pub pos: Vec3,
    pub yaw: f32,
    /// Uniform, relative to the prop model as authored.
    pub scale: f32,
}

/// Resolves an empty against the prop models, with the scale its extras ask for: trees by
/// height, fence segments by length. `None` when no model exists for its kind (`prop`, when
/// given, is tried first: it names the tree species).
///
/// The scale is uniform, as instancing is: a fence of another height than its model keeps the
/// model's height and a log pile keeps its length.
pub fn resolve(kinds: &PropKinds, empty: &PropAttachment) -> Option<PropPoint> {
    let kind = empty
        .prop
        .as_deref()
        .and_then(|key| kinds.kind(key))
        .or_else(|| kinds.kind(&empty.kind))?;
    let scale = match empty.kind.as_str() {
        "small_tree" | "tree" => empty.height.map(|height| height / TREE_MODEL_HEIGHT_M),
        "fence_segment" => empty.length.map(|length| length / FENCE_MODEL_LENGTH_M),
        _ => None,
    };
    let scale = scale
        .filter(|scale| scale.is_finite() && *scale > 0.0)
        .unwrap_or(1.0);
    Some(PropPoint {
        name: empty.name.as_str().into(),
        index: empty.index,
        kind,
        optional: empty.optional,
        thinnable: empty.optional && !always_kept(&empty.kind),
        pos: empty.pos,
        yaw: empty.yaw,
        scale,
    })
}

/// FNV-1a: a hash of a name that is the same in every build, unlike `DefaultHasher`'s.
pub(super) fn name_hash(name: &str) -> u64 {
    name.bytes().fold(0xcbf2_9ce4_8422_2325, |hash, byte| {
        (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3)
    })
}

/// Prop names are local to a model. Prefix them with the unit's position on a terrace.
pub(crate) fn terrace_prop_name(unit: usize, name: &str) -> Arc<str> {
    let suffix = name.strip_prefix("prop_").unwrap_or(name);
    let qualified = format!("prop_{unit}_{suffix}");
    if RemovedProps::valid_name(&qualified) {
        qualified.into()
    } else {
        format!("prop_{unit}_{:016x}", name_hash(name)).into()
    }
}

/// Whether `building` keeps its optional prop `name`: a fixed hash of the two, so the same
/// building draws the same props in every session and after every chunk rebuild.
pub fn kept(building: BuildingID, name: &str) -> bool {
    let key = building.data().as_ffi();
    mix(key ^ mix(name_hash(name))) % 100 < KEPT_PERCENT
}

/// A prop placed in the world.
#[derive(Clone)]
pub struct PlacedProp {
    pub kind: usize,
    pub building: BuildingID,
    /// The building model the prop belongs to (its manifest name), as in `PropPick::model`.
    pub model: Arc<str>,
    pub name: Arc<str>,
    pub optional: bool,
    pub instance: MeshInstance,
}

/// What a chunk made of its buildings' empties.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct PropCounts {
    /// Empties of the placed buildings' models.
    pub empties: usize,
    pub placed: usize,
    /// Left out by `kept`.
    pub thinned: usize,
}

impl std::ops::AddAssign for PropCounts {
    fn add_assign(&mut self, other: Self) {
        self.empties += other.empties;
        self.placed += other.placed;
        self.thinned += other.thinned;
    }
}

/// Places the props of a building model on the building instance drawn at `pos` with `dir` (the
/// model's +X, its length the uniform scale), the way the instanced mesh shader places the model.
/// `tint` is the building's. Thinned props are counted and not returned.
pub fn place(
    points: &[PropPoint],
    model: &Arc<str>,
    building: BuildingID,
    pos: Vec3,
    dir: Vec3,
    tint: LinearColor,
) -> (Vec<PlacedProp>, PropCounts) {
    let mut counts = PropCounts {
        empties: points.len(),
        ..Default::default()
    };
    let scale = dir.mag();
    let Some(along) = dir.xy().try_normalize() else {
        return (Vec::new(), counts);
    };
    let across = Vec2::new(-along.y, along.x);
    let mut placed = Vec::with_capacity(points.len());
    for point in points {
        if point.thinnable && !kept(building, &point.name) {
            counts.thinned += 1;
            continue;
        }
        let offset = (along * point.pos.x + across * point.pos.y) * scale;
        let (sin, cos) = point.yaw.sin_cos();
        let facing = Vec2::new(cos * along.x - sin * along.y, sin * along.x + cos * along.y);
        placed.push(PlacedProp {
            kind: point.kind,
            building,
            model: model.clone(),
            name: point.name.clone(),
            optional: point.optional,
            instance: MeshInstance {
                pos: pos + offset.z(point.pos.z * scale),
                dir: (facing * (scale * point.scale)).z0(),
                tint,
                occ: 0.0,
            },
        });
    }
    counts.placed = placed.len();
    (placed, counts)
}

/// A prop instance a chunk places, with the world box of its model for hovering it.
#[derive(Clone)]
pub struct PropPick {
    pub building: BuildingID,
    /// The manifest name of the building's model (`BuildingModel::name`), not its index: the
    /// index changes with a re-sync. A name is only unique within its model (a redo of the
    /// model may renumber it), so a stored prop is (building, model, name) and is dropped when
    /// the building's model is no longer the one it was stored for.
    pub model: Arc<str>,
    pub name: Arc<str>,
    pub kind: usize,
    pub optional: bool,
    pub instance: MeshInstance,
    /// The prop model's own bounds, which `instance` places in the world.
    pub local: AABB3,
    pub aabb: AABB3,
}

impl PropPick {
    /// The corners of the prop's box as it stands, turned with its building: the highlight.
    /// `grow` is in meters.
    pub fn corners(&self, grow: f32) -> [Vec3; 8] {
        let grow = grow / self.instance.dir.mag();
        world_corners(&self.instance, &self.local.expand(grow))
    }

    /// Whether the player removed this prop from its building's lot.
    pub fn is_removed(&self, removed: &RemovedProps) -> bool {
        removed.is_removed(self.building, &self.model, &self.name)
    }

    /// The prop's kind as a player reads it: `prop_fence_segment_03` is a "fence segment".
    pub fn label(&self) -> String {
        label(&self.name)
    }
}

/// `prop_bench_01` is a "bench", `prop_fence_segment_03` a "fence segment".
pub fn label(name: &str) -> String {
    let kind = name.strip_prefix("prop_").unwrap_or(name);
    let kind = match kind.rsplit_once('_') {
        Some((kind, index)) if index.bytes().all(|byte| byte.is_ascii_digit()) => kind,
        _ => kind,
    };
    kind.replace('_', " ")
}

/// The eight corners of `local` (the prop model's bounds) placed by `instance`. The index is
/// `4 * x + 2 * y + z` with each 0 for the low side and 1 for the high one.
pub fn world_corners(instance: &MeshInstance, local: &AABB3) -> [Vec3; 8] {
    let scale = instance.dir.mag();
    let along = instance.dir.xy() / scale;
    let across = Vec2::new(-along.y, along.x);
    std::array::from_fn(|i| {
        let pick = |low: f32, high: f32, bit: usize| if i >> bit & 1 == 1 { high } else { low };
        let (x, y, z) = (
            pick(local.ll.x, local.ur.x, 2),
            pick(local.ll.y, local.ur.y, 1),
            pick(local.ll.z, local.ur.z, 0),
        );
        let offset = (along * x + across * y) * scale;
        instance.pos + offset.z(z * scale)
    })
}

/// The world box of a prop instance whose model fills `local` (the prop model's own bounds).
pub fn world_aabb(instance: &MeshInstance, local: &AABB3) -> AABB3 {
    let corners = world_corners(instance, local);
    corners[1..]
        .iter()
        .fold(AABB3::new(corners[0], corners[0]), |aabb, &corner| {
            aabb.union_vec(corner)
        })
}

/// Side of the square cells the props of a chunk are batched in, in meters. A batch is culled and
/// given its LOD by its distance to the camera, so it has to be small next to the distances
/// (`OPTIONAL_PROP_DISTANCE_M`, `PROP_LOD_DISTANCES_M`): a whole chunk is 1 km across.
pub const PROP_CELL_M: f32 = 128.0;

/// The cell of a prop at `pos`.
pub fn prop_cell(pos: Vec3) -> (i32, i32) {
    let cell = |meters: f32| (meters / PROP_CELL_M).floor() as i32;
    (cell(pos.x), cell(pos.y))
}

/// The props of a model's document that the renderer is to instance, or why it cannot: `None`
/// when the model carries its props baked (or has none), an error when one of its empties has
/// no prop model that `loaded` says is drawable, in which case the model is better drawn baked
/// than with a yard that is missing a bench.
pub fn props_of(
    document: &engine::gltf::Document,
    kinds: &PropKinds,
    loaded: impl Fn(usize) -> bool,
) -> Result<Option<Vec<PropPoint>>, String> {
    if engine::meshload::props_baked(document) {
        return Ok(None);
    }
    let mut points = Vec::new();
    for empty in &engine::meshload::attachments(document).props {
        let point = resolve(kinds, empty)
            .ok_or_else(|| format!("no prop model for {} ({})", empty.name, empty.kind))?;
        if !loaded(point.kind) {
            return Err(format!(
                "the prop model {} of {} did not load",
                kinds.files()[point.kind],
                empty.name
            ));
        }
        points.push(point);
    }
    Ok((!points.is_empty()).then_some(points))
}

/// The props of one cell, as the chunk placed them (before the removed ones are left out), and
/// the box around them all.
#[derive(Clone)]
pub struct CellProps {
    pub bounds: AABB3,
    /// The box around the origins of the optional props of each prop model: the cell has one
    /// optional batch per model, and each is culled by its own box (`OPTIONAL_PROP_DISTANCE_M`
    /// from the nearest origin).
    pub optional_origins: BTreeMap<usize, AABB3>,
    pub picks: Vec<PropPick>,
}

impl CellProps {
    /// Whether the optional props of prop model `kind` in this cell are drawn for a camera at
    /// `camera`: the renderer culls their batch by its distance to the box around their origins.
    fn optional_drawn(&self, kind: usize, camera: Vec3) -> bool {
        self.optional_origins.get(&kind).is_some_and(|origins| {
            let nearest = Vec3::new(
                camera.x.clamp(origins.ll.x, origins.ur.x),
                camera.y.clamp(origins.ll.y, origins.ur.y),
                camera.z.clamp(origins.ll.z, origins.ur.z),
            );
            (camera - nearest).mag() <= OPTIONAL_PROP_DISTANCE_M
        })
    }
}

/// The props one chunk places, by cell: what is drawn of a cell is `drawn`, and what a hover
/// can find in it is `pick`. A removal never rebuilds the chunk, only the cells it changes
/// (`changed_cells`).
#[derive(Default, Clone)]
pub struct ChunkProps {
    pub cells: BTreeMap<(i32, i32), CellProps>,
    pub counts: PropCounts,
}

impl ChunkProps {
    /// Bins `picks` by the cell their instance stands in.
    pub fn new(picks: Vec<PropPick>, counts: PropCounts) -> Self {
        let mut cells: BTreeMap<(i32, i32), CellProps> = BTreeMap::new();
        for pick in picks {
            let cell = cells
                .entry(prop_cell(pick.instance.pos))
                .or_insert_with(|| CellProps {
                    bounds: pick.aabb,
                    optional_origins: BTreeMap::new(),
                    picks: Vec::new(),
                });
            cell.bounds = cell.bounds.union(pick.aabb);
            if pick.optional {
                let origin = pick.instance.pos;
                cell.optional_origins
                    .entry(pick.kind)
                    .and_modify(|origins| *origins = origins.union_vec(origin))
                    .or_insert(AABB3::new(origin, origin));
            }
            cell.picks.push(pick);
        }
        Self { cells, counts }
    }

    /// What `cell` draws: its props that the player did not remove.
    pub fn drawn<'a>(
        &'a self,
        cell: (i32, i32),
        removed: &'a RemovedProps,
    ) -> impl Iterator<Item = &'a PropPick> + 'a {
        self.cells
            .get(&cell)
            .into_iter()
            .flat_map(|cell| &cell.picks)
            .filter(move |pick| !pick.is_removed(removed))
    }

    /// The cells whose drawn props differ between two sets of removed props: the only ones a
    /// change of the set has to rebuild.
    pub fn changed_cells(&self, before: &RemovedProps, after: &RemovedProps) -> Vec<(i32, i32)> {
        self.cells
            .iter()
            .filter(|(_, cell)| {
                cell.picks
                    .iter()
                    .any(|pick| pick.is_removed(before) != pick.is_removed(after))
            })
            .map(|(&cell, _)| cell)
            .collect()
    }

    /// The nearest prop the ray hits within `range` that is not removed. A ray starts at the
    /// camera, and the optional props are culled from far away, so they cannot be picked there.
    pub fn pick(
        &self,
        removed: &RemovedProps,
        ray: Ray3,
        range: &RangeInclusive<f32>,
    ) -> Option<(f32, &PropPick)> {
        let hit = |bounds: AABB3| box_depth(ray, bounds).filter(|depth| range.contains(depth));
        self.cells
            .values()
            .filter(|cell| hit(cell.bounds).is_some())
            .flat_map(|cell| {
                cell.picks
                    .iter()
                    .filter(move |pick| !pick.optional || cell.optional_drawn(pick.kind, ray.from))
            })
            .filter(|pick| !pick.is_removed(removed))
            .filter_map(|pick| Some((hit(pick.aabb)?, pick)))
            .min_by(|a, b| {
                a.0.total_cmp(&b.0)
                    .then_with(|| a.1.building.cmp(&b.1.building))
                    .then_with(|| a.1.name.cmp(&b.1.name))
            })
    }
}

/// The nearest prop of `chunks` the ray hits within `range`.
pub fn pick_prop<'a>(
    chunks: impl IntoIterator<Item = &'a ChunkProps>,
    removed: &RemovedProps,
    ray: Ray3,
    range: &RangeInclusive<f32>,
) -> Option<(f32, &'a PropPick)> {
    chunks
        .into_iter()
        .filter_map(|chunk| chunk.pick(removed, ray, range))
        .min_by(|a, b| {
            a.0.total_cmp(&b.0)
                .then_with(|| a.1.building.cmp(&b.1.building))
                .then_with(|| a.1.name.cmp(&b.1.name))
        })
}

/// Which set of chunks a rebuilt prop cell belongs to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PropLayer {
    Cache,
    Staged,
}

/// What a change of the removed props costs: the cells to build, once each, and the staged
/// chunks that take the cells of their drawn twin instead of building them again.
#[derive(Debug, PartialEq, Eq)]
pub struct RemovedPlan<K> {
    pub builds: Vec<(PropLayer, K, (i32, i32))>,
    pub copies: Vec<K>,
}

/// Plans `set_removed` for the drawn chunks and the ones being staged. A staged chunk whose
/// props are the very ones of the drawn chunk of the same key (`shares_drawn`: it was cloned
/// from it and had no building rebuild since) has the same changed cells and the same batches,
/// so it copies them from the drawn one.
pub fn plan_set_removed<'a, K: Copy>(
    drawn: impl IntoIterator<Item = (K, &'a ChunkProps)>,
    staged: impl IntoIterator<Item = (K, &'a ChunkProps, bool)>,
    before: &RemovedProps,
    after: &RemovedProps,
) -> RemovedPlan<K> {
    let mut plan = RemovedPlan {
        builds: Vec::new(),
        copies: Vec::new(),
    };
    for (key, props) in drawn {
        for cell in props.changed_cells(before, after) {
            plan.builds.push((PropLayer::Cache, key, cell));
        }
    }
    for (key, props, shares_drawn) in staged {
        let cells = props.changed_cells(before, after);
        if shares_drawn {
            if !cells.is_empty() {
                plan.copies.push(key);
            }
        } else {
            for cell in cells {
                plan.builds.push((PropLayer::Staged, key, cell));
            }
        }
    }
    plan
}

#[cfg(test)]
mod tests {
    use super::*;
    use geom::vec3;
    use slotmapd::KeyData;
    use std::collections::BTreeMap;

    const SHA: &str = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";

    fn building(n: u64) -> BuildingID {
        BuildingID::from(KeyData::from_ffi(n << 32 | 1))
    }

    fn empty(kind: &str, index: u32) -> PropAttachment {
        PropAttachment {
            name: format!("prop_{kind}_{index:02}"),
            index,
            kind: kind.to_owned(),
            optional: true,
            prop: None,
            height: None,
            length: None,
            pos: Vec3::ZERO,
            yaw: 0.0,
        }
    }

    fn kinds() -> PropKinds {
        let rows = [
            ("bench", "props/bench/bench.glb"),
            ("bollard", "props/bollard/bollard.glb"),
            ("fence_segment", "props/fence_segment/fence_segment.glb"),
            ("small_tree", "props/small_tree/small_tree.glb"),
            ("tree", "props/tree_round/tree_round.glb"),
            ("tree_pine", "props/tree_pine/tree_pine.glb"),
            ("tree_round", "props/tree_round/tree_round.glb"),
        ];
        let text: String = rows
            .iter()
            .map(|(key, file)| format!("{key}\t{file}\t{SHA}\n"))
            .collect();
        PropKinds::parse(&text).unwrap()
    }

    fn model() -> Arc<str> {
        "office_high".into()
    }

    /// A prop that is always drawn (not optional).
    fn point(kind: &str, index: u32, pos: Vec3, yaw: f32) -> PropPoint {
        PropPoint {
            optional: false,
            thinnable: false,
            ..optional_point(kind, index, pos, yaw)
        }
    }

    fn optional_point(kind: &str, index: u32, pos: Vec3, yaw: f32) -> PropPoint {
        resolve(
            &kinds(),
            &PropAttachment {
                pos,
                yaw,
                ..empty(kind, index)
            },
        )
        .unwrap()
    }

    #[test]
    fn every_unbaked_model_resolves_all_its_props_to_unique_names() {
        use crate::rendering::building_models::BuildingModels;
        use engine::meshload::{attachments, load_mesh_geometry, props_baked};

        let assets = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../assets");
        let kinds = PropKinds::get();
        let (mut unbaked, mut props) = (0, 0);
        for model in BuildingModels::get().models() {
            if !model.file.ends_with(".noprops.glb") {
                continue;
            }
            let (document, _) = load_mesh_geometry(&assets, std::path::Path::new(&model.file))
                .unwrap_or_else(|error| panic!("{}: {error:?}", model.file));
            assert!(!props_baked(&document), "{}", model.file);
            let empties = attachments(&document).props;
            // The `nn` counts per kind, so only the whole name tells two props apart.
            let mut names: Vec<_> = empties.iter().map(|empty| empty.name.as_str()).collect();
            names.sort_unstable();
            names.dedup();
            assert_eq!(
                names.len(),
                empties.len(),
                "{}: prop names repeat",
                model.file
            );
            for empty in &empties {
                assert!(
                    resolve(kinds, empty).is_some(),
                    "{}: no prop model for {}",
                    model.file,
                    empty.name
                );
            }
            unbaked += 1;
            props += empties.len();
        }
        assert!(
            unbaked > 400 && props > 1000,
            "{unbaked} unbaked models, {props} props"
        );
    }

    /// What the props of a saved city come to: per building the model, its empties and what
    /// `place` keeps, and the totals. Not a check:
    /// `EGR_SLOT_ROOT=<dir with the slots> EGR_SLOTS=showcase_city cargo test -p native_app
    /// report_props_in_saved_cities -- --ignored --nocapture`. `EGR_PROPS_VERBOSE=1` also lists
    /// every prop with its position.
    #[test]
    #[ignore = "reads saved cities from EGR_SLOT_ROOT"]
    fn report_props_in_saved_cities() {
        use crate::rendering::building_models::{placement, BuildingModels};
        use common::saveload::SlotId;
        use engine::meshload::{attachments, load_mesh_geometry, props_baked};
        use simulation::Simulation;

        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let root = std::env::var("EGR_SLOT_ROOT").expect("EGR_SLOT_ROOT");
        let slots = std::env::var("EGR_SLOTS").expect("EGR_SLOTS");
        let assets = std::path::Path::new("assets");
        let (models, kinds) = (BuildingModels::get(), PropKinds::get());
        for slot in slots.split(',') {
            let sim = Simulation::load_from_slot(
                std::path::Path::new(&root),
                &SlotId::new(slot).unwrap(),
            )
            .unwrap();
            let (mut buildings, mut total) = (0, PropCounts::default());
            let mut per_kind: BTreeMap<usize, usize> = BTreeMap::new();
            println!("== {slot}");
            for building in sim.map().buildings().values() {
                let Some(placed) = placement(models, building) else {
                    continue;
                };
                let file = &models.model(placed.model).file;
                let Ok((document, _)) = load_mesh_geometry(assets, std::path::Path::new(file))
                else {
                    continue;
                };
                if props_baked(&document) {
                    continue;
                }
                let points: Vec<_> = attachments(&document)
                    .props
                    .iter()
                    .filter_map(|empty| resolve(kinds, empty))
                    .collect();
                let (props, counts) = place(
                    &points,
                    &models.model(placed.model).name().into(),
                    building.id,
                    placed.pos,
                    placed.dir,
                    placed.tint,
                );
                buildings += 1;
                total += counts;
                for prop in &props {
                    *per_kind.entry(prop.kind).or_default() += 1;
                }
                println!(
                    "building {file} at ({:.0}, {:.0}): {} empties, {} placed, {} thinned",
                    placed.pos.x, placed.pos.y, counts.empties, counts.placed, counts.thinned
                );
                if std::env::var_os("EGR_PROPS_VERBOSE").is_some() {
                    for prop in &props {
                        println!(
                            "  {} at ({:.1}, {:.1}, {:.1})",
                            prop.name,
                            prop.instance.pos.x,
                            prop.instance.pos.y,
                            prop.instance.pos.z
                        );
                    }
                }
            }
            println!("total {slot}: {buildings} unbaked buildings, {total:?}");
            for (kind, count) in per_kind {
                println!("kind {}: {count}", kinds.files()[kind]);
            }
        }
    }

    #[test]
    fn a_placed_prop_knows_its_building_model() {
        let (placed, _) = place(
            &[point("bench", 1, Vec3::ZERO, 0.0)],
            &model(),
            building(1),
            Vec3::ZERO,
            Vec3::X,
            LinearColor::WHITE,
        );
        assert_eq!(&*placed[0].model, "office_high");
    }

    #[test]
    fn cells_are_square_and_run_through_negative_coordinates() {
        assert_eq!(PROP_CELL_M, 128.0);
        assert_eq!(prop_cell(vec3(0.0, 0.0, 9.0)), (0, 0));
        assert_eq!(prop_cell(vec3(127.9, 255.9, 0.0)), (0, 1));
        assert_eq!(prop_cell(vec3(128.0, 256.0, 0.0)), (1, 2));
        assert_eq!(prop_cell(vec3(-0.1, -128.1, 0.0)), (-1, -2));
    }

    /// The props of a building row along a 1 km chunk, batched in cells and drawn the way
    /// `InstancedMeshBuilder::build` plans and `InstancedMesh::visible_lods` picks.
    #[test]
    fn a_camera_culls_and_levels_the_props_by_cell_not_by_chunk() {
        use engine::{batch_lod, plan_draw, LodSelect};
        use std::collections::BTreeMap;

        let points: Vec<_> = (0..50)
            .map(|index| point("bollard", index, vec3(index as f32 * 20.0, 0.0, 0.0), 0.0))
            .collect();
        let (placed, _) = place(
            &points,
            &model(),
            building(3),
            vec3(5.0, 40.0, 0.0),
            Vec3::X,
            LinearColor::WHITE,
        );
        let mut cells: BTreeMap<(i32, i32), Vec<MeshInstance>> = BTreeMap::new();
        for prop in &placed {
            cells
                .entry(prop_cell(prop.instance.pos))
                .or_default()
                .push(prop.instance);
        }
        assert!(cells.len() >= 7, "{} cells", cells.len());
        let lod = LodSelect::Batch(PROP_LOD_DISTANCES_M.to_vec());
        let camera = vec3(5.0, 40.0, 1.7);
        let (mut drawn, mut level0) = (0, 0);
        for instances in cells.values() {
            let (min, max) = instances
                .iter()
                .fold((f32::MAX, f32::MIN), |(min, max), i| {
                    (min.min(i.pos.x), max.max(i.pos.x))
                });
            assert!(max - min < PROP_CELL_M, "a cell spans {} m", max - min);
            let plan = plan_draw(
                &lod,
                Some(OPTIONAL_PROP_DISTANCE_M),
                3,
                instances,
                1.0,
                camera,
                &mut Vec::new(),
            );
            let nearest = (min - camera.x).max(0.0);
            match batch_lod(&plan.batch.unwrap(), 3, camera, true) {
                Some(level) => {
                    drawn += 1;
                    level0 += usize::from(level == 0);
                    assert!(nearest <= OPTIONAL_PROP_DISTANCE_M + 2.0, "{nearest}");
                }
                None => assert!(nearest > OPTIONAL_PROP_DISTANCE_M - 2.0, "{nearest}"),
            }
        }
        // 300 m of a 1 km row, and 100 m at full detail.
        assert!(
            (3..=5).contains(&drawn),
            "{drawn} of {} cells drawn",
            cells.len()
        );
        assert!((1..=2).contains(&level0), "{level0} cells at LOD 0");
    }

    fn unbaked_model() -> (String, engine::gltf::Document) {
        use crate::rendering::building_models::BuildingModels;

        let assets = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../assets");
        let model = BuildingModels::get()
            .models()
            .iter()
            .find(|model| model.file.ends_with(".noprops.glb"))
            .unwrap();
        let (document, _) =
            engine::meshload::load_mesh_geometry(&assets, std::path::Path::new(&model.file))
                .unwrap();
        (model.baked_file(), document)
    }

    #[test]
    fn an_unbaked_model_hands_over_its_props_when_every_prop_model_is_there() {
        let (_, document) = unbaked_model();
        let empties = engine::meshload::attachments(&document).props.len();
        let points = props_of(&document, PropKinds::get(), |_| true)
            .unwrap()
            .expect("an unbaked model has props");
        assert_eq!(points.len(), empties);
    }

    #[test]
    fn a_model_whose_prop_model_is_missing_is_not_instanced() {
        let (_, document) = unbaked_model();
        let first = engine::meshload::attachments(&document).props[0].clone();
        let kind = resolve(PropKinds::get(), &first).unwrap().kind;
        let error = props_of(&document, PropKinds::get(), |loaded| loaded != kind)
            .expect_err("a yard without its bench is not drawn");
        assert!(error.contains(&first.name), "{error}");
        // Nor when the manifest has no model for the kind at all.
        assert!(props_of(&document, &PropKinds::default(), |_| true).is_err());
    }

    #[test]
    fn a_baked_model_leaves_its_props_to_its_meshes() {
        let (baked, _) = unbaked_model();
        let assets = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../assets");
        let (document, _) =
            engine::meshload::load_mesh_geometry(&assets, std::path::Path::new(&baked)).unwrap();
        assert_eq!(props_of(&document, PropKinds::get(), |_| true), Ok(None));
    }

    #[test]
    fn the_street_lamp_and_the_fire_hydrant_are_prop_kinds() {
        let kinds = PropKinds::get();
        let assets = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../assets/models");
        for key in ["street_lamp", "fire_hydrant"] {
            let kind = kinds
                .kind(key)
                .unwrap_or_else(|| panic!("no prop kind {key}"));
            assert!(assets.join(&kinds.files()[kind]).is_file(), "{key}");
            let point = resolve(kinds, &empty(key, 1)).unwrap();
            assert_eq!(point.kind, kind);
        }
    }

    #[test]
    fn keys_sharing_a_model_are_one_kind() {
        let kinds = kinds();
        assert_eq!(kinds.kind("tree"), kinds.kind("tree_round"));
        assert_ne!(kinds.kind("tree_pine"), kinds.kind("tree_round"));
        assert_eq!(kinds.files().len(), 6);
        assert_eq!(kinds.kind("hedge_segment"), None);
    }

    #[test]
    fn a_malformed_prop_manifest_names_the_line() {
        for (text, error) in [
            ("a\tb", "line 1: expected 3 fields"),
            ("\na\tb\tabc", "line 2: sha256 is not 64 hex digits"),
            ("a\tb\tSHA\na\tc\tSHA", "line 2: duplicate key"),
        ] {
            let text = text.replace("SHA", SHA);
            assert_eq!(PropKinds::parse(&text).unwrap_err(), error);
        }
    }

    #[test]
    fn the_repository_manifest_lists_every_prop_model() {
        let kinds = PropKinds::parse(MANIFEST).unwrap();
        let assets = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../assets/models");
        for file in kinds.files() {
            assert!(assets.join(file).is_file(), "{file}");
        }
        for key in [
            "bench",
            "bollard",
            "fence_segment",
            "small_tree",
            "tree",
            "tree_pine",
        ] {
            assert!(kinds.kind(key).is_some(), "{key}");
        }
    }

    #[test]
    fn trees_scale_by_height_and_pick_their_species() {
        let kinds = kinds();
        let pine = PropAttachment {
            prop: Some("tree_pine".to_owned()),
            height: Some(9.0),
            ..empty("small_tree", 1)
        };
        let resolved = resolve(&kinds, &pine).unwrap();
        assert_eq!(Some(resolved.kind), kinds.kind("tree_pine"));
        assert!((resolved.scale - 1.5).abs() < 1e-6);
        // An unknown species falls back to the kind's own model.
        let unknown = PropAttachment {
            prop: Some("tree_palm".to_owned()),
            height: Some(3.0),
            ..empty("small_tree", 2)
        };
        let resolved = resolve(&kinds, &unknown).unwrap();
        assert_eq!(Some(resolved.kind), kinds.kind("small_tree"));
        assert!((resolved.scale - 0.5).abs() < 1e-6);
        // No height, or a nonsensical one: as authored.
        for height in [None, Some(0.0), Some(f32::NAN), Some(-4.0)] {
            let tree = PropAttachment {
                height,
                ..empty("small_tree", 3)
            };
            assert_eq!(resolve(&kinds, &tree).unwrap().scale, 1.0, "{height:?}");
        }
    }

    #[test]
    fn fence_segments_scale_by_length_and_other_props_keep_their_size() {
        let kinds = kinds();
        let fence = PropAttachment {
            length: Some(2.5),
            height: Some(1.8),
            ..empty("fence_segment", 4)
        };
        assert!((resolve(&kinds, &fence).unwrap().scale - 1.25).abs() < 1e-6);
        let bench = PropAttachment {
            length: Some(9.0),
            height: Some(9.0),
            ..empty("bench", 5)
        };
        assert_eq!(resolve(&kinds, &bench).unwrap().scale, 1.0);
        assert!(resolve(&kinds, &empty("gnome", 6)).is_none());
    }

    #[test]
    fn props_stand_where_the_model_puts_them() {
        // The building drawn as authored, at (100, 50), 2 m up.
        let pos = vec3(100.0, 50.0, 2.0);
        let bench = point("bench", 1, vec3(3.0, -4.0, 0.0), 0.0);
        let (placed, counts) = place(
            &[bench],
            &model(),
            building(1),
            pos,
            Vec3::X,
            LinearColor::WHITE,
        );
        assert_eq!(counts.placed, 1);
        assert_eq!(&*placed[0].name, "prop_bench_01");
        let instance = placed[0].instance;
        assert!(
            (instance.pos - vec3(103.0, 46.0, 2.0)).mag() < 1e-5,
            "{:?}",
            instance.pos
        );
        assert!((instance.dir - Vec3::X).mag() < 1e-5);
    }

    #[test]
    fn props_follow_a_rotated_scaled_lot() {
        // The model turned a quarter turn (its +X along world +Y, so its street side -Y faces
        // +X) and shrunk to 0.9, standing at (10, 20).
        let pos = vec3(10.0, 20.0, 3.0);
        let dir = vec3(0.0, 0.9, 0.0);
        // 5 m along the frontage and 8 m out the front (-Y) in the model's frame; the prop
        // itself turned another quarter, and as high as it is wide.
        let tree = PropPoint {
            scale: 2.0,
            ..point(
                "small_tree",
                7,
                vec3(5.0, -8.0, 1.0),
                std::f32::consts::FRAC_PI_2,
            )
        };
        let (placed, _) = place(&[tree], &model(), building(2), pos, dir, LinearColor::WHITE);
        let instance = placed[0].instance;
        // +X -> world +Y and the model's +Y -> world -X: (5, -8) -> (8, 5), times 0.9.
        assert!(
            (instance.pos.x - (10.0 + 8.0 * 0.9)).abs() < 1e-5,
            "{:?}",
            instance.pos
        );
        assert!(
            (instance.pos.y - (20.0 + 5.0 * 0.9)).abs() < 1e-5,
            "{:?}",
            instance.pos
        );
        assert!(
            (instance.pos.z - (3.0 + 0.9)).abs() < 1e-5,
            "{:?}",
            instance.pos
        );
        // The prop's own quarter turn adds to the lot's: +X of the prop is world -X; its
        // length is the lot's scale times its own.
        assert!(
            (instance.dir - vec3(-1.8, 0.0, 0.0)).mag() < 1e-5,
            "{:?}",
            instance.dir
        );
    }

    #[test]
    fn a_degenerate_building_direction_places_nothing() {
        let bench = point("bench", 1, Vec3::ZERO, 0.0);
        let (placed, counts) = place(
            &[bench],
            &model(),
            building(1),
            Vec3::ZERO,
            Vec3::ZERO,
            LinearColor::WHITE,
        );
        assert!(placed.is_empty());
        assert_eq!((counts.empties, counts.placed), (1, 0));
    }

    #[test]
    fn the_tint_is_the_buildings() {
        let tint = LinearColor::new(0.34, 0.34, 0.34, 1.0);
        let bench = point("bench", 1, Vec3::ZERO, 0.0);
        let (placed, _) = place(&[bench], &model(), building(1), Vec3::ZERO, Vec3::X, tint);
        assert_eq!(
            <[f32; 4]>::from(placed[0].instance.tint),
            <[f32; 4]>::from(tint)
        );
    }

    const PINNED: [bool; 12] = [
        true, true, false, true, true, true, true, true, true, true, false, false,
    ];

    #[test]
    fn optional_props_are_kept_by_a_fixed_hash_of_building_and_name() {
        let name = |index: u32| format!("prop_bench_{index:02}");
        // The same pair answers the same, and the answer does not depend on the other props.
        for n in 0..50 {
            for index in 1..8 {
                assert_eq!(
                    kept(building(n), &name(index)),
                    kept(building(n), &name(index))
                );
            }
        }
        // Pinned values: a change of the hash or the rate re-rolls every save's yards.
        let pinned: Vec<bool> = (1..=12)
            .map(|index| kept(building(3), &name(index)))
            .collect();
        assert_eq!(pinned, PINNED, "{pinned:?}");
        // The kind is part of the name: bench 1 and bollard 1 of a building are told apart.
        let kinds: std::collections::BTreeSet<_> = (0..100)
            .map(|n| {
                (
                    kept(building(n), "prop_bench_01"),
                    kept(building(n), "prop_bollard_01"),
                )
            })
            .collect();
        assert_eq!(kinds.len(), 4);
        // Over many pairs the rate is the configured one, and it differs between buildings.
        let total = 20_000u64;
        let kept_count = (0..total)
            .filter(|&n| kept(building(n / 8), &name((n % 8) as u32 + 1)))
            .count() as u64;
        let percent = kept_count * 100 / total;
        assert!(
            (KEPT_PERCENT - 2..=KEPT_PERCENT + 2).contains(&percent),
            "{percent}"
        );
        let patterns: std::collections::BTreeSet<Vec<bool>> = (0..200)
            .map(|n| {
                (1..=8)
                    .map(|index| kept(building(n), &name(index)))
                    .collect()
            })
            .collect();
        assert!(patterns.len() > 20, "{}", patterns.len());
    }

    #[test]
    fn runs_landmarks_and_required_props_are_never_thinned() {
        let kinds = kinds();
        let fence = resolve(&kinds, &empty("fence_segment", 1)).unwrap();
        assert!(fence.optional && !fence.thinnable);
        let required = resolve(
            &kinds,
            &PropAttachment {
                optional: false,
                ..empty("bench", 2)
            },
        )
        .unwrap();
        assert!(!required.thinnable);
        assert!(resolve(&kinds, &empty("bench", 3)).unwrap().thinnable);
        // A whole fence survives, whichever building it is on.
        let run: Vec<_> = (1..=40)
            .map(|index| point("fence_segment", index, vec3(index as f32, 0.0, 0.0), 0.0))
            .collect();
        for n in 0..30 {
            let (placed, counts) = place(
                &run,
                &model(),
                building(n),
                Vec3::ZERO,
                Vec3::X,
                LinearColor::WHITE,
            );
            assert_eq!((placed.len(), counts.thinned), (40, 0));
        }
    }

    #[test]
    fn the_counts_account_for_every_empty() {
        let points: Vec<_> = (1..=200)
            .map(|index| optional_point("bollard", index, vec3(index as f32, 0.0, 0.0), 0.0))
            .collect();
        let (placed, counts) = place(
            &points,
            &model(),
            building(5),
            Vec3::ZERO,
            Vec3::X,
            LinearColor::WHITE,
        );
        assert_eq!(counts.empties, 200);
        assert_eq!(counts.placed, placed.len());
        assert_eq!(counts.placed + counts.thinned, 200);
        assert!(counts.thinned > 0 && counts.placed > counts.thinned);
        // Each placed prop is a pair (building, name) of the empties, once.
        let mut names: Vec<_> = placed
            .iter()
            .map(|p| (p.building, p.name.clone()))
            .collect();
        names.dedup();
        assert_eq!(names.len(), placed.len());
        let mut total = PropCounts::default();
        total += counts;
        total += counts;
        assert_eq!(total.empties, 400);
    }

    #[test]
    fn a_pick_box_wraps_the_rotated_scaled_model() {
        // A 2 x 1 x 3 m prop box, standing at (10, 10), turned a quarter and doubled.
        let local = AABB3::new(vec3(-1.0, -0.5, 0.0), vec3(1.0, 0.5, 3.0));
        let instance = MeshInstance {
            pos: vec3(10.0, 10.0, 1.0),
            dir: vec3(0.0, 2.0, 0.0),
            tint: LinearColor::WHITE,
            occ: 0.0,
        };
        let aabb = world_aabb(&instance, &local);
        // Its length now runs along Y (4 m) and its width along -X (2 m).
        assert!(
            (aabb.ll - vec3(9.0, 8.0, 1.0)).mag() < 1e-5,
            "{:?}",
            aabb.ll
        );
        assert!(
            (aabb.ur - vec3(11.0, 12.0, 7.0)).mag() < 1e-5,
            "{:?}",
            aabb.ur
        );
    }

    fn pick(building: BuildingID, model: &str, name: &str, pos: Vec3) -> PropPick {
        let local = AABB3::new(vec3(-0.5, -0.5, 0.0), vec3(0.5, 0.5, 2.0));
        let instance = MeshInstance {
            pos,
            dir: Vec3::X,
            tint: LinearColor::WHITE,
            occ: 0.0,
        };
        PropPick {
            building,
            model: model.into(),
            name: name.into(),
            kind: 0,
            optional: false,
            aabb: world_aabb(&instance, &local),
            local,
            instance,
        }
    }

    /// Two cells of a chunk: a tree and a bench of building 1 in the first, a tree of building 2
    /// (the same empty name) in the second.
    fn chunk() -> ChunkProps {
        ChunkProps::new(
            vec![
                pick(
                    building(1),
                    "house_2",
                    "prop_tree_01",
                    vec3(10.0, 10.0, 0.0),
                ),
                pick(
                    building(1),
                    "house_2",
                    "prop_bench_01",
                    vec3(20.0, 10.0, 0.0),
                ),
                pick(
                    building(2),
                    "house_2",
                    "prop_tree_01",
                    vec3(200.0, 10.0, 0.0),
                ),
            ],
            PropCounts::default(),
        )
    }

    fn drawn(chunk: &ChunkProps, removed: &RemovedProps) -> Vec<(BuildingID, String)> {
        let mut drawn: Vec<_> = chunk
            .cells
            .keys()
            .flat_map(|&cell| chunk.drawn(cell, removed))
            .map(|pick| (pick.building, pick.name.to_string()))
            .collect();
        drawn.sort();
        drawn
    }

    #[test]
    fn a_chunk_bins_its_props_by_cell() {
        let chunk = chunk();
        assert_eq!(
            chunk.cells.keys().copied().collect::<Vec<_>>(),
            [(0, 0), (1, 0)]
        );
        assert_eq!(chunk.cells[&(0, 0)].picks.len(), 2);
        // The box of a cell holds the boxes of its props.
        let bounds = chunk.cells[&(0, 0)].bounds;
        assert!(bounds.contains(vec3(10.0, 10.0, 1.0)) && bounds.contains(vec3(20.0, 10.0, 1.0)));
        assert!(!bounds.contains(vec3(200.0, 10.0, 1.0)));
    }

    #[test]
    fn a_removed_prop_is_not_in_its_cell_and_only_that_cell_is_rebuilt() {
        let chunk = chunk();
        let none = RemovedProps::default();
        let mut removed = none.clone();
        // Only the tree of building 1: not the tree of building 2 that has the same name, nor
        // the bench of building 1.
        removed.remove(building(1), "house_2", "prop_tree_01");
        assert_eq!(
            drawn(&chunk, &removed),
            [
                (building(1), "prop_bench_01".to_owned()),
                (building(2), "prop_tree_01".to_owned())
            ]
        );
        assert_eq!(drawn(&chunk, &none).len(), 3);
        assert_eq!(chunk.changed_cells(&none, &removed), [(0, 0)]);
        assert_eq!(chunk.changed_cells(&removed, &none), [(0, 0)]);
        assert!(chunk.changed_cells(&removed, &removed.clone()).is_empty());

        // Removing the next one in the same cell is a rebuild of that cell again, not of the
        // other.
        let mut more = removed.clone();
        more.remove(building(1), "house_2", "prop_bench_01");
        assert_eq!(chunk.changed_cells(&removed, &more), [(0, 0)]);
        more.remove(building(2), "house_2", "prop_tree_01");
        assert_eq!(chunk.changed_cells(&removed, &more), [(0, 0), (1, 0)]);
    }

    #[test]
    fn props_removed_for_another_model_stay_drawn() {
        let chunk = chunk();
        let mut removed = RemovedProps::default();
        removed.remove(building(1), "house_1", "prop_tree_01");
        assert_eq!(drawn(&chunk, &removed).len(), 3);
        assert!(chunk
            .changed_cells(&RemovedProps::default(), &removed)
            .is_empty());
    }

    #[test]
    fn a_removal_builds_each_changed_cell_once_even_when_cached_and_staged() {
        let drawn = Arc::new(chunk());
        let other = Arc::new(chunk());
        let none = RemovedProps::default();
        let mut removed = none.clone();
        removed.remove(building(1), "house_2", "prop_tree_01");
        // Chunk 7 is both drawn and staged from the same props: one build, then a copy. Chunk 8
        // is only staged (rebuilt since, with props of its own): it builds its cell itself.
        let plan = plan_set_removed(
            [(7, &*drawn)],
            [(7, &*drawn, true), (8, &*other, false)],
            &none,
            &removed,
        );
        assert_eq!(
            plan,
            RemovedPlan {
                builds: vec![
                    (PropLayer::Cache, 7, (0, 0)),
                    (PropLayer::Staged, 8, (0, 0))
                ],
                copies: vec![7],
            }
        );
        // The twin of a chunk that stays the same is not touched at all.
        let same = plan_set_removed([(7, &*drawn)], [(7, &*drawn, true)], &removed, &removed);
        assert_eq!(same.builds, []);
        assert!(same.copies.is_empty());
    }

    #[test]
    fn optional_props_cannot_be_picked_where_their_cell_is_culled() {
        let mut far = pick(
            building(1),
            "house_2",
            "prop_bin_01",
            vec3(100.0, 10.0, 0.0),
        );
        far.optional = true;
        let chunk = ChunkProps::new(vec![far], PropCounts::default());
        let range = 0.0..=10_000.0;
        let removed = RemovedProps::default();
        let ray = |x: f32| Ray3::new(vec3(x, 10.0, 1.0), Vec3::X);
        // Near enough for the optional batch to be drawn.
        assert!(chunk.pick(&removed, ray(100.0 - 200.0), &range).is_some());
        let edge = 100.0 - OPTIONAL_PROP_DISTANCE_M;
        assert!(chunk.pick(&removed, ray(edge + 1.0), &range).is_some());
        // Past the cull distance the bin is invisible, so a click goes through it.
        assert!(chunk.pick(&removed, ray(edge - 1.0), &range).is_none());
    }

    #[test]
    fn the_highlight_corners_turn_with_the_building() {
        let local = AABB3::new(vec3(-0.5, -1.0, 0.0), vec3(0.5, 1.0, 2.0));
        let mut turned = pick(
            building(1),
            "house_2",
            "prop_bench_01",
            vec3(10.0, 20.0, 0.0),
        );
        turned.local = local;
        // Turned a quarter: the long side (2 m) now runs along x, so the oriented box is a
        // 2 x 1 rectangle where the world-axis box of the same prop is not smaller.
        turned.instance.dir = vec3(0.0, 1.0, 0.0);
        let corners = turned.corners(0.0);
        let near = |a: Vec3, b: Vec3| (a - b).mag() < 1e-4;
        assert!(near(corners[0], vec3(11.0, 19.5, 0.0)), "{:?}", corners[0]);
        assert!(near(corners[7], vec3(9.0, 20.5, 2.0)), "{:?}", corners[7]);
        // Turned an eighth, the oriented box keeps its 1 x 2 footprint while the world box grows.
        turned.instance.dir = vec3(1.0, 1.0, 0.0).normalize();
        let corners = turned.corners(0.0);
        let side = (corners[2] - corners[0]).mag();
        let length = (corners[4] - corners[0]).mag();
        assert!((side - 2.0).abs() < 1e-4 && (length - 1.0).abs() < 1e-4);
        let aabb = world_aabb(&turned.instance, &local);
        assert!(aabb.w() * aabb.h() > 2.0 + 1e-3);
    }

    #[test]
    fn a_hover_picks_the_nearest_prop_that_is_not_removed() {
        let chunk = chunk();
        let mut removed = RemovedProps::default();
        let range = 0.0..=1_000.0;
        // Looking along +X at 1 m height from x = 0: the tree at 10 m is before the bench at 20 m.
        let ray = Ray3::new(vec3(0.0, 10.0, 1.0), Vec3::X);
        let name = |hit: Option<(f32, &PropPick)>| hit.map(|(_, pick)| pick.name.to_string());
        let hit = chunk.pick(&removed, ray, &range);
        assert_eq!(name(hit), Some("prop_tree_01".to_owned()));
        assert!((hit.unwrap().0 - 9.5).abs() < 1e-4);

        removed.remove(building(1), "house_2", "prop_tree_01");
        assert_eq!(
            name(chunk.pick(&removed, ray, &range)),
            Some("prop_bench_01".to_owned())
        );
        // The next chunk's tree is behind the bench; a ray that starts after the bench finds it.
        let after = Ray3::new(vec3(100.0, 10.0, 1.0), Vec3::X);
        let hit = pick_prop([&chunk], &removed, after, &range).unwrap();
        assert_eq!((hit.1.building, hit.0), (building(2), 99.5));

        // The visible range stops the ray at the ground it reaches.
        assert!(pick_prop([&chunk], &removed, ray, &(0.0..=5.0)).is_none());
        // A ray that misses every box picks nothing, in the cell's box or its props'.
        let high = Ray3::new(vec3(0.0, 10.0, 5.0), Vec3::X);
        assert!(pick_prop([&chunk], &RemovedProps::default(), high, &range).is_none());
    }

    /// The models the blender-51 re-sync redid. Their old prop names are in the TSV (read from
    /// the committed `.noprops.glb`s before the sync): a removal saved under a name that is gone
    /// is inert (`PropPick::is_removed` only matches a name that is placed), a name that stays
    /// is the same kind of prop, possibly moved. The test lists what changed and fails when a
    /// re-sync changes the names again without the TSV being updated.
    #[test]
    fn redone_models_keep_or_rename_their_props() {
        use crate::rendering::building_models::BuildingModels;
        use engine::meshload::{attachments, load_mesh_geometry};

        let assets = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../assets");
        let split = |names: &str| -> Vec<String> { names.split(',').map(str::to_owned).collect() };
        // The kind of a full empty name: `prop_bench_01` is `bench`, as the player reads it.
        let kind_of = |name: &str| {
            let kind = name.strip_prefix("prop_").unwrap_or(name);
            match kind.rsplit_once('_') {
                Some((kind, index)) if index.bytes().all(|byte| byte.is_ascii_digit()) => kind,
                _ => kind,
            }
            .to_owned()
        };
        let mut report = Vec::new();
        for line in include_str!("redone_model_props.tsv")
            .lines()
            .filter(|line| !line.starts_with('#'))
        {
            let [model, old, now] = line.split('\t').collect::<Vec<_>>()[..] else {
                panic!("expected 3 fields: {line}");
            };
            let file = &BuildingModels::get()
                .models()
                .iter()
                .find(|known| known.name() == model)
                .unwrap_or_else(|| panic!("{model} left the manifest"))
                .file;
            assert!(file.ends_with(".noprops.glb"), "{model} is drawn baked");
            let (document, _) = load_mesh_geometry(&assets, std::path::Path::new(file)).unwrap();
            let empties = attachments(&document).props;
            let mut current: Vec<_> = empties.iter().map(|empty| empty.name.clone()).collect();
            current.sort();
            assert_eq!(
                current,
                split(now),
                "{model}: its props changed since the TSV"
            );
            let old = split(old);
            let vanished: Vec<_> = old.iter().filter(|name| !current.contains(name)).collect();
            let added: Vec<_> = current.iter().filter(|name| !old.contains(name)).collect();
            // A name that stays is the same kind of prop: the kind parsed from the old name is
            // the kind the model's empty of that name carries.
            for name in old.iter().filter(|name| current.contains(name)) {
                let kind = empties
                    .iter()
                    .find(|empty| empty.name == *name)
                    .unwrap_or_else(|| panic!("{model}: {name} is gone"))
                    .kind
                    .clone();
                assert_eq!(
                    kind_of(name),
                    kind,
                    "{model}: {name} kept its name but changed its kind"
                );
            }
            // A removal stored under a vanished name matches no placed prop.
            let id = building(1);
            let mut removed = RemovedProps::default();
            for name in &vanished {
                removed.remove(id, model, name);
            }
            let placed = current
                .iter()
                .filter(|name| removed.is_removed(id, model, name))
                .count();
            assert_eq!(placed, 0, "{model}");
            report.push(format!("{model}: vanished {vanished:?}, added {added:?}"));
        }
        assert_eq!(report.len(), 7);
        println!("{}", report.join("\n"));
    }

    /// A cell has one optional batch per prop model, and each is culled by its own origins: a far
    /// bench cannot be picked because a tree of the same cell is near.
    #[test]
    fn an_optional_prop_is_pickable_by_the_distance_of_its_own_models_batch() {
        let optional = |kind: usize, name: &str, pos: Vec3| PropPick {
            kind,
            optional: true,
            ..pick(building(1), "house_2", name, pos)
        };
        let chunk = ChunkProps::new(
            vec![
                optional(0, "prop_tree_01", vec3(10.0, 10.0, 0.0)),
                optional(1, "prop_bench_01", vec3(120.0, 10.0, 0.0)),
            ],
            PropCounts::default(),
        );
        assert_eq!(chunk.cells.len(), 1);
        let cell = &chunk.cells[&(0, 0)];
        assert_eq!(cell.optional_origins.len(), 2);
        // From x = -200 the tree is 210 m away and drawn, the bench 320 m and culled.
        let camera = vec3(-200.0, 10.0, 1.0);
        assert!(cell.optional_drawn(0, camera));
        assert!(!cell.optional_drawn(1, camera));
        let ray = Ray3::new(camera, Vec3::X);
        let (_, hit) = chunk
            .pick(&RemovedProps::default(), ray, &(0.0..=1_000.0))
            .unwrap();
        assert_eq!(&*hit.name, "prop_tree_01");
        // With the tree removed the bench is behind the ray, but it is not drawn: no hit.
        let mut removed = RemovedProps::default();
        removed.remove(building(1), "house_2", "prop_tree_01");
        assert!(chunk.pick(&removed, ray, &(0.0..=1_000.0)).is_none());
    }

    #[test]
    fn a_prop_reads_as_its_kind() {
        assert_eq!(label("prop_bench_01"), "bench");
        assert_eq!(label("prop_fence_segment_12"), "fence segment");
        assert_eq!(label("prop_swing_set"), "swing set");
    }
}
