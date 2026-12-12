//! Player-attached building modules (MODULES stage 1: the fire bay extension).
//!
//! The player places a CORE building, then bolts manifest modules onto the snap points its
//! asset carries. A module is not a building: it never enters the spatial map, the electricity
//! graph or the lot logic. The simulation keeps one record per attachment — the manifest kind,
//! the core snap it occupies and the world-space ground claim it lays — in an optional saved
//! resource, and protects that claim through the service-frontage index the same way a
//! commissioned apron protects its footprints.
//!
//! Module kinds are manifest-only: they have no prototype entry and leave the registry
//! fingerprint untouched, so stock saves keep loading. The sim effect of a kind (a fire bay)
//! is owned by the game code, keyed by [`ModuleKind`].

use std::collections::BTreeMap;

use geom::{Vec2, OBB};
use serde::{Deserialize, Serialize};

use crate::map::{Building, BuildingID, RoadID};
use crate::Simulation;

/// Most modules one building can carry: more than any core has snap points today.
pub const MAX_MODULES_PER_BUILDING: usize = 8;
/// Most buildings that can hold modules: a save with more is refused, so a write stops there.
pub const MAX_BUILDINGS_WITH_MODULES: usize = 65_536;
/// The service-frontage slot base module guards occupy. Apron bays use 0..MAX_FIRE_BAYS, so
/// 128 + snap never collides with an apron key.
pub const MODULE_GUARD_SLOT_BASE: u8 = 128;

/// A module kind from the asset manifest (`modules/<family>/<module>`).
///
/// Kinds are manifest-only (no prototype, fingerprint-neutral); the GAME owns each kind's sim
/// effect, keyed by this enum.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum ModuleKind {
    /// `modules/fire/fire_mod_bay`: a 10×20 m truck bay that needs street frontage.
    FireBay,
}

impl ModuleKind {
    /// The manifest family the kind belongs to; the core that accepts it.
    pub fn family(&self) -> &'static str {
        match self {
            ModuleKind::FireBay => "fire",
        }
    }

    /// The manifest asset name under `modules/<family>/`.
    pub fn name(&self) -> &'static str {
        match self {
            ModuleKind::FireBay => "fire_mod_bay",
        }
    }

    /// Whether the kind needs street frontage on the side it attaches to.
    pub fn needs_frontage(&self) -> bool {
        match self {
            ModuleKind::FireBay => true,
        }
    }

    /// The module-local footprint in metres: `[depth away from the core, width along the wall]`,
    /// multiples of 5 m per the asset contract.
    pub fn footprint(&self) -> [f32; 2] {
        match self {
            ModuleKind::FireBay => [10.0, 20.0],
        }
    }

    /// The manifest `accepts` category the kind needs from a core snap.
    pub fn accepts_category(&self) -> &'static str {
        if self.needs_frontage() {
            "frontage"
        } else {
            "wing"
        }
    }
}

/// One snap point of a core building, mirroring the delivered Blender manifest
/// (`modules/fire` → `fire_core`). Positions are core-local metres: +x is the right of the
/// front, +y the back (away from the street); `yaw` is the manifest snap yaw in degrees
/// (right 0, back 90, left 180, front 270) with the core's local +x pointing out of the core.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CoreSnap {
    pub name: &'static str,
    pub pos: [f32; 2],
    pub yaw: u16,
    pub accepts: &'static [&'static str],
    pub max_size: [f32; 2],
}

/// The fire core's snaps as delivered 2026-12-08 (`fire_core` 20×20).
pub const FIRE_CORE_SNAPS: &[CoreSnap] = &[
    CoreSnap {
        name: "snap_right_01",
        pos: [10.0, 0.0],
        yaw: 0,
        accepts: &["frontage", "wing"],
        max_size: [10.0, 20.0],
    },
    CoreSnap {
        name: "snap_left_01",
        pos: [-10.0, 0.0],
        yaw: 180,
        accepts: &["wing"],
        max_size: [10.0, 20.0],
    },
    CoreSnap {
        name: "snap_back_01",
        pos: [0.0, 10.0],
        yaw: 90,
        accepts: &["yard", "wing"],
        max_size: [10.0, 20.0],
    },
];

/// The snap table of the core that accepts `kind`. Stage 1 ships the fire family only.
pub fn core_snaps(kind: ModuleKind) -> &'static [CoreSnap] {
    match kind.family() {
        "fire" => FIRE_CORE_SNAPS,
        _ => &[],
    }
}

/// Rotate 90° counter-clockwise, the manifest's positive yaw sense (right 0 → back 90).
fn rotate_ccw(v: Vec2) -> Vec2 {
    Vec2::new(-v.y, v.x)
}

/// The world-space ground claim of `kind` bolted to snap `snap` of the core `building`, or
/// `None` when the snap does not exist, refuses the kind's `accepts` category or the kind is
/// too large for it. The core's local frame comes from its door: the front is the direction
/// from the OBB centre through the door, the manifest's +x (right) is the front rotated 90°
/// counter-clockwise and +y (back) points away from the street.
pub fn module_obb(building: &Building, kind: ModuleKind, snap: u8) -> Option<OBB> {
    let snaps = core_snaps(kind);
    let snap = snaps.get(usize::from(snap))?;
    if snap.yaw % 90 != 0 {
        return None;
    }
    let [depth, width] = kind.footprint();
    if depth > snap.max_size[0] || width > snap.max_size[1] {
        return None;
    }
    if !snap.accepts.contains(&kind.accepts_category()) {
        return None;
    }
    let center = building.obb.center();
    let front = (building.door_pos.xy() - center).try_normalize()?;
    // Manifest +x (right) is the front rotated a quarter turn counter-clockwise; the snap's
    // outward direction is the right rotated by its yaw.
    let right = rotate_ccw(front);
    let outward = (0..(u16::from(snap.yaw) / 90 % 4)).fold(right, |dir, _| rotate_ccw(dir));
    let local = Vec2::new(snap.pos[0], snap.pos[1]);
    let back = -front;
    let snap_center = center + right * local.x + back * local.y;
    Some(OBB::new(
        snap_center + outward * (depth * 0.5),
        outward,
        depth,
        width,
    ))
}

/// An attached module: the manifest kind, the core snap point it occupies and the world-space
/// ground claim it lays. `road` is the core's connected road when the module was attached — the
/// service-frontage guard key the claim is protected under.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AttachedModule {
    pub kind: ModuleKind,
    pub snap: u8,
    pub obb: OBB,
    pub road: Option<RoadID>,
}

impl PartialEq for AttachedModule {
    fn eq(&self, other: &Self) -> bool {
        self.kind == other.kind
            && self.snap == other.snap
            && self.obb.corners == other.obb.corners
            && self.road == other.road
    }
}

impl AttachedModule {
    /// The service-frontage guard key protecting this module's claim.
    pub fn guard_key(&self, core: BuildingID) -> Option<(RoadID, BuildingID, u8)> {
        self.road
            .map(|road| (road, core, MODULE_GUARD_SLOT_BASE + self.snap))
    }

    fn valid(&self) -> bool {
        self.snap < MODULE_GUARD_SLOT_BASE
            && self.obb.corners.iter().all(|c| c.x.is_finite() && c.y.is_finite())
            && self.obb.corners.windows(2).any(|pair| pair[0] != pair[1])
            && core_snaps(self.kind)
                .get(usize::from(self.snap))
                .is_some_and(|snap| {
                    snap.accepts.contains(&self.kind.accepts_category())
                        && self.kind.footprint()[0] <= snap.max_size[0]
                        && self.kind.footprint()[1] <= snap.max_size[1]
                })
    }
}

/// The modules bolted to each core building. An absent entry (or an absent resource, as in a
/// save written before modules existed) means no modules.
#[derive(Debug, Default, Clone, Serialize, Deserialize)]
#[serde(
    try_from = "BTreeMap<BuildingID, Vec<AttachedModule>>",
    into = "BTreeMap<BuildingID, Vec<AttachedModule>>"
)]
pub struct BuildingModules {
    by_building: BTreeMap<BuildingID, Vec<AttachedModule>>,
}

impl PartialEq for BuildingModules {
    fn eq(&self, other: &Self) -> bool {
        self.by_building == other.by_building
    }
}

impl From<BuildingModules> for BTreeMap<BuildingID, Vec<AttachedModule>> {
    fn from(modules: BuildingModules) -> Self {
        modules.by_building
    }
}

impl TryFrom<BTreeMap<BuildingID, Vec<AttachedModule>>> for BuildingModules {
    type Error = String;

    fn try_from(by_building: BTreeMap<BuildingID, Vec<AttachedModule>>) -> Result<Self, String> {
        if by_building.len() > MAX_BUILDINGS_WITH_MODULES {
            return Err("too many buildings with modules".into());
        }
        for list in by_building.values() {
            if list.len() > MAX_MODULES_PER_BUILDING {
                return Err("too many modules on one building".into());
            }
            let mut snaps = std::collections::BTreeSet::new();
            for module in list {
                if !module.valid() || !snaps.insert(module.snap) {
                    return Err("invalid attached module".into());
                }
            }
        }
        Ok(Self { by_building })
    }
}

impl BuildingModules {
    /// The modules of `core`, in attachment order.
    pub fn list_of(&self, core: BuildingID) -> Option<&[AttachedModule]> {
        self.by_building.get(&core).map(Vec::as_slice)
    }

    /// The stored list of `core`, whatever its contents: what an undo puts back.
    pub fn set_of(&self, core: BuildingID) -> Option<&Vec<AttachedModule>> {
        self.by_building.get(&core)
    }

    /// How many modules of `kind` `core` carries.
    pub fn count_of(&self, core: BuildingID, kind: ModuleKind) -> usize {
        self.list_of(core)
            .map_or(0, |list| list.iter().filter(|m| m.kind == kind).count())
    }

    /// Append `module`, refusing a duplicate snap or a full building. The caller has prepared
    /// the attachment; this is the write-side bound check.
    pub fn attach(&mut self, core: BuildingID, module: AttachedModule) -> bool {
        if !module.valid() {
            return false;
        }
        if !self.by_building.contains_key(&core)
            && self.by_building.len() >= MAX_BUILDINGS_WITH_MODULES
        {
            return false;
        }
        let list = self.by_building.entry(core).or_default();
        if list.len() >= MAX_MODULES_PER_BUILDING
            || list.iter().any(|m| m.snap == module.snap)
        {
            return false;
        }
        list.push(module);
        true
    }

    /// Remove and return the module at `index`.
    pub fn detach(&mut self, core: BuildingID, index: usize) -> Option<AttachedModule> {
        let list = self.by_building.get_mut(&core)?;
        let module = (index < list.len()).then(|| list.remove(index));
        if list.is_empty() {
            self.by_building.remove(&core);
        }
        module
    }

    /// Put `list` back as the whole entry of `core`: the undo of an attach or a detach.
    pub fn replace(&mut self, core: BuildingID, list: Option<Vec<AttachedModule>>) {
        match list {
            Some(list) if !list.is_empty() => {
                self.by_building.insert(core, list);
            }
            _ => {
                self.by_building.remove(&core);
            }
        }
    }

    /// Drops the entry of a building that is gone.
    pub fn forget(&mut self, core: BuildingID) {
        self.by_building.remove(&core);
    }

    pub fn is_empty(&self) -> bool {
        self.by_building.is_empty()
    }

    pub fn buildings(&self) -> impl Iterator<Item = BuildingID> + '_ {
        self.by_building.keys().copied()
    }
}

/// Registers `module`'s ground claim in the service-frontage index, so new buildings, water
/// edits and road works treat it like a commissioned apron footprint.
pub fn guard(sim: &mut Simulation, core: BuildingID, module: &AttachedModule) {
    if let Some(key) = module.guard_key(core) {
        sim.map_mut().guard_service_frontage(key, [module.obb, module.obb]);
    }
}

/// Releases the guard of one module; a key nobody guards is a no-op.
pub fn unguard(sim: &mut Simulation, core: BuildingID, module: &AttachedModule) {
    if let Some(key) = module.guard_key(core) {
        sim.map_mut().release_service_frontage(key);
    }
}

/// Records `module` on `core` and guards its claim. False when the write-side bounds or the
/// snap occupancy refuse it; the caller has prepared the attachment.
pub fn install(sim: &mut Simulation, core: BuildingID, module: AttachedModule) -> bool {
    if !sim.write::<BuildingModules>().attach(core, module.clone()) {
        return false;
    }
    guard(sim, core, &module);
    true
}

/// Removes the module at `index` from `core` and releases its guard.
pub fn detach(sim: &mut Simulation, core: BuildingID, index: usize) -> Option<AttachedModule> {
    let module = sim.write::<BuildingModules>().detach(core, index)?;
    unguard(sim, core, &module);
    Some(module)
}

/// Unguards the `current` list, puts `next` in its place and guards `next`: the undo or redo
/// of an attach or a detach.
pub fn restore(
    sim: &mut Simulation,
    core: BuildingID,
    current: Option<&Vec<AttachedModule>>,
    next: Option<&Vec<AttachedModule>>,
) {
    if let Some(list) = current {
        for module in list {
            unguard(sim, core, module);
        }
    }
    sim.write::<BuildingModules>()
        .replace(core, next.cloned());
    if let Some(list) = next {
        for module in list {
            guard(sim, core, module);
        }
    }
}

/// Whether `building` is a core whose family accepts modules of `kind` (stage 1: the fire bay
/// needs a fire station core).
fn core_accepts(building: &Building, kind: ModuleKind) -> bool {
    match kind.family() {
        "fire" => crate::services::fire::is_fire_station(building.kind),
        _ => false,
    }
}

/// Rebuilds the ground guards of every loaded module, refusing records that do not match the
/// map: each core must exist and be a core that accepts the module's family, each footprint
/// must be exactly what `module_obb` derives from the core's snap (which also bounds it), and
/// each road reference must be the core's connected road. The guards are derived data and the
/// wire format omits them, so this is the only place they come back after a load. Every record
/// is validated before any guard is installed, so a refused load leaves no partial guards.
pub fn restore_ground_guards(sim: &Simulation) -> Result<(), &'static str> {
    {
        let modules = sim.read::<BuildingModules>();
        if modules.is_empty() {
            return Ok(());
        }
        let map = sim.map();
        for (&core, list) in &modules.by_building {
            let Some(building) = map.get(core) else {
                return Err("module core does not exist");
            };
            for module in list {
                if !core_accepts(building, module.kind) {
                    return Err("module core does not accept the module");
                }
                if module_obb(building, module.kind, module.snap)
                    .is_none_or(|derived| derived.corners != module.obb.corners)
                {
                    return Err("module footprint does not match its snap");
                }
                if module.road != building.connected_road {
                    return Err("module road is not the core's connected road");
                }
            }
        }
    }
    let mut map = sim.map_mut();
    for (&core, list) in &sim.read::<BuildingModules>().by_building {
        for module in list {
            if let Some(key) = module.guard_key(core) {
                map.guard_service_frontage(key, [module.obb, module.obb]);
            }
        }
    }
    Ok(())
}

/// Drops every module of a building that is gone (demolition, removal) and releases their
/// guards. Idempotent: a building without modules changes nothing.
pub fn forget(sim: &mut Simulation, core: BuildingID) {
    let list = sim
        .read::<BuildingModules>()
        .set_of(core)
        .cloned()
        .unwrap_or_default();
    sim.write::<BuildingModules>().forget(core);
    for module in &list {
        unguard(sim, core, module);
    }
}