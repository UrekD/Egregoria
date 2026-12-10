use std::collections::{BTreeMap, BTreeSet};
use std::fmt::{Debug, Formatter};
use std::ops::Deref;

use flat_spatial::grid::GridHandle;
use serde::{Deserialize, Serialize};
use slotmapd::Key;

use egui_inspect::InspectVec2Rotation;
use geom::{Transform, Vec2};
pub use pedestrian::*;
pub use vehicle::*;

use crate::map::{BuildingID, Map, Traversable, TraverseDirection, TraverseKind};
use crate::map_dynamic::Itinerary;
use crate::utils::par::{map_chunks, KernelCtx, KernelRun};
use crate::utils::resources::Resources;
use crate::world::{HumanEnt, HumanID, HumanWork, TrainID, VehicleEnt, VehicleID, VehicleWork};
use crate::{Simulation, World};
use common::FastMap;
use traffic_grid::{Probe, SpatialGrid};

pub mod pedestrian;
pub(crate) mod junction_admission;
pub mod junction_work;
pub mod queue_diagnostics;
pub mod road;
pub mod road_throughput;
pub use road_throughput::{RoadThroughput, RoadUserKind};
pub mod testing_vehicles;
mod traffic_grid;
pub mod traffic_metrics;
mod tram_crossing;
pub mod tram_footprint;
pub mod tram_grant;
pub use tram_footprint::{footprint, footprints_overlap};
use tram_footprint::{footprint_on_route, Footprint};
pub mod train;
mod vehicle;

/// Spawn a service tram at the start of an installed, directed track itinerary.
pub fn spawn_driving_tram(
    sim: &mut Simulation,
    pose: Transform,
    itinerary: Itinerary,
) -> Option<VehicleID> {
    vehicle::spawn_on_route(sim, VehicleKind::Tram, pose, itinerary)
}

#[derive(Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Location {
    Outside,
    Vehicle(VehicleID),
    Building(BuildingID),
    Transit(VehicleID),
    RailTransit(TrainID),
    TransitHeld,
}

impl Location {
    pub fn is_transit(&self) -> bool {
        matches!(
            self,
            Self::Transit(_) | Self::RailTransit(_) | Self::TransitHeld
        )
    }
}
debug_inspect_impl!(Location);

#[derive(Clone, Default, Serialize, Deserialize)]
#[repr(transparent)]
pub struct Speed(pub f32);
debug_inspect_impl!(Speed);

impl Debug for Speed {
    fn fmt(&self, f: &mut Formatter<'_>) -> std::fmt::Result {
        write!(f, "{:.1}m/s", self.0)
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize, Inspect)]
pub enum TransportationGroup {
    Unknown,
    Vehicles,
    Pedestrians,
}

#[derive(Copy, Clone, Serialize, Deserialize, Inspect)]
pub struct TransportState {
    #[inspect(proxy_type = "InspectVec2Rotation")]
    pub dir: Vec2,
    pub speed: f32,
    pub radius: f32,
    pub height: f32,
    pub group: TransportationGroup,
    pub flag: u64,
}

impl Default for TransportState {
    fn default() -> Self {
        Self {
            dir: Vec2::X,
            speed: 0.0,
            radius: 1.0,
            height: 0.0,
            group: TransportationGroup::Unknown,
            flag: 0,
        }
    }
}

#[derive(Serialize, Deserialize)]
#[serde(transparent)]
pub struct TransportGrid {
    grid: SpatialGrid,
    #[serde(skip)]
    humans: ActiveColliders<HumanID>,
    #[serde(skip)]
    vehicles: ActiveColliders<VehicleID>,
    #[serde(skip)]
    traversal_users: Option<TraversalUsers>,
    #[serde(skip)]
    explicit_traversal_watch: bool,
    #[serde(skip)]
    initialized: bool,
    #[serde(skip)]
    admission_refresh: bool,
    #[serde(skip)]
    external_positions_pending: bool,
    #[serde(skip, default = "positions_may_be_pending")]
    untracked_positions: bool,
    #[serde(skip)]
    grid_edits: Vec<(GridHandle, bool)>,
    #[serde(skip)]
    trams: usize,
    #[serde(skip)]
    tram_bodies: FastMap<GridHandle, Footprint>,
    #[serde(skip)]
    tram_approaches: FastMap<GridHandle, Vec<geom::Segment3>>,
}

fn positions_may_be_pending() -> bool {
    // A snapshot can contain unflushed calls to Grid::set_position.
    true
}

/// Whether any handle appears twice. Handles are slot keys, so a bitmap over
/// slot indices is enough; a stale key sharing a live key's index counts as a
/// repeat, which only costs the serial path.
fn shares_a_handle(handles: impl Iterator<Item = GridHandle>) -> bool {
    let mut seen: Vec<u64> = Vec::new();
    for handle in handles {
        let index = owner_slot(handle);
        let (word, bit) = (index / 64, 1u64 << (index % 64));
        if word >= seen.len() {
            seen.resize(word + 1, 0);
        }
        if seen[word] & bit != 0 {
            return true;
        }
        seen[word] |= bit;
    }
    false
}

fn owner_slot(id: impl Key) -> usize {
    id.data().as_ffi() as u32 as usize
}

/// Bidirectional ownership. Slot indices let ordinary movement reuse the
/// mapping without hashing. Each entry retains its owner's generation.
struct ActiveColliders<I> {
    by_slot: Vec<Option<(I, Transporter)>>,
    by_handle: FastMap<GridHandle, I>,
    len: usize,
}

impl<I> Default for ActiveColliders<I> {
    fn default() -> Self {
        Self {
            by_slot: Vec::new(),
            by_handle: FastMap::default(),
            len: 0,
        }
    }
}

impl<I: Key> ActiveColliders<I> {
    fn set(&mut self, slot: usize, owner: Option<(I, Transporter)>) {
        if slot >= self.by_slot.len() {
            if owner.is_none() {
                return;
            }
            self.by_slot.resize(slot + 1, None);
        }
        let entry = &mut self.by_slot[slot];
        if *entry == owner {
            return;
        }
        if let Some((id, old)) = *entry {
            if self.by_handle.get(&old.0) == Some(&id) {
                self.by_handle.remove(&old.0);
            }
            self.len -= 1;
        }
        if let Some((id, collider)) = owner {
            self.by_handle.insert(collider.0, id);
            self.len += 1;
        }
        *entry = owner;
    }

    fn forget(&mut self, handle: GridHandle) {
        if let Some(id) = self.by_handle.get(&handle).copied() {
            self.set(owner_slot(id), None);
        }
    }
}

impl Deref for TransportGrid {
    type Target = SpatialGrid;

    fn deref(&self) -> &Self::Target {
        &self.grid
    }
}

impl Clone for TransportGrid {
    fn clone(&self) -> Self {
        Self {
            grid: self.grid.clone(),
            humans: ActiveColliders::default(),
            vehicles: ActiveColliders::default(),
            traversal_users: self
                .traversal_users
                .as_ref()
                .map(|_| TraversalUsers::default()),
            explicit_traversal_watch: self.explicit_traversal_watch,
            initialized: false,
            admission_refresh: self.admission_refresh,
            external_positions_pending: self.external_positions_pending,
            untracked_positions: self.untracked_positions,
            grid_edits: self.grid_edits.clone(),
            trams: self.trams,
            tram_bodies: self.tram_bodies.clone(),
            tram_approaches: self.tram_approaches.clone(),
        }
    }
}

impl TransportGrid {
    pub fn new(cell_size: i32) -> Self {
        Self {
            grid: SpatialGrid::new(cell_size),
            humans: ActiveColliders::default(),
            vehicles: ActiveColliders::default(),
            traversal_users: None,
            explicit_traversal_watch: false,
            initialized: false,
            admission_refresh: false,
            external_positions_pending: false,
            untracked_positions: false,
            grid_edits: Vec::new(),
            trams: 0,
            tram_bodies: FastMap::default(),
            tram_approaches: FastMap::default(),
        }
    }

    pub fn insert(&mut self, pos: Vec2, state: TransportState) -> GridHandle {
        self.admission_refresh = true;
        self.trams += usize::from(state.radius > tram_footprint::BUS_RADIUS);
        self.grid.insert(pos, state)
    }

    pub(crate) fn restore_tram_bodies(
        &mut self,
        world: &World,
        map: &Map,
        grants: &tram_grant::TramGrants,
    ) {
        self.tram_bodies.clear();
        self.tram_approaches.clear();
        for (id, vehicle) in world.vehicles.iter() {
            if !matches!(vehicle.vehicle.kind, VehicleKind::Tram) {
                continue;
            }
            if let Some(collider) = vehicle.collider {
                let Some((_, state)) = self.grid.get(collider.0) else {
                    continue;
                };
                let claimed = grants
                    .claim(id)
                    .filter(|claim| claim.state == tram_grant::ClaimState::Active)
                    .map(|claim| claim.turn);
                let body = footprint_on_route(map, &vehicle.it, vehicle.trans.pos, state, claimed);
                self.tram_bodies.insert(collider.0, body);
                let reach = state.radius
                    + tram_crossing::arrival_distance(
                        state.speed.max(0.0),
                        MOTION_TICKS as f32 * prototypes::DELTA,
                    )
                    + 2.0;
                self.tram_approaches.insert(
                    collider.0,
                    tram_crossing::approach(map, &vehicle.it, vehicle.trans.pos, reach),
                );
            }
        }
        self.trams = self.tram_bodies.len();
    }

    pub(crate) fn is_tram(&self, handle: GridHandle) -> bool {
        self.tram_bodies.contains_key(&handle)
    }

    pub(crate) fn tram_threat(&self, sweep: &Sweep, priority: bool) -> bool {
        self.tram_bodies.iter().any(|(&handle, &body)| {
            let Some((pos, state)) = self.grid.get(handle) else {
                return false;
            };
            let pos = pos.z(state.height);
            let speed = state.speed.max(0.0);
            let reach = if priority {
                tram_crossing::stopping_distance(speed)
            } else {
                tram_crossing::arrival_distance(speed, MOTION_TICKS as f32 * prototypes::DELTA)
            };
            tram_crossing::body_on_sweep(sweep, pos, body)
                || self
                    .tram_approaches
                    .get(&handle)
                    .and_then(|path| tram_crossing::distance(sweep, path, state.radius))
                    .is_some_and(|distance| distance < reach)
        })
    }

    pub(super) fn set_tram_body(&mut self, handle: GridHandle, body: Footprint) {
        self.tram_bodies.insert(handle, body);
    }

    /// The three collision sections relative to the simulated vehicle centre.
    pub fn tram_body_sections(&self, vehicle: &crate::VehicleEnt) -> Option<[geom::OBB; 3]> {
        if !matches!(vehicle.vehicle.kind, VehicleKind::Tram) {
            return None;
        }
        let handle = vehicle.collider?.0;
        let (_, state) = self.grid.get(handle)?;
        self.body(handle, state).sections(Vec2::ZERO)
    }

    pub(crate) fn body(&self, handle: GridHandle, state: &TransportState) -> Footprint {
        if state.radius <= tram_footprint::BUS_RADIUS {
            return Footprint::Disc(state.radius);
        }
        self.tram_bodies
            .get(&handle)
            .copied()
            .unwrap_or_else(|| footprint(state))
    }

    pub fn max_radius(&self) -> f32 {
        if self.trams != 0 {
            VehicleKind::Tram.body_length() * 0.5 + tram_footprint::TRAM_HALF_WIDTH
        } else {
            tram_footprint::BUS_RADIUS
        }
    }

    pub(super) fn road_query_radius(&self, braking_distance: f32, own: &TransportState) -> f32 {
        let stock_reach = 12.0_f32;
        let body_reach = if self.trams == 0 {
            stock_reach
        } else {
            stock_reach.max(footprint(own).bound() + self.max_radius() + 2.0)
        };
        body_reach + braking_distance
    }

    pub fn set_position(&mut self, handle: GridHandle, pos: Vec2) {
        self.external_positions_pending = true;
        self.grid_edits.push((handle, true));
        self.grid.set_position(handle, pos);
    }

    pub fn get_mut(&mut self, handle: GridHandle) -> Option<(Vec2, &mut TransportState)> {
        let entry = self.grid.get_mut(handle)?;
        self.grid_edits.push((handle, false));
        Some(entry)
    }

    pub fn remove(&mut self, handle: GridHandle) -> Option<TransportState> {
        let state = self.grid.remove(handle)?;
        self.forget_collider(handle);
        if self.trams != 0 {
            self.tram_bodies.remove(&handle);
            self.tram_approaches.remove(&handle);
        }
        self.trams = self
            .trams
            .saturating_sub(usize::from(state.radius > tram_footprint::BUS_RADIUS));
        Some(state)
    }

    pub fn remove_maintain(&mut self, handle: GridHandle) -> Option<TransportState> {
        let state = self.grid.remove_maintain(handle)?;
        self.forget_collider(handle);
        if self.trams != 0 {
            self.tram_bodies.remove(&handle);
            self.tram_approaches.remove(&handle);
        }
        self.trams = self
            .trams
            .saturating_sub(usize::from(state.radius > tram_footprint::BUS_RADIUS));
        Some(state)
    }

    pub fn clear(&mut self) -> impl Iterator<Item = (Vec2, TransportState)> {
        self.humans = ActiveColliders::default();
        self.vehicles = ActiveColliders::default();
        self.traversal_users = self
            .traversal_users
            .as_ref()
            .map(|_| TraversalUsers::default());
        self.initialized = false;
        self.admission_refresh = false;
        self.external_positions_pending = false;
        self.grid_edits.clear();
        self.untracked_positions = false;
        self.trams = 0;
        self.tram_bodies.clear();
        self.grid.clear()
    }

    pub fn maintain(&mut self) {
        self.grid.maintain(false);
        self.external_positions_pending = false;
        self.untracked_positions = false;
    }

    pub fn maintain_deterministic(&mut self) {
        self.grid.maintain(true);
        self.external_positions_pending = false;
        self.untracked_positions = false;
    }

    fn forget_collider(&mut self, handle: GridHandle) {
        self.humans.forget(handle);
        self.vehicles.forget(handle);
    }

    /// Looks up a generation-bearing handle at the last collider synchronization.
    pub fn collider_owner(&self, world: &World, collider: GridHandle) -> ColliderOwnerLookup {
        let Some((_, state)) = self.grid.get(collider) else {
            return ColliderOwnerLookup::Missing;
        };
        let owner = match state.group {
            TransportationGroup::Vehicles => self
                .vehicles
                .by_handle
                .get(&collider)
                .copied()
                .filter(|&id| {
                    world
                        .vehicles
                        .get(id)
                        .is_some_and(|v| v.collider == Some(Transporter(collider)))
                })
                .map(TraversalOwner::Vehicle),
            TransportationGroup::Pedestrians => self
                .humans
                .by_handle
                .get(&collider)
                .copied()
                .filter(|&id| {
                    world
                        .humans
                        .get(id)
                        .is_some_and(|h| h.collider == Some(Transporter(collider)))
                })
                .map(TraversalOwner::Human),
            TransportationGroup::Unknown => return ColliderOwnerLookup::Missing,
        };
        owner.map_or(ColliderOwnerLookup::Deferred, ColliderOwnerLookup::Owned)
    }

    /// Enables current directed-use observations at the next itinerary update.
    /// This derived index is cold after cloning, loading or a topology change.
    pub fn watch_traversal_users(&mut self) {
        self.explicit_traversal_watch = true;
        self.traversal_users
            .get_or_insert_with(TraversalUsers::default);
    }

    /// True while no directed-use index has been built since the load.
    pub(crate) fn traversal_index_is_cold(&self) -> bool {
        self.traversal_users.is_none()
    }

    pub(crate) fn watch_queue_traversals(&mut self, enabled: bool) {
        if enabled {
            self.traversal_users
                .get_or_insert_with(TraversalUsers::default);
        } else if !self.explicit_traversal_watch {
            self.traversal_users = None;
        }
    }

    pub fn traversal_users(
        &self,
        map: &Map,
        traversal: Traversable,
    ) -> Option<TraversalUserSnapshot<'_>> {
        let index = self.traversal_users.as_ref()?;
        let (revision, elapsed_tick) = index.revision?;
        if revision != traversal_map_revision(map) {
            return None;
        }
        Some(TraversalUserSnapshot {
            users: index.by_traversal.get(&traversal_key(traversal)),
            elapsed_tick,
            truncated: false,
        })
    }

    pub(crate) fn begin_traversal_update(
        &mut self,
        map: &Map,
        elapsed_tick: u64,
    ) -> Option<TraversalUsers> {
        let mut index = self.traversal_users.take()?;
        let map_revision = traversal_map_revision(map);
        if index.epoch == u64::MAX
            || index
                .revision
                .is_some_and(|(revision, _)| revision != map_revision)
        {
            index = TraversalUsers::default();
        }
        index.epoch += 1;
        index.revision = Some((map_revision, elapsed_tick));
        Some(index)
    }

    pub(crate) fn publish_traversal_users(&mut self, mut snapshot: TraversalUsers) {
        snapshot.remove_departed();
        self.traversal_users = Some(snapshot);
    }

    fn needs_admission_refresh(&self) -> bool {
        !self.initialized
            || self.admission_refresh
            || self.external_positions_pending
            || self.untracked_positions
    }

    pub(crate) fn refresh_admission_colliders(&mut self, world: &World) {
        if self.needs_admission_refresh() {
            self.synchronize_snapshot(world);
        }
    }

    pub(crate) fn refresh_admission_collider_changes(&mut self, world: &mut World) {
        if self.needs_admission_refresh() {
            self.synchronize_owners(world);
        }
    }

    /// Builds a current view for diagnostics or a read-only world borrow
    /// without consuming the simulation's change queue.
    pub(crate) fn synchronize_snapshot(&mut self, world: &World) {
        self.rebuild_vehicle_owners(world);
        self.synchronize_humans(world);
        self.finish_sync(world);
    }

    fn synchronize_owners(&mut self, world: &mut World) {
        if !self.initialized || world.vehicles.collider_changes_invalidated() {
            self.rebuild_vehicle_owners(world);
            world.vehicles.clear_collider_changes();
        } else {
            world.vehicles.visit_collider_changes(|slot, entity| {
                self.synchronize_vehicle(slot, entity);
            });
        }
        self.synchronize_humans(world);
        self.finish_sync(world);
    }

    /// `synchronize_owners` with the comparison work spread over chunks. Each
    /// chunk reads the grid and the world and reports only the colliders that
    /// need a write or an ownership update; the owner applies them in chunk
    /// order, which is the serial visiting order. A rebuild stays serial.
    ///
    /// The probes read the grid as it was before the pass, which equals the
    /// serial result only while no two colliders in the pass share a handle.
    /// Valid worlds never do; for a save that does, the pass falls back to the
    /// serial visit, chosen from the data alone so timing cannot pick the path.
    /// Returns whether the pass stayed pooled.
    fn synchronize_owners_pooled(&mut self, world: &mut World, kernel: KernelCtx<'_>) -> bool {
        if !self.initialized || world.vehicles.collider_changes_invalidated() {
            self.synchronize_owners(world);
            return false;
        }
        let untracked = self.untracked_positions;
        let changed = world.vehicles.drain_collider_changes();
        let vehicle_diffs = {
            let grid = &self.grid;
            let vehicles = &world.vehicles;
            map_chunks(kernel, &changed, |_, chunk| {
                chunk
                    .iter()
                    .map(|&(slot, id)| {
                        let entity = id.and_then(|id| Some((id, vehicles.get(id)?)));
                        let owner = entity.and_then(|(id, vehicle)| {
                            let collider = vehicle.collider?;
                            let probe = grid.probe(
                                collider.0,
                                &vehicle.trans,
                                &vehicle.speed,
                                Some(vehicle.vehicle.flag),
                                untracked,
                            );
                            (probe != Probe::Absent).then_some((id, collider, probe))
                        });
                        (slot, owner)
                    })
                    .collect::<Vec<_>>()
            })
        };
        let mut pooled = true;
        if shares_a_handle(
            vehicle_diffs
                .iter()
                .flatten()
                .filter_map(|(_, owner)| owner.as_ref().map(|&(_, collider, _)| collider.0)),
        ) {
            pooled = false;
            for (slot, id) in changed {
                let entity = id.and_then(|id| Some((id, world.vehicles.get(id)?)));
                self.synchronize_vehicle(slot, entity);
            }
        } else {
            for (slot, owner) in vehicle_diffs.into_iter().flatten() {
                let Some((id, collider, probe)) = owner else {
                    self.vehicles.set(slot, None);
                    continue;
                };
                if probe == Probe::Changed {
                    let vehicle = &world.vehicles[id];
                    self.grid.synchronize(
                        collider.0,
                        &vehicle.trans,
                        &vehicle.speed,
                        Some(vehicle.vehicle.flag),
                        untracked,
                    );
                }
                self.vehicles.set(slot, Some((id, collider)));
            }
        }

        let ids: Vec<HumanID> = match world.humans.settled_active(HumanWork::Collider) {
            Some(ids) => ids.collect(),
            None => world.humans.keys().collect(),
        };
        let human_diffs = {
            let grid = &self.grid;
            let humans = &world.humans;
            let known = &self.humans;
            map_chunks(kernel, &ids, |_, chunk| {
                let mut present = Vec::new();
                let mut diffs = Vec::new();
                for &id in chunk {
                    let human = &humans[id];
                    let Some(collider) = human.collider else {
                        continue;
                    };
                    let probe = grid.probe(collider.0, &human.trans, &human.speed, None, untracked);
                    if probe == Probe::Absent {
                        continue;
                    }
                    present.push(collider.0);
                    let slot = owner_slot(id);
                    let recorded = known.by_slot.get(slot).copied().flatten() == Some((id, collider));
                    if probe == Probe::Changed || !recorded {
                        diffs.push((slot, id, collider, probe == Probe::Changed));
                    }
                }
                (present, diffs)
            })
        };
        if shares_a_handle(human_diffs.iter().flat_map(|(present, _)| present.iter().copied())) {
            self.synchronize_humans(world);
            self.finish_sync(world);
            return false;
        }
        let mut count = 0;
        for (present, diffs) in human_diffs {
            count += present.len();
            for (slot, id, collider, write) in diffs {
                if write {
                    let human = &world.humans[id];
                    self.grid.synchronize(
                        collider.0,
                        &human.trans,
                        &human.speed,
                        None,
                        untracked,
                    );
                }
                self.humans.set(slot, Some((id, collider)));
            }
        }
        self.reconcile_humans(world, count);
        self.finish_sync(world);
        pooled
    }

    fn rebuild_vehicle_owners(&mut self, world: &World) {
        self.vehicles = ActiveColliders::default();
        if let Some(ids) = world.vehicles.settled_active(VehicleWork::Collider) {
            for id in ids {
                self.synchronize_vehicle(owner_slot(id), Some((id, &world.vehicles[id])));
            }
        } else {
            for (id, vehicle) in &world.vehicles {
                if vehicle.collider.is_some() {
                    self.synchronize_vehicle(owner_slot(id), Some((id, vehicle)));
                }
            }
        }
    }

    fn synchronize_vehicle(&mut self, slot: usize, entity: Option<(VehicleID, &VehicleEnt)>) {
        let owner = entity.and_then(|(id, vehicle)| {
            let collider = vehicle.collider?;
            self.grid
                .synchronize(
                    collider.0,
                    &vehicle.trans,
                    &vehicle.speed,
                    Some(vehicle.vehicle.flag),
                    self.untracked_positions,
                )
                .then_some((id, collider))
        });
        self.vehicles.set(slot, owner);
    }

    fn synchronize_humans(&mut self, world: &World) {
        let mut count = 0;
        let mut visit = |id, human: &HumanEnt| {
            let Some(collider) = human.collider else {
                return;
            };
            if self.grid.synchronize(
                collider.0,
                &human.trans,
                &human.speed,
                None,
                self.untracked_positions,
            ) {
                self.humans.set(owner_slot(id), Some((id, collider)));
                count += 1;
            }
        };
        if let Some(ids) = world.humans.settled_active(HumanWork::Collider) {
            for id in ids {
                visit(id, &world.humans[id]);
            }
        } else {
            for (id, human) in &world.humans {
                visit(id, human);
            }
        }
        self.reconcile_humans(world, count);
    }

    fn reconcile_humans(&mut self, world: &World, count: usize) {
        // Normal lifecycle removals already updated the map. A fixture or
        // raw world edit can detach a collider without removing it.
        if self.humans.len != count {
            for slot in 0..self.humans.by_slot.len() {
                if let Some((id, collider)) = self.humans.by_slot[slot] {
                    if world.humans.get(id).and_then(|human| human.collider) != Some(collider) {
                        self.humans.set(slot, None);
                    }
                }
            }
        }
    }

    fn finish_sync(&mut self, world: &World) {
        // Direct grid edits can supersede an owner's queued position or state
        // even while its world pose has stayed the same.
        for (handle, force_position) in self.grid_edits.drain(..) {
            if let Some(human) = self
                .humans
                .by_handle
                .get(&handle)
                .and_then(|&id| world.humans.get(id))
            {
                self.grid
                    .synchronize(handle, &human.trans, &human.speed, None, force_position);
            } else if let Some(vehicle) = self
                .vehicles
                .by_handle
                .get(&handle)
                .and_then(|&id| world.vehicles.get(id))
            {
                self.grid.synchronize(
                    handle,
                    &vehicle.trans,
                    &vehicle.speed,
                    Some(vehicle.vehicle.flag),
                    force_position,
                );
            }
        }
        self.initialized = true;
        self.admission_refresh = false;
        self.maintain_deterministic();
    }
}

#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum TraversalOwner {
    Human(HumanID),
    Vehicle(VehicleID),
    Train(TrainID),
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ColliderOwnerLookup {
    Owned(TraversalOwner),
    Missing,
    Deferred,
}

pub struct TraversalUserSnapshot<'a> {
    users: Option<&'a BTreeSet<TraversalOwner>>,
    pub elapsed_tick: u64,
    pub truncated: bool,
}

impl TraversalUserSnapshot<'_> {
    pub fn len(&self) -> usize {
        self.users.map_or(0, BTreeSet::len)
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    pub fn users(&self) -> impl Iterator<Item = TraversalOwner> + '_ {
        self.users.into_iter().flatten().copied()
    }
}

type TraversalMapRevision = (u64, u64, u64);

fn traversal_map_revision(map: &Map) -> TraversalMapRevision {
    (
        map.identity(),
        map.walking_topology_generation,
        map.driving_policy_generation,
    )
}

type TraversalKey = (TraverseKind, bool);
type TraversalIndex = BTreeMap<TraversalKey, BTreeSet<TraversalOwner>>;

#[derive(Default)]
pub(crate) struct TraversalUsers {
    revision: Option<(TraversalMapRevision, u64)>,
    epoch: u64,
    by_traversal: TraversalIndex,
    // Last movement pass that observed the owner, including moves that kept
    // the same directed traversal.
    by_owner: BTreeMap<TraversalOwner, (TraversalKey, u64)>,
}

impl TraversalUsers {
    pub(crate) fn record(&mut self, map: &Map, owner: TraversalOwner, itinerary: &Itinerary) {
        let Some(&traversal) = itinerary.get_travers() else {
            return;
        };
        if traversal.raw_points(map).is_none() {
            return;
        }
        let key = traversal_key(traversal);
        if let Some((previous, _)) = self.by_owner.insert(owner, (key, self.epoch)) {
            if previous == key {
                return;
            }
            Self::remove_owner(&mut self.by_traversal, previous, owner);
        }
        self.by_traversal.entry(key).or_default().insert(owner);
    }

    fn remove_departed(&mut self) {
        let index = &mut self.by_traversal;
        self.by_owner.retain(|&owner, &mut (key, seen)| {
            if seen != self.epoch {
                Self::remove_owner(index, key, owner);
                return false;
            }
            true
        });
    }

    fn remove_owner(index: &mut TraversalIndex, key: TraversalKey, owner: TraversalOwner) {
        if let Some(users) = index.get_mut(&key) {
            users.remove(&owner);
            if users.is_empty() {
                index.remove(&key);
            }
        }
    }
}

fn traversal_key(traversal: Traversable) -> TraversalKey {
    (traversal.kind, traversal.dir == TraverseDirection::Backward)
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Transporter(pub GridHandle);
debug_inspect_impl!(Transporter);

impl Transporter {
    pub fn destroy(self) -> impl FnOnce(&mut Simulation) {
        move |sim| {
            let cw = &mut sim.write::<TransportGrid>();
            cw.remove_maintain(self.0);
        }
    }
}

pub fn transport_grid_synchronize(world: &mut World, resources: &mut Resources) {
    profiling::scope!("physics::transport_grid_synchronize");
    world.reconcile_derived("transport grid synchronize");
    let mut transport_grid = resources.write::<TransportGrid>();
    transport_grid.synchronize_owners(world);
    // INT-B (tram-tre port): replacing a world can reassign existing handles without an
    // insert. After pruning, every unaccounted handle may have an owner in the new world;
    // a full rebuild picks them up.
    if transport_grid.humans.len + transport_grid.vehicles.len != transport_grid.len() {
        transport_grid.initialized = false;
        transport_grid.synchronize_owners(world);
    }
    drop(transport_grid);
    // INT-B (tram-tre port): keep tram footprints and the tram count current after every
    // sync (the tram branch did this inside its serial synchronize_owners via tram_geometry).
    sync_tram_bodies(world, resources);
}

/// INT-B (tram-tre port): refreshes the tram footprints and the tram count after a
/// grid synchronization. The tram branch maintained them inside its serial
/// `synchronize_owners` via a `tram_geometry` argument; master's pooled sync paths
/// have no such hook, so the entry points call this instead.
fn sync_tram_bodies(world: &World, resources: &mut Resources) {
    if resources.read::<TransportGrid>().trams == 0 {
        return;
    }
    let map = resources.read::<Map>();
    let tram = resources.read::<crate::map_dynamic::transit::TramTransit>();
    let mut grid = resources.write::<TransportGrid>();
    grid.restore_tram_bodies(world, &map, &tram.grants);
}

pub(crate) fn transport_grid_sync_kernel(
    world: &mut World,
    resources: &mut Resources,
    kernel: KernelCtx<'_>,
) -> KernelRun {
    world.reconcile_derived("transport grid synchronize");
    let items = world.humans.active_len(HumanWork::Collider) + world.vehicles.collider_change_count();
    let KernelCtx::Pool(_) = kernel else {
        transport_grid_synchronize(world, resources);
        return KernelRun::serial(items);
    };
    profiling::scope!("physics::transport_grid_synchronize");
    let pooled = {
        let mut transport_grid = resources.write::<TransportGrid>();
        transport_grid.synchronize_owners_pooled(world, kernel)
    };
    sync_tram_bodies(world, resources);
    if pooled {
        KernelRun::parallel(items)
    } else {
        KernelRun::Fallback { items }
    }
}

#[cfg(test)]
mod owner_sync_tests {
    use super::*;
    use crate::souls::human::spawn_human;
    use crate::tests::TestCtx;
    use common::saveload::{Bincode, Encoder};
    use geom::{vec2, vec3, Transform, Vec3};

    fn scanned_vehicles(world: &World) -> Vec<(VehicleID, Transporter)> {
        world
            .vehicles
            .iter()
            .filter_map(|(id, v)| Some((id, v.collider?)))
            .collect()
    }

    fn scanned_humans(world: &World) -> Vec<(HumanID, Transporter)> {
        world
            .humans
            .iter()
            .filter_map(|(id, h)| Some((id, h.collider?)))
            .collect()
    }

    fn assert_owners_match_a_scan(sim: &Simulation, step: &str) {
        let grid = sim.read::<TransportGrid>();
        let vehicles: Vec<_> = grid.vehicles.by_slot.iter().flatten().copied().collect();
        let humans: Vec<_> = grid.humans.by_slot.iter().flatten().copied().collect();
        assert_eq!(vehicles, scanned_vehicles(sim.world()), "{step}");
        assert_eq!(humans, scanned_humans(sim.world()), "{step}");
        for (owner, collider) in vehicles {
            assert_eq!(grid.vehicles.by_handle.get(&collider.0), Some(&owner));
        }
        for (owner, collider) in humans {
            assert_eq!(grid.humans.by_handle.get(&collider.0), Some(&owner));
        }
    }

    fn synchronize(sim: &mut Simulation) {
        let (world, resources) = sim.world_res();
        transport_grid_synchronize(world, resources);
    }

    fn give_collider(sim: &mut Simulation, human: HumanID, pos: Vec3) -> Transporter {
        let collider = put_pedestrian_in_transport_grid(&mut sim.write::<TransportGrid>(), pos);
        sim.world.edit_human(human, |human| {
            human.trans.pos = pos;
            human.location = Location::Outside;
            human.collider = Some(collider);
        });
        collider
    }

    #[test]
    fn s4_steady_vehicle_sync_visits_only_changed_state() {
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(70.0, 180.0, 0.0), vec3(470.0, 180.0, 0.0)]);
        let sim = &mut ctx.g;
        let car = spawn_driving_vehicle(
            sim,
            VehicleKind::Car,
            Transform::new_dir(vec3(150.0, 180.0, 0.0), Vec3::X),
        )
        .unwrap();
        let handle = sim.world.vehicles[car].collider.unwrap().0;
        synchronize(sim);

        // Bypass the tracked grid API to detect any visit to this collider.
        sim.write::<TransportGrid>()
            .grid
            .get_mut(handle)
            .unwrap()
            .1
            .speed = 42.0;
        sim.world
            .vehicles
            .edit_active(VehicleWork::Collider, |_, vehicle| {
                let vehicle = &mut **vehicle;
                vehicle.vehicle.wait_time += 1.0;
            });
        synchronize(sim);
        assert_eq!(
            sim.read::<TransportGrid>().get(handle).unwrap().1.speed,
            42.0
        );

        sim.world
            .vehicles
            .edit_active(VehicleWork::Collider, |_, vehicle| {
                vehicle.trans.pos.x += 8.0;
                vehicle.speed.0 = 2.0;
            });
        synchronize(sim);
        let grid = sim.read::<TransportGrid>();
        let (pos, state) = grid.get(handle).unwrap();
        assert_eq!(pos.x, 158.0);
        assert_eq!(state.speed, 2.0);
    }

    #[test]
    fn s4_vehicle_collider_reassignment_updates_both_directions() {
        let mut ctx = TestCtx::new();
        let sim = &mut ctx.g;
        let [first, second] = [150.0, 250.0].map(|x| {
            spawn_driving_vehicle(
                sim,
                VehicleKind::Car,
                Transform::new_dir(vec3(x, 180.0, 0.0), Vec3::X),
            )
            .unwrap()
        });
        let first_collider = sim.world.vehicles[first].collider.unwrap();
        let second_collider = sim.world.vehicles[second].collider.unwrap();
        synchronize(sim);

        // Swap existing handles without inserting or deleting any grid object.
        sim.world.vehicles[second].collider = Some(first_collider);
        sim.world.vehicles[first].collider = Some(second_collider);
        synchronize(sim);
        assert_owners_match_a_scan(sim, "after reassignment");

        // A public position edit is superseded by the world pose at sync.
        sim.write::<TransportGrid>()
            .set_position(first_collider.0, vec2(550.0, 180.0));
        synchronize(sim);
        assert_eq!(
            sim.read::<TransportGrid>()
                .get(first_collider.0)
                .unwrap()
                .0
                .x,
            250.0
        );
    }

    #[test]
    fn s4_pending_removal_has_no_owner_before_first_lookup() {
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(70.0, 180.0, 0.0), vec3(470.0, 180.0, 0.0)]);
        let car = spawn_driving_vehicle(
            &mut ctx.g,
            VehicleKind::Car,
            Transform::new_dir(vec3(150.0, 180.0, 0.0), Vec3::X),
        )
        .unwrap();
        let handle = ctx.g.world.vehicles[car].collider.unwrap().0;
        synchronize(&mut ctx.g);
        let mut grid = ctx.g.write::<TransportGrid>();
        assert!(grid.remove(handle).is_some());
        assert!(grid.get(handle).is_some());
        assert_eq!(
            grid.collider_owner(ctx.g.world(), handle),
            ColliderOwnerLookup::Deferred
        );
        grid.maintain_deterministic();
        assert_eq!(
            grid.collider_owner(ctx.g.world(), handle),
            ColliderOwnerLookup::Missing
        );
    }

    #[test]
    fn s4_owner_lists_follow_the_world_without_a_rescan() {
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(70.0, 180.0, 0.0), vec3(470.0, 180.0, 0.0)]);
        let house = ctx.build_house_near(vec2(270.0, 200.0));
        let sim = &mut ctx.g;
        let walker = spawn_human(sim, house).unwrap();
        let sitter = spawn_human(sim, house).unwrap();
        let car = spawn_driving_vehicle(
            sim,
            VehicleKind::Car,
            Transform::new_dir(vec3(150.0, 180.0, 0.0), Vec3::X),
        )
        .unwrap();
        let first = give_collider(sim, walker, vec3(200.0, 190.0, 0.0));
        synchronize(sim);
        assert_owners_match_a_scan(sim, "initial");
        assert_eq!(
            sim.read::<TransportGrid>().humans.by_handle.get(&first.0),
            Some(&walker)
        );

        // Colliders inserted after a synchronization have no owner until the next one.
        let second = give_collider(sim, sitter, vec3(210.0, 190.0, 0.0));
        let other = spawn_driving_vehicle(
            sim,
            VehicleKind::Car,
            Transform::new_dir(vec3(250.0, 180.0, 0.0), Vec3::X),
        )
        .unwrap();
        let other_collider = sim.world.vehicles[other].collider.unwrap();
        {
            let (world, grid) = (sim.world(), sim.read::<TransportGrid>());
            assert_eq!(
                grid.collider_owner(world, second.0),
                ColliderOwnerLookup::Deferred
            );
            assert_eq!(
                grid.collider_owner(world, other_collider.0),
                ColliderOwnerLookup::Deferred
            );
        }
        synchronize(sim);
        assert_owners_match_a_scan(sim, "after inserts");
        {
            let (world, grid) = (sim.world(), sim.read::<TransportGrid>());
            assert_eq!(
                grid.collider_owner(world, second.0),
                ColliderOwnerLookup::Owned(TraversalOwner::Human(sitter))
            );
            assert_eq!(
                grid.collider_owner(world, other_collider.0),
                ColliderOwnerLookup::Owned(TraversalOwner::Vehicle(other))
            );
        }

        // State and position reach the collider on the next synchronization.
        sim.world.vehicles[car].trans.pos = vec3(160.0, 181.0, 0.0);
        sim.world.vehicles[car].speed.0 = 3.0;
        let car_collider = sim.world.vehicles[car].collider.unwrap();
        synchronize(sim);
        {
            let grid = sim.read::<TransportGrid>();
            let (pos, state) = grid.get(car_collider.0).unwrap();
            assert_eq!((pos, state.speed), (vec2(160.0, 181.0), 3.0));
        }

        // A collider the world no longer claims leaves the owner lists.
        sim.world.edit_human(sitter, |human| human.collider = None);
        sim.write::<TransportGrid>().remove_maintain(second.0);
        sim.world.vehicles.remove(other);
        sim.write::<TransportGrid>().remove_maintain(other_collider.0);
        synchronize(sim);
        assert_owners_match_a_scan(sim, "after removals");
        assert_eq!(
            sim.read::<TransportGrid>().humans.by_handle.get(&first.0),
            Some(&walker)
        );
    }

    #[test]
    fn s4_owner_lists_fall_back_to_a_scan_when_the_index_is_stale() {
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(70.0, 180.0, 0.0), vec3(470.0, 180.0, 0.0)]);
        let house = ctx.build_house_near(vec2(270.0, 200.0));
        let sim = &mut ctx.g;
        let walker = spawn_human(sim, house).unwrap();
        give_collider(sim, walker, vec3(200.0, 190.0, 0.0));
        let cars: Vec<_> = [100.0, 150.0, 200.0]
            .into_iter()
            .map(|x| {
                spawn_driving_vehicle(
                    sim,
                    VehicleKind::Car,
                    Transform::new_dir(vec3(x, 180.0, 0.0), Vec3::X),
                )
                .unwrap()
            })
            .collect();
        // Untracked mutable access leaves the sets stale until they are rebuilt.
        sim.world.vehicles.values_mut().for_each(|v| v.speed.0 = 1.0);
        sim.world.vehicles.get_mut(cars[1]).unwrap().collider = None;
        assert!(sim.world().vehicles.settled_active(VehicleWork::Collider).is_none());
        let (world, resources) = sim.world_res();
        resources.write::<TransportGrid>().synchronize_owners(world);
        assert_owners_match_a_scan(sim, "stale index");
        assert_eq!(sim.read::<TransportGrid>().vehicles.by_handle.len(), 2);
    }

    /// Everything the grid holds and who owns it, in handle order.
    fn grid_signature(sim: &Simulation) -> Vec<String> {
        let grid = sim.read::<TransportGrid>();
        let mut rows = grid.grid.signature();
        rows.extend(grid.vehicles.by_slot.iter().map(|owner| format!("{owner:?}")));
        rows.extend(grid.humans.by_slot.iter().map(|owner| format!("{owner:?}")));
        rows
    }

    /// Two colliders sharing one grid handle: the handle holds A's old pose,
    /// A moves away and B sits at the old pose. Serial ends on B's pose (A's
    /// write, then B's probe sees the change); probing both against the grid
    /// as it was would leave A's pose.
    #[test]
    fn scale_s6_pooled_sync_falls_back_to_serial_for_a_shared_collider_handle() {
        use crate::utils::par::{KernelCtx, KernelRun};
        use rayon::ThreadPoolBuilder;

        const COUNT: usize = 200;
        fn fixture() -> (TestCtx, Vec<VehicleID>, Vec<HumanID>) {
            let mut ctx = TestCtx::new();
            ctx.build_roads(&[vec3(70.0, 180.0, 0.0), vec3(470.0, 180.0, 0.0)]);
            let house = ctx.build_house_near(vec2(270.0, 200.0));
            let sim = &mut ctx.g;
            let first = spawn_human(sim, house).unwrap();
            let template = Bincode::encode(&sim.world.humans[first]).unwrap();
            let mut humans = vec![first];
            while humans.len() < COUNT {
                let mut human: HumanEnt = Bincode::decode(&template).unwrap();
                human.collider = None;
                humans.push(sim.world.insert(human));
            }
            for (index, &human) in humans.iter().enumerate() {
                let pos = vec3(60.0 + (index % 40) as f32 * 9.0, 100.0 + (index / 40) as f32 * 9.0, 0.0);
                give_collider(sim, human, pos);
            }
            let cars = (0..COUNT)
                .map(|index| {
                    let pos = vec3(60.0 + (index % 35) as f32 * 11.0, 400.0 + (index / 35) as f32 * 11.0, 0.0);
                    spawn_driving_vehicle(sim, VehicleKind::Car, Transform::new_dir(pos, Vec3::X))
                        .unwrap()
                })
                .collect();
            (ctx, cars, humans)
        }

        for humans in [false, true] {
            let (mut serial, cars, people) = fixture();
            let (mut pooled, _, _) = fixture();
            let pool = ThreadPoolBuilder::new().num_threads(3).build().unwrap();
            synchronize(&mut serial.g);
            {
                let (world, resources) = pooled.g.world_res();
                transport_grid_sync_kernel(world, resources, KernelCtx::Pool(&pool));
            }
            for sim in [&mut serial.g, &mut pooled.g] {
                if humans {
                    let (a, b) = (people[3], people[4]);
                    let (shared, trans) = {
                        let human = &sim.world.humans[a];
                        (human.collider, human.trans)
                    };
                    sim.world.edit_human(b, |human| {
                        human.collider = shared;
                        human.trans = trans;
                    });
                    sim.world.edit_human(a, |human| human.trans.pos.x += 5.0);
                } else {
                    let (a, b) = (cars[3], cars[4]);
                    let (shared, trans) = (sim.world.vehicles[a].collider, sim.world.vehicles[a].trans);
                    sim.world.vehicles[b].collider = shared;
                    sim.world.vehicles[b].trans = trans;
                    sim.world.vehicles[a].trans.pos.x += 5.0;
                }
            }
            synchronize(&mut serial.g);
            let run = {
                let (world, resources) = pooled.g.world_res();
                transport_grid_sync_kernel(world, resources, KernelCtx::Pool(&pool))
            };
            assert_eq!(grid_signature(&serial.g), grid_signature(&pooled.g), "humans {humans}");
            assert!(matches!(run, KernelRun::Fallback { .. }), "humans {humans}");
        }
    }

    #[test]
    fn scale_s6_pooled_sync_matches_serial_through_edits() {
        use crate::utils::par::KernelCtx;
        use rayon::ThreadPoolBuilder;

        const VEHICLES: usize = 700;
        const HUMANS: usize = 700;
        fn fixture() -> (TestCtx, Vec<VehicleID>, Vec<HumanID>) {
            let mut ctx = TestCtx::new();
            ctx.build_roads(&[vec3(70.0, 180.0, 0.0), vec3(470.0, 180.0, 0.0)]);
            let house = ctx.build_house_near(vec2(270.0, 200.0));
            let sim = &mut ctx.g;
            let first = spawn_human(sim, house).unwrap();
            let template = Bincode::encode(&sim.world.humans[first]).unwrap();
            let mut humans = vec![first];
            while humans.len() < HUMANS {
                let mut human: HumanEnt = Bincode::decode(&template).unwrap();
                human.collider = None;
                humans.push(sim.world.insert(human));
            }
            for (index, &human) in humans.iter().enumerate() {
                let pos = vec3(60.0 + (index % 40) as f32 * 9.0, 100.0 + (index / 40) as f32 * 9.0, 0.0);
                give_collider(sim, human, pos);
            }
            let cars = (0..VEHICLES)
                .map(|index| {
                    let pos = vec3(
                        60.0 + (index % 35) as f32 * 11.0,
                        400.0 + (index / 35) as f32 * 11.0,
                        0.0,
                    );
                    spawn_driving_vehicle(sim, VehicleKind::Car, Transform::new_dir(pos, Vec3::X))
                        .unwrap()
                })
                .collect();
            (ctx, cars, humans)
        }

        let (mut serial, cars, humans) = fixture();
        let (mut pooled, pooled_cars, pooled_humans) = fixture();
        assert_eq!((&cars, &humans), (&pooled_cars, &pooled_humans));
        let pool = ThreadPoolBuilder::new().num_threads(3).build().unwrap();
        for step in 0..8usize {
            for sim in [&mut serial.g, &mut pooled.g] {
                // Move a different third of each population, change the speed
                // of another, and detach/reattach a collider at step 5.
                for (index, &car) in cars.iter().enumerate() {
                    if (index + step) % 3 == 0 {
                        let car = &mut sim.world.vehicles[car];
                        car.trans.pos.x += 1.0 + step as f32;
                    } else if (index + step) % 3 == 1 {
                        sim.world.vehicles[car].speed.0 = step as f32;
                    }
                }
                for (index, &human) in humans.iter().enumerate() {
                    if (index + 2 * step) % 4 == 0 {
                        sim.world.edit_human(human, |human| human.trans.pos.y += 0.5);
                    } else if (index + step) % 5 == 0 {
                        sim.world.edit_human(human, |human| human.speed.0 = 1.0 + step as f32);
                    }
                }
                if step == 5 {
                    let (a, b) = (cars[3], cars[4]);
                    let (ca, cb) = (
                        sim.world.vehicles[a].collider.unwrap(),
                        sim.world.vehicles[b].collider.unwrap(),
                    );
                    sim.world.vehicles[a].collider = Some(cb);
                    sim.world.vehicles[b].collider = Some(ca);
                }
            }
            synchronize(&mut serial.g);
            {
                let (world, resources) = pooled.g.world_res();
                transport_grid_sync_kernel(world, resources, KernelCtx::Pool(&pool));
            }
            assert_eq!(grid_signature(&serial.g), grid_signature(&pooled.g), "step {step}");
            assert_owners_match_a_scan(&pooled.g, &format!("pooled step {step}"));
        }
    }
}
