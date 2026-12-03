use std::collections::{BTreeMap, BTreeSet};
use std::fmt::{Debug, Formatter};
use std::ops::{Bound, Deref};

use flat_spatial::grid::GridHandle;
use itertools::Itertools;
use serde::{Deserialize, Serialize};

use egui_inspect::InspectVec2Rotation;
use geom::{Transform, Vec2, AABB};
pub use pedestrian::*;
pub use vehicle::*;

use crate::map::{BuildingID, IntersectionID, Map, Traversable, TraverseDirection, TraverseKind};
use crate::map_dynamic::Itinerary;
use crate::utils::resources::Resources;
use crate::world::{HumanID, TrainID, VehicleID};
use crate::{Simulation, World};
use common::FastMap;

pub mod pedestrian;
pub(crate) mod junction_admission;
pub mod queue_diagnostics;
pub mod road;
pub mod road_throughput;
pub use road_throughput::{RoadThroughput, RoadUserKind};
pub mod testing_vehicles;
pub mod traffic_metrics;
pub mod train;
mod vehicle;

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

type SpatialGrid = flat_spatial::Grid<TransportState, Vec2>;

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
    mini_activity: MiniActivity,
    #[serde(skip)]
    mini_dirty_handles: BTreeSet<GridHandle>,
    #[serde(skip)]
    unbound_colliders: BTreeSet<GridHandle>,
    #[serde(skip)]
    mini_cells: MiniColliderCells,
    #[serde(skip)]
    edit_pose_drift: f32,
    #[serde(skip)]
    remaining_routes: RemainingItineraries,
    #[cfg(test)]
    #[serde(skip)]
    admission_work: (usize, usize, usize),
    #[serde(skip)]
    edit_epoch: u64,
    #[serde(skip, default = "positions_may_be_pending")]
    pending_positions: bool,
}

fn positions_may_be_pending() -> bool {
    // A snapshot can contain unflushed calls to Grid::set_position.
    true
}

struct ActiveColliders<I> {
    refresh: bool,
    entries: Vec<(I, Transporter)>,
    by_handle: FastMap<GridHandle, I>,
}

impl<I> Default for ActiveColliders<I> {
    fn default() -> Self {
        Self {
            refresh: true,
            entries: Vec::new(),
            by_handle: FastMap::default(),
        }
    }
}

impl<I: Copy> ActiveColliders<I> {
    fn bind(&mut self, owner: I, collider: Transporter) {
        if self.by_handle.insert(collider.0, owner).is_none() {
            self.entries.push((owner, collider));
        }
    }

    fn refresh_from(&mut self, entries: impl Iterator<Item = (I, Transporter)>) {
        if std::mem::take(&mut self.refresh) {
            self.entries.clear();
            self.entries.extend(entries);
            self.by_handle.clear();
            self.by_handle.extend(
                self.entries
                    .iter()
                    .map(|&(owner, collider)| (collider.0, owner)),
            );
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
            // The synchronization order is rebuilt lazily. Edit proofs can
            // still check an actor's pose through its validated handle.
            humans: ActiveColliders {
                by_handle: self.humans.by_handle.clone(),
                ..ActiveColliders::default()
            },
            vehicles: ActiveColliders {
                by_handle: self.vehicles.by_handle.clone(),
                ..ActiveColliders::default()
            },
            traversal_users: self
                .traversal_users
                .as_ref()
                .map(|_| TraversalUsers::default()),
            explicit_traversal_watch: self.explicit_traversal_watch,
            mini_activity: MiniActivity::default(),
            mini_dirty_handles: BTreeSet::new(),
            unbound_colliders: BTreeSet::new(),
            mini_cells: MiniColliderCells::default(),
            edit_pose_drift: self.edit_pose_drift,
            remaining_routes: self.remaining_routes.clone(),
            #[cfg(test)]
            admission_work: (0, 0, 0),
            edit_epoch: self.edit_epoch,
            pending_positions: self.pending_positions,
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
            mini_activity: MiniActivity::default(),
            mini_dirty_handles: BTreeSet::new(),
            unbound_colliders: BTreeSet::new(),
            mini_cells: MiniColliderCells::default(),
            edit_pose_drift: 0.0,
            remaining_routes: RemainingItineraries::default(),
            #[cfg(test)]
            admission_work: (0, 0, 0),
            edit_epoch: 0,
            pending_positions: false,
        }
    }

    pub fn insert(&mut self, pos: Vec2, state: TransportState) -> GridHandle {
        self.edit_epoch = self.edit_epoch.wrapping_add(1);
        let handle = self.grid.insert(pos, state);
        if self.mini_activity.revision.is_some() {
            self.unbound_colliders.insert(handle);
            self.mini_dirty_handles.insert(handle);
            self.mini_cells.place(handle, self.grid.storage().cell_id(pos));
        } else {
            // Keep the ordinary controller's synchronization order for stock maps.
            match state.group {
                TransportationGroup::Pedestrians => self.humans.refresh = true,
                TransportationGroup::Vehicles => self.vehicles.refresh = true,
                TransportationGroup::Unknown => {
                    self.humans.refresh = true;
                    self.vehicles.refresh = true;
                }
            }
        }
        handle
    }

    pub fn set_position(&mut self, handle: GridHandle, pos: Vec2) {
        self.edit_epoch = self.edit_epoch.wrapping_add(1);
        self.pending_positions = true;
        self.note_collider_pose(handle, pos);
        self.grid.set_position(handle, pos);
        if self.mini_activity.revision.is_some() {
            self.mini_cells.place(handle, self.grid.storage().cell_id(pos));
            self.mini_dirty_handles.insert(handle);
        }
    }

    pub(crate) fn bind_collider(&mut self, collider: Transporter, owner: TraversalOwner) {
        self.unbound_colliders.remove(&collider.0);
        match owner {
            TraversalOwner::Human(id) => self.humans.bind(id, collider),
            TraversalOwner::Vehicle(id) => self.vehicles.bind(id, collider),
            TraversalOwner::Train(_) => unreachable!("trains do not use road colliders"),
        }
    }

    pub fn get_mut(&mut self, handle: GridHandle) -> Option<(Vec2, &mut TransportState)> {
        self.edit_epoch = self.edit_epoch.wrapping_add(1);
        if let Some((pos, _)) = self.grid.get(handle) {
            self.touch_mini_cell(handle, pos);
        }
        self.grid.get_mut(handle)
    }

    pub fn remove(&mut self, handle: GridHandle) -> Option<TransportState> {
        self.forget_collider(handle);
        self.grid.remove(handle)
    }

    pub fn remove_maintain(&mut self, handle: GridHandle) -> Option<TransportState> {
        self.forget_collider(handle);
        self.grid.remove_maintain(handle)
    }

    pub fn clear(&mut self) -> impl Iterator<Item = (Vec2, TransportState)> {
        self.edit_epoch = self.edit_epoch.wrapping_add(1);
        self.humans.refresh = true;
        self.vehicles.refresh = true;
        self.humans.by_handle.clear();
        self.vehicles.by_handle.clear();
        self.traversal_users = self
            .traversal_users
            .as_ref()
            .map(|_| TraversalUsers::default());
        self.pending_positions = false;
        self.mini_activity = MiniActivity::default();
        self.mini_dirty_handles.clear();
        self.unbound_colliders.clear();
        self.mini_cells = MiniColliderCells::default();
        self.edit_pose_drift = 0.0;
        self.remaining_routes = RemainingItineraries::default();
        self.grid.clear()
    }

    pub fn maintain(&mut self) {
        self.edit_epoch = self.edit_epoch.wrapping_add(1);
        self.pending_positions = false;
        self.grid.maintain();
        self.index_mini_cells();
    }

    pub fn maintain_deterministic(&mut self) {
        self.edit_epoch = self.edit_epoch.wrapping_add(1);
        self.pending_positions = false;
        #[cfg(test)]
        {
            self.admission_work.0 += self.grid.storage().cells.len();
        }
        self.grid.maintain_deterministic();
        self.index_mini_cells();
    }

    fn index_mini_cells(&mut self) {
        if self.mini_activity.revision.is_some() && !self.mini_cells.indexed {
            for handle in self.grid.handles() {
                let (pos, _) = self.grid.get(handle).unwrap();
                self.mini_cells.place(handle, self.grid.storage().cell_id(pos));
            }
            self.mini_cells.current.clear();
            self.mini_cells.indexed = true;
        }
    }

    fn forget_collider(&mut self, handle: GridHandle) {
        self.edit_epoch = self.edit_epoch.wrapping_add(1);
        self.mini_cells.remove(handle);
        self.humans.by_handle.remove(&handle);
        self.vehicles.by_handle.remove(&handle);
        self.mini_dirty_handles.remove(&handle);
        self.unbound_colliders.remove(&handle);
    }

    /// Looks up a generation-bearing handle at the last collider synchronization.
    pub fn collider_owner(&self, world: &World, collider: GridHandle) -> ColliderOwnerLookup {
        let Some((_, state)) = self.grid.get(collider) else {
            return ColliderOwnerLookup::Missing;
        };
        let cold = match state.group {
            TransportationGroup::Vehicles => self.vehicles.refresh,
            TransportationGroup::Pedestrians => self.humans.refresh,
            TransportationGroup::Unknown => return ColliderOwnerLookup::Missing,
        };
        if cold && self.mini_activity.revision.is_none() {
            return ColliderOwnerLookup::Deferred;
        }
        self.bound_owner(world, collider, state.group)
            .map_or(ColliderOwnerLookup::Deferred, ColliderOwnerLookup::Owned)
    }

    pub(crate) fn bound_owner(
        &self,
        world: &World,
        collider: GridHandle,
        group: TransportationGroup,
    ) -> Option<TraversalOwner> {
        match group {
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
            TransportationGroup::Unknown => None,
        }
    }

    pub(crate) fn edit_pose_drift(&self) -> f32 {
        self.edit_pose_drift
    }

    pub(crate) fn record_itinerary_motion(&mut self, drift_squared: f32) {
        self.edit_pose_drift += drift_squared.sqrt();
    }

    pub(crate) fn note_collider_pose(&mut self, handle: GridHandle, pos: Vec2) {
        if let Some((previous, _)) = self.grid.get(handle) {
            self.edit_pose_drift = self.edit_pose_drift.max(pos.distance(previous));
            self.touch_mini_cell(handle, previous);
        }
    }

    fn touch_mini_cell(&mut self, handle: GridHandle, pos: Vec2) {
        if self.mini_activity.revision.is_some() {
            self.mini_cells.changed(self.grid.storage().cell_id(pos), handle);
        }
    }

    pub(crate) fn mini_cell_handles(&self, cell: (i32, i32)) -> Option<&BTreeSet<GridHandle>> {
        self.mini_cells.occupants.get(&cell)
    }

    pub(crate) fn mini_cell_changes(
        &self,
        cell: (i32, i32),
        through: Bound<GridHandle>,
    ) -> impl Iterator<Item = GridHandle> + '_ {
        let [previous, current] = [&self.mini_cells.previous, &self.mini_cells.current]
            .map(|changes| {
                changes.get(&cell).into_iter().flat_map(move |handles| {
                    handles.range((Bound::Unbounded, through)).copied()
                })
            });
        previous.merge(current).dedup()
    }

    pub(crate) fn record_decision_poses(&mut self, changed: &[(GridHandle, Vec2)]) {
        self.edit_epoch = self.edit_epoch.wrapping_add(1);
        for &(handle, pos) in changed {
            self.note_collider_pose(handle, pos);
        }
    }

    /// Enables current directed-use observations at the next itinerary update.
    /// This derived index is cold after cloning, loading or a topology change.
    pub fn watch_traversal_users(&mut self) {
        self.explicit_traversal_watch = true;
        self.traversal_users
            .get_or_insert_with(TraversalUsers::default);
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

    pub(crate) fn has_current_collider_index(&self) -> bool {
        !self.pending_positions
            && !self.humans.refresh
            && !self.vehicles.refresh
            && self.unbound_colliders.is_empty()
    }

    pub(crate) fn refresh_admission_colliders(&mut self, world: &World) {
        if !self.has_current_collider_index() {
            self.synchronize_owners(world, None);
            self.maintain_deterministic();
        }
    }

    pub(crate) fn take_remaining_routes(&mut self) -> RemainingItineraries {
        std::mem::take(&mut self.remaining_routes)
    }

    pub(crate) fn publish_remaining_routes(&mut self, routes: RemainingItineraries) {
        self.edit_epoch = self.edit_epoch.wrapping_add(1);
        self.remaining_routes = routes;
    }

    pub(crate) fn edit_epoch(&self) -> u64 {
        self.edit_epoch
    }

    pub(crate) fn refresh_remaining_route(
        &mut self,
        owner: TraversalOwner,
        itinerary: &mut Itinerary,
    ) {
        self.edit_epoch = self.edit_epoch.wrapping_add(1);
        self.remaining_routes.record(owner, itinerary);
    }

    pub(crate) fn forget_remaining_route(&mut self, owner: TraversalOwner) {
        self.edit_epoch = self.edit_epoch.wrapping_add(1);
        self.remaining_routes.forget(owner);
    }

    pub(crate) fn remaining_routes(&self) -> &RemainingItineraries {
        &self.remaining_routes
    }

    pub(crate) fn rebuild_edit_indices(&mut self, world: &mut World) {
        self.refresh_owner_index(world);
        self.edit_pose_drift = 0.0;
        for (collider, pos) in self
            .humans
            .entries
            .iter()
            .map(|&(id, coll)| (coll, world.humans[id].trans.pos.xy()))
            .chain(
                self.vehicles
                    .entries
                    .iter()
                    .map(|&(id, coll)| (coll, world.vehicles[id].trans.pos.xy())),
            )
        {
            if let Some((committed, _)) = self.grid.get(collider.0) {
                self.edit_pose_drift = self.edit_pose_drift.max(committed.distance(pos));
            }
        }
        let mut routes = RemainingItineraries::default();
        world.humans.edit_each(|id, human| {
            if human.location == Location::Outside {
                routes.record(TraversalOwner::Human(id), &mut human.it);
            }
        });
        for (id, actor) in world.vehicles.iter_mut() {
            routes.record(TraversalOwner::Vehicle(id), &mut actor.it);
        }
        for (id, actor) in world.trains.iter_mut() {
            routes.record(TraversalOwner::Train(id), &mut actor.it);
        }
        self.publish_remaining_routes(routes);
    }

    #[cfg(test)]
    pub(crate) fn take_admission_work(&mut self) -> (usize, usize, usize) {
        std::mem::take(&mut self.admission_work)
    }

    pub(crate) fn active_minis(&self) -> &BTreeSet<IntersectionID> {
        &self.mini_activity.active
    }

    pub(crate) fn refresh_mini_colliders(&mut self, map: &Map, world: &World) {
        if !map.has_mini_roundabouts() {
            self.refresh_admission_colliders(world);
            return;
        }
        if self.mini_activity.revision != Some(traversal_map_revision(map)) {
            self.synchronize_owners(world, Some(map));
            self.maintain_deterministic();
            return;
        }
        if self.pending_positions {
            self.maintain_deterministic();
        }
        for handle in std::mem::take(&mut self.mini_dirty_handles) {
            if let Some((pos, _)) = self.grid.get(handle) {
                #[cfg(test)]
                {
                    self.admission_work.2 += 1;
                }
                self.mini_activity.observe(map, pos);
            }
        }
        // Standard junctions still use their original owner synchronization.
        if map.configured_junctions().next().is_some() {
            self.refresh_admission_colliders(world);
        }
    }

    fn synchronize_owners(&mut self, world: &World, map: Option<&Map>) {
        if !self.unbound_colliders.is_empty() {
            // Callers that only know the collider handle can leave owner binding
            // to the next normal synchronization.
            self.humans.refresh = true;
            self.vehicles.refresh = true;
            self.unbound_colliders.clear();
        }
        self.refresh_owner_index(world);
        #[cfg(test)]
        {
            self.admission_work.1 += self.humans.entries.len() + self.vehicles.entries.len();
        }
        let Self {
            grid,
            humans,
            vehicles,
            pending_positions,
            mini_activity,
            mini_cells,
            ..
        } = self;

        let mini_map = map.filter(|map| map.has_mini_roundabouts());
        if map.is_some() {
            let was_active = mini_activity.revision.is_some();
            mini_activity.begin(mini_map);
            if was_active && mini_activity.revision.is_none() {
                *mini_cells = MiniColliderCells::default();
            }
        }
        // Cell maintenance sorts relocations by handle independently of the owner index.
        vehicles.entries.retain(|&(id, coll)| {
            let Some(v) = world.vehicles.get(id).filter(|v| v.collider == Some(coll)) else {
                vehicles.by_handle.remove(&coll.0);
                return false;
            };
            let changed = synchronize_collider(
                grid,
                coll,
                &v.trans,
                &v.speed,
                Some(v.vehicle.flag),
                *pending_positions,
            );
            if changed.is_some() && mini_activity.revision.is_some() {
                mini_cells.place(coll.0, grid.storage().cell_id(v.trans.pos.xy()));
            }
            if let Some(map) = mini_map {
                mini_activity.observe(map, v.trans.pos.xy());
            }
            true
        });
        humans.entries.retain(|&(id, coll)| {
            let Some(h) = world.humans.get(id).filter(|h| h.collider == Some(coll)) else {
                humans.by_handle.remove(&coll.0);
                return false;
            };
            let changed =
                synchronize_collider(grid, coll, &h.trans, &h.speed, None, *pending_positions);
            if changed.is_some() && mini_activity.revision.is_some() {
                mini_cells.place(coll.0, grid.storage().cell_id(h.trans.pos.xy()));
            }
            if let Some(map) = mini_map {
                mini_activity.observe(map, h.trans.pos.xy());
            }
            true
        });
        if map.is_some() {
            mini_activity.finish();
            self.mini_dirty_handles.clear();
        }
    }
    fn refresh_owner_index(&mut self, world: &World) {
        self.vehicles.refresh_from(
            world
                .vehicles
                .iter()
                .filter_map(|(id, v)| Some((id, v.collider?))),
        );
        self.humans.refresh_from(
            world
                .humans
                .iter()
                .filter_map(|(id, h)| Some((id, h.collider?))),
        );
    }
}

/// A handle cursor survives reordering of the spatial grid's cell vectors.
#[derive(Default)]
struct MiniColliderCells {
    indexed: bool,
    locations: FastMap<GridHandle, (i32, i32)>,
    occupants: FastMap<(i32, i32), BTreeSet<GridHandle>>,
    current: FastMap<(i32, i32), BTreeSet<GridHandle>>,
    previous: FastMap<(i32, i32), BTreeSet<GridHandle>>,
}

impl MiniColliderCells {
    fn changed(&mut self, cell: (i32, i32), handle: GridHandle) {
        self.current.entry(cell).or_default().insert(handle);
    }

    fn place(&mut self, handle: GridHandle, cell: (i32, i32)) {
        if let Some(old) = self.locations.insert(handle, cell) {
            if old != cell {
                self.erase(old, handle);
            }
        }
        self.occupants.entry(cell).or_default().insert(handle);
        self.changed(cell, handle);
    }

    fn erase(&mut self, cell: (i32, i32), handle: GridHandle) {
        let occupants = self.occupants.get_mut(&cell).unwrap();
        occupants.remove(&handle);
        if occupants.is_empty() {
            self.occupants.remove(&cell);
        }
    }

    fn remove(&mut self, handle: GridHandle) {
        if let Some(cell) = self.locations.remove(&handle) {
            self.erase(cell, handle);
        }
    }

    fn begin_tick(&mut self) {
        self.previous.clear();
        std::mem::swap(&mut self.current, &mut self.previous);
    }
}

#[derive(Default)]
struct MiniActivity {
    revision: Option<TraversalMapRevision>,
    active: BTreeSet<IntersectionID>,
    cells: FastMap<(i32, i32), (bool, BTreeSet<IntersectionID>)>,
}

impl MiniActivity {
    fn begin(&mut self, map: Option<&Map>) {
        self.active.clear();
        let revision = map.map(traversal_map_revision);
        if self.revision != revision {
            self.cells.clear();
            self.revision = revision;
        }
        for (visited, _) in self.cells.values_mut() {
            *visited = false;
        }
    }

    fn observe(&mut self, map: &Map, position: Vec2) {
        const CELL: f32 = 16.0;
        let x = (position.x / CELL).floor() as i32;
        let y = (position.y / CELL).floor() as i32;
        let (visited, minis) = self.cells.entry((x, y)).or_insert_with(|| {
            let origin = Vec2::new(x as f32 * CELL, y as f32 * CELL);
            let area = AABB::new_ll_ur(origin, origin + Vec2::splat(CELL)).expand(8.0);
            let candidates = map
                .runtime_mini_candidates(area, &mut 2048)
                .unwrap_or_default();
            (false, candidates)
        });
        if !*visited {
            *visited = true;
            self.active.extend(minis.iter().copied());
        }
    }

    fn finish(&mut self) {
        self.cells.retain(|_, (visited, _)| *visited);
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

#[derive(Clone, Default)]
pub(crate) struct RemainingItineraries {
    owners: BTreeMap<TraverseKind, BTreeSet<TraversalOwner>>,
    routes: BTreeMap<TraversalOwner, IndexedRoute>,
    next_key: u64,
}

#[derive(Clone)]
struct IndexedRoute {
    key: u64,
    current: TraverseKind,
    remaining: Vec<TraverseKind>,
    uses: BTreeMap<TraverseKind, usize>,
}

impl RemainingItineraries {
    pub(crate) fn owners(
        &self,
        traversal: TraverseKind,
    ) -> impl Iterator<Item = TraversalOwner> + '_ {
        self.owners.get(&traversal).into_iter().flatten().copied()
    }

    pub(crate) fn forget(&mut self, owner: TraversalOwner) {
        if let Some(route) = self.routes.remove(&owner) {
            for traversal in route.uses.into_keys() {
                Self::remove(&mut self.owners, owner, traversal);
            }
        }
    }

    fn remove(
        owners: &mut BTreeMap<TraverseKind, BTreeSet<TraversalOwner>>,
        owner: TraversalOwner,
        traversal: TraverseKind,
    ) {
        if let Some(entries) = owners.get_mut(&traversal) {
            entries.remove(&owner);
            if entries.is_empty() {
                owners.remove(&traversal);
            }
        }
    }

    pub(crate) fn record(&mut self, owner: TraversalOwner, itinerary: &mut Itinerary) {
        let key = itinerary.route_index_key;
        let Some(&current) = itinerary.get_travers() else {
            if key != 0 || !self.routes.is_empty() {
                self.forget(owner);
                itinerary.route_index_key = 0;
            }
            return;
        };
        let future = itinerary
            .get_route()
            .map_or(&[][..], |route| route.reversed_route.as_slice());
        if let Some(indexed) = self.routes.get_mut(&owner).filter(|route| {
            route.key == key
                && future.len() <= route.remaining.len()
                && future.last().map(|step| step.kind)
                    == future.len().checked_sub(1).map(|i| route.remaining[i])
        }) {
            if indexed.current == current.kind && indexed.remaining.len() == future.len() {
                return;
            }
            *indexed.uses.entry(current.kind).or_default() += 1;
            self.owners.entry(current.kind).or_default().insert(owner);
            let dropped =
                std::iter::once(indexed.current).chain(indexed.remaining.drain(future.len()..));
            for traversal in dropped {
                let count = indexed.uses.get_mut(&traversal).unwrap();
                *count -= 1;
                if *count == 0 {
                    indexed.uses.remove(&traversal);
                    Self::remove(&mut self.owners, owner, traversal);
                }
            }
            indexed.current = current.kind;
            return;
        }

        let remaining: Vec<_> = future.iter().map(|step| step.kind).collect();
        let mut uses = BTreeMap::new();
        for traversal in std::iter::once(current.kind).chain(remaining.iter().copied()) {
            *uses.entry(traversal).or_default() += 1;
        }
        self.forget(owner);
        for &traversal in uses.keys() {
            self.owners.entry(traversal).or_default().insert(owner);
        }
        self.next_key = self.next_key.checked_add(1).expect("route index key");
        itinerary.route_index_key = self.next_key;
        self.routes.insert(
            owner,
            IndexedRoute {
                key: self.next_key,
                current: current.kind,
                remaining,
                uses,
            },
        );
    }
}

pub(crate) fn set_indexed_itinerary(
    resources: &Resources,
    owner: TraversalOwner,
    itinerary: &mut Itinerary,
    next: Itinerary,
) {
    *itinerary = next;
    resources
        .write::<TransportGrid>()
        .refresh_remaining_route(owner, itinerary);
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
    let mut transport_grid = resources.write::<TransportGrid>();

    transport_grid.mini_cells.begin_tick();
    let freshly_indexed = transport_grid.humans.refresh && transport_grid.vehicles.refresh;
    let map = resources.read::<Map>();
    transport_grid.synchronize_owners(world, Some(&map));
    // Replacing a world can reassign existing handles without an insert. After
    // pruning, every unaccounted handle may have an owner in the new world.
    if !freshly_indexed
        && transport_grid.humans.entries.len() + transport_grid.vehicles.entries.len()
            != transport_grid.len()
    {
        transport_grid.humans.refresh = true;
        transport_grid.vehicles.refresh = true;
        transport_grid.synchronize_owners(world, Some(&map));
    }

    transport_grid.maintain_deterministic();
    transport_grid.edit_pose_drift = 0.0;

}

fn synchronize_collider(
    grid: &mut SpatialGrid,
    collider: Transporter,
    trans: &Transform,
    speed: &Speed,
    flag: Option<u64>,
    pending_positions: bool,
) -> Option<Vec2> {
    let (pos, state) = grid
        .get_mut(collider.0)
        .expect("collider missing from transport grid");
    let same = |a: f32, b: f32| a.to_bits() == b.to_bits();
    let direction_changed = !same(state.dir.x, trans.dir.x) || !same(state.dir.y, trans.dir.y);
    let height_changed = !same(state.height, trans.pos.z);
    let position_changed = !same(pos.x, trans.pos.x) || !same(pos.y, trans.pos.y);
    if direction_changed {
        state.dir = trans.dir.xy();
    }
    if !same(state.speed, speed.0) {
        state.speed = speed.0;
    }
    if height_changed {
        state.height = trans.pos.z;
    }
    if let Some(flag) = flag.filter(|&flag| flag != state.flag) {
        state.flag = flag;
    }
    if pending_positions || position_changed {
        grid.set_position(collider.0, trans.pos.xy());
    }
    (direction_changed || height_changed || position_changed).then_some(pos)
}
