use flat_spatial::cell::{CellObject, GridCell};
use flat_spatial::grid::{GridHandle, ObjectState};
use flat_spatial::storage::{CellIdx, SparseStorage};
use geom::{Transform, Vec2};
use serde::{Deserialize, Serialize};
use slotmapd::SlotMap;
use std::marker::PhantomData;

use super::{Speed, TransportState};

#[derive(Clone, Copy, Serialize, Deserialize)]
struct StoredCollider {
    obj: TransportState,
    state: ObjectState<Vec2>,
    pos: Vec2,
    cell_id: CellIdx,
}

type Objects = SlotMap<GridHandle, StoredCollider>;

/// The outcome `synchronize` would have for one collider.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) enum Probe {
    /// Not in the grid, or being removed: `synchronize` returns false.
    Absent,
    /// In the grid and already equal to the owner's pose.
    Same,
    /// In the grid and different, or a position write is forced.
    Changed,
}

/// Transport's point grid uses the flat_spatial wire format and cell order.
/// Its derived queue limits ordinary maintenance to source cells with edits.
#[derive(Clone, Serialize, Deserialize)]
pub struct SpatialGrid {
    storage: SparseStorage<GridCell<Vec2>>,
    objects: Objects,
    to_relocate: Vec<CellObject<Vec2>>,
    _phantom: PhantomData<Vec2>,
    #[serde(skip, default = "cold_queue")]
    scan_cells: bool,
    #[serde(skip)]
    dirty_cells: Vec<CellIdx>,
    #[serde(skip)]
    emptied_cells: Vec<CellIdx>,
}

fn cold_queue() -> bool {
    true
}

impl SpatialGrid {
    pub(super) fn new(cell_size: i32) -> Self {
        Self {
            storage: SparseStorage::new(cell_size),
            objects: SlotMap::with_key(),
            to_relocate: Vec::new(),
            _phantom: PhantomData,
            scan_cells: false,
            dirty_cells: Vec::new(),
            emptied_cells: Vec::new(),
        }
    }

    pub(super) fn insert(&mut self, pos: Vec2, obj: TransportState) -> GridHandle {
        let (cell_id, cell) = self.storage.cell_mut(pos);
        let handle = self.objects.insert(StoredCollider {
            obj,
            state: ObjectState::Unchanged,
            pos,
            cell_id,
        });
        cell.objs.push((handle, pos));
        handle
    }

    pub(super) fn set_position(&mut self, handle: GridHandle, pos: Vec2) {
        let Some(obj) = self.objects.get_mut(handle) else {
            debug_assert!(false, "Object not in grid anymore");
            return;
        };
        if matches!(obj.state, ObjectState::Removed) {
            return;
        }
        Self::queue_position(&mut self.storage, &mut self.dirty_cells, obj, pos);
    }

    pub(super) fn synchronize(
        &mut self,
        handle: GridHandle,
        trans: &Transform,
        speed: &Speed,
        flag: Option<u64>,
        force_position: bool,
    ) -> bool {
        let Some(obj) = self.objects.get_mut(handle) else {
            return false;
        };
        if matches!(obj.state, ObjectState::Removed) {
            return false;
        }
        obj.obj.dir = trans.dir.xy();
        obj.obj.speed = speed.0;
        obj.obj.height = trans.pos.z;
        if let Some(flag) = flag {
            obj.obj.flag = flag;
        }
        let pos = trans.pos.xy();
        if force_position
            || obj.pos.x.to_bits() != pos.x.to_bits()
            || obj.pos.y.to_bits() != pos.y.to_bits()
        {
            Self::queue_position(&mut self.storage, &mut self.dirty_cells, obj, pos);
        }
        true
    }

    /// Every stored object's pose and state, in handle order.
    #[cfg(test)]
    pub(super) fn signature(&self) -> Vec<String> {
        self.objects
            .iter()
            .map(|(handle, obj)| {
                format!(
                    "{handle:?} {} {} {} {} {} {} {}",
                    obj.pos.x.to_bits(),
                    obj.pos.y.to_bits(),
                    obj.obj.dir.x.to_bits(),
                    obj.obj.dir.y.to_bits(),
                    obj.obj.speed.to_bits(),
                    obj.obj.height.to_bits(),
                    obj.obj.flag,
                )
            })
            .collect()
    }

    /// What `synchronize` would do for this pose, without doing it. Safe to
    /// call from several threads while nothing edits the grid.
    pub(super) fn probe(
        &self,
        handle: GridHandle,
        trans: &Transform,
        speed: &Speed,
        flag: Option<u64>,
        force_position: bool,
    ) -> Probe {
        let Some(obj) = self.objects.get(handle) else {
            return Probe::Absent;
        };
        if matches!(obj.state, ObjectState::Removed) {
            return Probe::Absent;
        }
        let bits = |value: f32| value.to_bits();
        let pos = trans.pos.xy();
        let dir = trans.dir.xy();
        let same = !force_position
            && bits(obj.pos.x) == bits(pos.x)
            && bits(obj.pos.y) == bits(pos.y)
            && bits(obj.obj.dir.x) == bits(dir.x)
            && bits(obj.obj.dir.y) == bits(dir.y)
            && bits(obj.obj.speed) == bits(speed.0)
            && bits(obj.obj.height) == bits(trans.pos.z)
            && flag.is_none_or(|flag| obj.obj.flag == flag);
        if same {
            Probe::Same
        } else {
            Probe::Changed
        }
    }

    fn queue_position(
        storage: &mut SparseStorage<GridCell<Vec2>>,
        dirty_cells: &mut Vec<CellIdx>,
        obj: &mut StoredCollider,
        pos: Vec2,
    ) {
        let source = obj.cell_id;
        let destination = storage.cell_id(pos);
        obj.state = if source == destination {
            ObjectState::NewPos(pos)
        } else {
            ObjectState::Relocate(pos, destination)
        };
        Self::mark_dirty(storage, dirty_cells, source);
    }

    fn mark_dirty(
        storage: &mut SparseStorage<GridCell<Vec2>>,
        dirty_cells: &mut Vec<CellIdx>,
        id: CellIdx,
    ) {
        let cell = storage.cell_mut_unchecked(id);
        if !cell.dirty {
            cell.dirty = true;
            dirty_cells.push(id);
        }
    }

    pub(super) fn remove(&mut self, handle: GridHandle) -> Option<TransportState> {
        let obj = self.objects.get_mut(handle)?;
        obj.state = ObjectState::Removed;
        let (id, state) = (obj.cell_id, obj.obj);
        // Lazy deletions can affect the order of slots on the free list.
        self.scan_cells = true;
        Self::mark_dirty(&mut self.storage, &mut self.dirty_cells, id);
        Some(state)
    }

    pub(super) fn remove_maintain(&mut self, handle: GridHandle) -> Option<TransportState> {
        let obj = self.objects.remove(handle)?;
        let cell = self.storage.cell_mut_unchecked(obj.cell_id);
        if let Some(rank) = cell.objs.iter().position(|&(id, _)| id == handle) {
            cell.objs.swap_remove(rank);
        }
        if cell.objs.is_empty() {
            self.emptied_cells.push(obj.cell_id);
        }
        Some(obj.obj)
    }

    pub(super) fn clear(&mut self) -> impl Iterator<Item = (Vec2, TransportState)> {
        let cell_size = self.storage.cell_size();
        let objects = std::mem::replace(self, Self::new(cell_size)).objects;
        objects.into_iter().map(|(_, obj)| (obj.pos, obj.obj))
    }

    pub(super) fn maintain(&mut self, deterministic: bool) {
        let update = |cell: &mut GridCell<Vec2>, objects: &mut Objects, moves: &mut Vec<_>| {
            if std::mem::replace(&mut cell.dirty, false) {
                let mut rank = 0;
                while let Some((id, pos)) = cell.objs.get_mut(rank) {
                    let obj = &mut objects[*id];
                    match obj.state {
                        ObjectState::Unchanged => (),
                        ObjectState::NewPos(target) => {
                            obj.state = ObjectState::Unchanged;
                            obj.pos = target;
                            *pos = target;
                        }
                        ObjectState::Relocate(target, destination) => {
                            obj.state = ObjectState::Unchanged;
                            obj.pos = target;
                            obj.cell_id = destination;
                            moves.push((*id, target));
                            cell.objs.swap_remove(rank);
                            continue;
                        }
                        ObjectState::Removed => {
                            objects.remove(*id);
                            cell.objs.swap_remove(rank);
                            continue;
                        }
                    }
                    rank += 1;
                }
            }
            cell.objs.is_empty()
        };
        let Self {
            storage,
            objects,
            to_relocate,
            scan_cells,
            dirty_cells,
            emptied_cells,
            ..
        } = self;
        if !deterministic {
            storage.modify(|cell| update(cell, objects, to_relocate));
            dirty_cells.clear();
            emptied_cells.clear();
            *scan_cells = false;
        } else {
            if std::mem::take(scan_cells) {
                // Saves retain dirty cells, but omit the edit queue. Visit
                // these cells in the same order before and after a reload.
                dirty_cells.clear();
                dirty_cells.extend(
                    storage.cells.iter().filter_map(|(&id, cell)| {
                        (cell.dirty || cell.objs.is_empty()).then_some(id)
                    }),
                );
                dirty_cells.sort_unstable();
            } else if dirty_cells.len() >= storage.cells.len().div_ceil(2) {
                // Once edits cover much of the grid, a single pass avoids
                // rehashing each dirty cell's coordinates during maintenance.
                // There are no lazy removals here, so cell order is immaterial.
                storage.modify(|cell| update(cell, objects, to_relocate));
                dirty_cells.clear();
                emptied_cells.clear();
            }
            for id in dirty_cells.drain(..) {
                if storage
                    .cells
                    .get_mut(&id)
                    .is_some_and(|cell| update(cell, objects, to_relocate))
                {
                    storage.cells.remove(&id);
                }
            }
            for id in emptied_cells.drain(..) {
                if storage.cell(id).is_some_and(|cell| cell.objs.is_empty()) {
                    storage.cells.remove(&id);
                }
            }
        }
        if deterministic {
            to_relocate.sort_unstable_by_key(|&(handle, _)| handle);
        }
        for (handle, pos) in to_relocate.drain(..) {
            storage.cell_mut(pos).1.objs.push((handle, pos));
        }
    }

    pub fn handles(&self) -> impl Iterator<Item = GridHandle> + '_ {
        self.objects.keys()
    }

    pub fn objects(&self) -> impl Iterator<Item = (Vec2, &TransportState)> + '_ {
        self.objects.values().map(|obj| (obj.pos, &obj.obj))
    }

    pub fn get(&self, handle: GridHandle) -> Option<(Vec2, &TransportState)> {
        self.objects.get(handle).map(|obj| (obj.pos, &obj.obj))
    }

    pub(super) fn get_mut(&mut self, handle: GridHandle) -> Option<(Vec2, &mut TransportState)> {
        self.objects
            .get_mut(handle)
            .map(|obj| (obj.pos, &mut obj.obj))
    }

    pub fn storage(&self) -> &SparseStorage<GridCell<Vec2>> {
        &self.storage
    }

    pub fn query(&self, ll: Vec2, ur: Vec2) -> impl Iterator<Item = CellObject<Vec2>> + '_ {
        let (min_x, min_y) = self.storage.cell_id(ll);
        let (max_x, max_y) = self.storage.cell_id(ur);
        let mut x = min_x;
        let mut rows = min_y..=max_y;
        let mut objects = [].iter();
        std::iter::from_fn(move || loop {
            if let Some(object) = objects.next() {
                return Some(*object);
            }
            let y = *rows.start();
            if rows.is_empty() || min_x > max_x {
                return None;
            }
            let id = (x, y);
            if x == max_x {
                x = min_x;
                rows.next();
            } else {
                x += 1;
            }
            if let Some(cell) = self.storage.cell(id) {
                objects = cell.objs.iter();
            }
        })
    }

    pub fn query_around(
        &self,
        pos: Vec2,
        radius: f32,
    ) -> impl Iterator<Item = CellObject<Vec2>> + '_ {
        let bounds = Vec2::splat(radius);
        let radius2 = radius * radius;
        self.query(pos - bounds, pos + bounds)
            .filter(move |&(_, point)| {
                let x = point.x - pos.x;
                let y = point.y - pos.y;
                x * x + y * y < radius2
            })
    }

    pub fn query_aabb(&self, ll: Vec2, ur: Vec2) -> impl Iterator<Item = CellObject<Vec2>> + '_ {
        let min = geom::vec2(ll.x.min(ur.x), ll.y.min(ur.y));
        let max = geom::vec2(ll.x.max(ur.x), ll.y.max(ur.y));
        self.query(min, max).filter(move |&(_, pos)| {
            (min.x..=max.x).contains(&pos.x) && (min.y..=max.y).contains(&pos.y)
        })
    }

    pub fn query_visitor(&self, ll: Vec2, ur: Vec2, visitor: impl FnMut(CellObject<Vec2>)) {
        self.query(ll, ur).for_each(visitor);
    }

    pub fn query_aabb_visitor(&self, ll: Vec2, ur: Vec2, visitor: impl FnMut(CellObject<Vec2>)) {
        self.query_aabb(ll, ur).for_each(visitor);
    }

    pub fn len(&self) -> usize {
        self.objects.len()
    }

    pub fn is_empty(&self) -> bool {
        self.objects.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use common::saveload::{Bincode, Encoder};
    use geom::vec2;

    #[test]
    fn scale16b_lazy_removal_reuses_the_same_handles_after_loading() {
        let mut grid = SpatialGrid::new(100);
        let handles: Vec<_> = (0..128)
            .map(|x| {
                grid.insert(
                    vec2(x as f32 * 100.0 + 30.0, 5.0),
                    TransportState::default(),
                )
            })
            .collect();
        let removed = [17, 74, 95];
        for i in removed.into_iter().rev() {
            grid.remove(handles[i]).unwrap();
        }
        let mut expected = grid.clone();
        for i in removed {
            expected.remove_maintain(handles[i]).unwrap();
        }
        let mut loaded: SpatialGrid = Bincode::decode(&Bincode::encode(&grid).unwrap()).unwrap();
        grid.maintain(true);
        loaded.maintain(true);

        // The free list reuses the most recently deleted slot first.
        for _ in removed {
            let pos = vec2(30.0, 60.0);
            let live = grid.insert(pos, TransportState::default());
            assert_eq!(live, loaded.insert(pos, TransportState::default()));
            assert_eq!(live, expected.insert(pos, TransportState::default()));
        }
    }

    #[test]
    fn s4_dirty_cell_maintenance_matches_legacy_grid_and_saves() {
        type LegacyGrid = flat_spatial::Grid<TransportState, Vec2>;
        let check = |legacy: &LegacyGrid, grid: &SpatialGrid| {
            let bounds = vec2(20_000.0, 20_000.0);
            assert!(legacy
                .query(-bounds, bounds)
                .eq(grid.query(-bounds, bounds)));
            assert!(legacy.handles().eq(grid.handles()));
            assert_eq!(legacy.storage().cells.len(), grid.storage().cells.len());
        };
        let mut legacy = LegacyGrid::new(100);
        let mut grid = SpatialGrid::new(100);
        let mut handles = Vec::new();
        for i in -64..64 {
            for dx in [0.0, 10.0, 20.0] {
                let pos = vec2(i as f32 * 100.0 + 30.0 + dx, 5.0);
                let handle = legacy.insert(pos, TransportState::default());
                assert_eq!(handle, grid.insert(pos, TransportState::default()));
                handles.push(handle);
            }
        }
        for (index, pos) in [
            (0, vec2(99.0, 0.0)),
            (2, vec2(100.0, 0.0)),
            (6, vec2(2.0, 1.0)),
        ] {
            legacy.set_position(handles[index], pos);
            grid.set_position(handles[index], pos);
        }
        assert_eq!(grid.dirty_cells.len(), 2);
        let from_legacy: SpatialGrid = Bincode::decode(&Bincode::encode(&legacy).unwrap()).unwrap();
        let as_legacy: LegacyGrid = Bincode::decode(&Bincode::encode(&grid).unwrap()).unwrap();
        check(&as_legacy, &from_legacy);
        let mut from_legacy = from_legacy;
        legacy.maintain_deterministic();
        grid.maintain(true);
        from_legacy.maintain(true);
        check(&legacy, &grid);
        check(&legacy, &from_legacy);

        legacy.remove(handles[1]);
        grid.remove(handles[1]);
        legacy.remove_maintain(handles[3]);
        grid.remove_maintain(handles[3]);
        legacy.maintain_deterministic();
        grid.maintain(true);
        check(&legacy, &grid);
        let pos = vec2(0.0, 60.0);
        assert_eq!(
            legacy.insert(pos, TransportState::default()),
            grid.insert(pos, TransportState::default())
        );
    }
}
