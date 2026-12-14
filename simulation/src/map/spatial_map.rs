use crate::info_views::{WorkKind, WorkMeter};
use crate::map::{
    spend_water_work, Building, BuildingID, CanonicalPosition, Intersection, IntersectionID, Lot,
    LotID, Map, Road, RoadID, WaterEditError,
};
use common::{FastMap, FastSet};
use derive_more::From;
use flat_spatial::aabbgrid::{AABBGridHandle, AABBGridObjects, StoreObject};
use flat_spatial::storage::{CellIdx, SparseStorage};
use flat_spatial::AABBGrid;
use geom::{Circle, Intersect, Shape, ShapeEnum, Vec2, AABB};
use itertools::Either;
use ordered_float::OrderedFloat;
use serde::{Deserialize, Serialize};
use slotmapd::Key;
use std::collections::BTreeMap;
use std::ops::Bound::Excluded;
use std::ops::{BitOr, Neg, Sub};
use std::task::Poll;

// A generated lot is at most 40 m square and can span at most 3x3 cells.
const GENERATED_LOT_CELLS: usize = 9;
/// What one exact projection onto a spline costs, in polyline-point units.
const SPLINE_TEST_COST: usize = 32;
const CELL_SIZE: i32 = 50;
const MAX_LOT_CELLS: usize = 256;
pub(super) const MAX_LOT_MEMBERSHIPS: usize = 4_194_304;

pub(super) fn validated_lot_memberships(bounds: AABB) -> Option<usize> {
    let count = CellRange::checked(bounds)?.len();
    (count <= MAX_LOT_CELLS).then_some(count)
}

#[derive(Copy, Clone, Debug, PartialOrd, Ord, PartialEq, Eq, Serialize, Deserialize, From)]
pub enum ProjectKind {
    Intersection(IntersectionID),
    Road(RoadID),
    Building(BuildingID),
    Lot(LotID),
    Ground,
}

impl ProjectKind {
    pub fn to_lot(self) -> Option<LotID> {
        if let ProjectKind::Lot(id) = self {
            Some(id)
        } else {
            None
        }
    }

    pub fn canonical_position(&self, map: &Map) -> Vec2 {
        match *self {
            ProjectKind::Intersection(id) => map
                .intersections
                .get(id)
                .map_or(Vec2::ZERO, CanonicalPosition::canonical_position),
            ProjectKind::Road(id) => map
                .roads
                .get(id)
                .map_or(Vec2::ZERO, CanonicalPosition::canonical_position),
            ProjectKind::Building(id) => map
                .buildings
                .get(id)
                .map_or(Vec2::ZERO, CanonicalPosition::canonical_position),
            ProjectKind::Lot(id) => map
                .lots
                .get(id)
                .map_or(Vec2::ZERO, CanonicalPosition::canonical_position),
            ProjectKind::Ground => Vec2::ZERO,
        }
    }

    pub fn check_valid(&self, map: &Map) -> bool {
        match *self {
            ProjectKind::Intersection(id) => map.intersections.contains_key(id),
            ProjectKind::Road(id) => map.roads.contains_key(id),
            ProjectKind::Building(id) => map.buildings.contains_key(id),
            ProjectKind::Lot(id) => map.lots.contains_key(id),
            ProjectKind::Ground => true,
        }
    }

    pub fn as_building(&self) -> Option<BuildingID> {
        match *self {
            Self::Building(b) => Some(b),
            _ => None,
        }
    }

    pub fn is_ground(&self) -> bool {
        matches!(self, ProjectKind::Ground)
    }
}

pub trait SpatialMapObject {
    fn kind(&self) -> ProjectKind;
    fn shape(&self) -> ShapeEnum;

    fn additional_occupancy(&self) -> Option<AABB> {
        None
    }

    fn cut_influence(&self) -> Option<AABB> {
        None
    }

    fn building_center(&self) -> Option<Vec2> {
        None
    }
}

/// Cursor over raw broad-grid memberships in one rectangular query on a
/// pinned render map. Results include broad-phase false positives.
pub struct SpatialPickCursor {
    memberships: GridMembershipCursor,
}

impl SpatialPickCursor {
    pub fn new(bounds: AABB) -> Option<Self> {
        Some(Self {
            memberships: GridMembershipCursor::new(CellRange::checked(bounds)?),
        })
    }

    pub fn next(
        &mut self,
        map: &SpatialMap,
        filter: ProjectFilter,
        meter: &mut WorkMeter,
    ) -> Poll<Option<ProjectKind>> {
        self.memberships.next(
            |cell| map.broad.entries(cell),
            |kind| meter.spend(kind, 1),
            |_, handle| {
                let kind = map.broad.objects[handle].obj;
                filter.test(&kind).then_some(kind)
            },
        )
    }
}

struct GridMembershipCursor {
    cells: CellRange,
    cell: CellIdx,
    slot: Option<(usize, usize)>,
    done: bool,
}

impl GridMembershipCursor {
    fn new(cells: CellRange) -> Self {
        Self {
            cells,
            cell: cells.first,
            slot: None,
            done: cells.first.0 > cells.last.0 || cells.first.1 > cells.last.1,
        }
    }

    fn advance_cell(&mut self) {
        self.slot = None;
        if self.cell.0 < self.cells.last.0 {
            self.cell.0 += 1;
        } else if self.cell.1 < self.cells.last.1 {
            self.cell = (self.cells.first.0, self.cell.1 + 1);
        } else {
            self.done = true;
        }
    }

    fn next<'a, T>(
        &mut self,
        entries: impl Fn(CellIdx) -> &'a [(AABBGridHandle, bool)],
        mut spend: impl FnMut(WorkKind) -> bool,
        mut candidate: impl FnMut(CellIdx, AABBGridHandle) -> Option<T>,
    ) -> Poll<Option<T>> {
        while !self.done {
            if self.slot.is_none() {
                if !spend(WorkKind::RawCell) {
                    return Poll::Pending;
                }
                self.slot = Some((0, entries(self.cell).len()));
            }
            let (slot, count) = self.slot.as_mut().unwrap();
            if *slot < *count {
                if !spend(WorkKind::Membership) {
                    return Poll::Pending;
                }
                let (handle, _) = entries(self.cell)[*slot];
                *slot += 1;
                if let Some(result) = candidate(self.cell, handle) {
                    return Poll::Ready(Some(result));
                }
            } else {
                self.advance_cell();
            }
        }
        Poll::Ready(None)
    }
}

/// Resumable equivalent of `SpatialMap::building_candidates` on an unchanged map.
pub struct BuildingCandidateCursor {
    bounds: AABB,
    primary: GridMembershipCursor,
    additional: GridMembershipCursor,
}

impl BuildingCandidateCursor {
    pub fn new(map: &SpatialMap, bounds: AABB) -> Self {
        let storage = map.occupancy.storage();
        let additional = CellRange {
            first: storage.cell_id(bounds.ll),
            last: storage.cell_id(bounds.ur),
        };
        Self {
            bounds,
            primary: GridMembershipCursor::new(map.broad.cell_range(bounds)),
            additional: GridMembershipCursor::new(additional),
        }
    }

    /// Ask for work before visiting each cell or membership, including misses.
    pub fn next(
        &mut self,
        map: &SpatialMap,
        can_continue: &mut impl FnMut() -> bool,
    ) -> Poll<Option<BuildingID>> {
        let bounds = self.bounds;
        let cells = self.primary.cells;
        let primary = self.primary.next(
            |cell| map.broad.entries(cell),
            |_| can_continue(),
            |cell, handle| {
                let object = &map.broad.objects[handle];
                let id = object.obj.as_building()?;
                let first = map.broad.storage.cell_id(object.aabb.ll);
                (cell == cells.first_shared_cell(first) && bounds.intersects(&object.aabb))
                    .then_some(id)
            },
        );
        if primary != Poll::Ready(None) {
            return primary;
        }

        let storage = map.occupancy.storage();
        let cells = self.additional.cells;
        self.additional.next(
            |cell| storage.cell(cell).map_or(&[], |cell| cell.objs.as_slice()),
            |_| can_continue(),
            |cell, handle| {
                let object = map.occupancy.get(handle).unwrap();
                let id = object.obj.as_building()?;
                let first = storage.cell_id(object.aabb.ll);
                if cell != cells.first_shared_cell(first) || !bounds.intersects(&object.aabb) {
                    return None;
                }
                let primary_bounds = map.broad.objects[map.ids[&object.obj]].aabb;
                (!primary_bounds.intersects(&bounds)).then_some(id)
            },
        )
    }
}

/// Cursor for a single 24 m sidewalk query on an unchanged map.
#[derive(Default)]
pub(crate) struct ParkingWalkRoadCursor {
    cells: Option<Vec<CellIdx>>,
    cell: usize,
    after: Option<RoadID>,
    seen: FastSet<RoadID>,
}

#[derive(Clone)]
pub struct SpatialMap {
    broad: BroadGrid,
    occupancy: AABBGrid<ProjectKind, AABB>,
    occupancy_ids: BTreeMap<ProjectKind, AABBGridHandle>,
    cuts: AABBGrid<ProjectKind, AABB>,
    cut_ids: BTreeMap<ProjectKind, AABBGridHandle>,
    near: BTreeMap<ProjectKind, std::sync::Arc<ShapeEnum>>,
    road_radii: BTreeMap<OrderedFloat<f32>, usize>,
    ids: BTreeMap<ProjectKind, AABBGridHandle>,
    building_centers: BTreeMap<u32, BuildingCenters>,
    center_revision: u64,
}

// A slot block has at most this many centers, including after slot reuse.
pub(crate) const BUILDING_CENTER_BLOCK: u32 = 256;

#[derive(Clone)]
pub(crate) struct BuildingCenters {
    pub revision: u64,
    pub points: Vec<(BuildingID, Vec2)>,
    pub bounds: AABB,
}

fn center_block(id: BuildingID) -> u32 {
    id.data().as_ffi() as u32 / BUILDING_CENTER_BLOCK
}

// The broad grid uses the same storage and handles as AABBGrid, whose public
// API only supports removing entries one at a time.
#[derive(Clone)]
struct BroadGrid {
    storage: SparseStorage<BroadCell>,
    objects: AABBGridObjects<ProjectKind, AABB>,
    positions: FastMap<(AABBGridHandle, CellIdx), usize>,
    #[cfg(test)]
    removal_scan_entries: usize,
}

#[derive(Clone, Default)]
struct BroadCell {
    entries: Vec<(AABBGridHandle, bool)>,
    // The position is the mixed-grid query order, including swap-removals.
    lots: BTreeMap<usize, AABBGridHandle>,
    roads: BTreeMap<RoadID, AABBGridHandle>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
struct CellRange {
    first: CellIdx,
    last: CellIdx,
}

impl CellRange {
    // Visit an object only in its first query cell to avoid storing seen handles.
    fn first_shared_cell(self, object_first: CellIdx) -> CellIdx {
        (
            self.first.0.max(object_first.0),
            self.first.1.max(object_first.1),
        )
    }

    fn checked(bounds: AABB) -> Option<Self> {
        // Keep the same boundary convention as SparseStorage::cell_id.
        const COORD_LIMIT: f32 = 4_194_304.0;
        let [left, bottom, right, top] = [bounds.ll.x, bounds.ll.y, bounds.ur.x, bounds.ur.y];
        let valid = |value: f32| value.abs() <= COORD_LIMIT;
        if ![left, bottom, right, top].into_iter().all(valid) || left > right || bottom > top {
            return None;
        }
        let cell = |value: f32| value as i32 / CELL_SIZE - i32::from(value < 0.0);
        Some(Self {
            first: (cell(left), cell(bottom)),
            last: (cell(right), cell(top)),
        })
    }

    fn len(self) -> usize {
        let (left, bottom) = self.first;
        let (right, top) = self.last;
        (right.abs_diff(left) as usize + 1).saturating_mul(top.abs_diff(bottom) as usize + 1)
    }

    fn iter(self) -> impl Iterator<Item = CellIdx> {
        let (left, bottom) = self.first;
        let (right, top) = self.last;
        (bottom..=top).flat_map(move |y| (left..=right).map(move |x| (x, y)))
    }
}

impl BroadGrid {
    fn entries(&self, cell: CellIdx) -> &[(AABBGridHandle, bool)] {
        self.storage
            .cell(cell)
            .map_or(&[], |cell| cell.entries.as_slice())
    }

    fn cell_range(&self, bounds: AABB) -> CellRange {
        CellRange {
            first: self.storage.cell_id(bounds.ll),
            last: self.storage.cell_id(bounds.ur),
        }
    }

    fn insert(&mut self, aabb: AABB, obj: ProjectKind) -> AABBGridHandle {
        let cells = self.object_cells(obj, aabb);
        let handle = self.objects.insert(StoreObject { obj, aabb });
        self.insert_cells(handle, cells);
        handle
    }

    fn object_cells(&self, object: ProjectKind, bounds: AABB) -> CellRange {
        if object.to_lot().is_some() {
            CellRange::checked(bounds)
                .filter(|range| range.len() <= MAX_LOT_CELLS)
                .expect("validated lot footprint")
        } else {
            self.cell_range(bounds)
        }
    }

    fn insert_cells(&mut self, handle: AABBGridHandle, cells: CellRange) {
        let single_cell = cells.first == cells.last;
        let kind = self.objects[handle].obj;
        for cell_id in cells.iter() {
            let cell = self.storage.cell_mut_unchecked(cell_id);
            let index = cell.entries.len();
            match kind {
                ProjectKind::Lot(_) => {
                    cell.lots.insert(index, handle);
                }
                ProjectKind::Road(road) => {
                    cell.roads.insert(road, handle);
                }
                _ => {}
            }
            self.positions.insert((handle, cell_id), index);
            cell.entries.push((handle, single_cell));
        }
    }

    fn remove_cell_entry(&mut self, cell_id: CellIdx, handle: AABBGridHandle, kind: ProjectKind) {
        let cell = self.storage.cell_mut_unchecked(cell_id);
        let index = self
            .positions
            .remove(&(handle, cell_id))
            .expect("indexed spatial membership");
        #[cfg(test)]
        {
            self.removal_scan_entries += 1;
        }
        cell.lots.remove(&index);
        if let ProjectKind::Road(road) = kind {
            if cell.roads.get(&road) == Some(&handle) {
                cell.roads.remove(&road);
            }
        }
        let last = cell.entries.len() - 1;
        cell.entries.swap_remove(index);
        if index != last {
            let moved = cell.entries[index].0;
            if cell.lots.remove(&last).is_some() {
                cell.lots.insert(index, moved);
            }
            *self
                .positions
                .get_mut(&(moved, cell_id))
                .expect("indexed spatial membership") = index;
        }
    }

    fn remove_cells(&mut self, handle: AABBGridHandle, cells: CellRange, kind: ProjectKind) {
        for cell in cells.iter() {
            self.remove_cell_entry(cell, handle, kind);
        }
    }

    fn remove(&mut self, handle: AABBGridHandle) {
        if let Some(object) = self.objects.remove(handle) {
            self.remove_cells(handle, self.object_cells(object.obj, object.aabb), object.obj);
        }
    }

    fn set_aabb(&mut self, handle: AABBGridHandle, aabb: AABB) {
        let object = &self.objects[handle];
        let kind = object.obj;
        let old_cells = self.object_cells(kind, object.aabb);
        let new_cells = self.object_cells(kind, aabb);
        self.objects[handle].aabb = aabb;
        if old_cells != new_cells {
            self.remove_cells(handle, old_cells, kind);
            self.insert_cells(handle, new_cells);
        }
    }

    fn query(
        &self,
        bounds: AABB,
        lots_only: bool,
    ) -> impl Iterator<Item = (AABBGridHandle, &AABB, &ProjectKind)> {
        let cells = if lots_only {
            CellRange::checked(bounds)
        } else {
            Some(self.cell_range(bounds))
        };
        let mut seen = FastSet::default();
        cells
            .into_iter()
            .flat_map(CellRange::iter)
            .filter_map(|cell| self.storage.cell(cell))
            .flat_map(move |cell| {
                if lots_only {
                    Either::Left(cell.lots.keys().map(|&index| cell.entries[index]))
                } else {
                    Either::Right(cell.entries.iter().copied())
                }
            })
            .filter_map(move |(handle, single_cell)| {
                if cells.is_some_and(|range| range.first != range.last)
                    && !single_cell
                    && !seen.insert(handle)
                {
                    return None;
                }
                let object = &self.objects[handle];
                bounds
                    .intersects(&object.aabb)
                    .then_some((handle, &object.aabb, &object.obj))
            })
    }
}

impl Default for SpatialMap {
    fn default() -> Self {
        Self {
            broad: BroadGrid {
                storage: SparseStorage::new(CELL_SIZE),
                objects: Default::default(),
                positions: Default::default(),
                #[cfg(test)]
                removal_scan_entries: 0,
            },
            occupancy: AABBGrid::new(512),
            occupancy_ids: Default::default(),
            cuts: AABBGrid::new(512),
            cut_ids: Default::default(),
            near: Default::default(),
            road_radii: Default::default(),
            ids: Default::default(),
            building_centers: Default::default(),
            center_revision: 0,
        }
    }
}

impl SpatialMap {
    /// Ordered traversal of existing building memberships for city summaries.
    pub fn next_building(&self, after: Option<BuildingID>) -> Option<BuildingID> {
        use std::ops::Bound::{Excluded, Included};

        let first = BuildingID::from(slotmapd::KeyData::from_ffi(0));
        let start = after.map_or(Included(ProjectKind::Building(first)), |building| {
            Excluded(ProjectKind::Building(building))
        });
        match self
            .ids
            .range((
                start,
                Included(ProjectKind::Building(BuildingID::default())),
            ))
            .next()
        {
            Some((ProjectKind::Building(id), _)) => Some(*id),
            _ => None,
        }
    }

    /// Ordered traversal of indexed roads, with a cursor that can resume on the same snapshot.
    pub fn next_road(&self, after: Option<RoadID>) -> Option<RoadID> {
        use std::ops::Bound::{Excluded, Included};

        let first = RoadID::from(slotmapd::KeyData::from_ffi(0));
        let start = after.map_or(Included(ProjectKind::Road(first)), |road| {
            Excluded(ProjectKind::Road(road))
        });
        match self
            .ids
            .range((start, Included(ProjectKind::Road(RoadID::default()))))
            .next()
        {
            Some((ProjectKind::Road(id), _)) => Some(*id),
            _ => None,
        }
    }

    #[cfg(test)]
    pub(super) fn removal_scan_entries(&self) -> usize {
        self.broad.removal_scan_entries
    }

    /// Visit nearby road cells in a stable order, including after rebuilding the index.
    /// Limit raw entries so duplicate memberships cannot lengthen a parking request.
    pub(crate) fn parking_roads(&self, center: Vec2, radius: f32) -> impl Iterator<Item = RoadID> + '_ {
        let bounds = Circle { center, radius }.bbox();
        let mut cells: Vec<_> = CellRange::checked(bounds)
            .into_iter()
            .flat_map(CellRange::iter)
            .collect();
        let (cx, cy) = self.broad.storage.cell_id(center);
        cells.sort_unstable_by_key(|&(x, y)| (x.abs_diff(cx).max(y.abs_diff(cy)), x, y));
        let mut seen = FastSet::default();
        cells
            .into_iter()
            .filter_map(|cell| self.broad.storage.cell(cell))
            .flat_map(|cell| cell.roads.iter())
            .take(128)
            .filter_map(move |(&road, handle)| {
                (seen.insert(road) && bounds.intersects(&self.broad.objects[*handle].aabb))
                    .then_some(road)
            })
    }

    /// Advance one local sidewalk query, charging each raw membership and
    /// end-of-cell check before examining it.
    pub(crate) fn next_parking_walk_road(
        &self,
        center: Vec2,
        cursor: &mut ParkingWalkRoadCursor,
        work: &mut usize,
    ) -> Result<Option<RoadID>, ()> {
        const RADIUS: f32 = 24.0;
        let bounds = Circle {
            center,
            radius: RADIUS,
        }
        .bbox();
        let cells = cursor.cells.get_or_insert_with(|| {
            let mut cells: Vec<_> = CellRange::checked(bounds)
                .into_iter()
                .flat_map(CellRange::iter)
                .collect();
            let (cx, cy) = self.broad.storage.cell_id(center);
            cells.sort_unstable_by_key(|&(x, y)| (x.abs_diff(cx).max(y.abs_diff(cy)), x, y));
            cells
        });
        while let Some(&key) = cells.get(cursor.cell) {
            *work = work.checked_sub(1).ok_or(())?;
            let entry = self.broad.storage.cell(key).and_then(|cell| {
                use std::ops::Bound::{Excluded, Unbounded};
                let start = cursor.after.map_or(Unbounded, Excluded);
                cell.roads.range((start, Unbounded)).next()
            });
            if let Some((&road, &handle)) = entry {
                cursor.after = Some(road);
                if cursor.seen.insert(road) && bounds.intersects(&self.broad.objects[handle].aabb) {
                    return Ok(Some(road));
                }
            } else {
                cursor.cell += 1;
                cursor.after = None;
            }
        }
        Ok(None)
    }

    pub fn road_pick_padding(&self) -> f32 {
        // The deck tessellator caps a join at ten times the half-width.
        self.road_radii
            .last_key_value()
            .map_or(0.0, |(radius, _)| 10.0 * radius.0)
    }

    fn set_near(&mut self, kind: ProjectKind, shape: ShapeEnum) {
        if matches!(kind, ProjectKind::Road(_)) {
            self.remove_near(kind);
            if let ShapeEnum::BoldLine(line) = &shape {
                *self
                    .road_radii
                    .entry(OrderedFloat(line.radius))
                    .or_default() += 1;
            }
        }
        self.near.insert(kind, shape.into());
    }

    fn remove_near(&mut self, kind: ProjectKind) {
        if let Some(shape) = self.near.remove(&kind) {
            if let (ProjectKind::Road(_), ShapeEnum::BoldLine(line)) = (kind, shape.as_ref()) {
                let key = OrderedFloat(line.radius);
                if let std::collections::btree_map::Entry::Occupied(mut count) =
                    self.road_radii.entry(key)
                {
                    *count.get_mut() -= 1;
                    if *count.get() == 0 {
                        count.remove();
                    }
                }
            }
        }
    }

    pub fn insert(&mut self, obj: &impl SpatialMapObject) {
        let kind = obj.kind();
        let shape = obj.shape();
        let handle = self.broad.insert(shape.bbox(), kind);
        if let Some(old_handle) = self.ids.insert(kind, handle) {
            self.broad.remove(old_handle);
        }
        self.update_auxiliary(obj);
        self.set_near(kind, shape);
        if let Some((id, center)) = kind.as_building().zip(obj.building_center()) {
            self.set_building_center(id, center);
        }
    }

    pub fn remove(&mut self, kind: impl Into<ProjectKind>) {
        let kind = kind.into();
        if let Some(id) = self.ids.remove(&kind) {
            self.broad.remove(id);
            if let Some(handle) = self.occupancy_ids.remove(&kind) {
                self.occupancy.remove(handle);
            }
            if let Some(handle) = self.cut_ids.remove(&kind) {
                self.cuts.remove(handle);
            }
            self.remove_near(kind);
            if let Some(id) = kind.as_building() {
                self.remove_building_center(id);
            }
        } else {
            warn!(
                "trying to remove {:?} from spatial map but it wasn't present",
                kind
            )
        }
    }

    pub(super) fn remove_lots(&mut self, lots: impl IntoIterator<Item = LotID>) {
        // Lots have no entries in the occupancy or cut influence grids.
        for id in lots {
            let kind = ProjectKind::Lot(id);
            if let Some(handle) = self.ids.remove(&kind) {
                self.broad.remove(handle);
                self.near.remove(&kind);
            }
        }
    }

    pub fn update(&mut self, obj: &impl SpatialMapObject) {
        let kind = obj.kind();
        let shape = obj.shape();
        if let Some(id) = self.ids.get(&kind) {
            self.broad.set_aabb(*id, shape.bbox());
            self.update_auxiliary(obj);
            self.set_near(kind, shape);
            if let Some((id, center)) = kind.as_building().zip(obj.building_center()) {
                self.set_building_center(id, center);
            }
        } else {
            warn!(
                "trying to update shape {:?} from spatial map but it wasn't present",
                kind
            )
        }
    }

    fn set_building_center(&mut self, id: BuildingID, center: Vec2) {
        let block = self
            .building_centers
            .entry(center_block(id))
            .or_insert_with(|| BuildingCenters {
                revision: 0,
                points: Vec::new(),
                bounds: AABB::new_ll_ur(center, center),
            });
        if let Some((_, point)) = block.points.iter_mut().find(|(owner, _)| *owner == id) {
            if *point == center {
                return;
            }
            *point = center;
            block.recalculate_bounds();
        } else {
            block.points.push((id, center));
            block.bounds =
                AABB::new_ll_ur(block.bounds.ll.min(center), block.bounds.ur.max(center));
        }
        self.center_revision += 1;
        block.revision = self.center_revision;
    }

    fn remove_building_center(&mut self, id: BuildingID) {
        let key = center_block(id);
        let Some(block) = self.building_centers.get_mut(&key) else {
            return;
        };
        let Some(index) = block.points.iter().position(|&(owner, _)| owner == id) else {
            return;
        };
        block.points.swap_remove(index);
        self.center_revision += 1;
        if block.points.is_empty() {
            self.building_centers.remove(&key);
        } else {
            block.recalculate_bounds();
            block.revision = self.center_revision;
        }
    }

    pub(crate) fn center_revision(&self) -> u64 {
        self.center_revision
    }

    pub(crate) fn center_block_count(&self) -> usize {
        self.building_centers.len()
    }

    pub(crate) fn center_blocks(&self) -> impl Iterator<Item = (u32, &BuildingCenters)> + '_ {
        self.building_centers.iter().map(|(&id, block)| (id, block))
    }

    pub(super) fn update_auxiliary(&mut self, obj: &impl SpatialMapObject) {
        let kind = obj.kind();
        self.set_additional_occupancy(kind, obj.additional_occupancy());
        match (self.cut_ids.get(&kind).copied(), obj.cut_influence()) {
            (Some(handle), Some(bounds)) => self.cuts.set_aabb(handle, bounds),
            (None, Some(bounds)) => {
                self.cut_ids.insert(kind, self.cuts.insert(bounds, kind));
            }
            (Some(handle), None) => {
                self.cut_ids.remove(&kind);
                self.cuts.remove(handle);
            }
            (None, None) => {}
        }
    }

    pub(super) fn set_additional_occupancy(&mut self, kind: ProjectKind, bounds: Option<AABB>) {
        match (self.occupancy_ids.get(&kind).copied(), bounds) {
            (Some(handle), Some(bounds)) => self.occupancy.set_aabb(handle, bounds),
            (None, Some(bounds)) => {
                self.occupancy_ids
                    .insert(kind, self.occupancy.insert(bounds, kind));
            }
            (Some(handle), None) => {
                self.occupancy_ids.remove(&kind);
                self.occupancy.remove(handle);
            }
            (None, None) => {}
        }
    }

    pub(super) fn update_cut_influence(&mut self, obj: &impl SpatialMapObject) {
        if let Some(&handle) = self.cut_ids.get(&obj.kind()) {
            self.cuts
                .set_aabb(handle, obj.cut_influence().expect("indexed cut influence"));
        }
    }

    pub(super) fn cut_candidates(&self, bounds: AABB) -> impl Iterator<Item = ProjectKind> + '_ {
        self.cuts.query(bounds).map(|(_, _, &object)| object)
    }

    pub fn query_around(
        &self,
        center: Vec2,
        radius: f32,
        filter: ProjectFilter,
    ) -> impl Iterator<Item = ProjectKind> + '_ {
        self.query(Circle { center, radius }, filter)
    }

    /// Road candidates for lookups whose result is ordered independently of
    /// the spatial index, such as nearest lane with an ID tie-breaker.
    pub(super) fn roads_around(
        &self,
        center: Vec2,
        radius: f32,
    ) -> impl Iterator<Item = RoadID> + '_ {
        let circle = Circle { center, radius };
        let bounds = circle.bbox();
        let cells = self.broad.cell_range(bounds);
        let multiple_cells = cells.first != cells.last;
        let mut seen = FastSet::default();
        cells
            .iter()
            .filter_map(|cell| self.broad.storage.cell(cell))
            .flat_map(|cell| cell.roads.iter())
            .filter_map(move |(&road, &handle)| {
                if (multiple_cells && !seen.insert(road))
                    || !bounds.intersects(&self.broad.objects[handle].aabb)
                {
                    return None;
                }
                let shape = self.near.get(&ProjectKind::Road(road))?;
                circle.intersects(shape.as_ref()).then_some(road)
            })
    }

    pub(super) fn query_retrofit_roads(
        &self,
        circle: Circle,
        work: &mut usize,
    ) -> Result<impl Iterator<Item = RoadID> + '_, WaterEditError> {
        Ok(self
            .query_with_projection_work(circle, ProjectFilter::ROAD, work)?
            .filter_map(|kind| match kind {
                ProjectKind::Road(road) => Some(road),
                _ => None,
            }))
    }

    pub(super) fn query_with_projection_work<'a>(
        &'a self,
        shape: impl Intersect<ShapeEnum> + 'a,
        filter: ProjectFilter,
        work: &mut usize,
    ) -> Result<impl Iterator<Item = ProjectKind> + 'a, WaterEditError> {
        let bounds = shape.bbox();
        self.reserve_apron_query(bounds, work)?;
        let mut candidates = Vec::new();
        let mut point_work = 0usize;
        for (_, _, kind) in self.broad.query(bounds, filter.0 == ProjectFilter::LOT.0) {
            if !filter.test(kind) {
                continue;
            }
            let Some(candidate) = self.near.get(kind).map(AsRef::as_ref) else {
                continue;
            };
            let points = match candidate {
                ShapeEnum::BoldLine(line) => line.line.n_points(),
                ShapeEnum::Polygon(polygon) => polygon.len(),
                _ => 0,
            };
            point_work = point_work.saturating_add(points);
            candidates.push((*kind, candidate));
        }
        // Every broad-phase candidate may require a full projection.
        spend_water_work(work, point_work)?;
        Ok(candidates
            .into_iter()
            .filter_map(move |(kind, candidate)| shape.intersects(candidate).then_some(kind)))
    }

    /// Find buildings whose zone or physical footprint bounds intersect the query.
    pub fn building_candidates(&self, bounds: AABB) -> impl Iterator<Item = BuildingID> + '_ {
        self.construction_candidates(bounds, ProjectFilter::BUILDING)
            .filter_map(|project| project.as_building())
    }

    /// Find roads by footprint bounds for callers that test their centre-line segments.
    pub fn road_candidates(&self, bounds: AABB) -> impl Iterator<Item = RoadID> + '_ {
        self.broad
            .query(bounds, false)
            .filter_map(|(_, _, object)| match *object {
                ProjectKind::Road(id) => Some(id),
                _ => None,
            })
    }

    pub fn query<'a>(
        &'a self,
        shape: impl Intersect<ShapeEnum> + Intersect<AABB> + Clone + 'a,
        filter: ProjectFilter,
    ) -> impl Iterator<Item = ProjectKind> + 'a {
        self.broad
            .query(shape.bbox(), filter.0 == ProjectFilter::LOT.0)
            .filter(move |&(_, _, p)| filter.test(p))
            .filter_map(move |(_, _, p)| shape.intersects(self.near.get(p)?.as_ref()).then_some(*p))
    }

    /// Meter the broad and exact tests used while positioning a road in the tool.
    pub(crate) fn road_placement_candidates(
        &self,
        bounds: AABB,
        remaining: &mut usize,
    ) -> Result<impl Iterator<Item = ProjectKind> + '_, WaterEditError> {
        self.reserve_apron_query(bounds, remaining)?;
        Ok(self.broad.query(bounds, false).filter_map(|(_, _, &kind)| {
            matches!(kind, ProjectKind::Road(_) | ProjectKind::Intersection(_)).then_some(kind)
        }))
    }

    pub(crate) fn reserve_apron_query(&self, bounds: AABB, work: &mut usize) -> Result<(), WaterEditError> {
        let cells = CellRange::checked(bounds).ok_or(WaterEditError::Limit)?;
        spend_water_work(work, cells.len())?;
        for cell in cells.iter().filter_map(|id| self.broad.storage.cell(id)) {
            // Charge raw memberships before deduplication or exact testing.
            spend_water_work(work, cell.entries.len().saturating_mul(2))?;
        }
        Ok(())
    }

    /// Pays for a circle query before it runs: the cells it visits, every raw membership in them
    /// and the exact shape test each membership can cost. Deduplication and the broad filters
    /// only ever do less than this.
    pub(crate) fn reserve_circle_query(
        &self,
        center: Vec2,
        radius: f32,
        work: &mut usize,
    ) -> Result<(), WaterEditError> {
        let bounds = Circle { center, radius }.bbox();
        let cells = CellRange::checked(bounds).ok_or(WaterEditError::Limit)?;
        spend_water_work(work, cells.len())?;
        for cell in cells.iter().filter_map(|id| self.broad.storage.cell(id)) {
            for &(handle, _) in &cell.entries {
                let shape_cost: usize = self
                    .near
                    .get(&self.broad.objects[handle].obj)
                    .map_or(1, |shape| match shape.as_ref() {
                        ShapeEnum::BoldLine(line) => line.line.n_points(),
                        ShapeEnum::Polygon(polygon) => polygon.len(),
                        ShapeEnum::BoldSpline(_) => SPLINE_TEST_COST,
                        _ => 1,
                    });
                spend_water_work(work, shape_cost.saturating_add(2))?;
            }
        }
        Ok(())
    }

    pub(super) fn reserve_lot_query(
        &self,
        bounds: AABB,
        per_lot: usize,
        changed_objects: usize,
        new_lots: usize,
        work: &mut usize,
    ) -> Result<(), WaterEditError> {
        let cells = CellRange::checked(bounds).ok_or(WaterEditError::Limit)?;
        let storage = &self.broad.storage;
        // Reserve both lot queries, including empty cells and repeated lot
        // memberships. Generated lots can span at most 3x3 cells.
        spend_water_work(
            work,
            cells
                .len()
                .saturating_mul(changed_objects.saturating_add(3))
                .saturating_add(new_lots.saturating_mul(per_lot.saturating_add(3 * GENERATED_LOT_CELLS))),
        )?;
        for cell in cells.iter() {
            if let Some(cell) = storage.cell(cell) {
                spend_water_work(work, cell.lots.len().saturating_mul(2))?;
            }
        }
        let mut removal_cells = FastSet::default();
        // Lots can straddle cells outside the query. Charge every membership.
        for (_, lot_bounds, object) in self.broad.query(bounds, true) {
            if object.to_lot().is_some() {
                spend_water_work(work, per_lot)?;
                self.reserve_lot_removal_cells(
                    CellRange::checked(*lot_bounds).expect("indexed lot footprint"),
                    changed_objects,
                    &mut removal_cells,
                    work,
                )?;
            }
        }
        if new_lots > 0 {
            // A merge can clear lots generated during the live connection.
            // Allow a rounded-up lot diagonal beyond the query for those lots.
            let possible = bounds.expand(super::MAX_LOT_SIZE * 1.5);
            self.reserve_lot_removal_cells(
                CellRange::checked(possible).ok_or(WaterEditError::Limit)?,
                changed_objects,
                &mut removal_cells,
                work,
            )?;
        }
        Ok(())
    }

    pub(super) fn reserve_lot_removals(
        &self,
        ids: impl IntoIterator<Item = LotID>,
        generated_regions: impl IntoIterator<Item = AABB>,
        new_lots: usize,
        changed_objects: usize,
        work: &mut usize,
    ) -> Result<(), WaterEditError> {
        let mut removal_cells = FastSet::default();
        // Include the memberships that would be created before a staged merge.
        spend_water_work(work, new_lots.saturating_mul(1 + 2 * GENERATED_LOT_CELLS))?;
        for id in ids {
            spend_water_work(work, 1)?;
            if let Some(&handle) = self.ids.get(&ProjectKind::Lot(id)) {
                self.reserve_lot_removal_cells(
                    CellRange::checked(self.broad.objects[handle].aabb)
                        .expect("indexed lot footprint"),
                    changed_objects,
                    &mut removal_cells,
                    work,
                )?;
            }
        }
        for bounds in generated_regions {
            self.reserve_lot_removal_cells(
                CellRange::checked(bounds).ok_or(WaterEditError::Limit)?,
                changed_objects,
                &mut removal_cells,
                work,
            )?;
        }
        Ok(())
    }

    fn reserve_lot_removal_cells(
        &self,
        range: CellRange,
        changed_objects: usize,
        seen: &mut FastSet<CellIdx>,
        work: &mut usize,
    ) -> Result<(), WaterEditError> {
        spend_water_work(work, range.len())?;
        for cell in range.iter() {
            if seen.insert(cell) {
                spend_water_work(work, changed_objects.saturating_add(1))?;
            }
        }
        Ok(())
    }

    pub(crate) fn reserve_construction_query(
        &self,
        bounds: AABB,
        work: &mut usize,
    ) -> Result<(), WaterEditError> {
        let cells = CellRange::checked(bounds).ok_or(WaterEditError::Limit)?;
        let occupancy = self.occupancy.storage();
        let occupied_cells = CellRange {
            first: occupancy.cell_id(bounds.ll),
            last: occupancy.cell_id(bounds.ur),
        };
        spend_water_work(
            work,
            cells
                .len()
                .saturating_add(occupied_cells.len())
                .saturating_mul(3),
        )?;
        for key in cells.iter() {
            if let Some(cell) = self.broad.storage.cell(key) {
                spend_water_work(work, cell.entries.len().saturating_mul(2))?;
            }
        }
        for key in occupied_cells.iter() {
            if let Some(cell) = occupancy.cell(key) {
                spend_water_work(work, cell.objs.len().saturating_mul(2))?;
            }
        }
        Ok(())
    }

    /// A zoned building has separate bounds for its polygon and physical footprint.
    pub(crate) fn construction_candidates(
        &self,
        bounds: AABB,
        filter: ProjectFilter,
    ) -> impl Iterator<Item = ProjectKind> + '_ {
        let additional = self.occupancy.query(bounds).filter(move |&(_, _, object)| {
            let primary = self.broad.objects[self.ids[object]].aabb;
            !primary.intersects(&bounds)
        });
        self.broad
            .query(bounds, filter.0 == ProjectFilter::LOT.0)
            .chain(additional)
            .filter(move |&(_, _, object)| filter.test(object))
            .map(|(_, _, object)| *object)
    }

    pub fn debug_grid(&self) -> impl Iterator<Item = AABB> + '_ {
        self.broad
            .objects
            .values()
            .chain(
                self.occupancy
                    .handles()
                    .filter_map(move |x| self.occupancy.get(x)),
            )
            .map(|obj| obj.aabb)
    }

    pub fn contains<T: Into<ProjectKind>>(&self, p: T) -> bool {
        let kind = p.into();

        let v = unwrap_ret!(self.ids.get(&kind), false);
        self.broad.objects.contains_key(*v) && self.near.get(&kind).is_some()
    }

    pub fn objects(&self) -> impl Iterator<Item = &ProjectKind> + '_ {
        self.ids.keys()
    }

    pub(crate) fn lots_after(&self, after: Option<LotID>) -> impl Iterator<Item = LotID> + '_ {
        let lower = after.map_or(ProjectKind::Building(BuildingID::null()), ProjectKind::Lot);
        self.ids
            .range((Excluded(lower), Excluded(ProjectKind::Ground)))
            .filter_map(|(&kind, _)| kind.to_lot())
    }

    pub(super) fn next_intersection(&self, after: Option<IntersectionID>) -> Option<IntersectionID> {
        use std::ops::Bound::{Excluded, Unbounded};

        // Intersection keys are the first variant in ProjectKind order.
        let lower = after.map_or(Unbounded, |id| Excluded(ProjectKind::Intersection(id)));
        match self.ids.range((lower, Unbounded)).next()?.0 {
            ProjectKind::Intersection(id) => Some(*id),
            _ => None,
        }
    }
}

impl BuildingCenters {
    fn recalculate_bounds(&mut self) {
        let first = self.points[0].1;
        let (ll, ur) = self
            .points
            .iter()
            .fold((first, first), |(ll, ur), &(_, pos)| {
                (ll.min(pos), ur.max(pos))
            });
        self.bounds = AABB::new_ll_ur(ll, ur);
    }
}

impl SpatialMapObject for Intersection {
    fn kind(&self) -> ProjectKind {
        ProjectKind::Intersection(self.id)
    }

    fn shape(&self) -> ShapeEnum {
        self.bcircle().into()
    }

    fn cut_influence(&self) -> Option<AABB> {
        let mut circle = self.bcircle();
        circle.radius *= 2.0;
        Some(circle.bbox())
    }
}

impl SpatialMapObject for Road {
    fn kind(&self) -> ProjectKind {
        ProjectKind::Road(self.id)
    }

    fn shape(&self) -> ShapeEnum {
        self.boldline().into()
    }

    fn additional_occupancy(&self) -> Option<AABB> {
        let bounds = super::road_support_bounds(self);
        let primary = self.points().bbox().flatten().expand(self.width * 0.5);
        (!primary.contains(bounds.ll) || !primary.contains(bounds.ur)).then_some(bounds)
    }

    fn cut_influence(&self) -> Option<AABB> {
        Some(
            self.points()
                .bbox()
                .flatten()
                .expand(13.0 + self.width * 3.0),
        )
    }
}

impl SpatialMapObject for Lot {
    fn kind(&self) -> ProjectKind {
        ProjectKind::Lot(self.id)
    }

    fn shape(&self) -> ShapeEnum {
        self.shape.into()
    }
}

impl SpatialMapObject for Building {
    fn kind(&self) -> ProjectKind {
        ProjectKind::Building(self.id)
    }

    fn shape(&self) -> ShapeEnum {
        if let Some(ref z) = self.zone {
            return z.poly.clone().into();
        }
        self.obb.into()
    }

    fn additional_occupancy(&self) -> Option<AABB> {
        self.zone.as_ref().map(|_| self.obb.bbox())
    }

    fn cut_influence(&self) -> Option<AABB> {
        Some(self.obb.expand(25.0).bbox())
    }

    fn building_center(&self) -> Option<Vec2> {
        Some(self.obb.center())
    }
}

#[derive(Copy, Clone)]
pub struct ProjectFilter(u8);

impl ProjectFilter {
    pub const INTER: Self = Self(1);
    pub const ROAD: Self = Self(2);
    pub const BUILDING: Self = Self(4);
    pub const LOT: Self = Self(8);
    pub const ALL: Self = Self(!0);

    pub fn test(self, p: &ProjectKind) -> bool {
        match p {
            ProjectKind::Intersection(_) => (self.0 & Self::INTER.0) != 0,
            ProjectKind::Road(_) => (self.0 & Self::ROAD.0) != 0,
            ProjectKind::Building(_) => (self.0 & Self::BUILDING.0) != 0,
            ProjectKind::Lot(_) => (self.0 & Self::LOT.0) != 0,
            ProjectKind::Ground => true,
        }
    }
}

impl BitOr for ProjectFilter {
    type Output = Self;

    fn bitor(self, rhs: Self) -> Self {
        Self(self.0 | rhs.0)
    }
}

impl Sub for ProjectFilter {
    type Output = Self;

    #[inline]
    fn sub(self, rhs: Self) -> Self::Output {
        Self(self.0 & !rhs.0)
    }
}

impl Neg for ProjectFilter {
    type Output = Self;

    #[inline]
    fn neg(self) -> Self::Output {
        Self(!self.0)
    }
}

#[test]
fn p7_spatial_projection_order_and_allocator() {
    use crate::map::{LanePatternBuilder, MapProject};
    use geom::{vec3, OBB};

    let mut map = Map::empty();
    let (_, road) = map
        .make_connection(
            MapProject::ground(vec3(60.0, 150.0, 0.0)),
            MapProject::ground(vec3(240.0, 150.0, 0.0)),
            None,
            &LanePatternBuilder::new().build(),
        )
        .unwrap();
    let pos = map.roads()[road].points().middle();
    assert_eq!(
        map.project(pos, 1.0, ProjectFilter::ALL).kind,
        ProjectKind::Road(road)
    );
    let shape = OBB::new(pos.xy(), Vec2::X, 4.0, 4.0);
    let [first, middle, last] = [0; 3].map(|_| Lot::insert(&mut map, road, shape, pos.z));
    assert_eq!(
        map.project(pos, 1.0, ProjectFilter::ALL).kind,
        ProjectKind::Lot(first)
    );
    map.spatial_map.remove(first);
    map.remove_lot_record(first).unwrap();

    // The stock mixed grid swapped the last entry into the removed position.
    let hits = map
        .spatial_map
        .query(pos.xy(), ProjectFilter::LOT)
        .collect::<Vec<_>>();
    assert_eq!(hits, [ProjectKind::Lot(last), ProjectKind::Lot(middle)]);
    assert_eq!(
        map.project(pos, 1.0, ProjectFilter::ALL).kind,
        ProjectKind::Lot(last)
    );
    let reused = Lot::insert(&mut map, road, shape, pos.z);
    assert_ne!(reused, first);
    assert!(map.get(first).is_none());
    assert_eq!(
        map.project(pos, 1.0, ProjectFilter::ALL).kind,
        ProjectKind::Lot(last)
    );
}

#[cfg(test)]
#[test]
fn building_candidate_cursor_matches_both_grids_with_one_unit_grants() {
    use geom::vec2;

    struct BuildingBounds(BuildingID, AABB, Option<AABB>);

    impl SpatialMapObject for BuildingBounds {
        fn kind(&self) -> ProjectKind {
            ProjectKind::Building(self.0)
        }

        fn shape(&self) -> ShapeEnum {
            self.1.into()
        }

        fn additional_occupancy(&self) -> Option<AABB> {
            self.2
        }
    }

    let rect = |x1, y1, x2, y2| AABB::new_ll_ur(vec2(x1, y1), vec2(x2, y2));
    let mut ids = slotmapd::HopSlotMap::<BuildingID, ()>::with_key();
    let [first, both, additional, miss, boundary] = [(); 5].map(|()| ids.insert(()));
    let mut map = SpatialMap::default();
    for building in [
        BuildingBounds(first, rect(40., 4., 110., 12.), None),
        BuildingBounds(
            both,
            rect(495., 5., 525., 10.),
            Some(rect(490., 3., 545., 15.)),
        ),
        BuildingBounds(
            additional,
            rect(495., 55., 530., 65.),
            Some(rect(480., 5., 535., 14.)),
        ),
        BuildingBounds(miss, rect(530., 30., 545., 40.), None),
    ] {
        map.insert(&building);
    }
    let compare = |map: &SpatialMap, bounds, expected: &[BuildingID]| {
        let original: Vec<_> = map.building_candidates(bounds).collect();
        assert_eq!(original, expected);

        let mut cursor = BuildingCandidateCursor::new(map, bounds);
        let mut next = || {
            let mut grant = Some(());
            cursor.next(map, &mut || grant.take().is_some())
        };
        assert_eq!(next(), Poll::Pending, "the first grant visits a cell");
        let mut hits = Vec::new();
        for _ in 0..64 {
            match next() {
                Poll::Ready(Some(id)) => hits.push(id),
                Poll::Pending => {}
                Poll::Ready(None) => {
                    assert_eq!(hits, original, "cursor results for {bounds:?}");
                    return;
                }
            }
        }
        panic!("the cursor must complete both grid scans");
    };
    compare(&map, rect(49., 0., 555., 20.), &[first, both, additional]);

    // The primary box starts in the next cell. Only the physical footprint can yield this ID.
    map.insert(&BuildingBounds(
        boundary,
        rect(100., 15., 120., 25.),
        Some(rect(97., 22., 117., 42.)),
    ));
    compare(&map, rect(29., 14.5, 99.999992, 25.5), &[boundary]);
}

#[cfg(test)]
mod parking_walk_tests {
    use super::*;

    struct TestRoad(RoadID, Circle);

    impl SpatialMapObject for TestRoad {
        fn kind(&self) -> ProjectKind {
            ProjectKind::Road(self.0)
        }

        fn shape(&self) -> ShapeEnum {
            self.1.into()
        }
    }

    #[test]
    fn pathpark_pedestrian_road_cursor_counts_rejected_and_duplicate_memberships() {
        let mut ids = slotmapd::HopSlotMap::<RoadID, ()>::with_key();
        let mut grid = SpatialMap::default();
        let center = Vec2::new(25., 25.);
        for _ in 0..130 {
            let id = ids.insert(());
            grid.insert(&TestRoad(
                id,
                Circle {
                    center: Vec2::splat(0.25),
                    radius: 0.1,
                },
            ));
        }
        let lane_road = ids.insert(());
        grid.insert(&TestRoad(lane_road, Circle { center, radius: 1. }));
        assert!(!grid
            .parking_roads(center, 24.)
            .any(|road| road == lane_road));

        let mut cursor = ParkingWalkRoadCursor::default();
        for slice in [1, 64, 65] {
            let mut work = slice;
            assert_eq!(
                grid.next_parking_walk_road(center, &mut cursor, &mut work),
                Err(())
            );
            assert_eq!(work, 0);
        }
        let mut one = 1;
        assert_eq!(
            grid.next_parking_walk_road(center, &mut cursor, &mut one),
            Ok(Some(lane_road))
        );
        assert_eq!(one, 0);
        assert_eq!(
            grid.next_parking_walk_road(center, &mut cursor, &mut 1),
            Ok(None)
        );

        let boundary = Vec2::splat(50.);
        let mut grid = SpatialMap::default();
        grid.insert(&TestRoad(
            lane_road,
            Circle {
                center: boundary,
                radius: 1.,
            },
        ));
        let mut cursor = ParkingWalkRoadCursor::default();
        let mut work = 1;
        assert_eq!(
            grid.next_parking_walk_road(boundary, &mut cursor, &mut work),
            Ok(Some(lane_road))
        );
        // The same road belongs to four cells. Each duplicate and each cell
        // completion still costs a unit.
        let mut work = 6;
        assert_eq!(
            grid.next_parking_walk_road(boundary, &mut cursor, &mut work),
            Err(())
        );
        assert_eq!(
            grid.next_parking_walk_road(boundary, &mut cursor, &mut 1),
            Ok(None)
        );
    }
}
