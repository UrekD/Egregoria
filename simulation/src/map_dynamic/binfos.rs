use crate::map::{Building, BuildingID, BuildingKind, Map};
use crate::souls::demography::{slot_key, MIN_SLOT_KEY_BYTES};
use crate::souls::residence::Residences;
use crate::{SlotBuffer, SoulID};
use common::saveload::{Bincode, Encoder, WireReader};
use geom::Vec2;
use ordered_float::OrderedFloat;
use prototypes::{FreightStationPrototypeID, GoodsCompanyID};
use serde::{ser::SerializeSeq, Deserialize, Serialize};
use slotmapd::SecondaryMap;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, HashMap};
use std::io;
use std::ops::Bound::{Excluded, Included, Unbounded};
use std::sync::LazyLock;

#[derive(Clone, Default, Serialize, Deserialize, Debug)]
pub struct BuildingInfo {
    pub owner: Option<SoulID>,
    pub inside: Vec<SoulID>,
    pub residents: BTreeSet<SoulID>,
}

#[derive(Clone, Default, Serialize, Deserialize, Debug)]
pub struct BuildingInfos {
    assignment: SecondaryMap<BuildingID, BuildingInfo>,
    owners: BTreeMap<SoulID, BuildingID>,
    residences: BTreeMap<SoulID, BuildingID>,
    business_addresses: BTreeSet<BuildingID>,
    #[serde(skip)]
    vacancies: Option<Vacancies>,
    #[serde(skip)]
    vacancy_changes: BTreeSet<BuildingID>,
    #[serde(skip)]
    utility_owner_revision: u64,
    #[serde(skip)]
    coverage_occupancy_revision: u64,
    // Addresses whose owner changed since the regional utility publication last read them.
    #[serde(skip)]
    owner_changes: BTreeSet<BuildingID>,
    // The latest occupancy change of each address, indexed both ways for coverage
    // currency. Both hold at most one entry per address.
    #[serde(skip)]
    occupancy_by_revision: BTreeMap<u64, BuildingID>,
    #[serde(skip)]
    occupancy_latest: BTreeMap<BuildingID, u64>,
    #[serde(skip)]
    spatial_homes: VacantHomeIndex,
    #[serde(skip)]
    home_index_progress: HomeIndexProgress,
    #[serde(skip)]
    home_changes: HomeChanges,
    #[serde(skip)]
    home_door_cells: SecondaryMap<BuildingID, HomeCell>,
    #[serde(skip)]
    home_change_cursor: Option<BuildingID>,
    #[cfg(test)]
    #[serde(skip)]
    pub(crate) vacancy_refresh_inspections: usize,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize)]
enum HomeIndexProgress {
    #[default]
    New,
    Building(BuildingID),
    Ready,
}

#[derive(Clone, Debug, Default)]
struct Vacancies {
    homes: BTreeSet<BuildingID>,
    unowned: BTreeSet<BuildingID>,
}

const VACANCY_CELL_SIZE: f32 = 128.0;
const PLACEMENT_RING_MAX: i32 = 8;
const PLACEMENT_CELL_COUNT: u16 = (2 * PLACEMENT_RING_MAX + 1).pow(2) as u16;
pub(crate) type HomeCell = (i32, i32);

static PLACEMENT_CELLS: LazyLock<Vec<HomeCell>> = LazyLock::new(|| {
    let mut cells = vec![(0, 0)];
    for radius in 1..=PLACEMENT_RING_MAX {
        for dx in -radius..=radius {
            if dx.abs() == radius {
                cells.extend((-radius..=radius).map(|dy| (dx, dy)));
            } else {
                cells.extend([(dx, -radius), (dx, radius)]);
            }
        }
    }
    cells
});

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub(crate) struct HomeSearchCursor {
    pub(crate) cell: u16,
    /// The next candidate in a cell whose inspection has already been charged.
    pub(crate) next_home: Option<BuildingID>,
}

impl HomeSearchCursor {
    pub(crate) fn is_valid(self) -> bool {
        self.cell < PLACEMENT_CELL_COUNT
    }
}

pub(crate) fn home_search_cell(pos: Vec2) -> HomeCell {
    (
        (pos.x / VACANCY_CELL_SIZE).floor() as i32,
        (pos.y / VACANCY_CELL_SIZE).floor() as i32,
    )
}

pub(crate) fn has_home_cell_near<T>(cells: &BTreeMap<HomeCell, T>, pos: Vec2) -> bool {
    if cells.is_empty() || !pos.is_finite() {
        return false;
    }
    let (x, y) = home_search_cell(pos);
    let min_y = y.saturating_sub(PLACEMENT_RING_MAX);
    let max_y = y.saturating_add(PLACEMENT_RING_MAX);
    (x.saturating_sub(PLACEMENT_RING_MAX)..=x.saturating_add(PLACEMENT_RING_MAX))
        .any(|x| cells.range((x, min_y)..=(x, max_y)).next().is_some())
}

#[derive(Clone, Debug, Default)]
pub(crate) struct HomeChanges {
    // ID order controls refresh order. General refreshes can also have no
    // residential cell, for example when a building has been removed.
    by_home: BTreeMap<BuildingID, Option<HomeCell>>,
    by_cell: HashMap<HomeCell, usize>,
}

impl HomeChanges {
    pub(crate) fn insert(&mut self, home: BuildingID, cell: Option<HomeCell>) {
        let previous = self.by_home.insert(home, cell).flatten();
        if previous == cell {
            return;
        }
        if let Some(previous) = previous {
            self.remove_cell(previous);
        }
        if let Some(cell) = cell {
            *self.by_cell.entry(cell).or_default() += 1;
        }
    }

    pub(crate) fn remove(&mut self, home: &BuildingID) {
        if let Some(cell) = self.by_home.remove(home).flatten() {
            self.remove_cell(cell);
        }
    }

    fn remove_cell(&mut self, cell: HomeCell) {
        let count = self.by_cell.get_mut(&cell).expect("pending home cell");
        *count -= 1;
        if *count == 0 {
            self.by_cell.remove(&cell);
        }
    }

    fn contains(&self, home: &BuildingID) -> bool {
        self.by_home.contains_key(home)
    }

    fn is_empty(&self) -> bool {
        self.by_home.is_empty()
    }

    fn from_saved(ids: BTreeSet<BuildingID>, map: &Map) -> Self {
        let mut changes = Self::default();
        for id in ids {
            let cell = map
                .get(id)
                .filter(|building| building.has_residential_use())
                .map(|building| home_search_cell(building.door_pos.xy()));
            changes.insert(id, cell);
        }
        changes
    }

    // At most 289 cell lookups, with no building visits or iteration over
    // queued homes. Expiry attempts have their own per-update limit.
    fn has_near(&self, pos: Vec2) -> bool {
        if self.by_cell.is_empty() || !pos.is_finite() {
            return false;
        }
        let (x, y) = home_search_cell(pos);
        PLACEMENT_CELLS.iter().any(|&(dx, dy)| {
            x.checked_add(dx)
                .zip(y.checked_add(dy))
                .is_some_and(|cell| self.by_cell.contains_key(&cell))
        })
    }
}

impl Serialize for HomeChanges {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        // Keep the existing ordered ID set on the wire and rebuild the cells
        // from the loaded buildings.
        let mut ids = serializer.serialize_seq(Some(self.by_home.len()))?;
        for id in self.by_home.keys() {
            ids.serialize_element(id)?;
        }
        ids.end()
    }
}

#[derive(Clone, Debug, Default)]
struct VacantHomeIndex {
    homes_by_cell: BTreeMap<HomeCell, BTreeSet<BuildingID>>,
    home_cells: BTreeMap<BuildingID, HomeCell>,
}

impl VacantHomeIndex {
    fn insert(&mut self, home: BuildingID, pos: Vec2) {
        self.insert_in_cell(home, home_search_cell(pos));
    }

    fn insert_in_cell(&mut self, home: BuildingID, cell: HomeCell) {
        self.home_cells.insert(home, cell);
        self.homes_by_cell.entry(cell).or_default().insert(home);
    }

    fn remove(&mut self, home: BuildingID) {
        let Some(cell) = self.home_cells.remove(&home) else {
            return;
        };
        let homes = self
            .homes_by_cell
            .get_mut(&cell)
            .expect("indexed home cell");
        homes.remove(&home);
        if homes.is_empty() {
            self.homes_by_cell.remove(&cell);
        }
    }

    fn nearest(
        &self,
        pos: Vec2,
        k: usize,
        inspect_budget: &mut usize,
        progress: &mut Option<HomeSearchCursor>,
        mut eligible_position: impl FnMut(BuildingID) -> Option<Vec2>,
    ) -> Vec<BuildingID> {
        if k == 0 || !pos.is_finite() || self.homes_by_cell.is_empty() {
            *progress = None;
            return Vec::new();
        }

        let (x, y) = home_search_cell(pos);
        let (x, y) = (i64::from(x), i64::from(y));
        let (start, mut next_home) = progress.take().map_or((0, None), |cursor| {
            (usize::from(cursor.cell), cursor.next_home)
        });
        let mut nearest = BinaryHeap::new();
        'cells: for (cell, &(dx, dy)) in PLACEMENT_CELLS.iter().enumerate().skip(start) {
            let first_home = next_home.take();
            if first_home.is_none() {
                if *inspect_budget == 0 {
                    *progress = Some(HomeSearchCursor {
                        cell: cell as u16,
                        next_home: None,
                    });
                    break;
                }
                *inspect_budget -= 1;
            }
            let coords = (
                i32::try_from(x + i64::from(dx)),
                i32::try_from(y + i64::from(dy)),
            );
            if let (Ok(cx), Ok(cy)) = coords {
                if let Some(homes) = self.homes_by_cell.get(&(cx, cy)) {
                    let start = first_home.map_or(Unbounded, Included);
                    for &home in homes.range((start, Unbounded)) {
                        if *inspect_budget == 0 {
                            *progress = Some(HomeSearchCursor {
                                cell: cell as u16,
                                next_home: Some(home),
                            });
                            break 'cells;
                        }
                        *inspect_budget -= 1;
                        let Some(door) = eligible_position(home) else {
                            continue;
                        };
                        let candidate = (OrderedFloat(door.distance2(pos)), home);
                        if nearest.len() < k {
                            nearest.push(candidate);
                        } else if let Some(mut worst) = nearest.peek_mut() {
                            if candidate < *worst {
                                *worst = candidate;
                            }
                        }
                    }
                }
            }

            // The northeast corner is the last cell in each ring.
            if nearest.len() == k && dx == dy && dx >= 0 {
                let radius = i64::from(dx);
                let outside = (pos.x - (x - radius) as f32 * VACANCY_CELL_SIZE)
                    .min((x + radius + 1) as f32 * VACANCY_CELL_SIZE - pos.x)
                    .min(pos.y - (y - radius) as f32 * VACANCY_CELL_SIZE)
                    .min((y + radius + 1) as f32 * VACANCY_CELL_SIZE - pos.y);
                // A tie can still be resolved by a smaller ID in the next ring.
                if outside > 0.0
                    && nearest
                        .peek()
                        .is_some_and(|(dist, _)| dist.0 < outside * outside)
                {
                    break;
                }
            }
        }
        nearest
            .into_sorted_vec()
            .into_iter()
            .map(|(_, home)| home)
            .collect()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum VacancyTarget {
    Business(BuildingID, GoodsCompanyID),
    Residence(BuildingID),
    Freight(BuildingID, FreightStationPrototypeID),
}

impl VacancyTarget {
    fn order(self) -> (BuildingID, u8) {
        match self {
            Self::Business(id, _) => (id, 0),
            Self::Residence(id) => (id, 1),
            Self::Freight(id, _) => (id, 2),
        }
    }
}

impl BuildingInfos {
    pub(crate) fn utility_owner_revision(&self) -> u64 {
        self.utility_owner_revision
    }

    pub(crate) fn coverage_occupancy_revision(&self) -> u64 {
        self.coverage_occupancy_revision
    }

    /// Buildings whose occupancy changed after `sample`.
    pub(crate) fn occupancy_changes_since(
        &self,
        sample: u64,
    ) -> impl Iterator<Item = BuildingID> + '_ {
        self.occupancy_by_revision
            .range(sample.saturating_add(1)..)
            .map(|(_, &building)| building)
    }

    pub(crate) fn first_owner_change(&self) -> Option<BuildingID> {
        self.owner_changes.first().copied()
    }

    pub(crate) fn take_owner_change(&mut self, building: BuildingID) {
        self.owner_changes.remove(&building);
    }

    pub(crate) fn owner_changes(&self) -> impl Iterator<Item = BuildingID> + '_ {
        self.owner_changes.iter().copied()
    }

    fn owner_changed(&mut self, building: BuildingID) {
        self.utility_owner_revision = self.utility_owner_revision.wrapping_add(1);
        self.owner_changes.insert(building);
    }

    fn occupancy_changed(&mut self, building: BuildingID) {
        self.coverage_occupancy_revision = self.coverage_occupancy_revision.wrapping_add(1);
        let revision = self.coverage_occupancy_revision;
        if let Some(previous) = self.occupancy_latest.insert(building, revision) {
            self.occupancy_by_revision.remove(&previous);
        }
        self.occupancy_by_revision.insert(revision, building);
    }

    pub fn insert(&mut self, building: BuildingID) {
        if self.assignment.get(building).is_none() {
            self.assignment.insert(building, BuildingInfo::default());
            self.mark_vacancy_changed(building);
        }
    }

    /// Register a shared address before the first resident can claim legacy ownership.
    pub(crate) fn mark_business_address(&mut self, building: BuildingID) {
        if self.business_addresses.insert(building)
            && matches!(self.owner(building), Some(SoulID::Human(_)))
        {
            self.clear_owner(building);
        }
    }

    pub fn remove(&mut self, building: BuildingID) -> Option<BuildingInfo> {
        let info = self.assignment.remove(building)?;
        if let Some(revision) = self.occupancy_latest.remove(&building) {
            self.occupancy_by_revision.remove(&revision);
        }
        self.business_addresses.remove(&building);
        self.spatial_homes.remove(building);
        self.home_door_cells.remove(building);
        self.mark_vacancy_changed(building);
        if let Some(owner) = info.owner {
            self.owner_changed(building);
            if self.owners.get(&owner) == Some(&building) {
                self.owners.remove(&owner);
            }
        }
        for resident in &info.residents {
            self.residences.remove(resident);
        }
        Some(info)
    }

    pub(crate) fn remove_soul(&mut self, soul: SoulID) {
        self.remove_soul_affiliations(soul);
        for (_, info) in self.assignment.iter_mut() {
            info.inside.retain(|&occupant| occupant != soul);
        }
    }

    pub(crate) fn remove_soul_occupancy(&mut self, souls: &BTreeSet<SoulID>) {
        for (_, info) in self.assignment.iter_mut() {
            info.inside.retain(|occupant| !souls.contains(occupant));
        }
    }

    pub(crate) fn remove_soul_affiliations(&mut self, soul: SoulID) {
        self.remove_resident(soul);
        if let Some(building) = self.owners.remove(&soul) {
            self.owner_changed(building);
            if let Some(info) = self.get_mut(building) {
                if info.owner == Some(soul) {
                    info.owner = None;
                }
            }
            self.mark_vacancy_changed(building);
        }
    }

    pub fn get(&self, building: BuildingID) -> Option<&BuildingInfo> {
        self.assignment.get(building)
    }

    pub fn get_mut(&mut self, building: BuildingID) -> Option<&mut BuildingInfo> {
        self.assignment.get_mut(building)
    }

    pub fn building_owned_by(&self, soul: SoulID) -> Option<BuildingID> {
        match soul {
            SoulID::Human(_) => self.residence_of(soul),
            _ => self.owners.get(&soul).copied(),
        }
    }

    pub fn residence_of(&self, soul: SoulID) -> Option<BuildingID> {
        self.residences.get(&soul).copied()
    }

    pub(crate) fn add_resident(&mut self, building: BuildingID, soul: SoulID) {
        if self.get(building).is_none() || self.residence_of(soul) == Some(building) {
            return;
        }
        self.occupancy_changed(building);
        self.remove_resident(soul);
        self.residences.insert(soul, building);
        let info = self.get_mut(building).expect("registered residence");
        info.residents.insert(soul);
        if info.owner.is_none() && !self.business_addresses.contains(&building) {
            self.set_owner(building, soul);
        }
        self.mark_vacancy_changed(building);
    }

    pub(crate) fn take_residents(&mut self, building: BuildingID) -> BTreeSet<SoulID> {
        let Some(info) = self.assignment.get_mut(building) else {
            return BTreeSet::new();
        };
        let residents = std::mem::take(&mut info.residents);
        let owner_left = info.owner.is_some_and(|owner| residents.contains(&owner));
        if !residents.is_empty() {
            self.occupancy_changed(building);
        }
        if owner_left {
            self.clear_owner(building);
        }
        for &resident in &residents {
            self.residences.remove(&resident);
        }
        self.mark_vacancy_changed(building);
        residents
    }

    pub(crate) fn remove_resident(&mut self, soul: SoulID) {
        let Some(building) = self.residences.remove(&soul) else {
            return;
        };
        self.occupancy_changed(building);
        let Some(info) = self.get_mut(building) else {
            return;
        };
        info.residents.remove(&soul);
        if info.owner == Some(soul) {
            info.owner = None;
            let successor = info.residents.first().copied();
            self.owners.remove(&soul);
            if let Some(successor) = successor {
                self.set_owner(building, successor);
            }
        }
        self.mark_vacancy_changed(building);
    }

    pub(crate) fn clear_owner(&mut self, building: BuildingID) {
        if let Some(owner) = self.get_mut(building).and_then(|info| info.owner.take()) {
            self.owners.remove(&owner);
            self.owner_changed(building);
            self.mark_vacancy_changed(building);
        }
    }

    pub fn set_owner(&mut self, building: BuildingID, soul: SoulID) {
        if matches!(soul, SoulID::Human(_)) && self.business_addresses.contains(&building) {
            return;
        }
        let Some(info) = self.get_mut(building) else {
            return;
        };
        if let Some(previous) = info.owner.replace(soul) {
            self.owners.remove(&previous);
        }
        self.owners.insert(soul, building);
        self.owner_changed(building);
        self.mark_vacancy_changed(building);
    }

    pub(crate) fn register_home(&mut self, building: BuildingID, door: Vec2) {
        self.home_door_cells.insert(building, home_search_cell(door));
        self.mark_vacancy_changed(building);
    }

    pub(crate) fn mark_vacancy_changed(&mut self, building: BuildingID) {
        self.vacancy_changes.insert(building);
        if self.home_index_progress != HomeIndexProgress::New {
            self.home_changes
                .insert(building, self.home_door_cells.get(building).copied());
        }
    }

    fn refresh_vacancies(&mut self, map: &Map, residences: &Residences) {
        if self.vacancies.is_none() {
            self.vacancy_changes.extend(self.assignment.keys());
        }
        for id in std::mem::take(&mut self.vacancy_changes) {
            if map.get(id).is_some_and(|building| building.is_mixed_use())
                && self.assignment.get(id).is_some()
            {
                self.mark_business_address(id);
            }
            let vacancies = self.vacancies.get_or_insert_with(Vacancies::default);
            vacancies.homes.remove(&id);
            vacancies.unowned.remove(&id);
            let Some((building, info)) = map.get(id).zip(self.assignment.get(id)) else {
                continue;
            };
            if has_home_vacancy(building, info, residences) {
                vacancies.homes.insert(id);
            }
            if matches!(
                building.kind,
                BuildingKind::GoodsCompany(_) | BuildingKind::RailFreightStation(_)
            ) && info.owner.is_none()
            {
                vacancies.unowned.insert(id);
            }
        }
    }

    pub(crate) fn vacant_homes(&mut self, map: &Map, residences: &Residences) -> impl Iterator<Item = BuildingID> + '_ {
        self.refresh_vacancies(map, residences);
        self.vacancies.iter().flat_map(|vacancies| vacancies.homes.iter().copied())
    }

    pub(crate) fn home_search_initialized(&self) -> bool {
        self.home_index_progress == HomeIndexProgress::Ready
    }

    /// Returns whether initial indexing and all queued refreshes are complete.
    /// Indexing and pending changes each cost one inspection per visited home.
    pub(crate) fn prepare_vacant_home_search(
        &mut self,
        map: &mut Map,
        residences: &Residences,
        budget: &mut usize,
    ) -> bool {
        map.disconnected_homes.get_or_insert_default();
        if !self.home_search_initialized() {
            let after = match self.home_index_progress {
                HomeIndexProgress::Building(id) => Excluded(id),
                _ => Unbounded,
            };
            for (&id, _) in residences.by_building.range((after, Unbounded)) {
                if *budget == 0 {
                    return false;
                }
                *budget -= 1;
                self.home_changes.remove(&id);
                map.disconnected_homes.as_mut().unwrap().remove(&id);
                self.refresh_spatial_home(map, residences, id);
                self.home_index_progress = HomeIndexProgress::Building(id);
            }
            self.home_index_progress = HomeIndexProgress::Ready;
        }
        while *budget > 0 {
            let disconnected = map.disconnected_homes.as_mut().unwrap();
            let next_change = |after| {
                self.home_changes
                    .by_home
                    .range((after, Unbounded))
                    .next()
                    .map(|(&id, _)| id)
                    .into_iter()
                    .chain(
                        disconnected
                            .by_home
                            .range((after, Unbounded))
                            .next()
                            .map(|(&id, _)| id),
                    )
                    .min()
            };
            // Resume after the last refresh so repeated low-ID edits cannot
            // keep a pending home at the end of the queue indefinitely.
            let after = self.home_change_cursor.map_or(Unbounded, Excluded);
            let Some(id) = next_change(after).or_else(|| next_change(Unbounded)) else {
                break;
            };
            self.home_changes.remove(&id);
            disconnected.remove(&id);
            *budget -= 1;
            self.refresh_spatial_home(map, residences, id);
            self.home_change_cursor = Some(id);
        }
        let current =
            map.disconnected_homes.as_ref().unwrap().is_empty() && self.home_changes.is_empty();
        if current {
            self.home_change_cursor = None;
        }
        current
    }

    fn refresh_spatial_home(&mut self, map: &Map, residences: &Residences, id: BuildingID) {
        #[cfg(test)]
        {
            self.vacancy_refresh_inspections += 1;
        }
        self.spatial_homes.remove(id);
        self.index_spatial_home(map, residences, id, true);
    }

    /// Save only the pending work. A ready index with empty queues uses the
    /// original checkpoint layout.
    pub(crate) fn save_vacant_home_work(&self, map: &Map, output: &mut SlotBuffer) -> io::Result<()> {
        let empty = HomeChanges::default();
        let disconnected = map.disconnected_homes.as_ref().unwrap_or(&empty);
        let pending = !self.home_changes.is_empty() || !disconnected.is_empty();
        if !self.home_search_initialized() || pending {
            Bincode::encode_writer(
                &(self.home_index_progress, &self.home_changes, disconnected),
                &mut *output,
            )?;
        }
        if pending {
            // A search can run while these entries await refresh. Save their
            // current cells so reload visits the same candidates at the same cost.
            let pending_cells: BTreeMap<_, _> = self
                .home_changes
                .by_home
                .keys()
                .chain(disconnected.by_home.keys())
                .filter_map(|id| self.spatial_homes.home_cells.get(id).map(|cell| (*id, *cell)))
                .collect();
            Bincode::encode_writer(&(self.home_change_cursor, pending_cells), output)?;
        }
        Ok(())
    }

    pub(crate) fn load_vacant_home_work(
        &mut self,
        map: &mut Map,
        mut reader: WireReader<'_>,
    ) -> io::Result<()> {
        if reader.remaining() == 0 {
            self.home_index_progress = HomeIndexProgress::Ready;
            map.disconnected_homes = Some(HomeChanges::default());
        } else {
            let progress = match reader.enum_tag(3)? {
                0 => HomeIndexProgress::New,
                1 => HomeIndexProgress::Building(slot_key(&mut reader)?),
                _ => HomeIndexProgress::Ready,
            };
            let home_changes = reader.set_entries(MIN_SLOT_KEY_BYTES, slot_key)?;
            let disconnected = reader.set_entries(MIN_SLOT_KEY_BYTES, slot_key::<BuildingID>)?;
            if disconnected.iter().any(|&id| {
                map.get(id)
                    .is_none_or(|building| !building.has_residential_use())
            }) {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "invalid disconnected home",
                ));
            }
            let continuation = if reader.remaining() > 0 {
                let cursor = reader.option(slot_key)?;
                let pending_cells = reader.map_entries(MIN_SLOT_KEY_BYTES + 2, |reader| {
                    let id = slot_key::<BuildingID>(reader)?;
                    if !home_changes.contains(&id) && !disconnected.contains(&id) {
                        return Err(io::Error::new(
                            io::ErrorKind::InvalidData,
                            "vacancy cell without a pending change",
                        ));
                    }
                    let cell = (reader.i32()?, reader.i32()?);
                    let expected = map
                        .get(id)
                        .filter(|building| building.has_residential_use())
                        .map(|building| home_search_cell(building.door_pos.xy()));
                    if expected != Some(cell) {
                        return Err(io::Error::new(
                            io::ErrorKind::InvalidData,
                            "invalid pending vacancy cell",
                        ));
                    }
                    Ok((id, cell))
                })?;
                Some((cursor, pending_cells))
            } else {
                None
            };
            reader.finish()?;
            if let Some((cursor, pending_cells)) = continuation {
                self.home_change_cursor = cursor;
                for (id, cell) in pending_cells {
                    self.spatial_homes.insert_in_cell(id, cell);
                }
            }
            self.home_index_progress = progress;
            self.home_changes = HomeChanges::from_saved(home_changes, map);
            self.home_door_cells.extend(
                self.home_changes
                    .by_home
                    .iter()
                    .filter_map(|(&id, &cell)| cell.map(|cell| (id, cell))),
            );
            // An activated city can be saved before its first maintenance pass.
            if progress != HomeIndexProgress::New || !disconnected.is_empty() {
                map.disconnected_homes = Some(HomeChanges::from_saved(disconnected, map));
            }
        }
        Ok(())
    }

    /// Rebuild the visited portion from loaded buildings and occupancy. Pending
    /// work still consumes the same budget on the same ticks after reload.
    pub(crate) fn rebuild_vacant_home_search(&mut self, map: &Map, residences: &Residences) {
        let last = match self.home_index_progress {
            HomeIndexProgress::New => return,
            HomeIndexProgress::Building(id) => Included(id),
            HomeIndexProgress::Ready => Unbounded,
        };
        for (&id, _) in residences.by_building.range((Unbounded, last)) {
            let pending = self.home_changes.contains(&id)
                || map
                    .disconnected_homes
                    .as_ref()
                    .is_some_and(|homes| homes.contains(&id));
            self.index_spatial_home(map, residences, id, !pending);
        }
    }

    fn index_spatial_home(
        &mut self,
        map: &Map,
        residences: &Residences,
        id: BuildingID,
        refresh_vacancy: bool,
    ) {
        let Some(building) = map.get(id).filter(|building| building.has_residential_use()) else {
            self.home_door_cells.remove(id);
            return;
        };
        let pos = building.door_pos.xy();
        self.home_door_cells.insert(id, home_search_cell(pos));
        if refresh_vacancy && self.is_vacant_home(building, residences) {
            self.spatial_homes.insert(id, pos);
        }
    }

    fn vacant_home_position(
        &self,
        map: &Map,
        residences: &Residences,
        id: BuildingID,
    ) -> Option<Vec2> {
        let building = map.get(id)?;
        self.is_vacant_home(building, residences)
            .then(|| building.door_pos.xy())
    }

    fn is_vacant_home(&self, building: &Building, residences: &Residences) -> bool {
        home_is_open(building, residences)
            && self
                .get(building.id)
                .is_some_and(|info| has_home_vacancy(building, info, residences))
    }

    /// Each lookup covers a column of indexed cells. An absence check also
    /// needs a completed initial scan and no nearby pending changes.
    pub(crate) fn has_vacant_home_near(&self, pos: Vec2) -> bool {
        has_home_cell_near(&self.spatial_homes.homes_by_cell, pos)
    }

    pub(crate) fn has_pending_home_near(&self, map: &Map, pos: Vec2) -> bool {
        self.home_changes.has_near(pos)
            || map
                .disconnected_homes
                .as_ref()
                .is_some_and(|homes| homes.has_near(pos))
    }

    /// Rank eligible homes in the inspected part of the bounded ring, with ID
    /// breaking distance ties. Both a cell and each visited home cost one unit.
    pub(crate) fn nearest_vacant_homes(
        &self,
        map: &Map,
        residences: &Residences,
        pos: Vec2,
        k: usize,
        inspect_budget: &mut usize,
        progress: &mut Option<HomeSearchCursor>,
    ) -> Vec<BuildingID> {
        if k == 0 || *inspect_budget == 0 || !pos.is_finite() {
            return Vec::new();
        }
        self.spatial_homes.nearest(pos, k, inspect_budget, progress, |id| {
            self.vacant_home_position(map, residences, id)
        })
    }

    pub(crate) fn vacant_buildings(
        &mut self,
        map: &Map,
        residences: &Residences,
        immigrating: bool,
        now: u64,
    ) -> Vec<VacancyTarget> {
        self.refresh_vacancies(map, residences);
        let Some(vacancies) = &self.vacancies else {
            return Vec::new();
        };
        let mut targets: Vec<_> = vacancies
            .unowned
            .iter()
            .filter_map(|&id| {
                let building = map.get(id)?;
                match building.kind {
                    BuildingKind::GoodsCompany(proto)
                        if building.development().is_none_or(|site| {
                            !building.is_abandoned_growable()
                                && building
                                    .connected_road
                                    .is_some_and(|road| map.get(road).is_some())
                                && site.business.is_some_and(|role| role.can_open(now))
                        }) =>
                    {
                        Some(VacancyTarget::Business(id, proto))
                    }
                    BuildingKind::RailFreightStation(proto) => {
                        Some(VacancyTarget::Freight(id, proto))
                    }
                    _ => None,
                }
            })
            .collect();
        if immigrating {
            targets.extend(vacancies.homes.iter().filter_map(|&id| {
                let building = map.get(id)?;
                (!building.is_orphaned()
                    && !building.is_abandoned_growable()
                    && !residences.is_abandoned(id))
                .then_some(VacancyTarget::Residence(id))
            }));
        }
        targets.sort_unstable_by_key(|target| target.order());
        targets
    }

    pub fn owner(&self, building: BuildingID) -> Option<SoulID> {
        self.assignment.get(building).and_then(|x| x.owner)
    }

    pub(crate) fn next_freight_company(
        &self,
        after: Option<crate::CompanyID>,
    ) -> Option<crate::CompanyID> {
        use std::ops::Bound::{Excluded, Included, Unbounded};

        let first = SoulID::GoodsCompany(slotmapd::KeyData::from_ffi(0).into());
        let start = after.map_or(Included(first), |id| Excluded(SoulID::GoodsCompany(id)));
        match self.owners.range((start, Unbounded)).next()?.0 {
            &SoulID::GoodsCompany(id) => Some(id),
            _ => None,
        }
    }

    pub fn get_in(&mut self, building: BuildingID, e: SoulID) {
        let b = unwrap_ret!(self.get_mut(building));
        if cfg!(debug_assertions) && b.inside.contains(&e) {
            log::warn!(
                "called get_in({:?}, {:?}) but it was already inside",
                building,
                e
            );
        }
        b.inside.push(e);
    }

    pub fn get_out(&mut self, building: BuildingID, e: SoulID) {
        let b = unwrap_ret!(self.get_mut(building));
        let inside = &mut b.inside;
        if let Some(i) = inside.iter().position(|v| *v == e) {
            inside.swap_remove(i);
        } else {
            log::warn!(
                "called get_out({:?}, {:?}) but it was not inside",
                building,
                e
            );
        }
    }
}

fn has_home_vacancy(building: &Building, info: &BuildingInfo, residences: &Residences) -> bool {
    building.has_residential_use()
        && residences
            .by_building
            .get(&building.id)
            .is_some_and(|home| info.residents.len() < home.capacity as usize)
}

fn home_is_open(building: &Building, residences: &Residences) -> bool {
    !building.is_orphaned()
        && !building.is_abandoned_growable()
        && !residences.is_abandoned(building.id)
}

#[cfg(test)]
mod placement_tests {
    use super::*;
    use crate::souls::demography::{demography_update, Demography};
    use crate::souls::demolition::{ruin_site, SiteRemnantCause};
    use crate::tests::TestCtx;
    use crate::{SaveLoadError, Simulation, SnapshotRevision};
    use common::saveload::SlotId;
    use geom::{vec2, vec3};
    use slotmapd::KeyData;

    fn building_id(index: u32) -> BuildingID {
        BuildingID::from(KeyData::from_ffi(1_u64 << 32 | u64::from(index)))
    }

    fn vacancy_slot_city() -> (TestCtx, BuildingID) {
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(440.0, 100.0, 0.0)]);
        let home = ctx.build_house_near(vec2(250.0, 130.0));
        ctx.g.write::<Demography>().start_at(0);
        demography_update(&mut ctx.g);
        (ctx, home)
    }

    fn roundtrip_vacancy_slot(sim: &Simulation, name: &str) -> Result<Simulation, SaveLoadError> {
        let root = std::env::temp_dir().join(format!("egr-{name}-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let slot = SlotId::new(name).unwrap();
        sim.save_to_slot(&root, &slot, SnapshotRevision::new(1))
            .unwrap();
        let loaded = Simulation::load_from_slot(&root, &slot);
        std::fs::remove_dir_all(&root).unwrap();
        loaded
    }

    #[test]
    fn p10_followup2_slot_refuses_missing_disconnected_home() {
        let (ctx, _) = vacancy_slot_city();
        let missing = building_id(10_000);
        assert!(ctx.g.map().get(missing).is_none());
        ctx.g
            .map_mut()
            .disconnected_homes
            .as_mut()
            .unwrap()
            .insert(missing, None);
        let result = roundtrip_vacancy_slot(&ctx.g, "p10-missing-frontage-home");
        assert!(
            matches!(result, Err(SaveLoadError::Corrupt { reason, .. })
                if reason.contains("invalid disconnected home")),
            "slot accepted a missing home in the frontage queue"
        );
    }

    #[test]
    fn p10_followup2_slot_refuses_pending_cell_away_from_home() {
        let (ctx, home) = vacancy_slot_city();
        let cell = home_search_cell(ctx.g.map().get(home).unwrap().door_pos.xy());
        {
            let mut infos = ctx.g.write::<BuildingInfos>();
            assert_eq!(infos.spatial_homes.home_cells.get(&home), Some(&cell));
            infos.spatial_homes.remove(home);
            infos
                .spatial_homes
                .insert_in_cell(home, (cell.0 + PLACEMENT_RING_MAX + 1, cell.1));
        }
        ctx.g
            .map_mut()
            .disconnected_homes
            .as_mut()
            .unwrap()
            .insert(home, Some(cell));
        let result = roundtrip_vacancy_slot(&ctx.g, "p10-misplaced-pending-cell");
        assert!(
            matches!(result, Err(SaveLoadError::Corrupt { reason, .. })
                if reason.contains("invalid pending vacancy cell")),
            "slot accepted a pending cell away from its home's door"
        );
    }

    #[test]
    fn p10_followup3_slot_roundtrips_home_removed_while_frontage_is_pending() {
        for demolish in [false, true] {
            let (mut ctx, home) = vacancy_slot_city();
            let (road, door) = {
                let map = ctx.g.map();
                let building = map.get(home).unwrap();
                (building.connected_road.unwrap(), building.door_pos.xy())
            };
            ctx.g.map_mut().remove_road(road).unwrap();
            ctx.g.write::<BuildingInfos>().mark_vacancy_changed(home);
            {
                let infos = ctx.g.read::<BuildingInfos>();
                assert!(infos.has_pending_home_near(&ctx.g.map(), door));
                assert!(infos.spatial_homes.home_cells.contains_key(&home));
            }
            if demolish {
                assert!(crate::souls::lifecycle::remove_site(&mut ctx.g, home));
            } else {
                ruin_site(&mut ctx.g, home, SiteRemnantCause::Decline).unwrap();
            }
            {
                let infos = ctx.g.read::<BuildingInfos>();
                assert!(!infos.has_pending_home_near(&ctx.g.map(), door));
                assert!(!infos.spatial_homes.home_cells.contains_key(&home));
            }

            let mut resumed = roundtrip_vacancy_slot(&ctx.g, "p10-closed-frontage-home").unwrap();
            assert_eq!(resumed.hashes(), ctx.g.hashes());
            demography_update(&mut ctx.g);
            demography_update(&mut resumed);
            assert_eq!(resumed.hashes(), ctx.g.hashes());
        }
    }

    #[test]
    fn p10_followup3_new_home_indexes_pending_door_before_refresh() {
        let (mut ctx, _) = vacancy_slot_city();
        let home = ctx.build_house_near(vec2(300.0, 130.0));
        let door = ctx.g.map().get(home).unwrap().door_pos.xy();
        let mut resumed = roundtrip_vacancy_slot(&ctx.g, "p10-new-home-pending").unwrap();
        assert_eq!(resumed.hashes(), ctx.g.hashes());

        for sim in [&mut ctx.g, &mut resumed] {
            {
                let infos = sim.read::<BuildingInfos>();
                assert!(infos.has_pending_home_near(&sim.map(), door));
                assert!(!infos.spatial_homes.home_cells.contains_key(&home));
            }
            demography_update(sim);
            let infos = sim.read::<BuildingInfos>();
            assert!(!infos.has_pending_home_near(&sim.map(), door));
            assert!(infos.spatial_homes.home_cells.contains_key(&home));
        }
        assert_eq!(resumed.hashes(), ctx.g.hashes());
    }

    #[test]
    fn placement_ring_bounded() {
        let mut index = VacantHomeIndex::default();
        let boundary = building_id(1);
        let beyond = building_id(2);
        let edge = vec2(VACANCY_CELL_SIZE * PLACEMENT_RING_MAX as f32, 0.0);
        index.insert(boundary, edge);
        index.insert(beyond, vec2(edge.x + VACANCY_CELL_SIZE, 0.0));

        let mut budget = 1_000;
        let found = index.nearest(Vec2::ZERO, 2, &mut budget, &mut None, |_| Some(edge));
        assert_eq!(found, [boundary]);
        assert_eq!(
            1_000 - budget,
            ((2 * PLACEMENT_RING_MAX + 1).pow(2) + 1) as usize
        );
    }

    #[test]
    fn p10_fix_placement_reaches_both_ring_eight_boundaries() {
        for side in [-1.0, 1.0] {
            let mut index = VacantHomeIndex::default();
            let home = building_id(1);
            let edge = vec2(VACANCY_CELL_SIZE * PLACEMENT_RING_MAX as f32 * side, 0.0);
            index.insert(home, edge);
            let mut progress = None;
            let found = (0..2).any(|_| {
                index.nearest(Vec2::ZERO, 1, &mut 256, &mut progress, |_| Some(edge)) == [home]
            });
            assert!(found, "vacancy at {edge:?} was skipped on both passes");
        }
    }

    #[test]
    fn no_vacancy_waiting_queue_costs_at_most_the_inspect_budget() {
        let mut index = VacantHomeIndex::default();
        index.insert(building_id(1), vec2(20_000.0, 0.0));
        let mut budget = 256;
        let mut inspected = 0;
        assert!(index
            .nearest(Vec2::ZERO, 1, &mut budget, &mut None, |_| {
                inspected += 1;
                None
            })
            .is_empty());
        assert_eq!(budget, 0);
        assert_eq!(inspected, 0);
    }

    #[test]
    fn dense_vacancy_cell_respects_the_inspect_budget() {
        let mut index = VacantHomeIndex::default();
        for id in (1..=1_000).rev() {
            index.insert(building_id(id), Vec2::ZERO);
        }
        let mut budget = 256;
        let mut inspected = 0;
        let mut progress = None;
        let nearest = index.nearest(Vec2::ZERO, 2, &mut budget, &mut progress, |_| {
            inspected += 1;
            Some(Vec2::ZERO)
        });
        assert_eq!(nearest, [building_id(1), building_id(2)]);
        assert_eq!(budget, 0);
        assert_eq!(inspected, 255);
        assert_eq!(progress.unwrap().next_home, Some(building_id(256)));
        index.remove(building_id(256));
        let nearest = index.nearest(Vec2::ZERO, 2, &mut 256, &mut progress, |_| Some(Vec2::ZERO));
        assert_eq!(nearest, [building_id(257), building_id(258)]);
    }

    #[test]
    fn ranks_across_cell_boundaries_and_removes_empty_cells() {
        let mut index = VacantHomeIndex::default();
        let homes = BTreeMap::from([
            (building_id(1), vec2(120.0, 30.0)),
            (building_id(2), vec2(128.0, 30.0)),
        ]);
        for (&home, &pos) in &homes {
            index.insert(home, pos);
        }
        let mut budget = 256;
        let nearest = index.nearest(vec2(127.0, 30.0), 2, &mut budget, &mut None, |id| {
            homes.get(&id).copied()
        });
        assert_eq!(nearest, [building_id(2), building_id(1)]);

        index.remove(building_id(2));
        assert!(!index.homes_by_cell.contains_key(&(1, 0)));
    }
}
