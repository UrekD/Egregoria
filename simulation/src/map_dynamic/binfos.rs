use crate::map::{BuildingID, BuildingKind, Map};
use crate::souls::residence::Residences;
use crate::SoulID;
use geom::Vec2;
use ordered_float::OrderedFloat;
use prototypes::{FreightStationPrototypeID, GoodsCompanyID};
use serde::{Deserialize, Serialize};
use slotmapd::SecondaryMap;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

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
}

#[derive(Clone, Debug, Default)]
struct Vacancies {
    homes: BTreeSet<BuildingID>,
    unowned: BTreeSet<BuildingID>,
    spatial_homes: Option<VacantHomeIndex>,
}

const VACANCY_CELL_SIZE: f32 = 128.0;
const PLACEMENT_RING_MAX: i64 = 8;
type HomeCell = (i32, i32);

#[derive(Clone, Debug, Default)]
struct VacantHomeIndex {
    homes_by_cell: BTreeMap<HomeCell, BTreeSet<BuildingID>>,
    home_cells: BTreeMap<BuildingID, HomeCell>,
}

impl VacantHomeIndex {
    fn cell(pos: Vec2) -> HomeCell {
        (
            (pos.x / VACANCY_CELL_SIZE).floor() as i32,
            (pos.y / VACANCY_CELL_SIZE).floor() as i32,
        )
    }

    fn insert(&mut self, home: BuildingID, pos: Vec2) {
        let cell = Self::cell(pos);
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
        mut eligible_position: impl FnMut(BuildingID) -> Option<Vec2>,
    ) -> Vec<BuildingID> {
        if k == 0 || !pos.is_finite() || self.homes_by_cell.is_empty() {
            return Vec::new();
        }

        let (x, y) = Self::cell(pos);
        let (x, y) = (i64::from(x), i64::from(y));
        let mut nearest = BinaryHeap::new();
        'rings: for radius in 0..=PLACEMENT_RING_MAX {
            for dx in -radius..=radius {
                let step = if dx.abs() == radius {
                    1
                } else {
                    (2 * radius) as usize
                };
                for dy in (-radius..=radius).step_by(step) {
                    if *inspect_budget == 0 {
                        break 'rings;
                    }
                    *inspect_budget -= 1;
                    let (Ok(cx), Ok(cy)) = ((x + dx).try_into(), (y + dy).try_into()) else {
                        continue;
                    };
                    let Some(homes) = self.homes_by_cell.get(&(cx, cy)) else {
                        continue;
                    };
                    for &home in homes {
                        if *inspect_budget == 0 {
                            break 'rings;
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

            if nearest.len() == k {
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
        self.business_addresses.remove(&building);
        self.mark_vacancy_changed(building);
        if let Some(owner) = info.owner {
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
        if info.owner.is_some_and(|owner| residents.contains(&owner)) {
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
        self.mark_vacancy_changed(building);
    }

    pub(crate) fn mark_vacancy_changed(&mut self, building: BuildingID) {
        self.vacancy_changes.insert(building);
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
            if vacancies.homes.remove(&id) {
                if let Some(spatial) = &mut vacancies.spatial_homes {
                    spatial.remove(id);
                }
            }
            vacancies.unowned.remove(&id);
            let Some((building, info)) = map.get(id).zip(self.assignment.get(id)) else {
                continue;
            };
            if building.has_residential_use()
                && residences
                    .by_building
                    .get(&id)
                    .is_some_and(|home| info.residents.len() < home.capacity as usize)
            {
                vacancies.homes.insert(id);
                if let Some(spatial) = &mut vacancies.spatial_homes {
                    spatial.insert(id, building.door_pos.xy());
                }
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

    /// Restore the derived vacancy index before the first active placement tick.
    pub(crate) fn prepare_vacant_home_search(&mut self, map: &Map, residences: &Residences) {
        self.refresh_vacancies(map, residences);
        if let Some(vacancies) = &mut self.vacancies {
            if vacancies.spatial_homes.is_none() {
                let mut spatial = VacantHomeIndex::default();
                for &id in &vacancies.homes {
                    if let Some(building) = map.get(id) {
                        spatial.insert(id, building.door_pos.xy());
                    }
                }
                vacancies.spatial_homes = Some(spatial);
            }
        }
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
    ) -> Vec<BuildingID> {
        if k == 0 || *inspect_budget == 0 || !pos.is_finite() {
            return Vec::new();
        }
        let Some(index) = self
            .vacancies
            .as_ref()
            .and_then(|vacancies| vacancies.spatial_homes.as_ref())
        else {
            return Vec::new();
        };
        index.nearest(pos, k, inspect_budget, |id| {
            let building = map.get(id)?;
            let residence = residences.by_building.get(&id)?;
            let info = self.get(id)?;
            (!building.is_orphaned()
                && !building.is_abandoned_growable()
                && !residences.is_abandoned(id)
                && info.residents.len() < residence.capacity as usize)
                .then(|| building.door_pos.xy())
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

#[cfg(test)]
mod placement_tests {
    use super::*;
    use geom::vec2;
    use slotmapd::KeyData;

    fn building_id(index: u32) -> BuildingID {
        BuildingID::from(KeyData::from_ffi(1_u64 << 32 | u64::from(index)))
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
        let found = index.nearest(Vec2::ZERO, 2, &mut budget, |_| Some(edge));
        assert_eq!(found, [boundary]);
        assert_eq!(
            1_000 - budget,
            ((2 * PLACEMENT_RING_MAX + 1).pow(2) + 1) as usize
        );
    }

    #[test]
    fn no_vacancy_waiting_queue_costs_at_most_the_inspect_budget() {
        let mut index = VacantHomeIndex::default();
        index.insert(building_id(1), vec2(20_000.0, 0.0));
        let mut budget = 256;
        let mut inspected = 0;
        assert!(index
            .nearest(Vec2::ZERO, 1, &mut budget, |_| {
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
        let nearest = index.nearest(Vec2::ZERO, 2, &mut budget, |_| {
            inspected += 1;
            Some(Vec2::ZERO)
        });
        assert_eq!(nearest, [building_id(1), building_id(2)]);
        assert_eq!(budget, 0);
        assert_eq!(inspected, 255);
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
        let nearest = index.nearest(vec2(127.0, 30.0), 2, &mut budget, |id| {
            homes.get(&id).copied()
        });
        assert_eq!(nearest, [building_id(2), building_id(1)]);

        index.remove(building_id(2));
        assert!(!index.homes_by_cell.contains_key(&(1, 0)));
    }
}
