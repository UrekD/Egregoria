use crate::map::{BuildingID, BuildingKind, Map};
use crate::souls::residence::Residences;
use crate::SoulID;
use common::FastMap;
use geom::Vec2;
use ordered_float::OrderedFloat;
use prototypes::{FreightStationPrototypeID, GoodsCompanyID};
use serde::{Deserialize, Serialize};
use slotmapd::SecondaryMap;
use std::collections::hash_map::Entry;
use std::collections::{BTreeMap, BTreeSet};
use std::ops::Deref;

#[cfg(test)]
thread_local! {
    pub(crate) static EXIT_OCCUPANT_PROBES: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

#[derive(Clone, Default, Serialize, Deserialize, Debug)]
pub struct BuildingInfo {
    pub owner: Option<SoulID>,
    pub inside: BuildingOccupants,
    pub residents: BTreeSet<SoulID>,
}

/// Keep the occupant order used by enumeration and snapshots alongside a
/// position index for attendance checks and exits.
#[derive(Clone, Debug, Default, Serialize)]
#[serde(transparent)]
pub struct BuildingOccupants {
    ordered: Vec<SoulID>,
    #[serde(skip)]
    slots: FastMap<SoulID, OccupantSlots>,
}

#[derive(Clone, Debug)]
enum OccupantSlots {
    One(usize),
    Many(Box<DuplicateSlots>),
}

/// Sparse radix tree of occupied positions for a soul that appears more than
/// once. The position's word width bounds the depth, and each node holds
/// at most one word's worth of children.
#[derive(Clone, Debug, Default)]
struct DuplicateSlots {
    len: usize,
    root: SlotNode,
}

impl DuplicateSlots {
    fn insert(&mut self, slot: usize) {
        self.len += 1;
        self.root.insert(slot, SlotNode::ROOT_SHIFT);
    }

    fn remove(&mut self, slot: usize) {
        self.len -= 1;
        self.root.remove(slot, SlotNode::ROOT_SHIFT);
    }

    fn first(&self) -> usize {
        self.root.first(SlotNode::ROOT_SHIFT)
    }
}

#[derive(Clone, Debug, Default)]
struct SlotNode {
    mask: usize,
    /// Internal nodes store the marked children in slot order.
    /// At the last level, the mask marks the slots directly.
    children: Vec<Self>,
}

impl SlotNode {
    const RADIX_BITS: u32 = usize::BITS.trailing_zeros();
    const ROOT_SHIFT: u32 = ((usize::BITS - 1) / Self::RADIX_BITS) * Self::RADIX_BITS;

    fn bit(slot: usize, shift: u32) -> usize {
        1 << ((slot >> shift) % usize::BITS as usize)
    }

    fn insert(&mut self, slot: usize, shift: u32) {
        let bit = Self::bit(slot, shift);
        if shift != 0 {
            let child = (self.mask & (bit - 1)).count_ones() as usize;
            if self.mask & bit == 0 {
                self.children.insert(child, Self::default());
            }
            self.children[child].insert(slot, shift - Self::RADIX_BITS);
        }
        self.mask |= bit;
    }

    fn remove(&mut self, slot: usize, shift: u32) {
        let bit = Self::bit(slot, shift);
        if shift != 0 {
            let child = (self.mask & (bit - 1)).count_ones() as usize;
            self.children[child].remove(slot, shift - Self::RADIX_BITS);
            if self.children[child].mask != 0 {
                return;
            }
            self.children.remove(child);
        }
        self.mask &= !bit;
    }

    fn first(&self, shift: u32) -> usize {
        let high = (self.mask.trailing_zeros() as usize) << shift;
        if shift == 0 {
            high
        } else {
            high | self.children[0].first(shift - Self::RADIX_BITS)
        }
    }
}

impl BuildingOccupants {
    pub fn contains(&self, soul: &SoulID) -> bool {
        self.slots.contains_key(soul)
    }

    fn push(&mut self, soul: SoulID) {
        Self::index_slot(&mut self.slots, soul, self.ordered.len());
        self.ordered.push(soul);
    }

    fn index_slot(slots: &mut FastMap<SoulID, OccupantSlots>, soul: SoulID, slot: usize) {
        match slots.entry(soul) {
            Entry::Vacant(entry) => {
                entry.insert(OccupantSlots::One(slot));
            }
            Entry::Occupied(mut entry) => match entry.get_mut() {
                OccupantSlots::One(first) => {
                    let mut duplicates = Box::<DuplicateSlots>::default();
                    duplicates.insert(*first);
                    duplicates.insert(slot);
                    entry.insert(OccupantSlots::Many(duplicates));
                }
                OccupantSlots::Many(duplicates) => duplicates.insert(slot),
            },
        }
    }

    /// Remove the first matching slot and replace it with the tail, matching
    /// the order produced by the original occupancy list.
    fn swap_remove(&mut self, soul: SoulID) -> bool {
        #[cfg(test)]
        EXIT_OCCUPANT_PROBES.set(EXIT_OCCUPANT_PROBES.get() + 1);
        let Entry::Occupied(mut entry) = self.slots.entry(soul) else {
            return false;
        };
        let slot = match entry.get_mut() {
            OccupantSlots::One(slot) => {
                let slot = *slot;
                entry.remove();
                slot
            }
            OccupantSlots::Many(duplicates) => {
                let slot = duplicates.first();
                duplicates.remove(slot);
                if duplicates.len == 1 {
                    let remaining = duplicates.first();
                    entry.insert(OccupantSlots::One(remaining));
                }
                slot
            }
        };

        let tail = self.ordered.len() - 1;
        self.ordered.swap_remove(slot);
        if let Some(moved) = self.ordered.get(slot) {
            #[cfg(test)]
            EXIT_OCCUPANT_PROBES.set(EXIT_OCCUPANT_PROBES.get() + 1);
            match self.slots.get_mut(moved).unwrap() {
                OccupantSlots::One(index) => *index = slot,
                OccupantSlots::Many(duplicates) => {
                    duplicates.remove(tail);
                    duplicates.insert(slot);
                }
            }
        }
        true
    }

    fn rebuild_slots(&mut self) {
        self.slots.clear();
        for (slot, &soul) in self.ordered.iter().enumerate() {
            Self::index_slot(&mut self.slots, soul, slot);
        }
    }

    pub(crate) fn retain(&mut self, keep: impl FnMut(&SoulID) -> bool) {
        let original_len = self.ordered.len();
        self.ordered.retain(keep);
        if self.ordered.len() != original_len {
            self.rebuild_slots();
        }
    }

    pub(crate) fn clear(&mut self) {
        self.ordered.clear();
        self.slots.clear();
    }
}

impl Deref for BuildingOccupants {
    type Target = [SoulID];

    fn deref(&self) -> &Self::Target {
        &self.ordered
    }
}

impl IntoIterator for BuildingOccupants {
    type Item = SoulID;
    type IntoIter = std::vec::IntoIter<SoulID>;

    fn into_iter(self) -> Self::IntoIter {
        self.ordered.into_iter()
    }
}

impl<'a> IntoIterator for &'a BuildingOccupants {
    type Item = &'a SoulID;
    type IntoIter = std::slice::Iter<'a, SoulID>;

    fn into_iter(self) -> Self::IntoIter {
        self.ordered.iter()
    }
}

impl<'de> Deserialize<'de> for BuildingOccupants {
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        let mut occupants = Self {
            ordered: Vec::deserialize(d)?,
            slots: FastMap::default(),
        };
        occupants.rebuild_slots();
        Ok(occupants)
    }
}

#[derive(Clone, Default, Serialize, Deserialize, Debug)]
pub struct BuildingInfos {
    assignment: SecondaryMap<BuildingID, BuildingInfo>,
    owners: BTreeMap<SoulID, BuildingID>,
    residences: BTreeMap<SoulID, BuildingID>,
    business_addresses: BTreeSet<BuildingID>,
    #[serde(skip)]
    pub(crate) service_site_observer: crate::service_demand::SiteObserver,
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
}

#[derive(Clone, Debug, Default)]
struct Vacancies {
    homes: BTreeSet<BuildingID>,
    unowned: BTreeSet<BuildingID>,
    /// The vacant homes by the cell of their door, so a query can start at a position.
    cells: BTreeMap<(i32, i32), BTreeMap<BuildingID, Vec2>>,
    cell_of: BTreeMap<BuildingID, (i32, i32)>,
}

/// Side of a vacancy cell, in metres.
const VACANCY_CELL: f32 = 128.0;
/// Rings of cells a nearby-vacancy query visits at most (about 3 km).
const VACANCY_RINGS: i32 = 24;

fn vacancy_cell(position: Vec2) -> (i32, i32) {
    (
        (position.x / VACANCY_CELL).floor() as i32,
        (position.y / VACANCY_CELL).floor() as i32,
    )
}

impl Vacancies {
    fn insert_home(&mut self, id: BuildingID, door: Vec2) {
        self.homes.insert(id);
        let cell = vacancy_cell(door);
        self.cells.entry(cell).or_default().insert(id, door);
        self.cell_of.insert(id, cell);
    }

    fn remove_home(&mut self, id: BuildingID) {
        self.homes.remove(&id);
        if let Some(cell) = self.cell_of.remove(&id) {
            if let Some(homes) = self.cells.get_mut(&cell) {
                homes.remove(&id);
                if homes.is_empty() {
                    self.cells.remove(&cell);
                }
            }
        }
    }
}

/// The vacant homes a query found nearest to a position.
pub(crate) struct NearbyVacancies {
    /// Nearest first, ties by building id.
    pub homes: Vec<BuildingID>,
    /// Vacant homes looked at, eligible or not.
    pub examined: usize,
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
        self.service_site_observer
            .resident_changed(building, soul, false);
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
            self.service_site_observer
                .resident_changed(building, resident, true);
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
        self.service_site_observer
            .resident_changed(building, soul, true);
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
            vacancies.remove_home(id);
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
                vacancies.insert_home(id, building.door_pos.xy());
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

    /// Scans at most `window` homes in nearby cells, including rejected candidates.
    /// Cells are ordered by their minimum distance to the source door. The best
    /// homes among the scanned candidates are returned in distance and ID order.
    pub(crate) fn vacant_homes_near(
        &mut self,
        map: &Map,
        residences: &Residences,
        door: Vec2,
        window: usize,
        mut eligible: impl FnMut(BuildingID) -> bool,
    ) -> NearbyVacancies {
        use std::cmp::Reverse;
        use std::collections::BinaryHeap;

        self.refresh_vacancies(map, residences);
        let mut found = Vec::new();
        let mut examined = 0;
        let Some(vacancies) = self.vacancies.as_ref().filter(|v| !v.homes.is_empty()) else {
            return NearbyVacancies {
                homes: Vec::new(),
                examined,
            };
        };
        let (cx, cy) = vacancy_cell(door);
        let lower_bound = |(x, y): (i32, i32)| {
            let lower = Vec2::new(x as f32 * VACANCY_CELL, y as f32 * VACANCY_CELL);
            let upper = lower + Vec2::new(VACANCY_CELL, VACANCY_CELL);
            let nearest = Vec2::new(
                door.x.clamp(lower.x, upper.x),
                door.y.clamp(lower.y, upper.y),
            );
            OrderedFloat(nearest.distance2(door))
        };
        let mut open = BinaryHeap::from([Reverse((lower_bound((cx, cy)), (cx, cy)))]);
        let mut seen = BTreeSet::from([(cx, cy)]);
        while examined < window {
            let Some(Reverse((_, cell @ (x, y)))) = open.pop() else {
                break;
            };
            for (&id, &position) in vacancies
                .cells
                .get(&cell)
                .into_iter()
                .flatten()
                .take(window - examined)
            {
                examined += 1;
                if eligible(id) {
                    found.push((OrderedFloat(position.distance2(door)), id));
                }
            }
            for next @ (nx, ny) in [(x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)] {
                if nx.abs_diff(cx).max(ny.abs_diff(cy)) <= VACANCY_RINGS as u32 && seen.insert(next)
                {
                    open.push(Reverse((lower_bound(next), next)));
                }
            }
        }
        found.sort_unstable();
        NearbyVacancies {
            homes: found.into_iter().map(|(_, id)| id).collect(),
            examined,
        }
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
        if !b.inside.swap_remove(e) {
            log::warn!(
                "called get_out({:?}, {:?}) but it was not inside",
                building,
                e
            );
        }
    }
}

#[cfg(test)]
#[test]
fn p9b_2b_followup_occupancy_preserves_legacy_exit_order() {
    use common::saveload::{Bincode, Encoder};
    use slotmapd::KeyData;

    let soul = |id| SoulID::Human(KeyData::from_ffi((1_u64 << 32) | id).into());
    let site = BuildingID::from(KeyData::from_ffi((1_u64 << 32) | 1));
    let (first, second, absent) = (soul(1), soul(2), soul(3));
    let mut expected: Vec<_> = (10..140).map(soul).collect();
    expected[0] = first;
    expected[3] = second;
    expected[64] = first;
    expected[128] = first;
    expected[129] = second;
    let removed = expected[4];

    let mut live = BuildingInfos::default();
    live.insert(site);
    for &person in &expected {
        live.get_in(site, person);
    }
    let mut loaded = BuildingInfos::default();
    loaded.insert(site);
    loaded.get_mut(site).unwrap().inside =
        Bincode::decode(&Bincode::encode(&expected).unwrap()).unwrap();

    for (step, leaving) in [first, first, second, absent, first, second, second]
        .into_iter()
        .enumerate()
    {
        if step == 3 {
            expected.retain(|&person| person != removed);
            expected.push(second);
            for infos in [&mut live, &mut loaded] {
                infos.remove_soul_occupancy(&BTreeSet::from([removed]));
                infos.get_in(site, second);
            }
        }
        if let Some(slot) = expected.iter().position(|&person| person == leaving) {
            expected.swap_remove(slot);
        }
        let legacy_bytes = Bincode::encode(&expected).unwrap();
        for infos in [&mut live, &mut loaded] {
            infos.get_out(site, leaving);
            let inside = &infos.get(site).unwrap().inside;
            assert_eq!(inside.contains(&leaving), expected.contains(&leaving));
            assert_eq!(inside.as_ref(), expected.as_slice());
            assert_eq!(Bincode::encode(inside).unwrap(), legacy_bytes);
        }
    }
}
