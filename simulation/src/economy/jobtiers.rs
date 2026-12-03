use std::collections::{BTreeMap, BTreeSet};

use common::saveload::{WireDecode, WireError, WireReader};
use geom::Vec2;
use prototypes::{try_prototype, GrowableCompanyID};
use serde::{Deserialize, Serialize};

use crate::economy::{HiringPriority, Market};
use crate::map::{Building, Map, ZoneKind};
use crate::souls::demography::{slot_key, Demography, EduLevel, MIN_SLOT_KEY_BYTES};
use crate::world::CompanyEnt;
use crate::{CompanyID, HumanID, Simulation, World};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum JobTier {
    Basic = 0,
    Skilled = 1,
    Professional = 2,
}

impl JobTier {
    pub(super) const ASCENDING: [Self; 3] = [Self::Basic, Self::Skilled, Self::Professional];
    pub(super) const DESCENDING: [Self; 3] = [Self::Professional, Self::Skilled, Self::Basic];
}

pub const MIN_EDU: [EduLevel; 3] = [EduLevel::None, EduLevel::Secondary, EduLevel::Tertiary];

pub const fn natural_tier(edu: EduLevel) -> JobTier {
    match edu {
        EduLevel::None | EduLevel::Primary => JobTier::Basic,
        EduLevel::Secondary => JobTier::Skilled,
        EduLevel::Tertiary => JobTier::Professional,
    }
}

pub fn professional_enabled() -> bool {
    false
}

pub fn tier_split(kind: ZoneKind, _level: u8, professional: bool) -> [u8; 3] {
    match kind {
        ZoneKind::Industrial => [10, 6, 0],
        ZoneKind::Commercial => [11, 5, 0],
        ZoneKind::Office if professional => [0, 7, 9],
        ZoneKind::Office => [0, 16, 0],
        _ => [16, 0, 0],
    }
}

/// Allocates sixteenths by largest remainder, breaking ties in tier order.
pub fn tier_slots(max_workers: u32, split: [u8; 3]) -> [u32; 3] {
    assert_eq!(split.into_iter().map(u32::from).sum::<u32>(), 16);
    let products = split.map(|share| u64::from(max_workers) * u64::from(share));
    let mut slots = products.map(|product| (product / 16) as u32);
    let mut tiers = [0, 1, 2];
    tiers.sort_by_key(|&tier| std::cmp::Reverse(products[tier] % 16));
    let unallocated = max_workers - slots.iter().sum::<u32>();
    for tier in tiers.into_iter().take(unallocated as usize) {
        slots[tier] += 1;
    }
    slots
}

pub fn wage_index(tier: JobTier) -> u32 {
    [700, 1100, 1900][tier as usize]
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct JobAssign {
    pub company: CompanyID,
    pub tier: JobTier,
}

#[derive(Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct JobTiers {
    pub assign: BTreeMap<HumanID, JobAssign>,
    pub match_cursor: Option<CompanyID>,
    #[serde(skip)]
    pub occupied: BTreeMap<CompanyID, [u32; 3]>,
    #[serde(skip)]
    pub slots: BTreeMap<CompanyID, [u32; 3]>,
    #[serde(skip)]
    pub matched: BTreeMap<HumanID, JobAssign>,
    #[serde(skip)]
    pub(crate) reserved: BTreeMap<CompanyID, [u32; 3]>,
    #[serde(skip)]
    pub(crate) indexed: bool,
    #[serde(skip)]
    pub(crate) priority_openings: [BTreeSet<CompanyID>; 5],
    #[serde(skip)]
    pub(crate) openings_by_tier: [BTreeSet<CompanyID>; 3],
}

/// Derived matching work from the most recent market pass.
#[derive(Default)]
pub struct JobMatchWork {
    pub inspections: usize,
    pub scan_budget: usize,
    pub hires: usize,
    pub hire_budget: usize,
}

pub fn on_hired(tiers: &mut JobTiers, company: CompanyID, human: HumanID) {
    let assignment = tiers
        .matched
        .remove(&human)
        .expect("hire must have a reserved tier");
    assert_eq!(assignment.company, company);
    decrement(&mut tiers.reserved, assignment);
    assert!(tiers.assign.insert(human, assignment).is_none());
    tiers.occupied.entry(company).or_default()[assignment.tier as usize] += 1;
}

pub fn transfer_reserve(tiers: &mut JobTiers, human: HumanID, to: CompanyID, tier: JobTier) {
    on_released(tiers, human);
    tiers.reserve(human, to, tier);
}

/// Removes the assignment. The caller removes the roster entry and then synchronizes the opening.
pub fn on_released(tiers: &mut JobTiers, human: HumanID) {
    if let Some(assignment) = tiers.assign.remove(&human) {
        decrement(&mut tiers.occupied, assignment);
    }
}

fn decrement(counts: &mut BTreeMap<CompanyID, [u32; 3]>, assignment: JobAssign) {
    let count = counts.get_mut(&assignment.company).expect("counted job");
    count[assignment.tier as usize] -= 1;
    if *count == [0; 3] {
        counts.remove(&assignment.company);
    }
}

/// Call after changing the planned slots or removing a worker from the roster.
pub fn on_slots_changed(sim: &Simulation, company: CompanyID, max_workers: u32) -> bool {
    let mut tiers = sim.write::<JobTiers>();
    if !tiers.indexed {
        return false;
    }
    let map = sim.map();
    let Some((entity, building)) = sim.world().companies.get(company).and_then(|entity| {
        map.get(entity.comp.building)
            .map(|building| (entity, building))
    }) else {
        return false;
    };
    debug_assert_eq!(max_workers, entity.comp.max_workers);
    tiers.set_company(company, entity, building);
    let offered = tiers.offered(company, entity).into_iter().sum();
    sync_openings(
        &mut sim.write::<Market>(),
        company,
        building.door_pos.xy(),
        offered,
    );
    true
}

/// Drop the derived company entry when the lifecycle removes its market account.
pub fn on_company_removed(tiers: &mut JobTiers, company: CompanyID) {
    tiers.slots.remove(&company);
    tiers.openings_by_tier.iter_mut().for_each(|companies| {
        companies.remove(&company);
    });
    tiers.priority_openings.iter_mut().for_each(|companies| {
        companies.remove(&company);
    });
}

pub fn sync_openings(market: &mut Market, company: CompanyID, door: Vec2, offered: u32) {
    market.sync_job_openings(company, door, offered);
}

fn slots_for(entity: &CompanyEnt, building: &Building) -> [u32; 3] {
    let split = if HiringPriority::for_company(entity.comp.proto) != HiringPriority::Standard {
        [16, 0, 0]
    } else if let Some(site) = building.development() {
        tier_split(site.zone.kind, site.level, professional_enabled())
    } else if let Some(proto) =
        try_prototype(GrowableCompanyID::from(entity.comp.proto)).filter(|proto| proto.growable)
    {
        tier_split(proto.zone_kind, proto.level, professional_enabled())
    } else {
        [16, 0, 0]
    };
    tier_slots(entity.comp.max_workers, split)
}

/// Eager legacy migration. Pending hires are already on a roster and follow the same rule.
pub fn migrate_filled_jobs(sim: &Simulation) {
    let mut tiers = sim.write::<JobTiers>();
    let demo = sim.read::<Demography>();
    let map = sim.map();
    *tiers = JobTiers::default();
    let companies: BTreeMap<_, _> = sim.world().companies.iter().collect();
    for (company, entity) in companies {
        let slots = map
            .get(entity.comp.building)
            .map_or([0; 3], |b| slots_for(entity, b));
        for &human in &entity.workers.0 {
            let natural = demo
                .lives
                .get(&human)
                .map_or(JobTier::Basic, |life| natural_tier(life.edu));
            let counts = tiers.occupied.entry(company).or_default();
            let tier = JobTier::DESCENDING
                .into_iter()
                .find(|&tier| tier <= natural && counts[tier as usize] < slots[tier as usize])
                .unwrap_or(JobTier::Basic);
            counts[tier as usize] += 1;
            tiers.assign.insert(human, JobAssign { company, tier });
        }
    }
    drop((tiers, demo, map));
    rebuild_after_load(sim);
    let mut market = sim.write::<Market>();
    let tiers = sim.read::<JobTiers>();
    let map = sim.map();
    let infos = sim.read::<crate::map_dynamic::BuildingInfos>();
    for (company, entity) in &sim.world().companies {
        if let Some(building) = map.get(entity.comp.building).filter(|building| {
            !building.is_orphaned()
                && crate::map_dynamic::active_business(building, &infos, sim.world())
                    .is_some_and(|business| business.company == company)
        }) {
            let offered = tiers.offered(company, entity).into_iter().sum();
            sync_openings(&mut market, company, building.door_pos.xy(), offered);
        }
    }
}

/// Call after validating an active checkpoint and before any system or edit uses its job indexes.
pub fn rebuild_after_load(sim: &Simulation) {
    let mut market = sim.write::<Market>();
    let mut tiers = sim.write::<JobTiers>();
    tiers.rebuild(sim.world(), &sim.map());
    market.rebuild_job_applicants(&sim.read::<Demography>());
}

pub(crate) const MIN_ASSIGN_ENTRY_BYTES: usize = MIN_SLOT_KEY_BYTES * 2 + 1;

impl WireDecode for JobTiers {
    fn decode(r: &mut WireReader<'_>) -> Result<Self, WireError> {
        Ok(Self {
            assign: r.map_entries(MIN_ASSIGN_ENTRY_BYTES, |r| {
                let human = slot_key(r)?;
                let company = slot_key(r)?;
                let tier = [JobTier::Basic, JobTier::Skilled, JobTier::Professional]
                    [r.enum_tag(3)? as usize];
                Ok((human, JobAssign { company, tier }))
            })?,
            match_cursor: r.option(slot_key)?,
            ..Self::default()
        })
    }
}

impl JobTiers {
    pub(super) fn rebuild(&mut self, world: &World, map: &Map) {
        self.occupied.clear();
        self.slots.clear();
        self.priority_openings.iter_mut().for_each(BTreeSet::clear);
        self.openings_by_tier.iter_mut().for_each(BTreeSet::clear);
        for &assignment in self.assign.values() {
            self.occupied.entry(assignment.company).or_default()[assignment.tier as usize] += 1;
        }
        for (company, entity) in &world.companies {
            if let Some(building) = map.get(entity.comp.building) {
                self.set_company(company, entity, building);
            }
        }
        self.indexed = true;
    }

    pub(super) fn set_company(
        &mut self,
        company: CompanyID,
        entity: &CompanyEnt,
        building: &Building,
    ) {
        self.slots.insert(company, slots_for(entity, building));
        self.index_openings(company, entity);
        let priority = HiringPriority::for_company(entity.comp.proto) as usize;
        if let Some(companies) = self.priority_openings.get_mut(priority) {
            companies.insert(company);
        }
    }

    pub(super) fn index_openings(&mut self, company: CompanyID, entity: &CompanyEnt) {
        let offered = self.offered(company, entity);
        for (index, open) in self.openings_by_tier.iter_mut().zip(offered) {
            if open > 0 {
                index.insert(company);
            } else {
                index.remove(&company);
            }
        }
    }

    pub(super) fn reserve(&mut self, human: HumanID, company: CompanyID, tier: JobTier) {
        assert!(!self.assign.contains_key(&human));
        assert!(self
            .matched
            .insert(human, JobAssign { company, tier })
            .is_none());
        self.reserved.entry(company).or_default()[tier as usize] += 1;
    }

    pub(super) fn offered(&self, company: CompanyID, entity: &CompanyEnt) -> [u32; 3] {
        let reserved = self.reserved.get(&company).copied().unwrap_or_default();
        let occupied = self.occupied.get(&company).copied().unwrap_or_default();
        let slots = self.slots.get(&company).copied().unwrap_or_default();
        let mut headroom = entity
            .comp
            .max_workers
            .saturating_sub(entity.workers.0.len() as u32)
            .saturating_sub(reserved.into_iter().sum());
        let mut offered = [0; 3];
        for tier in JobTier::DESCENDING {
            let t = tier as usize;
            offered[t] = slots[t]
                .saturating_sub(occupied[t].saturating_add(reserved[t]))
                .min(headroom);
            headroom -= offered[t];
        }
        offered
    }

    pub(super) fn assert_settled(&self, world: &World) {
        assert!(
            self.matched.is_empty() && self.reserved.is_empty(),
            "unsettled job matches"
        );
        #[cfg(debug_assertions)]
        {
            let mut workers = BTreeSet::new();
            for (company, entity) in &world.companies {
                let mut counts = [0; 3];
                for &human in &entity.workers.0 {
                    assert!(workers.insert(human));
                    let job = self.assign[&human];
                    assert_eq!(job.company, company);
                    counts[job.tier as usize] += 1;
                }
                assert_eq!(
                    self.occupied.get(&company).copied().unwrap_or_default(),
                    counts
                );
            }
            assert_eq!(workers.len(), self.assign.len());
        }
        let _ = world;
    }

    pub(crate) fn validate(&self, sim: &Simulation, demo: &Demography) -> Result<(), String> {
        if !self.matched.is_empty() || !self.reserved.is_empty() {
            return Err("unsettled job matches".into());
        }
        let mut roster = BTreeSet::new();
        for (company, entity) in &sim.world().companies {
            if entity.comp.max_workers > i32::MAX as u32 {
                return Err(format!("invalid job capacity for {company:?}"));
            }
            for &human in &entity.workers.0 {
                let eligible = self.assign.get(&human).is_some_and(|job| {
                    job.company == company
                        && (job.tier != JobTier::Professional || professional_enabled())
                        && demo
                            .lives
                            .get(&human)
                            .is_some_and(|life| life.edu >= MIN_EDU[job.tier as usize])
                });
                if !eligible || sim.world().humans.get(human).is_none() || !roster.insert(human) {
                    return Err(format!(
                        "invalid job assignment for rostered worker {human:?}"
                    ));
                }
            }
        }
        if roster.len() != self.assign.len() {
            return Err("job assignment without a matching roster entry".into());
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map_dynamic::accounting_site;
    use crate::SoulID;
    use geom::vec2;
    use prototypes::ItemID;

    #[test]
    fn p10_jobs_tier_slots_sum_to_max_workers() {
        for kind in [
            ZoneKind::Residential,
            ZoneKind::Industrial,
            ZoneKind::Commercial,
            ZoneKind::Office,
            ZoneKind::MixedUse,
        ] {
            for professional in [false, true] {
                for max in (0..256).chain([i32::MAX as u32, u32::MAX]) {
                    let slots = tier_slots(max, tier_split(kind, 1, professional));
                    assert_eq!(slots.into_iter().sum::<u32>(), max);
                    if !professional {
                        assert_eq!(slots[2], 0);
                    }
                }
            }
        }
    }

    #[test]
    fn p10_jobs_mixed_use_keeps_twelve_basic_slots() {
        let (ctx, building, company) = accounting_site(true);
        assert_eq!(
            slots_for(
                &ctx.g.world.companies[company],
                ctx.g.map().get(building).unwrap()
            ),
            [12, 0, 0]
        );
    }

    #[test]
    fn p10_jobs_sync_openings_is_idempotent_and_zero_removes_the_order() {
        let (ctx, _, company) = accounting_site(false);
        let mut market = ctx.g.write::<Market>();
        let seller = SoulID::GoodsCompany(company);
        let item = ItemID::new("job-opening");
        let door = vec2(20.0, 30.0);
        for offered in [3, 3, 0, 0, 2] {
            sync_openings(&mut market, company, door, offered);
            assert_eq!(market.capital(seller, item), offered as i32);
            assert_eq!(
                market.inner()[&item]
                    .sell_order(seller)
                    .map(|order| order.qty),
                (offered != 0).then_some(offered)
            );
        }
    }

    #[test]
    fn p10_jobs_tier_survives_match_to_settlement() {
        let mut tiers = JobTiers::default();
        let human = HumanID::default();
        let company = CompanyID::default();
        let job = JobAssign {
            company,
            tier: JobTier::Skilled,
        };
        tiers.reserve(human, company, JobTier::Skilled);
        on_hired(&mut tiers, company, human);
        assert_eq!(tiers.assign.get(&human), Some(&job));
        assert!(tiers.matched.is_empty());
        assert_eq!(tiers.occupied[&company], [0, 1, 0]);
        on_released(&mut tiers, human);
        assert!(tiers.assign.is_empty());
        assert!(!tiers.occupied.contains_key(&company));
    }
}
