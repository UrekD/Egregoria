use std::collections::{BTreeMap, BTreeSet};

use common::saveload::{WireDecode, WireError, WireReader};
use geom::Vec2;
use serde::{Deserialize, Serialize};

use crate::economy::Market;
use crate::map::ZoneKind;
use crate::souls::demography::{slot_key, Demography, EduLevel, MIN_SLOT_KEY_BYTES};
use crate::{CompanyID, HumanID, Simulation};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum JobTier {
    Basic = 0,
    Skilled = 1,
    Professional = 2,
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
}

pub fn on_hired(_tiers: &mut JobTiers, _company: CompanyID, _human: HumanID) {}

pub fn transfer_reserve(_tiers: &mut JobTiers, _human: HumanID, _to: CompanyID, _tier: JobTier) {}

pub fn on_released(_tiers: &mut JobTiers, _human: HumanID) {}

pub fn on_slots_changed(_sim: &Simulation, _company: CompanyID, _max_workers: u32) {}

pub fn sync_openings(_market: &mut Market, _company: CompanyID, _door: Vec2, _offered: u32) {}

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
    pub(crate) fn validate(&self, sim: &Simulation, demo: &Demography) -> Result<(), String> {
        if !self.matched.is_empty() {
            return Err("unsettled job matches".into());
        }
        let mut roster = BTreeSet::new();
        for (company, entity) in &sim.world().companies {
            for &human in &entity.workers.0 {
                let eligible = self.assign.get(&human).is_some_and(|job| {
                    job.company == company
                        && (job.tier != JobTier::Professional || professional_enabled())
                        && demo
                            .lives
                            .get(&human)
                            .is_some_and(|life| life.edu >= MIN_EDU[job.tier as usize])
                });
                if !eligible || !roster.insert(human) {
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
