use std::collections::BTreeMap;

use prototypes::{Tick, TICKS_PER_HOUR};
use serde::{Deserialize, Serialize};

use crate::economy::{
    balance::{
        elapsed_phase_tick, HAPPINESS_AFFORDABILITY, HAPPINESS_CLEAN_AIR, HAPPINESS_COMMUTE,
        HAPPINESS_COMMUTE_LIMIT_M, HAPPINESS_COVERAGE, HAPPINESS_EMPLOYMENT, HAPPINESS_LAND_VALUE,
        HAPPINESS_POWER, HAPPINESS_RETAIL, HAPPINESS_SEWAGE, HAPPINESS_TAX, HAPPINESS_WATER,
        NEUTRAL_HAPPINESS, P10_HAPPINESS_COMMUTE, P10_HAPPINESS_EMPLOYMENT,
        P10_HAPPINESS_LAND_VALUE,
    },
    income::{affordability_penalty, rent_index, HomeIncome, IncomePass, IncomeSnapshot},
    jobtiers::{JobTier, JobTiers},
    Budget, MAX_TAX_RATE_PERMILLE,
};
use crate::map::{districts::Districts, BuildingID, ZoneKind};
use crate::map_dynamic::{
    household_car_pos, site_power_status, ActiveRetailIndex, BuildingInfos, CoverageGrid,
    ElectricityFlow, EnvGrid, WalkingReach,
};
use crate::{Simulation, SoulID};

use super::demography::Demography;
use super::development::network_services;
use super::residence::{PowerStatus, Residences};

pub(crate) const UPDATE_OFFSET: u64 = 3;

#[derive(Default, Serialize, Deserialize)]
pub struct Happiness {
    pub by_building: BTreeMap<BuildingID, u8>,
    #[serde(skip)]
    pub(crate) regional_revision: u64,
}

impl Happiness {
    pub fn score(&self, building: BuildingID) -> Option<u8> {
        self.by_building.get(&building).copied()
    }

    pub fn average(&self, infos: &BuildingInfos) -> f32 {
        let mut residents = 0;
        let mut total = 0;
        for (&building, &score) in &self.by_building {
            if let Some(info) = infos.get(building) {
                let occupied = info.residents.len() as u64;
                residents += occupied;
                total += occupied * u64::from(score);
            }
        }
        if residents == 0 {
            NEUTRAL_HAPPINESS
        } else {
            total as f32 / residents as f32
        }
    }
}

pub(crate) const fn due(tick: u64) -> bool {
    tick >= TICKS_PER_HOUR && tick % TICKS_PER_HOUR == UPDATE_OFFSET
}

pub fn happiness_update(sim: &mut Simulation) {
    // Follow the producer's elapsed-time phase even when the calendar changes.
    let elapsed = sim.read::<Budget>().elapsed_ticks(Tick(sim.get_tick()));
    if !due(elapsed_phase_tick(elapsed)) {
        return;
    }
    profiling::scope!("souls::happiness_update");

    let map = sim.map();
    let infos = sim.read::<BuildingInfos>();
    let residences = sim.read::<Residences>();
    let electricity = sim.read::<ElectricityFlow>();
    let coverage = sim.read::<CoverageGrid>();
    let environment = sim.read::<EnvGrid>();
    let stores = ActiveRetailIndex::build(&map, &infos, sim.world());
    let tax_rate = sim.read::<Budget>().tax_rate(ZoneKind::Residential);
    let districts = sim.read::<Districts>();
    let local_rates = (!districts.cells.is_empty()).then_some(&*districts);
    let published = sim.read::<IncomeSnapshot>();
    let published_homes = published.published_hour.map(|_| &published.by_building);
    let hour = elapsed / TICKS_PER_HOUR;
    let tiers = sim.read::<JobTiers>();
    // P10-A enables tiered settlement and migrates legacy saves. Use its saved
    // continuation so income also remains enabled immediately after a reload.
    let mut income = (tiers.continuation.is_some()
        && published.published_hour.is_none_or(|last| hour > last))
    .then(IncomePass::new);
    let demography = income.as_ref().map(|_| sim.read::<Demography>());
    let mut scores = BTreeMap::new();
    let mut services = BTreeMap::new();

    for (&id, residence) in &residences.by_building {
        let Some(home) = map.get(id).filter(|home| !home.is_abandoned_growable()) else {
            continue;
        };
        let door = home.door_pos.xy();
        let mut occupied = 0;
        let mut employed = 0;
        let mut commute_score = 0.0;
        let mut home_income = HomeIncome::default();
        for &resident in infos.get(id).into_iter().flat_map(|info| &info.residents) {
            let SoulID::Human(resident) = resident else {
                continue;
            };
            let Some(human) = sim.get(resident) else {
                continue;
            };
            occupied += 1;
            let work = human.work.as_ref();
            if let Some((income, demography)) = income.as_mut().zip(demography.as_deref()) {
                // Pending hires can hold a tier while they still have no work.
                let tier = work.map(|_| {
                    tiers
                        .assign
                        .get(&resident)
                        .map_or(JobTier::Basic, |job| job.tier)
                });
                income.record_resident(&mut home_income, tier, demography.lives.get(&resident));
            }
            if let Some(workplace) = work.and_then(|work| map.get(work.workplace)) {
                employed += 1;
                let distance = door.distance(workplace.door_pos.xy());
                commute_score += (1.0 - distance / HAPPINESS_COMMUTE_LIMIT_M).max(0.0);
            }
        }

        let service_score: f32 = HAPPINESS_COVERAGE
            .iter()
            .map(|&(kind, weight)| coverage.coverage(id, kind) / 100.0 * weight)
            .sum();
        let center = home.obb.center();
        let pollution = environment.pollution_at(center);
        let rate = local_rates.map_or(tax_rate, |districts| {
            districts.effective_rate(tax_rate, ZoneKind::Residential, center)
        });
        let tax_score = 1.0 - f32::from(rate) / f32::from(MAX_TAX_RATE_PERMILLE);
        let land_value = environment.land_value(id);
        if let Some(income) = &mut income {
            let rent = rent_index(land_value, residence.level, residence.density);
            income.record_home(id, rent, home_income);
        }
        let burden = published_homes
            .and_then(|homes| homes.get(&id))
            .and_then(|home| home.burden);
        let (land_weight, employment_weight, commute_weight, affordability) = match burden {
            Some(burden) => (
                P10_HAPPINESS_LAND_VALUE,
                P10_HAPPINESS_EMPLOYMENT,
                P10_HAPPINESS_COMMUTE,
                HAPPINESS_AFFORDABILITY * (1.0 - affordability_penalty(burden)),
            ),
            None => (
                HAPPINESS_LAND_VALUE,
                HAPPINESS_EMPLOYMENT,
                HAPPINESS_COMMUTE,
                0.0,
            ),
        };
        let utility = network_services(sim, &map, home, &mut services);
        // PI-HOTFIX-0161-H: retail credit follows the shared reachability rule.
        let car = household_car_pos(sim.world(), &infos, id);
        let transit = sim.read::<crate::map_dynamic::Transit>();
        let mut walking = sim.write::<WalkingReach>();
        let retail_reaches = stores.has_reachable_access(&map, &mut walking, home, car, Some(&*transit));
        let score = service_score
            + f32::from(site_power_status(&map, &electricity, home) == PowerStatus::Available)
                * HAPPINESS_POWER
            + f32::from(utility.water) * HAPPINESS_WATER
            + f32::from(utility.sewage) * HAPPINESS_SEWAGE
            + (1.0 - pollution / 100.0).max(0.0) * HAPPINESS_CLEAN_AIR
            + f32::from(land_value) / 100.0 * land_weight
            + tax_score * HAPPINESS_TAX
            + f32::from(retail_reaches) * HAPPINESS_RETAIL
            + employed as f32 / occupied.max(1) as f32 * employment_weight
            + commute_score / employed.max(1) as f32 * commute_weight
            + affordability;
        scores.insert(id, score.round().clamp(0.0, 100.0) as u8);
    }
    let mut happiness = sim.write::<Happiness>();
    happiness.by_building = scores;
    happiness.regional_revision = happiness.regional_revision.wrapping_add(1);
    drop(published);
    if let Some(income) = income {
        *sim.write::<IncomeSnapshot>() = income.finish(hour);
    }
}
