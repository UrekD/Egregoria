use std::collections::BTreeMap;
use std::io::ErrorKind;

use common::saveload::{WireDecode, WireError, WireReader};
use prototypes::{Density, Tick, TICKS_PER_HOUR};
use serde::{Deserialize, Serialize};
use slotmapd::Key;

use crate::economy::balance::{
    AFFORDABLE_BURDEN, EDU_WAGE_BONUS, PENSION_PERMILLE, RENT_BASE, RENT_PER_DENSITY,
    RENT_PER_LAND_VALUE, RENT_PER_LEVEL,
};
use crate::economy::jobtiers::{natural_tier, wage_index, JobTier, JobTiers};
use crate::economy::{labor, Budget, MAX_TAX_RATE_PERMILLE};
use crate::map::{BuildingID, Map};
use crate::souls::demography::{slot_key, Demography, EduLevel, Life, MIN_SLOT_KEY_BYTES};
use crate::souls::residence::Residences;
use crate::Simulation;

pub const MAX_BURDEN: u16 = 2000;

const HISTOGRAM_BUCKETS: usize = 64;
const WAGE_BUCKET_WIDTH: u16 = 50;
const BURDEN_BUCKET_WIDTH: u16 = 32;
const BURDEN_SPLIT_BUCKET: usize = (AFFORDABLE_BURDEN / BURDEN_BUCKET_WIDTH) as usize;
const _: () = assert!((MAX_BURDEN / BURDEN_BUCKET_WIDTH) as usize + 1 < HISTOGRAM_BUCKETS);

/// Rent in permille of the city median wage.
pub fn rent_index(land_value: u8, level: u8, density: Density) -> u16 {
    RENT_BASE
        + u16::from(land_value) * RENT_PER_LAND_VALUE
        + u16::from(level.saturating_sub(1)) * RENT_PER_LEVEL
        + u16::from(density.ordinal()) * RENT_PER_DENSITY
}

pub(crate) fn affordability_penalty(burden: u16) -> f32 {
    let excess = burden.min(MAX_BURDEN).saturating_sub(AFFORDABLE_BURDEN);
    f32::from(excess) / f32::from(MAX_BURDEN - AFFORDABLE_BURDEN)
}

/// Employed agents whose held job tier is below the natural tier of their education.
pub fn underemployed_count(sim: &Simulation) -> usize {
    let tiers = sim.read::<JobTiers>();
    let demography = sim.read::<Demography>();
    tiers
        .assign
        .iter()
        .filter(|&(&resident, assignment)| {
            demography.lives.get(&resident).is_some_and(|life| {
                labor::is_workforce(Some(life))
                    && assignment.tier < natural_tier(life.edu)
                    && sim.get(resident).is_some_and(|human| human.work.is_some())
            })
        })
        .count()
}

fn home_burden(occupied: bool, rent_idx: u16, income_idx: u32) -> Option<u16> {
    match (occupied, income_idx) {
        (false, _) => None,
        (true, 0) => Some(MAX_BURDEN),
        (true, _) => {
            Some((u32::from(rent_idx) * 1000 / income_idx).min(u32::from(MAX_BURDEN)) as u16)
        }
    }
}

#[derive(Default)]
pub(crate) struct HomeIncome {
    raw_sum: u64,
    adults: u64,
}

pub(crate) struct IncomePass {
    homes: Vec<(BuildingID, u16, HomeIncome)>,
    wages: [u64; HISTOGRAM_BUCKETS],
}

impl IncomePass {
    pub(crate) fn new() -> Self {
        Self {
            homes: Vec::new(),
            wages: [0; HISTOGRAM_BUCKETS],
        }
    }

    pub(crate) fn record_resident(
        &mut self,
        home: &mut HomeIncome,
        tier: Option<JobTier>,
        life: Option<&Life>,
    ) {
        home.adults += 1;
        if !labor::is_workforce(life) {
            home.raw_sum += u64::from(wage_index(JobTier::Basic) * PENSION_PERMILLE / 1000);
        } else if let Some(tier) = tier {
            let education = life.map_or(EduLevel::None, |life| life.edu);
            let wage = wage_index(tier) * (1000 + EDU_WAGE_BONUS[education as usize]) / 1000;
            home.raw_sum += u64::from(wage);
            let bucket = histogram_bucket(wage, WAGE_BUCKET_WIDTH);
            self.wages[bucket] += 1;
        }
    }

    pub(crate) fn record_home(&mut self, building: BuildingID, rent: u16, home: HomeIncome) {
        self.homes.push((building, rent, home));
    }

    pub(crate) fn finish(self, hour: u64) -> IncomeSnapshot {
        let city_median_wage = median_bucket(&self.wages).map_or_else(
            || wage_index(JobTier::Basic),
            |bucket| u32::from(bucket as u16 * WAGE_BUCKET_WIDTH + WAGE_BUCKET_WIDTH / 2),
        );
        let mut burdens = [0; HISTOGRAM_BUCKETS];
        let by_building = self
            .homes
            .into_iter()
            .map(|(building, rent_idx, home)| {
                let income_idx = (home.raw_sum.saturating_mul(1000) / u64::from(city_median_wage))
                    .min(u64::from(u32::MAX)) as u32;
                let burden = home_burden(home.adults != 0, rent_idx, income_idx);
                if let Some(burden) = burden {
                    burdens[burden_bucket(burden)] += home.adults;
                }
                (
                    building,
                    HomeEconomics {
                        income_idx,
                        rent_idx,
                        burden,
                        adults: home.adults.min(u64::from(u16::MAX)) as u16,
                    },
                )
            })
            .collect();

        IncomeSnapshot {
            published_hour: Some(hour),
            city_median_wage,
            median_burden: median_bucket(&burdens).map(burden_bucket_midpoint),
            by_building,
        }
    }
}

fn histogram_bucket(value: u32, width: u16) -> usize {
    ((value / u32::from(width)) as usize).min(HISTOGRAM_BUCKETS - 1)
}

fn burden_bucket(burden: u16) -> usize {
    // Split the bucket that contains the affordability cutoff. Both demand and
    // goals must classify the midpoint on the same side as the actual median.
    usize::from(burden / BURDEN_BUCKET_WIDTH) + usize::from(burden > AFFORDABLE_BURDEN)
}

fn burden_bucket_midpoint(bucket: usize) -> u16 {
    let above_cutoff = bucket > BURDEN_SPLIT_BUCKET;
    let start = (bucket - usize::from(above_cutoff)) as u16 * BURDEN_BUCKET_WIDTH;
    let end = start + BURDEN_BUCKET_WIDTH - 1;
    let (start, end) = if above_cutoff {
        (start.max(AFFORDABLE_BURDEN + 1), end)
    } else {
        (start, end.min(AFFORDABLE_BURDEN))
    };
    (start + (end - start).div_ceil(2)).min(MAX_BURDEN)
}

fn median_bucket(histogram: &[u64; HISTOGRAM_BUCKETS]) -> Option<usize> {
    let mut rank = histogram.iter().sum::<u64>().checked_sub(1)? / 2;
    for (bucket, &count) in histogram.iter().enumerate() {
        if rank < count {
            return Some(bucket);
        }
        rank -= count;
    }
    None
}

/// The last complete hourly income and rent sample.
#[derive(Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct IncomeSnapshot {
    pub published_hour: Option<u64>,
    pub city_median_wage: u32,
    /// Median burden in permille, weighted by resident agents.
    pub median_burden: Option<u16>,
    pub by_building: BTreeMap<BuildingID, HomeEconomics>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct HomeEconomics {
    /// Sum of adult earnings, in permille of the city median wage.
    pub income_idx: u32,
    pub rent_idx: u16,
    /// Rent divided by income in permille. Vacant homes have no sample.
    pub burden: Option<u16>,
    pub adults: u16,
}

#[derive(Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct DemandP10 {
    pub household_formation: f32,
    pub affordability: f32,
    pub educated_unemployed: f32,
    pub uneducated_unemployed: f32,
    pub skilled_shortage: [u32; 3],
    pub effective_tax_permille: [Option<u16>; 4],
}

pub(crate) const MIN_HOME_ENTRY_BYTES: usize = MIN_SLOT_KEY_BYTES + 4;

impl WireDecode for IncomeSnapshot {
    fn decode(r: &mut WireReader<'_>) -> Result<Self, WireError> {
        let snapshot = Self {
            published_hour: r.option(WireReader::u64)?,
            city_median_wage: r.u32()?,
            median_burden: r.option(WireReader::u16)?,
            by_building: r.map_entries(MIN_HOME_ENTRY_BYTES, |r| {
                let id: BuildingID = slot_key(r)?;
                let home = HomeEconomics {
                    income_idx: r.u32()?,
                    rent_idx: r.u16()?,
                    burden: r.option(WireReader::u16)?,
                    adults: r.u16()?,
                };
                if id.is_null() || id.data().as_ffi() as u32 == 0 || !home.valid_burden() {
                    return Err(WireError::new(
                        ErrorKind::InvalidData,
                        "invalid residential income record",
                    ));
                }
                Ok((id, home))
            })?,
        };
        snapshot
            .validate_publication()
            .map_err(|reason| WireError::new(ErrorKind::InvalidData, reason))?;
        Ok(snapshot)
    }
}

impl HomeEconomics {
    fn valid_burden(&self) -> bool {
        let occupied = self.adults != 0;
        (occupied || self.income_idx == 0)
            && self.burden == home_burden(occupied, self.rent_idx, self.income_idx)
    }
}

impl IncomeSnapshot {
    fn validate_publication(&self) -> Result<(), String> {
        if self.median_burden.is_some_and(|b| b > MAX_BURDEN) {
            return Err("invalid income median burden".into());
        }
        let valid = if self.published_hour.is_some() {
            self.city_median_wage > 0
        } else {
            *self == Self::default()
        };
        if !valid {
            return Err("invalid income publication state".into());
        }
        Ok(())
    }

    fn validate_publication_hour(&self, hour: u64) -> Result<(), &'static str> {
        if self
            .published_hour
            .is_some_and(|published| published > hour)
        {
            return Err("invalid income publication time");
        }
        Ok(())
    }

    pub(crate) fn restore_staged(&self, sim: &Simulation) -> std::io::Result<()> {
        let hour = sim.read::<Budget>().elapsed_ticks(Tick(sim.get_tick())) / TICKS_PER_HOUR;
        self.validate_publication_hour(hour)
            .map_err(|reason| WireError::new(ErrorKind::InvalidData, reason))
    }

    pub(crate) fn validate(&self, sim: &Simulation, map: &Map, hour: u64) -> Result<(), String> {
        self.validate_publication_hour(hour)?;
        let residences = sim.read::<Residences>();
        for (&building, home) in &self.by_building {
            if !map
                .get(building)
                .is_some_and(|site| site.has_residential_use())
                || !residences.by_building.contains_key(&building)
                || !home.valid_burden()
            {
                return Err(format!(
                    "invalid residential income record for {building:?}"
                ));
            }
        }
        self.validate_publication()
    }
}

impl WireDecode for DemandP10 {
    fn decode(r: &mut WireReader<'_>) -> Result<Self, WireError> {
        let demand = Self {
            household_formation: r.f32()?,
            affordability: r.f32()?,
            educated_unemployed: r.f32()?,
            uneducated_unemployed: r.f32()?,
            skilled_shortage: [r.u32()?, r.u32()?, r.u32()?],
            effective_tax_permille: [
                r.option(WireReader::u16)?,
                r.option(WireReader::u16)?,
                r.option(WireReader::u16)?,
                r.option(WireReader::u16)?,
            ],
        };
        demand
            .validate()
            .map_err(|reason| WireError::new(ErrorKind::InvalidData, reason))?;
        Ok(demand)
    }
}

impl DemandP10 {
    pub(crate) fn validate(&self) -> Result<(), String> {
        if [
            self.household_formation,
            self.affordability,
            self.educated_unemployed,
            self.uneducated_unemployed,
        ]
        .into_iter()
        .any(|driver| !driver.is_finite())
            || self
                .effective_tax_permille
                .iter()
                .flatten()
                .any(|&rate| rate > MAX_TAX_RATE_PERMILLE)
        {
            return Err("invalid P10 demand driver or effective tax rate".into());
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::economy::balance::{DEMAND_EMA_ALPHA, DEMAND_OFFSET_TICKS};
    use crate::economy::demand::{demand_update, ZoneDemand};
    use crate::economy::jobtiers::migrate_filled_jobs;
    use crate::economy::{budget_update, BudgetCategory, Government};
    use crate::map::districts::{DistrictID, DistrictMeter, Districts, Policy, DISTRICT_CELL_M};
    use crate::map::ZoneKind;
    use crate::map_dynamic::{accounting_site, env_update, EnvGrid};
    use crate::souls::demography::RETIRED;
    use crate::souls::desire::{Work, WorkKind};
    use crate::souls::happiness::{happiness_update, Happiness, UPDATE_OFFSET};
    use crate::souls::human::spawn_human;
    use crate::souls::lifecycle::remove_site;
    use crate::tests::TestCtx;
    use crate::world_command::WorldCommand;
    use crate::{Simulation, SnapshotRevision, INITIAL_TICK};
    use common::saveload::{Bincode, Encoder};
    use geom::{vec2, vec3, Vec2, OBB};
    use prototypes::GameTime;

    fn city() -> (TestCtx, BuildingID) {
        // Legacy start: these tests walk a city through activation (`activate_demography`, `migrate_filled_jobs`).
        let ctx = TestCtx::new_legacy();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(400.0, 100.0, 0.0)]);
        let house = ctx.build_house_near(vec2(150.0, 125.0));
        (ctx, house)
    }

    fn set_elapsed(sim: &Simulation, elapsed: u64) {
        sim.write::<GameTime>().tick.0 = INITIAL_TICK + elapsed;
    }

    fn sample_hour(sim: &mut Simulation, hour: u64) {
        set_elapsed(sim, hour * TICKS_PER_HOUR + UPDATE_OFFSET - INITIAL_TICK);
        happiness_update(sim);
    }

    fn sample_demand(sim: &mut Simulation, hour: u64) {
        set_elapsed(
            sim,
            hour * TICKS_PER_HOUR + DEMAND_OFFSET_TICKS - INITIAL_TICK,
        );
        let (world, res) = sim.world_res();
        demand_update(world, res);
    }

    fn reopen(sim: &Simulation) -> Simulation {
        reopen_result(sim).unwrap()
    }

    fn reopen_result(sim: &Simulation) -> Result<Simulation, crate::SaveLoadError> {
        let bytes = sim
            .encode_slot(SnapshotRevision::new(1))
            .unwrap()
            .into_snapshot_bytes();
        Simulation::load_compressed_snapshot(&bytes, usize::MAX)
    }

    fn life(edu: EduLevel, flags: u8) -> Life {
        Life {
            born_life_day: -100,
            edu,
            adult_edu_days: 0,
            flags,
            cohorts: [None; 3],
            retire_event: None,
            senior_event: None,
            home_pos: Vec2::ZERO,
        }
    }

    /// Edit the life that `spawn_human` registered. Reopened slots require a
    /// valid demography, so the fixtures that reopen run it active.
    fn set_life(sim: &Simulation, human: crate::HumanID, edu: EduLevel, flags: u8) {
        {
            let mut demography = sim.write::<Demography>();
            let life = demography.lives.get_mut(&human).unwrap();
            (life.edu, life.flags) = (edu, flags);
            if flags & RETIRED != 0 {
                // A retired resident is past retirement age with its event consumed.
                life.born_life_day = -65 * i64::from(crate::souls::demography::LIFE_YEAR_DAYS);
                let event = life.retire_event.take();
                demography.due.retain(|&key, _| Some(key) != event);
            }
        }
        if flags & RETIRED != 0 {
            crate::economy::labor::withdraw_application(&sim.resources, human);
        }
    }

    fn activate_demography(sim: &Simulation) {
        sim.write::<Demography>().start_at(0);
    }

    #[test]
    fn p10_income_rent_idx_monotonic_in_land_value() {
        for density in [Density::Low, Density::Medium, Density::High] {
            for level in 1..=4 {
                for value in 0..100 {
                    assert!(
                        rent_index(value, level, density) < rent_index(value + 1, level, density)
                    );
                }
            }
        }
        assert!(rent_index(50, 1, Density::Low) < rent_index(50, 2, Density::Low));
        assert!(rent_index(50, 1, Density::Low) < rent_index(50, 1, Density::High));
    }

    #[test]
    fn p10_income_aggregate_equals_sum_of_residents_and_normalization_follows_median_order() {
        let (mut ctx, workplace, company) = accounting_site(false);
        let home = ctx.build_house_near(vec2(385.0, 130.0));
        let other = ctx.build_house_near(vec2(370.0, 70.0));
        let sim = &mut ctx.g;
        {
            let mut residences = sim.write::<Residences>();
            let residence = residences.by_building.get_mut(&home).unwrap();
            residence.capacity = 4;
            residence.level = 2;
        }
        let basic = spawn_human(sim, home).unwrap();
        let retired = spawn_human(sim, home).unwrap();
        let pending = spawn_human(sim, home).unwrap();
        let skilled = spawn_human(sim, other).unwrap();
        for human in [basic, skilled] {
            let world = sim.world_mut_unchecked();
            world.humans[human].work = Some(Work::new(workplace, WorkKind::Worker, 0.0));
            world.companies[company].workers.0.push(human);
            sim.write::<Demography>()
                .lives
                .insert(human, life(EduLevel::Secondary, 0));
        }
        sim.world_mut_unchecked().companies[company]
            .workers
            .0
            .push(pending);
        sim.write::<Demography>()
            .lives
            .insert(retired, life(EduLevel::Primary, RETIRED));
        migrate_filled_jobs(sim);
        // Keep one overqualified worker in a Basic slot.
        sim.write::<JobTiers>().assign.get_mut(&basic).unwrap().tier = JobTier::Basic;
        // The pending hire is also overqualified for the held tier.
        sim.write::<Demography>()
            .lives
            .insert(pending, life(EduLevel::Tertiary, 0));
        assert_eq!(
            sim.read::<JobTiers>().assign[&skilled].tier,
            JobTier::Skilled
        );

        sample_hour(sim, 1);
        let snapshot = sim.read::<IncomeSnapshot>();
        // Employed wages are 770 and 1210, with a lower median bucket of [750, 799].
        assert_eq!(snapshot.city_median_wage, 775);
        let home = snapshot.by_building[&home];
        let other = snapshot.by_building[&other];
        assert_eq!((home.adults, other.adults), (3, 1));
        assert_eq!(home.income_idx, (770 + 280) * 1000 / 775);
        assert_eq!(other.income_idx, 1210 * 1000 / 775);
        assert_eq!(
            home.burden,
            Some((u32::from(home.rent_idx) * 1000 / home.income_idx) as u16)
        );
        let bucket_center = |burden: u16| (burden / 32) * 32 + 16;
        assert!(home.burden.map(bucket_center) > other.burden.map(bucket_center));
        assert_eq!(snapshot.median_burden, home.burden.map(bucket_center));
        assert_eq!(underemployed_count(sim), 1);

        sim.write::<Demography>()
            .lives
            .get_mut(&basic)
            .unwrap()
            .flags |= RETIRED;
        assert_eq!(underemployed_count(sim), 0);
    }

    #[test]
    fn p10_income_median_empty_and_zero_income_occupied_home_burden_is_the_cap() {
        let (mut ctx, house) = city();
        migrate_filled_jobs(&ctx.g);
        sample_hour(&mut ctx.g, 1);
        {
            let snapshot = ctx.g.read::<IncomeSnapshot>();
            assert_eq!(snapshot.published_hour, Some(1));
            assert_eq!(snapshot.city_median_wage, 700);
            assert_eq!(snapshot.median_burden, None);
            assert_eq!(snapshot.by_building[&house].burden, None);
        }

        spawn_human(&mut ctx.g, house).unwrap();
        sample_hour(&mut ctx.g, 2);
        let snapshot = ctx.g.read::<IncomeSnapshot>();
        assert_eq!(snapshot.city_median_wage, 700);
        assert_eq!(snapshot.median_burden, Some(MAX_BURDEN));
        assert_eq!(snapshot.by_building[&house].burden, Some(MAX_BURDEN));
        assert_eq!(snapshot.by_building[&house].income_idx, 0);
    }

    #[test]
    fn p10_income_median_respects_affordability_cutoff() {
        let (_, house) = city();
        for rent in [350, 351] {
            let mut pass = IncomePass::new();
            pass.record_home(
                house,
                rent,
                HomeIncome {
                    raw_sum: u64::from(wage_index(JobTier::Basic)),
                    adults: 1,
                },
            );
            let snapshot = pass.finish(1);
            assert_eq!(snapshot.by_building[&house].burden, Some(rent));
            let median = snapshot.median_burden.unwrap();
            assert_eq!(
                median <= 350,
                rent <= 350,
                "rent and burden {rent} produced a median of {median}"
            );
            assert_eq!(affordability_penalty(median) == 0.0, rent <= 350);
        }
    }

    #[test]
    fn p10_income_snapshot_none_until_first_hourly_pass() {
        let (mut ctx, house) = city();
        spawn_human(&mut ctx.g, house).unwrap();
        sample_hour(&mut ctx.g, 1);
        assert_eq!(*ctx.g.read::<IncomeSnapshot>(), IncomeSnapshot::default());
        assert!(!ctx.g.hashes().contains_key("income_snapshot"));

        migrate_filled_jobs(&ctx.g);
        set_elapsed(
            &ctx.g,
            2 * TICKS_PER_HOUR + UPDATE_OFFSET - INITIAL_TICK - 1,
        );
        happiness_update(&mut ctx.g);
        assert_eq!(ctx.g.read::<IncomeSnapshot>().published_hour, None);
        sample_hour(&mut ctx.g, 2);
        assert_eq!(ctx.g.read::<IncomeSnapshot>().published_hour, Some(2));
    }

    #[test]
    fn p10_income_checkpoint_between_hourly_publishes_continues_identically() {
        let (mut ctx, house) = city();
        sample_demand(&mut ctx.g, 0);
        assert_eq!(ctx.g.read::<DemandP10>().affordability, 0.0);
        activate_demography(&ctx.g);
        // An active demography admits immigrants into spare slots. Keep the
        // home full so the resident stays the only agent.
        ctx.g
            .write::<Residences>()
            .by_building
            .get_mut(&house)
            .unwrap()
            .capacity = 1;
        migrate_filled_jobs(&ctx.g);
        let human = spawn_human(&mut ctx.g, house).unwrap();
        set_life(&ctx.g, human, EduLevel::Secondary, 0);
        set_elapsed(
            &ctx.g,
            TICKS_PER_HOUR + EnvGrid::UPDATE_OFFSET - INITIAL_TICK,
        );
        env_update(&mut ctx.g);
        assert!(ctx.g.read::<EnvGrid>().land_value(house) >= 30);
        sample_hour(&mut ctx.g, 1);
        let first_score = ctx.g.read::<Happiness>().score(house).unwrap();

        let mut resumed = reopen(&ctx.g);
        assert_eq!(resumed.hashes(), ctx.g.hashes());
        assert_eq!(resumed.read::<IncomeSnapshot>().published_hour, Some(1));

        for (path, sim) in [("uninterrupted", &mut ctx.g), ("resumed", &mut resumed)] {
            let mut schedule = Simulation::schedule();
            set_elapsed(sim, TICKS_PER_HOUR + DEMAND_OFFSET_TICKS - 1 - INITIAL_TICK);
            sim.tick(&mut schedule, []);
            let first_affordability = {
                let demand = sim.read::<DemandP10>();
                assert!(demand.educated_unemployed > 0.0, "{path} tiered demand");
                assert!(demand.affordability < 0.0);
                demand.affordability
            };
            set_life(sim, human, EduLevel::None, RETIRED);
            let current = sim.read::<IncomeSnapshot>();
            assert_eq!(current.published_hour, Some(1));
            assert_eq!(current.by_building[&house].income_idx, 0);
            drop(current);
            set_elapsed(sim, 2 * TICKS_PER_HOUR + UPDATE_OFFSET - 1 - INITIAL_TICK);
            sim.tick(&mut schedule, []);
            assert!(sim.read::<Happiness>().score(house).unwrap() < first_score);
            assert_eq!(
                sim.read::<IncomeSnapshot>().by_building[&house].income_idx,
                400
            );
            let zone = ZoneKind::Residential;
            let previous = sim.read::<ZoneDemand>().values[&zone];
            set_elapsed(
                sim,
                2 * TICKS_PER_HOUR + DEMAND_OFFSET_TICKS - 1 - INITIAL_TICK,
            );
            sim.tick(&mut schedule, []);
            let published = sim.read::<DemandP10>();
            assert_eq!(published.educated_unemployed, 0.0);
            let affordability = published.affordability;
            assert!(affordability > first_affordability);
            let demand = sim.read::<ZoneDemand>();
            let drivers = demand.drivers(zone).unwrap();
            let stock = drivers.base
                + drivers.jobs
                + drivers.vacancies
                + drivers.shortfall
                + drivers.unemployment
                + drivers.happiness
                + drivers.tax;
            let raw = (stock + affordability).clamp(-100.0, 100.0);
            assert!(raw < stock.clamp(-100.0, 100.0));
            assert_eq!(
                demand.values[&zone],
                previous + DEMAND_EMA_ALPHA * (raw - previous)
            );
        }
        assert_eq!(resumed.hashes(), ctx.g.hashes());
    }

    #[test]
    fn p10_income_wage_weight_zero_leaves_budget_unchanged() {
        let (mut ctx, workplace, company) = accounting_site(false);
        activate_demography(&ctx.g);
        let home = ctx.build_house_near(vec2(385.0, 130.0));
        let human = spawn_human(&mut ctx.g, home).unwrap();
        ctx.g.world_mut_unchecked().humans[human].work =
            Some(Work::new(workplace, WorkKind::Worker, 0.0));
        ctx.g.world_mut_unchecked().companies[company]
            .workers
            .0
            .push(human);
        set_life(&ctx.g, human, EduLevel::Secondary, 0);
        let mut staged = reopen(&ctx.g);
        migrate_filled_jobs(&staged);

        for sim in [&mut ctx.g, &mut staged] {
            sample_hour(sim, 1);
            let (world, resources) = sim.world_res();
            budget_update(world, resources);
        }
        assert!(
            staged
                .read::<Budget>()
                .total(BudgetCategory::Tax(ZoneKind::Residential))
                > 0
        );
        assert_eq!(
            Bincode::encode(&*ctx.g.read::<Budget>()).unwrap(),
            Bincode::encode(&*staged.read::<Budget>()).unwrap()
        );
        assert_eq!(
            ctx.g.read::<Government>().money,
            staged.read::<Government>().money
        );
        assert_eq!(ctx.g.read::<IncomeSnapshot>().published_hour, None);
        assert_eq!(staged.read::<IncomeSnapshot>().published_hour, Some(1));
    }

    #[test]
    fn p10_income_happiness_uses_local_rate_at_home_center() {
        let (mut ctx, house) = city();
        spawn_human(&mut ctx.g, house).unwrap();
        sample_hour(&mut ctx.g, 1);
        let stock = ctx.g.read::<Happiness>().score(house).unwrap();
        let id = DistrictID(0);
        {
            let mut districts = ctx.g.write::<Districts>();
            districts
                .quote_create("District", 0)
                .unwrap()
                .commit(&mut districts);
            districts
                .quote_policy(
                    id,
                    Policy {
                        tax_delta_permille: [200, 0, 0, 0],
                        ..Policy::default()
                    },
                )
                .unwrap()
                .commit(&mut districts);
        }
        let center = ctx.g.map().get(house).unwrap().obb.center();
        let cell = ((center / DISTRICT_CELL_M).floor() + Vec2::splat(0.5)) * DISTRICT_CELL_M;
        let command = WorldCommand::DistrictPaint {
            area: OBB::new(cell, Vec2::X, DISTRICT_CELL_M, DISTRICT_CELL_M),
            district: Some(id),
        };
        Government::prepare_district_edit(&command, &ctx.g, &mut DistrictMeter::default())
            .unwrap()
            .commit(&mut ctx.g.write::<Districts>());

        sample_hour(&mut ctx.g, 2);
        let local = ctx.g.read::<Happiness>().score(house).unwrap();
        assert_eq!(local + 2, stock);
    }

    #[test]
    fn p10_income_demand_tax_driver_survives_reload() {
        let (mut ctx, _) = city();
        ctx.g.write::<DemandP10>().effective_tax_permille = [Some(140), Some(40), None, Some(90)];
        ctx.g
            .write::<Budget>()
            .set_tax_rate(ZoneKind::Industrial, 110);
        let mut resumed = reopen(&ctx.g);
        for sim in [&mut ctx.g, &mut resumed] {
            sample_demand(sim, 1);
            let demand = sim.read::<ZoneDemand>();
            for (zone, tax) in ZoneKind::TAXABLE.into_iter().zip([-5.0, 5.0, -2.0, 0.0]) {
                assert_eq!(demand.drivers(zone).unwrap().tax, tax);
            }
        }
        assert_eq!(ctx.g.hashes(), resumed.hashes());
    }

    #[test]
    fn p10_income_staged_snapshot_reopens_after_demolition() {
        let (mut ctx, house) = city();
        migrate_filled_jobs(&ctx.g);
        sample_hour(&mut ctx.g, 1);
        assert!(ctx
            .g
            .read::<IncomeSnapshot>()
            .by_building
            .contains_key(&house));
        assert!(remove_site(&mut ctx.g, house));
        assert!(ctx.g.map().get(house).is_none());
        let mut resumed = reopen(&ctx.g);
        assert_eq!(resumed.hashes(), ctx.g.hashes());
        for sim in [&mut ctx.g, &mut resumed] {
            sample_hour(sim, 2);
            assert!(!sim
                .read::<IncomeSnapshot>()
                .by_building
                .contains_key(&house));
        }
        assert_eq!(resumed.hashes(), ctx.g.hashes());
    }

    #[test]
    fn p10_income_invalid_burden_refused_on_reopen() {
        let (ctx, _) = city();
        let mut snapshot = ctx.g.write::<IncomeSnapshot>();
        snapshot.published_hour = Some(1);
        snapshot.city_median_wage = 700;
        snapshot.median_burden = Some(MAX_BURDEN + 1);
        drop(snapshot);
        set_elapsed(&ctx.g, TICKS_PER_HOUR);
        assert!(reopen_result(&ctx.g).is_err());
    }

    #[test]
    fn p10_income_future_publication_hour_refused_on_reopen() {
        let (mut ctx, _) = city();
        migrate_filled_jobs(&ctx.g);
        sample_hour(&mut ctx.g, 1);

        // Move calendar time forward without advancing the elapsed budget clock.
        let previous = Tick(ctx.g.get_tick());
        let next = Tick(previous.0 + 5 * TICKS_PER_HOUR);
        ctx.g.write::<Budget>().shift_clock(previous, next);
        *ctx.g.write::<GameTime>() = GameTime::new(next);
        assert_eq!(
            reopen(&ctx.g).read::<IncomeSnapshot>().published_hour,
            Some(1)
        );

        ctx.g.write::<IncomeSnapshot>().published_hour = Some(2);
        let error = reopen_result(&ctx.g)
            .err()
            .expect("slot accepted a future income publication");
        assert!(matches!(error, crate::SaveLoadError::Corrupt { .. }));
        assert!(error
            .to_string()
            .contains("invalid income publication time"));
    }

    #[test]
    fn p10_income_contradictory_home_burden_refused_on_reopen() {
        let (mut ctx, house) = city();
        activate_demography(&ctx.g);
        migrate_filled_jobs(&ctx.g);
        let resident = spawn_human(&mut ctx.g, house).unwrap();
        set_life(&ctx.g, resident, EduLevel::None, RETIRED);
        sample_hour(&mut ctx.g, 1);
        let burden = reopen(&ctx.g).read::<IncomeSnapshot>().by_building[&house]
            .burden
            .unwrap();
        assert!(burden < MAX_BURDEN);
        ctx.g
            .write::<IncomeSnapshot>()
            .by_building
            .get_mut(&house)
            .unwrap()
            .burden = Some(burden + 1);
        let error = reopen_result(&ctx.g)
            .err()
            .expect("slot accepted a contradictory home burden");
        assert!(matches!(error, crate::SaveLoadError::Corrupt { .. }));
        assert!(error
            .to_string()
            .contains("invalid residential income record"));
    }
}
