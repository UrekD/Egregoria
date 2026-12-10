use prototypes::{Money, TICKS_PER_HOUR, TICKS_PER_MINUTE};
use serde::{Deserialize, Deserializer, Serialize};

use std::collections::BTreeMap;

use super::goals::{CityStatsP10, CityStatsP10Sample, CITYSTATS_P10_HISTORY_DAYS};
use super::{Government, LEVEL_NAMES};
use crate::map::BuildingID;
use crate::souls::demography::{Cohort, CohortStage, DemoTotals, Demography, LIFE_YEAR_DAYS};
use crate::souls::education::{coverage_metrics, education_access, EduTier};
use crate::souls::residence::Residences;
use crate::Simulation;

const SAMPLES_PER_LEVEL: usize = 10;

#[derive(Default, Clone, Serialize, Deserialize)]
pub struct CityStats {
    pub population: u32,
    pub employed: u32,
    pub residences: u32,
    pub companies: u32,
    pub vehicles: u32,
    pub money: Money,
    pub history: CityStatsHistory,
    /// Map identity, buildings revision and residential building count of the last sample.
    #[serde(skip)]
    residences_seen: Option<(u64, u64, u32)>,
}

#[derive(Default, Copy, Clone, Serialize, Deserialize)]
pub struct CityStatsSample {
    pub population: u32,
    pub employed: u32,
    pub residences: u32,
    pub companies: u32,
    pub vehicles: u32,
    pub money: Money,
}

#[derive(Default, Clone, Serialize, Deserialize)]
struct CityStatsHistoryLevel {
    samples: [Option<CityStatsSample>; SAMPLES_PER_LEVEL],
    #[serde(deserialize_with = "deserialize_history_cursor")]
    cursor: usize,
}

fn deserialize_history_cursor<'de, D>(deserializer: D) -> Result<usize, D::Error>
where
    D: Deserializer<'de>,
{
    Ok(usize::deserialize(deserializer)?.min(SAMPLES_PER_LEVEL - 1))
}

#[derive(Default, Clone, Serialize, Deserialize)]
pub struct CityStatsHistory {
    levels: [CityStatsHistoryLevel; LEVEL_NAMES.len()],
}

impl CityStatsHistory {
    /// Tick intervals for the 10m, 1h, 10h, and 50h game-time levels.
    pub const INTERVALS: [u64; LEVEL_NAMES.len()] = [
        TICKS_PER_MINUTE,
        6 * TICKS_PER_MINUTE,
        TICKS_PER_HOUR,
        5 * TICKS_PER_HOUR,
    ];

    /// Recorded samples for a level, from oldest to newest.
    pub fn samples(&self, level: usize) -> impl Iterator<Item = &CityStatsSample> {
        self.levels.get(level).into_iter().flat_map(|level| {
            let (before_cursor, after_cursor) = level.samples.split_at(level.cursor);
            after_cursor.iter().chain(before_cursor).flatten()
        })
    }

    fn record(&mut self, tick: u64, sample: CityStatsSample) {
        for (level, interval) in self.levels.iter_mut().zip(Self::INTERVALS) {
            if tick % interval == 0 {
                level.samples[level.cursor] = Some(sample);
                level.cursor = (level.cursor + 1) % SAMPLES_PER_LEVEL;
            }
        }
    }
}

pub fn citystats_update(sim: &mut Simulation) {
    let tick = sim.get_tick();
    if tick % TICKS_PER_MINUTE != 0 {
        return;
    }

    let world = sim.world();
    let mut stats = sim.write::<CityStats>();
    stats.population = world.humans.len() as u32;
    stats.employed = world.humans.employed() as u32;
    stats.residences = {
        let map = sim.map();
        let key = (map.identity(), map.buildings_revision());
        match stats.residences_seen {
            Some((identity, revision, count)) if (identity, revision) == key => count,
            _ => {
                let count = map
                    .buildings()
                    .values()
                    .filter(|building| building.has_residential_use())
                    .count() as u32;
                stats.residences_seen = Some((key.0, key.1, count));
                count
            }
        }
    };
    stats.companies = world.companies.len() as u32;
    stats.vehicles = world.vehicles.len() as u32;
    stats.money = sim.read::<Government>().money;

    let sample = CityStatsSample {
        population: stats.population,
        employed: stats.employed,
        residences: stats.residences,
        companies: stats.companies,
        vehicles: stats.vehicles,
        money: stats.money,
    };
    stats.history.record(tick, sample);
}

/// Births and deaths recorded during `day`, from the cumulative ledger.
fn ledger_day(demography: &Demography, day: i64) -> DemoTotals {
    let at = |day| {
        demography
            .ledger
            .days
            .range(..=day)
            .next_back()
            .map_or_else(DemoTotals::default, |(_, totals)| *totals)
    };
    let (end, start) = (at(day), at(day.saturating_sub(1)));
    DemoTotals {
        births: end.births.saturating_sub(start.births),
        deaths: end.deaths.saturating_sub(start.deaths),
        ..DemoTotals::default()
    }
}

fn school_tier(cohort: &Cohort, life_day: i64) -> Option<EduTier> {
    let age = life_day.saturating_sub(cohort.born_life_day) / i64::from(LIFE_YEAR_DAYS);
    match age {
        12.. => Some(EduTier::Secondary),
        6..12 => Some(EduTier::Primary),
        _ => None,
    }
}

/// The children the school coverage share is taken over: dependents and wards
/// of school age. Goal 8 gates its minimum on this count, not on all children.
pub(crate) fn school_age_children(demography: &Demography, life_day: i64) -> u64 {
    demography
        .cohorts
        .values()
        .filter(|cohort| {
            matches!(
                cohort.stage,
                CohortStage::Dependent { .. } | CohortStage::Ward { .. }
            ) && school_tier(cohort, life_day).is_some()
        })
        .map(|cohort| u64::from(cohort.n))
        .sum()
}

/// Take the daily P10 city sample for `life_day`, once per day. Dependents,
/// wards and waiting graduates are cohort members, counted in agents. Orphans
/// are the wards plus the waiting graduates that lost their parents. Coverage
/// is the school-age share of dependents and wards whose home reaches a school.
pub fn citystats_p10_update(sim: &Simulation, life_day: i64) {
    if sim
        .read::<CityStatsP10>()
        .latest
        .is_some_and(|latest| latest.life_day >= life_day)
    {
        return;
    }
    let demography = sim.read::<Demography>();
    let mut sample = CityStatsP10Sample {
        life_day,
        people: demography.people(sim.world().humans.len(), sim.population_scale()),
        ..CityStatsP10Sample::default()
    };
    let previous = ledger_day(&demography, life_day - 1);
    sample.births = previous.births.min(u64::from(u32::MAX)) as u32;
    sample.deaths = previous.deaths.min(u64::from(u32::MAX)) as u32;
    let mut children = Vec::new();
    let mut dependents_by_home = BTreeMap::<BuildingID, u32>::new();
    for cohort in demography.cohorts.values() {
        let n = u32::from(cohort.n);
        let home = match cohort.stage {
            CohortStage::Dependent { parent } => {
                sample.dependents += n;
                let home = sim.get(parent).map(|human| human.home.house);
                if let Some(home) = home {
                    *dependents_by_home.entry(home).or_default() += n;
                }
                home
            }
            CohortStage::Ward { origin, .. } => {
                sample.wards += n;
                sample.orphans += n;
                Some(origin)
            }
            CohortStage::Waiting { orphan, .. } => {
                sample.waiting += n;
                sample.orphans += if orphan { n } else { 0 };
                continue;
            }
        };
        let Some(tier) = school_tier(cohort, life_day) else {
            continue;
        };
        let covered = home
            .map(|home| education_access(sim, home, tier))
            .unwrap_or_default();
        children.push((covered, cohort.n));
    }
    sample.coverage_share = coverage_metrics(children).coverage_share;
    {
        let residences = sim.read::<Residences>();
        let infos = sim.read::<crate::map_dynamic::BuildingInfos>();
        sample.overcrowded_homes = residences
            .by_building
            .iter()
            .filter(|&(&home, residence)| {
                let residents = infos.get(home).map_or(0, |info| info.residents.len());
                let occupants =
                    residents + dependents_by_home.get(&home).copied().unwrap_or(0) as usize;
                2 * occupants > 3 * residence.capacity as usize
            })
            .count() as u32;
    }
    drop(demography);
    let mut stats = sim.write::<CityStatsP10>();
    stats.history.push_back(sample);
    while stats.history.len() > CITYSTATS_P10_HISTORY_DAYS {
        stats.history.pop_front();
    }
    stats.latest = Some(sample);
}

#[cfg(test)]
mod tests {
    use super::{CityStats, CityStatsSample, SAMPLES_PER_LEVEL};
    use crate::economy::Government;
    use crate::map::{LanePatternBuilder, MapProject};
    use crate::tests::TestCtx;
    use crate::world_command::WorldCommand;
    use common::saveload::{Bincode, Encoder};
    use geom::vec3;
    use prototypes::{GameTime, Tick, TICKS_PER_MINUTE};

    use crate::map::Density;
    use crate::souls::desire::{Work, WorkKind};
    use crate::souls::human::spawn_human;
    use crate::souls::residence::{Residence, Residences};
    use crate::Simulation;
    use geom::{vec2, Vec2};
    use prototypes::ResidencePrototypeID;

    /// Samples the stats on a minute boundary and returns them with the plain
    /// scan of the same world.
    fn sampled_and_scanned(sim: &mut Simulation, minute: u64) -> ((u32, u32), (u32, u32)) {
        *sim.write::<GameTime>() = GameTime::new(Tick(minute * TICKS_PER_MINUTE));
        super::citystats_update(sim);
        let stats = sim.read::<CityStats>();
        let employed = sim
            .world()
            .humans
            .values()
            .filter(|human| human.work.is_some())
            .count() as u32;
        let residences = sim
            .map()
            .buildings()
            .values()
            .filter(|building| building.has_residential_use())
            .count() as u32;
        ((stats.employed, stats.residences), (employed, residences))
    }

    #[test]
    fn scale_s2b_citystats_counters_match_a_scan_through_edits_and_loads() {
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(700.0, 100.0, 0.0)]);
        let houses: Vec<_> = (0..4)
            .map(|i| ctx.build_house_near(vec2(150.0 + 130.0 * i as f32, 125.0)))
            .collect();
        ctx.g.write::<Residences>().by_building.insert(
            houses[0],
            Residence {
                prototype: ResidencePrototypeID::new("residence-low-l1"),
                density: Density::Low,
                level: 1,
                capacity: 8,
            },
        );
        let people: Vec<_> = (0..5)
            .map(|_| spawn_human(&mut ctx.g, houses[0]).unwrap())
            .collect();
        // Edits from here on go through the indexed path the counters rely on.
        ctx.g.world.reconcile_derived("test");
        let mut minute = 1;
        let mut check = |sim: &mut Simulation, what: &str| {
            minute += 1;
            let (sampled, scanned) = sampled_and_scanned(sim, minute);
            assert_eq!(sampled, scanned, "{what}");
            sampled
        };
        assert_eq!(check(&mut ctx.g, "start").1, 4);
        assert!(!ctx.g.world().humans.activity_is_stale());

        let work = |_: &Simulation| Work::new(houses[0], WorkKind::Worker, 0.0);
        for &id in &people[..3] {
            let w = work(&ctx.g);
            ctx.g.world.edit_human(id, |human| human.work = Some(w));
        }
        assert_eq!(check(&mut ctx.g, "hired").0, 3);
        ctx.g.world.edit_human(people[1], |human| human.work = None);
        assert_eq!(check(&mut ctx.g, "released").0, 2);
        // The removal is queued and happens when the tick drains the buffer.
        crate::souls::lifecycle::despawn_human(&mut ctx.g, people[0]);
        crate::souls::lifecycle::despawn_human(&mut ctx.g, people[4]);
        ctx.tick();
        assert!(!ctx.g.world().humans.contains_key(people[0]));
        assert!(!ctx.g.world().humans.contains_key(people[4]));
        assert!(!ctx.g.world().humans.activity_is_stale());
        assert_eq!(check(&mut ctx.g, "residents left").0, 1);

        // Nothing changed on the map, so the count is the one remembered.
        ctx.g.write::<CityStats>().residences_seen.as_mut().unwrap().2 += 100;
        let (sampled, scanned) = sampled_and_scanned(&mut ctx.g, 1000);
        assert_eq!(sampled.1, scanned.1 + 100);
        ctx.g.map_mut().remove_building(houses[1]).unwrap();
        assert_eq!(check(&mut ctx.g, "a house removed").1, 3);
        ctx.g.map_mut().remove_building(houses[2]).unwrap();
        assert_eq!(check(&mut ctx.g, "another house removed").1, 2);
        ctx.build_house_near(vec2(450.0, 125.0));
        assert_eq!(check(&mut ctx.g, "a house built").1, 3);

        // A loaded game counts for itself, and keeps counting.
        let mut loaded: Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        loaded.world.reconcile_derived("test");
        assert_eq!(check(&mut loaded, "loaded"), (1, 3));
        assert!(loaded.world().humans.contains_key(people[2]));
        assert!(!loaded.world().humans.activity_is_stale());
        let w = work(&loaded);
        loaded.world.edit_human(people[2], |human| human.work = Some(w));
        let w = work(&loaded);
        loaded.world.edit_human(people[3], |human| human.work = Some(w));
        assert_eq!(check(&mut loaded, "hired after the load").0, 2);
        loaded.map_mut().close_building(houses[3]).unwrap();
        assert_eq!(check(&mut loaded, "closed after the load").1, 2);
    }

    #[test]
    fn citystats_repairs_out_of_range_history_cursor() {
        let mut stats = CityStats::default();
        stats.history.levels[0].samples[0] = Some(CityStatsSample {
            population: 1,
            ..CityStatsSample::default()
        });
        stats.history.levels[0].cursor = SAMPLES_PER_LEVEL + 1;

        let encoded = Bincode::encode(&stats).unwrap();
        let mut restored: CityStats = Bincode::decode(&encoded).unwrap();
        assert_eq!(restored.history.samples(0).count(), 1);
        restored.history.record(
            TICKS_PER_MINUTE,
            CityStatsSample {
                population: 2,
                ..CityStatsSample::default()
            },
        );
        let populations: Vec<_> = restored.history.samples(0).map(|s| s.population).collect();
        assert_eq!(populations, [1, 2]);
    }

    #[test]
    fn citystats_counts_new_resident_on_sampling_tick() {
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(300.0, 100.0, 0.0)]);
        let lot = ctx.g.map().lots().keys().next().unwrap();
        ctx.set_residential_demand(40.0);
        ctx.apply(&[
            WorldCommand::SetGameTime(GameTime::new(Tick(TICKS_PER_MINUTE - 1))),
            WorldCommand::MapBuildHouse(lot),
        ]);
        assert!(ctx.g.world().humans.is_empty());
        ctx.tick();
        {
            let world = ctx.g.world();
            let stats = ctx.g.read::<CityStats>();
            assert_eq!(world.humans.len(), 1);
            assert_eq!(stats.population, 1);
            assert_eq!(stats.residences, 1);
            assert_eq!(stats.employed, 0);
            assert_eq!(stats.companies, 0);
            assert_eq!(stats.vehicles as usize, world.vehicles.len());
            assert_eq!(stats.money, ctx.g.read::<Government>().money);
        }
        ctx.tick();
        assert_eq!(ctx.g.world().humans.len(), 2);
        let stats = ctx.g.read::<CityStats>();
        assert_eq!(stats.population, 1);
        let mut samples = stats.history.samples(0);
        let sample = samples.next().unwrap();
        assert_eq!(sample.population, 1);
        assert_eq!(sample.money, stats.money);
        assert!(samples.next().is_none());
    }

    #[test]
    fn citystats_counts_new_resident_without_parking() {
        let mut ctx = TestCtx::new();
        ctx.g
            .map_mut()
            .make_connection(
                MapProject::ground(vec3(100.0, 100.0, 0.0)),
                MapProject::ground(vec3(300.0, 100.0, 0.0)),
                None,
                &LanePatternBuilder::default().parking(false).build(),
            )
            .unwrap();
        let lot = ctx.g.map().lots().keys().next().unwrap();
        ctx.set_residential_demand(40.0);
        ctx.apply(&[
            WorldCommand::SetGameTime(GameTime::new(Tick(TICKS_PER_MINUTE - 1))),
            WorldCommand::MapBuildHouse(lot),
        ]);
        assert!(ctx.g.world().humans.is_empty());
        ctx.tick();

        let stats = ctx.g.read::<CityStats>();
        assert_eq!(stats.population, 1);
        assert_eq!(stats.residences, 1);
        assert_eq!(stats.employed, 0);
        assert_eq!(stats.companies, 0);
        assert_eq!(stats.vehicles, 0);
        assert_eq!(stats.money, ctx.g.read::<Government>().money);

        let mut samples = stats.history.samples(0);
        let sample = samples.next().unwrap();
        assert_eq!(sample.population, 1);
        assert_eq!(sample.money, stats.money);
        assert!(samples.next().is_none());
    }
}
