use std::collections::{BTreeMap, BTreeSet, VecDeque};

use common::saveload::{WireDecode, WireError, WireReader};
use serde::{Deserialize, Serialize};

use crate::economy::citystats::{citystats_p10_update, school_age_children};
use crate::economy::income::IncomeSnapshot;
use crate::economy::jobtiers::{professional_enabled, JobTiers};
use crate::economy::labor::workforce_counts;
use crate::map::districts::{DistrictState, Districts};
use crate::souls::demography::{Demography, EduLevel};
use crate::Simulation;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cmp {
    AtLeast,
    AtMost,
    Between(u32, u32),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Metric {
    People,
    EmploymentShare,
    VacancyShareBasic,
    VacancyShareSkilled,
    SecondaryShare,
    MedianBurden,
    SchoolCoverageShare,
    SeatCoverageShare,
    DependencyRatio,
    DistrictsWithTaxDelta,
    VacancyShareProfessional,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GoalDef {
    pub id: u16,
    pub metric: Metric,
    pub cmp: Cmp,
    pub threshold: u32,
    pub streak_days: u16,
    pub min_denominator: u32,
}

impl GoalDef {
    pub(crate) const fn new(
        id: u16,
        metric: Metric,
        cmp: Cmp,
        threshold: u32,
        streak_days: u16,
        min_denominator: u32,
    ) -> Self {
        Self {
            id,
            metric,
            cmp,
            threshold,
            streak_days,
            min_denominator,
        }
    }
}

pub const GOAL_DEFS: [GoalDef; 12] = [
    GoalDef::new(1, Metric::People, Cmp::AtLeast, 1000, 1, 0),
    GoalDef::new(2, Metric::People, Cmp::AtLeast, 5000, 1, 0),
    GoalDef::new(3, Metric::EmploymentShare, Cmp::AtLeast, 900, 3, 50),
    GoalDef::new(4, Metric::VacancyShareBasic, Cmp::AtMost, 150, 3, 40),
    GoalDef::new(5, Metric::VacancyShareSkilled, Cmp::AtMost, 150, 3, 20),
    GoalDef::new(6, Metric::SecondaryShare, Cmp::AtLeast, 400, 3, 50),
    GoalDef::new(7, Metric::MedianBurden, Cmp::AtMost, 350, 3, 20),
    GoalDef::new(8, Metric::SchoolCoverageShare, Cmp::AtLeast, 700, 3, 20),
    GoalDef::new(9, Metric::SeatCoverageShare, Cmp::AtLeast, 700, 3, 20),
    GoalDef::new(
        10,
        Metric::DependencyRatio,
        Cmp::Between(300, 900),
        0,
        5,
        50,
    ),
    GoalDef::new(11, Metric::DistrictsWithTaxDelta, Cmp::AtLeast, 1, 1, 0),
    GoalDef::new(
        12,
        Metric::VacancyShareProfessional,
        Cmp::AtMost,
        150,
        3,
        20,
    ),
];

#[derive(Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Goals {
    pub done: BTreeSet<u16>,
    pub streak: BTreeMap<u16, u16>,
    pub samples_skipped: BTreeMap<u16, u32>,
    pub last_sample_day: Option<i64>,
}

/// The published aggregates one goal sample reads. A `None` input is unpublished.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct GoalInputs {
    pub people: u64,
    pub employed: u64,
    pub workforce: u64,
    /// Whether the tiered matcher publishes `slots`. A legacy city never does.
    pub jobs_indexed: bool,
    /// `(open, total)` slots for Basic, Skilled and Professional jobs.
    pub slots: [(u64, u64); 3],
    pub professional_enabled: bool,
    pub secondary: u64,
    pub agents: u64,
    pub median_burden: Option<u16>,
    pub burden_homes: u64,
    pub children: u64,
    pub coverage_share: Option<u16>,
    pub seat_coverage_share: Option<u16>,
    pub dependency_numerator: u64,
    pub districts_with_tax_delta: u64,
}

/// What a metric yields for one sample.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reading {
    /// The goal is not offered yet, so the sample changes nothing.
    NotListed,
    /// The denominator is too small or the input is unpublished.
    Skip,
    Value(u64),
}

impl GoalInputs {
    pub fn read(&self, goal: &GoalDef) -> Reading {
        let min = u64::from(goal.min_denominator);
        let ratio = |num: u64, den: u64| {
            if den < min || den == 0 {
                Reading::Skip
            } else {
                Reading::Value(num.saturating_mul(1000) / den)
            }
        };
        let share = |share: Option<u16>, den: u64| match share {
            Some(share) if den >= min => Reading::Value(u64::from(share)),
            _ => Reading::Skip,
        };
        let [basic, skilled, professional] = self.slots;
        let vacancy = |slots: (u64, u64)| {
            if self.jobs_indexed {
                ratio(slots.0, slots.1)
            } else {
                Reading::Skip
            }
        };
        match goal.metric {
            Metric::People => Reading::Value(self.people),
            Metric::EmploymentShare => ratio(self.employed, self.workforce),
            Metric::VacancyShareBasic => vacancy(basic),
            Metric::VacancyShareSkilled => vacancy(skilled),
            Metric::VacancyShareProfessional if !self.professional_enabled => Reading::NotListed,
            Metric::VacancyShareProfessional => vacancy(professional),
            Metric::SecondaryShare => ratio(self.secondary, self.agents),
            Metric::MedianBurden => share(self.median_burden, self.burden_homes),
            Metric::SchoolCoverageShare => share(self.coverage_share, self.children),
            Metric::SeatCoverageShare if self.seat_coverage_share.is_none() => Reading::NotListed,
            Metric::SeatCoverageShare => share(self.seat_coverage_share, self.children),
            Metric::DependencyRatio => ratio(self.dependency_numerator, self.workforce),
            Metric::DistrictsWithTaxDelta => Reading::Value(self.districts_with_tax_delta),
        }
    }
}

impl Cmp {
    pub fn passes(self, value: u64, threshold: u32) -> bool {
        match self {
            Self::AtLeast => value >= u64::from(threshold),
            Self::AtMost => value <= u64::from(threshold),
            Self::Between(lo, hi) => (u64::from(lo)..=u64::from(hi)).contains(&value),
        }
    }
}

/// Take the day's city sample, then the goal sample, once per life day. The
/// cursors are saved, so a backlog or a reload never samples a day twice.
pub fn sample_goals(sim: &Simulation, life_day: i64) {
    if sim
        .read::<Goals>()
        .last_sample_day
        .is_some_and(|last| last >= life_day)
    {
        return;
    }
    citystats_p10_update(sim, life_day);
    let inputs = collect_inputs(sim, life_day);
    sim.write::<Goals>().apply_sample(life_day, &inputs);
}

pub fn collect_inputs(sim: &Simulation, life_day: i64) -> GoalInputs {
    let city = sim.read::<CityStatsP10>().latest.unwrap_or_default();
    let demography = sim.read::<Demography>();
    let workforce = workforce_counts(sim);
    let (employed, pending) = (
        u64::from(workforce.employed),
        u64::from(workforce.pending_hires),
    );
    let workforce_agents = employed + pending + u64::from(workforce.unemployed);
    let mut slots = [(0, 0); 3];
    let jobs_indexed = {
        let tiers = sim.read::<JobTiers>();
        for (company, total) in &tiers.slots {
            let occupied = tiers.occupied.get(company).copied().unwrap_or_default();
            for tier in 0..3 {
                slots[tier].0 += u64::from(total[tier].saturating_sub(occupied[tier]));
                slots[tier].1 += u64::from(total[tier]);
            }
        }
        tiers.indexed
    };
    let income = sim.read::<IncomeSnapshot>();
    let burden_homes = income
        .by_building
        .values()
        .filter(|home| home.burden.is_some())
        .map(|home| u64::from(home.adults))
        .sum();
    let secondary = demography
        .lives
        .values()
        .filter(|life| life.edu >= EduLevel::Secondary)
        .count() as u64;
    let districts = sim.read::<Districts>();
    let districts_with_tax_delta = districts
        .defs
        .values()
        .filter(|district| {
            district.state == DistrictState::Active
                && district
                    .policy
                    .tax_delta_permille
                    .iter()
                    .any(|&delta| delta != 0)
        })
        .count() as u64;
    GoalInputs {
        people: city.people,
        employed,
        workforce: workforce_agents,
        jobs_indexed,
        slots,
        professional_enabled: professional_enabled(),
        secondary,
        agents: demography.lives.len() as u64,
        median_burden: income.median_burden,
        burden_homes,
        children: school_age_children(&demography, life_day),
        coverage_share: city.coverage_share,
        seat_coverage_share: city.seat_coverage_share,
        dependency_numerator: u64::from(city.dependents)
            + u64::from(city.wards)
            + u64::from(city.waiting),
        districts_with_tax_delta,
    }
}

pub(crate) const MIN_GOAL_ID_BYTES: usize = 1;
pub(crate) const MIN_GOAL_COUNTER_ENTRY_BYTES: usize = 2;

impl WireDecode for Goals {
    fn decode(r: &mut WireReader<'_>) -> Result<Self, WireError> {
        Ok(Self {
            done: r.set_entries(MIN_GOAL_ID_BYTES, WireReader::u16)?,
            streak: r.map_entries(MIN_GOAL_COUNTER_ENTRY_BYTES, |r| Ok((r.u16()?, r.u16()?)))?,
            samples_skipped: r
                .map_entries(MIN_GOAL_COUNTER_ENTRY_BYTES, |r| Ok((r.u16()?, r.u32()?)))?,
            last_sample_day: r.option(WireReader::i64)?,
        })
    }
}

impl Goals {
    /// Apply one daily sample. A day at or before the cursor is ignored, so a
    /// backlog or a reload never samples a day twice.
    pub fn apply_sample(&mut self, life_day: i64, inputs: &GoalInputs) {
        if self.last_sample_day.is_some_and(|last| last >= life_day) {
            return;
        }
        self.last_sample_day = Some(life_day);
        for goal in &GOAL_DEFS {
            if self.done.contains(&goal.id) {
                continue;
            }
            match inputs.read(goal) {
                Reading::NotListed => {}
                Reading::Skip => {
                    let skipped = self.samples_skipped.entry(goal.id).or_default();
                    *skipped = skipped.saturating_add(1);
                }
                Reading::Value(value) if goal.cmp.passes(value, goal.threshold) => {
                    let streak = self.streak.entry(goal.id).or_default();
                    *streak = streak.saturating_add(1);
                    if *streak >= goal.streak_days {
                        self.done.insert(goal.id);
                    }
                }
                Reading::Value(_) => {
                    self.streak.insert(goal.id, 0);
                }
            }
        }
    }

    pub(crate) fn validate(&self, day: i64) -> Result<(), String> {
        if self
            .last_sample_day
            .is_some_and(|sample| !(0..=day).contains(&sample))
            || self
                .done
                .iter()
                .chain(self.streak.keys())
                .chain(self.samples_skipped.keys())
                .any(|&id| !GOAL_DEFS.iter().any(|goal| goal.id == id))
        {
            return Err("invalid household goal id or sample date".into());
        }
        Ok(())
    }
}

pub const CITYSTATS_P10_HISTORY_DAYS: usize = 10;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct CityStatsP10Sample {
    pub life_day: i64,
    pub people: u64,
    pub dependents: u32,
    pub wards: u32,
    pub waiting: u32,
    pub orphans: u32,
    pub births: u32,
    pub deaths: u32,
    pub overcrowded_homes: u32,
    pub coverage_share: Option<u16>,
    pub seat_coverage_share: Option<u16>,
}

#[derive(Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct CityStatsP10 {
    pub latest: Option<CityStatsP10Sample>,
    /// Daily samples, oldest first.
    pub history: VecDeque<CityStatsP10Sample>,
}

impl WireDecode for CityStatsP10Sample {
    fn decode(r: &mut WireReader<'_>) -> Result<Self, WireError> {
        Ok(Self {
            life_day: r.i64()?,
            people: r.u64()?,
            dependents: r.u32()?,
            wards: r.u32()?,
            waiting: r.u32()?,
            orphans: r.u32()?,
            births: r.u32()?,
            deaths: r.u32()?,
            overcrowded_homes: r.u32()?,
            coverage_share: r.option(WireReader::u16)?,
            seat_coverage_share: r.option(WireReader::u16)?,
        })
    }
}

pub(crate) const MIN_CITY_SAMPLE_BYTES: usize = 11;

impl WireDecode for CityStatsP10 {
    fn decode(r: &mut WireReader<'_>) -> Result<Self, WireError> {
        let latest = r.option(CityStatsP10Sample::decode)?;
        let len = r.seq_len(MIN_CITY_SAMPLE_BYTES)?;
        if len > CITYSTATS_P10_HISTORY_DAYS {
            return Err(WireError::new(
                std::io::ErrorKind::InvalidData,
                "P10 city history exceeds its ring",
            ));
        }
        let mut history = VecDeque::with_capacity(len);
        for _ in 0..len {
            history.push_back(CityStatsP10Sample::decode(r)?);
        }
        Ok(Self { latest, history })
    }
}

impl CityStatsP10 {
    pub(crate) fn validate(&self, day: i64) -> Result<(), String> {
        let mut previous_day = None;
        for sample in self.history.iter().chain(&self.latest) {
            if !(0..=day).contains(&sample.life_day)
                || previous_day.is_some_and(|previous| previous > sample.life_day)
                || [sample.coverage_share, sample.seat_coverage_share]
                    .into_iter()
                    .flatten()
                    .any(|share| share > 1000)
            {
                return Err("invalid P10 city sample date or coverage share".into());
            }
            previous_day = Some(sample.life_day);
        }
        if self.history.len() > CITYSTATS_P10_HISTORY_DAYS {
            return Err("P10 city history exceeds its ring".into());
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::economy::population::PopulationScale;
    use crate::economy::Government;
    use crate::map::districts::{District, DistrictID, Policy};
    use crate::souls::demography::Demography;
    use crate::tests::TestCtx;
    use common::saveload::{Bincode, Encoder};

    const GOLDEN_PROGRESSION: &[u8] = &[0, 2, 1, 0, 1, 7, 1, 0, 3];

    fn goal(id: u16) -> GoalDef {
        *GOAL_DEFS.iter().find(|goal| goal.id == id).unwrap()
    }

    fn employment(employed: u64, workforce: u64) -> GoalInputs {
        GoalInputs {
            employed,
            workforce,
            ..GoalInputs::default()
        }
    }

    fn streak(goals: &Goals, id: u16) -> u16 {
        goals.streak.get(&id).copied().unwrap_or(0)
    }

    #[test]
    fn goal_metric_definitions() {
        let inputs = GoalInputs {
            people: 1234,
            employed: 90,
            workforce: 100,
            jobs_indexed: true,
            slots: [(15, 100), (2, 40), (2, 20)],
            professional_enabled: true,
            secondary: 40,
            agents: 100,
            median_burden: Some(300),
            burden_homes: 25,
            children: 30,
            coverage_share: Some(700),
            seat_coverage_share: Some(650),
            dependency_numerator: 30,
            districts_with_tax_delta: 2,
        };
        let expect = |id, value| assert_eq!(inputs.read(&goal(id)), Reading::Value(value), "{id}");
        expect(1, 1234);
        expect(3, 900);
        expect(4, 150);
        expect(5, 50);
        expect(6, 400);
        expect(7, 300);
        expect(8, 700);
        expect(9, 650);
        expect(10, 300);
        expect(11, 2);
        expect(12, 100);
    }

    #[test]
    fn cmp_thresholds_at_and_around_the_boundary() {
        for (cmp, threshold, value, pass) in [
            (Cmp::AtLeast, 900, 899, false),
            (Cmp::AtLeast, 900, 900, true),
            (Cmp::AtMost, 150, 150, true),
            (Cmp::AtMost, 150, 151, false),
            (Cmp::Between(300, 900), 0, 299, false),
            (Cmp::Between(300, 900), 0, 300, true),
            (Cmp::Between(300, 900), 0, 900, true),
            (Cmp::Between(300, 900), 0, 901, false),
        ] {
            assert_eq!(cmp.passes(value, threshold), pass, "{cmp:?} {value}");
        }
    }

    #[test]
    fn goal_threshold_streak_reset() {
        let mut goals = Goals::default();
        // Goal 3 needs 900 permille employment for three consecutive days.
        goals.apply_sample(0, &employment(90, 100));
        goals.apply_sample(1, &employment(90, 100));
        assert_eq!(streak(&goals, 3), 2);
        goals.apply_sample(2, &employment(89, 100));
        assert_eq!(streak(&goals, 3), 0);
        assert!(!goals.done.contains(&3));
        for day in 3..5 {
            goals.apply_sample(day, &employment(90, 100));
            assert!(!goals.done.contains(&3));
        }
        goals.apply_sample(5, &employment(90, 100));
        assert!(goals.done.contains(&3));
    }

    #[test]
    fn single_sample_goal_completes_at_once() {
        let mut goals = Goals::default();
        goals.apply_sample(
            0,
            &GoalInputs {
                people: 1000,
                ..GoalInputs::default()
            },
        );
        assert!(goals.done.contains(&1) && !goals.done.contains(&2));
    }

    #[test]
    fn zero_denominator_skips_sample() {
        let mut goals = Goals::default();
        goals.apply_sample(0, &employment(90, 100));
        goals.apply_sample(1, &employment(0, 0));
        // Below the 50-agent minimum: skipped, not failed.
        goals.apply_sample(2, &employment(0, 49));
        assert_eq!(streak(&goals, 3), 1);
        assert_eq!(goals.samples_skipped[&3], 2);
        goals.apply_sample(3, &employment(0, 50));
        assert_eq!(streak(&goals, 3), 0);
        assert_eq!(goals.samples_skipped[&3], 2);
    }

    #[test]
    fn unpublished_aggregate_skips() {
        let mut goals = Goals::default();
        let inputs = GoalInputs {
            burden_homes: 100,
            median_burden: None,
            ..GoalInputs::default()
        };
        goals.apply_sample(0, &inputs);
        assert_eq!(goals.samples_skipped[&7], 1);
        assert_eq!(streak(&goals, 7), 0);
        assert!(!goals.done.contains(&7));
    }

    #[test]
    fn goal_defs_are_frozen_at_the_recorded_baselines() {
        // Frozen by P10-A after `scenarios goal-baselines` recorded every metric on
        // three stock seeds at game day 30 and on the zones2 core fixture
        // (scenarios/baselines/p10_goal_baselines.json). Changing a row needs new baselines.
        use Cmp::*;
        use Metric::*;
        let frozen = [
            (1, People, AtLeast, 1000, 1, 0),
            (2, People, AtLeast, 5000, 1, 0),
            (3, EmploymentShare, AtLeast, 900, 3, 50),
            (4, VacancyShareBasic, AtMost, 150, 3, 40),
            (5, VacancyShareSkilled, AtMost, 150, 3, 20),
            (6, SecondaryShare, AtLeast, 400, 3, 50),
            (7, MedianBurden, AtMost, 350, 3, 20),
            (8, SchoolCoverageShare, AtLeast, 700, 3, 20),
            (9, SeatCoverageShare, AtLeast, 700, 3, 20),
            (10, DependencyRatio, Between(300, 900), 0, 5, 50),
            (11, DistrictsWithTaxDelta, AtLeast, 1, 1, 0),
            (12, VacancyShareProfessional, AtMost, 150, 3, 20),
        ];
        assert_eq!(
            GOAL_DEFS.map(|goal| (
                goal.id,
                goal.metric,
                goal.cmp,
                goal.threshold,
                goal.streak_days,
                goal.min_denominator
            )),
            frozen
        );
    }

    #[test]
    fn vacancy_goals_skip_until_the_matcher_publishes_slots() {
        let mut goals = Goals::default();
        // No open slots would pass every vacancy goal if a legacy city counted.
        let legacy = GoalInputs {
            slots: [(0, 100), (0, 40), (0, 20)],
            professional_enabled: true,
            ..GoalInputs::default()
        };
        goals.apply_sample(0, &legacy);
        for id in [4, 5, 12] {
            assert_eq!(goals.samples_skipped[&id], 1, "{id}");
            assert_eq!(streak(&goals, id), 0, "{id}");
        }
        goals.apply_sample(
            1,
            &GoalInputs {
                jobs_indexed: true,
                ..legacy
            },
        );
        for id in [4, 5, 12] {
            assert_eq!(goals.samples_skipped[&id], 1, "{id}");
            assert_eq!(streak(&goals, id), 1, "{id}");
        }
    }

    #[test]
    fn a_loaded_city_publishes_job_slots_before_its_first_goal_sample() {
        use crate::economy::jobtiers::migrate_filled_jobs;
        use crate::SnapshotRevision;

        let (ctx, _, company) = crate::map_dynamic::accounting_site(false);
        migrate_filled_jobs(&ctx.g);
        let planned = ctx.g.read::<JobTiers>().slots[&company];
        let bytes = ctx
            .g
            .encode_slot(SnapshotRevision::new(1))
            .unwrap()
            .into_snapshot_bytes();
        let loaded = Simulation::load_compressed_snapshot(&bytes, usize::MAX).unwrap();
        // Derived slots are not saved, yet nothing has ticked since the load.
        assert_eq!(loaded.read::<JobTiers>().slots[&company], planned);
        let inputs = collect_inputs(&loaded, 0);
        assert!(inputs.jobs_indexed);
        assert_eq!(
            inputs.slots.map(|(_, total)| total).into_iter().sum::<u64>(),
            planned.into_iter().map(u64::from).sum::<u64>()
        );
    }

    #[test]
    fn unlisted_goals_change_nothing() {
        let mut goals = Goals::default();
        goals.apply_sample(0, &GoalInputs::default());
        for id in [9, 12] {
            assert!(!goals.samples_skipped.contains_key(&id), "{id}");
            assert!(!goals.streak.contains_key(&id), "{id}");
        }
    }

    #[test]
    fn sample_cursor_ignores_days_already_sampled() {
        let mut goals = Goals::default();
        goals.apply_sample(5, &employment(90, 100));
        goals.apply_sample(5, &employment(90, 100));
        goals.apply_sample(4, &employment(90, 100));
        assert_eq!(streak(&goals, 3), 1);
        assert_eq!(goals.last_sample_day, Some(5));
        // A day skipped by a backlog is not replayed.
        goals.apply_sample(9, &employment(90, 100));
        assert_eq!(streak(&goals, 3), 2);
    }

    #[test]
    fn goals_advance_with_people_when_agents_are_equal() {
        let people =
            |ppa| Demography::default().people(100, PopulationScale::try_new(ppa).unwrap());
        let (x, y) = (people(1), people(8));
        assert_eq!(y, 8 * x);
        let shares = employment(90, 100);
        let reading = |people| GoalInputs { people, ..shares }.read(&goal(1));
        assert_eq!(reading(x), Reading::Value(100));
        assert_eq!(reading(y), Reading::Value(800));
        assert_eq!(
            GoalInputs {
                people: x,
                ..shares
            }
            .read(&goal(3)),
            GoalInputs {
                people: y,
                ..shares
            }
            .read(&goal(3)),
        );
    }

    #[test]
    fn goals_equal_people_different_agent_counts_complete_together() {
        let scaled = |agents: u64, ppa| {
            let people = Demography::default()
                .people(agents as usize, PopulationScale::try_new(ppa).unwrap());
            GoalInputs {
                people,
                employed: agents * 9 / 10,
                workforce: agents,
                secondary: agents / 2,
                agents,
                ..GoalInputs::default()
            }
        };
        let (x, y) = (scaled(800, 1), scaled(100, 8));
        assert_eq!((x.people, y.people), (800, 800));
        let people_goal = GoalDef::new(100, Metric::People, Cmp::AtLeast, 800, 1, 0);
        assert_eq!(x.read(&people_goal), y.read(&people_goal));
        let (mut a, mut b) = (Goals::default(), Goals::default());
        for day in 0..3 {
            a.apply_sample(day, &x);
            b.apply_sample(day, &y);
            assert_eq!(a.done, b.done, "day {day}");
        }
        // Shares are equal, so the share goals decide identically; the
        // 100-agent city sits below the 50-agent minimum for none of them.
        assert_eq!(a, b);
    }

    #[test]
    fn goal_eight_gate_counts_only_school_age_children() {
        use crate::souls::demography::{Cohort, CohortId, CohortStage, LIFE_YEAR_DAYS};
        let ctx = TestCtx::new_fast();
        let sim = &ctx.g;
        let day = 100;
        let ward = |born_life_day, n| Cohort {
            born_life_day,
            n,
            school_days: 0,
            edu: EduLevel::None,
            stage: CohortStage::Ward {
                since_slice: 0,
                expires_slice: u64::MAX,
                origin: Default::default(),
                last_pos: Default::default(),
            },
            come_of_age: None,
        };
        {
            let mut demography = sim.write::<Demography>();
            // 25 infants and one 7-year-old: 26 children, one of school age.
            demography.cohorts.insert(CohortId(0), ward(day, 25));
            demography
                .cohorts
                .insert(CohortId(1), ward(day - 7 * i64::from(LIFE_YEAR_DAYS), 1));
        }
        sample_goals(sim, day);
        assert_eq!(collect_inputs(sim, day).children, 1);
        let goals = sim.read::<Goals>();
        assert_eq!(goals.samples_skipped.get(&8), Some(&1));
        assert_eq!(streak(&goals, 8), 0);
    }

    #[test]
    fn existing_objectives_wire_layout_unchanged() {
        use crate::economy::progression::{ObjectiveId, ProgressionMode, ProgressionState};
        let state = ProgressionState {
            mode: ProgressionMode::Guided,
            highest_milestone: 2,
            claimed: [ObjectiveId::PositiveBalance].into(),
            last_processed_day: Some(7),
            streaks: [(ObjectiveId::PositiveBalance, 3)].into(),
        };
        let bytes = Bincode::encode(&state).unwrap();
        assert_eq!(bytes, GOLDEN_PROGRESSION, "{bytes:?}");
        let decoded: ProgressionState = Bincode::decode(&bytes).unwrap();
        assert_eq!(Bincode::encode(&decoded).unwrap(), bytes);
    }

    fn scaled_city(persons_per_agent: u16, agents: usize) -> Simulation {
        use crate::map::{LanePatternBuilder, ProjectFilter};
        use crate::map_dynamic::BuildingInfos;
        use crate::souls::residence::Residences;
        use crate::{tests::init_test_simulation, SimulationOptions};
        use geom::vec3;
        init_test_simulation();
        let mut sim = Simulation::new_with_options(SimulationOptions {
            terrain_size: 1,
            save_replay: false,
            persons_per_agent,
            ..SimulationOptions::LEGACY
        });
        let home = {
            let mut map = sim.map_mut();
            let a = map.project(vec3(100.0, 100.0, 0.0), 0.0, ProjectFilter::ALL);
            let b = map.project(vec3(440.0, 100.0, 0.0), 0.0, ProjectFilter::ALL);
            map.make_connection(a, b, None, &LanePatternBuilder::default().build());
            let lot = map.lots().values().next().unwrap().id;
            map.build_house(lot).unwrap()
        };
        sim.write::<BuildingInfos>().insert(home);
        crate::souls::residence::on_house_built(&sim, home);
        sim.write::<Residences>()
            .by_building
            .get_mut(&home)
            .unwrap()
            .capacity = agents as u32;
        sim.write::<Demography>().start_at(0);
        for _ in 0..agents {
            crate::souls::human::spawn_human(&mut sim, home).unwrap();
        }
        let mut demography = sim.write::<Demography>();
        for (index, life) in demography.lives.values_mut().enumerate() {
            life.born_life_day = -30 * i64::from(crate::souls::demography::LIFE_YEAR_DAYS);
            life.edu = if index % 2 == 0 {
                EduLevel::Secondary
            } else {
                EduLevel::None
            };
        }
        drop(demography);
        sim
    }

    #[test]
    fn goals_equal_people_two_simulated_fixtures_complete_together() {
        let (x, y) = (scaled_city(1, 800), scaled_city(8, 100));
        for day in 0..3 {
            sample_goals(&x, day);
            sample_goals(&y, day);
            let (a, b) = (collect_inputs(&x, day), collect_inputs(&y, day));
            assert_eq!((a.people, b.people), (800, 800));
            assert_eq!((a.agents, b.agents), (800, 100));
            assert_eq!(a.secondary * 8, b.secondary * 64);
            let people_goal = GoalDef::new(100, Metric::People, Cmp::AtLeast, 800, 1, 0);
            assert_eq!(a.read(&people_goal), b.read(&people_goal));
            for goal in &GOAL_DEFS {
                assert_eq!(a.read(goal), b.read(goal), "goal {} day {day}", goal.id);
            }
            assert_eq!(*x.read::<Goals>(), *y.read::<Goals>(), "day {day}");
        }
    }

    #[test]
    fn sampling_a_simulation_is_once_per_day_and_never_locks_tools() {
        let ctx = TestCtx::new_fast();
        let sim = &ctx.g;
        let progression =
            Bincode::encode(&*sim.read::<crate::economy::progression::ProgressionState>()).unwrap();
        let money = sim.read::<Government>().money;
        sample_goals(sim, 3);
        sample_goals(sim, 3);
        sample_goals(sim, 2);
        {
            let goals = sim.read::<Goals>();
            assert_eq!(goals.last_sample_day, Some(3));
            // No workforce yet: skipped exactly once.
            assert_eq!(goals.samples_skipped[&3], 1);
        }
        let city = sim.read::<CityStatsP10>();
        assert_eq!(city.latest.map(|sample| sample.life_day), Some(3));
        assert_eq!(city.history.len(), 1);
        drop(city);
        sample_goals(sim, 4);
        assert_eq!(sim.read::<CityStatsP10>().history.len(), 2);
        assert_eq!(sim.read::<Goals>().samples_skipped[&3], 2);
        // Goals hint only: progression and money are untouched.
        assert_eq!(
            Bincode::encode(&*sim.read::<crate::economy::progression::ProgressionState>()).unwrap(),
            progression
        );
        assert_eq!(sim.read::<Government>().money, money);
        sim.read::<Goals>().validate(4).unwrap();
        sim.read::<CityStatsP10>().validate(4).unwrap();
    }

    #[test]
    fn citystats_history_is_a_bounded_ring() {
        let ctx = TestCtx::new_fast();
        for day in 0..CITYSTATS_P10_HISTORY_DAYS as i64 + 3 {
            citystats_p10_update(&ctx.g, day);
        }
        let city = ctx.g.read::<CityStatsP10>();
        assert_eq!(city.history.len(), CITYSTATS_P10_HISTORY_DAYS);
        assert_eq!(city.history.front().unwrap().life_day, 3);
        assert_eq!(city.latest, city.history.back().copied());
    }

    #[test]
    fn district_tax_goal_requires_p10_5() {
        let ctx = TestCtx::new_fast();
        let sim = &ctx.g;
        sample_goals(sim, 0);
        assert!(!sim.read::<Goals>().done.contains(&11));
        let district = |state, delta| District {
            name: String::new(),
            color: 0,
            policy: Policy {
                tax_delta_permille: [0, delta, 0, 0],
                ..Policy::default()
            },
            state,
        };
        let mut districts = sim.write::<Districts>();
        districts
            .defs
            .insert(DistrictID(1), district(DistrictState::Removing, 20));
        districts
            .defs
            .insert(DistrictID(2), district(DistrictState::Active, 0));
        drop(districts);
        sample_goals(sim, 1);
        assert!(!sim.read::<Goals>().done.contains(&11));
        sim.write::<Districts>()
            .defs
            .insert(DistrictID(3), district(DistrictState::Active, -5));
        sample_goals(sim, 2);
        assert!(sim.read::<Goals>().done.contains(&11));
    }
}
