use std::collections::{BTreeMap, BTreeSet, VecDeque};

use common::saveload::{WireDecode, WireError, WireReader};
use serde::{Deserialize, Serialize};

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
    const fn new(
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

pub fn sample_goals(_sim: &Simulation, _life_day: i64) {}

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
