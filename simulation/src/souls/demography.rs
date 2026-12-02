use std::collections::{BTreeMap, BTreeSet};

use common::hash_u64;
use common::saveload::{WireDecode, WireError, WireReader};
use geom::Vec2;
use prototypes::{TICKS_PER_HOUR, TICKS_PER_MINUTE};
use serde::{Deserialize, Serialize};
use slotmapd::{Key, KeyData};

use crate::economy::{
    goals::{CityStatsP10, Goals},
    income::{DemandP10, IncomeSnapshot},
    jobtiers::{professional_enabled, JobTiers},
    population::PopulationScale,
    Budget,
};
use crate::map::{districts::Districts, BuildingID, Map};
use crate::{HumanEnt, HumanID, Simulation};

pub const LIFE_YEAR_DAYS: u32 = 3;
pub const TICKS_PER_SLICE: u64 = 10 * TICKS_PER_MINUTE;
pub const SLICES_PER_DAY: u64 = 144;
pub const BUCKETS: u64 = SLICES_PER_DAY;
pub const COME_OF_AGE_YEARS: i64 = 18;
pub const MAX_COHORT: u8 = 4;
pub const RETIRED: u8 = 1;
pub const RETIRE_PENDING: u8 = 2;
pub const RETIRE_GRACE_SLICES: u64 = SLICES_PER_DAY;

const RETIRE_AGE_YEARS: i64 = 65;
// Retirement is the furthest regular event scheduled ahead of its subject's
// current age. Use that life-year span to bound event and expiry dates.
const DATE_HORIZON: u64 = RETIRE_AGE_YEARS as u64 * LIFE_YEAR_DAYS as u64 * SLICES_PER_DAY;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum EduLevel {
    #[default]
    None = 0,
    Primary = 1,
    Secondary = 2,
    Tertiary = 3,
}

impl WireDecode for EduLevel {
    fn decode(r: &mut WireReader<'_>) -> Result<Self, WireError> {
        Ok([Self::None, Self::Primary, Self::Secondary, Self::Tertiary][r.enum_tag(4)? as usize])
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct CohortId(pub u64);

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct EventId(pub u64);

pub type EventKey = (u64, EventId);

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Life {
    pub born_life_day: i64,
    pub edu: EduLevel,
    pub adult_edu_days: u16,
    pub flags: u8,
    pub cohorts: [Option<CohortId>; 3],
    pub retire_event: Option<EventKey>,
    pub senior_event: Option<EventKey>,
    pub home_pos: Vec2,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum CohortStage {
    Dependent {
        parent: HumanID,
    },
    Ward {
        since_slice: u64,
        expires_slice: u64,
        origin: BuildingID,
        last_pos: Vec2,
    },
    Waiting {
        since_slice: u64,
        expires_slice: u64,
        origin: BuildingID,
        last_pos: Vec2,
        orphan: bool,
    },
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Cohort {
    pub born_life_day: i64,
    pub n: u8,
    pub school_days: u16,
    pub edu: EduLevel,
    pub stage: CohortStage,
    pub come_of_age: Option<EventKey>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum LifeEvent {
    ComeOfAge(CohortId),
    Retire(HumanID),
    SeniorCheck(HumanID),
}

/// Humans sort before cohorts, then each variant sorts by its ID.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum Member {
    Human(HumanID),
    Cohort(CohortId),
}

impl Member {
    pub fn bucket(self) -> u64 {
        hash_u64(self) % BUCKETS
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum SliceStage {
    #[default]
    Events = 0,
    Visits = 1,
    Flush = 2,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct DemoTotals {
    pub births: u64,
    pub deaths: u64,
    pub comeofage: u64,
    pub emigrated: u64,
    pub wards_emigrated: u64,
    pub retired: u64,
}

impl DemoTotals {
    fn counts(self) -> [u64; 6] {
        [
            self.births,
            self.deaths,
            self.comeofage,
            self.emigrated,
            self.wards_emigrated,
            self.retired,
        ]
    }
}

#[derive(Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct DemoLedger {
    /// Cumulative totals at the last update of each recorded life day.
    pub days: BTreeMap<i64, DemoTotals>,
}

#[derive(Debug, PartialEq, Serialize, Deserialize)]
pub struct Demography {
    pub origin_life_day: i64,
    pub lives: BTreeMap<HumanID, Life>,
    pub cohorts: BTreeMap<CohortId, Cohort>,
    pub due: BTreeMap<EventKey, LifeEvent>,
    pub next_event: u64,
    pub next_cohort: u64,
    /// All earlier slices are complete. A visit cursor records its last member.
    pub slice: u64,
    pub stage: SliceStage,
    pub cursor: Option<Member>,
    pub retiring: BTreeMap<HumanID, u64>,
    pub departures: BTreeSet<HumanID>,
    pub placement_cursor: Option<CohortId>,
    pub ledger: DemoLedger,
    #[serde(skip, default = "empty_buckets")]
    pub buckets: [BTreeSet<Member>; BUCKETS as usize],
    #[serde(skip)]
    pub expiry: BTreeSet<(u64, CohortId)>,
}

fn empty_buckets() -> [BTreeSet<Member>; BUCKETS as usize] {
    std::array::from_fn(|_| BTreeSet::new())
}

impl Default for Demography {
    fn default() -> Self {
        Self {
            origin_life_day: 0,
            lives: BTreeMap::new(),
            cohorts: BTreeMap::new(),
            due: BTreeMap::new(),
            next_event: 0,
            next_cohort: 0,
            slice: 0,
            stage: SliceStage::Events,
            cursor: None,
            retiring: BTreeMap::new(),
            departures: BTreeSet::new(),
            placement_cursor: None,
            ledger: DemoLedger::default(),
            buckets: empty_buckets(),
            expiry: BTreeSet::new(),
        }
    }
}

pub struct AdultSpec {
    pub born_life_day: i64,
    pub edu: EduLevel,
}

pub const fn life_day(slice: u64) -> i64 {
    (slice / SLICES_PER_DAY) as i64
}

fn age_years(born: i64, day: i64) -> Option<u32> {
    let days = u64::try_from(day.checked_sub(born)?).ok()?;
    (days / u64::from(LIFE_YEAR_DAYS)).try_into().ok()
}

fn birthday_slice(born_life_day: i64, years: i64) -> Option<u64> {
    let birthday = born_life_day.checked_add(years.checked_mul(i64::from(LIFE_YEAR_DAYS))?)?;
    birthday.checked_mul(SLICES_PER_DAY as i64)?.try_into().ok()
}

impl Demography {
    pub fn age_years(&self, id: HumanID, life_day: i64) -> Option<u32> {
        age_years(self.lives.get(&id)?.born_life_day, life_day)
    }

    pub fn people(&self, agents: usize, scale: PopulationScale) -> u64 {
        let agents = self.cohorts.values().fold(agents, |total, cohort| {
            total.saturating_add(usize::from(cohort.n))
        });
        scale.persons(agents)
    }
}

pub fn demography_update(_sim: &mut Simulation) {}

pub fn on_human_removed(_sim: &mut Simulation, _id: HumanID, _human: &HumanEnt) {}

pub fn mortality_multiplier(_id: HumanID) -> u16 {
    1000
}

// Slotmap serializes a key as (index: u32, version: u32). Reject encodings
// that would be normalized to a different key by KeyData::deserialize.
pub(crate) const MIN_SLOT_KEY_BYTES: usize = 2;

pub(crate) fn slot_key<K: Key>(r: &mut WireReader<'_>) -> Result<K, WireError> {
    let index = r.u32()?;
    let version = r.u32()?;
    if version % 2 == 0 || (index == u32::MAX && version != 1) {
        return Err(WireError::new(
            std::io::ErrorKind::InvalidData,
            "invalid slotmap key",
        ));
    }
    Ok(K::from(KeyData::from_ffi(
        u64::from(version) << 32 | u64::from(index),
    )))
}

fn event_key(r: &mut WireReader<'_>) -> Result<EventKey, WireError> {
    Ok((r.u64()?, EventId(r.u64()?)))
}

fn vec2(r: &mut WireReader<'_>) -> Result<Vec2, WireError> {
    // Vec2 packs x and y into the high and low halves of one varint.
    let bits = r.u64()?;
    Ok(Vec2::new(
        f32::from_bits((bits >> 32) as u32),
        f32::from_bits(bits as u32),
    ))
}

impl WireDecode for Life {
    fn decode(r: &mut WireReader<'_>) -> Result<Self, WireError> {
        Ok(Self {
            born_life_day: r.i64()?,
            edu: EduLevel::decode(r)?,
            adult_edu_days: r.u16()?,
            flags: r.u8()?,
            cohorts: [
                r.option(|r| Ok(CohortId(r.u64()?)))?,
                r.option(|r| Ok(CohortId(r.u64()?)))?,
                r.option(|r| Ok(CohortId(r.u64()?)))?,
            ],
            retire_event: r.option(event_key)?,
            senior_event: r.option(event_key)?,
            home_pos: vec2(r)?,
        })
    }
}

impl WireDecode for CohortStage {
    fn decode(r: &mut WireReader<'_>) -> Result<Self, WireError> {
        let tag = r.enum_tag(3)?;
        if tag == 0 {
            return Ok(Self::Dependent {
                parent: slot_key(r)?,
            });
        }

        let since_slice = r.u64()?;
        let expires_slice = r.u64()?;
        let origin = slot_key(r)?;
        let last_pos = vec2(r)?;
        if tag == 1 {
            Ok(Self::Ward {
                since_slice,
                expires_slice,
                origin,
                last_pos,
            })
        } else {
            Ok(Self::Waiting {
                since_slice,
                expires_slice,
                origin,
                last_pos,
                orphan: r.bool()?,
            })
        }
    }
}

impl WireDecode for Cohort {
    fn decode(r: &mut WireReader<'_>) -> Result<Self, WireError> {
        Ok(Self {
            born_life_day: r.i64()?,
            n: r.u8()?,
            school_days: r.u16()?,
            edu: EduLevel::decode(r)?,
            stage: CohortStage::decode(r)?,
            come_of_age: r.option(event_key)?,
        })
    }
}

impl WireDecode for LifeEvent {
    fn decode(r: &mut WireReader<'_>) -> Result<Self, WireError> {
        Ok(match r.enum_tag(3)? {
            0 => Self::ComeOfAge(CohortId(r.u64()?)),
            1 => Self::Retire(slot_key(r)?),
            _ => Self::SeniorCheck(slot_key(r)?),
        })
    }
}

impl WireDecode for Member {
    fn decode(r: &mut WireReader<'_>) -> Result<Self, WireError> {
        if r.enum_tag(2)? == 0 {
            Ok(Self::Human(slot_key(r)?))
        } else {
            Ok(Self::Cohort(CohortId(r.u64()?)))
        }
    }
}

impl WireDecode for DemoTotals {
    fn decode(r: &mut WireReader<'_>) -> Result<Self, WireError> {
        Ok(Self {
            births: r.u64()?,
            deaths: r.u64()?,
            comeofage: r.u64()?,
            emigrated: r.u64()?,
            wards_emigrated: r.u64()?,
            retired: r.u64()?,
        })
    }
}

pub(crate) const MIN_LIFE_ENTRY_BYTES: usize = MIN_SLOT_KEY_BYTES + 10;
pub(crate) const MIN_COHORT_ENTRY_BYTES: usize = 9;
pub(crate) const MIN_EVENT_ENTRY_BYTES: usize = 4;
pub(crate) const MIN_RETIRING_ENTRY_BYTES: usize = MIN_SLOT_KEY_BYTES + 1;
pub(crate) const MIN_LEDGER_ENTRY_BYTES: usize = 7;

impl WireDecode for Demography {
    fn decode(r: &mut WireReader<'_>) -> Result<Self, WireError> {
        Ok(Self {
            origin_life_day: r.i64()?,
            lives: r.map_entries(MIN_LIFE_ENTRY_BYTES, |r| {
                Ok((slot_key(r)?, Life::decode(r)?))
            })?,
            cohorts: r.map_entries(MIN_COHORT_ENTRY_BYTES, |r| {
                Ok((CohortId(r.u64()?), Cohort::decode(r)?))
            })?,
            due: r.map_entries(MIN_EVENT_ENTRY_BYTES, |r| {
                Ok((event_key(r)?, LifeEvent::decode(r)?))
            })?,
            next_event: r.u64()?,
            next_cohort: r.u64()?,
            slice: r.u64()?,
            stage: [SliceStage::Events, SliceStage::Visits, SliceStage::Flush]
                [r.enum_tag(3)? as usize],
            cursor: r.option(Member::decode)?,
            retiring: r.map_entries(MIN_RETIRING_ENTRY_BYTES, |r| Ok((slot_key(r)?, r.u64()?)))?,
            departures: r.set_entries(MIN_SLOT_KEY_BYTES, slot_key)?,
            placement_cursor: r.option(|r| Ok(CohortId(r.u64()?)))?,
            ledger: DemoLedger {
                days: r.map_entries(MIN_LEDGER_ENTRY_BYTES, |r| {
                    Ok((r.i64()?, DemoTotals::decode(r)?))
                })?,
            },
            buckets: empty_buckets(),
            expiry: BTreeSet::new(),
        })
    }
}

/// Validate decoded resources before rebuilding their derived indexes.
pub fn validate_households(sim: &Simulation) -> Result<(), String> {
    let elapsed = sim.read::<Budget>().elapsed_ticks(sim.resources.tick());
    let target = elapsed / TICKS_PER_SLICE;
    let demography = sim.read::<Demography>();
    let map = sim.map();
    demography.validate(sim, &map, target)?;
    sim.read::<JobTiers>().validate(sim, &demography)?;
    sim.read::<Districts>().validate(&map)?;
    sim.read::<Goals>().validate(life_day(target))?;
    sim.read::<CityStatsP10>().validate(life_day(target))?;
    sim.read::<DemandP10>().validate()?;
    sim.read::<IncomeSnapshot>()
        .validate(sim, &map, elapsed / TICKS_PER_HOUR)
}

impl Demography {
    fn validate(&self, sim: &Simulation, map: &Map, target: u64) -> Result<(), String> {
        let day = life_day(target);
        if !(0..=day).contains(&self.origin_life_day) || self.slice > target + 1 {
            return Err("demography clock is outside elapsed time".into());
        }
        if self.cursor.is_some_and(|member| {
            self.stage != SliceStage::Visits
                || self.slice > target
                || member.bucket() != self.slice % BUCKETS
                || match member {
                    Member::Human(id) => id.is_null() || id.data().as_ffi() as u32 == 0,
                    Member::Cohort(id) => id.0 >= self.next_cohort,
                }
        }) || self
            .placement_cursor
            .is_some_and(|id| id.0 >= self.next_cohort)
            || (self.slice > target && self.stage != SliceStage::Events)
        {
            return Err("invalid demography continuation".into());
        }

        let humans = &sim.world().humans;
        if self.lives.len() != humans.len() || self.lives.keys().any(|&id| !humans.contains_key(id))
        {
            return Err("life records differ from live humans".into());
        }
        for (&id, life) in &self.lives {
            self.validate_life(id, life, day)?;
        }
        if self
            .departures
            .iter()
            .any(|id| !self.lives.contains_key(id))
        {
            return Err("departure names a missing human".into());
        }
        if self.retiring.iter().any(|(id, deadline)| {
            self.lives
                .get(id)
                .is_none_or(|life| life.flags & RETIRE_PENDING == 0)
                || *deadline > target.saturating_add(RETIRE_GRACE_SLICES)
        }) {
            return Err("invalid retirement deadline or pending flag".into());
        }

        let latest_due_slice = target.saturating_add(DATE_HORIZON);
        for (&id, cohort) in &self.cohorts {
            self.validate_cohort(id, cohort, map, day, latest_due_slice)?;
        }
        self.validate_events(latest_due_slice)?;
        self.validate_ledger(day)
    }

    fn validate_life(&self, id: HumanID, life: &Life, day: i64) -> Result<(), String> {
        if !life.home_pos.is_finite()
            || age_years(life.born_life_day, day).is_none_or(|age| age < COME_OF_AGE_YEARS as u32)
        {
            return Err(format!("invalid life date or home position for {id:?}"));
        }
        if !matches!(life.flags, 0 | RETIRED | RETIRE_PENDING)
            || (life.flags == RETIRE_PENDING) != self.retiring.contains_key(&id)
        {
            return Err(format!("invalid retirement flags for {id:?}"));
        }
        for (index, &cohort) in life.cohorts.iter().enumerate() {
            if let Some(cohort) = cohort {
                if life.cohorts[..index].contains(&Some(cohort))
                    || !self.cohorts.get(&cohort).is_some_and(|record| {
                        matches!(record.stage, CohortStage::Dependent { parent } if parent == id)
                    })
                {
                    return Err(format!("invalid dependent cohort for {id:?}"));
                }
            }
        }
        for (key, event) in [
            (life.retire_event, LifeEvent::Retire(id)),
            (life.senior_event, LifeEvent::SeniorCheck(id)),
        ] {
            if key.is_some_and(|key| {
                key.1 .0 >= self.next_event || self.due.get(&key) != Some(&event)
            }) {
                return Err(format!("invalid event reference for {id:?}"));
            }
        }
        if let Some((due_slice, _)) = life.retire_event {
            if birthday_slice(life.born_life_day, RETIRE_AGE_YEARS) != Some(due_slice) {
                return Err(format!("invalid retirement event date for {id:?}"));
            }
        }
        Ok(())
    }

    fn validate_cohort(
        &self,
        id: CohortId,
        cohort: &Cohort,
        map: &Map,
        day: i64,
        latest_due_slice: u64,
    ) -> Result<(), String> {
        if id.0 >= self.next_cohort
            || !(1..=MAX_COHORT).contains(&cohort.n)
            || age_years(cohort.born_life_day, day).is_none()
        {
            return Err(format!(
                "invalid cohort counter, size, or birth date for {id:?}"
            ));
        }
        match cohort.stage {
            CohortStage::Dependent { parent } => {
                if !self
                    .lives
                    .get(&parent)
                    .is_some_and(|life| life.cohorts.contains(&Some(id)))
                {
                    return Err(format!("dependent cohort {id:?} has no reciprocal parent"));
                }
            }
            CohortStage::Ward {
                since_slice,
                expires_slice,
                last_pos,
                ..
            }
            | CohortStage::Waiting {
                since_slice,
                expires_slice,
                last_pos,
                ..
            } => {
                let (width, height) = map.environment().size();
                if !last_pos.is_finite()
                    || (width != 0 && height != 0 && !map.environment().bounds().contains(last_pos))
                    || since_slice > self.slice
                    || expires_slice <= since_slice
                {
                    return Err(format!("invalid cohort position or stage dates for {id:?}"));
                }
                if expires_slice > latest_due_slice {
                    return Err(format!("invalid cohort expiry date for {id:?}"));
                }
                if self.past_events_stage(expires_slice) {
                    return Err(format!("cohort expiry is past its processing stage for {id:?}"));
                }
                let age = age_years(cohort.born_life_day, life_day(since_slice))
                    .ok_or_else(|| format!("invalid age at cohort transition for {id:?}"))?;
                let waiting = matches!(cohort.stage, CohortStage::Waiting { .. });
                if waiting != (age >= COME_OF_AGE_YEARS as u32) {
                    return Err(format!("invalid stage for cohort age for {id:?}"));
                }
            }
        }

        if matches!(cohort.stage, CohortStage::Waiting { .. }) {
            if cohort.come_of_age.is_some() {
                return Err(format!("waiting cohort {id:?} has a ComeOfAge event"));
            }
            if cohort.edu == EduLevel::Tertiary && !professional_enabled() {
                return Err(format!("waiting cohort {id:?} has unavailable education"));
            }
        } else {
            let Some(key) = cohort.come_of_age else {
                return Err(format!("cohort {id:?} has no ComeOfAge event"));
            };
            if key.1 .0 >= self.next_event
                || self.due.get(&key) != Some(&LifeEvent::ComeOfAge(id))
                || birthday_slice(cohort.born_life_day, COME_OF_AGE_YEARS) != Some(key.0)
                || cohort.edu != EduLevel::None
                || key.0 < self.slice
            {
                return Err(format!("invalid ComeOfAge event for cohort {id:?}"));
            }
        }
        Ok(())
    }

    fn past_events_stage(&self, due_slice: u64) -> bool {
        due_slice <= self.slice && self.stage != SliceStage::Events
    }

    fn validate_events(&self, latest_due_slice: u64) -> Result<(), String> {
        let mut ids = BTreeSet::new();
        for (&key, &event) in &self.due {
            let (due_slice, id) = key;
            if id.0 >= self.next_event || !ids.insert(id) || due_slice > latest_due_slice {
                return Err(format!(
                    "invalid or repeated event identifier or date for {key:?}"
                ));
            }
            if self.past_events_stage(due_slice) {
                return Err(format!("event is past its processing stage: {key:?}"));
            }
            let reciprocal = match event {
                LifeEvent::ComeOfAge(cohort) => {
                    self.cohorts.get(&cohort).and_then(|c| c.come_of_age)
                }
                LifeEvent::Retire(human) => {
                    self.lives.get(&human).and_then(|life| life.retire_event)
                }
                LifeEvent::SeniorCheck(human) => {
                    self.lives.get(&human).and_then(|life| life.senior_event)
                }
            };
            if reciprocal != Some(key) {
                return Err(format!("event {key:?} has no reciprocal subject"));
            }
        }
        Ok(())
    }

    fn validate_ledger(&self, day: i64) -> Result<(), String> {
        let mut previous = DemoTotals::default().counts();
        for (&recorded, totals) in &self.ledger.days {
            let current = totals.counts();
            if !(self.origin_life_day..=day).contains(&recorded)
                || current
                    .iter()
                    .zip(previous)
                    .any(|(&now, before)| now < before)
            {
                return Err("nonmonotone or out-of-range demography ledger".into());
            }
            previous = current;
        }
        Ok(())
    }
}
