use std::collections::{BTreeMap, BTreeSet};
use std::ops::Bound::{Excluded, Unbounded};

use common::hash_u64;
use common::saveload::{Bincode, Encoder, WireDecode, WireError, WireReader};
use geom::Vec2;
use prototypes::{TICKS_PER_HOUR, TICKS_PER_MINUTE};
use serde::{Deserialize, Serialize};
use slotmapd::{Key, KeyData};

use crate::economy::balance::periodic_tick;
use crate::economy::{
    goals::{sample_goals, CityStatsP10, Goals},
    income::{DemandP10, IncomeSnapshot},
    jobtiers::{professional_enabled, JobTiers},
    population::PopulationScale,
    Budget,
};
use crate::map::{districts::Districts, BuildingID, Map};
use crate::map_dynamic::{
    has_home_cell_near, home_search_cell, BuildingInfos, HomeCell, HomeSearchCursor,
};
use crate::souls::education::{self, EduTier};
use crate::souls::human::spawn_adult;
use crate::souls::lifecycle;
use crate::souls::residence::Residences;
#[cfg(test)]
use crate::utils::scheduler::drain_commands;
#[cfg(test)]
use crate::ParCommandBuffer;
use crate::{HumanEnt, HumanID, Simulation, SimulationOptions, SlotBuffer, SoulID};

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
const SENIOR_AGE_YEARS: i64 = 75;
// A new adult needs a senior check and, before retirement age, a retirement
// event. The saved counter is the next unused ID and must advance past both.
const MAX_ADULT_EVENTS: u64 = 2;
const DEMOGRAPHY_RUN_TICKS: u64 = 10;
const VISIT_BUDGET: usize = 64;
const EVENT_BUDGET: usize = 32;
const EXPIRY_BUDGET: usize = 32;
const RETIRING_BUDGET: usize = 16;
const FLUSH_BATCH: usize = 256;
const PLACEMENT_ATTEMPTS: usize = 16;
const PLACEMENT_INSPECT: usize = 256;
const WARD_MAX_DAYS: i64 = 6 * LIFE_YEAR_DAYS as i64;
const EMIGRATE_DAYS: i64 = LIFE_YEAR_DAYS as i64;

// Initial per-agent rates for the balance fixtures, expressed in permille.
const BIRTH_PER_DAY: u32 = 25;
const MORTALITY_PER_YEAR: [(u32, u32); 6] = [
    (29, 0),
    (49, 2),
    (64, 8),
    (74, 25),
    (84, 70),
    (u32::MAX, 180),
];
const SENIOR_CHECK_PER_YEAR: u32 = 25;
const BIRTH: u64 = 1;
const DEATH: u64 = 2;
const SENIOR_DEATH: u64 = 3;
const IMMIGRANT_AGE: u64 = 4;
const IMMIGRANT_EDU: u64 = 5;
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
    /// The retirement sweep at the end of Events.
    Retirements = 3,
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
    /// All earlier slices are complete. The cursor records the last visit or retirement check.
    pub slice: u64,
    pub stage: SliceStage,
    pub cursor: Option<Member>,
    pub retiring: BTreeMap<HumanID, u64>,
    pub departures: BTreeSet<HumanID>,
    pub placement_cursor: Option<CohortId>,
    pub ledger: DemoLedger,
    /// Saved after the original fields so earlier P10 checkpoints can still load.
    pub(crate) home_searches: BTreeMap<CohortId, HomeSearchCursor>,
    #[serde(skip, default = "empty_buckets")]
    pub buckets: [BTreeSet<Member>; BUCKETS as usize],
    #[serde(skip)]
    pub expiry: BTreeSet<(u64, CohortId)>,
    #[serde(skip)]
    pub waiting: BTreeSet<CohortId>,
    #[serde(skip)]
    pub(crate) waiting_cells: BTreeMap<HomeCell, usize>,
    #[serde(skip)]
    pub indexes_ready: bool,
    #[serde(skip)]
    pub stale_events: u64,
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
            home_searches: BTreeMap::new(),
            buckets: empty_buckets(),
            expiry: BTreeSet::new(),
            waiting: BTreeSet::new(),
            waiting_cells: BTreeMap::new(),
            indexes_ready: false,
            stale_events: 0,
        }
    }
}

#[derive(Clone, Copy)]
pub struct AdultSpec {
    pub born_life_day: i64,
    pub edu: EduLevel,
}

pub(super) struct AdultEventIds {
    retire: Option<EventId>,
    senior: EventId,
}

pub const fn life_day(slice: u64) -> i64 {
    (slice / SLICES_PER_DAY) as i64
}

pub(super) fn age_years(born: i64, day: i64) -> Option<u32> {
    let days = u64::try_from(day.checked_sub(born)?).ok()?;
    (days / u64::from(LIFE_YEAR_DAYS)).try_into().ok()
}

fn adult_event_count(born_life_day: Option<i64>, day: i64) -> u64 {
    // An immigrant's birth date depends on their human ID. All immigrants are
    // below retirement age, so their reservation always includes both events.
    if born_life_day
        .and_then(|born| age_years(born, day))
        .is_some_and(|age| age >= RETIRE_AGE_YEARS as u32)
    {
        1
    } else {
        MAX_ADULT_EVENTS
    }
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

    pub fn is_active(&self) -> bool {
        !self.ledger.days.is_empty()
    }

    /// Start tracking from this elapsed time. Activation and migration call this
    /// before registering the city's adults.
    pub fn start_at(&mut self, elapsed_ticks: u64) {
        if self.is_active() {
            return;
        }
        self.slice = elapsed_ticks / TICKS_PER_SLICE;
        self.origin_life_day = life_day(self.slice);
        self.ledger
            .days
            .insert(self.origin_life_day, DemoTotals::default());
    }

    /// Rebuild the derived indexes from a validated checkpoint.
    pub fn rebuild_indexes(&mut self) {
        self.buckets = empty_buckets();
        self.expiry.clear();
        self.waiting.clear();
        self.waiting_cells.clear();
        for &id in self.lives.keys() {
            let member = Member::Human(id);
            self.buckets[member.bucket() as usize].insert(member);
        }
        for (&id, cohort) in &self.cohorts {
            if let Some(expires_slice) = cohort.stage.expires_at() {
                self.expiry.insert((expires_slice, id));
            }
            if let CohortStage::Waiting { last_pos, .. } = cohort.stage {
                self.waiting.insert(id);
                *self
                    .waiting_cells
                    .entry(home_search_cell(last_pos))
                    .or_default() += 1;
            } else {
                let member = Member::Cohort(id);
                self.buckets[member.bucket() as usize].insert(member);
            }
        }
        self.indexes_ready = true;
    }

    pub(crate) fn graduate_has_priority(&self, pos: Vec2) -> bool {
        has_home_cell_near(&self.waiting_cells, pos)
    }

    fn ensure_indexes(&mut self) {
        if !self.indexes_ready {
            self.rebuild_indexes();
        }
    }

    pub(super) fn reserve_adult_events(
        &mut self,
        spec: Option<AdultSpec>,
        day: i64,
    ) -> Option<AdultEventIds> {
        let count = adult_event_count(spec.map(|spec| spec.born_life_day), day);
        let first = self.reserve_events(count)?;
        Some(AdultEventIds {
            retire: (count == MAX_ADULT_EVENTS).then_some(first),
            senior: EventId(self.next_event - 1),
        })
    }

    pub(super) fn register_adult(
        &mut self,
        id: HumanID,
        spec: AdultSpec,
        home_pos: Vec2,
        day: i64,
        events: AdultEventIds,
    ) {
        self.ensure_indexes();
        let age = age_years(spec.born_life_day, day).expect("valid adult birth date");
        let retire_event = events.retire.map(|event_id| {
            let due = birthday_slice(spec.born_life_day, RETIRE_AGE_YEARS)
                .expect("valid retirement date");
            let key = (due, event_id);
            self.due.insert(key, LifeEvent::Retire(id));
            key
        });

        let senior_age = SENIOR_AGE_YEARS.max(i64::from(age) + 1);
        let senior_due =
            birthday_slice(spec.born_life_day, senior_age).expect("valid senior check date");
        let senior_event = (senior_due, events.senior);
        self.due.insert(senior_event, LifeEvent::SeniorCheck(id));
        let member = Member::Human(id);
        self.buckets[member.bucket() as usize].insert(member);
        self.lives.insert(
            id,
            Life {
                born_life_day: spec.born_life_day,
                edu: spec.edu,
                adult_edu_days: 0,
                flags: if retire_event.is_none() { RETIRED } else { 0 },
                cohorts: [None; 3],
                retire_event,
                senior_event: Some(senior_event),
                home_pos,
            },
        );
    }

    pub(crate) fn refresh_home(&mut self, id: HumanID, home_pos: Vec2) {
        if let Some(life) = self.lives.get_mut(&id) {
            life.home_pos = home_pos;
        }
    }

    fn reserve_events(&mut self, count: u64) -> Option<EventId> {
        let first = EventId(self.next_event);
        self.next_event = self.next_event.checked_add(count)?;
        Some(first)
    }

    fn schedule(&mut self, due_slice: u64, event: LifeEvent) -> Option<EventKey> {
        let key = (due_slice, self.reserve_events(1)?);
        self.due.insert(key, event);
        Some(key)
    }

    fn record_birth(&mut self, parent: HumanID, day: i64) {
        let Some(life) = self.lives.get(&parent) else {
            return;
        };
        let newest = life.cohorts.iter().flatten().max().copied();
        if let Some(cohort) = newest
            .and_then(|id| self.cohorts.get_mut(&id))
            .filter(|cohort| cohort.born_life_day == day)
        {
            if cohort.n < MAX_COHORT {
                cohort.n += 1;
                self.ledger.record(day, |totals| totals.births += 1);
            }
            return;
        }

        let Some(slot) = life.cohorts.iter().position(Option::is_none) else {
            return;
        };
        let cohort = CohortId(self.next_cohort);
        let Some(next_cohort) = self.next_cohort.checked_add(1) else {
            return;
        };
        let due = birthday_slice(day, COME_OF_AGE_YEARS).expect("valid graduation date");
        let Some(come_of_age) = self.schedule(due, LifeEvent::ComeOfAge(cohort)) else {
            return;
        };
        self.next_cohort = next_cohort;
        self.lives
            .get_mut(&parent)
            .expect("parent with life record")
            .cohorts[slot] = Some(cohort);
        self.cohorts.insert(
            cohort,
            Cohort {
                born_life_day: day,
                n: 1,
                school_days: 0,
                edu: EduLevel::None,
                stage: CohortStage::Dependent { parent },
                come_of_age: Some(come_of_age),
            },
        );
        let member = Member::Cohort(cohort);
        self.buckets[member.bucket() as usize].insert(member);
        self.ledger.record(day, |totals| totals.births += 1);
    }

    fn retire_cohort(&mut self, id: CohortId) {
        let Some(cohort) = self.cohorts.remove(&id) else {
            return;
        };
        if let Some(key) = cohort.come_of_age {
            self.due.remove(&key);
        }
        if let Some(expires_slice) = cohort.stage.expires_at() {
            self.expiry.remove(&(expires_slice, id));
        }
        if let CohortStage::Dependent { parent } = cohort.stage {
            self.unlink_dependent(parent, id);
        }
        let member = Member::Cohort(id);
        self.buckets[member.bucket() as usize].remove(&member);
        if let CohortStage::Waiting { last_pos, .. } = cohort.stage {
            self.waiting.remove(&id);
            self.home_searches.remove(&id);
            let cell = home_search_cell(last_pos);
            let waiting = self
                .waiting_cells
                .get_mut(&cell)
                .expect("waiting cohort cell");
            *waiting -= 1;
            if *waiting == 0 {
                self.waiting_cells.remove(&cell);
            }
        }
    }

    fn unlink_dependent(&mut self, parent: HumanID, id: CohortId) {
        if let Some(life) = self.lives.get_mut(&parent) {
            for slot in &mut life.cohorts {
                if *slot == Some(id) {
                    *slot = None;
                }
            }
        }
    }

    fn graduate(&mut self, sim: &Simulation, id: CohortId) {
        let Some(cohort) = self.cohorts.get(&id) else {
            self.stale_events += 1;
            return;
        };
        let (origin, last_pos, orphan) = match cohort.stage {
            CohortStage::Dependent { parent } => {
                let (Some(human), Some(life)) = (sim.get(parent), self.lives.get(&parent)) else {
                    self.stale_events += 1;
                    self.retire_cohort(id);
                    return;
                };
                (human.home.house, life.home_pos, false)
            }
            CohortStage::Ward {
                origin,
                last_pos,
                expires_slice,
                ..
            } => {
                self.expiry.remove(&(expires_slice, id));
                (origin, last_pos, true)
            }
            CohortStage::Waiting { .. } => {
                self.stale_events += 1;
                return;
            }
        };
        if let CohortStage::Dependent { parent } = cohort.stage {
            self.unlink_dependent(parent, id);
        }

        // Building upgrades preserve the door position. Keep the search
        // centered here even if the cohort's origin is later demolished.
        let last_pos = sim
            .map()
            .get(origin)
            .map_or(last_pos, |home| home.door_pos.xy());
        let expires_slice = expiry_slice(self.slice, EMIGRATE_DAYS);
        let cohort = self.cohorts.get_mut(&id).expect("graduating cohort");
        cohort.edu = education::graduation_level(cohort.school_days);
        cohort.stage = CohortStage::Waiting {
            since_slice: self.slice,
            expires_slice,
            origin,
            last_pos,
            orphan,
        };
        cohort.come_of_age = None;
        self.expiry.insert((expires_slice, id));
        self.waiting.insert(id);
        *self
            .waiting_cells
            .entry(home_search_cell(last_pos))
            .or_default() += 1;
        let member = Member::Cohort(id);
        self.buckets[member.bucket() as usize].remove(&member);
        let n = u64::from(cohort.n);
        self.ledger
            .record(life_day(self.slice), |totals| totals.comeofage += n);
    }

    fn expire(&mut self, id: CohortId) {
        let cohort = &self.cohorts[&id];
        let n = u64::from(cohort.n);
        let ward = matches!(cohort.stage, CohortStage::Ward { .. });
        self.ledger.record(life_day(self.slice), |totals| {
            if ward {
                totals.wards_emigrated += n;
            } else {
                totals.emigrated += n;
            }
        });
        self.retire_cohort(id);
    }

    fn visit(&mut self, sim: &Simulation, member: Member, seed: u64) {
        let day = life_day(self.slice);
        match member {
            Member::Human(id) => {
                let Some(age) = self.age_years(id, day) else {
                    return;
                };
                if self.departures.contains(&id) {
                    return;
                }
                let hazard = MORTALITY_PER_YEAR
                    .iter()
                    .find(|&&(through_age, _)| age <= through_age)
                    .map_or(0, |&(_, hazard)| hazard);
                if mortality_roll(seed, day, id, DEATH, hazard, LIFE_YEAR_DAYS) {
                    self.departures.insert(id);
                    return;
                }
                if (20..=40).contains(&age)
                    && roll(seed, day, id.data().as_ffi(), BIRTH, BIRTH_PER_DAY, 1000)
                    && can_house_birth(sim, self, id)
                {
                    self.record_birth(id, day);
                }
                if let Some(life) = self
                    .lives
                    .get_mut(&id)
                    .filter(|life| life.edu == EduLevel::Primary)
                {
                    let covered = sim.get(id).is_some_and(|human| {
                        education::education_access(sim, human.home.house, EduTier::Secondary).covered
                    });
                    education::adult_daily(life, covered);
                    if life.edu == EduLevel::Secondary {
                        crate::economy::labor::on_education_changed(&sim.resources, id, life.edu);
                    }
                }
            }
            Member::Cohort(id) => {
                let cohort = self.cohorts.get_mut(&id).expect("cohort in visit bucket");
                let Some(age) = age_years(cohort.born_life_day, day) else {
                    return;
                };
                if age < 6 {
                    return;
                }
                let home = match cohort.stage {
                    CohortStage::Dependent { parent } => sim.get(parent).map(|h| h.home.house),
                    CohortStage::Ward { origin, .. } => Some(origin),
                    CohortStage::Waiting { .. } => unreachable!("waiting cohort in visit bucket"),
                };
                let tier = if age < 12 {
                    EduTier::Primary
                } else {
                    EduTier::Secondary
                };
                let covered = home.is_some_and(|home| {
                    sim.map().get(home).is_some()
                        && education::education_access(sim, home, tier).covered
                });
                education::cohort_daily(cohort, covered);
            }
        }
    }
}

impl CohortStage {
    fn expires_at(&self) -> Option<u64> {
        match *self {
            Self::Waiting { expires_slice, .. } | Self::Ward { expires_slice, .. } => {
                Some(expires_slice)
            }
            Self::Dependent { .. } => None,
        }
    }
}

impl DemoLedger {
    fn record(&mut self, day: i64, update: impl FnOnce(&mut DemoTotals)) {
        let latest = self
            .days
            .last_key_value()
            .map_or_else(DemoTotals::default, |(_, totals)| *totals);
        update(self.days.entry(day).or_insert(latest));
    }
}

fn expiry_slice(slice: u64, days: i64) -> u64 {
    i64::try_from(slice)
        .ok()
        .and_then(|slice| slice.checked_add(days.checked_mul(SLICES_PER_DAY as i64)?))
        .and_then(|expiry| expiry.try_into().ok())
        .expect("valid cohort expiry date")
}

fn splitmix64(value: u64) -> u64 {
    let value = value.wrapping_add(0x9E3779B97F4A7C15);
    let value = (value ^ (value >> 30)).wrapping_mul(0xBF58476D1CE4E5B9);
    let value = (value ^ (value >> 27)).wrapping_mul(0x94D049BB133111EB);
    value ^ (value >> 31)
}

fn keyed_roll(seed: u64, day: i64, id: u64, purpose: u64) -> u64 {
    splitmix64(splitmix64(seed ^ day as u64) ^ splitmix64(id) ^ purpose)
}

fn roll(seed: u64, day: i64, id: u64, purpose: u64, numerator: u32, denominator: u32) -> bool {
    let threshold = (u128::from(numerator) << 64) / u128::from(denominator);
    u128::from(keyed_roll(seed, day, id, purpose)) < threshold
}

fn mortality_roll(seed: u64, day: i64, id: HumanID, purpose: u64, hazard: u32, days: u32) -> bool {
    let numerator = hazard * u32::from(mortality_multiplier(id));
    roll(
        seed,
        day,
        id.data().as_ffi(),
        purpose,
        numerator,
        1_000_000 * days,
    )
}

pub(crate) fn immigrant_spec(seed: u64, day: i64, id: HumanID) -> AdultSpec {
    let key = id.data().as_ffi();
    let age = 18 + (keyed_roll(seed, day, key, IMMIGRANT_AGE) % 23) as i64;
    let edu = education::immigrant_level(keyed_roll(seed, day, key, IMMIGRANT_EDU));
    AdultSpec {
        born_life_day: day
            .checked_sub(age * i64::from(LIFE_YEAR_DAYS))
            .expect("valid immigrant birth date"),
        edu,
    }
}

fn can_house_birth(sim: &Simulation, demography: &Demography, id: HumanID) -> bool {
    let Some(human) = sim.get(id) else {
        return false;
    };
    let home = human.home.house;
    let residences = sim.read::<Residences>();
    let infos = sim.read::<BuildingInfos>();
    let Some((residence, info)) = residences.by_building.get(&home).zip(infos.get(home)) else {
        return false;
    };
    if residences.is_abandoned(home)
        || !sim
            .map()
            .get(home)
            .is_some_and(|building| !building.is_orphaned() && !building.is_abandoned_growable())
        || !info.residents.contains(&SoulID::Human(id))
    {
        return false;
    }
    let slots = residence.capacity as usize;
    let mut projected = info.residents.len() + 1;
    for resident in &info.residents {
        if 2 * projected > 3 * slots {
            return false;
        }
        if let SoulID::Human(resident) = resident {
            if let Some(life) = demography.lives.get(resident) {
                for cohort in life.cohorts.iter().flatten() {
                    projected += demography
                        .cohorts
                        .get(cohort)
                        .map_or(0, |record| usize::from(record.n));
                }
            }
        }
    }
    2 * projected <= 3 * slots
}

pub fn demography_update(sim: &mut Simulation) {
    if !sim.read::<Demography>().is_active() {
        return;
    }
    let budget = sim.read::<Budget>();
    let tick = sim.resources.tick();
    let advance = (periodic_tick(&budget, tick) - crate::INITIAL_TICK) % DEMOGRAPHY_RUN_TICKS == 0;
    let target = budget.elapsed_ticks(tick) / TICKS_PER_SLICE;
    drop(budget);
    let mut inspect_budget = VacancyBudget::new(placement_inspect_budget(sim));
    if advance {
        advance_slices(sim, target, &mut inspect_budget);
    }
    place_waiting(sim, target, &mut inspect_budget);
}

fn placement_inspect_budget(sim: &Simulation) -> usize {
    // Each inspection visits one simulated cell or building. Use the 1:1
    // budget as the reference for larger population scales.
    PLACEMENT_INSPECT.div_ceil(usize::from(sim.population_scale().persons_per_agent()))
}

struct VacancyBudget {
    remaining: usize,
    maintenance: usize,
}

impl VacancyBudget {
    fn new(total: usize) -> Self {
        Self {
            remaining: total,
            maintenance: total - total.div_ceil(4),
        }
    }

    fn prepare(
        &mut self,
        infos: &mut BuildingInfos,
        map: &mut Map,
        residences: &Residences,
        reserve_search: bool,
    ) -> bool {
        // Initial indexing and idle maintenance can use the whole budget.
        // Once the index is built, leave a quarter for searching each tick.
        let allowance = if reserve_search && infos.home_search_initialized() {
            self.remaining.min(self.maintenance)
        } else {
            self.remaining
        };
        let mut budget = allowance;
        let current = infos.prepare_vacant_home_search(map, residences, &mut budget);
        let used = allowance - budget;
        self.remaining -= used;
        self.maintenance = self.maintenance.saturating_sub(used);
        current
    }
}

fn advance_slices(sim: &mut Simulation, target: u64, inspect_budget: &mut VacancyBudget) {
    let seed = sim.read::<SimulationOptions>().seed;
    let mut demography = sim.write::<Demography>();
    demography.ensure_indexes();
    let mult = (1 + target.saturating_sub(demography.slice) / SLICES_PER_DAY).min(4) as usize;
    let mut slices = VISIT_BUDGET * mult;
    let mut visits = VISIT_BUDGET * mult;
    let mut events = EVENT_BUDGET * mult;
    let mut expiries = EXPIRY_BUDGET * mult;
    let mut retirements = RETIRING_BUDGET * mult;
    let mut departures = FLUSH_BATCH * mult;

    while demography.slice <= target && slices != 0 {
        match demography.stage {
            SliceStage::Events => {
                let day = life_day(demography.slice);
                if sim
                    .read::<Goals>()
                    .last_sample_day
                    .is_none_or(|last| last < day)
                {
                    drop(demography);
                    sample_goals(sim, day);
                    demography = sim.write::<Demography>();
                }
                if let Some((&key, &event)) = demography
                    .due
                    .first_key_value()
                    .filter(|(key, _)| key.0 <= demography.slice)
                {
                    if events == 0 {
                        return;
                    }
                    events -= 1;
                    demography.due.remove(&key);
                    drop(demography);
                    dispatch_event(sim, event, seed);
                    demography = sim.write::<Demography>();
                } else if let Some(&(_, id)) = demography
                    .expiry
                    .first()
                    .filter(|(expires_slice, _)| *expires_slice <= demography.slice)
                {
                    if expiries == 0 {
                        return;
                    }
                    let cohort = &demography.cohorts[&id];
                    if let CohortStage::Waiting { last_pos: pos, .. } = cohort.stage {
                        let event_count =
                            adult_event_count(Some(cohort.born_life_day), life_day(target));
                        if demography.next_event.checked_add(event_count).is_some() {
                            let mut map = sim.map_mut();
                            let residences = sim.read::<Residences>();
                            let mut infos = sim.write::<BuildingInfos>();
                            // With no indexed home nearby, spend the full allowance
                            // confirming expiry instead of reserving a search there.
                            let can_search = infos.has_vacant_home_near(pos);
                            let queues_drained = inspect_budget.prepare(
                                &mut infos,
                                &mut map,
                                &residences,
                                can_search,
                            );
                            if !infos.home_search_initialized()
                                || infos.has_vacant_home_near(pos)
                                || (!queues_drained && infos.has_pending_home_near(&map, pos))
                            {
                                // Keep Events open until the index can rule out a local vacancy.
                                return;
                            }
                        }
                    }
                    expiries -= 1;
                    demography.expire(id);
                } else {
                    demography.stage = SliceStage::Retirements;
                }
            }
            SliceStage::Retirements => {
                let after = match demography.cursor {
                    Some(Member::Human(id)) => Excluded(id),
                    _ => Unbounded,
                };
                if let Some((&id, _)) = demography.retiring.range((after, Unbounded)).next() {
                    if retirements == 0 {
                        return;
                    }
                    retirements -= 1;
                    demography.cursor = Some(Member::Human(id));
                    drop(demography);
                    lifecycle::retire_worker(sim, id);
                    demography = sim.write::<Demography>();
                } else {
                    demography.cursor = None;
                    demography.stage = SliceStage::Visits;
                }
            }
            SliceStage::Visits => {
                let after = demography.cursor.map_or(Unbounded, Excluded);
                let next = demography.buckets[(demography.slice % BUCKETS) as usize]
                    .range((after, Unbounded))
                    .next()
                    .copied();
                if let Some(member) = next {
                    if visits == 0 {
                        return;
                    }
                    visits -= 1;
                    demography.cursor = Some(member);
                    demography.visit(sim, member, seed);
                } else {
                    demography.stage = SliceStage::Flush;
                    demography.cursor = None;
                }
            }
            SliceStage::Flush => {
                if demography.departures.is_empty() {
                    demography.slice = demography
                        .slice
                        .checked_add(1)
                        .expect("life clock exhausted");
                    demography.stage = SliceStage::Events;
                    slices -= 1;
                } else {
                    if departures == 0 {
                        return;
                    }
                    let batch: Vec<_> = demography
                        .departures
                        .iter()
                        .take(departures)
                        .copied()
                        .collect();
                    departures -= batch.len();
                    drop(demography);
                    flush_departures(sim, &batch);
                    demography = sim.write::<Demography>();
                }
            }
        }
    }
}

fn dispatch_event(sim: &mut Simulation, event: LifeEvent, seed: u64) {
    match event {
        LifeEvent::ComeOfAge(id) => sim.write::<Demography>().graduate(sim, id),
        LifeEvent::Retire(id) => lifecycle::retire_worker(sim, id),
        LifeEvent::SeniorCheck(id) => {
            let mut demography = sim.write::<Demography>();
            let day = life_day(demography.slice);
            let Some(life) = demography.lives.get_mut(&id) else {
                demography.stale_events += 1;
                return;
            };
            if mortality_roll(seed, day, id, SENIOR_DEATH, SENIOR_CHECK_PER_YEAR, 1) {
                life.senior_event = None;
                demography.departures.insert(id);
            } else {
                let next = expiry_slice(demography.slice, i64::from(LIFE_YEAR_DAYS));
                let key = demography.schedule(next, LifeEvent::SeniorCheck(id));
                demography
                    .lives
                    .get_mut(&id)
                    .expect("senior with life record")
                    .senior_event = key;
            }
        }
    }
}

impl Demography {
    pub(super) fn record_retirement(&mut self, id: HumanID) {
        self.lives.get_mut(&id).expect("retiring resident").flags = RETIRED;
        self.retiring.remove(&id);
        self.ledger
            .record(life_day(self.slice), |totals| totals.retired += 1);
    }
}

fn flush_departures(sim: &mut Simulation, batch: &[HumanID]) {
    let deaths = batch.iter().filter(|&&id| sim.get(id).is_some()).count() as u64;
    {
        let mut demography = sim.write::<Demography>();
        for id in batch {
            demography.departures.remove(id);
        }
        if deaths != 0 {
            let day = life_day(demography.slice);
            demography
                .ledger
                .record(day, |totals| totals.deaths += deaths);
        }
    }
    lifecycle::flush_demographic_departures(sim, batch);
}

pub fn on_human_removed(sim: &Simulation, id: HumanID, human: &HumanEnt) {
    let mut demography = sim.write::<Demography>();
    if !demography.lives.contains_key(&id) {
        return;
    }
    demography.ensure_indexes();
    let life = demography
        .lives
        .remove(&id)
        .expect("human with life record");
    let member = Member::Human(id);
    demography.buckets[member.bucket() as usize].remove(&member);
    demography.retiring.remove(&id);
    demography.departures.remove(&id);
    for key in [life.retire_event, life.senior_event].into_iter().flatten() {
        demography.due.remove(&key);
    }

    let slice = demography.slice;
    for cohort_id in life.cohorts.into_iter().flatten() {
        let cohort = demography
            .cohorts
            .get_mut(&cohort_id)
            .expect("dependent cohort");
        let graduation = cohort.come_of_age.expect("dependent graduation event").0;
        // An external removal can run just before the birthday's Events stage.
        let since_slice = slice.min(graduation.saturating_sub(1));
        let expires_slice = expiry_slice(since_slice, WARD_MAX_DAYS);
        cohort.stage = CohortStage::Ward {
            since_slice,
            expires_slice,
            origin: human.home.house,
            last_pos: life.home_pos,
        };
        demography.expiry.insert((expires_slice, cohort_id));
    }
}

fn place_waiting(sim: &mut Simulation, target: u64, inspect_budget: &mut VacancyBudget) {
    let (attempts, due) = {
        let mut demography = sim.write::<Demography>();
        demography.ensure_indexes();
        let due = demography.expiry.first().and_then(|&(expires, id)| {
            (expires <= demography.slice.min(target) && demography.waiting.contains(&id))
                .then_some(id)
        });
        (demography.waiting.len().min(PLACEMENT_ATTEMPTS), due)
    };
    {
        let mut infos = sim.write::<BuildingInfos>();
        inspect_budget.prepare(
            &mut infos,
            &mut sim.map_mut(),
            &sim.read::<Residences>(),
            attempts != 0,
        );
        if !infos.home_search_initialized() {
            return;
        }
    }

    for attempt in 0..attempts {
        if inspect_budget.remaining == 0 {
            break;
        }
        let (id, position, spec, mut progress) = {
            let mut demography = sim.write::<Demography>();
            let after = demography.placement_cursor.map_or(Unbounded, Excluded);
            let first = if attempt == 0 { due } else { None };
            let Some(id) = first.or_else(|| {
                demography
                    .waiting
                    .range((after, Unbounded))
                    .next()
                    .or_else(|| demography.waiting.first())
                    .copied()
            }) else {
                break;
            };
            demography.placement_cursor = Some(id);
            let cohort = &demography.cohorts[&id];
            let CohortStage::Waiting { last_pos, .. } = cohort.stage
            else {
                unreachable!("waiting index contains non-waiting cohort");
            };
            (
                id,
                last_pos,
                AdultSpec {
                    born_life_day: cohort.born_life_day,
                    edu: cohort.edu,
                },
                demography.home_searches.remove(&id),
            )
        };

        let home = {
            let map = sim.map();
            sim.read::<BuildingInfos>()
                .nearest_vacant_homes(
                    &map,
                    &sim.read::<Residences>(),
                    position,
                    1,
                    &mut inspect_budget.remaining,
                    &mut progress,
                )
                .into_iter()
                .next()
        };
        if home.and_then(|home| spawn_adult(sim, home, spec)).is_some() {
            let mut demography = sim.write::<Demography>();
            let cohort = demography.cohorts.get_mut(&id).expect("placed cohort");
            cohort.n -= 1;
            if cohort.n == 0 {
                demography.retire_cohort(id);
            }
        } else if let Some(progress) = progress {
            sim.write::<Demography>().home_searches.insert(id, progress);
        }
    }
}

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
        Self::decode_checkpoint(r, false)
    }
}

impl Demography {
    fn decode_checkpoint(r: &mut WireReader<'_>, allow_legacy: bool) -> Result<Self, WireError> {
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
            stage: [
                SliceStage::Events,
                SliceStage::Visits,
                SliceStage::Flush,
                SliceStage::Retirements,
            ][r.enum_tag(4)? as usize],
            cursor: r.option(Member::decode)?,
            retiring: r.map_entries(MIN_RETIRING_ENTRY_BYTES, |r| Ok((slot_key(r)?, r.u64()?)))?,
            departures: r.set_entries(MIN_SLOT_KEY_BYTES, slot_key)?,
            placement_cursor: r.option(|r| Ok(CohortId(r.u64()?)))?,
            ledger: DemoLedger {
                days: r.map_entries(MIN_LEDGER_ENTRY_BYTES, |r| {
                    Ok((r.i64()?, DemoTotals::decode(r)?))
                })?,
            },
            home_searches: if allow_legacy && r.remaining() == 0 {
                BTreeMap::new()
            } else {
                r.map_entries(3, |r| {
                    Ok((
                        CohortId(r.u64()?),
                        HomeSearchCursor {
                            cell: r.u16()?,
                            next_home: r.option(slot_key)?,
                        },
                    ))
                })?
            },
            buckets: empty_buckets(),
            expiry: BTreeSet::new(),
            waiting: BTreeSet::new(),
            waiting_cells: BTreeMap::new(),
            indexes_ready: false,
            stale_events: 0,
        })
    }
}

/// Validate decoded resources before rebuilding their derived indexes.
pub fn validate_households(sim: &Simulation) -> Result<(), String> {
    let elapsed = sim.read::<Budget>().elapsed_ticks(sim.resources.tick());
    let target = elapsed / TICKS_PER_SLICE;
    let demography = sim.read::<Demography>();
    let map = sim.map();
    // A pristine demography is a legacy city: its humans carry no `Life`.
    if *demography != Demography::default() {
        demography.validate(sim, &map, target)?;
    }
    // Likewise, a pristine job book is a legacy city that never ran the tiered matcher.
    let tiers = sim.read::<JobTiers>();
    if *tiers != JobTiers::default() {
        tiers.validate(sim, &demography)?;
    }
    drop(tiers);
    sim.read::<Districts>().validate(&map)?;
    sim.read::<Goals>().validate(life_day(target))?;
    sim.read::<CityStatsP10>().validate(life_day(target))?;
    sim.read::<DemandP10>().validate()?;
    sim.read::<IncomeSnapshot>()
        .validate(sim, &map, elapsed / TICKS_PER_HOUR)
}

impl Demography {
    pub(crate) fn save_staged(sim: &Simulation, output: &mut SlotBuffer) -> std::io::Result<()> {
        let demography = sim.read::<Self>();
        Bincode::encode_writer(&*demography, &mut *output)?;
        if demography.is_active() {
            sim.read::<BuildingInfos>()
                .save_vacant_home_work(&sim.map(), output)?;
        }
        Ok(())
    }

    pub(crate) fn load_staged(sim: &Simulation, data: &[u8]) -> std::io::Result<Self> {
        // Earlier P10 slots stopped at the ledger. The regular wire decoder
        // requires the cursor map and reads only the demography record.
        let mut reader = WireReader::new(data);
        let demography = Self::decode_checkpoint(&mut reader, true)?;
        demography.validate_staged(sim)?;
        if demography.is_active() {
            sim.write::<BuildingInfos>()
                .load_vacant_home_work(&mut sim.map_mut(), reader)?;
        } else {
            reader.finish()?;
        }
        Ok(demography)
    }

    fn validate_staged(&self, sim: &Simulation) -> std::io::Result<()> {
        if !self.is_active() {
            return if self == &Self::default() {
                Ok(())
            } else {
                Err(std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    "invalid demography without a ledger",
                ))
            };
        }
        let target = sim.read::<Budget>().elapsed_ticks(sim.resources.tick()) / TICKS_PER_SLICE;
        self.validate(sim, &sim.map(), target)
            .map_err(|reason| std::io::Error::new(std::io::ErrorKind::InvalidData, reason))
    }

    fn validate(&self, sim: &Simulation, map: &Map, target: u64) -> Result<(), String> {
        // A counter at u64::MAX is a valid exhausted state. Allocation uses
        // checked increments, and every saved ID must still precede its counter.
        let day = life_day(target);
        if !(0..=day).contains(&self.origin_life_day) || self.slice > target + 1 {
            return Err("demography clock is outside elapsed time".into());
        }
        if self.cursor.is_some_and(|member| {
            let valid = match (self.stage, member) {
                (SliceStage::Retirements | SliceStage::Visits, Member::Human(id)) => {
                    !id.is_null() && id.data().as_ffi() as u32 != 0
                }
                (SliceStage::Visits, Member::Cohort(id)) => id.0 < self.next_cohort,
                _ => false,
            };
            !valid
                || self.slice > target
                || (self.stage == SliceStage::Visits && member.bucket() != self.slice % BUCKETS)
        }) || self
            .placement_cursor
            .is_some_and(|id| id.0 >= self.next_cohort)
            || (self.slice > target && self.stage != SliceStage::Events)
        {
            return Err("invalid demography continuation".into());
        }
        if self.home_searches.iter().any(|(id, cursor)| {
            !cursor.is_valid()
                || !self
                    .cohorts
                    .get(id)
                    .is_some_and(|cohort| matches!(cohort.stage, CohortStage::Waiting { .. }))
        }) {
            return Err("invalid demography home search continuation".into());
        }

        let humans = &sim.world().humans;
        if self.lives.len() != humans.len() || self.lives.keys().any(|&id| !humans.contains_key(id))
        {
            return Err("life records differ from live humans".into());
        }
        let job = prototypes::ItemID::new("job-opening");
        let market = sim.read::<crate::economy::Market>();
        let jobs = market.inner().get(&job).ok_or("missing job market")?;
        for (&id, life) in &self.lives {
            self.validate_life(id, life, day)?;
            let human = &humans[id];
            if life.flags == RETIRED
                && (human.work.is_some()
                    || human
                        .bought
                        .0
                        .get(&job)
                        .is_some_and(|orders| !orders.is_empty())
                    || jobs.buy_order(SoulID::Human(id)).is_some()
                    || jobs.capital(SoulID::Human(id)).is_some())
            {
                return Err(format!(
                    "retired resident {id:?} has an active job or application"
                ));
            }
        }
        if sim.world().companies.values().any(|company| {
            company
                .workers
                .0
                .iter()
                .chain(&company.comp.driver)
                .any(|id| self.lives.get(id).is_some_and(|life| life.flags == RETIRED))
        }) {
            return Err("retired resident remains on a company roster".into());
        }
        if self
            .departures
            .iter()
            .any(|id| !self.lives.contains_key(id))
        {
            return Err("departure names a missing human".into());
        }
        if self.retiring.iter().any(|(id, deadline)| {
            self.lives.get(id).is_none_or(|life| {
                life.flags != RETIRE_PENDING
                    || birthday_slice(life.born_life_day, RETIRE_AGE_YEARS)
                        .and_then(|birthday| birthday.checked_add(RETIRE_GRACE_SLICES))
                        .is_none_or(|earliest| *deadline < earliest)
            }) || *deadline > self.slice.saturating_add(RETIRE_GRACE_SLICES)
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
        let age = age_years(life.born_life_day, day)
            .filter(|&age| age >= COME_OF_AGE_YEARS as u32 && life.home_pos.is_finite())
            .ok_or_else(|| format!("invalid life date or home position for {id:?}"))?;
        if !matches!(life.flags, 0 | RETIRED | RETIRE_PENDING)
            || (life.flags == RETIRE_PENDING) != self.retiring.contains_key(&id)
            || (life.flags != 0 && life.retire_event.is_some())
            || (life.flags == RETIRED && age < RETIRE_AGE_YEARS as u32)
        {
            return Err(format!("invalid retirement flags or age for {id:?}"));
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
                    return Err(format!(
                        "cohort expiry is past its processing stage for {id:?}"
                    ));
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

#[cfg(test)]
mod life_course_tests {
    use super::*;
    use crate::souls::human::spawn_human;
    use crate::tests::TestCtx;
    use geom::{vec2, vec3};

    fn advance_slices(sim: &mut Simulation, target: u64) {
        let mut budget = VacancyBudget::new(placement_inspect_budget(sim));
        super::advance_slices(sim, target, &mut budget);
    }

    fn city() -> (TestCtx, BuildingID) {
        let ctx = TestCtx::new();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(440.0, 100.0, 0.0)]);
        let home = ctx.build_house_near(vec2(250.0, 130.0));
        set_capacity(&ctx.g, home, 1);
        (ctx, home)
    }

    fn parent_with_due_cohort(ctx: &mut TestCtx, home: BuildingID) -> (HumanID, CohortId) {
        let parent = spawn_human(&mut ctx.g, home).unwrap();
        let cohort = CohortId(0);
        let graduation = (0, EventId(0));
        let retirement = (0, EventId(1));
        let home_pos = ctx.g.map().get(home).unwrap().door_pos.xy();
        let mut demography = ctx.g.write::<Demography>();
        // Replace the life record that spawning gave the parent, with its events.
        if let Some(spawned) = demography.lives.remove(&parent) {
            for event in [spawned.retire_event, spawned.senior_event].into_iter().flatten() {
                demography.due.remove(&event);
            }
        }
        demography.ledger.days.insert(0, DemoTotals::default());
        demography.next_cohort = 1;
        demography.next_event = 2;
        demography.lives.insert(
            parent,
            Life {
                born_life_day: -65 * i64::from(LIFE_YEAR_DAYS),
                edu: EduLevel::None,
                adult_edu_days: 0,
                flags: 0,
                cohorts: [Some(cohort), None, None],
                retire_event: Some(retirement),
                senior_event: None,
                home_pos,
            },
        );
        demography.cohorts.insert(
            cohort,
            Cohort {
                born_life_day: -COME_OF_AGE_YEARS * i64::from(LIFE_YEAR_DAYS),
                n: 1,
                school_days: 30,
                edu: EduLevel::None,
                stage: CohortStage::Dependent { parent },
                come_of_age: Some(graduation),
            },
        );
        demography
            .due
            .insert(graduation, LifeEvent::ComeOfAge(cohort));
        demography.due.insert(retirement, LifeEvent::Retire(parent));
        (parent, cohort)
    }

    #[test]
    fn p10_goal_sample_hook_runs_in_events_once_per_day_and_survives_reload() {
        let (mut ctx, _home) = city();
        assert_eq!(ctx.g.read::<Goals>().last_sample_day, None);
        activate(&ctx.g);
        demography_update(&mut ctx.g);
        {
            let goals = ctx.g.read::<Goals>();
            assert_eq!(goals.last_sample_day, Some(0));
            assert_eq!(goals.samples_skipped[&3], 1);
            assert_eq!(ctx.g.read::<CityStatsP10>().history.len(), 1);
        }
        let mut resumed = roundtrip_slot(&ctx.g, "p10-goal-sample").unwrap();
        for sim in [&mut ctx.g, &mut resumed] {
            sim.write::<Demography>().stage = SliceStage::Events;
            demography_update(sim);
            assert_eq!(sim.read::<Goals>().samples_skipped[&3], 1);
        }
        assert_eq!(resumed.hashes(), ctx.g.hashes());
    }

    #[test]
    fn sample_cursor_samples_once_per_life_day_under_backlog_and_reload() {
        let (mut ctx, _home) = city();
        activate(&ctx.g);
        let target = 3 * SLICES_PER_DAY;
        ctx.g.write::<GameTime>().tick = Tick(crate::INITIAL_TICK + target * TICKS_PER_SLICE);
        advance_slices(&mut ctx.g, target);
        let partial = ctx.g.read::<Demography>().slice;
        assert!(partial <= target, "the first pass must leave a backlog");
        let mut resumed = roundtrip_slot(&ctx.g, "p10-goal-backlog").unwrap();
        for sim in [&mut ctx.g, &mut resumed] {
            while sim.read::<Demography>().slice <= target {
                advance_slices(sim, target);
            }
            let days: Vec<_> = sim
                .read::<CityStatsP10>()
                .history
                .iter()
                .map(|sample| sample.life_day)
                .collect();
            assert_eq!(days, [0, 1, 2, 3]);
            assert_eq!(sim.read::<Goals>().last_sample_day, Some(3));
            assert_eq!(sim.read::<Goals>().samples_skipped[&3], 4);
        }
        assert_eq!(resumed.hashes(), ctx.g.hashes());
    }

    #[test]
    fn p10_retirement_pending_sweep_checkpoints_and_resumes() {
        let (mut ctx, home) = city();
        activate(&ctx.g);
        // One more entry than a fresh slice can check in one update.
        let count = RETIRING_BUDGET + 1;
        set_capacity(&ctx.g, home, count as u32);
        for _ in 0..count {
            let id = spawn_human(&mut ctx.g, home).unwrap();
            let mut demo = ctx.g.write::<Demography>();
            let life = demo.lives.get_mut(&id).unwrap();
            life.born_life_day = -65 * i64::from(LIFE_YEAR_DAYS);
            life.flags = RETIRE_PENDING;
            let event = life.retire_event.take().unwrap();
            demo.due.remove(&event);
            demo.retiring.insert(id, RETIRE_GRACE_SLICES);
        }

        demography_update(&mut ctx.g);

        {
            let demo = ctx.g.read::<Demography>();
            assert_eq!(demo.stage, SliceStage::Retirements);
            assert_eq!(demo.retiring.len(), 1);
            assert_eq!(demo.ledger.days[&0].retired, RETIRING_BUDGET as u64);
        }
        let mut resumed = roundtrip_slot(&ctx.g, "p10-retire-sweep").unwrap();
        for sim in [&mut ctx.g, &mut resumed] {
            demography_update(sim);
            let demo = sim.read::<Demography>();
            assert!(demo.retiring.is_empty());
            assert_eq!(demo.ledger.days[&0].retired, count as u64);
            assert_eq!(demo.slice, 1);
        }
        assert_eq!(resumed.hashes(), ctx.g.hashes());
    }

    #[test]
    fn simultaneous_retire_and_graduate_both_fire() {
        let (mut ctx, home) = city();
        let (parent, cohort) = parent_with_due_cohort(&mut ctx, home);

        demography_update(&mut ctx.g);

        let demography = ctx.g.read::<Demography>();
        assert!(
            demography.due.is_empty(),
            "both same-slice events must drain"
        );
        assert_eq!(demography.lives[&parent].retire_event, None);
        assert_eq!(demography.lives[&parent].cohorts, [None; 3]);
        assert!(matches!(
            demography.cohorts[&cohort].stage,
            CohortStage::Waiting { orphan: false, .. }
        ));
    }

    use crate::souls::residence;
    use crate::world_command::WorldCommand;
    use common::saveload::{Bincode, Encoder, SlotId};
    use prototypes::{GameTime, ItemID, Tick};

    fn activate(sim: &Simulation) {
        sim.write::<Demography>().start_at(0);
    }

    fn set_capacity(sim: &Simulation, home: BuildingID, capacity: u32) {
        sim.write::<Residences>()
            .by_building
            .get_mut(&home)
            .unwrap()
            .capacity = capacity;
        sim.write::<BuildingInfos>().mark_vacancy_changed(home);
    }

    fn post_exists(sim: &Simulation, id: HumanID) -> bool {
        sim.read::<crate::economy::Market>()
            .iter()
            .any(|(&item, orders)| {
                item == ItemID::new("job-opening") && orders.buy_order(SoulID::Human(id)).is_some()
            })
    }

    fn dependent(ctx: &mut TestCtx, home: BuildingID, birth_day: i64) -> (HumanID, CohortId) {
        activate(&ctx.g);
        let parent = spawn_human(&mut ctx.g, home).unwrap();
        let mut demography = ctx.g.write::<Demography>();
        demography.record_birth(parent, 0);
        let id = CohortId(0);
        if birth_day != 0 {
            let previous = demography.cohorts[&id].come_of_age.unwrap();
            let new = (
                birthday_slice(birth_day, COME_OF_AGE_YEARS).unwrap(),
                previous.1,
            );
            let event = demography.due.remove(&previous).unwrap();
            demography.due.insert(new, event);
            let cohort = demography.cohorts.get_mut(&id).unwrap();
            cohort.born_life_day = birth_day;
            cohort.come_of_age = Some(new);
        }
        (parent, id)
    }

    fn orphan(sim: &mut Simulation, parent: HumanID) {
        lifecycle::despawn_human(sim, parent);
        drain_commands(sim);
    }

    #[test]
    fn age_derived_not_stored() {
        let (mut ctx, home) = city();
        activate(&ctx.g);
        let id = spawn_adult(
            &mut ctx.g,
            home,
            AdultSpec {
                born_life_day: -54,
                edu: EduLevel::Primary,
            },
        )
        .unwrap();
        let demography = ctx.g.read::<Demography>();
        assert_eq!(demography.age_years(id, 0), Some(18));
        assert_eq!(demography.age_years(id, 2), Some(18));
        assert_eq!(demography.age_years(id, 3), Some(19));
        assert_eq!(demography.lives[&id].born_life_day, -54);
        assert!(
            demography.buckets[Member::Human(id).bucket() as usize].contains(&Member::Human(id))
        );
    }

    #[test]
    fn spawn_adult_rejects_a_minor() {
        let (mut ctx, home) = city();
        activate(&ctx.g);
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            spawn_adult(
                &mut ctx.g,
                home,
                AdultSpec {
                    born_life_day: -53,
                    edu: EduLevel::None,
                },
            )
        }));
        if cfg!(debug_assertions) {
            assert!(result.is_err());
        } else {
            assert!(result.unwrap().is_none());
        }
        assert!(ctx.g.world().humans.is_empty());
        assert!(ctx.g.read::<Demography>().lives.is_empty());
    }

    #[test]
    fn two_birth_dates_make_two_cohorts() {
        let (mut ctx, home) = city();
        let (parent, first) = dependent(&mut ctx, home, 0);
        let mut demography = ctx.g.write::<Demography>();
        for _ in 0..MAX_COHORT {
            demography.record_birth(parent, 0);
        }
        demography.record_birth(parent, 1);
        let second = CohortId(1);
        assert_eq!(demography.cohorts[&first].n, MAX_COHORT);
        assert_eq!(demography.cohorts[&first].born_life_day, 0);
        assert_eq!(demography.cohorts[&second].n, 1);
        assert_eq!(demography.cohorts[&second].born_life_day, 1);
        assert_eq!(
            demography.lives[&parent].cohorts,
            [Some(first), Some(second), None]
        );
        assert_eq!(demography.ledger.days[&1].births, u64::from(MAX_COHORT) + 1);
    }

    #[test]
    fn birth_gated_by_projected_occupancy() {
        let (mut ctx, home) = city();
        let (parent, _) = dependent(&mut ctx, home, 0);
        set_capacity(&ctx.g, home, 1);
        assert!(!can_house_birth(
            &ctx.g,
            &ctx.g.read::<Demography>(),
            parent
        ));
        set_capacity(&ctx.g, home, 2);
        assert!(can_house_birth(&ctx.g, &ctx.g.read::<Demography>(), parent));
        let other = spawn_human(&mut ctx.g, home).unwrap();
        assert!(!can_house_birth(&ctx.g, &ctx.g.read::<Demography>(), other));
    }

    #[test]
    fn partial_cohort_admission_retains_remainder_and_edu() {
        let (mut ctx, home) = city();
        let (_, cohort) = parent_with_due_cohort(&mut ctx, home);
        let destination = ctx.build_house_near(vec2(300.0, 130.0));
        set_capacity(&ctx.g, destination, 1);
        ctx.g
            .write::<Demography>()
            .cohorts
            .get_mut(&cohort)
            .unwrap()
            .n = 2;

        demography_update(&mut ctx.g);

        let demography = ctx.g.read::<Demography>();
        assert_eq!(demography.cohorts[&cohort].n, 1);
        assert_eq!(demography.cohorts[&cohort].edu, EduLevel::Secondary);
        assert_eq!(demography.placement_cursor, Some(cohort));
        let (&graduate, _) = demography
            .lives
            .iter()
            .find(|(&id, _)| ctx.g.get(id).unwrap().home.house == destination)
            .unwrap();
        assert_eq!(demography.age_years(graduate, 0), Some(18));
        assert_eq!(demography.lives[&graduate].edu, EduLevel::Secondary);
        assert!(post_exists(&ctx.g, graduate));
    }

    #[test]
    fn graduate_spawn_keeps_age_and_edu_and_posts_application() {
        let (mut ctx, home) = city();
        let (_, cohort) = parent_with_due_cohort(&mut ctx, home);
        let destination = ctx.build_house_near(vec2(300.0, 130.0));

        demography_update(&mut ctx.g);

        let demography = ctx.g.read::<Demography>();
        assert!(!demography.cohorts.contains_key(&cohort));
        assert!(!demography.expiry.iter().any(|&(_, id)| id == cohort));
        let (&graduate, life) = demography
            .lives
            .iter()
            .find(|(&id, _)| ctx.g.get(id).unwrap().home.house == destination)
            .unwrap();
        assert_eq!(life.born_life_day, -54);
        assert_eq!(life.edu, EduLevel::Secondary);
        assert!(post_exists(&ctx.g, graduate));
    }

    #[test]
    fn waiting_cohorts_survive_save_reload() {
        let (mut ctx, home) = city();
        let (_, cohort) = parent_with_due_cohort(&mut ctx, home);
        demography_update(&mut ctx.g);
        {
            let demography = ctx.g.read::<Demography>();
            let mut older = Bincode::encode(&*demography).unwrap();
            assert_eq!(older.pop(), Some(0)); // Empty cursor map, absent from earlier P10 slots.
            assert!(WireReader::decode::<Demography>(&older).is_err());
            let loaded = Demography::load_staged(&ctx.g, &older).unwrap();
            assert_eq!(loaded.cohorts, demography.cohorts);
            assert!(loaded.home_searches.is_empty());
        }
        let mut resumed = roundtrip_slot(&ctx.g, "p10-waiting").unwrap();
        assert_eq!(ctx.g.hashes(), resumed.hashes());

        demography_update(&mut resumed);
        assert_eq!(ctx.g.hashes(), resumed.hashes());
        let demography = resumed.read::<Demography>();
        assert!(demography.waiting.contains(&cohort));
        assert_eq!(demography.cohorts[&cohort].edu, EduLevel::Secondary);
    }

    #[test]
    fn slot_preserves_exhausted_cohort_counter() {
        let (mut ctx, home) = city();
        activate(&ctx.g);
        let parent = spawn_human(&mut ctx.g, home).unwrap();
        ctx.g.write::<Demography>().next_cohort = u64::MAX - 1;
        ctx.g.write::<Demography>().record_birth(parent, 0);
        assert_eq!(ctx.g.read::<Demography>().next_cohort, u64::MAX);
        let resumed = roundtrip_slot(&ctx.g, "p10-last-cohort").unwrap();
        let hashes = ctx.g.hashes();
        assert_eq!(resumed.hashes(), hashes);
        resumed.write::<Demography>().record_birth(parent, 1);
        assert_eq!(resumed.hashes(), hashes);
    }

    #[test]
    fn slot_preserves_one_free_event_id() {
        let (mut ctx, home) = city();
        dependent(&mut ctx, home, 0);
        ctx.g.write::<Demography>().next_event = u64::MAX - 1;
        let resumed = roundtrip_slot(&ctx.g, "p10-adult-event-ids").unwrap();
        assert_eq!(resumed.hashes(), ctx.g.hashes());
    }

    #[test]
    fn p10_r2_exhaustion_refuses_residents_before_mutation() {
        let (mut ctx, home) = city();
        activate(&ctx.g);
        ctx.g.write::<Demography>().next_event = u64::MAX - 1;
        let before = ctx.g.hashes();
        let graduate = AdultSpec {
            born_life_day: -54,
            edu: EduLevel::Secondary,
        };
        assert!(spawn_adult(&mut ctx.g, home, graduate).is_none());
        assert_eq!(ctx.g.hashes(), before);
        assert!(spawn_human(&mut ctx.g, home).is_none());
        assert_eq!(ctx.g.hashes(), before);
        assert!(ctx.g.world().humans.is_empty());
        assert!(ctx.g.read::<Demography>().due.is_empty());

        ctx.g.write::<Demography>().next_event = u64::MAX - 2;
        let id = spawn_adult(&mut ctx.g, home, graduate).unwrap();
        let mut demography = ctx.g.write::<Demography>();
        assert_eq!(demography.next_event, u64::MAX);
        assert_eq!(demography.due.len(), 2);
        assert!(demography.lives[&id].retire_event.is_some());
        assert!(demography.lives[&id].senior_event.is_some());
        demography.record_birth(id, 0);
        assert_eq!(demography.next_cohort, 0);
        assert!(demography.cohorts.is_empty());
        assert_eq!(demography.ledger.days[&0].births, 0);
    }

    #[test]
    fn p10_r3_last_event_ids_survive_slot_roundtrip() {
        let (ctx, home) = city();
        let vacant = ctx.build_house_near(vec2(300.0, 130.0));
        activate(&ctx.g);
        ctx.g.write::<Demography>().next_event = u64::MAX - 2;
        let mut live = roundtrip_slot(&ctx.g, "p10-last-events").unwrap();
        assert_eq!(live.hashes(), ctx.g.hashes());

        let adult = AdultSpec {
            born_life_day: -54,
            edu: EduLevel::Secondary,
        };
        assert!(spawn_adult(&mut live, home, adult).is_some());
        assert_eq!(live.read::<Demography>().next_event, u64::MAX);
        let mut resumed = roundtrip_slot(&live, "p10-last-events").unwrap();
        let hashes = live.hashes();
        assert_eq!(resumed.hashes(), hashes);
        for sim in [&mut live, &mut resumed] {
            assert!(spawn_adult(sim, vacant, adult).is_none());
            assert!(spawn_human(sim, vacant).is_none());
            assert_eq!(sim.hashes(), hashes);
        }
    }

    #[test]
    fn p10_fix_slot_refuses_inconsistent_demography_links() {
        let (mut ctx, home) = city();
        let (parent, _) = dependent(&mut ctx, home, 0);
        ctx.g
            .write::<Demography>()
            .lives
            .get_mut(&parent)
            .unwrap()
            .cohorts = [None; 3];
        let result = roundtrip_slot(&ctx.g, "p10-links");
        assert!(
            matches!(result, Err(crate::SaveLoadError::Corrupt { reason, .. })
            if reason.contains("no reciprocal parent")),
            "slot accepted a dependent cohort with no reciprocal parent"
        );
    }

    #[test]
    fn p10_fix_retirement_slot_refuses_a_younger_adult_without_job_state() {
        let (mut ctx, home) = city();
        activate(&ctx.g);
        let id = spawn_human(&mut ctx.g, home).unwrap();
        crate::economy::labor::withdraw_application(&ctx.g.resources, id);
        let mut demo = ctx.g.write::<Demography>();
        let life = demo.lives.get_mut(&id).unwrap();
        let retire_event = life.retire_event.take().unwrap();
        life.flags = RETIRED;
        assert!(age_years(life.born_life_day, 0).is_some_and(|age| (18..65).contains(&age)));
        demo.due.remove(&retire_event);
        drop(demo);

        let result = roundtrip_slot(&ctx.g, "p10-premature-retirement");
        assert!(
            matches!(result, Err(crate::SaveLoadError::Corrupt { reason, .. })
                if reason.contains("retirement")),
            "slot accepted completed retirement before age 65"
        );
    }

    fn roundtrip_slot(sim: &Simulation, name: &str) -> Result<Simulation, crate::SaveLoadError> {
        let root = std::env::temp_dir().join(format!("egr-{name}-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let slot = SlotId::new(name).unwrap();
        sim.save_to_slot(&root, &slot, crate::SnapshotRevision::new(1))
            .unwrap();
        let loaded = Simulation::load_from_slot(&root, &slot);
        std::fs::remove_dir_all(&root).unwrap();
        loaded
    }

    fn dense_homes(
        ctx: &TestCtx,
        road: crate::map::RoadID,
        start: Vec2,
        count: usize,
    ) -> Vec<BuildingID> {
        use crate::map::BuildingKind;
        use geom::OBB;
        use prototypes::BuildingGen;

        (0..count)
            .map(|index| {
                let pos = start + vec2(25.0 * (index % 17) as f32, 25.0 * (index / 17) as f32);
                let home = ctx
                    .g
                    .map_mut()
                    .build_special_building(
                        &OBB::new(pos, Vec2::X, 12.0, 12.0),
                        BuildingKind::House,
                        BuildingGen::NoWalkway {
                            door_pos: Vec2::ZERO,
                        },
                        None,
                        Some(road),
                    )
                    .unwrap();
                ctx.g.write::<BuildingInfos>().insert(home);
                residence::on_house_built(&ctx.g, home);
                home
            })
            .collect()
    }

    fn waiting_graduate(sim: &Simulation, origin: BuildingID, expires_slice: u64) -> CohortId {
        let last_pos = sim.map().get(origin).unwrap().door_pos.xy();
        let mut demography = sim.write::<Demography>();
        let id = CohortId(demography.next_cohort);
        demography.next_cohort += 1;
        demography.cohorts.insert(
            id,
            Cohort {
                born_life_day: -54,
                n: 1,
                school_days: 0,
                edu: EduLevel::Secondary,
                stage: CohortStage::Waiting {
                    since_slice: 0,
                    expires_slice,
                    origin,
                    last_pos,
                    orphan: false,
                },
                come_of_age: None,
            },
        );
        demography.rebuild_indexes();
        id
    }

    #[test]
    fn p10_followup_activation_after_road_removal_matches_resumed_placement() {
        let mut ctx = TestCtx::new();
        ctx.g = Simulation::new_authored_flat(4, 0).unwrap();
        ctx.g.deactivate_households();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(800.0, 100.0, 0.0)]);
        let road = ctx.g.map().roads().keys().next().unwrap();
        let homes = dense_homes(&ctx, road, vec2(150.0, 150.0), PLACEMENT_INSPECT - 3);
        ctx.build_roads(&[vec3(100.0, 240.0, 0.0), vec3(800.0, 240.0, 0.0)]);
        let destination_road = ctx.g.map().roads().keys().find(|&id| id != road).unwrap();
        let destination = dense_homes(&ctx, destination_road, vec2(133.0, 219.0), 1)[0];
        let removed = ctx.g.map_mut().remove_road(road).unwrap();
        assert_eq!(removed.connected_buildings.len(), homes.len());
        let mut resumed = roundtrip_slot(&ctx.g, "p10-inactive-road-removal").unwrap();
        assert_eq!(ctx.g.hashes(), resumed.hashes());

        for (run, sim) in [("resumed", &mut resumed), ("uninterrupted", &mut ctx.g)] {
            activate(sim);
            let cohort = waiting_graduate(sim, homes[0], expiry_slice(0, EMIGRATE_DAYS));
            demography_update(sim);
            assert!(
                !sim.read::<Demography>().waiting.contains(&cohort),
                "the graduate must move in on the first update after activation in the {run} city"
            );
            assert_eq!(
                sim.world().humans.values().next().unwrap().home.house,
                destination
            );
        }
        assert_eq!(ctx.g.hashes(), resumed.hashes());
    }

    #[test]
    fn p10_followup_waiting_search_progresses_during_sustained_vacancy_edits() {
        let mut ctx = TestCtx::new();
        ctx.g = Simulation::new_with_options(SimulationOptions {
            terrain_size: crate::NewGameOptions::MIN_TERRAIN_CHUNKS,
            preset: crate::MapPreset::Flat,
            persons_per_agent: 16,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(900.0, 100.0, 0.0)]);
        let road = ctx.g.map().roads().keys().next().unwrap();
        let origin = ctx.build_house_near(vec2(150.0, 125.0));
        let destination = ctx.build_house_near(vec2(480.0, 125.0));
        set_capacity(&ctx.g, origin, 0);
        let cap = placement_inspect_budget(&ctx.g);
        assert_eq!(cap, 16);
        ctx.build_roads(&[vec3(100.0, 1700.0, 0.0), vec3(900.0, 1700.0, 0.0)]);
        let edit_road = ctx.g.map().roads().keys().find(|&id| id != road).unwrap();
        let edited = dense_homes(&ctx, edit_road, vec2(150.0, 1750.0), cap * 2);
        for &home in &edited {
            set_capacity(&ctx.g, home, 1);
        }
        activate(&ctx.g);
        for _ in 0..(edited.len() + 2).div_ceil(cap) {
            demography_update(&mut ctx.g);
        }

        let expires = expiry_slice(0, EMIGRATE_DAYS);
        let cohort = waiting_graduate(&ctx.g, origin, expires);
        ctx.g.write::<Demography>().slice = expires;
        ctx.g.write::<GameTime>().tick = Tick(crate::INITIAL_TICK + expires * TICKS_PER_SLICE);

        let edit_and_update = |sim: &mut Simulation, update: usize| {
            let start = (update % 2) * cap;
            let capacity = u32::from(update / 2 % 2 != 0);
            for &home in &edited[start..start + cap] {
                set_capacity(sim, home, capacity);
            }
            sim.write::<BuildingInfos>().vacancy_refresh_inspections = 0;
            demography_update(sim);
            assert!(sim.read::<BuildingInfos>().vacancy_refresh_inspections <= cap);
            sim.write::<GameTime>().tick.0 += 1;
        };

        edit_and_update(&mut ctx.g, 0);
        let search_in_progress = ctx
            .g
            .read::<Demography>()
            .home_searches
            .contains_key(&cohort);
        let mut resumed = roundtrip_slot(&ctx.g, "p10-sustained-vacancy-edits").unwrap();
        assert_eq!(resumed.hashes(), ctx.g.hashes());
        // The entire eight-ring search can fit in one life slice even at
        // this scale. Keep editing at the cap on every update of that slice.
        for update in 1..TICKS_PER_SLICE as usize {
            edit_and_update(&mut ctx.g, update);
            edit_and_update(&mut resumed, update);
        }
        for sim in [&mut ctx.g, &mut resumed] {
            assert_eq!(
                sim.world()
                    .humans
                    .values()
                    .next()
                    .map(|human| human.home.house),
                Some(destination),
                "sustained vacancy edits starved the waiting graduate"
            );
            edit_and_update(sim, TICKS_PER_SLICE as usize);
            assert_eq!(sim.read::<Demography>().slice, expires + 2);
        }
        assert!(search_in_progress);
        assert_eq!(resumed.hashes(), ctx.g.hashes());
    }

    #[test]
    fn p10_followup2_expiry_progresses_during_sustained_distant_edits() {
        let mut ctx = TestCtx::new();
        ctx.g = Simulation::new_with_options(SimulationOptions {
            terrain_size: crate::NewGameOptions::MIN_TERRAIN_CHUNKS,
            preset: crate::MapPreset::Flat,
            persons_per_agent: 16,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(900.0, 100.0, 0.0)]);
        let road = ctx.g.map().roads().keys().next().unwrap();
        let origin = ctx.build_house_near(vec2(150.0, 125.0));
        set_capacity(&ctx.g, origin, 0);
        let cap = placement_inspect_budget(&ctx.g);
        assert_eq!(cap, 16);
        ctx.build_roads(&[vec3(100.0, 1700.0, 0.0), vec3(900.0, 1700.0, 0.0)]);
        let edit_road = ctx.g.map().roads().keys().find(|&id| id != road).unwrap();
        let edited = dense_homes(&ctx, edit_road, vec2(150.0, 1750.0), cap * 2 + 1);
        for &home in &edited {
            set_capacity(&ctx.g, home, 1);
        }
        activate(&ctx.g);
        for _ in 0..(edited.len() + 1).div_ceil(cap) {
            demography_update(&mut ctx.g);
        }
        let pos = ctx.g.map().get(origin).unwrap().door_pos.xy();
        {
            let infos = ctx.g.read::<BuildingInfos>();
            assert!(infos.home_search_initialized());
            assert!(!infos.has_vacant_home_near(pos));
        }

        let expires = expiry_slice(0, EMIGRATE_DAYS);
        let cohort = waiting_graduate(&ctx.g, origin, expires);
        let lead = 2 * DEMOGRAPHY_RUN_TICKS;
        ctx.g.write::<Demography>().slice = expires - 1;
        ctx.g.write::<GameTime>().tick = Tick(crate::INITIAL_TICK + expires * TICKS_PER_SLICE - lead);
        let edit_and_update = |sim: &mut Simulation, update: u64| {
            let start = (update % 2) as usize * cap;
            let capacity = u32::from(update / 2 % 2 != 0);
            for &home in &edited[start..start + cap] {
                set_capacity(sim, home, capacity);
            }
            if update == 0 {
                set_capacity(sim, edited[cap * 2], 0);
            }
            sim.write::<BuildingInfos>().vacancy_refresh_inspections = 0;
            demography_update(sim);
            assert!(sim.read::<BuildingInfos>().vacancy_refresh_inspections <= cap);
            sim.write::<GameTime>().tick.0 += 1;
        };

        edit_and_update(&mut ctx.g, 0);
        let mut resumed = roundtrip_slot(&ctx.g, "p10-distant-edits-expiry").unwrap();
        assert_eq!(resumed.hashes(), ctx.g.hashes());
        // Give the due cohort two scheduled advances while edits continue.
        let deadline = lead + DEMOGRAPHY_RUN_TICKS;
        for update in 1..=deadline {
            edit_and_update(&mut ctx.g, update);
            edit_and_update(&mut resumed, update);
        }
        for sim in [&ctx.g, &resumed] {
            let demography = sim.read::<Demography>();
            assert!(
                !demography.cohorts.contains_key(&cohort),
                "distant edits deferred emigration beyond two scheduled advances"
            );
            assert_eq!(demography.ledger.days[&life_day(expires)].emigrated, 1);
        }
        assert_eq!(resumed.hashes(), ctx.g.hashes());

        for update in deadline + 1..=lead + TICKS_PER_SLICE {
            edit_and_update(&mut ctx.g, update);
            edit_and_update(&mut resumed, update);
        }
        assert_eq!(ctx.g.read::<Demography>().slice, expires + 2);
        assert_eq!(resumed.hashes(), ctx.g.hashes());
    }

    #[test]
    fn p10_followup3_expiry_burst_bounds_building_lookups_across_saves() {
        let mut ctx = TestCtx::new();
        ctx.g = Simulation::new_with_options(SimulationOptions {
            terrain_size: crate::NewGameOptions::MIN_TERRAIN_CHUNKS,
            preset: crate::MapPreset::Flat,
            persons_per_agent: 16,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(900.0, 100.0, 0.0)]);
        let origin = ctx.build_house_near(vec2(150.0, 125.0));
        set_capacity(&ctx.g, origin, 0);
        let origin_road = ctx.g.map().get(origin).unwrap().connected_road.unwrap();
        ctx.build_roads(&[vec3(100.0, 1700.0, 0.0), vec3(900.0, 1700.0, 0.0)]);
        let edit_road = ctx
            .g
            .map()
            .roads()
            .keys()
            .find(|&id| id != origin_road)
            .unwrap();
        let edited = dense_homes(&ctx, edit_road, vec2(150.0, 1750.0), 500);
        ctx.build_roads(&[vec3(100.0, 2800.0, 0.0), vec3(900.0, 2800.0, 0.0)]);
        let removed_road = ctx
            .g
            .map()
            .roads()
            .keys()
            .find(|&id| id != origin_road && id != edit_road)
            .unwrap();
        let disconnected = dense_homes(&ctx, removed_road, vec2(150.0, 2850.0), 500);

        activate(&ctx.g);
        let mut unlimited = VacancyBudget::new(usize::MAX);
        super::advance_slices(&mut ctx.g, 0, &mut unlimited);
        place_waiting(&mut ctx.g, 0, &mut unlimited);
        assert!(ctx.g.read::<BuildingInfos>().home_search_initialized());
        for home in edited {
            set_capacity(&ctx.g, home, 0);
        }
        assert_eq!(
            ctx.g
                .map_mut()
                .remove_road(removed_road)
                .unwrap()
                .connected_buildings
                .len(),
            disconnected.len()
        );

        let expires = expiry_slice(0, EMIGRATE_DAYS);
        let cohorts: Vec<_> = (0..32)
            .map(|_| waiting_graduate(&ctx.g, origin, expires))
            .collect();
        ctx.g.write::<Demography>().slice = expires;
        ctx.g.write::<GameTime>().tick = Tick(crate::INITIAL_TICK + expires * TICKS_PER_SLICE);

        let mut resumed = roundtrip_slot(&ctx.g, "p10-expiry-burst-pending").unwrap();
        assert_eq!(resumed.hashes(), ctx.g.hashes());
        let mut reference = roundtrip_slot(&ctx.g, "p10-expiry-burst-reference").unwrap();
        let mut unlimited = VacancyBudget::new(usize::MAX);
        super::advance_slices(&mut reference, expires, &mut unlimited);
        place_waiting(&mut reference, expires, &mut unlimited);
        assert_eq!(
            reference.read::<Demography>().ledger.days[&life_day(expires)].emigrated,
            32
        );

        let cap = placement_inspect_budget(&ctx.g);
        assert_eq!(cap, 16);
        for sim in [&mut ctx.g, &mut resumed] {
            let visited = crate::map::count_building_lookups(|| demography_update(sim));
            assert_eq!(visited, cap, "building lookups during the expiry burst");
            let demography = sim.read::<Demography>();
            assert!(cohorts.iter().all(|id| !demography.cohorts.contains_key(id)));
            assert_eq!(*demography, *reference.read::<Demography>());
            assert_eq!(sim.world().humans.len(), reference.world().humans.len());
        }
        let mut resumed = roundtrip_slot(&resumed, "p10-expiry-burst-remaining").unwrap();
        assert_eq!(resumed.hashes(), ctx.g.hashes());
        for _ in 0..1_000_usize.div_ceil(cap) {
            for sim in [&mut ctx.g, &mut resumed] {
                sim.write::<GameTime>().tick.0 += 1;
                let visited = crate::map::count_building_lookups(|| demography_update(sim));
                assert!(
                    visited <= cap,
                    "visited {visited} buildings with a cap of {cap}"
                );
            }
        }
        assert_eq!(resumed.hashes(), ctx.g.hashes());
    }

    #[test]
    fn p10_r3_vacancy_updates_share_the_placement_budget_across_saves() {
        let mut ctx = TestCtx::new();
        ctx.g = Simulation::new_authored_flat(4, 0).unwrap();
        ctx.g.deactivate_households();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(800.0, 100.0, 0.0)]);
        let road = ctx.g.map().roads().keys().next().unwrap();
        let homes = dense_homes(&ctx, road, vec2(150.0, 150.0), PLACEMENT_INSPECT + 1);
        let origin = homes[0];
        activate(&ctx.g);
        let inspections = |sim: &Simulation| {
            std::mem::take(&mut sim.write::<BuildingInfos>().vacancy_refresh_inspections)
        };
        demography_update(&mut ctx.g);
        assert_eq!(inspections(&ctx.g), PLACEMENT_INSPECT);
        let mut initialized = roundtrip_slot(&ctx.g, "p10-vacancy-initializing").unwrap();
        assert_eq!(initialized.hashes(), ctx.g.hashes());
        for sim in [&mut ctx.g, &mut initialized] {
            sim.write::<GameTime>().tick.0 += 1;
            demography_update(sim);
            assert_eq!(inspections(sim), 1);
        }
        assert_eq!(initialized.hashes(), ctx.g.hashes());

        for &home in &homes {
            ctx.g.write::<GameTime>().tick.0 += 1;
            set_capacity(&ctx.g, home, 0);
            demography_update(&mut ctx.g);
        }
        assert!(ctx.g.read::<Demography>().waiting.is_empty());

        let expires = expiry_slice(0, EMIGRATE_DAYS);
        let first = waiting_graduate(&ctx.g, origin, expires);
        set_capacity(&ctx.g, origin, 1);
        inspections(&ctx.g);
        demography_update(&mut ctx.g);
        let visited = inspections(&ctx.g);
        assert!(
            visited <= PLACEMENT_INSPECT,
            "{visited} vacancy updates at placement"
        );
        assert!(!ctx.g.read::<Demography>().cohorts.contains_key(&first));

        let second = waiting_graduate(&ctx.g, origin, expires);
        // Put both new vacancies at the tail of the batch. Placement can
        // search during refresh, but these homes are still awaiting inspection.
        let destinations = &homes[homes.len() - 2..];
        for &home in &homes {
            set_capacity(&ctx.g, home, u32::from(destinations.contains(&home)));
        }
        ctx.g.write::<GameTime>().tick = Tick(crate::INITIAL_TICK + expires * TICKS_PER_SLICE);
        ctx.g.write::<Demography>().slice = expires;
        let mut reference = roundtrip_slot(&ctx.g, "p10-vacancy-reference").unwrap();
        let mut unlimited = VacancyBudget::new(usize::MAX);
        super::advance_slices(&mut reference, expires, &mut unlimited);
        place_waiting(&mut reference, expires, &mut unlimited);
        assert!(!reference
            .read::<Demography>()
            .cohorts
            .contains_key(&second));
        let expected = reference.world().humans.values().last().unwrap().home.house;
        assert_eq!(expected, destinations[0]);

        demography_update(&mut ctx.g);
        let visited = inspections(&ctx.g);
        assert!(visited > 0 && visited < PLACEMENT_INSPECT);
        assert!(ctx.g.read::<Demography>().waiting.contains(&second));
        assert_eq!(ctx.g.world().humans.len(), 1);
        let mut resumed = roundtrip_slot(&ctx.g, "p10-vacancy-drain").unwrap();
        assert_eq!(resumed.hashes(), ctx.g.hashes());
        for sim in [&mut ctx.g, &mut resumed] {
            inspections(sim);
            sim.write::<GameTime>().tick.0 += 1;
            demography_update(sim);
            assert_eq!(visited + inspections(sim), homes.len());
            assert!(!sim.read::<Demography>().cohorts.contains_key(&second));
            assert_eq!(
                sim.world().humans.values().last().unwrap().home.house,
                expected
            );
        }
        assert_eq!(resumed.hashes(), ctx.g.hashes());
    }

    #[test]
    fn p10_r2_empty_road_edit_keeps_dense_vacancy_search_local() {
        let mut ctx = TestCtx::new();
        ctx.g = Simulation::new_authored_flat(4, 0).unwrap();
        ctx.g.deactivate_households();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(800.0, 100.0, 0.0)]);
        let home_road = ctx.g.map().roads().keys().next().unwrap();
        ctx.build_roads(&[vec3(100.0, 900.0, 0.0), vec3(800.0, 900.0, 0.0)]);
        let empty_road = ctx
            .g
            .map()
            .roads()
            .keys()
            .find(|&id| id != home_road)
            .unwrap();
        dense_homes(&ctx, home_road, vec2(150.0, 150.0), PLACEMENT_INSPECT + 1);
        activate(&ctx.g);
        let pos = vec2(150.0, 150.0);
        let search = |sim: &Simulation| {
            let mut map = sim.map_mut();
            let residences = sim.read::<Residences>();
            let mut infos = sim.write::<BuildingInfos>();
            infos.vacancy_refresh_inspections = 0;
            let mut unlimited = usize::MAX;
            assert!(infos.prepare_vacant_home_search(&mut map, &residences, &mut unlimited));
            let mut budget = PLACEMENT_INSPECT;
            let mut progress = None;
            let homes =
                infos.nearest_vacant_homes(&map, &residences, pos, 1, &mut budget, &mut progress);
            let inspections = PLACEMENT_INSPECT - budget + infos.vacancy_refresh_inspections;
            (homes, progress, inspections)
        };
        let (expected, cursor, _) = search(&ctx.g);
        assert_eq!(expected.len(), 1);
        let revision = ctx.g.map().walking_topology_generation;
        let removed = ctx.g.map_mut().remove_road(empty_road).unwrap();
        assert!(removed.connected_buildings.is_empty());
        assert_ne!(ctx.g.map().walking_topology_generation, revision);
        let (homes, progress, inspections) = search(&ctx.g);
        assert!(
            inspections <= PLACEMENT_INSPECT,
            "{inspections} vacancy inspections"
        );
        assert_eq!((homes, progress), (expected.clone(), cursor));

        let resumed = roundtrip_slot(&ctx.g, "p10-road-vacancies").unwrap();
        let (homes, progress, inspections) = search(&resumed);
        assert!(
            inspections <= PLACEMENT_INSPECT,
            "{inspections} vacancy inspections after reload"
        );
        assert_eq!((homes, progress), (expected, cursor));

        // A road with homes invalidates those homes for the expiry check.
        ctx.g.map_mut().remove_road(home_road).unwrap();
        let resumed = roundtrip_slot(&ctx.g, "p10-disconnected-vacancies").unwrap();
        assert_eq!(resumed.hashes(), ctx.g.hashes());
        for sim in [&ctx.g, &resumed] {
            assert!(search(sim).0.is_empty());
            assert!(!sim.read::<BuildingInfos>().has_vacant_home_near(pos));
        }
    }

    #[test]
    fn p10_fix_expiring_cohort_resumes_search_after_loading() {
        let mut ctx = TestCtx::new();
        ctx.g = Simulation::new_authored_flat(4, 0).unwrap();
        ctx.g.deactivate_households();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(1520.0, 100.0, 0.0)]);
        let home = ctx.build_house_near(vec2(250.0, 130.0));
        let origin = ctx.g.map().get(home).unwrap().door_pos.xy();
        let edge_x = ((origin.x / 128.0).floor() + 8.5) * 128.0;
        let destination = ctx.build_house_near(vec2(edge_x, 130.0));
        set_capacity(&ctx.g, home, 1);
        set_capacity(&ctx.g, destination, 0);
        let (_, cohort) = parent_with_due_cohort(&mut ctx, home);
        let door = ctx.g.map().get(destination).unwrap().door_pos.xy();
        assert_eq!((door.x / 128.0).floor() - (origin.x / 128.0).floor(), 8.0);
        assert_eq!((door.y / 128.0).floor(), (origin.y / 128.0).floor());
        demography_update(&mut ctx.g);
        set_capacity(&ctx.g, destination, 1);
        let expires = expiry_slice(0, EMIGRATE_DAYS);
        ctx.g.write::<GameTime>().tick = Tick(crate::INITIAL_TICK + expires * TICKS_PER_SLICE);
        ctx.g.write::<Demography>().slice = expires;
        demography_update(&mut ctx.g);
        assert!(
            ctx.g.read::<Demography>().cohorts.contains_key(&cohort),
            "cohort emigrated before its search reached ring eight"
        );
        assert!(ctx
            .g
            .read::<Demography>()
            .home_searches
            .contains_key(&cohort));
        ctx.set_residential_demand(10.0);
        crate::souls::add_souls_to_empty_buildings(&mut ctx.g);
        assert_eq!(
            ctx.g.world().humans.len(),
            1,
            "immigration took the reserved vacancy"
        );
        ctx.build_roads(&[vec3(100.0, 600.0, 0.0), vec3(450.0, 600.0, 0.0)]);
        let mut resumed = roundtrip_slot(&ctx.g, "p10-ring").unwrap();
        assert_eq!(ctx.g.hashes(), resumed.hashes());

        for sim in [&mut ctx.g, &mut resumed] {
            sim.write::<GameTime>().tick.0 += DEMOGRAPHY_RUN_TICKS;
            demography_update(sim);
            assert!(!sim.read::<Demography>().cohorts.contains_key(&cohort));
            assert!(
                sim.world()
                    .humans
                    .iter()
                    .any(|(_, human)| human.home.house == destination),
                "resumed scan missed the in-range vacancy"
            );
            assert_eq!(
                sim.read::<Demography>()
                    .ledger
                    .days
                    .last_key_value()
                    .unwrap()
                    .1
                    .emigrated,
                0
            );
        }
        assert_eq!(ctx.g.hashes(), resumed.hashes());
    }

    #[test]
    fn p10_fix_growth_gives_waiting_graduates_first_access_to_housing() {
        use crate::map::{Density, ZoneKind};
        use crate::souls::growth::GROWTH_INTERVAL;

        let mut ctx = TestCtx::new();
        ctx.g = Simulation::new_authored_flat(1, 0).unwrap();
        ctx.g.deactivate_households();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(440.0, 100.0, 0.0)]);
        let home = ctx.build_house_near(vec2(250.0, 130.0));
        set_capacity(&ctx.g, home, 1);
        let (_, cohort) = parent_with_due_cohort(&mut ctx, home);
        demography_update(&mut ctx.g);
        assert!(ctx.g.read::<Demography>().waiting.contains(&cohort));
        let lot_shape = ctx.g.map().lots().values().next().unwrap().shape;
        ctx.g
            .zone_grid_mut()
            .paint(lot_shape, Some(ZoneKind::Residential), Density::Low);
        ctx.g.write::<GameTime>().tick = Tick(GROWTH_INTERVAL - 1);
        let (world, resources) = ctx.g.world_res();
        crate::economy::demand_update(world, resources);
        ctx.set_residential_demand(10.0);
        ctx.g.write::<GameTime>().tick = Tick(GROWTH_INTERVAL);
        assert_ne!(
            (GROWTH_INTERVAL - crate::INITIAL_TICK) % DEMOGRAPHY_RUN_TICKS,
            0
        );

        let mut destination = None;
        Simulation::schedule().execute_observed(&mut ctx.g, |system, sim| {
            if system == "growth_update" {
                let buildings = sim.map();
                let id = buildings
                    .buildings()
                    .keys()
                    .find(|&id| id != home)
                    .expect("growth must open a new residence");
                drop(buildings);
                set_capacity(sim, id, 1);
                destination = Some(id);
            }
        });

        let destination = destination.unwrap();
        assert!(ctx.g.read::<crate::economy::ZoneDemand>().values[&ZoneKind::Residential] > 0.0);
        let graduate = ctx
            .g
            .world()
            .humans
            .iter()
            .find(|(_, human)| human.home.house == destination)
            .map(|(id, _)| id)
            .expect("new home must have a resident");
        let demography = ctx.g.read::<Demography>();
        assert_eq!(
            demography.lives[&graduate].born_life_day, -54,
            "immigration took the new home ahead of the waiting graduate"
        );
        assert_eq!(demography.lives[&graduate].edu, EduLevel::Secondary);
        assert!(!demography.cohorts.contains_key(&cohort));
    }

    #[test]
    fn all_buckets_roll_over_two_elapsed_days() {
        let (mut ctx, home) = city();
        activate(&ctx.g);
        spawn_human(&mut ctx.g, home).unwrap();
        for slice in 0..2 * SLICES_PER_DAY {
            advance_slices(&mut ctx.g, slice);
            let demography = ctx.g.read::<Demography>();
            assert_eq!(demography.slice, slice + 1);
            assert_eq!(demography.stage, SliceStage::Events);
            assert_eq!(demography.cursor, None);
        }
    }

    #[test]
    fn forward_and_backward_calendar_edit_do_not_change_age() {
        let (mut ctx, home) = city();
        activate(&ctx.g);
        let id = spawn_human(&mut ctx.g, home).unwrap();
        let age_now = |sim: &Simulation| {
            let elapsed = sim.read::<Budget>().elapsed_ticks(sim.resources.tick());
            sim.read::<Demography>()
                .age_years(id, life_day(elapsed / TICKS_PER_SLICE))
        };
        let age = age_now(&ctx.g);
        for tick in [100 * prototypes::TICKS_PER_DAY, 1] {
            ctx.g
                .apply_commands([&WorldCommand::SetGameTime(GameTime::new(Tick(tick)))]);
            assert_eq!(age_now(&ctx.g), age);
        }
    }

    #[test]
    fn slice_membership_matches_live_agents() {
        let (mut ctx, home) = city();
        let (parent, cohort) = dependent(&mut ctx, home, 0);
        orphan(&mut ctx.g, parent);
        let mut demography = ctx.g.write::<Demography>();
        demography.rebuild_indexes();
        let members: Vec<_> = demography.buckets.iter().flatten().copied().collect();
        assert!(ctx.g.world().humans.is_empty());
        assert!(demography.lives.is_empty());
        assert_eq!(members, [Member::Cohort(cohort)]);
    }

    #[test]
    fn underage_orphan_with_vacancy_is_never_placed() {
        let (mut ctx, home) = city();
        let (parent, cohort) = dependent(&mut ctx, home, 0);
        orphan(&mut ctx.g, parent);
        demography_update(&mut ctx.g);
        assert!(ctx.g.world().humans.is_empty());
        assert!(matches!(
            ctx.g.read::<Demography>().cohorts[&cohort].stage,
            CohortStage::Ward { .. }
        ));
    }

    #[test]
    fn orphan_ward_keeps_schooling_and_becomes_waiting_at_come_of_age() {
        let (mut ctx, home) = city();
        let (parent, cohort) = dependent(&mut ctx, home, -53);
        let school_days = 24;
        ctx.g
            .write::<Demography>()
            .cohorts
            .get_mut(&cohort)
            .unwrap()
            .school_days = school_days;
        orphan(&mut ctx.g, parent);
        assert_eq!(
            ctx.g.read::<Demography>().cohorts[&cohort].school_days,
            school_days
        );

        while ctx.g.read::<Demography>().slice <= SLICES_PER_DAY {
            advance_slices(&mut ctx.g, SLICES_PER_DAY);
        }
        let demography = ctx.g.read::<Demography>();
        assert!(matches!(
            demography.cohorts[&cohort].stage,
            CohortStage::Waiting { orphan: true, .. }
        ));
        assert_eq!(demography.cohorts[&cohort].edu, EduLevel::Secondary);
        assert_eq!(demography.cohorts[&cohort].come_of_age, None);
        assert_eq!(demography.stale_events, 0);
    }

    #[test]
    fn ward_expiry_before_graduation_retires_its_event_and_leaves_no_dangling_key() {
        let (mut ctx, home) = city();
        let (parent, cohort) = dependent(&mut ctx, home, 0);
        let key = ctx.g.read::<Demography>().cohorts[&cohort]
            .come_of_age
            .unwrap();
        orphan(&mut ctx.g, parent);
        let expires = expiry_slice(0, WARD_MAX_DAYS);
        while ctx.g.read::<Demography>().slice <= expires {
            advance_slices(&mut ctx.g, expires);
        }
        let demography = ctx.g.read::<Demography>();
        assert!(!demography.cohorts.contains_key(&cohort));
        assert!(!demography.due.contains_key(&key));
        assert!(demography.expiry.is_empty());
        assert_eq!(demography.ledger.days[&WARD_MAX_DAYS].wards_emigrated, 1);
    }

    #[test]
    fn rehome_refreshes_position_used_when_a_parent_is_removed() {
        let (mut ctx, home) = city();
        let (parent, cohort) = dependent(&mut ctx, home, 0);
        let destination = ctx.build_house_near(vec2(300.0, 130.0));
        ctx.remove_fixture_building(home);
        let door = ctx.g.map().get(destination).unwrap().door_pos.xy();
        assert_eq!(ctx.g.get(parent).unwrap().home.house, destination);
        assert_eq!(ctx.g.read::<Demography>().lives[&parent].home_pos, door);

        let map_only_removed = ctx.g.map_mut().remove_building(destination);
        assert!(map_only_removed.is_some());
        orphan(&mut ctx.g, parent);
        assert!(matches!(
            ctx.g.read::<Demography>().cohorts[&cohort].stage,
            CohortStage::Ward { last_pos, origin, .. } if last_pos == door && origin == destination
        ));
    }

    #[test]
    fn every_human_removal_path_reaches_human_dropped() {
        for path in 0..4 {
            let (mut ctx, home) = city();
            let (id, cohort) = dependent(&mut ctx, home, 0);
            let (door, graduation, adult_events) = {
                let demography = ctx.g.read::<Demography>();
                let life = &demography.lives[&id];
                (
                    life.home_pos,
                    demography.cohorts[&cohort].come_of_age.unwrap(),
                    [life.retire_event.unwrap(), life.senior_event.unwrap()],
                )
            };
            assert!(post_exists(&ctx.g, id));
            match path {
                0 => ctx.g.read::<ParCommandBuffer<HumanEnt>>().kill(id),
                1 => lifecycle::despawn_human(&mut ctx.g, id),
                2 => {
                    let door = ctx.g.map().get(home).unwrap().door_pos;
                    assert_eq!(
                        residence::evict_residents(&mut ctx.g, home, door, true),
                        [id]
                    );
                }
                3 => ctx.remove_fixture_building(home),
                _ => unreachable!(),
            }
            drain_commands(&mut ctx.g);
            assert!(ctx.g.get(id).is_none());
            assert!(
                !post_exists(&ctx.g, id),
                "job application survived path {path}"
            );
            let demography = ctx.g.read::<Demography>();
            assert!(
                !demography.lives.contains_key(&id),
                "life survived path {path}"
            );
            assert!(adult_events
                .iter()
                .all(|key| !demography.due.contains_key(key)));
            assert!(matches!(demography.cohorts[&cohort].stage,
                CohortStage::Ward { last_pos, origin, .. } if last_pos == door && origin == home));
            assert_eq!(demography.cohorts[&cohort].come_of_age, Some(graduation));
            assert_eq!(demography.due[&graduation], LifeEvent::ComeOfAge(cohort));
        }
    }

    #[test]
    fn come_of_age_events_are_in_bijection_with_dependent_and_ward_cohorts() {
        let (mut ctx, home) = city();
        let (parent, cohort) = dependent(&mut ctx, home, 0);
        for orphaned in [false, true] {
            if orphaned {
                orphan(&mut ctx.g, parent);
            }
            let demography = ctx.g.read::<Demography>();
            let key = demography.cohorts[&cohort].come_of_age.unwrap();
            assert_eq!(demography.due[&key], LifeEvent::ComeOfAge(cohort));
            assert_eq!(
                demography
                    .due
                    .values()
                    .filter(|event| matches!(event, LifeEvent::ComeOfAge(_)))
                    .count(),
                1
            );
            assert_eq!(demography.stale_events, 0);
        }
    }

    fn synthetic_id(index: u32) -> HumanID {
        HumanID::from(KeyData::from_ffi(1_u64 << 32 | u64::from(index)))
    }

    fn mid_bucket_test(remove_previous: bool, insert_next: bool) {
        let (mut ctx, _) = city();
        activate(&ctx.g);
        let ids: Vec<_> = (1..)
            .map(synthetic_id)
            .filter(|&id| Member::Human(id).bucket() == 0)
            .take(2 * VISIT_BUDGET + 5)
            .collect();
        let new_index = VISIT_BUDGET + 1;
        let life = Life {
            born_life_day: -54,
            edu: EduLevel::None,
            adult_edu_days: 0,
            flags: 0,
            cohorts: [None; 3],
            retire_event: None,
            senior_event: None,
            home_pos: Vec2::ZERO,
        };
        for (index, &id) in ids.iter().enumerate() {
            if !insert_next || index != new_index {
                ctx.g.write::<Demography>().lives.insert(id, life.clone());
            }
        }
        advance_slices(&mut ctx.g, 0);
        assert_eq!(
            ctx.g.read::<Demography>().cursor,
            Some(Member::Human(ids[VISIT_BUDGET - 1]))
        );

        let bytes = Bincode::encode(&*ctx.g.read::<Demography>()).unwrap();
        let mut decoded = WireReader::decode::<Demography>(&bytes).unwrap();
        if remove_previous {
            decoded.lives.remove(&ids[0]);
        }
        if insert_next {
            decoded.lives.insert(ids[new_index], life);
        }
        ctx.g.insert(decoded);
        advance_slices(&mut ctx.g, 0);
        assert_eq!(
            ctx.g.read::<Demography>().cursor,
            Some(Member::Human(ids[2 * VISIT_BUDGET - 1]))
        );
        advance_slices(&mut ctx.g, 0);
        assert_eq!(ctx.g.read::<Demography>().slice, 1);
    }

    #[test]
    fn mid_bucket_checkpoint_resumes_pending_visits_after_an_earlier_member_dies() {
        mid_bucket_test(true, false);
    }

    #[test]
    fn mid_bucket_checkpoint_resumes_pending_visits_after_a_new_member_spawns() {
        mid_bucket_test(false, true);
    }

    #[test]
    fn schooling_resumes_pending_visits_after_slot_reload() {
        use crate::map_dynamic::CoverageGrid;
        use crate::souls::education::ADULT_SEC_DAYS;
        use prototypes::ServiceKind;

        let (mut ctx, old_home) = city();
        let home = ctx.build_house_near(vec2(150.0, 130.0));
        let ward_home = ctx.build_house_near(vec2(350.0, 130.0));
        set_capacity(&ctx.g, home, 1);
        activate(&ctx.g);
        let parent = spawn_adult(
            &mut ctx.g,
            old_home,
            AdultSpec {
                born_life_day: -COME_OF_AGE_YEARS * i64::from(LIFE_YEAR_DAYS),
                edu: EduLevel::Primary,
            },
        )
        .unwrap();
        let bucket = Member::Human(parent).bucket();
        let mut ids = (0..)
            .map(CohortId)
            .filter(|&id| Member::Cohort(id).bucket() == bucket);
        let dependent = ids.next().unwrap();
        let wards: Vec<_> = ids.take(VISIT_BUDGET - 1).collect();
        let pending_ward = *wards.last().unwrap();
        let cursor = Some(Member::Cohort(wards[wards.len() - 2]));
        let slice = 6 * u64::from(LIFE_YEAR_DAYS) * SLICES_PER_DAY + bucket;
        ctx.g
            .world
            .edit_human(parent, |human| human.home.house = home);
        ctx.g
            .write::<BuildingInfos>()
            .add_resident(home, SoulID::Human(parent));
        ctx.g.write::<CoverageGrid>().by_kind.insert(
            ServiceKind::School,
            [(old_home, 29.9), (home, 30.0), (ward_home, 65.0)].into(),
        );

        {
            let map = ctx.g.map();
            let mut demography = ctx.g.write::<Demography>();
            demography.slice = slice;
            demography.next_cohort = dependent.0;
            demography.record_birth(parent, 0);
            demography.cohorts.get_mut(&dependent).unwrap().n = 3;
            demography.lives.get_mut(&parent).unwrap().adult_edu_days = ADULT_SEC_DAYS - 2;
            let due = birthday_slice(0, COME_OF_AGE_YEARS).unwrap();
            // The parent and Dependent visit first, then uncovered Wards fill the
            // slice's visit budget and leave the covered Ward pending.
            for id in wards {
                let origin = if id == pending_ward {
                    ward_home
                } else {
                    old_home
                };
                let come_of_age = demography.schedule(due, LifeEvent::ComeOfAge(id)).unwrap();
                demography.cohorts.insert(
                    id,
                    Cohort {
                        born_life_day: 0,
                        n: 1,
                        school_days: 0,
                        edu: EduLevel::None,
                        stage: CohortStage::Ward {
                            since_slice: slice,
                            expires_slice: expiry_slice(slice, WARD_MAX_DAYS),
                            origin,
                            last_pos: map.get(origin).unwrap().door_pos.xy(),
                        },
                        come_of_age: Some(come_of_age),
                    },
                );
            }
            demography.next_cohort = pending_ward.0 + 1;
            demography.rebuild_indexes();
        }
        ctx.g.write::<GameTime>().tick = Tick(crate::INITIAL_TICK + slice * TICKS_PER_SLICE);
        demography_update(&mut ctx.g);
        {
            let demography = ctx.g.read::<Demography>();
            assert_eq!(demography.stage, SliceStage::Visits);
            assert_eq!(demography.cursor, cursor);
            let cohort = &demography.cohorts[&dependent];
            assert_eq!(
                cohort.school_days, 1,
                "the current home covers the Dependent"
            );
            assert_eq!(cohort.n, 3);
            assert_eq!(cohort.edu, EduLevel::None);
            assert!(cohort.come_of_age.is_some());
            assert_eq!(demography.cohorts[&pending_ward].school_days, 0);
            assert_eq!(demography.lives[&parent].adult_edu_days, ADULT_SEC_DAYS - 1);
        }
        let mut resumed = roundtrip_slot(&ctx.g, "p10-school-visits").unwrap();
        assert_eq!(resumed.read::<Demography>().cursor, cursor);
        for sim in [&mut ctx.g, &mut resumed] {
            demography_update(sim);
            {
                let demography = sim.read::<Demography>();
                assert_eq!(demography.slice, slice + 1);
                assert_eq!(demography.cohorts[&dependent].school_days, 1);
                assert_eq!(demography.cohorts[&pending_ward].school_days, 1);
                assert!(demography.cohorts.iter().all(|(&id, cohort)| {
                    id == dependent || id == pending_ward || cohort.school_days == 0
                }));
                assert_eq!(demography.lives[&parent].adult_edu_days, ADULT_SEC_DAYS - 1);
            }
            let next_day = slice + SLICES_PER_DAY;
            sim.write::<GameTime>().tick = Tick(crate::INITIAL_TICK + next_day * TICKS_PER_SLICE);
            for _ in 0..=SLICES_PER_DAY.div_ceil(VISIT_BUDGET as u64) {
                demography_update(sim);
            }
            let demography = sim.read::<Demography>();
            assert_eq!(demography.slice, next_day + 1);
            assert_eq!(demography.cohorts[&dependent].school_days, 2);
            assert_eq!(demography.cohorts[&pending_ward].school_days, 2);
            assert_eq!(demography.lives[&parent].adult_edu_days, ADULT_SEC_DAYS);
            assert_eq!(demography.lives[&parent].edu, EduLevel::Secondary);
        }
        assert_eq!(ctx.g.hashes(), resumed.hashes());
    }

    #[test]
    fn overdue_graduation_and_parent_departure_on_different_slices_keep_chronology() {
        let (mut ctx, home) = city();
        let (parent, cohort) = dependent(&mut ctx, home, -53);
        ctx.g.write::<Demography>().departures.insert(parent);

        while ctx.g.read::<Demography>().slice <= SLICES_PER_DAY {
            advance_slices(&mut ctx.g, SLICES_PER_DAY);
        }
        let demography = ctx.g.read::<Demography>();
        assert!(ctx.g.get(parent).is_none());
        assert_eq!(demography.ledger.days[&0].deaths, 1);
        assert!(matches!(
            demography.cohorts[&cohort].stage,
            CohortStage::Waiting {
                orphan: true,
                since_slice: SLICES_PER_DAY,
                ..
            }
        ));
    }

    #[test]
    fn late_visit_uses_slice_life_day_not_elapsed() {
        let (mut ctx, home) = city();
        activate(&ctx.g);
        set_capacity(&ctx.g, home, 3);
        let id = spawn_human(&mut ctx.g, home).unwrap();
        let day = (0..)
            .find(|&day| roll(0, day, id.data().as_ffi(), BIRTH, BIRTH_PER_DAY, 1000))
            .unwrap();
        let bucket = Member::Human(id).bucket();
        {
            let mut demography = ctx.g.write::<Demography>();
            demography.slice = day as u64 * SLICES_PER_DAY + bucket;
            let life = demography.lives.get_mut(&id).unwrap();
            life.born_life_day = day - 20 * i64::from(LIFE_YEAR_DAYS);
            for key in [life.retire_event.take(), life.senior_event.take()]
                .into_iter()
                .flatten()
            {
                demography.due.remove(&key);
            }
        }
        let target = (day as u64 + 100) * SLICES_PER_DAY + bucket;
        *ctx.g.write::<GameTime>() =
            GameTime::new(Tick(crate::INITIAL_TICK + target * TICKS_PER_SLICE));
        advance_slices(&mut ctx.g, target);
        assert_eq!(
            ctx.g.read::<Demography>().cohorts[&CohortId(0)].born_life_day,
            day
        );
    }

    #[test]
    fn flush_blocks_slice_advance_until_drained() {
        let (mut ctx, _) = city();
        activate(&ctx.g);
        {
            let mut demography = ctx.g.write::<Demography>();
            demography.stage = SliceStage::Flush;
            demography
                .departures
                .extend((1..=FLUSH_BATCH as u32 + 1).map(synthetic_id));
        }
        advance_slices(&mut ctx.g, 0);
        {
            let demography = ctx.g.read::<Demography>();
            assert_eq!(demography.stage, SliceStage::Flush);
            assert_eq!(demography.slice, 0);
            assert_eq!(demography.departures.len(), 1);
        }
        let checkpoint = Bincode::encode(&*ctx.g.read::<Demography>()).unwrap();
        ctx.g
            .insert(WireReader::decode::<Demography>(&checkpoint).unwrap());
        advance_slices(&mut ctx.g, 0);
        assert_eq!(ctx.g.read::<Demography>().slice, 1);
        assert!(ctx.g.read::<Demography>().departures.is_empty());
    }

    #[test]
    fn p10_fix_catchup_drains_owned_cars_between_departure_slices() {
        use crate::transportation::{spawn_parked_vehicle, VehicleKind};

        let (mut ctx, home) = city();
        set_capacity(&ctx.g, home, 3);
        activate(&ctx.g);
        let first = spawn_human(&mut ctx.g, home).unwrap();
        let second = spawn_human(&mut ctx.g, home).unwrap();
        let later = spawn_human(&mut ctx.g, home).unwrap();
        let cars: Vec<_> = [first, second]
            .into_iter()
            .map(|id| {
                if let Some(car) = ctx.g.get(id).unwrap().router.personal_car {
                    return car;
                }
                let pos = ctx.g.get(id).unwrap().trans.pos;
                let car = spawn_parked_vehicle(&mut ctx.g, VehicleKind::Car, pos).unwrap();
                ctx.g.world.humans[id].router.personal_car = Some(car);
                car
            })
            .collect();
        let seed = ctx.g.read::<SimulationOptions>().seed;
        let day = (0..)
            .find(|&day| mortality_roll(seed, day, later, SENIOR_DEATH, SENIOR_CHECK_PER_YEAR, 1))
            .unwrap();
        let later_slice = day as u64 * SLICES_PER_DAY + 1;
        {
            let mut demography = ctx.g.write::<Demography>();
            demography.slice = later_slice - 1;
            demography.stage = SliceStage::Flush;
            demography.departures.extend([first, second]);
            let old = demography.lives[&later].senior_event.unwrap();
            let next = (later_slice, old.1);
            let event = demography.due.remove(&old).unwrap();
            demography.due.insert(next, event);
            demography.lives.get_mut(&later).unwrap().senior_event = Some(next);
        }

        advance_slices(&mut ctx.g, later_slice);

        assert!(ctx.g.world().humans.is_empty());
        assert!(
            cars.into_iter().all(|car| ctx.g.get(car).is_none()),
            "owned cars survived the catch-up flush"
        );
        assert!(ctx.g.world.departing.is_none());
        let demography = ctx.g.read::<Demography>();
        assert_eq!(demography.slice, later_slice + 1);
        assert_eq!(demography.ledger.days[&day].deaths, 3);
    }

    #[test]
    fn backlog_multiplier_is_deterministic_and_never_drops_work() {
        let (mut ctx, _) = city();
        activate(&ctx.g);
        let target = 20 * SLICES_PER_DAY;
        advance_slices(&mut ctx.g, target);
        assert_eq!(ctx.g.read::<Demography>().slice, (4 * VISIT_BUDGET) as u64);
        let checkpoint = Bincode::encode(&*ctx.g.read::<Demography>()).unwrap();
        let (mut resumed, _) = city();
        resumed
            .g
            .insert(WireReader::decode::<Demography>(&checkpoint).unwrap());
        while ctx.g.read::<Demography>().slice <= target {
            advance_slices(&mut ctx.g, target);
            advance_slices(&mut resumed.g, target);
        }
        assert_eq!(ctx.g.read::<Demography>().slice, target + 1);
        assert_eq!(*ctx.g.read::<Demography>(), *resumed.g.read::<Demography>());
    }

    #[test]
    fn placement_cursor_is_fair_across_blocked_cohorts() {
        let (mut ctx, home) = city();
        activate(&ctx.g);
        spawn_human(&mut ctx.g, home).unwrap();
        let count = PLACEMENT_ATTEMPTS + 1;
        {
            let mut demography = ctx.g.write::<Demography>();
            demography.next_cohort = count as u64;
            for index in 0..count {
                demography.cohorts.insert(
                    CohortId(index as u64),
                    Cohort {
                        born_life_day: -54,
                        n: 1,
                        school_days: 0,
                        edu: EduLevel::None,
                        stage: CohortStage::Waiting {
                            since_slice: 0,
                            expires_slice: SLICES_PER_DAY,
                            origin: home,
                            last_pos: Vec2::ZERO,
                            orphan: false,
                        },
                        come_of_age: None,
                    },
                );
            }
            demography.rebuild_indexes();
        }
        let mut budget = VacancyBudget::new(PLACEMENT_INSPECT);
        place_waiting(&mut ctx.g, 0, &mut budget);
        assert_eq!(
            ctx.g.read::<Demography>().placement_cursor,
            Some(CohortId(PLACEMENT_ATTEMPTS as u64 - 1))
        );
        let destination = ctx.build_house_near(vec2(300.0, 130.0));
        set_capacity(&ctx.g, destination, 1);
        budget = VacancyBudget::new(PLACEMENT_INSPECT);
        place_waiting(&mut ctx.g, 0, &mut budget);
        let demography = ctx.g.read::<Demography>();
        assert!(!demography
            .cohorts
            .contains_key(&CohortId(PLACEMENT_ATTEMPTS as u64)));
        assert_eq!(demography.cohorts.len(), count - 1);
    }
}
