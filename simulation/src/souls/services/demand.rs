use std::collections::{BTreeMap, BTreeSet};
use std::io;
use std::ops::Bound::{self, Excluded, Included, Unbounded};
use std::sync::{Arc, Mutex, MutexGuard, Weak};

use common::saveload::{Bincode, DecodeLimits, Encoder};
use geom::Vec2;
use prototypes::{ServiceID, Tick, TICKS_PER_HOUR, TICKS_PER_MINUTE};
use serde::de::{DeserializeSeed, Error, MapAccess, SeqAccess, Visitor};
use serde::{Deserialize, Deserializer, Serialize};
use slotmapd::Key;

use crate::map::{Building, BuildingID};
use crate::map_dynamic::{BuildingInfos, EnvGrid};
use crate::souls::events::elapsed_tick;
use crate::souls::lifecycle::ClosureSweeps;
use crate::{HumanID, PopulationScale, Simulation, SoulID};

use super::health::{clinic_spec, Conditions};

pub use super::garbage::GarbageFleet;
use super::garbage::WasteBook;

pub const SITES_PER_TICK: usize = 256;
pub const PERSON_ROLLS_PER_TICK: usize = 1024;
const MINUTES_PER_HOUR: u64 = 60;
const ELAPSED_CLOCK: u8 = 1;
const WASTE_BOOK: u8 = 2;
const HEALTH_CASES: u8 = 3;
const CLOSING_CLINICS: u8 = 4;
const ONSET_HISTORY: u8 = 5;
const INJURY_TIMES: u8 = 6;
const HEALTH_PROGRESS: u8 = 7;
const ONSET_DEPARTURES: u8 = 8;
const ONSET_CLEANUP: u8 = 9;
const ONE: u128 = 1 << 64;
pub(super) const HEALTH_ONSET: u64 = 0x6845_414c_5448_4f4e;
const HEALTH_PICK: u64 = 0x6845_414c_5448_504b;

type CohortKey = (u8, BuildingID);

#[derive(Default)]
pub struct PoliceFleet;

#[derive(Default)]
pub struct ServiceDemand {
    state: Arc<Mutex<State>>,
}

/// The map holds a weak observing handle. The cohort and its clock belong to
/// ServiceDemand and follow the resource when a different map is installed.
#[derive(Clone, Debug, Default)]
pub(crate) struct SiteObserver(Weak<Mutex<State>>);

impl SiteObserver {
    pub(crate) fn inserted(&self, building: &Building) {
        if let Some(state) = self.0.upgrade() {
            let mut state = state.lock().unwrap();
            state.clinics.insert(building);
            if !is_cohort_member(building) {
                return;
            }
            let key = cohort_key(building.id);
            if state.cohorts.insert(key) && state.saved.origin.is_some() {
                let now = state.now;
                state.saved.inserted.insert(building.id, now);
                if state.saved.owes_in_current_bucket(key) {
                    state.unstarted += 1;
                }
            }
        }
    }

    pub(crate) fn resident_changed(&self, site: BuildingID, resident: SoulID, was_present: bool) {
        if let Some(state) = self.0.upgrade() {
            let mut state = state.lock().unwrap();
            let now = state.now;
            let after_walk = state.walked_at == Some(now);
            if let Some(minute) = state
                .pending_site_minute(site, now, after_walk)
                .filter(|_| state.cohorts.contains(cohort_key(site)))
            {
                state
                    .history
                    .record_resident((minute, site), resident, was_present);
            }
        }
    }

    pub(crate) fn removed(&self, site: BuildingID) {
        if let Some(state) = self.0.upgrade() {
            let mut state = state.lock().unwrap();
            state.clinics.remove(site);
            let key = cohort_key(site);
            if state.cohorts.remove(key)
                && state.saved.origin.is_some()
                && state.saved.owes_in_current_bucket(key)
            {
                state.unstarted -= 1;
            }
            state.saved.inserted.remove(&site);
            if let Some(minute) = state.pending_site_minute(site, state.now, true) {
                state.history.retire_site((minute, site));
            }
            if let Some(visit) = state.saved.active.filter(|visit| visit.site == site) {
                state.history.retire_site((visit.minute, site));
                state.saved.active = None;
            }
        }
    }
}

#[derive(Default)]
struct State {
    saved: DemandSnapshot,
    cohorts: Cohorts,
    clinics: ClinicGrid,
    unstarted: usize,
    injury_sites: BTreeSet<(HumanID, BuildingID)>,
    injury_order: BTreeSet<(Tick, BuildingID)>,
    now: Tick,
    walked_at: Option<Tick>,
    history: OnsetHistory,
    #[cfg(test)]
    person_budget: Option<usize>,
}

/// Before-images for owed hourly visits and exact-tick collapse rolls.
#[derive(Default, Serialize, Deserialize)]
pub(super) struct OnsetHistory {
    site: BTreeMap<(u64, BuildingID), SiteInputs>,
    pollution: BTreeMap<Tick, BTreeMap<(i32, i32), f32>>,
    ended_cases: BTreeMap<HumanID, (Tick, Tick)>,
    #[serde(skip)]
    ended_at: BTreeSet<(Tick, HumanID)>,
    #[serde(skip)]
    departures: BTreeMap<HumanID, Tick>,
    #[serde(skip)]
    departures_at: BTreeSet<(Tick, HumanID)>,
    #[serde(skip)]
    cleanup: std::collections::VecDeque<BTreeMap<SoulID, bool>>,
    #[serde(skip)]
    owed_residents: BTreeMap<HumanID, usize>,
}

#[derive(Default, Serialize, Deserialize)]
pub(super) struct SiteInputs {
    pub(super) residents: BTreeMap<SoulID, bool>,
    pub(super) overflow: Option<bool>,
}

impl OnsetHistory {
    fn is_empty(&self) -> bool {
        self.site.is_empty() && self.pollution.is_empty() && self.ended_cases.is_empty()
    }

    fn record_resident(&mut self, site: (u64, BuildingID), resident: SoulID, was_present: bool) {
        use std::collections::btree_map::Entry;
        if let Entry::Vacant(entry) = self.site.entry(site).or_default().residents.entry(resident) {
            entry.insert(was_present);
            if let SoulID::Human(person) = resident {
                if was_present {
                    *self.owed_residents.entry(person).or_default() += 1;
                }
            }
        }
    }

    fn retire_site(&mut self, site: (u64, BuildingID)) {
        if let Some(inputs) = self.site.remove(&site) {
            if !inputs.residents.is_empty() {
                self.cleanup.push_back(inputs.residents);
            }
        }
    }

    fn clean_residents(&mut self, minute: u64, budget: &mut PersonBudget) {
        loop {
            let resident = if let Some(residents) = self.cleanup.front_mut() {
                if !budget.take() {
                    break;
                }
                let resident = residents.pop_first().unwrap();
                if residents.is_empty() {
                    self.cleanup.pop_front();
                }
                resident
            } else if let Some(mut inputs) = self
                .site
                .first_entry()
                .filter(|entry| entry.key().0 < minute)
            {
                if !budget.take() {
                    break;
                }
                let resident = inputs.get_mut().residents.pop_first();
                if inputs.get().residents.is_empty() {
                    inputs.remove();
                }
                let Some(resident) = resident else { continue };
                resident
            } else {
                break;
            };
            if let (SoulID::Human(person), true) = resident {
                let count = self.owed_residents.get_mut(&person).unwrap();
                *count -= 1;
                if *count == 0 {
                    self.owed_residents.remove(&person);
                }
            }
        }
    }

    fn expire_pollution(&mut self, minute: u64) {
        let due = Tick(minute.saturating_mul(TICKS_PER_MINUTE));
        while self
            .pollution
            .first_key_value()
            .is_some_and(|(&at, _)| at <= due)
        {
            self.pollution.pop_first();
        }
    }

    fn expire_recoveries(&mut self, through: Tick) {
        while self
            .departures_at
            .first()
            .is_some_and(|&(at, _)| at <= through)
        {
            let (_, person) = self.departures_at.pop_first().unwrap();
            self.departures.remove(&person);
        }
        while self.ended_at.first().is_some_and(|&(at, _)| at <= through) {
            let (_, person) = self.ended_at.pop_first().unwrap();
            self.ended_cases.remove(&person);
        }
    }

    fn record_case_end(&mut self, person: HumanID, since: Tick, end: Tick) {
        if let Some((_, previous_end)) = self.ended_cases.insert(person, (since, end)) {
            self.ended_at.remove(&(previous_end, person));
        }
        self.ended_at.insert((end, person));
    }

    pub(super) fn record_departed_pick(&mut self, person: HumanID, since: Tick) -> bool {
        let Some(&end) = self.departures.get(&person).filter(|&&end| since < end) else {
            return false;
        };
        self.departures.remove(&person);
        self.departures_at.remove(&(end, person));
        self.record_case_end(person, since, end);
        true
    }

    pub(super) fn site(&self, visit: &Visit) -> Option<&SiteInputs> {
        self.site.get(&(visit.minute, visit.site))
    }

    pub(super) fn pollution(&self, now: Tick, center: Vec2, env: &EnvGrid) -> f32 {
        self.pollution
            .range((Excluded(now), Unbounded))
            .next()
            .map_or_else(
                || env.pollution_at(center),
                |(_, old)| {
                    old.get(&EnvGrid::cell_at(center))
                        .copied()
                        .unwrap_or_default()
                },
            )
    }

    pub(super) fn sick_at(&self, at: Tick, person: HumanID) -> bool {
        self.ended_cases
            .get(&person)
            .is_some_and(|&(since, end)| since <= at && at < end)
    }

    fn valid(&self, saved: &DemandSnapshot, sim: &Simulation, now: Tick) -> bool {
        let due = Tick(saved.next_minute.saturating_mul(TICKS_PER_MINUTE));
        self.site.iter().all(|(&(minute, site), inputs)| {
            !site.is_null()
                && minute <= now.0 / TICKS_PER_MINUTE
                && cohort_key(site).0 as u64 == minute % MINUTES_PER_HOUR
                && (minute < saved.next_minute
                    || sim.map().get(site).is_some_and(eligible_for_health)
                        && (minute > saved.next_minute
                            || Some(site) > saved.after
                            || saved.active.is_some_and(|visit| visit.site == site)))
                && (inputs.overflow.is_some() || !inputs.residents.is_empty())
                && inputs
                    .residents
                    .keys()
                    .all(|resident| matches!(resident, SoulID::Human(person) if !person.is_null()))
        }) && self.pollution.iter().all(|(&at, cells)| {
            at > due
                && at <= now
                && cells
                    .values()
                    .all(|value| value.is_finite() && *value >= 0.0)
        }) && self.ended_cases.iter().all(|(&person, &(since, end))| {
            !person.is_null() && since < end && end.0 <= now.0.saturating_add(1)
        })
    }
}

/// Each clinic is indexed once, in cells at least as wide as its catchment
/// radius. A query probes the nine adjacent cells of each occupied size.
#[derive(Default)]
struct ClinicGrid {
    levels: BTreeMap<u8, BTreeMap<(i32, i32), BTreeSet<BuildingID>>>,
    locations: BTreeMap<BuildingID, (u8, (i32, i32))>,
}

impl ClinicGrid {
    fn cell(position: Vec2, level: u8) -> (i32, i32) {
        let width = f32::from_bits(u32::from(level) << 23);
        let point = (position / width).floor();
        (point.x as i32, point.y as i32)
    }

    fn insert(&mut self, building: &Building) {
        let Some((_, radius, _)) = clinic_spec(building) else {
            return;
        };
        // Choose the next power of two, starting at one metre. A radius
        // above the largest finite power of two shares the infinite cell.
        let bits = radius.abs().max(1.0).to_bits();
        let level = ((bits + 0x7f_ffff) >> 23) as u8;
        let cell = Self::cell(building.door_pos.xy(), level);
        self.locations.insert(building.id, (level, cell));
        self.levels
            .entry(level)
            .or_default()
            .entry(cell)
            .or_default()
            .insert(building.id);
    }

    fn remove(&mut self, site: BuildingID) {
        let Some((level, cell)) = self.locations.remove(&site) else {
            return;
        };
        let cells = self.levels.get_mut(&level).unwrap();
        let sites = cells.get_mut(&cell).unwrap();
        sites.remove(&site);
        if sites.is_empty() {
            cells.remove(&cell);
        }
        if cells.is_empty() {
            self.levels.remove(&level);
        }
    }

    fn find(
        &self,
        position: Vec2,
        range: (Bound<BuildingID>, Bound<BuildingID>),
        mut accept: impl FnMut(BuildingID) -> bool,
    ) -> Option<BuildingID> {
        let mut next = None;
        for (&level, cells) in &self.levels {
            let (x, y) = Self::cell(position, level);
            for column in x.saturating_sub(1)..=x.saturating_add(1) {
                for row in y.saturating_sub(1)..=y.saturating_add(1) {
                    if let Some(site) = cells.get(&(column, row)).and_then(|sites| {
                        sites
                            .range(range)
                            .take_while(|&&site| next.is_none_or(|old| site < old))
                            .find(|&&site| accept(site))
                            .copied()
                    }) {
                        next = Some(next.map_or(site, |old: BuildingID| old.min(site)));
                    }
                }
            }
        }
        next
    }
}

#[derive(Clone, Default, Serialize, Deserialize)]
struct DemandSnapshot {
    origin: Option<Tick>,
    next_minute: u64,
    after: Option<BuildingID>,
    active: Option<Visit>,
    #[serde(deserialize_with = "decode_site_map")]
    inserted: BTreeMap<BuildingID, Tick>,
    #[serde(deserialize_with = "decode_injury_map")]
    injuries: BTreeMap<BuildingID, Injuries>,
    rolls_dropped: u64,
    injury_skipped: u64,
}

impl DemandSnapshot {
    fn owes_in_current_bucket(&self, (bucket, site): CohortKey) -> bool {
        u64::from(bucket) == self.next_minute % MINUTES_PER_HOUR && Some(site) > self.after
    }

    fn skip_injuries(&mut self, count: usize) {
        self.injury_skipped = self.injury_skipped.saturating_add(count as u64);
    }

    fn encode(&self, output: &mut impl io::Write) -> io::Result<()> {
        Bincode::encode_writer(self, &mut *output)?;
        if self.origin.is_some() {
            Bincode::encode_writer(&ELAPSED_CLOCK, output)?;
        }
        Ok(())
    }
}

#[derive(Clone, Serialize)]
struct Injuries {
    hour: u64,
    people: BTreeSet<HumanID>,
    #[serde(skip)]
    at: Option<Tick>,
}

impl Injuries {
    fn ordered_at(&self) -> Tick {
        // Earlier saves retain only the hour and gave injuries priority.
        self.at.unwrap_or(Tick(self.hour * TICKS_PER_HOUR))
    }
}

// Restore supplies compact ordered chunks during the existing prototype
// validation pass. Keep them queryable until maintenance incorporates them
// into the mutable index so even the first tick after restore sees all sites.
struct Cohorts {
    ready: BTreeSet<CohortKey>,
    pending: BTreeMap<CohortKey, Vec<BuildingID>>,
    counts: [usize; MINUTES_PER_HOUR as usize],
}

impl Default for Cohorts {
    fn default() -> Self {
        Self {
            ready: BTreeSet::new(),
            pending: BTreeMap::new(),
            counts: [0; MINUTES_PER_HOUR as usize],
        }
    }
}

impl Cohorts {
    fn contains(&self, key: CohortKey) -> bool {
        self.ready.contains(&key)
            || self
                .pending_chunk(key)
                .is_some_and(|(_, sites)| sites.binary_search(&key.1).is_ok())
    }

    fn insert(&mut self, key: CohortKey) -> bool {
        if self.contains(key) {
            return false;
        }
        self.ready.insert(key);
        self.counts[usize::from(key.0)] += 1;
        true
    }

    fn pending_chunk(&self, key: CohortKey) -> Option<(&CohortKey, &Vec<BuildingID>)> {
        self.pending
            .range(key..)
            .next()
            .filter(|(end, _)| end.0 == key.0)
    }

    fn remove(&mut self, key: CohortKey) -> bool {
        if !self.ready.remove(&key) {
            let Some((&end, sites)) = self.pending_chunk(key) else {
                return false;
            };
            let Ok(index) = sites.binary_search(&key.1) else {
                return false;
            };
            let mut sites = self.pending.remove(&end).unwrap();
            sites.remove(index);
            if let Some(&last) = sites.last() {
                self.pending.insert((key.0, last), sites);
            }
        }
        self.counts[usize::from(key.0)] -= 1;
        true
    }

    fn next(&self, bucket: u8, after: Option<BuildingID>) -> Option<BuildingID> {
        let sentinel = BuildingID::from(slotmapd::KeyData::from_ffi(0));
        let start = after.map_or(Included((bucket, sentinel)), |id| Excluded((bucket, id)));
        let end = Excluded((bucket + 1, sentinel));
        let ready = self.ready.range((start, end)).next().map(|&(_, site)| site);
        let pending = self
            .pending
            .range((start, end))
            .next()
            .map(|(_, sites)| sites[sites.partition_point(|&site| Some(site) <= after)]);
        ready.into_iter().chain(pending).min()
    }

    fn rebuild(&mut self) {
        let mut left = SITES_PER_TICK;
        while left > 0 {
            let Some((end, mut sites)) = self.pending.pop_first() else {
                break;
            };
            let take = left.min(sites.len());
            self.ready
                .extend(sites.drain(..take).map(|site| (end.0, site)));
            left -= take;
            if !sites.is_empty() {
                self.pending.insert(end, sites);
            }
        }
    }
}

pub(crate) struct RestoredSites<'a> {
    state: MutexGuard<'a, State>,
    chunks: [Vec<BuildingID>; MINUTES_PER_HOUR as usize],
}

impl RestoredSites<'_> {
    pub(crate) fn push(&mut self, building: &Building) {
        self.state.clinics.insert(building);
        if !is_cohort_member(building) {
            return;
        }
        let key = cohort_key(building.id);
        let bucket = usize::from(key.0);
        let sites = &mut self.chunks[bucket];
        // HopSlotMap iterates by slot, the first ordering field of BuildingID.
        debug_assert!(sites.last().is_none_or(|&last| last < key.1));
        sites.push(key.1);
        self.state.cohorts.counts[bucket] += 1;
        if self.state.saved.owes_in_current_bucket(key) {
            self.state.unstarted += 1;
        }
        if sites.len() == SITES_PER_TICK {
            self.flush(bucket);
        }
    }

    fn flush(&mut self, bucket: usize) {
        let sites = &mut self.chunks[bucket];
        if let Some(&last) = sites.last() {
            self.state
                .cohorts
                .pending
                .insert((bucket as u8, last), std::mem::take(sites));
        }
    }

    pub(crate) fn finish(mut self) {
        for bucket in 0..self.chunks.len() {
            self.flush(bucket);
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Visit {
    pub site: BuildingID,
    pub minute: u64,
    pub accrued_from: Tick,
    pub person_position: usize,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DemandWork {
    pub sites: usize,
    pub person_rolls: usize,
}

pub struct PersonBudget(usize);

impl PersonBudget {
    /// Each person considered, including a rejected selection, costs one unit.
    pub fn take(&mut self) -> bool {
        self.take_many(1)
    }

    pub(super) fn take_many(&mut self, count: usize) -> bool {
        if let Some(remaining) = self.0.checked_sub(count) {
            self.0 = remaining;
            true
        } else {
            false
        }
    }
}

pub(super) enum DemandStep<'a> {
    Injury {
        site: BuildingID,
        hour: u64,
        at: Option<Tick>,
        person: HumanID,
        roll: u64,
        history: &'a OnsetHistory,
    },
    Visit(&'a mut Visit, &'a mut PersonBudget, &'a mut OnsetHistory),
}

impl ServiceDemand {
    pub(super) fn next_clinic(
        &self,
        position: Vec2,
        after: Option<BuildingID>,
    ) -> Option<BuildingID> {
        self.state.lock().unwrap().clinics.find(
            position,
            (after.map_or(Unbounded, Excluded), Unbounded),
            |_| true,
        )
    }

    pub(super) fn retry_clinic(
        &self,
        position: Vec2,
        through: BuildingID,
        accept: impl FnMut(BuildingID) -> bool,
    ) -> Option<BuildingID> {
        self.state
            .lock()
            .unwrap()
            .clinics
            .find(position, (Unbounded, Included(through)), accept)
    }

    pub(crate) fn observe_map(&self, sim: &Simulation) {
        let mut state = self.state.lock().unwrap();
        state.now = elapsed_tick(sim);
        let observer = SiteObserver(Arc::downgrade(&self.state));
        sim.map_mut().service_site_observer = observer.clone();
        sim.write::<BuildingInfos>().service_site_observer = observer;
    }

    pub(crate) fn restored_sites(&self) -> RestoredSites<'_> {
        RestoredSites {
            state: self.state.lock().unwrap(),
            chunks: std::array::from_fn(|_| Vec::new()),
        }
    }

    /// Start demand when a service domain is ready to consume visits.
    pub fn enable(sim: &Simulation) {
        let now = elapsed_tick(sim);
        let demand = sim.read::<Self>();
        let mut state = demand.state.lock().unwrap();
        if state.saved.origin.is_none() {
            state.now = now;
            state.saved.origin = Some(now);
            state.start_minute(now.0 / TICKS_PER_MINUTE + 1);
        }
    }

    pub(crate) fn advance_clock(sim: &Simulation) {
        let demand = sim.read::<Self>();
        let mut state = demand.state.lock().unwrap();
        if state.saved.origin.is_some() {
            state.now = elapsed_tick(sim);
            let minute = state.now.0 / TICKS_PER_MINUTE;
            state.expire(minute.saturating_sub(MINUTES_PER_HOUR - 1));
            state.cohorts.rebuild();
        }
    }

    pub(crate) fn before_pollution_update(&self, now: Tick, env: &EnvGrid) {
        let mut state = self.state.lock().unwrap();
        if state.has_owed_visits_before(now) && !state.history.pollution.contains_key(&now) {
            state.history.pollution.insert(
                now,
                env.cells
                    .iter()
                    .map(|(&cell, value)| (cell, value.pollution))
                    .collect(),
            );
        }
    }

    pub(super) fn overflow_ended(&self, site: BuildingID, now: Tick) {
        let mut state = self.state.lock().unwrap();
        if let Some(minute) = state.pending_site_minute(site, now, true) {
            state
                .history
                .site
                .entry((minute, site))
                .or_default()
                .overflow
                .get_or_insert(true);
        }
    }

    pub(super) fn case_ended(&self, person: HumanID, since: Tick, now: Tick) {
        let mut state = self.state.lock().unwrap();
        // Treatment and recovery run after onset in the stock schedule.
        state
            .history
            .record_case_end(person, since, Tick(now.0.saturating_add(1)));
    }

    pub(super) fn case_departed(
        &self,
        person: HumanID,
        home: BuildingID,
        since: Option<Tick>,
        now: Tick,
    ) {
        let mut state = self.state.lock().unwrap();
        // Match the roster's boundary: the current minute's visit includes
        // a departure at its due tick only when the walker has run.
        let before_departure = now
            .0
            .saturating_sub(u64::from(state.walked_at != Some(now)));
        let last_minute = before_departure / TICKS_PER_MINUTE;
        let last_due = Tick(last_minute * TICKS_PER_MINUTE);
        if state.saved.origin.is_some() && state.saved.next_minute <= last_minute {
            let end = Tick(last_due.0.saturating_add(1));
            if let Some(since) = since.filter(|&since| since <= last_due) {
                state.history.record_case_end(person, since, end);
            } else if state.history.owed_residents.contains_key(&person)
                || (state.cohorts.contains(cohort_key(home))
                    && state
                        .pending_site_minute(home, now, state.walked_at == Some(now))
                        .is_some())
            {
                state.history.departures.insert(person, end);
                state.history.departures_at.insert((end, person));
            }
        }
    }

    pub(crate) fn encode(&self, sim: &Simulation, output: &mut impl io::Write) -> io::Result<()> {
        let state = self.state.lock().unwrap();
        let needs_cleanup = state
            .saved
            .active
            .is_some_and(|visit| visit.person_position > sim.world.humans.len())
            || state.saved.injuries.iter().any(|(&site, batch)| {
                !known_site(sim, site)
                    || batch
                        .people
                        .iter()
                        .any(|&person| !sim.world.humans.contains_key(person))
            });
        if !needs_cleanup {
            state.saved.encode(output)?;
            return Self::encode_domains(sim, &state.saved, &state.history, output);
        }
        // A save boundary can fall immediately after an entity or a closure
        // has been removed. Encode the surviving queue without changing the city.
        let mut saved = state.saved.clone();
        let mut skipped = 0;
        saved.injuries.retain(|&site, batch| {
            let queued = batch.people.len();
            if known_site(sim, site) {
                batch
                    .people
                    .retain(|&person| sim.world.humans.contains_key(person));
            } else {
                batch.people.clear();
            }
            skipped += queued - batch.people.len();
            !batch.people.is_empty()
        });
        saved.skip_injuries(skipped);
        if let Some(visit) = &mut saved.active {
            visit.person_position = visit.person_position.min(sim.world.humans.len());
        }
        saved.encode(output)?;
        Self::encode_domains(sim, &saved, &state.history, output)
    }

    fn encode_domains(
        sim: &Simulation,
        saved: &DemandSnapshot,
        history: &OnsetHistory,
        output: &mut impl io::Write,
    ) -> io::Result<()> {
        let cases = sim.read::<Conditions>();
        if !cases.wire_empty() {
            Bincode::encode_writer(&HEALTH_CASES, &mut *output)?;
            Bincode::encode_writer(&*cases, &mut *output)?;
        }
        if !cases.closing.is_empty() {
            Bincode::encode_writer(&CLOSING_CLINICS, &mut *output)?;
            Bincode::encode_writer(&cases.closing, &mut *output)?;
        }
        if !history.is_empty() {
            Bincode::encode_writer(&ONSET_HISTORY, &mut *output)?;
            Bincode::encode_writer(history, &mut *output)?;
        }
        let injury_times: BTreeMap<_, _> = saved
            .injuries
            .iter()
            .filter_map(|(&site, batch)| batch.at.map(|at| (site, at)))
            .collect();
        if !injury_times.is_empty() {
            Bincode::encode_writer(&INJURY_TIMES, &mut *output)?;
            Bincode::encode_writer(&injury_times, &mut *output)?;
        }
        if !cases.progress.is_empty() {
            Bincode::encode_writer(&HEALTH_PROGRESS, &mut *output)?;
            Bincode::encode_writer(&cases.progress, &mut *output)?;
        }
        if !history.departures.is_empty() {
            Bincode::encode_writer(&ONSET_DEPARTURES, &mut *output)?;
            Bincode::encode_writer(&history.departures, &mut *output)?;
        }
        if !history.cleanup.is_empty() {
            Bincode::encode_writer(&ONSET_CLEANUP, &mut *output)?;
            Bincode::encode_writer(&history.cleanup, &mut *output)?;
        }
        let waste = sim.read::<WasteBook>();
        if waste.wire_empty() {
            return Ok(());
        }
        Bincode::encode_writer(&WASTE_BOOK, &mut *output)?;
        Bincode::encode_writer(&*waste, output)
    }

    pub(crate) fn decode(mut bytes: &[u8], sim: &Simulation) -> io::Result<Self> {
        let mut saved: DemandSnapshot = Bincode::decode_bounded_prefix(&mut bytes)?;
        let now = elapsed_tick(sim);
        let invalid = |reason| io::Error::new(io::ErrorKind::InvalidData, reason);
        if saved.origin.is_some() && bytes.is_empty() {
            // The unreleased walker used calendar dates. Preserve injury work
            // and restart hourly demand at the load boundary if dates changed.
            let wall = sim.get_tick();
            let rebase = |tick: Tick| Tick(now.0.saturating_sub(wall.saturating_sub(tick.0)));
            if wall.abs_diff(now.0) > 1 || saved.next_minute > now.0 / TICKS_PER_MINUTE + 1 {
                saved.origin = Some(now);
                saved.next_minute = now.0 / TICKS_PER_MINUTE + 1;
                saved.after = None;
                saved.active = None;
            } else {
                let before_bucket = Tick(
                    saved
                        .next_minute
                        .saturating_mul(TICKS_PER_MINUTE)
                        .saturating_sub(1),
                );
                saved.origin = saved.origin.map(|tick| rebase(tick).min(before_bucket));
                if let Some(visit) = &mut saved.active {
                    visit.accrued_from = rebase(visit.accrued_from);
                }
            }
            for tick in saved.inserted.values_mut() {
                *tick = rebase(*tick);
            }
            for batch in saved.injuries.values_mut() {
                if batch.hour > now.0 / TICKS_PER_MINUTE / MINUTES_PER_HOUR {
                    let tick = Tick(
                        batch
                            .hour
                            .saturating_mul(MINUTES_PER_HOUR * TICKS_PER_MINUTE),
                    );
                    batch.hour = rebase(tick).0 / TICKS_PER_MINUTE / MINUTES_PER_HOUR;
                }
            }
        } else if saved.origin.is_some() {
            bytes = bytes.strip_prefix(&[ELAPSED_CLOCK])
                .ok_or_else(|| invalid("invalid service demand clock encoding"))?;
        }
        let mut cases = if let Some(rest) = bytes
            .strip_prefix(&[HEALTH_CASES])
            .filter(|_| saved.origin.is_some())
        {
            bytes = rest;
            let cases: Conditions = Bincode::decode_bounded_prefix(&mut bytes)?;
            if !cases.validate_onset_cursor(saved.active) {
                return Err(invalid("health onset cursor does not match the active visit"));
            }
            Some(cases)
        } else {
            None
        };
        if let Some(rest) = bytes.strip_prefix(&[CLOSING_CLINICS]) {
            bytes = rest;
            let cases = cases
                .as_mut()
                .ok_or_else(|| invalid("closed clinics have no health cases"))?;
            let ClosingClinics(clinics) = Bincode::decode_bounded_prefix(&mut bytes)?;
            cases.closing = clinics;
        }
        let mut history: OnsetHistory = if let Some(rest) = bytes.strip_prefix(&[ONSET_HISTORY]) {
            bytes = rest;
            Bincode::decode_bounded_prefix(&mut bytes)?
        } else {
            OnsetHistory::default()
        };
        if let Some(rest) = bytes.strip_prefix(&[INJURY_TIMES]) {
            bytes = rest;
            let InjuryTimes(times) = Bincode::decode_bounded_prefix(&mut bytes)?;
            for (site, at) in times {
                let batch = saved
                    .injuries
                    .get_mut(&site)
                    .ok_or_else(|| invalid("collapse time has no injury batch"))?;
                if at > now || at.0 / TICKS_PER_MINUTE / MINUTES_PER_HOUR != batch.hour {
                    return Err(invalid("invalid collapse time"));
                }
                batch.at = Some(at);
            }
        }
        if let Some(rest) = bytes.strip_prefix(&[HEALTH_PROGRESS]) {
            bytes = rest;
            let cases = cases
                .as_mut()
                .ok_or_else(|| invalid("health progress has no case state"))?;
            let progress = Bincode::decode_bounded_prefix(&mut bytes)?;
            cases.restore_progress(progress).map_err(invalid)?;
        }
        if let Some(rest) = bytes.strip_prefix(&[ONSET_DEPARTURES]) {
            bytes = rest;
            let OnsetDepartures(departures) = Bincode::decode_bounded_prefix(&mut bytes)?;
            for (&person, &end) in &departures {
                if saved.origin.is_none()
                    || person.is_null()
                    || sim.world.humans.contains_key(person)
                    || end.0 > now.0.saturating_add(1)
                    || end.0 % TICKS_PER_MINUTE != 1
                {
                    return Err(invalid("invalid illness departure history"));
                }
                history.departures_at.insert((end, person));
            }
            history.departures = departures;
        }
        if let Some(rest) = bytes.strip_prefix(&[ONSET_CLEANUP]) {
            bytes = rest;
            history.cleanup = Bincode::decode_bounded_prefix(&mut bytes)?;
            if saved.origin.is_none()
                || history.cleanup.iter().any(|residents| {
                    residents.is_empty() || residents.keys().any(|resident| {
                        !matches!(resident, SoulID::Human(person) if !person.is_null())
                    })
                })
            {
                return Err(invalid("invalid illness roster cleanup"));
            }
        }
        let waste = if bytes.is_empty() {
            None
        } else if let Some(data) = bytes.strip_prefix(&[WASTE_BOOK]).filter(|_| saved.origin.is_some()) {
            let waste: WasteBook = Bincode::decode_bounded(data)?;
            waste.validate(sim).map_err(invalid)?;
            Some(waste)
        } else {
            return Err(invalid("invalid service demand trailer"));
        };
        match saved.origin {
            None if saved.next_minute != 0
                || saved.after.is_some()
                || saved.active.is_some()
                || !saved.inserted.is_empty()
                || !saved.injuries.is_empty()
                || saved.rolls_dropped != 0
                || saved.injury_skipped != 0 =>
            {
                return Err(invalid("disabled service demand contains live state"));
            }
            Some(origin)
                if origin > now
                    || saved.next_minute <= origin.0 / TICKS_PER_MINUTE
                    || saved.next_minute > now.0 / TICKS_PER_MINUTE + 1 =>
            {
                return Err(invalid("service demand minute out of range"));
            }
            _ => {}
        }
        if saved.after.is_some_and(|site| {
            u64::from(cohort_key(site).0) != saved.next_minute % MINUTES_PER_HOUR
        }) || saved.active.is_some_and(|visit| {
            visit.minute != saved.next_minute
                || saved.after != Some(visit.site)
                || visit.accrued_from > now
                || visit.person_position > sim.world.humans.len()
                || !sim.map().get(visit.site).is_some_and(is_cohort_member)
        }) || saved
            .inserted
            .iter()
            .any(|(&site, &at)| !known_site(sim, site) || at > now)
        {
            return Err(invalid("invalid service demand cursor or site"));
        }
        if !history.is_empty() && (saved.origin.is_none() || !history.valid(&saved, sim, now)) {
            return Err(invalid("invalid health onset history"));
        }
        let resident_history = history.site.values().map(|inputs| &inputs.residents);
        for residents in resident_history.chain(&history.cleanup) {
            for (&resident, &present) in residents {
                if let SoulID::Human(person) = resident {
                    if present {
                        *history.owed_residents.entry(person).or_default() += 1;
                    }
                }
            }
        }
        history.ended_at = history
            .ended_cases
            .iter()
            .map(|(&person, &(_, end))| (end, person))
            .collect();
        let mut injury_sites = BTreeSet::new();
        let mut injury_order = BTreeSet::new();
        for (&site, batch) in &saved.injuries {
            if !known_site(sim, site)
                || batch.hour > now.0 / TICKS_PER_MINUTE / MINUTES_PER_HOUR
                || batch.people.is_empty()
                || batch
                    .people
                    .iter()
                    .any(|&person| !sim.world.humans.contains_key(person))
            {
                return Err(invalid("invalid service injury batch"));
            }
            injury_sites.extend(batch.people.iter().map(|&person| (person, site)));
            injury_order.insert((batch.ordered_at(), site));
        }
        if let Some(cases) = cases {
            *sim.write::<Conditions>() = cases;
        }
        if let Some(waste) = waste {
            *sim.write::<WasteBook>() = waste;
        }
        Ok(Self {
            state: Arc::new(Mutex::new(State {
                saved,
                now,
                injury_sites,
                injury_order,
                walked_at: Some(now),
                history,
                ..State::default()
            })),
        })
    }

    /// Queue the distinct people present at one collapse, in person ID order.
    /// A later collapse can queue another roll for the same person within the
    /// shared population-sized quota.
    pub fn queue_injuries(&self, sim: &Simulation, site: BuildingID, people: BTreeSet<HumanID>) {
        let now = elapsed_tick(sim);
        let mut state = self.state.lock().unwrap();
        if state.saved.origin.is_none()
            || state.saved.injuries.contains_key(&site)
            || !known_site(sim, site)
        {
            return;
        }
        let queued = people.len();
        let room = sim
            .world
            .humans
            .len()
            .saturating_sub(state.injury_sites.len());
        let people: BTreeSet<_> = people
            .into_iter()
            .filter(|&person| sim.world.humans.contains_key(person))
            .take(room)
            .collect();
        state.saved.skip_injuries(queued - people.len());
        if !people.is_empty() {
            state
                .injury_sites
                .extend(people.iter().map(|&person| (person, site)));
            state.injury_order.insert((now, site));
            state.saved.injuries.insert(
                site,
                Injuries {
                    hour: now.0 / TICKS_PER_MINUTE / MINUTES_PER_HOUR,
                    people,
                    at: Some(now),
                },
            );
        }
    }

    /// Retire a departing resident's rolls and enforce the post-departure quota.
    pub fn human_departed(&self, person: HumanID, population: usize) {
        let mut state = self.state.lock().unwrap();
        let first = BuildingID::from(slotmapd::KeyData::from_ffi(0));
        let range = (person, first)..=(person, BuildingID::null());
        while let Some((_, site)) = state.injury_sites.range(range.clone()).next().copied() {
            state.injury_sites.remove(&(person, site));
            let batch = state
                .saved
                .injuries
                .get_mut(&site)
                .expect("indexed injury batch");
            batch.people.remove(&person);
            if batch.people.is_empty() {
                state.remove_injury_batch(site);
            }
            state.saved.skip_injuries(1);
        }
        // Retire from the tail so earlier rolls keep their processing order.
        while state.injury_sites.len() > population {
            let &(_, site) = state.injury_order.last().expect("indexed injury batch");
            let batch = state
                .saved
                .injuries
                .get_mut(&site)
                .expect("indexed injury batch");
            let people = &mut batch.people;
            let person = people.pop_last().expect("nonempty injury batch");
            if people.is_empty() {
                state.remove_injury_batch(site);
            }
            state.injury_sites.remove(&(person, site));
            state.saved.skip_injuries(1);
        }
    }

    /// Retire pending work for a physically absent site whose closure settled.
    pub fn site_settled(&self, site: BuildingID) {
        let mut state = self.state.lock().unwrap();
        if let Some(batch) = state.remove_injury_batch(site) {
            state.saved.skip_injuries(batch.people.len());
            for person in batch.people {
                state.injury_sites.remove(&(person, site));
            }
        }
    }

    pub fn counters(&self) -> (u64, u64) {
        let state = self.state.lock().unwrap();
        (state.saved.rolls_dropped, state.saved.injury_skipped)
    }

    pub(crate) fn update(sim: &mut Simulation) {
        super::garbage::accrue_demand(sim);
    }

    #[cfg(test)]
    pub(super) fn limit_person_rolls(&self, amount: usize) {
        self.state.lock().unwrap().person_budget = Some(amount);
    }

    pub(super) fn walked_at(&self, now: Tick) -> bool {
        self.state.lock().unwrap().walked_at == Some(now)
    }

    pub(super) fn advance_services(
        &self,
        sim: &Simulation,
        seed: u64,
        step: impl FnMut(DemandStep<'_>) -> bool,
    ) {
        // Accrue from the current clock when the shared walker first starts.
        // While demand is disabled `advance_clock` leaves `state.now` untouched,
        // so the stale field is not a safe origin: a save loaded at a later
        // clock would otherwise start demand at a different minute than the
        // live city that never ticked in between.
        let mut state = self.state.lock().unwrap();
        if state.saved.origin.is_none() {
            let origin = elapsed_tick(sim);
            state.now = origin;
            state.saved.origin = Some(origin);
            state.start_minute(origin.0 / TICKS_PER_MINUTE + 1);
        }
        state.walked_at = Some(elapsed_tick(sim));
        Self::walk(&mut state, sim, seed, step);
    }

    /// Run one shared pass. The injury callback returns false for a person who
    /// already has a case. The hourly callback retains its position by
    /// returning false after using the remaining person budget. Callbacks
    /// may update domain records; cohort edits run outside this pass.
    pub fn advance(
        &self,
        sim: &Simulation,
        seed: u64,
        mut injury: impl FnMut(HumanID, u64) -> bool,
        mut visit: impl FnMut(&mut Visit, &mut PersonBudget) -> bool,
    ) -> DemandWork {
        Self::walk(
            &mut self.state.lock().unwrap(),
            sim,
            seed,
            |step| match step {
                DemandStep::Injury { person, roll, .. } => injury(person, roll),
                DemandStep::Visit(entry, budget, _) => visit(entry, budget),
            },
        )
    }

    fn walk(
        state: &mut State,
        sim: &Simulation,
        seed: u64,
        step: impl FnMut(DemandStep<'_>) -> bool,
    ) -> DemandWork {
        if let Some(active) = &mut state.saved.active {
            active.person_position = active.person_position.min(sim.world.humans.len());
        }
        let person_budget = PERSON_ROLLS_PER_TICK;
        #[cfg(test)]
        let person_budget = state.person_budget.unwrap_or(person_budget);
        let mut people = PersonBudget(person_budget);
        let mut work = state.advance_work(
            elapsed_tick(sim),
            seed,
            SITES_PER_TICK,
            &mut people,
            |site, person| sim.world.humans.contains_key(person) && known_site(sim, site),
            step,
        );

        work.person_rolls = person_budget - people.0;
        work
    }
}

fn known_site(sim: &Simulation, site: BuildingID) -> bool {
    sim.map().get(site).is_some() || sim.read::<ClosureSweeps>().pending_site(site)
}

impl State {
    fn remove_injury_batch(&mut self, site: BuildingID) -> Option<Injuries> {
        let batch = self.saved.injuries.remove(&site)?;
        self.injury_order.remove(&(batch.ordered_at(), site));
        Some(batch)
    }

    fn has_owed_visits_before(&self, now: Tick) -> bool {
        self.saved.origin.is_some()
            && self.saved.next_minute.saturating_mul(TICKS_PER_MINUTE) < now.0
    }

    fn pending_site_minute(&self, site: BuildingID, now: Tick, after_walk: bool) -> Option<u64> {
        let origin = self.saved.origin?;
        let mut minute = now.0 / TICKS_PER_MINUTE;
        if !after_walk && now.0 % TICKS_PER_MINUTE == 0 {
            minute = minute.checked_sub(1)?;
        }
        let bucket = u64::from(cohort_key(site).0);
        minute = minute.checked_sub(
            (minute % MINUTES_PER_HOUR + MINUTES_PER_HOUR - bucket) % MINUTES_PER_HOUR,
        )?;
        if minute <= origin.0 / TICKS_PER_MINUTE
            || self
                .saved
                .inserted
                .get(&site)
                .is_some_and(|&at| at.0 >= minute * TICKS_PER_MINUTE)
        {
            return None;
        }
        (minute > self.saved.next_minute
            || (minute == self.saved.next_minute
                && (Some(site) > self.saved.after
                    || self.saved.active.is_some_and(|visit| visit.site == site))))
        .then_some(minute)
    }

    fn start_minute(&mut self, minute: u64) {
        self.saved.next_minute = minute;
        self.history.expire_pollution(minute);
        self.expire_recoveries();
        self.saved.after = None;
        self.unstarted = self.cohorts.counts[(minute % MINUTES_PER_HOUR) as usize];
    }

    fn expire_recoveries(&mut self) {
        let next_visit = Tick(self.saved.next_minute.saturating_mul(TICKS_PER_MINUTE));
        let next_injury = self.injury_order.first().map_or(self.now, |&(at, _)| at);
        self.history
            .expire_recoveries(next_visit.min(next_injury).min(self.now));
    }

    fn drain_injuries(
        &mut self,
        through: Tick,
        seed: u64,
        people: &mut PersonBudget,
        eligible: &impl Fn(BuildingID, HumanID) -> bool,
        step: &mut impl FnMut(DemandStep<'_>) -> bool,
    ) -> bool {
        while let Some(&(_, site)) = self.injury_order.first().filter(|(at, _)| *at <= through) {
            if !people.take() {
                return false;
            }
            let batch = self
                .saved
                .injuries
                .get_mut(&site)
                .expect("indexed injury batch");
            let hour = batch.hour;
            let at = batch.at;
            let person = batch.people.pop_first().expect("nonempty injury batch");
            if batch.people.is_empty() {
                self.remove_injury_batch(site);
            }
            self.injury_sites.remove(&(person, site));
            if !eligible(site, person)
                || !step(DemandStep::Injury {
                    site,
                    hour,
                    at,
                    person,
                    roll: keyed_roll(seed, hour, site, HEALTH_ONSET, person.data().as_ffi()),
                    history: &self.history,
                })
            {
                self.saved.skip_injuries(1);
            }
        }
        true
    }

    fn expire(&mut self, cutoff: u64) {
        let current = self.saved.next_minute;
        if current >= cutoff {
            return;
        }
        let first_full = current + 1;
        let full_hours = (cutoff - first_full) / MINUTES_PER_HOUR;
        let tail = first_full + full_hours * MINUTES_PER_HOUR;
        let through_hours = self
            .cohorts
            .counts
            .iter()
            .map(|&n| n as u64)
            .sum::<u64>()
            .saturating_mul(full_hours);
        let through_tail = (tail..cutoff)
            .map(|minute| self.cohorts.counts[(minute % MINUTES_PER_HOUR) as usize] as u64)
            .sum::<u64>();
        let partial = self.unstarted as u64 + u64::from(self.saved.active.take().is_some());
        self.saved.rolls_dropped = self
            .saved
            .rolls_dropped
            .saturating_add(partial)
            .saturating_add(through_hours)
            .saturating_add(through_tail);
        self.start_minute(cutoff);
    }

    fn advance_work(
        &mut self,
        now: Tick,
        seed: u64,
        site_budget: usize,
        people: &mut PersonBudget,
        eligible: impl Fn(BuildingID, HumanID) -> bool,
        mut step: impl FnMut(DemandStep<'_>) -> bool,
    ) -> DemandWork {
        let Some(origin) = self.saved.origin else {
            return DemandWork::default();
        };
        self.now = now;
        let minute = now.0 / TICKS_PER_MINUTE;
        self.expire(minute.saturating_sub(MINUTES_PER_HOUR - 1));
        let mut work = DemandWork::default();
        if self.saved.active.is_some() && site_budget > 0 {
            work.sites = 1;
        }
        loop {
            let next_minute = self.saved.next_minute;
            if next_minute <= minute
                && self.saved.active.is_none()
                && self.unstarted != 0
                && work.sites < site_budget
            {
                let bucket = (next_minute % MINUTES_PER_HOUR) as u8;
                let site = self
                    .cohorts
                    .next(bucket, self.saved.after)
                    .expect("unstarted cohort site");
                work.sites += 1;
                self.unstarted -= 1;
                self.saved.after = Some(site);
                let inserted = self.saved.inserted.get(&site).copied().unwrap_or(origin);
                let previous =
                    Tick(next_minute.saturating_sub(MINUTES_PER_HOUR) * TICKS_PER_MINUTE);
                // A lagging bucket may be dated before the site was built. Keep
                // its accrual floor for the following visit too.
                if inserted.0 <= next_minute * TICKS_PER_MINUTE {
                    self.saved.inserted.remove(&site);
                }
                self.saved.active = Some(Visit {
                    site,
                    minute: next_minute,
                    accrued_from: previous.max(origin).max(inserted),
                    person_position: 0,
                });
            }
            let has_visit = self.saved.active.is_some() || self.unstarted != 0;
            // Same-tick collapses keep priority. Once this minute's visits are
            // done, drain through its end before expiring their input history.
            let through = if has_visit {
                next_minute.saturating_mul(TICKS_PER_MINUTE)
            } else {
                (next_minute + 1)
                    .saturating_mul(TICKS_PER_MINUTE)
                    .saturating_sub(1)
            };
            if !self.drain_injuries(Tick(through.min(now.0)), seed, people, &eligible, &mut step) {
                break;
            }
            self.history.clean_residents(next_minute, people);
            if next_minute > minute {
                break;
            }
            if let Some(active) = &mut self.saved.active {
                if site_budget == 0 || !step(DemandStep::Visit(active, people, &mut self.history)) {
                    break;
                }
                self.history.retire_site((active.minute, active.site));
                self.saved.active = None;
                self.history.clean_residents(next_minute, people);
            } else if self.unstarted == 0 {
                self.start_minute(next_minute + 1);
            } else {
                break;
            }
        }
        self.expire_recoveries();
        work
    }

    #[cfg(test)]
    fn advance(
        &mut self,
        now: Tick,
        seed: u64,
        sites: usize,
        person_budget: usize,
        mut injury: impl FnMut(HumanID, u64) -> bool,
        mut visit: impl FnMut(&mut Visit, &mut PersonBudget) -> bool,
    ) -> DemandWork {
        let mut people = PersonBudget(person_budget);
        let mut work = self.advance_work(
            now,
            seed,
            sites,
            &mut people,
            |_, _| true,
            |step| match step {
                DemandStep::Injury { person, roll, .. } => injury(person, roll),
                DemandStep::Visit(entry, budget, _) => visit(entry, budget),
            },
        );
        work.person_rolls = person_budget - people.0;
        work
    }
}

fn cohort_key(site: BuildingID) -> CohortKey {
    crate::souls::events::cohort_key(site)
}

fn is_firm(building: &Building) -> bool {
    building.kind.as_goods_company().is_some_and(|company| {
        if prototypes::try_prototype(company).is_some_and(|firm| {
            firm.power_production.is_some()
                && firm
                    .recipe
                    .as_ref()
                    .is_none_or(|recipe| recipe.production.is_empty())
        }) {
            return false;
        }
        prototypes::try_prototype(prototypes::ServiceID::from(company)).is_none_or(|service| {
            !matches!(
                service.service_kind,
                prototypes::ServiceKind::Park
                    | prototypes::ServiceKind::WaterPump
                    | prototypes::ServiceKind::SewageOutlet
            )
        })
    })
}

pub fn is_cohort_member(building: &Building) -> bool {
    building.has_residential_use() || is_firm(building)
}

pub fn eligible_for_waste(building: &Building, firm_waste_per_hour: u32) -> bool {
    !building.is_abandoned_growable()
        && (building.has_residential_use() || (is_firm(building) && firm_waste_per_hour != 0))
}

pub fn eligible_for_health(building: &Building) -> bool {
    building.has_residential_use()
}

pub fn eligible_for_crime(building: &Building, has_retail_stock: bool) -> bool {
    building.has_residential_use() || (is_firm(building) && has_retail_stock)
}

#[derive(Deserialize)]
struct OnsetDepartures(
    #[serde(deserialize_with = "decode_onset_departures")] BTreeMap<HumanID, Tick>,
);

fn decode_onset_departures<'de, D: Deserializer<'de>>(
    d: D,
) -> Result<BTreeMap<HumanID, Tick>, D::Error> {
    decode_unique_map(d, DecodeLimits::current().input_bytes)
}

#[derive(Deserialize)]
struct ClosingClinics(
    #[serde(deserialize_with = "decode_closing_clinics")] BTreeMap<BuildingID, ServiceID>,
);

fn decode_closing_clinics<'de, D: Deserializer<'de>>(
    d: D,
) -> Result<BTreeMap<BuildingID, ServiceID>, D::Error> {
    decode_unique_map(d, DecodeLimits::current().humans)
}

#[derive(Deserialize)]
struct InjuryTimes(#[serde(deserialize_with = "decode_injury_times")] BTreeMap<BuildingID, Tick>);

fn decode_injury_times<'de, D: Deserializer<'de>>(
    d: D,
) -> Result<BTreeMap<BuildingID, Tick>, D::Error> {
    decode_unique_map(d, DecodeLimits::current().humans)
}

fn decode_site_map<'de, D: Deserializer<'de>>(
    d: D,
) -> Result<BTreeMap<BuildingID, Tick>, D::Error> {
    let limits = DecodeLimits::current();
    decode_unique_map(d, limits.buildings)
}

fn decode_injury_map<'de, D: Deserializer<'de>>(
    d: D,
) -> Result<BTreeMap<BuildingID, Injuries>, D::Error> {
    struct Batches;
    struct Batch<'a>(&'a mut usize);
    struct People<'a>(&'a mut usize);

    impl<'de> Visitor<'de> for Batches {
        type Value = BTreeMap<BuildingID, Injuries>;

        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            f.write_str("injury batches with a shared person limit")
        }

        fn visit_map<A: MapAccess<'de>>(self, mut input: A) -> Result<Self::Value, A::Error> {
            let mut left = DecodeLimits::current().humans;
            let mut batches = BTreeMap::new();
            while let Some(site) = input.next_key()? {
                if left == 0 || batches.contains_key(&site) {
                    return Err(A::Error::custom("excess or duplicate injury batches"));
                }
                batches.insert(site, input.next_value_seed(Batch(&mut left))?);
            }
            Ok(batches)
        }
    }

    impl<'de> DeserializeSeed<'de> for Batch<'_> {
        type Value = Injuries;

        fn deserialize<D: Deserializer<'de>>(self, d: D) -> Result<Self::Value, D::Error> {
            d.deserialize_tuple(2, self)
        }
    }

    impl<'de> Visitor<'de> for Batch<'_> {
        type Value = Injuries;

        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            f.write_str("a collapse hour and ordered people")
        }

        fn visit_seq<A: SeqAccess<'de>>(self, mut input: A) -> Result<Self::Value, A::Error> {
            let hour = input
                .next_element()?
                .ok_or_else(|| A::Error::invalid_length(0, &self))?;
            let people = input
                .next_element_seed(People(self.0))?
                .ok_or_else(|| A::Error::custom("missing injury people"))?;
            Ok(Injuries {
                hour,
                people,
                at: None,
            })
        }
    }

    impl<'de> DeserializeSeed<'de> for People<'_> {
        type Value = BTreeSet<HumanID>;

        fn deserialize<D: Deserializer<'de>>(self, d: D) -> Result<Self::Value, D::Error> {
            d.deserialize_seq(self)
        }
    }

    impl<'de> Visitor<'de> for People<'_> {
        type Value = BTreeSet<HumanID>;

        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            f.write_str("an ordered sequence within the remaining human quota")
        }

        fn visit_seq<A: SeqAccess<'de>>(self, mut input: A) -> Result<Self::Value, A::Error> {
            if input.size_hint().is_some_and(|count| count > *self.0) {
                return Err(A::Error::custom("injury people exceed the human quota"));
            }
            let mut people = BTreeSet::new();
            while let Some(person) = input.next_element()? {
                *self.0 = self
                    .0
                    .checked_sub(1)
                    .ok_or_else(|| A::Error::custom("injury people exceed the human quota"))?;
                if people.last().is_some_and(|&last| last >= person) {
                    return Err(A::Error::custom("unordered or duplicate injury people"));
                }
                people.insert(person);
            }
            if people.is_empty() {
                return Err(A::Error::custom("empty injury batch"));
            }
            Ok(people)
        }
    }

    d.deserialize_map(Batches)
}

pub(super) fn decode_unique_map<'de, D, K, V>(d: D, limit: usize) -> Result<BTreeMap<K, V>, D::Error>
where
    D: Deserializer<'de>,
    K: Ord + Deserialize<'de>,
    V: Deserialize<'de>,
{
    struct Entries<K, V>(usize, std::marker::PhantomData<(K, V)>);
    impl<'de, K: Ord + Deserialize<'de>, V: Deserialize<'de>> Visitor<'de> for Entries<K, V> {
        type Value = BTreeMap<K, V>;

        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            f.write_str("bounded service records with unique keys")
        }

        fn visit_map<A: MapAccess<'de>>(self, mut input: A) -> Result<Self::Value, A::Error> {
            let mut records = BTreeMap::new();
            while let Some(site) = input.next_key()? {
                if records.len() == self.0 || records.contains_key(&site) {
                    return Err(A::Error::custom("excess or duplicate service records"));
                }
                records.insert(site, input.next_value()?);
            }
            Ok(records)
        }
    }
    d.deserialize_map(Entries(limit, std::marker::PhantomData))
}

/// Probability on a 64-bit roll, including the endpoints zero and one.
pub fn rate_threshold(numerator: u64, denominator: std::num::NonZeroU64) -> u128 {
    ((u128::from(numerator) * ONE) / u128::from(denominator.get())).min(ONE)
}

pub fn per_agent_threshold(person: u128, scale: PopulationScale) -> u128 {
    ONE - probability_power(ONE - person.min(ONE), scale.persons(1))
}

fn probability_power(mut base: u128, mut exponent: u64) -> u128 {
    let mut result = ONE;
    while exponent != 0 {
        if exponent & 1 != 0 {
            result = q64_mul(result, base);
        }
        base = q64_mul(base, base);
        exponent >>= 1;
    }
    result
}

fn q64_mul(a: u128, b: u128) -> u128 {
    if a == ONE {
        b
    } else if b == ONE {
        a
    } else {
        (a * b) >> 64
    }
}

pub(super) fn keyed_roll(seed: u64, hour: u64, site: BuildingID, purpose: u64, person_or_index: u64) -> u64 {
    [seed, hour, site.data().as_ffi(), purpose, person_or_index]
        .into_iter()
        .fold(0, |state, field| {
            let mut z: u64 = (state ^ field).wrapping_add(0x9e37_79b9_7f4a_7c15);
            z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
            z ^ (z >> 31)
        })
}

/// A fixed-point cumulative distribution for an eligible population. The
/// adjacent terms are scaled around the mode so large sites cannot underflow
/// the distribution even when the probability of zero cases rounds to zero.
pub struct Binomial {
    first: u32,
    cumulative: Vec<u128>,
}

impl Binomial {
    pub fn new(residents: u32, probability: u128) -> Self {
        let probability = probability.min(ONE);
        let q = ONE - probability;
        let mode =
            ((u128::from(residents) + 1) * probability / ONE).min(u128::from(residents)) as u32;

        let mut weights = vec![ONE];
        let mut weight = ONE;
        for k in (1..=mode).rev() {
            let ratio = fraction_q64(
                u128::from(k) * q,
                u128::from(residents - k + 1) * probability,
            );
            weight = q64_mul(weight, ratio);
            if weight == 0 {
                break;
            }
            weights.push(weight);
        }
        let first = mode - (weights.len() as u32 - 1);
        weights.reverse();
        weight = ONE;
        for k in mode..residents {
            let ratio = fraction_q64(
                u128::from(residents - k) * probability,
                u128::from(k + 1) * q,
            );
            weight = q64_mul(weight, ratio);
            if weight == 0 {
                break;
            }
            weights.push(weight);
        }

        let total: u128 = weights.iter().sum();
        let mut cumulative = 0;
        for weight in &mut weights {
            cumulative += *weight;
            *weight = fraction_q64(cumulative, total);
        }
        Self {
            first,
            cumulative: weights,
        }
    }

    pub fn cases(&self, seed: u64, hour: u64, site: BuildingID) -> u32 {
        let roll = u128::from(keyed_roll(seed, hour, site, HEALTH_ONSET, 0));
        self.first
            + self
                .cumulative
                .partition_point(|&threshold| threshold <= roll) as u32
    }
}

/// Select by index in the remaining eligible residents, in SoulID order.
/// Each selected resident must be omitted from the next draw.
pub fn selected_resident(
    seed: u64,
    hour: u64,
    site: BuildingID,
    case: u32,
    remaining: u32,
) -> Option<usize> {
    (remaining != 0).then(|| {
        (keyed_roll(seed, hour, site, HEALTH_PICK, u64::from(case)) % u64::from(remaining)) as usize
    })
}

fn fraction_q64(numerator: u128, denominator: u128) -> u128 {
    if numerator >= denominator {
        return ONE;
    }
    if numerator <= u128::from(u64::MAX) {
        return (numerator << 64) / denominator;
    }
    // Both operands are bounded by u32 population × Q64. Long division
    // avoids a u192 intermediate and its intermediate remainder fits u128.
    let mut remainder = numerator;
    let mut fraction = 0;
    for _ in 0..64 {
        remainder <<= 1;
        fraction <<= 1;
        if remainder >= denominator {
            remainder -= denominator;
            fraction |= 1;
        }
    }
    fraction
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::num::NonZeroU64;

    fn id(index: u64) -> BuildingID {
        BuildingID::from(slotmapd::KeyData::from_ffi((1 << 32) | index))
    }

    fn clock(minute: u64) -> Tick {
        Tick(minute * TICKS_PER_MINUTE)
    }

    fn state(minute: u64, cohorts: impl IntoIterator<Item = CohortKey>) -> State {
        let mut state = State::default();
        for key in cohorts {
            state.cohorts.insert(key);
        }
        state.saved.origin = Some(clock(minute - 1));
        state.start_minute(minute);
        state
    }

    fn authored_city(scale: u16) -> Simulation {
        use crate::{
            MapConstructor, MapOrigin, MapPreset, NewGameOptions, SimulationOptions, WorldCommand,
        };

        crate::tests::init_test_simulation();
        let mut sim = Simulation::with_initial_resources();
        let (constructor, terrain_size) = if scale == 1 {
            (MapConstructor::AuthoredFlat, 1)
        } else {
            (MapConstructor::NewGame, NewGameOptions::MIN_TERRAIN_CHUNKS)
        };
        WorldCommand::bootstrap(
            &mut sim,
            SimulationOptions {
                terrain_size,
                save_replay: false,
                preset: MapPreset::Flat,
                persons_per_agent: scale,
                ..SimulationOptions::LEGACY
            },
            MapOrigin::new(constructor, Default::default()),
        )
        .unwrap();
        sim.apply_commands([&WorldCommand::MapMakeConnection {
            from: crate::map::MapProject::ground(geom::vec3(30., 490., 0.)),
            to: crate::map::MapProject::ground(geom::vec3(475., 490., 0.)),
            inter: None,
            pat: crate::map::LanePatternBuilder::default().build(),
        }]);
        sim
    }

    fn authored_house(sim: &Simulation, index: usize) -> BuildingID {
        use crate::map::BuildingKind;
        use crate::map_dynamic::BuildingInfos;
        use geom::{vec2, Vec2, OBB};
        use prototypes::BuildingGen;

        let pos = vec2(
            20. + (index % 32) as f32 * 14.,
            20. + (index / 32) as f32 * 14.,
        );
        let road = sim.map().roads().keys().next().unwrap();
        let site = sim
            .map_mut()
            .build_special_building(
                &OBB::new(pos, Vec2::X, 5., 5.),
                BuildingKind::House,
                BuildingGen::NoWalkway {
                    door_pos: Vec2::ZERO,
                },
                None,
                Some(road),
            )
            .unwrap();
        sim.write::<BuildingInfos>().insert(site);
        crate::souls::residence::on_house_built(sim, site);
        site
    }

    #[test]
    fn p9b_1a_fix_clock_edits_keep_demand_elapsed() {
        use crate::souls::events::elapsed_tick;
        use crate::world_command::WorldCommand;
        use prototypes::GameTime;

        let mut city = crate::tests::TestCtx::new_fast();
        let tick = city.g.get_tick() + 2 * TICKS_PER_MINUTE;
        *city.g.write::<GameTime>() = GameTime::new(Tick(tick));
        ServiceDemand::enable(&city.g);
        let before = city
            .g
            .read::<ServiceDemand>()
            .state
            .lock()
            .unwrap()
            .saved
            .next_minute;
        assert_eq!(before, elapsed_tick(&city.g).0 / TICKS_PER_MINUTE + 1);
        for edit in [tick - TICKS_PER_MINUTE, tick + 24 * 60 * TICKS_PER_MINUTE] {
            city.g
                .apply_commands([&WorldCommand::SetGameTime(GameTime::new(Tick(edit)))]);
            let mut resumed = Simulation::decode_snapshot(&Bincode::encode(&city.g).unwrap())
                .expect("the enabled save should reopen immediately after a clock edit");
            let mut schedule = Simulation::schedule();
            resumed.tick(&mut schedule, []);
            let now = elapsed_tick(&resumed);
            let demand = resumed.read::<ServiceDemand>();
            assert_eq!(now.0 / TICKS_PER_MINUTE + 1, before);
            demand.advance(&resumed, 7, |_, _| unreachable!(), |_, _| true);
            assert_eq!(demand.state.lock().unwrap().saved.next_minute, before);
            assert_eq!(demand.counters(), (0, 0));
        }
    }

    #[test]
    fn p9b_1a_fix_insertion_ahead_of_lagging_bucket_is_owed_a_visit() {
        let site = (1..=1000)
            .map(id)
            .find(|&site| cohort_key(site).0 == 35)
            .unwrap();
        let mut state = state(214, [cohort_key(site)]);
        state.saved.inserted.insert(site, clock(216));
        let mut observed = Vec::new();
        state.advance(
            clock(216),
            7,
            SITES_PER_TICK,
            0,
            |_, _| unreachable!(),
            |visit, _| {
                observed.push(*visit);
                true
            },
        );
        assert_eq!(observed.len(), 1);
        assert_eq!(observed[0].minute, 215);
        assert_eq!(observed[0].accrued_from, clock(216));
        state.advance(
            clock(275),
            7,
            SITES_PER_TICK,
            0,
            |_, _| unreachable!(),
            |visit, _| {
                observed.push(*visit);
                true
            },
        );
        assert_eq!(observed[1].accrued_from, clock(216));
    }

    #[test]
    fn p9b_1a_map_insertion_ahead_of_lagging_bucket_keeps_its_accrual_floor() {
        let mut city = authored_city(1);
        let due = 60 + u64::from(cohort_key(id(1)).0);
        *city.write::<prototypes::GameTime>() =
            prototypes::GameTime::new(Tick(crate::INITIAL_TICK + clock(due - 2).0));
        ServiceDemand::enable(&city);
        *city.write::<prototypes::GameTime>() = prototypes::GameTime::new(clock(due + 1));
        city.tick(&mut crate::utils::scheduler::SeqSchedule::default(), []);
        let site = authored_house(&city, 0);
        assert_eq!(site, id(1));
        let mut visits = Vec::new();
        city.read::<ServiceDemand>().advance(
            &city,
            7,
            |_, _| unreachable!(),
            |visit, _| {
                visits.push(*visit);
                true
            },
        );
        assert_eq!(visits.len(), 1);
        assert_eq!(
            (visits[0].site, visits[0].minute, visits[0].accrued_from),
            (site, due, clock(due + 1))
        );
    }

    #[test]
    fn p9b_2b_fix_roster_cleanup_spends_the_person_slice() {
        let site = id(1);
        let key = cohort_key(site);
        let minute = 60 + u64::from(key.0);
        let people = (1..=4).map(|id| HumanID::from(slotmapd::KeyData::from_ffi((1 << 32) | id)));
        for expired in [false, true] {
            let mut state = state(minute, [key]);
            for person in people.clone() {
                state
                    .history
                    .record_resident((minute, site), SoulID::Human(person), true);
            }
            let now = if expired {
                minute + MINUTES_PER_HOUR
            } else {
                minute
            };
            let work = state.advance(clock(now), 7, 1, 1, |_, _| unreachable!(), |_, _| true);
            assert_eq!(work.person_rolls, 1, "expired={expired}");
            assert_eq!(state.history.owed_residents.len(), 3);
            for _ in 0..3 {
                state.advance(clock(now), 7, 1, 1, |_, _| unreachable!(), |_, _| true);
            }
            assert!(state.history.owed_residents.is_empty());
        }
    }

    #[test]
    fn p9b_1a_fix_expired_hours_spend_no_live_visit_units() {
        let sites = (1..=2048).map(id).map(cohort_key).collect::<Vec<_>>();
        let mut state = state(60, sites.iter().copied());
        let now = 60 + 24 * 60;
        let cutoff = now - 59;
        let mut actual = Vec::new();
        let mut collect = |visit: &mut Visit, _: &mut PersonBudget| {
            actual.push((visit.minute, visit.site));
            true
        };
        let work = state.advance(clock(now), 7, 1, 0, |_, _| unreachable!(), &mut collect);
        assert_eq!(work.sites, 1);
        assert!(state.saved.next_minute >= cutoff);
        assert_eq!(
            state.saved.rolls_dropped,
            (60..cutoff)
                .map(|minute| sites
                    .iter()
                    .filter(|site| u64::from(site.0) == minute % 60)
                    .count() as u64)
                .sum::<u64>()
        );
        for minute in now + 1..=now + 5 {
            state.advance(
                clock(minute),
                7,
                SITES_PER_TICK,
                0,
                |_, _| unreachable!(),
                &mut collect,
            );
        }
        assert!(actual.len() > 5 * SITES_PER_TICK / 2);
        assert!(actual.windows(2).all(|pair| pair[0] < pair[1]));
    }

    #[test]
    fn p9b_1a_fix_queued_injury_survives_departure_and_demolition_save_cuts() {
        use crate::souls::{events::elapsed_tick, human::spawn_human, lifecycle};
        use geom::{vec2, vec3};

        let mut city = crate::tests::TestCtx::new_fast();
        city.build_roads(&[vec3(65., 115., 0.), vec3(325., 115., 0.)]);
        let home = city.build_house_near(vec2(120., 90.));
        let collapse = city.build_house_near(vec2(245., 90.));
        let departed = spawn_human(&mut city.g, home).unwrap();
        let survivor = spawn_human(&mut city.g, home).unwrap();
        ServiceDemand::enable(&city.g);
        let now = elapsed_tick(&city.g);
        city.g.read::<ServiceDemand>().queue_injuries(
            &city.g,
            collapse,
            [departed, survivor].into(),
        );
        lifecycle::despawn_human(&mut city.g, departed);
        crate::utils::scheduler::drain_commands(&mut city.g);
        let reopen =
            |sim: &Simulation| Simulation::decode_snapshot(&Bincode::encode(sim).unwrap()).unwrap();
        let resumed = reopen(&city.g);
        assert_eq!(resumed.read::<ServiceDemand>().counters(), (0, 1));
        let mut seen = Vec::new();
        resumed.read::<ServiceDemand>().advance(
            &resumed,
            7,
            |person, roll| {
                seen.push((person, roll));
                true
            },
            |_, _| true,
        );
        assert_eq!(
            seen,
            [(
                survivor,
                keyed_roll(
                    7,
                    now.0 / TICKS_PER_MINUTE / 60,
                    collapse,
                    HEALTH_ONSET,
                    survivor.data().as_ffi()
                )
            )]
        );

        assert!(lifecycle::close_site(
            &mut city.g,
            collapse,
            crate::souls::demolition::SiteRemnantCause::PlayerDemolition
        ));
        assert!(lifecycle::remove_site(&mut city.g, collapse));
        assert!(city.g.read::<ClosureSweeps>().pending_site(collapse));
        assert_eq!(reopen(&city.g).hashes(), city.g.hashes());
        city.tick_fast();
        assert!(!city.g.read::<ClosureSweeps>().pending_site(collapse));
        assert_eq!(reopen(&city.g).read::<ServiceDemand>().counters(), (0, 2));
    }

    #[test]
    fn p9b_1a_fix_enabled_cohort_rebuild_continues_across_ticks() {
        const SITES: usize = 1024;
        let mut city = authored_city(16);
        for index in 0..SITES {
            let home = authored_house(&city, index);
            crate::souls::human::spawn_human(&mut city, home).unwrap();
        }
        assert_eq!(
            city.population_scale().persons(city.world.humans.len()),
            16 * SITES as u64
        );
        *city.write::<prototypes::GameTime>() =
            prototypes::GameTime::new(Tick(crate::INITIAL_TICK + clock(44).0));
        ServiceDemand::enable(&city);
        let indexed = |sim: &Simulation| {
            sim.read::<ServiceDemand>()
                .state
                .lock()
                .unwrap()
                .cohorts
                .ready
                .len()
        };
        assert_eq!(indexed(&city), SITES);
        // Cut immediately before the first due bucket, so the first resumed
        // tick needs sites from both portions of the rebuilding index.
        *city.write::<prototypes::GameTime>() = prototypes::GameTime::new(clock(45));
        let encoded = Bincode::encode(&city).unwrap();
        let start = std::time::Instant::now();
        let mut resumed = Simulation::decode_snapshot(&encoded).unwrap();
        let load = start.elapsed();
        assert_eq!(indexed(&resumed), 0);
        let mut schedule = Simulation::schedule();
        schedule.retain_systems(|name| name == "closure_update");
        let mut visits = BTreeSet::new();
        let mut resume_us = Vec::new();
        for tick in 1..=MINUTES_PER_HOUR * TICKS_PER_MINUTE {
            let start = std::time::Instant::now();
            let mut step = |sim: &mut Simulation| {
                let mut output = Vec::new();
                sim.tick(&mut schedule, []);
                sim.read::<ServiceDemand>().advance(
                    sim,
                    7,
                    |_, _| unreachable!(),
                    |visit, _| {
                        output.push(*visit);
                        true
                    },
                );
                output
            };
            let observed = step(&mut resumed);
            if tick <= 4 {
                resume_us.push(start.elapsed().as_micros());
            }
            assert_eq!(observed, step(&mut city));
            for visit in observed {
                assert!(visits.insert(visit.site), "site visited twice in one hour");
            }
            if tick <= (SITES / SITES_PER_TICK) as u64 {
                assert_eq!(indexed(&resumed), tick as usize * SITES_PER_TICK);
                assert_eq!(resumed.hashes(), city.hashes());
            }
        }
        assert_eq!(visits.len(), SITES);
        assert_eq!(resumed.read::<ServiceDemand>().counters(), (0, 0));
        assert_eq!(resumed.hashes(), city.hashes());
        let compressed = common::saveload::CompressedBincode::encode(&city).unwrap();
        let resources = city.snapshot_resources(true, usize::MAX).unwrap();
        let service_sizes: Vec<_> = crate::NEW_SERVICE_RESOURCES
            .iter()
            .map(|&name| (name, resources[name].len()))
            .collect();
        eprintln!("enabled 16x: {SITES} sites, {} plain bytes, {} compressed bytes, service bytes {:?}, load {load:?}, first rebuild ticks {:?} us", encoded.len(), compressed.len(), service_sizes, &resume_us[..4]);
    }

    #[test]
    fn p9b_1a_fix_injury_quota_counts_people_across_batches() {
        let sites = [id(1), id(2)];
        let people =
            [1, 2].map(|index| HumanID::from(slotmapd::KeyData::from_ffi((1 << 32) | index)));
        let mut saved = state(60, []).saved;
        saved.injuries = sites
            .into_iter()
            .map(|site| {
                (
                    site,
                    Injuries {
                        hour: 0,
                        people: people.into_iter().collect(),
                        at: None,
                    },
                )
            })
            .collect();
        let bytes = Bincode::encode(&saved).unwrap();
        let limits = DecodeLimits {
            humans: 2,
            buildings: 2,
            ..DecodeLimits::default()
        };
        assert!(limits
            .scope(|| Bincode::decode_bounded::<DemandSnapshot>(&bytes))
            .is_err());
    }

    #[test]
    fn p9b_1a_fix_invalid_person_continuation_is_rejected() {
        let city = authored_city(1);
        let site = authored_house(&city, 0);
        let minute = 60 + u64::from(cohort_key(site).0);
        *city.write::<prototypes::GameTime>() =
            prototypes::GameTime::new(Tick(crate::INITIAL_TICK + clock(minute).0));
        let snapshot = DemandSnapshot {
            origin: Some(clock(minute - 1)),
            next_minute: minute,
            after: Some(site),
            active: Some(Visit {
                site,
                minute,
                accrued_from: clock(minute - 1),
                person_position: usize::MAX,
            }),
            ..DemandSnapshot::default()
        };
        let mut bytes = Vec::new();
        snapshot.encode(&mut bytes).unwrap();
        let error = ServiceDemand::decode(&bytes, &city).err().unwrap();
        assert_eq!(error.to_string(), "invalid service demand cursor or site");
    }

    fn reopen_injury_slot(city: &Simulation) -> Result<Simulation, crate::SaveLoadError> {
        let slot = city.encode_slot(crate::SnapshotRevision::new(1))?;
        Simulation::load_compressed_snapshot(&slot.into_snapshot_bytes(), crate::MAX_SNAPSHOT_BYTES)
    }

    #[test]
    fn p9b_1a_injury_quota_round_trips_after_an_unqueued_departure() {
        use crate::souls::{human::spawn_human, lifecycle::despawn_human};
        use crate::utils::scheduler::drain_commands;

        let mut city = authored_city(1);
        let [first, second] = [0, 1].map(|index| authored_house(&city, index));
        let survivor = spawn_human(&mut city, first).unwrap();
        let departed = spawn_human(&mut city, second).unwrap();
        ServiceDemand::enable(&city);
        for site in [first, second] {
            city.read::<ServiceDemand>()
                .queue_injuries(&city, site, [survivor].into());
        }
        assert_eq!(reopen_injury_slot(&city).unwrap().hashes(), city.hashes());

        despawn_human(&mut city, departed);
        drain_commands(&mut city);
        assert_eq!(city.world.humans.len(), 1);
        let reopened = reopen_injury_slot(&city).expect("slot after unqueued departure");
        assert_eq!(reopened.hashes(), city.hashes());
        let demand = reopened.read::<ServiceDemand>();
        let state = demand.state.lock().unwrap();
        assert_eq!(state.injury_sites, [(survivor, first)].into());
        assert_eq!(state.saved.injury_skipped, 1);
    }

    #[test]
    fn p9b_1a_runtime_injury_quota_round_trips_at_three_population_scales() {
        use crate::souls::lifecycle::despawn_human;
        use crate::utils::scheduler::drain_commands;

        for scale in [1, 4, 16] {
            let mut city = authored_city(scale);
            let people: BTreeSet<_> = (0..usize::from(scale) * 2)
                .map(|index| {
                    let home = authored_house(&city, index);
                    crate::souls::human::spawn_human(&mut city, home).unwrap()
                })
                .collect();
            let sites: Vec<_> = (64..67).map(|index| authored_house(&city, index)).collect();
            ServiceDemand::enable(&city);
            let demand = city.read::<ServiceDemand>();
            let first_batch: BTreeSet<_> = people.iter().copied().take(people.len() / 2).collect();
            demand.queue_injuries(&city, sites[0], first_batch.clone());
            demand.queue_injuries(&city, sites[1], people.clone());
            demand.queue_injuries(&city, sites[2], people.clone());
            let state = demand.state.lock().unwrap();
            assert_eq!(state.injury_sites.len(), city.world.humans.len());
            assert_eq!(state.saved.injuries.len(), 2);
            assert_eq!(state.saved.injuries[&sites[1]].people, first_batch);
            assert_eq!(state.saved.injury_skipped, (people.len() * 3 / 2) as u64);
            let mut skipped = state.saved.injury_skipped;
            drop(state);
            drop(demand);
            let reopened = reopen_injury_slot(&city).unwrap();
            assert_eq!(reopened.hashes(), city.hashes());
            let demand = reopened.read::<ServiceDemand>();
            let mut seen = Vec::new();
            let work = demand.advance(
                &reopened,
                7,
                |person, roll| {
                    seen.push((person, roll));
                    true
                },
                |_, _| true,
            );
            let expected: Vec<_> = sites[..2]
                .iter()
                .flat_map(|&site| {
                    first_batch.iter().map(move |&person| {
                        (
                            person,
                            keyed_roll(7, 0, site, HEALTH_ONSET, person.data().as_ffi()),
                        )
                    })
                })
                .collect();
            assert_eq!(seen, expected);
            assert_eq!(work.person_rolls, people.len());

            let mut queued: BTreeSet<_> = sites[..2]
                .iter()
                .flat_map(|&site| first_batch.iter().map(move |&person| (site, person)))
                .collect();
            let mut residents: Vec<_> = people.iter().copied().collect();
            let mut rng = crate::RandProvider::new(u64::from(scale));
            // Start with a random unqueued resident to exercise the full quota at every scale.
            let mut next = first_batch.len() + rng.next_u32() as usize % first_batch.len();
            while !residents.is_empty() {
                let departed = residents.swap_remove(next);
                despawn_human(&mut city, departed);
                drain_commands(&mut city);
                let population = residents.len();
                assert_eq!(city.world.humans.len(), population);

                let before = queued.len();
                queued.retain(|&(_, person)| person != departed);
                while queued.len() > population {
                    queued.pop_last();
                }
                skipped += (before - queued.len()) as u64;

                let reopened = reopen_injury_slot(&city).unwrap_or_else(|error| {
                    panic!("{scale}x slot with {population} residents: {error:?}")
                });
                assert_eq!(reopened.hashes(), city.hashes());
                assert_eq!(city.read::<ServiceDemand>().counters(), (0, skipped));
                let demand = reopened.read::<ServiceDemand>();
                let state = demand.state.lock().unwrap();
                let actual: BTreeSet<_> = state
                    .injury_sites
                    .iter()
                    .map(|&(person, site)| (site, person))
                    .collect();
                assert_eq!(actual, queued);
                assert_eq!(state.saved.injury_skipped, skipped);

                if population != 0 {
                    next = rng.next_u32() as usize % population;
                }
            }
        }
    }

    #[test]
    fn p9b_1a_visits_union_keys_once_per_hour_and_compares_full_cursor() {
        let [behind, current, ahead] = (1..=10_000)
            .map(id)
            .filter(|&site| cohort_key(site).0 == 1)
            .take(3)
            .collect::<Vec<_>>()
            .try_into()
            .unwrap();
        let mut state = state(61, [cohort_key(current)]);
        let mut visits = Vec::new();
        let work = state.advance(
            clock(61),
            7,
            1,
            0,
            |_, _| unreachable!(),
            |visit, _| {
                assert_eq!(visit.site, current);
                false
            },
        );
        assert_eq!(work.sites, 1);

        for site in [behind, ahead] {
            let key = cohort_key(site);
            state.cohorts.insert(key);
            if state.saved.owes_in_current_bucket(key) {
                state.unstarted += 1;
            }
            state.saved.inserted.insert(site, clock(61));
        }
        let mut collect = |visit: &mut Visit, _: &mut PersonBudget| {
            visits.push(*visit);
            true
        };
        state.advance(
            clock(61),
            7,
            SITES_PER_TICK,
            0,
            |_, _| unreachable!(),
            &mut collect,
        );
        for minute in 62..=121 {
            state.advance(
                clock(minute),
                7,
                SITES_PER_TICK,
                0,
                |_, _| unreachable!(),
                &mut collect,
            );
        }
        assert_eq!(
            visits
                .iter()
                .map(|visit| (visit.site, visit.minute))
                .collect::<Vec<_>>(),
            [
                (current, 61),
                (ahead, 61),
                (behind, 121),
                (current, 121),
                (ahead, 121)
            ]
        );
        assert_eq!(visits[1].accrued_from, clock(61));
        assert_eq!(visits[2].accrued_from, clock(61));
        assert_eq!(state.saved.rolls_dropped, 0);
    }

    #[test]
    fn p9b_1a_saturation_counts_skips_and_preserves_surviving_draws() {
        let sites = (1..=96).map(id).map(cohort_key).collect::<Vec<_>>();
        let mut full = state(60, sites.iter().copied());
        let mut due = BTreeMap::new();
        for minute in 60..=239 {
            full.advance(
                clock(minute),
                11,
                SITES_PER_TICK,
                0,
                |_, _| unreachable!(),
                |visit, _| {
                    due.insert(
                        (visit.site, visit.minute),
                        keyed_roll(11, visit.minute / 60, visit.site, HEALTH_ONSET, 0),
                    );
                    true
                },
            );
        }
        let mut delayed = state(60, sites);
        let mut actual = BTreeMap::new();
        let mut visit = |visit: &mut Visit, _: &mut PersonBudget| {
            actual.insert(
                (visit.site, visit.minute),
                keyed_roll(11, visit.minute / 60, visit.site, HEALTH_ONSET, 0),
            );
            true
        };
        for _ in 0..400 {
            let work = delayed.advance(clock(239), 11, 1, 0, |_, _| unreachable!(), &mut visit);
            assert!(work.sites <= 1);
        }
        assert!(delayed.saved.rolls_dropped > 0);
        assert_eq!(
            delayed.saved.rolls_dropped as usize + actual.len(),
            due.len()
        );
        assert!(actual
            .iter()
            .all(|(key, value)| due.get(key) == Some(value)));
    }

    #[test]
    fn p9b_1a_restores_mid_bucket_position_and_observes_map_edits() {
        use crate::tests::TestCtx;
        use geom::{vec2, vec3};
        use prototypes::GameTime;

        let mut city = TestCtx::new_fast();
        city.build_roads(&[vec3(65., 115., 0.), vec3(325., 115., 0.)]);
        let first = city.build_house_near(vec2(120., 90.));
        crate::souls::human::spawn_human(&mut city.g, first).unwrap();
        let minute = u64::from(cohort_key(first).0) + 60;
        *city.g.write::<GameTime>() =
            GameTime::new(Tick(crate::INITIAL_TICK + clock(minute - 1).0));
        ServiceDemand::enable(&city.g);
        *city.g.write::<GameTime>() = GameTime::new(Tick(crate::INITIAL_TICK + clock(minute).0));
        let demand = city.g.read::<ServiceDemand>();
        let work = demand.advance(
            &city.g,
            69,
            |_, _| unreachable!(),
            |visit, people| {
                assert_eq!(visit.site, first);
                assert!(people.take());
                visit.person_position += 1;
                false
            },
        );
        assert_eq!(work.person_rolls, 1);
        drop(demand);

        let encoded = Bincode::encode(&city.g).unwrap();
        let resumed: Simulation = Bincode::decode(&encoded).unwrap();
        assert_eq!(resumed.hashes(), city.g.hashes());

        let advance = |sim: &Simulation| {
            let mut observed = None;
            let demand = sim.read::<ServiceDemand>();
            demand.advance(
                sim,
                69,
                |_, _| unreachable!(),
                |visit, _| {
                    observed = Some(*visit);
                    true
                },
            );
            observed.unwrap()
        };
        let observed = advance(&resumed);
        assert_eq!(observed, advance(&city.g));
        assert_eq!(observed.person_position, 1);
        assert_eq!(resumed.hashes(), city.g.hashes());

        let second = city.build_house_near(vec2(245., 90.));
        assert_ne!(first, second);
        let demand = city.g.read::<ServiceDemand>();
        assert!(demand
            .state
            .lock()
            .unwrap()
            .cohorts
            .ready
            .contains(&cohort_key(second)));
        drop(demand);
        city.g.map_mut().close_building(first).unwrap();
        assert!(!city
            .g
            .read::<ServiceDemand>()
            .state
            .lock()
            .unwrap()
            .cohorts
            .ready
            .contains(&cohort_key(first)));
    }

    #[test]
    fn p9b_1a_injuries_take_the_person_budget_before_hourly_visits() {
        let site = id(12);
        let people = (1..=4)
            .map(|id| HumanID::from(slotmapd::KeyData::from_ffi((1 << 32) | id)))
            .collect::<Vec<_>>();
        let minute = 60 + u64::from(cohort_key(site).0);
        let mut state = state(minute, [cohort_key(site)]);
        state.saved.injuries.insert(
            site,
            Injuries {
                hour: minute / 60,
                people: people.iter().copied().collect(),
                at: None,
            },
        );
        state
            .injury_order
            .insert((Tick((minute / 60) * TICKS_PER_HOUR), site));
        let mut seen = Vec::new();
        let mut injured = |person, draw| {
            seen.push((person, draw));
            person != people[0]
        };
        let mut hourly = |visit: &mut Visit, left: &mut PersonBudget| {
            if left.take() {
                visit.person_position += 1;
                return true;
            }
            false
        };
        for _ in 0..2 {
            let work = state.advance(clock(minute), 5, 1, 2, &mut injured, &mut hourly);
            assert_eq!(work.person_rolls, 2);
            assert_eq!(state.saved.active.unwrap().person_position, 0);
        }
        let work = state.advance(clock(minute), 5, 1, 2, &mut injured, &mut hourly);
        assert_eq!(work.person_rolls, 1);
        assert!(state.saved.active.is_none());
        assert_eq!(state.saved.injury_skipped, 1);
        assert_eq!(
            seen,
            people
                .iter()
                .map(|&person| {
                    (
                        person,
                        keyed_roll(5, minute / 60, site, HEALTH_ONSET, person.data().as_ffi()),
                    )
                })
                .collect::<Vec<_>>()
        );
    }

    #[test]
    fn p9b_1a_authored_residential_rates_and_unstaffed_retail_follow_domain_eligibility() {
        use crate::economy::Market;
        use crate::map::{BuildingKind, Density, ZoneCell, ZoneKind};
        use crate::map_dynamic::BuildingInfos;
        use crate::souls::{goods_company, growth::check_growable_lot, human};
        use crate::{SoulID, WorldCommand};
        use geom::{vec2, vec3, Vec2, OBB};
        use prototypes::{GameTime, GoodsCompanyID, ItemID};

        let mut sim = authored_city(1);
        sim.apply_commands([&WorldCommand::MapMakeConnection {
            from: crate::map::MapProject::ground(vec3(50., 180., 0.)),
            to: crate::map::MapProject::ground(vec3(460., 180., 0.)),
            inter: None,
            pat: crate::map::LanePatternBuilder::default().build(),
        }]);
        let house = authored_house(&sim, 1);
        let mut place = |kind| {
            let cell = ZoneCell {
                kind,
                density: Density::High,
            };
            let lot = {
                let map = sim.map();
                map.lots()
                    .values()
                    .find(|lot| check_growable_lot(&map, lot, cell).is_ok())
                    .unwrap()
                    .id
            };
            sim.place_zoned_growable(lot, cell).unwrap().building
        };
        let tower = place(ZoneKind::Residential);
        let mixed = place(ZoneKind::MixedUse);
        for home in [house, tower, mixed] {
            for _ in 0..2 {
                human::spawn_human(&mut sim, home).unwrap();
            }
        }

        let retailer = GoodsCompanyID::new("supermarket");
        let site = sim
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(90., 90.), Vec2::X, 15., 15.),
                BuildingKind::GoodsCompany(retailer),
                retailer.prototype().bgen,
                None,
                None,
            )
            .unwrap();
        let Some(SoulID::GoodsCompany(company)) =
            goods_company::company_soul(&mut sim, site, retailer)
        else {
            panic!("retail fixture company did not open");
        };
        assert!(sim.world.companies[company].workers.0.is_empty());
        let retail = ItemID::new("retail-goods");
        let seller = SoulID::GoodsCompany(company);
        sim.write::<Market>().produce(seller, retail, 25);
        let has_stock = sim.read::<Market>().capital(seller, retail) > 0;
        assert!(has_stock);

        ServiceDemand::enable(&sim);
        let demand = sim.read::<ServiceDemand>();
        let mut eligible = BTreeMap::new();
        for minute in 1..=MINUTES_PER_HOUR {
            *sim.write::<GameTime>() = GameTime::new(Tick(crate::INITIAL_TICK + clock(minute).0));
            demand.advance(
                &sim,
                7,
                |_, _| unreachable!(),
                |visit, _| {
                    let map = sim.map();
                    let building = map.get(visit.site).unwrap();
                    let residents = sim
                        .read::<BuildingInfos>()
                        .get(visit.site)
                        .unwrap()
                        .residents
                        .len();
                    assert!(eligible
                        .insert(
                            visit.site,
                            (
                                eligible_for_health(building).then_some(residents as u32),
                                eligible_for_crime(building, visit.site == site && has_stock),
                            )
                        )
                        .is_none());
                    true
                },
            );
        }
        assert_eq!(eligible[&site], (None, true));
        assert_eq!(demand.counters(), (0, 0));
        // Raise the onset rate to collect enough cases on these physical sites.
        const SEEDS: u32 = 65_536;
        const CRIME: u64 = 0x4352_494d_455f_5445;
        let probability = rate_threshold(12, NonZeroU64::new(1_000).unwrap());
        for home in [house, tower, mixed] {
            assert_eq!(eligible[&home], (Some(2), true));
            let residents = eligible[&home].0.unwrap();
            let cases = Binomial::new(residents, probability);
            let count: u32 = (0..u64::from(SEEDS))
                .map(|seed| cases.cases(seed, 1, home))
                .sum();
            let per_resident = f64::from(count) / f64::from(SEEDS * residents);
            assert!(
                (0.0108..=0.0132).contains(&per_resident),
                "{home:?}: {per_resident}"
            );
        }
        for (site, (_, crime)) in eligible {
            assert!(crime);
            let attempts = (0..u64::from(SEEDS))
                .filter(|&seed| u128::from(keyed_roll(seed, 1, site, CRIME, 0)) < probability)
                .count();
            let per_site = attempts as f64 / f64::from(SEEDS);
            assert!(
                (0.0108..=0.0132).contains(&per_site),
                "{site:?}: {per_site}"
            );
        }
    }

    #[test]
    fn p9b_1a_health_rate_is_per_resident_and_scales_by_represented_people() {
        let p = rate_threshold(6, NonZeroU64::new(1_000).unwrap());
        for n in [2, 32, 128] {
            assert_eq!(Binomial::new(n, 0).cases(1, 3, id(1)), 0);
            assert_eq!(Binomial::new(n, ONE).cases(1, 3, id(1)), n);
        }
        for per_agent in [1, 4, 16] {
            let scale = PopulationScale::try_new(per_agent).unwrap();
            let mut observed = Vec::new();
            for residents in [2, 32, 128] {
                let table = Binomial::new(residents, per_agent_threshold(p, scale));
                let cases: u64 = (0..256)
                    .flat_map(|seed| (1..=2048).map(move |site| (seed, site)))
                    .map(|(seed, site)| u64::from(table.cases(seed, 13, id(site))))
                    .sum();
                let represented = scale.persons(residents as usize) * 256 * 2048;
                let rate = cases as f64 / represented as f64;
                assert!(
                    (0.0054..=0.0066).contains(&rate),
                    "{residents}, {per_agent}: {rate}"
                );
                observed.push(rate);
            }
            assert!(
                observed.iter().copied().reduce(f64::max).unwrap()
                    / observed.iter().copied().reduce(f64::min).unwrap()
                    <= 1.10
            );
        }
    }
}

#[cfg(test)]
#[test]
fn p9b_2a_onset_consumes_the_collapse_queue_deterministically() {
    use geom::{vec2, vec3};

    let mut city = crate::tests::TestCtx::new_fast();
    city.build_roads(&[vec3(65., 115., 0.), vec3(325., 115., 0.)]);
    let home = city.build_house_near(vec2(120., 90.));
    let collapse = city.build_house_near(vec2(245., 90.));
    let person = crate::souls::human::spawn_human(&mut city.g, home).unwrap();
    ServiceDemand::enable(&city.g);
    city.g.read::<ServiceDemand>().queue_injuries(&city.g, collapse, [person].into());
    let save = Bincode::encode(&city.g).unwrap();
    let mut resumed = Simulation::decode_snapshot(&save).unwrap();
    city.tick_fast();
    resumed.tick(&mut Simulation::schedule(), &[]);
    for sim in [&city.g, &resumed] {
        let mut leftover = Vec::new();
        sim.read::<ServiceDemand>().advance(sim, 0, |person, roll| {
            leftover.push((person, roll));
            true
        }, |_, _| true);
        assert!(leftover.is_empty(), "the health update should consume the collapse roll");
    }
}
