use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::io;
use std::ops::Bound::{Excluded, Included};
use std::sync::{Arc, Mutex, Weak};

use common::saveload::{Bincode, DecodeLimits, Encoder};
use prototypes::{Tick, TICKS_PER_MINUTE};
use serde::de::{Error, MapAccess, Visitor};
use serde::{Deserialize, Deserializer, Serialize};
use slotmapd::Key;

use crate::map::{Building, BuildingID, Map};
use crate::souls::lifecycle::ClosureSweeps;
use crate::{HumanID, PopulationScale, Simulation};

pub const SITES_PER_TICK: usize = 256;
pub const PERSON_ROLLS_PER_TICK: usize = 1024;
const MINUTES_PER_HOUR: u64 = 60;
const ONE: u128 = 1 << 64;
const HEALTH_ONSET: u64 = 0x6845_414c_5448_4f4e;
const HEALTH_PICK: u64 = 0x6845_414c_5448_504b;

type CohortKey = (u8, BuildingID);

#[derive(Default)]
pub struct GarbageFleet;
#[derive(Default)]
pub struct HealthFleet;
#[derive(Default)]
pub struct PoliceFleet;

#[derive(Default)]
pub struct ServiceDemand {
    state: Arc<Mutex<State>>,
    // The disabled resource has a canonical empty encoding. This clock supplies
    // the initial lower bound when a later service first enables the walker.
    origin: Tick,
}

/// The map holds a weak observing handle. The cohort and its clock belong to
/// ServiceDemand and follow the resource when a different map is installed.
#[derive(Default)]
pub(crate) struct SiteObserver(Weak<Mutex<State>>);

impl SiteObserver {
    pub(crate) fn inserted(&self, building: &Building) {
        if let Some(state) = self.0.upgrade() {
            if is_cohort_member(building) {
                let mut state = state.lock().unwrap();
                if state.cohorts.insert(cohort_key(building.id)) {
                    let now = state.now;
                    state.saved.inserted.insert(building.id, now);
                }
            }
        }
    }

    pub(crate) fn removed(&self, site: BuildingID) {
        if let Some(state) = self.0.upgrade() {
            let mut state = state.lock().unwrap();
            state.cohorts.remove(&cohort_key(site));
            state.saved.inserted.remove(&site);
            if state.saved.active.is_some_and(|visit| visit.site == site) {
                state.saved.active = None;
            }
        }
    }
}

#[derive(Default)]
struct State {
    saved: DemandSnapshot,
    cohorts: BTreeSet<CohortKey>,
    now: Tick,
}

#[derive(Default, Serialize, Deserialize)]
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

#[derive(Serialize, Deserialize)]
struct Injuries {
    hour: u64,
    people: VecDeque<HumanID>,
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
        if let Some(remaining) = self.0.checked_sub(1) {
            self.0 = remaining;
            true
        } else {
            false
        }
    }
}

impl ServiceDemand {
    pub(crate) fn set_origin(&mut self, now: Tick) {
        self.origin = now;
    }

    /// Starts this resource at the current clock. Call this only once, when a
    /// service domain begins consuming visits.
    pub fn enable(sim: &Simulation) {
        let now = Tick(sim.get_tick());
        let demand = sim.read::<Self>();
        let mut map = sim.map_mut();
        let mut state = demand.state.lock().unwrap();
        if state.saved.origin.is_some() {
            return;
        }
        let origin = now.max(demand.origin);
        state.now = now;
        state.saved.origin = Some(origin);
        state.saved.next_minute = origin.0 / TICKS_PER_MINUTE + 1;
        state.rebuild(&map);
        map.service_site_observer = SiteObserver(Arc::downgrade(&demand.state));
    }

    pub(crate) fn advance_clock(sim: &Simulation, now: Tick) {
        let demand = sim.read::<Self>();
        if Arc::weak_count(&demand.state) != 0 {
            demand.state.lock().unwrap().now = now;
        }
    }

    pub(crate) fn encode(&self, output: &mut impl io::Write) -> io::Result<()> {
        Bincode::encode_writer(&self.state.lock().unwrap().saved, output)
    }

    pub(crate) fn decode(bytes: &[u8], sim: &Simulation) -> io::Result<Self> {
        let saved: DemandSnapshot = Bincode::decode_bounded(bytes)?;
        let now = Tick(sim.get_tick());
        let mut map = sim.map_mut();
        let sweeps = sim.read::<ClosureSweeps>();
        let known_site = |site| map.get(site).is_some() || sweeps.pending_site(site);
        let invalid = |reason| io::Error::new(io::ErrorKind::InvalidData, reason);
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
                || !known_site(visit.site)
        }) || saved
            .inserted
            .iter()
            .any(|(&site, &at)| !known_site(site) || at > now)
        {
            return Err(invalid("invalid service demand cursor or site"));
        }
        for (&site, batch) in &saved.injuries {
            if !known_site(site)
                || batch.hour > now.0 / TICKS_PER_MINUTE / MINUTES_PER_HOUR
                || batch.people.is_empty()
                || batch
                    .people
                    .iter()
                    .any(|&person| !sim.world.humans.contains_key(person))
                || batch
                    .people
                    .iter()
                    .zip(batch.people.iter().skip(1))
                    .any(|(a, b)| a >= b)
            {
                return Err(invalid("invalid service injury batch"));
            }
        }
        let mut state = State {
            saved,
            now,
            ..State::default()
        };
        let enabled = state.saved.origin.is_some();
        if enabled {
            state.rebuild(&map);
        }
        let state = Arc::new(Mutex::new(state));
        if enabled {
            map.service_site_observer = SiteObserver(Arc::downgrade(&state));
        }
        Ok(Self { state, origin: now })
    }

    /// Queue the distinct people present at collapse. The caller collects them
    /// on the loss tick; processing can resume in a later tick.
    pub fn queue_injuries(&self, site: BuildingID, people: BTreeSet<HumanID>, now: Tick) {
        let mut state = self.state.lock().unwrap();
        if state.saved.origin.is_some() && !people.is_empty() {
            state
                .saved
                .injuries
                .entry(site)
                .or_insert_with(|| Injuries {
                    hour: now.0 / TICKS_PER_MINUTE / MINUTES_PER_HOUR,
                    people: people.into_iter().collect(),
                });
        }
    }

    pub fn counters(&self) -> (u64, u64) {
        let state = self.state.lock().unwrap();
        (state.saved.rolls_dropped, state.saved.injury_skipped)
    }

    /// Run one shared pass. The injury callback returns false for a person who
    /// is dead or already has a case. The hourly callback retains its position
    /// by returning false after using the remaining person budget. Callbacks
    /// should update their own domain's records and leave cohort edits to the map.
    pub fn advance(
        &self,
        now: Tick,
        seed: u64,
        injury: impl FnMut(HumanID, u64) -> bool,
        visit: impl FnMut(&mut Visit, &mut PersonBudget) -> bool,
    ) -> DemandWork {
        self.state.lock().unwrap().advance(
            now,
            seed,
            SITES_PER_TICK,
            PERSON_ROLLS_PER_TICK,
            injury,
            visit,
        )
    }
}

impl State {
    fn rebuild(&mut self, map: &Map) {
        let mut sites = map.buildings().values();
        while sites.len() != 0 {
            self.cohorts.extend(
                sites
                    .by_ref()
                    .take(SITES_PER_TICK)
                    .filter(|building| is_cohort_member(building))
                    .map(|building| cohort_key(building.id)),
            );
        }
    }

    fn advance(
        &mut self,
        now: Tick,
        seed: u64,
        site_budget: usize,
        person_budget: usize,
        mut injury: impl FnMut(HumanID, u64) -> bool,
        mut visit: impl FnMut(&mut Visit, &mut PersonBudget) -> bool,
    ) -> DemandWork {
        let Some(origin) = self.saved.origin else {
            return DemandWork::default();
        };
        self.now = now;
        let mut work = DemandWork::default();
        let mut people = PersonBudget(person_budget);
        while let Some(mut entry) = self.saved.injuries.first_entry() {
            if !people.take() {
                break;
            }
            let site = *entry.key();
            let batch = entry.get_mut();
            let person = batch.people.pop_front().expect("nonempty injury batch");
            let roll = keyed_roll(seed, batch.hour, site, HEALTH_ONSET, person.data().as_ffi());
            if !injury(person, roll) {
                self.saved.injury_skipped = self.saved.injury_skipped.saturating_add(1);
            }
            if batch.people.is_empty() {
                entry.remove_entry();
            }
        }

        let minute = now.0 / TICKS_PER_MINUTE;
        let cutoff = minute.saturating_sub(MINUTES_PER_HOUR - 1);
        // A visit continued from a previous tick consumes one site unit too.
        if self.saved.active.is_some() {
            if site_budget == 0 {
                work.person_rolls = person_budget - people.0;
                return work;
            }
            work.sites = 1;
        }
        let mut completed_minutes = 0;
        while self.saved.next_minute <= minute && completed_minutes < MINUTES_PER_HOUR {
            if let Some(active) = &mut self.saved.active {
                if self.saved.next_minute < cutoff {
                    self.saved.rolls_dropped = self.saved.rolls_dropped.saturating_add(1);
                } else if !visit(active, &mut people) {
                    break;
                }
                self.saved.active = None;
            }

            let next_minute = self.saved.next_minute;
            let cohort = (next_minute % MINUTES_PER_HOUR) as u8;
            let sentinel = BuildingID::from(slotmapd::KeyData::from_ffi(0));
            let start = self
                .saved
                .after
                .map_or(Included((cohort, sentinel)), |id| Excluded((cohort, id)));
            let end = Excluded((cohort + 1, sentinel));
            let Some(&(_, site)) = self.cohorts.range((start, end)).next() else {
                self.saved.next_minute += 1;
                self.saved.after = None;
                completed_minutes += 1;
                continue;
            };
            if work.sites == site_budget {
                break;
            }
            work.sites += 1;
            self.saved.after = Some(site);
            let inserted = self.saved.inserted.get(&site).copied().unwrap_or(origin);
            if inserted.0 / TICKS_PER_MINUTE > next_minute {
                // A site added while the walker was behind starts with a live
                // visit, instead of drawing in a bucket before its insertion.
                continue;
            }
            if next_minute < cutoff {
                self.saved.rolls_dropped = self.saved.rolls_dropped.saturating_add(1);
                continue;
            }
            self.saved.inserted.remove(&site);
            let previous = Tick(next_minute.saturating_sub(MINUTES_PER_HOUR) * TICKS_PER_MINUTE);
            self.saved.active = Some(Visit {
                site,
                minute: next_minute,
                accrued_from: previous.max(inserted),
                person_position: 0,
            });
        }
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

fn decode_site_map<'de, D: Deserializer<'de>>(
    d: D,
) -> Result<BTreeMap<BuildingID, Tick>, D::Error> {
    let limits = DecodeLimits::current();
    decode_unique_map(d, limits.buildings)
}

fn decode_injury_map<'de, D: Deserializer<'de>>(
    d: D,
) -> Result<BTreeMap<BuildingID, Injuries>, D::Error> {
    let limits = DecodeLimits::current();
    decode_unique_map(d, limits.humans.min(limits.input_bytes))
}

fn decode_unique_map<'de, D, V>(d: D, limit: usize) -> Result<BTreeMap<BuildingID, V>, D::Error>
where
    D: Deserializer<'de>,
    V: Deserialize<'de>,
{
    struct Entries<V>(usize, std::marker::PhantomData<V>);
    impl<'de, V: Deserialize<'de>> Visitor<'de> for Entries<V> {
        type Value = BTreeMap<BuildingID, V>;

        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            f.write_str("bounded service records with unique site keys")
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

fn keyed_roll(seed: u64, hour: u64, site: BuildingID, purpose: u64, person_or_index: u64) -> u64 {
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
        State {
            cohorts: cohorts.into_iter().collect(),
            saved: DemandSnapshot {
                origin: Some(clock(minute - 1)),
                next_minute: minute,
                ..DemandSnapshot::default()
            },
            ..State::default()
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
            state.cohorts.insert(cohort_key(site));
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
        let minute = u64::from(cohort_key(first).0) + 60;
        *city.g.write::<GameTime>() = GameTime::new(clock(minute - 1));
        ServiceDemand::enable(&city.g);
        *city.g.write::<GameTime>() = GameTime::new(clock(minute));
        let demand = city.g.read::<ServiceDemand>();
        let work = demand.advance(
            clock(minute),
            69,
            |_, _| unreachable!(),
            |visit, people| {
                assert_eq!(visit.site, first);
                while people.take() {
                    visit.person_position += 1;
                }
                false
            },
        );
        assert_eq!(work.person_rolls, PERSON_ROLLS_PER_TICK);
        drop(demand);

        let encoded = Bincode::encode(&city.g).unwrap();
        let resumed: Simulation = Bincode::decode(&encoded).unwrap();
        assert_eq!(resumed.hashes(), city.g.hashes());

        let advance = |sim: &Simulation| {
            let mut observed = None;
            let demand = sim.read::<ServiceDemand>();
            demand.advance(
                clock(minute),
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
        assert_eq!(observed.person_position, PERSON_ROLLS_PER_TICK);
        assert_eq!(resumed.hashes(), city.g.hashes());

        let second = city.build_house_near(vec2(245., 90.));
        assert_ne!(first, second);
        let demand = city.g.read::<ServiceDemand>();
        assert!(demand
            .state
            .lock()
            .unwrap()
            .cohorts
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
            },
        );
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
