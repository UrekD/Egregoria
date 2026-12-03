//! Case-owned beds, walk-in care and sickness demand. Vehicle trips consume the
//! same case/bed authority as walk-ins.
use std::collections::{BTreeMap, BTreeSet};
use std::num::NonZeroU64;
use std::ops::Bound::{Excluded, Unbounded};

use common::saveload::DecodeLimits;
use prototypes::{
    try_prototype, CareServiceSpec, ServiceID, ServiceKind, Tick, TICKS_PER_HOUR, TICKS_PER_MINUTE,
};
use serde::{Deserialize, Deserializer, Serialize};
use slotmapd::Key;

use super::claims::{
    ClaimConflict, ClaimKey, ClaimOwner, ClaimRegistry, ClaimSet, ClaimTicket, GeoClaim, TripId,
};
use super::demand::{self, Binomial, DemandStep, PersonBudget, ServiceDemand, Visit};
use super::garbage::WasteBook;
use crate::map::{Building, BuildingID, BuildingKind};
use crate::map_dynamic::{BuildingInfos, EnvGrid};
use crate::souls::events::elapsed_tick;
use crate::transportation::Location;
use crate::{HumanID, Simulation, SimulationOptions, SoulID, VehicleID};

const HEALTH_GROUP: u64 = 0x6845_414c_5448_4752;
const HEALTH_SEVERITY: u64 = 0x6845_414c_5448_5356;
const PERSON_HOURLY_ONSET: u64 = 6;
const RATE_DENOMINATOR: NonZeroU64 = NonZeroU64::new(10_000).unwrap();
const INJURY_CHANCE: u64 = 2_500;
const MILD_SHARE: u64 = 7_000;
const MODERATE_OR_MILD_SHARE: u64 = 9_500;
const BED_WAIT: u64 = 25 * TICKS_PER_MINUTE;
const BED_RETRY: u64 = 2 * TICKS_PER_MINUTE;
const ROUTE_POLL: u64 = TICKS_PER_MINUTE;
const ROUTE_STALL: u64 = 10 * TICKS_PER_MINUTE;
const HOME_RECOVERY: [u64; 3] = [6 * TICKS_PER_HOUR, 12 * TICKS_PER_HOUR, 24 * TICKS_PER_HOUR];
const AFTER_CARE: u64 = TICKS_PER_HOUR;
const WAIT_BINS: usize = 32;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Severity {
    Mild,
    Moderate,
    Severe,
}

impl Severity {
    fn from_roll(roll: u64) -> Self {
        if u128::from(roll) < demand::rate_threshold(MILD_SHARE, RATE_DENOMINATOR) {
            Self::Mild
        } else if u128::from(roll)
            < demand::rate_threshold(MODERATE_OR_MILD_SHARE, RATE_DENOMINATOR)
        {
            Self::Moderate
        } else {
            Self::Severe
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum CaseOrigin {
    Illness { site: BuildingID },
    Injury { site: BuildingID },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct BedRef {
    pub clinic: BuildingID,
    pub slot: u16,
}

impl BedRef {
    /// Both walk-ins and ambulance assignments use the same case-owned claim.
    /// The trip identity belongs to `CaseStatus` and survives the vehicle handoff.
    pub fn claim(self) -> (ClaimKey, ClaimOwner) {
        (
            ClaimKey::Bed(self.clinic, self.slot),
            ClaimOwner {
                fleet: ServiceKind::Health,
                site: self.clinic,
                bay: 0,
                trip: None,
                role: None,
            },
        )
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum CaseStatus {
    Waiting,
    Assigned {
        trip: TripId,
        bed: BedRef,
    },
    Boarded {
        trip: TripId,
        bed: BedRef,
    },
    InCare {
        clinic: BuildingID,
        bed: BedRef,
        until: Tick,
    },
    Recovering {
        until: Tick,
    },
}

impl CaseStatus {
    pub fn bed(self) -> Option<BedRef> {
        match self {
            Self::Assigned { bed, .. } | Self::Boarded { bed, .. } | Self::InCare { bed, .. } => {
                Some(bed)
            }
            Self::Waiting | Self::Recovering { .. } => None,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
struct WalkIn {
    clinic: BuildingID,
    last_pos: [u32; 3],
    progress_at: Tick,
    arrived_at: Option<Tick>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Case {
    pub severity: Severity,
    pub since: Tick,
    pub origin: CaseOrigin,
    pub status: CaseStatus,
    wake: Option<Tick>,
    stage_since: Tick,
    walk_in: Option<WalkIn>,
    clinic_after: Option<BuildingID>,
    treated: bool,
}

impl Case {
    pub(crate) fn walk_in_clinic(self) -> Option<BuildingID> {
        self.walk_in.map(|walk| walk.clinic)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct CaseLedger {
    pub cases: u64,
    pub treated: u64,
    pub recovered_home: u64,
    pub lost: u64,
}

impl CaseLedger {
    pub fn is_balanced(self, open: usize) -> bool {
        u128::from(self.cases)
            == u128::from(self.treated)
                + u128::from(self.recovered_home)
                + u128::from(self.lost)
                + open as u128
    }
}

#[derive(Default, Serialize, Deserialize)]
pub struct Conditions {
    #[serde(deserialize_with = "decode_cases")]
    cases: BTreeMap<HumanID, Case>,
    ledger: CaseLedger,
    waits: [u64; WAIT_BINS],
    onset_cursor: Option<OnsetCursor>,
    #[serde(skip)]
    beds: BTreeMap<BuildingID, ClinicBeds>,
    #[serde(skip)]
    due: BTreeSet<(Tick, HumanID)>,
}

/// Contiguous occupied slot ranges, with an exclusive end. The first free
/// slot is known even at a full clinic, without scanning the bed occupants.
#[derive(Default)]
struct ClinicBeds {
    owners: BTreeMap<u16, HumanID>,
    runs: BTreeMap<u32, u32>,
}

impl ClinicBeds {
    fn insert(&mut self, slot: u16, person: HumanID) {
        let previous = self.owners.insert(slot, person);
        debug_assert!(previous.is_none());
        let slot = u32::from(slot);
        let left = self
            .runs
            .range(..slot)
            .next_back()
            .filter(|&(_, &end)| end == slot)
            .map(|(&start, _)| start);
        let end = self.runs.remove(&(slot + 1)).unwrap_or(slot + 1);
        self.runs.insert(left.unwrap_or(slot), end);
    }

    fn remove(&mut self, slot: u16) -> Option<HumanID> {
        let owner = self.owners.remove(&slot)?;
        let slot = u32::from(slot);
        let (&start, &end) = self
            .runs
            .range(..=slot)
            .next_back()
            .expect("occupied range");
        if start == slot {
            self.runs.remove(&start);
        } else {
            self.runs.insert(start, slot);
        }
        if slot + 1 < end {
            self.runs.insert(slot + 1, end);
        }
        Some(owner)
    }
}

impl Conditions {
    pub fn case(&self, person: HumanID) -> Option<&Case> {
        self.cases.get(&person)
    }

    pub fn cases(&self) -> impl Iterator<Item = (HumanID, &Case)> {
        self.cases.iter().map(|(&person, case)| (person, case))
    }

    pub fn is_sick(&self, person: HumanID) -> bool {
        self.cases.contains_key(&person)
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.cases.is_empty()
    }

    pub fn ledger(&self) -> CaseLedger {
        self.ledger
    }

    pub fn bed_owner(&self, bed: BedRef) -> Option<HumanID> {
        self.beds.get(&bed.clinic)?.owners.get(&bed.slot).copied()
    }

    pub fn occupied_beds(&self, clinic: BuildingID) -> usize {
        self.beds.get(&clinic).map_or(0, |beds| beds.owners.len())
    }

    pub fn available_bed(&self, clinic: BuildingID, spec: CareServiceSpec) -> Option<BedRef> {
        let slot = self
            .beds
            .get(&clinic)
            .and_then(|beds| beds.runs.get(&0))
            .copied()
            .unwrap_or(0);
        if slot >= spec.beds {
            return None;
        }
        u16::try_from(slot).ok().map(|slot| BedRef { clinic, slot })
    }

    fn index_bed(&mut self, bed: BedRef, person: HumanID) {
        self.beds
            .entry(bed.clinic)
            .or_default()
            .insert(bed.slot, person);
    }

    /// In game minutes. The last histogram bucket represents 31 minutes or more.
    pub fn bed_wait_p95_minutes(&self) -> Option<u64> {
        let count = self.waits.iter().map(|&n| u128::from(n)).sum::<u128>();
        if count == 0 {
            return None;
        }
        let rank = (count * 95).div_ceil(100);
        let mut seen = 0;
        self.waits
            .iter()
            .position(|&n| {
                seen += u128::from(n);
                seen >= rank
            })
            .map(|minute| minute as u64)
    }

    pub(crate) fn wire_empty(&self) -> bool {
        self.ledger.cases == 0 && self.onset_cursor.is_none()
    }

    fn write_case(&mut self, person: HumanID, case: Case) {
        if let Some(old) = self.cases.insert(person, case) {
            if let Some(wake) = old.wake {
                self.due.remove(&(wake, person));
            }
        }
        if let Some(wake) = case.wake {
            self.due.insert((wake, person));
        }
    }

    fn start(
        &mut self,
        person: HumanID,
        severity: Severity,
        origin: CaseOrigin,
        now: Tick,
    ) -> bool {
        if self.is_sick(person) {
            return false;
        }
        let Some(total) = self.ledger.cases.checked_add(1) else {
            return false;
        };
        self.ledger.cases = total;
        self.write_case(
            person,
            Case {
                severity,
                since: now,
                origin,
                status: CaseStatus::Waiting,
                wake: Some(now),
                stage_since: now,
                walk_in: None,
                clinic_after: None,
                treated: false,
            },
        );
        true
    }

    /// Creates a case for an existing resident. Used by authored health fixtures.
    pub fn register_case(
        sim: &Simulation,
        person: HumanID,
        severity: Severity,
        origin: CaseOrigin,
    ) -> bool {
        let site = match origin {
            CaseOrigin::Illness { site } | CaseOrigin::Injury { site } => site,
        };
        if site.is_null() || !sim.world.humans.contains_key(person) {
            return false;
        }
        ServiceDemand::enable(sim);
        sim.write::<Self>()
            .start(person, severity, origin, elapsed_tick(sim))
    }

    /// Reserve a bed together with the caller's vehicle, crew and geometry claims.
    /// A rejected reservation leaves the case and all claims untouched. The
    /// returned ticket owns the trip claims. The case retains its own bed claim.
    pub fn try_assign(
        sim: &Simulation,
        person: HumanID,
        trip: TripId,
        bed: BedRef,
        keys: &[(ClaimKey, ClaimOwner)],
        geometry: &[GeoClaim],
        idle_vehicle: Option<(VehicleID, ClaimOwner)>,
    ) -> Result<ClaimTicket, ClaimConflict> {
        let mut conditions = sim.write::<Self>();
        let mut case = conditions
            .case(person)
            .copied()
            .ok_or(ClaimConflict::Trip)?;
        if case.status != CaseStatus::Waiting
            || case.severity != Severity::Severe
            || case.walk_in.is_some()
            || trip.site.is_null()
            || trip.serial == 0
        {
            return Err(ClaimConflict::Trip);
        }
        if !valid_bed(sim, bed) || conditions.bed_owner(bed).is_some() {
            return Err(ClaimConflict::Key(bed.claim().0));
        }
        let keys: Vec<_> = keys.iter().copied().chain([bed.claim()]).collect();
        let registry = sim.read::<ClaimRegistry>();
        let mut claims = registry.write().unwrap();
        let mut ticket = match idle_vehicle {
            Some((vehicle, idle)) => claims.assign(vehicle, idle, &keys, geometry),
            None => claims.try_claim_all(&keys, geometry),
        }?;
        ticket.remove_key(bed.claim().0);
        case.status = CaseStatus::Assigned { trip, bed };
        case.walk_in = None;
        case.clinic_after = None;
        case.wake = None;
        conditions.index_bed(bed, person);
        conditions.write_case(person, case);
        Ok(ticket)
    }

    /// Commit the case transition once the caller has physically boarded the patient.
    pub fn record_boarding(sim: &Simulation, person: HumanID, expected_trip: TripId) -> bool {
        let mut conditions = sim.write::<Self>();
        let Some(mut case) = conditions.case(person).copied() else {
            return false;
        };
        let CaseStatus::Assigned { trip, bed } = case.status else {
            return false;
        };
        if trip != expected_trip
            || !matches!(sim.world.humans[person].location, Location::Vehicle(_))
        {
            return false;
        }
        case.status = CaseStatus::Boarded { trip, bed };
        conditions.write_case(person, case);
        true
    }

    /// Commit the handover after the caller puts the patient inside the reserved clinic.
    pub fn record_handover(sim: &Simulation, person: HumanID, expected_trip: TripId) -> bool {
        let mut conditions = sim.write::<Self>();
        let Some(case) = conditions.case(person).copied() else {
            return false;
        };
        let CaseStatus::Boarded { trip, bed } = case.status else {
            return false;
        };
        if trip != expected_trip
            || sim.world.humans[person].location != Location::Building(bed.clinic)
        {
            return false;
        }
        let Some((_, _, spec)) = clinic_at(sim, bed.clinic) else {
            return false;
        };
        conditions.admit(person, case, bed, spec, elapsed_tick(sim));
        true
    }

    /// Release a reservation after the vehicle workflow has safely detached the patient.
    pub fn requeue(sim: &Simulation, person: HumanID, expected_trip: TripId) -> bool {
        let mut conditions = sim.write::<Self>();
        let Some(case) = conditions.case(person).copied() else {
            return false;
        };
        if !matches!(case.status, CaseStatus::Assigned { trip, .. } | CaseStatus::Boarded { trip, .. } if trip == expected_trip)
        {
            return false;
        }
        conditions.release_bed(sim, person, case.status);
        conditions.requeue_waiting(person, case, elapsed_tick(sim));
        true
    }

    fn admit(
        &mut self,
        person: HumanID,
        mut case: Case,
        bed: BedRef,
        spec: CareServiceSpec,
        now: Tick,
    ) {
        if case.status.bed().is_none() {
            self.index_bed(bed, person);
        }
        let until = deadline(now, u64::from(spec.treat_minutes) * TICKS_PER_MINUTE);
        case.status = CaseStatus::InCare {
            clinic: bed.clinic,
            bed,
            until,
        };
        case.walk_in = None;
        case.clinic_after = None;
        case.wake = Some(until);
        let minute = (now.0.saturating_sub(case.since.0)).div_ceil(TICKS_PER_MINUTE);
        let bin = &mut self.waits[minute.min(WAIT_BINS as u64 - 1) as usize];
        *bin = bin.saturating_add(1);
        self.write_case(person, case);
    }

    fn release_bed(&mut self, sim: &Simulation, person: HumanID, status: CaseStatus) {
        if let Some(bed) = status.bed() {
            let beds = self.beds.get_mut(&bed.clinic).expect("indexed clinic");
            let removed = beds.remove(bed.slot);
            debug_assert_eq!(removed, Some(person));
            if beds.owners.is_empty() {
                self.beds.remove(&bed.clinic);
            }
            sim.read::<ClaimRegistry>()
                .write()
                .unwrap()
                .release_all(ClaimTicket::keys(vec![bed.claim()]));
        }
    }

    fn requeue_waiting(&mut self, person: HumanID, mut case: Case, now: Tick) {
        case.status = CaseStatus::Waiting;
        case.walk_in = None;
        case.clinic_after = None;
        case.stage_since = now;
        case.wake = Some(deadline(now, 1));
        self.write_case(person, case);
    }

    fn remove(&mut self, sim: &Simulation, person: HumanID, lost: bool) {
        let Some(case) = self.cases.remove(&person) else {
            return;
        };
        if let Some(wake) = case.wake {
            self.due.remove(&(wake, person));
        }
        self.release_bed(sim, person, case.status);
        if lost {
            self.ledger.lost += 1;
        } else if case.treated {
            self.ledger.treated += 1;
        } else {
            self.ledger.recovered_home += 1;
        }
    }

    pub(super) fn validate_onset_cursor(&self, active: Option<Visit>) -> bool {
        // A map edit can remove the active site between ticks. A stale cursor
        // is inert and the next visit replaces it.
        self.onset_cursor.is_none_or(|cursor| {
            !cursor.site.is_null()
                && (1..=TICKS_PER_HOUR).contains(&cursor.group)
                && active
                    .is_none_or(|visit| visit.site == cursor.site && visit.minute == cursor.minute)
        })
    }

    pub(super) fn restore(
        &mut self,
        sim: &Simulation,
        claims: &mut ClaimSet,
    ) -> Result<(), &'static str> {
        if !self.ledger.is_balanced(self.cases.len())
            || self.waits.iter().map(|&n| u128::from(n)).sum::<u128>()
                > u128::from(self.ledger.cases) * (u128::from(elapsed_tick(sim).0) + 1)
        {
            return Err("unbalanced health case ledger");
        }
        let now = elapsed_tick(sim);
        let infos = sim.read::<BuildingInfos>();
        for (&person, case) in &self.cases {
            let human = sim
                .world
                .humans
                .get(person)
                .ok_or("health case refers to absent person")?;
            let site = match case.origin {
                CaseOrigin::Illness { site } | CaseOrigin::Injury { site } => site,
            };
            if site.is_null()
                || case.since > case.stage_since
                || case.stage_since > now
                || case.wake.is_some_and(|wake| wake < case.since)
                || case.clinic_after.is_some_and(|site| site.is_null())
                || case.walk_in.is_some_and(|walk| {
                    walk.clinic.is_null()
                        || walk.progress_at > now
                        || walk.progress_at < case.stage_since
                        || walk
                            .last_pos
                            .into_iter()
                            .any(|bits| !f32::from_bits(bits).is_finite())
                        || walk
                            .arrived_at
                            .is_some_and(|at| at < case.stage_since || at > now)
                })
                || (case.walk_in.is_some() || case.clinic_after.is_some())
                    && case.status != CaseStatus::Waiting
                || case.treated && !matches!(case.status, CaseStatus::Recovering { .. })
            {
                return Err("invalid health case metadata");
            }
            let valid = match case.status {
                CaseStatus::Waiting => case.wake.is_some(),
                CaseStatus::Recovering { until } => case.wake == Some(until),
                CaseStatus::InCare { clinic, bed, until } => {
                    clinic == bed.clinic
                        && human.location == Location::Building(clinic)
                        && case.wake == Some(until)
                        && infos
                            .get(clinic)
                            .is_some_and(|info| info.inside.contains(&SoulID::Human(person)))
                }
                CaseStatus::Assigned { trip, .. } | CaseStatus::Boarded { trip, .. } => {
                    case.wake.is_none()
                        && case.severity == Severity::Severe
                        && !trip.site.is_null()
                        && trip.serial != 0
                        && (!matches!(case.status, CaseStatus::Boarded { .. })
                            || matches!(human.location, Location::Vehicle(v) if sim.world.vehicles.contains_key(v)))
                }
            };
            if !valid {
                return Err("invalid health case status");
            }
            if let Some(wake) = case.wake {
                self.due.insert((wake, person));
            }
            if let Some(bed) = case.status.bed() {
                if !valid_bed(sim, bed) || self.bed_owner(bed).is_some() {
                    return Err("invalid or duplicate health bed");
                }
                let (key, owner) = bed.claim();
                self.beds
                    .entry(bed.clinic)
                    .or_default()
                    .insert(bed.slot, person);
                claims.insert(key, owner).map_err(|error| error.reason())?;
            }
        }
        Ok(())
    }
}

fn decode_cases<'de, D: Deserializer<'de>>(d: D) -> Result<BTreeMap<HumanID, Case>, D::Error> {
    demand::decode_unique_map(d, DecodeLimits::current().humans)
}

pub(crate) fn care_spec(building: &Building) -> Option<CareServiceSpec> {
    let BuildingKind::GoodsCompany(proto) = building.kind else {
        return None;
    };
    try_prototype(ServiceID::from(proto))?.care
}

fn clinic_at(sim: &Simulation, clinic: BuildingID) -> Option<(geom::Vec3, f32, CareServiceSpec)> {
    let map = sim.map();
    let building = map.get(clinic)?;
    if !map.is_open_site(clinic) {
        return None;
    }
    let BuildingKind::GoodsCompany(proto) = building.kind else {
        return None;
    };
    let proto = try_prototype(ServiceID::from(proto))?;
    Some((building.door_pos, proto.radius_m, proto.care?))
}

fn valid_bed(sim: &Simulation, bed: BedRef) -> bool {
    clinic_at(sim, bed.clinic).is_some_and(|(_, _, spec)| u32::from(bed.slot) < spec.beds)
}

/// Capture actual occupants before closure settlement evicts the address.
/// Both local occupancy records are inspected and counted in the closure meter.
pub(crate) fn queue_collapse_injuries(sim: &Simulation, site: BuildingID) -> u32 {
    let infos = sim.read::<BuildingInfos>();
    let Some(info) = infos.get(site) else {
        return 0;
    };
    let probes = info.inside.len() + info.residents.len();
    let people: BTreeSet<_> = info
        .inside
        .iter()
        .chain(&info.residents)
        .filter_map(|soul| {
            let SoulID::Human(person) = *soul else {
                return None;
            };
            sim.world
                .humans
                .get(person)
                .filter(|human| human.location == Location::Building(site))?;
            Some(person)
        })
        .collect();
    drop(infos);
    if !people.is_empty() {
        ServiceDemand::enable(sim);
        sim.read::<ServiceDemand>()
            .queue_injuries(sim, site, people);
    }
    u32::try_from(probes).unwrap_or(u32::MAX)
}

pub(super) fn accrue(
    sim: &Simulation,
    waste: &mut WasteBook,
    accrue_waste: impl FnMut(&mut WasteBook, Visit),
) {
    let seed = sim.read::<SimulationOptions>().seed;
    accrue_with_seed(sim, waste, seed, accrue_waste);
}

fn accrue_with_seed(
    sim: &Simulation,
    waste: &mut WasteBook,
    seed: u64,
    mut accrue_waste: impl FnMut(&mut WasteBook, Visit),
) {
    let now = elapsed_tick(sim);
    let mut cases = sim.write::<Conditions>();
    let demand = sim.read::<ServiceDemand>();
    demand.advance_services(sim, seed, |step| match step {
        DemandStep::Injury {
            site,
            hour,
            person,
            roll,
        } => {
            if cases.is_sick(person) {
                return false;
            }
            if u128::from(roll) < demand::rate_threshold(INJURY_CHANCE, RATE_DENOMINATOR) {
                cases.start(
                    person,
                    severity(seed, hour, site, person),
                    CaseOrigin::Injury { site },
                    now,
                );
            }
            true
        }
        DemandStep::Visit(visit, budget) => {
            if !hourly_onset(sim, &mut cases, waste, seed, now, visit, budget) {
                return false;
            }
            accrue_waste(waste, *visit);
            true
        }
    });
}

fn severity(seed: u64, hour: u64, site: BuildingID, person: HumanID) -> Severity {
    Severity::from_roll(demand::keyed_roll(
        seed,
        hour,
        site,
        HEALTH_SEVERITY,
        person.data().as_ffi(),
    ))
}

// Runtime residential prototypes have at most MAX_PROFILED_SLOTS occupants.
// A larger historical or authored resident index is consumed in stable groups
// of one meter's capacity. The sum of the independent groups is still binomial.
#[derive(Clone, Copy, Serialize, Deserialize)]
struct OnsetCursor {
    site: BuildingID,
    minute: u64,
    after: SoulID,
    group: u64,
}

fn hourly_onset(
    sim: &Simulation,
    cases: &mut Conditions,
    waste: &WasteBook,
    seed: u64,
    now: Tick,
    visit: &Visit,
    budget: &mut PersonBudget,
) -> bool {
    let cursor = cases
        .onset_cursor
        .take()
        .filter(|cursor| cursor.site == visit.site && cursor.minute == visit.minute);
    let map = sim.map();
    let Some(site) = map
        .get(visit.site)
        .filter(|site| map.is_open_site(site.id) && demand::eligible_for_health(site))
    else {
        return true;
    };
    let infos = sim.read::<BuildingInfos>();
    let Some(info) = infos.get(site.id) else {
        return true;
    };
    let elapsed = (visit.minute * TICKS_PER_MINUTE)
        .saturating_sub(visit.accrued_from.0)
        .min(TICKS_PER_HOUR);
    if elapsed == 0 || info.residents.is_empty() {
        return true;
    }
    // One resident unit covers the eligibility probe, at most one binomial
    // coefficient, and a bounded rank operation in this group. Charge before
    // examining any resident, independent of cases or existing indexes.
    let count = info.residents.len().min(demand::PERSON_ROLLS_PER_TICK);
    if !budget.take_many(count) {
        cases.onset_cursor = cursor;
        return false;
    }
    let lower = cursor.map_or(Unbounded, |cursor| Excluded(cursor.after));
    let mut residents = info.residents.range((lower, Unbounded));
    let mut people = Vec::new();
    let mut last = None;
    for &soul in residents.by_ref().take(count) {
        last = Some(soul);
        if let SoulID::Human(person) = soul {
            if !cases.is_sick(person) && sim.world.humans.contains_key(person) {
                people.push(person);
            }
        }
    }
    let group = cursor.map_or(0, |cursor| cursor.group);
    if let Some(after) = last.filter(|_| residents.next().is_some()) {
        cases.onset_cursor = Some(OnsetCursor {
            site: site.id,
            minute: visit.minute,
            after,
            group: group + 1,
        });
    }
    let pollution = sim.read::<EnvGrid>().pollution_at(site.obb.center());
    let pollution_bp = (pollution.clamp(0.0, 100.0) * 100.0) as u64 + 10_000;
    let overflow_multiplier = if waste.overflow(site.id) { 3 } else { 2 };
    let person_threshold = demand::rate_threshold(
        PERSON_HOURLY_ONSET * elapsed * pollution_bp * overflow_multiplier,
        NonZeroU64::new(RATE_DENOMINATOR.get() * TICKS_PER_HOUR * 10_000 * 2).unwrap(),
    );
    let threshold = demand::per_agent_threshold(person_threshold, sim.population_scale());
    let hour = visit.minute / 60;
    let group_seed = if group == 0 {
        seed
    } else {
        demand::keyed_roll(seed, hour, site.id, HEALTH_GROUP, group)
    };
    let count = Binomial::new(people.len() as u32, threshold).cases(group_seed, hour, site.id);
    let mut ranks = ResidentRanks::new(people.len());
    for index in 0..count {
        let remaining = people.len() as u32 - index;
        let rank = demand::selected_resident(group_seed, hour, site.id, index, remaining).unwrap();
        let person = people[ranks.remove_rank(rank)];
        cases.start(
            person,
            severity(seed, hour, site.id, person),
            CaseOrigin::Illness { site: site.id },
            now,
        );
    }
    cases.onset_cursor.is_none()
}

/// Fenwick tree over the remaining residents, in SoulID order. A draw and
/// removal take logarithmic time even when a tower has many cases in one hour.
struct ResidentRanks(Vec<usize>);

impl ResidentRanks {
    fn new(count: usize) -> Self {
        Self((0..=count).map(|i| i & i.wrapping_neg()).collect())
    }

    fn remove_rank(&mut self, mut rank: usize) -> usize {
        let count = self.0.len() - 1;
        let mut step = 1 << count.ilog2();
        let mut index = 0;
        while step > 0 {
            let next = index + step;
            if next <= count && self.0[next] <= rank {
                rank -= self.0[next];
                index = next;
            }
            step /= 2;
        }
        let mut cursor = index + 1;
        while cursor <= count {
            self.0[cursor] -= 1;
            cursor += cursor & cursor.wrapping_neg();
        }
        index
    }
}

fn deadline(now: Tick, duration: u64) -> Tick {
    Tick(now.0.saturating_add(duration))
}

fn recover(person: HumanID, mut case: Case, cases: &mut Conditions, now: Tick, treated: bool) {
    let duration = if treated {
        AFTER_CARE
    } else {
        HOME_RECOVERY[case.severity as usize]
    };
    let until = deadline(now, duration);
    case.status = CaseStatus::Recovering { until };
    case.treated = treated;
    case.clinic_after = None;
    case.walk_in = None;
    case.wake = Some(until);
    cases.write_case(person, case);
}

fn route_position(sim: &Simulation, person: HumanID) -> geom::Vec3 {
    let human = &sim.world.humans[person];
    let position = match human.location {
        Location::Building(site) => sim.map().get(site).map(|building| building.door_pos),
        Location::Vehicle(vehicle) | Location::Transit(vehicle) => sim
            .world
            .vehicles
            .get(vehicle)
            .map(|vehicle| vehicle.trans.pos),
        Location::Outside => None,
    };
    position.unwrap_or(human.trans.pos)
}

fn step_waiting(
    sim: &Simulation,
    cases: &mut Conditions,
    person: HumanID,
    mut case: Case,
    now: Tick,
) -> bool {
    let human = &sim.world.humans[person];
    if let Some(mut walk) = case.walk_in {
        if let Some((_, _, spec)) = clinic_at(sim, walk.clinic) {
            if human.location == Location::Building(walk.clinic) && !human.router.has_route_step() {
                if let Some(bed) = cases.available_bed(walk.clinic, spec) {
                    if sim
                        .read::<ClaimRegistry>()
                        .write()
                        .unwrap()
                        .try_claim_all(&[bed.claim()], &[])
                        .is_ok()
                    {
                        cases.admit(person, case, bed, spec, now);
                        return true;
                    }
                }
                let arrived = *walk.arrived_at.get_or_insert(now);
                if now.0.saturating_sub(arrived.0) < BED_WAIT {
                    case.walk_in = Some(walk);
                    case.wake = Some(deadline(now, BED_RETRY));
                    cases.write_case(person, case);
                    return false;
                }
                let next_severity = match case.severity {
                    Severity::Mild => Some(Severity::Moderate),
                    Severity::Moderate => Some(Severity::Severe),
                    Severity::Severe => None,
                };
                if let Some(next) = next_severity {
                    case.severity = next;
                    cases.requeue_waiting(person, case, now);
                    return false;
                }
            } else {
                let position = position_bits(route_position(sim, person));
                if position != walk.last_pos {
                    walk.last_pos = position;
                    walk.progress_at = now;
                }
                if now.0.saturating_sub(walk.progress_at.0) < ROUTE_STALL {
                    case.walk_in = Some(walk);
                    case.wake = Some(deadline(now, ROUTE_POLL));
                    cases.write_case(person, case);
                    return false;
                }
            }
        }
        case.walk_in = None;
    }
    // Severe patients give ambulance assignment the first window. If no trip
    // owns the case by the deadline, the same ordinary walk-in path takes over.
    if case.severity == Severity::Severe
        && case.clinic_after.is_none()
        && now.0.saturating_sub(case.stage_since.0) < BED_WAIT
    {
        case.wake = Some(deadline(case.stage_since, BED_WAIT));
    } else if let Some(clinic) = sim.read::<ServiceDemand>().next_clinic(case.clinic_after) {
        case.clinic_after = Some(clinic);
        let origin = route_position(sim, person);
        if clinic_at(sim, clinic)
            .is_some_and(|(door, radius, _)| origin.distance2(door) <= radius * radius)
        {
            case.walk_in = Some(WalkIn {
                clinic,
                last_pos: position_bits(origin),
                progress_at: now,
                arrived_at: None,
            });
            case.wake = Some(deadline(now, ROUTE_POLL));
        } else {
            case.wake = Some(deadline(now, 1));
        }
    } else {
        recover(person, case, cases, now, false);
        return false;
    }
    cases.write_case(person, case);
    false
}

fn position_bits(pos: geom::Vec3) -> [u32; 3] {
    [pos.x.to_bits(), pos.y.to_bits(), pos.z.to_bits()]
}

pub(crate) fn update(sim: &mut Simulation) {
    let mut cases = sim.write::<Conditions>();
    let now = elapsed_tick(sim);
    // One full pass of the sparse active set per game minute, even when all
    // callbacks wake together. Clinic scans spend one visit per callback and
    // resume at each patient's own cursor on the next pass.
    let budget = cases.cases.len().div_ceil(TICKS_PER_MINUTE as usize);
    let mut admitted = Vec::new();
    for _ in 0..budget {
        let Some(&(wake, person)) = cases.due.first().filter(|(wake, _)| *wake <= now) else {
            break;
        };
        let case = cases.cases[&person];
        match case.status {
            CaseStatus::Waiting => {
                if step_waiting(sim, &mut cases, person, case, now) {
                    admitted.push(person);
                }
            }
            CaseStatus::InCare { .. } => {
                cases.release_bed(sim, person, case.status);
                recover(person, case, &mut cases, now, true);
            }
            CaseStatus::Recovering { .. } => cases.remove(sim, person, false),
            CaseStatus::Assigned { .. } | CaseStatus::Boarded { .. } => {
                unreachable!("vehicle cases never enter the care wake queue")
            }
        }
        debug_assert!(wake.0 == u64::MAX || !cases.due.contains(&(wake, person)));
    }
    drop(cases);
    for person in admitted {
        crate::souls::lifecycle::hold_health_patient(sim, person);
    }
}

pub(crate) fn human_dropped(sim: &Simulation, person: HumanID) {
    sim.write::<Conditions>().remove(sim, person, true);
}

pub(crate) fn clinic_closed(sim: &mut Simulation, building: &Building) {
    if care_spec(building).is_none() {
        return;
    }
    loop {
        let patient = sim
            .read::<Conditions>()
            .beds
            .get(&building.id)
            .and_then(|beds| beds.owners.first_key_value())
            .map(|(_, &person)| person);
        let Some(person) = patient else { break };
        let mut cases = sim.write::<Conditions>();
        let case = cases.cases[&person];
        cases.release_bed(sim, person, case.status);
        cases.requeue_waiting(person, case, elapsed_tick(sim));
        drop(cases);
        // Ambulance diversions belong to the fleet's closure handler. A
        // boarded case without a fleet must still leave its old vehicle safely.
        if matches!(
            case.status,
            CaseStatus::InCare { .. } | CaseStatus::Boarded { .. }
        ) {
            crate::souls::lifecycle::discharge_health_patient(
                sim,
                person,
                building.id,
                building.door_pos,
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use common::saveload::{Bincode, Encoder};
    use geom::{vec2, vec3, Vec2, OBB};
    use prototypes::{BuildingGen, GameTime, GoodsCompanyID};

    use crate::map::{ProjectFilter, ProjectKind, ZoneKind};
    use crate::souls::desire::{Work, WorkKind};
    use crate::souls::goods_company::{company_soul, company_system};
    use crate::souls::human::{spawn_human, update_decision_system, HumanDecisionKind};
    use crate::souls::lifecycle::{despawn_human, remove_site};
    use crate::tests::TestCtx;
    use crate::utils::scheduler::drain_commands;
    use crate::{CompanyID, SnapshotRevision};

    use super::*;

    fn city() -> (TestCtx, BuildingID, HumanID) {
        let mut city = TestCtx::new_fast();
        city.build_roads(&[vec3(85., 115., 0.), vec3(390., 115., 0.)]);
        let home = city.build_house_near(vec2(130., 90.));
        let person = spawn_human(&mut city.g, home).unwrap();
        (city, home, person)
    }

    fn company(sim: &mut Simulation, x: f32, name: &str) -> (BuildingID, CompanyID) {
        let proto = GoodsCompanyID::new(name);
        let ProjectKind::Road(road) = sim
            .map()
            .project(vec3(x, 115., 0.), 2.0, ProjectFilter::ROAD)
            .kind
        else {
            panic!("missing fixture road");
        };
        let building = sim
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(x, 145.), Vec2::X, 20., 20.),
                BuildingKind::GoodsCompany(proto),
                BuildingGen::NoWalkway {
                    door_pos: vec2(x, 136.),
                },
                None,
                Some(road),
            )
            .unwrap();
        let Some(SoulID::GoodsCompany(company)) = company_soul(sim, building, proto) else {
            panic!("missing fixture company");
        };
        (building, company)
    }

    fn set_elapsed(sim: &Simulation, elapsed: Tick) {
        let calendar = sim.get_tick() + elapsed.0 - elapsed_tick(sim).0;
        *sim.write::<GameTime>() = GameTime::new(Tick(calendar));
    }

    fn reopen(sim: &Simulation) -> Simulation {
        let disk = sim.encode_slot(SnapshotRevision::new(1)).unwrap();
        let resumed = Simulation::load_compressed_snapshot(
            &disk.into_snapshot_bytes(),
            crate::MAX_SNAPSHOT_BYTES,
        )
        .unwrap();
        assert_eq!(sim.hashes(), resumed.hashes());
        let plain = Simulation::decode_snapshot(&Bincode::encode(sim).unwrap()).unwrap();
        assert_eq!(resumed.hashes(), plain.hashes());
        resumed
    }

    fn assert_bed(sim: &Simulation, patient: HumanID, bed: BedRef, status: CaseStatus) {
        let conditions = sim.read::<Conditions>();
        assert_eq!(conditions.case(patient).unwrap().status, status);
        assert_eq!(conditions.bed_owner(bed), Some(patient));
        let (key, owner) = bed.claim();
        assert_eq!(
            sim.read::<ClaimRegistry>().read().unwrap().owner(key),
            Some(&owner)
        );
        assert!(conditions.ledger().is_balanced(conditions.cases.len()));
    }

    #[test]
    fn p9b_2a_bed_round_trips_at_assignment_boarding_and_treatment() {
        let (mut city, home, patient) = city();
        let (clinic, _) = company(&mut city.g, 195., "clinic");
        let bed = BedRef { clinic, slot: 1 };
        let trip = TripId {
            site: clinic,
            serial: 1,
        };
        let other = spawn_human(&mut city.g, home).unwrap();
        for person in [patient, other] {
            assert!(Conditions::register_case(
                &city.g,
                person,
                Severity::Severe,
                CaseOrigin::Illness { site: home }
            ));
        }
        let mut sim = reopen(&city.g);
        // Force a late conflict in the claim set and verify the patient stays waiting.
        let competing = BedRef { clinic, slot: 2 };
        let registry = sim.read::<ClaimRegistry>();
        let ticket = registry
            .write()
            .unwrap()
            .try_claim_all(&[competing.claim()], &[])
            .unwrap();
        assert!(
            Conditions::try_assign(&sim, patient, trip, bed, &[competing.claim()], &[], None)
                .is_err()
        );
        assert_eq!(
            sim.read::<Conditions>().case(patient).unwrap().status,
            CaseStatus::Waiting
        );
        assert!(registry.read().unwrap().owner(bed.claim().0).is_none());
        registry.write().unwrap().release_all(ticket);
        drop(registry);

        Conditions::try_assign(&sim, patient, trip, bed, &[], &[], None).unwrap();
        assert!(Conditions::try_assign(
            &sim,
            other,
            TripId {
                site: clinic,
                serial: 2
            },
            bed,
            &[],
            &[],
            None,
        )
        .is_err());
        sim = reopen(&sim);
        assert_bed(&sim, patient, bed, CaseStatus::Assigned { trip, bed });

        let door = sim.map().get(clinic).unwrap().door_pos;
        let vehicle = crate::transportation::spawn_truck_at_depot(&mut sim, door);
        sim.write::<BuildingInfos>()
            .get_out(home, SoulID::Human(patient));
        sim.world.humans.edit_guarded(patient, |person| {
            person.location = Location::Vehicle(vehicle)
        });
        assert!(Conditions::record_boarding(&sim, patient, trip));
        sim = reopen(&sim);
        assert_bed(&sim, patient, bed, CaseStatus::Boarded { trip, bed });

        sim.write::<BuildingInfos>()
            .get_in(clinic, SoulID::Human(patient));
        sim.world.humans.edit_guarded(patient, |person| {
            person.location = Location::Building(clinic)
        });
        assert!(Conditions::record_handover(&sim, patient, trip));
        sim = reopen(&sim);
        let until = deadline(elapsed_tick(&sim), 30 * TICKS_PER_MINUTE);
        assert_bed(
            &sim,
            patient,
            bed,
            CaseStatus::InCare { clinic, bed, until },
        );
        assert_eq!(sim.read::<Conditions>().bed_wait_p95_minutes(), Some(0));

        assert!(remove_site(&mut sim, clinic));
        drain_commands(&mut sim);
        assert_eq!(sim.world.humans[patient].location, Location::Outside);
        assert_eq!(
            sim.read::<Conditions>().case(patient).unwrap().status,
            CaseStatus::Waiting
        );
        assert!(sim
            .read::<ClaimRegistry>()
            .read()
            .unwrap()
            .owner(bed.claim().0)
            .is_none());
        let mut sim = reopen(&sim);
        despawn_human(&mut sim, patient);
        drain_commands(&mut sim);
        let sim = reopen(&sim);
        assert!(sim.read::<Conditions>().case(patient).is_none());
        assert_eq!(sim.read::<Conditions>().ledger().lost, 1);
    }

    #[test]
    fn p9b_2a_walk_in_arrives_uses_one_bed_and_recovers() {
        let (mut city, home, patient) = city();
        let (clinic, _) = company(&mut city.g, 195., "clinic");
        assert!(Conditions::register_case(
            &city.g,
            patient,
            Severity::Mild,
            CaseOrigin::Illness { site: home }
        ));
        for _ in 0..15_000 {
            if city.g.read::<Conditions>().occupied_beds(clinic) == 1 {
                break;
            }
            city.tick_fast();
        }
        let CaseStatus::InCare { until, .. } =
            city.g.read::<Conditions>().case(patient).unwrap().status
        else {
            panic!(
                "patient did not reach the clinic: {:?}",
                city.g.read::<Conditions>().case(patient)
            );
        };
        let mut sim = reopen(&city.g);
        set_elapsed(&sim, until);
        update(&mut sim);
        assert_eq!(sim.read::<Conditions>().occupied_beds(clinic), 0);
        let CaseStatus::Recovering { until } =
            sim.read::<Conditions>().case(patient).unwrap().status
        else {
            panic!("treatment finished")
        };
        assert!(sim.read::<Conditions>().ledger().is_balanced(1));
        set_elapsed(&sim, until);
        update(&mut sim);
        assert!(sim.read::<Conditions>().case(patient).is_none());
        assert_eq!(sim.read::<Conditions>().ledger().treated, 1);
        reopen(&sim);
    }

    #[test]
    fn p9b_2a_no_clinic_recovers_home_and_skips_shift() {
        let (mut city, home, patient) = city();
        let (workplace, _) = company(&mut city.g, 245., "office-l1");
        city.g.world.humans.edit_guarded(patient, |human| {
            human.work = Some(Work::new(workplace, WorkKind::Worker, 0.));
        });
        let mut healthy = reopen(&city.g);
        let (world, res) = healthy.world_res();
        update_decision_system(world, res);
        assert!(matches!(
            healthy.world.humans[patient].decision.kind,
            HumanDecisionKind::GoWork { .. }
        ));
        assert!(Conditions::register_case(
            &city.g,
            patient,
            Severity::Moderate,
            CaseOrigin::Illness { site: home }
        ));
        city.tick_fast();
        let (world, res) = city.g.world_res();
        world
            .humans
            .edit_guarded(patient, |human| human.decision.wait = 0);
        update_decision_system(world, res);
        let human = &city.g.world.humans[patient];
        assert!(!matches!(
            human.decision.kind,
            HumanDecisionKind::GoWork { .. }
        ));
        assert_eq!(human.work.as_ref().unwrap().last_score, 0.0);
        let CaseStatus::Recovering { until } =
            city.g.read::<Conditions>().case(patient).unwrap().status
        else {
            panic!("no reachable clinic")
        };
        assert_eq!(human.location, Location::Building(home));
        set_elapsed(&city.g, until);
        update(&mut city.g);
        assert_eq!(city.g.read::<Conditions>().ledger().recovered_home, 1);
    }

    #[test]
    fn p9b_2a_attendance_changes_capacity_and_production_with_equal_taxes() {
        use crate::economy::{budget_update, Budget, BudgetCategory};
        use crate::map_dynamic::service_reach_sources;

        let (mut city, home, patient) = city();
        let other_home = city.build_house_near(vec2(320., 93.));
        let coworker = spawn_human(&mut city.g, other_home).unwrap();
        let (_, clinic) = company(&mut city.g, 195., "clinic");
        let (office_site, office) = company(&mut city.g, 245., "office-l1");
        for company in [clinic, office] {
            city.g.world.companies[company].workers.0 = vec![patient, coworker];
        }
        for person in [patient, coworker] {
            city.g.world.humans.edit_guarded(person, |human| {
                human.work = Some(Work::new(office_site, WorkKind::Worker, 0.));
            });
        }
        // Both roster fixtures share the same two hires to isolate the attendance input.
        let capacity = |sim: &Simulation| {
            service_reach_sources(sim, ServiceKind::Health)[0].effective_capacity
        };
        let healthy_capacity = capacity(&city.g);
        assert!(healthy_capacity > 0.);
        let (world, resources) = city.g.world_res();
        company_system(world, resources);
        let healthy_progress = city.g.world.companies[office].comp.progress;
        assert!(healthy_progress > 0.);
        city.g.world.companies[office].comp.progress = 0.;
        let mut healthy = Simulation::decode_snapshot(&Bincode::encode(&city.g).unwrap()).unwrap();
        assert!(Conditions::register_case(
            &city.g,
            patient,
            Severity::Moderate,
            CaseOrigin::Illness { site: home }
        ));
        assert_eq!(capacity(&city.g), healthy_capacity / 2.);
        let (world, resources) = city.g.world_res();
        company_system(world, resources);
        assert_eq!(
            city.g.world.companies[office].comp.progress,
            healthy_progress / 2.
        );

        for sim in [&mut healthy, &mut city.g] {
            for hour in 1..=24 {
                set_elapsed(sim, Tick(hour * TICKS_PER_HOUR));
                let (world, resources) = sim.world_res();
                budget_update(world, resources);
            }
        }
        for kind in [ZoneKind::Residential, ZoneKind::Office] {
            let category = BudgetCategory::Tax(kind);
            let taxes = healthy.read::<Budget>().total(category);
            assert!(taxes > 0);
            assert_eq!(taxes, city.g.read::<Budget>().total(category));
        }
    }

    #[test]
    fn p9b_2a_fire_collapse_queues_the_people_present_and_keeps_the_origin() {
        use crate::souls::demolition::{ruin_site, SiteRemnantCause};

        let (mut city, home, patient) = city();
        let collapse = city.build_house_near(vec2(285., 90.));
        let absent = spawn_human(&mut city.g, collapse).unwrap();
        city.g
            .write::<BuildingInfos>()
            .get_out(home, SoulID::Human(patient));
        city.g
            .write::<BuildingInfos>()
            .get_out(collapse, SoulID::Human(absent));
        city.g
            .write::<BuildingInfos>()
            .get_in(collapse, SoulID::Human(patient));
        city.g
            .write::<BuildingInfos>()
            .get_in(home, SoulID::Human(absent));
        city.g.world.humans.edit_guarded(patient, |human| {
            human.location = Location::Building(collapse)
        });
        city.g
            .world
            .humans
            .edit_guarded(absent, |human| human.location = Location::Building(home));
        let threshold = demand::rate_threshold(INJURY_CHANCE, RATE_DENOMINATOR);
        let seed = (0..)
            .find(|&seed| {
                [patient, absent].into_iter().all(|person| {
                    u128::from(demand::keyed_roll(
                        seed,
                        0,
                        collapse,
                        demand::HEALTH_ONSET,
                        person.data().as_ffi(),
                    )) < threshold
                })
            })
            .unwrap();
        ruin_site(&mut city.g, collapse, SiteRemnantCause::Fire).unwrap();
        let resumed = reopen(&city.g);
        for sim in [&city.g, &resumed] {
            accrue_with_seed(sim, &mut WasteBook::default(), seed, |_, _| {});
            let conditions = sim.read::<Conditions>();
            assert_eq!(
                conditions.case(patient).unwrap().origin,
                CaseOrigin::Injury { site: collapse }
            );
            assert!(conditions.case(absent).is_none());
        }
        assert_eq!(city.g.hashes(), resumed.hashes());
    }

    #[test]
    fn p9b_2a_hourly_onset_keeps_the_same_resident_and_severity_after_reload() {
        let (city, home, patient) = city();
        let bucket = u64::from(crate::souls::events::cohort_key(home).0);
        let minute = if bucket == 0 { 60 } else { bucket };
        let tick = Tick(minute * TICKS_PER_MINUTE);
        let threshold = demand::rate_threshold(
            PERSON_HOURLY_ONSET * tick.0,
            NonZeroU64::new(RATE_DENOMINATOR.get() * TICKS_PER_HOUR).unwrap(),
        );
        let draws = Binomial::new(1, threshold);
        let seed = (0..)
            .find(|&seed| draws.cases(seed, minute / 60, home) == 1)
            .unwrap();
        ServiceDemand::enable(&city.g);
        let resumed = reopen(&city.g);
        for sim in [&city.g, &resumed] {
            set_elapsed(sim, tick);
            accrue_with_seed(sim, &mut WasteBook::default(), seed, |_, _| {});
            let conditions = sim.read::<Conditions>();
            let case = conditions.case(patient).unwrap();
            assert_eq!(case.origin, CaseOrigin::Illness { site: home });
            assert_eq!(case.since, tick);
            assert_eq!(case.severity, severity(seed, minute / 60, home, patient));
            assert_eq!(conditions.cases.len(), 1);
        }
        assert_eq!(city.g.hashes(), resumed.hashes());
    }

    #[test]
    fn p9b_2a_full_clinic_escalates_and_the_next_patient_uses_the_released_bed() {
        let (mut city, home, patient) = city();
        let (clinic, _) = company(&mut city.g, 195., "clinic");
        let (_, _, spec) = clinic_at(&city.g, clinic).unwrap();
        let mut assigned = Vec::new();
        for slot in 0..spec.beds as u16 {
            let house = city.build_house_near(vec2(110. + f32::from(slot) * 28., 92.));
            let occupant = spawn_human(&mut city.g, house).unwrap();
            let trip = TripId {
                site: clinic,
                serial: 1 + u64::from(slot),
            };
            assert!(Conditions::register_case(
                &city.g,
                occupant,
                Severity::Severe,
                CaseOrigin::Illness { site: house }
            ));
            Conditions::try_assign(
                &city.g,
                occupant,
                trip,
                BedRef { clinic, slot },
                &[],
                &[],
                None,
            )
            .unwrap();
            assigned.push((occupant, trip));
        }
        city.g
            .write::<BuildingInfos>()
            .get_out(home, SoulID::Human(patient));
        city.g
            .write::<BuildingInfos>()
            .get_in(clinic, SoulID::Human(patient));
        city.g
            .world
            .humans
            .edit_guarded(patient, |human| human.location = Location::Building(clinic));
        assert!(Conditions::register_case(
            &city.g,
            patient,
            Severity::Mild,
            CaseOrigin::Illness { site: home }
        ));
        update(&mut city.g);
        set_elapsed(&city.g, Tick(ROUTE_POLL));
        update(&mut city.g);
        let mut sim = reopen(&city.g);
        set_elapsed(&sim, Tick(ROUTE_POLL + BED_WAIT));
        update(&mut sim);
        assert_eq!(
            sim.read::<Conditions>().case(patient).unwrap().severity,
            Severity::Moderate
        );
        assert_eq!(
            sim.read::<Conditions>().case(patient).unwrap().status,
            CaseStatus::Waiting
        );
        let (occupant, trip) = assigned[3];
        assert!(Conditions::requeue(&sim, occupant, trip));
        set_elapsed(&sim, Tick(ROUTE_POLL + BED_WAIT + 1));
        update(&mut sim);
        // Both cases wake at the same tick. The second update lets the other
        // patient reach the front of the due queue under the same budget.
        set_elapsed(&sim, Tick(ROUTE_POLL + BED_WAIT + 2));
        update(&mut sim);
        set_elapsed(&sim, Tick(2 * ROUTE_POLL + BED_WAIT + 2));
        update(&mut sim);
        let bed = BedRef { clinic, slot: 3 };
        assert_eq!(sim.read::<Conditions>().bed_owner(bed), Some(patient));
        reopen(&sim);
    }

    #[test]
    fn p9b_2a_invalid_health_case_data_is_refused() {
        let (mut city, home, patient) = city();
        let other = spawn_human(&mut city.g, home).unwrap();
        let (clinic, _) = company(&mut city.g, 195., "clinic");
        let bed = BedRef { clinic, slot: 0 };
        let trip = TripId {
            site: clinic,
            serial: 1,
        };
        assert!(Conditions::register_case(
            &city.g,
            patient,
            Severity::Severe,
            CaseOrigin::Illness { site: home }
        ));
        assert!(Conditions::register_case(
            &city.g,
            other,
            Severity::Severe,
            CaseOrigin::Illness { site: home }
        ));
        Conditions::try_assign(&city.g, patient, trip, bed, &[], &[], None).unwrap();
        let mut cases = city.g.write::<Conditions>();
        let mut duplicate = cases.cases[&other];
        duplicate.status = CaseStatus::Assigned {
            trip: TripId {
                site: clinic,
                serial: 2,
            },
            bed,
        };
        duplicate.wake = None;
        cases.write_case(other, duplicate);
        drop(cases);
        let save = Bincode::encode(&city.g).unwrap();
        assert!(Simulation::decode_snapshot(&save)
            .err()
            .unwrap()
            .to_string()
            .contains("duplicate health bed"));
    }
}
