//! Case-owned beds, walk-in care and sickness demand. Vehicle trips consume the
//! same case/bed authority as walk-ins.
use std::collections::{BTreeMap, BTreeSet};
use std::num::NonZeroU64;
use std::ops::Bound::{Excluded, Unbounded};

use common::saveload::DecodeLimits;
use itertools::{EitherOrBoth, Itertools};
use prototypes::{
    try_prototype, CareServiceSpec, ServiceID, ServiceKind, Tick, TICKS_PER_HOUR, TICKS_PER_MINUTE,
};
use serde::{Deserialize, Deserializer, Serialize};
use slotmapd::Key;

use super::claims::{
    ClaimConflict, ClaimKey, ClaimOwner, ClaimRegistry, ClaimSet, ClaimTicket, GeoClaim, TripId,
};
use super::demand::{self, DemandStep, OnsetHistory, PersonBudget, ServiceDemand, Visit};
use super::garbage::WasteBook;
use crate::map::{Building, BuildingID, BuildingKind};
use crate::map_dynamic::{BuildingInfos, EnvGrid};
use crate::souls::events::elapsed_tick;
use crate::transportation::Location;
use crate::{HumanID, Simulation, SimulationOptions, SoulID, VehicleID};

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
    pub(super) progress: HealthProgress,
    #[serde(skip)]
    beds: BTreeMap<BuildingID, ClinicBeds>,
    #[serde(skip)]
    due: BTreeSet<(Tick, HumanID)>,
    #[serde(skip)]
    pub(super) closing: BTreeMap<BuildingID, ServiceID>,
}

#[derive(Default, Serialize, Deserialize)]
pub(super) struct HealthProgress {
    onset: Option<OnsetProgress>,
    stalled_clinics: BTreeMap<HumanID, BTreeSet<BuildingID>>,
}

impl HealthProgress {
    pub(super) fn is_empty(&self) -> bool {
        self.onset.is_none() && self.stalled_clinics.is_empty()
    }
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
        if case.status != CaseStatus::Waiting {
            self.progress.stalled_clinics.remove(&person);
        }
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
        since: Tick,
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
                since,
                origin,
                status: CaseStatus::Waiting,
                wake: Some(since),
                stage_since: since,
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
        let now = elapsed_tick(sim);
        sim.write::<Self>().start(person, severity, origin, now)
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
        case.stage_since = now;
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
                self.closing.remove(&bed.clinic);
            }
            sim.read::<ClaimRegistry>()
                .write()
                .unwrap()
                .release_all(ClaimTicket::keys(vec![bed.claim()]));
        }
    }

    fn requeue_waiting(&mut self, person: HumanID, mut case: Case, now: Tick) {
        self.progress.stalled_clinics.remove(&person);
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
        self.progress.stalled_clinics.remove(&person);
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

    pub(super) fn restore_progress(
        &mut self,
        progress: HealthProgress,
    ) -> Result<(), &'static str> {
        if progress.onset.as_ref().is_some_and(|onset| {
            self.onset_cursor
                .is_none_or(|cursor| !onset.valid(cursor.after))
        }) || progress.stalled_clinics.iter().any(|(person, clinics)| {
            clinics.is_empty()
                || clinics.iter().any(|site| site.is_null())
                || self.cases.get(person).is_none_or(|case| {
                    case.status != CaseStatus::Waiting
                        || case
                            .clinic_after
                            .is_none_or(|after| clinics.last() > Some(&after))
                        || case
                            .walk_in
                            .is_some_and(|walk| clinics.contains(&walk.clinic))
                })
        }) {
            return Err("invalid health search progress");
        }
        self.progress = progress;
        Ok(())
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
        let sweeps = sim.read::<crate::souls::lifecycle::ClosureSweeps>();
        for (&site, &proto) in &self.closing {
            if !sweeps.pending_site(site)
                || sim.map().is_open_site(site)
                || try_prototype(proto).and_then(|spec| spec.care).is_none()
            {
                return Err("invalid closed clinic");
            }
        }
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
                || case
                    .wake
                    .is_some_and(|wake| wake < case.since || wake.0 == u64::MAX)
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
            let bed = case.status.bed();
            let closed_proto = bed.and_then(|bed| self.closing.get(&bed.clinic).copied());
            if bed.is_some_and(|bed| {
                closed_proto.is_some() && !sweeps.owes_human_site_visit(bed.clinic, person)
            }) {
                return Err("closed clinic bed owner is past the human sweep cursor");
            }
            let care = bed.and_then(|bed| match closed_proto {
                Some(proto) => try_prototype(proto).and_then(|spec| spec.care),
                None => clinic_at(sim, bed.clinic).map(|(_, _, spec)| spec),
            });
            let valid = match case.status {
                CaseStatus::Waiting => {
                    let delay = if case.walk_in.is_some() {
                        BED_RETRY
                    } else if case.severity == Severity::Severe {
                        BED_WAIT
                    } else {
                        1
                    };
                    case.wake.is_some_and(|wake| {
                        wake >= case.stage_since && wake <= deadline(now, delay)
                    })
                }
                CaseStatus::Recovering { until } => {
                    let duration = if case.treated {
                        AFTER_CARE
                    } else {
                        HOME_RECOVERY[case.severity as usize]
                    };
                    case.wake == Some(until)
                        && until >= case.stage_since
                        && until <= deadline(now, duration)
                }
                CaseStatus::InCare { clinic, bed, until } => {
                    clinic == bed.clinic
                        && human.location == Location::Building(clinic)
                        && (case.wake == Some(until)
                            || (closed_proto.is_some() && case.wake.is_none() && until <= now))
                        && until >= case.stage_since
                        && care.is_some_and(|spec| {
                            until <= deadline(now, u64::from(spec.treat_minutes) * TICKS_PER_MINUTE)
                        })
                        && (closed_proto.is_some()
                            || infos
                                .get(clinic)
                                .is_some_and(|info| info.inside.contains(&SoulID::Human(person))))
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
            if let Some(bed) = bed {
                if care.is_none_or(|spec| u32::from(bed.slot) >= spec.beds)
                    || self.bed_owner(bed).is_some()
                {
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
        if self
            .closing
            .keys()
            .any(|site| !self.beds.contains_key(site))
        {
            return Err("closed clinic has no pending bed claims");
        }
        Ok(())
    }
}

fn decode_cases<'de, D: Deserializer<'de>>(d: D) -> Result<BTreeMap<HumanID, Case>, D::Error> {
    demand::decode_unique_map(d, DecodeLimits::current().humans)
}

pub(super) fn clinic_spec(building: &Building) -> Option<(ServiceID, f32, CareServiceSpec)> {
    let BuildingKind::GoodsCompany(proto) = building.kind else {
        return None;
    };
    let id = ServiceID::from(proto);
    let proto = try_prototype(id)?;
    Some((id, proto.radius_m, proto.care?))
}

fn clinic_at(sim: &Simulation, clinic: BuildingID) -> Option<(geom::Vec3, f32, CareServiceSpec)> {
    let map = sim.map();
    let building = map.get(clinic)?;
    if !map.is_open_site(clinic) {
        return None;
    }
    let (_, radius, spec) = clinic_spec(building)?;
    Some((building.door_pos, radius, spec))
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
            at,
            person,
            roll,
            history,
        } => {
            let since = at.unwrap_or(now);
            if cases.is_sick(person) || history.sick_at(since, person) {
                return false;
            }
            if u128::from(roll) < demand::rate_threshold(INJURY_CHANCE, RATE_DENOMINATOR) {
                cases.start(
                    person,
                    severity(seed, hour, site, person),
                    CaseOrigin::Injury { site },
                    since,
                );
            }
            true
        }
        DemandStep::Visit(visit, budget, history) => {
            if !hourly_onset(sim, &mut cases, waste, seed, visit, budget, history) {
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

#[derive(Clone, Copy, Serialize, Deserialize)]
struct OnsetCursor {
    site: BuildingID,
    minute: u64,
    after: SoulID,
    // Kept in the original cursor layout so partially consumed older saves load.
    group: u64,
}

#[derive(Default, Serialize, Deserialize)]
struct OnsetProgress {
    eligible: Vec<HumanID>,
    picks: Option<OnsetPicks>,
}

#[derive(Serialize, Deserialize)]
struct OnsetPicks {
    next: u32,
    remaining: u32,
}

impl OnsetProgress {
    fn valid(&self, after: SoulID) -> bool {
        let Ok(eligible) = u32::try_from(self.eligible.len()) else {
            return false;
        };
        self.eligible.windows(2).all(|pair| pair[0] < pair[1])
            && self.eligible.iter().all(|person| !person.is_null())
            && self
                .eligible
                .last()
                .is_none_or(|&person| SoulID::Human(person) <= after)
            && self.picks.as_ref().is_none_or(|picks| {
                (1..=eligible).contains(&picks.remaining)
                    && picks.next.checked_add(eligible).is_some()
            })
    }
}

fn hourly_onset(
    sim: &Simulation,
    cases: &mut Conditions,
    waste: &WasteBook,
    seed: u64,
    visit: &Visit,
    budget: &mut PersonBudget,
    history: &OnsetHistory,
) -> bool {
    let cursor = cases
        .onset_cursor
        .take()
        .filter(|cursor| cursor.site == visit.site && cursor.minute == visit.minute);
    let mut progress = cases
        .progress
        .onset
        .take()
        .filter(|_| cursor.is_some())
        .unwrap_or_default();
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
    let due = Tick(visit.minute * TICKS_PER_MINUTE);
    let elapsed = due
        .0
        .saturating_sub(visit.accrued_from.0)
        .min(TICKS_PER_HOUR);
    if elapsed == 0 {
        return true;
    }
    let hour = visit.minute / 60;
    let mut last = cursor.map(|cursor| cursor.after);
    if progress.picks.is_none() {
        let inputs = history.site(visit);
        let lower = last.map_or(Unbounded, Excluded);
        let live = info.residents.range((lower, Unbounded));
        let changes = inputs
            .into_iter()
            .flat_map(|inputs| inputs.residents.range((lower, Unbounded)));
        let mut residents = live
            .merge_join_by(changes, |live, (changed, _)| live.cmp(changed))
            .peekable();
        while residents.peek().is_some() && budget.take() {
            let (&soul, present) = match residents.next().unwrap() {
                EitherOrBoth::Left(soul) => (soul, true),
                EitherOrBoth::Both(_, (soul, present)) | EitherOrBoth::Right((soul, present)) => {
                    (soul, *present)
                }
            };
            last = Some(soul);
            let SoulID::Human(person) = soul else {
                continue;
            };
            // The before-images restore eligibility at the visit's due tick.
            // A departed resident retains their rank until the pick is spent.
            if present
                && !cases.case(person).is_some_and(|case| case.since <= due)
                && !history.sick_at(due, person)
            {
                progress.eligible.push(person);
            }
        }
        if residents.peek().is_some() {
            cases.pause_onset(visit, last, progress);
            return false;
        }
        if progress.eligible.is_empty() {
            return true;
        }
        let pollution = history.pollution(due, site.obb.center(), &sim.read::<EnvGrid>());
        let pollution_bp = (pollution.clamp(0.0, 100.0) * 100.0) as u64 + 10_000;
        let overflow = inputs
            .and_then(|inputs| inputs.overflow)
            .unwrap_or_else(|| waste.overflow(site.id));
        let overflow_multiplier = if overflow { 3 } else { 2 };
        let person_threshold = demand::rate_threshold(
            PERSON_HOURLY_ONSET * elapsed * pollution_bp * overflow_multiplier,
            NonZeroU64::new(RATE_DENOMINATOR.get() * TICKS_PER_HOUR * 10_000 * 2).unwrap(),
        );
        let threshold = demand::per_agent_threshold(person_threshold, sim.population_scale());
        let count = demand::Binomial::new(progress.eligible.len() as u32, threshold)
            .cases(seed, hour, site.id);
        progress.picks = Some(OnsetPicks {
            next: 0,
            remaining: count,
        });
    }
    let picks = progress.picks.as_mut().unwrap();
    while picks.remaining != 0 && budget.take() {
        let rank = demand::selected_resident(
            seed,
            hour,
            site.id,
            picks.next,
            progress.eligible.len() as u32,
        )
        .expect("a pending pick has an eligible resident");
        let person = progress.eligible.remove(rank);
        picks.next += 1;
        picks.remaining -= 1;
        if sim.world.humans.contains_key(person) {
            cases.start(
                person,
                severity(seed, hour, site.id, person),
                CaseOrigin::Illness { site: site.id },
                due,
            );
        }
    }
    if picks.remaining != 0 {
        cases.pause_onset(visit, last, progress);
        false
    } else {
        true
    }
}

impl Conditions {
    fn pause_onset(&mut self, visit: &Visit, last: Option<SoulID>, progress: OnsetProgress) {
        if let Some(after) = last {
            self.onset_cursor = Some(OnsetCursor {
                site: visit.site,
                minute: visit.minute,
                after,
                group: 1,
            });
            self.progress.onset = Some(progress);
        }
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
    case.stage_since = now;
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
    let origin = route_position(sim, person);
    if let Some(mut walk) = case.walk_in {
        if let Some((_, _, spec)) = clinic_at(sim, walk.clinic) {
            let bed = cases.available_bed(walk.clinic, spec);
            // Check one new candidate per callback. Once the forward scan
            // ends, revisit earlier vacancies before waiting at the fallback.
            if bed.is_none() {
                let next = sim
                    .read::<ServiceDemand>()
                    .next_clinic(origin.xy(), case.clinic_after);
                let vacant = if let Some(clinic) = next {
                    case.clinic_after = Some(clinic);
                    in_catchment(sim, clinic, origin)
                        .is_some_and(|spec| cases.available_bed(clinic, spec).is_some())
                        .then_some(clinic)
                } else {
                    retry_vacant_clinic(
                        sim,
                        cases,
                        person,
                        origin,
                        case.clinic_after,
                        Some(walk.clinic),
                    )
                };
                if next.is_some() || vacant.is_some() {
                    case.walk_in =
                        Some(vacant.map_or(walk, |clinic| start_walk(clinic, origin, now)));
                    case.wake = Some(deadline(now, 1));
                    cases.write_case(person, case);
                    return false;
                }
            }
            if human.location == Location::Building(walk.clinic) && !human.router.has_route_step() {
                if let Some(bed) = bed {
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
                    case.stage_since = now;
                    walk.arrived_at = Some(now);
                    walk.progress_at = now;
                    if next == Severity::Severe {
                        case.walk_in = None;
                        case.wake = Some(deadline(now, BED_WAIT));
                    } else {
                        case.walk_in = Some(walk);
                        case.wake = Some(deadline(now, 1));
                    }
                    cases.write_case(person, case);
                    return false;
                }
            } else {
                let position = position_bits(origin);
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
                cases
                    .progress
                    .stalled_clinics
                    .entry(person)
                    .or_default()
                    .insert(walk.clinic);
            }
        }
        case.walk_in = None;
    }
    // Severe patients give ambulance assignment the first window. If no trip
    // owns the case by the deadline, the same ordinary walk-in path takes over.
    if case.severity == Severity::Severe && now.0.saturating_sub(case.stage_since.0) < BED_WAIT {
        case.wake = Some(deadline(case.stage_since, BED_WAIT));
    } else {
        let next = sim
            .read::<ServiceDemand>()
            .next_clinic(origin.xy(), case.clinic_after);
        let Some(clinic) = next
            .or_else(|| retry_vacant_clinic(sim, cases, person, origin, case.clinic_after, None))
        else {
            recover(person, case, cases, now, false);
            return false;
        };
        // A retry behind the cursor never restarts the forward scan.
        case.clinic_after = next.or(case.clinic_after);
        if let Some(spec) = in_catchment(sim, clinic, origin) {
            case.walk_in = Some(start_walk(clinic, origin, now));
            let delay = if cases.available_bed(clinic, spec).is_some() {
                ROUTE_POLL
            } else {
                1
            };
            case.wake = Some(deadline(now, delay));
        } else {
            case.wake = Some(deadline(now, 1));
        }
    }
    cases.write_case(person, case);
    false
}

fn retry_vacant_clinic(
    sim: &Simulation,
    cases: &Conditions,
    person: HumanID,
    origin: geom::Vec3,
    through: Option<BuildingID>,
    exclude: Option<BuildingID>,
) -> Option<BuildingID> {
    // Revisit beds that freed behind the cursor, omitting every failed route.
    let stalled = cases.progress.stalled_clinics.get(&person);
    sim.read::<ServiceDemand>()
        .retry_clinic(origin.xy(), through?, |clinic| {
            Some(clinic) != exclude
                && !stalled.is_some_and(|stalled| stalled.contains(&clinic))
                && in_catchment(sim, clinic, origin)
                    .is_some_and(|spec| cases.available_bed(clinic, spec).is_some())
        })
}

fn in_catchment(
    sim: &Simulation,
    clinic: BuildingID,
    origin: geom::Vec3,
) -> Option<CareServiceSpec> {
    let (door, radius, spec) = clinic_at(sim, clinic)?;
    (origin.distance2(door) <= radius * radius).then_some(spec)
}

fn start_walk(clinic: BuildingID, origin: geom::Vec3, now: Tick) -> WalkIn {
    WalkIn {
        clinic,
        last_pos: position_bits(origin),
        progress_at: now,
        arrived_at: None,
    }
}

fn position_bits(pos: geom::Vec3) -> [u32; 3] {
    [pos.x.to_bits(), pos.y.to_bits(), pos.z.to_bits()]
}

pub(crate) fn scheduled_update(sim: &mut Simulation) {
    // Selective schedules can run health without the shared waste accrual phase.
    if !sim.read::<ServiceDemand>().walked_at(elapsed_tick(sim)) {
        accrue(sim, &mut sim.write::<WasteBook>(), |_, _| {});
    }
    update(sim);
}

fn update(sim: &mut Simulation) {
    let mut cases = sim.write::<Conditions>();
    let now = elapsed_tick(sim);
    // One full pass of the sparse active set per game minute, even when all
    // callbacks wake together. Forward clinic scans resume at each patient's
    // cursor, with one pass over earlier candidates when the search exhausts.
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
            CaseStatus::InCare { clinic, .. } => {
                if cases.closing.contains_key(&clinic) {
                    let mut case = case;
                    case.wake = None;
                    cases.write_case(person, case);
                } else {
                    cases.release_bed(sim, person, case.status);
                    recover(person, case, &mut cases, now, true);
                }
            }
            CaseStatus::Recovering { .. } => {
                sim.read::<ServiceDemand>()
                    .case_ended(person, case.since, now);
                cases.remove(sim, person, false);
            }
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
    let mut cases = sim.write::<Conditions>();
    if let Some(case) = cases.case(person) {
        sim.read::<ServiceDemand>()
            .case_departed(person, case.since, elapsed_tick(sim));
    }
    cases.remove(sim, person, true);
}

pub(crate) fn stage_clinic_closure(sim: &Simulation, building: &Building) -> bool {
    let Some((proto, _, _)) = clinic_spec(building) else {
        return false;
    };
    let mut cases = sim.write::<Conditions>();
    if cases.beds.contains_key(&building.id) {
        cases.closing.insert(building.id, proto);
    }
    true
}

pub(crate) fn settle_closed_clinic_patient(
    sim: &mut Simulation,
    person: HumanID,
    sites: &BTreeMap<BuildingID, geom::Vec3>,
) -> bool {
    let mut cases = sim.write::<Conditions>();
    let Some(case) = cases.case(person).copied() else {
        return false;
    };
    let Some(bed) = case.status.bed() else {
        return false;
    };
    let Some(&door) = sites.get(&bed.clinic) else {
        return false;
    };
    // A fleet may have already diverted an assigned or boarded patient.
    cases.release_bed(sim, person, case.status);
    cases.requeue_waiting(person, case, elapsed_tick(sim));
    drop(cases);
    crate::souls::lifecycle::discharge_health_patient(
        sim,
        person,
        bed.clinic,
        door,
        matches!(case.status, CaseStatus::Boarded { .. }),
    );
    true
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
        // A separate claimant owns the last key, after valid vehicle and crew keys.
        let door = sim.map().get(clinic).unwrap().door_pos;
        let vehicle = crate::transportation::spawn_truck_at_depot(&mut sim, door);
        let owner = ClaimOwner {
            trip: Some(trip),
            ..bed.claim().1
        };
        let trip_keys = [
            (ClaimKey::Vehicle(vehicle), owner),
            (
                ClaimKey::Person(other),
                ClaimOwner {
                    role: Some(super::super::claims::PersonRole::Crew { seat: 0 }),
                    ..owner
                },
            ),
        ];
        let before = *sim.read::<Conditions>().case(patient).unwrap();
        let registry = sim.read::<ClaimRegistry>();
        let ticket = registry
            .write()
            .unwrap()
            .try_claim_all(&[bed.claim()], &[])
            .unwrap();
        assert_eq!(
            Conditions::try_assign(&sim, patient, trip, bed, &trip_keys, &[], None).err(),
            Some(ClaimConflict::Key(bed.claim().0))
        );
        assert_eq!(sim.read::<Conditions>().case(patient), Some(&before));
        for (key, _) in trip_keys {
            assert!(registry.read().unwrap().owner(key).is_none());
        }
        assert_eq!(
            registry.read().unwrap().owner(bed.claim().0),
            Some(&bed.claim().1)
        );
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
        let mut sim = reopen(&sim);
        assert_bed(
            &sim,
            patient,
            bed,
            CaseStatus::InCare { clinic, bed, until },
        );
        crate::souls::lifecycle::closure_update(&mut sim);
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
        let (mut city, home, first) = city();
        let patient = spawn_human(&mut city.g, home).unwrap();
        assert!(first < patient);
        let bucket = u64::from(crate::souls::events::cohort_key(home).0);
        let minute = if bucket == 0 { 60 } else { bucket };
        let tick = Tick(minute * TICKS_PER_MINUTE);
        let threshold = demand::rate_threshold(
            PERSON_HOURLY_ONSET * tick.0,
            NonZeroU64::new(RATE_DENOMINATOR.get() * TICKS_PER_HOUR).unwrap(),
        );
        let hour = minute / 60;
        let count = demand::Binomial::new(2, threshold);
        let seed = (0..)
            .find(|&seed| {
                count.cases(seed, hour, home) == 1
                    && demand::selected_resident(seed, hour, home, 0, 2) == Some(1)
            })
            .unwrap();
        ServiceDemand::enable(&city.g);
        let resumed = reopen(&city.g);
        let metered = reopen(&city.g);
        set_elapsed(&metered, tick);
        metered.read::<ServiceDemand>().limit_person_rolls(2);
        accrue_with_seed(&metered, &mut WasteBook::default(), seed, |_, _| {});
        assert!(metered.read::<Conditions>().is_empty());
        let metered = reopen(&metered);
        for sim in [&city.g, &resumed, &metered] {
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
        assert_eq!(city.g.hashes(), metered.hashes());
    }

    #[test]
    fn p9b_2a_hourly_onset_keeps_the_survivor_draw_across_departure_and_reload() {
        let (mut city, home, survivor) = city();
        let departed = spawn_human(&mut city.g, home).unwrap();
        assert!(survivor < departed);
        let bucket = u64::from(crate::souls::events::cohort_key(home).0);
        let minute = if bucket == 0 { 60 } else { bucket };
        let due = Tick(minute * TICKS_PER_MINUTE);
        let hour = minute / 60;
        let threshold = demand::rate_threshold(
            PERSON_HOURLY_ONSET * due.0,
            NonZeroU64::new(RATE_DENOMINATOR.get() * TICKS_PER_HOUR).unwrap(),
        );
        let one = demand::Binomial::new(1, threshold);
        let two = demand::Binomial::new(2, threshold);
        let seed = (0..)
            .find(|&seed| {
                one.cases(seed, hour, home) == 0
                    && two.cases(seed, hour, home) == 1
                    && demand::selected_resident(seed, hour, home, 0, 2) == Some(0)
            })
            .unwrap();
        ServiceDemand::enable(&city.g);
        let accrue = |sim: &Simulation| {
            accrue_with_seed(sim, &mut WasteBook::default(), seed, |_, _| {});
        };
        let leave = |sim: &mut Simulation| {
            set_elapsed(sim, Tick(due.0 + 1));
            ServiceDemand::advance_clock(sim);
            despawn_human(sim, departed);
            drain_commands(sim);
            assert!(!sim.world.humans.contains_key(departed));
        };

        for already_sick in [false, true] {
            if already_sick {
                assert!(Conditions::register_case(
                    &city.g,
                    departed,
                    Severity::Mild,
                    CaseOrigin::Illness { site: home },
                ));
            }
            let mut reference = reopen(&city.g);
            set_elapsed(&reference, due);
            accrue(&reference);
            leave(&mut reference);
            let expected = reference.read::<Conditions>().case(survivor).copied();
            assert_eq!(expected.is_some(), !already_sick);
            if let Some(case) = expected {
                assert_eq!(case.origin, CaseOrigin::Illness { site: home });
                assert_eq!(case.since, due);
                assert_eq!(case.severity, severity(seed, hour, home, survivor));
            }

            // Read only the survivor on the first run. On the second, read
            // both residents and, if there is a pick, leave it pending.
            for (budget, last) in [(1, survivor), (2, departed)] {
                let mut delayed = reopen(&city.g);
                set_elapsed(&delayed, due);
                delayed.read::<ServiceDemand>().limit_person_rolls(budget);
                accrue(&delayed);
                if !already_sick || budget == 1 {
                    assert_eq!(
                        delayed.read::<Conditions>().onset_cursor.unwrap().after,
                        SoulID::Human(last)
                    );
                }
                assert!(delayed.read::<Conditions>().case(survivor).is_none());
                leave(&mut delayed);
                let resumed = reopen(&delayed);
                delayed
                    .read::<ServiceDemand>()
                    .limit_person_rolls(demand::PERSON_ROLLS_PER_TICK);
                for sim in [&delayed, &resumed] {
                    accrue(sim);
                    let cases = sim.read::<Conditions>();
                    assert_eq!(cases.case(survivor).copied(), expected, "budget {budget}");
                    assert!(cases.case(departed).is_none());
                }
                assert_eq!(delayed.hashes(), resumed.hashes());
                assert_eq!(reference.hashes(), resumed.hashes());
            }
        }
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
    fn p9b_2a_sickness_interrupts_household_and_work_routes_after_reload() {
        use crate::economy::{Market, TripPurpose};
        use crate::map_dynamic::Destination;
        use crate::souls::household::HouseholdClaims;
        use prototypes::ItemID;

        for action in ["work", "basket", "park"] {
            let (mut city, home, patient) = city();
            let (site, company_id) = company(
                &mut city.g,
                195.,
                match action {
                    "work" => "office-l1",
                    "basket" => "commercial-l1",
                    _ => "park",
                },
            );
            let seller = SoulID::GoodsCompany(company_id);
            let retail = ItemID::new("retail-goods");
            let pos = city.g.map().get(site).unwrap().door_pos.xy();
            let (world, res) = city.g.world_res();
            world.humans.edit_guarded(patient, |human| {
                let purpose = match action {
                    "work" => {
                        human.work = Some(Work::new(site, WorkKind::Worker, 0.));
                        human.decision.kind = HumanDecisionKind::GoWork {
                            workplace: site,
                            employer: Some(company_id),
                        };
                        TripPurpose::Work
                    }
                    "basket" => {
                        let request = human.household.place_order(0);
                        let basket = {
                            let mut market = res.write::<Market>();
                            market.produce(seller, retail, 20);
                            market.sell_all(seller, pos, retail, 0);
                            market
                                .reserve_basket(patient, pos, 100., request, 0, |_| Some(site))
                                .unwrap()
                                .0
                        };
                        human.decision.kind = HumanDecisionKind::PickupBasket(basket.id);
                        assert!(human.household.reserve(basket, res));
                        human.router.walk_only_pickup = true;
                        TripPurpose::Shopping
                    }
                    _ => {
                        human.household.leisure_visit = Some(site);
                        res.write::<HouseholdClaims>().add_park_claim(
                            site,
                            patient,
                            &human.household,
                        );
                        human.decision.kind = HumanDecisionKind::VisitLeisure(site);
                        human.router.walk_only_pickup = true;
                        TripPurpose::Leisure
                    }
                };
                human.router.go_to_for(Destination::Building(site), purpose);
                human.decision.wait = 60;
            });
            let reserved_stock = city.g.read::<Market>().capital(seller, retail);
            assert!(Conditions::register_case(
                &city.g,
                patient,
                Severity::Mild,
                CaseOrigin::Illness { site: home }
            ));
            let mut resumed = reopen(&city.g);
            for sim in [&mut city.g, &mut resumed] {
                let (world, res) = sim.world_res();
                update_decision_system(world, res);
                let human = &world.humans[patient];
                assert!(
                    !human.router.references_building(site),
                    "{action} route survived"
                );
                assert!(human.household.reservation.is_none(), "basket survived");
                assert!(human.household.leisure_visit.is_none(), "visit survived");
                assert!(!res.read::<HouseholdClaims>().baskets.contains_key(&seller));
                assert!(!res.read::<HouseholdClaims>().parks.contains_key(&site));
                if action == "basket" {
                    assert!(res.read::<Market>().capital(seller, retail) > reserved_stock);
                }
                reopen(sim);
            }
            assert_eq!(city.g.hashes(), resumed.hashes());
        }
    }

    #[test]
    fn p9b_2a_unreachable_deadlines_are_refused_and_overdue_days_load() {
        let (mut city, home, patient) = city();
        let (clinic, _) = company(&mut city.g, 195., "clinic");
        let bed = BedRef { clinic, slot: 0 };
        assert!(Conditions::register_case(
            &city.g,
            patient,
            Severity::Mild,
            CaseOrigin::Illness { site: home }
        ));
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
        let until = Tick(u64::MAX);
        for status in [
            CaseStatus::Waiting,
            CaseStatus::InCare { clinic, bed, until },
            CaseStatus::Recovering { until },
        ] {
            let mut cases = city.g.write::<Conditions>();
            let mut case = cases.cases[&patient];
            case.status = status;
            case.wake = Some(until);
            cases.write_case(patient, case);
            drop(cases);
            assert!(
                Simulation::decode_snapshot(&Bincode::encode(&city.g).unwrap()).is_err(),
                "{status:?} loaded"
            );
        }
        let mut cases = city.g.write::<Conditions>();
        let mut case = cases.cases[&patient];
        case.status = CaseStatus::Waiting;
        case.wake = Some(Tick(0));
        cases.write_case(patient, case);
        drop(cases);
        set_elapsed(&city.g, Tick(TICKS_PER_HOUR));
        reopen(&city.g);
    }

    #[test]
    fn p9b_2a_scheduled_collapse_runs_without_garbage() {
        use crate::souls::demolition::{ruin_site, SiteRemnantCause};

        let (mut city, home, patient) = city();
        let collapse = city.build_house_near(vec2(285., 90.));
        let threshold = demand::rate_threshold(INJURY_CHANCE, RATE_DENOMINATOR);
        let seed = (0..)
            .find(|&seed| {
                u128::from(demand::keyed_roll(
                    seed,
                    0,
                    collapse,
                    demand::HEALTH_ONSET,
                    patient.data().as_ffi(),
                )) < threshold
            })
            .unwrap();
        city.g
            .write::<BuildingInfos>()
            .get_out(home, SoulID::Human(patient));
        city.g
            .write::<BuildingInfos>()
            .get_in(collapse, SoulID::Human(patient));
        city.g.world.humans.edit_guarded(patient, |human| {
            human.location = Location::Building(collapse)
        });
        ruin_site(&mut city.g, collapse, SiteRemnantCause::Fire).unwrap();
        drain_commands(&mut city.g);
        let mut care_only = reopen(&city.g);
        for sim in [&mut city.g, &mut care_only] {
            sim.world_res().1.write::<SimulationOptions>().seed = seed;
        }
        let mut old_schedule = Simulation::schedule();
        old_schedule.retain_systems(|name| {
            !matches!(
                name,
                "service_demand_update" | "garbage_update" | "health_update"
            )
        });
        old_schedule.add_system(Box::new(crate::utils::scheduler::RunnableFn {
            f: update,
            name: "health_update",
        }));
        care_only.tick(&mut old_schedule, []);
        assert!(care_only.read::<Conditions>().case(patient).is_none());
        let mut schedule = Simulation::schedule();
        schedule.retain_systems(|name| !matches!(name, "service_demand_update" | "garbage_update"));
        city.g.tick(&mut schedule, []);
        assert_eq!(
            city.g
                .read::<Conditions>()
                .case(patient)
                .map(|case| case.origin),
            Some(CaseOrigin::Injury { site: collapse })
        );
    }

    #[test]
    fn p9b_2a_lagged_hour_does_not_redraw_a_recovered_person() {
        let (city, home, patient) = city();
        let bucket = u64::from(crate::souls::events::cohort_key(home).0);
        let minute = if bucket == 0 { 60 } else { bucket };
        let due = Tick(minute * TICKS_PER_MINUTE);
        let threshold = demand::rate_threshold(
            PERSON_HOURLY_ONSET * due.0,
            NonZeroU64::new(RATE_DENOMINATOR.get() * TICKS_PER_HOUR).unwrap(),
        );
        let count = demand::Binomial::new(1, threshold);
        let seed = (0..)
            .find(|&seed| count.cases(seed, minute / 60, home) == 1)
            .unwrap();
        Conditions::register_case(
            &city.g,
            patient,
            Severity::Mild,
            CaseOrigin::Illness { site: home },
        );
        let mut cases = city.g.write::<Conditions>();
        let mut case = cases.cases[&patient];
        case.wake = Some(Tick(due.0 + 1));
        case.status = CaseStatus::Recovering {
            until: case.wake.unwrap(),
        };
        cases.write_case(patient, case);
        drop(cases);
        let mut reference = reopen(&city.g);
        let mut delayed = reopen(&city.g);
        set_elapsed(&reference, due);
        accrue_with_seed(&reference, &mut WasteBook::default(), seed, |_, _| {});
        set_elapsed(&delayed, due);
        delayed.read::<ServiceDemand>().limit_person_rolls(0);
        accrue_with_seed(&delayed, &mut WasteBook::default(), seed, |_, _| {});
        for sim in [&mut reference, &mut delayed] {
            set_elapsed(sim, Tick(due.0 + 1));
            update(sim);
        }
        delayed = reopen(&delayed);
        accrue_with_seed(&delayed, &mut WasteBook::default(), seed, |_, _| {});
        assert_eq!(
            reference.read::<Conditions>().ledger(),
            delayed.read::<Conditions>().ledger()
        );
    }

    #[test]
    fn p9b_2a_queued_injury_observes_recovery_boundary_in_both_cursor_states() {
        let (city, home, patient) = city();
        let minute = u64::from(crate::souls::events::cohort_key(home).0).max(1);
        let recovery = Tick(minute * TICKS_PER_MINUTE);
        assert!(Conditions::register_case(
            &city.g,
            patient,
            Severity::Mild,
            CaseOrigin::Illness { site: home },
        ));
        let mut cases = city.g.write::<Conditions>();
        let mut case = cases.cases[&patient];
        case.status = CaseStatus::Recovering { until: recovery };
        case.wake = Some(recovery);
        cases.write_case(patient, case);
        drop(cases);

        for owed in [true, false] {
            for after_recovery in [false, true] {
                let mut sim = reopen(&city.g);
                let collapse = Tick(recovery.0 + u64::from(after_recovery));
                let hour = collapse.0 / TICKS_PER_HOUR;
                let seed = (0..)
                    .find(|&seed| {
                        u128::from(demand::keyed_roll(
                            seed,
                            hour,
                            home,
                            demand::HEALTH_ONSET,
                            patient.data().as_ffi(),
                        )) < demand::rate_threshold(INJURY_CHANCE, RATE_DENOMINATOR)
                    })
                    .unwrap();
                set_elapsed(&sim, recovery);
                if !owed {
                    accrue_with_seed(&sim, &mut WasteBook::default(), seed, |_, _| {});
                }
                if !after_recovery {
                    sim.read::<ServiceDemand>()
                        .queue_injuries(&sim, home, [patient].into());
                }
                update(&mut sim);
                assert!(sim.read::<Conditions>().case(patient).is_none());
                if after_recovery {
                    set_elapsed(&sim, collapse);
                    sim.read::<ServiceDemand>()
                        .queue_injuries(&sim, home, [patient].into());
                }
                sim = reopen(&sim);
                set_elapsed(&sim, Tick(recovery.0 + 2));
                accrue_with_seed(&sim, &mut WasteBook::default(), seed, |_, _| {});
                assert_eq!(
                    sim.read::<Conditions>()
                        .case(patient)
                        .map(|case| (case.origin, case.since)),
                    after_recovery.then_some((CaseOrigin::Injury { site: home }, collapse)),
                    "owed={owed}, after_recovery={after_recovery}"
                );
                assert_eq!(
                    sim.read::<ServiceDemand>().counters(),
                    (0, u64::from(!after_recovery))
                );
            }
        }
    }

    #[test]
    fn p9b_2a_owed_illness_precedes_a_later_collapse_after_reload() {
        let mut city = TestCtx::new_fast();
        city.g = Simulation::new_authored_flat(2, 32559).unwrap();
        city.build_roads(&[vec3(85., 115., 0.), vec3(390., 115., 0.)]);
        let home = city.build_house_near(vec2(130., 90.));
        let collapse = city.build_house_near(vec2(300., 90.));
        let patient = spawn_human(&mut city.g, home).unwrap();
        let reference = city.g;
        ServiceDemand::enable(&reference);
        let minute = u64::from(crate::souls::events::cohort_key(home).0);
        let due = Tick(minute * TICKS_PER_MINUTE);
        assert_eq!(due, Tick(700));
        let threshold = demand::rate_threshold(
            PERSON_HOURLY_ONSET * due.0,
            NonZeroU64::new(RATE_DENOMINATOR.get() * TICKS_PER_HOUR).unwrap(),
        );
        let count = demand::Binomial::new(1, threshold);
        let seed = (0..)
            .find(|&seed| {
                count.cases(seed, minute / 60, home) == 1
                    && u128::from(demand::keyed_roll(
                        seed,
                        minute / 60,
                        collapse,
                        demand::HEALTH_ONSET,
                        patient.data().as_ffi(),
                    )) < demand::rate_threshold(INJURY_CHANCE, RATE_DENOMINATOR)
            })
            .unwrap();

        let delayed = reopen(&reference);
        for sim in [&reference, &delayed] {
            set_elapsed(sim, due);
        }
        delayed.read::<ServiceDemand>().limit_person_rolls(0);
        let accrue = |sim: &Simulation| {
            accrue_with_seed(sim, &mut WasteBook::default(), seed, |_, _| {});
        };
        accrue(&reference);
        accrue(&delayed);
        assert!(delayed.read::<Conditions>().case(patient).is_none());

        for sim in [&reference, &delayed] {
            set_elapsed(sim, Tick(due.0 + 1));
            sim.read::<ServiceDemand>()
                .queue_injuries(sim, collapse, [patient].into());
        }
        let resumed = reopen(&delayed);
        delayed
            .read::<ServiceDemand>()
            .limit_person_rolls(demand::PERSON_ROLLS_PER_TICK);
        for sim in [&reference, &delayed, &resumed] {
            set_elapsed(sim, Tick(due.0 + 2));
            accrue(sim);
            let cases = sim.read::<Conditions>();
            let case = cases.case(patient).unwrap();
            assert_eq!(case.origin, CaseOrigin::Illness { site: home });
            assert_eq!(case.since, due);
            assert_eq!(case.severity, severity(seed, minute / 60, home, patient));
            assert_eq!(sim.read::<ServiceDemand>().counters(), (0, 1));
        }
        assert_eq!(reference.hashes(), delayed.hashes());
        assert_eq!(reference.hashes(), resumed.hashes());
    }

    #[test]
    fn p9b_2a_partial_hour_retains_residents_pollution_and_overflow_across_reload() {
        let (mut city, home, first) = city();
        let patient = spawn_human(&mut city.g, home).unwrap();
        assert!(first < patient);
        let other_home = city.build_house_near(vec2(300., 90.));
        let center = city.g.map().get(home).unwrap().obb.center();
        let cell = EnvGrid::cell_at(center);
        let bucket = u64::from(crate::souls::events::cohort_key(home).0);
        let minute = if bucket == 0 { 60 } else { bucket };
        let due = Tick(minute * TICKS_PER_MINUTE);
        let low = demand::rate_threshold(
            PERSON_HOURLY_ONSET * due.0,
            NonZeroU64::new(RATE_DENOMINATOR.get() * TICKS_PER_HOUR).unwrap(),
        );
        // Both pollution (2×) and overflow (1.5×) must be present for this roll.
        let without_overflow = demand::Binomial::new(2, low * 2);
        let with_both = demand::Binomial::new(2, low * 3);
        let seed = (0..)
            .find(|&seed| {
                without_overflow.cases(seed, minute / 60, home) == 0
                    && with_both.cases(seed, minute / 60, home) == 1
                    && demand::selected_resident(seed, minute / 60, home, 0, 2) == Some(1)
            })
            .unwrap();
        city.g
            .write::<EnvGrid>()
            .cells
            .entry(cell)
            .or_default()
            .pollution = 100.0;
        ServiceDemand::enable(&city.g);
        let reference = reopen(&city.g);
        let mut delayed = reopen(&city.g);
        set_elapsed(&reference, due);
        accrue_with_seed(
            &reference,
            &mut WasteBook::overflow_fixture(home),
            seed,
            |_, _| {},
        );
        set_elapsed(&delayed, due);
        delayed.read::<ServiceDemand>().limit_person_rolls(1);
        accrue_with_seed(
            &delayed,
            &mut WasteBook::overflow_fixture(home),
            seed,
            |_, _| {},
        );
        assert!(delayed.read::<Conditions>().case(patient).is_none());
        assert_eq!(
            delayed.read::<Conditions>().onset_cursor.unwrap().after,
            SoulID::Human(first)
        );

        let later = Tick(due.0 + 1);
        set_elapsed(&delayed, later);
        ServiceDemand::advance_clock(&delayed);
        {
            let demand = delayed.read::<ServiceDemand>();
            let mut env = delayed.write::<EnvGrid>();
            demand.before_pollution_update(later, &env);
            env.cells.remove(&cell);
            demand.overflow_ended(home, later);
        }
        let (world, res) = delayed.world_res();
        res.write::<BuildingInfos>()
            .add_resident(other_home, SoulID::Human(patient));
        world
            .humans
            .edit_guarded(patient, |human| human.home.house = other_home);

        let resumed = reopen(&delayed);
        for sim in [&delayed, &resumed] {
            sim.read::<ServiceDemand>()
                .limit_person_rolls(demand::PERSON_ROLLS_PER_TICK);
            accrue_with_seed(sim, &mut WasteBook::default(), seed, |_, _| {});
            let cases = sim.read::<Conditions>();
            let reference_cases = reference.read::<Conditions>();
            let actual = cases.case(patient).unwrap();
            let expected = reference_cases.case(patient).unwrap();
            assert_eq!(
                (actual.origin, actual.since, actual.severity),
                (expected.origin, expected.since, expected.severity)
            );
        }
        assert_eq!(delayed.hashes(), resumed.hashes());
    }

    #[test]
    fn p9b_2a_full_clinic_does_not_delay_a_vacant_alternative() {
        let (mut city, home, patient) = city();
        let (full, _) = company(&mut city.g, 195., "clinic");
        let (vacant, _) = company(&mut city.g, 285., "clinic");
        let (_, _, spec) = clinic_spec(city.g.map().get(full).unwrap()).unwrap();
        for slot in 0..spec.beds as u16 {
            let crew_home = city.build_house_near(vec2(110. + f32::from(slot) * 28., 92.));
            let holder = spawn_human(&mut city.g, crew_home).unwrap();
            Conditions::register_case(
                &city.g,
                holder,
                Severity::Severe,
                CaseOrigin::Illness { site: crew_home },
            );
            Conditions::try_assign(
                &city.g,
                holder,
                TripId {
                    site: full,
                    serial: u64::from(slot) + 1,
                },
                BedRef { clinic: full, slot },
                &[],
                &[],
                None,
            )
            .unwrap();
        }
        city.g
            .write::<BuildingInfos>()
            .get_out(home, SoulID::Human(patient));
        city.g
            .write::<BuildingInfos>()
            .get_in(full, SoulID::Human(patient));
        city.g
            .world
            .humans
            .edit_guarded(patient, |human| human.location = Location::Building(full));
        Conditions::register_case(
            &city.g,
            patient,
            Severity::Mild,
            CaseOrigin::Illness { site: home },
        );
        update(&mut city.g);
        let mut sim = reopen(&city.g);
        set_elapsed(&sim, Tick(ROUTE_POLL));
        update(&mut sim);
        assert_eq!(
            sim.read::<Conditions>()
                .case(patient)
                .unwrap()
                .walk_in_clinic(),
            Some(vacant)
        );
    }

    #[test]
    fn p9b_2a_clinic_retry_finds_a_bed_freed_behind_the_cursor() {
        let (mut city, home, patient) = city();
        let (first, _) = company(&mut city.g, 195., "clinic");
        let (second, _) = company(&mut city.g, 285., "clinic");
        assert!(first < second);
        let (_, _, spec) = clinic_at(&city.g, first).unwrap();
        let homes: Vec<_> = (0..spec.beds)
            .map(|slot| city.build_house_near(vec2(110. + slot as f32 * 28., 92.)))
            .collect();
        let mut release = None;
        for clinic in [first, second] {
            for (slot, &holder_home) in (0..spec.beds as u16).zip(&homes) {
                let holder = spawn_human(&mut city.g, holder_home).unwrap();
                assert!(Conditions::register_case(
                    &city.g,
                    holder,
                    Severity::Severe,
                    CaseOrigin::Illness { site: holder_home },
                ));
                let trip = TripId {
                    site: clinic,
                    serial: u64::from(slot) + 1,
                };
                Conditions::try_assign(
                    &city.g,
                    holder,
                    trip,
                    BedRef { clinic, slot },
                    &[],
                    &[],
                    None,
                )
                .unwrap();
                if clinic == second && slot == 0 {
                    release = Some((holder, trip));
                }
            }
        }
        let move_patient = |sim: &mut Simulation, from, to| {
            let mut infos = sim.write::<BuildingInfos>();
            infos.get_out(from, SoulID::Human(patient));
            infos.get_in(to, SoulID::Human(patient));
            drop(infos);
            sim.world.humans.edit_guarded(patient, |human| {
                human.location = Location::Building(to);
            });
        };
        move_patient(&mut city.g, home, first);
        assert!(Conditions::register_case(
            &city.g,
            patient,
            Severity::Mild,
            CaseOrigin::Illness { site: home },
        ));
        update(&mut city.g);
        for tick in 1..=2 {
            set_elapsed(&city.g, Tick(tick));
            update(&mut city.g);
        }
        {
            let cases = city.g.read::<Conditions>();
            let case = cases.case(patient).unwrap();
            assert_eq!(case.clinic_after, Some(second));
            assert_eq!(case.walk_in.unwrap().arrived_at, Some(Tick(2)));
        }
        let (holder, trip) = release.unwrap();
        assert!(Conditions::requeue(&city.g, holder, trip));
        let mut sim = reopen(&city.g);
        for tick in 3..=2 + BED_RETRY + ROUTE_POLL {
            set_elapsed(&sim, Tick(tick));
            update(&mut sim);
            if sim
                .read::<Conditions>()
                .case(patient)
                .unwrap()
                .walk_in_clinic()
                == Some(second)
            {
                move_patient(&mut sim, first, second);
                break;
            }
        }
        set_elapsed(&sim, Tick(3 + BED_RETRY + 2 * ROUTE_POLL));
        update(&mut sim);
        assert_eq!(
            sim.read::<Conditions>().bed_owner(BedRef {
                clinic: second,
                slot: 0
            }),
            Some(patient),
        );
    }

    #[test]
    fn p9b_2a_unreachable_clinics_exhaust_the_search_across_reload() {
        let (mut city, home, patient) = city();
        let (first, _) = company(&mut city.g, 195., "clinic");
        let (second, _) = company(&mut city.g, 285., "clinic");
        assert!(first < second);
        assert!(Conditions::register_case(
            &city.g,
            patient,
            Severity::Mild,
            CaseOrigin::Illness { site: home },
        ));
        let target = |sim: &Simulation| {
            sim.read::<Conditions>()
                .case(patient)
                .unwrap()
                .walk_in_clinic()
        };
        // Run only care callbacks, so the patient cannot make route progress.
        update(&mut city.g);
        assert_eq!(target(&city.g), Some(first));
        set_elapsed(&city.g, Tick(ROUTE_STALL));
        update(&mut city.g);
        assert_eq!(target(&city.g), Some(second));

        let mut sim = reopen(&city.g);
        set_elapsed(&sim, Tick(2 * ROUTE_STALL));
        update(&mut sim);
        assert!(matches!(
            sim.read::<Conditions>().case(patient).unwrap().status,
            CaseStatus::Recovering { .. }
        ));
    }

    #[test]
    fn p9b_2a_clinic_closure_spends_the_shared_human_slice() {
        use crate::souls::lifecycle::{closure_update, ClosureSweeps, SettleBudget};

        let (mut city, home, patient) = city();
        let (clinic, _) = company(&mut city.g, 195., "clinic");
        let (_, _, spec) = clinic_spec(city.g.map().get(clinic).unwrap()).unwrap();
        for slot in 0..spec.beds as u16 {
            let person = if slot == 0 {
                patient
            } else {
                let house = city.build_house_near(vec2(110. + f32::from(slot) * 28., 92.));
                spawn_human(&mut city.g, house).unwrap()
            };
            let bed = BedRef { clinic, slot };
            let trip = TripId {
                site: clinic,
                serial: u64::from(slot) + 1,
            };
            assert!(Conditions::register_case(
                &city.g,
                person,
                Severity::Severe,
                CaseOrigin::Illness { site: home }
            ));
            Conditions::try_assign(&city.g, person, trip, bed, &[], &[], None).unwrap();
        }
        assert!(remove_site(&mut city.g, clinic));
        drain_commands(&mut city.g);
        assert_eq!(
            city.g.read::<Conditions>().occupied_beds(clinic),
            spec.beds as usize
        );
        let slice = SettleBudget { units: 1, floor: 1 };
        city.g.write::<ClosureSweeps>().budget = slice;
        closure_update(&mut city.g);
        assert_eq!(city.g.read::<ClosureSweeps>().meters.last.settle_units, 1);
        assert_eq!(
            city.g
                .read::<ClosureSweeps>()
                .meters
                .last
                .health_beds_released,
            1
        );
        assert_eq!(
            city.g.read::<Conditions>().occupied_beds(clinic),
            spec.beds as usize - 1
        );
        let mut resumed = reopen(&city.g);
        let invalid = reopen(&city.g);
        invalid
            .write::<ClosureSweeps>()
            .pass
            .as_mut()
            .unwrap()
            .human_cursor += 1;
        let disk = invalid.encode_slot(SnapshotRevision::new(1)).unwrap();
        let error = Simulation::load_compressed_snapshot(
            &disk.into_snapshot_bytes(),
            crate::MAX_SNAPSHOT_BYTES,
        )
        .err()
        .expect("the sweep cursor has passed the next bed owner");
        assert!(error
            .to_string()
            .contains("closed clinic bed owner is past the human sweep cursor"));
        for sim in [&mut city.g, &mut resumed] {
            sim.write::<ClosureSweeps>().budget = slice;
            while !sim.read::<ClosureSweeps>().is_idle() {
                closure_update(sim);
                assert!(sim.read::<ClosureSweeps>().meters.last.settle_units <= 1);
            }
            assert_eq!(sim.read::<Conditions>().occupied_beds(clinic), 0);
        }
        assert_eq!(city.g.hashes(), resumed.hashes());
    }

    #[test]
    fn p9b_2a_clinic_search_skips_remote_index_entries() {
        let (mut city, home, patient) = city();
        for n in 0..32 {
            let x = 5000. + n as f32 * 25.;
            city.g
                .map_mut()
                .build_special_building(
                    &OBB::new(vec2(x, 145.), Vec2::X, 20., 20.),
                    BuildingKind::GoodsCompany(GoodsCompanyID::new("clinic")),
                    BuildingGen::NoWalkway {
                        door_pos: vec2(x, 136.),
                    },
                    None,
                    None,
                )
                .unwrap();
        }
        let (nearby, _) = company(&mut city.g, 195., "clinic");
        assert!(Conditions::register_case(
            &city.g,
            patient,
            Severity::Mild,
            CaseOrigin::Illness { site: home }
        ));
        let mut sim = reopen(&city.g);
        update(&mut sim);
        assert_eq!(
            sim.read::<Conditions>()
                .case(patient)
                .unwrap()
                .walk_in_clinic(),
            Some(nearby)
        );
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
