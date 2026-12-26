//! Case-owned beds, walk-in care and sickness demand. Vehicle trips consume the
//! same case/bed authority as walk-ins.
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::num::NonZeroU64;
use std::ops::Bound::{Excluded, Unbounded};

use common::saveload::{Bincode, DecodeLimits, Encoder};
use geom::{Vec3, OBB};
use itertools::{EitherOrBoth, Itertools};
use prototypes::{
    try_prototype, BuildingGen, CareServiceSpec, ServiceID, ServiceKind, Tick, TICKS_PER_HOUR,
    TICKS_PER_MINUTE,
};
use serde::{Deserialize, Deserializer, Serialize};
use slotmapd::Key;

use super::access::{self, AccessBudget, AccessError, DirectedLaneAnchor, FireApronPreview};
use super::claims::{
    ClaimConflict, ClaimKey, ClaimOwner, ClaimRegistry, ClaimSet, ClaimTicket, GeoClaim,
    PatientTransport, PersonRole, ServiceCurbOwner, TripClaim, TripId,
};
use super::demand::{self, DemandStep, OnsetHistory, PersonBudget, ServiceDemand, Visit};
use super::garbage::WasteBook;
use super::kernel::{self, ServiceTripPhase, SweepClaim};
use crate::map::{Building, BuildingID, BuildingKind, RoadID};
use crate::map_dynamic::{BuildingInfos, EnvGrid, Itinerary, ParkingManagement};
use crate::souls::events::elapsed_tick;
use crate::transportation::{Location, VehicleKind, VehicleState};
use crate::utils::resources::Resources;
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
/// A severe case that no clinic reaches on foot keeps its claim on the
/// ambulance fleet for at most this long after onset (2 h: several ambulance
/// round trips at fixture scale), then recovers at home untreated.
const MAX_SEVERE_WAIT: u64 = 2 * TICKS_PER_HOUR;
const WAIT_BINS: usize = 32;
/// The last bed-wait bucket holds this many minutes or more.
pub const BED_WAIT_SATURATED_MINUTES: u64 = WAIT_BINS as u64 - 1;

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
    ReturningAboard {
        trip: TripId,
    },
}

impl CaseStatus {
    pub fn bed(self) -> Option<BedRef> {
        match self {
            Self::Assigned { bed, .. } | Self::Boarded { bed, .. } | Self::InCare { bed, .. } => {
                Some(bed)
            }
            Self::Waiting | Self::Recovering { .. } | Self::ReturningAboard { .. } => None,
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
    fn ambulance_request(self) -> bool {
        self.status == CaseStatus::Waiting
            && self.severity == Severity::Severe
            && self.walk_in.is_none()
    }

    pub fn walk_in_clinic(self) -> Option<BuildingID> {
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
    ambulance_waiting: BTreeSet<HumanID>,
    #[serde(skip)]
    pub(super) closing: BTreeMap<BuildingID, ServiceID>,
    /// S0 read-only stream counters (never serialized): severe requests
    /// raised versus ambulance transports completed.
    #[serde(skip)]
    streams: HealthStreams,
}

/// S0 read-only stream counters, tracked separately so a severe request
/// without a completed transport counts only as a request.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct HealthStreams {
    pub severe_requests: u64,
    pub transports_completed: u64,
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

    /// S0 read-only stream counters; see [`HealthStreams`].
    pub fn health_streams(&self) -> HealthStreams {
        self.streams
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

    /// In game minutes. The last histogram bucket represents [`BED_WAIT_SATURATED_MINUTES`] or more.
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
        if case.ambulance_request() {
            self.ambulance_waiting.insert(person);
        } else {
            self.ambulance_waiting.remove(&person);
        }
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
        if severity == Severity::Severe {
            // Round-3 item 1: a severe request raised (however the case
            // started); completions are counted separately at unload.
            self.streams.severe_requests += 1;
        }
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
    fn try_assign(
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

    /// Release a reservation after the vehicle workflow has safely detached the patient.
    fn requeue(sim: &Simulation, person: HumanID, expected_trip: TripId) -> bool {
        let mut conditions = sim.write::<Self>();
        let Some(case) = conditions.case(person).copied() else {
            return false;
        };
        if !matches!(case.status, CaseStatus::Assigned { trip, .. } | CaseStatus::Boarded { trip, .. } | CaseStatus::ReturningAboard { trip } if trip == expected_trip)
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
        let bin = &mut self.waits[minute.min(BED_WAIT_SATURATED_MINUTES) as usize];
        *bin = bin.saturating_add(1);
        self.write_case(person, case);
    }

    fn release_bed(&mut self, sim: &Simulation, person: HumanID, status: CaseStatus) {
        if let Some(bed) = status
            .bed()
            .filter(|&bed| self.bed_owner(bed) == Some(person))
        {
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
        if !matches!(
            case.status,
            CaseStatus::Assigned { .. }
                | CaseStatus::Boarded { .. }
                | CaseStatus::ReturningAboard { .. }
        ) {
            case.stage_since = now;
        }
        case.status = CaseStatus::Waiting;
        case.walk_in = None;
        case.clinic_after = None;
        case.wake = Some(deadline(now, 1));
        self.write_case(person, case);
    }

    fn remove(&mut self, sim: &Simulation, person: HumanID, lost: bool) {
        self.ambulance_waiting.remove(&person);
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
                CaseStatus::Assigned { trip, .. }
                | CaseStatus::Boarded { trip, .. }
                | CaseStatus::ReturningAboard { trip } => {
                    case.wake.is_none()
                        && case.severity == Severity::Severe
                        && !trip.site.is_null()
                        && trip.serial != 0
                        && (!matches!(
                            case.status,
                            CaseStatus::Boarded { .. } | CaseStatus::ReturningAboard { .. }
                        ) || matches!(human.location, Location::Vehicle(v) if sim.world.vehicles.contains_key(v)))
                }
            };
            if !valid {
                return Err("invalid health case status");
            }
            if let Some(wake) = case.wake {
                self.due.insert((wake, person));
            }
            if case.ambulance_request() {
                self.ambulance_waiting.insert(person);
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

pub(crate) fn clinic_spec(building: &Building) -> Option<(ServiceID, f32, CareServiceSpec)> {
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

/// Test-only: fill one bed of a fixture clinic (mirrors the health test
/// module's `occupy_bed`) so walk-in attribution tests can occupy capacity
/// without driving the full ambulance flow.
#[cfg(test)]
pub(crate) fn occupy_fixture_bed(sim: &mut Simulation, person: HumanID, bed: BedRef) {
    let Location::Building(previous) = sim.world.humans[person].location else {
        panic!("fixture patient must be indoors");
    };
    sim.write::<BuildingInfos>()
        .get_out(previous, SoulID::Human(person));
    kernel::enter_building(sim, bed.clinic, person);
    let spec = clinic_at(sim, bed.clinic).unwrap().2;
    sim.read::<ClaimRegistry>()
        .write()
        .unwrap()
        .try_claim_all(&[bed.claim()], &[])
        .unwrap();
    let mut cases = sim.write::<Conditions>();
    let case = cases.cases[&person];
    cases.admit(person, case, bed, spec, elapsed_tick(sim));
}

pub(crate) struct ClinicCandidate {
    pub id: BuildingID,
    door: Vec3,
    radius: f32,
    pub care: CareServiceSpec,
}

fn clinic_candidate(sim: &Simulation, id: BuildingID) -> Option<ClinicCandidate> {
    let (door, radius, care) = clinic_at(sim, id)?;
    Some(ClinicCandidate {
        id,
        door,
        radius,
        care,
    })
}

/// The same order as the walk-in cursor in ServiceDemand.
pub(crate) fn clinic_candidates(sim: &Simulation) -> Vec<ClinicCandidate> {
    let mut clinics: Vec<_> = sim
        .map()
        .buildings()
        .keys()
        .filter_map(|id| clinic_candidate(sim, id))
        .collect();
    clinics.sort_unstable_by_key(|clinic| clinic.id);
    clinics
}

/// First vacancy in cursor order. A live callback supplies the indexed
/// candidate it may examine this tick. A household estimate can run through
/// the whole sequence with the same door positions and bed occupancy.
pub(crate) fn receiving_clinic(
    origin: Vec3,
    clinics: &[ClinicCandidate],
    cases: &Conditions,
) -> Option<BuildingID> {
    clinics
        .iter()
        .find(|clinic| {
            origin.distance2(clinic.door) <= clinic.radius * clinic.radius
                && cases.available_bed(clinic.id, clinic.care).is_some()
        })
        .map(|clinic| clinic.id)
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
    // The fast tick path runs without SimulationOptions; the fallback never
    // fires in a real game, where the resource is always present.
    let seed = sim
        .resources
        .try_read::<SimulationOptions>()
        .map(|options| options.seed)
        .unwrap_or(0);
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
    history: &mut OnsetHistory,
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
        } else if cases.ledger.cases != u64::MAX && history.record_departed_pick(person, due) {
            cases.ledger.cases += 1;
            cases.ledger.lost += 1;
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
        // Rail riders and held transfers are somewhere the clinic does not walk to.
        Location::RailTransit(_) | Location::TransitHeld => None,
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
                    receiving_clinic(origin, clinic_candidate(sim, clinic).as_slice(), cases)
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
                        cases.streams.severe_requests += 1;
                        case.walk_in = None;
                        case.clinic_after = None;
                        case.wake = Some(deadline(now, 1));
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
            // Every clinic in reach failed on foot. A severe case keeps its
            // claim on the fleet instead of going home untreated.
            if case.severity == Severity::Severe
                && cases.progress.stalled_clinics.contains_key(&person)
                && now.0.saturating_sub(case.since.0) < MAX_SEVERE_WAIT
                && !sim.read::<HealthFleet>().depots.is_empty()
            {
                case.stage_since = now;
                case.clinic_after = None;
                case.wake = Some(deadline(now, AMBULANCE_RETRY));
                cases.progress.stalled_clinics.remove(&person);
                cases.write_case(person, case);
                return false;
            }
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
                && receiving_clinic(origin, clinic_candidate(sim, clinic).as_slice(), cases)
                    .is_some()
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
    let now = elapsed_tick(sim);
    let budget = sim
        .read::<Conditions>()
        .cases
        .len()
        .div_ceil(TICKS_PER_MINUTE as usize);
    let trip_budget = sim
        .read::<HealthFleet>()
        .due
        .len()
        .div_ceil((TICKS_PER_MINUTE / 60) as usize);
    let slice = ambulance_search_slice(sim);
    let allowance = slice.saturating_mul(budget + trip_budget);
    let mut work = AccessBudget(allowance);
    let ambulance_service = !sim.read::<HealthFleet>().depots.is_empty();
    if ambulance_service {
        sim.write::<HealthFleet>().searches.sync_graph(&sim.map());
        wake_ambulance_requests(sim, now, budget);
        advance_ambulances(sim, trip_budget, slice, &mut work);
    }
    for _ in 0..budget {
        let due = {
            let cases = sim.read::<Conditions>();
            cases
                .due
                .first()
                .filter(|(wake, _)| *wake <= now)
                .map(|&(_, person)| (person, cases.cases[&person]))
        };
        let Some((person, case)) = due else { break };
        let request = ambulance_service
            && case.ambulance_request()
            && now < deadline(case.stage_since, BED_WAIT);
        let mut retry = AMBULANCE_RETRY;
        if request {
            match search_slice(&mut work, slice, |work| dispatch(sim, person, now, work)) {
                Ok(true) => continue,
                Err(AccessError::WorkLimit) => retry = 1,
                _ => {}
            }
        } else if ambulance_service {
            sim.write::<HealthFleet>().searches.remove_dispatch(person);
        }
        let mut cases = sim.write::<Conditions>();
        match case.status {
            CaseStatus::Waiting => {
                if request {
                    let mut case = case;
                    case.wake =
                        Some(deadline(now, retry).min(deadline(case.stage_since, BED_WAIT)));
                    cases.write_case(person, case);
                } else if step_waiting(sim, &mut cases, person, case, now) {
                    drop(cases);
                    crate::souls::lifecycle::hold_health_patient(sim, person);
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
            CaseStatus::Assigned { .. }
            | CaseStatus::Boarded { .. }
            | CaseStatus::ReturningAboard { .. } => {
                unreachable!("vehicle cases never enter the care wake queue")
            }
        }
    }
    // Retired graph state is derived housekeeping. Its cleanup uses a
    // separate slice so loading a save cannot change live search scheduling.
    sim.write::<HealthFleet>()
        .searches
        .retired
        .clean(allowance.max(SEARCH_SLICE));
    #[cfg(test)]
    {
        sim.write::<HealthFleet>().search_used = allowance - work.0;
    }
}

fn wake_ambulance_requests(sim: &Simulation, now: Tick, budget: usize) {
    let mut fleet = sim.write::<HealthFleet>();
    let Some(mut after) = fleet.searches.commission_after else {
        return;
    };
    let mut cases = sim.write::<Conditions>();
    for _ in 0..budget {
        let next = cases
            .ambulance_waiting
            .range((after.map_or(Unbounded, Excluded), Unbounded))
            .next()
            .copied();
        let Some(person) = next else {
            fleet.searches.commission_after = None;
            return;
        };
        after = Some(person);
        let mut case = cases.cases[&person];
        if case.wake.is_some_and(|wake| now < wake) && now < deadline(case.stage_since, BED_WAIT) {
            case.wake = Some(now);
            cases.write_case(person, case);
        }
    }
    fleet.searches.commission_after = Some(after);
}

pub(crate) fn human_dropped(sim: &mut Simulation, person: HumanID, home: BuildingID) {
    sim.write::<HealthFleet>().searches.remove_dispatch(person);
    let case = {
        let mut cases = sim.write::<Conditions>();
        let case = cases.case(person).copied();
        sim.read::<ServiceDemand>().case_departed(
            person,
            home,
            case.map(|case| case.since),
            elapsed_tick(sim),
        );
        cases.remove(sim, person, true);
        case
    };
    ambulance_human_dropped(sim, person, case.map(|case| case.status));
}

pub(crate) fn stage_clinic_closure(sim: &mut Simulation, building: &Building) -> bool {
    let Some((proto, _, _)) = clinic_spec(building) else {
        return false;
    };
    release_ambulance_depot(sim, building.id);
    let stop_owner = sim
        .read::<ClaimRegistry>()
        .read()
        .unwrap()
        .owner(ClaimKey::Stop(building.id))
        .copied();
    if let Some(owner) = stop_owner.filter(|owner| owner.fleet == ServiceKind::Health) {
        if sim
            .read::<HealthFleet>()
            .handovers
            .contains(&(owner.site, owner.bay))
        {
            // Move the patient to diversion before a save can record a handover
            // at a closed stop. Route planning still runs at the next callback.
            redirect_closed_clinic(sim, owner.trip.expect("ambulance handover owner"));
        }
    }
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
    if let CaseStatus::Assigned { trip, .. } | CaseStatus::Boarded { trip, .. } = case.status {
        drop(cases);
        if redirect_closed_clinic(sim, trip) {
            return true;
        }
        cases = sim.write::<Conditions>();
    }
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

const AMBULANCE_RETRY: u64 = TICKS_PER_MINUTE;
const UNLOAD_TIMEOUT: u64 = TICKS_PER_MINUTE;
const MOVEMENT_TIMEOUT: u64 = 15 * TICKS_PER_MINUTE;
const HANDOVER_TICKS: u64 = 1;
// One shared tick meter scales with the number of cases and moving trips
// scheduled for inspection. Each callback gets an equal, resumable quantum.
const SEARCH_SLICE: usize = 256;
// Roster maintenance must make progress even without any cases or trips.
const ROSTER_REFRESH_SLICE: usize = 256;

fn ambulance_search_slice(sim: &Simulation) -> usize {
    #[cfg(test)]
    if let Some(slice) = sim.read::<HealthFleet>().search_slice {
        return slice;
    }
    let _ = sim;
    SEARCH_SLICE
}

fn search_slice<T>(
    work: &mut AccessBudget,
    quantum: usize,
    run: impl FnOnce(&mut AccessBudget) -> T,
) -> T {
    let allowance = quantum.min(work.0);
    let mut slice = AccessBudget(allowance);
    let result = run(&mut slice);
    work.0 -= allowance - slice.0;
    result
}

type BayKey = (BuildingID, u8);

/// The bed is stored only in the patient's case. The vehicle's itinerary owns
/// the current road path; a later leg is planned from its actual position.
#[derive(Serialize, Deserialize)]
pub struct AmbulanceTrip {
    serial: u64,
    patient: Option<HumanID>,
    #[serde(deserialize_with = "crate::world_command::bounded_command_vec::<_, _, 255>")]
    crew: Vec<Option<HumanID>>,
    phase: ServiceTripPhase,
    stop: Option<AmbulanceStop>,
    returning_routed: bool,
    wake_at: Tick,
    timeout: Tick,
}

impl AmbulanceTrip {
    pub fn phase(&self) -> ServiceTripPhase {
        self.phase
    }

    pub fn patient(&self) -> Option<HumanID> {
        self.patient
    }

    pub fn crew(&self) -> impl Iterator<Item = HumanID> + '_ {
        self.crew.iter().flatten().copied()
    }

    pub fn stop_site(&self) -> Option<BuildingID> {
        self.stop.map(|stop| stop.site)
    }

    fn set_phase(&mut self, phase: ServiceTripPhase, now: Tick, duration: u64) {
        self.phase = phase;
        self.wake_at = deadline(now, 1);
        self.timeout = deadline(now, duration);
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
struct AmbulanceStop {
    site: BuildingID,
    anchor: DirectedLaneAnchor,
}

#[derive(Serialize, Deserialize)]
struct AmbulanceBay {
    apron: FireApronPreview,
    vehicle: Option<VehicleID>,
    trip: Option<AmbulanceTrip>,
}

#[derive(Serialize, Deserialize)]
struct AmbulanceDepot {
    #[serde(deserialize_with = "crate::world_command::bounded_command_vec::<_, _, 256>")]
    bays: Vec<AmbulanceBay>,
    next_serial: u64,
    roster_at: Tick,
    #[serde(skip)]
    roster_cursor: usize,
    // Hired workers in seat order. The current shift and each worker's
    // presence, health and deployment are checked during dispatch.
    #[serde(skip)]
    roster: Vec<HumanID>,
}

impl AmbulanceDepot {
    fn filled_seats(&self, spec: CareServiceSpec) -> usize {
        let capacity = spec.ambulance_bays * spec.crew_per_trip * spec.shift_count;
        self.roster.len().min(capacity as usize)
    }
}

#[derive(Default, Serialize, Deserialize)]
pub struct HealthFleet {
    #[serde(deserialize_with = "decode_ambulance_depots")]
    depots: BTreeMap<BuildingID, AmbulanceDepot>,
    #[serde(skip)]
    due: BTreeSet<(Tick, BayKey)>,
    #[serde(skip)]
    by_road: BTreeMap<RoadID, BTreeSet<BuildingID>>,
    #[serde(skip)]
    roster_due: BTreeSet<(Tick, BuildingID)>,
    #[serde(skip)]
    trip_locations: BTreeMap<TripId, BayKey>,
    #[serde(skip)]
    handovers: BTreeSet<BayKey>,
    #[serde(skip)]
    searches: AmbulanceSearches,
    #[cfg(test)]
    #[serde(skip)]
    search_slice: Option<usize>,
    #[cfg(test)]
    #[serde(skip)]
    search_used: usize,
}

fn decode_ambulance_depots<'de, D: Deserializer<'de>>(
    d: D,
) -> Result<BTreeMap<BuildingID, AmbulanceDepot>, D::Error> {
    demand::decode_unique_map(d, DecodeLimits::current().buildings)
}

impl HealthFleet {
    pub(crate) fn encode(
        &self,
        sim: &Simulation,
        output: &mut impl std::io::Write,
    ) -> std::io::Result<()> {
        Bincode::encode_writer(self, &mut *output)?;
        let roster_progress: Vec<_> = self
            .depots
            .iter()
            .filter(|(_, depot)| depot.roster_cursor != 0)
            .map(|(&site, depot)| (site, depot.roster_cursor))
            .collect();
        let current = self.searches.graph == Some(sim.map().directed_route_revision());
        if !roster_progress.is_empty()
            || self.searches.commission_after.is_some()
            || current && (!self.searches.dispatch.is_empty() || !self.searches.journeys.is_empty())
        {
            let empty = AmbulanceSearches::default();
            let searches = if current { &self.searches } else { &empty };
            Bincode::encode_writer(
                &(
                    &searches.dispatch,
                    &searches.journeys,
                    self.searches.commission_after,
                ),
                &mut *output,
            )?;
        }
        // Append only active cursors so older snapshots and idle fleets
        // retain their original encoding.
        if !roster_progress.is_empty() {
            Bincode::encode_writer(&roster_progress, output)?;
        }
        Ok(())
    }

    pub(crate) fn decode(mut data: &[u8]) -> std::io::Result<Self> {
        let mut fleet: Self = Bincode::decode_bounded_prefix(&mut data)?;
        if !data.is_empty() {
            fleet.searches = Bincode::decode_bounded_prefix(&mut data)?;
        }
        if !data.is_empty() {
            let progress: Vec<(BuildingID, usize)> = Bincode::decode_bounded(data)?;
            let invalid =
                || std::io::Error::new(std::io::ErrorKind::InvalidData, "invalid roster progress");
            if progress.is_empty() || progress.len() > fleet.depots.len() {
                return Err(invalid());
            }
            for (site, cursor) in progress {
                let depot = fleet.depots.get_mut(&site).ok_or_else(invalid)?;
                if cursor == 0 || depot.roster_cursor != 0 {
                    return Err(invalid());
                }
                depot.roster_cursor = cursor;
            }
        }
        Ok(fleet)
    }

    pub fn is_commissioned(&self, site: BuildingID) -> bool {
        self.depots.contains_key(&site)
    }

    pub fn vehicle_owner(sim: &Simulation, vehicle: VehicleID) -> Option<(BuildingID, u8)> {
        let registry = sim.read::<ClaimRegistry>();
        let claims = registry.read().unwrap();
        let owner = claims.owner(ClaimKey::Vehicle(vehicle))?;
        (owner.fleet == ServiceKind::Health).then_some((owner.site, owner.bay))
    }

    /// Assigned staff in seat order, including any hires beyond the ambulance shifts.
    pub fn roster(&self, site: BuildingID) -> &[HumanID] {
        self.depots
            .get(&site)
            .map_or(&[], |depot| depot.roster.as_slice())
    }

    pub fn ambulances(
        &self,
        site: BuildingID,
    ) -> impl Iterator<Item = (u8, Option<VehicleID>, Option<&AmbulanceTrip>)> + '_ {
        self.depots.get(&site).into_iter().flat_map(|depot| {
            depot
                .bays
                .iter()
                .enumerate()
                .map(|(index, bay)| (index as u8, bay.vehicle, bay.trip.as_ref()))
        })
    }

    fn bay_mut(&mut self, (site, index): BayKey) -> &mut AmbulanceBay {
        &mut self.depots.get_mut(&site).unwrap().bays[usize::from(index)]
    }

    fn take_trip(&mut self, key: BayKey) -> Option<AmbulanceTrip> {
        let trip = self.bay_mut(key).trip.take()?;
        self.due.remove(&(trip.wake_at, key));
        self.trip_locations.remove(&TripId {
            site: key.0,
            serial: trip.serial,
        });
        self.handovers.remove(&key);
        Some(trip)
    }

    fn put_trip(&mut self, key: BayKey, trip: AmbulanceTrip) {
        self.due.insert((trip.wake_at, key));
        self.trip_locations.insert(
            TripId {
                site: key.0,
                serial: trip.serial,
            },
            key,
        );
        if trip.phase == ServiceTripPhase::Handover {
            self.handovers.insert(key);
        }
        self.bay_mut(key).trip = Some(trip);
    }

    fn rebuild_indexes(&mut self) {
        for (&site, depot) in &self.depots {
            self.by_road
                .entry(depot.bays[0].apron.road)
                .or_default()
                .insert(site);
            self.roster_due.insert((depot.roster_at, site));
            for (index, bay) in depot.bays.iter().enumerate() {
                if let Some(trip) = &bay.trip {
                    let key = (site, index as u8);
                    self.due.insert((trip.wake_at, key));
                    if trip.phase == ServiceTripPhase::Handover {
                        self.handovers.insert(key);
                    }
                    self.trip_locations.insert(
                        TripId {
                            site,
                            serial: trip.serial,
                        },
                        key,
                    );
                }
            }
        }
    }
}

fn ambulance_owner((site, bay): BayKey, serial: Option<u64>) -> ClaimOwner {
    ClaimOwner {
        fleet: ServiceKind::Health,
        site,
        bay,
        trip: serial.map(|serial| TripId { site, serial }),
        role: None,
    }
}

fn crew_key(owner: ClaimOwner, seat: usize, person: HumanID) -> (ClaimKey, ClaimOwner) {
    (
        ClaimKey::Person(person),
        ClaimOwner {
            role: Some(PersonRole::Crew { seat: seat as u8 }),
            ..owner
        },
    )
}

fn patient_key(owner: ClaimOwner, person: HumanID) -> (ClaimKey, ClaimOwner) {
    (
        ClaimKey::Person(person),
        ClaimOwner {
            role: Some(PersonRole::Patient),
            ..owner
        },
    )
}

fn curb_keys(apron: &FireApronPreview, owner: ClaimOwner) -> Vec<(ClaimKey, ClaimOwner)> {
    apron
        .parking_displacements
        .iter()
        .map(|&spot| (ClaimKey::Curb(spot), owner))
        .collect()
}

fn apron_key(apron: &FireApronPreview, owner: ClaimOwner) -> (RoadID, BuildingID, u8) {
    (apron.road, owner.site, owner.bay)
}

fn plan_ambulance_bays(
    sim: &Simulation,
    road: Option<RoadID>,
    door: Vec3,
    proposed_building: Option<OBB>,
    count: u32,
) -> Result<Vec<FireApronPreview>, AccessError> {
    let mut aprons = Vec::new();
    // Every bay reuses the clinic door, so their walking corridors are the
    // shared pedestrian approach of the frontage. Only the vehicle
    // envelopes and curb claims stay exclusive between bays.
    let mut envelopes = Vec::new();
    let mut approaches = Vec::new();
    for index in 0..count {
        let mut work = AccessBudget(access::APRON_WORK);
        let apron = access::check_service_bay(
            sim,
            road,
            door,
            proposed_building,
            access::ReservedBays {
                exclusive: &envelopes,
                shared: &approaches,
            },
            access::ServiceBayDoor::Building,
            count > 1 && index == 0,
            &mut work,
        )?;
        let [envelope, corridor] = apron.protected_footprints();
        envelopes.push(envelope);
        approaches.push(corridor);
        aprons.push(apron);
    }
    Ok(aprons)
}

/// Forecast the frontage a newly placed clinic can commission.
pub fn preview_new_clinic_frontages(
    sim: &Simulation,
    footprint: OBB,
    kind: BuildingKind,
    gen: BuildingGen,
    road: RoadID,
) -> Option<Vec<OBB>> {
    let spec = try_prototype(ServiceID::from(kind.as_goods_company()?))?.care?;
    let prepared = sim
        .map()
        .prepare_special_building(footprint, kind, gen, None, Some(road))
        .ok()?;
    let (road, door, footprint) = prepared.fire_frontage();
    let aprons = plan_ambulance_bays(sim, road, door, Some(footprint), spec.ambulance_bays).ok()?;
    Some(
        aprons
            .iter()
            .flat_map(FireApronPreview::protected_footprints)
            .collect(),
    )
}

/// Commission a new clinic or explicitly retrofit an existing clinic.
pub fn commission_ambulances(sim: &mut Simulation, site: BuildingID) -> Result<(), AccessError> {
    if sim.read::<HealthFleet>().is_commissioned(site) {
        return Err(AccessError::AlreadyCommissioned);
    }
    let (road, door, spec) = {
        let map = sim.map();
        let building = map
            .get(site)
            .filter(|_| map.is_open_site(site))
            .ok_or(AccessError::MissingStation)?;
        let (_, _, spec) = clinic_spec(building).ok_or(AccessError::MissingStation)?;
        (building.connected_road, building.door_pos, spec)
    };
    let aprons = plan_ambulance_bays(sim, road, door, None, spec.ambulance_bays)?;
    let mut geometry = Vec::new();
    let mut keys = Vec::new();
    for (index, apron) in aprons.iter().enumerate() {
        let owner = ambulance_owner((site, index as u8), None);
        geometry.extend(apron.frontage_claims(owner));
        keys.extend(curb_keys(apron, owner));
    }
    let road = aprons.first().ok_or(AccessError::MissingStation)?.road;
    sim.read::<ClaimRegistry>()
        .write()
        .unwrap()
        .try_claim_all(&keys, &geometry)
        .map_err(|_| AccessError::OccupiedCurb)?;
    let mut bays = Vec::new();
    for (index, apron) in aprons.into_iter().enumerate() {
        let bay = index as u8;
        let owner = ambulance_owner((site, bay), None);
        let vehicle = spawn_ambulance(sim, &apron, owner);
        sim.write::<ParkingManagement>().install_service_curb(
            ServiceCurbOwner::Bay { site, bay },
            &apron.parking_displacements,
        );
        sim.map_mut()
            .guard_service_frontage(apron_key(&apron, owner), apron.protected_footprints());
        bays.push(AmbulanceBay {
            apron,
            vehicle: Some(vehicle),
            trip: None,
        });
    }
    let now = elapsed_tick(sim);
    let roster = hired_workers(sim, site);
    let mut fleet = sim.write::<HealthFleet>();
    fleet.depots.insert(
        site,
        AmbulanceDepot {
            bays,
            next_serial: 0,
            roster_at: now,
            roster_cursor: 0,
            roster,
        },
    );
    fleet.roster_due.insert((now, site));
    fleet.by_road.entry(road).or_default().insert(site);
    if !sim.read::<Conditions>().ambulance_waiting.is_empty() {
        fleet.searches.commission_after = Some(None);
    }
    Ok(())
}

pub(crate) fn commission_new(sim: &mut Simulation, site: BuildingID) {
    if sim.map().get(site).and_then(clinic_spec).is_some() {
        let _ = commission_ambulances(sim, site);
    }
}

fn spawn_ambulance(sim: &mut Simulation, apron: &FireApronPreview, owner: ClaimOwner) -> VehicleID {
    let vehicle = crate::transportation::spawn_fire_truck(sim, apron.bay);
    sim.world.vehicles[vehicle].vehicle.tint = geom::Color::from_hex(0xf1_ee_e5);
    sim.read::<ClaimRegistry>()
        .write()
        .unwrap()
        .try_claim_all(&[(ClaimKey::Vehicle(vehicle), owner)], &[])
        .expect("new ambulance vehicle");
    vehicle
}

fn eligible_inside(sim: &Simulation, person: HumanID) -> Option<BuildingID> {
    let human = sim.get(person)?;
    let Location::Building(site) = human.location else {
        return None;
    };
    let driveways = sim.read::<crate::transportation::DrivewayTraffic>();
    if human.router.has_route_step()
        || !sim.map().is_open_site(site)
        || driveways.properties.has_search(person)
        || [human.router.selected_vehicle(), human.router.personal_car]
            .into_iter()
            .flatten()
            .any(|vehicle| driveways.properties.is_moving(vehicle))
    {
        return None;
    }
    sim.read::<BuildingInfos>()
        .get(site)
        .is_some_and(|info| {
            #[cfg(test)]
            tests::OCCUPANT_PROBES.set(tests::OCCUPANT_PROBES.get() + 1);
            info.inside.contains(&SoulID::Human(person))
        })
        .then_some(site)
}

fn stops_at(sim: &Simulation, site: BuildingID) -> Vec<AmbulanceStop> {
    let map = sim.map();
    let Some(building) = map.get(site).filter(|_| map.is_open_site(site)) else {
        return Vec::new();
    };
    kernel::road_stops(&map, building.connected_road, building.door_pos)
        .into_iter()
        .map(|anchor| AmbulanceStop { site, anchor })
        .collect()
}

fn valid_stop(sim: &Simulation, stop: AmbulanceStop) -> bool {
    stops_at(sim, stop.site).contains(&stop)
}

fn hired_workers(sim: &Simulation, site: BuildingID) -> Vec<HumanID> {
    let Some(SoulID::GoodsCompany(company)) = sim.read::<BuildingInfos>().owner(site) else {
        return Vec::new();
    };
    let Some(company) = sim.get(company) else {
        return Vec::new();
    };
    let mut workers: Vec<_> = company
        .workers
        .0
        .iter()
        .copied()
        .filter(|&person| {
            sim.get(person)
                .and_then(|human| human.work.as_ref())
                .is_some_and(|work| work.workplace == site)
        })
        .collect();
    workers.sort_unstable();
    workers.dedup();
    workers
}

pub(crate) fn set_ambulance_worker(
    resources: &Resources,
    site: BuildingID,
    person: HumanID,
    hired: bool,
) {
    let mut fleet = resources.write::<HealthFleet>();
    let Some(depot) = fleet.depots.get_mut(&site) else {
        return;
    };
    // A changed seat shifts the assignments of every worker that follows it.
    match (depot.roster.binary_search(&person), hired) {
        (Err(index), true) => {
            depot.roster.insert(index, person);
            depot.roster_cursor = depot.roster_cursor.min(index);
        }
        (Ok(index), false) => {
            depot.roster.remove(index);
            depot.roster_cursor = depot.roster_cursor.min(index);
        }
        _ => {}
    }
}

pub(crate) fn clear_ambulance_roster(sim: &Simulation, site: BuildingID) {
    if let Some(depot) = sim.write::<HealthFleet>().depots.get_mut(&site) {
        depot.roster.clear();
        depot.roster_cursor = 0;
    }
}

fn refresh_ambulance_rosters(sim: &mut Simulation, now: Tick, allowance: usize) {
    // Each clinic visit gets its own worker slice within the per-tick clinic quota.
    let budget = sim
        .read::<HealthFleet>()
        .depots
        .len()
        .div_ceil(TICKS_PER_MINUTE as usize);
    for _ in 0..budget {
        let due = sim.read::<HealthFleet>().roster_due.first().copied();
        let Some((wake, site)) = due.filter(|(wake, _)| *wake <= now) else {
            break;
        };
        let cursor = clinic_at(sim, site).map_or(0, |(_, _, spec)| {
            refresh_ambulance_roster(sim, site, spec, &mut AccessBudget(allowance))
        });
        let next = if cursor == 0 {
            deadline(now, TICKS_PER_MINUTE)
        } else {
            deadline(now, 1)
        };
        let mut fleet = sim.write::<HealthFleet>();
        fleet.roster_due.remove(&(wake, site));
        fleet.roster_due.insert((next, site));
        let depot = fleet.depots.get_mut(&site).unwrap();
        depot.roster_at = next;
        depot.roster_cursor = cursor;
    }
}

fn refresh_ambulance_roster(
    sim: &mut Simulation,
    site: BuildingID,
    spec: CareServiceSpec,
    work: &mut AccessBudget,
) -> usize {
    let start = sim.read::<HealthFleet>().depots[&site].roster_cursor;
    if start == 0 {
        let empty: Vec<_> = sim.read::<HealthFleet>().depots[&site]
            .bays
            .iter()
            .enumerate()
            .filter(|(_, bay)| bay.vehicle.is_none())
            .map(|(index, bay)| (index as u8, bay.apron.clone()))
            .collect();
        for (index, apron) in empty {
            let key = (site, index);
            let vehicle = spawn_ambulance(sim, &apron, ambulance_owner(key, None));
            sim.write::<HealthFleet>().bay_mut(key).vehicle = Some(vehicle);
        }
    }
    let (world, resources) = sim.world_res();
    let fleet = resources.read::<HealthFleet>();
    let depot = &fleet.depots[&site];
    let seats_per_shift = (spec.ambulance_bays * spec.crew_per_trip) as usize;
    let filled = depot.filled_seats(spec);
    let count = (filled - start).min(work.0);
    work.charge(count).expect("roster slice fits its allowance");
    let end = start + count;
    for (offset, &person) in depot.roster[start..end].iter().enumerate() {
        let shift = ((start + offset) / seats_per_shift) as u64;
        let shifts = u64::from(spec.shift_count);
        let interval = prototypes::RecTimeInterval::new_daysec(
            (86400 * shift / shifts) as i32,
            (86400 * (shift + 1) / shifts) as i32,
        );
        #[cfg(test)]
        tests::REFRESH_PROBES.set(tests::REFRESH_PROBES.get() + 1);
        world.edit_human(person, |human| {
            human.work.as_mut().unwrap().work_inter = interval
        });
    }
    if end == filled {
        0
    } else {
        end
    }
}

/// The first workers fill the first shift. Each bay has its own fixed seats.
fn on_shift_crew(
    roster: &[HumanID],
    spec: CareServiceSpec,
    bay: u8,
    daytime: prototypes::DayTime,
) -> Option<&[HumanID]> {
    let seconds = daytime.daysec() as u64;
    let shift = ((seconds + 1) * u64::from(spec.shift_count) - 1) / (24 * 3600);
    let offset =
        (shift * u64::from(spec.ambulance_bays) + u64::from(bay)) * u64::from(spec.crew_per_trip);
    roster.get(offset as usize..(offset + u64::from(spec.crew_per_trip)) as usize)
}

fn available_crew(
    sim: &Simulation,
    roster: &[HumanID],
    site: BuildingID,
    spec: CareServiceSpec,
    bay: u8,
    work: &mut AccessBudget,
) -> Result<Option<Vec<Option<HumanID>>>, AccessError> {
    let daytime = sim.read::<prototypes::GameTime>().daytime;
    let Some(crew) = on_shift_crew(roster, spec, bay, daytime) else {
        return Ok(None);
    };
    work.charge(crew.len())?;
    let registry = sim.read::<ClaimRegistry>();
    let claims = registry.read().unwrap();
    let cases = sim.read::<Conditions>();
    Ok(crew
        .iter()
        .map(|&person| {
            #[cfg(test)]
            tests::CREW_PROBES.set(tests::CREW_PROBES.get() + 1);
            (eligible_inside(sim, person) == Some(site)
                && !cases.is_sick(person)
                && !claims.deployed(person)
                && sim.world.humans[person]
                    .work
                    .as_ref()
                    .is_some_and(|work| work.workplace == site))
            .then_some(Some(person))
        })
        .collect())
}

/// Count each live ambulance with its own complete on-shift crew. Unlike
/// dispatch, include committed workers even when they are away on a call.
pub(crate) fn telemetry_crews_complete(sim: &Simulation, clinic: BuildingID) -> u16 {
    let Ok(fleet) = sim.resources.try_read::<HealthFleet>() else {
        return 0;
    };
    let Some(depot) = fleet.depots.get(&clinic) else {
        return 0;
    };
    let Some((_, _, spec)) = clinic_at(sim, clinic) else {
        return 0;
    };
    let daytime = sim.read::<prototypes::GameTime>().daytime;
    let cases = sim.read::<Conditions>();
    let on_duty = |&person: &HumanID| {
        !cases.is_sick(person)
            && sim
                .get(person)
                .and_then(|human| human.work.as_ref())
                .is_some_and(|work| work.workplace == clinic)
    };
    depot
        .bays
        .iter()
        .enumerate()
        .filter(|(index, bay)| {
            bay.vehicle
                .is_some_and(|vehicle| sim.get(vehicle).is_some())
                && on_shift_crew(&depot.roster, spec, *index as u8, daytime)
                    .is_some_and(|crew| crew.iter().all(on_duty))
        })
        .count() as u16
}

type RoutePath = Vec<crate::map::Traversable>;
type Delivery = (u64, BedRef, AmbulanceStop, RoutePath);
type DispatchRank = (u64, BayKey, crate::map::LaneID);

/// Keep the result while retiring search nodes under the same allowance.
#[derive(Serialize, Deserialize)]
struct RouteProbe {
    search: access::DriveSearch,
    result: Option<Option<(u64, RoutePath)>>,
}

impl RouteProbe {
    fn new(from: DirectedLaneAnchor, to: DirectedLaneAnchor) -> Self {
        Self {
            search: access::DriveSearch::new(from, to),
            result: None,
        }
    }

    fn advance(
        &mut self,
        map: &crate::map::Map,
        work: &mut AccessBudget,
    ) -> Result<(u64, RoutePath), AccessError> {
        if self.result.is_none() {
            self.result = Some(match self.search.advance(map, work) {
                Ok(found) => Some(found),
                Err(AccessError::WorkLimit) => return Err(AccessError::WorkLimit),
                Err(_) => None,
            });
        }
        while self.search.has_cleanup() {
            work.charge(1)?;
            self.search.discard_one();
        }
        self.result
            .take()
            .flatten()
            .ok_or(AccessError::NoReturnLoop)
    }

    fn valid(&self, map: &crate::map::Map) -> bool {
        self.search.valid_on(map)
            && self
                .result
                .as_ref()
                .and_then(Option::as_ref)
                .is_none_or(|(_, path)| valid_path(map, path))
    }
}

/// A route can yield in both the forward and return checks. Keep the forward
/// path until the return is proved, then use it directly for the driving leg.
#[derive(Serialize, Deserialize)]
struct StopRoute {
    stop: AmbulanceStop,
    drive: RouteProbe,
    returning: Option<(u64, RoutePath)>,
}

impl StopRoute {
    fn new(from: DirectedLaneAnchor, stop: AmbulanceStop) -> Self {
        Self {
            stop,
            drive: RouteProbe::new(from, stop.anchor),
            returning: None,
        }
    }

    fn advance(
        &mut self,
        map: &crate::map::Map,
        home: DirectedLaneAnchor,
        work: &mut AccessBudget,
    ) -> Result<(u64, RoutePath), AccessError> {
        if self.returning.is_none() {
            self.returning = Some(self.drive.advance(map, work)?);
            self.drive = RouteProbe::new(self.stop.anchor, home);
        }
        self.drive.advance(map, work)?;
        Ok(self.returning.take().unwrap())
    }

    fn valid(&self, map: &crate::map::Map) -> bool {
        self.drive.valid(map)
            && self
                .returning
                .as_ref()
                .is_none_or(|(_, route)| valid_path(map, route))
    }
}

fn valid_path(map: &crate::map::Map, path: &[crate::map::Traversable]) -> bool {
    path.len() <= access::MAX_FIRE_ROUTE && path.iter().all(|leg| leg.raw_points(map).is_some())
}

#[derive(Default, Serialize, Deserialize)]
struct ClinicSearch {
    free_stop: bool,
    after: Option<BuildingID>,
    lane_after: Option<crate::map::LaneID>,
    route: Option<StopRoute>,
    best: Option<Delivery>,
}

impl ClinicSearch {
    fn advance(
        &mut self,
        sim: &Simulation,
        from: DirectedLaneAnchor,
        origin: geom::Vec3,
        home: DirectedLaneAnchor,
        reserved: Option<BedRef>,
        work: &mut AccessBudget,
    ) -> Result<Option<Delivery>, AccessError> {
        loop {
            if let Some(route) = &mut self.route {
                match route.advance(&sim.map(), home, work) {
                    Err(AccessError::WorkLimit) => return Err(AccessError::WorkLimit),
                    Err(_) => {}
                    Ok((score, path)) => {
                        let stop = route.stop;
                        let bed = reserved.or_else(|| self.vacant(sim, stop.site, origin));
                        if let Some(bed) = bed {
                            let rank = (score, bed, stop.anchor.lane);
                            if self.best.as_ref().is_none_or(|(score, bed, stop, _)| {
                                rank < (*score, *bed, stop.anchor.lane)
                            }) {
                                self.best = Some((score, bed, stop, path));
                            }
                        }
                    }
                }
                self.route = None;
            }

            // A selected site stays current until all its frontage lanes have
            // been considered. Advancing either cursor costs a unit.
            work.charge(1)?;
            if let Some(site) = self.after.filter(|_| self.lane_after.is_some()) {
                let next = next_stop(sim, site, self.lane_after);
                self.lane_after = next.map(|stop| stop.anchor.lane);
                if let Some(stop) = next {
                    self.route = Some(StopRoute::new(from, stop));
                }
                continue;
            }

            let next = match reserved {
                Some(bed) => self.after.is_none().then_some(bed.clinic),
                None => sim
                    .read::<ServiceDemand>()
                    .next_clinic(origin.xy(), self.after),
            };
            let Some(site) = next else {
                return Ok(self.best.take());
            };
            self.after = Some(site);
            if reserved.is_none() && self.vacant(sim, site, origin).is_none() {
                continue;
            }
            // The null lane is a cursor before the first real lane.
            self.lane_after = Some(crate::map::LaneID::null());
        }
    }

    fn vacant(&self, sim: &Simulation, site: BuildingID, origin: geom::Vec3) -> Option<BedRef> {
        if self.free_stop && stop_busy(sim, site) {
            return None;
        }
        vacant_bed(sim, site, origin)
    }

    fn valid(&self, map: &crate::map::Map) -> bool {
        self.route.as_ref().is_none_or(|route| route.valid(map))
            && self
                .best
                .as_ref()
                .is_none_or(|(_, _, _, path)| valid_path(map, path))
    }
}

fn vacant_bed(sim: &Simulation, site: BuildingID, origin: geom::Vec3) -> Option<BedRef> {
    let spec = in_catchment(sim, site, origin)?;
    sim.read::<Conditions>().available_bed(site, spec)
}

fn next_stop(
    sim: &Simulation,
    site: BuildingID,
    after: Option<crate::map::LaneID>,
) -> Option<AmbulanceStop> {
    stops_at(sim, site)
        .into_iter()
        .filter(|stop| after.is_none_or(|lane| lane.is_null() || stop.anchor.lane > lane))
        .min_by_key(|stop| stop.anchor.lane)
}

#[derive(Serialize, Deserialize)]
struct PickupSearch {
    departure: DirectedLaneAnchor,
    home: DirectedLaneAnchor,
    lane_after: Option<crate::map::LaneID>,
    route: Option<StopRoute>,
    clinics: Option<(u64, AmbulanceStop, ClinicSearch)>,
}

#[derive(Serialize, Deserialize)]
struct DispatchSearch {
    pickup_site: BuildingID,
    after: Option<BuildingID>,
    bay: usize,
    pickup: Option<PickupSearch>,
    best: Option<(DispatchRank, AmbulanceStop, BedRef)>,
}

struct DispatchPlan {
    key: BayKey,
    vehicle: VehicleID,
    crew: Vec<Option<HumanID>>,
    sweep: SweepClaim,
    serial: u64,
    pickup: AmbulanceStop,
    bed: BedRef,
}

impl DispatchSearch {
    fn new(pickup_site: BuildingID) -> Self {
        Self {
            pickup_site,
            after: None,
            bay: 0,
            pickup: None,
            best: None,
        }
    }

    fn advance(
        &mut self,
        sim: &Simulation,
        origin: geom::Vec3,
        work: &mut AccessBudget,
    ) -> Result<Option<DispatchPlan>, AccessError> {
        loop {
            if let Some(pickup) = &mut self.pickup {
                let key = (self.after.unwrap(), (self.bay - 1) as u8);
                if let Some((score, stop, search)) = &mut pickup.clinics {
                    if let Some((_, bed, _, _)) =
                        search.advance(sim, stop.anchor, origin, pickup.home, None, work)?
                    {
                        self.best = Some(((*score, key, stop.anchor.lane), *stop, bed));
                    }
                    pickup.clinics = None;
                }
                if let Some(route) = &mut pickup.route {
                    match route.advance(&sim.map(), pickup.home, work) {
                        Err(AccessError::WorkLimit) => return Err(AccessError::WorkLimit),
                        Err(_) => {}
                        Ok((score, _)) => {
                            let stop = route.stop;
                            let rank = (score, key, stop.anchor.lane);
                            if self.best.as_ref().is_none_or(|(best, ..)| rank < *best) {
                                pickup.clinics = Some((score, stop, ClinicSearch::default()));
                            }
                        }
                    }
                    pickup.route = None;
                    if pickup.clinics.is_some() {
                        continue;
                    }
                }

                work.charge(1)?;
                if let Some(stop) = next_stop(sim, self.pickup_site, pickup.lane_after) {
                    pickup.lane_after = Some(stop.anchor.lane);
                    pickup.route = Some(StopRoute::new(pickup.departure, stop));
                    continue;
                }
                self.pickup = None;
            }

            work.charge(1)?;
            let fleet = sim.read::<HealthFleet>();
            if let Some((site, depot, bay)) = self.after.and_then(|site| {
                let depot = fleet.depots.get(&site)?;
                Some((site, depot, depot.bays.get(self.bay)?))
            }) {
                let index = self.bay as u8;
                if let Some(vehicle) = bay.vehicle.filter(|_| bay.trip.is_none()) {
                    if let Some(spec) = in_catchment(sim, site, origin) {
                        let sweep = SweepClaim::new(bay.apron.departure_sweep, None);
                        if available_crew(sim, &depot.roster, site, spec, index, work)?.is_some()
                            && kernel::sweep_clear(sim, vehicle, &sweep, [None; 0], false)
                            && depot.next_serial < u64::MAX
                        {
                            self.pickup = Some(PickupSearch {
                                departure: bay.apron.departure,
                                home: bay.apron.arrival,
                                lane_after: None,
                                route: None,
                                clinics: None,
                            });
                        }
                    }
                }
                self.bay += 1;
                continue;
            }
            let Some(site) = sim
                .read::<ServiceDemand>()
                .next_clinic(origin.xy(), self.after)
            else {
                // Keep the winning rank for the next slice if preflight yields.
                return self.plan(sim, origin, &fleet, work);
            };
            self.after = Some(site);
            self.bay = 0;
        }
    }

    fn plan(
        &self,
        sim: &Simulation,
        origin: geom::Vec3,
        fleet: &HealthFleet,
        work: &mut AccessBudget,
    ) -> Result<Option<DispatchPlan>, AccessError> {
        let Some(((_, key, _), pickup, bed)) = self.best else {
            return Ok(None);
        };
        if !valid_stop(sim, pickup) || vacant_bed(sim, bed.clinic, origin) != Some(bed) {
            return Ok(None);
        }
        let bay = (|| {
            let depot = fleet.depots.get(&key.0)?;
            let bay = depot.bays.get(usize::from(key.1))?;
            let vehicle = bay.vehicle.filter(|_| bay.trip.is_none())?;
            let spec = in_catchment(sim, key.0, origin)?;
            let sweep = SweepClaim::new(bay.apron.departure_sweep, None);
            Some((
                depot,
                vehicle,
                spec,
                sweep,
                depot.next_serial.checked_add(1)?,
            ))
        })();
        let Some((depot, vehicle, spec, sweep, serial)) = bay else {
            return Ok(None);
        };
        let Some(crew) = available_crew(sim, &depot.roster, key.0, spec, key.1, work)? else {
            return Ok(None);
        };
        Ok(
            kernel::sweep_clear(sim, vehicle, &sweep, [None; 0], false).then_some(DispatchPlan {
                key,
                vehicle,
                crew,
                sweep,
                serial,
                pickup,
                bed,
            }),
        )
    }

    fn valid(&self, map: &crate::map::Map) -> bool {
        self.bay <= 256
            && self.pickup.as_ref().is_none_or(|pickup| {
                self.after.is_some()
                    && self.bay != 0
                    && pickup.route.as_ref().is_none_or(|route| route.valid(map))
                    && pickup
                        .clinics
                        .as_ref()
                        .is_none_or(|(_, _, clinics)| clinics.valid(map))
            })
    }
}

#[derive(Serialize, Deserialize)]
enum JourneySearch {
    Drive(RouteProbe),
    Clinic {
        from: DirectedLaneAnchor,
        reserved: Option<BedRef>,
        search: ClinicSearch,
    },
}

impl JourneySearch {
    fn matches_phase(&self, trip: &AmbulanceTrip) -> bool {
        match self {
            Self::Drive(_) => matches!(
                trip.phase,
                ServiceTripPhase::Merging | ServiceTripPhase::Returning
            ),
            Self::Clinic { .. } => trip.phase == ServiceTripPhase::Unloading,
        }
    }

    fn valid(&self, map: &crate::map::Map) -> bool {
        match self {
            Self::Drive(probe) => probe.valid(map),
            Self::Clinic { from, search, .. } => {
                kernel::anchor_position(map, *from).is_some() && search.valid(map)
            }
        }
    }
}

type DispatchSearches = BTreeMap<HumanID, DispatchSearch>;
type JourneySearches = BTreeMap<BayKey, JourneySearch>;

#[derive(Default)]
struct RetiredSearches {
    generations: VecDeque<(DispatchSearches, JourneySearches)>,
    routes: VecDeque<access::DriveSearch>,
}

impl RetiredSearches {
    fn dispatch(&mut self, search: Option<DispatchSearch>) {
        if let Some(pickup) = search.and_then(|search| search.pickup) {
            let route = pickup
                .route
                .or_else(|| pickup.clinics.and_then(|(_, _, clinic)| clinic.route));
            self.route(route.map(|route| route.drive));
        }
    }

    fn journey(&mut self, search: Option<JourneySearch>) {
        self.route(search.and_then(|search| match search {
            JourneySearch::Drive(probe) => Some(probe),
            JourneySearch::Clinic { search, .. } => search.route.map(|route| route.drive),
        }));
    }

    fn route(&mut self, probe: Option<RouteProbe>) {
        if let Some(probe) = probe.filter(|probe| probe.search.has_cleanup()) {
            self.routes.push_back(probe.search);
        }
    }

    fn clean(&mut self, budget: usize) {
        for _ in 0..budget {
            if let Some(route) = self.routes.front_mut() {
                if !route.discard_one() {
                    self.routes.pop_front();
                }
            } else if let Some((dispatch, journeys)) = self.generations.front_mut() {
                if let Some((_, search)) = dispatch.pop_first() {
                    self.dispatch(Some(search));
                } else if let Some((_, search)) = journeys.pop_first() {
                    self.journey(Some(search));
                } else {
                    self.generations.pop_front();
                }
            } else {
                break;
            }
        }
    }
}

#[derive(Default, Serialize, Deserialize)]
struct AmbulanceSearches {
    #[serde(skip)]
    graph: Option<(u64, u64)>,
    #[serde(deserialize_with = "decode_dispatch_searches")]
    dispatch: DispatchSearches,
    #[serde(deserialize_with = "decode_journey_searches")]
    journeys: JourneySearches,
    commission_after: Option<Option<HumanID>>,
    #[serde(skip)]
    retired: RetiredSearches,
}

fn decode_dispatch_searches<'de, D: Deserializer<'de>>(d: D) -> Result<DispatchSearches, D::Error> {
    demand::decode_unique_map(d, DecodeLimits::current().humans)
}

fn decode_journey_searches<'de, D: Deserializer<'de>>(d: D) -> Result<JourneySearches, D::Error> {
    demand::decode_unique_map(d, DecodeLimits::current().buildings.saturating_mul(256))
}

impl AmbulanceSearches {
    fn sync_graph(&mut self, map: &crate::map::Map) {
        let revision = map.directed_route_revision();
        if self.graph != Some(revision) {
            self.graph = Some(revision);
            if !self.dispatch.is_empty() || !self.journeys.is_empty() {
                self.retired.generations.push_back((
                    std::mem::take(&mut self.dispatch),
                    std::mem::take(&mut self.journeys),
                ));
            }
        }
    }

    fn remove_dispatch(&mut self, person: HumanID) {
        self.retired.dispatch(self.dispatch.remove(&person));
    }

    fn remove_journey(&mut self, key: BayKey) {
        self.retired.journey(self.journeys.remove(&key));
    }
}

fn dispatch(
    sim: &mut Simulation,
    person: HumanID,
    now: Tick,
    work: &mut AccessBudget,
) -> Result<bool, AccessError> {
    let Some(site) = eligible_inside(sim, person).filter(|&site| !stop_busy(sim, site)) else {
        sim.write::<HealthFleet>().searches.remove_dispatch(person);
        return Ok(false);
    };
    let origin = sim.map().get(site).unwrap().door_pos;
    let mut search = {
        let mut fleet = sim.write::<HealthFleet>();
        match fleet.searches.dispatch.remove(&person) {
            Some(search) if search.pickup_site == site => search,
            previous => {
                fleet.searches.retired.dispatch(previous);
                DispatchSearch::new(site)
            }
        }
    };
    let plan = match search.advance(sim, origin, work) {
        Ok(choice) => choice,
        Err(error) => {
            sim.write::<HealthFleet>()
                .searches
                .dispatch
                .insert(person, search);
            return Err(error);
        }
    };
    let Some(DispatchPlan {
        key,
        vehicle,
        crew,
        sweep,
        serial,
        pickup,
        bed,
    }) = plan
    else {
        return Ok(false);
    };
    let owner = ambulance_owner(key, Some(serial));
    let idle = ambulance_owner(key, None);
    let mut keys = vec![
        (ClaimKey::Vehicle(vehicle), owner),
        (ClaimKey::Stop(site), owner),
    ];
    keys.extend(
        crew.iter()
            .enumerate()
            .map(|(seat, person)| crew_key(owner, seat, person.unwrap())),
    );
    if Conditions::try_assign(
        sim,
        person,
        owner.trip.unwrap(),
        bed,
        &keys,
        &[GeoClaim::Sweep {
            vehicle,
            claim: sweep,
        }],
        Some((vehicle, idle)),
    )
    .is_err()
    {
        return Ok(false);
    }
    for worker in crew.iter().flatten().copied() {
        kernel::board_from_building(sim, key.0, vehicle, worker);
    }
    let mut fleet = sim.write::<HealthFleet>();
    let depot = fleet.depots.get_mut(&key.0).unwrap();
    depot.next_serial = serial;
    sim.map_mut()
        .active_service_frontages
        .insert(apron_key(&depot.bays[usize::from(key.1)].apron, owner));
    fleet.put_trip(
        key,
        AmbulanceTrip {
            serial,
            patient: Some(person),
            crew,
            phase: ServiceTripPhase::Boarding,
            stop: Some(pickup),
            returning_routed: false,
            wake_at: deadline(now, 1),
            timeout: deadline(now, MOVEMENT_TIMEOUT),
        },
    );
    Ok(true)
}

fn release_keys(sim: &Simulation, keys: Vec<(ClaimKey, ClaimOwner)>) {
    sim.read::<ClaimRegistry>()
        .write()
        .unwrap()
        .release_all(ClaimTicket::keys(keys));
}

fn release_stop(sim: &Simulation, trip: &mut AmbulanceTrip, owner: ClaimOwner) {
    if let Some(stop) = trip.stop.take() {
        release_keys(sim, vec![(ClaimKey::Stop(stop.site), owner)]);
    }
}

fn patient_status(sim: &Simulation, trip: &AmbulanceTrip) -> Option<(HumanID, CaseStatus)> {
    let person = trip.patient?;
    Some((person, sim.read::<Conditions>().case(person)?.status))
}

fn owned_bed(sim: &Simulation, person: HumanID, bed: BedRef) -> bool {
    valid_bed(sim, bed)
        && sim.read::<Conditions>().bed_owner(bed) == Some(person)
        && sim
            .read::<ClaimRegistry>()
            .read()
            .unwrap()
            .owner(bed.claim().0)
            == Some(&bed.claim().1)
}

fn board_patient(
    sim: &mut Simulation,
    vehicle: VehicleID,
    trip: &AmbulanceTrip,
    owner: ClaimOwner,
) -> bool {
    let Some(patient) = trip.patient else {
        return false;
    };
    let Some(mut case) = sim.read::<Conditions>().case(patient).copied() else {
        return false;
    };
    let CaseStatus::Assigned { bed, trip: id } = case.status else {
        return false;
    };
    let Some(stop) = trip.stop else { return false };
    if owner.trip != Some(id)
        || eligible_inside(sim, patient) != Some(stop.site)
        || !valid_stop(sim, stop)
        || !owned_bed(sim, patient, bed)
    {
        return false;
    }
    if sim
        .read::<ClaimRegistry>()
        .write()
        .unwrap()
        .try_claim_all(&[patient_key(owner, patient)], &[])
        .is_err()
    {
        return false;
    }
    kernel::board_from_building(sim, stop.site, vehicle, patient);
    case.status = CaseStatus::Boarded { trip: id, bed };
    sim.write::<Conditions>().write_case(patient, case);
    true
}

fn handover_arrived(sim: &Simulation, vehicle: VehicleID, stop: AmbulanceStop) -> bool {
    valid_stop(sim, stop) && kernel::arrived(sim, vehicle, stop.anchor)
}

fn unload_patient(
    sim: &mut Simulation,
    vehicle: VehicleID,
    trip: &mut AmbulanceTrip,
    owner: ClaimOwner,
    now: Tick,
) -> bool {
    let Some(patient) = trip.patient else {
        return false;
    };
    let Some(case) = sim.read::<Conditions>().case(patient).copied() else {
        return false;
    };
    let CaseStatus::Boarded { bed, trip: id } = case.status else {
        return false;
    };
    let Some((_, _, spec)) = clinic_at(sim, bed.clinic) else {
        return false;
    };
    if owner.trip != Some(id)
        || !owned_bed(sim, patient, bed)
        || !trip
            .stop
            .is_some_and(|stop| stop.site == bed.clinic && handover_arrived(sim, vehicle, stop))
        || sim.world.humans[patient].location != Location::Vehicle(vehicle)
    {
        return false;
    }
    kernel::enter_building(sim, bed.clinic, patient);
    {
        let mut cases = sim.write::<Conditions>();
        cases.admit(patient, case, bed, spec, now);
        cases.streams.transports_completed += 1;
    }
    release_keys(sim, vec![patient_key(owner, patient)]);
    trip.patient = None;
    true
}

fn abort_transport(sim: &Simulation, trip: &mut AmbulanceTrip, owner: ClaimOwner) {
    release_stop(sim, trip, owner);
    let Some((person, status)) = patient_status(sim, trip) else {
        trip.patient = None;
        return;
    };
    match status {
        CaseStatus::Boarded { trip: id, .. } => {
            let mut cases = sim.write::<Conditions>();
            let mut case = cases.cases[&person];
            cases.release_bed(sim, person, status);
            case.status = CaseStatus::ReturningAboard { trip: id };
            cases.write_case(person, case);
        }
        CaseStatus::Assigned { trip: id, .. } => {
            Conditions::requeue(sim, person, id);
            trip.patient = None;
        }
        _ => {}
    }
}

fn start_return(sim: &Simulation, trip: &mut AmbulanceTrip, owner: ClaimOwner, now: Tick) {
    abort_transport(sim, trip, owner);
    if !matches!(
        trip.phase,
        ServiceTripPhase::Merging | ServiceTripPhase::Returning | ServiceTripPhase::Docking
    ) {
        trip.returning_routed = false;
        trip.set_phase(ServiceTripPhase::Returning, now, MOVEMENT_TIMEOUT);
    }
}

fn stop_busy(sim: &Simulation, site: BuildingID) -> bool {
    sim.read::<ClaimRegistry>()
        .read()
        .unwrap()
        .owner(ClaimKey::Stop(site))
        .is_some()
}

fn queue_delivery(sim: &Simulation, trip: &mut AmbulanceTrip, owner: ClaimOwner, now: Tick) {
    release_stop(sim, trip, owner);
    let reserved = patient_status(sim, trip).is_some_and(|(patient, status)| {
        status.bed().is_some_and(|bed| {
            owned_bed(sim, patient, bed) && !stops_at(sim, bed.clinic).is_empty()
        })
    });
    let duration = if reserved {
        MOVEMENT_TIMEOUT
    } else {
        abort_transport(sim, trip, owner);
        UNLOAD_TIMEOUT
    };
    trip.set_phase(ServiceTripPhase::Unloading, now, duration);
}

fn stopped_anchor(sim: &mut Simulation, vehicle: VehicleID) -> Option<DirectedLaneAnchor> {
    let entity = &sim.world.vehicles[vehicle];
    let anchor = kernel::vehicle_anchor(&sim.map(), entity)?;
    if !entity
        .it
        .has_ended(sim.read::<prototypes::GameTime>().timestamp)
    {
        // Brake on the lane. If we are in a turn, vehicle_anchor waits for the
        // next lane so the truck can clear junction admission first.
        sim.world.vehicles[vehicle].it = Itinerary::NONE;
    }
    (sim.world.vehicles[vehicle].speed.0 < 0.2).then_some(anchor)
}

fn drive_leg(
    sim: &Simulation,
    from: DirectedLaneAnchor,
    to: DirectedLaneAnchor,
    search: &mut Option<JourneySearch>,
    work: &mut AccessBudget,
) -> Result<Option<Itinerary>, AccessError> {
    if !matches!(search, Some(JourneySearch::Drive(drive)) if drive.search.matches(from, to)) {
        work.charge(1)?;
        sim.write::<HealthFleet>()
            .searches
            .retired
            .journey(search.take());
        *search = Some(JourneySearch::Drive(RouteProbe::new(from, to)));
    }
    let Some(JourneySearch::Drive(drive)) = search else {
        unreachable!()
    };
    let map = sim.map();
    let result = drive.advance(&map, work);
    if result
        .as_ref()
        .is_err_and(|error| *error == AccessError::WorkLimit)
    {
        return Err(AccessError::WorkLimit);
    }
    *search = None;
    Ok(result
        .ok()
        .and_then(|(_, path)| Itinerary::service_drive(&map, from, to, path)))
}

fn advance_delivery(
    sim: &mut Simulation,
    vehicle: VehicleID,
    trip: &mut AmbulanceTrip,
    owner: ClaimOwner,
    home: DirectedLaneAnchor,
    now: Tick,
    search: &mut Option<JourneySearch>,
    work: &mut AccessBudget,
) {
    let Some((patient, status)) = patient_status(sim, trip) else {
        start_return(sim, trip, owner, now);
        return;
    };
    let mut reserved = status.bed();
    if reserved.is_some_and(|bed| !owned_bed(sim, patient, bed)) {
        abort_transport(sim, trip, owner);
        sim.write::<HealthFleet>()
            .searches
            .retired
            .journey(search.take());
        reserved = None;
        trip.timeout = deadline(now, UNLOAD_TIMEOUT);
    }
    let retry = |trip: &mut AmbulanceTrip| {
        trip.wake_at = deadline(now, TICKS_PER_MINUTE / 60).min(trip.timeout);
    };
    if reserved.is_some_and(|bed| stop_busy(sim, bed.clinic)) {
        // The current stop owner controls this wait. Its departure or loss
        // releases the stop; the queued patient retains the treatment slot.
        trip.timeout = deadline(now, MOVEMENT_TIMEOUT);
        retry(trip);
        return;
    }
    if now >= trip.timeout {
        start_return(sim, trip, owner, now);
        return;
    }
    let Some(from) = stopped_anchor(sim, vehicle) else {
        return;
    };
    if !matches!(search, Some(JourneySearch::Clinic { from: start, reserved: bed, .. })
        if *start == from && *bed == reserved)
    {
        if work.charge(1).is_err() {
            return;
        }
        sim.write::<HealthFleet>()
            .searches
            .retired
            .journey(search.take());
        *search = Some(JourneySearch::Clinic {
            from,
            reserved,
            search: ClinicSearch {
                free_stop: true,
                ..ClinicSearch::default()
            },
        });
    }
    let Some(JourneySearch::Clinic { search: clinic, .. }) = search else {
        unreachable!()
    };
    let origin = sim.world.vehicles[vehicle].trans.pos;
    let offer = match clinic.advance(sim, from, origin, home, reserved, work) {
        Ok(offer) => offer,
        Err(AccessError::WorkLimit) => return,
        Err(_) => unreachable!(),
    };
    *search = None;
    let Some((_, bed, stop, path)) = offer.filter(|(_, bed, stop, _)| {
        valid_stop(sim, *stop)
            && (reserved.is_some() || vacant_bed(sim, bed.clinic, origin) == Some(*bed))
    }) else {
        if reserved.is_some() {
            abort_transport(sim, trip, owner);
            trip.timeout = deadline(now, UNLOAD_TIMEOUT);
        }
        retry(trip);
        return;
    };
    let Some(itinerary) = Itinerary::service_drive(&sim.map(), from, stop.anchor, path) else {
        retry(trip);
        return;
    };
    let mut keys = vec![(ClaimKey::Stop(stop.site), owner)];
    if reserved.is_none() {
        keys.push(bed.claim());
    }
    if sim
        .read::<ClaimRegistry>()
        .write()
        .unwrap()
        .try_claim_all(&keys, &[])
        .is_err()
    {
        retry(trip);
        return;
    }
    if reserved.is_none() {
        let mut cases = sim.write::<Conditions>();
        let mut case = cases.cases[&patient];
        cases.index_bed(bed, patient);
        case.status = CaseStatus::Boarded {
            trip: owner.trip.unwrap(),
            bed,
        };
        cases.write_case(patient, case);
    }
    trip.stop = Some(stop);
    kernel::install_drive(sim, vehicle, itinerary);
    trip.set_phase(ServiceTripPhase::LeavingScene, now, MOVEMENT_TIMEOUT);
}

enum AmbulanceStep {
    Continue,
    Docked,
    Lost,
}

fn step_ambulance(
    sim: &mut Simulation,
    key: BayKey,
    apron: &FireApronPreview,
    vehicle: VehicleID,
    trip: &mut AmbulanceTrip,
    now: Tick,
    search: &mut Option<JourneySearch>,
    work: &mut AccessBudget,
) -> AmbulanceStep {
    use ServiceTripPhase::*;
    let owner = ambulance_owner(key, Some(trip.serial));
    trip.wake_at = deadline(now, 1);
    let entity = &sim.world.vehicles[vehicle];
    let ended = entity
        .it
        .has_ended(sim.read::<prototypes::GameTime>().timestamp);
    if matches!(trip.phase, Merging | Outbound | LeavingScene | Docking)
        || (trip.phase == Returning && trip.returning_routed)
    {
        if entity.speed.0 > 0.1 {
            trip.timeout = deadline(now, MOVEMENT_TIMEOUT);
        }
        if now >= trip.timeout {
            if matches!(trip.phase, Merging | Returning | Docking) {
                return AmbulanceStep::Lost;
            }
            start_return(sim, trip, owner, now);
            return AmbulanceStep::Continue;
        }
    }
    match trip.phase {
        Boarding => {
            kernel::start_sweep(sim, vehicle, &apron.departure_sweep[1..]);
            trip.set_phase(Merging, now, MOVEMENT_TIMEOUT);
        }
        Merging if ended => {
            let pickup = if let Some(stop) = trip.stop.filter(|&stop| valid_stop(sim, stop)) {
                match drive_leg(sim, apron.departure, stop.anchor, search, work) {
                    Ok(itinerary) => itinerary,
                    Err(AccessError::WorkLimit) => return AmbulanceStep::Continue,
                    Err(_) => unreachable!(),
                }
            } else {
                None
            };
            sim.read::<ClaimRegistry>()
                .write()
                .unwrap()
                .release_sweep(vehicle, owner);
            if let Some(itinerary) = pickup {
                kernel::install_drive(sim, vehicle, itinerary);
                trip.set_phase(Outbound, now, MOVEMENT_TIMEOUT);
            } else {
                abort_transport(sim, trip, owner);
                trip.set_phase(Returning, now, MOVEMENT_TIMEOUT);
            }
        }
        Outbound => {
            let Some((patient, CaseStatus::Assigned { bed, .. })) = patient_status(sim, trip)
            else {
                start_return(sim, trip, owner, now);
                return AmbulanceStep::Continue;
            };
            let stop = trip.stop.unwrap();
            if !owned_bed(sim, patient, bed) || !valid_stop(sim, stop) {
                start_return(sim, trip, owner, now);
            } else if kernel::arrived(sim, vehicle, stop.anchor) {
                trip.set_phase(Servicing, now, UNLOAD_TIMEOUT);
            }
        }
        Servicing => {
            if now <= trip.timeout && board_patient(sim, vehicle, trip, owner) {
                queue_delivery(sim, trip, owner, now);
                advance_delivery(sim, vehicle, trip, owner, apron.arrival, now, search, work);
            } else {
                start_return(sim, trip, owner, now);
            }
        }
        LeavingScene => {
            let valid = patient_status(sim, trip).is_some_and(|(patient, status)| {
                status.bed().is_some_and(|bed| owned_bed(sim, patient, bed))
            });
            let stop = trip.stop.unwrap();
            if !valid || !valid_stop(sim, stop) {
                queue_delivery(sim, trip, owner, now);
                advance_delivery(sim, vehicle, trip, owner, apron.arrival, now, search, work);
            } else if kernel::arrived(sim, vehicle, stop.anchor) {
                trip.set_phase(Handover, now, UNLOAD_TIMEOUT);
                trip.wake_at = deadline(now, HANDOVER_TICKS);
            }
        }
        Handover => {
            if now <= trip.timeout && unload_patient(sim, vehicle, trip, owner, now) {
                start_return(sim, trip, owner, now);
            } else {
                queue_delivery(sim, trip, owner, now);
                advance_delivery(sim, vehicle, trip, owner, apron.arrival, now, search, work);
            }
        }
        Unloading => {
            advance_delivery(sim, vehicle, trip, owner, apron.arrival, now, search, work);
        }
        Returning => {
            if kernel::arrived(sim, vehicle, apron.arrival) {
                let sweep = SweepClaim::new(apron.arrival_sweep, None);
                if kernel::sweep_clear(sim, vehicle, &sweep, [None; 0], false)
                    && sim
                        .read::<ClaimRegistry>()
                        .write()
                        .unwrap()
                        .activate_sweep(vehicle, sweep)
                {
                    kernel::start_sweep(sim, vehicle, &apron.arrival_sweep[1..]);
                    trip.returning_routed = false;
                    trip.set_phase(Docking, now, MOVEMENT_TIMEOUT);
                }
            } else if !trip.returning_routed || ended {
                trip.returning_routed = false;
                if let Some(from) = stopped_anchor(sim, vehicle) {
                    match drive_leg(sim, from, apron.arrival, search, work) {
                        Ok(Some(itinerary)) => {
                            kernel::install_drive(sim, vehicle, itinerary);
                            trip.returning_routed = true;
                        }
                        Ok(None) => trip.wake_at = deadline(now, AMBULANCE_RETRY).min(trip.timeout),
                        Err(AccessError::WorkLimit) => {}
                        Err(_) => unreachable!(),
                    }
                }
            }
            if now >= trip.timeout && trip.phase == Returning {
                return AmbulanceStep::Lost;
            }
        }
        Docking if ended => return AmbulanceStep::Docked,
        _ => {}
    }
    AmbulanceStep::Continue
}

fn finish_ambulance(
    sim: &mut Simulation,
    key: BayKey,
    apron: &FireApronPreview,
    vehicle: VehicleID,
    trip: &mut AmbulanceTrip,
    position: geom::Vec3,
    docked: bool,
) {
    let owner = ambulance_owner(key, Some(trip.serial));
    sim.write::<HealthFleet>().searches.remove_journey(key);
    let mut keys = Vec::new();
    if let Some((person, status)) = patient_status(sim, trip) {
        if !matches!(status, CaseStatus::Assigned { .. }) {
            kernel::detach_service_person(sim, vehicle, person, position);
            keys.push(patient_key(owner, person));
        }
        Conditions::requeue(sim, person, owner.trip.unwrap());
    }
    for (seat, person) in trip
        .crew
        .iter()
        .enumerate()
        .filter_map(|(i, person)| Some((i, (*person)?)))
    {
        if docked {
            kernel::enter_building(sim, key.0, person);
        } else {
            kernel::detach_service_person(sim, vehicle, person, position);
        }
        keys.push(crew_key(owner, seat, person));
    }
    release_stop(sim, trip, owner);
    let registry = sim.read::<ClaimRegistry>();
    let mut claims = registry.write().unwrap();
    claims.release_all(ClaimTicket::keys(keys));
    claims.finish_vehicle(vehicle, owner, ambulance_owner(key, None));
    drop(claims);
    sim.map_mut()
        .active_service_frontages
        .remove(&apron_key(apron, owner));
}

fn advance_ambulances(sim: &mut Simulation, budget: usize, slice: usize, work: &mut AccessBudget) {
    let now = elapsed_tick(sim);
    refresh_ambulance_rosters(sim, now, ROSTER_REFRESH_SLICE);
    for _ in 0..budget {
        let (key, vehicle, apron, mut trip) = {
            let mut fleet = sim.write::<HealthFleet>();
            let Some(&(_, key)) = fleet.due.first().filter(|(wake, _)| *wake <= now) else {
                break;
            };
            let bay = fleet.bay_mut(key);
            let (vehicle, apron) = (bay.vehicle.unwrap(), bay.apron.clone());
            (key, vehicle, apron, fleet.take_trip(key).unwrap())
        };
        let mut search = sim.write::<HealthFleet>().searches.journeys.remove(&key);
        let step = search_slice(work, slice, |work| {
            step_ambulance(sim, key, &apron, vehicle, &mut trip, now, &mut search, work)
        });
        match step {
            AmbulanceStep::Continue => {
                let mut fleet = sim.write::<HealthFleet>();
                match search {
                    Some(search) if search.matches_phase(&trip) => {
                        fleet.searches.journeys.insert(key, search);
                    }
                    unused => fleet.searches.retired.journey(unused),
                }
                fleet.put_trip(key, trip);
            }
            AmbulanceStep::Docked => {
                sim.write::<HealthFleet>().searches.retired.journey(search);
                kernel::park_at(sim, vehicle, apron.bay, false);
                finish_ambulance(sim, key, &apron, vehicle, &mut trip, apron.door, true);
            }
            AmbulanceStep::Lost => {
                sim.write::<HealthFleet>().searches.retired.journey(search);
                let position = sim.world.vehicles[vehicle].trans.pos;
                finish_ambulance(sim, key, &apron, vehicle, &mut trip, position, false);
                ambulance_vehicle_dropped(sim, vehicle, position);
                sim.read::<crate::ParCommandBuffer<crate::VehicleEnt>>()
                    .kill(vehicle);
            }
        }
    }
}

pub(crate) fn ambulance_vehicle_dropped(
    sim: &mut Simulation,
    vehicle: VehicleID,
    position: geom::Vec3,
) {
    let owner = sim
        .read::<ClaimRegistry>()
        .read()
        .unwrap()
        .owner(ClaimKey::Vehicle(vehicle))
        .copied();
    let Some(owner) = owner.filter(|owner| owner.fleet == ServiceKind::Health) else {
        return;
    };
    let key = (owner.site, owner.bay);
    let (apron, trip) = {
        let mut fleet = sim.write::<HealthFleet>();
        let apron = fleet.bay_mut(key).apron.clone();
        let trip = fleet.take_trip(key);
        fleet.bay_mut(key).vehicle = None;
        (apron, trip)
    };
    if let Some(mut trip) = trip {
        finish_ambulance(sim, key, &apron, vehicle, &mut trip, position, false);
    }
    release_keys(
        sim,
        vec![(ClaimKey::Vehicle(vehicle), ambulance_owner(key, None))],
    );
}

fn ambulance_human_dropped(sim: &mut Simulation, person: HumanID, status: Option<CaseStatus>) {
    let owner = sim
        .read::<ClaimRegistry>()
        .read()
        .unwrap()
        .owner(ClaimKey::Person(person))
        .copied();
    let own = owner.filter(|owner| owner.fleet == ServiceKind::Health);
    let Some(id) = own.and_then(|owner| owner.trip).or_else(|| match status {
        Some(CaseStatus::Assigned { trip, .. }) => Some(trip),
        _ => None,
    }) else {
        return;
    };
    let key = own
        .map(|owner| (owner.site, owner.bay))
        .or_else(|| sim.read::<HealthFleet>().trip_locations.get(&id).copied());
    let Some(key) = key else { return };
    let Some(mut trip) = sim.write::<HealthFleet>().take_trip(key) else {
        return;
    };
    if let Some(owner) = own {
        release_keys(sim, vec![(ClaimKey::Person(person), owner)]);
        if let Some(PersonRole::Crew { seat }) = owner.role {
            trip.crew[usize::from(seat)] = None;
        }
    }
    if trip.patient == Some(person) {
        trip.patient = None;
    }
    let now = elapsed_tick(sim);
    if trip.phase == ServiceTripPhase::Boarding {
        let (vehicle, apron) = {
            let mut fleet = sim.write::<HealthFleet>();
            let bay = fleet.bay_mut(key);
            (bay.vehicle.unwrap(), bay.apron.clone())
        };
        finish_ambulance(sim, key, &apron, vehicle, &mut trip, apron.door, true);
        return;
    }
    start_return(sim, &mut trip, ambulance_owner(key, Some(id.serial)), now);
    sim.write::<HealthFleet>().searches.remove_journey(key);
    trip.wake_at = deadline(now, 1);
    sim.write::<HealthFleet>().put_trip(key, trip);
}

fn redirect_closed_clinic(sim: &mut Simulation, id: TripId) -> bool {
    let Some(key) = sim.read::<HealthFleet>().trip_locations.get(&id).copied() else {
        return false;
    };
    let vehicle = sim.read::<HealthFleet>().depots[&key.0].bays[usize::from(key.1)]
        .vehicle
        .unwrap();
    let mut trip = sim.write::<HealthFleet>().take_trip(key).unwrap();
    let owner = ambulance_owner(key, Some(id.serial));
    let now = elapsed_tick(sim);
    if trip.phase == ServiceTripPhase::Boarding {
        let apron = sim.write::<HealthFleet>().bay_mut(key).apron.clone();
        finish_ambulance(sim, key, &apron, vehicle, &mut trip, apron.door, true);
        return true;
    }
    if matches!(
        trip.phase,
        ServiceTripPhase::Merging | ServiceTripPhase::Outbound | ServiceTripPhase::Servicing
    ) {
        start_return(sim, &mut trip, owner, now);
    } else {
        queue_delivery(sim, &mut trip, owner, now);
    }
    let mut fleet = sim.write::<HealthFleet>();
    fleet.searches.remove_journey(key);
    fleet.put_trip(key, trip);
    true
}

fn release_ambulance_depot(sim: &mut Simulation, site: BuildingID) {
    let Some(depot) = sim.write::<HealthFleet>().depots.remove(&site) else {
        return;
    };
    {
        let mut fleet = sim.write::<HealthFleet>();
        fleet.roster_due.remove(&(depot.roster_at, site));
        if fleet.depots.is_empty() {
            let dispatch = std::mem::take(&mut fleet.searches.dispatch);
            if !dispatch.is_empty() {
                fleet
                    .searches
                    .retired
                    .generations
                    .push_back((dispatch, BTreeMap::new()));
            }
            fleet.searches.commission_after = None;
        }
    }
    for (index, bay) in depot.bays.into_iter().enumerate() {
        let key = (site, index as u8);
        let idle = ambulance_owner(key, None);
        if let Some(vehicle) = bay.vehicle {
            if let Some(mut trip) = bay.trip {
                {
                    let mut fleet = sim.write::<HealthFleet>();
                    fleet.due.remove(&(trip.wake_at, key));
                    fleet.handovers.remove(&key);
                    fleet.trip_locations.remove(&TripId {
                        site,
                        serial: trip.serial,
                    });
                }
                let position = sim.world.vehicles[vehicle].trans.pos;
                finish_ambulance(sim, key, &bay.apron, vehicle, &mut trip, position, false);
            }
            release_keys(sim, vec![(ClaimKey::Vehicle(vehicle), idle)]);
            sim.read::<crate::ParCommandBuffer<crate::VehicleEnt>>()
                .kill(vehicle);
        }
        sim.read::<ClaimRegistry>()
            .write()
            .unwrap()
            .release_all(ClaimTicket::frontage(idle, curb_keys(&bay.apron, idle)));
        sim.write::<ParkingManagement>().release_service_curb(
            ServiceCurbOwner::Bay { site, bay: key.1 },
            &bay.apron.parking_displacements,
        );
        sim.map_mut()
            .release_service_frontage(apron_key(&bay.apron, idle));
        let mut fleet = sim.write::<HealthFleet>();
        if let Some(sites) = fleet.by_road.get_mut(&bay.apron.road) {
            sites.remove(&site);
            if sites.is_empty() {
                fleet.by_road.remove(&bay.apron.road);
            }
        }
    }
}

pub(crate) fn reconcile_ambulances(sim: &mut Simulation) {
    let affected: BTreeSet<_> = {
        let fleet = sim.read::<HealthFleet>();
        sim.map()
            .changed_service_roads()
            .filter_map(|road| fleet.by_road.get(&road))
            .flatten()
            .copied()
            .collect()
    };
    for site in affected {
        let valid = {
            let mut fleet = sim.write::<HealthFleet>();
            let map = sim.map();
            fleet
                .depots
                .get_mut(&site)
                .unwrap()
                .bays
                .iter_mut()
                .all(|bay| {
                    super::fire::validate_apron(&map, &bay.apron, false, false).is_ok()
                        || bay.trip.is_none()
                            && super::fire::reanchor_idle_apron(&map, site, &mut bay.apron)
                            && super::fire::validate_apron(&map, &bay.apron, false, false).is_ok()
                })
        };
        if !valid {
            release_ambulance_depot(sim, site);
        }
    }

    // Save between the road edit and the next movement callback in an
    // explicit recovery phase if the edit invalidated a completed arrival.
    let stale: Vec<_> = {
        let fleet = sim.read::<HealthFleet>();
        fleet
            .handovers
            .iter()
            .copied()
            .filter(|&(site, bay)| {
                let bay = &fleet.depots[&site].bays[usize::from(bay)];
                let trip = bay.trip.as_ref().unwrap();
                trip.stop
                    .is_some_and(|stop| !handover_arrived(sim, bay.vehicle.unwrap(), stop))
            })
            .collect()
    };
    for key in stale {
        let mut trip = sim.write::<HealthFleet>().take_trip(key).unwrap();
        let owner = ambulance_owner(key, Some(trip.serial));
        queue_delivery(sim, &mut trip, owner, elapsed_tick(sim));
        sim.write::<HealthFleet>().put_trip(key, trip);
    }
}

fn valid_occupant(sim: &Simulation, person: HumanID, vehicle: VehicleID) -> bool {
    sim.get(person).is_some_and(|human| {
        human.location == Location::Vehicle(vehicle)
            && human.collider.is_none()
            && !human.router.has_route_step()
    })
}

impl HealthFleet {
    pub(super) fn restore(
        &mut self,
        sim: &Simulation,
        cases: &Conditions,
        claims: &mut ClaimSet,
    ) -> Result<(), &'static str> {
        use ServiceTripPhase::*;
        let map = sim.map();
        let now = elapsed_tick(sim);
        let mut patients = BTreeSet::new();
        for (&site, depot) in &mut self.depots {
            let building = map
                .get(site)
                .filter(|_| map.is_open_site(site))
                .ok_or("missing ambulance depot")?;
            let (_, _, spec) = clinic_spec(building).ok_or("invalid ambulance depot")?;
            if depot.bays.is_empty()
                || depot.bays.len() != spec.ambulance_bays as usize
                || depot.roster_at > deadline(now, TICKS_PER_MINUTE)
            {
                return Err("invalid ambulance bays");
            }
            depot.roster = hired_workers(sim, site);
            if depot.roster_cursor > depot.filled_seats(spec) {
                return Err("invalid ambulance roster cursor");
            }
            let mut serials = BTreeSet::new();
            for (index, bay) in depot.bays.iter().enumerate() {
                let key = (site, index as u8);
                let idle = ambulance_owner(key, None);
                let apron = &bay.apron;
                super::fire::validate_apron(&map, apron, false, false)?;
                if Some(apron.road) != building.connected_road || apron.door != building.door_pos {
                    return Err("invalid ambulance frontage");
                }
                claims
                    .frontage(
                        apron.road,
                        site,
                        idle,
                        apron.protected_footprints(),
                        bay.trip.is_some(),
                    )
                    .map_err(ClaimConflict::reason)?;
                for &spot in &apron.parking_displacements {
                    claims
                        .curb(spot, idle, ServiceCurbOwner::Bay { site, bay: key.1 })
                        .map_err(ClaimConflict::reason)?;
                }
                let Some(vehicle) = bay.vehicle else {
                    if bay.trip.is_some() {
                        return Err("ambulance trip has no vehicle");
                    }
                    continue;
                };
                let entity = sim
                    .get(vehicle)
                    .filter(|entity| matches!(entity.vehicle.kind, VehicleKind::Truck))
                    .ok_or("missing ambulance vehicle")?;
                let parked = matches!(entity.vehicle.state, VehicleState::ParkedAtDepot)
                    && entity.trans == apron.bay
                    && entity.collider.is_none()
                    && entity.it.is_missing();
                let Some(trip) = &bay.trip else {
                    if !parked {
                        return Err("invalid idle ambulance");
                    }
                    claims
                        .insert(ClaimKey::Vehicle(vehicle), idle)
                        .map_err(ClaimConflict::reason)?;
                    continue;
                };
                let owner = ambulance_owner(key, Some(trip.serial));
                let id = owner.trip.unwrap();
                if trip.serial == 0
                    || trip.serial > depot.next_serial
                    || !serials.insert(trip.serial)
                    || trip.crew.len() != spec.crew_per_trip as usize
                    || trip.wake_at > deadline(now, AMBULANCE_RETRY)
                    || trip.timeout > deadline(now, MOVEMENT_TIMEOUT)
                    || trip.wake_at.0 == u64::MAX
                    || trip.timeout.0 == u64::MAX
                    || (trip.returning_routed && trip.phase != Returning)
                    || if trip.phase == Boarding {
                        !parked
                    } else {
                        entity.collider.is_none()
                            || !matches!(
                                entity.vehicle.state,
                                VehicleState::Driving | VehicleState::Panicking(_)
                            )
                    }
                {
                    return Err("invalid ambulance trip metadata");
                }
                let expected_stop =
                    matches!(trip.phase, Outbound | Servicing | LeavingScene | Handover)
                        || matches!(trip.phase, Boarding | Merging) && trip.patient.is_some();
                if trip.stop.is_some() != expected_stop {
                    return Err("invalid ambulance stop phase");
                }
                if let Some(stop) = trip.stop {
                    // A stored stop can be closing or its lane can have been
                    // removed since the last movement callback.
                    if stop.site.is_null() || stop.anchor.lane.is_null() {
                        return Err("invalid ambulance stop");
                    }
                    if trip.phase == Handover && !handover_arrived(sim, vehicle, stop) {
                        return Err("ambulance handover before arrival");
                    }
                    claims
                        .insert(ClaimKey::Stop(stop.site), owner)
                        .map_err(ClaimConflict::reason)?;
                }
                let pre_pickup = matches!(trip.phase, Boarding | Merging | Outbound | Servicing);
                let transport = match trip.patient {
                    Some(patient) => {
                        if !patients.insert(patient) {
                            return Err("patient in multiple ambulance trips");
                        }
                        let status = cases
                            .case(patient)
                            .ok_or("ambulance patient has no case")?
                            .status;
                        match status {
                            CaseStatus::Assigned { trip, .. } if trip == id && pre_pickup => None,
                            CaseStatus::Boarded {
                                trip: case_trip,
                                bed,
                            } if case_trip == id
                                && (trip.phase == Unloading
                                    || matches!(trip.phase, LeavingScene | Handover)
                                        && trip
                                            .stop
                                            .is_some_and(|stop| stop.site == bed.clinic)) =>
                            {
                                Some(PatientTransport::Aboard)
                            }
                            CaseStatus::ReturningAboard { trip: case_trip }
                                if case_trip == id
                                    && matches!(trip.phase, Returning | Docking | Unloading) =>
                            {
                                Some(PatientTransport::Aboard)
                            }
                            _ => return Err("ambulance and case disagree on patient transport"),
                        }
                    }
                    None if matches!(trip.phase, Merging | Returning | Docking) => None,
                    None => return Err("ambulance phase requires a patient"),
                };
                if !matches!(
                    trip.phase,
                    Boarding
                        | Merging
                        | Outbound
                        | Servicing
                        | LeavingScene
                        | Handover
                        | Returning
                        | Docking
                        | Unloading
                ) || (trip.patient.is_some()
                    && !matches!(trip.phase, Returning | Docking)
                    && trip.crew.iter().any(Option::is_none))
                {
                    return Err("invalid ambulance phase or crew");
                }
                if pre_pickup
                    && trip.patient.is_some_and(|patient| {
                        sim.get(patient)
                            .is_none_or(|human| human.location == Location::Vehicle(vehicle))
                    })
                {
                    return Err("assigned patient already aboard");
                }
                if transport.is_some() {
                    let patient = trip.patient.unwrap();
                    if !valid_occupant(sim, patient, vehicle) {
                        return Err("invalid ambulance patient occupancy");
                    }
                    let (key, owner) = patient_key(owner, patient);
                    claims.insert(key, owner).map_err(ClaimConflict::reason)?;
                }
                claims
                    .insert(ClaimKey::Vehicle(vehicle), owner)
                    .map_err(ClaimConflict::reason)?;
                claims
                    .trip(TripClaim {
                        owner,
                        vehicle,
                        boarded: true,
                        patient_transport: transport,
                        crew_seats: trip.crew.len() as u8,
                    })
                    .map_err(ClaimConflict::reason)?;
                for (seat, person) in trip
                    .crew
                    .iter()
                    .enumerate()
                    .filter_map(|(i, person)| Some((i, (*person)?)))
                {
                    if !valid_occupant(sim, person, vehicle) {
                        return Err("invalid ambulance crew occupancy");
                    }
                    let (key, owner) = crew_key(owner, seat, person);
                    claims.insert(key, owner).map_err(ClaimConflict::reason)?;
                }
                match trip.phase {
                    Boarding | Merging => {
                        claims.sweep(vehicle, SweepClaim::new(apron.departure_sweep, None))
                    }
                    Docking => claims.sweep(vehicle, SweepClaim::new(apron.arrival_sweep, None)),
                    _ => {}
                }
            }
        }
        if cases.cases().any(|(person, case)| {
            matches!(
                case.status,
                CaseStatus::Assigned { .. }
                    | CaseStatus::Boarded { .. }
                    | CaseStatus::ReturningAboard { .. }
            ) && !patients.contains(&person)
        }) {
            return Err("health case has no ambulance trip");
        }
        if self.searches.dispatch.iter().any(|(person, search)| {
            !cases
                .case(*person)
                .is_some_and(|case| case.ambulance_request())
                || !search.valid(&map)
        }) || self.searches.journeys.iter().any(|(&(site, bay), search)| {
            self.depots
                .get(&site)
                .and_then(|depot| depot.bays.get(usize::from(bay)))
                .and_then(|bay| bay.trip.as_ref())
                .is_none_or(|trip| !search.matches_phase(trip) || !search.valid(&map))
        }) {
            return Err("invalid ambulance search progress");
        }
        self.searches.graph = Some(map.directed_route_revision());
        drop(map);
        self.rebuild_indexes();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use common::saveload::{Bincode, Encoder};
    use geom::{vec2, vec3, Vec2, OBB};
    use prototypes::{BuildingGen, GameTime, GoodsCompanyID};

    use crate::map::{ProjectFilter, ProjectKind, ZoneKind};
    use crate::map_dynamic::EXIT_OCCUPANT_PROBES;
    use crate::souls::desire::{Work, WorkKind};
    use crate::souls::goods_company::{company_soul, company_system};
    use crate::souls::human::{spawn_human, update_decision_system, HumanDecisionKind};
    use crate::souls::lifecycle::{despawn_human, remove_site};
    use crate::tests::TestCtx;
    use crate::utils::scheduler::drain_commands;
    use crate::{CompanyID, SnapshotRevision};

    use super::*;

    thread_local! {
        pub(super) static CREW_PROBES: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
        pub(super) static OCCUPANT_PROBES: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
        pub(super) static REFRESH_PROBES: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
    }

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

    fn occupy_bed(sim: &mut Simulation, person: HumanID, bed: BedRef) {
        let Location::Building(previous) = sim.world.humans[person].location else {
            panic!("fixture patient must be indoors");
        };
        sim.write::<BuildingInfos>()
            .get_out(previous, SoulID::Human(person));
        kernel::enter_building(sim, bed.clinic, person);
        let spec = clinic_at(sim, bed.clinic).unwrap().2;
        sim.read::<ClaimRegistry>()
            .write()
            .unwrap()
            .try_claim_all(&[bed.claim()], &[])
            .unwrap();
        let mut cases = sim.write::<Conditions>();
        let case = cases.cases[&person];
        cases.admit(person, case, bed, spec, elapsed_tick(sim));
    }

    fn free_fixture_bed(sim: &Simulation, person: HumanID) {
        let mut cases = sim.write::<Conditions>();
        let case = cases.cases[&person];
        cases.release_bed(sim, person, case.status);
        recover(person, case, &mut cases, elapsed_tick(sim), true);
    }

    fn ambulance_depot(test: TestCtx, x: f32) -> (TestCtx, BuildingID, CompanyID) {
        ambulance_depot_with_door(test, x, vec2(0., -9.))
    }

    fn ambulance_depot_with_door(
        mut test: TestCtx,
        x: f32,
        door_offset: Vec2,
    ) -> (TestCtx, BuildingID, CompanyID) {
        use crate::world_command::WorldCommand;

        test.g = Simulation::new_authored_flat(1, 0).unwrap();
        test.build_roads(&[
            vec3(70., 115., 0.),
            vec3(420., 115., 0.),
            vec3(420., 410., 0.),
            vec3(70., 410., 0.),
            vec3(70., 115., 0.),
        ]);
        let road = test
            .g
            .map()
            .roads()
            .values()
            .find(|road| road.points().first().y == 115. && road.points().last().y == 115.)
            .unwrap()
            .id;
        let proto = GoodsCompanyID::new("clinic");
        let kind = BuildingKind::GoodsCompany(proto);
        let footprint = OBB::new(vec2(x, 147.), Vec2::Y, 20., 20.);
        let gen = BuildingGen::NoWalkway {
            door_pos: door_offset,
        };
        let preview = preview_new_clinic_frontages(&test.g, footprint, kind, gen, road)
            .expect("clinic frontage preview");
        test.g
            .apply_commands([&WorldCommand::MapBuildSpecialBuilding {
                pos: footprint,
                kind,
                gen,
                zone: None,
                connected_road: Some(road),
            }]);
        let clinic = test
            .g
            .map()
            .buildings()
            .values()
            .find(|building| building.kind == BuildingKind::GoodsCompany(proto))
            .unwrap()
            .id;
        if !test.g.read::<HealthFleet>().is_commissioned(clinic) {
            panic!(
                "new clinic was not commissioned: {:?}",
                commission_ambulances(&mut test.g, clinic)
            );
        }
        let actual: Vec<_> = test.g.read::<HealthFleet>().depots[&clinic]
            .bays
            .iter()
            .flat_map(|bay| bay.apron.protected_footprints().map(|shape| shape.corners))
            .collect();
        assert_eq!(
            preview
                .into_iter()
                .map(|shape| shape.corners)
                .collect::<Vec<_>>(),
            actual
        );
        let Some(SoulID::GoodsCompany(company)) = company_soul(&mut test.g, clinic, proto) else {
            panic!("fixture clinic");
        };
        (test, clinic, company)
    }

    #[test]
    fn an_ambulance_bay_offset_from_the_clinic_door_reloads() {
        let (test, clinic, _) = ambulance_depot(TestCtx::new_fast(), 102.0);
        let resumed: Simulation = Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap();
        assert!(resumed.read::<HealthFleet>().is_commissioned(clinic));
        assert_eq!(resumed.hashes(), test.g.hashes());
    }

    #[test]
    fn a_two_bay_clinic_commissions_both_bays_and_reloads() {
        if !crate::tests::in_prototype_fixture_process(
            module_path!(),
            "a_two_bay_clinic_commissions_both_bays_and_reloads",
        ) {
            return;
        }
        let (test, clinic, _) = two_bay_clinic();
        let depot = test.g.read::<HealthFleet>();
        assert_eq!(depot.depots[&clinic].bays.len(), 2);
        drop(depot);
        let resumed: Simulation = Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap();
        assert!(resumed.read::<HealthFleet>().is_commissioned(clinic));
        assert_eq!(resumed.read::<HealthFleet>().depots[&clinic].bays.len(), 2);
        assert_eq!(resumed.hashes(), test.g.hashes());
    }

    fn two_bay_clinic() -> (TestCtx, BuildingID, CompanyID) {
        let test = TestCtx::new_fast();
        // Every bay of a clinic shares the door's pedestrian corridor, so a
        // multi-bay clinic needs the shared-frontage rule to commission.
        prototypes::test_prototypes(
            r#"
            package.path = "../base_mod/?.lua"
            require("data")
            for _, prototype in ipairs(data) do
                if prototype.name == "clinic" then
                    prototype.n_workers = 16
                    prototype.care.ambulance_bays = 2
                end
            end
            "#,
        );
        ambulance_depot(test, 200.0)
    }

    #[test]
    fn s0_ambulance_crews_cannot_pool_across_bays() {
        if !crate::tests::in_prototype_fixture_process(
            module_path!(),
            "s0_ambulance_crews_cannot_pool_across_bays",
        ) {
            return;
        }
        let (mut test, clinic, company) = two_bay_clinic();
        let crew = [140., 190., 240., 290.].map(|x| {
            let home = test.build_house_near(vec2(x, 435.));
            let person = spawn_human(&mut test.g, home).unwrap();
            test.g.world.edit_human(person, |human| {
                human.location = Location::Building(clinic);
                human.work = Some(Work::new(clinic, WorkKind::Worker, 0.));
            });
            set_ambulance_worker(&test.g.resources, clinic, person, true);
            person
        });
        test.g.world.companies[company].workers.0 = crew.to_vec();
        crate::tests::reseat(&test.g);
        *test.g.write::<GameTime>() = GameTime::new(Tick(16 * TICKS_PER_HOUR + 1));
        assert_eq!(telemetry_crews_complete(&test.g, clinic), 2);
        for (person, remaining) in [(crew[0], 1), (crew[2], 0)] {
            assert!(Conditions::register_case(
                &test.g,
                person,
                Severity::Mild,
                CaseOrigin::Illness { site: clinic },
            ));
            assert_eq!(telemetry_crews_complete(&test.g, clinic), remaining);
            if remaining == 1 {
                // The healthy crew needs its own vehicle, even with another bay live.
                let key = (clinic, 1);
                let vehicle = test.g.write::<HealthFleet>().bay_mut(key).vehicle.take();
                assert_eq!(telemetry_crews_complete(&test.g, clinic), 0);
                test.g.write::<HealthFleet>().bay_mut(key).vehicle = vehicle;
            }
        }
    }

    fn ambulance_city() -> (TestCtx, BuildingID, BuildingID, HumanID, [HumanID; 2]) {
        use crate::world_command::WorldCommand;

        let (mut test, clinic, company) = ambulance_depot(TestCtx::new_fast(), 220.0);
        let home = test.build_house_near(vec2(328., 90.));
        let patient = spawn_human(&mut test.g, home).unwrap();
        let crew = [185., 255.].map(|x| {
            let home = test.build_house_near(vec2(x, 435.));
            let person = spawn_human(&mut test.g, home).unwrap();
            let door = test.g.map().get(clinic).unwrap().door_pos;
            test.g.world.edit_human(person, |human| {
                human.location = Location::Building(clinic);
                human.trans.pos = door;
                human.work = Some(Work::new(clinic, WorkKind::Worker, 0.));
            });
            let mut infos = test.g.write::<BuildingInfos>();
            infos.get_out(home, SoulID::Human(person));
            infos.get_in(clinic, SoulID::Human(person));
            person
        });
        test.g.world.companies[company].workers.0 = crew.to_vec();
        crate::tests::reseat(&test.g);
        for person in crew {
            set_ambulance_worker(&test.g.resources, clinic, person, true);
        }
        test.g
            .apply_commands([&WorldCommand::SetGameTime(GameTime::new(Tick(
                16 * TICKS_PER_HOUR + 1,
            )))]);
        assert!(Conditions::register_case(
            &test.g,
            patient,
            Severity::Severe,
            CaseOrigin::Illness { site: home },
        ));
        assert_eq!(eligible_inside(&test.g, patient), Some(home));
        let (_, _, spec) = clinic_at(&test.g, clinic).unwrap();
        let fleet = test.g.read::<HealthFleet>();
        assert_eq!(
            available_crew(
                &test.g,
                &fleet.depots[&clinic].roster,
                clinic,
                spec,
                0,
                &mut AccessBudget(SEARCH_SLICE)
            )
            .unwrap(),
            Some(crew.map(Some).to_vec())
        );
        drop(fleet);
        (test, home, clinic, patient, crew)
    }

    /// S0 fix round (COVERAGE-S0-f): U counts live ambulance bays, not the
    /// nominal bay count — an uncommissioned bay reports zero complete crews.
    #[test]
    fn s0_health_u_counts_live_bays_only() {
        let (mut test, _home, clinic, _patient, _crew) = ambulance_city();
        // Clear every bay first: U counts live vehicles, and the fixture may
        // leave a commissioned ambulance parked.
        let bays = test.g.read::<HealthFleet>().depots[&clinic].bays.len();
        for bay in 0..bays as u8 {
            test.g.write::<HealthFleet>().bay_mut((clinic, bay)).vehicle = None;
        }
        assert_eq!(
            telemetry_crews_complete(&test.g, clinic), 0,
            "no commissioned ambulance means no crews"
        );
        let apron = test
            .g
            .read::<HealthFleet>()
            .depots[&clinic]
            .bays[0]
            .apron
            .clone();
        let vehicle = spawn_ambulance(&mut test.g, &apron, ambulance_owner((clinic, 0), None));
        test.g.write::<HealthFleet>().bay_mut((clinic, 0)).vehicle = Some(vehicle);
        assert_eq!(
            telemetry_crews_complete(&test.g, clinic), 1,
            "a commissioned bay with its on-shift crew reports one crew"
        );
        test.g.write::<HealthFleet>().bay_mut((clinic, 0)).vehicle = None;
        assert_eq!(
            telemetry_crews_complete(&test.g, clinic), 0,
            "a bay without a live vehicle reports no crews"
        );
    }

    #[test]
    fn a_clinic_door_rounded_outside_its_wall_still_commissions() {
        // The wet Lesce town clinic: f32 rounding left the door point
        // ~0.2 mm outside the building's wall, so the zero-tolerance point
        // projection misses the clinic and its own wall blocks the walking
        // corridor. The accessed_site fallback must find the building by
        // its door instead. The fixture exaggerates the rounding error to
        // 0.2 units: the door sits 0.2 units outside the 20x20 wall, and
        // the corridor's 0.9-unit overshoot past the door reaches through
        // the wall, so without the fallback the clinic blocks its own
        // approach and commissioning fails.
        let (test, clinic, _) =
            ambulance_depot_with_door(TestCtx::new_fast(), 200.0, vec2(0., -10.2));
        let resumed: Simulation = Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap();
        assert!(resumed.read::<HealthFleet>().is_commissioned(clinic));
        assert_eq!(resumed.hashes(), test.g.hashes());
    }

    #[test]
    fn int_c5_clinic_retirement_updates_the_next_roster_refresh() {
        let (mut test, _, clinic, _, [retiring, remaining]) = ambulance_city();
        let sim = &mut test.g;
        let (_, _, spec) = clinic_at(sim, clinic).unwrap();
        let next_seat = refresh_ambulance_roster(sim, clinic, spec, &mut AccessBudget(1));
        assert_eq!(next_seat, 1);
        sim.write::<HealthFleet>()
            .depots
            .get_mut(&clinic)
            .unwrap()
            .roster_cursor = next_seat;
        use crate::souls::demography::{demography_update, Demography, LifeEvent, LIFE_YEAR_DAYS};
        {
            let mut demo = sim.write::<Demography>();
            let life = demo.lives.get_mut(&retiring).unwrap();
            let previous = life.retire_event.unwrap();
            let due = (0, previous.1);
            life.born_life_day = -65 * i64::from(LIFE_YEAR_DAYS);
            life.retire_event = Some(due);
            demo.due.remove(&previous);
            demo.due.insert(due, LifeEvent::Retire(retiring));
        }

        demography_update(sim);
        assert!(sim.get(retiring).unwrap().work.is_none());
        let snapshot = Bincode::encode(sim).unwrap();
        let mut reloaded = Simulation::decode_snapshot(&snapshot).unwrap();

        for city in [sim, &mut reloaded] {
            let initial_cursor = city.read::<HealthFleet>().depots[&clinic].roster_cursor;
            for _ in 0..2 {
                let now = city.read::<HealthFleet>().depots[&clinic].roster_at;
                refresh_ambulance_rosters(city, now, ROSTER_REFRESH_SLICE);
            }
            let fleet = city.read::<HealthFleet>();
            assert_eq!(initial_cursor, 0);
            assert_eq!(fleet.depots[&clinic].roster, [remaining]);
            assert_eq!(fleet.depots[&clinic].roster_cursor, 0);
            assert_eq!(
                city.get(remaining).unwrap().work.as_ref().unwrap().work_inter,
                prototypes::RecTimeInterval::new((0, 0), (8, 0)),
            );
        }
    }

    #[test]
    fn p9b_2b_fix_route_work_resumes_under_small_slices() {
        // A bay visit and two crew checks must fit in the same callback.
        let slice = 3;
        let (mut city, home, clinic, patient, _) = ambulance_city();
        let other_home = city.build_house_near(vec2(275., 90.));
        let other = spawn_human(&mut city.g, other_home).unwrap();
        Conditions::register_case(
            &city.g,
            other,
            Severity::Severe,
            CaseOrigin::Illness { site: other_home },
        );
        city.g.write::<HealthFleet>().search_slice = Some(slice);
        scheduled_update(&mut city.g);
        assert_eq!(
            trip_phase(&city.g, clinic),
            None,
            "one short slice cannot scan and route"
        );
        assert!((1..=slice).contains(&city.g.read::<HealthFleet>().search_used));
        let mut schedule = ambulance_schedule();
        for _ in 0..10 {
            city.g.tick(&mut schedule, &[]);
            assert_eq!(trip_phase(&city.g, clinic), None);
            assert!(city.g.read::<HealthFleet>().search_used <= slice);
        }
        let mut resumed = reopen(&city.g);
        resumed.write::<HealthFleet>().search_slice = Some(slice);
        for tick in 0..6 * TICKS_PER_MINUTE {
            if trip_phase(&resumed, clinic).is_some() {
                break;
            }
            city.g.tick(&mut schedule, &[]);
            resumed.tick(&mut schedule, &[]);
            assert!(resumed.read::<HealthFleet>().search_used <= slice);
            if tick % 25 == 0 {
                assert_eq!(city.g.hashes(), resumed.hashes());
            }
        }
        assert_eq!(city.g.hashes(), resumed.hashes());
        assert!(
            [patient, other].into_iter().any(|person| matches!(
                resumed.read::<Conditions>().case(person).unwrap().status,
                CaseStatus::Assigned { .. }
            )),
            "dispatch search should finish under contention near {home:?}"
        );
    }

    /// Three severe calls at once with one bay: every case must reach care,
    /// none may end in untreated home recovery.
    ///
    /// The extra homes sit at `home_y`. The loop fixture has no crosswalk at
    /// its two-way corners, so only homes on the clinic's side (y > 115) reach
    /// the door on foot; homes at y < 115 stand on the disconnected outer
    /// sidewalk.
    fn burst_city(extra: usize, home_y: f32) -> (TestCtx, BuildingID, Vec<HumanID>) {
        let (mut city, _, clinic, patient, _) = ambulance_city();
        let mut patients = vec![patient];
        for index in 0..extra {
            let home = city.build_house_near(vec2(150. - 25. * index as f32, home_y));
            let other = spawn_human(&mut city.g, home).unwrap();
            assert!(Conditions::register_case(
                &city.g,
                other,
                Severity::Severe,
                CaseOrigin::Illness { site: home },
            ));
            patients.push(other);
        }
        (city, clinic, patients)
    }

    /// Minutes at which each patient first held a bed, under the full schedule
    /// (decisions, routing and pedestrians on), plus the end-of-run statuses.
    fn run_burst(
        city: &mut TestCtx,
        patients: &[HumanID],
        minutes: u64,
    ) -> (Vec<Option<u64>>, Vec<CaseStatus>) {
        let mut schedule = Simulation::schedule();
        let mut treated = vec![None; patients.len()];
        for tick in 0..minutes * TICKS_PER_MINUTE {
            city.g.tick(&mut schedule, &[]);
            let cases = city.g.read::<Conditions>();
            for (slot, person) in treated.iter_mut().zip(patients) {
                let in_care = cases
                    .case(*person)
                    .is_some_and(|case| matches!(case.status, CaseStatus::InCare { .. }));
                if slot.is_none() && in_care {
                    *slot = Some(tick / TICKS_PER_MINUTE);
                }
            }
            if treated.iter().all(Option::is_some) {
                break;
            }
        }
        let cases = city.g.read::<Conditions>();
        let status = patients
            .iter()
            .map(|person| {
                cases
                    .case(*person)
                    .map_or(CaseStatus::Waiting, |c| c.status)
            })
            .collect();
        (treated, status)
    }

    /// Three severe calls, one bay, everyone able to walk: all reach care
    /// within the severe-wait cap. The ambulance leaves the depot facing away
    /// from the first call and cannot turn on the one-lane-per-direction loop,
    /// so it drives the whole ~850 m loop (about 90 game-minutes at fixture
    /// speed); the walk-in fallback treats the later calls meanwhile.
    #[test]
    fn p9b_hwake_reachable_burst_is_treated_within_the_cap() {
        let (mut city, _, patients) = burst_city(2, 135.);
        let (treated, status) = run_burst(&mut city, &patients, 240);
        eprintln!("hwake reachable burst: treated at {treated:?} min, {status:?}");
        assert!(
            treated.iter().all(Option::is_some),
            "every severe call reached care: {treated:?} {status:?}"
        );
        let cap = MAX_SEVERE_WAIT / TICKS_PER_MINUTE;
        assert!(
            treated.iter().flatten().all(|minute| *minute < cap),
            "every call is treated before the cap: {treated:?}"
        );
    }

    /// Patients on a sidewalk the clinic cannot be walked to keep the ambulance
    /// claim only up to `MAX_SEVERE_WAIT`, then go home untreated: no case
    /// stays open for ever.
    #[test]
    fn p9b_hwake_unreachable_severe_case_is_bounded_by_case_age() {
        let (mut city, _, patients) = burst_city(2, 90.);
        let minutes = MAX_SEVERE_WAIT / TICKS_PER_MINUTE + 60;
        let (treated, status) = run_burst(&mut city, &patients, minutes);
        eprintln!("hwake unreachable burst: treated at {treated:?} min, {status:?}");
        for (person, (slot, status)) in patients.iter().zip(treated.iter().zip(&status)) {
            assert!(
                slot.is_some() || matches!(status, CaseStatus::Recovering { .. }),
                "{person:?} still open past the severe-wait cap: {status:?}"
            );
        }
    }

    #[test]
    fn p9b_hwake_reload_mid_queue_continues_identically() {
        let (mut city, _, _) = burst_city(2, 135.);
        let mut schedule = Simulation::schedule();
        // Past the first window: the queued calls are between ambulance
        // windows and walk-in attempts.
        for _ in 0..50 * TICKS_PER_MINUTE {
            city.g.tick(&mut schedule, &[]);
        }
        let mut resumed = reopen(&city.g);
        for tick in 0..120 * TICKS_PER_MINUTE {
            city.g.tick(&mut schedule, &[]);
            resumed.tick(&mut schedule, &[]);
            if tick % 250 == 0 {
                assert_eq!(city.g.hashes(), resumed.hashes());
            }
        }
        assert_eq!(city.g.hashes(), resumed.hashes());
    }

    fn worker_home(city: &TestCtx, capacity: u32) -> BuildingID {
        use crate::souls::residence::{Residence, Residences};

        let site = city.build_house_near(vec2(300., 435.));
        let mut residences = city.g.write::<Residences>();
        let home = &residences.by_building[&site];
        let expanded = Residence {
            prototype: home.prototype,
            density: home.density,
            level: home.level,
            capacity,
        };
        residences.insert(site, expanded);
        site
    }

    #[test]
    fn p9b_2b_r3_scheduled_roster_refresh_is_metered_and_resumes_after_reload() {
        if !crate::tests::in_prototype_fixture_process(
            module_path!(),
            "p9b_2b_r3_scheduled_roster_refresh_is_metered_and_resumes_after_reload",
        ) {
            return;
        }
        let test = TestCtx::new_fast();
        prototypes::test_prototypes(
            r#"
            package.path = "../base_mod/?.lua"
            require("data")
            for _, prototype in ipairs(data) do
                if prototype.name == "clinic" then
                    prototype.n_workers = 765
                    prototype.care.crew_per_trip = 255
                    prototype.care.shift_count = 3
                end
            end
            "#,
        );
        let (mut city, clinic, company) = ambulance_depot(test, 220.0);
        let seats: usize = 255 * 3;
        let home = worker_home(&city, seats as u32);
        let workers: Vec<_> = (0..seats)
            .map(|_| spawn_human(&mut city.g, home).unwrap())
            .collect();
        city.g.world.companies[company].workers.0 = workers.clone();
        crate::tests::reseat(&city.g);
        let (world, resources) = city.g.world_res();
        company_system(world, resources);
        assert_eq!(city.g.read::<HealthFleet>().depots[&clinic].roster, workers);
        assert!(city.g.read::<Conditions>().cases.is_empty());
        assert!(city.g.read::<HealthFleet>().due.is_empty());

        let mut schedule = Simulation::schedule();
        schedule.retain_systems(|name| name == "health_update");
        let mut tick = |sim: &mut Simulation| {
            REFRESH_PROBES.set(0);
            sim.tick(&mut schedule, &[]);
            let refreshed = REFRESH_PROBES.get();
            assert!(
                refreshed <= ROSTER_REFRESH_SLICE,
                "refreshed {refreshed} workers"
            );
            refreshed
        };
        let mut refreshed = tick(&mut city.g);
        assert!((1..=ROSTER_REFRESH_SLICE).contains(&refreshed));
        let mut resumed = reopen(&city.g);
        for _ in 1..seats.div_ceil(ROSTER_REFRESH_SLICE) {
            let updated = tick(&mut city.g);
            assert_eq!(tick(&mut resumed), updated);
            assert_eq!(city.g.hashes(), resumed.hashes());
            refreshed += updated;
        }
        assert_eq!(refreshed, seats);
        assert_eq!(tick(&mut city.g), 0);
        assert_eq!(tick(&mut resumed), 0);
        assert_eq!(city.g.hashes(), resumed.hashes());
        for (seat, person) in workers.into_iter().enumerate() {
            let start = (seat / 255) as i32 * 28_800;
            let expected = prototypes::RecTimeInterval::new_daysec(start, start + 28_800);
            let actual = city.g.world.humans[person]
                .work
                .as_ref()
                .unwrap()
                .work_inter;
            assert_eq!(actual, expected);
        }
    }

    #[test]
    fn p9b_2b_r2_large_roster_dispatch_stays_within_the_allowance() {
        let (mut city, _, clinic, patient, crew) = ambulance_city();
        let other_home = city.build_house_near(vec2(275., 90.));
        let other = spawn_human(&mut city.g, other_home).unwrap();
        assert!(Conditions::register_case(
            &city.g,
            other,
            Severity::Severe,
            CaseOrigin::Illness { site: other_home },
        ));
        let Some(SoulID::GoodsCompany(company)) = city.g.read::<BuildingInfos>().owner(clinic)
        else {
            panic!("fixture clinic company");
        };
        let worker_home = worker_home(&city, 300);
        for person in crew {
            city.g
                .write::<BuildingInfos>()
                .get_out(clinic, SoulID::Human(person));
        }
        let mut workers = crew.to_vec();
        for _ in 0..300 {
            let person = spawn_human(&mut city.g, worker_home).unwrap();
            city.g
                .write::<BuildingInfos>()
                .get_out(worker_home, SoulID::Human(person));
            kernel::enter_building(&mut city.g, clinic, person);
            workers.push(person);
        }
        for person in crew {
            kernel::enter_building(&mut city.g, clinic, person);
        }
        assert_eq!(
            &city.g.read::<BuildingInfos>().get(clinic).unwrap().inside[300..],
            &crew.map(SoulID::Human)
        );
        workers.reverse();
        city.g.world.companies[company].workers.0 = workers;
        crate::tests::reseat(&city.g);
        let (world, resources) = city.g.world_res();
        company_system(world, resources);
        assert_eq!(
            city.g.read::<HealthFleet>().depots[&clinic].roster,
            hired_workers(&city.g, clinic)
        );

        // The scheduled dispatcher synchronizes the graph before visiting cases.
        city.g
            .write::<HealthFleet>()
            .searches
            .sync_graph(&city.g.map());
        let now = elapsed_tick(&city.g);
        let mut reference = reopen(&city.g);
        assert!(dispatch(&mut reference, patient, now, &mut AccessBudget(usize::MAX)).unwrap());
        assert!(!dispatch(&mut reference, other, now, &mut AccessBudget(usize::MAX)).unwrap());
        let callback = |sim: &mut Simulation| {
            let mut work = AccessBudget(8);
            CREW_PROBES.set(0);
            OCCUPANT_PROBES.set(0);
            EXIT_OCCUPANT_PROBES.set(0);
            let result = dispatch(sim, patient, now, &mut work);
            assert!(CREW_PROBES.get() <= 8 - work.0, "unmetered roster work");
            assert!(
                OCCUPANT_PROBES.get() <= CREW_PROBES.get() + 1,
                "dispatch performed {} occupant probes for {} crew seats",
                OCCUPANT_PROBES.get(),
                CREW_PROBES.get()
            );
            let boarding_probes = EXIT_OCCUPANT_PROBES.get();
            if result == Ok(true) {
                assert!(
                    (crew.len()..=2 * crew.len()).contains(&boarding_probes),
                    "boarding {} crew used {boarding_probes} occupant slots",
                    crew.len()
                );
            } else {
                assert_eq!(boarding_probes, 0);
            }
            result
        };
        assert_eq!(callback(&mut city.g), Err(AccessError::WorkLimit));
        let mut resumed = reopen(&city.g);
        for _ in 0..1000 {
            let result = callback(&mut city.g);
            assert_eq!(callback(&mut resumed), result);
            assert_eq!(resumed.hashes(), city.g.hashes());
            if result == Ok(true) {
                assert!(
                    !dispatch(&mut city.g, other, now, &mut AccessBudget(SEARCH_SLICE)).unwrap()
                );
                assert_eq!(city.g.hashes(), reference.hashes());
                return;
            }
            assert_eq!(result, Err(AccessError::WorkLimit));
        }
        panic!("the bounded dispatch did not finish");
    }

    #[test]
    fn p9b_2b_fix_late_commissioning_and_failed_assignment_keep_the_window() {
        let (mut city, _, clinic, patient, crew) = ambulance_city();
        let start = elapsed_tick(&city.g);
        release_ambulance_depot(&mut city.g, clinic);
        drain_commands(&mut city.g);
        scheduled_update(&mut city.g);
        set_elapsed(&city.g, deadline(start, BED_WAIT / 2));
        commission_ambulances(&mut city.g, clinic).unwrap();
        let mut schedule = ambulance_schedule();
        for _ in 0..TICKS_PER_MINUTE {
            if trip_phase(&city.g, clinic).is_some() {
                break;
            }
            city.g.tick(&mut schedule, &[]);
        }
        assert_eq!(
            trip_phase(&city.g, clinic),
            Some(ServiceTripPhase::Boarding)
        );
        despawn_human(&mut city.g, crew[0]);
        drain_commands(&mut city.g);
        assert_eq!(
            city.g.read::<HealthFleet>().depots[&clinic].roster,
            [crew[1]]
        );
        assert_eq!(
            city.g.read::<Conditions>().case(patient).unwrap().status,
            CaseStatus::Waiting
        );
        assert_eq!(
            city.g
                .read::<Conditions>()
                .case(patient)
                .unwrap()
                .stage_since,
            start
        );
    }

    #[test]
    fn p9b_2b_fix_promotion_wakes_before_the_deadline() {
        let (mut city, home, clinic, patient, _) = ambulance_city();
        let now = elapsed_tick(&city.g);
        let spec = clinic_at(&city.g, clinic).unwrap().2;
        for slot in 0..spec.beds as u16 {
            let house = city.build_house_near(vec2(110. + f32::from(slot) * 28., 386.));
            let holder = spawn_human(&mut city.g, house).unwrap();
            Conditions::register_case(
                &city.g,
                holder,
                Severity::Mild,
                CaseOrigin::Illness { site: home },
            );
            occupy_bed(&mut city.g, holder, BedRef { clinic, slot });
        }
        city.g
            .write::<BuildingInfos>()
            .get_out(home, SoulID::Human(patient));
        kernel::enter_building(&mut city.g, clinic, patient);
        let mut cases = city.g.write::<Conditions>();
        let mut case = cases.cases[&patient];
        case.severity = Severity::Moderate;
        case.clinic_after = Some(clinic);
        let mut walk = start_walk(clinic, route_position(&city.g, patient), now);
        walk.arrived_at = Some(now);
        case.walk_in = Some(walk);
        cases.write_case(patient, case);
        let promoted = deadline(now, BED_WAIT);
        set_elapsed(&city.g, promoted);
        assert!(!step_waiting(&city.g, &mut cases, patient, case, promoted));
        let case = cases.cases[&patient];
        assert_eq!(case.severity, Severity::Severe);
        assert_eq!(case.wake, Some(deadline(promoted, 1)));
    }

    #[test]
    fn p9b_2b_fix_busy_delivery_stop_keeps_the_reserved_bed() {
        let (mut city, _, clinic, patient, _) = ambulance_city();
        let mut schedule = ambulance_schedule();
        reach_phase(
            &mut city.g,
            &mut schedule,
            clinic,
            ServiceTripPhase::Servicing,
        );
        let bed = city
            .g
            .read::<Conditions>()
            .case(patient)
            .unwrap()
            .status
            .bed()
            .unwrap();
        let busy = (
            ClaimKey::Stop(clinic),
            ambulance_owner((clinic, 0), Some(2)),
        );
        city.g
            .read::<ClaimRegistry>()
            .write()
            .unwrap()
            .try_claim_all(&[busy], &[])
            .unwrap();
        city.g.tick(&mut schedule, &[]);
        let status = city.g.read::<Conditions>().case(patient).unwrap().status;
        assert!(matches!(status, CaseStatus::Boarded { bed: reserved, .. } if reserved == bed));
        assert_bed(&city.g, patient, bed, status);
        for _ in 0..=UNLOAD_TIMEOUT {
            city.g.tick(&mut schedule, &[]);
        }
        assert_bed(&city.g, patient, bed, status);
        release_keys(&city.g, vec![busy]);
        let mut resumed = reopen(&city.g);
        reach_phase(
            &mut resumed,
            &mut schedule,
            clinic,
            ServiceTripPhase::Handover,
        );
    }

    #[test]
    fn p9b_2b_fix_handover_before_arrival_is_refused() {
        let (mut city, _, clinic, patient, _) = ambulance_city();
        let mut schedule = ambulance_schedule();
        reach_phase(
            &mut city.g,
            &mut schedule,
            clinic,
            ServiceTripPhase::LeavingScene,
        );
        let now = elapsed_tick(&city.g);
        {
            let mut fleet = city.g.write::<HealthFleet>();
            let key = (clinic, 0);
            let mut trip = fleet.take_trip(key).unwrap();
            trip.set_phase(ServiceTripPhase::Handover, now, UNLOAD_TIMEOUT);
            fleet.put_trip(key, trip);
        }
        assert!(Simulation::decode_snapshot(&Bincode::encode(&city.g).unwrap()).is_err());
        city.g.tick(&mut schedule, &[]);
        assert!(!matches!(
            city.g.read::<Conditions>().case(patient).unwrap().status,
            CaseStatus::InCare { .. }
        ));
    }

    #[test]
    fn p9b_2b_fix_stops_use_the_connected_frontage() {
        let mut city = TestCtx::new_fast();
        city.g = Simulation::new_authored_flat(1, 0).unwrap();
        city.build_roads(&[vec3(70., 115., 0.), vec3(420., 115., 0.)]);
        use crate::map::{LanePatternBuilder, MapProject};
        let parallel = city
            .g
            .map_mut()
            .try_connect(
                MapProject::ground(vec3(90., 155., 10.)),
                MapProject::ground(vec3(400., 155., 10.)),
                None,
                &LanePatternBuilder::default().build(),
            )
            .unwrap()
            .road;
        let road = city
            .g
            .map()
            .roads()
            .values()
            .find(|road| road.points().first().y == 115.)
            .unwrap()
            .id;
        let home = city
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(220., 137.), Vec2::Y, 8., 8.),
                BuildingKind::GoodsCompany(GoodsCompanyID::new("clinic")),
                BuildingGen::NoWalkway {
                    door_pos: vec2(0., 4.),
                },
                None,
                Some(road),
            )
            .unwrap();
        let map = &*city.g.map();
        let door = map.get(home).unwrap().door_pos;
        let nearest = map
            .nearest_lane(door, crate::map::LaneKind::Driving, Some(40.))
            .unwrap();
        assert_eq!(
            map.get(nearest).unwrap().parent,
            parallel,
            "closer parallel road at {door:?}"
        );
        let stops = stops_at(&city.g, home);
        assert!(!stops.is_empty());
        assert!(stops
            .iter()
            .all(|stop| map.get(stop.anchor.lane).unwrap().parent == road));
    }

    #[test]
    fn p9b_2b_fix_idle_apron_reanchors_after_a_junction_edit() {
        let (mut city, _, clinic, _, _) = ambulance_city();
        let mut prior = city.g.read::<HealthFleet>().depots[&clinic].bays[0]
            .apron
            .clone();
        let old_arrival = prior.arrival;
        city.build_roads(&[vec3(70., 115., 0.), vec3(25., 115., 0.)]);
        {
            let map = &*city.g.map();
            assert!(map.changed_service_roads().any(|road| road == prior.road));
            assert!(super::super::fire::reanchor_idle_apron(
                &map, clinic, &mut prior
            ));
            assert_ne!(old_arrival, prior.arrival);
        }
        reconcile_ambulances(&mut city.g);
        let fleet = city.g.read::<HealthFleet>();
        assert!(fleet.is_commissioned(clinic));
        assert_eq!(fleet.depots[&clinic].bays[0].apron.arrival, prior.arrival);
    }

    fn reach_phase(
        sim: &mut Simulation,
        schedule: &mut crate::utils::scheduler::SeqSchedule,
        depot: BuildingID,
        phase: ServiceTripPhase,
    ) {
        for _ in 0..TRIP_FIXTURE_TICKS {
            if trip_phase(sim, depot) == Some(phase) {
                return;
            }
            sim.tick(schedule, &[]);
        }
        panic!("ambulance did not reach {phase:?}");
    }

    #[test]
    fn p9b_2b_dispatch_reserves_a_bed_and_boards_the_crew() {
        let (mut city, _, clinic, patient, crew) = ambulance_city();
        scheduled_update(&mut city.g);
        let status = city.g.read::<Conditions>().case(patient).unwrap().status;
        let CaseStatus::Assigned { bed, .. } = status else {
            panic!("expected ambulance assignment, got {status:?}");
        };
        assert_eq!(bed.clinic, clinic);
        let Location::Vehicle(vehicle) = city.g.world.humans[crew[0]].location else {
            panic!("crew must be in the ambulance");
        };
        assert_eq!(
            city.g.world.humans[crew[1]].location,
            Location::Vehicle(vehicle)
        );
        assert_bed(&reopen(&city.g), patient, bed, status);
    }

    const TRIP_FIXTURE_TICKS: u64 = 10 * BED_WAIT;

    #[test]
    fn p9b_2b_pickup_requires_an_idle_building_and_falls_back_to_walk_in() {
        use crate::map_dynamic::{Destination, RoutingStep};

        let (mut city, home, clinic, patient, crew) = ambulance_city();
        let now = elapsed_tick(&city.g);
        let vehicle = city
            .g
            .read::<HealthFleet>()
            .ambulances(clinic)
            .next()
            .unwrap()
            .1
            .unwrap();
        for location in [
            Location::Vehicle(vehicle),
            Location::Transit(vehicle),
            Location::Outside,
        ] {
            city.g
                .world
                .edit_human(patient, |human| human.location = location);
            assert!(!dispatch(&mut city.g, patient, now, &mut AccessBudget(SEARCH_SLICE)).unwrap());
        }
        let work = city.build_house_near(vec2(300., 139.));
        city.g
            .write::<BuildingInfos>()
            .get_out(home, SoulID::Human(patient));
        kernel::enter_building(&mut city.g, work, patient);
        city.g.world.edit_human(patient, |human| {
            human.work = Some(Work::new(work, WorkKind::Worker, 0.));
            human.router.set_test_route(
                Destination::Building(home),
                vec![RoutingStep::GetOutBuilding(work)],
            );
        });
        assert!(!dispatch(&mut city.g, patient, now, &mut AccessBudget(SEARCH_SLICE)).unwrap());
        assert_eq!(city.g.read::<Conditions>().occupied_beds(clinic), 0);
        assert!(crew
            .into_iter()
            .all(|person| city.g.world.humans[person].location == Location::Building(clinic)));

        set_elapsed(&city.g, deadline(now, BED_WAIT));
        update(&mut city.g);
        assert_eq!(
            city.g
                .read::<Conditions>()
                .case(patient)
                .unwrap()
                .walk_in_clinic(),
            Some(clinic)
        );
    }

    fn trip_phase(sim: &Simulation, depot: BuildingID) -> Option<ServiceTripPhase> {
        sim.read::<HealthFleet>()
            .ambulances(depot)
            .next()?
            .2
            .map(AmbulanceTrip::phase)
    }

    fn ambulance_schedule() -> crate::utils::scheduler::SeqSchedule {
        let mut schedule = Simulation::schedule();
        schedule.retain_systems(|name| {
            matches!(
                name,
                "health_update"
                    | "transport_grid_synchronize"
                    | "vehicle_decision_system"
                    | "vehicle_state_update_system"
                    | "itinerary_update"
                    | "lane_scoring_update"
            )
        });
        schedule
    }

    #[test]
    fn p9b_2b_reload_trip_cuts_and_recover_from_crew_loss() {
        use ServiceTripPhase::*;
        let (mut city, _, depot, patient, crew) = ambulance_city();
        let mut schedule = ambulance_schedule();
        let mut cuts = Vec::new();
        let mut treatment = None;
        let phases = [
            Boarding,
            Merging,
            Outbound,
            Servicing,
            LeavingScene,
            Handover,
            Returning,
            Docking,
        ];
        for phase in phases {
            for _ in 0..TRIP_FIXTURE_TICKS {
                if trip_phase(&city.g, depot) == Some(phase) {
                    break;
                }
                city.g.tick(&mut schedule, &[]);
            }
            assert_eq!(trip_phase(&city.g, depot), Some(phase));
            cuts.push((phase, reopen(&city.g)));
            if phase == Returning {
                let streams = city.g.read::<Conditions>().health_streams();
                assert_eq!(streams.severe_requests, 1);
                assert_eq!(streams.transports_completed, 1);
                assert_eq!(
                    cuts.last().unwrap().1.read::<Conditions>().health_streams(),
                    HealthStreams::default()
                );
                let status = city.g.read::<Conditions>().case(patient).unwrap().status;
                let CaseStatus::InCare { clinic, bed, until } = status else {
                    panic!("expected treatment after handover: {status:?}");
                };
                assert_eq!(clinic, depot);
                assert_bed(&city.g, patient, bed, status);
                treatment = Some((reopen(&city.g), until));
            }
        }
        let (mut treatment, until) = treatment.unwrap();
        let return_by = deadline(elapsed_tick(&city.g), TRIP_FIXTURE_TICKS);
        while trip_phase(&city.g, depot).is_some() {
            city.g.tick(&mut schedule, &[]);
            assert!(elapsed_tick(&city.g) < return_by);
        }
        let end = elapsed_tick(&city.g);
        let expected = city.g.hashes();
        for (phase, mut cut) in cuts {
            if phase == Boarding {
                let mut closure = reopen(&cut);
                assert!(remove_site(&mut closure, depot));
                drain_commands(&mut closure);
                let closure = reopen(&closure);
                assert!(!closure.read::<HealthFleet>().is_commissioned(depot));
                assert_eq!(
                    closure.read::<Conditions>().case(patient).unwrap().status,
                    CaseStatus::Waiting
                );
                assert_eq!(closure.read::<Conditions>().occupied_beds(depot), 0);
            }
            if phase == LeavingScene {
                let mut loss = reopen(&cut);
                let vehicle = loss
                    .read::<HealthFleet>()
                    .ambulances(depot)
                    .next()
                    .unwrap()
                    .1
                    .unwrap();
                let position = loss.world.vehicles[vehicle].trans.pos;
                loss.read::<crate::ParCommandBuffer<crate::VehicleEnt>>()
                    .kill(vehicle);
                drain_commands(&mut loss);
                let loss = reopen(&loss);
                assert_eq!(loss.world.humans[patient].location, Location::Outside);
                assert_eq!(loss.world.humans[patient].trans.pos, position);
                assert_eq!(
                    loss.read::<Conditions>().case(patient).unwrap().status,
                    CaseStatus::Waiting
                );
                assert_eq!(loss.read::<Conditions>().occupied_beds(depot), 0);
            }
            let mut lost = reopen(&cut);
            while elapsed_tick(&cut) < end {
                cut.tick(&mut schedule, &[]);
            }
            assert_eq!(cut.hashes(), expected, "resume from {phase:?}");

            despawn_human(&mut lost, crew[0]);
            drain_commands(&mut lost);
            let mut lost = reopen(&lost);
            let mut schedule = ambulance_schedule();
            let phases_with_patient = [LeavingScene, Handover];
            if phases_with_patient.contains(&phase) {
                let cases = lost.read::<Conditions>();
                assert!(matches!(
                    cases.case(patient).unwrap().status,
                    CaseStatus::ReturningAboard { .. }
                ));
                assert_eq!(cases.occupied_beds(depot), 0);
            }
            for _ in 0..TRIP_FIXTURE_TICKS {
                if trip_phase(&lost, depot).is_none() {
                    break;
                }
                lost.tick(&mut schedule, &[]);
            }
            assert!(trip_phase(&lost, depot).is_none(), "crew loss at {phase:?}");
            assert_eq!(
                lost.world.humans[crew[1]].location,
                Location::Building(depot)
            );
            if phases_with_patient.contains(&phase) {
                assert_eq!(lost.world.humans[patient].location, Location::Outside);
                assert_eq!(
                    lost.world.humans[patient].trans.pos,
                    lost.map().get(depot).unwrap().door_pos
                );
                assert_eq!(
                    lost.read::<Conditions>().case(patient).unwrap().status,
                    CaseStatus::Waiting
                );
            }
        }
        while elapsed_tick(&treatment) <= until {
            treatment.tick(&mut schedule, &[]);
        }
        assert!(matches!(
            treatment.read::<Conditions>().case(patient).unwrap().status,
            CaseStatus::Recovering { .. }
        ));
        assert_eq!(treatment.read::<Conditions>().occupied_beds(depot), 0);
    }

    fn separate_destination() -> (
        TestCtx,
        BuildingID,
        BuildingID,
        RoadID,
        HumanID,
        [HumanID; 2],
        Vec<HumanID>,
    ) {
        let (mut city, home, depot, patient, crew) = ambulance_city();
        let road = city
            .g
            .map()
            .roads()
            .values()
            .find(|road| road.points().first().y == 410. && road.points().last().y == 410.)
            .unwrap()
            .id;
        let destination = city
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(220., 379.), Vec2::Y, 20., 20.),
                BuildingKind::GoodsCompany(GoodsCompanyID::new("clinic")),
                BuildingGen::NoWalkway {
                    door_pos: vec2(0., 9.),
                },
                None,
                Some(road),
            )
            .unwrap();
        city.g.write::<BuildingInfos>().insert(destination);
        let spec = clinic_at(&city.g, depot).unwrap().2;
        let mut holders = Vec::new();
        for slot in 0..spec.beds as u16 {
            let house = city.build_house_near(vec2(110. + f32::from(slot) * 28., 386.));
            let holder = spawn_human(&mut city.g, house).unwrap();
            Conditions::register_case(
                &city.g,
                holder,
                Severity::Mild,
                CaseOrigin::Illness { site: home },
            );
            occupy_bed(
                &mut city.g,
                holder,
                BedRef {
                    clinic: depot,
                    slot,
                },
            );
            holders.push(holder);
        }
        (city, depot, destination, road, patient, crew, holders)
    }

    #[test]
    fn p9b_2b_fix_separate_destination_closure_and_recovery_cuts() {
        use ServiceTripPhase::*;
        let (mut city, depot, destination, _, patient, crew, holders) = separate_destination();
        let mut schedule = ambulance_schedule();
        reach_phase(&mut city.g, &mut schedule, depot, Outbound);
        let mut before_pickup = reopen(&city.g);
        assert!(remove_site(&mut before_pickup, destination));
        crate::souls::lifecycle::closure_update(&mut before_pickup);
        drain_commands(&mut before_pickup);
        assert_eq!(trip_phase(&before_pickup, depot), Some(Returning));
        assert_eq!(
            reopen(&before_pickup)
                .read::<Conditions>()
                .case(patient)
                .unwrap()
                .status,
            CaseStatus::Waiting
        );

        reach_phase(&mut city.g, &mut schedule, depot, LeavingScene);
        let spec = clinic_at(&city.g, depot).unwrap().2;
        for (slot, holder) in holders.into_iter().enumerate() {
            let bed = BedRef {
                clinic: depot,
                slot: slot as u16,
            };
            let mut case = *city.g.read::<Conditions>().case(holder).unwrap();
            case.treated = false;
            if case.status.bed() == Some(bed) {
                city.g
                    .write::<Conditions>()
                    .admit(holder, case, bed, spec, elapsed_tick(&city.g));
            } else {
                city.g.write::<Conditions>().write_case(holder, case);
                occupy_bed(&mut city.g, holder, bed);
            }
        }
        assert_eq!(
            city.g
                .read::<Conditions>()
                .case(patient)
                .unwrap()
                .status
                .bed()
                .unwrap()
                .clinic,
            destination
        );
        assert!(remove_site(&mut city.g, destination));
        crate::souls::lifecycle::closure_update(&mut city.g);
        drain_commands(&mut city.g);
        assert_eq!(trip_phase(&city.g, depot), Some(Unloading));
        assert_eq!(city.g.read::<Conditions>().occupied_beds(destination), 0);
        let mut cuts = Vec::new();
        for phase in [Unloading, Returning, Docking] {
            reach_phase(&mut city.g, &mut schedule, depot, phase);
            let status = city.g.read::<Conditions>().case(patient).unwrap().status;
            assert!(
                matches!(status, CaseStatus::ReturningAboard { .. }),
                "{phase:?}: {status:?}"
            );
            cuts.push((phase, reopen(&city.g)));
        }
        fn finish(
            sim: &mut Simulation,
            schedule: &mut crate::utils::scheduler::SeqSchedule,
            depot: BuildingID,
        ) {
            for _ in 0..TRIP_FIXTURE_TICKS {
                if trip_phase(sim, depot).is_none() {
                    return;
                }
                sim.tick(schedule, &[]);
            }
            panic!("unfinished recovery");
        }
        finish(&mut city.g, &mut schedule, depot);
        let expected = city.g.hashes();
        for (phase, mut cut) in cuts {
            let mut lost = reopen(&cut);
            finish(&mut cut, &mut schedule, depot);
            assert_eq!(cut.hashes(), expected, "recovery reload at {phase:?}");
            despawn_human(&mut lost, crew[0]);
            drain_commands(&mut lost);
            let mut lost = reopen(&lost);
            finish(&mut lost, &mut schedule, depot);
            assert_eq!(lost.world.humans[patient].location, Location::Outside);
            assert_eq!(
                lost.world.humans[patient].trans.pos,
                lost.map().get(depot).unwrap().door_pos
            );
            assert_eq!(
                lost.read::<Conditions>().case(patient).unwrap().status,
                CaseStatus::Waiting
            );
            assert_eq!(lost.read::<Conditions>().occupied_beds(destination), 0);
        }
    }

    #[test]
    fn p9b_2b_r2_destination_demolition_during_handover_can_be_saved() {
        use crate::souls::{demolition::demolition_quote, lifecycle};
        use crate::world_command::{CommandOutcomes, WorldCommand};

        let (mut city, depot, destination, _, patient, _, _) = separate_destination();
        let mut schedule = ambulance_schedule();
        reach_phase(
            &mut city.g,
            &mut schedule,
            depot,
            ServiceTripPhase::Handover,
        );
        assert_eq!(
            city.g
                .read::<Conditions>()
                .case(patient)
                .unwrap()
                .status
                .bed()
                .unwrap()
                .clinic,
            destination
        );
        let spec = clinic_at(&city.g, depot).unwrap().2;
        assert!(city
            .g
            .read::<Conditions>()
            .available_bed(depot, spec)
            .is_some());
        let quote = demolition_quote(&city.g, destination).unwrap().quote;
        city.g.apply_commands([&WorldCommand::MapStartDemolition {
            site: destination,
            quote,
        }]);
        city.g
            .read::<CommandOutcomes>()
            .demolition(0)
            .unwrap()
            .unwrap();
        assert!(!city.g.map().is_open_site(destination));
        assert!(city
            .g
            .read::<lifecycle::ClosureSweeps>()
            .pending_site(destination));

        let mut resumed = reopen(&city.g);
        let mut diverted = false;
        for _ in 0..TRIP_FIXTURE_TICKS {
            for sim in [&mut city.g, &mut resumed] {
                lifecycle::closure_update(sim);
                drain_commands(sim);
                sim.tick(&mut schedule, &[]);
            }
            let status = city.g.read::<Conditions>().case(patient).unwrap().status;
            if !diverted {
                let expected = city.g.hashes();
                assert_eq!(resumed.hashes(), expected);
                resumed = Simulation::decode_snapshot(&Bincode::encode(&city.g).unwrap()).unwrap();
                assert_eq!(resumed.hashes(), expected);
                diverted = status.bed().is_some_and(|bed| bed.clinic == depot)
                    && !city
                        .g
                        .read::<lifecycle::ClosureSweeps>()
                        .pending_site(destination);
            }
            if matches!(status, CaseStatus::InCare { clinic, .. } if clinic == depot) {
                assert!(diverted);
                assert_eq!(city.g.hashes(), resumed.hashes());
                assert!(!city
                    .g
                    .read::<lifecycle::ClosureSweeps>()
                    .pending_site(destination));
                assert_eq!(city.g.read::<Conditions>().occupied_beds(destination), 0);
                return;
            }
        }
        panic!("the patient was not diverted to the available bed");
    }

    #[test]
    fn p9b_2b_fix_handover_road_cut_can_be_saved() {
        let (mut city, depot, destination, road, patient, _, _) = separate_destination();
        let mut schedule = ambulance_schedule();
        reach_phase(
            &mut city.g,
            &mut schedule,
            depot,
            ServiceTripPhase::Handover,
        );
        assert_eq!(
            city.g
                .read::<Conditions>()
                .case(patient)
                .unwrap()
                .status
                .bed()
                .unwrap()
                .clinic,
            destination
        );
        city.g
            .apply_commands([&crate::world_command::WorldCommand::MapRemoveRoad(road)]);
        assert!(city.g.map().get(road).is_none());
        assert_eq!(
            trip_phase(&city.g, depot),
            Some(ServiceTripPhase::Unloading)
        );
        let mut resumed = reopen(&city.g);
        for _ in 0..2 * UNLOAD_TIMEOUT {
            resumed.tick(&mut schedule, &[]);
        }
        assert!(!matches!(
            resumed.read::<Conditions>().case(patient).unwrap().status,
            CaseStatus::InCare { .. }
        ));
    }

    #[test]
    fn p9b_2b_full_handover_diverts_to_another_clinic() {
        use ServiceTripPhase::Handover;
        let (mut city, _, depot, patient, _) = ambulance_city();
        let mut schedule = ambulance_schedule();
        for _ in 0..TRIP_FIXTURE_TICKS {
            if trip_phase(&city.g, depot) == Some(Handover) {
                break;
            }
            city.g.tick(&mut schedule, &[]);
        }
        assert_eq!(trip_phase(&city.g, depot), Some(Handover));
        let status = city.g.read::<Conditions>().case(patient).unwrap().status;
        let old_bed = status.bed().unwrap();
        assert_eq!(old_bed.clinic, depot);
        let road = city.g.map().get(depot).unwrap().connected_road;
        let alternate = city
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(320., 147.), Vec2::Y, 20., 20.),
                BuildingKind::GoodsCompany(GoodsCompanyID::new("clinic")),
                BuildingGen::NoWalkway {
                    door_pos: vec2(0., -9.),
                },
                None,
                road,
            )
            .unwrap();
        city.g.write::<BuildingInfos>().insert(alternate);
        let home = city.g.world.humans[patient].home.house;
        let spec = clinic_at(&city.g, depot).unwrap().2;
        // Transfer the indexed reservation to model a bed lost at handover.
        city.g
            .write::<Conditions>()
            .release_bed(&city.g, patient, status);
        for slot in 0..spec.beds as u16 {
            let house = city.build_house_near(vec2(110. + f32::from(slot) * 28., 386.));
            let holder = spawn_human(&mut city.g, house).unwrap();
            Conditions::register_case(
                &city.g,
                holder,
                Severity::Mild,
                CaseOrigin::Illness { site: home },
            );
            occupy_bed(
                &mut city.g,
                holder,
                BedRef {
                    clinic: depot,
                    slot,
                },
            );
        }
        city.g.tick(&mut schedule, &[]);
        assert_eq!(
            city.g.read::<Conditions>().occupied_beds(depot),
            spec.beds as usize
        );
        assert!(matches!(
            city.g.read::<Conditions>().case(patient).unwrap().status,
            CaseStatus::Boarded { bed, .. } if bed.clinic == alternate
        ));
        let mut sim = reopen(&city.g);
        for _ in 0..TRIP_FIXTURE_TICKS {
            if matches!(
                sim.read::<Conditions>().case(patient).unwrap().status,
                CaseStatus::InCare { .. }
            ) {
                break;
            }
            sim.tick(&mut schedule, &[]);
        }
        let status = sim.read::<Conditions>().case(patient).unwrap().status;
        assert!(
            matches!(status, CaseStatus::InCare { clinic, .. } if clinic == alternate),
            "{status:?}"
        );
        assert_eq!(
            sim.world.humans[patient].location,
            Location::Building(alternate)
        );
    }

    #[test]
    fn p9b_2b_move_then_departure_preserves_both_owed_illness_draws() {
        let (mut city, first, departed) = city();
        let second = city.build_house_near(vec2(300., 90.));
        let survivor = spawn_human(&mut city.g, second).unwrap();
        let minute = |site| {
            let bucket = u64::from(crate::souls::events::cohort_key(site).0);
            if bucket == 0 {
                60
            } else {
                bucket
            }
        };
        let (a, b) = (minute(first), minute(second));
        assert!(a < b);
        let binomial = |count, minute| {
            demand::Binomial::new(
                count,
                demand::rate_threshold(
                    PERSON_HOURLY_ONSET * minute * TICKS_PER_MINUTE,
                    NonZeroU64::new(RATE_DENOMINATOR.get() * TICKS_PER_HOUR).unwrap(),
                ),
            )
        };
        let origin_single = binomial(1, a);
        let destination_single = binomial(1, b);
        let destination_pair = binomial(2, b);
        let seed = (0..)
            .find(|&seed| {
                origin_single.cases(seed, a / 60, first) == 1
                    && destination_single.cases(seed, b / 60, second) == 0
                    && destination_pair.cases(seed, b / 60, second) == 1
                    && demand::selected_resident(seed, b / 60, second, 0, 2) == Some(1)
            })
            .unwrap();
        let accrue = |sim: &Simulation| {
            accrue_with_seed(sim, &mut WasteBook::default(), seed, |_, _| {});
        };
        let at = |sim: &Simulation, tick| {
            set_elapsed(sim, Tick(tick));
            ServiceDemand::advance_clock(sim);
        };
        ServiceDemand::enable(&city.g);
        let mut reference = reopen(&city.g);
        for (sim, on_time) in [(&mut reference, true), (&mut city.g, false)] {
            at(sim, a * TICKS_PER_MINUTE);
            if on_time {
                accrue(sim);
                assert!(sim.read::<Conditions>().is_sick(departed));
            }
            at(sim, a * TICKS_PER_MINUTE + 1);
            sim.write::<BuildingInfos>()
                .add_resident(second, SoulID::Human(departed));
            sim.world
                .edit_human(departed, |human| human.home.house = second);
            at(sim, b * TICKS_PER_MINUTE);
            if on_time {
                accrue(sim);
            }
            at(sim, b * TICKS_PER_MINUTE + 1);
            despawn_human(sim, departed);
            drain_commands(sim);
        }
        let resumed = reopen(&city.g);
        for sim in [&reference, &city.g, &resumed] {
            accrue(sim);
            let cases = sim.read::<Conditions>();
            assert!(!cases.is_sick(survivor));
            assert_eq!(cases.ledger().lost, 1);
        }
        assert_eq!(reference.hashes(), city.g.hashes());
        assert_eq!(reference.hashes(), resumed.hashes());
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
        let save = Bincode::encode(&sim).unwrap();
        assert!(Simulation::decode_snapshot(&save)
            .err()
            .unwrap()
            .to_string()
            .contains("health case has no ambulance trip"));
        assert!(Conditions::requeue(&sim, patient, trip));
        occupy_bed(&mut sim, patient, bed);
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
        // The two rosters deliberately share the same hires (an attendance input
        // for both companies), which no tiered job book can represent: one worker
        // holds a single assignment. This fixture pins the attendance/capacity
        // interaction, not the book, so it runs as a legacy households-off city
        // (the P10-A ruling for hand-staffed fixtures).
        city.g.deactivate_households();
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
            assert!(Conditions::register_case(
                &city.g,
                occupant,
                Severity::Severe,
                CaseOrigin::Illness { site: house }
            ));
            occupy_bed(&mut city.g, occupant, BedRef { clinic, slot });
            assigned.push(occupant);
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
        free_fixture_bed(&sim, assigned[3]);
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
            occupy_bed(&mut city.g, holder, BedRef { clinic: full, slot });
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
    fn s0_clinic_estimate_follows_the_walk_in_cursor_even_when_a_later_clinic_is_closer() {
        let (mut city, home, patient) = city();
        let (first, _) = company(&mut city.g, 285., "clinic");
        let (nearer, _) = company(&mut city.g, 195., "clinic");
        assert!(first < nearer);
        let origin = route_position(&city.g, patient);
        assert!(
            origin.distance2(clinic_at(&city.g, nearer).unwrap().0)
                < origin.distance2(clinic_at(&city.g, first).unwrap().0)
        );
        assert!(Conditions::register_case(
            &city.g,
            patient,
            Severity::Mild,
            CaseOrigin::Illness { site: home }
        ));
        update(&mut city.g);
        let target = city
            .g
            .read::<Conditions>()
            .case(patient)
            .unwrap()
            .walk_in_clinic();
        assert_eq!(target, Some(first));
        let estimates = crate::map_dynamic::coverage_telemetry::clinic_estimates(&city.g, 10);
        assert_eq!(estimates[&first].catchment_pop, 1);
        assert_eq!(estimates[&nearer].catchment_pop, 0);
    }

    #[test]
    fn s0_full_clinic_advances_only_one_candidate_per_callback() {
        let (mut city, home, patient) = city();
        let (first, _) = company(&mut city.g, 195., "clinic");
        let (second, _) = company(&mut city.g, 245., "clinic");
        let (last, _) = company(&mut city.g, 295., "clinic");
        assert!(first < second && second < last);
        // Only the vacancy index is consulted by the walk-in search.
        for clinic in [first, second] {
            let spec = clinic_at(&city.g, clinic).unwrap().2;
            for slot in 0..spec.beds as u16 {
                city.g
                    .write::<Conditions>()
                    .index_bed(BedRef { clinic, slot }, patient);
            }
        }
        assert!(Conditions::register_case(
            &city.g,
            patient,
            Severity::Mild,
            CaseOrigin::Illness { site: home }
        ));
        for (tick, cursor, target) in [(0, first, first), (1, second, first), (2, last, last)] {
            set_elapsed(&city.g, Tick(tick));
            update(&mut city.g);
            let case = *city.g.read::<Conditions>().case(patient).unwrap();
            assert_eq!(case.clinic_after, Some(cursor));
            assert_eq!(case.walk_in_clinic(), Some(target), "callback {tick}");
        }
        let estimates = crate::map_dynamic::coverage_telemetry::clinic_estimates(&city.g, 10);
        assert_eq!(estimates[&last].catchment_pop, 1);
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
                occupy_bed(&mut city.g, holder, BedRef { clinic, slot });
                if clinic == second && slot == 0 {
                    release = Some(holder);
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
        let holder = release.unwrap();
        free_fixture_bed(&city.g, holder);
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
            assert!(Conditions::register_case(
                &city.g,
                person,
                Severity::Severe,
                CaseOrigin::Illness { site: home }
            ));
            occupy_bed(&mut city.g, person, bed);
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
