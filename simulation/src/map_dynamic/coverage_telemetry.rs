//! S0 service-coverage telemetry (SERVICE-COVERAGE design r3 §13, item 1–2).
//!
//! Identity-neutral scaffolding for the v0.17 response-time model: integer
//! response times, an eligibility/crew-complete cache, a pre-prevention
//! split-demand planner and the clinic stream estimator. Everything here is
//! read-only: no value computed in this module feeds scores, dispatch, the
//! economy or the RNG, and every cached field is `#[serde(skip)]` on the
//! owning struct, so save hashes and resumed runs are unchanged.
//!
//! The arithmetic follows the r3 integer spec (§3): fixed-point decimetres,
//! ordered quality thresholds, largest-remainder shares to permille, and
//! `ρ_pm = round_half_up(M·B/(60·U))` pinned to 338 for M=900, B=45, U=2.

// S0 ships the machinery only (design §13); the planner/inspector that
// consumes the split-demand + clinic estimators lands in S1, so the not-yet
// wired helpers below are intentionally dead in the lib build until then.
#![allow(dead_code)]

use std::collections::{BTreeMap, BTreeSet};

use geom::Vec2;
use prototypes::{try_prototype, CareServiceSpec, ServiceID};

use crate::map::{Building, BuildingID};
use crate::Simulation;

/// Full quality at or below this many response seconds.
pub const T_FULL_S: u32 = 240;
/// Zero quality at or above this many response seconds.
pub const T_ZERO_S: u32 = 720;
/// Fitted effective driving speed in decimetres per second (750 m/min).
/// Placeholder for the measurement-harness fit (S0 item 3); asserted ≥ 1 m/min.
pub const V_EFF_DM_PER_S: u32 = 125;
/// Fire busy time per call, minutes (services.lua `B_fire`).
pub const B_FIRE_MIN: u32 = 45;
/// Severe-case share of health onsets, permille (health.rs severity table).
pub const SEVERE_PERMILLE: u32 = 50;
/// Baseline health onset multiplier; overflowing cities use three (§5, applied once).
pub const OVERFLOW_BASE: u32 = 2;
pub const OVERFLOW_LOADED: u32 = 3;
/// Per-resident hourly health onset, per 10 000 (health.rs `PERSON_HOURLY_ONSET`).
pub const ONSET_PER_RESIDENT: u32 = 6;

/// Travel seconds for a network distance, rounded up at [`V_EFF_DM_PER_S`].
pub fn response_seconds(distance_dm: u32) -> u32 {
    distance_dm.div_ceil(V_EFF_DM_PER_S)
}

/// Ordered-threshold quality, truncated: `t ≤ T_FULL → 1000`, `t ≥ T_ZERO → 0`,
/// linear in between with saturating subtraction on the time term only.
pub fn quality(t_s: u32) -> u32 {
    if t_s <= T_FULL_S {
        return 1000;
    }
    if t_s >= T_ZERO_S {
        return 0;
    }
    (T_ZERO_S - t_s).saturating_mul(1000) / (T_ZERO_S - T_FULL_S)
}

/// Soft-knee availability `10^6/(1000+ρ)`, truncated. `U = 0` callers pass the
/// sentinel [`RHO_SATURATED`] so availability collapses to 0 exactly.
pub const RHO_SATURATED: u32 = u32::MAX;

pub fn availability(rho_pm: u32) -> u32 {
    (1_000_000u128 / u128::from(1000 + rho_pm.min(RHO_SATURATED - 1000))) as u32
}

/// Utilisation `ρ_pm = round_half_up(M·B/(60·U))` in u128 after summation.
/// `U = 0` has no utilisation: return [`RHO_SATURATED`] (availability 0 → E = 0).
pub fn utilisation_permille(milli_calls: u32, busy_minutes: u32, crews_complete: u16) -> u32 {
    if crews_complete == 0 {
        return RHO_SATURATED;
    }
    let units = u128::from(crews_complete) * 60;
    let numerator = 2 * u128::from(milli_calls) * u128::from(busy_minutes) + units;
    let rho = numerator / (2 * units);
    u32::try_from(rho).unwrap_or(u32::MAX)
}

/// Demand shares by largest remainder to permille, Σ = 1000 exactly when the
/// total weight is positive; ties go to the ascending [`BuildingID`]. Zero
/// total weight yields no shares at all (no division, E = 0 downstream).
pub fn split_shares(weights: &[(BuildingID, u32)]) -> BTreeMap<BuildingID, u32> {
    let mut sorted: Vec<_> = weights.iter().copied().collect();
    sorted.sort_unstable_by_key(|&(id, _)| id);
    let total: u64 = sorted.iter().map(|&(_, w)| u64::from(w)).sum();
    if total == 0 {
        return BTreeMap::new();
    }
    let mut shares: BTreeMap<BuildingID, u32> = BTreeMap::new();
    let mut assigned = 0u32;
    let mut remainders: Vec<(u128, BuildingID)> = Vec::with_capacity(sorted.len());
    for &(id, weight) in &sorted {
        let exact = u128::from(weight) * 1000;
        let floor = (exact / u128::from(total)) as u32;
        shares.insert(id, floor);
        assigned += floor;
        remainders.push((exact % u128::from(total), id));
    }
    // Largest remainder first; equal remainders keep ascending BuildingID.
    remainders.sort_unstable_by(|a, b| b.0.cmp(&a.0).then(a.1.cmp(&b.1)));
    let mut left = 1000u32 - assigned;
    for (_, id) in remainders {
        if left == 0 {
            break;
        }
        *shares.get_mut(&id).unwrap() += 1;
        left -= 1;
    }
    debug_assert_eq!(shares.values().sum::<u32>(), 1000);
    shares
}

/// `E_pm = Σ s_i·q_i·a_i / 10^6`, truncated; wide products in u128.
pub fn score_permille(parts: &[(u32, u32, u32)]) -> u32 {
    let total: u128 = parts
        .iter()
        .map(|&(s, q, a)| u128::from(s) * u128::from(q) * u128::from(a))
        .sum();
    (total / 1_000_000) as u32
}

/// Pre-prevention ignition rate of one site in micro-calls/hour: the events.rs
/// threshold with prevention pinned to zero, `(50 + pollution)/(50·denominator)`
/// per hour. Pollution is the only input, so demand stays exogenous (§4).
pub fn site_micro_calls(pollution: u64, denominator: u32) -> u64 {
    let denominator = u128::from(denominator.max(1));
    let rate = u128::from(50 + pollution.min(100)) * 1_000_000 / (50 * denominator);
    rate.min(u128::from(u64::MAX)) as u64
}

/// Round micro-calls/hour to milli-calls/hour once per provider (half-up).
pub fn milli_calls(micro: u64) -> u32 {
    u32::try_from((micro + 500) / 1000).unwrap_or(u32::MAX)
}

/// One provider's cached eligibility and crew-complete capacity (U).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ProviderCapacity {
    /// Complete on-shift crews with a live vehicle; committed crews count once.
    pub crews_complete: u16,
    /// Connected to the road network.
    pub road_connected: bool,
    /// Powered: on a network that is not blacked out.
    pub powered: bool,
    /// True when the count is a stand-in for crew-complete units (police cars
    /// until S3); the inspector labels these rows "proxy" (coordinator §10).
    pub proxy: bool,
}

impl ProviderCapacity {
    /// Eligibility gate for the planner: reach filters already hold for cached
    /// providers (road, blackout, search radius); the crew gate is `U ≥ 1`.
    pub fn eligible(&self) -> bool {
        self.crews_complete > 0 && self.road_connected && self.powered
    }
}

/// Persistent per-provider search state for an interrupted telemetry pass
/// (S0 fix round, review item 2): the pending (distance, node) frontier and
/// the visited distances. The next pass resumes these instead of restarting
/// from the provider door — a budget-exhausted pass can no longer re-expand
/// the same frontier forever. Empty once a pass completes.
#[derive(Clone, Debug, Default)]
pub struct ScanFrontier {
    /// Pending nodes in arbitrary order (rebuilt as a min-heap on resume).
    pub pending: Vec<(u32, crate::map::IntersectionID)>,
    /// Best distance seen per intersection, insertion order.
    pub visited: Vec<(crate::map::IntersectionID, u32)>,
}

/// Identity of the map state a scan result belongs to (round-3 item 3): the
/// directed route revision. Any geometry change invalidates both [`ScanState`]
/// variants; an occupancy-only refresh leaves it intact.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ScanEpoch {
    /// Map-geometry epoch (round-3 item 2): the route-topology generation.
    /// Address/power re-stamps are not geometry and never invalidate.
    pub topology: (u64, u64),
}

/// Per-provider scan state (round-3 item 3): a provider whose search finished
/// within the work cap stays `Complete` — untouched on later refreshes until
/// its epoch is invalidated; a budget-exhausted provider keeps its interrupted
/// frontier as `Partial`, and only Partial providers advance on a refresh.
#[derive(Clone, Debug)]
pub enum ScanState {
    Complete { epoch: ScanEpoch },
    Partial {
        frontier: ScanFrontier,
        epoch: ScanEpoch,
    },
}

/// Telemetry for one service kind, rebuilt by its coverage pass. Never
/// serialized (`#[serde(skip)]` on [`crate::map_dynamic::CoverageGrid`]).
#[derive(Clone, Debug, Default)]
pub struct KindTelemetry {
    /// Per-provider scan state (round-3 item 3): Complete providers are
    /// untouched until their epoch is invalidated; Partial ones resume.
    pub scan: BTreeMap<BuildingID, ScanState>,
    /// (provider, site) → network distance in decimetres within the pass radius.
    pub response: BTreeMap<(BuildingID, BuildingID), u32>,
    /// Per-provider eligibility and crew-complete capacity.
    pub capacity: BTreeMap<BuildingID, ProviderCapacity>,
    /// Input stamps the cached distances were measured at (§8 invalidation).
    pub topology: (u64, u64),
    pub addresses: u64,
    pub occupancy: u64,
    /// Passes that (re)measured distances; occupancy-only refreshes reuse them.
    pub distance_passes: u32,
    /// Coverage passes run for this kind since load.
    pub capacity_passes: u32,
    /// Split-demand plan computed from the cache on the last pass (S0 §6
    /// planner output; the inspector reads the summed calls/hour from it).
    pub plan: DemandPlan,
}

impl KindTelemetry {
    /// True when at least one provider's search is still interrupted (a
    /// budget-exhausted [`ScanState::Partial`]); a fully Complete cache is
    /// never re-measured until its epoch is invalidated.
    pub fn partial(&self) -> bool {
        self.scan
            .values()
            .any(|state| matches!(state, ScanState::Partial { .. }))
    }
}

/// A site's pre-prevention demand split over eligible providers.
#[derive(Clone, Debug, Default)]
pub struct SitePlan {
    pub site: BuildingID,
    /// Micro-calls/hour (pollution only, prevention pinned to zero).
    pub lambda_micro: u64,
    /// Provider → permille share; Σ = 1000 when any weight is positive.
    pub shares: BTreeMap<BuildingID, u32>,
    /// Per-provider quality and the site's E against each provider alone.
    pub detail: BTreeMap<BuildingID, (u32, u32)>,
}

/// A provider's aggregated plan: demand taken, utilisation and availability.
#[derive(Clone, Debug, Default)]
pub struct ProviderPlan {
    pub provider: BuildingID,
    pub lambda_micro: u64,
    pub rho_pm: u32,
    pub availability: u32,
    /// Demand-weighted site E across the sites this provider serves.
    pub e_permille: u32,
}

/// Per-provider split-demand plan for a kind (Fire for now).
#[derive(Clone, Debug, Default)]
pub struct DemandPlan {
    pub sites: Vec<SitePlan>,
    pub providers: BTreeMap<BuildingID, ProviderPlan>,
}

fn provider_capacity(sim: &Simulation, building: &Building) -> ProviderCapacity {
    let road_connected = building.connected_road.is_some();
    let map = sim.map();
    let powered = !map.electricity.net_id(building.id).is_some_and(|net| {
        sim.read::<crate::map_dynamic::ElectricityFlow>()
            .blackout(net)
    });
    ProviderCapacity {
        crews_complete: 0,
        road_connected,
        powered,
        proxy: false,
    }
}

/// The crew-complete capacity cache for one provider building, by kind.
///
/// Fire reads the live roster; police and health report their vehicle counts
/// as a labelled proxy until crime-driven calls and ambulance rosters land.
pub fn provider_capacity_for(
    sim: &Simulation,
    kind: prototypes::ServiceKind,
    building: &Building,
) -> ProviderCapacity {
    let mut capacity = provider_capacity(sim, building);
    let Some(proto) = building
        .kind
        .as_goods_company()
        .and_then(|kind| try_prototype(ServiceID::from(kind)))
    else {
        return capacity;
    };
    if proto.service_kind != kind {
        return capacity;
    }
    capacity.crews_complete = match kind {
        prototypes::ServiceKind::Fire => {
            crate::services::fire::telemetry_crews_complete(sim, building.id)
        }
        // Proxy until S3: station cars stand in for crew-complete units.
        prototypes::ServiceKind::Police => {
            capacity.proxy = true;
            proto
                .patrol
                .map_or(0, |patrol| patrol.cars.min(u16::MAX as u32) as u16)
        }
        // Transport units: live ambulance crews with an intact bay, not the
        // nominal bay count (S0 fix round: U counts what can roll).
        prototypes::ServiceKind::Health => {
            crate::services::health::telemetry_crews_complete(sim, building.id)
        }
        _ => 0,
    };
    capacity
}

/// Split-demand plan over the cached response times (pre-prevention).
///
/// Sites are the burnable cohort including empty sites (§4); λ uses pollution
/// only. Providers enter with a cached time below `T_ZERO_S` and an eligible
/// crew-complete cache; shares go by largest remainder per site.
pub fn demand_plan(sim: &Simulation, kind: prototypes::ServiceKind) -> DemandPlan {
    let grid = sim.read::<crate::map_dynamic::CoverageGrid>();
    let Some(telemetry) = grid.kind_telemetry(kind) else {
        return DemandPlan::default();
    };
    demand_plan_with(sim, kind, telemetry)
}

/// The same plan from an explicitly passed telemetry entry: the coverage pass
/// holds the grid write borrow while refreshing, so it cannot re-read the grid.
pub(crate) fn demand_plan_with(
    sim: &Simulation,
    kind: prototypes::ServiceKind,
    telemetry: &KindTelemetry,
) -> DemandPlan {
    if kind != prototypes::ServiceKind::Fire || telemetry.capacity.is_empty() {
        return DemandPlan::default();
    }
    let denominator = try_prototype(ServiceID::new("fire-station"))
        .and_then(|proto| proto.fire)
        .map_or(20_000, |fire| fire.ignition_hourly_denominator);
    let map = sim.map();
    let environment = sim.read::<crate::map_dynamic::EnvGrid>();

    // Providers with an eligible, non-zero crew-complete cache.
    let providers: BTreeSet<BuildingID> = telemetry
        .capacity
        .iter()
        .filter(|(_, capacity)| capacity.eligible())
        .map(|(id, _)| *id)
        .collect();
    if providers.is_empty() {
        return DemandPlan::default();
    }

    let mut buildings: Vec<&Building> = map.buildings().values().collect();
    buildings.sort_unstable_by_key(|building| building.id);
    let mut sites: Vec<(BuildingID, u64, Vec<(BuildingID, u32)>)> = Vec::new();
    for building in buildings {
        if !crate::souls::events::can_burn(building.kind) || building.is_abandoned_growable() {
            continue;
        }
        let pollution = environment
            .pollution_at(building.obb.center())
            .clamp(0.0, 100.0) as u64;
        let lambda_micro = site_micro_calls(pollution, denominator);
        let distances: Vec<(BuildingID, u32)> = providers
            .iter()
            .filter_map(|provider| {
                telemetry
                    .response
                    .get(&(*provider, building.id))
                    .map(|&distance_dm| (*provider, distance_dm))
            })
            .collect();
        sites.push((building.id, lambda_micro, distances));
    }
    split_demand(&sites, &telemetry.capacity, B_FIRE_MIN)
}

/// Pure split-demand aggregation over fixed inputs — the testable core of the
/// planner (no simulation state): per site, `(site, λ_micro, distances)` with
/// each eligible provider's cached decimetre distance; per provider, its
/// eligibility cache; busy minutes are uniform per kind. Deterministic:
/// equal inputs produce equal plans.
pub fn split_demand(
    sites: &[(BuildingID, u64, Vec<(BuildingID, u32)>)],
    capacities: &BTreeMap<BuildingID, ProviderCapacity>,
    busy_minutes: u32,
) -> DemandPlan {
    let mut plan = DemandPlan::default();
    let providers: Vec<BuildingID> = capacities
        .iter()
        .filter(|(_, capacity)| capacity.eligible())
        .map(|(id, _)| *id)
        .collect();
    if providers.is_empty() {
        return plan;
    }
    let eligible: BTreeSet<BuildingID> = providers.iter().copied().collect();

    let mut lambda_by_provider: BTreeMap<BuildingID, u128> = BTreeMap::new();
    for (site, lambda_micro, distances) in sites {
        let weights: Vec<(BuildingID, u32)> = distances
            .iter()
            .filter(|(provider, _)| eligible.contains(provider))
            .filter_map(|&(provider, distance_dm)| {
                let t_s = response_seconds(distance_dm);
                (t_s < T_ZERO_S).then_some((provider, T_ZERO_S - t_s))
            })
            .collect();
        let shares = split_shares(&weights);
        let mut detail = BTreeMap::new();
        for (provider, share) in &shares {
            let distance_dm = distances
                .iter()
                .find(|&&(p, _)| p == *provider)
                .map_or(0, |&(_, distance)| distance);
            let t_s = response_seconds(distance_dm);
            detail.insert(*provider, (t_s, quality(t_s)));
            let entry = lambda_by_provider.entry(*provider).or_default();
            *entry += u128::from(*share) * u128::from(*lambda_micro);
        }
        plan.sites.push(SitePlan {
            site: *site,
            lambda_micro: *lambda_micro,
            shares,
            detail,
        });
    }

    // Aggregate per provider: micro-calls/hour, then ρ, availability and the
    // demand-weighted site E.
    for provider in providers {
        let lambda_micro = (lambda_by_provider.get(&provider).copied().unwrap_or(0) / 1000)
            .min(u128::from(u64::MAX)) as u64;
        let capacity = capacities[&provider];
        let rho = utilisation_permille(
            milli_calls(lambda_micro),
            busy_minutes,
            capacity.crews_complete,
        );
        let availability = availability(rho);
        // Demand-weighted site E: Σ(share·λ·q·a) / (1000·Σ(share·λ)), which
        // reduces to q·a/1000 for a single provider on a single site (§2.6).
        let mut numerator = 0u128;
        let mut denominator = 0u128;
        for site in &plan.sites {
            let Some(&share) = site.shares.get(&provider) else {
                continue;
            };
            if share == 0 {
                continue;
            }
            let quality = site.detail[&provider].1;
            numerator += u128::from(share)
                * u128::from(site.lambda_micro)
                * u128::from(quality)
                * u128::from(availability);
            denominator += u128::from(share) * u128::from(site.lambda_micro);
        }
        let e_permille = if denominator == 0 {
            0
        } else {
            (numerator / (1000 * denominator)).min(u128::from(u32::MAX)) as u32
        };
        plan.providers.insert(
            provider,
            ProviderPlan {
                provider,
                lambda_micro,
                rho_pm: rho,
                availability,
                e_permille,
            },
        );
    }
    plan
}

/// Clinic stream estimate for one clinic (§5): bed stream from allocated
/// in-catchment onsets, ambulance stream from eligible severe requests, each
/// with its own ρ. Pollution and waste overflow are sampled at the home —
/// never at the clinic — and the overflow factor applies exactly once.
pub fn clinic_estimates(
    sim: &Simulation,
    transport_minutes: u32,
) -> BTreeMap<BuildingID, ClinicEstimate> {
    let map = sim.map();
    let environment = sim.read::<crate::map_dynamic::EnvGrid>();
    let waste = sim.read::<crate::services::garbage::WasteBook>();
    let infos = sim.read::<crate::map_dynamic::BuildingInfos>();
    // Clinics with a care spec, ascending BuildingID.
    let mut clinics: Vec<(BuildingID, Vec2, f32, CareServiceSpec)> = Vec::new();
    let mut buildings: Vec<&Building> = map.buildings().values().collect();
    buildings.sort_unstable_by_key(|building| building.id);
    for building in &buildings {
        let Some(found) = building
            .kind
            .as_goods_company()
            .and_then(|kind| try_prototype(ServiceID::from(kind)))
            .filter(|proto| proto.service_kind == prototypes::ServiceKind::Health)
        else {
            continue;
        };
        let Some(care) = found.care else {
            continue;
        };
        clinics.push((building.id, building.door_pos.xy(), found.radius_m, care));
    }
    if clinics.is_empty() {
        return BTreeMap::new();
    }
    // One allocation pass: every household's onset stream is charged once, to
    // the clinic that would actually receive it (the shared receiving rule:
    // nearest catchment clinic with a vacant bed, ties ascending BuildingID),
    // so overlapping catchments conserve the served population and a full
    // clinic is never charged admissions it cannot honour (round-3 item 1).
    let cases = sim.read::<crate::health::Conditions>();
    let cares: BTreeMap<BuildingID, CareServiceSpec> = clinics
        .iter()
        .map(|(clinic, _, _, care)| (*clinic, *care))
        .collect();
    let points: Vec<(BuildingID, geom::Vec3, f32)> = clinics
        .iter()
        .map(|(clinic, door, radius, _)| {
            (*clinic, geom::Vec3::new(door.x, door.y, 0.0), *radius)
        })
        .collect();
    let mut pop: BTreeMap<BuildingID, u32> = BTreeMap::new();
    let mut overflowed: BTreeMap<BuildingID, u32> = BTreeMap::new();
    let mut lambda_bed: BTreeMap<BuildingID, u64> = BTreeMap::new();
    for building in &buildings {
        if !building.has_residential_use() {
            continue;
        }
        let Some(info) = infos.get(building.id) else {
            continue;
        };
        let population = info
            .residents
            .iter()
            .filter(|soul| matches!(soul, crate::SoulID::Human(_)))
            .count() as u32;
        if population == 0 {
            continue;
        }
        let center = building.obb.center();
        let origin = geom::Vec3::new(center.x, center.y, 0.0);
        let admits = |clinic: BuildingID| {
            cares
                .get(&clinic)
                .is_some_and(|spec| cases.available_bed(clinic, *spec).is_some())
        };
        let Some(clinic) =
            crate::services::health::receiving_clinic(origin, &points, &admits)
        else {
            continue;
        };
        let pollution = environment.pollution_at(center).clamp(0.0, 100.0) as u64;
        let overflow = waste.overflow(building.id);
        let multiplier = if overflow {
            OVERFLOW_LOADED
        } else {
            OVERFLOW_BASE
        };
        let lambda = onset_micro_calls(population, pollution, multiplier);
        *pop.entry(clinic).or_default() += population;
        if overflow {
            *overflowed.entry(clinic).or_default() += population;
        }
        *lambda_bed.entry(clinic).or_default() = lambda_bed
            .get(&clinic)
            .copied()
            .unwrap_or(0)
            .saturating_add(lambda);
    }
    // Eligible severe requests: the 5 % severe share of onsets, counted even
    // when the fleet saturates; completions are measured separately. ρ_amb
    // counts live ambulance crews, so walk-in beds stay eligible regardless
    // of ambulance staffing.
    let transport_minutes = transport_minutes.max(1);
    let mut out = BTreeMap::new();
    for (clinic, _, _, care) in &clinics {
        let catchment_pop = pop.get(clinic).copied().unwrap_or(0);
        let lambda_bed_micro = lambda_bed.get(clinic).copied().unwrap_or(0);
        let lambda_amb_micro =
            (u128::from(lambda_bed_micro) * u128::from(SEVERE_PERMILLE) / 1000) as u64;
        let rho_bed = utilisation_permille(
            milli_calls(lambda_bed_micro),
            care.treat_minutes,
            care.beds.min(u16::MAX as u32) as u16,
        );
        let rho_amb = utilisation_permille(
            milli_calls(lambda_amb_micro),
            transport_minutes,
            crate::services::health::telemetry_crews_complete(sim, *clinic),
        );
        out.insert(
            *clinic,
            ClinicEstimate {
                clinic: *clinic,
                catchment_pop,
                overflowed_pop: overflowed.get(clinic).copied().unwrap_or(0),
                lambda_bed_micro,
                lambda_amb_micro,
                rho_bed,
                rho_amb,
                transport_minutes,
            },
        );
    }
    out
}

/// Clinic stream estimate for one clinic (§5); see [`clinic_estimates`] for
/// the allocation rule and field meanings. `transport_minutes` is the round
/// trip implied by the cached response times (callers pass ≥ 1).
pub fn clinic_estimate(
    sim: &Simulation,
    clinic: BuildingID,
    transport_minutes: u32,
) -> Option<ClinicEstimate> {
    clinic_estimates(sim, transport_minutes).remove(&clinic)
}

#[derive(Clone, Copy, Debug, Default)]
pub struct ClinicEstimate {
    pub clinic: BuildingID,
    /// Residents whose home is allocated to this clinic as the receiving
    /// clinic (nearest catchment clinic with a vacant bed; ties ascending
    /// BuildingID).
    pub catchment_pop: u32,
    /// Of those residents, how many live in a home reporting waste overflow.
    pub overflowed_pop: u32,
    /// Micro-calls/hour of bed-bound onsets charged to this clinic.
    pub lambda_bed_micro: u64,
    /// Severe (5 %) share of the bed stream: eligible ambulance requests.
    pub lambda_amb_micro: u64,
    pub rho_bed: u32,
    pub rho_amb: u32,
    /// Round-trip transport minutes behind ρ_amb (≥ 1).
    pub transport_minutes: u32,
}

/// Onset micro-calls/hour for `population` residents at `pollution`, with the
/// overflow multiplier applied exactly once.
pub fn onset_micro_calls(population: u32, pollution: u64, multiplier: u32) -> u64 {
    // health.rs onset: PERSON_HOURLY_ONSET·elapsed·pollution_bp·multiplier over
    // RATE_DENOMINATOR·TICKS_PER_HOUR·10_000·2; elapsed = TICKS_PER_HOUR cancels,
    // leaving p = 6·pollution_bp·multiplier / 2e8 per resident-hour.
    let pollution_bp = u128::from(pollution.min(100)) * 100 + 10_000;
    let per_resident_micro =
        u128::from(ONSET_PER_RESIDENT) * pollution_bp * u128::from(multiplier) / 200;
    (u128::from(population) * per_resident_micro).min(u128::from(u64::MAX)) as u64
}

#[cfg(test)]
#[path = "../tests/p13_coverage_s0.rs"]
mod s0_tests;
