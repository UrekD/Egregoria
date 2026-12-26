use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};
use std::hash::{DefaultHasher, Hash, Hasher};

use geom::{Vec2, Vec3};
use ordered_float::OrderedFloat;
use prototypes::{try_prototype, ServiceID, ServiceKind};
use serde::{Deserialize, Serialize};
use slotmapd::SecondaryMap;

use crate::map::{Building, BuildingID, IntersectionID, LaneKind, Map, Road, RoadID};
use crate::{Simulation, SoulID};

use super::{active_business, BuildingInfos, ElectricityFlow};

#[derive(Default, Serialize, Deserialize)]
pub struct CoverageGrid {
    pub by_kind: BTreeMap<ServiceKind, BTreeMap<BuildingID, f32>>,
    started_providers: BTreeSet<BuildingID>,
    #[serde(skip)]
    revisions: BTreeMap<ServiceKind, u64>,
    // Presentation data is rebuilt by coverage passes after loading.
    #[serde(skip)]
    allocations: BTreeMap<ServiceKind, BTreeMap<BuildingID, ServiceAllocation>>,
    #[serde(skip)]
    display_sources: BTreeMap<ServiceKind, CoverageSources>,
    // S0 read-only telemetry (SERVICE-COVERAGE r3 §6): never serialized,
    // never feeds dispatch, land value, or scores.
    #[serde(skip)]
    telemetry: BTreeMap<ServiceKind, super::coverage_telemetry::KindTelemetry>,
}

struct CoverageSources {
    topology: (u64, u64),
    /// Position in the regional address-edit log when the pass read its inputs.
    addresses: u64,
    occupancy: u64,
    /// Farthest any provider of this kind reaches.
    max_radius_m: f32,
    capacities: BTreeMap<BuildingID, f32>,
}

/// Slack for the offset between a building's center, its door and its footprint.
const EXTENT_MARGIN_M: f32 = 64.0;

#[derive(Clone, Copy, Default)]
pub struct ServiceAllocation {
    pub people: f32,
    pub distance_m: f32,
}

/// Plain-data S0 telemetry summary for the inspector (SERVICE-COVERAGE r3
/// §13 item 2). Crate-private telemetry types never cross the API boundary.
#[derive(Clone, Copy, Default)]
pub struct TelemetrySummary {
    /// Eligible providers with complete on-shift crews (summed).
    pub crews_complete: u32,
    /// Providers tracked for this kind in the last coverage pass.
    pub providers: u32,
    /// True when the capacity count is a stand-in (police cars until S3).
    pub proxy: bool,
    /// Summed planner demand in milli-calls/hour, rounded once per provider.
    pub calls_per_hour: u32,
}

impl CoverageGrid {
    pub fn coverage(&self, building: BuildingID, kind: ServiceKind) -> f32 {
        self.by_kind
            .get(&kind)
            .and_then(|receivers| receivers.get(&building))
            .copied()
            .unwrap_or_default()
    }

    /// S0 read-only telemetry for one kind (SERVICE-COVERAGE r3 §6).
    pub(crate) fn kind_telemetry(
        &self,
        kind: ServiceKind,
    ) -> Option<&super::coverage_telemetry::KindTelemetry> {
        self.telemetry.get(&kind)
    }

    /// Inspector-facing summary of one kind's S0 telemetry (plain data only).
    pub fn telemetry_summary(&self, kind: ServiceKind) -> Option<TelemetrySummary> {
        let entry = self.telemetry.get(&kind)?;
        let mut summary = TelemetrySummary::default();
        for capacity in entry.capacity.values() {
            summary.providers += 1;
            summary.proxy |= capacity.proxy;
            if capacity.eligible() {
                summary.crews_complete += u32::from(capacity.crews_complete);
            }
        }
        for plan in entry.plan.providers.values() {
            summary.calls_per_hour = summary
                .calls_per_hour
                .saturating_add(super::coverage_telemetry::milli_calls(plan.lambda_micro));
        }
        Some(summary)
    }

    /// Farthest network distance at which this provider allocated any service in the last pass.
    pub fn served_distance(&self, building: BuildingID, kind: ServiceKind) -> Option<f32> {
        let allocation = self.service_allocation(building, kind)?;
        (allocation.people > 0.0).then_some(allocation.distance_m)
    }

    /// Allocation by this provider in the last pass, in simulated people before population scaling.
    pub fn service_allocation(
        &self,
        building: BuildingID,
        kind: ServiceKind,
    ) -> Option<ServiceAllocation> {
        self.allocations.get(&kind)?.get(&building).copied()
    }

    pub fn revision(&self, kind: ServiceKind) -> u64 {
        self.revisions.get(&kind).copied().unwrap_or_default()
    }
}

#[derive(Clone, Copy)]
pub struct ServiceReachSource {
    pub building: BuildingID,
    pub center: Vec2,
    pub served_distance_m: f32,
    pub effective_capacity: f32,
}

/// Invalidate the display when either the allocation or the set of active providers changes.
pub fn service_reach_version(sim: &Simulation, kind: ServiceKind) -> u64 {
    let revision = sim.read::<CoverageGrid>().revision(kind);
    // Garbage uses the last coverage pass for invalidation. The display also
    // invalidates on map edits and can read individual depots directly.
    if kind == ServiceKind::Garbage {
        return revision;
    }
    let mut hash = DefaultHasher::new();
    revision.hash(&mut hash);
    for provider in active_providers(sim, kind) {
        provider.building.hash(&mut hash);
    }
    hash.finish()
}

/// Service providers on the map, including inactive facilities for display.
pub fn service_reach_sources(sim: &Simulation, kind: ServiceKind) -> Vec<ServiceReachSource> {
    let active: BTreeMap<_, _> = active_providers(sim, kind)
        .into_iter()
        .map(|provider| (provider.building, provider.capacity))
        .collect();
    let map = sim.map();
    let coverage = sim.read::<CoverageGrid>();
    let mut sources: Vec<_> = map
        .buildings()
        .values()
        .filter_map(|building| {
            let service = try_prototype(ServiceID::from(building.kind.as_goods_company()?))?;
            if service.service_kind != kind {
                return None;
            }
            let effective_capacity = active.get(&building.id).copied().unwrap_or(0.0);
            Some(ServiceReachSource {
                building: building.id,
                center: building.obb.center(),
                served_distance_m: if effective_capacity > 0.0 {
                    coverage
                        .served_distance(building.id, kind)
                        .unwrap_or_default()
                } else {
                    0.0
                },
                effective_capacity,
            })
        })
        .collect();
    sources.sort_unstable_by_key(|source| source.building);
    sources
}

const COVERAGE_KINDS: [ServiceKind; 6] = [
    ServiceKind::Health,
    ServiceKind::Fire,
    ServiceKind::Police,
    ServiceKind::School,
    ServiceKind::Garbage,
    ServiceKind::Park,
];
// Each kind refreshes every 20 game minutes, in its own 2-minute slot.
pub(crate) const REFRESH_INTERVAL: u64 = 20 * prototypes::TICKS_PER_MINUTE;
pub(crate) const REFRESH_SLOT: u64 = 2 * prototypes::TICKS_PER_MINUTE;
const STARTUP_INTERVAL: u64 = prototypes::TICKS_PER_MINUTE;
const STARTUP_STEP: u64 = STARTUP_INTERVAL / COVERAGE_KINDS.len() as u64;

#[derive(Clone, Copy)]
struct RoadPosition {
    along: f32,
    offset: f32,
}

impl RoadPosition {
    fn at_door(road: &Road, door: Vec3) -> Self {
        let points = road.points();
        let (point, segment_end) = points.project_segment_2d(door.xy());
        let prefix = &points.as_slice()[..segment_end];
        let along = prefix
            .windows(2)
            .map(|pair| pair[0].distance(pair[1]))
            .sum::<f32>()
            + prefix.last().map_or(0.0, |start| start.distance(point));
        Self {
            along: along.min(road.length()),
            offset: door.distance(point),
        }
    }
}

struct Provider {
    building: BuildingID,
    road: RoadID,
    door: Vec3,
    radius: f32,
    capacity: f32,
    allocation: ServiceAllocation,
}

struct Receiver {
    building: BuildingID,
    position: RoadPosition,
    people: f32,
    unserved: f32,
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Direction {
    Forward,
    Backward,
}

impl Direction {
    fn exit(self, road: &Road) -> IntersectionID {
        match self {
            Self::Forward => road.dst,
            Self::Backward => road.src,
        }
    }
}

struct CoverageRoad<'a> {
    road: &'a Road,
    directions: [bool; 2],
    receivers: Vec<Receiver>,
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum NodeId {
    Intersection(IntersectionID),
    Road(RoadID, Direction),
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct Candidate {
    distance: OrderedFloat<f32>,
    building: BuildingID,
    road: RoadID,
    receiver: usize,
}

fn road_directions(map: &Map, road: &Road, walking: bool) -> [bool; 2] {
    if walking {
        let has_sidewalk = road
            .lanes_iter()
            .any(|(id, kind)| kind == LaneKind::Walking && map.lanes().contains_key(id));
        return [has_sidewalk; 2];
    }
    let mut directions = [false; 2];
    for (id, kind) in road.lanes_iter() {
        if kind == LaneKind::Driving {
            let Some(lane) = map.lanes().get(id) else {
                continue;
            };
            let direction = if lane.src == road.src {
                Direction::Forward
            } else {
                Direction::Backward
            };
            directions[direction as usize] = true;
        }
    }
    directions
}

pub fn coverage_update(sim: &mut Simulation) {
    let tick = sim.get_tick();
    let offset = tick % REFRESH_INTERVAL;
    let scheduled = offset % REFRESH_SLOT == REFRESH_SLOT / 2;
    let startup_offset = tick % STARTUP_INTERVAL;
    let index = if scheduled {
        offset / REFRESH_SLOT
    } else if startup_offset % STARTUP_STEP == STARTUP_STEP / 2 {
        // Stagger first snapshots and keep them off the other city refresh ticks.
        startup_offset / STARTUP_STEP
    } else {
        return;
    };
    let Some(&kind) = COVERAGE_KINDS.get(index as usize) else {
        return;
    };

    profiling::scope!("map_dynamic::coverage_update");
    let mut providers = active_providers(sim, kind);
    if !scheduled {
        let grid = sim.read::<CoverageGrid>();
        if providers
            .iter()
            .all(|provider| grid.started_providers.contains(&provider.building))
        {
            return;
        }
    }

    let coverage = recompute(sim, kind, &mut providers);
    let map = sim.map();
    let mut grid = sim.write::<CoverageGrid>();
    grid.started_providers
        .retain(|id| map.buildings().contains_key(*id));
    grid.started_providers
        .extend(providers.iter().map(|provider| provider.building));
    grid.by_kind.insert(kind, coverage);
    grid.allocations.insert(
        kind,
        providers
            .iter()
            .map(|provider| (provider.building, provider.allocation))
            .collect(),
    );
    if sim.regional_mode_enabled(crate::info_views::fields::RegionalMode::Coverage) {
        grid.display_sources.insert(
            kind,
            CoverageSources {
                topology: map.directed_route_revision(),
                addresses: crate::info_views::fields::regional_address_seq(sim),
                occupancy: sim.read::<BuildingInfos>().coverage_occupancy_revision(),
                max_radius_m: prototypes::prototypes_iter::<prototypes::ServicePrototype>()
                    .filter(|proto| proto.service_kind == kind)
                    .map(|proto| proto.radius_m)
                    .fold(0.0, f32::max),
                capacities: providers
                    .iter()
                    .map(|provider| (provider.building, provider.capacity))
                    .collect(),
            },
        );
    }

    // S0 telemetry: bounded distance measurement cached across refreshes;
    // crew-complete capacity refreshes every pass, occupancy is recorded.
    rebuild_telemetry(sim, kind, &providers, &mut grid.telemetry);

    let revision = grid.revisions.entry(kind).or_default();
    *revision = revision.wrapping_add(1);
}

// ---------------------------------------------------------------------------
// S0 read-only telemetry (SERVICE-COVERAGE r3 §6/§8): bounded per-provider
// network distances to burnable sites, cached across refreshes. Never feeds
// dispatch, land value, or scores.
// ---------------------------------------------------------------------------

/// Share one full traversal per refresh across unfinished stations. A
/// search queues at most two door endpoints and one exit per directed
/// road. Rounding up gives every station progress even on a tiny network.
fn telemetry_scan_work(roads: usize, unfinished: usize) -> usize {
    roads
        .saturating_add(1)
        .saturating_mul(2)
        .div_ceil(unfinished.max(1))
}

#[cfg(test)]
thread_local! {
    static TELEMETRY_BUDGET_OVERRIDE: std::cell::Cell<Option<usize>> =
        const { std::cell::Cell::new(None) };
}

/// Test-only: bound one provider's telemetry measurement pass to `budget` pops
/// so a forced-exhaustion path can be exercised. `None` restores the map budget.
#[cfg(test)]
pub(crate) fn set_telemetry_scan_budget(budget: Option<usize>) {
    TELEMETRY_BUDGET_OVERRIDE.with(|value| value.set(budget));
}

fn rebuild_telemetry(
    sim: &Simulation,
    kind: ServiceKind,
    providers: &[Provider],
    telemetry: &mut BTreeMap<ServiceKind, super::coverage_telemetry::KindTelemetry>,
) {
    let map = sim.map();
    let entry = telemetry.entry(kind).or_default();
    let topology = map.directed_route_revision();
    let addresses = crate::info_views::fields::regional_address_seq(sim);
    let occupancy = sim.read::<BuildingInfos>().coverage_occupancy_revision();
    // Round-3 item 2: distances belong to the map-geometry epoch they were
    // measured on. A geometry change drops them outright instead of letting
    // a min-merge keep a removed shortcut alive; only resumed passes of the
    // same epoch merge.
    let geometry_changed = entry.topology != topology;
    if geometry_changed {
        entry.response.clear();
        entry.scan.clear();
    }
    entry.topology = topology;
    entry.addresses = addresses;
    let epoch = super::coverage_telemetry::ScanEpoch { topology };
    // Round-3 item 3: a refresh advances only Partial providers within the
    // work cap; Complete providers stay untouched until invalidated — unless
    // a provider is missing entirely (a new facility) or an epoch change
    // added sites under it.
    let geometry = geometry_providers(sim, kind);
    let unfinished = geometry
        .iter()
        .filter(|provider| {
            !matches!(
                entry.scan.get(&provider.building),
                Some(super::coverage_telemetry::ScanState::Complete { epoch: done })
                    if *done == epoch
            )
        })
        .count();
    entry.capacity_passes += 1;
    if unfinished > 0 {
        let budget = telemetry_scan_work(map.roads().len(), unfinished);
        #[cfg(test)]
        let budget = TELEMETRY_BUDGET_OVERRIDE
            .with(|value| value.get())
            .unwrap_or(budget);
        entry.distance_passes += 1;
        // Scan every facility of the kind, independent of current
        // availability; the active set only feeds the capacity read below.
        let measured = measure_responses(sim, kind, &geometry, budget, epoch, &mut entry.scan);
        // Geometry outlives availability: keep cached entries for providers
        // that are merely inactive or blacked out right now, and prune only
        // buildings that left the map, so a blackout/recovery cycle reuses
        // the measured distances instead of discarding them (S0 fix round).
        entry.response.retain(|(provider, site), _| {
            map.buildings().contains_key(*provider) && map.buildings().contains_key(*site)
        });
        entry
            .scan
            .retain(|provider, _| geometry.iter().any(|p| p.building == *provider));
        // Merge with min, not overwrite: a resumed pass discovers a site
        // from whichever endpoint pops first, which may be the longer side;
        // the opposite direction's discovery lands in a later pass.
        for (key, distance) in measured {
            entry
                .response
                .entry(key)
                .and_modify(|value| *value = (*value).min(distance))
                .or_insert(distance);
        }
    }
    entry.occupancy = occupancy;
    entry.capacity = providers
        .iter()
        .filter_map(|provider| {
            map.get(provider.building).map(|building| {
                (
                    provider.building,
                    super::coverage_telemetry::provider_capacity_for(sim, kind, building),
                )
            })
        })
        .collect();
    // Planner output refreshes with the capacity cache (S0 §6); the grid is
    // write-borrowed here, so the plan reads the entry directly.
    let plan = super::coverage_telemetry::demand_plan_with(sim, kind, entry);
    entry.plan = plan;
}

/// Bounded per-provider network distances (decimetres) to burnable sites,
/// Fire only for now (r3 §4 planner input). Distances are quantised to
/// decimetres before the search (integers throughout), same-road sites are
/// served directly from the provider door, the plain prototype reach
/// (`max_response_m`) gates eligibility, and the visit budget bounds the
/// pass. Providers already `Complete` at the current epoch are untouched;
/// the interrupted frontier (pending + visited) of a Partial provider is
/// persisted in `states` so the next pass resumes it instead of restarting
/// from the provider door (round-3 item 3).
fn measure_responses(
    sim: &Simulation,
    kind: ServiceKind,
    providers: &[Provider],
    budget_per_provider: usize,
    epoch: super::coverage_telemetry::ScanEpoch,
    states: &mut BTreeMap<BuildingID, super::coverage_telemetry::ScanState>,
) -> BTreeMap<(BuildingID, BuildingID), u32> {
    let mut out = BTreeMap::new();
    if kind != ServiceKind::Fire || providers.is_empty() {
        return out;
    }
    let map = sim.map();
    let dm = |metres: f32| (metres * 10.0).ceil().max(0.0) as u32;
    // Sites: the burnable cohort including empty sites (r3 §4), quantised to
    // decimetres along/offset from their road before any search runs.
    let mut sites: BTreeMap<RoadID, Vec<(BuildingID, u32, u32)>> = BTreeMap::new();
    for (id, building) in map.buildings() {
        if !crate::souls::events::can_burn(building.kind) || building.is_abandoned_growable() {
            continue;
        }
        let Some(road_id) = building.connected_road else {
            continue;
        };
        let Some(road) = map.get(road_id) else {
            continue;
        };
        let position = RoadPosition::at_door(road, building.door_pos);
        sites
            .entry(road_id)
            .or_default()
            .push((id, dm(position.along), dm(position.offset)));
    }
    let mut directions: SecondaryMap<RoadID, [bool; 2]> =
        SecondaryMap::with_capacity(map.roads().len());
    for (road, road_struct) in map.roads() {
        let dirs = road_directions(&map, road_struct, false);
        if dirs != [false; 2] {
            directions.insert(road, dirs);
        }
    }
    // The plain prototype eligibility gate (1500 m for fire), in decimetres.
    let gate_dm: u32 = prototypes::prototypes_iter::<prototypes::ServicePrototype>()
        .filter(|proto| proto.service_kind == kind)
        .filter_map(|proto| proto.fire)
        .map(|fire| u32::from(fire.max_response_m) * 10)
        .max()
        .unwrap_or(15_000);
    for provider in providers {
        // Round-3 item 3: a Complete provider at the current epoch is left
        // untouched; only Partial (or never-scanned) providers advance.
        if let Some(super::coverage_telemetry::ScanState::Complete { epoch: done }) =
            states.get(&provider.building)
        {
            if *done == epoch {
                continue;
            }
        }
        let Some(origin) = directions.get(provider.road).copied() else {
            continue;
        };
        let Some(origin_road) = map.get(provider.road) else {
            continue;
        };
        let source = RoadPosition::at_door(origin_road, provider.door);
        let source_along = dm(source.along);
        let source_offset = dm(source.offset);
        let length_dm = dm(origin_road.length());
        let mut best: BTreeMap<BuildingID, u32> = BTreeMap::new();
        // Direct same-road sites from the door, in each allowed direction.
        if let Some(site_list) = sites.get(&provider.road) {
            for (site, along, offset) in site_list {
                let forward_ok = origin[0] && *along >= source_along;
                let backward_ok = origin[1] && *along <= source_along;
                if !(forward_ok || backward_ok) {
                    continue;
                }
                let distance = source_offset + along.abs_diff(source_along) + offset;
                if distance > 0 && distance <= gate_dm {
                    best.entry(*site)
                        .and_modify(|value| *value = (*value).min(distance))
                        .or_insert(distance);
                }
            }
        }
        let mut queue: BinaryHeap<Reverse<(u32, IntersectionID)>> =
            match states.get(&provider.building) {
                Some(super::coverage_telemetry::ScanState::Partial { frontier, .. }) => {
                    frontier.pending.iter().copied().map(Reverse).collect()
                }
                _ => {
                    let mut fresh = BinaryHeap::new();
                    if origin[0] {
                        let distance = source_offset + length_dm.saturating_sub(source_along);
                        if distance <= gate_dm {
                            fresh.push(Reverse((distance, origin_road.dst)));
                        }
                    }
                    if origin[1] {
                        let distance = source_offset + source_along;
                        if distance <= gate_dm {
                            fresh.push(Reverse((distance, origin_road.src)));
                        }
                    }
                    fresh
                }
            };
        let mut visited: SecondaryMap<IntersectionID, u32> =
            SecondaryMap::with_capacity(map.intersections().len());
        let mut visited_log: Vec<(IntersectionID, u32)> = match states.get(&provider.building) {
            Some(super::coverage_telemetry::ScanState::Partial { frontier, .. }) => {
                frontier.visited.clone()
            }
            _ => Vec::new(),
        };
        for &(node, distance) in &visited_log {
            visited.insert(node, distance);
        }
        let mut budget = budget_per_provider;
        while budget > 0 {
            let Some(Reverse((distance, node))) = queue.pop() else {
                break;
            };
            budget -= 1;
            if visited.get(node).is_some_and(|&seen| seen <= distance) {
                continue;
            }
            visited.insert(node, distance);
            visited_log.push((node, distance));
            let Some(intersection) = map.intersections().get(node) else {
                continue;
            };
            for &road_id in &intersection.roads {
                let Some(road) = map.get(road_id) else {
                    continue;
                };
                let Some(&[forward, backward]) = directions.get(road_id) else {
                    continue;
                };
                let forward_ok = road.src == node && forward;
                let backward_ok = road.dst == node && backward;
                if !(forward_ok || backward_ok) {
                    continue;
                }
                let road_length_dm = dm(road.length());
                let other = if forward_ok { road.dst } else { road.src };
                if let Some(site_list) = sites.get(&road_id) {
                    for (site, along, offset) in site_list {
                        let distance = if forward_ok {
                            distance.saturating_add(*along).saturating_add(*offset)
                        } else {
                            distance
                                .saturating_add(road_length_dm.saturating_sub(*along))
                                .saturating_add(*offset)
                        };
                        if distance > 0 && distance <= gate_dm {
                            best.entry(*site)
                                .and_modify(|value| *value = (*value).min(distance))
                                .or_insert(distance);
                        }
                    }
                }
                let exit = distance.saturating_add(road_length_dm);
                if exit <= gate_dm {
                    queue.push(Reverse((exit, other)));
                }
            }
        }
        if !queue.is_empty() {
            // Persist the interrupted frontier so the next pass resumes it
            // instead of re-expanding the same door node forever.
            let pending = queue.into_iter().map(|Reverse(item)| item).collect();
            states.insert(
                provider.building,
                super::coverage_telemetry::ScanState::Partial {
                    frontier: super::coverage_telemetry::ScanFrontier {
                        pending,
                        visited: visited_log,
                    },
                    epoch,
                },
            );
        } else {
            // Complete stays recorded (not removed): later refreshes skip it
            // until its epoch is invalidated.
            states.insert(
                provider.building,
                super::coverage_telemetry::ScanState::Complete { epoch },
            );
        }
        for (site, distance) in best {
            out.insert((provider.building, site), distance);
        }
    }
    out
}

#[cfg(test)]
thread_local! {
    static COMPANIES_VISITED: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

pub(crate) fn attendance_factor(
    company: &crate::CompanyEnt,
    conditions: &crate::health::Conditions,
) -> f32 {
    let workers = &company.workers.0;
    if workers.is_empty() || conditions.is_empty() {
        return 1.0;
    }
    let absent = workers
        .iter()
        .filter(|&&worker| conditions.is_sick(worker))
        .count();
    (workers.len() - absent) as f32 / workers.len() as f32
}

fn active_providers(sim: &Simulation, kind: ServiceKind) -> Vec<Provider> {
    let map = sim.map();
    let electricity = sim.read::<ElectricityFlow>();
    let infos = sim.read::<BuildingInfos>();
    sim.world
        .companies
        .iter()
        .filter_map(|(id, company)| {
            let building = map.get(company.comp.building)?;
            #[cfg(test)]
            COMPANIES_VISITED.with(|visits| visits.set(visits.get() + 1));
            let proto = try_prototype(ServiceID::from(company.comp.proto))?;
            if proto.service_kind != kind {
                return None;
            }
            let road = building.connected_road?;
            let capacity = provider_capacity(sim, &map, &electricity, &infos, building, proto, id)?;
            Some(Provider {
                building: building.id,
                road,
                door: building.door_pos,
                radius: proto.radius_m,
                capacity,
                allocation: ServiceAllocation::default(),
            })
        })
        .collect()
}

/// All facilities of `kind` on the map, in ascending BuildingID — the
/// geometry scan set (round-3 item 2). Availability (road, power, staff,
/// capacity) is applied only when READING distances, never when measuring
/// them: a blacked-out or unstaffed station still carries map distances and
/// recovers them the moment it becomes active again.
fn geometry_providers(sim: &Simulation, kind: ServiceKind) -> Vec<Provider> {
    let map = sim.map();
    sim.world
        .companies
        .iter()
        .filter_map(|(_id, company)| {
            let building = map.get(company.comp.building)?;
            let proto = try_prototype(ServiceID::from(company.comp.proto))?;
            if proto.service_kind != kind {
                return None;
            }
            Some(Provider {
                building: building.id,
                road: building.connected_road?,
                door: building.door_pos,
                radius: proto.radius_m,
                capacity: 0.0,
                allocation: ServiceAllocation::default(),
            })
        })
        .collect()
}

fn provider_capacity(
    sim: &Simulation,
    map: &Map,
    electricity: &ElectricityFlow,
    infos: &BuildingInfos,
    building: &Building,
    proto: &prototypes::ServicePrototype,
    id: crate::CompanyID,
) -> Option<f32> {
    building.connected_road?;
    let company = sim.world.companies.get(id)?;
    let business =
        active_business(building, infos, sim.world()).filter(|business| business.company == id)?;
    if map
        .electricity
        .net_id(building.id)
        .is_some_and(|net| electricity.blackout(net))
    {
        return None;
    }
    let productivity = if building.development().is_some() {
        business.rates().staffed_fraction as f32
    } else {
        company.raw_productivity(proto, building.zone.as_ref())
    };
    // Attendance and depot performance scale the nominal capacity: a sick crew or
    // a struggling depot serves less, exactly as the allocation pass sees it.
    let conditions = sim.read::<crate::health::Conditions>();
    let now = crate::souls::events::elapsed_tick(sim).0;
    let depot_factor = sim
        .read::<crate::services::garbage::GarbageFleet>()
        .depot(building.id)
        .map_or(1.0, |depot| {
            f32::from(depot.performance_permille(now)) / 1000.0
        });
    let capacity = proto.capacity as f32
        * productivity
        * attendance_factor(company, &conditions)
        * depot_factor;
    (capacity > 0.0).then_some(capacity)
}

#[derive(Clone, Copy)]
pub struct ServiceDisplayRow {
    pub source: ServiceReachSource,
    pub nominal_range_m: f32,
    pub allocation: Option<ServiceAllocation>,
    pub pending: bool,
}

impl CoverageGrid {
    /// Whether the pass's inputs are unchanged within `radius_m` of `center`. Edits
    /// elsewhere, such as a hire at an unrelated address, leave the sample current.
    fn extent_current(
        &self,
        sim: &Simulation,
        map: &Map,
        kind: ServiceKind,
        center: Vec2,
        radius_m: f32,
    ) -> bool {
        let Some(sample) = self.display_sources.get(&kind) else {
            return false;
        };
        // A blackout or a new power network shows as a provider's capacity changing,
        // which each row compares; only routes can change reach without that.
        if sample.topology != map.directed_route_revision() {
            return false;
        }
        let reach = radius_m + EXTENT_MARGIN_M;
        if crate::info_views::fields::regional_address_edit_near(
            sim,
            sample.addresses,
            center,
            reach,
        ) {
            return false;
        }
        let infos = sim.read::<BuildingInfos>();
        // A removed building also recorded an address edit with its position.
        let mut changes = infos.occupancy_changes_since(sample.occupancy);
        !changes.any(|id| {
            map.get(id)
                .is_some_and(|site| site.obb.center().distance(center) <= reach)
        })
    }

    pub(crate) fn provider_current(
        &self,
        sim: &Simulation,
        map: &Map,
        kind: ServiceKind,
        building: &Building,
        radius_m: f32,
    ) -> bool {
        self.extent_current(sim, map, kind, building.door_pos.xy(), radius_m)
    }

    /// A receiver's score reads every provider that can reach it.
    pub(crate) fn receiver_current(
        &self,
        sim: &Simulation,
        map: &Map,
        kind: ServiceKind,
        building: &Building,
    ) -> bool {
        let radius = self
            .display_sources
            .get(&kind)
            .map_or(0.0, |sample| sample.max_radius_m);
        self.extent_current(sim, map, kind, building.obb.center(), radius)
    }
}

pub(crate) fn service_display_row(
    sim: &Simulation,
    map: &Map,
    building: &Building,
    kind: ServiceKind,
) -> Option<ServiceDisplayRow> {
    let proto = try_prototype(ServiceID::from(building.kind.as_goods_company()?))?;
    if proto.service_kind != kind {
        return None;
    }
    let infos = sim.read::<BuildingInfos>();
    let electricity = sim.read::<ElectricityFlow>();
    let effective_capacity = match infos.owner(building.id) {
        Some(SoulID::GoodsCompany(id)) => {
            provider_capacity(sim, map, &electricity, &infos, building, proto, id)
        }
        _ => None,
    }
    .unwrap_or_default();
    let grid = sim.read::<CoverageGrid>();
    let published = grid.display_sources.get(&kind);
    let sampled_capacity = published
        .and_then(|sample| sample.capacities.get(&building.id))
        .copied()
        .unwrap_or_default();
    let pending = !grid.provider_current(sim, map, kind, building, proto.radius_m)
        || sampled_capacity != effective_capacity;
    let allocation = (!pending && effective_capacity > 0.0)
        .then(|| grid.service_allocation(building.id, kind))
        .flatten();
    Some(ServiceDisplayRow {
        source: ServiceReachSource {
            building: building.id,
            center: building.obb.center(),
            served_distance_m: allocation
                .filter(|value| value.people > 0.0)
                .map_or(0.0, |value| value.distance_m),
            effective_capacity,
        },
        nominal_range_m: proto.radius_m,
        allocation,
        pending,
    })
}

fn coverage_receivers(building: &Building, infos: &BuildingInfos, sim: &Simulation) -> usize {
    site_occupants(building, infos, sim, false)
}

pub(crate) fn site_occupants(
    building: &Building,
    infos: &BuildingInfos,
    sim: &Simulation,
    include_fixed_firms: bool,
) -> usize {
    if building.is_abandoned_growable() {
        return 0;
    }
    let residents = infos
        .get(building.id)
        .filter(|_| building.has_residential_use())
        .map(|info| &info.residents);
    let workers = building
        .kind
        .as_goods_company()
        .filter(|proto| include_fixed_firms || proto.is_growable())
        .and_then(|_| active_business(building, infos, sim.world()))
        .and_then(|business| sim.get(business.company))
        .map(|company| &company.workers.0);

    match (residents, workers) {
        (Some(residents), Some(workers)) => residents
            .iter()
            .copied()
            .chain(workers.iter().copied().map(SoulID::Human))
            .collect::<BTreeSet<_>>()
            .len(),
        (Some(residents), None) => residents.len(),
        (None, Some(workers)) => workers.len(),
        (None, None) => 0,
    }
}

fn recompute(
    sim: &Simulation,
    kind: ServiceKind,
    providers: &mut [Provider],
) -> BTreeMap<BuildingID, f32> {
    let mut coverage = BTreeMap::new();
    if providers.is_empty() {
        return coverage;
    }
    providers.sort_unstable_by_key(|provider| provider.building);

    let map = sim.map();
    let infos = sim.read::<BuildingInfos>();
    let walking = matches!(kind, ServiceKind::School | ServiceKind::Park);
    let mut roads = SecondaryMap::with_capacity(map.roads().len());
    for (id, road) in map.roads() {
        let directions = road_directions(&map, road, walking);
        if directions == [false; 2] {
            continue;
        }
        let receivers = road
            .connected_buildings
            .iter()
            .filter_map(|&id| {
                let building = map.get(id)?;
                let people = coverage_receivers(building, &infos, sim) as f32;
                (people > 0.0).then(|| Receiver {
                    building: id,
                    position: RoadPosition::at_door(road, building.door_pos),
                    people,
                    unserved: people,
                })
            })
            .collect();
        roads.insert(
            id,
            CoverageRoad {
                road,
                directions,
                receivers,
            },
        );
    }

    let mut search = RoadSearch::default();
    for (index, provider) in providers.iter_mut().enumerate() {
        provider.allocation = search.serve(&map, &mut roads, provider, index + 1, &mut coverage);
    }
    coverage
}

#[cfg(test)]
#[test]
fn z3_accounting_coverage_counts_the_union_at_a_mixed_address() {
    use crate::map_dynamic::accounting_site;
    use crate::souls::human::spawn_human;

    let (mut test, id, company) = accounting_site(true);
    let tenant = spawn_human(&mut test.g, id).unwrap();
    spawn_human(&mut test.g, id).unwrap();
    let other_home = test.g.map().lots().values().next().unwrap().shape.center();
    let other_home = test.build_house_near(other_home);
    let commuter = spawn_human(&mut test.g, other_home).unwrap();
    test.g.world.companies[company].workers.0 = vec![tenant, commuter];
    let mut provider = {
        let map = test.g.map();
        let building = map.get(id).unwrap();
        let road = building.connected_road.unwrap();
        Provider {
            building: id,
            road,
            door: map
                .get(road)
                .unwrap()
                .points()
                .project_2d(building.door_pos.xy()),
            radius: 1_000.0,
            capacity: 1.0,
            allocation: ServiceAllocation::default(),
        }
    };
    let score = |sim: &Simulation, provider: &mut Provider| {
        recompute(sim, ServiceKind::Health, std::slice::from_mut(provider))[&id]
    };
    let with_shop = score(&test.g, &mut provider);
    test.g.world.companies[company].workers.0.clear();
    let housing_only = score(&test.g, &mut provider);
    assert!(housing_only > 0.0);
    assert!((with_shop - housing_only * 2.0 / 3.0).abs() < 0.001);
}

#[derive(Default)]
struct RoadSearch {
    queue: BinaryHeap<Reverse<(OrderedFloat<f32>, NodeId)>>,
    junction_distances: SecondaryMap<IntersectionID, (usize, f32)>,
    candidates: BinaryHeap<Reverse<Candidate>>,
}

impl RoadSearch {
    fn serve(
        &mut self,
        map: &Map,
        roads: &mut SecondaryMap<RoadID, CoverageRoad<'_>>,
        provider: &Provider,
        pass: usize,
        coverage: &mut BTreeMap<BuildingID, f32>,
    ) -> ServiceAllocation {
        let Some(origin) = roads.get(provider.road) else {
            return ServiceAllocation::default();
        };
        self.queue.clear();
        self.candidates.clear();

        let source = RoadPosition::at_door(origin.road, provider.door);
        let [forward, backward] = origin.directions;
        for (index, receiver) in origin.receivers.iter().enumerate() {
            let delta = receiver.position.along - source.along;
            if (forward && delta >= 0.0) || (backward && delta <= 0.0) {
                self.add_candidate(
                    provider.road,
                    index,
                    receiver,
                    source.offset + delta.abs(),
                    provider.radius,
                );
            }
        }
        if forward {
            let distance = source.offset + (origin.road.length() - source.along);
            self.enqueue(origin.road.dst, distance, provider.radius, pass);
        }
        if backward {
            let distance = source.offset + source.along;
            self.enqueue(origin.road.src, distance, provider.radius, pass);
        }

        let mut remaining = provider.capacity;
        let mut allocation = ServiceAllocation::default();
        while remaining > 0.0 {
            if let Some(&Reverse(candidate)) = self.candidates.peek() {
                // Finish all graph nodes at this distance before breaking receiver ties by ID.
                if self
                    .queue
                    .peek()
                    .is_none_or(|Reverse((distance, _))| *distance > candidate.distance)
                {
                    self.candidates.pop();
                    let receiver = &mut roads[candidate.road].receivers[candidate.receiver];
                    // A receiver can be reached from both ends of its road.
                    let served = remaining.min(receiver.unserved);
                    if served > 0.0 {
                        // Candidates are handled in ascending network distance.
                        allocation.distance_m = candidate.distance.0;
                        allocation.people += served;
                        remaining -= served;
                        receiver.unserved -= served;
                        let falloff = 1.0 - candidate.distance.0 / provider.radius;
                        let value = 100.0 * falloff * (served / receiver.people);
                        let previous = coverage.entry(candidate.building).or_insert(0.0_f32);
                        *previous = previous.max(value);
                    }
                    continue;
                }
            }

            let Some(Reverse((OrderedFloat(distance), node))) = self.queue.pop() else {
                break;
            };
            match node {
                NodeId::Intersection(id) => {
                    if distance > self.junction_distances[id].1 {
                        continue;
                    }
                    for &road_id in &map.intersections()[id].roads {
                        let Some(road) = roads.get(road_id) else {
                            continue;
                        };
                        let direction = if road.road.src == id {
                            Direction::Forward
                        } else {
                            Direction::Backward
                        };
                        if road.directions[direction as usize] {
                            self.queue.push(Reverse((
                                OrderedFloat(distance),
                                NodeId::Road(road_id, direction),
                            )));
                        }
                    }
                }
                NodeId::Road(id, direction) => {
                    let road = &roads[id];
                    let length = road.road.length();
                    for (index, receiver) in road.receivers.iter().enumerate() {
                        let along = match direction {
                            Direction::Forward => receiver.position.along,
                            Direction::Backward => length - receiver.position.along,
                        };
                        self.add_candidate(id, index, receiver, distance + along, provider.radius);
                    }
                    self.enqueue(
                        direction.exit(road.road),
                        distance + length,
                        provider.radius,
                        pass,
                    );
                }
            }
        }
        allocation
    }

    fn add_candidate(
        &mut self,
        road: RoadID,
        index: usize,
        receiver: &Receiver,
        road_distance: f32,
        radius: f32,
    ) {
        let distance = road_distance + receiver.position.offset;
        if distance < radius && receiver.unserved > 0.0 {
            self.candidates.push(Reverse(Candidate {
                distance: OrderedFloat(distance),
                building: receiver.building,
                road,
                receiver: index,
            }));
        }
    }

    fn enqueue(&mut self, id: IntersectionID, distance: f32, radius: f32, pass: usize) {
        if distance >= radius {
            return;
        }
        let best = self
            .junction_distances
            .entry(id)
            .unwrap()
            .or_insert((0, f32::INFINITY));
        if best.0 != pass || distance < best.1 {
            *best = (pass, distance);
            self.queue
                .push(Reverse((OrderedFloat(distance), NodeId::Intersection(id))));
        }
    }
}

#[cfg(test)]
#[path = "../tests/p2a_coverage.rs"]
mod tests;

#[cfg(test)]
#[path = "../tests/p12_e1_coverage.rs"]
mod p12_e1_tests;

#[cfg(test)]
mod u3_tests {
    use geom::{vec2, vec3, OBB};
    use prototypes::{BuildingGen, GameTime, GoodsCompanyID};
    use slotmapd::KeyData;

    use super::*;
    use crate::map::BuildingKind;
    use crate::map_dynamic::electricity_flow_system;
    use crate::souls::goods_company::company_soul;
    use crate::tests::TestCtx;
    use crate::world::HumanID;

    #[test]
    fn p9b_1d_garbage_version_does_not_visit_companies_on_unchanged_frames() {
        use common::saveload::{Bincode, Encoder};

        crate::tests::init_test_simulation();
        let mut sim = Simulation::new_authored_flat(1, 21).unwrap();
        let proto = GoodsCompanyID::new("solar-panel");
        let site = sim
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(80.0, 80.0), Vec2::X, 20.0, 20.0),
                BuildingKind::GoodsCompany(proto),
                BuildingGen::NoWalkway {
                    door_pos: Vec2::ZERO,
                },
                None,
                None,
            )
            .unwrap();
        let Some(crate::SoulID::GoodsCompany(company)) = company_soul(&mut sim, site, proto) else {
            panic!("fixture company missing");
        };
        let companies = &mut sim.world_mut_unchecked().companies;
        let company = Bincode::encode(&companies[company]).unwrap();
        for _ in 1..16_384 {
            companies.insert(Bincode::decode(&company).unwrap());
        }

        COMPANIES_VISITED.with(|visits| visits.set(0));
        service_reach_version(&sim, ServiceKind::School);
        COMPANIES_VISITED.with(|visits| assert_eq!(visits.replace(0), 16_384));
        for _ in 0..60 {
            assert_eq!(service_reach_version(&sim, ServiceKind::Garbage), 0);
        }
        COMPANIES_VISITED.with(|visits| assert_eq!(visits.get(), 0));
        sim.write::<CoverageGrid>()
            .revisions
            .insert(ServiceKind::Garbage, 1);
        assert_eq!(service_reach_version(&sim, ServiceKind::Garbage), 1);
    }

    #[test]
    fn u3_coverage_reach_tracks_allocated_distance_and_live_activity() {
        let mut test = TestCtx::new_fast();
        let initial: Vec<_> = test.g.map().roads().keys().collect();
        test.build_roads(&[vec3(100.0, 400.0, 0.0), vec3(600.0, 400.0, 0.0)]);
        let road = test
            .g
            .map()
            .roads()
            .keys()
            .find(|id| !initial.contains(id))
            .unwrap();
        let build = |sim: &Simulation, x, kind, gen| {
            let id = sim
                .map_mut()
                .build_special_building(
                    &OBB::new(vec2(x, 420.0), Vec2::X, 20.0, 20.0),
                    kind,
                    gen,
                    None,
                    Some(road),
                )
                .unwrap();
            sim.write::<BuildingInfos>().insert(id);
            id
        };
        let near = build(&test.g, 330.0, BuildingKind::House, BuildingGen::House);
        let far = build(&test.g, 440.0, BuildingKind::House, BuildingGen::House);
        let worker = HumanID::from(KeyData::from_ffi(1));
        for home in [near, far] {
            test.g
                .write::<BuildingInfos>()
                .get_mut(home)
                .unwrap()
                .residents
                .insert(worker.into());
        }

        let mut provider = |name, x, staff| {
            let proto = GoodsCompanyID::new(name).prototype();
            let id = build(&test.g, x, BuildingKind::GoodsCompany(proto.id), proto.bgen);
            let Some(SoulID::GoodsCompany(company)) = company_soul(&mut test.g, id, proto.id)
            else {
                panic!("missing company");
            };
            test.g.world.companies[company].workers.0 = vec![worker; staff];
            company
        };
        let school = provider("school", 280.0, 1);
        let plant = provider("coal-power-plant", 210.0, 10);
        let refresh_power = |sim: &mut Simulation| {
            let (world, resources) = sim.world_res();
            electricity_flow_system(world, resources);
        };
        let reach = |sim: &Simulation| {
            let sources = service_reach_sources(sim, ServiceKind::School);
            assert_eq!(sources.len(), 1);
            sources[0].served_distance_m
        };
        refresh_power(&mut test.g);
        assert_eq!(reach(&test.g), 0.0);
        *test.g.write::<GameTime>() = GameTime::new(prototypes::Tick(
            REFRESH_INTERVAL + 3 * REFRESH_SLOT + REFRESH_SLOT / 2,
        ));
        coverage_update(&mut test.g);
        let radius = ServiceID::new("school").prototype().radius_m;
        let coverage = test.g.read::<CoverageGrid>();
        let score = coverage.coverage(far, ServiceKind::School);
        assert!(coverage.coverage(near, ServiceKind::School) > score);
        drop(coverage);
        let served = reach(&test.g);
        let version = service_reach_version(&test.g, ServiceKind::School);
        assert!(served > 0.0 && served < radius);
        assert!((served - radius * (1.0 - score / 100.0)).abs() < 0.01);

        test.g.world.companies[plant].workers.0.clear();
        refresh_power(&mut test.g);
        assert_eq!(reach(&test.g), 0.0);
        assert_ne!(service_reach_version(&test.g, ServiceKind::School), version);
        test.g.world.companies[plant].workers.0 = vec![worker; 10];
        refresh_power(&mut test.g);
        assert_eq!(reach(&test.g), served);
        assert_eq!(service_reach_version(&test.g, ServiceKind::School), version);

        test.g.world.companies[school].workers.0.clear();
        assert_eq!(reach(&test.g), 0.0);
    }
}
