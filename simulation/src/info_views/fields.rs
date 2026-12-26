use std::collections::{BTreeMap, BTreeSet};

use geom::{Vec2, Vec3, AABB};
use prototypes::{ServiceKind, Tick, TICKS_PER_HOUR};
use slotmapd::Key;

use super::{
    CursorPosition, JournalRead, PartialReason, ReadCursor, ReadPage, ReadStatus, Resolution,
    UnavailableReason, ViewStamp, WorkKind, WorkMeter,
};
use crate::map::{BuildingID, Map};
use crate::souls::events::{FireEventKind, FireIncidentView, Fires, ServiceIncidents};
use crate::souls::service_dispatch::{FireFleet, FireResponseEventKind};
use crate::Simulation;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum RegionalMode {
    Environment,
    Coverage,
    Fire,
    Utilities,
    Hydrology,
    Placement,
}

impl RegionalMode {
    pub const ALL: [Self; 6] = [
        Self::Environment,
        Self::Coverage,
        Self::Fire,
        Self::Utilities,
        Self::Hydrology,
        Self::Placement,
    ];
}

/// Every mode is off until a driver enables it with `set_regional_modes`.
#[derive(Default)]
pub(crate) struct RegionalModes(u8);

impl Simulation {
    /// Regional views opt in through the observation gate. A driver can exercise any subset.
    pub fn set_regional_modes(&self, modes: &[RegionalMode]) {
        let bits = modes.iter().fold(0, |bits, &mode| bits | (1 << mode as u8));
        let mut current = self.write::<RegionalModes>();
        if current.0 == bits {
            return;
        }
        let changed = current.0 ^ bits;
        let reset_fire = changed & (1 << RegionalMode::Fire as u8) != 0;
        let reset_utilities = changed & (1 << RegionalMode::Utilities as u8) != 0;
        current.0 = bits;
        drop(current);
        if reset_utilities {
            self.write::<RegionalState>().utility.revision = None;
        }
        if reset_fire {
            *self.write::<FireHistory>() = FireHistory::default();
            self.initialize_fire_history();
        }
    }

    pub fn regional_mode_enabled(&self, mode: RegionalMode) -> bool {
        self.info_observation_enabled() && self.read::<RegionalModes>().0 & (1 << mode as u8) != 0
    }

    pub(crate) fn initialize_fire_history(&self) {
        if !self.regional_mode_enabled(RegionalMode::Fire) {
            return;
        }
        let boundary = self.info_boundary();
        let mut history = self.write::<FireHistory>();
        if history.epoch != boundary.source_epoch {
            let fires = self.read::<Fires>();
            let fleet = self.read::<FireFleet>();
            let mut next = FireHistory {
                epoch: boundary.source_epoch,
                last_gap: boundary.elapsed_tick,
                losses_cursor: fires.events.front().map(|event| event.seq),
                losses_end: fires
                    .events
                    .back()
                    .map(|event| event.seq)
                    .unwrap_or_default(),
                responses_cursor: fleet.retained_response_range().start,
                responses_end: fleet.retained_response_range().end,
                ..FireHistory::default()
            };
            next.seed_active(
                &fleet,
                &self.read::<ServiceIncidents>(),
                boundary.elapsed_tick.saturating_sub(FIRE_WINDOW),
            );
            *history = next;
        }
    }

    pub(crate) fn fire_history_write(
        &self,
    ) -> Option<crate::utils::resources::RefMut<'_, FireHistory>> {
        self.regional_mode_enabled(RegionalMode::Fire)
            .then(|| self.write::<FireHistory>())
    }

    pub fn fire_history(&self) -> Option<FireHistorySummary> {
        if !self.regional_mode_enabled(RegionalMode::Fire) {
            return None;
        }
        let boundary = self.info_boundary();
        let history = self.read::<FireHistory>();
        if history.epoch != boundary.source_epoch {
            return Some(FireHistorySummary::default());
        }
        Some(history.summary(boundary.elapsed_tick))
    }
}

const FIRE_WINDOW: u64 = 24 * TICKS_PER_HOUR;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FireHistorySummary {
    pub losses: u64,
    pub verified_arrivals: u64,
    pub p50_ticks: Option<u64>,
    pub p95_ticks: Option<u64>,
    pub complete: bool,
    pub paging: bool,
}

impl Default for FireHistorySummary {
    fn default() -> Self {
        Self {
            losses: 0,
            verified_arrivals: 0,
            p50_ticks: None,
            p95_ticks: None,
            complete: false,
            paging: true,
        }
    }
}

#[derive(Default)]
pub(crate) struct FireHistory {
    epoch: u64,
    last_gap: u64,
    losses_cursor: Option<u64>,
    losses_end: u64,
    responses_cursor: u64,
    responses_end: u64,
    // These lifetimes end with the incident, independently of window expiry.
    live_alarms: BTreeMap<u64, Tick>,
    seen: BTreeSet<u64>,
    losses: BTreeMap<Tick, u64>,
    arrivals: BTreeMap<(Tick, u64), u64>,
    loss_count: u64,
    durations: DurationRanks,
}

// Prefix counts give exact nearest-rank reads in 64 steps, without sorting the
// window or making the amount of work depend on the input's duration distribution.
#[derive(Default)]
struct DurationRanks {
    prefixes: BTreeMap<(u8, u64), u64>,
}

impl DurationRanks {
    fn count(&self, depth: u8, prefix: u64) -> u64 {
        self.prefixes
            .get(&(depth, prefix))
            .copied()
            .unwrap_or_default()
    }

    fn update(&mut self, value: u64, insert: bool) {
        for depth in 0..=64 {
            let prefix = if depth == 0 { 0 } else { value >> (64 - depth) };
            let key = (depth, prefix);
            if insert {
                *self.prefixes.entry(key).or_default() += 1;
            } else if let std::collections::btree_map::Entry::Occupied(mut entry) =
                self.prefixes.entry(key)
            {
                *entry.get_mut() -= 1;
                if *entry.get() == 0 {
                    entry.remove();
                }
            }
        }
    }

    fn percentile(&self, percentage: u64) -> Option<u64> {
        let count = self.count(0, 0);
        if count == 0 {
            return None;
        }
        let mut rank = (u128::from(count) * u128::from(percentage)).div_ceil(100) as u64;
        let mut prefix = 0;
        for depth in 1..=64 {
            prefix <<= 1;
            let left = self.count(depth, prefix);
            if rank > left {
                rank -= left;
                prefix |= 1;
            }
        }
        Some(prefix)
    }
}

impl FireHistory {
    pub(crate) fn ignite(&mut self, incident: FireIncidentView) {
        self.live_alarms.insert(incident.id, incident.alarm_tick);
    }

    pub(crate) fn end(&mut self, incident: FireIncidentView, loss: Option<Tick>) {
        self.live_alarms.remove(&incident.id);
        self.seen.remove(&incident.id);
        if let Some(tick) = loss {
            self.add_loss(tick);
        }
    }

    /// Bind the incidents already burning at the epoch to what the retained responses
    /// prove. The tail is read once, a constant 1,024 rows plus the capped incident table.
    /// An incident whose alarm precedes the tail may have had an earlier arrival, so any
    /// arrival at it later is a gap, not a first arrival.
    fn seed_active(&mut self, fleet: &FireFleet, incidents: &ServiceIncidents, since: u64) {
        let oldest = fleet.events().next().map(|event| event.tick);
        let mut first_arrival = BTreeMap::new();
        for event in fleet
            .events()
            .filter(|event| event.kind == FireResponseEventKind::Arrived)
        {
            first_arrival.entry(event.incident).or_insert(event.tick);
        }
        for &incident in incidents.active() {
            if oldest.is_some_and(|oldest| oldest >= incident.alarm_tick) {
                continue;
            }
            match first_arrival.get(&incident.id) {
                Some(&tick) => {
                    self.seen.insert(incident.id);
                    if tick.0 >= since {
                        self.add_arrival(incident, tick);
                    }
                }
                None => {
                    self.live_alarms.insert(incident.id, incident.alarm_tick);
                }
            }
        }
    }

    fn add_loss(&mut self, tick: Tick) {
        *self.losses.entry(tick).or_default() += 1;
        self.loss_count += 1;
    }

    pub(crate) fn arrive(&mut self, incident: FireIncidentView, now: Tick) {
        if !self.seen.insert(incident.id) {
            return;
        }
        if self.live_alarms.get(&incident.id) == Some(&incident.alarm_tick) {
            self.add_arrival(incident, now);
        } else {
            // A replacement may be the first retained response for a pre-epoch
            // incident. Its new trip phase carries no proof about earlier crews.
            self.last_gap = self.last_gap.max(now.0);
        }
    }

    fn add_arrival(&mut self, incident: FireIncidentView, tick: Tick) {
        if let Some(duration) = tick.0.checked_sub(incident.alarm_tick.0) {
            if self
                .arrivals
                .insert((tick, incident.id), duration)
                .is_none()
            {
                self.durations.update(duration, true);
            }
        }
    }

    fn maintain(&mut self, sim: &Simulation, now: u64, meter: &mut WorkMeter) {
        let since = now.saturating_sub(FIRE_WINDOW);
        let fires = sim.read::<Fires>();
        while let Some(seq) = self.losses_cursor {
            if seq > self.losses_end {
                self.losses_cursor = None;
                break;
            }
            if !meter.spend(WorkKind::Membership, 1) {
                break;
            }
            let index = fires.events.partition_point(|event| event.seq < seq);
            if let Some(event) = fires
                .events
                .get(index)
                .filter(|event| event.seq <= self.losses_end)
            {
                if event.kind == FireEventKind::Collapsed && event.tick.0 >= since {
                    self.add_loss(event.tick);
                }
                self.losses_cursor = event.seq.checked_add(1);
            } else {
                // A live append can displace an unread legacy row.
                self.losses_cursor = None;
            }
        }

        let fleet = sim.read::<FireFleet>();
        let incidents = sim.read::<ServiceIncidents>();
        let retained = fleet.retained_response_range();
        let oldest = fleet.events().next().map(|event| event.tick);
        self.responses_cursor = self.responses_cursor.max(retained.start);
        while self.responses_cursor < self.responses_end {
            if !meter.spend(WorkKind::Membership, 1) {
                break;
            }
            let index = (self.responses_cursor - retained.start) as usize;
            self.responses_cursor += 1;
            let Some(event) = fleet.response_event_at(index) else {
                break;
            };
            if event.kind != FireResponseEventKind::Arrived {
                continue;
            }
            let Some(&incident) = incidents
                .incident(event.site)
                .filter(|incident| incident.id == event.incident)
            else {
                continue;
            };
            if self.seen.insert(incident.id)
                && oldest.is_some_and(|oldest| oldest < incident.alarm_tick)
                && event.tick.0 >= since
            {
                self.add_arrival(incident, event.tick);
            }
        }

        while self
            .losses
            .first_key_value()
            .is_some_and(|(tick, _)| tick.0 < since)
        {
            if !meter.spend(WorkKind::Retire, 1) {
                break;
            }
            let (_, count) = self.losses.pop_first().unwrap();
            self.loss_count -= count;
        }
        while self
            .arrivals
            .first_key_value()
            .is_some_and(|((tick, _), _)| tick.0 < since)
        {
            if !meter.spend(WorkKind::Retire, 1) {
                break;
            }
            let (_, duration) = self.arrivals.pop_first().unwrap();
            self.durations.update(duration, false);
        }
    }

    fn summary(&self, now: u64) -> FireHistorySummary {
        let since = now.saturating_sub(FIRE_WINDOW);
        let expiring_losses = self
            .losses
            .first_key_value()
            .is_some_and(|(tick, _)| tick.0 < since);
        let expiring_arrivals = self
            .arrivals
            .first_key_value()
            .is_some_and(|((tick, _), _)| tick.0 < since);
        let paging = self.losses_cursor.is_some()
            || self.responses_cursor < self.responses_end
            || expiring_losses
            || expiring_arrivals;
        FireHistorySummary {
            losses: if expiring_losses { 0 } else { self.loss_count },
            verified_arrivals: if expiring_arrivals {
                0
            } else {
                self.durations.count(0, 0)
            },
            p50_ticks: (!expiring_arrivals)
                .then(|| self.durations.percentile(50))
                .flatten(),
            p95_ticks: (!expiring_arrivals)
                .then(|| self.durations.percentile(95))
                .flatten(),
            complete: !paging && since > self.last_gap,
            paging,
        }
    }
}

use std::ops::Bound::{Excluded, Unbounded};

use crate::map::{ElectricityNetworkID, RoadID, WaterSite, WaterSiteError, WaterSiteRequest};
use crate::map_dynamic::{
    active_business, connected_site_network, effective_load, network_readout, pipe_status,
    BuildingInfos, BuildingUtilityStatus, ElectricityFlow, NetworkLoad, UtilityFlow,
    UtilityNetworkReadout, UtilityNetworkState, UtilityTotals,
};
use crate::souls::residence::Residences;
use crate::utils::resources::Resources;

/// Inputs that discard the whole publication. Address, residence, owner and staffing
/// edits are applied per address instead.
#[derive(Clone, Copy, PartialEq, Eq)]
struct UtilityRevision {
    world: super::WorldToken,
    source_epoch: u64,
    graph: u64,
    water: u64,
}

impl UtilityRevision {
    fn new(sim: &Simulation, map: &Map) -> Self {
        Self {
            world: super::WorldToken {
                map_identity: map.identity(),
                world_epoch: sim.read::<super::Observation>().world_epoch,
            },
            source_epoch: sim.info_boundary().source_epoch,
            graph: map.electricity.generation(),
            water: map.environment().water_revision(),
        }
    }
}

/// Address edits are indexed by the latest edit in each square of this size, so the
/// index never outgrows the map however many edits arrive.
const EDIT_CELL_M: f32 = 64.0;
/// A read that must decide whether a queued edit touches its network examines at most
/// this many; beyond it the network reads as pending.
const PENDING_SCAN: usize = 64;

#[derive(Default)]
pub(crate) struct RegionalState {
    utility: UtilityPublication,
    retiring_utilities: std::collections::VecDeque<UtilityPublication>,
    address_changes: BTreeSet<BuildingID>,
    address_cells: BTreeMap<(i32, i32), u64>,
    /// Last known cell of each live address, for edits while the map is borrowed.
    site_cells: BTreeMap<BuildingID, (i32, i32)>,
    /// The latest edit whose position was unknown.
    address_unknown: u64,
    address_seq: u64,
    utility_revision: u64,
    track_epoch: u64,
    track_sequence: u64,
    track_gap: Option<u64>,
    latest_track_tick: Option<u64>,
}

#[derive(Default)]
struct UtilityPublication {
    revision: Option<UtilityRevision>,
    /// The flow sample the row alerts were last summarized from.
    sample_revision: u64,
    bootstrapped: bool,
    /// Alerts of the publication this one replaced, shown pending until it is built.
    held: Option<[UtilityAlert; 3]>,
    network_after: Option<ElectricityNetworkID>,
    filling: Option<ElectricityNetworkID>,
    refresh: Option<(u64, Option<ElectricityNetworkID>)>,
    changed: bool,
    site_network: BTreeMap<BuildingID, ElectricityNetworkID>,
    networks: BTreeMap<ElectricityNetworkID, NetworkRow>,
    alerts: AlertAccumulator,
}

// Contributions are kept exact so that a delta never accumulates rounding error:
// every f64 rate is a multiple of 2^-80 well beyond any rate the game produces.
const SCALE: f64 = (1_u128 << 80) as f64;

fn fixed(value: f64) -> i128 {
    (value * SCALE).round() as i128
}

fn real(value: i128) -> f64 {
    value as f64 / SCALE
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
struct Fixed {
    power_supply: i128,
    power_demand: i128,
    water_demand: i128,
    sewage_demand: i128,
    water_production: i128,
    sewage_capacity: i128,
}

impl Fixed {
    fn new(load: NetworkLoad) -> Self {
        Self {
            power_supply: load.power_supply_watts,
            power_demand: load.power_demand_watts,
            water_demand: fixed(load.pipes.water_demand),
            sewage_demand: fixed(load.pipes.sewage_demand),
            water_production: fixed(load.pipes.water_production),
            sewage_capacity: fixed(load.pipes.sewage_capacity),
        }
    }

    fn add(&mut self, other: Self) {
        self.power_supply = self.power_supply.saturating_add(other.power_supply);
        self.power_demand = self.power_demand.saturating_add(other.power_demand);
        self.water_demand = self.water_demand.saturating_add(other.water_demand);
        self.sewage_demand = self.sewage_demand.saturating_add(other.sewage_demand);
        self.water_production = self.water_production.saturating_add(other.water_production);
        self.sewage_capacity = self.sewage_capacity.saturating_add(other.sewage_capacity);
    }

    fn sub(&mut self, other: Self) {
        self.power_supply = self.power_supply.saturating_sub(other.power_supply);
        self.power_demand = self.power_demand.saturating_sub(other.power_demand);
        self.water_demand = self.water_demand.saturating_sub(other.water_demand);
        self.sewage_demand = self.sewage_demand.saturating_sub(other.sewage_demand);
        self.water_production = self.water_production.saturating_sub(other.water_production);
        self.sewage_capacity = self.sewage_capacity.saturating_sub(other.sewage_capacity);
    }

    fn load(self) -> NetworkLoad {
        NetworkLoad {
            power_supply_watts: self.power_supply,
            power_demand_watts: self.power_demand,
            pipes: UtilityTotals {
                water_production: real(self.water_production),
                water_demand: real(self.water_demand),
                sewage_capacity: real(self.sewage_capacity),
                sewage_demand: real(self.sewage_demand),
            },
        }
    }
}

/// The last contribution one address made to its network.
#[derive(Clone, Copy, PartialEq, Eq)]
struct SiteContribution {
    load: Fixed,
    live: bool,
    consumer: bool,
}

fn site_contribution(inputs: &UtilityInputs, id: BuildingID) -> Option<SiteContribution> {
    let map = inputs.map;
    let building = map.get(id)?;
    let load = effective_load(
        building,
        inputs.residences.by_building.get(&id),
        active_business(building, inputs.infos, inputs.sim.world()),
    );
    let mut rated = NetworkLoad::default();
    rated.add_rated_site(map, building, load, || {
        !map.environment().strict_water_siting()
            || crate::map::indexed_water_provider_site(map, id).is_some_and(|site| site.is_ok())
    });
    let live = !building.is_orphaned();
    Some(SiteContribution {
        load: Fixed::new(rated),
        live,
        consumer: live
            && (load.water_demand() > 0.0 || load.sewage_demand() > 0.0)
            && connected_site_network(map, building).is_some(),
    })
}

struct UtilityInputs<'a> {
    sim: &'a Simulation,
    map: &'a Map,
    infos: &'a BuildingInfos,
    residences: &'a Residences,
    power: &'a ElectricityFlow,
    flow: &'a UtilityFlow,
}

#[derive(Clone, Copy, Default)]
struct SiteCount {
    count: u64,
    first: Option<BuildingID>,
}

impl SiteCount {
    fn of(sites: &BTreeSet<BuildingID>) -> Self {
        Self {
            count: sites.len() as u64,
            first: sites.first().copied(),
        }
    }
}

#[derive(Default)]
struct NetworkRow {
    sites: BTreeMap<BuildingID, SiteContribution>,
    sum: Fixed,
    live: BTreeSet<BuildingID>,
    consumers: BTreeSet<BuildingID>,
    /// While the membership is read, only sites up to the cursor are accounted.
    filling: Option<Option<BuildingID>>,
    alerts: [UtilityAlert; 3],
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct UtilityAlert {
    pub count: u64,
    pub first: Option<BuildingID>,
    pub pending: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UtilityAlertSummary {
    pub stamp: ViewStamp,
    pub power: UtilityAlert,
    pub water: UtilityAlert,
    pub sewage: UtilityAlert,
}

#[derive(Default)]
struct AlertAccumulator {
    count: [u64; 3],
    pending: [u64; 3],
    first: [BTreeSet<(ElectricityNetworkID, BuildingID)>; 3],
}

impl AlertAccumulator {
    /// Withdraw a row's old alerts before publishing its new ones; the two share
    /// `(network, first)` keys when the first building did not change.
    fn replace(
        &mut self,
        id: ElectricityNetworkID,
        old: [UtilityAlert; 3],
        new: [UtilityAlert; 3],
    ) {
        for (index, alert) in old.into_iter().enumerate() {
            self.count[index] -= alert.count;
            self.pending[index] -= u64::from(alert.pending);
            if let Some(first) = alert.first {
                self.first[index].remove(&(id, first));
            }
        }
        for (index, alert) in new.into_iter().enumerate() {
            self.count[index] += alert.count;
            self.pending[index] += u64::from(alert.pending);
            if let Some(first) = alert.first {
                self.first[index].insert((id, first));
            }
        }
    }

    fn get(&self, index: usize) -> UtilityAlert {
        UtilityAlert {
            count: self.count[index],
            first: self.first[index].first().map(|&(_, id)| id),
            pending: self.pending[index] != 0,
        }
    }
}

impl NetworkRow {
    fn counted(&self, id: BuildingID) -> bool {
        self.filling
            .is_none_or(|cursor| cursor.is_some_and(|after| id <= after))
    }

    fn set(&mut self, id: BuildingID, contribution: Option<SiteContribution>) {
        if let Some(old) = self.sites.remove(&id) {
            self.sum.sub(old.load);
            self.live.remove(&id);
            self.consumers.remove(&id);
        }
        if let Some(new) = contribution {
            self.sum.add(new.load);
            if new.live {
                self.live.insert(id);
            }
            if new.consumer {
                self.consumers.insert(id);
            }
            self.sites.insert(id, new);
        }
    }

    fn pipes(
        &self,
        map: &Map,
        flow: &UtilityFlow,
        id: ElectricityNetworkID,
    ) -> Option<UtilityTotals> {
        let mut rated = self.sum.load();
        rated.cap_pipe_supply(flow.regional_sample(map, id)?);
        Some(rated.pipes)
    }

    fn summarize_alerts(
        &mut self,
        map: &Map,
        power: &ElectricityFlow,
        flow: &UtilityFlow,
        id: ElectricityNetworkID,
    ) {
        use crate::map_dynamic::UtilityStatus;
        let live = SiteCount::of(&self.live);
        let consumers = SiteCount::of(&self.consumers);
        let shortage = |count: SiteCount, status| UtilityAlert {
            count: if status == UtilityStatus::Shortage {
                count.count
            } else {
                0
            },
            first: if status == UtilityStatus::Shortage {
                count.first
            } else {
                None
            },
            pending: count.count != 0 && status == UtilityStatus::Unknown,
        };
        let pipes = pipe_status(Some(id), |_| self.pipes(map, flow, id));
        self.alerts = [
            if power.blackout(id) {
                UtilityAlert {
                    count: live.count,
                    first: live.first,
                    pending: false,
                }
            } else {
                UtilityAlert::default()
            },
            shortage(consumers, pipes.water),
            shortage(consumers, pipes.sewage),
        ];
    }
}

impl UtilityPublication {
    /// Alerts for the last complete state, which stay visible while a rebuild is pending.
    fn published_alerts(&self) -> [UtilityAlert; 3] {
        if self.bootstrapped {
            [0, 1, 2].map(|index| UtilityAlert {
                pending: false,
                ..self.alerts.get(index)
            })
        } else {
            self.held.unwrap_or_default()
        }
    }

    /// Release one unit of a retired publication.
    fn retire_step(&mut self) -> bool {
        if let Some(mut entry) = self.networks.first_entry() {
            let row = entry.get_mut();
            let progressed = row.sites.pop_first().is_some()
                | row.live.pop_first().is_some()
                | row.consumers.pop_first().is_some();
            if !progressed {
                entry.remove();
            }
            return true;
        }
        self.site_network.pop_first().is_some()
            || self
                .alerts
                .first
                .iter_mut()
                .any(|ids| ids.pop_first().is_some())
    }

    /// Replace one address's contribution to a network row.
    fn edit_row(
        &mut self,
        inputs: &UtilityInputs,
        network: ElectricityNetworkID,
        id: BuildingID,
        contribution: Option<SiteContribution>,
    ) {
        let Some(row) = self.networks.get_mut(&network) else {
            return;
        };
        let before = (row.sum, row.alerts);
        row.set(id, contribution);
        if row.filling.is_some() {
            return;
        }
        let old = row.alerts;
        row.summarize_alerts(inputs.map, inputs.power, inputs.flow, network);
        self.alerts.replace(network, old, row.alerts);
        self.changed |= (row.sum, row.alerts) != before;
    }

    fn apply_address(&mut self, inputs: &UtilityInputs, id: BuildingID) {
        let map = inputs.map;
        let old = self.site_network.get(&id).copied();
        let new = map
            .get(id)
            .and_then(|_| map.electricity.net_id(id))
            .filter(|network| map.electricity.networks.contains_key(network));
        if let Some(old) = old.filter(|&old| Some(old) != new) {
            self.edit_row(inputs, old, id, None);
            self.site_network.remove(&id);
        }
        let Some(network) = new else {
            return;
        };
        // A site the membership read has not reached is read fresh when it does.
        if !self
            .networks
            .get(&network)
            .is_some_and(|row| row.counted(id))
        {
            return;
        }
        let contribution = site_contribution(inputs, id);
        match contribution {
            Some(_) => self.site_network.insert(id, network),
            None => self.site_network.remove(&id),
        };
        self.edit_row(inputs, network, id, contribution);
    }
}

#[derive(Clone, Copy)]
enum DirtySource {
    Address,
    Residence,
    Owner,
}

impl Simulation {
    /// Advance regional publications on the owner or at a paused presentation boundary.
    pub fn maintain_regional_views(&self, stamp: ViewStamp, meter: &mut WorkMeter) {
        if self.regional_mode_enabled(RegionalMode::Fire) {
            self.initialize_fire_history();
            self.write::<FireHistory>()
                .maintain(self, stamp.elapsed_tick, meter);
        }
        if self.regional_mode_enabled(RegionalMode::Utilities) {
            let map = self.map();
            let revision = UtilityRevision::new(self, &map);
            self.write::<RegionalState>()
                .maintain_utilities(self, &map, revision, meter);
        }
        if self.regional_mode_enabled(RegionalMode::Environment) {
            self.maintain_regional_track(stamp, meter);
        }
    }

    fn maintain_regional_track(&self, stamp: ViewStamp, meter: &mut WorkMeter) {
        let mut state = self.write::<RegionalState>();
        if state.track_epoch != stamp.source_epoch {
            state.track_epoch = stamp.source_epoch;
            state.track_sequence = 0;
            state.track_gap = None;
            state.latest_track_tick = None;
        }
        self.track_activity(state.track_sequence, |read| match read {
            JournalRead::Changes(rows) => {
                for &(sequence, activity) in rows {
                    if !meter.spend(WorkKind::Expansion, 1) {
                        break;
                    }
                    state.track_sequence = sequence;
                    state.latest_track_tick = Some(activity.tick);
                }
            }
            JournalRead::Pending { .. } => {}
            JournalRead::Reseed { through } if through != state.track_sequence => {
                state.track_sequence = through;
                state.track_gap = Some(stamp.elapsed_tick);
            }
            JournalRead::Reseed { .. } => {}
        });
    }

    /// The regional consumer's delivery progress for B's all-train input.
    pub fn regional_track_progress(&self) -> Option<(u64, Option<u64>, Option<u64>)> {
        let state = self.read::<RegionalState>();
        (self.regional_mode_enabled(RegionalMode::Environment)
            && state.track_epoch == self.info_boundary().source_epoch)
            .then_some((
                state.track_sequence,
                state.latest_track_tick,
                state.track_gap,
            ))
    }

    /// Whether a queued edit may still change `network`'s published row.
    fn utility_edit_pending(&self, map: &Map, network: ElectricityNetworkID) -> bool {
        let state = self.read::<RegionalState>();
        let residences = self.read::<Residences>();
        let infos = self.read::<BuildingInfos>();
        let pending = state
            .address_changes
            .iter()
            .copied()
            .chain(residences.changes())
            .chain(infos.owner_changes())
            .take(PENDING_SCAN + 1)
            .enumerate()
            .any(|(seen, id)| {
                seen == PENDING_SCAN
                    || state.utility.site_network.get(&id) == Some(&network)
                    || map.electricity.net_id(id) == Some(network)
            });
        pending
    }

    fn utility_row_current(&self, map: &Map, network: ElectricityNetworkID) -> bool {
        let revision = UtilityRevision::new(self, map);
        let published = {
            let state = self.read::<RegionalState>();
            state.utility.revision == Some(revision)
                && state
                    .utility
                    .networks
                    .get(&network)
                    .is_some_and(|row| row.filling.is_none())
        };
        published && !self.utility_edit_pending(map, network)
    }

    pub(crate) fn regional_network_load(
        &self,
        map: &Map,
        network: ElectricityNetworkID,
    ) -> Option<(NetworkLoad, bool)> {
        if !self.utility_row_current(map, network) {
            return None;
        }
        let rated = self
            .read::<RegionalState>()
            .utility
            .networks
            .get(&network)?
            .sum
            .load();
        let sample = self.read::<UtilityFlow>().regional_sample(map, network);
        let mut load = rated;
        load.cap_pipe_supply(sample.unwrap_or_default());
        Some((load, sample.is_some()))
    }

    pub(crate) fn regional_pipes(
        &self,
        map: &Map,
        network: ElectricityNetworkID,
    ) -> Option<UtilityTotals> {
        self.regional_network_load(map, network)
            .and_then(|(load, sampled)| sampled.then_some(load.pipes))
    }

    pub fn regional_network_readout(
        &self,
        network: Option<ElectricityNetworkID>,
    ) -> UtilityNetworkReadout {
        let map = self.map();
        let mut readout = network_readout(
            &map,
            &self.read::<ElectricityFlow>(),
            &self.read::<UtilityFlow>(),
            network,
            |id| self.regional_pipes(&map, id),
            true,
        );
        if let Some(id) = readout.network {
            if !self.utility_row_current(&map, id) {
                readout.electricity = UtilityNetworkState::Updating;
                readout.power_totals = None;
            }
        }
        readout
    }

    /// The display key of the utility overlays. It changes when a published row's
    /// output changes, not on every edit that leaves the output as it was.
    pub fn regional_utility_revision(&self) -> RegionalRevision {
        let map = self.map();
        let state = self.read::<RegionalState>();
        use std::hash::{Hash, Hasher};
        let mut hash = std::hash::DefaultHasher::new();
        state.utility_revision.hash(&mut hash);
        self.read::<UtilityFlow>()
            .regional_sample_revision()
            .hash(&mut hash);
        RegionalRevision::new(&map, self.info_view_stamp(), hash.finish())
    }

    pub fn utility_display_at(&self, target: UtilityTarget) -> Option<UtilityNetworkReadout> {
        if !self.regional_mode_enabled(RegionalMode::Utilities) {
            return None;
        }
        let map = self.map();
        let network = match target {
            UtilityTarget::Road(id) => {
                map.get(id)?;
                map.electricity.net_id(id)
            }
            UtilityTarget::Building(id) => connected_site_network(&map, map.get(id)?),
        };
        Some(self.regional_network_readout(network))
    }

    pub fn utility_site_status(&self, site: BuildingID) -> Option<BuildingUtilityStatus> {
        self.regional_mode_enabled(RegionalMode::Utilities)
            .then(|| crate::map_dynamic::SiteUtilityReader::for_display(self).status(site))
            .flatten()
    }

    pub fn placement_siting_page(
        &self,
        request: WaterSiteRequest,
        cursor: &mut Option<crate::map::WaterSitingCursor>,
        meter: &mut WorkMeter,
    ) -> Option<Poll<crate::map::WaterSitingProof>> {
        self.regional_mode_enabled(RegionalMode::Placement)
            .then(|| crate::map::water_siting_page(&self.map(), request, cursor, meter))
    }

    pub fn utility_siting_at(&self, site: BuildingID) -> Option<UtilitySiting> {
        if !self.regional_mode_enabled(RegionalMode::Utilities) {
            return None;
        }
        let map = self.map();
        WaterSiteRequest::for_placement(
            map.get(site)?.kind,
            map.get(site)?.obb,
            map.get(site)?.connected_road,
        )?;
        Some(
            crate::map::indexed_water_provider_site(&map, site)
                .map_or(UtilitySiting::Pending, UtilitySiting::Ready),
        )
    }

    /// Citywide alert totals. Edits and rebuilds mark the totals pending; they never
    /// withdraw an alert that was active.
    pub fn utility_alert_summary(&self) -> Option<UtilityAlertSummary> {
        if !self.regional_mode_enabled(RegionalMode::Utilities) {
            return None;
        }
        let map = self.map();
        let revision = UtilityRevision::new(self, &map);
        let state = self.read::<RegionalState>();
        let utilities = &state.utility;
        let edits = !state.address_changes.is_empty()
            || self.read::<Residences>().first_change().is_some()
            || self.read::<BuildingInfos>().first_owner_change().is_some();
        let pending = utilities.revision != Some(revision)
            || !utilities.bootstrapped
            || utilities.sample_revision != self.read::<UtilityFlow>().regional_sample_revision()
            || edits;
        let alerts = if utilities.bootstrapped {
            [0, 1, 2].map(|index| utilities.alerts.get(index))
        } else {
            utilities.published_alerts()
        };
        let [power, water, sewage] = alerts.map(|alert| UtilityAlert {
            pending: alert.pending || pending,
            ..alert
        });
        Some(UtilityAlertSummary {
            stamp: self.info_view_stamp(),
            power,
            water,
            sewage,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UtilityTarget {
    Road(RoadID),
    Building(BuildingID),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum UtilitySiting {
    Pending,
    Ready(Result<WaterSite, WaterSiteError>),
}

pub(crate) fn regional_address_changed(resources: &Resources, building: BuildingID) {
    let position = match resources.try_read::<Map>() {
        Ok(map) => {
            // Site removal stamps the old location. Later owner or worker
            // cleanup cannot change coverage at an already removed site.
            let Some(site) = map.get(building) else {
                return;
            };
            Some(site.obb.center())
        }
        Err(_) => None,
    };
    record_address_change(resources, building, position);
}

fn record_address_change(resources: &Resources, building: BuildingID, position: Option<Vec2>) {
    // Coverage display samples use this stamp even across observation changes.
    let modes = resources.read::<RegionalModes>().0;
    let mut state = resources.write::<RegionalState>();
    if modes & (1 << RegionalMode::Utilities as u8) != 0 {
        state.address_changes.insert(building);
    }
    state.address_seq = state.address_seq.wrapping_add(1);
    let seq = state.address_seq;
    let cell = match position {
        Some(position) => {
            let cell = edit_cell(position);
            state.site_cells.insert(building, cell);
            Some(cell)
        }
        None => state.site_cells.get(&building).copied(),
    };
    match cell {
        Some(cell) => {
            state.address_cells.insert(cell, seq);
        }
        None => state.address_unknown = seq,
    }
}

fn edit_cell(position: Vec2) -> (i32, i32) {
    (
        (position.x / EDIT_CELL_M).floor() as i32,
        (position.y / EDIT_CELL_M).floor() as i32,
    )
}

/// The position of the latest recorded address edit.
pub(crate) fn regional_address_seq(sim: &Simulation) -> u64 {
    sim.read::<RegionalState>().address_seq
}

/// Whether an address edit after `sample` may lie within `reach` of `center`. The
/// index is conservative by up to one cell.
pub(crate) fn regional_address_edit_near(
    sim: &Simulation,
    sample: u64,
    center: Vec2,
    reach: f32,
) -> bool {
    let state = sim.read::<RegionalState>();
    if state.address_seq == sample {
        return false;
    }
    if state.address_unknown > sample {
        return true;
    }
    let (x0, y0) = edit_cell(center - Vec2::splat(reach));
    let (x1, y1) = edit_cell(center + Vec2::splat(reach));
    (x0..=x1).any(|x| {
        (y0..=y1).any(|y| {
            state
                .address_cells
                .get(&(x, y))
                .is_some_and(|&seq| seq > sample)
        })
    })
}

pub(crate) fn regional_site_removed(sim: &mut Simulation, building: BuildingID, position: Vec2) {
    // Cargo at a removed site is the caller's to stage or cancel: the closure
    // sweep owns it once the site is recorded, and no sweep means the caller
    // cancels through `cancel_removed` itself.
    record_address_change(&sim.resources, building, Some(position));
    // Keep the cell's edit stamp, but retire this generation of the site.
    sim.write::<RegionalState>().site_cells.remove(&building);
}

pub(crate) fn regional_owner_removed(
    sim: &mut Simulation,
    building: BuildingID,
    _owner: crate::SoulID,
) {
    // As in `regional_site_removed`: the caller stages or cancels the owner's
    // cargo around the closure sweep.
    regional_address_changed(&sim.resources, building);
}

impl RegionalState {
    fn next_dirty(&self, sim: &Simulation) -> Option<(DirtySource, BuildingID)> {
        self.address_changes
            .first()
            .map(|&id| (DirtySource::Address, id))
            .or_else(|| {
                sim.read::<Residences>()
                    .first_change()
                    .map(|id| (DirtySource::Residence, id))
            })
            .or_else(|| {
                sim.read::<BuildingInfos>()
                    .first_owner_change()
                    .map(|id| (DirtySource::Owner, id))
            })
    }

    fn maintain_utilities(
        &mut self,
        sim: &Simulation,
        map: &Map,
        revision: UtilityRevision,
        meter: &mut WorkMeter,
    ) {
        let flow = sim.read::<UtilityFlow>();
        let power = sim.read::<ElectricityFlow>();
        let sample_revision = flow.regional_sample_revision();
        if self.utility.revision != Some(revision) {
            let held = Some(self.utility.published_alerts());
            let previous = std::mem::replace(
                &mut self.utility,
                UtilityPublication {
                    revision: Some(revision),
                    sample_revision,
                    held,
                    ..UtilityPublication::default()
                },
            );
            self.retiring_utilities.push_back(previous);
            self.utility_revision = self.utility_revision.wrapping_add(1);
        }
        while let Some(previous) = self.retiring_utilities.front_mut() {
            if !meter.spend(WorkKind::Retire, 1) {
                break;
            }
            if !previous.retire_step() {
                self.retiring_utilities.pop_front();
            }
        }

        while let Some((source, id)) = self.next_dirty(sim) {
            if !meter.spend(WorkKind::Expansion, 1) {
                return;
            }
            match source {
                DirtySource::Address => {
                    self.address_changes.remove(&id);
                }
                DirtySource::Residence => sim.write::<Residences>().take_change(id),
                DirtySource::Owner => sim.write::<BuildingInfos>().take_owner_change(id),
            }
            let infos = sim.read::<BuildingInfos>();
            let residences = sim.read::<Residences>();
            let inputs = UtilityInputs {
                sim,
                map,
                infos: &infos,
                residences: &residences,
                power: &power,
                flow: &flow,
            };
            self.utility.apply_address(&inputs, id);
        }
        if std::mem::take(&mut self.utility.changed) {
            self.utility_revision = self.utility_revision.wrapping_add(1);
        }

        let infos = sim.read::<BuildingInfos>();
        let residences = sim.read::<Residences>();
        let inputs = UtilityInputs {
            sim,
            map,
            infos: &infos,
            residences: &residences,
            power: &power,
            flow: &flow,
        };
        let utilities = &mut self.utility;
        while !utilities.bootstrapped {
            let id = match utilities.filling {
                Some(id) => id,
                None => {
                    let start = utilities.network_after.map_or(Unbounded, Excluded);
                    let next = map
                        .electricity
                        .networks
                        .range((start, Unbounded))
                        .next()
                        .map(|(&id, _)| id);
                    let Some(id) = next else {
                        utilities.bootstrapped = true;
                        utilities.held = None;
                        self.utility_revision = self.utility_revision.wrapping_add(1);
                        break;
                    };
                    if !meter.spend(WorkKind::Expansion, 1) {
                        return;
                    }
                    utilities.networks.insert(
                        id,
                        NetworkRow {
                            filling: Some(None),
                            ..NetworkRow::default()
                        },
                    );
                    utilities.filling = Some(id);
                    id
                }
            };
            let row = utilities.networks.get_mut(&id).unwrap();
            let after = row.filling.flatten();
            let mut sites = map.electricity.networks[&id]
                .buildings
                .range((after.map_or(Unbounded, Excluded), Unbounded));
            while let Some(&site) = sites.next() {
                if !meter.spend(WorkKind::Membership, 1) {
                    return;
                }
                row.filling = Some(Some(site));
                if let Some(contribution) = site_contribution(&inputs, site) {
                    row.set(site, Some(contribution));
                    utilities.site_network.insert(site, id);
                }
            }
            row.filling = None;
            let old = row.alerts;
            row.summarize_alerts(map, &power, &flow, id);
            utilities.alerts.replace(id, old, row.alerts);
            utilities.network_after = Some(id);
            utilities.filling = None;
        }

        // The flow sample moved: summarize each row's alerts again from its own sites.
        if utilities.bootstrapped && utilities.sample_revision != sample_revision {
            let mut after = match utilities.refresh {
                Some((target, after)) if target == sample_revision => after,
                _ => None,
            };
            let start = after.map_or(Unbounded, Excluded);
            for (&id, row) in utilities.networks.range_mut((start, Unbounded)) {
                if !meter.spend(WorkKind::Expansion, 1) {
                    utilities.refresh = Some((sample_revision, after));
                    return;
                }
                let old = row.alerts;
                row.summarize_alerts(map, &power, &flow, id);
                utilities.alerts.replace(id, old, row.alerts);
                after = Some(id);
            }
            utilities.refresh = None;
            utilities.sample_revision = sample_revision;
            self.utility_revision = self.utility_revision.wrapping_add(1);
        }
    }
}

use common::ChunkID_256;
use std::task::Poll;

use crate::map::{
    ProjectFilter, ProjectKind, SpatialPickCursor, TerrainChunkID, WaterTile, WaterTileCoord,
    TERRAIN_CHUNK_RESOLUTION,
};
use crate::map_dynamic::{service_display_row, CoverageGrid, EnvGrid, ServiceDisplayRow};
use crate::souls::happiness::Happiness;
use crate::souls::service_dispatch::{service_station, FireResponseBlocker};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FieldLayer {
    Pollution,
    LandValue,
    Happiness,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FieldSample {
    pub building: Option<BuildingID>,
    pub position: Vec2,
    pub value: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RegionalRevision {
    pub world: super::WorldToken,
    pub source_epoch: u64,
    pub edit_seq: u64,
    pub graph: u64,
    pub topology: (u64, u64),
    pub terrain: u64,
    pub water: u64,
    pub data: u64,
}

impl RegionalRevision {
    fn new(map: &Map, stamp: ViewStamp, data: u64) -> Self {
        Self {
            world: stamp.world(),
            source_epoch: stamp.source_epoch,
            edit_seq: stamp.edit_seq,
            graph: map.electricity.generation(),
            topology: stamp.topology_revision,
            terrain: map.environment().terrain_revision(),
            water: map.environment().water_revision(),
            data,
        }
    }
}

pub struct RegionalPage<T> {
    pub stamp: ViewStamp,
    pub status: ReadStatus,
    pub rows: Vec<T>,
    pub work: super::Work,
}

impl<T> RegionalPage<T> {
    fn new(stamp: ViewStamp, status: ReadStatus) -> Self {
        Self {
            stamp,
            status,
            rows: Vec::new(),
            work: super::Work::default(),
        }
    }

    fn finish(mut self, status: ReadStatus, meter: &WorkMeter, before: super::Work) -> Self {
        self.status = status;
        self.work = meter.work().since(before);
        self
    }
}

const PAGING: ReadStatus = ReadStatus::Partial {
    reason: PartialReason::WorkLimit,
    scope: Resolution::Numeric,
};

pub struct FieldCursor {
    revision: RegionalRevision,
    layer: FieldLayer,
    chunk: ChunkID_256,
    stride: usize,
    offset: usize,
    spatial: Option<RegionalCandidates>,
}

pub struct RegionalCandidates {
    raw: SpatialPickCursor,
    seen: BTreeSet<ProjectKind>,
}

impl RegionalCandidates {
    pub fn new(bounds: AABB) -> Option<Self> {
        Some(Self {
            raw: SpatialPickCursor::new(bounds)?,
            seen: BTreeSet::new(),
        })
    }

    pub fn next(
        &mut self,
        map: &Map,
        filter: ProjectFilter,
        meter: &mut WorkMeter,
    ) -> Poll<Option<ProjectKind>> {
        loop {
            let Poll::Ready(raw) = self.raw.next(map.spatial_map(), filter, meter) else {
                return Poll::Pending;
            };
            let Some(kind) = raw else {
                return Poll::Ready(None);
            };
            if self.seen.insert(kind) {
                return Poll::Ready(Some(kind));
            }
        }
    }
}

pub struct ProviderCursor {
    revision: RegionalRevision,
    bounds: AABB,
    kind: ServiceKind,
    spatial: RegionalCandidates,
}

impl Simulation {
    pub fn regional_field_revision(&self, layer: FieldLayer) -> RegionalRevision {
        let data = match layer {
            FieldLayer::Pollution | FieldLayer::LandValue => {
                self.read::<EnvGrid>().regional_revision
            }
            FieldLayer::Happiness => self.read::<Happiness>().regional_revision,
        };
        RegionalRevision::new(&self.map(), self.info_view_stamp(), data)
    }

    pub fn field_chunk(
        &self,
        layer: FieldLayer,
        chunk: ChunkID_256,
        lod: u8,
        cursor: &mut Option<FieldCursor>,
        meter: &mut WorkMeter,
    ) -> RegionalPage<FieldSample> {
        let stamp = self.info_view_stamp();
        if !self.regional_mode_enabled(RegionalMode::Environment) {
            *cursor = None;
            return RegionalPage::new(stamp, ReadStatus::Unavailable(UnavailableReason::Disabled));
        }
        let revision = self.regional_field_revision(layer);
        let side = ChunkID_256::SIZE as usize / EnvGrid::CELL_SIZE as usize;
        let stride = 1 << lod.min(side.ilog2() as u8);
        let state = match &mut *cursor {
            Some(state)
                if (state.revision, state.layer, state.chunk, state.stride)
                    == (revision, layer, chunk, stride) =>
            {
                state
            }
            slot => slot.insert(FieldCursor {
                revision,
                layer,
                chunk,
                stride,
                offset: 0,
                spatial: (layer != FieldLayer::Pollution)
                    .then(|| RegionalCandidates::new(chunk.bbox()))
                    .flatten(),
            }),
        };
        let before = meter.work();
        let mut page = RegionalPage::new(stamp, ReadStatus::Ready);
        let env = self.read::<EnvGrid>();
        if layer == FieldLayer::Pollution {
            while state.offset < side * side {
                if !meter.spend(WorkKind::RawCell, 1) {
                    return page.finish(PAGING, meter, before);
                }
                let x = state.offset % side;
                let y = state.offset / side;
                state.offset += 1;
                // Keep the authoritative 32 m cells. At coarser scale, publish
                // center samples of the original field on a coarser lattice.
                if x % stride != stride / 2 || y % stride != stride / 2 {
                    continue;
                }
                let position = chunk.corner()
                    + geom::vec2(x as f32 + 0.5, y as f32 + 0.5) * EnvGrid::CELL_SIZE;
                page.rows.push(FieldSample {
                    building: None,
                    position,
                    value: env.pollution_at(position),
                });
            }
        } else if let Some(spatial) = &mut state.spatial {
            let map = self.map();
            let happiness = self.read::<Happiness>();
            loop {
                // Charge a projection before consuming its candidate.
                if meter.remaining(WorkKind::Projection) == 0 {
                    return page.finish(PAGING, meter, before);
                }
                let id = match spatial.next(&map, ProjectFilter::BUILDING, meter) {
                    Poll::Ready(Some(ProjectKind::Building(id))) => id,
                    Poll::Ready(Some(_)) => continue,
                    Poll::Ready(None) => break,
                    Poll::Pending => return page.finish(PAGING, meter, before),
                };
                meter.spend(WorkKind::Projection, 1);
                let Some(building) = map.get(id) else {
                    continue;
                };
                let position = building.obb.center();
                if ChunkID_256::new(position) != chunk {
                    continue;
                }
                let value = match layer {
                    FieldLayer::LandValue => env.land_value_sample(id),
                    FieldLayer::Happiness => happiness.score(id),
                    FieldLayer::Pollution => unreachable!(),
                };
                if let Some(value) = value {
                    page.rows.push(FieldSample {
                        building: Some(id),
                        position,
                        value: f32::from(value),
                    });
                }
            }
        }
        *cursor = None;
        page.finish(ReadStatus::Ready, meter, before)
    }

    pub fn regional_coverage_revision(&self, kind: ServiceKind) -> RegionalRevision {
        use std::hash::{Hash, Hasher};
        let mut hash = std::hash::DefaultHasher::new();
        // Currency is judged per row when it is read; an edit does not restart a page.
        self.read::<CoverageGrid>().revision(kind).hash(&mut hash);
        RegionalRevision::new(&self.map(), self.info_view_stamp(), hash.finish())
    }

    pub fn provider_page(
        &self,
        kind: ServiceKind,
        bounds: AABB,
        cursor: &mut Option<ProviderCursor>,
        meter: &mut WorkMeter,
    ) -> RegionalPage<ServiceDisplayRow> {
        let stamp = self.info_view_stamp();
        if !self.regional_mode_enabled(RegionalMode::Coverage) {
            *cursor = None;
            return RegionalPage::new(stamp, ReadStatus::Unavailable(UnavailableReason::Disabled));
        }
        let revision = self.regional_coverage_revision(kind);
        let state = match &mut *cursor {
            Some(state)
                if state.revision == revision && state.bounds == bounds && state.kind == kind =>
            {
                state
            }
            slot => {
                let Some(spatial) = RegionalCandidates::new(bounds) else {
                    return RegionalPage::new(
                        stamp,
                        ReadStatus::Unavailable(UnavailableReason::InvalidKey),
                    );
                };
                slot.insert(ProviderCursor {
                    revision,
                    bounds,
                    kind,
                    spatial,
                })
            }
        };
        let before = meter.work();
        let map = self.map();
        let mut page = RegionalPage::new(stamp, ReadStatus::Ready);
        loop {
            if meter.remaining(WorkKind::Projection) == 0 {
                return page.finish(PAGING, meter, before);
            }
            let id = match state.spatial.next(&map, ProjectFilter::BUILDING, meter) {
                Poll::Ready(Some(ProjectKind::Building(id))) => id,
                Poll::Ready(Some(_)) => continue,
                Poll::Ready(None) => break,
                Poll::Pending => return page.finish(PAGING, meter, before),
            };
            meter.spend(WorkKind::Projection, 1);
            let Some(building) = map
                .get(id)
                .filter(|building| bounds.contains(building.obb.center()))
            else {
                continue;
            };
            if let Some(row) = service_display_row(self, &map, building, kind) {
                page.rows.push(row);
            }
        }
        *cursor = None;
        page.finish(ReadStatus::Ready, meter, before)
    }

    pub fn service_coverage_at(&self, kind: ServiceKind, id: BuildingID) -> super::Sample<f32> {
        use super::Sample;
        let map = self.map();
        if map.get(id).is_none() {
            return Sample::InvalidKey;
        }
        let coverage = self.read::<CoverageGrid>();
        if !self.regional_mode_enabled(RegionalMode::Coverage)
            || !coverage.receiver_current(self, &map, kind, map.get(id).unwrap())
        {
            return Sample::Missing;
        }
        let score = coverage.coverage(id, kind);
        if score == 0.0 {
            Sample::CoveredZero
        } else {
            Sample::Covered(score)
        }
    }

    pub fn service_display_at(
        &self,
        kind: ServiceKind,
        id: BuildingID,
    ) -> Option<ServiceDisplayRow> {
        if !self.regional_mode_enabled(RegionalMode::Coverage) {
            return None;
        }
        let map = self.map();
        service_display_row(self, &map, map.get(id)?, kind)
    }

    pub fn hydrology_revision(&self) -> RegionalRevision {
        RegionalRevision {
            edit_seq: 0,
            graph: 0,
            topology: (0, 0),
            ..self.regional_map_revision()
        }
    }

    pub fn regional_map_revision(&self) -> RegionalRevision {
        RegionalRevision::new(&self.map(), self.info_view_stamp(), 0)
    }

    pub fn water_chunk(
        &self,
        chunk: TerrainChunkID,
        cursor: &mut Option<WaterChunkCursor>,
        meter: &mut WorkMeter,
    ) -> RegionalPage<WaterTile> {
        let stamp = self.info_view_stamp();
        if !self.regional_mode_enabled(RegionalMode::Hydrology) {
            *cursor = None;
            return RegionalPage::new(stamp, ReadStatus::Unavailable(UnavailableReason::Disabled));
        }
        let map = self.map();
        let env = map.environment();
        if env.get_chunk(chunk).is_none() {
            *cursor = None;
            return RegionalPage::new(
                stamp,
                ReadStatus::Unavailable(UnavailableReason::InvalidKey),
            );
        }
        let revision = self.hydrology_revision();
        let state = match &mut *cursor {
            Some(state) if state.revision == revision && state.chunk == chunk => state,
            slot => slot.insert(WaterChunkCursor {
                revision,
                chunk,
                offset: 0,
            }),
        };
        let before = meter.work();
        let mut page = RegionalPage::new(stamp, ReadStatus::Ready);
        if state.offset == 0 {
            if !meter.spend(WorkKind::Expansion, 1) {
                return page.finish(PAGING, meter, before);
            }
            if !env.has_wet_chunk(chunk) {
                *cursor = None;
                return page.finish(ReadStatus::Ready, meter, before);
            }
        }
        let side = TERRAIN_CHUNK_RESOLUTION;
        while state.offset < side * side {
            if !meter.spend(WorkKind::RawCell, 1) {
                return page.finish(PAGING, meter, before);
            }
            let tile = WaterTileCoord(
                chunk.0 * side as i16 + (state.offset % side) as i16,
                chunk.1 * side as i16 + (state.offset / side) as i16,
            );
            state.offset += 1;
            if let Some(sample) = env.water_at(tile.center()) {
                page.rows.push(WaterTile { tile, sample });
            }
        }
        *cursor = None;
        page.finish(ReadStatus::Ready, meter, before)
    }
}

pub struct WaterChunkCursor {
    revision: RegionalRevision,
    chunk: TerrainChunkID,
    offset: usize,
}

#[derive(Clone, Copy, Debug)]
pub enum FireMarker {
    Incident {
        incident: FireIncidentView,
        arrived: bool,
        blocker: Option<FireResponseBlocker>,
    },
    Station {
        site: BuildingID,
        position: Vec3,
        busy: bool,
        blocked: bool,
    },
}

pub struct FireCursor {
    revision: RegionalRevision,
    bounds: AABB,
    after: Option<BuildingID>,
    stations: Option<RegionalCandidates>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ActiveFireSummary {
    pub active: usize,
    pub on_scene: usize,
    pub awaiting: usize,
    pub oldest_pending_ticks: u64,
}

impl Simulation {
    /// The active incident table has an authoritative simulation cap. The
    /// separate station page walks spatial memberships only in the view.
    pub fn fire_page(
        &self,
        bounds: AABB,
        cursor: &mut Option<FireCursor>,
        meter: &mut WorkMeter,
    ) -> RegionalPage<FireMarker> {
        let stamp = self.info_view_stamp();
        if !self.regional_mode_enabled(RegionalMode::Fire) {
            *cursor = None;
            return RegionalPage::new(stamp, ReadStatus::Unavailable(UnavailableReason::Disabled));
        }
        let map = self.map();
        let data = {
            use std::hash::{Hash, Hasher};
            let mut hash = std::hash::DefaultHasher::new();
            self.read::<ServiceIncidents>()
                .table_revision()
                .hash(&mut hash);
            hash.finish()
        };
        let revision = RegionalRevision::new(&map, stamp, data);
        let state = match &mut *cursor {
            Some(state) if state.revision == revision && state.bounds == bounds => state,
            slot => slot.insert(FireCursor {
                revision,
                bounds,
                after: None,
                stations: None,
            }),
        };
        let before = meter.work();
        let mut page = RegionalPage::new(stamp, ReadStatus::Ready);
        if state.stations.is_none() {
            let incidents = self.read::<ServiceIncidents>();
            let fleet = self.read::<FireFleet>();
            for &incident in incidents.active_after(state.after) {
                if !meter.spend(WorkKind::Membership, 1) {
                    return page.finish(PAGING, meter, before);
                }
                state.after = Some(incident.site);
                if bounds.contains(incident.position.xy()) {
                    page.rows.push(FireMarker::Incident {
                        incident,
                        arrived: fleet
                            .response(incident.site, incident.id)
                            .is_some_and(|response| response.arrived),
                        blocker: fleet.incident_blocker(incident),
                    });
                }
            }
            state.stations = RegionalCandidates::new(bounds);
        }
        if let Some(spatial) = &mut state.stations {
            loop {
                if meter.remaining(WorkKind::Projection) == 0 {
                    return page.finish(PAGING, meter, before);
                }
                let id = match spatial.next(&map, ProjectFilter::BUILDING, meter) {
                    Poll::Ready(Some(ProjectKind::Building(id))) => id,
                    Poll::Ready(Some(_)) => continue,
                    Poll::Ready(None) => break,
                    Poll::Pending => return page.finish(PAGING, meter, before),
                };
                meter.spend(WorkKind::Projection, 1);
                let Some(building) = map
                    .get(id)
                    .filter(|building| bounds.contains(building.door_pos.xy()))
                else {
                    continue;
                };
                if let Some(station) = service_station(self, id) {
                    page.rows.push(FireMarker::Station {
                        site: id,
                        position: building.door_pos,
                        busy: station.phase.is_some(),
                        blocked: station.blocker.is_some(),
                    });
                }
            }
        }
        *cursor = None;
        page.finish(ReadStatus::Ready, meter, before)
    }

    pub fn active_fire_summary(&self, meter: &mut WorkMeter) -> Option<ActiveFireSummary> {
        if !self.regional_mode_enabled(RegionalMode::Fire) {
            return None;
        }
        let mut summary = ActiveFireSummary::default();
        let now = self.info_boundary().elapsed_tick;
        let incidents = self.read::<ServiceIncidents>();
        let fleet = self.read::<FireFleet>();
        for incident in incidents.active() {
            if !meter.spend(WorkKind::Membership, 1) {
                return None;
            }
            summary.active += 1;
            if fleet
                .response(incident.site, incident.id)
                .is_some_and(|response| response.arrived)
            {
                summary.on_scene += 1;
            } else {
                summary.awaiting += 1;
                summary.oldest_pending_ticks = summary
                    .oldest_pending_ticks
                    .max(now.saturating_sub(incident.alarm_tick.0));
            }
        }
        Some(summary)
    }

    pub fn fire_route_page(
        &self,
        site: BuildingID,
        cursor: Option<ReadCursor>,
        meter: &mut WorkMeter,
    ) -> ReadPage<[Vec3; 2]> {
        let stamp = self.info_view_stamp();
        if !self.regional_mode_enabled(RegionalMode::Fire) {
            return ReadPage::pending(stamp, Some(UnavailableReason::Disabled));
        }
        let incidents = self.read::<ServiceIncidents>();
        let fleet = self.read::<FireFleet>();
        let truck = fleet.station_truck(site).or_else(|| {
            let incident = incidents.incident(site)?;
            fleet
                .response(site, incident.id)
                .map(|response| response.truck)
        });
        let Some((truck_id, truck)) = truck.and_then(|id| Some((id, self.get(id)?))) else {
            return ReadPage::pending(stamp, Some(UnavailableReason::InvalidKey));
        };
        let tag = truck_id.data().as_ffi();
        let (mut segment, mut point, connector) = match cursor {
            Some(ReadCursor {
                stamp: old,
                position:
                    CursorPosition::CellSlot {
                        cell: [low, high, segment],
                        slot,
                    },
            }) if old == stamp && (low as u32 as u64 | (high as u32 as u64) << 32) == tag => {
                (segment as usize, slot as usize, false)
            }
            _ => (0, 0, true),
        };
        let map = self.map();
        let before = meter.work();
        let mut rows = Vec::new();
        if connector {
            if let Some(destination) = truck.it.get_point() {
                if !meter.spend(WorkKind::Vertex, 2) {
                    return ReadPage {
                        stamp,
                        rows,
                        cursor: None,
                        status: PAGING,
                        work: meter.work().since(before),
                    };
                }
                rows.push([truck.trans.pos, destination]);
            }
        }
        if let Some(route) = truck.it.get_route() {
            while let Some(step) = route
                .reversed_route
                .len()
                .checked_sub(segment + 1)
                .and_then(|index| route.reversed_route.get(index))
            {
                if point == 0 && !meter.spend(WorkKind::Membership, 1) {
                    break;
                }
                if let Some(points) = step.raw_points(&map) {
                    let points = points.as_slice();
                    while let Some(pair) = points.get(point..point + 2) {
                        if !meter.spend(WorkKind::Vertex, 2) {
                            break;
                        }
                        rows.push(if step.dir == crate::map::TraverseDirection::Forward {
                            [pair[0], pair[1]]
                        } else {
                            let end = points.len() - 1 - point;
                            [points[end], points[end - 1]]
                        });
                        point += 1;
                    }
                    if point + 1 < points.len() {
                        break;
                    }
                }
                segment += 1;
                point = 0;
            }
            if segment < route.reversed_route.len() {
                let position = CursorPosition::CellSlot {
                    cell: [tag as i32, (tag >> 32) as i32, segment as i32],
                    slot: point as u32,
                };
                return ReadPage {
                    stamp,
                    rows,
                    cursor: Some(ReadCursor { stamp, position }),
                    status: PAGING,
                    work: meter.work().since(before),
                };
            }
        }
        ReadPage {
            stamp,
            rows,
            cursor: None,
            status: ReadStatus::Ready,
            work: meter.work().since(before),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map::{WaterEdit, WaterStroke};
    use crate::map_dynamic::{electricity_flow_system, utility_flow_update, SiteUtilityReader};
    use crate::tests::TestCtx;
    use geom::{vec2, vec3, OBB};
    use prototypes::{GameTime, TICKS_PER_MINUTE};
    use slotmapd::KeyData;
    use std::task::Poll;

    /// A coverage sample can predate the start of observation.
    #[test]
    fn s0_address_seq_advances_with_observation_off() {
        crate::tests::init_test_simulation();
        let mut sim = Simulation::new_authored_flat(1, 41).unwrap();
        assert!(
            !sim.info_observation_enabled(),
            "the fixture keeps observation off"
        );
        let site = BuildingID::from(KeyData::from_ffi(999));
        let before = regional_address_seq(&sim);
        regional_site_removed(&mut sim, site, vec2(0.0, 0.0));
        assert_eq!(
            regional_address_seq(&sim), before + 1,
            "an address change must advance the stamp with observation off"
        );
    }

    #[test]
    fn s0_removed_sites_leave_only_their_cell_stamp() {
        crate::tests::init_test_simulation();
        let mut sim = Simulation::new_authored_flat(1, 41).unwrap();
        let position = vec2(50., 50.);
        for generation in 1..=3_u64 {
            let site = BuildingID::from(KeyData::from_ffi((generation << 32) | 1));
            record_address_change(&sim.resources, site, Some(position));
            let before = regional_address_seq(&sim);
            regional_site_removed(&mut sim, site, position);
            regional_address_changed(&sim.resources, site);
            assert!(regional_address_edit_near(&sim, before, position, 1.));
            assert!(!regional_address_edit_near(
                &sim,
                before,
                vec2(400., 400.),
                1.
            ));
            assert!(sim.read::<RegionalState>().site_cells.is_empty());
        }
    }

    #[test]
    fn p12_e1_pollution_pages_clear_removed_cells() {
        crate::tests::init_test_simulation();
        let mut sim = Simulation::new_authored_flat(1, 41).unwrap();
        sim.set_regional_modes(&[RegionalMode::Environment]);
        sim.set_info_observation(true);
        assert!(sim.fire_history().is_none());
        sim.write::<EnvGrid>()
            .cells
            .insert((0, 0), crate::map_dynamic::EnvCell { pollution: 1.0 });
        let cell = ChunkID_256::new_i16(0, 0);
        let mut cursor = None;
        let mut rows = Vec::new();
        let mut frames = 0;
        loop {
            let page = sim.field_chunk(
                FieldLayer::Pollution,
                cell,
                0,
                &mut cursor,
                &mut WorkMeter::new(super::super::Work::uniform(1)),
            );
            assert_eq!(page.work.count(WorkKind::RawCell), 1);
            rows.extend(page.rows);
            frames += 1;
            if page.status == ReadStatus::Ready {
                break;
            }
            assert!(frames < 64);
        }
        assert_eq!(frames, 64);
        assert_eq!(rows[0].value, 1.0);
        assert_eq!(rows[0].position, vec2(16.0, 16.0));

        // A consumer is part-way through the chunk when the field changes under it.
        let partial = sim.field_chunk(
            FieldLayer::Pollution,
            cell,
            0,
            &mut cursor,
            &mut WorkMeter::new(super::super::Work::uniform(1)),
        );
        assert_eq!(partial.status, PAGING);
        assert!(cursor.is_some());
        let key = sim.regional_field_revision(FieldLayer::Pollution);

        let next = 30 * TICKS_PER_MINUTE + 2;
        sim.write::<GameTime>().tick = Tick(next);
        crate::map_dynamic::env_update(&mut sim);
        assert!(sim.read::<EnvGrid>().cells.is_empty());
        assert_ne!(
            sim.regional_field_revision(FieldLayer::Pollution),
            key,
            "the removed cell moves the display key"
        );
        let after = sim.field_chunk(
            FieldLayer::Pollution,
            cell,
            0,
            &mut cursor,
            &mut WorkMeter::new(super::super::Work::uniform(64)),
        );
        assert_eq!(after.status, ReadStatus::Ready);
        // The stale cursor was dropped: the page starts again from the first cell.
        assert_eq!(after.rows.len(), 64);
        assert_eq!(after.rows[0].position, vec2(16.0, 16.0));
        assert!(after.rows.iter().all(|row| row.value == 0.0));
    }

    #[test]
    fn p12_e1_utility_publication_rebuilds_after_direct_residence_replace() {
        let (mut test, home, _) = crate::map_dynamic::accounting_site(true);
        let road = test.g.map().get(home).unwrap().connected_road.unwrap();
        test.g.write::<GameTime>().tick = Tick(3001);
        let (world, resources) = test.g.world_res();
        electricity_flow_system(world, resources);
        utility_flow_update(&mut test.g);
        let read_legacy = || {
            let map = test.g.map();
            SiteUtilityReader::new(&test.g).network_readout(map.electricity.net_id(road))
        };
        let expected = read_legacy();
        test.g.set_regional_modes(&[RegionalMode::Utilities]);
        test.g.set_info_observation(true);
        let read = || {
            test.g
                .utility_display_at(UtilityTarget::Road(road))
                .unwrap()
        };
        assert_eq!(read().water, UtilityNetworkState::Updating);
        assert!(test.g.utility_alert_summary().unwrap().water.pending);
        for _ in 0..64 {
            let mut work = WorkMeter::new(super::super::Work::uniform(1));
            test.g
                .maintain_regional_views(test.g.info_view_stamp(), &mut work);
            assert!(work.work().count(WorkKind::Membership) <= 1);
            if read().water != UtilityNetworkState::Updating {
                break;
            }
        }
        assert_eq!(read(), expected);

        let home_before = test.g.read::<Residences>().by_building[&home];
        test.g.write::<Residences>().insert(
            home,
            crate::souls::residence::Residence {
                capacity: home_before.capacity + 1,
                ..home_before
            },
        );
        assert_eq!(read().water, UtilityNetworkState::Updating);
        let expected = read_legacy();
        test.g.maintain_regional_views(
            test.g.info_view_stamp(),
            &mut WorkMeter::new(super::super::Work::uniform(256)),
        );
        assert_eq!(read(), expected);
    }

    #[test]
    fn p12_e1_siting_shore_pages_match_the_physical_index() {
        let mut test = TestCtx::new_fast();
        test.build_roads(&[vec3(90.0, 80.0, 0.0), vec3(90.0, 450.0, 0.0)]);
        let road = test.g.map().roads().keys().next().unwrap();
        test.g
            .edit_water(WaterEdit::CarveRiver {
                polyline: WaterStroke::new(&[vec2(260.0, 40.0), vec2(260.0, 475.0)]).unwrap(),
                width_m: 40.0,
                depth_m: 4.0,
                level_dm: Some(-10),
            })
            .unwrap();
        let request = WaterSiteRequest::for_placement(
            crate::map::BuildingKind::GoodsCompany(prototypes::GoodsCompanyID::new("water-pump")),
            OBB::new(vec2(196.0, 180.0), Vec2::X, 20.0, 20.0),
            Some(road),
        )
        .unwrap();
        let solve = || {
            let mut cursor = None;
            let mut raw = 0;
            for _ in 0..10_000 {
                let mut meter = WorkMeter::new(super::super::Work::uniform(1));
                let page =
                    crate::map::water_siting_page(&test.g.map(), request, &mut cursor, &mut meter);
                raw += meter.work().count(WorkKind::RawCell);
                if let Poll::Ready(proof) = page {
                    return (proof.result(), raw);
                }
            }
            panic!("siting did not finish under the single-cell grant");
        };
        let cold = solve();
        let map = test.g.map();
        let legacy =
            crate::map::water_service_site(&map, request, &crate::map::river_site_summary(&map));
        assert!(legacy.is_ok(), "{legacy:?}");
        assert_eq!(cold.0, legacy);
        assert_eq!(solve(), cold);
    }
}
