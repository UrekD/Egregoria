use std::collections::{btree_map::Entry, BTreeMap};

use geom::{Vec2, Vec3};
use prototypes::MAX_PROFILED_SLOTS;

use crate::economy::balance::RETAIL_ACCESS_RADIUS_M;
use crate::map::{river_site_summary, Building, BuildingID, ElectricityNetworkID, Map};
use crate::map_dynamic::{
    active_business, any_mode_reaches, effective_load, ActiveBusiness, BuildingInfos,
    BuildingUtilityStatus, BusinessRates, ElectricityFlow, SiteLoad, UtilityFlow, UtilityNetworkReadout,
    UtilityStatus, UtilityTotals,
};
use crate::souls::residence::{self, PowerStatus, Residence, ResidenceEntries, Residences};
use crate::utils::resources::Ref;
use crate::{Simulation, SoulID, World};

impl ActiveBusiness {
    /// Checked market-quantity change for a profiled firm upgrade. A firm that
    /// already reached its slot cap can advance with zero new openings.
    pub fn job_slot_increase(self, next_slots: u32) -> Option<i32> {
        if !(1..=MAX_PROFILED_SLOTS).contains(&next_slots) {
            return None;
        }
        i32::try_from(next_slots.checked_sub(self.slots)?).ok()
    }

    /// Preserve the legacy nominal-worker ratio for demand. Profiled premises
    /// derive staffing and cadence from the committed role.
    pub(crate) fn demand_rates(self, building: &Building) -> BusinessRates {
        let mut rates = self.rates();
        if building.development().is_none() {
            rates.staffed_fraction = if self.prototype.n_workers == 0 {
                1.0
            } else {
                f64::from(self.filled as f32 / self.prototype.n_workers as f32)
            };
        }
        rates
    }
}

/// A live frontage and graph node are both needed to connect a profiled site.
pub fn connected_site_network(map: &Map, building: &Building) -> Option<ElectricityNetworkID> {
    let road = building.connected_road?;
    map.get(road)?;
    let network = map.electricity.net_id(road)?;
    (map.electricity.net_id(building.id) == Some(network)).then_some(network)
}

/// Read connection state without treating an isolated profiled building node as served.
pub fn site_power_status(map: &Map, flow: &ElectricityFlow, building: &Building) -> PowerStatus {
    if building.development().is_some() && connected_site_network(map, building).is_none() {
        return PowerStatus::MissingNetwork;
    }
    residence::power_status(map, flow, building.id)
}

/// Forecast consumption with the proposed housing and all proposed jobs filled.
pub fn projected_site_load(
    building: &Building,
    home: Option<&Residence>,
    business: Option<ActiveBusiness>,
) -> SiteLoad {
    effective_load(
        building,
        home,
        business.map(|business| ActiveBusiness {
            filled: business.slots as usize,
            ..business
        }),
    )
}

impl SiteLoad {
    pub fn power_demand_watts(self) -> i128 {
        i128::from(self.residential_power.watts()) + i128::from(self.business_power.watts())
    }
}

/// Live network inputs for utility and staffing forecasts.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct NetworkLoad {
    pub power_supply_watts: i128,
    pub power_demand_watts: i128,
    pub pipes: UtilityTotals,
}

impl NetworkLoad {
    pub fn live(
        map: &Map,
        residences: &Residences,
        infos: &BuildingInfos,
        world: &World,
        network: ElectricityNetworkID,
    ) -> Option<Self> {
        let mut total = Self::rated(map, residences, infos, world, network)?;
        // Leave potential provider capacity available for forecasts that add power.
        total.update_sewage_demand();
        Some(total)
    }

    pub(crate) fn live_with_pipe_sample(
        map: &Map,
        residences: &ResidenceEntries,
        infos: &BuildingInfos,
        world: &World,
        flow: &UtilityFlow,
        network: ElectricityNetworkID,
    ) -> Option<(Self, bool)> {
        let mut total = Self::rated(map, residences, infos, world, network)?;
        let sampled = flow.sampled_pipes(map, network);
        total.cap_pipe_supply(sampled.unwrap_or_default());
        Some((total, sampled.is_some()))
    }

    fn rated(
        map: &Map,
        residences: &ResidenceEntries,
        infos: &BuildingInfos,
        world: &World,
        network: ElectricityNetworkID,
    ) -> Option<Self> {
        let network = map.electricity.networks.get(&network)?;
        let water_sites = map
            .environment()
            .strict_water_siting()
            .then(|| river_site_summary(map));
        let mut total = Self::default();

        for &id in &network.buildings {
            let Some(building) = map.get(id) else {
                continue;
            };
            let load = effective_load(
                building,
                residences.by_building.get(&id),
                active_business(building, infos, world),
            );
            total.add_rated_site(map, building, load, || {
                water_sites
                    .as_ref()
                    .is_none_or(|sites| sites.provider_site(id).is_some_and(|site| site.is_ok()))
            });
        }
        Some(total)
    }

    pub(crate) fn add_rated_site(
        &mut self,
        map: &Map,
        building: &Building,
        load: SiteLoad,
        valid_provider: impl FnOnce() -> bool,
    ) {
        let connected = connected_site_network(map, building).is_some();
        if connected || building.development().is_none() {
            self.power_demand_watts += load.power_demand_watts();
            self.power_supply_watts += i128::from(load.power_production.watts());
        }
        if connected {
            self.pipes.water_demand += load.water_demand();
            self.pipes.sewage_demand += load.sewage_demand();
            if (load.water_production > 0.0 || load.sewage_capacity > 0.0) && valid_provider() {
                self.pipes.water_production += load.water_production;
                self.pipes.sewage_capacity += load.sewage_capacity;
            }
        }
    }

    pub(crate) fn cap_pipe_supply(&mut self, sampled: UtilityTotals) {
        self.pipes.water_production = self.pipes.water_production.min(sampled.water_production);
        self.pipes.sewage_capacity = self.pipes.sewage_capacity.min(sampled.sewage_capacity);
        if self.blackout() {
            self.pipes.water_production = 0.0;
        }
        self.update_sewage_demand();
    }

    fn update_sewage_demand(&mut self) {
        if self.blackout() || !self.pipes.has_water() {
            self.pipes.sewage_demand = 0.0;
        }
    }

    fn blackout(self) -> bool {
        self.power_demand_watts > self.power_supply_watts
    }

    pub fn has_power(self) -> bool {
        self.power_supply_watts > 0 && !self.blackout()
    }

    pub(crate) fn reserve(
        &mut self,
        current: SiteLoad,
        projected: SiteLoad,
    ) -> Result<(), UtilityAdmission> {
        let mut next = *self;
        let power = projected.power_demand_watts();
        let water = projected.water_demand();
        let sewage = projected.sewage_demand();
        next.power_demand_watts += (power - current.power_demand_watts()).max(0);
        next.pipes.water_demand += (water - current.water_demand()).max(0.0);
        next.pipes.sewage_demand += (sewage - current.sewage_demand()).max(0.0);

        if power > 0 && !next.has_power() {
            return Err(UtilityAdmission::Power);
        }
        if water > 0.0 && (next.blackout() || !next.pipes.has_water()) {
            return Err(UtilityAdmission::Water);
        }
        if sewage > 0.0 && !next.pipes.has_sewage() {
            return Err(UtilityAdmission::Sewage);
        }
        *self = next;
        Ok(())
    }
}

type NetworkReadouts = BTreeMap<ElectricityNetworkID, Option<(NetworkLoad, bool)>>;

#[derive(Default)]
pub(in crate::map_dynamic) struct DisplayUtilityReadouts {
    revision: (u64, u64, u64, u64),
    networks: NetworkReadouts,
}

/// Reads current site loads and validates pipe supply against the last sample.
pub struct SiteUtilityReader<'a> {
    map: Ref<'a, Map>,
    residences: Ref<'a, Residences>,
    infos: Ref<'a, BuildingInfos>,
    power: Ref<'a, ElectricityFlow>,
    flow: Ref<'a, UtilityFlow>,
    world: &'a World,
    networks: NetworkReadouts,
    display_revision: Option<(u64, u64, u64, u64)>,
    regional_display: Option<&'a Simulation>,
}

impl<'a> SiteUtilityReader<'a> {
    pub fn new(sim: &'a Simulation) -> Self {
        Self {
            map: sim.map(),
            residences: sim.read(),
            infos: sim.read(),
            power: sim.read(),
            flow: sim.read(),
            world: sim.world(),
            networks: BTreeMap::new(),
            display_revision: None,
            regional_display: None,
        }
    }

    /// Reuse validated network results while rendering the same world state.
    pub fn for_display(sim: &'a Simulation) -> Self {
        let mut reader = Self::new(sim);
        if sim.regional_mode_enabled(crate::info_views::fields::RegionalMode::Utilities) {
            reader.regional_display = Some(sim);
            return reader;
        }
        reader.display_revision = Some((
            sim.get_tick(),
            sim.read::<crate::world_command::CommandOutcomes>().sequence,
            reader.map.electricity.generation(),
            reader.map.environment().water_revision(),
        ));
        reader
    }

    pub fn load(&self, building: &Building) -> SiteLoad {
        effective_load(
            building,
            self.residences.by_building.get(&building.id),
            active_business(building, &self.infos, self.world),
        )
    }

    pub(crate) fn network_load(
        &mut self,
        network: ElectricityNetworkID,
    ) -> Option<(NetworkLoad, bool)> {
        if let Some(sim) = self.regional_display {
            return sim.regional_network_load(&self.map, network);
        }
        if let Some(&result) = self.networks.get(&network) {
            return result;
        }
        let read = || {
            NetworkLoad::live_with_pipe_sample(
                &self.map,
                &self.residences,
                &self.infos,
                self.world,
                &self.flow,
                network,
            )
        };
        let result = match self.display_revision {
            Some(revision) => self.flow.display_readouts(revision, network, read),
            None => read(),
        };
        self.networks.insert(network, result);
        result
    }

    pub(crate) fn network_pipes(&mut self, network: ElectricityNetworkID) -> Option<UtilityTotals> {
        if let Some(sim) = self.regional_display {
            return sim.regional_pipes(&self.map, network);
        }
        self.network_load(network)
            .and_then(|(load, sampled)| sampled.then_some(load.pipes))
    }

    pub fn network_readout(
        &mut self,
        network: Option<ElectricityNetworkID>,
    ) -> UtilityNetworkReadout {
        if let Some(sim) = self.regional_display {
            return sim.regional_network_readout(network);
        }
        let pipes = network.and_then(|id| self.network_pipes(id));
        crate::map_dynamic::utilities::network_readout(
            &self.map,
            &self.power,
            &self.flow,
            network,
            |_| pipes,
            false,
        )
    }

    pub fn status(&mut self, id: BuildingID) -> Option<BuildingUtilityStatus> {
        let building = self.map.get(id)?;
        let load = self.load(building);
        if load.water_demand() == 0.0 && load.sewage_demand() == 0.0 {
            return None;
        }
        let network = connected_site_network(&self.map, building);
        Some(pipe_status(network, |network| self.network_pipes(network)))
    }
}

pub(crate) fn live_site_utility_status(
    map: &Map,
    residences: &Residences,
    infos: &BuildingInfos,
    world: &World,
    flow: &UtilityFlow,
    id: BuildingID,
) -> Option<BuildingUtilityStatus> {
    let building = map.get(id)?;
    let load = effective_load(
        building,
        residences.by_building.get(&id),
        active_business(building, infos, world),
    );
    if load.water_demand() == 0.0 && load.sewage_demand() == 0.0 {
        return None;
    }
    Some(pipe_status(
        connected_site_network(map, building),
        |network| {
            NetworkLoad::live_with_pipe_sample(map, residences, infos, world, flow, network)
                .and_then(|(load, sampled)| sampled.then_some(load.pipes))
        },
    ))
}

impl UtilityFlow {
    fn display_readouts(
        &self,
        revision: (u64, u64, u64, u64),
        network: ElectricityNetworkID,
        read: impl FnOnce() -> Option<(NetworkLoad, bool)>,
    ) -> Option<(NetworkLoad, bool)> {
        let mut display = self.display_readouts.lock().unwrap();
        if display.revision != revision {
            display.revision = revision;
            display.networks.clear();
        }
        *display.networks.entry(network).or_insert_with(read)
    }
}

pub(crate) fn pipe_status(
    network: Option<ElectricityNetworkID>,
    read: impl FnOnce(ElectricityNetworkID) -> Option<UtilityTotals>,
) -> BuildingUtilityStatus {
    use UtilityStatus::*;

    let unavailable = |status| BuildingUtilityStatus {
        water: status,
        sewage: status,
        totals: None,
    };
    let Some(network) = network else {
        return unavailable(Disconnected);
    };
    let Some(pipes) = read(network) else {
        return unavailable(Unknown);
    };
    BuildingUtilityStatus {
        water: if pipes.has_water() { Served } else { Shortage },
        sewage: if pipes.has_site_sewage() {
            Served
        } else {
            Shortage
        },
        totals: Some(pipes),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zones2_display_network_readouts_reuse_the_same_state_and_invalidate_edits() {
        let flow = UtilityFlow::default();
        let site = BuildingID::default();
        let mut graph = crate::map::ElectricityCache::default();
        graph.add_object(site);
        let id = graph.net_id(site).unwrap();
        let revision = (50, 7, 1, 0);
        let value = Some((NetworkLoad::default(), true));
        assert_eq!(flow.display_readouts(revision, id, || value), value);
        assert_eq!(
            flow.display_readouts(revision, id, || panic!(
                "same-state render rebuilt the network"
            )),
            value
        );
        assert_eq!(flow.display_readouts((50, 8, 1, 0), id, || None), None);
        assert_eq!(flow.display_readouts((51, 8, 1, 0), id, || value), value);
    }

    #[test]
    fn z3_fix_idle_network_delivers_water_from_a_zero_watt_pump() {
        let mut network = NetworkLoad {
            pipes: UtilityTotals {
                water_production: 10.0,
                water_demand: 4.0,
                sewage_capacity: 10.0,
                sewage_demand: 4.0,
            },
            ..Default::default()
        };
        assert!(!network.has_power());
        network.update_sewage_demand();
        assert_eq!(network.pipes.sewage_demand, 4.0);
        network.power_demand_watts = 1;
        network.update_sewage_demand();
        assert_eq!(network.pipes.sewage_demand, 0.0);
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum UtilityAdmission {
    Disconnected,
    StaleTopology,
    Power,
    Water,
    Sewage,
}

/// One ledger per upgrade pass. Callers admit candidates in BuildingID order
/// after closing unavailable sites, and record only upgrades that will commit.
pub struct NetworkReservations {
    topology: (u64, u64, u64),
    networks: BTreeMap<ElectricityNetworkID, NetworkLoad>,
}

impl NetworkReservations {
    pub fn new(map: &Map) -> Self {
        Self {
            topology: Self::topology(map),
            networks: BTreeMap::new(),
        }
    }

    fn topology(map: &Map) -> (u64, u64, u64) {
        (
            map.identity(),
            map.electricity.generation(),
            map.environment().water_revision(),
        )
    }

    pub fn try_reserve(
        &mut self,
        sim: &Simulation,
        id: BuildingID,
        projected: SiteLoad,
    ) -> Result<(), UtilityAdmission> {
        let map = sim.map();
        if Self::topology(&map) != self.topology {
            return Err(UtilityAdmission::StaleTopology);
        }
        let building = map.get(id).ok_or(UtilityAdmission::Disconnected)?;
        let network =
            connected_site_network(&map, building).ok_or(UtilityAdmission::Disconnected)?;
        let residences = sim.read::<Residences>();
        let infos = sim.read::<BuildingInfos>();
        let world = sim.world();
        let current = effective_load(
            building,
            residences.by_building.get(&id),
            active_business(building, &infos, world),
        );
        let load = match self.networks.entry(network) {
            Entry::Occupied(entry) => entry.into_mut(),
            Entry::Vacant(entry) => {
                let water = sim.read::<UtilityFlow>();
                let mut load = NetworkLoad::rated(&map, &residences, &infos, world, network)
                    .ok_or(UtilityAdmission::Disconnected)?;
                load.cap_pipe_supply(water.sampled_pipes(&map, network).unwrap_or_default());
                entry.insert(load)
            }
        };
        load.reserve(current, projected)
    }
}

/// Spatial lookup for staffed, open retail. Build once per read pass so a
/// fresh pass sees first hires and closures without waiting for a map edit.
#[derive(Default)]
pub struct ActiveRetailIndex {
    cells: BTreeMap<(i32, i32), Vec<(Vec2, BuildingID)>>,
}

impl ActiveRetailIndex {
    pub fn build(map: &Map, infos: &BuildingInfos, world: &World) -> Self {
        let mut index = Self::default();
        for (id, entity) in world.companies.iter() {
            if entity.workers.0.is_empty() {
                continue;
            }
            let Some(building) = map.get(entity.comp.building) else {
                continue;
            };
            if residence::is_retail_store(building.kind)
                && building
                    .connected_road
                    .is_some_and(|road| map.get(road).is_some())
                && active_business(building, infos, world)
                    .is_some_and(|business| business.company == id)
            {
                let door = building.door_pos.xy();
                index
                    .cells
                    .entry(Self::cell(door))
                    .or_default()
                    .push((door, building.id));
            }
        }
        index
    }

    fn cell(door: Vec2) -> (i32, i32) {
        let cell = door / RETAIL_ACCESS_RADIUS_M;
        (cell.x.floor() as i32, cell.y.floor() as i32)
    }

    pub fn has_access(&self, door: Vec2) -> bool {
        self.nearby(door).next().is_some()
    }

    /// PI-HOTFIX-0161-H: retail credit follows the shared reachability rule.
    /// A shop counts when a resident at `home`'s door reaches it on foot, by
    /// the household's car standing at `car_pos`, or on a transit line
    /// connecting the two sides. An unreachable shop earns no credit.
    pub(crate) fn reachable_shops(
        &self,
        map: &Map,
        walking: &mut crate::economy::WalkingComponents,
        home: &Building,
        car_pos: Option<Vec3>,
        transit: Option<&crate::map_dynamic::Transit>,
    ) -> Vec<(Vec2, BuildingID)> {
        self.nearby_shops(home.door_pos.xy())
            .copied()
            .filter(|(_, shop)| {
                map.get(*shop)
                    .is_some_and(|shop| any_mode_reaches(map, walking, home.door_pos, shop, car_pos, transit))
            })
            .collect()
    }

    pub(crate) fn has_reachable_access(
        &self,
        map: &Map,
        walking: &mut crate::economy::WalkingComponents,
        home: &Building,
        car_pos: Option<Vec3>,
        transit: Option<&crate::map_dynamic::Transit>,
    ) -> bool {
        // Short-circuit on the first reachable shop: the callers only ask
        // whether any shop is reachable (PI-HOTFIX-0161-H review).
        self.nearby_shops(home.door_pos.xy())
            .copied()
            .any(|(_, shop)| {
                map.get(shop)
                    .is_some_and(|shop| any_mode_reaches(map, walking, home.door_pos, shop, car_pos, transit))
            })
    }

    pub(crate) fn nearby(&self, door: Vec2) -> impl Iterator<Item = Vec2> + '_ {
        self.nearby_shops(door).map(|(store, _)| *store)
    }

    pub(crate) fn nearby_shops(&self, door: Vec2) -> impl Iterator<Item = &(Vec2, BuildingID)> + '_ {
        let (x, y) = Self::cell(door);
        (x.saturating_sub(1)..=x.saturating_add(1))
            .flat_map(move |x| (y.saturating_sub(1)..=y.saturating_add(1)).map(move |y| (x, y)))
            .filter_map(|cell| self.cells.get(&cell))
            .flatten()
            .filter(move |(store, _)| store.distance2(door) <= RETAIL_ACCESS_RADIUS_M.powi(2))
    }
}

/// The household's car for a residence: the standing position of the first
/// resident's personal car, when the household owns one. Deterministic: the
/// resident order is the stable storage order. Reuses the residence's
/// resident list instead of scanning every human (PI-HOTFIX-0161-H review).
pub fn household_car_pos(world: &World, infos: &BuildingInfos, home: BuildingID) -> Option<Vec3> {
    infos
        .get(home)?
        .residents
        .iter()
        .filter_map(|resident| match resident {
            SoulID::Human(human) => world.humans.get(*human),
            _ => None,
        })
        .filter_map(|human| human.router.personal_car)
        .filter_map(|car| world.vehicles.get(car))
        .map(|car| car.trans.pos)
        .next()
}
