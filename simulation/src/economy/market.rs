use std::cell::OnceCell;
use std::cmp::Reverse;
use std::collections::btree_map::Entry;
use std::collections::{BTreeMap, BTreeSet};
use std::ops::Bound::{Excluded, Unbounded};

use ordered_float::OrderedFloat;
use serde::{Deserialize, Serialize};

use geom::{Circle, Intersect, Vec2, Vec3, AABB};
use itertools::Itertools;
use prototypes::{
    prototypes_iter, try_prototype, GoodsCompanyID, GoodsCompanyPrototype, ItemPrototype, Money,
    Power, ResidencePrototype, ServiceID, ServiceKind, Tick, TICKS_PER_HOUR,
};

use crate::economy::balance::{periodic_tick, shelf_delivery_item, shelf_delivery_units};
use crate::economy::jobtiers::{
    self, natural_tier, ApplicantSearch, DonorCursor, JobMatchWork, JobTier, JobTiers,
};
use crate::economy::{labor, walking_component, DoorComponent, JobRosters, Stamped, WalkingComponents};
use crate::economy::{
    Budget, ItemID, TripPurpose, TICKS_PER_BUDGET_DAY, WORKER_CONSUMPTION_PER_MINUTE,
};
use crate::map::{
    Building, BuildingID, BuildingKind, ElectricityNetworkID, LaneID, LaneKind, Map, Road,
    MAX_ZONE_AREA,
};
use crate::map_dynamic::{
    active_business, BuildingInfos, Destination, ElectricityFlow, HiringAccess, UtilityTotals,
};
use crate::souls::demography::{Demography, EduLevel};
use crate::souls::desire::WorkKind;
use crate::souls::household::{household_items, BasketId, BASKET_TRAVEL_LIMIT};
use crate::souls::human::HumanDecisionKind;
use crate::souls::residence::Residences;
use crate::utils::resources::Resources;
use crate::world::{CompanyEnt, CompanyID};
use crate::{HumanID, SoulID, World};

/// Freight by rail and station truck on an import, in percent of the item's value.
pub const IMPORT_FREIGHT_PERCENT: i64 = 25;

#[derive(Debug, Serialize, Deserialize)]
pub struct SellOrder {
    pub pos: Vec2,
    pub qty: u32,
    /// When selling less than stock, should not enable external trading
    pub stock: u32,
}

#[derive(Debug, Copy, Clone, Serialize, Deserialize)]
pub struct BuyOrder {
    pub pos: Vec2,
    pub qty: u32,
}

#[derive(Default)]
struct ShelfIndex {
    // Keep premises indexed even when their shelves sell out.
    cells: BTreeMap<(i32, i32), BTreeSet<(SoulID, ItemID)>>,
    positions: BTreeMap<(SoulID, ItemID), (i32, i32)>,
}

impl ShelfIndex {
    fn cell(pos: Vec2) -> (i32, i32) {
        const CELL_SIZE: f32 = 256.0;
        (
            (pos.x / CELL_SIZE).floor() as i32,
            (pos.y / CELL_SIZE).floor() as i32,
        )
    }

    fn insert(&mut self, seller: SoulID, item: ItemID, pos: Vec2) {
        let cell = Self::cell(pos);
        if self.positions.get(&(seller, item)) != Some(&cell) {
            self.remove(seller, item);
            self.cells.entry(cell).or_default().insert((seller, item));
            self.positions.insert((seller, item), cell);
        }
    }

    fn remove(&mut self, seller: SoulID, item: ItemID) {
        if let Some(cell) = self.positions.remove(&(seller, item)) {
            if let Entry::Occupied(mut entries) = self.cells.entry(cell) {
                entries.get_mut().remove(&(seller, item));
                if entries.get().is_empty() {
                    entries.remove();
                }
            }
        }
    }

    fn nearby(&self, origin: Vec2, radius: f32) -> BTreeSet<SoulID> {
        let extent = Vec2::splat(radius);
        let (min_x, min_y) = Self::cell(origin - extent);
        let (max_x, max_y) = Self::cell(origin + extent);
        let mut sellers = BTreeSet::new();
        for x in min_x..=max_x {
            for (_, entries) in self.cells.range((x, min_y)..=(x, max_y)) {
                sellers.extend(entries.iter().map(|&(seller, _)| seller));
            }
        }
        sellers
    }
}

type DoorCells = BTreeMap<(i32, i32), BTreeSet<BuildingID>>;

/// Cached doors grouped by the reach of their nearest-lane search. Normal doors
/// use the small rings. A door that fell back to the whole map can have a much
/// greater reach, so put it in a coarser grid rather than growing all queries.
#[derive(Default)]
pub(super) struct DoorIndex {
    cells: BTreeMap<u32, DoorCells>,
    by_lane: BTreeMap<LaneID, BTreeSet<BuildingID>>,
    unbounded: BTreeSet<BuildingID>,
}

impl DoorIndex {
    fn cell(pos: Vec2, width: f32) -> (i32, i32) {
        ((pos.x / width).floor() as i32, (pos.y / width).floor() as i32)
    }

    fn reach(door: DoorComponent) -> Option<u32> {
        door.lane?;
        let rings = Map::NEAREST_LANE_RINGS;
        let radius = rings
            .get(door.ring)
            .copied()
            .unwrap_or_else(|| rings[1].max(door.distance2.sqrt()));
        (radius.ceil() as u32).checked_next_power_of_two()
    }

    fn insert(&mut self, id: BuildingID, door: DoorComponent) {
        if let Some(lane) = door.lane {
            self.by_lane.entry(lane).or_default().insert(id);
        }
        if let Some(reach) = Self::reach(door) {
            let cell = Self::cell(door.pos.xy(), reach as f32);
            self.cells
                .entry(reach)
                .or_default()
                .entry(cell)
                .or_default()
                .insert(id);
        } else {
            self.unbounded.insert(id);
        }
    }

    fn remove(&mut self, id: BuildingID, door: DoorComponent) {
        if let Some(lane) = door.lane {
            if let Entry::Occupied(mut entry) = self.by_lane.entry(lane) {
                entry.get_mut().remove(&id);
                if entry.get().is_empty() {
                    entry.remove();
                }
            }
        }
        if let Some(reach) = Self::reach(door) {
            let cell = Self::cell(door.pos.xy(), reach as f32);
            let Entry::Occupied(mut grid) = self.cells.entry(reach) else {
                return;
            };
            if let Entry::Occupied(mut entry) = grid.get_mut().entry(cell) {
                entry.get_mut().remove(&id);
                if entry.get().is_empty() {
                    entry.remove();
                }
            }
            if grid.get().is_empty() {
                grid.remove();
            }
        } else {
            self.unbounded.remove(&id);
        }
    }

    fn nearby(&self, bounds: AABB, doors: &mut BTreeSet<BuildingID>) {
        for (&reach, grid) in &self.cells {
            let width = reach as f32;
            let bounds = bounds.expand(width);
            let (min_x, min_y) = Self::cell(bounds.ll, width);
            let (max_x, max_y) = Self::cell(bounds.ur, width);
            for x in min_x..=max_x {
                for (_, ids) in grid.range((x, min_y)..=(x, max_y)) {
                    doors.extend(ids);
                }
            }
        }
    }
}

impl WalkingComponents {
    /// Apply only the road geometry and walking-edge edits observed on this map.
    /// Each changed edge invalidates the old components of its endpoints.
    pub(crate) fn sync(&mut self, map: &Map) {
        let key = (map.identity(), map.walking_edit_revision());
        if self.key == Some(key) {
            return;
        }
        let same_map = self.key.is_some_and(|(identity, _)| identity == key.0);
        self.key = Some(key);
        if !same_map {
            self.edits = Some(map.watch_walking_edits());
            self.clear_cached();
            return;
        }
        let edits = std::mem::take(&mut *self.edits.as_ref().unwrap().lock().unwrap());
        if edits.reset {
            self.clear_cached();
            return;
        }

        let mut affected = BTreeSet::new();
        for lane in edits.lanes {
            if let Some(&label) = self.labels.get(&lane) {
                for member in self.members.remove(&label).unwrap() {
                    self.labels.remove(&member);
                }
            }
            if map.get(lane).is_none() {
                if let Some(doors) = self.door_index.by_lane.get(&lane) {
                    affected.extend(doors);
                }
            }
        }
        for road in edits.roads.into_iter().filter_map(|road| map.get(road)) {
            self.affected_by_road(map, road, &mut affected);
        }
        for id in affected {
            self.remove_door(id);
            self.pending_doors.insert(id);
        }
    }

    fn clear_cached(&mut self) {
        self.labels.clear();
        self.members.clear();
        self.doors.clear();
        self.door_index = DoorIndex::default();
        self.pending_doors.clear();
        self.warm_cursor = None;
        self.warm_pass = None;
        self.warm_done = None;
    }

    fn remove_door(&mut self, id: BuildingID) {
        if let Some(door) = self.doors.remove(&id) {
            self.door_index.remove(id, door);
        }
    }

    fn affected_by_road(&mut self, map: &Map, road: &Road, affected: &mut BTreeSet<BuildingID>) {
        let lanes: Vec<_> = road
            .lanes_iter()
            .filter(|&(_, kind)| kind == LaneKind::Walking)
            .map(|(lane, _)| &map.lanes()[lane])
            .collect();
        if lanes.is_empty() {
            return;
        }
        // Ring searches use the road's boldline. The global search uses the
        // actual lane points, which can extend beyond that shape.
        let mut candidates = self.door_index.unbounded.clone();
        let bounds = |segment: geom::Segment3| {
            let (a, b) = (segment.src.xy(), segment.dst.xy());
            AABB::new_ll_ur(a.min(b), a.max(b))
        };
        for segment in road.points().segments() {
            self.door_index
                .nearby(bounds(segment).expand(road.width * 0.5), &mut candidates);
        }
        for lane in &lanes {
            if let Some(doors) = self.door_index.by_lane.get(&lane.id) {
                candidates.extend(doors);
            }
            let points = &lane.points;
            self.door_index
                .nearby(AABB::centered(points.first().xy(), Vec2::ZERO), &mut candidates);
            for segment in points.segments() {
                self.door_index.nearby(bounds(segment), &mut candidates);
            }
        }

        #[cfg(test)]
        {
            self.door_candidates += candidates.len() as u64;
        }
        let shape = road.boldline();
        for id in candidates {
            let door = self.doors[&id];
            let ring = Map::NEAREST_LANE_RINGS
                .iter()
                .position(|&radius| shape.intersects(&Circle::new(door.pos.xy(), radius)))
                .unwrap_or(Map::NEAREST_LANE_RINGS.len());
            let on_road = door
                .lane
                .and_then(|lane| map.get(lane))
                .is_some_and(|lane| lane.parent == road.id);
            if ring > door.ring && !on_road {
                continue;
            }
            let best = lanes
                .iter()
                .map(|lane| (ring, OrderedFloat(lane.points.project_dist2(door.pos)), lane.id))
                .min();
            let old = door
                .lane
                .map(|lane| (door.ring, OrderedFloat(door.distance2), lane));
            // A changed winner can lose to an untouched road. A changed
            // challenger matters only when it can outrank the cached winner.
            if old.is_none() || best < old || (on_road && best != old) {
                affected.insert(id);
            }
        }
    }

    /// Residences whose doors are resolved per tick when none is cached, for a
    /// small city; a larger one resolves a 512th of its residences per tick, so
    /// a pass always ends well within one demand interval.
    pub(crate) const WARM_HOMES_PER_TICK: usize = 64;
    const WARM_PASS_TICKS: usize = 512;
    /// Residences looked at per tick, cached or not.
    const WARM_VISITS_PER_TICK: usize = 4096;

    /// Resolves edited doors first, then visits residences in building order
    /// until a pass covers an unchanged residence set.
    /// Lookups only fill the caches; components are compared for equality, so
    /// the order they are first resolved in is not observable.
    pub(crate) fn warm_homes(&mut self, map: &Map, residences: &Residences) {
        use std::ops::Bound::{Excluded, Unbounded};
        self.sync(map);
        // Doors of removed buildings are never asked for again.
        if self.doors.len() > map.buildings().len() {
            let removed: Vec<_> = self
                .doors
                .keys()
                .copied()
                .filter(|&id| !map.buildings().contains_key(id))
                .collect();
            for id in removed {
                self.remove_door(id);
            }
        }
        let budget = Self::WARM_HOMES_PER_TICK
            .max(residences.by_building.len().div_ceil(Self::WARM_PASS_TICKS));
        let (mut resolved, mut visited) = (0, 0);
        while resolved < budget && visited < Self::WARM_VISITS_PER_TICK {
            let Some(id) = self.pending_doors.pop_first() else {
                break;
            };
            visited += 1;
            if residences.by_building.contains_key(&id) {
                if let Some(home) = map.get(id) {
                    self.door_component(map, home);
                    resolved += 1;
                }
            }
        }
        let generation = residences.generation();
        if self.warm_done == Some(generation) {
            return;
        }
        let pass = *self.warm_pass.get_or_insert(generation);
        let start = self.warm_cursor.map_or(Unbounded, Excluded);
        let mut homes = residences.by_building.range((start, Unbounded));
        let mut last = self.warm_cursor;
        let exhausted = loop {
            if resolved >= budget || visited >= Self::WARM_VISITS_PER_TICK {
                break false;
            }
            let Some((&id, _)) = homes.next() else {
                break true;
            };
            last = Some(id);
            visited += 1;
            if let Some(home) = map.get(id) {
                resolved += usize::from(!self.has_door(home));
                self.door_component(map, home);
            }
        };
        if exhausted {
            // The pass reached the last residence. Residences added or removed
            // meanwhile may have been skipped, so only an unchanged set counts.
            self.warm_cursor = None;
            self.warm_pass = None;
            self.warm_done = (pass == generation).then_some(generation);
        } else {
            self.warm_cursor = last;
        }
    }

    /// Resolves every door the demand sample asks for and the components they
    /// are in. A loaded game starts with nothing cached, and a load is already
    /// the one place a pause is expected.
    pub(crate) fn warm_all(&mut self, world: &World, map: &Map, residences: &Residences) {
        self.sync(map);
        for &id in residences.by_building.keys() {
            if let Some(home) = map.get(id) {
                self.door_component(map, home);
            }
        }
        for company in world.companies.values() {
            let Some(building) = map.get(company.comp.building) else {
                continue;
            };
            self.door_component(map, building);
            if let Some(road) = building.connected_road.and_then(|road| map.get(road)) {
                for (lane, kind) in road.lanes_iter() {
                    if kind == LaneKind::Walking {
                        self.lane_component(map, lane);
                    }
                }
            }
        }
        self.warm_cursor = None;
        self.warm_pass = None;
        self.warm_done = Some(residences.generation());
    }

    fn has_door(&self, building: &Building) -> bool {
        self.doors
            .get(&building.id)
            .is_some_and(|door| door.pos == building.door_pos)
    }

    pub(super) fn lane_component(&mut self, map: &Map, lane: LaneID) -> LaneID {
        self.sync(map);
        #[cfg(test)]
        let before = self.labels.len();
        let component = walking_component(map, &mut self.labels, &mut self.members, lane);
        #[cfg(test)]
        {
            self.flooded_lanes += (self.labels.len() - before) as u64;
        }
        component
    }

    pub(crate) fn component_at(&mut self, map: &Map, pos: Vec3) -> Option<LaneID> {
        let lane = map.nearest_lane(pos, LaneKind::Walking, None)?;
        Some(self.lane_component(map, lane))
    }

    /// The component at a building's door. The nearest walking lane of a door
    /// only changes with the walking lanes near it, so it is looked up once and
    /// again only after an edit near the door.
    pub(crate) fn door_component(&mut self, map: &Map, building: &Building) -> Option<LaneID> {
        self.sync(map);
        let pos = building.door_pos;
        if let Some(door) = self.doors.get(&building.id).filter(|door| door.pos == pos) {
            let lane = door.lane;
            debug_assert_eq!(
                lane,
                map.nearest_lane(pos, LaneKind::Walking, None),
                "stale door lane for {:?}",
                building.id
            );
            return lane.map(|lane| self.lane_component(map, lane));
        }
        #[cfg(test)]
        {
            self.door_scans += 1;
        }
        self.pending_doors.remove(&building.id);
        self.remove_door(building.id);
        let (lane, ring) = map.nearest_lane_with_ring(pos, LaneKind::Walking, None);
        let distance2 = lane.map_or(f32::INFINITY, |lane| map.lanes()[lane].points.project_dist2(pos));
        let door = DoorComponent {
            pos,
            lane,
            distance2,
            ring,
        };
        self.door_index.insert(building.id, door);
        self.doors.insert(building.id, door);
        lane.map(|lane| self.lane_component(map, lane))
    }

    pub(crate) fn reaches_building(
        &mut self,
        map: &Map,
        origin: LaneID,
        target: &Building,
    ) -> bool {
        let Some(road) = target.connected_road.and_then(|road| map.get(road)) else {
            return false;
        };
        road.lanes_iter().any(|(lane, kind)| {
            kind == LaneKind::Walking && self.lane_component(map, lane) == origin
        }) && self.door_component(map, target) == Some(origin)
    }
}

#[derive(Debug, Default, PartialEq, Eq)]
pub(crate) struct PipeMatching {
    context: Option<(u64, usize)>,
    next_sample: u64,
    networks: BTreeMap<BuildingID, PipeSample>,
    pub(super) queue: PipeScanQueue,
    providers: BTreeMap<CompanyID, PipeProvider>,
    prune_generation: u64,
    prune_after: Option<BuildingID>,
}

#[derive(Debug, Default, PartialEq, Eq)]
struct PipeSample {
    revision: u64,
    id: u64,
    visited: usize,
    totals: PipeNetwork,
    production: [PipeProduction; 2],
}

#[derive(Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub(super) struct PipeScanQueue {
    pub pending: BTreeSet<BuildingID>,
    pub after: Option<BuildingID>,
}

#[derive(Debug, Default, PartialEq, Eq)]
struct PipeProduction(BTreeMap<u16, u128>);

impl PipeProduction {
    fn adjust(&mut self, amount: f64, add: bool) {
        if amount == 0.0 {
            return;
        }
        // Sum significands exactly within each exponent. Removing or changing
        // a roster then gives the same totals as inserting the current rosters.
        debug_assert!(amount.is_finite() && amount > 0.0);
        const IMPLICIT_BIT: u64 = 1 << 52;
        let bits = amount.to_bits();
        let exponent = (bits >> 52) as u16;
        let fraction = bits & (IMPLICIT_BIT - 1);
        let significand = if exponent == 0 {
            fraction
        } else {
            fraction | IMPLICIT_BIT
        };
        let significand = u128::from(significand);
        if add {
            *self.0.entry(exponent).or_default() += significand;
        } else if let Entry::Occupied(mut bin) = self.0.entry(exponent) {
            *bin.get_mut() -= significand;
            if *bin.get() == 0 {
                bin.remove();
            }
        } else {
            unreachable!("sampled production must have a bin");
        }
    }

    fn total(&self) -> f64 {
        self.0
            .iter()
            .map(|(&exponent, &significand)| {
                let scale = f64::from_bits(u64::from(exponent.max(1)) << 52);
                (significand as f64 / (1_u64 << 52) as f64) * scale
            })
            .fold(0.0, |total, amount| total + amount)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub(super) struct PipeNetwork {
    pub last: Option<BuildingID>,
    pub demand: u64,
    pub supply: [u64; 2],
    pub producing: [u32; 2],
}

impl PipeNetwork {
    fn utilities(self) -> UtilityTotals {
        UtilityTotals {
            water_demand: f64::from_bits(self.demand),
            water_production: f64::from_bits(self.supply[0]),
            sewage_capacity: f64::from_bits(self.supply[1]),
            ..UtilityTotals::default()
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct PipeProvider {
    network: BuildingID,
    sample: u64,
    kind: usize,
    rate: u64,
    workers: usize,
}

impl PipeProvider {
    fn new(
        network: BuildingID,
        sample: u64,
        building: &Building,
        entity: &CompanyEnt,
    ) -> Option<Self> {
        let priority = HiringPriority::for_company(entity.comp.proto);
        let kind = match priority {
            HiringPriority::Water => 0,
            HiringPriority::Sewage => 1,
            _ => return None,
        };
        Some(Self {
            network,
            sample,
            kind,
            rate: Market::utility_rate(entity, building, priority)
                .max(0.0)
                .to_bits(),
            workers: entity.workers.0.len(),
        })
    }
}

impl PipeMatching {
    #[cfg(test)]
    pub(super) fn clear_test_demand(&mut self) {
        let sample = &mut self.networks.last_entry().unwrap().into_mut().totals;
        assert!(f64::from_bits(sample.demand) > 0.0);
        sample.demand = 0;
    }

    #[cfg(test)]
    pub(super) fn lower_test_water_supply(&mut self) {
        let sample = &mut self.networks.last_entry().unwrap().into_mut().totals;
        assert_eq!(f64::from_bits(sample.demand), 400.0);
        assert_eq!(f64::from_bits(sample.supply[0]), 1000.0);
        sample.supply[0] -= 1;
    }

    fn context(map: &Map) -> (u64, usize) {
        (
            map.identity(),
            std::ptr::from_ref(prototypes::prototypes()).addr(),
        )
    }

    pub(super) fn network_first(map: &Map, building: BuildingID) -> Option<BuildingID> {
        let network = map.electricity.net_id(building)?;
        map.electricity.networks[&network]
            .buildings
            .first()
            .copied()
    }

    fn current(map: &Map, first: BuildingID, sample: &PipeSample) -> bool {
        map.electricity.net_id(first).is_some_and(|network| {
            sample.revision == map.electricity.pipe_revision(network)
                && map.electricity.networks[&network].buildings.first() == Some(&first)
        })
    }

    fn sample(&self, map: &Map, first: BuildingID) -> Option<&PipeSample> {
        self.networks
            .get(&first)
            .filter(|sample| Self::current(map, first, sample))
    }

    fn completed(&self, map: &Map, network: ElectricityNetworkID) -> Option<UtilityTotals> {
        let buildings = &map.electricity.networks[&network].buildings;
        let sample = self.sample(map, *buildings.first()?)?;
        (sample.totals.last.as_ref() == buildings.last()).then(|| sample.totals.utilities())
    }

    fn begin(&mut self, map: &Map, residences: &mut Residences, work: &mut JobMatchWork) {
        let context = Self::context(map);
        let changes = residences.take_pipe_changes();
        if self.context != Some(context) {
            *self = Self {
                context: Some(context),
                ..Self::default()
            };
        } else if changes.is_none() {
            self.networks.clear();
            self.providers.clear();
        }
        for building in changes.into_iter().flatten() {
            if let Some(first) = Self::network_first(map, building) {
                self.networks.remove(&first);
            }
            work.inspections += 1;
        }

        // Retire samples from deleted or merged networks under the same allowance
        // as preparation. A topology edit never invalidates another network.
        if self.prune_after.is_none() {
            let generation = map.electricity.generation();
            if self.prune_generation == generation {
                return;
            }
            self.prune_generation = generation;
        }
        for _ in 0..work.network_budget {
            let next = self
                .networks
                .range((self.prune_after.map_or(Unbounded, Excluded), Unbounded))
                .next();
            let Some((&first, sample)) = next else {
                self.prune_after = None;
                break;
            };
            if !Self::current(map, first, sample) {
                self.networks.remove(&first);
            }
            self.prune_after = Some(first);
            work.inspections += 1;
        }
    }

    fn start_sample(&mut self, first: BuildingID, revision: u64) {
        self.next_sample += 1;
        self.networks.insert(
            first,
            PipeSample {
                revision,
                id: self.next_sample,
                ..PipeSample::default()
            },
        );
    }

    fn prepare(
        &mut self,
        network: ElectricityNetworkID,
        map: &Map,
        world: &World,
        infos: &BuildingInfos,
        residences: &Residences,
        work: &mut JobMatchWork,
        allowance: usize,
    ) -> Result<UtilityTotals, ()> {
        let limit = work.network_buildings + allowance;
        let buildings = &map.electricity.networks[&network].buildings;
        let first = *buildings.first().expect("utility belongs to its network");
        let revision = map.electricity.pipe_revision(network);
        let last = match self.networks.get(&first) {
            Some(sample) if sample.revision == revision => sample.totals.last,
            _ if work.network_buildings == limit => return Err(()),
            _ => {
                self.start_sample(first, revision);
                None
            }
        };
        for &id in buildings.range((last.map_or(Unbounded, Excluded), Unbounded)) {
            if work.network_buildings == limit {
                return Err(());
            }
            work.network_buildings += 1;
            work.inspections += 1;
            self.sample_building(first, &map.buildings()[id], world, infos, residences);
        }
        Ok(self.networks[&first].totals.utilities())
    }

    fn sample_building(
        &mut self,
        first: BuildingID,
        building: &Building,
        world: &World,
        infos: &BuildingInfos,
        residences: &Residences,
    ) {
        let sample = self.networks.get_mut(&first).unwrap();
        sample.visited += 1;
        sample.totals.last = Some(building.id);
        if building.is_orphaned() {
            return;
        }
        sample.totals.demand = (f64::from_bits(sample.totals.demand)
            + Market::pipe_demand(building, residences))
        .to_bits();
        if let Some(SoulID::GoodsCompany(company)) = infos.owner(building.id) {
            if let Some(entity) = world.companies.get(company).filter(|entity| {
                entity.comp.building == building.id
                    && building.kind.as_goods_company() == Some(entity.comp.proto)
            }) {
                if let Some(provider) = PipeProvider::new(first, sample.id, building, entity) {
                    self.set_provider(company, Some(provider));
                }
            }
        }
    }

    pub(super) fn saved(&self, sim: &crate::Simulation) -> BTreeMap<BuildingID, PipeNetwork> {
        if self.networks.is_empty() {
            return BTreeMap::new();
        }
        let map = sim.map();
        let residences = sim.read::<Residences>();
        let Some(changes) = residences
            .pipe_changes()
            .filter(|_| self.context == Some(Self::context(&map)))
        else {
            return BTreeMap::new();
        };
        let changed_networks: BTreeSet<_> = changes
            .iter()
            .filter_map(|&id| Self::network_first(&map, id))
            .collect();
        self.networks
            .iter()
            .filter(|&(&first, sample)| {
                !changed_networks.contains(&first) && Self::current(&map, first, sample)
            })
            .map(|(&first, sample)| (first, sample.totals))
            .collect()
    }

    pub(super) fn checkpoint(&self) -> BTreeMap<BuildingID, PipeNetwork> {
        self.networks
            .iter()
            .map(|(&first, sample)| (first, sample.totals))
            .collect()
    }

    pub(super) fn from_checkpoint(saved: BTreeMap<BuildingID, PipeNetwork>) -> Self {
        Self {
            networks: saved
                .into_iter()
                .map(|(first, totals)| {
                    (
                        first,
                        PipeSample {
                            totals,
                            ..PipeSample::default()
                        },
                    )
                })
                .collect(),
            ..Self::default()
        }
    }

    pub(super) fn restore(&mut self, sim: &crate::Simulation) -> std::io::Result<()> {
        if self.networks.is_empty() && self.queue.pending.is_empty() {
            return Ok(());
        }
        let map = sim.map();
        let infos = sim.read::<BuildingInfos>();
        let mut residences = sim.write::<Residences>();
        self.context = Some(Self::context(&map));
        self.prune_generation = map.electricity.generation();
        let invalid = || {
            std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "invalid pipe matching continuation",
            )
        };
        for (first, sample) in std::mem::take(&mut self.networks) {
            let network = map.electricity.net_id(first).ok_or_else(invalid)?;
            let buildings = &map.electricity.networks[&network].buildings;
            let last = sample
                .totals
                .last
                .filter(|last| buildings.first() == Some(&first) && buildings.contains(last))
                .ok_or_else(invalid)?;
            self.start_sample(first, map.electricity.pipe_revision(network));
            for &id in buildings.range(..=last) {
                self.sample_building(
                    first,
                    &map.buildings()[id],
                    sim.world(),
                    &infos,
                    &residences,
                );
            }
            let rebuilt = &self.networks[&first].totals;
            // Both live matching and restore use production from the current
            // rosters. Saved production can differ, including in older slots.
            if sample.totals.demand != rebuilt.demand
                || sample.totals.producing != rebuilt.producing
            {
                return Err(invalid());
            }
        }
        residences.take_pipe_changes();
        Ok(())
    }

    fn provider(
        &self,
        map: &Map,
        infos: &BuildingInfos,
        company: CompanyID,
        entity: &CompanyEnt,
    ) -> Option<PipeProvider> {
        let building = map.get(entity.comp.building)?;
        if building.is_orphaned()
            || building.kind.as_goods_company() != Some(entity.comp.proto)
            || infos.owner(building.id) != Some(SoulID::GoodsCompany(company))
        {
            return None;
        }
        let first = Self::network_first(map, building.id)?;
        let sample = self.networks.get(&first)?;
        if !Self::current(map, first, sample)
            || sample.totals.last.is_none_or(|last| last < building.id)
        {
            return None;
        }
        PipeProvider::new(first, sample.id, building, entity)
    }

    fn change_supply(&mut self, provider: PipeProvider, old: usize, new: usize) {
        let Some(sample) = self
            .networks
            .get_mut(&provider.network)
            .filter(|sample| sample.id == provider.sample)
        else {
            return;
        };
        let network = &mut sample.totals;
        let rate = f64::from_bits(provider.rate);
        if rate == 0.0 {
            return;
        }
        let kind = provider.kind;
        let producing = &mut network.producing[kind];
        *producing -= u32::from(old > 0);
        *producing += u32::from(new > 0);
        let production = &mut sample.production[kind];
        production.adjust(rate * old as f64, false);
        production.adjust(rate * new as f64, true);
        network.supply[kind] = production.total().to_bits();
    }

    pub(super) fn on_workers_changed(&mut self, company: CompanyID, delta: isize) {
        if let Some(provider) = self.providers.get_mut(&company) {
            let old = provider.workers;
            provider.workers = old.saturating_add_signed(delta);
            let provider = *provider;
            self.change_supply(provider, old, provider.workers);
        }
    }

    pub(super) fn remove_provider(&mut self, company: CompanyID) {
        if let Some(provider) = self.providers.remove(&company) {
            self.change_supply(provider, provider.workers, 0);
        }
    }

    pub(super) fn sync_provider(
        &mut self,
        map: &Map,
        infos: &BuildingInfos,
        company: CompanyID,
        entity: &CompanyEnt,
    ) {
        let provider = self.provider(map, infos, company, entity);
        self.set_provider(company, provider);
    }

    fn set_provider(&mut self, company: CompanyID, provider: Option<PipeProvider>) {
        if self.providers.get(&company) == provider.as_ref() {
            return;
        }
        self.remove_provider(company);
        if let Some(provider) = provider {
            self.change_supply(provider, 0, provider.workers);
            self.providers.insert(company, provider);
        }
    }
}

#[derive(Serialize, Deserialize)]
pub struct SingleMarket {
    // todo: change i32 to Quantity
    capital: BTreeMap<SoulID, i32>,
    buy_orders: Stamped<BTreeMap<SoulID, BuyOrder>>,
    sell_orders: BTreeMap<SoulID, SellOrder>,
    pub ext_value: Money,
    optout_exttrade: bool,
    #[serde(skip)]
    applicants: Option<ApplicantPools>,
}

impl SingleMarket {
    pub fn new(ext_value: Money, optout_exttrade: bool) -> Self {
        Self {
            capital: Default::default(),
            buy_orders: Default::default(),
            sell_orders: Default::default(),
            ext_value,
            optout_exttrade,
            applicants: None,
        }
    }

    fn reconcile_openings(&mut self, company: CompanyID, door: Vec2, offered: u32) {
        let seller = SoulID::GoodsCompany(company);
        let capital = i32::try_from(offered).expect("planned job count fits market capital");
        self.capital.insert(seller, capital);
        if capital == 0 {
            self.sell_orders.remove(&seller);
        } else {
            self.sell_orders.insert(
                seller,
                SellOrder {
                    pos: door,
                    qty: offered,
                    stock: 0,
                },
            );
        }
    }

    fn take_application(&mut self, human: HumanID) {
        self.buy_orders.remove(&SoulID::Human(human));
        if let Some(pools) = &mut self.applicants {
            pools.remove(human);
        }
    }

    pub(super) fn has_openings(&self, seller: SoulID, offered: u32) -> bool {
        self.capital(seller).unwrap_or_default() == offered as i32
            && match self.sell_order(seller) {
                Some(order) => {
                    offered != 0
                        && order.qty == offered
                        && order.stock == 0
                        && order.pos.is_finite()
                }
                None => offered == 0,
            }
    }

    pub fn capital(&self, soul: SoulID) -> Option<i32> {
        self.capital.get(&soul).copied()
    }
    pub fn buy_order(&self, soul: SoulID) -> Option<&BuyOrder> {
        self.buy_orders.get(&soul)
    }
    pub(crate) fn buy_orders(&self) -> impl Iterator<Item = (SoulID, &BuyOrder)> {
        self.buy_orders.iter().map(|(&soul, order)| (soul, order))
    }
    pub fn optout_exttrade(&self) -> bool {
        self.optout_exttrade
    }
    pub fn sell_order(&self, soul: SoulID) -> Option<&SellOrder> {
        self.sell_orders.get(&soul)
    }

    pub fn capital_map(&self) -> &BTreeMap<SoulID, i32> {
        &self.capital
    }
}

/// Market handles good exchanging between souls themselves and the external market.
/// When goods are exchanges between souls, money is not involved.
/// When goods are exchanged with the external market, money is involved.
#[derive(Serialize, Deserialize)]
pub struct Market {
    markets: BTreeMap<ItemID, SingleMarket>,
    #[serde(default)]
    household_losses: BTreeMap<ItemID, u64>,
    seller_losses: BTreeMap<ItemID, u64>,
    basket_failures: BTreeMap<BasketFailure, u64>,
    shelf_refills: BTreeSet<SoulID>,
    reserved_stock: BTreeMap<(SoulID, ItemID), u32>,
    #[serde(skip)]
    shelves: Option<ShelfIndex>,
    #[serde(skip)]
    shelf_limits_current: bool,
    #[serde(skip)]
    reservation_tick: u64,
    #[serde(skip)]
    reserved_this_tick: BTreeSet<SoulID>,
    #[serde(skip)]
    human_buyers: Option<BTreeMap<SoulID, BTreeSet<HumanID>>>,
    // reuse the trade vec to avoid allocations
    #[serde(skip)]
    all_trades: Vec<Trade>,
    // reuse the potential vec to avoid allocations
    #[serde(skip)]
    potential: Vec<(Trade, f32, (bool, HiringPriority))>,
}

#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub(super) enum HiringPriority {
    Power,
    Water,
    Sewage,
    Civic,
    /// A warehouse seats its first driver like a civic service, so a new
    /// depot runs trucks in a fully employed city.
    Freight,
    Support,
    Standard,
}

impl HiringPriority {
    pub(super) const UTILITY: [Self; 3] = [Self::Power, Self::Water, Self::Sewage];

    pub(super) fn for_company(id: GoodsCompanyID) -> Self {
        if id
            .prototype()
            .power_production
            .is_some_and(|power| power > Power::ZERO)
        {
            return Self::Power;
        }
        match try_prototype(ServiceID::from(id)).map(|service| service.service_kind) {
            Some(ServiceKind::WaterPump) => Self::Water,
            Some(ServiceKind::SewageOutlet) => Self::Sewage,
            Some(
                ServiceKind::Fire | ServiceKind::Health | ServiceKind::School | ServiceKind::Police,
            ) => Self::Civic,
            Some(_) => Self::Support,
            None if id.prototype().storage.is_some() => Self::Freight,
            None if id == GoodsCompanyID::new("coal-mine") => Self::Support,
            None => Self::Standard,
        }
    }
}

#[derive(Clone, Copy)]
struct NetworkStaffing {
    power_supply: f64,
    power_demand: f64,
    pipes: UtilityTotals,
}

impl NetworkStaffing {
    fn from_power(electricity: &ElectricityFlow, network: ElectricityNetworkID) -> Self {
        let power = electricity.network_stats(network);
        Self {
            power_supply: power.produced_power.watts() as f64,
            power_demand: power.consumed_power.watts() as f64,
            pipes: UtilityTotals::default(),
        }
    }

    fn powered(&self) -> bool {
        self.power_supply >= self.power_demand && self.power_supply > 0.0
    }

    fn balance(&self, priority: HiringPriority) -> Option<(f64, f64)> {
        match priority {
            HiringPriority::Power => Some((self.power_supply, self.power_demand)),
            HiringPriority::Water if self.powered() => {
                Some((self.pipes.water_production, self.pipes.water_demand))
            }
            HiringPriority::Sewage if self.powered() && self.pipes.has_water() => {
                Some((self.pipes.sewage_capacity, self.pipes.water_demand))
            }
            _ => None,
        }
    }

    fn deficit(&self, priority: HiringPriority) -> f64 {
        self.balance(priority).map_or(0.0, |(supply, demand)| {
            let tolerance = if priority == HiringPriority::Power {
                0.0
            } else {
                demand * 1e-6
            };
            demand - supply - tolerance
        })
    }

    fn add_supply(&mut self, priority: HiringPriority, added: f64) {
        match priority {
            HiringPriority::Power => self.power_supply += added,
            HiringPriority::Water => self.pipes.water_production += added,
            HiringPriority::Sewage => self.pipes.sewage_capacity += added,
            _ => unreachable!(),
        }
    }
}

type ApplicantRow = BTreeMap<OrderedFloat<f32>, BTreeSet<HumanID>>;
type ApplicantPosition = (JobTier, OrderedFloat<f32>, OrderedFloat<f32>);

/// Index both coordinates, sharing one ordered ID set at each position.
#[derive(Default)]
struct ApplicantPools {
    entries: BTreeMap<HumanID, ApplicantPosition>,
    by_tier: [BTreeMap<OrderedFloat<f32>, ApplicantRow>; 3],
    ids_by_tier: [BTreeSet<HumanID>; 3],
    books: [u64; 3],
}

impl ApplicantPools {
    fn insert(&mut self, human: HumanID, tier: JobTier, pos: Vec2) {
        let position = (tier, OrderedFloat(pos.x), OrderedFloat(pos.y));
        if self.entries.get(&human) == Some(&position) {
            return;
        }
        self.remove(human);
        self.entries.insert(human, position);
        let (_, x, y) = position;
        self.by_tier[tier as usize]
            .entry(x)
            .or_default()
            .entry(y)
            .or_default()
            .insert(human);
        self.ids_by_tier[tier as usize].insert(human);
        self.books[tier as usize] ^= Self::entry_hash(human, position);
    }

    fn remove(&mut self, human: HumanID) {
        if let Some(position @ (tier, x, y)) = self.entries.remove(&human) {
            let pool = &mut self.by_tier[tier as usize];
            let row = pool.get_mut(&x).unwrap();
            let point = row.get_mut(&y).unwrap();
            point.remove(&human);
            if point.is_empty() {
                row.remove(&y);
            }
            if row.is_empty() {
                pool.remove(&x);
            }
            self.ids_by_tier[tier as usize].remove(&human);
            self.books[tier as usize] ^= Self::entry_hash(human, position);
        }
    }

    fn entry_hash(human: HumanID, (tier, x, y): ApplicantPosition) -> u64 {
        // Order independent so rebuilding the index after a reload preserves continuations.
        common::hash_u64((human, tier as u8, x.0.to_bits(), y.0.to_bits()))
    }

    fn has_tier(&self, minimum: JobTier) -> bool {
        self.by_tier[minimum as usize..]
            .iter()
            .any(|pool| !pool.is_empty())
    }

    fn book(&self, minimum: JobTier) -> u64 {
        self.books[minimum as usize..]
            .iter()
            .fold(0, |book, tier| book ^ tier)
    }

    /// Err means the scan was interrupted before the winner was known.
    fn nearest(
        &self,
        minimum: JobTier,
        pos: Vec2,
        work: &mut JobMatchWork,
        mut eligible_position: impl FnMut(HumanID, &mut JobMatchWork) -> Option<Vec2>,
    ) -> Result<Option<HumanID>, ()> {
        for tier in JobTier::ASCENDING.into_iter().skip(minimum as usize) {
            let mut best = None::<(OrderedFloat<f32>, HumanID)>;
            for (dx, row) in nearest_axis(&self.by_tier[tier as usize], pos.x) {
                if best.is_some_and(|(score, _)| dx > score) {
                    break;
                }
                work.inspect_applicant()?;
                for (dy, point) in nearest_axis(row, pos.y) {
                    if best.is_some_and(|(score, _)| dx + dy > score) {
                        break;
                    }
                    for &human in point {
                        work.inspect_applicant()?;
                        if let Some(home) = eligible_position(human, work) {
                            let score = (OrderedFloat(pos.distance2(home)), human);
                            best = Some(best.map_or(score, |best| best.min(score)));
                            // Other eligible IDs at this exact position rank after this one.
                            break;
                        }
                    }
                }
            }
            if let Some((_, human)) = best {
                return Ok(Some(human));
            }
        }
        Ok(None)
    }

    fn resume(
        &self,
        search: &mut ApplicantSearch,
        pos: Vec2,
        work: &mut JobMatchWork,
        mut eligible_position: impl FnMut(HumanID, &mut JobMatchWork) -> Option<Vec2>,
    ) -> Result<Option<HumanID>, ()> {
        let score = |human, home| {
            (
                self.entries[&human].0,
                OrderedFloat(pos.distance2(home)),
                human,
            )
        };
        let mut best = search.best.and_then(|human| {
            work.inspect_applicant()
                .expect("resumed scans start with a budget");
            eligible_position(human, work).map(|home| score(human, home))
        });
        // A worker who became unavailable could have displaced an earlier candidate.
        if search.best.is_some() && best.is_none() {
            search.last = None;
            search.best = None;
        }
        let range = (search.last.map_or(Unbounded, Excluded), Unbounded);
        let [basic, skilled, professional] = &self.ids_by_tier;
        let basic = (search.minimum == JobTier::Basic)
            .then(|| basic.range(range))
            .into_iter()
            .flatten();
        let skilled = (search.minimum <= JobTier::Skilled)
            .then(|| skilled.range(range))
            .into_iter()
            .flatten();
        for &human in basic.merge(skilled).merge(professional.range(range)) {
            work.inspect_applicant()?;
            search.last = Some(human);
            if let Some(home) = eligible_position(human, work) {
                let candidate = score(human, home);
                best = Some(best.map_or(candidate, |best| best.min(candidate)));
                search.best = best.map(|(_, _, human)| human);
            }
        }
        Ok(search.best)
    }
}

fn nearest_axis<'a, T>(
    axis: &'a BTreeMap<OrderedFloat<f32>, T>,
    origin: f32,
) -> impl Iterator<Item = (OrderedFloat<f32>, &'a T)> {
    let origin = OrderedFloat(origin);
    let at_distance = move |(coordinate, value): (&OrderedFloat<f32>, &'a T)| {
        (OrderedFloat((coordinate.0 - origin.0).powi(2)), value)
    };
    let mut left = axis.range(..origin).rev().map(at_distance).peekable();
    let mut right = axis.range(origin..).map(at_distance).peekable();
    std::iter::from_fn(move || match (left.peek(), right.peek()) {
        (Some((a, _)), Some((b, _))) if a <= b => left.next(),
        (_, Some(_)) => right.next(),
        _ => left.next(),
    })
}

pub(super) fn open_employer<'a>(
    world: &World,
    map: &'a Map,
    infos: &BuildingInfos,
    company: CompanyID,
) -> Option<&'a Building> {
    let building = map.get(world.companies.get(company)?.comp.building)?;
    (!building.is_orphaned()
        && active_business(building, infos, world)
            .is_some_and(|business| business.company == company))
    .then_some(building)
}

struct TieredMatcher<'a> {
    world: &'a mut World,
    resources: &'a Resources,
    market: &'a mut SingleMarket,
    tiers: &'a mut JobTiers,
    work: &'a mut JobMatchWork,
    job: ItemID,
    map: &'a Map,
    infos: &'a BuildingInfos,
    demo: &'a Demography,
    electricity: &'a ElectricityFlow,
    residences: &'a Residences,
    staffing: BTreeMap<ElectricityNetworkID, NetworkStaffing>,
    sampled_pipes: BTreeSet<ElectricityNetworkID>,
    trades: Vec<Trade>,
    employer_budget: usize,
    donor_budget: usize,
    applicant_budget: usize,
    applicant_start: usize,
    max_pipe_demand: OnceCell<f64>,
    access: HiringAccess,
}

#[derive(Clone, Copy)]
struct Donor {
    company: CompanyID,
    worker: HumanID,
    roster_index: usize,
    staffing: usize,
    door: Vec2,
}

impl Donor {
    fn next_worker(self) -> DonorCursor {
        DonorCursor {
            company: Some(self.company),
            worker_offset: if self.roster_index + 1 < self.staffing {
                self.roster_index as u32 + 2
            } else {
                0
            },
        }
    }
}

enum MatchLimit {
    Work,
    Pipes,
}

const MATCH_HIRES: usize = 128;
const MATCH_SCAN: usize = 16_384;
const MIN_APPLICANT_SCAN: usize = 2 * JobTier::ASCENDING.len();

impl TieredMatcher<'_> {
    fn run(&mut self, hourly: bool, daily: bool) {
        self.prepare_pipe_scans();
        let carried = self.tiers.reverse_due;
        self.tiers.reverse_due |= daily;
        let mut reverse_blocked = self.tiers.reverse_due;
        // A deferred daily check gets a fresh pass before the priority window
        // can spend the applicant or hire allowance again.
        if carried {
            reverse_blocked = self.run_reverse();
        }
        // A window of stale entries may have an unvisited tail. Remember
        // which lists ended before a transfer can reopen a vacancy.
        let mut finished = [false; 5];
        let priority_complete = self.run_priority(hourly, &mut finished);
        if !carried && self.tiers.reverse_due && self.trades.is_empty() {
            reverse_blocked = self.run_reverse();
        }
        if priority_complete && !reverse_blocked && self.has_applicants(JobTier::Basic) {
            self.run_ordinary();
        }
        // Keep completed priority prefixes while a later search is still
        // consuming slices. A hire changes the pool and starts a fresh round.
        let progress = self.tiers.continuation.as_mut().unwrap();
        if self.work.hires != 0 || (priority_complete && progress.applicant.is_none()) {
            for (cursor, done) in progress.priority.iter_mut().zip(finished) {
                if done {
                    *cursor = None;
                }
            }
        }
    }

    fn run_ordinary(&mut self) {
        // Give each window fresh work while keeping the per-pass hard caps.
        self.applicant_start = self.work.applicant_inspections;
        self.work.scan_budget = (self.applicant_start + self.applicant_budget).min(MATCH_SCAN);
        self.work.hire_budget = (self.work.hires + self.employer_budget).min(MATCH_HIRES);
        // Visit higher-tier openings first across the city, so a lower ID
        // Basic opening cannot take the only graduate from a Skilled opening.
        let resume = self.tiers.continuation.as_ref().unwrap().applicant;
        let start = self.tiers.match_cursor;
        let hires = self.work.hires;
        let mut next = None;
        let mut employers_left = self.employer_budget;
        if let Some(search) = resume {
            // The common employer cursor may have moved on another tier.
            // Resume the exact vacancy, even if the old window changed.
            if self.match_company(search.company, search.minimum).is_err() {
                return;
            }
            let progress = self.tiers.continuation.as_mut().unwrap();
            progress.applicant = None;
            progress.ordinary[search.minimum as usize] = Some(search.company);
            self.tiers.match_cursor = Some(search.company);
            next = Some(search.company);
            employers_left -= 1;
        }
        // One search can outlast a pass when nobody in the pool can reach the
        // vacancy. Once it ends unfilled, the other tiers go before the next one.
        let unfilled = resume.filter(|_| self.work.hires == hires);
        let mut tiers = JobTier::DESCENDING;
        if let Some(search) = unfilled {
            tiers.rotate_left(JobTier::DESCENDING.len() - search.minimum as usize);
        }
        for tier in tiers {
            // An unfillable graduate vacancy must not spend every Basic
            // window. Bound employer visits per tier, sharing the scan and
            // hire caps. Finish an interrupted window before starting over.
            if unfilled.is_none() && resume.is_some_and(|search| {
                search.minimum < tier
                    && self.tiers.openings_by_tier[search.minimum as usize].contains(&search.company)
            }) {
                continue;
            }
            let resumed = resume.is_some_and(|search| search.minimum == tier);
            // Share the ordinary employer budget and cursor on a successful
            // pass. Only an unfilled window needs independent progress.
            let mut cursor = self.tiers.match_cursor;
            if !resumed && self.work.hires == hires {
                employers_left = self.employer_budget;
                cursor = start;
            }
            // The common cursor follows the interrupted tier, so an unfilled
            // pass continues each tier from its own last completed employer.
            if unfilled.is_some() && self.work.hires == hires {
                cursor = self.tiers.continuation.as_ref().unwrap().ordinary[tier as usize];
            }
            while !self.out_of_hires() && employers_left > 0 && self.has_applicants(tier) {
                let companies = Self::employer_window(
                    &self.tiers.openings_by_tier[tier as usize],
                    cursor,
                    employers_left,
                );
                let previously_hired = self.work.hires;
                employers_left -= companies.len();
                self.work.inspections += companies.len();
                for company in companies {
                    if self.out_of_hires() || self.match_company(company, tier).is_err() {
                        return;
                    }
                    cursor = Some(company);
                    self.tiers.match_cursor = cursor;
                    self.tiers.continuation.as_mut().unwrap().ordinary[tier as usize] = cursor;
                }
                // Rotate to the end of the shortest visited prefix, counting
                // wraparound, so a no-hire pass still advances every tier.
                if let Some(last) = cursor.filter(|_| {
                    unfilled.is_none() && self.work.hires == hires && employers_left == 0
                }) {
                    let order = |id| (Some(id) <= start, id);
                    if next.is_none_or(|id| order(last) < order(id)) {
                        next = Some(last);
                    }
                }
                if self.work.hires == previously_hired {
                    break;
                }
            }
        }
        if self.work.hires == hires {
            self.tiers.match_cursor = next.or(self.tiers.match_cursor);
        }
    }

    fn run_reverse(&mut self) -> bool {
        let result = self.reverse_transfer();
        self.tiers.reverse_due = result.is_err();
        matches!(result, Err(MatchLimit::Work))
    }

    fn run_priority(&mut self, hourly: bool, finished: &mut [bool; 5]) -> bool {
        let mut donors = None;
        for (index, priority) in HiringPriority::UTILITY
            .into_iter()
            .chain([HiringPriority::Civic, HiringPriority::Freight])
            .enumerate()
        {
            if !hourly && !self.has_applicants(JobTier::Basic) {
                break;
            }
            let mut cursor = self.tiers.continuation.as_ref().unwrap().priority[index];
            let mut eligible = 0;
            // Allow two extra inspections per slot for stale or ineligible
            // entries. They advance the cursor without taking a place.
            for _ in 0..3 * self.employer_budget {
                if eligible == self.employer_budget || self.out_of_hires() {
                    break;
                }
                let company = self.tiers.priority_openings[index]
                    .range((cursor.map_or(Unbounded, Excluded), Unbounded))
                    .next()
                    .copied();
                let Some(company) = company else {
                    break;
                };
                self.work.inspections += 1;
                if let Some(opening) = self
                    .openings(company)
                    .filter(|(_, _, offered)| offered[JobTier::Basic as usize] > 0)
                {
                    match self.match_priority(company, opening, priority, hourly, &mut donors) {
                        Ok(wanted_staff) => eligible += usize::from(wanted_staff),
                        Err(MatchLimit::Work) => return false,
                        Err(MatchLimit::Pipes) => {}
                    }
                }
                cursor = Some(company);
                self.tiers.continuation.as_mut().unwrap().priority[index] = cursor;
            }
            let more = self.tiers.priority_openings[index]
                .range((cursor.map_or(Unbounded, Excluded), Unbounded))
                .next()
                .is_some();
            self.work.inspections += usize::from(more);
            finished[index] = !more;
            if !self.has_applicants(JobTier::Basic) {
                if !more {
                    self.tiers.continuation.as_mut().unwrap().priority[index] = None;
                }
            } else {
                // Every utility minimum offers Basic seats, which every eligible
                // applicant can take, including applicants qualified for higher tiers.
                let reserves_applicants = if priority <= HiringPriority::Sewage {
                    self.utility_minimum_unresolved(priority, cursor)
                } else {
                    more && self.first_worker_unresolved(index, cursor)
                };
                if reserves_applicants {
                    if !more {
                        // A pipe sample is still pending. Revisit the grid.
                        self.tiers.continuation.as_mut().unwrap().priority[index] = None;
                    }
                    return false;
                }
            }
        }
        true
    }

    // The cursor advances only after the applicant scan completes. A still
    // vacant site in that prefix found nobody it could hire this round.
    fn first_worker_unresolved(&mut self, index: usize, after: Option<CompanyID>) -> bool {
        for &company in self.tiers.priority_openings[index]
            .range((after.map_or(Unbounded, Excluded), Unbounded))
        {
            self.work.inspections += 1;
            if self.openings(company).is_some() {
                return true;
            }
        }
        false
    }

    fn utility_minimum_unresolved(
        &mut self,
        priority: HiringPriority,
        after: Option<CompanyID>,
    ) -> bool {
        for (&first, companies) in &self.tiers.utility_vacancies.grids[priority as usize] {
            self.work.inspections += 1;
            let network = self.map.electricity.net_id(first).unwrap();
            let mut staffing = self
                .staffing
                .get(&network)
                .copied()
                .unwrap_or_else(|| NetworkStaffing::from_power(self.electricity, network));
            let mut partial = None;
            if priority != HiringPriority::Power && !self.sampled_pipes.contains(&network) {
                if !staffing.powered() {
                    continue;
                }
                if let Some(pipes) = self.tiers.pipes.completed(self.map, network) {
                    staffing.pipes = pipes;
                } else {
                    let sample = self.tiers.pipes.sample(self.map, first);
                    let prefix = sample.map_or(PipeNetwork::default(), |sample| sample.totals);
                    let visited = sample.map_or(0, |sample| sample.visited);
                    let remaining =
                        self.map.electricity.networks[&network].buildings.len() - visited;
                    let max_demand = self.max_pipe_demand.get_or_init(Market::max_pipe_demand);
                    let demand = f64::from_bits(prefix.demand) + *max_demand * remaining as f64;
                    let supply = f64::from_bits(prefix.supply[priority as usize - 1]);
                    if supply >= demand {
                        continue;
                    }
                    partial = Some((prefix.last, supply, demand));
                }
            }
            if partial.is_none() && staffing.deficit(priority) <= 0.0 {
                continue;
            }

            let mut unresolved = false;
            // An unfinished pipe sample cannot certify a completed scan.
            let scanned = after.filter(|_| partial.is_none());
            for &company in companies.range((scanned.map_or(Unbounded, Excluded), Unbounded)) {
                self.work.inspections += 1;
                let Some((_, workplace, offered)) = self.openings(company) else {
                    continue;
                };
                let entity = &self.world.companies[company];
                let rate = Market::utility_rate(entity, &self.map.buildings()[workplace], priority);
                if offered[JobTier::Basic as usize] == 0 || rate <= 0.0 {
                    continue;
                }
                unresolved = true;
                let Some((last, supply, demand)) = &mut partial else {
                    break;
                };
                // The prefix already includes its providers. Add guaranteed
                // supply from staffed vacancy holders in the unvisited suffix.
                if last.is_none_or(|last| workplace > last) {
                    *supply += rate * entity.workers.0.len() as f64;
                }
                if *supply >= *demand {
                    unresolved = false;
                    break;
                }
            }
            if unresolved {
                return true;
            }
        }
        false
    }

    fn has_applicants(&self, tier: JobTier) -> bool {
        self.market.applicants.as_ref().unwrap().has_tier(tier)
    }

    fn employer_window(
        companies: &BTreeSet<CompanyID>,
        cursor: Option<CompanyID>,
        budget: usize,
    ) -> Vec<CompanyID> {
        companies
            .range((cursor.map_or(Unbounded, Excluded), Unbounded))
            .chain(cursor.into_iter().flat_map(|id| companies.range(..=id)))
            .copied()
            .take(budget)
            .collect()
    }

    fn out_of_hires(&self) -> bool {
        self.work.hires >= self.work.hire_budget
    }

    fn openings(&self, company: CompanyID) -> Option<(Vec2, BuildingID, [u32; 3])> {
        let building = open_employer(self.world, self.map, self.infos, company)?;
        let seller = SoulID::GoodsCompany(company);
        let order = self.market.sell_order(seller)?;
        let offered = self.tiers.offered(company, &self.world.companies[company]);
        self.market
            .has_openings(seller, offered.into_iter().sum())
            .then_some((order.pos, building.id, offered))
    }

    fn match_company(&mut self, company: CompanyID, tier: JobTier) -> Result<(), ()> {
        let Some((pos, _, offered)) = self.openings(company) else {
            return Ok(());
        };
        if offered[tier as usize] > 0 {
            if let Some(human) = self.applicant(company, tier, pos)? {
                self.hire(company, human, tier);
            }
        }
        Ok(())
    }

    fn match_priority(
        &mut self,
        company: CompanyID,
        (pos, workplace, offered): (Vec2, BuildingID, [u32; 3]),
        priority: HiringPriority,
        hourly: bool,
        donors: &mut Option<Vec<Donor>>,
    ) -> Result<bool, MatchLimit> {
        let mut seats = offered[JobTier::Basic as usize] as usize;
        let network_rate = match priority {
            HiringPriority::Civic | HiringPriority::Freight => {
                seats = seats.min(1);
                None
            }
            _ => {
                let rate = Market::utility_rate(
                    &self.world.companies[company],
                    &self.map.buildings()[workplace],
                    priority,
                );
                let Some(network) = self.map.electricity.net_id(workplace) else {
                    return Ok(false);
                };
                if rate <= 0.0 {
                    return Ok(false);
                }
                let deficit = self.network(network, priority)?.deficit(priority);
                seats = seats.min((deficit / rate).ceil() as usize);
                Some((network, rate))
            }
        };

        for _ in 0..seats {
            if self.out_of_hires() {
                // Resume this employer on the next pass if its minimum is still unmet.
                return Err(MatchLimit::Work);
            }
            if let Some(human) = self
                .applicant(company, JobTier::Basic, pos)
                .map_err(|()| MatchLimit::Work)?
            {
                self.hire(company, human, JobTier::Basic);
            } else if hourly {
                let donors = donors.get_or_insert_with(|| self.forward_donors());
                if !self.inspect_donors(donors.len()) {
                    break;
                }
                let target = &self.map.buildings()[workplace];
                let Some((index, _)) = donors
                    .iter()
                    .enumerate()
                    .filter(|(_, donor)| {
                        self.access.reaches(self.map, self.world, self.resources, donor.worker, target)
                    })
                    .min_by_key(|(_, donor)| {
                        (
                            Reverse(donor.staffing),
                            OrderedFloat(pos.distance2(donor.door)),
                            donor.company,
                        )
                    })
                else {
                    // Start with a different worker on the next hourly
                    // pass if nobody in this window could commute.
                    if let Some(first) = donors.first() {
                        self.tiers.continuation.as_mut().unwrap().forward_donor =
                            first.next_worker();
                    }
                    break;
                };
                let donor = donors.swap_remove(index);
                self.transfer(donor, company, workplace, JobTier::Basic);
            } else {
                break;
            }
            if let Some((network, rate)) = network_rate {
                self.network(network, priority)?.add_supply(priority, rate);
            }
        }
        Ok(seats > 0)
    }

    fn applicant(
        &mut self,
        company: CompanyID,
        tier: JobTier,
        pos: Vec2,
    ) -> Result<Option<HumanID>, ()> {
        let pools = self.market.applicants.as_ref().unwrap();
        if !pools.has_tier(tier) {
            return Ok(None);
        }
        let query = ApplicantSearch {
            company,
            minimum: tier,
            x: pos.x.to_bits(),
            y: pos.y.to_bits(),
            book: pools.book(tier),
            last: None,
            best: None,
        };
        let pending = &mut self.tiers.continuation.as_mut().unwrap().applicant;
        let same_opening = pending.is_some_and(|search| {
            search.company == query.company && search.minimum == query.minimum
        });
        let mut resume = pending.filter(|search| {
            same_opening
                && search.x == query.x
                && search.y == query.y
                && search.book == query.book
                && search
                    .best
                    .is_none_or(|human| pools.entries.contains_key(&human))
        });
        let mut stale = Vec::new();
        let workplace = self
            .world
            .companies
            .get(company)
            .and_then(|company| self.map.get(company.comp.building));
        let eligible_position = |human, work: &mut JobMatchWork| {
            let life = self.demo.lives.get(&human);
            let available = labor::is_workforce(life)
                && !self.tiers.assign.contains_key(&human)
                && !self.tiers.matched.contains_key(&human)
                && self.world.humans.get(human).is_some_and(|state| {
                    state.work.is_none() && !labor::pending_hire(state, self.job)
                });
            if !available {
                stale.push(human);
                return None;
            }
            // An unreachable applicant stays in the pool for other sites.
            (life.map_or(EduLevel::None, |life| life.edu) >= jobtiers::MIN_EDU[tier as usize]
                && workplace.is_some_and(|site| {
                    let before = self.access.work;
                    let eligible = self.access.reaches(
                        self.map, self.world, self.resources, human, site,
                    );
                    work.inspections += self.access.work - before;
                    // Yield between applicants, never halfway through a
                    // decision. Allow a saved best and one new candidate
                    // even when a single dense stop cell fills the window.
                    if self.access.work >= MATCH_SCAN
                        && work.applicant_inspections >= self.applicant_start + 2
                    {
                        work.scan_budget = work.applicant_inspections;
                    }
                    eligible
                }))
            .then(|| self.market.buy_orders[&SoulID::Human(human)].pos)
        };
        let start = self.work.applicant_inspections;
        let applicant = if let Some(search) = &mut resume {
            if start == self.work.scan_budget {
                return Err(());
            }
            pools.resume(search, pos, self.work, eligible_position)
        } else {
            pools.nearest(tier, pos, self.work, eligible_position)
        };
        for human in stale {
            self.market.take_application(human);
        }
        if applicant.is_ok() && same_opening {
            *pending = None;
        } else if applicant.is_err()
            && (resume.is_some()
                || start == self.applicant_start
                || (pending.is_none() && self.work.hires == 0))
        {
            let mut search = resume.unwrap_or(query);
            search.book = self.market.applicants.as_ref().unwrap().book(tier);
            *pending = Some(search);
        }
        applicant
    }

    fn hire(&mut self, company: CompanyID, human: HumanID, tier: JobTier) {
        self.tiers.reserve(human, company, tier);
        self.market.take_application(human);
        let buyer = SoulID::Human(human);
        *self.market.capital.entry(buyer).or_default() += 1;
        self.trade(company, human);
    }

    fn trade(&mut self, company: CompanyID, human: HumanID) {
        self.trades.push(Market::hire_worker(
            self.market,
            self.job,
            SoulID::GoodsCompany(company),
            SoulID::Human(human),
        ));
        self.work.hires += 1;
        self.tiers
            .index_openings(company, &self.world.companies[company], self.map);
    }

    fn prepare_pipe_scans(&mut self) {
        // Discover work from all vacancy grids before spending any of the
        // building allowance. Rotate individual visits when grids compete.
        for priority in [HiringPriority::Water, HiringPriority::Sewage] {
            for &first in self.tiers.utility_vacancies.grids[priority as usize].keys() {
                self.work.inspections += 1;
                let network = self.map.electricity.net_id(first).unwrap();
                if self.tiers.pipes.completed(self.map, network).is_none() {
                    self.tiers.pipes.queue.pending.insert(first);
                }
            }
        }
        for _ in 0..self.work.network_budget {
            let allowance = self.work.network_budget - self.work.network_buildings;
            let queue = &mut self.tiers.pipes.queue;
            if allowance == 0 || queue.pending.is_empty() {
                break;
            }
            let first = *queue
                .pending
                .range((queue.after.map_or(Unbounded, Excluded), Unbounded))
                .next()
                .or_else(|| queue.pending.first())
                .unwrap();
            queue.after = Some(first);
            let allowance = if queue.pending.len() == 1 {
                allowance
            } else {
                1
            };
            self.work.inspections += 1;
            let network = self.map.electricity.net_id(first).filter(|network| {
                self.map.electricity.networks[network].buildings.first() == Some(&first)
            });
            if network.is_none_or(|network| self.sample_pipes(network, allowance).is_ok()) {
                let queue = &mut self.tiers.pipes.queue;
                queue.pending.remove(&first);
                if queue.pending.is_empty() {
                    queue.after = None;
                }
            }
        }
    }

    fn sample_pipes(
        &mut self,
        network: ElectricityNetworkID,
        allowance: usize,
    ) -> Result<UtilityTotals, ()> {
        self.tiers.pipes.prepare(
            network,
            self.map,
            self.world,
            self.infos,
            self.residences,
            self.work,
            allowance,
        )
    }

    fn network(
        &mut self,
        network: ElectricityNetworkID,
        priority: HiringPriority,
    ) -> Result<&mut NetworkStaffing, MatchLimit> {
        let staffing = self
            .staffing
            .entry(network)
            .or_insert_with(|| NetworkStaffing::from_power(self.electricity, network));
        if priority != HiringPriority::Power
            && staffing.powered()
            && !self.sampled_pipes.contains(&network)
        {
            let first = *self.map.electricity.networks[&network]
                .buildings
                .first()
                .unwrap();
            if self.tiers.pipes.queue.pending.contains(&first) {
                return Err(MatchLimit::Pipes);
            }
            let allowance = self.work.network_budget - self.work.network_buildings;
            let pipes = self.sample_pipes(network, allowance);
            let Ok(pipes) = pipes else {
                let queue = &mut self.tiers.pipes.queue;
                if allowance > 0 && queue.pending.is_empty() {
                    queue.after = Some(first);
                }
                queue.pending.insert(first);
                return Err(MatchLimit::Pipes);
            };
            self.staffing.get_mut(&network).unwrap().pipes = pipes;
            self.sampled_pipes.insert(network);
        }
        Ok(self.staffing.get_mut(&network).unwrap())
    }

    fn inspect_donors(&mut self, candidates: usize) -> bool {
        if self.work.donor_comparisons + candidates > self.employer_budget {
            return false;
        }
        self.work.donor_comparisons += candidates;
        self.work.inspections += candidates;
        true
    }

    fn donor_window(&mut self, reverse: bool) -> (DonorCursor, Vec<CompanyID>) {
        let continuation = self.tiers.continuation.as_ref().unwrap();
        let (companies, cursor) = if reverse {
            (&self.tiers.utility_companies, continuation.reverse_donor)
        } else {
            (&self.tiers.standard_companies, continuation.forward_donor)
        };
        let mut window = Self::employer_window(companies, cursor.company, self.employer_budget);
        if cursor.worker_offset > 0 {
            if let Some(company) = cursor.company.filter(|company| companies.contains(company)) {
                window.retain(|&id| id != company);
                window.insert(0, company);
                window.truncate(self.employer_budget);
            }
        }
        self.work.donor_companies += window.len();
        self.work.inspections += window.len();
        (cursor, window)
    }

    fn forward_donors(&mut self) -> Vec<Donor> {
        let (previous, companies) = self.donor_window(false);
        let mut cursor = previous;
        let mut donors = Vec::new();
        let worker_limit = self.work.donor_workers + self.donor_budget;
        for company in companies {
            cursor = DonorCursor {
                company: Some(company),
                worker_offset: 0,
            };
            let entity = &self.world.companies[company];
            let staffing = entity.workers.0.len();
            if staffing <= (entity.comp.max_workers as usize).div_ceil(2) {
                continue;
            }
            let Some(building) = open_employer(self.world, self.map, self.infos, company) else {
                continue;
            };
            let door = building.door_pos.xy();
            let start = Self::donor_offset(previous, company);
            for (index, &worker) in entity.workers.0.iter().enumerate().skip(start) {
                if self.work.donor_workers >= worker_limit {
                    cursor.worker_offset = index as u32 + 1;
                    break;
                }
                self.work.donor_workers += 1;
                self.work.inspections += 1;
                // Moving to a Basic priority slot preserves wages only for Basic incumbents.
                if self.transferable(company, worker)
                    && self.tiers.assign[&worker].tier == JobTier::Basic
                {
                    donors.push(Donor {
                        company,
                        worker,
                        roster_index: index,
                        staffing,
                        door,
                    });
                    break;
                }
            }
            if cursor.worker_offset > 0 {
                break;
            }
        }
        self.tiers.continuation.as_mut().unwrap().forward_donor = cursor;
        donors
    }

    fn donor_offset(previous: DonorCursor, company: CompanyID) -> usize {
        if previous.company == Some(company) {
            previous.worker_offset.saturating_sub(1) as usize
        } else {
            0
        }
    }

    fn transferable(&self, company: CompanyID, worker: HumanID) -> bool {
        let entity = &self.world.companies[company];
        entity.comp.driver != Some(worker)
            && labor::may_dispatch(self.demo.lives.get(&worker))
            && self
                .tiers
                .assign
                .get(&worker)
                .is_some_and(|job| job.company == company)
            && self
                .world
                .humans
                .get(worker)
                .and_then(|human| human.work.as_ref())
                .is_some_and(|work| {
                    work.workplace == entity.comp.building && matches!(work.kind, WorkKind::Worker)
                })
    }

    fn reverse_transfer(&mut self) -> Result<(), MatchLimit> {
        if self.tiers.openings_by_tier.iter().all(BTreeSet::is_empty) {
            return Ok(());
        }
        let (previous, companies) = self.donor_window(true);
        let mut cursor = previous;
        let mut skilled_donors = [None; 3];
        let worker_limit = self.work.donor_workers + self.donor_budget;
        for company in companies {
            cursor = DonorCursor {
                company: Some(company),
                worker_offset: 0,
            };
            let entity = &self.world.companies[company];
            let staffing = entity.workers.0.len();
            if staffing <= 1 {
                continue;
            }
            let Some(building) = open_employer(self.world, self.map, self.infos, company) else {
                continue;
            };
            let priority = HiringPriority::for_company(entity.comp.proto);
            let rate = Market::utility_rate(entity, building, priority);
            let Some(network) = self.map.electricity.net_id(building.id) else {
                continue;
            };
            if rate <= 0.0
                || self
                    .network(network, priority)?
                    .balance(priority)
                    .is_none_or(|(supply, demand)| supply - rate < 1.25 * demand)
            {
                continue;
            }
            let start = Self::donor_offset(previous, company);
            for (index, &worker) in self.world.companies[company]
                .workers
                .0
                .iter()
                .enumerate()
                .skip(start)
            {
                if self.work.donor_workers >= worker_limit {
                    cursor.worker_offset = index as u32 + 1;
                    break;
                }
                self.work.donor_workers += 1;
                self.work.inspections += 1;
                if !self.transferable(company, worker) {
                    continue;
                }
                let natural = self
                    .demo
                    .lives
                    .get(&worker)
                    .map_or(JobTier::Basic, |life| natural_tier(life.edu));
                let held = self.tiers.assign[&worker].tier;
                for tier in JobTier::ASCENDING
                    .into_iter()
                    .filter(|&tier| held <= tier && tier <= natural)
                {
                    let candidate = &mut skilled_donors[tier as usize];
                    if candidate.as_ref().is_none_or(|(best, _)| natural < *best) {
                        *candidate = Some((
                            natural,
                            Donor {
                                company,
                                worker,
                                roster_index: index,
                                staffing,
                                door: building.door_pos.xy(),
                            },
                        ));
                    }
                }
            }
            if cursor.worker_offset > 0 {
                break;
            }
        }
        for tier in JobTier::DESCENDING {
            let index = tier as usize;
            let Some((_, donor)) = skilled_donors[index] else {
                continue;
            };
            let companies = Self::employer_window(
                &self.tiers.openings_by_tier[index],
                self.tiers.continuation.as_ref().unwrap().reverse[index],
                self.employer_budget,
            );
            self.work.inspections += companies.len();
            for company in companies {
                if let Some((pos, workplace, offered)) = self.openings(company) {
                    if offered[tier as usize] > 0
                        && self.tiers.standard_companies.contains(&company)
                    {
                        if !self.access.reaches(
                            self.map,
                            self.world,
                            self.resources,
                            donor.worker,
                            &self.map.buildings()[workplace],
                        ) {
                            cursor = donor.next_worker();
                            self.tiers.continuation.as_mut().unwrap().reverse[index] = Some(company);
                            continue;
                        }
                        if self
                            .applicant(company, tier, pos)
                            .map_err(|()| MatchLimit::Work)?
                            .is_none()
                        {
                            let continuation = self.tiers.continuation.as_mut().unwrap();
                            continuation.reverse[index] = Some(company);
                            continuation.reverse_donor = cursor;
                            self.transfer(donor, company, workplace, tier);
                            return Ok(());
                        }
                    }
                }
                self.tiers.continuation.as_mut().unwrap().reverse[index] = Some(company);
            }
        }
        self.tiers.continuation.as_mut().unwrap().reverse_donor = cursor;
        Ok(())
    }

    fn transfer(&mut self, donor: Donor, company: CompanyID, workplace: BuildingID, tier: JobTier) {
        jobtiers::transfer_reserve(self.tiers, donor.worker, company, tier);
        let entity = &mut self.world.companies[donor.company];
        let previous = entity.comp.building;
        let priority = HiringPriority::for_company(entity.comp.proto);
        if matches!(
            priority,
            HiringPriority::Power | HiringPriority::Water | HiringPriority::Sewage
        ) {
            if let Some(staffing) = self
                .map
                .electricity
                .net_id(previous)
                .and_then(|id| self.staffing.get_mut(&id))
            {
                let rate = Market::utility_rate(entity, &self.map.buildings()[previous], priority);
                staffing.add_supply(priority, -rate);
            }
        }
        debug_assert_eq!(entity.workers.0[donor.roster_index], donor.worker);
        self.work.inspections += entity.workers.0.len() - donor.roster_index - 1;
        entity.workers.0.remove(donor.roster_index);
        crate::health::set_ambulance_worker(self.resources, previous, donor.worker, false);
        Market::clear_transferred_work(
            self.world,
            &self.map,
            self.job,
            donor.worker,
            previous,
            workplace,
        );
        let offered = self
            .tiers
            .offered(donor.company, &self.world.companies[donor.company]);
        self.market
            .reconcile_openings(donor.company, donor.door, offered.into_iter().sum());
        self.tiers.index_openings(
            donor.company,
            &self.world.companies[donor.company],
            self.map,
        );
        self.trade(company, donor.worker);
    }
}

#[derive(Clone, Copy, Default, Serialize, Deserialize)]
pub(crate) struct BasketRequest {
    pub staples: u32,
    pub goods: u32,
    pub fallback: u32,
    pub excluded_seller: Option<SoulID>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum BasketFailure {
    NoStockInRange,
    NoWalkingRoute,
    Expired,
    RouteInterrupted,
    SellerRemoved,
    ShopperRemoved,
    Throttled,
    SellerExcluded,
}

#[derive(Serialize, Deserialize)]
pub(crate) struct BasketReservation {
    pub id: BasketId,
    pub shopper: HumanID,
    pub seller: SoulID,
    pub building: BuildingID,
    pub expires: u64,
    pub lines: Vec<(ItemID, u32)>,
    shelf_pos: Vec2,
}

#[derive(PartialOrd, Ord, PartialEq, Eq, Copy, Clone, Debug, Serialize, Deserialize)]
pub struct TradeTarget(pub SoulID);

debug_inspect_impl!(TradeTarget);

#[derive(Inspect, Copy, Clone, Debug, Serialize, Deserialize)]
pub struct Trade {
    pub buyer: TradeTarget,
    pub seller: TradeTarget,
    pub qty: i32,
    pub kind: ItemID,
    pub money_delta: Money, // money delta from the govt point of view, positive means we gained money
}

impl Trade {
    pub(crate) fn involves(&self, soul: SoulID) -> bool {
        self.buyer.0 == soul || self.seller.0 == soul
    }
}

pub fn find_trade_place(target: TradeTarget, binfos: &BuildingInfos) -> Option<BuildingID> {
    binfos.building_owned_by(target.0)
}

impl Default for Market {
    fn default() -> Self {
        let prices = calculate_prices(1.25);
        Self {
            markets: prototypes_iter::<ItemPrototype>()
                .map(|v| (v.id, SingleMarket::new(prices[&v.id], v.optout_exttrade)))
                .collect(),
            household_losses: Default::default(),
            seller_losses: Default::default(),
            basket_failures: Default::default(),
            shelf_refills: Default::default(),
            reserved_stock: Default::default(),
            shelves: None,
            shelf_limits_current: true,
            reservation_tick: 0,
            reserved_this_tick: Default::default(),
            human_buyers: None,
            all_trades: Default::default(),
            potential: Default::default(),
        }
    }
}

impl Market {
    pub fn m(&mut self, kind: ItemID) -> &mut SingleMarket {
        self.markets.get_mut(&kind).unwrap()
    }

    pub fn iter(&self) -> impl Iterator<Item = (&ItemID, &SingleMarket)> {
        self.markets.iter()
    }

    /// Called when an agent tells the world it wants to sell something
    /// If an order is already placed, it will be updated.
    /// Beware that you need capital to sell anything, using produce.
    pub fn sell(&mut self, soul: SoulID, near: Vec2, kind: ItemID, qty: u32, stock: u32) {
        log::debug!("{:?} sell {:?} {:?} near {:?}", soul, qty, kind, near);
        if household_items().contains(&kind) {
            if let Some(shelves) = &mut self.shelves {
                shelves.insert(soul, kind, near);
            }
        }
        self.m(kind).sell_orders.insert(
            soul,
            SellOrder {
                pos: near,
                qty,
                stock,
            },
        );
    }

    pub(crate) fn relocate_orders(&mut self, soul: SoulID, door: Vec2) {
        for (&kind, market) in &mut self.markets {
            if let Some(order) = market.buy_orders.get_mut(&soul) {
                order.pos = door;
            }
            if let Some(order) = market.sell_orders.get_mut(&soul) {
                order.pos = door;
            }
            if let Some(shelves) = &mut self.shelves {
                if shelves.positions.contains_key(&(soul, kind)) {
                    shelves.insert(soul, kind, door);
                }
            }
        }
    }

    pub fn sell_all(&mut self, soul: SoulID, near: Vec2, kind: ItemID, stock: u32) {
        let capital = self.markets[&kind].capital(soul).unwrap_or(0);
        if capital <= 0 {
            return;
        }
        let delivery = shelf_delivery_item();
        let [groceries, retail] = household_items();
        let mut stock = stock;
        let qty = if kind == delivery {
            self.unpack_delivery(soul, near, capital, stock)
        } else if kind == retail && stock > 0 && self.has_delivery_stockroom(soul) {
            // Both direct output and opened packages use the same shelf allowance.
            stock = self.shelf_allowance(soul, retail, stock);
            let advertised = self.markets[&kind]
                .sell_order(soul)
                .map_or(0, |order| order.qty);
            let limit = self
                .shelf_room(soul, retail, stock as i32, 0)
                .max(advertised as i32);
            self.discard_shelf_overflow(soul, kind, capital, limit)
        } else if kind == groceries && stock > 0 && !self.has_delivery_stockroom(soul) {
            // Direct output is advertised in full after each batch. A batch
            // can overshoot its limit when shoppers reserve part of a batch.
            // Keep the same one-batch headroom as the recipe's output gate.
            let advertised = self.markets[&kind]
                .sell_order(soul)
                .map_or(0, |order| order.qty) as i32;
            let batch = capital - advertised;
            if batch > 0 && self.reserved_stock.contains_key(&(soul, kind)) {
                let limit = self.shelf_room(soul, kind, stock as i32 + batch, 0);
                self.discard_shelf_overflow(soul, kind, capital, limit.max(advertised))
            } else {
                capital
            }
        } else {
            capital
        };
        if qty > 0 || (stock > 0 && household_items().contains(&kind)) {
            self.sell(soul, near, kind, qty as u32, stock);
        } else {
            self.m(kind).sell_orders.remove(&soul);
        }
    }

    fn has_delivery_stockroom(&self, seller: SoulID) -> bool {
        self.markets
            .get(&shelf_delivery_item())
            .is_some_and(|market| market.capital(seller).is_some())
    }

    fn shelf_allowance(&self, seller: SoulID, item: ItemID, default: u32) -> u32 {
        self.markets[&item]
            .sell_order(seller)
            .filter(|order| order.stock > 0)
            .map_or(default, |order| order.stock)
    }

    pub(crate) fn reconcile_loaded_shelf_limits(&mut self, world: &World) {
        // Snapshots store advertised allowances. Refresh them before the first
        // refill without rewriting on-hand capital or in-flight reservations.
        if std::mem::replace(&mut self.shelf_limits_current, true) {
            return;
        }
        let delivery = shelf_delivery_item();
        for (id, company) in world.companies.iter() {
            let Some(recipe) = try_prototype(company.comp.proto).and_then(|p| p.recipe.as_ref())
            else {
                continue;
            };
            let capacity = |item| {
                recipe
                    .production
                    .iter()
                    .find(|output| output.id == item)
                    .map(|output| output.amount * recipe.storage_multiplier)
            };
            let Some(stockroom) = capacity(delivery) else {
                continue;
            };
            let seller = SoulID::GoodsCompany(id);
            let mut changed = false;
            let shelves = household_items()
                .into_iter()
                .zip(shelf_delivery_units(stockroom));
            for (item, limit) in shelves.chain([(delivery, stockroom)]) {
                let limit = capacity(item).unwrap_or(limit) as u32;
                if let Some(order) = self
                    .markets
                    .get_mut(&item)
                    .and_then(|market| market.sell_orders.get_mut(&seller))
                {
                    changed |= order.stock != limit;
                    order.stock = limit;
                }
            }
            if changed && self.capital(seller, delivery) > 0 {
                self.shelf_refills.insert(seller);
            }
        }
    }

    fn discard_shelf_overflow(
        &mut self,
        seller: SoulID,
        item: ItemID,
        stock: i32,
        limit: i32,
    ) -> i32 {
        let excess = (stock - limit).max(0);
        if excess > 0 {
            *self.seller_losses.entry(item).or_default() += excess as u64;
            return self.produce(seller, item, -excess);
        }
        stock
    }

    fn shelf_room(&self, seller: SoulID, item: ItemID, capacity: i32, stock: i32) -> i32 {
        let reserved = self
            .reserved_stock
            .get(&(seller, item))
            .copied()
            .unwrap_or(0) as i32;
        (capacity - reserved - stock).max(0)
    }

    /// Open only enough wholesale packages to fill free shelf space. Closed
    /// packages remain in the stockroom and pause the recipe when it fills.
    fn unpack_delivery(
        &mut self,
        seller: SoulID,
        pos: Vec2,
        mut packages: i32,
        capacity: u32,
    ) -> i32 {
        let [groceries, retail] = household_items();
        let [staples_per_package, goods_per_package] = shelf_delivery_units(1);
        let left = packages;
        for (item, per_package) in [
            (groceries, staples_per_package),
            (retail, goods_per_package),
        ] {
            let limit = self.shelf_allowance(seller, item, capacity * per_package as u32) as i32;
            let stock = self.markets[&item].capital(seller).unwrap_or(0);
            let opened = packages.min(self.shelf_room(seller, item, limit, stock) / per_package);
            if opened > 0 {
                packages -= opened;
                let qty = self.produce(seller, item, opened * per_package);
                self.sell(seller, pos, item, qty as u32, limit as u32);
            }
        }
        self.produce(seller, shelf_delivery_item(), packages - left)
    }

    fn refill_shelves(&mut self) {
        let delivery = shelf_delivery_item();
        for seller in std::mem::take(&mut self.shelf_refills) {
            let Some(order) = self
                .markets
                .get(&delivery)
                .and_then(|market| market.sell_order(seller))
            else {
                continue;
            };
            self.sell_all(seller, order.pos, delivery, order.stock);
        }
    }

    pub(crate) fn index_human_buyers(&mut self, world: &crate::World) {
        self.human_buyers.get_or_insert_with(|| {
            let mut by_seller = BTreeMap::<_, BTreeSet<_>>::new();
            let jobs = ItemID::new("job-opening");
            for (buyer, human) in world.humans.iter() {
                for trade in human
                    .bought
                    .0
                    .iter()
                    .filter(|(&item, _)| item != jobs)
                    .flat_map(|(_, trades)| trades)
                {
                    by_seller.entry(trade.seller.0).or_default().insert(buyer);
                }
            }
            by_seller
        });
    }

    pub(crate) fn take_human_buyers(&mut self, seller: SoulID) -> BTreeSet<HumanID> {
        self.human_buyers
            .as_mut()
            .and_then(|buyers| buyers.remove(&seller))
            .unwrap_or_default()
    }

    pub(crate) fn forget_human_buyer(&mut self, seller: SoulID, buyer: HumanID) {
        if let Some(index) = &mut self.human_buyers {
            if let Entry::Occupied(mut buyers) = index.entry(seller) {
                buyers.get_mut().remove(&buyer);
                if buyers.get().is_empty() {
                    buyers.remove();
                }
            }
        }
    }

    /// An agent was removed from the world, we need to clean after him
    pub fn remove(&mut self, soul: SoulID) {
        self.retain_cached_trades(|trade| !trade.involves(soul));
        self.remove_account(soul);
    }

    pub(crate) fn remove_cached_trades(&mut self, souls: &BTreeSet<SoulID>) {
        self.retain_cached_trades(|trade| {
            !souls.contains(&trade.buyer.0) && !souls.contains(&trade.seller.0)
        });
    }

    fn retain_cached_trades(&mut self, retain: impl Fn(&Trade) -> bool) {
        self.all_trades.retain(&retain);
        self.potential.retain(|(trade, _, _)| retain(trade));
    }

    pub(crate) fn remove_account(&mut self, soul: SoulID) {
        if let Some(buyers) = &mut self.human_buyers {
            buyers.remove(&soul);
        }
        if let Some(shelves) = &mut self.shelves {
            for item in household_items() {
                shelves.remove(soul, item);
            }
        }
        for item in household_items() {
            self.reserved_stock.remove(&(soul, item));
        }
        self.shelf_refills.remove(&soul);
        let household = household_items();
        let delivery = shelf_delivery_item();
        for (&item, market) in &mut self.markets {
            market.sell_orders.remove(&soul);
            market.buy_orders.remove(&soul);
            if let (Some(pools), SoulID::Human(human)) = (&mut market.applicants, soul) {
                pools.remove(human);
            }
            if let Some(stock) = market.capital.remove(&soul) {
                if stock > 0
                    && !matches!(soul, SoulID::Human(_))
                    && (household.contains(&item) || item == delivery)
                {
                    *self.seller_losses.entry(item).or_default() += stock as u64;
                }
            }
        }
    }

    /// Called when an agent tells the world it wants to buy something
    /// If an order is already placed, it will be updated.
    pub fn buy(&mut self, soul: SoulID, near: Vec2, kind: ItemID, qty: u32) {
        log::debug!("{:?} buy {:?} {:?} near {:?}", soul, qty, kind, near);

        let market = self.m(kind);
        market.buy_orders.insert(soul, BuyOrder { pos: near, qty });
        if let (Some(pools), SoulID::Human(human)) = (&mut market.applicants, soul) {
            let tier = pools
                .entries
                .get(&human)
                .map_or(JobTier::Basic, |&(tier, _, _)| tier);
            if qty == 1 {
                pools.insert(human, tier, near);
            } else {
                pools.remove(human);
            }
        }
    }

    pub fn buy_until(&mut self, soul: SoulID, near: Vec2, kind: ItemID, qty: u32) {
        let c = self.markets[&kind].capital(soul).unwrap_or(0);
        if c >= qty as i32 {
            return;
        }
        self.buy(soul, near, kind, (qty as i64 - i64::from(c)) as u32);
    }

    /// Stock owned by the agent. Direct grocery producers still hold basket
    /// reservations on their premises, so they occupy recipe output storage.
    pub fn capital(&self, soul: SoulID, kind: ItemID) -> i32 {
        let market = &self.markets[&kind];
        let capital = market.capital(soul).unwrap_or(0);
        if kind == household_items()[0] {
            if let Some(&reserved) = self.reserved_stock.get(&(soul, kind)) {
                if market.sell_order(soul).is_some_and(|order| order.stock > 0)
                    && !self.has_delivery_stockroom(soul)
                {
                    return capital + reserved as i32;
                }
            }
        }
        capital
    }

    /// Registers a soul to the market, not obligatory
    pub fn register(&mut self, soul: SoulID, kind: ItemID) {
        self.m(kind).capital.entry(soul).or_default();
    }

    /// Called whenever an agent (like a farm) produces something on it's own
    /// for example wheat is harvested or turned into flour. Returns the new quantity owned.
    pub fn produce(&mut self, soul: SoulID, kind: ItemID, delta: i32) -> i32 {
        log::debug!("{:?} produced {:?} {:?}", soul, delta, kind);

        let v = self.m(kind).capital.entry(soul).or_default();
        *v += delta;
        *v
    }

    pub(crate) fn hide_freight_stock(&mut self, source: SoulID, item: ItemID) {
        self.m(item).sell_orders.remove(&source);
    }

    pub(crate) fn receive_freight(&mut self, destination: SoulID, item: ItemID, units: u32) {
        self.produce(destination, item, units as i32);
        if let Entry::Occupied(mut buyer) = self.m(item).buy_orders.entry(destination) {
            let order = buyer.get_mut();
            order.qty = order.qty.saturating_sub(units);
            if order.qty == 0 {
                buyer.remove();
            }
        }
    }

    pub(crate) fn freight_export(
        &self,
        source: SoulID,
        station: SoulID,
        item: ItemID,
        units: u32,
    ) -> Trade {
        Trade {
            buyer: TradeTarget(station),
            seller: TradeTarget(source),
            qty: units as i32,
            kind: item,
            money_delta: self.markets[&item].ext_value * i64::from(units),
        }
    }

    /// An import delivered by a station truck. The price adds freight by rail
    /// and road to the item's value.
    pub(crate) fn freight_import(
        &self,
        station: SoulID,
        buyer: SoulID,
        item: ItemID,
        units: u32,
    ) -> Trade {
        let units_with_freight = i64::from(units) * (100 + IMPORT_FREIGHT_PERCENT);
        Trade {
            buyer: TradeTarget(buyer),
            seller: TradeTarget(station),
            qty: units as i32,
            kind: item,
            money_delta: -(self.markets[&item].ext_value * units_with_freight / 100),
        }
    }

    /// Writes off freight stock whose owner is gone: a cancelled load or queued
    /// batch of a removed source, or the on-hand stock of a removed company.
    pub(crate) fn record_freight_loss(&mut self, item: ItemID, units: u32) {
        self.record_wide_freight_loss(item, u64::from(units));
    }

    pub(crate) fn record_wide_freight_loss(&mut self, item: ItemID, units: u64) {
        *self.seller_losses.entry(item).or_default() += units;
    }

    pub(crate) fn sync_job_openings(&mut self, company: CompanyID, door: Vec2, offered: u32) {
        self.try_sync_job_openings(company, door, offered).unwrap();
    }

    pub(crate) fn try_sync_job_openings(
        &mut self,
        company: CompanyID,
        door: Vec2,
        offered: u32,
    ) -> Result<(), &'static str> {
        self.markets
            .get_mut(&ItemID::new("job-opening"))
            .ok_or("Missing job-opening market")?
            .reconcile_openings(company, door, offered);
        Ok(())
    }

    pub(super) fn rebuild_job_applicants(&mut self, demo: &Demography) {
        let jobs = self.m(ItemID::new("job-opening"));
        let mut pools = ApplicantPools::default();
        for (&buyer, order) in &jobs.buy_orders {
            if let SoulID::Human(human) = buyer {
                let life = demo.lives.get(&human);
                if order.qty == 1 {
                    let tier = life.map_or(JobTier::Basic, |life| natural_tier(life.edu));
                    pools.insert(human, tier, order.pos);
                }
            }
        }
        jobs.applicants = Some(pools);
    }

    pub(crate) fn refresh_job_application(&mut self, human: HumanID, edu: EduLevel) {
        let market = self.m(ItemID::new("job-opening"));
        if let Some(pools) = &mut market.applicants {
            if let Some(order) = market
                .buy_orders
                .get(&SoulID::Human(human))
                .filter(|o| o.qty == 1)
            {
                pools.insert(human, natural_tier(edu), order.pos);
            }
        }
    }

    pub(crate) fn withdraw_job_application(&mut self, human: HumanID) {
        let market = self.m(ItemID::new("job-opening"));
        market.take_application(human);
        market.capital.remove(&SoulID::Human(human));
    }

    pub(super) fn prepare_job_matches(
        &mut self,
        world: &mut World,
        resources: &Resources,
        job: ItemID,
        tick: Tick,
        tiers: &mut JobTiers,
    ) -> Vec<Trade> {
        let mut work = resources.write::<JobMatchWork>();
        *work = JobMatchWork::default();
        tiers.continuation.get_or_insert_with(Default::default);
        let demo = resources.read::<Demography>();
        let orphaned = resources.write::<Map>().take_orphaned_buildings();
        let map = resources.read::<Map>();
        let infos = resources.read::<BuildingInfos>();
        for building in orphaned {
            // A site moved back onto valid frontage keeps its queued id but is no
            // longer orphaned. Only a still-orphaned owner leaves the hiring list,
            // which is exactly what a reload derives from current frontage.
            let still_orphaned = map
                .get(building)
                .is_some_and(|site| site.is_orphaned());
            if still_orphaned {
                if let Some(SoulID::GoodsCompany(company)) = infos.owner(building) {
                    tiers.utility_companies.remove(&company);
                }
            }
        }
        if !tiers.indexed {
            work.inspections += world.companies.len() * 2 + tiers.assign.len();
            tiers.rebuild(world, &map);
            for (id, company) in &world.companies {
                if let Some(building) = open_employer(world, &map, &infos, id) {
                    self.sync_job_openings(
                        id,
                        building.door_pos.xy(),
                        tiers.offered(id, company).into_iter().sum(),
                    );
                }
            }
        }
        if self.markets[&job].applicants.is_none() {
            work.inspections += self.markets[&job].buy_orders.len();
            self.rebuild_job_applicants(&demo);
        }
        let market = self.m(job);
        let phase = periodic_tick(&resources.read::<Budget>(), tick);
        let hourly = phase >= TICKS_PER_HOUR && phase % TICKS_PER_HOUR == 2;
        let daily = phase >= TICKS_PER_BUDGET_DAY && phase % TICKS_PER_BUDGET_DAY == 2;
        let electricity = resources.read::<ElectricityFlow>();
        let mut residences = resources.write::<Residences>();
        tiers.refresh_utility_vacancies(world, &map, &mut work);

        let companies = world.companies.len();
        // Inspect one sixteenth of each population per pass. The applicant
        // floor covers a row and candidate at each of the three education tiers.
        // P10 §9 caps matching at 128 hires and 16,384 applicant inspections.
        let employer_budget = companies.div_ceil(16).clamp(1, MATCH_HIRES);
        let donor_budget = world
            .humans
            .len()
            .div_ceil(16)
            .clamp(employer_budget, MATCH_SCAN);
        let applicant_budget = market
            .buy_orders
            .len()
            .div_ceil(16)
            .clamp(MIN_APPLICANT_SCAN, MATCH_SCAN);
        work.scan_budget = applicant_budget.min(MATCH_SCAN - MIN_APPLICANT_SCAN);
        work.hire_budget = employer_budget.min(MATCH_HIRES - 1);
        work.network_budget = map.buildings().len().div_ceil(16).clamp(1, MATCH_SCAN);
        tiers.pipes.begin(&map, &mut residences, &mut work);
        let mut matcher = TieredMatcher {
            world,
            resources,
            market,
            tiers,
            work: &mut work,
            job,
            map: &map,
            infos: &infos,
            demo: &demo,
            electricity: &electricity,
            residences: &residences,
            staffing: BTreeMap::new(),
            sampled_pipes: BTreeSet::new(),
            trades: Vec::new(),
            employer_budget,
            donor_budget,
            applicant_budget,
            applicant_start: 0,
            max_pipe_demand: OnceCell::new(),
            access: HiringAccess::default(),
        };
        matcher.run(hourly, daily);
        matcher.trades
    }

    /// Match minimum staffing before the ordinary job market. Workers with a job
    /// can transfer only on the hourly staffing pass, after unemployed applicants.
    pub(crate) fn prepare_legacy_job_matches(
        &mut self,
        world: &mut World,
        resources: &Resources,
        job: ItemID,
        tick: Tick,
    ) -> Vec<Trade> {
        let Some(market) = self.markets.get_mut(&job) else {
            return Vec::new();
        };
        debug_assert_eq!(job, ItemID::new("job-opening"), "applicants apply for jobs");
        if !market.buy_orders.is_empty() {
            // A roster can already contain an applicant before Work is assigned.
            let mut rosters = resources.write::<JobRosters>();
            let (_, rebuilt) = rosters.refresh(world);
            let JobRosters {
                sorted,
                orders,
                applicants,
                stale,
                probed,
                #[cfg(test)]
                probes,
                ..
            } = &mut *rosters;
            // Unchanged orders and rosters give the same applicants.
            let collected = rebuilt || *orders != Some(market.buy_orders.stamp());
            if collected {
                *orders = Some(market.buy_orders.stamp());
                applicants.clear();
                stale.clear();
                // Buyers ascend, so the sorted roster is merged in step.
                let mut rostered = sorted.iter().peekable();
                let mut on_roster = |id: HumanID| {
                    while rostered.next_if(|&&worker| worker < id).is_some() {}
                    rostered.peek() == Some(&&id)
                };
                for (&buyer, order) in &market.buy_orders {
                    match buyer {
                        SoulID::Human(id) if order.qty == 1 && !on_roster(id) => {
                            applicants.push(id)
                        }
                        _ => stale.push(buyer),
                    }
                }
            }
            // Applicants who were all able to apply stay so until one of them
            // gains Work or a pending hire, or leaves the world.
            let seen = (market.buy_orders.stamp(), world.humans.work_engaged());
            if collected || *probed != Some(seen) {
                #[cfg(test)]
                {
                    *probes += 1;
                }
                let ineligible = applicants.iter().filter(|&&id| {
                    !world.humans.get(id).is_some_and(|human| {
                        human.work.is_none() && human.bought.0.get(&job).is_none_or(Vec::is_empty)
                    })
                });
                let stale: Vec<_> = stale
                    .iter()
                    .copied()
                    .chain(ineligible.map(|&id| SoulID::Human(id)))
                    .collect();
                *probed = stale.is_empty().then_some(seen);
                // Removing an order renews the stamp, so the next tick collects again.
                for buyer in stale {
                    market.buy_orders.remove(&buyer);
                }
            }
        }
        let phase = periodic_tick(&resources.read::<Budget>(), tick);
        // Water and sewage sample at phase 1. Evaluate transfers just after that sample.
        let hourly = phase >= TICKS_PER_HOUR && phase % TICKS_PER_HOUR == 2;
        if market.buy_orders.is_empty() && !hourly {
            return Vec::new();
        }

        let demo = resources.read::<Demography>();
        let map = resources.read::<Map>();
        let infos = resources.read::<BuildingInfos>();
        let electricity = resources.read::<ElectricityFlow>();
        let residences = resources.read::<Residences>();
        let mut vacancies = Vec::new();
        for (&seller, order) in &market.sell_orders {
            let SoulID::GoodsCompany(id) = seller else {
                continue;
            };
            let Some(company) = world.companies.get(id) else {
                continue;
            };
            if !market
                .capital(seller)
                .is_some_and(|capital| capital >= order.qty as i32)
                || !map.is_open_site(company.comp.building)
                || !map
                    .get(company.comp.building)
                    .is_some_and(|building| !building.is_orphaned())
                || infos.owner(company.comp.building) != Some(seller)
            {
                continue;
            }
            let priority = HiringPriority::for_company(company.comp.proto);
            match priority {
                HiringPriority::Power | HiringPriority::Water | HiringPriority::Sewage => {
                    vacancies.push((priority, id));
                }
                HiringPriority::Civic | HiringPriority::Freight if company.workers.0.is_empty() => {
                    vacancies.push((priority, id));
                }
                _ => {}
            }
        }
        vacancies.sort_by_cached_key(|&(priority, id)| {
            let pos = market.sell_orders[&SoulID::GoodsCompany(id)].pos;
            let nearest = market
                .buy_orders
                .values()
                .map(|order| OrderedFloat(pos.distance2(order.pos)))
                .min();
            (priority, nearest, id)
        });

        let mut network_staffing = BTreeMap::new();
        let load_staffing = |world: &World, network| {
            Self::network_staffing(&map, world, &infos, &electricity, &residences, network)
        };
        let mut donors = None;
        let mut access = HiringAccess::default();
        let mut trades = Vec::new();
        for (priority, id) in vacancies {
            let seller = SoulID::GoodsCompany(id);
            let company = &world.companies[id];
            let workplace = company.comp.building;
            let building = &map.buildings()[workplace];
            let order = &market.sell_orders[&seller];
            let pos = order.pos;
            let mut open = (company.comp.max_workers as usize)
                .saturating_sub(company.workers.0.len())
                .min(order.qty as usize);

            let rate = Self::utility_rate(company, building, priority);
            let capacity = if matches!(priority, HiringPriority::Civic | HiringPriority::Freight) {
                open = open.min(1);
                None
            } else {
                let Some(network) = map.electricity.net_id(workplace) else {
                    continue;
                };
                let capacity = network_staffing
                    .entry(network)
                    .or_insert_with(|| load_staffing(world, network));
                let Some((supply, demand)) = capacity.balance(priority) else {
                    continue;
                };
                if rate <= 0.0 {
                    continue;
                }
                let tolerance = if priority == HiringPriority::Power {
                    0.0
                } else {
                    demand * 1e-6
                };
                let shortage = (demand - supply - tolerance).max(0.0);
                open = open.min((shortage / rate).ceil() as usize);
                Some(capacity)
            };

            let mut hired = 0;
            for _ in 0..open {
                let applicant = market
                    .buy_orders
                    .iter()
                    .filter(|&(&buyer, _)| match buyer {
                        SoulID::Human(id) => {
                            access.reaches(&map, world, resources, id, building)
                        }
                        _ => true,
                    })
                    .min_by_key(|&(buyer, order)| {
                        let time_or_distance = if priority == HiringPriority::Freight {
                            match *buyer {
                                SoulID::Human(id) => world
                                    .humans
                                    .get(id)
                                    .map_or(f32::MAX, |human| human.commute_seconds(&map, pos)),
                                _ => f32::MAX,
                            }
                        } else {
                            pos.distance2(order.pos)
                        };
                        (OrderedFloat(time_or_distance), *buyer)
                    })
                    .map(|(&buyer, _)| buyer);
                let buyer = match applicant {
                    Some(buyer) => {
                        market.buy_orders.remove(&buyer);
                        *market.capital.entry(buyer).or_default() += 1;
                        buyer
                    }
                    None if hourly => {
                        let donors = donors.get_or_insert_with(|| {
                            // Prefer the fullest rosters and preserve at least half of each
                            // employer's staffing capacity, including local delivery drivers.
                            world
                                .companies
                                .iter()
                                .filter_map(|(id, company)| {
                                    if HiringPriority::for_company(company.comp.proto)
                                        != HiringPriority::Standard
                                        || company.workers.0.len()
                                            <= (company.comp.max_workers as usize).div_ceil(2)
                                    {
                                        return None;
                                    }
                                    let building = map
                                        .get(company.comp.building)
                                        .filter(|building| !building.is_orphaned())?;
                                    Some((
                                        Reverse(company.workers.0.len()),
                                        id,
                                        building.door_pos.xy(),
                                    ))
                                })
                                .collect::<Vec<_>>()
                        });
                        // Depots rank transfers by commute. Other employers prefer
                        // fuller rosters, then the donor workplace's distance.
                        let Some((index, worker)) = donors
                            .iter()
                            .enumerate()
                            .filter_map(|(index, &(staffing, id, door))| {
                                let target = (priority == HiringPriority::Freight).then_some(pos);
                                let (commute, worker) = Self::transferable_worker(
                                    world,
                                    &map,
                                    &world.companies[id],
                                    target,
                                    &demo,
                                    |worker| access.reaches(&map, world, resources, worker, building),
                                )?;
                                let key =
                                    (commute, staffing, OrderedFloat(pos.distance2(door)), id);
                                Some((key, (index, worker)))
                            })
                            .min_by_key(|&(key, _)| key)
                            .map(|(_, picked)| picked)
                        else {
                            break;
                        };
                        let (_, donor, _) = donors.swap_remove(index);
                        Self::release_worker(
                            market, world, resources, &map, job, donor, worker, workplace,
                        );
                        SoulID::Human(worker)
                    }
                    None => break,
                };
                trades.push(Self::hire_worker(market, job, seller, buyer));
                hired += 1;
            }
            if let Some(capacity) = capacity {
                capacity.add_supply(priority, hired as f64 * rate);
            }
        }

        // Check for reverse transfers once a day. Keep at least one worker plus
        // a 25% network reserve after the move, so small fluctuations do not
        // trigger transfers back and forth.
        if phase >= TICKS_PER_BUDGET_DAY
            && phase % TICKS_PER_BUDGET_DAY == 2
            && trades.is_empty()
            && market.buy_orders.is_empty()
        {
            let mut recipients = market.sell_orders.iter().filter_map(|(&seller, order)| {
                let SoulID::GoodsCompany(id) = seller else {
                    return None;
                };
                let company = world.companies.get(id)?;
                let workplace = company.comp.building;
                (HiringPriority::for_company(company.comp.proto) == HiringPriority::Standard
                    && company.workers.0.len() < company.comp.max_workers as usize
                    && market
                        .capital(seller)
                        .is_some_and(|capital| capital >= order.qty as i32)
                    && map.is_open_site(workplace)
                    && map
                        .get(workplace)
                        .is_some_and(|building| !building.is_orphaned()))
                .then_some((seller, workplace))
            });
            let transfer = recipients.find_map(|(seller, workplace)| {
                let target = map.get(workplace)?;
                world.companies.iter().find_map(|(id, company)| {
                    let priority = HiringPriority::for_company(company.comp.proto);
                    if company.workers.0.len() <= 1
                        || !matches!(
                            priority,
                            HiringPriority::Power | HiringPriority::Water | HiringPriority::Sewage
                        )
                    {
                        return None;
                    }
                    let building = map.get(company.comp.building)?;
                    let rate = Self::utility_rate(company, building, priority);
                    let network = map.electricity.net_id(building.id)?;
                    let capacity = network_staffing
                        .entry(network)
                        .or_insert_with(|| load_staffing(world, network));
                    let (supply, demand) = capacity.balance(priority)?;
                    if building.is_orphaned() || rate <= 0.0 || supply - rate < 1.25 * demand {
                        return None;
                    }
                    let (_, worker) = Self::transferable_worker(
                        world, &map, company, None, &demo,
                        |worker| access.reaches(&map, world, resources, worker, target),
                    )?;
                    Some((seller, workplace, id, worker))
                })
            });
            if let Some((seller, workplace, donor, worker)) = transfer {
                Self::release_worker(
                    market, world, resources, &map, job, donor, worker, workplace,
                );
                trades.push(Self::hire_worker(
                    market,
                    job,
                    seller,
                    SoulID::Human(worker),
                ));
            }
        }
        trades
    }

    /// The worker a company can give up who would get to `near` soonest, with
    /// their commute in real seconds. A transfer is a new commute; ties go to
    /// the lower ID. A worker the demography retires or marks pending retirement
    /// is not transferable (P10-A); without a demography every worker is.
    fn transferable_worker(
        world: &World,
        map: &Map,
        company: &CompanyEnt,
        near: Option<Vec2>,
        demo: &Demography,
        mut reaches: impl FnMut(HumanID) -> bool,
    ) -> Option<(OrderedFloat<f32>, HumanID)> {
        let mut candidates = company.workers.0.iter().copied().filter_map(|worker| {
            let human = world.humans.get(worker)?;
            let work = human.work.as_ref()?;
            (company.comp.driver != Some(worker)
                && labor::may_dispatch(demo.lives.get(&worker))
                && work.workplace == company.comp.building
                && matches!(work.kind, WorkKind::Worker)
                && reaches(worker))
            .then(|| {
                (
                    OrderedFloat(near.map_or(0.0, |near| human.commute_seconds(map, near))),
                    worker,
                )
            })
        });
        if near.is_some() {
            candidates.min()
        } else {
            candidates.next()
        }
    }

    fn release_worker(
        market: &mut SingleMarket,
        world: &mut World,
        resources: &Resources,
        map: &Map,
        job: ItemID,
        donor: CompanyID,
        worker: HumanID,
        workplace: BuildingID,
    ) {
        let previous =
            Self::remove_worker_from_roster(world, map, job, donor, worker, workplace);
        // P12: the regional address index tracks who works where.
        crate::info_views::fields::regional_address_changed(resources, previous);
        crate::health::set_ambulance_worker(resources, previous, worker, false);
        let capital = market
            .capital
            .entry(SoulID::GoodsCompany(donor))
            .or_default();
        *capital += 1;
        market.sell_orders.insert(
            SoulID::GoodsCompany(donor),
            SellOrder {
                pos: map.buildings()[previous].door_pos.xy(),
                qty: *capital as u32,
                stock: 0,
            },
        );
    }

    fn remove_worker_from_roster(
        world: &mut World,
        map: &Map,
        job: ItemID,
        donor: CompanyID,
        worker: HumanID,
        workplace: BuildingID,
    ) -> BuildingID {
        let company = &mut world.companies[donor];
        let previous = company.comp.building;
        company.workers.0.retain(|&id| id != worker);
        Self::clear_transferred_work(world, map, job, worker, previous, workplace);
        previous
    }

    fn clear_transferred_work(
        world: &mut World,
        map: &Map,
        job: ItemID,
        worker: HumanID,
        previous: BuildingID,
        workplace: BuildingID,
    ) {
        world.edit_human(worker, |human| {
            human.work = None;
            human.household.attended_shift = None;
            human.bought.0.remove(&job);

            let old_dest = Destination::Building(previous);
            let new_dest = Destination::Building(workplace);
            // A worker's commute is a plain GoTo. Household and leisure actions
            // own their own routes, including reservations and carried purchases.
            if matches!(human.decision.kind, HumanDecisionKind::GoTo(dest) if dest == old_dest) {
                human.decision.kind = HumanDecisionKind::GoTo(new_dest);
                human.decision.wait = 0;
                if human.router.target_dest == Some(old_dest)
                    && human.router.trip_purpose == TripPurpose::Work
                {
                    let _ = human.router.go_to_open(&map, new_dest, TripPurpose::Work);
                }
            }
        });
    }

    fn hire_worker(market: &mut SingleMarket, job: ItemID, seller: SoulID, buyer: SoulID) -> Trade {
        let order = market.sell_orders.get_mut(&seller).unwrap();
        order.qty -= 1;
        if order.qty == 0 {
            market.sell_orders.remove(&seller);
        }
        *market.capital.get_mut(&seller).unwrap() -= 1;
        Trade {
            buyer: TradeTarget(buyer),
            seller: TradeTarget(seller),
            qty: 1,
            kind: job,
            money_delta: Money::ZERO,
        }
    }

    fn utility_rate(company: &CompanyEnt, building: &Building, priority: HiringPriority) -> f64 {
        let proto = company.comp.proto.prototype();
        let rate = match priority {
            HiringPriority::Power => {
                (proto.power_production.unwrap_or(Power::ZERO).watts()
                    - proto.power_consumption.unwrap_or(Power::ZERO).watts()) as f64
            }
            HiringPriority::Water => f64::from(proto.water_production.unwrap_or_default()),
            HiringPriority::Sewage => f64::from(proto.sewage_capacity.unwrap_or_default()),
            _ => 0.0,
        };
        let zone = building
            .zone
            .as_ref()
            .map_or(1.0, |zone| f64::from(zone.area) / f64::from(MAX_ZONE_AREA));
        rate * zone / f64::from(proto.n_workers.max(1))
    }

    fn network_staffing(
        map: &Map,
        world: &World,
        infos: &BuildingInfos,
        electricity: &ElectricityFlow,
        residences: &Residences,
        network: ElectricityNetworkID,
    ) -> NetworkStaffing {
        let mut staffing = NetworkStaffing::from_power(electricity, network);
        Self::add_pipe_staffing(
            &mut staffing,
            map,
            world,
            infos,
            residences,
            &map.electricity.networks[&network].buildings,
        );
        staffing
    }

    fn add_pipe_staffing(
        staffing: &mut NetworkStaffing,
        map: &Map,
        world: &World,
        infos: &BuildingInfos,
        residences: &Residences,
        buildings: &BTreeSet<BuildingID>,
    ) {
        // Calculate pipe demand and supply from the same live network.
        for &id in buildings {
            let building = &map.buildings()[id];
            if building.is_orphaned() {
                continue;
            }
            staffing.pipes.water_demand += Self::pipe_demand(building, residences);
            Self::add_pipe_provider(staffing, building, world, infos);
        }
    }

    fn max_pipe_demand() -> f64 {
        prototypes_iter::<ResidencePrototype>()
            .map(|proto| proto.water_consumption)
            .chain(prototypes_iter::<GoodsCompanyPrototype>().map(|proto| proto.water_consumption))
            .map(Self::valid_pipe_demand)
            .fold(0.0, f64::max)
    }

    fn pipe_demand(building: &Building, residences: &Residences) -> f64 {
        let demand = match building.kind {
            BuildingKind::House => residences
                .by_building
                .get(&building.id)
                .and_then(|home| try_prototype(home.prototype))
                .and_then(|proto| proto.water_consumption),
            BuildingKind::GoodsCompany(proto) => {
                try_prototype(proto).and_then(|proto| proto.water_consumption)
            }
            _ => None,
        };
        Self::valid_pipe_demand(demand)
    }

    fn valid_pipe_demand(demand: Option<f32>) -> f64 {
        demand
            .filter(|rate| rate.is_finite() && *rate >= 0.0)
            .map_or(0.0, f64::from)
    }

    fn add_pipe_provider(
        staffing: &mut NetworkStaffing,
        building: &Building,
        world: &World,
        infos: &BuildingInfos,
    ) {
        let Some(SoulID::GoodsCompany(owner)) = infos.owner(building.id) else {
            return;
        };
        let Some(company) = world.companies.get(owner) else {
            return;
        };
        let priority = HiringPriority::for_company(company.comp.proto);
        if matches!(priority, HiringPriority::Water | HiringPriority::Sewage) {
            let rate = Self::utility_rate(company, building, priority);
            staffing.add_supply(priority, rate.max(0.0) * company.workers.0.len() as f64);
        }
    }

    /// Returns a list of buy and sell orders matched together.
    /// A trade updates the buy and sell orders from the market, and the capital of the buyers and sellers.
    /// A trade can only be completed if the seller has enough capital.
    /// Please do not keep the trades around much, it needs to be destroyed by the next time you call this function.
    pub fn make_trades(&mut self, find_external: impl Fn(Vec2) -> Option<SoulID>) -> &[Trade] {
        self.make_trades_filtered(|pos, _| find_external(pos), |_, _| true, false)
    }

    pub(super) fn make_trades_filtered(
        &mut self,
        mut find_external: impl FnMut(Vec2, u32) -> Option<SoulID>,
        mut can_pick_up: impl FnMut(SoulID, SoulID) -> bool,
        skip_jobs: bool,
    ) -> &[Trade] {
        self.refill_shelves();
        self.all_trades.clear();
        let local = household_items();
        let job = ItemID::new("job-opening");

        for (&kind, market) in &mut self.markets {
            if (skip_jobs && kind == job)
                || (market.optout_exttrade && market.buy_orders.is_empty())
            {
                continue;
            }
            // Naive O(n²) alg
            // We don't immediatly apply the trades, because we want to find the nearest-positioned trades
            for (&seller, sorder) in &market.sell_orders {
                let qty_sell = sorder.qty as i32;

                let capital_sell = unwrap_or!(market.capital(seller), continue);
                if qty_sell > capital_sell {
                    continue;
                }
                let priority = (true, HiringPriority::Standard);
                for (&buyer, &border) in &market.buy_orders {
                    if seller == buyer {
                        log::warn!(
                            "{:?} is both selling and buying same commodity: {:?}",
                            seller,
                            kind
                        );
                        continue;
                    }
                    let qty_buy = border.qty as i32;
                    if qty_buy > qty_sell {
                        continue;
                    }
                    if local.contains(&kind) && !can_pick_up(buyer, seller) {
                        continue;
                    }
                    let score = sorder.pos.distance2(border.pos);
                    self.potential.push((
                        Trade {
                            buyer: TradeTarget(buyer),
                            seller: TradeTarget(seller),
                            qty: qty_buy,
                            kind,
                            money_delta: Money::ZERO,
                        },
                        score,
                        priority,
                    ))
                }
            }
            self.potential.sort_unstable_by_key(|(trade, distance, priority)| {
                (
                    *priority,
                    OrderedFloat(*distance),
                    trade.seller,
                    trade.buyer,
                    trade.kind,
                )
            });
            let SingleMarket {
                buy_orders,
                sell_orders,
                capital,
                optout_exttrade,
                ext_value,
                ..
            } = market;

            self.all_trades
                .extend(self.potential.drain(..).filter_map(|(trade, _, _)| {
                    let cap_seller = capital.entry(trade.seller.0).or_default();
                    if *cap_seller < trade.qty {
                        return None;
                    }

                    let Entry::Occupied(border) = buy_orders.entry(trade.buyer.0) else {
                        return None;
                    };

                    let sorderent = sell_orders.entry(trade.seller.0);

                    let mut sorderocc = match sorderent {
                        Entry::Vacant(_) => return None,
                        Entry::Occupied(o) => o,
                    };

                    let sorder = sorderocc.get_mut();

                    if sorder.qty < trade.qty as u32 {
                        return None;
                    }

                    border.remove();
                    sorder.qty -= trade.qty as u32;

                    if sorder.qty == 0 && !(local.contains(&kind) && sorder.stock > 0) {
                        sorderocc.remove();
                    }

                    // Safety: buyer cannot be the same as seller
                    *cap_seller -= trade.qty;
                    *capital.entry(trade.buyer.0).or_default() += trade.qty;

                    Some(trade)
                }));

            // External trading. Imports are physical: open buy orders wait for
            // the cargo book to order them by rail and truck them from a station.
            if !*optout_exttrade {
                // Seller surplus goes to external trading
                for (&seller, order) in sell_orders.iter_mut() {
                    let qty_sell = order.qty as i32 - order.stock as i32;
                    if qty_sell <= 0 {
                        continue;
                    }
                    if capital.get(&seller).copied().unwrap_or_default() < qty_sell {
                        log::warn!("{:?} is selling more than it has: {:?}", &seller, qty_sell);
                        continue;
                    }
                    let Some(ext @ SoulID::FreightStation(_)) =
                        find_external(order.pos, qty_sell as u32)
                    else {
                        continue;
                    };
                    *capital.get_mut(&seller).unwrap() -= qty_sell;
                    order.qty -= qty_sell as u32;

                    self.all_trades.push(Trade {
                        buyer: TradeTarget(ext),
                        seller: TradeTarget(seller),
                        qty: qty_sell,
                        kind,
                        money_delta: *ext_value * qty_sell as i64,
                    });
                }
            }
        }

        for trade in &self.all_trades {
            if local.contains(&trade.kind) {
                self.shelf_refills.insert(trade.seller.0);
            }
            if trade.kind != job {
                if let (Some(by_seller), SoulID::Human(buyer)) =
                    (&mut self.human_buyers, trade.buyer.0)
                {
                    by_seller.entry(trade.seller.0).or_default().insert(buyer);
                }
            }
        }
        &self.all_trades
    }

    /// Reserves a basket from one shelf. Rank useful food and total quantity
    /// before distance, and perform the route preflight in that order.
    pub(crate) fn reserve_basket(
        &mut self,
        shopper: HumanID,
        origin: Vec2,
        radius: f32,
        request: BasketRequest,
        now: u64,
        reachable: impl FnMut(SoulID) -> Option<BuildingID>,
    ) -> Result<(BasketReservation, [u32; 2]), BasketFailure> {
        self.reserve_basket_preferred(shopper, origin, radius, request, now, None, false, reachable)
    }

    pub(crate) fn reserve_basket_preferred(
        &mut self,
        shopper: HumanID,
        origin: Vec2,
        radius: f32,
        request: BasketRequest,
        now: u64,
        preferred: Option<SoulID>,
        at_home: bool,
        mut reachable: impl FnMut(SoulID) -> Option<BuildingID>,
    ) -> Result<(BasketReservation, [u32; 2]), BasketFailure> {
        struct Candidate {
            throttled: bool,
            full_local_basket: bool,
            seller: SoulID,
            pos: Vec2,
            distance: OrderedFloat<f32>,
            food: u32,
            goods: u32,
            missing: [u32; 2],
        }

        let [groceries, retail] = household_items();
        let shelves = self.shelves.get_or_insert_with(|| {
            let mut shelves = ShelfIndex::default();
            for item in [groceries, retail] {
                if let Some(market) = self.markets.get(&item) {
                    for (&seller, order) in &market.sell_orders {
                        shelves.insert(seller, item, order.pos);
                    }
                }
            }
            shelves
        });
        if now != self.reservation_tick {
            self.reservation_tick = now;
            self.reserved_this_tick.clear();
        }
        let available = |item, seller| {
            self.markets.get(&item).and_then(|market| {
                let order = market.sell_order(seller)?;
                let capital = market.capital(seller)?.max(0) as u32;
                Some((order.pos, order.qty.min(capital), order.stock > 0))
            })
        };
        let mut candidates = Vec::new();
        let mut excluded = false;
        for seller in shelves.nearby(origin, radius) {
            if seller == SoulID::Human(shopper) {
                continue;
            }
            let staple = available(groceries, seller);
            let other = available(retail, seller);
            let (staples_in_stock, goods_in_stock) = (
                staple.map_or(0, |(_, qty, _)| qty),
                other.map_or(0, |(_, qty, _)| qty),
            );
            let total_stock = staples_in_stock + goods_in_stock;
            let replenished_shelf =
                staple.is_some_and(|line| line.2) || other.is_some_and(|line| line.2);
            let basket_limit = if replenished_shelf {
                total_stock - total_stock / 4
            } else {
                total_stock
            };
            let reserve_for_goods =
                u32::from(request.goods > 0 && goods_in_stock > 0 && basket_limit >= 2);
            let food = staples_in_stock
                .min(request.staples)
                .min(basket_limit - reserve_for_goods);
            let goods_target = request.fallback.saturating_sub(food).max(request.goods);
            let goods = goods_in_stock.min(goods_target).min(basket_limit - food);
            if food + goods == 0 {
                continue;
            }
            let pos = if food > 0 {
                staple.unwrap().0
            } else {
                other.unwrap().0
            };
            let distance = OrderedFloat(origin.distance2(pos));
            if distance.0 <= radius.powi(2) {
                if request.excluded_seller == Some(seller) {
                    excluded = true;
                    continue;
                }
                candidates.push(Candidate {
                    throttled: self.reserved_this_tick.contains(&seller),
                    // Retail can cover missing groceries after the goods need is met.
                    // Pantry stock can shrink the fallback order below a full fill.
                    full_local_basket: at_home
                        && preferred == Some(seller)
                        && food + goods >= request.staples + request.goods,
                    seller,
                    pos,
                    distance,
                    food,
                    goods,
                    missing: [
                        request.staples.saturating_sub(staples_in_stock),
                        request.goods.saturating_sub(goods_in_stock),
                    ],
                });
            }
        }
        if candidates.is_empty() {
            return Err(if excluded {
                BasketFailure::SellerExcluded
            } else {
                BasketFailure::NoStockInRange
            });
        }
        candidates.sort_unstable_by_key(|candidate| {
            (
                candidate.throttled,
                !candidate.full_local_basket,
                Reverse(candidate.food),
                Reverse(candidate.food + candidate.goods),
                preferred != Some(candidate.seller),
                candidate.distance,
                candidate.seller,
            )
        });
        let Some((candidate, building)) = candidates.into_iter().find_map(|candidate| {
            let building = reachable(candidate.seller)?;
            Some((candidate, building))
        }) else {
            return Err(BasketFailure::NoWalkingRoute);
        };
        if candidate.throttled {
            return Err(BasketFailure::Throttled);
        }

        let seller = candidate.seller;
        let lines: Vec<_> = [(groceries, candidate.food), (retail, candidate.goods)]
            .into_iter()
            .filter(|&(_, units)| units > 0)
            .collect();
        for &(item, units) in &lines {
            let market = self.m(item);
            *market.capital.get_mut(&seller).unwrap() -= units as i32;
            let order = market.sell_orders.get_mut(&seller).unwrap();
            order.qty -= units;
            if order.qty == 0 && order.stock == 0 {
                market.sell_orders.remove(&seller);
            }
            *self.reserved_stock.entry((seller, item)).or_default() += units;
        }
        // Allow one basket per seller per tick. Rounded whole units set aside
        // a quarter of a replenished shelf for later decisions.
        self.reserved_this_tick.insert(seller);
        Ok((
            BasketReservation {
                id: BasketId(common::hash_u64((shopper, now))),
                shopper,
                seller,
                building,
                expires: now + BASKET_TRAVEL_LIMIT,
                lines,
                shelf_pos: candidate.pos,
            },
            candidate.missing,
        ))
    }

    pub(crate) fn finish_basket(&mut self, basket: &BasketReservation) {
        for &(item, units) in &basket.lines {
            if let Entry::Occupied(mut reserved) = self.reserved_stock.entry((basket.seller, item))
            {
                *reserved.get_mut() -= units;
                if *reserved.get() == 0 {
                    reserved.remove();
                }
            }
        }
        self.shelf_refills.insert(basket.seller);
    }

    pub(crate) fn release_basket(&mut self, basket: BasketReservation, refund: bool) {
        self.finish_basket(&basket);
        for (item, units) in basket.lines {
            if refund {
                self.produce(basket.seller, item, units as i32);
                let (qty, stock) = self
                    .m(item)
                    .sell_order(basket.seller)
                    .map_or((0, 0), |order| (order.qty, order.stock));
                self.sell(basket.seller, basket.shelf_pos, item, qty + units, stock);
            } else {
                *self.seller_losses.entry(item).or_default() += u64::from(units);
            }
        }
    }

    /// Units written off by sellers, per item: shelf overflow and removed shelves,
    /// uncollected pickups, freight cancelled after its source was removed, and
    /// the recipe and storage stock of every removed company. Industrial items
    /// therefore include stock lost to demolition and growth churn, not only
    /// freight losses.
    pub fn seller_losses(&self) -> &BTreeMap<ItemID, u64> {
        &self.seller_losses
    }

    pub fn basket_failures(&self) -> &BTreeMap<BasketFailure, u64> {
        &self.basket_failures
    }

    pub(crate) fn record_basket_failure(&mut self, reason: BasketFailure) {
        *self.basket_failures.entry(reason).or_default() += 1;
    }

    pub(crate) fn record_household_losses(
        &mut self,
        lines: impl IntoIterator<Item = (ItemID, u32)>,
    ) {
        for (item, units) in lines {
            *self.household_losses.entry(item).or_default() += u64::from(units);
        }
    }

    pub fn household_losses(&self) -> &BTreeMap<ItemID, u64> {
        &self.household_losses
    }

    /// Reverses the stock transfer for a local pickup that was never collected.
    /// Stock from a removed seller is discarded along with its other inventory.
    pub(crate) fn cancel_retail_purchase(&mut self, trade: Trade, seller_pos: Option<Vec2>) {
        debug_assert_eq!(trade.money_delta, Money::ZERO);
        self.produce(trade.buyer.0, trade.kind, -trade.qty);
        if let Some(pos) = seller_pos {
            self.produce(trade.seller.0, trade.kind, trade.qty);
            let (qty, stock) = self
                .m(trade.kind)
                .sell_order(trade.seller.0)
                .map_or((0, 0), |order| (order.qty, order.stock));
            self.sell(
                trade.seller.0,
                pos,
                trade.kind,
                qty + trade.qty as u32,
                stock,
            );
        }
    }

    pub fn inner(&self) -> &BTreeMap<ItemID, SingleMarket> {
        &self.markets
    }
}

fn calculate_prices(price_multiplier: f32) -> BTreeMap<ItemID, Money> {
    use std::collections::BTreeSet;

    let mut item_graph: BTreeMap<ItemID, Vec<GoodsCompanyID>> = BTreeMap::new();
    for company in GoodsCompanyPrototype::iter() {
        let Some(ref recipe) = company.recipe else {
            continue;
        };
        for item in &recipe.production {
            item_graph.entry(item.id).or_default().push(company.id);
        }
    }

    fn calculate_price_inner(
        item_graph: &BTreeMap<ItemID, Vec<GoodsCompanyID>>,
        id: ItemID,
        cached_prices: &mut BTreeMap<ItemID, Money>,
        visiting: &mut BTreeSet<ItemID>,
        path_dependent: &mut bool,
        price_multiplier: f32,
    ) -> Option<Money> {
        if let Some(&price) = cached_prices.get(&id) {
            return Some(price);
        }
        let Some(companies) = item_graph.get(&id) else {
            return Some(Money::ZERO);
        };
        if !visiting.insert(id) {
            *path_dependent = true;
            return None;
        }

        let mut encountered_cycle = false;
        let mut minprice = None;
        'company: for &comp in companies {
            let company = &comp.prototype();
            let mut price_consumption = Money::ZERO;
            let Some(ref recipe) = company.recipe else {
                continue;
            };
            for recipe_item in &recipe.consumption {
                let Some(price) = calculate_price_inner(
                    item_graph,
                    recipe_item.id,
                    cached_prices,
                    visiting,
                    &mut encountered_cycle,
                    price_multiplier,
                ) else {
                    continue 'company;
                };
                price_consumption += price * recipe_item.amount as i64;
            }
            let qty = recipe
                .production
                .iter()
                .find_map(|x| (x.id == id).then_some(x.amount))
                .unwrap_or(0) as i64;

            let price_workers = recipe.duration.minutes()
                * company.n_workers as f64
                * WORKER_CONSUMPTION_PER_MINUTE;

            let newprice = (price_consumption
                + Money::new_inner((price_workers.inner() as f32 * price_multiplier) as i64))
                / qty;

            minprice = minprice.map(|x: Money| x.min(newprice)).or(Some(newprice));
        }

        visiting.remove(&id);
        if encountered_cycle {
            // Another root may make a different subset of these recipes usable.
            *path_dependent = true;
        } else if let Some(price) = minprice {
            cached_prices.insert(id, price);
        }
        minprice
    }

    let mut prices = BTreeMap::new();
    let mut cached_prices = BTreeMap::new();
    let mut visiting = BTreeSet::new();
    for item in ItemPrototype::iter() {
        let price = calculate_price_inner(
            &item_graph,
            item.id,
            &mut cached_prices,
            &mut visiting,
            &mut false,
            price_multiplier,
        );
        prices.insert(item.id, price.unwrap_or(Money::ZERO));
    }

    prices
}

#[cfg(test)]
mod tests {
    use geom::{vec2, Vec2};
    use prototypes::test_prototypes;
    use prototypes::ItemID;

    use crate::economy::WORKER_CONSUMPTION_PER_MINUTE;
    use crate::tests::in_prototype_fixture_process;
    use crate::world::CompanyID;
    use crate::{FreightStationID, SoulID};

    use super::Market;

    fn mk_ent(id: u64) -> CompanyID {
        CompanyID::from(slotmapd::KeyData::from_ffi(id))
    }

    fn applicants() -> (crate::tests::TestCtx, Vec<crate::world::HumanID>) {
        use crate::map::Density;
        use crate::souls::human::spawn_human;
        use crate::souls::residence::{Residence, Residences};
        use geom::vec3;
        use prototypes::ResidencePrototypeID;

        let mut ctx = crate::tests::TestCtx::new_fast();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(500.0, 100.0, 0.0)]);
        let house = ctx.build_house_near(vec2(150.0, 125.0));
        ctx.g.write::<Residences>().by_building.insert(
            house,
            Residence {
                prototype: ResidencePrototypeID::new("residence-low-l1"),
                density: Density::Low,
                level: 1,
                capacity: 6,
            },
        );
        let humans = (0..4)
            .map(|_| spawn_human(&mut ctx.g, house).unwrap())
            .collect();
        ctx.g.world.reconcile_derived("test");
        (ctx, humans)
    }

    fn prepare_jobs(ctx: &mut crate::tests::TestCtx) {
        let job = ItemID::new("job-opening");
        let (world, resources) = ctx.g.world_res();
        let mut market = resources.write::<Market>();
        market.prepare_legacy_job_matches(world, resources, job, prototypes::Tick(1));
    }

    fn applies(ctx: &crate::tests::TestCtx, human: crate::world::HumanID) -> bool {
        ctx.g.read::<Market>().inner()[&ItemID::new("job-opening")]
            .buy_order(SoulID::Human(human))
            .is_some()
    }

    #[test]
    fn scale_s2b_applicants_are_probed_only_when_one_could_have_changed() {
        use crate::economy::{JobRosters, Trade, TradeTarget};
        use crate::souls::desire::{Work, WorkKind};

        let (mut ctx, h) = applicants();
        let job = ItemID::new("job-opening");
        let probes = |ctx: &crate::tests::TestCtx| ctx.g.read::<JobRosters>().probes;
        assert!(h.iter().all(|&id| applies(&ctx, id)));
        prepare_jobs(&mut ctx);
        let first = probes(&ctx);
        assert!(first > 0);

        // Nothing about the applicants changed: nothing is probed.
        prepare_jobs(&mut ctx);
        ctx.g.world.edit_human(h[3], |human| human.trans.pos.x += 1.0);
        prepare_jobs(&mut ctx);
        assert_eq!(probes(&ctx), first);

        // One gains Work: it leaves the applicants on that very pass.
        let building = ctx.g.world.humans[h[0]].home.house;
        ctx.g.world.edit_human(h[0], |human| {
            human.work = Some(Work::new(building, WorkKind::Worker, 0.0))
        });
        prepare_jobs(&mut ctx);
        assert!(!applies(&ctx, h[0]));
        assert!(h[1..].iter().all(|&id| applies(&ctx, id)));

        // One gets a pending hire.
        let trade = Trade {
            buyer: TradeTarget(SoulID::Human(h[1])),
            seller: TradeTarget(SoulID::Human(h[2])),
            qty: 1,
            kind: job,
            money_delta: prototypes::Money::ZERO,
        };
        ctx.g.world.edit_human(h[1], |human| {
            human.bought.0.entry(job).or_default().push(trade)
        });
        prepare_jobs(&mut ctx);
        assert!(!applies(&ctx, h[1]));
        assert!(applies(&ctx, h[2]) && applies(&ctx, h[3]));

        // One leaves the world.
        <crate::world::HumanEnt as crate::world::Entity>::remove(&mut ctx.g.world, h[2]).unwrap();
        prepare_jobs(&mut ctx);
        assert!(!applies(&ctx, h[2]));
        assert!(applies(&ctx, h[3]));

        // And with nothing left to change, nothing is probed again.
        prepare_jobs(&mut ctx);
        let settled = probes(&ctx);
        prepare_jobs(&mut ctx);
        prepare_jobs(&mut ctx);
        assert_eq!(probes(&ctx), settled);
    }

    #[test]
    fn p10_jobs_pipe_production_after_roster_changes_matches_rebuild() {
        use super::PipeProduction;

        let large_provider = (1_u64 << 54) as f64;
        let mut live = PipeProduction::default();
        live.adjust(large_provider, true);
        live.adjust(1.0, true);
        live.adjust(large_provider, false);

        let mut rebuilt = PipeProduction::default();
        rebuilt.adjust(1.0, true);
        assert_eq!(live.total().to_bits(), rebuilt.total().to_bits());
    }

    #[test]
    fn p10_jobs_professional_opening_refuses_lower_qualified_applicant() {
        use super::{ApplicantPools, JobMatchWork, JobTier};
        let mut pools = ApplicantPools::default();
        for (index, tier) in JobTier::ASCENDING.into_iter().take(2).enumerate() {
            let human = crate::HumanID::from(slotmapd::KeyData::from_ffi(1 + index as u64));
            pools.insert(human, tier, Vec2::ZERO);
        }
        let mut work = JobMatchWork {
            scan_budget: 2,
            ..Default::default()
        };
        assert_eq!(
            pools.nearest(JobTier::Professional, Vec2::ZERO, &mut work, |_, _| {
                panic!("incompatible pool was inspected")
            }),
            Ok(None)
        );
        assert_eq!(work.inspections, 0);
    }

    #[test]
    fn p10_jobs_compatible_applicant_surge_stays_within_the_scan_budget() {
        use super::{ApplicantPools, JobMatchWork, JobTier};
        let mut pools = ApplicantPools::default();
        let size = 1024;
        let mut worker = crate::HumanID::default();
        for index in 1..=size {
            let id = crate::HumanID::from(slotmapd::KeyData::from_ffi(index));
            pools.insert(id, JobTier::Skilled, Vec2::ZERO);
            if index == 1 {
                worker = id;
            }
        }
        let mut work = JobMatchWork {
            scan_budget: 4,
            ..Default::default()
        };
        assert_eq!(
            pools.nearest(JobTier::Skilled, Vec2::ZERO, &mut work, |_, _| Some(
                Vec2::ZERO
            )),
            Ok(Some(worker))
        );
        pools.remove(worker);
        assert_eq!(
            pools.nearest(JobTier::Skilled, Vec2::ZERO, &mut work, |_, _| Some(
                Vec2::ZERO
            )),
            Ok(Some(crate::HumanID::from(slotmapd::KeyData::from_ffi(2))))
        );
        assert_eq!(work.applicant_inspections, work.scan_budget);
    }

    #[test]
    fn econ_food_loaded_shop_refills_to_current_limits_with_a_reserved_basket() {
        use super::BasketRequest;
        use crate::economy::balance::shelf_delivery_item;
        use crate::map::BuildingKind;
        use crate::souls::{add_souls_to_empty_buildings, growth::on_growable_placed};
        use crate::tests::TestCtx;
        use common::saveload::{Bincode, Encoder};
        use geom::OBB;
        use prototypes::GoodsCompanyID;

        let mut test = TestCtx::new_fast();
        let proto = GoodsCompanyID::new("commercial-l1").prototype();
        let kind = BuildingKind::GoodsCompany(proto.id);
        let pos = vec2(240.0, 200.0);
        let building = test
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(pos, Vec2::X, 20.0, 20.0),
                kind,
                proto.bgen,
                None,
                None,
            )
            .unwrap();
        on_growable_placed(&test.g, building, kind);
        add_souls_to_empty_buildings(&mut test.g);
        let seller = test
            .g
            .read::<crate::map_dynamic::BuildingInfos>()
            .owner(building)
            .unwrap();
        let groceries = ItemID::new("groceries");
        let delivery = shelf_delivery_item();
        let mut market = test.g.write::<Market>();
        market.produce(seller, groceries, 36);
        market.sell(seller, pos, groceries, 36, 36);
        market.produce(seller, delivery, 200);
        market.sell(seller, pos, delivery, 200, 12);
        let (basket, _) = market
            .reserve_basket(
                crate::HumanID::default(),
                pos,
                50.0,
                BasketRequest {
                    staples: 4,
                    ..Default::default()
                },
                1,
                |_| Some(building),
            )
            .unwrap();
        market.shelf_refills.insert(seller);
        *market = Bincode::decode(&Bincode::encode(&*market).unwrap()).unwrap();
        drop(market);
        let (world, resources) = test.g.world_res();
        crate::souls::goods_company::company_system(world, resources);
        assert_eq!(
            resources.read::<Market>().inner()[&groceries]
                .sell_order(seller)
                .unwrap()
                .stock,
            432,
            "the shelf limit must be current before the first production batch"
        );
        crate::economy::market_update(world, resources);
        let mut market = resources.write::<Market>();
        let order = market.inner()[&groceries].sell_order(seller).unwrap();
        assert_eq!((order.qty, order.stock), (428, 432));
        assert_eq!(market.reserved_stock[&(seller, groceries)], 4);
        market.release_basket(basket, true);
        assert_eq!(market.capital(seller, groceries), 432);
        assert!(!market.reserved_stock.contains_key(&(seller, groceries)));
    }

    #[test]
    fn test_match_orders() {
        if !in_prototype_fixture_process(module_path!(), "test_match_orders") {
            return;
        }
        let seller = SoulID::GoodsCompany(mk_ent((1 << 32) | 1));
        let seller_far = SoulID::GoodsCompany(mk_ent((1 << 32) | 2));
        let buyer = SoulID::GoodsCompany(mk_ent((1 << 32) | 3));
        let freight = SoulID::FreightStation(FreightStationID::from(slotmapd::KeyData::from_ffi(
            (1 << 32) | 4,
        )));

        test_prototypes(
            r#"
        data:extend {
          {
            type = "item",
            name = "cereal",
            label = "Cereal"
          },
          {
            type = "item",
            name = "wheat",
            label = "Wheat",
          }
        }
        "#,
        );

        let mut m = Market::default();

        let cereal = ItemID::new("cereal");

        m.produce(seller, cereal, 3);
        m.produce(seller_far, cereal, 3);

        m.buy(buyer, Vec2::ZERO, cereal, 2);
        m.sell(seller, Vec2::X, cereal, 3, 5);
        m.sell(seller_far, vec2(10.0, 10.0), cereal, 3, 5);

        let trades = m.make_trades(|_| Some(freight));

        assert_eq!(trades.len(), 1);
        let t0 = trades[0];
        assert_eq!(t0.seller.0, seller);
        assert_eq!(t0.buyer.0, buyer);
        assert_eq!(t0.qty, 2);
    }

    #[test]
    fn calculate_prices() {
        if !in_prototype_fixture_process(module_path!(), "calculate_prices") {
            return;
        }
        test_prototypes(
            r#"
        data:extend {
          {
            type = "item",
            name = "cereal",
            label = "Cereal"
          },
          {
            type = "item",
            name = "wheat",
            label = "Wheat",
          }
        }
        
        data:extend {{
            type = "goods-company",
            name = "cereal-farm",
            label = "Cereal farm",
            kind = "factory",
            bgen = "farm",
            recipe = {
                production = {
                    {"cereal", 3}
                },
                consumption = {},
                duration = "3m",
                storage_multiplier = 5,
            },
            n_trucks = 1,
            n_workers = 2,
            size = 0.0,
            asset = "no.jpg",
            price = 0,
        },
        {
            type = "goods-company",
            name = "wheat-factory",
            label = "Wheat factory",
            kind = "factory",
            bgen = "farm",
            recipe = {
                production = {
                    {"wheat", 2}
                },
                consumption = {
                    {"cereal", 2}
                },
                duration = "10m",
                storage_multiplier = 5,
            },
            n_trucks = 1,
            n_workers = 5,
            size = 0.0,
            asset = "no.jpg",
            price = 0,
        }}
        "#,
        );

        let cereal = ItemID::new("cereal");
        let wheat = ItemID::new("wheat");

        let prices = super::calculate_prices(1.0);

        assert_eq!(prices.len(), 2);
        let price_cereal = 2 * WORKER_CONSUMPTION_PER_MINUTE;
        assert_eq!(prices[&cereal], price_cereal);
        assert_eq!(
            prices[&wheat],
            (price_cereal * 2 + 5 * WORKER_CONSUMPTION_PER_MINUTE * 10) / 2
        );
    }

    #[test]
    fn p1c_price_graph_cycles() {
        if !in_prototype_fixture_process(module_path!(), "p1c_price_graph_cycles") {
            return;
        }
        test_prototypes(
            r#"
            local function item(name)
                return { type = "item", name = name, label = name }
            end
            local function company(name, output, inputs)
                return {
                    type = "goods-company", name = name, label = name,
                    kind = "factory", bgen = "farm", n_trucks = 1, n_workers = 1,
                    size = 1, asset = "no.jpg", price = 0,
                    recipe = {
                        production = {{output, 1}}, consumption = inputs,
                        duration = "1m", storage_multiplier = 1,
                    },
                }
            end
            data:extend {
                item("a"), item("b"), item("closed"),
                company("make-a", "a", {}),
                company("recycle-a", "a", {{"b", 1}}),
                company("make-b", "b", {{"a", 1}}),
                company("self-cycle", "closed", {{"closed", 1}}),
            }
            "#,
        );

        let prices = super::calculate_prices(1.0);
        assert_eq!(prices[&ItemID::new("a")], WORKER_CONSUMPTION_PER_MINUTE);
        assert_eq!(prices[&ItemID::new("b")], WORKER_CONSUMPTION_PER_MINUTE * 2);
        assert_eq!(prices[&ItemID::new("closed")], prototypes::Money::ZERO);
    }
}

#[cfg(test)]
mod routing_fix {
    use super::*;
    use crate::map::{ProjectFilter, ProjectKind};
    use crate::map_dynamic::{Router, Transit};
    use crate::souls::desire::Work;
    use crate::souls::goods_company::GoodsCompanyState;
    use crate::souls::human::spawn_human;
    use crate::tests::TestCtx;
    use crate::Simulation;
    use common::saveload::{Bincode, Encoder};
    use geom::{vec2, vec3, Transform, OBB};
    use prototypes::GameTime;

    fn streets(capacity: u32) -> (TestCtx, BuildingID) {
        let ctx = TestCtx::new();
        for y in [100., 300.] {
            ctx.build_roads(&[vec3(100., y, 0.), vec3(980., y, 0.)]);
        }
        let house = ctx.build_house_near(vec2(155., 125.));
        ctx.g
            .write::<Residences>()
            .by_building
            .get_mut(&house)
            .unwrap()
            .capacity = capacity;
        (ctx, house)
    }

    fn resident(sim: &mut Simulation, house: BuildingID) -> HumanID {
        let id = spawn_human(sim, house).unwrap();
        sim.world.edit_human(id, |h| h.router = Router::new(None));
        sim.write::<Demography>().lives.get_mut(&id).unwrap().edu = EduLevel::Primary;
        labor::on_education_changed(&sim.resources, id, EduLevel::Primary);
        id
    }

    fn firm(sim: &mut Simulation, name: &str, y: f32, max_workers: u32) -> CompanyID {
        let x = if name == "office-l1" { 330. } else { 230. };
        firm_at(sim, name, vec2(x, y), max_workers)
    }

    fn firm_at(sim: &mut Simulation, name: &str, at: Vec2, max_workers: u32) -> CompanyID {
        let (x, y) = (at.x, at.y);
        let proto = GoodsCompanyID::new(name).prototype();
        let ProjectKind::Road(road) = sim
            .map()
            .project(vec3(x, y, 0.), 2., ProjectFilter::ROAD)
            .kind
        else {
            panic!()
        };
        let building = sim
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(x, y - 40.), Vec2::X, 20., 20.),
                BuildingKind::GoodsCompany(proto.id),
                proto.bgen,
                None,
                Some(road),
            )
            .unwrap();
        let company = sim.world.insert(CompanyEnt {
            trans: Transform::new(Vec3::ZERO),
            comp: GoodsCompanyState {
                proto: proto.id,
                building,
                max_workers,
                progress: 0.,
                driver: None,
                trucks: vec![],
            },
            workers: Default::default(),
            sold: Default::default(),
            bought: Default::default(),
        });
        let mut infos = sim.write::<BuildingInfos>();
        infos.insert(building);
        infos.set_owner(building, SoulID::GoodsCompany(company));
        company
    }

    fn update(sim: &mut Simulation) {
        assert!(sim.read::<JobTiers>().indexed);
        let (world, res) = sim.world_res();
        crate::economy::market_update(world, res);
    }

    fn compare(sim: &mut Simulation, run: impl Fn(&mut Simulation)) {
        crate::tests::reseat(sim);
        compare_pending(sim, run);
    }

    fn compare_pending(sim: &mut Simulation, run: impl Fn(&mut Simulation)) {
        let mut copy: Simulation = Bincode::decode(&Bincode::encode(sim).unwrap()).unwrap();
        run(sim);
        run(&mut copy);
        assert_eq!(sim.hashes(), copy.hashes());
    }

    #[test]
    fn isolated_clinic_leaves_applicants_for_other_employers() {
        for count in [1, 25] {
            let (mut ctx, house) = streets(count);
            let sim = &mut ctx.g;
            for _ in 0..count {
                resident(sim, house);
            }
            let clinic = firm(sim, "clinic", 300., 1);
            let shop = firm(sim, "commercial-l1", 100., 1);
            crate::tests::reseat(sim);
            update(sim);
            compare_pending(sim, |sim| {
                for _ in 0..32 {
                    if !sim.world.companies[shop].workers.0.is_empty() {
                        break;
                    }
                    update(sim);
                }
                assert!(sim.world.companies[clinic].workers.0.is_empty());
                assert_eq!(sim.world.companies[shop].workers.0.len(), 1);
            });
        }
    }

    #[test]
    fn unreachable_skilled_opening_cannot_rewind_the_basic_window() {
        let (mut ctx, house) = streets(1);
        let sim = &mut ctx.g;
        let worker = resident(sim, house);
        sim.write::<Demography>().lives.get_mut(&worker).unwrap().edu = EduLevel::Secondary;
        labor::on_education_changed(&sim.resources, worker, EduLevel::Secondary);
        let office = firm(sim, "office-l1", 300., 1);
        let isolated = firm(sim, "commercial-l1", 300., 1);
        let reachable = firm(sim, "commercial-l1", 100., 1);
        compare(sim, |sim| {
            for _ in 0..8 {
                update(sim);
            }
            assert!(sim.world.companies[office].workers.0.is_empty());
            assert!(sim.world.companies[isolated].workers.0.is_empty());
            assert_eq!(sim.world.companies[reachable].workers.0, [worker]);
        });
    }

    fn graduates(sim: &mut Simulation, house: BuildingID, count: u32) {
        for _ in 0..count {
            let id = resident(sim, house);
            sim.write::<Demography>().lives.get_mut(&id).unwrap().edu = EduLevel::Tertiary;
            labor::on_education_changed(&sim.resources, id, EduLevel::Tertiary);
        }
    }

    #[test]
    fn unfillable_searches_longer_than_a_pass_leave_basic_jobs_open_to_applicants() {
        let (mut ctx, house) = streets(25);
        let sim = &mut ctx.g;
        graduates(sim, house, 25);
        // Each office search checks every graduate over several passes, and
        // sixteen offices leave room for a second one in the same window.
        let offices: Vec<_> = (0..16)
            .map(|i| firm_at(sim, "office-l1", vec2(200. + 40. * i as f32, 300.), 2))
            .collect();
        let shop = firm(sim, "commercial-l1", 100., 1);
        compare(sim, |sim| {
            for _ in 0..128 {
                update(sim);
            }
            for &office in &offices {
                assert!(sim.world.companies[office].workers.0.is_empty());
            }
            assert_eq!(sim.world.companies[shop].workers.0.len(), 1);
        });
    }

    #[test]
    fn unfillable_basic_searches_leave_a_later_graduate_job_open_to_applicants() {
        let (mut ctx, house) = streets(25);
        let sim = &mut ctx.g;
        graduates(sim, house, 25);
        for i in 0..16 {
            firm_at(sim, "commercial-l1", vec2(200. + 40. * i as f32, 300.), 1);
        }
        crate::tests::reseat(sim);
        for _ in 0..8 {
            update(sim);
        }
        let office = firm(sim, "office-l1", 100., 1);
        assert!(jobtiers::on_slots_changed(sim, office, 1));
        compare_pending(sim, |sim| {
            let search = sim.read::<JobTiers>().continuation.as_ref().unwrap().applicant;
            assert_eq!(search.unwrap().minimum, JobTier::Basic);
            for _ in 0..128 {
                update(sim);
            }
            assert_eq!(sim.world.companies[office].workers.0.len(), 1);
        });
    }

    fn transfer_check(reverse: bool) {
        let (mut ctx, house) = streets(2);
        let sim = &mut ctx.g;
        let (from, to, interval) = if reverse {
            ("coal-power-plant", "commercial-l1", TICKS_PER_BUDGET_DAY)
        } else {
            ("commercial-l1", "clinic", TICKS_PER_HOUR)
        };
        let donor = firm(sim, from, 100., 2);
        let target = firm(sim, to, 300., 1);
        let workplace = sim.world.companies[donor].comp.building;
        for _ in 0..2 {
            let worker = resident(sim, house);
            labor::withdraw_application(&sim.resources, worker);
            sim.world.companies[donor].workers.0.push(worker);
            sim.world.edit_human(worker, |h| {
                h.work = Some(Work::new(workplace, WorkKind::Worker, 0.))
            });
        }
        compare(sim, |sim| {
            let (world, res) = sim.world_res();
            crate::map_dynamic::electricity_flow_system(world, res);
            for hour in 1..=3 {
                sim.write::<GameTime>().tick.0 = crate::INITIAL_TICK + hour * interval + 1;
                update(sim);
            }
            assert!(sim.world.companies[target].workers.0.is_empty());
            assert_eq!(sim.world.companies[donor].workers.0.len(), 2);
        });
    }

    #[test]
    fn hourly_keeps_worker_when_destination_is_isolated() {
        transfer_check(false);
    }

    #[test]
    fn reverse_keeps_worker_when_destination_is_isolated() {
        transfer_check(true);
    }

    fn bus(ctx: &mut TestCtx, endpoints: [Vec3; 2]) {
        use crate::map_dynamic::BusRun;
        use crate::transportation::{spawn_driving_vehicle, VehicleKind};
        use crate::world_command::WorldCommand;
        let mut stops = vec![];
        for point in endpoints {
            let (pos, _, dir) = {
                let map = ctx.g.map();
                let lane = map.nearest_lane(point, LaneKind::Driving, None).unwrap();
                map.lanes()[lane].points.project_segment_dir(point)
            };
            ctx.apply(&[WorldCommand::TransitAddStop { pos, dir: dir.xy() }]);
            let transit = ctx.g.read::<Transit>();
            stops.push(transit.stops.keys().find(|id| !stops.contains(id)).unwrap());
        }
        let first = ctx.g.read::<Transit>().stops[stops[0]].clone();
        ctx.apply(&[WorldCommand::TransitCreateLine { stops }]);
        let id = spawn_driving_vehicle(
            &mut ctx.g,
            VehicleKind::Bus,
            Transform {
                pos: first.berth,
                dir: first.dir.z0(),
            },
        )
        .unwrap();
        let mut transit = ctx.g.write::<Transit>();
        let line = transit.lines.keys().next().unwrap();
        transit.lines[line].target_vehicles = 1;
        transit.runs.insert(
            id,
            BusRun {
                line,
                next_stop_idx: 0,
                dwell_until: None,
                leg_started: Tick(0),
                failures: 0,
            },
        );
        assert!(transit.headway(line).is_some());
    }

    fn bus_city(board: f32, alight: f32) -> (TestCtx, HumanID, BuildingID, CompanyID) {
        let (mut ctx, house) = streets(2);
        {
            let mut m = ctx.g.map_mut();
            let a = m.project(vec3(500., 100., 0.), 0., ProjectFilter::ALL);
            let b = m.project(vec3(500., 300., 0.), 0., ProjectFilter::ALL);
            m.make_connection(
                a,
                b,
                None,
                &crate::map::LanePatternBuilder::new()
                    .sidewalks(false)
                    .build(),
            );
        }
        let worker = resident(&mut ctx.g, house);
        let shop = firm(&mut ctx.g, "commercial-l1", 300., 2);
        let origin = ctx.g.map().get(house).unwrap().door_pos;
        let dest = ctx
            .g
            .map()
            .get(ctx.g.world.companies[shop].comp.building)
            .unwrap()
            .door_pos;
        bus(
            &mut ctx,
            [origin + Vec3::X * board, dest + Vec3::X * alight],
        );
        {
            let t = ctx.g.read::<Transit>();
            let stops = &t.lines.values().next().unwrap().stops;
            for (stop, p, d) in [(stops[0], origin, board), (stops[1], dest, alight)] {
                assert_eq!(t.stops[stop].walk_pos.distance(p) <= 600., d <= 600.);
            }
        }
        (ctx, worker, house, shop)
    }

    #[test]
    fn both_commute_stops_must_be_in_range() {
        for (board, alight, expected) in
            [(595., 595., true), (605., 595., false), (595., 605., false)]
        {
            let (mut ctx, worker, _, shop) = bus_city(board, alight);
            compare(&mut ctx.g, |sim| {
                update(sim);
                assert_eq!(
                    sim.world.companies[shop].workers.0.contains(&worker),
                    expected,
                    "{board} {alight}"
                );
            });
        }
    }

    #[test]
    fn retail_credit_requires_a_walkable_initial_basket() {
        for access in [595., 605.] {
            let (mut ctx, worker, house, shop) = bus_city(access, access);
            labor::withdraw_application(&ctx.g.resources, worker);
            ctx.g.world.companies[shop].workers.0.push(worker);
            compare(&mut ctx.g, |sim| {
                let d = crate::diagnostics::building_diagnostics(sim, house).unwrap();
                assert_eq!(d.retail_access, Some(false));
            });
        }
    }

    #[test]
    #[ignore = "manual 100k hiring and routing measurement"]
    fn cost_100k() {
        use crate::map_dynamic::{routing_changed_system, Destination};
        use std::time::Instant;

        let (mut ctx, house) = streets(100_000);
        let sim = &mut ctx.g;
        let clinic = firm(sim, "clinic", 300., 1);
        let site = sim.world.companies[clinic].comp.building;
        let mut active = Vec::new();
        for i in 0..100_000 {
            let id = spawn_human(sim, house).unwrap();
            if i < 1024 {
                active.push(id);
            }
        }
        crate::tests::reseat(sim);
        assert_eq!(sim.world.humans.len(), 100_000);
        assert_eq!(
            sim.read::<Market>().inner()[&ItemID::new("job-opening")]
                .buy_orders
                .len(),
            100_000
        );
        for pass in 0..6 {
            let start = Instant::now();
            update(sim);
            let hire = start.elapsed();
            let n = sim.read::<JobMatchWork>().applicant_inspections;
            for &id in &active {
                sim.world.edit_human(id, |h| {
                    h.router.reset_dest();
                    h.router.go_to(Destination::Building(site));
                });
            }
            let (world, res) = sim.world_res();
            let start = Instant::now();
            routing_changed_system(world, res);
            eprintln!(
                "100k pass={pass} market={hire:?} scans={n} plan1024={:?}",
                start.elapsed()
            );
        }
    }
}
