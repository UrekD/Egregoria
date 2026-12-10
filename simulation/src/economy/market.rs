use std::cmp::Reverse;
use std::collections::btree_map::Entry;
use std::collections::{BTreeMap, BTreeSet};

use ordered_float::OrderedFloat;
use serde::{Deserialize, Serialize};

use geom::{Circle, Intersect, Vec2, Vec3, AABB};
use prototypes::{
    prototypes_iter, try_prototype, GoodsCompanyID, GoodsCompanyPrototype, ItemPrototype, Money,
    Power, ServiceID, ServiceKind, Tick, TICKS_PER_HOUR,
};

use crate::economy::balance::{periodic_tick, shelf_delivery_item, shelf_delivery_units};
use crate::economy::{walking_component, DoorComponent, JobRosters, Stamped, WalkingComponents};
use crate::economy::{
    Budget, ItemID, TripPurpose, TICKS_PER_BUDGET_DAY, WORKER_CONSUMPTION_PER_MINUTE,
};
use crate::map::{
    Building, BuildingID, BuildingKind, ElectricityNetworkID, LaneID, LaneKind, Map, Road,
    MAX_ZONE_AREA,
};
use crate::map_dynamic::{BuildingInfos, Destination, ElectricityFlow, UtilityTotals};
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

#[derive(Serialize, Deserialize)]
pub struct SingleMarket {
    // todo: change i32 to Quantity
    capital: BTreeMap<SoulID, i32>,
    buy_orders: Stamped<BTreeMap<SoulID, BuyOrder>>,
    sell_orders: BTreeMap<SoulID, SellOrder>,
    pub ext_value: Money,
    optout_exttrade: bool,
}

impl SingleMarket {
    pub fn new(ext_value: Money, optout_exttrade: bool) -> Self {
        Self {
            capital: Default::default(),
            buy_orders: Default::default(),
            sell_orders: Default::default(),
            ext_value,
            optout_exttrade,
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
    fn for_company(id: GoodsCompanyID) -> Self {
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

struct NetworkStaffing {
    power_supply: f64,
    power_demand: f64,
    pipes: UtilityTotals,
}

impl NetworkStaffing {
    fn balance(&self, priority: HiringPriority) -> Option<(f64, f64)> {
        let powered = self.power_supply >= self.power_demand && self.power_supply > 0.0;
        match priority {
            HiringPriority::Power => Some((self.power_supply, self.power_demand)),
            HiringPriority::Water if powered => {
                Some((self.pipes.water_production, self.pipes.water_demand))
            }
            HiringPriority::Sewage if powered && self.pipes.has_water() => {
                Some((self.pipes.sewage_capacity, self.pipes.water_demand))
            }
            _ => None,
        }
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

        self.m(kind)
            .buy_orders
            .insert(soul, BuyOrder { pos: near, qty });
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

    /// Match minimum staffing before the ordinary job market. Workers with a job
    /// can transfer only on the hourly staffing pass, after unemployed applicants.
    pub(crate) fn prepare_job_matches(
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
            let recipient = market.sell_orders.iter().find_map(|(&seller, order)| {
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
            if let Some((seller, workplace)) = recipient {
                let surplus = world.companies.iter().find_map(|(id, company)| {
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
                    let (_, worker) = Self::transferable_worker(world, &map, company, None)?;
                    Some((id, worker))
                });
                if let Some((donor, worker)) = surplus {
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
        }
        trades
    }

    /// The worker a company can give up who would get to `near` soonest, with
    /// their commute in real seconds. A transfer is a new commute; ties go to
    /// the lower ID.
    fn transferable_worker(
        world: &World,
        map: &Map,
        company: &CompanyEnt,
        near: Option<Vec2>,
    ) -> Option<(OrderedFloat<f32>, HumanID)> {
        let mut candidates = company.workers.0.iter().copied().filter_map(|worker| {
            let human = world.humans.get(worker)?;
            let work = human.work.as_ref()?;
            (company.comp.driver != Some(worker)
                && work.workplace == company.comp.building
                && matches!(work.kind, WorkKind::Worker))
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
        let company = &mut world.companies[donor];
        let previous = company.comp.building;
        company.workers.0.retain(|&id| id != worker);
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
        let power = electricity.network_stats(network);
        let mut staffing = NetworkStaffing {
            power_supply: power.produced_power.watts() as f64,
            power_demand: power.consumed_power.watts() as f64,
            pipes: UtilityTotals::default(),
        };
        // Calculate pipe demand and supply from the same live network. A road edit
        // can retain the network ID while changing which buildings it serves.
        for &id in &map.electricity.networks[&network].buildings {
            let building = &map.buildings()[id];
            if building.is_orphaned() {
                continue;
            }
            let demand = match building.kind {
                BuildingKind::House => residences
                    .by_building
                    .get(&id)
                    .and_then(|home| try_prototype(home.prototype))
                    .and_then(|proto| proto.water_consumption),
                BuildingKind::GoodsCompany(proto) => {
                    try_prototype(proto).and_then(|proto| proto.water_consumption)
                }
                _ => None,
            };
            if let Some(demand) = demand.filter(|rate| rate.is_finite() && *rate >= 0.0) {
                staffing.pipes.water_demand += f64::from(demand);
            }
            let Some(SoulID::GoodsCompany(owner)) = infos.owner(id) else {
                continue;
            };
            let Some(company) = world.companies.get(owner) else {
                continue;
            };
            let priority = HiringPriority::for_company(company.comp.proto);
            if matches!(priority, HiringPriority::Water | HiringPriority::Sewage) {
                let rate = Self::utility_rate(company, building, priority);
                staffing.add_supply(priority, rate.max(0.0) * company.workers.0.len() as f64);
            }
        }
        staffing
    }

    /// Returns a list of buy and sell orders matched together.
    /// A trade updates the buy and sell orders from the market, and the capital of the buyers and sellers.
    /// A trade can only be completed if the seller has enough capital.
    /// Please do not keep the trades around much, it needs to be destroyed by the next time you call this function.
    pub fn make_trades(&mut self, find_external: impl Fn(Vec2) -> Option<SoulID>) -> &[Trade] {
        self.make_trades_filtered(|pos, _| find_external(pos), |_, _| true, &BTreeMap::new())
    }

    pub(super) fn make_trades_filtered(
        &mut self,
        mut find_external: impl FnMut(Vec2, u32) -> Option<SoulID>,
        mut can_pick_up: impl FnMut(SoulID, SoulID) -> bool,
        job_priorities: &BTreeMap<SoulID, (bool, HiringPriority)>,
    ) -> &[Trade] {
        self.refill_shelves();
        self.all_trades.clear();
        let local = household_items();
        let job = ItemID::new("job-opening");

        for (&kind, market) in &mut self.markets {
            if market.optout_exttrade && market.buy_orders.is_empty() {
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
                let priority = if kind == job {
                    job_priorities
                        .get(&seller)
                        .copied()
                        .unwrap_or((true, HiringPriority::Standard))
                } else {
                    (true, HiringPriority::Standard)
                };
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
        market.prepare_job_matches(world, resources, job, prototypes::Tick(1));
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
