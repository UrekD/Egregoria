use crate::economy::balance::{
    periodic_tick, shelf_delivery_item, shelf_delivery_units, DEFAULT_TAX_RATE_PERMILLE,
    DEMAND_EMA_ALPHA, DEMAND_INTERVAL_TICKS, DEMAND_OFFSET_TICKS, FOOD_UNIT_TICKS,
    GOODS_UNIT_TICKS, I_BASE, I_BOOTSTRAP_COMPANIES, K_AFFORDABILITY, K_GOODS, K_HAPPY, K_JOBS, K_RET, K_TAX,
    K_UNEMP, K_VAC, MIN_DEMAND_POPULATION, NEUTRAL_HAPPINESS, R_BASE, R_BOOTSTRAP_POPULATION,
    SHELF_TARGET_UTILIZATION,
};
use crate::economy::income::{affordability_penalty, DemandP10, IncomeSnapshot};
use crate::economy::jobtiers::{natural_tier, JobTier, JobTiers};
use crate::economy::labor;
use crate::economy::{Budget, Market, WalkingComponents};
use crate::map::{BuildingID, LaneID, Map, ZoneKind};
use crate::map_dynamic::{active_business, BuildingInfos};
use crate::souls::demography::{Demography, EduLevel};
use crate::souls::happiness::Happiness;
use crate::souls::household::BASKET_TRAVEL_LIMIT;
use crate::souls::residence::Residences;
use crate::utils::resources::Resources;
use crate::{SoulID, World};
use common::FastMap;
use geom::{Vec2, Vec3};
use prototypes::{
    try_prototype, GrowableCompanyID, ItemID, RecipeItem, HOURS_PER_DAY, TICKS_PER_HOUR,
    TICKS_PER_REALTIME_SECOND,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Default, Serialize, Deserialize)]
pub struct ZoneDemand {
    pub values: BTreeMap<ZoneKind, f32>,
    drivers: BTreeMap<ZoneKind, DemandDrivers>,
    #[serde(skip)]
    occupants: FastMap<BuildingID, u32>,
}

/// Signed contributions to a zone's latest demand sample, before clamping and smoothing.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct DemandDrivers {
    /// Zone bootstrap contribution.
    pub base: f32,
    /// Open job orders minus unemployed residents, weighted for residential demand.
    pub jobs: f32,
    pub vacancies: f32,
    pub tax: f32,
    pub shortfall: f32,
    pub unemployment: f32,
    pub happiness: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DemandDriver {
    Base,
    Jobs,
    Vacancies,
    Tax,
    Shortfall,
    Unemployment,
    Happiness,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MixedUseDemand {
    pub residential: f32,
    pub commercial: f32,
    pub limiting_zone: ZoneKind,
}

impl MixedUseDemand {
    pub const GROWTH_THRESHOLD: f32 = 5.0;

    pub fn score(self) -> f32 {
        self.residential.min(self.commercial)
    }

    pub fn may_grow(self) -> bool {
        self.residential.is_finite()
            && self.commercial.is_finite()
            && self.score() > Self::GROWTH_THRESHOLD
    }
}

impl ZoneDemand {
    pub(crate) const fn due(tick: u64) -> bool {
        tick % DEMAND_INTERVAL_TICKS == DEMAND_OFFSET_TICKS
    }

    pub(crate) fn has_sample(&self) -> bool {
        !self.drivers.is_empty()
    }

    pub fn drivers(&self, zone: ZoneKind) -> Option<&DemandDrivers> {
        self.drivers.get(&zone)
    }

    pub fn mixed_use(&self) -> Option<MixedUseDemand> {
        let residential = *self.values.get(&ZoneKind::Residential)?;
        let commercial = *self.values.get(&ZoneKind::Commercial)?;
        Some(MixedUseDemand {
            residential,
            commercial,
            limiting_zone: if residential <= commercial {
                ZoneKind::Residential
            } else {
                ZoneKind::Commercial
            },
        })
    }

    /// Returns the strongest nonzero contribution by magnitude, keeping its sign.
    /// Equal magnitudes use declaration order in `DemandDriver`.
    pub fn top_driver(&self, zone: ZoneKind) -> Option<(DemandDriver, f32)> {
        let drivers = self.drivers(zone)?;
        [
            (DemandDriver::Base, drivers.base),
            (DemandDriver::Jobs, drivers.jobs),
            (DemandDriver::Vacancies, drivers.vacancies),
            (DemandDriver::Tax, drivers.tax),
            (DemandDriver::Shortfall, drivers.shortfall),
            (DemandDriver::Unemployment, drivers.unemployment),
            (DemandDriver::Happiness, drivers.happiness),
        ]
        .into_iter()
        .rev()
        .filter(|&(_, value)| value != 0.0)
        .max_by(|(_, a), (_, b)| a.abs().total_cmp(&b.abs()))
    }
}

pub fn demand_update(world: &mut World, resources: &mut Resources) {
    let budget = resources.read::<Budget>();
    if !ZoneDemand::due(periodic_tick(&budget, resources.tick())) {
        return;
    }

    let jobs = ItemID::new("job-opening");
    let market = resources.read::<Market>();
    let map = resources.read::<Map>();
    let infos = resources.read::<BuildingInfos>();
    let mut walking = resources.write::<WalkingComponents>();
    let tiers = resources.read::<JobTiers>();
    let tiered = tiers.indexed.then_some(&*tiers);
    let demo = resources.read::<Demography>();
    let rates = company_rates(world, &map, &infos, &market, &mut walking, tiered);

    let residences = resources.read::<Residences>();
    let mut demand = resources.write::<ZoneDemand>();
    let occupants = &mut demand.occupants;
    occupants.clear();
    let mut unemployed = 0;
    let mut unemployed_by_tier = [0; 3];
    let mut unmet = [0_u64; 2];
    let mut nearest_store = FastMap::default();
    let mut uncovered = 0;
    let now = budget.elapsed_ticks(resources.tick());
    for (id, human) in world.humans.iter() {
        *occupants.entry(human.home.house).or_insert(0u32) += 1;
        let distance2 = *nearest_store.entry(human.home.house).or_insert_with(|| {
            map.get(human.home.house)
                .and_then(|home| {
                    let component = walking.door_component(&map, home)?;
                    rates
                        .shop_doors
                        .get(&component)
                        .map(|doors| doors.nearest_distance2(home.door_pos))
                })
                .unwrap_or(f32::INFINITY)
        });
        let radius = human.pedestrian.walking_speed
            * (BASKET_TRAVEL_LIMIT / TICKS_PER_REALTIME_SECOND - 60) as f32;
        uncovered += usize::from(distance2 > radius.powi(2));
        for (total, request) in unmet
            .iter_mut()
            .zip(human.household.unmet_shelf_demand(now))
        {
            *total += u64::from(request);
        }
        let life = demo.lives.get(&id);
        if labor::is_workforce(life) && human.work.is_none() && !labor::pending_hire(human, jobs) {
            unemployed += 1;
            let tier = natural_tier(life.map_or(EduLevel::None, |life| life.edu));
            unemployed_by_tier[tier as usize] += 1;
        }
    }
    let vacancies: u64 = residences
        .by_building
        .iter()
        .filter(|&(building, _)| {
            !residences.is_abandoned(*building)
                && map
                    .get(*building)
                    .is_some_and(|site| site.has_residential_use() && !site.is_abandoned_growable())
        })
        .map(|(building, residence)| {
            let occupied = occupants.get(building).copied().unwrap_or(0);
            u64::from(residence.capacity.saturating_sub(occupied))
        })
        .sum();

    let population = world.humans.len();
    let per_capita = 100.0 / population.max(MIN_DEMAND_POPULATION) as f32;
    let mut jobs = K_JOBS * (rates.open_jobs as f32 - unemployed as f32) * per_capita;
    let unemployed_norm = unemployed as f32 * per_capita;
    let mut published = resources.write::<DemandP10>();
    let affordability = {
        let income = resources.read::<IncomeSnapshot>();
        income
            .published_hour
            .and(income.median_burden)
            .map_or(0.0, |burden| 0.0 - K_AFFORDABILITY * affordability_penalty(burden))
    };
    published.affordability = affordability;
    let tier_unemployment = tiered.map(|_| {
        let (shortage, leftover) = allocate_jobs(rates.open_tiers, unemployed_by_tier);
        jobs = K_JOBS
            * (shortage.into_iter().sum::<u64>() as f32 - leftover.into_iter().sum::<u64>() as f32)
            * per_capita;
        let uneducated = K_UNEMP * leftover[0] as f32 * per_capita;
        let educated = K_UNEMP / 3.0 * (leftover[1] + leftover[2]) as f32 * per_capita;
        published.uneducated_unemployed = uneducated;
        published.educated_unemployed = educated;
        published.skilled_shortage = shortage.map(|count| count.min(u64::from(u32::MAX)) as u32);
        (uneducated, educated)
    });
    let stock_unemployed = if tier_unemployment.is_none() {
        unemployed_norm
    } else {
        0.0
    };
    // Keep a retail signal for small disconnected neighbourhoods as well as large
    // gaps. The floor clears the commercial placement threshold after smoothing.
    let coverage_shortfall = if uncovered > 0 {
        (uncovered as f32 * per_capita).max(10.0)
    } else {
        -100.0
    };
    let r_base = if population < R_BOOTSTRAP_POPULATION {
        R_BASE
    } else {
        0.0
    };
    let i_base = if rates.industrial_growables < I_BOOTSTRAP_COMPANIES {
        I_BASE
    } else {
        0.0
    };
    let happiness = K_HAPPY * (resources.read::<Happiness>().average(&infos) - NEUTRAL_HAPPINESS);

    for (zone, mut drivers) in [
        (
            ZoneKind::Residential,
            DemandDrivers {
                base: r_base,
                happiness,
                jobs,
                vacancies: -K_VAC * vacancies as f32 * per_capita,
                ..Default::default()
            },
        ),
        (
            ZoneKind::Commercial,
            DemandDrivers {
                shortfall: K_RET
                    * rates
                        .retail_shortfall(population, unmet)
                        .max(coverage_shortfall),
                ..Default::default()
            },
        ),
        (
            ZoneKind::Industrial,
            DemandDrivers {
                base: i_base,
                shortfall: K_GOODS * shortfall_norm(rates.goods_need, rates.goods_supply),
                unemployment: K_UNEMP * stock_unemployed,
                ..Default::default()
            },
        ),
        (
            ZoneKind::Office,
            DemandDrivers {
                unemployment: K_UNEMP / 3.0 * stock_unemployed,
                ..Default::default()
            },
        ),
    ] {
        let rate = ZoneKind::TAXABLE
            .iter()
            .position(|&taxable| taxable == zone)
            .and_then(|index| published.effective_tax_permille[index])
            .unwrap_or_else(|| budget.tax_rate(zone));
        let tax = f32::from(rate) - f32::from(DEFAULT_TAX_RATE_PERMILLE);
        drivers.tax = -K_TAX * tax / 10.0;
        let unemployment =
            tier_unemployment.map_or(drivers.unemployment, |(uneducated, educated)| match zone {
                ZoneKind::Commercial | ZoneKind::Industrial => uneducated,
                ZoneKind::Office => educated,
                _ => 0.0,
            });
        let affordability = if zone == ZoneKind::Residential {
            affordability
        } else {
            0.0
        };
        let raw = (drivers.base
            + drivers.jobs
            + drivers.vacancies
            + drivers.shortfall
            + unemployment
            + drivers.happiness
            + drivers.tax
            + affordability)
            .clamp(-100.0, 100.0);
        demand
            .values
            .entry(zone)
            .and_modify(|smoothed| *smoothed += DEMAND_EMA_ALPHA * (raw - *smoothed))
            .or_insert(raw);
        demand.drivers.insert(zone, drivers);
    }
    if let Some(mixed) = demand.mixed_use() {
        demand.values.insert(ZoneKind::MixedUse, mixed.score());
    }
}

/// Doors with the nearest-distance query of a shop door set. Most walking
/// components hold a few hundred doors at most and are measured directly; a
/// larger set also keeps a grid so a home does not measure every door.
#[derive(Default)]
struct DoorSet {
    doors: Vec<Vec3>,
    grid: Option<DoorGrid>,
}

/// Door indices bucketed by cell, in a compact row-major layout over the
/// bounding box of the doors. About two doors share a cell.
struct DoorGrid {
    min: Vec2,
    cell: f32,
    nx: i32,
    ny: i32,
    /// Offsets into `items` of each cell's doors; one more entry than cells.
    starts: Vec<u32>,
    items: Vec<u32>,
}

impl DoorSet {
    /// Sets below this size are measured directly.
    const GRID_MIN_DOORS: usize = 128;

    fn push(&mut self, door: Vec3) {
        self.doors.push(door);
    }

    /// Builds the grid once every door is known.
    fn index(&mut self) {
        self.grid = (self.doors.len() >= Self::GRID_MIN_DOORS).then(|| DoorGrid::new(&self.doors));
    }

    fn linear_distance2(&self, from: Vec3) -> f32 {
        self.doors
            .iter()
            .map(|door| door.distance2(from))
            .fold(f32::INFINITY, f32::min)
    }

    /// Returns the smallest squared distance from `from` to any door, which is
    /// exactly what measuring every door gives.
    fn nearest_distance2(&self, from: Vec3) -> f32 {
        match &self.grid {
            Some(grid) => grid
                .nearest_distance2(&self.doors, from)
                .unwrap_or_else(|| self.linear_distance2(from)),
            None => self.linear_distance2(from),
        }
    }
}

impl DoorGrid {
    fn new(doors: &[Vec3]) -> Self {
        let (mut min, mut max) = (doors[0].xy(), doors[0].xy());
        for door in doors {
            min = min.min(door.xy());
            max = max.max(door.xy());
        }
        let extent = max - min;
        let count = doors.len() as f32;
        let mut cell = (extent.x.max(1.0) * extent.y.max(1.0) * 2.0 / count)
            .sqrt()
            .max(8.0);
        let size = |cell: f32| {
            (
                (extent.x / cell).floor() as i32 + 1,
                (extent.y / cell).floor() as i32 + 1,
            )
        };
        // A line of doors would otherwise get a cell per few metres.
        while {
            let (nx, ny) = size(cell);
            i64::from(nx) * i64::from(ny) > 4 * doors.len() as i64 + 16
        } {
            cell *= 1.5;
        }
        let (nx, ny) = size(cell);
        let mut grid = Self {
            min,
            cell,
            nx,
            ny,
            starts: vec![0; (nx * ny) as usize + 1],
            items: vec![0; doors.len()],
        };
        let cells: Vec<usize> = doors
            .iter()
            .map(|door| {
                let (x, y) = grid.cell_of(door.xy());
                (y * nx + x) as usize
            })
            .collect();
        for &cell in &cells {
            grid.starts[cell + 1] += 1;
        }
        for cell in 0..(nx * ny) as usize {
            grid.starts[cell + 1] += grid.starts[cell];
        }
        let mut filled = grid.starts.clone();
        for (index, &cell) in cells.iter().enumerate() {
            grid.items[filled[cell] as usize] = index as u32;
            filled[cell] += 1;
        }
        grid
    }

    /// The cell holding `point`; outside the bounding box it lies beyond the grid.
    fn cell_of(&self, point: Vec2) -> (i32, i32) {
        let index = |value: f32| (value / self.cell).floor().clamp(-1.0e6, 1.0e6) as i32;
        (index(point.x - self.min.x), index(point.y - self.min.y))
    }

    /// Visits rings of cells around `from` until no unvisited door can be nearer.
    /// Returns `None` when a linear measurement would be cheaper.
    fn nearest_distance2(&self, doors: &[Vec3], from: Vec3) -> Option<f32> {
        let (cx, cy) = self.cell_of(from.xy());
        // Rings are empty until they reach the grid, and the grid ends at the
        // farthest corner.
        let gap = |c: i32, n: i32| (-c).max(c - (n - 1)).max(0);
        let first_ring = gap(cx, self.nx).max(gap(cy, self.ny));
        let last_ring = cx
            .abs()
            .max((cx - (self.nx - 1)).abs())
            .max(cy.abs())
            .max((cy - (self.ny - 1)).abs());
        let mut best = f32::INFINITY;
        let mut visited = 0_usize;
        let visit = |x: i32, y: i32, best: &mut f32| {
            let cell = (y * self.nx + x) as usize;
            for &door in &self.items[self.starts[cell] as usize..self.starts[cell + 1] as usize] {
                *best = best.min(doors[door as usize].distance2(from));
            }
        };
        for ring in first_ring..=last_ring {
            let (x0, x1) = ((cx - ring).max(0), (cx + ring).min(self.nx - 1));
            let (y0, y1) = ((cy - ring).max(0), (cy + ring).min(self.ny - 1));
            for y in [cy - ring, cy + ring] {
                if (0..self.ny).contains(&y) {
                    for x in x0..=x1 {
                        visit(x, y, &mut best);
                    }
                    visited += (x1 - x0 + 1).max(0) as usize;
                }
                if ring == 0 {
                    break;
                }
            }
            if ring > 0 {
                for x in [cx - ring, cx + ring] {
                    if (0..self.nx).contains(&x) {
                        for y in (cy - ring + 1).max(0)..=(cy + ring - 1).min(self.ny - 1) {
                            visit(x, y, &mut best);
                        }
                        visited += (y1 - y0 + 1).max(0) as usize;
                    }
                }
            }
            // Doors in the cells not visited yet lie more than `ring` cells away
            // in the plane, and a squared 3D distance is at least the planar one.
            // The margin absorbs rounding in the cell lookup.
            let reach = ring as f32 * self.cell * 0.999;
            if best <= reach * reach {
                return Some(best);
            }
            if visited > 4 * doors.len() {
                return None;
            }
        }
        Some(best)
    }
}

fn shortfall_norm(need: f64, supply: f64) -> f32 {
    ((need - supply) / need.max(1.0) * 100.0).clamp(-100.0, 100.0) as f32
}

#[derive(Default)]
struct CompanyRates {
    open_jobs: u64,
    open_tiers: [u64; 3],
    goods_need: f64,
    goods_supply: f64,
    retail_supply: f64,
    groceries_supply: f64,
    shelf_packages_supply: f64,
    industrial_growables: usize,
    shop_doors: BTreeMap<LaneID, DoorSet>,
}

impl CompanyRates {
    fn household_need(population: usize) -> [f64; 2] {
        [FOOD_UNIT_TICKS, GOODS_UNIT_TICKS]
            .map(|cadence| population as f64 * TICKS_PER_HOUR as f64 / cadence as f64)
    }

    fn retail_shortfall(&self, population: usize, unmet: [u64; 2]) -> f32 {
        let [staples_need, retail_need] = Self::household_need(population);
        let [staples_per_package, retail_per_package] = shelf_delivery_units(1).map(f64::from);
        // Count live unmet lines by SKU. They can reveal empty or unevenly
        // distributed shelves even when nominal staffed production is high.
        let shortage = |hourly_need, supply, missing| {
            let nominal = shortfall_norm(hourly_need, supply);
            if missing == 0 {
                nominal
            } else {
                nominal.max(shortfall_norm(
                    hourly_need,
                    hourly_need - missing as f64 / 4.0,
                ))
            }
        };
        let staples = shortage(
            staples_need,
            self.groceries_supply + self.shelf_packages_supply * staples_per_package,
            unmet[0],
        );
        let goods = shortage(
            retail_need,
            self.retail_supply + self.shelf_packages_supply * retail_per_package,
            unmet[1],
        );
        let shortage = staples.max(goods);
        // Each package can replenish either shelf. Account for their combined
        // need after crediting direct output against each SKU.
        let package_need = (staples_need - self.groceries_supply).max(0.0) / staples_per_package
            + (retail_need - self.retail_supply).max(0.0) / retail_per_package;
        if package_need == 0.0 {
            return shortage;
        }
        let package_equivalent =
            staples_need / staples_per_package + retail_need / retail_per_package;
        shortage.max(shortfall_norm(
            package_equivalent,
            package_equivalent - package_need + self.shelf_packages_supply,
        ))
    }
}

/// Leave each natural tier's remaining workers distinguishable after fallback.
fn allocate_jobs(vacancies: [u64; 3], mut unemployed: [u64; 3]) -> ([u64; 3], [u64; 3]) {
    let mut shortage = vacancies;
    for tier in JobTier::DESCENDING {
        let t = tier as usize;
        for available in &mut unemployed[t..] {
            let filled = shortage[t].min(*available);
            *available -= filled;
            shortage[t] -= filled;
        }
    }
    (shortage, unemployed)
}

fn company_rates(
    world: &World,
    map: &Map,
    infos: &BuildingInfos,
    market: &Market,
    walking: &mut WalkingComponents,
    tiers: Option<&JobTiers>,
) -> CompanyRates {
    let goods = ItemID::new("goods");
    let [groceries, retail_goods] = crate::souls::household::household_items();
    let mut rates = CompanyRates::default();
    let [staples_per_package, _] = shelf_delivery_units(1).map(f64::from);
    let mut wholesale_inputs = 0.0;
    let mut wholesale_output = 0.0;
    let mut other_packages = 0.0;
    let mut other_retail = 0.0;
    let mut other_groceries = 0.0;
    let amount = |items: &[RecipeItem], kind| {
        items
            .iter()
            .filter(|item| item.id == kind)
            .map(|item| f64::from(item.amount))
            .sum::<f64>()
    };

    let jobs = market.inner().get(&ItemID::new("job-opening"));
    for (id, company) in world.companies.iter() {
        let Some(building) = map.get(company.comp.building) else {
            continue;
        };
        let Some(business) =
            active_business(building, infos, world).filter(|business| business.company == id)
        else {
            continue;
        };
        rates.open_jobs += jobs
            .and_then(|jobs| jobs.sell_order(SoulID::GoodsCompany(id)))
            .map_or(0, |order| u64::from(order.qty));
        if let Some(tiers) = tiers {
            for (total, offered) in rates.open_tiers.iter_mut().zip(tiers.offered(id, company)) {
                *total += u64::from(offered);
            }
        }
        let proto = business.prototype;
        let zone = building
            .development()
            .map(|site| site.zone.kind)
            .or_else(|| {
                try_prototype(GrowableCompanyID::from(proto.id))
                    .filter(|proto| proto.growable)
                    .map(|proto| proto.zone_kind)
            });
        if zone == Some(ZoneKind::Industrial) {
            rates.industrial_growables += 1;
        }
        let Some(recipe) = &proto.recipe else {
            continue;
        };
        let business_rates = business.demand_rates(building);
        let Some(batch_ticks) = business_rates
            .full_speed_batch_ticks
            .filter(|ticks| *ticks > 0.0)
        else {
            continue;
        };
        let staffed_batches = TICKS_PER_HOUR as f64 / batch_ticks * business_rates.staffed_fraction;
        let packages = amount(&recipe.production, shelf_delivery_item());
        let staples = amount(&recipe.production, groceries);
        let retail = amount(&recipe.production, retail_goods);
        let shelf_utilization = if packages > 0.0 {
            SHELF_TARGET_UTILIZATION
        } else {
            1.0
        };
        let package_rate = packages * staffed_batches * shelf_utilization;
        let grocery_rate = staples * staffed_batches;
        let retail_rate = retail * staffed_batches * shelf_utilization;
        rates.shelf_packages_supply += package_rate;
        rates.groceries_supply += grocery_rate;
        rates.retail_supply += retail_rate;
        if packages > 0.0 || staples > 0.0 || retail > 0.0 {
            if let Some(component) = walking.door_component(map, building) {
                if walking.reaches_building(map, component, building) {
                    rates
                        .shop_doors
                        .entry(component)
                        .or_default()
                        .push(building.door_pos);
                }
            }
        }

        let wholesale = amount(&recipe.consumption, goods);
        match zone {
            Some(ZoneKind::Commercial | ZoneKind::MixedUse) if wholesale > 0.0 => {
                if packages > 0.0 || staples > 0.0 || retail > 0.0 {
                    wholesale_inputs += wholesale * staffed_batches * shelf_utilization;
                    wholesale_output +=
                        package_rate + grocery_rate / staples_per_package + retail_rate;
                    // A new shop may need its first delivery before it has workers or sales.
                    let seller = SoulID::GoodsCompany(id);
                    let has_opened = [groceries, retail_goods].into_iter().any(|item| {
                        market
                            .inner()
                            .get(&item)
                            .is_some_and(|m| m.sell_order(seller).is_some())
                    });
                    if !has_opened {
                        rates.goods_need += wholesale / f64::from(HOURS_PER_DAY);
                    }
                } else {
                    rates.goods_need += wholesale * staffed_batches;
                }
            }
            zone => {
                other_packages += package_rate;
                other_groceries += grocery_rate;
                other_retail += retail_rate;
                if zone == Some(ZoneKind::Industrial) {
                    rates.goods_supply += amount(&recipe.production, goods) * staffed_batches;
                }
            }
        }
    }
    for doors in rates.shop_doors.values_mut() {
        doors.index();
    }
    // Estimate sell-through in package equivalents, crediting each unit of
    // direct output against its own SKU before allocating shared packages.
    if wholesale_output > 0.0 {
        let [groceries, retail] = CompanyRates::household_need(world.humans.len());
        let remaining = (groceries - other_groceries).max(0.0) / staples_per_package
            + (retail - other_retail).max(0.0);
        let utilization = ((remaining - other_packages).max(0.0) / wholesale_output).min(1.0);
        rates.goods_need += wholesale_inputs * utilization;
    }
    rates
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::economy::market_update;
    use crate::map::{BuildingID, BuildingKind, LaneKind, ProjectFilter, ProjectKind, RoadID};
    use crate::souls::goods_company::GoodsCompanyState;
    use crate::souls::human::spawn_human;
    use crate::souls::residence::Residence;
    use crate::tests::TestCtx;
    use crate::world::{CompanyEnt, CompanyID};
    use crate::Simulation;
    use common::saveload::{Bincode, Encoder};
    use geom::{vec2, vec3, Transform, Vec2, Vec3, OBB};
    use prototypes::{Density, GameTime, GoodsCompanyID, ResidencePrototypeID, Tick};

    #[test]
    fn z3_accounting_mixed_demand_uses_limiting_smoothed_source() {
        let mut ctx = TestCtx::new_fast();
        for (residential, commercial, expected) in [
            (25.0, 17.0, 17.0),
            (5.0, 20.0, 5.0),
            (20.0, 3.0, 3.0),
            (20.0, -9.0, -9.0),
        ] {
            let initial_for =
                |raw, value| (value - DEMAND_EMA_ALPHA * raw) / (1.0 - DEMAND_EMA_ALPHA);
            let mut demand = ctx.g.write::<ZoneDemand>();
            demand
                .values
                .insert(ZoneKind::Residential, initial_for(R_BASE, residential));
            demand
                .values
                .insert(ZoneKind::Commercial, initial_for(0.0, commercial));
            drop(demand);
            let values = sample(&mut ctx.g, 1);
            assert!((values[&ZoneKind::MixedUse] - expected).abs() < 0.001);
            let demand = ctx.g.read::<ZoneDemand>();
            let mixed = demand.mixed_use().unwrap();
            assert_eq!(
                mixed.limiting_zone,
                if residential < commercial {
                    ZoneKind::Residential
                } else {
                    ZoneKind::Commercial
                }
            );
            assert_eq!(
                mixed.may_grow(),
                expected > MixedUseDemand::GROWTH_THRESHOLD
            );
        }
    }

    #[test]
    fn z3_accounting_mixed_shop_counts_one_live_recipe_and_job_order() {
        use crate::map::GrowableBusinessState;
        use crate::map_dynamic::accounting_site;
        use crate::HumanID;

        let (mut ctx, id, company) = accounting_site(true);
        let entity = &mut ctx.g.world.companies[company];
        entity.workers.0 = vec![HumanID::default(); 6];
        let recipe = entity.comp.proto.prototype().recipe.as_ref().unwrap();
        let full_batches = TICKS_PER_HOUR as f64 / recipe.batch_ticks();
        let rates = |ctx: &TestCtx| {
            company_rates(
                ctx.g.world(),
                &ctx.g.map(),
                &ctx.g.read::<BuildingInfos>(),
                &ctx.g.read::<Market>(),
                &mut WalkingComponents::default(),
                None,
            )
        };
        let open = rates(&ctx);
        assert_eq!(open.open_jobs, 12);
        assert_eq!(open.goods_need, 2.0 / f64::from(HOURS_PER_DAY));
        assert_eq!(
            open.retail_supply,
            SHELF_TARGET_UTILIZATION * full_batches * 0.5
        );

        ctx.g.map_mut().set_growable_business_state(
            id,
            GrowableBusinessState::ClosedUntil {
                retry_elapsed_tick: u64::MAX,
            },
        );
        let closed = rates(&ctx);
        assert_eq!(
            (closed.open_jobs, closed.goods_need, closed.retail_supply),
            (0, 0.0, 0.0)
        );
    }

    #[test]
    fn p10_fix_retirees_leave_demand_unemployment_on_a_demography_only_slot() {
        use crate::souls::demography::{Demography, LIFE_YEAR_DAYS, RETIRED};

        // Legacy matcher: the demand drivers here count legacy vacancies and hand-built rosters.
        let mut ctx = TestCtx::new_legacy();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(450.0, 100.0, 0.0)]);
        let home = ctx.build_house_near(vec2(150.0, 130.0));
        ctx.g.write::<Demography>().start_at(0);
        let id = spawn_human(&mut ctx.g, home).unwrap();
        labor::withdraw_application(&ctx.g.resources, id);
        let sample_jobs = |sim: &mut Simulation, cycle| {
            sample(sim, cycle);
            sim.read::<ZoneDemand>().drivers[&ZoneKind::Residential].jobs
        };
        assert!(!ctx.g.read::<JobTiers>().indexed);
        assert!(sample_jobs(&mut ctx.g, 1) < 0.0);
        {
            let mut demo = ctx.g.write::<Demography>();
            let life = demo.lives.get_mut(&id).unwrap();
            life.born_life_day = -65 * i64::from(LIFE_YEAR_DAYS);
            life.flags = RETIRED;
            let event = life.retire_event.take().unwrap();
            demo.due.remove(&event);
        }

        assert_eq!(sample_jobs(&mut ctx.g, 2), 0.0);
    }

    fn sample(sim: &mut Simulation, cycle: u64) -> BTreeMap<ZoneKind, f32> {
        let tick = (cycle - 1) * DEMAND_INTERVAL_TICKS + DEMAND_OFFSET_TICKS;
        assert!(ZoneDemand::due(tick));
        sample_at(sim, tick)
    }

    fn sample_at(sim: &mut Simulation, tick: u64) -> BTreeMap<ZoneKind, f32> {
        *sim.write::<GameTime>() = GameTime::new(Tick(tick));
        let (world, resources) = sim.world_res();
        demand_update(world, resources);
        sim.read::<ZoneDemand>().values.clone()
    }

    fn home(ctx: &TestCtx, capacity: u32) -> BuildingID {
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(300.0, 100.0, 0.0)]);
        let house = ctx.build_house_near(vec2(150.0, 125.0));
        ctx.g.write::<Residences>().by_building.insert(
            house,
            Residence {
                prototype: ResidencePrototypeID::new("residence-low-l1"),
                density: Density::Low,
                level: 1,
                capacity,
            },
        );
        house
    }

    fn company(ctx: &mut TestCtx, name: &str, max_workers: u32) -> CompanyID {
        let index = ctx.g.world.companies.len();
        company_at(
            ctx,
            name,
            max_workers,
            vec2(120.0 + 24.0 * index as f32, 60.0),
            None,
        )
    }

    fn company_at(
        ctx: &mut TestCtx,
        name: &str,
        max_workers: u32,
        center: Vec2,
        road: Option<RoadID>,
    ) -> CompanyID {
        let proto = GoodsCompanyID::new(name).prototype();
        let building = ctx
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(center, Vec2::X, 20.0, 20.0),
                BuildingKind::GoodsCompany(proto.id),
                proto.bgen,
                None,
                road,
            )
            .unwrap_or_else(|| panic!("could not place {name} at {center:?}"));
        let company = ctx.g.world_mut_unchecked().insert(CompanyEnt {
            trans: Transform::new(Vec3::ZERO),
            comp: GoodsCompanyState {
                proto: proto.id,
                building,
                max_workers,
                progress: 0.0,
                driver: None,
                trucks: vec![],
            },
            workers: Default::default(),
            sold: Default::default(),
            bought: Default::default(),
        });
        let mut infos = ctx.g.write::<BuildingInfos>();
        infos.insert(building);
        infos.set_owner(building, SoulID::GoodsCompany(company));
        company
    }

    fn road_at(ctx: &TestCtx, pos: Vec3) -> RoadID {
        let ProjectKind::Road(road) = ctx.g.map().project(pos, 2.0, ProjectFilter::ROAD).kind
        else {
            panic!("no fixture road at {pos:?}");
        };
        road
    }

    #[test]
    fn p10_jobs_residential_allocation_cascades_and_preserves_net_jobs() {
        assert_eq!(allocate_jobs([2, 4, 1], [4, 1, 2]), ([0, 2, 0], [2, 0, 0]));
        assert_eq!(allocate_jobs([3, 1, 0], [1, 3, 1]), ([0; 3], [0, 0, 1]));
        for vacancies in [[0; 3], [3, 4, 2], [0, 0, 2], [7, 0, 0]] {
            for unemployed in [[0; 3], [4, 6, 2], [1, 3, 2], [0, 0, 3]] {
                let (shortage, leftover) = allocate_jobs(vacancies, unemployed);
                let net = |vacancies: [u64; 3], unemployed: [u64; 3]| {
                    vacancies.into_iter().sum::<u64>() as i64
                        - unemployed.into_iter().sum::<u64>() as i64
                };
                assert_eq!(net(shortage, leftover), net(vacancies, unemployed));
            }
        }
    }

    fn set_education(ctx: &TestCtx, human: crate::HumanID, edu: EduLevel, pos: Vec2) {
        use crate::souls::demography::Life;
        let mut demo = ctx.g.write::<Demography>();
        // P10-1a registers the adult at spawn. The staged P10-3 base still
        // uses the stock spawn, so supply just the missing record there.
        let life = demo.lives.entry(human).or_insert(Life {
            born_life_day: -crate::souls::demography::COME_OF_AGE_YEARS
                * i64::from(crate::souls::demography::LIFE_YEAR_DAYS),
            edu,
            adult_edu_days: 0,
            flags: 0,
            cohorts: [None; 3],
            retire_event: None,
            senior_event: None,
            home_pos: pos,
        });
        life.edu = edu;
        life.adult_edu_days = crate::souls::education::ADULT_SEC_DAYS - 1;
        drop(demo);
        assert!(labor::apply_for_job(&ctx.g.resources, human, pos));
    }

    fn tiered_pass(sim: &mut Simulation) {
        // These fixtures edit power, slots and rosters behind the lifecycle hooks, so
        // each pass re-derives the job index from them, as a load does.
        sim.write::<JobTiers>().indexed = false;
        let (world, res) = sim.world_res();
        crate::economy::market_update_tiered(world, res);
    }

    fn reopen(sim: &Simulation) -> Simulation {
        let slot = sim
            .encode_slot(common::saveload::SnapshotRevision::new(1))
            .unwrap();
        let data = slot.into_snapshot_bytes();
        Simulation::load_compressed_snapshot(&data, crate::MAX_SNAPSHOT_BYTES).unwrap()
    }

    /// Move a service site through the tracked construction pipeline so the move
    /// is undoable, and fail loudly if the command is rejected.
    fn move_site(sim: &mut Simulation, building: BuildingID, center: Vec2, frontage: RoadID) {
        let cmd = crate::world_command::WorldCommand::MoveBuilding {
            building,
            destination: crate::world_command::BuildingMove::Site {
                center,
                facing: Vec2::X,
                frontage: Some(frontage),
            },
        };
        let mut batch = crate::world_command::WorldCommands::from(vec![cmd]);
        batch.track_construction(sim);
        sim.apply_commands(batch.iter());
        assert!(
            sim.read::<crate::world_command::CommandOutcomes>()
                .rejections_for(0)
                .is_empty(),
            "site move was rejected"
        );
    }

    /// A budget-day hiring pass with the job index left intact, as an uninterrupted
    /// calendar runs it; unlike `tiered_pass` this must not re-derive the index.
    fn daily_tiered_pass(sim: &mut Simulation) {
        sim.write::<GameTime>().tick.0 =
            crate::INITIAL_TICK + crate::economy::TICKS_PER_BUDGET_DAY + 1;
        let (world, res) = sim.world_res();
        crate::economy::market_update_tiered(world, res);
    }

    #[test]
    fn p10_jobs_promotion_moves_standing_application_and_pending_assignment_reopens() {
        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 6);
        ctx.g
            .write::<Demography>()
            .ledger
            .days
            .insert(0, Default::default());
        let worker = spawn_human(&mut ctx.g, house).unwrap();
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        let employer = company_at(&mut ctx, "office-l1", 1, vec2(220.0, 60.0), Some(road));
        let pos = vec2(205.0, 100.0);
        set_education(&ctx, worker, EduLevel::Primary, pos);
        let item = ItemID::new("job-opening");
        tiered_pass(&mut ctx.g);
        assert!(ctx.g.world.companies[employer].workers.0.is_empty());
        assert_eq!(
            ctx.g.read::<Market>().inner()[&item]
                .buy_order(SoulID::Human(worker))
                .unwrap()
                .pos,
            pos
        );

        let education = {
            let mut demo = ctx.g.write::<Demography>();
            let life = demo.lives.get_mut(&worker).unwrap();
            crate::souls::education::adult_daily(life, true);
            life.edu
        };
        assert_eq!(education, EduLevel::Secondary);
        labor::on_education_changed(&ctx.g.resources, worker, education);
        let mut cold = reopen(&ctx.g);
        tiered_pass(&mut ctx.g);
        tiered_pass(&mut cold);
        assert_eq!(ctx.g.hashes(), cold.hashes());
        let held = crate::economy::jobtiers::JobAssign {
            company: employer,
            tier: JobTier::Skilled,
        };
        assert_eq!(ctx.g.read::<JobTiers>().assign[&worker], held);
        assert!(ctx.g.read::<JobTiers>().matched.is_empty());
        assert!(ctx.g.world.get(worker).unwrap().work.is_none());
        assert_eq!(labor::workforce_counts(&ctx.g).pending_hires, 1);
        let resumed = reopen(&ctx.g);
        assert_eq!(resumed.read::<JobTiers>().assign[&worker], held);
        assert_eq!(resumed.world.companies[employer].workers.0, [worker]);
        assert_eq!(resumed.hashes(), ctx.g.hashes());
    }

    #[test]
    fn p10_jobs_natural_applicant_precedes_closer_graduate_and_fallback_works() {
        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 6);
        let graduate = spawn_human(&mut ctx.g, house).unwrap();
        let basic = spawn_human(&mut ctx.g, house).unwrap();
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        let employer = company_at(&mut ctx, "commercial-l1", 1, vec2(220.0, 60.0), Some(road));
        let door = ctx
            .g
            .map()
            .get(ctx.g.world.companies[employer].comp.building)
            .unwrap()
            .door_pos
            .xy();
        set_education(&ctx, graduate, EduLevel::Tertiary, door);
        set_education(&ctx, basic, EduLevel::Primary, door + vec2(40.0, 20.0));

        tiered_pass(&mut ctx.g);
        assert_eq!(ctx.g.world.companies[employer].workers.0, [basic]);
        assert!(!ctx.g.read::<JobTiers>().assign.contains_key(&graduate));
        ctx.g.world.companies[employer].workers.0.clear();
        crate::economy::jobtiers::on_released(&mut ctx.g.write::<JobTiers>(), basic);
        crate::economy::jobtiers::on_slots_changed(&ctx.g, employer, 1);
        tiered_pass(&mut ctx.g);
        assert_eq!(ctx.g.world.companies[employer].workers.0, [graduate]);
        assert_eq!(
            ctx.g.read::<JobTiers>().assign[&graduate].tier,
            JobTier::Basic
        );
    }

    #[test]
    fn p10_jobs_match_cursor_is_fair_when_the_first_firm_still_has_openings() {
        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 8);
        let first = spawn_human(&mut ctx.g, house).unwrap();
        let worker = spawn_human(&mut ctx.g, house).unwrap();
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        let first_shop = company_at(&mut ctx, "commercial-l1", 2, vec2(170.0, 60.0), Some(road));
        let shop = company_at(&mut ctx, "commercial-l1", 1, vec2(220.0, 60.0), Some(road));
        set_education(&ctx, first, EduLevel::Primary, vec2(170.0, 100.0));
        set_education(&ctx, worker, EduLevel::Primary, vec2(220.0, 100.0));
        tiered_pass(&mut ctx.g);
        assert_eq!(ctx.g.read::<JobTiers>().match_cursor, Some(first_shop));
        assert_eq!(ctx.g.world.companies[first_shop].workers.0, [first]);
        tiered_pass(&mut ctx.g);
        assert_eq!(ctx.g.read::<JobTiers>().match_cursor, Some(shop));
        assert_eq!(ctx.g.world.companies[shop].workers.0, [worker]);
    }

    #[test]
    fn p10_jobs_downgrade_and_expansion_keep_held_tiers_and_restore_exact_openings() {
        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 6);
        let workers = [
            spawn_human(&mut ctx.g, house).unwrap(),
            spawn_human(&mut ctx.g, house).unwrap(),
        ];
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        let employer = company_at(&mut ctx, "office-l1", 3, vec2(220.0, 60.0), Some(road));
        for worker in workers {
            set_education(&ctx, worker, EduLevel::Secondary, vec2(220.0, 100.0));
            crate::tests::staff(&mut ctx.g, employer, worker);
        }
        crate::economy::jobtiers::migrate_filled_jobs(&ctx.g);
        let assignment = ctx.g.read::<JobTiers>().assign.clone();
        assert_eq!(
            assignment
                .values()
                .filter(|job| job.tier == JobTier::Skilled)
                .count(),
            workers.len()
        );
        crate::economy::jobtiers::migrate_filled_jobs(&ctx.g);
        assert_eq!(ctx.g.read::<JobTiers>().assign, assignment);
        let seller = SoulID::GoodsCompany(employer);
        let item = ItemID::new("job-opening");
        for (slots, open) in [(1, 0), (2, 0), (4, 2), (4, 2)] {
            ctx.g.world.companies[employer].comp.max_workers = slots;
            assert!(crate::economy::jobtiers::on_slots_changed(
                &ctx.g, employer, slots
            ));
            let market = ctx.g.read::<Market>();
            assert_eq!(market.capital(seller, item), open as i32);
            assert_eq!(
                market.inner()[&item]
                    .sell_order(seller)
                    .map(|order| order.qty),
                (open > 0).then_some(open)
            );
            assert_eq!(ctx.g.read::<JobTiers>().assign, assignment);
        }
    }

    #[test]
    fn p10_jobs_utility_and_first_civic_and_freight_hires_precede_standard_work() {
        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 6);
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        let shop = company_at(&mut ctx, "commercial-l1", 1, vec2(130.0, 45.0), Some(road));
        let school = company_at(&mut ctx, "school", 3, vec2(165.0, 45.0), Some(road));
        let depot = company_at(&mut ctx, "small-depot", 3, vec2(200.0, 45.0), Some(road));
        let plant = company_at(
            &mut ctx,
            "coal-power-plant",
            3,
            vec2(240.0, 45.0),
            Some(road),
        );
        for _ in 0..3 {
            spawn_human(&mut ctx.g, house).unwrap();
        }
        let (world, res) = ctx.g.world_res();
        crate::map_dynamic::electricity_flow_system(world, res);
        for employer in [plant, school, depot] {
            tiered_pass(&mut ctx.g);
            let roster = &ctx.g.world.companies[employer].workers.0;
            assert_eq!(roster.len(), 1);
            assert_eq!(
                ctx.g.read::<JobTiers>().assign[&roster[0]].tier,
                JobTier::Basic
            );
            assert!(ctx.g.world.companies[shop].workers.0.is_empty());
            let (world, res) = ctx.g.world_res();
            crate::map_dynamic::electricity_flow_system(world, res);
        }
    }

    fn set_fixture_power(ctx: &TestCtx, company: CompanyID, demand: i64, supply: i64) {
        set_fixture_power_for(ctx, &[company], demand, supply);
    }

    fn set_fixture_power_for(ctx: &TestCtx, companies: &[CompanyID], demand: i64, supply: i64) {
        use crate::map_dynamic::{ElectricityFlow, NetworkFlow};
        use prototypes::Power;

        let map = ctx.g.map();
        let stats = companies
            .iter()
            .map(|&company| {
                let building = ctx.g.world.companies[company].comp.building;
                let network = map.electricity.net_id(building).unwrap();
                (
                    network,
                    NetworkFlow {
                        consumed_power: Power::new(demand),
                        produced_power: Power::new(supply),
                        blackout: demand > supply,
                    },
                )
            })
            .collect::<BTreeMap<_, _>>();
        *ctx.g.write::<ElectricityFlow>() =
            Bincode::decode(&Bincode::encode(&stats).unwrap()).unwrap();
    }

    #[test]
    fn p10_jobs_utility_fills_two_deficit_seats_before_standard_work() {
        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 2);
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        let shop = company_at(&mut ctx, "commercial-l1", 1, vec2(130.0, 45.0), Some(road));
        let plant = company_at(
            &mut ctx,
            "coal-power-plant",
            3,
            vec2(240.0, 45.0),
            Some(road),
        );
        for i in 0..15 {
            company_at(
                &mut ctx,
                "commercial-l1",
                0,
                vec2(95.0 + 24.0 * i as f32, 180.0),
                None,
            );
        }
        for _ in 0..2 {
            spawn_human(&mut ctx.g, house).unwrap();
        }
        let proto = GoodsCompanyID::new("coal-power-plant").prototype();
        let rate = proto.power_production.unwrap().watts() / i64::from(proto.n_workers);
        set_fixture_power(&ctx, plant, rate + 1, 0);
        tiered_pass(&mut ctx.g);
        assert_eq!(ctx.g.world.companies[plant].workers.0.len(), 2);
        assert!(ctx.g.world.companies[shop].workers.0.is_empty());
    }

    #[test]
    fn p10_jobs_later_priority_class_preserves_the_power_window_after_reload() {
        use crate::souls::desire::{Work, WorkKind};

        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 5);
        ctx.g
            .write::<Demography>()
            .ledger
            .days
            .insert(0, Default::default());
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        let school = company_at(&mut ctx, "school", 3, vec2(130.0, 45.0), Some(road));
        company_at(
            &mut ctx,
            "coal-power-plant",
            0,
            vec2(165.0, 45.0),
            Some(road),
        );
        let early = company_at(
            &mut ctx,
            "coal-power-plant",
            1,
            vec2(165.0, 155.0),
            Some(road),
        );
        let plant = company_at(
            &mut ctx,
            "coal-power-plant",
            1,
            vec2(200.0, 45.0),
            Some(road),
        );
        let shop = company_at(&mut ctx, "commercial-l1", 4, vec2(240.0, 45.0), Some(road));
        for firm in [school, shop, shop, shop, shop] {
            let worker = spawn_human(&mut ctx.g, house).unwrap();
            set_education(&ctx, worker, EduLevel::Primary, vec2(150.0, 100.0));
            labor::withdraw_application(&ctx.g.resources, worker);
            let entity = &mut ctx.g.world.companies[firm];
            entity.workers.0.push(worker);
            let building = entity.comp.building;
            ctx.g.world.edit_human(worker, |human| {
                human.work = Some(Work::new(building, WorkKind::Worker, 0.0));
            });
        }
        crate::economy::jobtiers::migrate_filled_jobs(&ctx.g);
        set_fixture_power(&ctx, plant, 1, 0);
        ctx.g.write::<GameTime>().tick.0 = crate::INITIAL_TICK + TICKS_PER_HOUR + 1;
        tiered_pass(&mut ctx.g);
        assert_eq!(ctx.g.world.companies[early].workers.0.len(), 1);
        assert!(ctx.g.world.companies[plant].workers.0.is_empty());
        let mut resumed = reopen(&ctx.g);
        for hour in 2..6 {
            for sim in [&mut ctx.g, &mut resumed] {
                sim.write::<GameTime>().tick.0 = crate::INITIAL_TICK + hour * TICKS_PER_HOUR + 1;
                tiered_pass(sim);
            }
            assert_eq!(ctx.g.hashes(), resumed.hashes());
        }
        assert_eq!(resumed.world.companies[plant].workers.0.len(), 1);
    }

    #[test]
    fn p10_jobs_active_save_refuses_stale_company_accounts() {
        let mut ctx = TestCtx::new_fast();
        home(&ctx, 1);
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        let company = company_at(&mut ctx, "office-l1", 2, vec2(220.0, 60.0), Some(road));
        tiered_pass(&mut ctx.g);
        let item = ItemID::new("job-opening");
        let seller = SoulID::GoodsCompany(company);
        let pos = ctx.g.read::<Market>().inner()[&item]
            .sell_order(seller)
            .unwrap()
            .pos;
        let validate = || {
            ctx.g
                .read::<JobTiers>()
                .validate(&ctx.g, &ctx.g.read::<Demography>())
        };
        assert!(validate().is_ok());
        ctx.g.write::<Market>().produce(seller, item, 1);
        assert!(validate().is_err(), "opening capital must match headroom");
        let slot = ctx
            .g
            .encode_slot(common::saveload::SnapshotRevision::new(1))
            .unwrap();
        let loaded = Simulation::load_compressed_snapshot(
            &slot.into_snapshot_bytes(),
            crate::MAX_SNAPSHOT_BYTES,
        );
        assert!(loaded
            .err()
            .unwrap()
            .to_string()
            .contains("invalid job market account"));
        ctx.g.write::<Market>().produce(seller, item, -1);
        ctx.g.write::<Market>().sell(seller, pos, item, 1, 0);
        assert!(validate().is_err(), "sell quantity must match headroom");
    }

    #[test]
    fn p10_jobs_tiered_unemployment_is_published_once() {
        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 1);
        let worker = spawn_human(&mut ctx.g, house).unwrap();
        set_education(&ctx, worker, EduLevel::Secondary, vec2(150.0, 100.0));
        tiered_pass(&mut ctx.g);
        let values = sample(&mut ctx.g, 1);
        let published = ctx.g.read::<DemandP10>();
        assert!(published.educated_unemployed > 0.0);
        assert_eq!(values[&ZoneKind::Office], published.educated_unemployed);
        assert_eq!(
            ctx.g
                .read::<ZoneDemand>()
                .drivers(ZoneKind::Office)
                .unwrap()
                .unemployment,
            0.0,
        );
    }

    #[test]
    fn p10_jobs_matching_preparation_bounds_a_large_pipe_network() {
        use crate::economy::jobtiers::JobMatchWork;

        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 3);
        ctx.g
            .write::<Demography>()
            .ledger
            .days
            .insert(0, Default::default());
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        let pump = company_at(&mut ctx, "water-pump", 3, vec2(240.0, 55.0), Some(road));
        for index in 0..32 {
            let center = vec2(
                100.0 + 26.0 * (index % 8) as f32,
                180.0 + 26.0 * (index / 8) as f32,
            );
            let proto = if index % 2 == 0 {
                "water-pump"
            } else {
                "commercial-l1"
            };
            company_at(&mut ctx, proto, 0, center, Some(road));
        }
        let building = ctx.g.world.companies[pump].comp.building;
        let size = {
            let map = ctx.g.map();
            let network = map.electricity.net_id(building).unwrap();
            map.electricity.networks[&network].buildings.len()
        };
        assert!(size >= 32);
        set_fixture_power(&ctx, pump, 1, 1);
        spawn_human(&mut ctx.g, house).unwrap();
        crate::economy::jobtiers::migrate_filled_jobs(&ctx.g);
        let allowance = ctx.g.map().buildings().len().div_ceil(16);
        assert!(size > allowance);
        tiered_pass(&mut ctx.g);
        let mut cold_visits = ctx.g.read::<JobMatchWork>().network_buildings;
        assert_eq!(cold_visits, allowance);
        assert!(ctx.g.world.companies[pump].workers.0.is_empty());
        let mut resumed = reopen(&ctx.g);
        assert_eq!(ctx.g.hashes(), resumed.hashes());
        for _ in 0..=size.div_ceil(allowance) {
            tiered_pass(&mut ctx.g);
            tiered_pass(&mut resumed);
            let work = ctx.g.read::<JobMatchWork>();
            assert!(work.network_buildings <= allowance);
            assert_eq!(
                work.network_buildings,
                resumed.read::<JobMatchWork>().network_buildings
            );
            assert!(work.inspections >= work.network_buildings);
            assert_eq!(ctx.g.hashes(), resumed.hashes());
            cold_visits += work.network_buildings;
            if !ctx.g.world.companies[pump].workers.0.is_empty() {
                break;
            }
        }
        assert_eq!(cold_visits, size);
        assert_eq!(ctx.g.world.companies[pump].workers.0.len(), 1);
        spawn_human(&mut ctx.g, house).unwrap();
        tiered_pass(&mut ctx.g);
        assert_eq!(ctx.g.read::<JobMatchWork>().network_buildings, 0);
        ctx.g.write::<Residences>().insert(
            house,
            Residence {
                prototype: ResidencePrototypeID::new("residence-low-l1"),
                density: Density::Low,
                level: 1,
                capacity: 4,
            },
        );
        spawn_human(&mut ctx.g, house).unwrap();
        tiered_pass(&mut ctx.g);
        // A capacity-only edit keeps the sampled prefix.
        assert_eq!(ctx.g.read::<JobMatchWork>().network_buildings, 0);
    }

    #[test]
    fn p10_jobs_pipe_scan_survives_edits_on_a_separate_network() {
        use crate::economy::jobtiers::JobMatchWork;

        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 2);
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        ctx.build_roads(&[vec3(100.0, 340.0, 0.0), vec3(300.0, 340.0, 0.0)]);
        let other_road = road_at(&ctx, vec3(220.0, 340.0, 0.0));
        let other_house = ctx.build_house_near(vec2(150.0, 365.0));
        let office = company_at(
            &mut ctx,
            "office-l1",
            1,
            vec2(240.0, 285.0),
            Some(other_road),
        );
        let pump = company_at(&mut ctx, "water-pump", 3, vec2(240.0, 55.0), Some(road));
        for index in 0..24 {
            let center = vec2(
                100.0 + 26.0 * (index % 8) as f32,
                180.0 + 26.0 * (index / 8) as f32,
            );
            company_at(&mut ctx, "commercial-l1", 0, center, Some(road));
        }
        let size = {
            let map = ctx.g.map();
            let network = map
                .electricity
                .net_id(ctx.g.world.companies[pump].comp.building)
                .unwrap();
            assert_ne!(map.electricity.net_id(other_house), Some(network));
            map.electricity.networks[&network].buildings.len()
        };
        let allowance = ctx.g.map().buildings().len().div_ceil(16);
        set_fixture_power(&ctx, pump, 1, 1);
        let worker = spawn_human(&mut ctx.g, house).unwrap();
        let graduate = spawn_human(&mut ctx.g, other_house).unwrap();
        set_education(&ctx, graduate, EduLevel::Secondary, vec2(240.0, 340.0));

        let passes = size.div_ceil(allowance);
        for pass in 0..passes {
            ctx.g.write::<Residences>().insert(
                other_house,
                Residence {
                    prototype: ResidencePrototypeID::new("residence-low-l1"),
                    density: Density::Low,
                    level: 1,
                    capacity: 2 + pass as u32,
                },
            );
            tiered_pass(&mut ctx.g);
            assert!(ctx.g.read::<JobMatchWork>().network_buildings <= allowance);
            if pass + 1 < passes {
                assert!(ctx.g.world.companies[pump].workers.0.is_empty());
                assert!(ctx.g.world.companies[office].workers.0.is_empty());
            }
        }
        assert_eq!(ctx.g.world.companies[pump].workers.0, [worker]);
        assert_eq!(ctx.g.world.companies[office].workers.0, [graduate]);
    }

    #[test]
    fn p10_jobs_competing_pipe_scans_share_the_building_allowance() {
        use crate::economy::jobtiers::JobMatchWork;

        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 2);
        ctx.g
            .write::<Demography>()
            .ledger
            .days
            .insert(0, Default::default());
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        ctx.build_roads(&[vec3(100.0, 340.0, 0.0), vec3(300.0, 340.0, 0.0)]);
        let other_road = road_at(&ctx, vec3(220.0, 340.0, 0.0));
        let first = company_at(&mut ctx, "water-pump", 3, vec2(240.0, 55.0), Some(road));
        let second = company_at(
            &mut ctx,
            "water-pump",
            3,
            vec2(240.0, 285.0),
            Some(other_road),
        );
        let other_house = ctx.build_house_near(vec2(150.0, 365.0));
        for (road, y, columns, count) in [(road, 180.0, 8, 24), (other_road, 285.0, 5, 10)] {
            for index in 0..count {
                let center = vec2(
                    100.0 + 26.0 * (index % columns) as f32,
                    y + 26.0 * (index / columns) as f32,
                );
                company_at(&mut ctx, "commercial-l1", 0, center, Some(road));
            }
        }
        assert!(first < second);
        let (first_size, second_size, allowance) = {
            let map = ctx.g.map();
            let a = map
                .electricity
                .net_id(ctx.g.world.companies[first].comp.building)
                .unwrap();
            let b = map
                .electricity
                .net_id(ctx.g.world.companies[second].comp.building)
                .unwrap();
            assert_ne!(a, b);
            assert_eq!(map.electricity.net_id(house), Some(a));
            assert_eq!(map.electricity.net_id(other_house), Some(b));
            (
                map.electricity.networks[&a].buildings.len(),
                map.electricity.networks[&b].buildings.len(),
                map.buildings().len().div_ceil(16),
            )
        };
        assert!(first_size > allowance && second_size > allowance);
        set_fixture_power_for(&ctx, &[first, second], 1, 1);
        let worker = spawn_human(&mut ctx.g, other_house).unwrap();
        tiered_pass(&mut ctx.g);
        let mut resumed = reopen(&ctx.g);
        for pass in 0..second_size.div_ceil(allowance / 2) {
            for sim in [&mut ctx.g, &mut resumed] {
                sim.write::<Residences>().insert(
                    house,
                    Residence {
                        prototype: ResidencePrototypeID::new("residence-low-l1"),
                        density: Density::Low,
                        level: 1,
                        capacity: 2 + pass as u32,
                    },
                );
                tiered_pass(sim);
                assert!(sim.read::<JobMatchWork>().network_buildings <= allowance);
            }
            assert_eq!(ctx.g.hashes(), resumed.hashes());
            if !ctx.g.world.companies[second].workers.0.is_empty() {
                break;
            }
        }
        assert_eq!(ctx.g.world.companies[second].workers.0, [worker]);
        assert!(ctx.g.world.companies[first].workers.0.is_empty());
    }

    #[test]
    fn p10_jobs_cold_pump_precedes_a_shop_on_another_network() {
        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 1);
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        ctx.build_roads(&[vec3(100.0, 340.0, 0.0), vec3(300.0, 340.0, 0.0)]);
        let other_road = road_at(&ctx, vec3(220.0, 340.0, 0.0));
        let shop = company_at(
            &mut ctx,
            "commercial-l1",
            1,
            vec2(240.0, 285.0),
            Some(other_road),
        );
        let pump = company_at(&mut ctx, "water-pump", 3, vec2(240.0, 55.0), Some(road));
        let size = {
            let map = ctx.g.map();
            let a = map
                .electricity
                .net_id(ctx.g.world.companies[pump].comp.building)
                .unwrap();
            let b = map
                .electricity
                .net_id(ctx.g.world.companies[shop].comp.building)
                .unwrap();
            assert_ne!(a, b);
            map.electricity.networks[&a].buildings.len()
        };
        let allowance = ctx.g.map().buildings().len().div_ceil(16);
        assert!(size > allowance);
        set_fixture_power(&ctx, pump, 1, 1);
        let worker = spawn_human(&mut ctx.g, house).unwrap();
        for _ in 0..size.div_ceil(allowance) {
            tiered_pass(&mut ctx.g);
        }
        assert_eq!(
            (
                &ctx.g.world.companies[pump].workers.0[..],
                &ctx.g.world.companies[shop].workers.0[..]
            ),
            (&[worker][..], &[][..]),
        );
    }

    fn add_pipe_fixture_buildings(ctx: &TestCtx, road: RoadID) {
        // Add pipe demand without expanding the employer inspection window.
        let proto = GoodsCompanyID::new("commercial-l1").prototype();
        for index in 0..12 {
            let center = vec2(
                100.0 + 26.0 * (index % 6) as f32,
                180.0 + 26.0 * (index / 6) as f32,
            );
            let building = ctx
                .g
                .map_mut()
                .build_special_building(
                    &OBB::new(center, Vec2::X, 20.0, 20.0),
                    BuildingKind::GoodsCompany(proto.id),
                    proto.bgen,
                    None,
                    Some(road),
                )
                .unwrap();
            ctx.g.write::<BuildingInfos>().insert(building);
        }
    }

    fn edit_pipe_fixture_home(sim: &Simulation, building: BuildingID, capacity: u32) {
        sim.write::<Residences>().insert(
            building,
            Residence {
                prototype: ResidencePrototypeID::new("residence-low-l1"),
                density: Density::Low,
                level: 1,
                capacity,
            },
        );
    }

    #[test]
    fn p10_jobs_unresolved_water_precedes_sewage_on_a_ready_grid() {
        unresolved_water_on_a_ready_grid(false);
    }

    #[test]
    fn p10_jobs_capacity_only_residence_edits_keep_the_pipe_prefix() {
        unresolved_water_on_a_ready_grid(true);
    }

    fn unresolved_water_on_a_ready_grid(edit_every_pass: bool) {
        use crate::souls::desire::{Work, WorkKind};

        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 3);
        ctx.g
            .write::<Demography>()
            .ledger
            .days
            .insert(0, Default::default());
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        ctx.build_roads(&[vec3(100.0, 340.0, 0.0), vec3(300.0, 340.0, 0.0)]);
        let other_road = road_at(&ctx, vec3(220.0, 340.0, 0.0));
        let water = company_at(&mut ctx, "water-pump", 1, vec2(240.0, 55.0), Some(road));
        let ready_pump = company_at(
            &mut ctx,
            "water-pump",
            1,
            vec2(240.0, 285.0),
            Some(other_road),
        );
        let outlet = company_at(
            &mut ctx,
            "sewage-outlet",
            1,
            vec2(190.0, 285.0),
            Some(other_road),
        );
        ctx.build_house_near(vec2(150.0, 365.0));
        add_pipe_fixture_buildings(&ctx, road);

        let incumbent = spawn_human(&mut ctx.g, house).unwrap();
        set_education(&ctx, incumbent, EduLevel::Primary, vec2(240.0, 340.0));
        labor::withdraw_application(&ctx.g.resources, incumbent);
        let building = ctx.g.world.companies[ready_pump].comp.building;
        crate::tests::staff(&mut ctx.g, ready_pump, incumbent);
        ctx.g.world.edit_human(incumbent, |human| {
            human.work = Some(Work::new(building, WorkKind::Worker, 0.0));
        });
        crate::economy::jobtiers::migrate_filled_jobs(&ctx.g);
        set_fixture_power(&ctx, outlet, 1, 1);
        ctx.g.write::<GameTime>().tick.0 = crate::INITIAL_TICK + TICKS_PER_HOUR + 1;
        let passes = ctx.g.map().buildings().len();
        for _ in 0..passes {
            tiered_pass(&mut ctx.g);
        }
        set_fixture_power_for(&ctx, &[water, outlet], 1, 1);
        edit_pipe_fixture_home(&ctx.g, house, 4);
        let applicant = spawn_human(&mut ctx.g, house).unwrap();
        set_education(&ctx, applicant, EduLevel::Primary, vec2(240.0, 100.0));
        ctx.g.write::<GameTime>().tick.0 += 1;
        tiered_pass(&mut ctx.g);
        let mut resumed = reopen(&ctx.g);
        assert_eq!(ctx.g.hashes(), resumed.hashes());
        for pass in 0..passes {
            assert!(ctx.g.world.companies[outlet].workers.0.is_empty());
            if !ctx.g.world.companies[water].workers.0.is_empty() {
                break;
            }
            if edit_every_pass {
                // The prototype, and so the pipe demand, never changes.
                edit_pipe_fixture_home(&ctx.g, house, 4 + (pass % 2) as u32);
                tiered_pass(&mut ctx.g);
                continue;
            }
            tiered_pass(&mut ctx.g);
            tiered_pass(&mut resumed);
            assert_eq!(ctx.g.hashes(), resumed.hashes());
        }
        assert_eq!(ctx.g.world.companies[water].workers.0, [applicant]);
    }

    #[test]
    fn p10_jobs_pipe_queue_reaches_a_grid_outside_the_employer_window() {
        use crate::economy::jobtiers::JobMatchWork;

        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 2);
        ctx.g
            .write::<Demography>()
            .ledger
            .days
            .insert(0, Default::default());
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        ctx.build_roads(&[vec3(100.0, 340.0, 0.0), vec3(300.0, 340.0, 0.0)]);
        let other_road = road_at(&ctx, vec3(220.0, 340.0, 0.0));
        let other_house = ctx.build_house_near(vec2(150.0, 365.0));
        let first = company_at(&mut ctx, "water-pump", 1, vec2(240.0, 55.0), Some(road));
        let second = company_at(&mut ctx, "water-pump", 1, vec2(200.0, 55.0), Some(road));
        let third = company_at(&mut ctx, "water-pump", 1, vec2(160.0, 55.0), Some(road));
        let other = company_at(
            &mut ctx,
            "water-pump",
            1,
            vec2(240.0, 285.0),
            Some(other_road),
        );
        assert!(first < second && second < third && third < other);
        add_pipe_fixture_buildings(&ctx, road);
        set_fixture_power_for(&ctx, &[first, other], 1, 1);
        let (other_first, other_size) = {
            let map = ctx.g.map();
            let network = map.electricity.net_id(other_house).unwrap();
            assert_eq!(
                map.electricity
                    .net_id(ctx.g.world.companies[other].comp.building),
                Some(network)
            );
            assert_ne!(map.electricity.net_id(house), Some(network));
            let buildings = &map.electricity.networks[&network].buildings;
            (*buildings.first().unwrap(), buildings.len())
        };
        let applicant = spawn_human(&mut ctx.g, other_house).unwrap();
        tiered_pass(&mut ctx.g);
        assert!(ctx
            .g
            .read::<JobTiers>()
            .pipes
            .queue
            .pending
            .contains(&other_first));
        let mut resumed = reopen(&ctx.g);
        // A grid gets at least every second scan visit, and the employer
        // window can take at most four passes to reach the fourth company.
        for pass in 0..2 * other_size as u32 + 4 {
            for sim in [&mut ctx.g, &mut resumed] {
                edit_pipe_fixture_home(sim, house, 3 + pass);
                tiered_pass(sim);
                let work = sim.read::<JobMatchWork>();
                assert_eq!(work.hire_budget, 1);
                assert!(work.network_buildings <= work.network_budget);
            }
            assert_eq!(ctx.g.hashes(), resumed.hashes());
            if !ctx.g.world.companies[other].workers.0.is_empty() {
                break;
            }
        }
        assert_eq!(ctx.g.world.companies[other].workers.0, [applicant]);
    }

    #[test]
    fn p10_jobs_served_pump_scan_allows_ordinary_hiring() {
        use crate::economy::jobtiers::JobMatchWork;
        use crate::souls::desire::{Work, WorkKind};

        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 3);
        ctx.g
            .write::<Demography>()
            .ledger
            .days
            .insert(0, Default::default());
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        ctx.build_roads(&[vec3(100.0, 340.0, 0.0), vec3(300.0, 340.0, 0.0)]);
        let other_road = road_at(&ctx, vec3(220.0, 340.0, 0.0));
        let other_house = ctx.build_house_near(vec2(150.0, 365.0));
        let shop = company_at(
            &mut ctx,
            "commercial-l1",
            1,
            vec2(190.0, 285.0),
            Some(other_road),
        );
        let pump = company_at(&mut ctx, "water-pump", 2, vec2(240.0, 55.0), Some(road));
        add_pipe_fixture_buildings(&ctx, road);
        set_fixture_power_for(&ctx, &[pump, shop], 1, 1);
        let incumbent = spawn_human(&mut ctx.g, house).unwrap();
        set_education(&ctx, incumbent, EduLevel::Primary, vec2(240.0, 100.0));
        labor::withdraw_application(&ctx.g.resources, incumbent);
        let building = ctx.g.world.companies[pump].comp.building;
        crate::tests::staff(&mut ctx.g, pump, incumbent);
        ctx.g.world.edit_human(incumbent, |human| {
            human.work = Some(Work::new(building, WorkKind::Worker, 0.0));
        });
        crate::economy::jobtiers::migrate_filled_jobs(&ctx.g);
        ctx.g.write::<GameTime>().tick.0 = crate::INITIAL_TICK + TICKS_PER_HOUR + 1;
        tiered_pass(&mut ctx.g);
        let mut resumed = reopen(&ctx.g);
        let mut applicant = None;
        for pass in 0..ctx.g.world.companies.len() as u32 {
            for sim in [&mut ctx.g, &mut resumed] {
                if pass == 0 {
                    sim.write::<GameTime>().tick.0 += 1;
                    let worker = spawn_human(sim, other_house).unwrap();
                    assert_eq!(*applicant.get_or_insert(worker), worker);
                }
                edit_pipe_fixture_home(sim, house, 4 + pass);
                tiered_pass(sim);
                let work = sim.read::<JobMatchWork>();
                assert_eq!(work.network_buildings, work.network_budget);
            }
            assert_eq!(ctx.g.hashes(), resumed.hashes());
            if !ctx.g.world.companies[shop].workers.0.is_empty() {
                break;
            }
        }
        assert_eq!(ctx.g.world.companies[shop].workers.0, [applicant.unwrap()]);
        assert_eq!(ctx.g.world.companies[pump].workers.0, [incumbent]);
    }

    fn warm_zoned_pump() -> (TestCtx, BuildingID, CompanyID, CompanyID) {
        use crate::economy::jobtiers::JobMatchWork;
        use crate::souls::desire::{Work, WorkKind};

        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 3);
        ctx.g
            .write::<Demography>()
            .ledger
            .days
            .insert(0, Default::default());
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        let shop = company_at(&mut ctx, "commercial-l1", 1, vec2(130.0, 45.0), Some(road));
        let pump = company_at(&mut ctx, "water-pump", 3, vec2(240.0, 55.0), Some(road));
        let building = ctx.g.world.companies[pump].comp.building;
        ctx.g.map_mut().buildings[building].zone = Some(pump_zone(200.0));
        let worker = spawn_human(&mut ctx.g, house).unwrap();
        set_education(&ctx, worker, EduLevel::Primary, vec2(240.0, 100.0));
        labor::withdraw_application(&ctx.g.resources, worker);
        crate::tests::staff(&mut ctx.g, pump, worker);
        ctx.g.world.edit_human(worker, |human| {
            human.work = Some(Work::new(building, WorkKind::Worker, 0.0));
        });
        crate::economy::jobtiers::migrate_filled_jobs(&ctx.g);
        set_fixture_power(&ctx, pump, 1, 1);
        ctx.g.write::<GameTime>().tick.0 = crate::INITIAL_TICK + TICKS_PER_HOUR + 1;
        for _ in 0..3 {
            tiered_pass(&mut ctx.g);
        }
        tiered_pass(&mut ctx.g);
        assert_eq!(ctx.g.read::<JobMatchWork>().network_buildings, 0);
        (ctx, house, shop, pump)
    }

    fn pump_zone(width: f32) -> crate::map::Zone {
        let min = vec2(230.0, 45.0);
        crate::map::Zone::new(
            vec![
                min,
                min + vec2(width, 0.0),
                min + vec2(width, 50.0),
                min + vec2(0.0, 50.0),
            ]
            .into(),
            Vec2::X,
        )
    }

    #[test]
    fn p10_jobs_zone_resize_refreshes_pipe_staffing_across_reload() {
        let (mut ctx, house, shop, pump) = warm_zoned_pump();
        let building = ctx.g.world.companies[pump].comp.building;
        ctx.g
            .map_mut()
            .update_zone(building, pump_zone(2.0))
            .unwrap();
        let applicant = spawn_human(&mut ctx.g, house).unwrap();
        set_education(&ctx, applicant, EduLevel::Primary, vec2(130.0, 100.0));
        let mut resumed = reopen(&ctx.g);
        assert_eq!(ctx.g.hashes(), resumed.hashes());
        for sim in [&mut ctx.g, &mut resumed] {
            sim.write::<GameTime>().tick.0 += 1;
            let passes = sim.map().buildings().len();
            for _ in 0..passes {
                tiered_pass(sim);
            }
        }
        assert_eq!(ctx.g.world.companies[pump].workers.0.len(), 2);
        assert!(ctx.g.world.companies[shop].workers.0.is_empty());
        assert_eq!(ctx.g.hashes(), resumed.hashes());
        assert_eq!(ctx.g.hashes(), reopen(&ctx.g).hashes());
    }

    #[test]
    fn p10_jobs_slot_rejects_unknown_company_in_saved_pipe_sample() {
        use crate::economy::market::PipeMatching;
        use crate::SaveLoadError;
        use common::saveload::SnapshotRevision;

        let (mut ctx, _, _, pump) = warm_zoned_pump();
        let building = ctx.g.world.companies[pump].comp.building;
        let first = PipeMatching::network_first(&ctx.g.map(), building).unwrap();
        let proto = GoodsCompanyID::new("p10-test-unknown-pipe-company");
        let kind = BuildingKind::GoodsCompany(proto);
        assert!(prototypes::try_prototype(proto).is_none());
        ctx.g.world.companies[pump].comp.proto = proto;
        {
            let mut map = ctx.g.map_mut();
            assert!(map.buildings[building].connected_road.is_some());
            map.buildings[building].kind = kind;
        }
        let saved = ctx.g.read::<JobTiers>().pipes.saved(&ctx.g);
        assert!(saved[&first].last.is_some_and(|last| last >= building));

        let slot = ctx.g.encode_slot(SnapshotRevision::new(1)).unwrap();
        let loaded = Simulation::load_compressed_snapshot(
            &slot.into_snapshot_bytes(),
            crate::MAX_SNAPSHOT_BYTES,
        );
        assert!(
            matches!(loaded, Err(SaveLoadError::Corrupt { reason, .. })
                if reason == format!("building {building:?} requires missing prototype {kind:?}"))
        );
    }

    #[test]
    fn p10_jobs_active_save_refuses_inconsistent_pipe_totals() {
        let (ctx, _, _, _) = warm_zoned_pump();
        ctx.g.write::<JobTiers>().pipes.clear_test_demand();
        let slot = ctx
            .g
            .encode_slot(common::saveload::SnapshotRevision::new(1))
            .unwrap();
        let loaded = Simulation::load_compressed_snapshot(
            &slot.into_snapshot_bytes(),
            crate::MAX_SNAPSHOT_BYTES,
        );
        assert!(loaded
            .err()
            .expect("invalid save data loaded")
            .to_string()
            .contains("invalid pipe matching continuation"));
    }

    #[test]
    fn p10_jobs_slot_rebuilds_pipe_supply_at_the_transfer_reserve() {
        use crate::souls::desire::{Work, WorkKind};

        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 3);
        ctx.g
            .write::<Demography>()
            .ledger
            .days
            .insert(0, Default::default());
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        let pump = company_at(&mut ctx, "water-pump", 3, vec2(240.0, 55.0), Some(road));
        let office = company_at(&mut ctx, "office-l1", 1, vec2(190.0, 55.0), Some(road));
        for index in 0..49 {
            let center = vec2(
                100.0 + 26.0 * (index % 8) as f32,
                180.0 + 26.0 * (index / 8) as f32,
            );
            company_at(&mut ctx, "commercial-l1", 0, center, Some(road));
        }
        let workplace = ctx.g.world.companies[pump].comp.building;
        for _ in 0..2 {
            let worker = spawn_human(&mut ctx.g, house).unwrap();
            set_education(&ctx, worker, EduLevel::Secondary, vec2(240.0, 100.0));
            labor::withdraw_application(&ctx.g.resources, worker);
            crate::tests::staff(&mut ctx.g, pump, worker);
            ctx.g.world.edit_human(worker, |human| {
                human.work = Some(Work::new(workplace, WorkKind::Worker, 0.0));
            });
        }
        set_fixture_power(&ctx, pump, 1, 1);
        crate::economy::jobtiers::migrate_filled_jobs(&ctx.g);
        // The hourly priority pass warms the pipe balance with no applicants.
        ctx.g.write::<GameTime>().tick.0 = crate::INITIAL_TICK + TICKS_PER_HOUR + 1;
        let buildings = ctx.g.map().buildings().len();
        for _ in 0..buildings.div_ceil(buildings.div_ceil(16)) {
            tiered_pass(&mut ctx.g);
        }
        let checkpoint = reopen(&ctx.g);
        assert_eq!(ctx.g.hashes(), checkpoint.hashes());
        checkpoint
            .write::<JobTiers>()
            .pipes
            .lower_test_water_supply();
        let mut resumed = reopen(&checkpoint);
        for sim in [&mut ctx.g, &mut resumed] {
            sim.write::<GameTime>().tick.0 =
                crate::INITIAL_TICK + crate::economy::TICKS_PER_BUDGET_DAY + 1;
            tiered_pass(sim);
        }
        assert_eq!(
            (
                ctx.g.world.companies[office].workers.0.len(),
                resumed.world.companies[office].workers.0.len(),
            ),
            (1, 1),
        );
        assert_eq!(ctx.g.hashes(), resumed.hashes());
    }

    #[test]
    fn p10_jobs_matching_preparation_resumes_a_donor_roster() {
        use crate::economy::jobtiers::JobMatchWork;
        use crate::souls::desire::{Work, WorkKind};

        // Legacy-style applicants: the donor order below assumes workers without a life record.
        let mut ctx = TestCtx::new_legacy();
        let roster_size = 32;
        let house = home(&ctx, roster_size);
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        let shop = company_at(
            &mut ctx,
            "commercial-l1",
            roster_size,
            vec2(155.0, 55.0),
            Some(road),
        );
        let plant = company_at(
            &mut ctx,
            "coal-power-plant",
            1,
            vec2(240.0, 55.0),
            Some(road),
        );
        let mut last = None;
        for _ in 0..roster_size {
            let worker = spawn_human(&mut ctx.g, house).unwrap();
            labor::withdraw_application(&ctx.g.resources, worker);
            crate::tests::staff(&mut ctx.g, shop, worker);
            last = Some(worker);
        }
        let worker = last.unwrap();
        let workplace = ctx.g.world.companies[shop].comp.building;
        ctx.g.world.edit_human(worker, |human| {
            human.work = Some(Work::new(workplace, WorkKind::Worker, 0.0));
        });
        crate::economy::jobtiers::migrate_filled_jobs(&ctx.g);
        set_fixture_power(&ctx, plant, 1, 0);
        let mut inspections = 0;
        for hour in 1..=16 {
            ctx.g.write::<GameTime>().tick.0 = crate::INITIAL_TICK + hour * TICKS_PER_HOUR + 1;
            tiered_pass(&mut ctx.g);
            let work = ctx.g.read::<JobMatchWork>();
            inspections += work.inspections;
            assert!(work.donor_workers <= (roster_size as usize).div_ceil(16));
            assert_eq!(
                work.network_buildings, 0,
                "power uses its existing network totals"
            );
        }
        assert_eq!(ctx.g.world.companies[plant].workers.0, [worker]);
        assert!(inspections >= roster_size as usize);
    }

    #[test]
    fn p10_jobs_forward_transfer_keeps_a_company_driver() {
        use crate::souls::desire::{Work, WorkKind};
        use crate::transportation::{spawn_parked_vehicle, VehicleKind};

        // Active households: the donor scan reads the job book and the life records.
        let mut ctx = TestCtx::new_fast();
        let roster_size = 8;
        let house = home(&ctx, roster_size);
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        let shop = company_at(
            &mut ctx,
            "commercial-l1",
            roster_size,
            vec2(155.0, 55.0),
            Some(road),
        );
        let plant = company_at(
            &mut ctx,
            "coal-power-plant",
            1,
            vec2(240.0, 55.0),
            Some(road),
        );
        let workplace = ctx.g.world.companies[shop].comp.building;
        let mut roster = Vec::new();
        for _ in 0..roster_size {
            let worker = spawn_human(&mut ctx.g, house).unwrap();
            set_education(&ctx, worker, EduLevel::Primary, vec2(155.0, 100.0));
            labor::withdraw_application(&ctx.g.resources, worker);
            crate::tests::staff(&mut ctx.g, shop, worker);
            ctx.g.world.edit_human(worker, |human| {
                human.work = Some(Work::new(workplace, WorkKind::Worker, 0.0));
            });
            roster.push(worker);
        }
        // The driver heads the roster, where the forward scan starts.
        let driver = roster[0];
        let truck =
            spawn_parked_vehicle(&mut ctx.g, VehicleKind::Truck, vec3(155.0, 100.0, 0.0)).unwrap();
        let company = &mut ctx.g.world.companies[shop].comp;
        company.trucks.push(truck);
        company.driver = Some(driver);
        ctx.g.world.edit_human(driver, |human| {
            human.work.as_mut().unwrap().kind = WorkKind::Driver {
                truck,
                load: None,
                deliver_order: None,
            };
        });
        crate::tests::reseat(&ctx.g);
        set_fixture_power(&ctx, plant, 1, 0);
        for hour in 1..=16 {
            ctx.g.write::<GameTime>().tick.0 = crate::INITIAL_TICK + hour * TICKS_PER_HOUR + 1;
            tiered_pass(&mut ctx.g);
        }
        let hired = ctx.g.world.companies[plant].workers.0.clone();
        assert_eq!(hired.len(), 1, "the plant's opening was never filled by a transfer");
        assert!(roster.contains(&hired[0]) && hired[0] != driver);
        assert!(ctx.g.world.companies[shop].workers.0.contains(&driver));
        assert_eq!(ctx.g.world.companies[shop].comp.driver, Some(driver));
        let work = ctx.g.world.humans[driver].work.as_ref().unwrap();
        assert_eq!(work.workplace, workplace);
        assert!(matches!(work.kind, WorkKind::Driver { .. }));
        assert_eq!(ctx.g.read::<JobTiers>().assign[&driver].company, shop);
    }

    #[test]
    fn p10_jobs_matcher_bounds_a_hundred_thousand_applications_on_one_axis() {
        use crate::economy::jobtiers::JobMatchWork;
        use crate::world::HumanEnt;

        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 1);
        let worker = spawn_human(&mut ctx.g, house).unwrap();
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        let office = company_at(&mut ctx, "office-l1", 1, vec2(220.0, 60.0), Some(road));
        let building = ctx.g.world.companies[office].comp.building;
        let door = ctx.g.map().get(building).unwrap().door_pos.xy();
        set_education(&ctx, worker, EduLevel::Secondary, door);
        let applications = 100_000_usize;
        let unemployed = Bincode::encode(ctx.g.world.get(worker).unwrap()).unwrap();
        {
            let mut demo = ctx.g.resources.write::<Demography>();
            let life = demo.lives[&worker].clone();
            let mut market = ctx.g.resources.write::<Market>();
            for index in 2..=applications {
                let human = ctx
                    .g
                    .world
                    .insert(Bincode::decode::<HumanEnt>(&unemployed).unwrap());
                demo.lives.insert(human, life.clone());
                market.buy(
                    SoulID::Human(human),
                    door + vec2(0.0, index as f32),
                    ItemID::new("job-opening"),
                    1,
                );
            }
        }
        crate::economy::jobtiers::migrate_filled_jobs(&ctx.g);
        tiered_pass(&mut ctx.g);
        assert_eq!(ctx.g.world.companies[office].workers.0, [worker]);
        let work = ctx.g.read::<JobMatchWork>();
        assert!(work.scan_budget <= applications.div_ceil(16));
        assert!(work.inspections <= work.scan_budget);
    }

    #[test]
    fn p10_jobs_reverse_transfer_checks_education_and_records_the_destination_tier() {
        use crate::souls::desire::{Work, WorkKind};
        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 6);
        ctx.g
            .write::<Demography>()
            .ledger
            .days
            .insert(0, Default::default());
        let basic = spawn_human(&mut ctx.g, house).unwrap();
        let graduate = spawn_human(&mut ctx.g, house).unwrap();
        let applicant = spawn_human(&mut ctx.g, house).unwrap();
        set_education(&ctx, applicant, EduLevel::Primary, vec2(220.0, 100.0));
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        let donor = company_at(
            &mut ctx,
            "coal-power-plant",
            2,
            vec2(170.0, 60.0),
            Some(road),
        );
        let office = company_at(&mut ctx, "office-l1", 1, vec2(255.0, 60.0), Some(road));
        let workplace = ctx.g.world.companies[donor].comp.building;
        for worker in [basic, graduate] {
            set_education(&ctx, worker, EduLevel::Primary, vec2(170.0, 100.0));
            labor::withdraw_application(&ctx.g.resources, worker);
            crate::tests::staff(&mut ctx.g, donor, worker);
            ctx.g.world.edit_human(worker, |human| {
                human.work = Some(Work::new(workplace, WorkKind::Worker, 0.0))
            });
        }
        crate::economy::jobtiers::migrate_filled_jobs(&ctx.g);
        let (world, res) = ctx.g.world_res();
        crate::map_dynamic::electricity_flow_system(world, res);
        ctx.g.write::<GameTime>().tick.0 =
            crate::INITIAL_TICK + crate::economy::TICKS_PER_BUDGET_DAY + 1;
        tiered_pass(&mut ctx.g);
        assert!(ctx.g.world.companies[office].workers.0.is_empty());
        ctx.g
            .write::<Demography>()
            .lives
            .get_mut(&graduate)
            .unwrap()
            .edu = EduLevel::Secondary;
        let mut compatible = reopen(&ctx.g);
        compatible
            .write::<Demography>()
            .lives
            .get_mut(&applicant)
            .unwrap()
            .edu = EduLevel::Secondary;
        labor::on_education_changed(&compatible.resources, applicant, EduLevel::Secondary);
        tiered_pass(&mut compatible);
        assert_eq!(compatible.world.companies[office].workers.0, [applicant]);
        assert_eq!(
            compatible.world.companies[donor].workers.0,
            [basic, graduate]
        );

        tiered_pass(&mut ctx.g);
        // Ordinary hiring can backfill the Basic slot after the reverse transfer
        // spends the priority window's only hire.
        assert_eq!(ctx.g.world.companies[donor].workers.0, [basic, applicant]);
        assert_eq!(ctx.g.world.companies[office].workers.0, [graduate]);
        let tiers = ctx.g.read::<JobTiers>();
        assert_eq!(tiers.assign[&graduate].company, office);
        assert_eq!(tiers.assign[&graduate].tier, JobTier::Skilled);
        assert_eq!(tiers.assign[&applicant].company, donor);
        assert_eq!(tiers.assign[&applicant].tier, JobTier::Basic);
        assert!(tiers.matched.is_empty());
    }

    #[test]
    fn p10_jobs_reverse_transfers_run_each_due_day_with_orphaned_openings() {
        check_reverse_with_orphaned_openings(2);
        check_reverse_with_orphaned_openings(4);
    }

    #[test]
    fn p10_jobs_reverse_transfer_matches_reload_after_road_removal() {
        use crate::souls::desire::{Work, WorkKind};

        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 3);
        ctx.g
            .write::<Demography>()
            .ledger
            .days
            .insert(0, Default::default());
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        ctx.build_roads(&[vec3(100.0, 340.0, 0.0), vec3(300.0, 340.0, 0.0)]);
        let removed = road_at(&ctx, vec3(220.0, 340.0, 0.0));
        let orphan = company_at(
            &mut ctx,
            "coal-power-plant",
            0,
            vec2(170.0, 285.0),
            Some(removed),
        );
        let donor = company_at(
            &mut ctx,
            "coal-power-plant",
            2,
            vec2(170.0, 60.0),
            Some(road),
        );
        let office = company_at(&mut ctx, "office-l1", 1, vec2(255.0, 60.0), Some(road));
        let workplace = ctx.g.world.companies[donor].comp.building;
        for _ in 0..2 {
            let worker = spawn_human(&mut ctx.g, house).unwrap();
            set_education(&ctx, worker, EduLevel::Secondary, vec2(170.0, 100.0));
            labor::withdraw_application(&ctx.g.resources, worker);
            crate::tests::staff(&mut ctx.g, donor, worker);
            ctx.g.world.edit_human(worker, |human| {
                human.work = Some(Work::new(workplace, WorkKind::Worker, 0.0));
            });
        }
        crate::economy::jobtiers::migrate_filled_jobs(&ctx.g);
        assert!(ctx.g.read::<JobTiers>().utility_companies.contains(&orphan));
        ctx.g.map_mut().remove_road(removed).unwrap();
        let building = ctx.g.world.companies[orphan].comp.building;
        assert!(ctx.g.map().get(building).unwrap().is_orphaned());
        set_fixture_power(&ctx, donor, 1, i64::MAX);

        let mut resumed = reopen(&ctx.g);
        for sim in [&mut ctx.g, &mut resumed] {
            sim.write::<GameTime>().tick.0 =
                crate::INITIAL_TICK + crate::economy::TICKS_PER_BUDGET_DAY + 1;
            tiered_pass(sim);
        }
        assert_eq!(
            (
                ctx.g.world.companies[office].workers.0.len(),
                resumed.world.companies[office].workers.0.len(),
            ),
            (1, 1),
        );
        assert_eq!(ctx.g.hashes(), resumed.hashes());
    }

    #[test]
    fn p10_jobs_moving_a_utility_matches_reload() {
        use crate::souls::desire::{Work, WorkKind};

        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 3);
        ctx.g
            .write::<Demography>()
            .ledger
            .days
            .insert(0, Default::default());
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        ctx.build_roads(&[vec3(100.0, 340.0, 0.0), vec3(300.0, 340.0, 0.0)]);
        let removed = road_at(&ctx, vec3(220.0, 340.0, 0.0));
        let orphan = company_at(
            &mut ctx,
            "coal-power-plant",
            0,
            vec2(170.0, 285.0),
            Some(removed),
        );
        let donor = company_at(
            &mut ctx,
            "coal-power-plant",
            2,
            vec2(170.0, 60.0),
            Some(road),
        );
        let office = company_at(&mut ctx, "office-l1", 1, vec2(255.0, 60.0), Some(road));
        let workplace = ctx.g.world.companies[donor].comp.building;
        for _ in 0..2 {
            let worker = spawn_human(&mut ctx.g, house).unwrap();
            set_education(&ctx, worker, EduLevel::Secondary, vec2(170.0, 100.0));
            labor::withdraw_application(&ctx.g.resources, worker);
            crate::tests::staff(&mut ctx.g, donor, worker);
            ctx.g.world.edit_human(worker, |human| {
                human.work = Some(Work::new(workplace, WorkKind::Worker, 0.0));
            });
        }
        crate::economy::jobtiers::migrate_filled_jobs(&ctx.g);
        assert!(ctx.g.read::<JobTiers>().utility_companies.contains(&orphan));

        // Sever the utility's road: a reload rebuilds it as orphaned and drops it
        // from the utility hiring list, but the live list only refreshes when the
        // site is re-anchored, as a move or queued road change does.
        let building = ctx.g.world.companies[orphan].comp.building;
        ctx.g.map_mut().remove_road(removed).unwrap();
        assert!(ctx.g.map().get(building).unwrap().is_orphaned());
        assert!(
            ctx.g.read::<JobTiers>().utility_companies.contains(&orphan),
            "the live hiring list is stale until the site is re-anchored"
        );
        crate::souls::lifecycle::reanchor_moved_site(&mut ctx.g, building);
        assert!(
            !ctx.g.read::<JobTiers>().utility_companies.contains(&orphan),
            "re-anchoring must drop the orphaned utility from the hiring list"
        );
        set_fixture_power(&ctx, donor, 1, i64::MAX);

        let mut resumed = reopen(&ctx.g);
        for sim in [&mut ctx.g, &mut resumed] {
            sim.write::<GameTime>().tick.0 =
                crate::INITIAL_TICK + crate::economy::TICKS_PER_BUDGET_DAY + 1;
            tiered_pass(sim);
        }
        assert_eq!(
            (
                ctx.g.world.companies[office].workers.0.len(),
                resumed.world.companies[office].workers.0.len(),
            ),
            (1, 1),
        );
        assert_eq!(ctx.g.hashes(), resumed.hashes());
    }

    // A road-cut utility moved back onto valid frontage keeps its queued id. The
    // next hiring pass must consult the site's current frontage, not the stale
    // queue, so uninterrupted play agrees with save->reload.
    #[test]
    fn p10_jobs_move_a_road_cut_utility_before_queue_processing_matches_reload() {
        let mut ctx = TestCtx::new_fast();
        // Two road lines: the utility hangs off the first, which is severed, and
        // is then moved onto the second while its queued id is still pending.
        ctx.build_roads(&[vec3(100.0, 340.0, 0.0), vec3(300.0, 340.0, 0.0)]);
        ctx.build_roads(&[vec3(100.0, 200.0, 0.0), vec3(300.0, 200.0, 0.0)]);
        let cut = road_at(&ctx, vec3(200.0, 340.0, 0.0));
        let restored = road_at(&ctx, vec3(200.0, 200.0, 0.0));
        let orphan = company_at(&mut ctx, "water-pump", 3, vec2(200.0, 300.0), Some(cut));
        crate::economy::jobtiers::migrate_filled_jobs(&ctx.g);
        let building = ctx.g.world.companies[orphan].comp.building;
        assert!(ctx.g.read::<JobTiers>().utility_companies.contains(&orphan));

        ctx.g.map_mut().remove_road(cut).unwrap();
        assert!(ctx.g.map().get(building).unwrap().is_orphaned());
        move_site(&mut ctx.g, building, vec2(200.0, 220.0), restored);
        assert!(!ctx.g.map().get(building).unwrap().is_orphaned());

        let mut resumed = reopen(&ctx.g);
        for sim in [&mut ctx.g, &mut resumed] {
            daily_tiered_pass(sim);
        }
        assert!(
            ctx.g.read::<JobTiers>().utility_companies.contains(&orphan),
            "a site restored to valid frontage must stay on the hiring list"
        );
        assert!(resumed.read::<JobTiers>().utility_companies.contains(&orphan));
        assert_eq!(ctx.g.hashes(), resumed.hashes());
    }

    // Draining the orphan queue before the move must not change the outcome: the
    // restored site is re-derived from current frontage on both paths.
    #[test]
    fn p10_jobs_move_a_road_cut_utility_after_queue_processing_matches_reload() {
        let mut ctx = TestCtx::new_fast();
        ctx.build_roads(&[vec3(100.0, 340.0, 0.0), vec3(300.0, 340.0, 0.0)]);
        ctx.build_roads(&[vec3(100.0, 200.0, 0.0), vec3(300.0, 200.0, 0.0)]);
        let cut = road_at(&ctx, vec3(200.0, 340.0, 0.0));
        let restored = road_at(&ctx, vec3(200.0, 200.0, 0.0));
        let orphan = company_at(&mut ctx, "water-pump", 3, vec2(200.0, 300.0), Some(cut));
        crate::economy::jobtiers::migrate_filled_jobs(&ctx.g);
        let building = ctx.g.world.companies[orphan].comp.building;

        ctx.g.map_mut().remove_road(cut).unwrap();
        daily_tiered_pass(&mut ctx.g);
        move_site(&mut ctx.g, building, vec2(200.0, 220.0), restored);
        assert!(!ctx.g.map().get(building).unwrap().is_orphaned());

        let mut resumed = reopen(&ctx.g);
        for sim in [&mut ctx.g, &mut resumed] {
            daily_tiered_pass(sim);
        }
        assert_eq!(ctx.g.hashes(), resumed.hashes());
    }

    // Undoing the move returns the site to its severed road; both paths must
    // still agree about the utility's hiring status.
    #[test]
    fn p10_jobs_undo_move_of_a_road_cut_utility_matches_reload() {
        let mut ctx = TestCtx::new_fast();
        ctx.build_roads(&[vec3(100.0, 340.0, 0.0), vec3(300.0, 340.0, 0.0)]);
        ctx.build_roads(&[vec3(100.0, 200.0, 0.0), vec3(300.0, 200.0, 0.0)]);
        let cut = road_at(&ctx, vec3(200.0, 340.0, 0.0));
        let restored = road_at(&ctx, vec3(200.0, 200.0, 0.0));
        let orphan = company_at(&mut ctx, "water-pump", 3, vec2(200.0, 300.0), Some(cut));
        crate::economy::jobtiers::migrate_filled_jobs(&ctx.g);
        let building = ctx.g.world.companies[orphan].comp.building;

        ctx.g.map_mut().remove_road(cut).unwrap();
        move_site(&mut ctx.g, building, vec2(200.0, 220.0), restored);
        let mut batch = crate::world_command::WorldCommands::from(vec![
            crate::world_command::WorldCommand::UndoConstruction,
        ]);
        batch.track_construction(&mut ctx.g);
        ctx.g.apply_commands(batch.iter());

        let mut resumed = reopen(&ctx.g);
        for sim in [&mut ctx.g, &mut resumed] {
            daily_tiered_pass(sim);
        }
        assert_eq!(
            ctx.g.read::<JobTiers>().utility_companies.contains(&orphan),
            resumed.read::<JobTiers>().utility_companies.contains(&orphan)
        );
        assert_eq!(ctx.g.hashes(), resumed.hashes());
    }

    fn check_reverse_with_orphaned_openings(orphan_count: usize) {
        use crate::economy::HiringPriority;
        use crate::souls::desire::{Work, WorkKind};

        let mut ctx = TestCtx::new_fast();
        let days = 4;
        let house = home(&ctx, days + 2);
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        for index in 0..orphan_count {
            let x = 125.0 + 30.0 * index as f32;
            let orphan = company_at(&mut ctx, "coal-power-plant", 1, vec2(x, 20.0), None);
            let building = ctx.g.world.companies[orphan].comp.building;
            assert!(ctx.g.map().get(building).unwrap().is_orphaned());
        }
        let donor = company_at(
            &mut ctx,
            "coal-power-plant",
            days + 1,
            vec2(170.0, 60.0),
            Some(road),
        );
        let office = company_at(&mut ctx, "office-l1", days, vec2(255.0, 60.0), Some(road));
        let workplace = ctx.g.world.companies[donor].comp.building;
        for _ in 0..=days {
            let worker = spawn_human(&mut ctx.g, house).unwrap();
            set_education(&ctx, worker, EduLevel::Secondary, vec2(170.0, 100.0));
            labor::withdraw_application(&ctx.g.resources, worker);
            crate::tests::staff(&mut ctx.g, donor, worker);
            ctx.g.world.edit_human(worker, |human| {
                human.work = Some(Work::new(workplace, WorkKind::Worker, 0.0))
            });
        }
        let applicant = spawn_human(&mut ctx.g, house).unwrap();
        set_education(&ctx, applicant, EduLevel::Primary, vec2(220.0, 100.0));
        crate::economy::jobtiers::migrate_filled_jobs(&ctx.g);
        set_fixture_power(&ctx, donor, 1, i64::MAX);
        for day in 1..=days {
            ctx.g.write::<GameTime>().tick.0 =
                crate::INITIAL_TICK + u64::from(day) * crate::economy::TICKS_PER_BUDGET_DAY + 1;
            tiered_pass(&mut ctx.g);
            assert_eq!(ctx.g.world.companies[office].workers.0.len(), day as usize);
            if day == 1 {
                let tiers = ctx.g.read::<JobTiers>();
                assert_eq!(
                    tiers.continuation.as_ref().unwrap().priority[HiringPriority::Power as usize]
                        .is_some(),
                    orphan_count == 4,
                );
            }
        }
        assert!(ctx.g.world.get(applicant).unwrap().work.is_none());
    }

    #[test]
    fn p10_jobs_skilled_search_resumes_when_basic_application_moves() {
        let mut ctx = TestCtx::new_fast();
        let skilled_count = 7;
        let house = home(&ctx, skilled_count + 1);
        let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
        let office = company_at(&mut ctx, "office-l1", 1, vec2(220.0, 60.0), Some(road));
        let building = ctx.g.world.companies[office].comp.building;
        let door = ctx.g.map().get(building).unwrap().door_pos.xy();
        let basic = spawn_human(&mut ctx.g, house).unwrap();
        let mut nearest = None;
        for x in 1..=skilled_count {
            let worker = spawn_human(&mut ctx.g, house).unwrap();
            set_education(
                &ctx,
                worker,
                EduLevel::Secondary,
                door + vec2(x as f32, 100.0),
            );
            if x == 1 {
                nearest = Some(worker);
            }
        }
        crate::economy::jobtiers::migrate_filled_jobs(&ctx.g);
        for pass in 0..skilled_count {
            set_education(
                &ctx,
                basic,
                EduLevel::Primary,
                door + vec2(pass as f32, 0.0),
            );
            tiered_pass(&mut ctx.g);
            if !ctx.g.world.companies[office].workers.0.is_empty() {
                break;
            }
            assert!(ctx
                .g
                .read::<JobTiers>()
                .continuation
                .as_ref()
                .unwrap()
                .applicant
                .is_some());
        }
        assert_eq!(ctx.g.world.companies[office].workers.0, [nearest.unwrap()]);
    }

    #[test]
    fn p1a_demand_bootstrap_and_ema_cadence() {
        // Legacy matcher: the demand drivers here count legacy vacancies and hand-built rosters.
        let mut ctx = TestCtx::new_legacy();
        *ctx.g.write::<GameTime>() = GameTime::new(Tick(DEMAND_OFFSET_TICKS - 2));
        ctx.tick_fast();
        assert!(ctx.g.read::<ZoneDemand>().values.is_empty());
        ctx.tick_fast();
        assert!(ZoneDemand::due(ctx.g.get_tick()));
        let first = ctx.g.read::<ZoneDemand>().values.clone();
        assert_eq!(first.get(&ZoneKind::Residential), Some(&40.0));
        assert_eq!(first.get(&ZoneKind::Industrial), Some(&30.0));
        assert_eq!(first.get(&ZoneKind::Commercial), Some(&0.0));
        assert_eq!(first.get(&ZoneKind::Office), Some(&0.0));

        let house = home(&ctx, 1);
        let off_tick = DEMAND_INTERVAL_TICKS + DEMAND_OFFSET_TICKS - 1;
        assert!(!ZoneDemand::due(off_tick));
        assert_eq!(sample_at(&mut ctx.g, off_tick), first);
        let smoothed = sample(&mut ctx.g, 2);
        spawn_human(&mut ctx.g, house).unwrap();
        ctx.g.write::<ZoneDemand>().values.clear();
        let raw = sample(&mut ctx.g, 3);
        assert_eq!(raw[&ZoneKind::Residential], 40.0 - K_JOBS * 10.0);
        assert!(raw[&ZoneKind::Office] > 0.0);
        assert_eq!(smoothed[&ZoneKind::Industrial], 30.0);
        let expected = 40.0 - 0.2 * K_VAC * 10.0;
        assert!((smoothed[&ZoneKind::Residential] - expected).abs() < 0.00001);

        ctx.g
            .write::<Residences>()
            .by_building
            .get_mut(&house)
            .unwrap()
            .capacity = 1_000;
        ctx.g.write::<ZoneDemand>().values.clear();
        assert_eq!(sample(&mut ctx.g, 4)[&ZoneKind::Residential], -100.0);
    }

    #[test]
    fn industrial_bootstrap_counts_only_industrial_growables() {
        let mut ctx = TestCtx::new_fast();
        company(&mut ctx, "bakery", 5);
        company(&mut ctx, "commercial-l1", 4);
        company(&mut ctx, "office-l1", 6);
        let goods_shortfall = K_GOODS * shortfall_norm(2.0 / f64::from(HOURS_PER_DAY), 0.0);
        assert_eq!(
            sample(&mut ctx.g, 1)[&ZoneKind::Industrial],
            I_BASE + goods_shortfall
        );

        for _ in 0..I_BOOTSTRAP_COMPANIES {
            company(&mut ctx, "industrial-l1", 6);
        }
        ctx.g.write::<ZoneDemand>().values.clear();
        assert_eq!(
            sample(&mut ctx.g, 2)[&ZoneKind::Industrial],
            goods_shortfall
        );
    }

    #[test]
    fn demand_drivers_store_signed_terms_before_smoothing() {
        use ZoneKind::{Commercial, Industrial, Office, Residential};

        // Legacy matcher: the demand drivers here count legacy vacancies and hand-built rosters.
        let mut ctx = TestCtx::new_legacy();
        assert!(ctx.g.read::<ZoneDemand>().drivers(Residential).is_none());
        sample(&mut ctx.g, 1);
        assert!(ctx.g.read::<ZoneDemand>().top_driver(Office).is_none());

        let house = home(&ctx, 4);
        spawn_human(&mut ctx.g, house).unwrap();
        ctx.g.write::<Budget>().set_tax_rate(Residential, 190);
        ctx.g.write::<Budget>().set_tax_rate(Office, 290);
        let values = sample(&mut ctx.g, 2);
        let demand = ctx.g.read::<ZoneDemand>();
        assert_eq!(
            demand.drivers(Residential),
            Some(&DemandDrivers {
                base: R_BASE,
                jobs: -K_JOBS * 10.0,
                vacancies: -K_VAC * 30.0,
                tax: -K_TAX * 10.0,
                ..Default::default()
            })
        );
        assert!(demand.drivers(Commercial).unwrap().shortfall > 0.0);
        assert_eq!(
            demand.drivers(Industrial).unwrap().unemployment,
            K_UNEMP * 10.0
        );
        assert_eq!(
            demand.top_driver(Office),
            Some((DemandDriver::Tax, -K_TAX * 20.0))
        );
        assert_eq!(
            values[&Office],
            DEMAND_EMA_ALPHA * (K_UNEMP / 3.0 * 10.0 - K_TAX * 20.0)
        );

        let encoded = Bincode::encode(&*demand).unwrap();
        let decoded: ZoneDemand = Bincode::decode(&encoded).unwrap();
        assert_eq!(demand.drivers, decoded.drivers);
        assert_eq!(demand.values, decoded.values);
    }

    #[test]
    fn p1a_demand_deterministic_two_runs() {
        fn trajectory() -> Vec<BTreeMap<ZoneKind, f32>> {
            // Legacy matcher: the demand drivers here count legacy vacancies and hand-built rosters.
            let mut ctx = TestCtx::new_legacy();
            let initial = sample(&mut ctx.g, 1);
            let house = home(&ctx, 1);
            let human = spawn_human(&mut ctx.g, house).unwrap();
            let industrial = company(&mut ctx, "industrial-l1", 6);
            let road = road_at(&ctx, vec3(220.0, 100.0, 0.0));
            let commercial =
                company_at(&mut ctx, "commercial-l1", 4, vec2(220.0, 130.0), Some(road));
            company(&mut ctx, "office-l1", 6);
            let jobs = ItemID::new("job-opening");
            let seller = SoulID::GoodsCompany(industrial);
            {
                let mut market = ctx.g.write::<Market>();
                market.produce(seller, jobs, 6);
                market.sell(seller, vec2(150.0, 125.0), jobs, 2, 0);
            }
            let unstaffed = sample(&mut ctx.g, 2);
            let unstaffed_industrial = *ctx
                .g
                .read::<ZoneDemand>()
                .drivers(ZoneKind::Industrial)
                .unwrap();
            let (world, res) = ctx.g.world_res();
            market_update(world, res);
            assert!(world.get(human).unwrap().work.is_none());
            let pending_hire = sample(&mut ctx.g, 3);
            let pending_industrial = *ctx
                .g
                .read::<ZoneDemand>()
                .drivers(ZoneKind::Industrial)
                .unwrap();
            let (world, _) = ctx.g.world_res();
            let hired = world.companies[industrial].workers.0.pop().unwrap();
            world.companies[commercial].workers.0.push(hired);
            crate::tests::reseat(&ctx.g);
            let staffed = sample(&mut ctx.g, 4);

            let raw_residential = 40.0 + K_JOBS * 10.0;
            let first_ema = 40.0 + 0.2 * (raw_residential - 40.0);
            let second_ema = first_ema + 0.2 * (raw_residential - first_ema);
            assert_eq!(unstaffed[&ZoneKind::Residential], first_ema);
            assert_eq!(pending_hire[&ZoneKind::Residential], second_ema);
            assert!(unstaffed[&ZoneKind::Office] > 0.0);
            assert!(
                (pending_hire[&ZoneKind::Office] - 0.8 * unstaffed[&ZoneKind::Office]).abs()
                    < 0.00001
            );
            assert!(pending_industrial.shortfall < unstaffed_industrial.shortfall);
            assert!(pending_industrial.unemployment < unstaffed_industrial.unemployment);
            let raw_industrial = pending_industrial.base
                + pending_industrial.shortfall
                + pending_industrial.unemployment;
            let prior_industrial = unstaffed[&ZoneKind::Industrial];
            assert_eq!(
                pending_hire[&ZoneKind::Industrial],
                prior_industrial + DEMAND_EMA_ALPHA * (raw_industrial - prior_industrial)
            );
            assert!(staffed[&ZoneKind::Commercial] < pending_hire[&ZoneKind::Commercial]);
            vec![initial, unstaffed, pending_hire, staffed]
        }

        assert_eq!(trajectory(), trajectory());
    }

    #[test]
    fn econ_food_zoned_shops_can_supply_a_town_at_routine_utilization() {
        let _ctx = TestCtx::new_fast();
        let company = GoodsCompanyID::new("commercial-l1").prototype();
        let recipe = company.recipe.as_ref().unwrap();
        let shops = 20.0;
        let batches = shops * TICKS_PER_HOUR as f64 / recipe.batch_ticks();
        let amount = |id| {
            f64::from(
                recipe
                    .production
                    .iter()
                    .find(|item| item.id == id)
                    .unwrap()
                    .amount,
            )
        };
        let packages = amount(shelf_delivery_item()) * batches * SHELF_TARGET_UTILIZATION;
        let direct_retail =
            amount(ItemID::new("retail-goods")) * batches * SHELF_TARGET_UTILIZATION;
        let [food_per_package, goods_per_package] = shelf_delivery_units(1).map(f64::from);
        let population = 2_500.0;
        let groceries = population * TICKS_PER_HOUR as f64 / FOOD_UNIT_TICKS as f64;
        let goods = population * TICKS_PER_HOUR as f64 / GOODS_UNIT_TICKS as f64;
        let required =
            groceries / food_per_package + (goods - direct_retail).max(0.0) / goods_per_package;
        assert!(
            packages >= required,
            "{packages} wholesale packages/h < {required}"
        );
    }

    #[test]
    fn econ_food_counts_packages_as_shared_shelf_capacity() {
        // 240 residents need twenty groceries and ten retail goods
        // per hour. Ten packages cover either shelf on its own.
        let mut rates = super::CompanyRates {
            shelf_packages_supply: 10.0,
            ..Default::default()
        };
        assert!(rates.retail_shortfall(240, [0, 0]) > 0.0);
        rates.retail_supply = 10.0;
        assert!(rates.retail_shortfall(240, [0, 0]) < 0.0);
    }

    #[test]
    fn econ_food_stocked_shops_budget_wholesale_for_expected_sales() {
        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 12);
        for _ in 0..12 {
            spawn_human(&mut ctx.g, house).unwrap();
        }
        let shop = company(&mut ctx, "commercial-l1", 12);
        let industry = company(&mut ctx, "industrial-l1", 18);
        for (id, staff) in [(shop, 12), (industry, 6)] {
            ctx.g.world.companies[id].workers.0 = vec![crate::HumanID::default(); staff];
        }
        let seller = SoulID::GoodsCompany(shop);
        let mut market = ctx.g.write::<Market>();
        for (item, capacity) in crate::souls::household::household_items()
            .into_iter()
            .zip([432, 12])
        {
            market.produce(seller, item, capacity as i32);
            market.sell(seller, Vec2::ZERO, item, capacity, capacity);
        }
        drop(market);
        sample(&mut ctx.g, 1);
        let demand = ctx.g.read::<ZoneDemand>();
        assert!(demand.drivers(ZoneKind::Industrial).unwrap().shortfall < 0.0);
    }

    #[test]
    fn econ_food_stocked_shop_across_a_walk_break_does_not_cover_homes() {
        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 6);
        for _ in 0..6 {
            spawn_human(&mut ctx.g, house).unwrap();
        }
        ctx.build_roads(&[vec3(100.0, 260.0, 0.0), vec3(300.0, 260.0, 0.0)]);
        let road = road_at(&ctx, vec3(200.0, 260.0, 0.0));
        let shop = company_at(
            &mut ctx,
            "commercial-l1",
            12,
            vec2(200.0, 280.0),
            Some(road),
        );
        ctx.g.world.companies[shop].workers.0 = vec![crate::HumanID::default(); 12];
        let seller = SoulID::GoodsCompany(shop);
        let groceries = ItemID::new("groceries");
        let mut market = ctx.g.write::<Market>();
        market.produce(seller, groceries, 432);
        market.sell(seller, vec2(200.0, 280.0), groceries, 432, 432);
        drop(market);

        sample(&mut ctx.g, 1);
        assert!(
            ctx.g
                .read::<ZoneDemand>()
                .drivers(ZoneKind::Commercial)
                .unwrap()
                .shortfall
                > 5.0
        );
        ctx.build_roads(&[vec3(300.0, 100.0, 0.0), vec3(300.0, 260.0, 0.0)]);
        sample(&mut ctx.g, 2);
        assert!(
            ctx.g
                .read::<ZoneDemand>()
                .drivers(ZoneKind::Commercial)
                .unwrap()
                .shortfall
                < 0.0
        );
    }

    #[test]
    fn e1_fix2_commercial_demand_uses_the_largest_sku_shortfall() {
        for (groceries_supply, retail_supply) in [(30.0, 0.0), (0.0, 30.0)] {
            let rates = super::CompanyRates {
                groceries_supply,
                retail_supply,
                ..Default::default()
            };
            assert_eq!(rates.retail_shortfall(100, [0, 0]), 100.0);
        }
        let rates = super::CompanyRates {
            groceries_supply: 30.0,
            retail_supply: 30.0,
            ..Default::default()
        };
        assert!(rates.retail_shortfall(100, [0, 0]) < 0.0);
        assert!(rates.retail_shortfall(100, [0, 1]) > 0.0);
    }

    fn door_distance_fixture(seed: u64, count: usize, spread: f32) -> Vec<Vec3> {
        // A small LCG keeps the fixture reproducible without a rand dependency.
        let mut state = seed;
        let mut next = move || {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (state >> 40) as f32 / (1u64 << 24) as f32
        };
        (0..count)
            .map(|_| vec3(next() * spread, next() * spread, next() * 12.0 - 6.0))
            .collect()
    }

    #[test]
    fn scale_s2_door_grid_matches_measuring_every_door() {
        let spread_fixture = |seed, count, spread| door_distance_fixture(seed, count, spread);
        let line: Vec<Vec3> = (0..500).map(|i| vec3(37.0 * i as f32, 90.0, 0.0)).collect();
        let column: Vec<Vec3> = (0..300)
            .map(|i| vec3(-20.0, 11.0 * i as f32, 3.0))
            .collect();
        let one_door: Vec<Vec3> = vec![vec3(250.0, 250.0, 1.0); 300];
        let fixtures = [
            spread_fixture(1, 1, 500.0),
            spread_fixture(2, 127, 500.0),
            spread_fixture(3, 128, 500.0),
            spread_fixture(4, 129, 4000.0),
            spread_fixture(5, 400, 300.0),
            spread_fixture(6, 400, 6000.0),
            spread_fixture(7, 3000, 2500.0),
            line,
            column,
            one_door,
        ];
        for (fixture, mut doors) in fixtures.into_iter().enumerate() {
            let spread = 1000.0 + 500.0 * fixture as f32;
            // Two shops on the same door and one shop far from the rest.
            doors.push(doors[0]);
            doors.push(vec3(spread * 8.0, -spread * 3.0, 0.0));
            let mut set = DoorSet::default();
            for &door in &doors {
                set.push(door);
            }
            set.index();
            assert_eq!(
                set.grid.is_some(),
                doors.len() >= DoorSet::GRID_MIN_DOORS,
                "fixture {fixture}"
            );
            let queries = door_distance_fixture(fixture as u64 + 100, 300, spread * 1.5)
                .into_iter()
                .map(|q| q - vec3(spread * 0.25, spread * 0.25, 0.0))
                .chain(doors.iter().copied())
                .chain([
                    vec3(1.0e5, 1.0e5, 0.0),
                    vec3(-3.0e4, 2.0e4, 5.0),
                    Vec3::ZERO,
                ]);
            for query in queries {
                let exact = doors
                    .iter()
                    .map(|door| door.distance2(query))
                    .fold(f32::INFINITY, f32::min);
                assert_eq!(
                    set.nearest_distance2(query).to_bits(),
                    exact.to_bits(),
                    "fixture {fixture} ({} doors), query {query:?}",
                    doors.len()
                );
            }
        }
    }

    #[test]
    fn scale_s2_door_components_are_cached_per_topology_and_follow_edits() {
        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 4);
        ctx.build_roads(&[vec3(100.0, 260.0, 0.0), vec3(300.0, 260.0, 0.0)]);
        let road = road_at(&ctx, vec3(200.0, 260.0, 0.0));
        let shop = company_at(
            &mut ctx,
            "commercial-l1",
            12,
            vec2(200.0, 280.0),
            Some(road),
        );
        let shop_building = ctx.g.world.companies[shop].comp.building;
        let mut walking = WalkingComponents::default();
        let components = |walking: &mut WalkingComponents, ctx: &TestCtx| {
            let map = ctx.g.map();
            let at = |walking: &mut WalkingComponents, id| {
                let building = map.get(id).unwrap();
                let cached = walking.door_component(&map, building);
                let uncached = WalkingComponents::default().component_at(&map, building.door_pos);
                // Labels name the first lane resolved, so compare the partition.
                assert_eq!(cached.is_some(), uncached.is_some());
                cached
            };
            (at(walking, house), at(walking, shop_building))
        };

        let (home_side, shop_side) = components(&mut walking, &ctx);
        assert_ne!(home_side, shop_side, "the streets are not joined yet");
        assert_eq!(walking.door_scans, 2);
        // Same topology: both doors come from the cache.
        assert_eq!(components(&mut walking, &ctx), (home_side, shop_side));
        assert_eq!(walking.door_scans, 2);

        // Joining the streets bumps the walking topology: nothing may be served
        // from before the edit.
        ctx.build_roads(&[vec3(300.0, 100.0, 0.0), vec3(300.0, 260.0, 0.0)]);
        let (home_side, shop_side) = components(&mut walking, &ctx);
        assert_eq!(home_side, shop_side, "the streets are joined");
        // A door's lane is looked up again only when the edit can have changed it.
        assert!((2..=4).contains(&walking.door_scans));
        let scans = walking.door_scans;
        assert_eq!(components(&mut walking, &ctx), (home_side, shop_side));
        assert_eq!(walking.door_scans, scans);
    }

    #[test]
    fn scale_s2_door_cache_follows_a_moved_door() {
        let mut ctx = TestCtx::new_fast();
        let house = home(&ctx, 4);
        let mut walking = WalkingComponents::default();
        let mut building = ctx.g.map().get(house).unwrap().clone();
        walking.door_component(&ctx.g.map(), &building);
        assert_eq!(walking.door_scans, 1);
        // The same building at another door position is a new lookup.
        building.door_pos += vec3(40.0, 0.0, 0.0);
        walking.door_component(&ctx.g.map(), &building);
        assert_eq!(walking.door_scans, 2);
        walking.door_component(&ctx.g.map(), &building);
        assert_eq!(walking.door_scans, 2);
    }

    /// Four streets of 200 m roads, joined at one end, with a house on every lot
    /// but the last `spare`.
    fn walking_city(spare: usize) -> (TestCtx, Vec<BuildingID>, Vec<crate::map::LotID>) {
        walking_city_at(TestCtx::new_fast(), Vec3::ZERO, spare)
    }

    fn walking_city_at(
        mut ctx: TestCtx,
        offset: Vec3,
        spare: usize,
    ) -> (TestCtx, Vec<BuildingID>, Vec<crate::map::LotID>) {
        for y in [100.0, 300.0, 500.0, 700.0] {
            let street: Vec<_> = (0..=4)
                .map(|i| vec3(100.0 + 200.0 * i as f32, y, 0.0) + offset)
                .collect();
            ctx.build_roads(&street);
        }
        let side: Vec<_> = (0..=3)
            .map(|i| vec3(900.0, 100.0 + 200.0 * i as f32, 0.0) + offset)
            .collect();
        ctx.build_roads(&side);
        let mut lots: Vec<_> = ctx.g.map().lots().keys().collect();
        let spare_lots = lots.split_off(lots.len() - spare);
        let mut homes = Vec::new();
        for lot in lots {
            let Some(house) = ctx.g.map_mut().build_house(lot) else {
                continue;
            };
            ctx.g.write::<BuildingInfos>().insert(house);
            crate::souls::residence::on_house_built(&ctx.g, house);
            ctx.g.write::<Residences>().by_building.insert(
                house,
                Residence {
                    prototype: ResidencePrototypeID::new("residence-low-l1"),
                    density: Density::Low,
                    level: 1,
                    capacity: 1,
                },
            );
            spawn_human(&mut ctx.g, house).unwrap();
            homes.push(house);
        }
        (ctx, homes, spare_lots)
    }

    fn warm_up(ctx: &mut TestCtx, ticks: usize) {
        for _ in 0..ticks {
            let (world, resources) = ctx.g.world_res();
            market_update(world, resources);
        }
    }

    #[test]
    fn scale_s2_demand_sample_finds_every_home_door_already_resolved() {
        let (mut ctx, homes, spare_lots) = walking_city(1);
        let spare_lot = spare_lots[0];
        let warm = WalkingComponents::WARM_HOMES_PER_TICK;
        assert!(
            homes.len() > warm && homes.len() <= 2 * warm,
            "{} homes",
            homes.len()
        );
        let scans = |ctx: &TestCtx| ctx.g.read::<WalkingComponents>().door_scans;
        assert_eq!(scans(&ctx), 0);
        // A tick resolves a bounded number of residences, in building order.
        let (world, resources) = ctx.g.world_res();
        market_update(world, resources);
        assert_eq!(scans(&ctx), warm as u64);
        for _ in 0..3 {
            let (world, resources) = ctx.g.world_res();
            market_update(world, resources);
        }
        // The second tick finishes the pass and later ticks only find hits.
        let resolved = scans(&ctx);
        assert_eq!(resolved, homes.len() as u64);
        // The sample no longer measures any home.
        sample(&mut ctx.g, 1);
        assert_eq!(scans(&ctx), resolved);

        // The finished pass leaves nothing to do on later ticks.
        for _ in 0..3 {
            let (world, resources) = ctx.g.world_res();
            market_update(world, resources);
        }
        assert_eq!(scans(&ctx), resolved);
        assert!(ctx.g.read::<WalkingComponents>().warm_done.is_some());

        // A new residence restarts the pass; cached homes cost no budget, so the
        // pass reaches that home at once and resolves only that door.
        let newest = ctx
            .g
            .map_mut()
            .build_house(spare_lot)
            .expect("the spare lot");
        ctx.g.write::<BuildingInfos>().insert(newest);
        ctx.g.write::<Residences>().by_building.insert(
            newest,
            Residence {
                prototype: ResidencePrototypeID::new("residence-low-l1"),
                density: Density::Low,
                level: 1,
                capacity: 1,
            },
        );
        for expected in [resolved + 1; 3] {
            let (world, resources) = ctx.g.world_res();
            market_update(world, resources);
            assert_eq!(scans(&ctx), expected);
        }
        assert!(ctx.g.read::<WalkingComponents>().warm_done.is_some());
        let resolved = resolved + 1;

        // An edit far from most homes re-resolves only the homes it can reach.
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(100.0, 700.0, 0.0)]);
        warm_up(&mut ctx, 4);
        let rescanned = scans(&ctx) - resolved;
        let reachable = {
            let map = ctx.g.map();
            homes
                .iter()
                .filter(|&&home| map.get(home).unwrap().door_pos.x < 400.0)
                .count() as u64
        };
        assert!(
            (1..=reachable).contains(&rescanned),
            "{rescanned} of {} homes, {reachable} within reach",
            homes.len()
        );
        assert!(ctx.g.read::<WalkingComponents>().warm_done.is_some());
    }

    /// What a walking lookup says about every home, from nothing cached.
    fn fresh_doors(ctx: &TestCtx, homes: &[BuildingID]) -> Vec<(Option<LaneID>, Option<LaneID>)> {
        let map = ctx.g.map();
        let mut walking = WalkingComponents::default();
        homes
            .iter()
            .map(|&home| {
                let building = map.get(home).unwrap();
                (
                    map.nearest_lane(building.door_pos, LaneKind::Walking, None),
                    walking.door_component(&map, building),
                )
            })
            .collect()
    }

    /// Asserts that the doors the running caches hold are the ones a fresh lookup finds.
    fn assert_doors_match_fresh(ctx: &mut TestCtx, homes: &[BuildingID], what: &str) {
        let fresh = fresh_doors(ctx, homes);
        let map = ctx.g.map();
        let mut walking = ctx.g.write::<WalkingComponents>();
        let cached: Vec<_> = homes
            .iter()
            .map(|&home| {
                let building = map.get(home).unwrap();
                let component = walking.door_component(&map, building);
                (walking.doors[&home].lane, component)
            })
            .collect();
        for (index, (cached, fresh)) in cached.iter().zip(&fresh).enumerate() {
            assert_eq!(cached.0, fresh.0, "{what}: the lane of home {index}");
        }
        // Components are named by the lane found first, so compare the partition.
        for (a, ca) in cached.iter().enumerate() {
            for (b, cb) in cached.iter().enumerate() {
                assert_eq!(
                    ca.1 == cb.1,
                    fresh[a].1 == fresh[b].1,
                    "{what}: homes {a} and {b} share a component"
                );
            }
        }
    }

    #[test]
    fn scale_s2b_cached_door_lanes_match_a_fresh_lookup_through_every_kind_of_edit() {
        let (mut ctx, homes, _) = walking_city(1);
        warm_up(&mut ctx, 4);
        assert_doors_match_fresh(&mut ctx, &homes, "warm");

        // Roads far from, beside, across and joining the city; whichever the map
        // accepts splits streets, reshapes junctions or leaves lanes alone.
        let candidates = [
            ([1300.0, 100.0], [1500.0, 100.0]),
            ([900.0, 100.0], [1300.0, 100.0]),
            ([100.0, 200.0], [500.0, 200.0]),
            ([300.0, 100.0], [300.0, 300.0]),
            ([500.0, 300.0], [500.0, 500.0]),
            ([100.0, 400.0], [900.0, 400.0]),
            ([100.0, 100.0], [100.0, 700.0]),
            ([700.0, 500.0], [700.0, 700.0]),
            ([100.0, 600.0], [700.0, 600.0]),
            ([100.0, 100.0], [900.0, 700.0]),
            ([500.0, 100.0], [900.0, 300.0]),
            ([300.0, 700.0], [300.0, 900.0]),
        ];
        let mut built = Vec::new();
        for (from, to) in candidates {
            let before = ctx.g.map().roads().len();
            ctx.build_roads(&[vec3(from[0], from[1], 0.0), vec3(to[0], to[1], 0.0)]);
            if ctx.g.map().roads().len() == before {
                continue;
            }
            built.push(vec3((from[0] + to[0]) * 0.5, (from[1] + to[1]) * 0.5, 0.0));
            warm_up(&mut ctx, 4);
            assert_doors_match_fresh(&mut ctx, &homes, &format!("road {from:?} to {to:?}"));
        }
        assert!(built.len() >= 4, "only {} roads were accepted", built.len());
        for middle in built.into_iter().rev() {
            let ProjectKind::Road(road) = ctx.g.map().project(middle, 2.0, ProjectFilter::ROAD).kind
            else {
                continue;
            };
            if ctx.g.map_mut().remove_road(road).is_some() {
                warm_up(&mut ctx, 4);
                assert_doors_match_fresh(&mut ctx, &homes, &format!("road at {middle:?} removed"));
            }
        }
    }

    #[test]
    fn scale_s2b_door_cache_does_not_grow_with_building_churn() {
        let (mut ctx, _, spare_lots) = walking_city(41);
        warm_up(&mut ctx, 4);
        for lot in spare_lots {
            let house = ctx.g.map_mut().build_house(lot).expect("a spare lot");
            ctx.g.write::<BuildingInfos>().insert(house);
            ctx.g.write::<Residences>().by_building.insert(
                house,
                Residence {
                    prototype: ResidencePrototypeID::new("residence-low-l1"),
                    density: Density::Low,
                    level: 1,
                    capacity: 1,
                },
            );
            warm_up(&mut ctx, 1);
            ctx.g.write::<Residences>().by_building.remove(&house);
            ctx.g.map_mut().remove_building(house).expect("the new house");
            warm_up(&mut ctx, 1);
            let cached = ctx.g.read::<WalkingComponents>().doors.len();
            let buildings = ctx.g.map().buildings().len();
            assert!(
                cached <= buildings,
                "{cached} doors for {buildings} buildings, on fixed streets"
            );
        }
    }

    fn drivers_of(sim: &Simulation) -> Vec<DemandDrivers> {
        let demand = sim.read::<ZoneDemand>();
        [
            ZoneKind::Residential,
            ZoneKind::Commercial,
            ZoneKind::Industrial,
            ZoneKind::Office,
        ]
        .map(|zone| *demand.drivers(zone).unwrap())
        .to_vec()
    }

    #[test]
    fn scale_s2b_a_sample_right_after_an_edit_is_exact_and_resolves_only_what_the_edit_reaches() {
        let (mut ctx, homes, _) = walking_city(1);
        warm_up(&mut ctx, 4);
        let scans = |ctx: &TestCtx| ctx.g.read::<WalkingComponents>().door_scans;
        let warmed = scans(&ctx);
        assert_eq!(warmed, homes.len() as u64);

        // The edit lands in the tick of the sample: nothing warms in between.
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(100.0, 700.0, 0.0)]);
        sample(&mut ctx.g, 1);
        let resolved = scans(&ctx) - warmed;
        assert!(
            resolved < homes.len() as u64,
            "the sample resolved {resolved} of {} homes",
            homes.len()
        );
        let sampled = drivers_of(&ctx.g);

        // The same sample from nothing cached gives the same numbers.
        *ctx.g.write::<WalkingComponents>() = WalkingComponents::default();
        sample(&mut ctx.g, 1);
        assert_eq!(drivers_of(&ctx.g), sampled);
    }

    #[test]
    fn scale_s2c_remote_road_batch_leaves_city_doors_and_components_warm_on_demand_tick() {
        use crate::map::{LanePatternBuilder, MapProject};
        use crate::WorldCommand;

        let mut ctx = TestCtx::new_fast();
        ctx.g = Simulation::new_authored_flat(4, 0).unwrap();
        let (mut ctx, homes, _) = walking_city_at(ctx, vec3(350.0, 350.0, 10.0), 1);
        for y in [500.0, 900.0] {
            for x in [550.0, 950.0, 1300.0] {
                ctx.g.apply_commands(&[WorldCommand::ZonePaint {
                    area: OBB::new(vec2(x, y), Vec2::X, 384.0, 384.0),
                    kind: Some(ZoneKind::Residential),
                    density: Density::Low,
                }]);
            }
        }
        assert!(!ctx.g.read::<crate::map::ZoneGrid>().cells().is_empty());
        for i in homes.len()..2_000 {
            let home = homes[i % homes.len()];
            ctx.g
                .write::<Residences>()
                .by_building
                .get_mut(&home)
                .unwrap()
                .capacity += 1;
            spawn_human(&mut ctx.g, home).unwrap();
        }
        assert_eq!(ctx.g.world.humans.len(), 2_000);
        let snapshot = Bincode::encode(&ctx.g).unwrap();
        ctx.g = Bincode::decode(&snapshot).unwrap();
        let mut cold: Simulation = Bincode::decode(&snapshot).unwrap();
        *cold.write::<WalkingComponents>() = WalkingComponents::default();
        let work = |sim: &Simulation| {
            let walking = sim.read::<WalkingComponents>();
            (walking.door_scans, walking.flooded_lanes, walking.door_candidates)
        };
        let before = work(&ctx.g);
        assert_eq!(before.0, homes.len() as u64);

        let command = |x, y| WorldCommand::MapMakeConnection {
            from: MapProject {
                pos: vec3(x, y, 10.0),
                kind: ProjectKind::Ground,
            },
            to: MapProject {
                pos: vec3(x + 40.0, y, 10.0),
                kind: ProjectKind::Ground,
            },
            inter: None,
            pat: LanePatternBuilder::default().build(),
        };
        let commands = [command(60.0, 60.0), command(1700.0, 1500.0)];
        let before_roads = ctx.g.map().roads().len();
        let mut schedule = Simulation::schedule();
        schedule.retain_systems(|name| matches!(name, "market_update" | "demand_update"));
        for sim in [&mut ctx.g, &mut cold] {
            sim.write::<GameTime>().tick.0 = DEMAND_OFFSET_TICKS - 1;
            sim.tick(&mut schedule, &commands);
            assert_eq!(sim.map().roads().len(), before_roads + 2);
            assert!(sim.read::<ZoneDemand>().has_sample());
        }
        assert_eq!(cold.hashes(), ctx.g.hashes());
        assert_eq!(drivers_of(&cold), drivers_of(&ctx.g));
        assert_eq!(
            work(&ctx.g),
            before,
            "the remote edits touched no city doors or walking turns"
        );
    }

    #[test]
    fn scale_s2c_door_edits_cover_the_nearest_lane_search_beyond_both_rings() {
        let ctx = TestCtx::new_fast();
        let home = home(&ctx, 4);
        let mut door = ctx.g.map().get(home).unwrap().clone();
        door.door_pos = vec3(440.0, 470.0, 0.0);
        let mut walking = WalkingComponents::default();
        let cache_door = |walking: &mut WalkingComponents| {
            let map = ctx.g.map();
            walking.door_component(&map, &door);
            let (lane, ring) = map.nearest_lane_with_ring(door.door_pos, LaneKind::Walking, None);
            assert_eq!(ring, Map::NEAREST_LANE_RINGS.len());
            assert_eq!(walking.doors[&home].lane, lane);
            lane.unwrap()
        };
        let before = cache_door(&mut walking);
        ctx.build_roads(&[vec3(330.0, 280.0, 0.0), vec3(480.0, 280.0, 0.0)]);
        assert_ne!(cache_door(&mut walking), before);
        assert_eq!(walking.door_scans, 2);
    }

    #[test]
    fn scale16b_curb_upgrade_refreshes_the_occupied_street_before_sampling() {
        use crate::map::road_edit::{
            preview_road_edit, road_edit_stamp, RoadEditPreview, RoadEditRequest, RoadUpgrade,
        };
        use crate::map::{LanePatternBuilder, MapProject, RoadSides};
        use crate::world_command::{CommandOutcomes, PrepareBudget, WorldCommand};

        let mut ctx = TestCtx::new_fast();
        // Legacy hiring: this fixture seats workers by hand, and a hand-staffed
        // roster is not in the tiered job book the save validation checks
        // (P10-A).
        ctx.g.deactivate_households();
        let pattern = LanePatternBuilder::new().sidewalk_sides(RoadSides::Left);
        ctx.g.apply_commands([&WorldCommand::MapMakeConnection {
            from: MapProject::ground(vec3(100.0, 100.0, 0.0)),
            to: MapProject::ground(vec3(300.0, 100.0, 0.0)),
            inter: None,
            pat: pattern.build(),
        }]);
        let road = road_at(&ctx, vec3(200.0, 100.0, 0.0));
        let house = ctx.build_house_near(vec2(190.0, 120.0));
        spawn_human(&mut ctx.g, house).unwrap();
        ctx.build_roads(&[vec3(100.0, 200.0, 0.0), vec3(300.0, 200.0, 0.0)]);
        let shop_road = road_at(&ctx, vec3(200.0, 200.0, 0.0));
        let shop = company_at(
            &mut ctx,
            "commercial-l1",
            12,
            vec2(200.0, 225.0),
            Some(shop_road),
        );
        let seller = SoulID::GoodsCompany(shop);
        let groceries = ItemID::new("groceries");
        {
            let mut market = ctx.g.write::<Market>();
            market.produce(seller, groceries, 432);
            market.sell(seller, vec2(200.0, 225.0), groceries, 432, 432);
        }

        warm_up(&mut ctx, 4);
        sample(&mut ctx.g, 1);
        let sidewalk = ctx.g.read::<WalkingComponents>().doors[&house]
            .lane
            .unwrap();
        assert_eq!(ctx.g.map().lanes()[sidewalk].parent, road);

        let mut budget = PrepareBudget::for_preview(4_194_304);
        let expected = road_edit_stamp(&ctx.g, road, &mut budget).unwrap();
        let change = RoadUpgrade::Replace(pattern.sidewalks(false).build());
        let request = RoadEditRequest::Upgrade {
            road,
            expected,
            change: change.clone(),
        };
        let RoadEditPreview::Upgrade(preview) =
            preview_road_edit(&ctx.g, &request, &mut budget).unwrap()
        else {
            panic!("expected a curb upgrade");
        };
        assert!(preview.projected_topology.is_none());
        ctx.g.apply_commands([&WorldCommand::MapUpgradeRoad {
            road,
            expected,
            change,
            quote: preview.quote,
        }]);
        assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
        assert!(ctx.g.map().get(sidewalk).is_none());
        let fresh = fresh_doors(&ctx, &[house])[0].0.unwrap();
        assert_eq!(ctx.g.map().lanes()[fresh].parent, shop_road);

        let mut loaded: Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        let resumed = sample(&mut loaded, 2);
        assert_eq!(sample(&mut ctx.g, 2), resumed);
        assert_eq!(drivers_of(&ctx.g), drivers_of(&loaded));
        assert_doors_match_fresh(&mut ctx, &[house], "sidewalk removed");
        assert_eq!(ctx.g.hashes(), loaded.hashes());
    }

    #[test]
    fn scale_s2b_a_sample_right_after_a_load_resolves_nothing_and_matches_the_uninterrupted_run() {
        let (mut ctx, homes, _) = walking_city(1);
        warm_up(&mut ctx, 4);
        let mut loaded: Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        let scans = |sim: &Simulation| sim.read::<WalkingComponents>().door_scans;
        // The load resolved every home; the first tick and the sample find them cached.
        assert_eq!(scans(&loaded), homes.len() as u64);
        let loaded_scans = scans(&loaded);
        let flooded = loaded.read::<WalkingComponents>().flooded_lanes;
        let (world, resources) = loaded.world_res();
        market_update(world, resources);
        sample(&mut loaded, 1);
        assert_eq!(scans(&loaded), loaded_scans);
        assert_eq!(loaded.read::<WalkingComponents>().flooded_lanes, flooded);

        warm_up(&mut ctx, 1);
        sample(&mut ctx.g, 1);
        assert_eq!(drivers_of(&loaded), drivers_of(&ctx.g));
    }
}
