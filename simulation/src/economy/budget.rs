pub use crate::economy::balance::DEFAULT_TAX_RATE_PERMILLE;
use crate::economy::income::DemandP10;
use crate::economy::Government;
use crate::map::districts::{DistrictID, Districts};
use crate::map::{Building, BuildingKind, Map, ZoneKind};
use crate::map_dynamic::{active_business, BuildingInfos};
use crate::souls::residence::Residences;
use crate::{utils::resources::Resources, World, INITIAL_TICK};
use prototypes::{
    try_prototype, GrowableCompanyID, Money, ServiceID, Tick, HOURS_PER_DAY, TICKS_PER_HOUR,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

pub const MAX_TAX_RATE_PERMILLE: u16 = 290;
pub const TICKS_PER_BUDGET_DAY: u64 = TICKS_PER_HOUR * HOURS_PER_DAY as u64;

const TAX_BASE_PER_LEVEL_DAY: Money = Money::new_bucks(200);
const ROAD_UPKEEP_PER_LANE_KM_DAY: f64 = 5.0;
const SPECIAL_BUILDING_UPKEEP_DIVISOR: i128 = 200;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum BudgetCategory {
    Construction,
    TradeImport,
    TradeExport,
    Tax(ZoneKind),
    RoadUpkeep,
    SpecialBuildingUpkeep,
    ServiceUpkeep,
    TransitFares,
    TransitUpkeep,
    StarterInfrastructure,
    MilestoneGrant,
    LandPurchase,
}

impl BudgetCategory {
    pub fn is_operating(self) -> bool {
        !matches!(
            self,
            Self::Construction
                | Self::StarterInfrastructure
                | Self::MilestoneGrant
                | Self::LandPurchase
        )
    }
}

#[derive(Default, Serialize, Deserialize)]
pub struct Budget {
    // Offsets changes to the game clock so accrual follows actual simulation ticks.
    clock_offset: i128,
    last_accrued_hour: u64,
    // Cumulative turnover can exceed the range of the treasury balance.
    days: BTreeMap<u64, BTreeMap<BudgetCategory, i128>>,
    tax_rates: BTreeMap<ZoneKind, u16>,
    // Keep fractions of an inner unit across hours so daily proration does not lose money.
    hourly_remainders: BTreeMap<BudgetCategory, i128>,
}

impl Budget {
    fn record(&mut self, day: u64, category: BudgetCategory, delta: Money) {
        if delta != Money::ZERO {
            *self
                .days
                .entry(day)
                .or_default()
                .entry(category)
                .or_default() += i128::from(delta.inner());
        }
    }

    /// Nonempty elapsed-day buckets, in the same inner units as `Money`.
    pub fn days(&self) -> &BTreeMap<u64, BTreeMap<BudgetCategory, i128>> {
        &self.days
    }

    /// Cumulative amount in the same inner units as `Money`.
    pub fn total(&self, category: BudgetCategory) -> i128 {
        self.days
            .values()
            .filter_map(|day| day.get(&category))
            .sum()
    }

    pub fn tax_rate(&self, zone: ZoneKind) -> u16 {
        if !zone.is_taxable() {
            return 0;
        }
        self.tax_rates
            .get(&zone)
            .copied()
            .unwrap_or(DEFAULT_TAX_RATE_PERMILLE)
    }

    pub fn set_tax_rate(&mut self, zone: ZoneKind, rate_permille: u16) {
        if zone.is_taxable() && rate_permille <= MAX_TAX_RATE_PERMILLE {
            self.tax_rates.insert(zone, rate_permille);
        }
    }

    pub(crate) fn shift_clock(&mut self, previous: Tick, next: Tick) {
        self.clock_offset += i128::from(previous.0) - i128::from(next.0);
    }

    pub(crate) fn elapsed_ticks(&self, tick: Tick) -> u64 {
        let elapsed = i128::from(tick.0) - i128::from(INITIAL_TICK) + self.clock_offset;
        elapsed.clamp(0, i128::from(u64::MAX)) as u64
    }

    /// Entry point for treasury transactions. Posts the signed change to both the
    /// treasury and the current day's budget ledger, with income positive.
    /// The hourly accrual path runs every tick and posts at the hour boundary,
    /// so its elapsed hour and the current elapsed tick resolve to the same day.
    pub(crate) fn apply(resources: &Resources, category: BudgetCategory, delta: Money) {
        if delta != Money::ZERO {
            let tick = resources.tick();
            let mut government = resources.write::<Government>();
            let mut budget = resources.write::<Self>();
            let day = budget_day(budget.elapsed_ticks(tick));
            budget.post(&mut government, day, category, delta);
        }
    }

    fn post(
        &mut self,
        government: &mut Government,
        day: u64,
        category: BudgetCategory,
        delta: Money,
    ) {
        let opening = government.money.inner();
        let closing = opening.saturating_add(delta.inner());
        government.money = Money::new_inner(closing);
        self.record(day, category, Money::new_inner(closing - opening));
    }

    fn accrue_hour(
        &mut self,
        government: &mut Government,
        day: u64,
        category: BudgetCategory,
        daily_numerator: i128,
        daily_divisor: i128,
    ) {
        let delta = self.hourly_delta(category, daily_numerator, daily_divisor);
        self.post(government, day, category, delta);
    }

    fn hourly_delta(
        &mut self,
        category: BudgetCategory,
        daily_numerator: i128,
        daily_divisor: i128,
    ) -> Money {
        let remainder = self.hourly_remainders.entry(category).or_default();
        let hourly_divisor = daily_divisor * i128::from(HOURS_PER_DAY);
        let numerator = daily_numerator + *remainder;
        *remainder = numerator % hourly_divisor;
        let delta = (numerator / hourly_divisor).clamp(i128::from(i64::MIN), i128::from(i64::MAX));
        Money::new_inner(delta as i64)
    }
}

fn budget_day(tick: u64) -> u64 {
    // Entries at the end of a day close that day's ledger.
    tick.saturating_sub(1) / TICKS_PER_BUDGET_DAY
}

/// Sample the live fleet once per elapsed tick after dispatch and boarding.
/// Settle accumulated road-service ticks, including dwell, at elapsed-hour boundaries.
pub fn accrue_transit_upkeep(world: &World, resources: &Resources) {
    use crate::economy::transit_stats::UpkeepAccrual;
    use crate::economy::TransitStats;
    use crate::map_dynamic::transit::{ServiceMode, TramTransit};
    use crate::map_dynamic::Transit;
    use crate::transportation::VehicleKind;

    let tick = resources.read::<Budget>().elapsed_ticks(resources.tick());
    let mut stats = resources.write::<TransitStats>();
    let (previous, pending) = match stats.upkeep {
        UpkeepAccrual::LegacyHour(hour) => (hour.saturating_mul(TICKS_PER_HOUR), 0),
        UpkeepAccrual::BusTicks { tick, pending } => (tick, pending),
    };
    if tick <= previous {
        return;
    }
    let mut pending = pending;
    let mut tram = resources.write::<TramTransit>();
    let mut tram_pending = tram.tram_pending;
    for &id in resources.read::<Transit>().runs.keys() {
        match world.vehicles.get(id).map(|vehicle| vehicle.vehicle.kind) {
            Some(VehicleKind::Bus) => pending += 1,
            Some(VehicleKind::Tram) => tram_pending += 1,
            _ => {}
        }
    }
    if pending == 0 && tram_pending == 0 {
        return;
    }
    if matches!(stats.upkeep, UpkeepAccrual::LegacyHour(_)) {
        // The old remainder was expressed in bus-hours.
        let mut budget = resources.write::<Budget>();
        if let Some(remainder) = budget
            .hourly_remainders
            .get_mut(&BudgetCategory::TransitUpkeep)
        {
            *remainder *= i128::from(TICKS_PER_HOUR);
        }
    }
    if tick % TICKS_PER_HOUR == 0 {
        let delta = resources.write::<Budget>().hourly_delta(
            BudgetCategory::TransitUpkeep,
            -(i128::from(pending) * i128::from(ServiceMode::Bus.spec().upkeep_per_day.inner())
                + i128::from(tram_pending)
                    * i128::from(ServiceMode::Tram.spec().upkeep_per_day.inner())),
            i128::from(TICKS_PER_HOUR),
        );
        Budget::apply(resources, BudgetCategory::TransitUpkeep, delta);
        pending = 0;
        tram_pending = 0;
    }
    tram.tram_pending = tram_pending;
    stats.upkeep = UpkeepAccrual::BusTicks { tick, pending };
}

pub fn budget_update(world: &mut World, resources: &mut Resources) {
    let hour = {
        let budget = resources.read::<Budget>();
        let hour = budget.elapsed_ticks(resources.tick()) / TICKS_PER_HOUR;
        if hour <= budget.last_accrued_hour {
            return;
        }
        hour
    };

    profiling::scope!("economy::budget_update");
    let map = resources.read::<Map>();
    let residences = resources.read::<Residences>();
    let infos = resources.read::<BuildingInfos>();
    let districts = resources.read::<Districts>();
    let use_local_rates = !districts.cells.is_empty();
    let publish_local_rates = districts.next_id != 0;
    let budget = resources.read::<Budget>();
    let mut rates_by_building = BTreeMap::new();
    let mut local_weights = BTreeMap::<(ZoneKind, DistrictID), i128>::new();
    let mut taxable_levels = BTreeMap::<ZoneKind, (i128, i128)>::new();
    let mut add_tax_base = |building: &Building, zone, levels| {
        let (total, weighted) = taxable_levels.entry(zone).or_default();
        *total += levels;
        if use_local_rates {
            let (district, rates) = rates_by_building.entry(building.id).or_insert_with(|| {
                let district = districts.at_building(building);
                let policy =
                    district.map_or_else(Default::default, |id| districts.defs[&id].policy);
                let rates: [u16; 4] = std::array::from_fn(|i| {
                    policy.rate_at_index(budget.tax_rate(ZoneKind::TAXABLE[i]), i)
                });
                (district, rates)
            });
            let index = ZoneKind::TAXABLE.iter().position(|&kind| kind == zone).unwrap();
            let weight = levels * i128::from(rates[index]);
            *weighted += weight;
            if let Some(id) = *district {
                *local_weights.entry((zone, id)).or_default() += weight;
            }
        }
    };
    for human in world.humans.values().filter(|human| human.work.is_some()) {
        let house = human.home.house;
        let Some(building) = map
            .get(house)
            .filter(|building| building.has_residential_use() && !building.is_abandoned_growable())
        else {
            continue;
        };
        let level = building.development().map_or_else(
            || {
                residences
                    .by_building
                    .get(&house)
                    .map_or(1, |home| home.level)
            },
            |site| site.level,
        );
        add_tax_base(building, ZoneKind::Residential, i128::from(level));
    }
    for (id, company) in world.companies.iter() {
        let Some(building) = map.get(company.comp.building) else {
            continue;
        };
        let Some(business) =
            active_business(building, &infos, world).filter(|business| business.company == id)
        else {
            continue;
        };
        let Some(proto) = try_prototype(GrowableCompanyID::from(business.prototype.id))
            .filter(|proto| proto.growable)
        else {
            continue;
        };
        let (zone, level) = building
            .development()
            .map_or((proto.zone_kind, proto.level), |site| {
                match site.zone.kind {
                    ZoneKind::MixedUse => (ZoneKind::Commercial, 1),
                    zone => (zone, site.level),
                }
            });
        if zone.is_taxable() {
            add_tax_base(building, zone, business.filled as i128 * i128::from(level));
        }
    }
    drop(budget);
    drop(districts);

    let lane_metres: f64 = map
        .roads()
        .values()
        .map(|road| f64::from(road.length()) * road.n_lanes() as f64)
        .sum();
    let road_upkeep = Money::from_float_bucks(lane_metres * ROAD_UPKEEP_PER_LANE_KM_DAY / 1000.0);
    let parking = resources.read::<crate::transportation::DrivewayTraffic>();
    let special_building_value: i128 = map
        .buildings()
        .values()
        .filter_map(|building| match building.kind {
            BuildingKind::ParkingGarage(kind) => {
                Some(i128::from(kind.daily_upkeep().inner()) * SPECIAL_BUILDING_UPKEEP_DIVISOR)
            }
            BuildingKind::ParkingLot { .. } => parking
                .properties
                .daily_upkeep(building.id)
                .map(|cost| i128::from(cost.inner()) * SPECIAL_BUILDING_UPKEEP_DIVISOR),
            BuildingKind::GoodsCompany(id) if !id.is_service() && !id.is_growable() => {
                Government::special_building_price(building.kind)
                    .map(|price| i128::from(price.inner()))
            }
            BuildingKind::RailFreightStation(_) | BuildingKind::TrainStation => {
                Government::special_building_price(building.kind)
                    .map(|price| i128::from(price.inner()))
            }
            _ => None,
        })
        .sum();
    let service_upkeep: i128 = map
        .buildings()
        .values()
        .filter_map(|building| building.kind.as_goods_company())
        .filter_map(|id| try_prototype(ServiceID::from(id)))
        .map(|proto| i128::from(proto.upkeep_per_day.inner()))
        .sum();

    let mut government = resources.write::<Government>();
    let mut budget = resources.write::<Budget>();
    let day = budget_day(hour * TICKS_PER_HOUR);
    let mut effective_tax_permille = [None; 4];
    let mut receipts = BTreeMap::new();
    for (zone, (levels, weighted)) in taxable_levels {
        let weighted = if use_local_rates {
            weighted
        } else {
            levels * i128::from(budget.tax_rate(zone))
        };
        if publish_local_rates && levels > 0 {
            let index = ZoneKind::TAXABLE.iter().position(|&kind| kind == zone).unwrap();
            effective_tax_permille[index] = Some((weighted / levels) as u16);
        }
        // Settle in district ID order followed by the undistricted share.
        // All portions use the same category remainder, preserving the city's
        // rounding. Record only what actually fit in the treasury.
        let mut outside = weighted;
        let mut settle = |weight| {
            let opening = government.money;
            budget.accrue_hour(
                &mut government,
                day,
                BudgetCategory::Tax(zone),
                weight * i128::from(TAX_BASE_PER_LEVEL_DAY.inner()),
                1000,
            );
            government.money - opening
        };
        for (&(_, id), &weight) in
            local_weights.range((zone, DistrictID(0))..=(zone, DistrictID(u32::MAX)))
        {
            outside -= weight;
            let paid = settle(weight);
            if paid > Money::ZERO {
                *receipts.entry(id).or_insert(Money::ZERO) += paid;
            }
        }
        settle(outside);
    }
    budget.accrue_hour(
        &mut government,
        day,
        BudgetCategory::RoadUpkeep,
        -i128::from(road_upkeep.inner()),
        1,
    );
    budget.accrue_hour(
        &mut government,
        day,
        BudgetCategory::SpecialBuildingUpkeep,
        -special_building_value,
        SPECIAL_BUILDING_UPKEEP_DIVISOR,
    );
    budget.last_accrued_hour = hour;
    let service_delta = budget.hourly_delta(BudgetCategory::ServiceUpkeep, -service_upkeep, 1);
    drop(budget);
    drop(government);
    Budget::apply(resources, BudgetCategory::ServiceUpkeep, service_delta);
    // Keep an unedited city's optional resource at its hash-neutral default.
    if publish_local_rates {
        resources.write::<Districts>().receipts = receipts;
        resources.write::<DemandP10>().effective_tax_permille = effective_tax_permille;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map::Density;
    use crate::souls::desire::{Work, WorkKind};
    use crate::souls::goods_company::company_soul;
    use crate::souls::growth::on_growable_placed;
    use crate::souls::human::spawn_human;
    use crate::souls::residence::Residence;
    use crate::tests::TestCtx;
    use crate::utils::scheduler::{RunnableFn, SeqSchedule};
    use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};
    use crate::{Simulation, SoulID};
    use common::saveload::{Bincode, Encoder};
    use geom::{vec2, vec3, Vec2, OBB};
    use prototypes::{
        BuildingGen, FreightStationPrototypeID, GameTime, GoodsCompanyID, ResidencePrototypeID,
    };

    #[test]
    fn district_player_taxes_repaint_resume_and_replay() {
        use crate::map::districts::{DistrictID, Policy, DISTRICT_CELL_M};
        use crate::utils::replay::SimulationReplayLoader;
        use common::saveload::SnapshotRevision;
        use WorldCommand::*;

        // Begin at a staffed city checkpoint. Both workers share one mixed-use
        // employer but live in different districts.
        let (mut ctx, mixed, company) = crate::map_dynamic::accounting_site(true);
        let house = ctx.build_house_near(vec2(385.0, 130.0));
        for home in [mixed, house] {
            let worker = spawn_human(&mut ctx.g, home).unwrap();
            let world = ctx.g.world_mut_unchecked();
            world.humans[worker].work = Some(Work::new(mixed, WorkKind::Worker, 0.0));
            world.companies[company].workers.0.push(worker);
        }
        crate::tests::reseat(&ctx.g);
        let mut city = ctx.g;
        let checkpoint = Bincode::encode(&city).unwrap();
        let a = DistrictID(0);
        let b = DistrictID(1);
        let paint = |home: crate::map::BuildingID, district| {
            let center = city.map().get(home).unwrap().obb.center();
            let cell = (center / DISTRICT_CELL_M).floor() + Vec2::splat(0.5);
            DistrictPaint {
                area: OBB::new(
                    cell * DISTRICT_CELL_M,
                    Vec2::X,
                    DISTRICT_CELL_M,
                    DISTRICT_CELL_M,
                ),
                district: Some(district),
            }
        };
        let draw = [
            DistrictCreate {
                name: "Market".into(),
                color: 2,
            },
            DistrictCreate {
                name: "Hill".into(),
                color: 4,
            },
            paint(mixed, a),
            paint(house, b),
        ];
        let raise = [DistrictSetPolicy {
            id: b,
            policy: Policy {
                tax_delta_permille: [30, 0, 0, 0],
                ..Policy::default()
            },
        }];
        let repaint = [paint(house, a)];
        let receipts =
            |sim: &Simulation| [a, b].map(|id| sim.read::<Districts>().last_tax_receipts(id));
        let total = |sim: &Simulation| {
            ZoneKind::TAXABLE
                .into_iter()
                .map(|z| sim.read::<Budget>().total(BudgetCategory::Tax(z)))
                .sum::<i128>()
        };
        let settle = |sim: &mut Simulation, edits: &[WorldCommand]| {
            let before = total(sim);
            sim.apply_commands(edits);
            advance_budget_ticks(sim, TICKS_PER_HOUR);
            let paid = receipts(sim);
            assert_eq!(
                total(sim) - before,
                i128::from(paid.into_iter().sum::<Money>().inner())
            );
            paid
        };
        // Only the first portion of the first district's tax fits. The
        // second district must not report income after the treasury fills.
        let mut capped: Simulation = Bincode::decode(&checkpoint).unwrap();
        capped.apply_commands(&draw);
        capped.write::<Government>().money = Money::new_inner(i64::MAX) - Money::new_cents(50);
        assert_eq!(
            settle(&mut capped, &[]),
            [Money::new_cents(50), Money::ZERO]
        );

        assert_eq!(
            settle(&mut city, &draw),
            [Money::new_cents(225), Money::new_cents(75)]
        );
        assert_eq!(
            settle(&mut city, &raise),
            [Money::new_cents(225), Money::new_bucks(1)]
        );
        city.apply_commands(&repaint);
        let mut resumed: Simulation = Bincode::decode(&Bincode::encode(&city).unwrap()).unwrap();
        assert_eq!(
            receipts(&resumed),
            [Money::new_cents(225), Money::new_bucks(1)]
        );
        assert_eq!(resumed.hashes(), city.hashes());
        for sim in [&mut city, &mut resumed] {
            assert_eq!(settle(sim, &[]), [Money::new_bucks(3), Money::ZERO]);
        }
        assert_eq!(resumed.hashes(), city.hashes());

        let mut playback: Simulation = Bincode::decode(&checkpoint).unwrap();
        let mut loader = SimulationReplayLoader::checkpoint_playback(
            Tick(playback.get_tick()),
            SnapshotRevision::new(1),
            3 * TICKS_PER_HOUR,
            [
                (0, false, draw.as_slice()),
                (TICKS_PER_HOUR, false, raise.as_slice()),
                (2 * TICKS_PER_HOUR, false, repaint.as_slice()),
            ],
        )
        .unwrap();
        loader.speed = TICKS_PER_HOUR as usize;
        let mut schedule = budget_schedule();
        for hour in 1..=3 {
            assert_eq!(loader.advance_tick(&mut playback, &mut schedule), hour == 3);
        }
        assert_eq!(playback.hashes(), city.hashes());
    }

    fn budget_schedule() -> SeqSchedule {
        let mut schedule = SeqSchedule::default();
        schedule.add_system(Box::new(RunnableFn {
            name: "budget_update",
            f: |sim: &mut Simulation| {
                let (world, resources) = sim.world_res();
                budget_update(world, resources);
            },
        }));
        schedule
    }

    fn advance_budget_ticks(sim: &mut Simulation, ticks: u64) {
        let mut schedule = budget_schedule();
        for _ in 0..ticks {
            sim.tick(&mut schedule, &[]);
        }
    }

    #[test]
    fn district_mixed_use_taxes_and_demand_resume_at_the_hour_boundary() {
        use crate::map::districts::{DistrictID, DistrictMeter, Policy, DISTRICT_CELL_M};
        use crate::map_dynamic::accounting_site;

        let (mut ctx, mixed, company) = accounting_site(true);
        let house = ctx.build_house_near(vec2(385.0, 130.0));
        ctx.g
            .write::<Residences>()
            .by_building
            .get_mut(&house)
            .unwrap()
            .level = 2;
        let mixed_center = ctx.g.map().get(mixed).unwrap().obb.center();
        let house_center = ctx.g.map().get(house).unwrap().obb.center();
        for home in [mixed, house] {
            let worker = spawn_human(&mut ctx.g, home).unwrap();
            let world = ctx.g.world_mut_unchecked();
            world.humans[worker].work = Some(Work::new(mixed, WorkKind::Worker, 0.0));
            world.companies[company].workers.0.push(worker);
        }
        crate::tests::reseat(&ctx.g);

        let hour = |sim: &mut Simulation| {
            sim.write::<GameTime>().tick.0 += TICKS_PER_HOUR;
            let (world, res) = sim.world_res();
            budget_update(world, res);
        };
        let restore = |sim: &Simulation| -> Simulation {
            Bincode::decode(&Bincode::encode(sim).unwrap()).unwrap()
        };
        let mut stock = restore(&ctx.g);
        let id = DistrictID(0);
        {
            let mut districts = ctx.g.write::<Districts>();
            districts
                .quote_create("Mixed quarter", 2)
                .unwrap()
                .commit(&mut districts);
        }
        let center =
            ((mixed_center / DISTRICT_CELL_M).floor() + Vec2::splat(0.5)) * DISTRICT_CELL_M;
        let area = OBB::new(center, Vec2::X, DISTRICT_CELL_M, DISTRICT_CELL_M);
        let command = WorldCommand::DistrictPaint {
            area,
            district: Some(id),
        };
        Government::prepare_district_edit(&command, &ctx.g, &mut DistrictMeter::default())
            .unwrap()
            .commit(&mut ctx.g.write::<Districts>());
        {
            let mut building = ctx.g.map().get(mixed).unwrap().clone();
            building.door_pos = house_center.z(building.door_pos.z);
            let districts = ctx.g.read::<Districts>();
            assert_eq!(districts.at(building.door_pos.xy()), None);
            assert_eq!(districts.at_building(&building), Some(id));
        }

        hour(&mut stock);
        hour(&mut ctx.g);
        assert_eq!(
            Bincode::encode(&*ctx.g.read::<Budget>()).unwrap(),
            Bincode::encode(&*stock.read::<Budget>()).unwrap(),
        );
        assert_eq!(
            ctx.g.read::<Government>().money,
            stock.read::<Government>().money
        );
        assert!(!stock.hashes().contains_key("demand_p10"));

        let policy = Policy {
            tax_delta_permille: [17, -29, 0, 0],
            ..Policy::default()
        };
        {
            let mut districts = ctx.g.write::<Districts>();
            districts
                .quote_policy(id, policy)
                .unwrap()
                .commit(&mut districts);
        }
        hour(&mut ctx.g);

        let base = i128::from(DEFAULT_TAX_RATE_PERMILLE);
        let residential = BudgetCategory::Tax(ZoneKind::Residential);
        let commercial = BudgetCategory::Tax(ZoneKind::Commercial);
        let divisor = 1000 * i128::from(HOURS_PER_DAY);
        let daily_base = i128::from(TAX_BASE_PER_LEVEL_DAY.inner());
        let residential_weight = 3 * base + 17;
        let commercial_weight = 2 * (base - 29);
        for (category, first, second) in [
            (residential, 3 * base, residential_weight),
            (commercial, 2 * base, commercial_weight),
        ] {
            let numerator = (first + second) * daily_base;
            let budget = ctx.g.read::<Budget>();
            assert_eq!(budget.total(category), numerator / divisor);
            assert_eq!(budget.hourly_remainders[&category], numerator % divisor);
        }
        let published = [
            Some((residential_weight / 3) as u16),
            Some((commercial_weight / 2) as u16),
            None,
            None,
        ];
        assert_eq!(ctx.g.read::<DemandP10>().effective_tax_permille, published);
        let mut resumed = restore(&ctx.g);
        assert_eq!(
            resumed.read::<DemandP10>().effective_tax_permille,
            published
        );
        assert_eq!(resumed.hashes(), ctx.g.hashes());
        hour(&mut resumed);
        hour(&mut ctx.g);
        assert_eq!(resumed.hashes(), ctx.g.hashes());
    }

    #[test]
    fn z3_accounting_tax_at_the_low_commercial_slot_cap() {
        use crate::economy::Market;
        use crate::map::{GrowableBusinessState, PreparedGrowableAppearance};
        use crate::map_dynamic::accounting_site;
        use crate::HumanID;
        use prototypes::ItemID;

        let (mut ctx, building, company) = accounting_site(false);
        ctx.g.world.companies[company]
            .workers
            .0
            .push(HumanID::default());
        let seller = SoulID::GoodsCompany(company);
        let jobs = ItemID::new("job-opening");
        ctx.g.write::<Market>().produce(seller, jobs, -1);
        let (door, base_z, cap) = {
            let map = ctx.g.map();
            let site = map.get(building).unwrap();
            let infos = ctx.g.read::<BuildingInfos>();
            let business = active_business(site, &infos, ctx.g.world()).unwrap();
            let cap = 2 * business.prototype.n_workers;
            assert_eq!(business.slots, cap);
            assert_eq!(business.job_slot_increase(cap), Some(0));
            assert_eq!(business.job_slot_increase(cap - 1), None);
            assert_eq!(
                business.job_slot_increase(prototypes::MAX_PROFILED_SLOTS + 1),
                None
            );
            (site.door_pos, site.height, cap)
        };
        ctx.g.write::<Market>().sell_all(seller, door.xy(), jobs, 0);
        let openings = cap - 1;
        let tax_for_hour = |sim: &mut Simulation| {
            let category = BudgetCategory::Tax(ZoneKind::Commercial);
            let before = sim.read::<Budget>().total(category);
            sim.write::<GameTime>().tick.0 += TICKS_PER_HOUR;
            let (world, res) = sim.world_res();
            budget_update(world, res);
            sim.read::<Budget>().total(category) - before
        };
        let level_one = tax_for_hour(&mut ctx.g);
        assert!(level_one > 0);

        {
            let mut map = ctx.g.map_mut();
            let mut development = map.get(building).unwrap().development().unwrap().clone();
            development.level += 1;
            development.roof_z += 0.25;
            assert!(map.update_growable_appearance(
                building,
                PreparedGrowableAppearance {
                    development,
                    base_z,
                    door,
                    mesh: Default::default(),
                }
            ));
        }
        assert!((tax_for_hour(&mut ctx.g) - 2 * level_one).abs() <= 2);
        let company_ent = &ctx.g.world.companies[company];
        assert_eq!(company_ent.workers.0.len(), 1);
        assert_eq!(company_ent.comp.max_workers, cap);
        assert_eq!(
            ctx.g.read::<Market>().inner()[&jobs]
                .sell_order(seller)
                .unwrap()
                .qty,
            openings
        );

        ctx.g.map_mut().set_growable_business_state(
            building,
            GrowableBusinessState::ClosedUntil {
                retry_elapsed_tick: u64::MAX,
            },
        );
        assert_eq!(tax_for_hour(&mut ctx.g), 0);
    }

    #[test]
    fn budget_day_is_one_calendar_day() {
        assert_eq!(TICKS_PER_BUDGET_DAY, prototypes::TICKS_PER_DAY);
        assert_eq!(TICKS_PER_BUDGET_DAY, 144_000);
        assert_eq!(budget_day(1), 0);
        assert_eq!(budget_day(TICKS_PER_BUDGET_DAY), 0);
        assert_eq!(budget_day(TICKS_PER_BUDGET_DAY + 1), 1);
        // Every budget day closes at the same time of day.
        let close = |day| GameTime::new(Tick(day * TICKS_PER_BUDGET_DAY)).daytime;
        for day in 1..40 {
            let (a, b) = (close(day), close(day + 1));
            assert_eq!(b.day, a.day + 1);
            assert_eq!((a.hour, a.minute, a.second), (b.hour, b.minute, b.second));
        }
        assert_eq!((close(1).hour, close(1).minute, close(1).second), (8, 0, 0));
    }

    #[test]
    fn hourly_budget_ignores_clock_jumps() {
        let mut sim = TestCtx::new_fast().g;
        let category = BudgetCategory::SpecialBuildingUpkeep;
        let warp = |sim: &mut Simulation, tick| {
            sim.apply_commands([&WorldCommand::SetGameTime(GameTime::new(Tick(tick)))]);
        };

        warp(&mut sim, 0);
        advance_budget_ticks(&mut sim, TICKS_PER_HOUR);
        let first_hour = sim.read::<Budget>().total(category);
        assert!(first_hour < 0);
        let money_after_first_hour = sim.read::<Government>().money;

        warp(&mut sim, TICKS_PER_HOUR - 1);
        advance_budget_ticks(&mut sim, 1);
        assert_eq!(sim.read::<Budget>().total(category), first_hour);
        assert_eq!(sim.read::<Government>().money, money_after_first_hour);

        warp(&mut sim, 20 * TICKS_PER_BUDGET_DAY - 1);
        advance_budget_ticks(&mut sim, 1);
        assert_eq!(sim.read::<Budget>().total(category), first_hour);
        assert_eq!(sim.read::<Government>().money, money_after_first_hour);

        advance_budget_ticks(&mut sim, TICKS_PER_HOUR - 3);
        assert_eq!(sim.read::<Budget>().total(category), first_hour);
        advance_budget_ticks(&mut sim, 1);
        let expected = -i128::from(Money::new_bucks(5).inner()) * 2 / 24;
        let budget = sim.read::<Budget>();
        assert_eq!(budget.total(category), expected);
        assert_eq!(budget.days().len(), 1);
        let ledger_sum: i128 = budget.days()[&0].values().sum();
        assert_eq!(
            i128::from(sim.read::<Government>().money.inner()),
            i128::from(Government::default().money.inner()) + ledger_sum
        );
    }

    #[test]
    fn hourly_budget_survives_mid_hour_save_across_day_boundary() {
        let mut continuous = TestCtx::new_fast().g;
        let category = BudgetCategory::SpecialBuildingUpkeep;
        continuous.apply_commands([&WorldCommand::SetGameTime(GameTime::new(Tick(123)))]);
        advance_budget_ticks(&mut continuous, TICKS_PER_HOUR + 456);
        assert_ne!(continuous.read::<Budget>().hourly_remainders[&category], 0);
        let encoded = Bincode::encode(&continuous).unwrap();
        let mut resumed: Simulation = Bincode::decode(&encoded).unwrap();

        let remaining = TICKS_PER_BUDGET_DAY - TICKS_PER_HOUR - 456;
        for sim in [&mut continuous, &mut resumed] {
            advance_budget_ticks(sim, remaining - 1);
            let expected = -i128::from(Money::new_bucks(5).inner()) * 23 / 24;
            assert_eq!(sim.read::<Budget>().total(category), expected);
            advance_budget_ticks(sim, TICKS_PER_HOUR + 1);
            assert_eq!(
                sim.read::<Budget>().days()[&0][&category],
                -i128::from(Money::new_bucks(5).inner())
            );
            assert!(sim.read::<Budget>().days()[&1][&category] < 0);
        }
        assert_eq!(
            continuous.read::<Budget>().days(),
            resumed.read::<Budget>().days()
        );
        assert_eq!(
            continuous.read::<Government>().money,
            resumed.read::<Government>().money
        );
    }

    #[test]
    fn p1d_set_tax_rate_bounds() {
        let mut ctx = TestCtx::new_fast();
        let opening = ctx.g.read::<Government>().money;
        for zone in [
            ZoneKind::Residential,
            ZoneKind::Commercial,
            ZoneKind::Industrial,
            ZoneKind::Office,
        ] {
            assert_eq!(ctx.g.read::<Budget>().tax_rate(zone), 90);
        }
        for (rate_permille, expected) in [
            (0, None),
            (290, None),
            (291, Some(Rejection::InvalidTaxRate)),
            (u16::MAX, Some(Rejection::InvalidTaxRate)),
        ] {
            let command = WorldCommand::SetTaxRate {
                zone: ZoneKind::Residential,
                rate_permille,
            };
            assert!(command.is_instant());
            ctx.g.apply_commands([&command]);
            assert_eq!(
                ctx.g.read::<CommandOutcomes>().last.as_slice(),
                expected.map(|r| ("SetTaxRate", r)).as_slice(),
            );
            assert_eq!(
                ctx.g.read::<Budget>().tax_rate(ZoneKind::Residential),
                rate_permille.min(290)
            );
            assert_eq!(ctx.g.read::<Budget>().tax_rate(ZoneKind::Commercial), 90);
            assert_eq!(ctx.g.read::<Government>().money, opening);
        }
    }

    #[test]
    fn p1d_budget_and_tax_rates() {
        let mut ctx = TestCtx::new_fast();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(300.0, 100.0, 0.0)]);
        let lane_metres: f64 = ctx
            .g
            .map()
            .roads()
            .values()
            .map(|road| f64::from(road.length()) * road.n_lanes() as f64)
            .sum();
        let house = ctx.build_house_near(vec2(150.0, 125.0));
        ctx.g.write::<Residences>().by_building.insert(
            house,
            Residence {
                prototype: ResidencePrototypeID::new("residence-low-l2"),
                density: Density::Low,
                level: 2,
                capacity: 4,
            },
        );
        let opening = ctx.g.read::<Government>().money;
        let site = vec2(150.0, 175.0);
        let kind =
            BuildingKind::RailFreightStation(FreightStationPrototypeID::new("freight-station"));
        ctx.g
            .apply_commands([&WorldCommand::MapBuildSpecialBuilding {
                pos: OBB::new(site, Vec2::X, 10.0, 10.0),
                kind,
                gen: BuildingGen::NoWalkway {
                    door_pos: Vec2::ZERO,
                },
                zone: None,
                connected_road: None,
            }]);
        let workplace = ctx
            .g
            .map()
            .buildings()
            .values()
            .find(|building| building.kind == kind && building.obb.center() == site)
            .unwrap()
            .id;
        let employed = spawn_human(&mut ctx.g, house).unwrap();
        spawn_human(&mut ctx.g, house).unwrap();
        ctx.g.world_mut_unchecked().humans[employed].work =
            Some(Work::new(workplace, WorkKind::Worker, 0.0));

        let (world, resources) = ctx.g.world_res();
        let post_construction = opening + Money::new_bucks(-1000);
        assert_eq!(resources.read::<Government>().money, post_construction);
        *resources.write::<GameTime>() = GameTime::new(Tick(INITIAL_TICK + TICKS_PER_HOUR - 1));
        budget_update(world, resources);
        assert_eq!(resources.read::<Government>().money, post_construction);

        *resources.write::<GameTime>() = GameTime::new(Tick(INITIAL_TICK + TICKS_PER_HOUR));
        budget_update(world, resources);
        let tax = Money::new_bucks(36).inner();
        let road_upkeep = Money::from_float_bucks(lane_metres * 5.0 / 1000.0).inner();
        // Both freight stations cost $1,000 each.
        let station_upkeep = Money::new_bucks(10).inner();
        assert_eq!(
            resources.read::<Government>().money,
            post_construction + Money::new_inner(tax / 24 - road_upkeep / 24 - station_upkeep / 24),
        );
        for hour in 2..=24 {
            *resources.write::<GameTime>() =
                GameTime::new(Tick(INITIAL_TICK + hour * TICKS_PER_HOUR));
            budget_update(world, resources);
        }
        assert_eq!(
            resources.read::<Government>().money,
            post_construction + Money::new_inner(tax - road_upkeep - station_upkeep),
        );

        let day_zero = resources.read::<Budget>();
        assert_eq!(day_zero.days().len(), 1);
        assert_eq!(
            day_zero.days()[&0][&BudgetCategory::Tax(ZoneKind::Residential)],
            i128::from(tax)
        );
        assert_eq!(
            day_zero.days()[&0][&BudgetCategory::RoadUpkeep],
            -i128::from(road_upkeep)
        );
        assert_eq!(
            day_zero.days()[&0][&BudgetCategory::SpecialBuildingUpkeep],
            -i128::from(station_upkeep)
        );
        drop(day_zero);

        *resources.write::<GameTime>() =
            GameTime::new(Tick(INITIAL_TICK + TICKS_PER_BUDGET_DAY + 1));
        Budget::apply(
            resources,
            BudgetCategory::TradeImport,
            Money::new_cents(-70),
        );
        Budget::apply(
            resources,
            BudgetCategory::TradeExport,
            Money::new_cents(150),
        );
        let budget = resources.read::<Budget>();
        assert_eq!(budget.days().len(), 2);
        assert_eq!(budget.days()[&1][&BudgetCategory::TradeImport], -7_000);
        assert_eq!(budget.days()[&1][&BudgetCategory::TradeExport], 15_000);
        let ledger_sum: i128 = budget.days().values().flat_map(|day| day.values()).sum();
        assert_eq!(
            i128::from(Government::default().money.inner()) + ledger_sum,
            i128::from(resources.read::<Government>().money.inner()),
        );
    }

    #[test]
    fn p1d_growable_company_tax_by_zone() {
        let mut ctx = TestCtx::new_fast();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(300.0, 100.0, 0.0)]);
        let house = ctx.build_house_near(vec2(150.0, 125.0));
        ctx.g
            .write::<Residences>()
            .by_building
            .get_mut(&house)
            .unwrap()
            .capacity = 3;
        for (name, zone, rate_permille) in [
            ("commercial-l1", ZoneKind::Commercial, 120),
            ("industrial-l1", ZoneKind::Industrial, 240),
            ("office-l1", ZoneKind::Office, 180),
        ] {
            let proto = GoodsCompanyID::new(name);
            let lot = ctx.g.map().lots().keys().next().unwrap();
            let kind = BuildingKind::GoodsCompany(proto);
            let building = ctx.g.map_mut().place_growable(lot, kind).unwrap();
            on_growable_placed(&ctx.g, building, kind);
            let Some(SoulID::GoodsCompany(company)) = company_soul(&mut ctx.g, building, proto)
            else {
                panic!("company soul missing for {name}");
            };
            ctx.g.apply_commands([&WorldCommand::SetTaxRate {
                zone,
                rate_permille,
            }]);
            let worker = spawn_human(&mut ctx.g, house).unwrap();
            let world = ctx.g.world_mut_unchecked();
            world.humans[worker].work = Some(Work::new(building, WorkKind::Worker, 0.0));
            world.companies[company].workers.0.push(worker);
        }
        crate::tests::reseat(&ctx.g);

        let (world, resources) = ctx.g.world_res();
        *resources.write::<GameTime>() = GameTime::new(Tick(INITIAL_TICK + TICKS_PER_HOUR));
        budget_update(world, resources);
        let budget = resources.read::<Budget>();
        for (zone, hourly_cents) in [
            (ZoneKind::Commercial, 100),
            (ZoneKind::Industrial, 200),
            (ZoneKind::Office, 150),
        ] {
            assert_eq!(
                budget.total(BudgetCategory::Tax(zone)),
                i128::from(Money::new_cents(hourly_cents).inner())
            );
        }
    }
}
