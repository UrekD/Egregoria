use serde::{Deserialize, Serialize};

use egui_inspect::Inspect;
use geom::{Transform, Vec2};
use ordered_float::OrderedFloat;
use prototypes::{
    try_prototype, CompanyKind, DayTime, GameTime, GoodsCompanyID, GoodsCompanyPrototype, ItemID,
    Power, Recipe, SECONDS_PER_MINUTE,
};

use crate::economy::{
    cargo::{uses_road_freight, CargoBook},
    find_trade_place, record_coal_stockout, JobRosters, Market,
};
use crate::map::{
    Building, BuildingID, BuildingKind, GrowableBusinessState, Map, Zone, MAX_ZONE_AREA,
};
use crate::map_dynamic::transit::elapsed_ticks;
use crate::map_dynamic::{site_power_status, BuildingInfos, ElectricityFlow, NEAR_PARKING_RADIUS};
use crate::souls::desire::WorkKind;
use crate::transportation::Location;
use crate::transportation::{spawn_parked_truck, spawn_truck_at_depot};
use crate::utils::resources::Resources;
use crate::world::{CompanyEnt, HumanID, HumanStorage, VehicleID};
use crate::{ParCommandBuffer, SoulID, VehicleEnt};
use crate::{Simulation, World};

use super::desire::Work;
use super::residence::{power_status, PowerStatus};
use std::cell::LazyCell;

pub fn recipe_init(recipe: &Recipe, soul: SoulID, near: Vec2, market: &mut Market) {
    for item in &recipe.consumption {
        market.buy_until(soul, near, item.id, item.amount as u32)
    }
    for item in &recipe.production {
        market.register(soul, item.id);
    }
}

pub fn recipe_should_produce(recipe: &Recipe, soul: SoulID, market: &Market) -> bool {
    recipe_blockers(recipe, soul, market).next().is_none()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RecipeBlocker {
    MissingInput {
        item: ItemID,
        stock: i32,
        required: i32,
    },
    OutputFull {
        item: ItemID,
        stock: i32,
        limit: i32,
    },
    Empty,
}

pub fn recipe_blockers<'a>(
    recipe: &'a Recipe,
    soul: SoulID,
    market: &'a Market,
) -> impl Iterator<Item = RecipeBlocker> + 'a {
    let inputs = recipe.consumption.iter().filter_map(move |item| {
        let stock = market.capital(soul, item.id);
        (stock < item.amount).then_some(RecipeBlocker::MissingInput {
            item: item.id,
            stock,
            required: item.amount,
        })
    });
    let outputs = recipe.production.iter().filter_map(move |item| {
        let stock = market.capital(soul, item.id);
        let limit = item.amount * (recipe.storage_multiplier + 1);
        (stock >= limit).then_some(RecipeBlocker::OutputFull {
            item: item.id,
            stock,
            limit,
        })
    });
    inputs.chain(outputs).chain(
        (recipe.consumption.is_empty() && recipe.production.is_empty())
            .then_some(RecipeBlocker::Empty),
    )
}

pub fn recipe_act(recipe: &Recipe, soul: SoulID, near: Vec2, market: &mut Market) {
    run_recipe(recipe, soul, near, market, |_| false, |_| false);
}

/// Inputs with a truck on its way are not ordered from a station: the recipe
/// waits for the delivery.
fn run_recipe(
    recipe: &Recipe,
    soul: SoulID,
    near: Vec2,
    market: &mut Market,
    road_freight: impl Fn(ItemID) -> bool,
    trucked_in: impl Fn(ItemID) -> bool,
) {
    for item in &recipe.consumption {
        market.produce(soul, item.id, -item.amount);
        if !trucked_in(item.id) {
            market.buy_until(soul, near, item.id, item.amount as u32);
        }
    }
    for item in &recipe.production {
        market.produce(soul, item.id, item.amount);
        if !road_freight(item.id) {
            market.sell_all(
                soul,
                near,
                item.id,
                (item.amount * recipe.storage_multiplier) as u32,
            );
        }
    }
}

#[derive(Clone, Serialize, Deserialize, Inspect)]
pub struct GoodsCompanyState {
    pub proto: GoodsCompanyID,
    pub building: BuildingID,
    pub max_workers: u32,
    /// In [0; 1] range, to show how much has been made until new product
    pub progress: f32,
    pub driver: Option<HumanID>,
    pub trucks: Vec<VehicleID>,
}

impl CompanyEnt {
    /// Returns the productivity of the company, in [0; 1] range _before_ taking electricity into account
    pub fn raw_productivity(&self, _proto: &GoodsCompanyPrototype, zone: Option<&Zone>) -> f32 {
        let mut p = 1.0;
        if self.comp.max_workers > 0 {
            p = self.workers.0.len() as f32 / self.comp.max_workers as f32;
        }
        if let Some(z) = zone {
            p *= z.area / MAX_ZONE_AREA
        }

        p
    }

    /// Returns the productivity of the company, in [0; 1] range
    pub fn productivity(
        &self,
        proto: &GoodsCompanyPrototype,
        zone: Option<&Zone>,
        map: &Map,
        elec_flow: &ElectricityFlow,
    ) -> f32 {
        let p = self.raw_productivity(proto, zone);

        if proto.power_consumption > Some(Power::ZERO)
            && power_status(map, elec_flow, self.comp.building) == PowerStatus::Blackout
        {
            return 0.0;
        }

        p
    }
}

pub fn company_soul(
    sim: &mut Simulation,
    build_id: BuildingID,
    proto: GoodsCompanyID,
) -> Option<SoulID> {
    let map = sim.map();
    let b = map.buildings().get(build_id)?;
    if b.kind != BuildingKind::GoodsCompany(proto)
        || sim.read::<BuildingInfos>().owner(build_id).is_some()
    {
        return None;
    }
    let planned = b.development().map(|site| site.planned_jobs);
    if (planned.is_some() || BuildingKind::GoodsCompany(proto).is_mixed_growable())
        && !sim.profiled_business_can_spawn(build_id, proto)
    {
        return None;
    }
    let proto = prototypes::try_prototype(proto)?;
    let door_pos = b.door_pos;
    let obb = b.obb;
    let height = b.height;
    drop(map);

    let depot_fleet = proto.storage.is_some()
        || (proto.id.is_growable() && sim.read::<CargoBook>().growable_freight);
    let parked_fleet = proto.kind == CompanyKind::Factory && !proto.id.is_growable();
    let fleet = if depot_fleet || parked_fleet {
        proto.n_trucks
    } else {
        0
    };
    if fleet > 0 {
        let map = sim.map();
        let wanted = crate::map_dynamic::freight_bays_wanted(
            BuildingKind::GoodsCompany(proto.id),
            fleet as usize,
        );
        sim.write::<crate::map_dynamic::ParkingManagement>()
            .sync_bays(&map, build_id, wanted);
    }

    let mut trucks = vec![];
    if depot_fleet {
        trucks.extend((0..fleet).map(|_| spawn_truck_at_depot(sim, door_pos)));
    } else if fleet > 0 {
        let Some(truck) = spawn_parked_truck(sim, build_id, door_pos) else {
            sim.write::<crate::map_dynamic::ParkingManagement>()
                .release_bays(build_id);
            return None;
        };
        trucks.push(truck);
        trucks.extend((1..fleet).map(|_| spawn_truck_at_depot(sim, door_pos)));
    }

    let comp = GoodsCompanyState {
        proto: proto.id,
        building: build_id,
        max_workers: planned.unwrap_or(proto.n_workers),
        progress: 0.0,
        driver: None,
        trucks,
    };

    let id = sim.world.insert(CompanyEnt {
        trans: Transform::new(obb.center().z(height)),
        comp,
        workers: Default::default(),
        sold: Default::default(),
        bought: Default::default(),
    });

    let company = &sim.world.get(id).unwrap().comp;

    let soul = SoulID::GoodsCompany(id);

    let job_opening = ItemID::new("job-opening");

    {
        let m = &mut *sim.write::<Market>();
        m.produce(soul, job_opening, company.max_workers as i32);
        m.sell_all(soul, door_pos.xy(), job_opening, 0);

        if let Some(r) = proto.recipe.as_ref().filter(|_| proto.storage.is_none()) {
            recipe_init(r, soul, door_pos.xy(), m);
        }
    }

    let mut infos = sim.write::<BuildingInfos>();
    // Legacy callers can place a pure building directly on the map.
    infos.insert(build_id);
    if BuildingKind::GoodsCompany(proto.id).is_mixed_growable() {
        infos.mark_business_address(build_id);
    }
    infos.set_owner(company.building, soul);
    drop(infos);

    if planned.is_some() {
        sim.map_mut()
            .set_growable_business_state(build_id, GrowableBusinessState::Open);
    }
    crate::economy::jobtiers::on_slots_changed(sim, id, sim.world.companies[id].comp.max_workers);
    Some(soul)
}

/// Enables zoned road freight in a scenario, including for firms already on the map.
pub fn enable_growable_freight(sim: &mut Simulation) {
    if sim.read::<CargoBook>().growable_freight {
        return;
    }
    sim.write::<CargoBook>().growable_freight = true;
    let existing: Vec<_> = {
        let map = sim.map();
        sim.world()
            .companies
            .iter()
            .filter_map(|(id, company)| {
                let proto = company.comp.proto.prototype();
                let building = map.get(company.comp.building)?;
                (proto.id.is_growable() && proto.n_trucks > 0 && company.comp.trucks.is_empty())
                    .then_some((id, building.door_pos, proto.n_trucks))
            })
            .collect()
    };
    for (company, door, count) in existing {
        let trucks = (0..count)
            .map(|_| spawn_truck_at_depot(sim, door))
            .collect();
        sim.world.companies[company].comp.trucks = trucks;
    }
}

pub fn is_special_building_company(proto: GoodsCompanyID) -> bool {
    try_prototype(proto).is_some() && !proto.is_growable()
}

pub fn company_system(world: &mut World, res: &mut Resources) {
    profiling::scope!("souls::company_system");
    let cbuf: &ParCommandBuffer<CompanyEnt> = &res.read();
    let mut market = res.write::<Market>();
    market.reconcile_loaded_shelf_limits(world);
    let market: &Market = &market;
    let map: &Map = &res.read();
    let elec_flow: &ElectricityFlow = &res.read();
    let infos: &BuildingInfos = &res.read();
    let conditions = res.read::<crate::health::Conditions>();
    let job_opening = ItemID::new("job-opening");
    let coal_plant = GoodsCompanyID::new("coal-power-plant");
    let coal = ItemID::new("coal");
    let growable_freight = res.read::<CargoBook>().growable_freight;
    let cargo = res.read::<CargoBook>();
    // Most ticks no company needs it, and it only changes with the cargo book.
    let trucked_in = LazyCell::new(|| cargo.inputs_in_transit(elapsed_ticks(res).0));
    let time = res.read::<GameTime>();
    let staffing = FleetStaffing {
        map,
        time: &time,
        cargo: &cargo,
        parking: &res.read(),
        world_epoch: res.read::<crate::info_views::Observation>().world_epoch,
    };
    let mut rosters = res.write::<JobRosters>();
    rosters.forget_removed_companies(world);
    let mut assignments = FleetAssignments::default();

    let demo = res.read::<crate::souls::demography::Demography>();
    #[cfg(debug_assertions)]
    let tiers = res.read::<crate::economy::jobtiers::JobTiers>();
    let may_dispatch = |worker| crate::economy::labor::may_dispatch(demo.lives.get(&worker));

    world.companies.iter_mut().for_each(|(me, c)| {
        let soul = SoulID::GoodsCompany(me);
        let b: &Building = unwrap_or!(map.buildings.get(c.comp.building), {
            cbuf.kill(me);
            return;
        });

        let proto = c.comp.proto.prototype();
        if b.development().is_some()
            && (b.is_abandoned_growable()
                || b.is_orphaned()
                || b.development().unwrap().business != Some(GrowableBusinessState::Open)
                || infos.owner(b.id) != Some(soul))
        {
            return;
        }

        if proto.storage.is_none()
            && !c.comp.trucks.is_empty()
            && (c.comp.trucks.len() as u32) < proto.n_trucks
        {
            // Existing companies keep their trucks and receive any new slots at the depot.
            let missing = proto.n_trucks - c.comp.trucks.len() as u32;
            let door = b.door_pos;
            cbuf.exec_ent(me, move |sim| {
                if !sim.world.companies.contains_key(me) {
                    return;
                }
                let trucks: Vec<_> = (0..missing)
                    .map(|_| spawn_truck_at_depot(sim, door))
                    .collect();
                sim.world.companies[me].comp.trucks.extend(trucks);
            });
        }

        // Keep already-settled legacy dispatches from a pre-batching snapshot.
        // New physical matches live in CargoBook. Virtual matches finish at the market.
        c.sold
            .0
            .retain(|trade| uses_road_freight(proto, trade.kind, growable_freight));
        for trades in c.bought.0.values_mut() {
            trades.clear();
        }

        if let Some(recipe) = proto.recipe.as_ref().filter(|_| proto.storage.is_none()) {
            if recipe_should_produce(recipe, soul, market) {
                let (productivity, batch_ticks) = if b.development().is_some() {
                    let role = crate::map_dynamic::ActiveBusiness {
                        company: me,
                        prototype: proto,
                        slots: b.development().unwrap().planned_jobs,
                        filled: c.workers.0.len(),
                    };
                    let rates = role.rates();
                    let powered = proto.power_consumption.unwrap_or(Power::ZERO) <= Power::ZERO
                        || site_power_status(map, elec_flow, b) == PowerStatus::Available;
                    (
                        rates.staffed_fraction as f32 * f32::from(powered),
                        rates
                            .full_speed_batch_ticks
                            .unwrap_or_else(|| recipe.batch_ticks()),
                    )
                } else {
                    (
                        c.productivity(proto, b.zone.as_ref(), map, elec_flow),
                        recipe.batch_ticks(),
                    )
                };
                let attendance = crate::map_dynamic::attendance_factor(c, &conditions);
                c.comp.progress += (productivity * attendance) / batch_ticks as f32;
            } else {
                if proto.id == coal_plant && market.capital(soul, coal) == 0 {
                    record_coal_stockout(res, coal);
                }
                // Once no truck is bringing a missing input, a live station may fill it.
                let reorder: Vec<_> = recipe
                    .consumption
                    .iter()
                    .filter(|item| {
                        market.capital(soul, item.id) < item.amount
                            && !trucked_in.contains(&(soul, item.id))
                            && market.inner()[&item.id].buy_order(soul).is_none()
                    })
                    .map(|item| (item.id, item.amount as u32))
                    .collect();
                if !reorder.is_empty() {
                    let near = b.door_pos.xy();
                    cbuf.exec_on(me, move |market: &mut Market| {
                        for (item, amount) in reorder {
                            market.buy_until(soul, near, item, amount);
                        }
                    });
                }
            }

            if c.comp.progress >= 1.0 {
                c.comp.progress -= 1.0;
                let kind = c.comp.proto;
                let bpos = b.door_pos;
                let waiting: Vec<_> = recipe
                    .consumption
                    .iter()
                    .map(|item| item.id)
                    .filter(|&item| trucked_in.contains(&(soul, item)))
                    .collect();

                cbuf.exec_on(me, move |market| {
                    let proto = kind.prototype();
                    let recipe = proto.recipe.as_ref().unwrap();
                    run_recipe(
                        recipe,
                        soul,
                        bpos.xy(),
                        market,
                        |item| uses_road_freight(proto, item, growable_freight),
                        |item| waiting.contains(&item),
                    );
                });
                return;
            }
        }

        // A roster that was fully staffed stays staffed until it changes or some
        // human loses `Work`.
        let released = world.humans.work_released();
        if rosters.is_staffed(me, &c.workers.0, released) {
            debug_assert!(
                c.workers
                    .0
                    .iter()
                    .all(|&worker| world.humans.get(worker).is_none_or(|h| h.work.is_some())),
                "a staffed roster lost a worker's Work"
            );
        } else {
            // A closed site is no workplace: its company is leaving.
            let open = map.is_open_site(b.id);
            for &worker in c.workers.0.iter().filter(|_| open) {
                #[cfg(debug_assertions)]
                if tiers.indexed {
                    debug_assert_eq!(tiers.assign.get(&worker).map(|job| job.company), Some(me));
                }
                if world
                    .humans
                    .get(worker)
                    .is_some_and(|human| human.work.is_none())
                {
                    world.humans.edit(worker, |human| {
                        let offset = common::rand::randu(common::hash_u64(worker) as u32);
                        let mut work = Work::new(c.comp.building, WorkKind::Worker, offset);
                        if b.development().is_some() {
                            work.employer = Some(me);
                        }
                        human.work = Some(work);
                        human.bought.0.remove(&job_opening);
                    });
                    if crate::services::fire::is_fire_station(b.kind) {
                        let site = b.id;
                        cbuf.exec_ent(me, move |sim| crate::services::fire::staffing_changed(sim, site));
                    }
                    if infos.owner(b.id) == Some(soul) && crate::health::clinic_spec(b).is_some() {
                        crate::health::set_ambulance_worker(res, b.id, worker, true);
                    }
                }
            }
            // Only a roster left fully staffed counts as staffed: at a closed
            // site no Work is handed out, so nothing is recorded there.
            if open {
                rosters.mark_staffed(me, &c.workers.0, world.humans.work_released());
            }
        }
        if proto.storage.is_some() {
            assignments.assign(me, c, &mut world.humans, &world.vehicles, &staffing, &may_dispatch);
            return;
        }
        if c.comp.driver.is_some_and(|driver| {
            !c.workers.0.contains(&driver)
                || !world
                    .humans
                    .get(driver)
                    .and_then(|human| human.work.as_ref())
                    .is_some_and(|work| {
                        work.workplace == c.comp.building
                            && matches!(work.kind, WorkKind::Driver { truck, .. }
                            if c.comp.trucks.contains(&truck) && world.vehicles.contains_key(truck))
                    })
        }) {
            c.comp.driver = None;
        }
        let late_driver = c
            .comp
            .driver
            .is_some_and(|driver| staffing.is_absent(&world.humans, &world.vehicles, c, driver));
        if proto.kind == CompanyKind::Factory
            && (c.comp.driver.is_none()
                || proto.n_trucks > 1
                || c.comp.trucks.len() > 1
                || late_driver)
        {
            let driver =
                assignments.assign(me, c, &mut world.humans, &world.vehicles, &staffing, &may_dispatch);
            c.comp.driver = c.comp.driver.or(driver);
        }

        if let Some(driver) = c
            .comp
            .driver
            .filter(|&driver| !c.sold.0.is_empty() && may_dispatch(driver))
        {
            world.humans.edit(driver, |human| {
                let Some(WorkKind::Driver {
                    truck,
                    deliver_order,
                    load,
                }) = human.work.as_mut().map(|work| &mut work.kind)
                else {
                    return;
                };
                if deliver_order.is_none()
                    && load.is_none()
                    && world
                        .vehicles
                        .get(*truck)
                        .is_some_and(|vehicle| vehicle.vehicle.state.is_parked())
                {
                    let trade = c.sold.0.pop().unwrap();
                    *deliver_order = find_trade_place(trade.buyer, &res.read::<BuildingInfos>())
                        .filter(|&buyer| map.is_open_site(buyer));
                }
            });
        }
    });
}

/// A driver this far into the shift and still away from the depot hands the
/// truck to a worker already there.
const DRIVER_ARRIVAL_GRACE: i32 = 30 * SECONDS_PER_MINUTE;
/// A replacement driver needs at least this much shift left.
const DRIVER_MIN_SHIFT_LEFT_MINUTES: i32 = 30;

struct FleetStaffing<'a> {
    map: &'a Map,
    time: &'a GameTime,
    /// Tells drivers bringing an empty truck back.
    cargo: &'a CargoBook,
    parking: &'a crate::map_dynamic::ParkingManagement,
    world_epoch: u64,
}

impl FleetStaffing<'_> {
    /// Workers at the depot come first, then whoever gets there soonest: a
    /// car outpaces a walk of several times its length.
    fn driver_rank(
        &self,
        humans: &HumanStorage,
        building: BuildingID,
        worker: HumanID,
    ) -> (bool, bool, OrderedFloat<f32>, HumanID) {
        let human = &humans[worker];
        let covers_shift = human
            .work
            .as_ref()
            .is_some_and(|work| self.can_take_a_truck(work));
        let commute = self.map.get(building).map_or(f32::MAX, |b| {
            human.commute_seconds(self.map, b.door_pos.xy())
        });
        (
            !covers_shift,
            human.location != Location::Building(building),
            OrderedFloat(commute),
            worker,
        )
    }

    fn can_take_a_truck(&self, work: &Work) -> bool {
        work.work_inter.is_active(&self.time.daytime)
            && !work.shift_ending(self.time, DRIVER_MIN_SHIFT_LEFT_MINUTES)
    }

    /// The driver is late for a shift that began a while ago and no trip needs him.
    fn is_absent(
        &self,
        humans: &HumanStorage,
        vehicles: &slotmapd::HopSlotMap<VehicleID, VehicleEnt>,
        company: &CompanyEnt,
        driver: HumanID,
    ) -> bool {
        let building = company.comp.building;
        let Some((human, work)) = humans
            .get(driver)
            .and_then(|human| Some((human, human.work.as_ref()?)))
        else {
            return false;
        };
        let WorkKind::Driver {
            truck,
            load: None,
            deliver_order: None,
        } = work.kind
        else {
            return false;
        };
        human.location != Location::Vehicle(truck)
            && (!self.can_take_a_truck(work)
                || (human.location != Location::Building(building)
                    && work.work_inter.is_active(&DayTime::new(
                        self.time.daytime.gamesec() - DRIVER_ARRIVAL_GRACE,
                    ))))
            && !self.cargo.is_returning(driver, truck)
            && vehicles.get(truck).is_some_and(|vehicle| {
                self.parking
                    .truck_parked_at(self.map, vehicle, building, NEAR_PARKING_RADIUS)
            })
    }
}

#[derive(Default)]
struct FleetAssignments {
    driven: Vec<(VehicleID, HumanID, bool)>,
    trucks: Vec<VehicleID>,
    idle: Vec<HumanID>,
}

impl FleetAssignments {
    /// Pairs idle staff with trucks that have no driver. Staff at the depot are
    /// served first, then those with the shortest commute, then ID order. A parked
    /// truck whose driver is late goes to a worker who is already there. Workers
    /// the demography retires or marks pending retirement are not dispatched
    /// (P10-A `may_dispatch`); without a demography every worker is dispatchable.
    fn assign(
        &mut self,
        id: crate::CompanyID,
        company: &mut CompanyEnt,
        humans: &mut HumanStorage,
        vehicles: &slotmapd::HopSlotMap<VehicleID, VehicleEnt>,
        staffing: &FleetStaffing,
        may_dispatch: &dyn Fn(HumanID) -> bool,
    ) -> Option<HumanID> {
        if company.comp.trucks.is_empty() || company.workers.0.is_empty() {
            return None;
        }
        let Self {
            driven,
            trucks,
            idle,
        } = self;
        driven.clear();
        trucks.clear();
        idle.clear();
        let building = company.comp.building;
        let record = |truck, driver| {
            staffing.cargo.manifest_drivers.lock().unwrap().assign(
                staffing.world_epoch,
                truck,
                crate::info_views::freight::Assignment {
                    company: id,
                    depot: building,
                    driver,
                },
            );
        };
        for &worker in &company.workers.0 {
            let work = humans
                .get(worker)
                .and_then(|human| human.work.as_ref())
                .filter(|work| work.workplace == building);
            match work.map(|work| work.kind) {
                Some(WorkKind::Worker) if may_dispatch(worker) => idle.push(worker),
                Some(WorkKind::Driver { truck, .. })
                    if company.comp.trucks.contains(&truck) && vehicles.contains_key(truck) =>
                {
                    driven.push((truck, worker, false));
                }
                _ => {}
            }
        }
        if idle.is_empty() {
            return driven.iter().map(|&(_, driver, _)| driver).min();
        }
        trucks.extend(company.comp.trucks.iter().copied().filter(|&truck| {
            vehicles.contains_key(truck) && !driven.iter().any(|&(id, _, _)| id == truck)
        }));
        for (_, driver, late) in driven.iter_mut() {
            *late = staffing.is_absent(humans, vehicles, company, *driver);
        }
        // Only pairing the trucks needs every idle worker in order. The key is read once
        // per worker, and it ends in the worker's ID, so the order is the same.
        let ordered = !trucks.is_empty();
        if ordered {
            idle.sort_by_cached_key(|&worker| staffing.driver_rank(humans, building, worker));
            trucks.sort_unstable();
        }

        for (truck, driver, late) in driven.iter_mut() {
            if !*late {
                continue;
            }
            let takes_over = |worker: HumanID| {
                humans[worker].location == Location::Building(building)
                    && humans[worker]
                        .work
                        .as_ref()
                        .is_some_and(|work| staffing.can_take_a_truck(work))
            };
            // The first in order, found without ordering the rest.
            let position = if ordered {
                idle.iter().position(|&worker| takes_over(worker))
            } else {
                idle.iter()
                    .enumerate()
                    .filter(|&(_, &worker)| takes_over(worker))
                    .min_by_key(|&(_, &worker)| staffing.driver_rank(humans, building, worker))
                    .map(|(position, _)| position)
            };
            let Some(position) = position else {
                continue;
            };
            let (late, replacement, truck) = (*driver, idle.remove(position), *truck);
            humans.edit(late, |human| {
                human.work.as_mut().unwrap().kind = WorkKind::Worker;
            });
            humans.edit(replacement, |human| {
                human.work.as_mut().unwrap().kind = WorkKind::Driver {
                    truck,
                    deliver_order: None,
                    load: None,
                };
            });
            record(truck, replacement);
            if company.comp.driver == Some(late) {
                company.comp.driver = Some(replacement);
            }
            *driver = replacement;
        }

        let mut first = driven.iter().map(|&(_, driver, _)| driver).min();
        for (&worker, &truck) in idle.iter().zip(trucks.iter()) {
            first = Some(first.map_or(worker, |driver| driver.min(worker)));
            humans.edit(worker, |human| {
                human.work.as_mut().unwrap().kind = WorkKind::Driver {
                    truck,
                    deliver_order: None,
                    load: None,
                };
            });
            record(truck, worker);
        }
        first
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::economy::JobRosters;
    use crate::map::{BuildingKind, Density, ProjectFilter, ProjectKind};
    use crate::souls::human::spawn_human;
    use crate::souls::residence::{Residence, Residences};
    use crate::tests::TestCtx;
    use crate::world::CompanyID;
    use geom::{vec2, vec3, Vec3, OBB};
    use prototypes::ResidencePrototypeID;

    struct Fixture {
        ctx: TestCtx,
        companies: [CompanyID; 2],
        residents: Vec<HumanID>,
    }

    fn fixture() -> Fixture {
        let mut ctx = TestCtx::new_fast();
        // Legacy roster mechanics: these fixtures seat workers by hand, and a
        // hand-staffed roster is not in the tiered job book (P10-A).
        ctx.g.deactivate_households();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(500.0, 100.0, 0.0)]);
        let ProjectKind::Road(road) = ctx
            .g
            .map()
            .project(vec3(300.0, 100.0, 0.0), 2.0, ProjectFilter::ROAD)
            .kind
        else {
            panic!("no fixture road");
        };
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
        let residents = (0..6)
            .map(|_| spawn_human(&mut ctx.g, house).unwrap())
            .collect();
        let companies = [200.0, 320.0].map(|x| {
            let proto = GoodsCompanyID::new("commercial-l1").prototype();
            let building = ctx
                .g
                .map_mut()
                .build_special_building(
                    &OBB::new(vec2(x, 80.0), geom::Vec2::X, 20.0, 20.0),
                    BuildingKind::GoodsCompany(proto.id),
                    proto.bgen,
                    None,
                    Some(road),
                )
                .unwrap();
            let company = ctx.g.world_mut_unchecked().insert(CompanyEnt {
                trans: Transform::new(Vec3::ZERO),
                comp: GoodsCompanyState {
                    proto: proto.id,
                    building,
                    max_workers: 12,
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
        });
        Fixture {
            ctx,
            companies,
            residents,
        }
    }

    impl Fixture {
        fn run_company_system(&mut self) {
            let (world, res) = self.ctx.g.world_res();
            company_system(world, res);
        }

        fn workplace(&self, human: HumanID) -> Option<crate::map::BuildingID> {
            self.ctx.g.world().humans[human]
                .work
                .as_ref()
                .map(|work| work.workplace)
        }

        fn building(&self, company: CompanyID) -> crate::map::BuildingID {
            self.ctx.g.world().companies[company].comp.building
        }

        fn is_staffed(&self, company: CompanyID) -> bool {
            let world = self.ctx.g.world();
            self.ctx.g.read::<JobRosters>().is_staffed(
                company,
                &world.companies[company].workers.0,
                world.humans.work_released(),
            )
        }

        /// Runs the company system until the humans are indexed and `company` is
        /// cached as staffed, so the next edit goes through the edit API.
        fn settle(&mut self, company: CompanyID) {
            self.run_company_system();
            self.ctx.g.world.reconcile_derived("test");
            self.run_company_system();
            assert!(self.is_staffed(company), "the roster should be cached");
        }
    }

    #[test]
    fn scale_s2_staffing_cache_follows_every_roster_edit() {
        let mut f = fixture();
        let [shop, other] = f.companies;
        let r = f.residents.clone();
        f.ctx.g.world.companies[shop].workers.0 = vec![r[0], r[1]];
        assert!(!f.is_staffed(shop));
        f.run_company_system();
        assert_eq!(f.workplace(r[0]), Some(f.building(shop)));
        assert_eq!(f.workplace(r[1]), Some(f.building(shop)));
        assert!(f.is_staffed(shop));

        // A hire is staffed on the tick it joins the roster.
        f.ctx.g.world.companies[shop].workers.0.push(r[2]);
        assert!(!f.is_staffed(shop));
        f.run_company_system();
        assert_eq!(f.workplace(r[2]), Some(f.building(shop)));

        // An in-place swap keeps the roster length.
        f.ctx.g.world.companies[shop].workers.0[1] = r[3];
        assert!(!f.is_staffed(shop));
        f.run_company_system();
        assert_eq!(f.workplace(r[3]), Some(f.building(shop)));

        // A transfer leaves the donor, loses Work and joins the other company.
        f.ctx.g.world.companies[shop]
            .workers
            .0
            .retain(|&w| w != r[0]);
        f.ctx.g.world.humans[r[0]].work = None;
        f.ctx.g.world.companies[other].workers.0.push(r[0]);
        f.run_company_system();
        assert_eq!(f.workplace(r[0]), Some(f.building(other)));
        // Storage edited outside the edit API is not trusted until it is indexed again.
        f.ctx.g.world.reconcile_derived("test");
        f.run_company_system();
        assert!(f.is_staffed(shop) && f.is_staffed(other));
        // Nothing changed, nothing to assign.
        f.run_company_system();
        assert_eq!(f.workplace(r[0]), Some(f.building(other)));
    }

    #[test]
    fn scale_s2_staffing_cache_forgets_removed_companies() {
        let mut f = fixture();
        let [shop, other] = f.companies;
        let r = f.residents.clone();
        f.ctx.g.world.companies[shop].workers.0 = vec![r[0]];
        f.ctx.g.world.companies[other].workers.0 = vec![r[1]];
        f.ctx.g.world.reconcile_derived("test");
        f.run_company_system();
        f.run_company_system();
        assert!(f.is_staffed(shop) && f.is_staffed(other));

        let roster = f.ctx.g.world.companies[shop].workers.0.clone();
        f.ctx.g.world_mut_unchecked().companies.remove(shop);
        f.run_company_system();
        assert!(!f
            .ctx
            .g
            .read::<JobRosters>()
            .is_staffed(shop, &roster, f.ctx.g.world().humans.work_released()));
        assert!(f.is_staffed(other));
    }

    #[test]
    fn scale_s2b_staffing_cache_sees_work_cleared_by_an_edit() {
        let mut f = fixture();
        let [shop, _] = f.companies;
        let r = f.residents.clone();
        f.ctx.g.world.companies[shop].workers.0 = vec![r[0], r[1]];
        f.settle(shop);

        // The roster is untouched, the worker lost Work: the base repairs it on
        // the next pass, and so must a cached roster.
        f.ctx.g.world.edit_human(r[1], |human| human.work = None);
        assert!(!f.is_staffed(shop));
        f.run_company_system();
        assert_eq!(f.workplace(r[1]), Some(f.building(shop)));
        assert!(f.is_staffed(shop));
    }

    #[test]
    fn scale_s2b_staffing_cache_sees_a_worker_who_left_and_came_back() {
        let mut f = fixture();
        let [shop, _] = f.companies;
        let r = f.residents.clone();
        f.ctx.g.world.companies[shop].workers.0 = vec![r[0], r[1]];
        f.settle(shop);

        // [a, w] -> [a] with w released -> [a, w]: the roster is the cached one again.
        f.ctx.g.world.companies[shop].workers.0.pop();
        f.ctx.g.world.edit_human(r[1], |human| human.work = None);
        f.ctx.g.world.companies[shop].workers.0.push(r[1]);
        f.run_company_system();
        assert_eq!(f.workplace(r[1]), Some(f.building(shop)));
    }

    #[test]
    fn scale_s2b_staffing_cache_survives_unrelated_hiring() {
        let mut f = fixture();
        let [shop, other] = f.companies;
        let r = f.residents.clone();
        f.ctx.g.world.companies[shop].workers.0 = vec![r[0]];
        f.settle(shop);
        // Gaining Work elsewhere releases nobody, so the cached roster stays valid.
        f.ctx.g.world.companies[other].workers.0 = vec![r[1]];
        f.run_company_system();
        assert_eq!(f.workplace(r[1]), Some(f.building(other)));
        assert!(f.is_staffed(shop));
    }

    /// H1 (INT-A): pairing an idle worker with a truck must record the driver in
    /// the live freight manifest's driver registry, under the live world epoch.
    #[test]
    fn freight_manifest_records_fleet_assignments() {
        let mut f = fixture();
        // The DriverIndex is epoch-gated: it only records under a live epoch.
        f.ctx.g.set_info_observation(true);
        let ProjectKind::Road(road) = f
            .ctx
            .g
            .map()
            .project(vec3(440.0, 100.0, 0.0), 2.0, ProjectFilter::ROAD)
            .kind
        else {
            panic!("no fixture road");
        };
        let proto = GoodsCompanyID::new("small-depot").prototype();
        let building = f
            .ctx
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(440.0, 80.0), geom::Vec2::X, 40.0, 40.0),
                BuildingKind::GoodsCompany(proto.id),
                proto.bgen,
                None,
                Some(road),
            )
            .unwrap();
        let company = f.ctx.g.world_mut_unchecked().insert(CompanyEnt {
            trans: Transform::new(Vec3::ZERO),
            comp: GoodsCompanyState {
                proto: proto.id,
                building,
                max_workers: 12,
                progress: 0.0,
                driver: None,
                trucks: vec![],
            },
            workers: Default::default(),
            sold: Default::default(),
            bought: Default::default(),
        });
        {
            let mut infos = f.ctx.g.write::<BuildingInfos>();
            infos.insert(building);
            infos.set_owner(building, SoulID::GoodsCompany(company));
        }
        let door = f.ctx.g.map().get(building).unwrap().door_pos;
        let truck = spawn_truck_at_depot(&mut f.ctx.g, door);
        f.ctx.g.world_mut_unchecked().companies[company].comp.trucks = vec![truck];

        // An idle worker at the depot waits for a truck.
        let worker = f.residents[0];
        {
            let world = f.ctx.g.world_mut_unchecked();
            world.companies[company].workers.0.push(worker);
            world.humans.edit(worker, |human| {
                human.location = Location::Building(building);
                human.work = Some(Work::new(building, WorkKind::Worker, 0.0));
            });
        }

        f.run_company_system();

        // The pairing turned the worker into the truck's driver ...
        assert!(matches!(
            f.ctx.g.world().humans[worker].work.as_ref().unwrap().kind,
            WorkKind::Driver { truck: paired, .. } if paired == truck
        ));
        // ... and recorded it in the live freight manifest's driver registry.
        let epoch = f
            .ctx
            .g
            .read::<crate::info_views::Observation>()
            .world_epoch;
        let recorded = f
            .ctx
            .g
            .read::<CargoBook>()
            .manifest_drivers
            .lock()
            .unwrap()
            .get(epoch, truck);
        assert_eq!(
            recorded.map(|a| (a.company, a.depot, a.driver)),
            Some((company, building, worker))
        );
    }
}
