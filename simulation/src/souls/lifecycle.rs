use crate::economy::cargo::{
    cancel_departing_drivers, cancel_removed, owns_truck_assignment, stored_items, CargoBook,
    CargoRemoval, Endpoint, FreightFailure, FreightTrace, LoadId,
};
use geom::{Transform, Vec3};
use itertools::Itertools;
use prototypes::{GameTime, GoodsCompanyID, ItemID, Tick, TICKS_PER_HOUR};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

use crate::economy::{
    jobtiers::{self, JobTiers},
    labor, BasketFailure, Market, Trade, TripPurpose,
};
use crate::map::{Building, BuildingID, BuildingKind, GrowableBusinessState, Map, PathKind};
use crate::map_dynamic::transit::elapsed_ticks;
use crate::map_dynamic::{
    BuildingInfos, Destination, DispatchID, Dispatcher, Itinerary, ParkingManagement,
    SpotReservation, NEAR_PARKING_RADIUS, OBJECTIVE_OK_DIST,
};
use crate::souls::demography::{Demography, RETIRED, RETIRE_GRACE_SLICES, RETIRE_PENDING};
use crate::souls::desire::WorkKind;
use crate::souls::freight_station::FreightTrainState;
use crate::souls::household::{cancel_visit, household_items, HouseholdClaims};
use crate::souls::human::HumanDecisionKind;
use crate::souls::residence;
use crate::transportation::testing_vehicles::RandomVehicles;
use crate::transportation::train::{cancel_train_route, TrainReservations};
use crate::transportation::{
    put_pedestrian_in_transport_grid, spawn_parked_vehicle_with_spot, spawn_truck_at_depot,
    Location, TransportGrid, VehicleKind, VehicleState,
};
use crate::utils::resources::Resources;
use crate::{
    CompanyEnt, CompanyID, FreightStationEnt, HumanEnt, HumanID, ParCommandBuffer, Simulation,
    SoulID, TrainID, VehicleEnt, VehicleID, WagonEnt,
};

/// Queues a human and their owned vehicle for removal at the next command-buffer drain.
pub fn despawn_human(sim: &mut Simulation, id: HumanID) {
    sim.read::<ParCommandBuffer<HumanEnt>>().kill(id);
}

/// Durable inputs and transient cleanup for the company command-buffer drain.
#[derive(Default, Serialize, Deserialize)]
pub(crate) struct CompanyDepartures {
    queued: BTreeSet<CompanyID>,
    removed_sites: BTreeMap<BuildingID, Vec3>,
    #[serde(skip)]
    dropped: BTreeSet<SoulID>,
    #[serde(skip)]
    vacated_sites: BTreeSet<BuildingID>,
    #[serde(skip)]
    indexed_site: Option<(BuildingID, Vec<HumanID>)>,
    #[serde(skip)]
    flush_scheduled: bool,
}

/// Queues a company and its fleet for removal at the next command-buffer drain.
pub fn despawn_company(sim: &mut Simulation, id: CompanyID) {
    if sim.world.companies.contains_key(id) && sim.world.company_departures.queued.insert(id) {
        sim.read::<ParCommandBuffer<CompanyEnt>>().kill(id);
    }
}

pub(crate) fn restore_company_departures(sim: &mut Simulation) {
    let pending = &sim.world.company_departures;
    {
        let buffer = sim.read::<ParCommandBuffer<CompanyEnt>>();
        for &company in &pending.queued {
            buffer.kill(company);
        }
    }
    let eager = {
        let sweeps = sim.read::<ClosureSweeps>();
        pending
            .removed_sites
            .keys()
            .any(|&site| !sweeps.pending_site(site))
    };
    if eager {
        schedule_company_cleanup(sim);
    }
}

fn schedule_company_cleanup(sim: &mut Simulation) {
    if !sim.world.company_departures.flush_scheduled {
        sim.world.company_departures.flush_scheduled = true;
        sim.read::<ParCommandBuffer<CompanyEnt>>()
            .exec_ent(CompanyID::default(), finish_company_departures);
    }
}

fn finish_company_departures(sim: &mut Simulation) {
    let batch = &mut sim.world.company_departures;
    batch.flush_scheduled = false;
    let sweeps = sim.resources.read::<ClosureSweeps>();
    let removed_sites = batch
        .removed_sites
        .extract_if(.., |site, _| !sweeps.pending_site(*site))
        .collect::<BTreeMap<_, _>>();
    drop(sweeps);
    let vacated_sites = std::mem::take(&mut batch.vacated_sites);
    let indexed_site = batch.indexed_site.take();
    let dropped = std::mem::take(&mut batch.dropped);
    let mut attached = Vec::new();
    if !removed_sites.is_empty() || !dropped.is_empty() {
        for (id, company) in sim.world.companies.iter_mut() {
            if removed_sites.contains_key(&company.comp.building) {
                attached.push(id);
            }
            if !dropped.is_empty() {
                let retain = |trade: &Trade| {
                    !dropped.contains(&trade.buyer.0) && !dropped.contains(&trade.seller.0)
                };
                company.sold.0.retain(retain);
                for trades in company.bought.0.values_mut() {
                    trades.retain(retain);
                }
            }
        }
    }
    if !dropped.is_empty() {
        sim.write::<Market>().remove_cached_trades(&dropped);
        sim.write::<BuildingInfos>().remove_soul_occupancy(&dropped);
    }
    if !removed_sites.is_empty() || !vacated_sites.is_empty() {
        let affected = indexed_site
            .filter(|(id, _)| {
                vacated_sites.is_empty() && removed_sites.len() == 1 && removed_sites.contains_key(id)
            })
            .map(|(_, humans)| humans);
        let sites = vacated_sites
            .into_iter()
            .map(|id| (id, None))
            .chain(removed_sites.into_iter().map(|(id, door)| (id, Some(door))))
            .collect();
        clear_references(sim, &sites, affected, false);
    }
    for company in attached {
        despawn_company(sim, company);
    }
}

/// Remove a site and settle all uses using the captured building record.
pub(crate) fn remove_site(sim: &mut Simulation, id: BuildingID) -> bool {
    remove_site_inner(sim, id)
}

/// Stop accepting parking arrivals and report whether clearance must wait.
pub(crate) fn drain_site_parking(sim: &Simulation, id: BuildingID) -> bool {
    let mut traffic = sim.write::<crate::transportation::DrivewayTraffic>();
    if !traffic.properties.busy(id) {
        return false;
    }
    traffic.properties.set_open(id, false);
    traffic.properties.busy(id)
}

/// Close ordinary uses while retaining the site's physical map record.
pub(crate) fn close_site(
    sim: &mut Simulation,
    id: BuildingID,
    cause: super::demolition::SiteRemnantCause,
) -> bool {
    if drain_site_parking(sim, id) {
        return false;
    }
    let was_external_target = sim.map().external_train_stations.first() == Some(&id);
    let original = sim.map_mut().close_building(id);
    let Some(original) = original else {
        return false;
    };
    sim.write::<crate::transportation::DrivewayTraffic>()
        .properties
        .remove_empty(id, &mut sim.write::<ParkingManagement>());
    residence::on_building_removed(sim, id);
    remove_building(sim, original, was_external_target, Some(cause), None);
    true
}

/// Remove timed collapses in stable ID order and defer their shared address scrub.
pub(crate) fn remove_collapsed_sites(sim: &mut Simulation, ids: Vec<BuildingID>) {
    for id in ids {
        if super::events::fire_incident(sim, id).is_none() {
            super::demolition::ruin_site(sim, id, super::demolition::SiteRemnantCause::Decline).ok();
        }
    }
}

fn remove_site_inner(sim: &mut Simulation, id: BuildingID) -> bool {
    if super::service_dispatch::clearance_blocked(sim, id) {
        return false;
    }
    if sim
        .read::<crate::transportation::DrivewayTraffic>()
        .properties
        .busy(id)
    {
        sim.write::<crate::transportation::DrivewayTraffic>()
            .properties
            .set_open(id, false);
        return false;
    }
    let was_external_target = sim.map().external_train_stations.first() == Some(&id);
    let removed = sim.map_mut().remove_building(id);
    finish_site_removal(sim, removed, was_external_target, None)
}

pub(crate) fn check_site_move(
    sim: &Simulation,
    id: BuildingID,
) -> Result<(), crate::world_command::Rejection> {
    if super::service_dispatch::clearance_blocked(sim, id)
        || sim
            .read::<super::service_dispatch::FireFleet>()
            .construction_busy(id)
        || super::events::fire_incident(sim, id).is_some()
        || sim
            .read::<crate::transportation::DrivewayTraffic>()
            .properties
            .is_moving_at(id)
    {
        return Err(crate::world_command::Rejection::ConstructionSiteInUse);
    }
    Ok(())
}

pub(crate) fn relocate_garage(
    sim: &mut Simulation,
    id: BuildingID,
    layout: crate::map::building_parking::ParkingLayout,
) {
    let positions = sim
        .resources
        .write::<crate::transportation::DrivewayTraffic>()
        .properties
        .relocate_garage(id, layout, &mut sim.resources.write::<ParkingManagement>());
    for (car, driver, pose) in positions {
        if let Some(actor) = sim.world.vehicles.get_mut(car) {
            actor.trans = pose;
        }
        sim.world.edit_human(driver, |human| {
            if human.location == Location::Vehicle(car) {
                human.trans.pos = pose.pos;
            }
        });
    }
}

pub(crate) fn reanchor_moved_site(sim: &mut Simulation, id: BuildingID) {
    crate::info_views::fields::regional_address_changed(&sim.resources, id);
    use crate::map_dynamic::Destination;

    let (door, center) = {
        let map = sim.resources.read::<Map>();
        let site = map.get(id).expect("relocated site is live");
        (site.door_pos, site.obb.center().z(site.height))
    };
    let moved = match sim.resources.read::<BuildingInfos>().owner(id) {
        Some(SoulID::GoodsCompany(owner)) => Some(owner),
        _ => None,
    };
    if let Some(owner) = moved {
        if let Some(company) = sim.world.companies.get_mut(owner) {
            company.trans.pos = center;
            sim.resources
                .write::<Market>()
                .relocate_orders(SoulID::GoodsCompany(owner), door.xy());
            for &truck in &company.comp.trucks {
                if let Some(vehicle) = sim.world.vehicles.get_mut(truck) {
                    if matches!(vehicle.vehicle.state, VehicleState::ParkedAtDepot) {
                        vehicle.trans.pos = door;
                    }
                }
            }
        }
    }
    // A move swaps the site's road and pipe connections, so re-derive the moved
    // company's hiring indexes exactly as a reload rebuilds them. Without this,
    // utility membership and the hiring cursor drift away from a reloaded city.
    if let Some(owner) = moved {
        if let Some(max_workers) = sim.world.companies.get(owner).map(|c| c.comp.max_workers) {
            crate::economy::jobtiers::on_slots_changed(sim, owner, max_workers);
        }
    }
    // Plans can contain a walking endpoint at the former door even though their
    // building destination is still valid. Keep the destination and replan it.
    sim.world.humans.edit_each_split(|_, human| {
        if human.location == Location::Building(id) {
            human.trans.pos = door;
        }
        if human.router.target_dest == Some(Destination::Building(id))
            && human.location != Location::Building(id)
        {
            human.router.defer_replan();
        }
    });
}

/// Placement has authorized the whole footprint and settled its parking claims.
pub(crate) fn remove_prepared_sites(sim: &mut Simulation, sites: &BTreeSet<BuildingID>) {
    if sites.is_empty() {
        return;
    }
    // Preserve ID order and exclude the entire footprint before assigning
    // vacancies. A second eviction would move a household away from its origin.
    let homes: Vec<_> = {
        let map = sim.map();
        let sweeps = sim.read::<ClosureSweeps>();
        sites
            .iter()
            .filter_map(|&id| {
                let site = &map.buildings()[id];
                (site.has_residential_use() && !sweeps.pending_site(id))
                    .then_some((id, site.door_pos))
            })
            .collect()
    };
    for &(id, _) in &homes {
        record_household_losses(sim, id);
    }
    let departing = residence::evict_from_homes(sim, &homes, false);
    let mut addresses = BTreeMap::new();
    for &id in sites {
        let was_external_target = sim.map().external_train_stations.first() == Some(&id);
        let building = sim
            .map_mut()
            .clear_prepared_building(id)
            .expect("prepared placement clearance contains a live site");
        finish_site_removal(
            sim,
            Some(building),
            was_external_target,
            Some(&mut addresses),
        );
    }
    if !addresses.is_empty() {
        clear_references(sim, &addresses, None, false);
    }
    if departing.len() > 1 {
        let batch = departing
            .into_iter()
            .map(|id| (id, Departure::default()))
            .collect();
        prepare_human_departures(sim, batch, None);
    }
}

fn record_household_losses(sim: &mut Simulation, id: BuildingID) -> u32 {
    let (world, resources) = sim.world_res();
    let infos = resources.read::<BuildingInfos>();
    let Some(info) = infos.get(id) else { return 0 };
    let mut market = resources.write::<Market>();
    for &resident in &info.residents {
        if let SoulID::Human(human) = resident {
            world.edit_human(human, |human| {
                market.record_household_losses(std::mem::take(&mut human.household.on_hand));
            });
        }
    }
    info.residents.len() as u32
}

fn finish_site_removal(
    sim: &mut Simulation,
    removed: Option<Building>,
    was_external_target: bool,
    placement: Option<&mut BTreeMap<BuildingID, Option<Vec3>>>,
) -> bool {
    let Some(building) = removed else {
        return false;
    };
    crate::services::garbage::site_closed(sim, &building);
    let id = building.id;
    super::service_dispatch::release_station(sim, id);
    super::events::remove_incident(sim, id);
    super::demolition::forget_site(sim, id);
    sim.write::<crate::transportation::DrivewayTraffic>()
        .properties
        .remove_empty(id, &mut sim.write::<ParkingManagement>());
    residence::on_building_removed(sim, id);
    if !sim.read::<ClosureSweeps>().pending_site(id) {
        sim.read::<crate::service_demand::ServiceDemand>().site_settled(id);
        remove_building(sim, building, was_external_target, None, placement);
    }
    true
}

fn remove_building(
    sim: &mut Simulation,
    building: Building,
    was_external_target: bool,
    cause: Option<super::demolition::SiteRemnantCause>,
    placement: Option<&mut BTreeMap<BuildingID, Option<Vec3>>>,
) -> Vec<HumanID> {
    let id = building.id;
    crate::info_views::fields::regional_site_removed(sim, id, building.obb.center());
    if cause.is_some() {
        crate::services::garbage::site_closed(sim, &building);
    }
    let clinic = crate::health::stage_clinic_closure(sim, &building);
    // A closure only locates its cargo here; the sweep releases it (§3.2 indexed class).
    let staged = cause.is_some() || clinic;
    let owner = if staged {
        sim.read::<BuildingInfos>().owner(id)
    } else {
        None
    };
    if staged {
        crate::economy::cargo::forget_site_routes(sim, id);
    } else {
        cancel_removed(sim, CargoRemoval::Building(id));
    }
    let injury_probes = if cause == Some(super::demolition::SiteRemnantCause::Fire) {
        crate::health::queue_collapse_injuries(sim, id)
    } else {
        0
    };
    let mut local_units = injury_probes;
    let mut local_bound = injury_probes;
    let departing = if building.has_residential_use() && placement.is_none() {
        let count = record_household_losses(sim, id);
        local_units += count;
        local_bound += 2 * count;
        residence::evict_residents(sim, id, building.door_pos, staged)
    } else {
        Vec::new()
    };
    let removed_info = sim.write::<BuildingInfos>().remove(id);
    if staged {
        // A completed route is idle and the routing pass would not visit it. Invalidate the
        // site's occupants before a repeat request can reuse the recorded arrival.
        if let Some(info) = removed_info.filter(|_| !clinic) {
            local_bound += info.inside.len() as u32;
            for occupant in info.inside {
                local_units += 1;
                if let SoulID::Human(human) = occupant {
                    sim.world.edit_human(human, |human| {
                        if human.router.target_dest == Some(Destination::Building(id)) {
                            human.router.refuse_site(id);
                        }
                    });
                }
            }
        }
        stage_closure(sim, &building, &departing, owner, local_units, local_bound);
    } else if matches!(building.kind, BuildingKind::GoodsCompany(_)) {
        sim.world
            .company_departures
            .removed_sites
            .insert(id, building.door_pos);
        schedule_company_cleanup(sim);
        return departing;
    }
    match building.kind {
        BuildingKind::RailFreightStation(_) => {
            let buffer = sim.read::<ParCommandBuffer<FreightStationEnt>>();
            if staged {
                if let Some(SoulID::FreightStation(station)) = owner {
                    buffer.kill(station);
                }
            } else {
                for (station, entity) in sim.world.freight_stations.iter() {
                    if entity.f.building == id {
                        buffer.kill(station);
                    }
                }
            }
        }
        BuildingKind::ExternalTrading if was_external_target => {
            let no_external_target = sim.map().external_train_stations.is_empty();
            let (world, resources) = sim.world_res();
            let mut dispatcher = resources.write::<Dispatcher>();
            let mut reservations = resources.write::<TrainReservations>();
            let mut trace = resources.write::<FreightTrace>();
            let mut book = resources.write::<CargoBook>();
            let now = elapsed_ticks(resources).0;
            for station in world.freight_stations.values_mut() {
                station.f.trains.retain(|&(id, state)| {
                    let assigned_gate = trace.calls.get(&id).map(|call| call.key.outside_gate);
                    if assigned_gate.map_or(
                        no_external_target || matches!(state, FreightTrainState::Moving),
                        |gate| gate == building.id,
                    ) {
                        if let Some(call) = trace.calls.remove(&id) {
                            book.close_call(
                                &mut trace,
                                call,
                                true,
                                Some(FreightFailure::OutsideGateRemoved),
                                now,
                            );
                        }
                        dispatcher.free(id);
                        if let Some(train) = world.trains.get_mut(id) {
                            cancel_train_route(id, train, &mut reservations);
                        }
                        false
                    } else {
                        true
                    }
                });
            }
        }
        _ => {}
    }
    if !staged {
        if let Some(addresses) = placement {
            addresses.insert(id, Some(building.door_pos));
        } else {
            clear_building_references(sim, id, Some(building.door_pos));
        }
    }
    departing
}

/// Records a closure for the sweep: its site and door, and the souls that left with it.
/// The company that owned the site is despawned now so its own cleanup is staged too.
fn stage_closure(
    sim: &mut Simulation,
    building: &Building,
    departing: &[HumanID],
    owner: Option<SoulID>,
    local_units: u32,
    local_bound: u32,
) {
    sim.world
        .company_departures
        .removed_sites
        .insert(building.id, building.door_pos);
    let mut sweeps = sim.write::<ClosureSweeps>();
    sweeps.next.sites.insert(building.id, building.door_pos);
    if let Some(SoulID::FreightStation(station)) = owner {
        sweeps.next.terminals.insert(building.id, station);
    }
    let souls =
        departing
            .iter()
            .map(|&human| SoulID::Human(human))
            .chain(owner.filter(|soul| {
                matches!(soul, SoulID::GoodsCompany(_) | SoulID::FreightStation(_))
            }));
    for soul in souls {
        sweeps.next.departed.insert(soul);
        sweeps.fresh.insert(soul);
    }
    let local_units = local_units + departing.len() as u32;
    let meters = &mut sweeps.meters;
    meters.closure_local_units += u64::from(local_units);
    meters.max_closure_local_units = meters.max_closure_local_units.max(local_units);
    meters.max_local_overrun = meters
        .max_local_overrun
        .max(local_units.saturating_sub(local_bound));
    drop(sweeps);
    if let Some(SoulID::GoodsCompany(company)) = owner {
        despawn_company(sim, company);
    }
}

/// Finish an age event or retry a pending driver in the current Events slice.
pub(super) fn retire_worker(sim: &mut Simulation, id: HumanID) {
    let Some(human) = sim.get(id) else {
        sim.write::<Demography>().stale_events += 1;
        return;
    };
    let in_flight = human.work.as_ref().is_some_and(|work| {
        matches!(work.kind, WorkKind::Driver { deliver_order, load, .. }
            if deliver_order.is_some() || load.is_some())
    });
    {
        let mut demo = sim.write::<Demography>();
        let slice = demo.slice;
        let Some(life) = demo.lives.get_mut(&id).filter(|life| life.flags != RETIRED) else {
            return;
        };
        if let Some(key) = life.retire_event.take() {
            demo.due.remove(&key);
        }
        if in_flight {
            let deadline = demo.retiring.entry(id).or_insert_with(|| {
                slice
                    .checked_add(RETIRE_GRACE_SLICES)
                    .expect("valid retirement deadline")
            });
            if slice < *deadline {
                demo.lives.get_mut(&id).unwrap().flags = RETIRE_PENDING;
                return;
            }
        }
    }

    let job = ItemID::new("job-opening");
    let workplace = human.work.as_ref().map(|work| work.workplace);
    let company = sim
        .read::<JobTiers>()
        .assign
        .get(&id)
        .map(|job| job.company)
        .or_else(|| human.work.as_ref().and_then(|work| work.employer))
        .or_else(|| {
            let SoulID::GoodsCompany(company) = sim.read::<BuildingInfos>().owner(workplace?)?
            else {
                return None;
            };
            Some(company)
        })
        .or_else(|| {
            human
                .bought
                .0
                .get(&job)?
                .iter()
                .find_map(|trade| trade.seller.0.try_into().ok())
        });
    let firm = company.and_then(|company| sim.get(company));
    let company_truck = firm
        .filter(|firm| firm.comp.driver == Some(id))
        .and_then(|firm| firm.comp.trucks.first().copied());
    let truck = driver_truck(human).or(company_truck);
    let load = human.work.as_ref().and_then(|work| match work.kind {
        WorkKind::Driver { load, .. } => load,
        WorkKind::Worker => None,
    });
    if truck.is_some() || firm.is_some_and(|firm| firm.comp.driver == Some(id)) {
        cancel_removed(sim, CargoRemoval::Driver(id, company));
    }
    if let Some(truck) = truck {
        stop_freight_driver(sim, id, truck, |human| {
            matches!(
                human.router.trip_purpose,
                TripPurpose::FreightOutbound | TripPurpose::FreightReturn
            ) || human.decision.kind.references_vehicle(truck)
                || load.is_some_and(|token| human.decision.kind.references_load(token))
        });
        sim.write::<Dispatcher>()
            .free(DispatchID::SmallTruck(truck));
        if let Some(company) = truck_company(sim, truck) {
            recall_company_truck(sim, truck, company, truck_is_away(sim, truck, company));
        }
    }

    labor::withdraw_application(&sim.resources, id);
    if let Some(company) = company {
        release_employer(sim, company, id);
    }
    if let Some(site) = workplace {
        crate::health::set_ambulance_worker(&sim.resources, site, id, false);
    }
    let (world, resources) = sim.world_res();
    world.edit_human(id, |human| {
        human.bought.0.remove(&job);
        human.work = None;
        human.household.attended_shift = None;

        if human.router.trip_purpose == TripPurpose::Work
            && (human.router.target_dest.is_some() || human.router.has_route_step())
        {
            cancel_trip(
                id,
                human,
                resources,
                &mut resources.write::<ParkingManagement>(),
            );
            if human.location.is_transit() {
                human.router.cancel_at_alight();
            }
        }
        remove_work_decisions(&mut human.decision.kind);
    });
    sim.write::<Demography>().record_retirement(id);
}

fn remove_work_decisions(decision: &mut HumanDecisionKind) {
    match decision {
        HumanDecisionKind::GoWork { .. } => *decision = HumanDecisionKind::Yield,
        HumanDecisionKind::MultiStack(steps) => {
            steps.retain(|step| !matches!(step, HumanDecisionKind::GoWork { .. }));
            steps.iter_mut().for_each(remove_work_decisions);
        }
        _ => {}
    }
}

fn release_employer(sim: &mut Simulation, company: CompanyID, worker: HumanID) {
    let Some(entity) = sim.world.companies.get_mut(company) else {
        return;
    };
    if entity.comp.driver == Some(worker) {
        entity.comp.driver = None;
    }
    let count = entity.workers.0.len();
    entity.workers.0.retain(|&id| id != worker);
    if entity.workers.0.len() == count {
        return;
    }
    let building = entity.comp.building;
    let capacity = entity.comp.max_workers;
    // P12: the regional address index tracks who works where.
    crate::info_views::fields::regional_address_changed(&sim.resources, building);
    jobtiers::on_released(&mut sim.write::<JobTiers>(), worker);
    if !jobtiers::on_slots_changed(sim, company, capacity) {
        if let Some(building) = sim.map().get(building) {
            let soul = SoulID::GoodsCompany(company);
            let job = ItemID::new("job-opening");
            let mut market = sim.write::<Market>();
            market.produce(soul, job, 1);
            market.sell_all(soul, building.door_pos.xy(), job, 0);
        }
    }
}

pub(crate) fn human_dropped(sim: &mut Simulation, id: HumanID, human: &mut HumanEnt) {
    sim.read::<crate::service_demand::ServiceDemand>()
        .human_departed(id, sim.world.humans.len());
    crate::health::human_dropped(sim, id, human.home.house);
    if let Some(work) = &human.work {
        crate::health::set_ambulance_worker(&sim.resources, work.workplace, id, false);
    }
    crate::services::fire::human_dropped(sim, id, human.work.as_ref().map(|work| work.workplace));
    crate::services::garbage::human_dropped(sim, id, human.work.as_ref().map(|work| work.workplace));
    super::demography::on_human_removed(sim, id, human);
    // The fire-fleet side of the old monolith hook lives on in
    // services::fire::human_dropped above (crew-loss settlement included).
    let index = sim.read::<JobTiers>();
    let assigned = index.assign.get(&id).map(|job| job.company);
    let indexed = index.indexed;
    drop(index);
    let departure = sim
        .world
        .departing
        .as_ref()
        .and_then(|batch| batch.pending.get(&id));
    let unbatched_employers = departure.is_none().then(|| {
        if indexed {
            assigned.into_iter().collect()
        } else {
            sim.world
                .companies
                .iter()
                .filter_map(|(company, entity)| {
                    (entity.comp.driver == Some(id) || entity.workers.0.contains(&id))
                        .then_some(company)
                })
                .collect::<Vec<_>>()
        }
    });
    let demographic = departure.is_some_and(|entry| entry.demographic);
    let cargo_cancelled = departure.is_some_and(|entry| entry.cargo_cancelled);
    // Found through the cargo index: what a departing driver carried, and the shipments of the
    // single-truck company they drove for.
    let employer = human.work.as_ref().and_then(|work| {
        work.employer
            .or_else(|| match sim.read::<BuildingInfos>().owner(work.workplace) {
                Some(SoulID::GoodsCompany(company)) => Some(company),
                _ => None,
            })
    });
    let staged = sim.read::<ClosureSweeps>().is_departed(SoulID::Human(id));
    if staged {
        // The closure sweep owns the departure: stage the driver recall and the
        // stranded single-truck cargo for the settled pass.
        let (recall, stranded) = crate::economy::cargo::closure_driver_work(
            sim,
            id,
            driver_truck(human),
            employer,
        );
        if recall.truck.is_some() || stranded.is_some() {
            let mut sweeps = sim.write::<ClosureSweeps>();
            if recall.truck.is_some() {
                sweeps.next.driver_recalls.insert(id, recall);
            }
            sweeps.next.stranded_sources.extend(stranded);
        }
    } else {
        let cancel_driver = departure.map_or_else(
            || {
                driver_truck(human).is_some()
                    || unbatched_employers
                        .iter()
                        .flatten()
                        .any(|&company| sim.world.companies[company].comp.driver == Some(id))
            },
            |entry| entry.driver && !entry.cargo_cancelled,
        );
        if cancel_driver {
            cancel_removed(sim, CargoRemoval::Driver(id, employer));
        }
    }
    crate::map_dynamic::transit::forget_rail_rider(sim, id, &human.location);
    sim.write::<crate::map_dynamic::transit::JourneyStats>()
        .forget(id);
    let resources = &sim.resources;
    human
        .household
        .cancel(resources, BasketFailure::ShopperRemoved);
    human.household.discard_order(resources);
    cancel_visit(id, human, resources);
    {
        let mut market = sim.write::<Market>();
        market.record_household_losses(
            std::mem::take(&mut human.household.on_hand)
                .into_iter()
                .chain(std::mem::take(&mut human.household.carried)),
        );
        for trade in human.bought.0.values().flatten() {
            market.forget_human_buyer(trade.seller.0, id);
        }
    }
    // The vehicle sink releases the bay or driveway claim during a demographic drain.
    let removed_car = human.router.personal_car.filter(|&car| {
        demographic
            || !sim
                .write::<crate::transportation::DrivewayTraffic>()
                .properties
                .owner_dropped(car)
    });
    if let Some(car) = removed_car {
        sim.read::<ParCommandBuffer<VehicleEnt>>().kill(car);
    }
    human
        .router
        .clear_steps(&mut sim.write::<ParkingManagement>());
    if let Some(trades) = human.bought.0.remove(&ItemID::new("retail-goods")) {
        let map = sim.map();
        let infos = sim.read::<BuildingInfos>();
        let mut market = sim.write::<Market>();
        for trade in trades {
            let seller_pos = infos
                .building_owned_by(trade.seller.0)
                .and_then(|building| map.get(building))
                .map(|store| store.door_pos.xy());
            market.cancel_retail_purchase(trade, seller_pos);
        }
    }
    let employers = clear_soul_references(sim, SoulID::Human(id));
    if let (Some(_), Some(car), Some(batch)) = (&employers, removed_car, &mut sim.world.departing) {
        batch.removed_vehicles.insert(car);
    }
    if staged {
        if let Some(car) = removed_car {
            sim.write::<ClosureSweeps>().next.cars.insert(car);
        }
        // The only building a human can be inside is the one it is located in.
        if let Location::Building(building) = human.location {
            if let Some(info) = sim.write::<BuildingInfos>().get_mut(building) {
                info.inside
                    .retain(|&occupant| occupant != SoulID::Human(id));
            }
        }
        // A saved job assignment must name a live worker. Legacy cities have
        // no job book and still settle their rosters through the sweep.
        if let Some(company) = assigned {
            release_employer(sim, company, id);
        }
        return;
    }

    let employers = employers
        .or(unbatched_employers)
        .expect("departure employers");
    let truck = driver_truck(human).or_else(|| {
        employers.iter().find_map(|&company| {
            let entity = sim.get(company)?;
            (entity.comp.driver == Some(id))
                .then_some(entity.comp.trucks.first())
                .flatten()
                .copied()
        })
    });
    if let Some(truck) = truck {
        sim.write::<Dispatcher>()
            .free(DispatchID::SmallTruck(truck));
        let fleet_owner = employers.iter().copied().find(|&company| {
            sim.get(company)
                .is_some_and(|entity| entity.comp.trucks.contains(&truck))
        });
        if let Some(company) = fleet_owner {
            if cargo_cancelled {
                recall_company_truck(sim, truck, company, truck_is_away(sim, truck, company));
                if !sim.world.companies[company].comp.trucks.contains(&truck) {
                    let batch = sim
                        .world
                        .departing
                        .as_mut()
                        .expect("prepared demographic departure");
                    batch.cancelled_trucks.insert(truck);
                    batch.removed_vehicles.insert(truck);
                }
            } else {
                return_company_truck_to_depot(sim, truck, company);
            }
        } else if !indexed {
            return_truck_to_depot(sim, truck);
        }
    }
    for company in employers {
        release_employer(sim, company, id);
    }
}

/// Mark a profiled company unavailable before draining the queued closure.
pub fn close_business(sim: &mut Simulation, id: CompanyID) -> bool {
    let Some(company) = sim.get(id) else {
        return false;
    };
    let building = company.comp.building;
    if !mark_business_closed(sim, id, building) {
        return false;
    }
    sim.write::<ParkingManagement>().release_bays(building);
    despawn_company(sim, id);
    true
}

fn mark_business_closed(sim: &Simulation, id: CompanyID, building: BuildingID) -> bool {
    if sim.read::<BuildingInfos>().owner(building) != Some(SoulID::GoodsCompany(id)) {
        return false;
    }
    let elapsed = crate::map_dynamic::transit::elapsed_ticks(&sim.resources).0;
    let mut map = sim.map_mut();
    let open = map
        .get(building)
        .and_then(Building::development)
        .is_some_and(|site| site.business == Some(GrowableBusinessState::Open));
    if open {
        map.set_growable_business_state(
            building,
            GrowableBusinessState::ClosedUntil {
                retry_elapsed_tick: elapsed.saturating_add(24 * TICKS_PER_HOUR),
            },
        );
    }
    open
}

/// Mark the site before its company departs. The residence leaf settles the marked homes as a batch.
pub fn mark_site_abandoned(sim: &mut Simulation, building: BuildingID) -> bool {
    let now = crate::map_dynamic::transit::elapsed_ticks(&sim.resources).0;
    let marked = sim.map_mut().mark_growable_abandoned(building, now);
    if marked {
        let owner = sim.read::<BuildingInfos>().owner(building);
        if let Some(SoulID::GoodsCompany(company)) = owner {
            close_business(sim, company);
        }
    }
    marked
}

pub(crate) fn company_dropped(sim: &mut Simulation, id: CompanyID, company: CompanyEnt) {
    let building = company.comp.building;
    if sim.read::<BuildingInfos>().owner(building) == Some(SoulID::GoodsCompany(id)) {
        crate::health::clear_ambulance_roster(sim, building);
    }
    let (profiled, shared_address, needs_address_cleanup) =
        sim.map()
            .get(building)
            .map_or((false, false, false), |site| {
                (
                    site.development().is_some(),
                    site.is_mixed_use(),
                    !site.is_abandoned_growable(),
                )
            });
    sim.world.company_departures.queued.remove(&id);
    if profiled {
        mark_business_closed(sim, id, building);
    }
    sim.write::<ParkingManagement>().release_bays(building);
    crate::info_views::fields::regional_owner_removed(sim, building, SoulID::GoodsCompany(id));
    let staged = sim
        .read::<ClosureSweeps>()
        .is_departed(SoulID::GoodsCompany(id));
    if staged {
        // The closure sweep releases this company's cargo through the site index, in stages, and
        // scrubs what still names its trucks.
        sim.write::<ClosureSweeps>()
            .next
            .cars
            .extend(company.comp.trucks.iter().copied());
    } else {
        cancel_removed(sim, CargoRemoval::Soul(SoulID::GoodsCompany(id)));
    }
    sim.write::<CargoBook>().forget_company(id);
    sim.write::<FreightTrace>().depots.remove(&id);
    write_off_physical_stock(sim, SoulID::GoodsCompany(id), company.comp.proto);
    sim.read::<ParCommandBuffer<VehicleEnt>>()
        .kill_all(&company.comp.trucks);
    // A hire can be matched before the company's update assigns the workplace.
    // Its worker roster already contains these residents.
    if !staged || sim.read::<JobTiers>().indexed {
        let mut tiers = sim.write::<JobTiers>();
        for &worker in &company.workers.0 {
            jobtiers::on_released(&mut tiers, worker);
        }
        jobtiers::on_company_removed(&mut tiers, id);
    }
    if !staged {
        let (world, resources) = sim.world_res();
        let job = ItemID::new("job-opening");
        let seller = SoulID::GoodsCompany(id);
        for &worker in &company.workers.0 {
            world.edit_human(worker, |human| {
                let Some(orders) = human.bought.0.get_mut(&job) else {
                    return;
                };
                orders.retain(|trade| trade.seller.0 != seller);
                if orders.is_empty() {
                    human.bought.0.remove(&job);
                    if human.work.is_none() {
                        labor::apply_for_job(resources, worker, human.trans.pos.xy());
                    }
                }
            });
        }
    }
    clear_soul_references(sim, SoulID::GoodsCompany(id));
    if shared_address && !staged {
        clear_company_workers(sim, id, &company);
    } else if needs_address_cleanup && !sim.read::<ClosureSweeps>().pending_site(building) {
        sim.world.company_departures.vacated_sites.insert(building);
    }
    schedule_company_cleanup(sim);
}

fn clear_company_workers(sim: &mut Simulation, id: CompanyID, company: &CompanyEnt) {
    let (world, resources) = sim.world_res();
    let mut parking = resources.write::<ParkingManagement>();
    for &worker in &company.workers.0 {
        world.edit_human(worker, |human| {
            let Some(work) = human
                .work
                .as_ref()
                .filter(|work| work.employer == Some(id))
            else {
                return;
            };

            crate::health::set_ambulance_worker(resources, work.workplace, worker, false);
            human.work = None;
            human.household.attended_shift = None;
            labor::apply_for_job(resources, worker, human.trans.pos.xy());
            if human.router.commutes_for(id) {
                cancel_trip(worker, human, resources, &mut parking);
            } else if human.decision.kind.references_employer(id) {
                human.decision = Default::default();
            }
        });
    }
}

/// Physical stock leaves with its company. Record it once in the itemized
/// write-off ledger before the market account goes. Household shelves and shop
/// deliveries are written off when the account itself is removed.
fn write_off_physical_stock(sim: &mut Simulation, soul: SoulID, proto: GoodsCompanyID) {
    let proto = proto.prototype();
    let mut items: BTreeSet<ItemID> = proto.storage.as_ref().map(stored_items).unwrap_or_default();
    if let Some(recipe) = &proto.recipe {
        items.extend(
            recipe
                .consumption
                .iter()
                .chain(&recipe.production)
                .map(|item| item.id),
        );
    }
    let delivery = crate::economy::balance::shelf_delivery_item();
    let mut market = sim.write::<Market>();
    for item in items {
        if household_items().contains(&item) || item == delivery {
            continue;
        }
        let stock = market.capital(soul, item);
        if stock > 0 {
            market.record_freight_loss(item, stock as u32);
            market.produce(soul, item, -stock);
        }
    }
}

pub(crate) fn freight_station_dropped(
    sim: &mut Simulation,
    id: crate::FreightStationID,
    station: FreightStationEnt,
) {
    sim.write::<ParkingManagement>()
        .release_bays(station.f.building);
    crate::info_views::fields::regional_owner_removed(
        sim,
        station.f.building,
        SoulID::FreightStation(id),
    );
    let staged = sim
        .read::<ClosureSweeps>()
        .is_departed(SoulID::FreightStation(id));
    if staged {
        sim.write::<ClosureSweeps>()
            .next
            .terminal_trains
            .extend(station.f.trains.iter().map(|&(train, _)| train));
    } else {
        cancel_removed(sim, CargoRemoval::Soul(SoulID::FreightStation(id)));
    }
    clear_soul_references(sim, SoulID::FreightStation(id));
    if !sim.read::<ClosureSweeps>().pending_site(station.f.building) {
        clear_building_references(sim, station.f.building, None);
    }
    let (world, resources) = sim.world_res();
    let mut dispatcher = resources.write::<Dispatcher>();
    let mut reservations = resources.write::<TrainReservations>();
    let mut book = resources.write::<CargoBook>();
    let mut trace = resources.write::<FreightTrace>();
    let now = elapsed_ticks(resources).0;
    if staged {
        return;
    }
    trace.remove_terminal(
        Endpoint {
            soul: SoulID::FreightStation(id),
            building: station.f.building,
        },
        now,
    );
    for (id, _) in station.f.trains {
        if let Some(call) = trace.calls.remove(&id) {
            book.close_call(
                &mut trace,
                call,
                false,
                Some(FreightFailure::TerminalRemoved),
                now,
            );
        }
        dispatcher.free(id);
        if let Some(train) = world.trains.get_mut(id) {
            cancel_train_route(id, train, &mut reservations);
        }
    }
}

#[cfg(test)]
thread_local! {
    pub(crate) static DEPARTURE_ROUTE_CHECKS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

pub(crate) fn vehicle_dropped(
    sim: &mut Simulation,
    id: VehicleID,
    position: Vec3,
    kind: VehicleKind,
) {
    crate::services::fire::vehicle_dropped(sim, id);
    crate::services::garbage::vehicle_dropped(sim, id);
    super::service_dispatch::ambulance_vehicle_dropped(sim, id, position);
    let import_truck = sim
        .write::<ClosureSweeps>()
        .dropping_import_trucks
        .remove(&id);
    if import_truck || sim.read::<ClosureSweeps>().is_departed_car(id) {
        // Closure cargo and vehicle references are owned by the sweep.
        detach_transit_vehicle(sim, id, position);
        sim.write::<RandomVehicles>().vehicles.remove(&id);
        return;
    }
    if matches!(kind, VehicleKind::Truck)
        && sim
            .world
            .departing
            .as_ref()
            .is_none_or(|batch| !batch.cancelled_trucks.contains(&id))
    {
        let owner = sim
            .read::<CargoBook>()
            .has_cargo()
            .then(|| truck_company(sim, id))
            .flatten();
        cancel_removed(sim, CargoRemoval::Truck(id, owner));
    }
    detach_transit_vehicle(sim, id, position);
    let (world, resources) = sim.world_res();
    resources.write::<RandomVehicles>().vehicles.remove(&id);
    let indexed = world.departing.as_mut().and_then(|batch| {
        if !batch.removed_vehicles.contains(&id) {
            return None;
        }
        let references = batch.vehicle_references.get_or_insert_with(|| {
            VehicleDepartureReferences::new(
                &batch.removed_vehicles,
                &world.humans,
                &world.companies,
            )
        });
        references.by_vehicle.remove(&id)
    });

    let mut parking = resources.write::<ParkingManagement>();
    let mut former_drivers = BTreeSet::new();
    let affected = |human: &HumanEnt| {
        human.location == Location::Vehicle(id)
            || driver_truck(human) == Some(id)
            || human.router.references_vehicle(id)
            || human.decision.kind.references_vehicle(id)
    };
    let mut clear_human = |human_id, human: &mut HumanEnt| {
        let riding = human.location == Location::Vehicle(id);
        if riding {
            move_outside(human, position, resources);
        }
        let mut lost_truck = false;
        if let Some(work) = &mut human.work {
            if matches!(work.kind, WorkKind::Driver { truck, .. } if truck == id) {
                former_drivers.insert(human_id);
                work.kind = WorkKind::Worker;
                lost_truck = true;
            }
        }

        if human.router.forget_vehicle(id)
            || riding
            || lost_truck
            || human.decision.kind.references_vehicle(id)
        {
            cancel_trip(human_id, human, resources, &mut parking);
        }
    };

    if let Some(references) = &indexed {
        for &human_id in &references.humans {
            #[cfg(test)]
            DEPARTURE_ROUTE_CHECKS.set(DEPARTURE_ROUTE_CHECKS.get() + 1);
            if world.humans.get(human_id).is_some_and(affected) {
                world.humans.edit(human_id, |human| clear_human(human_id, human));
            }
        }
    } else {
        world.humans.edit_each_split(|human_id, human| {
            if affected(human) {
                clear_human(human_id, human);
            }
        });
    }

    let clear_company = |company: &mut CompanyEnt| {
        company.comp.trucks.retain(|&truck| truck != id);
        if company
            .comp
            .driver
            .is_some_and(|driver| former_drivers.contains(&driver))
        {
            company.comp.driver = None;
        }
    };
    if let Some(references) = indexed {
        for company in references.companies {
            if let Some(company) = world.companies.get_mut(company) {
                clear_company(company);
            }
        }
    } else {
        for company in world.companies.values_mut() {
            clear_company(company);
        }
    }
}

pub(crate) fn train_dropped(sim: &mut Simulation, id: TrainID) {
    let (world, resources) = sim.world_res();
    resources
        .write::<Dispatcher>()
        .unregister(DispatchID::FreightTrain(id));
    let mut reservations = resources.write::<TrainReservations>();
    reservations.reservations.retain(|_, train| *train != id);
    reservations.localisations.retain(|_, trains| {
        trains.remove(&id);
        !trains.is_empty()
    });
    let mut trace = resources.write::<FreightTrace>();
    let settling = trace.calls.get(&id).is_some_and(|call| {
        resources
            .read::<ClosureSweeps>()
            .pending_site(call.key.terminal.building)
    });
    if !settling {
        if let Some(call) = trace.calls.remove(&id) {
            let now = elapsed_ticks(resources).0;
            resources.write::<CargoBook>().close_call(
                &mut trace,
                call,
                true,
                Some(FreightFailure::TrainRemoved),
                now,
            );
        }
    }
    let wagons = resources.read::<ParCommandBuffer<WagonEnt>>();
    for (wagon, entity) in world.wagons.iter() {
        if entity.itfollower.leader == id {
            wagons.kill(wagon);
        }
    }
    for station in world.freight_stations.values_mut() {
        station.f.trains.retain(|&(train, _)| train != id);
    }
}

#[derive(Default)]
pub(crate) struct DepartureReferences {
    pending: BTreeMap<HumanID, Departure>,
    removed_souls: BTreeSet<SoulID>,
    removed_vehicles: BTreeSet<VehicleID>,
    cancelled_trucks: BTreeSet<VehicleID>,
    vehicle_references: Option<VehicleDepartureReferences>,
}

#[derive(Default)]
struct Departure {
    human_buyers: Vec<HumanID>,
    company_traders: Vec<CompanyID>,
    employers: Vec<CompanyID>,
    demographic: bool,
    driver: bool,
    cargo_cancelled: bool,
}

struct VehicleDepartureReferences {
    by_vehicle: BTreeMap<VehicleID, VehicleReferences>,
    vehicle_range: Option<(VehicleID, VehicleID)>,
}

#[derive(Default)]
struct VehicleReferences {
    humans: Vec<HumanID>,
    companies: Vec<CompanyID>,
}

impl VehicleDepartureReferences {
    fn for_vehicles(vehicles: impl IntoIterator<Item = VehicleID>) -> Self {
        let by_vehicle: BTreeMap<_, _> = vehicles
            .into_iter()
            .map(|id| (id, VehicleReferences::default()))
            .collect();
        let vehicle_range = by_vehicle
            .first_key_value()
            .zip(by_vehicle.last_key_value())
            .map(|((&first, _), (&last, _))| (first, last));
        Self {
            by_vehicle,
            vehicle_range,
        }
    }

    fn new(
        vehicles: &BTreeSet<VehicleID>,
        humans: &slotmapd::HopSlotMap<HumanID, HumanEnt>,
        companies: &slotmapd::HopSlotMap<CompanyID, CompanyEnt>,
    ) -> Self {
        let mut references = Self::for_vehicles(vehicles.iter().copied());
        for (id, human) in humans.iter() {
            references.record_human(id, human);
        }
        references.record_companies(humans, companies);
        references
    }

    #[inline]
    fn record_human(&mut self, id: HumanID, human: &HumanEnt) {
        let Some((first, last)) = self.vehicle_range else {
            return;
        };
        let mut record = |vehicle| {
            if vehicle < first || vehicle > last {
                return;
            }
            if let Some(refs) = self.by_vehicle.get_mut(&vehicle) {
                if refs.humans.last() != Some(&id) {
                    refs.humans.push(id);
                }
            }
        };
        let personal = human.router.personal_car;
        let selected = human.router.selected_vehicle().filter(|&vehicle| Some(vehicle) != personal);
        for vehicle in personal.into_iter().chain(selected).chain(driver_truck(human)) {
            record(vehicle);
        }
        if let Location::Vehicle(vehicle) = human.location {
            record(vehicle);
        }
        decision_vehicles(&human.decision.kind, &mut record);
        // A planned step may still name a previously selected vehicle.
        human.router.step_vehicles().for_each(record);
    }

    fn record_companies(
        &mut self,
        humans: &slotmapd::HopSlotMap<HumanID, HumanEnt>,
        companies: &slotmapd::HopSlotMap<CompanyID, CompanyEnt>,
    ) {
        for (id, company) in companies.iter() {
            let mut mentioned: BTreeSet<_> = company.comp.trucks.iter().copied().collect();
            if let Some(driver) = company.comp.driver.and_then(|driver| humans.get(driver)) {
                mentioned.extend(driver_truck(driver));
            }
            for vehicle in mentioned {
                if let Some(refs) = self.by_vehicle.get_mut(&vehicle) {
                    refs.companies.push(id);
                }
            }
        }
    }
}

fn driver_truck(human: &HumanEnt) -> Option<VehicleID> {
    match human.work.as_ref()?.kind {
        WorkKind::Driver { truck, .. } => Some(truck),
        WorkKind::Worker => None,
    }
}

fn decision_vehicles(decision: &HumanDecisionKind, record: &mut impl FnMut(VehicleID)) {
    match decision {
        HumanDecisionKind::SetVehicle(Some(id)) => {
            record(*id);
        }
        HumanDecisionKind::MultiStack(steps) => {
            for step in steps {
                decision_vehicles(step, record);
            }
        }
        _ => {}
    }
}

fn human_trade_participants<'a>(trades: impl Iterator<Item = &'a Trade>) -> BTreeSet<HumanID> {
    trades
        .flat_map(|trade| [trade.buyer.0, trade.seller.0])
        .filter_map(|soul| match soul {
            SoulID::Human(id) => Some(id),
            _ => None,
        })
        .collect()
}

fn clear_soul_references(sim: &mut Simulation, soul: SoulID) -> Option<Vec<CompanyID>> {
    let (world, resources) = sim.world_res();
    let seller = !matches!(soul, SoulID::Human(_));
    if seller {
        let shoppers = resources.write::<HouseholdClaims>().baskets.remove(&soul);
        if let Some(shoppers) = shoppers {
            let mut parking = resources.write::<ParkingManagement>();
            for id in shoppers {
                world.edit_human(id, |human| {
                    human
                        .household
                        .cancel(resources, BasketFailure::SellerRemoved);
                    human.router.walk_only_pickup = false;
                    cancel_trip(id, human, resources, &mut parking);
                });
            }
        }
    }
    // A soul that left with a closure settles its trades in the sweep.
    let staged = resources.read::<ClosureSweeps>().is_departed(soul);
    let mut market = resources.write::<Market>();
    let legacy_buyers = if seller && !staged {
        market.index_human_buyers(world);
        market.take_human_buyers(soul)
    } else {
        BTreeSet::new()
    };
    let mut infos = resources.write::<BuildingInfos>();
    let departure = match (soul, &mut world.departing) {
        (SoulID::Human(id), Some(batch)) => batch.pending.remove(&id).inspect(|_| {
            batch.removed_souls.insert(soul);
        }),
        _ => None,
    };
    let company_departure = matches!(soul, SoulID::GoodsCompany(_));
    if company_departure && !staged {
        world.company_departures.dropped.insert(soul);
    }
    if departure.is_some() || company_departure || staged {
        // Keep account and ownership changes in drop order. Only the shared
        // trade buffers and building occupancy lists can wait for the batch.
        market.remove_account(soul);
        infos.remove_soul_affiliations(soul);
    } else {
        market.remove(soul);
        infos.remove_soul(soul);
    }
    drop(infos);
    let bread = ItemID::new("bread");
    let retail = ItemID::new("retail-goods");
    let mut remove_human_trades = |human: &mut HumanEnt| {
        human.bought.0.retain(|&item, trades| {
            let count = trades.len();
            trades.retain(|trade| {
                if !trade.involves(soul) {
                    return true;
                }
                if item == retail {
                    market.cancel_retail_purchase(*trade, None);
                }
                false
            });
            if item == bread && count != 0 && trades.is_empty() {
                human.food.cancel_purchase();
            }
            !trades.is_empty() || count == 0
        });
    };
    let remove_company_trades = |company: &mut CompanyEnt| {
        company.sold.0.retain(|trade| !trade.involves(soul));
        for trades in company.bought.0.values_mut() {
            trades.retain(|trade| !trade.involves(soul));
        }
    };
    if let Some(entry) = departure {
        for buyer in entry.human_buyers {
            world.edit_human(buyer, &mut remove_human_trades);
        }
        for company in entry.company_traders {
            if let Some(company) = world.companies.get_mut(company) {
                remove_company_trades(company);
            }
        }
        return Some(entry.employers);
    }
    if staged {
        // The sweep visits every human and company and removes their trades with this soul, so
        // neither its buyers nor the companies are touched here.
        return Some(Vec::new());
    }
    if seller {
        for buyer in legacy_buyers {
            world.edit_human(buyer, &mut remove_human_trades);
        }
    } else {
        world.humans.edit_each_split(|_, human| {
            if human.bought.0.values().flatten().any(|trade| trade.involves(soul)) {
                remove_human_trades(human);
            }
        });
    }
    if !company_departure {
        for company in world.companies.values_mut() {
            remove_company_trades(company);
        }
    }
    None
}

pub(crate) fn clear_building_references(sim: &mut Simulation, id: BuildingID, door: Option<Vec3>) {
    clear_references(sim, &BTreeMap::from([(id, door)]), None, false);
}

pub(crate) fn clear_abandoned_home_references(sim: &mut Simulation, homes: &[(BuildingID, Vec3)]) {
    let buildings = homes.iter().map(|&(id, door)| (id, Some(door))).collect();
    clear_references(sim, &buildings, None, false);

    let (world, resources) = sim.world_res();
    let infos = resources.read::<BuildingInfos>();
    // Eviction has already removed or reassigned residence memberships. Only
    // actual command-buffer deletions will consume entries from this index.
    let departing: BTreeMap<_, Departure> = world
        .humans
        .iter()
        .filter(|(id, human)| {
            buildings.contains_key(&human.home.house)
                && infos.residence_of(SoulID::Human(*id)).is_none()
        })
        .map(|(id, _)| (id, Departure::default()))
        .collect();
    if departing.len() < 2 {
        return;
    }
    drop(infos);
    prepare_human_departures(sim, departing, None);
}

/// Remove one batch and drain its vehicle callbacks before the next batch starts.
pub(super) fn flush_demographic_departures(sim: &mut Simulation, ids: &[HumanID]) {
    let departing: BTreeMap<_, _> = ids
        .iter()
        .copied()
        .filter(|&id| sim.get(id).is_some())
        .map(|id| {
            (
                id,
                Departure {
                    demographic: true,
                    ..Departure::default()
                },
            )
        })
        .collect();
    if !departing.is_empty() {
        prepare_human_departures(sim, departing, None);
        let batch = sim
            .world
            .departing
            .as_mut()
            .expect("prepared demographic departure");
        let drivers: BTreeSet<_> = batch
            .pending
            .iter_mut()
            .filter_map(|(&id, entry)| {
                entry.cargo_cancelled = entry.driver;
                entry.driver.then_some(id)
            })
            .collect();
        cancel_departing_drivers(sim, &drivers);
    }
    sim.read::<ParCommandBuffer<HumanEnt>>().kill_all(ids);
    crate::utils::scheduler::drain_commands(sim);
    debug_assert!(sim.world.departing.is_none());
}

fn prepare_human_departures(
    sim: &mut Simulation,
    mut departing: BTreeMap<HumanID, Departure>,
    closed_home: Option<(BuildingID, Vec3)>,
) {
    let departing_range = *departing.first_key_value().expect("departure batch").0
        ..=*departing.last_key_value().expect("departure batch").0;
    let (world, resources) = sim.world_res();
    let tiers = resources.read::<JobTiers>();
    for (&id, entry) in &mut departing {
        entry.driver = world.humans.get(id).and_then(driver_truck).is_some();
        if let Some(job) = tiers.assign.get(&id) {
            if let Some(entity) = world.companies.get(job.company) {
                entry.employers.push(job.company);
                entry.driver |= entity.comp.driver == Some(id);
            }
        }
    }
    // During a single house closure, all three indexes need the same residents.
    // Build them before the command drain while the routes and cars still exist.
    let mut vehicle_references = closed_home.map(|_| {
        VehicleDepartureReferences::for_vehicles(departing.keys().filter_map(|&id| {
            world.humans.get(id)?.router.personal_car
        }))
    }).filter(|references| !references.by_vehicle.is_empty());
    let check_baskets = closed_home.is_some() && !resources.read::<HouseholdClaims>().baskets.is_empty();
    let mut site_humans = Vec::new();
    for (buyer, human) in world.humans.iter() {
        if let Some((site, door)) = closed_home {
            if building_references(human, |id| id == site, |id| (id == site).then_some(door), check_baskets).is_some() {
                site_humans.push(buyer);
            }
        }
        if let Some(references) = &mut vehicle_references {
            references.record_human(buyer, human);
        }
        for soul in human.bought.0.values().flatten().flat_map(|trade| [trade.buyer.0, trade.seller.0]) {
            let entry = match soul {
                SoulID::Human(id) if departing_range.contains(&id) => departing.get_mut(&id),
                _ => None,
            };
            if let Some(entry) = entry {
                if entry.human_buyers.last() != Some(&buyer) {
                    entry.human_buyers.push(buyer);
                }
            }
        }
    }
    for (company, entity) in world.companies.iter() {
        let trades = entity
            .sold
            .0
            .iter()
            .chain(entity.bought.0.values().flatten());
        for id in human_trade_participants(trades) {
            if let Some(entry) = departing.get_mut(&id) {
                entry.company_traders.push(company);
            }
        }
        if !tiers.indexed {
            let mut workers: BTreeSet<_> = entity.workers.0.iter().copied().collect();
            workers.extend(entity.comp.driver);
            for id in workers {
                if let Some(entry) = departing.get_mut(&id) {
                    if entry.employers.last() != Some(&company) {
                        entry.employers.push(company);
                    }
                    entry.driver |= entity.comp.driver == Some(id);
                }
            }
        }
    }
    if let Some(references) = &mut vehicle_references {
        references.record_companies(&world.humans, &world.companies);
    }
    if let Some((site, _)) = closed_home {
        world.company_departures.indexed_site = Some((site, site_humans));
    }
    debug_assert!(world.departing.is_none());
    world.departing = Some(DepartureReferences {
        pending: departing,
        vehicle_references,
        ..DepartureReferences::default()
    });
    resources
        .read::<ParCommandBuffer<HumanEnt>>()
        .exec_ent(HumanID::default(), finish_human_departures);
}

fn finish_human_departures(sim: &mut Simulation) {
    let (world, resources) = sim.world_res();
    let mut batch = world.departing.take().expect("active departure batch");
    if !batch.removed_souls.is_empty() {
        resources
            .write::<Market>()
            .remove_cached_trades(&batch.removed_souls);
        resources
            .write::<BuildingInfos>()
            .remove_soul_occupancy(&batch.removed_souls);
    }
    batch.pending.clear();
    batch.removed_souls.clear();
    if batch.removed_vehicles.len() > 1
        || !batch.cancelled_trucks.is_empty()
        || (batch.vehicle_references.is_some() && !batch.removed_vehicles.is_empty())
    {
        world.departing = Some(batch);
        resources
            .read::<ParCommandBuffer<VehicleEnt>>()
            .exec_ent(VehicleID::default(), |sim| {
                sim.world.departing = None;
            });
    }
}

struct BuildingReferences {
    door: Option<Vec3>,
    seller_removed: bool,
    route_affected: bool,
    food_affected: bool,
}

#[inline]
fn building_references(
    human: &HumanEnt,
    includes: impl Fn(BuildingID) -> bool + Copy,
    exit_door: impl Fn(BuildingID) -> Option<Vec3>,
    check_baskets: bool,
) -> Option<BuildingReferences> {
    let door = match human.location {
        Location::Building(id) => exit_door(id),
        _ => None,
    };
    let seller_removed = check_baskets && human.household.reservation.as_ref()
        .is_some_and(|basket| includes(basket.building));
    let work_affected = human.work.as_ref().is_some_and(|work| {
        includes(work.workplace)
            || matches!(&work.kind, WorkKind::Driver { deliver_order: Some(site), .. } if includes(*site))
    });
    let route_affected = human.router.references_any_building(includes)
        || human.decision.kind.references_any_building(includes);
    let food_affected = human.food.references_store(includes);
    (door.is_some() || seller_removed || work_affected || route_affected || food_affected)
        .then_some(BuildingReferences { door, seller_removed, route_affected, food_affected })
}

pub(crate) fn site_references_in_use(
    sim: &Simulation,
    includes: impl Fn(BuildingID) -> bool + Copy,
) -> bool {
    sim.world().humans.values().any(|human| {
        building_references(
            human,
            includes,
            |id| includes(id).then_some(Vec3::ZERO),
            true,
        )
        .is_some()
    })
}

/// `staged` marks a closure-sweep visit: the humans in `affected` are the whole call, so a freed
/// driver is cleared on its employer instead of by a scan of every company.
fn clear_references(
    sim: &mut Simulation,
    buildings: &BTreeMap<BuildingID, Option<Vec3>>,
    affected: Option<Vec<HumanID>>,
    staged: bool,
) {
    let (world, resources) = sim.world_res();
    let mut parking = resources.write::<ParkingManagement>();
    let fleet = resources.read::<super::service_dispatch::FireFleet>();
    let mut returning_trucks = BTreeSet::new();
    let mut idle_drivers = BTreeSet::new();
    let mut staged_drivers = Vec::new();
    let includes = |id| buildings.contains_key(&id);
    let mut clear = |human_id, human: &mut crate::world::HumanEdit<'_>| {
        let Some(BuildingReferences { door, seller_removed, route_affected, food_affected }) =
            building_references(human, includes, |id| buildings.get(&id).copied().flatten(), true)
        else {
            return;
        };
        if food_affected {
            human.food.forget_if(includes);
        }
        if seller_removed {
            human
                .household
                .cancel(resources, BasketFailure::SellerRemoved);
            human.router.walk_only_pickup = false;
        }
        let mut cancel = door.is_some() || seller_removed;
        if let Some(work) = &mut human.work {
            if buildings.contains_key(&work.workplace) {
                crate::health::set_ambulance_worker(resources, work.workplace, human_id, false);
                human.work = None;
                human.household.attended_shift = None;
                labor::apply_for_job(resources, human_id, human.trans.pos.xy());
                cancel = true;
            } else if let WorkKind::Driver {
                deliver_order,
                truck,
                ..
            } = &mut work.kind
            {
                if deliver_order.is_some_and(|id| buildings.contains_key(&id)) {
                    *deliver_order = None;
                    resources
                        .write::<Dispatcher>()
                        .free(DispatchID::SmallTruck(*truck));
                    returning_trucks.insert(*truck);
                    match work.employer.filter(|_| staged) {
                        Some(employer) => staged_drivers.push((human_id, employer)),
                        None => {
                            idle_drivers.insert(human_id);
                        }
                    }
                    work.kind = WorkKind::Worker;
                    cancel = true;
                }
            }
        }

        if let Some(door) = door {
            move_outside(human, door, resources);
        }
        cancel |= route_affected;
        if cancel && !fleet.deployed(human_id) {
            if let Location::Vehicle(vehicle) = human.location {
                if let Some(body) = world.vehicles.get_mut(vehicle) {
                    if matches!(body.vehicle.kind, VehicleKind::Truck) {
                        returning_trucks.insert(vehicle);
                    } else {
                        body.it = Itinerary::NONE;
                    }
                }
            }
            if collected_load_goes_on(human, includes) {
                // The supplier is gone but its stock is aboard: only the route
                // pointed there. The drive back and the unload stay on the stack.
                human.router.cancel_route(&mut parking);
                human.it = Itinerary::NONE;
            } else {
                cancel_trip(human_id, human, resources, &mut parking);
            }
        }
    };
    if let Some(affected) = affected {
        for id in affected {
            world.humans.edit_guarded(id, |human| clear(id, human));
        }
    } else {
        world.humans.edit_each_split(clear);
    }
    drop(parking);
    drop(fleet);
    // A closed site's occupancy list went with its info record on the loss tick, so a sweep
    // visit has nothing to clear and does not walk the batch's sites.
    if !staged {
        let mut infos = resources.write::<BuildingInfos>();
        for (&id, door) in buildings {
            if let Some(info) = infos.get_mut(id).filter(|_| door.is_some()) {
                info.inside.clear();
            }
        }
    }
    for (driver, employer) in staged_drivers {
        if let Some(company) = world.companies.get_mut(employer) {
            if company.comp.driver == Some(driver) {
                company.comp.driver = None;
            }
        }
    }
    if !idle_drivers.is_empty() {
        for company in world.companies.values_mut() {
            if company
                .comp
                .driver
                .is_some_and(|driver| idle_drivers.contains(&driver))
            {
                company.comp.driver = None;
            }
        }
    }
    for truck in returning_trucks {
        return_truck_to_depot(sim, truck);
    }
}

/// A freight driver whose truck has collected its load and whose remaining
/// decisions (the drive to the depot and the unload) do not involve the
/// removed buildings.
fn collected_load_goes_on(human: &HumanEnt, includes: impl Fn(BuildingID) -> bool + Copy) -> bool {
    matches!(
        human.work.as_ref().map(|work| work.kind),
        Some(WorkKind::Driver {
            load: Some(token),
            deliver_order: Some(destination),
            ..
        }) if !includes(destination)
            && human.decision.kind.references_load(token)
            && !human.decision.kind.references_any_building(includes)
    )
}

fn truck_company(sim: &Simulation, truck: VehicleID) -> Option<CompanyID> {
    sim.world
        .companies
        .iter()
        .find_map(|(id, company)| company.comp.trucks.contains(&truck).then_some(id))
}

/// Keep an edited return assigned to its fleet and settle it at the depot if
/// the route or the depot's curb is gone.
pub(crate) fn reanchor_truck_return(
    sim: &mut Simulation,
    truck: VehicleID,
    try_route: bool,
    remaining: &mut usize,
) -> bool {
    let vehicle = &sim.world.vehicles[truck];
    let VehicleState::ReturningToDepot { spot, .. } = &vehicle.vehicle.state else {
        return false;
    };
    let Some(company) = sim.read::<ParkingManagement>().return_depot(spot.id()) else {
        return false;
    };
    let Some(company_ent) = sim.world.companies.get(company) else {
        return false;
    };
    let site = company_ent.comp.building;
    let map = sim.map();
    let Some(door) = map.get(site).map(|building| building.door_pos) else {
        return false;
    };
    let trans = vehicle.trans;
    let spot = crate::transportation::reserve_replacement_bay(
        &map,
        &mut sim.write::<ParkingManagement>(),
        Transform::new_dir(door, trans.dir),
        false,
        remaining,
    );
    let route = spot.as_ref().and_then(|(spot, _)| {
        if try_route {
            crate::transportation::edit_return_route(&map, trans.pos, spot.id(), remaining)
        } else {
            None
        }
    });
    drop(map);
    match (spot, route) {
        (Some((spot, _)), Some(route)) => {
            let mut parking = sim.resources.write::<ParkingManagement>();
            parking.claim_truck_return(&spot, truck, company);
            let actor = &mut sim.world.vehicles[truck];
            let old = std::mem::replace(
                &mut actor.vehicle.state,
                VehicleState::ReturningToDepot {
                    spot,
                    stopped_ticks: 0,
                },
            );
            if let VehicleState::ReturningToDepot { spot, .. } = old {
                parking.free(spot);
            }
            actor.it = route;
        }
        (Some((spot, pose)), None) => {
            crate::transportation::park_edited_vehicle(
                sim,
                truck,
                pose,
                VehicleState::Parked(spot),
            );
        }
        (None, _) => {
            crate::transportation::park_edited_vehicle(
                sim,
                truck,
                Transform::new_dir(door, trans.dir),
                VehicleState::ParkedAtDepot,
            );
        }
    }
    true
}

pub(crate) fn abort_freight_trip(
    sim: &mut Simulation,
    driver: HumanID,
    truck: VehicleID,
    token: LoadId,
    used_truck: bool,
) {
    if sim.read::<CargoBook>().manifest_for(truck).is_some() {
        return;
    }
    stop_freight_driver(sim, driver, truck, |human| {
        human.decision.kind.references_load(token)
    });
    recall_truck(sim, truck, used_truck);
}

/// Brings an empty truck back to its depot when its return leg kept failing or
/// its driver left. A driver still on a trip with the truck is freed; any other
/// trip of theirs goes on. A truck parked away from the depot is replaced there.
pub(crate) fn recover_empty_truck(sim: &mut Simulation, driver: HumanID, truck: VehicleID) {
    if sim.read::<CargoBook>().manifest_for(truck).is_some() {
        return;
    }
    stop_freight_driver(sim, driver, truck, |human| {
        human.router.selected_vehicle() == Some(truck)
            || human.decision.kind.references_vehicle(truck)
    });
    if let Some(company) = truck_company(sim, truck) {
        recall_company_truck(sim, truck, company, truck_is_away(sim, truck, company));
    }
}

fn truck_is_away(sim: &Simulation, truck: VehicleID, company: CompanyID) -> bool {
    let depot = sim
        .map()
        .get(sim.world.companies[company].comp.building)
        .map(|building| building.door_pos);
    sim.get(truck).is_some_and(|vehicle| {
        depot.is_none_or(|door| vehicle.trans.pos.distance(door) > NEAR_PARKING_RADIUS)
    })
}

fn stop_freight_driver(
    sim: &mut Simulation,
    driver: HumanID,
    truck: VehicleID,
    on_trip: impl Fn(&HumanEnt) -> bool,
) {
    let (world, resources) = sim.world_res();
    world.humans.edit(driver, |human| {
        let riding = human.location == Location::Vehicle(truck);
        if riding {
            let pos = world
                .vehicles
                .get(truck)
                .map_or(human.trans.pos, |v| v.trans.pos);
            move_outside(human, pos, resources);
        }
        if riding || on_trip(human) {
            if human.router.selected_vehicle() == Some(truck) {
                human.router.use_vehicle(human.router.personal_car);
            }
            cancel_trip(
                driver,
                human,
                resources,
                &mut resources.write::<ParkingManagement>(),
            );
        }
    });
}

/// Returns a truck to its depot. A truck that is parked, parking or left off the
/// road away from the depot is replaced by a new one there.
fn recall_truck(sim: &mut Simulation, truck: VehicleID, away: bool) {
    if let Some(company) = truck_company(sim, truck) {
        recall_company_truck(sim, truck, company, away);
    }
}

fn recall_company_truck(sim: &mut Simulation, truck: VehicleID, company: CompanyID, away: bool) {
    if away
        && sim.get(truck).is_some_and(|vehicle| {
            matches!(
                vehicle.vehicle.state,
                VehicleState::Parked(_)
                    | VehicleState::RoadToPark(..)
                    | VehicleState::ParkedOffRoad
            )
        })
        && replace_truck_at_depot(sim, truck)
    {
        return;
    }
    return_company_truck_to_depot(sim, truck, company);
}

/// Replaces `truck` with a new one parked at its company's depot.
fn replace_truck_at_depot(sim: &mut Simulation, truck: VehicleID) -> bool {
    let Some(company) = truck_company(sim, truck) else {
        return false;
    };
    let depot = sim.get(company).unwrap().comp.building;
    let Some(door) = sim.map().get(depot).map(|building| building.door_pos) else {
        return false;
    };
    let replacement = spawn_truck_at_depot(sim, door);
    replace_truck(sim, company, truck, replacement);
    true
}

fn return_truck_to_depot(sim: &mut Simulation, truck: VehicleID) {
    if let Some(company) = truck_company(sim, truck) {
        return_company_truck_to_depot(sim, truck, company);
    }
}

pub(crate) fn recall_departed_driver(sim: &mut Simulation, driver: HumanID, recall: DriverRecall) {
    let Some(truck) = recall.truck else { return };
    crate::economy::cargo::forget_driver_return(sim, driver, truck);
    sim.write::<Dispatcher>()
        .free(DispatchID::SmallTruck(truck));
    if let Some(company) = recall.employer.filter(|&company| {
        sim.get(company)
            .is_some_and(|entity| entity.comp.trucks.contains(&truck))
    }) {
        let replace = recall.away
            && sim.get(truck).is_some_and(|vehicle| {
                matches!(
                    vehicle.vehicle.state,
                    VehicleState::Parked(_) | VehicleState::RoadToPark(..)
                )
            });
        if replace {
            let depot = sim.get(company).unwrap().comp.building;
            let door = sim.map().get(depot).map(|building| building.door_pos);
            if let Some(door) = door {
                let replacement = spawn_truck_at_depot(sim, door);
                replace_truck(sim, company, truck, replacement);
            }
        } else {
            return_company_truck_to_depot(sim, truck, company);
        }
    }
}

fn return_company_truck_to_depot(sim: &mut Simulation, truck: VehicleID, company: CompanyID) {
    let Some(vehicle) = sim.get(truck) else {
        return;
    };
    // A road edit left it beside the road with nowhere to drive from.
    if matches!(vehicle.vehicle.state, VehicleState::ParkedOffRoad) {
        replace_truck_at_depot(sim, truck);
        return;
    }
    if !matches!(
        vehicle.vehicle.state,
        VehicleState::Driving | VehicleState::Panicking(_)
    ) {
        return;
    }
    let map = sim.map();
    let building = sim.get(company).unwrap().comp.building;
    let Some(depot) = map.get(building) else {
        return; // Removing the company also removes its fleet.
    };
    let door = depot.door_pos;
    let spot = sim.write::<ParkingManagement>().reserve_freight_curb(
        &map,
        building,
        door,
        Some(vehicle.trans.pos),
        crate::map_dynamic::FreightParking::EmptyReturn,
    );
    let Ok(spot) = spot else {
        drop(map);
        let replacement = spawn_truck_at_depot(sim, door);
        replace_truck(sim, company, truck, replacement);
        return;
    };
    let tick = sim.read::<GameTime>().tick;
    let route = spot.park_pos(&map).and_then(|target| {
        Itinerary::route(tick, vehicle.trans.pos, target, &map, PathKind::Vehicle)
    });
    drop(map);
    if let Some(route) = route {
        sim.write::<ParkingManagement>()
            .claim_truck_return(&spot, truck, company);
        let vehicle = sim.world.vehicles.get_mut(truck).unwrap();
        vehicle.it = route;
        vehicle.vehicle.state = VehicleState::ReturningToDepot {
            spot,
            stopped_ticks: 0,
        };
    } else {
        respawn_company_truck_at_depot(sim, truck, spot, company);
    }
}

pub(crate) fn reroute_truck_return(sim: &mut Simulation, truck: VehicleID) {
    let Some(vehicle) = sim.world.vehicles.get_mut(truck) else {
        return;
    };
    let state = std::mem::replace(&mut vehicle.vehicle.state, VehicleState::Driving);
    if let VehicleState::ReturningToDepot { spot, .. } = state {
        sim.write::<ParkingManagement>().free(spot);
        return_truck_to_depot(sim, truck);
    } else {
        vehicle.vehicle.state = state;
    }
}

pub(crate) fn finish_truck_return(sim: &mut Simulation, truck: VehicleID) {
    let Some(vehicle) = sim.world.vehicles.get_mut(truck) else {
        return;
    };
    let state = std::mem::replace(&mut vehicle.vehicle.state, VehicleState::Driving);
    let VehicleState::ReturningToDepot { spot, .. } = state else {
        vehicle.vehicle.state = state;
        return;
    };

    let map = sim.resources.read::<Map>();
    let Some(parking) = spot.get(&map.parking) else {
        drop(map);
        sim.write::<ParkingManagement>().free(spot);
        return_truck_to_depot(sim, truck);
        return;
    };
    let arrived = vehicle.it.has_ended(0.0)
        && spot
            .park_pos(&map)
            .is_some_and(|pos| pos.distance(vehicle.trans.pos) <= 2.0 * OBJECTIVE_OK_DIST);
    if arrived {
        vehicle.it = Itinerary::NONE;
        vehicle.begin_parking(
            truck,
            parking.trans,
            spot,
            &mut sim.resources.write::<ParkingManagement>(),
        );
    } else {
        drop(map);
        respawn_truck_at_depot(sim, truck, spot);
    }
}

fn respawn_truck_at_depot(sim: &mut Simulation, truck: VehicleID, spot: SpotReservation) {
    let Some(company) = truck_company(sim, truck) else {
        sim.write::<ParkingManagement>().free(spot);
        sim.read::<ParCommandBuffer<VehicleEnt>>().kill(truck);
        return;
    };
    respawn_company_truck_at_depot(sim, truck, spot, company);
}

fn respawn_company_truck_at_depot(
    sim: &mut Simulation,
    truck: VehicleID,
    spot: SpotReservation,
    company: CompanyID,
) {
    let replacement = spawn_parked_vehicle_with_spot(sim, VehicleKind::Truck, spot)
        .expect("reserved depot parking spot");
    replace_truck(sim, company, truck, replacement);
}

fn replace_truck(sim: &mut Simulation, id: CompanyID, old: VehicleID, new: VehicleID) {
    let company = sim.world.companies.get_mut(id).unwrap();
    let truck = company
        .comp
        .trucks
        .iter_mut()
        .find(|truck| **truck == old)
        .unwrap();
    *truck = new;
    let depot = company.comp.building;
    let mut transferred = None;
    // Its driver keeps the job with the new truck, so removing the old one does not
    // cancel whatever trip they are on now.
    for &driver in company.workers.0.iter().chain(&company.comp.driver) {
        sim.world.humans.edit(driver, |human| {
            if let Some(work) = &mut human.work {
                let WorkKind::Driver { truck, .. } = &mut work.kind else {
                    return;
                };
                if *truck == old {
                    *truck = new;
                    if work.workplace == depot
                        && work.employer.is_none_or(|employer| employer == id)
                        && owns_truck_assignment(company, driver, new)
                    {
                        transferred = Some(driver);
                    }
                }
            }
        });
    }
    if let Some(driver) = transferred {
        let epoch = sim.read::<crate::info_views::Observation>().world_epoch;
        sim.read::<CargoBook>()
            .manifest_drivers
            .lock()
            .unwrap()
            .assign(
                epoch,
                new,
                crate::info_views::freight::Assignment {
                    company: id,
                    depot,
                    driver,
                },
            );
    }
    sim.read::<ParCommandBuffer<VehicleEnt>>().kill(old);
}

pub(crate) fn hold_health_patient(sim: &mut Simulation, patient: HumanID) {
    let (world, resources) = sim.world_res();
    world.humans.edit_guarded(patient, |human| {
        cancel_trip(patient, human, resources, &mut resources.write::<ParkingManagement>());
    });
}

pub(crate) fn discharge_health_patient(
    sim: &mut Simulation,
    patient: HumanID,
    clinic: BuildingID,
    door: Vec3,
    boarded: bool,
) {
    let (world, resources) = sim.world_res();
    world.humans.edit_guarded(patient, |human| {
        let position = match human.location {
            Location::Building(site) if site == clinic => Some(door),
            Location::Vehicle(vehicle) if boarded => {
                Some(world.vehicles.get(vehicle).map_or(door, |v| v.trans.pos))
            }
            _ => None,
        };
        if let Some(position) = position {
            move_outside(human, position, resources);
        }
        if matches!(human.location, Location::Transit(_)) {
            human.router.cancel_at_alight();
        }
        cancel_trip(patient, human, resources, &mut resources.write::<ParkingManagement>());
    });
}

fn move_outside(human: &mut HumanEnt, pos: Vec3, resources: &Resources) {
    let recovered = crate::transportation::tram_grant::pedestrian_recovery_position(resources, pos);
    let mut grid = resources.write::<TransportGrid>();
    if let Some(collider) = human.collider.take() {
        grid.remove_maintain(collider.0);
    }
    human.collider = recovered.map(|pos| put_pedestrian_in_transport_grid(&mut grid, pos));
    human.location = Location::Outside;
    if let Some(pos) = recovered {
        human.trans.pos = pos;
    }
    human.speed.0 = 0.0;
}

fn cancel_trip(
    id: HumanID,
    human: &mut HumanEnt,
    resources: &Resources,
    parking: &mut ParkingManagement,
) {
    cancel_visit(id, human, resources);
    human
        .household
        .cancel(resources, BasketFailure::RouteInterrupted);
    human.household.homebound_until = None;
    human.router.walk_only_pickup = false;
    if crate::map_dynamic::transit::on_route_cancelled(human, resources) {
        return;
    }
    human.router.cancel_route(parking);
    human.it = Itinerary::NONE;
    human.decision = Default::default();
}

/// End transport interrupted by demolition and restore the person's occupancy.
pub(crate) fn settle_transport_edit(sim: &mut Simulation, id: HumanID, fallback: Vec3) {
    let (world, resources) = sim.world_res();
    let home = world.humans.get(id).and_then(|human| {
        let house = human.home.house;
        resources
            .read::<Map>()
            .get(house)
            .map(|building| (house, building.door_pos))
    });
    world.edit_human(id, |human| {
        cancel_trip(
            id,
            human,
            resources,
            &mut resources.write::<ParkingManagement>(),
        );
        if let Location::Building(previous) = human.location {
            if home.is_some_and(|(house, _)| house == previous) {
                return;
            }
            resources
                .write::<BuildingInfos>()
                .get_out(previous, SoulID::Human(id));
        }
        if let Some((house, door)) = home {
            if let Some(collider) = human.collider.take() {
                resources
                    .write::<TransportGrid>()
                    .remove_maintain(collider.0);
            }
            human.location = Location::Building(house);
            human.trans.pos = door;
            human.speed.0 = 0.0;
            resources
                .write::<BuildingInfos>()
                .get_in(house, SoulID::Human(id));
        } else {
            move_outside(human, fallback, resources);
        }
    });
}

fn detach_transit_vehicle(sim: &mut Simulation, id: VehicleID, position: Vec3) {
    crate::map_dynamic::transit::on_vehicle_dropped(sim, id, position);
}

/// Settlement units per tick, shared by every class of staged closure work. One unit is a
/// human slot visited, a company slot visited, a ledger record inspected or a cargo record released.
pub const SETTLE_UNITS: u32 = 512;
/// Units each class is guaranteed per tick while it has work.
pub const SETTLE_FLOOR: u32 = SETTLE_UNITS / 4;
/// Finished passes kept for the scenario runner and tests.
const PASS_HISTORY: usize = 64;
const LAST_PASS_ID: u64 = u64::MAX - 2;

fn next_pass_id(id: u64) -> u64 {
    if id == LAST_PASS_ID {
        0
    } else {
        id + 1
    }
}

/// Whether a remnant still owes company-side settlement.
pub fn site_settling(sim: &Simulation, site: BuildingID) -> bool {
    sim.world
        .company_departures
        .removed_sites
        .contains_key(&site)
}

/// Sites closed together and the souls that left with them.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Batch {
    /// Closed site to its door, as `CompanyDepartures.removed_sites` keeps it.
    #[serde(deserialize_with = "bounded::sites")]
    pub sites: BTreeMap<BuildingID, Vec3>,
    /// Souls removed by these closures.
    #[serde(deserialize_with = "bounded::set")]
    pub departed: BTreeSet<SoulID>,
    /// Vehicles of the departed: their personal cars and the trucks of their companies. They are
    /// gone; what still names them is scrubbed in the sweep.
    #[serde(deserialize_with = "bounded::set")]
    pub cars: BTreeSet<VehicleID>,
    #[serde(deserialize_with = "bounded::map")]
    pub(crate) driver_recalls: BTreeMap<HumanID, DriverRecall>,
    #[serde(deserialize_with = "bounded::set")]
    pub(crate) stranded_sources: BTreeSet<CompanyID>,
    #[serde(deserialize_with = "bounded::map")]
    pub(crate) terminals: BTreeMap<BuildingID, crate::FreightStationID>,
    #[serde(deserialize_with = "bounded::set")]
    pub(crate) terminal_trains: BTreeSet<TrainID>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub(crate) struct DriverRecall {
    pub truck: Option<VehicleID>,
    pub employer: Option<CompanyID>,
    pub away: bool,
}

impl Batch {
    fn is_empty(&self) -> bool {
        self.sites.is_empty()
            && self.departed.is_empty()
            && self.cars.is_empty()
            && self.driver_recalls.is_empty()
            && self.stranded_sources.is_empty()
            && self.terminals.is_empty()
            && self.terminal_trains.is_empty()
    }
}

/// One settlement pass over the world as it was when the pass started.
///
/// `HopSlotMap` cannot resume at a slot, so the occupied slots are recorded in slot order at the
/// start (G-iter fallback): `humans` and `companies` hold their keys and the cursors index them.
/// A soul spawned after the start is never visited; it cannot hold a reference to the batch's sites
/// because producers are gated. `*_end` is one past the highest occupied slot at the start.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Pass {
    pub id: u64,
    pub batch: Batch,
    pub started: Tick,
    pub human_end: u32,
    pub human_cursor: u32,
    pub company_end: u32,
    pub company_cursor: u32,
    /// Upper bound of the cargo work owned by the batch when the pass started.
    pub cargo_at_start: u32,
    pub human_partial: bool,
    pub company_partial: bool,
    human_record: LedgerCursor,
    company_record: LedgerCursor,
    record_work: [u64; 2],
    #[serde(deserialize_with = "bounded::list")]
    humans: Vec<HumanID>,
    #[serde(deserialize_with = "bounded::list")]
    companies: Vec<CompanyID>,
}

/// A position in the current entity's ledger. Vectors are read from the back so an
/// ordinary update that shortens a list cannot invalidate the unexamined prefix.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
enum LedgerCursor {
    #[default]
    Start,
    Sold(usize),
    Bought(ItemID, usize),
    Workers(usize),
    Driver,
    Done,
}

/// Progress and departure data of the staged closure sweep. Persisted in `closure_sweeps`.
#[derive(Default, Serialize, Deserialize)]
pub struct ClosureSweeps {
    pub pass: Option<Pass>,
    pub next: Batch,
    pub next_pass_id: u64,
    /// Departed souls whose cached trades and occupancy are not purged yet.
    #[serde(skip)]
    fresh: BTreeSet<SoulID>,
    #[serde(skip)]
    dropping_import_trucks: BTreeSet<VehicleID>,
    #[serde(skip)]
    pub budget: SettleBudget,
    #[serde(skip)]
    pub meters: ClosureMeters,
}

/// Units per tick and the per-class floor. Tests shrink them to exercise the budget.
#[derive(Clone, Copy, Debug)]
pub struct SettleBudget {
    pub units: u32,
    pub floor: u32,
}

impl Default for SettleBudget {
    fn default() -> Self {
        Self {
            units: SETTLE_UNITS,
            floor: SETTLE_FLOOR,
        }
    }
}

/// Class indexes of `SettleMeter` arrays.
pub const HUMANS: usize = 0;
pub const COMPANIES: usize = 1;
pub const CARGO: usize = 2;

/// Work done by one `closure_update`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SettleMeter {
    /// Elapsed tick of the update.
    pub tick: u64,
    pub pass: u64,
    pub settle_units: u32,
    pub human_slots_visited: u32,
    pub company_slots_visited: u32,
    pub trade_records_removed: u32,
    /// Records tested, including surviving trades and roster entries.
    pub entity_records_examined: [u32; 2],
    pub cargo_records_released: u32,
    /// Closed-clinic bed claims released within the human slot visits.
    pub health_beds_released: u32,
    /// Most records inspected in one entity's settlement slice.
    pub max_entity_records: u32,
    /// Units spent per class (humans, companies, cargo).
    pub class_units: [u32; 3],
    /// Whether each class had work when the tick began.
    pub class_had_work: [bool; 3],
    /// Highest slot index visited among humans and companies.
    pub max_human_slot: Option<u32>,
    pub max_company_slot: Option<u32>,
}

/// A completed pass and the inputs of its completion bound.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PassRecord {
    pub id: u64,
    pub started: u64,
    pub finished: u64,
    pub sites: u32,
    pub departed: u32,
    pub human_end: u32,
    pub company_end: u32,
    pub cargo_at_start: u32,
    pub floor: u32,
    pub entity_records_examined: [u64; 2],
    /// Maximum of the three class workloads divided by the floor, rounded up.
    pub t_pass: u64,
    pub trade_records_removed: u64,
    pub cargo_records_released: u64,
}

/// Counters for the scenario runner. Not persisted.
#[derive(Clone, Debug, Default)]
pub struct ClosureMeters {
    pub last: SettleMeter,
    pub peak_settle_units: u32,
    pub peak_max_entity_records: u32,
    /// Work of the local-synchronous part of each closure, in items.
    pub closure_local_units: u64,
    pub closure_index_units: u64,
    pub max_closure_local_units: u32,
    pub max_local_overrun: u32,
    pub evictee_candidates_scanned: u64,
    pub passes: Vec<PassRecord>,
    pass_trades: u64,
    pass_cargo: u64,
}

impl ClosureSweeps {
    /// No site is waiting or being settled.
    pub fn is_idle(&self) -> bool {
        self.pass.is_none() && self.next.is_empty()
    }

    /// The site is closed and still owes settlement.
    pub fn pending_site(&self, site: BuildingID) -> bool {
        self.next.sites.contains_key(&site)
            || self
                .pass
                .as_ref()
                .is_some_and(|pass| pass.batch.sites.contains_key(&site))
    }

    pub(crate) fn owes_human_site_visit(&self, site: BuildingID, person: HumanID) -> bool {
        if self.next.sites.contains_key(&site) {
            return true;
        }
        let Some(pass) = self
            .pass
            .as_ref()
            .filter(|pass| pass.batch.sites.contains_key(&site))
        else {
            return false;
        };
        // A partial slot has already run site settlement. Only its trade ledger remains.
        let first = (pass.human_cursor as usize).saturating_add(usize::from(pass.human_partial));
        pass.humans.get(first..).is_some_and(|remaining| {
            remaining
                .binary_search_by_key(&slot_of(person), |&id| slot_of(id))
                .is_ok_and(|index| remaining[index] == person)
        })
    }

    /// The car belonged to a soul that left with a closure whose settlement is not finished.
    pub(crate) fn is_departed_car(&self, car: VehicleID) -> bool {
        self.next.cars.contains(&car)
            || self
                .pass
                .as_ref()
                .is_some_and(|pass| pass.batch.cars.contains(&car))
    }

    pub(crate) fn stranded_source(&self, company: CompanyID) -> bool {
        self.next.stranded_sources.contains(&company)
            || self
                .pass
                .as_ref()
                .is_some_and(|pass| pass.batch.stranded_sources.contains(&company))
    }

    pub(crate) fn pending_terminal(&self, endpoint: Endpoint) -> bool {
        let SoulID::FreightStation(station) = endpoint.soul else {
            return false;
        };
        self.next.terminals.get(&endpoint.building) == Some(&station)
            || self
                .pass
                .as_ref()
                .is_some_and(|pass| pass.batch.terminals.get(&endpoint.building) == Some(&station))
    }

    pub(crate) fn pending_terminal_train(&self, train: TrainID) -> bool {
        self.next.terminal_trains.contains(&train)
            || self
                .pass
                .as_ref()
                .is_some_and(|pass| pass.batch.terminal_trains.contains(&train))
    }

    pub(crate) fn drop_import_truck(&mut self, truck: VehicleID) {
        self.dropping_import_trucks.insert(truck);
    }

    /// The soul left with a closure whose settlement is not finished.
    pub fn is_departed(&self, soul: SoulID) -> bool {
        self.next.departed.contains(&soul)
            || self
                .pass
                .as_ref()
                .is_some_and(|pass| pass.batch.departed.contains(&soul))
    }

    #[cfg(test)]
    pub(crate) fn fresh_len(&self) -> usize {
        self.fresh.len()
    }

    /// Bytes this resource adds to a snapshot.
    pub fn encoded_len(&self) -> usize {
        use common::saveload::Encoder;
        common::saveload::Bincode::encode(self).map_or(0, |bytes| bytes.len())
    }

    /// Decodes the resource from exactly its own bytes. Every declared count is checked against
    /// the bytes that exist before anything is reserved for it, and all counts together against
    /// the whole, so a hostile save cannot make the decoder allocate or loop beyond its input.
    pub(crate) fn decode(bytes: &[u8]) -> std::io::Result<Self> {
        use common::saveload::{Bincode, Encoder};
        let _bound = bounded::Bound::install(bytes.len());
        Bincode::decode(bytes)
    }

    /// Souls whose cached trades the market must still drop. A loaded sweep did not purge them
    /// yet, or did and repeats it: the purge is idempotent.
    pub(crate) fn restore_fresh(&mut self) {
        let departed = self
            .pass
            .iter()
            .map(|pass| &pass.batch)
            .chain([&self.next])
            .flat_map(|batch| batch.departed.iter().copied());
        self.fresh = departed.collect();
    }

    /// Restore check: the persisted state must be one the runtime can produce.
    pub(crate) fn validate(&self, sim: &Simulation) -> Result<(), String> {
        let map = sim.map();
        let batches = self.pass.iter().map(|pass| &pass.batch).chain([&self.next]);
        for batch in batches {
            for (&site, &station) in &batch.terminals {
                if !batch.sites.contains_key(&site)
                    || !batch.departed.contains(&SoulID::FreightStation(station))
                {
                    return Err("terminal settlement has no departed station or closed site".into());
                }
            }
            if batch
                .driver_recalls
                .keys()
                .any(|&driver| !batch.departed.contains(&SoulID::Human(driver)))
            {
                return Err("driver recall has no departed driver".into());
            }
            if !batch.terminal_trains.is_empty()
                && (batch.terminals.is_empty()
                    || sim.world.freight_stations.values().any(|station| {
                        station
                            .f
                            .trains
                            .iter()
                            .any(|(train, _)| batch.terminal_trains.contains(train))
                    }))
            {
                return Err(
                    "train settlement has no closed terminal or still has a live assignment".into(),
                );
            }
            for (&site, &door) in &batch.sites {
                if !door.is_finite()
                    || sim.world.company_departures.removed_sites.get(&site) != Some(&door)
                {
                    return Err(format!(
                        "pending site {site:?} has no matching company settlement"
                    ));
                }
                // A site demolished mid-sweep is legitimately absent.
                if map
                    .get(site)
                    .is_some_and(|b| b.kind != BuildingKind::SiteRemnant)
                {
                    return Err(format!("pending site {site:?} is not closed"));
                }
            }
            for &soul in &batch.departed {
                let alive = match soul {
                    SoulID::Human(id) => sim.world.humans.contains_key(id),
                    SoulID::GoodsCompany(id) => sim.world.companies.contains_key(id),
                    SoulID::FreightStation(id) => sim.world.freight_stations.contains_key(id),
                };
                if alive {
                    return Err(format!("departed soul {soul:?} is alive"));
                }
            }
            // A live vehicle in the set would make its drop skip the scan that finds its users.
            for &car in &batch.cars {
                if sim.world.vehicles.contains_key(car) {
                    return Err(format!("departed vehicle {car:?} is alive"));
                }
            }
        }
        // Pass ids count up one by one: the next id must exist and the running pass precede it.
        if self.next_pass_id > LAST_PASS_ID {
            return Err("pass sequence is exhausted".into());
        }
        if let Some(pass) = &self.pass {
            if self
                .next
                .sites
                .keys()
                .any(|site| pass.batch.sites.contains_key(site))
                || !self.next.departed.is_disjoint(&pass.batch.departed)
                || !self.next.cars.is_disjoint(&pass.batch.cars)
                || !self
                    .next
                    .terminal_trains
                    .is_disjoint(&pass.batch.terminal_trains)
            {
                return Err("closure batches name the same pending site or departure".into());
            }
            if pass.id > LAST_PASS_ID
                || next_pass_id(pass.id) != self.next_pass_id
                || pass.batch.is_empty()
                || pass.human_cursor as usize > pass.humans.len()
                || pass.company_cursor as usize > pass.companies.len()
            {
                return Err("pass cursor out of range".into());
            }
            if pass.started.0 > super::events::elapsed_tick(sim).0 {
                return Err("pass starts in the future".into());
            }
            if (pass.human_partial && pass.human_cursor as usize >= pass.humans.len())
                || (pass.company_partial && pass.company_cursor as usize >= pass.companies.len())
            {
                return Err("partial entity past the end of its class".into());
            }
            if pass.human_partial != matches!(pass.human_record, LedgerCursor::Bought(_, 1..))
                || pass.company_partial
                    != matches!(
                        pass.company_record,
                        LedgerCursor::Sold(1..)
                            | LedgerCursor::Bought(_, 1..)
                            | LedgerCursor::Workers(1..)
                            | LedgerCursor::Driver
                    )
                || (!pass.human_partial && pass.human_record != LedgerCursor::Start)
                || (!pass.company_partial && pass.company_record != LedgerCursor::Start)
                || pass.record_work.iter().any(|&count| {
                    count
                        > super::events::elapsed_tick(sim)
                            .0
                            .saturating_sub(pass.started.0)
                            .saturating_add(1)
                            .saturating_mul(u64::from(u32::MAX))
                            .min(u64::MAX / 2)
                })
            {
                return Err("invalid ledger cursor or work count".into());
            }
            let ascending = |slots: &mut dyn Iterator<Item = u32>, end: u32| {
                let mut last = 0u32;
                for slot in slots {
                    if slot <= last {
                        return false;
                    }
                    last = slot;
                }
                if last == 0 {
                    end == 0
                } else {
                    last.checked_add(1) == Some(end)
                }
            };
            if !ascending(
                &mut pass.humans.iter().map(|&id| slot_of(id)),
                pass.human_end,
            ) || !ascending(
                &mut pass.companies.iter().map(|&id| slot_of(id)),
                pass.company_end,
            ) {
                return Err("pass slots are not ascending up to their end".into());
            }
        }
        Ok(())
    }
}

/// Collection decoders that refuse a declared count the input cannot hold.
mod bounded {
    use serde::de::{Deserialize, Deserializer, Error, MapAccess, SeqAccess, Visitor};
    use std::cell::Cell;
    use std::collections::{BTreeMap, BTreeSet};
    use std::fmt;
    use std::marker::PhantomData;

    thread_local! {
        /// Bytes of the resource being decoded not yet claimed by a declared count.
        static UNCLAIMED: Cell<Option<usize>> = const { Cell::new(None) };
    }

    /// Smallest encoding of one element, in bytes, per collection kind.
    const MIN_ID: usize = 1;
    const MIN_SITE: usize = 1 + 3 * 4;

    /// The resource's own length, installed for the duration of one decode.
    pub struct Bound(Option<usize>);

    impl Bound {
        pub fn install(len: usize) -> Self {
            Self(UNCLAIMED.replace(Some(len)))
        }
    }

    impl Drop for Bound {
        fn drop(&mut self) {
            UNCLAIMED.set(self.0);
        }
    }

    /// Claims `count` elements of at least `min` bytes each. Fails closed without a bound.
    fn claim<E: Error>(count: usize, min: usize) -> Result<(), E> {
        let unclaimed = UNCLAIMED
            .get()
            .ok_or_else(|| E::custom("collection decoded outside a bound"))?;
        let bytes = count
            .checked_mul(min)
            .filter(|&bytes| bytes <= unclaimed)
            .ok_or_else(|| E::custom("declared count exceeds the bytes present"))?;
        UNCLAIMED.set(Some(unclaimed - bytes));
        Ok(())
    }

    struct List<T>(PhantomData<T>, usize);

    impl<'de, T: Deserialize<'de>> Visitor<'de> for List<T> {
        type Value = Vec<T>;

        fn expecting(&self, f: &mut fmt::Formatter) -> fmt::Result {
            f.write_str("a bounded sequence")
        }

        fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<Vec<T>, A::Error> {
            let declared = seq.size_hint().unwrap_or(0);
            claim(declared, self.1)?;
            let mut items = Vec::with_capacity(declared.min(4096));
            while let Some(item) = seq.next_element()? {
                items.push(item);
            }
            Ok(items)
        }
    }

    pub fn list<'de, D: Deserializer<'de>, T: Deserialize<'de>>(d: D) -> Result<Vec<T>, D::Error> {
        d.deserialize_seq(List(PhantomData, MIN_ID))
    }

    pub fn set<'de, D: Deserializer<'de>, T: Deserialize<'de> + Ord>(
        d: D,
    ) -> Result<BTreeSet<T>, D::Error> {
        struct Set<T>(PhantomData<T>);

        impl<'de, T: Deserialize<'de> + Ord> Visitor<'de> for Set<T> {
            type Value = BTreeSet<T>;

            fn expecting(&self, f: &mut fmt::Formatter) -> fmt::Result {
                f.write_str("a bounded set without duplicate entries")
            }

            fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<Self::Value, A::Error> {
                claim(seq.size_hint().unwrap_or(0), MIN_ID)?;
                let mut items = BTreeSet::new();
                while let Some(item) = seq.next_element()? {
                    if !items.insert(item) {
                        return Err(A::Error::custom("duplicate set entry"));
                    }
                }
                Ok(items)
            }
        }

        d.deserialize_seq(Set(PhantomData))
    }

    struct Map<K, V>(PhantomData<(K, V)>, usize);

    impl<'de, K: Deserialize<'de> + Ord, V: Deserialize<'de>> Visitor<'de> for Map<K, V> {
        type Value = BTreeMap<K, V>;

        fn expecting(&self, f: &mut fmt::Formatter) -> fmt::Result {
            f.write_str("a bounded map")
        }

        fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Self::Value, A::Error> {
            claim(map.size_hint().unwrap_or(0), self.1)?;
            let mut entries = BTreeMap::new();
            while let Some(key) = map.next_key()? {
                match entries.entry(key) {
                    std::collections::btree_map::Entry::Vacant(entry) => {
                        entry.insert(map.next_value()?);
                    }
                    std::collections::btree_map::Entry::Occupied(_) => {
                        return Err(A::Error::custom("duplicate map key"));
                    }
                }
            }
            Ok(entries)
        }
    }

    pub fn sites<'de, D: Deserializer<'de>, K: Deserialize<'de> + Ord, V: Deserialize<'de>>(
        d: D,
    ) -> Result<BTreeMap<K, V>, D::Error> {
        d.deserialize_map(Map(PhantomData, MIN_SITE))
    }
    pub fn map<'de, D: Deserializer<'de>, K: Deserialize<'de> + Ord, V: Deserialize<'de>>(
        d: D,
    ) -> Result<BTreeMap<K, V>, D::Error> {
        d.deserialize_map(Map(PhantomData, 2 * MIN_ID))
    }
}

fn slot_of<K: slotmapd::Key>(id: K) -> u32 {
    // HopSlotMap iteration visits increasing slot indices, held in the low 32 bits.
    id.data().as_ffi() as u32
}

/// One tick of staged closure settlement.
///
/// Every class spends from one budget of `units`, so the total never exceeds it: a class is
/// guaranteed its floor while it has work, and an entity whose records do not fit in what is
/// left of its slice stays at the cursor and continues on the next tick.
pub fn closure_update(sim: &mut Simulation) {
    purge_departed(sim);
    let tick = super::events::elapsed_tick(sim).0;
    let Some(mut pass) = take_pass(sim, tick) else {
        return;
    };
    profiling::scope!("souls::closure_update");
    let budget = sim.read::<ClosureSweeps>().budget;
    let mut meter = SettleMeter {
        tick,
        pass: pass.id,
        ..SettleMeter::default()
    };
    let mut cargo_left = crate::economy::cargo::has_located_cargo(sim, &pass.batch);
    let has_work = |pass: &Pass, cargo_left: bool, class: usize| match class {
        HUMANS => (pass.human_cursor as usize) < pass.humans.len(),
        COMPANIES => (pass.company_cursor as usize) < pass.companies.len(),
        _ => cargo_left,
    };
    for class in [HUMANS, COMPANIES, CARGO] {
        meter.class_had_work[class] = has_work(&pass, cargo_left, class);
    }
    let mut used = [0u32; 3];
    let mut left = budget.units;
    for class in [HUMANS, COMPANIES, CARGO] {
        if meter.class_had_work[class] {
            let slice = budget.floor.min(left);
            let spent = settle_class(sim, &mut pass, class, slice, &mut meter, &mut cargo_left);
            used[class] += spent;
            left -= spent;
        }
    }
    for class in [CARGO, COMPANIES, HUMANS] {
        if left == 0 {
            break;
        }
        if has_work(&pass, cargo_left, class) {
            let spent = settle_class(sim, &mut pass, class, left, &mut meter, &mut cargo_left);
            used[class] += spent;
            left -= spent;
        }
    }
    meter.class_units = used;
    meter.settle_units = used.iter().sum();
    debug_assert!(meter.settle_units <= budget.units);
    let done = ![HUMANS, COMPANIES, CARGO]
        .into_iter()
        .any(|class| has_work(&pass, cargo_left, class));
    if done {
        for &site in pass.batch.sites.keys() {
            sim.world.company_departures.removed_sites.remove(&site);
            if sim.map().get(site).is_none() {
                sim.read::<crate::service_demand::ServiceDemand>().site_settled(site);
            }
        }
    }
    let mut sweeps = sim.write::<ClosureSweeps>();
    let meters = &mut sweeps.meters;
    meters.peak_settle_units = meters.peak_settle_units.max(meter.settle_units);
    meters.peak_max_entity_records = meters.peak_max_entity_records.max(meter.max_entity_records);
    meters.pass_trades += u64::from(meter.trade_records_removed);
    meters.pass_cargo += u64::from(meter.cargo_records_released);
    meters.last = meter;
    for class in [HUMANS, COMPANIES] {
        pass.record_work[class] += u64::from(meter.entity_records_examined[class]);
    }
    if done {
        let f = u64::from(budget.floor.max(1));
        let t_pass = [
            u64::from(pass.human_end) + pass.record_work[HUMANS],
            u64::from(pass.company_end) + pass.record_work[COMPANIES],
            u64::from(pass.cargo_at_start),
        ]
        .into_iter()
        .map(|count| count.div_ceil(f))
        .max()
        .unwrap_or(0);
        let record = PassRecord {
            id: pass.id,
            started: pass.started.0,
            finished: tick,
            sites: pass.batch.sites.len() as u32,
            departed: pass.batch.departed.len() as u32,
            human_end: pass.human_end,
            company_end: pass.company_end,
            cargo_at_start: pass.cargo_at_start,
            floor: budget.floor,
            entity_records_examined: pass.record_work,
            t_pass,
            trade_records_removed: sweeps.meters.pass_trades,
            cargo_records_released: sweeps.meters.pass_cargo,
        };
        sweeps.meters.pass_trades = 0;
        sweeps.meters.pass_cargo = 0;
        sweeps.meters.passes.push(record);
        let excess = sweeps.meters.passes.len().saturating_sub(PASS_HISTORY);
        sweeps.meters.passes.drain(..excess);
    } else {
        sweeps.pass = Some(pass);
    }
}

fn take_pass(sim: &mut Simulation, tick: u64) -> Option<Pass> {
    {
        let mut sweeps = sim.write::<ClosureSweeps>();
        if let Some(pass) = sweeps.pass.take() {
            return Some(pass);
        }
        if sweeps.next.is_empty() {
            return None;
        }
    }
    Some(start_pass(sim, tick))
}

fn start_pass(sim: &mut Simulation, tick: u64) -> Pass {
    let batch = std::mem::take(&mut sim.write::<ClosureSweeps>().next);
    let humans: Vec<HumanID> = sim.world.humans.keys().collect();
    let companies: Vec<CompanyID> = sim.world.companies.keys().collect();
    let end = |last: Option<u32>| last.map_or(0, |slot| slot + 1);
    let sites: Vec<BuildingID> = batch.sites.keys().copied().collect();
    let cargo_at_start = crate::economy::cargo::located_cargo_bound(sim, &batch);
    let mut sweeps = sim.write::<ClosureSweeps>();
    let id = sweeps.next_pass_id;
    // Only one pass is active. Reuse an ID after the full sequence has rolled over.
    sweeps.next_pass_id = next_pass_id(id);
    sweeps.meters.closure_index_units += sites.len() as u64;
    Pass {
        id,
        batch,
        started: Tick(tick),
        human_end: end(humans.last().map(|&id| slot_of(id))),
        human_cursor: 0,
        company_end: end(companies.last().map(|&id| slot_of(id))),
        company_cursor: 0,
        cargo_at_start: cargo_at_start as u32,
        human_partial: false,
        company_partial: false,
        human_record: LedgerCursor::Start,
        company_record: LedgerCursor::Start,
        record_work: [0; 2],
        humans,
        companies,
    }
}

/// Departed souls have no account; drop the trades the market cached for them, once per batch of
/// departures. Their building occupancy is removed where they stood, when each is dropped.
fn purge_departed(sim: &mut Simulation) {
    let fresh = std::mem::take(&mut sim.write::<ClosureSweeps>().fresh);
    if !fresh.is_empty() {
        sim.write::<Market>().remove_cached_trades(&fresh);
    }
}

/// Spends at most `budget` units on one class and returns what it spent.
fn settle_class(
    sim: &mut Simulation,
    pass: &mut Pass,
    class: usize,
    budget: u32,
    meter: &mut SettleMeter,
    cargo_left: &mut bool,
) -> u32 {
    match class {
        HUMANS => settle_humans(sim, pass, budget, meter),
        COMPANIES => settle_companies(sim, pass, budget, meter),
        _ => {
            let released =
                crate::economy::cargo::release_located(sim, &mut pass.batch, budget as usize)
                    as u32;
            meter.cargo_records_released += released;
            // A short release means the sites ran dry; only a full one needs another look.
            if released >= budget {
                *cargo_left = crate::economy::cargo::has_located_cargo(sim, &pass.batch);
            } else {
                *cargo_left = false;
            }
            released
        }
    }
}

/// Scrubs each visited human of the pass's sites and of trades with departed souls. Visiting a
/// human costs one unit and every inspected trade costs one more. A human with more records
/// than the budget has left stays at the cursor, so the budget is never exceeded.
fn settle_humans(
    sim: &mut Simulation,
    pass: &mut Pass,
    budget: u32,
    meter: &mut SettleMeter,
) -> u32 {
    let doors: BTreeMap<BuildingID, Option<Vec3>> = pass
        .batch
        .sites
        .iter()
        .map(|(&id, &door)| (id, Some(door)))
        .collect();
    let mut used = 0;
    while used < budget && (pass.human_cursor as usize) < pass.humans.len() {
        let id = pass.humans[pass.human_cursor as usize];
        if !std::mem::take(&mut pass.human_partial) {
            used += 1;
            meter.human_slots_visited += 1;
            let slot = slot_of(id);
            meter.max_human_slot = meter.max_human_slot.max(Some(slot));
            if sim.world.humans.contains_key(id) {
                if !doors.is_empty() {
                    if crate::health::settle_closed_clinic_patient(sim, id, &pass.batch.sites) {
                        meter.health_beds_released += 1;
                    }
                    clear_references(sim, &doors, Some(vec![id]), true);
                }
                scrub_departed_cars(sim, id, &pass.batch.cars);
            }
        }
        if !pass.batch.departed.is_empty() && sim.world.humans.contains_key(id) {
            let removed = settle_human_trades(
                sim,
                id,
                &pass.batch.departed,
                &mut pass.human_record,
                budget - used,
            );
            used += removed.examined;
            meter.entity_records_examined[HUMANS] += removed.examined;
            meter.trade_records_removed += removed.removed;
            meter.max_entity_records = meter.max_entity_records.max(removed.examined);
            if pass.human_record != LedgerCursor::Done {
                pass.human_partial = true;
                break;
            }
        }
        pass.human_record = LedgerCursor::Start;
        pass.human_cursor += 1;
    }
    used
}

fn references_any_vehicle(human: &HumanEnt, cars: &BTreeSet<VehicleID>) -> bool {
    let router = &human.router;
    let mut hit = router.personal_car.is_some_and(|car| cars.contains(&car))
        || router
            .selected_vehicle()
            .is_some_and(|car| cars.contains(&car))
        || router.step_vehicles().any(|car| cars.contains(&car))
        || matches!(human.location, Location::Vehicle(car) if cars.contains(&car));
    decision_vehicles(&human.decision.kind, &mut |car| hit |= cars.contains(&car));
    hit
}

/// A human that still rides in, plans with or decides on a departed car is put outside and its
/// trip is cancelled, as `vehicle_dropped` does for any other vehicle.
fn scrub_departed_cars(sim: &mut Simulation, id: HumanID, cars: &BTreeSet<VehicleID>) {
    if cars.is_empty()
        || !sim
            .world
            .humans
            .get(id)
            .is_some_and(|human| references_any_vehicle(human, cars))
    {
        return;
    }
    let (world, resources) = sim.world_res();
    let mut parking = resources.write::<ParkingManagement>();
    world.humans.edit(id, |human| {
        let riding = matches!(human.location, Location::Vehicle(car) if cars.contains(&car));
        if riding {
            let pos = human.trans.pos;
            move_outside(human, pos, resources);
        }
        let mut cancel = riding;
        for &car in cars {
            cancel |=
                human.router.forget_vehicle(car) || human.decision.kind.references_vehicle(car);
        }
        if cancel {
            cancel_trip(id, human, resources, &mut parking);
        }
    });
}

#[derive(Default)]
struct LedgerWork {
    examined: u32,
    removed: u32,
}

fn involves_departed(trade: &Trade, departed: &BTreeSet<SoulID>) -> bool {
    departed.contains(&trade.buyer.0) || departed.contains(&trade.seller.0)
}

/// Tests the unexamined prefix from the back. A removal takes constant time, and
/// a record already tested stays outside the prefix even when swapped into it.
fn scrub_records<T>(
    records: &mut Vec<T>,
    remaining: &mut usize,
    limit: u32,
    work: &mut LedgerWork,
    mut remove: impl FnMut(&T) -> bool,
) {
    *remaining = (*remaining).min(records.len());
    while *remaining != 0 && work.examined < limit {
        *remaining -= 1;
        work.examined += 1;
        if remove(&records[*remaining]) {
            records.swap_remove(*remaining);
            work.removed += 1;
        }
    }
}

fn first_purchase(ledger: &BTreeMap<ItemID, Vec<Trade>>) -> LedgerCursor {
    ledger
        .first_key_value()
        .map_or(LedgerCursor::Done, |(&item, trades)| {
            LedgerCursor::Bought(item, trades.len())
        })
}

fn scrub_purchases(
    ledger: &mut BTreeMap<ItemID, Vec<Trade>>,
    cursor: &mut LedgerCursor,
    limit: u32,
    work: &mut LedgerWork,
    mut remove: impl FnMut(ItemID, &Trade) -> bool,
    mut emptied: impl FnMut(ItemID),
) {
    use std::ops::Bound::{Excluded, Unbounded};
    while let LedgerCursor::Bought(item, mut remaining) = *cursor {
        if let Some(trades) = ledger.get_mut(&item) {
            let count = trades.len();
            scrub_records(trades, &mut remaining, limit, work, |trade| {
                remove(item, trade)
            });
            if remaining != 0 {
                *cursor = LedgerCursor::Bought(item, remaining);
                return;
            }
            if count > 0 && trades.is_empty() {
                ledger.remove(&item);
                emptied(item);
            }
        }
        *cursor = ledger
            .range((Excluded(item), Unbounded))
            .next()
            .map_or(LedgerCursor::Done, |(&next, trades)| {
                LedgerCursor::Bought(next, trades.len())
            });
    }
}

fn settle_human_trades(
    sim: &mut Simulation,
    id: HumanID,
    departed: &BTreeSet<SoulID>,
    cursor: &mut LedgerCursor,
    limit: u32,
) -> LedgerWork {
    let (world, resources) = sim.world_res();
    let mut market = resources.write::<Market>();
    let bread = ItemID::new("bread");
    let retail = ItemID::new("retail-goods");
    let job = ItemID::new("job-opening");
    let mut work = LedgerWork::default();
    world.humans.edit(id, |human| {
        if *cursor == LedgerCursor::Start {
            *cursor = first_purchase(&human.bought.0);
        }
        let mut job_removed = false;
        scrub_purchases(
            &mut human.bought.0,
            cursor,
            limit,
            &mut work,
            |item, trade| {
                if !involves_departed(trade, departed) {
                    return false;
                }
                if item == retail {
                    market.cancel_retail_purchase(*trade, None);
                }
                true
            },
            |item| {
                if item == bread {
                    human.food.cancel_purchase();
                } else if item == job {
                    job_removed = true;
                }
            },
        );
        if job_removed && human.work.is_none() {
            market.buy(SoulID::Human(id), human.trans.pos.xy(), job, 1);
        }
    });
    work
}

/// Settles each visited company's ledgers and roster using the same shared budget as humans.
fn settle_companies(
    sim: &mut Simulation,
    pass: &mut Pass,
    budget: u32,
    meter: &mut SettleMeter,
) -> u32 {
    let job = ItemID::new("job-opening");
    let mut used = 0;
    while used < budget && (pass.company_cursor as usize) < pass.companies.len() {
        let id = pass.companies[pass.company_cursor as usize];
        let first_visit = !std::mem::take(&mut pass.company_partial);
        if first_visit {
            used += 1;
            meter.company_slots_visited += 1;
            meter.max_company_slot = meter.max_company_slot.max(Some(slot_of(id)));
        }
        let mut work = LedgerWork::default();
        let departed = &pass.batch.departed;
        let mut attached = false;
        let cursor = &mut pass.company_record;
        {
            let (world, resources) = sim.world_res();
            if let Some(entity) = world.companies.get_mut(id) {
                attached = first_visit && pass.batch.sites.contains_key(&entity.comp.building);
                if !departed.is_empty() && !attached {
                    let limit = budget - used;
                    if *cursor == LedgerCursor::Start {
                        *cursor = LedgerCursor::Sold(entity.sold.0.len());
                    }
                    if let LedgerCursor::Sold(mut remaining) = *cursor {
                        scrub_records(
                            &mut entity.sold.0,
                            &mut remaining,
                            limit,
                            &mut work,
                            |trade| involves_departed(trade, departed),
                        );
                        *cursor = if remaining == 0 {
                            first_purchase(&entity.bought.0)
                        } else {
                            LedgerCursor::Sold(remaining)
                        };
                        if *cursor == LedgerCursor::Done {
                            *cursor = LedgerCursor::Workers(entity.workers.0.len());
                        }
                    }
                    if matches!(cursor, LedgerCursor::Bought(..)) {
                        scrub_purchases(
                            &mut entity.bought.0,
                            cursor,
                            limit,
                            &mut work,
                            |_, trade| involves_departed(trade, departed),
                            |_| (),
                        );
                        if *cursor == LedgerCursor::Done {
                            *cursor = LedgerCursor::Workers(entity.workers.0.len());
                        }
                    }
                    if let LedgerCursor::Workers(mut remaining) = *cursor {
                        let before = work.removed;
                        scrub_records(
                            &mut entity.workers.0,
                            &mut remaining,
                            limit,
                            &mut work,
                            |&worker| departed.contains(&SoulID::Human(worker)),
                        );
                        let workers = work.removed - before;
                        if workers > 0 {
                            let map = resources.read::<Map>();
                            if let Some(building) = map.get(entity.comp.building) {
                                let mut market = resources.write::<Market>();
                                let soul = SoulID::GoodsCompany(id);
                                market.produce(soul, job, workers as i32);
                                market.sell_all(soul, building.door_pos.xy(), job, 0);
                            }
                        }
                        *cursor = if remaining == 0 {
                            LedgerCursor::Driver
                        } else {
                            LedgerCursor::Workers(remaining)
                        };
                    }
                    if *cursor == LedgerCursor::Driver {
                        if let Some(driver) = entity.comp.driver {
                            if work.examined < limit {
                                work.examined += 1;
                                if departed.contains(&SoulID::Human(driver)) {
                                    entity.comp.driver = None;
                                    work.removed += 1;
                                }
                                *cursor = LedgerCursor::Done;
                            }
                        } else {
                            *cursor = LedgerCursor::Done;
                        }
                    }
                } else {
                    *cursor = LedgerCursor::Done;
                }
            } else {
                *cursor = LedgerCursor::Done;
            }
        }
        if attached {
            despawn_company(sim, id);
        }
        used += work.examined;
        meter.entity_records_examined[COMPANIES] += work.examined;
        meter.trade_records_removed += work.removed;
        meter.max_entity_records = meter.max_entity_records.max(work.examined);
        if *cursor != LedgerCursor::Done {
            pass.company_partial = true;
            break;
        }
        *cursor = LedgerCursor::Start;
        pass.company_cursor += 1;
    }
    used
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::service_demand::ServiceDemand;
    use crate::souls::human::spawn_human;
    use crate::tests::TestCtx;
    use crate::SnapshotRevision;
    use geom::{vec2, vec3};

    #[test]
    fn p9b_1a_lifecycle_retires_queued_injury_before_reopen() {
        let mut city = TestCtx::new_fast();
        city.build_roads(&[vec3(65., 115., 0.), vec3(325., 115., 0.)]);
        let home = city.build_house_near(vec2(120., 90.));
        let collapse = city.build_house_near(vec2(245., 90.));
        let resident = spawn_human(&mut city.g, home).unwrap();
        ServiceDemand::enable(&city.g);
        city.g
            .read::<ServiceDemand>()
            .queue_injuries(&city.g, collapse, [resident].into());

        despawn_human(&mut city.g, resident);
        city.tick_fast();
        assert!(!city.g.world.humans.contains_key(resident));

        let snapshot = city.g.encode_slot(SnapshotRevision::new(1)).unwrap();
        let reopened = Simulation::load_compressed_snapshot(
            &snapshot.into_snapshot_bytes(),
            256 * 1024 * 1024,
        )
        .expect("a save made after a resident despawns should reopen");
        let counters = reopened.read::<ServiceDemand>().counters();
        assert_eq!(counters, (0, 1));
        assert_eq!(
            city.g.read::<ServiceDemand>().counters(),
            counters,
            "the lifecycle should retire the injury before saving"
        );
    }
}

#[cfg(test)]
mod p10_retirement_tests {
    use super::*;
    use crate::economy::{jobtiers::JobTiers, labor};
    use crate::map_dynamic::{Destination, LineID, RoutingStep, StopID};
    use crate::souls::demography::{self, Demography, LifeEvent, RETIRED};
    use crate::souls::desire::Work;
    use crate::souls::{goods_company, human::spawn_human};
    use crate::tests::TestCtx;
    use geom::{vec2, vec3, Vec2, OBB};
    use prototypes::BuildingGen;

    fn staffed_city() -> (TestCtx, HumanID, CompanyID, BuildingID) {
        staffed_city_with_company("coal-power-plant")
    }

    fn staffed_city_with_company(name: &str) -> (TestCtx, HumanID, CompanyID, BuildingID) {
        let mut ctx = TestCtx::new_fast();
        ctx.build_roads(&[
            vec3(75., 100., 0.),
            vec3(750., 100., 0.),
            vec3(750., 500., 0.),
            vec3(75., 500., 0.),
            vec3(75., 100., 0.),
        ]);
        let home = ctx.build_house_near(vec2(300.0, 125.0));
        ctx.g.write::<Demography>().start_at(0);
        let human = spawn_human(&mut ctx.g, home).unwrap();
        let proto = GoodsCompanyID::new(name);
        // Keep the workplace on the same sidewalk as both generations of workers.
        let company_site = {
            let mut map = ctx.g.map_mut();
            let crate::map::ProjectKind::Road(road) = map
                .project(
                    vec3(433.0, 100.0, 0.0),
                    2.0,
                    crate::map::ProjectFilter::ROAD,
                )
                .kind
            else {
                panic!("missing workplace frontage");
            };
            map.build_special_building(
                &OBB::new(vec2(433.0, 145.0), Vec2::X, 20.0, 20.0),
                BuildingKind::GoodsCompany(proto),
                BuildingGen::CenteredDoor {
                    vertical_factor: 1.0,
                },
                None,
                Some(road),
            )
            .unwrap()
        };
        let SoulID::GoodsCompany(company) =
            goods_company::company_soul(&mut ctx.g, company_site, proto).unwrap()
        else {
            unreachable!()
        };
        {
            let map = ctx.g.map();
            let origin = map.get(home).unwrap().door_pos;
            let target = map.get(company_site).unwrap();
            let mut walk = ctx.g.write::<crate::economy::WalkingComponents>();
            assert!(crate::map_dynamic::walk_reaches(
                &map, &mut walk, origin, target
            ));
        }
        hire(&mut ctx.g);
        assert_eq!(ctx.g.world.companies[company].workers.0, [human]);
        (ctx, human, company, company_site)
    }

    fn hire(sim: &mut Simulation) {
        let (world, resources) = sim.world_res();
        crate::economy::market_update_tiered(world, resources);
    }

    fn retire_now(sim: &mut Simulation, human: HumanID) {
        {
            let mut demo = sim.write::<Demography>();
            let life = demo.lives.get_mut(&human).unwrap();
            let old = life.retire_event.unwrap();
            let key = (0, old.1);
            life.born_life_day = -65 * i64::from(demography::LIFE_YEAR_DAYS);
            life.retire_event = Some(key);
            demo.due.remove(&old);
            demo.due.insert(key, LifeEvent::Retire(human));
        }
        demography::demography_update(sim);
    }

    fn job_capital(sim: &Simulation, soul: SoulID) -> i32 {
        sim.read::<Market>()
            .capital(soul, ItemID::new("job-opening"))
    }

    #[test]
    fn retirement_before_work_assignment_reopens_exact_opening() {
        let (mut ctx, human, company, _) = staffed_city();
        let company_soul = SoulID::GoodsCompany(company);
        let before = job_capital(&ctx.g, company_soul);
        assert!(ctx.g.get(human).unwrap().work.is_none());
        assert_eq!(labor::workforce_counts(&ctx.g).pending_hires, 1);

        retire_now(&mut ctx.g, human);

        assert!(ctx.g.world.companies[company].workers.0.is_empty());
        assert!(!ctx.g.read::<JobTiers>().assign.contains_key(&human));
        assert_eq!(job_capital(&ctx.g, company_soul), before + 1);
        assert_eq!(job_capital(&ctx.g, SoulID::Human(human)), 0);
        assert!(!ctx
            .g
            .get(human)
            .unwrap()
            .bought
            .0
            .contains_key(&ItemID::new("job-opening")));
        assert_eq!(
            labor::workforce_counts(&ctx.g),
            labor::Workforce {
                retired: 1,
                ..Default::default()
            }
        );
        assert!(!labor::apply_for_job(
            &ctx.g.resources,
            human,
            vec2(150.0, 100.0)
        ));

        let retired_hashes = ctx.g.hashes();
        retire_worker(&mut ctx.g, human);
        assert_eq!(ctx.g.hashes(), retired_hashes);

        let other_home = ctx.build_house_near(vec2(220.0, 130.0));
        let replacement = spawn_human(&mut ctx.g, other_home).unwrap();
        hire(&mut ctx.g);
        assert_eq!(ctx.g.world.companies[company].workers.0, [replacement]);
        assert_eq!(job_capital(&ctx.g, company_soul), before);
    }

    #[test]
    fn p10_fix_retirement_reopens_an_active_civic_worker_slot() {
        let (mut ctx, worker, clinic, site) = staffed_city_with_company("clinic");
        let before = job_capital(&ctx.g, SoulID::GoodsCompany(clinic));
        ctx.g.world.edit_human(worker, |human| {
            let mut work = Work::new(site, WorkKind::Worker, 0.0);
            work.employer = Some(clinic);
            human.work = Some(work);
            human.bought.0.remove(&ItemID::new("job-opening"));
        });
        retire_now(&mut ctx.g, worker);
        assert!(ctx.g.world.companies[clinic].workers.0.is_empty());
        assert_eq!(
            job_capital(&ctx.g, SoulID::GoodsCompany(clinic)),
            before + 1
        );

        let home = ctx.build_house_near(vec2(225.0, 130.0));
        let replacement = spawn_human(&mut ctx.g, home).unwrap();
        hire(&mut ctx.g);
        assert_eq!(ctx.g.world.companies[clinic].workers.0, [replacement]);
        let tiers = ctx.g.read::<JobTiers>();
        assert!(!tiers.assign.contains_key(&worker));
        assert_eq!(tiers.assign[&replacement].company, clinic);
        assert_eq!(job_capital(&ctx.g, SoulID::GoodsCompany(clinic)), before);
    }

    #[test]
    fn retirement_cancels_the_walk_and_preserves_a_nonwork_trip() {
        for commuting in [true, false] {
            let (mut ctx, human, company, worksite) = staffed_city();
            let job = ItemID::new("job-opening");
            ctx.g.world.edit_human(human, |resident| {
                let mut work = Work::new(worksite, WorkKind::Worker, 0.0);
                work.employer = Some(company);
                resident.work = Some(work);
                resident.bought.0.remove(&job);
                let destination = if commuting {
                    worksite
                } else {
                    resident.home.house
                };
                if commuting {
                    resident.router.go_to_work(destination, Some(company));
                    resident.decision.kind = HumanDecisionKind::GoWork {
                        workplace: worksite,
                        employer: Some(company),
                    };
                } else {
                    resident.router.go_home(destination);
                    resident.decision.kind = HumanDecisionKind::GoHome(destination);
                }
                resident.router.set_test_route(
                    Destination::Building(destination),
                    vec![RoutingStep::WalkTo(vec3(200.0, 100.0, 0.0))],
                );
            });

            retire_now(&mut ctx.g, human);

            let resident = ctx.g.get(human).unwrap();
            assert!(resident.work.is_none());
            assert_eq!(ctx.g.read::<Demography>().lives[&human].flags, RETIRED);
            if commuting {
                assert!(resident.router.target_dest.is_none());
                assert!(resident.router.cur_step().is_none());
                assert!(matches!(resident.decision.kind, HumanDecisionKind::Yield));
            } else {
                assert_eq!(
                    resident.router.target_dest,
                    Some(Destination::Building(resident.home.house))
                );
                assert!(matches!(
                    resident.router.cur_step(),
                    Some(RoutingStep::WalkTo(_))
                ));
                assert!(matches!(
                    resident.decision.kind,
                    HumanDecisionKind::GoHome(_)
                ));
            }
        }
    }

    #[test]
    fn p10_fix_departure_checks_only_routes_referencing_each_removed_car() {
        use crate::transportation::{spawn_parked_vehicle, VehicleKind};

        let mut ctx = TestCtx::new_fast();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(450.0, 100.0, 0.0)]);
        let home = ctx.build_house_near(vec2(150.0, 130.0));
        ctx.g
            .write::<crate::souls::residence::Residences>()
            .by_building
            .get_mut(&home)
            .unwrap()
            .capacity = 12;
        ctx.g.write::<Demography>().start_at(0);
        let mut departing = Vec::new();
        let mut removed = Vec::new();
        for offset in [0.0, 40.0, 80.0] {
            let id = spawn_human(&mut ctx.g, home).unwrap();
            let car = ctx
                .g
                .get(id)
                .unwrap()
                .router
                .personal_car
                .or_else(|| {
                    spawn_parked_vehicle(
                        &mut ctx.g,
                        VehicleKind::Car,
                        vec3(150.0 + offset, 100.0, 0.0),
                    )
                })
                .unwrap();
            ctx.g.world.humans[id].router.personal_car = Some(car);
            departing.push(id);
            removed.push(car);
        }
        let mut related = Vec::new();
        let mut unrelated = Vec::new();
        for car in removed
            .iter()
            .copied()
            .chain(std::iter::repeat_n(VehicleID::default(), 6))
        {
            let id = spawn_human(&mut ctx.g, home).unwrap();
            let (step, group) = if car == VehicleID::default() {
                (RoutingStep::WalkTo(vec3(205.0, 100.0, 0.0)), &mut unrelated)
            } else {
                (RoutingStep::GetInVehicle(car), &mut related)
            };
            ctx.g.world.edit_human(id, |resident| {
                resident.router.set_test_route(
                    Destination::Building(home),
                    vec![RoutingStep::GetOutBuilding(home), step],
                );
            });
            group.push(id);
        }

        DEPARTURE_ROUTE_CHECKS.set(0);
        ctx.g.write::<Demography>().departures.extend(departing);
        demography::demography_update(&mut ctx.g);

        assert!(removed.iter().all(|&car| ctx.g.get(car).is_none()));
        assert!(related
            .iter()
            .all(|&id| ctx.g.get(id).unwrap().router.cur_step().is_none()));
        assert!(unrelated
            .iter()
            .all(|&id| ctx.g.get(id).unwrap().router.cur_step().is_some()));
        assert_eq!(DEPARTURE_ROUTE_CHECKS.get(), related.len());
    }

    #[test]
    fn p10_fix_retirement_after_shared_address_closure_clears_the_onward_route() {
        let (mut ctx, worksite, company) = crate::map_dynamic::accounting_site(true);
        let home = ctx.build_house_near(vec2(300.0, 130.0));
        ctx.g.write::<Demography>().start_at(0);
        let human = spawn_human(&mut ctx.g, home).unwrap();
        hire(&mut ctx.g);
        assert!(ctx.g.world.companies[company].workers.0.contains(&human));
        let bus = VehicleID::default();
        ctx.g.world.edit_human(human, |resident| {
            let mut work = Work::new(worksite, WorkKind::Worker, 0.0);
            work.employer = Some(company);
            resident.work = Some(work);
            resident.location = Location::Transit(bus);
            resident.router.go_to_work(worksite, Some(company));
            resident.router.set_test_route(
                Destination::Building(worksite),
                vec![
                    RoutingStep::RideTransit {
                        line: LineID::default(),
                        alight: StopID::default(),
                    },
                    RoutingStep::WalkTo(vec3(220.0, 100.0, 0.0)),
                ],
            );
        });
        assert!(close_business(&mut ctx.g, company));
        ctx.g.apply_commands([]);
        assert!(ctx.g.map().get(worksite).is_some());
        assert!(ctx.g.get(company).is_none());
        assert!(ctx.g.get(human).unwrap().work.is_none());

        retire_now(&mut ctx.g, human);

        let resident = ctx.g.get(human).unwrap();
        assert_eq!(resident.location, Location::Transit(bus));
        assert!(matches!(
            resident.router.cur_step(),
            Some(RoutingStep::RideTransit { .. })
        ));
        let (world, resources) = ctx.g.world_res();
        world.edit_human(human, |resident| {
            crate::map_dynamic::Router::alight(resident, vec3(215.0, 100.0, 0.0), resources);
        });
        crate::map_dynamic::routing_changed_system(world, resources);
        crate::map_dynamic::routing_update_system(world, resources);
        let router = &ctx.g.get(human).unwrap().router;
        assert!(router.target_dest.is_none());
        assert!(router.cur_step().is_none());
        assert!(!router.references_building(worksite));
    }

    #[test]
    fn retirement_keeps_an_onboard_commuter_on_the_ride_until_alighting() {
        let (mut ctx, human, company, worksite) = staffed_city();
        let bus = VehicleID::default();
        ctx.g.world.edit_human(human, |resident| {
            let mut work = Work::new(worksite, WorkKind::Worker, 0.0);
            work.employer = Some(company);
            resident.work = Some(work);
            resident.bought.0.remove(&ItemID::new("job-opening"));
            resident.location = Location::Transit(bus);
            resident.router.go_to_work(worksite, Some(company));
            resident.router.set_test_route(
                Destination::Building(worksite),
                vec![
                    RoutingStep::RideTransit {
                        line: LineID::default(),
                        alight: StopID::default(),
                    },
                    RoutingStep::WalkTo(vec3(220.0, 100.0, 0.0)),
                ],
            );
            resident.decision.kind = HumanDecisionKind::MultiStack(vec![
                HumanDecisionKind::SetVehicle(None),
                HumanDecisionKind::GoWork {
                    workplace: worksite,
                    employer: Some(company),
                },
            ]);
        });

        retire_now(&mut ctx.g, human);

        let resident = ctx.g.get(human).unwrap();
        assert_eq!(resident.location, Location::Transit(bus));
        assert!(matches!(
            resident.router.cur_step(),
            Some(RoutingStep::RideTransit { .. })
        ));
        assert!(resident.work.is_none());
        assert!(resident.router.target_dest.is_none());
        assert!(matches!(&resident.decision.kind,
            HumanDecisionKind::MultiStack(steps)
                if matches!(steps.as_slice(), [HumanDecisionKind::SetVehicle(None)])));
        let (world, resources) = ctx.g.world_res();
        world.edit_human(human, |resident| {
            crate::map_dynamic::Router::alight(resident, vec3(220.0, 100.0, 0.0), resources);
        });
        let resident = ctx.g.get(human).unwrap();
        assert_eq!(resident.location, Location::Outside);
        assert!(resident.router.cur_step().is_none());
    }
}
