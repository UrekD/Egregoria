use super::*;
use slotmapd::KeyData;

#[test]
fn p9b_1c_ledger_conserves_saturated_accrual() {
    let site = BuildingID::from(KeyData::from_ffi(1));
    let mut waste = WasteBook::default();
    waste.credit(site, u64::from(u32::MAX) - Q8);
    waste.credit(site, 2 * Q8);
    assert_eq!(waste.units(site), u32::MAX);
    assert_eq!(waste.lost, u128::from(Q8));
    assert_eq!(waste.produced, u128::from(waste.units(site)) + waste.lost);
}

#[test]
fn p9b_1c_partial_unload_preserves_cargo_until_the_deadline() {
    let mut storage = Storage {
        stored: 190 * Q8,
        ..Storage::default()
    };
    let mut cargo = 50 * Q8;
    let capacity = 200 * Q8;
    storage.unload(&mut cargo, capacity, 0, UNLOAD_TIMEOUT);
    assert_eq!((storage.stored, cargo), (capacity, 40 * Q8));
    storage.unload(&mut cargo, capacity, UNLOAD_TIMEOUT - 1, UNLOAD_TIMEOUT);
    assert_eq!(cargo, 40 * Q8);
    storage.unload(&mut cargo, capacity, UNLOAD_TIMEOUT, UNLOAD_TIMEOUT);
    assert_eq!((cargo, storage.overflow_lost), (0, u128::from(40 * Q8)));
}

#[test]
fn p9b_1c_paused_processing_preserves_storage_and_work_remainder() {
    let mut storage = Storage {
        stored: 200 * Q8,
        ..Storage::default()
    };
    let step = UNLOAD_TIMEOUT / 2;
    assert_eq!(storage.process(0, UNLOAD_TIMEOUT), 0);
    assert_eq!(storage.stored, 200 * Q8);
    assert_eq!(storage.process(50 * Q8 + 1, step), 25 * Q8);
    assert_eq!(storage.process(0, UNLOAD_TIMEOUT), 0);
    assert_eq!(storage.process(50 * Q8 + 1, step), 25 * Q8 + 1);
    assert_eq!(storage.stored, 150 * Q8 - 1);
}

use crate::map::{BuildingKind, RoadID};
use crate::souls::desire::{Work, WorkKind};
use crate::souls::goods_company::company_soul;
use crate::souls::human::spawn_human;
use crate::tests::TestCtx;
use crate::{SnapshotRevision, SoulID, WorldCommand, MAX_SNAPSHOT_BYTES};
use geom::{vec2, vec3, OBB};
use prototypes::{BuildingGen, GoodsCompanyID, Tick};

struct Town {
    city: TestCtx,
    depots: Vec<BuildingID>,
    pickup: BuildingID,
    generator: BuildingID,
}

fn loop_road(sim: &Simulation, y: f32) -> RoadID {
    sim.map()
        .roads()
        .values()
        .find(|road| road.points().first().y == y && road.points().last().y == y)
        .unwrap()
        .id
}

fn town(positions: &[f32]) -> Town {
    let mut city = TestCtx::new_fast();
    city.g = Simulation::new_authored_flat(1, 21).unwrap();
    city.build_roads(&[
        vec3(70.0, 95.0, 0.0),
        vec3(420.0, 95.0, 0.0),
        vec3(420.0, 410.0, 0.0),
        vec3(70.0, 410.0, 0.0),
        vec3(70.0, 95.0, 0.0),
    ]);
    let road = loop_road(&city.g, 95.0);
    let far = loop_road(&city.g, 410.0);
    let garage = GoodsCompanyID::new("garbage-depot");
    let site_at = |x, y| OBB::new(vec2(x, y), Vec2::Y, 20.0, 20.0);
    let door = BuildingGen::NoWalkway {
        door_pos: vec2(0.0, -9.0),
    };
    let mut depots = Vec::new();
    for &x in positions {
        city.g
            .apply_commands([&WorldCommand::MapBuildSpecialBuilding {
                pos: site_at(x, 127.0),
                kind: BuildingKind::GoodsCompany(garage),
                gen: door,
                zone: None,
                connected_road: Some(road),
            }]);
        let depot = city
            .g
            .map()
            .buildings()
            .values()
            .find(|building| {
                building.kind == BuildingKind::GoodsCompany(garage)
                    && (building.obb.center().x - x).abs() < 0.1
            })
            .expect("placed garbage depot")
            .id;
        assert!(
            city.g.read::<GarbageFleet>().depot(depot).is_some(),
            "depot at {x} must commission"
        );
        let Some(SoulID::GoodsCompany(company)) = company_soul(&mut city.g, depot, garage) else {
            panic!("garbage company");
        };
        let mut crew = Vec::new();
        for worker in 0..2 {
            let home = city.build_house_near(vec2(x + 25.0 * worker as f32, 435.0));
            let human = spawn_human(&mut city.g, home).unwrap();
            city.g.world.edit_human(human, |human| {
                human.location = Location::Building(depot);
                human.work = Some(Work::new(depot, WorkKind::Worker, 0.0));
                human.decision.wait = u8::MAX;
            });
            crew.push(human);
        }
        city.g.world.companies[company].workers.0 = crew;
        depots.push(depot);
    }
    let generator_proto = GoodsCompanyID::new("solar-panel");
    let side = city
        .g
        .map()
        .roads()
        .values()
        .find(|road| road.points().first().x == 420.0 && road.points().last().x == 420.0)
        .unwrap()
        .id;
    let generator = city
        .g
        .map_mut()
        .build_special_building(
            &site_at(373.0, 245.0),
            BuildingKind::GoodsCompany(generator_proto),
            door,
            None,
            Some(side),
        )
        .unwrap();
    company_soul(&mut city.g, generator, generator_proto).unwrap();
    let pickup = city
        .g
        .map_mut()
        .build_special_building(
            &site_at(228.0, 382.0),
            BuildingKind::House,
            BuildingGen::NoWalkway {
                door_pos: vec2(0.0, 9.0),
            },
            None,
            Some(far),
        )
        .unwrap();
    city.g.write::<BuildingInfos>().insert(pickup);
    city.g
        .apply_commands([&WorldCommand::SetGameTime(GameTime::new(Tick(
            16 * TICKS_PER_HOUR + 1,
        )))]);
    Town {
        city,
        depots,
        pickup,
        generator,
    }
}

fn seed_pickup(sim: &Simulation, site: BuildingID, units_q8: u64) {
    let now = elapsed_tick(sim).0;
    let map = sim.map();
    let building = map.get(site).unwrap();
    let mut waste = sim.write::<WasteBook>();
    let request = PickupRequest {
        overdue_since: now,
        due_by: now + 2 * COLLECTION_INTERVAL,
        provider: None,
        attributed_by_route: false,
        outcome_booked: false,
        reachable: false,
    };
    waste.credit(site, units_q8);
    if waste.overflow(site) {
        waste.update_pile(building.obb.center(), true);
    }
    waste.sites.get_mut(&site).unwrap().request = Some(request);
    waste.cells.insert(site, cell(building.door_pos.xy(), CELL));
    waste.index_request(site, request);
}

fn reopen(sim: &Simulation) -> Simulation {
    let snapshot = sim.encode_slot(SnapshotRevision::new(1)).unwrap();
    let reopened =
        Simulation::load_compressed_snapshot(&snapshot.into_snapshot_bytes(), MAX_SNAPSHOT_BYTES)
            .unwrap();
    assert_eq!(sim.hashes(), reopened.hashes());
    reopened
}

fn phase(sim: &Simulation, depot: BuildingID) -> Option<ServiceTripPhase> {
    sim.read::<GarbageFleet>().depot(depot).unwrap().bays[0]
        .trip
        .as_ref()
        .map(|trip| trip.phase)
}

fn until(town: &mut Town, expected: ServiceTripPhase) {
    for _ in 0..12_000 {
        if town
            .depots
            .iter()
            .any(|&depot| phase(&town.city.g, depot) == Some(expected))
        {
            return;
        }
        town.city.tick_fast();
    }
    let fleet = town.city.g.read::<GarbageFleet>();
    panic!(
        "never reached {expected:?}; phases {:?}; blockers {:?}; counters {:?}",
        town.depots
            .iter()
            .map(|&depot| phase(&town.city.g, depot))
            .collect::<Vec<_>>(),
        fleet
            .depots()
            .map(|(_, depot)| depot.blocker)
            .collect::<Vec<_>>(),
        town.city.g.read::<WasteBook>().counters
    );
}

#[test]
fn p9b_1c_stop_claim_is_exclusive_and_expiry_requeues_waste() {
    let mut town = town(&[153.0, 292.0]);
    seed_pickup(&town.city.g, town.pickup, 12 * Q8);
    until(&mut town, ServiceTripPhase::Boarding);
    let stop = *town
        .city
        .g
        .read::<WasteBook>()
        .stop_claim(town.pickup)
        .unwrap();
    let registry = town.city.g.read::<ClaimRegistry>();
    let expected = *registry
        .read()
        .unwrap()
        .owner(ClaimKey::Stop(town.pickup))
        .unwrap();
    assert_eq!(expected.site, stop.depot);
    let rival = town
        .depots
        .iter()
        .copied()
        .find(|&site| site != stop.depot)
        .unwrap();
    assert!(matches!(registry.write().unwrap().try_claim_all(
        &[(ClaimKey::Stop(town.pickup), owner(rival, 0, Some(1)))], &[]
    ), Err(ClaimConflict::Key(ClaimKey::Stop(site))) if site == town.pickup));
    drop(registry);
    assert!(town.city.g.read::<WasteBook>().request_cells.is_empty());

    // Delay the vehicle while the claim timer runs. Without an expiry the
    // request would remain invisible to the competing depot.
    with_state(&mut town.city.g, |sim, fleet, waste| {
        let bay = &mut fleet.depots.get_mut(&stop.depot).unwrap().bays[0];
        let trip = bay.trip.as_mut().unwrap();
        trip.wake_at = stop.expires + 1;
        let spec = prototype(sim.map().get(stop.depot).unwrap()).unwrap().1;
        step_trip(
            sim,
            waste,
            spec,
            &mut Storage::default(),
            (stop.depot, 0),
            &bay.apron,
            stop.vehicle,
            trip,
            None,
            stop.expires,
        );
    });
    let waste = town.city.g.read::<WasteBook>();
    assert!(waste.stop_claim(town.pickup).is_none());
    assert_eq!(waste.counters.missed_pickups, 1);
    assert_eq!(waste.units(town.pickup), 12 * Q8 as u32);
    assert_eq!(waste.candidates(Vec2::new(228.0, 382.0), 1200.0).len(), 1);
}

#[test]
fn p9b_1c_reopens_and_continues_each_trip_phase_with_cargo() {
    use ServiceTripPhase::*;
    let mut town = town(&[220.0]);
    let depot = town.depots[0];
    seed_pickup(&town.city.g, town.pickup, 50 * Q8);
    reopen(&town.city.g);
    let total = town.city.g.read::<WasteBook>().produced;
    for expected in [
        Boarding,
        Merging,
        Outbound,
        Servicing,
        Returning,
        Docking,
        Staging,
        Unloading,
        LeavingTruck,
    ] {
        // A whole load would pass directly to LeavingTruck. In this legal
        // full-depot cut, the powerless plant can accept only part of it.
        if expected == Docking {
            let mut fleet = town.city.g.write::<GarbageFleet>();
            fleet.depots.get_mut(&depot).unwrap().storage.stored = 190 * Q8;
            drop(fleet);
            town.city.g.write::<WasteBook>().produced += u128::from(190 * Q8);
            town.city.remove_fixture_building(town.generator);
        }
        until(&mut town, expected);
        if expected == Returning {
            let fleet = town.city.g.read::<GarbageFleet>();
            let trip = fleet.depot(depot).unwrap().bays[0].trip.as_ref().unwrap();
            assert_eq!(trip.onboard_q8, 50 * Q8);
            assert_eq!(town.city.g.read::<WasteBook>().units(town.pickup), 0);
        }
        let mut reloaded = reopen(&town.city.g);
        let mut schedule = Simulation::schedule();
        town.city.tick_fast();
        reloaded.tick(&mut schedule, []);
        assert_eq!(
            reloaded.hashes(),
            town.city.g.hashes(),
            "resuming {expected:?}"
        );
    }
    let fleet = town.city.g.read::<GarbageFleet>();
    let waste = town.city.g.read::<WasteBook>();
    assert!(waste.produced >= total + u128::from(190 * Q8));
    assert_eq!(waste.counters.overflow_loss_q8, u128::from(40 * Q8));
    assert_eq!(fleet.depot(depot).unwrap().stored_q8(), 200 * Q8);
    assert_eq!(fleet.depot(depot).unwrap().unload_timeouts, 1);
    assert!(waste.ledger(&fleet).is_balanced());
}

#[test]
fn p9b_1c_dwell_site_loss_and_truck_loss_have_distinct_ledger_entries() {
    let mut town = town(&[220.0]);
    let depot = town.depots[0];

    seed_pickup(&town.city.g, town.pickup, 12 * Q8);
    until(&mut town, ServiceTripPhase::Servicing);
    let truck = town
        .city
        .g
        .read::<WasteBook>()
        .stop_claim(town.pickup)
        .unwrap()
        .vehicle;
    let traffic = town.city.g.get(truck).unwrap();
    assert!(traffic.collider.is_some());
    assert!(matches!(
        traffic.it.get_travers().unwrap().kind,
        TraverseKind::Lane(_)
    ));
    town.city.remove_fixture_building(town.pickup);
    let reopened = reopen(&town.city.g);
    let waste = reopened.read::<WasteBook>();
    assert_eq!(waste.counters.stop_loss_q8, u128::from(12 * Q8));
    assert_eq!(waste.counters.truck_loss_q8, 0);
    assert!(waste.stop_claim(town.pickup).is_none());
    assert_eq!(phase(&reopened, depot), Some(ServiceTripPhase::Returning));
    drop(waste);

    let mut town = self::town(&[220.0]);
    seed_pickup(&town.city.g, town.pickup, 19 * Q8);
    until(&mut town, ServiceTripPhase::Returning);
    let depot = town.depots[0];
    let truck = town
        .city
        .g
        .read::<GarbageFleet>()
        .depot(depot)
        .unwrap()
        .bays[0]
        .truck
        .unwrap();
    town.city
        .g
        .read::<crate::ParCommandBuffer<crate::VehicleEnt>>()
        .kill(truck);
    crate::utils::scheduler::drain_commands(&mut town.city.g);
    let reopened = reopen(&town.city.g);
    let waste = reopened.read::<WasteBook>();
    assert_eq!(waste.counters.stop_loss_q8, 0);
    assert_eq!(waste.counters.truck_loss_q8, u128::from(19 * Q8));
    assert!(waste.ledger(&reopened.read::<GarbageFleet>()).is_balanced());
}

#[test]
fn p9b_1c_performance_uses_only_attributed_outcomes_and_expires() {
    let town = town(&[220.0]);
    let site = town.depots[0];
    let mut fleet = town.city.g.write::<GarbageFleet>();
    let mut waste = town.city.g.write::<WasteBook>();
    let mut request = PickupRequest {
        overdue_since: 0,
        due_by: 2 * COLLECTION_INTERVAL,
        provider: Some(site),
        attributed_by_route: true,
        outcome_booked: false,
        reachable: true,
    };
    for _ in 0..7 {
        book_outcome(&mut fleet, &mut waste, request, 1, Outcome::OnTime);
    }
    assert_eq!(fleet.depot(site).unwrap().performance_permille(1), 1000);
    book_outcome(&mut fleet, &mut waste, request, 2, Outcome::Late);
    request.outcome_booked = true;
    book_outcome(&mut fleet, &mut waste, request, 3, Outcome::OnTime);
    assert_eq!(fleet.depot(site).unwrap().performance_permille(3), 875);
    assert_eq!(
        fleet
            .depot(site)
            .unwrap()
            .performance_permille(2 + PERFORMANCE_WINDOW),
        1000
    );
}

#[test]
fn p9b_1c_reopens_after_the_dwell_road_is_removed() {
    let mut town = town(&[220.0]);
    seed_pickup(&town.city.g, town.pickup, 12 * Q8);
    until(&mut town, ServiceTripPhase::Servicing);
    let claim = *town
        .city
        .g
        .read::<WasteBook>()
        .stop_claim(town.pickup)
        .unwrap();
    let road = town.city.g.map().get(claim.anchor.lane).unwrap().parent;
    town.city
        .g
        .apply_commands([&WorldCommand::MapRemoveRoad(road)]);
    assert!(town.city.g.map().get(road).is_none());
    assert!(town
        .city
        .g
        .read::<WasteBook>()
        .stop_claim(town.pickup)
        .is_none());
    let mut reopened = reopen(&town.city.g);
    let mut schedule = Simulation::schedule();
    for _ in 0..MOTION_TIMEOUT {
        town.city.tick_fast();
        reopened.tick(&mut schedule, []);
    }
    assert_eq!(town.city.g.hashes(), reopened.hashes());
    let waste = reopened.read::<WasteBook>();
    assert!(waste.ledger(&reopened.read::<GarbageFleet>()).is_balanced());
}

#[test]
fn p9b_1c_crew_loss_recovers_cargo_and_depot_loss_retires_each_balance() {
    let mut town = town(&[220.0]);
    let depot = town.depots[0];
    seed_pickup(&town.city.g, town.pickup, 19 * Q8);
    until(&mut town, ServiceTripPhase::Returning);
    let (truck, person) = {
        let fleet = town.city.g.read::<GarbageFleet>();
        let bay = &fleet.depot(depot).unwrap().bays[0];
        (
            bay.truck.unwrap(),
            bay.trip.as_ref().unwrap().crew[0].unwrap(),
        )
    };
    town.city
        .g
        .read::<crate::ParCommandBuffer<crate::HumanEnt>>()
        .kill(person);
    crate::utils::scheduler::drain_commands(&mut town.city.g);
    let reloaded = reopen(&town.city.g);
    let ledger = reloaded
        .read::<WasteBook>()
        .ledger(&reloaded.read::<GarbageFleet>());
    assert_eq!(ledger.onboard_q8, u128::from(19 * Q8));
    assert_eq!(ledger.lost_q8, 0);
    until(&mut town, ServiceTripPhase::LeavingTruck);
    assert!(town.city.g.get(truck).is_some());
    assert_eq!(town.city.g.read::<WasteBook>().counters.truck_loss_q8, 0);

    let mut town = self::town(&[220.0]);
    let depot = town.depots[0];
    seed_pickup(&town.city.g, town.pickup, 22 * Q8);
    until(&mut town, ServiceTripPhase::Returning);
    seed_fixture_storage(&town.city.g, depot, 17 * Q8).unwrap();
    town.city.remove_fixture_building(depot);
    let reloaded = reopen(&town.city.g);
    let fleet = reloaded.read::<GarbageFleet>();
    let waste = reloaded.read::<WasteBook>();
    assert!(fleet.depot(depot).is_none());
    assert_eq!(waste.counters.truck_loss_q8, u128::from(22 * Q8));
    assert_eq!(waste.counters.depot_loss_q8, u128::from(17 * Q8));
    assert!(waste.ledger(&fleet).is_balanced());
}
