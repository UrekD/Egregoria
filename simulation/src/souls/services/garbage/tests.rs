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

use crate::map::{BuildingKind, LanePatternBuilder, ProjectFilter, RoadID};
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
    town_with_ctx(TestCtx::new_fast(), positions, 2, LanePatternBuilder::new())
}

fn town_with_ctx(
    mut city: TestCtx,
    positions: &[f32],
    workers: usize,
    frontage: LanePatternBuilder,
) -> Town {
    city.g = Simulation::new_authored_flat(1, 21).unwrap();
    {
        let mut map = city.g.map_mut();
        let from = map.project(vec3(70.0, 95.0, 0.0), 0.0, ProjectFilter::ALL);
        let to = map.project(vec3(420.0, 95.0, 0.0), 0.0, ProjectFilter::ALL);
        map.try_connect(from, to, None, &frontage.build()).unwrap();
    }
    city.build_roads(&[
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
        for worker in 0..workers {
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
    // The depots are hand-staffed: seat the rosters in the tiered job book so
    // the city stays a state a load would accept (P10-A ruling).
    crate::tests::reseat(&city.g);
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

#[test]
fn p9b_1d_retains_depot_episodes_between_observations() {
    use GarbageDepotEventKind::*;

    let town = town(&[220.0]);
    let site = town.depots[0];
    let mut fleet = town.city.g.write::<GarbageFleet>();
    let reader = fleet.subscribe_depot_events();

    for (tick, blocker, timed_out) in [
        (11, GarbageBlocker::DepotFull, false),
        (12, GarbageBlocker::None, false),
        (13, GarbageBlocker::DepotFull, false),
        (14, GarbageBlocker::None, true),
    ] {
        fleet.depots.get_mut(&site).unwrap().blocker = blocker;
        fleet.update_depot_events(site, tick, timed_out);
    }

    let events = reader.take_events();
    assert_eq!(events.len(), 5);
    assert!(events.iter().all(|event| event.site == site));
    assert!(matches!(events[0].kind, Full));
    assert!(matches!(events[1].kind, Recovered));
    assert!(matches!(events[2].kind, Full));
    assert!(matches!(events[3].kind, UnloadTimeout));
    assert!(matches!(events[4].kind, Recovered));
    assert_eq!(events[0].episode, events[1].episode);
    assert_ne!(events[0].episode, events[2].episode);
    assert_eq!(events[2].episode, events[3].episode);
    assert_eq!(events[3].episode, events[4].episode);
    assert!(!fleet.is_depot_full(site));
    assert!(reader.take_events().is_empty());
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
        waste.update_pile(building, true);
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
            fleet.access_changes.revision,
            stop.expires,
        );
    });
    let waste = town.city.g.read::<WasteBook>();
    assert!(waste.stop_claim(town.pickup).is_none());
    assert_eq!(waste.counters.missed_pickups, 1);
    assert_eq!(waste.units(town.pickup), 12 * Q8 as u32);
    assert_eq!(
        DepartureSearch::default()
            .candidates(&waste, Vec2::new(228.0, 382.0), 1200.0)
            .requests
            .len(),
        1
    );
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
fn p9b_1c_f_recovery_delivers_cargo_at_the_route_work_limit() {
    use crate::map::RoadSegmentKind;
    use geom::PolyLine3;

    let mut town = town(&[220.0]);
    let depot = town.depots[0];
    let (to, arrival_src) = {
        let fleet = town.city.g.read::<GarbageFleet>();
        let to = fleet.depot(depot).unwrap().bays[0].apron.arrival;
        (to, town.city.g.map().get(to.lane).unwrap().src)
    };
    let from = {
        let mut map = town.city.g.map_mut();
        let pattern = LanePatternBuilder::local_one_way(false)
            .sidewalks(false)
            .speed_limit(18.0)
            .build();
        let mut points = (0..11)
            .flat_map(|row| {
                (0..16).map(move |col| {
                    let col = if row % 2 == 0 { col } else { 15 - col };
                    vec3(120.0 + 16.0 * col as f32, 160.0 + 18.0 * row as f32, 0.0)
                })
            })
            .collect::<Vec<_>>();
        points.push(map.get(arrival_src).unwrap().pos);
        let mut src = map.add_intersection(points[0]);
        let mut junctions = vec![src];
        let mut first_lane = None;
        for (i, pair) in points.windows(2).enumerate() {
            let dst = if i + 2 == points.len() {
                arrival_src
            } else {
                map.add_intersection(pair[1])
            };
            let road = map
                .connect(
                    src,
                    dst,
                    &pattern,
                    RoadSegmentKind::Arbitrary(PolyLine3::new(
                        pair.iter()
                            .map(|pos| pos.up(crate::map::ROAD_Z_OFFSET))
                            .collect(),
                    )),
                )
                .unwrap();
            first_lane
                .get_or_insert_with(|| map.get(road).unwrap().lanes_iter().next().unwrap().0);
            junctions.push(dst);
            src = dst;
        }
        for junction in junctions {
            map.update_intersection(junction, |_| {});
        }
        DirectedLaneAnchor {
            lane: first_lane.unwrap(),
            offset_cm: 100,
        }
    };
    let (start_position, travel_ticks) = {
        let map = town.city.g.map();
        let mut work = AccessBudget(ROUTE_WORK - 1);
        let (ms, pieces) = DriveSearch::new(from, to)
            .advance(&map, &mut work)
            .unwrap();
        assert!(pieces.len() <= MAX_ROUTE_LEGS);
        assert!(matches!(
            DriveSearch::new(from, to).advance_measured(&map, &mut AccessBudget(ROUTE_WORK - 1)),
            Err(AccessError::WorkLimit)
        ));
        (anchor_position(&map, from).unwrap(), estimate_ticks(ms))
    };

    let cargo = 19 * Q8;
    seed_pickup(&town.city.g, town.pickup, cargo);
    until(&mut town, ServiceTripPhase::Returning);
    let (truck, person) = {
        let fleet = town.city.g.read::<GarbageFleet>();
        let bay = &fleet.depot(depot).unwrap().bays[0];
        let trip = bay.trip.as_ref().unwrap();
        assert_eq!(trip.onboard_q8, cargo);
        (bay.truck.unwrap(), trip.crew[0].unwrap())
    };
    let vehicle = &mut town.city.g.world.vehicles[truck];
    vehicle.trans.pos = start_position;
    vehicle.trans.dir = Vec3::X;
    vehicle.speed.0 = 0.0;
    vehicle.it = Itinerary::NONE;
    town.city
        .g
        .read::<crate::ParCommandBuffer<crate::HumanEnt>>()
        .kill(person);
    crate::utils::scheduler::drain_commands(&mut town.city.g);
    town.city.tick_fast();
    {
        let fleet = town.city.g.read::<GarbageFleet>();
        let trip = fleet.depot(depot).unwrap().bays[0].trip.as_ref().unwrap();
        assert!(
            trip.returning_routed,
            "the reachable recovery route must be installed before the movement deadline"
        );
    }
    for _ in 0..2 * travel_ticks + MOTION_TIMEOUT {
        if phase(&town.city.g, depot) == Some(ServiceTripPhase::LeavingTruck) {
            break;
        }
        assert!(town.city.g.get(truck).is_some());
        town.city.tick_fast();
    }
    assert_eq!(
        phase(&town.city.g, depot),
        Some(ServiceTripPhase::LeavingTruck)
    );
    assert!(town.city.g.get(truck).is_some());
    let fleet = town.city.g.read::<GarbageFleet>();
    let waste = town.city.g.read::<WasteBook>();
    assert_eq!(fleet.depot(depot).unwrap().stored_q8(), cargo);
    assert_eq!(waste.counters.truck_loss_q8, 0);
    assert_eq!(waste.lost, 0);
    assert!(waste.ledger(&fleet).is_balanced());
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

fn recover_lost_truck(timeout: bool) {
    let mut town = town(&[220.0]);
    let depot = town.depots[0];
    seed_pickup(&town.city.g, town.pickup, 19 * Q8);
    until(&mut town, ServiceTripPhase::Returning);
    let (truck, trip_crew) = {
        let fleet = town.city.g.read::<GarbageFleet>();
        let bay = &fleet.depot(depot).unwrap().bays[0];
        (bay.truck.unwrap(), bay.trip.as_ref().unwrap().crew.clone())
    };
    if timeout {
        town.city.g.world.vehicles[truck].speed.0 = 0.0;
        with_state(&mut town.city.g, |sim, fleet, waste| {
            let now = elapsed_ticks(sim);
            let trip = fleet.depots.get_mut(&depot).unwrap().bays[0]
                .trip
                .as_mut()
                .unwrap();
            trip.movement_deadline = now;
            advance_trips(sim, fleet, waste, now);
        });
    } else {
        town.city
            .g
            .read::<crate::ParCommandBuffer<crate::VehicleEnt>>()
            .kill(truck);
    }
    crate::utils::scheduler::drain_commands(&mut town.city.g);
    town.city.g = reopen(&town.city.g);
    assert_eq!(
        town.city.g.read::<WasteBook>().counters.truck_loss_q8,
        u128::from(19 * Q8)
    );

    let retrofit = WorldCommand::quote_service_access(&town.city.g, depot).unwrap();
    town.city.g.apply_commands([&retrofit]);
    town.city.g = reopen(&town.city.g);
    let replacement = town
        .city
        .g
        .read::<GarbageFleet>()
        .depot(depot)
        .unwrap()
        .bays[0]
        .truck
        .unwrap();
    assert_ne!(replacement, truck);
    assert_eq!(
        GarbageFleet::vehicle_owner(&town.city.g, replacement),
        Some((depot, 0))
    );
    // Model the crew's return to work after verifying it was released from the lost truck.
    for person in trip_crew.into_iter().flatten() {
        assert_ne!(
            town.city.g.get(person).unwrap().location,
            Location::Vehicle(truck)
        );
        kernel::board(&mut town.city.g, replacement, person);
        town.city.g.world.edit_human(person, |human| {
            human.location = Location::Building(depot);
            human.decision.wait = u8::MAX;
        });
    }
    seed_pickup(&town.city.g, town.pickup, 12 * Q8);
    until(&mut town, ServiceTripPhase::Returning);
    let waste = town.city.g.read::<WasteBook>();
    assert_eq!(waste.counters.pickups, 2);
    assert!(waste
        .ledger(&town.city.g.read::<GarbageFleet>())
        .is_balanced());
}

#[test]
fn p9b_1c_fix_retrofit_after_motion_timeout() {
    recover_lost_truck(true);
}

#[test]
fn p9b_1c_fix_retrofit_after_vehicle_removal() {
    recover_lost_truck(false);
}

#[test]
fn p9b_1c_fix_stock_survives_frontage_loss_and_retrofit() {
    let mut town = town(&[220.0]);
    let depot = town.depots[0];
    town.city.remove_fixture_building(town.generator);
    seed_fixture_storage(&town.city.g, depot, 17 * Q8).unwrap();
    let road = loop_road(&town.city.g, 95.0);
    town.city
        .g
        .apply_commands([&WorldCommand::MapRemoveRoad(road)]);
    assert!(town.city.g.map().get(depot).is_some());
    town.city.g = reopen(&town.city.g);
    {
        let fleet = town.city.g.read::<GarbageFleet>();
        let waste = town.city.g.read::<WasteBook>();
        assert_eq!(fleet.depot(depot).unwrap().stored_q8(), 17 * Q8);
        assert_eq!(fleet.blocker(depot), GarbageBlocker::NoAccess);
        assert_eq!(waste.counters.depot_loss_q8, 0);
        assert!(waste.ledger(&fleet).is_balanced());
    }

    town.city
        .build_roads(&[vec3(70.0, 95.0, 0.0), vec3(420.0, 95.0, 0.0)]);
    let road = loop_road(&town.city.g, 95.0);
    let retrofit = WorldCommand::quote_service_access(&town.city.g, depot).unwrap();
    town.city.g.apply_commands([&retrofit]);
    assert_eq!(
        town.city.g.map().get(depot).unwrap().connected_road,
        Some(road)
    );
    town.city.g = reopen(&town.city.g);
    assert_eq!(
        town.city
            .g
            .read::<GarbageFleet>()
            .depot(depot)
            .unwrap()
            .stored_q8(),
        17 * Q8
    );
    town.city.remove_fixture_building(depot);
    let waste = town.city.g.read::<WasteBook>();
    assert_eq!(waste.counters.depot_loss_q8, u128::from(17 * Q8));
    assert!(waste
        .ledger(&town.city.g.read::<GarbageFleet>())
        .is_balanced());
}

#[test]
fn p9b_1c_r2_retrofit_tries_farther_frontage() {
    let mut town = town(&[220.0]);
    let depot = town.depots[0];
    town.city.remove_fixture_building(town.generator);
    seed_fixture_storage(&town.city.g, depot, 17 * Q8).unwrap();
    let road = loop_road(&town.city.g, 95.0);
    town.city.g.apply_commands([&WorldCommand::MapRemoveRoad(road)]);
    town.city.g = reopen(&town.city.g);

    town.city.build_roads(&[vec3(70.0, 95.0, 0.0), vec3(420.0, 95.0, 0.0)]);
    let road = loop_road(&town.city.g, 95.0);
    let (near, door) = {
        let mut map = town.city.g.map_mut();
        let filter = ProjectFilter::ROAD | ProjectFilter::INTER;
        let from = map.project(vec3(110.0, 123.0, 0.0), 0.0, filter);
        let to = map.project(vec3(200.0, 123.0, 0.0), 0.0, filter);
        let near = map
            .try_connect(from, to, None, &LanePatternBuilder::new().sidewalks(false).build())
            .unwrap()
            .road;
        let door = map.get(depot).unwrap().door_pos;
        assert!(map.get(near).unwrap().points().project_dist2(door)
            < map.get(road).unwrap().points().project_dist2(door));
        (near, door)
    };
    assert!(matches!(
        super::super::access::check_garbage_apron(
            &town.city.g, Some(near), door, &[], &mut AccessBudget(APRON_WORK),
        ),
        Err(AccessError::MissingSidewalk)
    ));
    let remaining = || {
        let mut work = AccessBudget(APRON_WORK);
        let access = prepare_access(&town.city.g, depot, &mut work).unwrap();
        assert_eq!(access.bays[0].1.road, road);
        work.0
    };
    let spent = APRON_WORK - remaining();
    assert_eq!(APRON_WORK - remaining(), spent);
    assert!(matches!(
        prepare_access(&town.city.g, depot, &mut AccessBudget(spent - 1)),
        Err(AccessError::WorkLimit)
    ));
    let retrofit = WorldCommand::quote_service_access(&town.city.g, depot).unwrap();
    town.city.g.apply_commands([&retrofit]);
    assert_eq!(town.city.g.map().get(depot).unwrap().connected_road, Some(road));
    let resumed = reopen(&town.city.g);
    assert_eq!(resumed.read::<GarbageFleet>().depot(depot).unwrap().stored_q8(), 17 * Q8);
}

fn assert_same_fleet(live: &Simulation, resumed: &Simulation) {
    let bytes = |sim: &Simulation| {
        let mut bytes = Vec::new();
        sim.read::<GarbageFleet>().encode(sim, &mut bytes).unwrap();
        bytes
    };
    assert_eq!(bytes(live), bytes(resumed), "fleet_garbage bytes");
    assert_eq!(live.hashes(), resumed.hashes());
}

#[test]
fn p9b_1c_f_tiled_retrofit_reserves_frontage_point_projection() {
    use crate::map::{
        LandMode, MapProject, OwnedTileRect, TileExtent, WaterEditError, LAND_TILE_SIZE,
    };
    use crate::{MapPreset, NewGameOptions};
    use geom::{Circle, Intersect, Shape};

    crate::tests::init_test_simulation();
    let chunks = NewGameOptions::MIN_TERRAIN_CHUNKS;
    let sim = Simulation::new_game(&NewGameOptions {
        terrain_chunks: chunks,
        preset: MapPreset::Flat,
        land_mode: LandMode::Tiled,
        ..NewGameOptions::default()
    })
    .unwrap();
    let (site, frontage, missed) = {
        let mut map = sim.map_mut();
        let tile = OwnedTileRect::centered(TileExtent {
            width: chunks,
            height: chunks,
        })
        .origin;
        let origin = vec2(f32::from(tile.x), f32::from(tile.y)) * LAND_TILE_SIZE;
        let z = map.environment().height(origin).unwrap();
        let pos = |x, y| (origin + vec2(x, y)).z(z);
        let frontage = map
            .roads()
            .values()
            .find(|road| road.points().first().y == origin.y + 240.0)
            .unwrap()
            .id;
        let site = map
            .build_special_building(
                &OBB::new(pos(256.0, 279.0).xy(), Vec2::Y, 20.0, 20.0),
                BuildingKind::House,
                BuildingGen::NoWalkway {
                    door_pos: Vec2::ZERO,
                },
                None,
                None,
            )
            .unwrap();
        let pattern = LanePatternBuilder::new()
            .sidewalks(false)
            .parking(false)
            .build();
        let missed = map
            .try_connect(
                MapProject::ground(pos(60.0, 90.0)),
                MapProject::ground(pos(420.0, 450.0)),
                Some(pos(60.0, 450.0).xy()),
                &pattern,
            )
            .unwrap()
            .road;
        (site, frontage, missed)
    };

    let discover = |sim: &Simulation| {
        let map = sim.map();
        assert!(map.land_ownership().is_tiled());
        let building = map.get(site).unwrap();
        let front = (building.obb.corners[0] + building.obb.corners[1]) * 0.5;
        let circle = Circle {
            center: building.door_pos.xy(),
            radius: 50.0,
        };
        let missed = map.get(missed).unwrap().boldline();
        assert!(missed.bbox().intersects(&front));
        assert!(!missed.intersects(&front));
        assert!(!missed.intersects(&circle));

        let mut broad_work = APRON_WORK;
        map.spatial_map()
            .reserve_apron_query(circle.bbox(), &mut broad_work)
            .unwrap();
        let missed_points = missed.line.n_points();
        let frontage_points = map.get(frontage).unwrap().points().len();
        // Cover discovery, ranking and projection onto the chosen road, then leave
        // one unit fewer than the missed road needs for the frontage point check.
        let discovery = APRON_WORK - broad_work + missed_points + 3 * frontage_points + 1;
        let mut short = discovery + missed_points - 1;
        assert!(
            matches!(
                map.service_retrofit_roads(site, &mut short),
                Err(WaterEditError::Limit)
            ),
            "the frontage point projection must exhaust the shared allowance"
        );
        assert_eq!(short, 0);

        let mut remaining = APRON_WORK;
        assert_eq!(
            map.service_retrofit_roads(site, &mut remaining).unwrap(),
            [frontage]
        );
        assert!(APRON_WORK - remaining >= discovery + missed_points);
        remaining
    };
    let remaining = discover(&sim);
    assert_eq!(discover(&sim), remaining);
    assert_eq!(discover(&reopen(&sim)), remaining);
}

#[test]
fn p9b_1c_r3_retrofit_reserves_missed_road_projection() {
    use crate::map::{RoadSegmentKind, WaterEditError};
    use geom::{Circle, Intersect, PolyLine3, Shape};

    let mut city = TestCtx::new_fast();
    city.g = Simulation::new_authored_flat(1, 21).unwrap();
    let (site, frontage, bounds, point_work) = {
        let mut map = city.g.map_mut();
        let site = map
            .build_special_building(
                &OBB::new(vec2(256.0, 256.0), Vec2::Y, 20.0, 20.0),
                BuildingKind::House,
                BuildingGen::NoWalkway { door_pos: Vec2::ZERO },
                None,
                None,
            )
            .unwrap();
        let pattern = LanePatternBuilder::new().build();
        let src = map.add_intersection(vec3(160.0, 222.0, 0.0));
        let dst = map.add_intersection(vec3(350.0, 222.0, 0.0));
        let frontage = map
            .connect(src, dst, &pattern, RoadSegmentKind::Straight)
            .unwrap();

        let points = (0..75)
            .map(|i| vec3(60.0, 300.0 + 2.0 * i as f32, 0.0))
            .chain((0..=170).map(|i| vec3(60.0 + 2.0 * i as f32, 450.0, 0.0)))
            .collect::<Vec<_>>();
        let src = map.add_intersection(points[0]);
        let dst = map.add_intersection(*points.last().unwrap());
        let road = map
            .connect(
                src,
                dst,
                &pattern,
                RoadSegmentKind::Arbitrary(PolyLine3::new(points)),
            )
            .unwrap();
        let road = map.get(road).unwrap();
        let circle = Circle {
            center: map.get(site).unwrap().door_pos.xy(),
            radius: 50.0,
        };
        let line = road.boldline();
        assert!(circle.bbox().intersects(&line.bbox()));
        assert!(!circle.intersects(&line));
        assert!(road.points().len() > 200);
        (site, frontage, circle.bbox(), road.points().len())
    };

    let discover = |sim: &Simulation| {
        let map = sim.map();
        let mut broad_remaining = point_work;
        map.spatial_map()
            .reserve_apron_query(bounds, &mut broad_remaining)
            .unwrap();
        let mut short = point_work;
        assert!(matches!(
            map.service_retrofit_roads(site, &mut short),
            Err(WaterEditError::Limit)
        ));
        assert_eq!(short, 0);
        let mut remaining = APRON_WORK;
        assert_eq!(
            map.service_retrofit_roads(site, &mut remaining).unwrap(),
            [frontage]
        );
        assert!(APRON_WORK - remaining >= point_work - broad_remaining + point_work);
        remaining
    };
    let remaining = discover(&city.g);
    assert_eq!(discover(&city.g), remaining);
    assert_eq!(discover(&reopen(&city.g)), remaining);
}

#[test]
fn p9b_1c_r3_dispatch_yields_before_unpaid_route_distance() {
    let mut town = town(&[220.0]);
    let depot = town.depots[0];
    let pickup = town.pickup;
    seed_pickup(&town.city.g, pickup, 12 * Q8);
    let now = elapsed_ticks(&town.city.g);
    let plan = |sim: &mut Simulation, work: &mut AccessBudget| {
        let mut offer = None;
        with_state(sim, |sim, fleet, waste| {
            let map = sim.map();
            let building = map.get(depot).unwrap();
            let bay = &fleet.depots[&depot].bays[0];
            let search = fleet.routes.departures.entry((depot, 0)).or_default();
            search.revision = fleet.access_changes.revision;
            offer = plan_route(
                &map,
                waste,
                building,
                prototype(building).unwrap().1,
                &bay.apron,
                (0, bay.truck.unwrap()),
                now,
                search,
                work,
                &mut fleet.routes.cleanup,
            );
        });
        offer
    };
    let mut probe = reopen(&town.city.g);
    let mut work = AccessBudget(ROUTE_WORK);
    let offer = plan(&mut probe, &mut work).unwrap();
    assert!(offer.returning.reversed.len() > 2);
    // One less than the full proof stops just before the last return turn.
    let mut cut = AccessBudget(ROUTE_WORK - work.0 - 1);
    assert!(plan(&mut town.city.g, &mut cut).is_none());
    assert!(
        town.city.g.read::<GarbageFleet>().routes.departures[&(depot, 0)]
            .pending
            .is_some()
    );
    let mut resumed = reopen(&town.city.g);
    for sim in [&mut town.city.g, &mut resumed] {
        // Pay the round-trip entry and leave one unit for reconstruction.
        let mut work = AccessBudget(2);
        assert!(
            plan(sim, &mut work).is_none(),
            "final turn exceeded the dispatch allowance"
        );
        assert_eq!(work.0, 1);
    }
    assert_same_fleet(&town.city.g, &resumed);

    // Reopen with partial outbound distance, then finish the distance while
    // keeping the proof pending so the fleet bytes include the finished value.
    let outbound = &offer.stops[0].leg;
    assert!(outbound.reversed.len() > 2);
    let mut outbound_work = AccessBudget(ROUTE_WORK);
    assert!(leg(&probe.map(), outbound.from, outbound.to, &mut outbound_work).is_some());
    let mut cut = AccessBudget(ROUTE_WORK - outbound_work.0 - 1);
    let mut partial = reopen(&probe);
    assert!(plan(&mut partial, &mut cut).is_none());
    let mut partial_resumed = reopen(&partial);
    for sim in [&mut partial, &mut partial_resumed] {
        let mut work = AccessBudget(cut.0 + 1 + 2);
        assert!(plan(sim, &mut work).is_none());
        assert_eq!(work.0, 0);
    }
    assert_same_fleet(&partial, &partial_resumed);
    for sim in [
        &mut town.city.g,
        &mut resumed,
        &mut probe,
        &mut partial_resumed,
    ] {
        with_state(sim, |sim, fleet, waste| {
            dispatch(sim, fleet, waste, now);
            assert_eq!(waste.stop_claim(pickup).unwrap().depot, depot);
        });
    }
    assert_same_fleet(&town.city.g, &resumed);
    assert_same_fleet(&probe, &resumed);
    assert_same_fleet(&partial_resumed, &resumed);
}

#[test]
fn p9b_1c_r3_attribution_yields_before_unpaid_route_distance() {
    let mut town = town(&[220.0]);
    let depot = town.depots[0];
    let site = town.pickup;
    seed_pickup(&town.city.g, site, 12 * Q8);
    let key = (elapsed_ticks(&town.city.g), site);
    town.city.g.write::<GarbageFleet>().routes.requests.insert(key, ());

    let attribute = |sim: &mut Simulation, work: &mut AccessBudget| {
        with_state(sim, |sim, fleet, waste| attribute_requests(&sim.map(), fleet, waste, work));
        sim.read::<GarbageFleet>().routes.requests.contains_key(&key)
    };
    let mut probe = reopen(&town.city.g);
    let mut work = AccessBudget(ROUTE_WORK);
    assert!(!attribute(&mut probe, &mut work));
    let mut cut = AccessBudget(ROUTE_WORK - work.0 - 1);
    assert!(attribute(&mut town.city.g, &mut cut));
    let mut resumed = reopen(&town.city.g);
    for sim in [&mut town.city.g, &mut resumed] {
        // Pay the request, provider and round-trip entries, then offer one unit.
        let mut work = AccessBudget(4);
        assert!(
            attribute(sim, &mut work),
            "final turn exceeded the attribution allowance"
        );
        assert_eq!(work.0, 1);
    }
    assert_same_fleet(&town.city.g, &resumed);
    for sim in [&mut town.city.g, &mut resumed] {
        assert!(!attribute(sim, &mut AccessBudget(ROUTE_WORK)));
        let request = sim.read::<WasteBook>().site(site).unwrap().request.unwrap();
        assert_eq!(request.provider, Some(depot));
        assert!(request.reachable);
    }
    assert_same_fleet(&town.city.g, &resumed);
    assert_same_fleet(&probe, &resumed);
}

#[test]
fn p9b_1c_r2_recommissions_after_last_depot_removal() {
    for assignments in [0, 1] {
        let mut town = town(&[220.0]);
        let depot = town.depots[0];
        let commission = {
            let map = town.city.g.map();
            let depot = map.get(depot).unwrap();
            WorldCommand::MapBuildSpecialBuilding {
                pos: depot.obb,
                kind: depot.kind,
                gen: BuildingGen::NoWalkway { door_pos: vec2(0.0, -9.0) },
                zone: None,
                connected_road: depot.connected_road,
            }
        };
        town.city.build_roads(&[vec3(500.0, 55.0, 0.0), vec3(670.0, 55.0, 0.0)]);
        let road = loop_road(&town.city.g, 55.0);
        town.city.g.apply_commands([&WorldCommand::MapRemoveRoad(road)]);
        town.city.tick_fast();
        {
            let mut fleet = town.city.g.write::<GarbageFleet>();
            assert!(fleet.access_changes.revision > 0);
            assert!(!fleet.access_changes.has_pending());
            assert!(fleet.routes.is_empty());
            fleet.routes.contested_assignments = assignments;
        }
        town.city.remove_fixture_building(depot);
        assert!(town.city.g.read::<GarbageFleet>().depots.is_empty());
        let mut resumed = reopen(&town.city.g);
        assert_same_fleet(&town.city.g, &resumed);
        for sim in [&town.city.g, &resumed] {
            assert!(!sim.map().garbage_access_tracking);
            assert_eq!(sim.read::<GarbageFleet>().access_changes.revision, 0);
        }
        let mut schedule = Simulation::schedule();

        for sim in [&mut town.city.g, &mut resumed] {
            sim.apply_commands([&commission]);
            let fleet = sim.read::<GarbageFleet>();
            assert_eq!(fleet.depots.len(), 1);
            assert_eq!(fleet.contested_assignments(), assignments);
        }
        assert_same_fleet(&town.city.g, &resumed);
        for _ in 0..3 {
            town.city.tick_fast();
            resumed.tick(&mut schedule, []);
            assert_same_fleet(&town.city.g, &resumed);
        }
    }
}

#[test]
fn p9b_1c_fix_reject_cargo_in_parked_leaving_trip() {
    let mut town = town(&[220.0]);
    let depot = town.depots[0];
    seed_pickup(&town.city.g, town.pickup, 12 * Q8);
    until(&mut town, ServiceTripPhase::LeavingTruck);
    let mut control = reopen(&town.city.g);
    control.tick(&mut Simulation::schedule(), []);
    assert!(control
        .read::<WasteBook>()
        .ledger(&control.read::<GarbageFleet>())
        .is_balanced());
    town.city
        .g
        .write::<GarbageFleet>()
        .depots
        .get_mut(&depot)
        .unwrap()
        .bays[0]
        .trip
        .as_mut()
        .unwrap()
        .onboard_q8 = Q8;
    town.city.g.write::<WasteBook>().produced += u128::from(Q8);
    let snapshot = town.city.g.encode_slot(SnapshotRevision::new(1)).unwrap();
    assert!(matches!(
        Simulation::load_compressed_snapshot(&snapshot.into_snapshot_bytes(), MAX_SNAPSHOT_BYTES),
        Err(crate::SaveLoadError::Corrupt { reason, .. }) if reason.contains("invalid garbage trip state")
    ));
}

#[test]
fn p9b_1c_fix_unusable_shortlist_does_not_hide_reachable_pickup() {
    let town = town(&[220.0]);
    let depot = town.depots[0];
    let mut missing = Vec::new();
    for index in 0..STOP_CANDIDATES {
        let x = 25.0 + 10.0 * (index % 24) as f32;
        let y = 520.0 + 10.0 * (index / 24) as f32;
        let site = town
            .city
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(x, y), Vec2::Y, 8.0, 8.0),
                BuildingKind::House,
                BuildingGen::NoWalkway {
                    door_pos: Vec2::ZERO,
                },
                None,
                None,
            )
            .unwrap();
        missing.push(site);
    }
    let map = town.city.g.map();
    let building = map.get(depot).unwrap();
    let spec = prototype(building).unwrap().1;
    let fleet = town.city.g.read::<GarbageFleet>();
    let bay = &fleet.depot(depot).unwrap().bays[0];
    let mut waste = WasteBook::default();
    let request = PickupRequest {
        overdue_since: 0,
        due_by: 2 * COLLECTION_INTERVAL,
        provider: None,
        attributed_by_route: false,
        outcome_booked: false,
        reachable: false,
    };
    for site in missing {
        assert!(
            dwell_anchor(&map, map.get(site).unwrap().door_pos, spec.max_stop_dwell_s).is_none()
        );
        waste.credit(site, u64::from(PICKUP_THRESHOLD_Q8));
        waste
            .cells
            .insert(site, cell(map.get(site).unwrap().door_pos.xy(), CELL));
        waste.sites.get_mut(&site).unwrap().request = Some(request);
        waste.index_request(site, request);
    }
    let reachable = PickupRequest {
        overdue_since: 1,
        ..request
    };
    waste.credit(town.pickup, u64::from(PICKUP_THRESHOLD_Q8));
    waste.cells.insert(
        town.pickup,
        cell(map.get(town.pickup).unwrap().door_pos.xy(), CELL),
    );
    waste.sites.get_mut(&town.pickup).unwrap().request = Some(reachable);
    waste.index_request(town.pickup, reachable);

    let mut search = DepartureSearch::default();
    let mut yielded = false;
    assert!((1..200).any(|now| {
        let offer = plan_route(
            &map,
            &waste,
            building,
            spec,
            &bay.apron,
            (0, bay.truck.unwrap()),
            now,
            &mut search,
            &mut AccessBudget(8),
            &mut SearchCleanup::default(),
        );
        yielded |= search.pending.is_some();
        offer.is_some_and(|offer| offer.stops[0].claim.site == town.pickup)
    }));
    assert!(yielded);
}

#[test]
fn p9b_1c_r2_keeps_candidate_progress_per_bay() {
    if !crate::tests::in_prototype_fixture_process(
        module_path!(),
        "p9b_1c_r2_keeps_candidate_progress_per_bay",
    ) {
        return;
    }
    let load_two_bay_depot = |radius| {
        prototypes::test_prototypes(&format!(
            r#"
            package.path = "../base_mod/?.lua"
            require("data")
            for _, prototype in ipairs(data) do
                if prototype.name == "garbage-depot" then
                    prototype.waste.vehicles = 2
                    prototype.n_workers = 12
                    prototype.radius_m = {radius}
                end
            end
            "#
        ));
    };
    let city = TestCtx::new_fast();
    load_two_bay_depot(1200.0);
    let mut town = town_with_ctx(
        city,
        &[220.0],
        4,
        LanePatternBuilder::new().n_lanes(2).parking(false),
    );
    let depot = town.depots[0];
    let (longer, shorter, radius) = {
        let sim = &town.city.g;
        let map = sim.map();
        let fleet = sim.read::<GarbageFleet>();
        let spec = prototype(map.get(depot).unwrap()).unwrap().1;
        let stop = dwell_anchor(&map, map.get(town.pickup).unwrap().door_pos, spec.max_stop_dwell_s)
            .unwrap();
        let [a, b] = fleet.depot(depot).unwrap().bays.as_slice() else {
            panic!("expected two bays");
        };
        let metres = |bay: &Bay| {
            let mut work = AccessBudget(ROUTE_WORK);
            assert!(leg(&map, stop, bay.apron.arrival, &mut work).is_some());
            leg(&map, bay.apron.departure, stop, &mut work).unwrap().1
        };
        let (a, b) = (metres(a), metres(b));
        assert_ne!(a, b);
        let radius = (a + b) / 2.0;
        assert!(map.get(town.pickup).unwrap().door_pos.xy()
            .distance2(map.get(depot).unwrap().door_pos.xy()) < radius * radius);
        if a > b { (0, 1, radius) } else { (1, 0, radius) }
    };
    load_two_bay_depot(radius);
    town.city.g.write::<GarbageFleet>().depots.get_mut(&depot).unwrap().next_bay = longer;
    seed_pickup(&town.city.g, town.pickup, 12 * Q8);
    for index in 0..STOP_CANDIDATES {
        let x = 25.0 + 10.0 * (index % 24) as f32;
        let y = 520.0 + 10.0 * (index / 24) as f32;
        let site = town.city.g.map_mut().build_special_building(
            &OBB::new(vec2(x, y), Vec2::Y, 8.0, 8.0),
            BuildingKind::House,
            BuildingGen::NoWalkway { door_pos: Vec2::ZERO },
            None,
            None,
        ).unwrap();
        seed_pickup(&town.city.g, site, 12 * Q8);
    }

    let now = elapsed_ticks(&town.city.g);
    with_state(&mut town.city.g, |sim, fleet, waste| {
        dispatch(sim, fleet, waste, now);
        assert!(waste.stop_claim(town.pickup).is_none());
        assert_eq!(fleet.depot(depot).unwrap().next_bay, shorter);
    });
    let mut resumed = reopen(&town.city.g);
    let mut schedule = Simulation::schedule();
    for _ in 0..=TICKS_PER_MINUTE {
        town.city.tick_fast();
        resumed.tick(&mut schedule, []);
    }
    assert_same_fleet(&town.city.g, &resumed);
    let waste = resumed.read::<WasteBook>();
    let claim = waste.stop_claim(town.pickup).expect("the next bay can serve the first batch");
    assert_eq!(claim.bay, shorter);
}

#[test]
fn p9b_1c_fix_lot_value_reflects_nearby_pile() {
    use crate::map::{Lot, LotID, LotKind};
    use crate::map_dynamic::EnvGrid;
    let town = town(&[]);
    let map = town.city.g.map();
    let target = map.get(town.pickup).unwrap();
    let lot = Lot {
        id: LotID::default(),
        parent: target.connected_road.unwrap(),
        kind: LotKind::Residential,
        shape: OBB::new(target.obb.center() + vec2(30.0, 0.0), Vec2::Y, 20.0, 20.0),
        height: 0.0,
    };
    let value = || {
        town.city.g.read::<EnvGrid>().initial_lot_value(
            &map,
            &lot,
            &town.city.g.read::<WasteBook>(),
        )
    };
    let before = value();
    seed_pickup(&town.city.g, town.pickup, 21 * Q8);
    assert!(
        town.city
            .g
            .read::<WasteBook>()
            .land_value_penalty(lot.shape.center())
            > 0.0
    );
    assert!(value() < before);
}

#[test]
fn p9b_1c_fix_garbage_accrues_without_commissioning() {
    let mut town = town(&[]);
    crate::souls::residence::on_house_built(&town.city.g, town.pickup);
    spawn_human(&mut town.city.g, town.pickup).unwrap();
    for _ in 0..TICKS_PER_HOUR {
        town.city.tick_fast();
    }
    let waste = town.city.g.read::<WasteBook>();
    assert!(waste.units(town.pickup) > 0);
    assert!(waste
        .ledger(&town.city.g.read::<GarbageFleet>())
        .is_balanced());
}

#[test]
fn p9b_1c_fix_current_city_accrues_waste_after_load() {
    let mut town = town(&[]);
    crate::souls::residence::on_house_built(&town.city.g, town.pickup);
    spawn_human(&mut town.city.g, town.pickup).unwrap();
    let mut city = reopen(&town.city.g);
    let loaded_at = elapsed_ticks(&city);
    assert!(city.read::<WasteBook>().sites().next().is_none());
    let mut schedule = Simulation::schedule();
    for _ in 0..TICKS_PER_HOUR {
        city.tick(&mut schedule, []);
    }
    let waste = city.read::<WasteBook>();
    assert!(waste
        .sites()
        .any(|(_, site)| site.units_q8 > 0 && site.accrued_to > loaded_at));
    assert!(waste.ledger(&city.read::<GarbageFleet>()).is_balanced());
}

#[test]
fn p9b_1c_fix_overlay_clips_destination_lane() {
    let mut town = town(&[220.0]);
    let depot = town.depots[0];
    seed_pickup(&town.city.g, town.pickup, 12 * Q8);
    until(&mut town, ServiceTripPhase::Boarding);
    let fleet = town.city.g.read::<GarbageFleet>();
    let trip = fleet.depot(depot).unwrap().bays[0].trip.as_ref().unwrap();
    let map = town.city.g.map();
    let leg = &trip.stops[0].leg;
    let stop = anchor_position(&map, leg.to).unwrap();
    let lane_endpoint = map.get(leg.to.lane).unwrap().points.last();
    let route = trip.route_polyline(&map);
    assert!(route.iter().any(|point| point.is_close(stop, 0.001)));
    let stop_index = route
        .iter()
        .position(|point| point.is_close(stop, 0.001))
        .unwrap();
    assert!(!route[..stop_index].contains(&lane_endpoint));
}

thread_local! {
    pub(super) static RECONCILED: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

#[test]
fn p9b_1c_fix_unrelated_edit_does_not_visit_depots() {
    let mut town = town(&[153.0, 292.0]);
    town.city
        .build_roads(&[vec3(500.0, 55.0, 0.0), vec3(670.0, 55.0, 0.0)]);
    let road = loop_road(&town.city.g, 55.0);
    RECONCILED.with(|count| count.set(0));
    town.city
        .g
        .apply_commands([&WorldCommand::MapRemoveRoad(road)]);
    assert!(town.city.g.map().get(road).is_none());
    assert_eq!(RECONCILED.with(|count| count.get()), 0);
}

#[test]
fn p9b_1c_fix_attribution_does_not_route_in_cohort_visit() {
    let mut town = town(&[220.0]);
    let site = town.pickup;
    with_state(&mut town.city.g, |sim, fleet, waste| {
        waste.credit(site, u64::from(PICKUP_THRESHOLD_Q8));
        accrue(
            sim,
            fleet,
            waste,
            Visit {
                site,
                minute: 0,
                accrued_from: Tick(0),
                person_position: 0,
            },
        );
        assert!(!waste.site(site).unwrap().request.unwrap().reachable);
        assert!(fleet.routes.requests.contains_key(&(0, site)));
        // Pay for the provider scan with too little work left for the route.
        attribute_requests(&sim.map(), fleet, waste, &mut AccessBudget(310));
        assert!(fleet.routes.requests.contains_key(&(0, site)));
    });
    let mut resumed = reopen(&town.city.g);
    with_state(&mut resumed, |sim, fleet, waste| {
        attribute_requests(&sim.map(), fleet, waste, &mut AccessBudget(ROUTE_WORK));
        assert!(fleet.routes.requests.is_empty());
        assert!(waste.site(site).unwrap().request.unwrap().reachable);
    });
}

#[test]
fn p9b_1c_fix_reopens_when_shared_reconcile_allowance_is_spent() {
    let mut town = town(&[220.0]);
    seed_pickup(&town.city.g, town.pickup, 12 * Q8);
    until(&mut town, ServiceTripPhase::Servicing);
    let now = Tick(elapsed_ticks(&town.city.g));
    let mut spent = 0;
    while super::super::fire::take_reconcile_step(&town.city.g, now) {
        spent += 1;
    }
    assert!(spent > 0);
    let road = loop_road(&town.city.g, 410.0);
    town.city
        .g
        .apply_commands([&WorldCommand::MapRemoveRoad(road)]);
    assert!(town.city.g.map().get(road).is_none());
    assert!(town
        .city
        .g
        .read::<WasteBook>()
        .stop_claim(town.pickup)
        .is_some());
    let mut resumed = reopen(&town.city.g);
    assert!(!super::super::fire::take_reconcile_step(&resumed, now));
    resumed.tick(&mut Simulation::schedule(), []);
    town.city.tick_fast();
    assert!(resumed
        .read::<WasteBook>()
        .stop_claim(town.pickup)
        .is_none());
    assert_eq!(resumed.hashes(), town.city.g.hashes());
}

#[test]
fn streets_partial_pickup_expires_unclaimed_and_reopens() {
    streets_partial_pickup(false, 5 * Q8);
}

#[test]
fn streets_partial_pickup_expires_claimed_and_reopens() {
    streets_partial_pickup(true, 15 * Q8);
}

fn streets_partial_pickup(expire_claimed: bool, leftover: u64) {
    use crate::economy::Budget;
    let mut town = town(&[153.0, 292.0]);
    let first = town.pickup;
    let [depot, rival] = [town.depots[0], town.depots[1]];
    let sim = &town.city.g;
    // Give the requests two days of history without running two days of traffic.
    sim.write::<Budget>()
        .shift_clock(Tick(2 * COLLECTION_INTERVAL), Tick(0));
    let road = loop_road(sim, 410.0);
    let direction = {
        let map = sim.map();
        let anchor = dwell_anchor(&map, map.get(first).unwrap().door_pos, 90).unwrap();
        map.get(anchor.lane)
            .unwrap()
            .points
            .first_dir()
            .unwrap()
            .x
            .signum()
    };
    let second = sim
        .map_mut()
        .build_special_building(
            &OBB::new(vec2(228.0 + direction * 65.0, 382.0), Vec2::Y, 20.0, 20.0),
            BuildingKind::House,
            BuildingGen::NoWalkway {
                door_pos: vec2(0.0, 9.0),
            },
            None,
            Some(road),
        )
        .unwrap();
    sim.write::<BuildingInfos>().insert(second);
    seed_pickup(sim, first, 25 * Q8);
    seed_pickup(sim, second, 25 * Q8 + leftover);
    sim.write::<GarbageFleet>()
        .schedule_depot(rival, elapsed_ticks(sim) + 12_000);
    until(&mut town, ServiceTripPhase::Boarding);
    let first_truck = {
        let waste = town.city.g.read::<WasteBook>();
        let stop = waste
            .stop_claim(second)
            .expect("same truck must claim both stops");
        assert_eq!(stop.vehicle, waste.stop_claim(first).unwrap().vehicle);
        assert_eq!(u64::from(stop.planned_q8), 25 * Q8);
        stop.vehicle
    };
    until(&mut town, ServiceTripPhase::Servicing);
    until(&mut town, ServiceTripPhase::Outbound);
    until(&mut town, ServiceTripPhase::Servicing);
    let original = {
        let sim = &town.city.g;
        let mut fleet = sim.write::<GarbageFleet>();
        let trip = fleet.depot(depot).unwrap().bays[0].trip.as_ref().unwrap();
        assert_eq!(trip.onboard_q8, 25 * Q8);
        let due = if expire_claimed {
            trip.wake_at - 1
        } else {
            trip.wake_at + 1
        };
        let mut waste = sim.write::<WasteBook>();
        let mut request = waste.remove_request(second).unwrap();
        request.due_by = due;
        request.overdue_since = due - 2 * COLLECTION_INTERVAL;
        waste.sites.get_mut(&second).unwrap().request = Some(request);
        waste.index_request(second, request);
        fleet.schedule_depot(depot, due + 12_000);
        fleet.schedule_depot(rival, due + 2);
        request
    };
    until(&mut town, ServiceTripPhase::Returning);
    {
        let waste = town.city.g.read::<WasteBook>();
        assert_eq!(u64::from(waste.units(second)), leftover);
        assert!(waste.stop_claim(second).is_none());
        assert_eq!(
            waste.site(second).unwrap().request,
            Some(PickupRequest {
                outcome_booked: expire_claimed,
                ..original
            }),
            "units survived but the original request was lost"
        );
    }
    while elapsed_ticks(&town.city.g) <= original.due_by {
        town.city.tick_fast();
    }
    {
        let waste = town.city.g.read::<WasteBook>();
        assert!(waste.stop_claim(second).is_none());
        assert_eq!(
            waste.site(second).unwrap().request,
            Some(PickupRequest {
                outcome_booked: true,
                ..original
            })
        );
        assert!(!waste.deadlines.contains(&(original.due_by, second)));
    }
    let mut resumed = reopen(&town.city.g);
    assert!(!resumed
        .read::<WasteBook>()
        .deadlines
        .contains(&(original.due_by, second)));
    let mut schedule = Simulation::schedule();
    town.city.tick_fast();
    resumed.tick(&mut schedule, []);
    assert_eq!(town.city.g.hashes(), resumed.hashes());
    assert_eq!(phase(&resumed, rival), Some(ServiceTripPhase::Boarding));
    {
        let waste = town.city.g.read::<WasteBook>();
        let stop = waste.stop_claim(second).unwrap();
        assert_eq!(stop.depot, rival);
        assert_ne!(stop.vehicle, first_truck);
        assert_eq!(
            waste.site(second).unwrap().request.unwrap().due_by,
            original.due_by
        );
    }
    for _ in 0..12_000 {
        town.city.tick_fast();
        resumed.tick(&mut schedule, []);
        if resumed.read::<WasteBook>().units(second) == 0 {
            break;
        }
    }
    assert_eq!(town.city.g.hashes(), resumed.hashes());
    let waste = resumed.read::<WasteBook>();
    let fleet = resumed.read::<GarbageFleet>();
    assert_eq!(waste.units(second), 0);
    assert!(waste.site(second).unwrap().request.is_none());
    assert!(waste.stop_claim(second).is_none());
    assert!(waste.ledger(&fleet).is_balanced());
    assert_eq!(
        fleet.depot(depot).unwrap().outcomes[&original.due_by],
        [0, 1, 0]
    );
    // One on-time first stop, one late second stop, no second score on clearance.
    assert_eq!(
        fleet
            .depots()
            .flat_map(|(_, d)| d.outcomes.values())
            .flatten()
            .copied()
            .sum::<u64>(),
        2
    );
}

#[test]
fn streets_full_planned_pickup_leaves_fresh_accrual_for_the_next_request() {
    let mut town = town(&[220.0]);
    let site = town.pickup;
    seed_pickup(&town.city.g, site, 12 * Q8);
    until(&mut town, ServiceTripPhase::Outbound);
    // New production after planning is not an uncollected part of this load.
    town.city.g.write::<WasteBook>().credit(site, Q8);
    until(&mut town, ServiceTripPhase::Returning);
    let fleet = town.city.g.read::<GarbageFleet>();
    let waste = town.city.g.read::<WasteBook>();
    assert_eq!(u64::from(waste.units(site)), Q8);
    assert!(waste.site(site).unwrap().request.is_none());
    assert!(waste.stop_claim(site).is_none());
    assert!(waste.ledger(&fleet).is_balanced());
}

#[test]
fn streets_exact_payload_closes_before_fresh_unit_expires() {
    streets_payload_deadline(false);
}

#[test]
fn streets_truncated_payload_keeps_original_unit_until_expiry() {
    streets_payload_deadline(true);
}

fn streets_payload_deadline(truncated: bool) {
    let mut town = town(&[220.0]);
    let site = town.pickup;
    let depot = town.depots[0];
    town.city
        .g
        .write::<crate::economy::Budget>()
        .shift_clock(Tick(2 * COLLECTION_INTERVAL), Tick(0));
    seed_pickup(&town.city.g, site, (50 + u64::from(truncated)) * Q8);
    until(&mut town, ServiceTripPhase::Outbound);
    if !truncated {
        town.city.g.write::<WasteBook>().credit(site, Q8);
    }
    until(&mut town, ServiceTripPhase::Servicing);
    let due = {
        let sim = &town.city.g;
        let mut fleet = sim.write::<GarbageFleet>();
        let trip = fleet.depot(depot).unwrap().bays[0].trip.as_ref().unwrap();
        let due = trip.wake_at + 1;
        fleet.schedule_depot(depot, due + 12000);
        let mut waste = sim.write::<WasteBook>();
        assert_eq!(
            u64::from(waste.stop_claim(site).unwrap().planned_q8),
            50 * Q8
        );
        let mut request = waste.remove_request(site).unwrap();
        request.due_by = due;
        request.overdue_since = due - 2 * COLLECTION_INTERVAL;
        waste.sites.get_mut(&site).unwrap().request = Some(request);
        waste.index_request(site, request);
        due
    };
    let mut resumed = reopen(&town.city.g);
    let mut schedule = Simulation::schedule();
    while elapsed_ticks(&resumed) <= due {
        town.city.tick_fast();
        resumed.tick(&mut schedule, []);
    }
    assert_eq!(town.city.g.hashes(), resumed.hashes());
    let fleet = resumed.read::<GarbageFleet>();
    let waste = resumed.read::<WasteBook>();
    assert_eq!(u64::from(waste.units(site)), Q8);
    assert!(waste.ledger(&fleet).is_balanced());
    assert!(waste.stop_claim(site).is_none());
    let request = waste.site(site).unwrap().request;
    assert_eq!(
        request.map(|r| (r.due_by, r.outcome_booked)),
        truncated.then_some((due, true))
    );
    assert_eq!(
        fleet
            .depot(depot)
            .unwrap()
            .outcomes
            .values()
            .copied()
            .collect::<Vec<_>>(),
        if truncated {
            vec![[0, 1, 0]]
        } else {
            vec![[1, 0, 0]]
        }
    );
}

#[test]
fn streets_partial_outcome_survives_provider_removal() {
    let mut town = town(&[220.0]);
    let site = town.pickup;
    let depot = town.depots[0];
    seed_pickup(&town.city.g, site, 51 * Q8);
    until(&mut town, ServiceTripPhase::Returning);
    let request = town
        .city
        .g
        .read::<WasteBook>()
        .site(site)
        .unwrap()
        .request
        .unwrap();
    assert_eq!(request.provider, Some(depot));
    assert!(!request.outcome_booked);
    town.city.remove_fixture_building(depot);
    let mut resumed = reopen(&town.city.g);
    with_state(&mut resumed, |_, fleet, waste| {
        expire_requests(fleet, waste, request.due_by);
        expire_requests(fleet, waste, request.due_by + 1);
        assert!(waste.site(site).unwrap().request.unwrap().outcome_booked);
        assert_eq!(waste.counters.removed_provider_outcomes, [0, 1, 0]);
        assert_eq!(waste.counters.unserved_unreachable, 0);
    });
}

// A one-way approach with a short direct link and a longer bypass. Install
// the second stop line only after dispatch to exercise a stale service leg.
struct Detour {
    town: Town,
    from: DirectedLaneAnchor,
    short: LaneID,
    bypass: LaneID,
    to: DirectedLaneAnchor,
}

fn stop_line(map: &mut Map, approach: LaneID) {
    use crate::map::{ApproachRole, JunctionRules};
    let lane = map.get(approach).unwrap();
    let (junction, road) = (lane.dst, lane.parent);
    map.install_junction_rules(
        junction,
        JunctionRules::new(vec![(road, ApproachRole::Yield)], vec![]).unwrap(),
    );
}

fn streets_detour(long: bool) -> Detour {
    use crate::map::RoadSegmentKind;
    let town = town(&[220.0]);
    let to = town
        .city
        .g
        .read::<GarbageFleet>()
        .depot(town.depots[0])
        .unwrap()
        .bays[0]
        .apron
        .arrival;
    let mut map = town.city.g.map_mut();
    let finish = map.get(to.lane).unwrap().src;
    let east = map.get(finish).unwrap().pos.x > 240.0;
    let z = map.environment().height(vec2(220.0, 315.0)).unwrap();
    let point = |x, y| vec3(if east { x } else { 490.0 - x }, y, z);
    let a = map.add_intersection(point(120.0, 315.0));
    let b = map.add_intersection(point(220.0, 315.0));
    let c = map.add_intersection(point(230.0, 315.0));
    let d = map.add_intersection(point(330.0, 315.0));
    // 252 intermediate junctions plus b, c, d and finish require 256 turns.
    let via = if long {
        (0..18)
            .flat_map(|col| {
                (0..14).map(move |row| {
                    let row = if col % 2 == 0 { row } else { 13 - row };
                    point(97.5 + 15.0 * col as f32, 280.0 - 10.0 * row as f32)
                })
            })
            .map(|pos| map.add_intersection(pos))
            .collect::<Vec<_>>()
    } else {
        vec![
            map.add_intersection(point(180.0, 215.0)),
            map.add_intersection(point(270.0, 215.0)),
        ]
    };
    let pattern = LanePatternBuilder::local_one_way(false)
        .sidewalks(false)
        .speed_limit(18.0)
        .build();
    let mut link = |src, dst| {
        let road = map
            .connect(src, dst, &pattern, RoadSegmentKind::Straight)
            .unwrap();
        map.get(road).unwrap().lanes_iter().next().unwrap().0
    };
    let approach = link(a, b);
    let short = link(b, c);
    link(c, d);
    link(d, finish);
    let bypass = link(b, via[0]);
    for pair in via.windows(2) {
        link(pair[0], pair[1]);
    }
    link(*via.last().unwrap(), c);
    for id in [a, b, c, d, finish].into_iter().chain(via) {
        map.try_update_intersection(id, |i| i.light_policy = crate::map::LightPolicy::NoLights)
            .unwrap();
    }
    stop_line(&mut map, approach);
    let length = map.get(short).unwrap().points.length();
    assert!(length < 6.8, "short lane length {length}");
    let from = DirectedLaneAnchor {
        lane: approach,
        offset_cm: ((map.get(approach).unwrap().points.length() - 12.0) * 100.0) as u32,
    };
    drop(map);
    Detour {
        town,
        from,
        short,
        bypass,
        to,
    }
}

#[test]
fn streets_bus_arrives_via_detour() {
    let Detour {
        mut town,
        from,
        short,
        bypass,
        to,
    } = streets_detour(false);
    let sim = &mut town.city.g;
    stop_line(&mut sim.map_mut(), short);
    let (pose, itinerary, end) = {
        let map = sim.map();
        let start = anchor_position(&map, from).unwrap();
        let dir = map.get(from.lane).unwrap().points.first_dir().unwrap();
        let it = Itinerary::route_between_lanes(
            Tick(1),
            &map,
            (from.lane, from.offset_cm as f32 / 100.0),
            (to.lane, to.offset_cm as f32 / 100.0),
        )
        .unwrap();
        assert!(it
            .get_route()
            .unwrap()
            .reversed_route
            .iter()
            .any(|t| t.kind == TraverseKind::Lane(short)));
        (
            geom::Transform::new_dir(start, dir),
            it,
            anchor_position(&map, to).unwrap(),
        )
    };
    let bus = crate::transportation::spawn_driving_vehicle(sim, VehicleKind::Bus, pose).unwrap();
    sim.world.vehicles[bus].it = itinerary;
    let mut retry = false;
    let mut detoured = false;
    for _ in 0..6000 {
        town.city.tick_fast();
        let vehicle = &town.city.g.world.vehicles[bus];
        retry |= vehicle.it.is_wait_for_reroute().is_some();
        detoured |= vehicle
            .it
            .get_travers()
            .is_some_and(|t| t.kind == TraverseKind::Lane(bypass));
        if vehicle.trans.pos.is_close(end, 0.1) {
            break;
        }
    }
    assert!(retry);
    let vehicle = &town.city.g.world.vehicles[bus];
    assert!(detoured, "bus did not take the bypass: {:?}", vehicle.it);
    assert!(vehicle.trans.pos.is_close(end, 0.1),
        "bus at {:?}, target {end:?}, speed {}, itinerary {:?}",
        vehicle.trans.pos, vehicle.speed.0, vehicle.it);
}

#[test]
fn streets_service_search_avoids_impossible_exit() {
    let Detour {
        town,
        from,
        short,
        bypass,
        to,
    } = streets_detour(false);
    stop_line(&mut town.city.g.map_mut(), short);
    let (_, route) = DriveSearch::new(from, to)
        .advance(&town.city.g.map(), &mut AccessBudget(ROUTE_WORK))
        .unwrap();
    assert!(route.iter().any(|t| t.kind == TraverseKind::Lane(bypass)));
    assert!(!route.iter().any(|t| t.kind == TraverseKind::Lane(short)));
}

#[test]
fn streets_claimed_truck_reopens_mid_retry_and_unloads() {
    claimed_truck_detour(false);
}

#[test]
fn streets_claimed_truck_reopens_after_exhausting_first_budget() {
    claimed_truck_detour(true);
}

fn claimed_truck_detour(long: bool) {
    let Detour {
        mut town,
        from,
        short,
        bypass,
        to,
    } = streets_detour(long);
    let depot = town.depots[0];
    let cargo = 19 * Q8;
    seed_pickup(&town.city.g, town.pickup, cargo);
    until(&mut town, ServiceTripPhase::Returning);
    let truck = {
        let sim = &mut town.city.g;
        let mut fleet = sim.write::<GarbageFleet>();
        let bay = &mut fleet.depots.get_mut(&depot).unwrap().bays[0];
        let trip = bay.trip.as_mut().unwrap();
        let truck = bay.truck.unwrap();
        assert_eq!(trip.onboard_q8, cargo);
        let map = sim.map();
        // A recovery can start away from the last pickup. Give the
        // fleet the current pose and let it plan and install the leg.
        trip.recover = true;
        trip.return_leg = None;
        let pose = geom::Transform::new_dir(
            anchor_position(&map, from).unwrap(),
            map.get(from.lane).unwrap().points.first_dir().unwrap(),
        );
        drop(map);
        drop(fleet);
        sim.world.vehicles[truck].trans = pose;
        sim.world.vehicles[truck].it = Itinerary::NONE;
        truck
    };
    town.city.tick_fast();
    assert!(town.city.g.world.vehicles[truck]
        .it
        .get_route()
        .unwrap()
        .reversed_route
        .iter()
        .any(|t| t.kind == TraverseKind::Lane(short)));
    stop_line(&mut town.city.g.map_mut(), short);
    for _ in 0..600 {
        town.city.tick_fast();
        if town.city.g.world.vehicles[truck]
            .it
            .is_wait_for_reroute()
            .is_some()
        {
            break;
        }
    }
    assert!(town.city.g.world.vehicles[truck]
        .it
        .is_wait_for_reroute()
        .is_some());
    let travel_limit = if long {
        let map = town.city.g.map();
        let mut search = DriveSearch::new(from, to);
        assert!(matches!(
            search.advance(&map, &mut AccessBudget(ROUTE_WORK - 1)),
            Err(AccessError::WorkLimit)
        ));
        let (ms, route) = search.advance(&map, &mut AccessBudget(ROUTE_WORK)).unwrap();
        assert_eq!(route.len(), 512);
        drop(map);
        // Wait for the fleet handoff, then spend exactly one recovery budget.
        let routed = |sim: &Simulation| {
            sim.read::<GarbageFleet>().depot(depot).unwrap().bays[0]
                .trip
                .as_ref()
                .unwrap()
                .returning_routed
        };
        if routed(&town.city.g) {
            town.city.tick_fast();
        }
        assert!(!routed(&town.city.g));
        town.city.tick_fast();
        let fleet = town.city.g.read::<GarbageFleet>();
        let trip = fleet.depot(depot).unwrap().bays[0].trip.as_ref().unwrap();
        let pending = trip.recovery_search.as_ref().unwrap();
        assert_eq!(pending.rejected.unwrap().dst, short);
        assert_eq!(trip.onboard_q8, cargo);
        2 * estimate_ticks(ms) + MOTION_TIMEOUT
    } else {
        12000
    };
    let mut resumed = reopen(&town.city.g);
    let mut schedule = Simulation::schedule();
    let mut detoured = false;
    for step in 0..travel_limit {
        town.city.tick_fast();
        resumed.tick(&mut schedule, []);
        if long && step == 0 {
            let fleet = resumed.read::<GarbageFleet>();
            let trip = fleet.depot(depot).unwrap().bays[0].trip.as_ref().unwrap();
            assert!(trip.returning_routed && trip.recovery_search.is_none());
            assert_eq!(trip.return_leg.as_ref().unwrap().reversed.len(), 512);
            assert_eq!(town.city.g.hashes(), resumed.hashes());
        }
        let Some(vehicle) = resumed.get(truck) else {
            break;
        };
        detoured |= vehicle
            .it
            .get_travers()
            .is_some_and(|t| t.kind == TraverseKind::Lane(bypass));
        if phase(&resumed, depot) == Some(ServiceTripPhase::LeavingTruck) {
            break;
        }
    }
    assert_eq!(town.city.g.hashes(), resumed.hashes());
    assert!(detoured, "truck never reached the bypass");
    assert_eq!(phase(&resumed, depot), Some(ServiceTripPhase::LeavingTruck));
    let fleet = resumed.read::<GarbageFleet>();
    let waste = resumed.read::<WasteBook>();
    assert_eq!(fleet.depot(depot).unwrap().stored_q8(), cargo);
    assert_eq!(waste.ledger(&fleet).lost_q8, 0);
    assert!(waste.ledger(&fleet).is_balanced());
}
