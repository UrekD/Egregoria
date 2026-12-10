use super::*;
use crate::map::{LanePatternBuilder, MapProject};
use crate::transportation::{spawn_driving_vehicle, VehicleKind};
use geom::{vec3, Transform};

fn street() -> (Simulation, LaneID, LaneID) {
    crate::tests::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    sim.apply_commands([&WorldCommand::MapMakeConnection {
        from: MapProject::ground(vec3(100., 200., 10.)),
        to: MapProject::ground(vec3(500., 200., 10.)),
        inter: None,
        pat: LanePatternBuilder::new().n_lanes(2).parking(false).build(),
    }]);
    let (driving, tram) = {
        let map = sim.map();
        let road = map.roads().values().next().unwrap();
        let lanes: Vec<_> = road
            .outgoing_lanes_from(road.src)
            .iter()
            .filter_map(|&(id, kind)| (kind == LaneKind::Driving).then_some(id))
            .collect();
        (lanes[0], lanes[1])
    };
    {
        let mut map = sim.map_mut();
        map.lanes[tram].kind = LaneKind::Tram;
        map.sync_tram_lane(tram);
    }
    (sim, driving, tram)
}

fn stop(sim: &mut Simulation, lane: LaneID, offset: f32, tram: bool) -> Result<StopID, Rejection> {
    let (pos, dir) = sim.map().lanes()[lane].points.point_dir_along(offset);
    let command = if tram {
        WorldCommand::TransitAddTramStop { pos, dir }
    } else {
        WorldCommand::TransitAddStop { pos, dir: dir.xy() }
    };
    let prepared = prepare_with_work(sim, &command, &mut 100_000)?;
    apply(sim, &command, prepared)?;
    Ok(sim.read::<Transit>().stops.keys().last().unwrap())
}

#[test]
fn p8_tram_service_resolves_each_lane_and_clears_removed_stops() {
    let (mut sim, driving, tram) = street();
    let bus = stop(&mut sim, driving, 80., false).unwrap();
    let tram_stop = stop(&mut sim, tram, 80., true).unwrap();
    assert_eq!(sim.read::<Transit>().stored_stop_lane(bus).unwrap().0, driving);
    assert_eq!(sim.read::<Transit>().stored_stop_lane(tram_stop).unwrap().0, tram);
    assert!(sim.read::<TramTransit>().stops.contains(&tram_stop));

    let remove = WorldCommand::TransitRemoveStop { stop: tram_stop };
    let prepared = prepare_with_work(&sim, &remove, &mut 100_000).unwrap();
    apply(&mut sim, &remove, prepared).unwrap();
    assert!(sim.read::<TramTransit>().stops.is_empty());

    let tram_stop = stop(&mut sim, tram, 100., true).unwrap();
    {
        let mut map = sim.map_mut();
        map.lanes[tram].kind = LaneKind::Driving;
        map.sync_tram_lane(tram);
    }
    on_topology_changed(&mut sim);
    assert!(!sim.read::<Transit>().stops.contains_key(tram_stop));
    assert!(sim.read::<TramTransit>().stops.is_empty());
    assert!(sim.read::<Transit>().stops.contains_key(bus));
}

#[test]
fn p8_tram_service_refuses_mixed_and_cross_mode_lines_without_mutation() {
    let (mut sim, driving, tram) = street();
    let bus = stop(&mut sim, driving, 100., false).unwrap();
    let a = stop(&mut sim, tram, 70., true).unwrap();
    let b = stop(&mut sim, tram, 150., true).unwrap();
    let line = insert_line(&mut sim.write::<Transit>(), vec![bus, bus], 0);
    let before = sim.hashes();
    for command in [
        WorldCommand::TransitCreateLine { stops: vec![bus, a] },
        WorldCommand::TransitEditLine { line, stops: vec![a, b] },
    ] {
        assert!(matches!(
            prepare_with_work(&sim, &command, &mut 100_000),
            Err(Rejection::ModeMismatch)
        ));
        assert_eq!(sim.hashes(), before);
    }
    assert!(matches!(
        prepare_with_work(
            &sim,
            &WorldCommand::TransitCreateLine { stops: vec![a, a] },
            &mut 100_000,
        ),
        Err(Rejection::InvalidConnection)
    ));
}

#[test]
fn p8_tram_service_track_cost_only_weights_tram_lanes() {
    let stock = LanePatternBuilder::new().parking(false).build();
    let mut tram = stock.clone();
    tram.lanes_forward[0].0 = LaneKind::Tram;
    tram.lanes_backward[0].0 = LaneKind::Tram;
    let stock_cost = Government::connection_cost_at_length(200., &stock).unwrap();
    let tram_cost = Government::connection_cost_at_length(200., &tram).unwrap();
    assert_eq!(tram_cost, stock_cost + Money::new_bucks(6 * 6));
}

#[test]
fn p8_tram_service_upkeep_samples_tram_only_ticks() {
    use crate::economy::accrue_transit_upkeep;
    use crate::GameTime;

    let (mut sim, _, _) = street();
    let bus = spawn_driving_vehicle(
        &mut sim,
        VehicleKind::Bus,
        Transform::new(vec3(200., 180., 0.)),
    )
    .unwrap();
    sim.world.vehicles[bus].vehicle.kind = VehicleKind::Tram;
    let line = insert_line(&mut sim.write::<Transit>(), Vec::new(), 0);
    sim.write::<Transit>().runs.insert(bus, BusRun {
        line,
        next_stop_idx: 0,
        dwell_until: None,
        leg_started: Tick(0),
        failures: 0,
    });
    sim.write::<GameTime>().tick.0 += 1;
    accrue_transit_upkeep(sim.world(), &sim.resources);
    assert_eq!(sim.read::<TramTransit>().tram_pending, 1);
}

#[test]
fn p8_tram_service_stop_validation_is_metered_and_atomic() {
    let (sim, _, tram) = street();
    let (pos, dir) = sim.map().lanes()[tram].points.point_dir_along(80.);
    let before = sim.hashes();
    let command = WorldCommand::TransitAddTramStop { pos, dir };
    assert!(matches!(
        prepare_with_work(&sim, &command, &mut 0),
        Err(Rejection::TransitWorkLimit)
    ));
    for command in [
        WorldCommand::TransitAddTramStop {
            pos,
            dir: Vec3::ZERO,
        },
        WorldCommand::TransitAddTramStop {
            pos: pos + vec3(0., 0., 3.),
            dir,
        },
    ] {
        assert!(prepare_with_work(&sim, &command, &mut 100_000).is_err());
    }
    assert_eq!(sim.hashes(), before);
}

#[test]
fn p8_tram_service_stop_limit_matches_the_overlay_limit() {
    let (mut sim, _, tram) = street();
    let (pos, dir) = sim.map().lanes()[tram].points.point_dir_along(80.);
    let mut ids = slotmapd::HopSlotMap::<StopID, ()>::default();
    sim.write::<TramTransit>().stops = (0..tram::MAX_TRAM_STOPS).map(|_| ids.insert(())).collect();
    let before = sim.hashes();
    assert!(matches!(
        prepare_with_work(
            &sim,
            &WorldCommand::TransitAddTramStop { pos, dir },
            &mut 100_000,
        ),
        Err(Rejection::TransitWorkLimit)
    ));
    assert_eq!(sim.hashes(), before);
}

#[test]
fn p8_tram_service_guard_refuses_a_berth_edit_without_mutation() {
    use crate::world_command::PrepareBudget;

    let (mut sim, _, tram) = street();
    stop(&mut sim, tram, 80., true).unwrap();
    let before = sim.hashes();
    let check = |effects, work| {
        guard_prepared_tram_edit(&sim, effects, false, &mut PrepareBudget::for_preview(work))
    };
    let tram_frontier = crate::map::TramEditEffects {
        lanes: [tram].into_iter().collect(),
        ..Default::default()
    };
    assert!(matches!(
        check(&tram_frontier, 0),
        Err(Rejection::TransitWorkLimit)
    ));
    assert!(matches!(
        check(&tram_frontier, 100_000),
        Err(Rejection::BusyConflict)
    ));
    check(&crate::map::TramEditEffects::default(), 100_000).unwrap();
    assert_eq!(sim.hashes(), before);
}

#[test]
fn p8_tram_service_upkeep_settles_one_mixed_numerator() {
    use crate::economy::{accrue_transit_upkeep, BudgetCategory};
    use crate::GameTime;
    use prototypes::TICKS_PER_HOUR;

    let (mut sim, _, _) = street();
    let line = insert_line(&mut sim.write::<Transit>(), Vec::new(), 0);
    for (x, kind) in [(200., VehicleKind::Bus), (250., VehicleKind::Tram)] {
        let vehicle = spawn_driving_vehicle(
            &mut sim,
            VehicleKind::Bus,
            Transform::new(vec3(x, 180., 0.)),
        )
        .unwrap();
        sim.world.vehicles[vehicle].vehicle.kind = kind;
        sim.write::<Transit>().runs.insert(
            vehicle,
            BusRun {
                line,
                next_stop_idx: 0,
                dwell_until: None,
                leg_started: Tick(0),
                failures: 0,
            },
        );
    }
    let balance = sim.read::<Government>().money;
    // A one-hour sample of a bus and one of a tram settles a combined 85 bucks
    // per in-game day, with the same signed rounding as a single fleet.
    let initial = sim.read::<GameTime>().tick.0;
    for tick in 1..=TICKS_PER_HOUR {
        sim.write::<GameTime>().tick = Tick(initial + tick);
        accrue_transit_upkeep(sim.world(), &sim.resources);
    }
    let expected = Money::new_inner(Money::new_bucks(85).inner() / 24);
    assert_eq!(sim.read::<Government>().money, balance - expected);
    assert_eq!(sim.read::<TramTransit>().tram_pending, 0);
    assert_eq!(
        sim.read::<Budget>().total(BudgetCategory::TransitUpkeep),
        -i128::from(expected.inner())
    );
}

pub(crate) fn service_loop() -> (Simulation, Vec<LaneID>) {
    use crate::map::{RoadSegmentKind, ROAD_Z_OFFSET};
    use geom::{vec2, PolyLine3, Spline};

    const DECK_Z: f32 = 17.0;
    crate::tests::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6043).unwrap();
    let lanes = {
        let mut map = sim.map_mut();
        let geometry: Vec<_> = (0..6)
            .map(|index| {
                let angle = index as f32 * std::f32::consts::TAU / 6.0;
                let (sin, cos) = angle.sin_cos();
                let pos = vec2(500.0 + cos * 260.0, 500.0 + sin * 260.0);
                let tangent = vec2(-sin, cos);
                (map.add_intersection(pos.z(DECK_Z)), pos, tangent)
            })
            .collect();
        let junctions: Vec<_> = geometry.iter().map(|(junction, _, _)| *junction).collect();
        let pattern = LanePatternBuilder::tram(0).unwrap();
        let roads: Vec<_> = geometry
            .iter()
            .zip(geometry.iter().cycle().skip(1))
            .map(|(&(from, start, entry), &(to, end, exit))| {
                // Junctions have straight approaches. The long span carries
                // the bend, so each tram turnout is within the curve limit.
                let a = start + 40.0 * entry;
                let b = end - 40.0 * exit;
                let chord = a.distance(b);
                let arc = Spline {
                    from: a,
                    to: b,
                    from_derivative: entry * chord,
                    to_derivative: exit * chord,
                };
                let points = std::iter::once(start)
                    .chain(arc.smart_points(0.1, 0.0, 1.0))
                    .chain(std::iter::once(end))
                    .map(|pos| pos.z(DECK_Z + ROAD_Z_OFFSET))
                    .collect();
                map.connect(from, to, &pattern, RoadSegmentKind::Arbitrary(PolyLine3::new(points)))
                    .unwrap()
            })
            .collect();
        map.finalize_import(&junctions, &roads);
        let lanes: Vec<_> = roads.iter().zip(junctions).map(|(&road, start)| {
            map.roads()[road].outgoing_lanes_from(start).iter().find(|(_, kind)| kind.is_tram()).unwrap().0
        }).collect();
        for (&first, &second) in lanes.iter().zip(lanes.iter().cycle().skip(1)) {
            let successors: Vec<_> = crate::map::tram_routes::tram_successors(&map, first).collect();
            let a = &map.lanes()[first];
            let b = &map.lanes()[second];
            let joint = &map.intersections()[a.dst];
            assert!(
                successors.contains(&second),
                "{first:?} to {second:?}: {successors:?}; joint={:?} other={:?}, turn kinds={:?}, points={:?} to {:?}, directions={:?} to {:?}",
                joint.id, b.src, joint.turns().map(|t| t.kind).collect::<Vec<_>>(),
                a.points.last(), b.points.first(), a.points.last_dir(), b.points.first_dir()
            );
        }
        lanes
    };
    (sim, lanes)
}

fn service_line(sim: &mut Simulation, first: LaneID, second: LaneID) -> LineID {
    let a = stop(sim, first, 80., true).unwrap();
    let b = stop(sim, second, 80., true).unwrap();
    let command = WorldCommand::TransitCreateLine { stops: vec![a, b] };
    let prepared = prepare_with_work(sim, &command, &mut 1_000_000).unwrap();
    apply(sim, &command, prepared).unwrap();
    let line = sim.read::<Transit>().lines.keys().last().unwrap();
    sim.write::<Transit>().lines[line].target_vehicles = 1;
    line
}

fn service_dispatch(sim: &mut Simulation) {
    let (world, resources) = sim.world_res();
    transit_dispatch_update(world, resources);
    crate::utils::scheduler::drain_commands(sim);
}

#[test]
fn p8_tram_service_live_dispatch_orders_purchases_and_retries_blocked_berths() {
    use crate::economy::BudgetCategory;
    use crate::RandProvider;
    use common::saveload::{Bincode, Encoder};

    let (mut sim, lanes) = service_loop();
    let first = service_line(&mut sim, lanes[0], lanes[1]);
    let second = service_line(&mut sim, lanes[3], lanes[4]);
    let price = ServiceMode::Tram.spec().purchase;
    sim.write::<Government>().money = Money::ZERO;
    let before = sim.hashes();
    service_dispatch(&mut sim);
    assert_eq!(sim.hashes(), before);

    let parked_pose = {
        let (pos, dir) = sim.map().lanes()[lanes[0]].points.point_dir_along(80.);
        Transform { pos, dir }
    };
    let blocker = spawn_driving_vehicle(&mut sim, VehicleKind::Bus, parked_pose).unwrap();
    sim.write::<Government>().money = price;
    let construction = sim.read::<Budget>().total(BudgetCategory::Construction);
    let mut expected: RandProvider =
        Bincode::decode(&Bincode::encode(&*sim.read::<RandProvider>()).unwrap()).unwrap();
    expected.next_f32();
    service_dispatch(&mut sim);
    assert_eq!(sim.read::<Government>().money, Money::ZERO);
    let tram = *sim.read::<Transit>().runs.keys().next().unwrap();
    assert_eq!(sim.read::<Transit>().runs[&tram].line, second);
    assert_eq!(sim.world.vehicles[tram].vehicle.max_speed_multiplier, 1.0);
    assert!(sim.read::<TramTransit>().spawn_retry.contains_key(&first));
    assert_eq!(
        Bincode::encode(&*sim.read::<RandProvider>()).unwrap(),
        Bincode::encode(&expected).unwrap(),
    );
    assert_eq!(
        sim.read::<Budget>().total(BudgetCategory::Construction),
        construction - i128::from(price.inner()),
    );

    sim.write::<ParCommandBuffer<VehicleEnt>>().kill(blocker);
    crate::utils::scheduler::drain_commands(&mut sim);
    sim.write::<Government>().money = price;
    service_dispatch(&mut sim);
    assert_eq!(sim.read::<Government>().money, price);
    sim.write::<crate::GameTime>().tick.0 += service::SPAWN_RETRY_TICKS;
    service_dispatch(&mut sim);
    assert_eq!(sim.read::<Government>().money, Money::ZERO);
    assert_eq!(sim.read::<Transit>().runs.len(), 2);

    let (mut sim, lanes) = service_loop();
    let lowest = service_line(&mut sim, lanes[0], lanes[1]);
    service_line(&mut sim, lanes[3], lanes[4]);
    sim.write::<Government>().money = price;
    service_dispatch(&mut sim);
    assert_eq!(sim.read::<Transit>().runs.values().next().unwrap().line, lowest);
}

#[test]
fn p8_tram_service_live_loop_loads_and_settles_upkeep_with_or_without_buses() {
    use crate::economy::{accrue_transit_upkeep, BudgetCategory};
    use crate::map::{TramRouteError, Traversable, TraverseDirection, TraverseKind};
    use crate::transportation::tram_grant::with_tram_snapshot_fixture;
    use crate::{SnapshotRevision, MAX_SNAPSHOT_BYTES};
    use prototypes::TICKS_PER_HOUR;

    for mixed in [false, true] {
        let (mut sim, lanes) = service_loop();
        {
            let map = sim.map();
            let from = Traversable::new(TraverseKind::Lane(lanes[0]), TraverseDirection::Forward);
            assert!(matches!(
                crate::map::tram_path(&map, from, lanes[1], &mut 1),
                Err(TramRouteError::Budget)
            ));
        }
        let line = service_line(&mut sim, lanes[0], lanes[1]);
        if mixed {
            sim.apply_commands([&WorldCommand::MapMakeConnection {
                from: MapProject::ground(vec3(100., 100., 10.)),
                to: MapProject::ground(vec3(450., 100., 10.)),
                inter: None,
                pat: LanePatternBuilder::new().parking(false).build(),
            }]);
            let driving = sim.map().nearest_lane(vec3(200., 100., 10.), LaneKind::Driving, None).unwrap();
            let bus = stop(&mut sim, driving, 80., false).unwrap();
            let command = WorldCommand::TransitCreateLine { stops: vec![bus, bus] };
            let prepared = prepare_with_work(&sim, &command, &mut 100_000).unwrap();
            apply(&mut sim, &command, prepared).unwrap();
            let bus_line = sim.read::<Transit>().lines.keys().last().unwrap();
            sim.write::<Transit>().lines[bus_line].target_vehicles = 1;
        }
        let spec = ServiceMode::Tram.spec();
        let to_boundary = TICKS_PER_HOUR / 12;
        sim.write::<crate::GameTime>().tick.0 += TICKS_PER_HOUR - to_boundary;
        let now = simulation_elapsed_ticks(&sim);
        let before = sim.hashes();
        let command = WorldCommand::TransitSetVehicles { line, n: 2 };
        assert_eq!(
            command.preview(&sim).err() == Some(Rejection::TransitNotImplemented),
            !tram_enabled()
        );
        assert_eq!(sim.hashes(), before);
        service_dispatch(&mut sim);

        let transit = sim.read::<Transit>();
        assert_eq!(transit.runs.len(), if mixed { 2 } else { 1 });
        let (&id, run) = transit.runs.iter().find(|(_, run)| run.line == line).unwrap();
        let (durations, dwell) = transit.directed_leg_times_for(line, ServiceMode::Tram).unwrap();
        let limit = to_boundary + dwell + 3 * durations[0];
        assert_eq!(run.dwell_until, Some(Tick(now.0 + spec.dwell_ticks)));
        drop(transit);
        for _ in 0..dwell / 2 {
            sim.write::<crate::GameTime>().tick.0 += 1;
            accrue_transit_upkeep(sim.world(), &sim.resources);
        }
        let encoded = sim.encode_slot(SnapshotRevision::new(1)).unwrap().into_snapshot_bytes();
        let mut loaded = with_tram_snapshot_fixture(|| Simulation::load_compressed_snapshot(&encoded, MAX_SNAPSHOT_BYTES)).unwrap();
        assert_eq!(sim.hashes(), loaded.hashes());

        let mut schedule = Simulation::schedule();
        let mut loaded_schedule = Simulation::schedule();
        let mut complete = false;
        for _ in 0..limit {
            sim.tick(&mut schedule, &[]);
            loaded.tick(&mut loaded_schedule, &[]);
            let called = sim.read::<Transit>().runs.get(&id)
                .is_some_and(|run| run.next_stop_idx == 1 && run.dwell_until.is_some());
            if called && simulation_elapsed_ticks(&sim).0 >= TICKS_PER_HOUR {
                let debit = sim.read::<Budget>().total(BudgetCategory::TransitUpkeep);
                assert!(debit < 0);
                assert_eq!(debit, loaded.read::<Budget>().total(BudgetCategory::TransitUpkeep));
                assert_eq!(sim.hashes(), loaded.hashes());
                assert!(loaded.world.vehicles[id].it.is_tram_route());
                complete = true;
                break;
            }
        }
        assert!(complete, "tram did not complete its first scheduled leg in {limit} ticks");
    }
}

#[test]
fn p8_tram_service_live_boards_ninety_and_posts_each_fare() {
    use crate::economy::BudgetCategory;
    use crate::map_dynamic::BuildingInfos;
    use crate::souls::human::{spawn_human, HumanDecisionKind};
    use crate::souls::residence::Residences;
    use crate::SoulID;

    let (mut sim, lanes) = service_loop();
    sim.apply_commands([&WorldCommand::MapMakeConnection {
        from: MapProject::ground(vec3(100., 100., 10.)),
        to: MapProject::ground(vec3(450., 100., 10.)),
        inter: None,
        pat: LanePatternBuilder::new().build(),
    }]);
    let lot = sim.map().lots().keys().next().unwrap();
    sim.apply_commands([&WorldCommand::MapBuildHouse(lot)]);
    let home = *sim.read::<Residences>().by_building.keys().next().unwrap();
    sim.write::<Residences>().by_building.get_mut(&home).unwrap().capacity = 100;

    let line = service_line(&mut sim, lanes[0], lanes[1]);
    let (first, last, from, to) = {
        let transit = sim.read::<Transit>();
        let [first, last] = transit.lines[line].stops.as_slice() else { unreachable!() };
        (*first, *last, transit.stops[*first].walk_pos, transit.stops[*last].walk_pos)
    };
    let fare = Money::new_bucks(2);
    sim.write::<Transit>().lines[line].fare = fare;
    service_dispatch(&mut sim);
    let vehicle = *sim.read::<Transit>().runs.keys().next().unwrap();

    let mut waiters = Vec::new();
    for _ in 0..91 {
        let id = spawn_human(&mut sim, home).unwrap();
        sim.write::<BuildingInfos>().get_out(home, SoulID::Human(id));
        let human = &mut sim.world.humans[id];
        let dest = Destination::Outside(to);
        human.location = Location::Outside;
        human.trans.pos = from;
        human.router.set_test_route(dest, vec![
            RoutingStep::WaitAtStop { stop: first, line, since: Tick(0) },
            RoutingStep::RideTransit { line, alight: last },
            RoutingStep::WalkTo(to),
        ]);
        human.decision.kind = HumanDecisionKind::GoTo(dest);
        waiters.push(id);
    }
    waiters.sort_unstable();
    let (world, resources) = sim.world_res();
    transit_board_update(world, resources);
    crate::utils::scheduler::drain_commands(&mut sim);
    for &id in &waiters[..90] {
        assert_eq!(sim.world.humans[id].location, Location::Transit(vehicle));
    }
    assert_eq!(sim.world.humans[waiters[90]].location, Location::Outside);
    assert_eq!(
        sim.read::<Budget>().total(BudgetCategory::TransitFares),
        90 * i128::from(fare.inner()),
    );
}

#[test]
fn p8_tram_spine_load_rejects_an_omitted_stop_overlay() {
    use crate::transportation::tram_grant::with_tram_snapshot_fixture;
    use crate::{SnapshotRevision, MAX_SNAPSHOT_BYTES};

    let (mut sim, lanes) = service_loop();
    stop(&mut sim, lanes[0], 80., true).unwrap();
    let snapshot = sim.encode_slot(SnapshotRevision::new(1)).unwrap().into_snapshot_bytes();
    let loaded = with_tram_snapshot_fixture(|| Simulation::load_compressed_snapshot(&snapshot, MAX_SNAPSHOT_BYTES)).unwrap();
    assert_eq!(sim.hashes(), loaded.hashes());

    *sim.write::<TramTransit>() = TramTransit::default();
    let invalid = sim.encode_slot(SnapshotRevision::new(2)).unwrap().into_snapshot_bytes();
    let failure = with_tram_snapshot_fixture(|| Simulation::load_compressed_snapshot(&invalid, MAX_SNAPSHOT_BYTES))
        .err().expect("unmarked tram berth must be refused");
    assert!(failure.to_string().contains("tram"), "{failure}");
}

#[test]
fn p8_tram_spine_blocked_platform_keeps_the_call_and_skipped_stop() {
    use crate::map_dynamic::BuildingInfos;
    use crate::souls::human::{spawn_human, HumanDecisionKind};
    use crate::souls::residence::Residences;
    use crate::SoulID;

    let (mut sim, lanes) = service_loop();
    WorldCommand::MapMakeConnection {
        from: MapProject::ground(vec3(100.0, 100.0, 10.0)),
        to: MapProject::ground(vec3(450.0, 100.0, 10.0)),
        inter: None,
        pat: LanePatternBuilder::new().build(),
    }.apply(&mut sim);
    let lot = sim.map().lots().keys().next().unwrap();
    WorldCommand::MapBuildHouse(lot).apply(&mut sim);
    let home = *sim.read::<Residences>().by_building.keys().next().unwrap();
    let line = service_line(&mut sim, lanes[0], lanes[1]);
    service_dispatch(&mut sim);
    let (id, current, skipped) = {
        let transit = sim.read::<Transit>();
        let id = *transit.runs.keys().next().unwrap();
        (id, transit.lines[line].stops[0], transit.lines[line].stops[1])
    };
    let (turn, walk) = {
        let map = sim.map();
        let turn = map.intersections()[map.lanes()[lanes[0]].dst].turns()
            .find(|turn| turn.kind == crate::map::TurnKind::Tram && turn.id.src == lanes[0])
            .unwrap();
        (turn.id, turn.points.first())
    };
    let rider = spawn_human(&mut sim, home).unwrap();
    sim.write::<BuildingInfos>().get_out(home, SoulID::Human(rider));
    sim.world.edit_human(rider, |human| {
        human.location = Location::Transit(id);
        let dest = Destination::Outside(walk);
        human.router.set_test_route(dest, vec![RoutingStep::RideTransit { line, alight: skipped }]);
        human.decision.kind = HumanDecisionKind::GoTo(dest);
    });
    {
        let mut transit = sim.write::<Transit>();
        transit.stops[current].walk_pos = walk;
        transit.runs.get_mut(&id).unwrap().dwell_until = Some(Tick(0));
        transit.legs.entry(id).or_default().skipped.insert(skipped);
    }

    let claim = VehicleID::default();
    sim.write::<TramTransit>().grants.reserve_fixture(&sim.map(), claim, turn, 0);
    assert!(!tram::platform_access_clear(&sim.resources, walk));
    service_dispatch(&mut sim);
    let (world, resources) = sim.world_res();
    transit_board_update(world, resources);
    assert_eq!(sim.world.humans[rider].location, Location::Transit(id));
    assert!(sim.read::<Transit>().legs[&id].skipped.contains(&skipped));

    sim.write::<TramTransit>().grants.release_all(claim);
    service_dispatch(&mut sim);
    let (world, resources) = sim.world_res();
    transit_board_update(world, resources);
    assert_eq!(sim.world.humans[rider].location, Location::Outside);
    assert_eq!(sim.read::<Transit>().runs[&id].next_stop_idx, 1);
}

#[test]
fn p8_tram_fix_line_work_is_independent_of_unrelated_lanes() {
    use crate::map::RoadSegmentKind;
    use geom::vec3;

    let (mut sim, lanes) = service_loop();
    let command = WorldCommand::TransitCreateLine {
        stops: vec![
            stop(&mut sim, lanes[0], 80.0, true).unwrap(),
            stop(&mut sim, lanes[1], 80.0, true).unwrap(),
            stop(&mut sim, lanes[2], 80.0, true).unwrap(),
        ],
    };
    let allowance = crate::map::MAX_WATER_BATCH_WORK;
    let track_lanes = sim
        .map()
        .lanes()
        .values()
        .filter(|lane| lane.kind.is_tram())
        .count();
    let mut remaining = allowance;
    prepare_with_work(&sim, &command, &mut remaining).unwrap();
    let cold_visits = sim.map().tram_routes().unwrap().lane_visits;
    {
        let mut map = sim.map_mut();
        let pattern = LanePatternBuilder::new().build();
        for i in 0..8 {
            let y = 40.0 + 20.0 * i as f32;
            let a = map.add_intersection(vec3(50.0, y, 10.0));
            let b = map.add_intersection(vec3(190.0, y, 10.0));
            let road = map.connect(a, b, &pattern, RoadSegmentKind::Straight).unwrap();
            map.finalize_import(&[a, b], &[road]);
        }
    }
    let mut exact = allowance - remaining;
    prepare_with_work(&sim, &command, &mut exact).unwrap();
    assert_eq!(exact, 0);
    assert_eq!(sim.map().tram_routes().unwrap().lane_visits, cold_visits);
    assert_eq!(cold_visits, track_lanes);
}

#[test]
fn p8_tram_spine_line_admission_matches_preview_warm_and_reloaded_worlds() {
    use crate::transportation::tram_grant::with_tram_snapshot_fixture;
    use crate::{SnapshotRevision, MAX_SNAPSHOT_BYTES};

    let (mut sim, lanes) = service_loop();
    let command = WorldCommand::TransitCreateLine {
        stops: vec![
            stop(&mut sim, lanes[0], 80.0, true).unwrap(),
            stop(&mut sim, lanes[1], 80.0, true).unwrap(),
        ],
    };
    let baseline = sim.hashes();
    let snapshot = sim.encode_slot(SnapshotRevision::new(1)).unwrap().into_snapshot_bytes();
    let reload = || with_tram_snapshot_fixture(|| Simulation::load_compressed_snapshot(&snapshot, MAX_SNAPSHOT_BYTES)).unwrap();
    let mut remaining = crate::map::MAX_WATER_BATCH_WORK;
    prepare_with_work(&sim, &command, &mut remaining).unwrap();
    let charge = crate::map::MAX_WATER_BATCH_WORK - remaining;
    for candidate in [&sim, &reload()] {
        let mut short = charge - 1;
        assert!(matches!(prepare_with_work(candidate, &command, &mut short), Err(Rejection::TransitWorkLimit)));
        let mut exact = charge;
        prepare_with_work(candidate, &command, &mut exact).unwrap();
        assert_eq!(exact, 0);
        assert_eq!(candidate.hashes(), baseline);
    }
}

#[test]
fn p8_tram_spine_occupied_teardown_releases_claims_and_reloads() {
    use crate::map_dynamic::BuildingInfos;
    use crate::souls::human::{spawn_human, HumanDecisionKind};
    use crate::souls::residence::Residences;
    use crate::transportation::tram_grant::{with_tram_snapshot_fixture, ClaimState};
    use crate::world_command::{with_tram_commands_fixture, CommandOutcomes};
    use crate::{SnapshotRevision, SoulID, MAX_SNAPSHOT_BYTES};

    let (mut sim, lanes) = service_loop();
    WorldCommand::MapMakeConnection {
        from: MapProject::ground(vec3(100.0, 100.0, 10.0)),
        to: MapProject::ground(vec3(450.0, 100.0, 10.0)),
        inter: None,
        pat: LanePatternBuilder::new().build(),
    }.apply(&mut sim);
    let lot = sim.map().lots().keys().next().unwrap();
    WorldCommand::MapBuildHouse(lot).apply(&mut sim);
    let home = *sim.read::<Residences>().by_building.keys().next().unwrap();
    sim.write::<Residences>().by_building.get_mut(&home).unwrap().capacity = 4;
    let line = service_line(&mut sim, lanes[0], lanes[1]);
    service_dispatch(&mut sim);
    let (vehicle, last, walk) = {
        let transit = sim.read::<Transit>();
        let last = transit.lines[line].stops[1];
        (*transit.runs.keys().next().unwrap(), last, transit.stops[last].walk_pos)
    };
    let aboard = spawn_human(&mut sim, home).unwrap();
    let waiter = spawn_human(&mut sim, home).unwrap();
    sim.write::<BuildingInfos>().get_out(home, SoulID::Human(aboard));
    sim.world.edit_human(aboard, |human| {
        let dest = Destination::Outside(walk);
        human.location = Location::Transit(vehicle);
        human.router.set_test_route(dest, vec![RoutingStep::RideTransit { line, alight: last }]);
        human.decision.kind = HumanDecisionKind::GoTo(dest);
    });
    let mut schedule = Simulation::schedule();
    for _ in 0..3_000 {
        sim.tick(&mut schedule, &[]);
        if sim.read::<TramTransit>().grants.claim(vehicle).is_some_and(|claim| claim.state == ClaimState::Active) {
            break;
        }
    }
    assert!(sim.read::<TramTransit>().grants.claim(vehicle).is_some_and(|claim| claim.state == ClaimState::Active));
    sim.write::<BuildingInfos>().get_out(home, SoulID::Human(waiter));
    sim.world.edit_human(waiter, |human| {
        let dest = Destination::Outside(walk);
        human.location = Location::Outside;
        human.trans.pos = walk;
        human.router.set_test_route(dest, vec![RoutingStep::WaitAtStop { stop: last, line, since: Tick(0) }]);
        human.decision.kind = HumanDecisionKind::GoTo(dest);
    });
    with_tram_commands_fixture(|| WorldCommand::TransitRemoveStop { stop: last }.apply(&mut sim));
    assert!(sim.read::<CommandOutcomes>().rejections_for(0).is_empty());
    assert!(sim.get(vehicle).is_none());
    assert!(sim.read::<TramTransit>().grants.is_empty());
    assert!(!sim.read::<TramTransit>().stops.contains(&last));
    assert_ne!(sim.world.humans[aboard].location, Location::Transit(vehicle));
    assert!(!sim.world.humans[waiter].router.references_stop(last));
    let snapshot = sim.encode_slot(SnapshotRevision::new(1)).unwrap().into_snapshot_bytes();
    let resumed = with_tram_snapshot_fixture(|| Simulation::load_compressed_snapshot(&snapshot, MAX_SNAPSHOT_BYTES)).unwrap();
    assert_eq!(sim.hashes(), resumed.hashes());
}

#[test]
fn p8_tram_spine_load_rejects_bad_berths_modes_runs_and_limits() {
    use crate::map_dynamic::BuildingInfos;
    use crate::souls::human::spawn_human;
    use crate::souls::residence::Residences;
    use crate::transportation::tram_grant::with_tram_snapshot_fixture;
    use crate::{SnapshotRevision, SoulID, MAX_SNAPSHOT_BYTES};
    use slotmapd::KeyData;

    let (mut original, lanes) = service_loop();
    WorldCommand::MapMakeConnection {
        from: MapProject::ground(vec3(100.0, 100.0, 10.0)),
        to: MapProject::ground(vec3(450.0, 100.0, 10.0)),
        inter: None,
        pat: LanePatternBuilder::new().build(),
    }.apply(&mut original);
    let lot = original.map().lots().keys().next().unwrap();
    WorldCommand::MapBuildHouse(lot).apply(&mut original);
    let home = *original.read::<Residences>().by_building.keys().next().unwrap();
    let rider = spawn_human(&mut original, home).unwrap();
    let driving = original.map().nearest_lane(vec3(200.0, 100.0, 10.0), LaneKind::Driving, None).unwrap();
    let bus_stop = stop(&mut original, driving, 80.0, false).unwrap();
    let tram_line = service_line(&mut original, lanes[0], lanes[1]);
    service_dispatch(&mut original);
    let (id, tram_stop) = {
        let transit = original.read::<Transit>();
        (*transit.runs.keys().next().unwrap(), transit.lines[tram_line].stops[0])
    };
    let bus_line = insert_line(&mut original.write::<Transit>(), vec![bus_stop, bus_stop], 1);
    service_dispatch(&mut original);
    let bus = *original.read::<Transit>().runs.iter().find(|(_, run)| run.line == bus_line).unwrap().0;
    let encode = |sim: &Simulation| sim.encode_slot(SnapshotRevision::new(1)).unwrap().into_snapshot_bytes();
    let load = |snapshot: &[u8]| with_tram_snapshot_fixture(|| Simulation::load_compressed_snapshot(snapshot, MAX_SNAPSHOT_BYTES));
    let valid = encode(&original);
    assert_eq!(load(&valid).unwrap().hashes(), original.hashes());

    for case in ["lane", "pose", "line stop", "missing run", "bus run", "call index", "route mode", "retry mode", "stop limit", "rider on bus"] {
        let mut sim = load(&valid).unwrap();
        match case {
            "lane" => sim.write::<Transit>().berths.get_mut(&tram_stop).unwrap().lane = driving,
            "pose" => sim.write::<Transit>().berths.get_mut(&tram_stop).unwrap().pos.z += 4.0,
            "line stop" => sim.write::<Transit>().lines[tram_line].stops[1] = bus_stop,
            "missing run" => { sim.write::<Transit>().runs.remove(&id); }
            "bus run" => sim.write::<Transit>().runs.get_mut(&id).unwrap().line = bus_line,
            "call index" => sim.write::<Transit>().runs.get_mut(&id).unwrap().next_stop_idx = 2,
            "route mode" => sim.world.vehicles[id].it = Itinerary::NONE,
            "retry mode" => sim.world.vehicles[id].it = Itinerary::wait_for_tram_berth(driving, 80.0),
            "stop limit" => {
                sim.write::<TramTransit>().stops.extend((1..=tram::MAX_TRAM_STOPS + 1).map(|key| {
                    StopID::from(KeyData::from_ffi((9u64 << 32) | key as u64))
                }));
            }
            "rider on bus" => {
                let walk = sim.read::<Transit>().stops[tram_stop].walk_pos;
                sim.write::<BuildingInfos>().get_out(home, SoulID::Human(rider));
                sim.world.edit_human(rider, |human| {
                    human.location = Location::Transit(bus);
                    human.router.set_test_route(Destination::Outside(walk), vec![
                        RoutingStep::RideTransit { line: tram_line, alight: tram_stop },
                    ]);
                });
            }
            _ => unreachable!(),
        }
        assert!(load(&encode(&sim)).is_err(), "accepted invalid save data for {case}");
    }
}

#[test]
fn p8_tram_fix_retarget_clears_obsolete_cooldown_before_save() {
    use crate::transportation::tram_grant::{approaching_turn, with_tram_snapshot_fixture};
    use crate::{SnapshotRevision, MAX_SNAPSHOT_BYTES};

    let (mut sim, lanes) = service_loop();
    let line = service_line(&mut sim, lanes[0], lanes[1]);
    service_dispatch(&mut sim);
    let id = *sim.read::<Transit>().runs.keys().next().unwrap();
    let first = sim.read::<Transit>().lines[line].stops[0];
    {
        let (world, resources) = sim.world_res();
        let mut transit = resources.write::<Transit>();
        let run = transit.runs.get_mut(&id).unwrap();
        run.next_stop_idx = 1;
        run.dwell_until = None;
        service::begin_leg(&mut transit, &resources.read::<Map>(), id, &mut world.vehicles[id], Tick(0), Some(first));
    }
    let turn = approaching_turn(&sim.world.vehicles[id].it).unwrap();
    sim.write::<TramTransit>().grants.reserve_fixture(&sim.map(), id, turn, 0);
    sim.write::<TramTransit>().grants.cool_fixture(id);
    let load = |sim: &Simulation| {
        let snapshot = sim.encode_slot(SnapshotRevision::new(1)).unwrap().into_snapshot_bytes();
        with_tram_snapshot_fixture(|| Simulation::load_compressed_snapshot(&snapshot, MAX_SNAPSHOT_BYTES))
    };
    assert_eq!(load(&sim).unwrap().hashes(), sim.hashes());
    let next = stop(&mut sim, lanes[0], 150.0, true).unwrap();
    let farther = stop(&mut sim, lanes[2], 80.0, true).unwrap();
    let command = WorldCommand::TransitEditLine { line, stops: vec![next, farther] };
    let prepared = prepare_with_work(&sim, &command, &mut 1_000_000).unwrap();
    apply(&mut sim, &command, prepared).unwrap();
    assert_eq!(load(&sim).unwrap().hashes(), sim.hashes());
}

#[test]
fn p8_tram_spine_load_requires_the_service_target_and_track_aligned_waypoints() {
    use crate::transportation::tram_grant::with_tram_snapshot_fixture;
    use crate::{SnapshotRevision, MAX_SNAPSHOT_BYTES};

    let (mut sim, lanes) = service_loop();
    service_line(&mut sim, lanes[0], lanes[1]);
    service_dispatch(&mut sim);
    let id = *sim.read::<Transit>().runs.keys().next().unwrap();
    let load = |sim: &Simulation| {
        let snapshot = sim.encode_slot(SnapshotRevision::new(1)).unwrap().into_snapshot_bytes();
        with_tram_snapshot_fixture(|| Simulation::load_compressed_snapshot(&snapshot, MAX_SNAPSHOT_BYTES))
    };
    assert_eq!(load(&sim).unwrap().hashes(), sim.hashes());
    let initial = sim.world.vehicles[id].it.clone();
    let initial_pos = sim.world.vehicles[id].trans.pos;
    let (target, offset) = match initial.target().unwrap() {
        ItineraryTarget::DirectedLane(lane, offset) => (lane, offset),
        _ => unreachable!(),
    };
    sim.world.vehicles[id].it = Itinerary::wait_for_tram_berth(target, offset);
    assert_eq!(load(&sim).unwrap().hashes(), sim.hashes());
    let turnout_pose = {
        let map = sim.map();
        let joint = &map.intersections()[map.lanes()[target].dst];
        let points = &joint.turns().find(|turn| turn.kind == crate::map::TurnKind::Tram
            && turn.id.src == target).unwrap().points;
        points.point_along(points.length() * 0.5)
    };
    sim.world.vehicles[id].trans.pos = turnout_pose;
    sim.world.vehicles[id].it = Itinerary::wait_for_tram_berth(target, offset);
    assert!(load(&sim).is_err(), "a retry cannot start inside the turnout");
    sim.world.vehicles[id].trans.pos = initial_pos;
    sim.world.vehicles[id].it = Itinerary::wait_for_tram_berth(lanes[2], 80.0);
    assert!(load(&sim).is_err(), "retry target on an unrelated track");

    sim.world.vehicles[id].it = initial.clone();
    let off_track = sim.world.vehicles[id].trans.pos + geom::Vec3::Z * 40.0;
    sim.world.vehicles[id].it.prepend_local_path(std::iter::once(off_track));
    assert!(load(&sim).is_err(), "local waypoint outside the installed track");

    let disconnected = {
        let map = sim.map();
        let source = &map.lanes()[lanes[2]];
        let turn = map.intersections()[source.dst].turns()
            .find(|turn| turn.kind == crate::map::TurnKind::Tram && turn.id.src == source.id)
            .unwrap().id;
        Itinerary::tram_fixture_route(&map, source.id, 80.0, Some(turn), lanes[0], 80.0).unwrap()
    };
    sim.world.vehicles[id].it = disconnected;
    assert!(load(&sim).is_err(), "turn attached to a disconnected receiving lane");
}

#[test]
fn p8_tram_service_stop_only_snapshot_and_line_limit_use_live_bounds() {
    use crate::transportation::tram_grant::with_tram_snapshot_fixture;
    use crate::{SnapshotRevision, MAX_SNAPSHOT_BYTES};

    let (mut sim, lanes) = service_loop();
    let stops = vec![
        stop(&mut sim, lanes[0], 80., true).unwrap(),
        stop(&mut sim, lanes[1], 80., true).unwrap(),
    ];
    let snapshot = sim.encode_slot(SnapshotRevision::new(1)).unwrap().into_snapshot_bytes();
    let loaded = with_tram_snapshot_fixture(|| Simulation::load_compressed_snapshot(&snapshot, MAX_SNAPSHOT_BYTES)).unwrap();
    assert_eq!(sim.hashes(), loaded.hashes());
    drop(loaded);

    for _ in 0..tram::MAX_TRAM_LINES {
        insert_line(&mut sim.write::<Transit>(), stops.clone(), 0);
    }
    tram::validate_tram_service_snapshot(&sim).unwrap();
    let before = sim.hashes();
    let command = WorldCommand::TransitCreateLine { stops: stops.clone() };
    assert!(matches!(
        prepare_with_work(&sim, &command, &mut 1_000_000),
        Err(Rejection::TransitWorkLimit)
    ));
    assert_eq!(sim.hashes(), before);
    insert_line(&mut sim.write::<Transit>(), stops, 0);
    assert!(tram::validate_tram_service_snapshot(&sim).is_err());
}

#[test]
fn p8_tram_fix_rider_index_stays_consistent_across_save_load() {
    use crate::map_dynamic::BuildingInfos;
    use crate::souls::human::{spawn_human, HumanDecisionKind};
    use crate::souls::residence::Residences;
    use crate::transportation::tram_grant::with_tram_snapshot_fixture;
    use crate::{SnapshotRevision, SoulID, MAX_SNAPSHOT_BYTES};

    // INT-T1: tram riders boarding and alighting keep the world.rs rider index
    // consistent, and the index survives a save/load round-trip.
    let (mut sim, lanes) = service_loop();
    WorldCommand::MapMakeConnection {
        from: MapProject::ground(vec3(100.0, 100.0, 10.0)),
        to: MapProject::ground(vec3(450.0, 100.0, 10.0)),
        inter: None,
        pat: LanePatternBuilder::new().build(),
    }.apply(&mut sim);
    let lot = sim.map().lots().keys().next().unwrap();
    WorldCommand::MapBuildHouse(lot).apply(&mut sim);
    let home = *sim.read::<Residences>().by_building.keys().next().unwrap();
    let line = service_line(&mut sim, lanes[0], lanes[1]);
    service_dispatch(&mut sim);
    let (vehicle, alight) = {
        let transit = sim.read::<Transit>();
        let id = *transit.runs.keys().next().unwrap();
        let last = *transit.lines[line].stops.last().unwrap();
        (id, last)
    };
    let walk = sim.read::<Transit>().stops[alight].walk_pos;

    let rider = spawn_human(&mut sim, home).unwrap();
    let alighter = spawn_human(&mut sim, home).unwrap();
    sim.write::<BuildingInfos>().get_out(home, SoulID::Human(rider));
    sim.write::<BuildingInfos>().get_out(home, SoulID::Human(alighter));
    let board = |sim: &mut Simulation, id| {
        sim.world.edit_human(id, |human| {
            human.location = Location::Transit(vehicle);
            let dest = Destination::Outside(walk);
            human.router.set_test_route(dest, vec![RoutingStep::RideTransit { line, alight }]);
            human.decision.kind = HumanDecisionKind::GoTo(dest);
        });
    };

    // The index tracks every edit made while it is clean.
    sim.world.reconcile_derived("test fixture");
    board(&mut sim, rider);
    board(&mut sim, alighter);
    let mut riders: Vec<_> = sim.world.humans.transit_riders(vehicle).collect();
    riders.sort_unstable();
    let mut aboard = vec![rider, alighter];
    aboard.sort_unstable();
    assert_eq!(riders, aboard, "boarding must index both riders");

    // Alighting removes the rider again.
    sim.world.edit_human(alighter, |human| human.location = Location::Outside);
    assert_eq!(
        sim.world.humans.transit_riders(vehicle).collect::<Vec<_>>(),
        vec![rider],
        "alighting must unindex the rider",
    );

    // The round-trip keeps location and index consistent.
    let snapshot = sim.encode_slot(SnapshotRevision::new(1)).unwrap().into_snapshot_bytes();
    let mut loaded = with_tram_snapshot_fixture(|| {
        Simulation::load_compressed_snapshot(&snapshot, MAX_SNAPSHOT_BYTES)
    }).unwrap();
    assert_eq!(loaded.hashes(), sim.hashes());
    loaded.world.reconcile_derived("test fixture");
    assert_eq!(loaded.world.humans[rider].location, Location::Transit(vehicle));
    assert_eq!(
        loaded.world.humans.transit_riders(vehicle).collect::<Vec<_>>(),
        vec![rider],
        "the reloaded rider index must match the saved riders",
    );
    assert!(!loaded.world.humans.transit_riders(vehicle).any(|id| id == alighter));
}
