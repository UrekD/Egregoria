use super::*;
use crate::map::{ApproachRole, IntersectionID, JunctionRules, LightPolicy, TurnID, TurnKind};
use crate::tests::TestCtx;
use crate::transportation::road::BODY_OVERLAP_TOLERANCE;
use crate::transportation::spawn_driving_vehicle;
use crate::Simulation;
use common::saveload::{Bincode, Encoder};
use geom::{vec3, Transform};

fn update_at(sim: &mut Simulation, tick: u64) {
    *sim.write::<GameTime>() = GameTime::new(Tick(tick));
    let (world, resources) = sim.world_res();
    crate::transportation::transport_grid_synchronize(world, resources);
    itinerary_update(world, resources);
}

#[test]
fn p7_junction_mask_stale_clamps_a_bus_before_its_nose_enters() {
    let mut ctx = TestCtx::new();
    let position = vec3(270.0, 180.0, 0.0);
    ctx.build_roads(&[vec3(70.0, 180.0, 0.0), position, vec3(470.0, 180.0, 0.0)]);
    ctx.build_roads(&[position, vec3(270.0, 390.0, 0.0)]);

    let (junction, turns) = {
        let map = ctx.g.map();
        let junction = map
            .intersections()
            .values()
            .find(|intersection| intersection.pos.xy() == position.xy())
            .unwrap();
        let turns = junction
            .turns()
            .filter(|turn| turn.kind == TurnKind::Driving)
            .map(|turn| turn.id)
            .collect::<Vec<_>>();
        (junction.id, turns)
    };
    let turn = turns[0];
    let rules = JunctionRules::new(Vec::new(), vec![turn]).unwrap();
    ctx.g.map_mut().install_junction_rules(junction, rules);
    let (entry, transform, itinerary) = {
        let map = ctx.g.map();
        let lane = map.get(turn.src).unwrap();
        let entry = lane.points.last();
        let start = lane.points.point_along(lane.points.length() - 12.0);
        let end = map.get(turn.dst).unwrap().points.point_along(30.0);
        let itinerary = Itinerary {
            kind: ItineraryKind::Route(
                Route {
                    reversed_route: vec![
                        Traversable::new(TraverseKind::Lane(turn.dst), TraverseDirection::Forward),
                        Traversable::new(TraverseKind::Turn(turn), TraverseDirection::Forward),
                    ],
                    end_pos: end,
                    cur: Traversable::new(TraverseKind::Lane(turn.src), TraverseDirection::Forward),
                    target: ItineraryTarget::DirectedLane(turn.dst, 30.0),
                },
                PathKind::Vehicle,
            ),
            reversed_local_path: vec![entry],
            ..Itinerary::default()
        };
        (
            entry,
            Transform::new_dir(start, (entry - start).normalize()),
            itinerary,
        )
    };
    let bus = spawn_driving_vehicle(&mut ctx.g, VehicleKind::Bus, transform).unwrap();
    ctx.g.world.vehicles[bus].it = itinerary;
    ctx.g.world.vehicles[bus].speed.0 = 400.0;
    let tick = ctx.g.get_tick();
    update_at(&mut ctx.g, tick + 1);
    let bus = &ctx.g.world.vehicles[bus];
    assert!(bus.trans.pos.distance(entry) >= VehicleKind::Bus.width() * 0.5);
    assert_eq!(bus.speed.0, 0.0);
    assert!(bus.it.is_wait_for_reroute().is_some());
}

fn junction_at(map: &Map, position: Vec3) -> IntersectionID {
    map.intersections()
        .values()
        .find(|inter| inter.pos.xy() == position.xy())
        .unwrap()
        .id
}

fn lane_at(map: &Map, from: Vec3, to: Vec3) -> LaneID {
    let source = junction_at(map, from);
    let destination = junction_at(map, to);
    map.lanes()
        .values()
        .find(|lane| {
            lane.kind == LaneKind::Driving && lane.src == source && lane.dst == destination
        })
        .unwrap()
        .id
}

fn forward_lane(id: LaneID) -> Traversable {
    Traversable::new(TraverseKind::Lane(id), TraverseDirection::Forward)
}

#[test]
fn p7_junction_rule_preserves_panic_at_the_opposite_end() {
    check_rule_locality(70.0, false);
    check_rule_locality(232.0, true);
}

fn check_rule_locality(origin_x: f32, short_lane: bool) {
    use crate::map::road_edit::{junction_edit_stamp, preview_junction_edit};
    use crate::transportation::road::calc_decision;
    use crate::transportation::{TransportState, TransportationGroup, Vehicle, VehicleState};
    use crate::world_command::{CommandOutcomes, PrepareBudget};
    use crate::WorldCommand;

    let mut ctx = TestCtx::new();
    let a = vec3(origin_x, 200.0, 0.0);
    let b = vec3(270.0, 200.0, 0.0);
    let c = vec3(455.0, 345.0, 0.0);
    ctx.build_roads(&[a, b, c]);
    let (junction, from, to, road, length) = {
        let map = ctx.g.map();
        let from = lane_at(&map, a, b);
        let lane = map.get(from).unwrap();
        assert!(map.junction_rules(lane.src).is_none());
        (
            lane.dst,
            from,
            lane_at(&map, b, c),
            lane.parent,
            lane.points.length(),
        )
    };
    assert_eq!(length < 36.0, short_lane, "fixture lane length {length}");
    let far = staged_vehicle(&mut ctx.g, VehicleKind::Car, from, to, length - 2.0);
    let time = GameTime::new(Tick(ctx.g.get_tick()));
    let drive = |sim: &Simulation, id| {
        let entity = &sim.world().vehicles[id];
        let mut vehicle = Vehicle {
            ang_velocity: 0.0,
            wait_time: 0.0,
            max_speed_multiplier: 1.0,
            state: VehicleState::Panicking(time.instant()),
            kind: VehicleKind::Car,
            tint: geom::Color::WHITE,
            flag: 0,
        };
        let state = TransportState {
            dir: entity.trans.dir.xy(),
            height: entity.trans.pos.z,
            radius: vehicle.kind.width() * 0.5,
            group: TransportationGroup::Vehicles,
            ..TransportState::default()
        };
        let leader = entity.trans.pos.xy() + entity.trans.dir.xy() * 1.5;
        let (speed, _) = calc_decision(
            id,
            &mut vehicle,
            &sim.map(),
            &time,
            &entity.trans,
            &state,
            &entity.it,
            [(leader, &state)].into_iter(),
        );
        (speed, matches!(vehicle.state, VehicleState::Panicking(_)))
    };
    let stock = drive(&ctx.g, far);
    assert!(stock.0 > 0.0 && stock.1);

    let rules = JunctionRules::new(vec![(road, ApproachRole::Stop)], vec![]).unwrap();
    let budget = &mut PrepareBudget::for_preview(4_194_304);
    let expected = junction_edit_stamp(&ctx.g, junction, budget).unwrap();
    let quote = preview_junction_edit(&ctx.g, junction, expected, &rules, budget)
        .unwrap()
        .quote;
    ctx.g.apply_commands([&WorldCommand::MapSetJunctionRules {
        junction,
        expected,
        rules,
        quote,
    }]);
    assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
    assert_eq!(drive(&ctx.g, far), stock);
    let near = staged_vehicle(&mut ctx.g, VehicleKind::Car, from, to, 2.0);
    assert_eq!(drive(&ctx.g, near), (0.0, false));
}

fn staged_vehicle(
    sim: &mut Simulation,
    kind: VehicleKind,
    from: LaneID,
    to: LaneID,
    before_boundary: f32,
) -> crate::VehicleID {
    try_staged_vehicle(sim, kind, from, to, before_boundary).unwrap()
}

/// Whether no vehicle stands within `clearance` metres of the spot `before_boundary`
/// metres before the end of lane `from`.
fn staging_clear(sim: &Simulation, from: LaneID, before_boundary: f32, clearance: f32) -> bool {
    let at = {
        let map = sim.map();
        let lane = map.get(from).unwrap();
        lane.points
            .point_along(lane.points.length() - before_boundary)
    };
    let grid = sim.read::<TransportGrid>();
    let occupied = grid.query_around(at.xy(), clearance).any(|(id, pos)| {
        grid.get(id).is_some_and(|(_, other)| {
            other.group == crate::transportation::TransportationGroup::Vehicles
                && (at.z - other.height).abs() <= 5.0
                && at.xy().is_close(pos, clearance)
        })
    });
    !occupied
}

fn try_staged_vehicle(
    sim: &mut Simulation,
    kind: VehicleKind,
    from: LaneID,
    to: LaneID,
    before_boundary: f32,
) -> Option<crate::VehicleID> {
    let (start, end, terminal, dir, junction) = {
        let map = sim.map();
        let lane = map.get(from).unwrap();
        let start = lane
            .points
            .point_along(lane.points.length() - before_boundary);
        let end = lane.points.last();
        let terminal = map.get(to).unwrap().points.point_along(50.0);
        (start, end, terminal, (end - start).normalize(), lane.dst)
    };
    let id = spawn_driving_vehicle(sim, kind, Transform::new_dir(start, dir))?;
    sim.world.vehicles[id].it = Itinerary {
        kind: ItineraryKind::Route(
            Route {
                reversed_route: vec![
                    forward_lane(to),
                    Traversable::new(
                        TraverseKind::Turn(TurnID::new(junction, from, to, false)),
                        TraverseDirection::Forward,
                    ),
                ],
                end_pos: terminal,
                cur: forward_lane(from),
                target: ItineraryTarget::DirectedLane(to, 50.0),
            },
            PathKind::Vehicle,
        ),
        reversed_local_path: vec![end],
        ..Itinerary::default()
    };
    Some(id)
}

#[test]
fn p7_junction_mask_replans_original_vehicle_to_physical_arrival() {
    use crate::map::road_edit::{
        junction_edit_stamp, preview_road_edit, RoadEditPreview, RoadEditRequest,
    };
    use crate::world_command::PrepareBudget;
    use crate::WorldCommand;

    let mut ctx = TestCtx::new();
    let a = vec3(80.0, 200.0, 0.0);
    let b = vec3(250.0, 200.0, 0.0);
    let c = vec3(510.0, 200.0, 0.0);
    let d = vec3(720.0, 200.0, 0.0);
    let e = vec3(300.0, 485.0, 0.0);
    let f = vec3(480.0, 485.0, 0.0);
    ctx.build_roads(&[a, b, c, d]);
    ctx.build_roads(&[b, e, f, c]);
    let (from, direct, alternate, terminal, junction, terminal_pos) = {
        let map = ctx.g.map();
        let lane = lane_at(&map, c, d);
        (
            lane_at(&map, a, b),
            lane_at(&map, b, c),
            lane_at(&map, b, e),
            lane,
            junction_at(&map, b),
            map.get(lane).unwrap().points.point_along(50.0),
        )
    };
    ctx.g
        .map_mut()
        .update_intersection(junction, |inter| inter.light_policy = LightPolicy::NoLights);
    let turn = TurnID::new(junction, from, direct, false);
    let alternate = TurnID::new(junction, from, alternate, false);
    let car = staged_vehicle(&mut ctx.g, VehicleKind::Car, from, direct, 16.0);
    let direct_exit = ctx.g.map().get(direct).unwrap().dst;
    if let ItineraryKind::Route(route, _) = &mut ctx.g.world.vehicles[car].it.kind {
        route.reversed_route.insert(
            0,
            Traversable::new(
                TraverseKind::Turn(TurnID::new(direct_exit, direct, terminal, false)),
                TraverseDirection::Forward,
            ),
        );
        route.reversed_route.insert(0, forward_lane(terminal));
        route.end_pos = terminal_pos;
        route.target = ItineraryTarget::DirectedLane(terminal, 50.0);
    }
    let rules = JunctionRules::new(vec![], vec![turn]).unwrap();
    let expected =
        junction_edit_stamp(&ctx.g, junction, &mut PrepareBudget::for_preview(10_000)).unwrap();
    let RoadEditPreview::JunctionRules(preview) = preview_road_edit(
        &ctx.g,
        &RoadEditRequest::JunctionRules {
            junction,
            expected,
            rules: rules.clone(),
        },
        &mut PrepareBudget::for_preview(10_000),
    )
    .unwrap() else {
        panic!("expected a junction preview");
    };
    let quote = preview.quote;
    ctx.g.apply_commands(&[WorldCommand::MapSetJunctionRules {
        junction,
        expected,
        rules,
        quote,
    }]);
    assert!(!ctx.g.map().allows_turn(turn));
    assert!(ctx.g.map().allows_turn(alternate));

    let start_tick = ctx.g.get_tick();
    let mut used_alternate = false;
    let mut arrived = false;
    for tick in start_tick + 1..start_tick + 6000 {
        ctx.g.world.vehicles[car].speed.0 = 14.0;
        update_at(&mut ctx.g, tick);
        let vehicle = &ctx.g.world.vehicles[car];
        let current = vehicle.it.get_travers().map(|path| path.kind);
        assert_ne!(current, Some(TraverseKind::Turn(turn)));
        used_alternate |= current == Some(TraverseKind::Turn(alternate));
        if vehicle.trans.pos.distance(terminal_pos) < 0.1 {
            arrived = true;
            break;
        }
    }
    assert!(used_alternate && arrived);
}

#[test]
fn p7_junction_receiving_and_rear_resume() {
    let mut ctx = TestCtx::new();
    let a = vec3(70.0, 200.0, 0.0);
    let b = vec3(270.0, 200.0, 0.0);
    let c = vec3(480.0, 200.0, 0.0);
    let d = vec3(270.0, 410.0, 0.0);
    ctx.build_roads(&[a, b, c]);
    ctx.build_roads(&[d, b]);
    let (junction, from, to, competing, start_egress, safe_egress, road, turn_length) = {
        let map = ctx.g.map();
        let junction = junction_at(&map, b);
        let from = lane_at(&map, a, b);
        let to = lane_at(&map, b, c);
        let competing = lane_at(&map, d, b);
        let lane = map.get(to).unwrap();
        (
            junction,
            from,
            to,
            competing,
            lane.points.point_along(6.0),
            lane.points.point_along(36.0),
            map.get(from).unwrap().parent,
            map.get(junction)
                .unwrap()
                .raw_turn(TurnID::new(junction, from, to, false))
                .unwrap()
                .points
                .length(),
        )
    };
    ctx.g
        .map_mut()
        .update_intersection(junction, |inter| inter.light_policy = LightPolicy::NoLights);
    ctx.g.map_mut().install_junction_rules(
        junction,
        JunctionRules::new(vec![(road, ApproachRole::Priority)], vec![]).unwrap(),
    );
    let bus = staged_vehicle(&mut ctx.g, VehicleKind::Bus, from, to, 9.0);
    let car = staged_vehicle(&mut ctx.g, VehicleKind::Car, competing, to, 8.0);
    let blocker = spawn_driving_vehicle(
        &mut ctx.g,
        VehicleKind::Car,
        Transform::new_dir(start_egress, Vec3::X),
    )
    .unwrap();
    ctx.g.world.vehicles[blocker].it = Itinerary {
        kind: ItineraryKind::Route(
            Route {
                reversed_route: vec![],
                end_pos: safe_egress,
                cur: forward_lane(to),
                target: ItineraryTarget::DirectedLane(to, 36.0),
            },
            PathKind::Vehicle,
        ),
        reversed_local_path: vec![safe_egress],
        ..Itinerary::default()
    };
    let tick = ctx.g.get_tick();
    ctx.g.world.vehicles[bus].speed.0 = 500.0;
    ctx.g.world.vehicles[car].speed.0 = 500.0;
    update_at(&mut ctx.g, tick + 1);
    assert_eq!(ctx.g.world.vehicles[bus].speed.0, 0.0);
    assert_eq!(ctx.g.world.vehicles[car].speed.0, 0.0);
    ctx.g.world.vehicles[blocker].trans.pos = safe_egress;
    ctx.g.world.vehicles[bus].speed.0 =
        (VehicleKind::Bus.width() * 0.5 + turn_length + 2.0) / DELTA;
    ctx.g.world.vehicles[car].speed.0 = 50.0;
    update_at(&mut ctx.g, tick + 2);
    assert_eq!(
        ctx.g.world.vehicles[bus].it.get_travers().unwrap().kind,
        TraverseKind::Lane(to)
    );
    assert_eq!(ctx.g.world.vehicles[car].speed.0, 0.0);
    let bytes = Bincode::encode(&ctx.g).unwrap();
    let mut resumed = Bincode::decode::<Simulation>(&bytes).unwrap();
    for sim in [&mut ctx.g, &mut resumed] {
        sim.world.vehicles[car].speed.0 = 100.0;
        sim.world.vehicles[bus].speed.0 = 0.0;
        update_at(sim, tick + 3);
        assert_eq!(sim.world.vehicles[car].speed.0, 0.0);
        sim.world.vehicles[bus].speed.0 = 400.0;
        sim.world.vehicles[car].speed.0 = 100.0;
        update_at(sim, tick + 4);
        assert_eq!(sim.world.vehicles[car].speed.0, 0.0);
        sim.world.vehicles[car].speed.0 = 150.0;
        update_at(sim, tick + 5);
        assert_ne!(sim.world.vehicles[car].speed.0, 0.0);
    }
    assert_eq!(
        ctx.g.world.vehicles[car].trans.pos,
        resumed.world.vehicles[car].trans.pos
    );
}

#[test]
fn p7_junction_stop_dwell_resumes_from_saved_elapsed_time() {
    let mut ctx = TestCtx::new();
    let a = vec3(70.0, 200.0, 0.0);
    let b = vec3(270.0, 200.0, 0.0);
    let c = vec3(455.0, 345.0, 0.0);
    ctx.build_roads(&[a, b, c]);
    let (junction, from, to, road, entry) = {
        let map = ctx.g.map();
        let from = lane_at(&map, a, b);
        let lane = map.get(from).unwrap();
        (
            junction_at(&map, b),
            from,
            lane_at(&map, b, c),
            lane.parent,
            lane.points.last(),
        )
    };
    ctx.g.map_mut().install_junction_rules(
        junction,
        JunctionRules::new(vec![(road, ApproachRole::Stop)], vec![]).unwrap(),
    );
    let id = staged_vehicle(&mut ctx.g, VehicleKind::Truck, from, to, 6.0);
    let tick = ctx.g.get_tick();
    ctx.g.world.vehicles[id].speed.0 = 300.0;
    update_at(&mut ctx.g, tick + 1);
    let hold = ctx.g.world.vehicles[id].trans.pos;
    assert!((hold.distance(entry) - VehicleKind::Truck.width() * 0.5).abs() < 0.001);
    assert_eq!(ctx.g.world.vehicles[id].speed.0, 0.0);
    update_at(&mut ctx.g, tick + 2);
    let bytes = Bincode::encode(&ctx.g).unwrap();
    let mut resumed = Bincode::decode::<Simulation>(&bytes).unwrap();
    for sim in [&mut ctx.g, &mut resumed] {
        sim.world.vehicles[id].speed.0 = 0.15;
        update_at(sim, tick + 3);
        assert_eq!(sim.world.vehicles[id].trans.pos, hold);
        sim.world.vehicles[id].speed.0 = 0.15;
        update_at(sim, tick + 4);
        assert_ne!(sim.world.vehicles[id].trans.pos, hold);
    }
    assert_eq!(
        ctx.g.world.vehicles[id].trans.pos,
        resumed.world.vehicles[id].trans.pos
    );
}

// A junction too crowded to sample keeps the wait clocks of the drivers still
// held at its stop line, and drops those of drivers that left it, exactly as a
// save written during the crowd and loaded afterwards does.
fn deferred_wait_clocks_match_a_loaded_save(leaves: bool) {
    use crate::transportation::put_pedestrian_in_transport_grid;

    let mut ctx = TestCtx::new();
    let a = vec3(70.0, 200.0, 0.0);
    let b = vec3(270.0, 200.0, 0.0);
    let c = vec3(455.0, 345.0, 0.0);
    ctx.build_roads(&[a, b, c]);
    let (junction, from, to, road) = {
        let map = ctx.g.map();
        let from = lane_at(&map, a, b);
        (
            junction_at(&map, b),
            from,
            lane_at(&map, b, c),
            map.get(from).unwrap().parent,
        )
    };
    ctx.g.map_mut().install_junction_rules(
        junction,
        JunctionRules::new(vec![(road, ApproachRole::Stop)], vec![]).unwrap(),
    );
    let id = staged_vehicle(&mut ctx.g, VehicleKind::Truck, from, to, 6.0);
    let tick = ctx.g.get_tick();
    ctx.g.world.vehicles[id].speed.0 = 300.0;
    update_at(&mut ctx.g, tick + 1);
    update_at(&mut ctx.g, tick + 2);
    let admission = |sim: &Simulation| Bincode::encode(&*sim.read::<JunctionAdmission>()).unwrap();
    let empty = Bincode::encode(&JunctionAdmission::default()).unwrap();
    assert_ne!(
        admission(&ctx.g),
        empty,
        "the held truck keeps a wait clock"
    );

    // More colliders than the junction samples, then the truck may leave.
    let center = ctx.g.map().get(junction).unwrap().pos;
    for _ in 0..300 {
        put_pedestrian_in_transport_grid(&mut ctx.g.write::<TransportGrid>(), center);
    }
    if leaves {
        ctx.g.world.vehicles[id].it = Itinerary::NONE;
    }
    update_at(&mut ctx.g, tick + 3);
    let bytes = Bincode::encode(&ctx.g).unwrap();
    let resumed = Bincode::decode::<Simulation>(&bytes).unwrap();
    assert_eq!(admission(&ctx.g), admission(&resumed));
    assert_eq!(admission(&ctx.g) == empty, leaves);
}

#[test]
fn p7_junction_deferred_wait_clock_survives_a_save_while_held() {
    deferred_wait_clocks_match_a_loaded_save(false);
}

#[test]
fn p7_junction_deferred_wait_clock_of_a_departed_driver_is_dropped_like_a_load() {
    deferred_wait_clocks_match_a_loaded_save(true);
}

#[test]
fn p7_junction_same_tick_walk_and_vehicle_share_the_barrier() {
    use crate::souls::human::spawn_human;

    let mut ctx = TestCtx::new();
    let a = vec3(70.0, 200.0, 0.0);
    let b = vec3(270.0, 200.0, 0.0);
    let c = vec3(480.0, 200.0, 0.0);
    let d = vec3(270.0, 410.0, 0.0);
    ctx.build_roads(&[a, b, c]);
    ctx.build_roads(&[d, b]);
    let house = ctx.build_house_near(vec3(160.0, 200.0, 0.0).xy());
    let human = spawn_human(&mut ctx.g, house).unwrap();
    let (junction, from, to, road, walker_path, walker_pos, walker_entry) = {
        let map = ctx.g.map();
        let junction = junction_at(&map, b);
        let from = lane_at(&map, a, b);
        let to = lane_at(&map, b, c);
        let road = map.get(from).unwrap().parent;
        let turn = map
            .get(junction)
            .unwrap()
            .turns()
            .find(|turn| {
                turn.kind == TurnKind::Crosswalk && map.get(turn.id.src).unwrap().parent == road
            })
            .unwrap();
        let lane = map.get(turn.id.src).unwrap();
        let direction = lane.dir_from(if lane.src == junction {
            lane.dst
        } else {
            lane.src
        });
        let entry = turn.points.first();
        let start = if direction == TraverseDirection::Forward {
            lane.points.point_along(lane.points.length() - 1.0)
        } else {
            lane.points.point_along(1.0)
        };
        let exit = map.get(turn.id.dst).unwrap();
        let terminal = exit.points.middle();
        let itinerary = Itinerary {
            kind: ItineraryKind::Route(
                Route {
                    reversed_route: vec![
                        Traversable::new(TraverseKind::Lane(exit.id), exit.dir_from(junction)),
                        Traversable::new(TraverseKind::Turn(turn.id), TraverseDirection::Forward),
                    ],
                    end_pos: terminal,
                    cur: Traversable::new(TraverseKind::Lane(lane.id), direction),
                    target: ItineraryTarget::Position(terminal),
                },
                PathKind::Pedestrian,
            ),
            reversed_local_path: vec![entry],
            ..Itinerary::default()
        };
        (junction, from, to, road, itinerary, start, entry)
    };
    ctx.g
        .map_mut()
        .update_intersection(junction, |inter| inter.light_policy = LightPolicy::NoLights);
    ctx.g.map_mut().install_junction_rules(
        junction,
        JunctionRules::new(vec![(road, ApproachRole::Priority)], vec![]).unwrap(),
    );
    let collider = crate::transportation::put_pedestrian_in_transport_grid(
        &mut ctx.g.write::<TransportGrid>(),
        walker_pos,
    );
    ctx.g.world.edit_human(human, |human| {
        human.trans.pos = walker_pos;
        human.location = Location::Outside;
        human.collider = Some(collider);
        human.it = walker_path;
        human.speed.0 = 100.0;
    });
    let car = staged_vehicle(&mut ctx.g, VehicleKind::Car, from, to, 7.0);
    ctx.g.world.vehicles[car].speed.0 = 450.0;
    let tick = ctx.g.get_tick();
    update_at(&mut ctx.g, tick + 1);
    assert_eq!(ctx.g.world.humans[human].speed.0, 0.0);
    assert!((ctx.g.world.humans[human].trans.pos.distance(walker_entry) - 0.3).abs() < 0.001);
    assert!(matches!(
        ctx.g.world.vehicles[car].it.get_travers().unwrap().kind,
        TraverseKind::Turn(_)
    ));
}

#[test]
fn p7_junction_aged_stop_precedes_fresh_priority_for_the_same_exit() {
    let mut ctx = TestCtx::new();
    let a = vec3(70.0, 200.0, 0.0);
    let b = vec3(270.0, 200.0, 0.0);
    let c = vec3(480.0, 200.0, 0.0);
    let d = vec3(270.0, 410.0, 0.0);
    ctx.build_roads(&[a, b, c]);
    ctx.build_roads(&[d, b]);
    let (junction, from, to, competing, stop_road, priority_road) = {
        let map = ctx.g.map();
        let from = lane_at(&map, a, b);
        let competing = lane_at(&map, d, b);
        (
            junction_at(&map, b),
            from,
            lane_at(&map, b, c),
            competing,
            map.get(from).unwrap().parent,
            map.get(competing).unwrap().parent,
        )
    };
    ctx.g
        .map_mut()
        .update_intersection(junction, |inter| inter.light_policy = LightPolicy::NoLights);
    ctx.g.map_mut().install_junction_rules(
        junction,
        JunctionRules::new(
            vec![
                (stop_road, ApproachRole::Stop),
                (priority_road, ApproachRole::Priority),
            ],
            vec![],
        )
        .unwrap(),
    );
    let distance = VehicleKind::Car.width() * 0.5;
    let oldest = staged_vehicle(&mut ctx.g, VehicleKind::Car, from, to, distance);
    let stopped = ctx.g.world.vehicles[oldest].trans.pos;
    let tick = ctx.g.get_tick();
    let first_aged = tick + 1 + game_secs_to_ticks(60);
    for tick in tick + 1..first_aged {
        update_at(&mut ctx.g, tick);
    }
    let younger = staged_vehicle(&mut ctx.g, VehicleKind::Car, competing, to, 9.0);
    ctx.g.world.vehicles[oldest].speed.0 = 0.15;
    ctx.g.world.vehicles[younger].speed.0 = 500.0;
    update_at(&mut ctx.g, first_aged);
    assert_ne!(ctx.g.world.vehicles[oldest].trans.pos, stopped);
    assert_eq!(ctx.g.world.vehicles[younger].speed.0, 0.0);
    assert!(ctx
        .g
        .read::<JunctionAdmission>()
        .crossing_turn(TurnID::new(junction, from, to, false)));
}

fn controlled_straight(sim: &mut TestCtx, role: ApproachRole) -> (LaneID, LaneID, TurnID) {
    let a = vec3(70.0, 200.0, 0.0);
    let b = vec3(270.0, 200.0, 0.0);
    let c = vec3(480.0, 200.0, 0.0);
    sim.build_roads(&[a, b, c]);
    sim.build_roads(&[b, vec3(270.0, 410.0, 0.0)]);
    let (from, to, junction, approach) = {
        let map = sim.g.map();
        let from = lane_at(&map, a, b);
        let incoming = map.get(from).unwrap();
        (from, lane_at(&map, b, c), incoming.dst, incoming.parent)
    };
    sim.g
        .map_mut()
        .update_intersection(junction, |inter| inter.light_policy = LightPolicy::NoLights);
    sim.g.map_mut().install_junction_rules(
        junction,
        JunctionRules::new(vec![(approach, role)], vec![]).unwrap(),
    );
    (from, to, TurnID::new(junction, from, to, false))
}

#[test]
fn p7_junction_fix_heavy_vehicles_leave_stop_from_rest() {
    for kind in [VehicleKind::Bus, VehicleKind::Truck] {
        let mut ctx = TestCtx::new();
        let (from, to, turn) = controlled_straight(&mut ctx, ApproachRole::Stop);
        let vehicle = staged_vehicle(&mut ctx.g, kind, from, to, 30.0);
        let terminal = ctx.g.map().get(to).unwrap().points.point_along(50.0);
        let mut schedule = Simulation::schedule();
        let mut crossed = false;
        for _ in 0..1500 {
            ctx.g.tick(&mut schedule, []);
            let actor = &ctx.g.world.vehicles[vehicle];
            crossed |= actor
                .it
                .get_travers()
                .is_some_and(|t| t.kind == TraverseKind::Turn(turn));
            if actor.trans.pos.distance(terminal) <= 0.05 {
                break;
            }
        }
        let actor = &ctx.g.world.vehicles[vehicle];
        assert!(
            crossed && actor.trans.pos.distance(terminal) <= 0.05,
            "{kind:?}"
        );
    }
}

#[test]
fn p7_junction_fix_physical_blocker_and_stop_spillback() {
    use crate::transportation::queue_diagnostics::{watch_spillback, QueueDiagnostics};

    let mut ctx = TestCtx::new();
    let (from, to, turn) = controlled_straight(&mut ctx, ApproachRole::Stop);
    let entrant = staged_vehicle(&mut ctx.g, VehicleKind::Bus, from, to, 8.0);
    let exit = ctx.g.map().get(to).unwrap().points.point_along(6.0);
    let blocker = spawn_driving_vehicle(
        &mut ctx.g,
        VehicleKind::Car,
        Transform::new_dir(exit, Vec3::X),
    )
    .unwrap();
    assert!(ctx.g.world.vehicles[blocker].it.get_route().is_none());
    assert!(watch_spillback(&ctx.g, turn));
    let tick = ctx.g.get_tick();
    for step in 1..=5 {
        let (world, resources) = ctx.g.world_res();
        crate::transportation::transport_grid_synchronize(world, resources);
        ctx.g.world.vehicles[entrant].speed.0 = if step == 1 { 400.0 } else { 0.15 };
        update_at(&mut ctx.g, tick + step);
        let (world, resources) = ctx.g.world_res();
        crate::transportation::queue_diagnostics::queue_diagnostics_update(world, resources);
        let counts = ctx.g.read::<QueueDiagnostics>().spillback(turn).unwrap();
        if step <= 3 {
            assert_eq!(
                counts.longest_permissive_ticks, 0,
                "Stop dwell is ineligible"
            );
        }
    }
    let counts = ctx.g.read::<QueueDiagnostics>().spillback(turn).unwrap();
    assert_eq!(
        ctx.g.world.vehicles[entrant].speed.0, 0.0,
        "route-less collider fills the exit"
    );
    assert!(
        counts.longest_permissive_ticks > 0,
        "approach hold counts toward spillback"
    );
    ctx.g.world.vehicles[blocker].trans.pos.z += 8.0;
    ctx.g.world.vehicles[entrant].speed.0 = 0.15;
    update_at(&mut ctx.g, tick + 6);
    assert!(ctx.g.world.vehicles[entrant].speed.0 > 0.0);
}

#[test]
fn p7_junction_fix_unrelated_indoor_population_does_not_block_grants() {
    let mut ctx = TestCtx::new();
    let (from, to, turn) = controlled_straight(&mut ctx, ApproachRole::Priority);
    let house = ctx.build_house_near(vec3(160.0, 200.0, 0.0).xy());
    let human = crate::souls::human::spawn_human(&mut ctx.g, house).unwrap();
    let template = Bincode::encode(&ctx.g.world.humans[human]).unwrap();
    for _ in 0..65_536 {
        ctx.g
            .world
            .insert(Bincode::decode::<crate::world::HumanEnt>(&template).unwrap());
    }
    let car = staged_vehicle(&mut ctx.g, VehicleKind::Car, from, to, 8.0);
    ctx.g.world.vehicles[car].speed.0 = 400.0;
    let (world, resources) = ctx.g.world_res();
    crate::transportation::transport_grid_synchronize(world, resources);
    let tick = ctx.g.get_tick();
    update_at(&mut ctx.g, tick + 1);
    assert_eq!(
        ctx.g.world.vehicles[car].it.get_travers().unwrap().kind,
        TraverseKind::Turn(turn)
    );
}

#[test]
fn p7_junction_fix_track_and_controller_conflict_in_both_build_orders() {
    use crate::map::road_edit::{junction_edit_stamp, preview_junction_edit};
    use crate::map::{LanePatternBuilder, MapProject};
    use crate::world_command::{CommandOutcomes, PrepareBudget};
    use crate::WorldCommand;

    for track_first in [false, true] {
        for height in [10.0, 24.0] {
            let mut ctx = TestCtx::new();
            let a = vec3(70.0, 200.0, 10.0);
            let b = vec3(270.0, 200.0, 10.0);
            let c = vec3(480.0, 200.0, 10.0);
            ctx.build_roads(&[a, b, c]);
            ctx.build_roads(&[b, vec3(270.0, 410.0, 10.0)]);
            let (junction, road) = {
                let map = ctx.g.map();
                let lane = map.get(lane_at(&map, a, b)).unwrap();
                (lane.dst, lane.parent)
            };
            ctx.g
                .map_mut()
                .update_intersection(junction, |inter| inter.light_policy = LightPolicy::NoLights);
            let track = WorldCommand::MapMakeConnection {
                from: MapProject::ground(vec3(100.0, 75.0, height)),
                to: MapProject::ground(vec3(440.0, 325.0, height)),
                inter: None,
                pat: LanePatternBuilder::new().rail(true).build(),
            };
            if track_first {
                ctx.g.apply_commands([&track]);
                assert!(ctx.g.read::<CommandOutcomes>().last.is_empty());
            }
            let rules = JunctionRules::new(vec![(road, ApproachRole::Priority)], vec![]).unwrap();
            let mut budget = PrepareBudget::for_preview(280_000);
            let expected = junction_edit_stamp(&ctx.g, junction, &mut budget).unwrap();
            let preview = preview_junction_edit(&ctx.g, junction, expected, &rules, &mut budget);
            if track_first && height == 10.0 {
                assert!(matches!(
                    preview,
                    Err(crate::world_command::Rejection::InvalidJunctionRules(
                        crate::map::JunctionRuleError::RailConflict
                    ))
                ));
                continue;
            }
            ctx.g.apply_commands([&WorldCommand::MapSetJunctionRules {
                junction,
                expected,
                rules,
                quote: preview.unwrap().quote,
            }]);
            assert!(ctx
                .g
                .read::<CommandOutcomes>()
                .junction_edit(0)
                .unwrap()
                .is_ok());
            if !track_first {
                let hashes = ctx.g.hashes();
                ctx.g.apply_commands([&track]);
                assert_eq!(
                    ctx.g.read::<CommandOutcomes>().last.is_empty(),
                    height != 10.0
                );
                if height == 10.0 {
                    assert_eq!(ctx.g.hashes(), hashes);
                }
            }
            let bytes = Bincode::encode(&ctx.g).unwrap();
            Bincode::decode::<Simulation>(&bytes).unwrap();
        }
    }
}

#[test]
fn p7_junction_fix_loaded_hold_line_claim_cannot_skip_dwell() {
    let mut ctx = TestCtx::new();
    let (from, to, turn) = controlled_straight(&mut ctx, ApproachRole::Stop);
    let vehicle = staged_vehicle(&mut ctx.g, VehicleKind::Bus, from, to, 8.0);
    let lane_end = ctx.g.map().get(from).unwrap().points.last();
    let half = VehicleKind::Bus.width() * 0.5;
    ctx.g.world.vehicles[vehicle].trans.pos = lane_end - Vec3::X * half;
    let hold = ctx.g.world.vehicles[vehicle].trans.pos;
    ctx.g
        .write::<JunctionAdmission>()
        .seed_saved_vehicle_claim(vehicle, turn, 0);
    ctx.g.write::<crate::Replay>().registry = Some(prototypes::prototypes().fingerprint());
    let bytes = Bincode::encode(&ctx.g).unwrap();
    let mut loaded = Bincode::decode::<Simulation>(&bytes).unwrap();
    assert_eq!(loaded.read::<JunctionAdmission>().crossing_count(), 0);
    let tick = loaded.get_tick();
    loaded.world.vehicles[vehicle].speed.0 = 0.15;
    update_at(&mut loaded, tick + 1);
    assert_eq!(loaded.world.vehicles[vehicle].trans.pos, hold);
}

fn roundabout_fixture(
    directions: &[f32],
    radius: f32,
    slope: bool,
) -> (TestCtx, IntersectionID, Vec<Vec3>) {
    roundabout_fixture_with_parking(directions, radius, slope, true)
}

fn roundabout_fixture_with_parking(
    directions: &[f32],
    radius: f32,
    slope: bool,
    parking: bool,
) -> (TestCtx, IntersectionID, Vec<Vec3>) {
    roundabout_fixture_with_lanes(directions, radius, slope, parking, |arm| {
        1 + (arm % 3) as u32
    })
}

/// A ring whose arm `i` carries `lanes(i)` lanes each way.
fn roundabout_fixture_with_lanes(
    directions: &[f32],
    radius: f32,
    slope: bool,
    parking: bool,
    lanes: impl Fn(usize) -> u32,
) -> (TestCtx, IntersectionID, Vec<Vec3>) {
    roundabout_fixture_with_arms(directions, radius, slope, parking, 155.0, lanes)
}

/// A ring whose arms are `arm_length` metres long.
fn roundabout_fixture_with_arms(
    directions: &[f32],
    radius: f32,
    slope: bool,
    parking: bool,
    arm_length: f32,
    lanes: impl Fn(usize) -> u32,
) -> (TestCtx, IntersectionID, Vec<Vec3>) {
    use crate::map::{LanePatternBuilder, MapProject, ProjectFilter, RoundaboutPolicy};
    use geom::Radians;

    let ctx = TestCtx::new();
    let center = vec3(260.0, 260.0, if slope { 16.0 } else { 0.0 });
    let mut ends = Vec::new();
    let mut map = ctx.g.map_mut();
    for (i, &angle) in directions.iter().enumerate() {
        let dir = Radians::from_deg(angle).vec2();
        let end = (center.xy() + dir * arm_length).z(if slope { 12.0 + dir.x * 8.0 } else { 0.0 });
        let start = map.project(center, 0.0, ProjectFilter::INTER);
        map.make_connection(
            start,
            MapProject::ground(end),
            None,
            &LanePatternBuilder::new()
                .n_lanes(lanes(i))
                .parking(parking)
                .build(),
        )
        .unwrap();
        ends.push(end);
    }
    let junction = junction_at(&map, center);
    map.update_intersection(junction, |intersection| {
        intersection.turn_policy.roundabout = Some(RoundaboutPolicy { radius });
    });
    drop(map);
    (ctx, junction, ends)
}

#[test]
fn roadtools_roundabout_keeps_tight_arm_sweeps_on_the_deck() {
    use geom::{Polygon, Segment};

    let (ctx, junction, _) = roundabout_fixture(&[0.0, 30.0, 119.0, 194.0, 279.0], 8.0, false);
    let map = ctx.g.map();
    let inter = map.get(junction).unwrap();
    let ring = inter.roundabout_geometry().unwrap();
    let asphalt: Polygon = inter
        .roads
        .iter()
        .zip(inter.roads.iter().cycle().skip(1))
        .flat_map(|(&a, &b)| {
            ring.road_corner(junction, &map.roads()[a], &map.roads()[b], false)
                .unwrap()
        })
        .map(Vec3::xy)
        .collect();
    let edges = asphalt.segments().collect::<Vec<_>>();
    for (i, &a) in edges.iter().enumerate() {
        for &b in edges.iter().skip(i + 2) {
            if a.src != b.dst {
                assert!(
                    a.intersection_point(&b).is_none(),
                    "self-intersection {a:?} {b:?}"
                );
            }
        }
    }
    for turn in inter.turns().filter(|turn| turn.kind == TurnKind::Driving) {
        for segment in turn.points.segments() {
            for step in 1..8 {
                let p = segment.src.lerp(segment.dst, step as f32 / 8.0).xy();
                assert!(asphalt.contains(p), "driving sweep outside deck at {p:?}");
                assert!(p.distance(ring.center.xy()) > ring.island_radius());
            }
            let sweep = Segment::new(segment.src.xy(), segment.dst.xy());
            assert!(
                edges.iter().all(|edge| sweep
                    .intersection_point(edge)
                    .is_none_or(|p| p.is_close(turn.points.first().xy(), 0.001)
                        || p.is_close(turn.points.last().xy(), 0.001))),
                "driving sweep crosses the curb"
            );
        }
    }
}

#[test]
fn roadtools_roundabout_leaves_room_to_exit_and_uses_stock_lights_on_fallback() {
    use crate::map::{LanePatternBuilder, MapProject, ProjectFilter, RoundaboutPolicy};

    let mut ctx = TestCtx::new();
    let center = vec3(260.0, 260.0, 0.0);
    let short = center + vec3(26.0, 0.0, 0.0);
    let long = center - vec3(155.0, 0.0, 0.0);
    let (junction, incoming, outgoing) = {
        let mut map = ctx.g.map_mut();
        for end in [center + vec3(0.0, 155.0, 0.0), long, short] {
            let start = map.project(center, 0.0, ProjectFilter::INTER);
            let pattern = LanePatternBuilder::new()
                .sidewalks(false)
                .parking(false)
                .build();
            map.make_connection(start, MapProject::ground(end), None, &pattern)
                .unwrap();
        }
        let junction = junction_at(&map, center);
        map.update_intersection(junction, |inter| {
            inter.turn_policy.roundabout = Some(RoundaboutPolicy { radius: 28.0 });
            inter.light_policy = LightPolicy::NoLights;
        });
        (
            junction,
            lane_at(&map, long, center),
            lane_at(&map, center, short),
        )
    };
    let (start, direction, itinerary) = {
        let map = ctx.g.map();
        let lane = map.get(incoming).unwrap();
        let (start, direction) = lane.points.point_dir_along(lane.points.length() - 5.0);
        let itinerary =
            Itinerary::route_to_lane(Tick(ctx.g.get_tick()), start, &map, outgoing, 1.0).unwrap();
        (start, direction, itinerary)
    };
    let vehicle = spawn_driving_vehicle(
        &mut ctx.g,
        VehicleKind::Car,
        Transform::new_dir(start, direction),
    )
    .unwrap();
    ctx.g.world.vehicles[vehicle].it = itinerary;
    for _ in 0..1600 {
        ctx.tick_fast();
        if ctx.g.world.vehicles[vehicle]
            .it
            .get_travers()
            .is_some_and(|path| path.kind == TraverseKind::Lane(outgoing))
        {
            break;
        }
    }
    assert!(
        ctx.g.world.vehicles[vehicle]
            .it
            .get_travers()
            .is_some_and(|path| path.kind == TraverseKind::Lane(outgoing)),
        "vehicle did not enter the empty short exit"
    );
    let mut map = ctx.g.map_mut();
    map.update_intersection(junction, |inter| {
        inter.turn_policy.roundabout = Some(RoundaboutPolicy { radius: 3.0 });
        inter.light_policy = LightPolicy::StopSigns;
    });
    assert!(map.get(junction).unwrap().roundabout_geometry().is_none());
    assert!(!map.is_yield_roundabout(junction));
    assert!(map.get(incoming).unwrap().control.is_stop_sign());
}

#[test]
fn roadtools_roundabout_rejects_connected_rail_in_both_edit_orders() {
    use crate::map::{LanePatternBuilder, MapProject, ProjectFilter, RoundaboutPolicy};
    use crate::world_command::WorldCommand;

    let (ctx, junction, _) = roundabout_fixture(&[0.0, 180.0], 18.0, false);
    let center = ctx.g.map().get(junction).unwrap().pos;
    let build_rail = |map: &mut Map, delta: Vec3| {
        let start = map.project(center, 0.0, ProjectFilter::INTER);
        map.try_connect(
            start,
            MapProject::ground(center + delta),
            None,
            &LanePatternBuilder::new().rail(true).build(),
        )
    };
    {
        let mut map = ctx.g.map_mut();
        assert!(build_rail(&mut map, vec3(0.0, 155.0, 0.0)).is_err());
        map.update_intersection(junction, |inter| inter.turn_policy.roundabout = None);
        build_rail(&mut map, vec3(0.0, 155.0, 0.0)).unwrap();
        build_rail(&mut map, vec3(0.0, -155.0, 0.0)).unwrap();
    }
    let mut turn = ctx.g.map().get(junction).unwrap().turn_policy;
    turn.roundabout = Some(RoundaboutPolicy { radius: 18.0 });
    let command = WorldCommand::MapUpdateIntersectionPolicy {
        inter: junction,
        turn,
        light: LightPolicy::NoLights,
    };
    assert!(
        command.preview(&ctx.g).is_err(),
        "accepted rail through the island"
    );
    let mut map = ctx.g.map_mut();
    map.update_intersection(junction, |inter| inter.turn_policy = turn);
    assert!(map.get(junction).unwrap().roundabout_geometry().is_none());
    assert!(!map.is_yield_roundabout(junction));
}

#[test]
fn roadtools_roundabout_rejects_same_deck_track_and_allows_overpasses() {
    use crate::map::{LanePatternBuilder, MapProject, RoundaboutPolicy};
    use crate::world_command::{CommandOutcomes, WorldCommand};

    for track_first in [false, true] {
        for height in [10.0, 24.0] {
            let mut ctx = TestCtx::new();
            let center = vec3(270.0, 200.0, 10.0);
            ctx.build_roads(&[vec3(70.0, 200.0, 10.0), center, vec3(480.0, 200.0, 10.0)]);
            ctx.build_roads(&[center, vec3(270.0, 410.0, 10.0)]);
            let junction = junction_at(&ctx.g.map(), center);
            let track = WorldCommand::MapMakeConnection {
                from: MapProject::ground(vec3(100.0, 75.0, height)),
                to: MapProject::ground(vec3(440.0, 325.0, height)),
                inter: None,
                pat: LanePatternBuilder::new().rail(true).build(),
            };
            if track_first {
                ctx.g.apply_commands([&track]);
                assert!(ctx.g.read::<CommandOutcomes>().last.is_empty());
            }
            let mut turn = ctx.g.map().get(junction).unwrap().turn_policy;
            turn.roundabout = Some(RoundaboutPolicy { radius: 18.0 });
            let policy = WorldCommand::MapUpdateIntersectionPolicy {
                inter: junction,
                turn,
                light: LightPolicy::NoLights,
            };
            if track_first && height == 10.0 {
                assert!(policy.preview(&ctx.g).is_err(), "accepted a crossing track");
                continue;
            }
            ctx.g.apply_commands([&policy]);
            assert!(ctx.g.read::<CommandOutcomes>().last.is_empty());
            assert!(ctx.g.map().is_yield_roundabout(junction));
            if !track_first {
                ctx.g.apply_commands([&track]);
                assert_eq!(
                    ctx.g.read::<CommandOutcomes>().last.is_empty(),
                    height != 10.0
                );
            }
        }
    }
}

#[test]
fn roadtools_roundabout_rejects_new_track_entirely_inside_its_island() {
    use crate::map::{ConnectionError, LanePatternBuilder, MapProject};

    let (ctx, junction, _) = roundabout_fixture(&[0.0, 90.0, 180.0, 270.0], 36.0, false);
    let mut map = ctx.g.map_mut();
    let center = map.get(junction).unwrap().pos;
    let pattern = LanePatternBuilder::new().rail(true).build();
    let mut connect = |height| {
        let a = MapProject::ground(center + vec3(0.0, -12.0, height));
        let b = MapProject::ground(center + vec3(0.0, 12.0, height));
        map.try_connect(a, b, None, &pattern)
    };
    assert!(matches!(
        connect(0.0),
        Err(ConnectionError::RoundaboutRailConflict)
    ));
    assert!(connect(14.0).is_ok());
}

#[test]
fn roadtools_roundabout_has_shared_ring_and_connected_sidewalks() {
    for (directions, radius, slope) in [
        (&[0.0, 180.0][..], 18.0, false),
        (&[0.0, 107.0, 218.0][..], 24.0, true),
        (&[0.0, 90.0, 180.0, 270.0][..], 36.0, false),
        (&[0.0, 38.0, 119.0, 194.0, 279.0][..], 28.0, true),
    ] {
        let (ctx, junction, _) = roundabout_fixture(directions, radius, slope);
        let map = ctx.g.map();
        let inter = map.get(junction).unwrap();
        let turns = inter.turns().collect::<Vec<_>>();
        for &id in &inter.roads {
            let road = map.get(id).unwrap();
            assert!(
                road.interface_from(junction) > radius,
                "short interface at {directions:?}"
            );
            for &(lane, kind) in road.incoming_lanes_to(junction) {
                if kind.vehicles() {
                    for &other in inter.roads.iter().filter(|&&other| other != id) {
                        assert!(turns.iter().any(|turn| turn.id.src == lane
                            && map.get(turn.id.dst).unwrap().parent == other));
                    }
                }
            }
        }

        for turn in &turns {
            let start = map.get(turn.id.src).unwrap().get_inter_node_pos(junction);
            let end = map.get(turn.id.dst).unwrap().get_inter_node_pos(junction);
            assert_eq!(turn.points.first(), start);
            assert_eq!(turn.points.last(), end);
            if matches!(turn.kind, TurnKind::Driving | TurnKind::WalkingCorner) {
                let expected = if turn.kind == TurnKind::Driving {
                    radius
                } else {
                    radius + 4.0 + LaneKind::Walking.width() * 0.5
                };
                let on_ring =
                    |point: &Vec3| (point.xy().distance(inter.pos.xy()) - expected).abs() < 0.02;
                assert!(
                    turn.points
                        .as_slice()
                        .windows(3)
                        .any(|points| points.iter().all(on_ring)),
                    "turn {:?} misses its shared ring at {directions:?}",
                    turn.id
                );
                for points in turn.points.as_slice().windows(3) {
                    let a = (points[1] - points[0]).xy();
                    let b = (points[2] - points[1]).xy();
                    assert!(
                        a.angle(b).abs() < 0.95,
                        "sharp turn in {:?} at {directions:?}",
                        turn.id
                    );
                }
            }
        }
        assert_eq!(
            turns
                .iter()
                .filter(|turn| turn.kind == TurnKind::WalkingCorner)
                .count(),
            directions.len()
        );
        assert_eq!(
            turns
                .iter()
                .filter(|turn| turn.kind == TurnKind::Crosswalk)
                .count(),
            directions.len()
        );
    }
}

#[test]
fn roadtools_roundabout_yields_to_circulating_traffic_and_clears_the_queue() {
    let (mut ctx, junction, ends) = roundabout_fixture(&[0.0, 90.0, 180.0, 270.0], 28.0, false);
    let (from, to, contender, exits) = {
        let map = ctx.g.map();
        let center = map.get(junction).unwrap().pos;
        let from = lane_at(&map, ends[0], center);
        let to = lane_at(&map, center, ends[3]);
        let contender = lane_at(&map, ends[1], center);
        let exits = ends
            .iter()
            .map(|end| lane_at(&map, center, *end))
            .collect::<Vec<_>>();
        (from, to, contender, exits)
    };
    let lead = staged_vehicle(&mut ctx.g, VehicleKind::Car, from, to, 5.0);
    ctx.g.world.vehicles[lead].speed.0 = 350.0;
    let tick = ctx.g.get_tick();
    update_at(&mut ctx.g, tick + 1);
    let lead_turn = TurnID::new(junction, from, to, false);
    assert!(ctx.g.read::<JunctionAdmission>().crossing_turn(lead_turn));
    let queued = staged_vehicle(&mut ctx.g, VehicleKind::Car, contender, to, 5.0);
    ctx.g.world.vehicles[queued].speed.0 = 350.0;
    update_at(&mut ctx.g, tick + 2);
    assert_eq!(ctx.g.world.vehicles[queued].speed.0, 0.0);

    let more = {
        let map = ctx.g.map();
        let center = map.get(junction).unwrap().pos;
        [
            lane_at(&map, ends[2], center),
            lane_at(&map, ends[3], center),
        ]
    };
    let west = staged_vehicle(&mut ctx.g, VehicleKind::Car, more[0], exits[0], 15.0);
    let south = staged_vehicle(&mut ctx.g, VehicleKind::Car, more[1], exits[1], 15.0);
    let routes = [
        (lead, to),
        (queued, to),
        (west, exits[0]),
        (south, exits[1]),
    ];
    let mut discharged = std::collections::BTreeSet::new();
    for _ in 0..3200 {
        ctx.tick_fast();
        for &(id, lane) in &routes {
            let car = &ctx.g.world.vehicles[id];
            if car
                .it
                .get_travers()
                .is_some_and(|path| path.kind == TraverseKind::Lane(lane))
            {
                discharged.insert(id);
            }
        }
        if discharged.len() == routes.len() {
            break;
        }
    }
    assert_eq!(
        discharged.len(),
        routes.len(),
        "roundabout queue failed to discharge"
    );
}

fn roundabout_hotfix_movement_only() -> crate::utils::scheduler::SeqSchedule {
    let mut schedule = Simulation::schedule();
    schedule.retain_systems(|name| {
        matches!(
            name,
            "pedestrian_decision_system"
                | "transport_grid_synchronize"
                | "vehicle_decision_system"
                | "itinerary_update"
        )
    });
    schedule
}

fn roundabout_hotfix_walker(
    sim: &mut Simulation,
    house: crate::map::BuildingID,
    position: Vec3,
    itinerary: Itinerary,
) -> crate::HumanID {
    use crate::transportation::{put_pedestrian_in_transport_grid, Location};

    let id = crate::souls::human::spawn_human(sim, house).unwrap();
    let collider = put_pedestrian_in_transport_grid(&mut sim.write::<TransportGrid>(), position);
    sim.world.edit_human(id, |human| {
        human.location = Location::Outside;
        human.trans.pos = position;
        human.it = itinerary;
        human.collider = Some(collider);
    });
    id
}

#[test]
fn roundabout_hotfix_empty_exit_crosswalk_ignores_sidewalk_traffic() {
    use crate::transportation::queue_diagnostics::{
        watch_queue, QueueDiagnostics, QueueHoldReason, QueueRevision,
    };

    let mut waits = 0;
    let mut brakes = 0;
    let mut arrival_delays = Vec::new();
    for directions in [
        &[0.0, 107.0, 218.0][..],
        &[0.0, 90.0, 180.0, 270.0],
        &[0.0, 38.0, 119.0, 194.0, 279.0],
    ] {
        let mut no_walkers_arrival = 0;
        for count in [0, 1, 20] {
            let (mut ctx, junction, ends) =
                roundabout_fixture_with_parking(directions, 24.0, false, false);
            let house = ctx.build_house_near(ends[0].xy());
            ctx.g
                .write::<crate::souls::residence::Residences>()
                .by_building
                .get_mut(&house)
                .unwrap()
                .capacity = 20;
            let mut schedule = roundabout_hotfix_movement_only();
            let (from, to, sidewalk, start, direction, destination, crossing) = {
                let map = ctx.g.map();
                let inter = map.get(junction).unwrap();
                let street = inter
                    .roads
                    .iter()
                    .map(|&id| &map.roads()[id])
                    .find(|road| road.other_end(junction) == Some(junction_at(&map, ends[0])))
                    .unwrap();
                let sidewalk = street.sidewalks(junction).outgoing.unwrap();
                let to = street
                    .outgoing_lanes_from(junction)
                    .iter()
                    .rev()
                    .find(|(_, kind)| kind.vehicles())
                    .unwrap()
                    .0;
                let lane = &map.lanes()[to];
                let from = inter
                    .turns()
                    .find(|turn| turn.id.dst == to && turn.kind == TurnKind::Driving)
                    .unwrap()
                    .id
                    .src;
                let crossing = inter
                    .crosswalks()
                    .find(|turn| turn.id.dst == sidewalk || turn.id.src == sidewalk)
                    .unwrap()
                    .points
                    .clone();
                (
                    from,
                    to,
                    sidewalk,
                    lane.points.point_along(0.5),
                    lane.points.first_dir().unwrap(),
                    lane.points.point_along(50.0),
                    crossing,
                )
            };
            let car = staged_vehicle(&mut ctx.g, VehicleKind::Bus, from, to, 8.0);
            {
                let car = &mut ctx.g.world.vehicles[car];
                car.trans = Transform::new_dir(start, direction);
                let ItineraryKind::Route(route, _) = &mut car.it.kind else {
                    unreachable!()
                };
                route.cur = forward_lane(to);
                route.reversed_route.clear();
                car.it.reversed_local_path = vec![destination];
            }
            let mut walkers = Vec::new();
            for i in 0..count {
                let (start, route) = {
                    let map = ctx.g.map();
                    let lane = &map.lanes()[sidewalk];
                    // Walk near the road-facing edge of the sidewalk, outside the zebra.
                    let roadward =
                        (map.lanes()[to].points.first() - lane.points.first()).normalize();
                    let start = lane.points.point_along(6.7 + i as f32 * 0.4) + roadward * 0.7;
                    let end = lane.points.point_along(35.0);
                    let route =
                        Itinerary::route(Tick(0), start, end, &map, PathKind::Pedestrian).unwrap();
                    assert!(route.get_route().unwrap().reversed_route.is_empty());
                    (start, route)
                };
                walkers.push(roundabout_hotfix_walker(&mut ctx.g, house, start, route));
            }
            assert!(watch_queue(&ctx.g, to));
            let mut case_waits = 0;
            let mut case_brakes = 0;
            let mut arrived_at = None;
            for tick in 1..=2_000 {
                ctx.g.tick(&mut schedule, &[]);
                let bus = &ctx.g.world.vehicles[car];
                if bus.trans.pos.is_close(destination, 0.01) {
                    arrived_at = Some(tick);
                    break;
                }
                if !bus.trans.pos.is_close(start, 15.0) {
                    continue;
                }
                assert!(walkers.iter().all(|&id| crossing
                    .project_dist2(ctx.g.world.humans[id].trans.pos)
                    > 2.0f32.powi(2)));
                let reason = ctx.g.read::<QueueDiagnostics>().recent_hold(
                    car,
                    forward_lane(to),
                    QueueRevision::current(&ctx.g.map()),
                    crate::diagnostics::elapsed_tick(&ctx.g).0,
                );
                if matches!(reason, Some(QueueHoldReason::Pedestrian(_))) {
                    case_brakes += 1;
                    case_waits += usize::from(bus.speed.0 <= 0.2);
                }
            }
            let arrived_at = arrived_at.expect("vehicle should reach its destination");
            eprintln!("arms={} sidewalk_walkers={count} empty_crosswalk_brake_ticks={case_brakes} empty_crosswalk_wait_ticks={case_waits} arrival_tick={arrived_at}", directions.len());
            if count == 0 {
                no_walkers_arrival = arrived_at;
            } else {
                arrival_delays.push(arrived_at as i32 - no_walkers_arrival as i32);
            }
            waits += case_waits;
            brakes += case_brakes;
        }
    }
    assert_eq!(
        waits, 0,
        "vehicles yielded to walkers leaving an empty exit crossing"
    );
    assert_eq!(
        brakes, 0,
        "vehicles braked for pedestrians outside the crossing"
    );
    assert_eq!(arrival_delays, [0; 6], "sidewalk traffic slowed vehicles");
}

#[test]
fn roundabout_hotfix_empty_zebras_with_live_entry_and_exit() {
    use crate::transportation::queue_diagnostics::{
        watch_queue, QueueDiagnostics, QueueHoldReason, QueueRevision,
    };

    for count in [0, 6] {
        let (mut ctx, junction, ends) =
            roundabout_fixture_with_parking(&[0.0, 90.0, 180.0, 270.0], 24.0, false, false);
        let house = ctx.build_house_near(ends[0].xy());
        ctx.g
            .write::<crate::souls::residence::Residences>()
            .by_building
            .get_mut(&house)
            .unwrap()
            .capacity = 2 * count as u32;
        let mut schedule = roundabout_hotfix_movement_only();
        let (from, to, sidewalk_out, entry, exit, destination) = {
            let map = ctx.g.map();
            let inter = map.get(junction).unwrap();
            let from = lane_at(&map, ends[1], inter.pos);
            let road = inter
                .roads
                .iter()
                .map(|&id| &map.roads()[id])
                .find(|road| road.other_end(junction) == Some(junction_at(&map, ends[0])))
                .unwrap();
            let to = road
                .outgoing_lanes_from(junction)
                .iter()
                .rev()
                .find(|(_, kind)| kind.vehicles())
                .unwrap()
                .0;
            let sidewalk_out = road.sidewalks(junction).outgoing.unwrap();
            let zebra = |lane: LaneID| {
                let sidewalk = map.roads()[map.lanes()[lane].parent]
                    .sidewalks(junction)
                    .outgoing
                    .unwrap();
                inter
                    .crosswalks()
                    .find(|turn| turn.id.src == sidewalk || turn.id.dst == sidewalk)
                    .unwrap()
                    .points
                    .clone()
            };
            (
                from,
                to,
                sidewalk_out,
                zebra(from),
                zebra(to),
                map.lanes()[to].points.point_along(50.0),
            )
        };
        let car = staged_vehicle(&mut ctx.g, VehicleKind::Bus, from, to, 18.0);
        assert!(watch_queue(&ctx.g, from));
        assert!(watch_queue(&ctx.g, to));
        let revision = QueueRevision::current(&ctx.g.map());
        let mut walkers = Vec::new();
        let mut spawned_exit_walkers = false;
        let mut holds = [0; 2];
        let mut reached = [false; 2];
        let mut arrival = None;
        for tick in 1..=5_000 {
            let on_ring_by_exit = {
                let car = &ctx.g.world.vehicles[car];
                exit.project_dist2(car.trans.pos) < 8.0f32.powi(2)
                    && car
                        .it
                        .get_travers()
                        .is_some_and(|step| matches!(step.kind, TraverseKind::Turn(_)))
            };
            if tick == 1 || (!spawned_exit_walkers && on_ring_by_exit) {
                let lane_id = if tick == 1 { from } else { to };
                let sidewalk = if tick == 1 {
                    let map = ctx.g.map();
                    map.roads()[map.lanes()[from].parent]
                        .sidewalks(junction)
                        .incoming
                        .unwrap()
                } else {
                    spawned_exit_walkers = true;
                    sidewalk_out
                };
                for i in 0..count {
                    let (start, route) = {
                        let map = ctx.g.map();
                        let walk = &map.lanes()[sidewalk];
                        let roadward = (map.lanes()[lane_id].get_inter_node_pos(junction)
                            - walk.get_inter_node_pos(junction))
                        .normalize();
                        let offset = if tick == 1 { 7.5 } else { 6.7 } + i as f32 * 0.4;
                        let at = |distance| {
                            walk.points.point_along(if walk.src == junction {
                                distance
                            } else {
                                walk.points.length() - distance
                            })
                        };
                        let start = at(offset) + roadward * 0.7;
                        (
                            start,
                            Itinerary::route(Tick(0), start, at(40.0), &map, PathKind::Pedestrian)
                                .unwrap(),
                        )
                    };
                    walkers.push(roundabout_hotfix_walker(&mut ctx.g, house, start, route));
                }
            }
            ctx.g.tick(&mut schedule, &[]);
            let bus = &ctx.g.world.vehicles[car];
            if bus.trans.pos.is_close(destination, 0.01) {
                arrival = Some(tick);
                break;
            }
            let Some(&traversal) = bus.it.get_travers() else {
                continue;
            };
            let reason = ctx.g.read::<QueueDiagnostics>().recent_hold(
                car,
                traversal,
                revision,
                ctx.g.get_tick(),
            );
            for (i, zebra) in [&entry, &exit].into_iter().enumerate() {
                if zebra.project_dist2(bus.trans.pos) > 15.0f32.powi(2) {
                    continue;
                }
                assert!(walkers
                    .iter()
                    .all(|&id| zebra.project_dist2(ctx.g.world.humans[id].trans.pos)
                        > 2.0f32.powi(2)));
                reached[i] = true;
                holds[i] += usize::from(matches!(
                    reason,
                    Some(QueueHoldReason::Pedestrian(_) | QueueHoldReason::Conflict(None))
                ));
            }
        }
        assert_eq!(reached, [true, true]);
        eprintln!("live_zebras sidewalk_walkers={count} entry_and_exit_hold_ticks={holds:?} arrival={arrival:?}");
        assert!(arrival.is_some());
        assert_eq!(
            holds,
            [0, 0],
            "empty zebras held a bus on its original route"
        );
    }
}

#[test]
fn roundabout_hotfix_brakes_for_a_walker_heading_across_the_approach() {
    use crate::transportation::{road::calc_decision, TransportState, TransportationGroup};

    let (mut ctx, junction, ends) =
        roundabout_fixture_with_parking(&[0.0, 90.0, 180.0, 270.0], 24.0, false, false);
    let (from, to) = {
        let map = ctx.g.map();
        let center = map.get(junction).unwrap().pos;
        (
            lane_at(&map, ends[0], center),
            lane_at(&map, center, ends[1]),
        )
    };
    let id = staged_vehicle(&mut ctx.g, VehicleKind::Car, from, to, 15.0);
    let map = ctx.g.resources.read::<crate::map::Map>();
    let car = &mut ctx.g.world.vehicles[id];
    let forward = car.trans.dir.xy();
    let cross = forward.perpendicular();
    let position = car.trans.pos.xy() + 5.0 * forward + 3.8 * cross;
    let state = TransportState {
        dir: forward,
        speed: 9.0,
        radius: VehicleKind::Car.width() * 0.5,
        height: car.trans.pos.z,
        group: TransportationGroup::Vehicles,
        ..TransportState::default()
    };
    let mut walker = TransportState {
        dir: -cross,
        speed: 1.6,
        radius: 0.3,
        height: car.trans.pos.z,
        group: TransportationGroup::Pedestrians,
        ..TransportState::default()
    };
    let speed = |vehicle: &mut crate::transportation::Vehicle, walker: &TransportState| {
        calc_decision(
            id,
            vehicle,
            &map,
            &GameTime::new(Tick(0)),
            &car.trans,
            &state,
            &car.it,
            [(position, walker)].into_iter(),
        )
        .0
    };
    assert_eq!(speed(&mut car.vehicle, &walker), 0.0);
    walker.dir = cross;
    assert!(speed(&mut car.vehicle, &walker) > 0.0);
}

#[test]
fn roundabout_hotfix_keeps_ordinary_zebra_braking_on_a_short_arm() {
    use crate::map::RoundaboutPolicy;
    use crate::transportation::{road::calc_decision, TransportState, TransportationGroup};

    let mut ctx = TestCtx::new();
    let center = vec3(260.0, 260.0, 0.0);
    let ordinary = vec3(315.0, 260.0, 0.0);
    let west = vec3(105.0, 260.0, 0.0);
    let east = vec3(450.0, 260.0, 0.0);
    ctx.build_roads(&[west, center, ordinary, east]);
    ctx.build_roads(&[center, vec3(260.0, 105.0, 0.0)]);
    ctx.build_roads(&[ordinary, vec3(315.0, 420.0, 0.0)]);
    let (roundabout, junction) = {
        let map = ctx.g.map();
        (junction_at(&map, center), junction_at(&map, ordinary))
    };
    ctx.g.map_mut().update_intersection(roundabout, |inter| {
        inter.turn_policy.roundabout = Some(RoundaboutPolicy { radius: 18.0 });
    });
    ctx.g.map_mut().update_intersection(junction, |inter| {
        inter.light_policy = LightPolicy::NoLights;
    });
    let (from, to, start, forward, walker_position) = {
        let map = ctx.g.map();
        assert!(map.is_yield_roundabout(roundabout));
        let from = lane_at(&map, center, ordinary);
        let to = lane_at(&map, ordinary, east);
        let arm = &map.lanes()[from];
        let start = arm.points.point_along(arm.points.length() * 0.45);
        let forward = arm.points.last_dir().unwrap();
        let position = arm.points.last() + forward.xy().perpendicular().z0() * 2.3;
        assert!(start.is_close(arm.points.first(), 24.0));
        assert!(map
            .get(junction)
            .unwrap()
            .crosswalks()
            .any(|zebra| zebra.points.project_dist2(position) < 0.05));
        (from, to, start, forward, position)
    };
    let id = staged_vehicle(&mut ctx.g, VehicleKind::Car, from, to, 5.0);
    let map = ctx.g.resources.read::<crate::map::Map>();
    let car = &mut ctx.g.world.vehicles[id];
    car.trans = Transform::new_dir(start, forward);
    let state = TransportState {
        dir: forward.xy(),
        speed: 12.0,
        radius: VehicleKind::Car.width() * 0.5,
        height: start.z,
        group: TransportationGroup::Vehicles,
        ..TransportState::default()
    };
    let walker = TransportState {
        radius: 0.3,
        height: walker_position.z,
        group: TransportationGroup::Pedestrians,
        ..TransportState::default()
    };
    let (clear, _) = calc_decision(
        id,
        &mut car.vehicle,
        &map,
        &GameTime::new(Tick(0)),
        &car.trans,
        &state,
        &car.it,
        std::iter::empty(),
    );
    assert!(
        clear > 0.0,
        "the empty ordinary approach should remain open"
    );
    let (desired, _) = calc_decision(
        id,
        &mut car.vehicle,
        &map,
        &GameTime::new(Tick(0)),
        &car.trans,
        &state,
        &car.it,
        [(walker_position.xy(), &walker)].into_iter(),
    );
    assert_eq!(
        desired, 0.0,
        "roundabout filtering reached the ordinary zebra"
    );
}

#[test]
fn roundabout_hotfix_mid_ring_ignores_walkers_outside_the_driving_path() {
    use crate::transportation::{road::calc_decision, TransportState, TransportationGroup};

    let (mut ctx, junction, _) = roundabout_fixture(&[0.0, 90.0, 180.0, 270.0], 28.0, false);
    let (turn, points) = {
        let map = ctx.g.map();
        let turn = map
            .get(junction)
            .unwrap()
            .turns()
            .filter(|turn| turn.kind == TurnKind::Driving)
            .max_by_key(|turn| ordered_float::OrderedFloat(turn.points.length()))
            .unwrap();
        (turn.id, turn.points.clone())
    };
    let id = staged_vehicle(&mut ctx.g, VehicleKind::Car, turn.src, turn.dst, 7.0);
    let map = ctx.g.resources.read::<crate::map::Map>();
    let car = &mut ctx.g.world.vehicles[id];
    let i = points.len() / 2;
    let forward = (points.as_slice()[i + 1] - points.as_slice()[i]).normalize();
    let position = points.as_slice()[i];
    assert!(
        position
            .distance(points.first())
            .min(position.distance(points.last()))
            > 12.0
    );
    car.trans = Transform::new_dir(position, forward);
    let ItineraryKind::Route(route, _) = &mut car.it.kind else {
        unreachable!()
    };
    route.cur = Traversable::new(TraverseKind::Turn(turn), TraverseDirection::Forward);
    route.reversed_route.pop();
    car.it.reversed_local_path = points.as_slice()[i + 1..].iter().rev().copied().collect();
    let outward = (position - map.get(junction).unwrap().pos).xy().normalize();
    let target = car.trans.pos.xy() + 6.0 * forward.xy() + 4.0 * outward;
    let state = TransportState {
        dir: forward.xy(),
        speed: 9.0,
        radius: VehicleKind::Car.width() * 0.5,
        height: position.z,
        group: TransportationGroup::Vehicles,
        ..TransportState::default()
    };
    let walker = TransportState {
        dir: forward.xy(),
        speed: 1.2,
        radius: 0.3,
        height: position.z,
        group: TransportationGroup::Pedestrians,
        ..TransportState::default()
    };
    let (desired, _) = calc_decision(
        id,
        &mut car.vehicle,
        &map,
        &GameTime::new(Tick(0)),
        &car.trans,
        &state,
        &car.it,
        [(target, &walker)].into_iter(),
    );
    assert!(desired > 0.0, "a sidewalk walker braked a circulating car");
}

#[test]
fn roundabout_hotfix_approach_yields_to_routed_crosswalk_walker() {
    for already_crossing in [false, true] {
        roundabout_hotfix_routed_crosswalk_walker(already_crossing);
    }
}

fn roundabout_hotfix_routed_crosswalk_walker(already_crossing: bool) {
    let (mut ctx, junction, ends) =
        roundabout_fixture_with_parking(&[0.0, 107.0, 218.0], 24.0, false, false);
    let mut schedule = roundabout_hotfix_movement_only();
    let house = ctx.build_house_near(ends[0].xy());
    let (turn, crossing, start, destination, route, car_destination) = {
        let map = ctx.g.map();
        let inter = map.get(junction).unwrap();
        let turn = inter
            .turns()
            .find(|turn| turn.kind == TurnKind::Driving)
            .unwrap()
            .id;
        let road = &map.roads()[map.lanes()[turn.src].parent];
        let sidewalk = road.sidewalks(junction).incoming.unwrap();
        let crossing = inter
            .crosswalks()
            .find(|turn| turn.id.src == sidewalk || turn.id.dst == sidewalk)
            .unwrap()
            .id;
        let at_curb = |lane: LaneID, distance: f32| {
            let lane = &map.lanes()[lane];
            let offset = if lane.src == junction {
                distance
            } else {
                lane.points.length() - distance
            };
            lane.points.point_along(offset)
        };
        let start = at_curb(crossing.src, 0.5);
        let destination = at_curb(crossing.dst, 5.0);
        let route =
            Itinerary::route(Tick(0), start, destination, &map, PathKind::Pedestrian).unwrap();
        assert!(route
            .get_route()
            .unwrap()
            .reversed_route
            .iter()
            .any(|step| step.kind == TraverseKind::Turn(crossing)));
        (
            turn,
            crossing,
            start,
            destination,
            route,
            map.lanes()[turn.dst].points.point_along(50.0),
        )
    };
    let walker = roundabout_hotfix_walker(&mut ctx.g, house, start, route);
    if already_crossing {
        for _ in 0..4_000 {
            ctx.g.tick(&mut schedule, &[]);
            if ctx.g.read::<JunctionAdmission>().crossing_turn(crossing) {
                break;
            }
        }
        assert!(ctx.g.read::<JunctionAdmission>().crossing_turn(crossing));
    }
    let bus = staged_vehicle(&mut ctx.g, VehicleKind::Bus, turn.src, turn.dst, 14.0);
    let entry = ctx.g.map().lanes()[turn.src].points.last();
    let heading = ctx.g.map().lanes()[turn.src].points.last_dir().unwrap();
    let clearance = 1.3;
    let mut minimum_gap = f32::INFINITY;
    let mut yielded = false;
    for _ in 0..4_000 {
        ctx.g.tick(&mut schedule, &[]);
        let vehicle = &ctx.g.world.vehicles[bus];
        let pedestrian = ctx.g.world.humans[walker].trans.pos;
        let body = vehicle.trans.dir * (VehicleKind::Bus.width() * 0.5 - 1.0);
        let footprint = geom::Segment3::new(vehicle.trans.pos - body, vehicle.trans.pos + body);
        let gap = footprint.project(pedestrian).distance(pedestrian);
        minimum_gap = minimum_gap.min(gap);
        assert!(
            gap >= clearance,
            "crossing pedestrian touched the bus body at {pedestrian:?}, gap {gap}"
        );
        let approach = (entry - vehicle.trans.pos).dot(heading);
        if ctx.g.read::<JunctionAdmission>().crossing_turn(crossing) {
            yielded |= vehicle.speed.0 <= 0.2 && (0.0..=8.0).contains(&approach);
        }
        if vehicle.trans.pos.is_close(car_destination, 0.01)
            && ctx.g.world.humans[walker]
                .trans
                .pos
                .is_close(destination, 0.01)
        {
            assert!(
                !already_crossing || yielded,
                "the bus never yielded to the routed pedestrian, minimum axis gap {minimum_gap}"
            );
            return;
        }
    }
    panic!("the bus or pedestrian failed to clear the crossing");
}

#[test]
fn roundabout_hotfix_releases_the_cleared_half_of_a_crosswalk() {
    let (mut ctx, junction, ends) = roundabout_fixture(&[0.0, 107.0, 218.0], 24.0, false);
    let house = ctx.build_house_near(ends[0].xy());
    roundabout_releases_the_cleared_half(&mut ctx, junction, &ends, house, false);
}

#[test]
fn roundabout_hotfix_keeps_crosswalk_clear_during_corner_handoff() {
    let (mut ctx, junction, ends) = roundabout_fixture(&[0.0, 107.0, 218.0], 24.0, false);
    let house = ctx.build_house_near(ends[0].xy());
    roundabout_releases_the_cleared_half(&mut ctx, junction, &ends, house, true);
}

fn roundabout_releases_the_cleared_half(
    ctx: &mut TestCtx,
    junction: IntersectionID,
    ends: &[Vec3],
    house: crate::map::BuildingID,
    handoff: bool,
) {
    let (turn, crossing, position, mut itinerary, corner) = {
        let map = ctx.g.map();
        let inter = &map.intersections()[junction];
        let from = lane_at(&map, ends[0], inter.pos);
        let to = lane_at(&map, inter.pos, ends[1]);
        let turn = TurnID::new(junction, from, to, false);
        let entry = inter.find_turn(turn).unwrap().points.first();
        let crossing = inter
            .crosswalks()
            .min_by_key(|walk| ordered_float::OrderedFloat(walk.points.project_dist2(entry)))
            .unwrap();
        let first = crossing.points.first();
        let last = crossing.points.last();
        let (direction, curb) = if first.distance2(entry) < last.distance2(entry) {
            (TraverseDirection::Forward, last)
        } else {
            (TraverseDirection::Backward, first)
        };
        let position = curb + (crossing.points.middle() - curb).normalize() * 0.5;
        let active = Traversable::new(TraverseKind::Turn(crossing.id), direction);
        let curb_lane = active.destination_lane();
        let corner = inter
            .turns()
            .find(|turn| {
                turn.kind == TurnKind::WalkingCorner
                    && (turn.id.src == curb_lane
                        || (turn.id.bidirectional && turn.id.dst == curb_lane))
            })
            .map(|turn| {
                Traversable::new(
                    TraverseKind::Turn(turn.id),
                    if turn.id.src == curb_lane {
                        TraverseDirection::Forward
                    } else {
                        TraverseDirection::Backward
                    },
                )
            })
            .unwrap();
        let itinerary = Itinerary {
            kind: ItineraryKind::Route(
                Route {
                    reversed_route: Vec::new(),
                    end_pos: curb,
                    cur: active,
                    target: ItineraryTarget::Position(curb),
                },
                PathKind::Pedestrian,
            ),
            reversed_local_path: vec![curb],
            ..Itinerary::default()
        };
        (turn, crossing.id, position, itinerary, corner)
    };
    if handoff {
        let ItineraryKind::Route(route, _) = &mut itinerary.kind else {
            unreachable!()
        };
        route.reversed_route.push(corner);
        let map = ctx.g.map();
        route.end_pos = corner.raw_points(&map).unwrap().point_along(5.0);
        route.target = ItineraryTarget::Position(route.end_pos);
        drop(map);
        let duplicate = {
            let route = itinerary.get_route().unwrap();
            Itinerary {
                kind: ItineraryKind::Route(
                    Route {
                        reversed_route: route.reversed_route.clone(),
                        end_pos: route.end_pos,
                        cur: route.cur,
                        target: route.target,
                    },
                    PathKind::Pedestrian,
                ),
                reversed_local_path: itinerary.reversed_local_path.clone(),
                ..Itinerary::default()
            }
        };
        let walking = roundabout_hotfix_walker(&mut ctx.g, house, position, itinerary);
        let tail = roundabout_hotfix_walker(&mut ctx.g, house, position, duplicate);
        ctx.g.world.edit_human(tail, |walker| walker.speed.0 = 30.0);
        update_at(&mut ctx.g, 1);
        assert_eq!(ctx.g.world.humans[tail].it.get_travers(), Some(&corner));
        assert!(ctx.g.read::<JunctionAdmission>().crossing_turn(crossing));
        // Check both combinations that used to restore the full sweep.
        assert_ne!(ctx.g.world.humans[walking].it.get_travers(), Some(&corner));
    } else {
        roundabout_hotfix_walker(&mut ctx.g, house, position, itinerary);
    }
    let car = staged_vehicle(&mut ctx.g, VehicleKind::Car, turn.src, turn.dst, 2.3);
    ctx.g.world.vehicles[car].speed.0 = 5.0;
    let tick = u64::from(handoff);
    update_at(&mut ctx.g, tick + 1);
    let admission = ctx.g.read::<JunctionAdmission>();
    assert!(admission.crossing_turn(crossing));
    assert!(
        admission.crossing_turn(turn),
        "the walker has cleared the vehicle's half of the crossing"
    );
}

#[test]
fn roundabout_hotfix_releases_ring_behind_circulating_vehicle() {
    use crate::transportation::junction_admission::segments_close;

    let (mut ctx, junction, _) = roundabout_fixture(&[0.0, 90.0, 180.0, 270.0], 28.0, false);
    let (lead, follower, path) = {
        let map = ctx.g.map();
        let inter = map.get(junction).unwrap();
        let turns = || inter.turns().filter(|turn| turn.kind == TurnKind::Driving);
        let clearance = (VehicleKind::Car.width() + 0.8).powi(2);
        let pair = turns()
            .find_map(|lead| {
                let rest = &lead.points.as_slice()[lead.points.len() - 8..];
                let follower = turns().find(|other| {
                    lead.id.src != other.id.src
                        && lead.id.dst != other.id.dst
                        && lead.points.segments().any(|a| {
                            other
                                .points
                                .segments()
                                .any(|b| segments_close(a, b, clearance))
                        })
                        && rest.windows(2).all(|pair| {
                            other.points.segments().all(|b| {
                                !segments_close(geom::Segment3::new(pair[0], pair[1]), b, clearance)
                            })
                        })
                        && map
                            .get(other.id.dst)
                            .unwrap()
                            .points
                            .first()
                            .distance(rest[0])
                            > 15.0
                })?;
                Some((lead.id, follower.id, rest.to_vec()))
            })
            .unwrap();
        pair
    };
    let circulating = staged_vehicle(&mut ctx.g, VehicleKind::Car, lead.src, lead.dst, 7.0);
    let car = &mut ctx.g.world.vehicles[circulating];
    car.trans = Transform::new_dir(path[0], (path[1] - path[0]).normalize());
    let ItineraryKind::Route(route, _) = &mut car.it.kind else {
        unreachable!()
    };
    route.cur = Traversable::new(TraverseKind::Turn(lead), TraverseDirection::Forward);
    route.reversed_route.pop();
    car.it.reversed_local_path = path.into_iter().skip(1).rev().collect();

    let waiting = staged_vehicle(
        &mut ctx.g,
        VehicleKind::Car,
        follower.src,
        follower.dst,
        5.0,
    );
    ctx.g.world.vehicles[waiting].speed.0 = 350.0;
    let tick = ctx.g.get_tick();
    update_at(&mut ctx.g, tick + 1);
    assert!(ctx.g.read::<JunctionAdmission>().crossing_turn(lead));
    assert!(
        ctx.g.read::<JunctionAdmission>().crossing_turn(follower),
        "a cleared ring segment still blocked the approach"
    );
}

#[test]
fn roundabout_hotfix_walks_from_corner_into_crosswalk() {
    walks_from_corner_into_crosswalk(true);
}

#[test]
fn p7_junction_ruled_walks_from_corner_into_crosswalk() {
    walks_from_corner_into_crosswalk(false);
}

fn walks_from_corner_into_crosswalk(roundabout: bool) {
    use crate::transportation::junction_admission::entry_boundary;

    let (mut ctx, junction, ends) = roundabout_fixture(&[0.0, 90.0, 180.0, 270.0], 28.0, false);
    if !roundabout {
        let mut map = ctx.g.map_mut();
        map.update_intersection(junction, |inter| {
            inter.turn_policy.roundabout = None;
            inter.light_policy = LightPolicy::NoLights;
        });
        let road = map.get(junction).unwrap().roads[0];
        let rules = JunctionRules::new(vec![(road, ApproachRole::Yield)], Vec::new()).unwrap();
        map.install_junction_rules(junction, rules);
        assert!(crate::transportation::junction_admission::configured(&map, junction).is_some());
    } else {
        assert!(ctx.g.map().is_yield_roundabout(junction));
    }
    let mut schedule = roundabout_hotfix_movement_only();
    let house = ctx.build_house_near(ends[0].xy());
    let (start, destination, route) = {
        let map = ctx.g.map();
        let sidewalks = |arm| {
            let end = junction_at(&map, ends[arm]);
            map.lanes().values().filter(move |lane| {
                lane.kind == LaneKind::Walking && (lane.src == end || lane.dst == end)
            })
        };
        sidewalks(0)
            .flat_map(|from| sidewalks(2).map(move |to| (from, to)))
            .find_map(|(from, to)| {
                let near_mouth = |lane: &crate::map::Lane| {
                    let offset = if lane.dst == junction {
                        lane.points.length() - 5.0
                    } else {
                        5.0
                    };
                    lane.points.point_along(offset)
                };
                let start = near_mouth(from);
                let end = near_mouth(to);
                let route = Itinerary::route(Tick(0), start, end, &map, PathKind::Pedestrian)?;
                route.get_route()?.reversed_route.windows(2).any(|pair| {
                    matches!(pair[0].kind, TraverseKind::Turn(id)
                        if map.get(junction).unwrap().find_turn(id).unwrap().kind == TurnKind::Crosswalk)
                        && matches!(pair[1].kind, TraverseKind::Turn(id)
                            if map.get(junction).unwrap().find_turn(id).unwrap().kind == TurnKind::WalkingCorner)
                }).then_some((start, end, route))
            })
            .unwrap()
    };
    let id = roundabout_hotfix_walker(&mut ctx.g, house, start, route);
    let mut awaiting_crossing = None;
    let mut crossed = false;
    for _ in 0..12_000 {
        let walker = &ctx.g.world.humans[id];
        let map = ctx.g.map();
        let route = walker
            .it
            .get_route()
            .expect("the original route must stay active");
        let kind = |step: Traversable| match step.kind {
            TraverseKind::Turn(turn) if turn.parent == junction => {
                Some(map.get(junction).unwrap().find_turn(turn).unwrap().kind)
            }
            _ => None,
        };
        if !crossed && awaiting_crossing == Some(route.cur) {
            let TraverseKind::Turn(turn) = route.cur.kind else {
                unreachable!()
            };
            assert!(ctx.g.read::<JunctionAdmission>().crossing_turn(turn));
            crossed = true;
        }
        if kind(route.cur) == Some(TurnKind::WalkingCorner) {
            if let Some(&next) = route
                .reversed_route
                .last()
                .filter(|&&step| kind(step) == Some(TurnKind::Crosswalk))
            {
                if let Some(boundary) = entry_boundary(&map, &walker.it, walker.trans.pos, 0.1, 0.3)
                {
                    assert!(
                        boundary.valid && boundary.controlled,
                        "directed corner entry is invalid"
                    );
                    awaiting_crossing = Some(next);
                }
            }
        }
        drop(map);
        ctx.g.tick(&mut schedule, &[]);
        if ctx.g.world.humans[id].trans.pos.is_close(destination, 0.01) {
            assert!(
                crossed,
                "walker arrived without a protected corner-to-crosswalk transition"
            );
            return;
        }
    }
    let walker = &ctx.g.world.humans[id];
    panic!(
        "walker stopped at {:?}, traversal {:?}, intended destination {destination:?}",
        walker.trans.pos,
        walker.it.get_travers()
    );
}

#[test]
fn roundabout_hotfix_clears_a_cancelled_crosswalk() {
    let (mut ctx, junction, ends) = roundabout_fixture(&[0.0, 107.0, 218.0], 24.0, false);
    let mut schedule = roundabout_hotfix_movement_only();
    let house = ctx.build_house_near(ends[0].xy());
    let (start, curbs) = {
        let map = ctx.g.map();
        let crossing = map.get(junction).unwrap().crosswalks().next().unwrap();
        (
            crossing.points.middle(),
            [crossing.points.first(), crossing.points.last()],
        )
    };
    let id = roundabout_hotfix_walker(&mut ctx.g, house, start, Itinerary::NONE);
    for _ in 0..2_000 {
        ctx.g.tick(&mut schedule, &[]);
    }
    let walker = &ctx.g.world.humans[id];
    assert!(
        curbs
            .iter()
            .any(|&curb| walker.trans.pos.is_close(curb, 0.01)),
        "walker stopped at {:?}",
        walker.trans.pos
    );
    assert!(walker.collider.is_none());
}

#[test]
fn roundabout_hotfix_recovers_offset_crosswalk_before_car_enters() {
    roundabout_recovery_with_traffic(Some(1.2));
    roundabout_recovery_with_traffic(Some(-1.2));
}

#[test]
fn roundabout_hotfix_recovers_unrouted_walker_on_ring() {
    roundabout_recovery_with_traffic(None);
}

fn roundabout_recovery_with_traffic(crosswalk_offset: Option<f32>) {
    let (mut ctx, junction, ends) = roundabout_fixture(&[0.0, 107.0, 218.0], 24.0, false);
    let house = ctx.build_house_near(ends[0].xy());
    let (from, to, start) = {
        let map = ctx.g.map();
        let inter = map.get(junction).unwrap();
        let from = lane_at(&map, ends[0], inter.pos);
        let to = lane_at(&map, inter.pos, ends[2]);
        let turn = inter
            .find_turn(TurnID::new(junction, from, to, false))
            .unwrap();
        let start = if let Some(offset) = crosswalk_offset {
            let entry = turn.points.first();
            let walk = inter
                .crosswalks()
                .min_by_key(|walk| ordered_float::OrderedFloat(walk.points.project_dist2(entry)))
                .unwrap();
            let across = walk.points.first_dir().unwrap();
            walk.points.project(entry) + across.xy().perpendicular().z0() * offset
        } else {
            turn.points.middle()
        };
        (from, to, start)
    };
    let walker = roundabout_hotfix_walker(&mut ctx.g, house, start, Itinerary::NONE);
    let half = VehicleKind::Car.width() * 0.5;
    let car = staged_vehicle(&mut ctx.g, VehicleKind::Car, from, to, half + 0.02);
    ctx.g.world.vehicles[car].speed.0 = 35.0;
    let tick = ctx.g.get_tick();
    update_at(&mut ctx.g, tick + 1);
    assert_eq!(
        ctx.g.world.vehicles[car].speed.0, 0.0,
        "car entered an active recovery sweep"
    );

    let mut schedule = roundabout_hotfix_movement_only();
    for _ in 0..12_000 {
        ctx.g.tick(&mut schedule, &[]);
        let human = &ctx.g.world.humans[walker];
        if human.collider.is_none() && ctx.g.world.vehicles[car].it.get_point().is_none() {
            assert!(
                human.trans.pos.distance(start) > 1.25,
                "walker did not reach a curb"
            );
            return;
        }
    }
    let human = &ctx.g.world.humans[walker];
    let vehicle = &ctx.g.world.vehicles[car];
    panic!(
        "recovery from {start:?} ({crosswalk_offset:?}) stopped at {:?} with {:?}; car stopped at {:?} with {:?}",
        human.trans.pos, human.it.local_path(), vehicle.trans.pos, vehicle.it.get_travers(),
    );
}

#[test]
fn roundabout_hotfix_dense_sidewalk_does_not_close_entries() {
    assert!(roundabout_dense_sidewalk_allows_entry(260));
}

#[test]
fn roundabout_hotfix_overfull_sample_defers_entry() {
    assert!(!roundabout_dense_sidewalk_allows_entry(520));
}

fn roundabout_dense_sidewalk_allows_entry(count: u32) -> bool {
    let (mut ctx, junction, ends) =
        roundabout_fixture(&[0.0, 38.0, 119.0, 194.0, 279.0], 28.0, false);
    let mut schedule = roundabout_hotfix_movement_only();
    let house = ctx.build_house_near(ends[0].xy());
    ctx.g
        .write::<crate::souls::residence::Residences>()
        .by_building
        .get_mut(&house)
        .unwrap()
        .capacity = count as _;
    let (from, to, sidewalk) = {
        let map = ctx.g.map();
        let center = map.get(junction).unwrap().pos;
        let sidewalk = map
            .lanes()
            .values()
            .find(|lane| {
                lane.kind == LaneKind::Walking
                    && lane.src == junction
                    && lane.dst == junction_at(&map, ends[2])
            })
            .unwrap();
        (
            lane_at(&map, ends[0], center),
            lane_at(&map, center, ends[1]),
            sidewalk.points.clone(),
        )
    };
    for _ in 0..count {
        let position = sidewalk.point_along(2.0);
        let route = Itinerary::simple(vec![sidewalk.point_along(5.0), sidewalk.point_along(85.0)]);
        roundabout_hotfix_walker(&mut ctx.g, house, position, route);
    }
    let car = staged_vehicle(&mut ctx.g, VehicleKind::Car, from, to, 8.0);
    for _ in 0..350 {
        ctx.g.tick(&mut schedule, &[]);
    }
    let car = &ctx.g.world.vehicles[car];
    car.it.get_travers().unwrap().kind != TraverseKind::Lane(from)
}

#[test]
fn roundabout_hotfix_four_arm_mixed_traffic_soak() {
    let report = roundabout_mixed_traffic_soak(4, 20.0, 4_000, 8, 28, None, false);
    assert_eq!(report.arrived_cars, 224);
    report.assert_clean(40.0);
}

/// The ring saturated: every approach is fed from its far end faster than the
/// ring can take cars, so the rate measured is the ring's capacity, not the rate
/// cars were offered at (the 4,000-tick soak offers about 42 a game hour).
#[test]
fn roundabout_saturated_four_arm_ring_admits_arms_side_by_side() {
    let report = roundabout_mixed_traffic_soak(4, 20.0, 300, 8, 0, Some(1), true);
    eprintln!(
        "saturated 4 arms: {:.1} veh/game-hour, longest stop {}, overlap {:.2}, entry ticks {} (simultaneous {}) problems {:?}",
        report.cars_per_game_hour,
        report.longest_vehicle_stop,
        report.deepest_overlap,
        report.entry_ticks,
        report.simultaneous_entry_ticks,
        report.problems,
    );
    assert!(report.problems.is_empty(), "{:#?}", report.problems);
    assert_eq!(report.arrived_cars, 128);
    // Entries on different arms overlap in time: the ring does not admit one by one.
    assert!(report.simultaneous_entry_ticks > 0);
    assert!(
        report.simultaneous_entry_ticks * 2 > report.entry_ticks,
        "arms entered side by side in only {} of {} entry ticks",
        report.simultaneous_entry_ticks,
        report.entry_ticks
    );
    assert!(report.cars_per_game_hour >= 120.0);
}

/// What v0.14.1's merge order measured on the saturated rings of two lanes per arm, fed from
/// the far end of every approach lane (`saturated_two_lane_ring`): `(arms, radius, vehicles
/// stopped over 500 ticks, the longest stop, the longest a queue head waited, the deepest
/// overlap in metres, vehicles per game hour)`. The ordering by centre distance and the wait
/// clock dropped at the entry turn, run on this soak: the rows reproduce what v0.14.1 measured,
/// to the vehicle.
const SATURATED_BASELINE: [(usize, f32, usize, u64, u64, f32, f64); 3] = [
    (4, 20.0, 9, 942, 1_640, 0.0, 156.4),
    (5, 21.0, 61, 1_298, 1_599, 0.33, 158.9),
    (7, 30.0, 160, 2_643, 3_384, 0.49, 159.5),
];

/// A ring of `arms` arms of two lanes each, fed from the far end of every approach lane
/// faster than it can take cars: the cars on the two lanes of an arm converge on one port, and
/// a lane that the merge order does not reach waits while the others are served. The ring is
/// held to what v0.14.1 measured on it (`SATURATED_BASELINE`), scaled by `share`: the share of
/// its stuck vehicles, longest stop and longest queue-head wait that may remain. Those are the
/// shares the merge order of RB-0142 measured, rounded up to the next 5 %. Every car gets
/// through, none stands as long as a lock, no body sinks deeper than it did, and the ring
/// keeps 95 % of the cars an hour it took.
fn saturated_two_lane_ring(arms: usize, radius: f32, share: (f64, f64, f64)) -> SoakReport {
    let &(_, _, stuck, stop, head, overlap, rate) = SATURATED_BASELINE
        .iter()
        .find(|row| row.0 == arms && row.1 == radius)
        .unwrap_or_else(|| panic!("no baseline for {arms} arms at {radius} m"));
    let report = roundabout_mixed_traffic_soak(arms, radius, 300, 8, 0, Some(2), true);
    eprintln!(
        "saturated {arms} arms, two lanes: {:.1} veh/game-hour, stuck {}, longest stop {}, longest head wait {}, overlap {:.2}",
        report.cars_per_game_hour,
        report.stuck_cars,
        report.longest_vehicle_stop,
        report.longest_head_wait,
        report.deepest_overlap
    );
    assert!(
        !report.unfinished,
        "cars never got through: {:#?}",
        report.problems
    );
    assert_eq!(report.arrived_cars, arms * 64);
    assert!(
        report.longest_vehicle_stop < LOCKED_STOP,
        "{:#?}",
        report.problems
    );
    let allowed = |baseline: u64, share: f64| (baseline as f64 * share).floor() as u64;
    assert!(
        report.stuck_cars as u64 <= allowed(stuck as u64, share.0),
        "{} vehicles stood over 500 ticks, v0.14.1's {stuck} allow {}",
        report.stuck_cars,
        allowed(stuck as u64, share.0)
    );
    assert!(
        report.longest_vehicle_stop <= allowed(stop, share.1),
        "a vehicle stood {} ticks, v0.14.1's {stop} allow {}",
        report.longest_vehicle_stop,
        allowed(stop, share.1)
    );
    assert!(
        report.longest_head_wait <= allowed(head, share.2),
        "a queue head waited {} ticks, v0.14.1's {head} allow {}",
        report.longest_head_wait,
        allowed(head, share.2)
    );
    assert!(
        report.deepest_overlap <= overlap.max(BODY_OVERLAP_TOLERANCE) + 0.01,
        "{:#?}",
        report.problems
    );
    assert!(
        report.cars_per_game_hour >= 0.95 * rate,
        "{:.1} vehicles an hour, v0.14.1's {rate}",
        report.cars_per_game_hour
    );
    report
}

// Four arms: nine vehicles stood for over 500 ticks before the merge order ranked drivers by
// their noses, the longest for 942, and a queue head waited 1,640 ticks. Now none stands that
// long, and the longest wait is 649.
#[test]
fn roundabout_saturated_four_arm_two_lane_ring_serves_every_lane() {
    let report = saturated_two_lane_ring(4, 20.0, (0.0, 0.45, 0.45));
    assert!(report.problems.is_empty(), "{:#?}", report.problems);
    assert!(report.longest_vehicle_stop < 500);
}

// Five arms: 61 vehicles stood for over 500 ticks, the longest for 1,298, and a queue head
// waited 1,599 ticks. A KNOWN ISSUE of v0.14.2: the busiest lanes still wait for a gap in the
// ring's platoons (28, 1,023 and 1,113 now).
#[test]
fn roundabout_saturated_five_arm_two_lane_ring_serves_every_lane() {
    saturated_two_lane_ring(5, 21.0, (0.5, 0.85, 0.75));
}

// Seven arms of the least radius: 160 vehicles stood for over 500 ticks, the longest for 2,643,
// past the 2,000 of a lock, and a queue head waited 3,384 ticks. The ring is oversaturated
// four times over: the cars of every lane get through, but the lanes next to the ring's
// platoons wait (111, 1,402 and 1,695 now). A KNOWN ISSUE of v0.14.2.
#[test]
fn roundabout_saturated_seven_arm_two_lane_ring_serves_every_lane() {
    saturated_two_lane_ring(7, 30.0, (0.75, 0.55, 0.55));
}

/// Soaks of 3 to 7 arms: the original crowd, and the saturated one and two lane
/// rings. A report to read, not a gate: under saturation the entries of the
/// busiest lanes wait for long stretches (see the notes of RB-0141c).
#[test]
#[ignore = "measurement: prints the soak matrix"]
fn roundabout_soak_matrix_report() {
    use crate::map::RoundaboutPolicy;
    for arms in [3, 4, 5, 7] {
        let radius = RoundaboutPolicy::min_radius(arms).unwrap().max(20.0);
        for (period, walkers, lanes, far) in [
            (4_000, 28, None, false),
            (300, 0, Some(1), true),
            (300, 0, Some(2), true),
        ] {
            let report =
                roundabout_mixed_traffic_soak(arms, radius, period, 8, walkers, lanes, far);
            eprintln!(
                "SOAK arms {arms} r {radius} period {period} walkers {walkers} lanes {lanes:?}: {:.1} veh/game-hour, longest stop {}, stuck {}, overlap {:.2} ({} pairs over tolerance), entry ticks {} (simultaneous {}) problems {:?}",
                report.cars_per_game_hour,
                report.longest_vehicle_stop,
                report.stuck_cars,
                report.deepest_overlap,
                report.overlap_pairs,
                report.entry_ticks,
                report.simultaneous_entry_ticks,
                report.problems,
            );
        }
    }
}

/// The first crowd of every ring of `CROWD_BASELINE`, and the saturated rings of
/// `roundabout_soak_matrix_report`: a report to read row by row (`roundabout_crowd_family_report`
/// reads every crowd). The runs share nothing, so they go side by side.
#[test]
#[ignore = "measurement: prints the crowd and saturation matrices"]
fn roundabout_crowd_matrix_report() {
    use crate::map::RoundaboutPolicy;
    let mut runs = Vec::new();
    for arms in 3..=7 {
        let least = RoundaboutPolicy::min_radius(arms).unwrap();
        for radius in [least, least + 10.0] {
            runs.push((arms, radius, 4_000, 28, None, false));
        }
    }
    for arms in [3, 4, 5, 7] {
        let radius = RoundaboutPolicy::min_radius(arms).unwrap().max(20.0);
        for lanes in [1, 2] {
            runs.push((arms, radius, 300, 0, Some(lanes), true));
        }
    }
    let reports: Vec<_> = std::thread::scope(|scope| {
        runs.iter()
            .map(|&(arms, radius, period, walkers, lanes, far)| {
                scope.spawn(move || {
                    roundabout_mixed_traffic_soak(arms, radius, period, 8, walkers, lanes, far)
                })
            })
            .collect::<Vec<_>>()
            .into_iter()
            .map(|run| run.join().unwrap())
            .collect()
    });
    for ((arms, radius, period, _, lanes, _), report) in runs.iter().zip(reports) {
        eprintln!(
            "MATRIXROW arms {arms} r {radius:.1} period {period} lanes {lanes:?}: stuck {} overlap {:.2} ({} pairs) longest stop {} longest head wait {} {:.1} veh/game-hour",
            report.stuck_cars,
            report.deepest_overlap,
            report.overlap_pairs,
            report.longest_vehicle_stop,
            report.longest_head_wait,
            report.cars_per_game_hour,
        );
    }
}

/// Every ring size under every crowd of `CROWD_FAMILY`, whatever `CROWD_BASELINE` allows: a
/// report to read when the baseline is to be measured again, and the totals of each ring.
#[test]
#[ignore = "measurement: prints the crowd family"]
fn roundabout_crowd_family_report() {
    for arms in 3..=7 {
        let runs = crowd_family(arms);
        for (radius, (walkers, period), report) in &runs {
            eprintln!(
                "FAMILYRUN arms {arms} r {radius:.1} walkers {walkers} period {period}: stuck {} overlap {:.2} ({} pairs) longest stop {} unfinished {}",
                report.stuck_cars,
                report.deepest_overlap,
                report.overlap_pairs,
                report.longest_vehicle_stop,
                report.unfinished,
            );
        }
        eprintln!(
            "FAMILYTOTAL arms {arms}: stuck {} pairs {} deepest {:.2}",
            runs.iter()
                .map(|(.., report)| report.stuck_cars)
                .sum::<usize>(),
            runs.iter()
                .map(|(.., report)| report.overlap_pairs)
                .sum::<usize>(),
            runs.iter()
                .map(|(.., report)| report.deepest_overlap)
                .fold(f32::MIN, f32::max),
        );
    }
}

/// One soak, named by `EGR_SOAK_ROW=arms,radius,period,walkers,lanes,far` (`lanes` is 0 for the
/// mixed-lane ring), with everything it prints: to read a row of the matrices closely.
#[test]
#[ignore = "measurement: one soak, from the environment"]
fn roundabout_soak_row_report() {
    let row =
        std::env::var("EGR_SOAK_ROW").expect("EGR_SOAK_ROW=arms,radius,period,walkers,lanes,far");
    let row: Vec<&str> = row.split(',').collect();
    let report = roundabout_mixed_traffic_soak(
        row[0].parse().unwrap(),
        row[1].parse().unwrap(),
        row[2].parse().unwrap(),
        8,
        row[3].parse().unwrap(),
        row[4].parse().ok().filter(|&lanes: &u32| lanes > 0),
        row[5] == "1",
    );
    eprintln!(
        "ROW stuck {} overlap {:.2} longest stop {} head wait {} {:?}",
        report.stuck_cars,
        report.deepest_overlap,
        report.longest_vehicle_stop,
        report.longest_head_wait,
        report.problems
    );
}

/// The crowds a ring is put under: `(walkers per wave, injection period in ticks)`, the first
/// of them the soak the rings were first measured on.
const CROWD_FAMILY: [(usize, u64); 4] = [(28, 4_000), (20, 3_300), (36, 4_300), (24, 3_700)];

/// What the merge order of v0.14.1 measured on `CROWD_FAMILY`, over the two radii of a ring
/// (the smallest buildable and 10 m above it) and the four crowds: `(arms, vehicles stopped
/// over 500 ticks, pairs of vehicles that sank into each other past `BODY_OVERLAP_TOLERANCE`,
/// the deepest overlap of any run in metres)`. The merge order ranking drivers by their
/// centres, and the wait clock dropped at the entry turn, run on this soak: it reproduces the
/// rows v0.14.1 measured on its first crowd, to the vehicle. A deepest overlap of 2 m is two
/// bodies that cross.
///
/// A single run is not the measure of a ring. The runs are chaotic: any change to the merge,
/// the carried wait clock alone, moves the vehicles stopped on one crowd of one ring by a
/// factor of two either way, and the rows of v0.14.1 (a run each) changed by that much to
/// better and to worse without the rings changing. What a ring does under crowds is the
/// total over crowds, and that is what these hold the rings to: nothing is held longer than
/// it was.
const CROWD_BASELINE: [(usize, usize, usize, f32); 5] = [
    (3, 15, 0, 0.08),
    (4, 50, 3, 0.65),
    (5, 50, 14, 2.0),
    (6, 123, 18, 2.0),
    (7, 186, 20, 2.0),
];

/// Every run of a ring of `arms` arms: both radii, under every crowd of `CROWD_FAMILY`. The
/// runs share nothing, so they go side by side.
fn crowd_family(arms: usize) -> Vec<(f32, (usize, u64), SoakReport)> {
    use crate::map::RoundaboutPolicy;
    let least = RoundaboutPolicy::min_radius(arms).unwrap();
    let runs: Vec<_> = [least, least + 10.0]
        .into_iter()
        .flat_map(|radius| CROWD_FAMILY.into_iter().map(move |crowd| (radius, crowd)))
        .collect();
    std::thread::scope(|scope| {
        runs.iter()
            .map(|&(radius, (walkers, period))| {
                scope.spawn(move || {
                    roundabout_mixed_traffic_soak(arms, radius, period, 8, walkers, None, false)
                })
            })
            .collect::<Vec<_>>()
            .into_iter()
            .zip(&runs)
            .map(|(run, &(radius, crowd))| (radius, crowd, run.join().unwrap()))
            .collect()
    })
}

/// A ring's walker crowds: nothing locks and every walker still gets across, and the ring holds
/// no more vehicles for over 500 ticks, sinks no deeper and has no more pairs of bodies sink
/// into each other (by a tenth, for the chance of a crowd) than v0.14.1's over the same crowds.
fn roundabout_pedestrian_crowds_are_no_worse_than_v0_14_1(arms: usize) {
    let &(_, stuck, pairs, overlap) = CROWD_BASELINE
        .iter()
        .find(|row| row.0 == arms)
        .unwrap_or_else(|| panic!("no crowd baseline for {arms} arms"));
    let runs = crowd_family(arms);
    for (radius, (walkers, period), report) in &runs {
        eprintln!(
            "CROWD arms {arms} r {radius} walkers {walkers} period {period}: {:.1} veh/game-hour, longest stop {}, stuck {}, overlap {:.2} ({} pairs over tolerance)",
            report.cars_per_game_hour,
            report.longest_vehicle_stop,
            report.stuck_cars,
            report.deepest_overlap,
            report.overlap_pairs,
        );
        report.assert_unlocked();
    }
    let total_stuck: usize = runs.iter().map(|(.., report)| report.stuck_cars).sum();
    let total_pairs: usize = runs.iter().map(|(.., report)| report.overlap_pairs).sum();
    let deepest = runs
        .iter()
        .map(|(.., report)| report.deepest_overlap)
        .fold(f32::MIN, f32::max);
    assert!(
        total_stuck <= stuck,
        "{arms} arms: {total_stuck} vehicles stopped over 500 ticks, v0.14.1's {stuck}"
    );
    assert!(
        total_pairs <= (pairs * 11).div_ceil(10),
        "{arms} arms: {total_pairs} pairs of bodies sank into each other, v0.14.1's {pairs}"
    );
    assert!(
        deepest <= overlap.max(BODY_OVERLAP_TOLERANCE) + 0.01,
        "{arms} arms: bodies sank {deepest:.2} m, v0.14.1's {overlap}: {:#?}",
        runs.iter()
            .flat_map(|(.., report)| &report.problems)
            .collect::<Vec<_>>()
    );
}

#[test]
fn roundabout_pedestrian_crowd_three_arms() {
    roundabout_pedestrian_crowds_are_no_worse_than_v0_14_1(3);
}

#[test]
fn roundabout_pedestrian_crowd_four_arms() {
    roundabout_pedestrian_crowds_are_no_worse_than_v0_14_1(4);
}

#[test]
fn roundabout_pedestrian_crowd_five_arms() {
    roundabout_pedestrian_crowds_are_no_worse_than_v0_14_1(5);
}

#[test]
fn roundabout_pedestrian_crowd_six_arms() {
    roundabout_pedestrian_crowds_are_no_worse_than_v0_14_1(6);
}

#[test]
fn roundabout_pedestrian_crowd_seven_arms() {
    roundabout_pedestrian_crowds_are_no_worse_than_v0_14_1(7);
}

/// Cars queued on one lane of an empty ring cross its entry as a platoon: the gaps
/// between their entries are a car-following headway, not a stop at the hold line.
#[test]
fn roundabout_queued_cars_enter_an_empty_ring_as_a_platoon() {
    let (mut ctx, junction, ends) =
        roundabout_fixture_with_lanes(&ring_directions(4), 20.0, false, false, |_| 1);
    let mut schedule = roundabout_hotfix_movement_only();
    let (from, to) = {
        let map = ctx.g.map();
        let center = map.get(junction).unwrap().pos;
        (
            lane_at(&map, ends[0], center),
            lane_at(&map, center, ends[1]),
        )
    };
    let cars: Vec<_> = (0..8)
        .map(|n| staged_vehicle(&mut ctx.g, VehicleKind::Car, from, to, 7.0 + 7.0 * n as f32))
        .collect();
    let mut entered = vec![None; cars.len()];
    for tick in 0..3_000u64 {
        ctx.g.tick(&mut schedule, &[]);
        for (slot, &car) in entered.iter_mut().zip(&cars) {
            if slot.is_none()
                && ctx.g.world.vehicles[car]
                    .it
                    .get_travers()
                    .is_some_and(|step| matches!(step.kind, TraverseKind::Turn(_)))
            {
                *slot = Some(tick);
            }
        }
        if entered.iter().all(Option::is_some) {
            break;
        }
    }
    let entered: Vec<u64> = entered
        .into_iter()
        .map(|tick| tick.expect("a queued car never entered the ring"))
        .collect();
    let headways: Vec<u64> = entered.windows(2).map(|pair| pair[1] - pair[0]).collect();
    // A car-following headway is about 1.2 s (60 ticks); stopping at the hold
    // line for every car would take several times that.
    assert!(
        headways.iter().all(|&headway| headway <= 90),
        "queued cars entered {headways:?} ticks apart"
    );
}

/// A saturated ring of two lanes per arm, run until entrants that have entered their turns, and
/// not yet merged, hold the wait clocks the merge reads: the moment a save is taken.
fn saturated_ring_with_entrants_on_their_turns() -> (
    TestCtx,
    Vec<crate::VehicleID>,
    crate::utils::scheduler::SeqSchedule,
) {
    use crate::transportation::junction_admission::JunctionAdmission;

    let (mut ctx, junction, _) =
        roundabout_fixture_with_lanes(&ring_directions(4), 20.0, false, false, |_| 2);
    let cars = {
        let map = ctx.g.map();
        let inter = map.get(junction).unwrap();
        let driving = |lanes: &[(LaneID, LaneKind)]| {
            lanes
                .iter()
                .filter(|(_, kind)| kind.vehicles())
                .map(|&(lane, _)| lane)
                .collect::<Vec<_>>()
        };
        let roads: Vec<_> = inter.roads.iter().map(|&id| map.get(id).unwrap()).collect();
        let mut cars = Vec::new();
        for (arm, road) in roads.iter().enumerate() {
            let exit = driving(roads[(arm + 2) % roads.len()].outgoing_lanes_from(junction))[0];
            for (side, from) in driving(road.incoming_lanes_to(junction)).into_iter().enumerate() {
                for queued in 0..2 {
                    // Staggered between the lanes: a car is not put beside another.
                    cars.push((from, exit, 4.0 + 8.0 * queued as f32 + 4.0 * side as f32));
                }
            }
        }
        cars
    };
    assert!(cars.len() >= 16);
    let ids: Vec<_> = cars
        .into_iter()
        .filter_map(|(from, to, back)| {
            try_staged_vehicle(&mut ctx.g, VehicleKind::Car, from, to, back)
        })
        .collect();
    assert!(ids.len() >= 12, "only {} of the queued cars could be put on the ring's approaches", ids.len());
    let mut schedule = roundabout_hotfix_movement_only();
    // Run until entrants on their turns have waited a while.
    let on_turn = |ctx: &TestCtx| {
        let tick = crate::map_dynamic::transit::elapsed_ticks(&ctx.g.resources).0;
        ids.iter()
            .copied()
            .filter(|&id| {
                matches!(
                    ctx.g.world.vehicles[id]
                        .it
                        .get_travers()
                        .map(|step| step.kind),
                    Some(TraverseKind::Turn(_))
                ) && ctx.g.read::<JunctionAdmission>().vehicle_wait(id, tick) >= 20
            })
            .collect::<Vec<_>>()
    };
    let mut ticks = 0;
    while on_turn(&ctx).len() < 2 && ticks < 900 {
        ctx.g.tick(&mut schedule, &[]);
        ticks += 1;
    }
    let held = on_turn(&ctx);
    assert!(
        held.len() >= 2,
        "no entrants on their turns had waited when the ring was saved, after {ticks} ticks"
    );
    (ctx, held, schedule)
}

/// Stopped entrants on the two lanes of every arm of a saturated ring: the order they merge in
/// follows the wait clocks the save carries, so a ring that is saved and loaded part of the
/// way through goes on exactly as the one that was not. The save is taken while drivers that
/// have entered their turns, and not yet merged, hold the clocks the merge reads.
#[test]
fn roundabout_saturated_two_lane_ring_resumes_from_a_save_as_it_would_have_run() {
    use crate::transportation::junction_admission::JunctionAdmission;

    let (mut ctx, held, mut schedule) = saturated_ring_with_entrants_on_their_turns();
    let mut resumed = reloaded(&mut ctx);
    let tick = crate::map_dynamic::transit::elapsed_ticks(&ctx.g.resources).0;
    assert_eq!(
        tick,
        crate::map_dynamic::transit::elapsed_ticks(&resumed.resources).0
    );
    for &id in &held {
        assert_eq!(
            resumed.read::<JunctionAdmission>().vehicle_wait(id, tick),
            ctx.g.read::<JunctionAdmission>().vehicle_wait(id, tick),
            "{id:?} lost the clock it held on its turn in the save"
        );
    }
    let mut resumed_schedule = roundabout_hotfix_movement_only();
    for _ in 0..600 {
        ctx.g.tick(&mut schedule, &[]);
        resumed.tick(&mut resumed_schedule, &[]);
    }
    assert_eq!(resumed.hashes(), ctx.g.hashes());
}

/// A clock a driver carries on its turn stands on its crossing: a save whose crossing is not
/// one the ring allows loses the clock with it, not at the next tick.
#[test]
fn a_clock_carried_on_a_turn_does_not_outlive_a_crossing_the_load_refuses() {
    use crate::transportation::junction_admission::JunctionAdmission;

    let (mut ctx, held, _) = saturated_ring_with_entrants_on_their_turns();
    let tick = crate::map_dynamic::transit::elapsed_ticks(&ctx.g.resources).0;
    let (refused, kept) = (held[0], held[1]);
    ctx.g.write::<JunctionAdmission>().corrupt_crossing(refused);
    assert!(
        ctx.g
            .read::<JunctionAdmission>()
            .vehicle_wait(refused, tick)
            > 0
    );

    let loaded = reloaded(&mut ctx);
    let admission = loaded.read::<JunctionAdmission>();
    assert_eq!(
        admission.vehicle_wait(refused, tick),
        0,
        "the clock outlived its crossing"
    );
    assert!(
        admission.vehicle_wait(kept, tick) > 0,
        "a clock on a valid crossing was dropped"
    );
}

/// A driver that has entered its turn keeps the clock it began to wait at until it has
/// merged: the ring orders the drivers converging on a port by it. The clock grows from the
/// moment the driver reached its hold line, through the turn, and is gone once it has merged.
#[test]
fn an_entrant_keeps_its_wait_clock_until_it_has_merged() {
    use crate::transportation::junction_admission::JunctionAdmission;

    let (mut ctx, junction, ends) =
        roundabout_fixture_with_lanes(&ring_directions(4), 20.0, false, false, |_| 1);
    let mut schedule = roundabout_hotfix_movement_only();
    let (from, to, cross_from, cross_to) = {
        let map = ctx.g.map();
        let center = map.get(junction).unwrap().pos;
        (
            lane_at(&map, ends[0], center),
            lane_at(&map, center, ends[1]),
            lane_at(&map, ends[2], center),
            lane_at(&map, center, ends[3]),
        )
    };
    // Two cars meet at the ring: one of them waits for the other on its turn.
    let cars = [
        staged_vehicle(&mut ctx.g, VehicleKind::Car, from, to, 7.0),
        staged_vehicle(&mut ctx.g, VehicleKind::Car, cross_from, cross_to, 7.0),
    ];
    let mut waits = vec![Vec::new(); cars.len()];
    for _ in 0..600 {
        ctx.g.tick(&mut schedule, &[]);
        let tick = crate::map_dynamic::transit::elapsed_ticks(&ctx.g.resources).0;
        for (series, &id) in waits.iter_mut().zip(&cars) {
            let on_turn = matches!(
                ctx.g.world.vehicles[id]
                    .it
                    .get_travers()
                    .map(|step| step.kind),
                Some(TraverseKind::Turn(_))
            );
            series.push((
                on_turn,
                ctx.g.read::<JunctionAdmission>().vehicle_wait(id, tick),
            ));
        }
    }
    let mut seen_waiting_on_turn = false;
    for series in &waits {
        // The clock runs from the hold line, one tick at a time, through the turn, and stops
        // once, at the merge: the driver has none after.
        let first = series
            .iter()
            .position(|&(_, wait)| wait > 0)
            .expect("a driver never waited");
        let last = series.iter().rposition(|&(_, wait)| wait > 0).unwrap();
        for (index, pair) in series[first..=last].windows(2).enumerate() {
            assert_eq!(
                pair[1].1,
                pair[0].1 + 1,
                "the clock skipped at tick {}: {pair:?}",
                first + index
            );
        }
        seen_waiting_on_turn |= series[first..=last].iter().any(|&(on_turn, _)| on_turn);
        assert!(series[last + 1..].iter().all(|&(_, wait)| wait == 0));
    }
    assert!(
        seen_waiting_on_turn,
        "no driver kept its wait clock on the turn: {waits:?}"
    );
}

#[test]
fn body_distance_is_the_gap_between_cars_queued_on_one_line() {
    use geom::{vec2, Segment, Vec2};

    let car = |x: f32| Segment::new(vec2(x - 1.0, 0.0), vec2(x + 1.0, 0.0));
    // Two cars on one line, 22 m apart, are 20 m apart and nowhere near touching.
    assert!((body_distance(&car(0.0), &car(22.0)) - 20.0).abs() < 1e-3);
    assert!((body_distance(&car(22.0), &car(0.0)) - 20.0).abs() < 1e-3);
    // A bus and a car queued on one lane of a ring approach, as the soak measured them: 22.8 m
    // apart on a line that is not an axis, and 18 m between their bodies.
    let body = |centre: Vec2, direction: Vec2, half: f32| {
        Segment::new(centre - direction * half, centre + direction * half)
    };
    let bus = body(vec2(294.1136, 220.43097), vec2(-0.6235049, 0.78181934), 3.5);
    let queued = body(
        vec2(308.31683, 202.62144),
        vec2(-0.6235064, 0.7818182),
        1.25,
    );
    assert!(
        (body_distance(&bus, &queued) - 18.05).abs() < 0.1,
        "{}",
        body_distance(&bus, &queued)
    );
    // Bodies that touch, overlap or cross are zero apart.
    assert_eq!(body_distance(&car(0.0), &car(1.5)), 0.0);
    let across = Segment::new(vec2(0.0, -1.0), vec2(0.0, 1.0));
    assert_eq!(body_distance(&car(0.0), &across), 0.0);
    // Parallel bodies are the width of the gap between their lines.
    let beside = Segment::new(vec2(-1.0, 3.0), vec2(1.0, 3.0));
    assert!((body_distance(&car(0.0), &beside) - 3.0).abs() < 1e-3);
}

/// What a mixed-traffic soak measured.
struct SoakReport {
    /// How many pairs of vehicles sank into each other further than the tolerance.
    overlap_pairs: usize,
    arrived_cars: usize,
    cars_per_game_hour: f64,
    longest_vehicle_stop: u64,
    /// The longest any car stood at the head of its approach lane's queue, within reach of its
    /// hold line, before it drove onto the ring: the wait of a lane's first car counts, idle
    /// time with nobody queued does not. A lane that goes unserved while others are is starved.
    longest_head_wait: u64,
    stuck_cars: usize,
    deepest_overlap: f32,
    /// Whether cars or walkers were still on their way when the run ended.
    unfinished: bool,
    longest_walker_stop: u64,
    /// Ticks cars stood at a crosswalk nobody was on.
    empty_zebra_holds: i32,
    /// Ticks in which vehicles from two different arms were both rolling
    /// through their entry onto the ring.
    simultaneous_entry_ticks: u64,
    entry_ticks: u64,
    /// Everything that went wrong, empty for a clean run.
    problems: Vec<String>,
}

/// `waves` waves of cars (four per approach lane) and `walkers_per_wave` walkers, one wave per
/// `injection_period` ticks, across a ring of `arms` arms of `radius` metres.
fn roundabout_mixed_traffic_soak(
    arms: usize,
    radius: f32,
    injection_period: u64,
    waves: u64,
    walkers_per_wave: usize,
    lanes: Option<u32>,
    far_source: bool,
) -> SoakReport {
    use crate::transportation::queue_diagnostics::{
        watch_queue, QueueDiagnostics, QueueHoldReason, QueueRevision,
    };
    use crate::utils::par_command_buffer::SimDrop;
    use std::collections::BTreeMap;

    let (mut ctx, junction, ends) = match lanes {
        Some(lanes) => {
            roundabout_fixture_with_lanes(&ring_directions(arms), radius, false, true, |_| lanes)
        }
        None => roundabout_fixture(&ring_directions(arms), radius, false),
    };
    let mut schedule = roundabout_hotfix_movement_only();
    let house = ctx.build_house_near(ends[0].xy());
    ctx.g
        .write::<crate::souls::residence::Residences>()
        .by_building
        .get_mut(&house)
        .unwrap()
        .capacity = (walkers_per_wave as u32 * waves as u32).max(1);
    let (driving, walking) = {
        let map = ctx.g.map();
        let inter = map.get(junction).unwrap();
        let roads = ends
            .iter()
            .map(|&end| {
                let other = junction_at(&map, end);
                inter
                    .roads
                    .iter()
                    .map(|&id| map.get(id).unwrap())
                    .find(|road| road.other_end(junction) == Some(other))
                    .unwrap()
            })
            .collect::<Vec<_>>();
        let driving = roads
            .iter()
            .enumerate()
            .flat_map(|(arm, &road)| {
                road.incoming_lanes_to(junction)
                    .iter()
                    .filter(|(_, kind)| kind.vehicles())
                    .map(move |&(lane, _)| (arm, lane))
            })
            .map(|(arm, from)| {
                let exits = (1..arms)
                    .map(|delta| {
                        roads[(arm + delta) % arms]
                            .outgoing_lanes_from(junction)
                            .iter()
                            .find(|(_, kind)| kind.vehicles())
                            .unwrap()
                            .0
                    })
                    .collect::<Vec<_>>();
                (from, exits)
            })
            .collect::<Vec<_>>();
        let walking = roads
            .iter()
            .flat_map(|road| {
                let sidewalks = road.sidewalks(junction);
                [sidewalks.incoming.unwrap(), sidewalks.outgoing.unwrap()]
            })
            .collect::<Vec<_>>();
        (driving, walking)
    };
    let (carriageway, destinations) = {
        let map = ctx.g.map();
        let inter = map.get(junction).unwrap();
        let lanes = inter.roads.iter().flat_map(|&road| {
            map.get(road)
                .unwrap()
                .lanes_iter()
                .filter(|(_, kind)| kind.vehicles() || *kind == LaneKind::Parking)
        });
        let carriageway = lanes
            .map(|(lane, kind)| (map.get(lane).unwrap().points.clone(), kind.width() * 0.5))
            .chain(
                inter
                    .turns()
                    .filter(|turn| turn.kind == TurnKind::Driving)
                    .map(|turn| (turn.points.clone(), 2.0)),
            )
            .collect::<Vec<_>>();
        let destinations = driving
            .iter()
            .flat_map(|(_, exits)| exits.iter().copied())
            .map(|to| (to, map.get(to).unwrap().points.point_along(50.0)))
            .collect::<BTreeMap<_, _>>();
        (carriageway, destinations)
    };

    for lane in driving
        .iter()
        .map(|(from, _)| from)
        .chain(destinations.keys())
    {
        // The diagnostics watch a bounded number of lanes; big rings exceed it.
        assert!(watch_queue(&ctx.g, *lane) || arms > 5);
    }
    let revision = QueueRevision::current(&ctx.g.map());
    let zebras = ctx
        .g
        .map()
        .get(junction)
        .unwrap()
        .crosswalks()
        .map(|turn| turn.points.clone())
        .collect::<Vec<_>>();
    let mut stopped_by_reason = BTreeMap::new();
    let mut empty_zebra_holds = BTreeMap::new();

    let total_cars = driving.len() * 4 * waves as usize;
    let total_walkers = walkers_per_wave * waves as usize;
    const OBSERVE_PERIOD: u64 = 25;
    const STOP_WINDOW: u64 = prototypes::TICKS_PER_MINUTE;
    const SOAK_TICKS: u64 = 400_000;
    const STAGING_CLEARANCE: f32 = 14.0;
    // No vehicle may stand longer than five game minutes.
    const MAX_VEHICLE_STOP: u64 = 5 * STOP_WINDOW;
    let mut arrived_cars = 0;
    let mut arrived_walkers = 0;
    let mut cars = BTreeMap::new();
    let mut walkers = BTreeMap::new();
    let mut pending = Vec::new();
    let mut dispatched = Vec::new();
    let mut clear_ticks = 0;
    let mut active_clear_ticks = 0;
    let mut longest_active_clear = 0;
    let mut peak_traffic = 0;
    let mut longest_vehicle_stop = 0;
    let mut longest_walker_stop = 0;
    let mut last_car_arrival = 0;
    let mut worst_stop = None;
    let mut deepest_overlap = (f32::MIN, 0, None);
    let mut overlap_pair = [String::new(), String::new()];
    eprintln!(
        "approaches={:?}",
        driving
            .iter()
            .map(|(lane, _)| (lane, ctx.g.map().lanes()[*lane].points.last()))
            .collect::<Vec<_>>()
    );
    // When each car first drove onto the ring's turns, and from which approach lane.
    let mut entered = BTreeMap::<crate::VehicleID, (LaneID, u64)>::new();
    // Since when each car has been the head of its approach lane's queue, within reach of
    // its hold line, and the longest a head waited to drive onto the ring.
    const HEAD_REACH: f32 = 6.0;
    let approach_ends = driving
        .iter()
        .map(|&(lane, _)| (lane, ctx.g.map().lanes()[lane].points.last()))
        .collect::<BTreeMap<_, _>>();
    let mut head_since = BTreeMap::<crate::VehicleID, u64>::new();
    let mut longest_head_wait = 0u64;
    let mut last_tick = 0;
    let mut stuck_cars = std::collections::BTreeSet::new();
    let mut overlap_pairs = std::collections::BTreeSet::new();
    let mut origins = BTreeMap::new();
    let mut served = BTreeMap::<LaneID, (u32, u64)>::new();
    let (mut entry_ticks, mut simultaneous_entry_ticks) = (0, 0);
    for tick in 0..SOAK_TICKS {
        last_tick = tick;
        let wave = (tick / injection_period) as usize;
        if tick % injection_period == 0 && wave < waves as usize {
            for (i, (from, exits)) in driving.iter().enumerate() {
                for row in 0..4 {
                    let to = exits[(i + row + wave) % exits.len()];
                    let kind = match (i + row + wave) % 8 {
                        0 => VehicleKind::Bus,
                        1 => VehicleKind::Truck,
                        _ => VehicleKind::Car,
                    };
                    // Saturated runs feed each approach from its far end, so the
                    // queue at the ring forms by itself and never starves for cars.
                    let offset = if far_source {
                        ctx.g.map().lanes()[*from].points.length() - 8.0
                    } else {
                        7.0 + row as f32 * 23.0 + (i % 3) as f32 * 7.5
                    };
                    pending.push((kind, *from, to, offset));
                }
            }
            for i in 0..walkers_per_wave {
                let (start, end, route) = {
                    let map = ctx.g.map();
                    let from = map.get(walking[i % walking.len()]).unwrap();
                    let to = map
                        .get(walking[(i + 3 + wave % 4) % walking.len()])
                        .unwrap();
                    let near_mouth = |lane: &crate::map::Lane, distance| {
                        lane.points.point_along(if lane.dst == junction {
                            lane.points.length() - distance
                        } else {
                            distance
                        })
                    };
                    let start = near_mouth(from, 3.0 + (i / walking.len()) as f32 * 4.0);
                    let end = near_mouth(to, 12.0);
                    let route = Itinerary::route(
                        Tick(ctx.g.get_tick()),
                        start,
                        end,
                        &map,
                        PathKind::Pedestrian,
                    )
                    .unwrap();
                    (start, end, route)
                };
                let id = roundabout_hotfix_walker(&mut ctx.g, house, start, route);
                walkers.insert(id, (end, start, tick));
            }
        }
        if tick % OBSERVE_PERIOD == 0 {
            pending.retain(|&(kind, from, to, offset)| {
                // A car is only put on the road where nothing is within its braking
                // reach, and joins the traffic already moving.
                if far_source && !staging_clear(&ctx.g, from, offset, STAGING_CLEARANCE) {
                    return true;
                }
                let Some(id) = try_staged_vehicle(&mut ctx.g, kind, from, to, offset) else {
                    return true;
                };
                if far_source {
                    ctx.g.world.vehicles[id].speed.0 = 8.0;
                }
                cars.insert(id, (to, ctx.g.world.vehicles[id].trans.pos, tick));
                origins.insert(id, from);
                false
            });
        }

        ctx.g.tick(&mut schedule, &[]);
        cars.retain(|&id, &mut (to, _, _)| {
            let car = &ctx.g.world.vehicles[id];
            if car.it.get_point().is_none() && car.trans.pos.is_close(destinations[&to], 0.01) {
                dispatched.push(id);
                return false;
            }
            true
        });
        for id in dispatched.drain(..) {
            let served = served.entry(origins[&id]).or_default();
            *served = (served.0 + 1, tick);
            ctx.g
                .world
                .vehicles
                .remove(id)
                .unwrap()
                .sim_drop(id, &mut ctx.g);
            arrived_cars += 1;
            last_car_arrival = tick + 1;
        }
        walkers.retain(|&id, &mut (end, _, _)| {
            if ctx.g.world.humans[id].trans.pos.is_close(end, 0.01) {
                arrived_walkers += 1;
                return false;
            }
            true
        });
        peak_traffic = peak_traffic.max(cars.len() + walkers.len());
        {
            let diagnostics = ctx.g.read::<QueueDiagnostics>();
            let now = ctx.g.get_tick();
            let mut empty = vec![None; zebras.len()];
            for &id in cars.keys() {
                let car = &ctx.g.world.vehicles[id];
                let Some(&traversal) = car.it.get_travers() else {
                    continue;
                };
                let reason = diagnostics.recent_hold(id, traversal, revision, now);
                let category = match reason {
                    Some(QueueHoldReason::Conflict(None)) => "admission",
                    Some(QueueHoldReason::Conflict(Some(_))) => "road conflict",
                    Some(QueueHoldReason::ExitFull) => "exit full",
                    Some(QueueHoldReason::Leader(_)) => "leader",
                    Some(QueueHoldReason::Pedestrian(_)) => "pedestrian",
                    _ => "other",
                };
                if car.speed.0 > 0.2 {
                    continue;
                }
                if tick % OBSERVE_PERIOD == 0 {
                    let phase = match traversal.kind {
                        TraverseKind::Lane(from)
                            if driving.iter().any(|&(lane, _)| lane == from) =>
                        {
                            let end = ctx.g.map().lanes()[from].points.last();
                            if end.is_close(car.trans.pos, 6.0) {
                                "entry head"
                            } else {
                                "entry"
                            }
                        }
                        TraverseKind::Lane(_) => "exit",
                        TraverseKind::Turn(_) => "ring",
                    };
                    *stopped_by_reason.entry((phase, category)).or_insert(0) += 1;
                }
                // Without walkers an admission hold can only be a vehicle's, and so can
                // the hold of a car queued behind another.
                let walker_hold = match reason {
                    Some(QueueHoldReason::Pedestrian(_)) => true,
                    Some(QueueHoldReason::Conflict(None)) => {
                        walkers_per_wave > 0
                            && !ctx.g.world.vehicles.iter().any(|(other, vehicle)| {
                                other != id
                                    && vehicle.trans.pos.xy().is_close(car.trans.pos.xy(), 15.0)
                            })
                    }
                    _ => false,
                };
                if walker_hold
                    && zebras.iter().zip(&mut empty).any(|(zebra, empty)| {
                        zebra.project_dist2(car.trans.pos)
                            <= (car.vehicle.kind.width() * 0.5 + 1.0).powi(2)
                            && *empty.get_or_insert_with(|| {
                                ctx.g.world.humans.iter().all(|(_, walker)| {
                                    walker.collider.is_none()
                                        || zebra.project_dist2(walker.trans.pos) > 2.0f32.powi(2)
                                })
                            })
                    })
                {
                    *empty_zebra_holds.entry(category).or_insert(0) += 1;
                }
            }
        }
        let mut heads = BTreeMap::<LaneID, (f32, crate::VehicleID)>::new();
        for &id in cars.keys() {
            let car = &ctx.g.world.vehicles[id];
            match car.it.get_travers().map(|step| step.kind) {
                Some(TraverseKind::Turn(turn)) if turn.parent == junction => {
                    if entered.insert(id, (turn.src, tick)).is_none() {
                        if let Some(since) = head_since.remove(&id) {
                            longest_head_wait = longest_head_wait.max(tick - since);
                        }
                    }
                }
                Some(TraverseKind::Lane(from)) => {
                    if let Some(end) = approach_ends.get(&from) {
                        let to_line = end.distance(car.trans.pos);
                        let head = heads.entry(from).or_insert((to_line, id));
                        if to_line < head.0 {
                            *head = (to_line, id);
                        }
                    }
                }
                _ => {}
            }
        }
        for &(to_line, id) in heads.values() {
            if to_line <= HEAD_REACH {
                head_since.entry(id).or_insert(tick);
            }
        }
        let entering = crate::transportation::road::roundabout_entries(&ctx.g);
        entry_ticks += u64::from(!entering.is_empty());
        simultaneous_entry_ticks += u64::from(
            entering
                .iter()
                .any(|&(_, road)| entering.iter().any(|&(_, other)| other != road)),
        );
        if let Some((sunk, a, b)) = deepest_vehicle_overlap(&ctx.g) {
            if sunk > BODY_OVERLAP_TOLERANCE && overlap_pairs.insert((a, b)) {
                eprintln!(
                    "OVERLAP tick={tick} sunk={sunk:.2}\n  {}\n  {}",
                    describe_vehicle(&ctx.g, a),
                    describe_vehicle(&ctx.g, b)
                );
            }
            if sunk > deepest_overlap.0 {
                deepest_overlap = (sunk, tick, Some((a, b)));
                overlap_pair = [a, b].map(|id| describe_vehicle(&ctx.g, id));
            }
        }
        // Measure physical progress from the approach through the receiving
        // lane, including cars that are still held before the ring.
        let mut current_vehicle_stop = 0;
        for (&id, (_, anchor, last_progress)) in &mut cars {
            let position = ctx.g.world.vehicles[id].trans.pos;
            if !position.is_close(*anchor, 0.5) {
                (*anchor, *last_progress) = (position, tick);
            }
            let stop = tick - *last_progress;
            current_vehicle_stop = current_vehicle_stop.max(stop);
            if stop > longest_vehicle_stop {
                longest_vehicle_stop = stop;
                let car = &ctx.g.world.vehicles[id];
                worst_stop = Some((tick, id, car.it.get_travers().copied(), position));
            }
            if stop > MAX_VEHICLE_STOP && stuck_cars.insert(id) {
                let car = &ctx.g.world.vehicles[id];
                let holds = ctx.g.read::<QueueDiagnostics>();
                let reason = car
                    .it
                    .get_travers()
                    .and_then(|&step| holds.recent_hold(id, step, revision, ctx.g.get_tick()));
                let other = match reason {
                    Some(
                        QueueHoldReason::Leader(handle)
                        | QueueHoldReason::Pedestrian(handle)
                        | QueueHoldReason::Conflict(Some(handle)),
                    ) => ctx
                        .g
                        .read::<TransportGrid>()
                        .get(handle)
                        .map(|(pos, state)| (pos, state.dir, state.speed)),
                    _ => None,
                };
                eprintln!("CHAIN tick={tick} {}", hold_chain(&ctx.g, id, revision));
                eprintln!("delay tick={tick} car={id:?} pose={position:?} traversal={:?} next={:?} hold={reason:?} other={other:?} speed={}", car.it.get_travers(), car.it.get_route().and_then(|route| route.reversed_route.last()), car.speed.0);
            }
        }
        if current_vehicle_stop > 6 * MAX_VEHICLE_STOP {
            // Locked: the rest of the run would only prove it again.
            break;
        }
        if tick % OBSERVE_PERIOD != 0 {
            continue;
        }
        let mut current_walker_stop = 0;
        for (&id, (_, anchor, last_progress)) in &mut walkers {
            let position = ctx.g.world.humans[id].trans.pos;
            if !position.is_close(*anchor, 0.5) {
                (*anchor, *last_progress) = (position, tick);
            }
            if tick - *last_progress >= STOP_WINDOW
                && carriageway.iter().any(|(lane, width)| {
                    let (center, _) = lane.project_segment_2d(position.xy());
                    (center.z - position.z).abs() <= 0.65
                        && center.xy().is_close(position.xy(), width + 0.3)
                })
            {
                current_walker_stop = current_walker_stop.max(tick - *last_progress);
            }
        }
        longest_walker_stop = longest_walker_stop.max(current_walker_stop);
        let stuck = current_vehicle_stop >= STOP_WINDOW || current_walker_stop >= STOP_WINDOW;
        clear_ticks = if stuck {
            0
        } else {
            clear_ticks + OBSERVE_PERIOD
        };
        active_clear_ticks = if stuck || cars.is_empty() {
            0
        } else {
            active_clear_ticks + OBSERVE_PERIOD
        };
        longest_active_clear = longest_active_clear.max(active_clear_ticks);
        if (arrived_cars, arrived_walkers) == (total_cars, total_walkers)
            && clear_ticks > 5 * STOP_WINDOW
        {
            break;
        }
    }
    eprintln!(
        "deepest body overlap {deepest_overlap:?}\n  {}\n  {}",
        overlap_pair[0], overlap_pair[1]
    );
    eprintln!("peak active {peak_traffic}, longest vehicle stop {longest_vehicle_stop}, longest carriageway walker stop {longest_walker_stop}, longest active clear ticks {longest_active_clear}, final clear ticks {clear_ticks}");
    let cars_per_game_hour =
        arrived_cars as f64 * prototypes::TICKS_PER_HOUR as f64 / last_car_arrival as f64;
    eprintln!("arrived_cars={arrived_cars} arrived_walkers={arrived_walkers} last_car_arrival_tick={last_car_arrival} cars_per_game_hour={cars_per_game_hour:.2} cars_stopped_over_five_minutes={}",
        stuck_cars.len());
    eprintln!("SERVED per approach lane (count, last arrival): {served:?}");
    // A head that never drove onto the ring has waited until the run ended.
    for &since in head_since.values() {
        longest_head_wait = longest_head_wait.max(last_tick - since);
    }
    eprintln!("entry_ticks={entry_ticks} simultaneous_entry_ticks={simultaneous_entry_ticks}");
    eprintln!("stopped_samples={stopped_by_reason:?} empty_zebra_hold_ticks={empty_zebra_holds:?} worst_stop={worst_stop:?}");
    if !cars.is_empty() {
        let cycles = crate::transportation::road::movement_cycles_at_cutoff(&ctx.g);
        eprintln!("movement_cycles={cycles:?}");
        for &id in cars.keys() {
            let car = &ctx.g.world.vehicles[id];
            if car
                .it
                .get_travers()
                .is_some_and(|step| matches!(step.kind, TraverseKind::Turn(_)))
            {
                eprintln!("unfinished ring vehicle id={id:?} collider={:?} trans={:?} speed={} current={:?} next point={:?}",
                    car.collider, car.trans, car.speed.0, car.it.get_travers(), car.it.get_point());
            }
        }
    }
    let mut problems = Vec::new();
    if !empty_zebra_holds.is_empty() {
        problems.push(format!(
            "vehicles stopped at crosswalks nobody was on: {empty_zebra_holds:?}"
        ));
    }
    if deepest_overlap.0 > BODY_OVERLAP_TOLERANCE {
        problems.push(format!(
            "two vehicles sank {:.2} m into each other at tick {}: {:?}\n  {}\n  {}",
            deepest_overlap.0,
            deepest_overlap.1,
            deepest_overlap.2,
            overlap_pair[0],
            overlap_pair[1],
        ));
    }
    if !stuck_cars.is_empty() {
        problems.push(format!(
            "{} vehicles stopped more than {MAX_VEHICLE_STOP} ticks, longest stop {longest_vehicle_stop} ticks",
            stuck_cars.len(),
        ));
    }
    if longest_walker_stop >= STOP_WINDOW {
        problems.push(format!(
            "a walker stood on the carriageway for {longest_walker_stop} ticks"
        ));
    }
    if (arrived_cars, arrived_walkers) != (total_cars, total_walkers) {
        problems.push(format!(
            "unfinished after {SOAK_TICKS} ticks: {} driving, {} pending, {} walking",
            cars.len(),
            pending.len(),
            walkers.len()
        ));
    }
    if clear_ticks <= 5 * STOP_WINDOW {
        problems.push(format!("only {clear_ticks} final clear ticks"));
    }
    if longest_active_clear <= 5 * STOP_WINDOW {
        problems.push("no five-minute clearance window with vehicles moving".to_string());
    }
    SoakReport {
        overlap_pairs: overlap_pairs.len(),
        unfinished: (arrived_cars, arrived_walkers) != (total_cars, total_walkers),
        longest_walker_stop,
        empty_zebra_holds: empty_zebra_holds.values().sum(),
        arrived_cars,
        cars_per_game_hour,
        longest_vehicle_stop,
        longest_head_wait,
        stuck_cars: stuck_cars.len(),
        deepest_overlap: deepest_overlap.0,
        simultaneous_entry_ticks,
        entry_ticks,
        problems,
    }
}

/// A stop this long is a lock, not a wait: the soak gives up on a run at six times
/// the five minutes a vehicle may stand.
const LOCKED_STOP: u64 = 2_000;

impl SoakReport {
    /// Nothing locked: every car and walker got through, none stood as long as a
    /// lock, no walker stood on the carriageway and no car stood at an empty zebra.
    fn assert_unlocked(&self) {
        assert!(!self.unfinished, "cars or walkers never got through: {:#?}", self.problems);
        assert!(
            self.longest_vehicle_stop < LOCKED_STOP,
            "a vehicle stood for {} ticks",
            self.longest_vehicle_stop
        );
        assert!(
            self.longest_walker_stop < prototypes::TICKS_PER_MINUTE,
            "a walker stood on the carriageway for {} ticks",
            self.longest_walker_stop
        );
        assert_eq!(self.empty_zebra_holds, 0, "cars stood at empty crosswalks");
    }

    fn assert_clean(&self, min_cars_per_game_hour: f64) {
        assert!(self.problems.is_empty(), "{:#?}", self.problems);
        assert!(
            self.cars_per_game_hour >= min_cars_per_game_hour,
            "only {:.1} vehicles per game hour got through",
            self.cars_per_game_hour
        );
    }
}

/// Follows what each vehicle waits for, from `id` to the end of the chain: a
/// walker, a vehicle that waits for nothing the diagnostics know of, or a loop.
fn hold_chain(
    sim: &Simulation,
    id: crate::VehicleID,
    revision: crate::transportation::queue_diagnostics::QueueRevision,
) -> String {
    use crate::transportation::queue_diagnostics::{QueueDiagnostics, QueueHoldReason};
    use crate::transportation::{ColliderOwnerLookup, TraversalOwner};

    let diagnostics = sim.read::<QueueDiagnostics>();
    let grid = sim.read::<TransportGrid>();
    let mut chain = Vec::new();
    let mut current = id;
    for _ in 0..16 {
        let car = &sim.world().vehicles[current];
        let place = match car.it.get_travers().map(|step| step.kind) {
            Some(TraverseKind::Lane(lane)) => format!("lane {lane:?}"),
            Some(TraverseKind::Turn(turn)) => format!("turn {:?}>{:?}", turn.src, turn.dst),
            None => "none".to_string(),
        };
        let reason = car
            .it
            .get_travers()
            .and_then(|&step| diagnostics.recent_hold(current, step, revision, sim.get_tick()));
        chain.push(format!("{current:?}@{place} v{:.1} {reason:?}", car.speed.0));
        let handle = match reason {
            Some(
                QueueHoldReason::Leader(handle)
                | QueueHoldReason::Pedestrian(handle)
                | QueueHoldReason::Conflict(Some(handle)),
            ) => handle,
            _ => break,
        };
        match grid.collider_owner(sim.world(), handle) {
            ColliderOwnerLookup::Owned(TraversalOwner::Vehicle(next)) => {
                if chain.iter().any(|entry| entry.starts_with(&format!("{next:?}@"))) {
                    chain.push(format!("LOOP back to {next:?}"));
                    break;
                }
                current = next;
            }
            ColliderOwnerLookup::Owned(TraversalOwner::Human(walker)) => {
                chain.push(format!("walker {walker:?}"));
                break;
            }
            _ => break,
        }
    }
    chain.join("\n    -> ")
}

fn describe_vehicle(sim: &Simulation, id: crate::VehicleID) -> String {
    let car = &sim.world().vehicles[id];
    format!(
        "{id:?} {:?} {:?} {:.2},{:.2} dir {:.2},{:.2} v {:.2} {:?}",
        car.vehicle.kind,
        car.vehicle.state,
        car.trans.pos.x,
        car.trans.pos.y,
        car.trans.dir.x,
        car.trans.dir.y,
        car.speed.0,
        car.it.get_travers().map(|step| step.kind)
    )
}

/// The distance between two body segments. `Segment::distance` takes segments that lie on one
/// line, such as two cars queued on a straight lane, for crossing ones, whatever their gap:
/// so only a proper crossing is zero here, and the rest is the least distance between ends.
fn body_distance(a: &geom::Segment, b: &geom::Segment) -> f32 {
    if a.intersection_point(b).is_some() {
        return 0.0;
    }
    [
        b.project(a.src).distance(a.src),
        b.project(a.dst).distance(a.dst),
        a.project(b.src).distance(b.src),
        a.project(b.dst).distance(b.dst),
    ]
    .into_iter()
    .fold(f32::MAX, f32::min)
}

/// How deep the two closest driving vehicle bodies sink into each other, in
/// metres: the swept clearance two vehicles keep, less the distance between
/// their bodies. Zero or less means every pair keeps its full clearance.
/// Every pair counts: cars crossing from different lanes, cars queueing behind
/// each other on one lane or one turn, and cars on the exit lanes.
fn deepest_vehicle_overlap(sim: &Simulation) -> Option<(f32, crate::VehicleID, crate::VehicleID)> {
    use crate::transportation::junction_admission::VEHICLE_BODY_RADIUS;
    use crate::transportation::VehicleState;

    let bodies = sim
        .world()
        .vehicles
        .iter()
        .filter(|(_, car)| {
            matches!(car.vehicle.state, VehicleState::Driving) && car.it.get_point().is_some()
        })
        .map(|(id, car)| {
            let half = car.vehicle.kind.width() * 0.5 - VEHICLE_BODY_RADIUS;
            let body = car.trans.dir * half;
            let body = geom::Segment3::new(car.trans.pos - body, car.trans.pos + body);
            (id, car.trans.pos.z, body.flatten())
        })
        .collect::<Vec<_>>();
    let mut deepest = None::<(f32, crate::VehicleID, crate::VehicleID)>;
    for (i, (a, a_height, a_body)) in bodies.iter().enumerate() {
        for (b, b_height, b_body) in &bodies[i + 1..] {
            if (a_height - b_height).abs() > 5.0 {
                continue;
            }
            let sunk = 2.0 * VEHICLE_BODY_RADIUS - body_distance(a_body, b_body);
            if deepest.is_none_or(|(most, ..)| sunk > most) {
                deepest = Some((sunk, *a, *b));
            }
        }
    }
    deepest
}

// One staged car: its arm and exit arm, the metres before the mouth where it
// starts, and its initial speed.
type StagedCar = (usize, usize, f32, f32);

/// Cars staged on one lane start at least this far apart.
const STAGING_SPACING: f32 = 6.0;

/// Deterministic generator, so a locked sample can be replayed from its seed.
struct SampleRng(u64);

impl SampleRng {
    fn below(&mut self, n: u64) -> u64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (self.0 >> 33) % n
    }
}

/// The kind of the `index`th staged car: one in eight is a bus and one in eight
/// a truck, as the longest vehicles are the hardest to merge and pass.
fn staged_kind(arm: usize, exit: usize, index: usize) -> VehicleKind {
    match (arm + exit + index) % 8 {
        0 => VehicleKind::Bus,
        1 => VehicleKind::Truck,
        _ => VehicleKind::Car,
    }
}

/// What a few cars and walkers did crossing a ring.
struct RingRun {
    unfinished_cars: usize,
    unfinished_walkers: usize,
    cycles: Vec<Vec<crate::VehicleID>>,
    deepest_overlap: f32,
}

impl RingRun {
    /// Everyone arrived, nobody waits on anybody, and no two bodies of any
    /// vehicles, on the ring or on the lanes either side, sank into each other
    /// beyond the tolerance.
    fn is_clean(&self) -> bool {
        self.unfinished_cars == 0
            && self.unfinished_walkers == 0
            && self.cycles.is_empty()
            && self.deepest_overlap <= BODY_OVERLAP_TOLERANCE
    }
}

impl std::fmt::Debug for RingRun {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "{} cars and {} walkers unfinished, wait cycles {:?}, bodies sank {:.2} m",
            self.unfinished_cars, self.unfinished_walkers, self.cycles, self.deepest_overlap
        )
    }
}

/// Runs a few cars and walkers through a ring until everyone arrives, or
/// gives up and reports who is still stuck.
fn run_ring(
    directions: &[f32],
    radius: f32,
    cars: &[StagedCar],
    walkers: usize,
    rng: &mut SampleRng,
) -> RingRun {
    use crate::utils::par_command_buffer::SimDrop;

    const TICK_LIMIT: u64 = 6_000;
    // Nobody has moved for this many ticks: the rest will not arrive.
    const STALL_LIMIT: u64 = 1_500;
    // Longest walk, in metres, a staged pedestrian sets out on.
    const MAX_WALK: f32 = 80.0;
    let (mut ctx, junction, ends) = roundabout_fixture(directions, radius, false);
    let mut schedule = roundabout_hotfix_movement_only();
    let (approaches, exits, sidewalks) = {
        let map = ctx.g.map();
        let inter = map.get(junction).unwrap();
        let roads = ends
            .iter()
            .map(|&end| {
                let other = junction_at(&map, end);
                inter
                    .roads
                    .iter()
                    .map(|&id| map.get(id).unwrap())
                    .find(|road| road.other_end(junction) == Some(other))
                    .unwrap()
            })
            .collect::<Vec<_>>();
        let approaches = roads
            .iter()
            .map(|road| {
                road.incoming_lanes_to(junction)
                    .iter()
                    .filter(|(_, kind)| kind.vehicles())
                    .map(|&(lane, _)| lane)
                    .collect::<Vec<_>>()
            })
            .collect::<Vec<_>>();
        let exits = roads
            .iter()
            .map(|road| {
                road.outgoing_lanes_from(junction)
                    .iter()
                    .find(|(_, kind)| kind.vehicles())
                    .unwrap()
                    .0
            })
            .collect::<Vec<_>>();
        let sidewalks = roads
            .iter()
            .flat_map(|road| {
                let sidewalks = road.sidewalks(junction);
                [sidewalks.incoming.unwrap(), sidewalks.outgoing.unwrap()]
            })
            .collect::<Vec<_>>();
        (approaches, exits, sidewalks)
    };
    // (distance before the mouth, speed, vehicle length) of the cars staged on each arm
    let mut staged = std::collections::BTreeMap::<usize, Vec<(f32, f32, f32)>>::new();
    let mut driving = Vec::new();
    for (i, &(arm, exit, before_mouth, speed)) in cars.iter().enumerate() {
        let lane = approaches[arm][i % approaches[arm].len()];
        let kind = staged_kind(arm, exit, i);
        // A car staged beside or inside another one would start overlapped, and
        // one that starts too close behind a slower car cannot stop in time, so
        // stage it further back than the other cars of its arm.
        let starts = staged.entry(arm).or_default();
        let stopping = |speed: f32| speed * speed / (2.0 * VehicleKind::Car.deceleration());
        let mut before_mouth = before_mouth;
        while starts.iter().any(|&(start, other_speed, other_length)| {
            let behind = if before_mouth > start {
                speed
            } else {
                other_speed
            };
            (start - before_mouth).abs()
                < STAGING_SPACING
                    + (kind.width() + other_length - 2.0 * VehicleKind::Car.width()).max(0.0) * 0.5
                    + stopping(behind)
        }) {
            before_mouth += STAGING_SPACING;
        }
        starts.push((before_mouth, speed, kind.width()));
        let id = try_staged_vehicle(&mut ctx.g, kind, lane, exits[exit], before_mouth)
            .unwrap_or_else(|| {
                panic!("car {i} of {cars:?} cannot start {before_mouth} m before the mouth of {lane:?}")
            });
        ctx.g.world.vehicles[id].speed.0 = speed;
        let end = ctx
            .g
            .map()
            .get(exits[exit])
            .unwrap()
            .points
            .point_along(50.0);
        driving.push((id, end));
    }
    let mut walking = Vec::new();
    if walkers > 0 {
        let house = ctx.build_house_near(ends[0].xy());
        ctx.g
            .write::<crate::souls::residence::Residences>()
            .by_building
            .get_mut(&house)
            .unwrap()
            .capacity = walkers as _;
        for i in 0..walkers {
            let (start, end, route) = {
                let map = ctx.g.map();
                let near_mouth = |lane: &crate::map::Lane, distance| {
                    lane.points.point_along(if lane.dst == junction {
                        lane.points.length() - distance
                    } else {
                        distance
                    })
                };
                // A walk that the sidewalks only offer by way of the next
                // junction is no ring traffic: pick walks that stay at this one.
                loop {
                    let from = map.get(sidewalks[(i + rng.below(12) as usize) % sidewalks.len()]);
                    let to = map.get(sidewalks[(i + 3 + rng.below(5) as usize) % sidewalks.len()]);
                    let start = near_mouth(from.unwrap(), 3.0 + rng.below(20) as f32);
                    let end = near_mouth(to.unwrap(), 12.0);
                    let route = Itinerary::route(
                        Tick(ctx.g.get_tick()),
                        start,
                        end,
                        &map,
                        PathKind::Pedestrian,
                    )
                    .unwrap();
                    let walk = route.remaining_path(&map, start).map_or(f32::MAX, |path| {
                        path.windows(2).map(|pair| pair[0].distance(pair[1])).sum()
                    });
                    if walk <= MAX_WALK {
                        break (start, end, route);
                    }
                }
            };
            let id = roundabout_hotfix_walker(&mut ctx.g, house, start, route);
            walking.push((id, end));
        }
    }
    let mut stranded_walkers = 0;
    let mut deepest_overlap = f32::MIN;
    let mut last_motion = 0;
    for tick in 0..TICK_LIMIT {
        if (driving.is_empty() && walking.is_empty()) || tick - last_motion > STALL_LIMIT {
            break;
        }
        ctx.g.tick(&mut schedule, &[]);
        let moving = driving
            .iter()
            .any(|&(id, _)| ctx.g.world.vehicles[id].speed.0.abs() > 0.2)
            || walking
                .iter()
                .any(|&(id, _)| ctx.g.world.humans[id].speed.0.abs() > 0.1);
        if moving {
            last_motion = tick;
        }
        if let Some((sunk, _, _)) = deepest_vehicle_overlap(&ctx.g) {
            deepest_overlap = deepest_overlap.max(sunk);
        }
        let arrived = driving
            .iter()
            .filter(|&&(id, end)| {
                let car = &ctx.g.world.vehicles[id];
                car.it.get_point().is_none() && car.trans.pos.is_close(end, 0.01)
            })
            .map(|&(id, _)| id)
            .collect::<Vec<_>>();
        for id in arrived {
            driving.retain(|&(car, _)| car != id);
            ctx.g
                .world
                .vehicles
                .remove(id)
                .unwrap()
                .sim_drop(id, &mut ctx.g);
        }
        walking.retain(|&(id, end)| {
            let walker = &ctx.g.world.humans[id];
            if walker.it.get_point().is_some() {
                return true;
            }
            // A walker whose itinerary ran out short of its destination never got there.
            stranded_walkers += usize::from(!walker.trans.pos.is_close(end, 1.0));
            false
        });
    }
    RingRun {
        unfinished_cars: driving.len(),
        unfinished_walkers: stranded_walkers + walking.len(),
        cycles: crate::transportation::road::movement_cycles_at_cutoff(&ctx.g),
        deepest_overlap,
    }
}

/// Arms spread evenly round the ring.
fn ring_directions(arms: usize) -> Vec<f32> {
    (0..arms)
        .map(|arm| 360.0 * arm as f32 / arms as f32)
        .collect()
}

/// A random crowd of cars and walkers for a ring with `arms` arms.
fn random_crowd(arms: usize, rng: &mut SampleRng) -> (Vec<StagedCar>, usize, u64) {
    loop {
        let count = 4 + rng.below(5) as usize;
        let cars: Vec<StagedCar> = (0..count)
            .map(|_| {
                (
                    rng.below(arms as u64) as usize,
                    rng.below(arms as u64) as usize,
                    1.0 + rng.below(90) as f32 * 0.5,
                    [0.0, 4.0, 7.0][rng.below(3) as usize],
                )
            })
            .collect();
        if cars.iter().any(|&(arm, exit, ..)| arm == exit) {
            continue;
        }
        let walkers = 8 * rng.below(6) as usize;
        return (cars, walkers, rng.0);
    }
}

/// Every radius the road tool offers for a ring with `arms` arms, from the least
/// one up to the largest, a few metres apart.
fn buildable_radii(arms: usize) -> Vec<f32> {
    use crate::map::RoundaboutPolicy;

    let least = RoundaboutPolicy::min_radius(arms).unwrap();
    let mut radii = (0..)
        .map(|step| least + 3.0 * step as f32)
        .take_while(|&radius| radius < RoundaboutPolicy::MAX_RADIUS)
        .collect::<Vec<_>>();
    radii.push(RoundaboutPolicy::MAX_RADIUS);
    radii
}

/// Random crowds of cars, buses, trucks and walkers cross rings of `arms` arms of
/// every size the road tool offers: all of them arrive, nobody waits on anybody
/// for ever, and no two vehicles sink into each other.
fn assert_random_traffic_never_locks(arms: usize) {
    random_traffic_never_locks(arms, 0x5eed_0000, 4);
}

fn random_traffic_never_locks(arms: usize, seed: u64, samples: usize) {
    let directions = ring_directions(arms);
    let mut rng = SampleRng(seed + arms as u64);
    let (mut run, mut unclean) = (0, Vec::new());
    for radius in buildable_radii(arms) {
        for _ in 0..samples {
            let (cars, walkers, seed) = random_crowd(arms, &mut rng);
            let outcome = run_ring(&directions, radius, &cars, walkers, &mut SampleRng(seed));
            if !outcome.is_clean() {
                unclean.push((radius, cars, walkers, seed, format!("{outcome:?}")));
            }
            run += 1;
        }
    }
    assert!(
        unclean.is_empty(),
        "{} of {run} samples on rings of {arms} arms locked or overlapped: {unclean:?}",
        unclean.len()
    );
}

#[test]
fn roundabout_three_arm_random_traffic_never_locks_at_any_buildable_size() {
    assert_random_traffic_never_locks(3);
}

#[test]
fn roundabout_four_arm_random_traffic_never_locks_at_any_buildable_size() {
    assert_random_traffic_never_locks(4);
}

#[test]
fn roundabout_five_arm_random_traffic_never_locks_at_any_buildable_size() {
    assert_random_traffic_never_locks(5);
}

#[test]
fn roundabout_six_arm_random_traffic_never_locks_at_any_buildable_size() {
    assert_random_traffic_never_locks(6);
}

#[test]
fn roundabout_seven_arm_random_traffic_never_locks_at_any_buildable_size() {
    assert_random_traffic_never_locks(7);
}

/// The driving turn from the arm that ends at `from` to the arm that ends at `to`,
/// of the first of its lanes that has one.
fn turn_between(map: &Map, junction: IntersectionID, from: Vec3, to: Vec3) -> TurnID {
    let inter = map.get(junction).unwrap();
    let arm = |end: Vec3| {
        let other = junction_at(map, end);
        *inter
            .roads
            .iter()
            .find(|&&road| map.get(road).unwrap().other_end(junction) == Some(other))
            .unwrap()
    };
    let (from, to) = (arm(from), arm(to));
    inter
        .turns()
        .filter(|turn| turn.kind == TurnKind::Driving)
        .map(|turn| turn.id)
        .find(|id| map.lanes()[id.src].parent == from && map.lanes()[id.dst].parent == to)
        .unwrap()
}

/// A vehicle standing `along` metres into `turn`, ready to drive on to its end.
fn staged_on_turn(
    sim: &mut Simulation,
    kind: VehicleKind,
    turn: TurnID,
    along: f32,
) -> crate::VehicleID {
    let (start, dir, ahead, terminal) = {
        let map = sim.map();
        let points = map
            .get(turn.parent)
            .unwrap()
            .raw_turn(turn)
            .unwrap()
            .points
            .clone();
        let start = points.point_along(along);
        let mut passed = 0.0;
        let mut ahead = Vec::new();
        for pair in points.as_slice().windows(2) {
            passed += pair[0].distance(pair[1]);
            if passed > along + 0.001 {
                ahead.push(pair[1]);
            }
        }
        let dir = (ahead[0] - start).normalize();
        let terminal = map.get(turn.dst).unwrap().points.point_along(50.0);
        ahead.reverse();
        (start, dir, ahead, terminal)
    };
    // Spawning refuses to put a vehicle on top of another one, as a vehicle
    // that an old save left sunk into another is: spawn at the turn's start,
    // wherever it is clear, and set it down where it is wanted.
    let first = {
        let map = sim.map();
        let points = map
            .get(turn.parent)
            .unwrap()
            .raw_turn(turn)
            .unwrap()
            .points
            .clone();
        let first = points.first();
        (first, (points.as_slice()[1] - first).normalize())
    };
    let id = spawn_driving_vehicle(sim, kind, Transform::new_dir(start, dir))
        .or_else(|| spawn_driving_vehicle(sim, kind, Transform::new_dir(first.0, first.1)))
        .unwrap();
    sim.world.vehicles[id].trans = Transform::new_dir(start, dir);
    sim.world.vehicles[id].it = Itinerary {
        kind: ItineraryKind::Route(
            Route {
                reversed_route: vec![forward_lane(turn.dst)],
                end_pos: terminal,
                cur: Traversable::new(TraverseKind::Turn(turn), TraverseDirection::Forward),
                target: ItineraryTarget::DirectedLane(turn.dst, 50.0),
            },
            PathKind::Vehicle,
        ),
        reversed_local_path: ahead,
        ..Itinerary::default()
    };
    id
}

/// The least radius the road tool offers for a ring of six arms.
fn six_arm_radius() -> f32 {
    crate::map::RoundaboutPolicy::min_radius(6).unwrap()
}

const SIX_ARMS: [f32; 6] = [0.0, 60.0, 120.0, 180.0, 240.0, 300.0];

// A car leaving an arm and a car entering by the neighbouring lane head for
// each other at the mouth, at rest and at speed. Neither may hold the other for
// ever, and neither may drive through the other's body: the swept path of a car
// that is still coming, 8 m off, must keep it braking while the bodies are apart.
#[test]
fn roundabout_opposed_mouth_lanes_pass() {
    for speed in [0.0, 9.0] {
        let cars = [(3, 5, 4.0, speed), (5, 4, 22.0, speed)];
        let run = run_ring(&SIX_ARMS, six_arm_radius(), &cars, 0, &mut SampleRng(0));
        assert!(run.is_clean(), "{speed} m/s: {run:?}");
    }
}

// An entering car is pinched against a ring car that stopped behind it.
// The car that is ahead on the ring must be free to move on.
#[test]
fn roundabout_pinched_merge_releases_the_leader() {
    let cars = [
        (0, 2, 17.5, 0.0),
        (5, 4, 10.5, 4.0),
        (5, 2, 16.5, 0.0),
        (5, 4, 25.0, 4.0),
    ];
    let run = run_ring(&SIX_ARMS, six_arm_radius(), &cars, 0, &mut SampleRng(0));
    assert!(run.is_clean(), "{run:?}");
}

/// The least distance between the entry and exit paths of a ring of `arms` arms
/// of `radius`, where every arm has `lanes` lanes each way (the lanes of arm `i`
/// are `1 + i % 3` when there is none).
fn path_clearance_of_ring(arms: usize, radius: f32, lanes: Option<u32>) -> f32 {
    let (ctx, junction, _) =
        roundabout_fixture_with_lanes(&ring_directions(arms), radius, false, true, |arm| {
            lanes.unwrap_or(1 + (arm % 3) as u32)
        });
    let clearance = ctx
        .g
        .map()
        .get(junction)
        .unwrap()
        .roundabout_path_clearance();
    clearance
        .unwrap_or_else(|| panic!("no ring of {arms} arms and {radius} m with {lanes:?} lanes"))
}

// The least radius per arm count is what the roads allow: from it on, every
// radius keeps the entry and exit paths a bus and a gap apart, even for roads of
// three lanes each way; a metre and a half less does not.
#[test]
fn roundabout_minimum_radius_keeps_entry_and_exit_paths_apart() {
    use crate::map::{RoundaboutPolicy, ROUNDABOUT_PATH_CLEARANCE};

    for arms in 3..=11 {
        let least = RoundaboutPolicy::min_radius(arms).unwrap();
        for lanes in [Some(3), None] {
            for radius in [
                least,
                least + 2.5,
                least + 10.0,
                RoundaboutPolicy::MAX_RADIUS,
            ] {
                let radius = radius.min(RoundaboutPolicy::MAX_RADIUS);
                let clearance = path_clearance_of_ring(arms, radius, lanes);
                assert!(
                    clearance >= ROUNDABOUT_PATH_CLEARANCE,
                    "{arms} arms of {lanes:?} lanes, radius {radius} m: paths {clearance:.2} m apart"
                );
            }
        }
        let clearance = path_clearance_of_ring(arms, least - 1.5, Some(3));
        assert!(
            clearance < ROUNDABOUT_PATH_CLEARANCE,
            "{arms} arms: {least} m is more than the roads need, paths are {clearance:.2} m apart at {} m",
            least - 1.5
        );
    }
    // No radius the tool offers is big enough for a ring of twelve arms.
    assert_eq!(RoundaboutPolicy::min_radius(12), None);
}

// The road tool refuses a ring below the least radius for its roads, and says
// what the least radius is.
#[test]
fn roundabout_policy_below_the_minimum_radius_is_refused_with_the_least_radius() {
    use crate::map::{ConnectionError, RoundaboutPolicy};
    use crate::world_command::{Rejection, WorldCommand};

    for arms in [3, 4, 5, 6, 7, 12] {
        let (ctx, junction, _) =
            roundabout_fixture_with_lanes(&ring_directions(arms), 50.0, false, false, |_| 1);
        let policy = |radius: f32| {
            let mut turn = ctx.g.map().get(junction).unwrap().turn_policy;
            turn.roundabout = Some(RoundaboutPolicy { radius });
            WorldCommand::MapUpdateIntersectionPolicy {
                inter: junction,
                turn,
                light: LightPolicy::NoLights,
            }
        };
        let Some(least) = RoundaboutPolicy::min_radius(arms) else {
            assert_eq!(
                policy(RoundaboutPolicy::MAX_RADIUS - 5.0)
                    .preview(&ctx.g)
                    .err(),
                Some(Rejection::WaterConnection(
                    ConnectionError::RoundaboutTooSmall(0)
                ))
            );
            continue;
        };
        let refused = policy(least - 0.5).preview(&ctx.g).unwrap_err();
        assert_eq!(
            refused,
            Rejection::WaterConnection(ConnectionError::RoundaboutTooSmall(least.ceil() as u16))
        );
        assert!(
            ConnectionError::RoundaboutTooSmall(least.ceil() as u16)
                .to_string()
                .contains(&format!("{} m", least.ceil() as u16)),
            "the refusal names no radius"
        );
        policy(least).preview(&ctx.g).unwrap();
        // A ring that is there already is left alone by edits that keep its radius.
        let mut turn = ctx.g.map().get(junction).unwrap().turn_policy;
        turn.roundabout = Some(RoundaboutPolicy { radius: 10.0 });
        ctx.g
            .map_mut()
            .update_intersection(junction, |inter| inter.turn_policy = turn);
        turn.back_turns = !turn.back_turns;
        WorldCommand::MapUpdateIntersectionPolicy {
            inter: junction,
            turn,
            light: LightPolicy::NoLights,
        }
        .preview(&ctx.g)
        .unwrap();
    }
}

// The least radius also holds when roads are added to a ring that is there:
// the arm that would make the ring too small for its roads is refused, and the
// map is left as it was.
#[test]
fn roundabout_arm_that_outgrows_the_ring_is_refused_with_the_least_radius() {
    use crate::map::{
        ConnectionError, LanePatternBuilder, MapProject, ProjectFilter, RoundaboutPolicy,
    };
    use geom::Radians;

    for arms in [3usize, 4, 5, 6, 11] {
        let least = RoundaboutPolicy::min_radius(arms).unwrap();
        let (ctx, junction, _) =
            roundabout_fixture_with_lanes(&ring_directions(arms), least, false, false, |_| 1);
        let center = ctx.g.map().get(junction).unwrap().pos;
        let extra = |angle: f32| {
            let end = center.xy() + Radians::from_deg(angle).vec2() * 155.0;
            MapProject::ground(end.z(0.0))
        };
        let pattern = LanePatternBuilder::new().n_lanes(1).parking(false).build();
        let between = 180.0 / arms as f32;
        let roads = ctx.g.map().get(junction).unwrap().roads.len();
        let needed = RoundaboutPolicy::min_radius(arms + 1);
        let start = ctx.g.map().project(center, 0.0, ProjectFilter::INTER);
        let outcome = ctx
            .g
            .map_mut()
            .try_connect(start, extra(between), None, &pattern);
        match needed {
            Some(needed) if needed > least => assert_eq!(
                outcome.err(),
                Some(ConnectionError::RoundaboutTooSmall(needed.ceil() as u16)),
                "{arms} arms at {least} m took a further arm"
            ),
            None => assert_eq!(
                outcome.err(),
                Some(ConnectionError::RoundaboutTooSmall(0)),
                "{arms} arms at {least} m took a further arm"
            ),
            Some(_) => assert!(
                outcome.is_ok(),
                "{arms} arms at {least} m refused an arm that fits"
            ),
        }
        if needed.is_none_or(|needed| needed > least) {
            assert_eq!(ctx.g.map().get(junction).unwrap().roads.len(), roads);
            // The same arm is fine once the ring is large enough for it.
            if let Some(needed) = needed {
                ctx.g.map_mut().update_intersection(junction, |inter| {
                    inter.turn_policy.roundabout = Some(RoundaboutPolicy { radius: needed });
                });
                let start = ctx.g.map().project(center, 0.0, ProjectFilter::INTER);
                ctx.g
                    .map_mut()
                    .try_connect(start, extra(between), None, &pattern)
                    .unwrap();
                assert_eq!(ctx.g.map().get(junction).unwrap().roads.len(), roads + 1);
            }
        }
    }
}

// The deadlock detector sees a driver held at its hold line by ring traffic, so a
// lock that runs through the entry cannot hide from the tests.
#[test]
fn roundabout_cutoff_detector_sees_an_entry_held_by_ring_traffic() {
    let (mut ctx, junction, ends) = roundabout_fixture(&[0.0, 90.0, 180.0, 270.0], 20.0, false);
    let (entering, ring, hold, merge_at) = {
        let map = ctx.g.map();
        let entering = turn_between(&map, junction, ends[0], ends[2]);
        let ring = turn_between(&map, junction, ends[3], ends[1]);
        let inter = map.get(junction).unwrap();
        let geometry = inter.roundabout_geometry().unwrap();
        let entry = inter.raw_turn(entering).unwrap();
        let merge = entry.points.as_slice()
            [crate::transportation::junction_admission::roundabout_merge_index(entry, geometry)];
        let along = |points: &geom::PolyLine3, wanted: &dyn Fn(Vec3) -> bool| {
            (0..(points.length() * 20.0) as usize)
                .map(|step| step as f32 * 0.05)
                .find(|&along| wanted(points.point_along(along)))
                .unwrap()
        };
        // The car stops its nose a hair before the hold line, 4.6 m off the ring.
        let hold = along(&entry.points, &|point| {
            point.xy().distance(geometry.center.xy()) <= geometry.radius + 4.6 + 1.25
        });
        let ring_turn = inter.raw_turn(ring).unwrap();
        let merge_at = (0..(ring_turn.points.length() * 20.0) as usize)
            .map(|step| step as f32 * 0.05)
            .min_by(|a, b| {
                let distance = |along: &f32| ring_turn.points.point_along(*along).distance(merge);
                distance(a).total_cmp(&distance(b))
            })
            .unwrap();
        (entering, ring, hold, merge_at)
    };
    let waiting = staged_on_turn(&mut ctx.g, VehicleKind::Car, entering, hold);
    // A ring car stands at the port, held up by another in front of it.
    let at_the_port = staged_on_turn(&mut ctx.g, VehicleKind::Car, ring, merge_at);
    let ahead_of_it = staged_on_turn(&mut ctx.g, VehicleKind::Car, ring, merge_at + 5.0);
    let tick = ctx.g.get_tick();
    update_at(&mut ctx.g, tick + 1);
    let blockers = crate::transportation::road::stopped_vehicle_blockers(&ctx.g);
    assert!(
        [at_the_port, ahead_of_it]
            .iter()
            .any(|ring| blockers.get(&waiting) == Some(ring)),
        "{blockers:?}"
    );
}

// A save from before the fixes can hold two cars sunk into each other, nose to
// nose, that no step of either frees: they stood there for ever. After the load
// one of them drives on through, and both leave the ring.
#[test]
fn roundabout_pair_sunk_into_each_other_in_an_old_save_drives_free_after_load() {
    // A ring as tight as the old tool offered: its entry and exit paths cross.
    for separation in [2.0, 3.5, 5.0] {
        let (mut ctx, junction, ends) = roundabout_fixture(&SIX_ARMS, 8.0, false);
        let (entering, leaving, exit_lanes) = {
            let map = ctx.g.map();
            let entering = turn_between(&map, junction, ends[0], ends[1]);
            let leaving = turn_between(&map, junction, ends[1], ends[0]);
            (entering, leaving, [entering.dst, leaving.dst])
        };
        // Where the two turns run head-on into each other.
        let a = staged_on_turn(
            &mut ctx.g,
            VehicleKind::Car,
            entering,
            10.0 - separation * 0.5,
        );
        let b = staged_on_turn(
            &mut ctx.g,
            VehicleKind::Car,
            leaving,
            69.0 - separation * 0.5,
        );
        let (sunk, ..) = deepest_vehicle_overlap(&ctx.g).unwrap();
        assert!(
            sunk > -1.0,
            "the cars are not pinched: {sunk:.2} m sunk at {separation} m apart"
        );
        let mut loaded = load_legacy_roundabout(&ctx);
        let mut schedule = roundabout_hotfix_movement_only();
        for _ in 0..3000 {
            loaded.tick(&mut schedule, &[]);
        }
        for (car, lane) in [a, b].into_iter().zip(exit_lanes) {
            let car = &loaded.world.vehicles[car];
            assert_eq!(
                car.it.get_travers().map(|step| step.kind),
                Some(TraverseKind::Lane(lane)),
                "a car did not leave the ring ({separation} m apart)"
            );
        }
        assert!(
            crate::transportation::road::movement_cycles_at_cutoff(&loaded).is_empty(),
            "{separation} m apart"
        );
    }
}

// Samples of the random sweep at sizes the tool offers that the unfixed ring got
// wrong: cars rear-ending each other on the approach lane, and a car clipping the
// tail of another at the exit mouth. Arms, radius, walkers, seed and the cars.
#[rustfmt::skip]
const RING_REGRESSION_SAMPLES: &[(usize, f32, usize, u64, &[StagedCar])] = &[
    (3, 16.0, 24, 2544322492958793202, &[(0, 1, 27.5, 0.0), (1, 2, 15.0, 7.0), (2, 0, 14.5, 4.0), (0, 1, 29.0, 0.0), (1, 2, 4.5, 7.0)]),
    (4, 28.0, 32, 306878665905505853, &[(1, 2, 15.0, 0.0), (1, 3, 3.0, 0.0), (1, 3, 8.5, 7.0), (0, 1, 29.0, 0.0), (1, 2, 4.5, 7.0), (1, 3, 26.5, 4.0)]),
    (4, 40.0, 24, 8751396066490962731, &[(3, 1, 6.0, 0.0), (3, 1, 29.0, 7.0), (3, 2, 10.0, 7.0), (3, 2, 4.0, 0.0), (1, 2, 20.0, 0.0), (3, 0, 6.5, 4.0), (2, 3, 43.5, 7.0)]),
    (6, 50.0, 24, 11320129230611882683, &[(0, 4, 27.0, 7.0), (3, 0, 40.0, 7.0), (0, 4, 24.5, 4.0), (0, 1, 15.0, 0.0)]),
];

#[test]
fn roundabout_regression_samples_clear_without_contact() {
    for &(arms, radius, walkers, seed, cars) in RING_REGRESSION_SAMPLES {
        let run = run_ring(
            &ring_directions(arms),
            radius,
            cars,
            walkers,
            &mut SampleRng(seed),
        );
        assert!(
            run.is_clean(),
            "{cars:?} with {walkers} walkers on a {radius} m ring of {arms} arms: {run:?}"
        );
    }
}

#[test]
fn roadtools_roundabout_recovers_saved_two_arm_junctions() {
    for directions in [&[0.0, 180.0][..], &[0.0, 90.0][..]] {
        let (ctx, junction, _) = roundabout_fixture(directions, 18.0, false);
        let legacy_bytes = {
            let mut map = ctx.g.map_mut();
            let policy = map.get(junction).unwrap().turn_policy;
            map.update_intersection(junction, |inter| inter.turn_policy.roundabout = None);
            assert!(map
                .get(junction)
                .unwrap()
                .roads
                .iter()
                .all(|&id| { map.get(id).unwrap().interface_from(junction) < 18.0 }));
            map.intersections[junction].turn_policy = policy;
            Bincode::encode(&*map).unwrap()
        };
        let loaded: Map = Bincode::decode(&legacy_bytes).unwrap();
        let ring = loaded.get(junction).unwrap().roundabout_geometry().unwrap();
        assert_eq!(ring.radius, 18.0);
        assert!(loaded.is_yield_roundabout(junction));
        let saved = Bincode::encode(&loaded).unwrap();
        let reloaded: Map = Bincode::decode(&saved).unwrap();
        assert_eq!(Bincode::encode(&reloaded).unwrap(), saved);
    }
}

#[test]
fn roadtools_roundabout_preserves_imported_clips_on_reload() {
    use crate::map::{LanePatternBuilder, MapProject, ProjectFilter};

    let (ctx, junction, ends) = roundabout_fixture(&[0.0, 90.0, 180.0], 18.0, false);
    {
        let mut map = ctx.g.map_mut();
        let start = map.project(ends[0], 0.0, ProjectFilter::INTER);
        let short_end = ends[0] + vec3(0.0, 16.0, 0.0);
        let short = map
            .make_connection(
                start,
                MapProject::ground(short_end),
                None,
                &LanePatternBuilder::new().build(),
            )
            .unwrap()
            .1;
        let next = map.project(short_end, 0.0, ProjectFilter::INTER);
        map.make_connection(
            next,
            MapProject::ground(short_end + vec3(100.0, 0.0, 0.0)),
            None,
            &LanePatternBuilder::new().build(),
        )
        .unwrap();
        let junctions: Vec<_> = map.intersections().keys().collect();
        let roads: Vec<_> = map.roads().keys().collect();
        map.finalize_import(&junctions, &roads);
        assert!(map.roads()[short].interfaced_points().length() <= 10.001);
        assert!(map.get(junction).unwrap().roundabout_geometry().is_some());
    }

    let snapshot = ctx
        .g
        .encode_slot(crate::SnapshotRevision::new(1))
        .unwrap()
        .into_snapshot_bytes();
    let loaded =
        Simulation::load_compressed_snapshot(&snapshot, crate::MAX_SNAPSHOT_BYTES).unwrap();
    assert_eq!(loaded.hashes()["map"], ctx.g.hashes()["map"]);
    assert!(loaded.map().get(junction).unwrap().roundabout_geometry().is_some());
}

#[test]
fn roadtools_roundabout_resumes_a_full_legacy_snapshot_mid_turn() {
    let (mut ctx, junction, ends) = roundabout_fixture(&[0.0, 90.0], 18.0, false);
    let (from, to) = {
        let mut map = ctx.g.map_mut();
        map.update_intersection(junction, |inter| inter.turn_policy.roundabout = None);
        let center = map.get(junction).unwrap().pos;
        (
            lane_at(&map, ends[0], center),
            lane_at(&map, center, ends[1]),
        )
    };
    let id = staged_vehicle(&mut ctx.g, VehicleKind::Car, from, to, 5.0);
    let turn = TurnID::new(junction, from, to, false);
    let path = ctx
        .g
        .map()
        .get(junction)
        .unwrap()
        .find_turn(turn)
        .unwrap()
        .points
        .clone();
    let (mid, dir) = path.point_dir_along(path.length() * 0.5);
    let car = &mut ctx.g.world.vehicles[id];
    car.trans = Transform::new_dir(mid, dir);
    let ItineraryKind::Route(route, _) = &mut car.it.kind else {
        unreachable!()
    };
    route.cur = route.reversed_route.pop().unwrap();
    car.it.reversed_local_path = path.iter().rev().take(2).copied().collect();
    let old_waypoints = car.it.local_path().to_vec();
    let tick = crate::map_dynamic::transit::elapsed_ticks(&ctx.g.resources).0;
    ctx.g
        .write::<JunctionAdmission>()
        .seed_saved_vehicle_claim(id, turn, tick);

    let house = ctx.build_house_near(ends[0].xy());
    let human_id = crate::souls::human::spawn_human(&mut ctx.g, house).unwrap();
    let (walk_turn, walk_path, walk_destination, walk_target) = {
        let map = ctx.g.map();
        let corner = map
            .get(junction)
            .unwrap()
            .turns()
            .find(|turn| turn.kind == TurnKind::WalkingCorner)
            .unwrap();
        let lane = map.get(corner.id.dst).unwrap();
        (
            corner.id,
            corner.points.clone(),
            lane.id,
            lane.points.point_along(12.0),
        )
    };
    let (position, direction) = walk_path.point_dir_along(walk_path.length() * 0.5);
    let collider = crate::transportation::put_pedestrian_in_transport_grid(
        &mut ctx.g.write::<TransportGrid>(),
        position,
    );
    let old_walk = walk_path.iter().rev().take(2).copied().collect::<Vec<_>>();
    ctx.g.world.edit_human(human_id, |human| {
        human.location = Location::Outside;
        human.trans = Transform::new_dir(position, direction);
        human.collider = Some(collider);
        human.it = Itinerary {
            kind: ItineraryKind::Route(
                Route {
                    reversed_route: vec![forward_lane(walk_destination)],
                    end_pos: walk_target,
                    cur: Traversable::new(
                        TraverseKind::Turn(walk_turn),
                        TraverseDirection::Forward,
                    ),
                    target: ItineraryTarget::Position(walk_target),
                },
                PathKind::Pedestrian,
            ),
            reversed_local_path: old_walk.clone(),
            ..Itinerary::default()
        };
    });
    ctx.g.map_mut().intersections[junction]
        .turn_policy
        .roundabout = Some(crate::map::RoundaboutPolicy { radius: 18.0 });

    let mut loaded = load_legacy_roundabout(&ctx);
    let resumed = &loaded.world.vehicles[id].it;
    assert_eq!(
        resumed.get_travers().unwrap().kind,
        TraverseKind::Turn(turn)
    );
    assert_ne!(resumed.local_path(), old_waypoints);
    assert_ne!(loaded.world.humans[human_id].it.local_path(), old_walk);
    assert!(loaded.read::<JunctionAdmission>().crossing_turn(turn));
    // The migrated walker is still on a WalkingCorner, which needs no admission claim.
    assert!(!loaded.read::<JunctionAdmission>().crossing_turn(walk_turn));
    {
        let map = loaded.map();
        let ring = map.get(junction).unwrap().roundabout_geometry().unwrap();
        assert!(
            loaded.world.vehicles[id]
                .trans
                .pos
                .xy()
                .distance(ring.center.xy())
                > ring.island_radius()
        );
    }
    let mut schedule = Simulation::schedule();
    for _ in 0..2000 {
        loaded.tick(&mut schedule, &[]);
        if loaded.world.vehicles[id]
            .it
            .get_travers()
            .is_some_and(|path| path.kind == TraverseKind::Lane(to))
        {
            return;
        }
    }
    panic!("resumed vehicle did not clear the junction");
}

fn load_legacy_roundabout(ctx: &TestCtx) -> Simulation {
    let legacy = crate::tests::p9_fire::pre_fire_snapshot(
        ctx,
        r#"{"version":"0.12.0+commands.2","enabled":false,"commands":[]}"#,
    );
    let snapshot = Bincode::encode(&crate::SimulationSer {
        header: legacy._header,
        world: &legacy.world,
        res: legacy.res,
    })
    .unwrap();
    Simulation::decode_snapshot(&snapshot).unwrap()
}

#[test]
fn roadtools_roundabout_preserves_a_saved_claim_at_the_exit_mouth() {
    use crate::transportation::junction_admission::{HoldReason, JunctionFrame};

    let (mut ctx, junction, ends) = roundabout_fixture(&[0.0, 90.0, 180.0], 18.0, false);
    let (from, to, other_from, new_exit, new_dir) = {
        let map = ctx.g.map();
        let center = map.get(junction).unwrap().pos;
        let to = lane_at(&map, center, ends[1]);
        let exit = &map.get(to).unwrap().points;
        (
            lane_at(&map, ends[0], center),
            to,
            lane_at(&map, ends[2], center),
            exit.first(),
            exit.first_dir().unwrap(),
        )
    };
    ctx.g.map_mut().update_intersection(junction, |inter| {
        inter.turn_policy.roundabout = None;
    });

    let turn = TurnID::new(junction, from, to, false);
    let cleared_turn = TurnID::new(junction, other_from, to, false);
    let vehicle = staged_vehicle(&mut ctx.g, VehicleKind::Car, from, to, 5.0);
    let cleared = staged_vehicle(&mut ctx.g, VehicleKind::Car, other_from, to, 5.0);
    let conflict = staged_vehicle(&mut ctx.g, VehicleKind::Car, other_from, to, 12.0);
    let old_exit = ctx.g.map().get(to).unwrap().points.clone();
    assert!(old_exit.first().distance(new_exit) > VehicleKind::Car.width());
    for (id, offset) in [(vehicle, 0.5), (cleared, 35.0)] {
        let actor = &mut ctx.g.world.vehicles[id];
        let (pos, dir) = old_exit.point_dir_along(offset);
        actor.trans = Transform::new_dir(pos, dir);
        let ItineraryKind::Route(route, _) = &mut actor.it.kind else {
            unreachable!();
        };
        route.cur = forward_lane(to);
        route.reversed_route.clear();
        route.target = ItineraryTarget::DirectedLane(to, 80.0);
        route.end_pos = old_exit.point_along(80.0);
        actor.it.reversed_local_path = vec![route.end_pos];
    }
    let tick = crate::map_dynamic::transit::elapsed_ticks(&ctx.g.resources).0;
    {
        let mut admission = ctx.g.write::<JunctionAdmission>();
        admission.seed_saved_vehicle_claim(vehicle, turn, tick);
        admission.seed_saved_vehicle_claim(cleared, cleared_turn, tick);
    }
    ctx.g.map_mut().intersections[junction]
        .turn_policy
        .roundabout = Some(crate::map::RoundaboutPolicy { radius: 18.0 });

    let mut loaded = load_legacy_roundabout(&ctx);
    assert!(loaded.read::<JunctionAdmission>().crossing_turn(turn));
    assert!(!loaded
        .read::<JunctionAdmission>()
        .crossing_turn(cleared_turn));
    assert_eq!(loaded.world.vehicles[vehicle].trans.pos, new_exit);

    let past_exit = new_exit + new_dir * 15.0;
    let (entry, direction) = {
        let map = loaded.map();
        let approach = &map.get(other_from).unwrap().points;
        (approach.last(), approach.last_dir().unwrap())
    };
    let half = VehicleKind::Car.width() * 0.5;
    let approach = entry - direction * (half + 0.1);
    let claimant = &mut loaded.world.vehicles[conflict];
    claimant.trans = Transform::new_dir(approach, direction);
    claimant.speed.0 = 30.0;
    let prepare = |sim: &mut Simulation| {
        let tick = crate::map_dynamic::transit::elapsed_ticks(&sim.resources).0;
        let (world, resources) = sim.world_res();
        crate::transportation::transport_grid_synchronize(world, resources);
        JunctionFrame::prepare(
            world,
            &resources.read::<Map>(),
            &resources.read::<TransportGrid>(),
            &mut resources.write::<JunctionAdmission>(),
            tick,
            &resources.read::<crate::transportation::DrivewayTraffic>(),
            &|_| false,
        )
    };
    assert!(matches!(
        prepare(&mut loaded).denial(conflict),
        Some(HoldReason::Conflict | HoldReason::ExitFull)
    ));
    assert!(loaded.read::<JunctionAdmission>().crossing_turn(turn));

    loaded.world.vehicles[vehicle].trans.pos = past_exit;
    assert_eq!(prepare(&mut loaded).denial(conflict), None);
    assert!(!loaded.read::<JunctionAdmission>().crossing_turn(turn));
}

/// Loads `ctx` back from its encoded form.
fn reloaded(ctx: &mut TestCtx) -> Simulation {
    ctx.g.write::<crate::Replay>().registry = Some(prototypes::prototypes().fingerprint());
    let bytes = Bincode::encode(&ctx.g).unwrap();
    Bincode::decode::<Simulation>(&bytes).unwrap()
}

#[test]
fn a_loaded_ring_below_the_policy_minimum_is_an_ordinary_junction() {
    // The Lesce Town ring: 7.9 m round four arms, where the road tool asks 16 m.
    let (mut small, junction, _) = roundabout_fixture(&[0.0, 90.0, 180.0, 270.0], 7.9, false);
    {
        let map = small.g.map();
        assert!(map.get(junction).unwrap().roundabout_geometry().is_some());
        assert!(map.is_yield_roundabout(junction));
    }
    let loaded = reloaded(&mut small);
    let map = loaded.map();
    let inter = map.get(junction).unwrap();
    assert!(inter.roundabout_geometry().is_none(), "ring kept its geometry");
    assert!(!inter.is_roundabout());
    assert!(inter.turn_policy.roundabout.is_none());
    assert!(!map.is_yield_roundabout(junction));
    assert!(inter.turns().len() > 0);
    assert!(
        inter.turns().all(|turn| turn.points.iter().all(|p| p.is_finite())),
        "the junction's turns were not rebuilt"
    );
}

#[test]
fn a_loaded_ring_downgrade_moves_vehicles_on_its_turns_onto_the_new_turns() {
    let (mut small, junction, ends) = roundabout_fixture(&[0.0, 90.0, 180.0, 270.0], 7.9, false);
    let turn = turn_between(&small.g.map(), junction, ends[0], ends[1]);
    let old_length = small.g.map().get(turn.parent).unwrap().raw_turn(turn).unwrap().points.length();
    let car = staged_on_turn(&mut small.g, VehicleKind::Car, turn, old_length * 0.5);
    let old_path = small.g.world.vehicles[car].it.local_path().to_vec();

    let loaded = reloaded(&mut small);
    let map = loaded.map();
    let new_turn = map.get(turn.parent).unwrap().raw_turn(turn).expect("turn kept its id");
    assert!(new_turn.points.length() < old_length - 1.0, "the downgrade did not shorten the turn");
    let vehicle = &loaded.world.vehicles[car];
    assert_ne!(vehicle.it.local_path(), old_path.as_slice(), "kept the ring's cached waypoints");
    let off = new_turn
        .points
        .project(vehicle.trans.pos)
        .distance(vehicle.trans.pos);
    assert!(off < 0.1, "vehicle is {off} m off the rebuilt turn");
    for point in vehicle.it.local_path() {
        assert!(
            new_turn.points.project(*point).distance(*point) < 0.1,
            "a cached waypoint is {} m off the rebuilt turn",
            new_turn.points.project(*point).distance(*point)
        );
    }
}

// The road editor admits a ring on the radius the roads leave it, not on the one
// it asks for: what is admitted is still a ring after a save and a load.
#[test]
fn an_admitted_ring_policy_survives_a_save_and_load() {
    use crate::map::RoundaboutPolicy;

    let mut refused = 0;
    for arm_length in [14.0, 18.0, 24.0, 32.0, 60.0] {
        for (directions, requested) in [
            (&[0.0, 90.0, 180.0, 270.0][..], 16.0),
            (&[0.0, 90.0, 180.0, 270.0][..], 20.0),
            (&[0.0, 90.0, 180.0, 270.0][..], 50.0),
            (&[0.0, 72.0, 144.0, 216.0, 288.0][..], 21.0),
        ] {
            let (mut ctx, junction, _) =
                roundabout_fixture_with_arms(directions, 16.0, false, false, arm_length, |_| 1);
            ctx.g
                .map_mut()
                .update_intersection(junction, |inter| inter.turn_policy.roundabout = None);
            let mut turn = ctx.g.map().get(junction).unwrap().turn_policy;
            turn.roundabout = Some(RoundaboutPolicy { radius: requested });
            let light = ctx.g.map().get(junction).unwrap().light_policy;
            let label = format!("{} arms of {arm_length} m asking {requested} m", directions.len());
            if ctx
                .g
                .map()
                .prepare_intersection_policy(junction, turn, light)
                .is_err()
            {
                refused += 1;
                continue;
            }
            ctx.g.map_mut().update_intersection(junction, |inter| inter.turn_policy = turn);
            let was_ring = ctx.g.map().get(junction).unwrap().roundabout_geometry().is_some();
            let loaded = reloaded(&mut ctx);
            let now_ring = loaded.map().get(junction).unwrap().roundabout_geometry().is_some();
            assert_eq!(was_ring, now_ring, "{label}: ring admitted ({was_ring}) is not the ring loaded");
            assert!(was_ring, "{label}: admitted as an ordinary junction");
        }
    }
    assert!(refused > 0, "no short arm was refused: the fixture proves nothing");
}

// An arm added to a ring is admitted on what the roads leave the ring once it is there.
#[test]
fn a_ring_that_took_an_arm_is_still_a_ring_after_a_save_and_load() {
    use crate::map::{LanePatternBuilder, MapProject, ProjectFilter};
    use geom::Radians;

    let mut admitted = 0;
    for arm_length in [20.0, 26.0, 34.0, 45.0, 80.0] {
        for radius in [16.0, 24.0] {
            let (mut ctx, junction, _) = roundabout_fixture_with_arms(
                &[0.0, 120.0, 240.0],
                radius,
                false,
                false,
                arm_length,
                |_| 1,
            );
            if ctx.g.map().get(junction).unwrap().roundabout_geometry().is_none() {
                continue;
            }
            let center = ctx.g.map().get(junction).unwrap().pos;
            let end = center.xy() + Radians::from_deg(60.0).vec2() * arm_length;
            let start = ctx.g.map().project(center, 0.0, ProjectFilter::INTER);
            let pattern = LanePatternBuilder::new().n_lanes(1).parking(false).build();
            let outcome = ctx.g.map_mut().try_connect(
                start,
                MapProject::ground(end.z(0.0)),
                None,
                &pattern,
            );
            if outcome.is_err() {
                continue;
            }
            admitted += 1;
            let label = format!("{arm_length} m arms at {radius} m");
            assert!(
                ctx.g.map().get(junction).unwrap().roundabout_geometry().is_some(),
                "{label}: the fourth arm took the ring"
            );
            let loaded = reloaded(&mut ctx);
            let map = loaded.map();
            assert!(
                map.get(junction).unwrap().roundabout_geometry().is_some(),
                "{label}: the ring is gone after a save and a load"
            );
            assert_eq!(
                map.get(junction).unwrap().turn_policy.roundabout.map(|p| p.radius),
                Some(radius)
            );
        }
    }
    assert!(admitted > 0, "no arm was admitted: the test proves nothing");
}

/// Adds a wide arm at the far end of a short arm of a working ring, by the single
/// link or by the bulk connection command. Returns what was admitted and what was
/// refused; every admitted edit must leave a ring that is still one after a save and a load.
fn arm_added_beside_a_ring(bulk: bool) -> (usize, usize) {
    use crate::map::{LanePatternBuilder, MapProject, ProjectFilter};
    use crate::world_command::WorldCommand;
    use geom::Radians;

    let (mut admitted, mut refused) = (0, 0);
    for arm_length in [14.0, 18.0, 24.0, 32.0, 45.0, 80.0, 155.0] {
        for radius in [16.0, 20.0] {
            let (mut ctx, junction, ends) = roundabout_fixture_with_arms(
                &[0.0, 90.0, 180.0, 270.0],
                radius,
                false,
                false,
                arm_length,
                |_| 1,
            );
            if ctx
                .g
                .map()
                .get(junction)
                .unwrap()
                .roundabout_geometry()
                .is_none()
            {
                continue;
            }
            let end = ends[0];
            let beyond = end.xy() + Radians::from_deg(90.0).vec2() * 60.0;
            let pattern = LanePatternBuilder::new().n_lanes(3).parking(false).build();
            let roads = ctx.g.map().roads().len();
            let start = ctx.g.map().project(end, 0.0, ProjectFilter::INTER);
            let target = MapProject::ground(beyond.z(0.0));
            let label = format!("{arm_length} m arms at {radius} m (bulk: {bulk})");
            let connected = if bulk {
                ctx.apply(&[WorldCommand::MapMakeMultipleConnections(
                    vec![start, target],
                    vec![(0, 1, None, pattern.clone())],
                )]);
                ctx.g.map().roads().len() > roads
            } else {
                ctx.g
                    .map_mut()
                    .try_connect(start, target, None, &pattern)
                    .is_ok()
            };
            if !connected {
                refused += 1;
                assert_eq!(
                    ctx.g.map().roads().len(),
                    roads,
                    "{label}: a refused edit left roads"
                );
                continue;
            }
            admitted += 1;
            assert!(
                ctx.g
                    .map()
                    .get(junction)
                    .unwrap()
                    .roundabout_geometry()
                    .is_some(),
                "{label}: the arm next to the ring took the ring"
            );
            let loaded = reloaded(&mut ctx);
            assert!(
                loaded
                    .map()
                    .get(junction)
                    .unwrap()
                    .roundabout_geometry()
                    .is_some(),
                "{label}: the ring is gone after a save and a load"
            );
        }
    }
    (admitted, refused)
}

// An arm added to an ordinary junction next to a ring retrims their shared road, so the
// ring is held to its minimum radius by that edit too, not only by edits at the ring.
#[test]
fn a_link_next_to_a_ring_keeps_it_a_ring_after_a_save_and_load() {
    let (admitted, refused) = arm_added_beside_a_ring(false);
    assert!(
        admitted > 0 && refused > 0,
        "admitted {admitted}, refused {refused}: proves nothing"
    );
}

#[test]
fn a_bulk_link_next_to_a_ring_keeps_it_a_ring_after_a_save_and_load() {
    let (admitted, refused) = arm_added_beside_a_ring(true);
    assert!(
        admitted > 0 && refused > 0,
        "admitted {admitted}, refused {refused}: proves nothing"
    );
}

// Widening an arm retrims the ring's end of it, so the upgrade is held to the ring's
// minimum radius as the edits that connect roads are.
#[test]
fn an_arm_upgrade_keeps_a_ring_a_ring_after_a_save_and_load() {
    use crate::map::road_edit::{
        preview_road_edit, road_edit_stamp, RoadEditPreview, RoadEditRequest, RoadUpgrade,
    };
    use crate::map::LanePatternBuilder;
    use crate::world_command::{PrepareBudget, WorldCommand};

    let (mut admitted, mut refused) = (0, 0);
    for arm_length in [14.0, 18.0, 24.0, 32.0, 45.0, 80.0] {
        for radius in [16.0, 20.0] {
            let (mut ctx, junction, ends) = roundabout_fixture_with_arms(
                &[0.0, 90.0, 180.0, 270.0],
                radius,
                false,
                false,
                arm_length,
                |_| 1,
            );
            if ctx
                .g
                .map()
                .get(junction)
                .unwrap()
                .roundabout_geometry()
                .is_none()
            {
                continue;
            }
            let road = {
                let map = ctx.g.map();
                let far = junction_at(&map, ends[0]);
                map.get(junction)
                    .unwrap()
                    .roads
                    .iter()
                    .copied()
                    .find(|&road| map.get(road).unwrap().other_end(junction) == Some(far))
                    .unwrap()
            };
            let label = format!("{arm_length} m arms at {radius} m");
            let mut budget = PrepareBudget::for_preview(4_194_304);
            let expected = road_edit_stamp(&ctx.g, road, &mut budget).unwrap();
            let change =
                RoadUpgrade::Replace(LanePatternBuilder::new().n_lanes(3).parking(true).build());
            let request = RoadEditRequest::Upgrade {
                road,
                expected,
                change: change.clone(),
            };
            let Ok(RoadEditPreview::Upgrade(preview)) =
                preview_road_edit(&ctx.g, &request, &mut budget)
            else {
                refused += 1;
                continue;
            };
            admitted += 1;
            ctx.g.apply_commands([&WorldCommand::MapUpgradeRoad {
                road,
                expected,
                change,
                quote: preview.quote,
            }]);
            assert!(
                ctx.g.map().get(road).unwrap().lanes_iter().count() > 2,
                "{label}: the upgrade was not applied"
            );
            assert!(
                ctx.g
                    .map()
                    .get(junction)
                    .unwrap()
                    .roundabout_geometry()
                    .is_some(),
                "{label}: the upgraded arm took the ring"
            );
            let loaded = reloaded(&mut ctx);
            assert!(
                loaded
                    .map()
                    .get(junction)
                    .unwrap()
                    .roundabout_geometry()
                    .is_some(),
                "{label}: the ring is gone after a save and a load"
            );
        }
    }
    assert!(
        admitted > 0 && refused > 0,
        "admitted {admitted}, refused {refused}: proves nothing"
    );
}

#[test]
fn a_loaded_ring_at_the_policy_minimum_stays_a_ring() {
    for (directions, radius) in [
        (&[0.0, 90.0, 180.0, 270.0][..], 16.0),
        (&[0.0, 72.0, 144.0, 216.0, 288.0][..], 21.0),
    ] {
        let (mut ctx, junction, _) = roundabout_fixture(directions, radius, false);
        assert!(ctx.g.map().get(junction).unwrap().roundabout_geometry().is_some());
        let loaded = reloaded(&mut ctx);
        let map = loaded.map();
        let inter = map.get(junction).unwrap();
        assert!(inter.roundabout_geometry().is_some(), "{} arms r{radius}", directions.len());
        assert!(map.is_yield_roundabout(junction));
        assert_eq!(inter.turn_policy.roundabout.map(|policy| policy.radius), Some(radius));
    }
}

/// A working four-arm ring whose arm ends at a dead-end junction `gap` metres short of a wide
/// junction straight ahead of it, and what the ring is once a link joins the two. The link
/// leaves the dead end two straight roads, which the commit merges into one road as long as
/// the arm and the gap: shorter than the wide junction's mouth leaves room for, so the ring
/// would lose the end of its arm if that merge were made.
fn arm_joined_to_a_wide_junction(arm_length: f32, gap: f32, bulk: bool, wet: bool) -> Option<bool> {
    use crate::map::{LanePatternBuilder, MapProject, ProjectFilter, RoundaboutPolicy};
    use crate::world_command::WorldCommand;
    use geom::vec2;

    let (mut ctx, junction, ends) = roundabout_fixture_with_arms(
        &[0.0, 90.0, 180.0, 270.0],
        40.0,
        false,
        false,
        arm_length,
        |_| 1,
    );
    let base = ctx
        .g
        .map()
        .get(junction)
        .unwrap()
        .roundabout_geometry()?
        .radius;
    if RoundaboutPolicy::min_radius(4).is_none_or(|minimum| base < minimum) {
        return None;
    }
    let end = ends[0];
    let wide = (end.xy() + vec2(gap, 0.0)).z(0.0);
    {
        let mut map = ctx.g.map_mut();
        let pattern = LanePatternBuilder::new().n_lanes(3).parking(false).build();
        for direction in [
            vec2(0.0, 1.0),
            vec2(0.0, -1.0),
            vec2(1.0, 0.0),
            vec2(0.7, 0.7),
            vec2(0.7, -0.7),
            vec2(-0.2, 1.0).normalize(),
            vec2(-0.2, -1.0).normalize(),
        ] {
            let start = map.project(wide, 0.0, ProjectFilter::INTER);
            let far = (wide.xy() + direction * 60.0).z(0.0);
            map.make_connection(start, MapProject::ground(far), None, &pattern)
                .unwrap();
        }
    }
    if wet {
        // Any water configuration makes the map stage its edits.
        ctx.g
            .edit_water(crate::map::WaterEdit::SetSeaLevel {
                level_dm: Some(-100),
            })
            .unwrap();
    }
    let pattern = LanePatternBuilder::new().n_lanes(1).parking(false).build();
    let (start, target) = {
        let map = ctx.g.map();
        (
            map.project(end, 0.0, ProjectFilter::INTER),
            map.project(wide, 0.0, ProjectFilter::INTER),
        )
    };
    let label = format!("{arm_length} m arm, {gap} m gap (bulk {bulk}, wet {wet})");
    let wide_arms = {
        let map = ctx.g.map();
        map.get(junction_at(&map, wide)).unwrap().roads.len()
    };
    let linked = if bulk {
        ctx.apply(&[WorldCommand::MapMakeMultipleConnections(
            vec![start, target],
            vec![(0, 1, None, pattern.clone())],
        )]);
        true
    } else {
        ctx.g
            .map_mut()
            .try_connect(start, target, None, &pattern)
            .is_ok()
    };
    assert!(linked, "{label}: not linked");
    {
        let map = ctx.g.map();
        let arms = map.get(junction_at(&map, wide)).unwrap().roads.len();
        assert_eq!(
            arms,
            wide_arms + 1,
            "{label}: the link did not reach the wide junction"
        );
    }
    // The merge removes the dead end: one road then runs from the ring to the wide junction.
    let merged = ctx
        .g
        .map()
        .intersections()
        .values()
        .all(|inter| inter.pos.xy().distance(end.xy()) > 0.5);
    assert!(
        ctx.g
            .map()
            .get(junction)
            .unwrap()
            .roundabout_geometry()
            .is_some(),
        "{label}: the link took the ring (merged: {merged})"
    );
    let loaded = reloaded(&mut ctx);
    assert!(
        loaded
            .map()
            .get(junction)
            .unwrap()
            .roundabout_geometry()
            .is_some(),
        "{label}: the ring is gone after a save and a load (merged: {merged})"
    );
    Some(merged)
}

fn merges_beside_a_ring(bulk: bool, wet: bool) {
    let (mut merged, mut kept) = (0, 0);
    for arm_length in [43.5, 44.0, 44.5, 45.0] {
        for gap in [3.0, 4.0, 5.0, 6.0, 8.0, 14.0] {
            match arm_joined_to_a_wide_junction(arm_length, gap, bulk, wet) {
                Some(true) => merged += 1,
                Some(false) => kept += 1,
                None => {}
            }
        }
    }
    assert!(
        merged > 0 && kept > 0,
        "merged {merged}, kept {kept}: the fixture proves nothing"
    );
}

// Two straight roads a link leaves at a dead end are merged into one, which can be shorter
// than the mouth of the junction it reaches leaves room for. A ring at its other end must
// still be a ring: the merge is not made when it would not be.
#[test]
fn a_link_that_merges_an_arm_keeps_its_ring_a_ring_after_a_save_and_load() {
    merges_beside_a_ring(false, false);
}

#[test]
fn a_staged_link_that_merges_an_arm_keeps_its_ring_a_ring_after_a_save_and_load() {
    merges_beside_a_ring(false, true);
}

#[test]
fn a_bulk_link_that_merges_an_arm_keeps_its_ring_a_ring_after_a_save_and_load() {
    merges_beside_a_ring(true, false);
}

#[test]
fn a_staged_bulk_link_that_merges_an_arm_keeps_its_ring_a_ring_after_a_save_and_load() {
    merges_beside_a_ring(true, true);
}

// A road or a junction removed beside a ring is projected on the ring like any other edit, on
// a dry map too: what it leaves is a ring that is still one after a save and a load, whichever
// of its arms or neighbours it takes.
fn removals_beside_a_ring(wet: bool) {
    use crate::map::RoundaboutPolicy;

    let mut removed = 0;
    for directions in [&[0.0, 90.0, 180.0, 270.0][..], &[0.0, 120.0, 240.0][..]] {
        for arm_length in [45.0, 60.0, 155.0] {
            for radius in [16.0, 21.0] {
                for far in [false, true] {
                    let (mut ctx, junction, ends) = roundabout_fixture_with_arms(
                        directions,
                        radius,
                        false,
                        false,
                        arm_length,
                        |_| 1,
                    );
                    let Some(base) = ctx.g.map().get(junction).unwrap().roundabout_geometry()
                    else {
                        continue;
                    };
                    if RoundaboutPolicy::min_radius(directions.len())
                        .is_none_or(|least| base.radius < least)
                    {
                        continue;
                    }
                    if wet {
                        ctx.g
                            .edit_water(crate::map::WaterEdit::SetSeaLevel {
                                level_dm: Some(-100),
                            })
                            .unwrap();
                    }
                    let label = format!(
                        "{} arms of {arm_length} m at {radius} m, far {far}, wet {wet}",
                        directions.len()
                    );
                    {
                        let mut map = ctx.g.map_mut();
                        if far {
                            let far = junction_at(&map, ends[0]);
                            map.try_remove_intersection(far)
                        } else {
                            let arm = map.get(junction).unwrap().roads[0];
                            map.try_remove_road(arm).map(|_| ())
                        }
                        .unwrap_or_else(|error| panic!("{label}: {error:?}"));
                    }
                    removed += 1;
                    let live = ctx
                        .g
                        .map()
                        .get(junction)
                        .unwrap()
                        .roundabout_geometry()
                        .is_some();
                    let loaded = reloaded(&mut ctx);
                    let after = loaded
                        .map()
                        .get(junction)
                        .unwrap()
                        .roundabout_geometry()
                        .is_some();
                    assert_eq!(live, after, "{label}: the ring is not the one loaded");
                }
            }
        }
    }
    assert!(removed > 0, "nothing was removed: the test proves nothing");
}

#[test]
fn removals_beside_a_ring_keep_it_a_ring_after_a_save_and_load() {
    removals_beside_a_ring(false);
}

#[test]
fn staged_removals_beside_a_ring_keep_it_a_ring_after_a_save_and_load() {
    removals_beside_a_ring(true);
}

#[test]
fn p11_mini_movement_a_turn_position_alone_grants_no_continuation() {
    let mut ctx = TestCtx::new();
    let junction = crate::tests::p11_mini_movement::mini(&ctx);
    let (turn, position, direction, next) = {
        let map = ctx.g.map();
        let turn = map
            .get(junction)
            .unwrap()
            .turns()
            .find(|turn| turn.kind == TurnKind::Driving)
            .unwrap();
        let (position, direction) = turn.points.point_dir_along(turn.points.length() * 0.5);
        (turn.id, position, direction, turn.points.last())
    };
    assert!(spawn_driving_vehicle(
        &mut ctx.g,
        VehicleKind::Car,
        Transform::new_dir(position, direction)
    )
    .is_none());

    // Restore an actor with a route whose current turn is plausible but whose
    // movement was never granted by the mini controller.
    let car = staged_vehicle(&mut ctx.g, VehicleKind::Car, turn.src, turn.dst, 12.0);
    let entity = &mut ctx.g.world.vehicles[car];
    entity.trans = Transform::new_dir(position, direction);
    let ItineraryKind::Route(route, _) = &mut entity.it.kind else {
        panic!("staged route")
    };
    route.cur = route.reversed_route.pop().unwrap();
    entity.it.reversed_local_path = vec![next];
    entity.speed.0 = 2.0;
    let tick = ctx.g.get_tick();
    update_at(&mut ctx.g, tick + 1);
    assert_eq!(ctx.g.world.vehicles[car].trans.pos, position);
    assert_eq!(
        ctx.g
            .read::<JunctionAdmission>()
            .junction_crossing_count(junction),
        0
    );
}

#[test]
fn p11_mini_movement_crosswalk_has_a_grant_and_clears_its_tail() {
    let mut ctx = TestCtx::new();
    let junction = crate::tests::p11_mini_movement::mini(&ctx);
    let house = ctx.build_house_near(geom::vec2(330.0, 260.0));
    let (crossing, start, destination, route) = {
        let map = ctx.g.map();
        let crossing = map.get(junction).unwrap().crosswalks().next().unwrap().id;
        let sidewalk = |lane, distance| {
            let lane: &crate::map::Lane = map.get(lane).unwrap();
            let offset = if lane.src == junction {
                distance
            } else {
                lane.points.length() - distance
            };
            lane.points.point_along(offset)
        };
        let start = sidewalk(crossing.src, 2.0);
        let destination = sidewalk(crossing.dst, 7.0);
        let route =
            Itinerary::route(Tick(0), start, destination, &map, PathKind::Pedestrian).unwrap();
        assert!(route
            .get_route()
            .unwrap()
            .reversed_route
            .iter()
            .any(|step| step.kind == TraverseKind::Turn(crossing)));
        (crossing, start, destination, route)
    };
    let walker = roundabout_hotfix_walker(&mut ctx.g, house, start, route);
    let mut schedule = roundabout_hotfix_movement_only();
    let mut crossed = false;
    for _ in 0..1800 {
        ctx.g.tick(&mut schedule, []);
        let human = &ctx.g.world.humans[walker];
        if human
            .it
            .get_travers()
            .is_some_and(|step| step.kind == TraverseKind::Turn(crossing))
        {
            assert!(ctx.g.read::<JunctionAdmission>().crossing_turn(crossing));
            crossed = true;
        }
        if crossed && human.trans.pos.is_close(destination, 0.06) {
            assert!(!ctx.g.read::<JunctionAdmission>().crossing_turn(crossing));
            return;
        }
    }
    let human = &ctx.g.world.humans[walker];
    panic!("walker did not complete the crosswalk: crossed={crossed}, start={start:?}, destination={destination:?}, position={:?}, speed={:?}, itinerary={:?}",
        human.trans.pos, human.speed, human.it);
}

#[test]
fn p11_mini_movement_a_cancelled_walk_can_clear_back_to_its_entry_curb() {
    let mut ctx = TestCtx::new();
    let junction = crate::tests::p11_mini_movement::mini(&ctx);
    let house = ctx.build_house_near(geom::vec2(330.0, 260.0));
    let (crossing, start, destination, entry, route) = {
        let map = ctx.g.map();
        let crossing = map.get(junction).unwrap().crosswalks().next().unwrap();
        let sidewalk = |lane, distance| {
            let lane: &crate::map::Lane = map.get(lane).unwrap();
            let offset = if lane.src == junction {
                distance
            } else {
                lane.points.length() - distance
            };
            lane.points.point_along(offset)
        };
        let start = sidewalk(crossing.id.src, 2.0);
        let destination = sidewalk(crossing.id.dst, 7.0);
        let route =
            Itinerary::route(Tick(0), start, destination, &map, PathKind::Pedestrian).unwrap();
        (
            crossing.id,
            start,
            destination,
            crossing.points.first(),
            route,
        )
    };
    let walker = roundabout_hotfix_walker(&mut ctx.g, house, start, route);
    let mut schedule = roundabout_hotfix_movement_only();
    let mut cancelled_at = None;
    for _ in 0..1800 {
        ctx.g.tick(&mut schedule, []);
        let human = &ctx.g.world.humans[walker];
        let on_crossing = human
            .it
            .get_travers()
            .is_some_and(|step| step.kind == TraverseKind::Turn(crossing));
        if on_crossing && human.trans.pos.distance(entry) > 0.6 {
            assert!(ctx.g.read::<JunctionAdmission>().crossing_turn(crossing));
            cancelled_at = Some(human.trans.pos);
            ctx.g
                .world
                .edit_human(walker, |human| human.it = Itinerary::NONE);
            break;
        }
    }
    let cancelled_at = cancelled_at.expect("walker entered its granted crossing");
    for _ in 0..900 {
        ctx.g.tick(&mut schedule, []);
        let human = &ctx.g.world.humans[walker];
        if !ctx.g.read::<JunctionAdmission>().crossing_turn(crossing)
            && human.trans.pos.distance(destination) > cancelled_at.distance(destination)
            && human.trans.pos.distance(cancelled_at) > 0.6
        {
            return;
        }
    }
    let human = &ctx.g.world.humans[walker];
    panic!(
        "walker stayed on the crossing at {:?} after cancellation at {cancelled_at:?}: {:?}",
        human.trans.pos, human.it
    );
}

#[test]
fn p11_mini_movement_admits_disjoint_sweeps_and_orders_a_shared_exit() {
    for shared_exit in [false, true] {
        let mut ctx = TestCtx::new();
        let junction = crate::tests::p11_mini_movement::mini(&ctx);
        let (first, second) = {
            let map = ctx.g.map();
            let joint = map.get(junction).unwrap();
            let shortest = |lane| {
                joint
                    .turns()
                    .filter(|turn| turn.kind == TurnKind::Driving && turn.id.src == lane)
                    .min_by_key(|turn| ordered_float::OrderedFloat(turn.points.length()))
                    .unwrap()
                    .id
            };
            let first_road = map.get(joint.roads[0]).unwrap();
            let opposite_road = map.get(joint.roads[2]).unwrap();
            let incoming = |road: &crate::map::Road| {
                road.incoming_lanes_to(junction)
                    .iter()
                    .find(|(_, kind)| *kind == crate::map::LaneKind::Driving)
                    .unwrap()
                    .0
            };
            let first = shortest(incoming(first_road));
            let second = if shared_exit {
                joint
                    .turns()
                    .find(|turn| {
                        turn.kind == TurnKind::Driving
                            && turn.id.src != first.src
                            && turn.id.dst == first.dst
                    })
                    .unwrap()
                    .id
            } else {
                shortest(incoming(opposite_road))
            };
            (first, second)
        };

        let mut cars = Vec::new();
        for turn in [first, second] {
            let id = staged_vehicle(&mut ctx.g, VehicleKind::Car, turn.src, turn.dst, 8.0);
            let (pos, heading) = {
                let map = ctx.g.map();
                let lane = map.get(turn.src).unwrap();
                lane.points
                    .point_dir_along(lane.points.length() - VehicleKind::Car.width() * 0.5 - 0.02)
            };
            let vehicle = &mut ctx.g.world.vehicles[id];
            vehicle.trans = Transform::new_dir(pos, heading);
            vehicle.speed.0 = 0.0;
            cars.push(id);
        }
        let tick = ctx.g.get_tick();
        update_at(&mut ctx.g, tick + 1);
        assert_eq!(
            ctx.g
                .read::<JunctionAdmission>()
                .junction_crossing_count(junction),
            0
        );
        for id in cars {
            ctx.g.world.vehicles[id].speed.0 = 2.0;
        }
        update_at(&mut ctx.g, tick + 2);
        let admission = ctx.g.read::<JunctionAdmission>();
        if shared_exit {
            assert_eq!(admission.junction_crossing_count(junction), 1);
        } else {
            assert!(admission.crossing_turn(first));
            assert!(admission.crossing_turn(second));
        }
    }
}

#[test]
fn p11_mini_movement_reopens_a_held_crosswalk_recovery() {
    use crate::map::MAX_WATER_BATCH_WORK;
    use crate::transportation::{TransportState, TransportationGroup};
    use common::saveload::{Bincode, Encoder};

    let mut ctx = TestCtx::new();
    let junction = crate::tests::p11_mini_movement::mini(&ctx);
    let house = ctx.build_house_near(geom::vec2(330.0, 260.0));
    let (crossing, middle, blocker) = {
        let map = ctx.g.map();
        let crosswalk = map.get(junction).unwrap().crosswalks().next().unwrap();
        let length = crosswalk.points.length();
        (
            crosswalk.id,
            crosswalk.points.point_along(length * 0.45),
            crosswalk.points.point_along(length * 0.75),
        )
    };
    let walker = roundabout_hotfix_walker(&mut ctx.g, house, middle, Itinerary::NONE);
    let block = ctx.g.write::<TransportGrid>().insert(
        blocker.xy(),
        TransportState {
            height: blocker.z,
            radius: 0.3,
            group: TransportationGroup::Pedestrians,
            ..Default::default()
        },
    );
    let mut schedule = roundabout_hotfix_movement_only();
    ctx.g.tick(&mut schedule, []);
    let actor = &ctx.g.world.humans[walker];
    assert!(actor.it.is_pedestrian_egress());
    assert_eq!(actor.trans.pos, middle);
    assert!(!ctx.g.read::<JunctionAdmission>().crossing_turn(crossing));

    let mut work = MAX_WATER_BATCH_WORK;
    let records = ctx
        .g
        .read::<JunctionAdmission>()
        .mini_continuations(&ctx.g.map(), ctx.g.world(), &mut work)
        .unwrap();
    let geom = ctx
        .g
        .map()
        .mini_geometry_record(junction, &mut work)
        .unwrap();
    let mut loaded: Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
    loaded
        .map_mut()
        .restore_mini_geometry(geom, &mut work)
        .unwrap();
    loaded
        .write::<JunctionAdmission>()
        .restore_mini_continuations(
            &loaded.map(),
            loaded.world(),
            &loaded.read::<TransportGrid>(),
            crate::map_dynamic::transit::simulation_elapsed_ticks(&loaded).0,
            &records,
            &mut work,
        )
        .unwrap();
    assert!(!loaded.read::<JunctionAdmission>().crossing_turn(crossing));
    for sim in [&ctx.g, &loaded] {
        sim.write::<TransportGrid>().remove_maintain(block);
    }
    let mut reopened_schedule = roundabout_hotfix_movement_only();
    for _ in 0..800 {
        ctx.g.tick(&mut schedule, []);
        loaded.tick(&mut reopened_schedule, []);
        let a = &ctx.g.world.humans[walker];
        let b = &loaded.world.humans[walker];
        assert_eq!(a.trans, b.trans);
        if a.collider.is_none() {
            return;
        }
    }
    panic!("reopened walker did not reach the curb");
}

#[test]
fn p11_mini_movement_progresses_past_a_crowded_remote_cell() {
    use crate::transportation::{TransportState, TransportationGroup};

    for crowd_first in [true, false] {
        let mut ctx = TestCtx::new();
        let junction = crate::tests::p11_mini_movement::mini(&ctx);
        let (turn, crowd) = {
            let map = ctx.g.map();
            let joint = map.get(junction).unwrap();
            let turn = joint
                .turns()
                .filter(|turn| turn.kind == TurnKind::Driving)
                .min_by_key(|turn| ordered_float::OrderedFloat(turn.points.length()))
                .unwrap();
            (turn.id, map.mini_runtime_bounds(junction).unwrap().ll)
        };
        let add_crowd = |sim: &Simulation| {
            let mut grid = sim.write::<TransportGrid>();
            for _ in 0..540 {
                grid.insert(
                    crowd,
                    TransportState {
                        height: 8.0,
                        radius: 0.3,
                        group: TransportationGroup::Pedestrians,
                        ..Default::default()
                    },
                );
            }
        };
        if crowd_first {
            add_crowd(&ctx.g);
        }
        let car = staged_vehicle(&mut ctx.g, VehicleKind::Car, turn.src, turn.dst, 8.0);
        if !crowd_first {
            add_crowd(&ctx.g);
        }
        let (pos, heading) = {
            let map = ctx.g.map();
            let lane = map.get(turn.src).unwrap();
            lane.points
                .point_dir_along(lane.points.length() - VehicleKind::Car.width() * 0.5 - 0.02)
        };
        let actor = &mut ctx.g.world.vehicles[car];
        actor.trans = Transform::new_dir(pos, heading);
        let tick = ctx.g.get_tick();
        let mut granted = false;
        for offset in 1..=64 {
            ctx.g.world.vehicles[car].speed.0 = 2.0;
            update_at(&mut ctx.g, tick + offset);
            let admission = ctx.g.read::<JunctionAdmission>();
            assert!(admission.mini_work().deferred > 0);
            if admission.crossing_turn(turn) {
                granted = true;
                break;
            }
        }
        assert!(
            granted,
            "unrelated crowd prevented a clear grant (crowd first {crowd_first})"
        );
    }
}

#[test]
fn p11_mini_movement_charges_receiving_checks_in_crowded_ticks() {
    use crate::transportation::junction_admission::{entry_boundary, JunctionFrame, MovingOwner};
    use crate::transportation::{DrivewayTraffic, TransportState, TransportationGroup};
    use crate::VehicleID;
    use slotmapd::Key;
    use std::task::Poll;

    let mut ctx = TestCtx::new();
    let junction = crate::tests::p11_mini_movement::mini(&ctx);
    let turns = {
        let map = ctx.g.map();
        let joint = map.get(junction).unwrap();
        [joint.roads[0], joint.roads[2]].map(|road| {
            let incoming = map
                .get(road)
                .unwrap()
                .incoming_lanes_to(junction)
                .iter()
                .find(|(_, kind)| *kind == LaneKind::Driving)
                .unwrap()
                .0;
            joint.turns()
                .filter(|turn| turn.kind == TurnKind::Driving && turn.id.src == incoming)
                .min_by_key(|turn| ordered_float::OrderedFloat(turn.points.length()))
                .unwrap()
                .id
        })
    };
    let speed = 2.0;
    let half_extent = VehicleKind::Car.width() * 0.5;
    let cars = turns.map(|turn| {
        let id = staged_vehicle(&mut ctx.g, VehicleKind::Car, turn.src, turn.dst, 8.0);
        let (pos, heading) = {
            let map = ctx.g.map();
            let lane = map.get(turn.src).unwrap();
            lane.points.point_dir_along(lane.points.length() - half_extent - 0.02)
        };
        let actor = &mut ctx.g.world.vehicles[id];
        actor.trans = Transform::new_dir(pos, heading);
        actor.speed.0 = speed;
        id
    });
    let prepare = |sim: &mut Simulation, tick| {
        let (world, resources) = sim.world_res();
        crate::transportation::transport_grid_synchronize(world, resources);
        JunctionFrame::prepare(
            world,
            &resources.read::<Map>(),
            &resources.read::<TransportGrid>(),
            &mut resources.write::<JunctionAdmission>(),
            tick,
            &resources.read::<DrivewayTraffic>(),
            &|_| false,
        )
    };
    let mut frame = prepare(&mut ctx.g, 1);
    {
        let map = ctx.g.map();
        let mut admission = ctx.g.write::<JunctionAdmission>();
        for id in cars {
            let actor = &ctx.g.world.vehicles[id];
            let boundary =
                entry_boundary(&map, &actor.it, actor.trans.pos, speed * DELTA, half_extent).unwrap();
            frame
                .try_enter(&map, &mut admission, EntryOwner::Vehicle(id), &boundary, true)
                .unwrap();
        }
    }

    let actor = &ctx.g.world.vehicles[cars[0]];
    let from = actor.trans.pos;
    let to = from + actor.trans.dir * (speed * DELTA);
    let traversal = actor.it.get_travers().copied();
    let crowd = {
        let map = ctx.g.map();
        let turn = map.get(junction).unwrap().raw_turn(turns[0]).unwrap();
        let side = actor.trans.dir.xy().perpendicular() * 6.0;
        [from + side.z0(), from - side.z0()]
            .into_iter()
            .max_by_key(|&pos| ordered_float::OrderedFloat(turn.points.project_dist2(pos)))
            .unwrap()
    };
    let count = 16_385_usize;
    {
        let mut grid = ctx.g.write::<TransportGrid>();
        for _ in 0..count {
            grid.insert(
                crowd.xy(),
                TransportState {
                    height: crowd.z,
                    radius: 0.3,
                    group: TransportationGroup::Pedestrians,
                    ..Default::default()
                },
            );
        }
    }

    let mover = MovingOwner {
        owner: EntryOwner::Vehicle(cars[0]),
        half_extent,
    };
    let unclaimed = MovingOwner {
        owner: EntryOwner::Vehicle(VehicleID::null()),
        half_extent,
    };
    // Allow a discovery rotation at the fixture's minimum 128 visits per cell per tick,
    // plus one tick to retain the proposed step.
    for tick in 2..=2 + count.div_ceil(128) as u64 {
        let frame = prepare(&mut ctx.g, tick);
        let map = ctx.g.map();
        let mut admission = ctx.g.write::<JunctionAdmission>();
        assert_eq!(admission.junction_crossing_count(junction), 2);
        let before = admission.mini_work();
        assert_eq!(before.active, 1);
        assert!(before.deferred > 0);
        let step = |admission: &mut JunctionAdmission, mover| {
            frame.mini_step_clear(&map, admission, mover, speed, traversal.as_ref(), from, to)
        };
        assert_eq!(
            step(&mut admission, unclaimed),
            Poll::Ready(true),
        );
        let after_lane = admission.mini_work();
        assert!(
            after_lane.segment_checks > before.segment_checks,
            "unclaimed lane movement did not count its receiving comparisons",
        );
        let clear = step(&mut admission, mover);
        let work = admission.mini_work();
        assert!(
            work.segment_checks > after_lane.segment_checks,
            "claimed movement did not count its receiving comparisons",
        );
        assert!(
            work.candidates + work.segment_checks <= 16_384,
            "tick {tick}: {} candidate visits and {} segment checks",
            work.candidates,
            work.segment_checks,
        );
        if clear != Poll::Ready(true) {
            continue;
        }
        // All remaining work in this tick is spent on repeated clear lane probes.
        let lane_cost = after_lane.segment_checks - before.segment_checks;
        let budget = 16_384;
        for _ in 0..=budget / lane_cost {
            let clear = step(&mut admission, unclaimed);
            let work = admission.mini_work();
            let total = work.candidates + work.segment_checks;
            assert!(total <= budget, "tick {tick}: {total} work units");
            if clear == Poll::Ready(false) {
                assert_eq!(total, budget);
                assert_eq!(step(&mut admission, mover), Poll::Ready(false));
                return;
            }
        }
        panic!("lane movement continued after exhausting the junction budget");
    }
    panic!("a clear movement step stalled with two active receiving claims");
}

#[test]
fn p11_mini_movement_progresses_past_a_local_crowding() {
    use crate::map::MAX_WATER_BATCH_WORK;
    use crate::transportation::{TransportState, TransportationGroup};

    // Allow a full discovery rotation and the metered sweep and step slices.
    // The test mini's runtime rectangle spans at most four grid cells.
    for (count, crowd_first, motion, at_road_height) in [
        (16_385_usize, true, true, true),
        (500, false, false, false),
        (16_385, true, false, false),
        (16_385, true, true, false),
    ] {
        let discovery = count.div_ceil(512 / 4);
        let passes = discovery + 32 + if at_road_height { discovery } else { 0 };
        let mut ctx = TestCtx::new();
        let junction = crate::tests::p11_mini_movement::mini(&ctx);
        let (turn, crowd, height) = {
            let map = ctx.g.map();
            let joint = map.get(junction).unwrap();
            let turn = joint
                .turns()
                .filter(|turn| turn.kind == TurnKind::Driving)
                .min_by_key(|turn| ordered_float::OrderedFloat(turn.points.length()))
                .unwrap();
            let (entry, heading) = turn.points.point_dir_along(0.0);
            if at_road_height {
                assert!(turn.points.segments().count() >= 33);
                let side = heading.xy().perpendicular() * 6.0;
                let crowd = [entry + side.z0(), entry - side.z0()]
                    .into_iter()
                    .max_by_key(|&pos| ordered_float::OrderedFloat(turn.points.project_dist2(pos)))
                    .unwrap();
                assert!(turn.points.project_dist2(crowd) > 25.0);
                (turn.id, crowd.xy(), crowd.z)
            } else {
                (turn.id, entry.xy(), 5.0)
            }
        };
        let add_crowd = |sim: &Simulation| {
            let mut grid = sim.write::<TransportGrid>();
            for _ in 0..count {
                grid.insert(
                    crowd,
                    TransportState {
                        height,
                        radius: 0.3,
                        group: TransportationGroup::Pedestrians,
                        ..Default::default()
                    },
                );
            }
        };
        if crowd_first {
            add_crowd(&ctx.g);
        }
        let car = staged_vehicle(&mut ctx.g, VehicleKind::Car, turn.src, turn.dst, 8.0);
        if !crowd_first {
            add_crowd(&ctx.g);
        }
        let (pos, heading) = {
            let map = ctx.g.map();
            let lane = map.get(turn.src).unwrap();
            lane.points
                .point_dir_along(lane.points.length() - VehicleKind::Car.width() * 0.5 - 0.02)
        };
        let actor = &mut ctx.g.world.vehicles[car];
        actor.trans = Transform::new_dir(pos, heading);
        let sim_tick = ctx.g.get_tick();
        let moving = motion.then(|| {
            ctx.g.write::<TransportGrid>().insert(
                crowd,
                TransportState {
                    height,
                    radius: 0.3,
                    group: TransportationGroup::Pedestrians,
                    ..Default::default()
                },
            )
        });
        let advance = |sim: &mut Simulation, offset| {
            if let Some(handle) = moving {
                let pos = crowd + geom::Vec2::Y * if offset % 2 == 0 { 0.25 } else { 0.0 };
                sim.write::<TransportGrid>().set_position(handle, pos);
            }
            sim.world.vehicles[car].speed.0 = 2.0;
            update_at(sim, sim_tick + offset);
            let admission = sim.read::<JunctionAdmission>();
            let work = admission.mini_work();
            assert!(work.active <= 1);
            assert!(
                work.candidates + work.segment_checks <= 16_384,
                "{count} bodies, update {offset}: {} candidate visits and {} segment checks",
                work.candidates,
                work.segment_checks,
            );
            (
                sim.world.vehicles[car].trans.pos,
                admission.crossing_turn(turn),
            )
        };
        let reload = |sim: &Simulation| {
            let mut work = MAX_WATER_BATCH_WORK;
            let geometry = sim.map().mini_geometry_record(junction, &mut work).unwrap();
            let records = sim.read::<JunctionAdmission>()
                .mini_continuations(&sim.map(), sim.world(), &mut work)
                .unwrap();
            assert_eq!(records.len(), 1);
            let records = Bincode::decode::<Vec<_>>(&Bincode::encode(&records).unwrap()).unwrap();
            let mut loaded: Simulation = Bincode::decode(&Bincode::encode(sim).unwrap()).unwrap();
            loaded.map_mut().restore_mini_geometry(geometry, &mut work).unwrap();
            loaded.write::<JunctionAdmission>().restore_mini_continuations(
                &loaded.map(),
                loaded.world(),
                &loaded.read::<TransportGrid>(),
                crate::map_dynamic::transit::simulation_elapsed_ticks(&loaded).0,
                &records,
                &mut work,
            ).unwrap();
            loaded
        };
        let mut reopened = None;
        let mut reopened_claim = None;
        let mut granted = false;
        let mut advanced = false;
        for offset in 1..=passes as u64 {
            let (position, crossing) = advance(&mut ctx.g, offset);
            let waiting = ctx.g.read::<JunctionAdmission>()
                .mini_wait(EntryOwner::Vehicle(car), sim_tick + offset)
                .is_some();
            for reload in [&mut reopened, &mut reopened_claim].into_iter().flatten() {
                assert_eq!(
                    (position, crossing),
                    advance(reload, offset),
                    "{count} bodies, update {offset}, moving bystander {motion}"
                );
            }
            if reopened.is_none() && !crossing && waiting {
                reopened = Some(reload(&ctx.g));
            }
            if reopened_claim.is_none() && crossing && !granted {
                reopened_claim = Some(reload(&ctx.g));
            }
            advanced |= position.distance(pos) > 0.1;
            granted |= crossing;
            if granted && advanced {
                break;
            }
        }
        assert!(reopened.is_some() && reopened_claim.is_some());
        assert!(
            granted,
            "unrelated crowd prevented a clear grant ({count} bodies)"
        );
        assert!(
            advanced,
            "an existing claim could not move through a clear sweep"
        );
    }
}

#[test]
fn p11_mini_scoped_edit_uses_unsynchronized_walker_and_local_deck_height() {
    use crate::map::{stage_ring_edit, MiniRoundaboutAction, MAX_WATER_BATCH_WORK};
    use crate::map_dynamic::road_edit_lifecycle::LocalUseProof;
    use crate::world_command::Rejection;

    let mut ctx = TestCtx::new();
    let junction = crate::tests::p11_mini_movement::mini(&ctx);
    let house = ctx.build_house_near(geom::vec2(330.0, 260.0));
    let (mut projection, lane) = {
        let map = ctx.g.map();
        let delta = stage_ring_edit(&map, junction, MiniRoundaboutAction::Remove, &mut {
            MAX_WATER_BATCH_WORK
        })
        .unwrap()
        .delta;
        let mut lane = delta
            .before_lanes
            .values()
            .find(|lane| lane.kind == LaneKind::Driving)
            .unwrap()
            .clone();
        lane.points = geom::PolyLine3::new(vec![vec3(500.0, 512.0, 0.0), vec3(550.0, 512.0, 8.0)]);
        (delta, lane)
    };
    projection.before_lanes.clear();
    projection.lanes.clear();
    projection.roads.clear();
    projection.junctions.clear();
    projection.support.clear();
    projection.deck_support.clear();
    projection.before_lanes.insert(lane.id, lane.clone());
    let check = |sim: &Simulation| {
        LocalUseProof::prepare(sim, &sim.map(), &projection, &mut { MAX_WATER_BATCH_WORK })
            .map(|_| ())
    };
    let start = vec3(500.2, 519.0, 0.0);
    let walker = roundabout_hotfix_walker(
        &mut ctx.g,
        house,
        start,
        Itinerary::simple(vec![vec3(500.2, 505.0, 0.0)]),
    );
    ctx.g
        .world
        .edit_human(walker, |human| human.speed.0 = 7.0 / DELTA);
    assert_eq!(check(&ctx.g), Ok(()));
    update_at(&mut ctx.g, 1);
    let collider = ctx.g.world.humans[walker].collider.unwrap();
    assert_eq!(
        ctx.g.read::<TransportGrid>().get(collider.0).unwrap().0,
        start.xy()
    );
    assert_eq!(ctx.g.world.humans[walker].trans.pos.y, 512.0);

    let moved = check(&ctx.g);
    let loaded: Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
    let mut reloaded_projection = projection.clone();
    reloaded_projection.revision = crate::map::StaticEditRevision::new(&loaded.map());
    assert_eq!(
        LocalUseProof::prepare(&loaded, &loaded.map(), &reloaded_projection, &mut {
            MAX_WATER_BATCH_WORK
        },)
        .err(),
        Some(Rejection::BusyConflict)
    );
    let cold_grid = ctx.g.read::<TransportGrid>().clone();
    assert!(!cold_grid.has_current_collider_index());
    *ctx.g.write::<TransportGrid>() = cold_grid;
    assert_eq!(check(&ctx.g), Err(Rejection::BusyConflict));

    ctx.g.world.edit_human(walker, |human| {
        human.trans.pos.z = 8.0;
        human.speed.0 = 0.0;
    });
    let (world, resources) = ctx.g.world_res();
    crate::transportation::transport_grid_synchronize(world, resources);
    let overpass = check(&ctx.g);
    assert_eq!((moved, overpass), (Err(Rejection::BusyConflict), Ok(())));
}

#[test]
fn p11_mini_keeps_the_shared_arm_when_the_next_fit_would_reclip_it() {
    use crate::map::{
        stage_ring_edit, LanePatternBuilder, MapProject, MiniRoundaboutAction, ProjectKind,
        MAX_WATER_BATCH_WORK,
    };

    let mut ctx = TestCtx::new();
    let mut map = ctx.g.map_mut();
    let centers = [vec3(200.0, 260.0, 0.0), vec3(326.0, 260.0, 0.0)];
    let ids = centers.map(|center| map.add_intersection(center));
    let projects = std::array::from_fn::<_, 2, _>(|i| MapProject {
        pos: centers[i],
        kind: ProjectKind::Intersection(ids[i]),
    });
    let pattern = LanePatternBuilder::new()
        .parking(false)
        .sidewalks(true)
        .build();
    let (_, link) = map
        .make_connection(projects[0], projects[1], None, &pattern)
        .unwrap();
    for (i, start) in projects.into_iter().enumerate() {
        let outer = if i == 0 { -Vec3::X } else { Vec3::X };
        for arm in [Vec3::Y, -Vec3::Y, outer] {
            map.make_connection(
                start,
                MapProject::ground(start.pos + arm * 95.0),
                None,
                &pattern,
            )
            .unwrap();
        }
    }
    let mut work = MAX_WATER_BATCH_WORK;
    let [west, east] = ids;
    let edit = stage_ring_edit(&map, west, MiniRoundaboutAction::Install, &mut work).unwrap();
    map.commit_projected_ring_edit(edit).unwrap();
    let before = map.get(link).unwrap().interfaced_points().clone();
    assert!(matches!(
        stage_ring_edit(&map, east, MiniRoundaboutAction::Install, &mut work),
        Err(crate::map::ConnectionError::MiniProtected(id)) if id == west
    ));
    assert!(map.has_mini(west));
    assert!(!map.has_mini(east));
    assert!(map
        .get(link)
        .unwrap()
        .interfaced_points()
        .iter()
        .eq(before.iter()));
}
