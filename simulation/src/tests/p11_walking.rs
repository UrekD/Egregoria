use super::{crossings, junction_attachment, road_options, road_options_in_play};
use crate::economy::Government;
use crate::map::building_parking::{parking_entrance_near, GarageKind};
use crate::map::{
    ConnectionError, IntersectionID, LanePatternBuilder, MapProject, PathEndpoint, ProjectKind,
    RoadSide, RoadSides, SmallRoadPreset, WalkingPathAttachment, WaterTopologyWork,
};
use crate::transportation::{
    junction_admission::JunctionAdmission, spawn_driving_vehicle, DrivewayTraffic, TransportGrid,
    VehicleKind,
};
use crate::world_command::{CommandOutcomes, Rejection, WorldCommand, WorldCommands};
use crate::Simulation;
use geom::{vec3, Transform};
use std::collections::BTreeSet;

fn accepted(sim: &Simulation) {
    let outcomes = sim.read::<CommandOutcomes>();
    assert_eq!(outcomes.accepted, [0], "{:?}", outcomes.last);
}

fn junction_stamp(sim: &Simulation, joint: IntersectionID) -> u64 {
    let map = sim.map();
    let junction = map.get(joint).unwrap();
    common::hash_u64((
        joint,
        junction.pos.x.to_bits(),
        junction.pos.y.to_bits(),
        junction.pos.z.to_bits(),
        &junction.roads,
    ))
}

#[test]
fn p11_walking_same_key_curb_edit_invalidates_a_stamped_junction() {
    let (mut sim, joint) = junction_attachment::t_junction();
    let (from, to, arm, arms, pos) = {
        let map = sim.map();
        let junction = map.get(joint).unwrap();
        (
            map.pick_path_ground(34_000, 26_000).unwrap(),
            map.pick_path_junction(joint).unwrap(),
            junction.roads[0],
            junction.roads.clone(),
            junction.pos,
        )
    };
    let (edit, _) = road_options::preview(
        &sim,
        arm,
        LanePatternBuilder::new().sidewalk_sides(RoadSides::Right),
    )
    .unwrap();
    sim.apply_commands([&edit]);
    accepted(&sim);
    {
        let map = sim.map();
        assert_eq!(map.get(joint).unwrap().roads, arms);
        assert_eq!(map.get(joint).unwrap().pos, pos);
        let fresh = map.pick_path_junction(joint).expect("still eligible");
        assert_ne!(fresh, to);
    }
    let command = WorldCommand::MapMakeWalkingPath {
        from,
        to,
        control: None,
    };
    let stale = Rejection::WaterConnection(ConnectionError::Stale);
    assert_eq!(command.preview(&sim).err(), Some(stale));
    let before = sim.hashes();
    let history = sim.construction_history.retained_bytes();
    sim.apply_commands([&command]);
    assert_eq!(
        sim.read::<CommandOutcomes>().walking_path(0),
        Some(Err(stale))
    );
    assert_eq!(sim.hashes(), before);
    assert_eq!(sim.construction_history.retained_bytes(), history);
}

#[test]
fn p11_walking_junction_stamp_ignores_remote_edits_and_rejects_a_forged_stamp() {
    let (mut sim, joint) = junction_attachment::t_junction();
    let to = sim.map().pick_path_junction(joint).unwrap();
    let from = sim.map().pick_path_ground(34_000, 26_000).unwrap();
    crossings::second_road(&mut sim, 430.0);
    assert_eq!(sim.map().pick_path_junction(joint), Some(to));
    let arm = sim.map().get(joint).unwrap().roads[0];
    let (speed_only, _) =
        road_options::preview(&sim, arm, LanePatternBuilder::new().speed_limit(13.0)).unwrap();
    sim.apply_commands([&speed_only]);
    accepted(&sim);
    assert_eq!(sim.map().pick_path_junction(joint), Some(to));
    WorldCommand::MapMakeWalkingPath {
        from,
        to,
        control: None,
    }
    .preview(&sim)
    .unwrap();

    let PathEndpoint::Junction { expected, .. } = to else {
        unreachable!()
    };
    let forged = WorldCommand::MapMakeWalkingPath {
        from,
        to: PathEndpoint::Junction {
            joint,
            expected: expected ^ 1,
        },
        control: None,
    };
    assert_eq!(
        forged.preview(&sim).unwrap_err(),
        Rejection::WaterConnection(ConnectionError::Stale)
    );
}

#[test]
fn p11_walking_a_newly_ineligible_junction_loses_its_attachment() {
    let (mut sim, joint) = junction_attachment::t_junction();
    let (from, to, arm) = {
        let map = sim.map();
        (
            map.pick_path_ground(34_000, 26_000).unwrap(),
            map.pick_path_junction(joint).unwrap(),
            map.get(joint).unwrap().roads[0],
        )
    };
    let (edit, _) =
        road_options::preview(&sim, arm, LanePatternBuilder::new().sidewalks(false)).unwrap();
    sim.apply_commands([&edit]);
    accepted(&sim);
    assert_eq!(sim.map().pick_path_junction(joint), None);
    let command = WorldCommand::MapMakeWalkingPath {
        from,
        to,
        control: None,
    };
    assert_eq!(
        command.preview(&sim).unwrap_err(),
        Rejection::InvalidConnection
    );
}

fn wide_junction(mixed: bool) -> (Simulation, IntersectionID) {
    super::super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let wide = SmallRoadPreset::PedestrianStreet.lane_pattern();
    let mut arms = if mixed {
        let motor = LanePatternBuilder::new().build();
        vec![(100.0, 200.0, motor.clone()), (500.0, 340.0, motor)]
    } else {
        vec![(100.0, 200.0, wide.clone())]
    };
    arms.push((300.0, 390.0, wide));
    for (index, (x, y, pattern)) in arms.into_iter().enumerate() {
        if mixed && index == 2 {
            let map = sim.map();
            let joint = map
                .intersections()
                .values()
                .find(|joint| joint.roads.len() == 2)
                .unwrap();
            let to = map.pick_path_junction(joint.id).unwrap();
            let from = map.pick_path_ground(31_000, 15_000).unwrap();
            drop(map);
            WorldCommand::MapMakeWalkingPath {
                from,
                to,
                control: None,
            }
            .preview(&sim)
            .unwrap();
        }
        let from = {
            let map = sim.map();
            map.intersections()
                .values()
                .find(|joint| joint.pos.x == 300.0)
                .map_or_else(
                    || MapProject::ground(vec3(300.0, 200.0, 0.0)),
                    |joint| MapProject {
                        pos: joint.pos,
                        kind: ProjectKind::Intersection(joint.id),
                    },
                )
        };
        sim.apply_commands([&WorldCommand::MapMakeConnection {
            from,
            to: MapProject::ground(vec3(x, y, 0.0)),
            inter: None,
            pat: pattern,
        }]);
        accepted(&sim);
    }
    let joint = sim
        .map()
        .intersections()
        .values()
        .find(|joint| joint.roads.len() == if mixed { 3 } else { 2 })
        .unwrap()
        .id;
    (sim, joint)
}

#[test]
fn p11_walking_wide_junctions_refuse_picks_and_direct_commands() {
    for mixed in [false, true] {
        let (mut sim, joint) = wide_junction(mixed);
        let expected = junction_stamp(&sim, joint);
        let command = {
            let map = sim.map();
            let pos = map.get(joint).unwrap().pos;
            assert!(map
                .pick_path_attachment(ProjectKind::Intersection(joint), pos)
                .is_none());
            WorldCommand::MapMakeWalkingPath {
                from: map.pick_path_ground(31_000, 15_000).unwrap(),
                to: PathEndpoint::Junction { joint, expected },
                control: None,
            }
        };
        let reason = command.preview(&sim).unwrap_err();
        assert_eq!(reason, Rejection::InvalidConnection);
        let before = sim.hashes();
        sim.apply_commands([&command]);
        assert_eq!(
            sim.read::<CommandOutcomes>().walking_path(0),
            Some(Err(reason))
        );
        assert_eq!(sim.hashes(), before);

        let ground = sim.map().pick_path_ground(30_000, 20_000).unwrap();
        let bypass = WorldCommand::MapMakeWalkingPath {
            from: sim.map().pick_path_ground(31_000, 15_000).unwrap(),
            to: ground,
            control: None,
        };
        assert_eq!(
            bypass.preview(&sim).unwrap_err(),
            Rejection::WaterConnection(ConnectionError::PathOverlapsRoad)
        );
        sim.apply_commands([&bypass]);
        assert_eq!(
            sim.read::<CommandOutcomes>().walking_path(0),
            Some(Err(Rejection::WaterConnection(
                ConnectionError::PathOverlapsRoad
            )))
        );
        assert_eq!(sim.hashes(), before);
        if mixed {
            let map = sim.map();
            let motor = map
                .get(joint)
                .unwrap()
                .roads
                .iter()
                .copied()
                .find(|&road| {
                    let road = map.get(road).unwrap();
                    [road.src, road.dst]
                        .into_iter()
                        .any(|id| map.get(id).unwrap().pos.x == 100.0)
                })
                .unwrap();
            let curb = map
                .pick_path_attachment(ProjectKind::Road(motor), vec3(170.0, 150.0, 0.0))
                .unwrap();
            let from = map.pick_path_ground(17_000, 15_000).unwrap();
            drop(map);
            let command = WorldCommand::MapMakeWalkingPath {
                from,
                to: curb,
                control: None,
            };
            command.preview(&sim).unwrap();
            sim.apply_commands([&command]);
            accepted(&sim);
        }
    }
}

#[test]
fn p11_walking_summary_lists_physical_splits_in_travel_order() {
    let (mut sim, curb_road) = road_options::fixture();
    // Build the farther road first so slot order differs from traversal order.
    crossings::second_road(&mut sim, 310.0);
    crossings::second_road(&mut sim, 255.0);
    let (from, to) = {
        let map = sim.map();
        let curb = map
            .pick_path_attachment(ProjectKind::Road(curb_road), vec3(300.0, 210.0, 0.0))
            .unwrap();
        (curb, map.pick_path_ground(30_000, 35_000).unwrap())
    };
    let map = sim.map();
    let prepare = |start, end| {
        let mut work = WaterTopologyWork::new();
        work.road_preview = true;
        map.prepare_walking_path(start, end, None, &JunctionAdmission::default(), &mut work)
            .unwrap()
    };
    for (start, end, curb_index, ys, all_ys) in [
        (from, to, 0, [255.0, 310.0], [200.0, 255.0, 310.0]),
        (to, from, 1, [310.0, 255.0], [310.0, 255.0, 200.0]),
    ] {
        let prepared = prepare(start, end);
        let (curb, position) = prepared.summary().endpoints[curb_index];
        let PathEndpoint::Sidewalk(anchor) = from else {
            unreachable!()
        };
        assert_eq!(
            curb,
            WalkingPathAttachment::Curb {
                road: curb_road,
                side: anchor.side,
                station_cm: anchor.station_cm,
            }
        );
        let (edge, outward) = crate::map::building_parking::curb_edge(&map, anchor).unwrap();
        assert_eq!(position, edge - outward.z0() * 1.5);
        assert_eq!(prepared.summary().splits[curb_index * 2].position.y, 200.0);
        assert_eq!(
            prepared
                .summary()
                .crossings
                .iter()
                .map(|s| s.position.y)
                .collect::<Vec<_>>(),
            ys
        );
        let command = WorldCommand::MapMakeWalkingPath {
            from: start,
            to: end,
            control: None,
        };
        let quote = command.preview(&sim).unwrap();
        let preview = quote.road.unwrap();
        assert_eq!(
            preview
                .topology
                .splits
                .iter()
                .map(|s| s.position.y)
                .collect::<Vec<_>>(),
            all_ys
        );
        let summary = quote.walking_path.unwrap();
        assert_eq!(summary.endpoints[curb_index], (curb, position));
        assert_eq!(
            summary
                .crossings
                .iter()
                .map(|s| s.position.y)
                .collect::<Vec<_>>(),
            ys
        );
        assert!(!preview.topology.crosswalks.is_empty());
    }
}

#[test]
fn p11_walking_unrelated_claims_do_not_change_valid_request_work() {
    let (mut sim, joint) = junction_attachment::t_junction();
    let (from, to, far_turn) = {
        let map = sim.map();
        let arm = &map.roads()[map.get(joint).unwrap().roads[0]];
        let far = map.get(arm.other_end(joint).unwrap()).unwrap();
        let far_turn = far.turns().next().unwrap().id;
        (
            map.pick_path_ground(34_000, 26_000).unwrap(),
            map.pick_path_junction(joint).unwrap(),
            far_turn,
        )
    };
    let command = WorldCommand::MapMakeWalkingPath {
        from,
        to,
        control: None,
    };
    let inspect = |sim: &Simulation| {
        let map = sim.map();
        let admission = sim.read::<JunctionAdmission>();
        let mut work = WaterTopologyWork::new();
        work.remaining = 1_000_000;
        map.prepare_walking_path(from, to, None, &admission, &mut work)
            .unwrap();
        work.remaining
    };
    let sparse = inspect(&sim);
    let cost = command.preview(&sim).unwrap().cost;
    let mut owners = slotmapd::SlotMap::<crate::VehicleID, ()>::with_key();
    for count in [1, 16, 128] {
        while owners.len() < count {
            let owner = owners.insert(());
            sim.write::<JunctionAdmission>()
                .seed_saved_vehicle_claim(owner, far_turn, 0);
        }
        assert_eq!(inspect(&sim), sparse, "{count} unrelated claims");
        assert_eq!(command.preview(&sim).unwrap().cost, cost);
    }
    sim.apply_commands([&command]);
    accepted(&sim);
}

#[test]
fn p11_walking_a_live_claim_at_the_join_refuses_a_prepared_edit() {
    let (sim, joint) = junction_attachment::t_junction();
    let map = sim.map();
    let from = map.pick_path_ground(34_000, 26_000).unwrap();
    let to = map.pick_path_junction(joint).unwrap();
    let turn = map.get(joint).unwrap().turns().next().unwrap().id;
    let mut admission = JunctionAdmission::default();
    let prepare = |admission: &JunctionAdmission| {
        map.prepare_walking_path(from, to, None, admission, &mut WaterTopologyWork::new())
    };
    assert!(prepare(&admission).is_ok());
    let owner = slotmapd::SlotMap::<crate::VehicleID, ()>::with_key().insert(());
    admission.seed_saved_vehicle_claim(owner, turn, 0);
    assert_eq!(prepare(&admission).err(), Some(ConnectionError::Stale));
}

#[test]
fn p11_walking_final_leg_refusal_leaves_live_state_intact_with_or_without_parking() {
    for (tiled, parking) in [(false, false), (false, true), (true, false), (true, true)] {
        let (mut sim, road) = if tiled {
            road_options_in_play::tiled()
        } else {
            road_options::fixture()
        };
        let (x, y) = if tiled {
            (4350.0, 3700.0)
        } else {
            (300.0, 200.0)
        };
        sim.apply_commands([&WorldCommand::MapMakeConnection {
            from: MapProject::ground(vec3(x - 150.0, y + 70.0, 0.0)),
            to: MapProject::ground(vec3(x + 150.0, y + 70.0, 0.0)),
            inter: None,
            pat: LanePatternBuilder::new().build(),
        }]);
        accepted(&sim);
        if parking {
            let entrance =
                parking_entrance_near(&sim.map(), vec3(x - 120.0, y + 19.0, 0.0)).unwrap();
            sim.apply_commands([&WorldCommand::MapPlaceParkingGarage {
                kind: GarageKind::MultiStorey,
                entrance,
            }]);
            accepted(&sim);
            assert!(sim
                .read::<DrivewayTraffic>()
                .properties
                .touches_roads(&BTreeSet::from([road])));
        }
        let start = vec3(x - 90.0, y, 0.0);
        let car = spawn_driving_vehicle(
            &mut sim,
            VehicleKind::Car,
            Transform::new_dir(start, geom::Vec3::X),
        )
        .unwrap();
        let collider = sim.world().vehicles[car].collider.unwrap();
        sim.write::<TransportGrid>()
            .refresh_admission_colliders(sim.world());
        let moved = start + geom::Vec3::X * 5.0;
        sim.world.vehicles[car].trans.pos = moved;
        sim.write::<TransportGrid>()
            .set_position(collider.0, moved.xy());
        let point = |dy| ((x * 100.0) as i32, ((y + dy) * 100.0) as i32);
        let command = crossings::path(&sim, point(-35.0), point(110.0));
        let cost = command.preview(&sim).unwrap().cost;
        assert!(matches!(
            command.preview_with_work_limit(&sim, 1),
            Err(Rejection::RoadWorkLimit | Rejection::WaterWorkLimit)
        ));
        let gameplay_hashes = |sim: &Simulation| {
            let mut hashes = sim.hashes();
            // Tiled games record admitted commands and their refusals in the replay.
            hashes.remove("replay");
            hashes
        };
        let before = gameplay_hashes(&sim);
        let balance = sim.read::<Government>().money;
        let history = sim.construction_history.retained_bytes();
        let reason = Rejection::WaterConnection(ConnectionError::Stale);
        let mut batch = WorldCommands::from(vec![command]);
        batch.track_construction(&sim);
        crate::map::refuse_final_walking_leg(|| sim.apply_commands(batch.iter()));
        assert_eq!(
            sim.read::<CommandOutcomes>().walking_path(0),
            Some(Err(reason))
        );
        assert_eq!(
            gameplay_hashes(&sim),
            before,
            "tiled={tiled}, parking={parking}"
        );
        assert_eq!(sim.read::<Government>().money, balance);
        assert_eq!(sim.construction_history.retained_bytes(), history);
        sim.apply_commands(batch.iter());
        accepted(&sim);
        assert_eq!(crossings::crossing_paths(&sim).len(), 3);
        assert_eq!(balance - sim.read::<Government>().money, cost);
        assert!(sim.construction_history.retained_bytes() > history);
    }
}

fn apply_tracked(sim: &mut Simulation, command: WorldCommand) {
    let mut batch = WorldCommands::from(vec![command]);
    batch.track_construction(sim);
    sim.apply_commands(batch.iter());
}

fn undo_crossing_after_curb_round_trip() -> (Simulation, Vec<crate::map::RoadID>) {
    let (mut sim, road) = road_options::fixture();
    crossings::second_road(&mut sim, 270.0);
    let original = road_options::kinds(&sim, road);
    let (curb, _) = road_options::preview(
        &sim,
        road,
        LanePatternBuilder::new().parking_sides(RoadSides::Right),
    )
    .unwrap();
    apply_tracked(&mut sim, curb);
    accepted(&sim);
    let changed = road_options::kinds(&sim, road);
    assert_ne!(original, changed);

    apply_tracked(&mut sim, WorldCommand::UndoConstruction);
    assert_eq!(road_options::kinds(&sim, road), original);
    apply_tracked(&mut sim, WorldCommand::RedoConstruction);
    assert_eq!(road_options::kinds(&sim, road), changed);

    let command = crossings::path(&sim, (30_000, 17_000), (30_000, 31_000));
    apply_tracked(&mut sim, command);
    accepted(&sim);
    let built = crossings::crossing_paths(&sim);
    assert_eq!(built.len(), 3);

    apply_tracked(&mut sim, WorldCommand::UndoConstruction);
    assert!(crossings::crossing_paths(&sim).is_empty());
    assert_eq!(road_options::kinds(&sim, road), changed);
    apply_tracked(&mut sim, WorldCommand::UndoConstruction);
    assert_eq!(road_options::kinds(&sim, road), original);
    apply_tracked(&mut sim, WorldCommand::RedoConstruction);
    assert_eq!(road_options::kinds(&sim, road), changed);
    (sim, built)
}

#[test]
fn p11_walking_history_restores_the_curb_edit_and_undoes_the_crossing() {
    undo_crossing_after_curb_round_trip();
}

#[test]
fn p11_walking_redoes_the_crossing() {
    let (mut sim, built) = undo_crossing_after_curb_round_trip();
    apply_tracked(&mut sim, WorldCommand::RedoConstruction);
    assert_eq!(
        crossings::crossing_paths(&sim),
        built,
        "{:?}",
        sim.read::<CommandOutcomes>().last
    );
}

#[test]
fn p11_walking_crossing_detection_checks_the_minimum_angle() {
    let (sim, _) = road_options::fixture();
    let map = sim.map();
    let crossing = |rise_cm| {
        let from = map.pick_path_ground(24_000, 20_000 - rise_cm).unwrap();
        let to = map.pick_path_ground(36_000, 20_000 + rise_cm).unwrap();
        map.path_crossings(from, to, None, &mut 1_000_000)
    };
    // The limit is a sine of 0.5. With a 120 m run, a 69 m rise
    // is below the limit and a 70 m rise is above it.
    assert_eq!(
        crossing(3_450).err(),
        Some(ConnectionError::InvalidEndpoint)
    );
    assert_eq!(crossing(3_500).unwrap().unwrap().roads.len(), 1);
}

#[test]
fn p11_walking_replays_a_part_a_junction_stamp() {
    use common::saveload::{Bincode, Encoder};

    super::super::init_test_simulation();
    let mut sim = Simulation::new_game_with_replay(&crate::NewGameOptions {
        terrain_chunks: 16,
        preset: crate::MapPreset::Flat,
        land_mode: crate::map::LandMode::Unrestricted,
        ..crate::NewGameOptions::default()
    })
    .unwrap();
    let ground = |sim: &Simulation, x, y| {
        let xy = geom::vec2(x, y);
        MapProject::ground(xy.z(sim.map().environment().height(xy).unwrap()))
    };
    let pattern = LanePatternBuilder::new().build();
    let roads = WorldCommand::MapMakeMultipleConnections(
        vec![
            ground(&sim, 100.0, 200.0),
            ground(&sim, 300.0, 200.0),
            ground(&sim, 500.0, 200.0),
            ground(&sim, 300.0, 60.0),
        ],
        vec![
            (0, 1, None, pattern.clone()),
            (1, 2, None, pattern.clone()),
            (1, 3, None, pattern),
        ],
    );
    sim.apply_commands([&roads]);
    accepted(&sim);
    let joint = sim
        .map()
        .intersections()
        .values()
        .find(|joint| joint.pos.x == 300.0 && joint.pos.y == 200.0 && joint.roads.len() == 3)
        .unwrap()
        .id;
    let make_path = |to| WorldCommand::MapMakeWalkingPath {
        from: sim.map().pick_path_ground(34_000, 26_000).unwrap(),
        to,
        control: None,
    };
    let fresh = make_path(sim.map().pick_path_junction(joint).unwrap());
    let legacy = make_path(PathEndpoint::Junction {
        joint,
        expected: junction_stamp(&sim, joint),
    });
    let mut tape = sim.read::<crate::Replay>().clone();
    let start = tape.command_count();
    let tick = tape.last_tick_recorded;
    tape.push(tick, legacy);
    tape.record_batch(start, false, tick);
    sim.apply_commands([&fresh]);
    accepted(&sim);
    for tape in [tape, sim.read::<crate::Replay>().clone()] {
        let (mut replayed, mut loader) = Simulation::try_from_replay(tape).unwrap();
        assert!(loader.advance_tick(&mut replayed, &mut Simulation::schedule()));
        assert_eq!(sim.hashes().get("map"), replayed.hashes().get("map"));
    }
    let loaded: Simulation = Bincode::decode(&Bincode::encode(&sim).unwrap()).unwrap();
    assert_eq!(sim.hashes().get("map"), loaded.hashes().get("map"));
}

#[test]
fn p11_walking_low_elevated_approaches_block_paths_but_high_decks_clear() {
    for (height, crossing_x) in [(0.6, 125.0), (6.0, 300.0)] {
        super::super::init_test_simulation();
        let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
        let raised = |x, clearance| {
            let xy = geom::vec2(x, 250.0);
            let ground = sim.map().environment().height(xy).unwrap();
            MapProject::ground(xy.z(ground + clearance))
        };
        let from = raised(100.0, height);
        let to = raised(500.0, 6.0);
        sim.apply_commands([&WorldCommand::MapMakeConnection {
            from,
            to,
            inter: None,
            pat: LanePatternBuilder::new().build(),
        }]);
        accepted(&sim);
        assert!(sim.map().roads().values().next().unwrap().elevated_span());
        let x = (crossing_x * 100.0) as i32;
        let command = crossings::path(&sim, (x, 21_000), (x, 29_000));
        let preview = command.preview(&sim);
        if height < 1.0 {
            let reason = Rejection::WaterConnection(ConnectionError::PathOverlapsRoad);
            assert_eq!(preview.unwrap_err(), reason);
            let before = sim.hashes();
            sim.apply_commands([&command]);
            assert_eq!(
                sim.read::<CommandOutcomes>().walking_path(0),
                Some(Err(reason))
            );
            assert_eq!(sim.hashes(), before);
        } else {
            assert!(preview.unwrap().road.unwrap().topology.splits.is_empty());
            sim.apply_commands([&command]);
            accepted(&sim);
            assert_eq!(crossings::crossing_paths(&sim).len(), 1);
        }
    }
}

#[test]
fn p11_walking_existing_narrow_tip_with_a_wide_arm_refuses_ground_and_path_end() {
    let (mut sim, _) = road_options::fixture();
    let path = crossings::path(&sim, (30_000, 30_000), (30_000, 40_000));
    sim.apply_commands([&path]);
    accepted(&sim);
    let (joint, end, pos) = {
        let map = sim.map();
        let road = map
            .roads()
            .values()
            .find(|road| road.is_walking_path())
            .unwrap();
        let joint = road.dst;
        let pos = map.get(joint).unwrap().pos;
        (
            joint,
            map.pick_path_attachment(ProjectKind::Intersection(joint), pos)
                .unwrap(),
            pos,
        )
    };
    assert!(matches!(end, PathEndpoint::PathEnd { .. }));
    let outside = sim.map().pick_path_ground(30_000, 45_000).unwrap();
    WorldCommand::MapMakeWalkingPath {
        from: outside,
        to: end,
        control: None,
    }
    .preview(&sim)
    .unwrap();
    // An authored mixed tip can already exist when the editor opens a city.
    {
        let mut map = sim.map_mut();
        let wide_end = map.add_intersection(pos + geom::Vec3::X * 100.0);
        map.connect(
            joint,
            wide_end,
            &SmallRoadPreset::PedestrianStreet.lane_pattern(),
            crate::map::RoadSegmentKind::Straight,
        )
        .unwrap();
    }
    let ground = sim.map().pick_path_ground(30_000, 40_000).unwrap();
    for (to, error) in [
        (end, ConnectionError::Stale),
        (ground, ConnectionError::PathOverlapsRoad),
    ] {
        let command = WorldCommand::MapMakeWalkingPath {
            from: outside,
            to,
            control: None,
        };
        let expected = Rejection::WaterConnection(error);
        assert_eq!(command.preview(&sim).unwrap_err(), expected);
        let before = sim.hashes();
        sim.apply_commands([&command]);
        assert_eq!(
            sim.read::<CommandOutcomes>().walking_path(0),
            Some(Err(expected))
        );
        assert_eq!(sim.hashes(), before);
    }
}

#[test]
fn p11_walking_curb_attachment_uses_the_sidewalk_in_both_travel_directions() {
    let (sim, road) = road_options::fixture();
    let map = sim.map();
    for side in [RoadSide::Left, RoadSide::Right] {
        let curb = map.pick_path_sidewalk(road, side, 15_000).unwrap();
        let PathEndpoint::Sidewalk(anchor) = curb else {
            unreachable!()
        };
        let (edge, outward) = crate::map::building_parking::curb_edge(&map, anchor).unwrap();
        let ground = edge + outward.z0() * 40.0;
        let ground = map
            .pick_path_ground(
                (ground.x * 100.0).round() as i32,
                (ground.y * 100.0).round() as i32,
            )
            .unwrap();
        for (start, end, index) in [(curb, ground, 0), (ground, curb, 1)] {
            let prepared = map
                .prepare_walking_path(
                    start,
                    end,
                    None,
                    &JunctionAdmission::default(),
                    &mut WaterTopologyWork::new(),
                )
                .unwrap();
            assert_eq!(
                prepared.summary().endpoints[index].1,
                edge - outward.z0() * 1.5
            );
            assert_eq!(prepared.summary().splits[0].position.y, 200.0);
        }
    }
}

#[test]
fn p11_walking_remote_garages_and_itineraries_keep_crossing_work_local() {
    use crate::map::LaneKind;
    use crate::map_dynamic::Itinerary;
    use prototypes::Tick;

    let (mut sim, _) = road_options::fixture();
    crossings::second_road(&mut sim, 620.0);
    let command = crossings::path(&sim, (30_000, 16_000), (30_000, 24_000));
    let quote_work = |sim: &Simulation| {
        let mut low = 0;
        let mut high = crate::map::MAX_WATER_BATCH_WORK;
        command.preview_with_work_limit(sim, high).unwrap();
        while high - low > 1 {
            let mid = low + (high - low) / 2;
            if command.preview_with_work_limit(sim, mid).is_ok() {
                high = mid;
            } else {
                low = mid;
            }
        }
        high
    };
    sim.write::<TransportGrid>()
        .refresh_admission_colliders(sim.world());
    let initial = quote_work(&sim);
    for (count, station) in [150.0, 240.0, 330.0, 420.0].into_iter().enumerate() {
        let entrance = parking_entrance_near(&sim.map(), vec3(station, 639.0, 0.0)).unwrap();
        sim.apply_commands([&WorldCommand::MapPlaceParkingGarage {
            kind: GarageKind::MultiStorey,
            entrance,
        }]);
        accepted(&sim);
        for offset in [0.0, 10.0, 20.0, 30.0] {
            let (pose, itinerary) = {
                let map = sim.map();
                let (id, lane) = map
                    .lanes()
                    .iter()
                    .find(|(_, lane)| {
                        lane.kind == LaneKind::Driving
                            && (lane.points.first().y - 620.0).abs() < 12.0
                    })
                    .unwrap();
                let along = (count * 70) as f32 + 15.0 + offset;
                let (pos, dir) = lane.points.point_dir_along(along);
                let itinerary =
                    Itinerary::route_between_lanes(Tick(0), &map, (id, along), (id, along + 5.0))
                        .unwrap();
                (Transform::new_dir(pos, dir), itinerary)
            };
            let actor = spawn_driving_vehicle(&mut sim, VehicleKind::Car, pose).unwrap();
            sim.world.vehicles[actor].it = itinerary;
        }
        sim.write::<TransportGrid>()
            .refresh_admission_colliders(sim.world());
        assert_eq!(quote_work(&sim), initial, "{} remote garages", count + 1);
    }
    sim.apply_commands([&command]);
    accepted(&sim);
    assert_eq!(crossings::crossing_paths(&sim).len(), 2);
}

#[test]
fn p11_walking_round_two_replays_the_old_low_approach_outcome() {
    use common::saveload::{Bincode, Encoder, JSON};

    super::super::init_test_simulation();
    let mut sim = Simulation::new_game_with_replay(&crate::NewGameOptions {
        terrain_chunks: 16,
        preset: crate::MapPreset::Flat,
        land_mode: crate::map::LandMode::Unrestricted,
        ..crate::NewGameOptions::default()
    })
    .unwrap();
    let raised = |x, clearance| {
        let xy = geom::vec2(x, 250.0);
        MapProject::ground(xy.z(sim.map().environment().height(xy).unwrap() + clearance))
    };
    let approach = WorldCommand::MapMakeConnection {
        from: raised(100.0, 0.6),
        to: raised(500.0, 6.0),
        inter: None,
        pat: LanePatternBuilder::new().build(),
    };
    sim.apply_commands([&approach]);
    accepted(&sim);
    let command = crossings::path(&sim, (12_500, 21_000), (12_500, 29_000));

    // Reconstruct the prior recording: it admitted this path under commands.9.
    let mut tape = sim.read::<crate::Replay>().clone();
    assert_eq!(tape.version, "0.15.0+commands.9");
    let start = tape.command_count();
    let tick = tape.last_tick_recorded;
    tape.push(tick, command.clone());
    tape.record_batch(start, false, tick);
    let replay = |tape: &crate::Replay| {
        let bytes = JSON::encode(tape).unwrap();
        let (mut replayed, mut loader) =
            Simulation::try_from_replay(JSON::decode(&bytes).unwrap()).unwrap();
        assert!(loader.advance_tick(&mut replayed, &mut Simulation::schedule()));
        replayed
    };
    let legacy = replay(&tape);
    assert_eq!(crossings::crossing_paths(&legacy).len(), 1);

    // A current recording must preserve the live refusal too.
    sim.apply_commands([&command]);
    assert_eq!(
        sim.read::<CommandOutcomes>().walking_path(0),
        Some(Err(Rejection::WaterConnection(
            ConnectionError::PathOverlapsRoad
        )))
    );
    assert_eq!(sim.hashes(), replay(&sim.read::<crate::Replay>()).hashes());

    // A snapshot can resume recording after replaying a legacy prefix.
    let mut continued: Simulation = Bincode::decode(&Bincode::encode(&legacy).unwrap()).unwrap();
    let nearby = crossings::path(&continued, (12_000, 21_000), (12_000, 29_000));
    continued.apply_commands([&nearby]);
    assert_eq!(
        continued.read::<CommandOutcomes>().walking_path(0),
        Some(Err(Rejection::WaterConnection(
            ConnectionError::PathOverlapsRoad
        )))
    );
    assert_eq!(
        continued.hashes(),
        replay(&continued.read::<crate::Replay>()).hashes()
    );
}

#[test]
fn p11_walking_round_two_split_work_survives_reload() {
    use crate::world_command::PrepareBudget;
    use common::saveload::{Bincode, Encoder};

    let (sim, _) = road_options::fixture();
    let command = crossings::path(&sim, (30_000, 16_000), (30_000, 24_000));
    let bytes = Bincode::encode(&sim).unwrap();
    let comparison = |limit| {
        let mut results = Vec::new();
        for warm in [false, true] {
            let mut sim: Simulation = Bincode::decode(&bytes).unwrap();
            if warm {
                sim.write::<TransportGrid>()
                    .refresh_admission_colliders(sim.world());
            }
            let mut budget = PrepareBudget::for_preview(limit);
            let reason = command.apply_in_batch(
                &mut sim,
                crate::economy::BudgetCategory::Construction,
                &mut budget,
            );
            results.push((reason, *budget.road_work_remaining()));
        }
        results
    };
    let full = crate::map::MAX_WATER_BATCH_WORK;
    let loose = comparison(full);
    let tight = full - loose[0].1;
    assert_eq!(comparison(tight), [(None, 0); 2], "apply at {tight}");
    assert_eq!(loose[0], loose[1]);

    let loaded: Simulation = Bincode::decode(&bytes).unwrap();
    sim.write::<TransportGrid>()
        .refresh_admission_colliders(sim.world());
    let mut low = 0;
    let mut high = full;
    while high - low > 1 {
        let mid = low + (high - low) / 2;
        if command.preview_with_work_limit(&loaded, mid).is_ok() {
            high = mid;
        } else {
            low = mid;
        }
    }
    assert!(
        command.preview_with_work_limit(&sim, high).is_ok(),
        "preview at {high}"
    );
    for city in [&sim, &loaded] {
        assert_eq!(
            command.preview_with_work_limit(city, low).unwrap_err(),
            Rejection::WaterWorkLimit
        );
    }
}

#[test]
fn p11_walking_split_work_matches_after_scheduled_movement() {
    use crate::economy::BudgetCategory;
    use crate::map_dynamic::Itinerary;
    use crate::world_command::PrepareBudget;
    use common::saveload::{Bincode, Encoder};

    let fixture = || {
        let (mut sim, road) = road_options::fixture();
        let start = vec3(300.0, 215.75, 0.0);
        let car = spawn_driving_vehicle(
            &mut sim,
            VehicleKind::Car,
            Transform::new_dir(start, -geom::Vec3::Y),
        )
        .unwrap();
        let vehicle = &mut sim.world.vehicles[car];
        let collider = vehicle.collider.unwrap().0;
        vehicle.it = Itinerary::simple(vec![start - geom::Vec3::Y]);
        vehicle.speed.0 = 0.4 / prototypes::DELTA;

        let mut schedule = Simulation::schedule();
        schedule.retain_systems(|name| {
            matches!(name, "transport_grid_synchronize" | "itinerary_update")
        });
        sim.tick(&mut schedule, []);

        let pos = sim.world.vehicles[car].trans.pos;
        let map = sim.map();
        let road = &map.roads()[road];
        let north = road.points().first().y + road.width * 0.5 + 6.0;
        assert!(pos.y < north && north < start.y, "{pos:?}, bound {north}");
        drop(map);
        let grid = sim.read::<TransportGrid>();
        assert!(grid.has_current_collider_index());
        assert_eq!(grid.get(collider).unwrap().0, start.xy());
        drop(grid);
        sim
    };

    // Measure the work for this geometry with an allowance large enough to
    // build the projection. Require the exact same boundary after reload.
    let work_without_car = {
        let mut sim = fixture();
        let limit = crate::map::MAX_WATER_BATCH_WORK;
        let mut budget = PrepareBudget::for_preview(limit);
        let command = crossings::path(&sim, (30_000, 16_000), (30_000, 24_000));
        assert_eq!(command.apply_in_batch(&mut sim, BudgetCategory::Construction, &mut budget), None);
        limit - *budget.road_work_remaining()
    };
    for limit in [work_without_car - 1, work_without_car, work_without_car + 1] {
        let results = ["live", "cloned grid", "reloaded"].map(|state| {
            let mut sim = fixture();
            let before = sim.hashes();
            match state {
                "cloned grid" => {
                    let grid = sim.read::<TransportGrid>().clone();
                    *sim.write::<TransportGrid>() = grid;
                }
                "reloaded" => sim = Bincode::decode(&Bincode::encode(&sim).unwrap()).unwrap(),
                _ => {}
            }
            assert_eq!(
                sim.read::<TransportGrid>().has_current_collider_index(),
                state == "live"
            );
            assert_eq!(sim.hashes(), before, "{state}");

            let command = crossings::path(&sim, (30_000, 16_000), (30_000, 24_000));
            let preview = command.preview_with_work_limit(&sim, limit).map(|_| ());
            let mut budget = PrepareBudget::for_preview(limit);
            let apply =
                command.apply_in_batch(&mut sim, BudgetCategory::Construction, &mut budget);
            (preview, apply, *budget.road_work_remaining())
        });
        assert!(results.iter().all(|result| *result == results[0]), "at {limit}: {results:?}");
        if let Some(remaining) = limit.checked_sub(work_without_car) {
            assert_eq!(results[0], (Ok(()), None, remaining));
        } else {
            assert_eq!(results[0].0, Err(crate::world_command::Rejection::WaterWorkLimit));
            assert_eq!(results[0].1, Some(crate::world_command::Rejection::WaterWorkLimit));
        }
    }
}

#[test]
fn p11_walking_round_two_shallow_turn_blocks_a_split_with_either_grid() {
    use crate::map::{LaneKind, RoadSegmentKind, TraverseKind, TurnKind};
    use crate::map_dynamic::Itinerary;
    use prototypes::Tick;

    super::super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let turn = {
        let mut map = sim.map_mut();
        let center = vec3(300.0, 300.0, 0.0);
        let joint = map.add_intersection(center);
        let pattern = LanePatternBuilder::new().build();
        let mut arms = Vec::new();
        for angle in [180.0_f32, 0.0, 14.0] {
            let (y, x) = angle.to_radians().sin_cos();
            let end = map.add_intersection(center + vec3(x, y, 0.0) * 190.0);
            arms.push(
                map.connect(joint, end, &pattern, RoadSegmentKind::Straight)
                    .unwrap(),
            );
            map.update_intersection(end, |_| {});
        }
        map.update_intersection(joint, |_| {});
        let junction = &map.intersections()[joint];
        let turn = junction
            .turns()
            .find(|turn| {
                turn.kind == TurnKind::Driving
                    && map.lanes()[turn.id.src].parent == arms[0]
                    && map.lanes()[turn.id.dst].parent == arms[1]
            })
            .unwrap();
        assert_eq!(map.lanes()[turn.id.src].kind, LaneKind::Driving);
        assert!(turn.points.last().x > center.x + junction.radius + 8.0);
        turn.id
    };
    let (pos, route) = {
        let map = sim.map();
        let source = &map.lanes()[turn.src].points;
        let start = source.length() - 0.5;
        let mut route =
            Itinerary::route_between_lanes(Tick(0), &map, (turn.src, start), (turn.dst, 50.0))
                .unwrap();
        let points = &map.intersections()[turn.parent]
            .find_turn(turn)
            .unwrap()
            .points;
        let pos = route.update(
            source.point_along(start),
            points.length() - 0.5,
            Tick(0),
            0,
            &map,
        );
        assert_eq!(route.get_travers().unwrap().kind, TraverseKind::Turn(turn));
        let joint = &map.intersections()[turn.parent];
        assert!(pos.x > joint.pos.x + joint.radius + 8.0, "{pos:?}");
        (pos, route)
    };
    let actor = spawn_driving_vehicle(
        &mut sim,
        VehicleKind::Car,
        Transform::new_dir(pos, geom::Vec3::X),
    )
    .unwrap();
    sim.world.vehicles[actor].it = route;
    let command = crossings::path(&sim, (19_000, 26_000), (19_000, 34_000));
    for warm in [false, true] {
        if warm {
            sim.write::<TransportGrid>()
                .refresh_admission_colliders(sim.world());
        }
        assert_eq!(
            command.preview(&sim).err(),
            Some(Rejection::BusyConflict),
            "warm={warm}"
        );
        sim.apply_commands([&command]);
        assert_eq!(
            sim.read::<CommandOutcomes>().walking_path(0),
            Some(Err(Rejection::BusyConflict)),
            "warm={warm}"
        );
    }
}

#[test]
fn p11_walking_round_two_apply_only_visits_local_departures_and_waits() {
    use crate::map::building_parking::BuildingParking;
    use crate::map_dynamic::{DirectedEndpoint, DirectedSearch, DirectedSearchResult};

    let apply = |remote_sites: usize| {
        let (mut sim, joint) = junction_attachment::t_junction();
        crossings::second_road(&mut sim, 620.0);
        let (local_turn, remote_turn, command) = {
            let map = sim.map();
            let remote = map
                .intersections()
                .values()
                .find(|j| j.pos.y == 620.0)
                .unwrap();
            let local_turn = map.intersections()[joint].turns().next().unwrap().id;
            let remote_turn = remote.turns().next().unwrap().id;
            (
                local_turn,
                remote_turn,
                WorldCommand::MapMakeWalkingPath {
                    from: map.pick_path_ground(34_000, 26_000).unwrap(),
                    to: map.pick_path_junction(joint).unwrap(),
                    control: None,
                },
            )
        };
        let mut owners = slotmapd::SlotMap::<crate::VehicleID, ()>::with_key();
        let local = owners.insert(());
        let mut departures = Vec::new();
        for x in [150.0, 240.0, 330.0, 420.0].into_iter().take(remote_sites) {
            let entrance = parking_entrance_near(&sim.map(), vec3(x, 639.0, 0.0)).unwrap();
            sim.apply_commands([&WorldCommand::MapPlaceParkingGarage {
                kind: GarageKind::MultiStorey,
                entrance,
            }]);
            accepted(&sim);
            let site = sim
                .read::<CommandOutcomes>()
                .parking_garage(0)
                .unwrap()
                .unwrap();
            let (slot, approach) = {
                let traffic = sim.read::<DrivewayTraffic>();
                let (slot, from, _) = traffic
                    .properties
                    .arrival_target(site, crate::VehicleID::default(), None)
                    .unwrap();
                (slot, from.transform(&sim.map()).unwrap())
            };
            let car = spawn_driving_vehicle(&mut sim, VehicleKind::Car, approach).unwrap();
            let mut traffic = sim.resources.write::<DrivewayTraffic>();
            let mut grid = sim.resources.write::<TransportGrid>();
            let map = sim.resources.read::<crate::map::Map>();
            let properties = &mut traffic.properties;
            assert!(properties.hold(site, slot, crate::HumanID::default(), car));
            let admission = sim.resources.read::<JunctionAdmission>();
            assert!(properties.start_arrival(
                &map,
                &admission,
                &mut grid,
                car,
                &mut sim.world.vehicles[car]
            ));
            for _ in 0..400 {
                if properties.parked_at(car).is_some() {
                    break;
                }
                properties.update(&map, &admission, &mut sim.world, &mut grid, |_, _| {});
            }
            let from = properties.stored_access(car).unwrap();
            let to = DirectedEndpoint {
                offset_cm: from.offset_cm + 200,
                ..from
            };
            let DirectedSearchResult::Feasible(route) =
                DirectedSearch::new(from, to).advance(&map, &mut 100_000)
            else {
                panic!("a departure route on the remote garage lane");
            };
            departures.push((car, route));
        }
        {
            let mut traffic = sim.resources.write::<DrivewayTraffic>();
            let mut grid = sim.resources.write::<TransportGrid>();
            // Synchronize removal of the arrival colliders before testing exit sweeps.
            grid.maintain_deterministic();
            for (car, route) in departures {
                assert!(traffic.properties.start_departure(
                    &sim.resources.read::<crate::map::Map>(),
                    &sim.resources.read::<JunctionAdmission>(),
                    &mut grid,
                    car,
                    &mut sim.world.vehicles[car],
                    route,
                ));
            }
        }
        let remote_waits: Vec<_> = (0..32 * remote_sites).map(|_| owners.insert(())).collect();
        {
            let mut admission = sim.write::<JunctionAdmission>();
            admission.seed_vehicle_wait(local, local_turn, 1);
            for &owner in &remote_waits {
                admission.seed_vehicle_wait(owner, remote_turn, 1);
            }
        }
        sim.write::<TransportGrid>()
            .refresh_admission_colliders(sim.world());
        BuildingParking::take_departure_reconcile_visits();
        JunctionAdmission::take_wait_reset_visits();
        sim.apply_commands([&command]);
        accepted(&sim);
        let admission = sim.read::<JunctionAdmission>();
        assert_eq!(admission.vehicle_wait(local, 1), 0);
        for owner in remote_waits {
            assert_eq!(admission.vehicle_wait(owner, 1), 1);
        }
        assert_eq!(
            sim.read::<DrivewayTraffic>()
                .properties
                .active_sweeps()
                .count(),
            remote_sites
        );
        (
            BuildingParking::take_departure_reconcile_visits(),
            JunctionAdmission::take_wait_reset_visits(),
        )
    };
    let sparse = apply(0);
    assert_eq!(apply(1), sparse);
    assert_eq!(apply(4), sparse);
}
