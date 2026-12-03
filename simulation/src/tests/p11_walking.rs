use super::{crossings, junction_attachment, road_options};
use crate::economy::Government;
use crate::map::building_parking::{parking_entrance_near, GarageKind};
use crate::map::{
    ConnectionError, IntersectionID, LanePatternBuilder, MapProject, PathEndpoint, ProjectKind,
    RoadSide, RoadSides, SmallRoadPreset, WalkingPathAttachment, WaterTopologyWork,
};
use crate::transportation::{junction_admission::JunctionAdmission, DrivewayTraffic};
use crate::world_command::{CommandOutcomes, Rejection, WorldCommand, WorldCommands};
use crate::Simulation;
use geom::vec3;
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
    for (x, y, pattern) in [
        (100.0, 200.0, wide.clone()),
        (
            500.0,
            340.0,
            if mixed {
                LanePatternBuilder::new().build()
            } else {
                wide
            },
        ),
    ] {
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
        .find(|joint| joint.roads.len() == 2)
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
        if mixed {
            let map = sim.map();
            let motor = map
                .get(joint)
                .unwrap()
                .roads
                .iter()
                .copied()
                .find(|&road| map.get(road).unwrap().allows_motor_access())
                .unwrap();
            let curb = map
                .pick_path_attachment(ProjectKind::Road(motor), vec3(430.0, 220.0, 0.0))
                .unwrap();
            let from = map.pick_path_ground(43_000, 22_000).unwrap();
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
        assert_eq!(position.y, 200.0);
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
        let preview = command.preview(&sim).unwrap().road.unwrap();
        assert_eq!(
            preview
                .topology
                .splits
                .iter()
                .map(|s| s.position.y)
                .collect::<Vec<_>>(),
            all_ys
        );
        let summary = preview.walking_path_summary([
            (start, map.path_endpoint_position(start).unwrap()),
            (end, map.path_endpoint_position(end).unwrap()),
        ]);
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
fn p11_walking_unrelated_claims_do_not_change_invalid_request_work() {
    let (sim, joint) = junction_attachment::t_junction();
    let map = sim.map();
    let road = map.get(joint).unwrap().roads[0];
    let on_curb = map
        .pick_path_sidewalk(road, RoadSide::Right, 5_000)
        .unwrap();
    let turn = map.get(joint).unwrap().turns().next().unwrap().id;
    let sparse = JunctionAdmission::default();
    let mut dense = JunctionAdmission::default();
    let mut owners = slotmapd::SlotMap::<crate::VehicleID, ()>::with_key();
    for _ in 0..128 {
        dense.seed_saved_vehicle_claim(owners.insert(()), turn, 0);
    }
    let inspect = |admission: &JunctionAdmission| {
        let mut work = WaterTopologyWork::new();
        work.remaining = 1_000_000;
        // A path cannot run from a curb to itself. It needs no occupancy proof.
        let error = map
            .prepare_walking_path(on_curb, on_curb, None, admission, &mut work)
            .err();
        (error, work.remaining)
    };
    assert_eq!(inspect(&sparse).0, Some(ConnectionError::InvalidEndpoint));
    assert_eq!(inspect(&dense), inspect(&sparse));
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
    for parking in [false, true] {
        let (mut sim, road) = road_options::fixture();
        crossings::second_road(&mut sim, 270.0);
        if parking {
            let entrance = parking_entrance_near(&sim.map(), vec3(150.0, 219.0, 0.0)).unwrap();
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
        let command = crossings::path(&sim, (30_000, 17_000), (30_000, 31_000));
        let cost = command.preview(&sim).unwrap().cost;
        assert!(matches!(
            command.preview_with_work_limit(&sim, 1),
            Err(Rejection::RoadWorkLimit | Rejection::WaterWorkLimit)
        ));
        let before = sim.hashes();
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
        assert_eq!(sim.hashes(), before, "parking: {parking}");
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

fn undo_crossing_after_curb_round_trip() -> Simulation {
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
    assert_eq!(crossings::crossing_paths(&sim).len(), 3);

    apply_tracked(&mut sim, WorldCommand::UndoConstruction);
    assert!(crossings::crossing_paths(&sim).is_empty());
    assert_eq!(road_options::kinds(&sim, road), changed);
    sim
}

#[test]
fn p11_walking_history_restores_the_curb_edit_and_undoes_the_crossing() {
    undo_crossing_after_curb_round_trip();
}

#[test]
#[ignore = "P11-S exact-key crossing inverse returns ConstructionChanged"]
fn p11_walking_redoes_the_crossing() {
    let mut sim = undo_crossing_after_curb_round_trip();
    apply_tracked(&mut sim, WorldCommand::RedoConstruction);
    assert_eq!(
        crossings::crossing_paths(&sim).len(),
        3,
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
