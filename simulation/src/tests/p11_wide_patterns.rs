use crate::economy::Government;
use crate::map::{
    LandDenial, LandMode, LaneDirection, LaneKind, LanePatternBuilder, MapProject, PathKind,
    RoadSides, SmallRoadPreset, TraverseKind,
};
use crate::map_dynamic::{BuildingInfos, Itinerary};
use crate::transportation::{put_pedestrian_in_transport_grid, Location, TransportGrid};
use crate::world_command::{fits_replay_batch, CommandOutcomes, Rejection, WorldCommand};
use crate::{MapPreset, NewGameOptions, Simulation};
use common::saveload::{Bincode, Encoder};
use geom::{vec2, vec3, Transform};
use prototypes::Tick;

#[test]
fn p11_wide_mixed_batch_replays_the_base_partial_build() {
    use crate::{Replay, ReplayJson, SimulationOptions, SnapshotRevision};

    crate::tests::init_test_simulation();
    let mut city = Simulation::new_with_options(SimulationOptions {
        terrain_size: 16,
        preset: MapPreset::Flat,
        seed: 6042,
        ..SimulationOptions::LEGACY
    });
    let projects = [
        (120.0, 360.0),
        (220.0, 360.0),
        (120.0, 540.0),
        (220.0, 540.0),
    ]
    .map(|(x, y)| MapProject::ground(vec3(x, y, 0.0)));
    let invalid = crate::map::LanePattern {
        lanes_forward: vec![(LaneKind::Walking, 1.4)],
        lanes_backward: vec![(LaneKind::Walking, 0.0)],
        local_one_way: false,
    };
    let valid = LanePatternBuilder::new().build();
    let cost = Government::connection_cost(projects[2].pos, projects[3].pos, &valid).unwrap();
    let command = WorldCommand::MapMakeMultipleConnections(
        projects.to_vec(),
        vec![(0, 1, None, invalid), (2, 3, None, valid)],
    );
    let before_roads = city.map().roads().len();
    let before_money = city.read::<Government>().money;
    city.apply_commands([&command]);

    let revision = SnapshotRevision::new(1);
    let sidecar = ReplayJson::encode_sidecar(&city.read::<Replay>(), revision).unwrap();
    let recording = Simulation::decode_replay_sidecar(&sidecar, Some(revision)).unwrap();
    let (mut replayed, mut cursor) = Simulation::from_replay(recording);
    cursor.validate_batches(fits_replay_batch).unwrap();
    let mut schedule = Simulation::schedule();
    while !cursor.advance_tick(&mut replayed, &mut schedule) {}

    for world in [&city, &replayed] {
        let outcomes = world.read::<CommandOutcomes>();
        let batch = outcomes.connection_batch(0).expect("mixed batch outcome");
        assert_eq!(
            outcomes.rejections_for(0),
            &[("MapMakeMultipleConnections", Rejection::InvalidConnection)]
        );
        assert_eq!(batch.links[0], Err(Rejection::InvalidConnection));
        let roads = batch.links[1].as_ref().expect("independent link built");
        assert_eq!(roads.len(), 1);
        assert!(world.map().get(roads[0]).is_some());
        assert!(batch
            .projects
            .iter()
            .map(Option::is_some)
            .eq([false, false, true, true]));
        assert_eq!(world.map().roads().len(), before_roads + 1);
        assert_eq!(before_money - world.read::<Government>().money, cost);
    }
    // Built and charged by f9265c41 when replaying this mixed batch.
    let hashes = replayed.hashes();
    assert_eq!(hashes["map"], 15_713_179_105_602_347_035);
    assert_eq!(hashes["government"], 10_094_547_171_333_855_238);
    assert_eq!(hashes["budget"], 17_867_219_281_214_911_246);
    assert_eq!(hashes, city.hashes());
}

#[test]
fn p11_wide_preset_records_two_four_metre_per_second_lanes() {
    let wide = SmallRoadPreset::PedestrianStreet.lane_pattern();
    assert_eq!(
        wide.lanes().collect::<Vec<_>>(),
        [
            (LaneKind::Walking, LaneDirection::Forward, 4.0),
            (LaneKind::Walking, LaneDirection::Backward, 4.0),
        ]
    );
    let narrow = SmallRoadPreset::WalkingPath.lane_pattern();
    assert_eq!(
        narrow.lanes().collect::<Vec<_>>(),
        [(LaneKind::Walking, LaneDirection::Forward, 1.4)]
    );
}

#[test]
fn p11_wide_layout_is_independent_of_speed_validity() {
    let mut street = SmallRoadPreset::PedestrianStreet.lane_pattern();
    street.lanes_forward[0].1 = 1.4;
    street.lanes_backward[0].1 = 1.4;
    assert!(street.has_valid_player_walking_layout());
    assert!(street.has_finite_positive_speeds());

    for speed in [0.0, -1.0, f32::INFINITY, f32::NAN] {
        street.lanes_backward[0].1 = speed;
        assert!(street.has_valid_player_walking_layout());
        assert!(!street.has_finite_positive_speeds());
    }
    assert!(!SmallRoadPreset::WalkingPath
        .lane_pattern()
        .has_valid_player_walking_layout());
}

#[test]
fn p11_wide_local_street_keeps_both_sidewalks_with_or_without_parking() {
    let local = SmallRoadPreset::LocalOneWay { curb_parking: true }.lane_pattern();
    let without_parking = local.with_curbs(RoadSides::None, RoadSides::Both).unwrap();
    assert_eq!(
        without_parking,
        SmallRoadPreset::LocalOneWay {
            curb_parking: false
        }
        .lane_pattern()
    );
    for sidewalks in [RoadSides::None, RoadSides::Left, RoadSides::Right] {
        assert!(local.with_curbs(RoadSides::Right, sidewalks).is_none());
    }
}

#[test]
fn p11_wide_street_respects_land_in_preview_and_commit() {
    crate::tests::init_test_simulation();
    let mut sim = Simulation::new_game(&NewGameOptions {
        land_mode: LandMode::Tiled,
        preset: MapPreset::Flat,
        terrain_chunks: 16,
        seed: 6042,
        ..NewGameOptions::default()
    })
    .unwrap();
    let command = WorldCommand::MapMakeConnection {
        from: MapProject::ground(vec3(100.0, 100.0, 0.0)),
        to: MapProject::ground(vec3(200.0, 100.0, 0.0)),
        inter: None,
        pat: SmallRoadPreset::PedestrianStreet.lane_pattern(),
    };
    let refusal = command.preview(&sim).unwrap_err();
    assert!(matches!(
        refusal,
        Rejection::LandDenied(LandDenial::Unowned(_))
    ));
    let before = sim.hashes();
    sim.apply_commands([&command]);
    assert_eq!(
        sim.read::<CommandOutcomes>().rejections_for(0)[0].1,
        refusal
    );
    assert_eq!(sim.hashes(), before);
}

#[test]
fn p11_wide_straight_and_curved_previews_match_built_lanes_and_a_walk_completes() {
    crate::tests::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(1, 6042).unwrap();
    let ground = |x, y| MapProject::ground(vec3(x, y, 0.0));
    sim.apply_commands([&WorldCommand::MapMakeConnection {
        from: ground(100.0, 330.0),
        to: ground(400.0, 330.0),
        inter: None,
        pat: LanePatternBuilder::new().build(),
    }]);
    let house = {
        let lot = sim.map().lots().keys().next().unwrap();
        let house = sim.map_mut().build_house(lot).unwrap();
        sim.write::<BuildingInfos>().insert(house);
        crate::souls::residence::on_house_built(&sim, house);
        house
    };

    for (from, to, inter) in [
        (ground(100.0, 100.0), ground(175.0, 100.0), None),
        (
            ground(250.0, 140.0),
            ground(345.0, 205.0),
            Some(vec2(300.0, 145.0)),
        ),
    ] {
        let command = WorldCommand::MapMakeConnection {
            from,
            to,
            inter,
            pat: SmallRoadPreset::PedestrianStreet.lane_pattern(),
        };
        let preview = command.preview(&sim).unwrap();
        let before = sim.read::<Government>().money;
        sim.apply_commands([&command]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        assert_eq!(before - sim.read::<Government>().money, preview.cost);

        let (walk, pos, dir, destination, length) = {
            let map = sim.map();
            let road = map
                .roads()
                .values()
                .find(|road| road.points().first().xy().is_close(from.pos.xy(), 0.01))
                .unwrap();
            assert_eq!(
                road.points().as_slice(),
                preview.road.unwrap().deck.as_slice()
            );
            assert!(!road.is_walking_path());
            assert!(!road.allows_motor_access());
            assert!(map.lots().values().all(|lot| lot.parent != road.id));
            let lanes: Vec<_> = road.lanes_iter().map(|(id, _)| &map.lanes()[id]).collect();
            assert_eq!(lanes.len(), 2);
            assert_eq!((lanes[0].src, lanes[0].dst), (road.src, road.dst));
            assert_eq!((lanes[1].src, lanes[1].dst), (road.dst, road.src));
            for lane in &lanes {
                assert_eq!((lane.kind, lane.speed_limit), (LaneKind::Walking, 4.0));
            }
            let lane = &lanes[0];
            let length = lane.points.length();
            let (pos, dir) = lane.points.point_dir_along(5.0);
            let destination = lane.points.point_along(length - 5.0);
            let walk = Itinerary::route(
                Tick(sim.get_tick()),
                pos,
                destination,
                &map,
                PathKind::Pedestrian,
            )
            .expect("a route down the wide pedestrian street");
            let route = walk.get_route().unwrap();
            assert!(
                route.cur.kind == TraverseKind::Lane(lane.id)
                    || route
                        .reversed_route
                        .iter()
                        .any(|step| step.kind == TraverseKind::Lane(lane.id))
            );
            (walk, pos, dir, destination, length)
        };
        let walker = crate::souls::human::spawn_human(&mut sim, house).unwrap();
        let collider = put_pedestrian_in_transport_grid(&mut sim.write::<TransportGrid>(), pos);
        sim.world.edit_human(walker, |human| {
            human.location = Location::Outside;
            human.trans = Transform::new_dir(pos, dir);
            human.it = walk;
            human.collider = Some(collider);
        });
        let walking_speed = sim.world.humans[walker].pedestrian.walking_speed;
        let drain_ticks = (2.0 * length / (walking_speed * prototypes::DELTA)).ceil() as usize;
        let mut schedule = Simulation::schedule();
        schedule.retain_systems(|name| {
            matches!(
                name,
                "pedestrian_decision_system" | "transport_grid_synchronize" | "itinerary_update"
            )
        });
        assert!(
            (0..drain_ticks).any(|_| {
                sim.tick(&mut schedule, []);
                sim.world.humans[walker]
                    .trans
                    .pos
                    .is_close(destination, 0.5)
            }),
            "the walker did not reach the destination"
        );
    }

    let loaded: Simulation = Bincode::decode(&Bincode::encode(&sim).unwrap()).unwrap();
    let map = loaded.map();
    let wide = SmallRoadPreset::PedestrianStreet.lane_pattern();
    assert_eq!(
        map.roads()
            .values()
            .filter(|road| road.pattern(map.lanes()) == wide)
            .count(),
        2
    );
}
