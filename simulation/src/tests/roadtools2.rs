use super::TestCtx;
use crate::map::{LaneKind, LanePattern, MapProject, ProjectKind, RoadID, SmallRoadPreset};
use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};
use crate::Simulation;
use geom::vec3;

fn ground(x: f32, y: f32) -> MapProject {
    MapProject {
        pos: vec3(x, y, 0.),
        kind: ProjectKind::Ground,
    }
}

fn pedestrian_street() -> LanePattern {
    SmallRoadPreset::PedestrianStreet.lane_pattern()
}

fn connect(sim: &mut Simulation, pat: LanePattern) -> Result<RoadID, Rejection> {
    let command = WorldCommand::MapMakeMultipleConnections(
        vec![ground(40., 100.), ground(200., 100.)],
        vec![(0, 1, None, pat)],
    );
    sim.apply_commands([&command]);
    let outcomes = sim.read::<CommandOutcomes>();
    if let Some(&(_, reason)) = outcomes.rejections_for(0).first() {
        return Err(reason);
    }
    let batch = outcomes.connection_batch(0).expect("accepted batch");
    Ok(batch.links[0].as_ref().unwrap()[0])
}

#[test]
fn player_can_place_a_pedestrian_street() {
    let mut ctx = TestCtx::new();
    let road = connect(&mut ctx.g, pedestrian_street()).unwrap();
    let map = ctx.g.map();
    let road = &map.roads()[road];
    assert!(!road.is_walking_path());
    assert!(!road.allows_motor_access());
    assert_eq!(
        road.lanes_iter().map(|(_, kind)| kind).collect::<Vec<_>>(),
        [LaneKind::Walking, LaneKind::Walking]
    );
    assert!(map.lots().values().all(|lot| lot.parent != road.id));
}

#[test]
fn other_walking_only_patterns_stay_rejected() {
    let mut ctx = TestCtx::new();
    let mut wide = pedestrian_street();
    wide.lanes_forward.push((LaneKind::Walking, 4.0));
    let mut one_way = pedestrian_street();
    one_way.lanes_backward.clear();
    for pattern in [wide, one_way] {
        assert_eq!(
            connect(&mut ctx.g, pattern),
            Err(Rejection::InvalidConnection)
        );
    }
}

mod road_options {
    use super::super::init_test_simulation;
    use crate::map::road_edit::{
        preview_road_edit, road_edit_stamp, RoadEditPreview, RoadEditRequest, RoadUpgrade,
        RoadUpgradePreview,
    };
    use crate::map::{LaneKind, LanePatternBuilder, MapProject, RoadID, RoadSide, RoadSides};
    use crate::transportation::{spawn_parked_vehicle, VehicleKind, VehicleState};
    use crate::world_command::{CommandOutcomes, PrepareBudget, WorldCommand};
    use crate::Simulation;
    use common::saveload::{Bincode, Encoder};
    use geom::vec3;

    pub(super) fn fixture() -> (Simulation, RoadID) {
        init_test_simulation();
        let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
        sim.apply_commands([&WorldCommand::MapMakeConnection {
            from: MapProject::ground(vec3(100.0, 200.0, 0.0)),
            to: MapProject::ground(vec3(500.0, 200.0, 0.0)),
            inter: None,
            pat: LanePatternBuilder::new().build(),
        }]);
        let road = sim.map().roads().keys().next().expect("the new road");
        (sim, road)
    }

    pub(super) fn preview(
        sim: &Simulation,
        road: RoadID,
        builder: LanePatternBuilder,
    ) -> Result<(WorldCommand, RoadUpgradePreview), crate::world_command::Rejection> {
        let mut budget = PrepareBudget::for_preview(4_194_304);
        let expected = road_edit_stamp(sim, road, &mut budget).unwrap();
        let change = RoadUpgrade::Replace(builder.build());
        let request = RoadEditRequest::Upgrade {
            road,
            expected,
            change: change.clone(),
        };
        let RoadEditPreview::Upgrade(preview) = preview_road_edit(sim, &request, &mut budget)?
        else {
            unreachable!()
        };
        let command = WorldCommand::MapUpgradeRoad {
            road,
            expected,
            change,
            quote: preview.quote,
        };
        Ok((command, preview))
    }

    pub(super) fn kinds(sim: &Simulation, road: RoadID) -> [Vec<LaneKind>; 2] {
        let map = sim.map();
        let [forward, backward] = map.roads()[road].directed_lanes();
        [forward, backward].map(|side| side.iter().map(|&(_, kind)| kind).collect())
    }

    #[test]
    fn parking_off_both_sides_narrows_the_road_and_keeps_parked_cars() {
        let (mut sim, road) = fixture();
        let width = sim.map().roads()[road].width;
        let car = {
            let near = sim.map().roads()[road].points().point_along(150.0);
            spawn_parked_vehicle(&mut sim, VehicleKind::Car, near).unwrap()
        };
        let (command, preview) =
            preview(&sim, road, LanePatternBuilder::new().parking(false)).unwrap();
        assert!(preview.projected_topology.is_none());
        sim.apply_commands([&command]);
        let outcomes = sim.read::<CommandOutcomes>();
        assert_eq!(outcomes.accepted, [0], "{:?}", outcomes.road_edit(0));
        drop(outcomes);

        let map = sim.map();
        let road_ref = &map.roads()[road];
        assert_eq!(road_ref.width, width - 2.0 * LaneKind::Parking.width());
        assert_eq!(road_ref.width, LanePatternBuilder::new().parking(false).build().width());
        assert_eq!(
            road_ref.pattern(map.lanes()).lanes_forward.iter().map(|l| l.0).collect::<Vec<_>>(),
            [LaneKind::Driving, LaneKind::Walking]
        );
        assert_eq!(preview.deck.as_slice(), road_ref.interfaced_points().as_slice());
        assert!(map.parking.spots.iter().all(|(_, spot)| map.lanes().contains_key(spot.parent)));
        drop(map);

        // The car is re-anchored or released, never deleted.
        let mut schedule = Simulation::schedule();
        for _ in 0..5 {
            sim.tick(&mut schedule, []);
        }
        let vehicle = sim.world().vehicles.get(car).expect("car survives");
        match &vehicle.vehicle.state {
            VehicleState::Parked(spot) => assert!(spot.exists(&sim.map().parking)),
            VehicleState::Driving => assert!(vehicle.collider.is_some()),
            other => panic!("unexpected state {:?}", other),
        }
        let loaded: Simulation = Bincode::decode(&Bincode::encode(&sim).unwrap()).unwrap();
        assert_eq!(kinds(&loaded, road), kinds(&sim, road));
    }

    #[test]
    fn options_apply_per_side() {
        let (mut sim, road) = fixture();
        let builder = LanePatternBuilder::new()
            .parking_sides(RoadSides::Left)
            .sidewalk_sides(RoadSides::Right);
        let (command, _) = preview(&sim, road, builder).unwrap();
        sim.apply_commands([&command]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        use LaneKind::*;
        assert_eq!(
            kinds(&sim, road),
            [vec![Driving, Walking], vec![Driving, Parking]]
        );
        let map = sim.map();
        let road_ref = &map.roads()[road];
        assert!(road_ref.sidewalk_on(RoadSide::Right).is_some());
        assert!(road_ref.sidewalk_on(RoadSide::Left).is_none());
        assert!(road_ref.parking_on(RoadSide::Left).is_some());
        assert!(road_ref.parking_on(RoadSide::Right).is_none());
        // Both junctions were rebuilt for the new carriageway.
        for joint in [road_ref.src, road_ref.dst] {
            assert!(map.get(joint).unwrap().turns().next().is_some());
        }
    }
}

mod road_options_in_play {
    use super::road_options::{fixture, kinds, preview};
    use crate::map::{LaneKind, LanePatternBuilder, LandMode, MapProject, RoadSides};
    use crate::transportation::{spawn_driving_vehicle, VehicleKind};
    use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};
    use crate::{MapPreset, NewGameOptions, Replay, Simulation};
    use geom::{vec3, Transform};

    fn tiled() -> (Simulation, crate::map::RoadID) {
        super::super::init_test_simulation();
        let mut sim = Simulation::new_game_with_replay(&NewGameOptions {
            land_mode: LandMode::Tiled,
            preset: MapPreset::Flat,
            terrain_chunks: 16,
            ..NewGameOptions::default()
        })
        .unwrap();
        sim.apply_commands([&WorldCommand::MapMakeMultipleConnections(
            vec![
                MapProject::ground(vec3(4200., 3700., 0.)),
                MapProject::ground(vec3(4500., 3700., 0.)),
            ],
            vec![(0, 1, None, LanePatternBuilder::default().build())],
        )]);
        let road = {
            let outcomes = sim.read::<CommandOutcomes>();
            assert_eq!(outcomes.accepted, [0], "{:?}", outcomes.last);
            outcomes.connection_batch(0).unwrap().links[0]
                .as_ref()
                .unwrap()[0]
        };
        (sim, road)
    }

    #[test]
    fn options_replay_deterministically_on_owned_land() {
        let (mut sim, road) = tiled();
        let lots_before = sim.map().road_lots(road).count();
        assert!(lots_before > 0);
        let (command, _) = preview(&sim, road, LanePatternBuilder::new().parking(false)).unwrap();
        sim.apply_commands([&command]);
        assert_eq!(
            sim.read::<CommandOutcomes>().accepted,
            [0],
            "{:?}",
            sim.read::<CommandOutcomes>().last
        );
        {
            let map = sim.map();
            // Lots are laid out again against the narrower road.
            let width = map.roads()[road].width;
            let lots: Vec<_> = map.road_lots(road).collect();
            assert!(!lots.is_empty());
            for lot in lots {
                let shape = &map.lots()[lot].shape;
                let distance = map.roads()[road].points().project_dist2(shape.center().z(0.3)).sqrt();
                assert!(distance < width * 0.5 + 1.0 + 40.0, "{distance}");
            }
        }
        let replay = sim.read::<Replay>().clone();
        let (mut replayed, mut loader) = Simulation::try_from_replay(replay).unwrap();
        assert!(loader.advance_tick(&mut replayed, &mut Simulation::schedule()));
        assert_eq!(sim.hashes(), replayed.hashes());
    }

    #[test]
    fn sidewalks_drop_their_frontage_and_come_back() {
        let (mut sim, road) = tiled();
        let (command, _) = preview(
            &sim,
            road,
            LanePatternBuilder::new().sidewalk_sides(RoadSides::Right),
        )
        .unwrap();
        sim.apply_commands([&command]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        {
            let map = sim.map();
            let r = &map.roads()[road];
            let right_side = |lot: &crate::map::Lot| {
                let nearest = r.points().project(lot.shape.center().z(0.3)).xy();
                let tangent = r.points().first_dir().unwrap().xy();
                tangent.perp_dot(lot.shape.center() - nearest) < 0.0
            };
            assert!(map.road_lots(road).all(|id| right_side(&map.lots()[id])));
        }
        let (command, _) = preview(&sim, road, LanePatternBuilder::new()).unwrap();
        sim.apply_commands([&command]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        use LaneKind::*;
        assert_eq!(
            kinds(&sim, road),
            [vec![Driving, Parking, Walking], vec![Driving, Parking, Walking]]
        );
    }

    #[test]
    fn traffic_on_the_road_blocks_the_edit() {
        let (mut sim, road) = fixture();
        let (pos, dir) = {
            let map = sim.map();
            let lane = map.roads()[road]
                .lanes_iter()
                .find(|&(_, kind)| kind == LaneKind::Driving)
                .unwrap()
                .0;
            map.lanes()[lane].points.point_dir_along(60.0)
        };
        spawn_driving_vehicle(&mut sim, VehicleKind::Car, Transform::new_dir(pos, dir)).unwrap();
        assert_eq!(
            preview(&sim, road, LanePatternBuilder::new().parking(false)).err(),
            Some(Rejection::BusyConflict)
        );
    }
}

mod road_options_with_buildings {
    use super::road_options::preview;
    use crate::map::{LanePatternBuilder, Map, RoadID};
    use crate::map_dynamic::BuildingInfos;
    use crate::world_command::{CommandOutcomes, Rejection};
    use crate::Simulation;
    use geom::{BoldLine, Intersect};

    fn with_house() -> (Simulation, RoadID, crate::map::BuildingID) {
        let (sim, road) = {
            let (sim, road) = super::road_options::fixture();
            (sim, road)
        };
        let lot = sim.map().road_lots(road).next().expect("a lot");
        let house = sim.map_mut().build_house(lot).unwrap();
        sim.write::<BuildingInfos>().insert(house);
        (sim, road, house)
    }

    fn overlaps(map: &Map, road: RoadID, house: crate::map::BuildingID) -> bool {
        let road = &map.roads()[road];
        map.buildings()[house]
            .obb
            .intersects(&BoldLine::new(road.points().flatten(), road.width * 0.5))
    }

    #[test]
    fn a_built_house_keeps_its_road_when_the_road_narrows() {
        let (mut sim, road, house) = with_house();
        let (command, _) = preview(&sim, road, LanePatternBuilder::new().parking(false)).unwrap();
        sim.apply_commands([&command]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        let map = sim.map();
        assert_eq!(map.buildings()[house].connected_road, Some(road));
        assert!(map.roads()[road].connected_buildings.contains(&house));
        assert!(!overlaps(&map, road, house));
    }

    #[test]
    fn widening_never_takes_ground_from_a_building() {
        let (mut sim, road, house) = with_house();
        let narrow = LanePatternBuilder::new().parking(false).sidewalks(false);
        let (command, _) = preview(&sim, road, narrow).unwrap();
        sim.apply_commands([&command]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        // Everything the house could be hit by on one side: parking and sidewalks back.
        let wide = LanePatternBuilder::new();
        match preview(&sim, road, wide) {
            Ok((command, _)) => {
                sim.apply_commands([&command]);
                assert!(!overlaps(&sim.map(), road, house));
            }
            Err(reason) => assert_eq!(reason, Rejection::BuildingOverlap),
        }
    }
}
