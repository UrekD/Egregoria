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
        assert_eq!(
            road_ref.width,
            LanePatternBuilder::new().parking(false).build().width()
        );
        assert_eq!(
            road_ref
                .pattern(map.lanes())
                .lanes_forward
                .iter()
                .map(|l| l.0)
                .collect::<Vec<_>>(),
            [LaneKind::Driving, LaneKind::Walking]
        );
        assert_eq!(
            preview.deck.as_slice(),
            road_ref.interfaced_points().as_slice()
        );
        assert!(map
            .parking
            .spots
            .iter()
            .all(|(_, spot)| map.lanes().contains_key(spot.parent)));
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

    /// The offsets a pattern reports are where the committed lanes lie, along the road's left.
    #[test]
    fn lane_offsets_match_the_lanes_that_get_built() {
        let (mut sim, road) = fixture();
        let builder = LanePatternBuilder::new()
            .parking_sides(RoadSides::Left)
            .sidewalk_sides(RoadSides::Right);
        let (command, _) = preview(&sim, road, builder).unwrap();
        sim.apply_commands([&command]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        let map = sim.map();
        let road = &map.roads()[road];
        let pattern = road.pattern(map.lanes());
        // The fixture road is straight, so the same side of it holds all along.
        let (_, along) = road.interfaced_points().point_dir_along(150.0);
        let left = -along.xy().normalize().perpendicular();
        let offsets: Vec<_> = pattern.lane_offsets().collect();
        assert_eq!(offsets.len(), road.lanes_iter().count());
        for ((kind, offset), (lane, lane_kind)) in offsets.into_iter().zip(road.lanes_iter()) {
            assert_eq!(kind, lane_kind);
            let middle = map.lanes()[lane].points.point_along(150.0);
            let measured = (middle - road.interfaced_points().project(middle))
                .xy()
                .dot(left);
            assert!(
                (measured - offset).abs() < 0.01,
                "{kind:?}: {measured} against {offset}"
            );
        }
        // The right-hand sidewalk is the first lane, on the right of travel: a negative offset.
        let (kind, offset) = pattern.lane_offsets().next().unwrap();
        assert_eq!(kind, LaneKind::Walking);
        assert!(offset < 0.0);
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
    use crate::map::{LandMode, LaneKind, LanePatternBuilder, MapProject, RoadSides};
    use crate::transportation::{spawn_driving_vehicle, VehicleKind};
    use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};
    use crate::{MapPreset, NewGameOptions, Replay, Simulation};
    use geom::{vec3, Transform};

    pub(super) fn tiled() -> (Simulation, crate::map::RoadID) {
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
                let distance = map.roads()[road]
                    .points()
                    .project_dist2(shape.center().z(0.3))
                    .sqrt();
                assert!(distance < width * 0.5 + 1.0 + 40.0, "{distance}");
            }
        }
        let replay = sim.read::<Replay>().clone();
        let (mut replayed, mut loader) = Simulation::try_from_replay(replay).unwrap();
        assert!(loader.advance_tick(&mut replayed, &mut Simulation::schedule()));
        assert_eq!(sim.hashes(), replayed.hashes());
    }

    /// Laying frontage out again on owned land is paid for when the edit is prepared.
    #[test]
    fn a_curb_edit_on_owned_land_reserves_its_frontage_work() {
        use crate::map::road_edit::{prepare_upgrade, road_edit_stamp, RoadUpgrade};
        use crate::world_command::PrepareBudget;

        let work = |sim: &Simulation, road, builder: LanePatternBuilder| {
            let mut budget = PrepareBudget::for_preview(4_194_304);
            let expected = road_edit_stamp(sim, road, &mut budget).unwrap();
            prepare_upgrade(
                sim,
                road,
                expected,
                &RoadUpgrade::Replace(builder.build()),
                &mut budget,
            )
            .unwrap()
            .curb_frontage_work()
        };
        let (sim, road) = tiled();
        let reserved = work(&sim, road, LanePatternBuilder::new().parking(false));
        assert!(reserved.is_some_and(|work| work > 0), "{reserved:?}");
        // With no sidewalk left there is no frontage to lay out.
        let none = work(&sim, road, LanePatternBuilder::new().sidewalks(false));
        assert_eq!(none, Some(0));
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
            [
                vec![Driving, Parking, Walking],
                vec![Driving, Parking, Walking]
            ]
        );
    }

    /// A walker whose route runs along a sidewalk the edit keeps but moves.
    #[test]
    fn a_walker_routed_along_a_retained_sidewalk_blocks_the_edit() {
        use crate::map::{PathKind, RoadID};
        use crate::map_dynamic::Itinerary;
        use crate::transportation::{put_pedestrian_in_transport_grid, Location, TransportGrid};
        use prototypes::Tick;

        let (mut sim, road): (Simulation, RoadID) = fixture();
        let house = {
            let lot = sim.map().lots().keys().next().unwrap();
            let house = sim.map_mut().build_house(lot).unwrap();
            sim.write::<crate::map_dynamic::BuildingInfos>()
                .insert(house);
            crate::souls::residence::on_house_built(&sim, house);
            house
        };
        let (start, destination) = {
            let map = sim.map();
            let lane = map.roads()[road]
                .lanes_iter()
                .find(|&(_, kind)| kind == LaneKind::Walking)
                .unwrap()
                .0;
            let points = &map.lanes()[lane].points;
            (points.point_along(80.0), points.point_along(160.0))
        };
        let walk = Itinerary::route(
            Tick(0),
            start,
            destination,
            &sim.map(),
            PathKind::Pedestrian,
        )
        .expect("a walking route along the sidewalk");
        let walker = crate::souls::human::spawn_human(&mut sim, house).unwrap();
        let collider = put_pedestrian_in_transport_grid(&mut sim.write::<TransportGrid>(), start);
        sim.world.edit_human(walker, |human| {
            human.location = Location::Outside;
            human.trans.pos = start;
            human.it = walk;
            human.collider = Some(collider);
        });
        // Dropping the parking moves the sidewalks, which stay.
        assert_eq!(
            preview(&sim, road, LanePatternBuilder::new().parking(false)).err(),
            Some(Rejection::BusyConflict)
        );
    }

    /// A car on its way to a bay the edit leaves in place but lays out again.
    #[test]
    fn a_car_heading_for_a_retained_bay_does_not_block_the_edit() {
        use crate::map::RoadSide;
        use crate::map_dynamic::ParkingManagement;
        use crate::transportation::VehicleKind;

        let (mut sim, road) = fixture();
        // Sidewalks on the right only; the edit to come moves the left bays by a sidewalk's width.
        let (command, _) = preview(
            &sim,
            road,
            LanePatternBuilder::new().sidewalk_sides(RoadSides::Right),
        )
        .unwrap();
        sim.apply_commands([&command]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        let to_left = LanePatternBuilder::new().sidewalk_sides(RoadSides::Left);
        assert!(preview(&sim, road, to_left).is_ok());

        let (spot, bay) = {
            let map = sim.map();
            let spot = sim
                .write::<ParkingManagement>()
                .reserve_near(vec3(300.0, 206.0, 0.0), &map)
                .unwrap();
            let lane = map.roads()[road].parking_on(RoadSide::Left).unwrap();
            assert_eq!(spot.get(&map.parking).unwrap().parent, lane);
            let bay = spot.get(&map.parking).unwrap().trans;
            (spot, bay)
        };
        // Far from the road: only the booked bay ties the car to it.
        let car = spawn_driving_vehicle(
            &mut sim,
            VehicleKind::Car,
            Transform::new_dir(vec3(150.0, 120.0, 0.0), vec3(1.0, 0.0, 0.0)),
        )
        .unwrap();
        sim.world.vehicles[car].begin_parking(
            car,
            bay,
            spot,
            &mut sim.resources.write::<ParkingManagement>(),
        );
        let (command, _) = preview(&sim, road, to_left).unwrap();
        sim.apply_commands([&command]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        assert!(sim.world().vehicles.contains_key(car));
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

mod road_options_beside_roads {
    use super::road_options::{fixture, preview};
    use crate::map::{
        LanePatternBuilder, MapProject, ProjectFilter, ProjectKind, RoadID, RoadSides,
    };
    use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};
    use crate::Simulation;
    use geom::{vec2, vec3};

    fn narrow() -> LanePatternBuilder {
        LanePatternBuilder::new().parking(false).sidewalks(false)
    }

    /// A narrow road, and a narrow road from its end that swings away and comes back beside it.
    fn road_and_a_loop_back() -> (Simulation, RoadID) {
        super::super::init_test_simulation();
        let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
        sim.apply_commands([&WorldCommand::MapMakeConnection {
            from: MapProject::ground(vec3(100.0, 200.0, 0.0)),
            to: MapProject::ground(vec3(300.0, 200.0, 0.0)),
            inter: None,
            pat: narrow().build(),
        }]);
        let road = sim.map().roads().keys().next().unwrap();
        let end = sim.map().roads()[road].dst;
        let from = MapProject {
            pos: sim.map().get(end).unwrap().pos,
            kind: ProjectKind::Intersection(end),
        };
        sim.apply_commands([&WorldCommand::MapMakeConnection {
            from,
            to: MapProject::ground(vec3(184.0, 213.0, 0.0)),
            inter: Some(vec2(318.0, 223.0)),
            pat: narrow().build(),
        }]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        assert!(sim.map().get(road).is_some());
        (sim, road)
    }

    /// The road that meets this one at a junction is not exempt from a widening beyond it.
    #[test]
    fn widening_into_a_road_that_loops_back_is_refused() {
        let (sim, road) = road_and_a_loop_back();
        assert_eq!(
            preview(&sim, road, LanePatternBuilder::new()).err(),
            Some(Rejection::RoadOverlap)
        );
    }

    #[test]
    fn a_widening_that_stays_clear_of_the_loop_is_accepted() {
        let (sim, road) = road_and_a_loop_back();
        let one_lane = LanePatternBuilder::new()
            .sidewalks(false)
            .parking_sides(RoadSides::Right);
        assert!(preview(&sim, road, one_lane).is_ok());
    }

    /// Next to a junction two roads overlap by construction, and widening one is no exception.
    #[test]
    fn widening_a_road_at_its_junction_is_not_an_overlap() {
        let (mut sim, _) = fixture();
        let onto = sim
            .map()
            .project(vec3(300.0, 200.0, 0.0), 2.0, ProjectFilter::ROAD);
        sim.apply_commands([&WorldCommand::MapMakeConnection {
            from: MapProject::ground(vec3(300.0, 20.0, 0.0)),
            to: onto,
            inter: None,
            pat: narrow().build(),
        }]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        let stem = {
            let map = sim.map();
            map.roads()
                .values()
                .find(|road| road.points().first().y < 100.0 || road.points().last().y < 100.0)
                .expect("the stem")
                .id
        };
        assert!(preview(&sim, stem, LanePatternBuilder::new()).is_ok());
    }
}

mod crossings {
    use super::road_options::fixture;
    use crate::map::{
        PathKind, Pathfinder, RoadID, Traversable, TraverseDirection, TraverseKind, TurnKind,
    };
    use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};
    use crate::Simulation;
    use common::saveload::{Bincode, Encoder};
    use prototypes::Tick;

    pub(super) fn path(sim: &Simulation, from: (i32, i32), to: (i32, i32)) -> WorldCommand {
        let map = sim.map();
        WorldCommand::MapMakeWalkingPath {
            from: map.pick_path_ground(from.0, from.1).unwrap(),
            to: map.pick_path_ground(to.0, to.1).unwrap(),
            control: None,
        }
    }

    /// The paths of the crossing and the junction they meet the road at.
    pub(super) fn crossing_paths(sim: &Simulation) -> Vec<RoadID> {
        sim.map()
            .roads()
            .values()
            .filter(|road| road.is_walking_path())
            .map(|road| road.id)
            .collect()
    }

    #[test]
    fn a_footpath_across_a_road_builds_a_crosswalk_junction() {
        let (mut sim, road) = fixture();
        let command = path(&sim, (30_000, 17_000), (30_000, 23_000));
        let preview = command.preview(&sim).expect("a crossing previews");
        assert!(preview.cost > prototypes::Money::ZERO);
        sim.apply_commands([&command]);
        {
            let outcomes = sim.read::<CommandOutcomes>();
            assert_eq!(outcomes.accepted, [0], "{:?}", outcomes.last);
        }
        let map = sim.map();
        assert!(map.get(road).is_none(), "the carriageway is split");
        let paths = crossing_paths(&sim);
        assert_eq!(paths.len(), 2);
        let junction = {
            let joints: Vec<_> = map.roads()[paths[0]]
                .src
                .eq(&map.roads()[paths[1]].src)
                .then_some(map.roads()[paths[0]].src)
                .into_iter()
                .chain([map.roads()[paths[0]].dst, map.roads()[paths[0]].src])
                .filter(|&joint| {
                    map.roads()[paths[1]].src == joint || map.roads()[paths[1]].dst == joint
                })
                .collect();
            assert_eq!(joints.len(), 1);
            joints[0]
        };
        let joint = map.get(junction).unwrap();
        assert_eq!(joint.roads.len(), 4);
        assert_eq!(
            joint
                .turns()
                .filter(|turn| turn.kind == TurnKind::Crosswalk)
                .count(),
            2
        );
        // Walkers get from one footpath to the other, and cars still drive straight through.
        let lane_of = |path: RoadID| map.roads()[path].lanes_iter().next().unwrap().0;
        let (a, b) = (lane_of(paths[0]), lane_of(paths[1]));
        let walk = |from, to| {
            PathKind::Pedestrian.path(
                &map,
                Tick(0),
                Traversable::new(TraverseKind::Lane(from), TraverseDirection::Backward),
                to,
            )
        };
        assert!(walk(a, b).is_some() && walk(b, a).is_some());
        assert_eq!(
            joint
                .turns()
                .filter(|turn| turn.kind == TurnKind::Driving)
                .count(),
            2
        );
        drop(map);

        let loaded: Simulation = Bincode::decode(&Bincode::encode(&sim).unwrap()).unwrap();
        assert_eq!(crossing_paths(&loaded).len(), 2);
    }

    #[test]
    fn the_roads_beside_a_crossing_keep_their_lanes_until_the_footpath_goes() {
        let (mut sim, _) = fixture();
        let command = path(&sim, (30_000, 17_000), (30_000, 23_000));
        sim.apply_commands([&command]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        let half = sim
            .map()
            .roads()
            .values()
            .find(|road| !road.is_walking_path())
            .unwrap()
            .id;
        assert_eq!(
            super::road_options::preview(
                &sim,
                half,
                crate::map::LanePatternBuilder::new().parking(false)
            )
            .err(),
            Some(Rejection::FootpathAttached)
        );
    }

    fn second_road(sim: &mut Simulation, y: f32) {
        sim.apply_commands([&WorldCommand::MapMakeConnection {
            from: crate::map::MapProject::ground(geom::vec3(100.0, y, 0.0)),
            to: crate::map::MapProject::ground(geom::vec3(500.0, y, 0.0)),
            inter: None,
            pat: crate::map::LanePatternBuilder::new().build(),
        }]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
    }

    #[test]
    fn a_footpath_across_a_dual_carriageway_crosses_both_roads() {
        let (mut sim, _) = fixture();
        second_road(&mut sim, 250.0);
        let command = path(&sim, (30_000, 17_000), (30_000, 28_000));
        assert!(
            command.preview(&sim).is_ok(),
            "{:?}",
            command.preview(&sim).err()
        );
        sim.apply_commands([&command]);
        assert_eq!(
            sim.read::<CommandOutcomes>().accepted,
            [0],
            "{:?}",
            sim.read::<CommandOutcomes>().last
        );
        let paths = crossing_paths(&sim);
        assert_eq!(paths.len(), 3, "a stretch before, between and after");
        let map = sim.map();
        // Both carriageways are split.
        assert_eq!(
            map.roads()
                .values()
                .filter(|r| !r.is_walking_path())
                .count(),
            4
        );
        // Walkers get from the first stretch to the last, over both crosswalks.
        let lane_of = |path: RoadID| map.roads()[path].lanes_iter().next().unwrap().0;
        let ends: Vec<_> = paths
            .iter()
            .map(|&path| {
                let points = &map.lanes()[lane_of(path)].points;
                (path, points.first().y.min(points.last().y))
            })
            .collect();
        let first = ends.iter().min_by(|a, b| a.1.total_cmp(&b.1)).unwrap().0;
        let last = ends.iter().max_by(|a, b| a.1.total_cmp(&b.1)).unwrap().0;
        let walk = |from, to| {
            PathKind::Pedestrian.path(
                &map,
                Tick(0),
                Traversable::new(TraverseKind::Lane(from), TraverseDirection::Backward),
                to,
            )
        };
        assert!(walk(lane_of(first), lane_of(last)).is_some());
        assert!(walk(lane_of(last), lane_of(first)).is_some());
    }

    #[test]
    fn a_footpath_over_more_roads_than_it_may_cross_is_refused() {
        let (mut sim, _) = fixture();
        for y in [250.0, 300.0, 350.0] {
            second_road(&mut sim, y);
        }
        let command = path(&sim, (30_000, 17_000), (30_000, 38_000));
        assert!(matches!(
            command.preview(&sim),
            Err(Rejection::WaterConnection(
                crate::map::ConnectionError::PathOverlapsRoad
            ))
        ));
    }

    #[test]
    fn a_footpath_along_a_road_is_still_refused() {
        let (sim, _) = fixture();
        // Runs beside the carriageway, inside its sidewalk.
        let command = path(&sim, (20_000, 20_800), (40_000, 20_800));
        assert!(command.preview(&sim).is_err());
    }
}

mod crossing_traffic {
    use super::crossings::{crossing_paths, path};
    use super::road_options::fixture;
    use crate::map::{LaneKind, PathKind, TraverseKind, TurnKind};
    use crate::map_dynamic::Itinerary;
    use crate::transportation::{
        put_pedestrian_in_transport_grid, spawn_driving_vehicle, Location, TransportGrid,
        VehicleKind,
    };
    use crate::world_command::CommandOutcomes;
    use crate::Simulation;
    use geom::{Segment3, Transform};
    use prototypes::Tick;

    #[test]
    fn cars_and_walkers_share_the_crossing() {
        let (mut sim, _) = fixture();
        let house = {
            let lot = sim.map().lots().keys().next().unwrap();
            let house = sim.map_mut().build_house(lot).unwrap();
            sim.write::<crate::map_dynamic::BuildingInfos>()
                .insert(house);
            crate::souls::residence::on_house_built(&sim, house);
            house
        };
        let command = path(&sim, (30_000, 17_000), (30_000, 23_000));
        sim.apply_commands([&command]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        let paths = crossing_paths(&sim);
        let (walk, start, destination, drive, car_pose) = {
            let map = sim.map();
            // Walk from a few metres short of the road on one side to the other side's far end.
            let end = |road: crate::map::RoadID, near: bool| {
                let lane = &map.lanes()[map.roads()[road].lanes_iter().next().unwrap().0];
                let (a, b) = (lane.points.first(), lane.points.last());
                let towards = (a.y - 200.0).abs() < (b.y - 200.0).abs();
                if near == towards {
                    a
                } else {
                    b
                }
            };
            let start = {
                let lane = &map.lanes()[map.roads()[paths[0]].lanes_iter().next().unwrap().0];
                let at_road = end(paths[0], true) == lane.points.first();
                let along = if at_road {
                    6.0
                } else {
                    lane.points.length() - 6.0
                };
                lane.points.point_along(along)
            };
            let destination = end(paths[1], false);
            let walk = Itinerary::route(Tick(0), start, destination, &map, PathKind::Pedestrian)
                .expect("a walking route across the road");
            assert!(walk
                .get_route()
                .unwrap()
                .reversed_route
                .iter()
                .any(|step| matches!(
                    step.kind,
                    TraverseKind::Turn(turn) if map
                        .get(turn.parent)
                        .and_then(|joint| joint.find_turn(turn))
                        .is_some_and(|turn| turn.kind == TurnKind::Crosswalk)
                )));
            // Drive east along the road, through the crossing junction.
            let eastbound = |west: bool| {
                map.lanes()
                    .values()
                    .filter(|lane| lane.kind == LaneKind::Driving)
                    .filter(|lane| lane.points.last().x > lane.points.first().x)
                    .filter(|lane| (lane.points.first().x < 250.0) == west)
                    .min_by_key(|lane| lane.id)
                    .unwrap()
                    .id
            };
            let (from, to) = (eastbound(true), eastbound(false));
            let (pos, dir) = map.lanes()[from]
                .points
                .point_dir_along(map.lanes()[from].points.length() - 120.0);
            let length = map.lanes()[to].points.length();
            (
                walk,
                start,
                destination,
                (from, to, length - 5.0),
                Transform::new_dir(pos, dir),
            )
        };
        let walker = crate::souls::human::spawn_human(&mut sim, house).unwrap();
        let collider = put_pedestrian_in_transport_grid(&mut sim.write::<TransportGrid>(), start);
        sim.world.edit_human(walker, |human| {
            human.location = Location::Outside;
            human.trans.pos = start;
            human.it = walk;
            human.collider = Some(collider);
        });
        let car = spawn_driving_vehicle(&mut sim, VehicleKind::Car, car_pose).unwrap();
        let route = Itinerary::route_between_lanes(
            Tick(0),
            &sim.map(),
            (drive.0, sim.map().lanes()[drive.0].points.length() - 120.0),
            (drive.1, drive.2),
        )
        .expect("a route through the crossing");
        sim.world.vehicles[car].it = route;

        // Only the movement systems run: the walker keeps the route it was given.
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
        let (mut closest, mut arrived) = (f32::INFINITY, false);
        for _ in 0..4_000 {
            sim.tick(&mut schedule, []);
            let vehicle = &sim.world.vehicles[car];
            let walking = sim.world.humans[walker].trans.pos;
            let body = vehicle.trans.dir * (VehicleKind::Car.width() * 0.5 - 1.0);
            let footprint = Segment3::new(vehicle.trans.pos - body, vehicle.trans.pos + body);
            closest = closest.min(footprint.project(walking).distance(walking));
            if walking.is_close(destination, 0.5) {
                arrived = true;
                break;
            }
        }
        assert!(arrived, "the walker never crossed");
        assert!(closest >= 0.8, "a car ran through the walker: {closest}");
    }
}

mod crossing_limits {
    use super::crossings::{crossing_paths, path};
    use super::road_options::{fixture, preview};
    use crate::map::{ConnectionError, LanePatternBuilder, RoadSides};
    use crate::transportation::{spawn_driving_vehicle, VehicleKind};
    use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};
    use geom::Transform;

    #[test]
    fn shallow_crossings_are_refused() {
        let (sim, _) = fixture();
        let command = path(&sim, (28_000, 18_500), (32_000, 21_500));
        assert!(command.preview(&sim).is_err());
    }

    #[test]
    fn a_crossing_near_a_junction_is_refused() {
        let (sim, _) = fixture();
        let command = path(&sim, (11_800, 17_000), (11_800, 23_000));
        assert!(command.preview(&sim).is_err());
    }

    #[test]
    fn a_road_without_both_sidewalks_cannot_be_crossed() {
        let (mut sim, road) = fixture();
        let (upgrade, _) = preview(
            &sim,
            road,
            LanePatternBuilder::new().sidewalk_sides(RoadSides::Right),
        )
        .unwrap();
        sim.apply_commands([&upgrade]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        let command = path(&sim, (30_000, 17_000), (30_000, 23_000));
        assert_eq!(
            command.preview(&sim).err(),
            Some(Rejection::WaterConnection(
                ConnectionError::PathOverlapsRoad
            ))
        );
    }

    /// Crossing detection checks the footpath is on the map before it samples anything, and pays
    /// for the work it does.
    #[test]
    fn crossing_detection_validates_first_and_is_paid_for() {
        let (sim, _) = fixture();
        let map = sim.map();
        let from = map.pick_path_ground(30_000, 17_000).unwrap();
        let to = map.pick_path_ground(30_000, 23_000).unwrap();
        // A control point far off the map is refused outright, however little there is to spend.
        let off_map = Some([i32::MAX / 4, 0]);
        let result = map.path_crossings(from, to, off_map, &mut 0);
        assert_eq!(result.err(), Some(ConnectionError::OutOfBounds));
        // On the map, the samples have to be paid for.
        let result = map.path_crossings(from, to, None, &mut 0);
        assert_eq!(result.err(), Some(ConnectionError::WorkLimit));
        let mut remaining = 1_000_000;
        let crossings = map
            .path_crossings(from, to, None, &mut remaining)
            .unwrap()
            .expect("the footpath crosses the road");
        assert!(remaining < 1_000_000);
        assert_eq!(crossings.roads.len(), 1);
        assert_eq!(crossings.legs.len(), 2);
    }

    /// A footpath may join the remaining curb of a road that has a sidewalk on one side only.
    #[test]
    fn a_footpath_joins_the_remaining_curb_of_a_one_sidewalk_road() {
        use crate::map::{
            PathKind, Pathfinder, RoadSide, Traversable, TraverseDirection, TraverseKind,
        };
        use prototypes::Tick;

        let (mut sim, road) = fixture();
        let (upgrade, _) = preview(
            &sim,
            road,
            LanePatternBuilder::new().sidewalk_sides(RoadSides::Right),
        )
        .unwrap();
        sim.apply_commands([&upgrade]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        let command = {
            let map = sim.map();
            let curb = map
                .pick_path_sidewalk(road, RoadSide::Right, 20_000)
                .expect("the remaining curb is pickable");
            let lane = map.roads()[road].sidewalk_on(RoadSide::Right).unwrap();
            let at = map.lanes()[lane].points.point_along(200.0);
            let away = if at.y < 200.0 { -25.0 } else { 25.0 };
            WorldCommand::MapMakeWalkingPath {
                from: map
                    .pick_path_ground((at.x * 100.0) as i32, ((at.y + away) * 100.0) as i32)
                    .unwrap(),
                to: curb,
                control: None,
            }
        };
        assert!(
            command.preview(&sim).is_ok(),
            "{:?}",
            command.preview(&sim).err()
        );
        sim.apply_commands([&command]);
        assert_eq!(
            sim.read::<CommandOutcomes>().accepted,
            [0],
            "{:?}",
            sim.read::<CommandOutcomes>().last
        );
        // The carriageway is split in two, each half keeps its sidewalk, and the footpath joins both.
        let map = sim.map();
        let halves: Vec<_> = map
            .roads()
            .values()
            .filter(|road| !road.is_walking_path())
            .collect();
        assert_eq!(halves.len(), 2);
        assert!(halves
            .iter()
            .all(|road| road.sidewalk_on(RoadSide::Right).is_some()
                && road.sidewalk_on(RoadSide::Left).is_none()));
        let footpath = map
            .roads()
            .values()
            .find(|road| road.is_walking_path())
            .unwrap();
        let lane_of = |road: &crate::map::Road| road.lanes_iter().next().unwrap().0;
        for half in halves {
            let sidewalk = half.sidewalk_on(RoadSide::Right).unwrap();
            let walk = |from, to| {
                PathKind::Pedestrian.path(
                    &map,
                    Tick(0),
                    Traversable::new(TraverseKind::Lane(from), TraverseDirection::Backward),
                    to,
                )
            };
            assert!(walk(lane_of(footpath), sidewalk).is_some());
            assert!(walk(sidewalk, lane_of(footpath)).is_some());
        }
    }

    #[test]
    fn footpath_places_a_crossing_with_live_traffic() {
        let (mut sim, road) = fixture();
        let (pos, dir) = {
            let map = sim.map();
            let lane = map.roads()[road]
                .lanes_iter()
                .find(|&(_, kind)| kind == crate::map::LaneKind::Driving)
                .unwrap()
                .0;
            map.lanes()[lane].points.point_dir_along(60.0)
        };
        let car = spawn_driving_vehicle(&mut sim, VehicleKind::Car, Transform::new_dir(pos, dir))
            .unwrap();
        let route = {
            let map = sim.map();
            let lane = map
                .nearest_lane(pos, crate::map::LaneKind::Driving, None)
                .unwrap();
            crate::map_dynamic::Itinerary::route_between_lanes(
                prototypes::Tick(0),
                &map,
                (lane, 60.0),
                (lane, 150.0),
            )
            .unwrap()
        };
        sim.world.vehicles[car].it = route;
        let command = path(&sim, (30_000, 17_000), (30_000, 23_000));
        assert_eq!(command.preview(&sim).err(), None);
        sim.apply_commands([&command]);
        let outcomes = sim.read::<CommandOutcomes>();
        assert_eq!(outcomes.accepted, [0], "{:?}", outcomes.last);
        assert_eq!(crossing_paths(&sim).len(), 2);
        assert!(sim.map().get(road).is_none());
        let actor = &sim.world.vehicles[car];
        assert!(actor.collider.is_some());
        assert!(actor
            .it
            .get_travers()
            .is_none_or(|step| step.raw_points(&sim.map()).is_some()));
    }

    #[test]
    fn footpath_attaches_to_either_hit_surface_at_a_road_end() {
        use crate::map::{PathEndpoint, ProjectKind};

        let (mut sim, road) = fixture();
        let command = {
            let map = sim.map();
            let joint = map.roads()[road].dst;
            let point = map.intersections()[joint].pos;
            let from = map
                .pick_path_attachment(ProjectKind::Intersection(joint), point)
                .expect("pick the dead-end junction");
            assert!(matches!(from, PathEndpoint::Junction { joint: id, .. } if id == joint));
            assert_eq!(
                map.pick_path_attachment(ProjectKind::Road(road), point),
                Some(from)
            );
            WorldCommand::MapMakeWalkingPath {
                from,
                to: map.pick_path_ground(54_000, 20_000).unwrap(),
                control: None,
            }
        };
        assert_eq!(command.preview(&sim).err(), None);
        sim.apply_commands([&command]);
        let outcomes = sim.read::<CommandOutcomes>();
        assert_eq!(outcomes.accepted, [0], "{:?}", outcomes.last);
        let map = sim.map();
        assert_eq!(
            map.roads()[crossing_paths(&sim)[0]].src,
            map.roads()[road].dst
        );
    }
}

mod crossing_on_owned_land {
    use super::crossings::{crossing_paths, path};
    use super::road_options_in_play::tiled;
    use crate::world_command::CommandOutcomes;
    use crate::{Replay, Simulation};
    use common::saveload::{Bincode, Encoder};

    #[test]
    fn crossings_replay_and_reload_identically() {
        let (mut sim, _) = tiled();
        let command = path(&sim, (435_000, 365_000), (435_000, 375_000));
        let preview = command
            .preview(&sim)
            .expect("a crossing previews on owned land");
        sim.apply_commands([&command]);
        {
            let outcomes = sim.read::<CommandOutcomes>();
            assert_eq!(outcomes.accepted, [0], "{:?}", outcomes.last);
        }
        assert_eq!(crossing_paths(&sim).len(), 2);
        let road = preview.road.as_ref().expect("a deck to draw");
        // Both stretches see the same junction outlines; the preview lists each once.
        assert!(!road.junctions.is_empty());
        for (index, outline) in road.junctions.iter().enumerate() {
            assert!(road.junctions[index + 1..]
                .iter()
                .all(|other| other != outline));
        }
        let replay = sim.read::<Replay>().clone();
        let (mut replayed, mut loader) = Simulation::try_from_replay(replay).unwrap();
        assert!(loader.advance_tick(&mut replayed, &mut Simulation::schedule()));
        assert_eq!(sim.hashes(), replayed.hashes());
        let loaded: Simulation = Bincode::decode(&Bincode::encode(&sim).unwrap()).unwrap();
        assert_eq!(crossing_paths(&loaded).len(), 2);
        assert_eq!(loaded.hashes().get("map"), sim.hashes().get("map"));
    }
}

mod crossing_two_roads_on_owned_land {
    use super::crossings::{crossing_paths, path};
    use super::road_options_in_play::tiled;
    use crate::map::{LanePatternBuilder, MapProject};
    use crate::world_command::CommandOutcomes;
    use crate::{Replay, Simulation};
    use common::saveload::{Bincode, Encoder};
    use geom::vec3;

    #[test]
    fn a_dual_carriageway_crossing_replays_and_reloads_identically() {
        let (mut sim, _) = tiled();
        sim.apply_commands([&crate::world_command::WorldCommand::MapMakeConnection {
            from: MapProject::ground(vec3(4200., 3760., 0.)),
            to: MapProject::ground(vec3(4500., 3760., 0.)),
            inter: None,
            pat: LanePatternBuilder::default().build(),
        }]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        let command = path(&sim, (435_000, 365_000), (435_000, 380_000));
        let preview = command
            .preview(&sim)
            .expect("a crossing of both roads previews on owned land");
        // The junction outlines of the stretches are listed once each.
        let junctions = &preview.road.as_ref().expect("a deck to draw").junctions;
        for (index, outline) in junctions.iter().enumerate() {
            assert!(junctions[index + 1..].iter().all(|other| other != outline));
        }
        sim.apply_commands([&command]);
        {
            let outcomes = sim.read::<CommandOutcomes>();
            assert_eq!(outcomes.accepted, [0], "{:?}", outcomes.last);
        }
        assert_eq!(crossing_paths(&sim).len(), 3);
        let replay = sim.read::<Replay>().clone();
        let (mut replayed, mut loader) = Simulation::try_from_replay(replay).unwrap();
        assert!(loader.advance_tick(&mut replayed, &mut Simulation::schedule()));
        assert_eq!(sim.hashes(), replayed.hashes());
        let loaded: Simulation = Bincode::decode(&Bincode::encode(&sim).unwrap()).unwrap();
        assert_eq!(crossing_paths(&loaded).len(), 3);
        assert_eq!(loaded.hashes().get("map"), sim.hashes().get("map"));
    }
}

mod junction_attachment {
    use super::road_options::fixture;
    use crate::map::{
        LaneKind, LanePatternBuilder, MapProject, PathEndpoint, PathKind, Pathfinder, ProjectKind,
        Traversable, TraverseDirection, TraverseKind, TurnKind,
    };
    use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};
    use common::saveload::{Bincode, Encoder};
    use geom::{vec2, vec3};
    use prototypes::Tick;

    fn t_junction() -> (crate::Simulation, crate::map::IntersectionID) {
        let (mut sim, _) = fixture();
        let onto = sim.map().project(
            vec3(300.0, 200.0, 0.0),
            2.0,
            crate::map::ProjectFilter::ROAD,
        );
        sim.apply_commands([&WorldCommand::MapMakeConnection {
            from: MapProject::ground(vec3(300.0, 20.0, 0.0)),
            to: onto,
            inter: None,
            pat: LanePatternBuilder::new().build(),
        }]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        let joint = sim
            .map()
            .intersections()
            .values()
            .find(|joint| joint.roads.len() == 3)
            .expect("the T junction")
            .id;
        (sim, joint)
    }

    #[test]
    fn a_footpath_may_end_at_a_road_junction() {
        let (mut sim, joint) = t_junction();
        let to = {
            let map = sim.map();
            let pos = map.get(joint).unwrap().pos;
            let endpoint = map
                .pick_path_attachment(ProjectKind::Intersection(joint), pos)
                .expect("a junction takes footpaths");
            assert!(matches!(endpoint, PathEndpoint::Junction { .. }));
            endpoint
        };
        let from = sim.map().pick_path_ground(34_000, 26_000).unwrap();
        let command = WorldCommand::MapMakeWalkingPath {
            from,
            to,
            control: None,
        };
        assert!(
            command.preview(&sim).is_ok(),
            "{:?}",
            command.preview(&sim).err()
        );
        let driving_before = {
            let map = sim.map();
            map.get(joint)
                .unwrap()
                .turns()
                .filter(|turn| turn.kind == TurnKind::Driving)
                .map(|turn| turn.id)
                .collect::<Vec<_>>()
        };
        sim.apply_commands([&command]);
        let path = {
            let outcomes = sim.read::<CommandOutcomes>();
            assert_eq!(outcomes.accepted, [0], "{:?}", outcomes.last);
            outcomes.walking_path(0).unwrap().unwrap()
        };
        let map = sim.map();
        let joint_ref = map.get(joint).expect("the junction survives");
        assert_eq!(joint_ref.roads.len(), 4);
        // Vehicles keep every movement they had.
        let driving_after: Vec<_> = joint_ref
            .turns()
            .filter(|turn| turn.kind == TurnKind::Driving)
            .map(|turn| turn.id)
            .collect();
        assert_eq!(driving_before, driving_after);
        // Walkers get from the footpath to the sidewalks around the junction and back.
        let lane = map.roads()[path].lanes_iter().next().unwrap().0;
        let sidewalks: Vec<_> = joint_ref
            .roads
            .iter()
            .filter_map(|&road| map.roads()[road].sidewalks(joint).incoming)
            .collect();
        assert!(!sidewalks.is_empty());
        for sidewalk in sidewalks {
            let walk = |from, to| {
                PathKind::Pedestrian.path(
                    &map,
                    Tick(0),
                    Traversable::new(TraverseKind::Lane(from), TraverseDirection::Backward),
                    to,
                )
            };
            assert!(walk(lane, sidewalk).is_some(), "{sidewalk:?}");
            assert!(walk(sidewalk, lane).is_some(), "{sidewalk:?}");
        }
        assert!(map.roads()[path]
            .lanes_iter()
            .all(|(_, kind)| kind == LaneKind::Walking));
        drop(map);
        let loaded: crate::Simulation = Bincode::decode(&Bincode::encode(&sim).unwrap()).unwrap();
        assert_eq!(loaded.map().get(joint).unwrap().roads.len(), 4);
    }

    fn attachment(sim: &crate::Simulation, joint: crate::map::IntersectionID) -> PathEndpoint {
        let map = sim.map();
        let pos = map.get(joint).unwrap().pos;
        map.pick_path_attachment(ProjectKind::Intersection(joint), pos)
            .expect("a junction takes footpaths")
    }

    fn build(sim: &mut crate::Simulation, from: (i32, i32), to: PathEndpoint) {
        let command = WorldCommand::MapMakeWalkingPath {
            from: sim.map().pick_path_ground(from.0, from.1).unwrap(),
            to,
            control: None,
        };
        assert!(
            command.preview(sim).is_ok(),
            "{from:?}: {:?}",
            command.preview(sim).err()
        );
        sim.apply_commands([&command]);
        let outcomes = sim.read::<CommandOutcomes>();
        assert_eq!(outcomes.accepted, [0], "{:?}", outcomes.last);
    }

    /// Two carriageways meeting at a bend, and nothing else.
    fn two_arm_junction() -> (super::TestCtx, crate::map::IntersectionID) {
        let ctx = super::TestCtx::new();
        ctx.build_roads(&[
            vec3(100.0, 200.0, 0.0),
            vec3(500.0, 200.0, 0.0),
            vec3(700.0, 400.0, 0.0),
        ]);
        let joint = {
            let map = ctx.g.map();
            let joint = map
                .intersections()
                .values()
                .find(|joint| joint.pos.xy().distance(vec2(500.0, 200.0)) < 1.0)
                .expect("the bend")
                .id;
            assert_eq!(map.get(joint).unwrap().roads.len(), 2);
            drop(map);
            joint
        };
        (ctx, joint)
    }

    /// A second footpath on the other side of a two-arm junction turns it into a crossing.
    #[test]
    fn a_second_footpath_attaches_opposite_the_first_at_a_two_arm_junction() {
        let (mut ctx, joint) = two_arm_junction();
        let sim = &mut ctx.g;
        let to = attachment(sim, joint);
        build(sim, (47_750, 23_900), to);
        let to = attachment(sim, joint);
        build(sim, (50_000, 15_500), to);
        let map = sim.map();
        let junction = map.get(joint).unwrap();
        assert_eq!(junction.roads.len(), 4);
        assert_eq!(
            junction
                .turns()
                .filter(|turn| turn.kind == TurnKind::Crosswalk)
                .count(),
            2
        );
        // Walkers get from either footpath to the other, over the crosswalks.
        let paths: Vec<_> = junction
            .roads
            .iter()
            .filter(|&&road| map.roads()[road].is_walking_path())
            .map(|&road| map.roads()[road].lanes_iter().next().unwrap().0)
            .collect();
        assert_eq!(paths.len(), 2);
        let walk = |from, to| {
            PathKind::Pedestrian.path(
                &map,
                Tick(0),
                Traversable::new(TraverseKind::Lane(from), TraverseDirection::Backward),
                to,
            )
        };
        assert!(walk(paths[0], paths[1]).is_some() && walk(paths[1], paths[0]).is_some());
    }

    /// A footpath beside a corner of a junction joins the sidewalks of that corner, not those
    /// across the carriageways.
    #[test]
    fn a_footpath_at_a_junction_never_cuts_across_traffic() {
        use geom::Segment;

        let (mut sim, joint) = t_junction();
        let to = attachment(&sim, joint);
        build(&mut sim, (34_000, 16_000), to);
        let map = sim.map();
        let junction = map.get(joint).unwrap();
        let path = junction
            .roads
            .iter()
            .copied()
            .find(|&road| map.roads()[road].is_walking_path())
            .unwrap();
        let corners: Vec<_> = junction
            .turns()
            .filter(|turn| {
                turn.kind == TurnKind::WalkingCorner
                    && [turn.id.src, turn.id.dst]
                        .iter()
                        .any(|&lane| map.lanes()[lane].parent == path)
            })
            .collect();
        // The corner is bounded by two carriageways: the footpath joins the sidewalk of each.
        assert_eq!(corners.len(), 2);
        let driving: Vec<_> = junction
            .turns()
            .filter(|turn| turn.kind == TurnKind::Driving)
            .collect();
        assert!(!driving.is_empty());
        for corner in corners {
            for turn in &driving {
                for walk in corner.points.segments() {
                    for drive in turn.points.segments() {
                        let (walk, drive) = (
                            Segment::new(walk.src.xy(), walk.dst.xy()),
                            Segment::new(drive.src.xy(), drive.dst.xy()),
                        );
                        assert!(
                            walk.intersection_point(&drive).is_none(),
                            "{:?} crosses {:?}",
                            corner.id,
                            turn.id
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn a_stale_junction_refuses_footpaths() {
        let (sim, joint) = t_junction();
        let map = sim.map();
        let PathEndpoint::Junction { expected, .. } =
            map.pick_path_junction(joint).expect("takes footpaths")
        else {
            unreachable!()
        };
        let from = map.pick_path_ground(34_000, 26_000).unwrap();
        let stale = WorldCommand::MapMakeWalkingPath {
            from,
            to: PathEndpoint::Junction {
                joint,
                expected: expected ^ 1,
            },
            control: None,
        };
        drop(map);
        assert_eq!(
            stale.preview(&sim).err(),
            Some(Rejection::WaterConnection(
                crate::map::ConnectionError::Stale
            ))
        );
    }
}

mod curb_sides {
    use crate::map::{LanePatternBuilder, RoadSides};

    const ALL: [RoadSides; 4] = [
        RoadSides::None,
        RoadSides::Left,
        RoadSides::Right,
        RoadSides::Both,
    ];

    #[test]
    fn patterns_report_and_accept_every_side_combination() {
        for parking in ALL {
            for sidewalks in ALL {
                let built = LanePatternBuilder::new()
                    .n_lanes(2)
                    .parking_sides(parking)
                    .sidewalk_sides(sidewalks)
                    .build();
                assert_eq!(built.curb_sides(), (parking, sidewalks));
                let base = LanePatternBuilder::new().n_lanes(2).build();
                assert_eq!(base.with_curbs(parking, sidewalks), Some(built));
            }
        }
    }

    #[test]
    fn one_way_roads_park_only_beside_their_traffic() {
        let one_way = LanePatternBuilder::new().one_way(true).build();
        assert!(one_way
            .with_curbs(RoadSides::Left, RoadSides::Both)
            .is_none());
        assert_eq!(
            one_way
                .with_curbs(RoadSides::Right, RoadSides::Left)
                .unwrap()
                .curb_sides(),
            (RoadSides::Right, RoadSides::Left)
        );
        assert!(LanePatternBuilder::new()
            .rail(true)
            .build()
            .with_curbs(RoadSides::None, RoadSides::None)
            .is_none());
    }

    /// Parking goes beside a driving lane, whichever way the one-way road is turned.
    #[test]
    fn a_reversed_one_way_road_can_park_on_its_driving_side() {
        use crate::map::LaneKind::{Driving, Parking, Walking};
        let forward = LanePatternBuilder::new()
            .one_way(true)
            .parking(false)
            .build();
        let mut reversed = forward.clone();
        std::mem::swap(&mut reversed.lanes_forward, &mut reversed.lanes_backward);
        assert_eq!(
            reversed
                .lanes_backward
                .iter()
                .map(|l| l.0)
                .collect::<Vec<_>>(),
            [Driving, Walking]
        );
        // Facing the other way, the traffic is on the left.
        assert_eq!(reversed.curb_sides(), (RoadSides::None, RoadSides::Both));
        assert!(reversed.allows_curb_parking(RoadSides::Left));
        assert!(!reversed.allows_curb_parking(RoadSides::Right));
        assert!(!reversed.allows_curb_parking(RoadSides::Both));
        assert!(forward.allows_curb_parking(RoadSides::Right));
        assert!(!forward.allows_curb_parking(RoadSides::Left));
        assert!(forward.allows_curb_parking(RoadSides::None));
        // Parking comes back where the pattern allows it, and only there.
        let parked = reversed
            .with_curbs(RoadSides::Left, RoadSides::Both)
            .unwrap();
        assert_eq!(
            parked
                .lanes_backward
                .iter()
                .map(|l| l.0)
                .collect::<Vec<_>>(),
            [Driving, Parking, Walking]
        );
        assert!(reversed
            .with_curbs(RoadSides::Right, RoadSides::Both)
            .is_none());
        let two_way = LanePatternBuilder::new().build();
        for sides in ALL {
            assert!(two_way.allows_curb_parking(sides));
        }
    }

    #[test]
    fn builder_width_matches_the_pattern_it_builds() {
        for parking in ALL {
            for sidewalks in ALL {
                for one_way in [false, true] {
                    let builder = LanePatternBuilder::new()
                        .n_lanes(2)
                        .one_way(one_way)
                        .parking_sides(parking)
                        .sidewalk_sides(sidewalks);
                    assert_eq!(builder.width(), builder.build().width() + 0.5);
                }
            }
        }
    }

    #[test]
    fn width_follows_the_sides() {
        let width = |parking, sidewalks| {
            LanePatternBuilder::new()
                .parking_sides(parking)
                .sidewalk_sides(sidewalks)
                .build()
                .width()
        };
        assert_eq!(width(RoadSides::Both, RoadSides::Both), 8.0 + 5.0 + 6.0);
        assert_eq!(
            width(RoadSides::Both, RoadSides::Both) - width(RoadSides::Left, RoadSides::Both),
            2.5
        );
        assert_eq!(
            width(RoadSides::Both, RoadSides::Both) - width(RoadSides::Both, RoadSides::Right),
            3.0
        );
    }
}

/// Fix round 2c.
mod round_2c {
    use super::road_options::{fixture, preview};
    use crate::map::{ConnectionError, LaneKind, LanePatternBuilder, MapProject, RoadID};
    use crate::transportation::{spawn_driving_vehicle, VehicleKind};
    use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};
    use crate::Simulation;
    use geom::{vec2, vec3, Transform};
    use prototypes::Tick;

    /// What the spatial queries scan is what crossing detection pays for: the same footpath
    /// costs more beside a crowd of unrelated roads, and the sparse price cannot buy it.
    #[test]
    fn crossing_detection_is_paid_for_by_the_work_its_queries_do() {
        let (mut sim, _) = fixture();
        let price = |sim: &Simulation, remaining: usize| {
            let map = sim.map();
            let from = map.pick_path_ground(30_000, 17_000).unwrap();
            let to = map.pick_path_ground(30_000, 23_000).unwrap();
            let mut left = remaining;
            let result = map.path_crossings(from, to, None, &mut left);
            (
                result.map(|crossings| crossings.is_some()),
                remaining - left,
            )
        };
        let (sparse_result, sparse) = price(&sim, 1_000_000);
        assert_eq!(sparse_result, Ok(true));
        let narrow = LanePatternBuilder::new().parking(false).sidewalks(false);
        for x in (310..=370).step_by(10) {
            sim.apply_commands([&WorldCommand::MapMakeConnection {
                from: MapProject::ground(vec3(x as f32, 215.0, 0.0)),
                to: MapProject::ground(vec3(x as f32, 250.0, 0.0)),
                inter: None,
                pat: narrow.clone().build(),
            }]);
            assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        }
        let (dense_result, dense) = price(&sim, 1_000_000);
        assert_eq!(dense_result, Ok(true));
        assert!(dense > sparse, "{dense} <= {sparse}");
        let (starved, _) = price(&sim, sparse);
        assert_eq!(starved, Err(ConnectionError::WorkLimit));
    }

    /// Two carriageways meeting at a bend, and nothing else.
    fn bend() -> (super::TestCtx, RoadID, RoadID) {
        let ctx = super::TestCtx::new();
        ctx.build_roads(&[
            vec3(100.0, 200.0, 0.0),
            vec3(500.0, 200.0, 0.0),
            vec3(700.0, 400.0, 0.0),
        ]);
        let (first, second) = {
            let map = ctx.g.map();
            let first = map
                .roads()
                .values()
                .find(|road| road.points().first().xy().distance(vec2(100.0, 200.0)) < 1.0)
                .expect("the first road")
                .id;
            let second = map
                .roads()
                .values()
                .find(|road| road.points().first().xy().distance(vec2(500.0, 200.0)) < 1.0)
                .expect("the second road")
                .id;
            (first, second)
        };
        (ctx, first, second)
    }

    fn driving_lane(sim: &Simulation, road: RoadID) -> crate::map::LaneID {
        sim.map().roads()[road]
            .lanes_iter()
            .find(|&(_, kind)| kind == LaneKind::Driving)
            .unwrap()
            .0
    }

    /// Narrowing a road lets the junction clip its neighbour closer: the neighbour's lanes move,
    /// and a car already bound for one of them would keep a waypoint that no longer exists.
    #[test]
    fn a_car_bound_for_a_neighbouring_lane_the_edit_moves_blocks_the_edit() {
        let (mut ctx, first, second) = bend();
        let sim = &mut ctx.g;
        let lane = driving_lane(sim, second);
        let end = |sim: &Simulation| sim.map().lanes()[lane].points.first();
        // The neighbour is reclipped by the edit.
        let before = end(sim);
        let (command, _) = preview(sim, first, LanePatternBuilder::new().parking(false)).unwrap();
        sim.apply_commands([&command]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        assert!(
            end(sim).distance(before) > 0.05,
            "{before:?} {:?}",
            end(sim)
        );

        let (mut ctx, first, second) = bend();
        let sim = &mut ctx.g;
        let lane = driving_lane(sim, second);
        let (pos, dir) = sim.map().lanes()[lane].points.point_dir_along(150.0);
        let car =
            spawn_driving_vehicle(sim, VehicleKind::Car, Transform::new_dir(pos, dir)).unwrap();
        let it =
            crate::map_dynamic::Itinerary::route_to_lane(Tick(0), pos, &sim.map(), lane, 200.0)
                .expect("a route along the neighbour");
        sim.world.vehicles[car].it = it;
        assert_eq!(
            preview(sim, first, LanePatternBuilder::new().parking(false)).err(),
            Some(Rejection::BusyConflict)
        );
    }

    /// Only what the edit moves is handed off: a car on a road the edit does not reach, and so
    /// does not reclip, keeps driving and does not stop it.
    #[test]
    fn a_car_on_a_lane_the_edit_does_not_reach_does_not_block_it() {
        let (mut sim, road) = fixture();
        sim.apply_commands([&WorldCommand::MapMakeConnection {
            from: MapProject::ground(vec3(100.0, 800.0, 0.0)),
            to: MapProject::ground(vec3(500.0, 800.0, 0.0)),
            inter: None,
            pat: LanePatternBuilder::new().build(),
        }]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        let other = sim
            .map()
            .roads()
            .keys()
            .find(|&id| id != road && sim.map().roads()[id].points().first().y > 700.0)
            .unwrap();
        let lane = driving_lane(&sim, other);
        let (pos, dir) = sim.map().lanes()[lane].points.point_dir_along(150.0);
        spawn_driving_vehicle(&mut sim, VehicleKind::Car, Transform::new_dir(pos, dir)).unwrap();
        assert!(preview(&sim, road, LanePatternBuilder::new().parking(false)).is_ok());
    }

    /// A footpath in the sector between arms that are less than half a turn apart joins the
    /// curbs that face it, not those of the arms on the far side.
    #[test]
    fn a_footpath_in_a_wide_sector_never_cuts_across_traffic() {
        use crate::map::{PathEndpoint, ProjectKind, TurnKind};
        use geom::Segment;

        let ctx = super::TestCtx::new();
        let centre = vec3(300.0, 300.0, 0.0);
        for degrees in [0.0_f32, 20.0, 40.0] {
            let (sin, cos) = degrees.to_radians().sin_cos();
            ctx.build_roads(&[centre, centre + vec3(cos, sin, 0.0) * 200.0]);
        }
        let mut sim = ctx.g;
        let joint = sim
            .map()
            .intersections()
            .values()
            .find(|joint| joint.roads.len() == 3)
            .expect("the three-arm junction")
            .id;
        let to: PathEndpoint = {
            let map = sim.map();
            let pos = map.get(joint).unwrap().pos;
            map.pick_path_attachment(ProjectKind::Intersection(joint), pos)
                .expect("a junction takes footpaths")
        };
        let (sin, cos) = 245.0_f32.to_radians().sin_cos();
        let start = centre + vec3(cos, sin, 0.0) * 60.0;
        let command = WorldCommand::MapMakeWalkingPath {
            from: sim
                .map()
                .pick_path_ground((start.x * 100.0) as i32, (start.y * 100.0) as i32)
                .unwrap(),
            to,
            control: None,
        };
        sim.apply_commands([&command]);
        if sim.read::<CommandOutcomes>().accepted != [0] {
            // Refusing the footpath is as safe as joining it right.
            return;
        }
        let map = sim.map();
        let junction = map.get(joint).unwrap();
        let driving: Vec<_> = junction
            .turns()
            .filter(|turn| turn.kind == TurnKind::Driving)
            .collect();
        assert!(!driving.is_empty());
        let corners = junction.turns().filter(|turn| {
            turn.kind == TurnKind::WalkingCorner
                && [turn.id.src, turn.id.dst]
                    .iter()
                    .any(|&lane| map.roads()[map.lanes()[lane].parent].is_walking_path())
        });
        for corner in corners {
            for turn in &driving {
                for walk in corner.points.segments() {
                    for drive in turn.points.segments() {
                        let (walk, drive) = (
                            Segment::new(walk.src.xy(), walk.dst.xy()),
                            Segment::new(drive.src.xy(), drive.dst.xy()),
                        );
                        assert!(
                            walk.intersection_point(&drive).is_none(),
                            "{:?} crosses {:?}",
                            corner.id,
                            turn.id
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn road_preview_predicts_splits_and_lot_clearance() {
    use crate::economy::Government;
    use crate::map::LanePatternBuilder;
    use geom::vec2;
    use std::collections::BTreeSet;

    for (curved, split_both, pedestrian) in [
        (false, false, false),
        (true, true, false),
        (false, true, true),
    ] {
        super::init_test_simulation();
        let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
        let pattern = LanePatternBuilder::new().build();
        let (first, second, before) = {
            let mut map = sim.map_mut();
            let first = map
                .make_connection(ground(60., 170.), ground(510., 170.), None, &pattern)
                .unwrap()
                .1;
            let second = map
                .make_connection(ground(60., 390.), ground(510., 390.), None, &pattern)
                .unwrap()
                .1;
            (first, second, map.lots().keys().collect::<BTreeSet<_>>())
        };
        let from = MapProject {
            kind: ProjectKind::Road(first),
            pos: vec3(245., 170., 0.),
        };
        let to = if split_both {
            MapProject {
                kind: ProjectKind::Road(second),
                pos: vec3(295., 390., 0.),
            }
        } else {
            ground(245., 320.)
        };
        let command = WorldCommand::MapMakeConnection {
            from,
            to,
            inter: curved.then_some(vec2(275., 275.)),
            pat: if pedestrian {
                pedestrian_street()
            } else {
                pattern
            },
        };
        assert_eq!(
            command.preview_with_work_limit(&sim, 1).unwrap_err(),
            Rejection::WaterWorkLimit
        );
        let quote = command.preview(&sim).unwrap();
        assert_eq!(quote.road_cost.unwrap().total(), quote.cost);
        let preview = quote.road.unwrap();
        assert!(
            !preview.junctions.is_empty(),
            "the staged drag should show its junctions"
        );
        assert!(!preview.topology.removed_lots.is_empty());
        assert!(!preview.topology.crosswalks.is_empty());
        let money = sim.read::<Government>().money;
        sim.apply_commands([&command]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        assert_eq!(money - sim.read::<Government>().money, quote.cost);
        let map = sim.map();
        let removed = before
            .into_iter()
            .filter(|&lot| map.get(lot).is_none())
            .collect();
        assert_eq!(preview.topology.removed_lots, removed);
        let removed_roads = [first, second]
            .into_iter()
            .filter(|&id| map.get(id).is_none())
            .collect();
        assert_eq!(
            preview
                .topology
                .splits
                .iter()
                .map(|split| split.road)
                .collect::<BTreeSet<_>>(),
            removed_roads
        );
        for split in &preview.topology.splits {
            assert!(map
                .intersections()
                .values()
                .any(|joint| joint.pos == split.position && joint.roads.len() == 3));
        }
        for crosswalk in &preview.topology.crosswalks {
            assert!(map
                .intersections()
                .values()
                .flat_map(|joint| joint.turns())
                .any(|turn| {
                    turn.kind.is_crosswalk()
                        && (turn.points.as_slice() == crosswalk.as_slice()
                            || turn.points.iter().eq(crosswalk.iter().rev()))
                }));
        }
    }
}

#[test]
fn road_preview_projects_roundabout_conversion_both_ways() {
    use crate::map::{LanePatternBuilder, RoundaboutPolicy};

    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let pattern = LanePatternBuilder::new().build();
    let junction = {
        let mut map = sim.map_mut();
        let road = map
            .make_connection(ground(60., 260.), ground(510., 260.), None, &pattern)
            .unwrap()
            .1;
        map.make_connection(
            ground(260., 500.),
            MapProject {
                kind: ProjectKind::Road(road),
                pos: vec3(260., 260., 0.),
            },
            None,
            &pattern,
        )
        .unwrap()
        .0
    };
    for roundabout in [Some(RoundaboutPolicy { radius: 32.0 }), None] {
        let (mut turn, light, before) = {
            let map = sim.map();
            let joint = map.get(junction).unwrap();
            (
                joint.turn_policy,
                joint.light_policy,
                joint.roundabout_geometry().map(|ring| ring.radius),
            )
        };
        turn.roundabout = roundabout;
        let command = WorldCommand::MapUpdateIntersectionPolicy {
            inter: junction,
            turn,
            light,
        };
        let preview = command.preview(&sim).unwrap().junction_placement.unwrap();
        let outcome = preview
            .topology
            .junctions
            .iter()
            .find(|j| j.existing == Some(junction))
            .unwrap();
        assert_eq!(outcome.previous_roundabout_radius, before);
        assert_eq!(outcome.roundabout_radius.is_some(), roundabout.is_some());
        sim.apply_commands([&command]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        let map = sim.map();
        assert_eq!(
            map.get(junction)
                .unwrap()
                .roundabout_geometry()
                .map(|ring| ring.radius),
            outcome.roundabout_radius
        );
    }
}

#[test]
fn road_preview_reapplying_a_roundabout_policy_keeps_the_road_revision() {
    use crate::map::{LanePatternBuilder, RoundaboutPolicy};

    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let pat = LanePatternBuilder::new().build();
    let (junction, mut turn, light) = {
        let mut map = sim.map_mut();
        let (_, host) = map
            .make_connection(ground(60., 260.), ground(510., 260.), None, &pat)
            .unwrap();
        let (junction, _) = map
            .make_connection(
                ground(260., 450.),
                MapProject {
                    kind: ProjectKind::Road(host),
                    ..ground(260., 260.)
                },
                None,
                &pat,
            )
            .unwrap();
        let joint = map.get(junction).unwrap();
        (junction, joint.turn_policy, joint.light_policy)
    };
    turn.roundabout = Some(RoundaboutPolicy { radius: 32. });
    let command = WorldCommand::MapUpdateIntersectionPolicy {
        inter: junction,
        turn,
        light,
    };
    sim.apply_commands([&command]);
    assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
    let revision = sim.map().road_preview_revision();
    sim.apply_commands([&command]);
    assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
    assert_eq!(sim.map().road_preview_revision(), revision);
}

#[test]
fn road_preview_refuses_unconnected_same_level_crossing() {
    use crate::map::{ConnectionError, LanePatternBuilder};

    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let pat = LanePatternBuilder::new().build();
    sim.map_mut()
        .make_connection(ground(60., 170.), ground(510., 170.), None, &pat)
        .unwrap();
    let command = WorldCommand::MapMakeConnection {
        from: ground(245., 90.),
        to: ground(245., 320.),
        inter: None,
        pat,
    };
    let reason = Rejection::WaterConnection(ConnectionError::RoadOverlap);
    assert_eq!(command.preview(&sim).err(), Some(reason));
    sim.apply_commands([&command]);
    let outcomes = sim.read::<CommandOutcomes>();
    assert_eq!(outcomes.last, [("MapMakeConnection", reason)]);
    assert!(outcomes.accepted.is_empty());
    assert_eq!(sim.map().roads().len(), 1);
}

#[test]
fn road_preview_allows_legacy_level_track_crossings() {
    use crate::map::LanePatternBuilder;

    super::init_test_simulation();
    for (host_rail, new_rail) in [(true, false), (false, true), (true, true)] {
        let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
        let pattern = |rail| LanePatternBuilder::new().rail(rail).build();
        sim.map_mut()
            .make_connection(
                ground(60., 170.),
                ground(510., 170.),
                None,
                &pattern(host_rail),
            )
            .unwrap();
        let command = WorldCommand::MapMakeConnection {
            from: ground(245., 90.),
            to: ground(245., 320.),
            inter: None,
            pat: pattern(new_rail),
        };
        let quote = command.preview(&sim).err();
        sim.apply_commands([&command]);
        let outcomes = sim.read::<CommandOutcomes>();
        assert_eq!(
            (quote, outcomes.last.first().map(|&(_, reason)| reason)),
            (None, None),
            "host railway: {host_rail}, new railway: {new_rail}"
        );
        assert_eq!(outcomes.accepted, [0]);
        assert_eq!(sim.map().roads().len(), 2);
    }
}

#[test]
fn road_preview_refuses_second_same_level_crossing_of_an_attached_road() {
    use crate::map::{ConnectionError, LanePatternBuilder};
    use geom::vec2;

    super::init_test_simulation();
    for (split, reverse) in [(true, false), (true, true), (false, false), (false, true)] {
        let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
        let pat = LanePatternBuilder::new().build();
        let (mut from, mut to) = {
            let mut map = sim.map_mut();
            let at = |x, y| {
                let xy = vec2(x, y);
                MapProject::ground(xy.z(map.environment().height(xy).unwrap()))
            };
            let attachment = at(150., 260.);
            let start = if split { at(60., 260.) } else { attachment };
            let end = at(510., 260.);
            let to = at(480., 170.);
            let (_, host) = map.make_connection(start, end, None, &pat).unwrap();
            let kind = if split {
                ProjectKind::Road(host)
            } else {
                ProjectKind::Intersection(map.roads()[host].src)
            };
            (MapProject { kind, ..attachment }, to)
        };
        if reverse {
            std::mem::swap(&mut from, &mut to);
        }
        let command = WorldCommand::MapMakeConnection {
            from,
            to,
            inter: Some(vec2(300., 450.)),
            pat,
        };
        let quote = command.preview(&sim).err();
        sim.apply_commands([&command]);
        let outcomes = sim.read::<CommandOutcomes>();
        let reason = Some(Rejection::WaterConnection(ConnectionError::RoadOverlap));
        assert_eq!(
            (quote, outcomes.last.first().map(|&(_, reason)| reason)),
            (reason, reason),
            "split attachment: {split}, reversed: {reverse}"
        );
        assert!(outcomes.accepted.is_empty());
        assert_eq!(sim.map().roads().len(), 1);
        assert_eq!(sim.map().intersections().len(), 2);
    }
}

#[test]
fn road_preview_includes_crosswalk_changes_at_the_far_end_of_a_split() {
    use crate::map::{LanePatternBuilder, Map};
    use geom::{PolyLine3, Vec3};

    fn crosswalks(map: &Map) -> Vec<Vec<Vec3>> {
        map.intersections()
            .values()
            .flat_map(|joint| joint.turns())
            .filter(|turn| turn.kind.is_crosswalk())
            .map(|turn| turn.points.as_slice().to_vec())
            .collect()
    }
    fn contains(crosswalks: &[Vec<Vec3>], points: &[Vec3]) -> bool {
        crosswalks
            .iter()
            .any(|other| other == points || other.iter().eq(points.iter().rev()))
    }

    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let pat = LanePatternBuilder::new().build();
    let (arm, before) = {
        let mut map = sim.map_mut();
        let (joint, arm) = map
            .make_connection(ground(110., 260.), ground(510., 260.), None, &pat)
            .unwrap();
        let center = MapProject {
            kind: ProjectKind::Intersection(joint),
            pos: vec3(510., 260., 0.),
        };
        for y in [60., 460.] {
            map.make_connection(ground(110., y), center, None, &pat)
                .unwrap();
        }
        (arm, crosswalks(&map))
    };
    let command = WorldCommand::MapMakeConnection {
        from: MapProject {
            kind: ProjectKind::Road(arm),
            pos: vec3(125., 260., 0.),
        },
        to: ground(125., 370.),
        inter: None,
        pat,
    };
    let quote = command.preview(&sim).unwrap().road.unwrap();
    let shown: Vec<_> = quote
        .topology
        .crosswalks
        .iter()
        .map(PolyLine3::as_slice)
        .map(<[_]>::to_vec)
        .collect();
    sim.apply_commands([&command]);
    assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
    let changed: Vec<_> = crosswalks(&sim.map())
        .into_iter()
        .filter(|points| !contains(&before, points))
        .collect();
    assert!(shown.iter().all(|points| contains(&changed, points)));
    assert!(
        changed.iter().all(|points| contains(&shown, points)),
        "preview omitted a changed crosswalk"
    );
}

#[test]
fn road_preview_high_degree_overlay_does_not_veto_construction() {
    use crate::map::LanePatternBuilder;

    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(4, 6042).unwrap();
    let pat = LanePatternBuilder::new().build();
    let center = ground(1000., 1000.);
    let outer = |index: usize| {
        let angle = index as f32 * std::f32::consts::TAU / 21.0;
        ground(
            center.pos.x + angle.cos() * 450.,
            center.pos.y + angle.sin() * 450.,
        )
    };
    let joint = {
        let mut map = sim.map_mut();
        let (id, _) = map.make_connection(outer(0), center, None, &pat).unwrap();
        let joint = MapProject {
            kind: ProjectKind::Intersection(id),
            ..center
        };
        for index in 1..20 {
            map.make_connection(outer(index), joint, None, &pat)
                .unwrap();
        }
        joint
    };
    let command = WorldCommand::MapMakeConnection {
        from: joint,
        to: outer(20),
        inter: None,
        pat,
    };
    let quote = command.preview(&sim);
    sim.apply_commands([&command]);
    let outcomes = sim.read::<CommandOutcomes>();
    assert_eq!(outcomes.accepted, [0], "{:?}", outcomes.last);
    assert!(quote.unwrap().road.unwrap().topology.limited);
}

#[test]
fn road_preview_reports_parcel_and_zone_encroachment_separately_from_cleared_lots() {
    use crate::map::{BuildingKind, Density, LanePatternBuilder, Zone, ZoneKind};
    use geom::{vec2, Polygon, Vec2, OBB};
    use prototypes::BuildingGen;

    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let pat = LanePatternBuilder::new().build();
    let (parent, site) = {
        let mut map = sim.map_mut();
        let (_, parent) = map
            .make_connection(ground(60., 170.), ground(510., 170.), None, &pat)
            .unwrap();
        let site = map
            .build_special_building(
                &OBB::new(vec2(220., 214.), Vec2::X, 15., 15.),
                BuildingKind::House,
                BuildingGen::NoWalkway {
                    door_pos: Vec2::ZERO,
                },
                Some(Zone::new(
                    Polygon::centered_rect(vec2(220., 218.), 30., 25.),
                    Vec2::X,
                )),
                Some(parent),
            )
            .unwrap();
        (parent, site)
    };
    let command = WorldCommand::MapMakeConnection {
        from: ground(90., 216.),
        to: ground(465., 216.),
        inter: None,
        pat,
    };
    let first = command.preview(&sim).unwrap().road.unwrap();
    let lot = *first
        .topology
        .removed_lots
        .iter()
        .next()
        .expect("a vacant parcel is cleared");
    let shape = sim.map().get(lot).unwrap().shape;
    WorldCommand::apply_zone_paint(
        &sim,
        &shape.expand(8.0),
        Some(ZoneKind::Residential),
        Density::Low,
        |_| true,
    )
    .unwrap();
    let quote = command.preview(&sim).unwrap().road.unwrap();
    assert!(quote.topology.building_frontages.contains(&site));
    assert!(quote.topology.building_zones.contains(&site));
    assert!(quote.topology.zoned_lots.contains(&lot));
    sim.apply_commands([&command]);
    assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
    let map = sim.map();
    assert!(map.get(lot).is_none());
    assert_eq!(map.get(site).unwrap().connected_road, Some(parent));
    assert!(map.get(site).unwrap().zone.is_some());
}

#[test]
fn road_preview_shallow_merge_predicts_clearance_and_preserves_surviving_frontage() {
    use crate::map::LanePatternBuilder;
    use std::collections::BTreeSet;

    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let pat = LanePatternBuilder::new().build();
    let (joint, before) = {
        let mut map = sim.map_mut();
        let (joint, road) = map
            .make_connection(ground(60., 170.), ground(330., 170.), None, &pat)
            .unwrap();
        (joint, map.road_lots(road).collect::<BTreeSet<_>>())
    };
    assert!(!before.is_empty());
    let command = WorldCommand::MapMakeConnection {
        from: MapProject {
            kind: ProjectKind::Intersection(joint),
            pos: vec3(330., 170., 0.),
        },
        to: ground(480., 170.),
        inter: None,
        pat,
    };
    let preview = command
        .preview_with_work_limit(&sim, 1_048_576)
        .unwrap()
        .road
        .unwrap();
    assert!(!preview.topology.limited);
    assert!((preview.drawn_span.unwrap().horizontal_length - 150.0).abs() < 0.1);
    sim.apply_commands([&command]);
    assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
    let map = sim.map();
    assert!(map.get(joint).is_none());
    assert_eq!(map.roads().len(), 1);
    let merged = map.roads().keys().next().unwrap();
    let removed: BTreeSet<_> = before
        .iter()
        .copied()
        .filter(|&lot| map.get(lot).is_none())
        .collect();
    assert_eq!(preview.topology.removed_lots, removed);
    let mut surviving = before.difference(&removed).peekable();
    assert!(
        surviving.peek().is_some(),
        "the merge must exercise lot reparenting"
    );
    assert!(surviving.all(|&lot| map.get(lot).unwrap().parent == merged));
}

#[test]
fn road_preview_tiled_hover_and_commit_agree_on_split_and_clearance() {
    use crate::map::LanePatternBuilder;
    use std::collections::BTreeSet;

    let (mut sim, road) = road_options_in_play::tiled();
    let before = sim.map().lots().keys().collect::<BTreeSet<_>>();
    let command = WorldCommand::MapMakeConnection {
        from: MapProject {
            kind: ProjectKind::Road(road),
            pos: vec3(4350., 3700., 0.),
        },
        to: ground(4350., 3780.),
        inter: None,
        pat: LanePatternBuilder::new().build(),
    };
    let hover = command.preview_with_work_limit(&sim, 1_048_576).unwrap();
    let full = command.preview(&sim).unwrap();
    assert_eq!(hover.cost, full.cost);
    let hover = hover.road.unwrap().topology;
    let full = full.road.unwrap().topology;
    assert!(!hover.limited && !full.limited);
    assert_eq!(hover.removed_lots, full.removed_lots);
    assert_eq!(hover.splits.len(), 1);
    assert_eq!(hover.splits[0].position, full.splits[0].position);
    assert_eq!(hover.crosswalks.len(), full.crosswalks.len());
    for (a, b) in hover.crosswalks.iter().zip(full.crosswalks.iter()) {
        assert_eq!(a.as_slice(), b.as_slice());
    }
    sim.apply_commands([&command]);
    assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
    let map = sim.map();
    assert!(map.get(road).is_none());
    assert_eq!(
        hover.removed_lots,
        before
            .into_iter()
            .filter(|&lot| map.get(lot).is_none())
            .collect()
    );
}

#[test]
fn road_preview_lot_clearance_skips_a_missing_endpoint() {
    use crate::map::{LanePatternBuilder, Lot};

    super::init_test_simulation();
    let sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let mut map = sim.map_mut();
    let (joint, road) = map
        .make_connection(
            ground(60., 170.),
            ground(510., 170.),
            None,
            &LanePatternBuilder::new().build(),
        )
        .unwrap();
    map.intersections.remove(joint).unwrap();
    Lot::remove_intersecting_lots(&mut map, road);
    assert!(map.get(road).is_some());
}

#[test]
fn road_preview_strict_water_deck_matches_the_applied_bridge() {
    use crate::map::{Environment, LanePatternBuilder, Map};
    use geom::vec2;

    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(1, 6042).unwrap();
    let mut env = Environment::new(1, 1);
    env.terrain_apply(env.bounds(), |_| 4.);
    env.carve_river(&[vec2(256., 16.), vec2(256., 496.)], 48., 6.)
        .unwrap();
    assert!(env.strict_water_siting());
    let mut map = Map::empty();
    assert!(map.install_environment(env));
    *sim.write::<Map>() = map;
    let command = WorldCommand::MapMakeConnection {
        from: MapProject::ground(vec3(80., 256., 4.)),
        to: MapProject::ground(vec3(432., 256., 4.)),
        inter: None,
        pat: LanePatternBuilder::new().build(),
    };
    let preview = command
        .preview_with_work_limit(&sim, 1_048_576)
        .unwrap()
        .road
        .unwrap();
    assert!(preview.crosses_water && !preview.topology.limited);
    sim.apply_commands([&command]);
    assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
    let map = sim.map();
    let road = map.roads().values().next().unwrap();
    assert_eq!(preview.deck.as_slice(), road.interfaced_points().as_slice());
}

#[test]
fn road_preview_commits_a_long_diagonal_across_a_built_up_bounding_box() {
    use crate::map::{BuildingKind, LanePatternBuilder};
    use geom::{vec2, Vec2, OBB};
    use prototypes::BuildingGen;

    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(4, 6042).unwrap();
    let mut all_sites = Vec::new();
    {
        let mut map = sim.map_mut();
        for x in (200..1000).step_by(100) {
            for y in (200..1000).step_by(100) {
                if x == y {
                    continue;
                }
                all_sites.push(
                    map.build_special_building(
                        &OBB::new(vec2(x as f32, y as f32), Vec2::X, 15., 15.),
                        BuildingKind::House,
                        BuildingGen::NoWalkway {
                            door_pos: Vec2::ZERO,
                        },
                        None,
                        None,
                    )
                    .unwrap(),
                );
            }
        }
    }
    let command = WorldCommand::MapMakeConnection {
        from: ground(100., 100.),
        to: ground(1100., 1100.),
        inter: None,
        pat: LanePatternBuilder::new().build(),
    };
    let quote = command
        .preview_with_work_limit(&sim, 1_048_576)
        .unwrap()
        .road
        .unwrap();
    assert!(!quote.topology.limited);
    assert!(quote.topology.building_frontages.is_empty());
    sim.apply_commands([&command]);
    assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
    assert!(all_sites
        .into_iter()
        .all(|site| sim.map().get(site).is_some()));
}

#[test]
fn road_preview_distinguishes_same_level_conflict_from_a_grade_separated_crossing() {
    use crate::map::LanePatternBuilder;

    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let pat = LanePatternBuilder::new().build();
    sim.map_mut()
        .make_connection(ground(60., 170.), ground(510., 170.), None, &pat)
        .unwrap();
    let command = WorldCommand::MapMakeConnection {
        from: MapProject::ground(vec3(245., 90., 18.)),
        to: MapProject::ground(vec3(245., 320., 18.)),
        inter: None,
        pat,
    };
    assert!(command.preview(&sim).is_ok());
    sim.apply_commands([&command]);
    assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
    assert_eq!(sim.map().roads().len(), 2);
}

/// A rail spur that leaves a junction and crosses one of its arms is not refused for overlapping
/// it: railways keep their own safety checks, as at an unattached crossing.
#[test]
fn a_rail_spur_may_cross_the_rail_arm_of_its_junction() {
    use crate::map::{LanePatternBuilder, ProjectFilter};
    use geom::vec2;

    let mut ctx = TestCtx::new();
    let rail = LanePatternBuilder::new().rail(true).build();
    let mut link = |ctx: &mut TestCtx, from: MapProject, to: MapProject, inter| {
        ctx.g.apply_commands([&WorldCommand::MapMakeConnection {
            from,
            to,
            inter,
            pat: rail.clone(),
        }]);
        ctx.g.read::<CommandOutcomes>().last.clone()
    };
    assert!(link(&mut ctx, ground(100., 100.), ground(300., 100.), None).is_empty());
    let junction = ctx
        .g
        .map()
        .project(vec3(300., 100., 0.), 5., ProjectFilter::INTER);
    assert!(matches!(junction.kind, ProjectKind::Intersection(_)));
    // North, then back across the arm that comes from the west.
    let spur = link(
        &mut ctx,
        junction,
        ground(200., 20.),
        Some(vec2(320., 260.)),
    );
    assert!(spur.is_empty(), "{spur:?}");
}

#[test]
fn int015h_coincident_rail_spans_are_refused() {
    use crate::map::{ConnectionError, LanePatternBuilder, ProjectFilter};

    let mut ctx = TestCtx::new();
    let rail = LanePatternBuilder::new().rail(true).build();
    let link = |from, to| WorldCommand::MapMakeConnection {
        from,
        to,
        inter: None,
        pat: rail.clone(),
    };
    ctx.g
        .apply_commands([&link(ground(100., 100.), ground(300., 100.))]);
    assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
    let junction = ctx
        .g
        .map()
        .project(vec3(300., 100., 0.), 5., ProjectFilter::INTER);
    assert!(matches!(junction.kind, ProjectKind::Intersection(_)));
    let before = ctx.g.hashes();
    for from in [junction, ground(350., 100.)] {
        let command = link(from, ground(60., 100.));
        assert!(matches!(
            command.preview(&ctx.g),
            Err(Rejection::WaterConnection(ConnectionError::RoadOverlap))
        ));
        ctx.g.apply_commands([&command]);
        assert!(ctx.g.read::<CommandOutcomes>().accepted.is_empty());
        assert_eq!(ctx.g.hashes(), before);
    }
    ctx.g
        .apply_commands([&link(ground(200., 40.), ground(200., 180.))]);
    assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
}

fn rail_deck_fixture() -> (Simulation, LanePattern) {
    rail_deck_fixture_to(300.)
}

fn rail_deck_fixture_to(x: f32) -> (Simulation, LanePattern) {
    rail_deck_fixture_at(2, ground(100., 100.), ground(x, 100.))
}

fn rail_deck_fixture_at(
    chunks: u16,
    from: MapProject,
    to: MapProject,
) -> (Simulation, LanePattern) {
    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(chunks, 6042).unwrap();
    let rail = crate::map::LanePatternBuilder::new().rail(true).build();
    sim.apply_commands([&WorldCommand::MapMakeConnection {
        from,
        to,
        inter: None,
        pat: rail.clone(),
    }]);
    assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
    (sim, rail)
}

#[test]
fn int015h_parallel_rail_decks_are_refused_in_preview_and_commit() {
    use crate::map::ConnectionError;

    let mut results = Vec::new();
    for near_edge in [false, true] {
        let (mut sim, rail) = rail_deck_fixture();
        let offset = if near_edge { rail.width() - 0.01 } else { 0.10 };
        let command = WorldCommand::MapMakeConnection {
            from: ground(350., 100. + offset),
            to: ground(60., 100. + offset),
            inter: None,
            pat: rail,
        };
        let before = sim.hashes();
        let preview = command.preview(&sim).map(|_| ());
        sim.apply_commands([&command]);
        let commit = sim.read::<CommandOutcomes>().rejections_for(0).to_vec();
        results.push((offset, preview, commit, sim.hashes() == before));
    }
    let overlap = Rejection::WaterConnection(ConnectionError::RoadOverlap);
    for (offset, preview, commit, unchanged) in &results {
        assert_eq!(*preview, Err(overlap), "{results:?}");
        assert_eq!(commit, &[("MapMakeConnection", overlap)], "offset {offset}");
        assert!(unchanged, "offset {offset} changed the simulation");
    }
}

#[test]
fn int015h_rail_decks_accept_clear_offsets_crossings_and_shared_junctions() {
    use crate::map::ProjectFilter;

    let (mut sim, rail) = rail_deck_fixture();
    let junction = sim
        .map()
        .project(vec3(300., 100., 0.), 5., ProjectFilter::INTER);
    assert!(matches!(junction.kind, ProjectKind::Intersection(_)));
    let clear_y = 100. + rail.width() + 0.01;
    for (from, to) in [
        (ground(350., clear_y), ground(60., clear_y)),
        (ground(200., 40.), ground(200., 180.)),
        (junction, ground(350., 100.)),
        (
            MapProject::ground(vec3(350., 100., 18.)),
            MapProject::ground(vec3(60., 100., 18.)),
        ),
    ] {
        let command = WorldCommand::MapMakeConnection {
            from,
            to,
            inter: None,
            pat: rail.clone(),
        };
        let preview = command.preview(&sim);
        assert!(preview.is_ok(), "{from:?} to {to:?}: {:?}", preview.err());
        sim.apply_commands([&command]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
    }
}

#[test]
fn int015h_batch_refuses_coincident_and_offset_rail_decks() {
    use crate::map::ConnectionError;

    let (mut sim, rail) = rail_deck_fixture();
    let before = sim.hashes();
    sim.apply_commands([&WorldCommand::MapMakeMultipleConnections(
        vec![
            ground(350., 100.),
            ground(60., 100.),
            ground(350., 100.10),
            ground(60., 100.10),
        ],
        vec![(0, 1, None, rail.clone()), (2, 3, None, rail)],
    )]);
    let outcomes = sim.read::<CommandOutcomes>();
    let batch = outcomes.connection_batch(0).expect("attempted links");
    let overlap = Rejection::WaterConnection(ConnectionError::RoadOverlap);
    assert_eq!(batch.links, [Err(overlap), Err(overlap)]);
    assert!(outcomes.accepted.is_empty());
    assert_eq!(sim.hashes(), before);
}

fn shallow_rail_deck_probes() -> [(&'static str, MapProject, MapProject); 10] {
    [
        ("0.115 degrees", ground(100., 100.10), ground(300., 100.50)),
        ("0.20 degrees", ground(60., 101.), ground(350., 102.)),
        (
            "5-degree approach",
            ground(100., 101.),
            ground(300., 118.50),
        ),
        (
            "15-degree approach",
            ground(110., 94.),
            ground(270., 136.87),
        ),
        (
            "20-degree approach",
            ground(140., 67.),
            ground(229., 99.39335),
        ),
        ("40 m coincident", ground(160., 100.), ground(200., 100.)),
        (
            "40 m at a 0.10 m offset",
            ground(160., 100.10),
            ground(200., 100.10),
        ),
        (
            "40 m shallow approach",
            ground(160., 100.10),
            ground(200., 100.50),
        ),
        (
            "25-degree crossing",
            ground(140., 72.02154),
            ground(260., 127.97846),
        ),
        (
            "25-degree crossing near the existing deck end",
            ground(60., 80.41308),
            ground(144., 119.58692),
        ),
    ]
}

#[test]
fn int015h_shallow_rail_decks_are_refused_in_preview_and_commit() {
    for (name, from, to) in shallow_rail_deck_probes() {
        check_rail_crossing_orders(
            name,
            2,
            [ground(100., 100.), ground(300., 100.)],
            [from, to],
            false,
        );
    }
}

#[test]
fn int015h_batch_refuses_shallow_rail_decks() {
    use crate::map::ConnectionError;

    let mut results = Vec::new();
    let overlap = Rejection::WaterConnection(ConnectionError::RoadOverlap);
    for (name, from, to) in shallow_rail_deck_probes() {
        let (mut sim, rail) = rail_deck_fixture();
        let before = sim.hashes();
        sim.apply_commands([&WorldCommand::MapMakeMultipleConnections(
            vec![from, to],
            vec![(0, 1, None, rail)],
        )]);
        let outcomes = sim.read::<CommandOutcomes>();
        let batch = outcomes.connection_batch(0).expect("attempted links");
        results.push((
            name,
            batch.links.clone(),
            outcomes.accepted.is_empty(),
            sim.hashes() == before,
        ));
    }
    assert!(
        results.iter().all(|(_, links, rejected, unchanged)| {
            links == &[Err(overlap)] && *rejected && *unchanged
        }),
        "{results:?}"
    );
}

#[test]
fn int015h_rail_overlap_is_refused_across_existing_deck_records() {
    use crate::map::{ConnectionError, ProjectFilter};

    let mut results = Vec::new();
    for batch in [false, true] {
        for split in [false, true] {
            let (mut sim, rail) = rail_deck_fixture_to(180.);
            if split {
                let deck = sim
                    .map()
                    .project(vec3(140., 100., 0.), 5., ProjectFilter::ROAD);
                assert!(matches!(deck.kind, ProjectKind::Road(_)));
                sim.apply_commands([&WorldCommand::MapMakeConnection {
                    from: deck,
                    to: ground(140., 165.),
                    inter: None,
                    pat: rail.clone(),
                }]);
                assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
                assert_eq!(sim.map().roads().len(), 3);
            }
            let from = ground(100., 101.);
            let to = ground(180., 102.);
            let single = WorldCommand::MapMakeConnection {
                from,
                to,
                inter: None,
                pat: rail.clone(),
            };
            let before = sim.hashes();
            let preview = single.preview(&sim).map(|_| ());
            let command = if batch {
                WorldCommand::MapMakeMultipleConnections(vec![from, to], vec![(0, 1, None, rail)])
            } else {
                single
            };
            sim.apply_commands([&command]);
            let outcomes = sim.read::<CommandOutcomes>();
            results.push((
                batch,
                split,
                preview,
                outcomes.rejections_for(0).to_vec(),
                outcomes.accepted.is_empty(),
                sim.hashes() == before,
            ));
        }
    }
    let overlap = Rejection::WaterConnection(ConnectionError::RoadOverlap);
    assert!(
        results
            .iter()
            .all(|(batch, _, preview, commit, rejected, unchanged)| {
                let kind = if *batch {
                    "MapMakeMultipleConnections"
                } else {
                    "MapMakeConnection"
                };
                *preview == Err(overlap) && commit == &[(kind, overlap)] && *rejected && *unchanged
            }),
        "{results:?}"
    );
}

#[test]
fn int015h_rail_deck_crossings_share_one_continuous_allowance() {
    use crate::map::ConnectionError;

    let mut results = Vec::new();
    for count in [2, 3] {
        for batch in [false, true] {
            super::init_test_simulation();
            let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
            let rail = crate::map::LanePatternBuilder::new().rail(true).build();
            for x in [130., 150., 170.].into_iter().take(count) {
                sim.apply_commands([&WorldCommand::MapMakeConnection {
                    from: ground(x, 50.),
                    to: ground(x, 150.),
                    inter: None,
                    pat: rail.clone(),
                }]);
                assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
            }
            let from = ground(100., 100.);
            let to = ground(200., 100.);
            let single = WorldCommand::MapMakeConnection {
                from,
                to,
                inter: None,
                pat: rail.clone(),
            };
            let before = sim.hashes();
            let preview = single.preview(&sim).map(|_| ());
            let command = if batch {
                WorldCommand::MapMakeMultipleConnections(vec![from, to], vec![(0, 1, None, rail)])
            } else {
                single
            };
            sim.apply_commands([&command]);
            let outcomes = sim.read::<CommandOutcomes>();
            results.push((
                count,
                batch,
                preview,
                outcomes.rejections_for(0).to_vec(),
                !outcomes.accepted.is_empty(),
                sim.hashes() == before,
            ));
        }
    }
    let overlap = Rejection::WaterConnection(ConnectionError::RoadOverlap);
    assert!(
        results
            .iter()
            .all(|(count, batch, preview, commit, accepted, unchanged)| {
                if *count == 2 {
                    return preview.is_ok() && commit.is_empty() && *accepted && !*unchanged;
                }
                let kind = if *batch {
                    "MapMakeMultipleConnections"
                } else {
                    "MapMakeConnection"
                };
                *preview == Err(overlap) && commit == &[(kind, overlap)] && !*accepted && *unchanged
            }),
        "{results:?}"
    );
}

#[test]
fn int015h_rail_crossing_boundary_with_a_short_final_span() {
    check_rail_crossing_boundary(
        2,
        [ground(100., 100.), ground(300., 100.)],
        ground(140., 55.),
        ground(229., 106.38418),
        ground(229., 106.17727),
    );
}

#[test]
fn int015h_rail_crossing_boundary_at_4180() {
    check_rail_crossing_boundary(
        16,
        [ground(4180., 4180.), ground(4380., 4180.)],
        ground(4220., 4135.),
        ground(4302.293, 4182.512),
        ground(4302.293, 4182.345),
    );
}

#[test]
fn int015h_rail_crossing_boundary_at_4196() {
    check_rail_crossing_boundary(
        10,
        [ground(4196., 4196.), ground(4396., 4196.)],
        ground(4236., 4151.),
        ground(4324.339, 4202.003),
        ground(4324.339, 4201.7974),
    );
}

#[test]
fn int015h_rail_crossing_boundary_on_existing_short_diagonal() {
    check_rail_crossing_orders(
        "30.00025 degrees",
        10,
        [ground(4127., 4248.73), ground(4387., 4248.73)],
        [ground(4200., 4200.), ground(4287., 4250.23)],
        true,
    );
}

fn check_rail_crossing_boundary(
    chunks: u16,
    deck: [MapProject; 2],
    from: MapProject,
    at_boundary: MapProject,
    below_boundary: MapProject,
) {
    check_rail_crossing_orders(
        "below 30 degrees",
        chunks,
        deck,
        [from, below_boundary],
        false,
    );
    check_rail_crossing_orders("at 30 degrees", chunks, deck, [from, at_boundary], true);
}

fn check_rail_crossing_orders(
    name: &str,
    chunks: u16,
    deck: [MapProject; 2],
    probe: [MapProject; 2],
    crosses: bool,
) {
    use crate::map::ConnectionError;

    let overlap = Rejection::WaterConnection(ConnectionError::RoadOverlap);
    let mut results = Vec::new();
    for (probe_first, ([deck_from, deck_to], [from, to])) in
        [(false, (deck, probe)), (true, (probe, deck))]
    {
        for batch in [false, true] {
            let (mut sim, rail) = rail_deck_fixture_at(chunks, deck_from, deck_to);
            let before = sim.hashes();
            let single = WorldCommand::MapMakeConnection {
                from,
                to,
                inter: None,
                pat: rail.clone(),
            };
            let preview = single.preview(&sim).map(|_| ());
            let command = if batch {
                WorldCommand::MapMakeMultipleConnections(vec![from, to], vec![(0, 1, None, rail)])
            } else {
                single
            };
            sim.apply_commands([&command]);
            let outcomes = sim.read::<CommandOutcomes>();
            results.push((
                probe_first,
                batch,
                preview,
                outcomes.rejections_for(0).to_vec(),
                outcomes.accepted.clone(),
                sim.hashes() == before,
            ));
        }
    }
    for (_, batch, preview, rejections, accepted, unchanged) in &results {
        if crosses {
            assert!(
                preview.is_ok() && rejections.is_empty() && accepted == &[0] && !unchanged,
                "{name} (probe first, batch, preview, rejections, accepted, unchanged): {results:?}"
            );
        } else {
            let kind = if *batch {
                "MapMakeMultipleConnections"
            } else {
                "MapMakeConnection"
            };
            assert!(
                *preview == Err(overlap)
                    && rejections == &[(kind, overlap)]
                    && accepted.is_empty()
                    && *unchanged,
                "{name} (probe first, batch, preview, rejections, accepted, unchanged): {results:?}"
            );
        }
    }
}

#[test]
fn int015h_rail_deck_crossings_and_junctions_pass_both_placement_paths() {
    use crate::map::ProjectFilter;

    let cases = [
        (
            "90-degree crossing",
            Some(ground(200., 40.)),
            ground(200., 180.),
        ),
        (
            "45-degree crossing",
            Some(ground(140., 40.)),
            ground(260., 160.),
        ),
        (
            "30-degree crossing",
            Some(ground(140., 65.359)),
            ground(260., 134.641),
        ),
        ("straight continuation", None, ground(350., 100.)),
        ("Y-split", None, ground(140., 122.49)),
        (
            "clear parallel",
            Some(ground(350., 110.61)),
            ground(60., 110.61),
        ),
        (
            "elevated parallel",
            Some(MapProject::ground(vec3(350., 100., 18.))),
            MapProject::ground(vec3(60., 100., 18.)),
        ),
    ];
    for batch in [false, true] {
        for (name, from, to) in cases {
            let (mut sim, rail) = rail_deck_fixture();
            let junction = sim
                .map()
                .project(vec3(300., 100., 0.), 5., ProjectFilter::INTER);
            assert!(matches!(junction.kind, ProjectKind::Intersection(_)));
            if name == "Y-split" {
                sim.apply_commands([&WorldCommand::MapMakeConnection {
                    from: junction,
                    to: ground(350., 150.),
                    inter: None,
                    pat: rail.clone(),
                }]);
                assert_eq!(sim.map().roads().len(), 2);
            }
            let from = from.unwrap_or(junction);
            let before = sim.map().roads().len();
            let command = if batch {
                WorldCommand::MapMakeMultipleConnections(vec![from, to], vec![(0, 1, None, rail)])
            } else {
                let command = WorldCommand::MapMakeConnection {
                    from,
                    to,
                    inter: None,
                    pat: rail,
                };
                assert!(command.preview(&sim).is_ok(), "{name}");
                command
            };
            sim.apply_commands([&command]);
            let outcomes = sim.read::<CommandOutcomes>();
            assert_eq!(
                outcomes.accepted,
                [0],
                "{name}, batch {batch}: {:?}",
                outcomes.last
            );
            if name != "straight continuation" {
                assert_eq!(sim.map().roads().len(), before + 1, "{name}, batch {batch}");
            }
        }
    }
}
