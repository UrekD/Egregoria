use crate::economy::Government;
use crate::map::{LanePatternBuilder, MapProject, ProjectKind};
use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};
use crate::{Replay, Simulation, SimulationOptions};
use geom::vec3;

fn road(a: f32, b: f32) -> WorldCommand {
    let ground = |x| MapProject {
        pos: vec3(x, 100.0, 0.0),
        kind: ProjectKind::Ground,
    };
    WorldCommand::MapMakeConnection {
        from: ground(a),
        to: ground(b),
        inter: None,
        pat: LanePatternBuilder::default().build(),
    }
}

fn apply(sim: &mut Simulation, cmd: &[WorldCommand]) {
    let mut batch = crate::world_command::WorldCommands::from(cmd.to_vec());
    batch.track_construction(sim);
    sim.apply_commands(batch.iter());
}

fn flat_city() -> Simulation {
    super::init_test_simulation();
    Simulation::new_authored_flat(2, 6042).unwrap()
}

#[test]
fn construction_history_undoes_one_committed_batch_and_replays() {
    super::init_test_simulation();
    let mut sim = Simulation::new_with_options(SimulationOptions {
        terrain_size: 0,
        save_replay: true,
        ..SimulationOptions::LEGACY
    });
    let baseline = sim.map().roads().len();
    apply(&mut sim, &[road(100.0, 200.0), road(300.0, 400.0)]);
    assert_eq!(sim.map().roads().len(), baseline + 2);
    let paid = sim.read::<Government>().money;

    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert_eq!(sim.map().roads().len(), baseline);
    // The usual road bulldozer gives no refund.
    assert_eq!(sim.read::<Government>().money, paid);
    apply(&mut sim, &[WorldCommand::RedoConstruction]);
    assert_eq!(sim.map().roads().len(), baseline + 2);
    assert!(sim.read::<Government>().money < paid);

    let replay = sim.read::<Replay>().clone();
    let (mut playback, mut loader) = Simulation::from_replay(replay);
    let mut schedule = Simulation::schedule();
    let mut budget = crate::ReplayBudget::new(1);
    let mut complete = false;
    for _ in 0..5 {
        match loader.advance_one(&mut playback, &mut schedule, &mut budget) {
            crate::ReplayAdvance::Operation { .. } => {}
            crate::ReplayAdvance::Settled { complete: done } => {
                complete = done;
                break;
            }
        }
    }
    assert!(complete);
    assert_eq!(sim.hashes(), playback.hashes());
}

#[test]
fn construction_history_rejects_empty_history() {
    super::init_test_simulation();
    let mut sim = Simulation::new(false);
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert_eq!(
        sim.read::<CommandOutcomes>().rejections_for(0),
        &[("UndoConstruction", Rejection::NoConstructionHistory)]
    );
}

#[test]
fn construction_history_refuses_occupied_house_and_preserves_simulation_time() {
    use crate::map_dynamic::BuildingInfos;
    use crate::souls::residence::Residences;

    let mut sim = flat_city();
    apply(&mut sim, &[road(100.0, 340.0)]);
    let lot = sim.map().lots().keys().next().unwrap();
    apply(&mut sim, &[WorldCommand::MapBuildHouse(lot)]);
    let house = sim.map().buildings().keys().next().unwrap();
    let occupant = crate::SoulID::Human(crate::HumanID::default());
    sim.write::<BuildingInfos>().add_resident(house, occupant);
    let elapsed = sim.get_tick();

    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert_eq!(
        sim.read::<CommandOutcomes>().rejections_for(0),
        &[("UndoConstruction", Rejection::ConstructionSiteInUse)]
    );
    assert!(sim.map().get(house).is_some());
    sim.write::<BuildingInfos>().remove_resident(occupant);
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert!(sim.map().get(house).is_none());
    assert!(!sim.read::<Residences>().by_building.contains_key(&house));
    assert_eq!(sim.get_tick(), elapsed);

    apply(&mut sim, &[WorldCommand::RedoConstruction]);
    assert!(sim.map().get(house).is_some());
    assert!(sim.read::<Residences>().by_building.contains_key(&house));
}

#[test]
fn construction_history_restores_zones_and_drops_redo_on_a_new_edit() {
    use crate::map::{Density, ZoneGrid, ZoneKind};
    use geom::{vec2, Vec2, OBB};

    let mut sim = flat_city();
    let paint = |x| WorldCommand::ZonePaint {
        area: OBB::new(vec2(x, 200.0), Vec2::X, 40.0, 40.0),
        kind: Some(ZoneKind::Residential),
        density: Density::Low,
    };
    apply(&mut sim, &[paint(200.0)]);
    let painted = sim.read::<ZoneGrid>().cells().clone();
    assert!(!painted.is_empty());
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert!(sim.read::<ZoneGrid>().cells().is_empty());
    apply(&mut sim, &[WorldCommand::RedoConstruction]);
    assert_eq!(sim.read::<ZoneGrid>().cells(), &painted);
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    apply(&mut sim, &[paint(300.0)]);
    let replacement = sim.read::<ZoneGrid>().cells().clone();
    apply(&mut sim, &[WorldCommand::RedoConstruction]);
    assert_eq!(sim.read::<ZoneGrid>().cells(), &replacement);
    assert_eq!(
        sim.read::<CommandOutcomes>().rejections_for(0),
        &[("RedoConstruction", Rejection::NoConstructionHistory)]
    );
}

#[test]
fn construction_history_moves_garage_atomically_and_can_undo_it() {
    use crate::map::building_parking::{parking_entrance_near, GarageKind};
    use crate::transportation::{
        spawn_driving_vehicle, DrivewayTraffic, TransportGrid, VehicleKind,
    };
    use crate::world_command::BuildingMove;

    let mut sim = flat_city();
    apply(&mut sim, &[road(75.0, 400.0)]);
    let curb = |x| parking_entrance_near(&sim.map(), vec3(x, 119.0, 0.0)).unwrap();
    let original_entrance = curb(150.0);
    let new_entrance = curb(265.0);
    apply(
        &mut sim,
        &[WorldCommand::MapPlaceParkingGarage {
            kind: GarageKind::MultiStorey,
            entrance: original_entrance,
        }],
    );
    let original = sim
        .read::<CommandOutcomes>()
        .parking_garage(0)
        .unwrap()
        .unwrap();
    let relocate = |entrance| WorldCommand::MoveBuilding {
        building: original,
        destination: BuildingMove::Garage { entrance },
    };
    let (slot, approach) = {
        let traffic = sim.read::<DrivewayTraffic>();
        let (slot, from, _) = traffic
            .properties
            .arrival_target(original, crate::VehicleID::default(), None)
            .unwrap();
        (slot, from.transform(&sim.map()).unwrap())
    };
    let car = spawn_driving_vehicle(&mut sim, VehicleKind::Car, approach).unwrap();
    {
        let mut traffic = sim.resources.write::<DrivewayTraffic>();
        let mut grid = sim.resources.write::<TransportGrid>();
        let map = sim.resources.read::<crate::map::Map>();
        assert!(traffic
            .properties
            .hold(original, slot, crate::HumanID::default(), car));
        assert!(traffic.properties.start_arrival(
            &map,
            &mut grid,
            car,
            &mut sim.world.vehicles[car]
        ));
        for _ in 0..400 {
            if traffic.properties.parked_at(car).is_some() {
                break;
            }
            traffic
                .properties
                .update(&mut sim.world, &mut grid, |_, _| {});
        }
    }
    let old_position = sim.world.vehicles[car].trans.pos;
    assert_eq!(sim.building_parking(original).unwrap().occupied, 1);
    let balance = sim.read::<Government>().money;
    apply(&mut sim, &[relocate(original_entrance)]);
    assert!(!sim.read::<CommandOutcomes>().rejections_for(0).is_empty());
    assert!(sim.building_parking(original).is_some());
    assert_eq!(sim.read::<Government>().money, balance);

    apply(&mut sim, &[relocate(new_entrance)]);
    assert!(
        sim.read::<CommandOutcomes>().rejections_for(0).is_empty(),
        "{:?}",
        sim.read::<CommandOutcomes>().rejections_for(0)
    );
    let check = |sim: &Simulation, entrance, position| {
        let parking = sim.building_parking(original).unwrap();
        assert_eq!(parking.entrance, entrance);
        assert_eq!(parking.occupied, 1);
        assert_eq!(sim.world.vehicles[car].trans.pos, position);
    };
    let new_position = sim.world.vehicles[car].trans.pos;
    assert_ne!(new_position, old_position);
    check(&sim, new_entrance, new_position);
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    check(&sim, original_entrance, old_position);
    apply(&mut sim, &[WorldCommand::RedoConstruction]);
    check(&sim, new_entrance, new_position);
}

#[test]
fn construction_history_refuses_road_in_use() {
    use crate::map::LaneKind;
    use crate::map_dynamic::Itinerary;
    use crate::transportation::{spawn_driving_vehicle, VehicleKind};
    use geom::Transform;
    use prototypes::Tick;

    let mut sim = flat_city();
    apply(&mut sim, &[road(100.0, 340.0)]);
    let (position, direction, itinerary) = {
        let map = sim.map();
        let road = map.roads().values().next().unwrap();
        let (lane, _) = road
            .lanes_iter()
            .find(|(_, kind)| *kind == LaneKind::Driving)
            .unwrap();
        let (position, direction) = map.get(lane).unwrap().points.point_dir_along(30.0);
        let itinerary =
            Itinerary::route_between_lanes(Tick(0), &map, (lane, 30.0), (lane, 60.0)).unwrap();
        (position, direction, itinerary)
    };
    let vehicle = spawn_driving_vehicle(
        &mut sim,
        VehicleKind::Car,
        Transform::new_dir(position, direction),
    )
    .unwrap();
    sim.world.vehicles[vehicle].it = itinerary;
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert_eq!(
        sim.read::<CommandOutcomes>().rejections_for(0),
        &[("UndoConstruction", Rejection::ConstructionTrafficInUse)]
    );
    assert_eq!(sim.map().roads().len(), 1);
    assert!(sim.world.vehicles.contains_key(vehicle));
}

#[test]
fn construction_history_cancels_and_restarts_a_vacant_demolition() {
    use crate::map::BuildingKind;
    use crate::souls::demolition::{demolition_quote, demolition_status};

    let mut sim = flat_city();
    apply(&mut sim, &[road(100.0, 340.0)]);
    let lot = sim.map().lots().keys().next().unwrap();
    apply(&mut sim, &[WorldCommand::MapBuildHouse(lot)]);
    let site = sim.map().buildings().keys().next().unwrap();
    let quote = demolition_quote(&sim, site).unwrap().quote;
    apply(
        &mut sim,
        &[WorldCommand::MapStartDemolition { site, quote }],
    );
    let paid = sim.read::<Government>().money;
    assert_eq!(sim.map().get(site).unwrap().kind, BuildingKind::SiteRemnant);
    assert!(demolition_status(&sim, site).is_some());
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert_eq!(sim.map().get(site).unwrap().kind, BuildingKind::House);
    assert!(demolition_status(&sim, site).is_none());
    assert_eq!(sim.read::<Government>().money, paid);
    apply(&mut sim, &[WorldCommand::RedoConstruction]);
    assert!(demolition_status(&sim, site).is_some());
    assert_eq!(sim.read::<Government>().money, paid - quote.price);
}

#[test]
fn construction_history_undoes_upgrade_removal_and_footpath_in_order() {
    use crate::map::road_edit::{
        preview_road_edit, road_edit_stamp, RoadEditPreview, RoadEditRequest, RoadUpgrade,
    };
    use crate::world_command::PrepareBudget;

    let mut sim = flat_city();
    apply(&mut sim, &[road(100.0, 340.0)]);
    let id = sim.map().roads().keys().next().unwrap();
    let lane = sim.map().get(id).unwrap().lanes_iter().next().unwrap().0;
    let initial_speed = sim.map().get(lane).unwrap().speed_limit;
    let mut budget = PrepareBudget::for_preview(4_194_304);
    let expected = road_edit_stamp(&sim, id, &mut budget).unwrap();
    let change = RoadUpgrade::Replace(LanePatternBuilder::new().speed_limit(13.0).build());
    let request = RoadEditRequest::Upgrade {
        road: id,
        expected,
        change: change.clone(),
    };
    let RoadEditPreview::Upgrade(preview) = preview_road_edit(&sim, &request, &mut budget).unwrap()
    else {
        unreachable!();
    };
    apply(
        &mut sim,
        &[WorldCommand::MapUpgradeRoad {
            road: id,
            expected,
            change,
            quote: preview.quote,
        }],
    );
    let upgraded = sim.map().get(lane).unwrap().speed_limit;
    assert_ne!(initial_speed, upgraded);
    apply(&mut sim, &[WorldCommand::MapRemoveRoad(id)]);
    assert!(sim.map().get(id).is_none());
    let path_from = sim.map().pick_path_ground(10_000, 30_000).unwrap();
    let path_to = sim.map().pick_path_ground(30_000, 30_000).unwrap();
    apply(
        &mut sim,
        &[WorldCommand::MapMakeWalkingPath {
            from: path_from,
            to: path_to,
            control: None,
        }],
    );
    let path = sim
        .read::<CommandOutcomes>()
        .walking_path(0)
        .unwrap()
        .unwrap();

    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert!(sim.map().get(path).is_none());
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert!(
        sim.map().get(id).is_some(),
        "{:?}",
        sim.read::<CommandOutcomes>().rejections_for(0)
    );
    assert_eq!(sim.map().get(lane).unwrap().speed_limit, upgraded);
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert_eq!(sim.map().get(lane).unwrap().speed_limit, initial_speed);
}

#[test]
fn construction_history_restores_roundabout_geometry() {
    use crate::map::{LightPolicy, RoundaboutPolicy, TurnPolicy};

    let mut sim = flat_city();
    let positions = [
        vec3(400.0, 400.0, 0.0),
        vec3(160.0, 400.0, 0.0),
        vec3(650.0, 400.0, 0.0),
        vec3(400.0, 650.0, 0.0),
    ];
    let links = (1..4)
        .map(|index| (0, index, None, LanePatternBuilder::default().build()))
        .collect();
    apply(
        &mut sim,
        &[WorldCommand::MapMakeMultipleConnections(
            positions.into_iter().map(MapProject::ground).collect(),
            links,
        )],
    );
    let junction = sim
        .map()
        .intersections()
        .values()
        .find(|inter| inter.roads.len() == 3)
        .unwrap()
        .id;
    let policy = RoundaboutPolicy { radius: 24.0 };
    let turn = TurnPolicy {
        roundabout: Some(policy),
        ..TurnPolicy::default()
    };
    let convert = |quote| WorldCommand::MapConvertRoundabout {
        inter: junction,
        turn,
        light: LightPolicy::default(),
        force: false,
        quote,
    };
    let quote = convert(None).preview(&sim).unwrap().roundabout_quote;
    assert!(quote.is_some());
    // Even an earlier paid command must not authorize an unquoted conversion.
    let site = sim.map_mut().build_special_building(
        &geom::OBB::new(geom::vec2(210.0, 210.0), geom::Vec2::X, 4.0, 4.0),
        crate::map::BuildingKind::House,
        prototypes::BuildingGen::NoWalkway { door_pos: geom::Vec2::ZERO },
        None, None,
    ).unwrap();
    sim.write::<crate::map_dynamic::BuildingInfos>().insert(site);
    let demolition = WorldCommand::MapStartDemolition {
        site, quote: crate::souls::demolition::demolition_quote(&sim, site).unwrap().quote,
    };
    apply(&mut sim, &[demolition, convert(None)]);
    assert!(sim.read::<CommandOutcomes>().rejections_for(0).is_empty());
    assert_eq!(sim.read::<CommandOutcomes>().rejections_for(1)[0].1, Rejection::StaleRoadQuote);
    assert!(!sim.map().get(junction).unwrap().is_roundabout());
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert_eq!(sim.map().get(site).unwrap().kind, crate::map::BuildingKind::House);
    apply(&mut sim, &[convert(quote)]);
    let roundabout = |sim: &Simulation| sim.map().get(junction).unwrap().turn_policy.roundabout;
    assert_eq!(roundabout(&sim), Some(policy));
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert_eq!(roundabout(&sim), None);
    apply(&mut sim, &[WorldCommand::RedoConstruction]);
    assert_eq!(roundabout(&sim), Some(policy));
}

#[test]
fn construction_history_refuses_stationary_train() {
    use crate::transportation::train::TrainReservations;
    use prototypes::RollingStockID;

    let mut sim = flat_city();
    let WorldCommand::MapMakeConnection { from, to, .. } = road(100.0, 480.0) else {
        unreachable!();
    };
    apply(
        &mut sim,
        &[WorldCommand::MapMakeConnection {
            from,
            to,
            inter: None,
            pat: LanePatternBuilder::new().rail(true).build(),
        }],
    );
    let lane = sim
        .map()
        .lanes()
        .values()
        .find(|lane| lane.kind.is_rail())
        .unwrap()
        .id;
    let spawn = WorldCommand::SpawnTrain {
        wagons: vec![RollingStockID::new("locomotive")],
        lane,
        dist: 90.0,
    };
    sim.apply_commands([&spawn]);
    assert_eq!(sim.world().trains.len(), 1);
    let traverse = crate::map::TraverseKind::Lane(lane);
    for advance in [false, true] {
        if advance {
            sim.tick(&mut Simulation::schedule(), []);
        }
        assert!(!sim.read::<TrainReservations>().localisations[&traverse].is_empty());
        apply(&mut sim, &[WorldCommand::UndoConstruction]);
        assert_eq!(
            sim.read::<CommandOutcomes>().rejections_for(0),
            &[("UndoConstruction", Rejection::ConstructionTrafficInUse)]
        );
        assert!(sim.map().get(lane).is_some());
    }
}

#[test]
fn construction_history_redo_checks_stationary_trains_and_junction_claims() {
    use crate::transportation::train::TrainReservations;
    use prototypes::RollingStockID;

    let mut sim = flat_city();
    let WorldCommand::MapMakeConnection { from, to, .. } = road(100.0, 480.0) else {
        unreachable!();
    };
    apply(
        &mut sim,
        &[WorldCommand::MapMakeConnection {
            from,
            to,
            inter: None,
            pat: LanePatternBuilder::new().rail(true).build(),
        }],
    );
    let (road, lane, junction) = {
        let map = sim.map();
        let lane = map
            .lanes()
            .values()
            .find(|lane| lane.kind.is_rail())
            .unwrap();
        (lane.parent, lane.id, lane.src)
    };
    apply(&mut sim, &[WorldCommand::MapRemoveRoad(road)]);
    assert!(sim.map().get(lane).is_none());
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert!(sim.map().get(lane).is_some());
    sim.apply_commands([&WorldCommand::SpawnTrain {
        wagons: vec![RollingStockID::new("locomotive")],
        lane,
        dist: 90.0,
    }]);
    let train = sim.world().trains.keys().next().unwrap();
    assert_redo_traffic_blocked(&mut sim);

    // Isolate the junction guard from physical lane occupancy.
    {
        let mut reservations = sim.write::<TrainReservations>();
        reservations.localisations.clear();
        reservations.reservations.insert(junction, train);
    }
    assert!(sim.world().trains[train].it.get_travers().is_none());
    assert_redo_traffic_blocked(&mut sim);
    assert!(sim.map().get(junction).is_some());
    assert!(sim.map().get(lane).is_some());
}

fn assert_redo_traffic_blocked(sim: &mut Simulation) {
    apply(sim, &[WorldCommand::RedoConstruction]);
    assert_eq!(
        sim.read::<CommandOutcomes>().rejections_for(0),
        &[("RedoConstruction", Rejection::ConstructionTrafficInUse)]
    );
}

#[test]
fn construction_history_mixed_batch_redo_charges_only_the_road() {
    use prototypes::RollingStockID;

    let mut sim = flat_city();
    let WorldCommand::MapMakeConnection { from, to, .. } = road(100.0, 480.0) else {
        unreachable!();
    };
    sim.apply_commands([&WorldCommand::MapMakeConnection {
        from,
        to,
        inter: None,
        pat: LanePatternBuilder::new().rail(true).build(),
    }]);
    let lane = sim
        .map()
        .lanes()
        .values()
        .find(|lane| lane.kind.is_rail())
        .unwrap()
        .id;
    let start = sim.read::<Government>().money;
    let road_edit = road(550.0, 750.0);
    let road_cost = road_edit.validate_and_price(&sim).unwrap();
    apply(
        &mut sim,
        &[
            road_edit,
            WorldCommand::SpawnTrain {
                wagons: vec![RollingStockID::new("locomotive")],
                lane,
                dist: 90.0,
            },
        ],
    );
    let paid = sim.read::<Government>().money;
    assert!(start - paid > road_cost);
    assert_eq!(sim.world().trains.len(), 1);
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert_eq!(sim.map().roads().len(), 1);
    assert_eq!(sim.read::<Government>().money, paid);
    apply(&mut sim, &[WorldCommand::RedoConstruction]);
    assert_eq!(sim.map().roads().len(), 2);
    assert_eq!(sim.world().trains.len(), 1);
    assert_eq!(sim.read::<Government>().money, paid - road_cost);
}

#[test]
fn construction_history_mixed_batch_preserves_parking_policy() {
    use crate::map::building_parking::{parking_entrance_near, GarageKind};

    let mut sim = flat_city();
    apply(&mut sim, &[road(75.0, 400.0)]);
    let entrance = parking_entrance_near(&sim.map(), vec3(150.0, 119.0, 0.0)).unwrap();
    apply(
        &mut sim,
        &[WorldCommand::MapPlaceParkingGarage {
            kind: GarageKind::MultiStorey,
            entrance,
        }],
    );
    let garage = sim
        .read::<CommandOutcomes>()
        .parking_garage(0)
        .unwrap()
        .unwrap();
    apply(
        &mut sim,
        &[
            road(500.0, 740.0),
            WorldCommand::SetBuildingParkingOpen {
                building: garage,
                open: false,
            },
        ],
    );
    assert!(!sim.building_parking(garage).unwrap().open);
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert_eq!(sim.map().roads().len(), 1);
    assert!(!sim.building_parking(garage).unwrap().open);
    apply(&mut sim, &[WorldCommand::RedoConstruction]);
    assert_eq!(sim.map().roads().len(), 2);
    assert!(!sim.building_parking(garage).unwrap().open);
}

#[test]
fn construction_history_preserves_unrelated_growth_and_renders_locally() {
    use crate::map::{SubscriberChunkID, UpdateType};

    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(8, 6042).unwrap();
    let mut city_roads = Vec::new();
    for row in 0..14 {
        for col in 0..16 {
            let at = |x| MapProject::ground(vec3(x, 100.0 + row as f32 * 255.0, 0.0));
            let x = 70.0 + col as f32 * 240.0;
            city_roads.push(WorldCommand::MapMakeConnection {
                from: at(x),
                to: at(x + 150.0),
                inter: None,
                pat: LanePatternBuilder::default().build(),
            });
        }
    }
    for batch in city_roads.chunks(32) {
        sim.apply_commands(batch);
    }
    let baseline = sim.map().roads().len();
    assert_eq!(baseline, city_roads.len());
    let lot = sim.map().lots().keys().next().unwrap();
    let local_edit = WorldCommand::MapMakeConnection {
        from: MapProject::ground(vec3(3160.0, 3800.0, 0.0)),
        to: MapProject::ground(vec3(3450.0, 3800.0, 0.0)),
        inter: None,
        pat: LanePatternBuilder::default().build(),
    };
    apply(&mut sim, std::slice::from_ref(&local_edit));
    assert_eq!(sim.map().roads().len(), baseline + 1);
    let mut isolated = Simulation::new_authored_flat(8, 6042).unwrap();
    apply(&mut isolated, &[local_edit]);
    let city_bytes = sim.construction_history.retained_bytes();
    let isolated_bytes = isolated.construction_history.retained_bytes();
    assert!(isolated_bytes > 0);
    // Generational IDs can differ in encoded size. The same geometry retains comparable bytes.
    assert!(
        city_bytes <= isolated_bytes * 2,
        "{city_bytes} vs {isolated_bytes}"
    );
    sim.apply_commands([&WorldCommand::MapBuildHouse(lot)]);
    let house = sim.map().buildings().keys().next().unwrap();
    sim.tick(&mut Simulation::schedule(), []);
    let mut sub = sim.map().subscribers.subscribe(UpdateType::all());

    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert_eq!(sim.map().roads().len(), baseline);
    assert!(sim.map().get(house).is_some());
    assert!(!sub.take_cleared());
    let chunks: Vec<_> = sub.take_updated_chunks().collect();
    assert_eq!(chunks, [SubscriberChunkID::new(geom::vec2(3300.0, 3800.0))]);
    apply(&mut sim, &[WorldCommand::RedoConstruction]);
    assert_eq!(sim.map().roads().len(), baseline + 1);
    assert!(sim.map().get(house).is_some());
}

fn park(sim: &mut Simulation) -> crate::map::BuildingID {
    use crate::map::BuildingKind;
    use geom::{vec2, Vec2, OBB};
    use prototypes::GoodsCompanyID;

    let road = sim.map().roads().keys().next().unwrap();
    let proto = GoodsCompanyID::new("park");
    apply(
        sim,
        &[WorldCommand::MapBuildSpecialBuilding {
            pos: OBB::new(vec2(150.0, 125.0), Vec2::Y, 15.0, 15.0),
            kind: BuildingKind::GoodsCompany(proto),
            gen: proto.prototype().bgen,
            zone: None,
            connected_road: Some(road),
        }],
    );
    sim.map().buildings().keys().next().unwrap()
}

fn move_park(sim: &Simulation, building: crate::map::BuildingID) -> WorldCommand {
    WorldCommand::MoveBuilding {
        building,
        destination: crate::world_command::BuildingMove::Site {
            center: geom::vec2(270.0, 120.0),
            facing: geom::Vec2::X,
            frontage: sim.map().roads().keys().next(),
        },
    }
}

#[test]
fn construction_history_moves_an_owned_park() {
    use crate::map_dynamic::BuildingInfos;

    let mut sim = flat_city();
    apply(&mut sim, &[road(75.0, 400.0)]);
    let site = park(&mut sim);
    sim.tick(&mut Simulation::schedule(), []);
    let owner = sim.read::<BuildingInfos>().owner(site).unwrap();
    let original = sim.map().get(site).unwrap().obb.center();

    let relocate = move_park(&sim, site);
    apply(&mut sim, &[relocate]);
    assert!(sim.read::<CommandOutcomes>().rejections_for(0).is_empty());
    assert_eq!(sim.read::<BuildingInfos>().owner(site), Some(owner));
    assert_ne!(sim.map().get(site).unwrap().obb.center(), original);

    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert_eq!(sim.map().get(site).unwrap().obb.center(), original);
    assert_eq!(sim.read::<BuildingInfos>().owner(site), Some(owner));

    apply(&mut sim, &[WorldCommand::RedoConstruction]);
    assert_ne!(sim.map().get(site).unwrap().obb.center(), original);
    assert_eq!(sim.read::<BuildingInfos>().owner(site), Some(owner));
}

#[test]
fn construction_history_moves_a_staffed_fire_station_with_its_trucks() {
    use crate::map_dynamic::BuildingInfos;
    use crate::souls::desire::{Work, WorkKind};
    use crate::souls::goods_company::company_soul;
    use crate::souls::human::spawn_human;
    use crate::souls::service_dispatch::service_station;
    use crate::transportation::Location;
    use crate::world_command::BuildingMove;
    use crate::SoulID;

    let (mut test, site) = super::p9_fire::fire_station_on_parking_loop();
    let frontage = test
        .g
        .map()
        .roads()
        .values()
        .find(|road| road.points().first().y == 410.0 && road.points().last().y == 410.0)
        .unwrap()
        .id;
    let owner = company_soul(
        &mut test.g,
        site,
        prototypes::GoodsCompanyID::new("fire-station"),
    )
    .unwrap();
    let SoulID::GoodsCompany(company) = owner else {
        unreachable!()
    };
    let home = test.build_house_near(geom::vec2(185.0, 435.0));
    let employee = spawn_human(&mut test.g, home).unwrap();
    test.g.world.edit_human(employee, |human| {
        human.work = Some(Work::new(site, WorkKind::Worker, 0.0));
        human.location = Location::Building(site);
    });
    super::staff(&mut test.g, company, employee);
    {
        let mut infos = test.g.write::<BuildingInfos>();
        infos.get_out(home, SoulID::Human(employee));
        infos.get_in(site, SoulID::Human(employee));
    }
    let trucks = |sim: &Simulation| -> Vec<_> {
        service_station(sim, site)
            .unwrap()
            .units
            .into_iter()
            .map(|unit| unit.truck)
            .collect()
    };
    let original_trucks = trucks(&test.g);
    assert_eq!(original_trucks.len(), 2);
    let bays = |sim: &Simulation| -> Vec<_> {
        original_trucks
            .iter()
            .map(|&truck| sim.world.vehicles[truck].trans.pos)
            .collect()
    };
    let old_bays = bays(&test.g);
    let old_door = test.g.map().get(site).unwrap().door_pos;
    let command = WorldCommand::MoveBuilding {
        building: site,
        destination: BuildingMove::Site {
            center: geom::vec2(220.0, 378.0),
            facing: -geom::Vec2::Y,
            frontage: Some(frontage),
        },
    };
    apply(&mut test.g, &[command]);
    assert_eq!(test.g.read::<CommandOutcomes>().rejections_for(0), []);
    let new_bays = bays(&test.g);
    let new_door = test.g.map().get(site).unwrap().door_pos;
    assert!(old_bays.iter().zip(&new_bays).all(|(old, new)| old != new));
    assert_ne!(old_door, new_door);
    let check = |sim: &Simulation, expected_bays: &[geom::Vec3], door| {
        assert_eq!(trucks(sim), original_trucks);
        assert_eq!(bays(sim), expected_bays);
        assert_eq!(sim.read::<BuildingInfos>().owner(site), Some(owner));
        assert!(sim
            .read::<BuildingInfos>()
            .get(site)
            .unwrap()
            .inside
            .contains(&SoulID::Human(employee)));
        assert_eq!(sim.world.companies[company].workers.0, [employee]);
        let worker = &sim.world.humans[employee];
        assert_eq!(worker.location, Location::Building(site));
        assert_eq!(worker.trans.pos, door);
        assert_eq!(worker.work.as_ref().unwrap().workplace, site);
    };
    check(&test.g, &new_bays, new_door);
    apply(&mut test.g, &[WorldCommand::UndoConstruction]);
    check(&test.g, &old_bays, old_door);
    apply(&mut test.g, &[WorldCommand::RedoConstruction]);
    check(&test.g, &new_bays, new_door);
}

#[test]
fn construction_history_recording_does_not_detach_the_road_store() {
    let mut sim = flat_city();
    apply(&mut sim, &[road(75.0, 400.0), road(500.0, 750.0)]);
    let (edited, other) = {
        let map = sim.map();
        let mut roads = map.roads().keys();
        (roads.next().unwrap(), roads.next().unwrap())
    };
    let address = |sim: &Simulation| std::ptr::from_ref(sim.map().get(other).unwrap()) as usize;
    let before = address(&sim);
    apply(&mut sim, &[WorldCommand::MapRemoveRoad(edited)]);
    assert!(sim.map().get(edited).is_none());
    assert_eq!(address(&sim), before);
}

#[test]
fn construction_history_moves_and_rotates_a_vacant_park() {
    use crate::souls::demolition::demolition_quote;

    let mut sim = flat_city();
    apply(&mut sim, &[road(75.0, 400.0)]);
    let original = park(&mut sim);
    let footprint = sim.map().get(original).unwrap().obb;
    let relocate = move_park(&sim, original);
    apply(&mut sim, &[relocate]);
    assert!(sim.read::<CommandOutcomes>().rejections_for(0).is_empty());
    let at = sim.map().get(original).unwrap().obb;
    assert!(at.center().is_close(geom::vec2(270.0, 120.0), 0.01));
    assert!(at.axis()[1].normalize().is_close(geom::Vec2::X, 0.01));

    let paid = sim.read::<Government>().money;
    let quote = demolition_quote(&sim, original).unwrap().quote.price;
    assert!(quote > prototypes::Money::ZERO);
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert_eq!(
        sim.map().get(original).unwrap().obb.corners,
        footprint.corners
    );
    assert_eq!(sim.read::<Government>().money, paid - quote);
    let paid = sim.read::<Government>().money;
    let quote = demolition_quote(&sim, original).unwrap().quote.price;
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert!(sim.map().get(original).is_none());
    assert_eq!(sim.read::<Government>().money, paid - quote);
}

#[test]
fn construction_history_occupied_demolition_leaves_earlier_entries() {
    use crate::map_dynamic::BuildingInfos;
    use crate::souls::demolition::{demolition_quote, demolition_status};

    let mut sim = flat_city();
    apply(&mut sim, &[road(100.0, 340.0)]);
    let lot = sim.map().lots().keys().next().unwrap();
    apply(&mut sim, &[WorldCommand::MapBuildHouse(lot)]);
    let site = sim.map().buildings().keys().next().unwrap();
    apply(&mut sim, &[road(500.0, 740.0)]);
    sim.write::<BuildingInfos>()
        .add_resident(site, crate::SoulID::Human(crate::HumanID::default()));
    let quote = demolition_quote(&sim, site).unwrap().quote;
    apply(
        &mut sim,
        &[WorldCommand::MapStartDemolition { site, quote }],
    );
    assert!(demolition_status(&sim, site).is_some());
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert_eq!(
        sim.read::<CommandOutcomes>().rejections_for(0),
        &[("UndoConstruction", Rejection::ConstructionSiteInUse)]
    );
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert_eq!(sim.map().roads().len(), 1);
    assert!(demolition_status(&sim, site).is_some());
}

#[test]
fn construction_history_reports_an_undo_queued_with_a_new_edit() {
    let mut sim = flat_city();
    apply(&mut sim, &[road(100.0, 340.0)]);
    apply(
        &mut sim,
        &[WorldCommand::UndoConstruction, road(500.0, 740.0)],
    );
    assert_eq!(
        format!("{:?}", sim.read::<CommandOutcomes>().rejections_for(0)),
        "[(\"UndoConstruction\", ConstructionStepRequiresSeparateBatch)]"
    );
    assert_eq!(sim.map().roads().len(), 2);
}

#[test]
fn construction_history_move_uses_shared_work_before_authorizing_source() {
    use crate::map::{
        GatewayRole, LandDenial, LandOwnership, OwnedTileRect, ProtectedRoot, TileExtent,
    };
    use crate::world_command::PrepareBudget;

    let mut sim = flat_city();
    apply(&mut sim, &[road(75.0, 400.0)]);
    let site = park(&mut sim);
    let extent = TileExtent {
        width: 4,
        height: 4,
    };
    let owned = OwnedTileRect::centered(extent);
    let protected = [ProtectedRoot::Building(GatewayRole::Freight, site)]
        .into_iter()
        .collect();
    sim.map_mut()
        .install_land_ownership(LandOwnership::tiled(extent, owned, protected).unwrap());

    let command = move_park(&sim, site);
    let result = command.prepare_single(&sim, &mut PrepareBudget::for_preview(0));
    assert!(
        matches!(result, Err(Rejection::LandDenied(LandDenial::WorkLimit))),
        "depleted batch must stop before checking land authority, got {:?}",
        result.err()
    );
    let result = command.prepare_single(&sim, &mut PrepareBudget::for_preview(64));
    assert!(matches!(
        result,
        Err(Rejection::LandDenied(LandDenial::ProtectedGateway))
    ));
    assert!(sim.map().get(site).is_some());
}

/// Item 4 (PI-UX-ROADS-ZONES-4): a zoned house near a corner of an ordinary
/// four-arm junction blocks the plain conversion, but a staged batch that
/// demolishes it with MapStartDemolition and converts in the same batch
/// applies and undoes as one step.
#[test]
fn roundabout_staged_demolition_and_convert_undo_as_one_step() {
    use crate::map::{BuildingKind, RoundaboutPolicy};
    use crate::souls::demolition;
    use geom::{vec2, OBB, Vec2};
    use prototypes::BuildingGen;
    use super::TestCtx;

    let ctx = TestCtx::new();
    let center = vec3(250.0, 300.0, 0.0);
    for end in [
        vec3(410.0, 300.0, 0.0),
        vec3(250.0, 470.0, 0.0),
        vec3(100.0, 300.0, 0.0),
        vec3(250.0, 150.0, 0.0),
    ] {
        ctx.build_roads(&[center, end]);
    }
    let (junction, mut turn, light) = {
        let map = ctx.g.map();
        let joint = map
            .intersections()
            .values()
            .find(|joint| joint.pos.xy() == center.xy())
            .expect("the new four-arm junction sits at the authored center");
        assert_eq!(joint.roads.len(), 4);
        (joint.id, joint.turn_policy, joint.light_policy)
    };
    // A house inside the ring, at the exact geometry the item-3 force-clear
    // test proves the clearance scan sees.
    let house = {
        let mut map = ctx.g.map_mut();
        map.build_special_building(
            &OBB::new(vec2(262.0, 312.0), Vec2::X, 4.0, 4.0),
            BuildingKind::House,
            BuildingGen::NoWalkway {
                door_pos: Vec2::ZERO,
            },
            None,
            None,
        )
        .expect("a house goes up inside the ring")
    };
    ctx.g
        .write::<crate::map_dynamic::BuildingInfos>()
        .insert(house);
    turn.roundabout = Some(RoundaboutPolicy {
        radius: RoundaboutPolicy::min_radius(4).unwrap(),
    });
    let convert = |force, quote| WorldCommand::MapConvertRoundabout {
        inter: junction,
        turn,
        light,
        force,
        quote,
    };
    // The zoned house blocks the plain conversion...
    let plain = convert(false, None).preview(&ctx.g);
    assert!(
        matches!(plain, Err(Rejection::BuildingOverlap)),
        "the ring-zoned house blocks the plain conversion: {plain:?}"
    );
    // ...yet a force preview lists it as clearable, which is what lets the
    // road tool stage its demolition alongside the conversion.
    let preview = convert(true, None).preview(&ctx.g).unwrap();
    assert!(preview.clearance.buildings.contains(&house));

    // Demolish + convert in one batch: both accepted, the house starts its
    // demolition and the junction becomes a roundabout.
    let quote = demolition::demolition_quote(&ctx.g, house)
        .expect("the ring house quotes for demolition")
        .quote;
    let mut sim = ctx.g;
    apply(
        &mut sim,
        &[
            WorldCommand::MapStartDemolition {
                site: house,
                quote,
            },
            convert(false, None),
        ],
    );
    let (apply_ok, rejections_msg, accepted) = {
        let outcomes = sim.read::<CommandOutcomes>();
        (
            outcomes.rejections_for(0).is_empty(),
            format!("{:?}", outcomes.rejections_for(0)),
            outcomes.accepted.clone(),
        )
    };
    assert!(
        apply_ok,
        "staged demolition + conversion must apply: {rejections_msg}"
    );
    assert_eq!(accepted, [0, 1]);
    assert!(sim.map().get(junction).unwrap().is_roundabout());
    assert!(demolition::demolition_status(&sim, house)
        .is_some_and(|view| view.phase.is_some()));

    // One undo step restores the house and the ordinary junction; redo
    // stages the batch again.
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert!(matches!(
        sim.map().get(house).unwrap().kind,
        BuildingKind::House
    ));
    assert!(demolition::demolition_status(&sim, house).is_none());
    assert!(!sim.map().get(junction).unwrap().is_roundabout());
    apply(&mut sim, &[WorldCommand::RedoConstruction]);
    assert!(sim.map().get(junction).unwrap().is_roundabout());
    assert!(demolition::demolition_status(&sim, house)
        .is_some_and(|view| view.phase.is_some()));
}

/// Item 4: a service building inside the ring keeps blocking the conversion
/// with a clear reason, even when force is offered; the tool must never stage
/// its demolition.
#[test]
fn roundabout_refuses_a_service_building_inside_the_ring() {
    use crate::map::{BuildingKind, RoundaboutPolicy};
    use geom::{vec2, OBB, Vec2};
    use prototypes::BuildingGen;
    use super::TestCtx;

    let ctx = TestCtx::new();
    let center = vec3(250.0, 300.0, 0.0);
    for end in [
        vec3(410.0, 300.0, 0.0),
        vec3(250.0, 470.0, 0.0),
        vec3(100.0, 300.0, 0.0),
        vec3(250.0, 150.0, 0.0),
    ] {
        ctx.build_roads(&[center, end]);
    }
    let (junction, mut turn, light) = {
        let map = ctx.g.map();
        let joint = map
            .intersections()
            .values()
            .find(|joint| joint.pos.xy() == center.xy())
            .expect("the new four-arm junction sits at the authored center");
        assert_eq!(joint.roads.len(), 4);
        (joint.id, joint.turn_policy, joint.light_policy)
    };
    let site = ctx
        .g
        .map_mut()
        .build_special_building(
            &OBB::new(vec2(262.0, 312.0), Vec2::X, 4.0, 4.0),
            BuildingKind::ExternalTrading,
            BuildingGen::NoWalkway {
                door_pos: Vec2::ZERO,
            },
            None,
            None,
        )
        .expect("a service building goes up beside the junction");
    ctx.g
        .write::<crate::map_dynamic::BuildingInfos>()
        .insert(site);

    turn.roundabout = Some(RoundaboutPolicy {
        radius: RoundaboutPolicy::min_radius(4).unwrap(),
    });
    let convert = |force, quote| WorldCommand::MapConvertRoundabout {
        inter: junction,
        turn,
        light,
        force,
        quote,
    };
    let plain = convert(false, None).preview(&ctx.g);
    assert!(
        matches!(plain, Err(Rejection::BuildingOverlap)),
        "the service building blocks the plain conversion: {plain:?}"
    );
    let forced = convert(true, None).preview(&ctx.g);
    assert!(
        matches!(forced, Err(Rejection::ProtectedPlacementBuilding)),
        "the service building keeps blocking even under force: {forced:?}"
    );
    assert!(ctx.g.map().get(site).is_some());
    assert!(!ctx.g.map().get(junction).unwrap().is_roundabout());
}

fn grow_house(sim: &mut Simulation, lot: crate::map::LotID) -> crate::map::BuildingID {
    use crate::map::{Density, ZoneCell, ZoneKind};
    let zone = ZoneCell { kind: ZoneKind::Residential, density: Density::Medium };
    let id = sim.place_zoned_growable(lot, zone).unwrap().building;
    assert!(sim.map().get(id).unwrap().development().is_some());
    id
}

// Replay the recorded batches on the same authored fixture. Growth in these small
// fixtures is seeded directly, outside the command stream.
fn replay_edits(sim: &mut Simulation, mut playback: Simulation, edit: WorldCommand) {
    use common::saveload::{Bincode, Encoder};
    sim.write::<Replay>().enabled = true;
    let start = sim.read::<Replay>().command_count();
    for command in [edit, WorldCommand::UndoConstruction, WorldCommand::RedoConstruction] {
        let before = sim.read::<Replay>().command_count();
        apply(sim, &[command]);
        let replay: Replay = Bincode::decode(&Bincode::encode(&*sim.read::<Replay>()).unwrap()).unwrap();
        assert_eq!(replay.command_count(), before + 2);
        playback.apply_commands(replay.commands(before..replay.command_count()));
        for city in [&*sim, &playback] {
            let outcomes = city.read::<CommandOutcomes>();
            assert!(outcomes.rejections_for(0).is_empty(), "{:?}", outcomes.rejections_for(0));
        }
        assert_eq!(sim.hashes(), playback.hashes());
    }
    assert_eq!(sim.read::<Replay>().command_count(), start + 6);
}

fn road_house_fixture() -> (Simulation, crate::map::BuildingID) {
    let mut city = flat_city();
    apply(&mut city, &[road(100.0, 340.0)]);
    let lot = city.map().lots().keys().next().unwrap();
    let house = grow_house(&mut city, lot);
    (city, house)
}

#[test]
fn replacement_auto_abandonment_quote_undo_replay() {
    use crate::souls::demolition::{demolition_quote, demolition_status};
    let (mut active, house) = road_house_fixture();
    let (mut sim, _) = road_house_fixture();
    let (playback, _) = road_house_fixture();
    for city in [&sim, &playback] {
        assert!(city.map_mut().mark_growable_abandoned(house, 0));
    }
    let quote = demolition_quote(&sim, house).unwrap().quote;
    let edit = WorldCommand::MapStartDemolition { site: house, quote };
    apply(&mut active, std::slice::from_ref(&edit));
    assert_eq!(active.read::<CommandOutcomes>().rejections_for(0),
        &[("MapStartDemolition", Rejection::StaleDemolitionQuote)]);
    assert!(demolition_status(&active, house).is_none());
    replay_edits(&mut sim, playback, edit);
    assert!(demolition_status(&sim, house).unwrap().phase.is_some());
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert!(sim.map().get(house).unwrap().is_abandoned_growable());
    assert!(demolition_status(&sim, house).is_none());
}

#[test]
fn construction_history_undo_road_split_restores_curb_bays() {
    let mut city = flat_city();
    apply(&mut city, &[road(100., 700.)]);
    let road = city.map().roads().keys().next().unwrap();
    let curb_bays = |sim: &Simulation| {
        let map = sim.map();
        map.roads()[road]
            .lanes_iter()
            .flat_map(|(lane, _)| map.apron_spots(lane))
            .collect::<Vec<_>>()
    };
    let before = curb_bays(&city);
    assert!(!before.is_empty());
    let branch = WorldCommand::MapMakeConnection {
        from: MapProject::ground(vec3(350., 170., 0.)),
        to: MapProject {
            pos: vec3(350., 100., 0.),
            kind: ProjectKind::Road(road),
        },
        inter: None,
        pat: LanePatternBuilder::default().build(),
    };
    apply(&mut city, &[branch]);
    assert_eq!(city.map().roads().len(), 3);
    apply(&mut city, &[WorldCommand::UndoConstruction]);
    assert_eq!(city.map().roads().len(), 1);
    assert_eq!(before, curb_bays(&city));
}
