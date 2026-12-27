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

/// Yard dispatch is render-only: a `SetLotLayout` far away must not reach the
/// construction history and invalidate an unrelated paint batch (PI-LOTFILL-R2-f item 1).
#[test]
fn yard_layout_dispatch_does_not_block_unrelated_paint_undo() {
    use crate::map::{
        Density, LanePatternBuilder, LotLayout, MapProject, SubscriberChunkID, ZoneGrid, ZoneKind,
    };
    use geom::{vec2, Vec2, OBB};

    super::init_test_simulation();
    // A 2 km x 2 km authored map: two diagonal streets put lots in the
    // (0,0) and (1,1) subscriber chunks, while the paint sits in the lot-free
    // chunk (0,1) between them.
    let mut sim = Simulation::new_authored_flat(4, 6042).unwrap();
    let street = |x: f32, y: f32| WorldCommand::MapMakeConnection {
        from: MapProject {
            pos: vec3(x, y, 0.0),
            kind: ProjectKind::Ground,
        },
        to: MapProject {
            pos: vec3(x + 60.0, y, 0.0),
            kind: ProjectKind::Ground,
        },
        inter: None,
        pat: LanePatternBuilder::default().build(),
    };
    apply(&mut sim, &[street(100.0, 200.0), street(1500.0, 1500.0)]);
    let paint_pos = vec2(500.0, 1300.0);
    let far_pos = vec2(1530.0, 1500.0);
    assert_ne!(
        SubscriberChunkID::new(paint_pos),
        SubscriberChunkID::new(far_pos),
        "the paint and the far layout change must sit in different subscriber chunks"
    );
    apply(
        &mut sim,
        &[WorldCommand::ZonePaint {
            area: OBB::new(paint_pos, Vec2::X, 40.0, 40.0),
            kind: Some(ZoneKind::Residential),
            density: Density::Low,
        }],
    );
    let painted = sim.read::<ZoneGrid>().cells().clone();
    assert!(!painted.is_empty());
    // A layout change regenerates every lot and dispatches Yard over the
    // bounding rectangle of all lots, which spans the paint's chunk. That
    // dispatch is render-only and must not touch the construction history.
    apply(&mut sim, &[WorldCommand::SetLotLayout(LotLayout::Uniform)]);
    assert_eq!(
        sim.read::<ZoneGrid>().cells(),
        &painted,
        "a layout change must not touch zone cells"
    );
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert!(
        sim.read::<ZoneGrid>().cells().is_empty(),
        "an unrelated far-away SetLotLayout blocked the paint undo"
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
    let site = sim
        .map_mut()
        .build_special_building(
            &geom::OBB::new(geom::vec2(210.0, 210.0), geom::Vec2::X, 4.0, 4.0),
            crate::map::BuildingKind::House,
            prototypes::BuildingGen::NoWalkway {
                door_pos: geom::Vec2::ZERO,
            },
            None,
            None,
        )
        .unwrap();
    sim.write::<crate::map_dynamic::BuildingInfos>()
        .insert(site);
    let demolition = WorldCommand::MapStartDemolition {
        site,
        quote: crate::souls::demolition::demolition_quote(&sim, site)
            .unwrap()
            .quote,
    };
    apply(&mut sim, &[demolition, convert(None)]);
    assert!(sim.read::<CommandOutcomes>().rejections_for(0).is_empty());
    assert_eq!(
        sim.read::<CommandOutcomes>().rejections_for(1)[0].1,
        Rejection::StaleRoadQuote
    );
    assert!(!sim.map().get(junction).unwrap().is_roundabout());
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert_eq!(
        sim.map().get(site).unwrap().kind,
        crate::map::BuildingKind::House
    );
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

fn ring_house_fixture(manual: bool) -> (Simulation, crate::map::BuildingID, WorldCommand) {
    use crate::map::RoundaboutPolicy;
    super::init_test_simulation();
    let mut city = Simulation::new_with_options(SimulationOptions {
        terrain_size: 1,
        save_replay: false,
        ..SimulationOptions::LEGACY
    });
    let center = vec3(250., 300., 0.);
    {
        let mut map = city.map_mut();
        let pattern = LanePatternBuilder::default().build();
        let (id, _) = map
            .make_connection(
                MapProject::ground(vec3(400., 300., 0.)),
                MapProject::ground(center),
                None,
                &pattern,
            )
            .unwrap();
        let joint = MapProject {
            pos: map.get(id).unwrap().pos,
            kind: ProjectKind::Intersection(id),
        };
        for end in [
            vec3(250., 450., 0.),
            vec3(100., 300., 0.),
            vec3(250., 150., 0.),
        ] {
            map.make_connection(joint, MapProject::ground(end), None, &pattern)
                .unwrap();
        }
    }
    let (inter, mut turn, light, lot) = {
        let map = city.map();
        let joint = map
            .intersections()
            .values()
            .find(|j| j.roads.len() == 4)
            .unwrap();
        let lot = map
            .lots()
            .values()
            .min_by_key(|lot| lot.shape.center().distance2(center.xy()) as i32)
            .unwrap();
        (joint.id, joint.turn_policy, joint.light_policy, lot.id)
    };
    let house = if manual {
        apply(&mut city, &[WorldCommand::MapBuildHouse(lot)]);
        let id = city
            .map()
            .buildings()
            .iter()
            .find(|(_, building)| building.kind == crate::map::BuildingKind::House)
            .expect("manually built house")
            .0;
        assert!(city.map().lot_origin(id).is_none());
        id
    } else {
        grow_house(&mut city, lot)
    };
    turn.roundabout = Some(RoundaboutPolicy {
        radius: RoundaboutPolicy::MAX_RADIUS,
    });
    let convert = WorldCommand::MapConvertRoundabout {
        inter,
        turn,
        light,
        force: false,
        quote: None,
    };
    (city, house, convert)
}

#[test]
fn polish_roundabout_waits_for_manual_house_demolition() {
    let (mut city, site, ring) = ring_house_fixture(true);
    assert_eq!(ring.preview(&city).unwrap_err(), Rejection::BuildingOverlap);
    let quote = crate::souls::demolition::demolition_quote(&city, site)
        .unwrap()
        .quote;
    apply(&mut city, &[WorldCommand::MapStartDemolition { site, quote }]);
    assert!(crate::souls::demolition::demolition_status(&city, site)
        .unwrap()
        .phase
        .is_some());
    assert_eq!(
        ring.preview(&city).unwrap_err(),
        Rejection::DemolitionInProgress
    );
}

#[test]
fn replacement_roundabout_quotes_clearance_undo_replay() {
    use crate::map::BuildingKind;
    let (mut sim, house, mut convert) = ring_house_fixture(false);
    let (playback, _, _) = ring_house_fixture(false);
    let preview = convert.preview(&sim).unwrap();
    assert!(preview.clearance.buildings.contains(&house));
    assert!(preview.cost > prototypes::Money::ZERO);
    let WorldCommand::MapConvertRoundabout { inter, quote, .. } = &mut convert else {
        unreachable!()
    };
    let junction = *inter;
    *quote = preview.roundabout_quote;
    assert!(quote.is_some());
    let balance = sim.read::<Government>().money;
    sim.write::<Government>().money = prototypes::Money::ZERO;
    apply(&mut sim, std::slice::from_ref(&convert));
    assert_eq!(
        sim.read::<CommandOutcomes>().rejections_for(0)[0].1,
        Rejection::InsufficientFunds
    );
    assert!(!sim.map().get(junction).unwrap().is_roundabout());
    assert_eq!(sim.map().get(house).unwrap().kind, BuildingKind::House);
    sim.write::<Government>().money = balance;
    replay_edits(&mut sim, playback, convert);
    assert!(sim.map().get(junction).unwrap().is_roundabout());
    assert!(sim.map().get(house).is_none());
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert_eq!(sim.map().get(house).unwrap().kind, BuildingKind::House);
    assert!(!sim.map().get(junction).unwrap().is_roundabout());
    reopen_and_continue(&mut sim);
}

/// Item 4: a service building inside the ring keeps blocking the conversion
/// with a clear reason, even when force is offered; the tool must never stage
/// its demolition.
#[test]
fn roundabout_refuses_a_service_building_inside_the_ring() {
    use super::TestCtx;
    use crate::map::{BuildingKind, RoundaboutPolicy};
    use geom::{vec2, Vec2, OBB};
    use prototypes::BuildingGen;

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
    let zone = ZoneCell {
        kind: ZoneKind::Residential,
        density: Density::Medium,
    };
    let id = sim.place_zoned_growable(lot, zone).unwrap().building;
    assert!(sim.map().get(id).unwrap().development().is_some());
    id
}

// Replay the recorded batches on the same authored fixture. Growth in these small
// fixtures is seeded directly, outside the command stream.
fn replay_edits(sim: &mut Simulation, mut playback: Simulation, edit: WorldCommand) {
    use common::saveload::{Bincode, Encoder};
    let original = sim.read::<Replay>().clone();
    sim.write::<Replay>().enabled = true;
    playback.write::<Replay>().enabled = true;
    let start = sim.read::<Replay>().command_count();
    for command in [
        edit,
        WorldCommand::UndoConstruction,
        WorldCommand::RedoConstruction,
    ] {
        let before = sim.read::<Replay>().command_count();
        apply(sim, &[command]);
        let replay: Replay =
            Bincode::decode(&Bincode::encode(&*sim.read::<Replay>()).unwrap()).unwrap();
        assert_eq!(replay.command_count(), before + 2);
        playback.apply_commands(replay.commands(before..replay.command_count()));
        for city in [&*sim, &playback] {
            let outcomes = city.read::<CommandOutcomes>();
            assert!(
                outcomes.rejections_for(0).is_empty(),
                "{:?}",
                outcomes.rejections_for(0)
            );
        }
        compare_cities(sim, &playback);
    }
    assert_eq!(sim.read::<Replay>().command_count(), start + 6);
    *sim.write::<Replay>() = original;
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
        crate::service_demand::ServiceDemand::enable(city);
        assert!(city.map_mut().mark_growable_abandoned(house, 0));
    }
    let quote = demolition_quote(&sim, house).unwrap().quote;
    let edit = WorldCommand::MapStartDemolition { site: house, quote };
    apply(&mut active, std::slice::from_ref(&edit));
    assert_eq!(
        active.read::<CommandOutcomes>().rejections_for(0),
        &[("MapStartDemolition", Rejection::StaleDemolitionQuote)]
    );
    assert!(demolition_status(&active, house).is_none());
    replay_edits(&mut sim, playback, edit);
    assert!(demolition_status(&sim, house).unwrap().phase.is_some());
    reopen(&sim);
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert!(sim.map().get(house).unwrap().is_abandoned_growable());
    assert!(demolition_status(&sim, house).is_none());
}

fn compare_cities(sim: &Simulation, other: &Simulation) {
    let a = sim.hashes();
    let b = other.hashes();
    for (name, value) in &a {
        assert_eq!(b.get(name), Some(value), "{name:?} differs");
    }
    assert_eq!(a, b);
}

fn reopen(sim: &Simulation) -> Simulation {
    let snapshot = sim
        .encode_slot(crate::SnapshotRevision::new(1))
        .unwrap()
        .into_snapshot_bytes();
    let restored = Simulation::load_compressed_snapshot(&snapshot, 64 * 1024 * 1024).unwrap();
    compare_cities(sim, &restored);
    restored
}

fn reopen_and_continue(sim: &mut Simulation) {
    let mut restored = reopen(sim);
    restored.tick(&mut Simulation::schedule(), []);
    sim.tick(&mut Simulation::schedule(), []);
    compare_cities(sim, &restored);
}

fn road_over(sim: &Simulation, house: crate::map::BuildingID) -> WorldCommand {
    let shape = sim.map().lot_origin(house).unwrap().shape;
    let center = shape.center();
    let side = (center.y - 100.).signum();
    let project = |distance| MapProject::ground(vec3(center.x, 100. + side * distance, 0.));
    WorldCommand::MapReplaceConnection {
        from: project(65.),
        to: project(19.),
        inter: None,
        pat: LanePatternBuilder::default().build(),
        quote: None,
    }
}

#[test]
fn replacement_prices_match_government_estimates() {
    let (sim, house) = road_house_fixture();
    let road = road_over(&sim, house);
    let (junction, _, ring) = ring_house_fixture(false);
    for (city, action) in [(&sim, road), (&junction, ring)] {
        let quoted = action.preview(city).unwrap().cost;
        assert!(quoted > prototypes::Money::ZERO);
        assert_eq!(Government::action_cost(&action, city), quoted);
    }
}

#[test]
fn replacement_road_combined_price_undo_replay_and_reopen() {
    let (mut sim, house) = road_house_fixture();
    let (playback, _) = road_house_fixture();
    for city in [&sim, &playback] {
        crate::service_demand::ServiceDemand::enable(city);
    }
    let mut edit = road_over(&sim, house);
    let preview = edit.preview(&sim).unwrap();
    let price = crate::souls::demolition::demolition_quote(&sim, house)
        .unwrap()
        .quote
        .price;
    assert!(preview.clearance.buildings.contains(&house));
    assert_eq!(preview.cost, preview.road_cost.unwrap().total() + price);
    let WorldCommand::MapReplaceConnection { quote, .. } = &mut edit else {
        unreachable!()
    };
    *quote = preview.replacement_quote;
    assert!(quote.is_some());
    let funds = sim.read::<Government>().money;
    replay_edits(&mut sim, playback, edit);
    assert_eq!(
        sim.read::<Government>().money,
        funds - preview.cost - preview.cost
    );
    assert!(sim.map().get(house).is_none());
    assert_eq!(sim.map().roads().len(), 2);
    reopen_and_continue(&mut sim);
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert_eq!(sim.map().roads().len(), 1);
    assert!(sim.map().get(house).unwrap().development().is_some());
    assert!(sim
        .read::<crate::souls::residence::Residences>()
        .by_building
        .contains_key(&house));
    reopen_and_continue(&mut sim);
}

#[test]
fn replacement_rejected_segment_keeps_its_house_and_prior_segment_is_undoable() {
    let (mut sim, house) = road_house_fixture();
    let mut edit = road_over(&sim, house);
    let terms = edit.preview(&sim).unwrap().replacement_quote.unwrap();
    let WorldCommand::MapReplaceConnection { quote, .. } = &mut edit else {
        unreachable!()
    };
    *quote = Some(terms ^ 1);
    let mut first = road(500., 700.);
    if let WorldCommand::MapMakeConnection { from, to, pat, .. } = first {
        first = WorldCommand::MapReplaceConnection {
            from,
            to,
            pat,
            inter: None,
            quote: None,
        };
        let terms = first.preview(&sim).unwrap().replacement_quote;
        if let WorldCommand::MapReplaceConnection { quote, .. } = &mut first {
            *quote = terms;
        }
    }
    let balance = sim.read::<Government>().money;
    let cost = first.preview(&sim).unwrap().cost;
    apply(&mut sim, &[first, edit]);
    assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
    assert_eq!(
        sim.read::<CommandOutcomes>().rejections_for(1)[0].1,
        Rejection::StaleRoadQuote
    );
    assert_eq!(sim.read::<Government>().money, balance - cost);
    assert_eq!(sim.map().roads().len(), 2);
    assert!(sim.map().get(house).unwrap().development().is_some());
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert_eq!(sim.map().roads().len(), 1);
    assert!(sim.map().get(house).unwrap().development().is_some());
}

/// A road with a grown house that has a driveway.
fn driveway_house_fixture() -> (
    Simulation,
    crate::map::BuildingID,
    crate::map::building_parking::BuildingParkingSummary,
) {
    use crate::map::{Density, ZoneCell, ZoneKind};
    let mut city = flat_city();
    apply(&mut city, &[road(100., 700.)]);
    let lots = city
        .map()
        .lots()
        .values()
        .filter(|lot| (200.0..600.0).contains(&lot.shape.center().x))
        .map(|lot| lot.id)
        .collect::<Vec<_>>();
    let (house, parking) = lots
        .into_iter()
        .find_map(|lot| {
            let home = city
                .place_zoned_growable(
                    lot,
                    ZoneCell {
                        kind: ZoneKind::Residential,
                        density: Density::Low,
                    },
                )
                .ok()?
                .building;
            Some((home, city.building_parking(home)?))
        })
        .expect("one low-density house has a driveway");
    (city, house, parking)
}

/// The edit with the quote a player accepts on the click.
fn quoted(sim: &Simulation, mut edit: WorldCommand) -> WorldCommand {
    let preview = edit.preview(sim).unwrap();
    match &mut edit {
        WorldCommand::MapReplaceConnection { quote, .. } => *quote = preview.replacement_quote,
        WorldCommand::MapConvertRoundabout { quote, .. } => *quote = preview.roundabout_quote,
        _ => unreachable!(),
    }
    edit
}

fn join_road(at: geom::Vec3, road: crate::map::RoadID, from_y: f32) -> WorldCommand {
    WorldCommand::MapReplaceConnection {
        from: MapProject::ground(vec3(at.x, from_y, 0.)),
        to: MapProject {
            pos: vec3(at.x, 100., 0.),
            kind: ProjectKind::Road(road),
        },
        inter: None,
        pat: LanePatternBuilder::default().build(),
        quote: None,
    }
}

fn assert_accepted(sim: &Simulation) {
    let outcomes = sim.read::<CommandOutcomes>();
    let refused = outcomes.rejections_for(0);
    assert!(refused.is_empty(), "{refused:?}");
}

/// The resident's car stands somewhere it can be driven from, and its place knows it.
fn assert_car_kept(sim: &Simulation, car: crate::VehicleID) {
    use crate::transportation::VehicleState;
    let actor = sim.world.vehicles.get(car).expect("the car is kept");
    match &actor.vehicle.state {
        VehicleState::Parked(spot) => assert_eq!(
            sim.read::<crate::map_dynamic::ParkingManagement>()
                .vehicle_claimant(spot.id()),
            Some(car)
        ),
        VehicleState::Driving => assert!(actor.collider.is_some()),
        // No curb left nearby: it waits beside the road until its owner drives off.
        VehicleState::ParkedOffRoad => assert!(actor.collider.is_none()),
        state => panic!("the car is left {state:?}"),
    }
}

/// A resident's parked car is no traffic: the road takes the house, the car goes to the curb.
#[test]
fn replacement_road_takes_a_lived_in_house_and_moves_its_car() {
    let fixture = || {
        let (mut sim, house, parking) = driveway_house_fixture();
        let human = crate::souls::human::spawn_human(&mut sim, house).unwrap();
        let car = sim.world.humans[human].router.personal_car.unwrap();
        (sim, house, parking, car)
    };
    let (mut sim, house, parking, car) = fixture();
    let (playback, ..) = fixture();
    assert_eq!(sim.building_parking(house).unwrap().occupied, 1);
    let center = sim.map().lot_origin(house).unwrap().shape.center();
    let side = (center.y - 100.).signum();
    let edit = join_road(
        parking.entrance_pos,
        parking.entrance.road,
        100. + side * 70.,
    );
    let preview = edit.preview(&sim).unwrap();
    assert!(preview.clearance.buildings.contains(&house));
    assert!(preview.clearance.parked_cars.contains(&car));
    let edit = quoted(&sim, edit);
    // The other residents of the fixture have nowhere to go, so the household leaves the
    // city after the edit. Its car has to be somewhere valid until then.
    let mut kept = fixture().0;
    apply(&mut kept, std::slice::from_ref(&edit));
    assert!(kept.map().get(house).is_none());
    if kept.world.vehicles.contains_key(car) {
        assert_car_kept(&kept, car);
    }
    reopen_and_continue(&mut kept);
    replay_edits(&mut sim, playback, edit);
    assert!(sim.map().get(house).is_none());
    reopen_and_continue(&mut sim);
}

/// The house beside a new junction stays. Its driveway closes if it no longer fits there.
#[test]
fn replacement_road_closes_the_driveway_beside_its_junction() {
    let (mut sim, house, parking) = driveway_house_fixture();
    let human = crate::souls::human::spawn_human(&mut sim, house).unwrap();
    let car = sim.world.humans[human].router.personal_car.unwrap();
    let center = sim.map().lot_origin(house).unwrap().shape.center();
    let side = (center.y - 100.).signum();
    // From the other side of the street, so the house itself is not in the way.
    let edit = join_road(
        parking.entrance_pos,
        parking.entrance.road,
        100. - side * 70.,
    );
    let preview = edit.preview(&sim).unwrap();
    assert!(!preview.clearance.buildings.contains(&house));
    assert!(preview.clearance.driveways.contains(&house));
    let edit = quoted(&sim, edit);
    apply(&mut sim, &[edit]);
    assert_accepted(&sim);
    assert_eq!(sim.map().roads().len(), 3);
    assert!(sim.map().get(house).is_some());
    assert!(sim.building_parking(house).is_none());
    assert_car_kept(&sim, car);
    reopen_and_continue(&mut sim);
}

/// A vacant driveway comes back with undo, and closes again with redo.
#[test]
fn replacement_road_gives_the_driveway_back_on_undo() {
    let (mut sim, house, parking) = driveway_house_fixture();
    let (playback, ..) = driveway_house_fixture();
    let center = sim.map().lot_origin(house).unwrap().shape.center();
    let side = (center.y - 100.).signum();
    let edit = quoted(
        &sim,
        join_road(
            parking.entrance_pos,
            parking.entrance.road,
            100. - side * 70.,
        ),
    );
    replay_edits(&mut sim, playback, edit);
    assert!(sim.building_parking(house).is_none());
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert_eq!(sim.map().roads().len(), 1);
    assert_eq!(
        sim.building_parking(house).unwrap().entrance,
        parking.entrance
    );
    reopen_and_continue(&mut sim);
}

/// A car leaving its driveway somewhere along the road does not refuse a new junction there.
#[test]
fn replacement_road_does_not_wait_for_a_car_leaving_a_driveway() {
    use crate::map_dynamic::Destination;
    let (mut ctx, home, human, car, garage) = super::pathpark_growables::property_trip();
    ctx.g.world.edit_human(human, |human| {
        human.router.go_to(Destination::Building(garage));
    });
    assert!((0..1_000).any(|_| {
        ctx.g
            .world
            .edit_human(human, |human| human.decision.wait = u8::MAX);
        ctx.tick_fast();
        ctx.g
            .read::<crate::transportation::DrivewayTraffic>()
            .properties
            .is_moving_at(home)
    }));
    let road = ctx.g.building_parking(home).unwrap().entrance.road;
    let edit = quoted(&ctx.g, join_road(vec3(210., 100., 0.), road, 40.));
    apply(&mut ctx.g, &[edit]);
    assert_accepted(&ctx.g);
    assert!(ctx.g.building_parking(home).is_some());
    for _ in 0..4_000 {
        ctx.g
            .world
            .edit_human(human, |human| human.decision.wait = u8::MAX);
        ctx.tick_fast();
        if ctx.g.building_parking(garage).unwrap().occupied == 1 {
            break;
        }
    }
    assert!(ctx.g.world.vehicles.contains_key(car));
    assert_eq!(ctx.g.building_parking(garage).unwrap().occupied, 1);
}

/// The same for a junction: lived-in houses in the ring go, driveways at its arms close.
#[test]
fn replacement_roundabout_moves_the_cars_of_lived_in_houses() {
    use crate::map::{Density, ZoneCell, ZoneKind};
    let fixture = || {
        let (mut sim, first, convert) = ring_house_fixture(false);
        let zone = ZoneCell {
            kind: ZoneKind::Residential,
            density: Density::Low,
        };
        let mut lots: Vec<_> = sim
            .map()
            .lots()
            .values()
            .map(|lot| (lot.shape.center().distance2(geom::vec2(250., 300.)) as i32, lot.id))
            .collect();
        lots.sort_unstable();
        let mut cars = Vec::new();
        for (_, lot) in lots {
            let Ok(site) = sim.place_zoned_growable(lot, zone) else {
                continue;
            };
            if sim.building_parking(site.building).is_none() {
                continue;
            }
            let human = crate::souls::human::spawn_human(&mut sim, site.building).unwrap();
            cars.extend(sim.world.humans[human].router.personal_car);
        }
        assert!(cars.len() >= 2);
        (sim, first, convert, cars)
    };
    let (mut sim, house, convert, cars) = fixture();
    let (playback, ..) = fixture();
    let driveways = |sim: &Simulation| {
        sim.map()
            .buildings()
            .keys()
            .filter(|&id| sim.building_parking(id).is_some())
            .count()
    };
    let before = driveways(&sim);
    let edit = quoted(&sim, convert);
    let mut kept = fixture().0;
    apply(&mut kept, std::slice::from_ref(&edit));
    assert_accepted(&kept);
    assert!(kept.map().get(house).is_none());
    assert!(driveways(&kept) < before);
    for car in cars {
        if kept.world.vehicles.contains_key(car)
            && kept.read::<crate::transportation::DrivewayTraffic>()
                .properties
                .parked_at(car)
                .is_none()
        {
            assert_car_kept(&kept, car);
        }
    }
    reopen_and_continue(&mut kept);
    replay_edits(&mut sim, playback, edit);
}

#[test]
fn replacement_unoccupied_private_driveway_clears_with_its_house() {
    let (mut city, house, parking) = driveway_house_fixture();
    let entrance = parking.entrance_pos;
    let side = (city.map().lot_origin(house).unwrap().shape.center().y - 100.).signum();
    let mut edit = WorldCommand::MapReplaceConnection {
        from: MapProject::ground(vec3(entrance.x, 100. + side * 70., 0.)),
        to: MapProject {
            pos: vec3(entrance.x, 100., 0.),
            kind: ProjectKind::Road(parking.entrance.road),
        },
        inter: None,
        pat: LanePatternBuilder::default().build(),
        quote: None,
    };
    let preview = edit
        .preview(&city)
        .expect("a driveway inside the approved parcel clears too");
    assert!(preview.clearance.buildings.contains(&house));
    let WorldCommand::MapReplaceConnection { quote, .. } = &mut edit else {
        unreachable!()
    };
    *quote = preview.replacement_quote;
    apply(&mut city, &[edit]);
    assert!(city.map().get(house).is_none());
    assert!(city.building_parking(house).is_none());
    apply(&mut city, &[WorldCommand::UndoConstruction]);
    assert_eq!(city.map().roads().len(), 1);
    assert_eq!(
        city.building_parking(house).unwrap().entrance,
        parking.entrance
    );
    reopen_and_continue(&mut city);
    apply(&mut city, &[WorldCommand::RedoConstruction]);
    assert!(city.map().get(house).is_none());
    reopen_and_continue(&mut city);
    apply(&mut city, &[WorldCommand::UndoConstruction]);
    assert_eq!(
        city.building_parking(house).unwrap().entrance,
        parking.entrance
    );
    reopen_and_continue(&mut city);
}

#[test]
fn replacement_changed_footprint_and_manual_house_fail_closed() {
    let (mut city, house) = road_house_fixture();
    let mut approved = road_over(&city, house);
    let price = approved.preview(&city).unwrap().replacement_quote.unwrap();
    let WorldCommand::MapReplaceConnection { quote, .. } = &mut approved else {
        unreachable!()
    };
    *quote = Some(price);
    // A changed site state invalidates the displayed terms without changing the road.
    assert!(city.map_mut().mark_growable_abandoned(house, 0));
    let before = city.hashes();
    apply(&mut city, std::slice::from_ref(&approved));
    assert_eq!(
        city.read::<CommandOutcomes>().rejections_for(0)[0].1,
        Rejection::StaleRoadQuote
    );
    assert_eq!(city.hashes(), before);

    let mut manual = flat_city();
    apply(&mut manual, &[road(100., 340.)]);
    let lot = manual.map().lots().keys().next().unwrap();
    apply(&mut manual, &[WorldCommand::MapBuildHouse(lot)]);
    let site = manual.map().buildings().keys().next().unwrap();
    assert!(manual.map().lot_origin(site).is_none());
    assert_eq!(
        approved.preview(&manual).unwrap_err(),
        Rejection::ProtectedPlacementBuilding
    );
    let before = manual.hashes();
    apply(&mut manual, &[approved]);
    assert_eq!(manual.hashes(), before);
}

#[test]
fn replacement_many_houses_and_empty_zoned_lots_restore_as_one_edit() {
    use crate::map::{Density, ZoneGrid, ZoneKind};
    let mut city = flat_city();
    apply(&mut city, &[road(100., 700.)]);
    let lots = city
        .map()
        .lots()
        .values()
        .filter(|lot| lot.shape.center().y < 100.)
        .map(|lot| lot.id)
        .collect::<Vec<_>>();
    assert!(lots.len() >= 3);
    let houses = [
        grow_house(&mut city, lots[0]),
        grow_house(&mut city, lots[1]),
    ];
    let shape = city.map().get(lots[2]).unwrap().shape;
    apply(
        &mut city,
        &[WorldCommand::ZonePaint {
            area: shape,
            kind: Some(ZoneKind::Residential),
            density: Density::Medium,
        }],
    );
    let painted = city.read::<ZoneGrid>().cells().clone();
    assert!(!painted.is_empty());
    let mut edit = WorldCommand::MapReplaceConnection {
        from: MapProject::ground(vec3(100., 75., 0.)),
        to: MapProject::ground(vec3(700., 75., 0.)),
        inter: None,
        pat: LanePatternBuilder::default().build(),
        quote: None,
    };
    let preview = edit.preview(&city).unwrap();
    assert_eq!(preview.clearance.buildings, houses.into_iter().collect());
    assert!(preview.road.unwrap().topology.zoned_lots.contains(&lots[2]));
    let WorldCommand::MapReplaceConnection { quote, .. } = &mut edit else {
        unreachable!()
    };
    *quote = preview.replacement_quote;
    apply(&mut city, &[edit]);
    assert!(houses.iter().all(|&id| city.map().get(id).is_none()));
    assert!(city.map().get(lots[2]).is_none());
    apply(&mut city, &[WorldCommand::UndoConstruction]);
    assert_eq!(city.map().roads().len(), 1);
    assert!(houses
        .iter()
        .all(|&id| city.map().get(id).unwrap().development().is_some()));
    assert!(city.map().get(lots[2]).is_some());
    assert_eq!(city.read::<ZoneGrid>().cells(), &painted);
    reopen_and_continue(&mut city);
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

#[test]
fn replacement_paused_undo_restores_upgrade_progress() {
    let (mut city, house) = road_house_fixture();
    city.write::<crate::souls::residence::Residences>()
        .set_upgrade_streak_for_test(house, 4);
    let hours = |sim: &Simulation| {
        crate::souls::development::requirements(sim, house)
            .unwrap()
            .eligible_hours
    };
    assert_eq!(hours(&city), 4);
    let mut edit = road_over(&city, house);
    let terms = edit.preview(&city).unwrap().replacement_quote.unwrap();
    let WorldCommand::MapReplaceConnection { quote, .. } = &mut edit else {
        unreachable!()
    };
    *quote = Some(terms);
    apply(&mut city, &[edit]);
    assert!(city.map().get(house).is_none());
    apply(&mut city, &[WorldCommand::UndoConstruction]);
    assert_eq!(hours(&city), 4);
    assert_eq!(hours(&reopen(&city)), 4);
}

#[test]
fn replacement_waits_for_active_demolition() {
    let (mut city, house) = road_house_fixture();
    let road = road_over(&city, house);
    let quote = crate::souls::demolition::demolition_quote(&city, house)
        .unwrap()
        .quote;
    apply(
        &mut city,
        &[WorldCommand::MapStartDemolition { site: house, quote }],
    );
    assert!(crate::souls::demolition::demolition_status(&city, house)
        .unwrap()
        .phase
        .is_some());
    assert_eq!(
        road.preview(&city).unwrap_err(),
        Rejection::DemolitionInProgress
    );
}

#[test]
fn replacement_diagonal_corner_clearance_uses_strip_distance() {
    use geom::vec2;
    for (offset, clears) in [(1.8, false), (1.2, true)] {
        let mut city = flat_city();
        city.map_mut()
            .set_lot_layout(crate::map::LotLayout::Uniform);
        apply(&mut city, &[road(100., 500.)]);
        let lot = city
            .map()
            .lots()
            .values()
            .find(|lot| lot.shape.center().y > 100. && lot.shape.center().x > 200.)
            .unwrap()
            .id;
        let house = grow_house(&mut city, lot);
        assert!(city.building_parking(house).is_none());
        let shape = city.map().lot_origin(house).unwrap().shape;
        let corner = *shape
            .corners
            .iter()
            .max_by(|a, b| (a.x + a.y).total_cmp(&(b.x + b.y)))
            .unwrap();
        let pat = LanePatternBuilder::default().build();
        // Relative to the rear corner the centerline is x + y = offset * radius.
        let midpoint = corner + geom::Vec2::splat(offset * pat.width() * 0.25);
        let point = |d| MapProject::ground((midpoint + vec2(d, -d)).z(0.));
        let mut edit = WorldCommand::MapReplaceConnection {
            from: point(-19.),
            to: point(19.),
            inter: None,
            pat,
            quote: None,
        };
        let preview = edit.preview(&city).unwrap();
        assert_eq!(preview.clearance.buildings.contains(&house), clears);
        let WorldCommand::MapReplaceConnection { quote, .. } = &mut edit else {
            unreachable!()
        };
        *quote = preview.replacement_quote;
        apply(&mut city, &[edit]);
        assert_eq!(city.map().roads().len(), 2);
        assert_eq!(city.map().get(house).is_none(), clears);
    }
}

fn occupied_replacement(background: usize, with_vacancies: bool) {
    use crate::souls::{human::spawn_human, residence::Residences};
    let mut city = flat_city();
    city.map_mut()
        .set_lot_layout(crate::map::LotLayout::Uniform);
    apply(&mut city, &[road(100., 900.)]);
    let row = |above: bool| {
        let map = city.map();
        let mut lots = map
            .lots()
            .values()
            .filter(|lot| (lot.shape.center().y > 100.) == above)
            .collect::<Vec<_>>();
        lots.sort_by(|a, b| a.shape.center().x.total_cmp(&b.shape.center().x));
        lots.into_iter().map(|lot| lot.id).collect::<Vec<_>>()
    };
    let (doomed, safe) = (row(false), row(true));
    assert!(doomed.len() >= 20);
    assert_eq!(safe.len(), doomed.len());
    let mut residents = Vec::new();
    for &lot in &doomed {
        let house = grow_house(&mut city, lot);
        residents.push(spawn_human(&mut city, house).unwrap());
    }
    let mut destinations = Vec::new();
    for (i, &lot) in safe.iter().enumerate() {
        if !with_vacancies {
            break;
        }
        let home = grow_house(&mut city, lot);
        destinations.push(home);
        // Concentrate the background population across the street, leaving
        // space in every survivor for the displaced residents.
        let count = background / safe.len() + usize::from(i < background % safe.len());
        city.write::<Residences>()
            .by_building
            .get_mut(&home)
            .unwrap()
            .capacity += count as u32;
        for _ in 0..count {
            spawn_human(&mut city, home).unwrap();
        }
    }
    let mut edit = WorldCommand::MapReplaceConnection {
        from: MapProject::ground(vec3(100., 75., 0.)),
        to: MapProject::ground(vec3(900., 75., 0.)),
        inter: None,
        pat: LanePatternBuilder::default().build(),
        quote: None,
    };
    let preview = edit.preview(&city).unwrap();
    assert_eq!(preview.clearance.buildings.len(), doomed.len());
    let WorldCommand::MapReplaceConnection { quote, .. } = &mut edit else {
        unreachable!()
    };
    *quote = preview.replacement_quote;
    let start = std::time::Instant::now();
    apply(&mut city, &[edit]);
    eprintln!(
        "Replacement across {} homes with {} residents took {:?}",
        doomed.len(),
        background + doomed.len(),
        start.elapsed()
    );
    assert_eq!(city.map().roads().len(), 2);
    if with_vacancies {
        assert_eq!(city.world.humans.len(), background + doomed.len());
        for (resident, destination) in residents.into_iter().zip(destinations) {
            assert_eq!(city.world.humans[resident].home.house, destination);
            assert!(city
                .read::<crate::map_dynamic::BuildingInfos>()
                .get(destination)
                .unwrap()
                .residents
                .contains(&crate::SoulID::Human(resident)));
        }
    } else {
        assert_eq!(city.world.humans.len(), 0);
    }
    if background == 0 {
        apply(&mut city, &[WorldCommand::UndoConstruction]);
        assert_eq!(city.map().roads().len(), 1);
        assert!(preview
            .clearance
            .buildings
            .iter()
            .all(|&id| city.map().get(id).is_some()));
        reopen_and_continue(&mut city);
    }
}

#[test]
fn replacement_relocates_directly_to_surviving_homes() {
    occupied_replacement(0, true);
}

#[test]
fn replacement_settles_departures_without_vacancies() {
    occupied_replacement(0, false);
}

#[test]
#[ignore = "large city clearance timing"]
fn replacement_large_city_clearance() {
    occupied_replacement(100_000, true);
}

#[test]
fn district_mixed_batch_undo_redo_follows_command_order() {
    use crate::map::districts::{DistrictID, Districts};
    use geom::{Vec2, OBB};
    use WorldCommand::*;

    for road_first in [true, false] {
        let mut sim = flat_city();
        DistrictCreate {
            name: "Hill".into(),
            color: 2,
        }
        .apply(&mut sim);
        let id = DistrictID(0);
        let center = Vec2::splat(400.);
        let paint = DistrictPaint {
            area: OBB::new(center, Vec2::X, 32., 32.),
            district: Some(id),
        };
        let build = road(100., 340.);
        let state =
            |sim: &Simulation| (sim.map().roads().len(), sim.read::<Districts>().at(center));
        let batch = if road_first {
            [build, paint]
        } else {
            [paint, build]
        };
        apply(&mut sim, &batch);
        assert_eq!(state(&sim), (1, Some(id)));
        let retained = sim.construction_history.retained_bytes();
        let paid = sim.read::<Government>().money;
        let first = if road_first { (1, None) } else { (0, Some(id)) };
        apply(&mut sim, &[UndoConstruction]);
        assert_eq!(state(&sim), first);
        if road_first {
            assert_eq!(
                sim.read::<Government>().money,
                paid + prototypes::Money::new_bucks(1)
            );
        }
        apply(&mut sim, &[UndoConstruction]);
        assert_eq!(state(&sim), (0, None));
        apply(&mut sim, &[RedoConstruction]);
        assert_eq!(state(&sim), first);
        apply(&mut sim, &[RedoConstruction]);
        assert_eq!(state(&sim), (1, Some(id)));
        assert_eq!(sim.construction_history.retained_bytes(), retained);
    }
}

#[test]
fn district_unchanged_or_refused_paint_keeps_the_ordinary_batch_together() {
    use crate::map::districts::DistrictID;
    use geom::{Vec2, OBB};
    use WorldCommand::*;

    for district in [None, Some(DistrictID(99))] {
        let mut sim = flat_city();
        let paint = DistrictPaint {
            area: OBB::new(Vec2::splat(400.), Vec2::X, 32., 32.),
            district,
        };
        apply(&mut sim, &[road(100., 200.), paint, road(300., 400.)]);
        assert_eq!(sim.map().roads().len(), 2);
        apply(&mut sim, &[UndoConstruction]);
        assert!(sim.map().roads().is_empty());
        apply(&mut sim, &[RedoConstruction]);
        assert_eq!(sim.map().roads().len(), 2);
    }
}

#[test]
fn district_strokes_undo_individually_and_replay() {
    use crate::map::districts::{DistrictID, Districts};
    use geom::{vec2, Vec2, OBB};
    use WorldCommand::*;

    super::init_test_simulation();
    let mut sim = Simulation::new_game_with_replay(&crate::NewGameOptions {
        preset: crate::MapPreset::Flat,
        terrain_chunks: crate::NewGameOptions::MIN_TERRAIN_CHUNKS,
        ..Default::default()
    })
    .unwrap();
    let a = DistrictID(0);
    let b = DistrictID(1);
    for (name, color) in [("East", 0), ("West", 1)] {
        DistrictCreate {
            name: name.into(),
            color,
        }
        .apply(&mut sim);
    }
    let paint = |x, w, district| DistrictPaint {
        area: OBB::new(vec2(x, 48.0), Vec2::X, w, 32.0),
        district,
    };
    let cells = |sim: &Simulation| {
        let d = sim.read::<Districts>();
        [48., 80., 112.].map(|x| d.at(vec2(x, 48.0)))
    };
    let opening = sim.read::<Government>().money;
    // The owner can drain multiple released gestures in one frame.
    apply(
        &mut sim,
        &[paint(64., 64., Some(a)), paint(96., 64., Some(b))],
    );
    assert_eq!(cells(&sim), [Some(a), Some(b), Some(b)]);
    apply(&mut sim, &[UndoConstruction]);
    assert_eq!(cells(&sim), [Some(a), Some(a), None]);
    assert_eq!(sim.read::<Districts>().cells_by_district[&a].len(), 2);
    assert_eq!(
        sim.read::<Government>().money,
        opening - prototypes::Money::new_bucks(2)
    );
    apply(&mut sim, &[RedoConstruction]);
    assert_eq!(cells(&sim), [Some(a), Some(b), Some(b)]);
    apply(&mut sim, &[paint(80., 96., None)]);
    assert_eq!(cells(&sim), [None; 3]);
    apply(&mut sim, &[UndoConstruction]);
    assert_eq!(cells(&sim), [Some(a), Some(b), Some(b)]);
    apply(&mut sim, &[UndoConstruction]);
    apply(&mut sim, &[UndoConstruction]);
    assert_eq!(cells(&sim), [None; 3]);
    assert_eq!(sim.read::<Government>().money, opening);
    let (mut playback, mut loader) = Simulation::from_replay(sim.read::<Replay>().clone());
    assert!(loader.advance_tick(&mut playback, &mut Simulation::schedule()));
    assert_eq!(sim.hashes(), playback.hashes());
}

#[test]
fn district_undo_cannot_resurrect_a_removed_definition() {
    use crate::map::districts::{DistrictID, Districts};
    use geom::{Vec2, OBB};
    use WorldCommand::*;

    let mut sim = flat_city();
    let id = DistrictID(0);
    DistrictCreate {
        name: "Hill".into(),
        color: 2,
    }
    .apply(&mut sim);
    let area = OBB::new(Vec2::splat(48.), Vec2::X, 32., 32.);
    apply(
        &mut sim,
        &[DistrictPaint {
            area,
            district: Some(id),
        }],
    );
    apply(
        &mut sim,
        &[DistrictPaint {
            area,
            district: None,
        }],
    );
    DistrictRemove { id }.apply(&mut sim);
    crate::map::districts::districts_removal_update(&mut sim);
    let before = sim.hashes();
    apply(&mut sim, &[UndoConstruction]);
    assert_eq!(
        sim.read::<CommandOutcomes>().rejections_for(0),
        &[("UndoConstruction", Rejection::ConstructionChanged)]
    );
    assert!(sim.read::<Districts>().cells.is_empty());
    assert_eq!(sim.hashes(), before);
}
