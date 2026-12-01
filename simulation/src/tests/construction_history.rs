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
    let relocated = sim.map().buildings().keys().next().unwrap();
    assert_ne!(original, relocated);
    assert!(sim.building_parking(relocated).is_some());
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert!(sim.building_parking(relocated).is_none());
    assert!(sim.building_parking(original).is_some());
    apply(&mut sim, &[WorldCommand::RedoConstruction]);
    assert!(sim.building_parking(relocated).is_some());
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
    assert!(sim.map().get(id).is_some());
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
    apply(
        &mut sim,
        &[WorldCommand::MapUpdateIntersectionPolicy {
            inter: junction,
            turn: TurnPolicy {
                roundabout: Some(policy),
                ..TurnPolicy::default()
            },
            light: LightPolicy::default(),
        }],
    );
    let roundabout = |sim: &Simulation| sim.map().get(junction).unwrap().turn_policy.roundabout;
    assert_eq!(roundabout(&sim), Some(policy));
    apply(&mut sim, &[WorldCommand::UndoConstruction]);
    assert_eq!(roundabout(&sim), None);
    apply(&mut sim, &[WorldCommand::RedoConstruction]);
    assert_eq!(roundabout(&sim), Some(policy));
}
