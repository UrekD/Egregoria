//! TRAM-STREET: a built street may be converted to street-running tram.
use crate::map::road_edit::{
    preview_road_upgrade, road_edit_stamp, take_rejection_site, RoadUpgrade, RoadUpgradePreview,
};
use crate::map::{
    BuildingID, LaneKind, LanePattern, LanePatternBuilder, MapProject, PathKind, RoadID,
};
use crate::map_dynamic::Itinerary;
use crate::tests::init_test_simulation;
use crate::world_command::{
    with_tram_commands_fixture, CommandOutcomes, PrepareBudget, Rejection, WorldCommand,
};
use crate::Simulation;
use geom::{vec2, vec3, Transform, Vec2, Vec3};
use prototypes::Tick;

/// One street between two through junctions; `parking` keeps the curb bays of the stock road.
fn street(parking: bool) -> (Simulation, RoadID) {
    init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let stock = LanePatternBuilder::new().parking(parking).build();
    // The street runs from (250, 200) to (450, 200); a side street leaves each end southwards.
    let points = [(250.0, 200.0), (450.0, 200.0), (250.0, 60.0), (450.0, 60.0)]
        .map(|(x, y)| MapProject::ground(vec3(x, y, 10.0)))
        .to_vec();
    sim.apply_commands([&WorldCommand::MapMakeMultipleConnections(
        points,
        vec![
            (0, 1, None, stock.clone()),
            (0, 2, None, stock.clone()),
            (1, 3, None, stock),
        ],
    )]);
    assert!(
        sim.read::<CommandOutcomes>().rejections_for(0).is_empty(),
        "{:?}",
        sim.read::<CommandOutcomes>().rejections_for(0)
    );
    let road = road_at(&sim, 350.0, 200.0);
    (sim, road)
}

fn register(sim: &Simulation, house: BuildingID) -> BuildingID {
    sim.write::<crate::map_dynamic::BuildingInfos>().insert(house);
    crate::souls::residence::on_house_built(sim, house);
    house
}

/// Houses on the road's own lots: they stand at the edge of the carriageway.
fn lot_houses(sim: &mut Simulation, count: usize) -> Vec<BuildingID> {
    let lots: Vec<_> = sim.map().lots().keys().take(count).collect();
    assert_eq!(lots.len(), count, "the road has lots for the houses");
    lots.into_iter()
        .map(|lot| {
            let house = sim.map_mut().build_house(lot).unwrap();
            register(sim, house)
        })
        .collect()
}

/// Houses set back from the carriageway, one on each side, facing the road.
fn setback_houses(sim: &mut Simulation, road: RoadID, count: usize) -> Vec<BuildingID> {
    use crate::map::BuildingKind;
    use geom::{vec2, OBB};
    use prototypes::BuildingGen;
    (0..count)
        .map(|i| {
            let side = if i % 2 == 0 { 1.0 } else { -1.0 };
            let at = vec2(300.0 + 50.0 * i as f32, 200.0 + side * 28.0);
            let house = sim
                .map_mut()
                .build_special_building(
                    &OBB::new(at, Vec2::X, 12.0, 12.0),
                    BuildingKind::House,
                    BuildingGen::NoWalkway { door_pos: vec2(0.0, -side * 6.0) },
                    None,
                    Some(road),
                )
                .expect("a set-back house");
            register(sim, house)
        })
        .collect()
}

/// The pattern the construction tool builds: parking dropped, a track inside each sidewalk.
fn tram_pattern(sim: &Simulation, road: RoadID) -> LanePattern {
    let map = sim.map();
    let mut pattern = map.roads()[road].pattern(map.lanes());
    for side in [&mut pattern.lanes_forward, &mut pattern.lanes_backward] {
        side.retain(|&(kind, _)| kind != LaneKind::Parking);
        let at = side.len() - 1;
        side.insert(at, (LaneKind::Tram, side[0].1));
    }
    pattern
}

fn preview(
    sim: &Simulation,
    road: RoadID,
    pattern: LanePattern,
) -> Result<(WorldCommand, RoadUpgradePreview), Rejection> {
    let mut budget = PrepareBudget::for_preview(4_194_304);
    let expected = road_edit_stamp(sim, road, &mut budget).unwrap();
    let change = RoadUpgrade::TramEdit(pattern);
    take_rejection_site();
    let preview = preview_road_upgrade(sim, road, expected, &change, &mut budget)?;
    let command = WorldCommand::MapUpgradeRoad {
        road,
        expected,
        change,
        quote: preview.quote,
    };
    Ok((command, preview))
}

fn kinds(sim: &Simulation, road: RoadID) -> [Vec<LaneKind>; 2] {
    let map = sim.map();
    map.roads()[road]
        .directed_lanes()
        .map(|side| side.iter().map(|&(_, kind)| kind).collect())
}

/// Whether a walker and a car can each get from the road's far end to `door`, and back.
fn reachable(sim: &Simulation, door: Vec3) -> [bool; 4] {
    let map = sim.map();
    let (west, east) = (vec3(260.0, 200.0, 10.0), vec3(440.0, 200.0, 10.0));
    let route = |from, to, kind| Itinerary::route(Tick(0), from, to, &map, kind).is_some();
    [
        route(west, door, PathKind::Pedestrian),
        route(door, east, PathKind::Pedestrian),
        route(west, door, PathKind::Vehicle),
        route(door, east, PathKind::Vehicle),
    ]
}

#[test]
fn tram_street_converts_a_built_street_and_keeps_every_building_reachable() {
    let (mut sim, road) = street(true);
    let houses = setback_houses(&mut sim, road, 4);
    let doors: Vec<Vec3> = houses
        .iter()
        .map(|&house| sim.map().buildings()[house].door_pos)
        .collect();
    assert!(!sim.map().roads()[road].connected_buildings.is_empty());
    for &door in &doors {
        assert_eq!(reachable(&sim, door), [true; 4], "before the edit");
    }
    let pattern = tram_pattern(&sim, road);
    let (command, preview) = preview(&sim, road, pattern).unwrap_or_else(|reason| {
        panic!("{reason:?} at {:?}", take_rejection_site());
    });
    with_tram_commands_fixture(|| sim.apply_commands([&command]));
    assert!(
        sim.read::<CommandOutcomes>().road_edit(0).is_some_and(|edit| edit.is_ok()),
        "{:?}",
        sim.read::<CommandOutcomes>().road_edit(0)
    );
    let [forward, backward] = kinds(&sim, road);
    for side in [forward, backward] {
        assert_eq!(side, [LaneKind::Driving, LaneKind::Tram, LaneKind::Walking]);
    }
    assert_eq!(sim.map().roads()[road].connected_buildings.len(), houses.len());
    assert!(preview.attached_buildings >= houses.len());
    for &door in &doors {
        assert_eq!(reachable(&sim, door), [true; 4], "after the edit");
    }
}

#[test]
fn tram_street_refuses_a_conversion_that_leaves_a_building_without_a_driving_lane() {
    let (mut sim, road) = street(false);
    setback_houses(&mut sim, road, 2);
    let mut pattern = tram_pattern(&sim, road);
    for side in [&mut pattern.lanes_forward, &mut pattern.lanes_backward] {
        side.retain(|&(kind, _)| kind != LaneKind::Driving);
    }
    assert_eq!(
        preview(&sim, road, pattern).err(),
        Some(Rejection::InvalidRoadPattern)
    );
    assert_eq!(
        take_rejection_site(),
        Some("check_tram_conversion:building_without_driving_lane")
    );
}

#[test]
fn tram_street_keeps_refusing_a_road_that_carries_an_active_service_apron() {
    let (mut sim, road) = street(false);
    let houses = setback_houses(&mut sim, road, 2);
    sim.map_mut()
        .active_service_frontages
        .insert((road, houses[0], 0));
    let pattern = tram_pattern(&sim, road);
    assert_eq!(preview(&sim, road, pattern).err(), Some(Rejection::BusyConflict));
    assert_eq!(
        take_rejection_site(),
        Some("check_tram_conversion:active_service_apron")
    );
}

#[test]
fn tram_street_refunds_the_curb_bays_the_track_displaces() {
    let (mut sim, road) = street(true);
    setback_houses(&mut sim, road, 2);
    let bays: usize = {
        let map = sim.map();
        map.roads()[road]
            .lanes_iter()
            .filter(|&(_, kind)| kind == LaneKind::Parking)
            .map(|(lane, _)| map.apron_spots(lane).count())
            .sum()
    };
    assert!(bays > 0, "the stock street has curb bays");
    let pattern = tram_pattern(&sim, road);
    let (command, preview) = preview(&sim, road, pattern).unwrap_or_else(|reason| {
        panic!("{reason:?} at {:?}", take_rejection_site());
    });
    assert_eq!(preview.displaced_bays, bays);
    assert!(preview.refund > prototypes::Money::ZERO);
    let before = sim.read::<crate::economy::Government>().money;
    with_tram_commands_fixture(|| sim.apply_commands([&command]));
    let receipt = sim.read::<CommandOutcomes>().road_edit(0).cloned().unwrap().unwrap();
    assert_eq!(receipt.displaced_bays, bays);
    assert_eq!(receipt.refund, preview.refund);
    assert_eq!(
        sim.read::<crate::economy::Government>().money,
        before - receipt.debit
    );
}

/// The wider carriageway may not run into a building: lot houses stand at the curb line, so a
/// street built up to its lots cannot take the track. This is a geometry limit, not an access one.
#[test]
fn tram_street_still_refuses_buildings_the_wider_carriageway_would_overlap() {
    let (mut sim, road) = street(true);
    lot_houses(&mut sim, 2);
    let pattern = tram_pattern(&sim, road);
    assert_eq!(
        preview(&sim, road, pattern).err(),
        Some(Rejection::BuildingOverlap)
    );
    assert_eq!(
        take_rejection_site(),
        Some("prepare_curb_edit:building_overlap")
    );
}

/// A driveway beside the track: the car held at its mouth waits while a tram is close, and
/// crosses once the tram has gone by.
#[test]
fn tram_street_a_driveway_waits_for_a_tram_and_goes_once_it_has_passed() {
    assert_eq!(driveway_crossing(1), driveway_crossing(4));
}

fn driveway_crossing(workers: usize) -> std::collections::BTreeMap<String, u64> {
    use crate::map::{RoadSide, TurnKind};
    use crate::map_dynamic::distance_on_path;
    use crate::transportation::{
        spawn_driving_tram, spawn_driving_vehicle, DrivewayBlocker, DrivewayPhase, DrivewayPortal,
        DrivewayTraffic, VehicleKind,
    };

    init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 55).unwrap();
    let track = LanePatternBuilder::tram(1).unwrap();
    with_tram_commands_fixture(|| {
        sim.apply_commands([&WorldCommand::MapMakeMultipleConnections(
            [100.0, 300.0, 500.0]
                .map(|x| MapProject::ground(vec3(x, 200.0, 10.0)))
                .to_vec(),
            vec![(0, 1, None, track.clone()), (1, 2, None, track)],
        )]);
    });
    assert!(sim.read::<CommandOutcomes>().rejections_for(0).is_empty());
    let (portal, tram_lane, onward, turn) = {
        let map = sim.map();
        let road_at = |x: f32| {
            map.roads()
                .iter()
                .find(|(_, road)| (road.points().point_along(road.length() * 0.5).x - x).abs() < 10.0)
                .map(|(id, _)| id)
                .unwrap()
        };
        let (first, second) = (road_at(200.0), road_at(400.0));
        let track_lane = |road: RoadID| {
            let [forward, _] = map.roads()[road].directed_lanes();
            forward.iter().find(|&&(_, kind)| kind == LaneKind::Tram).unwrap().0
        };
        let (tram_lane, onward) = (track_lane(first), track_lane(second));
        let turn = map.intersections()[map.roads()[first].dst]
            .turns()
            .find(|turn| {
                turn.kind == TurnKind::Tram && turn.id.src == tram_lane && turn.id.dst == onward
            })
            .unwrap()
            .id;
        let anchor = map.pick_curb(first, RoadSide::Right, 15_000).unwrap();
        (anchor, tram_lane, onward, turn)
    };
    let portal = DrivewayPortal::place(&mut sim, portal).expect("a driveway beside the track");
    let approach = portal.approach(&sim).unwrap();
    // The tram stands 14 m before the car's approach point, on the track, heading its way.
    let (pose, route) = {
        let map = sim.map();
        let points = &map.lanes()[tram_lane].points;
        let offset = distance_on_path(points, approach.pos - approach.dir * 14.0);
        let (position, direction) = points.point_dir_along(offset);
        let route = crate::map_dynamic::Itinerary::tram_fixture_route(
            &map, tram_lane, offset, Some(turn), onward, 80.0,
        )
        .unwrap();
        (Transform::new_dir(position, direction), route)
    };
    let tram =
        spawn_driving_tram(&mut sim, pose, route.clone()).expect("the tram fits on its track");
    let car = spawn_driving_vehicle(&mut sim, VehicleKind::Car, approach).unwrap();
    portal.hold(&mut sim, car).unwrap();

    let mut schedule = Simulation::schedule_with_workers(workers.try_into().unwrap()).unwrap();
    schedule.set_policy(crate::utils::par::ParPolicy::Always);
    let mut held = 0;
    for _ in 0..3_000 {
        sim.tick(&mut schedule, &[]);
        let traffic = sim.read::<DrivewayTraffic>();
        if traffic.phase(portal) == Some(DrivewayPhase::Held) {
            held += 1;
        }
        if traffic.phase(portal) == Some(DrivewayPhase::Stored) {
            break;
        }
    }
    assert!(held > 0, "the accelerating tram should make the car yield");
    assert_eq!(
        sim.read::<DrivewayTraffic>().phase(portal),
        Some(DrivewayPhase::Stored)
    );

    for _ in 0..1_000 {
        let ahead = (sim.world.vehicles[tram].trans.pos - approach.pos).dot(approach.dir);
        if ahead > 26.0 {
            break;
        }
        sim.tick(&mut schedule, &[]);
    }
    let second =
        spawn_driving_tram(&mut sim, pose, route).expect("a second tram follows on the line");
    let target = {
        let map = sim.map();
        let road = &map.roads()[map.lanes()[onward].parent];
        let lane = road
            .outgoing_lanes_from(road.src)
            .iter()
            .find(|&&(_, kind)| kind == LaneKind::Driving)
            .unwrap()
            .0;
        crate::map_dynamic::DirectedEndpoint {
            lane,
            offset_cm: 8_000,
        }
    };
    portal.depart(&mut sim, car, target).unwrap();
    let mut exited = false;
    let mut tram_waits = 0;
    for _ in 0..3_000 {
        sim.tick(&mut schedule, &[]);
        let traffic = sim.read::<DrivewayTraffic>();
        if traffic.blocker(portal) == Some(DrivewayBlocker::TramApproaching) {
            tram_waits += 1;
        }
        if traffic.phase(portal).is_none() {
            exited = true;
            break;
        }
    }
    assert!(
        tram_waits > 64,
        "waiting for a tram should outlast the route budget, waited {tram_waits} ticks"
    );
    assert!(exited, "the car completes the outbound crossing");
    assert!(
        sim.world.vehicles[car].it.get_route().is_some(),
        "the car resumes its departure route"
    );
    assert!(sim.world.vehicles.contains_key(second));
    sim.hashes()
}

/// A bus stop on the first driving lane that leaves the start of `road`, `offset(length)` metres along it.
fn add_stop(sim: &mut Simulation, road: RoadID, offset: impl Fn(f32) -> f32) {
    let (pos, dir) = {
        let map = sim.map();
        let road = &map.roads()[road];
        let lane = road
            .outgoing_lanes_from(road.src)
            .iter()
            .find(|&&(_, kind)| kind == LaneKind::Driving)
            .map(|&(id, _)| id)
            .unwrap();
        let points = &map.lanes()[lane].points;
        points.point_dir_along(offset(points.length()))
    };
    let before = sim.read::<crate::map_dynamic::Transit>().stops.len();
    WorldCommand::TransitAddStop { pos, dir: dir.xy() }.apply(sim);
    assert_eq!(
        sim.read::<crate::map_dynamic::Transit>().stops.len(),
        before + 1,
        "{:?}",
        sim.read::<CommandOutcomes>().rejections_for(0)
    );
}

/// The road whose middle is nearest `(x, y)`.
fn road_at(sim: &Simulation, x: f32, y: f32) -> RoadID {
    let map = sim.map();
    map.roads()
        .iter()
        .min_by(|(_, a), (_, b)| {
            let distance = |road: &crate::map::Road| {
                road.points().point_along(road.length() * 0.5).xy().distance(vec2(x, y))
            };
            distance(a).total_cmp(&distance(b))
        })
        .map(|(id, _)| id)
        .unwrap()
}

#[test]
fn tram_street_only_stops_that_lose_service_block_the_conversion() {
    // Far along the arm that meets the street: untouched by the wider junction.
    let (mut sim, road) = street(false);
    let arm = road_at(&sim, 250.0, 130.0);
    add_stop(&mut sim, arm, |_| 70.0);
    let pattern = tram_pattern(&sim, road);
    preview(&sim, road, pattern).unwrap_or_else(|reason| {
        panic!("{reason:?} at {:?}", take_rejection_site());
    });

    // Beside the junction, where the track and the wider junction take the berth.
    let (mut sim, road) = street(false);
    let arm = road_at(&sim, 250.0, 130.0);
    add_stop(&mut sim, arm, |_| 16.0);
    let pattern = tram_pattern(&sim, road);
    assert_eq!(
        preview(&sim, road, pattern).err(),
        Some(Rejection::BusyConflict)
    );
    assert_eq!(
        take_rejection_site(),
        Some("validate_tram_access:stop_or_service_leg")
    );

    // The converted road's driving lane can still hold a bus when its berth fits.
    let (mut sim, road) = street(false);
    add_stop(&mut sim, road, |_| 60.0);
    let pattern = tram_pattern(&sim, road);
    let (command, _) = preview(&sim, road, pattern).unwrap();
    with_tram_commands_fixture(|| sim.apply_commands([&command]));
    assert_eq!(sim.read::<crate::map_dynamic::Transit>().stops.len(), 1);
}

#[test]
fn tram_street_checks_the_projected_mouth_at_a_twenty_degree_junction() {
    init_test_simulation();
    for (station, expected) in [(63.2, false), (66.5, true)] {
        let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
        let angle = 20_f32.to_radians();
        let center = vec3(250.0, 250.0, 10.0);
        let direction = vec3(angle.cos(), angle.sin(), 0.0);
        let pattern = LanePatternBuilder::new().parking(false).build();
        sim.apply_commands([&WorldCommand::MapMakeMultipleConnections(
            [center, center + Vec3::X * 300.0, center + direction * 300.0]
                .map(MapProject::ground)
                .to_vec(),
            vec![(0, 1, None, pattern.clone()), (0, 2, None, pattern)],
        )]);
        assert!(sim.read::<CommandOutcomes>().rejections_for(0).is_empty());
        let road = road_at(&sim, 400.0, 250.0);
        let arm = road_at(&sim, 391.0, 301.0);
        let interface = {
            let map = sim.map();
            map.roads()[arm].interface_from(map.roads()[arm].src)
        };
        add_stop(&mut sim, arm, |_| station - interface);
        let result = preview(&sim, road, tram_pattern(&sim, road));
        if expected {
            let (command, _) = result.unwrap();
            with_tram_commands_fixture(|| sim.apply_commands([&command]));
            assert!(sim.read::<CommandOutcomes>().road_edit(0).unwrap().is_ok());
            assert_eq!(sim.read::<crate::map_dynamic::Transit>().stops.len(), 1);
        } else {
            assert_eq!(
                result.err(),
                Some(Rejection::BusyConflict),
                "station {station}"
            );
            assert_eq!(
                take_rejection_site(),
                Some("validate_tram_access:stop_or_service_leg")
            );
        }
    }
}

#[test]
fn tram_street_identifies_the_shop_if_its_only_loading_bays_would_be_removed() {
    use crate::map::BuildingKind;
    use crate::map_dynamic::BuildingInfos;
    use geom::OBB;
    use prototypes::{BuildingGen, GoodsCompanyID};

    let (mut sim, road) = street(true);
    let arms: Vec<_> = sim.map().roads().keys().filter(|&id| id != road).collect();
    for arm in arms {
        let mut budget = PrepareBudget::for_preview(crate::map::MAX_WATER_BATCH_WORK);
        let expected = road_edit_stamp(&sim, arm, &mut budget).unwrap();
        let change = RoadUpgrade::Replace(LanePatternBuilder::new().parking(false).build());
        let quote = preview_road_upgrade(&sim, arm, expected, &change, &mut budget)
            .unwrap()
            .quote;
        sim.apply_commands([&WorldCommand::MapUpgradeRoad {
            road: arm,
            expected,
            change,
            quote,
        }]);
        assert!(sim.read::<CommandOutcomes>().road_edit(0).unwrap().is_ok());
    }
    let proto = GoodsCompanyID::new("commercial-l1");
    let shop = sim
        .map_mut()
        .build_special_building(
            &OBB::new(vec2(350.0, 228.0), Vec2::X, 12.0, 12.0),
            BuildingKind::GoodsCompany(proto),
            BuildingGen::NoWalkway {
                door_pos: vec2(0.0, -6.0),
            },
            None,
            Some(road),
        )
        .unwrap();
    sim.write::<BuildingInfos>().insert(shop);
    crate::souls::goods_company::company_soul(&mut sim, shop, proto).unwrap();
    assert_eq!(
        preview(&sim, road, tram_pattern(&sim, road)).err(),
        Some(Rejection::TramFrontageAccess(shop)),
    );
    assert_eq!(
        take_rejection_site(),
        Some("validate_tram_access:freight_loading")
    );
}

#[test]
fn tram_street_refuses_a_garage_fallback_across_a_sidewalk_break() {
    use crate::map::building_parking::{parking_entrance_near, GarageKind};

    let (mut sim, road) = street(true);
    let [house] = setback_houses(&mut sim, road, 1).try_into().unwrap();
    let stock = LanePatternBuilder::new().parking(false).build();
    let link = LanePatternBuilder::new()
        .parking(false)
        .sidewalk_sides(crate::map::RoadSides::new(false, false))
        .build();
    let ground = |x, y| MapProject::ground(vec3(x, y, 10.0));
    let linked = {
        let map = sim.map();
        map.project(vec3(450.0, 60.0, 10.0), 0.0, crate::map::ProjectFilter::ALL)
    };
    sim.apply_commands([&WorldCommand::MapMakeMultipleConnections(
        vec![linked, ground(560.0, 60.0), ground(560.0, 280.0)],
        vec![(0, 1, None, link), (1, 2, None, stock.clone())],
    )]);
    assert!(sim.read::<CommandOutcomes>().rejections_for(0).is_empty());
    let arms: Vec<_> = sim
        .map()
        .roads()
        .iter()
        .filter_map(|(id, arm)| {
            (id != road && arm.lanes_iter().any(|(_, kind)| kind == LaneKind::Parking))
                .then_some(id)
        })
        .collect();
    for arm in arms {
        let mut budget = PrepareBudget::for_preview(crate::map::MAX_WATER_BATCH_WORK);
        let expected = road_edit_stamp(&sim, arm, &mut budget).unwrap();
        let change = RoadUpgrade::Replace(stock.clone());
        let quote = preview_road_upgrade(&sim, arm, expected, &change, &mut budget)
            .unwrap()
            .quote;
        sim.apply_commands([&WorldCommand::MapUpgradeRoad {
            road: arm,
            expected,
            change,
            quote,
        }]);
        assert!(sim.read::<CommandOutcomes>().road_edit(0).unwrap().is_ok());
    }

    let entrance = parking_entrance_near(&sim.map(), vec3(542.0, 190.0, 10.0)).unwrap();
    sim.apply_commands([&WorldCommand::MapPlaceParkingGarage {
        kind: GarageKind::MultiStorey,
        entrance,
    }]);
    let garage = sim
        .read::<CommandOutcomes>()
        .parking_garage(0)
        .unwrap()
        .unwrap();
    {
        let map = sim.map();
        let gate = map.buildings()[garage].door_pos;
        let door = map.buildings()[house].door_pos;
        assert!(Itinerary::route(Tick(0), gate, door, &map, PathKind::Vehicle).is_some());
        assert!(Itinerary::route(Tick(0), gate, door, &map, PathKind::Pedestrian).is_none());
    }
    assert_eq!(
        preview(&sim, road, tram_pattern(&sim, road)).err(),
        Some(Rejection::TramFrontageAccess(house)),
    );
    assert_eq!(
        take_rejection_site(),
        Some("validate_tram_access:car_parking")
    );
}

#[test]
fn tram_street_refuses_when_only_the_fourth_garage_has_a_walk() {
    use crate::map::building_parking::{parking_entrance_near, GarageKind};
    use crate::transportation::DrivewayTraffic;

    init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let curb = LanePatternBuilder::new().build();
    let stock = LanePatternBuilder::new().parking(false).build();
    let link = LanePatternBuilder::new()
        .parking(false)
        .sidewalk_sides(crate::map::RoadSides::new(false, false))
        .build();
    let points = [
        (250., 200.),
        (450., 200.),
        (250., 60.),
        (450., 60.),
        (60., 60.),
        (510., 60.),
        (510., 310.),
        (120., 310.),
    ]
    .map(|(x, y)| MapProject::ground(vec3(x, y, 10.0)));
    // The north street has a driving connection to the house's street.
    // The sidewalk network reaches the garage on the southwest street.
    sim.apply_commands([&WorldCommand::MapMakeMultipleConnections(
        points.to_vec(),
        vec![
            (0, 1, None, curb),
            (0, 2, None, stock.clone()),
            (1, 3, None, stock.clone()),
            (2, 4, None, stock.clone()),
            (3, 5, None, link.clone()),
            (5, 6, None, link),
            (6, 7, None, stock),
        ],
    )]);
    assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
    let road = road_at(&sim, 350., 200.);
    let [house] = setback_houses(&mut sim, road, 1).try_into().unwrap();
    let garage_at = |sim: &mut Simulation, x, y| {
        let entrance = parking_entrance_near(&sim.map(), vec3(x, y, 10.0)).unwrap();
        sim.apply_commands([&WorldCommand::MapPlaceParkingGarage {
            kind: GarageKind::MultiStorey,
            entrance,
        }]);
        sim.read::<CommandOutcomes>()
            .parking_garage(0)
            .unwrap()
            .unwrap()
    };
    let walkable = garage_at(&mut sim, 125., 78.);
    assert!(preview(&sim, road, tram_pattern(&sim, road)).is_ok());
    let nearest = garage_at(&mut sim, 300., 292.);
    garage_at(&mut sim, 210., 292.);
    garage_at(&mut sim, 390., 292.);
    assert!(sim.building_parking(house).is_none());
    {
        let map = sim.map();
        let door = map.buildings()[house].door_pos;
        let traffic = sim.read::<DrivewayTraffic>();
        let ranked = traffic.properties.nearby_public_parking(door, 16);
        assert_eq!(ranked.len(), 4);
        assert_eq!(ranked[3], walkable);
        assert_eq!(
            traffic.properties.preferred_public_parking(door),
            Some(nearest)
        );
        for (index, garage) in ranked.into_iter().enumerate() {
            let gate = map.buildings()[garage].door_pos;
            assert!(Itinerary::route(Tick(0), gate, door, &map, PathKind::Vehicle).is_some());
            assert_eq!(
                crate::map_dynamic::parking_walk_reaches(&map, gate, door, false, &mut 2_048)
                    .unwrap(),
                index == 3
            );
        }
    }
    assert_eq!(
        preview(&sim, road, tram_pattern(&sim, road)).err(),
        Some(Rejection::TramFrontageAccess(house))
    );
    assert_eq!(
        take_rejection_site(),
        Some("validate_tram_access:car_parking")
    );
}

#[test]
fn tram_street_finds_a_garage_after_sixteen_closed_facilities() {
    use crate::map::building_parking::{parking_entrance_near, GarageKind};
    use crate::transportation::DrivewayTraffic;

    init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let curb = LanePatternBuilder::new().build();
    let stock = LanePatternBuilder::new().parking(false).build();
    let points = [
        (250., 200.),
        (450., 200.),
        (250., 60.),
        (450., 390.),
        (20., 330.),
        (205., 330.),
        (220., 330.),
        (400., 330.),
    ]
    .map(|(x, y)| MapProject::ground(vec3(x, y, 10.0)));
    sim.apply_commands([&WorldCommand::MapMakeMultipleConnections(
        points.to_vec(),
        vec![
            (0, 1, None, curb),
            (0, 2, None, stock.clone()),
            (1, 3, None, stock.clone()),
            (4, 5, None, stock.clone()),
            (6, 7, None, stock),
        ],
    )]);
    assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
    let road = road_at(&sim, 350., 200.);
    let [house] = setback_houses(&mut sim, road, 1).try_into().unwrap();
    let garage_at = |sim: &mut Simulation, x, y| {
        let entrance = parking_entrance_near(&sim.map(), vec3(x, y, 10.0))
            .unwrap_or_else(|| panic!("no garage entrance at ({x}, {y})"));
        sim.apply_commands([&WorldCommand::MapPlaceParkingGarage {
            kind: GarageKind::Underground,
            entrance,
        }]);
        sim.read::<CommandOutcomes>()
            .parking_garage(0)
            .unwrap()
            .unwrap_or_else(|reason| panic!("garage at ({x}, {y}): {reason:?}"))
    };
    sim.write::<crate::economy::Government>().money = prototypes::Money::new_bucks(1_000_000);
    for x in [60., 94., 128., 162., 258., 290., 322., 354.] {
        for y in [312., 348.] {
            let garage = garage_at(&mut sim, x, y);
            assert!(sim
                .write::<DrivewayTraffic>()
                .properties
                .set_open(garage, false));
        }
    }
    assert_eq!(
        preview(&sim, road, tram_pattern(&sim, road)).err(),
        Some(Rejection::TramFrontageAccess(house))
    );
    let garage = garage_at(&mut sim, 432., 325.);
    {
        let map = sim.map();
        let door = map.buildings()[house].door_pos;
        let traffic = sim.read::<DrivewayTraffic>();
        let parking = &traffic.properties;
        assert!(!parking.has_site(house));
        assert_eq!(parking.preferred_public_parking(door), None);
        assert!(parking
            .fallback_public_parking(door, None, true)
            .next()
            .is_none());
        assert_eq!(
            parking
                .fallback_public_parking(door, None, false)
                .collect::<Vec<_>>(),
            [garage]
        );
    }
    let (command, _) = preview(&sim, road, tram_pattern(&sim, road)).unwrap();
    with_tram_commands_fixture(|| sim.apply_commands([&command]));
    assert!(sim.read::<CommandOutcomes>().road_edit(0).unwrap().is_ok());
}

#[test]
fn tram_street_accepts_a_preferred_garage_with_a_long_fallback_walk() {
    use crate::map::building_parking::{parking_entrance_near, GarageKind};
    use crate::map_dynamic::{routing_changed_system, Destination, Router};
    use crate::transportation::{spawn_driving_vehicle, DrivewayTraffic, Location, VehicleKind};

    init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let curb = LanePatternBuilder::new().build();
    let stock = LanePatternBuilder::new().parking(false).build();
    let points = [
        (250., 200.),
        (490., 200.),
        (250., 60.),
        (490., 305.),
        (240., 305.),
    ]
    .map(|(x, y)| MapProject::ground(vec3(x, y, 10.0)));
    sim.apply_commands([&WorldCommand::MapMakeMultipleConnections(
        points.to_vec(),
        vec![
            (0, 1, None, curb),
            (0, 2, None, stock.clone()),
            (1, 3, None, stock.clone()),
            (3, 4, None, stock),
        ],
    )]);
    assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
    let road = road_at(&sim, 350., 200.);
    let [house] = setback_houses(&mut sim, road, 1).try_into().unwrap();
    let entrance = parking_entrance_near(&sim.map(), vec3(315., 288., 10.)).unwrap();
    sim.apply_commands([&WorldCommand::MapPlaceParkingGarage {
        kind: GarageKind::Underground,
        entrance,
    }]);
    let garage = sim
        .read::<CommandOutcomes>()
        .parking_garage(0)
        .unwrap()
        .unwrap();
    {
        let map = sim.map();
        let door = map.buildings()[house].door_pos;
        let gate = map.buildings()[garage].door_pos;
        assert_eq!(
            sim.read::<DrivewayTraffic>()
                .properties
                .preferred_public_parking(door),
            Some(garage)
        );
        assert!(
            crate::map_dynamic::parking_walk_reaches(&map, gate, door, false, &mut 2_048).unwrap()
        );
        assert!(
            !crate::map_dynamic::parking_walk_reaches(&map, gate, door, true, &mut 2_048).unwrap()
        );
    }

    let (command, _) = preview(&sim, road, tram_pattern(&sim, road)).unwrap();
    with_tram_commands_fixture(|| sim.apply_commands([&command]));
    assert!(sim.read::<CommandOutcomes>().road_edit(0).unwrap().is_ok());

    let driver = crate::souls::human::spawn_human(&mut sim, house).unwrap();
    let start = Transform::new(vec3(350., 200., 10.));
    let car = spawn_driving_vehicle(&mut sim, VehicleKind::Car, start).unwrap();
    let human = &mut sim.world.humans[driver];
    human.trans.pos = start.pos;
    human.location = Location::Vehicle(car);
    human.router = Router::new(Some(car));
    human.router.go_to(Destination::Building(house));
    assert!((0..8).any(|_| {
        let (world, resources) = sim.world_res();
        routing_changed_system(world, resources);
        world.humans[driver]
            .router
            .has_property_arrival(car, garage)
    }));
}

#[test]
fn tram_street_rebases_an_existing_garage_and_dispatches_bus_service() {
    use crate::map_dynamic::{transit, Transit};

    let (mut ctx, garage) = crate::world_command::street_with_a_public_garage();
    let before = ctx.g.building_parking(garage).unwrap().entrance;
    assert_eq!(
        preview(&ctx.g, before.road, tram_pattern(&ctx.g, before.road)).err(),
        Some(Rejection::BuildingOverlap),
    );

    // This street shares the garage's junction. Widening it changes the
    // garage road's clip while leaving room for the garage's driveway.
    let road = {
        let map = ctx.g.map();
        let junction = &map.intersections()[map.roads()[before.road].src];
        *junction.roads.iter().find(|&&id| id != before.road).unwrap()
    };
    add_stop(&mut ctx.g, road, |_| 50.0);
    add_stop(&mut ctx.g, road, |_| 110.0);
    let stops: Vec<_> = ctx.g.read::<Transit>().stops.keys().collect();
    ctx.apply(&[WorldCommand::TransitCreateLine { stops }]);
    let line = ctx.g.read::<Transit>().lines.keys().next().unwrap();

    let (command, _) = preview(&ctx.g, road, tram_pattern(&ctx.g, road)).unwrap();
    with_tram_commands_fixture(|| ctx.g.apply_commands([&command]));
    assert!(ctx
        .g
        .read::<CommandOutcomes>()
        .road_edit(0)
        .unwrap()
        .is_ok());
    let after = ctx.g.building_parking(garage).unwrap().entrance;
    assert_eq!(before.road, after.road);
    assert_ne!(before, after);
    assert_eq!(
        ctx.g
            .map()
            .pick_curb(after.road, after.side, after.station_cm),
        Some(after)
    );

    ctx.g.write::<Transit>().lines[line].target_vehicles = 1;
    let (world, resources) = ctx.g.world_res();
    transit::transit_dispatch_update(world, resources);
    crate::utils::scheduler::drain_commands(&mut ctx.g);
    assert!(ctx
        .g
        .read::<Transit>()
        .runs
        .values()
        .any(|run| run.line == line));
}

#[test]
fn tram_street_replays_a_recorded_conversion_at_the_refunded_quote() {
    use crate::economy::Government;
    use crate::utils::replay::{Replay, ReplayJson, SimulationReplayLoader};

    let (mut live, road) = street(true);
    let revision = crate::SnapshotRevision::new(1);
    let snapshot = live.encode_slot(revision).unwrap().into_snapshot_bytes();
    let mut playback =
        Simulation::load_compressed_snapshot(&snapshot, crate::MAX_SNAPSHOT_BYTES).unwrap();
    let (command, preview) = preview(&live, road, tram_pattern(&live, road)).unwrap();
    assert!(preview.refund > prototypes::Money::ZERO);
    let balance = live.read::<Government>().money;
    let start = live.read::<prototypes::GameTime>().tick;
    with_tram_commands_fixture(|| live.apply_commands([&command]));
    assert_eq!(live.read::<Government>().money, balance - preview.cost);
    let mut loader = SimulationReplayLoader::checkpoint_playback(
        start,
        revision,
        0,
        [(0, false, std::slice::from_ref(&command))],
    )
    .unwrap();
    with_tram_commands_fixture(|| {
        assert!(loader.advance_tick(&mut playback, &mut Simulation::schedule()));
    });
    assert!(playback
        .read::<CommandOutcomes>()
        .road_edit(0)
        .unwrap()
        .is_ok());
    assert_eq!(live.hashes(), playback.hashes());

    let mut old = Replay::default();
    old.version = "0.16.0+commands.10".into();
    old.enabled = true;
    old.registry = Some(prototypes::prototypes().fingerprint());
    old.push(start, command);
    let encoded = ReplayJson::encode_sidecar(&old, revision).unwrap();
    assert!(matches!(
        ReplayJson::decode_sidecar(&encoded, Some(revision)),
        Err(crate::SaveLoadError::IncompatibleReplay { .. })
    ));
    let restored = ReplayJson::decode_snapshot(&encoded).unwrap();
    assert!(restored.obsolete_recording_discarded());
    assert_eq!(restored.command_count(), 0);
}

#[test]
fn tram_street_a_walker_on_the_moved_sidewalk_is_routed_again_not_refused() {
    use crate::transportation::{put_pedestrian_in_transport_grid, Location, TransportGrid};

    let (mut sim, road) = street(true);
    let house = setback_houses(&mut sim, road, 1)[0];
    let (start, destination) = {
        let map = sim.map();
        let lane = map.roads()[road]
            .lanes_iter()
            .find(|&(_, kind)| kind == LaneKind::Walking)
            .unwrap()
            .0;
        let points = &map.lanes()[lane].points;
        (points.point_along(60.0), points.point_along(140.0))
    };
    let walk = Itinerary::route(Tick(0), start, destination, &sim.map(), PathKind::Pedestrian)
        .expect("a walking route along the sidewalk");
    let walker = crate::souls::human::spawn_human(&mut sim, house).unwrap();
    let collider = put_pedestrian_in_transport_grid(&mut sim.write::<TransportGrid>(), start);
    sim.world.edit_human(walker, |human| {
        human.location = Location::Outside;
        human.trans.pos = start;
        human.it = walk;
        human.collider = Some(collider);
    });
    let pattern = tram_pattern(&sim, road);
    let (command, _) = preview(&sim, road, pattern).unwrap_or_else(|reason| {
        panic!("{reason:?} at {:?}", take_rejection_site());
    });
    with_tram_commands_fixture(|| sim.apply_commands([&command]));
    assert!(sim.read::<CommandOutcomes>().road_edit(0).is_some_and(|edit| edit.is_ok()));
    assert!(sim.world.humans[walker].it.is_wait_for_reroute().is_some());
    let mut schedule = Simulation::schedule();
    schedule.retain_systems(|name| {
        matches!(name, "pedestrian_decision_system" | "transport_grid_synchronize" | "itinerary_update")
    });
    for _ in 0..900 {
        sim.tick(&mut schedule, &[]);
    }
    let map = sim.map();
    let human = &sim.world.humans[walker];
    assert!(human.trans.pos.is_finite());
    if let Some(step) = human.it.get_travers() {
        if let crate::map::TraverseKind::Lane(lane) = step.kind {
            assert!(map.get(lane).is_some(), "the walker is on a live lane");
        }
    }
    assert!(
        human.trans.pos.distance(destination) < start.distance(destination) - 5.0,
        "the walker must make progress toward {destination:?}, but is at {:?}",
        human.trans.pos
    );
}

#[test]
fn tram_street_conversion_is_deterministic_and_round_trips_through_a_save() {
    let run = || {
        let (mut sim, road) = street(true);
        setback_houses(&mut sim, road, 4);
        let pattern = tram_pattern(&sim, road);
        let (command, _) = preview(&sim, road, pattern).unwrap();
        with_tram_commands_fixture(|| sim.apply_commands([&command]));
        assert!(sim.read::<CommandOutcomes>().road_edit(0).is_some_and(|edit| edit.is_ok()));
        let mut schedule = Simulation::schedule();
        for _ in 0..200 {
            sim.tick(&mut schedule, &[]);
        }
        sim
    };
    let (first, second) = (run(), run());
    assert_eq!(first.hashes(), second.hashes());
    let bytes = first
        .encode_slot(crate::SnapshotRevision::new(1))
        .unwrap()
        .into_snapshot_bytes();
    let reopened =
        Simulation::load_compressed_snapshot(&bytes, crate::MAX_SNAPSHOT_BYTES).unwrap();
    assert_eq!(reopened.hashes(), first.hashes());
}
