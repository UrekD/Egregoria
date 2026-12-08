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
        .insert((road, houses[0]));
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
    assert_eq!(preview(&sim, road, pattern).err(), Some(Rejection::BuildingOverlap));
    assert_eq!(take_rejection_site(), Some("prepare_curb_edit:building_overlap"));
}

fn tram_state(speed: f32, dir: Vec2) -> crate::transportation::TransportState {
    crate::transportation::TransportState {
        dir,
        speed,
        radius: 13.0,
        height: 10.0,
        group: crate::transportation::TransportationGroup::Vehicles,
        flag: 0,
    }
}

#[test]
fn tram_street_a_crossing_yields_to_a_tram_by_speed_and_distance() {
    use crate::transportation::tram_footprint::Footprint;
    use crate::transportation::TransportGrid;
    use geom::{vec2, AABB};

    let crossing = AABB::new_ll_ur(vec2(100.0, 0.0), vec2(104.0, 8.0));
    let secs = 3.2;
    let threat = |at: Vec2, speed: f32| {
        let mut grid = TransportGrid::new(50);
        assert!(!grid.tram_threat(crossing, secs), "no tram, no threat");
        let handle = grid.insert(at, tram_state(speed, Vec2::X));
        grid.set_tram_body(handle, Footprint::Disc(13.0));
        grid.maintain_deterministic();
        grid.tram_threat(crossing, secs)
    };
    // A stopped tram yields only when its body is about to touch the crossing.
    assert!(threat(vec2(85.0, 4.0), 0.0));
    assert!(!threat(vec2(60.0, 4.0), 0.0));
    // A moving one is held back by what it covers meanwhile and by its braking distance.
    assert!(threat(vec2(30.0, 4.0), 12.0));
    assert!(!threat(vec2(-80.0, 4.0), 12.0));
    // Speed alone is not enough: the tram must be near.
    assert!(!threat(vec2(-300.0, 4.0), 20.0));
    // Cars and buses are not trams.
    let mut grid = TransportGrid::new(50);
    grid.insert(vec2(102.0, 4.0), crate::transportation::TransportState { radius: 4.5, ..tram_state(0.0, Vec2::X) });
    grid.maintain_deterministic();
    assert!(!grid.tram_threat(crossing, secs));
}

/// A driveway beside the track: the car held at its mouth waits while a tram is close, and
/// crosses once the tram has gone by.
#[test]
fn tram_street_a_driveway_waits_for_a_tram_and_goes_once_it_has_passed() {
    use crate::map::{RoadSide, TurnKind};
    use crate::map_dynamic::distance_on_path;
    use crate::transportation::{
        spawn_driving_tram, spawn_driving_vehicle, DrivewayPhase, DrivewayPortal, DrivewayTraffic,
        VehicleKind,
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
    let tram = spawn_driving_tram(&mut sim, pose, route).expect("the tram fits on its track");
    let car = spawn_driving_vehicle(&mut sim, VehicleKind::Car, approach).unwrap();
    portal.hold(&mut sim, car).unwrap();

    let mut schedule = Simulation::schedule();
    let mut held = 0;
    let mut crossed = false;
    for _ in 0..3_000 {
        sim.tick(&mut schedule, &[]);
        if sim.read::<DrivewayTraffic>().phase(portal) == Some(DrivewayPhase::Held) {
            held += 1;
        } else {
            crossed = true;
            break;
        }
    }
    assert!(held >= 100, "the car waited for the tram ({held} ticks)");
    assert!(crossed, "the car crossed once the tram had gone");
    let ahead = (sim.world.vehicles[tram].trans.pos - approach.pos).dot(approach.dir);
    assert!(ahead > 0.0, "the tram was past the crossing, {ahead} m ahead");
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
    assert_eq!(preview(&sim, road, pattern).err(), Some(Rejection::BusyConflict));
    assert_eq!(take_rejection_site(), Some("check_tram_conversion:stop_loses_service"));

    // On the converted road itself.
    let (mut sim, road) = street(false);
    add_stop(&mut sim, road, |_| 60.0);
    let pattern = tram_pattern(&sim, road);
    assert_eq!(preview(&sim, road, pattern).err(), Some(Rejection::BusyConflict));
    assert_eq!(take_rejection_site(), Some("check_tram_conversion:stop_loses_service"));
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
    let mut schedule = Simulation::schedule();
    for _ in 0..300 {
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
        human.it.has_ended(0.0) || human.it.get_travers().is_some() || human.it.is_inert(),
        "the walker has a route again or has arrived"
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
