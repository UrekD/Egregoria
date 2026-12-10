use super::TestCtx;
use crate::map::special_placement::{
    snap_special_building, PlacementError, PlacementFailure, SpecialBuildArgs,
};
use crate::map::{
    BuildingKind, LaneKind, LanePattern, LanePatternBuilder, Map, ProjectFilter, RoadID,
};
use crate::world_command::{CommandOutcomes, Rejection};
use crate::WorldCommand;
use geom::{vec2, vec3, Vec3};
use prototypes::{BuildingGen, GoodsCompanyID, Size2D};

fn street() -> LanePattern {
    LanePatternBuilder::new()
        .one_way(true)
        .parking(false)
        .build()
}

fn connect(test: &TestCtx, from: Vec3, to: Vec3, pattern: &LanePattern) -> RoadID {
    let mut map = test.g.map_mut();
    let filter = ProjectFilter::INTER | ProjectFilter::ROAD;
    let from = map.project(from, 0.0, filter);
    let to = map.project(to, 0.0, filter);
    map.make_connection(from, to, None, pattern).unwrap().1
}

fn snap_geometry(
    map: &Map,
    cursor: Vec3,
    size: Size2D,
) -> Result<SpecialBuildArgs, PlacementFailure> {
    snap_special_building(map, cursor, size, |_| Ok(())).map(|(snap, ())| snap)
}

#[test]
fn factory_uses_the_dead_end_frontage_on_a_two_way_street() {
    let test = TestCtx::new_fast();
    let id = connect(
        &test,
        vec3(100.0, 100.0, 0.0),
        vec3(200.0, 100.0, 0.0),
        &LanePatternBuilder::new().parking(false).build(),
    );
    let map = test.g.map();
    let road = map.get(id).unwrap();
    assert!(road.interfaced_points().length() < 80.0);
    let snap = snap_geometry(&map, vec3(150.0, 111.0, 0.0), Size2D::new(80.0, 80.0)).unwrap();
    assert_eq!(snap.connected_road, id);
    assert_eq!(snap.obb.center().x, 150.0);
}

#[test]
fn default_width_t_junction_allows_placement_beside_its_interface() {
    let test = TestCtx::new_fast();
    let pat = LanePatternBuilder::new().build();
    let junction = vec3(300.0, 200.0, 0.0);
    let id = connect(&test, vec3(100.0, 200.0, 0.0), junction, &pat);
    connect(&test, junction, vec3(300.0, 100.0, 0.0), &pat);
    connect(&test, junction, vec3(300.0, 300.0, 0.0), &pat);

    let map = test.g.map();
    let road = map.get(id).unwrap();
    assert_eq!(map.get(road.dst).unwrap().roads.len(), 3);
    let snap = snap_geometry(&map, vec3(250.0, 212.0, 0.0), Size2D::new(80.0, 80.0)).unwrap();
    assert_eq!(snap.connected_road, id);
    let end = road.interfaced_points().last().x;
    assert!((snap.obb.center().x + 40.0 - end).abs() < 0.01);
}

#[test]
fn a_gentle_inner_bend_clears_a_rectangular_footprint() {
    let test = TestCtx::new_fast();
    let mut map = test.g.map_mut();
    let from = map.project(vec3(80.0, 130.0, 0.0), 0.0, ProjectFilter::INTER);
    let to = map.project(vec3(380.0, 130.0, 0.0), 0.0, ProjectFilter::INTER);
    let (_, id) = map
        .make_connection(from, to, Some(vec2(230.0, 160.0)), &street())
        .unwrap();
    let snap = snap_geometry(&map, vec3(124.2224, 125.4925, 0.0), Size2D::new(40.0, 29.0)).unwrap();
    assert_eq!(snap.connected_road, id);
}

#[test]
fn clinic_preview_uses_the_command_road_access_check() {
    let mut test = TestCtx::new_fast();
    let elevated = connect(
        &test,
        vec3(100.0, 220.0, 18.4),
        vec3(139.0, 220.0, 18.4),
        &street(),
    );
    let flat = connect(
        &test,
        vec3(100.0, 285.0, 0.0),
        vec3(139.0, 285.0, 0.0),
        &street(),
    );
    let proto = GoodsCompanyID::new("clinic").prototype();
    let kind = BuildingKind::GoodsCompany(proto.id);
    let command = |pos, road| WorldCommand::MapBuildSpecialBuilding {
        pos,
        kind,
        gen: proto.bgen,
        zone: None,
        connected_road: Some(road),
    };
    let validate = |args: &SpecialBuildArgs| {
        let cmd = command(args.obb, args.connected_road);
        cmd.validate_and_price(&test.g)?;
        Ok(cmd)
    };

    let failure =
        snap_special_building(&test.g.map(), vec3(100.0, 218.0, 0.0), proto.size, validate)
            .unwrap_err();
    assert_eq!(
        failure.error,
        PlacementError::CommandRejected(Rejection::InvalidBuilding)
    );
    let attempted = failure.attempted.unwrap();
    assert_eq!(attempted.height, Some(0.0));
    assert_eq!(
        command(attempted.obb, elevated).validate_and_price(&test.g),
        Err(Rejection::InvalidBuilding)
    );

    let (snap, cmd) =
        snap_special_building(&test.g.map(), vec3(100.0, 283.0, 0.0), proto.size, validate)
            .unwrap();
    assert_eq!(snap.connected_road, flat);
    test.apply(&[cmd]);
    assert!(test.g.read::<CommandOutcomes>().last.is_empty());
    assert!(test.g.map().buildings().values().any(|b| b.kind == kind));
}

#[test]
fn rectangular_centered_door_sits_on_the_road_facing_edge() {
    for elbow in [None, Some(vec2(250.0, 140.0))] {
        for side in [-1.0, 1.0] {
            let mut test = TestCtx::new_fast();
            let (road, snap) = {
                let mut map = test.g.map_mut();
                let from = map.project(vec3(100.0, 130.0, 0.0), 0.0, ProjectFilter::INTER);
                let to = map.project(vec3(400.0, 130.0, 0.0), 0.0, ProjectFilter::INTER);
                let (_, road) = map.make_connection(from, to, elbow, &street()).unwrap();
                let usable = map.get(road).unwrap().interfaced_points().flatten();
                let middle = usable.point_along(usable.length() * 0.5);
                let cursor = (middle + vec2(0.0, 12.0 * side)).z(0.0);
                let snap = snap_geometry(&map, cursor, Size2D::new(40.0, 22.0)).unwrap();
                (road, snap)
            };
            let kind = BuildingKind::GoodsCompany(GoodsCompanyID::new("flour-factory"));
            test.apply(&[WorldCommand::MapBuildSpecialBuilding {
                pos: snap.obb,
                kind,
                gen: BuildingGen::CenteredDoor {
                    vertical_factor: 1.0,
                },
                zone: None,
                connected_road: Some(road),
            }]);
            assert!(test.g.read::<CommandOutcomes>().last.is_empty());
            let map = test.g.map();
            let building = map.buildings().values().find(|b| b.kind == kind).unwrap();
            assert_eq!(building.obb.corners, snap.obb.corners);
            assert_eq!(building.height, snap.height);
            let front = building.obb.segments()[0].middle();
            assert!(building.door_pos.xy().is_close(front, 0.01));
            assert!((building.obb.center().y - front.y) * side > 0.0);
        }
    }
}

#[test]
fn flour_factory_fits_on_a_100_m_street_and_commits_the_preview() {
    let mut test = TestCtx::new_fast();
    let road = connect(
        &test,
        vec3(100.0, 100.0, 0.0),
        vec3(200.0, 100.0, 0.0),
        &street(),
    );
    let proto = GoodsCompanyID::new("flour-factory").prototype();
    let cursor = vec3(150.0, 110.0, 0.0);
    let snap = snap_geometry(&test.g.map(), cursor, proto.size).unwrap();
    assert_eq!(snap.connected_road, road);
    assert_eq!(snap.obb.center().x, cursor.x);
    assert!(test
        .g
        .map()
        .spatial_map()
        .query(snap.obb, ProjectFilter::ROAD)
        .next()
        .is_none());

    let kind = BuildingKind::GoodsCompany(proto.id);
    test.apply(&[WorldCommand::MapBuildSpecialBuilding {
        pos: snap.obb,
        kind,
        gen: proto.bgen,
        zone: None,
        connected_road: Some(snap.connected_road),
    }]);
    assert!(test.g.read::<CommandOutcomes>().last.is_empty());
    let map = test.g.map();
    let building = map.buildings().values().find(|b| b.kind == kind).unwrap();
    assert_eq!(building.obb.corners, snap.obb.corners);
    assert_eq!(building.connected_road, Some(road));
    assert_eq!(building.height, snap.height);
    assert!(building.door_pos.y < building.obb.center().y);
    assert_eq!(
        snap_geometry(&map, cursor, proto.size).unwrap_err().error,
        PlacementError::Occupied,
    );
}

#[test]
fn coal_plant_reports_short_frontage_and_fits_on_a_longer_street() {
    let test = TestCtx::new_fast();
    let short = connect(
        &test,
        vec3(100.0, 100.0, 0.0),
        vec3(200.0, 100.0, 0.0),
        &street(),
    );
    let long = connect(
        &test,
        vec3(100.0, 300.0, 0.0),
        vec3(400.0, 300.0, 0.0),
        &street(),
    );
    let map = test.g.map();
    let size = Size2D::new(165.0, 165.0);
    let error = snap_geometry(&map, vec3(150.0, 88.0, 0.0), size)
        .unwrap_err()
        .error;
    let PlacementError::InsufficientFrontage {
        required_m,
        available_m,
    } = error
    else {
        panic!("expected insufficient frontage, got {error:?}");
    };
    assert!((required_m - 165.0).abs() < 0.01);
    assert!((available_m - map.get(short).unwrap().points().flatten().length()).abs() < 0.01);
    assert!((available_m - 100.0).abs() < 0.05);

    let snap = snap_geometry(&map, vec3(250.0, 312.0, 0.0), size).unwrap();
    assert_eq!(snap.connected_road, long);
    assert!(map
        .spatial_map()
        .query(snap.obb, ProjectFilter::ROAD)
        .next()
        .is_none());
}

#[test]
fn rectangular_footprint_clamps_along_the_road_and_clears_both_curbs() {
    let test = TestCtx::new_fast();
    let road = connect(
        &test,
        vec3(100.0, 100.0, 0.0),
        vec3(200.0, 100.0, 0.0),
        &street(),
    );
    let map = test.g.map();
    let road = map.get(road).unwrap();
    let size = Size2D::new(80.0, 40.0);
    for side in [-1.0, 1.0] {
        let snap = snap_geometry(&map, vec3(104.0, 100.0 + side * 10.0, 0.0), size).unwrap();
        assert_eq!(snap.connected_road, road.id);
        let start = road.points().first().x;
        assert!((snap.obb.center().x - (start + 20.0)).abs() < 0.01);
        let near_edge = snap
            .obb
            .corners
            .iter()
            .map(|p| (p.y - 100.0) * side)
            .reduce(f32::min)
            .unwrap();
        assert!((near_edge - (road.width * 0.5 + 0.25)).abs() < 0.01);
        assert!(map
            .spatial_map()
            .query(snap.obb, ProjectFilter::ROAD)
            .next()
            .is_none());
    }
}

#[test]
fn sidewalk_must_be_on_the_cursor_side() {
    let test = TestCtx::new_fast();
    let mut pattern = street();
    pattern
        .lanes_backward
        .retain(|&(kind, _)| kind != LaneKind::Walking);
    let road = connect(
        &test,
        vec3(100.0, 100.0, 0.0),
        vec3(200.0, 100.0, 0.0),
        &pattern,
    );
    let map = test.g.map();
    let size = Size2D::new(80.0, 40.0);
    assert_eq!(
        snap_geometry(&map, vec3(150.0, 90.0, 0.0), size)
            .unwrap()
            .connected_road,
        road,
    );
    let failure = snap_geometry(&map, vec3(150.0, 110.0, 0.0), size).unwrap_err();
    assert_eq!(failure.error, PlacementError::NoSidewalk);
    let setback = (size.w + map.get(road).unwrap().width) * 0.5 + 0.25;
    assert_eq!(
        failure.attempted.unwrap().obb.center(),
        vec2(150.0, 100.0 + setback)
    );
}

#[test]
fn intersection_inside_the_footprint_blocks_placement() {
    let test = TestCtx::new_fast();
    connect(
        &test,
        vec3(100.0, 100.0, 0.0),
        vec3(200.0, 100.0, 0.0),
        &street(),
    );
    test.g.map_mut().add_intersection(vec3(150.0, 155.0, 0.0));
    assert_eq!(
        snap_geometry(
            &test.g.map(),
            vec3(150.0, 110.0, 0.0),
            Size2D::new(80.0, 80.0)
        )
        .unwrap_err()
        .error,
        PlacementError::IntersectionOverlap,
    );
}

#[test]
fn road_candidates_break_distance_ties_by_id_and_skip_blocked_roads() {
    let test = TestCtx::new_fast();
    let a = connect(
        &test,
        vec3(100.0, 100.0, 0.0),
        vec3(300.0, 100.0, 0.0),
        &street(),
    );
    let b = connect(
        &test,
        vec3(100.0, 140.0, 0.0),
        vec3(300.0, 140.0, 0.0),
        &street(),
    );
    let cursor = vec3(200.0, 120.0, 0.0);
    let size = Size2D::new(12.0, 40.0);
    let snap = snap_geometry(&test.g.map(), cursor, size).unwrap();
    assert_eq!(snap.connected_road, a.min(b));
    assert!(!snap.using_fallback);

    let blocked = snap.obb.center().z(0.0);
    test.g.map_mut().add_intersection(blocked);
    let fallback = snap_geometry(&test.g.map(), cursor, size).unwrap();
    assert_eq!(fallback.connected_road, a.max(b));
    assert!(fallback.using_fallback);

    let side = (blocked.y - cursor.y).signum();
    let nearer_cursor = cursor + Vec3::y(side * 10.0);
    let failure = snap_geometry(&test.g.map(), nearer_cursor, size).unwrap_err();
    assert_eq!(failure.error, PlacementError::IntersectionOverlap);
    assert_eq!(failure.attempted.unwrap().obb.center(), blocked.xy());
}

#[test]
fn road_candidates_rank_by_horizontal_distance() {
    let test = TestCtx::new_fast();
    let closest = connect(
        &test,
        vec3(100.0, 100.0, 24.0),
        vec3(300.0, 100.0, 24.0),
        &street(),
    );
    connect(
        &test,
        vec3(100.0, 120.0, 0.0),
        vec3(300.0, 120.0, 0.0),
        &street(),
    );
    let snap = snap_geometry(
        &test.g.map(),
        vec3(200.0, 98.0, 0.0),
        Size2D::new(12.0, 40.0),
    )
    .unwrap();
    assert_eq!(snap.connected_road, closest);
    assert!(!snap.using_fallback);
}

#[test]
fn road_bending_into_its_own_footprint_blocks_placement() {
    let test = TestCtx::new_fast();
    let mut map = test.g.map_mut();
    let from = map.project(vec3(100.0, 120.0, 0.0), 0.0, ProjectFilter::INTER);
    let to = map.project(vec3(320.0, 120.0, 0.0), 0.0, ProjectFilter::INTER);
    let (_, id) = map
        .make_connection(from, to, Some(vec2(210.0, 330.0)), &street())
        .unwrap();
    let road = map.get(id).unwrap();
    let usable = road.interfaced_points().flatten();
    let midpoint = usable.point_along(usable.length() * 0.5);
    let size = Size2D::new(80.0, 80.0);
    assert_eq!(
        snap_geometry(&map, (midpoint - vec2(0.0, 12.0)).z(0.0), size)
            .unwrap_err()
            .error,
        PlacementError::Occupied,
    );
    let outer = snap_geometry(&map, (midpoint + vec2(0.0, 12.0)).z(0.0), size).unwrap();
    assert_eq!(outer.connected_road, id);
    assert!(map
        .spatial_map()
        .query(outer.obb, ProjectFilter::ROAD)
        .next()
        .is_none());
}

#[test]
fn slopes_use_horizontal_frontage() {
    let test = TestCtx::new_fast();
    let id = connect(
        &test,
        vec3(100.0, 100.0, 10.0),
        vec3(200.0, 100.0, 26.0),
        &street(),
    );
    let map = test.g.map();
    let points = map.get(id).unwrap().points();
    let available = points.flatten().length();
    assert!(points.length() > available + 0.5);
    let required = (available + points.length()) * 0.5;
    let error = snap_geometry(&map, vec3(150.0, 110.0, 18.0), Size2D::new(40.0, required))
        .unwrap_err()
        .error;
    assert_eq!(
        error,
        PlacementError::InsufficientFrontage {
            required_m: required,
            available_m: available,
        }
    );
}

#[test]
fn warehouse_meshes_stay_inside_their_snapped_footprint_on_both_road_sides() {
    use geom::{Intersect, Polygon};
    use prototypes::RenderAsset;

    // Warehouses render as lettered placeholder boxes drawn at exactly their
    // footprint, so the snapped footprint itself must stay clear of the road.

    for name in ["small-depot", "large-warehouse"] {
        for side in [-1.0, 1.0] {
            let test = TestCtx::new_fast();
            let proto = GoodsCompanyID::new(name).prototype();
            assert!(
                matches!(proto.asset, RenderAsset::Sprite { .. }),
                "{name}: a mesh asset needs its model extents checked here",
            );
            let id = connect(
                &test,
                vec3(100.0, 100.0, 0.0),
                vec3(400.0, 100.0, 0.0),
                &street(),
            );
            let map = test.g.map();
            let cursor = vec3(250.0, 100.0 + side * 12.0, 0.0);
            let snap = snap_geometry(&map, cursor, proto.size).unwrap();
            assert_eq!(snap.connected_road, id);

            let mesh = snap.obb;
            let road = map.get(id).unwrap();
            assert!(
                !road
                    .boldline()
                    .intersects(&Polygon::from(mesh.corners.as_slice())),
                "{name} on side {side}: the mesh clips the road",
            );
            let footprint = snap.obb.expand(0.01);
            for corner in mesh.corners {
                assert!(
                    footprint.contains(corner),
                    "{name} on side {side}: mesh corner {corner:?} outside {:?}",
                    snap.obb.corners,
                );
            }
        }
    }
}

#[test]
fn area1_solar_farm_output_scales_with_its_zone_area() {
    use crate::economy::Government;
    use crate::map::{Zone, MAX_ZONE_AREA};
    use crate::map_dynamic::{active_business, effective_load, BuildingInfos};
    use geom::{OBB, Polygon, Vec2};
    use prototypes::Money;

    let mut test = TestCtx::new_fast();
    let road = connect(
        &test,
        vec3(100.0, 100.0, 0.0),
        vec3(400.0, 100.0, 0.0),
        &LanePatternBuilder::new().parking(false).build(),
    );
    let proto = GoodsCompanyID::new("solar-panel").prototype();
    let kind = BuildingKind::GoodsCompany(proto.id);
    // A 200 × 100 m farm covers 20 000 m², 40 % of MAX_ZONE_AREA, beside the road.
    let obb = OBB::new(vec2(200.0, 170.0), Vec2::X, 200.0, 100.0);
    let zone = Zone::new(Polygon::from(obb.corners.as_slice()), Vec2::X);
    let zone_area = zone.area;
    let command = WorldCommand::MapBuildSpecialBuilding {
        pos: obb,
        kind,
        gen: proto.bgen,
        zone: Some(zone),
        connected_road: Some(road),
    };
    assert!(command.validate_and_price(&test.g).is_ok());
    test.apply(&[command]);
    crate::souls::add_souls_to_empty_buildings(&mut test.g);

    let id = test
        .g
        .map()
        .buildings()
        .values()
        .find(|b| b.kind == kind)
        .unwrap()
        .id;
    let grown = OBB::new(vec2(200.0, 180.0), Vec2::X, 200.0, 120.0);
    let command = WorldCommand::UpdateZone {
        building: id,
        zone: Zone::new(Polygon::from(grown.corners.as_slice()), Vec2::X),
    };
    let cost = Money::new_bucks(800);
    let before = test.g.read::<Government>().money;
    assert_eq!(command.preview(&test.g).unwrap().cost, cost);
    test.apply(&[command]);
    assert_eq!(test.g.read::<Government>().money, before - cost);

    let map = test.g.map();
    let building = map.get(id).unwrap();
    assert_eq!(building.zone.as_ref().unwrap().area, zone_area + 4000.0);
    let infos = test.g.read::<BuildingInfos>();
    let load = effective_load(
        building,
        None,
        active_business(building, &infos, test.g.world()),
    );
    // The tool readout repeats this formula: power_production × area / MAX_ZONE_AREA,
    // unstaffed (n_workers = 0 ⇒ staffing 1).
    let per_area = proto.power_production.expect("a solar farm produces").watts() as f64;
    let expected = per_area * f64::from(zone_area + 4000.0) / f64::from(MAX_ZONE_AREA);
    let produced = load.power_production.watts() as f64;
    assert!(
        (produced - expected).abs() <= 1.0,
        "{produced} W produced, expected {expected} W"
    );
    drop(infos);
    drop(map);

    let shrink = WorldCommand::UpdateZone {
        building: id,
        zone: Zone::new(Polygon::from(obb.corners.as_slice()), Vec2::X),
    };
    assert_eq!(shrink.preview(&test.g).unwrap().cost, -cost);
    test.apply(&[shrink]);
    assert_eq!(test.g.read::<Government>().money, before);
}

#[test]
fn area1_commands_share_frontage_and_clearance_checks() {
    use crate::map::Zone;
    use geom::{Polygon, Vec2, OBB};

    let mut test = TestCtx::new_fast();
    test.g = crate::Simulation::new_authored_flat(1, 0).unwrap();
    let far = connect(
        &test,
        vec3(100.0, 205.0, 0.0),
        vec3(400.0, 205.0, 0.0),
        &street(),
    );
    let rail = connect(
        &test,
        vec3(100.0, 166.0, 0.0),
        vec3(400.0, 166.0, 0.0),
        &LanePatternBuilder::new().rail(true).build(),
    );
    let near = connect(
        &test,
        vec3(100.0, 100.0, 0.0),
        vec3(400.0, 100.0, 0.0),
        &street(),
    );
    let solar = GoodsCompanyID::new("solar-panel").prototype();
    let kind = BuildingKind::GoodsCompany(solar.id);
    let rect = |center, width, height| OBB::new(center, Vec2::X, width, height);
    let zone = |shape: OBB| Zone::new(Polygon::from(shape.corners.as_slice()), Vec2::X);
    let build = |shape, road| WorldCommand::MapBuildSpecialBuilding {
        pos: shape,
        kind,
        gen: solar.bgen,
        zone: Some(zone(shape)),
        connected_road: road,
    };
    let rejected = |test: &TestCtx, command: WorldCommand, reason| {
        assert_eq!(command.preview(&test.g).err(), Some(reason));
        assert_eq!(command.validate_and_price(&test.g), Err(reason));
    };

    let shape = rect(vec2(220.0, 135.0), 64.0, 32.0);
    // Both streets are in range. The closer driving frontage wins even though
    // its road was added last. Nearby rail does not supply driving access.
    assert_eq!(
        test.g
            .map()
            .solar_access_road(&shape, &zone(shape), solar.bgen),
        Some(near)
    );
    assert!(build(shape, Some(far)).preview(&test.g).is_ok());
    rejected(
        &test,
        build(shape, Some(rail)),
        Rejection::InvalidConnection,
    );
    rejected(&test, build(shape, None), Rejection::InvalidConnection);
    rejected(
        &test,
        build(rect(vec2(220.0, 100.0), 64.0, 32.0), Some(near)),
        Rejection::RoadOverlap,
    );
    test.apply(&[build(shape, Some(near))]);
    let farm = test
        .g
        .map()
        .buildings()
        .values()
        .find(|b| b.kind == kind)
        .unwrap()
        .id;
    let resize = |shape| WorldCommand::UpdateZone {
        building: farm,
        zone: zone(shape),
    };
    rejected(
        &test,
        resize(rect(vec2(220.0, 122.0), 64.0, 56.0)),
        Rejection::RoadOverlap,
    );
    rejected(
        &test,
        resize(rect(vec2(250.0, 135.0), 16.0, 16.0)),
        Rejection::InvalidZone,
    );

    let store = GoodsCompanyID::new("supermarket").prototype();
    let other = rect(vec2(278.0, 142.0), 24.0, 12.0);
    let store = WorldCommand::MapBuildSpecialBuilding {
        pos: other,
        kind: BuildingKind::GoodsCompany(store.id),
        gen: store.bgen,
        zone: None,
        connected_road: Some(near),
    };
    assert!(store.preview(&test.g).is_ok());
    test.apply(&[store]);
    rejected(&test, build(other, Some(near)), Rejection::BuildingOverlap);
    rejected(
        &test,
        resize(rect(vec2(242.0, 135.0), 100.0, 32.0)),
        Rejection::BuildingOverlap,
    );

    test.g
        .carve_river(&[vec2(24.0, 135.0), vec2(56.0, 135.0)], 32.0, 2.0)
        .unwrap();
    rejected(
        &test,
        build(rect(vec2(66.0, 135.0), 24.0, 20.0), Some(near)),
        Rejection::WetFootprint,
    );
    rejected(
        &test,
        resize(rect(vec2(146.0, 135.0), 212.0, 32.0)),
        Rejection::WetFootprint,
    );
}

#[test]
fn area1_shrinking_a_farm_releases_land_for_another_farm() {
    use crate::map::Zone;
    use common::saveload::{Bincode, Encoder};
    use geom::{Polygon, Shape, Vec2, OBB};

    let mut test = TestCtx::new_fast();
    test.g = crate::Simulation::new_authored_flat(1, 0).unwrap();
    let road = connect(
        &test,
        vec3(100.0, 100.0, 0.0),
        vec3(400.0, 100.0, 0.0),
        &street(),
    );
    let solar = GoodsCompanyID::new("solar-panel").prototype();
    let kind = BuildingKind::GoodsCompany(solar.id);
    let zone = |shape: OBB| Zone::new(Polygon::from(shape.corners.as_slice()), Vec2::X);
    let build = |shape| WorldCommand::MapBuildSpecialBuilding {
        pos: shape,
        kind,
        gen: solar.bgen,
        zone: Some(zone(shape)),
        connected_road: Some(road),
    };

    let original = OBB::new(vec2(220.0, 150.0), Vec2::X, 128.0, 48.0);
    let strip = OBB::new(vec2(262.0, 150.0), Vec2::X, 32.0, 48.0);
    test.apply(&[build(original)]);
    let farm = test
        .g
        .map()
        .buildings()
        .values()
        .find(|b| b.kind == kind)
        .unwrap()
        .id;
    assert_eq!(
        build(strip).preview(&test.g).err(),
        Some(Rejection::BuildingOverlap)
    );

    let smaller = OBB::new(vec2(196.0, 150.0), Vec2::X, 80.0, 48.0);
    let resize = WorldCommand::UpdateZone {
        building: farm,
        zone: zone(smaller),
    };
    assert!(resize.preview(&test.g).is_ok());
    test.apply(&[resize]);
    let purchase = build(strip);
    purchase.preview(&test.g).unwrap();

    // Reloading reconstructs the spatial index from the saved geometry.
    let mut reloaded: crate::Simulation =
        Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap();
    let regrow = WorldCommand::UpdateZone {
        building: farm,
        zone: zone(original),
    };
    for city in [&mut test.g, &mut reloaded] {
        assert!(!city
            .map()
            .spatial_map()
            .building_candidates(strip.bbox())
            .any(|id| id == farm));
        city.apply_commands([&purchase]);
        assert_eq!(regrow.preview(city).err(), Some(Rejection::BuildingOverlap));
        let map = city.map();
        assert_eq!(map.get(farm).unwrap().zone.as_ref().unwrap().area, 3840.0);
        assert_eq!(
            map.buildings().values().filter(|b| b.kind == kind).count(),
            2
        );
    }
}

#[test]
fn area1_tiled_frontage_skips_the_nearest_road_when_its_connector_is_unowned() {
    use crate::map::{LandDenial, LandOwnership, LandTileId, OwnedTileRect, TileExtent, Zone};
    use geom::{Polygon, Vec2, OBB};

    let mut test = TestCtx::new_fast();
    test.g = crate::Simulation::new_authored_flat(4, 0).unwrap();
    let pattern = LanePatternBuilder::new()
        .one_way(true)
        .parking(false)
        .sidewalks(false)
        .build();
    let near = connect(
        &test,
        vec3(1036.0, 632.0, 0.0),
        vec3(1036.0, 912.0, 0.0),
        &pattern,
    );
    let far = connect(
        &test,
        vec3(900.0, 632.0, 0.0),
        vec3(900.0, 912.0, 0.0),
        &pattern,
    );
    let solar = GoodsCompanyID::new("solar-panel").prototype();
    let shape = OBB::new(vec2(970.0, 752.0), Vec2::X, 32.0, 64.0);
    let zone = Zone::new(Polygon::from(shape.corners.as_slice()), Vec2::X);
    let build = |road| WorldCommand::MapBuildSpecialBuilding {
        pos: shape,
        kind: BuildingKind::GoodsCompany(solar.id),
        gen: solar.bgen,
        zone: Some(zone.clone()),
        connected_road: Some(road),
    };
    assert_eq!(
        test.g.map().solar_access_road(&shape, &zone, solar.bgen),
        Some(near)
    );
    let unowned = LandTileId { x: 2, y: 1 };
    test.g.map_mut().install_land_ownership(
        LandOwnership::tiled(
            TileExtent {
                width: 4,
                height: 4,
            },
            OwnedTileRect {
                origin: LandTileId { x: 1, y: 1 },
                width: 1,
                height: 1,
            },
            Default::default(),
        )
        .unwrap(),
    );
    assert_eq!(
        build(near).preview(&test.g).err(),
        Some(Rejection::LandDenied(LandDenial::Unowned(unowned)))
    );
    assert!(build(far).preview(&test.g).is_ok());
    let selected = test
        .g
        .map()
        .solar_access_road(&shape, &zone, solar.bgen)
        .unwrap();
    assert_eq!(selected, far);
    test.apply(&[build(selected)]);
    assert!(test
        .g
        .map()
        .buildings()
        .values()
        .any(|b| b.kind.is_solar_farm() && b.connected_road == Some(far)));
}
