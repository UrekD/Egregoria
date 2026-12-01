//! Edits that reach the roads of parking entrances are staged on a copy of the map: a batch
//! copies the map once, and what the staging stands behind holds through the command path.

use crate::map::building_parking::{parking_entrance_near, GarageKind};
use crate::map::{map_clones, BuildingID, MapProject, ProjectFilter, SmallRoadPreset};
use crate::tests::TestCtx;
use crate::world_command::{CommandOutcomes, WorldCommand};
use geom::{vec3, Vec3};

/// A loop of streets with a public garage on each of its four sides.
fn four_streets_with_garages() -> (TestCtx, Vec<BuildingID>) {
    let mut ctx = TestCtx::new();
    ctx.build_roads(&[
        vec3(75.0, 100.0, 0.0),
        vec3(450.0, 100.0, 0.0),
        vec3(450.0, 280.0, 0.0),
        vec3(75.0, 280.0, 0.0),
        vec3(75.0, 100.0, 0.0),
    ]);
    let mut garages = Vec::new();
    for near in [
        vec3(150.0, 119.0, 0.0),
        vec3(431.0, 190.0, 0.0),
        vec3(350.0, 261.0, 0.0),
        vec3(94.0, 190.0, 0.0),
    ] {
        let entrance = parking_entrance_near(&ctx.g.map(), near).unwrap();
        ctx.g.apply_commands([&WorldCommand::MapPlaceParkingGarage {
            kind: GarageKind::MultiStorey,
            entrance,
        }]);
        garages.push(
            ctx.g
                .read::<CommandOutcomes>()
                .parking_garage(0)
                .unwrap()
                .unwrap(),
        );
    }
    (ctx, garages)
}

fn follows_its_road(ctx: &TestCtx, garage: BuildingID) {
    let entrance = ctx.g.building_parking(garage).unwrap().entrance;
    assert_eq!(
        ctx.g
            .map()
            .pick_curb(entrance.road, entrance.side, entrance.station_cm),
        Some(entrance),
        "{garage:?} lost its entrance"
    );
}

/// A link off the street at `on`, to a point on the ground.
fn link(ctx: &TestCtx, on: Vec3, to: Vec3) -> (MapProject, MapProject) {
    (
        ctx.g.map().project(on, 2.0, ProjectFilter::ROAD),
        MapProject::ground(to),
    )
}

fn batch(ctx: &TestCtx, links: &[(Vec3, Vec3)]) -> WorldCommand {
    let pattern = SmallRoadPreset::LocalOneWay {
        curb_parking: false,
    }
    .lane_pattern();
    let mut projects = Vec::new();
    let mut batch = Vec::new();
    for &(on, to) in links {
        let (from, to) = link(ctx, on, to);
        batch.push((projects.len(), projects.len() + 1, None, pattern.clone()));
        projects.extend([from, to]);
    }
    WorldCommand::MapMakeMultipleConnections(projects, batch)
}

const OFF_EVERY_STREET: [(Vec3, Vec3); 4] = [
    (vec3(330.0, 100.0, 0.0), vec3(330.0, 160.0, 0.0)),
    (vec3(450.0, 130.0, 0.0), vec3(390.0, 130.0, 0.0)),
    (vec3(170.0, 280.0, 0.0), vec3(170.0, 220.0, 0.0)),
    (vec3(75.0, 240.0, 0.0), vec3(135.0, 240.0, 0.0)),
];

// Each link reaches the street of a different garage: the map is copied for the first, and
// that copy takes the others, instead of one copy per link.
#[test]
fn a_batch_of_links_that_reach_garages_copies_the_map_once() {
    let (mut ctx, garages) = four_streets_with_garages();
    let command = batch(&ctx, &OFF_EVERY_STREET);
    let roads = ctx.g.map().roads().len();

    let before = map_clones();
    ctx.g.apply_commands([&command]);
    let copies = map_clones() - before;

    let outcome = ctx
        .g
        .read::<CommandOutcomes>()
        .connection_batch(0)
        .unwrap()
        .links
        .clone();
    assert!(outcome.iter().all(Result::is_ok), "{outcome:?}");
    assert_eq!(
        ctx.g.map().roads().len(),
        roads + 4 * 2,
        "four splits and four links"
    );
    assert_eq!(
        copies, 1,
        "the map was copied {copies} times for four links"
    );
    for garage in garages {
        follows_its_road(&ctx, garage);
    }
}

#[test]
fn a_batch_that_reaches_no_garage_copies_nothing() {
    let (mut ctx, _) = four_streets_with_garages();
    let command = batch(&ctx, &[(vec3(300.0, 100.0, 0.0), vec3(300.0, 40.0, 0.0))]);
    // A link off a street with a garage on it reaches it. One that starts in the open does not.
    let open = WorldCommand::MapMakeMultipleConnections(
        vec![
            MapProject::ground(vec3(150.0, 150.0, 0.0)),
            MapProject::ground(vec3(210.0, 150.0, 0.0)),
        ],
        vec![(
            0,
            1,
            None,
            SmallRoadPreset::LocalOneWay {
                curb_parking: false,
            }
            .lane_pattern(),
        )],
    );
    let before = map_clones();
    ctx.g.apply_commands([&open]);
    assert_eq!(
        map_clones() - before,
        0,
        "a link in the open copied the map"
    );
    let before = map_clones();
    ctx.g.apply_commands([&command]);
    assert_eq!(map_clones() - before, 1);
}

#[test]
fn a_single_link_that_reaches_a_garage_copies_the_map_once() {
    let (mut ctx, garages) = four_streets_with_garages();
    let (from, to) = link(&ctx, vec3(330.0, 100.0, 0.0), vec3(330.0, 160.0, 0.0));
    let command = WorldCommand::MapMakeConnection {
        from,
        to,
        inter: None,
        pat: SmallRoadPreset::LocalOneWay {
            curb_parking: false,
        }
        .lane_pattern(),
    };
    let before = map_clones();
    ctx.g.apply_commands([&command]);
    assert_eq!(map_clones() - before, 1);
    for garage in garages {
        follows_its_road(&ctx, garage);
    }
}

// A road that survives an edit is retrimmed by it all the same: a link that joins the corner
// where a garage's street starts takes a third arm, which re-clips both streets there.
#[test]
fn a_link_at_a_corner_keeps_the_garage_of_the_street_beside_it() {
    let mut ctx = TestCtx::new();
    ctx.build_roads(&[
        vec3(75.0, 100.0, 0.0),
        vec3(450.0, 100.0, 0.0),
        vec3(450.0, 280.0, 0.0),
        vec3(75.0, 280.0, 0.0),
        vec3(75.0, 100.0, 0.0),
    ]);
    let entrance = parking_entrance_near(&ctx.g.map(), vec3(90.0, 135.0, 0.0)).unwrap();
    ctx.g.apply_commands([&WorldCommand::MapPlaceParkingGarage {
        kind: GarageKind::MultiStorey,
        entrance,
    }]);
    let garage = ctx
        .g
        .read::<CommandOutcomes>()
        .parking_garage(0)
        .unwrap()
        .unwrap();
    let corner = ctx
        .g
        .map()
        .project(vec3(75.0, 100.0, 0.0), 2.0, ProjectFilter::INTER);
    let command = WorldCommand::MapMakeMultipleConnections(
        vec![corner, MapProject::ground(vec3(30.0, 60.0, 0.0))],
        vec![(
            0,
            1,
            None,
            SmallRoadPreset::LocalOneWay {
                curb_parking: false,
            }
            .lane_pattern(),
        )],
    );
    let roads = ctx.g.map().roads().len();
    ctx.g.apply_commands([&command]);
    let outcome = ctx
        .g
        .read::<CommandOutcomes>()
        .connection_batch(0)
        .unwrap()
        .links
        .clone();
    assert!(outcome[0].is_ok(), "{outcome:?}");
    assert_eq!(ctx.g.map().roads().len(), roads + 1);
    follows_its_road(&ctx, garage);
}

// The junction a batch leaves between two straight roads is merged when the batch is done:
// the road a garage hangs on is replaced by the merged one, and the garage follows it.
#[test]
fn a_batch_that_merges_the_street_of_a_garage_keeps_the_garage_on_the_merged_street() {
    use crate::map::LanePatternBuilder;

    let mut ctx = TestCtx::new();
    ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(300.0, 100.0, 0.0)]);
    let entrance = parking_entrance_near(&ctx.g.map(), vec3(200.0, 119.0, 0.0)).unwrap();
    ctx.g.apply_commands([&WorldCommand::MapPlaceParkingGarage {
        kind: GarageKind::MultiStorey,
        entrance,
    }]);
    let garage = ctx
        .g
        .read::<CommandOutcomes>()
        .parking_garage(0)
        .unwrap()
        .unwrap();
    let street = ctx.g.building_parking(garage).unwrap().entrance.road;
    let end = ctx
        .g
        .map()
        .project(vec3(300.0, 100.0, 0.0), 2.0, ProjectFilter::INTER);
    let command = WorldCommand::MapMakeMultipleConnections(
        vec![end, MapProject::ground(vec3(380.0, 100.0, 0.0))],
        vec![(0, 1, None, LanePatternBuilder::default().build())],
    );
    ctx.g.apply_commands([&command]);
    let outcome = ctx
        .g
        .read::<CommandOutcomes>()
        .connection_batch(0)
        .unwrap()
        .links
        .clone();
    assert!(outcome[0].is_ok(), "{outcome:?}");
    let map = ctx.g.map();
    assert!(map.get(street).is_none(), "the street was not merged");
    assert!(
        map.roads()
            .values()
            .any(|road| road.points().length() > 270.0),
        "no road runs the length of both"
    );
    drop(map);
    follows_its_road(&ctx, garage);
    assert_ne!(
        ctx.g.building_parking(garage).unwrap().entrance.road,
        street
    );
}
