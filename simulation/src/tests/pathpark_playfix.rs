//! Owner playtest bugs in v0.14.0 PathPark, reproduced through the commands the GUI tools issue.
use super::TestCtx;
use crate::map::{
    BuildingID, Density, LanePatternBuilder, Lot, MapProject, PathEndpoint, ProjectFilter,
    ProjectKind, SmallRoadPreset, ZoneCell, ZoneKind,
};
use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};
use common::saveload::{Bincode, Encoder};
use geom::{vec2, vec3, Vec3};

/// Two parallel streets with one house (and its driveway) on the lower street.
fn street_with_house() -> (TestCtx, BuildingID, Vec3) {
    let mut ctx = TestCtx::new();
    ctx.build_roads(&[vec3(50., 100., 0.), vec3(450., 100., 0.)]);
    ctx.build_roads(&[vec3(50., 220., 0.), vec3(450., 220., 0.)]);
    let lot = {
        let map = ctx.g.map();
        map.lots()
            .values()
            .filter(|lot| !Lot::footprint_obstructed(&map, lot.shape, false))
            .min_by_key(|lot| lot.shape.center().distance2(vec2(380., 135.)) as i32)
            .unwrap()
            .id
    };
    let house = ctx
        .g
        .place_zoned_growable(
            lot,
            ZoneCell {
                kind: ZoneKind::Residential,
                density: Density::Low,
            },
        )
        .unwrap()
        .building;
    let entrance = ctx
        .g
        .building_parking(house)
        .expect("house has a driveway")
        .entrance_pos;
    (ctx, house, entrance)
}

fn attach(ctx: &TestCtx, x: f32, y: f32) -> PathEndpoint {
    let map = ctx.g.map();
    let at = vec3(x, y, 0.);
    let hit = map.project(at, 2.0, ProjectFilter::ROAD | ProjectFilter::INTER);
    map.pick_path_attachment(hit.kind, at)
        .expect("sidewalk attachment")
}

fn ground(ctx: &TestCtx, x: f32, y: f32) -> PathEndpoint {
    ctx.g
        .map()
        .pick_path_ground((x * 100.) as i32, (y * 100.) as i32)
        .unwrap()
}

fn road_at(ctx: &TestCtx, x: f32, y: f32) -> MapProject {
    ctx.g.map().project(
        vec3(x, y, 0.),
        2.0,
        ProjectFilter::ROAD | ProjectFilter::INTER,
    )
}

fn driveway_survives(ctx: &TestCtx, house: BuildingID) {
    let summary = ctx.g.building_parking(house).expect("driveway kept");
    let map = ctx.g.map();
    let anchor = summary.entrance;
    assert_eq!(
        map.pick_curb(anchor.road, anchor.side, anchor.station_cm),
        Some(anchor)
    );
    assert_eq!(map.get(house).unwrap().connected_road, Some(anchor.road));
    let bytes = Bincode::encode(&ctx.g).unwrap();
    assert!(
        Bincode::decode::<crate::Simulation>(&bytes).is_ok(),
        "save reloads"
    );
}

#[test]
fn footpath_beside_an_idle_driveway_is_accepted_and_keeps_the_driveway() {
    let (mut ctx, house, _) = street_with_house();
    let command = WorldCommand::MapMakeWalkingPath {
        from: attach(&ctx, 150., 103.),
        to: ground(&ctx, 150., 160.),
        control: None,
    };
    assert!(
        command.preview(&ctx.g).is_ok(),
        "{:?}",
        command.preview(&ctx.g).err()
    );
    ctx.g.apply_commands([&command]);
    assert!(ctx
        .g
        .read::<CommandOutcomes>()
        .walking_path(0)
        .unwrap()
        .is_ok());
    driveway_survives(&ctx, house);
}

#[test]
fn footpath_between_two_streets_is_accepted_with_a_driveway_on_one() {
    let (mut ctx, house, _) = street_with_house();
    let command = WorldCommand::MapMakeWalkingPath {
        from: attach(&ctx, 150., 103.),
        to: attach(&ctx, 150., 217.),
        control: None,
    };
    assert!(
        command.preview(&ctx.g).is_ok(),
        "{:?}",
        command.preview(&ctx.g).err()
    );
    ctx.g.apply_commands([&command]);
    assert!(ctx
        .g
        .read::<CommandOutcomes>()
        .walking_path(0)
        .unwrap()
        .is_ok());
    driveway_survives(&ctx, house);
}

#[test]
fn local_one_way_branch_beside_an_idle_driveway_is_accepted() {
    let (mut ctx, house, _) = street_with_house();
    for curb_parking in [false, true] {
        let command = WorldCommand::MapMakeConnection {
            from: road_at(&ctx, 150., 100.),
            to: MapProject {
                pos: vec3(150., 160., 0.),
                kind: ProjectKind::Ground,
            },
            inter: None,
            pat: SmallRoadPreset::LocalOneWay { curb_parking }.lane_pattern(),
        };
        assert!(
            command.preview(&ctx.g).is_ok(),
            "{:?}",
            command.preview(&ctx.g).err()
        );
    }
    let command = WorldCommand::MapMakeConnection {
        from: road_at(&ctx, 150., 100.),
        to: road_at(&ctx, 150., 220.),
        inter: None,
        pat: SmallRoadPreset::LocalOneWay {
            curb_parking: false,
        }
        .lane_pattern(),
    };
    ctx.g.apply_commands([&command]);
    assert!(
        ctx.g.read::<CommandOutcomes>().last.is_empty(),
        "{:?}",
        ctx.g.read::<CommandOutcomes>().last
    );
    driveway_survives(&ctx, house);
}

#[test]
fn ordinary_road_branch_beside_an_idle_driveway_is_accepted() {
    let (ctx, _, _) = street_with_house();
    let command = WorldCommand::MapMakeConnection {
        from: road_at(&ctx, 150., 100.),
        to: MapProject {
            pos: vec3(150., 160., 0.),
            kind: ProjectKind::Ground,
        },
        inter: None,
        pat: LanePatternBuilder::default().build(),
    };
    assert!(
        command.preview(&ctx.g).is_ok(),
        "{:?}",
        command.preview(&ctx.g).err()
    );
}

#[test]
fn footpath_next_to_a_driveway_names_the_driveway_as_the_reason() {
    let (mut ctx, house, entrance) = street_with_house();
    let before = ctx.g.hashes();
    let command = WorldCommand::MapMakeWalkingPath {
        from: attach(&ctx, entrance.x + 6., 103.),
        to: ground(&ctx, entrance.x + 6., 160.),
        control: None,
    };
    assert_eq!(
        command.preview(&ctx.g).err(),
        Some(Rejection::ParkingEntranceTooClose)
    );
    ctx.g.apply_commands([&command]);
    assert_eq!(ctx.g.hashes(), before);
    driveway_survives(&ctx, house);
}

fn walk(from: PathEndpoint, to: PathEndpoint) -> WorldCommand {
    WorldCommand::MapMakeWalkingPath {
        from,
        to,
        control: None,
    }
}

fn two_streets() -> TestCtx {
    let ctx = TestCtx::new();
    ctx.build_roads(&[vec3(50., 100., 0.), vec3(450., 100., 0.)]);
    ctx.build_roads(&[vec3(50., 220., 0.), vec3(450., 220., 0.)]);
    ctx
}

fn assert_clip_refused(ctx: &mut TestCtx, command: WorldCommand) {
    use crate::map::ConnectionError;
    let before = ctx.g.hashes();
    assert_eq!(
        command.preview(&ctx.g).err(),
        Some(Rejection::WaterConnection(
            ConnectionError::PathOverlapsRoad
        )),
    );
    ctx.g.apply_commands([&command]);
    assert!(ctx
        .g
        .read::<CommandOutcomes>()
        .walking_path(0)
        .unwrap()
        .is_err());
    assert_eq!(ctx.g.hashes(), before, "a refused footpath changes nothing");
}

/// A footpath that meets one carriageway builds a crossing there instead of being refused.
fn assert_crossing_built(ctx: &mut TestCtx, command: WorldCommand) {
    let roads = ctx.g.map().roads().len();
    assert!(
        command.preview(&ctx.g).is_ok(),
        "{:?}",
        command.preview(&ctx.g).err()
    );
    ctx.g.apply_commands([&command]);
    assert!(ctx
        .g
        .read::<CommandOutcomes>()
        .walking_path(0)
        .unwrap()
        .is_ok());
    // The carriageway is split in two and the footpath is built in two halves.
    assert_eq!(ctx.g.map().roads().len(), roads + 3);
}

#[test]
fn footpath_across_a_road_builds_a_crossing() {
    let mut ctx = two_streets();
    let command = walk(ground(&ctx, 250., 80.), ground(&ctx, 250., 120.));
    assert_crossing_built(&mut ctx, command);
}

#[test]
fn footpath_across_two_roads_crosses_both() {
    let mut ctx = two_streets();
    let roads = ctx.g.map().roads().len();
    let command = walk(ground(&ctx, 250., 80.), ground(&ctx, 250., 245.));
    assert!(
        command.preview(&ctx.g).is_ok(),
        "{:?}",
        command.preview(&ctx.g).err()
    );
    ctx.g.apply_commands([&command]);
    assert!(ctx
        .g
        .read::<CommandOutcomes>()
        .walking_path(0)
        .unwrap()
        .is_ok());
    // Both carriageways are split, and the footpath is built in three stretches.
    assert_eq!(ctx.g.map().roads().len(), roads + 5);
}

#[test]
fn footpath_along_a_road_is_refused() {
    let mut ctx = two_streets();
    let command = walk(ground(&ctx, 150., 100.), ground(&ctx, 300., 100.));
    assert_clip_refused(&mut ctx, command);
}

#[test]
fn footpath_cannot_run_back_over_the_road_it_leaves() {
    let mut ctx = two_streets();
    let command = walk(attach(&ctx, 150., 103.), ground(&ctx, 300., 105.));
    let before = ctx.g.hashes();
    assert!(command.preview(&ctx.g).is_err());
    ctx.g.apply_commands([&command]);
    assert_eq!(ctx.g.hashes(), before);
}

#[test]
fn footpath_from_a_roadside_across_a_second_road_builds_a_crossing() {
    let mut ctx = two_streets();
    // Attaching to the first road's sidewalk splits it, and the second road is crossed.
    let roads = ctx.g.map().roads().len();
    let command = walk(attach(&ctx, 150., 103.), ground(&ctx, 150., 245.));
    assert!(
        command.preview(&ctx.g).is_ok(),
        "{:?}",
        command.preview(&ctx.g).err()
    );
    ctx.g.apply_commands([&command]);
    assert!(ctx
        .g
        .read::<CommandOutcomes>()
        .walking_path(0)
        .unwrap()
        .is_ok());
    // Both carriageways are split and the footpath is built in two halves.
    assert_eq!(ctx.g.map().roads().len(), roads + 4);
}

#[test]
fn footpath_crossing_another_footpath_is_refused() {
    let mut ctx = two_streets();
    let first = walk(ground(&ctx, 100., 150.), ground(&ctx, 300., 150.));
    ctx.g.apply_commands([&first]);
    assert!(ctx
        .g
        .read::<CommandOutcomes>()
        .walking_path(0)
        .unwrap()
        .is_ok());
    let command = walk(ground(&ctx, 200., 130.), ground(&ctx, 200., 170.));
    assert_clip_refused(&mut ctx, command);
}

#[test]
fn footpaths_that_stay_off_the_carriageway_still_build() {
    let mut ctx = two_streets();
    type Build = fn(&TestCtx) -> WorldCommand;
    let builds: [Build; 4] = [
        |ctx| walk(attach(ctx, 150., 103.), attach(ctx, 150., 217.)),
        |ctx| walk(attach(ctx, 250., 217.), ground(ctx, 250., 160.)),
        |ctx| walk(ground(ctx, 300., 140.), ground(ctx, 400., 180.)),
        |ctx| walk(attach(ctx, 350., 97.), ground(ctx, 350., 60.)),
    ];
    for (index, build) in builds.into_iter().enumerate() {
        let command = build(&ctx);
        assert!(
            command.preview(&ctx.g).is_ok(),
            "{index}: {:?}",
            command.preview(&ctx.g).err()
        );
        ctx.g.apply_commands([&command]);
        assert!(ctx
            .g
            .read::<CommandOutcomes>()
            .walking_path(0)
            .unwrap()
            .is_ok());
    }
}

#[test]
fn second_footpath_on_a_street_that_already_has_one_is_accepted() {
    let mut ctx = two_streets();
    type Build = fn(&TestCtx) -> WorldCommand;
    let builds: [Build; 3] = [
        |ctx| walk(attach(ctx, 150., 103.), attach(ctx, 150., 217.)),
        |ctx| walk(attach(ctx, 250., 217.), ground(ctx, 250., 160.)),
        |ctx| walk(attach(ctx, 100., 217.), attach(ctx, 100., 103.)),
    ];
    for (index, build) in builds.into_iter().enumerate() {
        let command = build(&ctx);
        assert!(
            command.preview(&ctx.g).is_ok(),
            "{index}: {:?}",
            command.preview(&ctx.g).err()
        );
        ctx.g.apply_commands([&command]);
        assert!(
            ctx.g
                .read::<CommandOutcomes>()
                .walking_path(0)
                .unwrap()
                .is_ok(),
            "{index}"
        );
    }
}

/// A resident drives to a public garage, parks, and drives home again. With `edit`, a
/// footpath splits the street once the car is stored.
fn garage_round_trip(edit: bool) {
    use crate::economy::TripPurpose;
    use crate::map_dynamic::Destination;
    use crate::tests::pathpark_growables::property_trip;
    use crate::transportation::{DrivewayPhase, Location};

    let (mut ctx, home, human, car, garage) = property_trip();
    let footpath = |ctx: &TestCtx| walk(attach(ctx, 400., 103.), ground(ctx, 400., 150.));
    ctx.g.world.edit_human(human, |human| {
        human
            .router
            .go_to_for(Destination::Building(garage), TripPurpose::Work);
        human.decision.wait = u8::MAX;
    });
    let mut previewed_in_flight = false;
    let mut arrived = false;
    for _ in 0..4_000 {
        ctx.g
            .world
            .edit_human(human, |human| human.decision.wait = u8::MAX);
        ctx.tick_fast();
        if edit
            && !previewed_in_flight
            && ctx.g.world.vehicles[car].it.driveway_phase() == Some(DrivewayPhase::Exiting)
        {
            assert_eq!(footpath(&ctx).preview(&ctx.g).err(), None);
            previewed_in_flight = true;
        }
        if ctx.g.world.humans[human].location == Location::Building(garage) {
            arrived = true;
            break;
        }
    }
    assert!(arrived && (previewed_in_flight || !edit));
    // Let the arrival settle: nothing is held or moving any more.
    for _ in 0..200 {
        ctx.g
            .world
            .edit_human(human, |human| human.decision.wait = u8::MAX);
        ctx.tick_fast();
    }
    ctx.g.world.edit_human(human, |human| {
        human.it = crate::map_dynamic::Itinerary::NONE
    });
    assert_eq!(
        (
            ctx.g.building_parking(garage).unwrap().occupied,
            ctx.g.building_parking(home).unwrap().occupied,
        ),
        (1, 0)
    );
    if edit {
        let command = footpath(&ctx);
        assert!(
            command.preview(&ctx.g).is_ok(),
            "{:?}",
            command.preview(&ctx.g).err()
        );
        ctx.g.apply_commands([&command]);
        assert!(ctx
            .g
            .read::<CommandOutcomes>()
            .walking_path(0)
            .unwrap()
            .is_ok());
        driveway_survives(&ctx, garage);
        driveway_survives(&ctx, home);
        assert_eq!(ctx.g.building_parking(garage).unwrap().occupied, 1);
        assert!(ctx.g.car_stored_inside_garage(car));
    }
    // Closing the garage sends an idle driver for the stored car through the new lanes.
    ctx.g
        .apply_commands([&WorldCommand::SetBuildingParkingOpen {
            building: garage,
            open: false,
        }]);
    let drained = (0..5_000).any(|_| {
        ctx.g
            .world
            .edit_human(human, |human| human.decision.wait = u8::MAX);
        ctx.tick_fast();
        ctx.g.building_parking(garage).unwrap().occupied == 0
    });
    assert!(
        drained,
        "edit={edit}: the stored car should leave the closed garage"
    );
}

#[test]
fn garage_round_trip_without_an_edit_is_the_control() {
    garage_round_trip(false);
}

#[test]
fn footpath_previews_during_departure_and_keeps_a_stored_car_and_its_garage() {
    garage_round_trip(true);
}

#[test]
fn lots_ux_distant_split_keeps_a_booked_stall() {
    use crate::economy::TripPurpose;
    use crate::map::LaneKind;
    use crate::map_dynamic::{Destination, Itinerary};
    use crate::tests::pathpark_growables::property_trip;
    use crate::transportation::{DrivewayTraffic, Location, TransportGrid};
    use common::saveload::{Bincode, Encoder};
    use geom::Transform;
    use prototypes::Tick;

    let (mut ctx, home, human, car, garage) = property_trip();
    ctx.g.world.edit_human(human, |human| {
        human
            .router
            .go_to_for(Destination::Building(garage), TripPurpose::Work);
    });
    assert!((0..4_000).any(|_| {
        ctx.g
            .world
            .edit_human(human, |human| human.decision.wait = u8::MAX);
        ctx.tick_fast();
        ctx.g.building_parking(home).unwrap().occupied == 0
            && ctx.g.building_parking(garage).unwrap().held == 1
            && ctx.g.world.vehicles[car].it.driveway_phase().is_none()
    }));
    // Keep the real booking and start the final driving leg on another road.
    let (pose, route) = {
        let map = ctx.g.map();
        let target = ctx
            .g
            .read::<DrivewayTraffic>()
            .properties
            .held_access(car)
            .unwrap();
        let dest_road = map.lanes()[target.lane].parent;
        map.lanes()
            .values()
            .filter(|lane| lane.kind == LaneKind::Driving && lane.parent != dest_road)
            .find_map(|lane| {
                let offset = lane.points.length() * 0.6;
                let route = Itinerary::route_between_lanes(
                    Tick(ctx.g.get_tick()),
                    &map,
                    (lane.id, offset),
                    (target.lane, target.offset()),
                )?;
                let (pos, dir) = lane.points.point_dir_along(offset);
                Some((Transform::new_dir(pos, dir), route))
            })
            .unwrap()
    };
    let actor = &mut ctx.g.world.vehicles[car];
    actor.trans = pose;
    actor.speed.0 = 0.0;
    actor.it = route;
    let collider = actor.collider.unwrap();
    {
        let mut grid = ctx.g.write::<TransportGrid>();
        grid.set_position(collider.0, pose.pos.xy());
        let (_, state) = grid.get_mut(collider.0).unwrap();
        state.dir = pose.dir.xy();
        state.height = pose.pos.z;
        state.speed = 0.0;
        grid.maintain_deterministic();
    }
    let command = walk(attach(&ctx, 400., 103.), ground(&ctx, 400., 150.));
    ctx.g.apply_commands([&command]);
    {
        let outcomes = ctx.g.read::<CommandOutcomes>();
        assert_eq!(outcomes.accepted, [0], "{:?}", outcomes.rejections_for(0));
    }
    assert_eq!(ctx.g.building_parking(garage).unwrap().held, 1);
    ctx.g = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
    assert!((0..4_000).any(|_| {
        ctx.g
            .world
            .edit_human(human, |human| human.decision.wait = u8::MAX);
        ctx.tick_fast();
        ctx.g.world.humans[human].location == Location::Building(garage)
            && ctx.g.building_parking(garage).unwrap().occupied == 1
    }));
}

#[test]
fn extending_a_street_past_its_dead_end_keeps_the_driveways_on_the_merged_road() {
    let (mut ctx, house, _) = street_with_house();
    let end = road_at(&ctx, 50., 100.);
    assert!(
        matches!(end.kind, ProjectKind::Intersection(_)),
        "{:?}",
        end.kind
    );
    let command = WorldCommand::MapMakeConnection {
        from: end,
        to: MapProject {
            pos: vec3(10., 100., 0.),
            kind: ProjectKind::Ground,
        },
        inter: None,
        pat: LanePatternBuilder::default().build(),
    };
    assert!(
        command.preview(&ctx.g).is_ok(),
        "{:?}",
        command.preview(&ctx.g).err()
    );
    let before = ctx.g.building_parking(house).unwrap().entrance.road;
    ctx.g.apply_commands([&command]);
    assert!(ctx.g.read::<CommandOutcomes>().last.is_empty());
    let after = ctx
        .g
        .building_parking(house)
        .expect("driveway kept")
        .entrance
        .road;
    println!("merged road ids {before:?} -> {after:?}");
    driveway_survives(&ctx, house);
}

#[test]
fn a_connection_batch_splitting_a_street_with_a_driveway_keeps_the_driveway() {
    let (mut ctx, house, _) = street_with_house();
    let projects = vec![
        road_at(&ctx, 150., 100.),
        MapProject {
            pos: vec3(150., 160., 0.),
            kind: ProjectKind::Ground,
        },
    ];
    let links = vec![(
        0,
        1,
        None,
        SmallRoadPreset::LocalOneWay {
            curb_parking: false,
        }
        .lane_pattern(),
    )];
    let command = WorldCommand::MapMakeMultipleConnections(projects, links);
    ctx.g.apply_commands([&command]);
    assert!(
        ctx.g.read::<CommandOutcomes>().last.is_empty(),
        "{:?}",
        ctx.g.read::<CommandOutcomes>().last
    );
    driveway_survives(&ctx, house);
    assert!(ctx.g.map().roads().len() > 3, "the street was split");
}

#[test]
fn a_surface_lot_lets_its_street_be_split_away_from_its_frontage() {
    use crate::map::building_parking::{
        parking_entrance_near, LotFrame, LotMouth, MouthUse, SurfaceLotDraft,
    };
    let mut ctx = two_streets();
    let at = parking_entrance_near(&ctx.g.map(), vec3(345., 115., 0.)).unwrap();
    let draft = SurfaceLotDraft {
        frame: LotFrame::Curb(at),
        width_blocks: 2,
        mouths: [
            Some(LotMouth {
                at,
                mode: MouthUse::Both,
            }),
            None,
        ],
        foot_gate: None,
    };
    let (quote, _) = ctx.g.quote_surface_lot(draft).unwrap();
    ctx.g
        .apply_commands([&WorldCommand::MapPlaceParkingLot { draft, quote }]);
    assert!(ctx
        .g
        .read::<CommandOutcomes>()
        .parking_lot(0)
        .unwrap()
        .is_ok());
    // A footpath that joins the lot's street away from its frontage splits the street, and the
    // lot follows; one that joins beside the frontage is refused before the click.
    let same_road = walk(attach(&ctx, 150., 103.), ground(&ctx, 150., 160.));
    assert!(
        same_road.preview(&ctx.g).is_ok(),
        "{:?}",
        same_road.preview(&ctx.g).err()
    );
    let beside = walk(attach(&ctx, 335., 103.), ground(&ctx, 335., 160.));
    assert_eq!(
        beside.preview(&ctx.g).err(),
        Some(Rejection::ParkingEntranceTooClose)
    );
    let other_road = walk(attach(&ctx, 150., 217.), ground(&ctx, 150., 170.));
    assert!(
        other_road.preview(&ctx.g).is_ok(),
        "{:?}",
        other_road.preview(&ctx.g).err()
    );
    let local = WorldCommand::MapMakeConnection {
        from: road_at(&ctx, 150., 220.),
        to: MapProject {
            pos: vec3(150., 180., 0.),
            kind: ProjectKind::Ground,
        },
        inter: None,
        pat: SmallRoadPreset::LocalOneWay {
            curb_parking: false,
        }
        .lane_pattern(),
    };
    assert!(
        local.preview(&ctx.g).is_ok(),
        "{:?}",
        local.preview(&ctx.g).err()
    );
}

// Every entrance of a surface lot stays in the entrance index when its street is split and
// the lot follows: the road guards read that index, not the lot.
#[test]
fn a_surface_lot_keeps_all_its_entrances_indexed_when_its_street_is_split() {
    use crate::map::building_parking::{
        parking_entrance_near, BuildingParkingKind, LotFrame, LotMouth, MouthUse, SurfaceLotDraft,
    };
    use crate::transportation::DrivewayTraffic;

    let mut ctx = two_streets();
    let (left, right) = {
        let map = ctx.g.map();
        (
            parking_entrance_near(&map, vec3(333., 115., 0.)).unwrap(),
            parking_entrance_near(&map, vec3(357., 115., 0.)).unwrap(),
        )
    };
    let mouth = |at| {
        Some(LotMouth {
            at,
            mode: MouthUse::Both,
        })
    };
    let frame = parking_entrance_near(&ctx.g.map(), vec3(345., 115., 0.)).unwrap();
    let draft = SurfaceLotDraft {
        frame: LotFrame::Curb(frame),
        width_blocks: 4,
        mouths: [mouth(left), mouth(right)],
        foot_gate: None,
    };
    let (quote, _) = ctx.g.quote_surface_lot(draft).unwrap();
    ctx.g
        .apply_commands([&WorldCommand::MapPlaceParkingLot { draft, quote }]);
    let lot = ctx
        .g
        .read::<CommandOutcomes>()
        .parking_lot(0)
        .unwrap()
        .unwrap();
    let building = ctx.g.map().parking_lot_building(lot).unwrap();
    let anchors = |ctx: &TestCtx| {
        let BuildingParkingKind::SurfaceLot(draft) = ctx.g.building_parking(building).unwrap().kind
        else {
            unreachable!()
        };
        draft
            .mouths
            .iter()
            .flatten()
            .map(|m| m.at)
            .collect::<Vec<_>>()
    };
    let before = anchors(&ctx);
    assert_eq!(before.len(), 2);
    let indexed = |ctx: &TestCtx, at: crate::map::CurbAnchor| {
        ctx.g
            .read::<DrivewayTraffic>()
            .properties
            .entrance_within(at.road, at.station_cm, 1)
    };
    assert!(before.iter().all(|&at| indexed(&ctx, at)));

    let split = walk(attach(&ctx, 150., 103.), ground(&ctx, 150., 160.));
    ctx.g.apply_commands([&split]);
    assert!(ctx
        .g
        .read::<CommandOutcomes>()
        .walking_path(0)
        .unwrap()
        .is_ok());
    let after = anchors(&ctx);
    assert_eq!(after.len(), 2);
    assert!(
        after
            .iter()
            .zip(&before)
            .any(|(new, old)| new.road != old.road),
        "the split did not move the lot onto the new roads"
    );
    for at in &after {
        assert!(
            indexed(&ctx, *at),
            "entrance {at:?} is not indexed after the split"
        );
    }
    for at in &before {
        assert!(
            !indexed(&ctx, *at),
            "entrance {at:?} is still indexed on the road it left"
        );
    }
}

/// Measurement harness for the "nobody uses parking" report. Run by hand:
/// `EGR_LESCE_ROOT=/path/with/lesce_osm.zip cargo test -p simulation --lib parking_census -- --ignored --nocapture`
#[test]
#[ignore = "needs a Lesce Town slot; prints a parking census"]
fn parking_census() {
    use crate::transportation::VehicleState;
    use std::collections::BTreeMap;
    let Some(root) = std::env::var_os("EGR_LESCE_ROOT") else {
        return;
    };
    let ticks: usize = std::env::var("EGR_CENSUS_TICKS")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(0);
    super::init_test_simulation();
    let id = common::saveload::SlotId::new("lesce_osm").unwrap();
    let mut sim =
        crate::Simulation::load_from_slot(std::path::Path::new(&root), &id).expect("slot loads");
    let mut sched = crate::Simulation::schedule();
    let census = |sim: &crate::Simulation, label: &str| {
        let mut kinds: BTreeMap<&'static str, (u32, u32, u32, u32)> = BTreeMap::new();
        let buildings: Vec<_> = sim.map().buildings().keys().collect();
        let mut without = 0;
        for building in &buildings {
            match sim.building_parking(*building) {
                Some(p) => {
                    let e = kinds.entry(p.kind.label()).or_default();
                    e.0 += 1;
                    e.1 += u32::from(p.capacity);
                    e.2 += u32::from(p.occupied);
                    e.3 += u32::from(p.held);
                }
                None => without += 1,
            }
        }
        let mut states: BTreeMap<String, u32> = BTreeMap::new();
        for vehicle in sim.world().vehicles.values() {
            let name = match &vehicle.vehicle.state {
                VehicleState::Parked(_) => "street-parked",
                VehicleState::ParkedAtDepot => "parked-at-depot/property",
                VehicleState::ParkedOffRoad => "parked-off-road",
                VehicleState::Driving => "driving",
                _ => "other",
            };
            *states.entry(name.to_owned()).or_default() += 1;
        }
        let mut by_kind: BTreeMap<String, (u32, u32)> = BTreeMap::new();
        for building in sim.map().buildings().values() {
            let key = match building.kind {
                crate::map::BuildingKind::GoodsCompany(id) => {
                    format!("company:{}", id.prototype().name)
                }
                other => format!("{:?}", std::mem::discriminant(&other)),
            };
            let entry = by_kind.entry(key).or_default();
            entry.0 += 1;
            entry.1 += u32::from(building.development().is_some());
        }
        println!("CENSUS[{label}] kinds (count, growable) {by_kind:?}");
        println!(
            "CENSUS[{label}] tick {} buildings {} without-parking {without}",
            sim.get_tick(),
            buildings.len()
        );
        for (kind, (sites, capacity, occupied, held)) in &kinds {
            println!("CENSUS[{label}]   {kind}: sites {sites} capacity {capacity} occupied {occupied} held {held}");
        }
        println!(
            "CENSUS[{label}]   vehicles {states:?} humans {}",
            sim.world().humans.len()
        );
    };
    census(&sim, "loaded");
    for step in 0..ticks {
        sim.tick(&mut sched, &[]);
        if (step + 1) % 1000 == 0 {
            census(&sim, &format!("+{}", step + 1));
        }
    }
}

/// A resident drives from home to another house 25 m from the public garage while the
/// street has plenty of free curb bays. Returns (garage users, street-parked) at arrival.
fn visit_next_to_a_garage() -> (u16, bool) {
    use crate::economy::TripPurpose;
    use crate::map_dynamic::Destination;
    use crate::tests::pathpark_growables::property_trip;
    use crate::transportation::{Location, VehicleState};

    let (mut ctx, _home, human, car, garage) = property_trip();
    let lot = {
        let map = ctx.g.map();
        map.lots()
            .values()
            .filter(|lot| !Lot::footprint_obstructed(&map, lot.shape, false))
            .min_by_key(|lot| lot.shape.center().distance2(vec2(190., 135.)) as i32)
            .unwrap()
            .id
    };
    let visited = ctx
        .g
        .place_zoned_growable(
            lot,
            ZoneCell {
                kind: ZoneKind::Residential,
                density: Density::Low,
            },
        )
        .unwrap()
        .building;
    let door = ctx.g.map().get(visited).unwrap().door_pos;
    let garage_door = ctx.g.map().get(garage).unwrap().door_pos;
    assert!(door.distance(garage_door) < 80., "{door:?} {garage_door:?}");
    ctx.g.world.edit_human(human, |human| {
        human
            .router
            .go_to_for(Destination::Building(visited), TripPurpose::Leisure);
        human.decision.wait = u8::MAX;
    });
    let mut arrived = false;
    for _ in 0..12_000 {
        ctx.g
            .world
            .edit_human(human, |human| human.decision.wait = u8::MAX);
        ctx.tick_fast();
        if ctx.g.world.humans[human].location == Location::Building(visited) {
            arrived = true;
            break;
        }
    }
    assert!(arrived, "{:?}", ctx.g.world.humans[human].router.cur_step());
    for _ in 0..300 {
        ctx.g
            .world
            .edit_human(human, |human| human.decision.wait = u8::MAX);
        ctx.tick_fast();
    }
    let street = matches!(
        ctx.g.world.vehicles[car].vehicle.state,
        VehicleState::Parked(_)
    );
    let summary = ctx.g.building_parking(garage).unwrap();
    (summary.occupied + summary.held, street)
}

#[test]
fn drivers_use_a_public_garage_next_to_their_destination_while_the_curb_is_free() {
    let (users, street_parked) = visit_next_to_a_garage();
    assert_eq!(
        users, 1,
        "the garage next to the destination should take the car"
    );
    assert!(!street_parked);
}

/// A resident with no driveway (the car waits on the street) drives to a house that has a
/// public garage or surface lot beside it. Returns the facility's users and whether the car
/// ended up on the street.
fn street_car_visits(lot: bool, split_first: bool) -> (u16, bool) {
    use crate::economy::TripPurpose;
    use crate::map::building_parking::{
        parking_entrance_near, GarageKind, LotFrame, LotMouth, MouthUse, SurfaceLotDraft,
    };
    use crate::map_dynamic::Destination;
    use crate::transportation::{Location, VehicleState};

    let mut ctx = TestCtx::new();
    ctx.build_roads(&[
        vec3(75., 100., 0.),
        vec3(450., 100., 0.),
        vec3(450., 280., 0.),
        vec3(75., 280., 0.),
        vec3(75., 100., 0.),
    ]);
    ctx.set_residential_demand(1.0);
    let home = ctx.build_house_near(vec2(300., 120.));
    let visited = ctx.build_house_near(vec2(190., 120.));
    assert!(
        ctx.g.building_parking(home).is_none(),
        "legacy houses have no driveway"
    );
    let entrance = parking_entrance_near(&ctx.g.map(), vec3(150., 119., 0.)).unwrap();
    let site = if lot {
        let draft = SurfaceLotDraft {
            frame: LotFrame::Curb(entrance),
            width_blocks: 2,
            mouths: [
                Some(LotMouth {
                    at: entrance,
                    mode: MouthUse::Both,
                }),
                None,
            ],
            foot_gate: None,
        };
        let (quote, _) = ctx.g.quote_surface_lot(draft).unwrap();
        ctx.g
            .apply_commands([&WorldCommand::MapPlaceParkingLot { draft, quote }]);
        let id = ctx
            .g
            .read::<CommandOutcomes>()
            .parking_lot(0)
            .unwrap()
            .unwrap();
        ctx.g.map().parking_lot_building(id).unwrap()
    } else {
        ctx.g.apply_commands([&WorldCommand::MapPlaceParkingGarage {
            kind: GarageKind::MultiStorey,
            entrance,
        }]);
        ctx.g
            .read::<CommandOutcomes>()
            .parking_garage(0)
            .unwrap()
            .unwrap()
    };
    if split_first {
        // A footpath joins the street 100 m from the facility, which splits it in two.
        let path = walk(attach(&ctx, 250., 103.), ground(&ctx, 250., 160.));
        assert!(
            path.preview(&ctx.g).is_ok(),
            "{:?}",
            path.preview(&ctx.g).err()
        );
        ctx.g.apply_commands([&path]);
        assert!(
            ctx.g
                .read::<CommandOutcomes>()
                .walking_path(0)
                .is_some_and(|r| r.is_ok()),
            "{:?}",
            ctx.g.read::<CommandOutcomes>().rejections_for(0)
        );
        let bytes = Bincode::encode(&ctx.g).unwrap();
        let reloaded: crate::Simulation = Bincode::decode(&bytes).expect("save reloads");
        assert_eq!(
            reloaded.hashes(),
            ctx.g.hashes(),
            "reload matches the live world"
        );
    }
    let human = crate::souls::human::spawn_human(&mut ctx.g, home).unwrap();
    let car = ctx.g.world.humans[human]
        .router
        .personal_car
        .expect("resident car");
    let door = ctx.g.map().get(visited).unwrap().door_pos;
    assert!(door.distance(ctx.g.map().get(site).unwrap().door_pos) < 120.);
    ctx.g.world.edit_human(human, |human| {
        human
            .router
            .go_to_for(Destination::Building(visited), TripPurpose::Leisure);
        human.decision.wait = u8::MAX;
    });
    let mut arrived = false;
    for _ in 0..12_000 {
        ctx.g
            .world
            .edit_human(human, |human| human.decision.wait = u8::MAX);
        ctx.tick_fast();
        if ctx.g.world.humans[human].location == Location::Building(visited) {
            arrived = true;
            break;
        }
    }
    assert!(
        arrived,
        "human {:?} car {:?}",
        ctx.g.world.humans.get(human).map(|h| format!(
            "{:?} {:?}",
            h.router.cur_step(),
            h.location
        )),
        ctx.g
            .world
            .vehicles
            .get(car)
            .map(|v| format!("{:?}", v.vehicle.state))
    );
    for _ in 0..300 {
        ctx.g
            .world
            .edit_human(human, |human| human.decision.wait = u8::MAX);
        ctx.tick_fast();
    }
    let street = matches!(
        ctx.g.world.vehicles[car].vehicle.state,
        VehicleState::Parked(_)
    );
    let summary = ctx.g.building_parking(site).unwrap();
    (summary.occupied + summary.held, street)
}

#[test]
fn a_street_parked_car_uses_the_garage_beside_its_destination() {
    assert_eq!(street_car_visits(false, false), (1, false));
}

#[test]
fn a_street_parked_car_uses_the_surface_lot_beside_its_destination() {
    assert_eq!(street_car_visits(true, false), (1, false));
}

#[test]
fn a_street_parked_car_uses_the_surface_lot_after_a_footpath_splits_its_street() {
    assert_eq!(street_car_visits(true, true), (1, false));
}

#[test]
fn a_street_parked_car_uses_the_garage_after_a_footpath_splits_its_street() {
    assert_eq!(street_car_visits(false, true), (1, false));
}

/// Prints how many growables of each density get property parking on ordinary streets.
#[test]
#[ignore = "measurement"]
fn property_parking_coverage_census() {
    for (density, kind) in [
        (Density::Low, ZoneKind::Residential),
        (Density::Medium, ZoneKind::Residential),
        (Density::High, ZoneKind::Residential),
        (Density::Low, ZoneKind::Commercial),
        (Density::Medium, ZoneKind::Commercial),
    ] {
        let ctx = TestCtx::new();
        ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
        ctx.build_roads(&[vec3(75., 100., 0.), vec3(75., 280., 0.)]);
        let lots: Vec<_> = ctx.g.map().lots().values().map(|lot| lot.id).collect();
        let (mut placed, mut with_parking, mut capacity) = (0, 0, 0);
        let mut ctx = ctx;
        for lot in lots {
            let Ok(growable) = ctx.g.place_zoned_growable(lot, ZoneCell { kind, density }) else {
                continue;
            };
            placed += 1;
            if let Some(parking) = ctx.g.building_parking(growable.building) {
                with_parking += 1;
                capacity += u32::from(parking.capacity);
            }
        }
        println!("COVERAGE {kind:?} {density:?}: placed {placed}, with parking {with_parking}, capacity {capacity}");
    }
}

#[test]
fn local_one_way_branch_next_to_a_driveway_names_the_driveway_before_the_click() {
    let (ctx, _, entrance) = street_with_house();
    let branch = |x: f32| WorldCommand::MapMakeConnection {
        from: road_at(&ctx, x, 100.),
        to: MapProject {
            pos: vec3(x, 160., 0.),
            kind: ProjectKind::Ground,
        },
        inter: None,
        pat: SmallRoadPreset::LocalOneWay { curb_parking: true }.lane_pattern(),
    };
    let close = branch(entrance.x + 8.);
    assert_eq!(
        close.check_access(&ctx.g),
        Err(Rejection::ParkingEntranceTooClose)
    );
    assert_eq!(
        close.preview(&ctx.g).err(),
        Some(Rejection::ParkingEntranceTooClose)
    );
    assert_eq!(branch(150.).check_access(&ctx.g), Ok(()));
}

// Road commands are bounded before they are walked: a link beyond the largest map is refused
// by the wire check, one beyond this map by the guard, and a long link pays for its pieces.
#[test]
fn a_road_command_far_outside_the_map_is_refused_before_it_is_walked() {
    let (ctx, _, _) = street_with_house();
    let link = |from: Vec3, to: Vec3| WorldCommand::MapMakeConnection {
        from: MapProject::ground(from),
        to: MapProject::ground(to),
        inter: None,
        pat: LanePatternBuilder::new().build(),
    };
    let far = link(vec3(100., 300., 0.), vec3(3.0e5, 3.0e5, 0.));
    assert_eq!(
        far.wire_error(),
        Some(Ok(Rejection::InvalidCommandEncoding)),
        "a link beyond the largest map passed the wire check"
    );
    let off_map = link(vec3(100., 300., 0.), vec3(20_000., 300., 0.));
    assert_eq!(off_map.wire_error(), None);
    assert_eq!(
        off_map.check_access(&ctx.g),
        Err(Rejection::WaterConnection(
            crate::map::ConnectionError::OutOfBounds
        )),
        "a link beyond this map was walked"
    );
    let elbow = WorldCommand::MapMakeConnection {
        from: MapProject::ground(vec3(100., 300., 0.)),
        to: MapProject::ground(vec3(200., 300., 0.)),
        inter: Some(vec2(1.0e12, 5.0)),
        pat: LanePatternBuilder::new().build(),
    };
    assert_eq!(
        elbow.wire_error(),
        Some(Ok(Rejection::InvalidCommandEncoding))
    );
    let path = WorldCommand::MapMakeWalkingPath {
        from: attach(&ctx, 150., 103.),
        to: ground(&ctx, 150., 160.),
        control: Some([i32::MAX, 0]),
    };
    assert_eq!(
        path.wire_error(),
        Some(Ok(Rejection::InvalidCommandEncoding))
    );
}

#[test]
fn a_long_road_command_pays_for_the_pieces_it_walks() {
    let (ctx, _, _) = street_with_house();
    let command = WorldCommand::MapMakeConnection {
        from: MapProject::ground(vec3(60., 300., 0.)),
        to: MapProject::ground(vec3(440., 300., 0.)),
        inter: None,
        pat: LanePatternBuilder::new().build(),
    };
    let sites = ctx
        .g
        .read::<crate::transportation::DrivewayTraffic>()
        .site_count();
    assert!(sites > 0);
    // 380 m is 48 pieces of 8 m, each one asking every site: the first charge is the
    // per-command one, so a budget of two commands' worth is spent by the pieces.
    let mut budget = sites * 2;
    assert_eq!(
        command.guard_driveways(&ctx.g, &mut budget),
        Err(Rejection::WaterWorkLimit)
    );
    let mut budget = sites * 200;
    command.guard_driveways(&ctx.g, &mut budget).unwrap();
    assert!(
        budget < sites * 200 - sites * 48 + 1,
        "the pieces were not charged: {budget}"
    );
}

#[test]
fn a_crossing_at_a_driveway_names_the_driveway_as_the_reason() {
    let (mut ctx, house, entrance) = street_with_house();
    let before = ctx.g.hashes();
    // The footpath itself clears the entrance, the junction it makes in the road does not.
    let command = walk(
        ground(&ctx, entrance.x - 32., 70.),
        ground(&ctx, entrance.x - 32., 120.),
    );
    assert_eq!(
        command.preview(&ctx.g).err(),
        Some(Rejection::ParkingEntranceTooClose)
    );
    ctx.g.apply_commands([&command]);
    assert_eq!(ctx.g.hashes(), before);
    driveway_survives(&ctx, house);
}

#[test]
fn a_crossing_away_from_a_driveway_keeps_the_driveway() {
    let (mut ctx, house, entrance) = street_with_house();
    let x = if entrance.x > 250. { 150. } else { 350. };
    let command = walk(ground(&ctx, x, 70.), ground(&ctx, x, 128.));
    assert!(
        command.preview(&ctx.g).is_ok(),
        "{:?}",
        command.preview(&ctx.g).err()
    );
    ctx.g.apply_commands([&command]);
    assert!(ctx
        .g
        .read::<CommandOutcomes>()
        .walking_path(0)
        .unwrap()
        .is_ok());
    driveway_survives(&ctx, house);
}

/// A curved footpath is checked along the deck it is built on, not along chords between its ends:
/// this one crosses the road well clear of the driveway but swings over it on the way.
#[test]
fn a_curved_crossing_is_checked_along_its_deck() {
    let (mut ctx, house, entrance) = street_with_house();
    assert_eq!(entrance.x, 394.);
    let (from, to) = (ground(&ctx, 348., 133.), ground(&ctx, 331., 83.));
    // The same ends joined straight cross the road far from the driveway and are accepted.
    let straight = walk(from, to);
    assert!(
        straight.preview(&ctx.g).is_ok(),
        "{:?}",
        straight.preview(&ctx.g).err()
    );
    let curved = WorldCommand::MapMakeWalkingPath {
        from,
        to,
        control: Some([38_900, 11_800]),
    };
    let before = ctx.g.hashes();
    assert_eq!(
        curved.preview(&ctx.g).err(),
        Some(Rejection::ParkingEntranceTooClose)
    );
    ctx.g.apply_commands([&curved]);
    assert_eq!(ctx.g.hashes(), before);
    driveway_survives(&ctx, house);
}

/// How far a crossing has to keep from a driveway depends on the angle it meets the road at: the
/// footpath's own heading there, not that of a chord to its far end.
#[test]
fn a_curved_crossing_is_judged_by_its_own_heading() {
    let (mut ctx, house, _) = street_with_house();
    let command = WorldCommand::MapMakeWalkingPath {
        from: ground(&ctx, 332., 115.),
        to: ground(&ctx, 339., 57.),
        control: Some([37_300, 11_300]),
    };
    assert_crossing_built(&mut ctx, command);
    driveway_survives(&ctx, house);
}

/// The driveway guard runs crossing detection on the budget it is given, and looks at the bounds
/// of the footpath first.
#[test]
fn the_driveway_guard_pays_for_crossing_detection() {
    let (ctx, _, _) = street_with_house();
    let command = walk(ground(&ctx, 250., 80.), ground(&ctx, 250., 120.));
    assert_eq!(
        command.guard_driveways(&ctx.g, &mut 1),
        Err(Rejection::WaterWorkLimit)
    );
    let mut remaining = 4_000_000;
    command.guard_driveways(&ctx.g, &mut remaining).unwrap();
    assert!(remaining < 4_000_000);
    // A control point off the map is refused for what it is, not for the work it would cost.
    let off_map = WorldCommand::MapMakeWalkingPath {
        from: ground(&ctx, 250., 80.),
        to: ground(&ctx, 250., 120.),
        control: Some([i32::MAX / 4, 0]),
    };
    assert_eq!(
        off_map.guard_driveways(&ctx.g, &mut 1),
        Err(Rejection::WaterConnection(
            crate::map::ConnectionError::OutOfBounds
        ))
    );
}

/// A car an edit left beside the road is unparked before its owner drives it to a property.
#[test]
fn a_car_left_off_the_road_is_unparked_before_a_property_trip() {
    use crate::map_dynamic::Destination;
    use crate::tests::pathpark_growables::property_trip;
    use crate::transportation::{evacuate_site_parking, park_edited_vehicle, VehicleState};

    let (mut ctx, home, human, car, garage) = property_trip();
    evacuate_site_parking(&mut ctx.g, home);
    let at = ctx.g.world.vehicles[car].trans;
    park_edited_vehicle(&mut ctx.g, car, at, VehicleState::ParkedOffRoad);
    ctx.g.world.edit_human(human, |human| {
        human.router.go_to(Destination::Building(garage));
    });
    for _ in 0..4_000 {
        ctx.g
            .world
            .edit_human(human, |human| human.decision.wait = u8::MAX);
        ctx.tick_fast();
        let actor = &ctx.g.world.vehicles[car];
        assert!(
            !matches!(actor.vehicle.state, VehicleState::ParkedOffRoad) || actor.it.is_missing(),
            "a parked car was given a route"
        );
    }
    assert!(
        !matches!(
            ctx.g.world.vehicles[car].vehicle.state,
            VehicleState::ParkedOffRoad
        ),
        "the owner never took the car: {:?} {:?}",
        ctx.g.world.humans[human].location,
        ctx.g.world.humans[human].router.last_error,
    );
}
