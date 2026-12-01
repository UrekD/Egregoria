//! PathPark fixes that keep the v0.14 prototype registry and snapshot format.
use super::TestCtx;
use crate::map::{PathEndpoint, ProjectFilter};
use crate::transportation::{spawn_parked_vehicle, VehicleKind, VehicleState};
use crate::world_command::{CommandOutcomes, WorldCommand};
use crate::VehicleID;
use common::saveload::{Bincode, Encoder};
use geom::{vec3, Vec3};

fn attach(ctx: &TestCtx, x: f32, y: f32) -> PathEndpoint {
    let map = ctx.g.map();
    let at = vec3(x, y, 0.);
    let hit = map.project(at, 2.0, ProjectFilter::ROAD | ProjectFilter::INTER);
    map.pick_path_attachment(hit.kind, at)
        .expect("sidewalk attachment")
}

fn street_with_parked_cars() -> (TestCtx, Vec<VehicleID>) {
    let mut ctx = TestCtx::new_fast();
    ctx.build_roads(&[vec3(50., 100., 0.), vec3(450., 100., 0.)]);
    let cars: Vec<_> = (0..8)
        .map(|i| {
            let at: Vec3 = vec3(90. + 40. * i as f32, 100., 0.);
            spawn_parked_vehicle(&mut ctx.g, VehicleKind::Car, at).expect("a curb spot")
        })
        .collect();
    ctx.tick_fast();
    for &car in &cars {
        assert!(matches!(
            ctx.g.get(car).unwrap().vehicle.state,
            VehicleState::Parked(_)
        ));
    }
    (ctx, cars)
}

fn split_with_footpath(ctx: &mut TestCtx, x: f32) {
    let command = WorldCommand::MapMakeWalkingPath {
        from: attach(ctx, x, 103.),
        to: ctx
            .g
            .map()
            .pick_path_ground((x * 100.) as i32, 16_000)
            .unwrap(),
        control: None,
    };
    ctx.g.apply_commands([&command]);
    assert!(
        ctx.g
            .read::<CommandOutcomes>()
            .walking_path(0)
            .is_some_and(|r| r.is_ok()),
        "{:?}",
        ctx.g.read::<CommandOutcomes>().rejections_for(0)
    );
}

#[test]
fn street_parked_cars_survive_a_road_split() {
    let (mut ctx, cars) = street_with_parked_cars();
    split_with_footpath(&mut ctx, 250.);
    for _ in 0..3 {
        ctx.tick_fast();
    }
    for car in cars {
        assert!(
            ctx.g.get(car).is_some(),
            "{car:?} was deleted by the road split"
        );
    }
}

fn car_states(ctx: &TestCtx, cars: &[VehicleID]) -> (usize, usize) {
    let map = ctx.g.map();
    let (mut parked, mut released) = (0, 0);
    let mut taken = std::collections::BTreeSet::new();
    for &car in cars {
        let v = ctx
            .g
            .get(car)
            .unwrap_or_else(|| panic!("{car:?} was deleted"));
        match &v.vehicle.state {
            VehicleState::Parked(spot) => {
                let data = spot
                    .get(&map.parking)
                    .expect("a parked car holds a live spot");
                assert!(taken.insert(spot.id()), "two cars share a bay");
                assert!(v.trans.pos.distance(data.trans.pos) < 0.05);
                parked += 1;
            }
            VehicleState::Driving => {
                assert!(v.collider.is_some(), "a released car is a road user");
                released += 1;
            }
            other => panic!("{car:?} in {other:?}"),
        }
    }
    (parked, released)
}

#[test]
fn a_split_moves_parked_cars_to_the_new_pieces_or_releases_them() {
    let mut ctx = TestCtx::new_fast();
    ctx.build_roads(&[vec3(50., 100., 0.), vec3(450., 100., 0.)]);
    let cars: Vec<_> = (0..130)
        .filter_map(|i| {
            let at = vec3(60. + 3. * i as f32, 100., 0.);
            spawn_parked_vehicle(&mut ctx.g, VehicleKind::Car, at)
        })
        .collect();
    ctx.tick_fast();
    let (before, _) = car_states(&ctx, &cars);
    assert_eq!(before, cars.len());
    split_with_footpath(&mut ctx, 250.);
    ctx.tick_fast();
    ctx.tick_fast();
    let (parked, released) = car_states(&ctx, &cars);
    assert_eq!(parked + released, cars.len());
    assert!(
        parked > cars.len() - 10,
        "{parked} parked, {released} released"
    );
    let reloaded: crate::Simulation =
        Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).expect("save reloads");
    assert_eq!(reloaded.hashes(), ctx.g.hashes());
}

#[test]
fn a_released_car_can_still_take_its_owner_somewhere() {
    use crate::economy::TripPurpose;
    use crate::map_dynamic::Destination;
    use crate::transportation::Location;
    use geom::vec2;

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
    let human = crate::souls::human::spawn_human(&mut ctx.g, home).unwrap();
    let car = ctx.g.world.humans[human]
        .router
        .personal_car
        .expect("resident car");
    ctx.tick_fast();
    let x = ctx.g.get(car).unwrap().trans.pos;
    // Fill the bays around it so the split cannot re-anchor the car and it has to be released.
    let blockers: Vec<_> = (0..40)
        .filter_map(|i| {
            let at = vec3(x.x - 60. + 3. * i as f32, x.y, 0.);
            spawn_parked_vehicle(&mut ctx.g, VehicleKind::Car, at)
        })
        .collect();
    ctx.tick_fast();
    split_with_footpath(&mut ctx, x.x);
    ctx.tick_fast();
    ctx.tick_fast();
    assert!(ctx.g.get(car).is_some(), "the resident's car was deleted");
    car_states(&ctx, &blockers);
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
}

mod one_way {
    use super::*;
    use crate::map::building_parking::{
        lot_footprint, lot_mouth_fault, lot_mouth_position, parking_entrance_near, GarageKind,
        LotFrame, LotMouth, MouthUse, SurfaceLotDraft,
    };
    use crate::map::{CurbAnchor, LanePatternBuilder, Map, RoadSide, SmallRoadPreset};
    use crate::world_command::Rejection;

    /// A one-way street along y = 200 (traffic runs toward +x), with a two-way street at y = 100.
    fn one_way_street(curb_parking: bool) -> TestCtx {
        let ctx = TestCtx::new();
        {
            let mut map = ctx.g.map_mut();
            let from = map.project(vec3(75., 200., 0.), 0.0, ProjectFilter::ALL);
            let to = map.project(vec3(450., 200., 0.), 0.0, ProjectFilter::ALL);
            map.make_connection(
                from,
                to,
                None,
                &SmallRoadPreset::LocalOneWay { curb_parking }.lane_pattern(),
            )
            .expect("one-way street");
            let from = map.project(vec3(75., 100., 0.), 0.0, ProjectFilter::ALL);
            let to = map.project(vec3(450., 100., 0.), 0.0, ProjectFilter::ALL);
            map.make_connection(from, to, None, &LanePatternBuilder::default().build());
        }
        ctx
    }

    fn curb(map: &Map, x: f32, y: f32) -> CurbAnchor {
        parking_entrance_near(map, vec3(x, y, 0.)).expect("curb near the point")
    }

    /// The street's two curbs, as the tool would pick them from either side.
    fn both_curbs(map: &Map) -> [CurbAnchor; 2] {
        let curbs = [curb(map, 250., 192.), curb(map, 250., 208.)];
        assert_ne!(curbs[0].side, curbs[1].side, "one curb per side");
        curbs
    }

    #[test]
    fn a_public_garage_can_use_either_curb_of_a_one_way_street() {
        for curb_parking in [false, true] {
            for kind in [GarageKind::MultiStorey, GarageKind::Underground] {
                let mut ctx = one_way_street(curb_parking);
                let curbs = both_curbs(&ctx.g.map());
                for entrance in curbs {
                    ctx.g
                        .apply_commands([&WorldCommand::MapPlaceParkingGarage { kind, entrance }]);
                    let garage = ctx.g.read::<CommandOutcomes>().parking_garage(0).unwrap();
                    let garage = garage.unwrap_or_else(|reason| {
                        panic!("{curb_parking} {kind:?} {:?}: {reason:?}", entrance.side)
                    });
                    let map = ctx.g.map();
                    let street_y = 200.;
                    let door = map.get(garage).unwrap().door_pos.y;
                    let curb_y = if entrance.side == RoadSide::Right {
                        // Traffic runs toward +x: the right-hand curb is the southern one.
                        door < street_y
                    } else {
                        door > street_y
                    };
                    assert!(curb_y, "the garage stands on the curb it was placed on");
                    drop(map);
                    let bytes = Bincode::encode(&ctx.g).unwrap();
                    let reloaded: crate::Simulation =
                        Bincode::decode(&bytes).expect("save reloads");
                    assert_eq!(reloaded.hashes(), ctx.g.hashes());
                }
            }
        }
    }

    #[test]
    fn a_surface_lot_can_use_either_curb_of_a_one_way_street() {
        for curb_parking in [false, true] {
            let mut ctx = one_way_street(curb_parking);
            let curbs = both_curbs(&ctx.g.map());
            for at in curbs {
                let frame = LotFrame::Curb(at);
                let entrance = {
                    let map = ctx.g.map();
                    let pad = lot_footprint(&map, frame, 2).expect("lot footprint");
                    let seen = lot_mouth_position(&map, pad, at);
                    assert!(
                        seen.is_some(),
                        "{curb_parking} {:?}: {:?}",
                        at.side,
                        lot_mouth_fault(&map, pad, at)
                    );
                    at
                };
                let draft = SurfaceLotDraft {
                    frame,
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
                let (quote, _) =
                    ctx.g
                        .quote_surface_lot(draft)
                        .unwrap_or_else(|reason: Rejection| {
                            panic!("{curb_parking} {:?}: {reason:?}", at.side)
                        });
                ctx.g
                    .apply_commands([&WorldCommand::MapPlaceParkingLot { draft, quote }]);
                ctx.g
                    .read::<CommandOutcomes>()
                    .parking_lot(0)
                    .unwrap()
                    .unwrap_or_else(|reason| panic!("{:?}: {reason:?}", at.side));
                let bytes = Bincode::encode(&ctx.g).unwrap();
                let reloaded: crate::Simulation = Bincode::decode(&bytes).expect("save reloads");
                assert_eq!(reloaded.hashes(), ctx.g.hashes());
            }
        }
    }
}

mod one_way_visit {
    use super::*;
    use crate::economy::TripPurpose;
    use crate::map::building_parking::{parking_entrance_near, GarageKind};
    use crate::map::{ProjectFilter, RoadSide, SmallRoadPreset};
    use crate::map_dynamic::Destination;
    use crate::transportation::Location;
    use geom::vec2;

    /// A resident whose car waits on the street drives around a one-way loop to a house with a
    /// public garage on the loop's left-hand curb, and the garage takes the car.
    #[test]
    fn a_garage_on_the_second_curb_of_a_one_way_street_takes_the_car() {
        let mut ctx = TestCtx::new();
        let corners = [
            vec3(75., 100., 0.),
            vec3(450., 100., 0.),
            vec3(450., 280., 0.),
            vec3(75., 280., 0.),
            vec3(75., 100., 0.),
        ];
        {
            let mut map = ctx.g.map_mut();
            for pair in corners.windows(2) {
                let a = map.project(pair[0], 0.0, ProjectFilter::ALL);
                let b = map.project(pair[1], 0.0, ProjectFilter::ALL);
                map.make_connection(
                    a,
                    b,
                    None,
                    &SmallRoadPreset::LocalOneWay { curb_parking: true }.lane_pattern(),
                )
                .expect("one-way street");
            }
        }
        ctx.set_residential_demand(1.0);
        let home = ctx.build_house_near(vec2(300., 80.));
        let visited = ctx.build_house_near(vec2(190., 120.));
        let entrance = parking_entrance_near(&ctx.g.map(), vec3(150., 119., 0.)).unwrap();
        assert_eq!(entrance.side, RoadSide::Left, "traffic runs toward +x");
        ctx.g.apply_commands([&WorldCommand::MapPlaceParkingGarage {
            kind: GarageKind::MultiStorey,
            entrance,
        }]);
        let garage = ctx
            .g
            .read::<CommandOutcomes>()
            .parking_garage(0)
            .unwrap()
            .expect("garage on the second curb");
        let human = crate::souls::human::spawn_human(&mut ctx.g, home).unwrap();
        let car = ctx.g.world.humans[human]
            .router
            .personal_car
            .expect("resident car");
        ctx.g.world.edit_human(human, |human| {
            human
                .router
                .go_to_for(Destination::Building(visited), TripPurpose::Leisure);
            human.decision.wait = u8::MAX;
        });
        let mut arrived = false;
        for _ in 0..30_000 {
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
        let summary = ctx.g.building_parking(garage).unwrap();
        assert_eq!(
            summary.occupied + summary.held,
            1,
            "the garage took the car"
        );
        assert!(!matches!(
            ctx.g.world.vehicles[car].vehicle.state,
            crate::transportation::VehicleState::Parked(_)
        ));
    }
}

mod one_way_driveways {
    use super::*;
    use crate::map::{Density, LanePatternBuilder, SmallRoadPreset, ZoneCell, ZoneKind};

    /// Low-density houses along a one-way street get a driveway on both of its curbs.
    #[test]
    fn houses_on_both_sides_of_a_one_way_street_get_driveways() {
        let mut ctx = TestCtx::new();
        {
            let mut map = ctx.g.map_mut();
            let from = map.project(vec3(75., 200., 0.), 0.0, ProjectFilter::ALL);
            let to = map.project(vec3(450., 200., 0.), 0.0, ProjectFilter::ALL);
            map.make_connection(
                from,
                to,
                None,
                &SmallRoadPreset::LocalOneWay {
                    curb_parking: false,
                }
                .lane_pattern(),
            )
            .expect("one-way street");
            // A second street far to the north keeps the lots on that side from being cut.
            let from = map.project(vec3(75., 320., 0.), 0.0, ProjectFilter::ALL);
            let to = map.project(vec3(450., 320., 0.), 0.0, ProjectFilter::ALL);
            map.make_connection(from, to, None, &LanePatternBuilder::default().build());
        }
        let lots: Vec<_> = ctx
            .g
            .map()
            .lots()
            .values()
            .filter(|lot| (lot.shape.center().y - 200.).abs() < 40. && lot.shape.center().x > 100.)
            .map(|lot| (lot.id, lot.shape.center().y > 200.))
            .collect();
        let (mut north, mut south) = (0, 0);
        for (lot, is_north) in lots {
            let Ok(growable) = ctx.g.place_zoned_growable(
                lot,
                ZoneCell {
                    kind: ZoneKind::Residential,
                    density: Density::Low,
                },
            ) else {
                continue;
            };
            if ctx.g.building_parking(growable.building).is_some() {
                *if is_north { &mut north } else { &mut south } += 1;
            }
        }
        assert!(south > 0, "driveways on the street's right-hand curb");
        assert!(north > 0, "driveways on the street's left-hand curb");
    }
}
