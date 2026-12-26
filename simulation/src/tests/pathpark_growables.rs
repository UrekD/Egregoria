use super::TestCtx;
use crate::map::{Density, Lot, ZoneCell, ZoneKind};
use crate::transportation::VehicleState;
use geom::{vec2, vec3};

#[test]
fn pathpark_home_car_uses_its_own_parcel() {
    let mut ctx = TestCtx::new();
    ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
    let lot = {
        let map = ctx.g.map();
        map.lots()
            .values()
            .filter(|lot| !Lot::footprint_obstructed(&map, lot.shape, false))
            .min_by_key(|lot| lot.shape.center().distance2(vec2(250., 135.)) as i32)
            .unwrap()
            .clone()
    };
    let house = ctx
        .g
        .place_zoned_growable(
            lot.id,
            ZoneCell {
                kind: ZoneKind::Residential,
                density: Density::Low,
            },
        )
        .unwrap()
        .building;
    use crate::world_command::WorldCommand;
    use common::saveload::{Bincode, Encoder};
    let checkpoint = Bincode::encode(&ctx.g).unwrap();
    let mut vacant: crate::Simulation = Bincode::decode(&checkpoint).unwrap();
    assert_eq!(vacant.building_parking(house).unwrap().occupied, 0);
    vacant.apply_commands([&WorldCommand::MapRemoveRoad(lot.parent)]);
    assert!(vacant.map().get(lot.parent).is_none());
    assert!(vacant.building_parking(house).is_none());
    assert!(Bincode::decode::<crate::Simulation>(&Bincode::encode(&vacant).unwrap()).is_ok());

    crate::souls::human::spawn_human(&mut ctx.g, house).unwrap();
    let (car_id, car) = ctx
        .g
        .world
        .vehicles
        .iter()
        .next()
        .expect("new resident's car");
    assert!(
        matches!(car.vehicle.state, VehicleState::ParkedAtDepot),
        "the resident should park on the property, got {:?}",
        car.vehicle.state
    );
    assert!(lot.shape.contains(car.trans.pos.xy()));
    ctx.g
        .apply_commands([&WorldCommand::MapRemoveRoad(lot.parent)]);
    assert!(ctx.g.map().get(lot.parent).is_none());
    assert!(ctx.g.building_parking(house).is_none());
    assert!(ctx.g.world.vehicles.contains_key(car_id));
    let restored: crate::Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
    assert_eq!(ctx.g.hashes(), restored.hashes());
}

#[test]
fn pathpark_two_public_garage_forms_commit_once_and_reload() {
    use crate::map::building_parking::{parking_entrance_near, BuildingParkingKind, GarageKind};
    use crate::world_command::{CommandOutcomes, WorldCommand};
    use crate::Simulation;
    use common::saveload::{Bincode, Encoder};

    let mut ctx = TestCtx::new();
    ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
    let coords = [vec3(170., 115., 0.), vec3(330., 85., 0.)];
    for (kind, pick) in [GarageKind::MultiStorey, GarageKind::Underground]
        .into_iter()
        .zip(coords)
    {
        let entrance = parking_entrance_near(&ctx.g.map(), pick).unwrap();
        let command = WorldCommand::MapPlaceParkingGarage { kind, entrance };
        assert_eq!(command.validate_and_price(&ctx.g).unwrap(), kind.cost());
        let before = ctx.g.read::<crate::economy::Government>().money;
        ctx.g.apply_commands([&command]);
        let building = ctx
            .g
            .read::<CommandOutcomes>()
            .parking_garage(0)
            .unwrap()
            .unwrap();
        assert_eq!(
            ctx.g.read::<crate::economy::Government>().money,
            before - kind.cost()
        );
        let parking = ctx.g.building_parking(building).unwrap();
        assert_eq!(parking.kind, BuildingParkingKind::PublicGarage(kind));
        assert_eq!(parking.capacity, kind.spaces());
        assert_eq!(parking.occupied, 0);
        assert_eq!(parking.daily_upkeep, kind.daily_upkeep());
        let committed = ctx.g.hashes();
        ctx.g.apply_commands([&command]);
        assert!(ctx
            .g
            .read::<CommandOutcomes>()
            .parking_garage(0)
            .unwrap()
            .is_err());
        assert_eq!(ctx.g.hashes(), committed);
        let snapshot = Bincode::encode(&ctx.g).unwrap();
        let restored: Simulation = Bincode::decode(&snapshot).unwrap();
        assert_eq!(restored.hashes(), committed);
    }
}

#[test]
fn pathpark_home_car_leaves_through_the_apron_and_uses_a_destination_garage() {
    use crate::economy::TripPurpose;
    use crate::map_dynamic::Destination;
    use crate::transportation::{DrivewayPhase, Location};
    use crate::world_command::{CommandOutcomes, WorldCommand};
    use common::saveload::{Bincode, Encoder};

    let (mut ctx, home, human, car, garage) = property_trip();
    ctx.g.world.edit_human(human, |human| {
        human
            .router
            .go_to_for(Destination::Building(garage), TripPurpose::Work);
        human.decision.wait = u8::MAX;
    });
    let mut saw_exit = false;
    let mut saw_ingress = false;
    let mut saw_gate = false;
    let mut arrived = false;
    let gate = ctx.g.map().get(garage).unwrap().door_pos;
    for _ in 0..4_000 {
        ctx.g
            .world
            .edit_human(human, |human| human.decision.wait = u8::MAX);
        ctx.tick_fast();
        match ctx.g.world.vehicles[car].it.driveway_phase() {
            Some(DrivewayPhase::Exiting) if !saw_exit => {
                saw_exit = true;
                assert_eq!(ctx.g.building_parking(home).unwrap().occupied, 1);
                assert_eq!(ctx.g.building_parking(garage).unwrap().held, 1);
                ctx.g = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
            }
            Some(DrivewayPhase::Entering) if !saw_ingress => {
                saw_ingress = true;
                assert_eq!(ctx.g.building_parking(home).unwrap().occupied, 0);
                ctx.g
                    .apply_commands([&WorldCommand::SetBuildingParkingOpen {
                        building: garage,
                        open: false,
                    }]);
                assert_eq!(ctx.g.building_parking(garage).unwrap().held, 1);
                ctx.g = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
            }
            _ => {}
        }
        if !saw_gate
            && ctx.g.car_stored_inside_garage(car)
            && ctx.g.world.humans[human].location == Location::Outside
        {
            saw_gate = true;
            assert_eq!(ctx.g.world.humans[human].trans.pos, gate);
        }
        if ctx.g.world.humans[human].location == Location::Building(garage) {
            arrived = true;
            break;
        }
    }
    assert!(
        saw_exit && saw_ingress && saw_gate && arrived,
        "exit={saw_exit} ingress={saw_ingress} arrived={arrived}, current={:?} car={:?}",
        ctx.g.world.humans[human].router.cur_step(),
        ctx.g.world.vehicles[car].trans
    );
    assert_eq!(ctx.g.building_parking(garage).unwrap().occupied, 1);
    assert!(ctx.g.car_stored_inside_garage(car));
    assert!(ctx.g.world.vehicles[car].collider.is_none());
    ctx.g
        .apply_commands([&WorldCommand::MapRemoveBuilding(garage)]);
    assert!(ctx.g.read::<CommandOutcomes>().accepted.is_empty());
    ctx.g
        .apply_commands([&WorldCommand::SetBuildingParkingOpen {
            building: garage,
            open: false,
        }]);
    assert!(!ctx.g.building_parking(garage).unwrap().open);
    ctx.g = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
    let drained = (0..5_000).any(|_| {
        ctx.g
            .world
            .edit_human(human, |human| human.decision.wait = u8::MAX);
        ctx.tick_fast();
        ctx.g.building_parking(garage).unwrap().occupied == 0
    });
    assert!(
        drained,
        "an idle driver should retrieve their vehicle after closure"
    );
    assert_eq!(ctx.g.world.humans[human].router.personal_car, Some(car));
    ctx.g
        .apply_commands([&WorldCommand::MapRemoveBuilding(garage)]);
    assert!(ctx.g.map().get(garage).is_none());
}

#[test]
fn lots_ux_remote_road_deletion_during_property_egress_loads_immediately() {
    use crate::map::building_parking::{parking_entrance_near, GarageKind};
    use crate::map_dynamic::Destination;
    use crate::transportation::{DrivewayPhase, Location};
    use crate::world_command::{CommandOutcomes, WorldCommand};
    use common::saveload::{Bincode, Encoder};

    let (mut ctx, home, human, car, _) = property_trip();
    for (x, spur) in [(75., 25.), (450., 500.)] {
        for y in [155., 225.] {
            let from = ctx
                .g
                .map()
                .project(vec3(x, y, 0.), 2., crate::map::ProjectFilter::ROAD);
            assert!(matches!(from.kind, crate::map::ProjectKind::Road(_)));
            let command = WorldCommand::MapMakeConnection {
                from,
                to: crate::map::MapProject::ground(vec3(spur, y, 0.)),
                inter: None,
                pat: crate::map::LanePatternBuilder::default().build(),
            };
            ctx.g.apply_commands([&command]);
            assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
        }
    }
    let entrance = parking_entrance_near(&ctx.g.map(), vec3(300., 295., 0.)).unwrap();
    ctx.g.apply_commands([&WorldCommand::MapPlaceParkingGarage {
        kind: GarageKind::MultiStorey,
        entrance,
    }]);
    let destination = ctx
        .g
        .read::<CommandOutcomes>()
        .parking_garage(0)
        .unwrap()
        .unwrap();
    ctx.g.world.edit_human(human, |human| {
        human.router.go_to(Destination::Building(destination));
    });
    assert!((0..4_000).any(|_| {
        ctx.g
            .world
            .edit_human(human, |human| human.decision.wait = u8::MAX);
        ctx.tick_fast();
        ctx.g.world.vehicles[car].it.driveway_phase() == Some(DrivewayPhase::Exiting)
    }));
    let checkpoint = Bincode::encode(&ctx.g).unwrap();
    let links: Vec<_> = ctx
        .g
        .map()
        .roads()
        .values()
        .filter(|road| {
            let points = road.points();
            (points.first().x - points.last().x).abs() < 1.0
                && points.first().y.min(points.last().y) > 140.0
                && points.first().y.max(points.last().y) < 240.0
        })
        .map(|road| road.id)
        .collect();
    assert_eq!(links.len(), 2);
    for link in links {
        let mut sim: crate::Simulation = Bincode::decode(&checkpoint).unwrap();
        sim.apply_commands([&WorldCommand::MapRemoveRoad(link)]);
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
        let restored: crate::Simulation = Bincode::decode(&Bincode::encode(&sim).unwrap())
            .expect("deleting a downstream link must keep saved egress loadable");
        assert_eq!(sim.hashes(), restored.hashes());
        assert!(restored.building_parking(home).is_some());
        assert!(restored.building_parking(destination).is_some());
        if restored.world.vehicles[car].it.driveway_phase() == Some(DrivewayPhase::Stored) {
            assert_ne!(
                restored.world.humans[human].location,
                Location::Vehicle(car)
            );
        }
    }
}

pub(super) fn property_trip() -> (
    TestCtx,
    crate::map::BuildingID,
    crate::world::HumanID,
    crate::world::VehicleID,
    crate::map::BuildingID,
) {
    property_trip_with_demography(false)
}

fn property_trip_with_demography(
    active: bool,
) -> (
    TestCtx,
    crate::map::BuildingID,
    crate::world::HumanID,
    crate::world::VehicleID,
    crate::map::BuildingID,
) {
    use crate::map::building_parking::{parking_entrance_near, GarageKind};
    use crate::world_command::{CommandOutcomes, WorldCommand};
    let mut ctx = TestCtx::new();
    if active {
        ctx.g
            .write::<crate::souls::demography::Demography>()
            .start_at(0);
    }
    ctx.build_roads(&[
        vec3(75., 100., 0.),
        vec3(450., 100., 0.),
        vec3(450., 280., 0.),
        vec3(75., 280., 0.),
        vec3(75., 100., 0.),
    ]);
    let lot = {
        let map = ctx.g.map();
        map.lots()
            .values()
            .filter(|lot| !Lot::footprint_obstructed(&map, lot.shape, false))
            .min_by_key(|lot| lot.shape.center().distance2(vec2(280., 135.)) as i32)
            .unwrap()
            .id
    };
    let home = ctx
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
    let human = crate::souls::human::spawn_human(&mut ctx.g, home).unwrap();
    let car = ctx.g.world.humans[human].router.personal_car.unwrap();
    let entrance = parking_entrance_near(&ctx.g.map(), vec3(150., 119., 0.)).unwrap();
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
    (ctx, home, human, car, garage)
}

#[test]
fn pathpark_closing_cancels_an_uncommitted_hold() {
    use crate::map_dynamic::Destination;
    use crate::world_command::WorldCommand;
    use common::saveload::{Bincode, Encoder};

    let (mut ctx, home, human, car, garage) = property_trip();
    ctx.g.world.edit_human(human, |h| {
        h.router.go_to(Destination::Building(garage));
    });
    assert!((0..500).any(|_| {
        ctx.g.world.edit_human(human, |h| h.decision.wait = u8::MAX);
        ctx.tick_fast();
        ctx.g.building_parking(garage).unwrap().held == 1
    }));
    assert_eq!(ctx.g.building_parking(home).unwrap().occupied, 1);
    ctx.g
        .apply_commands([&WorldCommand::SetBuildingParkingOpen {
            building: garage,
            open: false,
        }]);
    assert_eq!(ctx.g.building_parking(garage).unwrap().held, 0);
    ctx.g = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
    for _ in 0..1_200 {
        ctx.g.world.edit_human(human, |h| h.decision.wait = u8::MAX);
        ctx.tick_fast();
    }
    assert_eq!(ctx.g.building_parking(garage).unwrap().occupied, 0);
    assert!(ctx.g.world.vehicles.contains_key(car));
}

#[test]
fn pathpark_despawn_preserves_the_original_stored_car() {
    use crate::utils::par_command_buffer::ParCommandBuffer;
    use crate::world::HumanEnt;
    use crate::world_command::WorldCommand;
    use common::saveload::{Bincode, Encoder};

    let (mut ctx, home, human, car, _) = property_trip();
    ctx.build_roads(&[vec3(450.0, 280.0, 0.0), vec3(450.0, 360.0, 0.0)]);
    ctx.g.read::<ParCommandBuffer<HumanEnt>>().kill(human);
    ctx.g
        .apply_commands([&WorldCommand::SetBuildingParkingOpen {
            building: home,
            open: false,
        }]);
    assert!(!ctx.g.world.humans.contains_key(human));
    assert!(ctx.g.world.vehicles.contains_key(car));
    assert_eq!(ctx.g.building_parking(home).unwrap().occupied, 1);
    let restored: crate::Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
    assert!(restored.world.vehicles.contains_key(car));
    assert_eq!(restored.building_parking(home).unwrap().occupied, 1);
    assert_eq!(restored.building_parking(home).unwrap().missing_owners, 1);
}

#[test]
fn pathpark_closing_retrieves_a_car_after_an_idle_walk_only_trip() {
    use crate::world_command::WorldCommand;

    let (mut ctx, home, human, car, _) = property_trip();
    ctx.g.world.edit_human(human, |h| {
        h.router.walk_only_pickup = true;
        h.decision.wait = u8::MAX;
    });
    ctx.g
        .apply_commands([&WorldCommand::SetBuildingParkingOpen {
            building: home,
            open: false,
        }]);

    assert!((0..4_000).any(|_| {
        ctx.g.world.edit_human(human, |h| h.decision.wait = u8::MAX);
        ctx.tick_fast();
        ctx.g.building_parking(home).unwrap().occupied == 0
    }));
    assert_eq!(ctx.g.world.humans[human].router.personal_car, Some(car));
}

#[test]
fn p10_fix_departure_drains_property_cars_and_bays() {
    use crate::map_dynamic::Destination;
    use crate::souls::demography::{demography_update, Demography, SliceStage, TICKS_PER_SLICE};
    use crate::transportation::DrivewayPhase;
    use common::saveload::{Bincode, Encoder};

    for entering in [false, true] {
        let (mut ctx, home, human, car, garage) = property_trip_with_demography(true);
        let site = if entering {
            ctx.g
                .world
                .edit_human(human, |h| h.router.go_to(Destination::Building(garage)));
            assert!((0..4_000).any(|_| {
                ctx.g.world.edit_human(human, |h| h.decision.wait = u8::MAX);
                ctx.tick_fast();
                ctx.g.world.vehicles[car].it.driveway_phase() == Some(DrivewayPhase::Entering)
            }));
            assert_eq!(ctx.g.building_parking(garage).unwrap().held, 1);
            garage
        } else {
            assert_eq!(ctx.g.building_parking(home).unwrap().occupied, 1);
            home
        };
        // Stage a pending flush while the car still owns its bay or entrance.
        let tick = ctx.g.read::<prototypes::GameTime>().tick;
        let elapsed = ctx.g.read::<crate::economy::Budget>().elapsed_ticks(tick);
        let flush_at = elapsed.next_multiple_of(10);
        ctx.g.write::<prototypes::GameTime>().tick.0 += flush_at - elapsed;
        {
            let mut demo = ctx.g.write::<Demography>();
            demo.slice = flush_at / TICKS_PER_SLICE;
            demo.stage = SliceStage::Flush;
            demo.cursor = None;
            demo.departures.insert(human);
        }
        demography_update(&mut ctx.g);

        assert!(ctx.g.get(human).is_none());
        assert!(
            ctx.g.get(car).is_none(),
            "car survived the departure batch (entering={entering})"
        );
        for sim in [
            &ctx.g,
            &Bincode::decode::<crate::Simulation>(&Bincode::encode(&ctx.g).unwrap()).unwrap(),
        ] {
            assert_eq!(sim.hashes(), ctx.g.hashes());
            let parking = sim.building_parking(site).unwrap();
            assert_eq!((parking.held, parking.occupied), (0, 0));
        }
    }
}

#[test]
fn pathpark_owner_despawn_does_not_interrupt_committed_ingress() {
    use crate::map_dynamic::Destination;
    use crate::transportation::DrivewayPhase;
    use crate::utils::par_command_buffer::ParCommandBuffer;
    use crate::world::HumanEnt;
    use common::saveload::{Bincode, Encoder};

    let (mut ctx, _, human, car, garage) = property_trip();
    ctx.g.world.edit_human(human, |h| {
        h.router.go_to(Destination::Building(garage));
    });
    assert!((0..4_000).any(|_| {
        ctx.g.world.edit_human(human, |h| h.decision.wait = u8::MAX);
        ctx.tick_fast();
        ctx.g.world.vehicles[car].it.driveway_phase() == Some(DrivewayPhase::Entering)
    }));

    ctx.g.read::<ParCommandBuffer<HumanEnt>>().kill(human);
    ctx.g.apply_commands([]);
    assert!(!ctx.g.world.humans.contains_key(human));
    assert_eq!(ctx.g.building_parking(garage).unwrap().held, 1);
    assert!(ctx.g.world.vehicles[car].collider.is_some());
    ctx.g = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();

    assert!((0..240).any(|_| {
        ctx.tick_fast();
        ctx.g.car_stored_inside_garage(car)
    }));
    let parking = ctx.g.building_parking(garage).unwrap();
    assert_eq!(
        (parking.held, parking.occupied, parking.missing_owners),
        (0, 1, 1)
    );
}

#[test]
fn pathpark_owner_despawn_during_egress_recovers_the_car_after_reload() {
    use crate::map_dynamic::Destination;
    use crate::transportation::DrivewayPhase;
    use crate::utils::par_command_buffer::ParCommandBuffer;
    use crate::world::HumanEnt;
    use common::saveload::{Bincode, Encoder};

    let (mut ctx, home, human, car, garage) = property_trip();
    ctx.g.world.edit_human(human, |h| {
        h.router.go_to(Destination::Building(garage));
    });
    assert!((0..4_000).any(|_| {
        ctx.g.world.edit_human(human, |h| h.decision.wait = u8::MAX);
        ctx.tick_fast();
        ctx.g.world.vehicles[car].it.driveway_phase() == Some(DrivewayPhase::Exiting)
    }));

    ctx.g.read::<ParCommandBuffer<HumanEnt>>().kill(human);
    ctx.g.apply_commands([]);
    assert!(!ctx.g.world.humans.contains_key(human));
    assert_eq!(ctx.g.building_parking(home).unwrap().occupied, 1);
    assert_eq!(ctx.g.building_parking(garage).unwrap().held, 0);
    ctx.g = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();

    assert!(
        (0..500).any(|_| {
            ctx.tick_fast();
            ctx.g.world.vehicles[car].vehicle.state.is_parked()
        }),
        "an ownerless car stayed on the road after rear clearance"
    );
    assert_eq!(ctx.g.building_parking(home).unwrap().occupied, 0);
}

#[test]
fn pathpark_property_departure_finds_reachable_curb_for_opposite_sidewalk() {
    use crate::map::{LaneKind, LanePatternBuilder, ProjectFilter};
    use crate::map_dynamic::{Destination, RoutingStep};
    use crate::transportation::Location;
    use crate::world_command::{CommandOutcomes, WorldCommand};

    let (mut ctx, home, human, car, _) = property_trip();
    let [from, to] = {
        let map = ctx.g.map();
        [vec3(450.0, 280.0, 0.0), vec3(450.0, 360.0, 0.0)]
            .map(|pos| map.project(pos, 0.0, ProjectFilter::ALL))
    };
    // Add a marked crossing without giving the car a turnaround to the
    // opposite lane. The driver must park on a reachable approach and walk.
    ctx.g.apply_commands([&WorldCommand::MapMakeConnection {
        from,
        to,
        inter: None,
        pat: LanePatternBuilder::default().one_way(true).build(),
    }]);
    assert_eq!(ctx.g.read::<CommandOutcomes>().accepted.as_slice(), [0]);
    let destination = {
        let map = ctx.g.map();
        let door = map.get(home).unwrap().door_pos;
        let opposite = vec3(door.x + 10.0, 92.0, door.z);
        let lane = map
            .nearest_lane(opposite, LaneKind::Walking, Some(24.0))
            .unwrap();
        map.get(lane).unwrap().points.project(opposite)
    };
    ctx.g.world.edit_human(human, |person| {
        person.router.go_to(Destination::Outside(destination));
    });
    assert!(
        (0..16_000).any(|_| {
            ctx.g
                .world
                .edit_human(human, |person| person.decision.wait = u8::MAX);
            ctx.tick_fast();
            let person = &ctx.g.world.humans[human];
            person.location == Location::Outside
                && matches!(person.router.cur_step(),
                    Some(RoutingStep::WalkProperty(target, _)) if *target == destination)
                && matches!(
                    ctx.g.world.vehicles[car].vehicle.state,
                    VehicleState::Parked(_)
                )
        }),
        "driver at {:?}, car {:?}, parking error {:?}",
        ctx.g.world.humans[human].trans.pos,
        ctx.g.world.vehicles[car].vehicle.state,
        ctx.g.world.humans[human].router.last_error,
    );
}

#[test]
fn pathpark_closing_in_transit_replans_to_another_public_garage() {
    use crate::map::building_parking::{parking_entrance_near, GarageKind};
    use crate::map_dynamic::{Destination, ParkingManagement};
    use crate::world_command::{CommandOutcomes, WorldCommand};

    let (mut ctx, home, human, car, garage) = property_trip();
    let entrance = parking_entrance_near(&ctx.g.map(), vec3(430., 194., 0.)).unwrap();
    ctx.g.apply_commands([&WorldCommand::MapPlaceParkingGarage {
        kind: GarageKind::Underground,
        entrance,
    }]);
    let alternate = ctx
        .g
        .read::<CommandOutcomes>()
        .parking_garage(0)
        .unwrap()
        .unwrap();
    {
        let mut parking = ctx.g.write::<ParkingManagement>();
        for (spot, _) in ctx.g.map().parking.all_spots() {
            parking.mask(spot);
        }
    }
    ctx.g.world.edit_human(human, |h| {
        h.router.go_to(Destination::Building(garage));
    });
    assert!((0..4_000).any(|_| {
        ctx.g.world.edit_human(human, |h| h.decision.wait = u8::MAX);
        ctx.tick_fast();
        ctx.g.building_parking(home).unwrap().occupied == 0
            && ctx.g.building_parking(garage).unwrap().held == 1
            && ctx.g.world.vehicles[car].it.driveway_phase().is_none()
    }));
    ctx.g
        .apply_commands([&WorldCommand::SetBuildingParkingOpen {
            building: garage,
            open: false,
        }]);

    assert!(
        (0..6_000).any(|_| {
            ctx.g.world.edit_human(human, |h| h.decision.wait = u8::MAX);
            ctx.tick_fast();
            ctx.g.building_parking(alternate).unwrap().occupied == 1
        }),
        "the original car did not reach the alternate garage"
    );
    assert_eq!(ctx.g.world.humans[human].router.personal_car, Some(car));
    assert_eq!(ctx.g.building_parking(garage).unwrap().occupied, 0);
}

#[test]
fn pathpark_property_departure_uses_shared_garage_when_curbs_are_full() {
    use crate::map_dynamic::{Destination, ParkingManagement};

    let (mut ctx, _, human, _, garage) = property_trip();
    let door = ctx.g.map().get(garage).unwrap().door_pos;
    {
        let mut parking = ctx.g.write::<ParkingManagement>();
        for (spot, _) in ctx.g.map().parking.all_spots() {
            parking.mask(spot);
        }
    }
    ctx.g.world.edit_human(human, |h| {
        h.router.go_to(Destination::Outside(door));
    });
    assert!((0..500).any(|_| {
        ctx.g.world.edit_human(human, |h| h.decision.wait = u8::MAX);
        ctx.tick_fast();
        ctx.g.building_parking(garage).unwrap().held == 1
    }));
}

#[test]
fn pathpark_property_departure_uses_distant_street_bays_when_nearby_supply_is_closed() {
    use crate::map_dynamic::{Destination, ParkingManagement, RoutingStep, NEAR_PARKING_RADIUS};
    use crate::transportation::{Location, VehicleState};
    use crate::world_command::WorldCommand;

    let (mut ctx, home, human, car, garage) = property_trip();
    let door = ctx.g.map().get(garage).unwrap().door_pos;
    ctx.g
        .apply_commands([&WorldCommand::SetBuildingParkingOpen {
            building: garage,
            open: false,
        }]);
    {
        let map = ctx.g.map();
        let mut parking = ctx.g.write::<ParkingManagement>();
        for (spot, data) in map.parking.all_spots() {
            if data.trans.pos.distance(door) <= NEAR_PARKING_RADIUS {
                parking.mask(spot);
            }
        }
        let mut work = 1_024;
        assert!(!parking
            .property_curb_candidates(&map, door, &mut work)
            .1
            .is_empty());
    }
    ctx.g.world.edit_human(human, |h| {
        h.router.go_to(Destination::Outside(door));
    });

    let parked = (0..7_000).any(|_| {
        ctx.g.world.edit_human(human, |h| h.decision.wait = u8::MAX);
        ctx.tick_fast();
        let driver = &ctx.g.world.humans[human];
        let vehicle = &ctx.g.world.vehicles[car];
        let walking_to_destination = matches!(
            driver.router.cur_step(),
            Some(RoutingStep::WalkProperty(target, _)) if *target == door
        );
        driver.location == Location::Outside
            && walking_to_destination
            && matches!(vehicle.vehicle.state, VehicleState::Parked(_))
            && vehicle.trans.pos.distance(door) > NEAR_PARKING_RADIUS
    });
    let driver = &ctx.g.world.humans[human];
    let vehicle = &ctx.g.world.vehicles[car];
    assert!(
        parked,
        "driver at {:?} ({:?}) with step {:?}, error {:?}; car at {:?} with state {:?}",
        driver.trans.pos,
        driver.location,
        driver.router.cur_step(),
        driver.router.last_error,
        vehicle.trans.pos,
        vehicle.vehicle.state,
    );
    assert_eq!(ctx.g.world.humans[human].router.personal_car, Some(car));
    assert_eq!(ctx.g.building_parking(home).unwrap().occupied, 0);
    assert_eq!(ctx.g.building_parking(garage).unwrap().occupied, 0);
}

#[test]
fn pathpark_oversized_garage_batch_has_no_side_effects() {
    use crate::map::building_parking::GarageKind;
    use crate::world_command::{
        CommandOutcomes, PrepareBudget, Rejection, WorldCommand, MAX_TILED_COMMANDS,
    };

    let (mut ctx, _, _, _, garage) = property_trip();
    let mut entrance = ctx.g.building_parking(garage).unwrap().entrance;
    entrance.station_cm += 16_000;
    entrance = ctx
        .g
        .map()
        .pick_curb(entrance.road, entrance.side, entrance.station_cm)
        .unwrap();
    let command = WorldCommand::MapPlaceParkingGarage {
        kind: GarageKind::Underground,
        entrance,
    };
    assert!(command.validate_and_price(&ctx.g).is_ok());
    assert!(matches!(
        command.prepare_single(&ctx.g, &mut PrepareBudget::for_preview(1)),
        Err(Rejection::WaterWorkLimit)
    ));
    ctx.g
        .apply_commands(std::iter::repeat_n(&command, MAX_TILED_COMMANDS + 1));
    assert!(ctx.g.read::<CommandOutcomes>().accepted.is_empty());
}

#[test]
fn pathpark_imports_only_suppress_parking_for_the_benchmark_profile() {
    use crate::map::BuildingKind;
    use prototypes::{GrowableChainKey, GrowableZoneKind};

    for curb_only in [false, true] {
        let mut ctx = TestCtx::new();
        if curb_only {
            ctx.g.use_curb_only_benchmark_parking();
        }
        let company = prototypes::prototypes()
            .growable_company_for_chain(GrowableChainKey {
                zone_kind: GrowableZoneKind::Pure(ZoneKind::Commercial),
                density: Density::Low,
                level: 1,
            })
            .unwrap()
            .base
            .id;
        ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
        let map = ctx.g.map();
        let lot = map
            .lots()
            .values()
            .filter(|lot| {
                let center = lot.shape.center();
                lot.shape.axis().iter().all(|axis| axis.mag() >= 29.5)
                    && center.y < 100.0
                    && (175.0..310.0).contains(&center.x)
                    && !Lot::footprint_obstructed(&map, lot.shape, false)
            })
            .max_by(|a, b| {
                let area = |lot: &Lot| {
                    lot.shape
                        .axis()
                        .iter()
                        .map(|axis| axis.mag())
                        .product::<f32>()
                };
                area(a).total_cmp(&area(b))
            })
            .unwrap()
            .id;
        drop(map);
        let shop = ctx
            .g
            .seed_imported_growable(lot, BuildingKind::GoodsCompany(company), Density::Low)
            .unwrap();
        assert_eq!(ctx.g.building_parking(shop).is_some(), !curb_only);
    }
}

#[test]
fn pathpark_wave3_surface_lot_quote_modes_and_reload() {
    use crate::map::building_parking::{
        lot_footprint, parking_entrance_near, BuildingParkingKind, LotFrame, LotMouth, MouthUse,
        SurfaceLotDraft,
    };
    use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};
    use common::saveload::{Bincode, Encoder};

    let mut ctx = TestCtx::new();
    ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
    let (frame, inbound, outbound, gate) = {
        let map = ctx.g.map();
        let at = |x| parking_entrance_near(&map, vec3(x, 115., 0.)).unwrap();
        (
            LotFrame::Curb(at(245.)),
            LotMouth {
                at: at(238.),
                mode: MouthUse::In,
            },
            LotMouth {
                at: at(252.),
                mode: MouthUse::Out,
            },
            crate::map::PathEndpoint::Sidewalk(at(255.)),
        )
    };
    let mut draft = SurfaceLotDraft {
        frame,
        width_blocks: 3,
        mouths: [Some(inbound), None],
        foot_gate: Some(gate),
    };
    assert!(
        ctx.g.quote_surface_lot(draft).is_err(),
        "a lot needs a legal exit"
    );
    draft.mouths[1] = Some(outbound);
    let pad = lot_footprint(&ctx.g.map(), frame, draft.width_blocks).unwrap();
    assert_eq!(pad.blocks().count(), 6);
    let (quote, price) = ctx.g.quote_surface_lot(draft).unwrap();
    let command = WorldCommand::MapPlaceParkingLot { draft, quote };
    let rejected = WorldCommand::MapPlaceParkingLot {
        draft,
        quote: quote ^ 1,
    };
    assert_eq!(
        rejected.validate_and_price(&ctx.g),
        Err(Rejection::StaleRoadQuote)
    );
    let before = ctx.g.read::<crate::economy::Government>().money;
    ctx.g.apply_commands([&command]);
    let id = ctx
        .g
        .read::<CommandOutcomes>()
        .parking_lot(0)
        .unwrap()
        .unwrap();
    let lot = id;
    let id = ctx.g.map().parking_lot_building(lot).unwrap();
    let summary = ctx.g.building_parking(id).unwrap();
    assert_eq!(summary.kind, BuildingParkingKind::SurfaceLot(draft));
    assert_eq!(usize::from(summary.capacity), pad.stall_centers().count());
    let stalls = ctx.g.map().parking_lot_stalls(lot).unwrap().to_vec();
    assert_eq!(stalls.len(), usize::from(summary.capacity));
    assert!(stalls
        .iter()
        .all(|&id| ctx.g.map().parking.get(id).is_some()));
    assert_eq!((summary.occupied, summary.held), (0, 0));
    assert_eq!(
        ctx.g.read::<crate::economy::Government>().money,
        before - price
    );

    let checkpoint = Bincode::encode(&ctx.g).unwrap();
    let mut restored: crate::Simulation = Bincode::decode(&checkpoint).unwrap();
    assert_eq!(ctx.g.hashes(), restored.hashes());
    assert_eq!(restored.map().parking_lot_building(lot), Some(id));
    assert_eq!(
        restored.map().parking_lot_stalls(lot),
        Some(stalls.as_slice())
    );
    restored.apply_commands([&command]);
    assert!(restored
        .read::<CommandOutcomes>()
        .parking_lot(0)
        .unwrap()
        .is_err());
    assert_eq!(
        restored.read::<crate::economy::Government>().money,
        before - price
    );
    restored.apply_commands([&WorldCommand::MapRemoveBuilding(id)]);
    assert!(restored.building_parking(id).is_none());
    assert!(restored.map().parking_lot_building(lot).is_none());
    assert!(stalls
        .iter()
        .all(|&id| restored.map().parking.get(id).is_none()));
    let (quote, _) = restored.quote_surface_lot(draft).unwrap();
    restored.apply_commands([&WorldCommand::MapPlaceParkingLot { draft, quote }]);
    let rebuilt = restored
        .read::<CommandOutcomes>()
        .parking_lot(0)
        .unwrap()
        .unwrap();
    assert_ne!(rebuilt, lot);
}

#[test]
fn pathpark_wave3_local_one_way_reverses_with_optional_curb_bays() {
    use crate::map::road_edit::{preview_road_upgrade, road_edit_stamp, RoadUpgrade};
    use crate::map::{LaneKind, SmallRoadPreset};
    use crate::world_command::WorldCommand;
    use common::saveload::{Bincode, Encoder};

    for curb_parking in [false, true] {
        let mut ctx = TestCtx::new();
        let pat = SmallRoadPreset::LocalOneWay { curb_parking }.lane_pattern();
        let build = WorldCommand::MapMakeConnection {
            from: crate::map::MapProject::ground(vec3(75., 100., 0.)),
            to: crate::map::MapProject::ground(vec3(245., 100., 0.)),
            inter: None,
            pat,
        };
        let build: WorldCommand = Bincode::decode(&Bincode::encode(&build).unwrap()).unwrap();
        ctx.g.apply_commands([&build]);
        let (id, src, dst, old_bay) = {
            let map = ctx.g.map();
            let road = map
                .roads()
                .values()
                .find(|road| road.points().first().xy() == vec2(75., 100.))
                .unwrap();
            assert_eq!(road.width, if curb_parking { 12.5 } else { 10.0 });
            assert_eq!(
                road.outgoing_lanes_from(road.src)
                    .iter()
                    .filter(|(_, k)| *k == LaneKind::Driving)
                    .count(),
                1
            );
            assert!(!road
                .outgoing_lanes_from(road.dst)
                .iter()
                .any(|(_, k)| *k == LaneKind::Driving));
            let old_bay = map.parking.all_spots().find_map(|(spot, bay)| {
                road.lanes_iter()
                    .any(|(id, kind)| id == bay.parent && kind == LaneKind::Parking)
                    .then_some(spot)
            });
            assert_eq!(old_bay.is_some(), curb_parking);
            (road.id, road.src, road.dst, old_bay)
        };
        let house = ctx
            .g
            .write::<crate::map::Map>()
            .build_special_building(
                &geom::OBB::new(vec2(150., 122.), geom::Vec2::X, 8., 8.),
                crate::map::BuildingKind::House,
                prototypes::BuildingGen::House,
                None,
                Some(id),
            )
            .unwrap();
        let mut pattern = {
            let map = ctx.g.map();
            map.get(id).unwrap().pattern(map.lanes())
        };
        for (kind, speed) in pattern
            .lanes_forward
            .iter_mut()
            .chain(&mut pattern.lanes_backward)
        {
            if *kind == LaneKind::Driving {
                *speed = 8.0;
            }
        }
        let mut speed_budget = crate::world_command::PrepareBudget::for_preview(1_000_000);
        let speed_stamp = road_edit_stamp(&ctx.g, id, &mut speed_budget).unwrap();
        let speed_change = RoadUpgrade::Replace(pattern);
        let speed_quote =
            preview_road_upgrade(&ctx.g, id, speed_stamp, &speed_change, &mut speed_budget)
                .unwrap();
        ctx.g.apply_commands([&WorldCommand::MapUpgradeRoad {
            road: id,
            expected: speed_stamp,
            change: speed_change,
            quote: speed_quote.quote,
        }]);
        assert!(ctx
            .g
            .read::<crate::world_command::CommandOutcomes>()
            .road_edit(0)
            .unwrap()
            .is_ok());

        ctx.g = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        ctx.g
            .write::<crate::map_dynamic::Transit>()
            .lines
            .insert_with_key(|id| crate::map_dynamic::TransitLine {
                id,
                stops: Vec::new(),
                target_vehicles: 0,
                fare: prototypes::Money::ZERO,
                color: geom::Color::WHITE,
                suspended: true,
            });
        let change = RoadUpgrade::ReverseOneWay;
        let mut budget = crate::world_command::PrepareBudget::for_preview(1_000_000);
        let expected = road_edit_stamp(&ctx.g, id, &mut budget).unwrap();
        let preview = preview_road_upgrade(&ctx.g, id, expected, &change, &mut budget).unwrap();
        let command = WorldCommand::MapUpgradeRoad {
            road: id,
            expected,
            change,
            quote: preview.quote,
        };
        let parked = old_bay.map(|spot| {
            let reservation = ctx
                .g
                .write::<crate::map_dynamic::ParkingManagement>()
                .reserve_exact(spot)
                .unwrap();
            crate::transportation::spawn_parked_vehicle_with_spot(
                &mut ctx.g,
                crate::transportation::VehicleKind::Car,
                reservation,
            )
            .unwrap()
        });
        ctx.g.apply_commands([&command]);
        assert!(parked.is_none_or(|id| ctx.g.world.vehicles.contains_key(id)));
        {
            let outcomes = ctx.g.read::<crate::world_command::CommandOutcomes>();
            assert_eq!(outcomes.accepted, [0], "{:?}", outcomes.last);
        }
        let map = ctx.g.map();
        let road = map.get(id).unwrap();
        let lane = road
            .lanes_iter()
            .find_map(|(id, k)| (k == LaneKind::Driving).then(|| map.get(id).unwrap()))
            .unwrap();
        assert_eq!((lane.src, lane.dst), (dst, src));
        assert_eq!(lane.speed_limit, 8.0);
        assert!(road.connected_buildings.contains(&house));
        if let Some(old_bay) = old_bay {
            assert!(map.parking.get(old_bay).is_none());
            let parking_lane = road
                .outgoing_lanes_from(dst)
                .iter()
                .find(|(_, kind)| *kind == LaneKind::Parking)
                .unwrap()
                .0;
            assert!(map.parking.spots(parking_lane).unwrap().next().is_some());
        }
    }
}

#[test]
fn pathpark_wave3_surface_lot_parks_a_visible_car_and_releases_it_after_reload() {
    use crate::economy::TripPurpose;
    use crate::map::building_parking::{
        parking_entrance_near, LotFrame, LotMouth, MouthUse, SurfaceLotDraft,
    };
    use crate::map_dynamic::Destination;
    use crate::transportation::Location;
    use crate::world_command::{CommandOutcomes, WorldCommand};
    use common::saveload::{Bincode, Encoder};

    let (mut ctx, home, human, car, garage) = property_trip();
    ctx.g
        .apply_commands([&WorldCommand::MapRemoveBuilding(garage)]);
    let draft = {
        let map = ctx.g.map();
        let at = |x| parking_entrance_near(&map, vec3(x, 115., 0.)).unwrap();
        SurfaceLotDraft {
            frame: LotFrame::Curb(at(150.)),
            width_blocks: 3,
            mouths: [
                Some(LotMouth {
                    at: at(157.),
                    mode: MouthUse::In,
                }),
                Some(LotMouth {
                    at: at(143.),
                    mode: MouthUse::Out,
                }),
            ],
            foot_gate: Some(crate::map::PathEndpoint::Sidewalk(at(150.))),
        }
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
    let id = ctx.g.map().parking_lot_building(id).unwrap();
    ctx.g.world.edit_human(human, |actor| {
        actor
            .router
            .go_to_for(Destination::Building(id), TripPurpose::Work);
        actor.decision.wait = u8::MAX;
    });
    let arrived = (0..5_000).any(|_| {
        ctx.g
            .world
            .edit_human(human, |actor| actor.decision.wait = u8::MAX);
        ctx.tick_fast();
        ctx.g.world.humans[human].location == Location::Building(id)
    });
    assert!(
        arrived,
        "driver did not arrive: {:?}",
        ctx.g.world.humans[human].router.cur_step()
    );
    assert_eq!(ctx.g.building_parking(id).unwrap().occupied, 1);
    assert!(!ctx.g.car_stored_inside_garage(car));
    assert!(ctx
        .g
        .map()
        .get(id)
        .unwrap()
        .obb
        .contains(ctx.g.world.vehicles[car].trans.pos.xy()));
    ctx.g.apply_commands([&WorldCommand::MapRemoveBuilding(id)]);
    assert!(ctx.g.map().get(id).is_some());
    ctx.g = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
    ctx.g
        .apply_commands([&WorldCommand::SetBuildingParkingOpen {
            building: id,
            open: false,
        }]);
    ctx.g.world.edit_human(human, |actor| {
        actor
            .router
            .go_to_for(Destination::Building(home), TripPurpose::Home);
        actor.decision.wait = u8::MAX;
    });
    let returned = (0..10_000).any(|_| {
        ctx.g
            .world
            .edit_human(human, |actor| actor.decision.wait = u8::MAX);
        ctx.tick_fast();
        ctx.g.world.humans[human].location == Location::Building(home)
    });
    assert!(returned);
    assert_eq!(ctx.g.world.humans[human].router.personal_car, Some(car));
    assert_eq!(ctx.g.building_parking(id).unwrap().occupied, 0);
    ctx.g.apply_commands([&WorldCommand::MapRemoveBuilding(id)]);
    assert!(ctx.g.map().get(id).is_none());
}

#[test]
fn pathpark_wave3_rejects_building_across_path_end_gate_and_reloads() {
    use crate::map::building_parking::{
        lot_footprint, parking_entrance_near, LotFrame, LotMouth, MouthUse, SurfaceLotDraft,
    };
    use crate::map::{BuildingKind, PathEndpoint};
    use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};
    use common::saveload::{Bincode, Encoder};
    use geom::{Vec2, OBB};
    use prototypes::{BuildingGen, GoodsCompanyID};

    let mut ctx = TestCtx::new();
    ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
    let (mouth, pad, from, to) = {
        let map = ctx.g.map();
        let mouth = parking_entrance_near(&map, vec3(245., 115., 0.)).unwrap();
        let pad = lot_footprint(&map, LotFrame::Curb(mouth), 2).unwrap();
        let y = ((pad.front.xy() + pad.outward * 21.5).y * 100.0).round() as i32;
        (
            mouth,
            pad,
            map.pick_path_ground(20_500, y).unwrap(),
            map.pick_path_ground(24_500, y).unwrap(),
        )
    };
    ctx.g.apply_commands([&WorldCommand::MapMakeWalkingPath {
        from,
        to,
        control: None,
    }]);
    let road = ctx
        .g
        .read::<CommandOutcomes>()
        .walking_path(0)
        .unwrap()
        .unwrap();
    let foot_gate = {
        let map = ctx.g.map();
        let joint = map.get(road).unwrap().dst;
        let point = map.get(joint).unwrap().pos;
        let gate = map.pick_path_attachment(crate::map::ProjectKind::Intersection(joint), point);
        assert!(matches!(gate, Some(PathEndpoint::PathEnd { .. })));
        gate
    };
    let draft = SurfaceLotDraft {
        frame: LotFrame::Curb(mouth),
        width_blocks: 2,
        mouths: [
            Some(LotMouth {
                at: mouth,
                mode: MouthUse::Both,
            }),
            None,
        ],
        foot_gate,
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
    let id = ctx.g.map().parking_lot_building(id).unwrap();
    let building = WorldCommand::MapBuildSpecialBuilding {
        pos: OBB::new(pad.front.xy() + pad.outward * 19.1, Vec2::X, 2.0, 1.4),
        kind: BuildingKind::GoodsCompany(GoodsCompanyID::new("woodmill")),
        gen: BuildingGen::CenteredDoor {
            vertical_factor: 1.0,
        },
        zone: None,
        connected_road: Some(mouth.road),
    };
    let before = ctx.g.hashes();
    let bytes = Bincode::encode(&ctx.g).unwrap();
    assert!(Bincode::decode::<crate::Simulation>(&bytes).is_ok());
    ctx.g.apply_commands([&building]);
    assert!(matches!(
        ctx.g.read::<CommandOutcomes>().last.as_slice(),
        [(_, Rejection::BusyConflict)]
    ));
    assert_eq!(ctx.g.hashes(), before);
    let restored: crate::Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
    assert!(restored.building_parking(id).is_some());
}

#[test]
fn pathpark_wave3_surface_lots_share_a_boundary() {
    use crate::map::building_parking::{
        parking_entrance_near, LotFrame, LotMouth, MouthUse, SurfaceLotDraft,
    };
    use crate::world_command::{CommandOutcomes, WorldCommand};

    let mut ctx = TestCtx::new();
    ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
    for x in [245., 261.] {
        let at = parking_entrance_near(&ctx.g.map(), vec3(x, 115., 0.)).unwrap();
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
    }
}

#[test]
fn pathpark_wave3_ground_lot_apron_cannot_cross_a_footpath() {
    use crate::map::building_parking::{
        parking_entrance_near, LotFrame, LotMouth, MouthUse, SurfaceLotDraft,
    };
    use crate::world_command::{CommandOutcomes, WorldCommand};

    let mut ctx = TestCtx::new();
    ctx.build_roads(&[vec3(75., 116., 0.), vec3(450., 116., 0.)]);
    let (gate_from, gate_to) = {
        let map = ctx.g.map();
        (
            map.pick_path_ground(20_500, 14_850).unwrap(),
            map.pick_path_ground(24_800, 14_850).unwrap(),
        )
    };
    ctx.g.apply_commands([&WorldCommand::MapMakeWalkingPath {
        from: gate_from,
        to: gate_to,
        control: None,
    }]);
    let gate_road = ctx
        .g
        .read::<CommandOutcomes>()
        .walking_path(0)
        .unwrap()
        .unwrap();
    let (draft, from, to) = {
        let map = ctx.g.map();
        let at = parking_entrance_near(&map, vec3(248., 127., 0.)).unwrap();
        let road = map.get(gate_road).unwrap();
        let joint = map.get(road.dst).unwrap();
        let draft = SurfaceLotDraft {
            frame: LotFrame::Ground {
                front_block: [31, 16],
                facing: 0,
            },
            width_blocks: 2,
            mouths: [
                Some(LotMouth {
                    at,
                    mode: MouthUse::Both,
                }),
                None,
            ],
            foot_gate: map
                .pick_path_attachment(crate::map::ProjectKind::Intersection(joint.id), joint.pos),
        };
        assert!(draft.foot_gate.is_some());
        (
            draft,
            map.pick_path_ground(22_500, 12_750).unwrap(),
            map.pick_path_ground(27_500, 12_750).unwrap(),
        )
    };
    assert!(
        ctx.g.quote_surface_lot(draft).is_ok(),
        "the approach is clear"
    );
    ctx.g.apply_commands([&WorldCommand::MapMakeWalkingPath {
        from,
        to,
        control: None,
    }]);
    assert!(ctx
        .g
        .read::<CommandOutcomes>()
        .walking_path(0)
        .unwrap()
        .is_ok());
    assert!(
        ctx.g.quote_surface_lot(draft).is_err(),
        "vehicle apron crosses a footpath"
    );
}

#[test]
fn pathpark_wave3_grid_uses_two_rows_and_distinct_road_edges() {
    use crate::map::building_parking::{
        lot_footprint, parking_entrance_near, LotFrame, LotMouth, MouthUse, SurfaceLotDraft,
    };
    use crate::world_command::{CommandOutcomes, WorldCommand};

    let mut ctx = TestCtx::new();
    ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
    ctx.g.apply_commands([&WorldCommand::MapMakeConnection {
        from: crate::map::MapProject::ground(vec3(75., 137., 0.)),
        to: crate::map::MapProject::ground(vec3(450., 137., 0.)),
        inter: None,
        pat: crate::map::LanePatternBuilder::default().build(),
    }]);
    assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
    let draft = {
        let map = ctx.g.map();
        let front = parking_entrance_near(&map, vec3(245., 109., 0.)).unwrap();
        let rear = parking_entrance_near(&map, vec3(245., 129., 0.)).unwrap();
        assert_ne!(front.road, rear.road);
        let frame = LotFrame::CurbGrid {
            at: front,
            depth_blocks: 2,
        };
        let pad = lot_footprint(&map, frame, 3).unwrap();
        assert_eq!(pad.blocks().count(), 6);
        assert_eq!(pad.stall_centers().count(), 14);
        SurfaceLotDraft {
            frame,
            width_blocks: 3,
            mouths: [
                Some(LotMouth {
                    at: front,
                    mode: MouthUse::In,
                }),
                Some(LotMouth {
                    at: rear,
                    mode: MouthUse::Out,
                }),
            ],
            foot_gate: None,
        }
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
    let id = ctx.g.map().parking_lot_building(lot).unwrap();
    let summary = ctx.g.building_parking(id).unwrap();
    assert!(summary.capacity > 7, "both rows should have fitted spaces");
}

#[test]
fn pathpark_wave3_accepts_parent_snapshot_and_uses_new_protocol() {
    use common::saveload::{Bincode, Encoder, COMMAND_PROTOCOL_REVISION};

    let original = TestCtx::new().g;
    let current = Bincode::encode(&original).unwrap();
    let mut saved: crate::SimulationDeser = Bincode::decode(&current).unwrap();
    assert_eq!(saved._header.version, crate::VERSION);
    saved._header.version = crate::PROPERTY_PARKING_VERSION.to_owned();
    for name in [
        "surface_lots",
        "service_incidents",
        "site_remnants",
        "fire_fleet",
        "passenger_journey_stats",
        "passenger_rail",
        "passenger_rail_refresh",
        "passenger_tram",
    ]
    .into_iter()
    .chain(crate::HOUSEHOLD_RESOURCES)
    {
        saved.res.remove(name);
    }
    // INT-C1: the new service resources postdate the pathpark preview — the
    // parent build could not have written them.
    for name in crate::NEW_SERVICE_RESOURCES {
        saved.res.remove(name);
    }
    let registry = prototypes::prototypes().pathpark_fingerprint();
    saved.res.insert(
        "prototype_registry".into(),
        Bincode::encode(&registry).unwrap(),
    );
    saved.res.insert(
        "replay".into(),
        br#"{"version":"0.12.0+commands.4","enabled":false,"commands":[]}"#.to_vec(),
    );
    let restored = saved.into_sim().unwrap();
    assert_eq!(restored.get_tick(), original.get_tick());
    assert!(restored.read::<crate::Replay>().migrated_city());
    assert_eq!(COMMAND_PROTOCOL_REVISION, "commands.11");
}

#[test]
fn pathpark_wave3_painted_lot_keeps_a_recess_buildable() {
    use crate::map::building_parking::{
        lot_footprint, parking_entrance_near, LotFrame, LotMouth, MouthUse, SurfaceLotDraft,
    };
    use crate::world_command::{CommandOutcomes, WorldCommand};
    use common::saveload::{Bincode, Encoder};

    let mut ctx = TestCtx::new();
    ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
    let at = parking_entrance_near(&ctx.g.map(), vec3(245., 115., 0.)).unwrap();
    let rows = [0b1111, 0b1111, 0b0001, 0b0001, 0, 0, 0, 0];
    let frame = LotFrame::Curb(at).paint(rows);
    let pad = lot_footprint(&ctx.g.map(), frame, 4).unwrap();
    assert_eq!(pad.blocks().count(), 10);
    assert!(lot_footprint(
        &ctx.g.map(),
        LotFrame::Curb(at).paint([3, 3, 8, 0, 0, 0, 0, 0]),
        4
    )
    .is_none());
    let draft = SurfaceLotDraft {
        frame,
        width_blocks: 4,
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
    let lot = ctx
        .g
        .read::<CommandOutcomes>()
        .parking_lot(0)
        .unwrap()
        .unwrap();
    let pos = pad.front.xy() + pad.along * 12.0 + pad.outward * 27.0;
    let build = WorldCommand::MapBuildSpecialBuilding {
        pos: geom::OBB::new(pos, geom::Vec2::X, 2.0, 2.0),
        kind: crate::map::BuildingKind::GoodsCompany(prototypes::GoodsCompanyID::new("woodmill")),
        gen: prototypes::BuildingGen::CenteredDoor {
            vertical_factor: 1.0,
        },
        zone: None,
        connected_road: Some(at.road),
    };
    ctx.g.apply_commands([&build]);
    assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
    let resumed: crate::Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
    assert_eq!(resumed.hashes(), ctx.g.hashes());
    assert!(resumed.map().parking_lot_building(lot).is_some());
}

#[test]
fn pathpark_wave3_stock_one_way_with_local_speed_still_projects_replacement() {
    use crate::map::road_edit::{preview_road_upgrade, road_edit_stamp, RoadUpgrade};
    use crate::map::LanePatternBuilder;
    use crate::world_command::PrepareBudget;
    use common::saveload::{Bincode, Encoder};

    let ctx = TestCtx::new();
    let id = ctx
        .g
        .map_mut()
        .make_connection(
            crate::map::MapProject::ground(vec3(75., 100., 0.)),
            crate::map::MapProject::ground(vec3(245., 100., 0.)),
            None,
            &LanePatternBuilder::new()
                .one_way(true)
                .speed_limit(7.0)
                .build(),
        )
        .unwrap()
        .1;
    let restored: crate::Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
    let mut budget = PrepareBudget::for_preview(1_000_000);
    let expected = road_edit_stamp(&restored, id, &mut budget).unwrap();
    let preview = preview_road_upgrade(
        &restored,
        id,
        expected,
        &RoadUpgrade::ReverseOneWay,
        &mut budget,
    )
    .unwrap();
    assert!(preview.projected_topology.is_some());
}

#[test]
fn pathpark_wave3_surface_lot_allows_adjacent_in_place_reversal() {
    use crate::map::building_parking::{
        parking_entrance_near, LotFrame, LotMouth, MouthUse, SurfaceLotDraft,
    };
    use crate::map::road_edit::{preview_road_upgrade, road_edit_stamp, RoadUpgrade};
    use crate::map::{MapProject, ProjectKind, SmallRoadPreset};
    use crate::world_command::{CommandOutcomes, PrepareBudget, WorldCommand};
    use common::saveload::{Bincode, Encoder};

    let mut ctx = TestCtx::new();
    ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
    let (frontage, from) = {
        let map = ctx.g.map();
        let frontage = parking_entrance_near(&map, vec3(245., 115., 0.))
            .unwrap()
            .road;
        let road = map.get(frontage).unwrap();
        let joint = map.get(road.dst).unwrap();
        (
            road.id,
            MapProject {
                kind: ProjectKind::Intersection(joint.id),
                pos: joint.pos,
            },
        )
    };
    let pat = SmallRoadPreset::LocalOneWay {
        curb_parking: false,
    }
    .lane_pattern();
    let neighbor = ctx
        .g
        .map_mut()
        .make_connection(from, MapProject::ground(vec3(450., 280., 0.)), None, &pat)
        .unwrap()
        .1;
    let at = parking_entrance_near(&ctx.g.map(), vec3(245., 115., 0.)).unwrap();
    assert_eq!(at.road, frontage);
    let draft = SurfaceLotDraft {
        frame: LotFrame::Curb(at),
        width_blocks: 3,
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
    let lot = ctx
        .g
        .read::<CommandOutcomes>()
        .parking_lot(0)
        .unwrap()
        .unwrap();
    let stalls = ctx.g.map().parking_lot_stalls(lot).unwrap().to_vec();
    let change = RoadUpgrade::ReverseOneWay;
    let mut budget = PrepareBudget::for_preview(1_000_000);
    let expected = road_edit_stamp(&ctx.g, neighbor, &mut budget).unwrap();
    let preview = preview_road_upgrade(&ctx.g, neighbor, expected, &change, &mut budget).unwrap();
    let command = WorldCommand::MapUpgradeRoad {
        road: neighbor,
        expected,
        change,
        quote: preview.quote,
    };
    ctx.g.apply_commands([&command]);
    assert!(ctx
        .g
        .read::<CommandOutcomes>()
        .road_edit(0)
        .unwrap()
        .is_ok());
    assert_eq!(ctx.g.map().parking_lot_stalls(lot), Some(stalls.as_slice()));
    let restored: crate::Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
    assert_eq!(restored.hashes(), ctx.g.hashes());

    let before = ctx.g.hashes();
    ctx.g
        .apply_commands([&WorldCommand::MapRemoveRoad(frontage)]);
    let outcomes = ctx.g.read::<CommandOutcomes>();
    assert_eq!(
        outcomes.last,
        [(
            "MapRemoveRoad",
            crate::world_command::Rejection::ParkingLotAccess
        )]
    );
    drop(outcomes);
    assert_eq!(ctx.g.hashes(), before);
}

#[test]
fn pathpark_wave3_surface_samples_spend_geometry_work() {
    use crate::map::building_parking::{
        parking_entrance_near, LotFrame, LotMouth, MouthUse, SurfaceLotDraft,
    };
    use crate::world_command::Rejection;

    let ctx = TestCtx::new();
    ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
    let map = ctx.g.map();
    let at = parking_entrance_near(&map, vec3(245., 115., 0.)).unwrap();
    let draft = SurfaceLotDraft {
        frame: LotFrame::Curb(at),
        width_blocks: 3,
        mouths: [
            Some(LotMouth {
                at,
                mode: MouthUse::Both,
            }),
            None,
        ],
        foot_gate: None,
    };
    let mut allowance = crate::map::MAX_WATER_BATCH_WORK;
    assert!(map.prepare_surface_lot(draft, &mut allowance).is_ok());
    assert!(matches!(
        map.prepare_surface_lot(draft, &mut 9_000),
        Err(Rejection::WaterWorkLimit)
    ));
}

#[test]
fn pathpark_wave3_idle_transit_line_keeps_its_through_lane() {
    use crate::map::road_edit::{preview_road_upgrade, road_edit_stamp, RoadUpgrade};
    use crate::map::{LaneKind, MapProject, SmallRoadPreset};
    use crate::map_dynamic::Transit;
    use crate::world_command::{CommandOutcomes, PrepareBudget, Rejection, WorldCommand};

    let mut ctx = TestCtx::new();
    ctx.g = crate::Simulation::new_authored_flat(1, 0).unwrap();
    let (reversible, stop_road) = {
        let mut map = ctx.g.map_mut();
        let a = vec3(75., 100., 0.);
        let b = vec3(425., 100., 0.);
        let c = vec3(425., 365., 0.);
        let d = vec3(75., 365., 0.);
        let pat = SmallRoadPreset::LocalOneWay {
            curb_parking: false,
        }
        .lane_pattern();
        let reversible = map
            .make_connection(MapProject::ground(a), MapProject::ground(b), None, &pat)
            .unwrap()
            .1;
        let link = |map: &mut crate::map::Map, from, to| {
            let from = map.project(from, 0.0, crate::map::ProjectFilter::INTER);
            let to = map.project(to, 0.0, crate::map::ProjectFilter::INTER);
            map.make_connection(from, to, None, &pat).unwrap().1
        };
        link(&mut map, b, c);
        let stop_road = link(&mut map, c, d);
        link(&mut map, d, a);
        (reversible, stop_road)
    };
    let stops = {
        let map = ctx.g.map();
        let driving = map
            .get(stop_road)
            .unwrap()
            .lanes_iter()
            .find_map(|(id, kind)| (kind == LaneKind::Driving).then(|| map.get(id).unwrap()))
            .unwrap();
        [0.3, 0.7].map(|fraction| {
            let (pos, dir) = driving
                .points
                .point_dir_along(driving.points.length() * fraction);
            WorldCommand::TransitAddStop { pos, dir: dir.xy() }
        })
    };
    ctx.g.apply_commands(&stops);
    assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0, 1]);
    let stops: Vec<_> = ctx.g.read::<Transit>().stops.keys().collect();
    ctx.g
        .apply_commands([&WorldCommand::TransitCreateLine { stops }]);
    assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
    assert!(ctx.g.read::<Transit>().runs.is_empty());

    let before = ctx.g.hashes();
    let mut budget = PrepareBudget::for_preview(1_000_000);
    let expected = road_edit_stamp(&ctx.g, reversible, &mut budget).unwrap();
    let reverse = RoadUpgrade::ReverseOneWay;
    assert_eq!(
        preview_road_upgrade(&ctx.g, reversible, expected, &reverse, &mut budget).err(),
        Some(Rejection::BusyConflict),
    );
    assert_eq!(ctx.g.hashes(), before);
}

#[test]
fn pathpark_wave3_surface_lot_allows_neighbor_path_removal_with_unchanged_clip() {
    use crate::map::building_parking::{
        parking_entrance_near, LotFrame, LotMouth, MouthUse, SurfaceLotDraft,
    };
    use crate::map::PathEndpoint;
    use crate::world_command::{CommandOutcomes, WorldCommand};
    use common::saveload::{Bincode, Encoder};

    let mut ctx = TestCtx::new();
    ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
    let (from, to) = {
        let map = ctx.g.map();
        let split = parking_entrance_near(&map, vec3(350., 115., 0.)).unwrap();
        (
            PathEndpoint::Sidewalk(split),
            map.pick_path_ground(35_000, 16_500).unwrap(),
        )
    };
    ctx.g.apply_commands([&WorldCommand::MapMakeWalkingPath {
        from,
        to,
        control: None,
    }]);
    let path = ctx
        .g
        .read::<CommandOutcomes>()
        .walking_path(0)
        .unwrap()
        .unwrap();
    let at = parking_entrance_near(&ctx.g.map(), vec3(245., 115., 0.)).unwrap();
    let draft = SurfaceLotDraft {
        frame: LotFrame::Curb(at),
        width_blocks: 3,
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
    let lot = ctx
        .g
        .read::<CommandOutcomes>()
        .parking_lot(0)
        .unwrap()
        .unwrap();
    let stalls = ctx.g.map().parking_lot_stalls(lot).unwrap().to_vec();
    ctx.g.apply_commands([&WorldCommand::MapRemoveRoad(path)]);
    assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
    assert!(ctx.g.map().get(path).is_none());
    assert_eq!(ctx.g.map().parking_lot_stalls(lot), Some(stalls.as_slice()));
    let restored: crate::Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
    assert_eq!(restored.hashes(), ctx.g.hashes());
}

/// A surface lot on the straight frontage road with a one-way neighbour that
/// leaves the frontage's far junction.
fn surface_lot_beside_neighbor(
    ctx: &mut TestCtx,
    neighbor_pattern: &crate::map::LanePattern,
) -> (crate::map::RoadID, crate::map::RoadID) {
    use crate::map::building_parking::{
        parking_entrance_near, LotFrame, LotMouth, MouthUse, SurfaceLotDraft,
    };
    use crate::map::{MapProject, ProjectKind};
    use crate::world_command::{CommandOutcomes, WorldCommand};

    ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
    let (frontage, from) = {
        let map = ctx.g.map();
        let frontage = parking_entrance_near(&map, vec3(245., 115., 0.))
            .unwrap()
            .road;
        let road = map.get(frontage).unwrap();
        let joint = map.get(road.dst).unwrap();
        (
            road.id,
            MapProject {
                kind: ProjectKind::Intersection(joint.id),
                pos: joint.pos,
            },
        )
    };
    let neighbor = ctx
        .g
        .map_mut()
        .make_connection(
            from,
            MapProject::ground(vec3(450., 280., 0.)),
            None,
            neighbor_pattern,
        )
        .unwrap()
        .1;
    let at = parking_entrance_near(&ctx.g.map(), vec3(245., 115., 0.)).unwrap();
    assert_eq!(at.road, frontage);
    let draft = SurfaceLotDraft {
        frame: LotFrame::Curb(at),
        width_blocks: 3,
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
    (frontage, neighbor)
}

#[test]
fn pathpark_fu_surface_lot_denies_frontage_upgrade() {
    use crate::map::road_edit::{preview_road_upgrade, road_edit_stamp, RoadUpgrade};
    use crate::map::{LanePatternBuilder, SmallRoadPreset};
    use crate::world_command::{PrepareBudget, Rejection};

    let mut ctx = TestCtx::new();
    let pat = SmallRoadPreset::LocalOneWay {
        curb_parking: false,
    }
    .lane_pattern();
    let (frontage, _) = surface_lot_beside_neighbor(&mut ctx, &pat);
    let before = ctx.g.hashes();
    let mut budget = PrepareBudget::for_preview(1_000_000);
    let expected = road_edit_stamp(&ctx.g, frontage, &mut budget).unwrap();
    let change = RoadUpgrade::Replace(LanePatternBuilder::new().one_way(true).build());
    assert_eq!(
        preview_road_upgrade(&ctx.g, frontage, expected, &change, &mut budget).err(),
        Some(Rejection::ParkingLotAccess),
    );
    assert_eq!(ctx.g.hashes(), before);
}

#[test]
fn pathpark_fu_surface_lot_denies_neighbor_removal_that_reclips_frontage() {
    use crate::map::SmallRoadPreset;
    use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};

    let mut ctx = TestCtx::new();
    let pat = SmallRoadPreset::LocalOneWay {
        curb_parking: false,
    }
    .lane_pattern();
    let (frontage, neighbor) = surface_lot_beside_neighbor(&mut ctx, &pat);
    let before = ctx.g.hashes();
    ctx.g
        .apply_commands([&WorldCommand::MapRemoveRoad(neighbor)]);
    assert_eq!(
        ctx.g.read::<CommandOutcomes>().last,
        [("MapRemoveRoad", Rejection::ParkingLotAccess)]
    );
    assert!(ctx.g.map().get(neighbor).is_some());
    assert!(ctx.g.map().get(frontage).is_some());
    assert_eq!(ctx.g.hashes(), before);
}

#[test]
fn pathpark_fu_surface_lot_denies_junction_removal_that_takes_or_reclips_its_frontage() {
    use crate::map::SmallRoadPreset;
    use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};

    let mut ctx = TestCtx::new();
    let pat = SmallRoadPreset::LocalOneWay {
        curb_parking: false,
    }
    .lane_pattern();
    let (frontage, neighbor) = surface_lot_beside_neighbor(&mut ctx, &pat);
    let (frontage_end, neighbor_end) = {
        let map = ctx.g.map();
        (
            map.get(frontage).unwrap().dst,
            map.get(neighbor).unwrap().dst,
        )
    };
    let before = ctx.g.hashes();
    // The junction that joins the lot's frontage to the neighbouring road
    // removes the frontage with every other arm.
    // The neighbour's far junction removes only the neighbouring road, which
    // changes how the frontage is clipped at the shared junction.
    for joint in [frontage_end, neighbor_end] {
        ctx.g
            .apply_commands([&WorldCommand::MapRemoveIntersection(joint)]);
        assert_eq!(
            ctx.g.read::<CommandOutcomes>().last,
            [("MapRemoveIntersection", Rejection::ParkingLotAccess)]
        );
        assert!(ctx.g.map().get(joint).is_some());
        assert!(ctx.g.map().get(frontage).is_some());
        assert!(ctx.g.map().get(neighbor).is_some());
        assert_eq!(ctx.g.hashes(), before);
    }
}

#[test]
fn pathpark_fu_surface_lot_denies_neighbor_replacement_that_reclips_frontage() {
    use crate::map::road_edit::{preview_road_upgrade, road_edit_stamp, RoadUpgrade};
    use crate::map::{LanePatternBuilder, SmallRoadPreset};
    use crate::world_command::{PrepareBudget, Rejection};

    let mut ctx = TestCtx::new();
    let pat = SmallRoadPreset::LocalOneWay {
        curb_parking: false,
    }
    .lane_pattern();
    let (_, neighbor) = surface_lot_beside_neighbor(&mut ctx, &pat);
    let before = ctx.g.hashes();
    let mut budget = PrepareBudget::for_preview(1_000_000);
    let expected = road_edit_stamp(&ctx.g, neighbor, &mut budget).unwrap();
    let change = RoadUpgrade::Replace(
        LanePatternBuilder::new()
            .n_lanes(3)
            .speed_limit(13.0)
            .build(),
    );
    assert_eq!(
        preview_road_upgrade(&ctx.g, neighbor, expected, &change, &mut budget).err(),
        Some(Rejection::ParkingLotAccess),
    );
    assert_eq!(ctx.g.hashes(), before);
}

/// A one-way local loop whose first road is the reversible one. `size` is the
/// loop's extent from `origin`.
fn local_loop(ctx: &TestCtx, origin: geom::Vec3, size: geom::Vec2) -> [crate::map::RoadID; 4] {
    use crate::map::{MapProject, ProjectFilter, SmallRoadPreset};

    let mut map = ctx.g.map_mut();
    let a = origin;
    let b = origin + vec3(size.x, 0., 0.);
    let c = origin + vec3(size.x, size.y, 0.);
    let d = origin + vec3(0., size.y, 0.);
    let pat = SmallRoadPreset::LocalOneWay { curb_parking: true }.lane_pattern();
    let ab = map
        .make_connection(MapProject::ground(a), MapProject::ground(b), None, &pat)
        .unwrap()
        .1;
    let mut link = |from, to| {
        let from = map.project(from, 0.0, ProjectFilter::INTER);
        let to = map.project(to, 0.0, ProjectFilter::INTER);
        map.make_connection(from, to, None, &pat).unwrap().1
    };
    let bc = link(b, c);
    let cd = link(c, d);
    let da = link(d, a);
    [ab, bc, cd, da]
}

/// The road nearest `pos`, where a building there takes its road connection.
fn road_near(ctx: &TestCtx, pos: geom::Vec2) -> Option<crate::map::RoadID> {
    use crate::map::{ProjectFilter, ProjectKind};

    let map = ctx.g.map();
    map.spatial_map()
        .query_around(pos, 80.0, ProjectFilter::ROAD)
        .filter_map(|project| match project {
            ProjectKind::Road(id) => Some((
                ordered_float::OrderedFloat(
                    map.get(id)?.points().project_2d(pos).distance2(pos.z0()),
                ),
                id,
            )),
            _ => None,
        })
        .min()
        .map(|(_, id)| id)
}

/// A goods company building of `proto` at `pos`, `side` metres across with its
/// sides along `axis`, connected to the road nearest it.
fn try_place_company(
    ctx: &mut TestCtx,
    pos: geom::Vec2,
    proto: &str,
    side: f32,
    axis: geom::Vec2,
) -> Option<crate::CompanyID> {
    use crate::map::BuildingKind;
    use crate::souls::goods_company::company_soul;
    use crate::world_command::{CommandOutcomes, WorldCommand};
    use crate::SoulID;
    use geom::OBB;
    use prototypes::GoodsCompanyID;

    let proto = GoodsCompanyID::new(proto).prototype();
    let connected_road = Some(road_near(ctx, pos)?);
    ctx.g
        .apply_commands([&WorldCommand::MapBuildSpecialBuilding {
            pos: OBB::new(pos, axis, side, side),
            kind: BuildingKind::GoodsCompany(proto.id),
            gen: proto.bgen,
            zone: None,
            connected_road,
        }]);
    if ctx.g.read::<CommandOutcomes>().accepted != [0] {
        return None;
    }
    let building = ctx
        .g
        .map()
        .buildings()
        .iter()
        .filter(|(_, b)| b.obb.center() == pos)
        .map(|(id, _)| id)
        .next()
        .unwrap();
    let Some(SoulID::GoodsCompany(company)) = company_soul(&mut ctx.g, building, proto.id) else {
        panic!("unable to create company");
    };
    Some(company)
}

/// A flour factory at `pos` connected to the road nearest it. Its first truck
/// parks in the curb bay nearest the door.
fn try_place_factory(ctx: &mut TestCtx, pos: geom::Vec2) -> Option<crate::CompanyID> {
    try_place_company(ctx, pos, "flour-factory", 20.0, vec2(1.0, 0.0))
}

/// A small depot at `pos` connected to the road nearest it. Its trucks wait
/// at the depot and leave the curb bays free.
fn place_depot(ctx: &mut TestCtx, pos: geom::Vec2, axis: geom::Vec2) -> crate::CompanyID {
    try_place_company(ctx, pos, "small-depot", 20.0, axis).expect("a connected depot")
}

fn place_factory(ctx: &mut TestCtx, pos: geom::Vec2) -> crate::CompanyID {
    try_place_factory(ctx, pos).expect("a connected factory")
}

/// A freight terminal at `pos` connected to the road nearest it.
fn place_freight_terminal(ctx: &mut TestCtx, pos: geom::Vec2) -> crate::FreightStationID {
    use crate::map::BuildingKind;
    use crate::souls::freight_station::freight_station_soul;
    use crate::world_command::{CommandOutcomes, WorldCommand};
    use geom::{Vec2, OBB};
    use prototypes::{BuildingGen, FreightStationPrototypeID};

    let proto = FreightStationPrototypeID::new("freight-station");
    let connected_road = Some(road_near(ctx, pos).expect("a road near the terminal"));
    ctx.g
        .apply_commands([&WorldCommand::MapBuildSpecialBuilding {
            pos: OBB::new(pos, vec2(1.0, 0.0), 12.0, 12.0),
            kind: BuildingKind::RailFreightStation(proto),
            gen: BuildingGen::NoWalkway {
                door_pos: Vec2::ZERO,
            },
            zone: None,
            connected_road,
        }]);
    assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
    let building = ctx
        .g
        .map()
        .buildings()
        .iter()
        .filter(|(_, b)| b.obb.center() == pos)
        .map(|(id, _)| id)
        .next()
        .unwrap();
    freight_station_soul(&mut ctx.g, building, proto).expect("a freight station soul")
}

fn reverse_preview(
    ctx: &TestCtx,
    road: crate::map::RoadID,
    work: usize,
) -> (Result<(), crate::world_command::Rejection>, usize) {
    use crate::map::road_edit::{preview_road_upgrade, road_edit_stamp, RoadUpgrade};
    use crate::world_command::PrepareBudget;

    let mut budget = PrepareBudget::for_preview(1_000_000);
    let expected = road_edit_stamp(&ctx.g, road, &mut budget).unwrap();
    let mut budget = PrepareBudget::for_preview(work);
    let start = *budget.road_work_remaining();
    let result = preview_road_upgrade(
        &ctx.g,
        road,
        expected,
        &RoadUpgrade::ReverseOneWay,
        &mut budget,
    )
    .map(|_| ());
    (result, start - *budget.road_work_remaining())
}

#[test]
fn pathpark_fu_local_reversal_keeps_company_routes() {
    use crate::world_command::Rejection;

    let mut ctx = TestCtx::new();
    ctx.g = crate::Simulation::new_authored_flat(1, 0).unwrap();
    let [reversible, ..] = local_loop(&ctx, vec3(75., 100., 0.), vec2(350., 265.));
    // One company beside each of the two roads that only the reversible road
    // connects in this direction.
    place_factory(&mut ctx, vec2(380., 230.));
    place_factory(&mut ctx, vec2(120., 230.));

    let before = ctx.g.hashes();
    assert_eq!(
        reverse_preview(&ctx, reversible, 1_000_000).0,
        Err(Rejection::BusyConflict)
    );
    assert_eq!(ctx.g.hashes(), before);
}

#[test]
fn pathpark_fu_local_reversal_allows_company_routes_with_a_bypass() {
    use crate::map::{MapProject, ProjectFilter, SmallRoadPreset};

    let mut ctx = TestCtx::new();
    ctx.g = crate::Simulation::new_authored_flat(1, 0).unwrap();
    let [reversible, ..] = local_loop(&ctx, vec3(75., 100., 0.), vec2(350., 265.));
    {
        // A second way from the loop's first corner to its second.
        let mut map = ctx.g.map_mut();
        let pat = SmallRoadPreset::LocalOneWay { curb_parking: true }.lane_pattern();
        let detour = MapProject::ground(vec3(250., 30., 0.));
        let [a, b] = [vec3(75., 100., 0.), vec3(425., 100., 0.)];
        let a = map.project(a, 0.0, ProjectFilter::INTER);
        let b = map.project(b, 0.0, ProjectFilter::INTER);
        map.make_connection(a, detour, None, &pat).unwrap();
        let detour = map.project(detour.pos, 0.0, ProjectFilter::ALL);
        map.make_connection(detour, b, None, &pat).unwrap();
    }
    place_factory(&mut ctx, vec2(380., 230.));
    place_factory(&mut ctx, vec2(120., 230.));

    assert_eq!(reverse_preview(&ctx, reversible, 1_000_000).0, Ok(()));
}

#[test]
fn pathpark_fu_unrelated_transit_lines_do_not_spend_the_edit_budget() {
    use crate::map::LaneKind;
    use crate::map_dynamic::Transit;
    use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};

    let build = |lines: bool| {
        let mut ctx = TestCtx::new();
        ctx.g = crate::Simulation::new_authored_flat(1, 0).unwrap();
        let [reversible, ..] = local_loop(&ctx, vec3(75., 100., 0.), vec2(350., 265.));
        if lines {
            // A second loop with no connection to the edited one.
            let others = local_loop(&ctx, vec3(75., 500., 0.), vec2(350., 265.));
            let stops: Vec<_> = {
                let map = ctx.g.map();
                others
                    .iter()
                    .flat_map(|&road| {
                        let lane = map
                            .get(road)
                            .unwrap()
                            .lanes_iter()
                            .find_map(|(id, kind)| {
                                (kind == LaneKind::Driving).then(|| map.get(id).unwrap())
                            })
                            .unwrap();
                        [0.2, 0.4, 0.6, 0.8].map(|fraction| {
                            let (pos, dir) =
                                lane.points.point_dir_along(lane.points.length() * fraction);
                            WorldCommand::TransitAddStop { pos, dir: dir.xy() }
                        })
                    })
                    .collect()
            };
            ctx.g.apply_commands(&stops);
            assert_eq!(ctx.g.read::<CommandOutcomes>().accepted.len(), stops.len());
            let ids: Vec<_> = ctx.g.read::<Transit>().stops.keys().collect();
            let mut creates = vec![];
            for (i, &a) in ids.iter().enumerate() {
                for &b in &ids[i + 1..] {
                    creates.push(WorldCommand::TransitCreateLine { stops: vec![a, b] });
                }
            }
            ctx.g.apply_commands(&creates);
            assert_eq!(
                ctx.g.read::<CommandOutcomes>().accepted.len(),
                creates.len()
            );
        }
        (ctx, reversible)
    };
    let (ctx, road) = build(false);
    let (result, baseline) = reverse_preview(&ctx, road, 1_000_000);
    assert_eq!(result, Ok(()));
    let (ctx, road) = build(true);
    // Collecting the 240 unrelated legs and telling them apart from the edit
    // takes a few units each; searching them one by one costs over ten times
    // this headroom.
    let (result, spent) = reverse_preview(&ctx, road, baseline + 2_500);
    assert_ne!(result, Err(Rejection::RoadWorkLimit), "spent {spent}");
    assert_eq!(result, Ok(()));
}

/// The work a road edit command may spend.
const EDIT_WORK: usize = crate::map::MAX_WATER_BATCH_WORK;

/// A two-way street grid of `n` x `n` junctions 100 m apart from (100, 100),
/// crossed in its first block by a one-way local road, with or without curb
/// parking. Returns that road.
fn grid_city(ctx: &TestCtx, n: usize, curb_parking: bool) -> crate::map::RoadID {
    use crate::map::{LanePatternBuilder, ProjectFilter, SmallRoadPreset};

    let at = |x: usize, y: usize| vec3(100. + 100. * x as f32, 100. + 100. * y as f32, 0.);
    let mut map = ctx.g.map_mut();
    let streets = LanePatternBuilder::default().build();
    let mut link = |from: geom::Vec3, to: geom::Vec3, pattern: &crate::map::LanePattern| {
        let from = map.project(from, 0.0, ProjectFilter::INTER);
        let to = map.project(to, 0.0, ProjectFilter::INTER);
        map.make_connection(from, to, None, pattern).unwrap().1
    };
    for y in 0..n {
        for x in 0..n {
            if x + 1 < n {
                link(at(x, y), at(x + 1, y), &streets);
            }
            if y + 1 < n {
                link(at(x, y), at(x, y + 1), &streets);
            }
        }
    }
    let pattern = SmallRoadPreset::LocalOneWay { curb_parking }.lane_pattern();
    link(at(1, 1), at(2, 2), &pattern)
}

/// INFILL-1 (H3): on a realistic grid_city fixture, the journal-driven incremental refresh must
/// converge to exactly the block graph a full rebuild produces after a road deletion. This is the
/// grid_city half of the task-1 "incremental == rebuild" comparison; the zones2 half lives in the
/// zones2 acceptance suite, which is gated on the staged LFS prototypes (see notes).
#[test]
fn grid_city_block_index_incremental_matches_rebuild() {
    use crate::map::blocks::BlockIndex;
    use crate::map::RoadID;
    use std::collections::BTreeSet;

    let ctx = TestCtx::new();
    let road = grid_city(&ctx, 8, true);
    let mut index = {
        let m = ctx.g.map();
        BlockIndex::rebuild(&m)
    };
    assert!(index.len() > 1, "the grid composes several blocks");

    // Remove one street incrementally, then compare against a full rebuild.
    let touched: BTreeSet<RoadID> = [road].into_iter().collect();
    ctx.g.map_mut().remove_road(road);
    {
        let m = ctx.g.map();
        index.refresh(&m, &touched);
    }
    {
        let m = ctx.g.map();
        assert_eq!(index, BlockIndex::rebuild(&m));
    }
}

/// Sites for 20 m buildings on both sides of the grid's east-west streets,
/// away from the one-way road across the first block.
fn grid_building_sites(n: usize) -> Vec<geom::Vec2> {
    let chord = geom::Segment::new(vec2(200., 200.), vec2(300., 300.));
    let mut sites = Vec::new();
    for y in 0..n {
        for x in 0..n - 1 {
            for along in [15., 38., 62., 85.] {
                for side in [-30., 30.] {
                    let site = vec2(
                        100. + 100. * x as f32 + along,
                        100. + 100. * y as f32 + side,
                    );
                    if chord.project(site).distance(site) > 110. {
                        sites.push(site);
                    }
                }
            }
        }
    }
    sites
}

/// Two one-way dead ends at the ends of the grid's diagonal road: one that
/// only leads into its first junction and one that only leaves its second.
/// Neither lies on any cycle, though the road's turns reach them.
fn add_dead_end_spurs(ctx: &TestCtx) {
    use crate::map::{LaneKind, MapProject, ProjectFilter, SmallRoadPreset};

    let mut map = ctx.g.map_mut();
    let pattern = SmallRoadPreset::LocalOneWay {
        curb_parking: false,
    }
    .lane_pattern();
    let first = map.project(vec3(200., 200., 0.), 0.0, ProjectFilter::INTER);
    let into = map
        .make_connection(
            MapProject::ground(vec3(140., 140., 0.)),
            first,
            None,
            &pattern,
        )
        .unwrap()
        .1;
    let second = map.project(vec3(300., 300., 0.), 0.0, ProjectFilter::INTER);
    let out = map
        .make_connection(
            second,
            MapProject::ground(vec3(360., 360., 0.)),
            None,
            &pattern,
        )
        .unwrap()
        .1;
    for spur in [into, out] {
        let lane = map
            .get(spur)
            .unwrap()
            .lanes_iter()
            .find_map(|(id, kind)| (kind == LaneKind::Driving).then_some(id))
            .unwrap();
        assert_eq!(map.driving_component(lane), None, "{spur:?} is on a cycle");
    }
}

fn grid_city_with_companies(companies: usize, spurs: bool) -> (TestCtx, crate::map::RoadID) {
    let mut ctx = TestCtx::new();
    ctx.g = crate::Simulation::new_authored_flat(2, 0).unwrap();
    ctx.g.write::<crate::economy::Government>().money = prototypes::Money::new_bucks(1_000_000_000);
    let reversible = grid_city(&ctx, 8, true);
    if spurs {
        add_dead_end_spurs(&ctx);
    }
    let mut placed = 0;
    for site in grid_building_sites(8) {
        if placed == companies {
            break;
        }
        placed += usize::from(try_place_factory(&mut ctx, site).is_some());
    }
    assert_eq!(placed, companies);
    (ctx, reversible)
}

#[test]
fn pathpark_fu_reversal_in_a_connected_city_is_not_charged_per_company() {
    let (ctx, road) = grid_city_with_companies(0, false);
    let (result, baseline) = reverse_preview(&ctx, road, EDIT_WORK);
    assert_eq!(result, Ok(()), "spent {baseline}");
    // The city stays connected without the road, so no company route is cut
    // and no company needs a search of its own.
    let (ctx, road) = grid_city_with_companies(220, false);
    let (result, spent) = reverse_preview(&ctx, road, EDIT_WORK);
    assert_eq!(
        result,
        Ok(()),
        "spent {spent} against {baseline} with no companies"
    );
    assert!(
        spent <= baseline + 5_000,
        "spent {spent} against {baseline}"
    );
}

#[test]
fn pathpark_fu_company_beside_the_reversed_road_keeps_its_access() {
    let mut ctx = TestCtx::new();
    ctx.g = crate::Simulation::new_authored_flat(2, 0).unwrap();
    // The one-way road has no curb bays, so the company beside it parks its
    // trucks on a grid street and the reversal takes nothing from it, though
    // the road is the one nearest its door.
    let road = grid_city(&ctx, 8, false);
    place_factory(&mut ctx, vec2(267., 233.));
    place_factory(&mut ctx, vec2(675., 625.));
    assert_eq!(
        road_near(&ctx, vec2(267., 233.)),
        Some(road),
        "the road must be the one nearest the door"
    );
    assert_eq!(reverse_preview(&ctx, road, EDIT_WORK).0, Ok(()));
}

/// The grid city, and when `lines` a short transit line between every two of
/// twelve stops on streets far from the edited road: all inside one connected
/// grid.
fn grid_city_with_lines(lines: bool, spurs: bool) -> (TestCtx, crate::map::RoadID) {
    use crate::map::LaneKind;
    use crate::map_dynamic::Transit;
    use crate::world_command::{CommandOutcomes, WorldCommand};

    let mut ctx = TestCtx::new();
    ctx.g = crate::Simulation::new_authored_flat(2, 0).unwrap();
    let reversible = grid_city(&ctx, 8, true);
    if spurs {
        add_dead_end_spurs(&ctx);
    }
    if lines {
        let stops: Vec<_> = {
            let map = ctx.g.map();
            (4..8)
                .flat_map(|y| (0..3).map(move |x| (x, y)))
                .map(|(x, y)| {
                    let from = vec2(100. + 100. * x as f32, 100. + 100. * y as f32);
                    let road = road_near(&ctx, from + vec2(50., 0.)).unwrap();
                    let lane = map
                        .get(road)
                        .unwrap()
                        .lanes_iter()
                        .find_map(|(id, kind)| {
                            (kind == LaneKind::Driving).then(|| map.get(id).unwrap())
                        })
                        .unwrap();
                    let (pos, dir) = lane.points.point_dir_along(lane.points.length() * 0.5);
                    WorldCommand::TransitAddStop { pos, dir: dir.xy() }
                })
                .collect()
        };
        ctx.g.apply_commands(&stops);
        assert_eq!(ctx.g.read::<CommandOutcomes>().accepted.len(), stops.len());
        let ids: Vec<_> = ctx.g.read::<Transit>().stops.keys().collect();
        let mut creates = vec![];
        for (i, &a) in ids.iter().enumerate() {
            for &b in &ids[i + 1..] {
                creates.push(WorldCommand::TransitCreateLine { stops: vec![a, b] });
            }
        }
        ctx.g.apply_commands(&creates);
        assert_eq!(
            ctx.g.read::<CommandOutcomes>().accepted.len(),
            creates.len()
        );
    }
    (ctx, reversible)
}

#[test]
fn pathpark_fu_unaffected_transit_lines_in_a_connected_network_do_not_spend_the_edit_budget() {
    let (ctx, road) = grid_city_with_lines(false, false);
    let (result, baseline) = reverse_preview(&ctx, road, EDIT_WORK);
    assert_eq!(result, Ok(()), "spent {baseline}");
    let (ctx, road) = grid_city_with_lines(true, false);
    let (result, spent) = reverse_preview(&ctx, road, EDIT_WORK);
    assert_eq!(
        result,
        Ok(()),
        "spent {spent} against {baseline} with no lines"
    );
    assert!(
        spent <= baseline + 5_000,
        "spent {spent} against {baseline}"
    );
}

#[test]
fn pathpark_fu_dead_end_spurs_do_not_make_unaffected_lines_spend_the_edit_budget() {
    let (ctx, road) = grid_city_with_lines(false, true);
    let (result, baseline) = reverse_preview(&ctx, road, EDIT_WORK);
    assert_eq!(result, Ok(()), "spent {baseline}");
    let (ctx, road) = grid_city_with_lines(true, true);
    let (result, spent) = reverse_preview(&ctx, road, EDIT_WORK);
    assert_eq!(
        result,
        Ok(()),
        "spent {spent} against {baseline} with no lines"
    );
    // The spurs sit on the road's junctions, but no line runs through them: the
    // 66 legs on streets far away keep their routes and cost nothing here.
    assert!(
        spent <= baseline + 5_000,
        "spent {spent} against {baseline}"
    );
}

#[test]
fn pathpark_fu_dead_end_spurs_do_not_make_unaffected_companies_spend_the_edit_budget() {
    let (ctx, road) = grid_city_with_companies(0, true);
    let (result, baseline) = reverse_preview(&ctx, road, EDIT_WORK);
    assert_eq!(result, Ok(()), "spent {baseline}");
    let (ctx, road) = grid_city_with_companies(60, true);
    let (result, spent) = reverse_preview(&ctx, road, EDIT_WORK);
    assert_eq!(
        result,
        Ok(()),
        "spent {spent} against {baseline} with no companies"
    );
    assert!(
        spent <= baseline + 5_000,
        "spent {spent} against {baseline}"
    );
}

#[test]
fn pathpark_fu_company_on_the_reversed_road_keeps_access_through_its_replacement_lane() {
    let mut ctx = TestCtx::new();
    ctx.g = crate::Simulation::new_authored_flat(2, 0).unwrap();
    // This time the one-way road has curb bays: the depot beside it parks its
    // trucks there, on the very lane the reversal replaces, and the bays are
    // free. The reversed road's new lane serves it as the old one did, because
    // the grid around it stays connected both ways.
    let road = grid_city(&ctx, 8, true);
    place_depot(&mut ctx, vec2(267., 233.), vec2(1.0, 0.0));
    place_depot(&mut ctx, vec2(675., 625.), vec2(1.0, 0.0));
    assert_eq!(
        road_near(&ctx, vec2(267., 233.)),
        Some(road),
        "the road must be the one nearest the door"
    );
    assert_eq!(reverse_preview(&ctx, road, EDIT_WORK).0, Ok(()));
}

#[test]
fn pathpark_fu_depot_on_the_reversed_road_has_no_route_to_protect_in_another_network() {
    let mut ctx = TestCtx::new();
    ctx.g = crate::Simulation::new_authored_flat(2, 0).unwrap();
    let [reversible, ..] = local_loop(&ctx, vec3(75., 100., 0.), vec2(350., 265.));
    // The only company on the loop is beside the reversible road; the other
    // one is on a separate loop its trucks cannot reach, so the reversal
    // cuts no route between depots.
    place_depot(&mut ctx, vec2(250., 140.), vec2(1.0, 0.0));
    local_loop(&ctx, vec3(75., 600., 0.), vec2(350., 265.));
    place_depot(&mut ctx, vec2(250., 640.), vec2(1.0, 0.0));
    assert_eq!(
        road_near(&ctx, vec2(250., 140.)),
        Some(reversible),
        "the road must be the one nearest the door"
    );
    assert_eq!(reverse_preview(&ctx, reversible, EDIT_WORK).0, Ok(()));
}

#[test]
fn pathpark_fu_reversal_that_strands_a_company_on_the_road_is_still_denied() {
    use crate::world_command::Rejection;

    let mut ctx = TestCtx::new();
    ctx.g = crate::Simulation::new_authored_flat(2, 0).unwrap();
    let [reversible, ..] = local_loop(&ctx, vec3(75., 100., 0.), vec2(350., 265.));
    // One company beside the reversible road and one across the loop from
    // it: once the road runs the other way the loop no longer closes, and
    // trucks on one cannot reach the other.
    place_depot(&mut ctx, vec2(250., 140.), vec2(1.0, 0.0));
    place_depot(&mut ctx, vec2(250., 325.), vec2(1.0, 0.0));
    let before = ctx.g.hashes();
    assert_eq!(
        reverse_preview(&ctx, reversible, EDIT_WORK).0,
        Err(Rejection::BusyConflict)
    );
    assert_eq!(ctx.g.hashes(), before);
}

#[test]
fn pathpark_fu_local_reversal_preview_fits_the_gui_budget() {
    // `PREVIEW_WORK` in `native_app/src/gui/traffic_repair.rs`.
    const GUI_PREVIEW_WORK: usize = 65_536;

    let mut ctx = TestCtx::new();
    ctx.g = crate::Simulation::new_authored_flat(2, 0).unwrap();
    // The diagonal road joins two four-way streets: a realistic junction at
    // each end, with no service to protect.
    let road = grid_city(&ctx, 8, true);
    let (result, spent) = reverse_preview(&ctx, road, GUI_PREVIEW_WORK);
    assert_eq!(result, Ok(()), "spent {spent} of {GUI_PREVIEW_WORK}");
}

#[test]
fn pathpark_fu_edit_preview_work_does_not_depend_on_a_warm_driving_index() {
    // The map-wide component index is derived state that loading or an edit
    // discards and the next route request rebuilds. A preview's accounting
    // must not depend on whether it is warm, or a replay resumed from a save
    // could accept or reject an edit the uninterrupted run did not.
    let (ctx, road) = grid_city_with_companies(12, false);
    ctx.g.map_mut().driving_graph_changed();
    let (cold, cold_spent) = reverse_preview(&ctx, road, EDIT_WORK);
    assert_eq!(cold, Ok(()), "spent {cold_spent}");
    let lane = ctx
        .g
        .map()
        .get(road)
        .unwrap()
        .lanes_iter()
        .find_map(|(id, kind)| (kind == crate::map::LaneKind::Driving).then_some(id))
        .unwrap();
    assert!(ctx.g.map().driving_component(lane).is_some());
    let (warm, warm_spent) = reverse_preview(&ctx, road, EDIT_WORK);
    assert_eq!(cold, warm);
    assert_eq!(cold_spent, warm_spent);
}

#[test]
fn pathpark_fu_local_reversal_keeps_routes_to_a_freight_terminal() {
    use crate::world_command::Rejection;

    let mut ctx = TestCtx::new();
    ctx.g = crate::Simulation::new_authored_flat(1, 0).unwrap();
    let [reversible, ..] = local_loop(&ctx, vec3(75., 100., 0.), vec2(350., 265.));
    // A company beside one road and the terminal beside the road that
    // follows only the reversible one in this direction.
    place_factory(&mut ctx, vec2(380., 230.));
    place_freight_terminal(&mut ctx, vec2(120., 230.));
    let before = ctx.g.hashes();
    assert_eq!(
        reverse_preview(&ctx, reversible, 1_000_000).0,
        Err(Rejection::BusyConflict)
    );
    assert_eq!(ctx.g.hashes(), before);
}

#[test]
fn pathpark_fu_unrelated_companies_do_not_spend_a_real_cut_check() {
    use crate::world_command::Rejection;

    let build = |others: usize| {
        let mut ctx = TestCtx::new();
        ctx.g = crate::Simulation::new_authored_flat(2, 0).unwrap();
        let [reversible, ..] = local_loop(&ctx, vec3(75., 100., 0.), vec2(350., 265.));
        place_factory(&mut ctx, vec2(380., 230.));
        place_factory(&mut ctx, vec2(120., 230.));
        // A separate loop of streets with many companies of its own.
        local_loop(&ctx, vec3(75., 600., 0.), vec2(350., 265.));
        let mut placed = 0;
        for i in 0..others * 3 {
            let at = vec2(130. + 40. * (i % 8) as f32, 580. + 100. * (i / 8) as f32);
            placed += usize::from(try_place_factory(&mut ctx, at).is_some());
        }
        assert!(placed >= others, "placed {placed}");
        (ctx, reversible)
    };
    let (ctx, road) = build(0);
    let (result, baseline) = reverse_preview(&ctx, road, EDIT_WORK);
    assert_eq!(result, Err(Rejection::BusyConflict), "spent {baseline}");
    let (ctx, road) = build(30);
    let (result, spent) = reverse_preview(&ctx, road, EDIT_WORK);
    assert_eq!(
        result,
        Err(Rejection::BusyConflict),
        "spent {spent} against {baseline} without the unrelated companies"
    );
    assert!(
        spent <= baseline + 5_000,
        "spent {spent} against {baseline}"
    );
}

fn surface_lot_draft(
    map: &crate::map::Map,
    cursor: geom::Vec3,
    width_blocks: u8,
) -> crate::map::building_parking::SurfaceLotDraft {
    use crate::map::building_parking::{
        parking_entrance_near, LotFrame, LotMouth, MouthUse, SurfaceLotDraft,
    };

    let at = parking_entrance_near(map, cursor).unwrap();
    SurfaceLotDraft {
        frame: LotFrame::Curb(at),
        width_blocks,
        mouths: [
            Some(LotMouth {
                at,
                mode: MouthUse::Both,
            }),
            None,
        ],
        foot_gate: None,
    }
}

/// Parallel streets with a surface lot on every frontage slot of both curbs,
/// row by row, until `target` lots stand. Returns how many were placed.
fn fill_surface_lot_city(ctx: &mut TestCtx, target: usize) -> usize {
    use crate::economy::Government;
    use crate::world_command::{CommandOutcomes, WorldCommand};

    const FIRST_ROW: f32 = 100.0;
    const ROW_PITCH: f32 = 60.0;
    const SLOT_PITCH: f32 = 22.0;
    const LEFT: f32 = 75.0;
    const RIGHT: f32 = 1900.0;
    ctx.g.write::<Government>().money = prototypes::Money::new_bucks(1_000_000_000);
    // A 2 km street holds about 80 lots on each curb.
    let rows = target / 150 + 2;
    for row in 0..rows {
        let y = FIRST_ROW + ROW_PITCH * row as f32;
        ctx.build_roads(&[vec3(LEFT, y, 0.), vec3(RIGHT, y, 0.)]);
    }
    let mut placed = 0;
    for row in 0..rows {
        let y = FIRST_ROW + ROW_PITCH * row as f32;
        for curb in [15.0, -15.0] {
            let mut x = LEFT + 15.0;
            while x < RIGHT - 20.0 && placed < target {
                let cursor = vec3(x, y + curb, 0.);
                x += SLOT_PITCH;
                if crate::map::building_parking::parking_entrance_near(&ctx.g.map(), cursor)
                    .is_none()
                {
                    continue;
                }
                let draft = surface_lot_draft(&ctx.g.map(), cursor, 2);
                let Ok((quote, _)) = ctx.g.quote_surface_lot(draft) else {
                    continue;
                };
                ctx.g
                    .apply_commands([&WorldCommand::MapPlaceParkingLot { draft, quote }]);
                if ctx
                    .g
                    .read::<CommandOutcomes>()
                    .parking_lot(0)
                    .is_some_and(|lot| lot.is_ok())
                {
                    placed += 1;
                }
            }
        }
    }
    placed
}

#[test]
fn pathpark_fu_thousands_of_surface_lots_place_and_reload() {
    use crate::map::MAX_WATER_BATCH_WORK;
    use common::saveload::{Bincode, Encoder};

    // More lots than the old 256-lot cap, and more reload work than the old
    // fixed 16-batch load pool, in a city sized for 100k+ residents.
    const LOTS: usize = 4_000;
    let mut ctx = TestCtx::new();
    ctx.g = crate::Simulation::new_authored_flat(4, 0).unwrap();
    assert_eq!(fill_surface_lot_city(&mut ctx, LOTS), LOTS);
    assert_eq!(ctx.g.map().surface_lot_count, LOTS);

    let saved = Bincode::encode(&ctx.g).unwrap();
    let loaded: crate::Simulation = Bincode::decode(&saved)
        .unwrap_or_else(|error| panic!("a city of {LOTS} lots must reload: {error}"));
    assert_eq!(loaded.map().surface_lot_count, LOTS);
    assert_eq!(loaded.hashes(), ctx.g.hashes());

    let reload = surface_load_work(&mut ctx.g, usize::MAX / 2).unwrap();
    assert!(
        reload > 16 * MAX_WATER_BATCH_WORK,
        "the fixture must outgrow the old fixed pool, reload work {reload}"
    );
}

#[test]
fn pathpark_fu_surface_lot_placement_has_no_count_cap_but_keeps_its_work_limit() {
    use crate::map::building_parking::MAX_SURFACE_LOT_WORK;
    use crate::world_command::Rejection;

    let ctx = TestCtx::new();
    ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
    let draft = surface_lot_draft(&ctx.g.map(), vec3(245., 115., 0.), 3);

    let mut allowance = crate::map::MAX_WATER_BATCH_WORK;
    assert!(ctx
        .g
        .map()
        .prepare_surface_lot(draft, &mut allowance)
        .is_ok());
    assert!(crate::map::MAX_WATER_BATCH_WORK - allowance <= MAX_SURFACE_LOT_WORK);
    // However many lots the city already holds, another one can be placed.
    ctx.g.map_mut().surface_lot_count = 1_000_000;
    assert!(ctx.g.quote_surface_lot(draft).is_ok());
    // A lot that runs out of its work is still rejected.
    let mut short = 100;
    assert_eq!(
        ctx.g.map().prepare_surface_lot(draft, &mut short).err(),
        Some(Rejection::WaterWorkLimit)
    );
}

/// Runs the loader's surface lot phases against a pool of `pool` work and
/// returns the work they spent.
fn surface_load_work(sim: &mut crate::Simulation, pool: usize) -> Result<usize, &'static str> {
    use crate::map_dynamic::ParkingManagement;
    use crate::transportation::{DrivewayTraffic, TransportGrid};

    let mut work = pool;
    sim.read::<DrivewayTraffic>()
        .properties
        .restore_surface_footprints(&mut sim.map_mut(), &mut work)?;
    sim.write::<DrivewayTraffic>()
        .properties
        .restore(
            &sim.map(),
            sim.world(),
            &sim.read::<TransportGrid>(),
            &mut sim.write::<ParkingManagement>(),
            &mut work,
        )
        .map_err(|_| "surface lot restore failed")?;
    sim.read::<DrivewayTraffic>()
        .properties
        .restore_surface_geometry(&mut sim.map_mut(), &mut work)?;
    Ok(pool - work)
}

#[test]
fn pathpark_fu_surface_load_pool_scales_with_the_lots_in_the_city() {
    use crate::map::building_parking::SURFACE_LOT_LOAD_WORK;
    use crate::transportation::DrivewayTraffic;
    use crate::world_command::{CommandOutcomes, WorldCommand};

    let mut ctx = TestCtx::new();
    ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
    let mut placed = 0;
    for x in [130., 200., 270., 340., 410.] {
        let draft = surface_lot_draft(&ctx.g.map(), vec3(x, 115., 0.), 2);
        let Ok((quote, _)) = ctx.g.quote_surface_lot(draft) else {
            continue;
        };
        ctx.g
            .apply_commands([&WorldCommand::MapPlaceParkingLot { draft, quote }]);
        if ctx
            .g
            .read::<CommandOutcomes>()
            .parking_lot(0)
            .is_some_and(|lot| lot.is_ok())
        {
            placed += 1;
        }
    }
    assert!(placed >= 3, "placed {placed}");
    let pool = ctx
        .g
        .read::<DrivewayTraffic>()
        .properties
        .load_work_pool(&ctx.g.map());
    assert!(pool >= placed * SURFACE_LOT_LOAD_WORK, "pool {pool}");
    // Each lot reloads for a fraction of its allowance, and the pool is a
    // true limit: one unit short of the reload work is not enough.
    let reload = surface_load_work(&mut ctx.g, pool).unwrap();
    assert!(reload * 4 <= pool, "reload {reload}");
    assert_eq!(
        surface_load_work(&mut ctx.g, reload - 1),
        Err("surface parking load work limit exceeded")
    );
}

#[test]
fn pathpark_fu_surface_lot_reload_has_headroom_for_crowding_added_after_placement() {
    use crate::map::building_parking::SURFACE_LOT_LOAD_WORK;
    use common::saveload::{Bincode, Encoder};

    let mut ctx = TestCtx::new();
    ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
    for x in [200., 270., 340.] {
        let draft = surface_lot_draft(&ctx.g.map(), vec3(x, 115., 0.), 2);
        let (quote, _) = ctx.g.quote_surface_lot(draft).unwrap();
        ctx.g
            .apply_commands([&crate::world_command::WorldCommand::MapPlaceParkingLot {
                draft,
                quote,
            }]);
    }
    let lots = ctx.g.map().surface_lot_count;
    assert_eq!(lots, 3);
    let before = surface_load_work(&mut ctx.g, usize::MAX / 2).unwrap();
    // Development added beside the lots after they were placed: every
    // object near a lot raises the cell memberships its reload must charge.
    for i in 0..400 {
        let at = vec3(190. + 3. * (i % 20) as f32, 135. + 3. * (i / 20) as f32, 0.);
        ctx.g.map_mut().add_intersection(at);
    }
    let after = surface_load_work(&mut ctx.g, usize::MAX / 2).unwrap();
    assert!(after > before, "crowding must raise reload work");
    // The raised work still fits what the load allows these lots, and the
    // save reloads.
    assert!(
        after <= lots * SURFACE_LOT_LOAD_WORK,
        "{before} -> {after} against {}",
        lots * SURFACE_LOT_LOAD_WORK
    );
    let saved = Bincode::encode(&ctx.g).unwrap();
    let loaded: Result<crate::Simulation, _> = Bincode::decode(&saved);
    assert!(loaded.is_ok(), "{:?}", loaded.err());
}

/// Three surface lots along a street, and the number placed.
fn three_lots_city() -> (TestCtx, usize) {
    use crate::world_command::WorldCommand;

    let mut ctx = TestCtx::new();
    ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
    for x in [200., 270., 340.] {
        let draft = surface_lot_draft(&ctx.g.map(), vec3(x, 115., 0.), 2);
        let (quote, _) = ctx.g.quote_surface_lot(draft).unwrap();
        ctx.g
            .apply_commands([&WorldCommand::MapPlaceParkingLot { draft, quote }]);
    }
    let lots = ctx.g.map().surface_lot_count;
    assert_eq!(lots, 3);
    (ctx, lots)
}

/// Development added beside the lots after they were placed: `count` more
/// objects in the patch the lots' aprons and neighbours reach.
fn crowd_beside_the_lots(ctx: &TestCtx, count: usize) {
    for i in 0..count {
        let at = vec3(
            190. + 3. * (i % 20) as f32,
            135. + 3. * (i / 20 % 20) as f32,
            0.,
        );
        ctx.g.map_mut().add_intersection(at);
    }
}

#[test]
fn pathpark_fu_load_pool_grows_with_the_crowding_around_its_lots() {
    use crate::transportation::DrivewayTraffic;

    let (mut ctx, _) = three_lots_city();
    let pool_of = |ctx: &TestCtx| {
        ctx.g
            .read::<DrivewayTraffic>()
            .properties
            .load_work_pool(&ctx.g.map())
    };
    let mut pool = pool_of(&ctx);
    let mut reload = surface_load_work(&mut ctx.g, usize::MAX / 2).unwrap();
    assert!(reload <= pool, "reload {reload} against pool {pool}");
    for crowd in [400, 1_600, 6_400] {
        crowd_beside_the_lots(&ctx, crowd);
        let (crowded_pool, crowded_reload) = (
            pool_of(&ctx),
            surface_load_work(&mut ctx.g, usize::MAX / 2).unwrap(),
        );
        // The rebuild costs more, and the pool rises with it by at least as
        // much: what the neighbourhood adds is never left out of the pool.
        assert!(crowded_reload > reload, "{reload} -> {crowded_reload}");
        assert!(
            crowded_pool - pool >= crowded_reload - reload,
            "pool {pool} -> {crowded_pool} for reload {reload} -> {crowded_reload}"
        );
        assert!(crowded_reload <= crowded_pool);
        (pool, reload) = (crowded_pool, crowded_reload);
    }
}

#[test]
fn pathpark_fu_surface_lot_reload_survives_crowding_beyond_its_placement_allowance() {
    use crate::map::building_parking::SURFACE_LOT_LOAD_WORK;
    use common::saveload::{Bincode, Encoder};

    let (mut ctx, lots) = three_lots_city();
    // Crowd the lots until their reload costs more than a load once allowed
    // them all together.
    let old_allowance = lots * SURFACE_LOT_LOAD_WORK;
    let mut crowded = 0;
    let mut reload = surface_load_work(&mut ctx.g, usize::MAX / 2).unwrap();
    while reload <= old_allowance {
        assert!(crowded < 400_000, "reload {reload} after {crowded} objects");
        crowd_beside_the_lots(&ctx, 8_000);
        crowded += 8_000;
        reload = surface_load_work(&mut ctx.g, usize::MAX / 2).unwrap();
    }
    // The save a player could have made at any point loads, through the
    // production path.
    let saved = Bincode::encode(&ctx.g).unwrap();
    let loaded: Result<crate::Simulation, _> = Bincode::decode(&saved);
    assert!(
        loaded.is_ok(),
        "reload {reload} after {crowded} objects: {:?}",
        loaded.err()
    );
}
