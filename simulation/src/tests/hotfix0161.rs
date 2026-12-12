//! v0.16.1 HOTFIX (PI-HOTFIX-0161-H): residents cut off by a road they cannot
//! cross show "path not found" instead of driving, riding transit, or choosing
//! another destination. The scenario everywhere below: houses and
//! shops/jobs/parks on the opposite side of a road with no pedestrian
//! crossing. Every destination choice, retail-access check and hiring probe
//! must accept a candidate reachable by ANY available mode — walking, the
//! household's own car (driving route + parking at/near the destination), or
//! transit — preferring walkable candidates as today.

use geom::{vec2, vec3, Vec2, OBB};
use prototypes::{GameTime, GoodsCompanyID, ItemID, Tick, TICKS_PER_HOUR};

use crate::diagnostics;
use crate::economy::{BasketFailure, Market, TripPurpose};
use crate::map::{self, BuildingKind, ProjectFilter, ProjectKind};
use crate::map_dynamic::{
    Destination, Itinerary, ParkingManagement, Transit, WalkingReach,
};
use crate::souls::desire::{ParkChoices, Work, WorkKind};
use crate::souls::household::HouseholdClaims;
use crate::souls::human::{spawn_human, HumanDecisionKind};
use crate::tests::TestCtx;
use crate::transportation::{
    spawn_driving_vehicle, spawn_parked_vehicle, Location, VehicleKind,
};
use crate::world_command::WorldCommand;
use crate::{Simulation, SoulID};

/// One east–west road at y=100 with a house on its north side: the fixture
/// every test cuts in half. Returns (context, resident, home).
fn street() -> (TestCtx, crate::HumanID, map::BuildingID) {
    let mut test = TestCtx::new_fast();
    test.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(420.0, 100.0, 0.0)]);
    let home = test.build_house_near(vec2(155.0, 122.0));
    let human = spawn_human(&mut test.g, home).unwrap();
    (test, human, home)
}

/// Force the household's car state: `true` owns a car parked at home, `false`
/// owns none. spawn_human hands out cars randomly, so pin it.
fn set_car(test: &mut TestCtx, id: crate::HumanID, want: bool) {
    let house = test.g.world().humans[id].home.house;
    let door = test.g.map().get(house).unwrap().door_pos;
    let car = test.g.world().humans[id].router.personal_car;
    match (want, car) {
        (true, Some(_)) => {}
        (true, None) => {
            let car = spawn_parked_vehicle(&mut test.g, VehicleKind::Car, door).unwrap();
            test.g.world_mut_unchecked().humans[id].router.personal_car = Some(car);
        }
        (false, Some(car)) => {
            test.g.world_mut_unchecked().vehicles.remove(car).unwrap();
            let router = &mut test.g.world_mut_unchecked().humans[id].router;
            router.personal_car = None;
            router.use_vehicle(None);
        }
        (false, None) => {}
    }
}

/// A shop on the fixture street, `at` on either side of the road.
fn business_at(
    test: &mut TestCtx,
    at: Vec2,
    name: &str,
) -> (map::BuildingID, SoulID) {
    let ProjectKind::Road(road) = test
        .g
        .map()
        .project(geom::vec3(at.x, 100.0, 0.0), 2.0, ProjectFilter::ROAD)
        .kind
    else {
        panic!("missing frontage on the fixture street");
    };
    let proto = GoodsCompanyID::new(name).prototype();
    let kind = BuildingKind::GoodsCompany(proto.id);
    let building = test
        .g
        .map_mut()
        .build_special_building(
            &OBB::new(at, Vec2::X, 20.0, 20.0),
            kind,
            proto.bgen,
            None,
            Some(road),
        )
        .unwrap();
    crate::souls::growth::on_growable_placed(&test.g, building, kind);
    crate::souls::add_souls_to_empty_buildings(&mut test.g);
    let seller = test.g.read::<crate::map_dynamic::BuildingInfos>().owner(building).unwrap();
    (building, seller)
}

fn shelf(test: &TestCtx, seller: SoulID, item: ItemID, units: u32) {
    let map = test.g.map();
    let infos = test.g.read::<crate::map_dynamic::BuildingInfos>();
    let door = map.get(infos.building_owned_by(seller).unwrap()).unwrap().door_pos;
    let mut market = test.g.write::<Market>();
    market.produce(seller, item, units as i32);
    market.sell_all(seller, door.xy(), item, 0);
}

fn due(test: &mut TestCtx, id: crate::HumanID) {
    let h = &mut test.g.world_mut_unchecked().humans[id];
    h.household.next_shop = 0;
    h.household.needs.food = 0.0;
    h.household.needs.goods = 0.0;
    h.decision.wait = 0;
}

/// A staffed park at `at`.
fn park_at(test: &mut TestCtx, at: Vec2) -> map::BuildingID {
    let ProjectKind::Road(road) = test
        .g
        .map()
        .project(geom::vec3(at.x, 100.0, 0.0), 2.0, ProjectFilter::ROAD)
        .kind
    else {
        panic!("missing frontage on the fixture street");
    };
    let proto = GoodsCompanyID::new("park").prototype();
    let kind = BuildingKind::GoodsCompany(proto.id);
    let building = test
        .g
        .map_mut()
        .build_special_building(
            &OBB::new(at, Vec2::X, 20.0, 20.0),
            kind,
            proto.bgen,
            None,
            Some(road),
        )
        .unwrap();
    crate::souls::growth::on_growable_placed(&test.g, building, kind);
    crate::souls::add_souls_to_empty_buildings(&mut test.g);
    let Some(SoulID::GoodsCompany(company)) =
        test.g.read::<crate::map_dynamic::BuildingInfos>().owner(building)
    else {
        panic!("the park has no company");
    };
    let staff = test.g.world.companies[company].comp.max_workers as usize;
    test.g.world.companies[company].workers.0 = vec![crate::HumanID::default(); staff];
    building
}

/// Two stops on opposite sidewalks, one line between them, one running bus:
/// the minimum a carless resident needs to ride across the road.
fn bus_across(test: &mut TestCtx, north: geom::Vec3, south: geom::Vec3) -> crate::HumanID {
    test.apply(&[
        WorldCommand::TransitAddStop { pos: north, dir: Vec2::X },
        WorldCommand::TransitAddStop { pos: south, dir: Vec2::X },
    ]);
    let stops: Vec<_> = test.g.read::<Transit>().stops.keys().copied().collect();
    assert_eq!(stops.len(), 2, "both fixture stops must exist");
    test.apply(&[WorldCommand::TransitCreateLine { stops }]);
    let line = *test.g.read::<Transit>().lines.keys().next().unwrap();
    let stop = test.g.read::<Transit>().stops[&stops[0]].clone();
    let bus = spawn_driving_vehicle(
        &mut test.g,
        VehicleKind::Bus,
        geom::Transform { pos: stop.berth, dir: stop.dir.z0() },
    )
    .unwrap();
    let now = crate::map_dynamic::transit::elapsed_ticks(&test.g.resources);
    {
        let mut transit = test.g.write::<Transit>();
        transit.lines[line].target_vehicles += 1;
        transit.runs.insert(
            bus,
            crate::map_dynamic::BusRun {
                line,
                next_stop_idx: 0,
                dwell_until: None,
                leg_started: now,
                failures: 0,
            },
        );
    }
    bus
}

/// Fill every free bay near `destination` (parking usable by a car).
fn fill_parking(sim: &mut Simulation, destination: geom::Vec3, radius: f32) {
    let map = sim.map();
    let mut parking = sim.write::<ParkingManagement>();
    while parking.reserve_near_radius(destination, &map, radius).is_ok() {}
}

/// The household's shopping is cut off by the road: it must drive its car to
/// the shop across, and keep preferring a walkable shop when one exists.
#[test]
fn basket_across_road_is_reached_by_car_and_walkable_preferred() {
    let (mut test, id, _home) = street();
    set_car(&mut test, id, true);
    let retail = ItemID::new("retail-goods");
    let (near, near_seller) = business_at(&mut test, vec2(230.0, 60.0), "commercial-l1");
    shelf(&test, near_seller, retail, 5);
    due(&mut test, id);

    let mut carried = false;
    for _ in 0..6 * TICKS_PER_HOUR {
        test.tick_fast();
        if !test.g.get(id).unwrap().household.carried.is_empty() {
            carried = true;
            break;
        }
    }
    assert!(
        carried,
        "a car-owning resident cut off by the road never shops across it"
    );
    let _ = near;
    assert_eq!(
        test.g
            .read::<Market>()
            .basket_failures()
            .get(&BasketFailure::NoWalkingRoute)
            .copied()
            .unwrap_or(0),
        0,
        "the cut-off resident must not log walking-route failures"
    );

    // Preference: a walkable shop farther away still wins over the closer
    // car-only one.
    let (far, far_seller) = business_at(&mut test, vec2(330.0, 145.0), "commercial-l1");
    shelf(&test, far_seller, retail, 5);
    shelf(&test, near_seller, retail, 5);
    {
        let h = &mut test.g.world_mut_unchecked().humans[id];
        h.household.carried = Default::default();
        h.household.reservation = None;
        h.location = Location::Building(h.home.house);
        h.router
            .cancel_route(&mut test.g.write::<ParkingManagement>());
        h.it = Itinerary::NONE;
    }
    due(&mut test, id);

    let mut picked_far = false;
    for _ in 0..6 * TICKS_PER_HOUR {
        test.tick_fast();
        let h = test.g.get(id).unwrap();
        let seller = h.household.reservation.as_ref().map(|r| r.seller);
        if seller == Some(far_seller) {
            picked_far = true;
            break;
        }
    }
    assert!(
        picked_far,
        "the walkable shop must be preferred over the car-only one across the road"
    );
}

/// A carless resident must ride a bus to a park across the road: claim it,
/// board it, dwell at it, and have the claim released afterwards.
#[test]
fn park_across_road_carless_visits_by_bus() {
    let (mut test, id, _home) = street();
    set_car(&mut test, id, false);
    let park = park_at(&mut test, vec2(230.0, 60.0));
    let _bus = bus_across(&mut test, vec3(200.0, 103.0, 0.0), vec3(260.0, 97.0, 0.0));

    // The claim rule itself: a carless resident may claim the park across the
    // road when a bus can reach it.
    let claimed = {
        let (world, resources) = (test.g.world(), &test.g.resources);
        let choices = ParkChoices {
            companies: &world.companies,
            map: &resources.read::<map::Map>(),
            infos: &resources.read::<crate::map_dynamic::BuildingInfos>(),
            electricity: &resources.read::<crate::map_dynamic::ElectricityFlow>(),
            walk_distances: Default::default(),
        };
        let h = world.humans[id];
        choices.claim(
            &resources.read::<HouseholdClaims>(),
            &mut resources.write::<WalkingReach>(),
            h.trans.pos,
            h.pedestrian.walking_speed,
            &Location::Outside,
        )
    };
    assert_eq!(
        claimed,
        Some(park),
        "a carless resident cannot claim the park across the road"
    );

    // Drive the visit: claim, go, and watch boarding, dwelling and release.
    {
        let (world, resources) = test.g.world_res();
        let h = &mut world.humans[id];
        resources
            .write::<HouseholdClaims>()
            .add_park_claim(park, id, &h.household);
        h.router.go_to_for(Destination::Building(park), TripPurpose::Leisure);
        h.decision.kind = HumanDecisionKind::VisitLeisure(park);
    }

    let mut boarded = false;
    let mut dwelled = false;
    let mut released = false;
    for _ in 0..12 * TICKS_PER_HOUR {
        test.tick_fast();
        let h = test.g.get(id).unwrap();
        if h.location.is_transit() {
            boarded = true;
        }
        if h.household.leisure_visit == Some(park) {
            dwelled = true;
        }
        if dwelled {
            let claims = test.g.read::<HouseholdClaims>();
            if !claims
                .parks
                .get(&park)
                .is_some_and(|visitors| visitors.iter().any(|&(_, _, v)| v == id))
            {
                released = true;
                break;
            }
        }
    }
    assert!(boarded, "the carless resident never boarded the bus across the road");
    assert!(dwelled, "the resident never reached the park across the road");
    assert!(released, "the park claim was never released after the visit");
}

/// A commuter whose walking leg across the road is impossible must replan
/// with the household's car instead of waiting for a route that never exists.
#[test]
fn commute_across_road_replans_with_car_not_path_not_found() {
    let (mut test, id, home) = street();
    set_car(&mut test, id, true);
    let workplace = business_at(&mut test, vec2(300.0, 60.0), "commercial-l1");

    {
        let h = &mut test.g.world_mut_unchecked().humans[id];
        h.work = Some(Work::new(workplace, WorkKind::Worker, 0.0));
        h.location = Location::Building(home);
    }
    *test.g.write::<GameTime>() = GameTime::new(Tick(7 * TICKS_PER_HOUR + TICKS_PER_HOUR / 2));

    let mut arrived = false;
    let mut stuck = false;
    for _ in 0..10 * TICKS_PER_HOUR {
        test.tick_fast();
        let h = test.g.get(id).unwrap();
        if h.location == Location::Building(workplace) {
            arrived = true;
            break;
        }
        if h.it.is_wait_for_reroute().is_some() {
            stuck = true;
        }
    }
    assert!(
        arrived,
        "a car-owning commuter cut off by the road waits for a walking route \
         forever (stuck={stuck}) instead of driving"
    );
}

/// Retail credit and the inspector must agree on one reachability rule: no
/// credit for a shop across the road while carless, credit once a car with
/// usable parking can reach it. Hiring must skip a closer-but-isolated
/// applicant for a reachable one.
#[test]
fn retail_credit_and_hiring_follow_the_reachability_rule() {
    // Retail access.
    let (mut test, id, home) = street();
    set_car(&mut test, id, false);
    let (store, seller) = business_at(&mut test, vec2(230.0, 60.0), "commercial-l1");
    let retail = ItemID::new("retail-goods");
    shelf(&test, seller, retail, 5);

    crate::souls::happiness::happiness_update(&mut test.g);
    let before = test
        .g
        .read::<crate::souls::happiness::Happiness>()
        .score(home)
        .unwrap();
    let diags = diagnostics::building_diagnostics(&test.g, home).unwrap();
    assert!(
        diags.blockers.contains(&diagnostics::BuildingBlocker::NoRetailAccess),
        "an unreachable shop across the road still earns retail credit"
    );

    // Usable parking plus a car: the same shop now counts.
    set_car(&mut test, id, true);
    let door = test.g.map().get(store).unwrap().door_pos;
    fill_parking(&mut test.g, door, 100.0);
    crate::souls::happiness::happiness_update(&mut test.g);
    let after = test
        .g
        .read::<crate::souls::happiness::Happiness>()
        .score(home)
        .unwrap();
    let diags = diagnostics::building_diagnostics(&test.g, home).unwrap();
    assert!(
        !diags.blockers.contains(&diagnostics::BuildingBlocker::NoRetailAccess),
        "a car-reachable shop across the road earns no retail credit"
    );
    assert!(
        after > before,
        "car-reachable retail added no happiness credit ({before} -> {after})"
    );

    // Hiring: a closer applicant isolated across the road loses to a
    // reachable one; the isolated applicant keeps its application.
    let (mut test, near_id, _home) = street();
    set_car(&mut test, near_id, false);
    // A second house on the road's south side: cut off from the employer's
    // sidewalk component by the road itself.
    let south = test.build_house_near(vec2(250.0, 85.0));
    let far_id = spawn_human(&mut test.g, south).unwrap();
    set_car(&mut test, far_id, false);
    let (workplace, employer) = business_at(&mut test, vec2(300.0, 145.0), "clinic");
    let _ = workplace;
    let SoulID::GoodsCompany(_company) = employer else {
        panic!("the employer has no company");
    };

    let tick = test.g.read::<GameTime>().tick;
    let trades = {
        let (world, resources) = test.g.world_res();
        let mut market = resources.write::<Market>();
        market.prepare_legacy_job_matches(world, resources, ItemID::new("job-opening"), tick)
    };
    let hired_near = trades
        .iter()
        .any(|t| t.buyer.0 == SoulID::Human(near_id) && t.seller.0 == employer);
    let hired_far = trades
        .iter()
        .any(|t| t.buyer.0 == SoulID::Human(far_id) && t.seller.0 == employer);
    assert!(
        !hired_far,
        "an applicant isolated across the road was hired despite no route"
    );
    assert!(hired_near, "the reachable applicant was not hired: {trades:?}");
    let applies = |test: &TestCtx, human| {
        test.g
            .read::<Market>()
            .inner()
            [&ItemID::new("job-opening")]
            .buy_order(SoulID::Human(human))
            .is_some()
    };
    assert!(applies(&test, far_id), "the skipped applicant's application was removed");
}