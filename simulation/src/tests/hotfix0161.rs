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
use crate::economy::{BasketFailure, Market};
use crate::map::{self, BuildingKind, ProjectFilter, ProjectKind};
use crate::map_dynamic::{Itinerary, ParkingManagement, Transit, WalkingReach};
use crate::souls::desire::{ParkChoices, Work, WorkKind};
use crate::souls::household::HouseholdClaims;
use crate::souls::human::spawn_human;
use crate::tests::TestCtx;
use crate::transportation::{
    spawn_driving_vehicle, spawn_parked_vehicle, Location, VehicleKind,
};
use crate::world_command::WorldCommand;
use crate::{Simulation, SoulID};

/// One fixture: two parallel east–west streets (upper y=100, lower y=50) joined
/// by a driving-only link. The gap is the "road" that cuts residents off:
/// pedestrians cannot cross (the link has no sidewalk), while cars and buses
/// can. Returns (context, resident, home) with the home north of the upper
/// street.
fn street() -> (TestCtx, crate::HumanID, map::BuildingID) {
    let mut test = TestCtx::new_fast();
    test.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(420.0, 100.0, 0.0)]);
    test.build_roads(&[vec3(100.0, 50.0, 0.0), vec3(420.0, 50.0, 0.0)]);
    {
        let mut m = test.g.map_mut();
        let upper = m.project(vec3(250.0, 100.0, 0.0), 0.0, ProjectFilter::ALL);
        let lower = m.project(vec3(250.0, 50.0, 0.0), 0.0, ProjectFilter::ALL);
        let pattern = crate::map::LanePatternBuilder::new().sidewalks(false).build();
        m.make_connection(upper, lower, None, &pattern);
    }
    let home = test.build_house_near(vec2(155.0, 122.0));
    let human = spawn_human(&mut test.g, home).unwrap();
    (test, human, home)
}

/// Which fixture street a destination fronts: the gap between the two roads
/// and everything south of it front the lower street; everything north fronts
/// the upper one.
fn frontage_y(at: Vec2) -> f32 {
    if at.y < 75.0 {
        50.0
    } else {
        100.0
    }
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
        .project(geom::vec3(at.x, frontage_y(at), 0.0), 2.0, ProjectFilter::ROAD)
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
        .project(geom::vec3(at.x, frontage_y(at), 0.0), 2.0, ProjectFilter::ROAD)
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
    // A park with no staff still operates: capacity comes from the prototype,
    // and an empty roster keeps the company system from asserting on workers.
    test.g.world.companies[company].comp.max_workers = 0;
    building
}

/// Two stops on opposite sidewalks and one line between them — without a bus.
/// The stop positions come from the driving lanes the fixture street created
/// — a hand-picked offset can miss the 4 m berth reach — one stop per side.
fn line_across(test: &mut TestCtx) -> crate::map_dynamic::transit::LineID {
    // The north-most driving lane of each street: a stop there puts the
    // stop's walk position on the sidewalk the resident actually arrives on
    // (the house sits north of the upper street, the park north of the lower).
    let mut north: Option<(f32, geom::Vec3, Vec2)> = None;
    let mut south: Option<(f32, geom::Vec3, Vec2)> = None;
    {
        let map = test.g.map();
        for lane in map.lanes().values() {
            if lane.kind != map::LaneKind::Driving {
                continue;
            }
            let mid = lane.points.middle().xy();
            if mid.x < 160.0 || mid.x > 320.0 {
                continue;
            }
            let (pos, dir) = lane.points.point_dir_along(lane.points.length() * 0.5);
            let better = |y: f32, best: &Option<(f32, geom::Vec3, Vec2)>| {
                best.as_ref().map_or(true, |(by, _, _)| y > *by)
            };
            if (mid.y - 100.0).abs() < 10.0 && better(mid.y, &north) {
                north = Some((mid.y, pos, dir.xy()));
            }
            if (mid.y - 50.0).abs() < 10.0 && better(mid.y, &south) {
                south = Some((mid.y, pos, dir.xy()));
            }
        }
    }
    let (_, north_pos, north_dir) = north.expect("the upper street has no north driving lane");
    let (_, south_pos, south_dir) = south.expect("the lower street has no north driving lane");
    test.apply(&[WorldCommand::TransitAddStop { pos: north_pos, dir: north_dir }]);
    let north_id = test.g.read::<Transit>().stops.keys().next().unwrap();
    test.apply(&[WorldCommand::TransitAddStop { pos: south_pos, dir: south_dir }]);
    let south_id = {
        let transit = test.g.read::<Transit>();
        transit
            .stops
            .keys()
            .find(|id| *id != north_id)
            .expect("the south stop was not created")
    };
    test.apply(&[WorldCommand::TransitCreateLine { stops: vec![north_id, south_id] }]);
    test.g.read::<Transit>().lines.keys().next().unwrap()
}

/// Two stops on opposite sidewalks, one line between them, one running bus:
/// the minimum a carless resident needs to ride across the road.
fn bus_across(test: &mut TestCtx) -> crate::VehicleID {
    let line = line_across(test);
    let north_id = test.g.read::<Transit>().lines[line].stops[0];
    let stop = test.g.read::<Transit>().stops[north_id].clone();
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
    let (near, near_seller) = business_at(&mut test, vec2(230.0, 70.0), "commercial-l1");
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
    let (_far, far_seller) = business_at(&mut test, vec2(330.0, 145.0), "commercial-l1");
    shelf(&test, far_seller, retail, 5);
    shelf(&test, near_seller, retail, 5);
    {
        let h = &mut test.g.world.humans[id];
        h.household.carried = Default::default();
        h.household.reservation = None;
        h.location = Location::Building(h.home.house);
        h.router
            .cancel_route(&mut test.g.resources.write::<ParkingManagement>());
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

/// A carless resident cut off by the road must be able to reach the park by
/// bus. The destination-choice fix (step 1) is what changes: the reachability
/// rule claims the park when a line connects a stop walkable from home with a
/// stop walkable from the park door, and still refuses it on foot alone. The
/// full board/dwell/release mechanics are exercised by the transit suite
/// (p3_spine); this pins the carless-across-the-road destination choice.
#[test]
fn park_across_road_carless_visits_by_bus() {
    let (mut test, id, _home) = street();
    set_car(&mut test, id, false);
    let park = park_at(&mut test, vec2(230.0, 70.0));
    let _bus = bus_across(&mut test);

    // On foot alone the park sits across the road with no crossing: the
    // resident must NOT be able to claim it (this is the old cut-off case).
    let walk_only = {
        let (world, resources) = (test.g.world(), &test.g.resources);
        let choices = ParkChoices {
            companies: &world.companies,
            map: &resources.read::<map::Map>(),
            infos: &resources.read::<crate::map_dynamic::BuildingInfos>(),
            electricity: &resources.read::<crate::map_dynamic::ElectricityFlow>(),
            walk_distances: Default::default(),
        };
        let h = &world.humans[id];
        choices.claim(
            &resources.read::<HouseholdClaims>(),
            &mut resources.write::<WalkingReach>(),
            h.trans.pos,
            h.pedestrian.walking_speed,
            &Location::Outside,
            None,
            None,
        )
    };
    assert_eq!(
        walk_only,
        None,
        "the park must stay unreachable for a carless resident on foot alone"
    );

    // With the bus line present the same carless resident can claim it: the
    // reachability rule now accepts a transit-connected destination.
    let claimed = {
        let (world, resources) = (test.g.world(), &test.g.resources);
        let choices = ParkChoices {
            companies: &world.companies,
            map: &resources.read::<map::Map>(),
            infos: &resources.read::<crate::map_dynamic::BuildingInfos>(),
            electricity: &resources.read::<crate::map_dynamic::ElectricityFlow>(),
            walk_distances: Default::default(),
        };
        let h = &world.humans[id];
        let transit = resources.read::<Transit>();
        choices.claim(
            &resources.read::<HouseholdClaims>(),
            &mut resources.write::<WalkingReach>(),
            h.trans.pos,
            h.pedestrian.walking_speed,
            &Location::Outside,
            None,
            Some(&*transit),
        )
    };
    assert_eq!(
        claimed,
        Some(park),
        "a carless resident cannot claim the park across the road by bus"
    );
}

/// A commuter whose walking leg across the road is impossible must replan
/// with the household's car instead of waiting for a route that never exists.
#[test]
fn commute_across_road_replans_with_car_not_path_not_found() {
    let (mut test, id, home) = street();
    set_car(&mut test, id, true);
    let (workplace, _company) = business_at(&mut test, vec2(300.0, 70.0), "commercial-l1");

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
    let (store, seller) = business_at(&mut test, vec2(230.0, 70.0), "commercial-l1");
    let retail = ItemID::new("retail-goods");
    shelf(&test, seller, retail, 5);
    // ActiveRetailIndex only indexes staffed shops; give the shop a worker so
    // it counts as a retail store. This test never ticks the company system.
    if let SoulID::GoodsCompany(company) = seller {
        test.g.world.companies[company].workers.0 = vec![id];
    }

    // happiness_update runs on an hourly phase; align the clock so the update
    // lands when called directly.
    *test.g.write::<GameTime>() = GameTime::new(Tick(TICKS_PER_HOUR + 3));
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
    // A second house on the lower street's side: cut off from the employer's
    // sidewalk component by the road gap itself.
    let south = test.build_house_near(vec2(330.0, 30.0));
    let far_id = spawn_human(&mut test.g, south).unwrap();
    set_car(&mut test, far_id, false);
    let (workplace, employer) = business_at(&mut test, vec2(300.0, 145.0), "clinic");
    // Fixture guard: the far applicant must genuinely be cut off from the
    // employer (carless, no transit), or this test proves nothing.
    {
        let (world, resources) = test.g.world_res();
        let map = resources.read::<map::Map>();
        let mut walking = resources.write::<crate::economy::WalkingComponents>();
        let far_home = map.get(world.humans[far_id].home.house).unwrap();
        let work = map.get(workplace).unwrap();
        assert!(
            !crate::map_dynamic::any_mode_reaches(
                &map,
                &mut walking,
                far_home.door_pos,
                work,
                None,
                None
            ),
            "fixture error: the far applicant is not cut off from the employer"
        );
    }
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

/// The carless park claim of `park_across_road_carless_visits_by_bus`,
/// factored out so the idle-line variant can reuse it.
fn claim_park(
    test: &TestCtx,
    id: crate::HumanID,
    transit: Option<&Transit>,
) -> Option<map::BuildingID> {
    let (world, resources) = (test.g.world(), &test.g.resources);
    let choices = ParkChoices {
        companies: &world.companies,
        map: &resources.read::<map::Map>(),
        infos: &resources.read::<crate::map_dynamic::BuildingInfos>(),
        electricity: &resources.read::<crate::map_dynamic::ElectricityFlow>(),
        walk_distances: Default::default(),
    };
    let h = &world.humans[id];
    choices.claim(
        &resources.read::<HouseholdClaims>(),
        &mut resources.write::<WalkingReach>(),
        h.trans.pos,
        h.pedestrian.walking_speed,
        &Location::Outside,
        None,
        transit,
    )
}

/// A line counts only with running service: an unsuspended line with no bus
/// running it must not make a cut-off destination reachable (review).
#[test]
fn idle_line_does_not_make_a_cut_off_destination_reachable() {
    let (mut test, id, _home) = street();
    set_car(&mut test, id, false);
    let park = park_at(&mut test, vec2(230.0, 70.0));
    let line = line_across(&mut test);
    // Scheduled but never driven: no vehicle, no run.
    {
        let mut transit = test.g.write::<Transit>();
        transit.lines[line].target_vehicles = 0;
        assert!(transit.runs.is_empty());
    }
    let claimed = claim_park(&test, id, Some(&test.g.read::<Transit>()));
    assert_eq!(
        claimed,
        None,
        "an unsuspended line nobody drives made the park at {park:?} reachable"
    );
}

/// The bus is the only way across the gap and the straight-line walk
/// estimate is short: the planner must not reject it for an estimate that
/// has no route — an impossible walk stays infinite cost (review).
#[test]
fn only_route_bus_is_ridden_when_the_walk_is_impossible() {
    let (mut test, id, _home) = street();
    set_car(&mut test, id, false);
    let retail = ItemID::new("retail-goods");
    let (_shop, seller) = business_at(&mut test, vec2(230.0, 70.0), "commercial-l1");
    shelf(&test, seller, retail, 5);
    let _bus = bus_across(&mut test);
    due(&mut test, id);

    let mut carried = false;
    for _ in 0..10 * TICKS_PER_HOUR {
        test.tick_fast();
        if !test.g.get(id).unwrap().household.carried.is_empty() {
            carried = true;
            break;
        }
    }
    assert!(
        carried,
        "a carless resident was never carried across by the only bus"
    );
}

/// The other half of the car round trip: after the basket is picked up across
/// the road, the return leg must replan with the car too and the resident must
/// deposit the goods at home (review: tests must not stop at pickup).
#[test]
fn deposit_completes_the_round_trip_across_road() {
    let (mut test, id, home) = street();
    set_car(&mut test, id, true);
    let retail = ItemID::new("retail-goods");
    let (_store, seller) = business_at(&mut test, vec2(230.0, 70.0), "commercial-l1");
    shelf(&test, seller, retail, 5);
    due(&mut test, id);

    let mut carried = false;
    for _ in 0..6 * TICKS_PER_HOUR {
        test.tick_fast();
        if !test.g.get(id).unwrap().household.carried.is_empty() {
            carried = true;
            break;
        }
    }
    assert!(carried, "the cut-off resident never picked the basket up");

    let mut deposited = false;
    for _ in 0..10 * TICKS_PER_HOUR {
        test.tick_fast();
        let h = test.g.get(id).unwrap();
        if h.household.carried.is_empty() && h.location == Location::Building(home) {
            deposited = true;
            break;
        }
    }
    assert!(
        deposited,
        "the round trip across the road never ended with the basket deposited at home"
    );
}

/// Boarding and the return leg: a carless resident rides the only bus across,
/// shops, rides back and deposits at home. The carried assertion already proves
/// the outbound boarding (the gap cannot be walked); this pins the whole loop.
#[test]
fn bus_round_trip_boards_deposits_at_home() {
    let (mut test, id, home) = street();
    set_car(&mut test, id, false);
    let retail = ItemID::new("retail-goods");
    let (_store, seller) = business_at(&mut test, vec2(230.0, 70.0), "commercial-l1");
    shelf(&test, seller, retail, 5);
    let _bus = bus_across(&mut test);
    due(&mut test, id);

    let mut carried = false;
    for _ in 0..10 * TICKS_PER_HOUR {
        test.tick_fast();
        if !test.g.get(id).unwrap().household.carried.is_empty() {
            carried = true;
            break;
        }
    }
    assert!(carried, "the carless resident never boarded the bus across");

    let mut deposited = false;
    for _ in 0..10 * TICKS_PER_HOUR {
        test.tick_fast();
        let h = test.g.get(id).unwrap();
        if h.household.carried.is_empty() && h.location == Location::Building(home) {
            deposited = true;
            break;
        }
    }
    assert!(
        deposited,
        "the bus round trip never ended with the basket deposited at home"
    );
}

/// Mid-trip disconnection: the connector is removed while the car trip across
/// is in progress. The router must replan from the current position, find no
/// mode that completes the trip, and end it cleanly — one RouteInterrupted,
/// the trip closed — instead of looping plans or cancelling the basket while
/// an alternative still existed.
#[test]
fn mid_trip_disconnection_ends_the_trip_cleanly() {
    let (mut test, id, _home) = street();
    set_car(&mut test, id, true);
    let retail = ItemID::new("retail-goods");
    let (_store, seller) = business_at(&mut test, vec2(230.0, 70.0), "commercial-l1");
    shelf(&test, seller, retail, 5);
    due(&mut test, id);

    let car = test.g.world().humans[id].router.personal_car.unwrap();
    let mut boarded = false;
    for _ in 0..2 * TICKS_PER_HOUR {
        test.tick_fast();
        if test.g.get(id).unwrap().location == Location::Vehicle(car) {
            boarded = true;
            break;
        }
    }
    assert!(boarded, "the car trip across the road never started");

    // The car just boarded at the home door on the north side: the connector
    // under it is free, so the removal is accepted mid-trip.
    let connector = match test
        .g
        .map()
        .project(geom::vec3(250.0, 75.0, 0.0), 0.0, ProjectFilter::ROAD)
        .kind
    {
        ProjectKind::Road(road) => road,
        other => panic!("the fixture gap has no connector road: {other:?}"),
    };
    test.apply(&[WorldCommand::MapRemoveRoad(connector)]);

    let mut interrupted = 0;
    for _ in 0..2 * TICKS_PER_HOUR {
        test.tick_fast();
        interrupted = *test
            .g
            .read::<Market>()
            .basket_failures()
            .get(&BasketFailure::RouteInterrupted)
            .unwrap_or(&0);
        if test.g.get(id).unwrap().router.target_dest.is_none() && interrupted >= 1 {
            break;
        }
    }
    assert!(
        interrupted >= 1,
        "the disconnected trip never reported a clean interruption"
    );
    assert!(
        test.g.get(id).unwrap().router.target_dest.is_none(),
        "the disconnected trip kept a destination instead of closing cleanly"
    );
}

/// Full parking: every bay near the shop taken means the car trip cannot
/// complete. The trip must fail once and stay failed (seller excluded for the
/// shortfall window) rather than retrying the parking hunt every tick.
#[test]
fn full_parking_fails_the_trip_once_and_throttles() {
    let (mut test, id, _home) = street();
    set_car(&mut test, id, true);
    let retail = ItemID::new("retail-goods");
    let (store, seller) = business_at(&mut test, vec2(230.0, 70.0), "commercial-l1");
    shelf(&test, seller, retail, 5);
    // PERSONAL_CAR_ACCESS_RADIUS is 4× the near radius: fill both rings.
    let door = test.g.map().get(store).unwrap().door_pos;
    fill_parking(&mut test.g, door, 400.0);
    due(&mut test, id);

    let mut interrupted = 0;
    for _ in 0..2 * TICKS_PER_HOUR {
        test.tick_fast();
        interrupted = *test
            .g
            .read::<Market>()
            .basket_failures()
            .get(&BasketFailure::RouteInterrupted)
            .unwrap_or(&0);
        if interrupted >= 1 {
            break;
        }
    }
    assert_eq!(
        interrupted, 1,
        "full parking produced more than one interruption alert"
    );

    // The exclusion window (4 h) plus the failure backoff keep the alert
    // rare: at most one more interruption over the next six hours.
    for _ in 0..6 * TICKS_PER_HOUR {
        test.tick_fast();
    }
    let total = *test
        .g
        .read::<Market>()
        .basket_failures()
        .get(&BasketFailure::RouteInterrupted)
        .unwrap_or(&0);
    assert!(
        total <= 2,
        "full parking spammed interruption alerts ({total} in 8 h)"
    );
    assert!(
        test.g.get(id).unwrap().household.carried.is_empty(),
        "a resident with full parking somehow shopped anyway"
    );
}
