//! v0.16.1 HOTFIX (PI-HOTFIX-0161-H): residents cut off by a road they cannot
//! cross must not be shown "path not found" while another mode reaches their
//! destination.
//!
//! PI-HOTFIX-0161-H-fallback: the walk||car||transit reach rule at the
//! hiring, retail-credit and destination-choice call sites is reverted to
//! master behaviour for v0.16.1 (the open-High review parts move to v0.17,
//! streams/POST-V016-PLAN.md V017-FOLLOWUPS). What stays and is pinned here:
//! - the running-transit rule (a line counts only with running service),
//!   exercised directly on the shared reach helper in `reach.rs`;
//! - a car-owning commuter cut off by the road drives its car instead of
//!   waiting for a walking route that never exists.
//! The basket/park/bus end-to-end tests of the reverted fallback moved to
//! v0.17 with the call sites they covered.

use geom::{vec2, vec3, Vec2, OBB};
use prototypes::{GameTime, GoodsCompanyID, Tick, TICKS_PER_HOUR};

use crate::map::{self, BuildingKind, ProjectFilter, ProjectKind};
use crate::map_dynamic::{Transit, WalkingReach};
use crate::souls::desire::{Work, WorkKind};
use crate::souls::human::spawn_human;
use crate::tests::TestCtx;
use crate::transportation::{spawn_driving_vehicle, spawn_parked_vehicle, Location, VehicleKind};
use crate::world_command::WorldCommand;
use crate::SoulID;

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
        let pattern = crate::map::LanePatternBuilder::new()
            .sidewalks(false)
            .build();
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
fn business_at(test: &mut TestCtx, at: Vec2, name: &str) -> (map::BuildingID, SoulID) {
    let ProjectKind::Road(road) = test
        .g
        .map()
        .project(
            geom::vec3(at.x, frontage_y(at), 0.0),
            2.0,
            ProjectFilter::ROAD,
        )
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
    let seller = test
        .g
        .read::<crate::map_dynamic::BuildingInfos>()
        .owner(building)
        .unwrap();
    (building, seller)
}

/// A staffed park at `at`.
fn park_at(test: &mut TestCtx, at: Vec2) -> map::BuildingID {
    let ProjectKind::Road(road) = test
        .g
        .map()
        .project(
            geom::vec3(at.x, frontage_y(at), 0.0),
            2.0,
            ProjectFilter::ROAD,
        )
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
    let Some(SoulID::GoodsCompany(company)) = test
        .g
        .read::<crate::map_dynamic::BuildingInfos>()
        .owner(building)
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
    test.apply(&[WorldCommand::TransitAddStop {
        pos: north_pos,
        dir: north_dir,
    }]);
    let north_id = test.g.read::<Transit>().stops.keys().next().unwrap();
    test.apply(&[WorldCommand::TransitAddStop {
        pos: south_pos,
        dir: south_dir,
    }]);
    let south_id = {
        let transit = test.g.read::<Transit>();
        transit
            .stops
            .keys()
            .find(|id| *id != north_id)
            .expect("the south stop was not created")
    };
    test.apply(&[WorldCommand::TransitCreateLine {
        stops: vec![north_id, south_id],
    }]);
    test.g.read::<Transit>().lines.keys().next().unwrap()
}

/// Put one running bus on an existing line: the minimum a carless resident
/// needs to ride across the road.
fn bus_on(test: &mut TestCtx, line: crate::map_dynamic::transit::LineID) -> crate::VehicleID {
    let north_id = test.g.read::<Transit>().lines[line].stops[0];
    let stop = test.g.read::<Transit>().stops[north_id].clone();
    let bus = spawn_driving_vehicle(
        &mut test.g,
        VehicleKind::Bus,
        geom::Transform {
            pos: stop.berth,
            dir: stop.dir.z0(),
        },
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

/// The running-transit rule (PI-HOTFIX-0161-H KEEP): a line counts only with
/// running service. An unsuspended line nobody drives must not make a cut-off
/// destination reachable, while the same line with a running bus must. The
/// destination-choice call sites that used this rule are reverted to master
/// for v0.16.1, so the rule is pinned directly on the shared helper
/// (`map_dynamic::reach`) until V017-FOLLOWUPS wires the call sites back.
#[test]
fn idle_line_does_not_make_a_cut_off_destination_reachable() {
    let (mut test, id, _home) = street();
    set_car(&mut test, id, false);
    let park = park_at(&mut test, vec2(230.0, 70.0));
    let line = line_across(&mut test);
    // Scheduled but never driven: no vehicle, no run.
    {
        let mut transit = test.g.write::<Transit>();
        // v0.17 H follow-up: keep the fleet target POSITIVE so this isolates
        // the live-run requirement - a scheduled line without vehicles/runs
        // must not make the cut-off destination reachable.
        transit.lines[line].target_vehicles = 1;
        assert!(transit.runs.is_empty());
    }
    let reaches = |test: &TestCtx| {
        let (world, resources) = (test.g.world(), &test.g.resources);
        let map = resources.read::<map::Map>();
        let mut walking = resources.write::<WalkingReach>();
        let home_door = map.get(world.humans[id].home.house).unwrap().door_pos;
        let park = map.get(park).unwrap();
        crate::map_dynamic::any_mode_reaches(
            &map,
            &mut walking,
            home_door,
            park,
            None,
            Some(&resources.read::<Transit>()),
        )
    };
    assert!(
        !reaches(&test),
        "an unsuspended line nobody drives made the park at {park:?} reachable"
    );
    let _bus = bus_on(&mut test, line);
    assert!(
        reaches(&test),
        "a line with a running bus did not make the cut-off park reachable"
    );
}
