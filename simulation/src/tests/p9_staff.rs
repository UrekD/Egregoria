//! P9B-STAFF: crews per shift, several trucks per station, and only seating
//! workers who can get to the station.
use geom::{vec2, vec3, Vec2, OBB};
use prototypes::{BuildingGen, GoodsCompanyID};

use super::p9_fire::{fire_station_on_parking_loop, fire_station_on_parking_loop_with};
use super::TestCtx;
use crate::map::{BuildingID, BuildingKind};
use crate::souls::desire::{Work, WorkKind};
use crate::souls::events::{
    elapsed_tick, fire_incident, fire_prevention, ignition_threshold, offer_fixture_fire,
};
use crate::souls::goods_company::company_soul;
use crate::souls::human::spawn_human;
use crate::souls::service_dispatch::{service_station, FireFleet, ServiceTripPhase};
use crate::transportation::Location;
use crate::{HumanID, SoulID};

/// The stock fire station with two crews per shift and two trucks.
pub(crate) fn two_crew_prototypes(patrol: bool) {
    prototypes::test_prototypes(&format!(
        r#"
        package.path = "../base_mod/?.lua"
        require("data")
        for _, prototype in ipairs(data) do
            if prototype.name == "fire-station" then
                prototype.n_workers = 14
                prototype.fleet.crews_per_shift = 2
                prototype.fleet.bays = 2
                prototype.fleet.patrol = {patrol}
            end
        end
        "#
    ));
}

/// Powers the station and opens its company. Returns the company's workers list owner.
pub(crate) fn power_and_hire(test: &mut TestCtx, station: BuildingID) -> crate::CompanyID {
    let road = test.g.map().get(station).unwrap().connected_road.unwrap();
    let Some(SoulID::GoodsCompany(company)) =
        company_soul(&mut test.g, station, GoodsCompanyID::new("fire-station"))
    else {
        panic!("fixture station must hire");
    };
    let power = GoodsCompanyID::new("solar-panel");
    let road_end = test.g.map().get(road).unwrap().dst;
    let power_road = test
        .g
        .map()
        .get(road_end)
        .unwrap()
        .roads
        .iter()
        .copied()
        .find(|id| *id != road)
        .unwrap();
    let generator = test
        .g
        .map_mut()
        .build_special_building(
            &OBB::new(vec2(370.0, 245.0), Vec2::Y, 20.0, 20.0),
            BuildingKind::GoodsCompany(power),
            BuildingGen::NoWalkway {
                door_pos: Vec2::ZERO,
            },
            None,
            Some(power_road),
        )
        .unwrap();
    company_soul(&mut test.g, generator, power).unwrap();
    company
}

pub(crate) fn seat_worker(test: &mut TestCtx, station: BuildingID, home: BuildingID) -> HumanID {
    let worker = spawn_human(&mut test.g, home).unwrap();
    test.g.world.edit_human(worker, |human| {
        human.work = Some(Work::new(station, WorkKind::Worker, 0.0));
        human.location = Location::Building(station);
        human.decision.wait = 100;
    });
    worker
}

fn house_on_loop(test: &mut TestCtx, x: f32) -> BuildingID {
    let road = test
        .g
        .map()
        .roads()
        .values()
        .find(|road| road.points().first().y == 95.0 && road.points().last().y == 95.0)
        .unwrap()
        .id;
    test.g
        .map_mut()
        .build_special_building(
            &OBB::new(vec2(x, 129.0), Vec2::Y, 20.0, 20.0),
            BuildingKind::House,
            BuildingGen::NoWalkway {
                door_pos: vec2(0.0, -9.0),
            },
            None,
            Some(road),
        )
        .unwrap()
}

/// Midnight to eight is the first shift, so the first four roster seats are on duty.
fn at_first_shift(test: &mut TestCtx) {
    test.g
        .apply_commands([&crate::world_command::WorldCommand::SetGameTime(
            prototypes::GameTime::new(prototypes::Tick(16 * prototypes::TICKS_PER_HOUR + 1)),
        )]);
}

pub(crate) struct TwoCrewStation {
    pub(crate) test: TestCtx,
    pub(crate) station: BuildingID,
    pub(crate) crew: Vec<HumanID>,
}

/// A two-truck station with workers for two full crews, all indoors in the first shift.
pub(crate) fn two_crew_station() -> TwoCrewStation {
    two_crew_station_with(false)
}

fn two_crew_station_with(patrol: bool) -> TwoCrewStation {
    let test = TestCtx::new_fast();
    two_crew_prototypes(patrol);
    let (mut test, station) = fire_station_on_parking_loop_with(test, 1);
    let company = power_and_hire(&mut test, station);
    let mut crew = Vec::new();
    for x in [150.0, 185.0, 255.0, 290.0] {
        let home = test.build_house_near(vec2(x, 435.0));
        crew.push(seat_worker(&mut test, station, home));
    }
    test.g.world.companies[company].workers.0 = crew.clone();
    super::reseat(&test.g);
    at_first_shift(&mut test);
    TwoCrewStation {
        test,
        station,
        crew,
    }
}

fn crew_home(test: &TestCtx, station: BuildingID) -> usize {
    service_station(&test.g, station)
        .unwrap()
        .crew
        .into_iter()
        .flatten()
        .filter(|&id| {
            test.g
                .get(id)
                .is_some_and(|human| human.location == Location::Building(station))
        })
        .count()
}

#[test]
fn p9b_staff_unreachable_worker_is_not_seated() {
    let (mut test, station) = fire_station_on_parking_loop();
    let company = power_and_hire(&mut test, station);
    // A road inside the loop that nothing connects to it: neither a sidewalk
    // nor a lane leads from its houses to the station.
    test.build_roads(&[vec3(140.0, 250.0, 0.0), vec3(350.0, 250.0, 0.0)]);
    let island = test.build_house_near(vec2(245.0, 282.0));
    {
        let map = test.g.map();
        let home = map.get(island).unwrap();
        let station_road = map.get(station).unwrap().connected_road;
        assert!(
            home.door_pos.y > 200.0
                && home.door_pos.y < 300.0
                && home.connected_road != station_road,
            "the island house stands at {:?} on {:?}",
            home.door_pos,
            home.connected_road
        );
    }
    // The stranded worker is spawned first, so the lowest id would take seat 0.
    let stranded = seat_worker(&mut test, station, island);
    let mut crew = Vec::new();
    for x in [185.0, 255.0] {
        let home = test.build_house_near(vec2(x, 435.0));
        crew.push(seat_worker(&mut test, station, home));
    }
    assert!(
        stranded < crew[0],
        "the fixture must offer the stranded worker first"
    );
    let mut workers = vec![stranded];
    workers.extend(&crew);
    test.g.world.companies[company].workers.0 = workers;
    super::reseat(&test.g);
    for _ in 0..4 {
        test.tick_fast();
    }
    let seated: Vec<_> = service_station(&test.g, station)
        .unwrap()
        .crew
        .into_iter()
        .flatten()
        .collect();
    assert!(!seated.contains(&stranded), "seated {seated:?}");
    assert_eq!(seated, crew);
}

#[test]
fn p9b_staff_stock_station_keeps_two_trucks_and_fourteen_seats() {
    let (test, station) = fire_station_on_parking_loop();
    let view = service_station(&test.g, station).unwrap();
    // v0.16 stock: two bays, three shifts of two crews of two, plus relief seats.
    assert_eq!((view.crew.len(), view.units.len()), (14, 2));
    assert_eq!(
        GoodsCompanyID::new("fire-station").prototype().n_workers,
        14
    );
}

#[test]
fn p9b_staff_roster_and_trucks_follow_the_prototype() {
    if !super::in_prototype_fixture_process(
        module_path!(),
        "p9b_staff_roster_and_trucks_follow_the_prototype",
    ) {
        return;
    }
    let TwoCrewStation { test, station, .. } = two_crew_station();
    let view = service_station(&test.g, station).unwrap();
    // Three shifts of two crews of two, plus the two relief seats.
    assert_eq!(view.crew.len(), 14);
    assert_eq!(
        view.units.len(),
        2,
        "the frontage has room for a second bay"
    );
    assert_ne!(view.units[0].truck, view.units[1].truck);
    assert_eq!((view.vehicles_home(), view.vehicles_out()), (2, 0));
}

#[test]
fn p9b_staff_station_stays_manned_while_one_crew_is_out() {
    if !super::in_prototype_fixture_process(
        module_path!(),
        "p9b_staff_station_stays_manned_while_one_crew_is_out",
    ) {
        return;
    }
    let TwoCrewStation {
        mut test,
        station,
        crew,
    } = two_crew_station();
    test.tick_fast();
    assert_eq!(
        service_station(&test.g, station).unwrap().crew[..4],
        crew.iter().map(|&id| Some(id)).collect::<Vec<_>>()[..]
    );
    let target = house_on_loop(&mut test, 121.0);
    assert!(offer_fixture_fire(&test.g, target));
    let mut out = false;
    for _ in 0..40_000 {
        test.tick_fast();
        let view = service_station(&test.g, station).unwrap();
        if view.vehicles_out() > 0 {
            out = true;
            assert_eq!(view.vehicles_out(), 1);
            assert!(
                crew_home(&test, station) >= 2,
                "the station emptied in {:?}",
                view.phase
            );
        }
        if out && view.returned == 1 {
            break;
        }
    }
    assert_eq!(service_station(&test.g, station).unwrap().returned, 1);
}

#[test]
fn p9b_staff_two_simultaneous_fires_both_get_a_truck() {
    if !super::in_prototype_fixture_process(
        module_path!(),
        "p9b_staff_two_simultaneous_fires_both_get_a_truck",
    ) {
        return;
    }
    let TwoCrewStation {
        mut test, station, ..
    } = two_crew_station();
    test.tick_fast();
    let first = house_on_loop(&mut test, 121.0);
    let second = house_on_loop(&mut test, 330.0);
    assert!(offer_fixture_fire(&test.g, first));
    assert!(offer_fixture_fire(&test.g, second));
    let mut trucks = None;
    for _ in 0..40_000 {
        test.tick_fast();
        let (Some(a), Some(b)) = (
            fire_incident(&test.g, first),
            fire_incident(&test.g, second),
        ) else {
            continue;
        };
        let fleet = test.g.read::<FireFleet>();
        if let (Some(a), Some(b)) = (fleet.response(first, a.id), fleet.response(second, b.id)) {
            trucks = Some((a, b));
            break;
        }
    }
    let (a, b) = trucks.expect("both fires get a response");
    assert_eq!((a.station, b.station), (station, station));
    assert_ne!(a.truck, b.truck);
    let view = service_station(&test.g, station).unwrap();
    assert_eq!(view.vehicles_out(), 2);
    // Both crews work their own fire: nobody is left in the building.
    assert_eq!(crew_home(&test, station), 0);
    for _ in 0..40_000 {
        test.tick_fast();
        let view = service_station(&test.g, station).unwrap();
        if view.returned == 2 {
            break;
        }
    }
    let view = service_station(&test.g, station).unwrap();
    assert_eq!(view.returned, 2, "phases {:?}", view.units);
    assert_eq!(view.vehicles_out(), 0);
    assert!(view
        .units
        .iter()
        .all(|unit| unit.phase != Some(ServiceTripPhase::Working)));
    let _ = elapsed_tick(&test.g);
}

#[test]
fn p9b_staff_reload_mid_response_resumes_both_trucks() {
    if !super::in_prototype_fixture_process(
        module_path!(),
        "p9b_staff_reload_mid_response_resumes_both_trucks",
    ) {
        return;
    }
    let TwoCrewStation {
        mut test, station, ..
    } = two_crew_station();
    test.tick_fast();
    let first = house_on_loop(&mut test, 121.0);
    let second = house_on_loop(&mut test, 330.0);
    assert!(offer_fixture_fire(&test.g, first));
    assert!(offer_fixture_fire(&test.g, second));
    for _ in 0..40_000 {
        test.tick_fast();
        if service_station(&test.g, station).unwrap().vehicles_out() == 2 {
            break;
        }
    }
    assert_eq!(service_station(&test.g, station).unwrap().vehicles_out(), 2);
    assert_reloads_resume(&mut test);
}

/// Saves at a few points of the running city; every reload must follow the original.
fn assert_reloads_resume(test: &mut TestCtx) {
    use common::saveload::{Bincode, Encoder};
    for cut in 0..3 {
        for _ in 0..(300 * cut) {
            test.tick_fast();
        }
        let mut restored =
            crate::Simulation::decode_snapshot(&Bincode::encode(&test.g).unwrap()).unwrap();
        assert_eq!(restored.hashes(), test.g.hashes(), "cut {cut}");
        let mut schedule = crate::Simulation::schedule();
        for tick in 0..200 {
            test.tick_fast();
            restored.tick(&mut schedule, []);
            assert_eq!(restored.hashes(), test.g.hashes(), "cut {cut} tick {tick}");
        }
    }
}

/// The index of the unit on patrol and its phase, if any.
fn patrol_unit(test: &TestCtx, station: BuildingID) -> Option<(usize, ServiceTripPhase)> {
    service_station(&test.g, station)
        .unwrap()
        .units
        .iter()
        .enumerate()
        .find_map(|(index, unit)| unit.patrol.then_some((index, unit.phase?)))
}

fn tick_until(test: &mut TestCtx, limit: usize, mut done: impl FnMut(&TestCtx) -> bool) -> bool {
    for _ in 0..limit {
        if done(test) {
            return true;
        }
        test.tick_fast();
    }
    done(test)
}

#[test]
fn p9b_staff_patrol_keeps_a_truck_and_crew_home_and_leaves_a_mark() {
    if !super::in_prototype_fixture_process(
        module_path!(),
        "p9b_staff_patrol_keeps_a_truck_and_crew_home_and_leaves_a_mark",
    ) {
        return;
    }
    let TwoCrewStation {
        mut test, station, ..
    } = two_crew_station_with(true);
    house_on_loop(&mut test, 121.0);
    assert!(
        tick_until(&mut test, 20_000, |test| patrol_unit(test, station)
            .is_some()),
        "no patrol started"
    );
    let stop = {
        let view = service_station(&test.g, station).unwrap();
        let patrolling: Vec<_> = view.units.iter().filter(|unit| unit.patrol).collect();
        assert_eq!(patrolling.len(), 1);
        assert_eq!((view.vehicles_home(), view.vehicles_out()), (1, 1));
        assert_eq!(
            (view.crews_home, view.crews_out, view.open_calls),
            (1, 1, 0)
        );
        patrolling[0].incident.unwrap()
    };
    let stop_at = test.g.map().get(stop).unwrap().door_pos.xy();
    let mut seen_outbound = false;
    let mut mark = 0;
    assert!(
        tick_until(&mut test, 40_000, |test| {
            let Some((_, phase)) = patrol_unit(test, station) else {
                return true;
            };
            seen_outbound |= phase == ServiceTripPhase::Outbound;
            assert!(
                crew_home(test, station) >= 2,
                "the station emptied in {phase:?}"
            );
            let now = elapsed_tick(&test.g);
            mark = mark.max(test.g.read::<FireFleet>().patrol_prevention(stop_at, now));
            false
        }),
        "the patrol never returned"
    );
    assert!(seen_outbound);
    assert!(mark > 0, "the patrol left no mark near its stop");
    // The mark moves the ignition roll: a roll that ignites the stop under its
    // station coverage alone no longer does under the patrol's prevention.
    let denominator = 20_000;
    let coverage = 40.0;
    let plain = ignition_threshold(denominator, 0, fire_prevention(coverage, 0));
    let patrolled = ignition_threshold(denominator, 0, fire_prevention(coverage, u64::from(mark)));
    assert!(patrolled < plain, "{patrolled} < {plain}");
    let roll = plain - 1;
    assert!(roll < plain && roll >= patrolled);
    // Prevention never exceeds the full 100 points, however much stacks up.
    assert_eq!(fire_prevention(95.0, 20), 100);
    let view = service_station(&test.g, station).unwrap();
    // A patrol is not a response to anything.
    assert_eq!((view.returned, view.recovered), (0, 0));
    assert!(view.units.iter().all(|unit| unit.phase.is_none()));
}

/// A patrol in `phase` meets two calls at once: the idle truck takes one, the
/// patrol must take the other. Returns the city with both trucks out.
fn recall_patrol_in(phase: ServiceTripPhase) -> (TestCtx, BuildingID) {
    let TwoCrewStation {
        mut test, station, ..
    } = two_crew_station_with(true);
    let first = house_on_loop(&mut test, 121.0);
    let second = house_on_loop(&mut test, 330.0);
    assert!(
        tick_until(&mut test, 20_000, |test| matches!(
            patrol_unit(test, station),
            Some((_, now)) if now == phase
        )),
        "the patrol never reached {phase:?}"
    );
    let (patrol_bay, _) = patrol_unit(&test, station).unwrap();
    let patrol_truck = service_station(&test.g, station).unwrap().units[patrol_bay].truck;
    assert!(offer_fixture_fire(&test.g, first));
    assert!(offer_fixture_fire(&test.g, second));
    let mut responses = None;
    assert!(tick_until(&mut test, 6_000, |test| {
        let (Some(a), Some(b)) = (
            fire_incident(&test.g, first),
            fire_incident(&test.g, second),
        ) else {
            return false;
        };
        let fleet = test.g.read::<FireFleet>();
        responses = fleet
            .response(first, a.id)
            .zip(fleet.response(second, b.id));
        responses.is_some()
    }));
    let (a, b) = responses.unwrap();
    assert!(
        [a.truck, b.truck].contains(&patrol_truck),
        "the patrol truck was not recalled from {phase:?}"
    );
    assert_ne!(a.truck, b.truck);
    assert!(service_station(&test.g, station)
        .unwrap()
        .units
        .iter()
        .all(|unit| !unit.patrol));
    (test, station)
}

fn assert_recalled_patrol_finishes(test: &mut TestCtx, station: BuildingID) {
    assert!(tick_until(test, 60_000, |test| {
        service_station(&test.g, station).unwrap().returned == 2
    }));
    let view = service_station(&test.g, station).unwrap();
    assert_eq!(view.recovered, 0);
    assert!(view.units.iter().all(|unit| unit.phase.is_none()));
}

macro_rules! patrol_yields {
    ($name:ident, $phase:expr) => {
        #[test]
        fn $name() {
            if !super::in_prototype_fixture_process(module_path!(), stringify!($name)) {
                return;
            }
            let (mut test, station) = recall_patrol_in($phase);
            assert_recalled_patrol_finishes(&mut test, station);
        }
    };
}

patrol_yields!(
    p9b_staff_patrol_yields_to_a_call,
    ServiceTripPhase::Outbound
);
patrol_yields!(
    p9b_staff_patrol_yields_to_a_call_while_boarding,
    ServiceTripPhase::Boarding
);
patrol_yields!(
    p9b_staff_patrol_yields_to_a_call_while_returning,
    ServiceTripPhase::Returning
);

#[test]
fn p9b_staff_reload_after_a_recalled_patrol_resumes_both_trucks() {
    if !super::in_prototype_fixture_process(
        module_path!(),
        "p9b_staff_reload_after_a_recalled_patrol_resumes_both_trucks",
    ) {
        return;
    }
    let (mut test, station) = recall_patrol_in(ServiceTripPhase::Outbound);
    assert_eq!(service_station(&test.g, station).unwrap().vehicles_out(), 2);
    assert_reloads_resume(&mut test);
}

#[test]
fn p9b_staff_a_dropped_truck_does_not_strand_the_sibling_that_is_out() {
    if !super::in_prototype_fixture_process(
        module_path!(),
        "p9b_staff_a_dropped_truck_does_not_strand_the_sibling_that_is_out",
    ) {
        return;
    }
    use common::saveload::{Bincode, Encoder};
    let TwoCrewStation {
        mut test, station, ..
    } = two_crew_station();
    test.tick_fast();
    let target = house_on_loop(&mut test, 121.0);
    assert!(offer_fixture_fire(&test.g, target));
    assert!(tick_until(&mut test, 40_000, |test| {
        service_station(&test.g, station).unwrap().vehicles_out() == 1
    }));
    let view = service_station(&test.g, station).unwrap();
    let idle = view
        .units
        .iter()
        .find(|unit| unit.phase.is_none())
        .expect("a truck is at home")
        .truck;
    test.g
        .read::<crate::ParCommandBuffer<crate::VehicleEnt>>()
        .kill(idle);
    crate::utils::scheduler::drain_commands(&mut test.g);
    assert!(test.g.get(idle).is_none());
    // The truck that is out keeps the station until it is back, and a save
    // taken meanwhile loads.
    assert_eq!(service_station(&test.g, station).unwrap().vehicles_out(), 1);
    let mut restored =
        crate::Simulation::decode_snapshot(&Bincode::encode(&test.g).unwrap()).unwrap();
    assert_eq!(restored.hashes(), test.g.hashes());
    let mut schedule = crate::Simulation::schedule();
    for tick in 0..400 {
        test.tick_fast();
        restored.tick(&mut schedule, []);
        assert_eq!(restored.hashes(), test.g.hashes(), "tick {tick}");
    }
    assert!(
        tick_until(&mut test, 60_000, |test| {
            service_station(&test.g, station).is_none_or(|view| view.returned == 1)
        }),
        "the response never came back"
    );
    // With the sibling home, the station without its second truck is closed.
    for _ in 0..4_000 {
        test.tick_fast();
    }
    assert!(service_station(&test.g, station).is_none());
}

#[test]
fn p9b_staff_reload_mid_patrol_resumes_it() {
    if !super::in_prototype_fixture_process(
        module_path!(),
        "p9b_staff_reload_mid_patrol_resumes_it",
    ) {
        return;
    }
    use common::saveload::{Bincode, Encoder};
    let TwoCrewStation {
        mut test, station, ..
    } = two_crew_station_with(true);
    house_on_loop(&mut test, 121.0);
    let mut phases = std::collections::BTreeSet::new();
    let mut tick = 0;
    while tick < 60_000 {
        test.tick_fast();
        tick += 1;
        let Some((_, phase)) = patrol_unit(&test, station) else {
            if !phases.is_empty() {
                break;
            }
            continue;
        };
        // Save and reload the first time each phase is reached.
        if phases.insert(format!("{phase:?}")) {
            let mut restored =
                crate::Simulation::decode_snapshot(&Bincode::encode(&test.g).unwrap()).unwrap();
            assert_eq!(restored.hashes(), test.g.hashes(), "{phase:?}");
            let mut schedule = crate::Simulation::schedule();
            for step in 0..120 {
                test.tick_fast();
                tick += 1;
                restored.tick(&mut schedule, []);
                assert_eq!(restored.hashes(), test.g.hashes(), "{phase:?} step {step}");
            }
        }
    }
    for phase in ["Boarding", "Outbound", "Returning"] {
        assert!(phases.contains(phase), "never saved in {phase}: {phases:?}");
    }
}

/// The stock fleet widened to two bays, patrols on, still one crew per shift:
/// exactly one crew is on duty at any time.
fn single_crew_two_bay_patrol_prototypes() {
    prototypes::test_prototypes(
        r#"
        package.path = "../base_mod/?.lua"
        require("data")
        for _, prototype in ipairs(data) do
            if prototype.name == "fire-station" then
                prototype.n_workers = 8
                prototype.fleet.crews_per_shift = 1
                prototype.fleet.bays = 2
                prototype.fleet.patrol = true
            end
        end
        "#,
    );
}

/// A patrol must leave a crew at the station. With an idle spare truck,
/// dispatch checks for a crew at home. If there is no idle truck, it looks
/// for a recallable patrol.
#[test]
fn p9b_staff_a_patrol_never_empties_a_single_crew_station() {
    if !super::in_prototype_fixture_process(
        module_path!(),
        "p9b_staff_a_patrol_never_empties_a_single_crew_station",
    ) {
        return;
    }
    let mut test = TestCtx::new_fast();
    single_crew_two_bay_patrol_prototypes();
    let (mut test, station) = fire_station_on_parking_loop_with(test, 1);
    let company = power_and_hire(&mut test, station);
    let mut crew = Vec::new();
    for x in [150.0, 185.0] {
        let home = test.build_house_near(vec2(x, 435.0));
        crew.push(seat_worker(&mut test, station, home));
    }
    test.g.world.companies[company].workers.0 = crew;
    super::reseat(&test.g);
    at_first_shift(&mut test);
    house_on_loop(&mut test, 121.0);
    test.tick_fast();
    // The fixture really offers two bays and one on-shift crew, so the
    // assertions below cannot pass vacuously.
    let view = service_station(&test.g, station).unwrap();
    assert_eq!(view.units.len(), 2, "the fixture must offer a second bay");
    assert_eq!(crew_home(&test, station), 2, "the crew must be on duty");
    assert!(
        !tick_until(&mut test, 20_000, |test| patrol_unit(test, station)
            .is_some()),
        "the patrol took the station's only crew"
    );
    let target = house_on_loop(&mut test, 330.0);
    assert!(offer_fixture_fire(&test.g, target));
    assert!(
        tick_until(&mut test, 6_000, |test| {
            fire_incident(&test.g, target).is_some_and(|incident| {
                test.g
                    .read::<FireFleet>()
                    .response(target, incident.id)
                    .is_some()
            })
        }),
        "no truck answered a call at a manned station"
    );
}
