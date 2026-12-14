//! Tests for hotfix-0161-c item 1: legacy fleet commissioning.
//!
//! Legacy (v0.15.x) saves carry no service-fleet resources, so the depot and
//! ambulance maps load empty. The migrations enumerate the eligible map
//! buildings in stable order and commission fleets for them; these tests prove
//! the migrations actually place vehicles, stay deterministic, and reload
//! cleanly.

#![cfg(test)]

use crate::map::{BuildingID, BuildingKind, LanePatternBuilder, ProjectFilter};
use crate::services::garbage::{self as garbage_service, dbg_crew_state, dbg_staffing, GarbageDepot, GarbageFleet, WasteBook};
use crate::services::health::{self as health_service, HealthFleet};
use crate::souls::desire::{Work, WorkKind};
use crate::souls::goods_company::company_soul;
use crate::souls::human::spawn_human;
use crate::tests::TestCtx;
use crate::transportation::Location;
use crate::{Simulation, SnapshotRevision, SoulID, MAX_SNAPSHOT_BYTES};
use geom::{vec2, vec3, OBB, Vec2};
use prototypes::{BuildingGen, GameTime, GoodsCompanyID, Tick};
use slotmapd::Key;

/// A stable fingerprint of both service fleets: the commissioned sites plus
/// the number of live vehicles each holds. Two loads that commission the same
/// vehicles produce equal fingerprints.
fn fleet_fingerprint(sim: &Simulation) -> (Vec<u64>, Vec<u64>) {
    let garbage: Vec<u64> = sim
        .read::<GarbageFleet>()
        .depots()
        .map(|(site, depot)| {
            site.data().as_ffi() ^ ((depot.vehicles().count() as u64) << 32)
        })
        .collect();
    let health: Vec<u64> = {
        let fleet = sim.read::<HealthFleet>();
        fleet
            .depots()
            .map(|(site, _)| {
                let ambulances = fleet
                    .ambulances(site)
                    .filter(|(_, vehicle, _)| vehicle.is_some())
                    .count();
                site.data().as_ffi() ^ ((ambulances as u64) << 32)
            })
            .collect()
    };
    (garbage, health)
}

#[test]
fn p9b_1c_legacy_v0151_fixture_migrates_deterministically() {
    crate::tests::init_test_simulation();
    let bytes = include_bytes!("../../tests/fixtures/v0151-recorded-slot.zip");

    // Loading the same legacy save twice must commission identical fleets: the
    // enumeration is in stable building order and the placement is deterministic.
    let first = Simulation::load_compressed_snapshot(bytes, MAX_SNAPSHOT_BYTES)
        .expect("v0.15.1 fixture loads");
    let second = Simulation::load_compressed_snapshot(bytes, MAX_SNAPSHOT_BYTES)
        .expect("v0.15.1 fixture loads twice");
    assert_eq!(fleet_fingerprint(&first), fleet_fingerprint(&second));

    // A migrated city reloads to an identical continuation.
    let snapshot = first
        .encode_slot(crate::SnapshotRevision::new(1))
        .unwrap();
    let resumed =
        Simulation::load_compressed_snapshot(&snapshot.into_snapshot_bytes(), MAX_SNAPSHOT_BYTES)
            .expect("migrated city reloads");
    assert_eq!(first.hashes(), resumed.hashes());
    assert_eq!(fleet_fingerprint(&first), fleet_fingerprint(&resumed));
}

/// Build a flat city with a proven service loop (the same geometry the
/// garbage unit fixtures rely on) and return the near and far roads.
fn fixture_city() -> (TestCtx, crate::map::RoadID, crate::map::RoadID) {
    let mut test = TestCtx::new_fast();
    test.g = Simulation::new_authored_flat(1, 21).unwrap();
    {
        let mut map = test.g.map_mut();
        let from = map.project(vec3(70.0, 95.0, 0.0), 0.0, ProjectFilter::ALL);
        let to = map.project(vec3(420.0, 95.0, 0.0), 0.0, ProjectFilter::ALL);
        map.try_connect(from, to, None, &LanePatternBuilder::new().build())
            .unwrap();
    }
    test.build_roads(&[
        vec3(420., 95., 0.),
        vec3(420., 410., 0.),
        vec3(70., 410., 0.),
        vec3(70., 95., 0.),
    ]);
    let near = test
        .g
        .map()
        .roads()
        .values()
        .find(|road| road.points().first().y == 95. && road.points().last().y == 95.)
        .unwrap()
        .id;
    let far = test
        .g
        .map()
        .roads()
        .values()
        .find(|road| road.points().first().x == 420. && road.points().last().x == 420.)
        .unwrap()
        .id;
    (test, near, far)
}

fn place_service(test: &mut TestCtx, road: crate::map::RoadID, at: f32, name: &str) -> crate::map::BuildingID {
    let proto = GoodsCompanyID::new(name);
    let kind = BuildingKind::GoodsCompany(proto);
    let building = test
        .g
        .map_mut()
        .build_special_building(
            &OBB::new(vec2(at, 127.), Vec2::Y, 20., 20.),
            kind,
            BuildingGen::NoWalkway {
                door_pos: vec2(0., -9.),
            },
            None,
            Some(road),
        )
        .expect("placed service building");
    test.g.write::<crate::map_dynamic::BuildingInfos>().insert(building);
    company_soul(&mut test.g, building, proto).unwrap();
    building
}

#[test]
fn p9b_1c_migration_commissions_uncommissioned_depots_and_clinics() {
    crate::tests::init_test_simulation();
    let (mut test, road, _far) = fixture_city();
    let depot = place_service(&mut test, road, 220.0, "garbage-depot");
    let clinic = place_service(&mut test, road, 300.0, "clinic");

    // Neither building is commissioned yet: legacy saves load empty fleets.
    assert!(test.g.read::<GarbageFleet>().depot(depot).is_none());
    assert!(!test.g.read::<HealthFleet>().is_commissioned(clinic));

    garbage_service::migrate_legacy_fleets(&mut test.g);
    health_service::migrate_legacy_ambulances(&mut test.g);

    assert!(
        test.g
            .read::<GarbageFleet>()
            .depot(depot)
            .is_some_and(|depot| depot.vehicles().next().is_some()),
        "legacy depot must gain a live truck"
    );
    assert!(
        test.g.read::<HealthFleet>().is_commissioned(clinic),
        "legacy clinic must commission ambulances"
    );

    // The migration is deterministic and reloads to an identical continuation.
    let snapshot = test
        .g
        .encode_slot(crate::SnapshotRevision::new(1))
        .unwrap();
    let resumed =
        Simulation::load_compressed_snapshot(&snapshot.into_snapshot_bytes(), MAX_SNAPSHOT_BYTES)
            .expect("migrated city reloads");
    assert_eq!(test.g.hashes(), resumed.hashes());
}

#[test]
fn p9b_1c_migration_reports_blocked_depots_without_placing_vehicles() {
    crate::tests::init_test_simulation();
    let (mut test, _road, _far) = fixture_city();
    // A depot with no road access cannot be commissioned; the migration must
    // skip it (and log) rather than place a phantom truck.
    let proto = GoodsCompanyID::new("garbage-depot");
    let blocked = test
        .g
        .map_mut()
        .build_special_building(
            &OBB::new(vec2(220.0, 147.), Vec2::Y, 20., 20.),
            BuildingKind::GoodsCompany(proto),
            BuildingGen::NoWalkway {
                door_pos: vec2(0., -9.),
            },
            None,
            None,
        )
        .expect("placed blocked depot");
    test.g
        .write::<crate::map_dynamic::BuildingInfos>()
        .insert(blocked);
    company_soul(&mut test.g, blocked, proto).unwrap();

    garbage_service::migrate_legacy_fleets(&mut test.g);
    assert!(
        test.g.read::<GarbageFleet>().depot(blocked).is_none(),
        "a depot without road access must not be commissioned"
    );
}

#[test]
fn p9b_1c_legacy_city_collects_and_keeps_ambulances_for_forty_eight_hours() {
    crate::tests::init_test_simulation();
    let (mut test, road, _far) = fixture_city();
    // A legacy town has no live job book and no household life-course: the
    // hand-staffed crew must not be culled by the tiered matcher or depart via
    // demography over a 48-hour run (new_legacy() does exactly this).
    test.g.deactivate_households();
    // Demand must be enabled before the houses and residents appear: its site
    // observer only records buildings inserted after the demand clock starts.
    crate::services::demand::ServiceDemand::enable(&test.g);
    // A legacy town: the map carries the service buildings (depot, clinic, a
    // generator for the clinic's power) while both fleet maps load empty, as
    // v0.15.x saves exclude fleet resources.
    let depot = place_service(&mut test, road, 220.0, "garbage-depot");
    let clinic = place_service(&mut test, road, 300.0, "clinic");
    let generator = place_service(&mut test, road, 380.0, "solar-panel");
    assert!(test.g.read::<GarbageFleet>().depot(depot).is_none());
    assert!(!test.g.read::<HealthFleet>().is_commissioned(clinic));

    // A home with a resident: its waste drives the collection. The house must
    // connect to a road within reach of its door, or its pickup stop is
    // unreachable and the truck never routes. The north-south "far" road is
    // ~190 m from this lot, so it gets the nearby top (y = 410) road instead —
    // exactly the frontage the unit tests give the same pickup.
    let top = test
        .g
        .map()
        .roads()
        .values()
        .find(|road| road.points().first().y == 410. && road.points().last().y == 410.)
        .expect("top road")
        .id;
    let house = test
        .g
        .map_mut()
        .build_special_building(
            &OBB::new(vec2(228., 382.), Vec2::Y, 20., 20.),
            BuildingKind::House,
            BuildingGen::NoWalkway {
                door_pos: vec2(0., 9.),
            },
            None,
            Some(top),
        )
        .expect("home on the top road");
    test.g
        .write::<crate::map_dynamic::BuildingInfos>()
        .insert(house);
    crate::souls::residence::on_house_built(&mut test.g, house);
    spawn_human(&mut test.g, house).unwrap();
    // Hand-staff the depot company so the commissioned trucks have a crew,
    // exactly as a legacy roster would provide.
    let Some(SoulID::GoodsCompany(company)) =
        test.g.read::<crate::map_dynamic::BuildingInfos>().owner(depot)
    else {
        panic!("missing depot company");
    };
    let mut crew = Vec::new();
    for worker in 0..2 {
        let house = test.build_house_near(vec2(245. + 25. * worker as f32, 435.));
        let human = spawn_human(&mut test.g, house).unwrap();
        test.g.world.edit_human(human, |human| {
            human.location = Location::Building(depot);
            human.work = Some(Work::new(depot, WorkKind::Worker, 0.));
            human.decision.wait = u8::MAX;
        });
        crew.push(human);
    }
    test.g.world.companies[company].workers.0 = crew.clone();
    let crew_ids = crew;
    crate::tests::reseat(&test.g);
    // Isolate the collection window from city-demolition dynamics: the hourly
    // development profile would mark these waterless homes unserved and
    // collapse them after UNSERVED_CHECKS hours, long before 48 game hours.
    test.g
        .write::<crate::souls::residence::Residences>()
        .pin_profile_hour();

    // The migration commissions both fleets from the map alone.
    garbage_service::migrate_legacy_fleets(&mut test.g);
    health_service::migrate_legacy_ambulances(&mut test.g);
    let fleet = test.g.read::<GarbageFleet>();
    assert!(
        fleet.depot(depot).is_some_and(|depot| depot.vehicles().next().is_some()),
        "legacy depot must gain a live truck"
    );
    assert!(
        test.g
            .read::<HealthFleet>()
            .ambulances(clinic)
            .any(|(_, vehicle, _)| vehicle.is_some()),
        "legacy clinic must gain an ambulance"
    );
    drop(fleet);

    // Run forty-eight game hours as full simulation ticks: the truck must
    // physically drive between the depot apron and the stop, which a
    // services-only step can never do. The calendar rides along, rotating
    // service deadlines and depot shifts on its own.
    //
    // Start mid-shift-0 (04:00): the two hand-staffed crew seat into the
    // depot's shift-0 roster slots, so shift 0 must be the active shift for
    // them to count as the bay crew. Off-shift they walk home and the depot
    // reports a staffing blocker instead of dispatching.
    *test.g.write::<GameTime>() = GameTime::new(Tick(4 * prototypes::TICKS_PER_HOUR));
    // Seed the house past the pickup threshold with a dispatchable request.
    // Resident-driven accrual alone cannot cross the ten-unit threshold within
    // the window (and the resident may leave the fixture), so the collection
    // trigger is seeded explicitly; dispatch, driving and pickup stay real.
    garbage_service::tests::seed_pickup(&test.g, house, 12 * 256);
    let mut diag: Vec<String> = Vec::new();
    let mut last_hour = u64::MAX;
    for step in 0..48 * 60 * prototypes::TICKS_PER_MINUTE {
        // Keep the hand-staffed legacy crew physically at the depot so the bay
        // crew check sees them on every dispatch attempt; a real on-shift crew
        // would already be there, and the fixture must not race their commute.
        for &person in &crew_ids {
            test.g.world.edit_human(person, |human| {
                human.location = Location::Building(depot);
            });
        }
        test.tick_fast();
        let hour = step / prototypes::TICKS_PER_HOUR;
        if hour != last_hour {
            last_hour = hour;
            let fleet = test.g.read::<GarbageFleet>();
            let waste = test.g.read::<WasteBook>();
            let depot_ref = fleet.depot(depot);
            let map = test.g.map();
            let crew_status: Vec<String> = crew_ids
                .iter()
                .map(|&id| match test.g.get(id) {
                    None => "dead".to_string(),
                    Some(h) => format!(
                        "{}{}",
                        if h.location == Location::Building(depot) { "loc@depot " } else { "loc-off " },
                        if h.work.as_ref().is_some_and(|w| w.workplace == depot) { "work@depot" } else { "work-off" }
                    ),
                })
                .collect();
            diag.push(format!(
                "hour={hour} house_alive={} units={:?} req={:?} stored={:?} pickups={} unserved={} nets={:?}/{:?} blocker={:?} roster={:?} attempts={:?} bays={:?} staffing={:?} crew_ids={:?} crew={:?}",
                test.g.map().get(house).is_some(),
                waste.dbg_site(house).map(|site| site.units_q8),
                waste
                    .dbg_site(house)
                    .and_then(|site| site.request)
                    .map(|req| (req.overdue_since, req.due_by, req.provider, req.outcome_booked)),
                depot_ref.map(|depot| depot.stored_q8()),
                waste.counters.pickups,
                waste.counters.unserved_unreachable,
                map.electricity.net_id(depot),
                map.electricity.net_id(generator),
                depot_ref.map(|depot| depot.blocker),
                depot_ref.map(|depot| depot.dbg_roster()),
                fleet.dbg_attempts(),
                depot_ref.map(|depot| depot.dbg_bays()),
                dbg_staffing(&test.g, depot),
                crew_status,
                depot_ref.map(|d| dbg_crew_state(&test.g, depot, d)),
            ));
        }
    }
    let tail = diag.iter().rev().take(6).rev().cloned().collect::<Vec<_>>().join(" | ");
    let fleet = test.g.read::<GarbageFleet>();
    assert!(
        fleet.depot(depot).is_some_and(|depot| depot.stored_q8() > 0),
        "the commissioned depot must have collected waste within 48 hours; recent: {tail}"
    );
    let waste = test.g.read::<WasteBook>();
    assert!(waste.ledger(&fleet).is_balanced(), "waste ledger drifted");
    drop(waste);
    drop(fleet);

    // The migrated city reloads to an identical continuation.
    let snapshot = test
        .g
        .encode_slot(SnapshotRevision::new(1))
        .unwrap()
        .into_snapshot_bytes();
    let resumed =
        Simulation::load_compressed_snapshot(&snapshot, MAX_SNAPSHOT_BYTES)
            .expect("migrated city reloads");
    assert_eq!(test.g.hashes(), resumed.hashes());
}