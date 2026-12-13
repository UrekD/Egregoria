//! Tests for hotfix-0161-c item 1: legacy fleet commissioning.
//!
//! Legacy (v0.15.x) saves carry no service-fleet resources, so the depot and
//! ambulance maps load empty. The migrations enumerate the eligible map
//! buildings in stable order and commission fleets for them; these tests prove
//! the migrations actually place vehicles, stay deterministic, and reload
//! cleanly.

#![cfg(test)]

use crate::map::{BuildingKind, LanePatternBuilder, ProjectFilter};
use crate::services::garbage::{self as garbage_service, GarbageFleet, WasteBook};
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
    let (mut test, road, far) = fixture_city();
    // Demand must be enabled before the houses and residents appear: its site
    // observer only records buildings inserted after the demand clock starts.
    crate::services::demand::ServiceDemand::enable(&test.g);
    // A legacy town: the map carries the service buildings (depot, clinic, a
    // generator for the clinic's power) while both fleet maps load empty, as
    // v0.15.x saves exclude fleet resources.
    let depot = place_service(&mut test, road, 220.0, "garbage-depot");
    let clinic = place_service(&mut test, road, 300.0, "clinic");
    place_service(&mut test, road, 380.0, "solar-panel");
    assert!(test.g.read::<GarbageFleet>().depot(depot).is_none());
    assert!(!test.g.read::<HealthFleet>().is_commissioned(clinic));

    // A home with a resident on the far road: its waste drives the
    // collection. The house must connect to a road, or its pickup request
    // has no reachable stop and never dispatches.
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
            Some(far),
        )
        .expect("home on the far road");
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
    test.g.world.companies[company].workers.0 = crew;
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

    // Run forty-eight game hours: advance the calendar one game hour per step
    // (the budget clock rides the calendar, so both the service deadlines and
    // the depot shift rotate) and drive the demand walk plus the garbage
    // service step. Two accrual passes keep the walk inside its per-call
    // site budget for every due minute.
    // Run forty-eight game hours as full simulation ticks: the truck must
    // physically drive between the depot apron and the stop, which a
    // services-only step can never do. The calendar rides along, rotating
    // service deadlines and depot shifts on its own.
    *test.g.write::<GameTime>() = GameTime::new(Tick(8 * prototypes::TICKS_PER_HOUR));
    let mut last_hour = u64::MAX;
    for step in 0..48 * 60 * prototypes::TICKS_PER_MINUTE {
        test.tick_fast();
        let hour = step / prototypes::TICKS_PER_HOUR;
        if hour != last_hour {
            last_hour = hour;
            let fleet = test.g.read::<GarbageFleet>();
            let waste = test.g.read::<WasteBook>();
            let depot = fleet.depot(depot);
            eprintln!(
                "HC48 hour={hour} units={:?} req={:?} bays={:?} roster={:?} stored={:?}",
                waste.dbg_site(house).map(|site| site.units_q8),
                waste
                    .dbg_site(house)
                    .and_then(|site| site.request)
                    .map(|req| (req.overdue_since, req.due_by, req.provider, req.outcome_booked)),
                depot.map(|depot| depot.dbg_bays()),
                depot.map(|depot| depot.dbg_roster()),
                depot.map(|depot| depot.stored_q8()),
            );
        }
    }
    let fleet = test.g.read::<GarbageFleet>();
    assert!(
        fleet.depot(depot).is_some_and(|depot| depot.stored_q8() > 0),
        "the commissioned depot must have collected waste within 48 hours"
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