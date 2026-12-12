//! Tests for hotfix-0161-c item 1: legacy fleet commissioning.
//!
//! Legacy (v0.15.x) saves carry no service-fleet resources, so the depot and
//! ambulance maps load empty. The migrations enumerate the eligible map
//! buildings in stable order and commission fleets for them; these tests prove
//! the migrations actually place vehicles, stay deterministic, and reload
//! cleanly.

#![cfg(test)]

use crate::map::{BuildingKind, LanePatternBuilder, ProjectFilter};
use crate::souls::goods_company::company_soul;
use crate::souls::services::garbage::{self as garbage_service, GarbageFleet};
use crate::souls::services::health::{self as health_service, HealthFleet};
use crate::tests::TestCtx;
use crate::{Simulation, MAX_SNAPSHOT_BYTES};
use geom::{vec2, vec3, OBB, Vec2};
use prototypes::{BuildingGen, GoodsCompanyID};
use slotmapd::KeyData;

/// A stable fingerprint of both service fleets: the commissioned sites plus
/// the number of live vehicles each holds. Two loads that commission the same
/// vehicles produce equal fingerprints.
fn fleet_fingerprint(sim: &Simulation) -> (Vec<u64>, Vec<u64>) {
    let garbage: Vec<u64> = sim
        .read::<GarbageFleet>()
        .depots()
        .map(|(site, depot)| {
            (KeyData::from(site) as u64) ^ (u64::from(depot.vehicles().count()) << 32)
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
                (KeyData::from(site) as u64) ^ (u64::from(ambulances) << 32)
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

/// Build a flat city with a road spine and return one of its roads.
fn fixture_city() -> (TestCtx, crate::map::RoadID) {
    let mut test = TestCtx::new_fast();
    test.g = Simulation::new_authored_flat(1, 7).unwrap();
    test.build_roads(&[
        vec3(70., 115., 0.),
        vec3(420., 115., 0.),
        vec3(420., 410., 0.),
        vec3(70., 410., 0.),
        vec3(70., 115., 0.),
    ]);
    let road = test
        .g
        .map()
        .roads()
        .values()
        .find(|road| road.points().first().y == 115. && road.points().last().y == 115.)
        .unwrap()
        .id;
    (test, road)
}

fn place_service(test: &mut TestCtx, road: crate::map::RoadID, at: f32, name: &str) -> crate::map::BuildingID {
    let proto = GoodsCompanyID::new(name);
    let kind = BuildingKind::GoodsCompany(proto);
    let building = test
        .g
        .map_mut()
        .build_special_building(
            &OBB::new(vec2(at, 147.), Vec2::Y, 20., 20.),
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
    let (mut test, road) = fixture_city();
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
    let (mut test, _road) = fixture_city();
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