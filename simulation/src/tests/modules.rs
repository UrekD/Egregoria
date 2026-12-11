//! MODULES stage 1: the fire bay extension bolted onto a fire station core.
//!
//! The fixture is the parking-loop fire station of `p9_fire` (a commissioned station with one
//! frontage road). These tests pin the manifest table, the module geometry, the attach/detach
//! commands with their all-or-nothing bay rule, the undo journal, the save resource and the
//! demolition cascade.

use super::p9_fire::fire_station_on_parking_loop;
use super::TestCtx;
use crate::map::{module_obb, BuildingModules, ModuleKind, AttachedModule};
use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};
use crate::Simulation;
use geom::{Intersect, Vec2};

fn attach(core: crate::map::BuildingID, snap: u8) -> WorldCommand {
    WorldCommand::MapAttachModule {
        core,
        module: ModuleKind::FireBay,
        snap,
    }
}

fn detach(core: crate::map::BuildingID, index: u8) -> WorldCommand {
    WorldCommand::MapDetachModule { core, index }
}

/// Applies a batch the way the native player batch does: tracked for construction history.
fn apply_tracked(test: &mut TestCtx, commands: &[WorldCommand]) {
    let mut batch = crate::world_command::WorldCommands::from(commands.to_vec());
    batch.track_construction(&test.g);
    test.g.apply_commands(batch.iter());
}

fn outcomes(test: &mut TestCtx, commands: &[WorldCommand]) -> Vec<(&'static str, Rejection)> {
    apply_tracked(test, commands);
    test.g.read::<CommandOutcomes>().last.to_vec()
}

fn modules(test: &TestCtx, core: crate::map::BuildingID) -> Vec<AttachedModule> {
    test.g
        .read::<BuildingModules>()
        .list_of(core)
        .map(<[AttachedModule]>::to_vec)
        .unwrap_or_default()
}

fn fire_trucks(test: &TestCtx) -> usize {
    use crate::transportation::VehicleKind;
    test.g
        .world
        .vehicles
        .values()
        .filter(|truck| matches!(truck.vehicle.kind, VehicleKind::Truck))
        .count()
}

#[test]
fn fire_module_snaps_pin_the_delivered_manifest() {
    // The table mirrors the Blender `modules/fire` manifest delivered 2026-12-08.
    use crate::map::{core_snaps, FIRE_CORE_SNAPS};
    assert_eq!(FIRE_CORE_SNAPS.len(), 3);
    assert_eq!(FIRE_CORE_SNAPS[0].name, "snap_right_01");
    assert_eq!(FIRE_CORE_SNAPS[0].pos, [10.0, 0.0]);
    assert_eq!(FIRE_CORE_SNAPS[0].yaw, 0);
    assert_eq!(FIRE_CORE_SNAPS[0].accepts, ["frontage", "wing"]);
    assert_eq!(FIRE_CORE_SNAPS[0].max_size, [10.0, 20.0]);
    assert_eq!(FIRE_CORE_SNAPS[1].name, "snap_left_01");
    assert_eq!(FIRE_CORE_SNAPS[1].pos, [-10.0, 0.0]);
    assert_eq!(FIRE_CORE_SNAPS[1].yaw, 180);
    assert_eq!(FIRE_CORE_SNAPS[1].accepts, ["wing"]);
    assert_eq!(FIRE_CORE_SNAPS[2].name, "snap_back_01");
    assert_eq!(FIRE_CORE_SNAPS[2].pos, [0.0, 10.0]);
    assert_eq!(FIRE_CORE_SNAPS[2].yaw, 90);
    assert_eq!(FIRE_CORE_SNAPS[2].accepts, ["yard", "wing"]);
    assert_eq!(core_snaps(ModuleKind::FireBay), FIRE_CORE_SNAPS);
    // The bay module is a 10×20 frontage module per the asset contract.
    assert_eq!(ModuleKind::FireBay.footprint(), [10.0, 20.0]);
    assert!(ModuleKind::FireBay.needs_frontage());
    assert_eq!(ModuleKind::FireBay.family(), "fire");
    assert_eq!(ModuleKind::FireBay.name(), "fire_mod_bay");
}

#[test]
fn the_module_claim_lands_outside_the_core_at_its_snap() {
    let (test, core) = fire_station_on_parking_loop();
    let building = test.g.map().get(core).unwrap().clone();
    let obb = module_obb(&building, ModuleKind::FireBay, 0).unwrap();
    let center = building.obb.center();
    // The manifest frame: front through the door, +x (right) a quarter turn counter-clockwise.
    let front = (building.door_pos.xy() - center).try_normalize().unwrap();
    let right = Vec2::new(-front.y, front.x);
    let expected = center + right * 15.0; // snap at 10 m + half of the 10 m depth
    assert!(
        obb.center().distance2(expected) < 1e-3,
        "module centre {:?} != {:?}",
        obb.center(),
        expected
    );
    // A 10×20 m claim that does not overlap the core it bolts onto.
    let [a, b, c, _] = obb.corners;
    assert!((b - a).mag2().sqrt() > 9.0);
    assert!((c - b).mag2().sqrt() > 9.0);
    assert!(!obb.expand(-0.05).intersects(&building.obb));
    // The left and back snaps refuse the frontage bay: the manifest accepts only wing there.
    assert!(module_obb(&building, ModuleKind::FireBay, 1).is_none());
    assert!(module_obb(&building, ModuleKind::FireBay, 2).is_none());
    assert!(module_obb(&building, ModuleKind::FireBay, 3).is_none());
}

#[test]
fn attach_commissions_a_bay_and_protects_the_claim() {
    let (mut test, core) = fire_station_on_parking_loop();
    let building = test.g.map().get(core).unwrap().clone();
    let trucks = fire_trucks(&test);
    let outcomes = outcomes(&mut test, &[attach(core, 0)]);
    assert!(outcomes.is_empty(), "{outcomes:?}");

    let list = modules(&test, core);
    assert_eq!(list.len(), 1);
    assert_eq!(list[0].kind, ModuleKind::FireBay);
    assert_eq!(list[0].snap, 0);
    assert_eq!(list[0].road, building.connected_road);
    assert_eq!(list[0].obb.corners, module_obb(&building, ModuleKind::FireBay, 0).unwrap().corners);

    // The sim effect: one more bay, one more truck on the frontage.
    assert_eq!(fire_trucks(&test), trucks + 1);
    // The claim is protected like a commissioned apron footprint.
    let map = test.g.map();
    assert!(map.service_apron_overlaps(&list[0].obb));
    assert!(map.building_overlaps(list[0].obb.expand(-0.05)));
}

#[test]
fn attach_is_refused_on_a_taken_snap_a_refusing_snap_and_a_foreign_core() {
    let (mut test, core) = fire_station_on_parking_loop();

    // The left and back snaps accept wings and yards, not the frontage bay.
    let refused = outcomes(&mut test, &[detach(core, 0), attach(core, 1)]);
    assert_eq!(
        refused,
        [("MapDetachModule", Rejection::MissingReference), ("MapAttachModule", Rejection::InvalidModule)],
        "{refused:?}"
    );
    let refused = outcomes(&mut test, &[attach(core, 2)]);
    assert_eq!(refused, [("MapAttachModule", Rejection::InvalidModule)], "{refused:?}");

    // The happy snap, then the same snap again: one module per snap point.
    assert!(outcomes(&mut test, &[attach(core, 0)]).is_empty());
    let refused = outcomes(&mut test, &[attach(core, 0)]);
    assert_eq!(refused, [("MapAttachModule", Rejection::InvalidModule)], "{refused:?}");

    // A missing core is a missing reference.
    let refused = outcomes(&mut test, &[attach(crate::map::BuildingID::default(), 0)]);
    assert_eq!(refused, [("MapAttachModule", Rejection::MissingReference)], "{refused:?}");
    assert_eq!(modules(&test, core).len(), 1);

    // A module bolts onto its family's core only: a house refuses it.
    let mut plain = TestCtx::new_fast();
    plain.build_roads(&[geom::vec3(80.0, 100.0, 0.0), geom::vec3(440.0, 100.0, 0.0)]);
    let house = plain.build_house_near(Vec2::new(140.0, 125.0));
    let refused = outcomes(&mut plain, &[attach(house, 0)]);
    assert_eq!(refused, [("MapAttachModule", Rejection::InvalidBuilding)], "{refused:?}");
}

#[test]
fn detach_returns_the_module_and_its_bay() {
    let (mut test, core) = fire_station_on_parking_loop();
    let trucks = fire_trucks(&test);
    assert!(outcomes(&mut test, &[attach(core, 0)]).is_empty());
    assert_eq!(fire_trucks(&test), trucks + 1);
    let obb = modules(&test, core)[0].obb;

    assert!(outcomes(&mut test, &[detach(core, 0)]).is_empty());
    assert!(modules(&test, core).is_empty());
    assert_eq!(fire_trucks(&test), trucks);
    // The ground claim is free again.
    assert!(!test.g.map().service_apron_overlaps(&obb));
    // An index beyond the list is a missing reference.
    let refused = outcomes(&mut test, &[detach(core, 0)]);
    assert_eq!(refused, [("MapDetachModule", Rejection::MissingReference)], "{refused:?}");
}

#[test]
fn attach_and_detach_journal_undo_and_redo() {
    let (mut test, core) = fire_station_on_parking_loop();
    let trucks = fire_trucks(&test);
    assert!(outcomes(&mut test, &[attach(core, 0)]).is_empty());
    assert_eq!(fire_trucks(&test), trucks + 1);
    let obb = modules(&test, core)[0].obb;

    assert!(outcomes(&mut test, &[WorldCommand::UndoConstruction]).is_empty());
    assert!(modules(&test, core).is_empty(), "undo must drop the module record");
    assert_eq!(fire_trucks(&test), trucks, "undo must release the module bay");
    assert!(!test.g.map().service_apron_overlaps(&obb), "undo must free the claim");

    assert!(outcomes(&mut test, &[WorldCommand::RedoConstruction]).is_empty());
    assert_eq!(modules(&test, core).len(), 1, "redo must re-add the module record");
    assert_eq!(fire_trucks(&test), trucks + 1, "redo must re-commission the bay");
    assert!(test.g.map().service_apron_overlaps(&obb), "redo must re-guard the claim");

    assert!(outcomes(&mut test, &[detach(core, 0)]).is_empty());
    assert!(outcomes(&mut test, &[WorldCommand::UndoConstruction]).is_empty());
    assert_eq!(modules(&test, core).len(), 1, "undo of a detach must restore the record");
    assert_eq!(fire_trucks(&test), trucks + 1, "undo of a detach must restore the bay");
}

#[test]
fn detach_is_refused_while_a_truck_is_out() {
    // The boarding fixture proves a live response: a unit carries a trip.
    let (mut test, station, _target, _crew) = super::p9_fire::staffed_fire_at_boarding();
    assert!(
        crate::services::fire::station_trips_out(&test.g, station),
        "the boarding fixture must hold a truck out"
    );
    let refused = outcomes(&mut test, &[detach(station, 0)]);
    assert_eq!(refused, [("MapDetachModule", Rejection::BusyConflict)], "{refused:?}");
    // A busy station also refuses new modules: the bay rule is all-or-nothing per edit.
    let refused = outcomes(&mut test, &[attach(station, 0)]);
    assert_eq!(refused, [("MapAttachModule", Rejection::BusyConflict)], "{refused:?}");
}

#[test]
fn moving_a_core_with_modules_is_refused() {
    let (mut test, core) = fire_station_on_parking_loop();
    assert!(outcomes(&mut test, &[attach(core, 0)]).is_empty());
    let move_command = WorldCommand::MoveBuilding {
        building: core,
        destination: crate::world_command::BuildingMove::Site {
            center: Vec2::ZERO,
            facing: Vec2::X,
            frontage: None,
        },
    };
    let refused = outcomes(&mut test, &[move_command]);
    assert_eq!(refused, [("MoveBuilding", Rejection::BuildingCannotMove)], "{refused:?}");
    assert_eq!(modules(&test, core).len(), 1);
}

#[test]
fn demolishing_the_core_forgets_its_modules() {
    let (mut test, core) = fire_station_on_parking_loop();
    assert!(outcomes(&mut test, &[attach(core, 0)]).is_empty());
    let obb = modules(&test, core)[0].obb;
    test.remove_fixture_building(core);
    assert!(
        test.g.read::<BuildingModules>().is_empty(),
        "the module record must die with its core"
    );
    assert!(
        !test.g.map().service_apron_overlaps(&obb),
        "the ground claim must be released with the core"
    );
}

#[test]
fn modules_survive_a_save() {
    let (mut test, core) = fire_station_on_parking_loop();
    assert!(outcomes(&mut test, &[attach(core, 0)]).is_empty());
    let bytes = test
        .g
        .encode_slot(common::saveload::SnapshotRevision::new(1))
        .unwrap()
        .into_snapshot_bytes();
    let loaded =
        Simulation::load_compressed_snapshot(&bytes, crate::MAX_SNAPSHOT_BYTES).unwrap();
    assert_eq!(
        *loaded.read::<BuildingModules>(),
        *test.g.read::<BuildingModules>()
    );
    let (mut expected, mut actual) = (test.g.hashes(), loaded.hashes());
    expected.remove("replay");
    actual.remove("replay");
    assert_eq!(actual, expected);
}

#[test]
fn a_save_without_modules_loads_with_none() {
    use common::saveload::{Bincode, Encoder};
    let (mut test, core) = fire_station_on_parking_loop();
    let empty = Bincode::encode(&BuildingModules::default()).unwrap();
    assert_eq!(
        test.g.hashes()["building_modules"],
        common::hash_u64(&empty),
        "a city that attached nothing saves the empty set"
    );
    assert!(outcomes(&mut test, &[attach(core, 0)]).is_empty());
    // An older save: the same city with the section taken out of its payload, loaded the way
    // a slot is (the registry fills in what an optional section lacks).
    let mut saved: crate::SimulationDeser =
        Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap();
    assert!(saved.res.remove("building_modules").is_some());
    let loaded = saved.into_sim().unwrap();
    assert!(loaded.read::<BuildingModules>().is_empty());
    assert_eq!(
        loaded.hashes()["building_modules"],
        common::hash_u64(&empty)
    );
}

#[test]
fn attach_is_refused_at_the_bay_cap() {
    if !super::in_prototype_fixture_process(
        module_path!(),
        "attach_is_refused_at_the_bay_cap",
    ) {
        return;
    }
    // Swap the registry only after the context initialised: a fresh TestCtx would reload the
    // base prototypes and drop the swap.
    let test = TestCtx::new_fast();
    // A four-bay station is already at MAX_FIRE_BAYS: a module bay cannot lift it past the cap.
    prototypes::test_prototypes(
        r#"
        package.path = "../base_mod/?.lua"
        require("data")
        for _, prototype in ipairs(data) do
            if prototype.name == "fire-station" then
                prototype.fleet.bays = 4
            end
        end
        "#,
    );
    let (mut test, core) =
        super::p9_fire::fire_station_on_parking_loop_with(test, 1);
    let refused = outcomes(&mut test, &[attach(core, 0)]);
    assert_eq!(refused, [("MapAttachModule", Rejection::InvalidModule)], "{refused:?}");
    assert!(modules(&test, core).is_empty());
}

#[test]
fn rejected_attach_leaves_the_station_unchanged() {
    // A refused attach must not touch the record, the fleet or the guards (finding 8).
    let (mut test, core) = fire_station_on_parking_loop();
    assert!(outcomes(&mut test, &[attach(core, 0)]).is_empty());
    let before = modules(&test, core);
    let claim = before[0].obb;
    let trucks = fire_trucks(&test);
    let keys_before: Vec<_> = test.g.map().service_frontage_keys().collect();

    // The same snap is now taken: the second attach is refused.
    let refused = outcomes(&mut test, &[attach(core, 0)]);
    assert_eq!(refused, [("MapAttachModule", Rejection::InvalidModule)], "{refused:?}");
    assert_eq!(modules(&test, core), before, "a refused attach must not change the record");
    assert_eq!(fire_trucks(&test), trucks, "a refused attach must not add a truck");
    assert!(test.g.map().service_apron_overlaps(&claim), "the claim stays guarded");
    let keys_after: Vec<_> = test.g.map().service_frontage_keys().collect();
    assert_eq!(keys_after, keys_before, "a refused attach must not change the guards");
}

#[test]
fn busy_detach_keeps_its_module() {
    // A station with a truck out refuses a detach before it touches the record, so an attached
    // module and its claim survive a refused busy detach (finding 8: busy detach WITH a module).
    let (mut test, station, _target, _crew) = super::p9_fire::staffed_fire_at_boarding();
    assert!(crate::services::fire::station_trips_out(&test.g, station));
    // Record a module the way a pre-dispatch attach would have left it on the station.
    let building = test.g.map().get(station).unwrap().clone();
    let obb = module_obb(&building, ModuleKind::FireBay, 0).unwrap();
    let module = AttachedModule {
        kind: ModuleKind::FireBay,
        snap: 0,
        obb,
        road: building.connected_road,
    };
    assert!(crate::map::modules::install(&mut test.g, station, module.clone()));
    assert_eq!(modules(&test, station), vec![module.clone()]);

    let refused = outcomes(&mut test, &[detach(station, 0)]);
    assert_eq!(refused, [("MapDetachModule", Rejection::BusyConflict)], "{refused:?}");
    // The refused detach left the record and its guard untouched.
    assert_eq!(modules(&test, station), vec![module]);
    assert!(test.g.map().service_apron_overlaps(&obb));
}
/// Review finding 2: the footprint guard is derived data, and nothing rebuilt it on load, so a
/// reloaded station had lost the claim on its module's ground. The guard must come back with
/// the records: the loaded module holds its claim exactly as the saved one did.
#[test]
fn loaded_module_keeps_its_ground_guard() {
    let (mut test, core) = fire_station_on_parking_loop();
    assert!(outcomes(&mut test, &[attach(core, 0)]).is_empty());
    let obb = modules(&test, core)[0].obb;
    let bytes = test
        .g
        .encode_slot(common::saveload::SnapshotRevision::new(1))
        .unwrap()
        .into_snapshot_bytes();
    let loaded =
        Simulation::load_compressed_snapshot(&bytes, crate::MAX_SNAPSHOT_BYTES).unwrap();
    assert!(
        loaded.map().service_apron_overlaps(&obb),
        "the loaded module must still hold its ground guard"
    );
    assert!(
        loaded
            .map()
            .service_frontage_keys()
            .any(|key| key.2 >= crate::map::MODULE_GUARD_SLOT_BASE),
        "the loaded module must keep its frontage guard slot"
    );
}

/// Reload a save with the module records replaced by hand-crafted ones.
fn reload_with_modules(
    test: &TestCtx,
    core: crate::map::BuildingID,
    bogus: Vec<AttachedModule>,
) -> Result<Simulation, crate::SaveLoadError> {
    use common::saveload::{Bincode, Encoder};
    let raw = Bincode::encode(&test.g).unwrap();
    let mut saved: crate::SimulationDeser = Bincode::decode(&raw).unwrap();
    let entries: std::collections::BTreeMap<crate::map::BuildingID, Vec<AttachedModule>> =
        bogus.into_iter().map(|m| (core, vec![m])).collect();
    let modules = BuildingModules::try_from(entries).unwrap();
    saved
        .res
        .insert("building_modules".to_string(), Bincode::encode(&modules).unwrap());
    saved.into_sim()
}

/// Review finding 2: a record whose footprint was not derived from its snap must refuse the
/// load instead of admitting an unbounded ground claim.
#[test]
fn a_module_footprint_not_derived_from_its_snap_refuses_the_load() {
    let (mut test, core) = fire_station_on_parking_loop();
    assert!(outcomes(&mut test, &[attach(core, 0)]).is_empty());
    let obb = modules(&test, core)[0].obb;
    let bogus = AttachedModule {
        kind: ModuleKind::FireBay,
        snap: 0,
        // The same snap, but the footprint slid far away: not what module_obb derives.
        obb: geom::OBB::new(
            geom::Vec2::new(obb.center().x + 500.0, obb.center().y),
            geom::Vec2::X,
            10.0,
            20.0,
        ),
        road: test.g.map().get(core).unwrap().connected_road,
    };
    assert!(
        reload_with_modules(&test, core, vec![bogus]).is_err(),
        "a footprint that is not derived from its snap must refuse the load"
    );
}

/// Review finding 2: a record pointing at a core that is not a fire station (or not a core at
/// all) must refuse the load.
#[test]
fn a_module_on_a_non_station_core_refuses_the_load() {
    let (mut test, core) = fire_station_on_parking_loop();
    use slotmapd::Key;
    let orphan = crate::map::BuildingID::null();
    let bogus = AttachedModule {
        kind: ModuleKind::FireBay,
        snap: 0,
        obb: module_obb(test.g.map().get(core).unwrap(), ModuleKind::FireBay, 0).unwrap(),
        road: test.g.map().get(core).unwrap().connected_road,
    };
    assert!(
        reload_with_modules(&test, orphan, vec![bogus]).is_err(),
        "a module on a core that does not exist must refuse the load"
    );
}
