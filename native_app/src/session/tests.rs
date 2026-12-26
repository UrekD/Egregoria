use super::*;
use crate::debug_gui::debug_window::DebugState;
use crate::gui::bulldozer::BulldozerState;
use crate::gui::follow::FollowEntity;
use crate::gui::overlays::{self, OverlayMode};
use crate::gui::roadbuild::{BuildState, RoadBuildResource};
use crate::gui::roadeditor::{IntersectionComponent, RoadEditorResource};
use crate::gui::specialbuilding::SpecialBuildingResource;
use crate::gui::terraforming::TerraformingResource;
use crate::gui::toolbox::transit::TransitTools;
use crate::gui::windows::load::LoadState;
use crate::gui::windows::transit_lines::PanelState;
use crate::gui::zoneedit::ZoneEditState;
use crate::gui::zoning::ZoningState;
use crate::gui::{
    ErrorTooltip, ExitState, InspectedBuilding, InspectedEntity, PotentialCommands, ToastState,
    Tool,
};
use crate::inputmap::{InputAction, InputMap};
use crate::rendering::immediate::{ImmediateDraw, ImmediateSound};
use crate::rendering::OrbitCamera;
use crate::uiworld::{ReceivedCommands, SaveLoadState, UiWorld};
use common::saveload::SlotId;
use engine::{AudioKind, InputContext, MouseButton};
use geom::{vec2, vec3, Camera, Color, Transform, Vec2, Vec3, OBB};
use prototypes::Money;
use scenarios::ScenarioCtx;
use simulation::map::{MapSubscriber, UpdateType};
use simulation::map_dynamic::{LineID, Transit, TransitLine, TransitStop};
use simulation::transportation::{spawn_driving_vehicle, VehicleKind};
use simulation::utils::scheduler::SeqSchedule;
use simulation::world_command::{WorldCommand, WorldCommands};
use simulation::{AnyEntity, Simulation, SimulationOptions, VehicleID};

#[test]
fn p9_recorded_p6_snapshot_warns_and_requires_new_slot() {
    use common::saveload::{Bincode, Encoder};

    scenarios::ensure_repo_root_cwd();
    crate::init::init();
    let root = std::env::temp_dir().join(format!("egregoria-p7-recorded-{}", std::process::id()));
    std::fs::create_dir(&root).unwrap();
    let slot = SlotId::new("old-recording").unwrap();
    let city = Simulation::new_game_with_replay(&simulation::NewGameOptions {
        terrain_chunks: 16,
        seed: 6042,
        ..simulation::NewGameOptions::default()
    })
    .unwrap();
    // The unwrapped snapshot encodes its version, world and resource payloads in that order.
    let (_, world, mut resources): (String, simulation::World, BTreeMap<String, Vec<u8>>) =
        Bincode::decode(&Bincode::encode(&city).unwrap()).unwrap();
    for name in [
        "service_incidents",
        "site_remnants",
        "fire_fleet",
        "passenger_journey_stats",
        "passenger_rail",
        "passenger_rail_refresh",
        "passenger_tram",
        "mode_costs",
        "removed_props",
        "closure_sweeps",
        "service_demand",
        "fleet_garbage",
        "fleet_health",
        "fleet_police",
        "demography",
        "job_tiers",
        "districts",
        "goals",
        "demand_p10",
        "citystats_p10",
        "income_snapshot",
    ] {
        assert!(resources.remove(name).is_some());
    }
    let registry = prototypes::prototypes().pre_fire_fingerprint();
    resources.insert("prototype_registry".into(), Bincode::encode(&registry).unwrap());
    resources.insert(
        "replay".into(),
        format!(r#"{{"version":"0.11.1","enabled":true,"registry":{registry},"commands":[]}}"#)
            .into_bytes(),
    );
    std::fs::write(
        root.join("old-recording.bc"),
        Bincode::encode(&("0.11.1", world, resources)).unwrap(),
    )
    .unwrap();
    let loaded = Simulation::load_from_slot(&root, &slot);
    std::fs::remove_dir_all(root).unwrap();
    let mut uiw = UiWorld::with_defaults();
    let camera = Camera::new(vec3(4000.0, 4000.0, 25.0), 1280.0, 720.0);
    uiw.insert(camera);
    uiw.insert(OrbitCamera::from_camera(camera));
    let city = install_world(&uiw, WorldReplacement::Snapshot(loaded.unwrap(), slot), 1);
    assert_eq!(city.get_tick(), 1);
    assert!(city.read::<simulation::Replay>().migrated_from_legacy_slot());
    assert_eq!(uiw.read::<SessionState>().city_name, "old-recording");
    assert!(uiw.read::<SessionState>().snapshot_slot().is_none());
    assert!(uiw
        .read::<SaveLoadState>()
        .notice
        .as_ref()
        .is_some_and(|(_, message)| {
            message.contains("Save to a new slot") && message.contains("Replay is unavailable")
        }));
}

#[test]
fn item1_migrated_city_can_create_new_save_roundtrip() {
    scenarios::ensure_repo_root_cwd();
    crate::init::init();
    let root = std::env::temp_dir().join(format!("egregoria-item1-{}", std::process::id()));
    std::fs::create_dir_all(&root).unwrap();

    // The repo's v0.15.1 recorded slot is a legacy (PreTram) snapshot: loading
    // it migrates the city and clears the session's slot.
    let source = SlotId::new("lesce").unwrap();
    let source_zip = root.join(format!("{}.zip", source.as_str()));
    let fixture = include_bytes!("../../../simulation/src/tests/fixtures/v0151-recorded-slot.zip");
    std::fs::write(&source_zip, fixture).unwrap();
    let original = std::fs::read(&source_zip).unwrap();

    let loaded = Simulation::load_from_slot(&root, &source).unwrap();
    assert!(loaded
        .read::<simulation::Replay>()
        .migrated_from_legacy_slot());

    let mut uiw = UiWorld::with_defaults();
    let camera = Camera::new(vec3(4000.0, 4000.0, 25.0), 1280.0, 720.0);
    uiw.insert(camera);
    uiw.insert(OrbitCamera::from_camera(camera));
    let city = install_world(&uiw, WorldReplacement::Snapshot(loaded, source.clone()), 1);

    // The first rendered frame unblocks interaction (see game_loop).
    uiw.write::<SessionState>().interaction_blocked = false;

    // A migrated city has no slot of its own, but it must still be allowed to
    // create a new save (Save As / autosave / save-and-exit).
    assert!(uiw.read::<SessionState>().snapshot_slot().is_none());
    assert!(
        can_save(&uiw),
        "migrated city must be able to create a new save"
    );

    // Edit the city so the round-trip proves the current state is captured.
    let before = city.hashes();
    city.write::<prototypes::GameTime>().tick.0 += 1;
    let edited = city.hashes();
    assert_ne!(edited, before, "the edit must change the saved state");

    // A migrated city may not overwrite the source slot it was imported from.
    let revision = snapshot_revision();
    assert!(city.save_to_slot(&root, &source, revision).is_err());

    // Save As a fresh slot, then reload it; it must equal the edited city.
    let dest = SlotId::new("lesce-saved").unwrap();
    city.save_to_slot(&root, &dest, revision).unwrap();
    let saved = Simulation::load_from_slot(&root, &dest).unwrap();
    assert_eq!(saved.hashes(), edited);

    // The source slot's bytes are untouched.
    assert_eq!(std::fs::read(&source_zip).unwrap(), original);

    std::fs::remove_dir_all(root).unwrap();
}

#[test]
fn item4_fully_legacy_autosave_rotation_allocates_fresh_target() {
    scenarios::ensure_repo_root_cwd();
    crate::init::init();
    let root = std::env::temp_dir().join(format!("egregoria-item4-{}", std::process::id()));
    std::fs::create_dir_all(&root).unwrap();

    // All three rotation slots hold legacy snapshots: the simulation gate
    // rejects publishing over them, so autosave must target something else.
    let blocked: Vec<SlotId> = (0..3u8).map(SlotId::autosave).collect();
    let mut legacy: Vec<(std::path::PathBuf, Vec<u8>)> = Vec::new();
    for slot in &blocked {
        let paths = saveload::slot_paths(&root, slot).unwrap();
        std::fs::write(&paths.zip, b"legacy-original").unwrap();
        legacy.push((paths.zip, b"legacy-original".to_vec()));
    }

    let session = SessionState {
        migrated: true,
        ..Default::default()
    };
    let target = autosave_target(&session, 0, &blocked, &root).unwrap();
    assert_eq!(
        target,
        SlotId::autosave(3),
        "fresh target past the legacy series"
    );

    // After the first publish, later autosaves reuse the recovery slot.
    let session = SessionState {
        migrated: true,
        autosave_recovery: Some(SlotId::autosave(3)),
        ..Default::default()
    };
    assert_eq!(
        autosave_target(&session, 1, &blocked, &root).unwrap(),
        SlotId::autosave(3)
    );

    // If the recovery slot itself turns legacy, extend the series past it.
    let paths = saveload::slot_paths(&root, &SlotId::autosave(3)).unwrap();
    std::fs::write(&paths.zip, b"legacy-original").unwrap();
    let mut blocked2 = blocked.clone();
    blocked2.push(SlotId::autosave(3));
    assert_eq!(
        autosave_target(&session, 1, &blocked2, &root).unwrap(),
        SlotId::autosave(4)
    );

    // An ordinary session honors the same blocklist and takes the first free
    // stem after the occupied/blocked rotation.
    let session = SessionState::default();
    assert_eq!(
        autosave_target(&session, 2, &blocked, &root).unwrap(),
        SlotId::autosave(4)
    );

    // Legacy originals are untouched.
    for (path, bytes) in legacy {
        assert_eq!(std::fs::read(&path).unwrap(), bytes);
    }

    std::fs::remove_dir_all(root).unwrap();
}

#[test]
fn p01_ordinary_autosave_honors_blocked_rotation() {
    scenarios::ensure_repo_root_cwd();
    crate::init::init();
    let root = std::env::temp_dir().join(format!("egregoria-p01-ordinary-{0}", std::process::id()));
    std::fs::create_dir_all(&root).unwrap();
    let blocked_slot = SlotId::autosave(0);
    let blocked_paths = saveload::slot_paths(&root, &blocked_slot).unwrap();
    std::fs::write(&blocked_paths.zip, b"blocked-original").unwrap();
    let blocked = vec![blocked_slot.clone()];

    // An ordinary (non-migrated) session must honor the same blocklist as a
    // migrated city and use the next eligible rotation slot.
    let session = SessionState::default();
    assert_eq!(
        autosave_target(&session, 0, &blocked, &root).unwrap(),
        SlotId::autosave(1)
    );
    assert_eq!(
        std::fs::read(&blocked_paths.zip).unwrap(),
        b"blocked-original"
    );

    std::fs::remove_dir_all(root).unwrap();
}

#[test]
fn p01_autosave_target_fails_closed_on_unreadable_existing_snapshot() {
    scenarios::ensure_repo_root_cwd();
    crate::init::init();
    let root =
        std::env::temp_dir().join(format!("egregoria-p01-inspection-{0}", std::process::id()));
    std::fs::create_dir_all(&root).unwrap();
    let slot = SlotId::autosave(0);
    let paths = saveload::slot_paths(&root, &slot).unwrap();
    std::fs::write(&paths.zip, b"not-a-save-snapshot").unwrap();

    // The catalog has not inspected this new file yet. Target selection must
    // not treat an unreadable existing snapshot as safely replaceable.
    let session = SessionState::default();
    assert!(autosave_target(&session, 0, &[], &root).is_err());

    std::fs::remove_dir_all(root).unwrap();
}

#[test]
fn item1_f2_loadable_legacy_rotation_slots_stay_protected_before_and_after_adoption() {
    scenarios::ensure_repo_root_cwd();
    crate::init::init();
    let root = std::env::temp_dir().join(format!("egregoria-item1-f2-{}", std::process::id()));
    std::fs::create_dir_all(&root).unwrap();
    // Three REAL v0.15.1 snapshots fill the rotation slots.
    let fixture: &[u8] =
        include_bytes!("../../../simulation/src/tests/fixtures/v0151-recorded-slot.zip");
    for n in 0..3u8 {
        let paths = saveload::slot_paths(&root, &SlotId::autosave(n)).unwrap();
        std::fs::write(&paths.zip, fixture).unwrap();
    }

    // Discovery: v0.15.1 is LOAD-compatible, so it never enters a
    // compatibility-only blocked list.
    let slots = discover_slots(&root).unwrap();
    assert_eq!(slots.len(), 3);
    assert!(slots
        .iter()
        .all(|(_, status)| *status == SlotCompatibility::Compatible));

    // Overwrite eligibility is tracked separately from load compatibility:
    // the migration gate refuses to publish over any of the three originals.
    let mut session = SessionState {
        migrated: true,
        ..Default::default()
    };
    session.update_slot_catalog(Ok(slots));
    let blocked = autosave_blocklist(&session);
    for n in 0..3u8 {
        assert!(
            blocked.contains(&SlotId::autosave(n)),
            "autosave_{n} must be blocked"
        );
    }
    // A fresh session keeps rotating: compatibility-only blocking stays empty.
    assert!(autosave_blocklist(&SessionState::default()).is_empty());
    assert_eq!(
        autosave_target(&session, 0, &blocked, &root).unwrap(),
        SlotId::autosave(3)
    );

    // Timed autosave publication BEFORE Save As adoption: the loaded migrated
    // city may publish only into the fresh slot, never over an original.
    let sim = Simulation::load_from_slot(&root, &SlotId::autosave(0)).unwrap();
    assert!(sim.read::<simulation::Replay>().migrated_city());
    assert!(sim
        .encode_slot(snapshot_revision())
        .unwrap()
        .publish(&root, &SlotId::autosave(0))
        .is_err());
    let target = autosave_target(&session, 1, &blocked, &root).unwrap();
    sim.encode_slot(snapshot_revision())
        .unwrap()
        .publish(&root, &target)
        .unwrap();
    // apply_save_result records where the migrated series landed.
    let mut session = SessionState {
        migrated: true,
        autosave_recovery: Some(target.clone()),
        ..Default::default()
    };
    session.update_slot_catalog(Ok(discover_slots(&root).unwrap()));
    assert_eq!(
        autosave_target(&session, 2, &autosave_blocklist(&session), &root).unwrap(),
        target
    );
    for n in 0..3u8 {
        let paths = saveload::slot_paths(&root, &SlotId::autosave(n)).unwrap();
        assert_eq!(
            std::fs::read(&paths.zip).unwrap(),
            fixture,
            "autosave_{n} original was modified"
        );
    }

    // AFTER Save As adoption: reloading the adopted city keeps the migration
    // status, so the next autosave still avoids the legacy rotation.
    let adopted = SlotId::new("adopted-city").unwrap();
    sim.encode_slot(snapshot_revision())
        .unwrap()
        .publish(&root, &adopted)
        .unwrap();
    let reloaded = Simulation::load_from_slot(&root, &adopted).unwrap();
    let mut uiw = UiWorld::with_defaults();
    let camera = Camera::new(vec3(4000.0, 4000.0, 25.0), 1280.0, 720.0);
    uiw.insert(camera);
    uiw.insert(OrbitCamera::from_camera(camera));
    install_world(&uiw, WorldReplacement::Snapshot(reloaded, adopted), 1);
    assert!(
        uiw.read::<SessionState>().migrated,
        "migration status must persist across Save As"
    );
    for n in 0..3u8 {
        let paths = saveload::slot_paths(&root, &SlotId::autosave(n)).unwrap();
        assert_eq!(
            std::fs::read(&paths.zip).unwrap(),
            fixture,
            "autosave_{n} original was modified after adoption"
        );
    }
    std::fs::remove_dir_all(root).unwrap();
}

#[test]
fn item2_f2_world_replacement_clears_autosave_recovery() {
    scenarios::ensure_repo_root_cwd();
    crate::init::init();
    let root = std::env::temp_dir().join(format!("egregoria-item2-f2-{}", std::process::id()));
    std::fs::create_dir_all(&root).unwrap();
    let fixture: &[u8] =
        include_bytes!("../../../simulation/src/tests/fixtures/v0151-recorded-slot.zip");
    for n in 0..3u8 {
        let paths = saveload::slot_paths(&root, &SlotId::autosave(n)).unwrap();
        std::fs::write(&paths.zip, fixture).unwrap();
    }

    // First imported city publishes its recovery slot; the session remembers it.
    let first = Simulation::load_from_slot(&root, &SlotId::autosave(0)).unwrap();
    let mut uiw = UiWorld::with_defaults();
    let camera = Camera::new(vec3(4000.0, 4000.0, 25.0), 1280.0, 720.0);
    uiw.insert(camera);
    uiw.insert(OrbitCamera::from_camera(camera));
    install_world(&uiw, WorldReplacement::Snapshot(first, SlotId::autosave(0)), 1);
    let recovery = SlotId::autosave(3);
    let sim = Simulation::load_from_slot(&root, &SlotId::autosave(1)).unwrap();
    sim.encode_slot(snapshot_revision())
        .unwrap()
        .publish(&root, &recovery)
        .unwrap();
    let first_bytes = std::fs::read(saveload::slot_paths(&root, &recovery).unwrap().zip).unwrap();
    uiw.write::<SessionState>().autosave_recovery = Some(recovery.clone());

    // A second imported city replaces the world: the first city's recovery
    // target must not leak into the new session.
    let second = Simulation::load_from_slot(&root, &SlotId::autosave(2)).unwrap();
    install_world(&uiw, WorldReplacement::Snapshot(second, SlotId::autosave(2)), 2);
    uiw.write::<SessionState>()
        .update_slot_catalog(Ok(discover_slots(&root).unwrap()));
    let session = uiw.read::<SessionState>();
    assert!(
        session.autosave_recovery.is_none(),
        "world replacement must clear autosave_recovery"
    );
    let target = autosave_target(&session, 0, &autosave_blocklist(&session), &root).unwrap();
    assert_ne!(target, recovery, "second city must not target the first city's recovery");
    drop(session);
    let sim = Simulation::load_from_slot(&root, &SlotId::autosave(0)).unwrap();
    sim.encode_slot(snapshot_revision())
        .unwrap()
        .publish(&root, &target)
        .unwrap();
    assert_eq!(
        std::fs::read(saveload::slot_paths(&root, &recovery).unwrap().zip).unwrap(),
        first_bytes,
        "first city's recovery snapshot was overwritten"
    );
    std::fs::remove_dir_all(root).unwrap();
}

#[test]
fn item2_despawned_inspected_resident_cleared_before_dispatch() {
    scenarios::ensure_repo_root_cwd();
    crate::init::init();
    let sim = Simulation::new(false);
    let mut uiw = UiWorld::with_defaults();
    let camera = Camera::new(vec3(4000.0, 4000.0, 25.0), 1280.0, 720.0);
    uiw.insert(camera);
    uiw.insert(OrbitCamera::from_camera(camera));
    // Despawn between frames: the world no longer knows the selected resident.
    let ghost = simulation::HumanID::from(slotmapd::KeyData::from_ffi(1 << 20));
    assert!(sim.get(ghost).is_none());
    *uiw.write::<InspectedEntity>() = InspectedEntity {
        e: Some(AnyEntity::HumanID(ghost)),
        ..Default::default()
    };
    // The stale selection must be validated before tool dispatch instead of
    // panicking inside a tool system.
    crate::gui::run_ui_systems(&sim, &uiw);
    assert!(uiw.read::<InspectedEntity>().e.is_none());
}

#[test]
fn p4_world_replacement_clears_world_identity_and_requires_fresh_input() {
    fn world(fare: i64) -> (Simulation, LineID, VehicleID) {
        let mut sim = ScenarioCtx::new(SimulationOptions {
            terrain_size: 16,
            save_replay: false,
            ..SimulationOptions::LEGACY
        })
        .sim;
        let mut transit = sim.write::<Transit>();
        let stops = [10.0, 30.0].map(|x| {
            transit.stops.insert_with_key(|id| TransitStop {
                id,
                pos: vec3(x, 20.0, 0.0),
                dir: vec2(1.0, 0.0),
                walk_pos: vec3(x, 25.0, 0.0),
                berth: vec3(x, 20.0, 0.0),
            })
        });
        let line = transit.lines.insert_with_key(|id| TransitLine {
            id,
            stops: stops.to_vec(),
            fare: Money::new_bucks(fare),
            target_vehicles: 0,
            color: Color::BLUE,
            suspended: fare == 1,
        });
        drop(transit);
        let vehicle = spawn_driving_vehicle(
            &mut sim,
            VehicleKind::Car,
            Transform::new_dir(vec3(fare as f32 * 10.0, 30.0, 0.0), Vec3::X),
        )
        .unwrap();
        (sim, line, vehicle)
    }

    let (mut sim, line, vehicle) = world(1);
    let (replacement, next_line, next_vehicle) = world(2);
    assert_eq!(line, next_line);
    assert_eq!(vehicle, next_vehicle);
    assert_ne!(
        sim.get(vehicle).unwrap().trans.pos,
        replacement.get(vehicle).unwrap().trans.pos
    );
    crate::init::init();
    let mut uiw = UiWorld::with_defaults();
    let building = sim.map().buildings().keys().next().unwrap();
    let intersection = sim.map().intersections().keys().next().unwrap();
    assert!(replacement.map().buildings().contains_key(building));
    assert!(replacement.map().intersections().contains_key(intersection));
    let mut camera = Camera::new(vec3(4000.0, 4000.0, 25.0), 1280.0, 720.0);
    camera.update();
    uiw.insert(camera);
    uiw.insert(OrbitCamera::from_camera(camera));
    uiw.camera_mut().follow(vec3(1.0, 2.0, 3.0));
    uiw.write::<InputMap>()
        .build_input_tree(&mut uiw.write::<crate::inputmap::Bindings>());
    let entity = AnyEntity::VehicleID(vehicle);
    *uiw.write::<InspectedBuilding>() = InspectedBuilding {
        e: Some(building),
        dontclear: true,
    };
    *uiw.write::<InspectedEntity>() = InspectedEntity {
        e: Some(entity),
        dist2: 100.0,
        dontclear: true,
    };
    uiw.write::<FollowEntity>().0 = Some(entity);
    let quote = simulation::souls::demolition::demolition_quote(&sim, building).unwrap().quote;
    let cmd = WorldCommand::MapStartDemolition { site: building, quote };
    uiw.commands().push(cmd.clone());
    *uiw.write::<ReceivedCommands>() =
        ReceivedCommands::new(WorldCommands::from(vec![cmd.clone()]));
    uiw.write::<PotentialCommands>().set(cmd);
    *uiw.write::<ErrorTooltip>() = ErrorTooltip::new("old placement");
    *uiw.write::<Tool>() = Tool::RoadEditor;
    uiw.write::<RoadBuildResource>().build_state = BuildState::Start(sim.map().project(
        Vec3::ZERO,
        0.0,
        simulation::map::ProjectFilter::ALL,
    ));
    {
        let mut editor = uiw.write::<RoadEditorResource>();
        editor.inspect = Some(IntersectionComponent {
            id: intersection,
            light_policy: Default::default(),
            turn_policy: Default::default(),
        });
        editor.dirty = true;
    }
    uiw.write::<SpecialBuildingResource>().last_obb =
        Some(OBB::new(Vec2::ZERO, Vec2::X, 10.0, 10.0));
    uiw.write::<ImmediateDraw>()
        .circle(Vec3::ZERO, 1.0)
        .persistent();
    uiw.write::<ImmediateDraw>().circle(Vec3::ZERO, 1.0);
    uiw.write::<ImmediateSound>().play("old", AudioKind::Effect);
    *uiw.write::<ExitState>() = ExitState::Saving;
    let old_status = uiw.read::<SaveLoadState>().saving_status.clone();
    old_status.store(true, Ordering::SeqCst);
    let mut replay = simulation::Replay::default();
    replay.push(
        prototypes::Tick(sim.get_tick()),
        WorldCommand::Init(Box::new(SimulationOptions {
            terrain_size: simulation::NewGameOptions::MIN_TERRAIN_CHUNKS,
            ..SimulationOptions::LEGACY
        })),
    );
    let (_, replay) = Simulation::from_replay(replay);
    let mut save_load = uiw.write::<SaveLoadState>();
    save_load.please_save = true;
    save_load.replay = Some(replay);
    drop(save_load);
    uiw.write::<LoadState>().has_save = true;
    uiw.write::<GuiState>().last_save = Instant::now() - std::time::Duration::from_secs(90);
    uiw.write::<BulldozerState>().start_test_gesture();
    uiw.write::<ZoneEditState>().start_test_gesture();
    uiw.write::<ZoningState>().start_test_gesture();
    uiw.write::<TerraformingResource>().start_test_gesture();
    uiw.write::<DebugState>().connectivity = (
        Some(MapSubscriber::new(UpdateType::Road)),
        vec![vec![intersection]],
    );
    let old_line = sim.read::<Transit>().lines[line].clone();
    uiw.write::<TransitTools>()
        .seed_draft(line, &old_line.stops);
    uiw.write::<PanelState>().seed_edit(&old_line);
    sim.apply_commands([&WorldCommand::MapBuildHouse(Default::default())]);
    uiw.write::<ToastState>().track_test_world(&sim);
    assert!(!uiw.read::<ToastState>().world_state_is_clear());
    *uiw.write::<OverlayMode>() = OverlayMode::Power;
    overlays::draw(&sim, &uiw);
    overlays::view::bounds(&uiw.read::<Camera>(), &sim.map());
    assert!(!overlays::world_cache_is_clear());
    uiw.write::<ImmediateDraw>()
        .circle(Vec3::ZERO, 1.0)
        .persistent();

    #[derive(Default)]
    struct ResetGeneration(u64);
    uiw.insert(ResetGeneration::default());
    uiw.write::<WorldResetHooks>()
        .register(|world, generation| world.write::<ResetGeneration>().0 = generation);

    let mut pointer = InputContext::default();
    pointer.mouse.pressed.insert(MouseButton::Left);
    let mut input = uiw.write::<InputMap>();
    input.prepare_frame(&pointer, true, true);
    assert!(input.just_act.contains(&InputAction::Select));
    input.ray = Some(geom::Ray3 {
        from: Vec3::ZERO,
        dir: Vec3::Z,
    });
    input.unprojected = Some(Vec3::ZERO);
    input.unprojected_normal = Some(Vec3::Z);
    drop(input);

    *uiw.write::<NetworkState>() = NetworkState::Singleplayer(common::timestep::Timestep::new(
        std::time::Duration::from_secs(90),
    ));
    let mut schedule = SeqSchedule::default();
    let slot = SlotId::new("replacement").unwrap();
    let expected = replacement.hashes();
    let mut runtime_reset = false;
    apply_world_replacement(
        &uiw,
        &mut sim,
        &mut schedule,
        WorldReplacement::Snapshot(replacement, slot.clone()),
        |sim| {
            assert_eq!(sim.hashes(), expected);
            runtime_reset = true;
        },
    );

    assert!(runtime_reset);
    assert!(!schedule.times().is_empty());
    assert!(
        matches!(&*uiw.read::<NetworkState>(), NetworkState::Singleplayer(step)
        if step.period == common::timestep::debug_up_dt())
    );
    assert_eq!(uiw.read::<ResetGeneration>().0, 1);
    assert!(!old_status.load(Ordering::SeqCst));
    assert!(!uiw.read::<LoadState>().has_save);
    assert!(uiw.read::<SaveLoadState>().replay.is_none());
    assert!(uiw.read::<GuiState>().last_save.elapsed().as_secs() < 90);
    assert!(uiw.read::<DebugState>().connectivity.0.is_none());
    assert!(uiw.read::<DebugState>().connectivity.1.is_empty());
    assert!(uiw.read::<BulldozerState>().gesture_is_clear());
    assert!(uiw.read::<ZoneEditState>().gesture_is_clear());
    assert!(uiw.read::<ZoningState>().gesture_is_clear());
    assert!(uiw.read::<TerraformingResource>().gesture_is_clear());
    assert!(uiw.read::<ToastState>().world_state_is_clear());
    assert!(uiw.read::<TransitTools>().draft_is_clear());
    assert!(uiw.read::<PanelState>().is_clear());
    assert!(overlays::world_cache_is_clear());
    assert_eq!(sim.hashes(), expected);
    assert!(uiw.read::<InspectedBuilding>().e.is_none());
    assert!(!uiw.read::<InspectedBuilding>().dontclear);
    assert!(uiw.read::<InspectedEntity>().e.is_none());
    assert!(!uiw.read::<InspectedEntity>().dontclear);
    assert!(uiw.read::<FollowEntity>().0.is_none());
    assert!(uiw.commands().is_empty());
    assert_eq!(uiw.received_commands().iter().count(), 0);
    assert!(uiw.read::<PotentialCommands>().0.is_empty());
    assert!(uiw.read::<ErrorTooltip>().msg.is_none());
    assert!(matches!(*uiw.read::<Tool>(), Tool::Hand));
    assert!(matches!(
        uiw.read::<RoadBuildResource>().build_state,
        BuildState::Hover
    ));
    assert!(uiw.read::<RoadEditorResource>().inspect.is_none());
    assert!(!uiw.read::<RoadEditorResource>().dirty);
    assert!(uiw.read::<SpecialBuildingResource>().last_obb.is_none());
    assert!(uiw.read::<ImmediateDraw>().persistent_orders.is_empty());
    assert!(uiw.read::<ImmediateDraw>().orders.is_empty());
    assert!(uiw.read::<ImmediateSound>().orders.is_empty());
    assert!(matches!(*uiw.read::<ExitState>(), ExitState::NoExit));
    assert!(!uiw.read::<SaveLoadState>().please_save);
    assert_eq!(uiw.read::<SessionState>().active_slot.as_ref(), Some(&slot));
    assert_eq!(uiw.read::<SessionState>().generation, 1);
    assert!(!world_interaction(&uiw));
    assert_ne!(uiw.read::<Camera>().pos, vec3(1.0, 2.0, 3.0));

    let mut input = uiw.write::<InputMap>();
    assert!(input.ray.is_none());
    assert!(input.unprojected.is_none());
    assert!(input.unprojected_normal.is_none());
    input.prepare_frame(&pointer, true, true);
    assert!(!input.act.contains(&InputAction::Select));
    pointer.mouse.pressed.clear();
    input.observe_pointer_buttons(false);
    input.prepare_frame(&pointer, true, false);
    pointer.mouse.pressed.insert(MouseButton::Left);
    input.prepare_frame(&pointer, true, true);
    assert!(input.just_act.contains(&InputAction::Select));
    drop(input);

    // The panel normally drains commands when the toolbox next renders.
    uiw.write::<SessionState>().interaction_blocked = false;
    assert!(uiw
        .read::<GuiState>()
        .windows
        .update_transit_lines(&uiw, &sim)
        .is_none());
    assert!(uiw.commands().is_empty());
    assert_eq!(sim.read::<Transit>().lines[line].fare, Money::new_bucks(2));
}

#[test]
fn scale_t1_publication_gate_is_polled_for_new_generation() {
    let coordinator = save_coordinator::SaveCoordinator::default();
    let slot = SlotId::legacy();
    let permit = coordinator.request(0, &slot).unwrap();
    let (locked, ready) = std::sync::mpsc::channel();
    let (unlock, done) = std::sync::mpsc::channel();
    let job = std::thread::spawn({
        let coordinator = coordinator.clone();
        move || {
            coordinator.publish(&permit, || {
                locked.send(()).unwrap();
                done.recv_timeout(Duration::from_secs(5)).unwrap()
            })
        }
    });
    ready.recv_timeout(Duration::from_secs(5)).unwrap();
    assert!(!coordinator.try_swap(1));
    assert!(coordinator.request(0, &slot).is_none());
    unlock.send(()).unwrap();
    assert_eq!(job.join().unwrap(), Some(()));
    assert!(coordinator.try_swap(1));
    assert!(coordinator.request(0, &slot).is_none());
    assert!(coordinator.request(1, &slot).is_some());
}

#[test]
fn scale_t1_screen_transition_retains_staged_input() {
    scenarios::ensure_repo_root_cwd();
    crate::init::init();
    let uiw = UiWorld::with_defaults();
    uiw.commands()
        .push(WorldCommand::SpawnRandomCars { n_cars: 0 });
    assert!(set_screen(&uiw, SessionScreen::MainMenu));
    assert_eq!(uiw.commands().as_ref().len(), 1);
}

#[test]
fn p01_missing_catalog_cannot_forget_a_blocked_autosave() {
    let root = std::env::temp_dir().join(format!("p01-missing-{}", std::process::id()));
    let mut session = SessionState::default();
    session.update_slot_catalog(Err(io::Error::other("scan failed")));
    assert!(autosave_target(&session, 0, &autosave_blocklist(&session), &root).is_err());
}

#[test]
fn p01_reserved_rotation_stem_uses_free_fallback() {
    let root = std::env::temp_dir().join(format!("p01-reserved-{}", std::process::id()));
    std::fs::create_dir_all(&root).unwrap();
    let file = root.join("autosave_0.json");
    std::fs::write(&file, b"reserved").unwrap();
    assert_eq!(
        autosave_target(&SessionState::default(), 0, &[], &root).unwrap(),
        SlotId::autosave(1)
    );
    assert_eq!(std::fs::read(file).unwrap(), b"reserved");
    std::fs::remove_dir_all(root).unwrap();
}

#[test]
fn p01_blocked_turn_prefers_a_free_slot_to_an_occupied_neighbor() {
    scenarios::ensure_repo_root_cwd();
    crate::init::init();
    let root = std::env::temp_dir().join(format!("p01-turn-{}", random_seed()));
    let occupied = SlotId::autosave(1);
    let city = Simulation::new_with_options(SimulationOptions {
        terrain_size: 1,
        save_replay: false,
        ..SimulationOptions::LEGACY
    });
    city.save_to_slot(&root, &occupied, snapshot_revision())
        .unwrap();
    let mut session = SessionState::default();
    session.update_slot_catalog(discover_slots(&root));
    let blocked = [SlotId::autosave(0)];
    assert_eq!(
        autosave_target(&session, 0, &blocked, &root).unwrap(),
        SlotId::autosave(2)
    );
    assert_eq!(
        autosave_target(&session, 1, &blocked, &root).unwrap(),
        occupied
    );
    std::fs::remove_dir_all(root).unwrap();
}
