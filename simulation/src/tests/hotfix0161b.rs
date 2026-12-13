//! v0.16.1 hotfix-0161-b: save/replay determinism regressions.
//!
//! Each phase/test here maps to one item of PI-HOTFIX-0161-B. They were
//! red before the fix and are green after it.

use std::fs;

use common::saveload::{save_dir, set_save_dir, Bincode, CompressedBincode, Encoder};

use super::TestCtx;
use crate::{
    Replay, ReplayJson, SaveOutcome, Simulation, SimulationSer, SnapshotKind, SnapshotRevision,
};

/// Items 1, 2 and 6 — the three disk-backed save regressions. The save
/// directory is a process-wide one-shot setting (`set_save_dir`), so they
/// run as sequential phases over one directory, each phase owning its own
/// save slot.
#[test]
fn hotfix0161b_save_replay_disk_regressions() {
    let dir = std::env::temp_dir().join(format!("egr-hotfix0161b-disk-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    // Another test may have claimed the one-shot save dir first; work in
    // whichever directory actually won.
    set_save_dir(dir.clone()).ok();
    let dir = save_dir().to_path_buf();

    // ---- Item 1: an upgraded server on a legacy `world.zip` could never
    // persist — the migrated-city guard refuses the overwrite and the
    // failure was swallowed. The one-time migration must preserve the
    // original exactly once, publish a current working copy, verify it,
    // and let autosave resume.
    let test = TestCtx::new_fast();
    let replay = format!(
        r#"{{"version":"0.12.0+commands.2","enabled":true,"registry":{},"commands":[[1,{{"UnsupportedOldCommand":[]}}]]}}"#,
        crate::STOCK_PRE_FIRE_REGISTRY
    );
    let snapshot = super::p9_fire::pre_fire_snapshot(&test, &replay);
    let bytes = Bincode::encode(&SimulationSer {
        header: snapshot._header,
        world: &snapshot.world,
        res: snapshot.res,
    })
    .unwrap();
    let zip = CompressedBincode::filename("legacy");
    fs::write(&zip, CompressedBincode::compress(&bytes)).unwrap();
    let original = fs::read(&zip).unwrap();

    // Loading the legacy world succeeds; the replay is migrated in memory.
    let (city, message) = Simulation::load_or_new("legacy").unwrap();
    assert!(message.is_none());
    assert!(city.read::<Replay>().migrated_city());

    // The migrated-city guard still refuses to overwrite the legacy file,
    // and a refused save must not touch the original.
    assert!(!city.save_snapshot_and_replay("legacy").is_saved());
    assert_eq!(fs::read(&zip).unwrap(), original);

    // The one-time migration preserves the original exactly once and
    // publishes a current working copy in its place.
    city.migrate_legacy_save("legacy").unwrap();
    let legacy_backup = fs::read_dir(&dir)
        .unwrap()
        .filter_map(|entry| entry.ok())
        .map(|entry| entry.file_name().to_string_lossy().into_owned())
        .find(|name| name.starts_with("legacy.zip.") && name.ends_with(".bak"))
        .expect("the legacy snapshot must be preserved exactly once");
    assert_eq!(
        fs::read(dir.join(&legacy_backup)).unwrap(),
        original,
        "the legacy file must be preserved exactly once"
    );
    assert!(zip.exists(), "the working copy replaces the legacy file");

    // The working copy is current, loadable, and preserves the city.
    let reopened = Simulation::load_from_disk("legacy").unwrap();
    assert_eq!(reopened.hashes(), city.hashes());
    assert!(reopened.read::<Replay>().migrated_city());

    // Autosave now persists instead of failing forever.
    assert!(reopened.save_snapshot_and_replay("legacy").is_saved());

    // ---- Item 2: headless autosave used the unbounded legacy encoder, so
    // a city whose snapshot exceeded the restart reader's inflate limit
    // could replace a loadable save with a file the next start refuses
    // (backed up, fresh world). The bounded capture runs before any
    // replacement: at the exact wire limit the save is accepted, one byte
    // under it the save is refused and the previous save survives byte for
    // byte.
    let test = TestCtx::new_fast();
    let city = &test.g;
    let zip = CompressedBincode::filename("bounded");

    // Binary-search the exact wire limit: the smallest bounded limit that
    // still accepts the city's snapshot. Success is monotone in the limit.
    let mut low = 0usize;
    let mut high = crate::MAX_SNAPSHOT_BYTES;
    assert!(city
        .save_snapshot_and_replay_with_limit("bounded", high)
        .is_saved());
    while high - low > 1 {
        let mid = low + (high - low) / 2;
        if city
            .save_snapshot_and_replay_with_limit("bounded", mid)
            .is_saved()
        {
            high = mid;
        } else {
            low = mid;
        }
    }
    assert!(high > 0, "the city must have a nonzero snapshot");

    // The exact limit is accepted and the save reloads with the same city.
    assert!(city
        .save_snapshot_and_replay_with_limit("bounded", high)
        .is_saved());
    let published = fs::read(&zip).unwrap();
    let reopened = Simulation::load_from_disk("bounded").unwrap();
    assert_eq!(reopened.hashes(), city.hashes());

    // One byte under the required size is refused and the previous save
    // survives untouched.
    assert!(!city
        .save_snapshot_and_replay_with_limit("bounded", high - 1)
        .is_saved());
    assert_eq!(fs::read(&zip).unwrap(), published);
    let reopened = Simulation::load_from_disk("bounded").unwrap();
    assert_eq!(reopened.hashes(), city.hashes());

    // ---- Item 6: `load_or_new` matched load errors with a wildcard arm,
    // so an `IncompatibleReplay` snapshot hit `unreachable!()` instead of
    // surfacing the diagnostic. The match is now exhaustive: the diagnostic
    // is returned and the city is left untouched (no backup, no fresh
    // start).
    let test = TestCtx::new_fast();
    let replay = r#"{"version":"0.12.0+commands.1","enabled":false,"commands":[]}"#;
    let snapshot = super::p9_fire::pre_fire_snapshot(&test, replay);
    let bytes = Bincode::encode(&SimulationSer {
        header: snapshot._header,
        world: &snapshot.world,
        res: snapshot.res,
    })
    .unwrap();
    let zip = CompressedBincode::filename("incompat");
    fs::write(&zip, CompressedBincode::compress(&bytes)).unwrap();
    let original = fs::read(&zip).unwrap();

    let error = match Simulation::load_or_new("incompat") {
        Ok(_) => panic!("the incompatible replay should have been refused"),
        Err(error) => error,
    };
    assert!(error.contains("0.12.0+commands.1"), "{error}");
    assert!(error.contains("untouched"), "{error}");

    // The city is preserved: bytes unchanged, nothing backed up.
    assert_eq!(fs::read(&zip).unwrap(), original);
    let backups: Vec<String> = fs::read_dir(&dir)
        .unwrap()
        .filter_map(|entry| entry.ok())
        .map(|entry| entry.file_name().to_string_lossy().into_owned())
        .filter(|name| name.starts_with("incompat") && name.ends_with(".bak"))
        .collect();
    assert!(backups.is_empty(), "the save must be left untouched");
}

/// Item 3: a rejected map import staged on a copy of the world replaced the
/// live city, and the staged copy could not carry the session's Undo
/// history: during replay, Undo answered NoConstructionHistory while live
/// play kept the history. The shared admission decision keeps rejected
/// imports on the inline path for both drivers, so the replayed city
/// matches the live city: zone hashes and the Undo outcome.
#[test]
fn hotfix0161b_rejected_test_field_import_keeps_undo_outcome_live_vs_replay() {
    use crate::map::{Density, ZoneGrid, ZoneKind};
    use crate::world_command::{CommandOutcomes, WorldCommand, WorldCommands};
    use crate::{MapPreset, NewGameOptions};
    use geom::{vec2, Vec2, OBB};

    super::init_test_simulation();
    let mut live = Simulation::new_game_with_replay(&NewGameOptions {
        terrain_chunks: 16,
        preset: MapPreset::Waters,
        seed: 77,
        ..NewGameOptions::default()
    })
    .unwrap();

    let import = WorldCommand::MapLoadTestField {
        pos: Vec2::ZERO,
        size: 10,
        spacing: 1.0,
    };

    // The shared decision rejects the import on a configured-water map...
    assert!(matches!(
        crate::world_command::import_admission(&live.map(), &[import.clone()]),
        Some(crate::world_command::Rejection::WaterConfigured)
    ));
    // ...and the staging decision runs a fitting import inline, never on a
    // staged copy that could publish over the live city.
    let paint_probe = WorldCommand::ZonePaint {
        area: OBB::new(vec2(0.0, 0.0), Vec2::X, 8.0, 8.0),
        kind: Some(ZoneKind::Residential),
        density: Density::Low,
    };
    assert!(!crate::world_command::stages_map_import_as_background(&[
        (prototypes::Tick(1), paint_probe),
        (prototypes::Tick(1), import.clone()),
    ]));

    // Paint a dry patch, then attempt the rejected import.
    let dry = (0..16i32).find_map(|i| {
        let stamp = OBB::new(vec2(96.0 * i as f32, 96.0), Vec2::X, 32.0, 32.0);
        let cells = crate::map::ZoneGrid::eligible_paint_cells_with_land(
            &live.map(),
            &stamp,
            Some(ZoneKind::Residential),
            Density::Low,
            |_| true,
        )
        .ok()?;
        (!cells.cells().is_empty()).then_some(stamp)
    });
    let stamp = dry.expect("the waters map has a dry patch");
    let paint = WorldCommand::ZonePaint {
        area: stamp,
        kind: Some(ZoneKind::Residential),
        density: Density::Low,
    };
    let apply = |sim: &mut Simulation, cmd: &[WorldCommand]| {
        let mut batch = WorldCommands::from(cmd.to_vec());
        batch.track_construction(sim);
        sim.apply_commands(batch.iter());
    };
    apply(&mut live, &[paint]);
    assert!(!live.read::<ZoneGrid>().cells().is_empty());
    apply(&mut live, &[import.clone()]);
    assert_eq!(
        live.read::<CommandOutcomes>().rejections_for(0),
        &[(
            "MapLoadTestField",
            crate::world_command::Rejection::WaterConfigured
        )]
    );

    // Replay the same recorded batches: the city matches the live city.
    let replay = live.read::<Replay>().clone();
    let (mut playback, mut loader) = Simulation::try_from_replay(replay).unwrap();
    let mut schedule = Simulation::schedule();
    assert!(loader.advance_tick(&mut playback, &mut schedule));
    assert_eq!(live.hashes(), playback.hashes());

    // Undo on both sides: the same accepted outcome and the same cells.
    live.apply_commands([&WorldCommand::UndoConstruction]);
    playback.apply_commands([&WorldCommand::UndoConstruction]);
    assert!(live.read::<CommandOutcomes>().rejections_for(0).is_empty());
    assert!(playback
        .read::<CommandOutcomes>()
        .rejections_for(0)
        .is_empty());
    assert!(live.read::<ZoneGrid>().cells().is_empty());
    assert_eq!(
        playback.read::<ZoneGrid>().cells(),
        live.read::<ZoneGrid>().cells()
    );
}

/// Item 4: networked sessions strip local-only calendar edits from the
/// command queue; `WorldCommands::retain` is the shared filter.
#[test]
fn hotfix0161b_world_commands_retain_strips_calendar_edits() {
    use crate::world_command::WorldCommand;
    use prototypes::{DayTime, GameTime};

    let time = |day| {
        GameTime::new(
            DayTime {
                day,
                hour: 6,
                minute: 0,
                second: 0,
            }
            .tick(),
        )
    };
    let mut commands = crate::world_command::WorldCommands::from(vec![
        WorldCommand::SetGameTime(time(1)),
        WorldCommand::SetGameTime(time(2)),
    ]);
    commands.retain(|command| !matches!(command, WorldCommand::SetGameTime(_)));
    assert!(commands.as_ref().is_empty());
}
/// Item 2 (round f): every autosave was stamped snapshot revision 1 while
/// the replay sidecar stayed unrevisioned, so the paired replay reader
/// rejected the recording even though the city itself reopened. Each save
/// now publishes one fresh matching revision through the bounded slot
/// writer: the replay loads from disk after any number of saves, and a
/// sidecar whose revision does not match the snapshot header is refused.
#[test]
fn hotfix0161b_autosaved_snapshots_keep_their_replay_loadable() {
    let dir = std::env::temp_dir().join(format!("egr-hotfix0161b-rev-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    // Another test may have claimed the one-shot save dir first; the saves
    // land in whichever directory actually won.
    set_save_dir(dir).ok();

    let test = TestCtx::new_fast();
    let city = &test.g;
    city.write::<Replay>().enabled = true;

    // Two consecutive saves: each republishes the slot, and the paired
    // replay reader must load the recording after every save.
    for save in 1..=2 {
        assert!(
            city.save_snapshot_and_replay("revpair").is_saved(),
            "save {save}"
        );
        let loaded = Simulation::load_replay_from_disk("revpair")
            .unwrap_or_else(|| panic!("save {save}: the replay must load with its snapshot"));
        assert_eq!(
            loaded.command_count(),
            city.read::<Replay>().command_count()
        );
    }

    // The pair carries one real revision: the header's fresh revision, and
    // a stale sidecar revision is refused.
    let header = Simulation::read_slot_snapshot_header(
        &CompressedBincode::filename("revpair"),
        SnapshotKind::Zip,
    )
    .unwrap();
    let revision = header
        .revision
        .expect("the published snapshot carries a revision");
    assert_ne!(revision.get(), 1, "each save stamps a fresh revision");
    let sidecar = ReplayJson::filename("revpair_replay");
    let replay = city.read::<Replay>().clone();
    let mut file = fs::File::create(&sidecar).unwrap();
    ReplayJson::write_sidecar(&replay, SnapshotRevision::new(u128::MAX), &mut file).unwrap();
    assert!(
        Simulation::load_replay_from_disk("revpair").is_none(),
        "a stale sidecar revision must be refused"
    );
}

/// Item 1 (round f): migration moved the original save out of the startup
/// path before the bounded publication, so a size refusal stranded the
/// world: the next start found no save file and silently created a fresh
/// city. Publication must refuse before the original leaves the startup
/// path, and the restart must load the original world.
#[test]
fn hotfix0161b_failed_migration_publication_keeps_the_original() {
    let dir = std::env::temp_dir().join(format!("egr-hotfix0161b-failpub-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    set_save_dir(dir).ok();

    let test = TestCtx::new_fast();
    let replay = format!(
        r#"{{"version":"0.12.0+commands.2","enabled":true,"registry":{},"commands":[[1,{{"UnsupportedOldCommand":[]}}]]}}"#,
        crate::STOCK_PRE_FIRE_REGISTRY
    );
    let snapshot = super::p9_fire::pre_fire_snapshot(&test, &replay);
    let bytes = Bincode::encode(&SimulationSer {
        header: snapshot._header,
        world: &snapshot.world,
        res: snapshot.res,
    })
    .unwrap();
    let zip = CompressedBincode::filename("failedpub");
    fs::write(&zip, CompressedBincode::compress(&bytes)).unwrap();
    let original = fs::read(&zip).unwrap();

    let (city, message) = Simulation::load_or_new("failedpub").unwrap();
    assert!(message.is_none());
    assert!(city.read::<Replay>().migrated_city());

    // A one-byte capture limit refuses the publication. The refusal must
    // happen before the original leaves the startup path.
    assert!(
        city.migrate_legacy_save_with_limit("failedpub", 1).is_err(),
        "the one-byte limit must refuse the publication"
    );
    assert!(
        zip.exists(),
        "the original save must survive a refused publication"
    );
    assert_eq!(
        fs::read(&zip).unwrap(),
        original,
        "the original save must be byte-for-byte intact"
    );

    // The restart loads the original world, not a fresh city.
    let (restarted, message) = Simulation::load_or_new("failedpub").unwrap();
    assert!(
        message.is_none(),
        "restart must load the original world: {message:?}"
    );
    assert_eq!(restarted.hashes(), city.hashes());
}

/// HOTFIX-B-f2 item 4: a sidecar (replay) write failure must not leave the
/// new snapshot paired with a stale replay while the save claims the
/// previous save is unchanged. With the sidecar obstructed, the save must
/// fail before the snapshot publishes and keep the published pair intact.
#[test]
fn hotfix0161b_sidecar_failure_keeps_the_previous_pair() {
    let dir = std::env::temp_dir().join(format!("egr-hotfix0161b-sidecar-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    set_save_dir(dir).ok();

    let test = TestCtx::new_fast();
    let replay = format!(
        r#"{{"version":"0.12.0+commands.2","enabled":true,"registry":{},"commands":[[1,{{"UnsupportedOldCommand":[]}}]]}}"#,
        crate::STOCK_PRE_FIRE_REGISTRY
    );
    let snapshot = super::p9_fire::pre_fire_snapshot(&test, &replay);
    let bytes = Bincode::encode(&SimulationSer {
        header: snapshot._header,
        world: &snapshot.world,
        res: snapshot.res,
    })
    .unwrap();
    let zip = CompressedBincode::filename("sidecarrow");
    fs::write(&zip, CompressedBincode::compress(&bytes)).unwrap();

    let (city, message) = Simulation::load_or_new("sidecarrow").unwrap();
    assert!(message.is_none());
    city.migrate_legacy_save("sidecarrow").unwrap();
    let published = fs::read(&zip).unwrap();
    // The legacy replay was disabled during migration; enable it so the
    // save takes the sidecar path this regression targets.
    city.write::<Replay>().enabled = true;

    // Block the sidecar publication: a directory at its path makes every
    // write to it fail.
    let sidecar = ReplayJson::filename("sidecarrow_replay");
    fs::remove_file(&sidecar).ok();
    fs::create_dir(&sidecar).unwrap();

    assert!(
        !city.save_snapshot_and_replay("sidecarrow").is_saved(),
        "a failed sidecar must fail the save"
    );
    assert_eq!(
        fs::read(&zip).unwrap(),
        published,
        "the published snapshot must stay intact when the sidecar fails"
    );
}

/// A migrated legacy city with replay enabled and one baseline save already
/// on disk. The returned context owns the city; the slot is `save`.
fn legacy_sidecar_city(save: &str) -> TestCtx {
    let mut test = TestCtx::new_fast();
    let replay = format!(
        r#"{{"version":"0.12.0+commands.2","enabled":true,"registry":{},"commands":[[1,{{"UnsupportedOldCommand":[]}}]]}}"#,
        crate::STOCK_PRE_FIRE_REGISTRY
    );
    let snapshot = super::p9_fire::pre_fire_snapshot(&test, &replay);
    let bytes = Bincode::encode(&SimulationSer {
        header: snapshot._header,
        world: &snapshot.world,
        res: snapshot.res,
    })
    .unwrap();
    let zip = CompressedBincode::filename(save);
    fs::write(&zip, CompressedBincode::compress(&bytes)).unwrap();
    let (city, message) = Simulation::load_or_new(save).unwrap();
    assert!(message.is_none());
    test.g = city;
    test.g.migrate_legacy_save(save).unwrap();
    test.g.write::<Replay>().enabled = true;
    assert!(test.g.save_snapshot_and_replay(save).is_saved());
    test
}

/// HOTFIX-B-f3 items 1–2: once a rename has succeeded it is never rolled
/// back. A post-rename durability failure keeps the published files visible
/// and reports *uncertain* durability instead of claiming the previous save
/// is unchanged; only a pre-rename failure leaves the previous save intact.
///
/// The three durability scenarios run as sequential phases over one directory
/// because the save dir and the fault seam are both process-wide settings
/// (parallel tests would race on them). Each phase counts the injected
/// fault's invocations so none of them can pass vacuously.
#[test]
fn hotfix0161b_post_commit_durability_keeps_a_matching_pair() {
    use common::saveload::set_directory_sync_fault;
    use std::os::unix::fs::PermissionsExt;
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::sync::Arc;

    let dir = std::env::temp_dir().join(format!("egr-hb-f3-dur-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    // Another test may have claimed the one-shot save dir first; work in
    // whichever directory actually won.
    set_save_dir(dir).ok();
    let _dir = save_dir().to_path_buf();

    // ---- Phase 1: the ZIP rename commits, then its directory sync fails.
    // The new snapshot and the sidecar published with it both stay visible
    // (a matching pair) and the save reports uncertain durability.
    let save = format!("unczip-{}", std::process::id());
    let test = legacy_sidecar_city(&save);
    let city = &test.g;
    let zip = CompressedBincode::filename(&save);
    let sidecar = ReplayJson::filename(&format!("{save}_replay"));
    let baseline_zip = fs::read(&zip).unwrap();
    let baseline_sidecar = fs::read(&sidecar).unwrap();

    let zip_file = zip.file_name().unwrap().to_owned();
    let fired = Arc::new(AtomicUsize::new(0));
    let counter = fired.clone();
    let fault = move |path: &std::path::Path| -> std::io::Result<()> {
        if path.file_name() == Some(zip_file.as_os_str()) {
            counter.fetch_add(1, Ordering::SeqCst);
            Err(std::io::Error::other("injected directory sync failure"))
        } else {
            Ok(())
        }
    };
    set_directory_sync_fault(Some(Arc::new(fault)));
    let outcome = city.save_snapshot_and_replay(&save);
    set_directory_sync_fault(None);

    assert!(
        fired.load(Ordering::SeqCst) >= 1,
        "the injected ZIP sync fault never fired"
    );
    assert_eq!(
        outcome,
        SaveOutcome::SavedDurabilityUncertain,
        "a committed ZIP rename is never rolled back; report uncertain durability"
    );
    assert_ne!(
        fs::read(&zip).unwrap(),
        baseline_zip,
        "a committed rename is never rolled back: the new snapshot must stay visible"
    );
    assert_ne!(
        fs::read(&sidecar).unwrap(),
        baseline_sidecar,
        "the sidecar published with the new snapshot must stay visible too"
    );
    assert!(
        Simulation::load_replay_from_disk(&save).is_some(),
        "after a post-rename sync failure the pair on disk must match \
         (both sides are the new state)"
    );

    // ---- Phase 2: the sidecar rename commits, then its directory sync
    // fails. The new sidecar stays visible and the ZIP still publishes behind
    // it, so the pair on disk is the new one again; the save reports
    // uncertain durability rather than "the previous save is unchanged".
    let save = format!("uncside-{}", std::process::id());
    let test = legacy_sidecar_city(&save);
    let city = &test.g;
    let zip = CompressedBincode::filename(&save);
    let sidecar = ReplayJson::filename(&format!("{save}_replay"));
    let baseline_zip = fs::read(&zip).unwrap();
    let baseline_sidecar = fs::read(&sidecar).unwrap();

    let sidecar_file = sidecar.file_name().unwrap().to_owned();
    let fired = Arc::new(AtomicUsize::new(0));
    let counter = fired.clone();
    let fault = move |path: &std::path::Path| -> std::io::Result<()> {
        if path.file_name() == Some(sidecar_file.as_os_str()) {
            counter.fetch_add(1, Ordering::SeqCst);
            Err(std::io::Error::other("injected directory sync failure"))
        } else {
            Ok(())
        }
    };
    set_directory_sync_fault(Some(Arc::new(fault)));
    let outcome = city.save_snapshot_and_replay(&save);
    set_directory_sync_fault(None);

    assert!(
        fired.load(Ordering::SeqCst) >= 1,
        "the injected sidecar sync fault never fired"
    );
    assert_eq!(
        outcome,
        SaveOutcome::SavedDurabilityUncertain,
        "a committed sidecar rename is never rolled back; report uncertain durability"
    );
    assert_ne!(
        fs::read(&sidecar).unwrap(),
        baseline_sidecar,
        "the committed sidecar must stay visible"
    );
    assert_ne!(
        fs::read(&zip).unwrap(),
        baseline_zip,
        "the snapshot published behind an uncertain sidecar must stay visible"
    );
    assert!(
        Simulation::load_replay_from_disk(&save).is_some(),
        "after a post-rename sidecar failure the pair on disk must match \
         (both sides are the new state)"
    );

    // ---- Phase 3: an unreadable previous replay aborts the save *before*
    // anything is replaced, even when a later step would also fail. Only a
    // `NotFound` previous replay may proceed without it.
    let save = format!("lostrep-{}", std::process::id());
    let test = legacy_sidecar_city(&save);
    let city = &test.g;
    let zip = CompressedBincode::filename(&save);
    let sidecar = ReplayJson::filename(&format!("{save}_replay"));
    let baseline_zip = fs::read(&zip).unwrap();
    let published_sidecar = fs::read(&sidecar).unwrap();

    // Make the previous replay unreadable, and arm a snapshot fault the old
    // code reached only after it had already destroyed the previous one.
    fs::set_permissions(&sidecar, fs::Permissions::from_mode(0o000)).unwrap();
    let zip_file = zip.file_name().unwrap().to_owned();
    let fired = Arc::new(AtomicUsize::new(0));
    let counter = fired.clone();
    let fault = move |path: &std::path::Path| -> std::io::Result<()> {
        if path.file_name() == Some(zip_file.as_os_str()) {
            counter.fetch_add(1, Ordering::SeqCst);
            Err(std::io::Error::other("injected directory sync failure"))
        } else {
            Ok(())
        }
    };
    set_directory_sync_fault(Some(Arc::new(fault)));
    let outcome = city.save_snapshot_and_replay(&save);
    set_directory_sync_fault(None);
    fs::set_permissions(&sidecar, fs::Permissions::from_mode(0o644)).unwrap();

    assert_eq!(
        fired.load(Ordering::SeqCst),
        0,
        "the save must abort at the replay-read gate before any replacement"
    );
    assert_eq!(
        outcome,
        SaveOutcome::Refused,
        "an unreadable previous replay must abort the save"
    );
    assert_eq!(
        fs::read(&sidecar).expect("the original replay must still be present"),
        published_sidecar,
        "the unreadable previous replay must be untouched, not replaced"
    );
    assert_eq!(
        fs::read(&zip).unwrap(),
        baseline_zip,
        "the snapshot must be untouched when the save aborted on the replay read"
    );

    // ---- Phase 4 (item 4): a durability failure *after* the migration's
    // atomic replacement restores the preserved original, so the next start
    // still loads the legacy world instead of a fresh city.
    let save = format!("migpost-{}", std::process::id());
    let mut test = TestCtx::new_fast();
    let replay = format!(
        r#"{{"version":"0.12.0+commands.2","enabled":true,"registry":{},"commands":[[1,{{"UnsupportedOldCommand":[]}}]]}}"#,
        crate::STOCK_PRE_FIRE_REGISTRY
    );
    let snapshot = super::p9_fire::pre_fire_snapshot(&test, &replay);
    let bytes = Bincode::encode(&SimulationSer {
        header: snapshot._header,
        world: &snapshot.world,
        res: snapshot.res,
    })
    .unwrap();
    let zip = CompressedBincode::filename(&save);
    fs::write(&zip, CompressedBincode::compress(&bytes)).unwrap();
    let original = fs::read(&zip).unwrap();
    let (city, message) = Simulation::load_or_new(&save).unwrap();
    assert!(message.is_none());
    assert!(city.read::<Replay>().migrated_city());
    test.g = city;

    // Fire exactly once: the first post-rename sync is the migration's own
    // publication; the restore write that follows must not be blocked again.
    let zip_file = zip.file_name().unwrap().to_owned();
    let fired = Arc::new(AtomicUsize::new(0));
    let counter = fired.clone();
    let fault = move |path: &std::path::Path| -> std::io::Result<()> {
        if path.file_name() == Some(zip_file.as_os_str())
            && counter.fetch_add(1, Ordering::SeqCst) == 0
        {
            Err(std::io::Error::other("injected directory sync failure"))
        } else {
            Ok(())
        }
    };
    set_directory_sync_fault(Some(Arc::new(fault)));
    let migrated = test.g.migrate_legacy_save(&save);
    set_directory_sync_fault(None);

    assert!(
        fired.load(Ordering::SeqCst) >= 1,
        "the injected post-replacement fault never fired"
    );
    assert!(
        migrated.is_err(),
        "a post-replacement durability failure must fail the migration"
    );
    assert_eq!(
        fs::read(&zip).unwrap(),
        original,
        "the preserved original must be restored after the failure"
    );
    let (restarted, message) = Simulation::load_or_new(&save).unwrap();
    assert!(
        message.is_none(),
        "restart must load the original world: {message:?}"
    );
    assert_eq!(restarted.hashes(), test.g.hashes());
}
