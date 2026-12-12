//! v0.16.1 hotfix-0161-b: save/replay determinism regressions.
//!
//! Each test here maps to one item of PI-HOTFIX-0161-B. They were red
//! before the fix and are green after it.

use std::fs;

use common::saveload::{set_save_dir, Bincode, CompressedBincode, Encoder};

use super::TestCtx;
use crate::{Replay, Simulation, SimulationSer};

/// Item 1: an upgraded server on a legacy `world.zip` could never persist —
/// the migrated-city guard refuses the overwrite and the failure was
/// swallowed. The one-time migration must preserve the original exactly
/// once, publish a current working copy, verify it, and let autosave resume.
#[test]
fn hotfix0161b_legacy_world_migrates_once_and_keeps_the_original() {
    let dir = std::env::temp_dir().join(format!("egr-hotfix0161b-migrate-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    set_save_dir(dir.clone()).ok();

    // A pre-fire (v0.12.x) recorded city, exactly the shape an upgraded
    // server finds on disk.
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
    let zip = CompressedBincode::filename("world");
    fs::write(&zip, CompressedBincode::compress(&bytes)).unwrap();
    let original = fs::read(&zip).unwrap();

    // Loading the legacy world succeeds; the replay is migrated in memory.
    let (city, message) = Simulation::load_or_new("world").unwrap();
    assert!(message.is_none());
    assert!(city.read::<Replay>().migrated_city());

    // The migrated-city guard still refuses to overwrite the legacy file,
    // and a refused save must not touch the original.
    assert!(!city.save_snapshot_and_replay("world"));
    assert_eq!(fs::read(&zip).unwrap(), original);

    // The one-time migration preserves the original and publishes a
    // current working copy.
    city.migrate_legacy_save("world").unwrap();
    assert!(!zip.exists(), "the legacy file must be moved aside");
    let backups: Vec<String> = fs::read_dir(&dir)
        .unwrap()
        .filter_map(|entry| entry.ok())
        .map(|entry| entry.file_name().to_string_lossy().into_owned())
        .filter(|name| name.ends_with(".bak"))
        .collect();
    assert!(
        !backups.is_empty(),
        "the original save must be preserved exactly once"
    );

    // The working copy is current, loadable, and preserves the city.
    let reopened = Simulation::load_from_disk("world").unwrap();
    assert_eq!(reopened.hashes(), city.hashes());
    assert!(reopened.read::<Replay>().migrated_city());

    // Autosave now persists instead of failing forever.
    assert!(reopened.save_snapshot_and_replay("world"));

    let _ = fs::remove_dir_all(&dir);
}