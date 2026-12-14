//! PI-COMPAT-P0.2: disk and sidecar publication regressions.
//!
//! Adapted from `hotfix-0161-b@1be6b263 S/tests/hotfix0161b.rs`, ported
//! selectively per the audit's "do not merge B wholesale" ruling: only the
//! bounded writer, fault tests and refusal handling, no migration logic.
//! Each test verifies both the returned status and the actual files.

use std::fs;

use common::saveload::{save_dir, set_save_dir, Bincode, CompressedBincode, Encoder};

use super::TestCtx;
use crate::{Simulation, SimulationSer};

/// Claim a private save directory. The setting is a process-wide one-shot,
/// so fall back to whichever directory actually won and give each test its
/// own save name inside it.
fn claim_save_dir(tag: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("egr-compat-p02-{tag}-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    set_save_dir(dir).ok();
    save_dir().to_path_buf()
}

/// P1 "headless refusal can panic": a recognized old snapshot whose embedded
/// recording cannot drive this build must be refused with an explicit
/// untouched-file error — never `unreachable!()`, never a backup, never a
/// fresh world started on top of it.
#[test]
fn compat_p02_incompatible_embedded_replay_is_refused_untouched() {
    let dir = claim_save_dir("incompat");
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
