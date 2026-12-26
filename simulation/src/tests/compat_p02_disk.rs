//! PI-COMPAT-P0.2: disk and sidecar publication regressions.
//!
//! Adapted from `hotfix-0161-b@1be6b263 S/tests/hotfix0161b.rs`, ported
//! selectively per the audit's "do not merge B wholesale" ruling: only the
//! bounded writer, fault tests and refusal handling, no migration logic.
//! Each test verifies both the returned status and the actual files.

use super::TestCtx;
use crate::utils::replay::ReplayJson;
use crate::{
    Replay, SaveLoadError, SaveOutcome, SavePhase, Simulation, SimulationSer, SnapshotKind,
    SnapshotRevision,
};
use common::saveload::{
    faults::{during, Operation::*},
    save_dir, set_save_dir, slot_paths, AtomicWriteError, Bincode, CompressedBincode, Encoder,
    SlotId, SlotPaths,
};
use std::fs;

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

/// Enable the context's recording with the live registry fingerprint and
/// publish one baseline save of `save`.
fn record_baseline(test: &mut TestCtx, save: &str) {
    {
        let mut replay = test.g.write::<Replay>();
        replay.enabled = true;
        replay.registry = Some(prototypes::prototypes().fingerprint());
    }
    assert_eq!(test.g.save_snapshot_and_replay(save), SaveOutcome::Saved);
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
    let mut snapshot: crate::SimulationDeser =
        Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap();
    snapshot
        .res
        .insert("replay".into(), replay.as_bytes().to_vec());
    let bytes = Bincode::encode(&SimulationSer {
        header: snapshot._header,
        world: &snapshot.world,
        res: snapshot.res,
    })
    .unwrap();
    let zip = CompressedBincode::filename("incompat");
    fs::write(&zip, CompressedBincode::compress(&bytes)).unwrap();
    let original = fs::read(&zip).unwrap();
    let replay = ReplayJson::filename("incompat_replay");
    fs::write(&replay, b"preserved recording").unwrap();

    let error = match Simulation::load_or_new("incompat") {
        Ok(_) => panic!("the incompatible replay should have been refused"),
        Err(error) => error,
    };
    assert!(error.contains("0.12.0+commands.1"), "{error}");
    assert!(error.contains("untouched"), "{error}");

    // The city is preserved: bytes unchanged, nothing backed up.
    assert_eq!(fs::read(&zip).unwrap(), original);
    assert_eq!(fs::read(&replay).unwrap(), b"preserved recording");
    let backups: Vec<String> = fs::read_dir(&dir)
        .unwrap()
        .filter_map(|entry| entry.ok())
        .map(|entry| entry.file_name().to_string_lossy().into_owned())
        .filter(|name| name.starts_with("incompat") && name.ends_with(".bak"))
        .collect();
    assert!(backups.is_empty(), "the save must be left untouched");
}

/// P0.2 "publication status and replay ownership can disagree": a disk save
/// must report failure when its replay sidecar cannot be published, and must
/// not leave the previous snapshot replaced. Red on the legacy writer: the
/// sidecar write result was ignored and the unbounded snapshot was already
/// replaced by the time the sidecar failed.
#[test]
fn compat_p02_sidecar_failure_fails_the_save() {
    let _dir = claim_save_dir("sidecarfail");
    let mut test = TestCtx::new_fast();
    record_baseline(&mut test, "p02sidecar");
    let city = &test.g;

    let save = "p02sidecar";
    let zip = CompressedBincode::filename(save);
    let published = fs::read(&zip).unwrap();
    assert!(
        Simulation::load_replay_from_disk(save).is_some(),
        "the baseline sidecar must load"
    );

    // Block the sidecar publication: a directory at its path fails every
    // write to it.
    let sidecar = ReplayJson::filename(&format!("{save}_replay"));
    fs::remove_file(&sidecar).unwrap();
    fs::create_dir(&sidecar).unwrap();

    let saved = city.save_snapshot_and_replay(save);
    assert!(!saved.is_saved(), "a failed sidecar must fail the save");
    assert_eq!(saved, SaveOutcome::Refused);
    assert_eq!(
        fs::read(&zip).unwrap(),
        published,
        "the published snapshot must stay intact when the sidecar fails"
    );
}

/// P0.2 bounded writer: the disk save must use the bounded slot encoder, so
/// a city too large for the restart reader's inflate limit is refused before
/// anything is replaced instead of stranding the world. At the exact wire
/// limit the save is accepted; one byte under it the save is refused and the
/// previous save survives byte for byte.
#[test]
fn compat_p02_bounded_save_refuses_before_replacing() {
    let dir = claim_save_dir("bounded");
    let mut test = TestCtx::new_fast();
    let save = "p02bounded";
    record_baseline(&mut test, save);
    let city = &test.g;
    let paths = slot_paths(&dir, &SlotId::new(save).unwrap()).unwrap();
    let before = pair(&paths);
    let high = CompressedBincode::decompress(&before[0]).unwrap().len();
    assert!(high > 0);
    assert_eq!(
        city.save_snapshot_and_replay_with_limit(save, high),
        SaveOutcome::Saved
    );
    let published = pair(&paths);
    assert_ne!(before, published);
    assert_eq!(
        CompressedBincode::decompress(&published[0]).unwrap().len(),
        high
    );
    assert_pair(city, &paths);
    let reopened = Simulation::load_from_disk(save).unwrap();
    assert_eq!(reopened.hashes(), city.hashes());

    // One byte under the required size is refused and the previous save
    // survives untouched.
    assert!(!city
        .save_snapshot_and_replay_with_limit(save, high - 1)
        .is_saved());
    assert_eq!(pair(&paths), published);
    let reopened = Simulation::load_from_disk(save).unwrap();
    assert_eq!(reopened.hashes(), city.hashes());
}

/// P0.2 "publication status and replay ownership can disagree": consecutive
/// saves must stamp one fresh shared revision into the pair, the replay must
/// load after every save, and a stale sidecar revision must be refused.
#[test]
fn compat_p02_two_saves_carry_distinct_matching_revisions() {
    let dir = claim_save_dir("revpair");
    let mut test = TestCtx::new_fast();
    record_baseline(&mut test, "p02revpair");
    let city = &test.g;
    let save = "p02revpair";

    // Two consecutive saves: each republishes the pair, and the paired
    // replay reader must load the recording after every save.
    let mut revisions = Vec::new();
    let paths = slot_paths(&dir, &SlotId::new(save).unwrap()).unwrap();
    let prior = pair(&paths);
    for i in 1..=2 {
        assert!(city.save_snapshot_and_replay(save).is_saved(), "save {i}");
        revisions.push(assert_pair(city, &paths));
        let loaded = Simulation::load_replay_from_disk(save)
            .unwrap_or_else(|| panic!("save {i}: the replay must load with its snapshot"));
        assert_eq!(
            loaded.command_count(),
            city.read::<Replay>().command_count()
        );
    }

    assert_ne!(revisions[0], revisions[1]);
    let current = pair(&paths);
    fs::write(&paths.replay, &prior[1]).unwrap();
    assert!(Simulation::load_replay_from_disk(save).is_none());
    assert_eq!(fs::read(&paths.zip).unwrap(), current[0]);
    assert_eq!(fs::read(&paths.replay).unwrap(), prior[1]);
    // The pair carries one real revision: the header's fresh revision, and
    // a stale sidecar revision is refused.
    let header = Simulation::read_slot_snapshot_header(
        &CompressedBincode::filename(save),
        SnapshotKind::Zip,
    )
    .unwrap();
    let revision = header
        .revision
        .expect("the published snapshot carries a revision");
    assert_ne!(revision.get(), 1, "each save stamps a fresh revision");
    let sidecar = ReplayJson::filename(&format!("{save}_replay"));
    let replay = city.read::<Replay>().clone();
    let mut file = fs::File::create(&sidecar).unwrap();
    ReplayJson::write_sidecar(&replay, SnapshotRevision::new(u128::MAX), &mut file).unwrap();
    assert!(
        Simulation::load_replay_from_disk(save).is_none(),
        "a stale sidecar revision must be refused"
    );
}

/// P0.2: disabling the recording must remove the stale sidecar, so the next
/// start cannot pair the new snapshot with a previous city's recording.
#[test]
fn compat_p02_disabled_recording_removes_the_sidecar() {
    let _dir = claim_save_dir("recoff");
    let mut test = TestCtx::new_fast();
    record_baseline(&mut test, "p02recoff");
    let city = &test.g;
    let save = "p02recoff";
    let sidecar = ReplayJson::filename(&format!("{save}_replay"));
    assert!(sidecar.exists(), "the baseline sidecar must be present");

    test.g.write::<Replay>().enabled = false;
    assert!(city.save_snapshot_and_replay(save).is_saved());
    assert!(
        !sidecar.exists(),
        "disabling the recording must remove the stale sidecar"
    );
    assert!(Simulation::load_replay_from_disk(save).is_none());
}

fn pair(paths: &SlotPaths) -> [Vec<u8>; 2] {
    [&paths.zip, &paths.replay].map(|p| fs::read(p).unwrap())
}

fn assert_pair(city: &Simulation, paths: &SlotPaths) -> SnapshotRevision {
    let revision = Simulation::read_slot_snapshot_header(&paths.zip, SnapshotKind::Zip)
        .unwrap()
        .revision
        .unwrap();
    assert_ne!(revision.get(), 0);
    assert_eq!(
        pair(paths),
        [
            city.encode_slot(revision).unwrap().into_snapshot_bytes(),
            ReplayJson::encode_sidecar(&city.read::<Replay>(), revision).unwrap()
        ]
    );
    revision
}

fn recorded(save: &str) -> (TestCtx, SlotPaths) {
    let root = claim_save_dir(save);
    let mut test = TestCtx::new_fast();
    record_baseline(&mut test, save);
    let paths = slot_paths(&root, &SlotId::new(save).unwrap()).unwrap();
    (test, paths)
}

#[test]
fn disk_zip_rename_keeps_the_previous_pair() {
    let save = "p02ziprename";
    let (test, paths) = recorded(save);
    let before = pair(&paths);
    let result = during(&[(Rename, &paths.zip)], || {
        test.g.save_snapshot_and_replay(save)
    });
    assert_eq!(result, SaveOutcome::Refused);
    assert!(pair(&paths) == before, "refusal changed the pair");
    assert!(Simulation::load_replay_from_disk(save).is_some());
}

#[test]
fn disk_replay_rename_failure_reports_partial_publication() {
    let save = "p02replayrename";
    let (test, paths) = recorded(save);
    let before = pair(&paths);
    let result = during(&[(Rename, &paths.replay)], || {
        test.g.save_snapshot_and_replay(save)
    });
    assert_eq!(
        result,
        SaveOutcome::PartiallySaved {
            snapshot_uncertain: false
        }
    );
    assert_ne!(pair(&paths)[0], before[0]);
    assert_eq!(pair(&paths)[1], before[1]);
    assert!(Simulation::load_replay_from_disk(save).is_none());
    assert_eq!(
        Simulation::load_from_disk(save).unwrap().hashes(),
        test.g.hashes()
    );
}

#[test]
fn disk_refuses_unreadable_snapshot_and_orphan_replay() {
    let save = "p02previous";
    let (test, paths) = recorded(save);
    fs::write(&paths.zip, b"unreadable").unwrap();
    let before = pair(&paths);
    assert_eq!(test.g.save_snapshot_and_replay(save), SaveOutcome::Refused);
    assert_eq!(pair(&paths), before);
    fs::remove_file(&paths.zip).unwrap();
    assert_eq!(test.g.save_snapshot_and_replay(save), SaveOutcome::Refused);
    assert_eq!(fs::read(&paths.replay).unwrap(), before[1]);
    assert!(!paths.zip.exists());
}

#[test]
fn disk_and_slot_preflight_replay_before_replacement_and_removal() {
    let save = "p02unreadable";
    let (test, paths) = recorded(save);
    let before = pair(&paths);
    for enabled in [true, false] {
        test.g.write::<Replay>().enabled = enabled;
        let result = during(&[(Read, &paths.replay)], || {
            test.g.save_snapshot_and_replay(save)
        });
        assert_eq!(result, SaveOutcome::Refused);
        assert_eq!(pair(&paths), before);
        let result = during(&[(Read, &paths.replay)], || {
            test.g.save_to_slot(
                save_dir(),
                &SlotId::new(save).unwrap(),
                SnapshotRevision::new(23),
            )
        });
        assert!(matches!(
            result,
            Err(SaveLoadError::SnapshotWrite(AtomicWriteError::PreCommit(_)))
        ));
        assert_eq!(pair(&paths), before);
        assert!(!paths.meta.exists());
    }
}

#[test]
fn disk_removal_failure_is_partial() {
    let save = "p02remove";
    let (test, paths) = recorded(save);
    let before = pair(&paths);
    test.g.write::<Replay>().enabled = false;
    let result = during(&[(Remove, &paths.replay)], || {
        test.g.save_snapshot_and_replay(save)
    });
    assert_eq!(
        result,
        SaveOutcome::PartiallySaved {
            snapshot_uncertain: false
        }
    );
    assert_eq!(pair(&paths)[1], before[1]);
    assert_ne!(pair(&paths)[0], before[0]);
    assert!(Simulation::load_replay_from_disk(save).is_none());
}

#[test]
fn compat_p02_post_commit_durability_keeps_a_matching_pair() {
    let save = "p02durable";
    let (test, paths) = recorded(save);
    for path in [&paths.zip, &paths.replay] {
        let before = pair(&paths);
        let outcome = during(&[(Sync, path)], || test.g.save_snapshot_and_replay(save));
        assert_eq!(
            outcome,
            SaveOutcome::SavedDurabilityUncertain {
                snapshot: path == &paths.zip,
                replay: path == &paths.replay
            }
        );
        assert_pair(&test.g, &paths);
        for (old, new) in before.iter().zip(pair(&paths)) {
            assert_ne!(old, &new);
        }
        assert!(Simulation::load_replay_from_disk(save).is_some());
    }
    test.g.write::<Replay>().enabled = false;
    let outcome = during(&[(Sync, &paths.zip)], || {
        test.g.save_snapshot_and_replay(save)
    });
    assert_eq!(
        outcome,
        SaveOutcome::SavedDurabilityUncertain {
            snapshot: true,
            replay: false
        }
    );
    assert!(!paths.replay.exists());
    test.g.write::<Replay>().enabled = true;
    assert_eq!(test.g.save_snapshot_and_replay(save), SaveOutcome::Saved);
    test.g.write::<Replay>().enabled = false;
    let outcome = during(&[(Sync, &paths.replay)], || {
        test.g.save_snapshot_and_replay(save)
    });
    assert_eq!(
        outcome,
        SaveOutcome::SavedDurabilityUncertain {
            snapshot: false,
            replay: true
        }
    );
    assert!(!paths.replay.exists());
}

#[test]
fn compat_p02_slot_publish_distinguishes_committed_from_durable() {
    let save = "p02slot";
    let (test, paths) = recorded(save);
    let id = SlotId::new(save).unwrap();
    let publish = |n| {
        test.g
            .save_to_slot(save_dir(), &id, SnapshotRevision::new(n))
    };
    publish(1).unwrap();
    for (n, path) in [(2, &paths.zip), (3, &paths.replay), (4, &paths.meta)] {
        let before = pair(&paths);
        let old_meta = fs::read(&paths.meta).unwrap();
        let phase = during(&[(Sync, path)], || publish(n)).unwrap();
        assert!(match phase {
            SavePhase::SnapshotNotDurable {
                replay: None,
                meta: None,
            } => n == 2,
            SavePhase::SidecarsNotDurable { replay, meta } => (replay, meta) == (n == 3, n == 4),
            _ => false,
        });
        assert!(
            Simulation::load_replay_from_slot(save_dir(), &id).is_ok(),
            "{phase:?}"
        );
        assert_eq!(assert_pair(&test.g, &paths), SnapshotRevision::new(n));
        for (old, new) in before.iter().zip(pair(&paths)) {
            assert_ne!(old, &new);
        }
        let meta = common::saveload::read_slot_meta(save_dir(), &id).unwrap();
        assert_eq!(meta.revision, Some(n));
        assert_ne!(fs::read(&paths.meta).unwrap(), old_meta);
        assert_eq!(
            fs::read(&paths.meta).unwrap(),
            common::saveload::JSONPretty::encode(&meta).unwrap()
        );
    }
}

#[test]
fn slot_rename_faults_preserve_only_uncommitted_members() {
    let save = "p02slotrename";
    let (test, paths) = recorded(save);
    let id = SlotId::new(save).unwrap();
    let publish = |n| {
        test.g
            .save_to_slot(save_dir(), &id, SnapshotRevision::new(n))
    };
    publish(1).unwrap();
    let before = pair(&paths);
    let meta = fs::read(&paths.meta).unwrap();
    let result = during(&[(Rename, &paths.zip)], || publish(2));
    assert!(matches!(
        result,
        Err(SaveLoadError::SnapshotWrite(AtomicWriteError::PreCommit(_)))
    ));
    assert_eq!(pair(&paths), before);
    assert_eq!(fs::read(&paths.meta).unwrap(), meta);
    let result = during(&[(Rename, &paths.meta), (Sync, &paths.replay)], || {
        publish(3)
    })
    .unwrap();
    assert!(matches!(
        result,
        SavePhase::SidecarsFailed {
            replay: Some(AtomicWriteError::PostCommitDurability(_)),
            meta: Some(AtomicWriteError::PreCommit(_))
        }
    ));
    assert_eq!(assert_pair(&test.g, &paths), SnapshotRevision::new(3));
    assert_eq!(fs::read(&paths.meta).unwrap(), meta);
    let replay = fs::read(&paths.replay).unwrap();
    let phase = during(&[(Rename, &paths.replay)], || publish(4)).unwrap();
    assert!(matches!(
        phase,
        SavePhase::SidecarsFailed {
            replay: Some(AtomicWriteError::PreCommit(_)),
            meta: None
        }
    ));
    assert_eq!(fs::read(&paths.replay).unwrap(), replay);
    assert_eq!(
        fs::read(&paths.zip).unwrap(),
        test.g
            .encode_slot(SnapshotRevision::new(4))
            .unwrap()
            .into_snapshot_bytes()
    );
    assert_ne!(fs::read(&paths.meta).unwrap(), meta);
    assert!(Simulation::load_replay_from_slot(save_dir(), &id).is_err());
}

#[test]
fn disk_cannot_publish_an_unloadable_embedded_recording() {
    let save = "p02embedded";
    let (test, paths) = recorded(save);
    let before = pair(&paths);
    test.g.write::<Replay>().registry = Some(0);
    assert_eq!(test.g.save_snapshot_and_replay(save), SaveOutcome::Refused);
    assert_eq!(pair(&paths), before);
    test.g.write::<Replay>().registry = None;
    assert_eq!(test.g.save_snapshot_and_replay(save), SaveOutcome::Saved);
    assert!(Simulation::load_from_disk(save).is_ok());
    assert!(Simulation::load_replay_from_disk(save).is_some());
}

#[test]
fn disk_unloadable_city_cannot_replace_the_last_working_save() {
    let save = "p02empty";
    let (test, paths) = recorded(save);
    let before = pair(&paths);
    let empty = Simulation::new(false);
    assert_eq!(empty.save_snapshot_and_replay(save), SaveOutcome::Refused);
    assert_eq!(pair(&paths), before);
    assert!(empty
        .save_to_slot(
            save_dir(),
            &SlotId::new(save).unwrap(),
            SnapshotRevision::new(2)
        )
        .is_err());
    assert_eq!(pair(&paths), before);
    assert!(!paths.meta.exists());
    let mut restored = Simulation::load_from_disk(save).unwrap();
    let mut original = test.g;
    for _ in 0..3 {
        restored.tick(&mut Simulation::schedule(), &[]);
        original.tick(&mut Simulation::schedule(), &[]);
        assert_eq!(original.hashes(), restored.hashes());
    }
}

#[test]
fn slot_reports_each_failure_even_after_zip_sync_failed() {
    let save = "p02mixed";
    let (test, paths) = recorded(save);
    let id = SlotId::new(save).unwrap();
    let publish = |n| {
        test.g
            .save_to_slot(save_dir(), &id, SnapshotRevision::new(n))
    };
    publish(1).unwrap();
    let before = pair(&paths);
    let meta = fs::read(&paths.meta).unwrap();
    let phase = during(
        &[
            (Sync, &paths.zip),
            (Rename, &paths.replay),
            (Sync, &paths.meta),
        ],
        || publish(2),
    )
    .unwrap();
    assert!(matches!(
        phase,
        SavePhase::SnapshotNotDurable {
            replay: Some(AtomicWriteError::PreCommit(_)),
            meta: Some(AtomicWriteError::PostCommitDurability(_))
        }
    ));
    assert_eq!(
        fs::read(&paths.zip).unwrap(),
        test.g
            .encode_slot(SnapshotRevision::new(2))
            .unwrap()
            .into_snapshot_bytes()
    );
    assert_eq!(fs::read(&paths.replay).unwrap(), before[1]);
    assert!(Simulation::load_replay_from_slot(save_dir(), &id).is_err());
    let published = common::saveload::read_slot_meta(save_dir(), &id).unwrap();
    assert_eq!(published.revision, Some(2));
    assert_ne!(fs::read(&paths.meta).unwrap(), meta);
    assert_eq!(
        fs::read(&paths.meta).unwrap(),
        common::saveload::JSONPretty::encode(&published).unwrap()
    );
    assert!(matches!(publish(3).unwrap(), SavePhase::Complete));
    assert_eq!(assert_pair(&test.g, &paths), SnapshotRevision::new(3));
}

#[cfg(unix)]
#[test]
fn disk_and_slot_never_replace_or_remove_a_linked_recording() {
    let save = "p02linked";
    let (test, paths) = recorded(save);
    let before = pair(&paths);
    let target = paths.replay.with_extension("original");
    fs::rename(&paths.replay, &target).unwrap();
    std::os::unix::fs::symlink(&target, &paths.replay).unwrap();
    for enabled in [true, false] {
        test.g.write::<Replay>().enabled = enabled;
        assert_eq!(test.g.save_snapshot_and_replay(save), SaveOutcome::Refused);
        assert!(test
            .g
            .save_to_slot(
                save_dir(),
                &SlotId::new(save).unwrap(),
                SnapshotRevision::new(2)
            )
            .is_err());
        assert_eq!(fs::read_link(&paths.replay).unwrap(), target);
        assert_eq!(pair(&paths), before);
        assert!(!paths.meta.exists());
    }
}

#[test]
fn polish_append_at_snapshot_limit_is_retryable() {
    let limit = 8;
    let appended = [0; 9];
    let result = crate::read_snapshot_bytes(&appended[..], limit as u64, limit);
    assert!(
        matches!(result, Err(SaveLoadError::SnapshotChanged)),
        "{result:?}"
    );
    assert!(matches!(
        crate::read_snapshot_bytes(&appended[..], appended.len() as u64, limit),
        Err(SaveLoadError::SnapshotTooLarge { limit: 8 })
    ));
    assert_eq!(
        crate::read_snapshot_bytes(&appended[..limit], limit as u64, limit).unwrap(),
        appended[..limit]
    );
}

#[test]
fn polish_changed_snapshot_refuses_startup_backup() {
    let save = "p02changing";
    let (test, paths) = recorded(save);
    let before = pair(&paths);
    fs::write(&paths.meta, b"preserve").unwrap();
    let result = Simulation::finish_startup(save, Err(SaveLoadError::SnapshotChanged));
    assert!(matches!(result, Err(ref message) if message.contains("retry")));
    assert_eq!(pair(&paths), before);
    assert_eq!(fs::read(&paths.meta).unwrap(), b"preserve");
    let (reopened, message) = Simulation::load_or_new(save).unwrap();
    assert!(message.is_none());
    assert_eq!(reopened.hashes(), test.g.hashes());
}

#[test]
fn polish_large_plain_header_read_failure_is_retryable() {
    let path = claim_save_dir("prefix").join("p02prefix.bc");
    // A write-only file allows metadata and seek but fails the prefix read.
    let file = fs::File::create(&path).unwrap();
    file.set_len(crate::MAX_SNAPSHOT_BYTES as u64 + 1).unwrap();
    let result = crate::read_snapshot(file, SnapshotKind::Bc);
    fs::remove_file(path).unwrap();
    assert!(
        matches!(result, Err(SaveLoadError::Io(_))),
        "{:?}",
        result.err()
    );
}

#[test]
fn identity_refuses_corrupt_family_and_can_resume_at_a_fresh_name() {
    let dir = claim_save_dir("recover");
    let _test = TestCtx::new_fast();
    let save = "p02recover";
    let p = slot_paths(&dir, &SlotId::new(save).unwrap()).unwrap();
    let files = [&p.zip, &p.bc, &p.replay, &p.meta];
    for (n, path) in files.iter().enumerate() {
        fs::write(path, [n as u8; 8]).unwrap();
    }
    assert!(Simulation::load_or_new(save)
        .err()
        .unwrap()
        .contains("untouched"));
    let save = "p02fresh";
    let (mut city, recovery) = Simulation::load_or_new(save).unwrap();
    assert!(recovery.is_none());
    city.tick(&mut Simulation::schedule(), &[]);
    assert_eq!(city.save_snapshot_and_replay(save), SaveOutcome::Saved);
    let (reopened, message) = Simulation::load_or_new(save).unwrap();
    assert!(message.is_none());
    assert_eq!(reopened.hashes(), city.hashes());
    for (n, path) in files.iter().enumerate() {
        assert_eq!(
            fs::read(path).unwrap(),
            [n as u8; 8]
        );
    }
}

#[test]
fn fix_recovery_refuses_orphans_and_remaining_obstructions() {
    let dir = claim_save_dir("orphaned");
    let _test = TestCtx::new_fast();
    let save = "p02orphaned";
    let p = slot_paths(&dir, &SlotId::new(save).unwrap()).unwrap();
    for path in [&p.replay, &p.meta] {
        fs::write(path, b"preserve").unwrap();
        let error = Simulation::load_or_new(save)
            .err()
            .expect("orphan blocks saving");
        assert!(
            error.contains(&path.display().to_string()) && error.contains("move"),
            "{error}"
        );
        assert_eq!(fs::read(path).unwrap(), b"preserve");
        fs::remove_file(path).unwrap();
    }
    fs::create_dir(&p.meta).unwrap();
    fs::write(&p.zip, b"broken").unwrap();
    let error = Simulation::load_or_new(save)
        .err()
        .expect("directory still blocks saving");
    assert!(error.contains(&p.zip.display().to_string()), "{error}");
    assert_eq!(fs::read(&p.zip).unwrap(), b"broken");
    assert!(p.meta.is_dir());
}

#[test]
fn fix_prior_file_is_bounded_even_when_inflated_city_is_small() {
    let save = "p02priorlimit";
    let (test, paths) = recorded(save);
    let before = pair(&paths);
    let plain = CompressedBincode::decompress(&before[0]).unwrap();
    for (path, prefix, limit) in [
        (&paths.zip, &before[0], crate::MAX_SNAPSHOT_FILE_BYTES),
        (&paths.bc, &plain, crate::MAX_SNAPSHOT_BYTES),
    ] {
        fs::write(path, prefix).unwrap();
        let file = fs::OpenOptions::new().write(true).open(path).unwrap();
        let len = limit as u64 + 1;
        file.set_len(len).unwrap();
        drop(file);
        assert_eq!(test.g.save_snapshot_and_replay(save), SaveOutcome::Refused);
        assert!(matches!(
            Simulation::load_from_disk(save),
            Err(SaveLoadError::SnapshotTooLarge { limit: actual }) if actual == limit
        ));
        assert_eq!(fs::read(&paths.replay).unwrap(), before[1]);
        assert_eq!(fs::metadata(path).unwrap().len(), len);
        let mut file = fs::File::open(path).unwrap();
        let mut bytes = vec![0; prefix.len()];
        std::io::Read::read_exact(&mut file, &mut bytes).unwrap();
        assert_eq!(&bytes, prefix);
        let mut block = [0; 65536];
        loop {
            let n = std::io::Read::read(&mut file, &mut block).unwrap();
            if n == 0 {
                break;
            }
            assert!(block[..n].iter().all(|&b| b == 0));
        }
        drop(file);
        fs::remove_file(path).unwrap();
    }
}

#[test]
fn fix_first_raw_save_must_restart() {
    let dir = claim_save_dir("vacant");
    let _test = TestCtx::new_fast();
    let save = "p02vacant";
    let paths = slot_paths(&dir, &SlotId::new(save).unwrap()).unwrap();
    assert_eq!(
        Simulation::new(false).save_snapshot_and_replay(save),
        SaveOutcome::Refused
    );
    assert!(!paths.zip.exists() && !paths.replay.exists());
}

#[test]
fn fix_first_slot_save_must_restart_before_permit() {
    let dir = claim_save_dir("firstslot");
    let _test = TestCtx::new_fast();
    let slot = SlotId::new("p02firstslot").unwrap();
    let paths = slot_paths(&dir, &slot).unwrap();
    let mut acquired = false;
    let result = Simulation::new(false)
        .encode_slot(SnapshotRevision::new(1))
        .unwrap()
        .publish_with_gate(&dir, &slot, || {
            acquired = true;
            Some(())
        });
    assert!(matches!(result, Some(Err(_))));
    assert!(!acquired);
    assert!(!paths.zip.exists() && !paths.replay.exists() && !paths.meta.exists());
}

#[test]
fn identity_refuses_archived_city_without_touching_any_member() {
    let dir = claim_save_dir("archived");
    let city = TestCtx::new_fast().g;
    let save = "archived";
    let slot = SlotId::new(save).unwrap();
    let paths = slot_paths(&dir, &slot).unwrap();
    let zip = include_bytes!("fixtures/v0151-recorded-slot.zip");
    let files = [
        (&paths.zip, zip.as_slice()),
        (&paths.bc, b"preserve raw"),
        (&paths.replay, b"preserve recording"),
        (&paths.meta, b"preserve metadata"),
    ];
    for (path, contents) in files {
        fs::write(path, contents).unwrap();
    }
    let error = Simulation::load_or_new(save)
        .err()
        .expect("old city loaded");
    assert!(
        error.contains("0.15.1") && error.contains("untouched"),
        "{error}"
    );
    assert!(matches!(
        Simulation::load_from_slot(&dir, &slot),
        Err(SaveLoadError::Incompatible { version }) if version == "0.15.1"
    ));
    for enabled in [true, false] {
        city.write::<Replay>().enabled = enabled;
        assert_eq!(city.save_snapshot_and_replay(save), SaveOutcome::Refused);
        assert!(city
            .save_to_slot(&dir, &slot, SnapshotRevision::new(2))
            .is_err());
    }
    for (path, contents) in files {
        assert_eq!(fs::read(path).unwrap(), contents);
    }
}

#[test]
fn identity_refuses_obsolete_sidecar_before_replacement_or_removal() {
    let save = "oldrecording";
    let (test, paths) = recorded(save);
    let mut replay = test.g.read::<Replay>().clone();
    replay.version = "0.16.0+commands.10".into();
    fs::write(&paths.replay, ReplayJson::encode(&replay).unwrap()).unwrap();
    let before = pair(&paths);
    for enabled in [false, true] {
        test.g.write::<Replay>().enabled = enabled;
        assert_eq!(test.g.save_snapshot_and_replay(save), SaveOutcome::Refused);
        assert_eq!(pair(&paths), before);
    }
}

#[test]
fn identity_requires_fire_trailers_and_registered_fire_resources() {
    let (test, site) = super::p9_fire::fire_station_on_parking_loop();
    let encoded = Bincode::encode(&test.g).unwrap();
    let snapshot: crate::SimulationDeser = Bincode::decode(&encoded).unwrap();
    let fleet = test.g.read::<crate::souls::service_dispatch::FireFleet>();
    let base = Bincode::encoded_size(&*fleet).unwrap();
    assert!(base < snapshot.res["fire_fleet"].len());
    assert!(test.g.map().get(site).is_some());
    for name in ["fire_maintenance", "fire_scenario_rules"] {
        let mut damaged: crate::SimulationDeser = Bincode::decode(&encoded).unwrap();
        damaged.res.remove(name).unwrap();
        assert!(
            matches!(damaged.into_sim(), Err(SaveLoadError::Corrupt { reason, .. }) if reason.contains(name))
        );
    }
    let mut damaged = snapshot;
    damaged.res.get_mut("fire_fleet").unwrap().truncate(base);
    assert!(damaged.into_sim().is_err());
}

#[test]
fn identity_rejects_old_headers_before_world_and_never_detaches_a_pair() {
    let dir = claim_save_dir("early");
    let test = TestCtx::new_fast();
    let slot = SlotId::new("early").unwrap();
    let paths = slot_paths(&dir, &slot).unwrap();
    let mut replay = test.g.read::<Replay>().clone();
    replay.registry = Some(prototypes::prototypes().fingerprint());
    fs::write(&paths.replay, ReplayJson::encode(&replay).unwrap()).unwrap();
    assert!(Simulation::load_replay_from_slot(&dir, &slot).is_ok());
    for old in [
        "0.15.1",
        "0.16.0",
        "0.12.0+pathpark.4",
        "0.11.1-scale-p1",
        if common::saveload::DEV_TRAMS {
            "0.17.0"
        } else {
            "0.17.0-dev-trams"
        },
    ] {
        let header = Bincode::encode(&old).unwrap();
        fs::write(&paths.bc, &header).unwrap();
        assert!(matches!(Simulation::load_from_slot(&dir, &slot),
            Err(SaveLoadError::Incompatible { version }) if version == old));
        assert!(Bincode::decode::<Simulation>(&header)
            .err()
            .unwrap()
            .to_string()
            .contains(old));
        assert!(matches!(Simulation::load_replay_from_slot(&dir, &slot),
            Err(SaveLoadError::Incompatible { version }) if version == old));
        assert_eq!(fs::read(&paths.bc).unwrap(), header);
    }
}

#[test]
fn identity_rejects_earlier_recordings_even_when_disabled() {
    let city = TestCtx::new_fast().g;
    let registry = prototypes::prototypes().fingerprint();
    let encoded = Bincode::encode(&city).unwrap();
    for version in [
        "0.15.0+commands.8",
        "0.16.0+commands.10",
        "0.17.0+commands.10",
        if common::saveload::DEV_TRAMS {
            "0.17.0+commands.11"
        } else {
            "0.17.0-dev-trams+commands.11"
        },
    ] {
        for enabled in [true, false] {
            let bytes = format!(
                r#"{{"version":"{version}","enabled":{enabled},"registry":{registry},"commands":[],"last_tick_recorded":1}}"#
            ).into_bytes();
            let mut snapshot: crate::SimulationDeser = Bincode::decode(&encoded).unwrap();
            snapshot.res.insert("replay".into(), bytes.clone());
            assert!(matches!(snapshot.into_sim(),
                Err(SaveLoadError::IncompatibleReplay { version: actual }) if actual == version));
            assert!(matches!(ReplayJson::decode_sidecar(&bytes, None),
                Err(SaveLoadError::IncompatibleReplay { version: actual }) if actual == version));
        }
    }
}
