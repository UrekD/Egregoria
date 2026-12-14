//! PI-COMPAT-P0.2: disk and sidecar publication regressions.
//!
//! Adapted from `hotfix-0161-b@1be6b263 S/tests/hotfix0161b.rs`, ported
//! selectively per the audit's "do not merge B wholesale" ruling: only the
//! bounded writer, fault tests and refusal handling, no migration logic.
//! Each test verifies both the returned status and the actual files.

use std::fs;

use common::saveload::{save_dir, set_save_dir, Bincode, CompressedBincode, Encoder};

use super::TestCtx;
use crate::utils::replay::ReplayJson;
use crate::{Replay, SaveOutcome, Simulation, SimulationSer, SnapshotKind, SnapshotRevision};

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
    assert!(test.g.save_snapshot_and_replay(save).is_saved());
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
    let _dir = claim_save_dir("bounded");
    let test = TestCtx::new_fast();
    let city = &test.g;
    let save = "p02bounded";
    let zip = CompressedBincode::filename(save);

    // Binary-search the exact wire limit: the smallest bounded limit that
    // still accepts the city's snapshot. Success is monotone in the limit.
    let mut low = 0usize;
    let mut high = crate::MAX_SNAPSHOT_BYTES;
    assert!(city
        .save_snapshot_and_replay_with_limit(save, high)
        .is_saved());
    while high - low > 1 {
        let mid = low + (high - low) / 2;
        if city
            .save_snapshot_and_replay_with_limit(save, mid)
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
        .save_snapshot_and_replay_with_limit(save, high)
        .is_saved());
    let published = fs::read(&zip).unwrap();
    let reopened = Simulation::load_from_disk(save).unwrap();
    assert_eq!(reopened.hashes(), city.hashes());

    // One byte under the required size is refused and the previous save
    // survives untouched.
    assert!(!city
        .save_snapshot_and_replay_with_limit(save, high - 1)
        .is_saved());
    assert_eq!(fs::read(&zip).unwrap(), published);
    let reopened = Simulation::load_from_disk(save).unwrap();
    assert_eq!(reopened.hashes(), city.hashes());
}

/// P0.2 "publication status and replay ownership can disagree": consecutive
/// saves must stamp one fresh shared revision into the pair, the replay must
/// load after every save, and a stale sidecar revision must be refused.
#[test]
fn compat_p02_two_saves_carry_distinct_matching_revisions() {
    let _dir = claim_save_dir("revpair");
    let mut test = TestCtx::new_fast();
    record_baseline(&mut test, "p02revpair");
    let city = &test.g;
    let save = "p02revpair";

    // Two consecutive saves: each republishes the pair, and the paired
    // replay reader must load the recording after every save.
    for i in 1..=2 {
        assert!(city.save_snapshot_and_replay(save).is_saved(), "save {i}");
        let loaded = Simulation::load_replay_from_disk(save)
            .unwrap_or_else(|| panic!("save {i}: the replay must load with its snapshot"));
        assert_eq!(
            loaded.command_count(),
            city.read::<Replay>().command_count()
        );
    }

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

/// P0.2 durability: once a rename has succeeded it is never rolled back. A
/// post-rename directory-sync failure keeps the published pair visible and
/// reports *uncertain* durability instead of claiming the previous save is
/// unchanged; an unreadable previous replay aborts the save before anything
/// is replaced.
///
/// The phases run sequentially over one directory because the save dir and
/// the fault seam are both process-wide settings (parallel tests would race
/// on them). Each phase counts the injected fault's invocations so none of
/// them can pass vacuously.
#[test]
fn compat_p02_post_commit_durability_keeps_a_matching_pair() {
    use common::saveload::set_directory_sync_fault;
    use std::os::unix::fs::PermissionsExt;
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::sync::Arc;

    let _dir = claim_save_dir("durability");

    // ---- Phase 1: the ZIP rename commits, then its directory sync fails.
    // The new snapshot and the sidecar published with it both stay visible
    // (a matching pair) and the save reports uncertain durability.
    {
        let mut test = TestCtx::new_fast();
        let save = "p02unczip";
        record_baseline(&mut test, save);
        let city = &test.g;
        let zip = CompressedBincode::filename(save);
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
        let outcome = city.save_snapshot_and_replay(save);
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
            Simulation::load_replay_from_disk(save).is_some(),
            "after a post-rename sync failure the pair on disk must match \
             (both sides are the new state)"
        );
    }

    // ---- Phase 2: the sidecar rename commits, then its directory sync
    // fails. The new sidecar stays visible and the ZIP still publishes behind
    // it, so the pair on disk is the new one again; the save reports
    // uncertain durability rather than "the previous save is unchanged".
    {
        let mut test = TestCtx::new_fast();
        let save = "p02uncside";
        record_baseline(&mut test, save);
        let city = &test.g;
        let zip = CompressedBincode::filename(save);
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
        let outcome = city.save_snapshot_and_replay(save);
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
            Simulation::load_replay_from_disk(save).is_some(),
            "after a post-rename sidecar failure the pair on disk must match \
             (both sides are the new state)"
        );
    }

    // ---- Phase 3: an unreadable previous replay aborts the save *before*
    // anything is replaced, even when a later step would also fail. Only a
    // `NotFound` previous replay may proceed without it.
    {
        let mut test = TestCtx::new_fast();
        let save = "p02lostrep";
        record_baseline(&mut test, save);
        let city = &test.g;
        let zip = CompressedBincode::filename(save);
        let sidecar = ReplayJson::filename(&format!("{save}_replay"));
        let baseline_zip = fs::read(&zip).unwrap();
        let published_sidecar = fs::read(&sidecar).unwrap();

        // Make the previous replay unreadable, and arm a snapshot fault the
        // old code reached only after it had already destroyed the previous
        // one.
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
        let outcome = city.save_snapshot_and_replay(save);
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
    }
}
/// P0.2: a slot publish whose rename committed but whose post-rename
/// directory sync failed must report *committed, not durable* — never fail
/// the save and claim the previous slot is intact. The same distinction
/// applies to sidecars: a committed sidecar rename stays visible and only
/// its durability is uncertain.
#[test]
fn compat_p02_slot_publish_distinguishes_committed_from_durable() {
    use common::saveload::{set_directory_sync_fault, slot_paths, SlotId};
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::sync::Arc;

    let dir = claim_save_dir("slotpub");
    let mut test = TestCtx::new_fast();
    let id = SlotId::new("p02slot").unwrap();
    let paths = slot_paths(&dir, &id).unwrap();

    // ---- Phase A: the snapshot rename commits, then the ZIP's directory
    // sync fails. The new snapshot stays visible; report it as committed but
    // not durable instead of failing the whole save.
    {
        let capture = test.g.capture_slot(SnapshotRevision::new(1)).unwrap();
        let encoded = capture.encode_with_limit(crate::MAX_SNAPSHOT_BYTES).unwrap();
        encoded.publish(&dir, &id).unwrap();
        let baseline = fs::read(&paths.zip).unwrap();

        let zip_file = paths.zip.file_name().unwrap().to_owned();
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
        let capture = test.g.capture_slot(SnapshotRevision::new(2)).unwrap();
        let encoded = capture.encode_with_limit(crate::MAX_SNAPSHOT_BYTES).unwrap();
        let phase = encoded.publish(&dir, &id);
        set_directory_sync_fault(None);

        assert!(
            fired.load(Ordering::SeqCst) >= 1,
            "the injected ZIP sync fault never fired"
        );
        let phase = phase.expect("a committed snapshot rename must not fail the save");
        assert!(
            matches!(phase, crate::SavePhase::SnapshotNotDurable),
            "a committed snapshot rename with a failed sync must report \
             committed-not-durable, got {phase:?}"
        );
        assert_ne!(
            fs::read(&paths.zip).unwrap(),
            baseline,
            "a committed rename is never rolled back"
        );
    }

    // ---- Phase B: the sidecar rename commits, then its directory sync
    // fails. The sidecar stays visible; the save reports which sidecars are
    // committed-but-not-durable instead of "could not save".
    {
        test.g.write::<Replay>().enabled = true;
        test.g.write::<Replay>().registry = Some(prototypes::prototypes().fingerprint());
        let capture = test.g.capture_slot(SnapshotRevision::new(3)).unwrap();
        let encoded = capture.encode_with_limit(crate::MAX_SNAPSHOT_BYTES).unwrap();
        encoded.publish(&dir, &id).unwrap();
        let baseline_sidecar = fs::read(&paths.replay).unwrap();

        let replay_file = paths.replay.file_name().unwrap().to_owned();
        let fired = Arc::new(AtomicUsize::new(0));
        let counter = fired.clone();
        let fault = move |path: &std::path::Path| -> std::io::Result<()> {
            if path.file_name() == Some(replay_file.as_os_str()) {
                counter.fetch_add(1, Ordering::SeqCst);
                Err(std::io::Error::other("injected directory sync failure"))
            } else {
                Ok(())
            }
        };
        set_directory_sync_fault(Some(Arc::new(fault)));
        let capture = test.g.capture_slot(SnapshotRevision::new(4)).unwrap();
        let encoded = capture.encode_with_limit(crate::MAX_SNAPSHOT_BYTES).unwrap();
        let phase = encoded.publish(&dir, &id);
        set_directory_sync_fault(None);

        assert!(
            fired.load(Ordering::SeqCst) >= 1,
            "the injected sidecar sync fault never fired"
        );
        let phase = phase.expect("a committed sidecar rename must not fail the save");
        assert!(
            matches!(phase, crate::SavePhase::SidecarsNotDurable { replay: true, meta: false }),
            "a committed sidecar rename with a failed sync must report \
             uncertain sidecar durability, got {phase:?}"
        );
        assert_ne!(
            fs::read(&paths.replay).unwrap(),
            baseline_sidecar,
            "a committed sidecar rename is never rolled back"
        );
    }
}
