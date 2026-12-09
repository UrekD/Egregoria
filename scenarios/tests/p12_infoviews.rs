use std::process::Command;

#[test]
fn p12_tape_requires_an_external_manifest() {
    let output = Command::new(env!("CARGO_BIN_EXE_scenarios"))
        .args(["p12-tape", "--root", ".", "--slot", "missing"])
        .output()
        .unwrap();
    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("p12-tape requires --manifest"));
}

#[test]
fn p12_tape_checks_slot_identity_and_indexed_receipts() {
    struct Scratch(std::path::PathBuf);
    impl Drop for Scratch {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    let root = Scratch(std::env::temp_dir().join(format!("p12-tape-test-{}", std::process::id())));
    std::fs::create_dir(&root.0).unwrap();
    let manifest = root.0.join("p12.json");
    let run = |subcommand: &str, extra: &[&str]| {
        Command::new(env!("CARGO_BIN_EXE_scenarios"))
            .args([subcommand, "--slot", "p12-smoke", "--root"])
            .arg(&root.0)
            .arg("--manifest")
            .arg(&manifest)
            .args(extra)
            .output()
            .unwrap()
    };
    let assert_ok = |output: std::process::Output| {
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        let stdout = String::from_utf8(output.stdout).unwrap();
        serde_json::from_str::<serde_json::Value>(stdout.lines().last().unwrap()).unwrap()
    };
    let stage = assert_ok(run("p12-fixture", &["--revision", "42"]));
    assert_eq!(stage["residents"], 16);
    let original = std::fs::read(&manifest).unwrap();
    let tape: serde_json::Value = serde_json::from_slice(&original).unwrap();
    for (field, value, message) in [
        (
            "snapshot_revision",
            "43".into(),
            "tape snapshot revision mismatch",
        ),
        (
            "protocol",
            "commands.0".into(),
            "tape command protocol mismatch",
        ),
        ("registry", 0.into(), "tape prototype registry mismatch"),
        ("start_tick", 0.into(), "tape start tick mismatch"),
    ] {
        let mut wrong = tape.clone();
        wrong[field] = value;
        std::fs::write(&manifest, serde_json::to_vec(&wrong).unwrap()).unwrap();
        let rejected = run("p12-tape", &[]);
        assert!(!rejected.status.success());
        assert!(String::from_utf8_lossy(&rejected.stderr).contains(message));
    }
    let mut over_limit = tape.clone();
    over_limit["batches"][0]["commands"][0] =
        serde_json::json!({"SpawnRandomCars": {"n_cars": 32768}});
    std::fs::write(&manifest, serde_json::to_vec(&over_limit).unwrap()).unwrap();
    let rejected = run("p12-tape", &[]);
    assert!(!rejected.status.success());
    assert!(String::from_utf8_lossy(&rejected.stderr)
        .contains("exceeds the simulation admission limit"));

    let mut wrong_receipt = tape.clone();
    wrong_receipt["batches"][0]["receipts"][1]["accepted"] = true.into();
    std::fs::write(&manifest, serde_json::to_vec(&wrong_receipt).unwrap()).unwrap();
    let rejected = run("p12-tape", &[]);
    assert!(!rejected.status.success());
    assert!(
        String::from_utf8_lossy(&rejected.stderr).contains("receipt mismatch in batch 0, input 1")
    );

    let mut excessive = wrong_receipt.clone();
    excessive["steps"] = 36_001.into();
    std::fs::write(&manifest, serde_json::to_vec(&excessive).unwrap()).unwrap();
    let rejected = run("p12-tape", &[]);
    assert!(!rejected.status.success());
    assert!(String::from_utf8_lossy(&rejected.stderr).contains("exceeds playback step budget"));

    let mut calendar = tape.clone();
    let calendar_tick = tape["start_tick"].as_u64().unwrap() + 1000;
    calendar["batches"][0]["commands"]
        .as_array_mut()
        .unwrap()
        .push(serde_json::json!({"SetGameTime": {
            "tick": calendar_tick, "timestamp": 0.0, "seconds": 0,
            "daytime": {"day": 0, "hour": 0, "minute": 0, "second": 0}
        }}));
    calendar["batches"][0]["receipts"]
        .as_array_mut()
        .unwrap()
        .push(serde_json::json!({"index": 2, "accepted": true}));
    std::fs::write(&manifest, serde_json::to_vec(&calendar).unwrap()).unwrap();
    let report = assert_ok(run("p12-tape", &[]));
    assert_eq!(report["end_tick"].as_u64(), Some(calendar_tick + 2));
    assert_eq!(report["steps"], 2);

    calendar["batches"][0]["commands"][2]["SetGameTime"]["tick"] = (u64::MAX - 1).into();
    std::fs::write(&manifest, serde_json::to_vec(&calendar).unwrap()).unwrap();
    let rejected = run("p12-tape", &[]);
    assert!(!rejected.status.success());
    let stderr = String::from_utf8_lossy(&rejected.stderr);
    assert!(
        stderr.contains("invalid calendar data in tape batch 0, input 2"),
        "{stderr}"
    );

    calendar["batches"][0]["commands"][2]["SetGameTime"]["tick"] =
        (prototypes::GameTime::MAX_CALENDAR_TICK.0 - 1).into();
    std::fs::write(&manifest, serde_json::to_vec(&calendar).unwrap()).unwrap();
    let rejected = run("p12-tape", &[]);
    assert!(!rejected.status.success());
    let stderr = String::from_utf8_lossy(&rejected.stderr);
    assert!(stderr.contains("calendar cannot advance at tape step 1"), "{stderr}");

    let mut wrong_state = tape.clone();
    wrong_state["batches"][0]["state"] = serde_json::json!([
        {"TaxRate": {"zone": "Residential", "rate_permille": 78}}
    ]);
    std::fs::write(&manifest, serde_json::to_vec(&wrong_state).unwrap()).unwrap();
    let rejected = run("p12-tape", &[]);
    assert!(!rejected.status.success());
    assert!(String::from_utf8_lossy(&rejected.stderr).contains("state mismatch in batch 0"));

    std::fs::write(&manifest, original).unwrap();
    let off = assert_ok(run("p12-tape", &[]));
    let on = assert_ok(run("p12-tape", &["--observe"]));
    assert_eq!(off["checked_receipts"], 3);
    assert_eq!(
        off["end_tick"].as_u64().unwrap() - off["start_tick"].as_u64().unwrap(),
        2
    );
    assert_eq!(off["hashes"], on["hashes"]);
}
