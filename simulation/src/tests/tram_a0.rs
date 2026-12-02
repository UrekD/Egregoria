use crate::map::road_edit::{preview_road_upgrade, road_edit_stamp, RoadUpgrade};
use crate::map::{LaneKind, LanePatternBuilder, MapProject, PathKind, TurnKind};
use crate::transportation::{
    spawn_driving_vehicle, spawn_parked_vehicle, TransportState, VehicleKind,
};
use crate::utils::replay::{replay_version, ReplayJson};
use crate::world_command::{CommandOutcomes, PrepareBudget, Rejection, WorldCommand};
use crate::{Replay, SaveLoadError, Simulation, SimulationDeser, SnapshotSchema};
use common::saveload::{Bincode, Encoder, SnapshotRevision, JSON};
use geom::{vec3, Transform};

const PRE_TRAM_RELEASE: &str = "0.15.0";
const ARCHIVES: [(&str, &str, bool); 4] = [
    ("TRAM_A0_COMMANDS8", "0.15.0+commands.8", false),
    ("TRAM_A0_COMMANDS8_RECORDED", "0.15.0+commands.8", true),
    ("TRAM_A0_COMMANDS9", "0.15.0+commands.9", false),
    ("TRAM_A0_COMMANDS9_RECORDED", "0.15.0+commands.9", true),
];

#[test]
fn tram_a0_appended_formats() {
    fn check<T>(name: &str, index: u8)
    where
        T: serde::de::DeserializeOwned + serde::Serialize,
    {
        let value: T = JSON::decode(format!("\"{name}\"").as_bytes()).unwrap();
        assert_eq!(Bincode::encode(&value).unwrap(), [index]);
    }

    check::<LaneKind>("Rail", 5);
    check::<LaneKind>("Tram", 6);
    check::<TurnKind>("Rail", 3);
    check::<TurnKind>("Tram", 4);
    check::<VehicleKind>("Bus", 2);
    check::<VehicleKind>("Tram", 3);
    check::<PathKind>("Rail", 2);
    check::<PathKind>("Tram", 3);
    assert!(LaneKind::Tram.is_track());
    assert!(!LaneKind::Tram.is_rail() && !LaneKind::Tram.vehicles());
    assert_eq!(
        Bincode::encoded_size(&TransportState::default()).unwrap(),
        23
    );
    assert_eq!(replay_version(), "0.16.0+commands.10");
}

#[test]
fn tram_a0_commands_are_inert() {
    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let stock = LanePatternBuilder::new().parking(false).build();
    let mut tram = stock.clone();
    let kind: LaneKind = JSON::decode(br#""Tram""#).unwrap();
    tram.lanes_forward.insert(1, (kind, 9.0));
    tram.lanes_backward.insert(1, (kind, 9.0));
    let any_project = |x| MapProject::ground(vec3(x, 100., 0.));
    let projects = [any_project(100.), any_project(200.), any_project(300.)];
    let stop: WorldCommand =
        JSON::decode(br#"{"TransitAddTramStop":{"pos":[150,100,0],"dir":[1,0,0]}}"#).unwrap();
    let binary = Bincode::encode(&stop).unwrap();
    let decoded: WorldCommand = Bincode::decode(&binary).unwrap();
    assert_eq!(Bincode::encode(&decoded).unwrap(), binary);
    let mut replay = Replay::default();
    replay.push(crate::Tick(1), stop.clone());
    let decoded = ReplayJson::decode_snapshot(&JSON::encode(&replay).unwrap()).unwrap();
    assert_eq!(
        Bincode::encode(decoded.commands(0..1).next().unwrap()).unwrap(),
        binary
    );

    let before = sim.hashes();
    for command in [
        stop,
        WorldCommand::MapMakeConnection {
            from: projects[0],
            to: projects[1],
            inter: None,
            pat: tram.clone(),
        },
        WorldCommand::MapMakeMultipleConnections(
            projects.into(),
            vec![(0, 1, None, stock.clone()), (1, 2, None, tram.clone())],
        ),
    ] {
        sim.apply_commands([&command]);
        assert!(sim
            .read::<CommandOutcomes>()
            .rejections_for(0)
            .iter()
            .any(|(_, reason)| { *reason == Rejection::TransitNotImplemented }));
        assert_eq!(sim.hashes(), before);
    }
    assert!(sim
        .map_mut()
        .make_connection(projects[0], projects[1], None, &tram)
        .is_none());
    assert_eq!(sim.hashes(), before);

    sim.apply_commands([&WorldCommand::MapMakeConnection {
        from: projects[0],
        to: projects[1],
        inter: None,
        pat: stock.clone(),
    }]);
    let road = sim.map().roads().keys().next().unwrap();
    assert_eq!(sim.map().roads().len(), 1);
    let mut budget = PrepareBudget::for_preview(4_194_304);
    let stamp = road_edit_stamp(&sim, road, &mut budget).unwrap();
    let quote = preview_road_upgrade(&sim, road, stamp, &RoadUpgrade::Replace(stock), &mut budget)
        .unwrap()
        .quote;
    let before = sim.hashes();
    assert!(spawn_driving_vehicle(
        &mut sim,
        VehicleKind::Tram,
        Transform::new_dir(vec3(150., 100., 0.), vec3(1., 0., 0.)),
    )
    .is_none());
    assert!(spawn_parked_vehicle(&mut sim, VehicleKind::Tram, vec3(150., 100., 0.)).is_none());
    assert_eq!(sim.hashes(), before);
    for change in [
        RoadUpgrade::Replace(tram.clone()),
        RoadUpgrade::TramEdit(tram),
    ] {
        let command = WorldCommand::MapUpgradeRoad {
            road,
            expected: stamp,
            change,
            quote,
        };
        assert!(matches!(
            command.preview(&sim),
            Err(Rejection::TransitNotImplemented)
        ));
        sim.apply_commands([&command]);
        assert_eq!(sim.hashes(), before);
    }
}

fn assert_migrated(sim: &Simulation, recorded: bool) {
    {
        let replay = sim.read::<Replay>();
        assert!(replay.migrated_city());
        assert!(replay.migrated_from_legacy_slot());
        assert_eq!(replay.obsolete_recording_discarded(), recorded);
        assert!(!replay.enabled);
        assert_eq!(replay.command_count(), 0);
        assert!(!String::from_utf8(JSON::encode(&*replay).unwrap())
            .unwrap()
            .contains(r#""timeline""#));
        assert_eq!(replay.version, replay_version());
    }
    let bytes = sim
        .encode_slot(SnapshotRevision::new(1))
        .unwrap()
        .into_snapshot_bytes();
    let reloaded = Simulation::load_compressed_snapshot(&bytes, crate::MAX_SNAPSHOT_BYTES).unwrap();
    assert_eq!(sim.hashes(), reloaded.hashes());
    let replay = reloaded.read::<Replay>();
    assert!(replay.migrated_city());
    assert!(!replay.migrated_from_legacy_slot());
    assert!(!replay.enabled);
}

#[test]
fn tram_a0_migrates_embedded_recordings() {
    super::init_test_simulation();
    let sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let bytes = Bincode::encode(&sim).unwrap();
    let snapshot = || Bincode::decode::<SimulationDeser>(&bytes).unwrap();
    for (_, version, recorded) in ARCHIVES {
        let mut old = snapshot();
        old._header.version = PRE_TRAM_RELEASE.into();
        old.res.remove("passenger_tram");
        let registry = prototypes::prototypes().fingerprint();
        let commands = if recorded {
            r#"[[1,"MapLoadParis"]]"#
        } else {
            "[]"
        };
        let bytes = format!(
            r#"{{"version":"{version}","enabled":{recorded},"registry":{registry},"commands":{commands},"last_tick_recorded":1}}"#
        ).into_bytes();
        assert!(matches!(
            Simulation::decode_replay_sidecar(&bytes, None),
            Err(SaveLoadError::IncompatibleReplay { .. })
        ));
        assert!(ReplayJson::decode_snapshot(&bytes).is_err());
        old.res.insert("replay".into(), bytes);
        let migrated = old.into_sim().unwrap();
        assert_migrated(&migrated, recorded);
        let old_resources = migrated.snapshot_resources(true, usize::MAX).unwrap();
        for (resource, bytes) in snapshot().res {
            if resource != "replay" {
                assert_eq!(old_resources[&resource], bytes, "{resource}");
            }
        }
    }

    for (variable, _, recorded) in ARCHIVES {
        if let Some(path) = std::env::var_os(variable) {
            let bytes = std::fs::read(path).unwrap();
            let migrated =
                Simulation::load_compressed_snapshot(&bytes, crate::MAX_SNAPSHOT_BYTES).unwrap();
            assert_migrated(&migrated, recorded);
        }
    }
}

#[test]
fn tram_a0_overlay_is_required_only_by_current_schema() {
    super::init_test_simulation();
    let sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let bytes = Bincode::encode(&sim).unwrap();
    let snapshot = || Bincode::decode::<SimulationDeser>(&bytes).unwrap();
    let mut missing = snapshot();
    assert!(missing.res.remove("passenger_tram").is_some());
    assert!(matches!(
        missing.into_sim(),
        Err(SaveLoadError::Corrupt { reason, .. }) if reason.contains("passenger_tram")
    ));
}

#[test]
fn tram_a0_legacy_schemas_forbid_the_overlay() {
    use SnapshotSchema::*;

    super::init_test_simulation();
    let sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let bytes = Bincode::encode(&sim).unwrap();
    for (schema, version) in [
        (PreTram, crate::PRE_TRAM_VERSION),
        (PrePassenger, crate::PRE_PASSENGER_VERSION),
        (P9Wave1, crate::PRE_FLEET_VERSION),
        (PathPark, crate::PATHPARK_SNAPSHOT_VERSION),
        (P7P8, "0.12.0"),
        (P6, crate::PRE_P7_VERSION),
        (PreOrigin, crate::PRE_ORIGIN_VERSION),
        (PreScale, crate::PRE_SCALE_VERSION),
    ] {
        let mut old = Bincode::decode::<SimulationDeser>(&bytes).unwrap();
        old._header.version = version.into();
        let fingerprint = schema.registry().unwrap();
        old.res.insert(
            "prototype_registry".into(),
            Bincode::encode(&fingerprint).unwrap(),
        );
        assert!(SnapshotSchema::for_registry(version, Some(fingerprint)).unwrap() == schema);
        assert!(!schema.has_tram_overlay());

        if !schema.has_current_layout() {
            old.res.remove("fire_fleet");
            if schema != P9Wave1 {
                old.res.remove("service_incidents");
                old.res.remove("site_remnants");
            }
        }
        if schema != PreTram {
            for name in [
                "passenger_journey_stats",
                "passenger_rail",
                "passenger_rail_refresh",
            ] {
                old.res.remove(name);
            }
        }
        assert!(
            matches!(
                old.into_sim(),
                Err(SaveLoadError::Corrupt { reason, .. }) if reason.contains("passenger_tram")
            ),
            "{version}"
        );
    }
}
