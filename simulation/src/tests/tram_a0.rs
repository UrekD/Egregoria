use crate::map::road_edit::{preview_road_upgrade, road_edit_stamp, RoadUpgrade};
use crate::map::{Intersection, LaneKind, LanePatternBuilder, MapProject, PathKind, TurnKind};
use crate::map_dynamic::Itinerary;
use crate::transportation::{
    make_vehicle_entity, spawn_driving_vehicle, spawn_parked_vehicle, TransportGrid,
    TransportState, Vehicle, VehicleKind, VehicleState,
};
use crate::utils::replay::{replay_version, ReplayJson};
use crate::world_command::{CommandOutcomes, PrepareBudget, Rejection, WorldCommand};
use crate::{Replay, SaveLoadError, Simulation, SimulationDeser};
use common::saveload::{Bincode, Encoder, SnapshotRevision, JSON};
use geom::{vec3, Color, Transform};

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
    assert_eq!(
        replay_version(),
        if common::saveload::DEV_TRAMS {
            "0.17.0-dev-trams+commands.11"
        } else {
            "0.17.0+commands.11"
        }
    );
}

#[test]
fn tram_a0_commands_respect_build_opt_in() {
    super::init_test_simulation();
    let enabled = crate::map_dynamic::transit::tram_enabled();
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
        if enabled {
            assert_ne!(
                command.preview(&sim).err(),
                Some(Rejection::TransitNotImplemented)
            );
        } else {
            sim.apply_commands([&command]);
            assert!(sim
                .read::<CommandOutcomes>()
                .rejections_for(0)
                .iter()
                .any(|(_, reason)| { *reason == Rejection::TransitNotImplemented }));
            assert_eq!(sim.hashes(), before);
        }
    }
    if !enabled {
        assert!(sim
            .map_mut()
            .make_connection(projects[0], projects[1], None, &tram)
            .is_none());
    }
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
        assert_eq!(
            command.preview(&sim).err() == Some(Rejection::TransitNotImplemented),
            !enabled
        );
        if !enabled {
            sim.apply_commands([&command]);
        }
        assert_eq!(sim.hashes(), before);
    }
}

#[test]
fn tram_a0_slot_rejects_a_tram_turn_between_driving_lanes() {
    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let stock = LanePatternBuilder::new().parking(false).build();
    sim.apply_commands([&WorldCommand::MapMakeMultipleConnections(
        [100., 200., 300.]
            .map(|x| MapProject::ground(vec3(x, 100., 0.)))
            .into(),
        vec![(0, 1, None, stock.clone()), (1, 2, None, stock)],
    )]);
    {
        let mut map = sim.map_mut();
        let (id, junction) = map
            .intersections()
            .iter()
            .find(|(_, junction)| {
                junction.raw_turns().any(|turn| {
                    turn.kind == TurnKind::Driving
                        && map.lanes()[turn.id.src].kind == LaneKind::Driving
                        && map.lanes()[turn.id.dst].kind == LaneKind::Driving
                })
            })
            .unwrap();
        let wire = String::from_utf8(JSON::encode(junction).unwrap()).unwrap();
        let tram = wire.replacen(r#""kind":"Driving""#, r#""kind":"Tram""#, 1);
        assert_ne!(wire, tram);
        map.intersections[id] = JSON::decode::<Intersection>(tram.as_bytes()).unwrap();
    }
    assert_corrupt_slot(&sim, "tram turn");
}

#[test]
fn tram_a0_slot_rejects_a_stock_car_with_a_tram_retry() {
    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let car = spawn_driving_vehicle(
        &mut sim,
        VehicleKind::Car,
        Transform::new(vec3(100., 100., 0.)),
    )
    .unwrap();
    sim.world.vehicles[car].it = Itinerary::wait_for_reroute(PathKind::Tram, vec3(200., 100., 0.));
    assert_corrupt_slot(&sim, "tram itinerary");
}

fn assert_corrupt_slot(sim: &Simulation, expected: &str) {
    let bytes = sim
        .encode_slot(SnapshotRevision::new(1))
        .unwrap()
        .into_snapshot_bytes();
    match Simulation::load_compressed_snapshot(&bytes, crate::MAX_SNAPSHOT_BYTES) {
        Ok(_) => panic!("snapshot accepted a {expected}"),
        Err(SaveLoadError::Corrupt { reason, .. }) => {
            assert!(reason.contains(expected), "{reason}");
        }
        Err(error) => panic!("{error}"),
    }
}

#[test]
fn tram_a0_vehicle_factory_rejects_trams_before_mutating_the_world() {
    use std::panic::{catch_unwind, AssertUnwindSafe};

    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let trans = Transform::new(vec3(100., 100., 0.));
    let vehicle = Vehicle::with_state(
        VehicleKind::Tram,
        VehicleState::Driving,
        Color::WHITE,
        &mut sim.write::<crate::utils::rand_provider::RandProvider>(),
    );
    let before = sim.hashes();
    let colliders = sim.read::<TransportGrid>().len();
    let result = catch_unwind(AssertUnwindSafe(|| {
        make_vehicle_entity(&mut sim, trans, vehicle, Itinerary::NONE, true)
    }));
    assert_eq!(sim.read::<TransportGrid>().len(), colliders);
    assert_eq!(sim.hashes(), before);
    assert!(result.is_err());
}

#[test]
fn tram_a0_released_slots_are_refused_before_world_decode() {
    super::init_test_simulation();
    for (release, bytes) in [
        (
            "0.15.0",
            include_bytes!("fixtures/v0150-recorded-slot.zip").as_slice(),
        ),
        (
            "0.15.1",
            include_bytes!("fixtures/v0151-recorded-slot.zip").as_slice(),
        ),
    ] {
        let plain = crate::decompress_snapshot(bytes, crate::MAX_SNAPSHOT_BYTES).unwrap();
        let (header, payload) = crate::snapshot_header(&plain).unwrap();
        assert_eq!(header.version, release);
        assert!(Bincode::decode::<SimulationDeser>(payload).is_err());
        assert!(
            matches!(Simulation::load_compressed_snapshot(bytes, crate::MAX_SNAPSHOT_BYTES),
            Err(SaveLoadError::Incompatible { version }) if version == release)
        );
    }
}

#[test]
#[ignore = "requires the four external TR0 save archives"]
fn tram_a0_archived_save_gate() {
    #[derive(serde::Deserialize)]
    struct ArchivedReplayHeader {
        version: String,
        enabled: bool,
    }

    super::init_test_simulation();
    for (variable, identity, recorded) in ARCHIVES {
        let path = std::env::var_os(variable).unwrap_or_else(|| {
            panic!("set {variable} to the {identity} archive (recording enabled: {recorded})")
        });
        let bytes = std::fs::read(&path).unwrap_or_else(|error| panic!("{path:?}: {error}"));
        let plain = crate::decompress_snapshot(&bytes, crate::MAX_SNAPSHOT_BYTES).unwrap();
        let (header, _) = crate::snapshot_header(&plain).unwrap();
        assert_eq!(header.version, PRE_TRAM_RELEASE);
        // Inspect the archived JSON without invoking a historical World reader.
        let key = Bincode::encode(&ReplayJson::RESOURCE_NAME).unwrap();
        let replay = plain
            .windows(key.len())
            .enumerate()
            .find_map(|(offset, name)| {
                if name != key {
                    return None;
                }
                let mut field = &plain[offset + key.len()..];
                let data: Vec<u8> = Bincode::decode_bounded_prefix(&mut field).ok()?;
                JSON::decode::<ArchivedReplayHeader>(&data).ok()
            })
            .expect("archived recording");
        assert_eq!(
            (replay.version.as_str(), replay.enabled),
            (identity, recorded),
            "{variable}"
        );
        assert!(
            matches!(Simulation::load_compressed_snapshot(&bytes, crate::MAX_SNAPSHOT_BYTES),
            Err(SaveLoadError::Incompatible { version }) if version == PRE_TRAM_RELEASE)
        );
        assert_eq!(std::fs::read(path).unwrap(), bytes);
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
fn tram_a0_refuses_old_layouts_even_with_the_live_registry() {
    super::init_test_simulation();
    let sim = Simulation::new_authored_town(crate::AuthoredTownOptions::default()).unwrap();
    let bytes = Bincode::encode(&sim).unwrap();
    for version in [
        "0.15.0",
        "0.14.0",
        "0.13.0",
        "0.12.0+pathpark.4",
        "0.12.0",
        "0.11.1",
        "0.11.1-scale-p1",
        "0.11.0",
    ] {
        let mut old: SimulationDeser = Bincode::decode(&bytes).unwrap();
        old._header.version = version.into();
        old.res.remove("passenger_tram").unwrap();
        assert!(matches!(old.into_sim(),
            Err(SaveLoadError::Incompatible { version: actual }) if actual == version));
    }
}
