use std::collections::BTreeMap;

use common::saveload::{Bincode, CompressedBincode, Encoder};
use geom::{vec2, vec3, Vec2, OBB};
use prototypes::{BuildingGen, GoodsCompanyID};
use simulation::map::{BuildingKind, LanePatternBuilder, MapProject};
use simulation::souls::human::spawn_human;
use simulation::souls::service_dispatch::service_station;
use simulation::world_command::WorldCommand;
use simulation::{SaveLoadError, Simulation, SlotId, SnapshotKind, World};
use std::fs;

struct TestAllocator;

#[derive(Clone, Copy, Default)]
struct AllocationSample {
    live: usize,
    peak: usize,
}

thread_local! {
    static ALLOCATIONS: std::cell::Cell<Option<AllocationSample>> =
        const { std::cell::Cell::new(None) };
}

impl TestAllocator {
    fn record(add: usize, remove: usize) {
        let _ = ALLOCATIONS.try_with(|current| {
            if let Some(mut sample) = current.get() {
                sample.live = sample.live.saturating_sub(remove).saturating_add(add);
                sample.peak = sample.peak.max(sample.live);
                current.set(Some(sample));
            }
        });
    }
}

unsafe impl std::alloc::GlobalAlloc for TestAllocator {
    unsafe fn alloc(&self, layout: std::alloc::Layout) -> *mut u8 {
        let ptr = std::alloc::System.alloc(layout);
        if !ptr.is_null() {
            Self::record(layout.size(), 0);
        }
        ptr
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: std::alloc::Layout) {
        Self::record(0, layout.size());
        std::alloc::System.dealloc(ptr, layout);
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: std::alloc::Layout, size: usize) -> *mut u8 {
        let ptr = std::alloc::System.realloc(ptr, layout, size);
        if !ptr.is_null() {
            Self::record(size, layout.size());
        }
        ptr
    }
}

#[global_allocator]
static TEST_ALLOCATOR: TestAllocator = TestAllocator;

/// A small current city with one commissioned fire station and one resident.
fn city_with_fire_fleet() -> Simulation {
    let mut sim = Simulation::new_authored_flat(1, 0).unwrap();
    let corners = [(70.0, 95.0), (420.0, 95.0), (420.0, 410.0), (70.0, 410.0)]
        .map(|(x, y)| MapProject::ground(vec3(x, y, 0.0)));
    let links = (0..4)
        .map(|i| (i, (i + 1) % 4, None, LanePatternBuilder::new().build()))
        .collect();
    sim.apply_commands([&WorldCommand::MapMakeMultipleConnections(
        corners.to_vec(),
        links,
    )]);
    let road = sim
        .map()
        .roads()
        .values()
        .find(|road| road.points().first().y == 95.0 && road.points().last().y == 95.0)
        .unwrap()
        .id;
    let kind = BuildingKind::GoodsCompany(GoodsCompanyID::new("fire-station"));
    sim.apply_commands([&WorldCommand::MapBuildSpecialBuilding {
        pos: OBB::new(vec2(220.0, 127.0), Vec2::Y, 20.0, 20.0),
        kind,
        gen: BuildingGen::NoWalkway {
            door_pos: vec2(0.0, -9.0),
        },
        zone: None,
        connected_road: Some(road),
    }]);
    let lot = sim.map().lots().keys().next().unwrap();
    sim.apply_commands([&WorldCommand::MapBuildHouse(lot)]);
    let find = |kind| {
        let map = sim.map();
        let id = map
            .buildings()
            .values()
            .find(|b| b.kind == kind)
            .unwrap()
            .id;
        id
    };
    let (station, house) = (find(kind), find(BuildingKind::House));
    assert!(service_station(&sim, station).is_some(), "no fire truck");
    spawn_human(&mut sim, house).unwrap();
    sim
}

#[test]
fn p9b_dispatch_decode_is_bounded_against_the_parent_allocation_ceiling() {
    std::env::set_current_dir(concat!(env!("CARGO_MANIFEST_DIR"), "/..")).unwrap();
    simulation::init::init();

    const HUGE: u64 = 1 << 40;
    let city = city_with_fire_fleet();
    let valid = Bincode::encode(&city).unwrap();
    let (version, world, mut resources): (String, World, BTreeMap<String, Vec<u8>>) =
        Bincode::decode(&valid).unwrap();
    assert_eq!(version, common::saveload::GAME_VERSION);
    let empty = World::default();
    let missing_resource = Bincode::encode(&(&version, &empty, HUGE)).unwrap();
    let incomplete_resource = Bincode::encode(&(&version, &empty, 1u64, "map", HUGE, 0u8)).unwrap();
    let missing_vehicle_record = Bincode::encode(&(&version, HUGE)).unwrap();
    let missing_human_record = Bincode::encode(&(&version, &empty.vehicles, HUGE)).unwrap();
    let nested_station = Bincode::encode(&HUGE).unwrap();
    let nested_alarms = Bincode::encode(&(0u64, 0u64, HUGE)).unwrap();
    let nested_trailer = Bincode::encode(&(0u64, 0u64, 0u64, 0u64, 0u64, 0u64, HUGE)).unwrap();
    let site = city.map().buildings().keys().next().unwrap();
    let prefix = (
        Some(prototypes::Tick(0)),
        city.get_tick() / prototypes::TICKS_PER_MINUTE + 1,
        None::<simulation::map::BuildingID>,
        None::<simulation::service_demand::Visit>,
    );
    let oversized_injuries = Bincode::encode(&(prefix, 0usize, 1usize, site, 0u64, HUGE)).unwrap();
    let duplicate_sites =
        Bincode::encode(&(prefix, 2usize, site, prototypes::Tick(0), site)).unwrap();
    let malformed = [
        ("fleet_stations", "fire_fleet", nested_station),
        ("fleet_alarms", "fire_fleet", nested_alarms),
        ("fleet_dispatch", "fire_fleet", nested_trailer),
        (
            "fleet_maintenance",
            "fire_maintenance",
            Bincode::encode(&HUGE).unwrap(),
        ),
        ("demand_injuries", "service_demand", oversized_injuries),
        ("demand_duplicate_site", "service_demand", duplicate_sites),
        (
            "fleet_garbage",
            "fleet_garbage",
            Bincode::encode(&HUGE).unwrap(),
        ),
    ]
    .map(|(name, resource, data)| {
        let old = resources.insert(resource.into(), data).unwrap();
        let bytes = Bincode::encode(&(&version, &world, &resources)).unwrap();
        resources.insert(resource.into(), old);
        (name, resource, bytes)
    });

    #[derive(serde::Deserialize)]
    struct DecodeGate {
        decode_allocation_ratio_ceiling: usize,
    }
    #[derive(serde::Deserialize)]
    struct Baselines {
        p9b_dispatch_dense: DecodeGate,
    }
    let baselines: Baselines =
        common::saveload::JSON::decode(include_bytes!("../../scripts/perf/p9_baselines.json"))
            .unwrap();
    let ceiling = baselines.p9b_dispatch_dense.decode_allocation_ratio_ceiling;
    let root = std::env::temp_dir().join(format!("egregoria-p9b-decode-{}", std::process::id()));
    fs::create_dir(&root).unwrap();
    let id = SlotId::new("decode").unwrap();
    let path = root.join("decode.bc");
    fs::write(&path, valid).unwrap();
    let loaded = Simulation::load_from_slot(&root, &id).unwrap();
    assert_eq!(loaded.hashes(), city.hashes());
    let zip = root.join("decode.zip");
    let sample = |read: &dyn Fn() -> Result<(), SaveLoadError>| {
        ALLOCATIONS.set(Some(AllocationSample::default()));
        let result = read();
        let peak = ALLOCATIONS.replace(None).unwrap().peak;
        (result, peak)
    };
    for (index, magic) in [*b"\xffEGREGORIA\0\x01", *b"\xffEGREGORIA\0\x02"]
        .into_iter()
        .enumerate()
    {
        let header = Bincode::encode(&(magic, 8 * 1024 * 1024u64)).unwrap();
        fs::write(&path, &header).unwrap();
        for (result, peak) in [
            sample(&|| Simulation::read_slot_snapshot_header(&path, SnapshotKind::Bc).map(|_| ())),
            sample(&|| Simulation::load_from_slot(&root, &id).map(|_| ())),
        ] {
            assert!(matches!(result, Err(SaveLoadError::Corrupt { .. })));
            assert!(
                peak <= ceiling * header.len(),
                "bounded decoding of save headers: {peak}"
            );
            eprintln!(
                "bounded decoding of save headers v{} used {peak} peak bytes",
                index + 1
            );
        }
        let compressed = CompressedBincode::encode(&(magic, 8 * 1024 * 1024u64)).unwrap();
        fs::write(&zip, &compressed).unwrap();
        assert!(matches!(
            Simulation::read_slot_snapshot_header(&zip, SnapshotKind::Zip),
            Err(SaveLoadError::Corrupt { .. })
        ));
        assert!(matches!(
            Simulation::load_from_slot(&root, &id),
            Err(SaveLoadError::Corrupt { .. })
        ));
        fs::remove_file(&zip).unwrap();
    }
    let world_cases = [
        ("resource_count", "", missing_resource),
        ("resource_bytes", "", incomplete_resource),
        ("vehicle_slots", "", missing_vehicle_record),
        ("human_slots", "", missing_human_record),
    ];
    for (name, resource, bytes) in world_cases.iter().chain(&malformed) {
        fs::write(&path, bytes).unwrap();
        ALLOCATIONS.set(Some(AllocationSample::default()));
        let result = Simulation::load_from_slot(&root, &id);
        let peak = ALLOCATIONS.replace(None).unwrap().peak;
        let Err(SaveLoadError::Corrupt { reason, .. }) = result else {
            panic!("{name}: not reported as corrupt");
        };
        // The case must stop in the decoder it is about.
        assert!(reason.contains(resource), "{name}: {reason}");
        assert!(
            peak <= ceiling * bytes.len(),
            "{name}: {peak} bytes for {} input bytes",
            bytes.len()
        );
        eprintln!(
            "G-decode candidate: {name}, {} input bytes, {peak} peak bytes, ratio {:.3}: {reason}",
            bytes.len(),
            peak as f64 / bytes.len() as f64
        );
    }
    fs::remove_dir_all(&root).unwrap();
}
