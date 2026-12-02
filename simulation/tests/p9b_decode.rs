use std::collections::BTreeMap;

use common::saveload::{Bincode, CompressedBincode, Encoder};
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

#[test]
fn p9b_dispatch_decode_is_bounded_against_the_parent_allocation_ceiling() {
    std::env::set_current_dir(concat!(env!("CARGO_MANIFEST_DIR"), "/..")).unwrap();
    simulation::init::init();

    const HUGE: u64 = 1 << 40;
    let valid = include_bytes!("../src/tests/fixtures/p9b-v0141-moving.bc");
    let (version, world, mut resources): (String, World, BTreeMap<String, Vec<u8>>) =
        Bincode::decode(valid).unwrap();
    resources.remove("closure_sweeps").unwrap();
    let valid = Bincode::encode(&(&version, &world, &resources)).unwrap();
    let empty = World::default();
    let missing_resource = Bincode::encode(&(&version, &empty, HUGE)).unwrap();
    let incomplete_resource = Bincode::encode(&(&version, &empty, 1u64, "map", HUGE, 0u8)).unwrap();
    let missing_vehicle_record = Bincode::encode(&(&version, HUGE)).unwrap();
    let missing_human_record = Bincode::encode(&(&version, &empty.vehicles, HUGE)).unwrap();
    let nested_station = Bincode::encode(&HUGE).unwrap();
    let nested_alarms = Bincode::encode(&(0u64, 0u64, HUGE)).unwrap();
    let nested_trailer = Bincode::encode(&(0u64, 0u64, 0u64, 0u64, 0u64, 0u64, HUGE)).unwrap();
    let valid_fleet = resources["fire_fleet"].clone();
    let malformed = [nested_station, nested_alarms, nested_trailer].map(|fleet| {
        resources.insert("fire_fleet".to_owned(), fleet);
        Bincode::encode(&(&version, &world, &resources)).unwrap()
    });
    resources.insert("fire_fleet".to_owned(), valid_fleet);
    resources.insert("fire_maintenance".to_owned(), Bincode::encode(&HUGE).unwrap());
    let malformed_maintenance = Bincode::encode(&(&version, &world, &resources)).unwrap();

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
    let migrated = Simulation::load_from_slot(&root, &id).unwrap();
    let site = migrated.map().buildings().keys().next().unwrap();
    let current = Bincode::encode(&migrated).unwrap();
    let (release, current_world, mut current_resources): (String, World, BTreeMap<String, Vec<u8>>) =
        Bincode::decode(&current).unwrap();
    let prefix = (
        Some(prototypes::Tick(0)),
        migrated.get_tick() / prototypes::TICKS_PER_MINUTE + 1,
        None::<simulation::map::BuildingID>,
        None::<simulation::service_demand::Visit>,
    );
    let oversized_injuries = Bincode::encode(&(prefix, 0usize, 1usize, site, 0u64, HUGE)).unwrap();
    let duplicate_sites = Bincode::encode(&(prefix, 2usize, site, prototypes::Tick(0), site)).unwrap();
    let invalid_new_resources = [
        ("service_demand", oversized_injuries),
        ("service_demand", duplicate_sites),
        ("fleet_garbage", Bincode::encode(&HUGE).unwrap()),
    ].map(|(name, data)| {
        let old = current_resources.insert(name.into(), data).unwrap();
        let bytes = Bincode::encode(&(&release, &current_world, &current_resources)).unwrap();
        current_resources.insert(name.into(), old);
        bytes
    });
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
            assert!(peak <= ceiling * header.len(), "bounded decoding of save headers: {peak}");
            eprintln!("bounded decoding of save headers v{} used {peak} peak bytes", index + 1);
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
    for (name, bytes) in [
        ("resource_count", missing_resource.as_slice()),
        ("resource_bytes", incomplete_resource.as_slice()),
        ("vehicle_slots", missing_vehicle_record.as_slice()),
        ("human_slots", missing_human_record.as_slice()),
        ("fleet_stations", malformed[0].as_slice()),
        ("fleet_alarms", malformed[1].as_slice()),
        ("fleet_dispatch", malformed[2].as_slice()),
        ("fleet_maintenance", malformed_maintenance.as_slice()),
        ("demand_injuries", invalid_new_resources[0].as_slice()),
        ("demand_duplicate_site", invalid_new_resources[1].as_slice()),
        ("fleet_garbage", invalid_new_resources[2].as_slice()),
    ] {
        fs::write(&path, bytes).unwrap();
        ALLOCATIONS.set(Some(AllocationSample::default()));
        let result = Simulation::load_from_slot(&root, &id);
        let peak = ALLOCATIONS.replace(None).unwrap().peak;
        assert!(
            matches!(result, Err(SaveLoadError::Corrupt { .. })),
            "{name}"
        );
        assert!(
            peak <= ceiling * bytes.len(),
            "{name}: {peak} bytes for {} input bytes",
            bytes.len()
        );
        eprintln!(
            "G-decode candidate: {name}, {} input bytes, {peak} peak bytes, ratio {:.3}",
            bytes.len(),
            peak as f64 / bytes.len() as f64
        );
    }
    fs::remove_dir_all(&root).unwrap();
}
