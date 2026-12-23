//! PI-HOTFIX-0161-F item 2: the largest offered map ("Large (80)") must
//! generate, save and reload within the snapshot budget. The simulation layer
//! already sizes its water/terrain systems for 80 chunks per axis; the native
//! renderer bound (`MAX_NATIVE_LAND_SIDE`) has to cover that too.

use std::time::Instant;

use common::saveload::SnapshotRevision;

use crate::{MapPreset, NewGameOptions, Simulation};

#[test]
fn hotfix_0161_f_80_chunk_map_creates_saves_and_reloads() {
    crate::tests::init_test_simulation();

    // The native renderer bound must cover the largest offered map, otherwise
    // New Game rejects the "Large (80)" preset it advertises.
    assert!(
        crate::map::MAX_NATIVE_LAND_SIDE >= NewGameOptions::MAX_TERRAIN_CHUNKS,
        "MAX_NATIVE_LAND_SIDE {} < MAX_TERRAIN_CHUNKS {}",
        crate::map::MAX_NATIVE_LAND_SIDE,
        NewGameOptions::MAX_TERRAIN_CHUNKS,
    );

    let options = NewGameOptions {
        preset: MapPreset::Procedural,
        seed: 0x0161_f00d,
        terrain_chunks: NewGameOptions::MAX_TERRAIN_CHUNKS,
        ..NewGameOptions::default()
    };

    let gen_start = Instant::now();
    let sim = Simulation::new_game_with_replay(&options).unwrap();
    let gen = gen_start.elapsed();
    assert_eq!(sim.map().environment().size(), (80, 80));

    let save_start = Instant::now();
    let encoded = sim.encode_slot(SnapshotRevision::new(1)).unwrap();
    let save = save_start.elapsed();
    let bytes = encoded.into_snapshot_bytes();

    let load_start = Instant::now();
    let loaded = Simulation::load_compressed_snapshot(&bytes, crate::MAX_SNAPSHOT_BYTES).unwrap();
    let load = load_start.elapsed();

    assert_eq!(loaded.map().environment().size(), (80, 80));
    assert!(
        bytes.len() < crate::MAX_SNAPSHOT_BYTES,
        "80-chunk save is {} bytes, over the {} byte limit",
        bytes.len(),
        crate::MAX_SNAPSHOT_BYTES,
    );

    eprintln!(
        "hotfix-0161-f 80-chunk map: gen {gen:?}, save {} bytes in {save:?}, reload {load:?}",
        bytes.len()
    );
}
