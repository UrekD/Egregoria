use geom::Vec2;
use simulation::map::districts::{
    district_removal_cell_budget, District, DistrictID, DistrictState, Districts, Policy,
    DISTRICT_CELL_M, MAX_DISTRICT_PAINT_CELLS,
};
use simulation::{MapPreset, NewGameOptions, Simulation, SnapshotRevision};

fn reopen(sim: &Simulation, revision: u128) -> Simulation {
    let bytes = sim
        .encode_slot(SnapshotRevision::new(revision))
        .unwrap()
        .into_snapshot_bytes();
    Simulation::load_compressed_snapshot(&bytes, usize::MAX).unwrap()
}

#[test]
fn district_removal_resumes_after_reload_mid_cleanup() {
    scenarios::runner::ensure_repo_root_cwd();
    simulation::init::init();
    let sim = Simulation::new_game(&NewGameOptions {
        preset: MapPreset::Flat,
        terrain_chunks: NewGameOptions::MIN_TERRAIN_CHUNKS,
        ..NewGameOptions::default()
    })
    .unwrap();
    let id = DistrictID(0);
    let other = DistrictID(1);
    let empty = DistrictID(2);
    let policy = Policy {
        tax_delta_permille: [30, 0, 0, 0],
        ..Policy::default()
    };
    let extent = sim.map().environment().bounds().size() / DISTRICT_CELL_M;
    let height = extent.y as usize;
    let budget = district_removal_cell_budget(&sim.map());
    let primary_cells = MAX_DISTRICT_PAINT_CELLS + 1;
    let other_cells = budget / 2;
    let count = primary_cells + other_cells;
    assert!(extent.x as usize * height >= count);
    {
        // Seed the slot through the saved representation while edits are staged.
        let mut districts: Districts = serde_json::from_value(serde_json::json!({
            "next_id": 3, "defs": {}, "cells": {}
        }))
        .unwrap();
        for (id, name) in [(id, "Riverside"), (other, "Market"), (empty, "Empty")] {
            districts.defs.insert(
                id,
                District {
                    name: name.into(),
                    color: id.0 as u8,
                    policy,
                    state: DistrictState::Removing,
                },
            );
        }
        districts.cells.extend((0..count).map(|index| {
            let cell = ((index / height) as i32, (index % height) as i32);
            let owner = if index < primary_cells { id } else { other };
            (cell, owner)
        }));
        *sim.write::<Districts>() = districts;
    }

    let mut continuous = reopen(&sim, 1);
    assert_eq!(continuous.hashes(), sim.hashes());
    assert_eq!(continuous.read::<Districts>().cells.len(), count);
    assert!(continuous.read::<Districts>().defs.contains_key(&empty));
    let mut schedule = Simulation::schedule();
    continuous.tick(&mut schedule, []);
    {
        let districts = continuous.read::<Districts>();
        assert_eq!(districts.cells.len(), count - budget);
        assert_eq!(districts.removed_last_tick, budget);
        assert!(
            !districts.defs.contains_key(&empty),
            "empty district must be deleted on the first tick"
        );
        let (&(x, y), &owner) = districts.cells.first_key_value().unwrap();
        assert_eq!(owner, id);
        assert_eq!(districts.cells_by_district[&other].len(), other_cells);
        let point = (Vec2::new(x as f32, y as f32) + Vec2::splat(0.5)) * DISTRICT_CELL_M;
        assert_eq!(districts.at(point), None);
        assert_eq!(districts.policy_at(point), Policy::default());
    }

    let mut resumed = reopen(&continuous, 2);
    assert_eq!(resumed.hashes(), continuous.hashes());
    let mut resumed_schedule = Simulation::schedule();
    for _ in 1..count.div_ceil(budget) {
        for (sim, schedule) in [
            (&mut continuous, &mut schedule),
            (&mut resumed, &mut resumed_schedule),
        ] {
            let before = sim.read::<Districts>().cells.len();
            sim.tick(schedule, []);
            let districts = sim.read::<Districts>();
            assert_eq!(districts.removed_last_tick, before.min(budget));
            assert_eq!(districts.cells.len(), before.saturating_sub(budget));
        }
        assert_eq!(resumed.hashes(), continuous.hashes());
    }
    assert!(resumed.read::<Districts>().defs.is_empty());
    resumed.tick(&mut resumed_schedule, []);
    assert_eq!(resumed.read::<Districts>().removed_last_tick, 0);
}
