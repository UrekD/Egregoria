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
        // Seed a cleanup backlog larger than one stroke through the saved representation.
        let mut districts: Districts = serde_json::from_value(serde_json::json!({
            "next_id": 3, "defs": {}, "cells": {}, "receipts": {}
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
        assert_eq!(districts.cells.len(), count - (budget - 1));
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
    for _ in 1..(count + 1).div_ceil(budget) {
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

#[test]
fn district_removal_drains_reopened_empty_backlog_within_budget() {
    scenarios::runner::ensure_repo_root_cwd();
    simulation::init::init();
    let sim = Simulation::new_game(&NewGameOptions {
        preset: MapPreset::Flat,
        terrain_chunks: NewGameOptions::MIN_TERRAIN_CHUNKS,
        ..NewGameOptions::default()
    })
    .unwrap();
    let budget = district_removal_cell_budget(&sim.map());
    let count = 2 * budget + 1;
    let mut districts: Districts = serde_json::from_value(serde_json::json!({
        "next_id": count, "defs": {}, "cells": {}, "receipts": {}
    }))
    .unwrap();
    districts.defs.extend((0..count as u32).rev().map(|id| {
        (
            DistrictID(id),
            District {
                name: format!("District {id}"),
                color: 0,
                policy: Policy::default(),
                state: DistrictState::Removing,
            },
        )
    }));
    *sim.write::<Districts>() = districts;

    let mut continuous = reopen(&sim, 1);
    let mut schedule = Simulation::schedule();
    let check_tick = |sim: &Simulation, tick: usize| {
        let districts = sim.read::<Districts>();
        let deleted = (tick * budget).min(count);
        assert_eq!(
            districts.defs.len(),
            count - deleted,
            "tick {tick} must respect the empty-definition budget"
        );
        assert!(districts
            .defs
            .keys()
            .map(|id| id.0)
            .eq(deleted as u32..count as u32));
        assert_eq!(
            districts.removed_last_tick,
            (count - (tick - 1) * budget).min(budget)
        );
    };

    continuous.tick(&mut schedule, []);
    check_tick(&continuous, 1);
    let mut resumed = reopen(&continuous, 2);
    assert_eq!(resumed.hashes(), continuous.hashes());
    let mut resumed_schedule = Simulation::schedule();
    for tick in 2..=count.div_ceil(budget) {
        continuous.tick(&mut schedule, []);
        resumed.tick(&mut resumed_schedule, []);
        check_tick(&continuous, tick);
        check_tick(&resumed, tick);
        assert_eq!(resumed.hashes(), continuous.hashes());
    }
    resumed.tick(&mut resumed_schedule, []);
    assert_eq!(resumed.read::<Districts>().removed_last_tick, 0);
}
