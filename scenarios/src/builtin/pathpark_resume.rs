//! A resumed PathPark city matches the uninterrupted one at every tick.
//!
//! The smoke city of `determinism` has no driveways or property parking, so its
//! resume check cannot see their state. This city is zoned with low-density homes
//! whose parcels hold their own parking, plus shops, offices and industry, and keeps
//! growing; one run saves, loads and continues beside the run that never stopped.

use crate::builders::{grid_city, paint_zone_blocks, place_company, CommandSink};
use crate::ScenarioCtx;
use geom::vec2;
use simulation::map::Density::Low;
use simulation::map::ZoneKind::{Commercial, Industrial, Office, Residential};
use simulation::map::{Density, ZoneCell, ZoneKind};
use simulation::souls::human;
use simulation::{MapPreset, SimulationOptions};
use std::collections::BTreeMap;

const AGENTS: usize = 1_000;
const SIDE: u32 = 14;
const SPACING: f32 = 130.0;
/// Ticks before the save, long enough for residents to start commuting and parking.
const BEFORE_SAVE: u64 = 3_000;
/// Ticks compared after the save, one by one.
const AFTER_SAVE: u64 = 3_000;

const OPTIONS: SimulationOptions = SimulationOptions {
    save_replay: false,
    terrain_size: 24,
    preset: MapPreset::Flat,
    seed: 625,
    starting_money_bucks: 8_000_000,
    ..SimulationOptions::LEGACY
};

pub fn verify_resumed() -> Result<(), String> {
    let mut straight = ScenarioCtx::new(OPTIONS);
    build_city(&mut straight)?;
    straight.run_ticks(BEFORE_SAVE);
    let mut resumed = ScenarioCtx::from_sim(straight.round_tripped()?);
    for tick in 1..=AFTER_SAVE {
        straight.run_ticks(1);
        resumed.run_ticks(1);
        let (expected, actual) = (straight.sim.hashes(), resumed.sim.hashes());
        let differing: Vec<_> = expected
            .iter()
            .filter(|(name, hash)| actual.get(*name) != Some(*hash))
            .map(|(name, _)| name.as_str())
            .collect();
        if !differing.is_empty() {
            return Err(format!(
                "pathpark resume: {differing:?} differ {tick} ticks after the save at tick {}",
                straight.sim.get_tick() - tick
            ));
        }
    }
    Ok(())
}

fn zone(kind: ZoneKind, density: Density) -> ZoneCell {
    ZoneCell { kind, density }
}

fn build_city(ctx: &mut ScenarioCtx) -> Result<(), String> {
    let origin = vec2(224.0, 224.0);
    grid_city(ctx, origin, SIDE, SIDE, SPACING);
    for (name, offset) in [
        ("water-pump", vec2(-30.0, 50.0)),
        ("sewage-outlet", vec2(-30.0, 350.0)),
    ] {
        place_company(ctx, name, origin + offset).ok_or(format!("could not place {name}"))?;
    }
    let lots = {
        let map = ctx.sim.map();
        let mut lots: Vec<_> = map
            .lots()
            .values()
            .map(|lot| (lot.id, lot.shape.center()))
            .collect();
        lots.sort_unstable_by_key(|(id, _)| *id);
        lots
    };
    let mut residents = 0;
    let mut placed = BTreeMap::<&str, usize>::new();
    for (lot, center) in lots {
        let col = ((center.x - origin.x) / SPACING).floor() as i32;
        let row = ((center.y - origin.y) / SPACING).floor() as i32;
        let (name, cell, cap) = match col.rem_euclid(5) {
            0 => (
                "commercial",
                zone(Commercial, if row % 3 == 0 { Density::Medium } else { Low }),
                AGENTS / 50,
            ),
            3 if row % 2 == 0 => ("office", zone(Office, Density::Medium), AGENTS / 120),
            3 => ("industrial", zone(Industrial, Low), AGENTS / 150),
            _ => ("res-low", zone(Residential, Low), usize::MAX),
        };
        if cell.kind == Residential && residents >= AGENTS
            || placed.get(name).copied().unwrap_or(0) >= cap
        {
            continue;
        }
        let Ok(site) = ctx.sim.place_zoned_growable(lot, cell) else {
            continue;
        };
        *placed.entry(name).or_default() += 1;
        if cell.kind == Residential {
            let slots = (site.housing_slots as usize).min(AGENTS - residents);
            for _ in 0..slots {
                human::spawn_human(&mut ctx.sim, site.building)
                    .ok_or("could not house a resident")?;
            }
            residents += slots;
        }
    }
    if residents < AGENTS {
        return Err(format!("the city houses {residents} of {AGENTS} residents"));
    }
    ctx.flush();
    // Leave painted-but-empty blocks so growth keeps placing parcels with parking.
    paint_zone_blocks(
        ctx,
        origin + vec2(0.0, SPACING * (SIDE as f32 - 3.0)),
        SPACING,
        (0..SIDE - 1).flat_map(|x| [(x, 0, Residential, Low), (x, 1, Commercial, Low)]),
    );
    Ok(())
}
