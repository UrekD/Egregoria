//! Records the P10 goal metrics on the stock city and on the zones2 core (plan §10.2(g)).
//!
//! `scenarios goal-baselines --json PATH [--days N] [--seeds A,B,C]` runs the
//! stock city of `growth_basic` for each seed to game day `N` (default 30) and
//! then the `zones2_city` core, and writes every goal's reading. The recorded
//! readings in `scenarios/baselines/p10_goal_baselines.json` justify the frozen
//! `GOAL_DEFS` thresholds.
use crate::builtin::{growth_basic, SCENARIOS};
use crate::ScenarioCtx;
use prototypes::TICKS_PER_DAY;
use serde::Serialize;
use simulation::economy::goals::{collect_inputs, GoalInputs, Reading, GOAL_DEFS};
use simulation::souls::demography::{life_day, Demography};
use simulation::{MapPreset, SimulationOptions};
use std::collections::BTreeMap;
use std::ffi::OsString;
use std::path::PathBuf;

const DEFAULT_DAYS: u64 = 30;
const DEFAULT_SEEDS: [u64; 3] = [1, 2, 3];

#[derive(Serialize)]
struct Run {
    label: String,
    game_days: f64,
    agents: usize,
    people: u64,
    inputs: BTreeMap<&'static str, serde_json::Value>,
    goals: Vec<GoalReading>,
}

#[derive(Serialize)]
struct GoalReading {
    id: u16,
    metric: String,
    threshold: u32,
    streak_days: u16,
    min_denominator: u32,
    reading: serde_json::Value,
}

fn describe(reading: Reading) -> serde_json::Value {
    match reading {
        Reading::NotListed => "not_listed".into(),
        Reading::Skip => "skip".into(),
        Reading::Value(value) => value.into(),
    }
}

fn record(label: String, ctx: &ScenarioCtx) -> Run {
    let day = life_day(ctx.sim.read::<Demography>().slice);
    let inputs = collect_inputs(&ctx.sim, day);
    let GoalInputs {
        people,
        employed,
        workforce,
        jobs_indexed,
        slots,
        secondary,
        agents,
        median_burden,
        burden_homes,
        children,
        coverage_share,
        seat_coverage_share,
        dependency_numerator,
        districts_with_tax_delta,
        professional_enabled,
    } = inputs;
    let inputs_json = BTreeMap::from([
        ("people", people.into()),
        ("employed", employed.into()),
        ("workforce", workforce.into()),
        ("jobs_indexed", jobs_indexed.into()),
        ("slots_open_total", serde_json::json!(slots)),
        ("secondary", secondary.into()),
        ("agents", agents.into()),
        ("median_burden", serde_json::json!(median_burden)),
        ("burden_homes", burden_homes.into()),
        ("school_age_children", children.into()),
        ("coverage_share", serde_json::json!(coverage_share)),
        ("seat_coverage_share", serde_json::json!(seat_coverage_share)),
        ("dependency_numerator", dependency_numerator.into()),
        ("districts_with_tax_delta", districts_with_tax_delta.into()),
        ("professional_enabled", professional_enabled.into()),
    ]);
    Run {
        label,
        game_days: ctx.sim.get_tick() as f64 / TICKS_PER_DAY as f64,
        agents: ctx.sim.world().humans.len(),
        people,
        inputs: inputs_json,
        goals: GOAL_DEFS
            .iter()
            .map(|goal| GoalReading {
                id: goal.id,
                metric: format!("{:?} {:?}", goal.metric, goal.cmp),
                threshold: goal.threshold,
                streak_days: goal.streak_days,
                min_denominator: goal.min_denominator,
                reading: describe(inputs.read(goal)),
            })
            .collect(),
    }
}

fn stock_seed(seed: u64, days: u64) -> Result<Run, String> {
    // Another seed needs a native-size Flat map; the city sits well inside it.
    let mut ctx = ScenarioCtx::new(SimulationOptions {
        seed,
        terrain_size: 16,
        preset: MapPreset::Flat,
        starting_money_bucks: 2_000_000,
        save_replay: false,
        ..SimulationOptions::LEGACY
    });
    growth_basic::build_city(&mut ctx)?;
    let remaining = (days * TICKS_PER_DAY).saturating_sub(ctx.sim.get_tick());
    ctx.run_ticks(remaining);
    Ok(record(format!("stock-seed-{seed}-day-{days}"), &ctx))
}

fn zones2_core() -> Result<Run, String> {
    let (scenario, options) = SCENARIOS
        .iter()
        .find(|(scenario, _)| scenario.name == "zones2_city")
        .ok_or("zones2_city is not registered")?;
    let mut ctx = ScenarioCtx::new(*options);
    // The fixture's own gates are not under test here; the state it reaches is.
    if let Err(error) = (scenario.run)(&mut ctx) {
        eprintln!("goal-baselines: zones2_city reported: {error}");
    }
    Ok(record("zones2-core-fixture".into(), &ctx))
}

pub fn cli(mut args: impl Iterator<Item = OsString>) -> Result<(), String> {
    let (mut json, mut days, mut seeds) = (None::<PathBuf>, DEFAULT_DAYS, DEFAULT_SEEDS.to_vec());
    while let Some(arg) = args.next() {
        let mut value = || {
            args.next()
                .and_then(|value| value.into_string().ok())
                .ok_or_else(|| format!("{arg:?} requires a value"))
        };
        match arg.to_str() {
            Some("--json") if json.is_none() => {
                json = Some(std::path::absolute(value()?).map_err(|error| error.to_string())?)
            }
            Some("--days") => days = value()?.parse().map_err(|_| "--days requires a number")?,
            Some("--seeds") => {
                seeds = value()?
                    .split(',')
                    .map(|seed| seed.parse().map_err(|_| "--seeds requires numbers".to_owned()))
                    .collect::<Result<_, _>>()?
            }
            _ => return Err(format!("unexpected goal-baselines argument {arg:?}")),
        }
    }
    let json = json.ok_or("goal-baselines requires --json PATH")?;
    let mut runs = Vec::new();
    for seed in seeds {
        runs.push(stock_seed(seed, days)?);
        println!("goal-baselines: recorded stock seed {seed}");
    }
    runs.push(zones2_core()?);
    let text = serde_json::to_string_pretty(&runs).map_err(|error| error.to_string())?;
    std::fs::write(&json, text + "\n").map_err(|error| error.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The thresholds were frozen against the readings in this file. Changing a
    /// `GOAL_DEFS` row needs new baselines (`scenarios goal-baselines`).
    #[test]
    fn goal_defs_are_frozen_at_the_recorded_baselines() {
        let runs: Vec<serde_json::Value> =
            serde_json::from_str(include_str!("../baselines/p10_goal_baselines.json")).unwrap();
        assert_eq!(runs.len(), DEFAULT_SEEDS.len() + 1);
        for run in &runs {
            let goals = run["goals"].as_array().unwrap();
            assert_eq!(goals.len(), GOAL_DEFS.len(), "{}", run["label"]);
            for (recorded, goal) in goals.iter().zip(GOAL_DEFS) {
                let expected = serde_json::json!({
                    "id": goal.id,
                    "metric": format!("{:?} {:?}", goal.metric, goal.cmp),
                    "threshold": goal.threshold,
                    "streak_days": goal.streak_days,
                    "min_denominator": goal.min_denominator,
                });
                for key in ["id", "metric", "threshold", "streak_days", "min_denominator"] {
                    assert_eq!(
                        recorded[key], expected[key],
                        "goal {} {key} in {}",
                        goal.id, run["label"]
                    );
                }
            }
        }
    }
}
