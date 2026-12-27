//! How often ordinary road edits succeed in a city people live in: a fixed set of roads
//! across the blocks of the demo cities, and roundabouts from their junctions. Every edit
//! starts from the same saved city and does what the road tools do: preview, quote, place.
use super::{demo_cities, p8_tram::load_slot};
use geom::{vec2, Vec2};
use serde_json::{json, Value};
use simulation::map::{
    LanePattern, LanePatternBuilder, Map, MapProject, ProjectFilter, ProjectKind, RoundaboutPolicy,
};
use simulation::world_command::{CommandOutcomes, Rejection, WorldCommand};
use simulation::Simulation;
use std::collections::BTreeMap;
use std::ffi::OsString;
use std::path::{Path, PathBuf};

/// The work the road tool spends on a preview while the pointer moves.
const HOVER_WORK: usize = 1_048_576;
/// How often a refusal that passes with time is tried again, and for how long.
const RETRY_TICKS: u64 = 8;
const RETRY_LIMIT_TICKS: u64 = 1_500;
/// The city goes on this long after an edit that was made while it runs.
const AFTER_TICKS: u64 = 250;
const ROADS: usize = 40;
const ROUNDABOUTS: usize = 20;
const SPACING: f32 = 100.0;

struct City {
    slot: &'static str,
    origin: Vec2,
    junctions: usize,
    /// Starter Town is saved empty and has to grow first.
    warmup_ticks: u64,
}

#[derive(Clone)]
enum Edit {
    /// One road, or several in a row, each from the end of the last one.
    Road(&'static str, Vec<Vec2>),
    Roundabout(Vec2),
}

struct Trial {
    edit: String,
    hover: String,
    result: String,
    waited: Option<u64>,
}

/// `count` roads over the blocks of the grid, in turn of every shape. Offsets are in blocks.
fn roads(city: &City) -> Vec<Edit> {
    let shapes: [(&str, &[Vec2]); 8] = [
        ("across", &[vec2(0.5, 0.0), vec2(0.5, 1.0)]),
        ("across", &[vec2(0.0, 0.5), vec2(1.0, 0.5)]),
        ("slanted", &[vec2(0.3, 0.0), vec2(0.7, 1.0)]),
        ("slanted", &[vec2(0.0, 0.7), vec2(1.0, 0.3)]),
        ("junction-road", &[vec2(0.0, 0.0), vec2(0.5, 1.0)]),
        ("diagonal", &[vec2(0.0, 0.0), vec2(1.0, 1.0)]),
        ("dead-end", &[vec2(0.6, 0.0), vec2(0.6, 0.6)]),
        (
            "three-blocks",
            &[
                vec2(0.4, 0.0),
                vec2(0.4, 1.0),
                vec2(0.4, 2.0),
                vec2(0.4, 3.0),
            ],
        ),
    ];
    let side = city.junctions - 1;
    (0..ROADS)
        .map(|i| {
            let (name, points) = shapes[i % shapes.len()];
            let cell = (i * if side > 3 { 27 } else { 7 } + i / shapes.len() * 5) % (side * side);
            let height = points.last().unwrap().y.ceil() as usize;
            let cell = vec2(
                (cell % side) as f32,
                (cell / side).min(side - height) as f32,
            );
            let points = points.iter().map(|&p| city.origin + (cell + p) * SPACING);
            Edit::Road(name, points.collect())
        })
        .collect()
}

fn roundabouts(city: &City, map: &Map) -> Vec<Edit> {
    let n = city.junctions;
    (0..n * n)
        .map(|i| {
            let i = i * 13 % (n * n);
            city.origin + vec2((i % n) as f32, (i / n) as f32) * SPACING
        })
        .filter(|&at| match project(map, at).kind {
            ProjectKind::Intersection(id) => map.intersections()[id].roads.len() >= 3,
            _ => false,
        })
        .take(ROUNDABOUTS)
        .map(Edit::Roundabout)
        .collect()
}

fn project(map: &Map, at: Vec2) -> MapProject {
    let height = map.environment().height(at).unwrap_or_default();
    map.project(
        at.z(height),
        5.0,
        ProjectFilter::ROAD | ProjectFilter::INTER,
    )
}

fn build(sim: &Simulation, edit: &Edit, leg: usize, pattern: &LanePattern) -> WorldCommand {
    let map = sim.map();
    match edit {
        Edit::Road(_, points) => WorldCommand::MapReplaceConnection {
            quote: None,
            from: project(&map, points[leg]),
            to: project(&map, points[leg + 1]),
            inter: None,
            pat: pattern.clone(),
        },
        &Edit::Roundabout(at) => {
            let ProjectKind::Intersection(id) = project(&map, at).kind else {
                panic!("the junction at {at:?} is gone")
            };
            let junction = &map.intersections()[id];
            let mut turn = junction.turn_policy;
            turn.roundabout = Some(RoundaboutPolicy {
                radius: RoundaboutPolicy::min_radius(junction.roads.len())
                    .unwrap_or(RoundaboutPolicy::MAX_RADIUS),
            });
            WorldCommand::MapConvertRoundabout {
                inter: id,
                turn,
                light: junction.light_policy,
                force: false,
                quote: None,
            }
        }
    }
}

fn transient(reason: Rejection) -> bool {
    matches!(
        reason,
        Rejection::BusyConflict | Rejection::StaleRoadQuote | Rejection::DemolitionInProgress
    )
}

/// What a click does: a full preview, and the command with the quote the player accepted.
fn place(sim: &mut Simulation, mut command: WorldCommand) -> Result<(), Rejection> {
    let preview = command.preview(sim)?;
    match &mut command {
        WorldCommand::MapReplaceConnection { quote, .. } => *quote = preview.replacement_quote,
        WorldCommand::MapConvertRoundabout { quote, .. } => *quote = preview.roundabout_quote,
        _ => unreachable!(),
    }
    sim.apply_commands([&command]);
    match sim.read::<CommandOutcomes>().rejections_for(0).first() {
        Some(&(_, reason)) => Err(reason),
        None => Ok(()),
    }
}

fn attempt(sim: &mut Simulation, edit: &Edit, running: bool) -> Trial {
    let pattern = LanePatternBuilder::default().build();
    let mut schedule = Simulation::schedule();
    let mut run = |sim: &mut Simulation, ticks: u64| {
        for _ in 0..ticks {
            sim.tick(&mut schedule, []);
        }
    };
    let (name, legs) = match edit {
        Edit::Road(name, points) => {
            let from = points[0];
            (
                format!("{name} from {:.0},{:.0}", from.x, from.y),
                points.len() - 1,
            )
        }
        Edit::Roundabout(at) => (format!("roundabout at {:.0},{:.0}", at.x, at.y), 1),
    };
    let hover = build(sim, edit, 0, &pattern).preview_with_work_limit(sim, HOVER_WORK);
    let mut trial = Trial {
        edit: name,
        hover: hover.map_or_else(|reason| format!("{reason:?}"), |_| "ok".into()),
        result: "ok".into(),
        waited: None,
    };
    for leg in 0..legs {
        let command = build(sim, edit, leg, &pattern);
        let Err(mut reason) = place(sim, command) else {
            if running {
                run(sim, RETRY_TICKS);
            }
            continue;
        };
        trial.result = format!("{reason:?}");
        let mut waited = 0;
        while running && transient(reason) && waited < RETRY_LIMIT_TICKS {
            run(sim, RETRY_TICKS);
            waited += RETRY_TICKS;
            let command = build(sim, edit, leg, &pattern);
            match place(sim, command) {
                Ok(()) => {
                    trial.waited = Some(waited);
                    break;
                }
                Err(next) => reason = next,
            }
        }
        if trial.waited.is_none() {
            trial.result = format!("{reason:?}");
        }
        if legs > 1 {
            trial.edit += &format!(" (part {} of {legs})", leg + 1);
        }
        break;
    }
    if running {
        run(sim, AFTER_TICKS);
    }
    trial
}

fn counts<'a>(values: impl Iterator<Item = &'a str>) -> Value {
    let mut counts = BTreeMap::<_, usize>::new();
    for value in values {
        *counts.entry(value).or_default() += 1;
    }
    json!(counts)
}

/// Tries the set on one city and returns the report and the share that succeeded in percent.
fn measure(
    root: &Path,
    slot: &str,
    edits: &[Edit],
    running: bool,
) -> Result<(Value, usize), String> {
    let mut trials = Vec::new();
    for (i, edit) in edits.iter().enumerate() {
        let mut sim = load_slot(root, slot)?;
        if running {
            // Meet a different moment of the traffic each time.
            let mut schedule = Simulation::schedule();
            for _ in 0..i * 20 {
                sim.tick(&mut schedule, []);
            }
        }
        let trial = attempt(&mut sim, edit, running);
        println!(
            "  {} | hover {} | {}{}",
            trial.edit,
            trial.hover,
            trial.result,
            trial
                .waited
                .map_or_else(String::new, |ticks| format!(", placed after {ticks} ticks")),
        );
        trials.push(trial);
    }
    let placed = trials
        .iter()
        .filter(|trial| trial.result == "ok" || trial.waited.is_some())
        .count();
    let at_once = trials.iter().filter(|trial| trial.result == "ok").count();
    let mut waits: Vec<_> = trials.iter().filter_map(|trial| trial.waited).collect();
    waits.sort_unstable();
    let percent = placed * 100 / trials.len().max(1);
    let report = json!({
        "edits": trials.len(),
        "placed_at_once": at_once,
        "placed": placed,
        "percent": percent,
        "wait_ticks": waits,
        "hover": counts(trials.iter().map(|trial| trial.hover.as_str())),
        "click": counts(trials.iter().map(|trial| trial.result.as_str())),
        "refused": counts(trials.iter()
            .filter(|trial| trial.result != "ok" && trial.waited.is_none())
            .map(|trial| trial.result.as_str())),
    });
    Ok((report, percent))
}

/// `scenarios road-use --root DIR [--min-percent N]`. DIR holds the slots of `demo-cities`.
/// The grown copy of Starter Town is saved next to them.
pub fn cli(mut args: impl Iterator<Item = OsString>) -> Result<(), String> {
    let usage = || "usage: scenarios road-use --root DIR [--min-percent N]".to_owned();
    let mut root = None;
    let mut minimum = 0;
    while let Some(arg) = args.next() {
        let value = args.next().ok_or_else(usage)?;
        match arg.to_str() {
            Some("--root") if root.is_none() => {
                root = Some(std::path::absolute(PathBuf::from(value)).map_err(|e| e.to_string())?)
            }
            Some("--min-percent") => {
                minimum = value
                    .to_str()
                    .and_then(|v| v.parse().ok())
                    .ok_or_else(usage)?
            }
            _ => return Err(usage()),
        }
    }
    let root = root.ok_or_else(usage)?;
    let cities = [
        City {
            slot: "starter_town",
            origin: demo_cities::STARTER_ORIGIN,
            junctions: 4,
            warmup_ticks: 2 * simulation::economy::TICKS_PER_BUDGET_DAY
                + 8 * prototypes::TICKS_PER_HOUR,
        },
        City {
            slot: "showcase_city",
            origin: demo_cities::SHOWCASE_ORIGIN,
            junctions: 9,
            warmup_ticks: 0,
        },
    ];
    let mut report = BTreeMap::new();
    let mut short = Vec::new();
    for city in cities {
        let mut slot = city.slot.to_owned();
        if city.warmup_ticks > 0 {
            let mut sim = load_slot(&root, &slot)?;
            slot += "_grown";
            let mut schedule = Simulation::schedule();
            for _ in 0..city.warmup_ticks {
                sim.tick(&mut schedule, []);
            }
            demo_cities::publish(&sim, &root, &slot, "Grown Starter Town")?;
        }
        let sim = load_slot(&root, &slot)?;
        println!(
            "{slot}: {} residents, {} vehicles, {} buildings",
            sim.world().humans.len(),
            sim.world().vehicles.len(),
            sim.map().buildings().len(),
        );
        let sets = [
            ("roads", roads(&city)),
            ("roundabouts", roundabouts(&city, &sim.map())),
        ];
        drop(sim);
        for (kind, edits) in sets {
            for (mode, running) in [("paused", false), ("running", true)] {
                let key = format!("{slot} {kind} {mode}");
                println!("{key}");
                let (counts, percent) = measure(&root, &slot, &edits, running)?;
                if percent < minimum {
                    short.push(format!("{key}: {percent} %"));
                }
                report.insert(key, counts);
            }
        }
    }
    println!(
        "{}",
        serde_json::to_string_pretty(&report).map_err(|e| e.to_string())?
    );
    if short.is_empty() {
        Ok(())
    } else {
        Err(format!(
            "Fewer than {minimum} % of the edits were placed: {}",
            short.join(", ")
        ))
    }
}
