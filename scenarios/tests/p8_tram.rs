//! TRAM-TRE0 gate tests. The synthetic tests run anywhere; the Lesce Town record needs the
//! rebuilt slot and is ignored by default:
//!
//! ```sh
//! P8_TRAM_SLOT_ROOT=/abs/slot/root cargo test --locked --release -p scenarios \
//!     --features tram-benchmark --test p8_tram p8_tram_tre0_record -- --ignored --nocapture
//! ```
//!
//! TRAM-TRE0b runs the same record on a quiet-hour copy (`p8_tram_tre0b_record`, same flags,
//! plus `P8_TRAM_WORK_ROOT=/abs/scratch` where the advanced copy is published).

use geom::{vec2, Vec2};
use scenarios::builders::grid_city;
use scenarios::builtin::p8_tram::*;
use scenarios::ScenarioCtx;
use simulation::map::LaneKind;
use simulation::map_dynamic::{Destination, Router, Transit};
use simulation::souls::human::{spawn_human, HumanDecisionKind};
use simulation::world_command::{CommandOutcomes, WorldCommand};
use simulation::{Simulation, SimulationOptions};

const ORIGIN: Vec2 = vec2(600.0, 600.0);
const RING: usize = 12;

fn options() -> SimulationOptions {
    SimulationOptions {
        save_replay: false,
        terrain_size: 0,
        ..SimulationOptions::LEGACY
    }
}

fn grid(nx: u32, ny: u32, spacing: f32) -> ScenarioCtx {
    let mut ctx = ScenarioCtx::new(options());
    ctx.sim = Simulation::new_authored_flat(10, 0).unwrap();
    assert!(!grid_city(&mut ctx, ORIGIN, nx, ny, spacing)
        .roads
        .is_empty());
    ctx
}

fn apply(sim: &mut Simulation, command: WorldCommand) {
    sim.apply_commands([&command]);
    let outcomes = sim.read::<CommandOutcomes>();
    assert!(outcomes.last.is_empty(), "{:?}", outcomes.last);
}

#[test]
fn g_b0_a_bus_lane_cannot_be_authored_on_a_disposable_copy() {
    let mut ctx = grid(3, 2, 200.0);
    let before = ctx.sim.hashes();
    let measured = measure_bus_lane(&mut ctx.sim).unwrap();
    assert!(!measured.bus_lane_authorable, "{measured:?}");
    assert!(!measured.command_accepted, "{measured:?}");
    assert_eq!(measured.bus_lanes_before, 0);
    assert_eq!(measured.bus_lanes_after, 0);
    assert_eq!(
        measured.preview_rejection.as_deref(),
        Some("InvalidRoadPattern")
    );
    assert_eq!(
        measured.command_rejection.as_deref(),
        Some("InvalidRoadPattern")
    );
    assert_eq!(
        ctx.sim.hashes(),
        before,
        "a refused edit must not change any hash"
    );
}

/// A bus line over two houses and a rider, for the observer tests.
fn rider_city() -> ScenarioCtx {
    let mut ctx = grid(5, 2, 120.0);
    let stops: Vec<_> = [([0u8, 0u8], [1u8, 0u8]), ([2, 0], [3, 0]), ([4, 0], [4, 1])]
        .iter()
        .map(|&(from, to)| {
            let command = {
                let map = ctx.sim.map();
                let point = |[x, y]: [u8; 2]| ORIGIN + vec2(f32::from(x), f32::from(y)) * 120.0;
                let lane = map
                    .lanes()
                    .values()
                    .filter(|lane| lane.kind == LaneKind::Driving)
                    .find(|lane| {
                        map.intersections()[lane.src]
                            .pos
                            .xy()
                            .is_close(point(from), 1.0)
                            && map.intersections()[lane.dst]
                                .pos
                                .xy()
                                .is_close(point(to), 1.0)
                    })
                    .unwrap();
                let (pos, dir) = lane.points.point_dir_along(lane.points.length() / 2.0);
                WorldCommand::TransitAddStop { pos, dir: dir.xy() }
            };
            let known: Vec<_> = ctx.sim.read::<Transit>().stops.keys().collect();
            apply(&mut ctx.sim, command);
            let stop = ctx
                .sim
                .read::<Transit>()
                .stops
                .keys()
                .find(|s| !known.contains(s));
            stop.unwrap()
        })
        .collect();
    apply(&mut ctx.sim, WorldCommand::TransitCreateLine { stops });
    let line = ctx.sim.read::<Transit>().lines.keys().next().unwrap();
    apply(
        &mut ctx.sim,
        WorldCommand::TransitSetVehicles { line, n: 2 },
    );
    ctx.run_ticks(400);
    let mut house = |near: Vec2| {
        let lot = ctx
            .sim
            .map()
            .lots()
            .values()
            .min_by(|a, b| {
                a.shape
                    .center()
                    .distance2(near)
                    .total_cmp(&b.shape.center().distance2(near))
            })
            .unwrap()
            .id;
        let known: Vec<_> = ctx.sim.map().buildings().keys().collect();
        apply(&mut ctx.sim, WorldCommand::MapBuildHouse(lot));
        let building = ctx
            .sim
            .map()
            .buildings()
            .keys()
            .find(|b| !known.contains(b))
            .unwrap();
        building
    };
    let from = house(ORIGIN + vec2(60.0, -25.0));
    let to = house(ORIGIN + vec2(500.0, 145.0));
    let rider = spawn_human(&mut ctx.sim, from).unwrap();
    let target = Destination::Building(to);
    let human = ctx.sim.world_mut_unchecked().humans.get_mut(rider).unwrap();
    human.router = Router::new(None);
    human.router.go_to(target);
    human.decision.kind = HumanDecisionKind::GoTo(target);
    ctx
}

#[test]
fn observer_is_hash_neutral_and_records_trips_and_stop_arrivals() {
    const TICKS: u64 = 3_000;
    let mut observed = rider_city();
    let mut plain = rider_city();
    assert_eq!(
        observed.sim.hashes(),
        plain.sim.hashes(),
        "the fixture must be deterministic"
    );

    let mut observer = TransitLoadObserver::new(&observed.sim);
    run_observed(&mut observed, TICKS, &mut observer);
    plain.run_ticks(TICKS);
    assert_eq!(
        observed.sim.hashes(),
        plain.sim.hashes(),
        "observing changed a hash"
    );

    let report = observer.finish();
    assert_eq!(report.ticks_observed, TICKS);
    assert!(
        !report.intents.is_empty(),
        "the rider's trip was not offered"
    );
    assert!(report
        .intents
        .iter()
        .any(|intent| intent.origin.is_some() && intent.dest.is_some()));
    assert!(
        report.stops.values().any(|stop| stop.physical_arrivals > 0),
        "no physical stop arrival recorded: {:?}",
        report.stops
    );
}

/// A closed 12-sided street ring: 30 degree corners (finer rings merge into two curved roads), one loop of 2.5 km.
fn ring() -> Simulation {
    use simulation::map::{LanePatternBuilder, MapProject, ProjectKind};
    static INIT: std::sync::Once = std::sync::Once::new();
    INIT.call_once(|| {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
    });
    let mut sim = Simulation::new_authored_flat(10, 0).unwrap();
    let centre = vec2(1_500.0, 1_500.0);
    let point = |k: usize| {
        let angle = (k % RING) as f32 * std::f32::consts::TAU / RING as f32;
        (centre + vec2(angle.cos(), angle.sin()) * 400.0).z(10.0)
    };
    let stock = LanePatternBuilder::new().parking(false).build();
    for k in 0..RING {
        let endpoint = |sim: &Simulation, k: usize| {
            let at = point(k);
            let joint = sim
                .map()
                .intersections()
                .values()
                .find(|j| j.pos.xy().is_close(at.xy(), 1.0))
                .map(|j| j.id);
            match joint {
                Some(id) => MapProject {
                    kind: ProjectKind::Intersection(id),
                    pos: at,
                },
                None => MapProject::ground(at),
            }
        };
        let (from, to) = (endpoint(&sim, k), endpoint(&sim, k + 1));
        apply(
            &mut sim,
            WorldCommand::MapMakeConnection {
                from,
                to,
                inter: None,
                pat: stock.clone(),
            },
        );
    }
    assert_eq!(sim.map().roads().len(), RING);
    sim
}

#[test]
fn g_c0_bus_tape_executes_and_replays_on_a_street_loop() {
    let (candidates, search) = find_candidates(&ring());
    assert_eq!(candidates.len(), 1, "{search:?}");
    let candidate = &candidates[0];
    assert!((MIN_STOPS..=MAX_STOPS).contains(&candidate.sites.len()));

    let mut sim = ring();
    let bus = run_bus_tape(&mut sim, candidate).unwrap();
    assert_eq!(bus.rejected, 0, "{:#?}", bus.records);
    assert_eq!(bus.commands, candidate.sites.len() + 2);
    assert_eq!(bus.lines, 1);
    assert!(bus.passed());
    assert_eq!(replay_tape(&mut ring(), &bus.tape), bus.final_hashes);
    assert_eq!(bus.tape_sha256, tape_digest(&bus.tape).unwrap());
}

#[test]
fn g_c0_excludes_a_corridor_whose_tram_tape_has_a_rejected_command() {
    // 30 degree street corners are too tight for a tram (R14), and stock builds do not admit
    // tram commands at all. Either way the tape records the refusal and the corridor drops out.
    let (candidates, search) = find_candidates(&ring());
    assert_eq!(candidates.len(), 1, "{search:?}");
    let mut sim = ring();
    let (tram, tram_enabled) = with_tram_admission(|| {
        (
            run_tram_tape(&mut sim, &candidates[0]).unwrap(),
            simulation::map_dynamic::transit::tram_enabled(),
        )
    });
    assert!(tram.rejected > 0 && !tram.passed(), "{:#?}", tram.records);
    let wanted = if tram_enabled {
        "TramCurve"
    } else {
        "TransitNotImplemented"
    };
    assert!(
        tram.records
            .iter()
            .any(|r| r.rejection.as_deref() == Some(wanted)),
        "{wanted}: {:#?}",
        tram.records
    );
    if !tram_enabled {
        assert_eq!(tram.tram_lanes, 0);
    }
}

#[test]
#[ignore = "needs the rebuilt lesce_town slot: set P8_TRAM_SLOT_ROOT"]
fn p8_tram_tre0_record() {
    let root = std::path::PathBuf::from(
        std::env::var_os("P8_TRAM_SLOT_ROOT").expect("set P8_TRAM_SLOT_ROOT"),
    );
    assert!(root.is_absolute());
    let repo = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    let manifest = record_tre0(&root, &repo, "lesce_town").unwrap();
    let text = serde_json::to_string_pretty(&manifest).unwrap();
    let out = std::env::var_os("P8_TRAM_MANIFEST_OUT").map_or_else(
        || std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("fixtures/p8/tram/manifest.json"),
        std::path::PathBuf::from,
    );
    std::fs::create_dir_all(out.parent().unwrap()).unwrap();
    std::fs::write(&out, format!("{text}\n")).unwrap();
    println!("tram_tre0 manifest written to {}", out.display());
    assert_eq!(manifest["gate_b0"]["bus_lane_authorable"], false);
    assert_eq!(manifest["control_run"]["observer_hash_neutral"], true);
}

#[test]
fn quiet_hour_defaults_to_03_and_falls_back_to_the_first_quiet_hour() {
    // 5 % of 1000 is 50: strictly fewer qualifies.
    let hourly = |counts: [usize; 5]| -> Vec<(u32, usize)> {
        QUIET_HOURS.zip(counts).collect()
    };
    assert_eq!(select_quiet_hour(1000, &hourly([40, 45, 30, 20, 10])), Some(3));
    assert_eq!(select_quiet_hour(1000, &hourly([40, 45, 50, 49, 10])), Some(1));
    assert_eq!(select_quiet_hour(1000, &hourly([90, 80, 50, 49, 10])), Some(4));
    assert_eq!(select_quiet_hour(1000, &hourly([90, 80, 70, 60, 50])), None);
    assert_eq!(select_quiet_hour(0, &hourly([0; 5])), None);
}

#[test]
fn in_flight_counts_only_vehicles_on_the_street() {
    assert_eq!(in_flight_vehicles(&grid(3, 2, 200.0).sim), 0);
    let mut ctx = rider_city();
    ctx.run_ticks(3_000);
    let on_street = in_flight_vehicles(&ctx.sim);
    assert!(on_street > 0, "the two buses are driving");
    assert!(on_street <= ctx.sim.world().vehicles.len());
}

#[test]
#[ignore = "needs the rebuilt lesce_town slot: set P8_TRAM_SLOT_ROOT and P8_TRAM_WORK_ROOT"]
fn p8_tram_tre0b_record() {
    let path = |name: &str| {
        let path = std::path::PathBuf::from(
            std::env::var_os(name).unwrap_or_else(|| panic!("set {name}")),
        );
        assert!(path.is_absolute());
        path
    };
    let repo = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    let manifest =
        record_tre0b(&path("P8_TRAM_SLOT_ROOT"), &path("P8_TRAM_WORK_ROOT"), &repo, "lesce_town")
            .unwrap();
    let text = serde_json::to_string_pretty(&manifest).unwrap();
    let out = std::env::var_os("P8_TRAM_MANIFEST_OUT").map_or_else(
        || std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("fixtures/p8/tram/manifest.json"),
        std::path::PathBuf::from,
    );
    std::fs::create_dir_all(out.parent().unwrap()).unwrap();
    std::fs::write(&out, format!("{text}\n")).unwrap();
    println!("tram_tre0b manifest written to {}", out.display());
    assert_eq!(manifest["gate_b0"]["bus_lane_authorable"], false);
    assert_eq!(manifest["control_run"]["observer_hash_neutral"], true);
}

/// TRAM-STREET step 1: the candidate search alone (no tapes, no scored arm) on one pinned
/// slot, with the per-site rejection table. `P8_TRAM_SLOT_ROOT` holds `lesce_town`;
/// `P8_TRAM_SEARCH_OUT` receives the JSON.
#[test]
#[ignore = "needs a lesce_town slot: set P8_TRAM_SLOT_ROOT and P8_TRAM_SEARCH_OUT"]
fn p8_tram_street_candidate_search() {
    let root = std::path::PathBuf::from(std::env::var_os("P8_TRAM_SLOT_ROOT").expect("set P8_TRAM_SLOT_ROOT"));
    let sim = load_slot(&root, "lesce_town").unwrap();
    let (candidates, search) = find_candidates(&sim);
    let report = serde_json::json!({
        "search": search,
        "candidates": candidates.iter().map(|c| c.summary()).collect::<Vec<_>>(),
    });
    let text = serde_json::to_string_pretty(&report).unwrap();
    if let Some(out) = std::env::var_os("P8_TRAM_SEARCH_OUT") {
        std::fs::write(out, format!("{text}\n")).unwrap();
    }
    for (site, roads) in &search.rejection_sites {
        println!("SITE {:>4}  {site}", roads.len());
    }
    println!(
        "roads={} served={} convertible={} cycles={} candidates={}",
        search.roads,
        search.served_roads,
        search.convertible_roads,
        search.cycles_found,
        candidates.len()
    );
}
