use scenarios::builtin::{
    demo_cities, growth_basic, pathpark, perf, water_fixtures, zones2_scenarios, P9_SCALE, P9_SOAK, PERF_10K,
    SCENARIOS,
};
use scenarios::runner::{PerfTimings, ProjectionCheckpoint, MEDIAN_TICKS_PER_SEC, P99_MS_PER_TICK};
use scenarios::{perf_scale, MetricSample, ScenarioCtx};
use serde::Serialize;
use simulation::economy::population::PopulationScale;
use simulation::SlotId;
use std::collections::BTreeMap;
use std::ffi::OsString;
use std::fs::File;
use std::io::{BufReader, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

#[global_allocator]
static ALLOCATOR: perf_scale::CountingAlloc = perf_scale::CountingAlloc;

#[derive(Serialize)]
struct JsonSample {
    #[serde(flatten)]
    metrics: MetricSample,
    #[serde(flatten, skip_serializing_if = "Option::is_none")]
    timings: Option<PerfTimings>,
}

fn usage() -> String {
    let names = SCENARIOS
        .iter()
        .map(|(scenario, _)| scenario.name)
        .chain([
            P9_SCALE.0.name,
            P9_SOAK.0.name,
            PERF_10K.0.name,
            pathpark::SCALE.0.name,
            "all",
            "all_staged",
            "zones2_staged",
        ])
        .collect::<Vec<_>>()
        .join("|");
    format!("Usage: scenarios <{names}> [--json out.json] [--hashes out.jsonl] [--check-projection baseline.json] [--twice | --gate (perf_10k only)] [--background-fire (perf_10k only)]\n       scenarios demo-cities --save-root <dir>\n       scenarios scaled-showcase --save-root <dir>\n       scenarios pathpark-fixture --save-root <dir>\n       scenarios water-fixtures --save-root <new-dir>\n       scenarios water-perf-fixtures --save-root <new-dir> [--allow-missing-bridge]\n       scenarios osm-city --input <overpass.json> --save-root <dir> [--replace] [--check]\n       scenarios citymap-schematic --out DIR [--input PATH] [--sava-input PATH]\n       scenarios citymap-spacing --json PATH [--jobs N] [--timing PATH]\n       scenarios citymap-build --out DIR [--input PATH] [--sava-input PATH] [--dry]\n       scenarios perf_scale --houses H --warmup W --ticks T [--sim-threads K]\n       scenarios perf-scale --agents N --layout compact|growing|zoned --warmup W --ticks T [--sim-threads K] [--persons-per-agent N] [--snapshot-size]\n       (perf_scale, perf-scale and bench-slot also take [--rss-limit-gib G] [--mem-accounting] [--trace-large-alloc-mib M]; perf-scale above 40000 agents requires --rss-limit-gib)\n       scenarios traffic-repair compare --fixtures repair-cohort,repair-no-loss [--twice] [--resume] [--replay] [--json PATH]\n       scenarios traffic-repair compare --root DIR --fixtures ID --edit QUOTE.json [--twice] [--resume] [--replay] [--json PATH]\n       scenarios traffic-repair soak --root DIR --fixtures ID --days N [--twice] [--resume] [--replay] [--json PATH]\n       scenarios traffic-repair perf --agents N --layout compact|growing --warmup W --ticks T --pairs N --modes LIST [--manifest PATH] [--json PATH]\n       scenarios traffic-repair stage --manifest PATH --class release|diagnostic --out DIR [--bundle-root DIR] [--run-source SHA]\n       scenarios bench-slot --root DIR --slot ID --warmup W --ticks T [--sim-threads K] [--background-fire]")
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            ExitCode::FAILURE
        }
    }
}

fn path_arg(
    args: &mut impl Iterator<Item = OsString>,
    flag: &str,
    kind: &str,
) -> Result<PathBuf, String> {
    let path = args
        .next()
        .filter(|path| !path.as_encoded_bytes().starts_with(b"--"))
        .ok_or_else(|| format!("{flag} requires {kind}"))?;
    // Prototype initialization changes the process working directory.
    std::path::absolute(Path::new(&path)).map_err(|err| err.to_string())
}

fn number_arg<T: std::str::FromStr>(
    args: &mut impl Iterator<Item = OsString>,
    flag: &str,
) -> Result<T, String> {
    args.next()
        .as_deref()
        .and_then(|arg| arg.to_str())
        .and_then(|value| value.parse().ok())
        .ok_or_else(|| format!("{flag} requires a non-negative integer"))
}

fn parse_slot_id(value: &str) -> Result<SlotId, String> {
    // Match the catalog's canonical autosave stems and use normal validation
    // for all user slots.
    if let Some(number) = value
        .strip_prefix("autosave_")
        .and_then(|n| n.parse::<u8>().ok())
    {
        let id = SlotId::autosave(number);
        if id.as_str() == value {
            return Ok(id);
        }
    }
    SlotId::new(value).map_err(|err| format!("--slot: {err}"))
}

fn run_benchmark(name: &str, mut args: impl Iterator<Item = OsString>) -> Result<(), String> {
    let mut agents = None;
    let mut layout = None;
    let mut root = None;
    let mut slot = None;
    let mut warmup = None;
    let mut ticks = None;
    let mut workers = None;
    let mut scale = None;
    let mut background_fire = false;
    let mut rss_limit_gib = None;
    let mut mem_accounting = false;
    let mut trace_large_mib = None;
    let mut snapshot_size = false;
    while let Some(arg) = args.next() {
        match arg.to_str() {
            Some("--rss-limit-gib") if rss_limit_gib.is_none() => {
                rss_limit_gib = Some(
                    args.next()
                        .as_deref()
                        .and_then(|arg| arg.to_str())
                        .and_then(|value| value.parse::<f64>().ok())
                        .ok_or("--rss-limit-gib requires a positive number")?,
                );
            }
            Some("--mem-accounting") if !mem_accounting => mem_accounting = true,
            Some("--trace-large-alloc-mib") if trace_large_mib.is_none() => {
                trace_large_mib = Some(number_arg::<usize>(&mut args, "--trace-large-alloc-mib")?);
            }
            Some("--snapshot-size") if name == "perf-scale" && !snapshot_size => {
                snapshot_size = true
            }
            Some("--background-fire") if name == "bench-slot" && !background_fire => background_fire = true,
            Some("--houses") if name == "perf_scale" && agents.is_none() => {
                agents = Some(number_arg(&mut args, "--houses")?);
            }
            Some("--agents") if name == "perf-scale" && agents.is_none() => {
                agents = Some(number_arg(&mut args, "--agents")?);
            }
            Some("--layout") if name == "perf-scale" && layout.is_none() => {
                layout = Some(match args.next().as_deref().and_then(|arg| arg.to_str()) {
                    Some("compact") => perf_scale::PerfLayout::Compact,
                    Some("growing") => perf_scale::PerfLayout::Growing,
                    Some("zoned") => perf_scale::PerfLayout::Zoned,
                    _ => return Err("--layout requires compact, growing or zoned".into()),
                });
            }
            Some("--root") if name == "bench-slot" && root.is_none() => {
                root = Some(path_arg(&mut args, "--root", "a directory")?);
            }
            Some("--slot") if name == "bench-slot" && slot.is_none() => {
                let value = args
                    .next()
                    .and_then(|value| value.into_string().ok())
                    .ok_or("--slot requires a slot ID")?;
                slot = Some(parse_slot_id(&value)?);
            }
            Some("--warmup") if warmup.is_none() => {
                warmup = Some(number_arg(&mut args, "--warmup")?)
            }
            Some("--ticks") if ticks.is_none() => ticks = Some(number_arg(&mut args, "--ticks")?),
            Some("--sim-threads") if workers.is_none() => {
                workers = Some(number_arg(&mut args, "--sim-threads")?)
            }
            Some("--persons-per-agent") if name == "perf-scale" && scale.is_none() => {
                let n = number_arg(&mut args, "--persons-per-agent")?;
                scale = Some(PopulationScale::try_new(n).map_err(|error| error.to_string())?);
            }
            _ => return Err(format!("unexpected {name} argument {arg:?}")),
        }
    }
    let warmup_ticks = warmup.ok_or_else(|| format!("{name} requires --warmup"))?;
    let measured_ticks = ticks.ok_or_else(|| format!("{name} requires --ticks"))?;
    let workers = workers.unwrap_or(1);
    // Count heap bytes from before the first simulation allocation.
    if mem_accounting || trace_large_mib.is_some() {
        perf_scale::memory::enable_heap_accounting();
    }
    if let Some(mib) = trace_large_mib {
        perf_scale::memory::trace_large_allocations(mib);
    }
    if let Some(limit) = rss_limit_gib {
        perf_scale::memory::arm_guard(limit)?;
    }
    let report = if name == "bench-slot" {
        perf_scale::bench_slot_with_fire_profile(
            &root.ok_or("bench-slot requires --root")?,
            &slot.ok_or("bench-slot requires --slot")?,
            warmup_ticks,
            measured_ticks,
            workers,
            background_fire,
        )?
    } else {
        let case = perf_scale::PerfCase {
            agents: agents.ok_or(if name == "perf_scale" {
                "perf_scale requires --houses"
            } else {
                "perf-scale requires --agents"
            })?,
            warmup_ticks,
            measured_ticks,
            workers,
        };
        if name == "perf_scale" {
            perf_scale::benchmark_paris(case)?
        } else {
            perf_scale::benchmark_layout_with_options(
                case,
                layout.ok_or("perf-scale requires --layout")?,
                scale.unwrap_or_default(),
                perf_scale::HarnessOptions { snapshot_size },
            )?
        }
    };
    println!(
        "{}",
        serde_json::to_string_pretty(&report).map_err(|err| err.to_string())?
    );
    Ok(())
}

fn run() -> Result<(), String> {
    let mut args = std::env::args_os().skip(1);
    let name = args
        .next()
        .and_then(|arg| arg.into_string().ok())
        .ok_or_else(usage)?;
    if name == "--help" || name == "-h" {
        println!("{}", usage());
        return Ok(());
    }
    let name = if name == "zones2" { "zones2_city".into() } else { name };
    if matches!(name.as_str(), "perf_scale" | "perf-scale" | "bench-slot") {
        return run_benchmark(&name, args);
    }
    if name == "citymap-schematic" {
        return scenarios::citymap::schematic_cli(args);
    }
    if name == "traffic-repair" {
        return scenarios::traffic_repair::cli(args);
    }
    if name == "citymap-spacing" {
        return scenarios::citymap::spacing::cli(args);
    }
    if name == "citymap-build" {
        return scenarios::citymap::build_cli(args);
    }
    if name == "osm-city" {
        let mut input = None;
        let mut root = None;
        let mut replace = false;
        let mut check = false;
        while let Some(arg) = args.next() {
            match arg.to_str() {
                Some("--input") if input.is_none() => {
                    input = Some(path_arg(&mut args, "--input", "an Overpass JSON path")?)
                }
                Some("--save-root") if root.is_none() => {
                    root = Some(path_arg(&mut args, "--save-root", "a directory")?)
                }
                Some("--replace") if !replace => replace = true,
                Some("--check") if !check => check = true,
                _ => return Err(format!("unexpected osm-city argument {arg:?}")),
            }
        }
        let report = scenarios::osm_city::generate_with_options(
            &input.ok_or("osm-city requires --input")?,
            &root.ok_or("osm-city requires --save-root")?,
            replace,
            check,
        )?;
        println!(
            "{}",
            serde_json::to_string_pretty(&report).map_err(|e| e.to_string())?
        );
        return Ok(());
    }
    if name == "water-perf-fixtures" {
        return water_fixtures::perf_cli(args);
    }
    if name == "pathpark-audit" {
        if args.next().as_deref() != Some(std::ffi::OsStr::new("--root")) {
            return Err("usage: scenarios pathpark-audit --root DIR --slot ID".into());
        }
        let root = path_arg(&mut args, "--root", "a directory")?;
        if args.next().as_deref() != Some(std::ffi::OsStr::new("--slot")) {
            return Err("pathpark-audit requires --slot".into());
        }
        let slot = args.next().and_then(|id| id.into_string().ok()).ok_or("missing slot ID")?;
        if args.next().is_some() {
            return Err("unexpected pathpark-audit argument".into());
        }
        let slot = SlotId::new(&slot).map_err(|error| error.to_string())?;
        return pathpark::audit(&root, &slot);
    }
    if matches!(
        name.as_str(),
        "demo-cities" | "scaled-showcase" | "water-fixtures" | "pathpark-fixture"
    ) {
        if args.next().as_deref() != Some(std::ffi::OsStr::new("--save-root")) {
            return Err(format!("usage: scenarios {name} --save-root <dir>"));
        }
        let root = path_arg(&mut args, "--save-root", "a directory")?;
        if let Some(arg) = args.next() {
            return Err(format!("unexpected {name} argument {arg:?}"));
        }
        return match name.as_str() {
            "water-fixtures" => water_fixtures::generate(&root),
            "pathpark-fixture" => pathpark::generate(&root),
            "scaled-showcase" => demo_cities::generate_scaled_showcase(&root),
            _ => demo_cities::generate(&root),
        };
    }
    let available: Vec<_> = match name.as_str() {
        "all" | "all_staged" => SCENARIOS.iter().collect(),
        "zones2_staged" => zones2_scenarios().collect(),
        _ => SCENARIOS
            .iter()
            .chain([&P9_SCALE, &P9_SOAK, &PERF_10K, &pathpark::SCALE])
            .filter(|(scenario, _)| scenario.name == name)
            .collect(),
    };
    if available.is_empty() {
        return Err(format!("unknown scenario {name:?}\n{}", usage()));
    }

    let mut json = None;
    let mut hashes = None;
    let mut projection = None;
    let mut twice = false;
    let mut gate = false;
    let mut background_fire = false;
    while let Some(arg) = args.next() {
        match arg.to_str() {
            Some("--twice") if !twice => twice = true,
            Some("--gate") if !gate => gate = true,
            Some("--background-fire") if name == PERF_10K.0.name && !background_fire => {
                background_fire = true;
            }
            Some("--json") if json.is_none() => {
                json = Some(path_arg(&mut args, "--json", "an output path")?)
            }
            Some("--hashes") if hashes.is_none() => {
                hashes = Some(path_arg(&mut args, "--hashes", "an output path")?)
            }
            Some("--check-projection") if projection.is_none() => {
                projection = Some(path_arg(
                    &mut args,
                    "--check-projection",
                    "a baseline path",
                )?)
            }
            _ => return Err(format!("unexpected argument {arg:?}\n{}", usage())),
        }
        if twice && gate {
            return Err("--twice cannot be used with --gate".to_string());
        }
    }
    if gate && name != PERF_10K.0.name {
        return Err("--gate requires perf_10k".to_string());
    }
    if hashes.is_some() && hashes == json {
        return Err("--hashes and --json require different output paths".to_string());
    }
    if projection.is_some() && (projection == hashes || projection == json) {
        return Err(
            "--check-projection requires a path distinct from the output paths".to_string(),
        );
    }

    let baseline: Option<BTreeMap<String, Vec<ProjectionCheckpoint>>> = projection
        .as_ref()
        .map(|path| {
            let file = File::open(path).map_err(|err| format!("{}: {err}", path.display()))?;
            serde_json::from_reader(BufReader::new(file))
                .map_err(|err| format!("{}: {err}", path.display()))
        })
        .transpose()?;
    let mut hash_output = hashes
        .as_ref()
        .map(|path| {
            File::create(path)
                .map(BufWriter::new)
                .map_err(|err| format!("{}: {err}", path.display()))
        })
        .transpose()?;
    let mut results = BTreeMap::new();
    let mut scale_error = None;
    for (scenario, options) in available {
        let expected = match &baseline {
            Some(baseline) => Some(baseline.get(scenario.name).map(Vec::as_slice).ok_or_else(
                || {
                    format!(
                        "projection baseline has no checkpoints for {}",
                        scenario.name
                    )
                },
            )?),
            None => None,
        };
        let mut ctx = ScenarioCtx::new(*options);
        if json.is_some() && matches!(scenario.name, "perf" | "perf_10k" | "pathpark_scale") {
            ctx.enable_perf_timings();
        }
        let run = |ctx: &mut ScenarioCtx| {
            if background_fire {
                perf_scale::configure_background_fire(&mut ctx.sim)?;
            }
            if twice && scenario.name == growth_basic::SCENARIO.0.name {
                growth_basic::verify_twice(ctx)
            } else if twice && scenario.name != "determinism" {
                ctx.verify_twice(|ctx| {
                    if background_fire {
                        perf_scale::configure_background_fire(&mut ctx.sim)?;
                    }
                    (scenario.run)(ctx)
                })
            } else {
                (scenario.run)(ctx)
            }
        };
        let result = if hash_output.is_some() || expected.is_some() {
            let out = hash_output.as_mut().map(|out| out as &mut dyn Write);
            ctx.run_with_checkpoints(scenario.name, out, expected, run)
        } else {
            run(&mut ctx)
        };
        if let Err(error) = result {
            let error = format!("{}: {error}", scenario.name);
            if scenario.name != P9_SCALE.0.name {
                return Err(error);
            }
            scale_error = Some(error);
        }

        if scale_error.is_none() && (twice || scenario.name == "determinism") {
            println!(
                "{}: both runs matched at every checkpoint and the final tick",
                scenario.name
            );
        }
        for sample in &ctx.samples {
            let employed = sample.extra.get("employed").copied().unwrap_or_default();
            let timing = match (
                sample.extra.get(MEDIAN_TICKS_PER_SEC),
                sample.extra.get(P99_MS_PER_TICK),
            ) {
                (Some(median), Some(p99)) => {
                    format!(" median ticks/s={median:.2} p99={p99:.2}ms/tick")
                }
                _ => String::new(),
            };
            println!(
                "{} [{}] tick={} humans={} employed={employed:.0} vehicles={} companies={} trains={} money_cents={} ticks/s={:.2}{timing}",
                scenario.name, sample.label, sample.tick, sample.humans, sample.vehicles,
                sample.companies, sample.trains, sample.money_cents, sample.ticks_per_sec,
            );
        }
        let mut timings = ctx.take_measured_timings();
        let samples = ctx
            .samples
            .into_iter()
            .map(|metrics| JsonSample {
                timings: if metrics.label == "measured" {
                    timings.take()
                } else {
                    None
                },
                metrics,
            })
            .collect::<Vec<_>>();
        results.insert(scenario.name, samples);
    }

    if let Some((mut out, path)) = hash_output.zip(hashes) {
        out.flush()
            .map_err(|err| format!("{}: {err}", path.display()))?;
    }
    if let Some(path) = json {
        let file = File::create(&path).map_err(|err| format!("{}: {err}", path.display()))?;
        serde_json::to_writer_pretty(file, &results)
            .map_err(|err| format!("{}: {err}", path.display()))?;
    }

    if let Some(error) = scale_error {
        return Err(error);
    }

    if gate {
        let median = results[PERF_10K.0.name]
            .iter()
            .map(|sample| &sample.metrics)
            .find(|sample| sample.label == "measured")
            .and_then(|sample| sample.extra.get(MEDIAN_TICKS_PER_SEC))
            .ok_or("perf_10k: missing measured median throughput")?;
        if *median < perf::MIN_TICKS_PER_SEC {
            return Err(format!(
                "perf_10k: median throughput {median:.2} ticks/s is below {:.0} ticks/s",
                perf::MIN_TICKS_PER_SEC
            ));
        }
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::run_benchmark;
    use std::ffi::OsString;

    #[test]
    fn scale_m0_usage_lists_benchmark_commands() {
        let usage = super::usage();
        assert!(usage.contains("perf_scale --houses"));
        assert!(usage.contains("bench-slot --root"));
    }

    #[test]
    fn scale_m0_rejects_invalid_benchmark_arguments() {
        let args = ["--houses", "1", "--warmup", "0", "--ticks", "-1"].map(OsString::from);
        assert_eq!(
            run_benchmark("perf_scale", args.into_iter()).unwrap_err(),
            "--ticks requires a non-negative integer"
        );
        let args = [
            "--root", ".", "--slot", "../city", "--warmup", "0", "--ticks", "1",
        ]
        .map(OsString::from);
        let err = run_benchmark("bench-slot", args.into_iter()).unwrap_err();
        assert!(err.starts_with("--slot: slot id must be"), "{err}");
    }

    #[test]
    fn scale_m0_resolves_native_autosave_ids() {
        let args = [
            "--root",
            ".",
            "--slot",
            "autosave_0",
            "--warmup",
            "0",
            "--ticks",
            "1",
        ]
        .map(OsString::from);
        let err = run_benchmark("bench-slot", args.into_iter()).unwrap_err();
        assert!(err.contains("(autosave_0):"), "{err}");
    }

    #[test]
    fn scale_m0_exposes_the_serial_worker_contract() {
        for (name, workload) in [
            ("perf_scale", vec!["--houses", "1"]),
            ("bench-slot", vec!["--root", ".", "--slot", "city"]),
        ] {
            let args =
                workload
                    .into_iter()
                    .chain(["--warmup", "0", "--ticks", "1", "--sim-threads", "2"]);
            let err = run_benchmark(name, args.map(OsString::from)).unwrap_err();
            assert!(
                err.contains("only one simulation worker is available"),
                "{err}"
            );
        }
    }

    #[test]
    fn scale_m0_exposes_controlled_layouts() {
        let args = [
            "--agents", "4", "--layout", "unknown", "--warmup", "0", "--ticks", "1",
        ];
        let err = run_benchmark("perf-scale", args.into_iter().map(OsString::from)).unwrap_err();
        assert!(
            err.contains("--layout requires compact, growing or zoned"),
            "{err}"
        );
    }

    #[test]
    fn scale_s1_accepts_zoned_layouts_and_guard_flags() {
        assert!(super::usage().contains("compact|growing|zoned"));
        assert!(super::usage().contains("--rss-limit-gib"));
        let args = [
            "--agents", "4", "--layout", "zoned", "--warmup", "0", "--ticks", "1",
            "--rss-limit-gib", "nope",
        ];
        let err = run_benchmark("perf-scale", args.into_iter().map(OsString::from)).unwrap_err();
        assert_eq!(err, "--rss-limit-gib requires a positive number");
        let args = ["--agents", "4", "--layout", "zoned", "--warmup", "0", "--ticks", "1"]
            .into_iter()
            .chain(["--rss-limit-gib", "0"]);
        let err = run_benchmark("perf-scale", args.map(OsString::from)).unwrap_err();
        assert_eq!(err, "--rss-limit-gib requires a positive number");
    }

    #[test]
    fn scale_s1_trace_flag_takes_a_size_in_mib() {
        let args = ["--agents", "4", "--layout", "zoned", "--warmup", "0", "--ticks", "1"]
            .into_iter()
            .chain(["--trace-large-alloc-mib", "big"]);
        let err = run_benchmark("perf-scale", args.map(OsString::from)).unwrap_err();
        assert_eq!(err, "--trace-large-alloc-mib requires a non-negative integer");
    }

    #[test]
    fn scale_s1_snapshot_size_is_a_perf_scale_flag() {
        let args = ["--root", ".", "--slot", "city", "--warmup", "0", "--ticks", "1", "--snapshot-size"];
        let err = run_benchmark("bench-slot", args.into_iter().map(OsString::from)).unwrap_err();
        assert!(err.contains("unexpected bench-slot argument"), "{err}");
    }
}
