//! MS-G: the `modeshare` report and its gates (MS-PLAN §5 row G, §7).
//!
//! The report only reads. A [`Window`] snapshots the simulation's trip observer, the benchmark
//! counters and the car owners when it opens; [`Window::finish`] subtracts them from the state
//! at the close. Scenarios call it around their own observation windows and [`emit`] prints one
//! line and, when `EGR_MODESHARE_DIR` is set, writes `baseline-<label>.json` there.
//!
//! The observer is noserialize: a window must open and close on the same loaded simulation.
//!
//! Nothing here steers a simulation. The gate functions (G-MS2 band, G-MS4 judge, the tape
//! ladder) are pure so that their thresholds can be tested without running a city.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

use geom::Vec2;
use prototypes::{GameTime, SECONDS_PER_DAY, SECONDS_PER_MINUTE, TICKS_PER_MINUTE};
use serde::Serialize;
use simulation::diagnostics::{benchmark_work, elapsed_tick, BenchmarkWork};
use simulation::economy::TripMode;
use simulation::economy::TripPurpose;
use simulation::map_dynamic::mode_choice::{
    x_prior, Catchment, Favoured, Holding, ModeCosts, TripObserver, DISTANCE_BUCKET_M, STOP_CELL_M,
};
use simulation::map_dynamic::Transit;
use simulation::souls::desire::WorkKind;
use simulation::transportation::Location;
use simulation::{HumanID, Simulation};

/// Tape days of a paired showcase run; the default is MS-E's `CAR_TRIP_DAYS`.
pub const TAPE_DAYS_VAR: &str = "EGR_MODESHARE_TAPE_DAYS";
pub const DEFAULT_TAPE_DAYS: u64 = 2;

/// Whether the opt-in reports (showcase_city's window and paired tape) are on.
pub fn enabled() -> bool {
    std::env::var_os(OUT_DIR_VAR).is_some_and(|dir| !dir.is_empty())
}

pub fn tape_days() -> u64 {
    std::env::var(TAPE_DAYS_VAR)
        .ok()
        .and_then(|days| days.parse().ok())
        .unwrap_or(DEFAULT_TAPE_DAYS)
}

/// Where `emit` writes `baseline-<label>.json`, when set.
pub const OUT_DIR_VAR: &str = "EGR_MODESHARE_DIR";

/// MS-PLAN §7 proposals, PROVISIONAL until MS-SPIKE re-commits them: G-MS1(a) share of
/// non-leisure trips below half of `X_prior`.
pub const S_MAX_PERCENT: f64 = 20.0;
/// G-MS4's frozen-in-P0 parameters (proposals): the fall in owner catchment car trips, the carless
/// catchment transit share, the minimum catchment sample, and the longest paired tape.
pub const DELTA: f64 = 0.05;
pub const TRANSIT_SHARE_T: f64 = 0.30;
pub const N_MIN: u64 = 200;
pub const MAX_TAPE_DAYS: u64 = 6;
/// G-MS2: a part's measured delta may differ from its spiked delta by this many points.
pub const BAND_POINTS: f64 = 5.0;
/// G-MS5: owners at the end, against the owners expected.
pub const OWNERSHIP_MIN_RATIO: f64 = 0.98;

/// The walking speed `X_prior` is quoted at: `USUAL_WALKING_PACE` (`souls/desire/work.rs`).
pub const CITY_WALK_SPEED: f32 = 1.2;

const WALK: u8 = 0;
const CAR: u8 = 1;
const TRANSIT: u8 = 2;

// ---------------------------------------------------------------------------------------------
// The report
// ---------------------------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize)]
pub struct ModeCounts {
    pub walk: u64,
    pub car: u64,
    pub transit: u64,
}

impl ModeCounts {
    pub fn total(self) -> u64 {
        self.walk + self.car + self.transit
    }

    fn add(&mut self, mode: u8, n: u64) {
        match mode {
            WALK => self.walk += n,
            CAR => self.car += n,
            _ => self.transit += n,
        }
    }

    /// Shares in percent, zero for an empty count.
    pub fn percent(self) -> Split {
        let total = self.total().max(1) as f64;
        Split {
            walk: 100.0 * self.walk as f64 / total,
            car: 100.0 * self.car as f64 / total,
            transit: 100.0 * self.transit as f64 / total,
        }
    }
}

/// A walk / car / transit split in percent.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize)]
pub struct Split {
    pub walk: f64,
    pub car: f64,
    pub transit: f64,
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct Decomposition {
    /// Carless trip share.
    pub c: f64,
    /// Share of owner trips that were free to drive (not walk-only errands).
    pub a: f64,
    /// Share of those free owner trips shorter than `X_prior`.
    pub s: f64,
    /// MS-E fallbacks (property walk, park-fail walk) per free owner trip. `None` where the
    /// counters cannot be attributed (the branches of a paired tape share them).
    pub f: Option<f64>,
    pub t: f64,
    pub predicted_walk: Option<f64>,
    pub predicted_car: Option<f64>,
    pub residual_walk: Option<f64>,
    pub residual_car: Option<f64>,
}

/// The §7 identity: `walk = c + (1 - c)[(1 - a) + a(s + f(1 - s))]`,
/// `car = (1 - c) a (1 - s)(1 - f)`. It holds for a city whose owners choose by cost and have no
/// transit; before part A, owners drive short trips and the residual says by how much.
pub fn decompose(split: Split, c: f64, a: f64, s: f64, f: Option<f64>) -> Decomposition {
    let predicted = f.map(|f| {
        (
            100.0 * (c + (1.0 - c) * ((1.0 - a) + a * (s + f * (1.0 - s)))),
            100.0 * ((1.0 - c) * a * (1.0 - s) * (1.0 - f)),
        )
    });
    Decomposition {
        c,
        a,
        s,
        f,
        t: split.transit / 100.0,
        predicted_walk: predicted.map(|(walk, _)| walk),
        predicted_car: predicted.map(|(_, car)| car),
        residual_walk: predicted.map(|(walk, _)| split.walk - walk),
        residual_car: predicted.map(|(_, car)| split.car - car),
    }
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct Medians {
    pub shopping_m: Option<f32>,
    pub work_m: Option<f32>,
    pub leisure_m: Option<f32>,
    pub all_m: Option<f32>,
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct Attendance {
    pub workers: u64,
    /// Complete game days in the window: the mean is over these.
    pub days: u64,
    pub attended_per_day: f64,
    /// `None` when the window holds no complete game day (the first and last are partial).
    pub attendance_percent: Option<f64>,
    /// Seconds after the shift began at the first arrival of the day, early arrivals counting
    /// zero, sampled once per game minute.
    pub mean_arrival_delay_s: f64,
    pub arrivals: u64,
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct Employment {
    pub humans: u64,
    pub employed: u64,
    pub employed_percent: f64,
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct Counters {
    pub property_walks: u64,
    pub property_curb_rescues: u64,
    pub park_fail_walks: u64,
    pub car_killed_park_fail: u64,
    /// Part A's `return_car_home`: not implemented on this base.
    pub car_returned_home: Option<u64>,
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct Ownership {
    pub owners_at_open: u64,
    /// Of those, still in the city and still owning a car at the close.
    pub owners_kept: u64,
    pub owners_at_close: u64,
    /// Owners at the close over the expected count. Expected is the owners at the open that are
    /// still in the city, until part C defines `owns_car`. `None` for a window that opened on an
    /// empty city.
    pub ratio: Option<f64>,
    pub spawn_car_no_parking: usize,
    pub car_lost_away: usize,
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct OverheadReport {
    pub global_ticks: u32,
    pub global_samples: u8,
    pub cells: usize,
    /// Cells that hold at least `Ewma::FULL` samples: ticks, sorted.
    pub full_cells_ticks_min_median_max: Option<[u32; 3]>,
    pub r_rms_m: f32,
    pub driving_population: u32,
    pub x_prior_m: f32,
}

/// Trips whose two doors lie within `STOP_ACCESS_RADIUS` of distinct stops of the line and that
/// are at least `2 X_prior` long, by what the traveller's car allowed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize)]
pub struct CatchmentReport {
    /// Owners free to drive, by mode.
    pub owner: ModeCounts,
    pub owner_walk_only: ModeCounts,
    pub carless: ModeCounts,
}

impl CatchmentReport {
    pub fn n(self) -> u64 {
        self.owner.total() + self.owner_walk_only.total() + self.carless.total()
    }
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct Report {
    pub label: String,
    pub ticks: u64,
    pub days: f64,
    /// Passenger trips (freight left out), all purposes.
    pub trips: ModeCounts,
    pub split_percent: Split,
    pub leisure: ModeCounts,
    pub by_purpose: BTreeMap<String, ModeCounts>,
    pub by_holding: BTreeMap<String, ModeCounts>,
    /// Non-leisure trips by straight distance in units of the person's `X_prior`:
    /// `<0.5`, `0.5-1`, `1-2`, `2-3`, `3+`, and `unknown`.
    pub distance_bins: BTreeMap<String, ModeCounts>,
    /// G-MS1(a): non-leisure trips under half of `X_prior`, percent.
    pub short_non_leisure_percent: f64,
    pub medians: Medians,
    pub decomposition: Decomposition,
    /// G-MS3's plan-time bins (empty until part A writes plan records).
    pub plan_bins: BTreeMap<String, u64>,
    pub attendance: Option<Attendance>,
    pub employment: Employment,
    pub counters: Counters,
    pub ownership: Ownership,
    pub overhead: OverheadReport,
    pub catchment: Option<CatchmentReport>,
    /// What this report cannot say, and why.
    pub notes: Vec<String>,
}

impl Report {
    pub fn summary(&self) -> String {
        let s = self.split_percent;
        let d = &self.decomposition;
        format!(
            "modeshare {}: {:.2} d, {} trips, walk/car/transit {:.1}/{:.1}/{:.1} %, c={:.2} a={:.2} s={:.2} f={:.3} (identity residual walk {} car {}), short non-leisure {:.1} %, employed {:.1} %, owners {}/{} (ratio {}), killed {} property_walk {} park_fail_walk {}{}",
            self.label,
            self.days,
            self.trips.total(),
            s.walk,
            s.car,
            s.transit,
            d.c,
            d.a,
            d.s,
            d.f.unwrap_or(f64::NAN),
            show(d.residual_walk, "{:+.1}"),
            show(d.residual_car, "{:+.1}"),
            self.short_non_leisure_percent,
            self.employment.employed_percent,
            self.ownership.owners_at_close,
            self.ownership.owners_at_open,
            show(self.ownership.ratio, "{:.3}"),
            self.counters.car_killed_park_fail,
            self.counters.property_walks,
            self.counters.park_fail_walks,
            self.attendance.as_ref().map_or(String::new(), |a| format!(
                ", attendance {} % over {} full days, mean arrival delay {:.0} s over {} arrivals",
                a.attendance_percent
                    .map_or("n/a".to_string(), |percent| format!("{percent:.1}")),
                a.days,
                a.mean_arrival_delay_s,
                a.arrivals
            )),
        )
    }
}

fn show(value: Option<f64>, format: &str) -> String {
    match (value, format) {
        (Some(value), "{:+.1}") => format!("{value:+.1}"),
        (Some(value), _) => format!("{value:.3}"),
        (None, _) => "n/a".into(),
    }
}

/// Print the summary and, when `EGR_MODESHARE_DIR` is set, persist the report as JSON.
pub fn emit(report: &Report) -> Result<(), String> {
    println!("{}", report.summary());
    persist(report)
}

/// As [`emit`], for callers whose stdout is a machine-read report.
pub fn emit_stderr(report: &Report) -> Result<(), String> {
    eprintln!("{}", report.summary());
    persist(report)
}

fn persist(report: &Report) -> Result<(), String> {
    match std::env::var_os(OUT_DIR_VAR) {
        Some(dir) if !dir.is_empty() => write_report(Path::new(&dir), report).map(|_| ()),
        _ => Ok(()),
    }
}

pub fn write_report(dir: &Path, report: &Report) -> Result<PathBuf, String> {
    std::fs::create_dir_all(dir).map_err(|err| format!("{}: {err}", dir.display()))?;
    let path = dir.join(format!("baseline-{}.json", report.label));
    let json = serde_json::to_string_pretty(report).map_err(|err| err.to_string())?;
    std::fs::write(&path, json).map_err(|err| format!("{}: {err}", path.display()))?;
    Ok(path)
}

// ---------------------------------------------------------------------------------------------
// Windows
// ---------------------------------------------------------------------------------------------

type HoldingKey = (Holding, u8, TripPurpose, Option<u8>);

struct Snapshot {
    tick: u64,
    holdings: BTreeMap<HoldingKey, u64>,
    hist: BTreeMap<(TripPurpose, u16), u64>,
    plan_bins: BTreeMap<String, u64>,
    catchment: BTreeMap<(u8, Holding), u64>,
    work: Option<BenchmarkWork>,
    owners: BTreeSet<HumanID>,
}

fn plan_key(bin: &simulation::map_dynamic::mode_choice::PlanBin) -> String {
    let favoured = match bin.favoured {
        Favoured::Walk => "walk",
        Favoured::Car => "car",
        Favoured::Neither => "neither",
    };
    format!(
        "favoured={favoured} o_plan={} mode={} d_bin={}",
        if bin.low_overhead {
            "<=2prior"
        } else {
            ">2prior"
        },
        mode_name(bin.mode),
        bin.distance
    )
}

fn mode_name(mode: u8) -> &'static str {
    match mode {
        WALK => "walk",
        CAR => "car",
        _ => "transit",
    }
}

impl Snapshot {
    fn take(sim: &Simulation) -> Self {
        let observer = sim.read::<TripObserver>();
        Self {
            tick: elapsed_tick(sim).0,
            holdings: observer
                .holdings()
                .iter()
                .map(|(bin, n)| ((bin.holding, bin.mode, bin.purpose, bin.distance), *n))
                .collect(),
            hist: observer.distance_hist().clone(),
            plan_bins: observer
                .plan_bins()
                .iter()
                .map(|(bin, n)| (plan_key(bin), *n))
                .collect(),
            catchment: [WALK, CAR, TRANSIT]
                .into_iter()
                .flat_map(|mode| {
                    [Holding::Carless, Holding::OwnerWalkOnly, Holding::Owner]
                        .into_iter()
                        .map(move |holding| (mode, holding))
                })
                .map(|(mode, holding)| {
                    let trip_mode = match mode {
                        WALK => TripMode::Walk,
                        CAR => TripMode::Car,
                        _ => TripMode::Transit,
                    };
                    (
                        (mode, holding),
                        observer.catchment_trips_by_holding(trip_mode, holding),
                    )
                })
                .collect(),
            work: benchmark_work(),
            owners: sim
                .world()
                .humans
                .iter()
                .filter(|(_, human)| human.router.personal_car.is_some())
                .map(|(id, _)| id)
                .collect(),
        }
    }
}

fn is_freight(purpose: TripPurpose) -> bool {
    matches!(
        purpose,
        TripPurpose::FreightOutbound | TripPurpose::FreightReturn
    )
}

fn holding_name(holding: Holding) -> &'static str {
    match holding {
        Holding::Carless => "carless",
        Holding::OwnerWalkOnly => "owner_walk_only",
        Holding::Owner => "owner",
    }
}

fn distance_bin_name(bin: Option<u8>) -> &'static str {
    match bin {
        Some(0) => "<0.5",
        Some(1) => "0.5-1",
        Some(2) => "1-2",
        Some(3) => "2-3",
        Some(_) => "3+",
        None => "unknown",
    }
}

/// An open measurement window on one loaded simulation.
pub struct Window {
    open: Snapshot,
    /// Whether the benchmark counters belong to this window alone. The branches of a paired
    /// tape take turns on one thread, so their windows do not read them.
    counted: bool,
    /// Whether this window started the benchmark counters and so ends them.
    owns_counters: bool,
}

impl Window {
    pub fn begin(sim: &Simulation) -> Self {
        let owns_counters = benchmark_work().is_none();
        if owns_counters {
            simulation::diagnostics::begin_benchmark_work();
        }
        Self {
            open: Snapshot::take(sim),
            counted: true,
            owns_counters,
        }
    }

    /// A window that leaves the benchmark counters alone and reports none.
    pub fn begin_uncounted(sim: &Simulation) -> Self {
        Self {
            open: Snapshot::take(sim),
            counted: false,
            owns_counters: false,
        }
    }

    /// The report for the window so far. `watch` adds attendance, `catchment` the G-MS4 counts.
    pub fn report(
        &self,
        sim: &Simulation,
        label: &str,
        watch: Option<&ShiftWatch>,
        with_catchment: bool,
    ) -> Report {
        let close = Snapshot::take(sim);
        let delta = |end: u64, start: Option<&u64>| end.saturating_sub(start.copied().unwrap_or(0));

        let mut trips = ModeCounts::default();
        let mut leisure = ModeCounts::default();
        let mut by_purpose: BTreeMap<String, ModeCounts> = BTreeMap::new();
        let mut by_holding: BTreeMap<String, ModeCounts> = BTreeMap::new();
        let mut distance_bins: BTreeMap<String, ModeCounts> = BTreeMap::new();
        let mut owner_known = 0u64;
        let mut owner_short = 0u64;
        let (mut non_leisure_known, mut non_leisure_short) = (0u64, 0u64);
        for (key, end) in &close.holdings {
            let (holding, mode, purpose, distance) = *key;
            let n = delta(*end, self.open.holdings.get(key));
            if n == 0 || is_freight(purpose) {
                continue;
            }
            trips.add(mode, n);
            by_purpose
                .entry(format!("{purpose:?}"))
                .or_default()
                .add(mode, n);
            by_holding
                .entry(holding_name(holding).into())
                .or_default()
                .add(mode, n);
            if purpose == TripPurpose::Leisure {
                leisure.add(mode, n);
            } else {
                distance_bins
                    .entry(distance_bin_name(distance).into())
                    .or_default()
                    .add(mode, n);
                if let Some(bin) = distance {
                    non_leisure_known += n;
                    non_leisure_short += n * u64::from(bin == 0);
                }
            }
            if let (Holding::Owner, Some(bin)) = (holding, distance) {
                owner_known += n;
                owner_short += n * u64::from(bin <= 1);
            }
        }

        let split = trips.percent();
        let total = trips.total().max(1) as f64;
        let carless = by_holding
            .get("carless")
            .copied()
            .unwrap_or_default()
            .total();
        let free = by_holding.get("owner").copied().unwrap_or_default().total();
        let walk_only = by_holding
            .get("owner_walk_only")
            .copied()
            .unwrap_or_default()
            .total();
        let counters = if !self.counted {
            Counters::default()
        } else {
            let (open, close) = (self.open.work.unwrap_or_default(), close.work);
            let close = close.unwrap_or_default();
            Counters {
                property_walks: close.property_walks.saturating_sub(open.property_walks),
                property_curb_rescues: close
                    .property_curb_rescues
                    .saturating_sub(open.property_curb_rescues),
                park_fail_walks: close.park_fail_walks.saturating_sub(open.park_fail_walks),
                car_killed_park_fail: close
                    .car_killed_park_fail
                    .saturating_sub(open.car_killed_park_fail),
                car_returned_home: None,
            }
        };
        let c = carless as f64 / total;
        let a = free as f64 / ((free + walk_only).max(1)) as f64;
        let s = owner_short as f64 / owner_known.max(1) as f64;
        let f = self.counted.then(|| {
            (counters.property_walks + counters.park_fail_walks) as f64 / free.max(1) as f64
        });

        let median = |purposes: &[TripPurpose]| {
            let mut buckets: BTreeMap<u16, u64> = BTreeMap::new();
            for ((purpose, bucket), end) in &close.hist {
                if purposes.contains(purpose) {
                    let n = delta(*end, self.open.hist.get(&(*purpose, *bucket)));
                    *buckets.entry(*bucket).or_default() += n;
                }
            }
            median_from_buckets(&buckets)
        };
        let medians = Medians {
            shopping_m: median(&[TripPurpose::Shopping]),
            work_m: median(&[TripPurpose::Work]),
            leisure_m: median(&[TripPurpose::Leisure]),
            all_m: median(&[
                TripPurpose::Other,
                TripPurpose::Home,
                TripPurpose::Work,
                TripPurpose::Shopping,
                TripPurpose::Leisure,
                TripPurpose::School,
            ]),
        };

        let humans = sim.world().humans.len() as u64;
        let employed = sim
            .world()
            .humans
            .values()
            .filter(|human| human.work.is_some())
            .count() as u64;
        let owners_at_close: BTreeSet<HumanID> = sim
            .world()
            .humans
            .iter()
            .filter(|(_, human)| human.router.personal_car.is_some())
            .map(|(id, _)| id)
            .collect();
        let owners_kept = self
            .open
            .owners
            .iter()
            .filter(|id| owners_at_close.contains(id))
            .count() as u64;
        let expected = self
            .open
            .owners
            .iter()
            .filter(|id| sim.world().humans.contains_key(**id))
            .count() as u64;
        let observer = sim.read::<TripObserver>();
        let overhead = {
            let costs = sim.read::<ModeCosts>();
            let mut full: Vec<u32> = costs
                .overhead
                .values()
                .filter(|ewma| ewma.n >= 8)
                .map(|ewma| ewma.ticks)
                .collect();
            full.sort_unstable();
            OverheadReport {
                global_ticks: costs.global.ticks,
                global_samples: costs.global.n,
                cells: costs.overhead.len(),
                full_cells_ticks_min_median_max: full
                    .first()
                    .zip(full.last())
                    .map(|(min, max)| [*min, full[full.len() / 2], *max]),
                r_rms_m: costs.extent.r_rms_m,
                driving_population: costs.driving_population,
                x_prior_m: x_prior(1.2),
            }
        };
        let catchment = with_catchment.then(|| self.catchment_counts(sim));
        let ticks = close.tick.saturating_sub(self.open.tick);
        Report {
            label: label.into(),
            ticks,
            days: ticks as f64 / simulation::economy::TICKS_PER_BUDGET_DAY as f64,
            trips,
            split_percent: split,
            leisure,
            by_purpose,
            by_holding,
            distance_bins,
            short_non_leisure_percent: 100.0 * non_leisure_short as f64
                / non_leisure_known.max(1) as f64,
            medians,
            decomposition: decompose(split, c, a, s, f),
            plan_bins: close
                .plan_bins
                .iter()
                .map(|(key, end)| (key.clone(), delta(*end, self.open.plan_bins.get(key))))
                .filter(|(_, n)| *n > 0)
                .collect(),
            attendance: watch.map(ShiftWatch::report),
            employment: Employment {
                humans,
                employed,
                employed_percent: 100.0 * employed as f64 / humans.max(1) as f64,
            },
            counters,
            ownership: Ownership {
                owners_at_open: self.open.owners.len() as u64,
                owners_kept,
                owners_at_close: owners_at_close.len() as u64,
                ratio: (expected > 0).then(|| owners_at_close.len() as f64 / expected as f64),
                spawn_car_no_parking: observer
                    .mark_count(simulation::map_dynamic::mode_choice::Mark::SpawnCarNoParking),
                car_lost_away: observer
                    .mark_count(simulation::map_dynamic::mode_choice::Mark::CarLostAway),
            },
            overhead,
            catchment,
            notes: Vec::new(),
        }
    }

    /// Catchment trips since the window opened, by traveller class and mode.
    pub fn catchment_counts(&self, sim: &Simulation) -> CatchmentReport {
        let observer = sim.read::<TripObserver>();
        let count = |holding: Holding| {
            let one = |mode: u8, trip_mode: TripMode| {
                observer
                    .catchment_trips_by_holding(trip_mode, holding)
                    .saturating_sub(
                        self.open
                            .catchment
                            .get(&(mode, holding))
                            .copied()
                            .unwrap_or(0),
                    )
            };
            ModeCounts {
                walk: one(WALK, TripMode::Walk),
                car: one(CAR, TripMode::Car),
                transit: one(TRANSIT, TripMode::Transit),
            }
        };
        CatchmentReport {
            owner: count(Holding::Owner),
            owner_walk_only: count(Holding::OwnerWalkOnly),
            carless: count(Holding::Carless),
        }
    }

    /// Close the window: the report, and the benchmark counters stop if this window started them.
    pub fn finish(
        self,
        sim: &Simulation,
        label: &str,
        watch: Option<&ShiftWatch>,
        with_catchment: bool,
    ) -> Report {
        let report = self.report(sim, label, watch, with_catchment);
        if self.owns_counters && benchmark_work().is_some() {
            simulation::diagnostics::end_benchmark_work();
        }
        report
    }
}

/// The median of a histogram of `DISTANCE_BUCKET_M` buckets, at the bucket's middle.
pub fn median_from_buckets(buckets: &BTreeMap<u16, u64>) -> Option<f32> {
    let total: u64 = buckets.values().sum();
    if total == 0 {
        return None;
    }
    let mut seen = 0;
    for (bucket, n) in buckets {
        seen += n;
        if seen * 2 >= total {
            return Some((f32::from(*bucket) + 0.5) * DISTANCE_BUCKET_M);
        }
    }
    None
}

// ---------------------------------------------------------------------------------------------
// Attendance and arrival delay
// ---------------------------------------------------------------------------------------------

/// Samples every worker once per game minute: who is at the workplace during the shift (the
/// day's attendance) and how long after the shift began the first arrival of the day came.
pub struct ShiftWatch<K = HumanID> {
    start_s: BTreeMap<K, Option<i32>>,
    at_work: BTreeSet<K>,
    arrived: BTreeSet<(i32, K)>,
    attended: BTreeMap<i32, BTreeSet<K>>,
    workers: BTreeMap<i32, BTreeSet<K>>,
    delay_s: u64,
    arrivals: u64,
    /// Whether the first sample was taken: those present then arrived before the window.
    seeded: bool,
}

struct WorkerSample<K> {
    id: K,
    start: Option<i32>,
    at_work: bool,
    active: bool,
}

impl<K> Default for ShiftWatch<K> {
    fn default() -> Self {
        Self {
            start_s: BTreeMap::new(),
            at_work: BTreeSet::new(),
            arrived: BTreeSet::new(),
            attended: BTreeMap::new(),
            workers: BTreeMap::new(),
            delay_s: 0,
            arrivals: 0,
            seeded: false,
        }
    }
}

impl ShiftWatch<HumanID> {
    pub fn new() -> Self {
        Self::default()
    }

    /// Call after every tick; it samples once a game minute.
    pub fn observe(&mut self, sim: &Simulation) {
        if elapsed_tick(sim).0 % TICKS_PER_MINUTE != 0 {
            return;
        }
        let time = *sim.read::<GameTime>();
        let samples: Vec<_> = sim
            .world()
            .humans
            .iter()
            .filter_map(|(id, human)| {
                let work = human.work.as_ref()?;
                matches!(work.kind, WorkKind::Worker).then(|| WorkerSample {
                    id,
                    start: *self
                        .start_s
                        .entry(id)
                        .or_insert_with(|| shift_start_seconds(&work.work_inter)),
                    at_work: human.location == Location::Building(work.workplace),
                    active: work.work_inter.is_active(&time.daytime),
                })
            })
            .collect();
        self.ingest(time.daytime.day, time.daytime.daysec(), &samples);
    }
}

impl<K: Ord + Copy> ShiftWatch<K> {
    fn ingest(&mut self, day: i32, now_s: i32, samples: &[WorkerSample<K>]) {
        let mut here = BTreeSet::new();
        for sample in samples {
            let Some(start) = sample.start else { continue };
            let id = sample.id;
            self.workers.entry(day).or_default().insert(id);
            if !sample.at_work {
                continue;
            }
            here.insert(id);
            if sample.active {
                self.attended.entry(day).or_default().insert(id);
            }
            if !self.seeded {
                self.arrived.insert((day, id));
            }
            if self.at_work.contains(&id) || self.arrived.contains(&(day, id)) {
                continue;
            }
            // An arrival: within the shift, or up to three game hours before it begins.
            let late = now_s - start;
            if (sample.active && late >= 0) || (-3 * 3600..0).contains(&late) {
                self.delay_s += late.max(0) as u64;
                self.arrivals += 1;
                self.arrived.insert((day, id));
            }
        }
        self.at_work = here;
        self.seeded = true;
    }

    pub fn report(&self) -> Attendance {
        // A day counts when it was sampled through its evening: the last sampled day and the
        // first may be partial, so drop both.
        let days: Vec<i32> = self.workers.keys().copied().collect();
        let complete: Vec<i32> = match days.len() {
            0..=2 => Vec::new(),
            n => days[1..n - 1].to_vec(),
        };
        let (mut attended, mut workers) = (0u64, 0u64);
        for day in &complete {
            attended += self.attended.get(day).map_or(0, |set| set.len() as u64);
            workers += self.workers[day].len() as u64;
        }
        Attendance {
            workers: workers / complete.len().max(1) as u64,
            days: complete.len() as u64,
            attended_per_day: attended as f64 / complete.len().max(1) as f64,
            attendance_percent: (workers > 0).then(|| 100.0 * attended as f64 / workers as f64),
            mean_arrival_delay_s: self.delay_s as f64 / self.arrivals.max(1) as f64,
            arrivals: self.arrivals,
        }
    }
}

/// The second of the day at which a shift begins, to the minute; `None` for a shift without a
/// start (always or never active).
fn shift_start_seconds(shift: &prototypes::RecTimeInterval) -> Option<i32> {
    let active = |minute: i32| {
        let wrapped = minute.rem_euclid(24 * 60) * SECONDS_PER_MINUTE;
        shift.is_active(&prototypes::DayTime::new(wrapped.min(SECONDS_PER_DAY - 1)))
    };
    (0..24 * 60)
        .find(|minute| active(*minute) && !active(minute - 1))
        .map(|minute| minute * SECONDS_PER_MINUTE)
}

// ---------------------------------------------------------------------------------------------
// A saved slot (Lesce)
// ---------------------------------------------------------------------------------------------

/// Load `slot` from `root`, run it for `hours` game hours and report the whole run. This is
/// how the regenerated Lesce slot is measured (`examples/modeshare_slot.rs`).
pub fn run_slot(root: &Path, slot: &str, label: &str, hours: u64) -> Result<Report, String> {
    use crate::ScenarioCtx;
    use prototypes::TICKS_PER_HOUR;
    use simulation::SlotId;

    ScenarioCtx::initialize();
    let id = SlotId::new(slot).map_err(|err| err.to_string())?;
    let sim = Simulation::load_from_slot(root, &id).map_err(|err| err.to_string())?;
    let mut ctx = ScenarioCtx::from_sim(sim);
    let window = Window::begin(&ctx.sim);
    let mut watch = ShiftWatch::new();
    for _ in 0..hours {
        ctx.run_ticks_observed(TICKS_PER_HOUR, |sim| watch.observe(sim));
    }
    let report = window.finish(&ctx.sim, label, Some(&watch), false);
    emit(&report)?;
    Ok(report)
}

// ---------------------------------------------------------------------------------------------
// Paired tapes
// ---------------------------------------------------------------------------------------------

/// Stop positions of every stop that some line serves: the set the catchment is built from.
pub fn line_stops(sim: &Simulation) -> Vec<Vec2> {
    let transit = sim.read::<Transit>();
    transit
        .lines
        .values()
        .flat_map(|line| line.stops.iter())
        .collect::<BTreeSet<_>>()
        .into_iter()
        .filter_map(|stop| transit.stops.get(*stop))
        .map(|stop| stop.walk_pos.xy())
        .collect()
}

/// The control branch of a paired tape: every transit line removed (the stops stay, unserved).
pub fn strip_lines(sim: &mut Simulation) -> Result<usize, String> {
    use simulation::world_command::{CommandOutcomes, WorldCommand};
    let lines: Vec<_> = sim.read::<Transit>().lines.keys().collect();
    let commands: Vec<_> = lines
        .iter()
        .map(|line| WorldCommand::TransitRemoveLine { line: *line })
        .collect();
    sim.apply_commands(commands.iter());
    let outcomes = sim.read::<CommandOutcomes>();
    if !outcomes.last.is_empty() {
        return Err(format!(
            "removing the lines was rejected: {:?}",
            outcomes.last
        ));
    }
    drop(outcomes);
    let left = sim.read::<Transit>().lines.len();
    if left != 0 {
        return Err(format!("{left} lines survived their removal"));
    }
    Ok(lines.len())
}

/// Install the G-MS4 predicate on a branch: both doors within `STOP_ACCESS_RADIUS` of distinct
/// stops, and the trip at least `2 X_prior` long. The observer is noserialize, so this is done
/// again after every fork or load; counts already taken stay.
pub fn install_catchment(sim: &Simulation, stops: &[Vec2]) {
    sim.write::<TripObserver>()
        .install_catchment(Catchment::new(
            stops.iter().copied(),
            STOP_CELL_M,
            2.0 * x_prior(CITY_WALK_SPEED),
        ));
}

/// A with-line branch and its strip-the-lines control, observed over the same tape days. Each
/// closed day yields the catchment trips of that day in both branches.
pub struct PairedTape {
    pub with: Window,
    pub control: Window,
    pub days: Vec<CatchmentTape>,
    last: (CatchmentReport, CatchmentReport),
}

impl PairedTape {
    /// Opens both windows. Install the catchment on both branches first, from the with-line
    /// branch's stops (the control has none).
    pub fn begin(with: &Simulation, control: &Simulation) -> Self {
        Self {
            with: Window::begin_uncounted(with),
            control: Window::begin_uncounted(control),
            days: Vec::new(),
            last: Default::default(),
        }
    }

    pub fn close_day(&mut self, with: &Simulation, control: &Simulation) {
        let now = (
            self.with.catchment_counts(with),
            self.control.catchment_counts(control),
        );
        let day = |end: CatchmentReport, start: CatchmentReport| CatchmentReport {
            owner: sub(end.owner, start.owner),
            owner_walk_only: sub(end.owner_walk_only, start.owner_walk_only),
            carless: sub(end.carless, start.carless),
        };
        self.days.push(CatchmentTape::from_branches(
            day(now.0, self.last.0),
            day(now.1, self.last.1),
        ));
        self.last = now;
    }

    pub fn pooled(&self) -> CatchmentTape {
        self.days
            .iter()
            .fold(CatchmentTape::default(), |sum, day| CatchmentTape {
                owner_car: sum.owner_car + day.owner_car,
                carless_transit: sum.carless_transit + day.carless_transit,
                carless_total: sum.carless_total + day.carless_total,
                control_owner_car: sum.control_owner_car + day.control_owner_car,
                n: sum.n + day.n,
            })
    }

    /// The two branches' reports over the tape: with the line, then the control. The benchmark
    /// counters are thread-wide and the branches take turns, so neither report carries them.
    pub fn reports(&self, with: &Simulation, control: &Simulation, label: &str) -> [Report; 2] {
        let one = |window: &Window, sim: &Simulation, suffix: &str| {
            let mut report = window.report(sim, &format!("{label}_{suffix}"), None, true);
            report
                .notes
                .push("counters are shared by the two branches and left out".into());
            report
        };
        [
            one(&self.with, with, "with_line"),
            one(&self.control, control, "control"),
        ]
    }

    /// Catchment trips per day with the line: the rate the gating ladder compares.
    pub fn n_per_day(&self) -> f64 {
        self.pooled().n as f64 / self.days.len().max(1) as f64
    }
}

fn sub(end: ModeCounts, start: ModeCounts) -> ModeCounts {
    ModeCounts {
        walk: end.walk.saturating_sub(start.walk),
        car: end.car.saturating_sub(start.car),
        transit: end.transit.saturating_sub(start.transit),
    }
}

impl CatchmentTape {
    pub fn from_branches(with: CatchmentReport, control: CatchmentReport) -> Self {
        Self {
            owner_car: with.owner.car,
            carless_transit: with.carless.transit,
            carless_total: with.carless.total(),
            control_owner_car: control.owner.car,
            n: with.n(),
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Gates
// ---------------------------------------------------------------------------------------------

/// G-MS2: a part's delta (its split minus its parent's) must match the delta its spike froze,
/// within [`BAND_POINTS`] for car and for walk. A part designed not to move the split has a
/// frozen delta of zero.
pub fn ms2_band(delta: Split, expected: Split) -> Result<(), String> {
    let (car, walk) = (delta.car - expected.car, delta.walk - expected.walk);
    if car.abs() > BAND_POINTS || walk.abs() > BAND_POINTS {
        return Err(format!(
            "split delta off the frozen delta by car {car:+.1}, walk {walk:+.1} pts (band {BAND_POINTS} pts): measured {delta:?}, expected {expected:?}"
        ));
    }
    Ok(())
}

pub fn split_delta(part: Split, parent: Split) -> Split {
    Split {
        walk: part.walk - parent.walk,
        car: part.car - parent.car,
        transit: part.transit - parent.transit,
    }
}

/// One branch pair's catchment trips on the paired tape.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize)]
pub struct CatchmentTape {
    /// With the line: trips of owners free to drive that were driven.
    pub owner_car: u64,
    /// With the line: carless riders and all carless trips.
    pub carless_transit: u64,
    pub carless_total: u64,
    /// The control branch's driven owner trips in the same catchment.
    pub control_owner_car: u64,
    /// All catchment trips with the line, whatever the mode or class.
    pub n: u64,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Verdict {
    Pass(String),
    Fail(String),
    /// Not armed, or not the gating scenario: the numbers are reported and nothing fails.
    ReportOnly(String),
}

impl Verdict {
    pub fn text(&self) -> &str {
        match self {
            Self::Pass(text) | Self::Fail(text) | Self::ReportOnly(text) => text,
        }
    }

    pub fn failed(&self) -> bool {
        matches!(self, Self::Fail(_))
    }
}

/// G-MS4 (§7). `gating` is whether this scenario is the one the P0 ladder chose; `armed` is
/// whether part C2 has armed the gate. Until then everything is report-only, and a gate that
/// is armed on a scenario other than the gating one reports instead of failing.
///
/// - Owner leg: `owner_car <= control × (1 − δ) + 2√control`. The allowance exceeds δ·control
///   whenever `control < 4/δ²`, and below that the leg reads "no increase", which the text says.
/// - Carless leg: transit share `>= T − 2√(T(1 − T)/n)`, `n` the carless catchment trips.
/// - Both need `n >= N_MIN` catchment trips; below it the gating scenario fails as
///   "insufficient catchment trips".
pub fn judge_catchment(tape: CatchmentTape, gating: bool, armed: bool) -> Verdict {
    let control = tape.control_owner_car as f64;
    let allowed = control * (1.0 - DELTA) + 2.0 * control.sqrt();
    let owner_pass = tape.owner_car as f64 <= allowed;
    let detects_fall = control >= 4.0 / (DELTA * DELTA);
    let share = tape.carless_transit as f64 / tape.carless_total.max(1) as f64;
    let n = tape.carless_total as f64;
    let floor =
        TRANSIT_SHARE_T - 2.0 * (TRANSIT_SHARE_T * (1.0 - TRANSIT_SHARE_T) / n.max(1.0)).sqrt();
    let carless_pass = tape.carless_total > 0 && share >= floor;
    let text = format!(
        "catchment n={} (min {N_MIN}); owner car trips {} with / {} control, allowed {allowed:.1} ({}); carless transit share {:.3} (floor {floor:.3}, n={})",
        tape.n,
        tape.owner_car,
        tape.control_owner_car,
        if detects_fall { "detects a fall" } else { "no-increase only" },
        share,
        tape.carless_total,
    );
    if !armed {
        return Verdict::ReportOnly(format!("G-MS4 report-only until C2: {text}"));
    }
    if tape.n < N_MIN {
        return if gating {
            Verdict::Fail(format!("insufficient catchment trips: {text}"))
        } else {
            Verdict::ReportOnly(format!("insufficient catchment trips: {text}"))
        };
    }
    if !gating {
        return Verdict::ReportOnly(text);
    }
    match (owner_pass, carless_pass) {
        (true, true) => Verdict::Pass(text),
        (false, _) => Verdict::Fail(format!("owner leg: {text}")),
        (_, false) => Verdict::Fail(format!("carless leg: {text}")),
    }
}

/// The frozen-in-P0 ladder (§7): which scenario gates G-MS4 and for how many tape days.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Gating {
    Scenario {
        name: &'static str,
        tape_days: u64,
    },
    /// No scenario reaches `N_MIN` even on the longest tape: report only, and the gap is the
    /// owner's. Never a failure.
    ReportOnly,
}

/// `candidates` are (scenario, catchment trips per day) in preference order. 1. The first that
/// reaches `N_MIN` over its default tape. 2. Otherwise the one with the larger rate, on a tape
/// of `ceil(N_MIN / rate)` days, at most [`MAX_TAPE_DAYS`]. 3. Otherwise report only.
pub fn choose_gating(candidates: &[(&'static str, f64)], default_days: u64) -> Gating {
    if let Some((name, _)) = candidates
        .iter()
        .find(|(_, rate)| *rate * default_days as f64 >= N_MIN as f64)
    {
        return Gating::Scenario {
            name,
            tape_days: default_days,
        };
    }
    let best = candidates
        .iter()
        .copied()
        .filter(|(_, rate)| *rate > 0.0)
        .fold(None, |best: Option<(&'static str, f64)>, next| match best {
            Some(best) if best.1 >= next.1 => Some(best),
            _ => Some(next),
        });
    match best {
        Some((name, rate)) => {
            let days = (N_MIN as f64 / rate).ceil() as u64;
            if days <= MAX_TAPE_DAYS {
                Gating::Scenario {
                    name,
                    tape_days: days.max(default_days),
                }
            } else {
                Gating::ReportOnly
            }
        }
        None => Gating::ReportOnly,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tape(
        owner_car: u64,
        control: u64,
        carless_transit: u64,
        carless_total: u64,
    ) -> CatchmentTape {
        CatchmentTape {
            owner_car,
            carless_transit,
            carless_total,
            control_owner_car: control,
            n: owner_car + carless_total,
        }
    }

    #[test]
    fn catchment_gate_fails_below_min_sample() {
        let small = tape(40, 40, 30, 60);
        assert!(small.n < N_MIN);
        let verdict = judge_catchment(small, true, true);
        assert!(verdict.failed(), "{verdict:?}");
        assert!(verdict.text().contains("insufficient catchment trips"));
        // Not the gating scenario: reported, never failed.
        assert!(!judge_catchment(small, false, true).failed());
        // Unarmed (before C2): reported on the gating scenario too.
        assert!(!judge_catchment(small, true, false).failed());
    }

    #[test]
    fn catchment_gate_noise_threshold() {
        // control 400: allowed 400 × 0.95 + 2 × 20 = 420.
        let pass = |owner_car, transit, total| {
            !judge_catchment(tape(owner_car, 400, transit, total), true, true).failed()
        };
        assert!(pass(420, 100, 200));
        assert!(!pass(421, 100, 200));
        // Carless leg: n = 200, T = 0.3: floor 0.3 − 2√(0.21/200) = 0.2352, so 48 of 200 pass
        // and 47 do not.
        assert!(pass(300, 48, 200));
        assert!(!pass(300, 47, 200));
        // A small control cannot detect the fall: the text says "no-increase".
        let small = judge_catchment(tape(100, 100, 100, 200), true, true);
        assert!(small.text().contains("no-increase only"), "{small:?}");
        let big = judge_catchment(tape(1500, 2000, 100, 200), true, true);
        assert!(big.text().contains("detects a fall"), "{big:?}");
    }

    #[test]
    fn catchment_gate_report_only_when_no_scenario_reaches_n_min() {
        // 1. A scenario reaching n_min on its default tape gates, in preference order.
        assert_eq!(
            choose_gating(&[("showcase_city", 120.0), ("transit_basic", 0.0)], 2),
            Gating::Scenario {
                name: "showcase_city",
                tape_days: 2
            }
        );
        // 2. Otherwise the larger rate on a longer tape: ceil(200 / 40) = 5 days.
        assert_eq!(
            choose_gating(&[("transit_basic", 5.0), ("showcase_city", 40.0)], 2),
            Gating::Scenario {
                name: "showcase_city",
                tape_days: 5
            }
        );
        // 3. Beyond six days, or nothing at all: report only. Never a failure.
        assert_eq!(
            choose_gating(&[("transit_basic", 0.0), ("showcase_city", 20.0)], 2),
            Gating::ReportOnly
        );
        assert_eq!(
            choose_gating(&[("transit_basic", 0.0)], 2),
            Gating::ReportOnly
        );
        assert_eq!(choose_gating(&[], 2), Gating::ReportOnly);
        assert!(!judge_catchment(CatchmentTape::default(), false, true).failed());
    }

    #[test]
    fn g_ms2_band_is_on_delta_vs_spike() {
        let split = |walk, car| Split {
            walk,
            car,
            transit: 100.0 - walk - car,
        };
        let parent = split(70.0, 30.0);
        // A part designed to move the split by −12 car passes when it does, even at 12 pts…
        let moved = split_delta(split(82.0, 18.0), parent);
        assert!(ms2_band(moved, split_delta(split(81.0, 19.0), parent)).is_ok());
        // …and fails when the move is not the designed one.
        assert!(ms2_band(moved, Split::default()).is_err());
        // K and G (frozen delta zero) fail on a 6-pt move and pass on 5.
        assert!(ms2_band(split_delta(split(64.0, 36.0), parent), Split::default()).is_err());
        assert!(ms2_band(split_delta(split(65.0, 35.0), parent), Split::default()).is_ok());
    }

    #[test]
    fn decomposition_identity_matches_the_worked_example() {
        // §7: ownership 0.85, a = 0.95, f = 0.05 and s = 0.22 give car ≈ 60 %.
        let c = 0.15;
        let d = decompose(Split::default(), c, 0.95 * 1.0, 0.22, Some(0.05));
        let (walk, car) = (d.predicted_walk.unwrap(), d.predicted_car.unwrap());
        assert!((car - 100.0 * 0.85 * 0.95 * 0.78 * 0.95).abs() < 1e-9);
        assert!((car - 59.8).abs() < 0.2, "{car}");
        // Walk and car sum to everything when nothing rides.
        assert!((walk + car - 100.0).abs() < 1e-9);
        // Without attributable counters there is no prediction to compare with.
        assert_eq!(
            decompose(Split::default(), c, 0.9, 0.2, None).residual_car,
            None
        );
    }

    #[test]
    fn median_reads_the_bucket_middle() {
        let hist: BTreeMap<u16, u64> = [(1, 10), (5, 10), (30, 5)].into();
        assert_eq!(median_from_buckets(&hist), Some(55.0));
        assert_eq!(median_from_buckets(&BTreeMap::new()), None);
    }

    #[test]
    fn shift_watch_times_arrivals_and_skips_those_already_at_work() {
        let ids: [u32; 3] = [0, 1, 2];
        let sample = |id, at_work, active| WorkerSample {
            id,
            start: Some(8 * 3600),
            at_work,
            active,
        };
        let mut watch = ShiftWatch::<u32>::default();
        // The window opens at 09:00 with worker 0 already at work: not an arrival.
        watch.ingest(
            1,
            9 * 3600,
            &[sample(ids[0], true, true), sample(ids[1], false, true)],
        );
        assert_eq!(watch.arrivals, 0);
        // Worker 1 arrives at 09:10, ten minutes into the next hour: 70 minutes late.
        watch.ingest(
            1,
            9 * 3600 + 600,
            &[sample(ids[0], true, true), sample(ids[1], true, true)],
        );
        assert_eq!((watch.arrivals, watch.delay_s), (1, 4_200));
        // Worker 2 arrives at 07:30 before the shift: zero delay, and attends from 08:00.
        watch.ingest(2, 7 * 3600 + 1_800, &[sample(ids[2], true, false)]);
        watch.ingest(2, 8 * 3600, &[sample(ids[2], true, true)]);
        assert_eq!((watch.arrivals, watch.delay_s), (2, 4_200));
        assert!(watch.attended[&2].contains(&ids[2]));
    }

    #[test]
    fn shift_start_is_found_to_the_minute() {
        let shift = prototypes::RecTimeInterval::new((8, 20), (18, 20));
        assert_eq!(shift_start_seconds(&shift), Some((8 * 60 + 20) * 60));
        assert_eq!(
            shift_start_seconds(&prototypes::RecTimeInterval::always()),
            None
        );
        assert_eq!(
            shift_start_seconds(&prototypes::RecTimeInterval::never()),
            None
        );
    }
}
