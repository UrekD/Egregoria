//! MS-PLAN part K: the mode-choice cost kernel, the saved `ModeCosts` resource and the
//! `TripObserver` measurement hooks. Every cost is in ticks, every random draw is a
//! `common::hash_u64` of saved IDs and ticks, and nothing here calls a transcendental function:
//! exponentials and negative logarithms come from the integer tables below.
//!
//! K only measures. No router decision reads `choose` yet (part A), and no shopper or hiring
//! code reads `race_key` or `hire_anchor` yet (parts B1 and B2), so the items they will use are
//! allowed to look unused until those parts land.
#![allow(dead_code)]

use crate::economy::{TripMode, TripPurpose};
use crate::map::{BuildingID, Map};
use crate::map_dynamic::{Destination, LineID, Router};
use crate::souls::household::BASKET_TRAVEL_LIMIT;
use crate::world::HumanID;
use crate::SoulID;
use geom::Vec2;
use prototypes::{Money, Tick, TICKS_PER_DAY, TICKS_PER_HOUR, TICKS_PER_REALTIME_SECOND};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

pub(crate) const CAR_FREEFLOW_PACE: f32 = 6.0; // m/real s; replaces the work.rs commute pace (same value)
pub(crate) const DETOUR: f32 = 1.3; // road distance over straight distance
pub(crate) const CURB_TO_DOOR_M: f32 = 60.0;
pub const PARKING_PRIOR_SECONDS: u32 = 120;
pub(crate) const CAR_COST_PER_KM: Money = Money::new_bucks(2); // perceived only (decision 4)
pub(crate) const TASTE_SPREAD_PERMILLE: u32 = 250;
pub(crate) const PICKUP_CAP_M: f32 = 600.0; // 1.5 x PERSONAL_CAR_ACCESS_RADIUS
/// Same value as `VALUE_OF_TIME_PER_GAME_HOUR` in `transit_path.rs`, which is private to that
/// module. Part C moves the one definition here when it removes TP's own estimate.
pub(crate) const VALUE_OF_TIME_PER_GAME_HOUR: Money = Money::new_bucks(20);

/// The prior parking overhead in ticks.
pub const PRIOR_TICKS: u32 = PARKING_PRIOR_SECONDS * TICKS_PER_REALTIME_SECOND as u32;
/// Perceived running cost of a driven metre, in ticks of time at `VALUE_OF_TIME_PER_GAME_HOUR`.
const RUNNING_TICKS_PER_M: f32 = (CAR_COST_PER_KM.0 as f32 / VALUE_OF_TIME_PER_GAME_HOUR.0 as f32)
    * TICKS_PER_HOUR as f32
    / 1000.0;
const TPS: f32 = TICKS_PER_REALTIME_SECOND as f32;

/// Grid sizes, metres.
pub(crate) const OVERHEAD_CELL_M: f32 = 256.0;
pub(crate) const RESIDENTIAL_CELL_M: f32 = 256.0;
pub const STOP_CELL_M: f32 = 600.0;

/// Constants that part K's P0 freezes for the later parts. They are read by those parts, not by K.
///
/// STATUS: PROVISIONAL. P0's incremental K+B1+C+A spike has not been run (see the K notes), so
/// every value here is the MS-PLAN proposal, not a measured freeze. Part B1 or C must not treat
/// them as measured until the spike has been run and this block is re-committed.
pub(crate) mod frozen {
    /// `base(density)` of C1, permille.
    pub const OWNERSHIP_LOW_PERMILLE: u32 = 900;
    pub const OWNERSHIP_MEDIUM_PERMILLE: u32 = 750;
    pub const OWNERSHIP_HIGH_PERMILLE: u32 = 550;
    /// τ = multiplier × r_rms, permille.
    pub const TAU_SHOP_PERMILLE: u32 = 300;
    pub const TAU_PARK_PERMILLE: u32 = 300;
    pub const TAU_JOB_PERMILLE: u32 = 300;
    pub const TAU_SHOP_MIN_M: f32 = 120.0;
    pub const TAU_SHOP_MAX_M: f32 = 3000.0;
    pub const TAU_PARK_MAX_M: f32 = 300.0;
    /// `PROPERTY_REQUESTS_PER_TICK = clamp(ceil(driving_population / DIVISOR), 32, CEILING)`.
    pub const PROPERTY_REQUESTS_DIVISOR: u32 = 1024;
    pub const PROPERTY_REQUESTS_CEILING: usize = 128;
    /// G-MS1(a): the share of non-leisure trips below 0.5 X_prior, percent.
    pub const S_MAX_PERCENT: u32 = 20;
    /// G-MS4: the intended fall (permille), the carless transit share T (permille), and n_min.
    pub const DELTA_PERMILLE: u32 = 50;
    pub const T_PERMILLE: u32 = 300;
    pub const N_MIN: u32 = 200;
}

// ---------------------------------------------------------------------------------------------
// Integer tables. Generated once from f64 libm by an offline script and committed as literals:
// the simulation never evaluates a transcendental function.
// ---------------------------------------------------------------------------------------------

const LN2_Q16: i64 = 45426;
const E_Q16: i64 = 178145;
/// `(1 - e^-3)` in Q16: the mass of the exponential law truncated at 3 τ.
const TRUNCATED_MASS_Q16: u64 = 62273;

/// `-ln(m)` in Q16 for `m = 0.5 + i / 128`, `i` in 0..64. The segment ends at `m = 1`, where it is 0.
#[rustfmt::skip]
const NEGLOG_MANTISSA_Q16: [u32; 64] = [
    45426, 44410, 43409, 42424, 41453, 40496, 39553, 38624,
    37707, 36803, 35911, 35032, 34164, 33307, 32461, 31627,
    30802, 29988, 29184, 28390, 27605, 26829, 26063, 25305,
    24556, 23815, 23083, 22359, 21643, 20934, 20233, 19540,
    18854, 18174, 17502, 16837, 16178, 15526, 14880, 14241,
    13608, 12981, 12360, 11744, 11135, 10530, 9932, 9339,
    8751, 8169, 7591, 7019, 6451, 5889, 5331, 4778,
    4230, 3686, 3146, 2611, 2081, 1554, 1032, 514,
];
#[rustfmt::skip]
const EXP_FRACTION_Q16: [u32; 64] = [
    65536, 66568, 67616, 68681, 69763, 70861, 71977, 73111,
    74262, 75431, 76619, 77826, 79052, 80296, 81561, 82845,
    84150, 85475, 86821, 88188, 89577, 90988, 92421, 93876,
    95354, 96856, 98381, 99930, 101504, 103103, 104726, 106375,
    108051, 109752, 111480, 113236, 115019, 116831, 118670, 120539,
    122437, 124365, 126324, 128313, 130334, 132386, 134471, 136589,
    138740, 140925, 143144, 145398, 147688, 150013, 152376, 154775,
    157213, 159688, 162203, 164757, 167352, 169987, 172664, 175383,
];
#[rustfmt::skip]
const EXP_INTEGER_Q16: [u64; 17] = [
    65536, 178145, 484249, 1316326, 3578144, 9726405,
    26439109, 71868951, 195360063, 531043708, 1443526462, 3923911751,
    10666298010, 28994004059, 78813874367, 214238322522, 582360139072,
];
/// `(cos, sin)` of `2π i / 64` in Q14.
#[rustfmt::skip]
pub(crate) const UNIT_VECTORS_Q14: [(i16, i16); 64] = [
    (16384, 0), (16305, 1606), (16069, 3196), (15679, 4756),
    (15137, 6270), (14449, 7723), (13623, 9102), (12665, 10394),
    (11585, 11585), (10394, 12665), (9102, 13623), (7723, 14449),
    (6270, 15137), (4756, 15679), (3196, 16069), (1606, 16305),
    (0, 16384), (-1606, 16305), (-3196, 16069), (-4756, 15679),
    (-6270, 15137), (-7723, 14449), (-9102, 13623), (-10394, 12665),
    (-11585, 11585), (-12665, 10394), (-13623, 9102), (-14449, 7723),
    (-15137, 6270), (-15679, 4756), (-16069, 3196), (-16305, 1606),
    (-16384, 0), (-16305, -1606), (-16069, -3196), (-15679, -4756),
    (-15137, -6270), (-14449, -7723), (-13623, -9102), (-12665, -10394),
    (-11585, -11585), (-10394, -12665), (-9102, -13623), (-7723, -14449),
    (-6270, -15137), (-4756, -15679), (-3196, -16069), (-1606, -16305),
    (0, -16384), (1606, -16305), (3196, -16069), (4756, -15679),
    (6270, -15137), (7723, -14449), (9102, -13623), (10394, -12665),
    (11585, -11585), (12665, -10394), (13623, -9102), (14449, -7723),
    (15137, -6270), (15679, -4756), (16069, -3196), (16305, -1606),
];

/// `-ln(u)` in Q16 for `u = v / 2^32`, `1 <= v <= 2^32`: the exponent from the bit length, the
/// mantissa from the table with linear interpolation.
pub(crate) fn neglog_q16(v: u64) -> u32 {
    debug_assert!(v != 0, "-ln(0) is not defined: draws are 1..=2^32");
    if v >= 1 << 32 {
        return 0;
    }
    let lz = v.leading_zeros();
    let p = i64::from(63 - lz);
    let m = v << lz;
    let idx = ((m >> 57) & 63) as usize;
    let frac = ((m >> 41) & 0xFFFF) as i64;
    let a = i64::from(NEGLOG_MANTISSA_Q16[idx]);
    let b = if idx == 63 {
        0
    } else {
        i64::from(NEGLOG_MANTISSA_Q16[idx + 1])
    };
    ((31 - p) * LN2_Q16 + a + (b - a) * frac / 65536) as u32
}

/// `e^x` in Q16 for `x` in `[0, 16]` (clamped): the integer part from one table, the fraction
/// from a 64-entry table with linear interpolation.
pub(crate) fn exp_q16(x: f32) -> u64 {
    let x = if x > 16.0 {
        16.0
    } else if x > 0.0 {
        x
    } else {
        0.0
    };
    let q = (x * 65536.0) as u64;
    let n = (q >> 16) as usize;
    let f = q & 0xFFFF;
    let idx = (f >> 10) as usize;
    let sub = (f & 1023) as i64;
    let a = i64::from(EXP_FRACTION_Q16[idx]);
    let b = if idx == 63 {
        E_Q16
    } else {
        i64::from(EXP_FRACTION_Q16[idx + 1])
    };
    let frac = (a + (b - a) * sub / 1024) as u64;
    (EXP_INTEGER_Q16[n] * frac) >> 16
}

// ---------------------------------------------------------------------------------------------
// The cost kernel.
// ---------------------------------------------------------------------------------------------

/// `common::hash_u64` followed by the splitmix64 finalizer. The Fx hash alone leaves keys that
/// differ in a low word (neighbouring shop IDs under one seed) with correlated high bits, which
/// biases an exponential race; every draw in this module goes through this.
pub(crate) fn mixed_hash<T: std::hash::Hash>(value: T) -> u64 {
    let mut x = common::hash_u64(value).wrapping_add(0x9e37_79b9_7f4a_7c15);
    x = (x ^ (x >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    x ^ (x >> 31)
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct TripCosts {
    pub walk: Option<u32>,
    pub car: Option<u32>,
    pub transit: Option<u32>,
}

fn seconds_to_ticks(seconds: f32) -> u32 {
    (seconds * TPS) as u32
}

/// Ticks to walk `d_m` straight metres, with the road detour.
pub(crate) fn walk_ticks(d_m: f32, walk_speed: f32) -> u32 {
    seconds_to_ticks(d_m * DETOUR / walk_speed)
}

/// Ticks from the origin to the destination door by car: the walk to the car, the walk from
/// the curb to the door, the free-flow drive and the parking overhead of the destination cell.
/// `drive_m` is already detoured (`d × DETOUR` for an estimate, the route length when routed).
pub(crate) fn car_time_ticks(
    c: &ModeCosts,
    access_m: f32,
    drive_m: f32,
    dest: Vec2,
    walk_speed: f32,
) -> u32 {
    let moving = (access_m + CURB_TO_DOOR_M) / walk_speed + drive_m / CAR_FREEFLOW_PACE;
    seconds_to_ticks(moving).saturating_add(c.overhead(dest))
}

/// `car_time_ticks` plus the perceived running cost of the driven distance.
pub(crate) fn car_ticks(
    c: &ModeCosts,
    access_m: f32,
    drive_m: f32,
    dest: Vec2,
    walk_speed: f32,
) -> u32 {
    car_time_ticks(c, access_m, drive_m, dest, walk_speed)
        .saturating_add((drive_m * RUNNING_TICKS_PER_M) as u32)
}

/// The largest straight distance a car can cover inside `budget_ticks`, in closed form.
pub(crate) fn owner_reach_m(
    c: &ModeCosts,
    access_m: f32,
    dest: Vec2,
    budget_ticks: u32,
    walk_speed: f32,
) -> f32 {
    let fixed =
        seconds_to_ticks((access_m + CURB_TO_DOOR_M) / walk_speed).saturating_add(c.overhead(dest));
    if budget_ticks <= fixed {
        return 0.0;
    }
    (budget_ticks - fixed) as f32 / TPS * CAR_FREEFLOW_PACE / DETOUR
}

/// The straight distance within which a basket may be walked: what `walk_fits` allows for the
/// basket's travel budget, `speed × (BASKET_TRAVEL_LIMIT − 60 s)`.
pub(crate) fn shopping_walk_limit_m(walk_speed: f32) -> f32 {
    let budget = BASKET_TRAVEL_LIMIT - 60 * TICKS_PER_REALTIME_SECOND;
    walk_speed * (budget as f32 / TPS)
}

/// The straight distance at which walking and a car cost the same at `overhead_ticks`, for a
/// taste of 1000 and no walk to the car. Infinite when walking is never slower per metre.
pub(crate) fn crossover_m(overhead_ticks: u32, walk_speed: f32) -> f32 {
    let walk_slope = DETOUR * TPS / walk_speed;
    let car_slope = DETOUR * TPS / CAR_FREEFLOW_PACE + DETOUR * RUNNING_TICKS_PER_M;
    if walk_slope <= car_slope {
        return f32::INFINITY;
    }
    (CURB_TO_DOOR_M / walk_speed * TPS + overhead_ticks as f32) / (walk_slope - car_slope)
}

/// The crossover at the prior overhead: the unit that trip distances are reported in.
pub fn x_prior(walk_speed: f32) -> f32 {
    crossover_m(PRIOR_TICKS, walk_speed)
}

/// A person's lasting preference for or against driving, permille around 1000: a pure function
/// of the saved human ID and the saved trip start, so a replan sees the same taste.
pub(crate) fn taste(human: HumanID, trip_start: Tick) -> u32 {
    let low = 1000 - TASTE_SPREAD_PERMILLE / 2;
    low + (mixed_hash((human, trip_start.0, 0x7a57_e5a1_u32))
        % u64::from(TASTE_SPREAD_PERMILLE + 1)) as u32
}

/// The cheapest feasible mode with the car's cost scaled by the taste. Ties go Walk, then
/// Transit, then Car. `None` when no mode is feasible.
pub(crate) fn choose(c: TripCosts, taste: u32) -> Option<TripMode> {
    let car = c.car.map(|car| u64::from(car) * u64::from(taste) / 1000);
    let mut best: Option<(u64, TripMode)> = None;
    for (cost, mode) in [
        (c.walk.map(u64::from), TripMode::Walk),
        (c.transit.map(u64::from), TripMode::Transit),
        (car, TripMode::Car),
    ] {
        if let Some(cost) = cost {
            if best.is_none_or(|(lowest, _)| cost < lowest) {
                best = Some((cost, mode));
            }
        }
    }
    best.map(|(_, mode)| mode)
}

/// Exponential-race key: ascending key order is weighted sampling without replacement with
/// weight `e^(−d/τ)`. `neglog(u) × e^(d/τ)` with `u` hashed from `(seed, item)`.
pub(crate) fn race_key(seed: u64, item: u64, d_m: f32, tau_m: f32) -> u64 {
    let r = mixed_hash((seed, item)) >> 32;
    let neglog = u64::from(neglog_q16(r + 1)).max(1);
    neglog * exp_q16(d_m / tau_m)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum DestKind {
    Shop,
    Park,
    Job,
}

/// The decay length of a destination law, metres.
pub(crate) fn tau(extent: &CityExtent, kind: DestKind) -> f32 {
    let permille = match kind {
        DestKind::Shop => frozen::TAU_SHOP_PERMILLE,
        DestKind::Park => frozen::TAU_PARK_PERMILLE,
        DestKind::Job => frozen::TAU_JOB_PERMILLE,
    };
    let tau = extent.r_rms_m * permille as f32 / 1000.0;
    let max = match kind {
        DestKind::Park => frozen::TAU_PARK_MAX_M,
        DestKind::Shop | DestKind::Job => frozen::TAU_SHOP_MAX_M,
    };
    tau.clamp(frozen::TAU_SHOP_MIN_M, max)
}

/// A point at distance `r = τ T⁻¹(u) <= 3τ` from the job door, `T` the exponential law truncated
/// at 3 τ, in a direction taken from the unit-vector table. Up to four draws are redone until the
/// point's cell has a residential door; otherwise the anchor is the job door itself.
pub(crate) fn hire_anchor(c: &ModeCosts, job: Vec2, tau: f32, seed: u64) -> Vec2 {
    for attempt in 0..4u32 {
        let h = mixed_hash((seed, attempt, 0x41c4_u32));
        let u = h >> 32;
        let w = (1u64 << 32) - ((u * TRUNCATED_MASS_Q16) >> 16);
        let r = tau * (neglog_q16(w) as f32 / 65536.0);
        let (cos, sin) = UNIT_VECTORS_Q14[(h & 63) as usize];
        let anchor = Vec2::new(
            job.x + r * (f32::from(cos) / 16384.0),
            job.y + r * (f32::from(sin) / 16384.0),
        );
        if c.residential_cells
            .contains(&cell_of(anchor, RESIDENTIAL_CELL_M))
        {
            return anchor;
        }
    }
    job
}

pub(crate) fn cell_of(pos: Vec2, size: f32) -> (i16, i16) {
    ((pos.x / size).floor() as i16, (pos.y / size).floor() as i16)
}

// ---------------------------------------------------------------------------------------------
// ModeCosts: the saved resource.
// ---------------------------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CityExtent {
    pub centroid: Vec2,
    pub r_rms_m: f32,
    pub at_hour: Option<u64>,
}

/// Exact integer sums of door positions rounded to metres, so the extent does not depend on the
/// order the doors are visited in.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ExtentSums {
    pub n: i64,
    pub x: i64,
    pub y: i64,
    pub r2: i128,
}

impl ExtentSums {
    pub(crate) fn add(&mut self, door: Vec2) {
        let (x, y) = (door.x.round() as i64, door.y.round() as i64);
        self.n += 1;
        self.x += x;
        self.y += y;
        self.r2 += i128::from(x) * i128::from(x) + i128::from(y) * i128::from(y);
    }

    pub(crate) fn extent(self, hour: u64) -> CityExtent {
        let at_hour = Some(hour);
        if self.n == 0 {
            return CityExtent {
                centroid: Vec2::ZERO,
                r_rms_m: 0.0,
                at_hour,
            };
        }
        let n = i128::from(self.n);
        let (x, y) = (i128::from(self.x), i128::from(self.y));
        // n² times the variance, exact.
        let spread = (n * self.r2 - x * x - y * y).max(0);
        let r_rms = (spread as f64).sqrt() / self.n as f64;
        CityExtent {
            centroid: Vec2::new(self.x as f32 / self.n as f32, self.y as f32 / self.n as f32),
            r_rms_m: r_rms as f32,
            at_hour,
        }
    }
}

/// An exponentially weighted mean of parking overheads, ticks.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Ewma {
    pub ticks: u32,
    pub n: u8,
}

impl Ewma {
    const FULL: u8 = 8;
    const ALPHA_DIVISOR: i64 = 16;

    /// The value choice may read: the prior until eight samples have been seen.
    fn value(self) -> u32 {
        if self.n >= Self::FULL {
            self.ticks
        } else {
            PRIOR_TICKS
        }
    }

    /// The raw mean, below the prior too, once there is a sample.
    pub(crate) fn raw(self) -> Option<u32> {
        (self.n > 0).then_some(self.ticks)
    }

    fn base(self) -> i64 {
        i64::from(if self.n == 0 { PRIOR_TICKS } else { self.ticks })
    }

    fn push(&mut self, sample: u32) {
        let base = self.base();
        self.ticks = (base + (i64::from(sample) - base) / Self::ALPHA_DIVISOR) as u32;
        self.n = self.n.saturating_add(1).min(Self::FULL);
    }

    fn towards(&mut self, target: u32) {
        let base = self.base();
        self.ticks = (base + (i64::from(target) - base) / Self::ALPHA_DIVISOR) as u32;
    }
}

/// A Car plan whose arrival has not been sampled yet.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct PendingCar {
    pub trip_start: u64,
    pub committed: u64,
    pub freeflow: u32,
    pub cell: (i16, i16),
}

/// The measured city: extent, parking overhead per destination cell, and the Car plans being
/// timed. An optional save section (`mode_costs`); old saves load `Default`. The layout is
/// positional, so it carries the fields that parts B2 and C read and write as well.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ModeCosts {
    pub extent: CityExtent,
    pub driving_population: u32,
    pub residential_cells: BTreeSet<(i16, i16)>,
    pub stop_cells: BTreeMap<(i16, i16), Vec<LineID>>,
    pub overhead: BTreeMap<(i16, i16), Ewma>,
    pub global: Ewma,
    /// Cells and `global` that took a sample since the last hourly pass (for relaxation).
    pub touched_cells: BTreeSet<(i16, i16)>,
    pub global_touched: bool,
    pub pending: BTreeMap<HumanID, PendingCar>,
    /// Arrival samples and fallback penalties of the current pass; folded sorted at its end.
    #[serde(skip)]
    pub samples: Vec<(HumanID, (i16, i16), u32)>,
    #[serde(skip)]
    pub penalties: Vec<(HumanID, (i16, i16))>,
    /// Part C's reconcile sweep: the last resident visited, and the hour's action count.
    pub reconcile_cursor: Option<SoulID>,
    pub reconcile_actions_hour: (u64, u32),
    /// The building scan of the hour in progress (see `HourlyScan`). Last in the layout.
    pub scan: HourlyScan,
}

/// The hourly building scan, spread over the ticks of the hour. It folds a bounded number of
/// buildings per tick into the accumulators below; the next game-hour boundary finishes what is
/// left, publishes the accumulators as the city's extent, residential cells and driving
/// population, and starts a new scan. Saved, so that a load part-way through the scan continues
/// to the same result. `todo` is the buildings still to visit, in reverse visiting order: the map
/// is a slot map with no way to resume at a key, so the order is fixed when the scan starts.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct HourlyScan {
    pub todo: Vec<BuildingID>,
    pub sums: ExtentSums,
    pub residential: BTreeSet<(i16, i16)>,
    pub driving: u32,
}

impl HourlyScan {
    /// A scan of every building now on the map.
    fn start(map: &Map) -> Self {
        let mut todo: Vec<BuildingID> = map.buildings().keys().collect();
        todo.reverse();
        Self {
            todo,
            ..Self::default()
        }
    }

    /// Folds up to `budget` buildings. A building that has gone since the scan started is skipped.
    fn fold(
        &mut self,
        budget: usize,
        map: &Map,
        infos: &crate::map_dynamic::BuildingInfos,
        world: &crate::world::World,
    ) {
        use crate::map::BuildingKind;

        for _ in 0..budget {
            let Some(id) = self.todo.pop() else {
                return;
            };
            let Some(building) = map.buildings().get(id) else {
                continue;
            };
            let info = infos.get(id);
            let residential = building.kind == BuildingKind::House
                || info.is_some_and(|info| !info.residents.is_empty());
            let workplace =
                building.kind.as_goods_company().is_some() && !building.is_abandoned_growable();
            let door = building.door_pos.xy();
            if residential {
                self.residential.insert(cell_of(door, RESIDENTIAL_CELL_M));
            }
            if residential || workplace {
                self.sums.add(door);
            }
            for soul in info.into_iter().flat_map(|info| &info.residents) {
                if let SoulID::Human(human) = soul {
                    self.driving += u32::from(
                        world
                            .humans
                            .get(*human)
                            .is_some_and(|human| human.router.personal_car.is_some()),
                    );
                }
            }
        }
    }
}

impl ModeCosts {
    /// The parking overhead used in choice, ticks: never below the prior, and never above four
    /// times the city-wide level.
    pub(crate) fn overhead(&self, dest: Vec2) -> u32 {
        let cell = self
            .overhead
            .get(&cell_of(dest, OVERHEAD_CELL_M))
            .map_or(PRIOR_TICKS, |ewma| ewma.value());
        let cap = self.global.value().max(PRIOR_TICKS).saturating_mul(4);
        cell.min(cap).max(PRIOR_TICKS)
    }

    /// Whether the hourly pass has to run for this game hour.
    pub(crate) fn due(&self, hour: u64) -> bool {
        self.extent.at_hour != Some(hour)
    }

    pub(crate) fn has_pending(&self, human: HumanID, trip_start: Tick) -> bool {
        self.pending
            .get(&human)
            .is_some_and(|p| p.trip_start == trip_start.0)
    }

    /// A plan was first labelled Car. The clock starts here, not at the trip start, so waits
    /// for the property budget before the commitment are not part of the overhead.
    pub(crate) fn commit_car(
        &mut self,
        human: HumanID,
        trip_start: Tick,
        now: Tick,
        freeflow: u32,
        cell: (i16, i16),
    ) {
        if self.has_pending(human, trip_start) {
            return;
        }
        self.pending.insert(
            human,
            PendingCar {
                trip_start: trip_start.0,
                committed: now.0,
                freeflow,
                cell,
            },
        );
    }

    /// A trip arrived. The entry of this trip is consumed; a Car arrival leaves a sample
    /// unless it ends in the arriver's own home property. An entry of an older trip is dropped.
    pub(crate) fn observe_arrival(
        &mut self,
        human: HumanID,
        trip_start: Tick,
        mode: TripMode,
        now: Tick,
        own_property_home: bool,
    ) {
        let Some(entry) = self.pending.remove(&human) else {
            return;
        };
        if entry.trip_start != trip_start.0 || mode != TripMode::Car || own_property_home {
            return;
        }
        let sample = now
            .0
            .saturating_sub(entry.committed)
            .saturating_sub(u64::from(entry.freeflow));
        self.samples
            .push((human, entry.cell, sample.min(u64::from(u32::MAX)) as u32));
    }

    /// A planned Car trip fell back to walking: the destination cell pays the clamp ceiling.
    pub(crate) fn penalise_fallback(&mut self, human: HumanID, trip_start: Tick) {
        if !self.has_pending(human, trip_start) {
            return;
        }
        if let Some(entry) = self.pending.remove(&human) {
            self.penalties.push((human, entry.cell));
        }
    }

    fn sample_ceiling(&self) -> u32 {
        self.global
            .value()
            .saturating_mul(4)
            .saturating_add(TICKS_PER_HOUR as u32)
    }

    /// Fold the pass's samples and penalties, sorted by human, so that the result does not depend
    /// on the order the humans were visited in. Empty between ticks.
    pub(crate) fn fold_samples(&mut self) {
        if self.samples.is_empty() && self.penalties.is_empty() {
            return;
        }
        let mut samples = std::mem::take(&mut self.samples);
        samples.sort_unstable();
        for (_, cell, sample) in samples {
            let sample = sample.min(self.sample_ceiling());
            self.overhead.entry(cell).or_default().push(sample);
            self.touched_cells.insert(cell);
            self.global.push(sample);
            self.global_touched = true;
        }
        let mut penalties = std::mem::take(&mut self.penalties);
        penalties.sort_unstable();
        for (_, cell) in penalties {
            let ceiling = self.sample_ceiling();
            self.overhead.entry(cell).or_default().push(ceiling);
            self.touched_cells.insert(cell);
        }
    }

    /// The game-hour boundary pass: publishes the finished building scan, takes the transit stops,
    /// relaxes cells and `global` that took no samples, and sweeps the stale pending entries.
    /// The caller has folded the rest of the scan before this and starts the next one after it.
    pub(crate) fn apply_hourly(
        &mut self,
        hour: u64,
        now: Tick,
        stop_cells: BTreeMap<(i16, i16), Vec<LineID>>,
        alive: impl Fn(HumanID) -> bool,
    ) {
        let scan = std::mem::take(&mut self.scan);
        self.extent = scan.sums.extent(hour);
        self.driving_population = scan.driving;
        self.residential_cells = scan.residential;
        self.stop_cells = stop_cells;

        let global = self.global.value();
        let touched = std::mem::take(&mut self.touched_cells);
        self.overhead.retain(|cell, ewma| {
            if !touched.contains(cell) {
                ewma.towards(global);
            }
            let close = u64::from(ewma.ticks.abs_diff(global)) * 100 <= u64::from(global);
            !(ewma.n >= Ewma::FULL && close)
        });
        if !std::mem::take(&mut self.global_touched) && self.global.n > 0 {
            self.global.towards(PRIOR_TICKS);
        }

        let day = TICKS_PER_DAY;
        self.pending
            .retain(|human, entry| alive(*human) && entry.committed + day >= now.0);
    }
}

/// The transit stops by cell, with the lines serving each. Read whole at the hour boundary: a
/// city has a few hundred stops.
fn stop_cells(sim: &crate::Simulation) -> BTreeMap<(i16, i16), Vec<LineID>> {
    use crate::map_dynamic::Transit;

    let transit = sim.read::<Transit>();
    let mut cells: BTreeMap<(i16, i16), Vec<LineID>> = BTreeMap::new();
    for line in transit.lines.values() {
        for stop in &line.stops {
            let Some(stop) = transit.stops.get(*stop) else {
                continue;
            };
            let lines = cells
                .entry(cell_of(stop.pos.xy(), STOP_CELL_M))
                .or_default();
            if !lines.contains(&line.id) {
                lines.push(line.id);
            }
        }
    }
    for lines in cells.values_mut() {
        lines.sort_unstable();
    }
    cells
}

/// Advances the hourly pass: folds this tick's share of the building scan, and at a game-hour
/// boundary (or on the first tick, when `at_hour` is still unset, which is stored even for an
/// empty city so that nothing rescans every tick) finishes the scan, publishes it and starts the
/// next. The first scan, and the one after loading a save without the section, is not chunked:
/// there is nothing older to keep serving.
pub(crate) fn mode_costs_update(sim: &mut crate::Simulation) {
    let now = crate::map_dynamic::transit::simulation_elapsed_ticks(sim);
    mode_costs_step(sim, now);
}

fn mode_costs_step(sim: &crate::Simulation, now: Tick) {
    use crate::map_dynamic::BuildingInfos;

    let hour = now.0 / TICKS_PER_HOUR;
    let mut costs = sim.write::<ModeCosts>();
    let due = costs.due(hour);
    if !due && costs.scan.todo.is_empty() {
        return;
    }
    let map = sim.map();
    let infos = sim.read::<BuildingInfos>();
    let world = sim.world();
    if costs.extent.at_hour.is_none() {
        costs.scan = HourlyScan::start(&map);
    }
    let budget = if due {
        usize::MAX
    } else {
        map.buildings()
            .len()
            .div_ceil((TICKS_PER_HOUR / 2) as usize)
    };
    costs.scan.fold(budget, &map, &infos, world);
    if due {
        costs.apply_hourly(hour, now, stop_cells(sim), |human| {
            world.humans.contains_key(human)
        });
        costs.scan = HourlyScan::start(&map);
    }
}

// ---------------------------------------------------------------------------------------------
// Router hooks. Each one is a single call from router.rs.
// ---------------------------------------------------------------------------------------------

/// A plan was labelled `mode`. The first Car label of a trip starts its timing; a Walk label
/// that the router reports as a fallback (`fell_back`: the park-fail walk or the owner's property
/// walk) for a trip that was timed as a Car trip penalises the destination cell. Any other Walk
/// relabel (a vanished car, a replan after parking) charges nothing.
pub(crate) fn on_plan(
    mode_costs: &mut ModeCosts,
    human: HumanID,
    router: &Router,
    mode: TripMode,
    drives_own_car: bool,
    fell_back: bool,
    now: Tick,
    origin: Vec2,
    car_pos: Option<Vec2>,
    in_car: bool,
    dest: Vec2,
    walk_speed: f32,
) {
    let Some(trip_start) = router.trip_start else {
        return;
    };
    match mode {
        TripMode::Car if drives_own_car => {
            let access = if in_car {
                0.0
            } else {
                car_pos.map_or(0.0, |car| car.distance(origin))
            };
            // The sample is taken at the door, so the free-flow part carries the curb-to-door
            // walk too, as `car_time_ticks` does.
            let freeflow = seconds_to_ticks(
                (access + CURB_TO_DOOR_M) / walk_speed
                    + origin.distance(dest) * DETOUR / CAR_FREEFLOW_PACE,
            );
            mode_costs.commit_car(
                human,
                trip_start,
                now,
                freeflow,
                cell_of(dest, OVERHEAD_CELL_M),
            );
        }
        TripMode::Walk if fell_back => mode_costs.penalise_fallback(human, trip_start),
        _ => {}
    }
}

pub(crate) fn destination_pos(map: &Map, dest: Destination) -> Option<Vec2> {
    match dest {
        Destination::Outside(pos) => Some(pos.xy()),
        Destination::Building(id) => map.get(id).map(|building| building.door_pos.xy()),
    }
}

// ---------------------------------------------------------------------------------------------
// TripObserver: measurement that never steers the simulation (noserialize).
// ---------------------------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum TripClass {
    OwnerAccessibleCar,
    OwnerWithoutCar,
    Carless,
}

/// What was known when the mode was chosen (written by part A).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlanRecord {
    pub class: TripClass,
    pub walk_ticks: Option<u32>,
    /// The tasted car cost.
    pub car_ticks: Option<u32>,
    /// The floored overhead used.
    pub o_plan: u32,
    pub access_m: f32,
    pub mandatory_return: bool,
    pub walk_infeasible: bool,
    /// The person's own walking speed and the crossover it implies: short trips are binned
    /// against this, not against the city constant.
    pub walk_speed: f32,
    pub x_prior_m: f32,
}

/// Which mode the plan-time costs favoured, with a 10 % margin.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Favoured {
    Walk,
    Car,
    Neither,
}

impl PlanRecord {
    pub fn favoured(&self) -> Favoured {
        match (self.walk_ticks, self.car_ticks) {
            (Some(walk), Some(car)) if u64::from(car) * 10 <= u64::from(walk) * 9 => Favoured::Car,
            (Some(walk), Some(car)) if u64::from(walk) * 10 <= u64::from(car) * 9 => Favoured::Walk,
            (None, Some(_)) => Favoured::Car,
            (Some(_), None) => Favoured::Walk,
            _ => Favoured::Neither,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Mark {
    SpawnCarNoParking,
    CarLostAway,
}

fn mode_index(mode: TripMode) -> u8 {
    match mode {
        TripMode::Walk => 0,
        TripMode::Car => 1,
        TripMode::Transit => 2,
    }
}

/// Distance in units of `X_prior`: below 0.5, 0.5-1, 1-2, 2-3, 3 and above.
pub fn distance_bin(d_m: f32, x_prior_m: f32) -> u8 {
    let units = d_m / x_prior_m;
    if units < 0.5 {
        0
    } else if units < 1.0 {
        1
    } else if units < 2.0 {
        2
    } else if units < 3.0 {
        3
    } else {
        4
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct ArrivalBin {
    pub mode: u8,
    pub purpose: TripPurpose,
    pub class: Option<TripClass>,
    pub distance: Option<u8>,
}

pub const DISTANCE_BUCKET_M: f32 = 10.0;
pub const MAX_DISTANCE_BUCKET: u16 = 500;

/// What the router knew about the person's car when the trip ended, whatever the plan record
/// says: carless, an owner on a walk-only errand (the car is not available for it), or an owner
/// free to drive. Needs no plan record, so it is valid before part A writes any.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Holding {
    Carless,
    OwnerWalkOnly,
    Owner,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct HoldingBin {
    pub holding: Holding,
    pub mode: u8,
    pub purpose: TripPurpose,
    pub distance: Option<u8>,
}

/// G-MS3's key: plan-time favoured mode, whether the overhead used was at most twice the
/// prior, and the mode that was driven.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct PlanBin {
    pub favoured: Favoured,
    pub low_overhead: bool,
    pub mode: u8,
    pub distance: u8,
}

/// Stops on a grid. A trip is in the catchment when both ends are within `radius` of distinct
/// stops and the straight distance is at least `min_d`.
#[derive(Clone, Debug)]
pub struct Catchment {
    radius: f32,
    min_d: f32,
    cells: BTreeMap<(i32, i32), Vec<(u32, Vec2)>>,
}

impl Catchment {
    pub fn new(stops: impl IntoIterator<Item = Vec2>, radius: f32, min_d: f32) -> Self {
        let mut cells: BTreeMap<(i32, i32), Vec<(u32, Vec2)>> = BTreeMap::new();
        for (i, stop) in stops.into_iter().enumerate() {
            cells
                .entry(Self::cell(stop, radius))
                .or_default()
                .push((i as u32, stop));
        }
        Self {
            radius,
            min_d,
            cells,
        }
    }

    fn cell(p: Vec2, size: f32) -> (i32, i32) {
        ((p.x / size).floor() as i32, (p.y / size).floor() as i32)
    }

    fn nearest(&self, p: Vec2) -> Option<u32> {
        let (cx, cy) = Self::cell(p, self.radius);
        let mut best: Option<(f32, u32)> = None;
        for x in cx - 1..=cx + 1 {
            for y in cy - 1..=cy + 1 {
                for &(id, stop) in self.cells.get(&(x, y)).into_iter().flatten() {
                    let d2 = stop.distance2(p);
                    if d2 <= self.radius * self.radius && best.is_none_or(|(b, _)| d2 < b) {
                        best = Some((d2, id));
                    }
                }
            }
        }
        best.map(|(_, id)| id)
    }

    pub fn covers(&self, from: Vec2, to: Vec2) -> bool {
        from.distance(to) >= self.min_d
            && matches!((self.nearest(from), self.nearest(to)), (Some(a), Some(b)) if a != b)
    }
}

#[derive(Default)]
pub struct TripObserver {
    plans: BTreeMap<HumanID, PlanRecord>,
    arrivals: BTreeMap<ArrivalBin, u64>,
    plan_bins: BTreeMap<PlanBin, u64>,
    catchment: Option<Catchment>,
    catchment_trips: BTreeMap<(u8, Option<TripClass>), u64>,
    holdings: BTreeMap<HoldingBin, u64>,
    distance_hist: BTreeMap<(TripPurpose, u16), u64>,
    catchment_holdings: BTreeMap<(u8, Holding), u64>,
    marks: BTreeSet<(HumanID, Mark)>,
}

/// One finished trip, as the router hook sees it.
pub struct Arrival {
    pub human: HumanID,
    pub mode: TripMode,
    pub purpose: TripPurpose,
    pub origin: Option<Vec2>,
    pub dest: Option<Vec2>,
    pub walk_speed: f32,
    pub holding: Holding,
}

impl TripObserver {
    /// Written at the choice, first plan of a trip; replans overwrite.
    pub fn record_plan(&mut self, human: HumanID, record: PlanRecord) {
        self.plans.insert(human, record);
    }

    pub fn plan(&self, human: HumanID) -> Option<&PlanRecord> {
        self.plans.get(&human)
    }

    /// Installed by G after every fork; replaces any earlier predicate and keeps the counts.
    pub fn install_catchment(&mut self, catchment: Catchment) {
        self.catchment = Some(catchment);
    }

    pub fn set_mark(&mut self, human: HumanID, mark: Mark, on: bool) {
        if on {
            self.marks.insert((human, mark));
        } else {
            self.marks.remove(&(human, mark));
        }
    }

    pub fn has_mark(&self, human: HumanID, mark: Mark) -> bool {
        self.marks.contains(&(human, mark))
    }

    pub fn mark_count(&self, mark: Mark) -> usize {
        self.marks.iter().filter(|(_, m)| *m == mark).count()
    }

    pub fn arrivals(&self) -> &BTreeMap<ArrivalBin, u64> {
        &self.arrivals
    }

    pub fn plan_bins(&self) -> &BTreeMap<PlanBin, u64> {
        &self.plan_bins
    }

    /// Straight trip distances by purpose, in `DISTANCE_BUCKET_M` buckets (the last is open).
    pub fn distance_hist(&self) -> &BTreeMap<(TripPurpose, u16), u64> {
        &self.distance_hist
    }

    /// Arrivals by what the router knew of the person's car at the end of the trip.
    pub fn holdings(&self) -> &BTreeMap<HoldingBin, u64> {
        &self.holdings
    }

    pub fn catchment_trips_by_holding(&self, mode: TripMode, holding: Holding) -> u64 {
        self.catchment_holdings
            .get(&(mode_index(mode), holding))
            .copied()
            .unwrap_or(0)
    }

    pub fn catchment_trips(&self, mode: TripMode, class: Option<TripClass>) -> u64 {
        self.catchment_trips
            .get(&(mode_index(mode), class))
            .copied()
            .unwrap_or(0)
    }

    /// O(1): bins the arrival by mode, purpose, class and distance, and by the plan-time
    /// favoured mode. Trips planned before a load have no record and are binned unclassified.
    pub fn observe_arrival(&mut self, arrival: Arrival) {
        let record = self.plans.remove(&arrival.human);
        let class = record.map(|r| r.class);
        let unit = record.map_or_else(|| x_prior(arrival.walk_speed), |r| r.x_prior_m);
        let distance = arrival
            .origin
            .zip(arrival.dest)
            .map(|(from, to)| (from, to, distance_bin(from.distance(to), unit)));
        *self
            .arrivals
            .entry(ArrivalBin {
                mode: mode_index(arrival.mode),
                purpose: arrival.purpose,
                class,
                distance: distance.map(|(_, _, bin)| bin),
            })
            .or_default() += 1;
        if let Some((from, to, _)) = distance {
            let bucket =
                (from.distance(to) / DISTANCE_BUCKET_M).min(f32::from(MAX_DISTANCE_BUCKET));
            *self
                .distance_hist
                .entry((arrival.purpose, bucket as u16))
                .or_default() += 1;
        }
        *self
            .holdings
            .entry(HoldingBin {
                holding: arrival.holding,
                mode: mode_index(arrival.mode),
                purpose: arrival.purpose,
                distance: distance.map(|(_, _, bin)| bin),
            })
            .or_default() += 1;
        if let (Some(record), Some((_, _, bin))) = (record, distance) {
            *self
                .plan_bins
                .entry(PlanBin {
                    favoured: record.favoured(),
                    low_overhead: record.o_plan <= 2 * PRIOR_TICKS,
                    mode: mode_index(arrival.mode),
                    distance: bin,
                })
                .or_default() += 1;
        }
        // Freight is not the line's passengers: the trucks of drivers are left out, as in
        // MS-E's car-trip count.
        let passenger = !matches!(
            arrival.purpose,
            TripPurpose::FreightOutbound | TripPurpose::FreightReturn
        );
        if let (true, Some(catchment), Some((from, to, _))) = (passenger, &self.catchment, distance)
        {
            if catchment.covers(from, to) {
                *self
                    .catchment_trips
                    .entry((mode_index(arrival.mode), class))
                    .or_default() += 1;
                *self
                    .catchment_holdings
                    .entry((mode_index(arrival.mode), arrival.holding))
                    .or_default() += 1;
            }
        }
    }
}

/// The arrival hook: called before `on_arrival` consumes the trip's clock. Feeds the overhead
/// sample, then the observer.
pub(crate) fn observe_trip_arrival(
    resources: &crate::utils::resources::Resources,
    human: HumanID,
    router: &Router,
    home: crate::map::BuildingID,
    walk_speed: f32,
    map: &Map,
) {
    use crate::map_dynamic::transit::elapsed_ticks;
    use crate::transportation::DrivewayTraffic;

    let Some(trip_start) = router.trip_start else {
        return;
    };
    let mode = router.trip_mode.mode();
    let purpose = router.trip_purpose;
    let now = elapsed_ticks(resources);
    let own_property_home = purpose == TripPurpose::Home
        && router.personal_car.is_some_and(|car| {
            resources
                .read::<DrivewayTraffic>()
                .properties
                .parked_at(car)
                == Some(home)
        });
    resources
        .write::<ModeCosts>()
        .observe_arrival(human, trip_start, mode, now, own_property_home);
    resources.write::<TripObserver>().observe_arrival(Arrival {
        human,
        mode,
        purpose,
        origin: router
            .trip_origin()
            .and_then(|origin| destination_pos(map, origin)),
        dest: router
            .target_dest
            .and_then(|dest| destination_pos(map, dest)),
        walk_speed,
        holding: match (router.personal_car, router.walk_only_pickup) {
            (None, _) => Holding::Carless,
            (Some(_), true) => Holding::OwnerWalkOnly,
            (Some(_), false) => Holding::Owner,
        },
    });
}
