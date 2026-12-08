//! MS-PLAN part K: the mode-choice cost kernel, the saved `ModeCosts` resource and the router
//! hooks that measure the parking overhead.

use super::TestCtx;
use crate::economy::{TripMode, TripPurpose};
use crate::map_dynamic::mode_choice::{
    self, car_ticks, choose, crossover_m, hire_anchor, mode_costs_update, race_key, tau,
    walk_ticks, x_prior, CityExtent, DestKind, ExtentSums, ModeCosts, TripCosts, TripObserver,
    CAR_FREEFLOW_PACE, DETOUR, PRIOR_TICKS,
};
use crate::map_dynamic::{Destination, Router};
use crate::world::HumanID;
use crate::{Simulation, SimulationDeser};
use common::saveload::{Bincode, Encoder};
use geom::{Vec2, Vec3};
use prototypes::{Tick, TICKS_PER_HOUR};
use slotmapd::HopSlotMap;

fn humans(n: usize) -> Vec<HumanID> {
    let mut map = HopSlotMap::<HumanID, ()>::with_key();
    (0..n).map(|_| map.insert(())).collect()
}

const WALK: f32 = 1.2;
const PINNED_RACE_KEY: u64 = 13_961_857_855;

/// A cell's raw EWMA after `n` samples of `sample` ticks, folded through the real path.
fn train(costs: &mut ModeCosts, human: HumanID, cell: (i16, i16), sample: u32, n: usize) {
    for i in 0..n {
        let start = Tick(1_000 + i as u64);
        costs.commit_car(human, start, Tick(10_000), 0, cell);
        costs.observe_arrival(
            human,
            start,
            TripMode::Car,
            Tick(10_000 + u64::from(sample)),
            false,
        );
        costs.fold_samples();
    }
}

fn at(x: f32) -> Vec2 {
    Vec2::new(x, 0.0)
}

fn costs_at(c: &ModeCosts, d: f32, v: f32) -> TripCosts {
    TripCosts {
        walk: Some(walk_ticks(d, v)),
        car: Some(car_ticks(c, 0.0, d * DETOUR, at(d), v)),
        transit: None,
    }
}

#[test]
fn ms_walk_short_car_long() {
    let c = ModeCosts::default();
    assert_eq!(choose(costs_at(&c, 50.0, WALK), 1000), Some(TripMode::Walk));
    assert_eq!(choose(costs_at(&c, 600.0, WALK), 1000), Some(TripMode::Car));

    let mut last = 0.0;
    for overhead in [PRIOR_TICKS, 9_000, 12_000, 18_000] {
        let x = crossover_m(overhead, WALK);
        assert!(
            x > last,
            "crossover must grow with the overhead: {x} after {last}"
        );
        last = x;
    }
    // The prior crossover is 199.75 m (MS-PLAN §2.1 says ≈ 202 m; its coefficients give this).
    let x = x_prior(WALK);
    assert!((199.0..200.5).contains(&x), "x_prior = {x}");
    // At a measured 240 s the crossover is ≈ 341 m.
    let measured = crossover_m(12_000, WALK);
    assert!(
        (335.0..346.0).contains(&measured),
        "crossover at 240 s = {measured}"
    );
    // The kernel's own costs flip at the crossover.
    assert_eq!(
        choose(costs_at(&c, x - 5.0, WALK), 1000),
        Some(TripMode::Walk)
    );
    assert_eq!(
        choose(costs_at(&c, x + 5.0, WALK), 1000),
        Some(TripMode::Car)
    );
}

#[test]
fn ms_choose_breaks_ties_walk_then_transit_then_car_and_reports_none() {
    let all = |walk, car, transit| TripCosts { walk, car, transit };
    assert_eq!(
        choose(all(Some(10), Some(10), Some(10)), 1000),
        Some(TripMode::Walk)
    );
    assert_eq!(
        choose(all(None, Some(10), Some(10)), 1000),
        Some(TripMode::Transit)
    );
    assert_eq!(choose(all(None, Some(10), None), 1000), Some(TripMode::Car));
    assert_eq!(choose(all(None, None, None), 1000), None);
    // Taste scales the car only.
    assert_eq!(
        choose(all(Some(100), Some(95), None), 1125),
        Some(TripMode::Walk)
    );
    assert_eq!(
        choose(all(Some(100), Some(95), None), 875),
        Some(TripMode::Car)
    );
}

#[test]
fn ms_taste_pure_of_saved_fields() {
    let ids = humans(300);
    let tastes: Vec<u32> = ids
        .iter()
        .map(|&id| mode_choice::taste(id, Tick(77)))
        .collect();
    assert_eq!(
        tastes,
        ids.iter()
            .map(|&id| mode_choice::taste(id, Tick(77)))
            .collect::<Vec<_>>()
    );
    assert!(tastes.iter().all(|t| (875..=1125).contains(t)));
    assert!(tastes.iter().min().unwrap() < &900 && tastes.iter().max().unwrap() > &1100);
    // The trip start is part of the key.
    assert!(ids
        .iter()
        .any(|&id| mode_choice::taste(id, Tick(77)) != mode_choice::taste(id, Tick(78))));
}

#[test]
fn ms_sample_clock_starts_at_commitment() {
    let id = humans(1)[0];
    let mut c = ModeCosts::default();
    // The trip started at tick 10, but its Car plan was committed at 1 000 (the property
    // budget deferred it until then). Free flow is 100 ticks, the arrival is at 1 500.
    c.commit_car(id, Tick(10), Tick(1_000), 100, (3, 4));
    c.observe_arrival(id, Tick(10), TripMode::Car, Tick(1_500), false);
    assert_eq!(c.samples, [(id, (3, 4), 400)]);
    c.fold_samples();
    assert!(c.samples.is_empty());
    assert_eq!(
        c.overhead[&(3, 4)].raw(),
        Some(PRIOR_TICKS - (PRIOR_TICKS - 400) / 16)
    );
}

#[test]
fn ms_pending_is_insert_if_absent_and_consumed_on_any_arrival() {
    let id = humans(1)[0];
    let mut c = ModeCosts::default();
    c.commit_car(id, Tick(5), Tick(100), 0, (0, 0));
    // A replan of the same trip keeps the original commitment.
    c.commit_car(id, Tick(5), Tick(900), 0, (9, 9));
    assert_eq!(c.pending[&id].committed, 100);
    assert_eq!(c.pending[&id].cell, (0, 0));
    for mode in [TripMode::Walk, TripMode::Transit] {
        c.observe_arrival(id, Tick(5), mode, Tick(2_000), false);
        assert!(
            c.pending.is_empty() && c.samples.is_empty(),
            "{mode:?} left state"
        );
        c.commit_car(id, Tick(5), Tick(100), 0, (0, 0));
    }
    // An entry of an older trip is dropped without a sample.
    c.observe_arrival(id, Tick(6), TripMode::Car, Tick(2_000), false);
    assert!(c.pending.is_empty() && c.samples.is_empty());
    // A new trip overwrites a stale entry.
    c.commit_car(id, Tick(5), Tick(100), 0, (0, 0));
    c.commit_car(id, Tick(8), Tick(300), 0, (1, 1));
    assert_eq!(
        (c.pending[&id].trip_start, c.pending[&id].committed),
        (8, 300)
    );
}

#[test]
fn ms_park_fail_penalises_destination_cell() {
    let id = humans(1)[0];
    let mut c = ModeCosts::default();
    let mut router = Router::new(None);
    router.trip_start = Some(Tick(5));
    let plan = |c: &mut ModeCosts, router: &Router, mode, fell_back| {
        mode_choice::on_plan(
            c,
            id,
            router,
            mode,
            true,
            fell_back,
            Tick(100),
            at(0.0),
            Some(at(0.0)),
            false,
            at(1_000.0),
            WALK,
        );
    };
    plan(&mut c, &router, TripMode::Car, false);
    let cell = mode_choice::cell_of(at(1_000.0), 256.0);
    assert_eq!(c.pending[&id].cell, cell);
    assert_eq!(c.pending[&id].committed, 100);
    // A Walk relabel that is not a fallback charges nothing and keeps the timing.
    let before = c.clone();
    plan(&mut c, &router, TripMode::Walk, false);
    assert_eq!(c, before);
    // The same trip then falls back to walking: the destination cell pays the ceiling.
    plan(&mut c, &router, TripMode::Walk, true);
    assert!(c.pending.is_empty());
    c.fold_samples();
    let ceiling = 4 * PRIOR_TICKS + TICKS_PER_HOUR as u32;
    assert_eq!(
        c.overhead[&cell].raw(),
        Some(PRIOR_TICKS + (ceiling - PRIOR_TICKS) / 16)
    );
    assert_eq!(c.global.n, 0, "a penalty must not feed the city-wide level");
    // A walk with nothing pending changes nothing.
    let before = c.clone();
    plan(&mut c, &router, TripMode::Walk, true);
    assert_eq!(c, before);
}

#[test]
fn ms_overhead_relaxes_without_samples() {
    let ids = humans(2);
    let mut c = ModeCosts::default();
    let (hot, calm) = ((1, 1), (2, 2));
    train(&mut c, ids[0], hot, 30_000, 12);
    train(&mut c, ids[1], calm, 6_000, 40);
    let hot_before = c.overhead[&hot].ticks;
    let global_before = c.global.ticks;
    let hourly = |c: &mut ModeCosts, hour| {
        c.apply_hourly(
            hour,
            Tick(hour * TICKS_PER_HOUR),
            Default::default(),
            |_| true,
        );
    };
    hourly(&mut c, 1);
    // That hour had samples, so nothing relaxed yet.
    assert_eq!(c.overhead[&hot].ticks, hot_before);
    hourly(&mut c, 2);
    assert!(
        c.overhead[&hot].ticks < hot_before,
        "an untouched cell relaxes towards the level"
    );
    assert!(
        c.global.ticks < global_before,
        "an untouched level relaxes towards the prior"
    );
    for hour in 3..400 {
        hourly(&mut c, hour);
    }
    assert!(
        c.overhead.is_empty(),
        "cells at the level are dropped: {:?}",
        c.overhead
    );
    assert!(c.global.ticks.abs_diff(PRIOR_TICKS) <= PRIOR_TICKS / 50);
}

#[test]
fn ms_overhead_floored_at_prior_for_choice() {
    let id = humans(1)[0];
    let mut c = ModeCosts::default();
    let cell = mode_choice::cell_of(at(500.0), 256.0);
    train(&mut c, id, cell, 0, 120);
    let raw = c.overhead[&cell].raw().unwrap();
    assert!(
        raw < PRIOR_TICKS / 20,
        "the raw EWMA keeps the low value: {raw}"
    );
    assert_eq!(c.overhead(at(500.0)), PRIOR_TICKS);
    // A saturated cell is read in full, up to four times the level.
    let hot = mode_choice::cell_of(at(5_000.0), 256.0);
    train(&mut c, id, hot, 20_000, 60);
    let read = c.overhead(at(5_000.0));
    assert!(read > PRIOR_TICKS && read <= 4 * c.global.ticks.max(PRIOR_TICKS));
}

#[test]
fn ms_own_driveway_home_arrival_not_sampled() {
    let id = humans(1)[0];
    let cell = (7, 7);
    let mut c = ModeCosts::default();
    c.commit_car(id, Tick(1), Tick(100), 0, cell);
    c.observe_arrival(id, Tick(1), TripMode::Car, Tick(5_000), true);
    c.fold_samples();
    assert!(c.pending.is_empty(), "the entry is consumed");
    assert!(
        c.overhead.is_empty() && c.global.n == 0,
        "neither cell nor level moved"
    );
    // A curb arrival at home competes with visitors and is sampled.
    c.commit_car(id, Tick(2), Tick(100), 0, cell);
    c.observe_arrival(id, Tick(2), TripMode::Car, Tick(5_000), false);
    c.fold_samples();
    assert_eq!((c.overhead[&cell].n, c.global.n), (1, 1));
}

#[test]
fn ms_short_trip_walks_at_lowest_taste_zero_access() {
    let id = humans(1)[0];
    for speed in [1.2, 0.8] {
        let mut c = ModeCosts::default();
        let d = 0.5 * x_prior(speed);
        let cell = mode_choice::cell_of(at(d), 256.0);
        train(&mut c, id, cell, 0, 150);
        assert!(c.overhead[&cell].raw().unwrap() < 100);
        let costs = TripCosts {
            walk: Some(walk_ticks(d, speed)),
            car: Some(car_ticks(&c, 0.0, d * DETOUR, at(d), speed)),
            transit: None,
        };
        assert_eq!(choose(costs, 875), Some(TripMode::Walk), "v = {speed}");
    }
    // The slow walker's crossover is its own: 140 m, not the city constant's 200 m.
    assert!(x_prior(0.8) < x_prior(1.2) - 50.0);
}

#[test]
fn ms_extent_integer_sums_order_independent() {
    let doors = [
        at(0.4),
        Vec2::new(100.0, 100.0),
        Vec2::new(-30.6, 250.2),
        Vec2::new(900.0, -70.0),
    ];
    let sum = |order: &[usize]| {
        let mut sums = ExtentSums::default();
        order.iter().for_each(|&i| sums.add(doors[i]));
        sums
    };
    let forward = sum(&[0, 1, 2, 3]);
    assert_eq!(forward, sum(&[3, 1, 0, 2]));
    assert_eq!(forward.extent(5), sum(&[2, 3, 1, 0]).extent(5));
    // Four doors on a circle round the origin.
    let mut ring = ExtentSums::default();
    for door in [
        at(100.0),
        at(-100.0),
        Vec2::new(0.0, 100.0),
        Vec2::new(0.0, -100.0),
    ] {
        ring.add(door);
    }
    let extent = ring.extent(3);
    assert_eq!(
        (extent.centroid, extent.r_rms_m, extent.at_hour),
        (Vec2::ZERO, 100.0, Some(3))
    );
    // An empty city still records the hour, so it is not rescanned every tick.
    assert_eq!(
        ExtentSums::default().extent(9),
        CityExtent {
            centroid: Vec2::ZERO,
            r_rms_m: 0.0,
            at_hour: Some(9)
        }
    );
}

#[test]
fn ms_extent_computed_once_when_unset() {
    let mut ctx = TestCtx::new();
    assert_eq!(ctx.g.read::<ModeCosts>().extent.at_hour, None);
    mode_costs_update(&mut ctx.g);
    let first = ctx.g.read::<ModeCosts>().extent;
    assert!(first.at_hour.is_some(), "an empty city stores the hour too");
    assert_eq!(first.r_rms_m, 0.0);

    ctx.build_roads(&[Vec3::new(100.0, 100.0, 0.0), Vec3::new(900.0, 100.0, 0.0)]);
    ctx.build_house_near(Vec2::new(200.0, 100.0));
    ctx.build_house_near(Vec2::new(800.0, 100.0));
    mode_costs_update(&mut ctx.g);
    assert_eq!(
        ctx.g.read::<ModeCosts>().extent,
        first,
        "the same hour is not rescanned"
    );
    assert!(!ctx.g.read::<ModeCosts>().due(first.at_hour.unwrap()));
    assert!(ctx.g.read::<ModeCosts>().due(first.at_hour.unwrap() + 1));

    ctx.g.write::<ModeCosts>().extent.at_hour = None;
    mode_costs_update(&mut ctx.g);
    let costs = ctx.g.read::<ModeCosts>();
    assert!(costs.extent.r_rms_m > 100.0, "{:?}", costs.extent);
    assert_eq!(costs.residential_cells.len(), 2);
}

#[test]
fn ms_tables_monotone_and_platform_free() {
    // e^x against libm, and monotone.
    let mut last = 0;
    for step in 0..=640 {
        let x = step as f32 / 40.0;
        let got = mode_choice::exp_q16(x);
        assert!(got >= last);
        last = got;
        let want = f64::from(x).exp() * 65536.0;
        assert!(
            (got as f64 - want).abs() / want < 0.01,
            "exp({x}) = {got}, want {want}"
        );
    }
    assert_eq!(mode_choice::exp_q16(0.0), 65536);
    assert_eq!(mode_choice::exp_q16(1.0), 178145);
    assert_eq!(mode_choice::exp_q16(40.0), mode_choice::exp_q16(16.0));
    // -ln(v / 2^32) against libm, and monotone decreasing in v.
    let mut previous = u32::MAX;
    for shift in 0..32 {
        let v = 1u64 << shift;
        let got = mode_choice::neglog_q16(v);
        assert!(got <= previous);
        previous = got;
        let want = -(v as f64 / 4_294_967_296.0).ln() * 65536.0;
        assert!(
            (f64::from(got) - want).abs() < 70.0,
            "neglog(2^{shift}) = {got}, want {want}"
        );
    }
    assert_eq!(mode_choice::neglog_q16(1 << 32), 0);
    assert_eq!(mode_choice::neglog_q16(1 << 31), 45426);
    for v in [3u64, 1_000_003, 0x7fff_ffff, 0xffff_ff00] {
        let want = -(v as f64 / 4_294_967_296.0).ln() * 65536.0;
        assert!(
            (f64::from(mode_choice::neglog_q16(v)) - want).abs() < 70.0,
            "v = {v}"
        );
    }
    // Unit vectors lie on the circle.
    for index in 0..64 {
        let (c, s) = mode_choice::UNIT_VECTORS_Q14[index];
        let norm = f64::from(c).powi(2) + f64::from(s).powi(2);
        assert!(
            (norm / 16384f64.powi(2) - 1.0).abs() < 1e-3,
            "index {index}"
        );
    }
    // The integer output is pinned: a change here changes every saved choice.
    assert_eq!(race_key(1, 2, 100.0, 300.0), PINNED_RACE_KEY);
    assert_eq!(race_key(0, 0, 0.0, 300.0), race_key(0, 0, 0.0, 300.0));
}

#[test]
fn ms_race_key_frequencies_match_weights() {
    // Three stores at 0, 300 and 600 m with τ = 300 m: weights 1 : e⁻¹ : e⁻².
    let (a, b, c) = (1.0, (-1.0f64).exp(), (-2.0f64).exp());
    let total = a + b + c;
    let mut firsts = [0u32; 3];
    let n = 30_000u64;
    for seed in 0..n {
        let first = (0..3)
            .min_by_key(|&i| race_key(seed, i as u64, [0.0, 300.0, 600.0][i], 300.0))
            .unwrap();
        firsts[first] += 1;
    }
    for (i, weight) in [a, b, c].into_iter().enumerate() {
        let got = f64::from(firsts[i]) / n as f64;
        let want = weight / total;
        assert!((got - want).abs() < 0.02, "store {i}: {got} against {want}");
    }
    // The same seed picks the same order.
    assert_eq!(race_key(9, 3, 120.0, 300.0), race_key(9, 3, 120.0, 300.0));
}

#[test]
fn ms_hire_anchor_stays_within_three_tau_and_in_built_area() {
    let mut c = ModeCosts::default();
    let job = at(1_000.0);
    // No residential cell: the anchor is the job door.
    assert_eq!(hire_anchor(&c, job, 300.0, 1), job);
    for x in -20..20 {
        for y in -20..20 {
            c.residential_cells.insert((x, y));
        }
    }
    let mut moved = 0;
    for seed in 0..500 {
        let anchor = hire_anchor(&c, job, 300.0, seed);
        assert!(anchor.distance(job) <= 900.5, "{anchor:?}");
        moved += u32::from(anchor != job);
    }
    assert!(moved > 450);
}

#[test]
fn ms_tau_is_a_share_of_the_extent_with_floors_and_caps() {
    let extent = |r| CityExtent {
        centroid: Vec2::ZERO,
        r_rms_m: r,
        at_hour: Some(0),
    };
    assert_eq!(tau(&extent(0.0), DestKind::Shop), 120.0);
    assert_eq!(tau(&extent(1_000.0), DestKind::Shop), 300.0);
    assert_eq!(tau(&extent(100_000.0), DestKind::Shop), 3_000.0);
    assert_eq!(tau(&extent(5_000.0), DestKind::Park), 300.0);
    assert_eq!(tau(&extent(100.0), DestKind::Park), 120.0);
}

#[test]
fn ms_fold_order_independent_of_arrival_order() {
    let ids = humans(6);
    let batch: Vec<_> = ids
        .iter()
        .enumerate()
        .map(|(i, &id)| (id, (i as i16 % 2, 0), 3_000 + 1_700 * i as u32))
        .collect();
    let fold = |order: &[usize]| {
        let mut c = ModeCosts::default();
        c.samples = order.iter().map(|&i| batch[i]).collect();
        c.penalties = order
            .iter()
            .map(|&i| (batch[i].0, (5, i as i16 % 3)))
            .collect();
        c.fold_samples();
        c
    };
    let a = fold(&[0, 1, 2, 3, 4, 5]);
    assert_eq!(a, fold(&[5, 3, 1, 4, 0, 2]));
    assert_eq!(a, fold(&[2, 4, 0, 5, 1, 3]));
    assert!(a.samples.is_empty() && a.penalties.is_empty());
    assert_eq!(a.global.n, 6);
}

#[test]
fn w_commute_seconds_unchanged() {
    use crate::souls::desire::commute_seconds;
    assert_eq!(CAR_FREEFLOW_PACE, 6.0);
    // distance 600 m × 1.3 detour.
    assert_eq!(
        commute_seconds(at(0.0), at(600.0), true, 1.2),
        600.0 * 1.3 / 6.0 + 60.0 / 1.2
    );
    assert_eq!(
        commute_seconds(at(0.0), at(600.0), false, 1.2),
        600.0 * 1.3 / 1.2
    );
}

#[test]
fn ms_mode_costs_round_trip_hash_equal() {
    let ctx = TestCtx::new();
    let ids = humans(3);
    {
        let mut c = ctx.g.write::<ModeCosts>();
        train(&mut c, ids[0], (1, 2), 9_000, 11);
        train(&mut c, ids[1], (-3, 4), 2_000, 3);
        c.commit_car(ids[2], Tick(44), Tick(55), 66, (7, -8));
        c.extent = CityExtent {
            centroid: Vec2::new(3.0, 4.0),
            r_rms_m: 812.5,
            at_hour: Some(3),
        };
        c.driving_population = 17;
        c.residential_cells.insert((1, 1));
        c.global_touched = true;
        c.reconcile_actions_hour = (3, 9);
    }
    let encoded = Bincode::encode(&ctx.g).unwrap();
    let loaded: Simulation = Bincode::decode(&encoded).unwrap();
    assert_eq!(*ctx.g.read::<ModeCosts>(), *loaded.read::<ModeCosts>());
    assert_eq!(ctx.g.hashes()["mode_costs"], loaded.hashes()["mode_costs"]);
    assert_eq!(ctx.g.hashes(), loaded.hashes());
}

#[test]
fn ms_old_save_without_mode_costs_loads_default() {
    let ctx = TestCtx::new();
    ctx.g.write::<ModeCosts>().driving_population = 5;
    let mut snapshot: SimulationDeser = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
    assert!(
        snapshot.res.remove("mode_costs").is_some(),
        "the section is written"
    );
    let loaded = snapshot.into_sim().unwrap();
    assert_eq!(*loaded.read::<ModeCosts>(), ModeCosts::default());
    let _ = loaded.read::<TripObserver>();
}

#[test]
fn ms_trip_observer_bins_arrivals_by_distance_in_own_x_prior_units() {
    let id = humans(1)[0];
    let mut observer = TripObserver::default();
    let arrival = |mode, to: f32| mode_choice::Arrival {
        human: id,
        mode,
        purpose: TripPurpose::Shopping,
        origin: Some(at(0.0)),
        dest: Some(at(to)),
        walk_speed: 0.8,
        holding: mode_choice::Holding::Owner,
    };
    // A slow walker's unit is 140 m: 60 m is below half of it, 100 m is not.
    observer.observe_arrival(arrival(TripMode::Walk, 60.0));
    observer.observe_arrival(arrival(TripMode::Walk, 100.0));
    let bins: Vec<_> = observer.arrivals().keys().map(|bin| bin.distance).collect();
    assert_eq!(bins, [Some(0), Some(1)]);
    observer.install_catchment(mode_choice::Catchment::new(
        [at(0.0), at(900.0)],
        600.0,
        280.0,
    ));
    observer.observe_arrival(arrival(TripMode::Transit, 900.0));
    observer.observe_arrival(arrival(TripMode::Transit, 100.0));
    assert_eq!(observer.catchment_trips(TripMode::Transit, None), 1);
}

/// The routed car trip of a resident from one house to another, with the router hooks live.
struct CarTrip {
    ctx: TestCtx,
    human: HumanID,
    home: crate::map::BuildingID,
}

impl CarTrip {
    fn new() -> Self {
        use crate::souls::human::{spawn_human, HumanDecisionKind};
        use crate::transportation::{spawn_parked_vehicle, VehicleKind};
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[Vec3::new(100.0, 100.0, 0.0), Vec3::new(900.0, 100.0, 0.0)]);
        let home = ctx.build_house_near(Vec2::new(200.0, 100.0));
        let destination = ctx.build_house_near(Vec2::new(800.0, 100.0));
        let human = spawn_human(&mut ctx.g, home).unwrap();
        let door = ctx.g.map().get(home).unwrap().door_pos;
        let car = spawn_parked_vehicle(&mut ctx.g, VehicleKind::Car, door).unwrap();
        let person = &mut ctx.g.world.humans[human];
        person.router = Router::new(Some(car));
        person.pedestrian.walking_speed = WALK;
        person.router.go_to(Destination::Building(destination));
        person.decision.kind = HumanDecisionKind::GoTo(Destination::Building(destination));
        Self { ctx, human, home }
    }

    fn pending(&self) -> bool {
        self.ctx
            .g
            .read::<ModeCosts>()
            .pending
            .contains_key(&self.human)
    }
}

#[test]
fn ms_overhead_sample_identical_after_save_mid_car_trip() {
    let mut live = CarTrip::new();
    let mut committed = false;
    for _ in 0..6_000 {
        live.ctx.tick_fast();
        if live.pending() {
            committed = true;
            break;
        }
    }
    assert!(committed, "the Car plan was never committed");
    let mut resumed: Simulation = Bincode::decode(&Bincode::encode(&live.ctx.g).unwrap()).unwrap();
    assert_eq!(live.ctx.g.hashes(), resumed.hashes());
    assert_eq!(
        live.ctx.g.read::<ModeCosts>().pending,
        resumed.read::<ModeCosts>().pending
    );

    let mut schedule = Simulation::schedule();
    let mut sampled = false;
    for tick in 0..12_000 {
        live.ctx.tick_fast();
        resumed.tick(&mut schedule, []);
        assert_eq!(
            live.ctx.g.hashes(),
            resumed.hashes(),
            "diverged {tick} ticks after the save"
        );
        if !live.pending() {
            sampled = true;
            break;
        }
    }
    assert!(sampled, "the trip never arrived");
    let (a, b) = (live.ctx.g.read::<ModeCosts>(), resumed.read::<ModeCosts>());
    assert_eq!(*a, *b);
    assert_eq!(
        a.global.n, 1,
        "the live and the loaded run both took the sample"
    );
}

/// The overhead sample a single finished trip left in the level, in ticks (one sample from the
/// prior moves the level by a sixteenth of the difference).
fn first_sample(costs: &ModeCosts) -> i64 {
    assert_eq!(costs.global.n, 1, "exactly one sample expected");
    i64::from(PRIOR_TICKS) + 16 * (i64::from(costs.global.ticks) - i64::from(PRIOR_TICKS))
}

#[test]
fn ms_uncongested_curb_trip_sample_is_near_zero() {
    let mut trip = CarTrip::new();
    let mut committed = false;
    let mut sampled = false;
    for _ in 0..20_000 {
        trip.ctx.tick_fast();
        committed |= trip.pending();
        if committed && !trip.pending() {
            sampled = true;
            break;
        }
    }
    assert!(sampled, "the trip never arrived");
    let sample = first_sample(&trip.ctx.g.read::<ModeCosts>());
    // The curb-to-door walk is in the free-flow part: it is not overhead (counted twice it
    // added ≈ 50 s, 3 728 ticks in all). What is left is unparking and parking, a quarter of
    // the prior at most.
    assert!(
        sample.abs() < i64::from(PRIOR_TICKS / 4),
        "an uncongested trip measured {sample} ticks of overhead"
    );
}

#[test]
fn ms_a_driver_with_another_truck_is_still_timed() {
    use crate::souls::desire::{Work, WorkKind};
    use crate::transportation::{spawn_parked_vehicle, VehicleKind};
    let mut trip = CarTrip::new();
    let door = trip.ctx.g.map().get(trip.home).unwrap().door_pos;
    let truck = spawn_parked_vehicle(&mut trip.ctx.g, VehicleKind::Truck, door).unwrap();
    trip.ctx.g.world.humans[trip.human].work = Some(Work::new(
        trip.home,
        WorkKind::Driver {
            deliver_order: None,
            truck,
            load: None,
        },
        0.0,
    ));
    let timed = (0..6_000).any(|_| {
        trip.ctx.tick_fast();
        trip.pending()
    });
    assert!(timed, "a driver in their own car was excluded");
}

#[test]
fn ms_a_truck_driver_in_the_truck_is_not_timed() {
    use crate::souls::desire::{Work, WorkKind};
    let mut trip = CarTrip::new();
    let car = trip.ctx.g.world.humans[trip.human]
        .router
        .personal_car
        .unwrap();
    trip.ctx.g.world.humans[trip.human].work = Some(Work::new(
        trip.home,
        WorkKind::Driver {
            deliver_order: None,
            truck: car,
            load: None,
        },
        0.0,
    ));
    let timed = (0..3_000).any(|_| {
        trip.ctx.tick_fast();
        trip.pending()
    });
    assert!(!timed, "the truck is not a personal car");
}

#[test]
fn ms_chunked_scan_resumes_after_save_mid_hour() {
    use crate::map_dynamic::mode_choice::ExtentSums;
    const HOUSES: usize = 16;
    let mut live = TestCtx::new();
    live.build_roads(&[Vec3::new(100.0, 100.0, 0.0), Vec3::new(1_500.0, 100.0, 0.0)]);
    for i in 0..HOUSES {
        live.build_house_near(Vec2::new(150.0 + 80.0 * i as f32, 100.0));
    }
    let remaining = |ctx: &TestCtx| ctx.g.read::<ModeCosts>().scan.todo.len();
    let buildings = live.g.map().buildings().len();
    assert!(buildings >= HOUSES);
    let per_tick = buildings.div_ceil((TICKS_PER_HOUR / 2) as usize);

    // The first tick scans everything (nothing was measured yet) and starts the next hour's scan.
    live.tick_fast();
    assert_eq!(live.g.read::<ModeCosts>().extent.at_hour, Some(0));
    assert!(live.g.read::<ModeCosts>().residential_cells.len() > 1);
    assert_eq!(remaining(&live), buildings);

    // A few ticks into the hour the scan is part-way and takes a bounded share per tick.
    for _ in 0..5 {
        let before = remaining(&live);
        live.tick_fast();
        assert!(
            before - remaining(&live) <= per_tick,
            "more than {per_tick} per tick"
        );
    }
    assert!(
        remaining(&live) > 0 && remaining(&live) < buildings,
        "the save must fall inside the scan"
    );
    assert!(live.g.read::<ModeCosts>().scan.sums.n > 0);

    let mut resumed: Simulation = Bincode::decode(&Bincode::encode(&live.g).unwrap()).unwrap();
    assert_eq!(*live.g.read::<ModeCosts>(), *resumed.read::<ModeCosts>());
    assert_eq!(live.g.hashes(), resumed.hashes());
    let mut schedule = Simulation::schedule();
    for tick in 0..=TICKS_PER_HOUR {
        live.tick_fast();
        resumed.tick(&mut schedule, []);
        assert_eq!(
            live.g.hashes(),
            resumed.hashes(),
            "diverged {tick} ticks after the save"
        );
    }
    assert_eq!(*live.g.read::<ModeCosts>(), *resumed.read::<ModeCosts>());

    // The hour boundary published exactly what a one-shot scan of the city gives.
    let mut expected = ExtentSums::default();
    for building in live.g.map().buildings().values() {
        if building.kind == crate::map::BuildingKind::House {
            expected.add(building.door_pos.xy());
        }
    }
    let costs = live.g.read::<ModeCosts>();
    assert_eq!(costs.extent, expected.extent(1));
    assert_eq!(costs.driving_population, 0);
}
