//! A save taken while passenger route searches are deferred resumes exactly
//! like the uninterrupted run.

use common::saveload::{Bincode, Encoder};
use geom::{Transform, Vec2, Vec3};

use super::TestCtx;
use crate::map::{BuildingID, LaneKind};
use crate::map_dynamic::transit::{self, JourneyStats};
use crate::map_dynamic::{
    BuildingInfos, BusRun, Destination, LineID, Router, Transit, PASSENGER_WORK_OVERRIDE,
};
use crate::souls::human::{spawn_human, HumanDecisionKind};
use crate::transportation::{spawn_driving_vehicle, Location, VehicleKind};
use crate::world_command::WorldCommand;
use crate::{HumanID, Simulation};

/// A counter-clockwise loop with two stops on each side and a bus on each half,
/// and a house on two opposite sides.
fn eight_stop_loop() -> (TestCtx, LineID, BuildingID, BuildingID) {
    let mut ctx = TestCtx::new();
    let corners = [
        Vec3::new(100.0, 100.0, 0.0),
        Vec3::new(500.0, 100.0, 0.0),
        Vec3::new(500.0, 500.0, 0.0),
        Vec3::new(100.0, 500.0, 0.0),
        Vec3::new(100.0, 100.0, 0.0),
    ];
    ctx.build_roads(&corners);
    let home = ctx.build_house_near(Vec2::new(300.0, 100.0));
    let destination = ctx.build_house_near(Vec2::new(300.0, 500.0));
    let add_stops = {
        let map = ctx.g.map();
        let mut commands = Vec::new();
        for side in corners.windows(2) {
            let (from, to) = (side[0].xy(), side[1].xy());
            let heading = (to - from).normalize();
            let lane = map
                .lanes()
                .values()
                .filter(|lane| lane.kind == LaneKind::Driving)
                .find(|lane| {
                    lane.points.middle().xy().is_close((from + to) * 0.5, 30.0)
                        && lane.points.point_dir_along(1.0).1.xy().dot(heading) > 0.9
                })
                .unwrap();
            for fraction in [0.3, 0.7] {
                let (pos, dir) = lane.points.point_dir_along(lane.points.length() * fraction);
                commands.push(WorldCommand::TransitAddStop { pos, dir: dir.xy() });
            }
        }
        commands
    };
    ctx.apply(&add_stops);
    let stops: Vec<_> = ctx.g.read::<Transit>().stops.keys().collect();
    assert_eq!(stops.len(), 8);
    ctx.apply(&[WorldCommand::TransitCreateLine {
        stops: stops.clone(),
    }]);
    let line = ctx.g.read::<Transit>().lines.keys().next().unwrap();
    for index in [0, 4] {
        let stop = ctx.g.read::<Transit>().stops[stops[index]].clone();
        let bus = spawn_driving_vehicle(
            &mut ctx.g,
            VehicleKind::Bus,
            Transform {
                pos: stop.berth,
                dir: stop.dir.z0(),
            },
        )
        .unwrap();
        let now = transit::elapsed_ticks(ctx.g.world_res().1);
        let mut transit = ctx.g.write::<Transit>();
        transit.lines[line].target_vehicles += 1;
        transit.runs.insert(
            bus,
            BusRun {
                line,
                next_stop_idx: index,
                dwell_until: None,
                leg_started: now,
                failures: 0,
            },
        );
    }
    (ctx, line, home, destination)
}

/// A new resident who has not yet set out.
fn resident(ctx: &mut TestCtx, home: BuildingID) -> HumanID {
    let rider = spawn_human(&mut ctx.g, home).unwrap();
    let human = &mut ctx.g.world.humans[rider];
    human.pedestrian.walking_speed = 1.25;
    human.router = Router::new(None);
    ctx.g.write::<BuildingInfos>();
    rider
}

fn set_out(ctx: &mut TestCtx, rider: HumanID, destination: BuildingID) {
    let human = &mut ctx.g.world.humans[rider];
    human.router.go_to(Destination::Building(destination));
    human.decision.kind = HumanDecisionKind::GoTo(Destination::Building(destination));
}

fn loop_with_eight_stops() -> (TestCtx, LineID, HumanID) {
    let (mut ctx, line, home, destination) = eight_stop_loop();
    let rider = resident(&mut ctx, home);
    set_out(&mut ctx, rider, destination);
    (ctx, line, rider)
}

fn assert_same_trajectory(live: &mut Simulation, resumed: &mut Simulation, ticks: usize) {
    let (mut live_schedule, mut resumed_schedule) =
        (Simulation::schedule(), Simulation::schedule());
    assert_eq!(live.hashes(), resumed.hashes());
    for tick in 0..ticks {
        live.tick(&mut live_schedule, []);
        resumed.tick(&mut resumed_schedule, []);
        let (live_hashes, resumed_hashes) = (live.hashes(), resumed.hashes());
        let differing: Vec<_> = live_hashes
            .iter()
            .filter(|(name, hash)| resumed_hashes.get(*name) != Some(hash))
            .map(|(name, _)| name.as_str())
            .collect();
        assert!(
            differing.is_empty(),
            "{differing:?} diverged {tick} ticks after resume"
        );
    }
}

#[test]
fn p8_resume_saved_passenger_search_like_the_uninterrupted_run() {
    PASSENGER_WORK_OVERRIDE.with(|work| work.set(Some(4)));
    let (mut ctx, _, rider) = loop_with_eight_stops();
    let mut deferred_at = None;
    for tick in 0..2_000 {
        ctx.tick_fast();
        if ctx.g.read::<JourneyStats>().pending_with_work() > 0 {
            deferred_at = Some(tick);
            break;
        }
    }
    assert!(
        deferred_at.is_some(),
        "no passenger search was ever deferred"
    );
    let mut resumed: Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
    assert_eq!(resumed.read::<JourneyStats>().pending_with_work(), 1);
    assert_same_trajectory(&mut ctx.g, &mut resumed, 600);
    assert!(ctx.g.get(rider).unwrap().router.cur_step().is_some());
    PASSENGER_WORK_OVERRIDE.with(|work| work.set(None));
}

#[test]
fn p8_resume_pending_trip_times_out_into_a_plain_route() {
    struct NoWork;
    impl Drop for NoWork {
        fn drop(&mut self) {
            PASSENGER_WORK_OVERRIDE.with(|work| work.set(None));
        }
    }
    // No work is ever granted, so the search can only end at its deadline.
    PASSENGER_WORK_OVERRIDE.with(|work| work.set(Some(0)));
    let _reset = NoWork;
    let (mut ctx, _, rider) = loop_with_eight_stops();
    for _ in 0..200 {
        ctx.tick_fast();
        if ctx.g.read::<JourneyStats>().pending_searches() > 0 {
            break;
        }
    }
    assert_eq!(ctx.g.read::<JourneyStats>().pending_searches(), 1);
    assert!(ctx.g.get(rider).unwrap().router.cur_step().is_none());
    for _ in 0..transit::PENDING_DEADLINE_TICKS + 100 {
        ctx.tick_fast();
        let now = transit::elapsed_ticks(ctx.g.world_res().1);
        let age = ctx.g.read::<JourneyStats>().oldest_pending_age(now);
        assert!(
            age <= transit::PENDING_DEADLINE_TICKS,
            "a search stayed pending for {age} ticks"
        );
    }
    assert_eq!(ctx.g.read::<JourneyStats>().pending_searches(), 0);
    assert!(
        ctx.g.get(rider).unwrap().router.cur_step().is_some(),
        "the trip was left waiting for transit past its deadline"
    );
}

#[test]
fn p8_resume_a_budget_for_one_search_serves_the_oldest_whatever_its_entity_order() {
    struct NoWork;
    impl Drop for NoWork {
        fn drop(&mut self) {
            PASSENGER_WORK_OVERRIDE.with(|work| work.set(None));
        }
    }
    PASSENGER_WORK_OVERRIDE.with(|work| work.set(Some(0)));
    let _reset = NoWork;
    let (mut ctx, _, home, destination) = eight_stop_loop();
    // The entity traversal reaches `first` before `second`, but `second` set out earlier.
    let first = resident(&mut ctx, home);
    let second = resident(&mut ctx, home);
    let wait_for_pending = |ctx: &mut TestCtx, count: usize| {
        for _ in 0..200 {
            ctx.tick_fast();
            if ctx.g.read::<JourneyStats>().pending_searches() == count {
                return;
            }
        }
        panic!("{count} searches never became pending");
    };
    set_out(&mut ctx, second, destination);
    wait_for_pending(&mut ctx, 1);
    for _ in 0..20 {
        ctx.tick_fast();
    }
    set_out(&mut ctx, first, destination);
    wait_for_pending(&mut ctx, 2);

    // Two units leave one for the waiting trips: enough for a single search to advance.
    PASSENGER_WORK_OVERRIDE.with(|work| work.set(Some(2)));
    let fingerprint = |ctx: &TestCtx, human| ctx.g.read::<JourneyStats>().search_fingerprint(human);
    let (first_before, second_before) = (fingerprint(&ctx, first), fingerprint(&ctx, second));
    ctx.tick_fast();
    assert_ne!(
        fingerprint(&ctx, second),
        second_before,
        "the oldest search did not advance"
    );
    assert_eq!(
        fingerprint(&ctx, first),
        first_before,
        "a younger search took the oldest one's work"
    );
}

#[test]
fn p8_resume_a_new_request_gets_the_share_no_waiting_trip_can_use() {
    struct NoWork;
    impl Drop for NoWork {
        fn drop(&mut self) {
            PASSENGER_WORK_OVERRIDE.with(|work| work.set(None));
        }
    }
    let _reset = NoWork;
    // The search a lone request leaves after the tick that first defers it.
    let first_slice = |work: usize| {
        PASSENGER_WORK_OVERRIDE.with(|knob| knob.set(Some(work)));
        let (mut ctx, _, rider) = loop_with_eight_stops();
        for _ in 0..2_000 {
            ctx.tick_fast();
            if let Some(search) = ctx.g.read::<JourneyStats>().search_fingerprint(rider) {
                return search;
            }
        }
        panic!("no passenger search was ever deferred");
    };
    // Nothing waits, so the share kept back for waiting trips has no taker.
    // Four units must buy the new request more than the one unit it left a
    // quarter for: the single unit of a budget of one.
    assert_ne!(
        first_slice(4),
        first_slice(1),
        "the new request never got the unused share"
    );
}

#[test]
fn p8perf_a_trip_that_starts_nowhere_is_planned_without_a_passenger_search() {
    struct NoWork;
    impl Drop for NoWork {
        fn drop(&mut self) {
            PASSENGER_WORK_OVERRIDE.with(|work| work.set(None));
        }
    }
    // Nothing is ever granted, so any search that began would stay pending.
    PASSENGER_WORK_OVERRIDE.with(|work| work.set(Some(0)));
    let _reset = NoWork;
    let (mut ctx, _, home, destination) = eight_stop_loop();
    let rider = resident(&mut ctx, home);
    {
        let human = &mut ctx.g.world.humans[rider];
        human.location = Location::Outside;
        human.trans.pos = Vec3::splat(f32::NAN);
    }
    set_out(&mut ctx, rider, destination);
    for _ in 0..50 {
        ctx.tick_fast();
    }
    assert_eq!(
        ctx.g.read::<JourneyStats>().pending_searches(),
        0,
        "a search began at a position that is not a position"
    );
    let _: Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
}
