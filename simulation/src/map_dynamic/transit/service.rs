use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

use geom::{Transform, Vec3};
use prototypes::{Tick, DELTA, TICKS_PER_REALTIME_SECOND};
use slotmapd::Key;

use super::{
    detach_for_replan, elapsed_ticks, line_times, tram, walkable_egress, Berth, BusRecovery,
    BusRun, LineMode, RetryPhase, ServiceMode, TramTransit, Transit, TransitStop, GIVE_UP_TICKS,
};
use crate::economy::{on_wait_timeout, Budget, BudgetCategory, TripProgress};
use crate::map::{LaneKind, Map, TraverseKind};
use crate::map_dynamic::{Itinerary, LineID, Router, RoutingStep, StopID, OBJECTIVE_OK_DIST};
use crate::transportation::{spawn_driving_vehicle, Location, TransportGrid, VehicleKind};
use crate::utils::resources::Resources;
use crate::{
    HumanEnt, HumanID, HumanWork, ParCommandBuffer, Simulation, VehicleEnt, VehicleID, World,
};

/// Boarding is agent movement, so the dwell is in real time.
const DWELL_TICKS: u64 = ServiceMode::Bus.spec().dwell_ticks;
const MAX_CONSECUTIVE_SKIPS: u8 = 3;
const MISSED_HEADWAYS: u64 = 3;
pub const BUS_CAPACITY: usize = ServiceMode::Bus.spec().capacity as usize;
const BERTH_DISTANCE: f32 = 6.0;
const BOARDING_DISTANCE: f32 = 8.0;
const ARRIVAL_SPEED: f32 = 0.5;
const BRAKING_GRACE_TICKS: u64 = 3 * TICKS_PER_REALTIME_SECOND;
pub(super) const SPAWN_RETRY_TICKS: u64 = 100;

fn travel_ticks(distance: f32, mode: ServiceMode) -> u64 {
    // DELTA is the physics step in real seconds.
    ((distance / (mode.estimate_speed() * DELTA)).ceil() as u64).max(1)
}

pub(super) fn direct_travel_ticks_for(from: Vec3, to: Vec3, mode: ServiceMode) -> u64 {
    travel_ticks(from.distance(to), mode).saturating_add(50)
}

pub(super) fn route_ticks_for(
    map: &Map,
    it: &Itinerary,
    position: Vec3,
    to: Berth,
    mode: ServiceMode,
) -> u64 {
    let mut previous = position;
    let mut distance = 0.0;
    for &point in it.local_path().iter().rev() {
        distance += previous.distance(point);
        previous = point;
    }
    if let Some(route) = it.get_route() {
        for (index, traversal) in route.reversed_route.iter().enumerate() {
            if index == 0 {
                distance += to.offset;
            } else if let Some(points) = traversal.raw_points(map) {
                distance += points.length();
            }
        }
    }
    // Leave time for acceleration and braking even when two berths are close together.
    travel_ticks(distance, mode).saturating_add(50)
}

pub(super) fn begin_leg(
    transit: &mut Transit,
    map: &Map,
    bus: VehicleID,
    vehicle: &mut VehicleEnt,
    now: Tick,
    from: Option<StopID>,
) {
    let run = &transit.runs[&bus];
    let line = &transit.lines[run.line];
    let target = line.stops[run.next_stop_idx];
    let Some(berth) = transit.berth(map, target) else {
        vehicle.it = Itinerary::NONE;
        return;
    };
    let mode = vehicle_mode(vehicle);
    let start = from.and_then(|stop| transit.berth(map, stop));
    let it = service_route(map, vehicle, start, berth, now, mode);
    let expected = it.as_ref().map_or_else(
        || nominal_leg_ticks(transit, run, vehicle.trans.pos, berth.pos, mode),
        |it| route_ticks_for(map, it, vehicle.trans.pos, berth, mode),
    );
    install_leg(
        transit,
        bus,
        vehicle,
        now,
        from,
        expected,
        it.unwrap_or_else(|| tram::wait_for_service_route(berth, mode)),
    );
}

fn vehicle_mode(vehicle: &VehicleEnt) -> ServiceMode {
    if matches!(vehicle.vehicle.kind, VehicleKind::Tram) {
        ServiceMode::Tram
    } else {
        ServiceMode::Bus
    }
}

fn service_route(
    map: &Map,
    vehicle: &VehicleEnt,
    start: Option<Berth>,
    berth: Berth,
    now: Tick,
    mode: ServiceMode,
) -> Option<Itinerary> {
    match mode {
        ServiceMode::Bus => match start {
            Some(start) => {
                Itinerary::route_between_lanes(now, map, start.lane_offset(), berth.lane_offset())
            }
            None => Itinerary::route_to_lane(now, vehicle.trans.pos, map, berth.lane, berth.offset),
        },
        ServiceMode::Tram => {
            let from = tram_lane_from_pose(map, vehicle, start)?;
            let mut work = crate::map::MAX_WATER_BATCH_WORK;
            tram::route_from(map, from, vehicle.trans.pos, berth, &mut work).ok()
        }
    }
}

pub(super) fn tram_lane_from_pose(map: &Map, vehicle: &VehicleEnt, start: Option<Berth>) -> Option<crate::map::LaneID> {
    let from = if let Some(start) = start {
        start.lane
    } else if let Some(step) = vehicle.it.get_travers() {
        let TraverseKind::Lane(lane) = step.kind else { return None };
        lane
    } else {
        crate::transportation::tram_grant::retry_lane(
            map, vehicle.trans.pos, VehicleKind::Tram.body_length() * 0.5,
        )?
    };
    let lane = map.get(from)?;
    let (point, _, dir) = lane.points.project_segment_dir(vehicle.trans.pos);
    (lane.kind == LaneKind::Tram && point.is_close(vehicle.trans.pos, 0.25)
        && dir.dot(vehicle.trans.dir) > 0.0).then_some(from)
}

fn nominal_leg_ticks(
    transit: &Transit,
    run: &BusRun,
    position: Vec3,
    berth: Vec3,
    mode: ServiceMode,
) -> u64 {
    let len = transit.lines[run.line].stops.len();
    let previous = (run.next_stop_idx + len - 1) % len;
    transit
        .leg_times
        .get(&run.line)
        .and_then(|times| times.nominal.get(previous))
        .copied()
        .unwrap_or(0)
        .max(direct_travel_ticks_for(position, berth, mode))
}

pub(super) fn install_leg(
    transit: &mut Transit,
    bus: VehicleID,
    vehicle: &mut VehicleEnt,
    now: Tick,
    from: Option<StopID>,
    expected: u64,
    it: Itinerary,
) {
    vehicle.it = it;
    let run = transit.runs.get_mut(&bus).unwrap();
    run.leg_started = now;
    run.dwell_until = None;
    let leg = transit.legs.entry(bus).or_default();
    leg.from = from;
    leg.expected_ticks = expected;
}

fn at_berth(transit: &Transit, map: &Map, vehicle: &VehicleEnt, stop: &TransitStop) -> bool {
    if vehicle.trans.pos.distance2(stop.berth) > BERTH_DISTANCE * BERTH_DISTANCE {
        return false;
    }
    vehicle_mode(vehicle) == ServiceMode::Bus
        || transit
            .berths
            .get(&stop.id)
            .is_some_and(|berth| tram::at_platform(map, vehicle, *berth))
}

fn arrived(transit: &Transit, map: &Map, vehicle: &VehicleEnt, stop: &TransitStop) -> bool {
    at_berth(transit, map, vehicle, stop)
        && vehicle.it.has_ended(0.0)
        && vehicle.speed.0 < ARRIVAL_SPEED
}

fn scheduled_leg(transit: &Transit, bus: VehicleID, run: &BusRun) -> Option<usize> {
    let stops = &transit.lines.get(run.line)?.stops;
    let previous = run
        .next_stop_idx
        .checked_sub(1)
        .or_else(|| stops.len().checked_sub(1))?;
    (transit.legs.get(&bus)?.from == Some(*stops.get(previous)?)).then_some(previous)
}

fn scheduled_leg_ticks(transit: &Transit, bus: VehicleID, run: &BusRun, expected: u64) -> u64 {
    scheduled_leg(transit, bus, run)
        .and_then(|previous| transit.leg_times.get(&run.line)?.learned.get(previous))
        .map_or(expected, |&learned| expected.max(learned))
}

fn has_recent_call(
    transit: &Transit,
    recovery: &BusRecovery,
    world: &World,
    map: &Map,
    line: LineID,
    failed: VehicleID,
    now: Tick,
    mode: ServiceMode,
) -> bool {
    let headway = transit
        .headway_for(line, mode)
        .unwrap_or_else(|| transit.nominal_headway(line, mode));
    recovery
        .last_call
        .get(&line)
        .is_some_and(|last| now.0.saturating_sub(last.0) < headway.saturating_mul(MISSED_HEADWAYS))
        || transit.runs.iter().any(|(&bus, run)| {
            // A bus later in dispatch order may already be ready to serve a call.
            bus != failed
                && run.line == line
                && run.dwell_until.is_none()
                && world
                    .vehicles
                    .get(bus)
                    .zip(
                        transit.lines[line]
                            .stops
                            .get(run.next_stop_idx)
                            .and_then(|&stop| transit.stops.get(stop)),
                    )
                    .is_some_and(|(vehicle, stop)| arrived(transit, map, vehicle, stop))
        })
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BusLineStatus {
    Delayed,
    /// `retry_in_ticks` is exact: no bus is left to retire and the cooldown is running.
    /// `None` means no retry is planned.
    Suspended {
        retry_in_ticks: Option<u64>,
    },
    /// A retry waits until the last bus of the failed run has retired.
    WaitingForBuses,
    TestingRoute,
}

/// A leg is delayed once it exceeds its scheduled time by half again. Ordinary
/// traffic regularly overshoots the learned average, so the bare schedule would
/// flicker. The label then holds until a stop is served, which clears `failures`.
const DELAYED_MARGIN_NUM: u64 = 3;
const DELAYED_MARGIN_DEN: u64 = 2;

/// Bus line statuses that require attention, keyed by line.
pub fn bus_line_statuses(sim: &Simulation) -> BTreeMap<LineID, BusLineStatus> {
    let transit = sim.read::<Transit>();
    let recovery = sim.read::<BusRecovery>();
    let rail = sim.read::<super::RailTransit>();
    let tram = sim.read::<TramTransit>();
    let now = super::simulation_elapsed_ticks(sim);
    let mut running = BTreeSet::new();
    let mut delayed = BTreeSet::new();
    for (&bus, run) in &transit.runs {
        if sim.get(bus).is_none() {
            continue;
        }
        running.insert(run.line);
        let expected = transit.legs.get(&bus).map_or(0, |leg| leg.expected_ticks);
        let allowed = scheduled_leg_ticks(&transit, bus, run, expected)
            .saturating_mul(DELAYED_MARGIN_NUM)
            / DELAYED_MARGIN_DEN;
        if run.failures > 0
            || (run.dwell_until.is_none()
                && expected > 0
                && now.0.saturating_sub(run.leg_started.0) > allowed)
        {
            delayed.insert(run.line);
        }
    }

    transit
        .lines
        .iter()
        .filter_map(|(id, line)| {
            let mode = transit.line_mode(&tram, &rail, id).road()?;
            let status = if line.suspended {
                match (line.target_vehicles, recovery.phase(id)) {
                    (0, _) => BusLineStatus::Suspended {
                        retry_in_ticks: None,
                    },
                    (_, Some(RetryPhase::Testing { .. })) => BusLineStatus::TestingRoute,
                    // Dispatch retries once the line has no buses left.
                    _ if running.contains(&id) => BusLineStatus::WaitingForBuses,
                    (_, Some(RetryPhase::Cooldown(until))) => BusLineStatus::Suspended {
                        retry_in_ticks: Some(until.0.saturating_sub(now.0)),
                    },
                    // Dispatch starts the cooldown for a legacy suspension next tick.
                    (_, None) => BusLineStatus::Suspended {
                        retry_in_ticks: Some(transit.nominal_headway(id, mode)),
                    },
                }
            } else if line.target_vehicles > 0 && delayed.contains(&id) {
                BusLineStatus::Delayed
            } else {
                return None;
            };
            Some((id, status))
        })
        .collect()
}

pub fn transit_dispatch_update(world: &mut World, resources: &mut Resources) {
    let mut transit = resources.write::<Transit>();
    let mut recovery = resources.write::<BusRecovery>();
    // Entries of lines that no longer exist (an old or corrupt save) would never be pruned.
    recovery.retain_lines(&transit.lines);
    if transit.runs.is_empty() && !transit.lines.values().any(|line| line.target_vehicles > 0) {
        return;
    }
    let rail = resources.read::<super::RailTransit>();
    let tram = resources.read::<TramTransit>();
    let now = elapsed_ticks(resources);
    let map = resources.read::<Map>();
    let vehicles = resources.read::<ParCommandBuffer<VehicleEnt>>();
    let mut suspensions = Vec::new();
    let mut counts = BTreeMap::<LineID, usize>::new();

    let buses: Vec<_> = transit.runs.keys().copied().collect();
    for bus in buses {
        let Some(vehicle) = world.vehicles.get_mut(bus) else {
            continue;
        };
        let mode = vehicle_mode(vehicle);
        let run = &transit.runs[&bus];
        let Some(line) = transit.lines.get(run.line) else {
            continue;
        };
        *counts.entry(run.line).or_default() += 1;
        let Some(&stop_id) = line.stops.get(run.next_stop_idx) else {
            continue;
        };
        let Some(stop) = transit.stops.get(stop_id) else {
            continue;
        };
        let testing =
            line.suspended && matches!(recovery.phase(run.line), Some(RetryPhase::Testing { .. }));

        if let Some(until) = run.dwell_until {
            if now < until
                || (line.suspended && !testing)
                || line.target_vehicles == 0
                || mode == ServiceMode::Tram
            {
                continue;
            }
            let next = (run.next_stop_idx + 1) % line.stops.len();
            transit.runs.get_mut(&bus).unwrap().next_stop_idx = next;
            if !testing {
                crate::diagnostics::record_service_offer();
            }
            begin_leg(&mut transit, &map, bus, vehicle, now, Some(stop_id));
        } else if arrived(&transit, &map, vehicle, stop) {
            let line_id = run.line;
            let actual = now.0.saturating_sub(run.leg_started.0);
            let scheduled = scheduled_leg(&transit, bus, run);
            if testing {
                let calls = recovery.record_test_call(line_id, scheduled.is_some());
                if calls == line.stops.len() {
                    if !loop_routable(&transit, &map, line_id, mode) {
                        recovery.defer(line_id, now, transit.nominal_headway(line_id, mode));
                        vehicles.kill(bus);
                        continue;
                    }
                    recovery.retries.remove(&line_id);
                    recovery.last_call.insert(line_id, now);
                    // The next departure counts as an offer, so this call is one too.
                    crate::diagnostics::record_service_completion();
                    transit.lines[line_id].suspended = false;
                    transit.revision += 1;
                    log::info!("{mode:?} line {line_id:?} resumed");
                }
            } else {
                crate::diagnostics::record_service_completion();
                if !line.suspended && line.target_vehicles > 0 {
                    recovery.last_call.insert(line_id, now);
                }
                if let Some(expected) = scheduled.and_then(|previous| {
                    transit
                        .leg_times
                        .get_mut(&line_id)
                        .and_then(|times| times.learned.get_mut(previous))
                }) {
                    // Smooth travel observations from completed legs, including
                    // delays from traffic.
                    *expected = (7 * u128::from(*expected) + u128::from(actual)).div_ceil(8) as u64;
                }
            }
            let run = transit.runs.get_mut(&bus).unwrap();
            run.dwell_until = Some(Tick(now.0.saturating_add(mode.spec().dwell_ticks)));
            run.failures = 0;
            if mode == ServiceMode::Bus {
                vehicle.it = Itinerary::NONE;
            }
        } else {
            let planned_leg = transit.legs.get(&bus).filter(|leg| leg.expected_ticks > 0);
            let expected = planned_leg.map_or_else(
                || nominal_leg_ticks(&transit, run, vehicle.trans.pos, stop.berth, mode),
                |leg| leg.expected_ticks,
            );
            // Buses completing a scheduled call during retirement get the same
            // traffic allowance. A finished route at the berth gets time to brake.
            let completed_route = vehicle.it.has_ended(0.0);
            let braking = completed_route && at_berth(&transit, &map, vehicle, stop);
            let timeout = if vehicle.it.get_route().is_some() && (!completed_route || braking) {
                let braking_grace = if braking { BRAKING_GRACE_TICKS } else { 0 };
                scheduled_leg_ticks(&transit, bus, run, expected)
                    .saturating_mul(3)
                    .max(GIVE_UP_TICKS)
                    .saturating_add(braking_grace)
            } else {
                expected.saturating_mul(3)
            };
            if now.0.saturating_sub(run.leg_started.0) <= timeout {
                if planned_leg.is_some()
                    && vehicle.it.is_missing()
                    && !at_berth(&transit, &map, vehicle, stop)
                {
                    if let Some(berth) = transit.berth(&map, stop_id) {
                        // An in-flight route loss is distinct from arriving or
                        // skipping a stop. Keep the run and its riders together.
                        vehicle.it = tram::wait_for_service_route(berth, mode);
                    }
                }
                continue;
            }
            if mode == ServiceMode::Tram && tram::has_grant(resources, bus) {
                continue;
            }
            let line_id = run.line;
            if line.suspended || line.target_vehicles == 0 {
                if testing {
                    recovery.defer(line_id, now, transit.nominal_headway(line_id, mode));
                }
                vehicles.kill(bus);
                continue;
            }
            let next = (run.next_stop_idx + 1) % line.stops.len();
            let run = transit.runs.get_mut(&bus).unwrap();
            run.next_stop_idx = next;
            run.failures = run.failures.saturating_add(1);
            let exhausted = run.failures >= MAX_CONSECUTIVE_SKIPS;
            transit.legs.entry(bus).or_default().skipped.insert(stop_id);
            if !exhausted {
                begin_leg(&mut transit, &map, bus, vehicle, now, None);
                continue;
            }
            // A blocked bus retires when the line still makes calls. Suspend
            // service only after a gap measured against the line's timetable.
            if has_recent_call(&transit, &recovery, world, &map, line_id, bus, now, mode) {
                vehicles.kill(bus);
            } else {
                transit.suspend(line_id, now);
                recovery.defer(line_id, now, transit.nominal_headway(line_id, mode));
                suspensions.push((line_id, bus));
            }
        }
    }

    for (line, trigger) in suspensions {
        let buses: Vec<_> = transit
            .runs
            .iter()
            .filter_map(|(&bus, run)| (run.line == line).then_some(bus))
            .collect();
        for bus in buses {
            let Some(vehicle) = world.vehicles.get_mut(bus) else {
                continue;
            };
            let run = &transit.runs[&bus];
            // Buses dwelling or already following a route can serve that stop.
            if bus != trigger && (run.dwell_until.is_some() || vehicle.it.get_route().is_some()) {
                continue;
            }
            if vehicle_mode(vehicle) == ServiceMode::Tram && tram::has_grant(resources, bus) {
                continue;
            }
            if !route_to_retirement_stop(&mut transit, &map, bus, vehicle, now) {
                vehicles.kill(bus);
            }
        }
    }

    let mut dispatch_trams = Vec::new();
    let dispatch: Vec<_> = transit
        .lines
        .iter()
        .filter_map(|(id, line)| {
            if line.target_vehicles == 0 {
                return None;
            }
            let mode = transit.line_mode(&tram, &rail, id).road()?;
            let running = counts.get(&id).copied().unwrap_or(0);
            let retry = if !line.suspended {
                (running < usize::from(line.target_vehicles)).then_some(false)
            } else {
                match recovery.phase(id) {
                    Some(RetryPhase::Cooldown(until)) => {
                        (running == 0 && now >= until).then_some(true)
                    }
                    // Start a cooldown for legacy suspensions and for a test
                    // vehicle lost outside dispatch.
                    None | Some(RetryPhase::Testing { .. }) if running == 0 => {
                        recovery.defer(id, now, transit.nominal_headway(id, mode));
                        None
                    }
                    _ => None,
                }
            }?;
            if mode == ServiceMode::Bus {
                return Some((id, retry));
            }
            if tram
                .spawn_retry
                .get(&id)
                .is_none_or(|&after| now.0 >= after)
            {
                dispatch_trams.push((id, retry));
            }
            None
        })
        .collect();
    if dispatch.is_empty() {
        queue_tram_dispatch(&vehicles, dispatch_trams, now);
    } else {
        // Keep the existing bus order. Queue tram purchases from this callback
        // so the command buffer cannot reorder callbacks with equal keys.
        vehicles.exec_ent(VehicleID::default(), move |sim| {
            for (line, retry) in dispatch {
                if retry {
                    retry_road_line(sim, line, now, ServiceMode::Bus);
                } else {
                    spawn_bus(sim, line, now);
                }
            }
            queue_tram_dispatch(
                &sim.read::<ParCommandBuffer<VehicleEnt>>(),
                dispatch_trams,
                now,
            );
        });
    }
}

fn queue_tram_dispatch(
    vehicles: &ParCommandBuffer<VehicleEnt>,
    mut dispatch: Vec<(LineID, bool)>,
    now: Tick,
) {
    if dispatch.is_empty() {
        return;
    }
    dispatch.sort_unstable_by_key(|(id, _)| id.data().as_ffi());
    vehicles.exec_ent(VehicleID::default(), move |sim| {
        for (line, retry) in dispatch {
            if TramTransit::purchase_deferred(sim) {
                break;
            }
            if retry {
                retry_road_line(sim, line, now, ServiceMode::Tram);
            } else {
                purchase_tram(sim, line, now);
            }
        }
    });
}

fn route_to_retirement_stop(
    transit: &mut Transit,
    map: &Map,
    bus: VehicleID,
    vehicle: &mut VehicleEnt,
    now: Tick,
) -> bool {
    let mode = vehicle_mode(vehicle);
    let run = &transit.runs[&bus];
    let stops = &transit.lines[run.line].stops;
    if let Some((index, berth, it)) = (0..stops.len()).find_map(|i| {
        let index = (run.next_stop_idx + i) % stops.len();
        let berth = transit.berth(map, stops[index])?;
        let it = service_route(map, vehicle, None, berth, now, mode)?;
        Some((index, berth, it))
    }) {
        transit.runs.get_mut(&bus).unwrap().next_stop_idx = index;
        let expected = route_ticks_for(map, &it, vehicle.trans.pos, berth, mode);
        install_leg(transit, bus, vehicle, now, None, expected, it);
        true
    } else {
        false
    }
}

fn loop_routable(transit: &Transit, map: &Map, line: LineID, mode: ServiceMode) -> bool {
    let berths: Option<Vec<_>> = transit.lines[line]
        .stops
        .iter()
        .map(|&stop| transit.berth(map, stop))
        .collect();
    berths.is_some_and(|berths| {
        let mut work = crate::map::MAX_WATER_BATCH_WORK;
        berths.len() >= 2 && line_times(map, &berths, mode, &mut work, &mut None).all(|ticks| ticks.is_ok())
    })
}

#[cfg(test)]
fn retry_bus_line(sim: &mut Simulation, line: LineID, now: Tick) {
    retry_road_line(sim, line, now, ServiceMode::Bus);
}

fn retry_road_line(sim: &mut Simulation, line: LineID, now: Tick, mode: ServiceMode) {
    // The line or its retry entry may be gone by the time the callback runs.
    if !sim.read::<BusRecovery>().retries.contains_key(&line) {
        return;
    }
    let Some((routable, headway)) = ({
        let transit = sim.read::<Transit>();
        transit.lines.contains_key(line).then(|| {
            (
                loop_routable(&transit, &sim.map(), line, mode),
                transit.nominal_headway(line, mode),
            )
        })
    }) else {
        sim.write::<BusRecovery>().forget(line);
        return;
    };
    let spawned = routable
        && match mode {
            ServiceMode::Bus => spawn_bus(sim, line, now),
            ServiceMode::Tram => purchase_tram(sim, line, now),
        };
    if spawned {
        if let Some(retry) = sim.write::<BusRecovery>().retries.get_mut(&line) {
            retry.phase = RetryPhase::Testing { calls: 0 };
        }
    } else {
        sim.write::<BusRecovery>().defer(line, now, headway);
    }
}

fn spawn_bus(sim: &mut Simulation, line: LineID, now: Tick) -> bool {
    let berth = {
        let transit = sim.read::<Transit>();
        let Some(&stop) = transit.lines.get(line).and_then(|line| line.stops.first()) else {
            return false;
        };
        transit.berth(&sim.map(), stop)
    };
    let Some(berth) = berth else { return false };
    let trans = Transform {
        pos: berth.pos,
        dir: berth.dir,
    };
    // TRAM-AUDIT: tram purchasing and dispatch will remain separate from this bus spawn.
    let Some(bus) = spawn_driving_vehicle(sim, VehicleKind::Bus, trans) else {
        return false;
    };
    sim.write::<Transit>().runs.insert(
        bus,
        BusRun {
            line,
            next_stop_idx: 0,
            dwell_until: Some(Tick(now.0.saturating_add(DWELL_TICKS))),
            leg_started: now,
            failures: 0,
        },
    );
    true
}

pub(super) fn purchase_tram(sim: &mut Simulation, line: LineID, now: Tick) -> bool {
    if TramTransit::purchase_deferred(sim) {
        return false;
    }
    if sim
        .read::<Transit>()
        .runs
        .keys()
        .filter(|&&id| {
            sim.get(id)
                .is_some_and(|v| matches!(v.vehicle.kind, VehicleKind::Tram))
        })
        .take(tram::MAX_TRAM_RUNS)
        .count()
        == tram::MAX_TRAM_RUNS
    {
        return false;
    }
    let berth = {
        let transit = sim.read::<Transit>();
        let tram = sim.read::<TramTransit>();
        let rail = sim.read::<super::RailTransit>();
        let Some(info) = transit.lines.get(line) else {
            return false;
        };
        if transit.line_mode(&tram, &rail, line) != LineMode::Tram
            || tram
                .spawn_retry
                .get(&line)
                .is_some_and(|&after| now.0 < after)
            || transit.runs.values().filter(|run| run.line == line).count()
                >= usize::from(info.target_vehicles)
        {
            return false;
        }
        let Some(&stop) = info.stops.first() else {
            return false;
        };
        transit.berth(&sim.map(), stop)
    };
    let Some(berth) = berth else { return false };

    let it = {
        let map = sim.map();
        let mut work = crate::map::MAX_WATER_BATCH_WORK;
        tram::route_from(&map, berth.lane, berth.pos, berth, &mut work)
    };
    let pose = Transform {
        pos: berth.pos,
        dir: berth.dir,
    };
    let Some(vehicle) = it.ok().and_then(|it| tram::spawn_at_berth(sim, pose, it)) else {
        sim.write::<TramTransit>()
            .spawn_retry
            .insert(line, now.0.saturating_add(SPAWN_RETRY_TICKS));
        return false;
    };
    let spec = ServiceMode::Tram.spec();
    sim.write::<TramTransit>().spawn_retry.remove(&line);
    sim.write::<Transit>().runs.insert(
        vehicle,
        BusRun {
            line,
            next_stop_idx: 0,
            dwell_until: Some(Tick(now.0.saturating_add(spec.dwell_ticks))),
            leg_started: now,
            failures: 0,
        },
    );
    Budget::apply(&sim.resources, BudgetCategory::Construction, -spec.purchase);
    true
}

#[derive(
    Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, serde::Serialize, serde::Deserialize,
)]
pub(super) enum ServiceVehicle {
    Bus(VehicleID),
    Rail(crate::world::TrainID),
}

impl ServiceVehicle {
    pub(super) fn location(self) -> Location {
        match self {
            Self::Bus(id) => Location::Transit(id),
            Self::Rail(id) => Location::RailTransit(id),
        }
    }
}

struct StopService {
    line: LineID,
    stop: StopID,
    retiring: bool,
    force_alight: bool,
    /// The platform has no pose any more: nothing booked at this stop holds.
    closed: bool,
    remaining: usize,
    capacity: usize,
    access_clear: bool,
    depart: bool,
    boarding: bool,
    platform: Option<super::rail::PlatformPose>,
    occurrence: super::journey::ServiceOccurrence,
}

pub fn transit_board_update(world: &mut World, resources: &mut Resources) {
    // What boarding spends of this tick is charged below, after routing has no
    // claim on it yet: a charge from an earlier tick is not saved.
    resources.write::<super::RailRefresh>().boarding = 0;
    let mut transit = resources.write::<Transit>();
    if transit.runs.is_empty()
        && transit.trip_exclusions.is_empty()
        && !transit.lines.values().any(|line| line.target_vehicles > 0)
        && !world.humans.has_active(HumanWork::Transit)
    {
        return;
    }
    let rail = resources.read::<super::RailTransit>();
    let recovery = resources.read::<BusRecovery>();
    let now = elapsed_ticks(resources);
    let map = resources.read::<Map>();
    let vehicles = resources.read::<ParCommandBuffer<VehicleEnt>>();
    let mut service = BTreeMap::<ServiceVehicle, StopService>::new();
    let mut queues = BTreeMap::<(LineID, StopID), Vec<(Tick, HumanID)>>::new();
    let mut fleet = BTreeMap::<LineID, usize>::new();

    for (&bus, run) in &transit.runs {
        let Some(line) = transit.lines.get(run.line) else {
            continue;
        };
        let count = fleet.entry(run.line).or_default();
        *count += 1;
        if run.dwell_until.is_none() {
            continue;
        }
        let Some(stop) = line
            .stops
            .get(run.next_stop_idx)
            .and_then(|&id| transit.stops.get(id))
        else {
            continue;
        };
        let Some(vehicle) = world.vehicles.get(bus) else {
            continue;
        };
        if !at_berth(&transit, &map, vehicle, stop) {
            continue;
        }
        let force_alight = line.suspended || line.target_vehicles == 0;
        let testing =
            line.suspended && matches!(recovery.phase(run.line), Some(RetryPhase::Testing { .. }));
        let retiring = (force_alight && !testing) || *count > line.target_vehicles as usize;
        let mode = vehicle_mode(vehicle);
        let tram = mode == ServiceMode::Tram;
        let access_clear = !tram || tram::platform_access_clear(resources, stop.walk_pos);
        let depart = tram && access_clear && !retiring
            && (!line.suspended || testing)
            && run.dwell_until.is_some_and(|until| now >= until);
        service.insert(
            ServiceVehicle::Bus(bus),
            StopService {
                line: run.line,
                stop: stop.id,
                retiring,
                force_alight,
                closed: false,
                remaining: 0,
                capacity: mode.spec().capacity as usize,
                access_clear,
                depart,
                boarding: access_clear && !retiring && !line.suspended,
                platform: None,
                occurrence: super::journey::ServiceOccurrence {
                    vehicle: ServiceVehicle::Bus(bus),
                    ordinal: run.next_stop_idx as u8,
                    sequence: run.leg_started.0,
                    scheduled_slot: None,
                },
            },
        );
        if access_clear && !retiring && !line.suspended {
            queues.entry((run.line, stop.id)).or_default();
        }
    }

    for (&id, run) in rail.runs.iter().filter(|_| !rail.topology_dirty) {
        let (Some(line), Some(config), Some(train)) = (
            transit.lines.get(run.line),
            rail.lines.get(&run.line),
            world.trains.get(id),
        ) else {
            continue;
        };
        let count = fleet.entry(run.line).or_default();
        *count += 1;
        let Some(stop) = line
            .stops
            .get(run.next_call)
            .and_then(|&stop| transit.stops.get(stop))
        else {
            continue;
        };
        let serves = super::rail::can_serve(train, run, &rail, line, stop);
        // A platform whose station closed has no pose any more. A train that
        // stops at its berth with riders aboard lets them off there, on the
        // stop's own walk, and they plan again.
        let closed = !serves && rail.stands_at_closed_platform(id, train, run, line, stop);
        if !serves && !closed {
            continue;
        }
        let retiring = config.is_retiring() || *count > usize::from(line.target_vehicles);
        let boarding = serves && !retiring && !line.suspended && run.boarding_open(now);
        service.insert(
            ServiceVehicle::Rail(id),
            StopService {
                line: run.line,
                stop: stop.id,
                retiring,
                force_alight: retiring || line.suspended || closed,
                closed,
                remaining: 0,
                capacity: config.capacity,
                access_clear: true,
                depart: false,
                boarding,
                platform: rail.poses.get(&stop.id).copied(),
                occurrence: super::journey::ServiceOccurrence {
                    vehicle: ServiceVehicle::Rail(id),
                    ordinal: run.next_call as u8,
                    sequence: run.call_sequence,
                    scheduled_slot: run.slot,
                },
            },
        );
        if boarding {
            queues.entry((run.line, stop.id)).or_default();
        }
    }

    drop(rail);
    transit.trip_exclusions.retain(|&id, exclusions| {
        let Some(human) = world
            .humans
            .get(id)
            .filter(|human| exclusions.matches(&human.router))
        else {
            return false;
        };
        // A replacement destination may have been requested before the forced exit.
        exclusions.started = human.router.trip_start;
        true
    });
    if now.0 % 256 == 0 {
        resources.write::<super::JourneyStats>().expire(now, world);
    }
    world.humans.edit_active(HumanWork::Transit, |id, human| {
        let human: &mut HumanEnt = human;
        let aboard = match human.location {
            Location::Transit(bus) => Some(ServiceVehicle::Bus(bus)),
            Location::RailTransit(train) => Some(ServiceVehicle::Rail(train)),
            _ => None,
        };
        if let Some(vehicle) = aboard {
            if let Some(at) = service.get_mut(&vehicle) {
                alight_passenger(&mut transit, id, human, at, vehicle, resources);
            }
            return;
        }
        if human.location != Location::Outside {
            return;
        }
        let Some(RoutingStep::WaitAtStop { stop, line, since }) = human.router.cur_step() else {
            return;
        };
        let (stop, line, since) = (*stop, *line, *since);
        let platform = resources.read::<super::RailTransit>().poses.get(&stop).copied();
        const PLATFORM_WALK_TOLERANCE: f32 = 0.75;
        let on_platform_walk = platform.as_ref().is_some_and(|pose| {
            human.it.is_simple() && human.it.local_path().first() == Some(&pose.boarding)
        });
        let timed_out = now.0.saturating_sub(since.0) > GIVE_UP_TICKS;
        let serving_line = transit.lines.get(line).is_some_and(|info| {
            !info.suspended && info.target_vehicles > 0 && info.stops.contains(&stop)
                && resources.read::<super::JourneyStats>().valid_wait(id, line, stop, &info.stops)
        });
        let Some(boarding_stop) = transit
            .stops
            .get(stop)
            .filter(|_| serving_line && !timed_out)
        else {
            let platform_exit = platform.filter(|pose| {
                on_platform_walk || human.trans.pos.is_close(pose.boarding, PLATFORM_WALK_TOLERANCE)
            });
            let pos = if platform_exit.is_some() {
                human.trans.pos
            } else {
                walkable_egress(&map, human.trans.pos)
            };
            detach_for_replan(
                &mut transit,
                id,
                human,
                pos,
                resources,
                (!timed_out).then_some(line),
            );
            if let Some(pose) = platform_exit {
                Router::walk_from_platform(human, pose.door, pose.sidewalk);
            }
            if timed_out {
                on_wait_timeout(resources);
            }
            return;
        };

        if let Some(platform) = platform {
            if !human
                .trans
                .pos
                .is_close(platform.boarding, PLATFORM_WALK_TOLERANCE)
            {
                if on_platform_walk {
                    return;
                }
                if human.trans.pos.is_close(platform.sidewalk, OBJECTIVE_OK_DIST) {
                    human.it = Itinerary::simple(vec![platform.door, platform.boarding]);
                    return;
                }
                let pos = human.trans.pos;
                detach_for_replan(&mut transit, id, human, pos, resources, Some(line));
                return;
            }
        } else if human.trans.pos.distance2(boarding_stop.walk_pos) > BOARDING_DISTANCE.powi(2) {
            let position = human.trans.pos;
            detach_for_replan(&mut transit, id, human, position, resources, Some(line));
            return;
        }
        human.router.stamp_wait_start(now);
        let since = if since == super::WAIT_NOT_STARTED { now } else { since };
        if let Some(collider) = human.collider.take() {
            resources
                .write::<TransportGrid>()
                .remove_maintain(collider.0);
        }
        human.it = Itinerary::NONE;
        human.speed.0 = 0.0;
        if let Some(queue) = queues.get_mut(&(line, stop)) {
            queue.push((since, id));
        }
    });

    // Boarding takes the longest waiters first, and the riders it looks at are
    // part of the tick's passenger work: routing gets what is left. Each stop's
    // cohort is split by the call its riders board, so a vehicle only ever looks
    // at riders it can take.
    resources.write::<super::RailRefresh>().boarding = admit_boarders(&mut queues, BOARDING_WORK_PER_TICK);
    let mut queues: BTreeMap<_, BoardingQueue> = {
        let stats = resources.read::<super::JourneyStats>();
        queues
            .into_iter()
            .map(|(stop, waiting)| (stop, BoardingQueue::new(waiting, |id| stats.boarding_ordinal(id))))
            .collect()
    };
    let mut departures = Vec::new();
    for (vehicle, at) in service {
        if !at.access_clear {
            continue;
        }
        if let ServiceVehicle::Bus(bus) = vehicle {
            if let Some(leg) = transit.legs.get_mut(&bus) {
                leg.skipped.clear();
            }
            if at.retiring && at.remaining == 0 {
                vehicles.kill(bus);
            }
            if at.depart {
                departures.push((bus, at.stop));
            }
        }
        if !at.boarding {
            continue;
        }
        let queue = queues.get_mut(&(at.line, at.stop)).unwrap();
        let mut remaining = at.remaining;
        while remaining < at.capacity {
            let Some((since, id)) = queue.pop_for(at.occurrence.ordinal) else {
                break;
            };
            world.edit_human(id, |human| {
                let line = &transit.lines[at.line];
                let valid = human
                    .router
                    .waiting_alight(at.line, at.stop, &line.stops)
                    .is_some_and(|alight| {
                        resources.read::<super::JourneyStats>().matches_ride(
                            id,
                            alight,
                            at.platform.is_some(),
                        )
                    });
                if !valid {
                    let walk_pos = at
                        .platform
                        .map_or(transit.stops[at.stop].walk_pos, |pose| pose.boarding);
                    detach_for_replan(&mut transit, id, human, walk_pos, resources, Some(at.line));
                    if let Some(platform) = at.platform {
                        Router::walk_from_platform(human, platform.door, platform.sidewalk);
                    }
                    return;
                }
                if !Router::board_transit(human, vehicle.location(), resources) {
                    return;
                }
                remaining += 1;
                if let ServiceVehicle::Rail(train) = vehicle {
                    resources.write::<super::RailTransit>().board(train, id);
                }
                super::journey::record_board(
                    resources,
                    id,
                    &human.router,
                    at.line,
                    line.fare,
                    now,
                    since,
                    at.occurrence,
                );
                human.router.trip_mode = TripProgress::RodeTransit;
            });
        }
    }
    for (id, stop) in departures {
        let run = &transit.runs[&id];
        let line = &transit.lines[run.line];
        let next = (run.next_stop_idx + 1) % line.stops.len();
        if !line.suspended {
            crate::diagnostics::record_service_offer();
        }
        transit.runs.get_mut(&id).unwrap().next_stop_idx = next;
        begin_leg(&mut transit, &map, id, &mut world.vehicles[id], now, Some(stop));
    }
}

/// The most waiting riders one tick of boarding looks at, over every stop.
const BOARDING_WORK_PER_TICK: usize = 2_048;

/// Admits the riders waiting at the stops, one unit of work each, and leaves
/// the rest waiting for a later tick. Stops are served in key order; a stop
/// with more riders than the work left keeps its longest-waiting ones.
/// Returns the work spent.
fn admit_boarders(
    queues: &mut BTreeMap<(LineID, StopID), Vec<(Tick, HumanID)>>,
    work: usize,
) -> usize {
    let mut remaining = work;
    for waiting in queues.values_mut() {
        if waiting.len() > remaining {
            if remaining != 0 {
                waiting.select_nth_unstable(remaining - 1);
            }
            waiting.truncate(remaining);
        }
        remaining -= waiting.len();
    }
    work - remaining
}

/// The riders waiting at one stop, longest waiting first.
#[derive(Default)]
struct BoardingQueue {
    /// Riders who take whichever call comes.
    any_call: BinaryHeap<Reverse<(Tick, HumanID)>>,
    /// Riders who board one particular call only.
    by_call: BTreeMap<u8, BinaryHeap<Reverse<(Tick, HumanID)>>>,
    #[cfg(test)]
    pops: usize,
}

impl BoardingQueue {
    fn new(waiting: Vec<(Tick, HumanID)>, ordinal: impl Fn(HumanID) -> Option<u8>) -> Self {
        let mut queue = Self::default();
        for (since, id) in waiting {
            let heap = match ordinal(id) {
                Some(call) => queue.by_call.entry(call).or_default(),
                None => &mut queue.any_call,
            };
            heap.push(Reverse((since, id)));
        }
        queue
    }

    /// The longest-waiting rider who may board the call `ordinal`.
    fn pop_for(&mut self, ordinal: u8) -> Option<(Tick, HumanID)> {
        let specific = self.by_call.get_mut(&ordinal);
        let older_specific = match (specific.as_ref().and_then(|heap| heap.peek()), self.any_call.peek()) {
            (Some(specific), Some(any)) => specific > any,
            (specific, _) => specific.is_some(),
        };
        let popped = if older_specific { specific?.pop() } else { self.any_call.pop() };
        #[cfg(test)]
        {
            self.pops += usize::from(popped.is_some());
        }
        popped.map(|Reverse(rider)| rider)
    }
}

fn alight_passenger(
    transit: &mut Transit,
    id: HumanID,
    human: &mut HumanEnt,
    at: &mut StopService,
    vehicle: ServiceVehicle,
    resources: &Resources,
) {
    let walk_pos = at
        .platform
        .map_or(transit.stops[at.stop].walk_pos, |pose| pose.boarding);
    if !at.access_clear {
        at.remaining += 1;
        return;
    }
    let Some(RoutingStep::RideTransit { line, alight }) = human.router.cur_step() else {
        if let ServiceVehicle::Rail(train) = vehicle {
            resources.write::<super::RailTransit>().alight(train, id);
        }
        detach_for_replan(transit, id, human, walk_pos, resources, Some(at.line));
        if let Some(platform) = at.platform {
            Router::walk_from_platform(human, platform.door, platform.sidewalk);
        }
        return;
    };
    let line_valid = *line == at.line && transit.lines[at.line].stops.contains(alight);
    let skipped = match vehicle {
        ServiceVehicle::Bus(bus) => transit
            .legs
            .get(&bus)
            .is_some_and(|leg| leg.skipped.contains(alight)),
        ServiceVehicle::Rail(_) => false,
    };
    let matching_stop = *alight == at.stop;
    let planned = matching_stop
        && resources.read::<super::JourneyStats>().can_alight(id, at.occurrence, at.line, at.stop);
    // A rider booked to get off at a closed station gets off there, but the plan
    // booked past it (a walk from that stop, a transfer there) is void.
    let completed = line_valid && !skipped && planned && !at.closed;
    let forced = at.force_alight || !line_valid || skipped || (matching_stop && !planned);
    if completed || forced {
        if let ServiceVehicle::Rail(train) = vehicle {
            resources.write::<super::RailTransit>().alight(train, id);
        }
    }
    if completed {
        Router::alight(human, walk_pos, resources);
        if let Some(platform) = at.platform {
            Router::walk_from_platform(human, platform.door, platform.sidewalk);
        }
        let mut stats = resources.write::<super::JourneyStats>();
        stats.on_alight(at.line);
        stats.finish_ride(id, true);
    } else if forced {
        detach_for_replan(transit, id, human, walk_pos, resources, Some(at.line));
        if let Some(platform) = at.platform {
            Router::walk_from_platform(human, platform.door, platform.sidewalk);
        }
    } else {
        at.remaining += 1;
    }
}

#[cfg(test)]
pub(in crate::map_dynamic) mod tests {
    use common::saveload::{Bincode, Encoder};
    use geom::{vec2, vec3};
    use prototypes::{GameTime, Money, TICKS_PER_HOUR};

    use super::super::{BusRetry, WAIT_NOT_STARTED};
    use super::*;
    use crate::economy::{Budget, BudgetCategory, TICKS_PER_BUDGET_DAY};
    use crate::map::{LaneKind, LanePatternBuilder, ProjectFilter};
    use crate::map_dynamic::{BuildingInfos, Destination};
    use crate::souls::human::spawn_human;
    use crate::tests::TestCtx;
    use crate::utils::scheduler::drain_commands;
    use crate::world_command::{CommandOutcomes, WorldCommand};
    use crate::SoulID;

    fn loop_fixture() -> (TestCtx, LineID) {
        let mut ctx = TestCtx::new_fast();
        ctx.build_roads(&[
            vec3(100.0, 100.0, 0.0),
            vec3(300.0, 100.0, 0.0),
            vec3(300.0, 300.0, 0.0),
            vec3(100.0, 300.0, 0.0),
            vec3(100.0, 100.0, 0.0),
        ]);
        let stops = {
            let map = ctx.g.map();
            let lane = map
                .lanes()
                .values()
                .find(|lane| {
                    lane.kind == LaneKind::Driving
                        && lane.points.middle().xy().is_close(vec2(200.0, 100.0), 20.0)
                })
                .unwrap();
            [0.3, 0.7].map(|fraction| {
                let (pos, dir) = lane.points.point_dir_along(lane.points.length() * fraction);
                WorldCommand::TransitAddStop { pos, dir: dir.xy() }
            })
        };
        ctx.apply(&stops);
        let stops: Vec<_> = ctx.g.read::<Transit>().stops.keys().collect();
        assert_eq!(stops.len(), 2);
        ctx.apply(&[WorldCommand::TransitCreateLine { stops }]);
        let line = ctx.g.read::<Transit>().lines.keys().next().unwrap();
        (ctx, line)
    }

    #[test]
    fn p3_fix2_unrelated_road_edit_preserves_learned_leg_times() {
        let (mut ctx, line) = loop_fixture();
        let (learned, nominal) = {
            let mut transit = ctx.g.write::<Transit>();
            let times = transit.leg_times.get_mut(&line).unwrap();
            for time in &mut times.learned {
                *time *= 2;
            }
            (times.learned.clone(), times.nominal.clone())
        };
        ctx.g = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        assert_eq!(ctx.g.read::<Transit>().leg_times[&line].nominal, nominal);

        let (from, to) = {
            let map = ctx.g.map();
            (
                map.project(vec3(500.0, 100.0, 0.0), 0.0, ProjectFilter::ALL),
                map.project(vec3(680.0, 100.0, 0.0), 0.0, ProjectFilter::ALL),
            )
        };
        ctx.apply(&[WorldCommand::MapMakeConnection {
            from,
            to,
            inter: None,
            pat: LanePatternBuilder::default().build(),
        }]);

        assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
        let transit = ctx.g.read::<Transit>();
        assert_eq!(transit.directed_leg_times(line).unwrap().0, learned);
    }

    #[test]
    fn p3_fix2_legacy_leg_times_keep_their_estimates_and_scale_when_nominal_times_change() {
        let bytes = Bincode::encode(&vec![150_u64, 401]).unwrap();
        let mut times: super::super::LineTimes = Bincode::decode(&bytes).unwrap();
        times.refresh(vec![100, 200]);
        assert_eq!(times.learned, [150, 401]);
        times.refresh(vec![120, 200]);
        assert_eq!(times.learned, [180, 401]);
    }

    fn start_routed_bus(ctx: &mut TestCtx, line: LineID, from_berth: bool) -> (VehicleID, u64) {
        let (from, start) = {
            let transit = ctx.g.read::<Transit>();
            let first = transit.lines[line].stops[0];
            (first, transit.berth(&ctx.g.map(), first).unwrap())
        };
        let bus = spawn_driving_vehicle(
            &mut ctx.g,
            VehicleKind::Bus,
            Transform {
                pos: start.pos,
                dir: start.dir,
            },
        )
        .unwrap();
        let (world, resources) = ctx.g.world_res();
        let mut transit = resources.write::<Transit>();
        let map = resources.read::<Map>();
        transit.lines[line].target_vehicles += 1;
        transit.runs.insert(
            bus,
            BusRun {
                line,
                next_stop_idx: 1,
                dwell_until: None,
                leg_started: Tick(0),
                failures: 0,
            },
        );
        let vehicle = &mut world.vehicles[bus];
        begin_leg(
            &mut transit,
            &map,
            bus,
            vehicle,
            Tick(0),
            from_berth.then_some(from),
        );
        assert!(vehicle.it.get_route().is_some());
        (bus, transit.legs[&bus].expected_ticks)
    }

    #[test]
    fn p12_b1_fix_passenger_departure_survives_held_save_and_does_not_repeat() {
        use crate::info_views::traffic::MovementEvent;
        use crate::info_views::JournalRead;

        let (mut ctx, line) = loop_fixture();
        let (bus, _) = start_routed_bus(&mut ctx, line, true);
        let mut schedule = crate::Simulation::schedule();
        schedule.retain_systems(|name| name == "itinerary_update");
        let advance = |sim: &mut crate::Simulation,
                       schedule: &mut crate::utils::scheduler::SeqSchedule,
                       speed| {
            let tick = sim.get_tick();
            *sim.write::<GameTime>() = GameTime::new(Tick(tick + 1));
            sim.world.vehicles[bus].speed.0 = speed;
            schedule.execute(sim);
        };
        let departures = |sim: &crate::Simulation| {
            sim.movement_events(0, |read| {
                let JournalRead::Changes(events) = read else {
                    panic!("journal gap")
                };
                events
                    .filter_map(|(_, event)| match event {
                        MovementEvent::Road(motion) => motion
                            .departure
                            .map(|departure| (departure.run, departure.accepted.substep)),
                        _ => None,
                    })
                    .collect::<Vec<_>>()
            })
        };
        for _ in 0..4 {
            advance(&mut ctx.g, &mut schedule, 0.0);
        }
        let bytes = Bincode::encode(&ctx.g).unwrap();
        let mut loaded: crate::Simulation = Bincode::decode(&bytes).unwrap();
        ctx.g.set_info_observation(true);
        loaded.set_info_observation(true);
        advance(&mut ctx.g, &mut schedule, 2.0);
        advance(&mut loaded, &mut schedule, 2.0);
        assert_eq!(departures(&ctx.g).len(), 1);
        assert_eq!(departures(&loaded), departures(&ctx.g));

        let bytes = Bincode::encode(&loaded).unwrap();
        let mut mid_leg: crate::Simulation = Bincode::decode(&bytes).unwrap();
        mid_leg.set_info_observation(true);
        advance(&mut mid_leg, &mut schedule, 2.0);
        assert!(departures(&mid_leg).is_empty());
    }

    fn reach_berth(world: &mut World, resources: &Resources, bus: VehicleID, now: Tick) {
        let vehicle = &mut world.vehicles[bus];
        vehicle.trans.pos =
            vehicle
                .it
                .update(vehicle.trans.pos, 1_000.0, now, 0, &resources.read::<Map>());
        assert!(vehicle.it.has_ended(0.0));
    }

    #[test]
    fn transit_resume_a_healthy_bus_keeps_the_line_open() {
        let (mut ctx, line) = loop_fixture();
        let (blocked, _) = start_routed_bus(&mut ctx, line, true);
        let now = Tick(2 * GIVE_UP_TICKS);
        ctx.g.write::<GameTime>().tick = Tick(crate::INITIAL_TICK + now.0);
        let stop = {
            let transit = ctx.g.read::<Transit>();
            transit.stops[transit.lines[line].stops[1]].clone()
        };
        let serving = spawn_driving_vehicle(
            &mut ctx.g,
            VehicleKind::Bus,
            Transform {
                pos: stop.berth,
                dir: stop.dir.z0(),
            },
        )
        .unwrap();
        let (world, resources) = ctx.g.world_res();
        {
            let mut transit = resources.write::<Transit>();
            transit.lines[line].target_vehicles = 2;
            transit.runs.get_mut(&blocked).unwrap().failures = MAX_CONSECUTIVE_SKIPS - 1;
            transit.runs.insert(
                serving,
                BusRun {
                    line,
                    next_stop_idx: 1,
                    dwell_until: None,
                    leg_started: now,
                    failures: 0,
                },
            );
        }

        transit_dispatch_update(world, resources);
        drain_commands(&mut ctx.g);

        assert!(ctx.g.get(blocked).is_none());
        let transit = ctx.g.read::<Transit>();
        assert!(transit.runs[&serving].dwell_until.is_some());
        assert!(
            !transit.lines[line].suspended,
            "a second bus still serves the line"
        );
        assert!(transit.headway(line).is_some());
    }

    #[test]
    fn transit_resume_crowded_line_recovers_across_a_save() {
        let (mut ctx, line) = loop_fixture();
        let (bus, _) = start_routed_bus(&mut ctx, line, true);
        let (first, second) = {
            let transit = ctx.g.read::<Transit>();
            let map = ctx.g.map();
            let stops = &transit.lines[line].stops;
            (
                transit.berth(&map, stops[0]).unwrap(),
                transit.berth(&map, stops[1]).unwrap(),
            )
        };
        let traffic: Vec<_> = (0..5)
            .map(|index| {
                spawn_driving_vehicle(
                    &mut ctx.g,
                    VehicleKind::Car,
                    Transform {
                        pos: second.pos - second.dir * (index as f32 * 6.0),
                        dir: second.dir,
                    },
                )
                .unwrap()
            })
            .collect();
        for _ in 0..800 {
            ctx.tick_fast();
        }
        assert!(ctx.g.get(bus).unwrap().trans.pos.distance(first.pos) > BERTH_DISTANCE);
        assert_eq!(ctx.g.read::<Transit>().runs[&bus].dwell_until, None);

        let mut now = 0;
        for _ in 0..MAX_CONSECUTIVE_SKIPS {
            now += 2 * GIVE_UP_TICKS;
            ctx.g.write::<GameTime>().tick = Tick(crate::INITIAL_TICK + now);
            let (world, resources) = ctx.g.world_res();
            transit_dispatch_update(world, resources);
        }
        assert!(ctx.g.read::<Transit>().lines[line].suspended);

        // The retiring bus cannot reach its next stop while traffic is stopped.
        now += 2 * GIVE_UP_TICKS;
        ctx.g.write::<GameTime>().tick = Tick(crate::INITIAL_TICK + now);
        let (world, resources) = ctx.g.world_res();
        transit_dispatch_update(world, resources);
        transit_board_update(world, resources);
        drain_commands(&mut ctx.g);
        assert!(ctx.g.get(bus).is_none());
        let berth_blocker = spawn_driving_vehicle(
            &mut ctx.g,
            VehicleKind::Car,
            Transform {
                pos: first.pos,
                dir: first.dir,
            },
        )
        .unwrap();
        let headway = ctx.g.read::<Transit>().nominal_bus_headway(line);
        let first_attempt = now + GIVE_UP_TICKS;
        let second_attempt = first_attempt + 2 * headway;
        let third_attempt = second_attempt + 2 * GIVE_UP_TICKS + 4 * headway;
        let mut restored: Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();

        for sim in [&mut ctx.g, &mut restored] {
            // The spawn berth is still blocked, so the first retry is refused.
            dispatch_at(sim, first_attempt);
            assert!(sim.read::<Transit>().lines[line].suspended);
            assert!(sim.read::<Transit>().runs.is_empty());
            assert_eq!(
                bus_line_statuses(sim)[&line],
                BusLineStatus::Suspended {
                    retry_in_ticks: Some(2 * headway)
                }
            );

            // The berth frees but the traffic is still there: the test bus times out
            // behind it and the backoff doubles again.
            sim.read::<ParCommandBuffer<VehicleEnt>>()
                .kill(berth_blocker);
            drain_commands(sim);
            dispatch_at(sim, second_attempt - 1);
            assert!(sim.read::<Transit>().runs.is_empty());
            dispatch_at(sim, second_attempt);
            assert_eq!(bus_line_statuses(sim)[&line], BusLineStatus::TestingRoute);
            assert!(sim.read::<Transit>().headway(line).is_none());
            let mut schedule = Simulation::schedule();
            for _ in 0..800 {
                sim.tick(&mut schedule, &[]);
            }
            assert!(matches!(
                sim.read::<BusRecovery>().phase(line),
                Some(RetryPhase::Testing { calls: 0 })
            ));
            let failed_at = second_attempt + 2 * GIVE_UP_TICKS;
            dispatch_at(sim, failed_at);
            assert!(sim.read::<Transit>().lines[line].suspended);
            assert!(sim.read::<Transit>().runs.is_empty());
            assert_eq!(
                bus_line_statuses(sim)[&line],
                BusLineStatus::Suspended {
                    retry_in_ticks: Some(4 * headway)
                }
            );

            for vehicle in traffic.iter().copied() {
                sim.read::<ParCommandBuffer<VehicleEnt>>().kill(vehicle);
            }
            drain_commands(sim);
            dispatch_at(sim, third_attempt - 1);
            assert!(sim.read::<Transit>().runs.is_empty());
            dispatch_at(sim, third_attempt);
            assert_eq!(bus_line_statuses(sim)[&line], BusLineStatus::TestingRoute);

            // Save while the test bus has made some, but not all, of its calls.
            let mut mid_test: Option<(Simulation, u64)> = None;
            let mut ticks = 0;
            for _ in 0..3 * headway {
                if !sim.read::<Transit>().lines[line].suspended {
                    break;
                }
                if mid_test.is_none()
                    && matches!(
                        sim.read::<BusRecovery>().phase(line),
                        Some(RetryPhase::Testing { calls }) if calls > 0
                    )
                {
                    mid_test = Some((
                        Bincode::decode(&Bincode::encode(&*sim).unwrap()).unwrap(),
                        0,
                    ));
                }
                sim.tick(&mut schedule, &[]);
                if let Some((_, after)) = &mut mid_test {
                    *after += 1;
                }
                ticks += 1;
            }
            let transit = sim.read::<Transit>();
            assert!(
                !transit.lines[line].suspended,
                "service should return after traffic clears ({ticks} ticks)"
            );
            assert!(transit.headway(line).is_some());
            assert_eq!(transit.suspensions_since(0).count(), 1);
            drop(transit);

            let (mut copy, after) = mid_test.expect("the test bus made a call before resuming");
            assert!(matches!(
                copy.read::<BusRecovery>().phase(line),
                Some(RetryPhase::Testing { calls }) if calls > 0
            ));
            let mut copy_schedule = Simulation::schedule();
            for _ in 0..after {
                copy.tick(&mut copy_schedule, &[]);
            }
            assert!(!copy.read::<Transit>().lines[line].suspended);
            assert_eq!(sim.hashes(), copy.hashes());
        }
        assert_eq!(ctx.g.hashes(), restored.hashes());
    }

    /// Runs the whole schedule (no manual dispatch, no clock jumps) until `done`.
    fn tick_until(ctx: &mut TestCtx, limit: u64, mut done: impl FnMut(&Simulation) -> bool) -> u64 {
        for ticks in 0..limit {
            if done(&ctx.g) {
                return ticks;
            }
            ctx.tick_fast();
        }
        panic!("condition not reached within {limit} ticks");
    }

    #[test]
    fn transit_resume_a_jammed_loop_suspends_then_recovers_in_real_time() {
        let (mut ctx, line) = loop_fixture();
        ctx.apply(&[WorldCommand::TransitSetVehicles { line, n: 2 }]);
        assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
        let headway = ctx.g.read::<Transit>().nominal_bus_headway(line);
        let loop_ticks = 2 * headway;

        // Healthy service first: the line makes calls and shows no status.
        tick_until(&mut ctx, 4 * loop_ticks, |sim| {
            sim.read::<Transit>().runs.len() == 2 && sim.read::<BusRecovery>().last_call.contains_key(&line)
        });
        assert!(bus_line_statuses(&ctx.g).get(&line).is_none());

        // Jam the road in front of the second stop. The cars never move.
        let second = {
            let transit = ctx.g.read::<Transit>();
            transit
                .berth(&ctx.g.map(), transit.lines[line].stops[1])
                .unwrap()
        };
        let jam: Vec<_> = (0..5)
            .filter_map(|index| {
                spawn_driving_vehicle(
                    &mut ctx.g,
                    VehicleKind::Car,
                    Transform {
                        pos: second.pos - second.dir * (index as f32 * 6.0),
                        dir: second.dir,
                    },
                )
            })
            .collect();
        assert!(jam.len() >= 3, "the jam must block the lane");

        // Buses give up after a bounded number of stalled legs; delayed shows first.
        let mut saw_delayed = false;
        let suspended_after = tick_until(&mut ctx, 12 * GIVE_UP_TICKS, |sim| {
            saw_delayed |= bus_line_statuses(sim).get(&line) == Some(&BusLineStatus::Delayed);
            sim.read::<Transit>().lines[line].suspended
        });
        assert!(saw_delayed, "a stalled line reads Delayed before it suspends");
        assert!(suspended_after > GIVE_UP_TICKS, "not suspended on a single stall");
        assert_eq!(ctx.g.read::<Transit>().suspensions_since(0).count(), 1);

        // Retries fail while the jam stands: the backoff grows, the line stays down.
        let mut waited = false;
        tick_until(&mut ctx, 12 * GIVE_UP_TICKS, |sim| {
            waited |= bus_line_statuses(sim).get(&line) == Some(&BusLineStatus::WaitingForBuses);
            sim.read::<BusRecovery>()
                .retries
                .get(&line)
                .is_some_and(|retry| retry.backoff >= 2)
        });
        assert!(waited, "retiring buses are reported while the retry waits");
        assert!(ctx.g.read::<Transit>().lines[line].suspended);

        // The jam clears: the line resumes within a bound derived from its own timetable
        // (the longest cooldown, an in-flight test bus timing out, one test loop).
        for car in jam {
            ctx.g.read::<ParCommandBuffer<VehicleEnt>>().kill(car);
        }
        drain_commands(&mut ctx.g);
        let bound = 8 * headway + GIVE_UP_TICKS + 2 * loop_ticks;
        let mut mid_test: Option<(Simulation, u64)> = None;
        let recovered_after = tick_until(&mut ctx, bound, |sim| {
            if mid_test.is_none()
                && matches!(
                    sim.read::<BusRecovery>().phase(line),
                    Some(RetryPhase::Testing { calls }) if calls > 0
                )
            {
                mid_test = Some((Bincode::decode(&Bincode::encode(sim).unwrap()).unwrap(), 0));
            } else if let Some((_, after)) = &mut mid_test {
                *after += 1;
            }
            !sim.read::<Transit>().lines[line].suspended
        });
        let transit = ctx.g.read::<Transit>();
        assert!(transit.headway(line).is_some());
        assert_eq!(transit.suspensions_since(0).count(), 1);
        assert!(bus_line_statuses(&ctx.g).get(&line).is_none());
        drop(transit);
        println!("recovered {recovered_after} ticks after the jam cleared (bound {bound})");

        let (mut copy, after) = mid_test.expect("the test bus made a call before resuming");
        let mut schedule = Simulation::schedule();
        for _ in 0..after {
            copy.tick(&mut schedule, &[]);
        }
        assert!(!copy.read::<Transit>().lines[line].suspended);
        assert_eq!(ctx.g.hashes(), copy.hashes());
    }

    fn dispatch_at(sim: &mut Simulation, tick: u64) {
        sim.write::<GameTime>().tick = Tick(crate::INITIAL_TICK + tick);
        let (world, resources) = sim.world_res();
        transit_dispatch_update(world, resources);
        drain_commands(sim);
        let (world, resources) = sim.world_res();
        transit_board_update(world, resources);
        drain_commands(sim);
    }

    fn set_elapsed(sim: &mut Simulation, now: u64) {
        sim.write::<GameTime>().tick = Tick(crate::INITIAL_TICK + now);
    }

    /// A routed bus one skip short of exhaustion, with the clock far past its deadline.
    fn blocked_bus(ctx: &mut TestCtx, line: LineID, now: u64) -> VehicleID {
        let (bus, _) = start_routed_bus(ctx, line, true);
        ctx.g
            .write::<Transit>()
            .runs
            .get_mut(&bus)
            .unwrap()
            .failures = MAX_CONSECUTIVE_SKIPS - 1;
        set_elapsed(&mut ctx.g, now);
        bus
    }

    fn dispatch_once(sim: &mut Simulation) {
        let (world, resources) = sim.world_res();
        transit_dispatch_update(world, resources);
        drain_commands(sim);
    }

    #[test]
    fn transit_resume_a_call_inside_three_headways_retires_the_blocked_bus() {
        let (mut ctx, line) = loop_fixture();
        let now = 2 * GIVE_UP_TICKS;
        let bus = blocked_bus(&mut ctx, line, now);
        let window = MISSED_HEADWAYS * ctx.g.read::<Transit>().headway(line).unwrap();
        assert!(window < now);
        ctx.g
            .write::<BusRecovery>()
            .last_call
            .insert(line, Tick(now - window + 1));

        dispatch_once(&mut ctx.g);

        assert!(ctx.g.get(bus).is_none(), "the blocked bus retires");
        assert!(!ctx.g.read::<Transit>().lines[line].suspended);
        assert!(ctx.g.read::<BusRecovery>().retries.is_empty());
        assert_eq!(ctx.g.read::<Transit>().suspensions_since(0).count(), 0);
    }

    #[test]
    fn transit_resume_a_call_older_than_three_headways_suspends_the_line() {
        let (mut ctx, line) = loop_fixture();
        let now = 2 * GIVE_UP_TICKS;
        blocked_bus(&mut ctx, line, now);
        let window = MISSED_HEADWAYS * ctx.g.read::<Transit>().headway(line).unwrap();
        ctx.g
            .write::<BusRecovery>()
            .last_call
            .insert(line, Tick(now - window));

        dispatch_once(&mut ctx.g);

        assert!(ctx.g.read::<Transit>().lines[line].suspended);
        assert!(ctx.g.read::<BusRecovery>().retries.contains_key(&line));
        assert_eq!(ctx.g.read::<Transit>().suspensions_since(0).count(), 1);
    }

    #[test]
    fn transit_resume_a_line_that_stays_blocked_retires_buses_until_the_window_ages_out() {
        let (mut ctx, line) = loop_fixture();
        let now = 2 * GIVE_UP_TICKS;
        let first = blocked_bus(&mut ctx, line, now);
        let headway = ctx.g.read::<Transit>().headway(line).unwrap();
        ctx.g
            .write::<BusRecovery>()
            .last_call
            .insert(line, Tick(now - headway));
        dispatch_once(&mut ctx.g);
        assert!(ctx.g.get(first).is_none());
        assert!(!ctx.g.read::<Transit>().lines[line].suspended);

        // The replacement is blocked too and no call happens in between.
        let later = now + 2 * GIVE_UP_TICKS;
        assert!(later - now > MISSED_HEADWAYS * headway);
        blocked_bus(&mut ctx, line, later);
        dispatch_once(&mut ctx.g);

        assert!(ctx.g.read::<Transit>().lines[line].suspended);
        assert_eq!(ctx.g.read::<Transit>().suspensions_since(0).count(), 1);
    }

    /// A suspended line whose test bus is one stop from completing the loop.
    fn testing_fixture(calls: usize) -> (TestCtx, LineID, VehicleID) {
        let (mut ctx, line) = loop_fixture();
        let stop = {
            let transit = ctx.g.read::<Transit>();
            transit.stops[transit.lines[line].stops[1]].clone()
        };
        let first = ctx.g.read::<Transit>().lines[line].stops[0];
        let bus = spawn_driving_vehicle(
            &mut ctx.g,
            VehicleKind::Bus,
            Transform {
                pos: stop.berth,
                dir: stop.dir.z0(),
            },
        )
        .unwrap();
        let mut transit = ctx.g.write::<Transit>();
        transit.lines[line].target_vehicles = 1;
        transit.suspend(line, Tick(0));
        transit.runs.insert(
            bus,
            BusRun {
                line,
                next_stop_idx: 1,
                dwell_until: None,
                leg_started: Tick(0),
                failures: 0,
            },
        );
        transit.legs.entry(bus).or_default().from = Some(first);
        drop(transit);
        ctx.g.write::<BusRecovery>().retries.insert(
            line,
            BusRetry {
                backoff: 0,
                phase: RetryPhase::Testing { calls },
            },
        );
        (ctx, line, bus)
    }

    #[test]
    fn transit_resume_the_final_test_call_counts_as_a_completed_service() {
        let (mut ctx, line, _) = testing_fixture(1);
        crate::diagnostics::begin_benchmark_work();
        dispatch_once(&mut ctx.g);
        let work = crate::diagnostics::end_benchmark_work();

        assert!(!ctx.g.read::<Transit>().lines[line].suspended, "resumed");
        assert_eq!(work.service_completions, 1);
        assert_eq!(work.service_offers, 0);
    }

    #[test]
    fn transit_resume_a_partial_test_call_does_not_resume_the_line() {
        let (mut ctx, line, _) = testing_fixture(0);
        crate::diagnostics::begin_benchmark_work();
        dispatch_once(&mut ctx.g);
        let work = crate::diagnostics::end_benchmark_work();

        assert!(ctx.g.read::<Transit>().lines[line].suspended);
        assert_eq!(work.service_completions, 0);
        assert!(matches!(
            ctx.g.read::<BusRecovery>().phase(line),
            Some(RetryPhase::Testing { calls: 1 })
        ));
    }

    fn at_tick(ctx: &mut TestCtx, now: u64) -> BTreeMap<LineID, BusLineStatus> {
        set_elapsed(&mut ctx.g, now);
        bus_line_statuses(&ctx.g)
    }

    #[test]
    fn transit_resume_delayed_needs_a_margin_over_the_scheduled_leg() {
        let (mut ctx, line) = loop_fixture();
        let (bus, expected) = start_routed_bus(&mut ctx, line, true);
        let scheduled = {
            let transit = ctx.g.read::<Transit>();
            scheduled_leg_ticks(&transit, bus, &transit.runs[&bus], expected)
        };
        let margin = scheduled + scheduled / 2;

        assert!(at_tick(&mut ctx, scheduled).is_empty());
        assert!(
            at_tick(&mut ctx, scheduled + 1).is_empty(),
            "an ordinarily slow leg is not a delay"
        );
        assert!(at_tick(&mut ctx, margin).is_empty());
        assert_eq!(
            at_tick(&mut ctx, margin + 1).get(&line),
            Some(&BusLineStatus::Delayed)
        );
    }

    #[test]
    fn transit_resume_delayed_holds_until_a_stop_is_served() {
        let (mut ctx, line) = loop_fixture();
        let (bus, _) = start_routed_bus(&mut ctx, line, true);
        ctx.g
            .write::<Transit>()
            .runs
            .get_mut(&bus)
            .unwrap()
            .failures = 1;
        assert_eq!(
            at_tick(&mut ctx, 1).get(&line),
            Some(&BusLineStatus::Delayed)
        );
    }

    #[test]
    fn transit_resume_a_new_line_without_buses_is_not_delayed() {
        let (mut ctx, line) = loop_fixture();
        ctx.g.write::<Transit>().lines[line].target_vehicles = 1;
        assert!(at_tick(&mut ctx, 1).is_empty());
    }

    #[test]
    fn transit_resume_the_countdown_is_exact_only_when_no_bus_is_retiring() {
        let (mut ctx, line) = loop_fixture();
        let (bus, _) = start_routed_bus(&mut ctx, line, true);
        let headway = {
            let mut transit = ctx.g.write::<Transit>();
            transit.suspend(line, Tick(0));
            transit.nominal_bus_headway(line)
        };
        ctx.g.write::<BusRecovery>().defer(line, Tick(0), headway);

        assert_eq!(
            at_tick(&mut ctx, headway / 2)[&line],
            BusLineStatus::WaitingForBuses
        );
        // Legacy suspensions without a retry entry behave the same way.
        ctx.g.write::<BusRecovery>().forget(line);
        assert_eq!(at_tick(&mut ctx, 1)[&line], BusLineStatus::WaitingForBuses);

        ctx.g.write::<BusRecovery>().defer(line, Tick(0), headway);
        ctx.g.read::<ParCommandBuffer<VehicleEnt>>().kill(bus);
        drain_commands(&mut ctx.g);
        assert_eq!(
            at_tick(&mut ctx, headway / 2)[&line],
            BusLineStatus::Suspended {
                retry_in_ticks: Some(headway - headway / 2)
            }
        );
    }

    #[test]
    fn transit_resume_retry_survives_a_line_or_retry_entry_that_vanished() {
        let (mut ctx, line) = loop_fixture();
        let missing = LineID::default();
        retry_bus_line(&mut ctx.g, missing, Tick(10));
        ctx.g.write::<BusRecovery>().defer(missing, Tick(0), 100);
        retry_bus_line(&mut ctx.g, missing, Tick(10));
        assert!(!ctx.g.read::<BusRecovery>().retries.contains_key(&missing));

        // No retry entry: nothing may be spawned for a line nobody is retrying.
        ctx.g.write::<Transit>().suspend(line, Tick(0));
        retry_bus_line(&mut ctx.g, line, Tick(10));
        assert!(ctx.g.read::<Transit>().runs.is_empty());
        assert!(!ctx.g.read::<BusRecovery>().retries.contains_key(&line));
    }

    #[test]
    fn transit_resume_dispatch_prunes_retry_state_of_lines_that_no_longer_exist() {
        let (mut ctx, line) = loop_fixture();
        let stale = LineID::default();
        {
            let mut recovery = ctx.g.write::<BusRecovery>();
            recovery.last_call.insert(stale, Tick(5));
            recovery.last_call.insert(line, Tick(6));
            recovery.defer(stale, Tick(5), 100);
        }
        dispatch_once(&mut ctx.g);

        let recovery = ctx.g.read::<BusRecovery>();
        assert!(!recovery.last_call.contains_key(&stale));
        assert!(!recovery.retries.contains_key(&stale));
        assert_eq!(recovery.last_call.get(&line), Some(&Tick(6)));
    }

    #[test]
    fn p3_watchdog_keeps_a_delayed_routable_stop() {
        let (mut ctx, line) = loop_fixture();
        let (bus, nominal) = start_routed_bus(&mut ctx, line, true);
        let (world, resources) = ctx.g.world_res();

        resources.write::<GameTime>().tick = Tick(crate::INITIAL_TICK + nominal * 3 + 1);
        transit_dispatch_update(world, resources);
        let transit = resources.read::<Transit>();
        assert_eq!(transit.runs[&bus].next_stop_idx, 1);
        assert_eq!(transit.runs[&bus].failures, 0);
        drop(transit);

        let arrival_tick = Tick(nominal * 3 + 2);
        reach_berth(world, resources, bus, arrival_tick);
        world.vehicles[bus].speed.0 = ARRIVAL_SPEED;
        resources.write::<GameTime>().tick = Tick(crate::INITIAL_TICK + arrival_tick.0);
        transit_dispatch_update(world, resources);
        {
            let transit = resources.read::<Transit>();
            assert_eq!(transit.runs[&bus].next_stop_idx, 1);
            assert_eq!(transit.runs[&bus].failures, 0);
            assert!(transit.runs[&bus].dwell_until.is_none());
        }

        world.vehicles[bus].speed.0 = 0.0;
        resources.write::<GameTime>().tick.0 += 1;
        transit_dispatch_update(world, resources);
        let transit = resources.read::<Transit>();
        assert_eq!(
            transit.runs[&bus].dwell_until,
            Some(Tick(arrival_tick.0 + 1 + DWELL_TICKS))
        );
    }

    #[test]
    fn p3_watchdog_skips_a_blocked_route_after_its_grace() {
        let (mut ctx, line) = loop_fixture();
        let (bus, nominal) = start_routed_bus(&mut ctx, line, true);
        assert!(nominal * 3 < GIVE_UP_TICKS);
        let (world, resources) = ctx.g.world_res();
        assert!(!world.vehicles[bus].it.has_ended(0.0));

        resources.write::<GameTime>().tick = Tick(crate::INITIAL_TICK + GIVE_UP_TICKS);
        transit_dispatch_update(world, resources);
        assert_eq!(resources.read::<Transit>().runs[&bus].next_stop_idx, 1);
        assert_eq!(resources.read::<Transit>().runs[&bus].failures, 0);

        resources.write::<GameTime>().tick.0 += 1;
        transit_dispatch_update(world, resources);
        assert_eq!(resources.read::<Transit>().runs[&bus].next_stop_idx, 0);
        assert_eq!(resources.read::<Transit>().runs[&bus].failures, 1);
    }

    #[test]
    fn p3_watchdog_allows_bounded_braking_after_the_deadline() {
        let (mut ctx, line) = loop_fixture();
        let (bus, nominal) = start_routed_bus(&mut ctx, line, true);
        assert!(nominal * 3 < GIVE_UP_TICKS);
        let (world, resources) = ctx.g.world_res();
        reach_berth(world, resources, bus, Tick(GIVE_UP_TICKS));
        world.vehicles[bus].speed.0 = ARRIVAL_SPEED;

        let first_braking_tick = GIVE_UP_TICKS + 1;
        resources.write::<GameTime>().tick = Tick(crate::INITIAL_TICK + first_braking_tick);
        transit_dispatch_update(world, resources);
        assert_eq!(resources.read::<Transit>().runs[&bus].next_stop_idx, 1);
        assert_eq!(resources.read::<Transit>().runs[&bus].dwell_until, None);

        let last_braking_tick = GIVE_UP_TICKS + 3 * TICKS_PER_REALTIME_SECOND;
        resources.write::<GameTime>().tick = Tick(crate::INITIAL_TICK + last_braking_tick);
        transit_dispatch_update(world, resources);
        assert_eq!(resources.read::<Transit>().runs[&bus].next_stop_idx, 1);

        resources.write::<GameTime>().tick.0 += 1;
        transit_dispatch_update(world, resources);
        assert_eq!(resources.read::<Transit>().runs[&bus].next_stop_idx, 0);
        assert_eq!(resources.read::<Transit>().runs[&bus].failures, 1);
    }

    #[test]
    fn p7_life_route_loss_keeps_the_original_bus_and_alighting_stop() {
        let (mut ctx, line) = loop_fixture();
        let (bus, _) = start_routed_bus(&mut ctx, line, true);
        let home = ctx.build_house_near(vec2(200.0, 100.0));
        let rider = spawn_human(&mut ctx.g, home).unwrap();
        ctx.g
            .write::<BuildingInfos>()
            .get_out(home, SoulID::Human(rider));
        let (from, to, berth, walk_pos) = {
            let transit = ctx.g.read::<Transit>();
            let stops = &transit.lines[line].stops;
            let target = &transit.stops[stops[1]];
            (stops[0], stops[1], target.berth, target.walk_pos)
        };
        let (world, resources) = ctx.g.world_res();
        world.edit_human(rider, |human| {
            human.location = Location::Outside;
            human.router.set_test_route(
                Destination::Outside(walk_pos),
                vec![
                    RoutingStep::WaitAtStop {
                        stop: from,
                        line,
                        since: WAIT_NOT_STARTED,
                    },
                    RoutingStep::RideTransit { line, alight: to },
                    RoutingStep::WalkTo(walk_pos),
                ],
            );
            assert!(Router::board(human, bus, resources));
        });
        let mut schedule = Simulation::schedule();
        schedule.retain_systems(|name| {
            matches!(
                name,
                "pedestrian_decision_system"
                    | "transport_grid_synchronize"
                    | "vehicle_decision_system"
                    | "transit_dispatch_update"
                    | "transit_board_update"
                    | "routing_update_system"
                    | "itinerary_update"
            )
        });
        let start = ctx.g.world.vehicles[bus].trans.pos;
        for _ in 0..100 {
            ctx.g.tick(&mut schedule, []);
        }
        let current = ctx.g.world.vehicles[bus].trans.pos;
        assert!(current.distance(start) > 1.0 && current.distance(berth) > BERTH_DISTANCE);
        ctx.g.world.vehicles[bus].it = Itinerary::NONE;
        ctx.g.tick(&mut schedule, []);
        assert!(ctx.g.world.vehicles[bus].it.get_route().is_some());
        let mut resumed = Bincode::decode::<Simulation>(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        for _ in 0..6000 {
            resumed.tick(&mut schedule, []);
            if resumed.get(rider).unwrap().location == Location::Outside {
                assert!(resumed.world.vehicles[bus].trans.pos.distance(berth) <= BERTH_DISTANCE);
                assert!(resumed.get(rider).unwrap().trans.pos.distance(walk_pos) < 0.5);
                return;
            }
        }
        panic!("the original rider never reached the original stop");
    }

    #[test]
    fn p3_watchdog_preserves_a_delayed_riders_stop_during_suspension() {
        let (mut ctx, line) = loop_fixture();
        let (bus, nominal) = start_routed_bus(&mut ctx, line, true);
        let home = ctx.build_house_near(vec2(200.0, 100.0));
        let rider = spawn_human(&mut ctx.g, home).unwrap();
        ctx.g
            .write::<BuildingInfos>()
            .get_out(home, SoulID::Human(rider));
        let (from, to, walk_pos) = {
            let transit = ctx.g.read::<Transit>();
            let stops = &transit.lines[line].stops;
            (stops[0], stops[1], transit.stops[stops[1]].walk_pos)
        };
        let failing_bus = spawn_driving_vehicle(
            &mut ctx.g,
            VehicleKind::Bus,
            Transform::new(vec3(590.0, 100.0, 0.0)),
        )
        .unwrap();
        {
            let (world, resources) = ctx.g.world_res();
            let human = &mut world.humans[rider];
            human.location = Location::Outside;
            human.router.set_test_route(
                Destination::Outside(walk_pos),
                vec![
                    RoutingStep::WaitAtStop {
                        stop: from,
                        line,
                        since: WAIT_NOT_STARTED,
                    },
                    RoutingStep::RideTransit { line, alight: to },
                    RoutingStep::WalkTo(walk_pos),
                ],
            );
            assert!(Router::board(human, bus, resources));
            let mut transit = resources.write::<Transit>();
            transit.lines[line].target_vehicles += 1;
            transit.runs.insert(
                failing_bus,
                BusRun {
                    line,
                    next_stop_idx: 1,
                    dwell_until: None,
                    leg_started: Tick(0),
                    failures: MAX_CONSECUTIVE_SKIPS - 1,
                },
            );
            transit.legs.entry(failing_bus).or_default().expected_ticks = 1;
        }

        let now = nominal * 3 + 1;
        assert!(now + 2 < GIVE_UP_TICKS);
        for tick in [now, now + 1] {
            let (world, resources) = ctx.g.world_res();
            resources.write::<GameTime>().tick = Tick(crate::INITIAL_TICK + tick);
            transit_dispatch_update(world, resources);
            drain_commands(&mut ctx.g);
            assert!(ctx.g.read::<Transit>().lines[line].suspended);
            assert_eq!(ctx.g.get(rider).unwrap().location, Location::Transit(bus));
        }

        let (world, resources) = ctx.g.world_res();
        let arrival = Tick(now + 2);
        reach_berth(world, resources, bus, arrival);
        world.vehicles[bus].speed.0 = 0.0;
        resources.write::<GameTime>().tick = Tick(crate::INITIAL_TICK + arrival.0);
        transit_dispatch_update(world, resources);
        transit_board_update(world, resources);
        drain_commands(&mut ctx.g);
        let rider = ctx.g.get(rider).unwrap();
        assert_eq!(rider.location, Location::Outside);
        assert_eq!(rider.trans.pos, walk_pos);
        assert!(ctx.g.get(bus).is_none());
    }

    pub(in crate::map_dynamic) fn recovery_leg_fixture() -> (TestCtx, u64) {
        let (mut ctx, line) = loop_fixture();
        let (bus, expected) = start_routed_bus(&mut ctx, line, false);
        assert!(expected > 120);
        {
            let mut transit = ctx.g.write::<Transit>();
            assert_eq!(transit.legs[&bus].from, None);
            transit.leg_times.get_mut(&line).unwrap().learned = vec![100, 200];
        }
        (ctx, expected)
    }

    #[test]
    fn p3_fix2_watchdog_skips_an_unroutable_leg_using_nominal_time() {
        let (mut ctx, line) = loop_fixture();
        ctx.build_roads(&[vec3(500.0, 100.0, 0.0), vec3(680.0, 100.0, 0.0)]);
        let pos = vec3(590.0, 100.0, 0.0);
        let bus = spawn_driving_vehicle(
            &mut ctx.g,
            VehicleKind::Bus,
            Transform { pos, dir: Vec3::X },
        )
        .unwrap();
        let (world, resources) = ctx.g.world_res();
        let map = resources.read::<Map>();
        {
            let mut transit = resources.write::<Transit>();
            transit.lines[line].target_vehicles = 1;
            transit
                .leg_times
                .get_mut(&line)
                .unwrap()
                .learned
                .fill(TICKS_PER_HOUR);
            transit.runs.insert(
                bus,
                BusRun {
                    line,
                    next_stop_idx: 0,
                    dwell_until: None,
                    leg_started: Tick(0),
                    failures: 0,
                },
            );
            let vehicle = &mut world.vehicles[bus];
            begin_leg(&mut transit, &map, bus, vehicle, Tick(0), None);
            assert!(vehicle.it.is_wait_for_reroute().is_some());
        }
        drop(map);
        // Long past three nominal legs, but within three learned ones.
        resources.write::<GameTime>().tick = Tick(crate::INITIAL_TICK + 3 * TICKS_PER_HOUR);
        transit_dispatch_update(world, resources);
        assert_eq!(resources.read::<Transit>().runs[&bus].failures, 1);
    }

    #[test]
    fn p3_int_scheduled_bus_upkeep_survives_save_load() {
        let (mut ctx, line) = loop_fixture();
        ctx.apply(&[WorldCommand::TransitSetVehicles { line, n: 1 }]);

        // Save with a fractional hourly upkeep remainder still outstanding.
        let before_save = 11 * TICKS_PER_HOUR;
        for _ in 0..before_save {
            ctx.tick_fast();
        }
        let mut loaded: Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
        let mut schedule = Simulation::schedule();
        for _ in before_save..TICKS_PER_BUDGET_DAY {
            ctx.tick_fast();
            loaded.tick(&mut schedule, &[]);
        }

        for sim in [&ctx.g, &loaded] {
            let transit = sim.read::<Transit>();
            assert_eq!(transit.runs.len(), 1);
            assert!(!transit.lines[line].suspended);
            assert_eq!(
                sim.read::<Budget>().days()[&0]
                    .get(&BudgetCategory::TransitUpkeep)
                    .copied(),
                Some(-i128::from(Money::new_bucks(25).inner()))
            );
        }
        assert_eq!(ctx.g.hashes(), loaded.hashes());
    }
    #[test]
    fn p8_rail_boarding_work_is_capped_and_keeps_the_longest_waiting() {
        let mut humans = slotmapd::SlotMap::<crate::HumanID, ()>::with_key();
        let mut lines = slotmapd::SlotMap::<LineID, ()>::with_key();
        let mut stops = slotmapd::SlotMap::<StopID, ()>::with_key();
        let (line, first, second) = (lines.insert(()), stops.insert(()), stops.insert(()));
        let mut cohort = |count: u64| -> Vec<(Tick, crate::HumanID)> {
            // Youngest first, so that the oldest are the ones a cap could lose.
            (0..count).rev().map(|since| (Tick(since), humans.insert(()))).collect()
        };
        let waiting = BTreeMap::from([((line, first), cohort(100)), ((line, second), cohort(50))]);

        let mut queues = waiting.clone();
        assert_eq!(admit_boarders(&mut queues, 60), 60, "boarding spent more than its work");
        let mut kept: Vec<_> = queues[&(line, first)].iter().map(|&(since, _)| since.0).collect();
        kept.sort_unstable();
        assert_eq!(kept, (0..60).collect::<Vec<_>>(), "a cap kept riders who waited less");
        assert!(queues[&(line, second)].is_empty(), "the work ran out, but another stop was served");

        let mut queues = waiting.clone();
        assert_eq!(admit_boarders(&mut queues, 0), 0);
        assert!(queues.values().all(Vec::is_empty));

        // Within the work, every waiter is admitted and charged for once.
        let mut queues = waiting;
        assert_eq!(admit_boarders(&mut queues, 1_000), 150);
        assert_eq!(queues[&(line, first)].len() + queues[&(line, second)].len(), 150);
    }

    #[test]
    fn p8_rail_boarding_queue_never_looks_at_riders_who_wait_for_another_call() {
        let mut ids = slotmapd::SlotMap::<crate::HumanID, ()>::with_key();
        let waiting: Vec<_> = (0..1_000u64).map(|age| (Tick(age), ids.insert(()))).collect();
        // The oldest thousand riders board call 3 only; two more take any call.
        let any: Vec<_> = (0..2u64).map(|age| (Tick(5_000 + age), ids.insert(()))).collect();
        let call_three: std::collections::BTreeSet<_> = waiting.iter().map(|&(_, id)| id).collect();
        let mut queue = BoardingQueue::new(
            waiting.iter().chain(&any).copied().collect(),
            |id| call_three.contains(&id).then_some(3),
        );
        // A vehicle on call 0 takes the two who take any call and never
        // touches the thousand who wait for call 3, however many vehicles call.
        for _ in 0..4 {
            let boarded: Vec<_> = std::iter::from_fn(|| queue.pop_for(0)).collect();
            assert!(boarded.len() <= 2);
            if !boarded.is_empty() {
                assert_eq!(boarded, any);
            }
        }
        assert_eq!(queue.pops, 2, "a call popped riders it cannot take");
        // On call 3 the oldest board first, whatever else waits.
        assert_eq!(queue.pop_for(3), Some(waiting[0]));
        assert_eq!(queue.pop_for(3), Some(waiting[1]));
        assert_eq!(queue.pops, 4);
    }
}
