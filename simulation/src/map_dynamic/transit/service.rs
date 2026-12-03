use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap};

use geom::{Transform, Vec3};
use prototypes::{Tick, DELTA, TICKS_PER_REALTIME_SECOND};

use super::{
    detach_for_replan, elapsed_ticks, walkable_egress, Berth, BusRun, Transit, TransitStop,
    GIVE_UP_TICKS,
};
use crate::economy::{on_wait_timeout, TripProgress};
use crate::map::Map;
use crate::map_dynamic::{Itinerary, LineID, Router, RoutingStep, StopID, OBJECTIVE_OK_DIST};
use crate::transportation::{spawn_driving_vehicle, Location, TransportGrid, VehicleKind};
use crate::utils::resources::Resources;
use crate::{
    HumanEnt, HumanID, HumanWork, ParCommandBuffer, Simulation, VehicleEnt, VehicleID, World,
};

/// Boarding is agent movement, so the dwell is in real time.
pub(super) const DWELL_TICKS: u64 = 3 * TICKS_PER_REALTIME_SECOND;
const MAX_CONSECUTIVE_SKIPS: u8 = 3;
pub const BUS_CAPACITY: usize = 40;
const BERTH_DISTANCE: f32 = 6.0;
const BOARDING_DISTANCE: f32 = 8.0;
const ARRIVAL_SPEED: f32 = 0.5;
const BRAKING_GRACE_TICKS: u64 = 3 * TICKS_PER_REALTIME_SECOND;
const BUS_SPEED: f32 = 8.0;

fn travel_ticks(distance: f32) -> u64 {
    // DELTA is the physics step in real seconds.
    ((distance / (BUS_SPEED * DELTA)).ceil() as u64).max(1)
}

pub(super) fn direct_travel_ticks(from: Vec3, to: Vec3) -> u64 {
    travel_ticks(from.distance(to)).saturating_add(50)
}

pub(super) fn route_ticks(map: &Map, it: &Itinerary, position: Vec3, to: Berth) -> u64 {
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
    travel_ticks(distance).saturating_add(50)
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
    let start = from.and_then(|stop| transit.berth(map, stop));
    let it = if let Some(start) = start {
        Itinerary::route_between_lanes(now, map, start.lane_offset(), berth.lane_offset())
    } else {
        Itinerary::route_to_lane(now, vehicle.trans.pos, map, berth.lane, berth.offset)
    };
    install_bus_route(transit, map, bus, vehicle, now, from, berth, it);
}

pub(super) fn install_bus_route(
    transit: &mut Transit,
    map: &Map,
    bus: VehicleID,
    vehicle: &mut VehicleEnt,
    now: Tick,
    from: Option<StopID>,
    berth: Berth,
    it: Option<Itinerary>,
) {
    let run = &transit.runs[&bus];
    let expected = it.as_ref().map_or_else(
        || nominal_leg_ticks(transit, run, vehicle.trans.pos, berth.pos),
        |it| route_ticks(map, it, vehicle.trans.pos, berth),
    );
    install_leg(
        transit,
        bus,
        vehicle,
        now,
        from,
        expected,
        it.unwrap_or_else(|| Itinerary::wait_for_reroute_to_lane(berth.lane, berth.offset)),
    );
}

fn nominal_leg_ticks(transit: &Transit, run: &BusRun, position: Vec3, berth: Vec3) -> u64 {
    let len = transit.lines[run.line].stops.len();
    let previous = (run.next_stop_idx + len - 1) % len;
    transit
        .leg_times
        .get(&run.line)
        .and_then(|times| times.nominal.get(previous))
        .copied()
        .unwrap_or(0)
        .max(direct_travel_ticks(position, berth))
}

fn install_leg(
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

fn at_berth(vehicle: &VehicleEnt, stop: &TransitStop) -> bool {
    vehicle.trans.pos.distance2(stop.berth) <= BERTH_DISTANCE * BERTH_DISTANCE
}

fn arrived(vehicle: &VehicleEnt, stop: &TransitStop) -> bool {
    at_berth(vehicle, stop) && vehicle.it.has_ended(0.0) && vehicle.speed.0 < ARRIVAL_SPEED
}

pub fn transit_dispatch_update(world: &mut World, resources: &mut Resources) {
    let mut transit = resources.write::<Transit>();
    if transit.runs.is_empty()
        && !transit
            .lines
            .values()
            .any(|line| line.target_vehicles > 0 && !line.suspended)
    {
        return;
    }
    let rail = resources.read::<super::RailTransit>();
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

        if let Some(until) = run.dwell_until {
            if now < until || line.suspended || line.target_vehicles == 0 {
                continue;
            }
            let next = (run.next_stop_idx + 1) % line.stops.len();
            transit.runs.get_mut(&bus).unwrap().next_stop_idx = next;
            crate::diagnostics::record_service_offer();
            begin_leg(&mut transit, &map, bus, vehicle, now, Some(stop_id));
        } else if arrived(vehicle, stop) {
            crate::diagnostics::record_service_completion();
            let previous = (run.next_stop_idx + line.stops.len() - 1) % line.stops.len();
            let line_id = run.line;
            let actual = now.0.saturating_sub(run.leg_started.0);
            if transit.legs.get(&bus).and_then(|leg| leg.from) == Some(line.stops[previous]) {
                if let Some(expected) = transit
                    .leg_times
                    .get_mut(&line_id)
                    .and_then(|times| times.learned.get_mut(previous))
                {
                    // Smooth travel observations from completed legs, including
                    // delays from traffic.
                    *expected = (7 * u128::from(*expected) + u128::from(actual)).div_ceil(8) as u64;
                }
            }
            let run = transit.runs.get_mut(&bus).unwrap();
            run.dwell_until = Some(Tick(now.0.saturating_add(DWELL_TICKS)));
            run.failures = 0;
            vehicle.it = Itinerary::NONE;
        } else {
            let planned_leg = transit.legs.get(&bus).filter(|leg| leg.expected_ticks > 0);
            let expected = planned_leg.map_or_else(
                    || nominal_leg_ticks(&transit, run, vehicle.trans.pos, stop.berth),
                    |leg| leg.expected_ticks,
                );
            let nominal_timeout = expected.saturating_mul(3);
            // Buses completing a scheduled call during retirement get the same
            // traffic allowance. A finished route at the berth gets time to brake.
            let completed_route = vehicle.it.has_ended(0.0);
            let braking = completed_route && at_berth(vehicle, stop);
            let timeout = if vehicle.it.get_route().is_some() && (!completed_route || braking) {
                let braking_grace = if braking { BRAKING_GRACE_TICKS } else { 0 };
                nominal_timeout
                    .max(GIVE_UP_TICKS)
                    .saturating_add(braking_grace)
            } else {
                nominal_timeout
            };
            if now.0.saturating_sub(run.leg_started.0) <= timeout {
                if planned_leg.is_some() && vehicle.it.is_missing() && !at_berth(vehicle, stop) {
                    if let Some(berth) = transit.berth(&map, stop_id) {
                        // An in-flight route loss is distinct from arriving or
                        // skipping a stop. Keep the run and its riders together.
                        vehicle.it = Itinerary::wait_for_reroute_to_lane(berth.lane, berth.offset);
                    }
                }
                continue;
            }
            if line.suspended {
                vehicles.kill(bus);
                continue;
            }
            let line_id = run.line;
            let next = (run.next_stop_idx + 1) % line.stops.len();
            let run = transit.runs.get_mut(&bus).unwrap();
            run.next_stop_idx = next;
            run.failures += 1;
            let suspend = run.failures >= MAX_CONSECUTIVE_SKIPS;
            transit.legs.entry(bus).or_default().skipped.insert(stop_id);
            if suspend {
                transit.suspend(line_id, now);
                suspensions.push((line_id, bus));
            } else {
                begin_leg(&mut transit, &map, bus, vehicle, now, None);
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
            if !route_to_retirement_stop(&mut transit, &map, bus, vehicle, now) {
                vehicles.kill(bus);
            }
        }
    }

    let spawn: Vec<_> = transit
        .lines
        .iter()
        .filter_map(|(id, line)| {
            (!line.suspended
                && !rail.lines.contains_key(&id)
                && counts.get(&id).copied().unwrap_or(0) < line.target_vehicles as usize)
                .then_some(id)
        })
        .collect();
    if !spawn.is_empty() {
        // The scheduler drains this before boarding. A single callback keeps
        // spawn order stable when multiple lines share a berth.
        vehicles.exec_ent(VehicleID::default(), move |sim| {
            for line in spawn {
                spawn_bus(sim, line, now);
            }
        });
    }
}

fn route_to_retirement_stop(
    transit: &mut Transit,
    map: &Map,
    bus: VehicleID,
    vehicle: &mut VehicleEnt,
    now: Tick,
) -> bool {
    let run = &transit.runs[&bus];
    let stops = &transit.lines[run.line].stops;
    if let Some((index, berth, it)) = (0..stops.len()).find_map(|i| {
        let index = (run.next_stop_idx + i) % stops.len();
        let berth = transit.berth(map, stops[index])?;
        let it = Itinerary::route_to_lane(now, vehicle.trans.pos, map, berth.lane, berth.offset)?;
        Some((index, berth, it))
    }) {
        transit.runs.get_mut(&bus).unwrap().next_stop_idx = index;
        let expected = route_ticks(map, &it, vehicle.trans.pos, berth);
        install_leg(transit, bus, vehicle, now, None, expected, it);
        true
    } else {
        false
    }
}

fn spawn_bus(sim: &mut Simulation, line: LineID, now: Tick) {
    let berth = {
        let transit = sim.read::<Transit>();
        let Some(&stop) = transit.lines.get(line).and_then(|line| line.stops.first()) else {
            return;
        };
        transit.berth(&sim.map(), stop)
    };
    let Some(berth) = berth else { return };
    let trans = Transform {
        pos: berth.pos,
        dir: berth.dir,
    };
    let Some(bus) = spawn_driving_vehicle(sim, VehicleKind::Bus, trans) else {
        return;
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
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, serde::Serialize, serde::Deserialize)]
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
        if !at_berth(vehicle, stop) {
            continue;
        }
        let force_alight = line.suspended || line.target_vehicles == 0;
        let retiring = force_alight || *count > line.target_vehicles as usize;
        service.insert(
            ServiceVehicle::Bus(bus),
            StopService {
                line: run.line,
                stop: stop.id,
                retiring,
                force_alight,
                closed: false,
                remaining: 0,
                capacity: BUS_CAPACITY,
                boarding: !retiring,
                platform: None,
                occurrence: super::journey::ServiceOccurrence {
                    vehicle: ServiceVehicle::Bus(bus),
                    ordinal: run.next_stop_idx as u8,
                    sequence: run.leg_started.0,
                    scheduled_slot: None,
                },
            },
        );
        if !retiring {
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
    resources.write::<super::RailRefresh>().boarding =
        admit_boarders(&mut queues, boarding_work_per_tick(world.humans.len()), now);
    let mut queues: BTreeMap<_, BoardingQueue> = {
        let stats = resources.read::<super::JourneyStats>();
        queues
            .into_iter()
            .map(|(stop, waiting)| (stop, BoardingQueue::new(waiting, |id| stats.boarding_ordinal(id))))
            .collect()
    };
    for (vehicle, at) in service {
        if let ServiceVehicle::Bus(bus) = vehicle {
            if let Some(leg) = transit.legs.get_mut(&bus) {
                leg.skipped.clear();
            }
            if at.retiring && at.remaining == 0 {
                vehicles.kill(bus);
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
}

/// The most waiting riders one tick of boarding looks at, over every stop.
const BOARDING_WORK_PER_TICK: usize = 2_048;

fn boarding_work_per_tick(agents: usize) -> usize {
    super::scale_passenger_budget(agents, BOARDING_WORK_PER_TICK)
}

/// Admits the riders waiting at the stops, one unit of work each, and leaves
/// the rest waiting for a later tick. A saturated tick rotates the first
/// line served using saved elapsed time. Each stop keeps its longest waiters.
/// Returns the work spent.
fn admit_boarders(
    queues: &mut BTreeMap<(LineID, StopID), Vec<(Tick, HumanID)>>,
    work: usize,
    now: Tick,
) -> usize {
    let total = queues.values().map(Vec::len).sum::<usize>();
    if total <= work {
        return total;
    }

    let mut stops = Vec::<(LineID, StopID)>::new();
    let mut line_starts = Vec::new();
    for (&key, waiting) in queues.iter() {
        if waiting.is_empty() {
            continue;
        }
        if stops.last().is_none_or(|&(line, _)| line != key.0) {
            line_starts.push(stops.len());
        }
        stops.push(key);
    }
    let line = (now.0 % line_starts.len() as u64) as usize;
    stops.rotate_left(line_starts[line]);
    let mut remaining = work;
    for stop in stops {
        let waiting = queues.get_mut(&stop).unwrap();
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
    let walk_pos = at.platform.map_or(transit.stops[at.stop].walk_pos, |pose| pose.boarding);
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

    use super::super::WAIT_NOT_STARTED;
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
        loop_fixture_at(TestCtx::new_fast(), Vec3::ZERO)
    }

    fn loop_fixture_at(mut ctx: TestCtx, offset: Vec3) -> (TestCtx, LineID) {
        ctx.build_roads(
            &[
                vec3(100.0, 100.0, 0.0),
                vec3(300.0, 100.0, 0.0),
                vec3(300.0, 300.0, 0.0),
                vec3(100.0, 300.0, 0.0),
                vec3(100.0, 100.0, 0.0),
            ]
            .map(|point| point + offset),
        );
        let stops = {
            let map = ctx.g.map();
            let lane = map
                .lanes()
                .values()
                .find(|lane| {
                    lane.kind == LaneKind::Driving
                        && lane
                            .points
                            .middle()
                            .xy()
                            .is_close(vec2(200.0, 100.0) + offset.xy(), 20.0)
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

    pub(in crate::map_dynamic) fn scale_s3_long_bus_line() -> (TestCtx, LineID) {
        let (mut ctx, line) = loop_fixture();
        let extra = {
            let transit = ctx.g.read::<Transit>();
            let first = transit.lines[line].stops[0];
            let Berth { lane, offset, .. } = transit.berths[&first];
            let map = ctx.g.map();
            let (pos, dir) = map.get(lane).unwrap().points.point_dir_along(offset + 10.0);
            WorldCommand::TransitAddStop { pos, dir: dir.xy() }
        };
        ctx.apply(&[extra]);
        let calls = ctx.g.read::<Transit>().stops.keys().collect::<Vec<_>>();
        assert_eq!(calls.len(), 3);
        let stops = calls.into_iter().cycle().take(super::super::MAX_LINE_STOPS).collect();
        ctx.apply(&[WorldCommand::TransitEditLine { line, stops }]);
        assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
        assert_eq!(ctx.g.read::<Transit>().lines[line].stops.len(), super::super::MAX_LINE_STOPS);
        (ctx, line)
    }

    fn long_bus_rider(board: u8, alight: u8, keep_plan: bool) {
        let (mut ctx, line) = scale_s3_long_bus_line();
        let home = ctx.build_house_near(vec2(200.0, 100.0));
        let rider = spawn_human(&mut ctx.g, home).unwrap();
        ctx.g.write::<BuildingInfos>().get_out(home, SoulID::Human(rider));
        let (bus, _) = start_routed_bus(&mut ctx, line, true);
        let (world, resources) = ctx.g.world_res();
        let now = elapsed_ticks(resources);
        let steps = {
            let transit = resources.read::<Transit>();
            let calls = &transit.lines[line].stops;
            let (stop, target) = (calls[usize::from(board)], calls[usize::from(alight)]);
            let steps = [
                RoutingStep::WaitAtStop { stop, line, since: now },
                RoutingStep::RideTransit { line, alight: target },
            ];
            resources.write::<super::super::JourneyStats>()
                .install_plan(rider, now, &steps, &transit, [Some((board, alight)), None]);
            steps
        };
        world.edit_human(rider, |human| {
            human.location = Location::Outside;
            human.router.set_test_route(Destination::Outside(vec3(200.0, 100.0, 0.0)), Vec::from(steps));
            assert!(Router::board(human, bus, resources));
            super::super::journey::record_board(
                resources, rider, &human.router, line, Money::new_bucks(1), now, Tick(0),
                super::super::journey::ServiceOccurrence {
                    vehicle: ServiceVehicle::Bus(bus), sequence: now.0, ordinal: board, scheduled_slot: None,
                },
            );
        });
        if !keep_plan {
            resources.write::<super::super::JourneyStats>().discard_plan(rider);
        }
        let bytes = ctx.g.encode_slot(crate::SnapshotRevision::new(1)).unwrap().into_snapshot_bytes();
        let loaded = Simulation::load_compressed_snapshot(&bytes, 16 * 1024 * 1024).unwrap();
        assert_eq!(loaded.get(rider).unwrap().location, Location::Transit(bus));
        assert_eq!(loaded.read::<super::super::JourneyStats>().line(line).boardings, 1);
    }

    #[test]
    fn scale_s3_maximum_bus_ride_round_trips() {
        long_bus_rider(0, 254, true);
    }

    #[test]
    fn scale_s3_maximum_bus_fare_ordinal_round_trips() {
        long_bus_rider(254, 253, false);
    }

    #[test]
    fn scale_s3_bus_routes_reject_when_shared_work_runs_out() {
        let (mut ctx, line) = scale_s3_long_bus_line();
        let stops = ctx.g.read::<Transit>().lines[line].stops.clone();
        let command = WorldCommand::TransitCreateLine { stops };
        let mut budget = crate::world_command::PrepareBudget::for_preview(1_000_000);
        assert_eq!(command.apply_in_batch(&mut ctx.g, BudgetCategory::Construction, &mut budget), None);
        let cost = 1_000_000 - *budget.road_work_remaining();
        let mut budget = crate::world_command::PrepareBudget::for_preview(cost.saturating_sub(1));
        let before = ctx.g.read::<Transit>().lines.len();
        assert_eq!(
            command.apply_in_batch(&mut ctx.g, BudgetCategory::Construction, &mut budget),
            Some(crate::world_command::Rejection::RoadWorkLimit),
        );
        assert_eq!(ctx.g.read::<Transit>().lines.len(), before);
    }

    #[test]
    fn scale_s3_bus_command_reserves_the_first_berth_query() {
        use crate::map::Lot;
        use crate::world_command::{PrepareBudget, Rejection};
        use geom::OBB;

        let (mut ctx, line) = loop_fixture();
        let (stops, first, parent) = {
            let transit = ctx.g.read::<Transit>();
            let stops = transit.lines[line].stops.clone();
            let first = transit.stops[stops[0]].pos;
            let parent = ctx.g.map().lanes()[transit.berths[&stops[0]].lane].parent;
            (stops, first, parent)
        };
        let create = WorldCommand::TransitCreateLine { stops: stops.clone() };
        let mut budget = PrepareBudget::for_preview(10_000);
        assert_eq!(create.apply_in_batch(&mut ctx.g, BudgetCategory::Construction, &mut budget), None);
        let clean_cost = 10_000 - *budget.road_work_remaining();
        {
            let mut map = ctx.g.map_mut();
            let shape = OBB::new(first.xy(), vec2(1.0, 0.0), 1.0, 1.0);
            // These lots share the query cells but never reach the road filter.
            for _ in 0..=clean_cost {
                Lot::insert(&mut map, parent, shape, first.z);
            }
        }

        let before = ctx.g.read::<Transit>().revision;
        let edit = WorldCommand::TransitEditLine { line, stops: stops.clone() };
        for command in [create, edit] {
            let mut budget = PrepareBudget::for_preview(clean_cost);
            assert_eq!(
                command.apply_in_batch(&mut ctx.g, BudgetCategory::Construction, &mut budget),
                Some(Rejection::RoadWorkLimit),
            );
            assert_eq!(*budget.road_work_remaining(), 0);
        }
        let transit = ctx.g.read::<Transit>();
        assert_eq!(transit.revision, before);
        assert_eq!(transit.lines[line].stops, stops);
        let mut work = clean_cost;
        assert!(matches!(
            super::super::bus_stop_with_work(&ctx.g.map(), &transit, stops[0], &mut work),
            Err(Rejection::RoadWorkLimit)
        ));
    }

    #[test]
    fn scale_s3_bus_line_commands_reserve_tiled_berth_validation() {
        use crate::map::{LandOwnership, LandTileId, OwnedTileRect, TileExtent, LAND_TILE_SIZE};
        use crate::world_command::{PrepareBudget, Rejection};

        let mut ctx = TestCtx::new_fast();
        ctx.g = Simulation::new_authored_flat(3, 0).unwrap();
        let (mut ctx, line) = loop_fixture_at(ctx, vec3(LAND_TILE_SIZE, LAND_TILE_SIZE, 0.0));
        let original = ctx.g.read::<Transit>().lines[line].stops.clone();
        let mut reversed = original.clone();
        reversed.reverse();
        let commands = [
            WorldCommand::TransitCreateLine {
                stops: original.clone(),
            },
            WorldCommand::TransitEditLine {
                line,
                stops: reversed.clone(),
            },
        ];
        let allowance = 10_000;
        let unrestricted_costs = commands.each_ref().map(|command| {
            let mut work = allowance;
            assert!(super::super::prepare_with_work(&ctx.g, command, &mut work).is_ok());
            allowance - work
        });
        let unrestricted_berth_cost = {
            let mut work = allowance;
            super::super::bus_stop_with_work(
                &ctx.g.map(),
                &ctx.g.read::<Transit>(),
                original[0],
                &mut work,
            )
            .unwrap();
            allowance - work
        };
        ctx.g.map_mut().install_land_ownership(
            LandOwnership::tiled(
                TileExtent { width: 3, height: 3 },
                OwnedTileRect {
                    origin: LandTileId { x: 1, y: 1 },
                    width: 1,
                    height: 1,
                },
                Default::default(),
            )
            .unwrap(),
        );

        let before = ctx.g.read::<Transit>().revision;
        for (command, cost) in commands.iter().zip(unrestricted_costs) {
            let mut budget = PrepareBudget::for_preview(cost);
            assert_eq!(
                command.apply_in_batch(&mut ctx.g, BudgetCategory::Construction, &mut budget),
                Some(Rejection::RoadWorkLimit),
            );
            let transit = ctx.g.read::<Transit>();
            assert_eq!(transit.revision, before);
            assert_eq!(transit.lines.len(), 1);
            assert_eq!(transit.lines[line].stops, original);
        }
        let mut work = unrestricted_berth_cost;
        assert!(matches!(
            super::super::bus_stop_with_work(
                &ctx.g.map(),
                &ctx.g.read::<Transit>(),
                original[0],
                &mut work,
            ),
            Err(Rejection::RoadWorkLimit)
        ));

        for command in commands {
            let mut budget = PrepareBudget::for_preview(allowance);
            assert_eq!(
                command.apply_in_batch(&mut ctx.g, BudgetCategory::Construction, &mut budget),
                None,
            );
        }
        let transit = ctx.g.read::<Transit>();
        assert!(transit.revision > before);
        assert_eq!(transit.lines.len(), 2);
        assert_eq!(transit.lines[line].stops, reversed);
    }

    #[test]
    fn scale_s3_bus_edit_reserves_nearby_egress_geometry() {
        use crate::world_command::{PrepareBudget, Rejection};

        let (mut ctx, line) = scale_s3_long_bus_line();
        let original = ctx.g.read::<Transit>().lines[line].stops.clone();
        let stops = original[..2].to_vec();
        let edit = WorldCommand::TransitEditLine { line, stops: stops.clone() };
        let mut work = 10_000;
        assert!(super::super::prepare_with_work(&ctx.g, &edit, &mut work).is_ok());
        let edit_cost = 10_000 - work;

        let home = ctx.build_house_near(vec2(200.0, 300.0));
        let rider = spawn_human(&mut ctx.g, home).unwrap();
        ctx.g.write::<BuildingInfos>().get_out(home, SoulID::Human(rider));
        let (position, expected, allowance) = {
            let mut map = ctx.g.map_mut();
            let position = vec3(200.0, 300.0, 0.0);
            let lane = map.nearest_lane(position, LaneKind::Walking, None).unwrap();
            let allowance = edit_cost + 2 + map.lanes().len();
            let points = &mut map.lanes[lane].points;
            let (start, end) = (points.first(), points.last());
            // Densify a sidewalk across the loop from the retained berths.
            let segments = allowance + 1;
            *points = geom::PolyLine3::new(
                (0..=segments)
                    .map(|index| start.lerp(end, index as f32 / segments as f32))
                    .collect(),
            );
            let expected = super::super::walkable_egress(&map, position);
            (position, expected, allowance)
        };
        ctx.g.world.edit_human(rider, |human| {
            human.location = Location::Outside;
            human.trans.pos = position;
            human.router.set_test_route(
                Destination::Outside(position),
                vec![RoutingStep::WaitAtStop { stop: original[2], line, since: Tick(0) }],
            );
        });

        let mut budget = PrepareBudget::for_preview(allowance);
        assert_eq!(
            edit.apply_in_batch(&mut ctx.g, BudgetCategory::Construction, &mut budget),
            Some(Rejection::RoadWorkLimit),
        );
        assert_eq!(*budget.road_work_remaining(), 0);
        assert_eq!(ctx.g.read::<Transit>().lines[line].stops, original);
        assert_eq!(ctx.g.get(rider).unwrap().trans.pos, position);

        let mut budget = PrepareBudget::for_preview(10_000);
        assert_eq!(edit.apply_in_batch(&mut ctx.g, BudgetCategory::Construction, &mut budget), None);
        assert_eq!(ctx.g.read::<Transit>().lines[line].stops, stops);
        assert_eq!(ctx.g.get(rider).unwrap().trans.pos, expected);
    }

    #[test]
    fn scale_s3_bus_edits_reject_when_human_scan_cannot_be_paid() {
        let (mut ctx, line) = scale_s3_long_bus_line();
        let home = ctx.build_house_near(vec2(200.0, 100.0));
        spawn_human(&mut ctx.g, home).unwrap();
        let original = ctx.g.read::<Transit>().lines[line].stops.clone();
        let stops = vec![original[0], original[1]];
        let create = WorldCommand::TransitCreateLine { stops: stops.clone() };
        let mut budget = crate::world_command::PrepareBudget::for_preview(10_000);
        assert_eq!(create.apply_in_batch(&mut ctx.g, BudgetCategory::Construction, &mut budget), None);
        let spent = 10_000 - *budget.road_work_remaining();
        let mut budget = crate::world_command::PrepareBudget::for_preview(spent);
        let edit = WorldCommand::TransitEditLine { line, stops };
        assert_eq!(
            edit.apply_in_batch(&mut ctx.g, BudgetCategory::Construction, &mut budget),
            Some(crate::world_command::Rejection::RoadWorkLimit),
        );
        assert_eq!(ctx.g.read::<Transit>().lines[line].stops, original);
    }

    #[test]
    fn scale_s3_bus_edit_installs_the_replacement_route() {
        let (mut ctx, line) = scale_s3_long_bus_line();
        let (bus, _) = start_routed_bus(&mut ctx, line, true);
        let stops = {
            let transit = ctx.g.read::<Transit>();
            let calls = &transit.lines[line].stops;
            vec![calls[0], calls[2]]
        };
        ctx.apply(&[WorldCommand::TransitEditLine { line, stops: stops.clone() }]);
        assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
        let transit = ctx.g.read::<Transit>();
        let run = &transit.runs[&bus];
        assert_eq!(run.next_stop_idx, 1);
        assert!(run.dwell_until.is_none());
        let target = transit.berths[&stops[1]].target();
        assert_eq!(ctx.g.world.vehicles[bus].it.target(), Some(target));
        assert!(ctx.g.world.vehicles[bus].it.get_route().is_some());
    }

    #[test]
    fn scale_s3_real_command_batch_uses_the_expanded_pool() {
        let (mut ctx, line) = scale_s3_long_bus_line();
        let home = ctx.build_house_near(vec2(200.0, 100.0));
        let resident = spawn_human(&mut ctx.g, home).unwrap();
        let template = Bincode::encode(ctx.g.get(resident).unwrap()).unwrap();
        for _ in 1..70_000 {
            ctx.g.world.humans.insert_with_key(|_| Bincode::decode(&template).unwrap());
        }
        let stops = ctx.g.read::<Transit>().lines[line].stops[..3].to_vec();
        ctx.apply(&[WorldCommand::TransitEditLine { line, stops: stops[..2].to_vec() }]);

        // Each edit removes a different call and must scan all 70,000
        // residents. Sixty scans alone exceed the former 4,194,304-unit pool.
        let commands = (0..60).map(|i| WorldCommand::TransitEditLine {
            line,
            stops: vec![stops[0], stops[if i % 2 == 0 { 2 } else { 1 }]],
        }).collect::<Vec<_>>();
        let mut old_pool = crate::world_command::PrepareBudget::for_preview(4_194_304);
        for command in &commands[..59] {
            assert_eq!(command.apply_in_batch(&mut ctx.g, BudgetCategory::Construction, &mut old_pool), None);
        }
        assert_eq!(
            commands[59].apply_in_batch(&mut ctx.g, BudgetCategory::Construction, &mut old_pool),
            Some(crate::world_command::Rejection::RoadWorkLimit),
        );
        ctx.apply(&[WorldCommand::TransitEditLine { line, stops: stops[..2].to_vec() }]);

        ctx.g.apply_commands(&commands);
        let outcomes = ctx.g.read::<CommandOutcomes>();
        assert!(outcomes.last.is_empty(), "{:?}", outcomes.last);
        assert_eq!(outcomes.accepted.len(), commands.len());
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

    fn reach_berth(world: &mut World, resources: &Resources, bus: VehicleID, now: Tick) {
        let vehicle = &mut world.vehicles[bus];
        vehicle.trans.pos =
            vehicle
                .it
                .update(vehicle.trans.pos, 1_000.0, now, 0, &resources.read::<Map>());
        assert!(vehicle.it.has_ended(0.0));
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
    fn scale_s3_boarding_serves_the_last_line_even_when_earlier_lines_fill_the_budget() {
        let mut humans = slotmapd::SlotMap::<crate::HumanID, ()>::with_key();
        let mut lines = slotmapd::SlotMap::<LineID, ()>::with_key();
        let mut stops = slotmapd::SlotMap::<StopID, ()>::with_key();
        let stop = stops.insert(());
        let first = lines.insert(());
        let last = lines.insert(());
        let work = boarding_work_per_tick(100_000);
        let mut queues = BTreeMap::from([
            ((first, stop), (0..work).map(|_| (Tick(0), humans.insert(()))).collect()),
            ((last, stop), vec![(Tick(0), humans.insert(()))]),
        ]);
        assert_eq!(admit_boarders(&mut queues, work, Tick(1)), work);
        assert_eq!(queues[&(last, stop)].len(), 1);
        assert!(work > 2_048);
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
        assert_eq!(admit_boarders(&mut queues, 60, Tick(0)), 60, "boarding spent more than its work");
        let mut kept: Vec<_> = queues[&(line, first)].iter().map(|&(since, _)| since.0).collect();
        kept.sort_unstable();
        assert_eq!(kept, (0..60).collect::<Vec<_>>(), "a cap kept riders who waited less");
        assert!(queues[&(line, second)].is_empty(), "the work ran out, but another stop was served");

        let mut queues = waiting.clone();
        assert_eq!(admit_boarders(&mut queues, 0, Tick(0)), 0);
        assert!(queues.values().all(Vec::is_empty));

        // Within the work, every waiter is admitted and charged for once.
        let mut queues = waiting;
        assert_eq!(admit_boarders(&mut queues, 1_000, Tick(0)), 150);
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
