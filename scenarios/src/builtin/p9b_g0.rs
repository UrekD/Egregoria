//! P9B-G0 scratch scenario (agent-docs P9B-SERVICES §4 and §15; not in `all`): candidate A, a truck
//! dwelling on a driving lane, measured on four geometries through the public simulation API.
//!
//! The geometries share one map, each in its own band: a straight two-way road, a one-way approach
//! into a T junction, two junctions joined by the shortest link the adopted anchor rule accepts, and
//! the exit lane of a four-arm roundabout. Each carries followers behind the stop (a platoon released
//! as the truck arrives) and cross traffic. The run is made twice in the same process: once with the
//! truck stopping for the longest dwell (`max_stop_dwell_s` = 90 s of game time) and once with a truck
//! that drives the same route without stopping; the comparison is relative by construction.
//!
//! The simulation-internal acceptance (candidate B, the metered curb reservation, edits and reloads
//! through the persisted stop state) lives in `simulation/src/tests/p9b_g0_truck_stop.rs`; this
//! scenario can only use what `simulation` exports, so it covers lane dwell only.

use crate::{Scenario, ScenarioCtx};
use geom::{vec3, Transform, Vec3};
use prototypes::{game_secs_to_ticks, Tick};
use simulation::map::{LaneID, LaneKind, LanePatternBuilder, Map, ProjectFilter, RoundaboutPolicy};
use simulation::map_dynamic::Itinerary;
use simulation::transportation::{
    spawn_driving_vehicle, TransportGrid, TransportationGroup, VehicleKind, VehicleState,
};
use simulation::utils::par_command_buffer::SimDrop;
use simulation::world_command::WorldCommand;
use simulation::{Simulation, SimulationOptions, VehicleID};
use std::collections::{BTreeMap, BTreeSet};

const OPTIONS: SimulationOptions = SimulationOptions {
    terrain_size: 2,
    save_replay: false,
    ..SimulationOptions::LEGACY
};

pub const SCENARIO: (Scenario, SimulationOptions) = (
    Scenario {
        name: "p9b_g0",
        run,
    },
    OPTIONS,
);

/// `max_stop_dwell_s`, validated ≤ 90 s of game time.
const DWELL: u64 = game_secs_to_ticks(90);
const TRUCK_LENGTH: f32 = 6.0;
const CLEARANCE: f32 = 8.0;
/// Cars that can queue during one dwell at the saturated discharge headway of 45 ticks, 6 m each.
const STORAGE: f32 = (DWELL.div_ceil(45)) as f32 * 6.0;
const WATCHDOG: u64 = 1_000;
const BODY_OVERLAP_TOLERANCE: f32 = 0.25;
const BODY_RADIUS: f32 = 1.0;
const WINDOW: u64 = 10_000;
const TRUCK_AT: u64 = 800;
const PLATOON: u32 = 5;
const THROUGHPUT_FLOOR: f64 = 0.85;
const SPAWN_CLEARANCE: f32 = 14.0;

#[derive(Clone, Copy)]
struct Anchor {
    lane: LaneID,
    offset: f32,
}

struct Stream {
    from: Anchor,
    to: Anchor,
    period: u64,
    platoon: u32,
    /// Released once when the truck is this close to its anchor.
    trigger: Option<f32>,
    follows: bool,
}

struct Layout {
    name: &'static str,
    anchor: Anchor,
    entry: Anchor,
    truck_exit: Anchor,
    streams: Vec<Stream>,
}

fn road(sim: &mut Simulation, points: &[Vec3], pattern: &simulation::map::LanePattern) {
    for pair in points.windows(2) {
        let (from, to) = {
            let map = sim.map();
            (
                map.project(pair[0], 0.0, ProjectFilter::INTER | ProjectFilter::ROAD),
                map.project(pair[1], 0.0, ProjectFilter::INTER | ProjectFilter::ROAD),
            )
        };
        sim.apply_commands([&WorldCommand::MapMakeConnection {
            from,
            to,
            inter: None,
            pat: pattern.clone(),
        }]);
    }
}

fn junction_at(map: &Map, at: Vec3) -> simulation::map::IntersectionID {
    map.intersections()
        .values()
        .find(|inter| inter.pos.xy().is_close(at.xy(), 0.5))
        .unwrap_or_else(|| panic!("no junction at {at:?}"))
        .id
}

fn lane_between(map: &Map, from: Vec3, to: Vec3) -> LaneID {
    let (src, dst) = (junction_at(map, from), junction_at(map, to));
    map.lanes()
        .values()
        .find(|lane| lane.kind == LaneKind::Driving && lane.src == src && lane.dst == dst)
        .unwrap_or_else(|| panic!("no driving lane {from:?} -> {to:?}"))
        .id
}

fn length(map: &Map, lane: LaneID) -> f32 {
    map.get(lane).unwrap().points.length()
}

fn at(lane: LaneID, offset: f32) -> Anchor {
    Anchor { lane, offset }
}

/// The dwell anchor for a door: the driving lane nearest to it, `truck length + clearance` from the
/// front end and `truck length + clearance + queue storage` from the rear end of the lane (§4
/// criterion 1 with the storage the first measured run showed it needs); `None` rejects the site.
fn dwell_anchor(map: &Map, door: Vec3) -> Option<Anchor> {
    let lane = map.nearest_lane(door, LaneKind::Driving, Some(40.0))?;
    let points = &map.get(lane)?.points;
    let m = TRUCK_LENGTH + CLEARANCE;
    let (rear, front) = (m + STORAGE, m);
    let len = points.length();
    (len >= rear + front).then(|| {
        let station = points.length_at_proj(points.project(door));
        at(lane, station.clamp(rear, len - front))
    })
}

fn door_beside(map: &Map, lane: LaneID, offset: f32) -> Vec3 {
    let l = map.get(lane).unwrap();
    let (p, dir) = l.points.point_dir_along(offset);
    let away = map
        .get(l.parent)
        .unwrap()
        .lanes_iter()
        .filter(|&(id, kind)| id != lane && kind == LaneKind::Driving)
        .map(|(id, _)| map.get(id).unwrap().points.project(p))
        .min_by(|a, b| a.distance2(p).total_cmp(&b.distance2(p)))
        .map_or_else(
            || dir.cross(Vec3::Z).normalize(),
            |other| (p - other).normalize(),
        );
    p + away * 9.0
}

fn truck_exit_after(map: &Map, anchor: Anchor) -> Anchor {
    at(
        anchor.lane,
        (anchor.offset + 40.0).min(length(map, anchor.lane) - 2.0),
    )
}

fn build(sim: &mut Simulation) -> Result<Vec<Layout>, String> {
    let pattern = LanePatternBuilder::new().build();
    let mut layouts = Vec::new();
    let periodic = |from, to, period| Stream {
        from,
        to,
        period,
        platoon: 1,
        trigger: None,
        follows: true,
    };
    let cross = |from, to, period| Stream {
        follows: false,
        ..periodic(from, to, period)
    };

    // 0: a straight two-way road.
    let (a, b) = (vec3(70.0, 50.0, 0.0), vec3(370.0, 50.0, 0.0));
    road(sim, &[a, b], &pattern);
    {
        let map = sim.map();
        let (lane, back) = (lane_between(&map, a, b), lane_between(&map, b, a));
        let door = door_beside(&map, lane, length(&map, lane) * 0.55);
        let anchor = dwell_anchor(&map, door).ok_or("straight: no anchor")?;
        let (entry, exit) = (at(lane, 6.0), at(lane, length(&map, lane) - 8.0));
        layouts.push(Layout {
            name: "straight",
            anchor,
            entry,
            truck_exit: truck_exit_after(&map, anchor),
            streams: vec![
                periodic(entry, exit, 150),
                cross(at(back, 6.0), at(back, length(&map, back) - 8.0), 120),
            ],
        });
    }

    // 1: a one-way approach into a T junction with a side street.
    let (a, b, c, d) = (
        vec3(70.0, 150.0, 0.0),
        vec3(250.0, 150.0, 0.0),
        vec3(430.0, 150.0, 0.0),
        vec3(250.0, 80.0, 0.0),
    );
    road(
        sim,
        &[a, b],
        &LanePatternBuilder::local_one_way(true).build(),
    );
    road(sim, &[b, c], &pattern);
    road(sim, &[d, b], &pattern);
    {
        let map = sim.map();
        let (lane, out, side) = (
            lane_between(&map, a, b),
            lane_between(&map, b, c),
            lane_between(&map, d, b),
        );
        let door = door_beside(&map, lane, length(&map, lane) * 0.5);
        let anchor = dwell_anchor(&map, door).ok_or("one_way: no anchor")?;
        let (entry, exit) = (at(lane, 6.0), at(out, length(&map, out) - 8.0));
        layouts.push(Layout {
            name: "one_way",
            anchor,
            entry,
            truck_exit: truck_exit_after(&map, anchor),
            streams: vec![
                periodic(entry, exit, 160),
                cross(at(side, length(&map, side) * 0.3), exit, 230),
            ],
        });
    }

    // 2: two junctions 86 m apart: the link is the shortest lane the anchor rule accepts.
    let y = 320.0;
    let (w, j1, j2, e) = (
        vec3(60.0, y, 0.0),
        vec3(200.0, y, 0.0),
        vec3(286.0, y, 0.0),
        vec3(470.0, y, 0.0),
    );
    road(sim, &[w, j1, j2, e], &pattern);
    for x in [j1.x, j2.x] {
        road(
            sim,
            &[
                vec3(x, y - 80.0, 0.0),
                vec3(x, y, 0.0),
                vec3(x, y + 80.0, 0.0),
            ],
            &pattern,
        );
    }
    {
        let map = sim.map();
        let (into, mid, out) = (
            lane_between(&map, w, j1),
            lane_between(&map, j1, j2),
            lane_between(&map, j2, e),
        );
        let door = door_beside(&map, mid, length(&map, mid) * 0.5);
        let anchor = dwell_anchor(&map, door).ok_or("junction_mouth: no anchor")?;
        let (entry, exit) = (at(into, 6.0), at(out, length(&map, out) - 8.0));
        let mut streams = vec![periodic(entry, exit, 200)];
        for (i, x) in [j1.x, j2.x].into_iter().enumerate() {
            let from = lane_between(&map, vec3(x, y - 80.0, 0.0), vec3(x, y, 0.0));
            let to = lane_between(&map, vec3(x, y, 0.0), vec3(x, y + 80.0, 0.0));
            streams.push(cross(
                at(from, length(&map, from) * 0.3),
                at(to, length(&map, to) - 6.0),
                260 + 40 * i as u64,
            ));
        }
        layouts.push(Layout {
            name: "junction_mouth",
            anchor,
            entry,
            truck_exit: at(out, 30.0),
            streams,
        });
    }

    // 3: the exit lane of a four-arm roundabout.
    let center = vec3(680.0, 300.0, 0.0);
    let ends: Vec<Vec3> = (0..4)
        .map(|arm| {
            let dir = geom::Radians::from_deg(90.0 * arm as f32).vec2();
            (center.xy() + dir * 155.0).z(0.0)
        })
        .collect();
    for &end in &ends {
        road(sim, &[center, end], &LanePatternBuilder::new().build());
    }
    {
        let mut map = sim.write::<Map>();
        let junction = junction_at(&map, center);
        map.update_intersection(junction, |inter| {
            inter.turn_policy.roundabout = Some(RoundaboutPolicy { radius: 20.0 })
        });
    }
    {
        let map = sim.map();
        let into: Vec<_> = ends
            .iter()
            .map(|&end| lane_between(&map, end, center))
            .collect();
        let out: Vec<_> = ends
            .iter()
            .map(|&end| lane_between(&map, center, end))
            .collect();
        let door = door_beside(&map, out[2], 8.0);
        let anchor = dwell_anchor(&map, door).ok_or("roundabout_exit: no anchor")?;
        let end = |lane: LaneID| at(lane, length(&map, lane) - 8.0);
        let entry = at(into[0], 6.0);
        let mut streams = vec![periodic(entry, end(out[2]), 150)];
        for (i, (from, to)) in [(1, 3), (3, 1), (2, 0)].into_iter().enumerate() {
            streams.push(cross(
                at(into[from], 6.0),
                end(out[to]),
                170 + 30 * i as u64,
            ));
        }
        layouts.push(Layout {
            name: "roundabout_exit",
            anchor,
            entry,
            truck_exit: truck_exit_after(&map, anchor),
            streams,
        });
    }

    // The platoon that builds the queue behind each stop.
    for layout in layouts.iter_mut() {
        let distance = {
            let map = sim.map();
            let pos = |a: Anchor| map.get(a.lane).unwrap().points.point_along(a.offset);
            pos(layout.entry).distance(pos(layout.anchor))
        };
        let to = layout.streams[0].to;
        layout.streams.push(Stream {
            from: layout.entry,
            to,
            period: u64::MAX / 4,
            platoon: PLATOON,
            trigger: Some(0.8 * distance + 4.0),
            follows: true,
        });
    }
    Ok(layouts)
}

// ---------------------------------------------------------------------------------------------
// The run
// ---------------------------------------------------------------------------------------------

#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
    Approach,
    Dwell(u64),
    Departing,
    Done,
}

struct Truck {
    id: VehicleID,
    phase: Phase,
    dwell_start: Option<u64>,
    dwell_end: Option<u64>,
}

#[derive(Default, Clone)]
struct Tally {
    completed_followers: u32,
    completed_cross: u32,
    queue: usize,
    discharge: Option<u64>,
    cohort: Option<BTreeSet<VehicleID>>,
    dwell: Option<(u64, u64)>,
    truck_done: bool,
    released: Option<u64>,
}

struct Outcome {
    tallies: Vec<Tally>,
    overlap: f32,
    stuck: usize,
    panics: usize,
}

fn spawn(sim: &mut Simulation, kind: VehicleKind, from: Anchor, to: Anchor) -> Option<VehicleID> {
    let (pos, dir, route) = {
        let map = sim.map();
        let (pos, dir) = map.get(from.lane)?.points.point_dir_along(from.offset);
        let route = Itinerary::route_to_lane(Tick(sim.get_tick()), pos, &map, to.lane, to.offset)?;
        (pos, dir, route)
    };
    let busy = {
        let map = sim.map();
        let lane = map.get(from.lane)?;
        let grid = sim.read::<TransportGrid>();
        let busy = grid
            .query_around(pos.xy(), SPAWN_CLEARANCE)
            .any(|(id, other)| {
                grid.get(id).is_some_and(|(_, state)| {
                    state.group == TransportationGroup::Vehicles
                        && (pos.z - state.height).abs() <= 5.0
                        && lane.points.project_dist2(other.z(pos.z)) < 2.5 * 2.5
                })
            });
        busy
    };
    if busy {
        return None;
    }
    let id = spawn_driving_vehicle(sim, kind, Transform::new_dir(pos, dir))?;
    let vehicle = &mut sim.world_mut_unchecked().vehicles[id];
    vehicle.it = route;
    vehicle.speed.0 = 7.0;
    Some(id)
}

fn deepest_overlap(sim: &Simulation) -> f32 {
    let bodies: Vec<_> = sim
        .world()
        .vehicles
        .values()
        .filter(|car| car.collider.is_some() && !car.vehicle.state.is_parked())
        .map(|car| {
            let half = (car.vehicle.kind.width() * 0.5 - BODY_RADIUS).max(0.0);
            let reach = car.trans.dir * half;
            (
                car.trans.pos.z,
                geom::Segment3::new(car.trans.pos - reach, car.trans.pos + reach).flatten(),
            )
        })
        .collect();
    let mut deepest = f32::MIN;
    for (i, (za, a)) in bodies.iter().enumerate() {
        for (zb, b) in &bodies[i + 1..] {
            if (za - zb).abs() <= 5.0 {
                deepest = deepest.max(2.0 * BODY_RADIUS - a.distance(b));
            }
        }
    }
    deepest.max(0.0)
}

fn along(map: &Map, lane: LaneID, pos: Vec3) -> f32 {
    let points = &map.get(lane).unwrap().points;
    points.length_at_proj(points.project(pos))
}

/// Runs every layout for `WINDOW` ticks in `ctx`, the truck stopping for `dwell` ticks (a dwell of
/// zero is the "fixture without the stop": the truck drives the same route and does not stop).
fn drive(
    ctx: &mut ScenarioCtx,
    layouts: &[Layout],
    stop: bool,
    release: &[Option<u64>],
) -> Outcome {
    let mut trucks: Vec<Option<Truck>> = layouts.iter().map(|_| None).collect();
    let mut next_due: Vec<Vec<u64>> = layouts
        .iter()
        .map(|l| {
            l.streams
                .iter()
                .map(|s| if s.trigger.is_some() { u64::MAX } else { 20 })
                .collect()
        })
        .collect();
    let mut pending: Vec<Vec<(usize, f32)>> = layouts.iter().map(|_| Vec::new()).collect();
    let mut live: BTreeMap<VehicleID, (usize, usize, Vec3)> = BTreeMap::new();
    let mut standing: BTreeMap<VehicleID, (Vec3, u64)> = BTreeMap::new();
    let mut stuck = BTreeSet::new();
    let mut panicked = BTreeSet::new();
    let mut tallies = vec![Tally::default(); layouts.len()];
    let mut overlap = 0.0f32;

    for _ in 0..WINDOW {
        let tick = ctx.sim.get_tick();
        for (g, layout) in layouts.iter().enumerate() {
            // The truck: sent at TRUCK_AT, drives to the anchor (or past it, when not stopping).
            if trucks[g].is_none() && tick >= TRUCK_AT {
                let target = if stop {
                    layout.anchor
                } else {
                    layout.truck_exit
                };
                if let Some(id) = spawn(&mut ctx.sim, VehicleKind::Truck, layout.entry, target) {
                    trucks[g] = Some(Truck {
                        id,
                        phase: Phase::Approach,
                        dwell_start: None,
                        dwell_end: None,
                    });
                }
            }
            if let Some(truck) = &mut trucks[g] {
                step_truck(ctx, layout, truck, stop, tick, &mut tallies[g]);
            }
            // Streams released by the truck's approach (or, without a stop, at the same tick).
            for (i, stream) in layout.streams.iter().enumerate() {
                let Some(lead) = stream.trigger else { continue };
                if next_due[g][i] != u64::MAX {
                    continue;
                }
                let near = trucks[g].as_ref().is_some_and(|truck| {
                    let map = ctx.sim.map();
                    ctx.sim.world().vehicles.get(truck.id).is_some_and(|car| {
                        let anchor = map
                            .get(layout.anchor.lane)
                            .unwrap()
                            .points
                            .point_along(layout.anchor.offset);
                        car.trans.pos.is_close(anchor, lead)
                    })
                });
                let due = release[g].is_some_and(|at| tick == at);
                if (stop && near && tallies[g].released.is_none()) || (!stop && due) {
                    next_due[g][i] = tick;
                    tallies[g].released.get_or_insert(tick);
                }
            }
            for (i, stream) in layout.streams.iter().enumerate() {
                if tick >= next_due[g][i] && next_due[g][i] != u64::MAX {
                    let room = ctx.sim.map().get(stream.from.lane).unwrap().points.length();
                    for car in 0..stream.platoon {
                        let offset = stream.from.offset + car as f32 * 14.0;
                        if offset < room - 20.0 {
                            pending[g].push((i, offset));
                        }
                    }
                    next_due[g][i] = if stream.trigger.is_some() {
                        u64::MAX - 1
                    } else {
                        next_due[g][i] + stream.period
                    };
                }
            }
            let mut keep = Vec::new();
            for (i, offset) in std::mem::take(&mut pending[g]) {
                let stream = &layout.streams[i];
                match spawn(
                    &mut ctx.sim,
                    VehicleKind::Car,
                    at(stream.from.lane, offset),
                    stream.to,
                ) {
                    Some(id) => {
                        let to = {
                            let map = ctx.sim.map();
                            map.get(stream.to.lane)
                                .unwrap()
                                .points
                                .point_along(stream.to.offset)
                        };
                        let pos = ctx.sim.world().vehicles[id].trans.pos;
                        live.insert(id, (g, i, to));
                        standing.insert(id, (pos, tick));
                    }
                    None => keep.push((i, offset)),
                }
            }
            pending[g] = keep;
        }

        ctx.run_ticks(1);
        let tick = ctx.sim.get_tick();

        // Completions.
        let done: Vec<_> = live
            .iter()
            .filter(|(&id, (_, _, to))| {
                ctx.sim.world().vehicles.get(id).is_some_and(|car| {
                    car.it.get_point().is_none() && car.trans.pos.is_close(*to, 15.0)
                })
            })
            .map(|(&id, &(g, i, _))| (id, g, i))
            .collect();
        for (id, g, i) in done {
            live.remove(&id);
            standing.remove(&id);
            if layouts[g].streams[i].follows {
                tallies[g].completed_followers += 1;
            } else {
                tallies[g].completed_cross += 1;
            }
            let car = ctx.sim.world_mut_unchecked().vehicles.remove(id);
            if let Some(car) = car {
                car.sim_drop(id, &mut ctx.sim);
            }
        }
        overlap = overlap.max(deepest_overlap(&ctx.sim));
        for (&id, &(g, i, _)) in &live {
            let car = &ctx.sim.world().vehicles[id];
            let entry = standing.entry(id).or_insert((car.trans.pos, tick));
            if !car.trans.pos.is_close(entry.0, 0.5) {
                *entry = (car.trans.pos, tick);
            }
            if tick - entry.1 > WATCHDOG {
                stuck.insert(id);
            }
            if matches!(car.vehicle.state, VehicleState::Panicking(_)) {
                panicked.insert(id);
            }
            let _ = (g, i);
        }
        // Queue and its discharge after the dwell.
        for (g, layout) in layouts.iter().enumerate() {
            let (Some((_, end)), None) = (tallies[g].dwell, tallies[g].discharge) else {
                continue;
            };
            let map = ctx.sim.map();
            let passed = |id: &VehicleID| {
                ctx.sim.world().vehicles.get(*id).is_none_or(|car| {
                    along(&map, layout.anchor.lane, car.trans.pos) > layout.anchor.offset + 1.0
                        || !live.contains_key(id)
                })
            };
            if tick >= end && tallies[g].cohort.is_none() {
                let cohort: BTreeSet<VehicleID> = live
                    .iter()
                    .filter(|(&id, &(lg, i, _))| {
                        lg == g
                            && layout.streams[i].follows
                            && ctx.sim.world().vehicles.get(id).is_some_and(|car| {
                                car.speed.0.abs() < 0.2
                                    && car.it.get_travers().is_some_and(|step| {
                                        step.kind
                                            == simulation::map::TraverseKind::Lane(
                                                layout.anchor.lane,
                                            )
                                    })
                                    && along(&map, layout.anchor.lane, car.trans.pos)
                                        <= layout.anchor.offset + 1.0
                            })
                    })
                    .map(|(&id, _)| id)
                    .collect();
                tallies[g].queue = cohort.len();
                tallies[g].cohort = Some(cohort);
            }
            if tick >= end {
                if let Some(cohort) = &tallies[g].cohort {
                    if cohort.iter().all(passed) {
                        tallies[g].discharge = Some(tick - end);
                    }
                }
            }
        }
    }
    Outcome {
        tallies,
        overlap,
        stuck: stuck.len(),
        panics: panicked.len(),
    }
}

fn step_truck(
    ctx: &mut ScenarioCtx,
    layout: &Layout,
    truck: &mut Truck,
    stop: bool,
    tick: u64,
    tally: &mut Tally,
) {
    if truck.phase == Phase::Done {
        return;
    }
    let Some(car) = ctx.sim.world().vehicles.get(truck.id) else {
        truck.phase = Phase::Done;
        return;
    };
    let ended = car.it.get_point().is_none() && matches!(car.vehicle.state, VehicleState::Driving);
    let pos = car.trans.pos;
    let target = if stop {
        layout.anchor
    } else {
        layout.truck_exit
    };
    let at_target = {
        let map = ctx.sim.map();
        pos.is_close(
            map.get(target.lane)
                .unwrap()
                .points
                .point_along(target.offset),
            1.5,
        )
    };
    match truck.phase {
        Phase::Approach if ended && at_target => {
            if stop {
                truck.dwell_start = Some(tick);
                truck.phase = Phase::Dwell(tick + DWELL);
            } else {
                finish(ctx, truck, tick, tally);
            }
        }
        Phase::Dwell(until) if tick >= until => {
            truck.dwell_end = Some(tick);
            tally.dwell = truck.dwell_start.zip(truck.dwell_end);
            let route = {
                let map = ctx.sim.map();
                Itinerary::route_to_lane(
                    Tick(tick),
                    pos,
                    &map,
                    layout.truck_exit.lane,
                    layout.truck_exit.offset,
                )
            };
            match route {
                Some(route) => {
                    ctx.sim.world_mut_unchecked().vehicles[truck.id].it = route;
                    truck.phase = Phase::Departing;
                }
                None => finish(ctx, truck, tick, tally),
            }
        }
        Phase::Departing if ended => finish(ctx, truck, tick, tally),
        _ => {}
    }
}

fn finish(ctx: &mut ScenarioCtx, truck: &mut Truck, _tick: u64, tally: &mut Tally) {
    truck.phase = Phase::Done;
    tally.truck_done = true;
    if let Some(car) = ctx.sim.world_mut_unchecked().vehicles.remove(truck.id) {
        car.sim_drop(truck.id, &mut ctx.sim);
    }
}

fn run(ctx: &mut ScenarioCtx) -> Result<(), String> {
    // The "without the stop" fixture is a second world built the same way.
    let mut control = ScenarioCtx::new(OPTIONS);
    let layouts = build(&mut ctx.sim)?;
    let control_layouts = build(&mut control.sim)?;
    let with = drive(ctx, &layouts, true, &vec![None; layouts.len()]);
    let release: Vec<_> = with.tallies.iter().map(|t| t.released).collect();
    let without = drive(&mut control, &control_layouts, false, &release);

    let mut problems = Vec::new();
    if with.overlap > BODY_OVERLAP_TOLERANCE {
        problems.push(format!(
            "two bodies sank {:.2} m into each other",
            with.overlap
        ));
    }
    if with.stuck > 0 || with.panics > 0 {
        problems.push(format!("{} stuck, {} gridlocked", with.stuck, with.panics));
    }
    if without.stuck > 0 || without.panics > 0 || without.overlap > BODY_OVERLAP_TOLERANCE {
        problems.push("the fixture without the stop is not clean".into());
    }
    for (g, layout) in layouts.iter().enumerate() {
        let (w, c) = (&with.tallies[g], &without.tallies[g]);
        let ratio = f64::from(w.completed_followers) / f64::from(c.completed_followers.max(1));
        let cross = f64::from(w.completed_cross) / f64::from(c.completed_cross.max(1));
        let k = w.discharge.map(|d| d as f64 / DWELL as f64);
        println!(
            "p9b_g0 {}: followers {}/{} ({ratio:.2}) cross {}/{} ({cross:.2}) queue {} discharge {:?} (k={}) dwell {:?} truck_done {}",
            layout.name,
            w.completed_followers,
            c.completed_followers,
            w.completed_cross,
            c.completed_cross,
            w.queue,
            w.discharge,
            k.map_or("-".to_string(), |k| format!("{k:.2}")),
            w.dwell,
            w.truck_done,
        );
        if w.dwell.is_none_or(|(start, end)| end - start < DWELL) {
            problems.push(format!(
                "{}: the truck did not dwell the full {DWELL} ticks",
                layout.name
            ));
        }
        if !w.truck_done {
            problems.push(format!(
                "{}: the truck never finished its stop",
                layout.name
            ));
        }
        if ratio < THROUGHPUT_FLOOR || cross < THROUGHPUT_FLOOR {
            problems.push(format!(
                "{}: throughput fell to {ratio:.2} / {cross:.2} of the run without the stop",
                layout.name
            ));
        }
        if w.discharge.is_none() {
            problems.push(format!("{}: the queue never discharged", layout.name));
        }
    }
    ctx.sample("p9b_g0");
    if problems.is_empty() {
        Ok(())
    } else {
        Err(problems.join("; "))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ensure_repo_root_cwd;

    /// The scratch scenario is not in `all`: it runs here, twice, and the two runs must end in the
    /// same world.
    #[test]
    fn p9b_g0_lane_dwell_acceptance_runs_clean_and_deterministically() {
        ensure_repo_root_cwd();
        let hashes = || {
            let mut ctx = ScenarioCtx::new(OPTIONS);
            run(&mut ctx).unwrap_or_else(|error| panic!("{error}"));
            ctx.sim.hashes()
        };
        assert_eq!(hashes(), hashes());
    }
}
