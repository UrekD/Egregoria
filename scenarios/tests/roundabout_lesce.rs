//! A saturated replay of the roundabouts in the Lesce import (rings the road tool builds,
//! when the import has none of its own to measure): every approach lane
//! of a ring is fed from far up its road faster than the ring can take cars, and
//! the entries onto the ring are timed. A measurement, not a gate: it needs the
//! release extract unpacked, and builds the whole town. EGR_LESCE_PERIOD sets the
//! ticks between the cars put on each approach (25 saturates it), EGR_LESCE_TICKS
//! the length of the run.
//!
//!     gzip -dc scripts/osm/release/lesce.json.gz > /var/tmp/egr/lesce.json
//!     EGR_LESCE_JSON=/var/tmp/egr/lesce.json cargo test --locked --release -p scenarios \
//!         --test roundabout_lesce -- --ignored --nocapture

use geom::{Transform, Vec2};
use prototypes::{Tick, TICKS_PER_HOUR};
use scenarios::osm_city::{normalize, read_overpass, LESCE_BOUNDS};
use simulation::map::{IntersectionID, LaneID, LaneKind, LotLayout, RoundaboutPolicy};
use simulation::map_dynamic::Itinerary;
use simulation::transportation::{spawn_driving_vehicle, VehicleKind};
use simulation::world_command::WorldCommand;
use simulation::{MapPreset, NewGameOptions, Simulation, VehicleID};
use std::collections::BTreeMap;

/// Metres of road a car is fed in at before the ring.
const FEED_DISTANCE: f32 = 70.0;
/// Metres of clear road a car needs around the spot it is put on the road.
const FEED_CLEARANCE: f32 = 12.0;
const TICKS: u64 = 6_000;
/// Past this distance from the ring's centre, in metres beyond its radius, a car
/// is still held at its line; inside it, it is rolling through its entry.
const HOLD_LINE: f32 = 4.6;

struct Arm {
    road: usize,
    inbound: LaneID,
    outbound: LaneID,
}

/// How many rings of the size the road tool builds the measurement runs on.
const COMPLIANT_RINGS: usize = 2;

/// The extract's own ring is 7.9 m round four arms, below the least radius the road
/// tool builds for them, so it loads as an ordinary junction and there is nothing to
/// time. Ask the road tool for rings at the junctions with the most arms, as a player
/// would, and keep the ones it accepts and that come out as rings.
fn build_compliant_rings(sim: &mut Simulation) -> usize {
    let mut candidates: Vec<_> = {
        let map = sim.map();
        map.intersections()
            .values()
            .filter(|junction| junction.roads.len() >= 3 && !junction.is_roundabout())
            .map(|junction| (std::cmp::Reverse(junction.roads.len()), junction.id))
            .collect()
    };
    candidates.sort();
    let mut built = 0;
    for (_, id) in candidates {
        let command = {
            let map = sim.map();
            let junction = map.get(id).unwrap();
            let Some(least) = RoundaboutPolicy::min_radius(junction.roads.len()) else {
                continue;
            };
            let mut turn = junction.turn_policy;
            turn.roundabout = Some(RoundaboutPolicy {
                radius: least.max(20.0),
            });
            WorldCommand::MapUpdateIntersectionPolicy {
                inter: id,
                turn,
                light: junction.light_policy,
            }
        };
        if command.preview(sim).is_err() {
            continue;
        }
        sim.apply_commands([&command]);
        if sim
            .map()
            .get(id)
            .is_some_and(|junction| junction.roundabout_geometry().is_some())
        {
            eprintln!("BUILT a ring at {id:?}");
            built += 1;
            if built == COMPLIANT_RINGS {
                break;
            }
        }
    }
    built
}

#[test]
#[ignore = "measurement: needs EGR_LESCE_JSON, the unpacked release extract"]
fn lesce_roundabouts_admit_arms_side_by_side_when_saturated() {
    scenarios::ensure_repo_root_cwd();
    simulation::init::init();
    let path = std::env::var("EGR_LESCE_JSON").expect("EGR_LESCE_JSON names the unpacked extract");
    let bytes = std::fs::read(path).unwrap();
    let normalized = normalize(read_overpass(bytes.as_slice()).unwrap(), LESCE_BOUNDS).unwrap();
    let options = NewGameOptions {
        preset: MapPreset::Flat,
        seed: 42,
        terrain_chunks: 16,
        starting_money_bucks: 1_000_000,
        progression: simulation::economy::progression::ProgressionMode::FreeBuild,
        lot_layout: LotLayout::Varied,
        land_mode: Default::default(),
        ..NewGameOptions::default()
    };
    let (mut sim, _) = Simulation::from_imported_city(&normalized.city, &options).unwrap();
    let working_rings = sim
        .map()
        .intersections()
        .values()
        .filter(|junction| junction.roundabout_geometry().is_some())
        .count();
    if working_rings == 0 {
        assert!(
            build_compliant_rings(&mut sim) > 0,
            "the road tool accepted no ring anywhere in the extract"
        );
    }

    let rings: Vec<(IntersectionID, Vec2, f32, Vec<Arm>)> = {
        let map = sim.map();
        map.intersections()
            .values()
            .filter(|junction| junction.is_roundabout())
            .filter_map(|junction| {
                let ring = junction.roundabout_geometry()?;
                let arms: Vec<Arm> = junction
                    .roads
                    .iter()
                    .enumerate()
                    .filter_map(|(road, &id)| {
                        let road_ref = map.get(id)?;
                        let driving = |lanes: &[(LaneID, LaneKind)]| {
                            lanes
                                .iter()
                                .find(|(_, kind)| *kind == LaneKind::Driving)
                                .map(|&(lane, _)| lane)
                        };
                        Some(Arm {
                            road,
                            inbound: driving(road_ref.incoming_lanes_to(junction.id))?,
                            outbound: driving(road_ref.outgoing_lanes_from(junction.id))?,
                        })
                    })
                    .collect();
                (arms.len() >= 3).then(|| (junction.id, ring.center.xy(), ring.radius, arms))
            })
            .collect()
    };
    {
        let map = sim.map();
        for junction in map.intersections().values().filter(|j| j.is_roundabout()) {
            eprintln!(
                "FOUND roundabout {:?}: {} roads, ring {:?}",
                junction.id,
                junction.roads.len(),
                junction.roundabout_geometry().map(|ring| ring.radius)
            );
        }
    }
    assert!(!rings.is_empty(), "no roundabout with three driving arms");
    // Ticks between the cars put on each approach; 25 keeps every lane saturated.
    let period: u64 = std::env::var("EGR_LESCE_PERIOD")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(25);
    let ticks: u64 = std::env::var("EGR_LESCE_TICKS")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(TICKS);

    for (junction, center, radius, arms) in rings {
        eprintln!(
            "ROUNDABOUT {junction:?} radius {radius:.1} at {:.0},{:.0}: {} arms",
            center.x,
            center.y,
            arms.len()
        );
        // The roads leading in, and where each car is headed: the exit two arms on.
        let feeds: Vec<(LaneID, LaneID, f32)> = {
            let map = sim.map();
            arms.iter()
                .enumerate()
                .map(|(i, arm)| {
                    let exit = &arms[(i + 2) % arms.len()];
                    let lane = map.get(arm.inbound).unwrap();
                    let length = lane.points.length();
                    (arm.inbound, exit.outbound, (length - FEED_DISTANCE).max(2.0))
                })
                .collect()
        };
        let mut schedule = Simulation::schedule();
        let mut cars: BTreeMap<VehicleID, usize> = BTreeMap::new();
        let mut rolling: BTreeMap<VehicleID, usize> = BTreeMap::new();
        let mut entered: Vec<(u64, usize)> = Vec::new();
        let (mut entry_ticks, mut side_by_side_ticks) = (0u64, 0u64);
        let mut arrived = 0usize;
        let mut fed = vec![0usize; arms.len()];
        for tick in 0..ticks {
            if tick % period == 0 {
                for (arm, &(inbound, exit, offset)) in feeds.iter().enumerate() {
                    let (start, direction) = {
                        let map = sim.map();
                        map.get(inbound).unwrap().points.point_dir_along(offset)
                    };
                    let crowded = sim.world().vehicles.values().any(|other| {
                        other.trans.pos.xy().is_close(start.xy(), FEED_CLEARANCE)
                    });
                    if crowded {
                        continue;
                    }
                    let Some(id) = spawn_driving_vehicle(
                        &mut sim,
                        VehicleKind::Car,
                        Transform::new_dir(start, direction),
                    ) else {
                        continue;
                    };
                    let target = {
                        let map = sim.map();
                        let exit_length = map.get(exit).unwrap().points.length();
                        Itinerary::route_to_lane(
                            Tick(sim.get_tick()),
                            start,
                            &map,
                            exit,
                            (exit_length * 0.5).min(40.0),
                        )
                    };
                    let Some(it) = target else {
                        sim.world_mut_unchecked().vehicles.remove(id);
                        continue;
                    };
                    let world = sim.world_mut_unchecked();
                    world.vehicles[id].it = it;
                    world.vehicles[id].speed.0 = 8.0;
                    cars.insert(id, arm);
                    fed[arm] += 1;
                }
            }
            sim.tick(&mut schedule, &[]);

            // Who is rolling through the entry now: past the hold line and not yet
            // on the ring's own lane.
            let mut now = BTreeMap::new();
            {
                for (&id, &arm) in &cars {
                    let Some(car) = sim.world().vehicles.get(id) else {
                        continue;
                    };
                    let Some(step) = car.it.get_travers() else {
                        continue;
                    };
                    let simulation::map::TraverseKind::Turn(turn) = step.kind else {
                        continue;
                    };
                    if turn.parent != junction {
                        continue;
                    }
                    let half = car.vehicle.kind.width() * 0.5 - 1.0;
                    let nose = (car.trans.pos + car.trans.dir * half).xy().distance(center);
                    let middle = car.trans.pos.xy().distance(center);
                    if nose < radius + HOLD_LINE && middle > radius + 1.5 && car.speed.0 > 1.0 {
                        now.insert(id, arm);
                    }
                }
            }
            for (&id, &arm) in &now {
                if !rolling.contains_key(&id) {
                    entered.push((tick, arm));
                }
            }
            if !now.is_empty() {
                entry_ticks += 1;
                let first = *now.values().next().unwrap();
                if now.values().any(|&arm| arm != first) {
                    side_by_side_ticks += 1;
                }
            }
            rolling = now;

            let finished: Vec<VehicleID> = cars
                .keys()
                .copied()
                .filter(|&id| {
                    sim.world()
                        .vehicles
                        .get(id)
                        .is_none_or(|car| car.it.get_point().is_none())
                })
                .collect();
            for id in finished {
                cars.remove(&id);
                arrived += 1;
                if sim.world().vehicles.get(id).is_some() {
                    sim.world_mut_unchecked().vehicles.remove(id);
                }
            }
        }

        let headways = |entries: &[u64]| -> (f64, u64, u64) {
            let gaps: Vec<u64> = entries.windows(2).map(|pair| pair[1] - pair[0]).collect();
            if gaps.is_empty() {
                return (0.0, 0, 0);
            }
            let mean = gaps.iter().sum::<u64>() as f64 / gaps.len() as f64;
            let mut sorted = gaps.clone();
            sorted.sort_unstable();
            (mean, sorted[0], sorted[sorted.len() / 2])
        };
        let all: Vec<u64> = entered.iter().map(|&(tick, _)| tick).collect();
        let (mean, least, median) = headways(&all);
        eprintln!(
            "  entries {}, {:.0} cars/game-hour onto the ring; headway mean {mean:.0} min {least} median {median} ticks",
            all.len(),
            all.len() as f64 * TICKS_PER_HOUR as f64 / ticks as f64
        );
        for arm in 0..arms.len() {
            let own: Vec<u64> = entered
                .iter()
                .filter(|&&(_, who)| who == arm)
                .map(|&(tick, _)| tick)
                .collect();
            let (mean, least, median) = headways(&own);
            eprintln!(
                "  arm {arm} (road {}): {} entries, headway mean {mean:.0} min {least} median {median}",
                arms[arm].road,
                own.len()
            );
        }
        eprintln!(
            "  ticks with a car rolling through an entry: {entry_ticks}; of those, cars from two arms at once: {side_by_side_ticks} ({:.0}%); {arrived} cars through; fed per arm {fed:?}; {} still on the road",
            100.0 * side_by_side_ticks as f64 / entry_ticks.max(1) as f64,
            cars.len()
        );
        eprintln!(
            "  wait cycles at the end: {:?}",
            simulation::transportation::road::movement_cycles_at_cutoff(&sim)
        );
        for &id in cars.keys() {
            let car = &sim.world().vehicles[id];
            eprintln!(
                "  left on the road: {id:?} at {:.0},{:.0} ({:.0} m from the ring) speed {:.1} on {:?}, held by {:?}",
                car.trans.pos.x,
                car.trans.pos.y,
                car.trans.pos.xy().distance(center),
                car.speed.0,
                car.it.get_travers().map(|step| step.kind),
                simulation::transportation::road::vehicle_hold_reason(&sim, &sim.map(), id)
            );
        }
        assert!(!all.is_empty(), "nothing entered the ring");
    }
}
