use crate::map::road_edit::{preview_road_upgrade, road_edit_stamp, RoadUpgrade};
use crate::map::{
    LaneID, LaneKind, LanePattern, LanePatternBuilder, Map, MapProject, ProjectKind, RoadID,
    TurnID, TurnKind,
};
use crate::map_dynamic::transit::{resolve_stop_for_kind, TramTransit};
use crate::map_dynamic::Itinerary;
use crate::transportation::tram_footprint::{Footprint, TurnPath};
use crate::transportation::tram_grant::{self, ClaimState, Sweep, TramGrants, PENDING_MAX_TICKS};
use crate::transportation::{
    footprint, footprints_overlap, spawn_driving_vehicle, spawn_driving_vehicle_on_route,
    TransportGrid, TransportState,
    TransportationGroup, VehicleKind,
};
use crate::utils::replay::{replay_version, ReplayJson};
use crate::world_command::{CommandOutcomes, PrepareBudget, Rejection, WorldCommand};
use crate::{
    Replay, Simulation, SimulationDeser, SimulationSer, SnapshotSchema, MAX_SNAPSHOT_BYTES,
    PRE_TRAM_IDENTITIES, PRE_TRAM_VERSION,
};
use common::saveload::{Bincode, CompressedBincode, Encoder, SnapshotRevision};
use geom::{vec2, vec3, Transform, Vec2, Vec3};
use prototypes::Tick;

fn flat() -> Simulation {
    super::init_test_simulation();
    Simulation::new_authored_flat(2, 6042).unwrap()
}

fn ground(x: f32, y: f32) -> MapProject {
    MapProject::ground(vec3(x, y, 0.0))
}

fn connect(sim: &mut Simulation, from: MapProject, to: MapProject, pat: LanePattern) -> RoadID {
    let before: std::collections::BTreeSet<_> = sim.map().roads().keys().collect();
    sim.apply_commands([&WorldCommand::MapMakeConnection {
        from,
        to,
        inter: None,
        pat,
    }]);
    let outcomes = sim.read::<CommandOutcomes>();
    assert_eq!(outcomes.accepted, [0], "{:?}", outcomes.last);
    let map = sim.map();
    let mut created = map.roads().keys().filter(|id| !before.contains(id));
    let road = created.next().expect("new connection road");
    assert!(
        created.next().is_none(),
        "simple fixture build created multiple roads"
    );
    road
}

fn tram_junction(lights: bool, merge: bool) -> (Simulation, TurnID) {
    tram_junction_with_walkways(lights, merge, false)
}

fn tram_junction_with_walkways(lights: bool, merge: bool, walkways: bool) -> (Simulation, TurnID) {
    use crate::map::{RoadSegmentKind, SmallRoadPreset};

    let sim = flat();
    let turn = {
        let mut map = sim.map_mut();
        let mut point = |x, y| {
            let at = vec2(x, y);
            let z = map.environment().height(at).unwrap();
            map.add_intersection(at.z(z))
        };
        let west = point(100.0, 400.0);
        let joint = point(400.0, 400.0);
        let east = point(700.0, 400.0);
        let side_arms = lights.then(|| [point(400.0, 680.0), point(400.0, 120.0)]);
        let footpaths = walkways.then(|| [point(400.0, 500.0), point(400.0, 300.0)]);
        let west_road = map
            .connect(
                west,
                joint,
                &LanePattern::tram(if merge { 2 } else { 1 }),
                RoadSegmentKind::Straight,
            )
            .expect("west tram arm");
        let east_road = map
            .connect(
                joint,
                east,
                &LanePattern::tram(1),
                RoadSegmentKind::Straight,
            )
            .expect("east tram arm");
        if let Some(arms) = side_arms {
            for arm in arms {
                map.connect(
                    joint,
                    arm,
                    &LanePatternBuilder::new().parking(false).build(),
                    RoadSegmentKind::Straight,
                )
                .expect("crossing road arm");
            }
        }
        if let Some(paths) = footpaths {
            for path in paths {
                map.connect(
                    joint, path, &SmallRoadPreset::WalkingPath.lane_pattern(),
                    RoadSegmentKind::Straight,
                ).expect("junction walking path");
            }
        }
        for endpoint in [west, east]
            .into_iter()
            .chain(side_arms.into_iter().flatten())
            .chain(footpaths.into_iter().flatten())
        {
            map.try_update_intersection(endpoint, |_| {}).unwrap();
        }
        map.try_update_intersection(joint, |_| {}).unwrap();
        let mut turns = map.intersections()[joint].turns();
        turns
            .find(|turn| {
                turn.kind == TurnKind::Tram
                    && map.lanes()[turn.id.src].parent == west_road
                    && map.lanes()[turn.id.dst].parent == east_road
            })
            .unwrap_or_else(|| {
                panic!(
                    "tram through movement missing at {joint:?}, arms={:?}, turns={:?}",
                    map.intersections()[joint].roads,
                    map.intersections()[joint]
                        .turns()
                        .map(|turn| (turn.id, turn.kind))
                        .collect::<Vec<_>>()
                )
            })
            .id
    };
    (sim, turn)
}

fn state(radius: f32, dir: Vec2, height: f32) -> TransportState {
    TransportState {
        radius,
        dir,
        height,
        group: TransportationGroup::Vehicles,
        ..Default::default()
    }
}

#[test]
fn s1_single_handle_and_tight_curve() {
    let mut sim = flat();
    let car_radius = VehicleKind::Car.width() * 0.5;
    let mut contacts = [0; 2];
    let mut straight_contacts = [0; 2];
    let mut outline_deviation = 0.0_f32;
    for (sample, length) in [22.0, 16.0].into_iter().enumerate() {
        for tick in 0..20_000 {
            let angle = tick as f32 * 0.002;
            let dir = Vec2::new(-angle.sin(), angle.cos());
            let heading = vec2(angle.cos(), angle.sin());
            let straight = footprint(&state(length * 0.5, dir, 0.0));
            let circle = |a: f32, radius| vec2(a.cos(), a.sin()) * radius;
            let position = heading * 14.0;
            let tram = Footprint::along(position, length * 0.5, |dist| {
                circle(angle + dist / 14.0, 14.0)
            });
            let car = footprint(&state(car_radius, Vec2::X, 0.0));
            straight_contacts[sample] += usize::from(footprints_overlap(
                (Vec2::ZERO, straight),
                (dir.perpendicular() * 4.65, car),
            ));
            let ahead = angle + ((tick % 101) as f32 * 0.01 - 0.5);
            let car_at = vec2(ahead.cos(), ahead.sin()) * 18.65;
            contacts[sample] +=
                usize::from(footprints_overlap((heading * 14.0, tram), (car_at, car)));
            // The analytic three-section outline has its section headings at
            // the angular midpoints and each section spans one equal chord.
            let section_angle = length / (3.0 * 14.0);
            let chord = 28.0 * (section_angle * 0.5).sin();
            let radius = 14.0 * (section_angle * 0.5).cos();
            for (i, section) in tram.sections(position).unwrap().into_iter().enumerate() {
                let a = angle + (i as f32 - 1.0) * section_angle;
                let normal = circle(a, 1.0);
                let outline = geom::OBB::new(normal * radius, -normal.perpendicular(), chord, 3.0);
                for (p, q) in section.corners.into_iter().zip(outline.corners) {
                    outline_deviation = outline_deviation.max(p.distance(q));
                }
            }
        }
    }

    let pose = |x, y| Transform::new_dir(vec3(x, y, 0.3), Vec3::X);
    let tram = spawn_driving_vehicle(&mut sim, VehicleKind::Tram, pose(300.0, 300.0)).unwrap();
    let car = spawn_driving_vehicle(&mut sim, VehicleKind::Car, pose(300.0, 304.65)).unwrap();
    assert!(spawn_driving_vehicle(&mut sim, VehicleKind::Car, pose(313.25, 300.0)).is_none());
    assert!(spawn_driving_vehicle(
        &mut sim,
        VehicleKind::Car,
        Transform::new_dir(vec3(313.25, 300.0, 6.0), Vec3::X)
    )
    .is_some());
    let saved = sim
        .encode_slot(SnapshotRevision::new(1))
        .unwrap()
        .into_snapshot_bytes();
    let mut loaded = Simulation::load_compressed_snapshot(&saved, MAX_SNAPSHOT_BYTES).unwrap();
    let handle = loaded.world().vehicles[tram].collider.unwrap();
    let car_handle = loaded.world().vehicles[car].collider.unwrap();
    assert_ne!(handle, car_handle);
    assert_eq!(loaded.read::<TransportGrid>().len(), 3);
    loaded
        .read::<crate::ParCommandBuffer<crate::world::VehicleEnt>>()
        .kill(tram);
    crate::utils::scheduler::drain_commands(&mut loaded);
    let grid = loaded.read::<TransportGrid>();
    assert!(grid.get(handle.0).is_none());
    assert_eq!(grid.len(), 2);

    if let Some(path) = std::env::var_os("TRAM_TR0_GOLDEN") {
        let bytes = std::fs::read(path).unwrap();
        let snapshot = |bytes: &[u8]| {
            let plain = CompressedBincode::decompress(bytes).unwrap();
            let (_, payload) = crate::snapshot_header(&plain).unwrap();
            let data: SimulationDeser = Bincode::decode(payload).unwrap();
            data.res["transport_grid"].clone()
        };
        let golden = snapshot(&bytes);
        let migrated = Simulation::load_compressed_snapshot(&bytes, MAX_SNAPSHOT_BYTES).unwrap();
        let migrated_bytes = migrated
            .encode_slot(SnapshotRevision::new(1))
            .unwrap()
            .into_snapshot_bytes();
        let re_saved = snapshot(&migrated_bytes);
        eprintln!(
            "S1 golden transport_grid bytes={}/{} identical={}; complete slot bytes={}/{}",
            golden.len(),
            re_saved.len(),
            golden == re_saved,
            bytes.len(),
            migrated_bytes.len()
        );
        assert_eq!(golden, re_saved);
    }

    let state_bytes = Bincode::encoded_size(&state(11.0, Vec2::X, 0.0)).unwrap();
    let stock_bytes = Bincode::encoded_size(&TransportState::default()).unwrap();
    eprintln!("S1 20000 samples/body; straight contacts={straight_contacts:?}; radius=14 m outer parallel-lane contacts={contacts:?}; fixture outline deviation={outline_deviation:.6} m; state bytes stock/tram={stock_bytes}/{state_bytes}; resumed colliders=3, after drop=2");
    assert_eq!(state_bytes, stock_bytes);
    assert_eq!(straight_contacts, [0, 0]);
    assert!(outline_deviation <= 0.25);
    assert_eq!(contacts, [0, 0], "parallel traffic on the reference arc");
    for a in 0..30 {
        let a = a as f32 / 10.0;
        for b in 0..30 {
            let b = b as f32 / 10.0;
            let pos = vec2(a, b);
            assert_eq!(
                footprints_overlap(
                    (Vec2::ZERO, footprint(&state(a, Vec2::X, 0.0))),
                    (pos, footprint(&state(b, Vec2::Y, 0.0)))
                ),
                Vec2::ZERO.is_close(pos, a + b)
            );
        }
    }
}

fn generated_tram_loop(sim: &Simulation, corners: usize, side_lanes: u32) -> Vec<TurnID> {
    use crate::map::{LightPolicy, RoadSegmentKind};
    let mut map = sim.map_mut();
    let center = vec2(400.0, 400.0);
    let radius = 240.0;
    let radial = |i| {
        let angle = i as f32 * std::f32::consts::TAU / corners as f32;
        vec2(angle.cos(), angle.sin())
    };
    let mut node = |i, radius| {
        let xy = center + radial(i) * radius;
        let z = map.environment().height(xy).unwrap();
        map.add_intersection(xy.z(z))
    };
    let nodes: Vec<_> = (0..corners).map(|i| node(i, radius)).collect();
    let ends: Vec<_> = (0..corners).map(|i| node(i, radius + 115.0)).collect();
    let pattern = LanePattern::tram(1);
    let roads: Vec<_> = (0..corners)
        .map(|i| {
            map.connect(
                nodes[i],
                nodes[(i + 1) % corners],
                &pattern,
                RoadSegmentKind::Straight,
            )
            .expect("generated loop road")
        })
        .collect();
    let side = LanePatternBuilder::new().n_lanes(side_lanes).parking(false).build();
    for (&node, end) in nodes.iter().zip(ends) {
        map.connect(node, end, &side, RoadSegmentKind::Straight)
            .expect("loop side road");
    }
    nodes.into_iter().enumerate().map(|(i, node)| {
        map.try_update_intersection(node, |joint| joint.light_policy = LightPolicy::NoLights)
            .expect("generated loop intersection");
        map.intersections()[node].turns().find(|turn| {
            turn.kind == TurnKind::Tram
                && map.lanes()[turn.id.src].parent == roads[(i + roads.len() - 1) % roads.len()]
                && map.lanes()[turn.id.dst].parent == roads[i]
        }).expect("generated loop movement").id
    }).collect()
}

fn loop_turn_radius(map: &Map, turns: &[TurnID]) -> f32 {
    let mut minimum = f32::INFINITY;
    for (i, &id) in turns.iter().enumerate() {
        assert!(map.allows_turn(id));
        assert_eq!(id.dst, turns[(i + 1) % turns.len()].src);
        let turn = map.intersections()[id.parent].find_turn(id).unwrap();
        for triple in turn.points.as_slice().windows(3) {
            let [a, b, c] = [triple[0].xy(), triple[1].xy(), triple[2].xy()];
            let cross = (b - a).perp_dot(c - a).abs();
            if cross > 0.00001 {
                minimum = minimum.min(a.distance(b) * b.distance(c) * c.distance(a) / (2.0 * cross));
            }
        }
    }
    minimum
}

#[test]
fn s1_generated_tram_loop() {
    use crate::map::TraverseKind;
    let limit = VehicleKind::Tram.min_turning_radius();
    let (mut sim, turns, minimum_radius) = [(12, 4), (16, 4), (12, 8), (16, 8)]
        .into_iter()
        .filter_map(|(corners, side_lanes)| {
            let sim = flat();
            let turns = generated_tram_loop(&sim, corners, side_lanes);
            let minimum_radius = loop_turn_radius(&sim.map(), &turns);
            eprintln!("S1 generated candidate corners={corners} side lanes={side_lanes} radius={minimum_radius:.3} m");
            (minimum_radius.is_finite() && minimum_radius >= limit)
                .then_some((sim, turns, minimum_radius))
        })
        .min_by(|a, b| a.2.total_cmp(&b.2))
        .expect("generated loop with a finite legal turn radius");
    let mut contacts = [0; 2];
    let car = footprint(&state(VehicleKind::Car.width() * 0.5, Vec2::X, 0.0));
    {
        let map = sim.map();
        let paths: Vec<_> = turns.iter().map(|&id| TurnPath::new(&map, id).unwrap()).collect();
        for tick in 0..20_000 {
            let path = &paths[tick % paths.len()];
            let progress = (tick / paths.len()) as f32 / (19_999 / paths.len()) as f32
                * path.turn_length();
            let center = path.point(progress).xy();
            let car_progress = progress + ((tick % 101) as f32 - 50.0) * 0.14;
            let adjacent = path.point(car_progress).xy();
            let dir = (path.point(car_progress + 0.05) - path.point(car_progress - 0.05))
                .xy().try_normalize().unwrap();
            for (i, length) in [22.0, 16.0].into_iter().enumerate() {
                let body = path.body(progress, length * 0.5);
                contacts[i] += usize::from(
                    footprints_overlap((center, body), (adjacent + dir.perpendicular() * 4.65, car))
                        || footprints_overlap((center, body), (adjacent - dir.perpendicular() * 4.65, car)),
                );
            }
        }
    }

    let mut schedule = tram_movement_schedule();
    let tram = travel(&mut sim, turns[0], VehicleKind::Tram, 40.0).unwrap();
    let mut exits = 0;
    let mut stationary = 0;
    let mut longest_stationary = 0;
    for _ in 0..20_000 {
        let before = sim.world.vehicles[tram].trans.pos;
        sim.tick(&mut schedule, &[]);
        let vehicle = &sim.world.vehicles[tram];
        if before.is_close(vehicle.trans.pos, 0.001) {
            stationary += 1;
            longest_stationary = longest_stationary.max(stationary);
        } else {
            stationary = 0;
        }
        let turn = turns[exits % turns.len()];
        if vehicle.it.has_ended(f64::from(sim.read::<prototypes::GameTime>().seconds))
            && vehicle.it.get_travers().is_some_and(|step| step.kind == TraverseKind::Lane(turn.dst))
        {
            exits += 1;
            let next = turns[exits % turns.len()];
            let route = Itinerary::tram_route_between(
                Tick(sim.get_tick()), &sim.map(), (next.src, 50.0), (next.dst, 50.0),
            ).expect("next loop leg");
            sim.world.vehicles[tram].it = route;
        }
    }
    eprintln!("S1 generated loop: {} turns, minimum sampled radius={minimum_radius:.3} m, 20000 parallel samples/body contacts={contacts:?}, live exits={exits}, longest stationary={longest_stationary}", turns.len());
    assert!(minimum_radius >= VehicleKind::Tram.min_turning_radius());
    assert_eq!(contacts, [0, 0]);
    assert!(exits >= turns.len());
    assert!(longest_stationary <= 3_000);
}

#[test]
fn s1_stationary_neighbour_and_resumed_queue() {
    for (mover, blocker) in [
        (VehicleKind::Tram, VehicleKind::Car),
        (VehicleKind::Car, VehicleKind::Tram),
    ] {
        let (mut sim, turn) = tram_junction(false, false);
        let (start, obstruction, route) = {
            let map = sim.map();
            let lane = &map.lanes()[turn.src];
            let tick = Tick(sim.get_tick());
            let (lane, route) = if matches!(mover, VehicleKind::Tram) {
                (lane, Itinerary::tram_route_between(tick, &map, (lane.id, 35.0), (lane.id, 150.0)))
            } else {
                let approach = &map.roads()[lane.parent];
                let lane = approach.incoming_lanes_to(turn.parent).iter()
                    .find(|(_, kind)| *kind == LaneKind::Driving).unwrap().0;
                (
                    &map.lanes()[lane],
                    Itinerary::route_between_lanes(tick, &map, (lane, 35.0), (lane, 150.0)),
                )
            };
            let pose = |offset| {
                let (point, dir) = lane.points.point_dir_along(offset);
                Transform::new_dir(point, dir)
            };
            (pose(35.0), pose(100.0), route.unwrap())
        };
        let leader = spawn_driving_vehicle(&mut sim, blocker, obstruction).unwrap();
        let mover_id = spawn_driving_vehicle_on_route(&mut sim, mover, start, route).unwrap();
        let mut schedule = tram_movement_schedule();
        for _ in 0..900 {
            sim.tick(&mut schedule, &[]);
        }
        let queued = &sim.world.vehicles[mover_id];
        let stopped = queued.trans.pos;
        let clearance = stopped.distance(obstruction.pos) - (mover.width() + blocker.width()) * 0.5;
        assert!(queued.speed.0 < 0.05 && stopped.distance(start.pos) > 10.0);
        assert!(clearance >= 0.0 && clearance < 5.0, "queued clearance {clearance}");
        let bytes = sim.encode_slot(SnapshotRevision::new(1)).unwrap().into_snapshot_bytes();
        let mut resumed = Simulation::load_compressed_snapshot(&bytes, MAX_SNAPSHOT_BYTES).unwrap();
        assert_eq!(resumed.read::<TransportGrid>().len(), 2);

        resumed.read::<crate::ParCommandBuffer<crate::world::VehicleEnt>>().kill(leader);
        crate::utils::scheduler::drain_commands(&mut resumed);
        assert_eq!(resumed.read::<TransportGrid>().len(), 1);
        let mut resumed_schedule = tram_movement_schedule();
        for _ in 0..300 {
            resumed.tick(&mut resumed_schedule, &[]);
        }
        let advanced = resumed.world.vehicles[mover_id].trans.pos.distance(stopped);
        assert!(advanced > 10.0);
        eprintln!("S1 queued {mover:?} behind {blocker:?}: clearance={clearance:.3} m, restarted after load and blocker removal={advanced:.3} m");
    }
}

#[test]
fn s2_stationary_occupancy_exit_room_and_measured_tail() {
    for (lights, merge) in [(true, false), (false, true), (false, false)] {
        let (sim, turn) = tram_junction(lights, merge);
        let map = sim.map();
        let junction = &map.intersections()[turn.parent];
        let path = &junction.find_turn(turn).unwrap().points;
        let length = VehicleKind::Tram.width();
        let sweep = Sweep::new(&map, turn, length).unwrap();
        let mid = path.point_along(path.length() / 2.0);
        let mut grid = TransportGrid::new(100);
        let stationary = grid.insert(mid.xy(), state(2.25, Vec2::Y, mid.z));
        assert!(sweep.occupied(&grid, None));
        let tram = crate::world::VehicleID::default();
        let mut grants = TramGrants::default();
        grants.request(&map, tram, turn, 1, || {
            !sweep.occupied(&grid, None)
        });
        assert_eq!(grants.claim(tram).unwrap().state, ClaimState::Pending);
        grid.remove_maintain(stationary).unwrap();
        let mut blocked_exit = 0;
        for tick in 2..12 {
            grants.request(&map, tram, turn, tick, || false);
            blocked_exit += u32::from(grants.claim(tram).unwrap().state == ClaimState::Active);
        }
        assert_eq!(blocked_exit, 0);
        grants.request(&map, tram, turn, 12, || {
            !sweep.occupied(&grid, None)
        });
        assert_eq!(grants.claim(tram).unwrap().state, ClaimState::Active);
        let saved = Bincode::encode(&grants).unwrap();
        let resumed = Bincode::decode::<TramGrants>(&saved).unwrap();
        assert_eq!(resumed.claim(tram).unwrap().state, ClaimState::Active);
        let exit = &map.lanes()[turn.dst].points;
        assert!(!tram_grant::tail_clear(
            &map,
            turn,
            exit.point_along(length * 0.5),
            length
        ));
        assert!(tram_grant::tail_clear(
            &map,
            turn,
            exit.point_along(length * 0.5 + 0.51),
            length
        ));
        let controls = &map.lanes()[turn.src].control;
        assert_eq!(controls.is_light(), lights);

        let conflict = junction
            .turns()
            .find(|other| other.kind != TurnKind::Tram && grants.blocks(&map, None, other.id));
        let mut pressure = TramGrants::default();
        let mut last_activation = 0;
        let mut longest = 0;
        let mut activations = 0;
        let mut expired = 0;
        if let Some(conflict) = conflict {
            let approach = &map.lanes()[conflict.id.src].points;
            let position = (6..=24).find_map(|distance| {
                let position = approach.point_along(approach.length() - distance as f32);
                (!sweep.overlaps(position, Footprint::Disc(0.3))).then_some((position, distance))
            }).expect("conflicting approach must have a holding pose outside the sweep");
            let queued = grid.insert(position.0.xy(), state(0.3, Vec2::X, position.0.z));
            let queued_occupancy = sweep.occupied(&grid, None);
            eprintln!("S2 queued-entry distance={} m occupied={queued_occupancy} lights={lights} merge={merge}", position.1);
            assert!(!queued_occupancy);
            for tick in 1..=20_000 {
                let before = pressure.claim(tram);
                pressure.request(&map, tram, turn, tick, || !queued_occupancy);
                if let Some(claim) = pressure.claim(tram) {
                    if claim.state == ClaimState::Active {
                        activations += 1;
                        last_activation = tick;
                        pressure.release(tram);
                    } else {
                        longest = longest.max(tick - claim.since);
                    }
                } else if before.is_some() {
                    expired += 1;
                }
            }
            grid.remove_maintain(queued).unwrap();
            assert_eq!(expired, 0);
            assert_eq!(activations, 20_000);
        }
        eprintln!("S2 lights={lights} merge={merge} mode={controls:?} occupied=1 blocked_exit_active={blocked_exit}/10 serialized_claim_bytes={} conflicts={} saturated_ticks={} activations={activations} expired={expired} max_pending_age={longest}/{} last_activation={last_activation}",
            saved.len(), usize::from(conflict.is_some()), if conflict.is_some() {20_000} else {0}, PENDING_MAX_TICKS);
        assert!(longest < PENDING_MAX_TICKS);
        let mut deadline = TramGrants::default();
        deadline.request(&map, tram, turn, 1, || false);
        deadline.request(&map, tram, turn, 1 + PENDING_MAX_TICKS, || true);
        assert_eq!(deadline.claim(tram).unwrap().state, ClaimState::Active);
    }
}

#[test]
fn s3_stop_resolves_to_each_kind_after_road_edit() {
    let mut sim = flat();
    let road = connect(
        &mut sim,
        ground(100.0, 200.0),
        ground(500.0, 200.0),
        LanePattern::tram(1),
    );
    let measure = |sim: &Simulation| {
        let map = sim.map();
        let street = &map.roads()[road];
        let lane = |kind| {
            street
                .outgoing_lanes_from(street.src)
                .iter()
                .find(|(_, candidate)| *candidate == kind)
                .map(|(lane, _)| &map.lanes()[*lane])
                .unwrap()
        };
        let driving = lane(LaneKind::Driving);
        let tram = lane(LaneKind::Tram);
        let click = vec3(300.0, 200.0, street.points().first().z);
        let at = (driving.points.project(click) + tram.points.project(click)) * 0.5;
        [LaneKind::Driving, LaneKind::Tram].map(|kind| {
            let (_, berth) = resolve_stop_for_kind(&map, at, Vec2::X, kind)
                .unwrap()
                .unwrap();
            assert_eq!(map.lanes()[berth.lane].kind, kind);
            assert_eq!(map.lanes()[berth.lane].parent, road);
            (berth.lane, berth.offset, berth.pos)
        })
    };
    let before = measure(&sim);
    let junction = sim.map().roads()[road].dst;
    connect(
        &mut sim,
        MapProject {
            pos: vec3(500.0, 200.0, 0.0),
            kind: ProjectKind::Intersection(junction),
        },
        ground(500.0, 450.0),
        LanePatternBuilder::new().parking(false).build(),
    );
    let after = measure(&sim);
    eprintln!("S3 before [Driving, Tram]={before:?}; after={after:?}");
    assert_ne!(after[0].0, after[1].0);
}

#[test]
fn s4_bridge_projection_walking_split_import_and_load() {
    use crate::map::import::{ImportedCity, ImportedJunction, ImportedLink};
    use crate::map::{LightPolicy, RoadSide, WaterBasin, WaterEdit, ROAD_Z_OFFSET};
    let mut sim = flat();
    let pattern = LanePattern::tram(1);
    let lake = WaterBasin::new(&[
        vec2(512., 256.),
        vec2(576., 256.),
        vec2(576., 320.),
        vec2(512., 320.),
    ])
    .unwrap();
    sim.edit_water(WaterEdit::FillLake {
        basin: lake,
        level_dm: 0,
        depth_m: 5.0,
    })
    .unwrap();
    let span = connect(
        &mut sim,
        MapProject::ground(vec3(384., 288., 12.)),
        MapProject::ground(vec3(704., 288., 12.)),
        pattern.clone(),
    );
    let clearance = {
        let map = sim.map();
        let p = vec2(544.0, 288.0);
        let clearance = map.roads()[span].points().project_2d(p).z
            - ROAD_Z_OFFSET
            - map.environment().water_at(p).unwrap().surface_z;
        assert!(clearance >= 2.5);
        let replacement =
            crate::map::prepare_road_replacement(&map, span, &LanePattern::tram(0), &mut 4_194_304)
                .unwrap();
        assert!(replacement.preview.crosses_water);
        clearance
    };
    let stock_span = connect(
        &mut sim,
        MapProject::ground(vec3(384., 313., 12.)),
        MapProject::ground(vec3(704., 313., 12.)),
        LanePatternBuilder::new().parking(false).build(),
    );
    let mut budget = PrepareBudget::for_preview(4_194_304);
    let stamp = road_edit_stamp(&sim, stock_span, &mut budget).unwrap();
    let change = RoadUpgrade::TramEdit(pattern.clone());
    let conversion = preview_road_upgrade(&sim, stock_span, stamp, &change, &mut budget).unwrap();
    sim.apply_commands([&WorldCommand::MapUpgradeRoad {
        road: stock_span,
        expected: stamp,
        change,
        quote: conversion.quote,
    }]);
    assert_eq!(
        sim.read::<CommandOutcomes>().accepted,
        [0],
        "{:?}",
        sim.read::<CommandOutcomes>().last
    );
    let surface = connect(
        &mut sim,
        ground(100., 500.),
        ground(340., 500.),
        pattern.clone(),
    );
    let from = sim
        .map()
        .pick_path_sidewalk(surface, RoadSide::Left, 12_000)
        .unwrap();
    let to = sim.map().pick_path_ground(22_000, 61_000).unwrap();
    sim.apply_commands([&WorldCommand::MapMakeWalkingPath {
        from,
        to,
        control: None,
    }]);
    assert_eq!(
        sim.read::<CommandOutcomes>().accepted,
        [0],
        "{:?}",
        sim.read::<CommandOutcomes>().last
    );
    let bytes = sim
        .encode_slot(SnapshotRevision::new(4))
        .unwrap()
        .into_snapshot_bytes();
    let loaded = Simulation::load_compressed_snapshot(&bytes, MAX_SNAPSHOT_BYTES).unwrap();
    let bridges = loaded
        .map()
        .roads()
        .values()
        .filter(|road| {
            road.elevated_span() && road.lanes_iter().any(|(_, kind)| kind == LaneKind::Tram)
        })
        .count();
    let splits = loaded
        .map()
        .roads()
        .values()
        .filter(|road| {
            !road.elevated_span() && road.lanes_iter().any(|(_, kind)| kind == LaneKind::Tram)
        })
        .count();
    assert_eq!(bridges, 2);
    assert_eq!(splits, 2);

    let a = vec2(120., 600.);
    let b = vec2(380., 600.);
    let city = ImportedCity {
        junctions: [a, b]
            .into_iter()
            .enumerate()
            .map(|(id, position)| ImportedJunction {
                id,
                position,
                roundabout_radius: None,
                light_policy: LightPolicy::Auto,
            })
            .collect(),
        links: vec![ImportedLink {
            source_way_ids: vec![1],
            from: 0,
            to: 1,
            points: vec![a, b],
            pattern,
            frontage: false,
        }],
        boundary_stubs: Vec::new(),
    };
    let (imported, network) = Simulation::from_imported_city(
        &city,
        &crate::NewGameOptions {
            preset: crate::MapPreset::Flat,
            terrain_chunks: crate::NewGameOptions::MIN_TERRAIN_CHUNKS,
            ..Default::default()
        },
    )
    .unwrap();
    let map = imported.map();
    let road = &map.roads()[network.roads[&0]];
    assert!(road.pattern(map.lanes()).valid_tram_options());
    eprintln!("S4 deck clearance={clearance:.3} m; wet replacements projected=1, committed=1; loaded bridge spans={bridges}; walked split tram roads={splits}; imported dry roads={}", network.roads.len());
}

#[test]
fn s5_tram_route_dispatch_and_saved_retry_in_cold_and_warm_worlds() {
    use crate::map::tram_routes::{tram_successors, TramRouteError, MAX_TRAM_EXPANSIONS};
    use crate::map::{LightPolicy, TraverseKind};

    for warm in [false, true] {
        let (mut sim, turn) = tram_junction(false, false);
        let tick = Tick(sim.get_tick());
        let (pose, car_lane) = {
            let map = sim.map();
            let lane = &map.lanes()[turn.src];
            let car_lane = map.roads()[lane.parent]
                .lanes_iter()
                .find(|(_, kind)| *kind == LaneKind::Driving)
                .unwrap()
                .0;
            let (pos, dir) = lane.points.point_dir_along(60.0);
            (Transform::new_dir(pos, dir), car_lane)
        };
        let query = |map: &Map| {
            let a = turn.src;
            let b = turn.dst;
            assert_eq!(tram_successors(map, a).collect::<Vec<_>>(), [b]);
            let routes = map.tram_routes();
            let mut budget = MAX_TRAM_EXPANSIONS;
            assert_eq!(routes.path(map, a, b, &mut budget), Ok(vec![a, b]));
            assert_eq!(
                routes.path(map, b, a, &mut 100),
                Err(TramRouteError::NoRoute)
            );
            assert_eq!(routes.path(map, a, b, &mut 0), Err(TramRouteError::Budget));
            assert_eq!(
                routes.path(map, car_lane, b, &mut 100),
                Err(TramRouteError::EndpointNotTram)
            );
            assert_eq!(
                routes.path(map, LaneID::default(), b, &mut 100),
                Err(TramRouteError::EndpointNotTram)
            );
            Itinerary::tram_route_between(tick, map, (a, 60.), (b, 45.)).unwrap()
        };
        let route = {
            let map = sim.map();
            if warm {
                assert!(!map.can_drive_between(turn.src, turn.dst));
            }
            assert_eq!(map.stock_route_index_is_warm(), warm);
            let route = query(&map);
            assert_eq!(map.stock_route_index_is_warm(), warm);
            assert_eq!(
                route.get_route().unwrap().cur.kind,
                TraverseKind::Lane(turn.src)
            );
            route
        };
        let vehicle = spawn_driving_vehicle(&mut sim, VehicleKind::Tram, pose).unwrap();
        sim.world.vehicles[vehicle].it = route;
        assert_eq!(
            sim.world.vehicles[vehicle]
                .it
                .get_route()
                .unwrap()
                .reversed_route
                .len(),
            2
        );
        sim.world.vehicles[vehicle].it = Itinerary::tram_retry(turn.dst, 45.0);
        let bytes = sim
            .encode_slot(SnapshotRevision::new(5))
            .unwrap()
            .into_snapshot_bytes();
        let mut loaded = Simulation::load_compressed_snapshot(&bytes, MAX_SNAPSHOT_BYTES).unwrap();
        let mut schedule = Simulation::schedule();
        schedule.retain_systems(|name| name == "itinerary_update");
        if warm {
            assert!(!loaded.map().can_drive_between(turn.src, turn.dst));
        }
        loaded.tick(&mut schedule, &[]);
        assert!(loaded.world.vehicles[vehicle].it.get_route().is_some());

        loaded.world.vehicles[vehicle].it = Itinerary::tram_retry(turn.dst, 45.0);
        loaded
            .map_mut()
            .update_intersection(turn.parent, |junction| {
                junction.light_policy = LightPolicy::NoLights
            });
        query(&loaded.map());
        loaded.tick(&mut schedule, &[]);
        assert!(loaded.world.vehicles[vehicle].it.get_route().is_some());
        let (_, new_road) = loaded
            .map_mut()
            .make_connection(
                ground(100., 700.),
                ground(340., 700.),
                None,
                &LanePattern::tram(0),
            )
            .unwrap();
        assert!(loaded.map().roads().contains_key(new_road));
        query(&loaded.map());
        loaded.world.vehicles[vehicle].it = Itinerary::tram_retry(turn.dst, 45.0);
        loaded.tick(&mut schedule, &[]);
        assert!(loaded.world.vehicles[vehicle].it.get_route().is_some());
        eprintln!("S5 debug={} stock_index_warm={warm}; 2 directed lanes, 1 turn; dispatch itinerary loaded; saved, policy and topology retries passed in the movement scheduler; Budget/NoRoute/EndpointNotTram distinct", cfg!(debug_assertions));
    }
}

fn save_without_overlay(sim: &Simulation, header: &str, recording: bool) -> Vec<u8> {
    let registry = prototypes::prototypes().fingerprint();
    let mut resources = sim.snapshot_resources(true, usize::MAX).unwrap();
    resources.remove("passenger_tram").unwrap();
    let commands = if recording {
        r#"[[1,{"ObsoleteBeforeTram":null}]]"#
    } else {
        "[]"
    };
    let data = format!(
        r#"{{"version":"{header}","registry":{registry},"enabled":{recording},"commands":{commands}}}"#
    );
    resources.insert(ReplayJson::RESOURCE_NAME.to_owned(), data.into_bytes());
    let mut save = crate::SaveHeader::current();
    save.version = PRE_TRAM_VERSION.to_owned();
    let slot = crate::RegistrySlotSnapshotHeader {
        slot: crate::SlotSnapshotHeader {
            magic: crate::REGISTRY_SLOT_MAGIC,
            version: PRE_TRAM_VERSION.to_owned(),
            revision: SnapshotRevision::new(1),
        },
        registry,
    };
    let mut bytes = Bincode::encode(&slot).unwrap();
    Bincode::encode_writer(
        &SimulationSer {
            header: save,
            world: sim.world(),
            res: resources,
        },
        &mut bytes,
    )
    .unwrap();
    CompressedBincode::compress(&bytes)
}

fn check_migration(bytes: &[u8], recording: bool) -> (usize, Vec<String>) {
    let first = Simulation::load_compressed_snapshot(bytes, MAX_SNAPSHOT_BYTES).unwrap();
    {
        let replay = first.read::<Replay>();
        assert!(replay.migrated_city());
        assert!(replay.migrated_from_legacy_slot());
        assert!(!replay.enabled);
        assert_eq!(replay.command_count(), 0);
        assert_eq!(replay.obsolete_recording_discarded(), recording);
        assert_eq!(replay.version, replay_version());
        assert!(first.read::<TramTransit>().grants.is_empty());
    }
    let out = first
        .encode_slot(SnapshotRevision::new(2))
        .unwrap()
        .into_snapshot_bytes();
    let restored = Simulation::load_compressed_snapshot(&out, MAX_SNAPSHOT_BYTES).unwrap();
    let raw = CompressedBincode::decompress(&out).unwrap();
    let (header, payload) = crate::snapshot_header(&raw).unwrap();
    assert_eq!(header.version, crate::VERSION);
    let data: SimulationDeser = Bincode::decode(payload).unwrap();
    assert_eq!(
        data.res["passenger_tram"],
        Bincode::encode(&TramTransit::default()).unwrap()
    );
    assert!(!restored.read::<Replay>().enabled);
    assert!(restored.read::<Replay>().migrated_city());
    let resumed = restored.hashes();
    let changed = first
        .hashes()
        .into_iter()
        .filter_map(|(name, hash)| (resumed.get(&name) != Some(&hash)).then_some(name))
        .collect();
    (out.len(), changed)
}

#[test]
fn s6_pre_tram_identities_recording_on_off_and_current_round_trip() {
    let sim = flat();
    for &identity in PRE_TRAM_IDENTITIES {
        for recording in [false, true] {
            let bytes = save_without_overlay(&sim, identity, recording);
            let (saved, changed) = check_migration(&bytes, recording);
            eprintln!("S6 {identity} recording={recording}; {}/{} bytes before/current, changed hashes={changed:?}", bytes.len(), saved);
            assert!(changed.is_empty());
        }
    }
    assert!(SnapshotSchema::for_version(PRE_TRAM_VERSION)
        .unwrap()
        .accepts_legacy_replay(PRE_TRAM_IDENTITIES[0], PRE_TRAM_VERSION));
}

#[test]
fn s6_archived_producers() {
    super::init_test_simulation();
    let mut failures = Vec::new();
    for (variable, recording) in [
        ("TRAM_TR0_ARCHIVE_COMMANDS8", false),
        ("TRAM_TR0_ARCHIVE_COMMANDS8_RECORDED", true),
        ("TRAM_TR0_ARCHIVE_COMMANDS9", false),
        ("TRAM_TR0_ARCHIVE_COMMANDS9_RECORDED", true),
    ] {
        if let Some(path) = std::env::var_os(variable) {
            let raw = std::fs::read(path).unwrap();
            match Simulation::load_compressed_snapshot(&raw, MAX_SNAPSHOT_BYTES) {
                Ok(_) => {
                    let (saved, changed) = check_migration(&raw, recording);
                    eprintln!("S6 {variable} recording={recording}; {}/{} bytes before/current, changed hashes={changed:?}", raw.len(), saved);
                    if !changed.is_empty() {
                        failures.push(format!("{variable} changed hashes {changed:?}"));
                    }
                }
                Err(error) => {
                    eprintln!("S6 {variable} recording={recording}; {} bytes, exact load error: {error:?}", raw.len());
                    failures.push(format!("{variable} {error:?}"));
                }
            }
        }
    }

    assert!(failures.is_empty(), "{failures:?}");
}

#[test]
fn s7_street_conversion_commits_and_preserves_unrelated_bus_service() {
    let mut sim = flat();
    let road = connect(
        &mut sim,
        ground(100., 200.),
        ground(500., 200.),
        LanePatternBuilder::new().parking(false).build(),
    );
    let bus_road = connect(
        &mut sim,
        ground(100., 600.),
        ground(500., 600.),
        LanePatternBuilder::new().build(),
    );
    let bus_stops = {
        let map = sim.map();
        let road = &map.roads()[bus_road];
        [road.src, road.dst].map(|end| {
            let &(lane, _) = road
                .outgoing_lanes_from(end)
                .iter()
                .find(|(_, kind)| *kind == LaneKind::Driving)
                .unwrap();
            let path = &map.lanes()[lane].points;
            path.point_dir_along(path.length() * 0.5)
        })
    };
    for (pos, dir) in bus_stops {
        sim.apply_commands([&WorldCommand::TransitAddStop { pos, dir: dir.xy() }]);
        assert_eq!(
            sim.read::<CommandOutcomes>().accepted,
            [0],
            "{:?}",
            sim.read::<CommandOutcomes>().last
        );
    }
    let stops = sim
        .read::<crate::map_dynamic::Transit>()
        .stops
        .keys()
        .collect();
    sim.apply_commands([&WorldCommand::TransitCreateLine { stops }]);
    assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
    let line = sim
        .read::<crate::map_dynamic::Transit>()
        .lines
        .keys()
        .next()
        .unwrap();
    sim.apply_commands([&WorldCommand::TransitSetVehicles { line, n: 1 }]);
    assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
    let (world, resources) = sim.world_res();
    crate::map_dynamic::transit::transit_dispatch_update(world, resources);
    crate::utils::scheduler::drain_commands(&mut sim);
    assert_eq!(sim.read::<crate::map_dynamic::Transit>().runs.len(), 1);
    let mut served_budget = PrepareBudget::for_preview(4_194_304);
    let served_stamp = road_edit_stamp(&sim, bus_road, &mut served_budget).unwrap();
    let before = sim.hashes();
    assert_eq!(
        preview_road_upgrade(
            &sim,
            bus_road,
            served_stamp,
            &RoadUpgrade::TramEdit(LanePattern::tram(1)),
            &mut served_budget
        )
        .err(),
        Some(Rejection::BusyConflict)
    );
    assert_eq!(before, sim.hashes());
    let mut budget = PrepareBudget::for_preview(4_194_304);
    let expected = road_edit_stamp(&sim, road, &mut budget).unwrap();
    let pattern = LanePattern::tram(1);
    assert_eq!(
        preview_road_upgrade(
            &sim,
            road,
            expected,
            &RoadUpgrade::Replace(pattern.clone()),
            &mut budget
        )
        .err(),
        Some(Rejection::InvalidRoadPattern)
    );
    let change = RoadUpgrade::TramEdit(pattern);
    let preview = preview_road_upgrade(&sim, road, expected, &change, &mut budget).unwrap();
    assert!(preview.projected_topology.is_none());
    let quote = preview.quote;
    sim.apply_commands([&WorldCommand::MapUpgradeRoad {
        road,
        expected,
        change,
        quote,
    }]);
    assert_eq!(
        sim.read::<CommandOutcomes>().accepted,
        [0],
        "{:?}",
        sim.read::<CommandOutcomes>().last
    );
    let after = sim.hashes();
    assert_eq!(before["transit"], after["transit"]);
    let map = sim.map();
    let trams = map.roads()[road]
        .lanes_iter()
        .filter(|(_, kind)| *kind == LaneKind::Tram)
        .count();
    assert_eq!(trams, 2);
    eprintln!("S7 conversions committed=1, tram lanes={trams}, retained lane IDs={}, unrelated bus transit hash={:016x}", preview.retained_lanes.len(), after["transit"]);
}

fn travel(
    sim: &mut Simulation,
    turn: TurnID,
    kind: VehicleKind,
    approach: f32,
) -> Option<crate::VehicleID> {
    let tram = matches!(kind, VehicleKind::Tram);
    let (pose, itinerary) = {
        let map = sim.map();
        let lane = &map.lanes()[turn.src];
        let offset = lane.points.length() - approach;
        let (pos, dir) = lane.points.point_dir_along(offset);
        let pair = ((turn.src, offset), (turn.dst, 50.0));
        let tick = Tick(sim.get_tick());
        let it = if tram {
            Itinerary::tram_route_between(tick, &map, pair.0, pair.1)
        } else {
            Itinerary::route_between_lanes(tick, &map, pair.0, pair.1)
        }?;
        (Transform::new_dir(pos, dir), it)
    };
    spawn_driving_vehicle_on_route(sim, kind, pose, itinerary)
}

fn tram_movement_schedule() -> crate::utils::scheduler::SeqSchedule {
    let mut schedule = Simulation::schedule();
    schedule.retain_systems(|name| {
        matches!(
            name,
            "pedestrian_decision_system"
                | "transport_grid_synchronize"
                | "tram_grant_update"
                | "vehicle_decision_system"
                | "itinerary_update"
        )
    });
    schedule
}

#[test]
fn s2_live_shared_movement_boundary() {
    use crate::map::{LightPolicy, TraverseKind};

    let mut violations = Vec::new();
    for (lights, merge, force_lights) in [
        (true, false, true),
        (true, false, false),
        (false, true, false),
        (false, false, false),
    ] {
        let (mut sim, tram_turn) = tram_junction(lights, merge);
        if lights && !force_lights {
            sim.map_mut()
                .update_intersection(tram_turn.parent, |joint| {
                    joint.light_policy = LightPolicy::NoLights;
                });
        }
        let car_turn = {
            let map = sim.map();
            let mut probe = TramGrants::default();
            probe.request(&map, crate::VehicleID::default(), tram_turn, 1, || true);
            let mut turns = map.intersections()[tram_turn.parent].turns();
            turns
                .find(|turn| {
                    turn.kind == TurnKind::Driving
                        && !turn.id.bidirectional
                        && probe.blocks(&map, None, turn.id)
                })
                .map(|turn| turn.id)
        };
        let mut schedule = tram_movement_schedule();
        let sweep = Sweep::new(&sim.map(), tram_turn, VehicleKind::Tram.width()).unwrap();
        let mut tram = None;
        let mut car = None;
        let mut completed = [0; 2];
        let mut stationary_run = 0;
        let mut longest_stationary = 0;
        let mut pending_max = 0;
        let mut previous_tram = None;
        let mut overlap_ticks = 0;
        let mut active_ticks = 0;
        let mut expired = 0;
        let mut was_pending = false;
        for _ in 0..20_000 {
            if tram.is_none() {
                tram = travel(&mut sim, tram_turn, VehicleKind::Tram, 40.0);
            }
            if car.is_none() {
                if let Some(turn) = car_turn {
                    car = travel(&mut sim, turn, VehicleKind::Truck, 25.0);
                }
            }
            sim.tick(&mut schedule, &[]);
            let tram_claim = tram.and_then(|tram| sim.read::<TramTransit>().grants.claim(tram));
            expired += u32::from(was_pending && tram_claim.is_none());
            was_pending = tram_claim.is_some_and(|claim| claim.state == ClaimState::Pending);
            if let Some(claim) = tram_claim {
                match claim.state {
                    ClaimState::Pending => {
                        pending_max =
                            pending_max.max(sim.get_tick() - crate::INITIAL_TICK - claim.since)
                    }
                    ClaimState::Active => {
                        active_ticks += 1;
                        if let Some(car) = car.and_then(|id| sim.get(id)) {
                            overlap_ticks += u32::from(sweep.overlaps(
                                car.trans.pos,
                                footprint(&state(
                                    car.vehicle.kind.width() * 0.5,
                                    car.trans.dir.xy(),
                                    car.trans.pos.z,
                                )),
                            ));
                        }
                    }
                }
            }
            if let Some((id, vehicle)) =
                tram.and_then(|id| sim.get(id).map(|vehicle| (id, vehicle)))
            {
                if previous_tram.is_some_and(|(previous, position): (_, Vec3)| {
                    previous == id && position.is_close(vehicle.trans.pos, 0.001)
                }) {
                    stationary_run += 1;
                    longest_stationary = longest_stationary.max(stationary_run);
                } else {
                    stationary_run = 0;
                }
                previous_tram = Some((id, vehicle.trans.pos));
            }
            for (slot, (user, target)) in [
                (&mut tram, Some(tram_turn.dst)),
                (&mut car, car_turn.map(|t| t.dst)),
            ]
            .into_iter()
            .enumerate()
            {
                if let Some(id) = *user {
                    let vehicle = &sim.world.vehicles[id];
                    if vehicle
                        .it
                        .has_ended(f64::from(sim.read::<prototypes::GameTime>().seconds))
                        && vehicle
                            .it
                            .get_travers()
                            .is_some_and(|step| Some(step.kind) == target.map(TraverseKind::Lane))
                    {
                        completed[slot] += 1;
                        sim.read::<crate::ParCommandBuffer<crate::world::VehicleEnt>>()
                            .kill(id);
                        crate::utils::scheduler::drain_commands(&mut sim);
                        *user = None;
                    }
                }
            }
        }
        eprintln!("S2 live 20000 ticks lights_fixture={lights} merge={merge} forced_lights={force_lights} conflict_driver={} tram/truck exits={completed:?} active_ticks={active_ticks} active_overlap_ticks={overlap_ticks} longest_stationary={longest_stationary} max_pending_age={pending_max} expired={expired}", car_turn.is_some());
        if overlap_ticks != 0 || longest_stationary > 3_000 || completed[0] == 0 || car_turn.is_some() && completed[1] == 0 {
            violations.push((lights, merge, force_lights, overlap_ticks, longest_stationary, completed));
        }
    }
    assert!(violations.is_empty(), "S2 tail-clearance gate: {violations:?}");
}

#[test]
fn s2_live_blocked_receiving_lane() {
    let (mut sim, turn) = tram_junction(false, true);
    let pose = {
        let map = sim.map();
        let (position, direction) = map.lanes()[turn.dst].points.point_dir_along(20.0);
        Transform::new_dir(position, direction)
    };
    let blocker = spawn_driving_vehicle(&mut sim, VehicleKind::Truck, pose).unwrap();
    let tram = travel(&mut sim, turn, VehicleKind::Tram, 40.0).unwrap();
    let mut schedule = tram_movement_schedule();
    let mut pending = 0;
    for _ in 0..600 {
        sim.tick(&mut schedule, &[]);
        if let Some(claim) = sim.read::<TramTransit>().grants.claim(tram) {
            assert_eq!(claim.state, ClaimState::Pending);
            pending += 1;
        }
    }
    assert!(pending > 0);

    sim.read::<crate::ParCommandBuffer<crate::world::VehicleEnt>>().kill(blocker);
    crate::utils::scheduler::drain_commands(&mut sim);
    sim.tick(&mut schedule, &[]);
    assert_eq!(sim.read::<TramTransit>().grants.claim(tram).unwrap().state, ClaimState::Active);
    eprintln!("S2 live blocked exit: {pending} pending ticks, 0 active until cleared, active one tick after truck removal");
}

#[test]
fn s2_conflicting_claims_and_stationary_resume() {
    use crate::map::TraverseKind;
    let (mut sim, turn) = tram_junction(true, false);
    let sweep = Sweep::new(&sim.map(), turn, VehicleKind::Tram.width()).unwrap();
    let tram = travel(&mut sim, turn, VehicleKind::Tram, 40.0).unwrap();
    let following = travel(&mut sim, turn, VehicleKind::Tram, 75.0).unwrap();
    {
        let map = sim.map();
        let mut simultaneous = TramGrants::default();
        simultaneous.request(&map, tram, turn, 1, || true);
        simultaneous.request(&map, following, turn, 1, || true);
        assert_eq!(simultaneous.claim(tram).unwrap().state, ClaimState::Active);
        assert!(simultaneous.claim(following).is_none());
        simultaneous.release(tram);
        simultaneous.request(&map, following, turn, 2, || true);
        assert_eq!(simultaneous.claim(following).unwrap().state, ClaimState::Active);
    }
    let mut schedule = tram_movement_schedule();

    let mut straddled = false;
    let mut dual_active = 0;
    for _ in 0..3_000 {
        sim.tick(&mut schedule, &[]);
        let active = |id| {
            sim.read::<TramTransit>().grants.claim(id)
                .is_some_and(|claim| claim.state == ClaimState::Active)
        };
        dual_active += usize::from(active(tram) && active(following));
        if active(tram) && sim.world.vehicles[tram].it.get_travers()
            .is_some_and(|leg| leg.kind == TraverseKind::Turn(turn))
        {
            straddled = true;
            break;
        }
    }
    assert!(straddled);
    assert_eq!(dual_active, 0);
    sim.world.vehicles[tram].vehicle.wait_time = 100_000.0;
    sim.world.vehicles[tram].speed.0 = 0.0;

    let conflict = {
        let map = sim.map();
        let other = map.intersections()[turn.parent].turns().find(|other| {
            other.kind == TurnKind::Driving
                && map.lanes()[other.id.src].parent != map.lanes()[turn.src].parent
                && sim.read::<TramTransit>().grants.blocks(&map, None, other.id)
                && other.points.length() > 5.0
        }).unwrap().id;
        other
    };
    let challenger = travel(&mut sim, conflict, VehicleKind::Bus, 40.0).unwrap();
    let forbidden = sim.map().intersections()[turn.parent].find_turn(turn).unwrap().points.middle();
    assert!(spawn_driving_vehicle(
        &mut sim, VehicleKind::Truck, Transform::new_dir(forbidden, Vec3::X)
    ).is_none());

    let saved = sim.encode_slot(SnapshotRevision::new(1)).unwrap().into_snapshot_bytes();
    let mut resumed = Simulation::load_compressed_snapshot(&saved, MAX_SNAPSHOT_BYTES).unwrap();
    let mut resumed_schedule = tram_movement_schedule();
    let mut green = 0;
    let mut overlap = 0;
    for _ in 0..1_500 {
        sim.tick(&mut schedule, &[]);
        resumed.tick(&mut resumed_schedule, &[]);
        for world in [&sim, &resumed] {
            let grants = world.read::<TramTransit>();
            assert_eq!(grants.grants.claim(tram).unwrap().state, ClaimState::Active);
            assert!(grants.grants.claim(following).is_none());
        }
        let bus = &sim.world.vehicles[challenger];
        overlap += usize::from(sweep.overlaps(bus.trans.pos, Footprint::Disc(4.5)));
        let game_time = sim.read::<prototypes::GameTime>().seconds;
        green += usize::from(matches!(
            sim.map().lanes()[conflict.src].control.get_behavior(game_time),
            crate::map::TrafficBehavior::GREEN
        ));
    }
    assert!(green > 0);
    assert_eq!(overlap, 0);
    assert_eq!(sim.hashes(), resumed.hashes());
    sim.read::<crate::ParCommandBuffer<crate::world::VehicleEnt>>().kill(tram);
    crate::utils::scheduler::drain_commands(&mut sim);
    assert!(sim.read::<TramTransit>().grants.claim(tram).is_none());
    eprintln!("S2 stationary resume: conflicting active ticks={dual_active}, bus green ticks={green}, overlap ticks={overlap}, hashes equal after 1500 ticks, kill releases claim");
}

fn walker_route(
    sim: &Simulation,
    turn: TurnID,
    approach: f32,
) -> (Vec3, Itinerary) {
    use crate::map::{PathKind, TraverseDirection, TraverseKind};
    let map = sim.map();
    let entry = map.lanes()[turn.src].dir_from(turn.parent);
    let exit = map.lanes()[turn.dst].dir_from(turn.parent);
    let offset = |id: LaneID, from_joint| {
        let lane = &map.lanes()[id];
        lane.points.point_along(if from_joint == TraverseDirection::Forward {
            approach
        } else {
            lane.points.length() - approach
        })
    };
    let from = offset(turn.src, entry);
    let to = offset(turn.dst, exit);
    let itinerary = Itinerary::route(Tick(sim.get_tick()), from, to, &map, PathKind::Pedestrian)
        .expect("crosswalk route");
    assert!(itinerary.get_route().unwrap().reversed_route.iter()
        .any(|step| step.kind == TraverseKind::Turn(turn)));
    (from, itinerary)
}

#[test]
fn s2_road_and_pedestrian_pressure() {
    use crate::map::{LightPolicy, TraverseKind};
    use crate::transportation::{put_pedestrian_in_transport_grid, Location};

    let mut violations = Vec::new();
    for (lights, merge, forced) in [
        (true, false, true), (true, false, false), (false, true, false), (false, false, false),
    ] {
        let (mut sim, track) = tram_junction_with_walkways(lights, merge, !lights);
        if lights && !forced {
            sim.map_mut().update_intersection(track.parent, |joint| joint.light_policy = LightPolicy::NoLights);
        }
        let (sweep, road, crosswalk) = {
            let map = sim.map();
            let joint = &map.intersections()[track.parent];
            let mut probe = TramGrants::default();
            probe.request(&map, crate::VehicleID::default(), track, 1, || true);
            let mut roads: Vec<_> = joint.turns().filter(|turn| {
                turn.kind == TurnKind::Driving && probe.blocks(&map, None, turn.id)
            }).map(|turn| turn.id).collect();
            let source = map.lanes()[track.src].parent;
            let destination = map.lanes()[track.dst].parent;
            // Put freight on the crossing arm (through the merge when there is
            // no side arm), then exercise the same-phase and opposing turns.
            roads.sort_by_key(|turn| {
                let lane = |id| map.lanes()[id].parent;
                (lane(turn.src) == source, lane(turn.src) == destination, turn.src, turn.dst)
            });
            let truck = roads.first().copied();
            let turn_from = |arm, except: &[Option<TurnID>]| {
                joint.turns().filter(|turn| {
                    turn.kind == TurnKind::Driving
                        && map.lanes()[turn.id.src].parent == arm
                        && !except.contains(&Some(turn.id))
                }).min_by_key(|turn| {
                    let before = map.lanes()[turn.id.src].points.last_dir().unwrap().xy();
                    let after = map.lanes()[turn.id.dst].points.first_dir().unwrap().xy();
                    let right = before.cross(after) < -0.3;
                    (!probe.blocks(&map, None, turn.id), !right, turn.id)
                }).map(|turn| turn.id)
            };
            let car = turn_from(source, &[truck]);
            let bus = turn_from(destination, &[truck, car]);
            let crosswalk = joint.crosswalks().find(|turn| probe.blocks(&map, None, turn.id))
                .map(|turn| turn.id);
            assert!(crosswalk.is_some(), "all pressure fixtures require a conflicting crosswalk");
            assert_eq!(map.lanes()[track.src].control.is_light(), lights && forced);
            (Sweep::new(&map, track, VehicleKind::Tram.width()).unwrap(), [truck, car, bus], crosswalk)
        };
        let mut walkers = Vec::new();
        if crosswalk.is_some() {
            let lot = sim.map().lots().keys().next().expect("fixture residential lot");
            let house = sim.map_mut().build_house(lot).expect("fixture house");
            sim.write::<crate::map_dynamic::BuildingInfos>().insert(house);
            crate::souls::residence::on_house_built(&sim, house);
            sim.write::<crate::souls::residence::Residences>().by_building
                .get_mut(&house).unwrap().capacity = 6;
            for i in 0..6 {
                walkers.push((crate::souls::human::spawn_human(&mut sim, house).unwrap(), false, 1 + i * 19));
            }
        }
        let mut schedule = tram_movement_schedule();
        let mut tram = None;
        let mut traffic = [None; 4];
        let mut exits = [0; 6];
        let mut overlap = [0; 4];
        let mut previous = None;
        let mut stationary = 0;
        let mut longest_stationary = 0;
        let mut max_pending = 0;
        let mut expired = 0;
        let mut was_pending = None;
        for tick in 0..20_000 {
            if tram.is_none() {
                tram = travel(&mut sim, track, VehicleKind::Tram, 40.0);
            }
            for (i, (kind, turn, approach)) in [
                (VehicleKind::Truck, road[0], 24.0),
                (VehicleKind::Truck, road[0], 48.0),
                (VehicleKind::Car, road[1], 23.0),
                (VehicleKind::Bus, road[2], 27.0),
            ].into_iter().enumerate() {
                if traffic[i].is_none() {
                    traffic[i] = turn.and_then(|turn| travel(&mut sim, turn, kind, approach));
                }
            }
            for (id, moving, next) in &mut walkers {
                if !*moving && tick >= *next {
                    let (pos, route) = walker_route(&sim, crosswalk.unwrap(), 12.0);
                    if !sweep.overlaps(pos, Footprint::Disc(0.3)) {
                        let collider = put_pedestrian_in_transport_grid(&mut sim.write::<TransportGrid>(), pos);
                        sim.world.edit_human(*id, |human| {
                            human.trans.pos = pos;
                            human.location = Location::Outside;
                            human.collider = Some(collider);
                            human.it = route;
                        });
                        *moving = true;
                    }
                }
            }
            sim.tick(&mut schedule, &[]);
            let claim = tram.and_then(|id| sim.read::<TramTransit>().grants.claim(id));
            if let Some(claim) = claim {
                if claim.state == ClaimState::Pending {
                    max_pending = max_pending.max(sim.get_tick() - crate::INITIAL_TICK - claim.since);
                } else {
                    for (i, id) in traffic.iter().enumerate() {
                        if let Some(actor) = id.and_then(|id| sim.get(id)) {
                            let radius = actor.vehicle.kind.width() * 0.5;
                            overlap[if i <= 1 { 0 } else { i - 1 }] += usize::from(sweep.overlaps(actor.trans.pos, Footprint::Disc(radius)));
                        }
                    }
                    if walkers.iter().any(|&(id, moving, _)| {
                        moving && sim.get(id).is_some_and(|human| {
                            human.collider.is_some()
                                && sweep.overlaps(human.trans.pos, Footprint::Disc(0.3))
                        })
                    }) {
                        overlap[3] += 1;
                    }
                }
            } else if was_pending == tram && tram.is_some() {
                expired += 1;
            }
            was_pending = tram.filter(|_| claim.is_some_and(|claim| claim.state == ClaimState::Pending));
            if let Some(id) = tram {
                let actor = &sim.world.vehicles[id];
                if previous.is_some_and(|(prev_id, pos): (_, Vec3)| prev_id == id && pos.is_close(actor.trans.pos, 0.001)) {
                    stationary += 1;
                    longest_stationary = longest_stationary.max(stationary);
                } else {
                    stationary = 0;
                }
                previous = Some((id, actor.trans.pos));
            }

            let seconds = f64::from(sim.read::<prototypes::GameTime>().seconds);
            for (i, (slot, target)) in std::iter::once((&mut tram, Some(track.dst)))
                .chain(traffic.iter_mut().zip([road[0], road[0], road[1], road[2]].map(|turn| turn.map(|turn| turn.dst))))
                .enumerate()
            {
                if let Some(id) = *slot {
                    let actor = &sim.world.vehicles[id];
                    if actor.it.has_ended(seconds) && actor.it.get_travers().is_some_and(|step| Some(step.kind) == target.map(TraverseKind::Lane)) {
                        sim.read::<crate::ParCommandBuffer<crate::world::VehicleEnt>>().kill(id);
                        crate::utils::scheduler::drain_commands(&mut sim);
                        *slot = None;
                        exits[i] += 1;
                    }
                }
            }
            for (id, moving, next) in &mut walkers {
                if *moving && sim.get(*id).unwrap().it.has_ended(seconds) {
                    exits[5] += 1;
                    *moving = false;
                    *next = tick + 20;
                }
            }
        }
        eprintln!("S2 pressure 20000 ticks lights={lights} merge={merge} forced={forced}, exits tram/truck/truck/car/bus/walk={exits:?}, overlap truck/car/bus/walk={overlap:?}, expired={expired}, max_pending={max_pending}, longest_stationary={longest_stationary}");
        if overlap != [0; 4] || exits[0] == 0 || expired > 0 || longest_stationary > 3_000
            || (crosswalk.is_some() && exits[5] == 0)
        {
            violations.push((lights, merge, forced, overlap, expired, longest_stationary, exits));
        }
    }
    assert!(violations.is_empty(), "S2 sustained pressure gate: {violations:?}");
}
