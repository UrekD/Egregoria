use crate::map::{
    stage_ring_edit, IntersectionID, LaneKind, LanePatternBuilder, MapProject,
    MiniRoundaboutAction, TraverseKind, MAX_WATER_BATCH_WORK, MINI_SPEED_MPS,
};
use crate::map_dynamic::Itinerary;
use crate::tests::{init_test_simulation, TestCtx};
use crate::transportation::{spawn_driving_vehicle, VehicleKind};
use crate::Simulation;
use geom::{vec3, Transform, Vec3};
use prototypes::Tick;

pub(crate) fn mini(ctx: &TestCtx) -> IntersectionID {
    let center = vec3(260.0, 260.0, 0.0);
    let mut map = ctx.g.map_mut();
    let junction = map.add_intersection(center);
    for delta in [Vec3::X, Vec3::Y, -Vec3::X, -Vec3::Y] {
        let pattern = LanePatternBuilder::new()
            .parking(false)
            .sidewalks(true)
            .build();
        map.make_connection(
            MapProject {
                kind: crate::map::ProjectKind::Intersection(junction),
                pos: center,
            },
            MapProject::ground(center + delta * 95.0),
            None,
            &pattern,
        )
        .unwrap();
    }
    let edit = stage_ring_edit(&map, junction, MiniRoundaboutAction::Install, &mut {
        MAX_WATER_BATCH_WORK
    })
    .unwrap();
    map.commit_projected_ring_edit(edit).unwrap();
    map.update();
    junction
}

#[test]
fn p11_mini_movement_creeping_bus_reserves_exit_space_and_releases_it() {
    init_test_simulation();
    let mut ctx = TestCtx::new();
    let junction = mini(&ctx);
    let (incoming, outgoing, start, heading, blocked, exit_dir) = {
        let map = ctx.g.map();
        let turn = map
            .get(junction)
            .unwrap()
            .turns()
            .find(|turn| turn.kind == crate::map::TurnKind::Driving)
            .unwrap();
        let from = map.get(turn.id.src).unwrap();
        let to = map.get(turn.id.dst).unwrap();
        assert_eq!(to.kind, LaneKind::Driving);
        let (start, heading) = from.points.point_dir_along(from.points.length() - 8.0);
        let (blocked, exit_dir) = to.points.point_dir_along(6.0);
        (from.id, to.id, start, heading, blocked, exit_dir)
    };
    let car = spawn_driving_vehicle(
        &mut ctx.g,
        VehicleKind::Car,
        Transform::new_dir(start, heading),
    )
    .unwrap();
    let route = Itinerary::route_to_lane(Tick(0), start, &ctx.g.map(), outgoing, 55.0).unwrap();
    ctx.g.world.vehicles[car].it = route;
    let bus = spawn_driving_vehicle(
        &mut ctx.g,
        VehicleKind::Bus,
        Transform::new_dir(blocked, exit_dir),
    )
    .unwrap();
    ctx.g.world.vehicles[bus].speed.0 = 0.6;
    let mut schedule = Simulation::schedule();
    for _ in 0..100 {
        ctx.g.tick(&mut schedule, []);
        ctx.g.world.vehicles[bus].speed.0 = 0.6;
        let actor = &ctx.g.world.vehicles[car];
        assert_eq!(
            actor.it.get_travers().unwrap().kind,
            TraverseKind::Lane(incoming)
        );
    }
    ctx.g.world.vehicles[bus].trans.pos.z += 8.0;
    let mut entered = false;
    for _ in 0..2500 {
        ctx.g.tick(&mut schedule, []);
        let actor = &ctx.g.world.vehicles[car];
        if matches!(actor.it.get_travers().map(|t| t.kind), Some(TraverseKind::Turn(t)) if t.parent == junction)
        {
            assert!(
                actor.speed.0 <= MINI_SPEED_MPS + 0.01,
                "speed {}",
                actor.speed.0
            );
            entered = true;
        }
        if entered
            && actor
                .it
                .get_travers()
                .is_some_and(|t| t.kind == TraverseKind::Lane(outgoing))
        {
            return;
        }
    }
    panic!("vehicle did not clear the mini after the exit reopened");
}

#[test]
fn p11_mini_movement_resumes_an_occupied_tail() {
    use crate::map_dynamic::transit::simulation_elapsed_ticks;
    use crate::transportation::{junction_admission::JunctionAdmission, TransportGrid};
    use common::saveload::{Bincode, Encoder};

    let mut ctx = TestCtx::new();
    let junction = mini(&ctx);
    let (to, start, heading) = {
        let map = ctx.g.map();
        let turn = map
            .get(junction)
            .unwrap()
            .turns()
            .find(|turn| turn.kind == crate::map::TurnKind::Driving)
            .unwrap();
        let from = map.get(turn.id.src).unwrap();
        let (start, heading) = from.points.point_dir_along(from.points.length() - 20.0);
        (turn.id.dst, start, heading)
    };
    let bus = spawn_driving_vehicle(
        &mut ctx.g,
        VehicleKind::Bus,
        Transform::new_dir(start, heading),
    )
    .unwrap();
    let route = Itinerary::route_to_lane(Tick(0), start, &ctx.g.map(), to, 55.0).unwrap();
    ctx.g.world.vehicles[bus].it = route;
    let mut schedule = Simulation::schedule();
    let mut tail = false;
    for _ in 0..3000 {
        ctx.g.tick(&mut schedule, []);
        let admission = ctx.g.read::<JunctionAdmission>();
        if admission.junction_crossing_count(junction) != 0
            && ctx.g.world.vehicles[bus]
                .it
                .get_travers()
                .is_some_and(|step| step.kind == TraverseKind::Lane(to))
        {
            tail = true;
            break;
        }
    }
    assert!(
        tail,
        "bus never reached the receiving lane with a continuing tail"
    );
    let mut work = MAX_WATER_BATCH_WORK;
    {
        let map = ctx.g.map();
        let removal =
            stage_ring_edit(&map, junction, MiniRoundaboutAction::Remove, &mut work).unwrap();
        assert_eq!(
            crate::map_dynamic::road_edit_lifecycle::LocalUseProof::prepare(
                &ctx.g,
                &map,
                &removal.delta,
                &mut work
            )
            .err(),
            Some(crate::world_command::Rejection::BusyConflict)
        );
    }
    let records = ctx
        .g
        .read::<JunctionAdmission>()
        .mini_continuations(&ctx.g.map(), ctx.g.world(), &mut work)
        .unwrap();
    assert_eq!(records.len(), 1);
    let geometry = ctx
        .g
        .map()
        .mini_geometry_record(junction, &mut work)
        .unwrap();
    let mut reopened: Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
    reopened
        .map_mut()
        .restore_mini_geometry(geometry, &mut work)
        .unwrap();
    let validate =
        |reopened: &Simulation,
         records: &[crate::transportation::junction_admission::MiniContinuation]| {
            reopened
                .write::<JunctionAdmission>()
                .restore_mini_continuations(
                    &reopened.map(),
                    reopened.world(),
                    &reopened.read::<TransportGrid>(),
                    simulation_elapsed_ticks(&reopened).0,
                    records,
                    &mut { MAX_WATER_BATCH_WORK },
                )
        };
    assert!(validate(&reopened, &[records[0], records[0]]).is_err());
    assert_eq!(
        validate(&reopened, &[]),
        Err("missing mini exit continuation")
    );
    let speed = reopened.world.vehicles[bus].speed.0;
    reopened.world.vehicles[bus].speed.0 = MINI_SPEED_MPS + 1.0;
    assert!(
        validate(&reopened, &records).is_err(),
        "overspeed tail reopened"
    );
    reopened.world.vehicles[bus].speed.0 = speed;
    let heading = reopened.world.vehicles[bus].trans.dir;
    reopened.world.vehicles[bus].trans.dir = Vec3::ZERO;
    assert!(
        validate(&reopened, &records).is_err(),
        "invalid heading reopened"
    );
    reopened.world.vehicles[bus].trans.dir = heading;
    let actor = &mut reopened.world.vehicles[bus];
    let itinerary = actor.it.clone();
    actor.it.prepend_local_path([actor.trans.pos + 3.0 * heading.xy().perpendicular().z0()]);
    assert!(
        validate(&reopened, &records).is_err(),
        "off-path waypoint reopened"
    );
    reopened.world.vehicles[bus].it = itinerary;
    validate(&reopened, &records).unwrap();
    let mut reopened_schedule = Simulation::schedule();
    for _ in 0..200 {
        ctx.g.tick(&mut schedule, []);
        reopened.tick(&mut reopened_schedule, []);
        let a = &ctx.g.world.vehicles[bus];
        let b = &reopened.world.vehicles[bus];
        assert_eq!(a.trans, b.trans);
        assert_eq!(a.speed.0, b.speed.0);
        assert_eq!(
            Bincode::encode(&a.it).unwrap(),
            Bincode::encode(&b.it).unwrap()
        );
    }
    assert_eq!(
        reopened
            .read::<JunctionAdmission>()
            .junction_crossing_count(junction),
        0
    );
}

#[test]
fn p11_mini_movement_stopped_exit_must_face_the_fitted_turn() {
    use crate::map_dynamic::transit::simulation_elapsed_ticks;
    use crate::transportation::{
        junction_admission::JunctionAdmission, transport_grid_synchronize, TransportGrid,
    };

    let mut ctx = TestCtx::new();
    let junction = mini(&ctx);
    let (to, start, heading) = {
        let map = ctx.g.map();
        let turn = map
            .get(junction)
            .unwrap()
            .turns()
            .find(|turn| turn.kind == crate::map::TurnKind::Driving)
            .unwrap();
        let lane = map.get(turn.id.src).unwrap();
        let (start, heading) = lane.points.point_dir_along(lane.points.length() - 12.0);
        (turn.id.dst, start, heading)
    };
    let bus = spawn_driving_vehicle(
        &mut ctx.g,
        VehicleKind::Bus,
        Transform::new_dir(start, heading),
    )
    .unwrap();
    let route = Itinerary::route_to_lane(Tick(0), start, &ctx.g.map(), to, 50.0).unwrap();
    ctx.g.world.vehicles[bus].it = route;
    let tick = (0..1000).find(|_| {
        ctx.tick_fast();
        matches!(
            ctx.g.world.vehicles[bus].it.get_travers().map(|step| step.kind),
            Some(TraverseKind::Turn(turn)) if turn.parent == junction
        )
    });
    assert!(tick.is_some());
    let actor = &mut ctx.g.world.vehicles[bus];
    actor.it = Itinerary::NONE;
    actor.speed.0 = 0.0;
    let heading = actor.trans.dir;
    let capture = |sim: &Simulation| {
        sim.read::<JunctionAdmission>()
            .mini_continuations(&sim.map(), sim.world(), &mut { MAX_WATER_BATCH_WORK })
            .unwrap()
    };
    let records = capture(&ctx.g);
    assert_eq!(records.len(), 1);
    let validate = |sim: &Simulation| {
        sim.write::<JunctionAdmission>().restore_mini_continuations(
            &sim.map(),
            sim.world(),
            &sim.read::<TransportGrid>(),
            simulation_elapsed_ticks(sim).0,
            &records,
            &mut { MAX_WATER_BATCH_WORK },
        )
    };
    transport_grid_synchronize(&mut ctx.g.world, &mut ctx.g.resources);
    validate(&ctx.g).unwrap();
    ctx.g.world.vehicles[bus].trans.dir = heading.xy().perpendicular().z0();
    transport_grid_synchronize(&mut ctx.g.world, &mut ctx.g.resources);
    assert!(validate(&ctx.g).is_err(), "sideways stopped exit reopened");
}

#[test]
fn p11_mini_movement_dormant_rings_do_no_arbitration_work() {
    use crate::transportation::junction_admission::JunctionAdmission;

    let mut ctx = TestCtx::new();
    use crate::transportation::{transport_grid_synchronize, TransportGrid};

    let junction = mini(&ctx);
    let (road, approach) = {
        let map = ctx.g.map();
        let road = map.get(junction).unwrap().roads[0];
        (road, map.get(road).unwrap().other_end(junction).unwrap())
    };
    ctx.g.map_mut().install_junction_rules(
        approach,
        crate::map::JunctionRules::new(vec![(road, crate::map::ApproachRole::Stop)], vec![])
            .unwrap(),
    );
    let house = ctx.build_house_near(geom::vec2(330.0, 260.0));
    let passenger = crate::souls::human::spawn_human(&mut ctx.g, house).unwrap();
    let far = vec3(800.0, 800.0, 0.0);
    let remote = spawn_driving_vehicle(&mut ctx.g, VehicleKind::Car, Transform::new(far)).unwrap();
    transport_grid_synchronize(&mut ctx.g.world, &mut ctx.g.resources);
    let handle = ctx.g.world.vehicles[remote].collider.unwrap().0;
    ctx.g.world.vehicles[remote].trans.pos.x += 1.0;
    spawn_driving_vehicle(
        &mut ctx.g,
        VehicleKind::Car,
        Transform::new(far + 30.0 * Vec3::X),
    )
    .unwrap();
    let mut grid = ctx.g.write::<TransportGrid>();
    grid.take_admission_work();
    grid.refresh_mini_colliders(&ctx.g.map(), ctx.g.world());
    assert_eq!(
        grid.take_admission_work(),
        (0, 0, 1),
        "bound insertion touched unrelated cells or colliders"
    );
    assert_eq!(
        grid.get(handle).unwrap().0,
        far.xy(),
        "remote insert resynchronized the original collider"
    );
    assert!(grid.active_minis().is_empty());
    drop(grid);
    {
        let (world, resources) = ctx.g.world_res();
        world.edit_human(passenger, |human| {
            human.location = crate::transportation::Location::Transit(remote);
            crate::map_dynamic::Router::alight(passenger, human, far + 10.0 * Vec3::Y, resources);
        });
    }
    let mut grid = ctx.g.write::<TransportGrid>();
    grid.take_admission_work();
    grid.refresh_mini_colliders(&ctx.g.map(), ctx.g.world());
    assert_eq!(
        grid.take_admission_work(),
        (0, 0, 1),
        "bus alight touched unrelated cells or colliders"
    );
    assert_eq!(grid.get(handle).unwrap().0, far.xy());
    assert!(grid.active_minis().is_empty());
    drop(grid);

    let mut schedule = Simulation::schedule();
    ctx.g.tick(&mut schedule, []);
    let work = ctx.g.read::<JunctionAdmission>().mini_work();
    assert_eq!(work.active, 0);
    assert_eq!(work.candidates, 0);
    assert_eq!(work.segment_checks, 0);
}

#[test]
fn p11_mini_scoped_access_uses_the_prepared_projection_and_epoch() {
    use crate::map_dynamic::road_edit_lifecycle::{LocalUseProof, PreparedAccessEffects};
    use crate::transportation::TransportGrid;

    let mut ctx = TestCtx::new();
    let junction = mini(&ctx);
    let stop = {
        use crate::map_dynamic::Transit;
        use crate::world_command::WorldCommand;
        let (pos, dir) = {
            let map = ctx.g.map();
            let lane = map
                .lanes()
                .values()
                .find(|lane| lane.kind == LaneKind::Driving && lane.src == junction)
                .unwrap();
            lane.points.point_dir_along(lane.points.length() * 0.75)
        };
        ctx.apply(&[WorldCommand::TransitAddStop { pos, dir: dir.xy() }]);
        let stop = ctx.g.read::<Transit>().stops.keys().next().unwrap();
        stop
    };
    let mut work = MAX_WATER_BATCH_WORK;
    let (edit, projected, trial) = {
        let map = ctx.g.map();
        let edit =
            stage_ring_edit(&map, junction, MiniRoundaboutAction::Remove, &mut work).unwrap();
        let mut projected = map.clone();
        let projected_edit = stage_ring_edit(
            &projected,
            junction,
            MiniRoundaboutAction::Remove,
            &mut work,
        )
        .unwrap();
        projected
            .commit_projected_ring_edit(projected_edit)
            .unwrap();

        let proof = LocalUseProof::prepare(&ctx.g, &map, &edit.delta, &mut work).unwrap();
        let trial = PreparedAccessEffects::prepare(
            &ctx.g,
            &map,
            &projected,
            &edit.delta,
            &proof,
            &mut work,
        )
        .unwrap();
        assert!(trial.matches(&ctx.g, &map));
        (edit, projected, trial)
    };
    let epoch = ctx.g.read::<TransportGrid>().edit_epoch();
    let removal = crate::world_command::WorldCommand::TransitRemoveStop { stop };
    let prepared =
        crate::map_dynamic::transit::prepare_with_work(&ctx.g, &removal, &mut work).unwrap();
    crate::map_dynamic::transit::apply(&mut ctx.g, &removal, prepared).unwrap();
    assert_eq!(ctx.g.read::<TransportGrid>().edit_epoch(), epoch);
    assert!(
        !trial.matches(&ctx.g, &ctx.g.map()),
        "stop removal left the plan current"
    );
    let effects = {
        let map = ctx.g.map();
        let prepare = |work: &mut usize| {
            let proof = LocalUseProof::prepare(&ctx.g, &map, &edit.delta, work).unwrap();
            PreparedAccessEffects::prepare(&ctx.g, &map, &projected, &edit.delta, &proof, work)
                .unwrap()
        };
        let trial = prepare(&mut work);
        assert!(trial.matches(&ctx.g, &map));
        ctx.g.write::<TransportGrid>().maintain_deterministic();
        assert!(!trial.matches(&ctx.g, &map));
        prepare(&mut work)
    };
    ctx.g.map_mut().commit_projected_ring_edit(edit).unwrap();
    let covered = effects.apply(&mut ctx.g);
    assert_eq!(
        (covered.walking, covered.driving),
        ctx.g.map().directed_route_revision()
    );
    assert!(!ctx.g.map().has_mini(junction));
}

#[test]
fn p11_mini_scoped_use_proof_checks_off_route_body_and_deck() {
    use crate::map_dynamic::road_edit_lifecycle::LocalUseProof;
    use crate::transportation::{TransportGrid, TransportState, TransportationGroup};
    use crate::world_command::Rejection;

    let ctx = TestCtx::new();
    let junction = mini(&ctx);
    let mut work = MAX_WATER_BATCH_WORK;
    let map = ctx.g.map();
    let edit = stage_ring_edit(&map, junction, MiniRoundaboutAction::Remove, &mut work).unwrap();
    let mut paths = Vec::new();
    for (&id, old) in &edit.delta.before_lanes {
        let new = edit.delta.lanes.get(&id).unwrap();
        if !old.points.iter().eq(new.points.iter()) {
            paths.extend([&old.points, &new.points]);
        }
    }
    for [old, new] in edit.delta.junctions.values() {
        for joint in [old, new].into_iter().flatten() {
            paths.extend(joint.turns().map(|turn| &turn.points));
        }
    }

    let pos = edit
        .delta
        .before_lanes
        .values()
        .filter(|lane| lane.kind == LaneKind::Driving)
        .find_map(|lane| {
            let after = edit.delta.lanes.get(&lane.id)?;
            if lane.points.iter().eq(after.points.iter()) {
                return None;
            }
            [0.2, 0.4, 0.6, 0.8].into_iter().find_map(|t| {
                let (p, dir) = lane.points.point_dir_along(lane.points.length() * t);
                let side = dir.xy().perpendicular().z0();
                [-1.25, 1.25]
                    .into_iter()
                    .map(|offset| p + side * offset)
                    .find(|&p| {
                        paths
                            .iter()
                            .all(|path| path.project_dist2(p) > 0.9_f32.powi(2))
                    })
            })
        })
        .expect("an off-route position on the changed driving deck");
    let handle = ctx.g.write::<TransportGrid>().insert(
        pos.xy(),
        TransportState {
            height: pos.z + 6.0,
            radius: 0.3,
            group: TransportationGroup::Pedestrians,
            ..Default::default()
        },
    );
    let check = || LocalUseProof::prepare(&ctx.g, &map, &edit.delta, &mut { MAX_WATER_BATCH_WORK });
    assert!(check().is_ok());
    ctx.g
        .write::<TransportGrid>()
        .get_mut(handle)
        .unwrap()
        .1
        .height = pos.z;
    assert_eq!(check().err(), Some(Rejection::BusyConflict));
}
