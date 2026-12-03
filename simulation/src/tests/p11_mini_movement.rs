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
    let validate = |records: &[crate::transportation::junction_admission::MiniContinuation]| {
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
    assert!(validate(&[records[0], records[0]]).is_err());
    assert_eq!(validate(&[]), Err("missing mini exit continuation"));
    validate(&records).unwrap();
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
fn p11_mini_movement_dormant_rings_do_no_arbitration_work() {
    use crate::transportation::junction_admission::JunctionAdmission;

    let mut ctx = TestCtx::new();
    mini(&ctx);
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
    let mut work = MAX_WATER_BATCH_WORK;
    let (edit, effects) = {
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
        ctx.g.write::<TransportGrid>().maintain_deterministic();
        assert!(!trial.matches(&ctx.g, &map));
        let proof = LocalUseProof::prepare(&ctx.g, &map, &edit.delta, &mut work).unwrap();
        let effects = PreparedAccessEffects::prepare(
            &ctx.g,
            &map,
            &projected,
            &edit.delta,
            &proof,
            &mut work,
        )
        .unwrap();
        assert!(effects.matches(&ctx.g, &map));
        (edit, effects)
    };
    ctx.g.map_mut().commit_projected_ring_edit(edit).unwrap();
    let covered = effects.apply(&mut ctx.g);
    assert_eq!(
        (covered.walking, covered.driving),
        ctx.g.map().directed_route_revision()
    );
    assert!(!ctx.g.map().has_mini(junction));
}
