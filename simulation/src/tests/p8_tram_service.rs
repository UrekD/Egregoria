use super::*;
use crate::map::{LanePatternBuilder, MapProject};
use crate::transportation::{spawn_driving_vehicle, VehicleKind};
use geom::{vec3, Transform};

fn street() -> (Simulation, LaneID, LaneID) {
    crate::tests::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    sim.apply_commands([&WorldCommand::MapMakeConnection {
        from: MapProject::ground(vec3(100., 200., 10.)),
        to: MapProject::ground(vec3(500., 200., 10.)),
        inter: None,
        pat: LanePatternBuilder::new().n_lanes(2).parking(false).build(),
    }]);
    let (driving, tram) = {
        let map = sim.map();
        let road = map.roads().values().next().unwrap();
        let lanes: Vec<_> = road
            .outgoing_lanes_from(road.src)
            .iter()
            .filter_map(|&(id, kind)| (kind == LaneKind::Driving).then_some(id))
            .collect();
        (lanes[0], lanes[1])
    };
    sim.map_mut().lanes[tram].kind = LaneKind::Tram;
    (sim, driving, tram)
}

fn stop(sim: &mut Simulation, lane: LaneID, offset: f32, tram: bool) -> Result<StopID, Rejection> {
    let (pos, dir) = sim.map().lanes()[lane].points.point_dir_along(offset);
    let command = if tram {
        WorldCommand::TransitAddTramStop { pos, dir }
    } else {
        WorldCommand::TransitAddStop { pos, dir: dir.xy() }
    };
    let prepared = prepare_with_work(sim, &command, &mut 100_000)?;
    apply(sim, &command, prepared)?;
    Ok(sim.read::<Transit>().stops.keys().last().unwrap())
}

#[test]
fn p8_tram_service_resolves_each_lane_and_clears_removed_stops() {
    let (mut sim, driving, tram) = street();
    let bus = stop(&mut sim, driving, 80., false).unwrap();
    let tram_stop = stop(&mut sim, tram, 80., true).unwrap();
    assert_eq!(sim.read::<Transit>().stored_stop_lane(bus).unwrap().0, driving);
    assert_eq!(sim.read::<Transit>().stored_stop_lane(tram_stop).unwrap().0, tram);
    assert!(sim.read::<TramTransit>().stops.contains(&tram_stop));

    let remove = WorldCommand::TransitRemoveStop { stop: tram_stop };
    let prepared = prepare_with_work(&sim, &remove, &mut 100_000).unwrap();
    apply(&mut sim, &remove, prepared).unwrap();
    assert!(sim.read::<TramTransit>().stops.is_empty());

    let tram_stop = stop(&mut sim, tram, 100., true).unwrap();
    sim.map_mut().lanes[tram].kind = LaneKind::Driving;
    on_topology_changed(&mut sim);
    assert!(!sim.read::<Transit>().stops.contains_key(tram_stop));
    assert!(sim.read::<TramTransit>().stops.is_empty());
    assert!(sim.read::<Transit>().stops.contains_key(bus));
}

#[test]
fn p8_tram_service_refuses_mixed_and_cross_mode_lines_without_mutation() {
    let (mut sim, driving, tram) = street();
    let bus = stop(&mut sim, driving, 100., false).unwrap();
    let a = stop(&mut sim, tram, 70., true).unwrap();
    let b = stop(&mut sim, tram, 150., true).unwrap();
    let line = insert_line(&mut sim.write::<Transit>(), vec![bus, bus], 0);
    let before = sim.hashes();
    for command in [
        WorldCommand::TransitCreateLine { stops: vec![bus, a] },
        WorldCommand::TransitEditLine { line, stops: vec![a, b] },
    ] {
        assert!(matches!(
            prepare_with_work(&sim, &command, &mut 100_000),
            Err(Rejection::ModeMismatch)
        ));
        assert_eq!(sim.hashes(), before);
    }
    assert!(matches!(
        prepare_with_work(
            &sim,
            &WorldCommand::TransitCreateLine { stops: vec![a, a] },
            &mut 100_000,
        ),
        Err(Rejection::InvalidConnection)
    ));
}

#[test]
fn p8_tram_service_track_cost_only_weights_tram_lanes() {
    let stock = LanePatternBuilder::new().parking(false).build();
    let mut tram = stock.clone();
    tram.lanes_forward[0].0 = LaneKind::Tram;
    tram.lanes_backward[0].0 = LaneKind::Tram;
    let stock_cost = Government::connection_cost_at_length(200., &stock).unwrap();
    let tram_cost = Government::connection_cost_at_length(200., &tram).unwrap();
    assert_eq!(tram_cost, stock_cost + Money::new_bucks(6 * 6));
}

#[test]
fn p8_tram_service_upkeep_samples_tram_only_ticks() {
    use crate::economy::accrue_transit_upkeep;
    use crate::GameTime;

    let (mut sim, _, _) = street();
    let bus = spawn_driving_vehicle(
        &mut sim,
        VehicleKind::Bus,
        Transform::new(vec3(200., 180., 0.)),
    )
    .unwrap();
    sim.world.vehicles[bus].vehicle.kind = VehicleKind::Tram;
    let line = insert_line(&mut sim.write::<Transit>(), Vec::new(), 0);
    sim.write::<Transit>().runs.insert(bus, BusRun {
        line,
        next_stop_idx: 0,
        dwell_until: None,
        leg_started: Tick(0),
        failures: 0,
    });
    sim.write::<GameTime>().tick.0 += 1;
    accrue_transit_upkeep(sim.world(), &sim.resources);
    assert_eq!(sim.read::<TramTransit>().tram_pending, 1);
}
