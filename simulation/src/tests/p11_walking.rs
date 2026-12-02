use super::{crossings, junction_attachment, road_options};
use crate::economy::Government;
use crate::map::building_parking::{parking_entrance_near, GarageKind};
use crate::map::{
    ConnectionError, IntersectionID, LanePatternBuilder, MapProject, PathEndpoint, ProjectKind,
    RoadSides, SmallRoadPreset, WaterTopologyWork,
};
use crate::transportation::{junction_admission::JunctionAdmission, DrivewayTraffic};
use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};
use crate::Simulation;
use geom::vec3;

fn accepted(sim: &Simulation) {
    let outcomes = sim.read::<CommandOutcomes>();
    assert_eq!(outcomes.accepted, [0], "{:?}", outcomes.last);
}

fn junction_stamp(sim: &Simulation, joint: IntersectionID) -> u64 {
    let map = sim.map();
    let junction = map.get(joint).unwrap();
    common::hash_u64((
        joint,
        junction.pos.x.to_bits(),
        junction.pos.y.to_bits(),
        junction.pos.z.to_bits(),
        &junction.roads,
    ))
}

#[test]
fn p11_walking_same_key_curb_edit_invalidates_a_stamped_junction() {
    let (mut sim, joint) = junction_attachment::t_junction();
    let (from, to, arm, arms, pos) = {
        let map = sim.map();
        let junction = map.get(joint).unwrap();
        (
            map.pick_path_ground(34_000, 26_000).unwrap(),
            map.pick_path_junction(joint).unwrap(),
            junction.roads[0],
            junction.roads.clone(),
            junction.pos,
        )
    };
    let (edit, _) = road_options::preview(
        &sim,
        arm,
        LanePatternBuilder::new().sidewalk_sides(RoadSides::Right),
    )
    .unwrap();
    sim.apply_commands([&edit]);
    accepted(&sim);
    {
        let map = sim.map();
        assert_eq!(map.get(joint).unwrap().roads, arms);
        assert_eq!(map.get(joint).unwrap().pos, pos);
        let fresh = map.pick_path_junction(joint).expect("still eligible");
        assert_ne!(fresh, to);
    }
    let command = WorldCommand::MapMakeWalkingPath { from, to, control: None };
    let stale = Rejection::WaterConnection(ConnectionError::Stale);
    assert_eq!(command.preview(&sim).err(), Some(stale));
    let before = sim.hashes();
    let history = sim.construction_history.retained_bytes();
    sim.apply_commands([&command]);
    assert_eq!(sim.read::<CommandOutcomes>().walking_path(0), Some(Err(stale)));
    assert_eq!(sim.hashes(), before);
    assert_eq!(sim.construction_history.retained_bytes(), history);
}

fn wide_junction(mixed: bool) -> (Simulation, IntersectionID) {
    super::super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let wide = SmallRoadPreset::PedestrianStreet.lane_pattern();
    for (x, y, pattern) in [
        (100.0, 200.0, wide.clone()),
        (500.0, 340.0, if mixed { LanePatternBuilder::new().build() } else { wide }),
    ] {
        let from = {
            let map = sim.map();
            map.intersections()
                .values()
                .find(|joint| joint.pos.x == 300.0)
                .map_or_else(
                    || MapProject::ground(vec3(300.0, 200.0, 0.0)),
                    |joint| MapProject { pos: joint.pos, kind: ProjectKind::Intersection(joint.id) },
                )
        };
        sim.apply_commands([&WorldCommand::MapMakeConnection {
            from,
            to: MapProject::ground(vec3(x, y, 0.0)),
            inter: None,
            pat: pattern,
        }]);
        accepted(&sim);
    }
    let joint = sim.map().intersections().values().find(|joint| joint.roads.len() == 2).unwrap().id;
    (sim, joint)
}

#[test]
fn p11_walking_wide_junctions_refuse_picks_and_direct_commands() {
    for mixed in [false, true] {
        let (mut sim, joint) = wide_junction(mixed);
        let expected = junction_stamp(&sim, joint);
        let command = {
            let map = sim.map();
            let pos = map.get(joint).unwrap().pos;
            assert!(map.pick_path_attachment(ProjectKind::Intersection(joint), pos).is_none());
            WorldCommand::MapMakeWalkingPath {
                from: map.pick_path_ground(31_000, 15_000).unwrap(),
                to: PathEndpoint::Junction { joint, expected },
                control: None,
            }
        };
        let reason = command.preview(&sim).unwrap_err();
        assert_eq!(reason, Rejection::InvalidConnection);
        let before = sim.hashes();
        sim.apply_commands([&command]);
        assert_eq!(sim.read::<CommandOutcomes>().walking_path(0), Some(Err(reason)));
        assert_eq!(sim.hashes(), before);
    }
}

#[test]
fn p11_walking_unrelated_claims_do_not_change_invalid_request_work() {
    let (sim, joint) = junction_attachment::t_junction();
    let map = sim.map();
    let road = map.get(joint).unwrap().roads[0];
    let on_curb = map.pick_path_sidewalk(road, crate::map::RoadSide::Right, 5_000).unwrap();
    let turn = map.get(joint).unwrap().turns().next().unwrap().id;
    let sparse = JunctionAdmission::default();
    let mut dense = JunctionAdmission::default();
    let mut owners = slotmapd::SlotMap::<crate::VehicleID, ()>::with_key();
    for _ in 0..128 {
        dense.seed_saved_vehicle_claim(owners.insert(()), turn, 0);
    }
    let inspect = |admission: &JunctionAdmission| {
        let mut work = WaterTopologyWork::new();
        work.remaining = 1_000_000;
        // A path cannot run from a curb to itself. It needs no occupancy proof.
        let error = map.prepare_walking_path(on_curb, on_curb, None, admission, &mut work).err();
        (error, work.remaining)
    };
    assert_eq!(inspect(&sparse).0, Some(ConnectionError::InvalidEndpoint));
    assert_eq!(inspect(&dense), inspect(&sparse));
}

#[test]
fn p11_walking_final_leg_refusal_leaves_live_state_intact_with_or_without_parking() {
    for parking in [false, true] {
        let (mut sim, _) = road_options::fixture();
        crossings::second_road(&mut sim, 270.0);
        if parking {
            let entrance = parking_entrance_near(&sim.map(), vec3(150.0, 219.0, 0.0)).unwrap();
            sim.apply_commands([&WorldCommand::MapPlaceParkingGarage {
                kind: GarageKind::MultiStorey,
                entrance,
            }]);
            accepted(&sim);
            assert!(sim.read::<DrivewayTraffic>().site_count() > 0);
        }
        let command = crossings::path(&sim, (30_000, 17_000), (30_000, 31_000));
        command.preview(&sim).unwrap();
        let before = sim.hashes();
        let balance = sim.read::<Government>().money;
        let history = sim.construction_history.retained_bytes();
        let reason = Rejection::WaterConnection(ConnectionError::Stale);
        crate::map::refuse_final_walking_leg(|| sim.apply_commands([&command]));
        assert_eq!(sim.read::<CommandOutcomes>().walking_path(0), Some(Err(reason)));
        assert_eq!(sim.hashes(), before, "parking: {parking}");
        assert_eq!(sim.read::<Government>().money, balance);
        assert_eq!(sim.construction_history.retained_bytes(), history);
        sim.apply_commands([&command]);
        accepted(&sim);
        assert_eq!(crossings::crossing_paths(&sim).len(), 3);
    }
}
