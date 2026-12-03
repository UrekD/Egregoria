use crate::map::{
    stage_ring_edit, ConnectionError, IntersectionID, LanePatternBuilder, Map, MapProject,
    MiniRoundaboutAction, ProjectKind, MAX_WATER_BATCH_WORK,
};
use crate::Simulation;
use geom::{vec3, Vec3};

fn ground(pos: Vec3) -> MapProject {
    MapProject {
        kind: ProjectKind::Ground,
        pos,
    }
}

fn junction(map: &mut Map, offsets: &[Vec3], curbs: bool) -> IntersectionID {
    junction_at(map, geom::vec2(260.0, 260.0), offsets, curbs)
}

fn junction_at(map: &mut Map, center: geom::Vec2, offsets: &[Vec3], curbs: bool) -> IntersectionID {
    let center = center.z(map.environment().height(center).unwrap());
    let joint = map.add_intersection(center);
    let pattern = LanePatternBuilder::new()
        .parking(curbs)
        .sidewalks(curbs)
        .build();
    for &offset in offsets {
        map.make_connection(
            MapProject {
                kind: ProjectKind::Intersection(joint),
                pos: center,
            },
            ground(center + offset),
            None,
            &pattern,
        )
        .unwrap();
    }
    map.update();
    joint
}

const FOUR_ARMS: [Vec3; 4] = [
    Vec3::new(95.0, 0.0, 0.0),
    Vec3::new(0.0, 95.0, 0.0),
    Vec3::new(-95.0, 0.0, 0.0),
    Vec3::new(0.0, -95.0, 0.0),
];

#[test]
fn p11_mini_fits_exact_radius_on_stock_arms() {
    super::init_test_simulation();
    for curbs in [false, true] {
        let sim = Simulation::new_authored_flat(2, 6042).unwrap();
        let mut map = sim.map_mut();
        let joint = junction(&mut map, &FOUR_ARMS, curbs);
        let mut work = MAX_WATER_BATCH_WORK;
        stage_ring_edit(&map, joint, MiniRoundaboutAction::Install, &mut work)
            .expect("symmetric stock arms fit a mini");
    }
}

#[test]
fn p11_mini_fit_charges_the_shared_budget() {
    super::init_test_simulation();
    let sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let mut map = sim.map_mut();
    let joint = junction(&mut map, &FOUR_ARMS, false);
    assert_eq!(
        stage_ring_edit(&map, joint, MiniRoundaboutAction::Install, &mut 0).unwrap_err(),
        ConnectionError::WorkLimit
    );
}

fn fitted(map: &mut Map, offsets: &[Vec3], curbs: bool) -> IntersectionID {
    let joint = junction(map, offsets, curbs);
    install(map, joint);
    joint
}

fn install(map: &mut Map, joint: IntersectionID) {
    let edit = stage_ring_edit(map, joint, MiniRoundaboutAction::Install, &mut {
        MAX_WATER_BATCH_WORK
    })
    .expect("fixture fits a mini");
    map.commit_projected_ring_edit(edit).unwrap();
    map.update();
}

#[test]
fn p11_mini_projection_commits_the_mapped_paths_and_restores_ordinary_lights() {
    use crate::map::{LightPolicy, RingPolicy, TurnKind};
    super::init_test_simulation();
    for arms in [&FOUR_ARMS[..3], FOUR_ARMS.as_slice()] {
        let sim = Simulation::new_authored_flat(2, 6042).unwrap();
        let mut map = sim.map_mut();
        let joint = junction(&mut map, arms, true);
        map.try_update_intersection(joint, |junction| {
            junction.light_policy = LightPolicy::Lights
        })
        .unwrap();
        let mut work = MAX_WATER_BATCH_WORK;
        let edit = stage_ring_edit(&map, joint, MiniRoundaboutAction::Install, &mut work).unwrap();
        let geometry = edit.geometry.unwrap();
        let Some(RingPolicy::Mini(policy)) = edit.after else {
            panic!("expected a mini policy");
        };
        assert_eq!(geometry.radius, f32::from(policy.radius_m));
        let projected = edit.delta.junctions[&joint][1].clone();
        assert_eq!(projected.turn_policy, map.intersections[joint].turn_policy);
        assert_eq!(projected.light_policy, LightPolicy::Lights);
        assert!(projected
            .turns()
            .any(|turn| turn.kind == TurnKind::Crosswalk));
        assert!(edit.outlines[1].len() >= arms.len());
        let keys = map.lanes().keys().collect::<Vec<_>>();
        let lane_controls = |map: &Map| {
            use common::saveload::{Bincode, Encoder};
            keys.iter()
                .map(|lane| Bincode::encode(&map.lanes()[*lane].control).unwrap())
                .collect::<Vec<_>>()
        };
        let ordinary_controls = lane_controls(&map);

        map.commit_projected_ring_edit(edit).unwrap();
        assert_eq!(map.lanes().keys().collect::<Vec<_>>(), keys);
        assert_ne!(lane_controls(&map), ordinary_controls);
        assert!(map.is_yield_roundabout(joint));
        for (expected, actual) in projected.turns().zip(map.intersections[joint].turns()) {
            assert_eq!(actual.id.parent, joint);
            assert!(keys.contains(&actual.id.src));
            assert!(keys.contains(&actual.id.dst));
            assert_eq!(actual.id, expected.id);
            assert_eq!(actual.points.as_slice(), expected.points.as_slice());
            if actual.kind == TurnKind::Driving {
                let approach = geometry.mini_approach(&map.lanes()[actual.id.src]).unwrap();
                assert!(approach.brake_at <= approach.hold_at);
                let movement = geometry.mini_movement(actual).unwrap();
                assert!(movement.merge_at < movement.exit_at);
                assert!(movement.tail_clear_at < movement.receiving[1]);
            }
        }
        let no_op = stage_ring_edit(&map, joint, MiniRoundaboutAction::Install, &mut work).unwrap();
        let revision = map.directed_route_revision();
        map.commit_projected_ring_edit(no_op).unwrap();
        assert_eq!(map.directed_route_revision(), revision);
        let remove = stage_ring_edit(&map, joint, MiniRoundaboutAction::Remove, &mut work).unwrap();
        map.commit_projected_ring_edit(remove).unwrap();
        assert_eq!(map.intersections[joint].ring_policy(), None);
        assert!(!map.is_yield_roundabout(joint));
        assert_eq!(lane_controls(&map), ordinary_controls);
    }
}

#[test]
fn p11_mini_rejects_skew_arms_and_stale_projection() {
    super::init_test_simulation();
    let sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let mut map = sim.map_mut();
    let skew = [FOUR_ARMS[0], vec3(95.0, 40.0, 0.0), FOUR_ARMS[2]];
    let id = junction(&mut map, &skew, false);
    let mut work = MAX_WATER_BATCH_WORK;
    assert_eq!(
        stage_ring_edit(&map, id, MiniRoundaboutAction::Install, &mut work).unwrap_err(),
        ConnectionError::RoundaboutGeometry
    );
    let sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let mut map = sim.map_mut();
    let id = junction(&mut map, &FOUR_ARMS, false);
    let edit = stage_ring_edit(&map, id, MiniRoundaboutAction::Install, &mut work).unwrap();
    map.add_intersection(vec3(456.0, 456.0, 0.0));
    map.update();
    assert_eq!(
        map.commit_projected_ring_edit(edit),
        Err(ConnectionError::Stale)
    );
    assert_eq!(map.intersections[id].ring_policy(), None);
}

fn curb_on_arm(
    map: &Map,
    arm: crate::map::RoadID,
) -> Vec<(crate::map::ParkingSpotID, geom::Transform)> {
    map.roads()[arm]
        .lanes_iter()
        .filter(|&(_, kind)| kind == crate::map::LaneKind::Parking)
        .flat_map(|(id, _)| map.parking.lane_spots.get(id).into_iter().flatten())
        .map(|&id| (id, map.parking.get(id).unwrap().trans))
        .collect()
}

#[test]
fn p11_mini_link_keeps_the_far_arm_when_optional_merge_is_refused() {
    use crate::map::{LandOwnership, LandTileId, OwnedTileRect, TileExtent};
    use crate::world_command::{CommandOutcomes, WorldCommand};
    use geom::vec2;
    super::init_test_simulation();
    for (tiled, batch, curbs) in [false, true].into_iter().flat_map(|tiled| {
        [false, true].into_iter().flat_map(move |batch| {
            [false, true]
                .into_iter()
                .map(move |curbs| (tiled, batch, curbs))
        })
    }) {
        let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
        let center = if tiled {
            sim.map_mut().install_land_ownership(
                LandOwnership::tiled(
                    TileExtent {
                        width: 4,
                        height: 4,
                    },
                    OwnedTileRect {
                        origin: LandTileId { x: 1, y: 1 },
                        width: 2,
                        height: 2,
                    },
                    Default::default(),
                )
                .unwrap(),
            );
            vec2(725.0, 725.0)
        } else {
            vec2(260.0, 260.0)
        };
        let (joint, arm, outer, outer_pos, before, parking) = {
            let mut map = sim.map_mut();
            let joint = junction_at(&mut map, center, &FOUR_ARMS, curbs);
            install(&mut map, joint);
            let arm = map.intersections[joint]
                .roads
                .iter()
                .copied()
                .find(|&id| map.roads()[id].dir_from(joint).x > 0.9)
                .unwrap();
            let outer = map.roads()[arm].other_end(joint).unwrap();
            let outer_pos = map.intersections[outer].pos;
            let before = map
                .mini_geometry_record(joint, &mut { MAX_WATER_BATCH_WORK })
                .unwrap();
            (joint, arm, outer, outer_pos, before, curb_on_arm(&map, arm))
        };
        let from = MapProject {
            pos: outer_pos,
            kind: ProjectKind::Intersection(outer),
        };
        let to = ground(outer_pos + vec3(105.0, 0.0, 0.0));
        let pat = LanePatternBuilder::new()
            .sidewalks(curbs)
            .parking(curbs)
            .build();
        let command = if batch {
            WorldCommand::MapMakeMultipleConnections(vec![from, to], vec![(0, 1, None, pat)])
        } else {
            WorldCommand::MapMakeConnection {
                from,
                to,
                inter: None,
                pat,
            }
        };
        let road_count = sim.map().roads().len();
        sim.apply_commands([&command]);
        assert_eq!(sim.read::<CommandOutcomes>().rejections_for(0), &[]);
        let map = sim.map();
        assert_eq!(map.roads().len(), road_count + 1);
        assert_eq!(map.intersections[outer].roads.len(), 2);
        assert!(map.roads().contains_key(arm));
        assert_eq!(curb_on_arm(&map, arm), parking);
        let after = map
            .mini_geometry_record(joint, &mut { MAX_WATER_BATCH_WORK })
            .unwrap();
        // The live ring paths stay fixed while the far lane mouth can move.
        assert_eq!(before.policy, after.policy);
    }
}

#[test]
fn p11_mini_dry_cut_refuses_before_write_and_legal_inverse_survives_reload() {
    use crate::economy::Government;
    use crate::map::TerrainChunkID;
    use crate::world_command::{CommandOutcomes, Rejection, WorldCommand, WorldCommands};
    use common::saveload::{Bincode, Encoder};
    use geom::{vec2, AABB};

    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let joint = {
        let mut map = sim.map_mut();
        map.environment_mut_for_test().terrain_apply(
            AABB::new_ll_ur(vec2(276.0, 300.0), vec2(293.0, 422.0)),
            |_| 1.0,
        );
        fitted(&mut map, &FOUR_ARMS, false)
    };
    let road = |a, b| WorldCommand::MapMakeConnection {
        from: ground(a),
        to: ground(b),
        inter: None,
        pat: LanePatternBuilder::new()
            .sidewalks(false)
            .parking(false)
            .build(),
    };
    let denied = road(vec3(284.0, 306.0, 1.0), vec3(284.0, 415.0, 1.0));
    let chunk = TerrainChunkID::new(vec2(260.0, 260.0));
    let ground_height = |map: &Map| map.environment().true_height(vec2(284.0, 280.0));
    let before_height = ground_height(&sim.map());
    let before_roads = sim.map().roads().len();
    let money = sim.read::<Government>().money;
    let expected = Rejection::WaterConnection(ConnectionError::MiniProtected(joint));
    assert_eq!(denied.preview(&sim).err(), Some(expected));
    sim.apply_commands([&denied]);
    assert!(sim
        .read::<CommandOutcomes>()
        .rejections_for(0)
        .iter()
        .any(|&(_, reason)| reason == expected));
    assert_eq!(sim.map().roads().len(), before_roads);
    assert_eq!(sim.read::<Government>().money, money);
    assert!(!sim.map().pending_construction_cuts.contains(&chunk));

    let z = sim.map().environment().height(vec2(72.0, 72.0)).unwrap();
    let mut legal = WorldCommands::from(vec![road(vec3(72.0, 72.0, z), vec3(146.0, 72.0, z))]);
    legal.track_construction(&sim);
    sim.apply_commands(legal.iter());
    assert_eq!(sim.map().roads().len(), before_roads + 1);
    sim.apply_commands([&WorldCommand::UndoConstruction]);
    assert_eq!(sim.read::<CommandOutcomes>().rejections_for(0), &[]);
    assert_eq!(sim.map().roads().len(), before_roads);

    let mut work = MAX_WATER_BATCH_WORK;
    let record = sim.map().mini_geometry_record(joint, &mut work).unwrap();
    // The mini section is still separate from the unchanged parent snapshot codec.
    let paused = Bincode::encode(&(&*sim.map(), record)).unwrap();
    let (mut saved, saved_record) =
        Bincode::decode::<(Map, crate::map::MiniGeometryRecord)>(&paused).unwrap();
    saved
        .restore_mini_geometry(saved_record, &mut work)
        .unwrap();
    sim.map_mut().update();
    saved.update();
    assert_eq!(ground_height(&sim.map()), before_height);
    assert_eq!(ground_height(&saved), before_height);
    assert_eq!(
        saved.mini_geometry_record(joint, &mut work).unwrap(),
        record
    );
    assert_eq!(
        sim.map().mini_geometry_record(joint, &mut work).unwrap(),
        record
    );
}

#[test]
fn p11_mini_refuses_raw_removal_terraform_and_legacy_bulk_commands() {
    use crate::map::{LightPolicy, TerraformKind};
    use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};
    use geom::vec2;

    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let joint = fitted(&mut sim.map_mut(), &FOUR_ARMS, false);
    let at = sim.map().intersections[joint].pos;
    let arm = sim.map().intersections[joint].roads[0];
    let expected = ConnectionError::MiniProtected(joint);
    assert_eq!(sim.map_mut().try_remove_road(arm).err(), Some(expected));
    assert_eq!(
        sim.map_mut().try_update_intersection(joint, |junction| {
            junction.light_policy = LightPolicy::StopSigns;
        }),
        Err(expected)
    );

    let work = &mut { MAX_WATER_BATCH_WORK };
    let before = sim.map().mini_geometry_record(joint, work).unwrap();
    let commands = [
        WorldCommand::Terraform {
            kind: TerraformKind::Elevation,
            center: at.xy(),
            radius: 12.0,
            amount: 4.0,
            level: 0.0,
            slope: None,
        },
        WorldCommand::MapLoadParis,
        WorldCommand::MapLoadTestField {
            pos: vec2(50.0, 50.0),
            size: 2,
            spacing: 40.0,
        },
    ];
    for (command, reason) in commands.into_iter().zip([
        Rejection::WaterConnection(expected),
        Rejection::ConstructionChanged,
        Rejection::ConstructionChanged,
    ]) {
        sim.apply_commands([&command]);
        assert!(sim
            .read::<CommandOutcomes>()
            .rejections_for(0)
            .iter()
            .any(|entry| entry.1 == reason));
        assert_eq!(sim.map().mini_geometry_record(joint, work).unwrap(), before);
        assert!(sim.map().roads().contains_key(arm));
    }
}
