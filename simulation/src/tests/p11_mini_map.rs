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
        let mut work = crate::map::WaterTopologyWork::new();
        let (from, to, prepared) = map.prepare_connection(
            MapProject { kind: ProjectKind::Intersection(joint), pos: center },
            ground(center + offset),
            None,
            &pattern,
            Some(&mut work),
        ).unwrap();
        map.commit_prepared_connection(from, to, None, &pattern, prepared).unwrap();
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
        let mut previous = None;
        for offsets in [FOUR_ARMS, [FOUR_ARMS[2], FOUR_ARMS[0], FOUR_ARMS[3], FOUR_ARMS[1]]] {
            let sim = Simulation::new_authored_flat(2, 6042).unwrap();
            let mut map = sim.map_mut();
            let joint = junction(&mut map, &offsets, curbs);
            let mut work = MAX_WATER_BATCH_WORK;
            let fit = stage_ring_edit(&map, joint, MiniRoundaboutAction::Install, &mut work)
                .expect("symmetric stock arms fit a mini");
            assert_eq!(fit.geometry.unwrap().radius, 8.0);
            let mut paths: Vec<_> = fit.delta.junctions[&joint][1].as_ref().unwrap().turns().map(|turn| {
                turn.points.iter().map(|p| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]).collect::<Vec<_>>()
            }).collect();
            paths.sort_unstable();
            if let Some(previous) = &previous {
                assert_eq!(&paths, previous);
            }
            previous = Some(paths);
        }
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
        let projected = edit.delta.junctions[&joint][1].as_ref().unwrap().clone();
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

fn protected_paths(map: &Map, joint: IntersectionID) -> (
    Vec<(crate::map::LaneID, Vec<Vec3>)>,
    Vec<(crate::map::TurnID, Vec<Vec3>)>,
) {
    let lanes = map.intersections[joint].roads.iter().flat_map(|&id| map.roads()[id].lanes_iter())
        .map(|(id, _)| {
            let lane = &map.lanes()[id];
            let points = (0..=4).map(|i| {
                let distance = 4.0 * i as f32;
                lane.points.point_along(if lane.src == joint { distance } else { lane.points.length() - distance })
            }).collect();
            (id, points)
        }).collect();
    let turns = map.intersections[joint].turns().map(|t| (t.id, t.points.as_slice().to_vec())).collect();
    (lanes, turns)
}

fn assert_protected_paths(map: &Map, joint: IntersectionID, before: &(
    Vec<(crate::map::LaneID, Vec<Vec3>)>,
    Vec<(crate::map::TurnID, Vec<Vec3>)>,
)) {
    let after = protected_paths(map, joint);
    assert_eq!(after.1, before.1);
    assert_eq!(after.0.len(), before.0.len());
    for ((id, points), (expected, path)) in after.0.iter().zip(&before.0) {
        assert_eq!(id, expected);
        for (&point, &before) in points.iter().zip(path) {
            assert!(point.is_close(before, 0.0001), "{id:?}: {point:?} != {before:?}");
        }
    }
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
        let (joint, arm, outer, outer_pos, before, parking, paths) = {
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
            (joint, arm, outer, outer_pos, before, curb_on_arm(&map, arm), protected_paths(&map, joint))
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
        let expected_debit = crate::economy::Government::connection_cost(from.pos, to.pos, &pat).unwrap();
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
        let money = sim.read::<crate::economy::Government>().money;
        let mut commands = crate::world_command::WorldCommands::from(vec![command]);
        commands.track_construction(&sim);
        sim.apply_commands(commands.iter());
        assert_eq!(sim.read::<CommandOutcomes>().rejections_for(0), &[], "{tiled}/{batch}/{curbs}");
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
        assert_protected_paths(&map, joint, &paths);
        let link = map.intersections[outer].roads.iter().copied().find(|&id| id != arm).unwrap();
        assert!(sim.read::<CommandOutcomes>().accepted.contains(&0));
        if batch {
            assert_eq!(sim.read::<CommandOutcomes>().connection_batch(0).unwrap().links, vec![Ok(vec![link])]);
        }
        drop(map);
        let debit = money - sim.read::<crate::economy::Government>().money;
        assert_eq!(debit, expected_debit);
        sim.apply_commands([&WorldCommand::UndoConstruction]);
        assert_eq!(sim.read::<CommandOutcomes>().rejections_for(0), &[], "{tiled}/{batch}/{curbs}");
        assert_eq!(sim.map().roads().len(), road_count);
        assert!(!sim.map().roads().contains_key(link));
        assert_protected_paths(&sim.map(), joint, &paths);
        if !tiled && !batch && !curbs {
            use common::saveload::{Bincode, Encoder};
            let pending = sim.map().pending_construction_cuts.clone();
            assert!(!pending.is_empty());
            let mut work = MAX_WATER_BATCH_WORK;
            let record = sim.map().mini_geometry_record(joint, &mut work).unwrap();
            let snapshot = Bincode::encode(&sim).unwrap();
            let resumed: Simulation = Bincode::decode(&snapshot).unwrap();
            let mut map = resumed.map_mut();
            assert_eq!(map.pending_construction_cuts, pending);
            map.restore_mini_geometry(record, &mut work).unwrap();
            let support = map.environment().true_height(center);
            map.update();
            assert_eq!(map.environment().true_height(center), support);
            assert_protected_paths(&map, joint, &paths);
        }
        // The established history policy charges construction again on redo.
        assert_eq!(sim.read::<crate::economy::Government>().money, money - debit);
        sim.apply_commands([&WorldCommand::RedoConstruction]);
        assert_eq!(sim.read::<CommandOutcomes>().rejections_for(0), &[]);
        assert_eq!(sim.map().roads().len(), road_count + 1);
        assert!(sim.map().roads().contains_key(link));
        assert_protected_paths(&sim.map(), joint, &paths);
        assert_eq!(sim.read::<crate::economy::Government>().money, money - debit - debit);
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
    let queued = sim.map().pending_construction_cuts.clone();
    assert!(!queued.is_empty());
    let paused = Bincode::encode(&sim).unwrap();
    let resumed: Simulation = Bincode::decode(&paused).unwrap();
    let mut saved = resumed.map_mut();
    assert_eq!(saved.pending_construction_cuts, queued);
    saved.restore_mini_geometry(record, &mut work).unwrap();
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

#[test]
fn p11_mini_staged_install_detects_speed_only_upgrade() {
    use crate::map::road_edit::{prepare_upgrade, road_edit_stamp, RoadUpgrade};
    use crate::world_command::PrepareBudget;

    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let joint = junction(&mut sim.map_mut(), &FOUR_ARMS, false);
    let edit = stage_ring_edit(&sim.map(), joint, MiniRoundaboutAction::Install, &mut {
        MAX_WATER_BATCH_WORK
    })
    .unwrap();
    let road = sim.map().intersections[joint].roads[0];
    let mut budget = PrepareBudget::for_preview(MAX_WATER_BATCH_WORK);
    let stamp = road_edit_stamp(&sim, road, &mut budget).unwrap();
    let pattern = LanePatternBuilder::new().sidewalks(false).parking(false).speed_limit(8.0).build();
    prepare_upgrade(&sim, road, stamp, &RoadUpgrade::Replace(pattern), &mut budget)
        .unwrap()
        .commit(&mut sim)
        .unwrap();
    let mut map = sim.map_mut();
    assert_eq!(map.commit_projected_ring_edit(edit), Err(ConnectionError::Stale));
    assert!(map.roads()[road].lanes_iter().all(|(lane, _)| map.lanes()[lane].speed_limit == 8.0));
}

#[test]
fn p11_mini_tracked_arm_speed_edit_undoes_and_redoes() {
    use crate::map::road_edit::{
        preview_road_edit, road_edit_stamp, RoadEditPreview, RoadEditRequest, RoadUpgrade,
    };
    use crate::map::LaneKind;
    use crate::world_command::{CommandOutcomes, PrepareBudget, WorldCommand, WorldCommands};

    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let joint = fitted(&mut sim.map_mut(), &FOUR_ARMS, false);
    let (road, paths) = {
        let map = sim.map();
        (
            map.intersections[joint].roads[0],
            protected_paths(&map, joint),
        )
    };
    let speeds = |map: &Map| {
        map.roads()[road]
            .lanes_iter()
            .filter(|&(_, kind)| kind == LaneKind::Driving)
            .map(|(lane, _)| map.lanes()[lane].speed_limit)
            .collect::<Vec<_>>()
    };
    assert_eq!(speeds(&sim.map()), [9.0, 9.0]);
    let mut budget = PrepareBudget::for_preview(MAX_WATER_BATCH_WORK);
    let expected = road_edit_stamp(&sim, road, &mut budget).unwrap();
    let change = RoadUpgrade::Replace(
        LanePatternBuilder::new()
            .sidewalks(false)
            .parking(false)
            .speed_limit(8.0)
            .build(),
    );
    let request = RoadEditRequest::Upgrade {
        road,
        expected,
        change: change.clone(),
    };
    let RoadEditPreview::Upgrade(preview) = preview_road_edit(&sim, &request, &mut budget).unwrap()
    else {
        unreachable!();
    };
    let mut commands = WorldCommands::from(vec![WorldCommand::MapUpgradeRoad {
        road,
        expected,
        change,
        quote: preview.quote,
    }]);
    commands.track_construction(&sim);
    sim.apply_commands(commands.iter());
    assert_eq!(sim.read::<CommandOutcomes>().rejections_for(0), &[]);
    assert_eq!(speeds(&sim.map()), [8.0, 8.0]);

    for (command, speed) in [
        (WorldCommand::UndoConstruction, 9.0),
        (WorldCommand::RedoConstruction, 8.0),
    ] {
        sim.apply_commands([&command]);
        assert_eq!(sim.read::<CommandOutcomes>().rejections_for(0), &[]);
        let map = sim.map();
        assert_eq!(speeds(&map), [speed, speed]);
        assert_protected_paths(&map, joint, &paths);
    }
}

#[test]
fn p11_mini_fit_refuses_braking_beyond_protected_reach() {
    super::init_test_simulation();
    let sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let mut map = sim.map_mut();
    let joint = junction(&mut map, &FOUR_ARMS, false);
    let arm = map.intersections[joint].roads[0];
    for (lane, _) in map.roads()[arm].lanes_iter().collect::<Vec<_>>() {
        map.lanes[lane].speed_limit = 20.0;
    }
    assert_eq!(
        stage_ring_edit(&map, joint, MiniRoundaboutAction::Install, &mut { MAX_WATER_BATCH_WORK })
            .unwrap_err(),
        ConnectionError::RoundaboutGeometry
    );
}

#[test]
fn p11_mini_zone_checks_outline_and_invalidates_staging() {
    use crate::map::{BuildingKind, Zone};
    use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};
    use geom::{vec2, Polygon, OBB};
    use prototypes::GoodsCompanyID;

    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let joint = junction(&mut sim.map_mut(), &FOUR_ARMS, false);
    let zone = |x, y| Zone::new(Polygon(vec![
        vec2(216.0, 216.0), vec2(x, 216.0), vec2(x, y), vec2(216.0, y),
    ]), geom::Vec2::X);
    let proto = GoodsCompanyID::new("cereal-farm").prototype();
    let building = sim.map_mut().build_special_building(
        &OBB::new(vec2(220.0, 220.0), geom::Vec2::X, 4.0, 4.0),
        BuildingKind::GoodsCompany(proto.id), proto.bgen, Some(zone(230.0, 230.0)), None,
    ).unwrap();
    let edit = stage_ring_edit(&sim.map(), joint, MiniRoundaboutAction::Install, &mut {
        MAX_WATER_BATCH_WORK
    }).unwrap();
    let update = |x, y| WorldCommand::UpdateZone { building, zone: zone(x, y) };
    sim.apply_commands([&update(232.0, 232.0)]);
    assert_eq!(sim.read::<CommandOutcomes>().rejections_for(0), &[]);
    assert_eq!(sim.map_mut().commit_projected_ring_edit(edit), Err(ConnectionError::Stale));
    install(&mut sim.map_mut(), joint);
    let denied = update(263.0, 263.0);
    let expected = Rejection::WaterConnection(ConnectionError::MiniProtected(joint));
    assert_eq!(denied.preview(&sim).err(), Some(expected));
    sim.apply_commands([&denied]);
    assert!(sim.read::<CommandOutcomes>().rejections_for(0).iter().any(|entry| entry.1 == expected));
    assert_eq!(sim.map().get(building).unwrap().zone.as_ref().unwrap().poly.as_slice(), zone(232.0, 232.0).poly.as_slice());
}

#[test]
fn p11_mini_restore_refuses_invalid_lane_end_before_rebuilding_turns() {
    use common::saveload::{Bincode, Encoder};

    super::init_test_simulation();
    let sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let mut map = sim.map_mut();
    let joint = fitted(&mut map, &FOUR_ARMS, false);
    let mut work = MAX_WATER_BATCH_WORK;
    let record = map.mini_geometry_record(joint, &mut work).unwrap();
    let mut saved: Map = Bincode::decode(&Bincode::encode(&*map).unwrap()).unwrap();
    let arm = map.intersections[joint].roads[0];
    let lane = map.roads()[arm].lanes_iter().map(|(lane, _)| lane)
        .find(|&lane| map.lanes()[lane].dst == joint).unwrap();
    saved.lanes[lane].dst = saved.lanes[lane].src;
    assert_eq!(saved.restore_mini_geometry(record, &mut work), Err(ConnectionError::InvalidEndpoint));
}

#[test]
fn p11_mini_raw_link_refuses_reclip_without_simulation_proof() {
    super::init_test_simulation();
    let sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let mut map = sim.map_mut();
    let joint = fitted(&mut map, &FOUR_ARMS, false);
    let arm = map.intersections[joint].roads[0];
    let outer = map.roads()[arm].other_end(joint).unwrap();
    let pos = map.intersections[outer].pos;
    let dir = map.roads()[arm].dir_from(joint);
    let result = map.try_connect(
        MapProject { pos, kind: ProjectKind::Intersection(outer) },
        ground(pos + (dir * 90.0).z0()),
        None,
        &LanePatternBuilder::new().sidewalks(false).parking(false).build(),
    );
    assert_eq!(result.err(), Some(ConnectionError::MiniProtected(joint)));
}

#[test]
fn p11_mini_reload_accepts_rules_at_the_outer_junction() {
    use crate::map::road_edit::{junction_edit_stamp, prepare_junction_edit};
    use crate::map::{ApproachRole, JunctionRules};
    use crate::world_command::PrepareBudget;
    use common::saveload::{Bincode, Encoder};

    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let joint = fitted(&mut sim.map_mut(), &FOUR_ARMS, false);
    let (arm, outer) = {
        let map = sim.map();
        let arm = map.intersections[joint].roads[0];
        (arm, map.roads()[arm].other_end(joint).unwrap())
    };
    let rules = JunctionRules::new(vec![(arm, ApproachRole::Stop)], vec![]).unwrap();
    let mut budget = PrepareBudget::for_preview(MAX_WATER_BATCH_WORK);
    let stamp = junction_edit_stamp(&sim, outer, &mut budget).unwrap();
    prepare_junction_edit(&sim, outer, stamp, &rules, &mut budget)
        .unwrap()
        .commit(&mut sim)
        .unwrap();
    let mut work = MAX_WATER_BATCH_WORK;
    let record = sim.map().mini_geometry_record(joint, &mut work).unwrap();
    let resumed: Simulation = Bincode::decode(&Bincode::encode(&sim).unwrap()).unwrap();
    let mut map = resumed.map_mut();
    assert_eq!(map.junction_rules(outer), Some(&rules));
    map.restore_mini_geometry(record, &mut work).unwrap();
    assert_eq!(map.mini_geometry_record(joint, &mut work).unwrap(), record);
}

#[test]
fn p11_mini_late_batch_link_preserves_the_accepted_shallow_merge() {
    use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};

    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let joint = fitted(&mut sim.map_mut(), &FOUR_ARMS, false);
    let position = |x, y| ground(vec3(x, y, 0.0));
    let pattern = LanePatternBuilder::new().sidewalks(false).parking(false).build();
    let command = WorldCommand::MapMakeMultipleConnections(
        vec![position(60.0, 70.0), position(130.0, 70.0), position(210.0, 70.0),
             position(219.0, 235.0), position(325.0, 301.0)],
        vec![(0, 1, None, pattern.clone()), (1, 2, None, pattern.clone()), (3, 4, None, pattern)],
    );
    let before = protected_paths(&sim.map(), joint);
    let road_count = sim.map().roads().len();
    sim.apply_commands([&command]);
    assert!(sim.read::<CommandOutcomes>().rejections_for(0).iter().any(|entry| {
        entry.1 == Rejection::WaterConnection(ConnectionError::MiniProtected(joint))
    }));
    assert_eq!(sim.map().roads().len(), road_count + 1);
    assert_protected_paths(&sim.map(), joint, &before);
}

#[test]
fn p11_mini_refuses_sloped_mouth_that_cannot_join_level_ring() {
    use geom::{vec2, AABB};

    super::init_test_simulation();
    let sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let mut map = sim.map_mut();
    map.environment_mut_for_test().terrain_apply(
        AABB::new_ll_ur(vec2(120.0, 120.0), vec2(410.0, 410.0)),
        |p| (p.x - 260.0).abs() * 0.20,
    );
    let center = vec2(260.0, 260.0);
    let mut arms = FOUR_ARMS;
    for arm in &mut arms {
        arm.z = map.environment().height(center + arm.xy()).unwrap()
            - map.environment().height(center).unwrap();
    }
    let joint = junction(&mut map, &arms, false);
    assert_eq!(
        stage_ring_edit(&map, joint, MiniRoundaboutAction::Install, &mut { MAX_WATER_BATCH_WORK })
            .unwrap_err(),
        ConnectionError::RoundaboutGeometry
    );
}

#[test]
fn p11_mini_asymmetric_curbs_check_the_full_walking_path() {
    use crate::map::{RoadSides, TurnKind};
    use geom::{vec2, PolyLine3};
    use std::collections::BTreeSet;

    super::init_test_simulation();
    let sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let mut map = sim.map_mut();
    let center = vec2(260.0, 260.0).z(0.0);
    let joint = map.add_intersection(center);
    for (offset, sidewalk) in FOUR_ARMS.into_iter().zip([
        RoadSides::Both, RoadSides::Left, RoadSides::Both, RoadSides::Right,
    ]) {
        let pattern = LanePatternBuilder::new().parking(false).sidewalk_sides(sidewalk).build();
        let from = map.resolve_connection_endpoint(MapProject {
            kind: ProjectKind::Intersection(joint), pos: center,
        }).unwrap();
        let to = map.resolve_connection_endpoint(ground(center + offset)).unwrap();
        map.connect_projects(from, to, None, &pattern);
    }
    assert_eq!(
        stage_ring_edit(&map, joint, MiniRoundaboutAction::Install, &mut { MAX_WATER_BATCH_WORK })
            .unwrap_err(),
        ConnectionError::RoundaboutGeometry
    );

    let sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let mut map = sim.map_mut();
    let joint = fitted(&mut map, &FOUR_ARMS, true);
    let junction = &map.intersections[joint];
    let ring = junction.roundabout_geometry().unwrap();
    let fitted: BTreeSet<_> = junction.raw_turns().cloned().collect();
    assert!(ring.mini_walks_fit(junction, map.lanes(), map.roads(), &fitted));
    for kind in [TurnKind::WalkingCorner, TurnKind::Crosswalk] {
        let mut paths = fitted.clone();
        let id = paths.iter().find(|turn| turn.kind == kind).unwrap().id;
        let mut turn = paths.take(&id).unwrap();
        turn.points = PolyLine3::new(vec![turn.points.first(), ring.center, turn.points.last()]);
        paths.insert(turn);
        assert!(!ring.mini_walks_fit(junction, map.lanes(), map.roads(), &paths));
    }
}

#[test]
fn p11_mini_link_projection_binds_final_lane_and_turn_records() {
    use crate::map::{
        junction_support_bounds, road_support_bounds, RoadAllocation, TopologyIntent, TurnID,
        WaterTopologyWork,
    };
    use crate::world_command::{CommandOutcomes, WorldCommand};

    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let mut map = sim.map_mut();
    fitted(&mut map, &FOUR_ARMS, false);
    let pattern = LanePatternBuilder::new()
        .sidewalks(true)
        .parking(false)
        .build();
    let joint = map.add_intersection(vec3(120.0, 75.0, 0.0));
    let from = MapProject {
        pos: map.intersections[joint].pos,
        kind: ProjectKind::Intersection(joint),
    };
    let to = ground(vec3(195.0, 75.0, 0.0));
    let old = map
        .try_connect(ground(vec3(50.0, 75.0, 0.0)), from, None, &pattern)
        .unwrap()
        .road;
    let far = map.roads()[old].other_end(joint).unwrap();
    let branch = map
        .try_connect(
            ground(vec3(50.0, 140.0, 0.0)),
            MapProject {
                pos: vec3(50.0, 75.0, 0.0),
                kind: ProjectKind::Intersection(far),
            },
            None,
            &pattern,
        )
        .unwrap()
        .road;

    let mut work = WaterTopologyWork::new();
    let (src, dst, prepared) = map
        .prepare_connection(from, to, None, &pattern, Some(&mut work))
        .unwrap();
    let prepared = prepared.unwrap();
    let projection = prepared.projection.as_ref().unwrap().clone();
    assert_eq!(projection.intent, TopologyIntent::Link);
    let [local] = projection.renames[&old][..] else {
        panic!("expected one surviving road");
    };
    assert!(matches!(
        projection.road_keys[&local],
        RoadAllocation::Merge(0)
    ));
    for (&road, role) in &projection.road_keys {
        if matches!(role, RoadAllocation::Link(0))
            || matches!(role, RoadAllocation::Existing(id) if *id == old)
        {
            assert!(projection.roads[&road][1].is_none());
        }
    }
    let retired_joint = projection
        .junction_keys
        .iter()
        .find_map(|(&local, &live)| (live == joint).then_some(local))
        .unwrap();
    assert!(projection.junctions[&retired_joint][1].is_none());
    assert!(projection.support[&retired_joint][1].is_none());

    let mut twin = map.clone();
    let prepared = prepared.staged_on(&twin);
    let receipt = twin
        .make_resolved_connection(src, dst, None, &pattern, prepared)
        .unwrap();
    assert_eq!(receipt.replacements[&old], [receipt.road]);
    assert!(receipt.src.is_none());
    assert_eq!(receipt.dst, Some(receipt.destination));
    drop(map);
    sim.apply_commands([&WorldCommand::MapMakeConnection {
        from,
        to,
        inter: None,
        pat: pattern,
    }]);
    assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
    let map = sim.map();
    assert!(map.get(old).is_none());
    assert!(map.get(joint).is_none());

    let actual = &map.roads()[receipt.road];
    let staged = projection.roads[&local][1].as_ref().unwrap();
    assert_eq!(
        actual.interfaced_points().as_slice(),
        staged.interfaced_points().as_slice()
    );
    assert_eq!(
        projection.deck_support[&local][1],
        Some(road_support_bounds(actual))
    );
    let branch_local = projection
        .road_keys
        .iter()
        .find_map(|(&local, role)| {
            matches!(role, RoadAllocation::Existing(id) if *id == branch).then_some(local)
        })
        .unwrap();
    let lanes = [(local, receipt.road), (branch_local, branch)]
        .into_iter()
        .flat_map(|(local, live)| {
            projection.roads[&local][1]
                .as_ref()
                .unwrap()
                .lanes_iter()
                .zip(map.roads()[live].lanes_iter())
        })
        .map(|((staged, _), (actual, _))| (staged, actual))
        .collect::<std::collections::BTreeMap<_, _>>();
    for (&staged, &actual) in &lanes {
        assert_eq!(
            map.lanes()[actual].points.as_slice(),
            projection.lanes[&staged].points.as_slice()
        );
    }
    assert!(map.intersections[far].turns().len() > 0);
    let endpoints = [(staged.src, actual.src), (staged.dst, actual.dst)];
    for (&local, sides) in &projection.junctions {
        let Some(projected) = &sides[1] else { continue };
        let live = projection.junction_keys.get(&local).copied().unwrap_or_else(|| {
            endpoints.iter().find(|&&(id, _)| id == local).unwrap().1
        });
        let actual = &map.intersections[live];
        assert_eq!(
            projection.support[&local][1],
            junction_support_bounds(actual, map.roads())
        );
        assert_eq!(projected.turns().count(), actual.turns().count());
        for turn in projected.turns() {
            let id = TurnID::new(
                live,
                lanes[&turn.id.src],
                lanes[&turn.id.dst],
                turn.id.bidirectional,
            );
            let actual = actual.find_turn(id).unwrap();
            assert_eq!(actual.kind, turn.kind);
            assert_eq!(actual.points.as_slice(), turn.points.as_slice());
        }
    }
}

#[test]
fn p11_mini_far_end_reclip_projects_the_retained_turns_and_lanes() {
    use crate::map::{TurnID, WaterTopologyWork};

    super::init_test_simulation();
    let sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let mut map = sim.map_mut();
    let joint = fitted(&mut map, &FOUR_ARMS, true);
    let arm = map.intersections[joint].roads[0];
    let outer = map.roads()[arm].other_end(joint).unwrap();
    let pos = map.intersections[outer].pos;
    let dir = map.roads()[arm].dir_from(joint);
    let pattern = LanePatternBuilder::new().build();
    let mut work = WaterTopologyWork::new();
    let (from, to, prepared) = map
        .prepare_connection(
            MapProject {
                pos,
                kind: ProjectKind::Intersection(outer),
            },
            ground(pos + (dir * 90.0).z0()),
            None,
            &pattern,
            Some(&mut work),
        )
        .unwrap();
    let prepared = prepared.unwrap();
    let projection = prepared.projection.as_ref().unwrap().clone();
    let local = projection
        .junction_keys
        .iter()
        .find_map(|(&local, &live)| (live == joint).then_some(local))
        .unwrap();
    let staged = projection.junctions[&local][1].as_ref().unwrap();
    map.commit_prepared_connection(from, to, None, &pattern, Some(prepared))
        .unwrap();

    let live = &map.intersections[joint];
    assert_eq!(staged.turns().count(), live.turns().count());
    let lanes = staged
        .roads
        .iter()
        .zip(&live.roads)
        .flat_map(|(staged, &live)| {
            projection.roads[staged][1]
                .as_ref()
                .unwrap()
                .lanes_iter()
                .zip(map.roads()[live].lanes_iter())
        })
        .map(|((staged, _), (actual, _))| (staged, actual))
        .collect::<std::collections::BTreeMap<_, _>>();
    for (&staged, &actual) in &lanes {
        assert_eq!(
            projection.lanes[&staged].points.as_slice(),
            map.lanes()[actual].points.as_slice()
        );
    }
    for turn in staged.turns() {
        let id = TurnID::new(
            joint,
            lanes[&turn.id.src],
            lanes[&turn.id.dst],
            turn.id.bidirectional,
        );
        assert_eq!(
            turn.points.as_slice(),
            live.find_turn(id).unwrap().points.as_slice()
        );
    }
}

#[test]
fn p11_mini_curb_projection_keeps_sidewalk_records_when_parking_shifts_them() {
    use crate::map::{prepare_road_replacement, LaneKind};

    super::init_test_simulation();
    let sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let mut map = sim.map_mut();
    let old_pattern = LanePatternBuilder::new()
        .sidewalks(true)
        .parking(false)
        .build();
    let road = map
        .try_connect(
            ground(vec3(80.0, 75.0, 0.0)),
            ground(vec3(195.0, 75.0, 0.0)),
            None,
            &old_pattern,
        )
        .unwrap()
        .road;
    let pattern = LanePatternBuilder::new()
        .sidewalks(true)
        .parking(true)
        .build();
    let plan =
        prepare_road_replacement(&map, road, &pattern, &mut { MAX_WATER_BATCH_WORK }).unwrap();
    let projection = plan.projection;
    for (id, kind) in map.roads()[road].lanes_iter() {
        let before = &projection.before_lanes[&id];
        assert_eq!(before.kind, kind);
        assert_eq!(before.points.as_slice(), map.lanes()[id].points.as_slice());
    }
    for kind in [LaneKind::Walking, LaneKind::Parking] {
        assert_eq!(
            projection
                .lanes
                .values()
                .filter(|lane| lane.kind == kind)
                .count(),
            2
        );
    }
}
