use crate::map::import::{ImportedCity, ImportedJunction, ImportedLink};
use crate::map::{LaneKind, LanePattern, LanePatternBuilder, LightPolicy, MapProject, TurnKind};
use crate::tests::init_test_simulation;
use crate::world_command::WorldCommand;
use crate::{MapPreset, NewGameOptions, Simulation};
use common::saveload::{Bincode, Encoder};
use geom::{vec2, Vec2};

fn tram_pattern(driving: u8) -> LanePattern {
    let mut side = vec![(LaneKind::Driving, 10.5); usize::from(driving)];
    side.extend([(LaneKind::Tram, 10.5), (LaneKind::Walking, 10.5)]);
    LanePattern {
        lanes_forward: side.clone(),
        lanes_backward: side,
        local_one_way: false,
    }
}

fn network(arms: &[(Vec2, LanePattern)]) -> ImportedCity {
    let center = vec2(256.0, 256.0);
    ImportedCity {
        junctions: std::iter::once(center)
            .chain(arms.iter().map(|(offset, _)| center + *offset))
            .enumerate()
            .map(|(id, position)| ImportedJunction {
                id,
                position,
                roundabout_radius: None,
                light_policy: LightPolicy::NoLights,
            })
            .collect(),
        links: arms
            .iter()
            .enumerate()
            .map(|(i, (offset, pattern))| ImportedLink {
                source_way_ids: vec![],
                from: 0,
                to: i + 1,
                points: vec![center, center + *offset],
                pattern: pattern.clone(),
                frontage: false,
            })
            .collect(),
        boundary_stubs: vec![],
    }
}

fn import(
    city: &ImportedCity,
) -> Result<(Simulation, crate::map::import::ImportedNetwork), String> {
    Simulation::from_imported_city(
        city,
        &NewGameOptions {
            preset: MapPreset::Flat,
            terrain_chunks: 16,
            ..Default::default()
        },
    )
}

#[test]
fn p8_tram_map_import_straight_and_dead_end_are_mode_isolated() {
    init_test_simulation();
    for driving in 0..=2 {
        let pattern = tram_pattern(driving);
        let city = network(&[
            (-Vec2::X * 100.0, pattern.clone()),
            (Vec2::X * 100.0, pattern),
        ]);
        let (sim, ids) = import(&city).unwrap();
        let map = sim.map();
        let junction = map.get(ids.junctions[&0]).unwrap();
        assert_eq!(
            junction
                .turns()
                .filter(|turn| turn.kind == TurnKind::Tram)
                .count(),
            2
        );
        for (&idx, &id) in &ids.junctions {
            for turn in map.get(id).unwrap().turns() {
                let src = map.get(turn.id.src).unwrap();
                let dst = map.get(turn.id.dst).unwrap();
                assert_eq!(src.kind.is_tram(), turn.kind == TurnKind::Tram);
                assert_eq!(dst.kind.is_tram(), turn.kind == TurnKind::Tram);
                if turn.kind == TurnKind::Tram {
                    assert_eq!(idx, 0);
                    assert_ne!(src.parent, dst.parent);
                    assert!(src.control.is_always());
                }
            }
        }
    }
}

#[test]
fn p8_tram_map_import_repairs_signals_and_ring() {
    init_test_simulation();
    let track = tram_pattern(1);
    let ordinary = LanePatternBuilder::new().parking(false).build();
    let mut city = network(&[
        (-Vec2::X * 120.0, track.clone()),
        (Vec2::X * 120.0, track),
        (Vec2::Y * 120.0, ordinary),
    ]);
    city.junctions[0].roundabout_radius = Some(25.0);
    city.junctions[0].light_policy = LightPolicy::StopSigns;
    let (sim, ids) = import(&city).unwrap();
    let map = sim.map();
    let junction = map.get(ids.junctions[&0]).unwrap();
    assert_eq!(junction.light_policy, LightPolicy::Lights);
    assert!(!junction.is_roundabout());
    for road in junction.roads.iter().map(|&id| map.get(id).unwrap()) {
        for &(id, kind) in road.incoming_lanes_to(junction.id) {
            if kind.vehicles() || kind.is_tram() {
                assert!(map.get(id).unwrap().control.is_light());
            }
        }
    }
}

#[test]
fn p8_tram_map_rail_crossing_checks_both_import_orders() {
    init_test_simulation();
    let rail = LanePatternBuilder::new().rail(true).build();
    let track = tram_pattern(0);
    let mut city = network(&[(-Vec2::X * 120.0, track.clone()), (Vec2::X * 120.0, track)]);
    let junction = |id, position| ImportedJunction {
        id,
        position,
        roundabout_radius: None,
        light_policy: LightPolicy::Auto,
    };
    let a = vec2(300.0, 160.0);
    let b = vec2(300.0, 360.0);
    city.junctions.extend([junction(3, a), junction(4, b)]);
    city.links.push(ImportedLink {
        source_way_ids: vec![],
        from: 3,
        to: 4,
        points: vec![a, b],
        pattern: rail,
        frontage: false,
    });
    for _ in 0..2 {
        let error = import(&city).err().expect("same-deck crossing must fail");
        assert!(error.contains("RailTramConflict"), "{error}");
        city.links.reverse();
    }
}

#[test]
fn p8_tram_fix_building_placement_keeps_turnouts_loadable() {
    use crate::map::BuildingKind;
    use crate::world_command::{CommandOutcomes, Rejection};
    use crate::{SnapshotRevision, MAX_SNAPSHOT_BYTES};
    use geom::OBB;
    use prototypes::BuildingGen;

    init_test_simulation();
    let pattern = LanePatternBuilder::tram(0).unwrap();
    let (mut sim, _) = import(&network(&[
        (-Vec2::X * 100.0, pattern.clone()),
        (Vec2::X * 100.0, pattern.clone()),
    ])).unwrap();
    let connected_road = sim.map().roads().keys().next().unwrap();
    let station = |position, road| WorldCommand::MapBuildSpecialBuilding {
        pos: OBB::new(position, Vec2::X, 6.0, 6.0),
        kind: BuildingKind::TrainStation,
        gen: BuildingGen::NoWalkway { door_pos: Vec2::ZERO },
        zone: None,
        connected_road: Some(road),
    };
    let round_trip = |sim: &Simulation| {
        let bytes = sim.encode_slot(SnapshotRevision::new(1)).unwrap().into_snapshot_bytes();
        let reopened = Simulation::load_compressed_snapshot(&bytes, MAX_SNAPSHOT_BYTES).unwrap();
        assert_eq!(reopened.hashes(), sim.hashes());
    };
    for (offset, expected) in [(0.0, Some(Rejection::TramClearance)), (25.0, None)] {
        let before = sim.map().buildings().len();
        station(vec2(256.0, 256.0 + offset), connected_road).apply(&mut sim);
        assert_eq!(
            sim.read::<CommandOutcomes>().rejections_for(0).first().map(|&(_, reason)| reason),
            expected,
        );
        assert_eq!(sim.map().buildings().len(), before + usize::from(expected.is_none()));
        round_trip(&sim);
    }

    let mut before_tracks = Simulation::new_authored_flat(2, 55).unwrap();
    let ground = |x, y| MapProject::ground(vec2(x, y).z(10.0));
    WorldCommand::MapMakeConnection {
        from: ground(156.0, 281.0),
        to: ground(356.0, 281.0),
        inter: None,
        pat: LanePatternBuilder::new().parking(false).build(),
    }.apply(&mut before_tracks);
    let frontage = before_tracks.map().roads().keys().next().unwrap();
    station(vec2(256.0, 256.0), frontage).apply(&mut before_tracks);
    assert!(before_tracks.read::<CommandOutcomes>().rejections_for(0).is_empty());
    crate::world_command::with_tram_commands_fixture(|| {
        WorldCommand::MapMakeMultipleConnections(
            vec![ground(156.0, 256.0), ground(256.0, 256.0), ground(356.0, 256.0)],
            vec![(0, 1, None, pattern.clone()), (1, 2, None, pattern)],
        ).apply(&mut before_tracks);
    });
    assert_eq!(before_tracks.read::<CommandOutcomes>().link_outcomes(0), &[
        (0, Ok(())),
        (1, Err(("MapMakeMultipleConnections", Rejection::TramClearance))),
    ]);
    round_trip(&before_tracks);
}

#[test]
fn p8_tram_spine_single_and_batch_commands_extend_existing_track() {
    use crate::world_command::{with_tram_commands_fixture, CommandOutcomes};

    init_test_simulation();
    for batch in [false, true] {
        let mut sim = Simulation::new_authored_flat(2, 55).unwrap();
        let pattern = LanePatternBuilder::tram(1).unwrap();
        let a = MapProject::ground(vec2(100.0, 100.0).z(10.0));
        let b = MapProject::ground(vec2(250.0, 100.0).z(10.0));
        let c = MapProject::ground(vec2(400.0, 100.0).z(10.0));
        with_tram_commands_fixture(|| {
            if batch {
                WorldCommand::MapMakeMultipleConnections(
                    vec![a, b, c],
                    vec![(0, 1, None, pattern.clone()), (1, 2, None, pattern.clone())],
                ).apply(&mut sim);
                let outcomes = sim.read::<CommandOutcomes>();
                assert_eq!(outcomes.link_outcomes(0).len(), 2);
                assert!(outcomes.rejections_for(0).is_empty(), "{:?}", outcomes.rejections_for(0));
            } else {
                WorldCommand::MapMakeConnection { from: a, to: b, inter: None, pat: pattern.clone() }.apply(&mut sim);
                let joint = sim.map().intersections().values().find(|joint| joint.pos.x == b.pos.x).unwrap().id;
                let from = MapProject { kind: crate::map::ProjectKind::Intersection(joint), pos: b.pos };
                WorldCommand::MapMakeConnection { from, to: c, inter: None, pat: pattern.clone() }.apply(&mut sim);
                let outcomes = sim.read::<CommandOutcomes>();
                assert!(outcomes.rejections_for(0).is_empty(), "{:?}", outcomes.rejections_for(0));
            }
        });
        let map = sim.map();
        assert_eq!(map.roads().len(), 2);
        assert_eq!(map.intersections().values().flat_map(|joint| joint.turns())
            .filter(|turn| turn.kind == TurnKind::Tram).count(), 2);
    }
}

#[test]
fn p8_tram_spine_track_length_includes_the_receiving_gap() {
    init_test_simulation();
    let track = tram_pattern(0);
    let trim = 2.0 * crate::map::Intersection::empty_interface(track.width());
    for (storage, valid) in [(22.65, false), (22.95, true)] {
        let city = network(&[(Vec2::X * (storage + trim), track.clone())]);
        let outcome = import(&city);
        assert_eq!(outcome.is_ok(), valid, "track storage {storage}: {:?}", outcome.as_ref().err());
        if let Err(error) = outcome {
            assert!(error.contains("TramClearance"), "{error}");
        }
    }
}

#[test]
fn p8_tram_spine_rail_turn_crossing_checks_both_import_orders() {
    init_test_simulation();
    let rail = LanePatternBuilder::new().rail(true).build();
    let mut city = network(&[
        (-Vec2::Y * 120.0, rail.clone()),
        (Vec2::Y * 120.0, rail.clone()),
        (Vec2::splat(120.0), rail),
    ]);
    let east = vec2(376.0, 256.0);
    let west = vec2(136.0, 256.0);
    city.junctions.extend([(4, west), (5, east)].map(|(id, position)| ImportedJunction {
        id,
        position,
        light_policy: LightPolicy::Auto,
        roundabout_radius: None,
    }));
    city.links.push(ImportedLink {
        source_way_ids: vec![],
        from: 4,
        to: 5,
        points: vec![west, east],
        pattern: tram_pattern(0),
        frontage: false,
    });
    for _ in 0..2 {
        let error = import(&city).err().expect("same-deck crossing through rail turns");
        assert!(error.contains("RailTramConflict"), "{error}");
        city.links.reverse();
    }
}

#[test]
fn p8_tram_spine_grade_separation_clears_the_rail_turn() {
    use crate::map::RoadSegmentKind;

    init_test_simulation();
    for tram_first in [false, true] {
        let sim = Simulation::new_authored_flat(2, 55).unwrap();
        let mut map = sim.map_mut();
        let points = [
            vec2(256.0, 256.0).z(10.0), vec2(256.0, 136.0).z(10.0),
            vec2(256.0, 376.0).z(10.0), vec2(376.0, 376.0).z(10.0),
            vec2(136.0, 256.0).z(20.0), vec2(376.0, 256.0).z(20.0),
        ];
        let joints = points.map(|position| map.add_intersection(position));
        let rail = LanePatternBuilder::new().rail(true).build();
        let track = tram_pattern(0);
        let mut links = [(0, 1, &rail), (0, 2, &rail), (0, 3, &rail), (4, 5, &track)];
        if tram_first {
            links.reverse();
        }
        let roads = links.map(|(from, to, pattern)| {
            map.connect(joints[from], joints[to], pattern, RoadSegmentKind::Straight).unwrap()
        });
        map.finalize_import(&joints, &roads);
        assert!(map.intersections()[joints[0]].turns().any(|turn| turn.kind == TurnKind::Rail));
        let bytes = Bincode::encode(&*map).unwrap();
        let decoded: crate::map::Map = Bincode::decode(&bytes).unwrap();
        assert_eq!(Bincode::encode(&decoded).unwrap(), bytes);
    }
}

#[test]
fn p8_tram_map_stock_tape_hashes() {
    init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let ground = |x, y| MapProject::ground(vec2(x, y).z(0.0));
    let road = LanePatternBuilder::new().parking(false).build();
    let rail = LanePatternBuilder::new().rail(true).build();
    // The recorded tape predates the 4.0 m/s placement preset.
    let pedestrian = LanePattern {
        lanes_forward: vec![(LaneKind::Walking, 1.4)],
        lanes_backward: vec![(LaneKind::Walking, 1.4)],
        local_one_way: false,
    };
    let walking = crate::map::SmallRoadPreset::WalkingPath.lane_pattern();
    let single = |x, pattern| WorldCommand::MapMakeConnection {
        from: ground(x, 100.0),
        to: ground(x, 200.0),
        inter: None,
        pat: pattern,
    };
    let batch = |x, pattern: LanePattern| {
        WorldCommand::MapMakeMultipleConnections(
            vec![ground(x, 100.0), ground(x, 200.0), ground(x, 300.0)],
            vec![(0, 1, None, pattern.clone()), (1, 2, None, pattern)],
        )
    };
    for (command, accepted) in [
        (single(100.0, road), true),
        (single(200.0, rail.clone()), true),
        (batch(300.0, rail), true),
        (single(400.0, pedestrian.clone()), true),
        (batch(450.0, pedestrian), true),
        (batch(500.0, walking), false),
    ] {
        sim.apply_commands([&command]);
        assert_eq!(
            sim.read::<crate::world_command::CommandOutcomes>()
                .accepted
                .contains(&0),
            accepted
        );
    }
    assert_eq!(sim.map().roads().len(), 5);
    assert_eq!(sim.map().directed_route_revision(), (33, 0));
    let mut hashes = sim.hashes();
    hashes.remove("replay");
    hashes.remove("passenger_tram");
    // The driveway resource saves the route generation. The four raw-road
    // removals advance it from 29 to 33 with route invalidation in place.
    let expected = [
        ("binfos", 14827190432344535844),
        ("budget", 17938059891410835717),
        ("bus_recovery", 1912573936028582372),
        ("cargo_book", 7048191116194372706),
        ("cargo_progress", 956286968014291186),
        ("citystats", 9398413092801183635),
        ("closure_sweeps", 15864983052967808497),
        ("coverage_grid", 1912573936028582372),
        ("daily_economy_metrics", 956286968014291186),
        ("demography", 13919996363201335209),
        ("dispatcher", 956286968014291186),
        ("driveway_traffic", 322510715289857619),
        ("ecostats", 9958049724417292717),
        ("electricity_flow", 956286968014291186),
        ("env_grid", 1675276472254757908),
        ("fire_fleet", 6662973804773207269),
        ("fire_scenario_rules", 1912573936028582372),
        ("fires", 1675276472254757908),
        ("fleet_garbage", 956286968014291186),
        ("fleet_health", 956286968014291186),
        ("fleet_police", 956286968014291186),
        ("game_time", 13206943061312551685),
        ("government", 3927642977882817244),
        ("happiness", 956286968014291186),
        ("job_tiers", 17001085064307652278),
        ("junction_admission", 1912573936028582372),
        ("junction_policies", 1675276472254757908),
        ("land_ownership", 7784354942592584825),
        ("lane_scoring", 956286968014291186),
        ("lot_layout", 956286968014291186),
        ("map", 5383661776787491094),
        ("market", 17327047116172871038),
        ("mode_costs", 17455334961198331203),
        ("multiplayer_state", 956286968014291186),
        ("passenger_journey_stats", 2960791713045654214),
        ("passenger_rail", 6662973804773207269),
        ("passenger_rail_refresh", 6662973804773207269),
        ("pending_construction_cuts", 8503344446833051547),
        ("pmanagement", 1912573936028582372),
        ("progression", 4636760242487917148),
        ("property_parking", 395596399104602408),
        ("rail_trips", 956286968014291186),
        ("random_vehicles", 1912573936028582372),
        ("randprovider", 4642560148123737448),
        ("removed_props", 956286968014291186),
        ("residences", 1675276472254757908),
        ("road_frontage", 956286968014291186),
        ("service_demand", 6662973804773207269),
        ("service_incidents", 16757776305478926544),
        ("simoptions", 8679199074732294189),
        ("site_remnants", 956286968014291186),
        ("surface_lots", 1932225174209065371),
        ("train_reservations", 1912573936028582372),
        ("transit", 3643630093150755263),
        ("transit_stats", 3093949403449305588),
        ("transport_grid", 9137033585548243277),
        ("trip_origins", 956286968014291186),
        ("trip_stats", 6662973804773207269),
        ("utility_flow", 1912573936028582372),
        ("utility_water_sample", 1912573936028582372),
        ("world", 17911115052347178937),
        ("zone_demand", 1912573936028582372),
        ("zone_grid", 1675276472254757908),
    ];
    let actual: Vec<_> = hashes
        .iter()
        .map(|(key, &hash)| (key.as_str(), hash))
        .collect();
    assert_eq!(actual, expected);
}
#[test]
fn p8_tram_map_layout_validator_rejects_malformed_patterns() {
    use super::validate_tram_options;
    use crate::map::TramOptionError;

    assert_eq!(Bincode::encode(&LaneKind::Tram).unwrap(), [6]);
    let pattern = tram_pattern(1);
    let mut invalid = pattern.clone();
    invalid.lanes_forward.push((LaneKind::Parking, 5.0));
    assert_eq!(
        validate_tram_options(&invalid),
        Err(TramOptionError::Parking)
    );
    let mut invalid = pattern.clone();
    invalid.lanes_forward.pop();
    assert_eq!(
        validate_tram_options(&invalid),
        Err(TramOptionError::MissingSidewalk)
    );
    let mut invalid = pattern.clone();
    invalid.lanes_backward[0].0 = LaneKind::Rail;
    assert_eq!(validate_tram_options(&invalid), Err(TramOptionError::Rail));
    let mut invalid = pattern.clone();
    invalid.lanes_backward.remove(1);
    assert_eq!(
        validate_tram_options(&invalid),
        Err(TramOptionError::UnpairedTracks)
    );
    let mut invalid = pattern.clone();
    invalid.local_one_way = true;
    assert_eq!(
        validate_tram_options(&invalid),
        Err(TramOptionError::UnsupportedLayout)
    );
    let mut invalid = pattern.clone();
    invalid.lanes_forward.swap(1, 2);
    assert_eq!(
        validate_tram_options(&invalid),
        Err(TramOptionError::UnsupportedLayout)
    );
    assert_eq!(
        validate_tram_options(&tram_pattern(3)),
        Err(TramOptionError::UnsupportedLayout)
    );
    assert_eq!(validate_tram_options(&pattern), Ok(()));
}

#[test]
fn p8_tram_map_tight_curve_and_crossing_tracks_are_refused() {
    init_test_simulation();
    let track = tram_pattern(0);
    let elbow = network(&[
        (-Vec2::X * 100.0, track.clone()),
        (Vec2::Y * 100.0, track.clone()),
    ]);
    let error = import(&elbow).err().expect("undersized R14 elbow");
    assert!(error.contains("TramCurve"), "{error}");
    let crossing = network(&[
        (-Vec2::X * 100.0, track.clone()),
        (Vec2::X * 100.0, track.clone()),
        (-Vec2::Y * 100.0, track.clone()),
        (Vec2::Y * 100.0, track),
    ]);
    let error = import(&crossing).err().expect("crossing through tracks");
    assert!(error.contains("TramCrossing"), "{error}");
}

#[test]
fn p8_tram_map_conflicts_are_symmetric_and_budgeted() {
    use super::tram_conflicts;
    use crate::world_command::Rejection;

    init_test_simulation();
    let track = tram_pattern(1);
    let ordinary = LanePatternBuilder::new().parking(false).build();
    let city = network(&[
        (-Vec2::X * 120.0, track.clone()),
        (Vec2::X * 120.0, track),
        (-Vec2::Y * 120.0, ordinary.clone()),
        (Vec2::Y * 120.0, ordinary),
    ]);
    let (sim, ids) = import(&city).unwrap();
    let map = sim.map();
    let junction = &map.intersections()[ids.junctions[&0]];
    let turns: Vec<_> = junction.turns().collect();
    let conflicts =
        tram_conflicts(junction, map.lanes(), map.roads(), &turns, &mut 2_000_000).unwrap();
    for turn in turns.iter().filter(|turn| turn.kind == TurnKind::Tram) {
        let others = &conflicts[&turn.id];
        assert!(others
            .iter()
            .any(|id| junction.find_turn(*id).unwrap().kind == TurnKind::Driving));
        assert!(others
            .iter()
            .any(|id| junction.find_turn(*id).unwrap().kind == TurnKind::Crosswalk));
        assert!(others.iter().all(|id| conflicts[id].contains(&turn.id)));
    }
    assert!(matches!(
        tram_conflicts(junction, map.lanes(), map.roads(), &turns, &mut 1),
        Err(Rejection::TransitWorkLimit)
    ));
}

#[test]
fn p8_tram_fix_tram_lane_edit_beyond_the_budget_is_rejected_without_mutation() {
    use crate::economy::Government;
    use crate::map::road_edit::{preview_road_upgrade, road_edit_stamp, RoadUpgrade};
    use crate::world_command::{
        with_tram_commands_fixture, CommandOutcomes, PrepareBudget, Rejection,
    };
    use prototypes::Money;

    // INT-T1: a road edit that would add a tram lane on an unaffordable city must
    // come back as a budget rejection (never a panic) and leave the world untouched.
    init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let stock = LanePatternBuilder::new().parking(false).build();
    sim.apply_commands([&WorldCommand::MapMakeConnection {
        from: MapProject::ground(vec2(156.0, 281.0).z(10.0)),
        to: MapProject::ground(vec2(356.0, 281.0).z(10.0)),
        inter: None,
        pat: stock,
    }]);
    let road = sim.map().roads().keys().next().unwrap();
    let mut budget = PrepareBudget::for_preview(4_194_304);
    let stamp = road_edit_stamp(&sim, road, &mut budget).unwrap();
    let tram = LanePatternBuilder::tram(1).unwrap();
    let preview = preview_road_upgrade(&sim, road, stamp, &RoadUpgrade::TramEdit(tram.clone()), &mut budget).unwrap();
    assert!(preview.cost > Money::ZERO, "a tram lane must be priced");
    let quote = preview.quote;

    // The city cannot afford the quote.
    sim.write::<Government>().money = Money::ZERO;
    let before = sim.hashes();
    with_tram_commands_fixture(|| {
        sim.apply_commands([&WorldCommand::MapUpgradeRoad {
            road,
            expected: stamp,
            change: RoadUpgrade::TramEdit(tram),
            quote,
        }]);
    });
    let rejected = {
        let outcomes = sim.read::<CommandOutcomes>();
        outcomes.rejections_for(0).first().copied()
    };
    assert!(
        matches!(rejected, Some((_, Rejection::InsufficientFunds))),
        "expected InsufficientFunds, got {rejected:?}",
    );
    assert_eq!(sim.hashes(), before, "a rejected edit must not touch the world");
    assert!(
        !sim.map().get(road).unwrap().lanes_iter().any(|(_, kind)| kind.is_tram()),
        "no tram lane may appear on a rejected edit",
    );

    // The same edit succeeds once the city can pay: the rejection is about funds, not the pattern.
    sim.write::<Government>().money = preview.cost * 2;
    with_tram_commands_fixture(|| {
        sim.apply_commands([&WorldCommand::MapUpgradeRoad {
            road,
            expected: stamp,
            change: RoadUpgrade::TramEdit(LanePatternBuilder::tram(1).unwrap()),
            quote,
        }]);
    });
    assert!(
        sim.read::<CommandOutcomes>().rejections_for(0).is_empty(),
        "a funded tram lane edit must be accepted",
    );
    assert!(sim.map().get(road).unwrap().lanes_iter().any(|(_, kind)| kind.is_tram()));
}
