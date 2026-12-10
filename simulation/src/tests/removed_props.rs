use super::TestCtx;
use crate::map::{BuildingID, RemovedProps};
use crate::world_command::{CommandOutcomes, Rejection};
use crate::{Simulation, WorldCommand};
use common::saveload::SnapshotRevision;
use geom::{vec2, vec3};

fn city() -> (TestCtx, BuildingID) {
    let test = TestCtx::new_fast();
    test.build_roads(&[vec3(80.0, 100.0, 0.0), vec3(440.0, 100.0, 0.0)]);
    let house = test.build_house_near(vec2(140.0, 125.0));
    (test, house)
}

fn remove(building: BuildingID, model: &str, name: &str) -> WorldCommand {
    WorldCommand::RemoveProp {
        building,
        model: model.to_owned(),
        name: name.to_owned(),
    }
}

fn outcomes(test: &mut TestCtx, commands: &[WorldCommand]) -> Vec<(&'static str, Rejection)> {
    test.g.apply_commands(commands);
    test.g.read::<CommandOutcomes>().last.to_vec()
}

fn removed(test: &TestCtx, building: BuildingID, model: &str) -> Vec<String> {
    test.g
        .read::<RemovedProps>()
        .names(building, model)
        .map(|names| names.iter().cloned().collect())
        .unwrap_or_default()
}

#[test]
fn a_prop_is_removed_and_restored() {
    let (mut test, house) = city();
    assert!(outcomes(
        &mut test,
        &[
            remove(house, "house_2", "prop_tree_03"),
            remove(house, "house_2", "prop_bench_01"),
            remove(house, "house_2", "prop_tree_03"),
        ]
    )
    .is_empty());
    assert_eq!(
        removed(&test, house, "house_2"),
        ["prop_bench_01", "prop_tree_03"]
    );
    assert_eq!(test.g.read::<RemovedProps>().count(house, "house_2"), 2);

    assert!(outcomes(&mut test, &[WorldCommand::RestoreProps { building: house }]).is_empty());
    assert!(test.g.read::<RemovedProps>().is_empty());
    assert_eq!(test.g.read::<RemovedProps>().count(house, "house_2"), 0);
}

#[test]
fn removal_needs_a_live_building_and_a_prop_name() {
    let (mut test, house) = city();
    let gone = test.build_house_near(vec2(300.0, 125.0));
    test.remove_fixture_building(gone);
    for building in [gone, BuildingID::default()] {
        let outcomes = outcomes(
            &mut test,
            &[
                remove(building, "house_2", "prop_tree_03"),
                WorldCommand::RestoreProps { building },
            ],
        );
        assert!(
            outcomes
                .iter()
                .all(|(_, rejection)| *rejection == Rejection::MissingReference),
            "{outcomes:?}"
        );
        assert_eq!(outcomes.len(), 2, "{outcomes:?}");
    }

    let bad_names = [
        "bench",
        "prop_",
        "prop_bench 01",
        "../prop_bench_01",
        &format!("prop_{}", "x".repeat(80)),
    ];
    for name in bad_names {
        assert_eq!(
            outcomes(&mut test, &[remove(house, "house_2", name)]).len(),
            1,
            "{name} is refused"
        );
    }
    for model in ["", "a b", &"m".repeat(80)] {
        assert_eq!(
            outcomes(&mut test, &[remove(house, model, "prop_bench_01")]).len(),
            1,
            "model {model:?} is refused"
        );
    }
    assert!(test.g.read::<RemovedProps>().is_empty());
}

#[test]
fn removal_is_deterministic_and_changes_nothing_else() {
    let (mut test, house) = city();
    let (mut twin, twin_house) = city();
    assert_eq!(house, twin_house);
    let before = test.g.hashes();
    test.apply(&[
        remove(house, "house_2", "prop_tree_03"),
        remove(house, "house_2", "prop_bench_01"),
        remove(house, "house_2", "prop_fence_segment_12"),
    ]);
    twin.apply(&[
        remove(house, "house_2", "prop_fence_segment_12"),
        remove(house, "house_2", "prop_bench_01"),
        remove(house, "house_2", "prop_tree_03"),
    ]);
    let after = test.g.hashes();
    assert_eq!(after, twin.g.hashes(), "the order of removals is not state");
    for (section, hash) in &before {
        if section != "removed_props" {
            assert_eq!(after[section], *hash, "{section} changed");
        }
    }
    assert_ne!(after["removed_props"], before["removed_props"]);

    test.apply(&[WorldCommand::RestoreProps { building: house }]);
    assert_eq!(test.g.hashes(), before, "restoring brings the city back");
}

#[test]
fn removed_props_survive_a_save() {
    let (mut test, house) = city();
    test.apply(&[
        remove(house, "house_2", "prop_tree_03"),
        remove(house, "house_2", "prop_bench_01"),
    ]);
    let bytes = test
        .g
        .encode_slot(SnapshotRevision::new(1))
        .unwrap()
        .into_snapshot_bytes();
    let loaded = Simulation::load_compressed_snapshot(&bytes, crate::MAX_SNAPSHOT_BYTES).unwrap();
    assert_eq!(
        *loaded.read::<RemovedProps>(),
        *test.g.read::<RemovedProps>()
    );
    let (mut expected, mut actual) = (test.g.hashes(), loaded.hashes());
    expected.remove("replay");
    actual.remove("replay");
    assert_eq!(actual, expected);
}

#[test]
fn a_save_without_removed_props_loads_with_none() {
    use common::saveload::{Bincode, Encoder};
    let (mut test, house) = city();
    let empty = Bincode::encode(&RemovedProps::default()).unwrap();
    assert_eq!(
        test.g.hashes()["removed_props"],
        common::hash_u64(&empty),
        "a city that removed nothing saves the empty set"
    );
    test.apply(&[remove(house, "house_2", "prop_tree_03")]);
    // An older save: the same city with the section taken out of its payload, loaded the way a
    // slot is (the registry fills in what an optional section lacks).
    let mut saved: crate::SimulationDeser =
        Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap();
    assert!(saved.res.remove("removed_props").is_some());
    let loaded = saved.into_sim().unwrap();
    assert!(loaded.read::<RemovedProps>().is_empty());
    assert_eq!(loaded.hashes()["removed_props"], common::hash_u64(&empty));
}

#[test]
fn the_building_cap_binds_writes_like_it_binds_loads() {
    use common::saveload::{Bincode, Encoder};
    use slotmapd::KeyData;
    let building = |n: u64| BuildingID::from(KeyData::from_ffi(1 << 32 | n));
    let mut props = RemovedProps::default();
    let mut accepted = 0_u64;
    for n in 1..=crate::map::MAX_BUILDINGS_WITH_REMOVED_PROPS as u64 + 5 {
        accepted += u64::from(props.remove(building(n), "house_2", "prop_tree_03"));
    }
    assert_eq!(
        accepted,
        crate::map::MAX_BUILDINGS_WITH_REMOVED_PROPS as u64
    );
    // A building that already has a set still takes more props at the cap, and a save of the
    // full set loads again.
    assert!(props.remove(building(1), "house_2", "prop_tree_04"));
    assert!(!props.remove(
        building(crate::map::MAX_BUILDINGS_WITH_REMOVED_PROPS as u64 + 1),
        "house_2",
        "prop_tree_03"
    ));
    let bytes = Bincode::encode(&props).unwrap();
    assert!(Bincode::decode::<RemovedProps>(&bytes).is_ok());
}

#[test]
fn removing_the_building_prunes_its_props() {
    let (mut test, house) = city();
    let keeper = test.build_house_near(vec2(300.0, 125.0));
    assert_ne!(house, keeper);
    test.apply(&[
        remove(house, "house_2", "prop_tree_03"),
        remove(keeper, "house_2", "prop_tree_03"),
    ]);
    test.remove_fixture_building(house);
    let props = test.g.read::<RemovedProps>();
    assert_eq!(props.buildings().collect::<Vec<_>>(), [keeper]);
}

#[test]
fn a_model_change_makes_stale_entries_inert_until_they_are_restored() {
    let (mut test, house) = city();
    test.apply(&[
        remove(house, "house_1", "prop_tree_03"),
        remove(house, "house_1", "prop_bench_01"),
    ]);
    assert_eq!(test.g.read::<RemovedProps>().count(house, "house_2"), 0);
    assert!(!test
        .g
        .read::<RemovedProps>()
        .is_removed(house, "house_2", "prop_tree_03"));
    assert_eq!(test.g.read::<RemovedProps>().count(house, "house_1"), 2);
    assert!(test.g.read::<RemovedProps>().is_stale(house, "house_2"));
    assert!(!test.g.read::<RemovedProps>().is_stale(house, "house_1"));

    // A removal for another model than the stored one changes nothing: it must not wipe the
    // removals the building's current model has.
    test.apply(&[remove(house, "house_2", "prop_bollard_02")]);
    assert_eq!(
        removed(&test, house, "house_1"),
        ["prop_bench_01", "prop_tree_03"]
    );
    assert_eq!(test.g.read::<RemovedProps>().count(house, "house_2"), 0);

    test.apply(&[
        WorldCommand::RestoreProps { building: house },
        remove(house, "house_2", "prop_bollard_02"),
    ]);
    assert_eq!(removed(&test, house, "house_2"), ["prop_bollard_02"]);
    assert_eq!(test.g.read::<RemovedProps>().count(house, "house_1"), 0);
}

#[test]
fn a_removal_for_a_stale_model_keeps_the_current_removals() {
    let (mut test, house) = city();
    test.apply(&[remove(house, "house_2", "prop_tree_03")]);
    test.apply(&[remove(house, "house_1", "prop_bench_01")]);
    assert_eq!(removed(&test, house, "house_2"), ["prop_tree_03"]);
    assert!(!test
        .g
        .read::<RemovedProps>()
        .is_removed(house, "house_1", "prop_bench_01"));
}

#[test]
fn a_building_removes_at_most_so_many_props() {
    let (mut test, house) = city();
    let commands: Vec<_> = (0..crate::map::MAX_REMOVED_PER_BUILDING + 5)
        .map(|n| remove(house, "house_2", &format!("prop_tree_{n}")))
        .collect();
    test.apply(&commands);
    assert_eq!(
        test.g.read::<RemovedProps>().count(house, "house_2"),
        crate::map::MAX_REMOVED_PER_BUILDING
    );
}

#[test]
fn a_save_with_a_malformed_removed_set_is_refused() {
    use common::saveload::{Bincode, Encoder};
    use std::collections::{BTreeMap, BTreeSet};
    let (_, house) = city();
    let set = |model: &str, names: &[&str]| {
        BTreeMap::from([(
            house,
            crate::map::RemovedSet {
                model: model.to_owned(),
                names: names
                    .iter()
                    .map(|name| (*name).to_owned())
                    .collect::<BTreeSet<_>>(),
            },
        )])
    };
    for bad in [
        set("house_2", &[]),
        set("", &["prop_tree_03"]),
        set("house_2", &["tree"]),
    ] {
        let bytes = Bincode::encode(&bad).unwrap();
        assert!(Bincode::decode::<RemovedProps>(&bytes).is_err());
    }
    let good = Bincode::encode(&set("house_2", &["prop_tree_03"])).unwrap();
    assert!(Bincode::decode::<RemovedProps>(&good).is_ok());
}

#[test]
fn a_removal_previews_for_a_live_building_only() {
    let (mut test, house) = city();
    let gone = test.build_house_near(vec2(300.0, 125.0));
    test.remove_fixture_building(gone);
    let restore = |building| WorldCommand::RestoreProps { building };
    for command in [remove(house, "house_2", "prop_tree_03"), restore(house)] {
        assert!(command.preview(&test.g).is_ok(), "{command:?}");
    }
    for command in [remove(gone, "house_2", "prop_tree_03"), restore(gone)] {
        assert!(
            matches!(command.preview(&test.g), Err(Rejection::MissingReference)),
            "{command:?}"
        );
    }
}

/// A player batch, marked for undo the way the native client sends it.
fn player(test: &mut TestCtx, commands: &[WorldCommand]) {
    let mut batch = crate::world_command::WorldCommands::from(commands.to_vec());
    batch.track_construction(&test.g);
    test.g.apply_commands(batch.iter());
}

fn undo(test: &mut TestCtx) -> Vec<(&'static str, Rejection)> {
    outcomes(test, &[WorldCommand::UndoConstruction])
}

#[test]
fn removing_a_prop_is_undone_and_redone() {
    let (mut test, house) = city();
    player(&mut test, &[remove(house, "house_2", "prop_tree_03")]);
    player(&mut test, &[remove(house, "house_2", "prop_bench_01")]);
    assert_eq!(
        removed(&test, house, "house_2"),
        ["prop_bench_01", "prop_tree_03"]
    );

    assert!(undo(&mut test).is_empty());
    assert_eq!(removed(&test, house, "house_2"), ["prop_tree_03"]);
    assert!(undo(&mut test).is_empty());
    assert!(test.g.read::<RemovedProps>().is_empty());
    assert_eq!(
        undo(&mut test),
        [("UndoConstruction", Rejection::NoConstructionHistory)]
    );

    assert!(outcomes(&mut test, &[WorldCommand::RedoConstruction]).is_empty());
    assert!(outcomes(&mut test, &[WorldCommand::RedoConstruction]).is_empty());
    assert_eq!(
        removed(&test, house, "house_2"),
        ["prop_bench_01", "prop_tree_03"]
    );
}

#[test]
fn removing_a_prop_and_demolishing_its_building_can_be_undone_and_redone() {
    use crate::map::BuildingKind;
    use crate::souls::demolition::{demolition_quote, demolition_status};

    // Cover a batch that starts with no removals and one that must restore an older set.
    for preexisting in [false, true] {
        let (mut test, house) = city();
        if preexisting {
            test.apply(&[remove(house, "house_2", "prop_tree_03")]);
        }
        let before = removed(&test, house, "house_2");
        let quote = demolition_quote(&test.g, house).unwrap().quote;
        // The bulldozer applies prop removals before demolition in the same confirmation.
        player(
            &mut test,
            &[
                remove(house, "house_2", "prop_bench_01"),
                WorldCommand::MapStartDemolition { site: house, quote },
            ],
        );
        assert!(test.g.read::<CommandOutcomes>().last.is_empty());
        assert_eq!(
            test.g.map().get(house).unwrap().kind,
            BuildingKind::SiteRemnant
        );
        assert!(demolition_status(&test.g, house).is_some());
        assert!(test.g.read::<RemovedProps>().is_empty());

        assert_eq!(undo(&mut test), []);
        assert_eq!(test.g.map().get(house).unwrap().kind, BuildingKind::House);
        assert!(demolition_status(&test.g, house).is_none());
        assert_eq!(removed(&test, house, "house_2"), before);

        assert_eq!(outcomes(&mut test, &[WorldCommand::RedoConstruction]), []);
        assert_eq!(
            test.g.map().get(house).unwrap().kind,
            BuildingKind::SiteRemnant
        );
        assert!(demolition_status(&test.g, house).is_some());
        assert!(test.g.read::<RemovedProps>().is_empty());
    }
}

#[test]
fn restoring_props_is_undone() {
    let (mut test, house) = city();
    player(
        &mut test,
        &[
            remove(house, "house_2", "prop_tree_03"),
            remove(house, "house_2", "prop_bench_01"),
        ],
    );
    player(&mut test, &[WorldCommand::RestoreProps { building: house }]);
    assert!(test.g.read::<RemovedProps>().is_empty());
    assert!(undo(&mut test).is_empty());
    assert_eq!(
        removed(&test, house, "house_2"),
        ["prop_bench_01", "prop_tree_03"]
    );
    // A removal of a prop that is already removed changes nothing and records nothing: the
    // next undo takes back the earlier batch.
    player(&mut test, &[remove(house, "house_2", "prop_tree_03")]);
    assert!(undo(&mut test).is_empty());
    assert_eq!(removed(&test, house, "house_2").len(), 0);
}

#[test]
fn an_undo_that_finds_the_set_changed_is_refused() {
    let (mut test, house) = city();
    player(&mut test, &[remove(house, "house_2", "prop_tree_03")]);
    // The set moved on without the history (a command outside a tracked batch).
    test.apply(&[remove(house, "house_2", "prop_bench_01")]);
    assert_eq!(
        undo(&mut test),
        [("UndoConstruction", Rejection::ConstructionChanged)]
    );
    assert_eq!(
        removed(&test, house, "house_2"),
        ["prop_bench_01", "prop_tree_03"]
    );
}

#[test]
fn an_undo_for_a_demolished_building_is_refused() {
    let (mut test, house) = city();
    player(&mut test, &[remove(house, "house_2", "prop_tree_03")]);
    test.remove_fixture_building(house);
    assert_eq!(
        undo(&mut test),
        [("UndoConstruction", Rejection::ConstructionChanged)]
    );
    assert!(test.g.read::<RemovedProps>().is_empty());
}
