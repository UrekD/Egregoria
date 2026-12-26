use common::saveload::{Bincode, Encoder};

use crate::tests::init_test_simulation;
use crate::{Simulation, SimulationDeser};

const RESOURCES: [&str; 7] = [
    "demography",
    "job_tiers",
    "districts",
    "goals",
    "demand_p10",
    "citystats_p10",
    "income_snapshot",
];

#[test]
fn p10_resources_are_required_and_only_the_active_ones_change_the_hash() {
    init_test_simulation();
    let sim = Simulation::new(false);
    let bytes = Bincode::encode(&sim).unwrap();
    for name in RESOURCES {
        let mut snapshot: SimulationDeser = Bincode::decode(&bytes).unwrap();
        assert!(snapshot.res.remove(name).is_some(), "{name} was never saved");
        let error = snapshot.into_sim().err().expect(name).to_string();
        assert!(
            error.contains(name) && error.contains("presence or absence"),
            "{error}"
        );
        let mut malformed: SimulationDeser = Bincode::decode(&bytes).unwrap();
        malformed.res.get_mut(name).unwrap().push(0);
        let error = malformed.into_sim().err().expect(name).to_string();
        // An active demography is followed by its vacancy index, so the stray
        // byte can also truncate that section.
        assert!(
            error.contains(name)
                && (error.contains("trailing wire data")
                    || (name == "demography" && error.contains("truncated wire data"))),
            "{error}"
        );
    }

    // A new game runs the life course and the tiered matcher; the rest stay
    // out of the hash map until they hold something.
    let hashes = sim.hashes();
    for name in ["demography", "job_tiers"] {
        assert!(hashes.contains_key(name), "{name} is active in a new game");
    }
    for name in ["districts", "goals", "demand_p10", "citystats_p10", "income_snapshot"] {
        assert!(!hashes.contains_key(name), "{name} changed the base hash");
    }
    sim.write::<crate::economy::goals::Goals>().done.insert(1);
    let restored: Simulation = Bincode::decode(&Bincode::encode(&sim).unwrap()).unwrap();
    assert!(restored.hashes().contains_key("goals"));
    assert_eq!(restored.hashes(), sim.hashes());
}

#[test]
fn name_bounds_on_both_decoders() {
    use crate::world_command::ReplayCommandDto;

    #[derive(serde::Deserialize)]
    struct ReplayDto(#[serde(deserialize_with = "ReplayCommandDto::deserialize")] WorldCommand);

    for (name, valid) in [("é".repeat(32), true), ("é".repeat(33), false)] {
        let commands = [
            WorldCommand::DistrictCreate {
                name: name.clone(),
                color: 0,
            },
            WorldCommand::DistrictEdit {
                id: DistrictID(0),
                name,
                color: 0,
            },
        ];
        for command in commands {
            let wire = Bincode::decode::<WorldCommand>(&Bincode::encode(&command).unwrap());
            let replay = JSON::decode::<ReplayDto>(&JSON::encode(&command).unwrap());
            if valid {
                assert_eq!(wire.unwrap().kind(), command.kind());
                assert_eq!(replay.unwrap().0.kind(), command.kind());
            } else {
                assert!(wire.err().unwrap().to_string().contains("64 bytes"));
                assert!(replay.err().unwrap().to_string().contains("64 bytes"));
            }
        }
    }
}

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Debug;

use common::saveload::{SnapshotRevision, WireDecode, WireReader, JSON};
use geom::{vec2, vec3, Vec2, Vec3, OBB};
use prototypes::{Tick, TICKS_PER_DAY};
use serde::{de::DeserializeOwned, Serialize};
use slotmapd::{Key, KeyData};

use crate::economy::{goals::*, income::*, jobtiers::*, CityStats, ZoneDemand};
use crate::map::{districts::*, BuildingID, LandMode, ZoneKind};
use crate::souls::demography::*;
use crate::utils::replay::ReplayJson;
use crate::world_command::{WorldCommand, WorldCommands};
use crate::{CompanyID, HumanID, MapPreset, NewGameOptions};

fn key<K: Key>(index: u32) -> K {
    K::from(KeyData::from_ffi((1_u64 << 32) | u64::from(index)))
}

fn sample_life() -> Life {
    Life {
        born_life_day: -90,
        edu: EduLevel::None,
        adult_edu_days: 0,
        flags: 0,
        cohorts: [None; 3],
        retire_event: None,
        senior_event: None,
        home_pos: Vec2::ZERO,
    }
}

fn sample_cohort(parent: HumanID) -> Cohort {
    Cohort {
        born_life_day: 0,
        n: 1,
        school_days: 0,
        edu: EduLevel::None,
        stage: CohortStage::Dependent { parent },
        come_of_age: None,
    }
}

fn sample_district() -> District {
    District {
        name: "Riverside".into(),
        color: 3,
        policy: Policy::default(),
        state: DistrictState::Active,
    }
}

fn sample_resources(
    seed: u64,
) -> (
    Demography,
    JobTiers,
    Districts,
    Goals,
    DemandP10,
    CityStatsP10,
    IncomeSnapshot,
) {
    let index = 1 + (seed % 10_000) as u32;
    let human = key(index);
    let company = key(index + 1);
    let building = key(index + 2);
    let cohort = CohortId(seed);
    let due = (seed, EventId(seed / 2));
    let demo = Demography {
        origin_life_day: -(index as i64),
        lives: BTreeMap::from([(
            human,
            Life {
                adult_edu_days: index as u16,
                home_pos: vec2(-0.25, 1.5),
                cohorts: [Some(cohort), None, Some(CohortId(seed / 2))],
                ..sample_life()
            },
        )]),
        cohorts: BTreeMap::from([
            (
                cohort,
                Cohort {
                    stage: CohortStage::Ward {
                        since_slice: seed,
                        expires_slice: seed,
                        origin: building,
                        last_pos: vec2(3.0, 4.0),
                    },
                    come_of_age: Some(due),
                    ..sample_cohort(human)
                },
            ),
            (
                CohortId(seed.wrapping_add(1)),
                Cohort {
                    stage: CohortStage::Waiting {
                        since_slice: 0,
                        expires_slice: seed,
                        origin: building,
                        last_pos: vec2(4.0, 3.0),
                        orphan: true,
                    },
                    ..sample_cohort(human)
                },
            ),
            (CohortId(seed.wrapping_add(2)), sample_cohort(human)),
        ]),
        due: BTreeMap::from([
            (due, LifeEvent::ComeOfAge(cohort)),
            ((seed, EventId(seed / 2 + 1)), LifeEvent::SeniorCheck(human)),
            ((seed, EventId(seed / 2 + 2)), LifeEvent::Retire(human)),
        ]),
        next_event: seed,
        next_cohort: seed,
        slice: seed,
        stage: SliceStage::Visits,
        cursor: Some(Member::Cohort(cohort)),
        retiring: BTreeMap::from([(human, seed)]),
        departures: BTreeSet::from([human]),
        placement_cursor: Some(cohort),
        ledger: DemoLedger {
            days: BTreeMap::from([(
                0,
                DemoTotals {
                    births: seed,
                    ..Default::default()
                },
            )]),
        },
        ..Demography::default()
    };
    let tiers = JobTiers {
        assign: BTreeMap::from([(
            human,
            JobAssign {
                company,
                tier: JobTier::Skilled,
            },
        )]),
        match_cursor: Some(company),
        ..JobTiers::default()
    };
    let district = DistrictID(index);
    let districts = Districts {
        next_id: index + 1,
        defs: BTreeMap::from([(
            district,
            District {
                name: format!("Süd {index}"),
                policy: Policy {
                    tax_delta_permille: [-290, 0, 1, 290],
                    ..Policy::default()
                },
                state: DistrictState::Removing,
                ..sample_district()
            },
        )]),
        receipts: BTreeMap::from([(district, prototypes::Money::new_inner(12345))]),
        cells: BTreeMap::from([
            ((-(index as i32), index as i32), district),
            ((0, 0), district),
        ]),
        ..Districts::default()
    };
    let goals = Goals {
        done: BTreeSet::from([1, 2]),
        streak: BTreeMap::from([(3, 5)]),
        samples_skipped: BTreeMap::from([(3, index)]),
        last_sample_day: Some(index as i64),
    };
    let demand = DemandP10 {
        household_formation: 0.125,
        affordability: -1.0,
        educated_unemployed: 6.0,
        uneducated_unemployed: -123.0,
        skilled_shortage: [index, 0, 1],
        effective_tax_permille: [Some(0), None, Some(290), None],
    };
    let sample = CityStatsP10Sample {
        life_day: index as i64,
        people: seed,
        dependents: index,
        coverage_share: Some(610),
        ..CityStatsP10Sample::default()
    };
    let stats = CityStatsP10 {
        latest: Some(sample),
        history: [sample].into(),
    };
    let income = IncomeSnapshot {
        published_hour: Some(seed),
        city_median_wage: 1100,
        median_burden: Some(144),
        by_building: BTreeMap::from([(
            building,
            HomeEconomics {
                income_idx: 3200,
                rent_idx: 500,
                burden: Some(156),
                adults: 2,
            },
        )]),
    };
    (demo, tiers, districts, goals, demand, stats, income)
}

fn check_prefixes<T: WireDecode + Serialize + Debug + PartialEq>(value: T) {
    let bytes = Bincode::encode(&value).unwrap();
    assert_eq!(WireReader::decode::<T>(&bytes).unwrap(), value);
    for end in 0..bytes.len() {
        assert!(
            WireReader::decode::<T>(&bytes[..end]).is_err(),
            "accepted prefix at byte {end}"
        );
    }
    let mut trailing = bytes;
    trailing.push(0);
    assert!(WireReader::decode::<T>(&trailing).is_err());
}

#[test]
fn wire_reader_roundtrips_and_rejects_every_prefix() {
    check_prefixes(Demography::default());
    check_prefixes(JobTiers::default());
    check_prefixes(Districts::default());
    check_prefixes(Goals::default());
    check_prefixes(DemandP10::default());
    check_prefixes(CityStatsP10::default());
    check_prefixes(IncomeSnapshot::default());

    for seed in 0..16 {
        let (demo, tiers, districts, goals, demand, stats, income) =
            sample_resources(common::hash_u64(seed));
        check_prefixes(demo);
        check_prefixes(tiers);
        check_prefixes(districts);
        check_prefixes(goals);
        check_prefixes(demand);
        check_prefixes(stats);
        check_prefixes(income);
    }
}

#[test]
fn decode_agrees_with_bincode_on_valid_input() {
    fn check<T: WireDecode + Serialize + DeserializeOwned + Debug + PartialEq>(value: T) {
        let bytes = Bincode::encode(&value).unwrap();
        assert_eq!(
            WireReader::decode::<T>(&bytes).unwrap(),
            Bincode::decode::<T>(&bytes).unwrap()
        );
    }
    for seed in [
        0_u64,
        250,
        251,
        u16::MAX as u64,
        u32::MAX as u64 + 1,
        u64::MAX,
    ] {
        let (demo, tiers, districts, goals, demand, stats, income) = sample_resources(seed);
        check(demo);
        check(tiers);
        check(districts);
        check(goals);
        check(demand);
        check(stats);
        check(income);
    }
}

#[test]
fn min_encoded_bytes_match_measured_encoding() {
    fn check(value: impl Serialize, expected: usize) {
        assert_eq!(Bincode::encoded_size(&value).unwrap(), expected);
    }
    let human: HumanID = key(1);
    let building: BuildingID = key(1);
    let company: CompanyID = key(1);
    check(human, MIN_SLOT_KEY_BYTES);
    check((human, sample_life()), MIN_LIFE_ENTRY_BYTES);
    check((CohortId(0), sample_cohort(human)), MIN_COHORT_ENTRY_BYTES);
    check(
        ((0_u64, EventId(0)), LifeEvent::ComeOfAge(CohortId(0))),
        MIN_EVENT_ENTRY_BYTES,
    );
    check((human, 0_u64), MIN_RETIRING_ENTRY_BYTES);
    check((0_i64, DemoTotals::default()), MIN_LEDGER_ENTRY_BYTES);
    check(
        (
            human,
            JobAssign {
                company,
                tier: JobTier::Basic,
            },
        ),
        MIN_ASSIGN_ENTRY_BYTES,
    );
    check((building, HomeEconomics::default()), MIN_HOME_ENTRY_BYTES);
    check(
        (
            DistrictID(0),
            District {
                name: String::new(),
                ..sample_district()
            },
        ),
        MIN_DISTRICT_ENTRY_BYTES,
    );
    check(
        ((0_i32, 0_i32), DistrictID(0)),
        MIN_DISTRICT_CELL_ENTRY_BYTES,
    );
    check(0_u16, MIN_GOAL_ID_BYTES);
    check((0_u16, 0_u16), MIN_GOAL_COUNTER_ENTRY_BYTES);
    check((0_u16, 0_u32), MIN_GOAL_COUNTER_ENTRY_BYTES);
    check(CityStatsP10Sample::default(), MIN_CITY_SAMPLE_BYTES);
}

#[test]
fn wire_reader_rejects_duplicate_and_non_ascending_keys() {
    for indices in [[1, 1], [2, 1]] {
        let lives = indices.map(|index| (key::<HumanID>(index), sample_life()));
        let mut bytes = Bincode::encode(&(0_i64, lives.as_slice())).unwrap();
        bytes.extend_from_slice(&Bincode::encode(&Demography::default()).unwrap()[2..]);
        assert!(Bincode::decode::<Demography>(&bytes).is_ok());
        assert!(WireReader::decode::<Demography>(&bytes)
            .unwrap_err()
            .to_string()
            .contains("strictly ascending"));
    }
    for xs in [[1, 1], [2, 1]] {
        let cells = xs.map(|x| ((x, 0_i32), DistrictID(0)));
        let defs = BTreeMap::from([(DistrictID(0), sample_district())]);
        let bytes = Bincode::encode(&(1_u32, &defs, cells.as_slice(), 0_u64)).unwrap();
        assert!(Bincode::decode::<Districts>(&bytes).is_ok());
        assert!(WireReader::decode::<Districts>(&bytes)
            .unwrap_err()
            .to_string()
            .contains("strictly ascending"));
    }
    let bytes = Bincode::encode(&(
        [1_u16, 1].as_slice(),
        BTreeMap::<u16, u16>::new(),
        BTreeMap::<u16, u32>::new(),
        None::<i64>,
    ))
    .unwrap();
    assert!(WireReader::decode::<Goals>(&bytes)
        .unwrap_err()
        .to_string()
        .contains("set keys"));
}

#[test]
fn wire_reader_checks_actual_remaining_bytes_before_allocation() {
    fn refuses<T: Debug + WireDecode>(bytes: Vec<u8>) {
        assert!(WireReader::decode::<T>(&bytes)
            .unwrap_err()
            .to_string()
            .contains("length exceeds remaining bytes"));
    }
    refuses::<JobTiers>(Bincode::encode(&u64::MAX).unwrap());
    let mut demo = Bincode::encode(&(0_i64, 0_u64, u64::MAX)).unwrap();
    demo.extend_from_slice(&Bincode::encode(&Demography::default()).unwrap()[3..]);
    refuses::<Demography>(demo);
    let defs = BTreeMap::from([(DistrictID(0), sample_district())]);
    refuses::<Districts>(Bincode::encode(&(1_u32, &defs, u64::MAX, 0_i32)).unwrap());

    for name in ["x".repeat(65), "river\nside".into(), "x".repeat(33)] {
        let mut district = Districts::default();
        district.defs.insert(
            DistrictID(0),
            District {
                name,
                ..sample_district()
            },
        );
        let bytes = Bincode::encode(&district).unwrap();
        assert!(WireReader::decode::<Districts>(&bytes).is_err());
    }
}

#[test]
fn demand_and_citystats_bytes_unchanged() {
    // Captured from a stock Flat city after 1,000 ticks on int-015 bd7c684b.
    let demand_bytes = include_bytes!("fixtures/p10-zone-demand.bc");
    let stats_bytes = include_bytes!("fixtures/p10-citystats.bc");
    let demand: ZoneDemand = Bincode::decode(demand_bytes).unwrap();
    let stats: CityStats = Bincode::decode(stats_bytes).unwrap();
    assert!(demand.drivers(ZoneKind::Residential).is_some());
    assert!(stats.history.samples(0).next().is_some());
    assert_eq!(Bincode::encode(&demand).unwrap(), demand_bytes);
    assert_eq!(Bincode::encode(&stats).unwrap(), stats_bytes);
}

#[test]
fn p10_stage_roundtrip() {
    use common::saveload::SlotId;

    struct Scratch(std::path::PathBuf);
    impl Drop for Scratch {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    init_test_simulation();
    let mut uninterrupted = Simulation::new_game(&NewGameOptions {
        preset: MapPreset::Flat,
        terrain_chunks: NewGameOptions::MIN_TERRAIN_CHUNKS,
        ..NewGameOptions::default()
    })
    .unwrap();
    let mut schedule = Simulation::schedule();
    for _ in 0..2 * TICKS_PER_DAY {
        uninterrupted.tick(&mut schedule, []);
    }

    let root = Scratch(std::env::temp_dir().join(format!("egr-p10-stage-{}", std::process::id())));
    std::fs::create_dir(&root.0).unwrap();
    let slot = SlotId::new("p10-stage").unwrap();
    uninterrupted
        .save_to_slot(&root.0, &slot, SnapshotRevision::new(1))
        .unwrap();
    let mut resumed = Simulation::load_from_slot(&root.0, &slot).unwrap();
    assert_eq!(resumed.hashes(), uninterrupted.hashes());

    let mut resumed_schedule = Simulation::schedule();
    for _ in 0..TICKS_PER_DAY {
        uninterrupted.tick(&mut schedule, []);
        resumed.tick(&mut resumed_schedule, []);
    }
    assert_eq!(resumed.hashes(), uninterrupted.hashes());
}

#[test]
fn p10_load_with_continuation_indexes_jobs_once_and_keeps_the_result() {
    use common::saveload::SlotId;

    init_test_simulation();
    let mut sim = Simulation::new_authored_flat(1, 0).unwrap();
    sim.write::<JobTiers>().continuation = Some(MatchContinuation::default());
    let root = std::env::temp_dir().join(format!("egr-p10-jobs-once-{}", std::process::id()));
    std::fs::create_dir(&root).unwrap();
    let slot = SlotId::new("jobs-once").unwrap();
    sim.save_to_slot(&root, &slot, SnapshotRevision::new(1))
        .unwrap();
    let loaded = Simulation::load_from_slot(&root, &slot);
    std::fs::remove_dir_all(&root).unwrap();
    let loaded = loaded.unwrap();
    assert!(loaded.read::<JobTiers>().indexed);
    assert!(loaded.read::<JobTiers>().continuation.is_some());
    assert_eq!(loaded.hashes(), sim.hashes());
}

#[test]
fn p10_stage_load_rejects_unknown_company_prototype() {
    use crate::map::BuildingKind;
    use crate::souls::goods_company::GoodsCompanyState;
    use crate::world::CompanyEnt;
    use crate::SaveLoadError;
    use common::saveload::SlotId;
    use geom::Transform;
    use prototypes::{BuildingGen, GoodsCompanyID};

    struct Scratch(std::path::PathBuf);
    impl Drop for Scratch {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    init_test_simulation();
    let mut sim = Simulation::new_authored_flat(1, 0).unwrap();
    sim.write::<JobTiers>().continuation = Some(MatchContinuation::default());
    let position = vec2(128.0, 128.0);
    let building = sim
        .map_mut()
        .build_special_building(
            &OBB::new(position, Vec2::X, 16.0, 16.0),
            BuildingKind::ExternalTrading,
            BuildingGen::NoWalkway {
                door_pos: Vec2::ZERO,
            },
            None,
            None,
        )
        .unwrap();
    let proto = GoodsCompanyID::new("p10-test-unknown-company");
    let company = sim.world.insert(CompanyEnt {
        trans: Transform::new(position.z(0.0)),
        comp: GoodsCompanyState {
            proto,
            building,
            max_workers: 1,
            progress: 0.0,
            driver: None,
            trucks: Vec::new(),
        },
        workers: Default::default(),
        sold: Default::default(),
        bought: Default::default(),
    });

    let root = Scratch(std::env::temp_dir().join(format!("egr-p10-company-{}", std::process::id())));
    std::fs::create_dir(&root.0).unwrap();
    // Neither address is an open employer, but the rebuild indexes existing buildings.
    for (name, site) in [
        ("non-employer", building),
        ("missing-building", BuildingID::default()),
    ] {
        sim.world.companies[company].comp.building = site;
        let slot = SlotId::new(name).unwrap();
        sim.save_to_slot(&root.0, &slot, SnapshotRevision::new(1))
            .unwrap();
        let error = Simulation::load_from_slot(&root.0, &slot)
            .err()
            .expect("unknown company prototype loaded");
        assert!(
            matches!(&error, SaveLoadError::Corrupt { reason, .. }
                if reason == &format!("missing prototype {proto:?}")),
            "{name}: {error}"
        );
    }
}

#[test]
fn command_variant_discriminants_pinned() {
    use crate::economy::cargo::{DepotRestock, Endpoint, FreightTerminalPolicy, WarehousePolicy};
    use crate::map::building_parking::{GarageKind, LotFrame, SurfaceLotDraft};
    use crate::map::road_edit::RoadUpgrade;
    use crate::map::{
        BuildingKind, CurbAnchor, Density, JunctionRules, LandTileId, LanePatternBuilder,
        LightPolicy, LotLayout, MapProject, PathEndpoint, RoadSide, TerraformKind, TurnPolicy,
        WaterEdit, Zone,
    };
    use crate::map_dynamic::transit::{RailPlatformSpec, RailSchedule};
    use crate::multiplayer::chat::{Message, MessageKind};
    use crate::souls::demolition::DemolitionQuote;
    use crate::souls::service_dispatch::FireApronQuote;
    use crate::world_command::WorldCommand::*;
    use crate::{SimulationOptions, SoulID};
    use geom::{Color, Polygon};
    use prototypes::{BuildingGen, GameInstant, GameTime, Money};

    let t = Tick(0);
    let pos = Vec3::ZERO;
    let ground = MapProject::ground(pos);
    let area = OBB::new(Vec2::ZERO, Vec2::X, 32.0, 32.0);
    let building = key(1);
    let road = key(1);
    let lane = key(1);
    let line = key(1);
    let stop = key(1);
    let inter = key(1);
    let id = DistrictID(1);
    let endpoint = Endpoint {
        soul: SoulID::GoodsCompany(key(1)),
        building,
    };
    let entrance = CurbAnchor {
        road,
        side: RoadSide::Right,
        station_cm: 0,
        expected: Bincode::decode(&[0]).unwrap(),
    };
    let walk = PathEndpoint::Ground {
        point_cm: [0; 2],
        expected: 0,
    };
    let cases = [
        Init(Box::new(SimulationOptions::LEGACY)),
        MapRemoveIntersection(inter),
        MapRemoveRoad(road),
        MapRemoveBuilding(building),
        MapBuildHouse(key(1)),
        Terraform {
            kind: TerraformKind::Level,
            center: Vec2::ZERO,
            radius: 5.0,
            amount: 1.0,
            level: 2.0,
            slope: None,
        },
        SendMessage {
            message: Message {
                name: "fixture".into(),
                text: "hello".into(),
                sent_at: GameInstant(t),
                color: Color::WHITE,
                kind: MessageKind::Info,
            },
        },
        SpawnRandomCars { n_cars: 0 },
        AddTrain {
            dist: 0.0,
            n_wagons: 1,
            lane,
        },
        SpawnTrain {
            wagons: vec![],
            lane,
            dist: 0.0,
        },
        MapMakeConnection {
            from: ground,
            to: ground,
            inter: None,
            pat: LanePatternBuilder::default().build(),
        },
        MapMakeMultipleConnections(vec![], vec![]),
        MapUpdateIntersectionPolicy {
            inter,
            turn: TurnPolicy::default(),
            light: LightPolicy::Auto,
        },
        MapBuildSpecialBuilding {
            pos: area,
            kind: BuildingKind::TrainStation,
            gen: BuildingGen::House,
            zone: None,
            connected_road: None,
        },
        MapLoadParis,
        MapLoadTestField {
            pos: Vec2::ZERO,
            size: 1,
            spacing: 1.0,
        },
        UpdateZone {
            building,
            zone: Zone::new(Polygon(area.corners.to_vec()), Vec2::X),
        },
        SetGameTime(GameTime::new(t)),
        ZonePaint {
            area,
            kind: Some(ZoneKind::Residential),
            density: Density::Low,
        },
        SetTaxRate {
            zone: ZoneKind::Residential,
            rate_permille: 0,
        },
        TransitAddStop { pos, dir: Vec2::X },
        TransitRemoveStop { stop },
        TransitCreateLine { stops: vec![stop] },
        TransitEditLine {
            line,
            stops: vec![stop],
        },
        TransitRemoveLine { line },
        TransitSetVehicles { line, n: 1 },
        TransitSetFare {
            line,
            fare: Money::ZERO,
        },
        SetWarehousePolicy {
            building,
            policy: WarehousePolicy::ReserveLocally,
        },
        SetLotLayout(LotLayout::default()),
        EditWater(WaterEdit::SetSeaLevel { level_dm: None }),
        BuyTile {
            tile: LandTileId { x: 0, y: 0 },
        },
        MapUpgradeRoad {
            road,
            expected: entrance.expected,
            change: RoadUpgrade::ReverseOneWay,
            quote: Bincode::decode(&[0]).unwrap(),
        },
        MapSetJunctionRules {
            junction: inter,
            expected: Bincode::decode(&[0]).unwrap(),
            rules: JunctionRules::default(),
            quote: Bincode::decode(&[0]).unwrap(),
        },
        SetFreightTerminalPolicy {
            terminal: endpoint,
            expected_policy_revision: 0,
            policy: FreightTerminalPolicy::default(),
        },
        SetWarehouseRestock {
            depot: endpoint,
            expected_revision: 0,
            limits: DepotRestock { low: 0, high: 1 },
        },
        MapStartDemolition {
            site: building,
            quote: DemolitionQuote {
                policy: 0,
                signature: 0,
                minutes: 0,
                price: Money::ZERO,
            },
        },
        MapRetrofitFireApron {
            site: building,
            quote: FireApronQuote {
                signature: 0,
                curb_spaces: 0,
                price: Money::ZERO,
            },
        },
        MapMakeWalkingPath {
            from: walk,
            to: walk,
            control: None,
        },
        MapPlaceParkingGarage {
            kind: GarageKind::MultiStorey,
            entrance,
        },
        SetBuildingParkingOpen {
            building,
            open: true,
        },
        MapPlaceParkingLot {
            draft: SurfaceLotDraft {
                frame: LotFrame::Ground {
                    front_block: [0; 2],
                    facing: 0,
                },
                width_blocks: 1,
                mouths: [None; 2],
                foot_gate: None,
            },
            quote: 0,
        },
        TransitAddRailPlatform {
            platform: RailPlatformSpec {
                station: building,
                lane,
                offset: 0.0,
                length: 1.0,
            },
        },
        TransitCreateRailLine {
            calls: vec![stop],
            consist: vec![],
            schedule: RailSchedule::default(),
        },
        TransitSetRailSchedule {
            line,
            expected_pattern: 0,
            schedule: RailSchedule::default(),
        },
        MapForceParkingLot {
            draft: SurfaceLotDraft {
                frame: LotFrame::Ground {
                    front_block: [0; 2],
                    facing: 0,
                },
                width_blocks: 1,
                mouths: [None; 2],
                foot_gate: None,
            },
            quote: 0,
        },
        MapConvertRoundabout {
            inter,
            turn: TurnPolicy::default(),
            light: LightPolicy::Auto,
            force: false,
            quote: None,
        },
        ConstructionCheckpoint { reset: false },
        UndoConstruction,
        RedoConstruction,
        MoveBuilding {
            building,
            destination: crate::world_command::BuildingMove::Site {
                center: Vec2::ZERO,
                facing: Vec2::X,
                frontage: None,
            },
        },
        RemoveProp {
            building,
            model: "model".into(),
            name: "prop".into(),
        },
        RestoreProps { building },
        TransitAddTramStop {
            pos,
            dir: Vec3::new(1.0, 0.0, 0.0),
        },
        MapRetrofitServiceAccess {
            site: building,
            anchor: entrance,
            quote: 0,
        },
        DistrictCreate {
            name: "Riverside".into(),
            color: 2,
        },
        DistrictPaint {
            area,
            district: Some(id),
        },
        DistrictSetPolicy {
            id,
            policy: Policy::default(),
        },
        DistrictEdit {
            id,
            name: "West Bank".into(),
            color: 3,
        },
        DistrictRemove { id },
    ];
    for (tag, command) in cases.into_iter().enumerate() {
        let bytes = Bincode::encode(&command).unwrap();
        assert_eq!(
            Bincode::decode_prefix::<u32>(&bytes).unwrap(),
            tag as u32,
            "{}",
            command.kind()
        );
    }
}

#[test]
fn p10_accepts_district_variants_in_command_frames() {
    let ordinary = WorldCommand::MapLoadParis;
    let frame = Bincode::encode(&WorldCommands::from(vec![ordinary.clone()])).unwrap();
    let decoded: WorldCommands = Bincode::decode(&frame).unwrap();
    assert!(matches!(
        decoded.commands.as_slice(),
        [WorldCommand::MapLoadParis]
    ));

    for command in district_commands() {
        let variant = command.kind();
        let frame = WorldCommands::from(vec![ordinary.clone(), command, ordinary.clone()]);
        let bytes = Bincode::encode(&frame).unwrap();
        let decoded: WorldCommands =
            Bincode::decode(&bytes).unwrap_or_else(|error| panic!("{variant}: {error}"));
        assert_eq!(decoded.commands.len(), 3, "{variant}");
        assert_eq!(decoded.commands[1].kind(), variant);
        assert_eq!(Bincode::encode(&decoded).unwrap(), bytes);
    }
}

#[test]
fn p10_accepts_district_variants_in_versioned_replays() {
    init_test_simulation();
    let registry = prototypes::prototypes().fingerprint();
    let revision = SnapshotRevision::new(1);
    let envelope = |version: &str, command: &WorldCommand| {
        let command = String::from_utf8(JSON::encode(command).unwrap()).unwrap();
        format!(
            r#"{{"version":"{version}","registry":{registry},"revision":1,"enabled":true,"commands":[[1,{command}]],"last_tick_recorded":1}}"#
        )
    };
    let current = crate::utils::replay::replay_version();
    let ordinary = envelope(&current, &WorldCommand::MapLoadParis);
    assert!(ReplayJson::decode_sidecar(ordinary.as_bytes(), Some(revision)).is_ok());
    assert!(ReplayJson::decode_snapshot(ordinary.as_bytes()).is_ok());

    for command in district_commands() {
        let bytes = envelope(&current, &command);
        let replay = ReplayJson::decode_sidecar(bytes.as_bytes(), Some(revision))
            .unwrap_or_else(|error| panic!("{}: {error}", command.kind()));
        assert!(!replay.obsolete_recording_discarded());
        assert_eq!(replay.command_count(), 1);
        let replay = ReplayJson::decode_snapshot(bytes.as_bytes())
            .unwrap_or_else(|error| panic!("{}: {error}", command.kind()));
        assert!(!replay.obsolete_recording_discarded());
        assert_eq!(replay.command_count(), 1);
    }
}

#[test]
fn p10_rejects_stale_protocol_even_for_ordinary_commands() {
    init_test_simulation();
    let registry = prototypes::prototypes().fingerprint();
    let command = String::from_utf8(JSON::encode(&WorldCommand::MapLoadParis).unwrap()).unwrap();
    let bytes = format!(
        r#"{{"version":"{}+commands.9","registry":{registry},"revision":1,"enabled":true,"commands":[[1,{command}]],"last_tick_recorded":1}}"#,
        crate::utils::replay::replay_version()
            .split_once('+')
            .unwrap()
            .0
    );
    assert!(matches!(
        ReplayJson::decode_sidecar(bytes.as_bytes(), Some(SnapshotRevision::new(1))),
        Err(crate::SaveLoadError::IncompatibleReplay { .. })
    ));
    assert!(ReplayJson::decode_snapshot(bytes.as_bytes()).is_err());
}

#[test]
fn p10_allows_export_of_district_variants() {
    use crate::utils::replay::SimulationReplayLoader;
    use crate::Replay;

    init_test_simulation();
    let revision = SnapshotRevision::new(1);
    let checkpoint = |command: &WorldCommand| {
        SimulationReplayLoader::checkpoint_playback(
            Tick(1),
            revision,
            0,
            [(0, false, std::slice::from_ref(command))],
        )
    };
    let ordinary = WorldCommand::MapLoadParis;
    assert!(checkpoint(&ordinary).is_ok());

    for command in district_commands() {
        let variant = command.kind();
        let mut replay = Replay::default();
        replay.push(Tick(1), ordinary.clone());
        replay.push(Tick(1), command.clone());
        let playback = SimulationReplayLoader::new(replay.clone(), Tick(1), 0);

        for replay in [&replay, &playback.replay] {
            let mut embedded = Vec::new();
            let mut sidecar = Vec::new();
            for result in [
                ReplayJson::encode(replay).map(|_| ()),
                ReplayJson::encode_writer(replay, &mut embedded),
                ReplayJson::write_sidecar(replay, revision, &mut sidecar),
            ] {
                result.unwrap_or_else(|error| panic!("{variant}: {error}"));
            }
            assert!(!embedded.is_empty(), "{variant}");
            assert!(!sidecar.is_empty(), "{variant}");
        }
        assert!(checkpoint(&command).is_ok(), "{variant}");
    }
}

fn refused_policy() -> WorldCommand {
    WorldCommand::DistrictSetPolicy {
        id: DistrictID(0),
        policy: Policy {
            street_parking: ParkingRule::Forbid,
            ..Policy::default()
        },
    }
}

#[test]
fn district_refusals_match_on_live_frames_and_replay_import() {
    init_test_simulation();
    let mut city = Simulation::new(false);
    let version = crate::utils::replay::replay_version();
    let registry = prototypes::prototypes().fingerprint();
    for (command, reason) in [
        (
            refused_policy(),
            crate::world_command::Rejection::PolicyNotActive,
        ),
        (
            WorldCommand::DistrictCreate {
                name: "Bad\nname".into(),
                color: 2,
            },
            crate::world_command::Rejection::BadDistrictName,
        ),
        (
            WorldCommand::DistrictPaint {
                area: OBB::new(Vec2::splat(48.0), Vec2::X, 800.0, 32.0),
                district: None,
            },
            crate::world_command::Rejection::InvalidZone,
        ),
    ] {
        let before = city.hashes();
        command.apply(&mut city);
        assert_eq!(
            city.read::<crate::world_command::CommandOutcomes>()
                .rejections_for(0),
            &[(command.kind(), reason)]
        );
        assert_eq!(city.hashes(), before);
        let frame = Bincode::encode(&WorldCommands::from(vec![command.clone()])).unwrap();
        assert!(
            Bincode::decode::<WorldCommands>(&frame).is_err(),
            "{reason:?}"
        );
        let command = String::from_utf8(JSON::encode(&command).unwrap()).unwrap();
        let envelope = format!(
            r#"{{"version":"{version}","registry":{registry},"revision":1,"enabled":true,"commands":[[1,{command}]],"last_tick_recorded":1}}"#
        );
        assert!(
            ReplayJson::decode_sidecar(envelope.as_bytes(), Some(SnapshotRevision::new(1)))
                .is_err()
        );
        assert!(ReplayJson::decode_snapshot(envelope.as_bytes()).is_err());
    }
}

#[test]
fn district_refusals_leave_streaming_exports_empty() {
    use crate::utils::replay::SimulationReplayLoader;
    init_test_simulation();
    let mut replay = crate::Replay::default();
    replay.push(Tick(1), refused_policy());
    let playback = SimulationReplayLoader::new(replay.clone(), Tick(1), 0);
    let revision = SnapshotRevision::new(1);
    for replay in [&replay, &playback.replay] {
        let mut embedded = Vec::new();
        let mut sidecar = Vec::new();
        for result in [
            ReplayJson::encode(replay).map(|_| ()),
            ReplayJson::encode_writer(replay, &mut embedded),
            ReplayJson::write_sidecar(replay, revision, &mut sidecar),
        ] {
            let error = result.unwrap_err();
            assert_eq!(error.kind(), std::io::ErrorKind::InvalidData);
            assert!(error.to_string().contains("PolicyNotActive"), "{error}");
        }
        assert!(embedded.is_empty());
        assert!(sidecar.is_empty());
    }
    assert!(SimulationReplayLoader::checkpoint_playback(
        Tick(1),
        revision,
        0,
        [(0, false, [refused_policy()].as_slice())],
    )
    .is_err());
}

#[test]
fn p10_saves_slot_with_district_commands_in_its_replay() {
    use common::saveload::SlotId;
    use std::fs;

    struct Scratch(std::path::PathBuf);
    impl Drop for Scratch {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    init_test_simulation();
    let mut city = Simulation::new_game_with_replay(&NewGameOptions {
        preset: MapPreset::Flat,
        terrain_chunks: NewGameOptions::MIN_TERRAIN_CHUNKS,
        ..NewGameOptions::default()
    })
    .unwrap();
    let root = Scratch(
        std::path::Path::new(".sefke/tmp").join(format!("egr-p10-export-{}", std::process::id())),
    );
    fs::create_dir_all(&root.0).unwrap();
    let slot = SlotId::new("p10-export").unwrap();
    assert!(matches!(
        city.save_to_slot(&root.0, &slot, SnapshotRevision::new(1)),
        Ok(crate::SavePhase::Complete)
    ));
    assert_eq!(
        Simulation::load_from_slot(&root.0, &slot).unwrap().hashes(),
        city.hashes()
    );
    assert!(Simulation::load_replay_from_slot(&root.0, &slot).is_ok());

    let before = city.read::<crate::Replay>().command_count();
    let commands = district_commands();
    city.apply_commands(&commands);
    assert_eq!(
        city.read::<Districts>().defs[&DistrictID(0)].state,
        DistrictState::Removing
    );
    assert!(matches!(
        city.save_to_slot(&root.0, &slot, SnapshotRevision::new(2)),
        Ok(crate::SavePhase::Complete)
    ));
    let reopened = Simulation::load_from_slot(&root.0, &slot).unwrap();
    assert_eq!(reopened.hashes(), city.hashes());
    let replay = Simulation::load_replay_from_slot(&root.0, &slot).unwrap();
    assert!(!replay.obsolete_recording_discarded());
    let count = replay.command_count();
    assert_eq!(count, before + commands.len());
    let last = replay
        .commands(count - 1..count)
        .next()
        .expect("last command");
    assert!(matches!(last, WorldCommand::DistrictRemove { .. }));
    let (mut playback, mut loader) = Simulation::from_replay(replay);
    assert!(loader.advance_tick(&mut playback, &mut Simulation::schedule()));
    assert_eq!(playback.hashes(), city.hashes());

    // Even a manually corrupted recording must not replace a good slot.
    let paths = common::saveload::slot_paths(&root.0, &slot).unwrap();
    let members = [&paths.zip, &paths.replay, &paths.meta];
    let saved = members.map(|path| fs::read(path).unwrap());
    city.write::<crate::Replay>()
        .push(Tick(city.get_tick()), refused_policy());
    assert!(matches!(
        city.save_to_slot(&root.0, &slot, SnapshotRevision::new(3)),
        Err(crate::SaveLoadError::Encode(source))
            if source.kind() == std::io::ErrorKind::InvalidData
                && source.to_string().contains("PolicyNotActive")
    ));
    assert_eq!(members.map(|path| fs::read(path).unwrap()), saved);
    assert_eq!(
        Simulation::load_from_slot(&root.0, &slot).unwrap().hashes(),
        reopened.hashes()
    );
    assert!(Simulation::load_replay_from_slot(&root.0, &slot).is_ok());
}

fn district_commands() -> [WorldCommand; 5] {
    let id = DistrictID(0);
    [
        WorldCommand::DistrictCreate {
            name: "Riverside".into(),
            color: 2,
        },
        WorldCommand::DistrictPaint {
            area: OBB::new(Vec2::splat(48.0), Vec2::X, 32.0, 32.0),
            district: Some(id),
        },
        WorldCommand::DistrictSetPolicy {
            id,
            policy: Policy::default(),
        },
        WorldCommand::DistrictEdit {
            id,
            name: "West Bank".into(),
            color: 3,
        },
        WorldCommand::DistrictRemove { id },
    ]
}

#[test]
fn district_shapes_reject_bad_inputs_and_accept_valid_edits() {
    use crate::economy::Government;
    use crate::world_command::{Rejection, WorldCommand::*};

    init_test_simulation();
    let mut sim = Simulation::new_game_with_replay(&NewGameOptions {
        preset: MapPreset::Flat,
        terrain_chunks: NewGameOptions::MIN_TERRAIN_CHUNKS,
        ..NewGameOptions::default()
    })
    .unwrap();
    let id = DistrictID(0);
    let cases = [
        (
            DistrictCreate {
                name: "too\nlong".into(),
                color: 0,
            },
            Rejection::BadDistrictName,
        ),
        (
            DistrictEdit {
                id,
                name: "x".repeat(33),
                color: 0,
            },
            Rejection::BadDistrictName,
        ),
        (
            DistrictCreate {
                name: "Riverside".into(),
                color: PALETTE_LEN,
            },
            Rejection::BadDistrictColor,
        ),
        (
            DistrictSetPolicy {
                id,
                policy: Policy {
                    tax_delta_permille: [i16::MIN, 0, 0, 0],
                    ..Policy::default()
                },
            },
            Rejection::DistrictPolicyOutOfRange,
        ),
        (
            DistrictSetPolicy {
                id,
                policy: Policy {
                    street_parking: ParkingRule::Forbid,
                    ..Policy::default()
                },
            },
            Rejection::PolicyNotActive,
        ),
        (
            DistrictPaint {
                area: OBB::new(Vec2::ZERO, vec2(f32::NAN, 1.0), 20.0, 20.0),
                district: None,
            },
            Rejection::InvalidZone,
        ),
        (
            DistrictPaint {
                area: OBB::new(Vec2::ZERO, vec2(0.6, 0.8), 20.0, 20.0),
                district: None,
            },
            Rejection::InvalidZone,
        ),
    ];
    let money = sim.read::<Government>().money;
    let before = sim.hashes();
    for (command, reason) in cases {
        assert!(!command.is_instant());
        assert_eq!(command.preview(&sim).err(), Some(reason));
        sim.apply_commands([&command]);
    }
    assert_eq!(sim.read::<Government>().money, money);
    assert_eq!(sim.hashes(), before);

    // Valid shapes preview cleanly instead of staying inert.
    for command in [
        DistrictCreate {
            name: "Riverside".into(),
            color: 0,
        },
        DistrictPaint {
            area: OBB::new(Vec2::ZERO, Vec2::X, 20.0, 20.0),
            district: None,
        },
    ] {
        assert!(command.preview(&sim).is_ok(), "{}", command.kind());
    }
}

#[test]
fn district_commands_apply_end_to_end() {
    use crate::world_command::WorldCommand::*;

    init_test_simulation();
    let mut sim = Simulation::new_game_with_replay(&NewGameOptions {
        preset: MapPreset::Flat,
        terrain_chunks: NewGameOptions::MIN_TERRAIN_CHUNKS,
        ..NewGameOptions::default()
    })
    .unwrap();
    let before = sim.hashes();
    sim.apply_commands([&DistrictCreate {
        name: "Riverside".into(),
        color: 2,
    }]);
    assert_ne!(sim.hashes(), before, "create changed nothing");
    let id = *sim
        .read::<Districts>()
        .defs
        .keys()
        .next()
        .expect("created district");
    assert_eq!(sim.read::<Districts>().defs[&id].name, "Riverside");

    let area = OBB::new(Vec2::splat(48.0), Vec2::X, 32.0, 32.0);
    sim.apply_commands([&DistrictPaint {
        area,
        district: Some(id),
    }]);
    assert_eq!(sim.read::<Districts>().at(area.center()), Some(id));

    let policy = Policy {
        tax_delta_permille: [10, 0, 0, 0],
        ..Policy::default()
    };
    sim.apply_commands([&DistrictSetPolicy { id, policy }]);
    assert_eq!(sim.read::<Districts>().policy_at(area.center()), policy);

    sim.apply_commands([&DistrictEdit {
        id,
        name: "West Bank".into(),
        color: 3,
    }]);
    let district = sim.read::<Districts>().defs[&id].clone();
    assert_eq!(district.name, "West Bank");
    assert_eq!(district.color, 3);

    sim.apply_commands([&DistrictRemove { id }]);
    assert_eq!(
        sim.read::<Districts>().defs[&id].state,
        DistrictState::Removing
    );
}

#[test]
fn p10_rejects_cohort_expiry_after_events() {
    let sim = cohort_checkpoint();
    for waiting in [false, true] {
        let mut demo = expiring_cohort(waiting, 1);
        validate_checkpoint(&sim, &demo).unwrap();
        for stage in [SliceStage::Visits, SliceStage::Flush] {
            demo.stage = stage;
            let error =
                validate_checkpoint(&sim, &demo).expect_err("due expiry survived the Events stage");
            assert!(
                error.contains("expiry is past its processing stage"),
                "{error}"
            );
            let mut future = expiring_cohort(waiting, 2);
            future.stage = stage;
            validate_checkpoint(&sim, &future).unwrap();
        }
    }
}

#[test]
fn p10_rejects_cohort_expiry_beyond_the_date_horizon() {
    let sim = cohort_checkpoint();
    for waiting in [false, true] {
        let error = validate_checkpoint(&sim, &expiring_cohort(waiting, u64::MAX))
            .expect_err("expiry beyond the date horizon");
        assert!(error.contains("invalid cohort expiry date"), "{error}");
    }
}

#[test]
fn p10_rejects_waiting_cohort_with_unavailable_education() {
    let sim = cohort_checkpoint();
    let mut demo = expiring_cohort(true, 2);
    for edu in [EduLevel::None, EduLevel::Primary, EduLevel::Secondary] {
        demo.cohorts.get_mut(&CohortId(0)).unwrap().edu = edu;
        validate_checkpoint(&sim, &demo).unwrap();
    }
    demo.cohorts.get_mut(&CohortId(0)).unwrap().edu = EduLevel::Tertiary;
    let error = validate_checkpoint(&sim, &demo).expect_err("unavailable tertiary education");
    assert!(error.contains("unavailable education"), "{error}");
}

#[test]
fn p10_rejects_graduation_off_the_birthday_slice() {
    let sim = cohort_checkpoint();
    let mut demo = expiring_cohort(false, 2);
    validate_checkpoint(&sim, &demo).unwrap();
    let cohort = CohortId(0);
    let record = demo.cohorts.get_mut(&cohort).unwrap();
    let (due_slice, id) = record.come_of_age.unwrap();
    let late = (due_slice + SLICES_PER_DAY - 1, id);
    demo.due.remove(&(due_slice, id));
    demo.due.insert(late, LifeEvent::ComeOfAge(cohort));
    record.come_of_age = Some(late);
    let error = validate_checkpoint(&sim, &demo).expect_err("graduation late on the birthday");
    assert!(error.contains("invalid ComeOfAge event"), "{error}");
}

#[test]
fn p10_rejects_retirement_off_the_birthday_slice() {
    let mut ctx = crate::tests::TestCtx::new();
    ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(440.0, 100.0, 0.0)]);
    let home = ctx.build_house_near(vec2(250.0, 130.0));
    let human = crate::souls::human::spawn_human(&mut ctx.g, home).unwrap();
    let demo = |born_life_day, due_slice| {
        let key = (due_slice, EventId(0));
        Demography {
            lives: BTreeMap::from([(
                human,
                Life {
                    born_life_day,
                    retire_event: Some(key),
                    ..sample_life()
                },
            )]),
            due: BTreeMap::from([(key, LifeEvent::Retire(human))]),
            next_event: 1,
            ..Demography::default()
        }
    };
    validate_checkpoint(&ctx.g, &demo(-195, 0)).unwrap();
    validate_checkpoint(&ctx.g, &demo(-90, 105 * SLICES_PER_DAY)).unwrap();
    for (fixture, born, due) in [("age 30 retirement", -90, 0), ("one slice late", -195, 1)] {
        let error = validate_checkpoint(&ctx.g, &demo(born, due)).expect_err(fixture);
        assert!(error.contains("invalid retirement event date"), "{error}");
    }
}

fn cohort_checkpoint() -> Simulation {
    init_test_simulation();
    let sim = Simulation::new(false);
    sim.write::<prototypes::GameTime>().tick = Tick(crate::INITIAL_TICK + TICKS_PER_SLICE);
    sim
}

fn expiring_cohort(waiting: bool, expires_slice: u64) -> Demography {
    let cohort = CohortId(0);
    let origin = key(1);
    let last_pos = Vec2::ZERO;
    let since_slice = 0;
    let (stage, born_life_day, come_of_age) = if waiting {
        (
            CohortStage::Waiting {
                since_slice,
                expires_slice,
                origin,
                last_pos,
                orphan: true,
            },
            -54,
            None,
        )
    } else {
        (
            CohortStage::Ward {
                since_slice,
                expires_slice,
                origin,
                last_pos,
            },
            0,
            Some((54 * SLICES_PER_DAY, EventId(0))),
        )
    };
    Demography {
        cohorts: BTreeMap::from([(
            cohort,
            Cohort {
                stage,
                born_life_day,
                come_of_age,
                ..sample_cohort(HumanID::default())
            },
        )]),
        due: come_of_age
            .into_iter()
            .map(|key| (key, LifeEvent::ComeOfAge(cohort)))
            .collect(),
        next_event: 1,
        next_cohort: 1,
        slice: 1,
        ..Demography::default()
    }
}

fn validate_checkpoint(sim: &Simulation, demo: &Demography) -> Result<(), String> {
    let bytes = Bincode::encode(demo).unwrap();
    *sim.write::<Demography>() = WireReader::decode(&bytes).unwrap();
    validate_households(sim)
}

#[test]
fn validate_households_rejects_each_negative_fixture() {
    fn rejects(sim: &Simulation, fixture: &str, reason: &str) {
        let error = validate_households(sim).expect_err(fixture);
        assert!(error.contains(reason), "{fixture}: {error}");
    }

    let mut ctx = crate::tests::TestCtx::new();
    ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(440.0, 100.0, 0.0)]);
    let home = ctx.build_house_near(vec2(250.0, 130.0));
    ctx.g.write::<Demography>().start_at(0);
    let parent = crate::souls::human::spawn_human(&mut ctx.g, home).unwrap();
    let sim = &ctx.g;
    let cohort = CohortId(0);
    let come_of_age = (54 * SLICES_PER_DAY, EventId(0));
    let fresh = || Demography {
        lives: BTreeMap::from([(
            parent,
            Life {
                cohorts: [Some(cohort), None, None],
                ..sample_life()
            },
        )]),
        cohorts: BTreeMap::from([(
            cohort,
            Cohort {
                come_of_age: Some(come_of_age),
                ..sample_cohort(parent)
            },
        )]),
        due: BTreeMap::from([(come_of_age, LifeEvent::ComeOfAge(cohort))]),
        next_event: 1,
        next_cohort: 1,
        ..Demography::default()
    };
    let ward = |last_pos| CohortStage::Ward {
        since_slice: 0,
        expires_slice: 1,
        origin: home,
        last_pos,
    };
    let waiting = CohortStage::Waiting {
        since_slice: 0,
        expires_slice: 1,
        origin: home,
        last_pos: vec2(16.0, 16.0),
        orphan: true,
    };
    *sim.write::<Demography>() = fresh();
    validate_households(sim).unwrap();
    let check_demo = |fixture, reason, edit: &dyn Fn(&mut Demography)| {
        let mut demo = fresh();
        edit(&mut demo);
        let bytes = Bincode::encode(&demo).unwrap();
        *sim.write::<Demography>() = WireReader::decode(&bytes).unwrap();
        rejects(sim, fixture, reason);
    };

    check_demo("missing life", "differ from live humans", &|demo| {
        demo.lives.clear()
    });
    check_demo("nonfinite home", "home position", &|demo| {
        demo.lives.get_mut(&parent).unwrap().home_pos.x = f32::NAN
    });
    check_demo(
        "event counter reaches assigned ID",
        "ComeOfAge event",
        &|demo| demo.next_event = 0,
    );
    check_demo(
        "cohort counter reaches assigned ID",
        "cohort counter",
        &|demo| demo.next_cohort = 0,
    );
    check_demo(
        "cohort with nonexistent parent",
        "reciprocal parent",
        &|demo| {
            demo.lives.get_mut(&parent).unwrap().cohorts = [None; 3];
            demo.cohorts.get_mut(&cohort).unwrap().stage =
                CohortStage::Dependent { parent: key(999) };
        },
    );
    check_demo("parent did not list cohort", "reciprocal parent", &|demo| {
        demo.lives.get_mut(&parent).unwrap().cohorts = [None; 3];
    });
    check_demo(
        "same dependent cohort listed twice",
        "invalid dependent cohort",
        &|demo| {
            demo.lives.get_mut(&parent).unwrap().cohorts[1] = Some(cohort);
        },
    );
    check_demo("dependent without event", "has no ComeOfAge", &|demo| {
        demo.cohorts.get_mut(&cohort).unwrap().come_of_age = None;
    });
    check_demo("wrong cohort queue key", "invalid ComeOfAge", &|demo| {
        demo.cohorts.get_mut(&cohort).unwrap().come_of_age =
            Some((come_of_age.0 + 1, come_of_age.1));
    });
    check_demo("duplicate event ID", "repeated event identifier", &|demo| {
        let retire = (0, EventId(1));
        let senior = (2, EventId(1));
        let life = demo.lives.get_mut(&parent).unwrap();
        life.born_life_day = -195;
        life.retire_event = Some(retire);
        life.senior_event = Some(senior);
        demo.due.insert(retire, LifeEvent::Retire(parent));
        demo.due.insert(senior, LifeEvent::SeniorCheck(parent));
        demo.next_event = 2;
    });
    for (fixture, stage) in [
        ("due retirement left after events", SliceStage::Visits),
        ("due retirement left before flush", SliceStage::Flush),
    ] {
        check_demo(fixture, "event is past its processing stage", &|demo| {
            let retire = (0, EventId(1));
            demo.stage = stage;
            let life = demo.lives.get_mut(&parent).unwrap();
            life.born_life_day = -195;
            life.retire_event = Some(retire);
            demo.due.insert(retire, LifeEvent::Retire(parent));
            demo.next_event = 2;
        });
    }
    let mut demo = fresh();
    let senior = (0, EventId(1));
    demo.lives.get_mut(&parent).unwrap().senior_event = Some(senior);
    demo.due.insert(senior, LifeEvent::SeniorCheck(parent));
    demo.next_event = 2;
    *sim.write::<Demography>() = demo;
    validate_households(sim).unwrap(); // Events due on the current slice can still be drained.
    for (fixture, pos) in [
        ("nonfinite last position", vec2(f32::NAN, 1.0)),
        ("off-map last position", vec2(-1.0, 1.0)),
    ] {
        check_demo(fixture, "cohort position", &|demo| {
            demo.lives.get_mut(&parent).unwrap().cohorts = [None; 3];
            demo.cohorts.get_mut(&cohort).unwrap().stage = ward(pos);
        });
    }
    check_demo("young waiting cohort", "stage for cohort age", &|demo| {
        demo.lives.get_mut(&parent).unwrap().cohorts = [None; 3];
        demo.cohorts.get_mut(&cohort).unwrap().stage = waiting.clone();
        demo.cohorts.get_mut(&cohort).unwrap().come_of_age = None;
        demo.due.clear();
    });
    check_demo("waiting cohort with event", "waiting cohort", &|demo| {
        demo.lives.get_mut(&parent).unwrap().cohorts = [None; 3];
        let record = demo.cohorts.get_mut(&cohort).unwrap();
        record.born_life_day = -54;
        record.stage = waiting.clone();
    });
    check_demo(
        "slice beyond target plus one",
        "demography clock",
        &|demo| demo.slice = 2,
    );
    check_demo("cursor in wrong stage", "continuation", &|demo| {
        demo.cursor = Some(Member::Human(parent))
    });
    check_demo("cursor in wrong bucket", "continuation", &|demo| {
        demo.stage = SliceStage::Visits;
        demo.cursor = (1..)
            .map(|i| Member::Human(key(i)))
            .find(|member| member.bucket() != 0);
    });
    check_demo(
        "placement cursor past the next ID",
        "continuation",
        &|demo| {
            demo.placement_cursor = Some(CohortId(u64::MAX));
        },
    );
    check_demo("retiring without flag", "retirement", &|demo| {
        demo.retiring.insert(parent, 0);
    });
    check_demo("birth date overflow", "birth date", &|demo| {
        demo.cohorts.get_mut(&cohort).unwrap().born_life_day = i64::MIN;
    });

    let mut demo = fresh();
    demo.stage = SliceStage::Visits;
    demo.cursor = (1..)
        .map(|i| Member::Human(key(i)))
        .find(|member| *member != Member::Human(parent) && member.bucket() == 0);
    *sim.write::<Demography>() = demo;
    validate_households(sim).unwrap(); // An earlier member can disappear after being visited.
    *sim.write::<Demography>() = fresh();

    let id = DistrictID(0);
    let fresh_districts = || Districts {
        next_id: 1,
        defs: BTreeMap::from([(id, sample_district())]),
        cells: BTreeMap::from([((0, 0), id)]),
        ..Districts::default()
    };
    let check_district = |fixture, reason, edit: &dyn Fn(&mut Districts)| {
        let mut districts = fresh_districts();
        edit(&mut districts);
        let bytes = Bincode::encode(&districts).unwrap();
        *sim.write::<Districts>() = WireReader::decode(&bytes).unwrap();
        rejects(sim, fixture, reason);
    };
    *sim.write::<Districts>() = fresh_districts();
    validate_households(sim).unwrap();
    check_district("orphan receipts", "invalid tax receipt", &|d| {
        d.receipts
            .insert(DistrictID(99), prototypes::Money::new_bucks(1));
    });
    check_district("negative receipts", "invalid tax receipt", &|d| {
        d.receipts.insert(id, prototypes::Money::new_inner(-1));
    });
    check_district("off-map cell", "off the map", &|districts| {
        districts.cells.insert((-1, 0), id);
    });
    check_district(
        "orphaned cell reference",
        "missing district",
        &|districts| districts.defs.clear(),
    );
    check_district("palette overflow", "BadDistrictColor", &|districts| {
        districts.defs.get_mut(&id).unwrap().color = 16
    });
    check_district("delta overflow", "DistrictPolicyOutOfRange", &|districts| {
        districts
            .defs
            .get_mut(&id)
            .unwrap()
            .policy
            .tax_delta_permille[0] = -291;
    });
    check_district("inactive Forbid rule", "PolicyNotActive", &|districts| {
        districts.defs.get_mut(&id).unwrap().policy.street_parking = ParkingRule::Forbid;
    });
    check_district(
        "district ID exhaustion",
        "district ID counter",
        &|districts| districts.next_id = 0,
    );
    *sim.write::<Districts>() = Districts::default();

    let tiled = Simulation::new_game(&NewGameOptions {
        preset: MapPreset::Flat,
        terrain_chunks: NewGameOptions::MIN_TERRAIN_CHUNKS,
        land_mode: LandMode::Tiled,
        ..NewGameOptions::default()
    })
    .unwrap();
    assert!(!tiled
        .map()
        .land_ownership()
        .owns(crate::map::LandTileId { x: 0, y: 0 }));
    let mut districts = fresh_districts();
    districts.cells = BTreeMap::from([((1, 1), id)]);
    *tiled.write::<Districts>() = districts;
    rejects(&tiled, "unowned cell", "no land authority");

    sim.write::<Goals>().done.insert(u16::MAX);
    rejects(sim, "unknown goal", "goal id");
    sim.write::<Goals>().done.clear();
    sim.write::<Goals>().last_sample_day = Some(1);
    rejects(sim, "future goal sample", "sample date");
    sim.write::<Goals>().last_sample_day = None;

    sim.write::<JobTiers>().assign.insert(
        parent,
        JobAssign {
            company: key(1),
            tier: JobTier::Basic,
        },
    );
    rejects(sim, "assign without roster", "without a matching roster");
    sim.write::<JobTiers>().assign.clear();
    sim.write::<JobTiers>().matched.insert(
        parent,
        JobAssign {
            company: key(1),
            tier: JobTier::Basic,
        },
    );
    rejects(sim, "outstanding match", "unsettled job matches");
    sim.write::<JobTiers>().matched.clear();

    sim.write::<IncomeSnapshot>().published_hour = Some(1);
    rejects(sim, "future income publication", "publication time");
    sim.write::<IncomeSnapshot>().published_hour = Some(0);
    sim.write::<IncomeSnapshot>()
        .by_building
        .insert(key(1000), HomeEconomics::default());
    rejects(
        sim,
        "income for missing building",
        "residential income record",
    );
    sim.write::<IncomeSnapshot>().by_building.clear();
    sim.write::<IncomeSnapshot>().by_building.insert(
        home,
        HomeEconomics {
            burden: Some(MAX_BURDEN + 1),
            ..Default::default()
        },
    );
    rejects(sim, "home burden above cap", "residential income record");
    sim.write::<IncomeSnapshot>().by_building.clear();
    sim.write::<IncomeSnapshot>().median_burden = Some(MAX_BURDEN + 1);
    rejects(sim, "median burden above cap", "median burden");
}

fn reopen_slot(sim: &Simulation) -> Simulation {
    let bytes = sim
        .encode_slot(SnapshotRevision::new(1))
        .unwrap()
        .into_snapshot_bytes();
    Simulation::load_compressed_snapshot(&bytes, usize::MAX).unwrap()
}

#[test]
fn new_games_run_the_life_course_and_the_tiered_matcher() {
    init_test_simulation();
    let sim = Simulation::new_game(&NewGameOptions {
        preset: MapPreset::Flat,
        terrain_chunks: NewGameOptions::MIN_TERRAIN_CHUNKS,
        ..NewGameOptions::default()
    })
    .unwrap();
    assert!(sim.read::<Demography>().is_active());
    let tiers = sim.read::<JobTiers>();
    assert!(tiers.indexed && tiers.is_tiered_checkpoint());
    drop(tiers);
    validate_households(&sim).unwrap();

    let mut ctx = crate::tests::TestCtx::new();
    ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(440.0, 100.0, 0.0)]);
    let home = ctx.build_house_near(vec2(250.0, 130.0));
    let resident = crate::souls::human::spawn_human(&mut ctx.g, home).unwrap();
    assert!(ctx.g.read::<Demography>().lives.contains_key(&resident));
    validate_households(&ctx.g).unwrap();
}

#[test]
fn an_indexed_city_without_assignments_reloads_tiered() {
    init_test_simulation();
    let mut sim = Simulation::new_authored_flat(1, 0).unwrap();
    assert!(sim.read::<JobTiers>().assign.is_empty());
    let mut resumed = reopen_slot(&sim);
    assert!(resumed.read::<JobTiers>().indexed, "reloaded untiered");
    assert_eq!(resumed.hashes(), sim.hashes());
    let (mut schedule, mut resumed_schedule) = (Simulation::schedule(), Simulation::schedule());
    for _ in 0..TICKS_PER_DAY / 4 {
        sim.tick(&mut schedule, []);
        resumed.tick(&mut resumed_schedule, []);
    }
    assert!(resumed.read::<JobTiers>().indexed);
    assert_eq!(resumed.hashes(), sim.hashes());
}

#[test]
fn the_v0_15_line_loads_as_a_legacy_city_and_older_unknown_versions_are_refused() {
    init_test_simulation();
    // Keep the household resources until the test exercises the legacy guard.
    let released = |version: &str, protocol: &str| {
        let bytes = Bincode::encode(&Simulation::new(false)).unwrap();
        let mut snapshot: SimulationDeser = Bincode::decode(&bytes).unwrap();
        snapshot._header.version = version.to_owned();
        for name in ["passenger_tram", "mode_costs", "removed_props"]
            .into_iter()
            .chain(crate::NEW_SERVICE_RESOURCES)
        {
            snapshot.res.remove(name).unwrap();
        }
        snapshot.res.insert(
            "prototype_registry".to_owned(),
            Bincode::encode(&crate::SnapshotSchema::PreTram.registry().unwrap()).unwrap(),
        );
        let mut replay = crate::Replay::default();
        replay.version = format!("{version}+{protocol}");
        snapshot
            .res
            .insert("replay".to_owned(), JSON::encode(&replay).unwrap());
        snapshot
    };
    for version in ["0.15.0", "0.15.1"] {
        let error = released(version, "commands.9")
            .into_sim()
            .err()
            .expect("household resources")
            .to_string();
        assert!(error.contains("demography"), "{error}");

        let mut snapshot = released(version, "commands.9");
        for name in RESOURCES {
            snapshot.res.remove(name).unwrap();
        }
        let legacy = snapshot.into_sim().unwrap();
        assert!(!legacy.read::<Demography>().is_active(), "{version}");
        assert!(!legacy.read::<JobTiers>().indexed, "{version}");
    }
    // The command protocol of the release must match its version.
    let mut snapshot = released("0.15.0", "commands.3");
    for name in RESOURCES {
        snapshot.res.remove(name).unwrap();
    }
    assert!(snapshot.into_sim().is_err());

    assert!(crate::compatible_save_version("0.15.1"));
    assert!(crate::compatible_save_version(crate::VERSION));
    assert!(!crate::compatible_save_version("0.15."));
    assert!(!crate::compatible_save_version("0.9.0"));
    let error = crate::SaveLoadError::Incompatible {
        version: "0.9.0".into(),
    };
    assert!(error.to_string().contains("older"), "{error}");
}

#[test]
fn older_layouts_load_without_households_and_reject_them() {
    init_test_simulation();
    let older = || {
        let bytes = Bincode::encode(&Simulation::new(false)).unwrap();
        let mut snapshot: SimulationDeser = Bincode::decode(&bytes).unwrap();
        for name in [
            "passenger_journey_stats",
            "passenger_rail",
            "passenger_rail_refresh",
            "passenger_tram",
            "mode_costs",
            "removed_props",
        ]
        .into_iter()
        .chain(crate::NEW_SERVICE_RESOURCES) {
            snapshot.res.remove(name).unwrap();
        }
        snapshot._header.version = crate::PRE_PASSENGER_VERSION.to_owned();
        snapshot.res.insert(
            "prototype_registry".to_owned(),
            Bincode::encode(&crate::STOCK_PRE_PASSENGER_REGISTRY).unwrap(),
        );
        let mut replay = crate::Replay::default();
        replay.version = format!("{}+commands.7", crate::PRE_PASSENGER_VERSION);
        snapshot
            .res
            .insert("replay".to_owned(), JSON::encode(&replay).unwrap());
        snapshot
    };
    let error = older().into_sim().err().expect("household resources").to_string();
    assert!(error.contains("demography"), "{error}");

    let mut snapshot = older();
    for name in RESOURCES {
        snapshot.res.remove(name).unwrap();
    }
    let legacy = snapshot.into_sim().unwrap();
    assert!(!legacy.read::<Demography>().is_active());
    assert!(!legacy.read::<JobTiers>().indexed);
}

#[test]
fn reload_restores_the_route_search_revision_counters() {
    init_test_simulation();
    let mut ctx = crate::tests::TestCtx::new();
    ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(440.0, 100.0, 0.0)]);
    ctx.build_roads(&[vec3(440.0, 100.0, 0.0), vec3(440.0, 400.0, 0.0)]);
    let saved = ctx.g.map().directed_route_revision();
    assert_ne!(saved, (0, 0), "the edits must have moved the counters");
    let loaded = reopen_slot(&ctx.g);
    assert_eq!(loaded.map().directed_route_revision(), saved);
    // A later edit continues from the same counters in both runs.
    let edit = |sim: &mut Simulation| {
        let mut map = sim.map_mut();
        map.driving_graph_changed();
    };
    let mut live = ctx.g;
    let mut resumed = loaded;
    edit(&mut live);
    edit(&mut resumed);
    assert_eq!(
        live.map().directed_route_revision(),
        resumed.map().directed_route_revision()
    );
}

#[test]
fn life_records_without_an_active_demography_are_refused() {
    init_test_simulation();
    let mut ctx = crate::tests::TestCtx::new();
    ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(440.0, 100.0, 0.0)]);
    let home = ctx.build_house_near(vec2(250.0, 130.0));
    let resident = crate::souls::human::spawn_human(&mut ctx.g, home).unwrap();
    validate_households(&ctx.g).unwrap();
    reopen_slot(&ctx.g);

    // Inactive means an empty ledger. The decoder refuses life records behind it,
    // so such a slot never reaches `validate_households`.
    ctx.g.write::<Demography>().ledger.days.clear();
    assert!(ctx.g.read::<Demography>().lives.contains_key(&resident));
    let bytes = ctx
        .g
        .encode_slot(SnapshotRevision::new(1))
        .unwrap()
        .into_snapshot_bytes();
    let error = Simulation::load_compressed_snapshot(&bytes, usize::MAX)
        .err()
        .expect("slot with lives and no active demography");
    assert!(error.to_string().contains("without a ledger"), "{error}");
}

#[test]
fn a_published_income_record_does_not_outlive_its_demolished_home() {
    use crate::economy::income::{HomeEconomics, IncomeSnapshot};

    init_test_simulation();
    let mut ctx = crate::tests::TestCtx::new();
    ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(440.0, 100.0, 0.0)]);
    let home = ctx.build_house_near(vec2(250.0, 130.0));
    crate::souls::human::spawn_human(&mut ctx.g, home).unwrap();
    {
        // As the hourly pass leaves it.
        let mut income = ctx.g.write::<IncomeSnapshot>();
        income.published_hour = Some(0);
        income.city_median_wage = 700;
        income.by_building.insert(home, HomeEconomics::default());
    }
    validate_households(&ctx.g).unwrap();
    reopen_slot(&ctx.g);

    assert!(crate::souls::lifecycle::remove_site(&mut ctx.g, home));
    assert!(!ctx.g.read::<IncomeSnapshot>().by_building.contains_key(&home));
    // Saved before the next hourly pass, the city must still reload.
    validate_households(&ctx.g).unwrap();
    let resumed = reopen_slot(&ctx.g);
    assert_eq!(resumed.hashes(), ctx.g.hashes());
}
