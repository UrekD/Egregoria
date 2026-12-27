use common::saveload::{Bincode, Encoder};
use geom::vec2;
use prototypes::{Tick, TICKS_PER_MINUTE};

use super::TestCtx;
use crate::souls::events::{fire_incident, ignition_threshold, Fires, ServiceIncidents};
use crate::{SaveLoadError, Simulation, SimulationDeser};

#[test]
fn p9b_archived_moving_fleets_are_refused_before_world_decode() {
    super::init_test_simulation();
    for (version, bytes) in [
        (
            "0.14.1",
            include_bytes!("fixtures/p9b-v0141-moving.bc").as_slice(),
        ),
        (
            "0.14.1",
            include_bytes!("fixtures/p9b-v0141-pathpark-moving.bc").as_slice(),
        ),
        (
            "0.14.0",
            include_bytes!("fixtures/p9b-v0140-pathpark-moving.bc").as_slice(),
        ),
    ] {
        assert!(matches!(Simulation::decode_snapshot(bytes),
            Err(SaveLoadError::Incompatible { version: actual }) if actual == version));
        assert!(Bincode::decode::<Simulation>(bytes).is_err());
        assert!(Bincode::decode::<SimulationDeser>(bytes).is_err());
    }
}

#[test]
fn p9b_current_moving_fleet_round_trips_and_continues() {
    let (mut test, _, _, _) = staffed_fire_at_boarding();
    let mut resumed = Simulation::decode_snapshot(&Bincode::encode(&test.g).unwrap()).unwrap();
    assert_eq!(resumed.hashes(), test.g.hashes());
    let mut schedule = Simulation::schedule();
    for _ in 0..240 {
        test.tick_fast();
        resumed.tick(&mut schedule, []);
    }
    assert_eq!(resumed.hashes(), test.g.hashes());
}

#[test]
fn p9b_dispatch_rejects_duplicate_outer_resources() {
    use serde::ser::SerializeMap;

    struct DuplicateResources<'a>(&'a common::FastMap<String, Vec<u8>>);
    impl serde::Serialize for DuplicateResources<'_> {
        fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
            let mut map = serializer.serialize_map(Some(self.0.len() + 1))?;
            for (name, bytes) in self.0 {
                map.serialize_entry(name, bytes)?;
            }
            map.serialize_entry("fire_fleet", &self.0["fire_fleet"])?;
            map.end()
        }
    }

    let test = TestCtx::new_fast();
    let snapshot: SimulationDeser = Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap();
    let bytes = Bincode::encode(&(
        snapshot._header,
        snapshot.world,
        DuplicateResources(&snapshot.res),
    ))
    .unwrap();
    assert!(matches!(
        Simulation::decode_snapshot(&bytes),
        Err(SaveLoadError::Corrupt { reason, .. }) if reason.contains("duplicate")
    ));
}

#[test]
fn p9_requires_both_authority_resources_in_current_snapshots() {
    let test = TestCtx::new_fast();
    let encoded = Bincode::encode(&test.g).unwrap();
    for name in ["service_incidents", "site_remnants", "fire_fleet"] {
        let mut snapshot: SimulationDeser = Bincode::decode(&encoded).unwrap();
        snapshot.res.remove(name).unwrap();
        assert!(
            matches!(snapshot.into_sim(), Err(SaveLoadError::Corrupt { reason, .. }) if reason.contains(name))
        );
    }
}

#[test]
fn p9_current_snapshot_preserves_elapsed_fire_age_and_rejects_conflicting_authority() {
    let (mut test, _, target, _) = staffed_fire_at_boarding();
    let alarm = fire_incident(&test.g, target).unwrap().alarm_tick;
    for _ in 0..32 {
        test.tick_fast();
    }
    let bytes = Bincode::encode(&test.g).unwrap();
    let restored = Simulation::decode_snapshot(&bytes).unwrap();
    assert_eq!(fire_incident(&restored, target).unwrap().alarm_tick, alarm);
    assert_eq!(restored.read::<ServiceIncidents>().active().count(), 1);
    assert_eq!(test.g.hashes(), restored.hashes());
    test.g.write::<Fires>().by_building.insert(target, Tick(1));
    assert!(
        matches!(Simulation::decode_snapshot(&Bincode::encode(&test.g).unwrap()),
        Err(SaveLoadError::Corrupt { reason, .. }) if reason.contains("conflicting legacy fire"))
    );
}

#[test]
#[ignore = "requires the archived release snapshots under EGR_P9_FIXTURE_ROOT"]
fn p9_refuses_packaged_legacy_city_and_preserves_original_files() {
    use common::saveload::SlotId;
    use std::fs;
    use std::path::PathBuf;

    super::init_test_simulation();
    let root = PathBuf::from(std::env::var_os("EGR_P9_FIXTURE_ROOT").unwrap());
    let source = SlotId::new("lesce_osm").unwrap();
    let original = fs::read(root.join("lesce_osm.zip")).unwrap();
    assert!(matches!(Simulation::load_from_slot(&root, &source),
        Err(SaveLoadError::Incompatible { version }) if version == "0.12.0"));
    assert_eq!(fs::read(root.join("lesce_osm.zip")).unwrap(), original);
}

#[test]
#[ignore = "requires the packaged release snapshots under EGR_P9_CURRENT_ROOT"]
fn p9_reopens_packaged_current_cities_and_preserves_original_files() {
    use common::saveload::{SlotId, SnapshotRevision};
    use std::fs;
    use std::path::PathBuf;

    super::init_test_simulation();
    let root = PathBuf::from(std::env::var_os("EGR_P9_CURRENT_ROOT").unwrap());
    let scratch = std::env::temp_dir().join(format!("p9-current-{}", std::process::id()));
    fs::create_dir(&scratch).unwrap();
    for name in ["starter_town", "showcase_city", "lesce_osm", "lesce_town"] {
        let source = SlotId::new(name).unwrap();
        let paths = common::saveload::slot_paths(&root, &source).unwrap();
        let original = fs::read(&paths.zip).unwrap();
        let metadata = fs::read(&paths.meta).unwrap();
        let meta = common::saveload::read_slot_meta(&root, &source).unwrap();
        let (mut live, header) = Simulation::load_revisioned_slot(&root, &source).unwrap();
        assert_eq!(header.version, crate::VERSION);
        assert!(header.revision.unwrap().matches_sidecar(meta.revision));
        assert_eq!(live.get_tick(), meta.game_tick);
        assert_eq!(live.population_scale().persons(live.world().humans.len()), meta.population);

        let mut schedule = Simulation::schedule();
        let mut resumed_schedule =
            Simulation::schedule_with_workers(std::num::NonZeroUsize::new(8).unwrap()).unwrap();
        let dest = SlotId::new("continued").unwrap();
        for n in [10, 11] {
            live.tick(&mut schedule, []);
            let revision = SnapshotRevision::new(n);
            let phase = live.save_to_slot(&scratch, &dest, revision).unwrap();
            assert!(matches!(phase, crate::SavePhase::Complete));
            let (mut saved, header) = Simulation::load_revisioned_slot(&scratch, &dest).unwrap();
            assert_eq!(header.revision, Some(revision));
            assert!(!saved.read::<crate::utils::replay::Replay>().enabled);
            assert_eq!(saved.hashes(), live.hashes(), "{name} reopen");
            live.tick(&mut schedule, []);
            saved.tick(&mut resumed_schedule, []);
            assert_eq!(saved.hashes(), live.hashes(), "{name} continue");
        }
        assert_eq!(fs::read(&paths.zip).unwrap(), original);
        assert_eq!(fs::read(&paths.meta).unwrap(), metadata);
    }
    fs::remove_dir_all(scratch).unwrap();
}

#[test]
fn p9_checks_truck_apron_on_a_stock_parking_road() {
    let (test, site) = fire_station_on_parking_loop();
    assert!(crate::souls::service_access::preview_fire_apron(&test.g, site).is_ok());
}

#[test]
fn p9_round2_simultaneous_fire_losses_close_together_settle_eventually_and_reload_mid_sweep() {
    use crate::souls::events::{events_update, offer_fixture_fire};
    use crate::souls::lifecycle::{closure_update, ClosureSweeps, SettleBudget};
    use crate::utils::scheduler::drain_commands;

    let (mut test, _) = fire_station_on_parking_loop();
    let sites = [100.0, 135.0, 170.0].map(|x| test.build_house_near(vec2(x, 435.0)));
    let residents: Vec<_> = sites
        .iter()
        .map(|&site| crate::souls::human::spawn_human(&mut test.g, site).unwrap())
        .collect();
    // Neighbours elsewhere give the sweep humans to visit.
    let safe = test.build_house_near(vec2(300.0, 435.0));
    while crate::souls::human::spawn_human(&mut test.g, safe).is_some() {}
    for site in sites {
        assert!(offer_fixture_fire(&test.g, site));
    }
    events_update(&mut test.g);
    test.g.write::<prototypes::GameTime>().tick.0 += 85 * TICKS_PER_MINUTE;
    events_update(&mut test.g);
    drain_commands(&mut test.g);
    // Nowhere to move to: the residents left with their homes.
    assert!(residents.iter().all(|&human| test.g.get(human).is_none()));
    // The synchronous part of a closure is local, so every due loss closes on this tick.
    assert!(sites.iter().all(|&site| test.g.map().is_ruined(site)));
    assert_eq!(test.g.read::<ServiceIncidents>().active().count(), 0);
    {
        let sweeps = test.g.read::<ClosureSweeps>();
        assert!(
            sites.iter().all(|&site| sweeps.pending_site(site)),
            "settlement is staged"
        );
    }
    // Cut mid-sweep: one tick of a one-unit budget leaves the first pass running.
    test.g.write::<ClosureSweeps>().budget = SettleBudget { units: 1, floor: 1 };
    closure_update(&mut test.g);
    drain_commands(&mut test.g);
    assert!(
        test.g.read::<ClosureSweeps>().pass.is_some(),
        "the cut is mid-pass"
    );
    let mut resumed: Simulation = Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap();
    resumed.write::<ClosureSweeps>().budget = SettleBudget { units: 1, floor: 1 };
    for sim in [&mut test.g, &mut resumed] {
        for _ in 0..1_000 {
            if sim.read::<ClosureSweeps>().is_idle() {
                break;
            }
            closure_update(sim);
            drain_commands(sim);
        }
        let sweeps = sim.read::<ClosureSweeps>();
        assert!(sweeps.is_idle(), "the sweep settles eventually");
        assert!(sites.iter().all(|&site| !sweeps.pending_site(site)));
    }
    assert_eq!(test.g.hashes(), resumed.hashes());
}

#[test]
fn p9_placement_commissions_a_physical_stock_truck() {
    let (test, site) = fire_station_on_parking_loop();
    let apron = crate::souls::service_access::preview_fire_apron(&test.g, site).unwrap();
    assert!(
        test.g.world.vehicles.values().any(|truck| {
            matches!(
                truck.vehicle.kind,
                crate::transportation::VehicleKind::Truck
            ) && truck.trans.pos == apron.bay.pos
                && truck.vehicle.state.is_parked()
        }),
        "placing the station must commission its truck at the checked bay"
    );
}

pub(crate) fn fire_station_on_parking_loop() -> (TestCtx, crate::map::BuildingID) {
    fire_station_on_parking_loop_in(1)
}

fn fire_station_on_parking_loop_in(terrain_chunks: u16) -> (TestCtx, crate::map::BuildingID) {
    fire_station_on_parking_loop_with(TestCtx::new_fast(), terrain_chunks)
}

/// The fixture on a caller's context, for tests that swap the prototype registry first.
pub(crate) fn fire_station_on_parking_loop_with(
    mut test: TestCtx,
    terrain_chunks: u16,
) -> (TestCtx, crate::map::BuildingID) {
    use crate::map::{BuildingKind, LaneKind};
    use crate::souls::service_access::preview_fire_apron;
    use geom::{vec3, Vec2, OBB};
    use prototypes::{BuildingGen, GoodsCompanyID};

    test.g = Simulation::new_authored_flat(terrain_chunks, 0).unwrap();
    test.build_roads(&[
        vec3(70.0, 95.0, 0.0),
        vec3(420.0, 95.0, 0.0),
        vec3(420.0, 410.0, 0.0),
        vec3(70.0, 410.0, 0.0),
        vec3(70.0, 95.0, 0.0),
    ]);
    let road = test
        .g
        .map()
        .roads()
        .values()
        .find(|road| road.points().first().y == 95.0 && road.points().last().y == 95.0)
        .unwrap()
        .id;
    test.g.apply_commands([
        &crate::world_command::WorldCommand::MapBuildSpecialBuilding {
            pos: OBB::new(vec2(220.0, 127.0), Vec2::Y, 20.0, 20.0),
            kind: BuildingKind::GoodsCompany(GoodsCompanyID::new("fire-station")),
            gen: BuildingGen::NoWalkway {
                door_pos: vec2(0.0, -9.0),
            },
            zone: None,
            connected_road: Some(road),
        },
    ]);
    let site = test
        .g
        .map()
        .buildings()
        .values()
        .find(|b| b.kind == BuildingKind::GoodsCompany(GoodsCompanyID::new("fire-station")))
        .unwrap_or_else(|| {
            panic!(
                "fixture station placement: {:?}",
                test.g.read::<crate::world_command::CommandOutcomes>().last
            )
        })
        .id;
    let apron = preview_fire_apron(&test.g, site).unwrap();
    let map = test.g.map();
    assert_eq!(apron.road, road);
    assert_eq!(
        map.get(apron.departure.lane).unwrap().kind,
        LaneKind::Driving
    );
    assert_eq!(apron.arrival.lane, apron.departure.lane);
    assert!(apron.departure.offset_cm > apron.arrival.offset_cm);
    assert!(apron.return_drive_ms > 0);
    assert!(!apron.parking_displacements.is_empty());
    assert_eq!(apron.arrival_sweep.last(), Some(&apron.bay.pos));
    assert_eq!(apron.departure_sweep.first(), Some(&apron.bay.pos));
    drop(map);
    (test, site)
}

/// Use only inside a prototype fixture subprocess after initializing the simulation.
pub(crate) fn load_legacy_fire_prototypes() {
    prototypes::test_prototypes(
        r#"
        package.path = "../base_mod/?.lua"
        require("data")
        for _, prototype in ipairs(data) do
            if prototype.name == "fire-station" then
                prototype.n_workers = 8
                prototype.fleet.crews_per_shift = 1
                prototype.fleet.bays = 1
            end
        end
        "#,
    );
}

pub(crate) fn staffed_fire_at_alarm() -> (
    TestCtx,
    crate::map::BuildingID,
    crate::map::BuildingID,
    Vec<crate::HumanID>,
) {
    staffed_fire_at_alarm_in(1)
}

pub(crate) fn staffed_fire_at_alarm_in(
    terrain_chunks: u16,
) -> (
    TestCtx,
    crate::map::BuildingID,
    crate::map::BuildingID,
    Vec<crate::HumanID>,
) {
    let (test, station) = fire_station_on_parking_loop_in(terrain_chunks);
    staff_fire_for_alarm(test, station)
}

pub(crate) fn staff_fire_for_alarm(
    mut test: TestCtx,
    station: crate::map::BuildingID,
) -> (
    TestCtx,
    crate::map::BuildingID,
    crate::map::BuildingID,
    Vec<crate::HumanID>,
) {
    use crate::souls::desire::{Work, WorkKind};
    use crate::souls::events::offer_fixture_fire;
    use crate::souls::goods_company::company_soul;
    use crate::souls::human::spawn_human;
    use crate::transportation::Location;
    use crate::{BuildingKind, SoulID};
    use geom::{Vec2, OBB};
    use prototypes::{BuildingGen, GoodsCompanyID};

    let road = test.g.map().get(station).unwrap().connected_road.unwrap();
    let workshop = GoodsCompanyID::new("fire-station");
    let Some(SoulID::GoodsCompany(company)) = company_soul(&mut test.g, station, workshop) else {
        panic!("fixture station must hire");
    };
    let power = GoodsCompanyID::new("solar-panel");
    let (_, road_end) = {
        let map = test.g.map();
        let road = map.get(road).unwrap();
        (road.src, road.dst)
    };
    let power_road = test
        .g
        .map()
        .get(road_end)
        .unwrap()
        .roads
        .iter()
        .copied()
        .find(|id| *id != road)
        .unwrap();
    let generator = test
        .g
        .map_mut()
        .build_special_building(
            &OBB::new(vec2(370.0, 245.0), Vec2::Y, 20.0, 20.0),
            BuildingKind::GoodsCompany(power),
            BuildingGen::NoWalkway {
                door_pos: Vec2::ZERO,
            },
            None,
            Some(power_road),
        )
        .unwrap();
    company_soul(&mut test.g, generator, power).unwrap();
    let mut crew = Vec::new();
    for x in [185.0, 255.0] {
        let home = test.build_house_near(vec2(x, 435.0));
        let worker = spawn_human(&mut test.g, home).unwrap();
        test.g.world.edit_human(worker, |human| {
            human.work = Some(Work::new(station, WorkKind::Worker, 0.0));
            human.location = Location::Building(station);
            human.decision.wait = 100;
        });
        crew.push(worker);
    }
    test.g.world.companies[company].workers.0 = crew.clone();
    super::reseat(&test.g);
    let target = test
        .g
        .map_mut()
        .build_special_building(
            &OBB::new(vec2(121.0, 129.0), Vec2::Y, 20.0, 20.0),
            BuildingKind::House,
            BuildingGen::NoWalkway {
                door_pos: vec2(0.0, -9.0),
            },
            None,
            Some(road),
        )
        .unwrap();
    test.g
        .apply_commands([&crate::world_command::WorldCommand::SetGameTime(
            prototypes::GameTime::new(Tick(16 * prototypes::TICKS_PER_HOUR + 1)),
        )]);
    assert!(offer_fixture_fire(&test.g, target));
    (test, station, target, crew)
}

fn staffed_fire_at_boarding() -> (
    TestCtx,
    crate::map::BuildingID,
    crate::map::BuildingID,
    Vec<crate::HumanID>,
) {
    use crate::souls::service_dispatch::{service_station, ServiceTripPhase};

    let (mut test, station, target, crew) = staffed_fire_at_alarm();
    test.tick_fast();
    let phase = service_station(&test.g, station).unwrap().phase;
    assert_eq!(
        phase,
        Some(ServiceTripPhase::Boarding),
        "incident has blocker {:?}",
        crate::souls::service_dispatch::fire_response_blocker(&test.g, target)
    );

    (test, station, target, crew)
}

#[test]
fn p9_station_closure_waits_for_the_crew_to_return_to_the_door() {
    use crate::souls::demolition::{demolition_quote, demolition_status, start_demolition};
    use crate::souls::service_dispatch::{service_station, ServiceTripPhase};

    for phase in [
        ServiceTripPhase::WalkingToTruck,
        ServiceTripPhase::LeavingTruck,
    ] {
        let (mut test, station, _, _) = staffed_fire_at_boarding();
        for _ in 0..28_000 {
            if service_station(&test.g, station).unwrap().phase == Some(phase) {
                break;
            }
            test.tick_fast();
        }
        assert_eq!(
            service_station(&test.g, station).unwrap().phase,
            Some(phase)
        );
        let quote = demolition_quote(&test.g, station).unwrap().quote;
        let mut work = crate::map::MAX_WATER_BATCH_WORK;
        start_demolition(&mut test.g, station, quote, &mut work).unwrap();
        // A save is taken between ticks, after the command buffers have drained.
        crate::utils::scheduler::drain_commands(&mut test.g);
        let mut restored: Simulation = Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap();
        let mut schedule = Simulation::schedule();
        for _ in 0..28_000 {
            if let Some(view) = service_station(&test.g, station) {
                if view.phase.is_some() {
                    assert_eq!(
                        demolition_status(&test.g, station)
                            .unwrap()
                            .progress_percent,
                        0
                    );
                }
            } else {
                break;
            }
            test.tick_fast();
            restored.tick(&mut schedule, []);
        }
        assert!(
            test.g.map().get(station).is_none(),
            "clearance stuck in {phase:?}"
        );
        assert_eq!(test.g.hashes(), restored.hashes());
    }
}

#[test]
fn p9_working_requires_both_responders_at_the_door() {
    use crate::souls::service_dispatch::{service_station, FireFleet, ServiceTripPhase};

    let (mut test, station, target, crew) = staffed_fire_at_boarding();
    for _ in 0..15_000 {
        if service_station(&test.g, station).unwrap().phase == Some(ServiceTripPhase::Working) {
            break;
        }
        test.tick_fast();
    }
    assert_eq!(
        service_station(&test.g, station).unwrap().phase,
        Some(ServiceTripPhase::Working)
    );
    test.g
        .world
        .edit_human(crew[0], |human| human.trans.pos.y += 5.0);
    // The events pass wakes the trip after movement has already run this tick.
    let incident = fire_incident(&test.g, target).unwrap().id;
    let now = crate::souls::events::elapsed_tick(&test.g);
    test.g
        .write::<FireFleet>()
        .wake_working_response(incident, now);
    let bytes = Bincode::encode(&test.g).unwrap();
    let mut restored: Simulation = Bincode::decode(&bytes).unwrap();
    let mut legacy: SimulationDeser = Bincode::decode(&bytes).unwrap();
    legacy.res.remove("fire_maintenance").unwrap();
    assert!(matches!(legacy.into_sim(),
        Err(SaveLoadError::Corrupt { reason, .. }) if reason.contains("fire_maintenance")));
    let mut schedule = Simulation::schedule();
    for _ in 0..(7 * TICKS_PER_MINUTE) {
        test.tick_fast();
        restored.tick(&mut schedule, []);
    }
    assert_eq!(restored.hashes(), test.g.hashes());
    assert!(!test
        .g
        .read::<Fires>()
        .events_since(0)
        .any(|event| event.building == target
            && event.kind == crate::souls::events::FireEventKind::Extinguished));
}

#[test]
fn p10_fix_departure_of_an_outbound_responder_reopens_the_same_tick() {
    use crate::souls::demography::{Demography, TICKS_PER_SLICE};
    use crate::souls::service_dispatch::{service_station, FireFleet, ServiceTripPhase};
    use crate::{SlotId, SnapshotRevision};

    let (mut test, station, target, crew) = staffed_fire_at_alarm();
    assert!((0..4_000).any(|_| {
        test.tick_fast();
        service_station(&test.g, station).unwrap().phase == Some(ServiceTripPhase::Outbound)
    }));
    let victim = crew[0];
    test.g.write::<Demography>().departures.insert(victim);
    assert!((0..=TICKS_PER_SLICE).any(|_| {
        test.tick_fast();
        test.g.get(victim).is_none()
    }));
    assert!(service_station(&test.g, station).unwrap().phase.is_some());

    let root = std::env::temp_dir().join(format!("egr-p10-fire-{}", std::process::id()));
    std::fs::create_dir(&root).unwrap();
    let slot = SlotId::new("p10-fire-departure").unwrap();
    test.g
        .save_to_slot(&root, &slot, SnapshotRevision::new(1))
        .unwrap();
    let restored = Simulation::load_from_slot(&root, &slot);
    std::fs::remove_dir_all(&root).unwrap();
    let mut restored = restored.expect("slot must reopen on the departure tick");
    assert_eq!(restored.hashes(), test.g.hashes());
    let incident = fire_incident(&test.g, target).unwrap().id;
    assert!(test
        .g
        .read::<FireFleet>()
        .response(target, incident)
        .is_none());

    let mut schedule = Simulation::schedule();
    assert!((0..28_000).any(|_| {
        test.tick_fast();
        restored.tick(&mut schedule, []);
        service_station(&test.g, station).unwrap().recovered == 1
    }));
    assert_eq!(restored.hashes(), test.g.hashes());
    assert_eq!(service_station(&restored, station).unwrap().recovered, 1);
}

#[test]
fn p9_staffed_truck_suppresses_and_returns_after_saved_boarding() {
    use crate::souls::events::FireEventKind;
    use crate::souls::service_dispatch::{
        service_station, FireFleet, FireResponseEventKind, ServiceTripPhase,
    };
    use crate::transportation::Location;
    use geom::vec3;

    let (mut test, station, target, crew) = staffed_fire_at_boarding();
    let road = test.g.map().get(station).unwrap().connected_road.unwrap();
    let bytes = Bincode::encode(&test.g).unwrap();
    let mut restored: Simulation = Bincode::decode(&bytes).unwrap();
    assert_eq!(test.g.hashes(), restored.hashes());
    assert!(
        test.g.map_mut().remove_road(road).is_none(),
        "an occupied apron anchors the road"
    );
    assert!(
        restored.map_mut().remove_road(road).is_none(),
        "a reopened apron anchors the road"
    );

    let mut schedule = Simulation::schedule();
    let mut checked_priority = false;
    for _ in 0..28_000 {
        test.tick_fast();
        restored.tick(&mut schedule, []);
        let station_state = service_station(&test.g, station).unwrap();
        if !checked_priority && station_state.phase == Some(ServiceTripPhase::Outbound) {
            let probe: Simulation = Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap();
            let eligible = |sim: &Simulation| {
                sim.read::<FireFleet>().is_live_outbound(
                    sim.world(),
                    &sim.read::<ServiceIncidents>(),
                    station_state.truck,
                )
            };
            assert!(
                eligible(&probe),
                "both boarded responders serve the live generation"
            );
            crate::souls::events::remove_incident(&probe, target);
            assert!(
                !eligible(&probe),
                "the retired generation cannot get priority"
            );
            checked_priority = true;
        }
        if station_state.returned == 1 {
            break;
        }
    }
    assert!(
        checked_priority,
        "the fixture must exercise outbound junction eligibility"
    );
    assert_eq!(test.g.hashes(), restored.hashes());
    let station_view = service_station(&test.g, station).unwrap();
    let history = test.g.read::<FireFleet>();
    let events: Vec<_> = history
        .events()
        .filter(|event| event.site == target)
        .copied()
        .collect();
    assert_eq!(
        station_view.returned,
        1,
        "phase {station_view:?}, truck {:?}, events {events:?}",
        test.g
            .get(station_view.truck)
            .map(|truck| (truck.trans.pos, truck.speed.0, &truck.it))
    );
    let kinds: Vec<_> = events.iter().map(|event| event.kind).collect();
    assert_eq!(
        kinds,
        [
            FireResponseEventKind::Assigned,
            FireResponseEventKind::Boarded,
            FireResponseEventKind::Arrived,
            FireResponseEventKind::Suppressed,
            FireResponseEventKind::Returned,
        ]
    );
    assert!(events[2].tick.0 - events[0].tick.0 <= 25 * TICKS_PER_MINUTE);
    assert!(events[3].tick.0 - events[2].tick.0 >= 6 * TICKS_PER_MINUTE);
    assert!(test
        .g
        .read::<Fires>()
        .events_since(0)
        .any(|event| event.building == target && event.kind == FireEventKind::Extinguished));
    assert!(test.g.map().get(target).is_some());
    assert!(crew
        .iter()
        .all(|&id| test.g.get(id).unwrap().location == Location::Building(station)));
    assert_ne!(
        test.g.get(station_view.truck).unwrap().trans.pos,
        vec3(0.0, 0.0, 0.0)
    );
}

/// HOTFIX-J root cause 1 fixture: a fire on a fully built street that must
/// still be dispatched. The neighbours' fronts (y=110) sit inside the 55 m
/// bay envelope a roadside pull-off sweeps along the y=95 street (it reaches
/// y≈116 at every shift), so no station-sized apron fits anywhere along the
/// block; a temporary roadside stop the neighbours merely sit beside must
/// carry the dispatch. The target sits at x=121 on the y=95 circuit.
pub(crate) fn dense_street_fire() -> (
    TestCtx,
    crate::map::BuildingID,
    crate::map::BuildingID,
    Vec<crate::HumanID>,
) {
    use crate::BuildingKind;
    use geom::{Vec2, OBB};
    use prototypes::BuildingGen;

    let (mut test, station, target, crew) = staffed_fire_at_alarm();
    // Line the target's street with houses whose fronts reach into the bay
    // envelope, so the burning property has no station-sized pull-off
    // anywhere along its road — the shipped-Lesce failure mode.
    let road = test.g.map().get(station).unwrap().connected_road.unwrap();
    for x in [77.0, 99.0, 143.0, 165.0] {
        test.g
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(x, 120.0), Vec2::Y, 20.0, 20.0),
                BuildingKind::House,
                BuildingGen::NoWalkway {
                    door_pos: vec2(0.0, -9.0),
                },
                None,
                Some(road),
            )
            .unwrap_or_else(|| panic!("could not place a neighbour at x={x}"));
        // ...and on the far side, so the pull-off across the street is boxed
        // in too: a roadside stop has to fit between two built-up kerbs.
        test.g
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(x, 77.0), Vec2::Y, 20.0, 20.0),
                BuildingKind::House,
                BuildingGen::NoWalkway {
                    door_pos: vec2(0.0, 9.0),
                },
                None,
                Some(road),
            )
            .unwrap_or_else(|| panic!("could not place a far-side neighbour at x={x}"));
    }
    (test, station, target, crew)
}

/// HOTFIX-J root cause 1: a fire on a fully built street must still be
/// dispatched. The neighbours' fronts (y=110) sit inside the 55 m bay
/// envelope a roadside pull-off sweeps along the y=95 street (it reaches
/// y≈116 at every shift), so no station-sized apron fits anywhere along the
/// block; a temporary roadside stop the neighbours merely sit beside must
/// carry the dispatch.
#[test]
fn p9_hotfix_161j_dense_street_fire_is_dispatched_to_a_temporary_stop() {
    use crate::souls::events::ServiceIncidents;
    use crate::souls::service_dispatch::{
        fire_response_blocker, service_station, FireFleet, FireResponseEventKind, ServiceTripPhase,
    };

    let (mut test, station, target, _crew) = dense_street_fire();

    // One active call on the first tick.
    test.tick_fast();
    let t0 = test.g.get_tick();
    assert!(
        test.g.read::<ServiceIncidents>().incident(target).is_some(),
        "the ignited house is not an active call"
    );

    let mut assigned = None;
    let mut outbound = None;
    let mut arrived = None;
    let mut returned = false;
    let mut reload: Option<Simulation> = None;
    for _ in 0..28_000 {
        test.tick_fast();
        let now = test.g.get_tick();
        if assigned.is_none()
            && test
                .g
                .read::<FireFleet>()
                .events()
                .any(|event| event.site == target && event.kind == FireResponseEventKind::Assigned)
        {
            assigned = Some(now);
        }
        if outbound.is_none()
            && service_station(&test.g, station)
                .is_some_and(|state| matches!(state.phase, Some(ServiceTripPhase::Outbound)))
        {
            outbound = Some(now);
            // A save during the response must reopen and run on identically.
            reload = Some(Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap());
        }
        if arrived.is_none()
            && test
                .g
                .read::<FireFleet>()
                .events()
                .any(|event| event.site == target && event.kind == FireResponseEventKind::Arrived)
        {
            arrived = Some(now);
        }
        if service_station(&test.g, station).is_some_and(|state| state.returned == 1) {
            returned = true;
            break;
        }
    }

    let blocker = fire_response_blocker(&test.g, target);
    let events: Vec<_> = test
        .g
        .read::<FireFleet>()
        .events()
        .filter(|event| event.site == target)
        .map(|event| (event.kind, event.tick.0))
        .collect();
    assert!(
        assigned.is_some(),
        "no assignment on a dense street; blocker={blocker:?}, events={events:?}"
    );
    assert!(
        assigned.unwrap() <= t0 + 3000,
        "assignment slower than +3000 ticks; t0={t0}, events={events:?}"
    );
    assert!(
        outbound.is_some_and(|tick| tick <= t0 + 4000),
        "truck not on the road by +4000 ticks; t0={t0}, events={events:?}"
    );
    assert!(arrived.is_some(), "truck never arrived; events={events:?}");
    assert!(
        returned,
        "trip never returned; blocker={blocker:?}, events={events:?}"
    );
    assert!(
        test.g.map().get(target).is_some(),
        "the burning house was lost before the truck arrived"
    );

    // The reopen during the response runs on to the same hashes.
    let expected = test.g.hashes();
    let mut restored = reload.expect("the response never reached the road");
    let mut schedule = Simulation::schedule();
    let mut steps = 0;
    while service_station(&restored, station).map(|state| state.returned) != Some(1) {
        restored.tick(&mut schedule, []);
        steps += 1;
        assert!(steps < 28_000, "the reopened response never returned");
    }
    assert_eq!(
        restored.hashes(),
        expected,
        "the reopened response diverged"
    );

    // Suppression: the truck extinguished the fire.
    use crate::souls::events::FireEventKind;
    assert!(
        events
            .iter()
            .any(|(kind, _)| *kind == FireResponseEventKind::Suppressed),
        "no suppression event; events={events:?}"
    );
    assert!(
        test.g
            .read::<Fires>()
            .events_since(0)
            .any(|event| event.building == target && event.kind == FireEventKind::Extinguished),
        "the truck never suppressed the fire; events={events:?}"
    );

    // Reservation release: the returned trip leaves no deployed claim.
    let roster = test
        .g
        .read::<FireFleet>()
        .station_roster(station)
        .expect("the dense fixture stations its fleet")
        .to_vec();
    let registry = test.g.read::<crate::services::claims::ClaimRegistry>();
    let claims = registry.read().unwrap();
    for &worker in roster.iter().flatten() {
        assert!(
            !claims.deployed(worker),
            "a crew claim outlived the trip; events={events:?}"
        );
    }
}

/// HOTFIX-J-f3: a released scene must not keep a city from reopening. The
/// truck works the fire and returns home, releasing the scene into history;
/// its road is then removed and the world saved. The historical scene is
/// validated against the geometry it carries, never against the live map.
#[test]
fn p9_hotfix_161j_f3_released_scene_survives_road_removal_and_reload() {
    use crate::souls::service_dispatch::{
        fire_response_blocker, service_station, FireResponseEventKind, ServiceTripPhase,
    };
    use crate::world_command::WorldCommand;

    let (mut test, station, target, _crew) = dense_street_fire();
    let road = test
        .g
        .map()
        .get(target)
        .unwrap()
        .connected_road
        .expect("the burning house fronts a road");

    // Run until the truck has worked the fire and returned home; the scene is
    // released into history and the road frees up. Record every phase seen so a
    // failure reports the actual lifecycle.
    test.tick_fast();
    let mut phases: Vec<ServiceTripPhase> = Vec::new();
    let mut returned_home = false;
    let mut seen_some = false;
    let mut assigned = false;
    let mut max_returned = 0u64;
    for _ in 0..28_000 {
        test.tick_fast();
        if !assigned
            && test
                .g
                .read::<crate::souls::service_dispatch::FireFleet>()
                .events()
                .any(|event| event.site == target && event.kind == FireResponseEventKind::Assigned)
        {
            assigned = true;
        }
        if let Some(state) = service_station(&test.g, station) {
            seen_some = true;
            max_returned = max_returned.max(state.returned);
            if let Some(phase) = state.phase {
                if !phases.contains(&phase) {
                    phases.push(phase);
                }
            }
            if max_returned >= 1 && state.phase.is_none() {
                returned_home = true;
                break;
            }
        }
    }
    let blocker = crate::souls::service_dispatch::fire_response_blocker(&test.g, target);
    assert!(
        returned_home,
        "the truck never returned home; phases={phases:?} seen_some={seen_some} \
         assigned={assigned} max_returned={max_returned} blocker={blocker:?}"
    );

    // The scene is released history and its road is free. Remove it, then save:
    // the historical scene must reload from the geometry it carries. (The exact
    // corridor-failure repro of the f2 bug needs a door-directly-alongside
    // fixture whose sweep leans on the lane corridor; this guards the
    // released-scene load path end to end against any live-map re-check.)
    test.g.apply_commands([&WorldCommand::MapRemoveRoad(road)]);
    assert!(
        test.g.map().roads().values().all(|r| r.id != road),
        "the scene road was not removed; blocker={blocker:?}"
    );
    let mut restored: Simulation = Bincode::decode(&Bincode::encode(&test.g).unwrap())
        .expect("a released scene must not be re-validated against the live map");

    // The reopened world keeps running without panicking on the removed road.
    let mut schedule = Simulation::schedule();
    for _ in 0..600 {
        restored.tick(&mut schedule, []);
    }
}

#[test]
fn p9_wet_clearance_keeps_the_paid_site_across_reload() {
    use crate::souls::demolition::{
        demolition_quote, demolition_status, demolition_update, ClearanceBlocker, DemolitionPhase,
    };
    use crate::world_command::WorldCommand;
    use geom::{vec3, Polygon};

    let (mut test, _) = fire_station_on_parking_loop();
    let house = test.build_house_near(vec2(180.0, 440.0));
    let quote = demolition_quote(&test.g, house).unwrap().quote;
    test.g
        .apply_commands([&WorldCommand::MapStartDemolition { site: house, quote }]);
    let shape = test.g.map().get(house).unwrap().obb;
    let center = shape.center();
    let basin = Polygon(vec![
        center + vec2(-7.0, -7.0),
        center + vec2(7.0, -7.0),
        center + vec2(7.0, 7.0),
        center + vec2(-7.0, 7.0),
    ]);
    // Inject the wet state through the terrain authoring path. The normal
    // WATER command rejects flooding an already occupied footprint.
    assert!(!test.g.map().environment().is_water(center));
    let lake = test
        .g
        .map_mut()
        .environment_mut_for_test()
        .fill_lake(&basin, 0, 2.0)
        .unwrap();
    assert!(
        test.g.map().environment().is_water(center),
        "lake covers {}",
        vec3(center.x, center.y, 0.0)
    );
    test.g.write::<prototypes::GameTime>().tick.0 += u64::from(quote.minutes) * TICKS_PER_MINUTE;
    demolition_update(&mut test.g);
    let blocked = demolition_status(&test.g, house).unwrap();
    assert_eq!(blocked.phase, Some(DemolitionPhase::ClearanceBlocked));
    assert_eq!(blocked.blocker, Some(ClearanceBlocker::Water));
    assert_eq!(blocked.progress_percent, 100);
    let mut restored: Simulation = Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap();
    assert_eq!(demolition_status(&restored, house), Some(blocked));
    restored
        .map_mut()
        .environment_mut_for_test()
        .remove_freshwater(lake)
        .unwrap();
    restored.write::<prototypes::GameTime>().tick.0 += 5 * TICKS_PER_MINUTE;
    demolition_update(&mut restored);
    assert!(restored.map().get(house).is_none());
}

#[test]
fn p9_retrofit_rejects_a_changed_quote_before_reserving_the_curb() {
    use crate::economy::Government;
    use crate::map::BuildingKind;
    use crate::souls::service_dispatch::{fire_apron_quote, service_station};
    use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};
    use geom::{Vec2, OBB};
    use prototypes::{BuildingGen, GoodsCompanyID};

    let (mut test, original) = fire_station_on_parking_loop();
    let road = test.g.map().get(original).unwrap().connected_road.unwrap();
    let retrofit = test
        .g
        .map_mut()
        .build_special_building(
            &OBB::new(vec2(338.0, 127.0), Vec2::Y, 20.0, 20.0),
            BuildingKind::GoodsCompany(GoodsCompanyID::new("fire-station")),
            BuildingGen::NoWalkway {
                door_pos: vec2(0.0, -9.0),
            },
            None,
            Some(road),
        )
        .unwrap();
    let valid = fire_apron_quote(&test.g, retrofit).unwrap();
    let mut invalid = valid;
    invalid.signature ^= 1;
    let balance = test.g.read::<Government>().money;
    let vehicles_before = test.g.world.vehicles.len();
    test.g.apply_commands([&WorldCommand::MapRetrofitFireApron {
        site: retrofit,
        quote: invalid,
    }]);
    assert_eq!(
        test.g.read::<CommandOutcomes>().last[0].1,
        Rejection::StaleFireApronQuote
    );
    assert!(service_station(&test.g, retrofit).is_none());
    assert_eq!(test.g.read::<Government>().money, balance);
    assert_eq!(test.g.world.vehicles.len(), vehicles_before);
    let command = WorldCommand::MapRetrofitFireApron {
        site: retrofit,
        quote: valid,
    };
    test.g.apply_commands([&command, &command]);
    assert_eq!(test.g.read::<Government>().money, balance - valid.price);
    let commissioned = service_station(&test.g, retrofit).unwrap();
    assert!(!commissioned.units.is_empty());
    assert_eq!(
        test.g.world.vehicles.len(),
        vehicles_before + commissioned.units.len()
    );
}

#[test]
fn p9_paused_junction_edit_invalidates_a_boarding_route_across_reload() {
    use crate::souls::service_dispatch::cached_route_is_current;

    let (test, station, _, _) = staffed_fire_at_boarding();
    let junction = {
        let map = test.g.map();
        let road = map.get(station).unwrap().connected_road.unwrap();
        map.get(road).unwrap().src
    };
    assert!(cached_route_is_current(&test.g, station));
    test.g.map_mut().update_intersection(junction, |inter| {
        inter.turn_policy.left_turns = false;
    });
    assert!(!test.g.map().get(junction).unwrap().turn_policy.left_turns);
    assert!(!cached_route_is_current(&test.g, station));
    let mut expected = test.g;
    let mut restored: Simulation = Bincode::decode(&Bincode::encode(&expected).unwrap()).unwrap();
    assert!(!cached_route_is_current(&restored, station));
    let mut a = Simulation::schedule();
    let mut b = Simulation::schedule();
    for _ in 0..5000 {
        expected.tick(&mut a, []);
        restored.tick(&mut b, []);
    }
    assert_eq!(expected.hashes(), restored.hashes());
}

#[test]
fn p9_idle_station_does_not_lock_a_frontage_removal() {
    use crate::souls::service_dispatch::service_station;
    use crate::world_command::WorldCommand;

    let (mut test, station) = fire_station_on_parking_loop();
    let road = test.g.map().get(station).unwrap().connected_road.unwrap();
    let truck = service_station(&test.g, station).unwrap().truck;
    test.g.apply_commands([&WorldCommand::MapRemoveRoad(road)]);
    assert!(test.g.map().get(road).is_none());
    assert!(test.g.map().get(station).is_some());
    assert!(service_station(&test.g, station).is_none());
    assert!(test.g.get(truck).is_none());
    assert!(Bincode::decode::<Simulation>(&Bincode::encode(&test.g).unwrap()).is_ok());
}

#[test]
fn p9_route_search_resumes_a_metered_frontier_across_save() {
    use crate::souls::service_access::{
        drive_route, preview_fire_apron, AccessBudget, AccessError, DriveSearch,
    };

    let (test, station) = fire_station_on_parking_loop();
    let apron = preview_fire_apron(&test.g, station).unwrap();
    let map = test.g.map();
    let expected = drive_route(
        &map,
        apron.departure,
        apron.arrival,
        &mut AccessBudget(4096),
    )
    .unwrap();
    let mut search = DriveSearch::new(apron.departure, apron.arrival);
    assert_eq!(
        search.advance(&map, &mut AccessBudget(1)),
        Err(AccessError::WorkLimit)
    );
    let mut search: DriveSearch = Bincode::decode(&Bincode::encode(&search).unwrap()).unwrap();
    for _ in 0..1024 {
        match search.advance(&map, &mut AccessBudget(1)) {
            Ok(result) => {
                assert_eq!(result, expected);
                return;
            }
            Err(AccessError::WorkLimit) => {}
            Err(error) => panic!("route lost after yielding: {error:?}"),
        }
    }
    panic!("route search stalled");
}

#[test]
fn p9_scenario_fire_rules_are_local_and_survive_reload() {
    use crate::souls::events::FireScenarioRules;
    let ordinary = TestCtx::new_fast();
    let mut benchmark = Simulation::new_with_options(crate::SimulationOptions {
        terrain_size: 1,
        save_replay: false,
        ..crate::SimulationOptions::LEGACY
    });
    let rules = FireScenarioRules {
        suppress_incidental_offers: true,
        emergency_junction_preference: true,
    };
    rules.apply(&mut benchmark).unwrap();
    let restored: Simulation = Bincode::decode(&Bincode::encode(&benchmark).unwrap()).unwrap();
    assert_eq!(*restored.read::<FireScenarioRules>(), rules);
    assert_eq!(
        *ordinary.g.read::<FireScenarioRules>(),
        FireScenarioRules::default()
    );
}

#[test]
fn p9_snapshot_rejects_an_ordinary_vehicle_on_a_claimed_service_curb() {
    use crate::souls::service_access::preview_fire_apron;
    use crate::transportation::{spawn_driving_vehicle, VehicleKind, VehicleState};
    use geom::{Transform, Vec3};

    let (mut test, station) = fire_station_on_parking_loop();
    let apron = preview_fire_apron(&test.g, station).unwrap();
    let spot = *apron
        .parking_displacements
        .first()
        .expect("fixture displaces a curb space");
    let reservation = Bincode::decode(&Bincode::encode(&spot).unwrap()).unwrap();
    let car = spawn_driving_vehicle(
        &mut test.g,
        VehicleKind::Car,
        Transform::new_dir(apron.bay.pos + Vec3::X * 20.0, Vec3::X),
    )
    .unwrap();
    test.g.world.vehicles[car].vehicle.state = VehicleState::ReturningToDepot {
        spot: reservation,
        stopped_ticks: 0,
    };
    let snapshot = Bincode::encode(&test.g).unwrap();
    let error = Bincode::decode::<Simulation>(&snapshot)
        .err()
        .expect("ambiguous curb ownership");
    assert!(error
        .to_string()
        .contains("service curb conflicts with ordinary parking"));
}

#[test]
fn p9_base_ignition_risk_stays_inside_the_soak_band() {
    let _test = TestCtx::new_fast();
    let denominator = prototypes::try_prototype(prototypes::ServiceID::new("fire-station"))
        .and_then(|service| service.fire)
        .expect("the stock fire station carries ignition settings")
        .ignition_hourly_denominator;
    // An unpolluted, uncovered site is the highest-risk case that pollution cannot raise.
    // Its rate per 1,000 site-days must sit inside the p9_fire_soak band.
    let hourly = ignition_threshold(denominator, 0, 0) as f64 / 2f64.powi(64);
    let per_1000_site_days = hourly * 24_000.0;
    assert!(
        (0.5..=2.0).contains(&per_1000_site_days),
        "base ignition rate {per_1000_site_days:.3} per 1,000 site-days leaves the soak band"
    );
}
