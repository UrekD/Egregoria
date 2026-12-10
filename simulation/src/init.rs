use std::io::{self, Write};

use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::marker::PhantomData;
use std::sync::Once;

use common::saveload::{save_dir, sweep_stale_tmp};
#[allow(unused_imports)]
use common::saveload::{Bincode, Encoder, WireDecode, WireReader, JSONPretty, JSON};
use flat_spatial::cell::{CellObject, GridCell};
use flat_spatial::grid::GridObjects;
use flat_spatial::storage::CellIdx;
use geom::Vec2;
use prototypes::{GameTime, Tick};

use crate::economy::cargo::{cargo_update, CargoBook};
use crate::economy::progression::{progression_update, ProgressionState};
use crate::economy::{
    citystats_update, market_update, CityStats, DailyEconomyMetrics, EcoStats, Government, Market, TransitStats,
    TripStats,
};
use crate::map::{Map, TerrainChunkID};
use crate::map_dynamic::transit::{
    transit_board_update, transit_dispatch_update, transit_stop_update,
};
use crate::map_dynamic::{
    coverage_update, dispatch_system, electricity_flow_system, env_update, itinerary_kernel, reroute_batch_kernel,
    routing_changed_system, routing_update_system, utility_flow_update, BuildingInfos,
    CoverageGrid, Destination, Dispatcher, ElectricityFlow, EnvGrid, ParkingManagement, Transit,
    UtilityFlow,
};
use crate::multiplayer::MultiplayerState;
use crate::souls::demolition::{demolition_update, SiteRemnants};
use crate::souls::events::{events_update, Fires, ServiceIncidents};
use crate::souls::freight_station::{freight_station_system, RailTrips};
use crate::souls::goods_company::company_system;
use crate::souls::happiness::{happiness_update, Happiness};
use crate::souls::household::{household_update, HouseholdClaims};
use crate::souls::human::update_decision_system;
use crate::souls::service_dispatch::{advance_fire_trips, dispatch_fire, FireFleet};
use crate::transportation::pedestrian_decision_kernel;
use crate::transportation::road::{vehicle_decision_kernel, vehicle_state_update_system};
use crate::transportation::road_throughput::{road_throughput_update, RoadThroughput};
use crate::transportation::testing_vehicles::{random_vehicles_update, RandomVehicles};
use crate::transportation::train::{
    locomotive_system, train_reservations_update, TrainReservations,
};
use crate::transportation::{transport_grid_sync_kernel, TransportGrid, TransportState};
use crate::utils::replay::ReplayJson;
use crate::utils::resources::Resources;
use crate::utils::scheduler::{KernelFn, RunnableSystem, SeqSchedule};
use crate::world::{
    CompanyEnt, FreightStationEnt, FreightStationID, HumanEnt, HumanID, TrainEnt, VehicleEnt,
    WagonEnt,
};
use crate::World;
use crate::{
    add_souls_to_empty_buildings, utils, ParCommandBuffer, RandProvider, Replay, Simulation,
    SimulationOptions, INITIAL_TICK,
};

pub fn init() {
    static STARTUP: Once = Once::new();
    STARTUP.call_once(|| {
        let dir = save_dir();
        if let Err(error) = sweep_stale_tmp(dir, std::time::Duration::from_secs(3600)) {
            log::warn!(
                "could not sweep stale staging files in {}: {error}",
                dir.display()
            );
        }
        // SAFETY: Initialization loads the registry once, before simulations use it.
        unsafe { load_prototypes() };
    });
    register_simulation();
}

#[cfg(test)]
mod tests {
    use std::fs::{self, File};
    use std::path::PathBuf;
    use std::process::Command;
    use std::time::{Duration, SystemTime};

    #[test]
    fn vehicle_destination_save_checks_rail_waiting_totals() {
        use crate::souls::freight_station::{FreightStation, RailTrip};
        use crate::world::{FreightStationEnt, TrainID};
        use crate::SimulationDeser;
        use common::saveload::{Bincode, Encoder};
        use prototypes::{FreightStationPrototypeID, ItemID};
        use std::collections::BTreeMap;

        let mut ctx = crate::tests::TestCtx::new();
        let station = ctx.g.world.insert(FreightStationEnt {
            f: FreightStation {
                proto: FreightStationPrototypeID::new("freight-station"),
                building: Default::default(),
                trains: Vec::new(),
                waiting_cargo: u32::MAX,
                wanted_cargo: 0,
                rail_trips: Default::default(),
            },
            trans: geom::Transform::new(geom::Vec3::ZERO),
        });
        let with_items = |items| {
            let bytes = Bincode::encode(&ctx.g).unwrap();
            let mut saved: SimulationDeser = Bincode::decode(&bytes).unwrap();
            let rail_trips =
                BTreeMap::from([(station, (items, BTreeMap::<TrainID, RailTrip>::new()))]);
            saved.res.insert(
                "rail_trips".to_owned(),
                Bincode::encode(&rail_trips).unwrap(),
            );
            saved.into_sim()
        };
        let first = ItemID::new("goods");
        let second = ItemID::new("wood");
        assert!(with_items(BTreeMap::from([(first, u32::MAX - 2), (second, 1)])).is_ok());
        let bad = with_items(BTreeMap::from([(first, u32::MAX), (second, 1)]));
        assert!(
            matches!(bad, Err(crate::SaveLoadError::Corrupt { reason, .. })
            if reason.contains("rail_trips") && reason.contains("waiting cargo"))
        );
    }

    #[test]
    fn startup_sweeps_old_staging_files_from_the_configured_save_dir() {
        const SAVE_DIR_ENV: &str = "EGR_TEST_STARTUP_SWEEP_SAVE_DIR";
        if let Some(root) = std::env::var_os(SAVE_DIR_ENV) {
            common::saveload::set_save_dir(PathBuf::from(root)).unwrap();
            super::init();
            return;
        }

        let root = std::env::temp_dir().join(format!(
            "egr-startup-sweep-{}-{}",
            std::process::id(),
            SystemTime::now()
                .duration_since(SystemTime::UNIX_EPOCH)
                .unwrap()
                .as_nanos(),
        ));
        fs::create_dir(&root).unwrap();
        let stale = root.join(format!("bindings.json.{}.1.tmp", i32::MAX));
        let recent = root.join(format!("world.zip.{}.2.tmp", i32::MAX));
        let live = root.join(format!("world.zip.{}.3.tmp", std::process::id()));
        let save = root.join("world.zip");
        let now = SystemTime::now();
        let live_age = if cfg!(unix) { 90_000 } else { 7200 };
        for (path, age) in [
            (&stale, 90_000),
            (&recent, 3300),
            (&live, live_age),
            (&save, 90_000),
        ] {
            File::create(path)
                .unwrap()
                .set_modified(now - Duration::from_secs(age))
                .unwrap();
        }

        let output = Command::new(std::env::current_exe().unwrap())
            .args([
                "--exact",
                "init::tests::startup_sweeps_old_staging_files_from_the_configured_save_dir",
            ])
            .env(SAVE_DIR_ENV, &root)
            .output();
        let remaining = (
            stale.exists(),
            recent.exists(),
            live.exists(),
            save.exists(),
        );
        fs::remove_dir_all(root).unwrap();
        let output = output.unwrap();
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stdout)
        );
        assert_eq!(remaining, (false, true, true, true));
    }
}

/// Load the full prototype registry.
///
/// # Safety
/// No other thread may access the prototype registry while it is being replaced.
pub(crate) unsafe fn load_prototypes() {
    #[cfg(not(test))]
    let base = "./";
    #[cfg(test)]
    let base = "../";

    unsafe { prototypes::load_prototypes(base) }
        .unwrap_or_else(|err| panic!("Error loading prototypes: {err}"));
}

pub(crate) fn register_simulation() {
    static INIT: Once = Once::new();
    INIT.call_once(register_systems_and_resources);
}

fn register_systems_and_resources() {
    register_system("electricity_flow_system", electricity_flow_system);
    register_system("dispatch_system", dispatch_system);
    register_system("update_decision_system", update_decision_system);
    register_system("household_update", household_update);
    register_system("company_system", company_system);
    register_kernel("pedestrian_decision_system", pedestrian_decision_kernel);
    register_kernel("transport_grid_synchronize", transport_grid_sync_kernel);
    register_system("locomotive_system", locomotive_system);
    register_system(
        "tram_grant_update",
        crate::transportation::tram_grant::tram_grant_update,
    );
    register_kernel("vehicle_decision_system", vehicle_decision_kernel);
    register_system("vehicle_state_update_system", vehicle_state_update_system);
    register_system("transit_stop_update", transit_stop_update);
    register_system("transit_dispatch_update", transit_dispatch_update);
    register_system_sim("transit_board_update", |sim| {
        let (world, resources) = sim.world_res();
        transit_board_update(world, resources);
        crate::map_dynamic::transit::rail_service_update(sim);
    });
    register_system("routing_changed_system", routing_changed_system);
    register_system("routing_update_system", routing_update_system);
    register_kernel("reroute_batch", reroute_batch_kernel);
    register_kernel("itinerary_update", itinerary_kernel);
    register_system("lane_scoring_update", crate::map::lane_scoring_update);
    register_system(
        "queue_diagnostics_update",
        crate::transportation::queue_diagnostics::queue_diagnostics_update,
    );
    register_system("road_throughput_update", road_throughput_update);
    register_system("market_update", market_update);
    register_system("cargo_update", cargo_update);
    register_system_sim("districts_removal_update", crate::map::districts::districts_removal_update);
    register_system("budget_update", crate::economy::budget_update);
    register_system("accrue_transit_upkeep", |world, resources| {
        crate::economy::accrue_transit_upkeep(world, resources);
    });
    register_system("demand_update", crate::economy::demand_update);
    register_system_sim(
        "residence_update",
        crate::souls::residence::residence_update,
    );
    register_system_sim("advance_fire_trips", advance_fire_trips);
    register_system_sim("events_update", events_update);
    register_system_sim("growth_update", crate::souls::growth::growth_update);
    register_system_sim("demolition_update", demolition_update);
    register_system_sim("closure_update", crate::souls::lifecycle::closure_update);
    register_system(
        "refresh_electricity_flow_system",
        crate::map_dynamic::refresh_electricity_flow_system,
    );
    register_system_sim("utility_flow_update", utility_flow_update);
    register_system_sim("coverage_update", coverage_update);
    register_system_sim("env_update", env_update);
    register_system_sim("happiness_update", happiness_update);
    register_system_sim("dispatch_fire", dispatch_fire);
    register_system_sim(
        "service_demand_update",
        crate::services::demand::ServiceDemand::update,
    );
    register_system_sim("garbage_update", crate::services::garbage::update);
    register_system_sim("health_update", crate::services::health::scheduled_update);
    register_system("train_reservations_update", train_reservations_update);
    register_system("freight_station", freight_station_system);
    register_system("random_vehicles", random_vehicles_update);
    register_system("update_map", |_, res| res.write::<Map>().update());

    register_system_sim(
        "demography_update",
        crate::souls::demography::demography_update,
    );
    register_system_sim("add_souls_to_empty_buildings", add_souls_to_empty_buildings);
    register_system_sim("citystats_update", citystats_update);
    register_system_sim("progression_update", progression_update);

    register_resource_noserialize::<crate::world_command::CommandOutcomes>();
    register_resource_noserialize::<crate::map_dynamic::PreparedReroutes>();
    register_resource_noserialize::<crate::info_views::Observation>();
    register_resource_noserialize::<crate::info_views::fields::RegionalModes>();
    register_resource_noserialize::<crate::info_views::fields::FireHistory>();
    register_resource_noserialize::<crate::info_views::fields::RegionalState>();
    register_resource_noserialize::<crate::info_views::traffic::TrafficObservation>();
    register_resource_noserialize::<ParCommandBuffer<VehicleEnt>>();
    register_resource_noserialize::<ParCommandBuffer<TrainEnt>>();
    register_resource_noserialize::<ParCommandBuffer<HumanEnt>>();
    register_resource_noserialize::<ParCommandBuffer<WagonEnt>>();
    register_resource_noserialize::<ParCommandBuffer<FreightStationEnt>>();
    register_resource_noserialize::<ParCommandBuffer<CompanyEnt>>();
    register_resource_noserialize::<crate::economy::WalkingComponents>();
    register_resource_noserialize::<crate::economy::JobRosters>();
    register_resource_noserialize::<crate::economy::jobtiers::JobMatchWork>();
    register_resource_noserialize::<RoadThroughput>();
    register_resource_noserialize::<crate::transportation::queue_diagnostics::QueueDiagnostics>();
    register_resource_noserialize::<crate::souls::growth::GrowthCache>();
    // The registry is populated once before any simulation uses it.
    unsafe {
        (*std::ptr::addr_of_mut!(INIT_FUNCS)).push(InitFunc {
            f: Box::new(|sim| sim.insert(HouseholdClaims::from_world(sim.world()))),
        });
    }
    register_simulation_options();

    register_resource_default::<ElectricityFlow, Bincode>("electricity_flow");
    register_resource_default::<CoverageGrid, Bincode>("coverage_grid");
    register_resource_default::<UtilityFlow, Bincode>("utility_flow");
    register_utility_water_sample();
    register_resource_default::<EnvGrid, Bincode>("env_grid");
    register_resource_default::<Happiness, Bincode>("happiness");
    register_resource_default::<Fires, Bincode>("fires");
    register_resource_noserialize::<ServiceIncidents>();
    unsafe {
        (*std::ptr::addr_of_mut!(SAVELOAD_FUNCS)).push(SaveLoadFunc {
            name: "service_incidents",
            optional: false,
            hash_default: None,
            save: Box::new(|sim, output| {
                Bincode::encode_writer(&*sim.read::<ServiceIncidents>(), output)
            }),
            load: Box::new(|sim, data| {
                sim.insert(Bincode::decode_bounded::<ServiceIncidents>(data)?);
                Ok(())
            }),
        });
    }
    use crate::souls::events::FireScenarioRules;
    register_resource_noserialize::<FireScenarioRules>();
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "fire_scenario_rules",
            optional: true,
            hash_default: None,
            save: Box::new(|sim, output| {
                Bincode::encode_writer(&*sim.read::<FireScenarioRules>(), output)
            }),
            load: Box::new(|sim, data| {
                sim.insert(Bincode::decode::<FireScenarioRules>(data)?);
                Ok(())
            }),
        });
    }
    register_resource_default::<SiteRemnants, Bincode>("site_remnants");
    register_resource_noserialize::<FireFleet>();
    register_resource_noserialize::<crate::souls::service_dispatch::FireWorkTiming>();
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "fire_fleet",
            optional: false,
            hash_default: None,
            save: Box::new(|sim, output| FireFleet::save(sim, output)),
            load: Box::new(|sim, data| {
                sim.insert(FireFleet::load(data)?);
                Ok(())
            }),
        });
    }
    // Both resources are required in saves. Their defaults read prototypes for new games.
    register_resource_noinit::<Market, Bincode>("market");
    register_resource_noinit::<EcoStats, Bincode>("ecostats");
    register_resource_default::<CityStats, Bincode>("citystats");
    register_resource_default::<MultiplayerState, Bincode>("multiplayer_state");
    register_resource_default::<RandomVehicles, Bincode>("random_vehicles");
    register_resource_default::<Map, Bincode>("map");
    register_junction_policies();
    register_mode_costs();
    register_junction_admission();
    register_driveway_traffic();
    register_property_parking();
    register_lane_scoring();
    register_land_ownership();
    register_pending_construction_cuts();
    register_resource_default::<TrainReservations, Bincode>("train_reservations");
    register_resource_noinit::<Government, Bincode>("government");
    register_zone_grid();
    register_resource_default::<crate::souls::residence::Residences, Bincode>("residences");
    register_resource_default::<crate::economy::ZoneDemand, Bincode>("zone_demand");
    register_resource_default::<crate::economy::Budget, Bincode>("budget");
    register_resource_noserialize::<ParkingManagement>();
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "pmanagement",
            optional: false,
            hash_default: None,
            save: Box::new(|sim, output| sim.read::<ParkingManagement>().save(output)),
            load: Box::new(|sim, data| {
                sim.insert(ParkingManagement::load(data)?);
                Ok(())
            }),
        });
    }
    register_resource_default::<BuildingInfos, Bincode>("binfos");
    register_resource::<GameTime, Bincode>("game_time", || GameTime::new(Tick(INITIAL_TICK)));
    unsafe {
        (*std::ptr::addr_of_mut!(SAVELOAD_FUNCS)).push(SaveLoadFunc {
            name: "fire_maintenance",
            optional: true,
            // Empty maintenance state has no hash entry (the pre-P10 tape rule).
            hash_default: Some(Vec::new()),
            save: Box::new(|sim, output| FireFleet::save_maintenance(sim, output)),
            load: Box::new(|sim, input| FireFleet::load_maintenance(sim, input)),
        });
    }
    register_transport_grid();
    register_resource_noinit::<RandProvider, Bincode>("randprovider");
    register_resource_default::<Dispatcher, Bincode>("dispatcher");
    register_replay();
    register_resource_default::<Transit, Bincode>("transit");
    register_optional_resource::<crate::map_dynamic::transit::BusRecovery>("bus_recovery");
    register_optional_resource::<crate::map::RemovedProps>("removed_props");
    register_resource_default::<TripStats, Bincode>("trip_stats");
    register_resource_default::<TransitStats, Bincode>("transit_stats");
    register_resource_default::<ProgressionState, Bincode>("progression");
    register_resource_default::<CargoBook, Bincode>("cargo_book");
    register_resource_default::<DailyEconomyMetrics, Bincode>("daily_economy_metrics");
    register_lot_layout();
    register_road_frontage();
    register_solar_purchase_rates();
    register_cargo_progress();
    register_closure_sweeps();
    register_service_demand();
    register_rail_trips();
    register_trip_origins();
    register_optional_resource::<crate::map_dynamic::transit::JourneyStats>(
        "passenger_journey_stats",
    );
    register_optional_resource::<crate::map_dynamic::transit::RailTransit>("passenger_rail");
    register_optional_resource::<crate::map_dynamic::transit::RailRefresh>(
        "passenger_rail_refresh",
    );
    register_optional_resource::<crate::map_dynamic::transit::TramTransit>("passenger_tram");
    register_wire_resource_with(
        "demography",
        crate::souls::demography::Demography::save_staged,
        crate::souls::demography::Demography::load_staged,
    );
    // Both the map and its land ownership have been restored before this entry.
    register_wire_resource_with_restore::<crate::map::districts::Districts>(
        "districts",
        |sim, districts| districts.restore(&sim.map()),
    );
    register_wire_resource::<crate::economy::goals::Goals>("goals");
    register_wire_resource::<crate::economy::income::DemandP10>("demand_p10");
    register_wire_resource::<crate::economy::goals::CityStatsP10>("citystats_p10");
    register_wire_resource_with_restore::<crate::economy::income::IncomeSnapshot>(
        "income_snapshot",
        |sim, snapshot| snapshot.restore_staged(sim),
    );
    register_wire_resource_with::<crate::economy::jobtiers::JobTiers>(
        "job_tiers",
        crate::economy::jobtiers::JobTiers::save_staged,
        |_, data| WireReader::decode(data),
    );
}

fn register_utility_water_sample() {
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "utility_water_sample",
            optional: true,
            hash_default: None,
            save: Box::new(|sim, output| {
                let flow = sim.read::<UtilityFlow>();
                // The live reader validates membership after reload on dry maps as well.
                Bincode::encode_writer(
                    &(flow.sampled_water_revision, &flow.sampled_members),
                    output,
                )
            }),
            load: Box::new(|sim, data| {
                let mut input = data;
                let revision = Bincode::decode_reader(&mut input)?;
                let members = if input.is_empty() {
                    BTreeMap::new()
                } else {
                    Bincode::decode(input)?
                };
                let mut flow = sim.write::<UtilityFlow>();
                flow.sampled_water_revision = revision;
                flow.sampled_members = members;
                Ok(())
            }),
        });
    }
}

fn register_simulation_options() {
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "simoptions",
            optional: false,
            hash_default: None,
            save: Box::new(|sim, output| {
                Bincode::encode_writer(&*sim.read::<SimulationOptions>(), output)
            }),
            load: Box::new(|sim, data| {
                let mut input = data;
                let (terrain_size, save_replay, preset, seed, starting_money_bucks, progression) =
                    Bincode::decode_reader(&mut input)?;
                let mut options = SimulationOptions {
                    terrain_size,
                    save_replay,
                    preset,
                    seed,
                    starting_money_bucks,
                    progression,
                    ..SimulationOptions::LEGACY
                };
                // Pre-SCALE 0.11.0 saves can end after the original six fields
                // or after the TILES suffix. A present ratio must decode in full.
                if !input.is_empty() {
                    (options.land_mode, options.land_recipe) = Bincode::decode_reader(&mut input)?;
                }
                if !input.is_empty() {
                    options.persons_per_agent = Bincode::decode(input)?;
                }
                sim.resources.insert(options);
                Ok(())
            }),
        });
    }
}

/// The mode-choice cost state is an optional section: saves without it load `Default`.
fn register_mode_costs() {
    use crate::map_dynamic::mode_choice::{mode_costs_update, ModeCosts, TripObserver};

    register_resource_noserialize::<TripObserver>();
    register_system_sim("mode_costs_update", mode_costs_update);
    unsafe {
        INIT_FUNCS.push(InitFunc {
            f: Box::new(|sim| sim.insert(ModeCosts::default())),
        });
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "mode_costs",
            optional: true,
            hash_default: None,
            save: Box::new(|sim, output| {
                Bincode::encode_writer(&*sim.read::<ModeCosts>(), output)
            }),
            load: Box::new(|sim, data| {
                sim.resources.insert(Bincode::decode::<ModeCosts>(data)?);
                Ok(())
            }),
        });
    }
}

fn register_junction_policies() {
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "junction_policies",
            optional: true,
            hash_default: None,
            save: Box::new(|sim, output| {
                Bincode::encode_writer(&sim.map().save_junction_policies(), output)
            }),
            load: Box::new(|sim, data| {
                sim.map_mut().load_junction_policies(Bincode::decode(data)?)
            }),
        });
    }
}

fn register_zone_grid() {
    use crate::{map::ZoneGrid, souls::growth};

    register_resource_noserialize::<ZoneGrid>();
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "zone_grid",
            optional: false,
            hash_default: None,
            save: Box::new(|sim, output| {
                Bincode::encode_writer(&*sim.read::<ZoneGrid>(), &mut *output)?;
                growth::save_progress(sim, output)
            }),
            load: Box::new(|sim, mut data| {
                sim.resources.insert(Bincode::decode_reader::<ZoneGrid>(&mut data)?);
                growth::load_progress(sim, data)
            }),
        });
    }
}

fn register_junction_admission() {
    use crate::transportation::junction_admission::JunctionAdmission;

    register_resource_noserialize::<JunctionAdmission>();
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "junction_admission",
            optional: true,
            hash_default: None,
            save: Box::new(|sim, output| {
                Bincode::encode_writer(&*sim.read::<JunctionAdmission>(), output)
            }),
            load: Box::new(|sim, data| {
                sim.insert(Bincode::decode::<JunctionAdmission>(data)?);
                Ok(())
            }),
        });
    }
}

fn register_property_parking() {
    use crate::transportation::DrivewayTraffic;
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "surface_lots",
            optional: true,
            hash_default: None,
            save: Box::new(|sim, output| Bincode::encode_writer(&sim.map().surface_lots, output)),
            load: Box::new(|sim, data| {
                let frontage = Bincode::decode(data)?;
                sim.map_mut().load_surface_lots(frontage)
            }),
        });
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "property_parking",
            optional: true,
            hash_default: None,
            save: Box::new(|sim, output| sim.read::<DrivewayTraffic>().properties.save(output)),
            load: Box::new(|sim, data| {
                sim.write::<DrivewayTraffic>().properties =
                    crate::map::building_parking::BuildingParking::load(data)?;
                Ok(())
            }),
        });
    }
}

fn register_driveway_traffic() {
    use crate::transportation::DrivewayTraffic;

    register_resource_noserialize::<DrivewayTraffic>();
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "driveway_traffic",
            optional: true, // Required by the PathPark snapshot schema in SimulationDeser.
            hash_default: None,
            save: Box::new(|sim, output| {
                // The revision counts lane-graph edits since the city was built and stamps
                // later driveway state, so a resume continues it even from an idle save.
                // Searches started after a reload record these counters, so a
                // reload must restore them even when nothing references them yet.
                let revision = sim.map().directed_route_revision();
                sim.read::<DrivewayTraffic>().save(Some(revision), output)
            }),
            load: Box::new(|sim, data| {
                let (mut traffic, revision) = DrivewayTraffic::load(data)?;
                traffic.loaded_revision = revision;
                match (traffic.is_empty(), revision) {
                    (true, None) => {}
                    (_, Some((topology, policy)))
                        if topology < u64::MAX && policy < u64::MAX =>
                    {
                        let mut map = sim.map_mut();
                        map.walking_topology_generation = topology;
                        map.driving_policy_generation = policy;
                    }
                    _ => {
                        return Err(std::io::Error::other(
                            "invalid saved driveway graph revision",
                        ))
                    }
                }
                sim.insert(traffic);
                Ok(())
            }),
        });
    }
}

fn register_lane_scoring() {
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "lane_scoring",
            optional: true,
            hash_default: None,
            save: Box::new(|sim, output| {
                Bincode::encode_writer(&sim.map().lane_scoring_pilot(), output)
            }),
            load: Box::new(|sim, data| {
                sim.map_mut().load_lane_scoring_pilot(Bincode::decode(data)?)
            }),
        });
    }
}

fn register_land_ownership() {
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "land_ownership",
            // A legacy world defaults to unrestricted. Tiled provenance still
            // requires a matching mask in the post-load validator.
            optional: true,
            hash_default: None,
            save: Box::new(|sim, output| {
                output.write_all(&crate::map::encode_land(sim.map().land_ownership())?)
            }),
            load: Box::new(|sim, data| {
                sim.map_mut()
                    .install_land_ownership(crate::map::decode_land(data)?);
                Ok(())
            }),
        });
    }
}

fn register_pending_construction_cuts() {
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "pending_construction_cuts",
            optional: true,
            hash_default: None,
            save: Box::new(|sim, output| {
                Bincode::encode_writer(&sim.map().pending_construction_cuts, output)
            }),
            load: Box::new(|sim, data| {
                let mut map = sim.map_mut();
                map.pending_construction_cuts =
                    decode_pending_cut_chunks(data, map.environment().size())?;
                Ok(())
            }),
        });
    }
}

fn decode_pending_cut_chunks(
    data: &[u8],
    (width, height): (u16, u16),
) -> std::io::Result<BTreeSet<TerrainChunkID>> {
    use std::io::{Cursor, Error, ErrorKind};
    let mut reader = Cursor::new(data);
    // The sequence length is a varint, followed by the individual chunk keys.
    let count: u64 = Bincode::decode_reader(&mut reader)?;
    let invalid = |message| Error::new(ErrorKind::InvalidData, message);
    if count > u64::from(width) * u64::from(height) {
        return Err(invalid("too many construction cut chunks"));
    }
    let mut chunks = BTreeSet::new();
    for _ in 0..count {
        let chunk: TerrainChunkID = Bincode::decode_reader(&mut reader)?;
        if chunk.0 < 0 || chunk.1 < 0 || chunk.0 as u16 >= width || chunk.1 as u16 >= height {
            return Err(invalid("invalid construction cut chunk"));
        }
        if !chunks.insert(chunk) {
            return Err(invalid("duplicate construction cut chunk"));
        }
    }
    if reader.position() != data.len() as u64 {
        return Err(invalid("trailing construction cut data"));
    }
    Ok(chunks)
}

// The layout lives on the map, which sizes lots as roads are built. A separate entry keeps the
// map encoding unchanged, and saves from before the setting load with the varied layout.
// Registered after "map" so loading overrides the decoded map's default.
fn register_lot_layout() {
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "lot_layout",
            optional: true,
            hash_default: None,
            save: Box::new(|sim, output| Bincode::encode_writer(&sim.map().lot_layout, output)),
            load: Box::new(|sim, data| {
                sim.map_mut().lot_layout = Bincode::decode(data)?;
                Ok(())
            }),
        });
    }
}

// Roads the importer left without lots. A separate entry keeps the map encoding unchanged,
// and saves from before it treat every street as frontage.
// Registered after "map" so loading overrides the decoded map's default.
fn register_road_frontage() {
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "road_frontage",
            optional: true,
            hash_default: None,
            save: Box::new(|sim, output| Bincode::encode_writer(&sim.map().no_frontage, output)),
            load: Box::new(|sim, data| {
                sim.map_mut().no_frontage = Bincode::decode(data)?;
                Ok(())
            }),
        });
    }
}

// The optional entry keeps the existing positional map and building layouts.
fn register_solar_purchase_rates() {
    use prototypes::{try_prototype, Money};

    type PaidRates = BTreeMap<crate::map::BuildingID, Money>;

    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "solar_purchase_rates",
            optional: true,
            hash_default: Some(Bincode::encode(&PaidRates::new()).unwrap()),
            save: Box::new(|sim, output| {
                let rates: PaidRates = sim
                    .map()
                    .buildings()
                    .iter()
                    .filter_map(|(id, building)| building.solar_purchase_rate.map(|rate| (id, rate)))
                    .collect();
                Bincode::encode_writer(&rates, output)
            }),
            load: Box::new(|sim, data| {
                let rates: PaidRates = Bincode::decode_bounded(data)?;
                let mut map = sim.map_mut();
                for (id, rate) in rates {
                    let building = map
                        .buildings
                        .get_mut(id)
                        .filter(|building| building.kind.is_solar_farm() && building.zone.is_some())
                        .ok_or_else(|| io::Error::other("solar purchase rate has no matching farm"))?;
                    // This resource belongs to the live registry. A recorded rate
                    // is either the registry's purchase price or zero for an authored farm.
                    let installed_rate = building
                        .kind
                        .as_goods_company()
                        .and_then(try_prototype)
                        .and_then(|proto| proto.zone.as_ref())
                        .map(|zone| zone.price_per_area);
                    if rate < Money::ZERO || (rate != Money::ZERO && Some(rate) != installed_rate) {
                        return Err(io::Error::other("invalid solar purchase rate"));
                    }
                    building.solar_purchase_rate = Some(rate);
                }
                Ok(())
            }),
        });
    }
}

// Progress and departure data of the staged closure sweep. Optional so that saves from
// before it decode with an empty sweep. Registered after "map", "cargo_book" and the world
// so that its restore check sees the closed sites and the live souls.
fn register_closure_sweeps() {
    use crate::souls::lifecycle::ClosureSweeps;

    register_resource_noserialize::<ClosureSweeps>();
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "closure_sweeps",
            optional: true,
            hash_default: None,
            save: Box::new(|sim, output| {
                Bincode::encode_writer(&*sim.read::<ClosureSweeps>(), output)
            }),
            load: Box::new(|sim, data| {
                let mut sweeps = ClosureSweeps::decode(data)?;
                sweeps.validate(sim).map_err(|reason| {
                    std::io::Error::new(std::io::ErrorKind::InvalidData, reason)
                })?;
                sweeps.restore_fresh();
                sim.write::<CargoBook>().refresh_endpoints();
                sim.insert(sweeps);
                Ok(())
            }),
        });
    }
}

fn register_service_demand() {
    use crate::services::demand::{PoliceFleet, ServiceDemand};
    use crate::services::garbage::{GarbageFleet, WasteBook};
    use crate::souls::service_dispatch::HealthFleet;

    register_resource_noserialize::<WasteBook>();
    register_resource_noserialize::<crate::health::Conditions>();
    register_resource_noserialize::<GarbageFleet>();
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "fleet_garbage",
            optional: true,
            hash_default: None,
            save: Box::new(|sim, output| sim.read::<GarbageFleet>().encode(sim, output)),
            load: Box::new(|sim, data| {
                sim.insert(GarbageFleet::decode(data)?);
                Ok(())
            }),
        });
    }
    register_resource_noserialize::<HealthFleet>();
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "fleet_health",
            optional: true,
            hash_default: None,
            save: Box::new(|sim, output| sim.read::<HealthFleet>().encode(sim, output)),
            load: Box::new(|sim, data| {
                sim.insert(HealthFleet::decode(data)?);
                Ok(())
            }),
        });
    }
    register_empty_service_fleet::<PoliceFleet>("fleet_police");
    register_resource_noserialize::<ServiceDemand>();
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "service_demand",
            optional: true,
            hash_default: None,
            save: Box::new(|sim, output| sim.read::<ServiceDemand>().encode(sim, output)),
            load: Box::new(|sim, data| {
                sim.insert(ServiceDemand::decode(data, sim)?);
                Ok(())
            }),
        });
    }
}

fn register_empty_service_fleet<T>(name: &'static str)
where
    T: Default + Send + Sync + 'static,
{
    register_resource_noserialize::<T>();
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name,
            optional: true,
            hash_default: None,
            save: Box::new(|_, output| Bincode::encode_writer(&0usize, output)),
            load: Box::new(|_, data| {
                // A zero-length station table is the only fleet state in this part.
                let count = Bincode::decode_bounded::<usize>(data)?;
                if count != 0 {
                    return Err(std::io::Error::new(std::io::ErrorKind::InvalidData,
                        "uncommissioned fleet must have an empty station table"));
                }
                Ok(())
            }),
        });
    }
}

// Stall timers of loaded trucks. A separate entry keeps the cargo book encoding unchanged,
// and saves from before it restart the timers at load.
// Registered after "cargo_book" so loading overrides the decoded book's default.
fn register_cargo_progress() {
    use crate::economy::cargo::{FreightSnapshotTail, FreightTrace};

    register_resource_noserialize::<FreightTrace>();
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "cargo_progress",
            optional: true,
            hash_default: None,
            save: Box::new(|sim, output| {
                Bincode::encode_writer(&sim.read::<CargoBook>().progress, &mut *output)?;
                let trace = sim.read::<FreightTrace>();
                let has_trains = !sim.world().trains.is_empty();
                let book = sim.read::<CargoBook>();
                if !trace.is_pristine() || has_trains || book.has_progress_tail() {
                    Bincode::encode_writer(&*trace, &mut *output)?;
                    Bincode::encode_writer(
                        &FreightSnapshotTail {
                            version: 1,
                            legacy_exports: trace.legacy_export_balances(sim.world()),
                            dispatch_retries: trace.dispatch_retries.clone(),
                        },
                        &mut *output,
                    )?;
                    if book.has_progress_tail() {
                        book.save_progress_tail(output)?;
                    }
                }
                Ok(())
            }),
            load: Box::new(|sim, data| {
                let mut input = data;
                sim.write::<CargoBook>().progress = Bincode::decode_reader(&mut input)?;
                if !input.is_empty() {
                    let mut trace = FreightTrace::decode(&mut input)?;
                    if !input.is_empty() {
                        let FreightSnapshotTail {
                            version,
                            legacy_exports,
                            dispatch_retries,
                        } = Bincode::decode_reader(&mut input)?;
                        if version != 1u8 {
                            return Err(std::io::Error::new(
                                std::io::ErrorKind::InvalidData,
                                "invalid rail footprint marker",
                            ));
                        }
                        trace.measured_rail = true;
                        trace.saved_legacy_exports = Some(legacy_exports);
                        trace.dispatch_retries = dispatch_retries;
                        if !input.is_empty() {
                            sim.write::<CargoBook>().restore_progress_tail(input)?;
                        }
                    }
                    trace.rebuild_indexes().map_err(|message| {
                        std::io::Error::new(std::io::ErrorKind::InvalidData, message)
                    })?;
                    sim.resources.insert(trace);
                }
                Ok(())
            }),
        });
    }
}

// Preserve inspector trip origins and the optional pre-P8 inspector save data.
fn register_rail_trips() {
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "rail_trips",
            optional: true,
            hash_default: None,
            save: Box::new(|sim, output| {
                let trips: BTreeMap<_, _> = sim.world().freight_stations.iter()
                    .filter(|(_, station)| !station.f.rail_trips.is_empty())
                    .map(|(id, station)| (id, &station.f.rail_trips))
                    .collect();
                Bincode::encode_writer(&trips, output)
            }),
            load: Box::new(|sim, data| {
                let trips: BTreeMap<FreightStationID, RailTrips> = Bincode::decode(data)?;
                for (id, mut trips) in trips {
                    if let Some(station) = sim.world.freight_stations.get_mut(id) {
                        if !trips.discard_legacy_waiting_items(station.f.waiting_cargo) {
                            return Err(io::Error::new(
                                io::ErrorKind::InvalidData,
                                format!("Itemized waiting cargo exceeds waiting cargo at {id:?}"),
                            ));
                        }
                        station.f.rail_trips = trips;
                    }
                }
                Ok(())
            }),
        });
    }
}

// Keep the positional Bincode encoding of Router compatible with existing saves.
fn register_trip_origins() {
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "trip_origins",
            optional: true,
            hash_default: None,
            save: Box::new(|sim, output| {
                let origins: BTreeMap<_, _> = sim
                    .world()
                    .humans
                    .iter()
                    .filter_map(|(id, human)| Some((id, human.router.trip_origin()?)))
                    .collect();
                Bincode::encode_writer(&origins, output)
            }),
            load: Box::new(|sim, data| {
                let origins: BTreeMap<HumanID, Destination> = Bincode::decode(data)?;
                for (id, origin) in origins {
                    sim.world
                        .edit_human(id, |human| human.router.restore_trip_origin(origin));
                }
                Ok(())
            }),
        });
    }
}

fn register_replay() {
    // SAFETY: Resource registration runs once, before any simulation uses it.
    unsafe {
        (*std::ptr::addr_of_mut!(INIT_FUNCS)).push(InitFunc {
            f: Box::new(|sim| sim.insert(Replay::default())),
        });
        (*std::ptr::addr_of_mut!(SAVELOAD_FUNCS)).push(SaveLoadFunc {
            name: ReplayJson::RESOURCE_NAME,
            optional: false,
            hash_default: None,
            save: Box::new(|sim, output| {
                ReplayJson::encode_writer(&*sim.read::<Replay>(), output)
            }),
            load: Box::new(|sim, data| {
                sim.insert(ReplayJson::decode_snapshot(data)?);
                Ok(())
            }),
        });
    }
}

// Match flat_spatial::Grid's Bincode layout while ordering the storage cells by
// coordinate. Cell contents and the slot map keep their original order and handles.
#[derive(Serialize, Deserialize)]
struct SavedTransportGrid {
    storage: SavedTransportCells,
    objects: GridObjects<TransportState, Vec2>,
    to_relocate: Vec<CellObject<Vec2>>,
    _phantom: PhantomData<Vec2>,
}

#[derive(Serialize, Deserialize)]
struct SavedTransportCells {
    cell_size: i32,
    cells: BTreeMap<CellIdx, GridCell<Vec2>>,
}

fn register_transport_grid() {
    unsafe {
        INIT_FUNCS.push(InitFunc {
            f: Box::new(|sim| sim.insert(TransportGrid::new(100))),
        });
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name: "transport_grid",
            optional: false,
            hash_default: None,
            save: Box::new(|sim, output| {
                let mut data = crate::SlotBuffer::new(output.remaining());
                Bincode::encode_writer(&*sim.read::<TransportGrid>(), &mut data)?;
                let sorted: SavedTransportGrid = Bincode::decode(&data.bytes)?;
                drop(data);
                Bincode::encode_writer(&sorted, output)
            }),
            load: Box::new(|sim, data| {
                sim.insert(Bincode::decode::<TransportGrid>(data)?);
                Ok(())
            }),
        });
    }
}

pub struct InitFunc {
    pub f: Box<dyn Fn(&mut Simulation) + 'static>,
}

pub(crate) struct SaveLoadFunc {
    pub name: &'static str,
    /// Saves without this entry keep the value set by the init functions.
    pub optional: bool,
    /// Optional resources introduced by the P10 spine have no hash entry in
    /// their default state so stock simulations retain the parent hash map.
    hash_default: Option<Vec<u8>>,
    pub save: Box<dyn Fn(&Simulation, &mut crate::SlotBuffer) -> io::Result<()> + 'static>,
    pub load: Box<dyn Fn(&mut Simulation, &[u8]) -> std::io::Result<()> + 'static>,
}

impl SaveLoadFunc {
    pub fn hash(&self, sim: &Simulation) -> Option<u64> {
        let bytes = self.encode(sim);
        (self.hash_default.as_deref() != Some(bytes.as_slice()))
            .then(|| common::hash_u64(bytes.as_slice()))
    }

    pub fn encode(&self, sim: &Simulation) -> Vec<u8> {
        let mut output = crate::SlotBuffer::new(usize::MAX);
        if self.name == "zone_grid" {
            // Checkpoints include the deferred pass, while the snapshot also
            // carries the derived tree inventory used to resume its work.
            Bincode::encode_writer(&*sim.read::<crate::map::ZoneGrid>(), &mut output).unwrap();
            crate::souls::growth::checkpoint_progress(sim, &mut output).unwrap();
        } else {
            (self.save)(sim, &mut output).unwrap();
        }
        output.bytes
    }
}

pub(crate) enum GSystem {
    Ordinary(Box<dyn Fn() -> Box<dyn RunnableSystem>>),
    Kernel(&'static str, KernelFn),
}

impl GSystem {
    pub(crate) fn add_to(&self, schedule: &mut SeqSchedule) {
        match self {
            Self::Ordinary(factory) => {
                schedule.add_system(factory());
            }
            Self::Kernel(name, run) => schedule.add_kernel(name, *run),
        }
    }
}

pub(crate) static mut INIT_FUNCS: Vec<InitFunc> = Vec::new();
pub(crate) static mut SAVELOAD_FUNCS: Vec<SaveLoadFunc> = Vec::new();
pub(crate) static mut GSYSTEMS: Vec<GSystem> = Vec::new();

/*fn register_init(s: fn(&mut World, &mut Resources)) {
    unsafe {
        INIT_FUNCS.push(InitFunc {
            f: Box::new(move |sim| s(&mut sim.world, &mut sim.resources)),
        });
    }
}*/

fn register_system(name: &'static str, s: fn(&mut World, &mut Resources)) {
    unsafe {
        GSYSTEMS.push(GSystem::Ordinary(Box::new(move || {
            Box::new(utils::scheduler::RunnableFn {
                f: move |sim| s(&mut sim.world, &mut sim.resources),
                name,
            })
        })));
    }
}

fn register_system_sim(name: &'static str, s: fn(&mut Simulation)) {
    unsafe {
        GSYSTEMS.push(GSystem::Ordinary(Box::new(move || {
            Box::new(utils::scheduler::RunnableFn { f: s, name })
        })));
    }
}

fn register_kernel(name: &'static str, run: KernelFn) {
    unsafe {
        GSYSTEMS.push(GSystem::Kernel(name, run));
    }
}

fn register_optional_resource<T: 'static + Default + Send + Sync + Serialize + DeserializeOwned>(
    name: &'static str,
) {
    unsafe {
        INIT_FUNCS.push(InitFunc {
            f: Box::new(|sim| sim.insert(T::default())),
        });
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name,
            optional: true,
            hash_default: None,
            save: Box::new(|sim, output| Bincode::encode_writer(&*sim.read::<T>(), output)),
            load: Box::new(|sim, data| {
                sim.resources.insert(Bincode::decode::<T>(data)?);
                Ok(())
            }),
        });
    }
}

fn register_wire_resource<T: 'static + Default + Send + Sync + Serialize + WireDecode>(
    name: &'static str,
) {
    register_wire_resource_with_restore::<T>(name, |_, _| Ok(()));
}

fn register_wire_resource_with_restore<
    T: 'static + Default + Send + Sync + Serialize + WireDecode,
>(
    name: &'static str,
    restore: fn(&Simulation, &mut T) -> io::Result<()>,
) {
    register_wire_resource_with::<T>(
        name,
        |sim, output| Bincode::encode_writer(&*sim.read::<T>(), output),
        move |sim, data| {
            let mut resource = WireReader::decode::<T>(data)?;
            restore(sim, &mut resource)?;
            Ok(resource)
        },
    );
}

fn register_wire_resource_with<T: 'static + Default + Send + Sync + Serialize>(
    name: &'static str,
    save: fn(&Simulation, &mut crate::SlotBuffer) -> io::Result<()>,
    decode: impl Fn(&Simulation, &[u8]) -> io::Result<T> + 'static,
) {
    register_resource_noserialize::<T>();
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name,
            optional: false,
            hash_default: Some(Bincode::encode(&T::default()).unwrap()),
            save: Box::new(save),
            load: Box::new(move |sim, data| {
                let value = decode(sim, data)?;
                sim.resources.insert(value);
                Ok(())
            }),
        });
    }
}

fn register_resource_noserialize<T: 'static + Default + Send + Sync>() {
    unsafe {
        INIT_FUNCS.push(InitFunc {
            f: Box::new(|uiw| uiw.insert(T::default())),
        });
    }
}

fn register_resource_default<
    T: 'static + Send + Sync + Serialize + DeserializeOwned + Default,
    E: Encoder,
>(
    name: &'static str,
) {
    register_resource::<T, E>(name, T::default);
}

fn register_resource<T: 'static + Send + Sync + Serialize + DeserializeOwned, E: Encoder>(
    name: &'static str,
    initializer: impl Fn() -> T + 'static,
) {
    unsafe {
        INIT_FUNCS.push(InitFunc {
            f: Box::new(move |uiw| uiw.insert(initializer())),
        });
        register_resource_noinit::<T, E>(name);
    }
}

fn register_resource_noinit<T: 'static + Send + Sync + Serialize + DeserializeOwned, E: Encoder>(
    name: &'static str,
) {
    unsafe {
        SAVELOAD_FUNCS.push(SaveLoadFunc {
            name,
            optional: false,
            hash_default: None,
            save: Box::new(move |sim, output| E::encode_writer(&*sim.read::<T>(), output)),
            load: Box::new(move |sim, data| {
                sim.resources.insert(E::decode::<T>(data)?);
                Ok(())
            }),
        });
    }
}

#[cfg(test)]
#[path = "tests/p10_spine.rs"]
mod p10_spine;
