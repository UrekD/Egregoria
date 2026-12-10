use geom::{vec2, vec3, Vec2, OBB};
use prototypes::{BuildingGen, GoodsCompanyID, TICKS_PER_DAY, TICKS_PER_HOUR, TICKS_PER_MINUTE};
use simulation::economy::jobtiers::migrate_filled_jobs;
use simulation::garbage::ServiceTripPhase;
use simulation::garbage::{elapsed_ticks, GarbageFleet, WasteBook, WasteLedger, UNLOAD_TIMEOUT};
use simulation::map::{BuildingID, BuildingKind, LanePatternBuilder, Map, ProjectFilter, RoadID};
use simulation::map_dynamic::BuildingInfos;
use simulation::souls::desire::{Work, WorkKind};
use simulation::souls::goods_company::company_soul;
use simulation::souls::human::spawn_human;
use simulation::souls::residence::on_house_built;
use simulation::transportation::Location;
use simulation::world_command::WorldCommand;
use simulation::{Simulation, SimulationOptions, SnapshotRevision, SoulID};

use crate::{Scenario, ScenarioCtx};

const FIXTURE_SEED: u64 = 21;

const OPTIONS: SimulationOptions = SimulationOptions {
    terrain_size: 1,
    save_replay: false,
    ..SimulationOptions::LEGACY
};

pub const CORRIDOR: (Scenario, SimulationOptions) = (
    Scenario {
        name: "p9_garbage_corridor",
        run: run_corridor,
    },
    OPTIONS,
);
pub const DEPOT_FULL: (Scenario, SimulationOptions) = (
    Scenario {
        name: "p9_garbage_depot_full",
        run: run_depot_full,
    },
    OPTIONS,
);

struct Town {
    depots: Vec<BuildingID>,
    power_road: RoadID,
    generator: BuildingID,
}

fn power(sim: &mut Simulation, road: RoadID) -> Result<BuildingID, String> {
    let solar = GoodsCompanyID::new("solar-panel");
    let site = sim
        .write::<Map>()
        .build_special_building(
            &OBB::new(vec2(378.0, 187.0), Vec2::Y, 20.0, 20.0),
            BuildingKind::GoodsCompany(solar),
            BuildingGen::NoWalkway {
                door_pos: Vec2::ZERO,
            },
            None,
            Some(road),
        )
        .ok_or("could not place generator")?;
    company_soul(sim, site, solar).ok_or("could not start generator operator")?;
    Ok(site)
}

fn prepare(ctx: &mut ScenarioCtx, depots: &[f32]) -> Result<Town, String> {
    ctx.sim = Simulation::new_authored_flat(OPTIONS.terrain_size, FIXTURE_SEED)
        .map_err(|error| error.to_string())?;
    // Pin staffing and population for the design-load comparison. Keep the
    // regular electricity, traffic physics and service scheduling systems.
    ctx.retain_systems(|name| {
        matches!(
            name,
            "electricity_flow_system"
                | "refresh_electricity_flow_system"
                | "vehicle_decision_system"
                | "vehicle_state_update_system"
                | "transport_grid_synchronize"
                | "routing_changed_system"
                | "routing_update_system"
                | "itinerary_update"
                | "road_throughput_update"
                | "budget_update"
                | "service_demand_update"
                | "garbage_update"
                | "update_map"
        )
    });
    let roads = {
        let mut map = ctx.sim.write::<Map>();
        let pattern = LanePatternBuilder::default().build();
        let mut roads = Vec::new();
        let loop_points = [
            vec3(70.0, 95.0, 0.0),
            vec3(420.0, 95.0, 0.0),
            vec3(420.0, 280.0, 0.0),
            vec3(70.0, 280.0, 0.0),
            vec3(70.0, 95.0, 0.0),
        ];
        for pair in loop_points.windows(2) {
            let from = map.project(pair[0], 0.0, ProjectFilter::ALL);
            let to = map.project(pair[1], 0.0, ProjectFilter::ALL);
            roads.push(
                map.try_connect(from, to, None, &pattern)
                    .map_err(|error| format!("{error:?}"))?
                    .road,
            );
        }
        roads
    };
    let generator = power(&mut ctx.sim, roads[1])?;
    let garage = GoodsCompanyID::new("garbage-depot");
    let mut sites = Vec::new();
    for &x in depots {
        let pos = OBB::new(vec2(x, 127.0), Vec2::Y, 20.0, 20.0);
        ctx.sim
            .apply_commands([&WorldCommand::MapBuildSpecialBuilding {
                pos,
                kind: BuildingKind::GoodsCompany(garage),
                gen: BuildingGen::NoWalkway {
                    door_pos: vec2(0.0, -9.0),
                },
                zone: None,
                connected_road: Some(roads[0]),
            }]);
        let site = ctx
            .sim
            .map()
            .buildings()
            .values()
            .find(|building| {
                building.kind == BuildingKind::GoodsCompany(garage)
                    && building.obb.corners == pos.corners
            })
            .ok_or("could not place depot")?
            .id;
        if ctx.sim.read::<GarbageFleet>().depot(site).is_none() {
            return Err(format!("could not commission depot at {x}"));
        }
        let Some(SoulID::GoodsCompany(operator)) = company_soul(&mut ctx.sim, site, garage) else {
            return Err("could not start depot operator".into());
        };
        sites.push((site, operator));
    }

    let mut residents = Vec::new();
    for x in [110.0, 148.0, 186.0, 224.0, 262.0, 300.0, 338.0, 376.0] {
        let house = ctx
            .sim
            .write::<Map>()
            .build_special_building(
                &OBB::new(vec2(x, 249.0), Vec2::Y, 20.0, 20.0),
                BuildingKind::House,
                BuildingGen::NoWalkway {
                    door_pos: vec2(0.0, 9.0),
                },
                None,
                Some(roads[2]),
            )
            .ok_or("could not place the corridor home")?;
        ctx.sim.write::<BuildingInfos>().insert(house);
        on_house_built(&ctx.sim, house);
        while let Some(person) = spawn_human(&mut ctx.sim, house) {
            residents.push(person);
        }
    }
    if residents.len() < sites.len() * 6 {
        return Err("the corridor has too few residents to staff its depots".into());
    }
    for (index, &(site, operator)) in sites.iter().enumerate() {
        let crew = &residents[index * 6..][..6];
        let world = ctx.sim.world_mut_unchecked();
        for &person in crew {
            world.edit_human(person, |human| {
                human.location = Location::Building(site);
                human.work = Some(Work::new(site, WorkKind::Worker, 0.0));
            });
        }
        world.companies[operator].workers.0 = crew.to_vec();
    }
    migrate_filled_jobs(&ctx.sim);
    Ok(Town {
        depots: sites.into_iter().map(|(site, _)| site).collect(),
        power_road: roads[1],
        generator,
    })
}

fn ledger(sim: &Simulation) -> Result<WasteLedger, String> {
    let ledger = sim.read::<WasteBook>().ledger(&sim.read::<GarbageFleet>());
    if !ledger.is_balanced() {
        return Err(format!("unbalanced ledger {ledger:?}"));
    }
    Ok(ledger)
}

fn p95(ages: &mut [u64]) -> u64 {
    ages.sort_unstable();
    let rank = (ages.len() * 95).div_ceil(100);
    rank.checked_sub(1).map_or(0, |index| ages[index])
}

struct CorridorDemand {
    pending_age_p95: u64,
    oldest_pending: u64,
}

fn report_corridor(stage: &str, sim: &Simulation, balance: WasteLedger) -> CorridorDemand {
    let waste = sim.read::<WasteBook>();
    let now = elapsed_ticks(sim);
    let mut pending = Vec::new();
    let mut completed = Vec::new();
    for (_, pile) in waste.sites() {
        pending.extend(
            pile.request
                .map(|request| now.saturating_sub(request.overdue_since)),
        );
        completed.extend(pile.last_pickup_delay);
    }
    let pending_age_p95 = p95(&mut pending);
    let pickup_delay_p95 = p95(&mut completed);
    let oldest_pending = pending.last().copied().unwrap_or(0);
    eprintln!(
        "garbage {stage}, population {}, sites {}, pending {}, pending age p95 {pending_age_p95}, oldest pending {oldest_pending}, last pickup delay p95 {pickup_delay_p95}, pickups {}, missed {}, ledger {balance:?}",
        sim.population_scale().persons(sim.world().humans.len()), waste.sites().count(),
        pending.len(), waste.counters.pickups, waste.counters.missed_pickups,
    );
    CorridorDemand {
        pending_age_p95,
        oldest_pending,
    }
}

fn reopen(sim: &Simulation) -> Result<Simulation, String> {
    let bytes = sim
        .encode_slot(SnapshotRevision::new(1))
        .map_err(|error| error.to_string())?
        .into_snapshot_bytes();
    let reopened = Simulation::load_compressed_snapshot(&bytes, 256 * 1024 * 1024)
        .map_err(|error| error.to_string())?;
    if reopened.hashes() != sim.hashes() {
        return Err("garbage state changed after reopening the slot".into());
    }
    Ok(reopened)
}

fn contested_dwell(sim: &Simulation, depots: &[BuildingID]) -> Option<BuildingID> {
    let fleet = sim.read::<GarbageFleet>();
    if fleet.contested_assignments() == 0 {
        return None;
    }
    let waste = sim.read::<WasteBook>();
    depots.iter().find_map(|&depot| {
        fleet.depot(depot)?.vehicles().find_map(|(_, truck, trip)| {
            let trip = trip.filter(|trip| trip.phase == ServiceTripPhase::Servicing)?;
            let stop = trip.stops().nth(usize::from(trip.next_stop))?;
            (waste.stop_claim(stop.site) == Some(stop) && stop.vehicle == truck)
                .then_some(stop.site)
        })
    })
}

fn check_dwell_removal(ctx: &ScenarioCtx, site: BuildingID) -> Result<(), String> {
    // Fork the live dwell so the deliberately lost pile stays out of the throughput window.
    let mut branch = ScenarioCtx::from_sim(reopen(&ctx.sim)?);
    let waste = branch.sim.read::<WasteBook>();
    let claim = *waste
        .stop_claim(site)
        .ok_or("missing claim at live dwell")?;
    let units = u128::from(
        waste
            .site(site)
            .ok_or("missing pile at live dwell")?
            .units_q8,
    );
    let losses = waste.counters;
    drop(waste);
    branch.remove_fixture_site(site)?;
    let resumed = reopen(&branch.sim)?;
    let waste = resumed.read::<WasteBook>();
    let fleet = resumed.read::<GarbageFleet>();
    let trip = fleet
        .depot(claim.depot)
        .ok_or("depot lost during stop removal")?
        .vehicles()
        .find(|(_, vehicle, _)| *vehicle == claim.vehicle)
        .and_then(|(_, _, trip)| trip)
        .ok_or("truck lost during stop removal")?;
    if waste.stop_claim(site).is_some()
        || waste.site(site).is_some()
        || trip.phase != ServiceTripPhase::Returning
        || waste.counters.stop_loss_q8 != losses.stop_loss_q8 + units
        || waste.counters.truck_loss_q8 != losses.truck_loss_q8
        || !waste.ledger(&fleet).is_balanced()
    {
        return Err(
            "removing a stop during dwell did not settle its pile and release the claim".into(),
        );
    }
    eprintln!(
        "garbage contested assignments {}, live dwell removal settled {units} Q8",
        fleet.contested_assignments()
    );
    Ok(())
}

fn run_corridor(ctx: &mut ScenarioCtx) -> Result<(), String> {
    const OUTAGE_START: u64 = TICKS_PER_DAY + 14 * TICKS_PER_HOUR;
    const OUTAGE_LENGTH: u64 = 4 * TICKS_PER_HOUR;
    let town = prepare(ctx, &[153.0, 292.0])?;
    let start = elapsed_ticks(&ctx.sim);
    let mut exercised_dwell = false;
    while elapsed_ticks(&ctx.sim) - start < OUTAGE_START {
        if let Some(site) = contested_dwell(&ctx.sim, &town.depots) {
            check_dwell_removal(ctx, site)?;
            exercised_dwell = true;
            break;
        }
        ctx.run_ticks(TICKS_PER_MINUTE / 10);
    }
    if !exercised_dwell {
        return Err("corridor never observed a contested assignment followed by live dwell".into());
    }
    ctx.run_ticks(OUTAGE_START - (elapsed_ticks(&ctx.sim) - start));
    let initial = ledger(&ctx.sim)?;
    report_corridor("before outage", &ctx.sim, initial);
    ctx.sample("garbage_before_outage");
    ctx.remove_fixture_site(town.generator)?;
    ctx.run_ticks(OUTAGE_LENGTH);
    let outage = ledger(&ctx.sim)?;
    let outage_demand = report_corridor("outage", &ctx.sim, outage);
    ctx.sample("garbage_outage");
    power(&mut ctx.sim, town.power_road)?;
    ctx.run_ticks(2 * TICKS_PER_DAY - OUTAGE_START - OUTAGE_LENGTH);
    let mut final_ledger = ledger(&ctx.sim)?;
    // Give residual piles one collection interval to reach the pickup threshold.
    for _ in 0..TICKS_PER_DAY / TICKS_PER_HOUR {
        if (final_ledger.processed_q8 + final_ledger.stored_q8) * 100
            >= final_ledger.produced_q8 * 90
        {
            break;
        }
        ctx.run_ticks(TICKS_PER_HOUR);
        final_ledger = ledger(&ctx.sim)?;
    }
    let accounted = final_ledger.processed_q8 + final_ledger.stored_q8;
    let restored = report_corridor("restored", &ctx.sim, final_ledger);
    if initial.produced_q8 == 0
        || outage.on_site_q8 <= initial.on_site_q8
        || final_ledger.on_site_q8 >= outage.on_site_q8
        || restored.pending_age_p95 >= outage_demand.pending_age_p95
        || restored.oldest_pending >= outage_demand.oldest_pending
    {
        return Err(format!(
            "outage and recovery did not build and clear a backlog, {initial:?} -> {outage:?} -> {final_ledger:?}"
        ));
    }
    if accounted * 100 < final_ledger.produced_q8 * 90 {
        return Err(format!(
            "less than 90% of two days' waste processed or stored, {final_ledger:?}"
        ));
    }
    ctx.sample("garbage_corridor_drained");
    Ok(())
}

fn trip(sim: &Simulation, depot: BuildingID) -> Option<(ServiceTripPhase, u64)> {
    sim.read::<GarbageFleet>()
        .depot(depot)?
        .vehicles()
        .find_map(|(_, _, trip)| {
            let trip = trip?;
            Some((trip.phase, trip.onboard_q8))
        })
}

fn run_depot_full(ctx: &mut ScenarioCtx) -> Result<(), String> {
    let town = prepare(ctx, &[220.0])?;
    let depot = town.depots[0];
    for _ in 0..TICKS_PER_DAY / TICKS_PER_MINUTE {
        if matches!(trip(&ctx.sim, depot), Some((ServiceTripPhase::Returning, load)) if load > 256)
        {
            break;
        }
        ctx.run_ticks(TICKS_PER_MINUTE);
    }
    let Some((ServiceTripPhase::Returning, cargo)) = trip(&ctx.sim, depot) else {
        let balance = ledger(&ctx.sim)?;
        let blocker = ctx.sim.read::<GarbageFleet>().blocker(depot);
        return Err(format!(
            "a loaded truck never started its return trip, {blocker:?}, {balance:?}"
        ));
    };
    simulation::garbage::seed_fixture_storage(&ctx.sim, depot, 200 * 256 - cargo / 2)
        .map_err(str::to_string)?;
    ctx.remove_fixture_site(town.generator)?;
    ctx.run_ticks(1);
    ctx.sim = reopen(&ctx.sim)?;
    ctx.sample("garbage_reload_with_cargo");
    ctx.run_ticks(UNLOAD_TIMEOUT + 60 * TICKS_PER_MINUTE);
    let fleet = ctx.sim.read::<GarbageFleet>();
    let record = fleet.depot(depot).ok_or("depot disappeared")?;
    if record.stored_q8() != 200 * 256
        || record.overflow_lost_q8() != u128::from(cargo - cargo / 2)
        || record.unload_timeouts != 1
        || trip(&ctx.sim, depot).is_some()
    {
        return Err(
            "paused full depot did not accept a partial load and release the truck on timeout"
                .into(),
        );
    }
    drop(fleet);
    ledger(&ctx.sim)?;
    ctx.sample("garbage_unload_timeout");
    Ok(())
}
