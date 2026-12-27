use geom::vec2;
use prototypes::{Tick, TICKS_PER_MINUTE};
use simulation::economy::Government;
use simulation::map::BuildingKind;
use simulation::souls::demolition::{demolition_quote, demolition_status, SiteRemnantCause};
use simulation::souls::events::{fire_incident, offer_fixture_fire, ServiceIncidents};
use simulation::world_command::WorldCommand;
use simulation::{Simulation, SimulationOptions, SimulationReplayLoader, SnapshotRevision};

use crate::builders::{fill_houses, grant_money, grid_city, place_company};
use crate::{Scenario, ScenarioCtx};

const OPTIONS: SimulationOptions = SimulationOptions {
    terrain_size: 1,
    save_replay: false,
    ..SimulationOptions::LEGACY
};

pub const RUINS: (Scenario, SimulationOptions) = (
    Scenario {
        name: "p9_ruins",
        run: run_ruins,
    },
    OPTIONS,
);

pub const RESUME: (Scenario, SimulationOptions) = (
    Scenario {
        name: "p9_fire_resume",
        run: run_resume,
    },
    OPTIONS,
);

// These fixtures retain the accepted fire and closure checkpoint schedule.
fn fire_only(name: &str) -> bool {
    !matches!(
        name,
        "service_demand_update" | "garbage_update" | "health_update"
    )
}

fn retain_fire_systems(ctx: &mut ScenarioCtx) {
    ctx.retain_systems(fire_only);
}

fn fire_context(sim: Simulation) -> ScenarioCtx {
    let mut ctx = ScenarioCtx::from_sim(sim);
    retain_fire_systems(&mut ctx);
    ctx
}

fn fire_schedule() -> simulation::utils::scheduler::SeqSchedule {
    let mut schedule = Simulation::schedule();
    schedule.retain_systems(fire_only);
    schedule
}

fn run_ruins(ctx: &mut ScenarioCtx) -> Result<(), String> {
    ctx.retain_systems(|name| !matches!(name, "service_demand_update" | "garbage_update"));
    grid_city(ctx, vec2(150.0, 150.0), 2, 2, 160.0);
    let house = *fill_houses(ctx, 1).first().ok_or("missing fixture house")?;
    let center = ctx.sim.map().get(house).unwrap().obb.center();
    let lot_count = ctx.sim.map().lots().len();
    if !offer_fixture_fire(&ctx.sim, house) {
        return Err("fixture fire rejected".into());
    }
    ctx.run_ticks(85 * TICKS_PER_MINUTE + 1);
    let city = &ctx.sim;
    if city.map().get(house).map(|building| building.kind) != Some(BuildingKind::SiteRemnant)
        || demolition_status(city, house).map(|status| status.cause) != Some(SiteRemnantCause::Fire)
        || city.map().lots().len() != lot_count
        || city.map().ruin_land_value_penalty(center) <= 0.0
    {
        return Err(
            "an untreated incident must leave an occupied ruin and lower land value".into(),
        );
    }
    let quote = demolition_quote(city, house)
        .map_err(|e| format!("{e:?}"))?
        .quote;
    let command = WorldCommand::MapStartDemolition { site: house, quote };
    let balance = city.read::<Government>().money;
    ctx.sim.apply_commands([&command, &command]);
    if ctx.sim.read::<Government>().money != balance - quote.price {
        return Err("a repeated demolition command should charge once".into());
    }
    ctx.run_ticks(u64::from(quote.minutes) * TICKS_PER_MINUTE - 1);
    if ctx.sim.map().get(house).is_none() {
        return Err("site was cleared before paid work finished".into());
    }
    ctx.run_ticks(1);
    if ctx.sim.map().get(house).is_some()
        || ctx.sim.map().ruin_land_value_penalty(center) != 0.0
        || ctx.sim.map().lots().len() != lot_count + 1
    {
        return Err("paid clearance did not restore available land and frontage".into());
    }
    ctx.sample("cleared");
    Ok(())
}

fn run_resume(ctx: &mut ScenarioCtx) -> Result<(), String> {
    retain_fire_systems(ctx);
    grid_city(ctx, vec2(150.0, 150.0), 2, 2, 160.0);
    let site = *fill_houses(ctx, 1).first().ok_or("missing fixture house")?;
    if !offer_fixture_fire(&ctx.sim, site)
        || ctx.sim.read::<ServiceIncidents>().pending_count() != 1
    {
        return Err("fixture must save a pending fire".into());
    }
    let mut pending = fire_context(round_trip(&ctx.sim)?);
    pending.run_ticks(1);
    ctx.run_ticks(1);
    if pending.sim.hashes() != ctx.sim.hashes() || fire_incident(&ctx.sim, site).is_none() {
        return Err("pending offer changed across resume".into());
    }

    let quote = demolition_quote(&ctx.sim, site)
        .map_err(|e| format!("{e:?}"))?
        .quote;
    let commands = [WorldCommand::MapStartDemolition { site, quote }];
    let mut replayed = round_trip(&ctx.sim)?;
    let mut resumed = fire_context(round_trip(&ctx.sim)?);
    let origin = Tick(ctx.sim.get_tick());
    let steps = (90 + u64::from(quote.minutes)) * TICKS_PER_MINUTE;
    let mut replay = SimulationReplayLoader::checkpoint_playback(
        origin,
        SnapshotRevision::new(1),
        steps,
        [(0, false, &commands[..])],
    )
    .map_err(|e| e.to_string())?;
    ctx.sim.apply_commands(&commands);
    resumed.sim.apply_commands(&commands);
    ctx.run_ticks(steps);
    resumed.run_ticks(steps);
    let mut schedule = fire_schedule();
    while !replay.advance_tick(&mut replayed, &mut schedule) {}
    let expected = ctx.sim.hashes();
    for (arm, city) in [("resume", &resumed.sim), ("replay", &replayed)] {
        let actual = city.hashes();
        if let Some(resource) = expected.keys().find(|&name| expected[name] != actual[name]) {
            return Err(format!(
                "{arm} changed {resource} at tick {} (expected tick {})",
                city.get_tick(),
                ctx.sim.get_tick()
            ));
        }
    }
    if ctx.sim.map().get(site).is_some() {
        return Err("clearance never finished".into());
    }
    ctx.sample("resumed_and_replayed");
    resume_response()?;
    Ok(())
}

fn round_trip(sim: &Simulation) -> Result<Simulation, String> {
    let bytes = sim
        .encode_slot(SnapshotRevision::new(1))
        .map_err(|e| e.to_string())?
        .into_snapshot_bytes();
    Simulation::load_compressed_snapshot(&bytes, 256 * 1024 * 1024).map_err(|e| e.to_string())
}

pub const RESPONSE: (Scenario, SimulationOptions) = (
    Scenario {
        name: "p9_fire_response",
        run: run_response,
    },
    SimulationOptions {
        terrain_size: 2,
        ..OPTIONS
    },
);

pub const REPAIR: (Scenario, SimulationOptions) = (
    Scenario {
        name: "p9_fire_repair",
        run: run_repair,
    },
    RESPONSE.1,
);

struct ResponseDistrict {
    station: simulation::map::BuildingID,
    target: simulation::map::BuildingID,
    spare_target: simulation::map::BuildingID,
    staff: Vec<simulation::HumanID>,
    return_road: simulation::map::RoadID,
    return_endpoints: [geom::Vec3; 2],
    pattern: simulation::map::LanePattern,
}

fn response_district(
    ctx: &mut ScenarioCtx,
    origin: geom::Vec2,
    station_x: f32,
    one_way: bool,
) -> Result<ResponseDistrict, String> {
    use geom::{vec3, Vec2, OBB};
    use prototypes::{try_prototype, BuildingGen, GoodsCompanyID, ServiceID};
    use simulation::map::{LanePatternBuilder, ProjectFilter};
    use simulation::souls::desire::{Work, WorkKind};
    use simulation::souls::goods_company::company_soul;
    use simulation::souls::human::spawn_human;
    use simulation::SoulID;

    let pattern = LanePatternBuilder::default()
        .speed_limit(12.5)
        .one_way(one_way)
        .build();
    let corners = [
        vec3(540.0, 95.0, 0.0),
        vec3(30.0, 95.0, 0.0),
        vec3(30.0, 255.0, 0.0),
        vec3(540.0, 255.0, 0.0),
        vec3(540.0, 95.0, 0.0),
    ]
    .map(|point| point + origin.z0());
    let roads = {
        let mut map = ctx.sim.write::<simulation::map::Map>();
        let mut roads = Vec::new();
        for pair in corners.windows(2) {
            let from = map.project(pair[0], 0.0, ProjectFilter::ALL);
            let to = map.project(pair[1], 0.0, ProjectFilter::ALL);
            let outcome = map.try_connect(from, to, None, &pattern).map_err(|error| {
                format!(
                    "response circuit {origin:?}: {:?} to {:?}: {error}",
                    pair[0], pair[1]
                )
            })?;
            roads.push(outcome.road);
        }
        roads
    };
    let proto = GoodsCompanyID::new("fire-station");
    let door = BuildingGen::NoWalkway {
        door_pos: vec2(0.0, -9.0),
    };
    let offset = if one_way { 27.0 } else { 32.0 };
    let station_pos = OBB::new(origin + vec2(station_x, 95.0 + offset), Vec2::Y, 20.0, 20.0);
    ctx.sim
        .apply_commands([&WorldCommand::MapBuildSpecialBuilding {
            pos: station_pos,
            kind: BuildingKind::GoodsCompany(proto),
            gen: door,
            zone: None,
            connected_road: Some(roads[0]),
        }]);
    let station = ctx
        .sim
        .map()
        .buildings()
        .values()
        .find(|site| {
            site.kind == BuildingKind::GoodsCompany(proto)
                && site.obb.corners == station_pos.corners
        })
        .map(|site| site.id)
        .ok_or_else(|| {
            format!(
                "station placement rejected: {:?}",
                ctx.sim
                    .read::<simulation::world_command::CommandOutcomes>()
                    .last
            )
        })?;
    let Some(SoulID::GoodsCompany(operator)) = company_soul(&mut ctx.sim, station, proto) else {
        return Err("station has no service operator".into());
    };
    let solar = GoodsCompanyID::new("solar-panel");
    let generator = ctx
        .sim
        .write::<simulation::map::Map>()
        .build_special_building(
            &OBB::new(origin + vec2(574.0, 180.0), Vec2::Y, 20.0, 20.0),
            BuildingKind::GoodsCompany(solar),
            BuildingGen::NoWalkway {
                door_pos: Vec2::ZERO,
            },
            None,
            Some(roads[3]),
        )
        .ok_or("could not place the response district power supply")?;
    company_soul(&mut ctx.sim, generator, solar).ok_or("no power operator")?;

    // Staff every shift and the relief seats before taking a response checkpoint.
    let roster_seats = try_prototype(ServiceID::from(proto))
        .and_then(|service| service.fire)
        .ok_or("station has no fire staffing recipe")?
        .roster_seats();
    let mut staff = Vec::with_capacity(roster_seats);
    for index in 0..roster_seats {
        let home = ctx
            .sim
            .write::<simulation::map::Map>()
            .build_special_building(
                &OBB::new(
                    origin + vec2(100.0 + index as f32 * 28.0, 65.0),
                    Vec2::Y,
                    20.0,
                    20.0,
                ),
                BuildingKind::House,
                door,
                None,
                Some(roads[0]),
            )
            .ok_or("could not build a crew home")?;
        ctx.sim
            .write::<simulation::map_dynamic::BuildingInfos>()
            .insert(home);
        simulation::souls::residence::on_house_built(&ctx.sim, home);
        let id = spawn_human(&mut ctx.sim, home).ok_or("could not create a crew member")?;
        ctx.sim.world_mut_unchecked().edit_human(id, |human| {
            human.work = Some(Work::new(station, WorkKind::Worker, 0.0));
            human.router = simulation::map_dynamic::Router::new(None);
        });
        staff.push(id);
    }
    let world = ctx.sim.world_mut_unchecked();
    world.companies[operator].workers.0.clone_from(&staff);
    // Register the authored crew in the job book and settle its vacancies.
    simulation::economy::jobtiers::migrate_filled_jobs(&ctx.sim);
    let site = |x| {
        ctx.sim
            .write::<simulation::map::Map>()
            .build_special_building(
                &OBB::new(origin + vec2(x, 127.0), Vec2::Y, 20.0, 20.0),
                BuildingKind::House,
                door,
                None,
                Some(roads[0]),
            )
            .ok_or_else(|| format!("could not place incident site at {x}"))
    };
    let target = site(126.0)?;
    let spare_target = if one_way { site(197.0)? } else { target };
    Ok(ResponseDistrict {
        station,
        target,
        spare_target,
        staff,
        return_road: roads[2],
        return_endpoints: [corners[2], corners[3]],
        pattern,
    })
}

/// A fire station commissioned on a service road, with its truck in the bay.
pub fn commissioned_station(ctx: &mut ScenarioCtx) -> Result<simulation::map::BuildingID, String> {
    Ok(response_district(ctx, geom::Vec2::ZERO, 362.0, true)?.station)
}

fn commission_shift(city: &mut Simulation, district: &ResponseDistrict, minutes: u64) {
    use prototypes::GameTime;

    city.apply_commands([&WorldCommand::SetGameTime(GameTime::new(Tick(
        ((minutes + 16 * 60) % (24 * 60)) * TICKS_PER_MINUTE,
    )))]);
    seat_fixture_crew(city, district);
}

fn seat_fixture_crew(city: &mut Simulation, district: &ResponseDistrict) {
    use simulation::map_dynamic::{Itinerary, ParkingManagement};
    use simulation::transportation::{Location, TransportGrid};

    let mut parking = std::mem::take(&mut *city.write::<ParkingManagement>());
    for &id in &district.staff {
        let collider = city.get(id).and_then(|human| human.collider);
        if let Some(collider) = collider {
            city.write::<TransportGrid>().remove_maintain(collider.0);
        }
        city.world_mut_unchecked().edit_human(id, |human| {
            human.router.cancel_route(&mut parking);
            human.collider = None;
            human.location = Location::Building(district.station);
            human.speed.0 = 0.0;
            human.it = Itinerary::NONE;
            human.decision = Default::default();
            human.decision.wait = 100;
        });
    }
    *city.write::<ParkingManagement>() = parking;
}

fn response_once(
    ctx: &mut ScenarioCtx,
    district: &ResponseDistrict,
    site: simulation::map::BuildingID,
) -> Result<(u64, bool), String> {
    use simulation::souls::service_dispatch::{
        fire_response_blocker, service_station, FireFleet, FireResponseEventKind,
    };

    let before = ctx.sim.read::<FireFleet>().events().count();
    let offered = simulation::diagnostics::elapsed_tick(&ctx.sim).0;
    if !offer_fixture_fire(&ctx.sim, site) {
        return Err("design-load offer rejected".into());
    }
    let mut arrived = None;
    for _ in 0..28_000 {
        ctx.run_ticks(1);
        if let Some(event) = ctx
            .sim
            .read::<FireFleet>()
            .events()
            .skip(before)
            .find(|event| event.site == site && event.kind == FireResponseEventKind::Returned)
        {
            arrived = Some(event.incident);
            break;
        }
    }
    let fleet = ctx.sim.read::<FireFleet>();
    let events: Vec<_> = fleet
        .events()
        .skip(before)
        .filter(|event| event.site == site)
        .collect();
    let Some(id) = arrived else {
        let station = service_station(&ctx.sim, district.station);
        let truck = station.as_ref().and_then(|station| ctx.sim.get(station.truck));
        return Err(format!(
            "response did not return: {station:?}; truck={:?}; {:?}; {events:?}",
            truck.map(|truck| (truck.trans.pos, truck.speed.0, &truck.it)),
            fire_response_blocker(&ctx.sim, site)
        ));
    };
    let tick = |kind| {
        events
            .iter()
            .find(|event| event.incident == id && event.kind == kind)
            .map(|event| event.tick.0)
    };
    tick(FireResponseEventKind::Assigned).ok_or("missing assignment")?;
    let arrived = tick(FireResponseEventKind::Arrived).ok_or("missing complete-crew arrival")?;
    if tick(FireResponseEventKind::Boarded).is_none() {
        return Err("response skipped physical boarding".into());
    }
    Ok((
        arrived - offered,
        tick(FireResponseEventKind::Suppressed).is_some(),
    ))
}

fn run_response(ctx: &mut ScenarioCtx) -> Result<(), String> {
    let mut arrival = Vec::with_capacity(40);
    let mut extinguished = 0;
    let mut final_city = None;
    for (index, x) in [342.0, 405.0].into_iter().enumerate() {
        let mut base = fire_context(
            Simulation::new_authored_flat(2, 0).map_err(|error| error.to_string())?,
        );
        let district = response_district(&mut base, geom::Vec2::ZERO, x, false)?;
        // Register independent offers against the same commissioned opening.
        // Each call has the whole bay and its own shift and congestion window.
        let mut last = None;
        for minutes in [1, 479, 480, 610, 959, 960, 1150, 1439]
            .into_iter()
            .cycle()
            .take(20)
        {
            let mut city = fire_context(round_trip(&base.sim)?);
            commission_shift(&mut city.sim, &district, minutes);
            let (ticks, suppressed) = response_once(&mut city, &district, district.target)?;
            arrival.push(ticks);
            extinguished += usize::from(suppressed);
            last = Some(city);
        }
        let mut last = last.expect("the fixture registered twenty calls");
        last.sample(if index == 0 {
            "short_layout"
        } else {
            "long_layout"
        });
        ctx.samples.extend(last.samples);
        final_city = Some(last.sim);
    }
    ctx.sim = final_city.expect("the fixture registered two layouts");
    arrival.sort_unstable();
    let p95 = arrival[37];
    log_response(&arrival, extinguished);
    if p95 > 25 * TICKS_PER_MINUTE || extinguished < 38 {
        return Err(format!(
            "design-load gate failed with p95 {p95} ticks and {extinguished}/40 extinguished"
        ));
    }
    Ok(())
}

fn log_response(arrival: &[u64], extinguished: usize) {
    eprintln!("P9 design load: {} complete round trips, {extinguished} extinguished, arrival ticks {arrival:?}", arrival.len());
}

fn run_repair(ctx: &mut ScenarioCtx) -> Result<(), String> {
    retain_fire_systems(ctx);
    use simulation::souls::service_dispatch::fire_response_blocker;

    ctx.sim = Simulation::new_authored_flat(2, 0).map_err(|error| error.to_string())?;
    let district = response_district(ctx, geom::Vec2::ZERO, 362.0, true)?;
    commission_shift(&mut ctx.sim, &district, 10 * 60);
    response_once(ctx, &district, district.target)?;
    ctx.sim
        .apply_commands([&WorldCommand::MapRemoveRoad(district.return_road)]);
    if ctx.sim.map().get(district.return_road).is_some() {
        return Err("return circuit preflight refused an unoccupied edit".into());
    }
    commission_shift(&mut ctx.sim, &district, 10 * 60);
    offer_fixture_fire(&ctx.sim, district.target);
    ctx.run_ticks(2 * TICKS_PER_MINUTE);
    if fire_response_blocker(&ctx.sim, district.target).is_none() {
        return Err("the disconnected return circuit must show a response blocker".into());
    }
    ctx.run_ticks(84 * TICKS_PER_MINUTE);
    if ctx
        .sim
        .map()
        .get(district.target)
        .is_none_or(|site| site.kind != BuildingKind::SiteRemnant)
    {
        return Err("the unserved alarm must leave a ruin".into());
    }
    let repaired = repair_return_road(&ctx.sim, &district)?;
    commission_shift(&mut ctx.sim, &district, 10 * 60);
    response_once(ctx, &district, district.spare_target)?;
    ctx.sample("repaired_and_returned");
    recover_held_response(ctx, &district, repaired)?;
    Ok(())
}

fn repair_return_road(
    city: &Simulation,
    district: &ResponseDistrict,
) -> Result<simulation::map::RoadID, String> {
    use simulation::map::ProjectFilter;
    let mut map = city.write::<simulation::map::Map>();
    let [from, to] = district
        .return_endpoints
        .map(|point| map.project(point, 0.0, ProjectFilter::ALL));
    map.make_connection(from, to, None, &district.pattern)
        .map(|(_, road)| road)
        .ok_or_else(|| "could not repair return circuit".to_string())
}

fn recover_held_response(
    ctx: &mut ScenarioCtx,
    district: &ResponseDistrict,
    road: simulation::map::RoadID,
) -> Result<(), String> {
    use simulation::map::TraverseKind;
    use simulation::souls::service_dispatch::{
        service_station, FireResponseBlocker, ServiceTripPhase,
    };

    commission_shift(&mut ctx.sim, district, 10 * 60);
    if !offer_fixture_fire(&ctx.sim, district.spare_target) {
        return Err("could not offer recovery drill".into());
    }
    let center = (district.return_endpoints[0] + district.return_endpoints[1]) * 0.5;
    let mut cut = false;
    for _ in 0..28_000 {
        ctx.run_ticks(1);
        let station = service_station(&ctx.sim, district.station).ok_or("lost recovery station")?;
        let vehicle = ctx.sim.get(station.truck).ok_or("lost response truck")?;
        let on_road = vehicle.it.get_travers().is_some_and(|traversal| {
            matches!(traversal.kind, TraverseKind::Lane(lane) if
                ctx.sim.map().get(lane).is_some_and(|lane| lane.parent == road))
        });
        if station.phase == Some(ServiceTripPhase::Returning)
            && on_road
            && vehicle.trans.pos.is_close(center, 80.0)
        {
            ctx.sim.apply_commands([&WorldCommand::MapRemoveRoad(road)]);
            cut = ctx.sim.map().get(road).is_none();
            break;
        }
    }
    if !cut {
        return Err("the recovery drill could not cut the truck's current route".into());
    }
    ctx.run_ticks(31 * TICKS_PER_MINUTE);
    let held = service_station(&ctx.sim, district.station).ok_or("lost held station")?;
    if held.blocker != Some(FireResponseBlocker::Held)
        || ctx
            .sim
            .get(held.truck)
            .is_none_or(|truck| truck.collider.is_none())
    {
        return Err(format!(
            "the disconnected truck did not keep a physical hold: {held:?}"
        ));
    }
    let mut reopened = round_trip(&ctx.sim)?;
    repair_return_road(&ctx.sim, district)?;
    repair_return_road(&reopened, district)?;
    let mut schedule = fire_schedule();
    for _ in 0..28_000 {
        ctx.run_ticks(1);
        reopened.tick(&mut schedule, []);
        if service_station(&ctx.sim, district.station).is_some_and(|station| station.recovered == 1)
        {
            break;
        }
    }
    let station = service_station(&ctx.sim, district.station).ok_or("lost recovered station")?;
    let live_hashes = ctx.sim.hashes();
    let resumed_hashes = reopened.hashes();
    if station.recovered != 1 || station.phase.is_some() || live_hashes != resumed_hashes {
        // Name the diverging systems: an opaque whole-state mismatch hid
        // which subsystem drifted apart after a checkpoint continuation.
        let differing: Vec<String> = live_hashes
            .iter()
            .filter(|(name, hash)| resumed_hashes.get(name.as_str()) != Some(hash))
            .map(|(name, hash)| {
                format!(
                    "{name}: {:016x} vs {}",
                    hash,
                    resumed_hashes
                        .get(name.as_str())
                        .map(|h| format!("{:016x}", h))
                        .unwrap_or_else(|| "missing".into())
                )
            })
            .collect();
        return Err(format!(
            "truck recovery or checkpoint continuation failed: {station:?}; differing systems: {}",
            differing.join(", ")
        ));
    }
    ctx.sample("held_then_recovered");
    Ok(())
}

fn resume_response() -> Result<(), String> {
    use simulation::souls::service_dispatch::{service_station, ServiceTripPhase};

    let mut ctx = fire_context(
        Simulation::new_authored_flat(2, 0).map_err(|error| error.to_string())?,
    );
    let district = response_district(&mut ctx, geom::Vec2::ZERO, 342.0, false)?;
    commission_shift(&mut ctx.sim, &district, 610);
    if !offer_fixture_fire(&ctx.sim, district.target) {
        return Err("could not start the response checkpoint fixture".into());
    }
    let cuts = [
        ServiceTripPhase::Boarding,
        ServiceTripPhase::Working,
        ServiceTripPhase::Returning,
    ];
    let mut saved = Vec::new();
    for _ in 0..28_000 {
        ctx.run_ticks(1);
        let view = service_station(&ctx.sim, district.station).ok_or("lost response station")?;
        if let Some(&phase) = cuts.get(saved.len()) {
            if view.phase == Some(phase) {
                saved.push((phase, round_trip(&ctx.sim)?));
            }
        }
        if view.returned == 1 {
            break;
        }
    }
    if saved.len() != cuts.len()
        || service_station(&ctx.sim, district.station).is_none_or(|station| station.returned != 1)
    {
        return Err("response did not produce all boarding, work and return checkpoints".into());
    }
    let end = ctx.sim.get_tick();
    let expected = ctx.sim.hashes();
    for (phase, mut replayed) in saved {
        let origin = replayed.get_tick();
        let steps = end - origin;
        let mut resumed = fire_context(round_trip(&replayed)?);
        resumed.run_ticks(steps);
        let mut schedule = fire_schedule();
        let mut replay = SimulationReplayLoader::checkpoint_playback(
            Tick(origin),
            SnapshotRevision::new(1),
            steps,
            [],
        )
        .map_err(|error| error.to_string())?;
        while !replay.advance_tick(&mut replayed, &mut schedule) {}
        for (branch, city) in [("resume", &resumed.sim), ("replay", &replayed)] {
            let actual = city.hashes();
            if let Some(resource) = expected.keys().find(|&key| expected[key] != actual[key]) {
                return Err(format!(
                    "{phase:?} {branch} diverged in {resource} by tick {end}"
                ));
            }
        }
        eprintln!("P9 response {phase:?} at tick {origin}: physical continuation and replay matched at {end}");
    }
    Ok(())
}

pub const SCALE: (Scenario, SimulationOptions) = (
    Scenario {
        name: "p9_fire_scale",
        run: run_scale,
    },
    SimulationOptions {
        terrain_size: 50,
        preset: simulation::MapPreset::Flat,
        starting_money_bucks: 2_000_000,
        ..RESPONSE.1
    },
);

#[derive(serde::Deserialize)]
struct FireScaleBaselines {
    p9_fire_scale: FireScaleBaseline,
}

#[derive(serde::Deserialize)]
struct FireScaleBaseline {
    median_p99_ms: f64,
    median_peak_ms: f64,
    ceiling_ratio: f64,
}

fn fire_scale_baseline() -> FireScaleBaseline {
    serde_json::from_str::<FireScaleBaselines>(include_str!(
        "../../../scripts/perf/p9_baselines.json"
    ))
    .expect("pinned fire scale baseline")
    .p9_fire_scale
}

fn run_scale(ctx: &mut ScenarioCtx) -> Result<(), String> {
    use simulation::souls::service_dispatch::{service_station, FireFleet, FireResponseEventKind};
    use std::time::Instant;

    let districts = prepare_scale_city(ctx)?;
    commission_shift(&mut ctx.sim, &districts[0], 610);
    for district in districts.iter().skip(1) {
        seat_fixture_crew(&mut ctx.sim, district);
    }

    ctx.sample("opening_64_aprons");
    let normal: Vec<_> = districts.iter().take(4).collect();
    let burst: Vec<_> = districts.iter().skip(4).take(40).collect();
    offer_scale_incidents(&ctx.sim, &normal)?;
    let mut measurements = Vec::new();
    let mut cutoff = 0.0_f64;
    measurements.push(ctx.measure_fire_window("normal", 18_000));
    if normal.iter().any(|district| {
        service_station(&ctx.sim, district.station).is_none_or(|station| station.returned == 0)
    }) {
        return Err("the scale normal cohort did not return physically".into());
    }

    let start = Instant::now();
    let edit = WorldCommand::MapRemoveRoad(districts[63].return_road);
    ctx.sim.apply_commands([&edit]);
    cutoff = cutoff.max(start.elapsed().as_secs_f64() * 1000.0);
    if ctx.sim.map().get(districts[63].return_road).is_some() {
        return Err("scale fixture edit did not change the network".into());
    }
    measurements.push(ctx.measure_fire_window("first_tick_after_edit", 1));
    for district in &burst {
        seat_fixture_crew(&mut ctx.sim, district);
    }
    offer_scale_incidents(&ctx.sim, &burst)?;
    // Eight populated houses of the housing grid burn where no station can reach them: losses
    // whose settlement the closure sweep stages while the burst is answered.
    let unserved = unserved_losses(&ctx.sim, 8);
    for &site in &unserved {
        if !offer_fixture_fire(&ctx.sim, site) {
            return Err(format!("scale unserved offer refused at {site:?}"));
        }
    }
    if unserved.len() != 8 {
        return Err(format!("scale found {} of 8 unserved houses", unserved.len()));
    }
    // The closure meters are not saved: keep what the first half of the run recorded.
    let before_reload = closure_totals(&ctx.sim);
    let start = Instant::now();
    let bytes = ctx
        .sim
        .encode_slot(SnapshotRevision::new(1))
        .map_err(|error| error.to_string())?
        .into_snapshot_bytes();
    let save_ms = start.elapsed().as_secs_f64() * 1000.0;
    let start = Instant::now();
    ctx.sim = Simulation::load_compressed_snapshot(&bytes, 512 * 1024 * 1024)
        .map_err(|error| error.to_string())?;
    let load_ms = start.elapsed().as_secs_f64() * 1000.0;
    measurements.push(ctx.measure_fire_window("first_tick_after_reload", 1));
    let burst_timing = ctx.measure_fire_window("burst_and_drain", 24_000);
    measurements.push(burst_timing);

    let fleet = ctx.sim.read::<FireFleet>();
    let site_returns = burst
        .iter()
        .filter(|district| {
            fleet.events().any(|event| {
                event.station == district.station
                    && event.site == district.target
                    && event.kind == FireResponseEventKind::Returned
            })
        })
        .count();
    if site_returns != 40
        || districts.iter().any(|district| {
            service_station(&ctx.sim, district.station)
                .is_none_or(|station| station.phase.is_some())
        })
    {
        return Err(format!(
            "scale burst drained with {site_returns}/40 physical returns or outstanding claims"
        ));
    }
    let counters = ctx.sim.read::<ServiceIncidents>().counters;
    let peak_delay = fleet
        .events()
        .filter(|event| event.kind == FireResponseEventKind::Assigned)
        .filter_map(|event| {
            ctx.sim
                .read::<simulation::souls::events::Fires>()
                .events_since(0)
                .find(|alarm| {
                    alarm.building == event.site
                        && alarm.kind == simulation::souls::events::FireEventKind::Ignited
                })
                .map(|alarm| event.tick.0.saturating_sub(alarm.tick.0))
        })
        .max()
        .unwrap_or(0);
    drop(fleet);
    ctx.sample("drained");
    ctx.samples.last_mut().unwrap().extra.extend([
        ("commissioned_aprons".into(), 64.0),
        ("burst_physical_returns".into(), site_returns as f64),
        ("overflow".into(), counters.overflow as f64),
        ("expired".into(), counters.expired as f64),
        ("peak_dispatch_delay_ticks".into(), peak_delay as f64),
        ("encode_ms".into(), save_ms),
        ("cold_load_ms".into(), load_ms),
        ("road_edit_ms".into(), cutoff),
    ]);
    // Record all windows, with a pinned comparison for the summed burst phases.
    let labels = [
        "normal",
        "first_tick_after_edit",
        "first_tick_after_reload",
        "burst_and_drain",
    ];
    // Closure gates are counters. The settlement budget is one shared constant, so work per tick is
    // bounded by it whatever the burst; a loss does synchronous work only for its own people; and
    // every pass drains within the completion bound it recorded (no relaxation). The same
    // quantities across the two halves of the run, before and after the reload, are one series.
    let after_reload = closure_totals(&ctx.sim);
    let closure = before_reload.merge(after_reload);
    let sample = ctx.samples.last_mut().unwrap();
    for (label, (p99, peak)) in labels.iter().zip(&measurements) {
        sample.extra.insert(format!("p99_ms_{label}"), *p99);
        sample.extra.insert(format!("peak_ms_{label}"), *peak);
    }
    let baseline = fire_scale_baseline();
    let p99_ratio = burst_timing.0 / baseline.median_p99_ms;
    let peak_ratio = burst_timing.1 / baseline.median_peak_ms;
    sample.extra.extend([
        ("p99_ratio_burst_and_drain".into(), p99_ratio),
        ("peak_ratio_burst_and_drain".into(), peak_ratio),
    ]);
    eprintln!(
        "P9 fire burst vs post-0a1: p99 {p99_ratio:.3}x, peak {peak_ratio:.3}x (ceiling {:.2}x)",
        baseline.ceiling_ratio,
    );
    let longest = closure
        .passes
        .iter()
        .map(|pass| pass.finished - pass.started)
        .max()
        .unwrap_or(0);
    sample.extra.extend([
        (
            "closure_peak_settle_units".into(),
            f64::from(closure.peak_settle),
        ),
        ("closure_passes".into(), closure.passes.len() as f64),
        ("closure_longest_pass_ticks".into(), longest as f64),
        (
            "closure_max_local_units".into(),
            f64::from(closure.max_local_units),
        ),
        (
            "closure_max_local_overrun".into(),
            f64::from(closure.local_overrun),
        ),
    ]);
    check_pass_bounds(&closure.passes, "p9_fire_scale")?;
    // The losses happened and the sweep settled them: a bound on nothing would prove nothing.
    let lost = unserved
        .iter()
        .filter(|&&site| {
            ctx.sim
                .map()
                .get(site)
                .is_some_and(|building| building.kind == BuildingKind::SiteRemnant)
        })
        .count();
    eprintln!(
        "P9 scale closure: {lost}/{} unserved houses lost, {} passes (longest {longest} ticks), peak settle {} of {}, \
         max local units {}, largest per-site overrun {}",
        unserved.len(),
        closure.passes.len(),
        closure.peak_settle,
        simulation::souls::lifecycle::SETTLE_UNITS,
        closure.max_local_units,
        closure.local_overrun,
    );
    if lost != unserved.len() || closure.passes.is_empty() {
        return Err(format!(
            "P9 scale: {lost}/{} unserved houses were lost and the sweep ran {} passes",
            unserved.len(),
            closure.passes.len()
        ));
    }
    if counters.overflow != 0
        || peak_delay > TICKS_PER_MINUTE
        || closure.peak_settle > simulation::souls::lifecycle::SETTLE_UNITS
        || closure.local_overrun != 0
        || !closure.idle
    {
        return Err(format!(
            "P9 scale exceeded work, delay, overflow or settlement gates: overflow {}, delay {peak_delay}, \
             peak settle {} of {}, max local overrun {}, closure idle {}",
            counters.overflow,
            closure.peak_settle,
            simulation::souls::lifecycle::SETTLE_UNITS,
            closure.local_overrun,
            closure.idle
        ));
    }
    if p99_ratio > baseline.ceiling_ratio || peak_ratio > baseline.ceiling_ratio {
        return Err(format!(
            "fire burst exceeded the post-0a1 timing ceiling: p99 {p99_ratio:.3}x, peak {peak_ratio:.3}x"
        ));
    }
    Ok(())
}

/// Populated houses of the housing grid, which no response station can reach.
fn unserved_losses(sim: &Simulation, count: usize) -> Vec<simulation::map::BuildingID> {
    let map = sim.map();
    let mut homes: std::collections::BTreeSet<_> =
        sim.world().humans.values().map(|human| human.home.house).collect();
    homes.retain(|&id| {
        map.get(id).is_some_and(|building| {
            building.kind == BuildingKind::House && building.obb.center().x > 8_500.0
        })
    });
    homes.into_iter().take(count).collect()
}

/// The closure meters of a simulation, to merge across a reload.
struct ClosureTotals {
    peak_settle: u32,
    max_local_units: u32,
    local_overrun: u32,
    passes: Vec<simulation::souls::lifecycle::PassRecord>,
    idle: bool,
}

impl ClosureTotals {
    /// `self` ran first. The run is idle only if its last half is.
    fn merge(mut self, later: Self) -> Self {
        self.peak_settle = self.peak_settle.max(later.peak_settle);
        self.max_local_units = self.max_local_units.max(later.max_local_units);
        self.local_overrun = self.local_overrun.max(later.local_overrun);
        self.passes.extend(later.passes);
        self.idle = later.idle;
        self
    }
}

fn closure_totals(sim: &Simulation) -> ClosureTotals {
    let sweeps = sim.read::<simulation::souls::lifecycle::ClosureSweeps>();
    ClosureTotals {
        peak_settle: sweeps.meters.peak_settle_units,
        max_local_units: sweeps.meters.max_closure_local_units,
        local_overrun: sweeps.meters.max_local_overrun,
        passes: sweeps.meters.passes.clone(),
        idle: sweeps.is_idle(),
    }
}

/// Each pass must finish within the bound implied by its class floors and work.
fn check_pass_bounds(
    passes: &[simulation::souls::lifecycle::PassRecord],
    what: &str,
) -> Result<(), String> {
    for pass in passes {
        let floor = u64::from(pass.floor.max(1));
        let prescribed = [
            u64::from(pass.human_end) + pass.entity_records_examined[HUMANS],
            u64::from(pass.company_end) + pass.entity_records_examined[COMPANIES],
            u64::from(pass.cargo_at_start),
        ]
        .into_iter()
        .map(|count| count.div_ceil(floor))
        .max()
        .unwrap_or(0);
        if pass.t_pass != prescribed {
            return Err(format!("{what}: pass {} recorded bound {} but the plan prescribes {prescribed}: {pass:?}", pass.id, pass.t_pass));
        }
        let settlement_ticks = pass.finished - pass.started + 1;
        if settlement_ticks > pass.t_pass.max(1) {
            return Err(format!(
                "{what}: pass {} took {} ticks, bound {}: {pass:?}",
                pass.id, settlement_ticks, pass.t_pass
            ));
        }
    }
    Ok(())
}

fn prepare_scale_city(ctx: &mut ScenarioCtx) -> Result<Vec<ResponseDistrict>, String> {
    ctx.sim = Simulation::new_authored_flat(42, 0).map_err(|error| error.to_string())?;
    grant_money(ctx, prototypes::Money::new_bucks(3_000_000));
    // Keep the housing workload on a separate grid so its streets cannot
    // overlap the fixed response circuits or provide bypasses around a cut.
    let housing = grid_city(ctx, vec2(9000.0, 8000.0), 32, 32, 160.0);
    if housing.roads.len() != 2 * 32 * 31 {
        return Err(format!(
            "scale housing grid built {} of 1984 roads",
            housing.roads.len()
        ));
    }
    let houses = fill_houses(ctx, 10_000);
    if houses.len() != 10_000 {
        return Err(format!(
            "scale built {} of 10,000 eligible houses",
            houses.len()
        ));
    }
    let mut districts = Vec::new();
    for i in 0..64 {
        let origin = vec2(
            160.0 + (i % 8) as f32 * 750.0,
            160.0 + (i / 8) as f32 * 475.0,
        );
        districts.push(response_district(ctx, origin, 342.0, false)?);
    }
    Ok(districts)
}

#[cfg(test)]
#[test]
fn p9b_fs_scale_crew_keeps_every_station_seat() {
    use simulation::map_dynamic::BuildingInfos;
    use simulation::souls::human::spawn_human;
    use simulation::souls::service_dispatch::service_station;

    ScenarioCtx::initialize();
    let mut ctx = ScenarioCtx::from_sim(Simulation::new_authored_flat(42, 0).unwrap());
    grant_money(&mut ctx, prototypes::Money::new_bucks(3_000_000));
    let housing = grid_city(&mut ctx, vec2(9000.0, 8000.0), 4, 4, 160.0);
    assert_eq!(housing.roads.len(), 2 * 4 * 3);
    let houses = fill_houses(&mut ctx, 24);
    assert!(!houses.is_empty());
    let district = response_district(&mut ctx, vec2(160.0, 160.0), 342.0, false).unwrap();
    // Job seekers who would be hired into the station's stale vacancies.
    let seekers: Vec<_> = houses
        .iter()
        .map(|&house| spawn_human(&mut ctx.sim, house).unwrap())
        .collect();
    ctx.run_ticks(12_000);

    let employer = ctx
        .sim
        .read::<BuildingInfos>()
        .owner(district.station)
        .unwrap();
    let simulation::SoulID::GoodsCompany(company) = employer else {
        panic!("station owner is not a company");
    };
    let workers = ctx.sim.world().companies[company].workers.0.clone();
    assert_eq!(workers, district.staff, "outsiders were hired into the station");
    assert!(seekers.iter().all(|id| !workers.contains(id)));
    let crew = service_station(&ctx.sim, district.station).unwrap().crew;
    let mut seated: Vec<_> = crew.iter().flatten().copied().collect();
    let mut authored = district.staff.clone();
    seated.sort();
    authored.sort();
    assert_eq!(seated, authored, "roster seats are not the authored crew");
}

fn offer_scale_incidents(sim: &Simulation, districts: &[&ResponseDistrict]) -> Result<(), String> {
    for district in districts {
        if !offer_fixture_fire(sim, district.target) {
            return Err(format!("scale offer refused at {:?}", district.target));
        }
    }
    Ok(())
}

pub const SOAK: (Scenario, SimulationOptions) = (
    Scenario {
        name: "p9_fire_soak",
        run: run_soak,
    },
    SCALE.1,
);

fn run_soak(ctx: &mut ScenarioCtx) -> Result<(), String> {
    use simulation::souls::service_dispatch::{fire_apron_quote, service_station};

    let root = std::env::var_os("EGR_P9_LESCE_ROOT")
        .map(std::path::PathBuf::from)
        .ok_or("set EGR_P9_LESCE_ROOT to a save root written by `make osm-lesce` from this build")?;
    let (sim, revision) = crate::citymap::load_release_slot(&root, "lesce_osm")?;
    let report: serde_json::Value = serde_json::from_reader(
        std::fs::File::open(root.join("lesce_osm.import-report.json"))
            .map_err(|error| error.to_string())?,
    )
    .map_err(|error| error.to_string())?;
    if sim.get_tick() != 1048
        || sim.world().humans.len() != 2903
        || report["revision"] != format!("{:032x}", revision.get())
        || report["source"]["sha256"] != crate::citymap::LESCE_SHA256
        || report["opening"]["population"] != sim.world().humans.len()
        || report["opening"]["unserved_buildings"] != 0
    {
        return Err("the release soak requires a fresh `make osm-lesce` slot from this build".into());
    }
    let mut reference = ScenarioCtx::from_sim(sim);
    let stations: Vec<_> = reference
        .sim
        .map()
        .buildings()
        .values()
        .filter(|building| {
            building.kind.as_goods_company().is_some_and(|id| {
                prototypes::try_prototype(prototypes::ServiceID::from(id))
                    .is_some_and(|proto| proto.service_kind == prototypes::ServiceKind::Fire)
            })
        })
        .map(|building| building.id)
        .collect();
    let mut retrofitted = 0;
    for site in stations {
        if let Ok(quote) = fire_apron_quote(&reference.sim, site) {
            reference
                .sim
                .apply_commands([&WorldCommand::MapRetrofitFireApron { site, quote }]);
            retrofitted += usize::from(service_station(&reference.sim, site).is_some());
        }
    }
    let reference_rate = natural_week(&mut reference, "reference_week")?;
    reference
        .samples
        .last_mut()
        .unwrap()
        .extra
        .insert("retrofitted".into(), retrofitted as f64);
    ctx.samples.extend(reference.samples);

    prepare_scale_city(ctx)?;
    natural_week(ctx, "scale_week")?;
    if !(0.5..=2.0).contains(&reference_rate) {
        return Err(format!(
            "Lesce natural ignition rate {reference_rate:.3} per 1,000 site-days exceeded its band"
        ));
    }
    Ok(())
}

fn natural_week(ctx: &mut ScenarioCtx, label: &str) -> Result<f64, String> {
    use simulation::souls::events::{FireEventKind, Fires};
    use simulation::souls::service_dispatch::{FireFleet, FireResponseEventKind};

    const WEEK: u64 = 7 * prototypes::TICKS_PER_DAY;
    const SUFFIX: u64 = 2_000;
    ctx.run_ticks(WEEK - SUFFIX);
    let mut replayed = round_trip(&ctx.sim)?;
    let mut resumed = ScenarioCtx::from_sim(round_trip(&ctx.sim)?);
    let origin = Tick(ctx.sim.get_tick());
    ctx.run_ticks(SUFFIX);
    resumed.run_ticks(SUFFIX);
    let mut schedule = Simulation::schedule();
    let mut replay =
        SimulationReplayLoader::checkpoint_playback(origin, SnapshotRevision::new(1), SUFFIX, [])
            .map_err(|error| error.to_string())?;
    while !replay.advance_tick(&mut replayed, &mut schedule) {}
    let expected = ctx.sim.hashes();
    if expected != resumed.sim.hashes() || expected != replayed.hashes() {
        return Err(format!(
            "{label} resume or replay diverged at the end of the natural week"
        ));
    }

    let counters = ctx.sim.read::<ServiceIncidents>().counters;
    let rate = counters.admitted as f64 * 24_000.0 / counters.site_hours.max(1) as f64;
    let retained_losses = ctx
        .sim
        .read::<Fires>()
        .events_since(0)
        .filter(|event| event.kind == FireEventKind::Collapsed)
        .count();
    let retained_returns = ctx
        .sim
        .read::<FireFleet>()
        .events()
        .filter(|event| event.kind == FireResponseEventKind::Returned)
        .count();
    ctx.sample(label);
    ctx.samples.last_mut().unwrap().extra.extend([
        ("site_hours".into(), counters.site_hours as f64),
        ("spontaneous_offers".into(), counters.spontaneous as f64),
        ("admitted".into(), counters.admitted as f64),
        ("expired".into(), counters.expired as f64),
        ("overflow".into(), counters.overflow as f64),
        ("admissions_per_1000_site_days".into(), rate),
        ("retained_losses".into(), retained_losses as f64),
        ("retained_returns".into(), retained_returns as f64),
    ]);
    eprintln!(
        "P9 {label}: natural week checkpoint resume and replay matched through tick {}",
        ctx.sim.get_tick()
    );
    Ok(rate)
}

pub const CLOSURE_SCALE: (Scenario, SimulationOptions) = (
    Scenario {
        name: "p9_closure_scale",
        run: run_closure_scale,
    },
    SCALE.1,
);

use simulation::economy::cargo::{reserve_road_freight, ItemQuantity};
use simulation::economy::{Market, Trade, TradeTarget};
use simulation::map::{BuildingID, Density, ZoneCell, ZoneKind};
use simulation::map_dynamic::{BuildingInfos, Destination};
use simulation::souls::desire::{Work, WorkKind};
use simulation::souls::human::spawn_human;
use simulation::souls::lifecycle::{
    despawn_company, despawn_human, ClosureSweeps, PassRecord, SettleBudget, SettleMeter, CARGO,
    COMPANIES, HUMANS, SETTLE_FLOOR, SETTLE_UNITS,
};
use simulation::{CompanyID, HumanID, SoulID};

/// Population sizes of the closure fixtures (humans, as in the other scale scenarios).
const AGENT_SIZES: [usize; 3] = [2_500, 5_000, 10_000];
/// Losses closed in one tick: 36 houses and 4 depots, 40 in all.
const HOUSE_LOSSES: usize = 36;
const DEPOT_LOSSES: usize = 4;
/// Cargo records staged at each closed depot. With the budget `U = 512` and floor `F = 128` the
/// cargo class takes `2F` a tick while the other classes are busy, so 4 x 300 = 1,200 records keep
/// it above its floor for the first four ticks of the pass.
const SHIPMENTS_PER_DEPOT: u32 = 300;
/// Trades the surviving employer holds with souls that depart. The company update clears a
/// company's `bought` ledger every tick and keeps the `sold` trades of road-freight goods, so the
/// ledger that persists is `sold`; half its buyers are residents that depart and half are depots
/// that close. The company class gets `F` a tick, so 1,200 records plus the roster saturate it for
/// about ten ticks, longer than the cargo class lasts.
const SOLD_TRADES: usize = 1_200;
const MIXED_SITES: usize = 6;
const CHURN_DEPOTS: usize = 4;
/// Humans put on the churn list: more than the longest churned pass has ticks.
const CHURN_HUMANS: usize = 64;

struct ClosureCity {
    agents: usize,
    humans: usize,
    bytes: Vec<u8>,
    /// Houses closed with the depots, spread over the city.
    sites: Vec<BuildingID>,
    depots: Vec<BuildingID>,
    source: BuildingID,
    employer: CompanyID,
    churn: Vec<BuildingID>,
    tower: BuildingID,
    mixed: Vec<BuildingID>,
}

fn restore(bytes: &[u8]) -> Result<Simulation, String> {
    Simulation::load_compressed_snapshot(bytes, 512 * 1024 * 1024).map_err(|e| e.to_string())
}

/// Gives `driver` a truck and a driver's job at `depot`, as the freight comparison fixture does.
fn assign_depot_driver(
    sim: &mut Simulation,
    driver: HumanID,
    home: BuildingID,
    depot: BuildingID,
) -> Result<(), String> {
    use simulation::transportation::{spawn_parked_vehicle, Location, VehicleKind};

    let Some(SoulID::GoodsCompany(company)) = sim.read::<BuildingInfos>().owner(depot) else {
        return Err("depot has no operating company".into());
    };
    let door = sim.map().buildings()[depot].door_pos;
    let truck = spawn_parked_vehicle(sim, VehicleKind::Truck, door)
        .ok_or("closure fixture ran out of freight parking")?;
    let world = sim.world_mut_unchecked();
    world.companies[company].comp.trucks.push(truck);
    world.companies[company].workers.0.push(driver);
    let mut work = Work::new(
        depot,
        WorkKind::Driver {
            truck,
            deliver_order: None,
            load: None,
        },
        0.0,
    );
    work.work_inter = prototypes::RecTimeInterval::always();
    world.edit_human(driver, |human| {
        human.location = Location::Building(depot);
        human.trans.pos = door;
        human.work = Some(work);
    });
    let mut infos = sim.write::<BuildingInfos>();
    infos.get_out(home, SoulID::Human(driver));
    infos.get_in(depot, SoulID::Human(driver));
    Ok(())
}

fn residents_of(sim: &Simulation, site: BuildingID) -> Vec<HumanID> {
    let residents = sim
        .read::<BuildingInfos>()
        .get(site)
        .map(|info| info.residents.clone());
    residents
        .into_iter()
        .flatten()
        .filter_map(|soul| match soul {
            SoulID::Human(id) => Some(id),
            _ => None,
        })
        .collect()
}

/// Builds the fixture city of one size and saves it: every house full, so the residents of a
/// closed home have nowhere to go; a depot with a driver and stock that sends freight to four
/// depots that will close; a surviving employer; churn depots; a no-vacancy tower; and mixed-use
/// sites with residents and staffed businesses. All of it is the same for every size except the
/// number of houses.
fn closure_city(ctx: &mut ScenarioCtx, agents: usize) -> Result<ClosureCity, String> {
    ctx.sim = Simulation::new_authored_flat(42, 0).map_err(|error| error.to_string())?;
    grant_money(ctx, prototypes::Money::new_bucks(3_000_000));
    grid_city(ctx, vec2(9000.0, 8000.0), 32, 32, 160.0);
    let houses = fill_houses(ctx, agents / 2);
    if houses.len() != agents / 2 {
        return Err(format!(
            "closure fixture built {} of {} houses",
            houses.len(),
            agents / 2
        ));
    }
    // Companies take the frontage first, on the last grid rows that no house reaches.
    let place = |ctx: &mut ScenarioCtx, proto: &str, at: geom::Vec2| {
        place_company(ctx, proto, at)
            .ok_or_else(|| format!("closure fixture found no site for {proto} near {at:?}"))
    };
    let factory = place(ctx, "flour-factory", vec2(9000.0 + 2560.0, 8000.0 + 2560.0))?;
    let source = place(ctx, "small-depot", vec2(9000.0 + 4000.0, 8000.0 + 4960.0))?;
    let mut depots = Vec::new();
    for k in 0..DEPOT_LOSSES {
        depots.push(place(ctx, "small-depot", vec2(9400.0 + 700.0 * k as f32, 12960.0))?);
    }
    let mut churn = Vec::new();
    for k in 0..CHURN_DEPOTS {
        churn.push(place(ctx, "small-depot", vec2(9400.0 + 700.0 * k as f32, 12800.0))?);
    }
    // A tower and the mixed-use sites go on the last lots, which the houses did not take.
    let mut wanted = vec![ZoneCell {
        kind: ZoneKind::Residential,
        density: Density::High,
    }];
    wanted.extend(std::iter::repeat_n(
        ZoneCell {
            kind: ZoneKind::MixedUse,
            density: Density::Medium,
        },
        MIXED_SITES,
    ));
    let mut growables = Vec::new();
    let mut lots: Vec<_> = ctx.sim.map().lots().keys().collect();
    lots.sort_unstable();
    for (attempt, lot) in lots.into_iter().rev().enumerate() {
        let Some(&cell) = wanted.get(growables.len()) else {
            break;
        };
        if attempt > 4_000 {
            break;
        }
        if let Ok(placed) = ctx.sim.place_zoned_growable(lot, cell) {
            growables.push(placed.building);
        }
    }
    if growables.len() != wanted.len() {
        return Err(format!(
            "closure fixture placed {} of {} growable sites",
            growables.len(),
            wanted.len()
        ));
    }
    let tower = growables[0];
    let mixed = growables[1..].to_vec();
    // Let the companies of the new sites open.
    ctx.run_ticks(3);

    for &site in houses.iter().chain([&tower]).chain(&mixed) {
        while spawn_human(&mut ctx.sim, site).is_some() {}
    }
    let tower_and_mixed: Vec<_> = std::iter::once(tower).chain(mixed.iter().copied()).collect();
    // A site refuses to close while a car stands in its own parking, which the residents of the
    // growable sites have: they walk instead.
    let cars: Vec<_> = tower_and_mixed
        .iter()
        .flat_map(|&site| residents_of(&ctx.sim, site))
        .filter_map(|id| ctx.sim.world().humans[id].router.personal_car)
        .collect();
    ctx.sim
        .read::<simulation::ParCommandBuffer<simulation::VehicleEnt>>()
        .kill_all(&cars);
    ctx.run_ticks(2);
    let humans = ctx.sim.world().humans.len();
    let sites: Vec<_> = (0..HOUSE_LOSSES)
        .map(|i| houses[(2 * i + 1) * houses.len() / (2 * HOUSE_LOSSES)])
        .collect();

    // One employer whose whole roster is the residents of the sites: the entity that releases the
    // most records when they depart.
    let Some(SoulID::GoodsCompany(employer)) = ctx.sim.read::<BuildingInfos>().owner(factory)
    else {
        return Err("closure fixture employer has no company".into());
    };
    let roster: Vec<_> = sites
        .iter()
        .flat_map(|&site| residents_of(&ctx.sim, site))
        .collect();
    for &id in &roster {
        ctx.sim.world_mut_unchecked().edit_human(id, |human| {
            human.work = Some(Work::new(factory, WorkKind::Worker, 0.0));
        });
    }
    ctx.sim.world_mut_unchecked().companies[employer]
        .workers
        .0
        .extend(roster.iter().copied());
    // The freight source: a driver from the first house, which is never a site.
    let home = houses[0];
    let driver = *residents_of(&ctx.sim, home)
        .first()
        .ok_or("closure fixture has no driver")?;
    assign_depot_driver(&mut ctx.sim, driver, home, source)?;
    // Each mixed-use site employs some of its own residents.
    for &site in &mixed {
        let Some(SoulID::GoodsCompany(company)) = ctx.sim.read::<BuildingInfos>().owner(site)
        else {
            return Err(format!("mixed-use site {site:?} has no business"));
        };
        let staff: Vec<_> = residents_of(&ctx.sim, site).into_iter().take(4).collect();
        for &id in &staff {
            ctx.sim.world_mut_unchecked().edit_human(id, |human| {
                human.work = Some(Work::new(site, WorkKind::Worker, 0.0));
            });
        }
        ctx.sim.world_mut_unchecked().companies[company]
            .workers
            .0
            .extend(staff);
    }
    let bytes = ctx
        .sim
        .encode_slot(SnapshotRevision::new(1))
        .map_err(|error| error.to_string())?
        .into_snapshot_bytes();
    Ok(ClosureCity {
        agents,
        humans,
        bytes,
        sites,
        depots,
        source,
        employer,
        churn,
        tower,
        mixed,
    })
}

/// One pass as the settlement loop saw it begin, and what it visited since.
#[derive(Clone, Copy, Debug)]
struct PassStart {
    id: u64,
    /// Humans and companies alive when the pass began: its lists, which churn cannot change.
    humans: u32,
    companies: u32,
    /// Cargo records the pass has to release (exact, staged by the fixture).
    cargo: u32,
    visited_humans: u32,
    visited_companies: u32,
    released: u32,
}

/// Watches every settlement tick of a window and checks the per-tick invariants as they happen.
struct Tracker {
    /// Cargo the fixture staged for the first pass of the window.
    cargo: u32,
    meters: Vec<SettleMeter>,
    starts: Vec<PassStart>,
    pending: Option<(u64, u32, u32)>,
    /// Informational wall time: ticks with no settlement and the slowest settlement tick.
    quiet_ms: Vec<f64>,
    max_settle_ms: f64,
    /// Informational: milliseconds `closure_update` itself took on each settlement tick.
    closure_ms: Vec<f64>,
}

impl Tracker {
    fn new(cargo: u32) -> Self {
        Self {
            cargo,
            meters: Vec::new(),
            starts: Vec::new(),
            pending: None,
            quiet_ms: Vec::new(),
            max_settle_ms: 0.0,
            closure_ms: Vec::new(),
        }
    }

    /// Before a tick: a pass begins in it when none runs and a batch waits.
    fn before(&mut self, sim: &Simulation) {
        let sweeps = sim.read::<ClosureSweeps>();
        self.pending = (sweeps.pass.is_none() && !sweeps.is_idle()).then(|| {
            (
                sweeps.next_pass_id,
                sim.world().humans.len() as u32,
                sim.world().companies.len() as u32,
            )
        });
    }

    /// After a tick: the invariants of that tick's meter.
    fn after(
        &mut self,
        sim: &Simulation,
        wall_ms: f64,
        closure_ms: f64,
        tag: &str,
    ) -> Result<(), String> {
        let now = simulation::diagnostics::elapsed_tick(sim).0;
        let meter = sim.read::<ClosureSweeps>().meters.last;
        if meter.tick != now || !meter.class_had_work.iter().any(|&work| work) {
            self.quiet_ms.push(wall_ms);
            self.pending = None;
            return Ok(());
        }
        self.max_settle_ms = self.max_settle_ms.max(wall_ms);
        self.closure_ms.push(closure_ms);
        let known = self.starts.last().is_some_and(|start| start.id == meter.pass);
        if !known {
            // A pass whose batch waited before the tick lists what was alive then. One whose loss
            // happened inside the tick (a fire collapse) closed before the pass listed anyone, so
            // what it found is what is alive after that tick: nothing else changes the lists.
            let (humans, companies) = match self.pending.take() {
                Some((id, humans, companies)) if id == meter.pass => (humans, companies),
                _ => (
                    sim.world().humans.len() as u32,
                    sim.world().companies.len() as u32,
                ),
            };
            let cargo = if self.starts.is_empty() { self.cargo } else { 0 };
            self.starts.push(PassStart {
                id: meter.pass,
                humans,
                companies,
                cargo,
                visited_humans: 0,
                visited_companies: 0,
                released: 0,
            });
        }
        let Some(start) = self.starts.last_mut().filter(|start| start.id == meter.pass) else {
            return Err(format!(
                "{tag}: settlement tick of pass {} that no start was recorded for: {meter:?}",
                meter.pass
            ));
        };
        // One shared budget, never exceeded.
        if meter.settle_units > SETTLE_UNITS || meter.class_units.iter().sum::<u32>() != meter.settle_units
        {
            return Err(format!("{tag}: settlement over budget {SETTLE_UNITS}: {meter:?}"));
        }
        // Each class with work makes progress, and gets its floor or all it has: a visit costs a
        // unit, so what is left to visit bounds the work from below.
        let left = [
            start.humans.saturating_sub(start.visited_humans),
            start.companies.saturating_sub(start.visited_companies),
            start.cargo.saturating_sub(start.released),
        ];
        for class in [HUMANS, COMPANIES, CARGO] {
            let had = meter.class_had_work[class];
            if had && (meter.class_units[class] == 0 || meter.class_units[class] < SETTLE_FLOOR.min(left[class]))
            {
                return Err(format!(
                    "{tag}: class {class} had work ({} left) and got {} of its floor {SETTLE_FLOOR}: {meter:?}",
                    left[class], meter.class_units[class]
                ));
            }
        }
        // The fixture stages the cargo itself, so the class sees work exactly while records remain.
        if meter.class_had_work[CARGO] != (left[CARGO] > 0) {
            return Err(format!(
                "{tag}: cargo class work {} but {} records are left: {meter:?}",
                meter.class_had_work[CARGO], left[CARGO]
            ));
        }
        start.visited_humans += meter.human_slots_visited;
        start.visited_companies += meter.company_slots_visited;
        start.released += meter.cargo_records_released;
        self.meters.push(meter);
        Ok(())
    }

    /// Each pass visited every human and company of its lists once and released its cargo.
    fn finish(&self, tag: &str) -> Result<(), String> {
        for start in &self.starts {
            if start.visited_humans != start.humans
                || start.visited_companies != start.companies
                || start.released != start.cargo
            {
                return Err(format!("{tag}: pass visited the wrong slots: {start:?}"));
            }
        }
        Ok(())
    }

    fn peaks(&self) -> Peaks {
        let mut peaks = Peaks::default();
        for meter in &self.meters {
            peaks.units = peaks.units.max(meter.settle_units);
            peaks.human_slots = peaks.human_slots.max(meter.human_slots_visited);
            peaks.company_slots = peaks.company_slots.max(meter.company_slots_visited);
            peaks.trade_records = peaks.trade_records.max(meter.trade_records_removed);
            peaks.cargo_records = peaks.cargo_records.max(meter.cargo_records_released);
            peaks.entity_records = peaks.entity_records.max(meter.max_entity_records);
        }
        peaks
    }
}

/// The most each kind of work reached in one settlement tick.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Peaks {
    units: u32,
    human_slots: u32,
    company_slots: u32,
    trade_records: u32,
    cargo_records: u32,
    entity_records: u32,
}

/// A save taken at a named point of a window.
struct Cut {
    name: &'static str,
    copy: Simulation,
    tick: u64,
}

/// The save is a reload that matches the live simulation at the cut.
fn take_cut(
    cuts: &mut Vec<Cut>,
    name: &'static str,
    sim: &Simulation,
    tag: &str,
) -> Result<(), String> {
    if cuts.iter().any(|cut| cut.name == name) {
        return Ok(());
    }
    let copy = round_trip(sim)?;
    same_hashes(&format!("{tag} {name} reload"), sim, &copy)?;
    cuts.push(Cut {
        name,
        copy,
        tick: sim.get_tick(),
    });
    Ok(())
}

fn same_hashes(what: &str, a: &Simulation, b: &Simulation) -> Result<(), String> {
    let (a, b) = (a.hashes(), b.hashes());
    match a.keys().find(|&key| a.get(key) != b.get(key)) {
        Some(resource) => Err(format!("{what}: diverged in {resource}")),
        None => Ok(()),
    }
}

/// Every cut resumes to the uninterrupted run: same tick count, same hashes.
fn verify_cuts(
    cuts: Vec<Cut>,
    end: &Simulation,
    tag: &str,
    seen: &mut std::collections::BTreeSet<&'static str>,
) -> Result<(), String> {
    for cut in cuts {
        let mut resumed = fire_context(cut.copy);
        resumed.run_ticks(end.get_tick() - cut.tick);
        same_hashes(
            &format!("{tag}: resume from the {} cut at tick {}", cut.name, cut.tick),
            end,
            &resumed.sim,
        )?;
        seen.insert(cut.name);
    }
    Ok(())
}

/// One tick, watched.
fn step_tick(ctx: &mut ScenarioCtx, tracker: &mut Tracker, tag: &str) -> Result<(), String> {
    tracker.before(&ctx.sim);
    let started = std::time::Instant::now();
    ctx.run_ticks(1);
    let wall_ms = started.elapsed().as_secs_f64() * 1000.0;
    let closure_ms = f64::from(ctx.latest_system_ms("closure_update").unwrap_or(0.0));
    tracker.after(&ctx.sim, wall_ms, closure_ms, tag)
}

/// The settlement loop. `before` runs ahead of each tick (churn), `after` behind it (cuts).
fn settle_loop(
    ctx: &mut ScenarioCtx,
    tracker: &mut Tracker,
    tag: &str,
    limit: u64,
    mut done: impl FnMut(&ScenarioCtx) -> bool,
    mut before: impl FnMut(&mut ScenarioCtx, u64) -> Result<(), String>,
    mut after: impl FnMut(&ScenarioCtx, &Tracker) -> Result<(), String>,
) -> Result<u64, String> {
    for index in 0..limit {
        if done(ctx) {
            return Ok(index);
        }
        before(ctx, index)?;
        step_tick(ctx, tracker, tag)?;
        after(ctx, tracker)?;
    }
    Err(format!("{tag}: the sweep was not idle after {limit} ticks"))
}

/// Where a closed site's settlement was owed.
#[derive(Clone, Copy, Debug)]
struct Closing {
    site: BuildingID,
    tick: u64,
    /// The pass that settles it: `next_pass_id` when it closed, which counts any running pass.
    pass: u64,
}

/// Closes the sites in one tick through the player's demolition command, which closes a site as
/// a loss does, and records where each one's settlement is owed. A command batch prepares at most
/// 32 demolitions, so the batches follow each other with no tick between them.
fn close_sites(ctx: &mut ScenarioCtx, sites: &[BuildingID]) -> Result<Vec<Closing>, String> {
    use simulation::souls::demolition::demolition_quote;

    let mut commands = Vec::new();
    for &site in sites {
        let quote = demolition_quote(&ctx.sim, site)
            .map_err(|error| format!("quote for {site:?}: {error:?}"))?
            .quote;
        commands.push(WorldCommand::MapStartDemolition { site, quote });
    }
    for chunk in commands.chunks(32) {
        ctx.sim.apply_commands(chunk);
        let outcomes = ctx.sim.read::<simulation::world_command::CommandOutcomes>();
        if !outcomes.last.is_empty() {
            return Err(format!("the demolition commands were rejected: {:?}", outcomes.last));
        }
    }
    let tick = simulation::diagnostics::elapsed_tick(&ctx.sim).0;
    let pass = ctx.sim.read::<ClosureSweeps>().next_pass_id;
    let mut closings = Vec::new();
    for &site in sites {
        let closed = ctx
            .sim
            .map()
            .get(site)
            .is_some_and(|building| building.kind == BuildingKind::SiteRemnant);
        if !closed || !ctx.sim.read::<ClosureSweeps>().pending_site(site) {
            return Err(format!("the demolition command did not close {site:?}"));
        }
        closings.push(Closing { site, tick, pass });
    }
    Ok(closings)
}

/// Stages cargo and trades for the window: shipments from the source depot to each depot that
/// will close, which the book keeps until the sweep releases them, and ledgers of the surviving
/// employer that name souls that will depart. Returns the cargo records staged.
fn arm_saturation(sim: &mut Simulation, city: &ClosureCity) -> Result<u32, String> {
    let item = prototypes::ItemID::new("flour");
    let Some(source) = sim.read::<BuildingInfos>().owner(city.source) else {
        return Err("the freight source has no owner".into());
    };
    let total = SHIPMENTS_PER_DEPOT * city.depots.len() as u32;
    sim.write::<Market>().produce(source, item, total as i32);
    for &depot in &city.depots {
        for _ in 0..SHIPMENTS_PER_DEPOT {
            reserve_road_freight(sim, city.source, depot, ItemQuantity { item, units: 1 })
                .ok_or_else(|| format!("freight from the source to {depot:?} was refused"))?;
        }
    }
    let residents: Vec<_> = city
        .sites
        .iter()
        .flat_map(|&site| residents_of(sim, site))
        .collect();
    let owners: Vec<_> = city
        .depots
        .iter()
        .filter_map(|&depot| sim.read::<BuildingInfos>().owner(depot))
        .collect();
    if residents.is_empty() || owners.len() != city.depots.len() {
        return Err("the saturation fixture has no souls to depart".into());
    }
    let employer = SoulID::GoodsCompany(city.employer);
    let trade = |buyer, seller| Trade {
        buyer: TradeTarget(buyer),
        seller: TradeTarget(seller),
        qty: 1,
        kind: item,
        money_delta: prototypes::Money::ZERO,
    };
    let company = &mut sim.world_mut_unchecked().companies[city.employer];
    for i in 0..SOLD_TRADES {
        let buyer = if i % 2 == 0 {
            SoulID::Human(residents[i / 2 % residents.len()])
        } else {
            owners[i / 2 % owners.len()]
        };
        company.sold.0.push(trade(buyer, employer));
    }
    Ok(total)
}

/// No human still names a closed site as a workplace or as the target of a trip.
fn check_no_stale(sim: &Simulation, sites: &[BuildingID], tag: &str) -> Result<(), String> {
    for (id, human) in sim.world().humans.iter() {
        let stale = human
            .work
            .as_ref()
            .is_some_and(|work| sites.contains(&work.workplace))
            || sites
                .iter()
                .any(|&site| human.router.target_dest == Some(Destination::Building(site)));
        if stale {
            return Err(format!("{tag}: {id:?} still names a closed site"));
        }
    }
    Ok(())
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    /// 40 simultaneous losses with cargo and company saturation.
    Saturate,
    /// The same, with humans and companies spawned and despawned every tick.
    Churn,
    /// A tower with no vacancy anywhere: all its residents depart.
    Tower,
    /// Mixed-use sites closed in one tick and in consecutive ticks.
    Mixed,
    /// 36 simultaneous fire losses, closed by the fire.
    Fire,
    /// A pending site demolished before its settlement.
    Demolished,
}

impl Kind {
    fn label(self) -> &'static str {
        match self {
            Kind::Saturate => "saturate",
            Kind::Churn => "churn",
            Kind::Tower => "tower",
            Kind::Mixed => "mixed",
            Kind::Fire => "fire",
            Kind::Demolished => "demolished",
        }
    }
}

/// What one window recorded.
struct Window {
    kind: Kind,
    agents: usize,
    humans: usize,
    meters: Vec<SettleMeter>,
    peaks: Peaks,
    starts: Vec<PassStart>,
    passes: Vec<PassRecord>,
    closings: Vec<Closing>,
    local_overrun: u32,
    max_local_units: u32,
    index_units: u64,
    scanned: u64,
    scan_bound: u64,
    peak_settle_units: u32,
    /// Informational wall time of whole ticks.
    median_quiet_ms: f64,
    max_quiet_ms: f64,
    max_settle_ms: f64,
    /// Informational: the time `closure_update` itself took on a settlement tick.
    median_closure_ms: f64,
    max_closure_ms: f64,
    cuts: usize,
}

impl Window {
    fn new(kind: Kind, city: &ClosureCity, tracker: Tracker, sim: &Simulation) -> Self {
        let sweeps = sim.read::<ClosureSweeps>();
        let mut quiet = tracker.quiet_ms.clone();
        quiet.sort_by(f64::total_cmp);
        let mut closure = tracker.closure_ms.clone();
        closure.sort_by(f64::total_cmp);
        Self {
            median_closure_ms: closure.get(closure.len() / 2).copied().unwrap_or(0.0),
            max_closure_ms: closure.last().copied().unwrap_or(0.0),
            kind,
            agents: city.agents,
            humans: city.humans,
            peaks: tracker.peaks(),
            max_settle_ms: tracker.max_settle_ms,
            median_quiet_ms: quiet.get(quiet.len() / 2).copied().unwrap_or(0.0),
            max_quiet_ms: quiet.last().copied().unwrap_or(0.0),
            meters: tracker.meters,
            starts: tracker.starts,
            passes: sweeps.meters.passes.clone(),
            closings: Vec::new(),
            local_overrun: sweeps.meters.max_local_overrun,
            max_local_units: sweeps.meters.max_closure_local_units,
            index_units: sweeps.meters.closure_index_units,
            scanned: sweeps.meters.evictee_candidates_scanned,
            scan_bound: 0,
            peak_settle_units: sweeps.meters.peak_settle_units,
            cuts: 0,
        }
    }
}

fn vacancy_scan_bound(sim: &Simulation, sites: &[BuildingID]) -> u64 {
    let infos = sim.read::<BuildingInfos>();
    sites
        .iter()
        .map(|&site| {
            64 + 32
                * infos
                    .get(site)
                    .map_or(0, |info| info.residents.len() as u64)
        })
        .sum()
}

/// A site of `sites` closed by something other than a command: where its settlement is owed.
fn note_closings(sim: &Simulation, sites: &[BuildingID], noted: &mut Vec<Closing>) {
    let now = simulation::diagnostics::elapsed_tick(sim).0;
    let sweeps = sim.read::<ClosureSweeps>();
    for &site in sites {
        if noted.iter().any(|closing| closing.site == site) {
            continue;
        }
        let closed = sim
            .map()
            .get(site)
            .is_some_and(|building| building.kind == BuildingKind::SiteRemnant);
        if !closed {
            continue;
        }
        let pass = match &sweeps.pass {
            Some(pass) if pass.batch.sites.contains_key(&site) => pass.id,
            _ if sweeps.next.sites.contains_key(&site) => sweeps.next_pass_id,
            _ => sweeps.meters.last.pass,
        };
        noted.push(Closing {
            site,
            tick: now,
            pass,
        });
    }
}

/// Runs one window from the saved city: closes its sites, takes its cuts, drives the sweep to
/// idle, and checks each cut resumes to the same hashes.
fn run_window(
    ctx: &mut ScenarioCtx,
    city: &ClosureCity,
    kind: Kind,
    seen: &mut std::collections::BTreeSet<&'static str>,
) -> Result<Window, String> {
    ctx.sim = restore(&city.bytes)?;
    let tag = format!("{} agents, {} window", city.agents, kind.label());
    if kind == Kind::Demolished {
        return demolished_window(ctx, city, seen);
    }
    let mut cuts: Vec<Cut> = Vec::new();
    let mut closings = Vec::new();
    let mut cargo = 0;
    let sites: Vec<BuildingID> = match kind {
        Kind::Saturate | Kind::Churn => {
            cargo = arm_saturation(&mut ctx.sim, city)?;
            city.sites.iter().chain(&city.depots).copied().collect()
        }
        Kind::Tower => vec![city.tower],
        Kind::Mixed => city.mixed.clone(),
        Kind::Fire => city.sites.clone(),
        Kind::Demolished => unreachable!(),
    };
    let scan_bound = vacancy_scan_bound(&ctx.sim, &sites);
    let residents_before: Vec<HumanID> = sites
        .iter()
        .flat_map(|&site| residents_of(&ctx.sim, site))
        .collect();
    let mut tracker = Tracker::new(cargo);
    let idle = |ctx: &ScenarioCtx| ctx.sim.read::<ClosureSweeps>().is_idle();
    // A timeout, not a gate: the passes' own completion bound is what is checked.
    let limit = 20_000;

    match kind {
        Kind::Saturate | Kind::Churn | Kind::Tower => {
            closings = close_sites(ctx, &sites)?;
            let churn = kind == Kind::Churn;
            let initial: std::collections::BTreeSet<HumanID> =
                ctx.sim.world().humans.keys().collect();
            if !churn {
                take_cut(&mut cuts, "no_pass", &ctx.sim, &tag)?;
            }
            // The churn list: the last slots that are not employed and do not live in a site.
            let mut victims: Vec<HumanID> = Vec::new();
            if churn {
                victims = ctx
                    .sim
                    .world()
                    .humans
                    .iter()
                    .filter(|(_, human)| {
                        human.work.is_none() && !city.sites.contains(&human.home.house)
                    })
                    .map(|(id, _)| id)
                    .collect();
                let from = victims.len().saturating_sub(CHURN_HUMANS);
                victims.drain(..from);
            }
            let (mut revive, mut spawned, mut despawned, mut replaced) =
                (None::<BuildingID>, 0u32, 0u32, 0u32);
            settle_loop(
                ctx,
                &mut tracker,
                &tag,
                limit,
                idle,
                |ctx, index| {
                    // The churn starts once the pass has: its lists are what the pass found.
                    if !churn || ctx.sim.read::<ClosureSweeps>().pass.is_none() {
                        return Ok(());
                    }
                    // A human leaves and the home it left takes a newcomer, whose slot lies past
                    // the end the pass recorded.
                    if let Some(home) = revive.take() {
                        spawned += u32::from(spawn_human(&mut ctx.sim, home).is_some());
                    }
                    if let Some(gone) = victims.pop() {
                        let home = ctx.sim.world().humans.get(gone).map(|h| h.home.house);
                        if let Some(home) = home {
                            revive = Some(home);
                            despawn_human(&mut ctx.sim, gone);
                            despawned += 1;
                        }
                    }
                    // A company closes and its building takes a new one: a company slot freed and
                    // another added while the pass runs.
                    let depot = city.churn[index as usize % city.churn.len()];
                    let owner = ctx.sim.read::<BuildingInfos>().owner(depot);
                    if let Some(SoulID::GoodsCompany(company)) = owner {
                        despawn_company(&mut ctx.sim, company);
                        replaced += 1;
                    }
                    Ok(())
                },
                |ctx, tracker| {
                    if churn {
                        return Ok(());
                    }
                    let Some(start) = tracker.starts.last() else {
                        return Ok(());
                    };
                    let (running, partial) = {
                        let sweeps = ctx.sim.read::<ClosureSweeps>();
                        let partial = sweeps.pass.as_ref().is_some_and(|p| p.company_partial);
                        (sweeps.pass.is_some(), partial)
                    };
                    let (humans, companies) = (start.visited_humans, start.visited_companies);
                    if running && start.cargo > 0 && 0 < start.released && start.released < start.cargo
                    {
                        take_cut(&mut cuts, "mid_cargo", &ctx.sim, &tag)?;
                    }
                    if running && (partial || (0 < companies && companies < start.companies)) {
                        take_cut(&mut cuts, "mid_companies", &ctx.sim, &tag)?;
                    }
                    if running && 0 < humans && humans < start.humans {
                        take_cut(&mut cuts, "mid_humans", &ctx.sim, &tag)?;
                    }
                    Ok(())
                },
            )?;
            // Newcomers are the humans that did not exist when the window began, whether this loop
            // spawned them or the city refilled a vacancy the loop made.
            let newcomers = ctx
                .sim
                .world()
                .humans
                .keys()
                .filter(|id| !initial.contains(id))
                .count();
            if churn && (newcomers == 0 || despawned == 0 || replaced == 0) {
                return Err(format!(
                    "{tag}: the churn did nothing ({newcomers} newcomers, {spawned} spawned, {despawned} despawned, {replaced} companies)"
                ));
            }
        }
        Kind::Mixed => {
            // Three sites close together; a tick later two more; a tick after that one more. The
            // later batches wait for the running pass and merge into the pass after it.
            let groups = [&city.mixed[..3], &city.mixed[3..5], &city.mixed[5..]];
            for (index, group) in groups.into_iter().enumerate() {
                closings.extend(close_sites(ctx, group)?);
                if index + 1 < groups.len() {
                    step_tick(ctx, &mut tracker, &tag)?;
                }
            }
            {
                let sweeps = ctx.sim.read::<ClosureSweeps>();
                let running = sweeps.pass.as_ref().map(|pass| pass.batch.sites.len());
                if running != Some(3) || sweeps.next.sites.len() != 3 {
                    return Err(format!(
                        "{tag}: the batches did not queue behind the first pass ({running:?} running, {} waiting)",
                        sweeps.next.sites.len()
                    ));
                }
            }
            settle_loop(
                ctx,
                &mut tracker,
                &tag,
                limit,
                idle,
                |_, _| Ok(()),
                |ctx, tracker| {
                    let boundary = {
                        let sweeps = ctx.sim.read::<ClosureSweeps>();
                        sweeps.pass.is_none() && !sweeps.is_idle()
                    };
                    if boundary && !tracker.starts.is_empty() {
                        take_cut(&mut cuts, "pass_boundary", &ctx.sim, &tag)?;
                    }
                    Ok(())
                },
            )?;
        }
        Kind::Fire => {
            // The fires close the sites: 36 offered in one tick collapse together.
            for &site in &sites {
                if !offer_fixture_fire(&ctx.sim, site) {
                    return Err(format!("{tag}: offer refused at {site:?}"));
                }
            }
            let all_closed = |sim: &Simulation| {
                sites.iter().all(|&site| {
                    sim.map()
                        .get(site)
                        .is_some_and(|building| building.kind == BuildingKind::SiteRemnant)
                })
            };
            settle_loop(
                ctx,
                &mut tracker,
                &tag,
                60_000,
                |ctx| all_closed(&ctx.sim) && idle(ctx),
                |_, _| Ok(()),
                |ctx, tracker| {
                    note_closings(&ctx.sim, &sites, &mut closings);
                    let running = ctx.sim.read::<ClosureSweeps>().pass.is_some();
                    let halfway = tracker
                        .starts
                        .last()
                        .is_some_and(|s| 0 < s.visited_humans && s.visited_humans < s.humans);
                    if running && halfway {
                        take_cut(&mut cuts, "mid_humans", &ctx.sim, &tag)?;
                    }
                    Ok(())
                },
            )?;
        }
        Kind::Demolished => unreachable!(),
    }
    tracker.finish(&tag)?;
    check_no_stale(&ctx.sim, &sites, &tag)?;
    if matches!(kind, Kind::Saturate | Kind::Churn | Kind::Tower) {
        for &id in &residents_before {
            if ctx.sim.get(id).is_some() {
                return Err(format!("{tag}: resident {id:?} of a closed site is still here"));
            }
        }
    }
    let mut window = Window::new(kind, city, tracker, &ctx.sim);
    window.closings = closings;
    window.scan_bound = scan_bound;
    window.cuts = cuts.len();
    verify_cuts(cuts, &ctx.sim, &tag, seen)?;
    Ok(window)
}

/// A loss waits in the queue behind a long pass, is demolished (paid clearance finishes) before
/// its settlement, and a save taken then resumes to the uninterrupted run.
///
/// The sweep must stay unsettled for the whole clearance, which takes at least 30 game minutes
/// (3,000 ticks) and more for a larger footprint: no pass lasts that long at the real budget. The
/// first pass runs two ticks at the default budget, the second loss queues behind it, and then the
/// budget is zero, a stalled sweep, until the clearance finishes. The cut is taken then; the default
/// budget is restored in both arms and the sweep drains.
fn demolished_window(
    ctx: &mut ScenarioCtx,
    city: &ClosureCity,
    seen: &mut std::collections::BTreeSet<&'static str>,
) -> Result<Window, String> {
    use simulation::souls::demolition::demolition_quote;

    let tag = format!("{} agents, demolished window", city.agents);
    let (first, second) = (city.sites[0], city.sites[1]);
    let minutes = u64::from(
        demolition_quote(&ctx.sim, second)
            .map_err(|error| format!("{tag}: quote {error:?}"))?
            .quote
            .minutes,
    );
    let scan_bound = vacancy_scan_bound(&ctx.sim, &[first, second]);
    close_sites(ctx, &[first])?;
    ctx.run_ticks(2);
    close_sites(ctx, &[second])?;
    {
        let sweeps = ctx.sim.read::<ClosureSweeps>();
        if sweeps.pass.is_none() || !sweeps.next.sites.contains_key(&second) {
            return Err(format!("{tag}: the second loss is not queued behind a running pass"));
        }
    }
    ctx.sim.write::<ClosureSweeps>().budget = SettleBudget { units: 0, floor: 0 };
    let mut cuts = Vec::new();
    let mut waited = 0;
    while ctx.sim.map().get(second).is_some() {
        if waited > minutes * prototypes::TICKS_PER_MINUTE + 2_000 {
            return Err(format!("{tag}: the paid clearance never finished"));
        }
        ctx.run_ticks(1);
        waited += 1;
    }
    if !ctx.sim.read::<ClosureSweeps>().pending_site(second) {
        return Err(format!("{tag}: the site was settled before its clearance finished"));
    }
    take_cut(&mut cuts, "demolished_pending", &ctx.sim, &tag)?;
    ctx.sim.write::<ClosureSweeps>().budget = SettleBudget::default();
    let mut ticks = 0u64;
    while !ctx.sim.read::<ClosureSweeps>().is_idle() {
        if ticks > 20_000 {
            return Err(format!("{tag}: the sweep did not drain after the budget was restored"));
        }
        ctx.run_ticks(1);
        ticks += 1;
    }
    check_no_stale(&ctx.sim, &[first, second], &tag)?;
    let mut window = Window::new(Kind::Demolished, city, Tracker::new(0), &ctx.sim);
    window.cuts = cuts.len();
    window.scan_bound = scan_bound;
    verify_cuts(cuts, &ctx.sim, &tag, seen)?;
    eprintln!("P9 closure {tag}: the paid clearance finished after {waited} ticks, then the sweep drained in {ticks}");
    Ok(window)
}

/// Every counter gate of one window. They are invariants of the sweep or are relative to the
/// window's own sites and passes; none is an absolute number of milliseconds or records.
fn check_window(w: &Window) -> Result<(), String> {
    let tag = format!("{} agents, {} window", w.agents, w.kind.label());
    if w.kind == Kind::Demolished {
        // The sweep ran on a stalled budget by design, so its per-tick and completion bounds are
        // not what this window is about. Its two losses still do local work only.
        if w.local_overrun != 0 || w.scanned > w.scan_bound || w.index_units != 2 {
            return Err(format!(
                "{tag}: closure work not local: {} local units (largest per-site overrun {}), {} index lookups for 2 sites, {} candidates scanned (bound {})",
                w.max_local_units, w.local_overrun, w.index_units, w.scanned, w.scan_bound
            ));
        }
        return Ok(());
    }
    if w.peak_settle_units > SETTLE_UNITS || w.peaks.units > SETTLE_UNITS {
        return Err(format!(
            "{tag}: peak settle units {} (meter) and {} (ticks) exceed the budget {SETTLE_UNITS}",
            w.peak_settle_units, w.peaks.units
        ));
    }
    check_pass_bounds(&w.passes, &tag)?;
    if w.passes.len() != w.starts.len() || w.passes.is_empty() {
        return Err(format!(
            "{tag}: {} passes finished for {} starts",
            w.passes.len(),
            w.starts.len()
        ));
    }
    // No visit at a slot at or above the pass's end, and no more visits than slots.
    for record in &w.passes {
        let start = w.starts.iter().find(|start| start.id == record.id).ok_or_else(|| {
            format!("{tag}: pass {} has no recorded start", record.id)
        })?;
        if start.visited_humans > record.human_end || start.visited_companies > record.company_end {
            return Err(format!("{tag}: more visits than slots: {start:?} {record:?}"));
        }
        for meter in w.meters.iter().filter(|meter| meter.pass == record.id) {
            let high = |slot: Option<u32>, end: u32| slot.is_some_and(|slot| slot >= end);
            if high(meter.max_human_slot, record.human_end)
                || high(meter.max_company_slot, record.company_end)
            {
                return Err(format!("{tag}: a slot at or above the pass end: {meter:?} {record:?}"));
            }
        }
    }
    // A site closed at tick t is settled by t + 2 t_pass + 2: it waits at most for the pass that
    // was running, then runs in its own, and both are recorded.
    for closing in &w.closings {
        let own = w
            .passes
            .iter()
            .find(|record| record.id == closing.pass)
            .ok_or_else(|| format!("{tag}: no pass {} for {:?}", closing.pass, closing.site))?;
        let running = closing
            .pass
            .checked_sub(1)
            .and_then(|id| w.passes.iter().find(|record| record.id == id));
        let t_pass = own.t_pass.max(running.map_or(0, |record| record.t_pass));
        if own.finished > closing.tick + 2 * t_pass + 2 {
            return Err(format!(
                "{tag}: {:?} closed at tick {} was settled at tick {}, bound {}",
                closing.site,
                closing.tick,
                own.finished,
                closing.tick + 2 * t_pass + 2
            ));
        }
    }
    // The ticks a window settles are the passes' ticks: each at most `t_pass + 1` (a pass that
    // starts on tick s and finishes on tick f has f - s + 1 ticks and f - s <= t_pass).
    let allowed: u64 = w.passes.iter().map(|record| record.t_pass + 1).sum();
    if w.meters.len() as u64 > allowed {
        return Err(format!(
            "{tag}: {} settlement ticks exceed the passes' bound {allowed}",
            w.meters.len()
        ));
    }
    // A loss does synchronous work only for its own people, and indexes only its own site.
    let sites: u64 = w.passes.iter().map(|record| u64::from(record.sites)).sum();
    if w.local_overrun != 0 || w.index_units != sites || w.scanned > w.scan_bound {
        return Err(format!(
            "{tag}: closure work not local: {} local units (largest per-site overrun {}), {} index lookups for {sites} sites, {} candidates scanned (bound {})",
            w.max_local_units, w.local_overrun, w.index_units, w.scanned, w.scan_bound
        ));
    }
    let saturated_ticks = |class: usize| {
        w.meters
            .iter()
            .filter(|meter| meter.class_units[class] >= SETTLE_FLOOR)
            .count()
    };
    match w.kind {
        Kind::Saturate | Kind::Churn => {
            if w.passes.len() != 1 || w.passes[0].sites as usize != HOUSE_LOSSES + DEPOT_LOSSES {
                return Err(format!("{tag}: 40 simultaneous losses made {:?}", w.passes));
            }
            // Every staged cargo record was released, and the employer's sold ledger was scrubbed.
            let pass = w.passes[0];
            if pass.cargo_records_released != u64::from(SHIPMENTS_PER_DEPOT) * DEPOT_LOSSES as u64
                || pass.trade_records_removed < SOLD_TRADES as u64
            {
                return Err(format!("{tag}: the saturation fixture settled only {pass:?}"));
            }
            // Cargo and company saturation: both classes held at least their floor for several ticks.
            if saturated_ticks(CARGO) < 4 || saturated_ticks(COMPANIES) < 4 {
                return Err(format!(
                    "{tag}: cargo saturated its floor for {} ticks and companies for {}",
                    saturated_ticks(CARGO),
                    saturated_ticks(COMPANIES)
                ));
            }
        }
        Kind::Mixed => {
            let [first, second] = w.passes[..] else {
                return Err(format!("{tag}: {} passes for two batches", w.passes.len()));
            };
            if first.sites != 3 || second.sites != 3 || first.id >= second.id || second.started != first.finished + 1
            {
                return Err(format!("{tag}: batches did not merge into passes in order: {first:?} {second:?}"));
            }
        }
        Kind::Tower | Kind::Fire | Kind::Demolished => {}
    }
    Ok(())
}

/// Vary the population after capturing the same 40-loss pass in every arm.
fn compare_fixed_human_end(ctx: &mut ScenarioCtx, city: &ClosureCity) -> Result<(), String> {
    use simulation::souls::lifecycle::closure_update;

    ctx.sim = restore(&city.bytes)?;
    arm_saturation(&mut ctx.sim, city)?;
    let sites: Vec<_> = city.sites.iter().chain(&city.depots).copied().collect();
    close_sites(ctx, &sites)?;
    ctx.run_ticks(1);
    let (initial, human_end) = {
        let sweeps = ctx.sim.read::<ClosureSweeps>();
        let pass = sweeps
            .pass
            .as_ref()
            .ok_or("fixed-end sweep did not start")?;
        (sweeps.meters.last, pass.human_end)
    };
    // Apply housing commands without advancing the schedule or admitting immigrants.
    let (mut lots, existing) = {
        let map = ctx.sim.map();
        (
            map.lots().keys().collect::<Vec<_>>(),
            map.buildings()
                .keys()
                .collect::<std::collections::BTreeSet<_>>(),
        )
    };
    lots.sort_unstable();
    lots.truncate((AGENT_SIZES[2] - AGENT_SIZES[0]).div_ceil(2));
    let commands: Vec<_> = lots.into_iter().map(WorldCommand::MapBuildHouse).collect();
    ctx.sim.apply_commands(&commands);
    let extra_homes: Vec<_> = ctx
        .sim
        .map()
        .buildings()
        .iter()
        .filter(|(site, building)| building.kind == BuildingKind::House && !existing.contains(site))
        .map(|(site, _)| site)
        .collect();
    let first = ctx
        .sim
        .encode_slot(SnapshotRevision::new(1))
        .map_err(|error| error.to_string())?
        .into_snapshot_bytes();

    let mut reference = Vec::new();
    for agents in AGENT_SIZES {
        ctx.sim = restore(&first)?;
        let target = ctx.sim.world().humans.len() + agents - AGENT_SIZES[0];
        for &home in &extra_homes {
            while ctx.sim.world().humans.len() < target && spawn_human(&mut ctx.sim, home).is_some()
            {
            }
        }
        if ctx.sim.world().humans.len() != target {
            return Err(format!(
                "fixed-end sweep could not populate its {agents}-agent arm"
            ));
        }
        let mut meters = vec![initial];
        for _ in 0..20_000 {
            if ctx.sim.read::<ClosureSweeps>().is_idle() {
                break;
            }
            // Advance the clock and isolate the settlement phase from new market matches.
            let tick = prototypes::Tick(ctx.sim.get_tick() + 1);
            *ctx.sim.write::<prototypes::GameTime>() = prototypes::GameTime::new(tick);
            closure_update(&mut ctx.sim);
            meters.push(ctx.sim.read::<ClosureSweeps>().meters.last);
        }
        let sweeps = ctx.sim.read::<ClosureSweeps>();
        if !sweeps.is_idle() {
            return Err(format!("fixed-end sweep stalled at {agents} agents"));
        }
        check_pass_bounds(&sweeps.meters.passes, "fixed-end closure sweep")?;
        if sweeps.meters.passes.last().map(|pass| pass.human_end) != Some(human_end) {
            return Err(format!(
                "fixed-end sweep changed human_end for {agents} agents"
            ));
        }
        if agents == AGENT_SIZES[0] {
            reference = meters;
        } else if reference != meters {
            return Err(format!(
                "settlement counters changed at {agents} agents with human_end {human_end}"
            ));
        }
        eprintln!("P9 closure fixed human_end {human_end}: {agents} agents, {} identical settlement slices", reference.len());
    }
    Ok(())
}

/// What the three population sizes must agree on. The budget is the constant of the sweep and
/// `human_end` is the only thing that differs, so while every class has work the units each class
/// gets in a tick are identical, the work of the busiest tick does not grow with the population,
/// and the ticks a pass needs grow by at most one per `F` extra human slots.
fn compare_sizes(windows: &[Window]) -> Result<(), String> {
    let prefix = |w: &Window| {
        w.meters
            .iter()
            .take_while(|meter| meter.class_had_work == [true; 3])
            .count()
    };
    let common = windows.iter().map(prefix).min().unwrap_or(0);
    if common < 4 {
        return Err(format!("only {common} ticks have work in every class at every size"));
    }
    let smallest = &windows[0];
    for w in &windows[1..] {
        for tick in 0..common {
            let (a, b) = (&smallest.meters[tick], &w.meters[tick]);
            if a.class_units != b.class_units || a.settle_units != b.settle_units {
                return Err(format!(
                    "settlement tick {tick} differs between {} and {} agents: {:?} against {:?}",
                    smallest.agents, w.agents, a.class_units, b.class_units
                ));
            }
        }
        let (a, b) = (smallest.peaks, w.peaks);
        if b.units != a.units
            || b.human_slots > SETTLE_UNITS
            || b.company_slots > a.company_slots
            || b.cargo_records > a.cargo_records
            || b.entity_records > SETTLE_UNITS
            || w.local_overrun != 0
        {
            return Err(format!(
                "work per settlement tick grew from {} to {} agents: {a:?} to {b:?}, local units {} to {}",
                smallest.agents, w.agents, smallest.max_local_units, w.max_local_units
            ));
        }
    }
    for pair in windows.windows(2) {
        let [a, b] = pair else { unreachable!() };
        let (ticks_a, ticks_b) = (a.meters.len() as u64, b.meters.len() as u64);
        let extra_slots = u64::from(b.passes[0].human_end - a.passes[0].human_end);
        if ticks_b < ticks_a || ticks_b - ticks_a > extra_slots.div_ceil(u64::from(SETTLE_FLOOR)) {
            return Err(format!(
                "settlement ticks went from {ticks_a} to {ticks_b} for {extra_slots} more human slots"
            ));
        }
    }
    Ok(())
}

fn record_window(ctx: &mut ScenarioCtx, w: &Window) {
    ctx.sample(&format!("closure_{}_{}", w.agents, w.kind.label()));
    let longest = w
        .passes
        .iter()
        .map(|pass| pass.finished - pass.started)
        .max()
        .unwrap_or(0);
    let peaks = w.peaks;
    ctx.samples.last_mut().unwrap().extra.extend([
        ("agents".into(), w.humans as f64),
        ("settle_ticks".into(), w.meters.len() as f64),
        ("passes".into(), w.passes.len() as f64),
        ("longest_pass_ticks".into(), longest as f64),
        ("peak_settle_units".into(), f64::from(peaks.units)),
        ("peak_human_slots".into(), f64::from(peaks.human_slots)),
        ("peak_company_slots".into(), f64::from(peaks.company_slots)),
        ("peak_trade_records".into(), f64::from(peaks.trade_records)),
        ("peak_cargo_records".into(), f64::from(peaks.cargo_records)),
        ("peak_entity_records".into(), f64::from(peaks.entity_records)),
        ("max_closure_local_units".into(), f64::from(w.max_local_units)),
        ("closure_index_units".into(), w.index_units as f64),
        ("evictee_candidates_scanned".into(), w.scanned as f64),
        ("cuts_resumed".into(), w.cuts as f64),
        ("median_quiet_tick_ms".into(), w.median_quiet_ms),
        ("max_quiet_tick_ms".into(), w.max_quiet_ms),
        ("max_settle_tick_ms".into(), w.max_settle_ms),
        ("median_closure_update_ms".into(), w.median_closure_ms),
        ("max_closure_update_ms".into(), w.max_closure_ms),
    ]);
    eprintln!(
        "P9 closure {} agents, {}: {} humans, {} settle ticks, {} passes (longest {longest}), peaks {peaks:?}, \
         local units {} (largest per-site overrun {}), scanned {}, cuts {}; wall ms (informational): quiet tick median {:.3}, \
         slowest quiet tick {:.3}, slowest settlement tick {:.3}, closure_update median {:.3} and slowest {:.3}",
        w.agents,
        w.kind.label(),
        w.humans,
        w.meters.len(),
        w.passes.len(),
        w.max_local_units,
        w.local_overrun,
        w.scanned,
        w.cuts,
        w.median_quiet_ms,
        w.max_quiet_ms,
        w.max_settle_ms,
        w.median_closure_ms,
        w.max_closure_ms,
    );
}

/// Closure scale: at 2.5k, 5k and 10k agents, six windows over one saved city each. Settlement is
/// staged in the closure sweep (P9B-0a2 section 3.3), so the counters of every tick are bounded by
/// the one budget and flat in the population, every pass meets its completion bound, and a save
/// taken at each named point resumes to the uninterrupted hashes.
fn run_closure_scale(ctx: &mut ScenarioCtx) -> Result<(), String> {
    retain_fire_systems(ctx);
    let mut saturated = Vec::new();
    for agents in AGENT_SIZES {
        let city = closure_city(ctx, agents)?;
        let mut seen = std::collections::BTreeSet::new();
        for kind in [
            Kind::Saturate,
            Kind::Churn,
            Kind::Tower,
            Kind::Mixed,
            Kind::Fire,
            Kind::Demolished,
        ] {
            let window = run_window(ctx, &city, kind, &mut seen)?;
            check_window(&window)?;
            record_window(ctx, &window);
            if kind == Kind::Saturate {
                saturated.push(window);
            }
        }
        if agents == AGENT_SIZES[0] {
            compare_fixed_human_end(ctx, &city)?;
        }
        // The named cuts of the plan, every one taken and resumed at this size.
        let named = [
            "no_pass",
            "mid_humans",
            "mid_companies",
            "mid_cargo",
            "pass_boundary",
            "demolished_pending",
        ];
        if let Some(missing) = named.iter().find(|name| !seen.contains(*name)) {
            return Err(format!("{agents} agents: the {missing} cut was never taken"));
        }
    }
    compare_sizes(&saturated)
}
