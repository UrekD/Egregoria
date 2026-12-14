use geom::{vec2, vec3, Vec2, OBB};
use prototypes::{
    try_prototype, BuildingGen, GameTime, GoodsCompanyID, ServiceID, ServiceKind, Tick,
    TICKS_PER_HOUR, TICKS_PER_MINUTE,
};
use simulation::economy::jobtiers::migrate_filled_jobs;
use simulation::economy::{budget_update, Budget, BudgetCategory};
use simulation::garbage::{elapsed_ticks, ServiceTripPhase};
use simulation::health::{
    commission_ambulances, CaseOrigin, CaseStatus, Conditions, HealthFleet, Severity,
};
use simulation::map::{
    BuildingID, BuildingKind, LanePatternBuilder, Map, ProjectFilter, RoadID, ZoneKind,
};
use simulation::map_dynamic::{service_reach_sources, BuildingInfos};
use simulation::souls::demolition::{demolition_quote, demolition_status};
use simulation::souls::desire::{Work, WorkKind};
use simulation::souls::development::{remove_site, RemovalCause};
use simulation::souls::goods_company::{company_soul, company_system};
use simulation::souls::happiness::Happiness;
use simulation::souls::human::spawn_human;
use simulation::souls::lifecycle::despawn_human;
use simulation::souls::residence::on_house_built;
use simulation::transportation::Location;
use simulation::world_command::WorldCommand;
use simulation::{
    CompanyID, HumanID, ParCommandBuffer, Simulation, SimulationOptions, SnapshotRevision, SoulID,
    VehicleEnt,
};

use crate::{Scenario, ScenarioCtx};

const OPTIONS: SimulationOptions = SimulationOptions {
    terrain_size: 1,
    save_replay: false,
    ..SimulationOptions::LEGACY
};
const RESPONSE_TARGET: u64 = 25 * TICKS_PER_MINUTE;
const CASES_PER_LAYOUT: usize = 20;

pub const CARE: (Scenario, SimulationOptions) = (
    Scenario {
        name: "p9_health_care",
        run,
    },
    OPTIONS,
);

fn site(
    sim: &Simulation,
    x: f32,
    y: f32,
    road: RoadID,
    kind: BuildingKind,
    door_y: f32,
) -> Result<BuildingID, String> {
    let site = sim
        .write::<Map>()
        .build_special_building(
            &OBB::new(vec2(x, y), Vec2::Y, 20.0, 20.0),
            kind,
            BuildingGen::NoWalkway {
                door_pos: vec2(0.0, door_y),
            },
            None,
            Some(road),
        )
        .ok_or_else(|| format!("could not place health fixture building at ({x}, {y})"))?;
    sim.write::<BuildingInfos>().insert(site);
    Ok(site)
}

fn operator(
    sim: &mut Simulation,
    site: BuildingID,
    proto: GoodsCompanyID,
) -> Result<CompanyID, String> {
    match company_soul(sim, site, proto) {
        Some(SoulID::GoodsCompany(company)) => Ok(company),
        _ => Err("could not start health fixture operator".into()),
    }
}

fn home(sim: &Simulation, x: f32, y: f32, road: RoadID, door_y: f32) -> Result<BuildingID, String> {
    let house = site(sim, x, y, road, BuildingKind::House, door_y)?;
    on_house_built(sim, house);
    Ok(house)
}

fn hire(sim: &mut Simulation, workplace: BuildingID, company: CompanyID, people: &[HumanID]) {
    let world = sim.world_mut_unchecked();
    for &person in people {
        world.edit_human(person, |human| {
            human.work = Some(Work::new(workplace, WorkKind::Worker, 0.0));
        });
    }
    world.companies[company].workers.0 = people.to_vec();
}

fn move_inside(sim: &mut Simulation, person: HumanID, site: BuildingID) {
    let door = sim.map().get(site).unwrap().door_pos;
    let Location::Building(previous) = sim.get(person).unwrap().location else {
        panic!("fixture resident is already travelling");
    };
    let mut infos = sim.write::<BuildingInfos>();
    infos.get_out(previous, person.into());
    infos.get_in(site, person.into());
    drop(infos);
    sim.world_mut_unchecked().edit_human(person, |human| {
        human.location = Location::Building(site);
        human.trans.pos = door;
    });
}

struct Town {
    clinic: BuildingID,
    company: CompanyID,
    road: RoadID,
    crew: Vec<HumanID>,
    patients: Vec<HumanID>,
}

fn health_system(name: &str) -> bool {
    matches!(
        name,
        "health_update"
            | "transport_grid_synchronize"
            | "vehicle_decision_system"
            | "vehicle_state_update_system"
            | "itinerary_update"
            | "lane_scoring_update"
            | "closure_update"
            | "update_map"
    )
}

fn prepare(ctx: &mut ScenarioCtx, longer: bool) -> Result<Town, String> {
    ctx.sim = Simulation::new_authored_flat(1, if longer { 13 } else { 0 })
        .map_err(|error| error.to_string())?;
    // Pin the rosters and trips under test. Keep the actual ambulance, route,
    // movement and closure systems. Crew are already at work at each shift cut.
    ctx.retain_systems(health_system);
    let sim = &mut ctx.sim;
    let (start, end, back) = if longer {
        (120.0, 315.0, 196.0)
    } else {
        (140.0, 302.0, 188.0)
    };
    let roads = {
        let mut map = sim.write::<Map>();
        let pattern = LanePatternBuilder::default().speed_limit(14.0).build();
        let points = [
            vec3(start, 115.0, 0.0),
            vec3(end, 115.0, 0.0),
            vec3(end, back, 0.0),
            vec3(start, back, 0.0),
            vec3(start, 115.0, 0.0),
        ];
        points
            .windows(2)
            .map(|pair| {
                let from = map.project(pair[0], 0.0, ProjectFilter::ALL);
                let to = map.project(pair[1], 0.0, ProjectFilter::ALL);
                map.try_connect(from, to, None, &pattern)
                    .map(|connection| connection.road)
                    .map_err(|error| format!("health fixture road: {error:?}"))
            })
            .collect::<Result<Vec<_>, _>>()?
    };
    let clinic_proto = GoodsCompanyID::new("clinic");
    let clinic = site(
        sim,
        220.0,
        147.0,
        roads[0],
        BuildingKind::GoodsCompany(clinic_proto),
        -9.0,
    )?;
    let company = operator(sim, clinic, clinic_proto)?;
    // The local treatment clinic is downstream of both pickup addresses.
    // The fleet returns to its own apron after handover.
    site(
        sim,
        start + 15.0,
        147.0,
        roads[0],
        BuildingKind::GoodsCompany(clinic_proto),
        -9.0,
    )?;
    // A clinic only treats patients while its power network is live: a net
    // that consumes more than it produces blacks out and the clinic stops
    // being operational. Every real clinic has generation, so the fixture
    // road gets a staffed coal plant the way the health unit tests do.
    let plant_proto = GoodsCompanyID::new("coal-power-plant");
    let plant = site(
        sim,
        249.0,
        147.0,
        roads[0],
        BuildingKind::GoodsCompany(plant_proto),
        -9.0,
    )?;
    let plant_company = operator(sim, plant, plant_proto)?;
    let plant_house = home(sim, 299.0, back + 25.0, roads[2], -9.0)?;
    let plant_worker =
        spawn_human(sim, plant_house).ok_or("could not spawn plant employee")?;
    hire(sim, plant, plant_company, &[plant_worker]);
    let mut crew = Vec::new();
    for x in [157.0, 181.0, 205.0, 229.0, 253.0, 277.0] {
        let house = home(sim, x, back + 25.0, roads[2], -9.0)?;
        let person = spawn_human(sim, house).ok_or("could not spawn clinic employee")?;
        move_inside(sim, person, clinic);
        crew.push(person);
    }
    hire(sim, clinic, company, &crew);
    migrate_filled_jobs(sim);
    commission_ambulances(sim, clinic).map_err(|error| format!("clinic frontage: {error:?}"))?;

    let mut patients = Vec::new();
    let mut pickup_sites = Vec::new();
    for (x, y, road, door) in [
        (260.0, 90.0, roads[0], 9.0),
        (282.0, 90.0, roads[0], 9.0),
        (238.0, 90.0, roads[0], 9.0),
        (216.0, 90.0, roads[0], 9.0),
        (194.0, 90.0, roads[0], 9.0),
        (172.0, 90.0, roads[0], 9.0),
        (150.0, 90.0, roads[0], 9.0),
        (278.0, 148.0, roads[0], -9.0),
        (195.0, 148.0, roads[0], -9.0),
        (end + 26.0, 155.0, roads[1], 0.0),
    ] {
        let house = home(sim, x, y, road, door)?;
        if x == 172.0 || x == 194.0 {
            pickup_sites.push(house);
        }
        for _ in 0..2 {
            patients.push(spawn_human(sim, house).ok_or("could not spawn clinic patient")?);
        }
    }
    for (index, &patient) in patients.iter().enumerate() {
        let pickup = if longer {
            pickup_sites[index % 2]
        } else {
            pickup_sites[0]
        };
        if sim.get(patient).unwrap().location != Location::Building(pickup) {
            move_inside(sim, patient, pickup);
        }
    }
    Ok(Town {
        clinic,
        company,
        road: roads[0],
        crew,
        patients,
    })
}

fn register(sim: &Simulation, person: HumanID, severity: Severity) -> Result<(), String> {
    let home = sim.get(person).ok_or("missing fixture patient")?.home.house;
    Conditions::register_case(sim, person, severity, CaseOrigin::Illness { site: home })
        .then_some(())
        .ok_or_else(|| "could not register fixture case".into())
}

fn reopen(sim: &Simulation) -> Result<Simulation, String> {
    let bytes = sim
        .encode_slot(SnapshotRevision::new(1))
        .map_err(|error| error.to_string())?
        .into_snapshot_bytes();
    let restored = Simulation::load_compressed_snapshot(&bytes, usize::MAX)
        .map_err(|error| error.to_string())?;
    if sim.hashes() != restored.hashes() {
        return Err("health fixture changed hashes after load".into());
    }
    Ok(restored)
}

fn assert_bed(sim: &Simulation, person: HumanID, status: CaseStatus) -> Result<(), String> {
    let cases = sim.read::<Conditions>();
    let bed = status.bed().ok_or("patient has no reserved bed")?;
    if cases.case(person).map(|case| case.status) != Some(status)
        || cases.bed_owner(bed) != Some(person)
    {
        return Err("restored patient lost their bed".into());
    }
    Ok(())
}

fn wait_for(
    ctx: &mut ScenarioCtx,
    ticks: u64,
    mut predicate: impl FnMut(&Simulation) -> bool,
) -> bool {
    for _ in 0..ticks {
        if predicate(&ctx.sim) {
            return true;
        }
        ctx.run_ticks(1);
    }
    predicate(&ctx.sim)
}

fn trip_phase(sim: &Simulation, clinic: BuildingID) -> Option<ServiceTripPhase> {
    sim.read::<HealthFleet>()
        .ambulances(clinic)
        .next()?
        .2
        .map(|trip| trip.phase())
}

fn set_shift(sim: &mut Simulation, shift: usize) {
    // The calendar starts at 08:00. Elapsed service deadlines are kept by Budget.
    sim.apply_commands([&WorldCommand::SetGameTime(GameTime::new(Tick(
        (16 + 8 * shift as u64) * TICKS_PER_HOUR,
    )))]);
}

fn save_shot(sim: &Simulation, name: &str) -> Result<(), String> {
    if let Some(root) = std::env::var_os("EGR_HEALTH_SHOT_SLOTS") {
        let slot = simulation::SlotId::new(name).map_err(|error| error.to_string())?;
        sim.save_to_slot(std::path::Path::new(&root), &slot, SnapshotRevision::new(1))
            .map_err(|error| error.to_string())?;
    }
    Ok(())
}

fn run_layout(ctx: &mut ScenarioCtx, longer: bool) -> Result<(), String> {
    let town = prepare(ctx, longer)?;
    let mut within_target = 0;
    let mut max_wait = 0;
    if !longer {
        check_walk_ins_and_full_clinic(ctx, &town)?;
        check_severe_burst(ctx, &town)?;
    }
    for (index, &person) in town.patients.iter().enumerate() {
        let shift = index * 3 / CASES_PER_LAYOUT;
        if index == 0 || (index - 1) * 3 / CASES_PER_LAYOUT != shift {
            set_shift(&mut ctx.sim, shift);
        }
        // Pre-register the case before ticking the service, at one call per
        // free ambulance with a bed available. Drain the bay between calls.
        register(&ctx.sim, person, Severity::Severe)?;
        let created = elapsed_ticks(&ctx.sim);
        if index == 0 && !longer {
            save_shot(&ctx.sim, "health-waiting")?;
        }
        let mut cuts = (false, false, false);
        let mut trip_seen = false;
        let mut handed_over = false;
        let mut outbound_shot = false;
        while elapsed_ticks(&ctx.sim) - created <= 2 * RESPONSE_TARGET {
            let status = ctx
                .sim
                .read::<Conditions>()
                .case(person)
                .map(|case| case.status)
                .ok_or("patient case disappeared before treatment")?;
            if !trip_seen {
                if let Some(crew) = ctx
                    .sim
                    .read::<HealthFleet>()
                    .ambulances(town.clinic)
                    .next()
                    .and_then(|(_, _, trip)| Some(trip?.crew().collect::<Vec<_>>()))
                {
                    if crew != town.crew[shift * 2..shift * 2 + 2] {
                        return Err("ambulance did not use the roster for the current shift".into());
                    }
                    trip_seen = true;
                }
            }
            if index == 0 {
                let cut = match status {
                    CaseStatus::Assigned { .. } => Some(&mut cuts.0),
                    CaseStatus::Boarded { .. } => Some(&mut cuts.1),
                    CaseStatus::InCare { .. } => Some(&mut cuts.2),
                    _ => None,
                };
                if let Some(cut) = cut.filter(|cut| !**cut) {
                    let restored = reopen(&ctx.sim)?;
                    assert_bed(&restored, person, status)?;
                    *cut = true;
                    if !longer {
                        let clinic = status.bed().unwrap().clinic;
                        match status {
                            CaseStatus::Assigned { .. } => {
                                check_cancellation(restored, clinic, person)?
                            }
                            CaseStatus::Boarded { .. } => {
                                check_vehicle_loss(restored, town.clinic, clinic, person)?
                            }
                            CaseStatus::InCare { .. } => {
                                check_patient_departure(restored, clinic, person)?
                            }
                            _ => unreachable!(),
                        }
                    }
                }
                if !longer
                    && !outbound_shot
                    && trip_phase(&ctx.sim, town.clinic) == Some(ServiceTripPhase::Outbound)
                {
                    save_shot(&ctx.sim, "health-outbound")?;
                    outbound_shot = true;
                }
            }
            if matches!(status, CaseStatus::InCare { .. }) {
                let wait = elapsed_ticks(&ctx.sim) - created;
                max_wait = max_wait.max(wait);
                handed_over = true;
                within_target += usize::from(wait <= RESPONSE_TARGET);
                break;
            }
            ctx.run_ticks(1);
        }
        if !trip_seen || !handed_over || (index == 0 && cuts != (true, true, true)) {
            return Err(format!(
                "patient {} did not complete ambulance handover on the {} layout",
                index + 1,
                layout(longer)
            ));
        }
        if !wait_for(ctx, 3 * RESPONSE_TARGET, |sim| {
            sim.read::<HealthFleet>()
                .ambulances(town.clinic)
                .next()
                .is_some_and(|(_, vehicle, trip)| vehicle.is_some() && trip.is_none())
        }) {
            return Err("ambulance did not return to its bay".into());
        }
    }

    if within_target * 100 < CASES_PER_LAYOUT * 95 {
        return Err(format!("only {within_target}/{CASES_PER_LAYOUT} severe patients reached treatment within 25 minutes"));
    }
    if !wait_for(ctx, 2 * TICKS_PER_HOUR, |sim| {
        sim.read::<Conditions>().ledger().treated >= CASES_PER_LAYOUT as u64
    }) {
        return Err("patients did not complete treatment and recovery".into());
    }
    let cases = ctx.sim.read::<Conditions>();
    let ledger = cases.ledger();
    if !ledger.is_balanced(cases.cases().count())
        || ledger.lost != 0
        || town.patients.iter().any(|&person| {
            ctx.sim
                .get(person)
                .is_none_or(|human| matches!(human.location, Location::Vehicle(_)))
        })
    {
        return Err("health cases did not balance after the ambulance drain".into());
    }
    eprintln!(
        "health {}: {within_target}/{CASES_PER_LAYOUT} severe cases within 25 min, max {:.2} min, bed wait p95 {:?} min",
        layout(longer), max_wait as f64 / TICKS_PER_MINUTE as f64, cases.bed_wait_p95_minutes()
    );
    drop(cases);
    ctx.sample(layout(longer));
    check_attendance(ctx, &town)
}

fn layout(longer: bool) -> &'static str {
    if longer {
        "clinic_extended_loop"
    } else {
        "clinic_short_loop"
    }
}

fn check_cancellation(
    mut sim: Simulation,
    clinic: BuildingID,
    patient: HumanID,
) -> Result<(), String> {
    if !remove_site(&mut sim, clinic, RemovalCause::Bulldoze) {
        return Err("could not close the clinic with an outgoing ambulance".into());
    }
    let mut schedule = Simulation::schedule();
    schedule.retain_systems(|name| name == "closure_update" || name == "health_update");
    for _ in 0..TICKS_PER_MINUTE {
        let cases = sim.read::<Conditions>();
        if cases.occupied_beds(clinic) == 0
            && cases
                .case(patient)
                .is_some_and(|case| case.status == CaseStatus::Waiting)
        {
            drop(cases);
            let restored = reopen(&sim)?;
            if restored.read::<Conditions>().occupied_beds(clinic) != 0 {
                return Err("cancelled bed claim was restored".into());
            }
            return Ok(());
        }
        drop(cases);
        sim.tick(&mut schedule, []);
    }
    Err("clinic closure did not release the outgoing patient's bed".into())
}

fn check_waiting(sim: &Simulation, clinic: BuildingID, patient: HumanID) -> Result<(), String> {
    let cases = sim.read::<Conditions>();
    if cases.occupied_beds(clinic) != 0
        || cases
            .case(patient)
            .is_none_or(|case| case.status != CaseStatus::Waiting)
    {
        return Err("the patient did not release their bed and return to the care queue".into());
    }
    Ok(())
}

fn check_vehicle_loss(
    mut sim: Simulation,
    depot: BuildingID,
    clinic: BuildingID,
    patient: HumanID,
) -> Result<(), String> {
    let vehicle = sim
        .read::<HealthFleet>()
        .ambulances(depot)
        .next()
        .and_then(|(_, vehicle, _)| vehicle)
        .ok_or("missing ambulance with a patient aboard")?;
    let position = sim
        .get(vehicle)
        .ok_or("missing ambulance entity")?
        .trans
        .pos;
    sim.read::<ParCommandBuffer<VehicleEnt>>().kill(vehicle);
    sim.apply_commands([]);
    let restored = reopen(&sim)?;
    check_waiting(&restored, clinic, patient)?;
    if restored
        .get(patient)
        .is_none_or(|human| human.location != Location::Outside || human.trans.pos != position)
    {
        return Err("ambulance loss did not detach the patient at the vehicle".into());
    }
    Ok(())
}

fn check_patient_departure(
    mut sim: Simulation,
    clinic: BuildingID,
    patient: HumanID,
) -> Result<(), String> {
    let before = sim.read::<Conditions>().ledger().lost;
    despawn_human(&mut sim, patient);
    sim.apply_commands([]);
    let restored = reopen(&sim)?;
    let cases = restored.read::<Conditions>();
    if cases.occupied_beds(clinic) != 0
        || cases.case(patient).is_some()
        || cases.ledger().lost != before + 1
        || !cases.ledger().is_balanced(cases.cases().count())
    {
        return Err("patient departure did not clear the bed and balance the ledger".into());
    }
    Ok(())
}

fn check_walk_ins_and_full_clinic(ctx: &ScenarioCtx, town: &Town) -> Result<(), String> {
    let mut branch = ScenarioCtx::from_sim(reopen(&ctx.sim)?);
    branch.retain_systems(health_system);
    let prototype = try_prototype(ServiceID::new("clinic")).ok_or("missing clinic prototype")?;
    let beds = prototype.care.ok_or("clinic has no care spec")?.beds as usize;
    for &patient in &town.patients[..beds] {
        move_inside(&mut branch.sim, patient, town.clinic);
        register(&branch.sim, patient, Severity::Mild)?;
    }
    if !wait_for(&mut branch, RESPONSE_TARGET, |sim| {
        sim.read::<Conditions>().occupied_beds(town.clinic) == beds
    }) {
        return Err("walk-in patients did not fill the clinic".into());
    }
    register(&branch.sim, town.patients[beds], Severity::Severe)?;
    save_shot(&branch.sim, "health-full")?;
    let mut sim = reopen(&branch.sim)?;
    let quote = demolition_quote(&sim, town.clinic)
        .map_err(|error| format!("{error:?}"))?
        .quote;
    sim.apply_commands([&WorldCommand::MapStartDemolition {
        site: town.clinic,
        quote,
    }]);
    if demolition_status(&sim, town.clinic).is_none() {
        return Err("could not close the full clinic".into());
    }
    let mut closed = ScenarioCtx::from_sim(sim);
    closed.retain_systems(health_system);
    if !wait_for(&mut closed, RESPONSE_TARGET, |sim| {
        sim.read::<Conditions>().occupied_beds(town.clinic) == 0
    }) {
        return Err("closing the full clinic did not discharge its patients".into());
    }
    save_shot(&closed.sim, "health-closed")
}

/// Several severe calls at once with one bay, under the full schedule (people
/// decide, route and walk): every call reaches care, by ambulance or by the
/// walk-in fallback after the ambulance window, and none goes home untreated.
fn check_severe_burst(ctx: &ScenarioCtx, town: &Town) -> Result<(), String> {
    const CALLS: usize = 3;
    let mut branch = ScenarioCtx::from_sim(reopen(&ctx.sim)?);
    set_shift(&mut branch.sim, 0);
    // Homes on the clinic's side of its road: the fixture loop has no crosswalk
    // at its two-way corners, so the y = 90 homes cannot walk to the door.
    let calls = &town.patients[14..14 + CALLS];
    for &person in calls {
        let home = branch.sim.get(person).ok_or("missing fixture patient")?.home.house;
        move_inside(&mut branch.sim, person, home);
        register(&branch.sim, person, Severity::Severe)?;
    }
    let created = elapsed_ticks(&branch.sim);
    let mut treated_at: Vec<Option<u64>> = vec![None; CALLS];
    while treated_at.iter().any(Option::is_none) {
        let waited = elapsed_ticks(&branch.sim) - created;
        if waited > 8 * RESPONSE_TARGET {
            let cases = branch.sim.read::<Conditions>();
            let status: Vec<_> = calls.iter().map(|&p| cases.case(p).map(|c| c.status)).collect();
            return Err(format!(
                "severe burst not fully treated: {treated_at:?} {status:?} {:?}",
                cases.ledger()
            ));
        }
        for (slot, &person) in treated_at.iter_mut().zip(calls) {
            let status = branch
                .sim
                .read::<Conditions>()
                .case(person)
                .map(|case| case.status);
            if slot.is_none() && matches!(status, Some(CaseStatus::InCare { .. })) {
                *slot = Some(waited);
            }
        }
        if branch.sim.read::<Conditions>().ledger().recovered_home != 0 {
            return Err("a severe burst call went home untreated".into());
        }
        branch.run_ticks(1);
    }
    let mut waits: Vec<_> = treated_at.into_iter().flatten().collect();
    waits.sort_unstable();
    let worst = waits[waits.len() - 1];
    eprintln!(
        "health burst: {CALLS} severe calls, 1 bay, full schedule, time to treatment {:?} min, max {:.2} min, 0 untreated",
        waits.iter().map(|&wait| wait as f64 / TICKS_PER_MINUTE as f64).collect::<Vec<_>>(),
        worst as f64 / TICKS_PER_MINUTE as f64
    );
    Ok(())
}

#[derive(Debug)]
struct AttendanceSample {
    capacity: f32,
    production: f32,
    taxable_levels: [usize; 2],
    taxes: [i128; 2],
    happiness: [Option<u8>; 2],
}

fn check_attendance(ctx: &ScenarioCtx, town: &Town) -> Result<(), String> {
    let mut healthy = reopen(&ctx.sim)?;
    let office_proto = GoodsCompanyID::new("office-l1");
    let office = site(
        &healthy,
        256.0,
        149.0,
        town.road,
        BuildingKind::GoodsCompany(office_proto),
        -9.0,
    )?;
    let company = operator(&mut healthy, office, office_proto)?;
    let clinic_hires = &town.crew[..2];
    let office_hires = &town.crew[2..4];
    hire(&mut healthy, office, company, office_hires);
    healthy.world_mut_unchecked().companies[town.company]
        .workers
        .0 = clinic_hires.to_vec();
    migrate_filled_jobs(&healthy);
    let mut sick = reopen(&healthy)?;
    register(&sick, clinic_hires[0], Severity::Moderate)?;
    register(&sick, office_hires[0], Severity::Moderate)?;
    let measure = |sim: &mut Simulation| -> Result<AttendanceSample, String> {
        let capacity = service_reach_sources(sim, ServiceKind::Health)
            .into_iter()
            .find(|source| source.building == town.clinic)
            .ok_or("clinic missing from the health coverage comparison")?
            .effective_capacity;
        let (world, resources) = sim
            .unrestricted_world_res()
            .ok_or("health fixture needs unrestricted authoring")?;
        company_system(world, resources);
        let office = sim.get(company).ok_or("missing fixture office")?;
        let production = office.comp.progress;
        // All authored homes and the office are level one.
        let taxable_levels = [
            sim.world()
                .humans
                .values()
                .filter(|human| human.work.is_some())
                .count(),
            office.workers.0.len(),
        ];
        let tick = sim.get_tick();
        let elapsed = elapsed_ticks(sim);
        // Keep the relative elapsed clock and accrue one controlled tax day.
        let first_hour = elapsed / TICKS_PER_HOUR;
        for hour in first_hour + 1..=first_hour + 24 {
            *sim.write::<GameTime>() = GameTime::new(Tick(tick + hour * TICKS_PER_HOUR - elapsed));
            let (world, resources) = sim.unrestricted_world_res().unwrap();
            budget_update(world, resources);
        }
        let mut schedule = Simulation::schedule();
        schedule.retain_systems(|name| name == "happiness_update");
        for _ in 0..4 {
            sim.tick(&mut schedule, []);
        }
        let budget = sim.read::<Budget>();
        let taxes = [ZoneKind::Residential, ZoneKind::Office]
            .map(|kind| budget.total(BudgetCategory::Tax(kind)));
        let scores = sim.read::<Happiness>();
        let happiness = [clinic_hires[0], office_hires[0]]
            .map(|person| scores.score(sim.get(person).unwrap().home.house));
        Ok(AttendanceSample {
            capacity,
            production,
            taxable_levels,
            taxes,
            happiness,
        })
    };
    let healthy = measure(&mut healthy)?;
    let sick = measure(&mut sick)?;
    if healthy.capacity <= 0.0
        || healthy.production <= 0.0
        || sick.capacity != healthy.capacity / 2.0
        || sick.production != healthy.production / 2.0
        || healthy.taxable_levels != sick.taxable_levels
        || healthy.taxes != sick.taxes
        || healthy.taxes.iter().any(|&tax| tax <= 0)
        || healthy.happiness != sick.happiness
        || healthy.happiness.contains(&None)
    {
        return Err(format!(
            "attendance comparison failed: healthy {healthy:?}, sick {sick:?}"
        ));
    }
    eprintln!(
        "health attendance (2/2 to 1/2): capacity {:.1} to {:.1}, production {:.6} to {:.6}, residential/office levels {:?}, taxes {:?}, resident happiness {:?}",
        healthy.capacity, sick.capacity, healthy.production, sick.production,
        healthy.taxable_levels, healthy.taxes, healthy.happiness,
    );
    Ok(())
}

fn run(ctx: &mut ScenarioCtx) -> Result<(), String> {
    for longer in [false, true] {
        run_layout(ctx, longer)?;
    }
    Ok(())
}
