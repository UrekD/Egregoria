use std::collections::BTreeMap;

use geom::Vec3;
use goryak::{
    button_secondary, error, mincolumn, minrow, on_secondary_container, primary_link, textc,
    tooltip,
};
use prototypes::{
    try_prototype, CareServiceSpec, GameTime, GoodsCompanyPrototype, Money, Power, ServiceID,
    ServiceKind, WasteServiceSpec, SECONDS_PER_DAY, SECONDS_PER_HOUR, SECONDS_PER_MINUTE,
    TICKS_PER_MINUTE,
};
use simulation::economy::TripPurpose;
use simulation::garbage::{
    elapsed_ticks, GarbageBlocker, GarbageDepot, GarbageFleet, GarbageTrip, ServiceTripPhase,
};
use simulation::health::{Conditions, HealthFleet, BED_WAIT_SATURATED_MINUTES};
use simulation::info_views::fields::{RegionalMode, UtilitySiting};
use simulation::map::{water_provider_site, Building, BuildingID, Map};
use simulation::map_dynamic::{
    active_business, connected_site_network, effective_load, ActiveBusiness, BuildingInfos,
    CoverageGrid, Destination, ElectricityFlow, Itinerary, RoutingStep, ServiceAllocation,
    TelemetrySummary,
};
use simulation::souls::human::HumanDecisionKind;
use simulation::transportation::{Location, VehicleKind};
use simulation::world_command::{CommandOutcomes, Rejection, WorldCommand};
use simulation::{CompanyID, HumanEnt, HumanID, PopulationScale, Simulation};

use super::{entity_link_named, focus_building, focus_entity};
use crate::gui::overlays::{clinic_spec, with_health_readout, OverlayMode};
use crate::uiworld::UiWorld;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum StaffActivity {
    Service(ServiceKind),
    Power,
}

impl StaffActivity {
    pub(super) fn for_company(company: &GoodsCompanyPrototype) -> Option<Self> {
        if let Some(service) = try_prototype(ServiceID::from(company.id)) {
            Some(Self::Service(service.service_kind))
        } else {
            (company.n_workers > 0 && company.power_production > Some(Power::ZERO))
                .then_some(Self::Power)
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum StaffState {
    AtWork,
    Collecting,
    Responding,
    Sick,
    Commuting,
    AtHome,
    Other,
}

impl StaffState {
    fn label(self) -> &'static str {
        match self {
            Self::AtWork => "At work",
            Self::Collecting => "On collection duty",
            Self::Responding => "On ambulance duty",
            Self::Sick => "On sick leave",
            Self::Commuting => "Commuting",
            Self::AtHome => "At home",
            Self::Other => "Other",
        }
    }
}

struct StaffRow {
    id: HumanID,
    name: String,
    state: StaffState,
    location: String,
}

struct ServiceStaff {
    business: Option<ActiveBusiness>,
    slots: usize,
    rows: Vec<StaffRow>,
}

impl ServiceStaff {
    fn summary(&self, scale: PopulationScale, blocker: Option<&str>) -> String {
        match (blocker, self.slots.saturating_sub(self.rows.len())) {
            (Some(reason), _) => format!("Inactive · {reason}"),
            (None, 0) if self.slots == 0 => "Working · No staff required".into(),
            (None, 0) => "Working · Fully staffed".into(),
            (None, _) if self.rows.is_empty() => "Understaffed · No workers assigned".into(),
            (None, vacancies) => {
                let count = scale.persons(vacancies);
                let unit = if count == 1 { "position" } else { "positions" };
                format!("Understaffed · {count} open {unit}")
            }
        }
    }
}

fn service_staff(sim: &Simulation, building: &Building, slots: u32) -> ServiceStaff {
    let health = clinic_spec(building).is_some();
    let fleet = sim.read::<GarbageFleet>();
    let mut vehicle_duties = fleet
        .depot(building.id)
        .into_iter()
        .flat_map(GarbageDepot::vehicles)
        .filter_map(|(_, truck, trip)| Some((truck, trip?)))
        .flat_map(|(truck, trip)| {
            trip.crew()
                .iter()
                .flatten()
                .map(move |&person| (person, (truck, StaffState::Collecting)))
        })
        .collect::<BTreeMap<_, _>>();
    if health {
        let fleet = sim.read::<HealthFleet>();
        vehicle_duties.extend(
            fleet
                .ambulances(building.id)
                .filter_map(|(_, vehicle, trip)| Some((vehicle?, trip?)))
                .flat_map(|(vehicle, trip)| {
                    trip.crew()
                        .map(move |person| (person, (vehicle, StaffState::Responding)))
                }),
        );
    }
    let conditions = health.then(|| sim.read::<Conditions>());
    let map = sim.map();
    let business = active_business(building, &sim.read::<BuildingInfos>(), sim.world());
    let slots = business.map_or(slots, |business| business.slots) as usize;
    let rows = business
        .and_then(|business| sim.get(business.company))
        .into_iter()
        .flat_map(|company| company.workers.0.iter().copied())
        .filter_map(|id| {
            let human = sim.get(id)?;
            let vehicle = match human.location {
                Location::Vehicle(id) | Location::Transit(id) => sim.get(id),
                _ => None,
            };
            let duty = vehicle_duties
                .get(&id)
                .filter(|(vehicle, _)| human.location == Location::Vehicle(*vehicle));
            let state = if let Some((_, duty)) = duty {
                *duty
            } else if conditions
                .as_ref()
                .is_some_and(|conditions| conditions.is_sick(id))
            {
                StaffState::Sick
            } else {
                staff_state(
                    human,
                    building.id,
                    business.map(|operator| operator.company),
                    vehicle.map(|vehicle| &vehicle.it),
                )
            };
            let location = match human.location {
                Location::Building(at) => map.get(at).map_or_else(
                    || "Building unavailable".to_owned(),
                    |current| {
                        let name = if at == human.home.house {
                            "Home"
                        } else {
                            super::inspect_building::building_title(current)
                        };
                        name.to_owned()
                    },
                ),
                Location::Transit(id)
                    if vehicle.is_some_and(|v| matches!(v.vehicle.kind, VehicleKind::Tram)) =>
                {
                    let transit = sim.read::<simulation::map_dynamic::Transit>();
                    transit
                        .runs
                        .get(&id)
                        .and_then(|run| transit.lines.get(run.line))
                        .map_or_else(
                            || {
                                position_label(
                                    "On a tram",
                                    vehicle.map_or(human.trans.pos, |v| v.trans.pos),
                                )
                            },
                            |line| {
                                format!(
                                    "On {}",
                                    crate::gui::hud::toolbox::transit::tram_line_name(line)
                                )
                            },
                        )
                }
                Location::Vehicle(_) | Location::Transit(_) => {
                    let label = if duty.is_some_and(|(_, duty)| *duty == StaffState::Responding) {
                        "In an ambulance"
                    } else {
                        vehicle.map_or("In a vehicle", |vehicle| match vehicle.vehicle.kind {
                            VehicleKind::Car => "In a car",
                            VehicleKind::Truck => "In a truck",
                            VehicleKind::Bus => "On a bus",
                            VehicleKind::Tram => "On a tram",
                        })
                    };
                    position_label(label, vehicle.map_or(human.trans.pos, |v| v.trans.pos))
                }
                Location::RailTransit(train) => position_label(
                    "On a passenger train",
                    sim.pos(train).unwrap_or(human.trans.pos),
                ),
                Location::TransitHeld => {
                    position_label("Waiting for safe rail egress", human.trans.pos)
                }
                Location::Outside => {
                    let label = if matches!(
                        human.router.cur_step(),
                        Some(RoutingStep::WaitAtStop { .. })
                    ) {
                        "Waiting for transit"
                    } else {
                        "Outdoors"
                    };
                    label.to_owned()
                }
            };
            Some(StaffRow {
                id,
                name: human.personal_info.name.to_string(),
                state,
                location,
            })
        })
        .collect();
    ServiceStaff {
        business,
        slots,
        rows,
    }
}

fn staff_state(
    human: &HumanEnt,
    workplace: BuildingID,
    employer: Option<CompanyID>,
    vehicle_itinerary: Option<&Itinerary>,
) -> StaffState {
    let route_stalled = match human.location {
        Location::Outside => human.it.is_wait_for_reroute().is_some(),
        Location::Vehicle(_) | Location::Transit(_) => {
            vehicle_itinerary.is_none_or(|itinerary| itinerary.is_wait_for_reroute().is_some())
        }
        Location::Building(_) | Location::RailTransit(_) => false,
        Location::TransitHeld => true,
    };
    match human.location {
        Location::Building(at) if at == workplace => StaffState::AtWork,
        Location::Building(at) if at == human.home.house => StaffState::AtHome,
        _ if route_stalled => StaffState::Other,
        _ if human.router.trip_purpose == TripPurpose::Work
            && human.router.target_dest == Some(Destination::Building(workplace))
            && human.router.trip_start.is_some()
            && human.router.last_error.is_none() =>
        {
            StaffState::Commuting
        }
        _ if employer.is_some_and(|employer| {
            matches!(human.decision.kind, HumanDecisionKind::GoHome(_))
                && human
                    .router
                    .is_returning_home_from_work(employer, human.home.house)
        }) =>
        {
            StaffState::Commuting
        }
        _ => StaffState::Other,
    }
}

fn position_label(label: &str, pos: Vec3) -> String {
    format!("{label} ({:.0}, {:.0})", pos.x, pos.y)
}

pub(super) fn access_label(reason: simulation::souls::service_access::AccessError) -> &'static str {
    use simulation::souls::service_access::AccessError::*;
    match reason {
        MissingStation | MissingFrontage => "No connected frontage",
        MissingSidewalk => "No same-deck sidewalk access",
        NoTruckFit => "No clear space for a truck apron",
        NoReturnLoop => "No legal truck route there and back",
        OccupiedCurb => "The approach is occupied",
        WorkLimit => "The frontage check reached its work limit",
        AlreadyCommissioned => "A truck apron is already installed",
    }
}

pub(super) fn fire_blocker_label(reason: simulation::souls::service_dispatch::FireResponseBlocker) -> &'static str {
    use simulation::souls::service_dispatch::FireResponseBlocker::*;
    match reason {
        Staffing => "Waiting for two on-duty crew at a station",
        Power => "The station has no power",
        SceneAccess(reason) | Route(reason) => access_label(reason),
        CrewLost => "Crew member unavailable · Returning",
        Held => "Truck held · Waiting for a safe route",
    }
}

fn trip_phase_label(phase: simulation::souls::service_dispatch::ServiceTripPhase) -> &'static str {
    use simulation::souls::service_dispatch::ServiceTripPhase::*;
    match phase {
        Boarding => "Crew boarding",
        Merging => "Leaving station",
        Outbound => "Driving to fire",
        Parking => "Parking at scene",
        WalkingToSite => "Crew approaching fire",
        Working => "Crew suppressing fire",
        WalkingToTruck => "Crew returning to truck",
        LeavingScene => "Leaving scene",
        Returning => "Returning to station",
        Docking => "Docking at station",
        LeavingTruck => "Crew leaving truck",
        Servicing => "Collecting waste",
        Unloading => "Unloading",
        Handover => "Handover",
        Staging => "Waiting to unload",
    }
}

pub(super) fn garbage_truck_name(bay: u8) -> String {
    format!("Garbage truck {}", u16::from(bay) + 1)
}

pub(super) fn garbage_trip_phase(trip: Option<&GarbageTrip>) -> &'static str {
    match trip.map(|trip| trip.phase) {
        Some(ServiceTripPhase::Outbound) => "Driving to pickup",
        Some(ServiceTripPhase::Merging) => "Leaving depot",
        Some(ServiceTripPhase::Returning) => "Returning to depot",
        Some(ServiceTripPhase::Docking) => "Docking at depot",
        Some(phase) => trip_phase_label(phase),
        None => "Idle at depot",
    }
}

pub(super) fn render(
    uiworld: &UiWorld,
    sim: &Simulation,
    building: &Building,
    company: &GoodsCompanyPrototype,
    activity: StaffActivity,
) {
    let map = sim.map();
    let health = clinic_spec(building);
    let staff = service_staff(sim, building, company.n_workers);
    let scale = sim.population_scale();
    let at_work = staff
        .rows
        .iter()
        .filter(|row| {
            matches!(
                row.state,
                StaffState::AtWork | StaffState::Collecting | StaffState::Responding
            )
        })
        .count();
    let network = map.electricity.net_id(building.id);
    let road_connected = building
        .connected_road
        .is_some_and(|road| map.get(road).is_some());
    let generation = match activity {
        StaffActivity::Power => power_output(&map, building, staff.business),
        StaffActivity::Service(_) => None,
    };
    let siting = if matches!(
        activity,
        StaffActivity::Service(ServiceKind::WaterPump | ServiceKind::SewageOutlet)
    ) {
        if sim.regional_mode_enabled(RegionalMode::Utilities) {
            sim.utility_siting_at(building.id)
        } else {
            water_provider_site(&map, building.id).map(UtilitySiting::Ready)
        }
    } else {
        None
    };
    let blocker = if matches!(activity, StaffActivity::Service(_)) && !road_connected {
        Some("Disconnected from the road")
    } else if staff.business.is_none() {
        Some("No active operator")
    } else {
        match activity {
            StaffActivity::Power if generation.is_none() => Some("No electricity network"),
            StaffActivity::Service(ServiceKind::WaterPump | ServiceKind::SewageOutlet)
                if matches!(siting, Some(UtilitySiting::Ready(Err(_)))) =>
            {
                Some("Invalid utility site")
            }
            StaffActivity::Service(_) if siting == Some(UtilitySiting::Pending) => {
                Some("Utility siting updating")
            }
            StaffActivity::Service(kind)
                if kind != ServiceKind::SewageOutlet
                    && network.is_some_and(|net| sim.read::<ElectricityFlow>().blackout(net)) =>
            {
                Some("Power blackout")
            }
            _ => None,
        }
    };

    let label = |text: String| textc(on_secondary_container(), text);
    mincolumn(4.0, || {
        let title = match activity {
            StaffActivity::Service(_) => "Service staff",
            StaffActivity::Power => "Power plant staff",
        };
        textc(on_secondary_container(), title);
        if health.is_some() {
            tooltip(
                "Posts set the clinic's operating capacity. Staff beyond the posts still work shifts, and the ambulance crew is drawn from them.",
                || {
                    label(format!(
                        "Staff {} ({} posts) · {} at work",
                        scale.persons(staff.rows.len()),
                        scale.persons(staff.slots),
                        scale.persons(at_work),
                    ));
                },
            );
        } else {
            tooltip("Assigned workers determine operating capacity", || {
                label(format!(
                    "Staffed {} / {} · {} at work",
                    scale.persons(staff.rows.len()),
                    scale.persons(staff.slots),
                    scale.persons(at_work),
                ));
            });
        }
        let color = if blocker.is_some() || staff.rows.len() < staff.slots {
            error()
        } else {
            on_secondary_container()
        };
        textc(color, staff.summary(scale, blocker));

        let inactive = blocker.is_some() || (staff.slots > 0 && staff.rows.is_empty());
        match activity {
            StaffActivity::Power => {
                let output = generation.unwrap_or(Power::ZERO);
                label(format!("Electricity output · {output}"));
                if !road_connected {
                    let connection = if generation.is_some() {
                        "Road disconnected · Isolated electricity network"
                    } else {
                        "Disconnected from the road"
                    };
                    textc(on_secondary_container(), connection);
                }
            }
            StaffActivity::Service(kind @ (ServiceKind::WaterPump | ServiceKind::SewageOutlet)) => {
                let load = effective_load(building, None, staff.business);
                let (metric, output) = match kind {
                    ServiceKind::WaterPump => ("water output", load.water_production),
                    _ => ("sewage capacity", load.sewage_capacity),
                };
                let actual = if inactive { 0.0 } else { output };
                label(format!("Network-wide · {actual:.0} {metric}"));
            }
            StaffActivity::Service(_) if inactive => {
                textc(on_secondary_container(), "Coverage inactive");
            }
            StaffActivity::Service(kind) => {
                let allocation = if sim.regional_mode_enabled(RegionalMode::Coverage) {
                    sim.service_display_at(kind, building.id)
                        .and_then(|row| row.allocation)
                } else {
                    sim.read::<CoverageGrid>()
                        .service_allocation(building.id, kind)
                };
                if let Some(allocation) = allocation {
                    tooltip(
                        "Demand includes residents and workers at each address. A person can count at home and at a separate workplace.",
                        || label(coverage_summary(allocation, scale)),
                    );
                } else {
                    textc(on_secondary_container(), "Coverage awaiting the next pass");
                }
                if let Some(summary) = sim.read::<CoverageGrid>().telemetry_summary(kind) {
                    label(telemetry_label(summary));
                }
            }
        }

        let station = if activity == StaffActivity::Service(ServiceKind::Fire) {
            use simulation::souls::service_dispatch::{fire_apron_quote, service_station};
            let station = service_station(sim, building.id);
            if let Some(station) = &station {
                entity_link_named(uiworld, sim, station.truck.into(), "Fire truck".to_owned());
                label(format!(
                    "Crews {} home · {} out",
                    station.crews_home, station.crews_out
                ));
                label(format!(
                    "Trucks {} home · {} out",
                    station.vehicles_home(),
                    station.vehicles_out()
                ));
                label(format!("Open calls {}", station.open_calls));
                if let Some(phase) = station.phase {
                    label(format!("Response · {}", trip_phase_label(phase)));
                }
                if let Some(reason) = station.blocker {
                    label(fire_blocker_label(reason).to_owned());
                }
            } else {
                match fire_apron_quote(sim, building.id) {
                    Ok(quote) => {
                        if button_secondary(format!(
                            "Install truck apron for {} · {} curb spaces",
                            quote.price, quote.curb_spaces
                        )).show().clicked {
                            uiworld.commands().push(
                                simulation::world_command::WorldCommand::MapRetrofitFireApron {
                                    site: building.id, quote,
                                }
                            );
                        }
                    }
                    Err(reason) => label(access_label(reason).to_owned()),
                }
            }
            station
        } else {
            None
        };

        let fire_spec = try_prototype(ServiceID::from(company.id)).and_then(|service| service.fire);
        let garbage_shifts = try_prototype(ServiceID::from(company.id))
            .and_then(|service| service.waste)
            .map(|spec| render_garbage_depot(uiworld, sim, building, spec))
            .unwrap_or_default();
        let ambulance_shifts = health
            .map(|spec| render_clinic(uiworld, sim, building, spec))
            .unwrap_or_default();

        for row in staff.rows {
            minrow(8.0, || {
                entity_link_named(uiworld, sim, row.id.into(), row.name);
                if let Some(seat) = station.as_ref().and_then(|station| {
                    station.crew.iter().position(|&worker| worker == Some(row.id))
                }) {
                    let label = match fire_spec {
                        Some(spec) if seat < spec.shift_seats() => staff_shift_label(
                            seat / (spec.crews_per_shift * spec.crew_per_trip) as usize,
                            u32::from(spec.shift_count),
                        ),
                        _ => "Shift relief".to_owned(),
                    };
                    textc(on_secondary_container(), label);
                }
                if let Some(shift) = garbage_shifts.get(&row.id) {
                    label(shift.clone());
                }
                if let Some(shift) = ambulance_shifts.get(&row.id) {
                    label(shift.clone());
                }
                label(format!("{} · {}", row.state.label(), row.location));
            });
        }
    });
}

fn garbage_blocker_label(blocker: GarbageBlocker) -> Option<&'static str> {
    Some(match blocker {
        GarbageBlocker::None => return None,
        GarbageBlocker::NoAccess => "Truck apron unavailable",
        GarbageBlocker::Staffing => "Waiting for the on-duty crew at the depot",
        GarbageBlocker::Power => "No power · Waste processing paused",
        GarbageBlocker::DepotFull => "Depot full",
        GarbageBlocker::NoReachableStop => "No reachable pickup ready",
        GarbageBlocker::NoTruck => "Truck lost · Replacement needed",
    })
}

fn garbage_shift_label(spec: WasteServiceSpec, seat: usize) -> String {
    let shift = seat / (spec.vehicles * spec.crew_per_trip) as usize;
    staff_shift_label(shift, spec.shift_count)
}

fn staff_shift_label(shift: usize, shift_count: u32) -> String {
    let boundary = |index: usize| {
        let seconds = (index as i64 * i64::from(SECONDS_PER_DAY) / i64::from(shift_count))
            % i64::from(SECONDS_PER_DAY);
        let seconds = seconds as i32;
        let hour = seconds / SECONDS_PER_HOUR;
        let minute = (seconds % SECONDS_PER_HOUR) / SECONDS_PER_MINUTE;
        format!("{hour:02}:{minute:02}")
    };
    format!("{}–{}", boundary(shift), boundary(shift + 1))
}

fn ambulance_trip_phase(phase: ServiceTripPhase) -> &'static str {
    use ServiceTripPhase::*;
    match phase {
        Boarding => "Crew boarding",
        Merging => "Leaving clinic",
        Outbound => "Driving to patient",
        Servicing => "Picking up patient",
        LeavingScene => "Taking patient to clinic",
        Handover => "Handing patient over for treatment",
        Unloading => "Waiting for a clinic bed",
        Returning => "Returning to clinic",
        Docking => "Docking at clinic",
        Parking | WalkingToSite | Working | WalkingToTruck | LeavingTruck | Staging => {
            "Ambulance on duty"
        }
    }
}

fn render_clinic(
    uiworld: &UiWorld,
    sim: &Simulation,
    building: &Building,
    spec: CareServiceSpec,
) -> BTreeMap<HumanID, String> {
    let fleet = sim.read::<HealthFleet>();
    let map = sim.map();
    let conditions = sim.read::<Conditions>();
    let site = building.id;
    with_health_readout(sim, |health| {
        let clinic = health.clinics.get(&site).copied().unwrap_or_default();
        let beds = conditions.occupied_beds(site);
        let full = health.full_clinics.contains(&site);
        textc(
            if full {
                error()
            } else {
                on_secondary_container()
            },
            format!(
                "{} · {beds} / {} beds claimed",
                if full { "Clinic full" } else { "Clinic open" },
                spec.beds,
            ),
        );
        textc(
            on_secondary_container(),
            format!(
                "{} waiting for this clinic · {} reserved · {} in treatment",
                clinic.waiting,
                clinic.assigned + clinic.aboard,
                clinic.in_care,
            ),
        );
        textc(
            on_secondary_container(),
            format!(
                "Citywide · {} waiting · {} recovering · {} treated",
                health.city.waiting,
                health.city.recovering,
                conditions.ledger().treated,
            ),
        );
        if let Some(wait) = conditions.bed_wait_p95_minutes() {
            let suffix = if wait >= BED_WAIT_SATURATED_MINUTES {
                "+"
            } else {
                ""
            };
            textc(
                on_secondary_container(),
                format!("Citywide bed wait · 95% within {wait}{suffix} min"),
            );
        }

        let seats = (spec.ambulance_bays * spec.crew_per_trip) as usize;
        if !fleet.is_commissioned(site) || seats == 0 {
            if spec.ambulance_bays > 0 {
                textc(
                    on_secondary_container(),
                    "Ambulance service unavailable · No commissioned apron",
                );
            }
            return BTreeMap::new();
        }
        let shift_count = u64::from(spec.shift_count);
        let daysec = sim.read::<GameTime>().daytime.daysec() as u64;
        let shift = (((daysec + 1) * shift_count - 1) / SECONDS_PER_DAY as u64) as usize;
        textc(
            on_secondary_container(),
            format!(
                "Ambulance crew · {seats} seats per shift · {shift_count} shifts · {} rostered",
                fleet.roster(site).len(),
            ),
        );
        let ready = fleet
            .ambulances(site)
            .filter(|(_, vehicle, trip)| vehicle.is_some() && trip.is_none())
            .count();
        textc(
            on_secondary_container(),
            format!(
                "Ambulance bays · {ready} of {} idle · {} shift",
                spec.ambulance_bays,
                staff_shift_label(shift, spec.shift_count),
            ),
        );
        for (bay, vehicle, trip) in fleet.ambulances(site) {
            let name = format!("Ambulance {}", u16::from(bay) + 1);
            minrow(8.0, || {
                if let Some(vehicle) = vehicle {
                    entity_link_named(uiworld, sim, vehicle.into(), name);
                } else {
                    textc(on_secondary_container(), name);
                }
                let phase = trip
                    .map(|trip| ambulance_trip_phase(trip.phase()))
                    .unwrap_or_else(|| {
                        if vehicle.is_some() {
                            "Idle at clinic"
                        } else {
                            "Awaiting replacement"
                        }
                    });
                textc(on_secondary_container(), phase);
            });
            if let Some(trip) = trip {
                if let Some(stop) = trip.stop_site().and_then(|stop| map.get(stop)) {
                    textc(
                        on_secondary_container(),
                        super::inspect_building::building_title(stop),
                    );
                }
                if let Some(patient) = trip.patient().and_then(|id| sim.get(id)) {
                    textc(
                        on_secondary_container(),
                        format!("Patient · {}", patient.personal_info.name),
                    );
                }
            }
        }
        fleet
            .roster(site)
            .iter()
            .enumerate()
            .map(|(index, &person)| {
                let shift = index / seats;
                let label = if shift < shift_count as usize {
                    staff_shift_label(shift, spec.shift_count)
                } else {
                    "Clinic staff · no ambulance seat".into()
                };
                (person, label)
            })
            .collect()
    })
}

fn render_garbage_depot(
    uiworld: &UiWorld,
    sim: &Simulation,
    building: &Building,
    spec: WasteServiceSpec,
) -> BTreeMap<HumanID, String> {
    let fleet = sim.read::<GarbageFleet>();
    let depot = fleet.depot(building.id);
    let blocker = fleet.blocker(building.id);
    let trucks = depot.map_or(0, |depot| depot.vehicles().count());
    let needs_access = depot.is_none_or(|depot| !depot.has_access());
    let map = sim.map();
    let now = elapsed_ticks(sim);
    mincolumn(4.0, || {
        let stored = depot.map_or(0, GarbageDepot::stored_q8) as f64 / 256.0;
        textc(
            on_secondary_container(),
            format!("Waste stored · {stored:.1} / {} units", spec.storage_units),
        );

        if needs_access {
            let status = if depot.is_some() {
                "Depot disconnected · Waste retained"
            } else {
                "Depot awaiting a truck apron"
            };
            textc(error(), status);
        } else if let Some(reason) = garbage_blocker_label(blocker) {
            textc(
                if blocker == GarbageBlocker::DepotFull {
                    error()
                } else {
                    on_secondary_container()
                },
                reason,
            );
        }

        if let Some(depot) = depot {
            if depot.has_access() {
                textc(
                    on_secondary_container(),
                    format!("Garbage trucks · {trucks} / {}", spec.vehicles),
                );
                if trucks > 0 && trucks < spec.vehicles as usize {
                    textc(error(), "Fleet has a missing truck · Replacement needed");
                }
            }
            if depot.unload_timeouts != 0 {
                let lost = depot.overflow_lost_q8() as f64 / 256.0;
                textc(
                    on_secondary_container(),
                    format!(
                        "{} unload timeouts · {lost:.1} units lost",
                        depot.unload_timeouts
                    ),
                );
            }
            for (bay, truck, trip) in depot.vehicles() {
                minrow(8.0, || {
                    entity_link_named(uiworld, sim, truck.into(), garbage_truck_name(bay));
                    textc(on_secondary_container(), garbage_trip_phase(trip));
                });
                let Some(trip) = trip else { continue };
                let onboard = trip.onboard_q8 as f64 / 256.0;
                textc(
                    on_secondary_container(),
                    format!("Onboard · {onboard:.1} / {} units", spec.payload_units),
                );
                if trip.blocker() == GarbageBlocker::DepotFull {
                    let wait = trip.unload_deadline().map_or_else(
                        || "Depot full · Waiting to unload".to_owned(),
                        |deadline| {
                            format!(
                                "Depot full · Unload timeout in {} min",
                                deadline.saturating_sub(now).div_ceil(TICKS_PER_MINUTE)
                            )
                        },
                    );
                    textc(error(), wait);
                }
                if let Some(site) = trip
                    .stops()
                    .nth(usize::from(trip.next_stop))
                    .and_then(|stop| map.get(stop.site))
                {
                    if primary_link(format!(
                        "Next stop · {}",
                        super::inspect_building::building_title(site)
                    )) {
                        focus_building(uiworld, site.id, site.door_pos);
                        *uiworld.write::<OverlayMode>() =
                            OverlayMode::Coverage(ServiceKind::Garbage);
                    }
                }
                if matches!(
                    trip.phase,
                    simulation::garbage::ServiceTripPhase::Boarding
                        | simulation::garbage::ServiceTripPhase::Merging
                        | simulation::garbage::ServiceTripPhase::Outbound
                        | simulation::garbage::ServiceTripPhase::Servicing
                        | simulation::garbage::ServiceTripPhase::Returning
                ) && button_secondary("Show collection route").show().clicked
                {
                    focus_entity(uiworld, sim, truck.into());
                    *uiworld.write::<OverlayMode>() = OverlayMode::Coverage(ServiceKind::Garbage);
                }
            }
        }
        if needs_access || trucks < spec.vehicles as usize {
            render_garbage_retrofit(uiworld, sim, building.id, needs_access);
        }
    });

    depot
        .into_iter()
        .flat_map(|depot| depot.roster().iter().enumerate())
        .filter_map(|(seat, &person)| Some((person?, garbage_shift_label(spec, seat))))
        .collect()
}

fn render_garbage_retrofit(
    uiworld: &UiWorld,
    sim: &Simulation,
    site: BuildingID,
    needs_access: bool,
) {
    // Refresh on edits and periodically as traffic clears the frontage.
    let key = (
        site,
        sim.read::<CommandOutcomes>().sequence,
        elapsed_ticks(sim) / TICKS_PER_MINUTE,
        needs_access,
    );
    let quote = || {
        WorldCommand::quote_service_access(sim, site)
            .and_then(|command| command.preview(sim).map(|preview| (command, preview.cost)))
    };
    let cached = yakui::use_state(|| None);
    if cached
        .borrow()
        .as_ref()
        .is_none_or(|(previous, _)| *previous != key)
    {
        cached.set(Some((key, quote())));
    }
    let cached = cached.borrow();
    let (_, quote) = cached.as_ref().unwrap();
    match quote {
        Ok((command, cost)) => {
            let action = if needs_access {
                "Install truck apron"
            } else {
                "Replace missing truck"
            };
            let label = if *cost == Money::ZERO {
                action.into()
            } else {
                format!("{action} for {cost}")
            };
            if button_secondary(label).show().clicked {
                uiworld.commands().push(command.clone());
            }
        }
        Err(Rejection::ServiceAccess(reason)) => textc(error(), access_label(*reason)),
        Err(Rejection::InsufficientFunds) => {
            textc(error(), "Not enough money for the depot retrofit")
        }
        Err(_) => textc(error(), "Depot retrofit unavailable"),
    }
}

fn power_output(map: &Map, building: &Building, business: Option<ActiveBusiness>) -> Option<Power> {
    let network = if building.development().is_some() {
        connected_site_network(map, building)
    } else {
        map.electricity.net_id(building.id)
    };
    network.map(|_| effective_load(building, None, business).power_production)
}

fn telemetry_label(summary: TelemetrySummary) -> String {
    let proxy = if summary.proxy { " · proxy" } else { "" };
    let rate = match summary.calls_per_hour {
        Some(milli) => format!(" · {:.3} calls/h", f64::from(milli) / 1000.0),
        None if summary.calculating => " · Calculating".to_owned(),
        None => String::new(),
    };
    format!(
        "Coverage telemetry · {} crew-complete{proxy} · {} providers{rate}",
        summary.crews_complete, summary.providers
    )
}

fn coverage_summary(allocation: ServiceAllocation, scale: PopulationScale) -> String {
    let demand = allocation.people * f32::from(scale.persons_per_agent());
    format!(
        "Last coverage pass · {demand:.1} demand units served · {:.0} m reach",
        allocation.distance_m,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use geom::{vec2, Transform, Vec2, OBB};
    use prototypes::{
        BuildingGen, GameTime, GoodsCompanyID, Tick, TICKS_PER_HOUR, TICKS_PER_MINUTE,
    };
    use scenarios::builders::{fill_houses, grid_city};
    use scenarios::ScenarioCtx;
    use simulation::economy::jobtiers::migrate_filled_jobs;
    use simulation::map::{BuildingKind, PathKind, ProjectFilter, ProjectKind};
    use simulation::map_dynamic::{coverage_update, Router, RouterError};
    use simulation::souls::desire::{Work, WorkKind};
    use simulation::souls::goods_company::company_soul;
    use simulation::souls::human::spawn_human;
    use simulation::transportation::spawn_driving_vehicle;
    use simulation::world_command::WorldCommand;
    use simulation::{SimulationOptions, SoulID};
    use slotmapd::Key;

    #[test]
    fn coverage_telemetry_label_only_formats_measured_rates() {
        let mut summary = TelemetrySummary {
            crews_complete: 1,
            providers: 2,
            proxy: true,
            ..Default::default()
        };
        assert_eq!(
            telemetry_label(summary),
            "Coverage telemetry · 1 crew-complete · proxy · 2 providers"
        );
        summary.proxy = false;
        summary.calculating = true;
        assert!(telemetry_label(summary).ends_with(" · Calculating"));
        summary.calculating = false;
        summary.calls_per_hour = Some(0);
        assert!(telemetry_label(summary).ends_with(" · 0.000 calls/h"));
        summary.calls_per_hour = Some(1);
        assert!(telemetry_label(summary).ends_with(" · 0.001 calls/h"));
    }

    #[test]
    fn p9b_1d_staff_link_inspects_and_follows_a_working_garbage_crew_member() {
        use crate::gui::follow::FollowEntity;
        use crate::gui::overlays::tests::{garbage_city, garbage_schedule, tick_to_garbage_phase};
        use crate::gui::InspectedEntity;
        use simulation::garbage::{GarbageFleet, ServiceTripPhase};
        use yakui::event::Event;
        use yakui::input::MouseButton;
        use yakui::widgets::ButtonWidget;

        fn button_named(
            ui: &yakui::Yakui,
            id: yakui::WidgetId,
            name: &str,
        ) -> Option<yakui::WidgetId> {
            let node = ui.dom().get(id)?;
            if node
                .widget
                .downcast_ref::<ButtonWidget>()
                .is_some_and(|button| format!("{button:?}").contains(name))
            {
                return Some(id);
            }
            node.children
                .iter()
                .find_map(|&child| button_named(ui, child, name))
        }

        let (mut sim, depot, _) = garbage_city();
        tick_to_garbage_phase(
            &mut sim,
            &mut garbage_schedule(),
            depot,
            ServiceTripPhase::Outbound,
        );
        let person = sim
            .read::<GarbageFleet>()
            .depot(depot)
            .unwrap()
            .vehicles()
            .find_map(|(_, _, trip)| trip?.crew().iter().flatten().copied().next())
            .unwrap();
        let map = sim.map();
        let building = map.get(depot).unwrap();
        let proto = GoodsCompanyID::new("garbage-depot").prototype();
        let uiworld = UiWorld::with_defaults();
        let mut ui = yakui::Yakui::new();
        let viewport = yakui::Vec2::new(1200.0, 800.0);
        ui.set_surface_size(viewport);
        ui.set_unscaled_viewport(yakui::Rect::from_pos_size(yakui::Vec2::ZERO, viewport));
        let frame = |ui: &mut yakui::Yakui| {
            ui.start();
            render(
                &uiworld,
                &sim,
                building,
                proto,
                StaffActivity::Service(ServiceKind::Garbage),
            );
            ui.finish();
        };
        frame(&mut ui);
        let name = sim.get(person).unwrap().personal_info.name.to_string();
        let button = button_named(&ui, ui.dom().root(), &name).expect("staff link");
        let rect = ui.layout_dom().get(button).unwrap().rect;
        ui.handle_event(Event::CursorMoved(Some(rect.pos() + rect.size() * 0.5)));
        frame(&mut ui);
        ui.handle_event(Event::MouseButtonChanged {
            button: MouseButton::One,
            down: true,
        });
        ui.handle_event(Event::MouseButtonChanged {
            button: MouseButton::One,
            down: false,
        });
        frame(&mut ui);
        assert_eq!(uiworld.read::<InspectedEntity>().e, Some(person.into()));
        assert_eq!(uiworld.read::<FollowEntity>().0, Some(person.into()));
        assert_eq!(
            service_staff(&sim, building, proto.n_workers)
                .rows
                .into_iter()
                .find(|row| row.id == person)
                .unwrap()
                .state
                .label(),
            "On collection duty",
        );
    }

    fn has_label(ui: &yakui::Yakui, id: yakui::WidgetId, label: &str) -> bool {
        let node = ui.dom().get(id).unwrap();
        node.widget
            .downcast_ref::<yakui::widgets::TextWidget>()
            .is_some_and(|text| format!("{text:?}").contains(label))
            || node
                .widget
                .downcast_ref::<yakui::widgets::ButtonWidget>()
                .is_some_and(|button| format!("{button:?}").contains(label))
            || node
                .children
                .iter()
                .any(|&child| has_label(ui, child, label))
    }

    #[test]
    fn p9b_1d_inspector_explains_why_a_depot_has_no_apron() {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        use geom::vec3;
        use simulation::map::LanePatternBuilder;

        let sim = Simulation::new_authored_flat(1, 21).unwrap();
        let road = {
            let mut map = sim.write::<Map>();
            let from = map.project(vec3(70.0, 95.0, 0.0), 0.0, ProjectFilter::ALL);
            let to = map.project(vec3(420.0, 95.0, 0.0), 0.0, ProjectFilter::ALL);
            let pattern = LanePatternBuilder::default().sidewalks(false).build();
            map.try_connect(from, to, None, &pattern).unwrap().road
        };
        let proto = GoodsCompanyID::new("garbage-depot");
        let site = sim
            .write::<Map>()
            .build_special_building(
                &OBB::new(vec2(220.0, 127.0), Vec2::Y, 20.0, 20.0),
                BuildingKind::GoodsCompany(proto),
                BuildingGen::NoWalkway {
                    door_pos: Vec2::ZERO,
                },
                None,
                Some(road),
            )
            .unwrap();
        let uiworld = UiWorld::with_defaults();
        let mut ui = yakui::Yakui::new();
        ui.start();
        let map = sim.map();
        render(
            &uiworld,
            &sim,
            &map.buildings()[site],
            proto.prototype(),
            StaffActivity::Service(ServiceKind::Garbage),
        );
        ui.finish();
        assert!(has_label(
            &ui,
            ui.dom().root(),
            "No same-deck sidewalk access"
        ));
    }

    #[test]
    fn p9b_1d_inspector_explains_truck_replacement_and_retains_disconnected_stock() {
        use crate::gui::overlays::tests::garbage_city;
        use simulation::{ParCommandBuffer, VehicleEnt};

        let (mut sim, depot, _) = garbage_city();
        let (road, truck) = {
            let map = sim.map();
            let fleet = sim.read::<GarbageFleet>();
            let truck = fleet.depot(depot).unwrap().vehicles().next().unwrap().1;
            (map.get(depot).unwrap().connected_road.unwrap(), truck)
        };
        sim.read::<ParCommandBuffer<VehicleEnt>>().kill(truck);
        sim.tick(&mut crate::gui::overlays::tests::garbage_schedule(), []);
        let uiworld = UiWorld::with_defaults();
        let mut ui = yakui::Yakui::new();
        let frame = |ui: &mut yakui::Yakui, sim: &Simulation| {
            let map = sim.map();
            let proto = GoodsCompanyID::new("garbage-depot").prototype();
            ui.start();
            render(
                &uiworld,
                sim,
                map.get(depot).unwrap(),
                proto,
                StaffActivity::Service(ServiceKind::Garbage),
            );
            ui.finish();
        };
        frame(&mut ui, &sim);
        assert!(has_label(
            &ui,
            ui.dom().root(),
            "Truck lost · Replacement needed"
        ));
        assert!(has_label(&ui, ui.dom().root(), "Replace missing truck"));

        let quote = WorldCommand::quote_service_access(&sim, depot).unwrap();
        sim.apply_commands([&quote]);
        frame(&mut ui, &sim);
        assert!(has_label(&ui, ui.dom().root(), "Garbage trucks · 1 / 1"));
        assert!(!has_label(&ui, ui.dom().root(), "Replacement needed"));

        simulation::garbage::seed_fixture_storage(&sim, depot, 20 * 256).unwrap();
        sim.apply_commands([&WorldCommand::MapRemoveRoad(road)]);
        frame(&mut ui, &sim);
        assert!(has_label(
            &ui,
            ui.dom().root(),
            "Depot disconnected · Waste retained"
        ));
        assert!(has_label(
            &ui,
            ui.dom().root(),
            "Waste stored · 20.0 / 200 units"
        ));
    }

    #[test]
    fn p9_response_labels_explain_holds_and_swept_access() {
        use simulation::souls::service_access::AccessError;
        use simulation::souls::service_dispatch::{FireResponseBlocker, ServiceTripPhase};

        assert_eq!(trip_phase_label(ServiceTripPhase::Working), "Crew suppressing fire");
        assert_eq!(fire_blocker_label(FireResponseBlocker::Held), "Truck held · Waiting for a safe route");
        assert_eq!(
            fire_blocker_label(FireResponseBlocker::SceneAccess(AccessError::OccupiedCurb)),
            "The approach is occupied"
        );
    }

    #[test]
    fn p9_service_staff_lists_live_workers_with_states_locations_and_served_coverage() {
        let mut fixture = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        grid_city(&mut fixture, vec2(700.0, 700.0), 4, 4, 160.0);
        let ProjectKind::Road(road) = fixture
            .sim
            .map()
            .project(geom::vec3(780.0, 700.0, 0.0), 0.0, ProjectFilter::ROAD)
            .kind
        else {
            panic!("expected a road next to both sites");
        };
        let proto = GoodsCompanyID::new("fire-station");
        let station = fixture
            .sim
            .write::<simulation::map::Map>()
            .build_special_building(
                &OBB::new(vec2(760.0, 679.5), Vec2::X, 20.0, 20.0),
                BuildingKind::GoodsCompany(proto),
                BuildingGen::CenteredDoor {
                    vertical_factor: 1.0,
                },
                None,
                Some(road),
            )
            .unwrap();
        let shop_proto = GoodsCompanyID::new("commercial-l1");
        let shop = fixture
            .sim
            .write::<simulation::map::Map>()
            .build_special_building(
                &OBB::new(vec2(800.0, 679.5), Vec2::X, 20.0, 20.0),
                BuildingKind::GoodsCompany(shop_proto),
                shop_proto.prototype().bgen,
                None,
                Some(road),
            )
            .unwrap();
        let homes = fill_houses(&mut fixture, 4);
        let sim = &mut fixture.sim;
        // Start from the same unsampled electrical state as a newly installed network.
        *sim.write::<ElectricityFlow>() = ElectricityFlow::default();
        let Some(SoulID::GoodsCompany(company)) = company_soul(sim, station, proto) else {
            panic!("fire station must have a company");
        };

        let Some(SoulID::GoodsCompany(shop_company)) = company_soul(sim, shop, shop_proto) else {
            panic!("shop must have a company");
        };
        let workers = std::array::from_fn(|index| spawn_human(sim, homes[index]).unwrap());
        let [at_work, commuting, at_home, visiting] = workers;
        {
            let world = sim.world_mut_unchecked();
            world.companies[shop_company].workers.0 = vec![at_home];
            world.companies[company].workers.0 = [workers.as_slice(), &[HumanID::null()]].concat();
            world.humans[at_work].location = Location::Building(station);
            world.humans[commuting].location = Location::Outside;
            world.humans[commuting].router.target_dest = Some(Destination::Building(station));
            world.humans[commuting].router.trip_purpose = TripPurpose::Work;
            world.humans[commuting].router.trip_start = Some(Tick(1));
            world.humans[at_home].location = Location::Building(homes[2]);
            world.humans[visiting].location = Location::Building(homes[0]);
        }
        let staff = service_staff(
            sim,
            sim.map().get(station).unwrap(),
            proto.prototype().n_workers,
        );
        assert_eq!(staff.slots, 14);
        assert_eq!(
            staff.rows.iter().map(|row| row.id).collect::<Vec<_>>(),
            workers
        );
        assert_eq!(
            staff.rows.iter().map(|row| row.state).collect::<Vec<_>>(),
            [
                StaffState::AtWork,
                StaffState::Commuting,
                StaffState::AtHome,
                StaffState::Other
            ],
        );
        assert_eq!(staff.rows[0].location, "Fire Station");
        assert!(
            staff.rows[1].location.contains("Outdoors"),
            "{}",
            staff.rows[1].location
        );
        assert_eq!(staff.rows[2].location, "Home");
        assert_eq!(staff.rows[3].location, "House");
        assert!(workers
            .into_iter()
            .zip(&staff.rows)
            .all(|(id, row)| { row.name == sim.get(id).unwrap().personal_info.name.to_string() }));
        assert_eq!(
            staff.summary(PopulationScale::REALISTIC, None),
            "Understaffed · 10 open positions"
        );

        assert!(sim
            .read::<CoverageGrid>()
            .service_allocation(station, ServiceKind::Fire)
            .is_none());
        sim.write::<GameTime>().tick = Tick(3 * TICKS_PER_MINUTE);
        coverage_update(sim);
        let allocation = sim
            .read::<CoverageGrid>()
            .service_allocation(station, ServiceKind::Fire)
            .unwrap();
        // Four residents plus the same citizen's separate workplace demand.
        assert_eq!(allocation.people, 5.0);
        assert!(sim.read::<CoverageGrid>().coverage(shop, ServiceKind::Fire) > 0.0);
        assert_eq!(
            coverage_summary(allocation, PopulationScale::REALISTIC),
            format!(
                "Last coverage pass · 5.0 demand units served · {:.0} m reach",
                allocation.distance_m
            ),
        );
        assert!(allocation.distance_m > 0.0);
    }

    #[test]
    fn service_staff_classifies_trips_by_purpose_and_route_status() {
        let mut fixture = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        grid_city(&mut fixture, vec2(700.0, 700.0), 4, 4, 160.0);
        let homes = fill_houses(&mut fixture, 2);
        let worker = spawn_human(&mut fixture.sim, homes[0]).unwrap();
        let human = &mut fixture.sim.world_mut_unchecked().humans[worker];
        human.location = Location::Outside;
        human.router.trip_start = Some(Tick(1));
        human.router.target_dest = Some(Destination::Building(homes[1]));

        human.router.trip_purpose = TripPurpose::Leisure;
        human.decision.kind = HumanDecisionKind::VisitLeisure(homes[1]);
        let leisure = staff_state(human, homes[1], None, None);

        human.router.trip_purpose = TripPurpose::Work;
        let work = staff_state(human, homes[1], None, None);
        human.router.last_error = Some(RouterError::LocatingVehicle);
        let failed = staff_state(human, homes[1], None, None);

        human.router.last_error = None;
        human.router.trip_start = None;
        let pending = staff_state(human, homes[1], None, None);

        human.router.trip_start = Some(Tick(2));
        human.router.target_dest = Some(Destination::Building(homes[0]));
        human.router.trip_purpose = TripPurpose::Home;
        human.decision.kind = HumanDecisionKind::DepositAtHome;
        let groceries = staff_state(human, homes[1], None, None);

        assert_eq!(
            [leisure, work, failed, pending, groceries],
            [
                StaffState::Other,
                StaffState::Commuting,
                StaffState::Other,
                StaffState::Other,
                StaffState::Other
            ],
        );
    }

    #[test]
    fn service_staff_counts_homebound_commutes_only_from_work() {
        let mut fixture = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        let grid = grid_city(&mut fixture, vec2(700.0, 700.0), 4, 4, 160.0);
        let proto = GoodsCompanyID::new("park").prototype();
        let park = fixture
            .sim
            .write::<simulation::map::Map>()
            .build_special_building(
                &OBB::new(vec2(760.0, 679.5), Vec2::X, 20.0, 20.0),
                BuildingKind::GoodsCompany(proto.id),
                proto.bgen,
                None,
                Some(grid.roads[0]),
            )
            .unwrap();
        let [home, visited, other_home] = fill_houses(&mut fixture, 3).try_into().unwrap();
        let sim = &mut fixture.sim;
        let Some(SoulID::GoodsCompany(company)) = company_soul(sim, park, proto.id) else {
            panic!("park must have a company");
        };

        let workers =
            [(park, home), (home, home), (visited, other_home)].map(|(departure, home)| {
                let worker = spawn_human(sim, home).unwrap();
                let door = sim.map().get(departure).unwrap().door_pos;
                {
                    let mut infos = sim.write::<BuildingInfos>();
                    infos.get_out(home, worker.into());
                    infos.get_in(departure, worker.into());
                }
                let human = &mut sim.world_mut_unchecked().humans[worker];
                human.location = Location::Building(departure);
                human.trans.pos = door;
                human.router = Router::new(None);
                human.work = Some(Work::new(park, WorkKind::Worker, 0.0));
                if departure != park {
                    human.decision.wait = u8::MAX;
                }
                worker
            });
        sim.world_mut_unchecked().companies[company].workers.0 = workers.to_vec();
        migrate_filled_jobs(sim);
        let [on_shift, visitor, _] = workers;
        *sim.write::<GameTime>() = GameTime::new(Tick(2 * TICKS_PER_HOUR));
        fixture.run_ticks(1);

        let sim = &mut fixture.sim;
        *sim.write::<GameTime>() = GameTime::new(Tick(11 * TICKS_PER_HOUR));
        sim.world_mut_unchecked().edit_human(visitor, |human| {
            human.decision.wait = u8::MAX;
            human.router.go_to(Destination::Building(park));
            human.router.trip_purpose = TripPurpose::Leisure;
        });
        for _ in 0..20 {
            fixture
                .sim
                .world_mut_unchecked()
                .edit_human(visitor, |human| {
                    // Let the real route enter the park without running unrelated errands.
                    human.decision.wait = u8::MAX;
                    if let Some(RoutingStep::WalkTo(door)) = human.router.cur_step() {
                        human.trans.pos = *door;
                        human.it = Itinerary::NONE;
                    }
                });
            fixture.run_ticks(1);
            if fixture.sim.get(visitor).unwrap().location == Location::Building(park) {
                break;
            }
        }
        assert_eq!(
            fixture.sim.get(visitor).unwrap().location,
            Location::Building(park)
        );
        assert_eq!(
            fixture.sim.get(on_shift).unwrap().location,
            Location::Building(park)
        );
        for worker in workers {
            fixture
                .sim
                .world_mut_unchecked()
                .edit_human(worker, |human| {
                    human.decision.wait = 0;
                    human.decision.kind = HumanDecisionKind::GoHome(human.home.house);
                });
        }
        fixture.run_ticks(4);

        let sim = &fixture.sim;
        assert!(workers.iter().all(|&worker| {
            let human = sim.get(worker).unwrap();
            human.location == Location::Outside
                && human.router.trip_purpose == TripPurpose::Home
                && human.router.last_error.is_none()
        }));
        let states = {
            let staff = service_staff(sim, sim.map().get(park).unwrap(), proto.n_workers);
            workers.map(|worker| {
                staff
                    .rows
                    .iter()
                    .find(|row| row.id == worker)
                    .unwrap()
                    .state
            })
        };
        let sim = &mut fixture.sim;
        let destination = sim.map().get(home).unwrap().door_pos;
        let car =
            spawn_driving_vehicle(sim, VehicleKind::Car, Transform::new(destination)).unwrap();
        let world = sim.world_mut_unchecked();
        world.vehicles[car].it = Itinerary::wait_for_reroute(PathKind::Vehicle, destination);
        let human = &mut world.humans[on_shift];
        human.it = Itinerary::wait_for_reroute(PathKind::Pedestrian, destination);
        let walking = staff_state(human, park, Some(company), None);
        human.it = Itinerary::NONE;
        human.location = Location::Vehicle(car);
        let driving = staff_state(human, park, Some(company), Some(&world.vehicles[car].it));
        assert_eq!(
            (states, [walking, driving]),
            (
                [StaffState::Commuting, StaffState::Other, StaffState::Other],
                [StaffState::Other; 2]
            ),
        );
    }

    #[test]
    fn service_staff_excludes_stalled_pedestrian_and_vehicle_commutes() {
        let mut fixture = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        grid_city(&mut fixture, vec2(700.0, 700.0), 4, 4, 160.0);
        let home = fill_houses(&mut fixture, 1)[0];
        let grid = grid_city(&mut fixture, vec2(1400.0, 700.0), 2, 1, 160.0);
        let park = GoodsCompanyID::new("park").prototype();
        let workplace = fixture
            .sim
            .write::<Map>()
            .build_special_building(
                &OBB::new(vec2(1460.0, 679.5), Vec2::X, 20.0, 20.0),
                BuildingKind::GoodsCompany(park.id),
                park.bgen,
                None,
                Some(grid.roads[0]),
            )
            .unwrap();
        let worker = spawn_human(&mut fixture.sim, home).unwrap();
        fixture
            .sim
            .world_mut_unchecked()
            .edit_human(worker, |human| {
                human.router = Router::new(None);
                human.router.go_to(Destination::Building(workplace));
                human.router.trip_purpose = TripPurpose::Work;
                human.decision.wait = u8::MAX;
            });
        fixture.run_ticks(8);
        let sim = &mut fixture.sim;
        let destination = sim.map().get(workplace).unwrap().door_pos;
        let car =
            spawn_driving_vehicle(sim, VehicleKind::Car, Transform::new(destination)).unwrap();
        let world = sim.world_mut_unchecked();
        world.vehicles[car].it = Itinerary::wait_for_reroute(PathKind::Vehicle, destination);
        let human = &mut world.humans[worker];
        assert_eq!(human.location, Location::Outside);
        assert!(human.router.last_error.is_none());
        assert!(human
            .it
            .is_wait_for_reroute()
            .is_some_and(|ticks| ticks > 0));
        let pedestrian = staff_state(human, workplace, None, None);
        human.it = Itinerary::NONE;
        human.location = Location::Vehicle(car);
        let driver = staff_state(human, workplace, None, Some(&world.vehicles[car].it));
        assert_eq!([pedestrian, driver], [StaffState::Other; 2]);
    }

    #[test]
    fn service_staff_power_output_matches_the_isolated_network() {
        let mut fixture = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        let grid = grid_city(&mut fixture, vec2(700.0, 700.0), 4, 4, 160.0);
        let proto = GoodsCompanyID::new("coal-power-plant").prototype();
        let road = grid.roads[0];
        let plant = fixture
            .sim
            .write::<Map>()
            .build_special_building(
                &OBB::new(vec2(780.0, 607.0), Vec2::X, proto.size.w, proto.size.h),
                BuildingKind::GoodsCompany(proto.id),
                proto.bgen,
                None,
                Some(road),
            )
            .unwrap();
        let home = fill_houses(&mut fixture, 1)[0];
        let sim = &mut fixture.sim;
        let Some(SoulID::GoodsCompany(company)) = company_soul(sim, plant, proto.id) else {
            panic!("coal plant must have a company");
        };
        let worker = spawn_human(sim, home).unwrap();
        sim.world_mut_unchecked().companies[company].workers.0 = vec![worker];
        migrate_filled_jobs(sim);
        fixture.submit(&[WorldCommand::MapRemoveRoad(road)]);
        fixture.run_ticks(1);

        let sim = &fixture.sim;
        let map = sim.map();
        let building = map.get(plant).unwrap();
        assert!(building.connected_road.is_none());
        let network = map
            .electricity
            .net_id(plant)
            .expect("isolated plant network");
        let production = sim
            .read::<ElectricityFlow>()
            .network_stats(network)
            .produced_power;
        assert!(production > Power::ZERO);
        let staff = service_staff(sim, building, proto.n_workers);
        assert_eq!(
            power_output(&map, building, staff.business),
            Some(production)
        );
    }

    #[test]
    fn service_staff_panel_includes_staffed_electricity_producers() {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let coal = GoodsCompanyID::new("coal-power-plant").prototype();
        let solar = GoodsCompanyID::new("solar-panel").prototype();
        assert_eq!(StaffActivity::for_company(coal), Some(StaffActivity::Power));
        assert_eq!(StaffActivity::for_company(solar), None);
    }

    #[test]
    fn service_staff_summary_explains_empty_rosters_and_operating_blockers() {
        let staff = ServiceStaff {
            business: None,
            slots: 2,
            rows: Vec::new(),
        };
        let scale = PopulationScale::REALISTIC;
        assert_eq!(
            staff.summary(scale, None),
            "Understaffed · No workers assigned"
        );
        assert_eq!(
            staff.summary(scale, Some("Power blackout")),
            "Inactive · Power blackout",
        );
        let staff = ServiceStaff { slots: 0, ..staff };
        assert_eq!(staff.summary(scale, None), "Working · No staff required");
    }
}
