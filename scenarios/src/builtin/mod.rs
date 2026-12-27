mod budget_day;
pub mod demo_cities;
pub mod determinism;
mod economy_loop;
mod fire;
pub use fire::commissioned_station;
mod garbage;
mod health;
pub mod growth_basic;
pub mod p8_tram;
pub mod pathpark;
mod pathpark_resume;
pub mod perf;
pub mod road_use;
pub mod services_basic;
pub mod services_neglect;
pub mod smoke;
pub(crate) mod traffic_repair;
mod transit_basic;
mod water_basic;
pub mod water_fixtures;
mod zones2;

use crate::builders::{grid_city, place_company, place_grid_power_plant};
use crate::{Scenario, ScenarioCtx};
use geom::vec2;
use simulation::SimulationOptions;

pub const PERF_10K: (Scenario, SimulationOptions) = (
    Scenario {
        name: "perf_10k",
        run: perf::run_10k,
    },
    perf::OPTIONS,
);

pub const P9_SCALE: (Scenario, SimulationOptions) = fire::SCALE;
pub const P9_SOAK: (Scenario, SimulationOptions) = fire::SOAK;
pub const P9_CLOSURE_SCALE: (Scenario, SimulationOptions) = fire::CLOSURE_SCALE;

pub const ZONES2_L3: (Scenario, SimulationOptions) = zones2::ATTAINMENT;

pub const SCENARIOS: &[(Scenario, SimulationOptions)] = &[
    (
        Scenario {
            name: budget_day::SCENARIO.0.name,
            run: run_served_budget_day,
        },
        budget_day::SCENARIO.1,
    ),
    economy_loop::SCENARIO,
    fire::RESPONSE,
    fire::REPAIR,
    fire::RUINS,
    fire::RESUME,
    garbage::CORRIDOR,
    garbage::DEPOT_FULL,
    health::CARE,
    growth_basic::SCENARIO,
    pathpark::BASIC,
    pathpark::PRESSURE,
    pathpark::EDITS,
    pathpark::GROWABLES,
    services_basic::SCENARIO,
    services_neglect::SCENARIO,
    transit_basic::SCENARIO,
    water_basic::SCENARIO,
    (
        Scenario {
            name: "smoke",
            run: smoke::run,
        },
        smoke::OPTIONS,
    ),
    (
        Scenario {
            name: "determinism",
            run: determinism::run,
        },
        smoke::OPTIONS,
    ),
    (
        Scenario {
            name: "perf",
            run: perf::run,
        },
        perf::OPTIONS,
    ),
    zones2::CITY,
    zones2::CONTROLLED,
    ZONES2_L3,
];

pub fn zones2_scenarios() -> impl Iterator<Item = &'static (Scenario, SimulationOptions)> {
    SCENARIOS.iter().filter(|(scenario, _)| scenario.name.starts_with("zones2_"))
}

fn run_served_budget_day(ctx: &mut ScenarioCtx) -> Result<(), String> {
    // An approach from the north keeps the power spur connected at the
    // corner while the smoke grid adds its first eastbound road.
    grid_city(ctx, vec2(700.0, 475.0), 1, 2, 225.0);
    let spur_origin = vec2(700.0, 500.0);
    let plant = place_grid_power_plant(ctx, spur_origin)?;
    let sites = services_basic::place_prevention_fixture_services(
        ctx,
        spur_origin,
        [
            ("water-pump", vec2(-225.0, 230.0)),
            ("sewage-outlet", vec2(-145.0, 230.0)),
            ("fire-station", vec2(-65.0, 230.0)),
        ],
    )?;
    place_company(ctx, "coal-mine", spur_origin + vec2(40.0, 75.0))
        .ok_or("could not place coal supplier for the budget fixture")?;
    (budget_day::SCENARIO.0.run)(ctx)?;
    services_basic::check_service_network(ctx, plant, &sites, "budget_day final")
}
