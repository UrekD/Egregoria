//! P12-E1 coverage currency is judged per provider extent, not city-wide.

use super::{
    coverage_update, CoverageGrid, REFRESH_INTERVAL, REFRESH_SLOT, STARTUP_INTERVAL, STARTUP_STEP,
};
use crate::info_views::fields::{regional_address_changed, RegionalMode};
use crate::info_views::Sample;
use crate::map::{BuildingID, BuildingKind, LanePatternBuilder, ProjectFilter, RoadID};
use crate::map_dynamic::{electricity_flow_system, BuildingInfos};
use crate::souls::goods_company::company_soul;
use crate::souls::residence::on_house_built;
use crate::tests::TestCtx;
use crate::world::HumanID;
use crate::{Simulation, SoulID};
use geom::{vec2, Vec2, OBB};
use prototypes::{BuildingGen, GameTime, GoodsCompanyID, ServiceKind, Tick};
use slotmapd::KeyData;

const PARK: u64 = 5;

fn road(sim: &Simulation, from: Vec2, to: Vec2) -> RoadID {
    let mut map = sim.map_mut();
    let from = map.project(from.z0(), 0.0, ProjectFilter::INTER);
    let to = map.project(to.z0(), 0.0, ProjectFilter::INTER);
    map.make_connection(from, to, None, &LanePatternBuilder::new().build())
        .unwrap()
        .1
}

fn building(sim: &Simulation, road: RoadID, at: Vec2, kind: BuildingKind) -> BuildingID {
    let id = sim
        .map_mut()
        .build_special_building(
            &OBB::new(at, Vec2::X, 1.0, 1.0),
            kind,
            BuildingGen::NoWalkway {
                door_pos: Vec2::ZERO,
            },
            None,
            Some(road),
        )
        .unwrap();
    sim.write::<BuildingInfos>().insert(id);
    id
}

fn people(first: u32, count: u32) -> impl Iterator<Item = HumanID> {
    (first..first + count).map(|id| KeyData::from_ffi((1_u64 << 32) | u64::from(id)).into())
}

fn house(sim: &Simulation, road: RoadID, at: Vec2, first: u32, occupied: u32) -> BuildingID {
    let id = building(sim, road, at, BuildingKind::House);
    on_house_built(sim, id);
    let mut infos = sim.write::<BuildingInfos>();
    for human in people(first, occupied) {
        infos.add_resident(id, SoulID::Human(human));
    }
    id
}

fn company(sim: &mut Simulation, road: RoadID, at: Vec2, name: &str, staff: u32) -> BuildingID {
    let proto = GoodsCompanyID::new(name);
    let id = building(sim, road, at, BuildingKind::GoodsCompany(proto));
    company_soul(sim, id, proto).unwrap();
    set_staff(sim, id, staff);
    id
}

fn set_staff(sim: &mut Simulation, id: BuildingID, staff: u32) {
    let Some(SoulID::GoodsCompany(company)) = sim.read::<BuildingInfos>().owner(id) else {
        panic!("expected a company on {id:?}");
    };
    sim.world.companies[company].workers.0 = people(1, staff).collect();
    // The market reports staffing changes at the employer's address.
    regional_address_changed(&sim.resources, id);
}

fn update(sim: &mut Simulation, tick: u64) {
    *sim.write::<GameTime>() = GameTime::new(Tick(tick));
    coverage_update(sim);
}

fn slot(cycle: u64, kind: u64) -> u64 {
    cycle * REFRESH_INTERVAL + kind * REFRESH_SLOT + REFRESH_SLOT / 2
}

fn sampled(sample: Sample<f32>) -> bool {
    matches!(sample, Sample::Covered(_) | Sample::CoveredZero)
}

#[test]
fn p12_e1_coverage_pending_is_limited_to_the_edit_extent() {
    let _ = (STARTUP_INTERVAL, STARTUP_STEP);
    let mut sim = TestCtx::new_fast().g;
    let road = road(&sim, vec2(100.0, 400.0), vec2(680.0, 400.0));
    let near = house(&sim, road, vec2(170.0, 420.0), 1, 2);
    let far = house(&sim, road, vec2(640.0, 420.0), 61, 2);
    let park = company(&mut sim, road, vec2(150.0, 420.0), "park", 2);
    let remote = company(&mut sim, road, vec2(660.0, 420.0), "solar-panel", 0);
    {
        let (world, resources) = sim.world_res();
        electricity_flow_system(world, resources);
    }
    sim.set_regional_modes(&[RegionalMode::Coverage]);
    sim.set_info_observation(true);
    update(&mut sim, slot(1, PARK));

    let pending = |sim: &Simulation| {
        sim.service_display_at(ServiceKind::Park, park)
            .unwrap()
            .pending
    };
    let near_sample = |sim: &Simulation| sampled(sim.service_coverage_at(ServiceKind::Park, near));
    assert!(!pending(&sim));
    assert!(near_sample(&sim));
    let revision = sim.read::<CoverageGrid>().revision(ServiceKind::Park);
    let key = sim.regional_coverage_revision(ServiceKind::Park);

    // A hire and a move-in far beyond the park's reach leave it current.
    set_staff(&mut sim, remote, 1);
    sim.write::<BuildingInfos>()
        .add_resident(far, SoulID::Human(people(500, 1).next().unwrap()));
    assert!(
        !pending(&sim),
        "an unrelated edit made the provider pending"
    );
    assert!(
        near_sample(&sim),
        "an unrelated edit hid a covered receiver"
    );
    assert_eq!(
        sim.regional_coverage_revision(ServiceKind::Park),
        key,
        "an edit does not restart a page"
    );
    assert_eq!(
        sim.read::<CoverageGrid>().revision(ServiceKind::Park),
        revision
    );

    // Staffing the park itself, and a move-in inside its reach, are real changes.
    set_staff(&mut sim, park, 1);
    assert!(pending(&sim));
    assert!(!near_sample(&sim));

    // The next scheduled pass publishes both again.
    update(&mut sim, slot(2, PARK));
    assert!(!pending(&sim));
    assert!(near_sample(&sim));
    sim.write::<BuildingInfos>()
        .add_resident(near, SoulID::Human(people(700, 1).next().unwrap()));
    assert!(
        !near_sample(&sim),
        "a move-in in reach changes the receiver's inputs"
    );
}

#[test]
fn p12_e1_steady_edits_elsewhere_never_make_coverage_pending() {
    let mut sim = TestCtx::new_fast().g;
    let road = road(&sim, vec2(100.0, 400.0), vec2(680.0, 400.0));
    let near = house(&sim, road, vec2(170.0, 420.0), 1, 2);
    let park = company(&mut sim, road, vec2(150.0, 420.0), "park", 2);
    let remote = company(&mut sim, road, vec2(660.0, 420.0), "solar-panel", 0);
    {
        let (world, resources) = sim.world_res();
        electricity_flow_system(world, resources);
    }
    sim.set_regional_modes(&[RegionalMode::Coverage]);
    sim.set_info_observation(true);
    update(&mut sim, slot(1, PARK));
    // A city hires continuously between two scheduled passes.
    for _ in 0..10_000 {
        regional_address_changed(&sim.resources, remote);
    }
    assert!(
        !sim.service_display_at(ServiceKind::Park, park)
            .unwrap()
            .pending
    );
    assert!(sampled(sim.service_coverage_at(ServiceKind::Park, near)));
}

fn park_city() -> (Simulation, BuildingID, BuildingID, BuildingID, BuildingID) {
    let mut sim = TestCtx::new_fast().g;
    let road = road(&sim, vec2(100.0, 400.0), vec2(680.0, 400.0));
    let near = house(&sim, road, vec2(170.0, 420.0), 1, 2);
    let far = house(&sim, road, vec2(640.0, 420.0), 61, 2);
    let park = company(&mut sim, road, vec2(150.0, 420.0), "park", 2);
    let solar = company(&mut sim, road, vec2(660.0, 420.0), "solar-panel", 0);
    {
        let (world, resources) = sim.world_res();
        electricity_flow_system(world, resources);
    }
    sim.set_regional_modes(&[RegionalMode::Coverage]);
    sim.set_info_observation(true);
    update(&mut sim, slot(1, PARK));
    (sim, near, far, park, solar)
}

fn pending(sim: &Simulation, park: BuildingID) -> bool {
    sim.service_display_at(ServiceKind::Park, park)
        .unwrap()
        .pending
}

#[test]
fn p12_e1_coverage_follows_unstaffing_and_blackout_of_its_provider() {
    let (mut sim, near, _, park, solar) = park_city();
    assert!(!pending(&sim, park) && sampled(sim.service_coverage_at(ServiceKind::Park, near)));

    // An unstaffed provider no longer serves; the display says so until the next pass.
    set_staff(&mut sim, park, 0);
    assert!(pending(&sim, park));
    assert!(!sampled(sim.service_coverage_at(ServiceKind::Park, near)));
    update(&mut sim, slot(2, PARK));
    assert!(!pending(&sim, park));
    set_staff(&mut sim, park, 2);
    update(&mut sim, slot(3, PARK) + 1);
    update(&mut sim, slot(4, PARK));
    assert!(!pending(&sim, park));

    // Losing the power plant blacks the provider out, whatever its staffing.
    assert!(crate::souls::lifecycle::remove_site(&mut sim, solar));
    crate::utils::scheduler::drain_commands(&mut sim);
    {
        let (world, resources) = sim.world_res();
        electricity_flow_system(world, resources);
    }
    assert!(
        pending(&sim, park),
        "the sample still has the powered provider"
    );
    update(&mut sim, slot(5, PARK));
    assert!(!pending(&sim, park));
}

#[test]
fn p12_e1_removing_an_overlapping_provider_marks_its_old_footprint() {
    let mut sim = TestCtx::new_fast().g;
    let road = road(&sim, vec2(100.0, 400.0), vec2(680.0, 400.0));
    let near = house(&sim, road, vec2(170.0, 420.0), 1, 2);
    let far = house(&sim, road, vec2(640.0, 420.0), 61, 2);
    let first = company(&mut sim, road, vec2(150.0, 420.0), "park", 2);
    let second = company(&mut sim, road, vec2(250.0, 420.0), "park", 2);
    company(&mut sim, road, vec2(660.0, 420.0), "solar-panel", 0);
    {
        let (world, resources) = sim.world_res();
        electricity_flow_system(world, resources);
    }
    sim.set_regional_modes(&[RegionalMode::Coverage]);
    sim.set_info_observation(true);
    update(&mut sim, slot(1, PARK));
    assert!(sampled(sim.service_coverage_at(ServiceKind::Park, near)));
    assert!(sampled(sim.service_coverage_at(ServiceKind::Park, far)));

    // The second provider dominated part of the first one's allocation.
    assert!(crate::souls::lifecycle::remove_site(&mut sim, second));
    crate::utils::scheduler::drain_commands(&mut sim);
    assert!(pending(&sim, first), "the survivor's allocation is stale");
    assert!(!sampled(sim.service_coverage_at(ServiceKind::Park, near)));
    assert!(
        sampled(sim.service_coverage_at(ServiceKind::Park, far)),
        "a receiver beyond the old footprint is untouched"
    );
    update(&mut sim, slot(2, PARK));
    assert!(!pending(&sim, first));
    assert!(sampled(sim.service_coverage_at(ServiceKind::Park, near)));
}

#[test]
fn p12_e1_coverage_waits_for_a_pass_after_a_route_change() {
    let (mut sim, near, far, park, _) = park_city();
    // A new road changes which receivers a provider can reach, wherever it is built.
    road(&sim, vec2(400.0, 300.0), vec2(400.0, 420.0));
    assert!(pending(&sim, park));
    assert!(!sampled(sim.service_coverage_at(ServiceKind::Park, near)));
    assert!(!sampled(sim.service_coverage_at(ServiceKind::Park, far)));
    update(&mut sim, slot(2, PARK));
    assert!(!pending(&sim, park));
    assert!(sampled(sim.service_coverage_at(ServiceKind::Park, near)));
}
