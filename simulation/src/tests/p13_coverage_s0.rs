//! S0 service-coverage telemetry (PI-COVERAGE-S0, SERVICE-COVERAGE r3 §11).
//!
//! Red-first scaffolding tests: integer spec edges (§3), split-demand
//! conservation (§4), crew-complete eligibility (§6), clinic streams (§5),
//! and the two identity pins (budget cursor survives reload; occupancy-only
//! refresh keeps cached distances).

use prototypes::ServiceKind;
use slotmapd::KeyData;
use std::collections::{BTreeMap, BTreeSet};

use crate::map::BuildingID;
use crate::map_dynamic::coverage_telemetry::{
    availability, quality, response_seconds, score_permille, split_shares, utilisation_permille,
    RHO_SATURATED, T_FULL_S, T_ZERO_S, V_EFF_DM_PER_S,
};
use crate::map_dynamic::{CoverageGrid, REFRESH_INTERVAL, REFRESH_SLOT};
use crate::tests::p9_fire::staffed_fire_at_alarm;
use crate::tests::TestCtx;
use crate::{Simulation, SoulID};
use geom::vec2;

struct TempDir(std::path::PathBuf);
impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// Copy of the p2abc fixture helper (private there); places a service building
/// beside a road, starts its company and returns the building id.
fn place_company(
    test: &mut TestCtx,
    name: &str,
    position: geom::Vec2,
    road: crate::map::RoadID,
) -> crate::map::BuildingID {
    use crate::map::{BuildingKind, Zone};
    use crate::souls::goods_company::company_soul;
    use crate::world_command::WorldCommand;
    use geom::{Polygon, Vec2, OBB};
    use prototypes::GoodsCompanyID;
    let proto = GoodsCompanyID::new(name).prototype();
    let kind = BuildingKind::GoodsCompany(proto.id);
    let (position, direction) = if proto.id.is_service() {
        let map = test.g.map();
        let road = &map.roads()[road];
        let nearest = road.points().project_2d(position).xy();
        let outward = (position - nearest).normalize();
        (nearest + outward * (road.width * 0.5 + 10.25), outward)
    } else {
        (position, Vec2::X)
    };
    let zone = proto.zone.as_ref().map(|_| {
        let bounds = OBB::new(position, Vec2::X, 120.0, 120.0);
        Zone::new(Polygon::from(bounds.corners.as_slice()), Vec2::X)
    });
    test.apply(&[WorldCommand::MapBuildSpecialBuilding {
        pos: OBB::new(position, direction, 20.0, 20.0),
        kind,
        gen: proto.bgen,
        zone,
        connected_road: Some(road),
    }]);
    let building = test
        .g
        .map()
        .buildings()
        .values()
        .find(|b| b.kind == kind && b.obb.center() == position)
        .unwrap_or_else(|| panic!("could not place {name}"))
        .id;
    assert!(company_soul(&mut test.g, building, proto.id).is_some());
    building
}

fn bid(n: u64) -> BuildingID {
    BuildingID::from(KeyData::from_ffi(n))
}

/// The staffed fire fixture plus a household on a *different* loop road: the
/// household is only reachable through the search queue (never the same-road
/// direct path), so a tiny scan budget stops mid-search and the next pass
/// must resume.
fn two_road_city() -> (TestCtx, crate::map::BuildingID, BuildingID) {
    use geom::vec3;
    let (mut test, station, _site, _crew) = staffed_fire_at_alarm();
    // Build on the nearest free lot of a *different* loop road: reachable
    // only through the route graph, never the same-road direct path.
    let mut lots: Vec<_> = {
        let map = test.g.map();
        let station_road = map
            .get(station)
            .unwrap()
            .connected_road
            .expect("station road");
        let door = map.get(station).unwrap().door_pos.xy();
        let lots: Vec<_> = map
            .lots()
            .values()
            .filter(|lot| lot.parent != station_road)
            .map(|lot| (lot.shape.center().distance2(door), lot.id))
            .collect();
        lots
    };
    lots.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut house = None;
    for (_distance, lot) in lots {
        if let Some(built) = test.g.map_mut().build_house(lot) {
            house = Some(built);
            break;
        }
    }
    let house = house.expect("a loop-road lot must take a house");
    test.g
        .write::<crate::map_dynamic::BuildingInfos>()
        .insert(house);
    crate::souls::residence::on_house_built(&test.g, house);
    let soul = crate::souls::human::spawn_human(&mut test.g, house).unwrap();
    test.g
        .write::<crate::map_dynamic::BuildingInfos>()
        .add_resident(house, SoulID::Human(soul));
    // Let dispatch fill the night roster before isolating the coverage system.
    test.tick_fast();
    (test, station, house)
}

/// coverage_update staggers the six kinds across refresh slots; advance
/// through slots until the Fire telemetry exists and return it.
fn first_fire_pass(test: &mut TestCtx) -> crate::map_dynamic::coverage_telemetry::KindTelemetry {
    // offset 3 minutes selects coverage kind index 1 (Fire).
    let mut tick = 3 * prototypes::TICKS_PER_MINUTE;
    for _ in 0..12 {
        *test.g.write::<prototypes::GameTime>() = prototypes::GameTime::new(prototypes::Tick(tick));
        crate::map_dynamic::coverage_update(&mut test.g);
        if let Some(telemetry) = test
            .g
            .read::<CoverageGrid>()
            .kind_telemetry(ServiceKind::Fire)
        {
            return telemetry.clone();
        }
        tick += REFRESH_INTERVAL;
    }
    panic!("the fire pass never ran");
}

/// §3 pin: ρ_pm = round_half_up(M·B/(60·U)) for milli-calls M=900, B=45, U=2.
#[test]
fn s0_rho_pin_rounds_half_up() {
    assert_eq!(utilisation_permille(900, 45, 2), 338);
    assert_eq!(utilisation_permille(450, 45, 2), 169); // 168.75 → 169
    assert_eq!(utilisation_permille(225, 45, 2), 84); // 84.375 → 84
    assert_eq!(utilisation_permille(9000, 45, 2), 3375);
    assert_eq!(utilisation_permille(0, 45, 2), 0);
    // U = 0 has no utilisation; availability collapses to 0.
    assert_eq!(utilisation_permille(900, 45, 0), RHO_SATURATED);
}

/// §3: soft knee truncates; the §4 table values reproduce exactly.
#[test]
fn s0_availability_soft_knee_truncates() {
    assert_eq!(availability(338), 747);
    assert_eq!(availability(169), 855);
    assert_eq!(availability(84), 922);
    assert_eq!(availability(3375), 228);
    assert_eq!(availability(1688), 372);
    assert_eq!(availability(844), 542);
    assert_eq!(availability(RHO_SATURATED), 0);
    // Monotone decreasing in ρ.
    let mut prev = u32::MAX;
    for rho in (0..4000).step_by(37) {
        let a = availability(rho);
        assert!(a <= prev && a <= 1_000_000);
        prev = a;
    }
}

/// §3: ordered thresholds, saturating subtraction on the time term only.
#[test]
fn s0_quality_thresholds_and_monotonicity() {
    assert_eq!(quality(T_FULL_S), 1000);
    assert_eq!(quality(T_FULL_S - 100), 1000);
    assert_eq!(quality(T_ZERO_S), 0);
    assert_eq!(quality(T_ZERO_S + 100), 0);
    let mut prev = 1001u32;
    for t in (0..=T_ZERO_S).step_by(7) {
        let q = quality(t);
        assert!(q <= prev && q <= 1000);
        prev = q;
    }
    // Linear between the thresholds, truncated: (720−480)·1000/480 = 500.
    assert_eq!(quality(480), 500);
    // Response seconds round up at V_EFF (750 m/min = 125 dm/s).
    assert_eq!(response_seconds(0), 0);
    assert_eq!(response_seconds(V_EFF_DM_PER_S), 1);
    assert_eq!(response_seconds(V_EFF_DM_PER_S + 1), 2);
    assert_eq!(response_seconds(8_990), 72); // 899 m at 750 m/min (design §3)
}

/// §3: zero total weight yields no shares and no division; E = 0 downstream.
#[test]
fn s0_zero_weight_yields_no_shares() {
    assert!(split_shares(&[(bid(1), 0), (bid(2), 0)]).is_empty());
    assert!(split_shares(&[]).is_empty());
    assert_eq!(score_permille(&[]), 0);
}

/// §3: shares by largest remainder to permille, Σ = 1000 exactly, ties by
/// ascending BuildingID; positive total weight only.
#[test]
fn s0_shares_largest_remainder_and_ties() {
    let shares = split_shares(&[(bid(3), 1), (bid(1), 1), (bid(2), 1)]);
    assert_eq!(shares.values().sum::<u32>(), 1000);
    // 333⅓ each: the two lowest IDs take the remainder units, in ID order.
    assert_eq!(shares[&bid(1)], 334);
    assert_eq!(shares[&bid(2)], 333);
    assert_eq!(shares[&bid(3)], 333);
    // Equal weights → equal remainders → ascending-ID tie-break.
    let even = split_shares(&[(bid(9), 5), (bid(4), 5)]);
    assert_eq!(even.values().sum::<u32>(), 1000);
    assert_eq!(even[&bid(4)], 500);
    // Weights are deterministic regardless of input order.
    let reordered = split_shares(&[(bid(2), 1), (bid(3), 1), (bid(1), 1)]);
    assert_eq!(reordered, shares);
    // Conservation on an uneven split: 2/3 vs 1/3 → 667/333.
    let two_thirds = split_shares(&[(bid(1), 2), (bid(2), 1)]);
    assert_eq!(two_thirds[&bid(1)], 667);
    assert_eq!(two_thirds[&bid(2)], 333);
}

/// §3/§4: single provider on a single site reduces to q·a/1000; wide products
/// stay in u128 and truncate.
#[test]
fn s0_score_reduces_and_saturates() {
    assert_eq!(score_permille(&[(1000, 1000, 747)]), 747);
    assert_eq!(score_permille(&[(500, 1000, 855), (500, 1000, 855)]), 855);
    assert_eq!(score_permille(&[(1000, 0, 1000)]), 0);
    // s·q·a at the widest inputs stays in u128; the permille result truncates.
    assert_eq!(score_permille(&[(1000, 1000, u32::MAX)]), u32::MAX);
    assert_eq!(score_permille(&[(333, 1000, 747)]), 248); // 248.751 → 248
}

/// Build up to `count` houses on the lots nearest `center`. Building consumes
/// the lot record, so this walks a snapshot of the lot list and skips any lot
/// that refuses a house — it never panics on lot exhaustion.
fn build_houses_toward(test: &mut TestCtx, center: geom::Vec2, count: usize) -> Vec<BuildingID> {
    let mut candidates: Vec<(f32, crate::map::LotID)> = test
        .g
        .map()
        .lots()
        .values()
        .map(|lot| (lot.shape.center().distance2(center), lot.id))
        .collect();
    candidates.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
    let mut built = Vec::new();
    for (_dist, lot) in candidates {
        if built.len() >= count {
            break;
        }
        let Some(b) = test.g.map_mut().build_house(lot) else {
            continue;
        };
        test.g
            .write::<crate::map_dynamic::BuildingInfos>()
            .insert(b);
        crate::souls::residence::on_house_built(&test.g, b);
        built.push(b);
    }
    built
}

/// §6(a): one staffed bay of two → U = 1 (crew-complete units, not heads);
/// §6(c): an unstaffed station has no complete crews.
#[test]
fn s0_crew_complete_counts_crews_not_heads() {
    let (mut test, station, _site, _crew) = staffed_fire_at_alarm();
    // The roster fills on the first ticks; count once crews are indoors.
    for _ in 0..40 {
        if crate::services::fire::service_station(&test.g, station)
            .is_some_and(|view| view.crews_home >= 1)
        {
            break;
        }
        test.tick_fast();
    }
    assert_eq!(
        crate::services::fire::telemetry_crews_complete(&test.g, station),
        1
    );
    let (unstaffed, empty_station) = crate::tests::p9_fire::fire_station_on_parking_loop();
    assert_eq!(
        crate::services::fire::telemetry_crews_complete(&unstaffed.g, empty_station),
        0
    );
}

/// §6(b): committed crews count once — with every truck out on a call the
/// crew-complete cache is unchanged (no cliff to zero).
#[test]
fn s0_committed_crews_keep_their_capacity() {
    use crate::services::fire::service_station;
    let (mut test, station, _site, _crew) = staffed_fire_at_alarm();
    for _ in 0..40 {
        if service_station(&test.g, station).is_some_and(|view| view.crews_home >= 1) {
            break;
        }
        test.tick_fast();
    }
    let before = crate::services::fire::telemetry_crews_complete(&test.g, station);
    assert_eq!(before, 1);
    // Run until the alarm dispatches a truck; the crew leaves the station.
    let mut dispatched = false;
    for _ in 0..200 {
        test.tick_fast();
        if service_station(&test.g, station).is_some_and(|view| view.crews_out >= 1) {
            dispatched = true;
            break;
        }
    }
    assert!(dispatched, "the fixture alarm must dispatch a crew");
    let after = crate::services::fire::telemetry_crews_complete(&test.g, station);
    assert_eq!(after, before, "committed crews must still count toward U");
}

/// §5/High-2: a household 900 m from the only clinic misses both streams
/// despite falling within the 1500 m fire reach; in-catchment residents count.
#[test]
fn s0_clinic_catchment_gates_both_streams() {
    // A larger map: the default 512-unit map cannot hold a household beyond
    // the clinic's 800 m catchment at all.
    let mut test = TestCtx::new_with_terrain(3);
    // The clinic's supply road along y=190; the door lands just south of it.
    let before: BTreeSet<_> = test.g.map().roads().keys().collect();
    test.build_roads(&[geom::vec3(50.0, 190.0, 0.0), geom::vec3(400.0, 190.0, 0.0)]);
    let road_a = test
        .g
        .map()
        .roads()
        .keys()
        .find(|r| !before.contains(r))
        .expect("clinic supply road");
    let clinic = place_company(&mut test, "clinic", vec2(220.0, 160.0), road_a);
    let door = {
        let map = test.g.map();
        let building = map.buildings().values().find(|b| b.id == clinic).unwrap();
        building.door_pos.xy()
    };
    // A second road 900 m from the door; its lots feed the far household.
    let before2: BTreeSet<_> = test.g.map().roads().keys().collect();
    let far_y = door.y + 900.0;
    test.build_roads(&[geom::vec3(170.0, far_y, 0.0), geom::vec3(270.0, far_y, 0.0)]);
    let road_b = test
        .g
        .map()
        .roads()
        .keys()
        .find(|r| !before2.contains(r))
        .expect("far supply road");
    let lot_near = |road: crate::map::RoadID, aim: geom::Vec2| -> crate::map::LotID {
        test.g
            .map()
            .lots()
            .values()
            .filter(|lot| lot.parent == road)
            .min_by(|a, b| {
                a.shape
                    .center()
                    .distance2(aim)
                    .total_cmp(&b.shape.center().distance2(aim))
            })
            .expect("the fixture road must offer lots")
            .id
    };
    let build_lot = |test: &mut TestCtx, lot: crate::map::LotID| -> BuildingID {
        let b = test
            .g
            .map_mut()
            .build_house(lot)
            .expect("lot must take a house");
        test.g
            .write::<crate::map_dynamic::BuildingInfos>()
            .insert(b);
        crate::souls::residence::on_house_built(&test.g, b);
        b
    };
    // One household on the clinic's own road (inside the catchment), one on
    // the far road ~900 m out (outside it).
    let near_lot = lot_near(road_a, vec2(350.0, 190.0));
    let far_lot = lot_near(road_b, vec2(220.0, far_y));
    let near = build_lot(&mut test, near_lot);
    let far = build_lot(&mut test, far_lot);
    for house in [near, far] {
        let soul = crate::souls::human::spawn_human(&mut test.g, house).unwrap();
        test.g
            .write::<crate::map_dynamic::BuildingInfos>()
            .add_resident(house, SoulID::Human(soul));
    }
    let inside =
        crate::map_dynamic::coverage_telemetry::clinic_estimate(&test.g, clinic, 10).unwrap();
    assert_eq!(inside.clinic, clinic);
    assert_eq!(
        inside.catchment_pop, 1,
        "only the in-catchment resident counts"
    );
    assert_eq!(
        inside.overflowed_pop, 0,
        "the clean fixture home reports no waste overflow"
    );
    assert_eq!(inside.lambda_bed_micro > 0, true);
    assert_eq!(inside.lambda_amb_micro, inside.lambda_bed_micro / 20); // 5 % severe share
                                                                       // ρ_bed and ρ_amb are independent streams.
    assert!(inside.rho_bed != inside.rho_amb || inside.lambda_bed_micro != inside.lambda_amb_micro);
    assert!(inside.transport_minutes >= 1);
}

/// A two-clinic city for walk-in attribution: one road, a near clinic at
/// x=195, a far clinic at x=285, and a home at x=230 inside both catchments
/// and nearer the near clinic.
fn two_clinic_city() -> (
    TestCtx,
    crate::map::BuildingID,
    crate::map::BuildingID,
    crate::map::BuildingID,
    crate::map::RoadID,
) {
    let mut test = TestCtx::new_fast();
    let before: BTreeSet<_> = test.g.map().roads().keys().collect();
    test.build_roads(&[geom::vec3(85.0, 115.0, 0.0), geom::vec3(390.0, 115.0, 0.0)]);
    let road = test
        .g
        .map()
        .roads()
        .keys()
        .find(|r| !before.contains(r))
        .expect("fixture road");
    let near = place_company(&mut test, "clinic", vec2(195.0, 145.0), road);
    let far = place_company(&mut test, "clinic", vec2(285.0, 145.0), road);
    let lot = fixture_lot(&test, road, vec2(230.0, 115.0));
    let home = fixture_house(&mut test, lot);
    let resident = crate::souls::human::spawn_human(&mut test.g, home).expect("resident");
    test.g
        .write::<crate::map_dynamic::BuildingInfos>()
        .add_resident(home, SoulID::Human(resident));
    (test, near, far, home, road)
}

fn fixture_lot(test: &TestCtx, road: crate::map::RoadID, aim: geom::Vec2) -> crate::map::LotID {
    test.g
        .map()
        .lots()
        .values()
        .filter(|lot| lot.parent == road)
        .min_by(|a, b| {
            a.shape
                .center()
                .distance2(aim)
                .total_cmp(&b.shape.center().distance2(aim))
        })
        .expect("the fixture road must offer lots")
        .id
}

fn fixture_house(test: &mut TestCtx, lot: crate::map::LotID) -> BuildingID {
    let b = test
        .g
        .map_mut()
        .build_house(lot)
        .expect("lot must take a house");
    test.g
        .write::<crate::map_dynamic::BuildingInfos>()
        .insert(b);
    crate::souls::residence::on_house_built(&test.g, b);
    b
}

/// Fill every bed of a fixture clinic through the real admission path. Each
/// holder gets its own house and remains a resident there during treatment.
fn occupy_all_beds(test: &mut TestCtx, clinic: crate::map::BuildingID, road: crate::map::RoadID) {
    use crate::services::health::{
        clinic_spec, occupy_fixture_bed, BedRef, CaseOrigin, Conditions, Severity,
    };
    let spec = clinic_spec(test.g.map().get(clinic).unwrap()).unwrap().2;
    let mut lots: Vec<_> = test
        .g
        .map()
        .lots()
        .values()
        .filter(|lot| lot.parent == road)
        .map(|lot| (lot.shape.center().distance2(vec2(230.0, 115.0)), lot.id))
        .collect();
    lots.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut homes = Vec::new();
    for (_distance, lot) in lots {
        if homes.len() == spec.beds as usize {
            break;
        }
        let Some(home) = test.g.map_mut().build_house(lot) else {
            continue;
        };
        test.g
            .write::<crate::map_dynamic::BuildingInfos>()
            .insert(home);
        crate::souls::residence::on_house_built(&test.g, home);
        homes.push(home);
    }
    assert_eq!(
        homes.len(),
        spec.beds as usize,
        "the fixture road must offer a house per bed"
    );
    for (slot, home) in homes.iter().enumerate() {
        let holder = crate::souls::human::spawn_human(&mut test.g, *home).expect("bed holder");
        Conditions::register_case(
            &test.g,
            holder,
            Severity::Mild,
            CaseOrigin::Illness { site: *home },
        );
        occupy_fixture_bed(
            &mut test.g,
            holder,
            BedRef {
                clinic,
                slot: slot as u16,
            },
        );
    }
}

/// The first clinic in the cursor order is also the nearest in this fixture.
/// Once full, it must receive none of the estimated walk-ins.
#[test]
fn s0_clinic_estimates_charge_the_receiving_clinic() {
    use crate::services::health::{clinic_spec, Conditions};
    let (mut test, near, far, _home, road) = two_clinic_city();
    occupy_all_beds(&mut test, near, road);

    let near_spec = clinic_spec(test.g.map().get(near).unwrap()).unwrap().2;
    assert!(
        test.g
            .read::<Conditions>()
            .available_bed(near, near_spec)
            .is_none(),
        "the fixture clinic must be full"
    );

    let near_est =
        crate::map_dynamic::coverage_telemetry::clinic_estimate(&test.g, near, 10).unwrap();
    let far_est =
        crate::map_dynamic::coverage_telemetry::clinic_estimate(&test.g, far, 10).unwrap();
    assert_eq!(
        near_est.catchment_pop, 0,
        "a full clinic must not be charged walk-ins it cannot admit"
    );
    assert_eq!(near_est.lambda_bed_micro, 0);
    // Every bed holder's receiving clinic is the vacant `far` (near cannot
    // admit), plus the fixture household resident — the full fixture demand
    // lands on far, never on the full nearest clinic.
    assert_eq!(
        far_est.catchment_pop,
        near_spec.beds as u32 + 1,
        "the vacant receiving clinic is charged"
    );
    assert!(far_est.lambda_bed_micro > 0);
}

/// Round-3 item 1: severe requests and completed ambulance transports count
/// separately; a raised request without a completed transport counts only as
/// a request.
#[test]
fn s0_severe_request_counts_until_a_transport_completes() {
    use crate::services::health::{occupy_fixture_bed, BedRef, CaseOrigin, Conditions, Severity};
    let (mut test, _near, far, home, _road) = two_clinic_city();
    let person = crate::souls::human::spawn_human(&mut test.g, home).expect("second resident");
    Conditions::register_case(
        &test.g,
        person,
        Severity::Severe,
        CaseOrigin::Illness { site: home },
    );
    let streams = test.g.read::<Conditions>().health_streams();
    assert_eq!(streams.severe_requests, 1);
    assert_eq!(streams.transports_completed, 0);

    // A walk-in admission (bed present, no trip) is still not a transport.
    occupy_fixture_bed(
        &mut test.g,
        person,
        BedRef {
            clinic: far,
            slot: 0,
        },
    );
    let streams = test.g.read::<Conditions>().health_streams();
    assert_eq!(streams.severe_requests, 1);
    assert_eq!(streams.transports_completed, 0);
}

/// §8/identity: an occupancy-only change (resident added) refreshes the
/// crew-complete cache but keeps the cached network distances.
#[test]
fn s0_occupancy_only_refresh_keeps_cached_distances() {
    use crate::map_dynamic::coverage_update;
    use prototypes::{GameTime, Tick};
    let (mut test, station, _site, crew) = staffed_fire_at_alarm();
    let home = test.g.world.humans[crew[0]].home.house;
    // First fire pass: REFRESH_SLOT offset lands on COVERAGE_KINDS index 1 (Fire).
    *test.g.write::<GameTime>() = GameTime::new(Tick(REFRESH_SLOT + REFRESH_SLOT / 2));
    coverage_update(&mut test.g);
    let before = test
        .g
        .read::<CoverageGrid>()
        .kind_telemetry(ServiceKind::Fire)
        .expect("fire telemetry after pass")
        .clone();
    assert!(before.distance_passes >= 1);
    assert!(
        before.response.contains_key(&(station, home)),
        "the exact home whose occupancy changes was measured"
    );
    assert!(before.capacity.contains_key(&station));

    crate::souls::human::spawn_human(&mut test.g, home).expect("the fixture home must have room");

    // Next fire pass in the following refresh interval.
    *test.g.write::<GameTime>() =
        GameTime::new(Tick(REFRESH_INTERVAL + REFRESH_SLOT + REFRESH_SLOT / 2));
    coverage_update(&mut test.g);
    let after = test
        .g
        .read::<CoverageGrid>()
        .kind_telemetry(ServiceKind::Fire)
        .unwrap()
        .clone();
    assert_eq!(
        after.distance_passes, before.distance_passes,
        "occupancy-only refresh must reuse cached distances"
    );
    assert!(
        after.capacity_passes > before.capacity_passes,
        "crew-complete cache refreshes every pass"
    );
    assert_eq!(after.response, before.response);
    assert!(after.occupancy > before.occupancy);
}

/// §4 pure core: split_demand pairs each site's demand over eligible providers
/// by cached distance, conserves λ, and drops ineligible providers (S0 fix
/// round: the aggregation is testable without simulation state).
#[test]
fn s0_split_demand_pairs_conserves_and_drops_ineligible() {
    use crate::map_dynamic::coverage_telemetry::{split_demand, ProviderCapacity};
    let capacity = |crews: u16| ProviderCapacity {
        crews_complete: crews,
        road_connected: true,
        powered: true,
        proxy: false,
    };
    let (near, far, dead, site_a, site_b) = (bid(1), bid(2), bid(3), bid(10), bid(11));
    let capacities: BTreeMap<BuildingID, ProviderCapacity> = BTreeMap::from([
        (near, capacity(1)),
        (far, capacity(2)),
        (
            dead,
            ProviderCapacity {
                crews_complete: 0,
                ..capacity(0)
            },
        ),
    ]);
    // Site A: near and far in reach, dead has no cached distance at all.
    // Site B: only far has a cached distance.
    let sites = vec![
        (site_a, 1_000u64, vec![(near, 3_000u32), (far, 9_000u32)]),
        (site_b, 1_000u64, vec![(far, 6_000u32), (dead, 1_000u32)]),
    ];
    let plan = split_demand(&sites, &capacities, 30);
    assert_eq!(plan.sites.len(), 2);
    let shares_a = &plan.sites[0].shares;
    assert_eq!(
        shares_a.values().sum::<u32>(),
        1000,
        "site A split conserves"
    );
    assert!(
        shares_a[&near] > shares_a[&far],
        "the nearer provider takes the larger share"
    );
    let shares_b = &plan.sites[1].shares;
    assert_eq!(shares_b.len(), 1, "the ineligible provider is dropped");
    assert!(shares_b.contains_key(&far));
    // λ conservation: every micro-call lands on exactly one provider.
    let total: u64 = plan.providers.values().map(|p| p.lambda_micro).sum();
    assert_eq!(total, 2_000, "provider λ sums to the site demand");
    assert!(
        !plan.providers.contains_key(&dead),
        "ineligible providers stay out"
    );
}

/// §5 fix round: overlapping clinic catchments charge each household once —
/// the nearest clinic wins — and a household outside every catchment stays
/// unallocated.
#[test]
fn s0_clinic_estimates_conserve_overlapping_catchments() {
    let mut test = TestCtx::new_fast();
    let before: BTreeSet<_> = test.g.map().roads().keys().collect();
    test.build_roads(&[geom::vec3(50.0, 190.0, 0.0), geom::vec3(400.0, 190.0, 0.0)]);
    let road_a = test
        .g
        .map()
        .roads()
        .keys()
        .find(|r| !before.contains(r))
        .expect("clinic supply road");
    let clinic_a = place_company(&mut test, "clinic", vec2(220.0, 160.0), road_a);
    let door_a = test.g.map().get(clinic_a).unwrap().door_pos.xy();
    // A second clinic 30 m down the same road: both catchments cover the
    // household built at clinic A's door.
    let clinic_b = place_company(&mut test, "clinic", vec2(250.0, 160.0), road_a);
    let lot = test
        .g
        .map()
        .lots()
        .values()
        .filter(|lot| lot.parent == road_a)
        .min_by(|a, b| {
            a.shape
                .center()
                .distance2(door_a)
                .total_cmp(&b.shape.center().distance2(door_a))
        })
        .expect("the fixture road must offer lots")
        .id;
    let house = test
        .g
        .map_mut()
        .build_house(lot)
        .expect("lot must take a house");
    test.g
        .write::<crate::map_dynamic::BuildingInfos>()
        .insert(house);
    crate::souls::residence::on_house_built(&test.g, house);
    let soul = crate::souls::human::spawn_human(&mut test.g, house).unwrap();
    test.g
        .write::<crate::map_dynamic::BuildingInfos>()
        .add_resident(house, SoulID::Human(soul));
    let estimates = crate::map_dynamic::coverage_telemetry::clinic_estimates(&test.g, 10);
    let estimate_a = estimates.get(&clinic_a).expect("clinic A estimated");
    let estimate_b = estimates.get(&clinic_b).expect("clinic B estimated");
    assert_eq!(
        estimate_a.catchment_pop + estimate_b.catchment_pop,
        1,
        "the household is charged exactly once across overlapping catchments"
    );
    assert_eq!(estimate_a.clinic, clinic_a);
}

fn assert_matching_demand(
    expected: &crate::map_dynamic::coverage_telemetry::DemandPlan,
    actual: &crate::map_dynamic::coverage_telemetry::DemandPlan,
    station: BuildingID,
    house: BuildingID,
) {
    let site = expected
        .sites
        .iter()
        .find(|site| site.site == house)
        .expect("the queued household must have a demand estimate");
    assert_eq!(site.shares.get(&station), Some(&1000));
    let provider = &expected.providers[&station];
    assert!(provider.lambda_micro > 0 && provider.e_permille > 0);
    assert_eq!(actual, expected);
}

/// §8 fix round: a measurement pass that exhausts its visit budget is marked
/// partial and the next pass resumes to the same cache an unbounded pass
/// produced, instead of freezing the incomplete distances.
#[test]
fn s0_partial_budget_resume_matches_the_full_pass() {
    use crate::map_dynamic::{coverage_update, set_telemetry_scan_budget};
    use prototypes::{GameTime, Tick};

    let (mut test, station, house) = two_road_city();
    set_telemetry_scan_budget(None);
    let full = fire_pass_at(&mut test, NIGHT_FIRE_PASS);
    assert!(!full.partial(), "an unbounded pass completes");
    assert!(
        full.response.contains_key(&(station, house)),
        "the unbounded pass reaches the queued household"
    );

    // A fresh city under a one-visit budget stops partial; repeated passes
    // resume from the heap cursor and converge on the unbounded cache.
    let (mut test2, _station2, _house2) = two_road_city();
    set_telemetry_scan_budget(Some(1));
    let mut resumed = fire_pass_at(&mut test2, NIGHT_FIRE_PASS);
    assert!(resumed.partial(), "a one-visit budget must stop partial");
    let mut passes = 1;
    let mut tick = NIGHT_FIRE_PASS + REFRESH_INTERVAL;
    while resumed.partial() {
        *test2.g.write::<GameTime>() = GameTime::new(Tick(tick));
        coverage_update(&mut test2.g);
        passes += 1;
        // At most two seeds and one pop per directed edge.
        assert!(
            passes <= 2 + 2 * test2.g.map().roads().len(),
            "the resumed passes must converge"
        );
        resumed = test2
            .g
            .read::<CoverageGrid>()
            .kind_telemetry(ServiceKind::Fire)
            .expect("fire telemetry")
            .clone();
        tick += REFRESH_INTERVAL;
    }
    set_telemetry_scan_budget(None);
    assert!(
        passes >= 2,
        "a one-visit budget must need more than one pass"
    );
    assert_eq!(resumed.response, full.response);
    assert_eq!(resumed.plan.providers.len(), full.plan.providers.len());
    assert_matching_demand(&full.plan, &resumed.plan, station, house);
}

/// Round-3 item 3: per-provider resume. A long chain road puts two fire
/// stations under different gate-limited reachable sets, so under a one-visit
/// budget they need strictly different numbers of passes. The faster provider
/// must stay `Complete` (untouched) while the slower one keeps resuming, and
/// a fully Complete cache is not re-measured on later passes.
#[test]
fn s0_completed_provider_waits_only_for_its_own_resume() {
    use crate::map_dynamic::{
        coverage_telemetry::ScanState, coverage_update, set_telemetry_scan_budget,
    };
    use geom::{vec3, Vec2};
    use prototypes::{GameTime, Tick, TICKS_PER_MINUTE};

    // A 2.4 km chain (one merged polyline): the end-anchored west station
    // has a single in-gate endpoint and finishes inside its one-visit
    // budget, while the mid-chain station has both endpoints in gate and is
    // interrupted with a seed still pending — strictly different pass counts.
    let mut test = flat_test(6);
    test.build_roads(&[
        vec3(50.0, 50.0, 0.0),
        vec3(450.0, 50.0, 0.0),
        vec3(850.0, 50.0, 0.0),
        vec3(1250.0, 50.0, 0.0),
        vec3(1650.0, 50.0, 0.0),
        vec3(2050.0, 50.0, 0.0),
        vec3(2450.0, 50.0, 0.0),
    ]);
    fn road_near_x(map: &crate::map::Map, x: f32) -> crate::map::RoadID {
        map.roads()
            .values()
            .find(|r| {
                r.points()
                    .project_2d(Vec2::new(x, 50.0))
                    .xy()
                    .distance2(Vec2::new(x, 50.0))
                    < 1.0
            })
            .expect("chain road at x")
            .id
    }
    let (road_west, road_middle) = {
        let map = test.g.map();
        (road_near_x(&map, 250.0), road_near_x(&map, 1050.0))
    };
    let west = place_service_at(
        &mut test,
        "fire-station",
        Vec2::new(100.0, 80.0),
        Vec2::Y,
        road_west,
    );
    let middle = place_service_at(
        &mut test,
        "fire-station",
        Vec2::new(1150.0, 80.0),
        Vec2::Y,
        road_middle,
    );

    set_telemetry_scan_budget(Some(1));
    let mut tick = 3 * TICKS_PER_MINUTE + REFRESH_INTERVAL;
    let mut entry = fire_pass_at(&mut test, tick);
    assert!(
        entry.partial(),
        "a one-visit budget leaves the mid-chain provider partial"
    );
    assert!(
        matches!(entry.scan.get(&west), Some(ScanState::Complete { .. })),
        "the end-anchored west provider finishes within its one visit"
    );
    assert!(
        matches!(entry.scan.get(&middle), Some(ScanState::Partial { .. })),
        "the mid-chain provider is interrupted"
    );

    // Step passes until both providers converge; record each completion pass
    // and check the faster provider never regresses while the slower resumes.
    let mut done: BTreeMap<BuildingID, u32> = BTreeMap::new();
    let mut passes = 1;
    let mut west_complete_epoch = None;
    // West finished inside the first pass; record its completion there.
    if let Some(ScanState::Complete { epoch }) = entry.scan.get(&west) {
        done.insert(west, passes);
        west_complete_epoch = Some(*epoch);
    }
    while entry.partial() {
        assert!(
            (passes as usize) < 2 + 2 * test.g.map().roads().len(),
            "the resumed passes must converge"
        );
        tick += REFRESH_INTERVAL;
        *test.g.write::<GameTime>() = GameTime::new(Tick(tick));
        coverage_update(&mut test.g);
        passes += 1;
        entry = test
            .g
            .read::<CoverageGrid>()
            .kind_telemetry(ServiceKind::Fire)
            .expect("fire telemetry")
            .clone();
        for provider in [west, middle] {
            if !done.contains_key(&provider)
                && matches!(entry.scan.get(&provider), Some(ScanState::Complete { .. }))
            {
                done.insert(provider, passes);
            }
        }
        if let Some(ScanState::Complete { epoch }) = entry.scan.get(&west) {
            match west_complete_epoch {
                None => west_complete_epoch = Some(*epoch),
                Some(done_epoch) => {
                    assert_eq!(
                        done_epoch, *epoch,
                        "a Complete provider is untouched once it finished"
                    );
                }
            }
        }
    }

    let west_pass = done[&west];
    let middle_pass = done[&middle];
    assert!(
        west_pass < middle_pass,
        "the gate-limited providers finish in strictly different passes ({west_pass} vs {middle_pass})"
    );
    assert_eq!(
        middle_pass, passes,
        "the slower provider defines the convergence pass"
    );
    assert!(west_complete_epoch.is_some(), "the west provider completed");

    // A fully Complete cache is not re-measured: one more scheduled pass
    // keeps the distance counter frozen.
    let distance_passes = entry.distance_passes;
    tick += REFRESH_INTERVAL;
    *test.g.write::<GameTime>() = GameTime::new(Tick(tick));
    coverage_update(&mut test.g);
    let settled = test
        .g
        .read::<CoverageGrid>()
        .kind_telemetry(ServiceKind::Fire)
        .expect("fire telemetry")
        .clone();
    assert_eq!(
        settled.distance_passes, distance_passes,
        "a fully Complete cache is not re-measured"
    );
    assert!(!settled.partial());
    set_telemetry_scan_budget(None);
}

/// §4 design table (Lesce-like, fixed demand): 0.9 calls/h over B=45 min with
/// U=2 crew-complete trucks and full quality publishes ρ=338, E=747 from one
/// station; two comparable-speed stations relieve identically to ρ=169,
/// E=855 whether their catchments fully overlap (splitting one site) or are
/// disjoint (one site each) — relief is positive and layout-invariant.
#[test]
fn s0_split_demand_relief_is_layout_invariant() {
    use crate::map_dynamic::coverage_telemetry::{
        split_demand, ProviderCapacity, B_FIRE_MIN, T_FULL_S, V_EFF_DM_PER_S,
    };
    let capacity = || ProviderCapacity {
        crews_complete: 2,
        road_connected: true,
        powered: true,
        proxy: false,
    };
    let (a, b, site_one, site_two) = (bid(1), bid(2), bid(10), bid(11));
    // Inside the full-quality band: t_s == T_FULL at V_EFF → q = 1000.
    let fast_dm = T_FULL_S * V_EFF_DM_PER_S;
    // 0.9 calls/h in micro-calls (the design-table demand).
    let lambda = 900_000u64;

    let single = split_demand(
        &[(site_one, lambda, vec![(a, fast_dm)])],
        &BTreeMap::from([(a, capacity())]),
        B_FIRE_MIN,
    );
    assert_eq!(single.providers[&a].rho_pm, 338, "one station: ρ = 338");
    assert_eq!(single.providers[&a].e_permille, 747, "one station: E = 747");

    let overlap = split_demand(
        &[(site_one, lambda, vec![(a, fast_dm), (b, fast_dm)])],
        &BTreeMap::from([(a, capacity()), (b, capacity())]),
        B_FIRE_MIN,
    );
    let disjoint = split_demand(
        &[
            // Fixed total demand: the 0.9 calls/h split over the two sites.
            (site_one, lambda / 2, vec![(a, fast_dm)]),
            (site_two, lambda / 2, vec![(b, fast_dm)]),
        ],
        &BTreeMap::from([(a, capacity()), (b, capacity())]),
        B_FIRE_MIN,
    );
    for (label, plan) in [("overlap", &overlap), ("disjoint", &disjoint)] {
        assert_eq!(plan.providers[&a].rho_pm, 169, "{label}: ρ = 169");
        assert_eq!(plan.providers[&b].rho_pm, 169, "{label}: ρ = 169");
        assert_eq!(plan.providers[&a].e_permille, 855, "{label}: E = 855");
        assert_eq!(plan.providers[&b].e_permille, 855, "{label}: E = 855");
    }
    assert!(
        overlap.providers[&a].e_permille > single.providers[&a].e_permille,
        "two stations relieve a single station"
    );
    assert_eq!(
        overlap.providers[&a].e_permille, disjoint.providers[&a].e_permille,
        "relief is layout-invariant: overlapping and disjoint catchments publish the same E"
    );
}

/// §8/identity fix round: force a telemetry scan-budget exhaustion and compare
/// the OBSERVED publication ticks of an uninterrupted run and a reloaded run
/// under identical exhaustion — ticks advance only by the natural refresh
/// cadence (no manually chosen reload tick, no budget swap), the reload must
/// shift no refresh arithmetic, and the resumed cache equals the cache the
/// uninterrupted run converged on.
#[test]
fn s0_forced_exhaustion_reloads_on_identical_publication_ticks() {
    use crate::map_dynamic::set_telemetry_scan_budget;
    use common::saveload::{SlotId, SnapshotRevision};

    fn step(
        sim: &mut Simulation,
        schedule: &mut crate::utils::scheduler::SeqSchedule,
        publications: &mut Vec<u64>,
    ) -> Option<bool> {
        let passes = |sim: &Simulation| {
            sim.read::<CoverageGrid>()
                .kind_telemetry(ServiceKind::Fire)
                .map_or(0, |entry| entry.capacity_passes)
        };
        let before = passes(sim);
        sim.tick(schedule, []);
        if passes(sim) == before {
            return None;
        }
        publications.push(sim.get_tick());
        Some(
            sim.read::<CoverageGrid>()
                .kind_telemetry(ServiceKind::Fire)
                .unwrap()
                .partial(),
        )
    }

    // Keep the map fixed and let the stock scheduler choose every publication.
    set_telemetry_scan_budget(Some(1));
    let (mut control, station, house) = two_road_city();
    let mut schedule = Simulation::schedule();
    schedule.retain_systems(|name| name == "coverage_update");
    let mut control_ticks = Vec::new();
    let first = (0..=REFRESH_INTERVAL)
        .find_map(|_| step(&mut control.g, &mut schedule, &mut control_ticks));
    assert_eq!(first, Some(true));

    let root = TempDir(std::env::temp_dir().join(format!("egr-s0-exhaust-{}", std::process::id())));
    std::fs::create_dir_all(&root.0).unwrap();
    let slot = SlotId::new("s0-exhaust").unwrap();
    control
        .g
        .save_to_slot(&root.0, &slot, SnapshotRevision::new(1))
        .unwrap();
    let mut reloaded = Simulation::load_from_slot(&root.0, &slot).unwrap();
    assert!(reloaded
        .read::<CoverageGrid>()
        .kind_telemetry(ServiceKind::Fire)
        .is_none());
    assert_eq!(control.g.hashes(), reloaded.hashes());

    let mut resumed_schedule = Simulation::schedule();
    resumed_schedule.retain_systems(|name| name == "coverage_update");
    let mut reloaded_ticks = control_ticks.clone();
    let mut completed = None;
    let mut cold_completed = None;
    // At most two seeds and one pop per directed edge, plus a settled pass.
    let limit = (2 * control.g.map().roads().len() as u64 + 3) * REFRESH_INTERVAL;
    for _ in 0..limit {
        if step(&mut control.g, &mut schedule, &mut control_ticks) == Some(false) {
            completed.get_or_insert(control_ticks.len());
        }
        if step(&mut reloaded, &mut resumed_schedule, &mut reloaded_ticks) == Some(false) {
            cold_completed = Some(reloaded_ticks.len());
            break;
        }
    }
    set_telemetry_scan_budget(None);
    assert_eq!(control_ticks, reloaded_ticks);
    assert_eq!(
        cold_completed,
        Some(completed.expect("control converged") + 1),
        "reloading discards exactly one partial pass"
    );
    let control_grid = control.g.read::<CoverageGrid>();
    let cold_grid = reloaded.read::<CoverageGrid>();
    let full = control_grid.kind_telemetry(ServiceKind::Fire).unwrap();
    let after = cold_grid.kind_telemetry(ServiceKind::Fire).unwrap();
    assert!(full.response.contains_key(&(station, house)));
    assert_eq!(after.response, full.response);
    assert_eq!(after.plan.providers.len(), full.plan.providers.len());
    assert_matching_demand(&full.plan, &after.plan, station, house);
    assert_eq!(control.g.hashes(), reloaded.hashes());
}

/// §8/identity: the risk-sampling cursor (budget state) survives save/reload,
/// so publication sampling continues identically after a reload.
#[test]
fn s0_budget_cursor_survives_reload_for_identical_publications() {
    use crate::souls::events::ServiceIncidents;
    use common::saveload::{SlotId, SnapshotRevision};

    let mut test = TestCtx::new_fast();
    // Two crossing supply roads regenerate lots along their frontage (the p12
    // fixture pattern); houses on the nearest lots give risk minutes many sites.
    test.build_roads(&[geom::vec3(60.0, 200.0, 0.0), geom::vec3(420.0, 200.0, 0.0)]);
    test.build_roads(&[geom::vec3(240.0, 100.0, 0.0), geom::vec3(240.0, 300.0, 0.0)]);
    let sites = build_houses_toward(&mut test, vec2(240.0, 200.0), 40);
    assert!(
        sites.len() >= 8,
        "the fixture roads must offer burnable sites"
    );
    let mut schedule = Simulation::schedule();
    // Sample the first risk minutes (default cursor starts at minute 60).
    let target = 70 * prototypes::TICKS_PER_MINUTE;
    while test.g.get_tick() < target {
        test.g.tick(&mut schedule, []);
    }
    let sampled = test.g.read::<ServiceIncidents>().counters.site_hours;
    assert!(sampled > 0, "risk sampling must have run");
    let minute = test.g.read::<ServiceIncidents>().next_risk_minute;

    let root = TempDir(std::env::temp_dir().join(format!("egr-s0-cursor-{}", std::process::id())));
    std::fs::create_dir_all(&root.0).unwrap();
    let slot = SlotId::new("s0-cursor").unwrap();
    test.g
        .save_to_slot(&root.0, &slot, SnapshotRevision::new(1))
        .unwrap();
    let mut loaded = Simulation::load_from_slot(&root.0, &slot).unwrap();
    assert_eq!(loaded.read::<ServiceIncidents>().next_risk_minute, minute);
    assert_eq!(
        loaded.read::<ServiceIncidents>().counters.site_hours,
        sampled,
        "the sampling cursor must survive reload"
    );

    // Continue both runs; sampling must advance identically.
    let horizon = target + 10 * prototypes::TICKS_PER_MINUTE;
    while test.g.get_tick() < horizon {
        test.g.tick(&mut schedule, []);
    }
    while loaded.get_tick() < horizon {
        loaded.tick(&mut schedule, []);
    }
    assert_eq!(
        loaded.read::<ServiceIncidents>().counters.site_hours,
        test.g.read::<ServiceIncidents>().counters.site_hours
    );
    assert_eq!(
        loaded.read::<ServiceIncidents>().next_risk_minute,
        test.g.read::<ServiceIncidents>().next_risk_minute
    );
}

/// S0 item 3 — measurement harness (design §9): dense ring city, controlled
/// fixture fires, hourly counters and station busy time. Gated `#[ignore]`;
/// run locally/CI with `cargo test -p simulation --lib s0_measurement -- --ignored`.
/// Prints arrival counters, busy crews and predicted response seconds so
/// V_EFF can be fitted against measured arrivals.
#[test]
#[ignore = "measurement harness; not a gate"]
fn s0_measurement_harness_dense_city() {
    use crate::map_dynamic::coverage_update;
    use crate::services::fire::service_station;
    use crate::souls::events::offer_fixture_fire;
    use prototypes::{Tick, TICKS_PER_HOUR, TICKS_PER_MINUTE};

    let (mut test, station, _site, _crew) = staffed_fire_at_alarm();
    // Dense ring of burnable houses around the station area.
    let center = {
        let map = test.g.map();
        let building = map.buildings().values().find(|b| b.id == station).unwrap();
        building.door_pos.xy()
    };
    let (cx, cy) = (center.x as f64, center.y as f64);
    let _ = (cx, cy);
    // Regenerate lots along two crossing supply roads through the station so
    // the dense ring has burnable sites regardless of procedural placement.
    let clamp = |v: f32| v.clamp(24.0, 488.0);
    test.build_roads(&[
        geom::vec3(clamp(center.x - 180.0), clamp(center.y), 0.0),
        geom::vec3(clamp(center.x + 180.0), clamp(center.y), 0.0),
    ]);
    test.build_roads(&[
        geom::vec3(clamp(center.x), clamp(center.y - 120.0), 0.0),
        geom::vec3(clamp(center.x), clamp(center.y + 120.0), 0.0),
    ]);
    let sites = build_houses_toward(&mut test, center, 160);
    assert!(sites.len() >= 16, "the fixture map must offer enough lots");
    let mut schedule = Simulation::schedule();
    // Advance (never rewind) to the next Fire refresh slot so telemetry picks
    // up the new houses and the risk-sampling cursor stays coherent. Fire is
    // refreshed where `tick % REFRESH_INTERVAL == 3 * TICKS_PER_MINUTE`.
    let now = test.g.get_tick();
    let mut target = now - now % REFRESH_INTERVAL + 3 * TICKS_PER_MINUTE;
    if target <= now {
        target += REFRESH_INTERVAL;
    }
    while test.g.get_tick() < target {
        test.g.tick(&mut schedule, []);
    }
    coverage_update(&mut test.g);
    let mut previous = test
        .g
        .read::<crate::souls::events::ServiceIncidents>()
        .counters;
    let mut busy_samples = Vec::new();
    let mut offered_total = 0u64;
    for hour in 0..6u32 {
        // Controlled incidents: offer a spread of fixture fires each hour.
        let mut offered = 0u64;
        for (index, site) in sites.iter().enumerate() {
            if index % 20 == hour as usize % 20 && offer_fixture_fire(&test.g, *site) {
                offered += 1;
            }
        }
        offered_total += offered;
        let target = Tick(test.g.get_tick() + TICKS_PER_HOUR);
        while test.g.get_tick() < target.0 {
            test.g.tick(&mut schedule, []);
        }
        let counters = test
            .g
            .read::<crate::souls::events::ServiceIncidents>()
            .counters;
        let view = service_station(&test.g, station);
        let (crews_out, open_calls) = view
            .as_ref()
            .map(|view| (view.crews_out, view.open_calls))
            .unwrap_or((0, 0));
        busy_samples.push((hour, crews_out, open_calls));
        println!(
            "hour {hour}: offered={offered} admitted={} deferred={} expired={} overflow={} \
             crews_out={crews_out} open_calls={open_calls}",
            counters.admitted - previous.admitted,
            counters.deferred - previous.deferred,
            counters.expired - previous.expired,
            counters.overflow - previous.overflow,
        );
        previous = counters;
    }
    let final_counters = test
        .g
        .read::<crate::souls::events::ServiceIncidents>()
        .counters;
    let grid = test.g.read::<CoverageGrid>();
    let telemetry = grid
        .kind_telemetry(ServiceKind::Fire)
        .expect("fire telemetry");
    // Predicted response seconds for the sampled cache, for the V_EFF fit.
    let mut predicted: Vec<u32> = telemetry
        .response
        .values()
        .map(|dm| response_seconds(*dm))
        .collect();
    predicted.sort_unstable();
    let missed = final_counters.deferred + final_counters.expired;
    println!(
        "summary: site_hours={} admitted={} missed(deferred+expired)={} overflow={} \
         predicted_response_s(p10/p50/p90)=({}/{}/{}) max_dm={}",
        final_counters.site_hours,
        final_counters.admitted,
        missed,
        final_counters.overflow,
        predicted
            .iter()
            .nth(predicted.len() / 10)
            .copied()
            .unwrap_or(0),
        predicted
            .iter()
            .nth(predicted.len() / 2)
            .copied()
            .unwrap_or(0),
        predicted
            .iter()
            .nth(predicted.len() * 9 / 10)
            .copied()
            .unwrap_or(0),
        telemetry.response.values().copied().max().unwrap_or(0),
    );
    assert!(final_counters.site_hours > 0, "risk sampling must run");
    assert!(offered_total > 0, "controlled incidents must be offered");
    let _ = TICKS_PER_MINUTE;
}

// ---------------------------------------------------------------------------
// Round-3 item 2: the geometry scan set is independent of availability, and
// cached distances belong to the map-geometry epoch they were measured on.
// ---------------------------------------------------------------------------

use crate::map::{IntersectionID, RoadID};

/// Triangle fixture: A (85,115)-(390,115) is the geometric shortcut; B1
/// (85,115)-(230,300) and B2 (230,300)-(390,115) form the longer detour. The
/// fire station sits on B1 near i1 and the target house on B2 near i2, so the
/// shortest route uses A; the coal power plant on B1 controls the station's
/// power net. Returns (ctx, A, B1, B2, station, house, power).
/// A clean flat map for fixtures that need room beyond the default 512-unit
/// context (p9's replacement pattern) with no pre-existing features to
/// collide with the fixture layout.
fn flat_test(chunks: u16) -> TestCtx {
    let mut test = TestCtx::new_fast();
    test.g = Simulation::new_authored_flat(chunks, 0).unwrap();
    test
}

/// Place a service building at an exact centre (p9's explicit-placement
/// pattern), door facing the supply road, clear of the road frontage.
fn place_service_at(
    test: &mut TestCtx,
    name: &str,
    center: geom::Vec2,
    facing: geom::Vec2,
    road: crate::map::RoadID,
) -> crate::map::BuildingID {
    use crate::map::BuildingKind;
    use geom::OBB;
    use prototypes::{BuildingGen, GoodsCompanyID};
    let id = test
        .g
        .map_mut()
        .build_special_building(
            &OBB::new(center, facing, 20.0, 20.0),
            BuildingKind::GoodsCompany(GoodsCompanyID::new(name)),
            BuildingGen::NoWalkway {
                door_pos: vec2(0.0, -9.0),
            },
            None,
            Some(road),
        )
        .unwrap_or_else(|| panic!("could not place {name}"));
    crate::souls::goods_company::company_soul(&mut test.g, id, GoodsCompanyID::new(name))
        .unwrap_or_else(|| panic!("could not seed {name}"));
    id
}

fn triangle_city() -> (
    TestCtx,
    RoadID,
    RoadID,
    RoadID,
    BuildingID,
    BuildingID,
    BuildingID,
) {
    use geom::{vec3, Vec2};
    let mut test = flat_test(2);
    test.build_roads(&[vec3(85.0, 115.0, 0.0), vec3(390.0, 115.0, 0.0)]);
    test.build_roads(&[
        vec3(85.0, 115.0, 0.0),
        vec3(230.0, 300.0, 0.0),
        vec3(390.0, 115.0, 0.0),
    ]);
    let intersection_near = |p: Vec2| -> IntersectionID {
        test.g
            .map()
            .intersections()
            .values()
            .min_by(|a, b| a.pos.xy().distance2(p).total_cmp(&b.pos.xy().distance2(p)))
            .expect("fixture intersection")
            .id
    };
    let road_between = |a: IntersectionID, b: IntersectionID| -> RoadID {
        test.g
            .map()
            .roads()
            .values()
            .find(|r| (r.src == a && r.dst == b) || (r.src == b && r.dst == a))
            .expect("fixture road")
            .id
    };
    let i1 = intersection_near(vec2(85.0, 115.0));
    let i2 = intersection_near(vec2(390.0, 115.0));
    let i3 = intersection_near(vec2(230.0, 300.0));
    let road_a = road_between(i1, i2);
    let road_b1 = road_between(i1, i3);
    let road_b2 = road_between(i3, i2);
    // Station near B1's start (so removing A forces a genuinely longer
    // B1→B2 detour) and power at 0.8 of B1, both 30 m off the road, door
    // facing it — clear of every lot strip (p9 explicit placement).
    let b1_dir = vec2(145.0, 185.0).normalize();
    let b1_left = vec2(-b1_dir.y, b1_dir.x);
    let station = place_service_at(
        &mut test,
        "fire-station",
        vec2(85.0, 115.0) + b1_dir * 30.0 + b1_left * 30.0,
        b1_left,
        road_b1,
    );
    let power = place_service_at(
        &mut test,
        "coal-power-plant",
        vec2(85.0, 115.0) + b1_dir * 188.0 + b1_left * 30.0,
        b1_left,
        road_b1,
    );
    // The house takes the B2 lot nearest (374,134): reachable only through
    // the route graph once A is gone, never via the direct same-road path.
    let lot = test
        .g
        .map()
        .lots()
        .values()
        .filter(|lot| lot.parent == road_b2)
        .min_by(|a, b| {
            a.shape
                .center()
                .distance2(vec2(374.0, 134.0))
                .total_cmp(&b.shape.center().distance2(vec2(374.0, 134.0)))
        })
        .expect("B2 lots exist")
        .id;
    let house = test.g.map_mut().build_house(lot).expect("house on B2 lot");
    test.g
        .write::<crate::map_dynamic::BuildingInfos>()
        .insert(house);
    crate::souls::residence::on_house_built(&test.g, house);
    (test, road_a, road_b1, road_b2, station, house, power)
}

/// Synthetic workers (mirrors the p2a fixture): synthetic IDs let the test
/// control staffing without immigration or job matching.
fn synthetic_people(first: u32, count: u32) -> impl Iterator<Item = crate::world::HumanID> {
    (first..first + count).map(|id| KeyData::from_ffi((1_u64 << 32) | u64::from(id)).into())
}

fn staff_building(test: &mut TestCtx, building: BuildingID, count: u32) {
    let owner = test
        .g
        .read::<crate::map_dynamic::BuildingInfos>()
        .owner(building);
    let Some(crate::SoulID::GoodsCompany(company)) = owner else {
        panic!("expected a company on {building:?}");
    };
    test.g.world.companies[company].workers.0 = synthetic_people(1, count).collect();
}

fn refresh_power(test: &mut TestCtx) {
    let (world, resources) = test.g.world_res();
    crate::map_dynamic::electricity_flow_system(world, resources);
}

/// Run one coverage_update at an exact tick and return the Fire telemetry.
fn fire_pass_at(
    test: &mut TestCtx,
    tick: u64,
) -> crate::map_dynamic::coverage_telemetry::KindTelemetry {
    use prototypes::{GameTime, Tick};
    *test.g.write::<GameTime>() = GameTime::new(Tick(tick));
    crate::map_dynamic::coverage_update(&mut test.g);
    test.g
        .read::<CoverageGrid>()
        .kind_telemetry(ServiceKind::Fire)
        .expect("fire telemetry after pass")
        .clone()
}

/// (a) A station blacked out during the first scan still measures distances;
/// recovery reuses the cached distances without an extra invalidation.
#[test]
fn s0_blackout_during_first_scan_keeps_distances_after_recovery() {
    let (mut test, _a, _b1, _b2, station, house, power) = triangle_city();
    staff_building(&mut test, power, 1);
    refresh_power(&mut test);
    let net = test
        .g
        .map()
        .electricity
        .net_id(station)
        .expect("station on a net");
    assert!(!test
        .g
        .read::<crate::map_dynamic::ElectricityFlow>()
        .blackout(net));

    staff_building(&mut test, power, 0);
    refresh_power(&mut test);
    assert!(test
        .g
        .read::<crate::map_dynamic::ElectricityFlow>()
        .blackout(net));

    let before = fire_pass_at(&mut test, REFRESH_SLOT + REFRESH_SLOT / 2);
    let distance = *before
        .response
        .get(&(station, house))
        .expect("blacked-out station still measures distances");

    staff_building(&mut test, power, 1);
    refresh_power(&mut test);
    assert!(!test
        .g
        .read::<crate::map_dynamic::ElectricityFlow>()
        .blackout(net));

    let after = fire_pass_at(
        &mut test,
        REFRESH_INTERVAL + REFRESH_SLOT + REFRESH_SLOT / 2,
    );
    assert_eq!(
        after.distance_passes, before.distance_passes,
        "recovery must not invalidate cached distances"
    );
    assert_eq!(after.response.get(&(station, house)), Some(&distance));
}

/// (b) Removing the shortcut road increases distances: the old shortcut must
/// not survive the geometry change via a min-merge.
#[test]
fn s0_removing_the_shortcut_road_increases_distances() {
    let (mut test, road_a, _b1, _b2, station, house, _power) = triangle_city();
    let before = fire_pass_at(&mut test, REFRESH_SLOT + REFRESH_SLOT / 2);
    let shortcut = *before
        .response
        .get(&(station, house))
        .expect("shortcut route measured");
    test.g
        .map_mut()
        .remove_road(road_a)
        .expect("road A carries no buildings");
    let after = fire_pass_at(
        &mut test,
        REFRESH_INTERVAL + REFRESH_SLOT + REFRESH_SLOT / 2,
    );
    let detour = *after
        .response
        .get(&(station, house))
        .expect("detour route measured");
    assert!(
        detour > shortcut,
        "removing the shortcut must increase the distance ({detour} vs {shortcut})"
    );
}

/// (c) A site that becomes unreachable loses its cached coverage.
#[test]
fn s0_unreachable_site_loses_its_cached_distance() {
    let (mut test, _a, _b1, road_b2, station, house, _power) = triangle_city();
    let before = fire_pass_at(&mut test, REFRESH_SLOT + REFRESH_SLOT / 2);
    assert!(before.response.contains_key(&(station, house)));
    test.g
        .map_mut()
        .remove_road(road_b2)
        .expect("house road removal");
    let after = fire_pass_at(
        &mut test,
        REFRESH_INTERVAL + REFRESH_SLOT + REFRESH_SLOT / 2,
    );
    assert!(
        !after.response.contains_key(&(station, house)),
        "a site without a road is unreachable"
    );
}

fn stations_on_one_road(length: f32) -> (TestCtx, BuildingID, BuildingID) {
    use geom::{vec3, Vec2};
    let mut test = flat_test(3);
    test.build_roads(&[vec3(50., 50., 0.), vec3(50. + length, 50., 0.)]);
    let road = test.g.map().roads().keys().next().unwrap();
    let middle = place_service_at(
        &mut test,
        "fire-station",
        vec2(50. + length / 2., 80.),
        Vec2::Y,
        road,
    );
    let west = place_service_at(&mut test, "fire-station", vec2(120., 80.), Vec2::Y, road);
    (test, middle, west)
}

#[test]
fn s0_providers_complete_on_pass_two_and_three_without_restarts() {
    use crate::map_dynamic::{coverage_telemetry::ScanState, set_telemetry_scan_budget};
    // Both endpoints are in range. Only the west station can also enqueue
    // the opposite endpoint from the near end inside the 1500 m limit.
    let (mut test, middle, west) = stations_on_one_road(1200.);
    set_telemetry_scan_budget(Some(1));
    for pass in 1..=4 {
        let entry = fire_pass_at(
            &mut test,
            REFRESH_SLOT * 3 / 2 + (pass - 1) * REFRESH_INTERVAL,
        );
        for (station, finish) in [(middle, 2), (west, 3)] {
            assert_eq!(
                matches!(entry.scan[&station], ScanState::Complete { .. }),
                pass >= finish,
                "station {station:?} on pass {pass}"
            );
        }
        assert_eq!(u64::from(entry.distance_passes), pass.min(3));
    }
    set_telemetry_scan_budget(None);
}

#[test]
fn s0_default_work_is_shared_across_stations_and_grows_with_the_road_network() {
    let (mut test, _, _) = stations_on_one_road(350.);
    // Four possible heap pops per search (two seeds and two road directions).
    // Two providers share a single traversal's work on this map.
    let small = first_fire_pass(&mut test);
    assert!(small.partial());
    assert!(!fire_pass_at(&mut test, REFRESH_SLOT * 3 / 2 + REFRESH_INTERVAL).partial());
    // More roads raise the allowance even when outside these two catchments.
    for y in [700., 900.] {
        test.build_roads(&[geom::vec3(50., y, 0.), geom::vec3(400., y, 0.)]);
    }
    let larger = fire_pass_at(&mut test, REFRESH_SLOT * 3 / 2 + 2 * REFRESH_INTERVAL);
    assert!(larger.distance_passes > small.distance_passes);
    assert!(!larger.partial());
}

#[test]
fn s0_house_built_on_an_existing_road_invalidates_complete_and_partial_scans() {
    use crate::map_dynamic::set_telemetry_scan_budget;
    for budget in [None, Some(1)] {
        let (mut test, station, _, _) = staffed_fire_at_alarm();
        set_telemetry_scan_budget(budget);
        let before = first_fire_pass(&mut test);
        assert_eq!(before.partial(), budget.is_some());
        let road = test.g.map().get(station).unwrap().connected_road.unwrap();
        let lots: Vec<_> = test
            .g
            .map()
            .lots()
            .values()
            .filter(|lot| lot.parent == road)
            .map(|lot| lot.id)
            .collect();
        let house = lots
            .into_iter()
            .find_map(|lot| test.g.map_mut().build_house(lot))
            .expect("free frontage on the station road");
        test.g
            .write::<crate::map_dynamic::BuildingInfos>()
            .insert(house);
        crate::souls::residence::on_house_built(&test.g, house);
        assert_eq!(
            test.g.map().directed_route_revision(),
            before.epoch.unwrap().topology
        );
        let after = fire_pass_at(&mut test, REFRESH_INTERVAL + REFRESH_SLOT * 3 / 2);
        assert!(
            after.response.contains_key(&(station, house)),
            "new same-road house"
        );
        assert!(after.distance_passes > before.distance_passes);
        if let super::ScanState::Partial { epoch, .. } = &before.scan[&station] {
            let super::ScanState::Partial { epoch: next, .. } = &after.scan[&station] else {
                panic!("edited geometry restarts the partial pass");
            };
            assert_ne!(epoch, next);
        }
        set_telemetry_scan_budget(None);
    }
}

#[test]
fn s0_station_geometry_exists_before_staffing_or_company_creation() {
    let (mut test, station) = crate::tests::p9_fire::fire_station_on_parking_loop();
    let road = test.g.map().get(station).unwrap().connected_road.unwrap();
    let lot = fixture_lot(&test, road, vec2(160., 95.));
    let house = fixture_house(&mut test, lot);
    let entry = first_fire_pass(&mut test);
    assert!(entry.response.contains_key(&(station, house)));
    assert!(entry.plan.providers.is_empty());
}

#[test]
fn s0_clinics_refresh_capacity_without_fire_distance_scans() {
    use prototypes::{GameTime, Tick};
    let (mut test, ..) = two_clinic_city();
    for pass in 0..2 {
        *test.g.write::<GameTime>() =
            GameTime::new(Tick(pass * REFRESH_INTERVAL + REFRESH_SLOT / 2));
        crate::map_dynamic::coverage_update(&mut test.g);
    }
    let grid = test.g.read::<CoverageGrid>();
    let entry = grid.kind_telemetry(ServiceKind::Health).unwrap();
    assert_eq!(entry.capacity_passes, 2);
    assert_eq!(entry.distance_passes, 0);
    assert!(entry.scan.is_empty());
}

#[test]
fn s0_summary_omits_rates_for_clinics_and_police() {
    let mut test = flat_test(1);
    test.build_roads(&[geom::vec3(85., 115., 0.), geom::vec3(390., 115., 0.)]);
    let road = test.g.map().roads().keys().next().unwrap();
    for (slot, kind, name, x) in [
        (0, ServiceKind::Health, "clinic", 150.),
        (2, ServiceKind::Police, "police-station", 300.),
    ] {
        let site = place_service_at(&mut test, name, vec2(x, 145.), geom::Vec2::Y, road);
        staff_building(&mut test, site, 4);
        *test.g.write::<prototypes::GameTime>() =
            prototypes::GameTime::new(prototypes::Tick(slot * REFRESH_SLOT + REFRESH_SLOT / 2));
        crate::map_dynamic::coverage_update(&mut test.g);
        let summary = test
            .g
            .read::<CoverageGrid>()
            .telemetry_summary(kind)
            .unwrap();
        assert_eq!(summary.providers, 1);
        assert_eq!(summary.proxy, kind == ServiceKind::Police);
        assert_eq!(summary.calls_per_hour, None);
        assert!(!summary.calculating);
    }
}

#[test]
fn s0_summary_omits_unsupported_crew_metrics() {
    let mut test = TestCtx::new_fast();
    for (slot, kind) in [
        (3, ServiceKind::School),
        (4, ServiceKind::Garbage),
        (5, ServiceKind::Park),
    ] {
        *test.g.write::<prototypes::GameTime>() =
            prototypes::GameTime::new(prototypes::Tick(slot * REFRESH_SLOT + REFRESH_SLOT / 2));
        crate::map_dynamic::coverage_update(&mut test.g);
        let grid = test.g.read::<CoverageGrid>();
        assert!(grid.kind_telemetry(kind).is_some());
        assert!(grid.telemetry_summary(kind).is_none());
    }
}

#[test]
fn s0_summary_omits_rates_for_an_empty_fire_plan() {
    let (mut test, _) = crate::tests::p9_fire::fire_station_on_parking_loop();
    let entry = first_fire_pass(&mut test);
    assert!(!entry.partial() && entry.plan.providers.is_empty());
    let summary = test
        .g
        .read::<CoverageGrid>()
        .telemetry_summary(ServiceKind::Fire)
        .unwrap();
    assert_eq!(summary.calls_per_hour, None);
    assert!(!summary.calculating);
}

const NIGHT_FIRE_PASS: u64 = 16 * prototypes::TICKS_PER_HOUR + REFRESH_SLOT * 3 / 2;

#[test]
fn s0_summary_waits_for_the_fire_scan() {
    use crate::map_dynamic::set_telemetry_scan_budget;
    let (mut test, station, _) = two_road_city();
    set_telemetry_scan_budget(Some(1));
    let entry = fire_pass_at(&mut test, NIGHT_FIRE_PASS);
    set_telemetry_scan_budget(None);
    assert!(entry.partial());
    assert!(entry.plan.providers.contains_key(&station));
    let summary = test
        .g
        .read::<CoverageGrid>()
        .telemetry_summary(ServiceKind::Fire)
        .unwrap();
    assert_eq!(summary.calls_per_hour, None);
    assert!(summary.calculating);
}

#[test]
fn s0_summary_reports_completed_zero_and_positive_demand() {
    let (mut test, station, _) = two_road_city();
    for (pass, expected) in [(0, 0), (1, 1)] {
        if pass == 1 {
            build_houses_toward(&mut test, vec2(170., 100.), 14);
        }
        let entry = fire_pass_at(&mut test, NIGHT_FIRE_PASS + pass * REFRESH_INTERVAL);
        assert!(!entry.partial());
        assert!(entry.plan.providers.contains_key(&station));
        let summary = test
            .g
            .read::<CoverageGrid>()
            .telemetry_summary(ServiceKind::Fire)
            .unwrap();
        assert_eq!(summary.calls_per_hour, Some(expected));
        assert!(!summary.calculating);
    }
}
