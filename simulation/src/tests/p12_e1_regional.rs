//! P12-E1 currency of the regional utility publication: edits apply per address,
//! never restart a build, and never withdraw an active alert.

use crate::info_views::fields::{regional_address_changed, RegionalMode, UtilityTarget};
use crate::info_views::{Work, WorkKind, WorkMeter};
use crate::map::{BuildingID, RoadID, WaterEdit, WaterStroke};
use crate::map_dynamic::{
    electricity_flow_system, utility_flow_update, BuildingInfos, SiteUtilityReader,
    UtilityNetworkState,
};
use crate::souls::residence::{Residence, Residences};
use crate::tests::TestCtx;
use geom::{vec2, vec3};
use prototypes::{GameTime, Tick};

/// Houses along one road, in a network without a power plant.
fn network(test: &TestCtx, y: f32, x0: f32, count: usize) -> (RoadID, Vec<BuildingID>) {
    let existing: Vec<_> = test.g.map().roads().keys().collect();
    test.build_roads(&[vec3(x0, y, 0.0), vec3(x0 + 360.0, y, 0.0)]);
    let road = test
        .g
        .map()
        .roads()
        .keys()
        .find(|id| !existing.contains(id))
        .unwrap();
    let lots: Vec<_> = test
        .g
        .map()
        .lots()
        .values()
        .filter(|lot| lot.shape.center().distance(vec2(x0 + 180.0, y)) < 240.0)
        .map(|lot| lot.id)
        .take(count)
        .collect();
    assert_eq!(lots.len(), count, "the fixture road offers {count} lots");
    let homes = lots
        .into_iter()
        .map(|lot| {
            let home = test.g.map_mut().build_house(lot).unwrap();
            test.g.write::<BuildingInfos>().insert(home);
            crate::souls::residence::on_house_built(&test.g, home);
            home
        })
        .collect();
    (road, homes)
}

fn sample_utilities(test: &mut TestCtx) {
    test.g.write::<GameTime>().tick = Tick(3001);
    let (world, resources) = test.g.world_res();
    electricity_flow_system(world, resources);
    utility_flow_update(&mut test.g);
}

fn enable(test: &TestCtx) {
    test.g.set_regional_modes(&[RegionalMode::Utilities]);
    test.g.set_info_observation(true);
}

fn maintain(test: &TestCtx, grant: u32) -> Work {
    let mut meter = WorkMeter::new(Work::uniform(grant));
    test.g
        .maintain_regional_views(test.g.info_view_stamp(), &mut meter);
    meter.work()
}

fn ready(test: &TestCtx) {
    for _ in 0..200 {
        maintain(test, 64);
        if !test.g.utility_alert_summary().unwrap().power.pending {
            return;
        }
    }
    panic!("the publication did not finish");
}

fn hire(test: &TestCtx, home: BuildingID) {
    // The market reports a hire at the employer's address.
    regional_address_changed(&test.g.resources, home);
}

#[test]
fn p12_e1_alert_first_target_survives_a_network_rebuild() {
    let mut test = TestCtx::new_fast();
    let (_, homes) = network(&test, 100.0, 60.0, 6);
    sample_utilities(&mut test);
    enable(&test);
    ready(&test);
    let before = test.g.utility_alert_summary().unwrap();
    assert_eq!(
        before.power.count,
        homes.len() as u64,
        "a blackout covers the homes"
    );
    let first = before.power.first.expect("a blackout names a building");

    // One hire inside the blacked-out network rebuilds its row.
    hire(&test, homes[3]);
    ready(&test);
    let after = test.g.utility_alert_summary().unwrap();
    assert_eq!(after.power.count, before.power.count);
    assert_eq!(
        after.power.first,
        Some(first),
        "the alert keeps its first target"
    );
    assert!(!after.power.pending);
}

#[test]
fn p12_e1_continuous_hiring_still_reaches_ready() {
    let mut test = TestCtx::new_fast();
    let (_, homes) = network(&test, 100.0, 60.0, 16);
    sample_utilities(&mut test);
    enable(&test);
    // A hire lands every tick while the grant is smaller than the network.
    let mut ready_at = None;
    for tick in 0..100 {
        hire(&test, homes[(tick * 7) % homes.len()]);
        maintain(&test, 2);
        if !test.g.utility_alert_summary().unwrap().power.pending {
            ready_at = Some(tick);
            break;
        }
    }
    let ready_at = ready_at.expect("steady hiring never blocks the build");
    assert!(ready_at < 30, "ready after {ready_at} ticks");
    // Once built, each hire is applied within the tick that reports it.
    for tick in 0..20 {
        hire(&test, homes[(tick * 5) % homes.len()]);
        let work = maintain(&test, 2);
        assert!(work.count(WorkKind::Membership) <= 1, "{work:?}");
        assert!(!test.g.utility_alert_summary().unwrap().power.pending);
    }
}

#[test]
fn p12_e1_an_edit_leaves_unrelated_networks_current() {
    let mut test = TestCtx::new_fast();
    let (road_a, homes_a) = network(&test, 100.0, 60.0, 4);
    let (road_b, _) = network(&test, 400.0, 60.0, 4);
    sample_utilities(&mut test);
    enable(&test);
    ready(&test);
    let readout = |road| {
        test.g
            .utility_display_at(UtilityTarget::Road(road))
            .unwrap()
    };
    assert_ne!(readout(road_a).electricity, UtilityNetworkState::Updating);
    assert_ne!(readout(road_b).electricity, UtilityNetworkState::Updating);

    hire(&test, homes_a[1]);
    assert_eq!(readout(road_a).electricity, UtilityNetworkState::Updating);
    assert_ne!(
        readout(road_b).electricity,
        UtilityNetworkState::Updating,
        "an edit in one network must not mark another pending"
    );
    maintain(&test, 2);
    assert_ne!(readout(road_a).electricity, UtilityNetworkState::Updating);
}

#[test]
fn p12_e1_residence_and_owner_edits_apply_per_address() {
    let mut test = TestCtx::new_fast();
    let (road, homes) = network(&test, 100.0, 60.0, 16);
    sample_utilities(&mut test);
    enable(&test);
    ready(&test);
    let legacy = |test: &TestCtx| {
        let map = test.g.map();
        SiteUtilityReader::new(&test.g).network_readout(map.electricity.net_id(road))
    };
    let published = |test: &TestCtx| {
        test.g
            .utility_display_at(UtilityTarget::Road(road))
            .unwrap()
    };

    let home = homes[7];
    let before = test.g.read::<Residences>().by_building[&home];
    test.g.write::<Residences>().insert(
        home,
        Residence {
            capacity: before.capacity + 5,
            ..before
        },
    );
    assert_eq!(published(&test).electricity, UtilityNetworkState::Updating);
    let work = maintain(&test, 64);
    assert!(
        work.count(WorkKind::Membership) == 0 && work.count(WorkKind::Expansion) <= 1,
        "a residence edit rereads only its address: {work:?}"
    );
    let (published, legacy) = (published(&test), legacy(&test));
    assert_eq!(published.electricity, legacy.electricity);
    assert_eq!(published.water, legacy.water);
    assert_eq!(published.sewage, legacy.sewage);
    assert_eq!(published.utility_totals, legacy.utility_totals);
}

#[test]
fn p12_e1_pending_never_clears_active_alerts() {
    let mut test = TestCtx::new_fast();
    let (road, _) = network(&test, 100.0, 60.0, 6);
    sample_utilities(&mut test);
    enable(&test);
    ready(&test);
    let before = test.g.utility_alert_summary().unwrap();
    assert!(before.power.count > 0 && before.power.first.is_some());

    // A topology edit that no command boundary publishes: the whole publication is
    // stale, and the alert is held through every step of the rebuild.
    test.g.map_mut().remove_road(road);
    let held = test.g.utility_alert_summary().unwrap();
    assert!(held.power.pending);
    assert_eq!(held.power.count, before.power.count);
    assert_eq!(held.power.first, before.power.first);
    maintain(&test, 1);
    let partial = test.g.utility_alert_summary().unwrap();
    assert!(partial.power.pending, "the rebuild is not finished");
    assert_eq!(partial.power.count, before.power.count);
    assert_eq!(partial.power.first, before.power.first);
    ready(&test);
    assert!(!test.g.utility_alert_summary().unwrap().power.pending);

    // A wet edit publishes at its boundary: the publication is rebuilt on the new water
    // and the display key moves with it.
    let (road, _) = network(&test, 400.0, 60.0, 4);
    sample_utilities(&mut test);
    ready(&test);
    let key = test.g.regional_utility_revision();
    let wet = test.g.utility_alert_summary().unwrap();
    test.g
        .edit_water(WaterEdit::CarveRiver {
            polyline: WaterStroke::new(&[vec2(40.0, 250.0), vec2(475.0, 250.0)]).unwrap(),
            width_m: 40.0,
            depth_m: 4.0,
            level_dm: Some(-10),
        })
        .unwrap();
    sample_utilities(&mut test);
    ready(&test);
    assert_ne!(test.g.regional_utility_revision(), key);
    let after = test.g.utility_alert_summary().unwrap();
    assert_eq!(after.power.count, wet.power.count);
    assert_eq!(after.power.first, wet.power.first);
    assert_eq!(published_totals(&test, road), legacy_totals(&test, road));
}

fn published_totals(test: &TestCtx, road: RoadID) -> Option<crate::map_dynamic::UtilityTotals> {
    test.g
        .utility_display_at(UtilityTarget::Road(road))
        .unwrap()
        .utility_totals
}

fn legacy_totals(test: &TestCtx, road: RoadID) -> Option<crate::map_dynamic::UtilityTotals> {
    let map = test.g.map();
    SiteUtilityReader::new(&test.g)
        .network_readout(map.electricity.net_id(road))
        .utility_totals
}

#[test]
fn p12_e1_edits_behind_and_ahead_of_the_build_cursor_match_the_legacy_totals() {
    // Two population scales: the cursor sits inside a short and a long membership.
    for count in [2_usize, 12] {
        let mut test = TestCtx::new_fast();
        let (road, homes) = network(&test, 100.0, 60.0, count);
        sample_utilities(&mut test);
        enable(&test);
        for _ in 0..count / 2 + 1 {
            maintain(&test, 1);
        }
        assert!(
            test.g.utility_alert_summary().unwrap().power.pending,
            "the build is only partly done"
        );
        // The first home is behind the cursor, the last is still ahead of it.
        for home in [homes[0], homes[count - 1]] {
            let before = test.g.read::<Residences>().by_building[&home];
            test.g.write::<Residences>().insert(
                home,
                Residence {
                    capacity: before.capacity + 3,
                    ..before
                },
            );
        }
        ready(&test);
        assert_eq!(
            published_totals(&test, road),
            legacy_totals(&test, road),
            "{count} homes"
        );
    }
}

#[test]
fn p12_e1_mixed_address_staffing_and_closure_match_the_legacy_totals() {
    let (mut test, home, company) = crate::map_dynamic::accounting_site(true);
    let road = test.g.map().get(home).unwrap().connected_road.unwrap();
    sample_utilities(&mut test);
    enable(&test);
    ready(&test);
    assert_eq!(published_totals(&test, road), legacy_totals(&test, road));

    // Hiring changes the business share of the one address that is also a home.
    for staff in [3_u32, 6, 12] {
        test.g.world.companies[company].workers.0 = (1..=staff)
            .map(|id| slotmapd::KeyData::from_ffi((1_u64 << 32) | u64::from(id)).into())
            .collect();
        hire(&test, home);
        let work = maintain(&test, 64);
        assert_eq!(work.count(WorkKind::Membership), 0, "{work:?}");
        assert_eq!(
            published_totals(&test, road),
            legacy_totals(&test, road),
            "{staff} workers"
        );
    }

    // Closing the address removes its contribution and its alert.
    test.remove_fixture_building(home);
    ready(&test);
    assert_eq!(test.g.utility_alert_summary().unwrap().power.count, 0);
    assert_eq!(published_totals(&test, road), legacy_totals(&test, road));
}

#[test]
fn p12_e1_fire_losses_are_read_live_retained_and_expire() {
    use crate::souls::events::{events_update, offer_fixture_fire};
    use crate::tests::p9_fire::fire_station_on_parking_loop;
    use crate::utils::scheduler::drain_commands;
    use common::saveload::{Bincode, Encoder};
    use prototypes::{TICKS_PER_HOUR, TICKS_PER_MINUTE};

    const WINDOW: u64 = 24 * TICKS_PER_HOUR;
    let (mut test, _) = fire_station_on_parking_loop();
    let site = test.build_house_near(vec2(100.0, 435.0));
    test.g.set_regional_modes(&[RegionalMode::Fire]);
    test.g.set_info_observation(true);
    assert!(offer_fixture_fire(&test.g, site));
    events_update(&mut test.g);
    test.g.write::<GameTime>().tick.0 += 85 * TICKS_PER_MINUTE;
    events_update(&mut test.g);
    drain_commands(&mut test.g);
    let live = test.g.fire_history().unwrap();
    assert_eq!(live.losses, 1, "a live collapse is counted when it happens");

    // After a reload the collapse is only in the retained tail, read under a one-row grant.
    let reopened: crate::Simulation = Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap();
    reopened.set_info_observation(true);
    reopened.set_regional_modes(&[RegionalMode::Fire]);
    let first = reopened.fire_history().unwrap();
    assert!(first.paging);
    assert_eq!(first.losses, 0);
    let mut calls = 0;
    while reopened.fire_history().unwrap().paging {
        let mut meter = WorkMeter::new(Work::uniform(1));
        reopened.maintain_regional_views(reopened.info_view_stamp(), &mut meter);
        assert!(meter.work().count(WorkKind::Membership) <= 1);
        calls += 1;
        assert!(calls < 64, "paging never finished");
    }
    assert!(calls > 1, "the grant was smaller than the tail");
    let retained = reopened.fire_history().unwrap();
    assert_eq!(retained.losses, 1);
    assert!(!retained.complete);

    // Both sims drop the loss when its 24-hour window passes, and become complete
    // once the epoch's own gap has passed too.
    for sim in [&test.g, &reopened] {
        sim.write::<GameTime>().tick.0 += WINDOW + 1;
        let expired = sim.fire_history().unwrap();
        assert_eq!(expired.losses, 0);
        let mut calls = 0;
        while sim.fire_history().unwrap().paging {
            let mut meter = WorkMeter::new(Work::uniform(1));
            sim.maintain_regional_views(sim.info_view_stamp(), &mut meter);
            assert!(meter.work().count(WorkKind::Retire) <= 1);
            calls += 1;
            assert!(calls < 64);
        }
        let done = sim.fire_history().unwrap();
        assert_eq!(done.losses, 0);
        assert!(done.complete);
    }
}
