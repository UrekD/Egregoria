//! NIGHT-OCC: night window lights follow occupancy. The occupancy proxy is a
//! deterministic read of existing sim state (abandoned/unpowered dark,
//! developed residential lit, staffed business half-lit); these tests pin the
//! gates that keep empty buildings dark.

use super::TestCtx;
use crate::map::BuildingKind;
use crate::souls::residence::window_occupancy;
use crate::world_command::WorldCommand;
use geom::{vec2, vec3, Vec2, OBB};
use prototypes::GoodsCompanyID;

#[test]
fn night_occ_empty_city_has_no_occupancy() {
    let test = TestCtx::new_fast();
    assert!(window_occupancy(&test.g).is_empty());
}

#[test]
fn night_occ_unpowered_school_is_dark() {
    let mut test = TestCtx::new_fast();
    let proto = GoodsCompanyID::new("school").prototype();
    test.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(300.0, 100.0, 0.0)]);
    let road = test.g.map().roads().keys().next().unwrap();
    test.apply(&[WorldCommand::MapBuildSpecialBuilding {
        pos: OBB::new(vec2(200.0, 125.0), Vec2::Y, 20.0, 20.0),
        kind: BuildingKind::GoodsCompany(proto.id),
        gen: proto.bgen,
        zone: None,
        connected_road: Some(road),
    }]);
    // No power network at all: every building stays dark.
    assert!(window_occupancy(&test.g).is_empty());
}

#[test]
fn night_occ_snapshot_carries_occupancy() {
    let test = TestCtx::new_fast();
    let snapshot = test.g.map().render_snapshot().with_occupancy(
        [(
            crate::map::BuildingID::from(slotmapd::KeyData::from_ffi(7)),
            0.5f32,
        )]
        .into_iter()
        .collect(),
    );
    assert_eq!(
        snapshot.occupancy(crate::map::BuildingID::from(slotmapd::KeyData::from_ffi(7))),
        0.5
    );
    assert_eq!(
        snapshot.occupancy(crate::map::BuildingID::from(slotmapd::KeyData::from_ffi(8))),
        0.0
    );
}

/// Positive pin for the business branch: a staffed goods company (powered, open)
/// reports half occupancy. Regression guard for the insert in window_occupancy.
#[test]
fn night_occ_staffed_goods_company_is_half_lit() {
    use crate::souls::goods_company::company_soul;
    use crate::{HumanID, SoulID};

    let mut test = TestCtx::new_fast();
    let proto = GoodsCompanyID::new("coal-power-plant").prototype();
    test.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(300.0, 100.0, 0.0)]);
    let road = test.g.map().roads().keys().next().unwrap();
    let building = test
        .g
        .map_mut()
        .build_special_building(
            &OBB::new(vec2(200.0, 125.0), Vec2::Y, 20.0, 20.0),
            BuildingKind::GoodsCompany(proto.id),
            proto.bgen,
            None,
            Some(road),
        )
        .unwrap();
    test.g.write::<crate::map_dynamic::BuildingInfos>().insert(building);
    let Some(SoulID::GoodsCompany(company)) = company_soul(&mut test.g, building, proto.id) else {
        panic!("expected a company");
    };
    test.g.world.companies[company].workers.0 = vec![HumanID::default(); 6];
    let (world, resources) = test.g.world_res();
    crate::map_dynamic::refresh_electricity_flow_system(world, resources);
    assert_eq!(
        window_occupancy(&test.g).get(&building).copied(),
        Some(0.5),
        "a staffed goods company must light its windows"
    );
}
