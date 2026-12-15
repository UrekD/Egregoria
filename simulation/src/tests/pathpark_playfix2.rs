//! Owner playtest: surface parking lots are always red. Reproduced through the lot tool's
//! command path (`quote_surface_lot` -> `MapPlaceParkingLot`).
use super::TestCtx;
use crate::map::building_parking::{
    lot_footprint, lot_mouth_fault, lot_mouth_position, parking_entrance_near, LotFault, LotFrame,
    LotMouth, MouthUse, SurfaceLotDraft,
};
use crate::map::{CurbAnchor, LanePatternBuilder, Map, MapProject, ProjectFilter, RoadSide};
use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};
use common::saveload::{Bincode, Encoder};
use geom::{vec2, vec3};
use std::collections::BTreeMap;

/// Every curb frame on every road, like a player sweeping the lot tool along the streets.
/// Returns `(frame, width, draft)` where the draft has the first entrance the tool would let
/// the player click, or `None` when no entrance can be picked at all.
fn sweep_curbs(
    map: &Map,
    widths: &[u8],
    depth: Option<u8>,
) -> Vec<(LotFrame, u8, Option<SurfaceLotDraft>)> {
    let mut out = Vec::new();
    for road in map.roads().values() {
        let length = road.points().length();
        let mut station = 12.0;
        while station < length - 12.0 {
            for side in [RoadSide::Right, RoadSide::Left] {
                let Some(anchor) = map.pick_curb(road.id, side, (station * 100.0) as u32) else {
                    continue;
                };
                let frame = match depth {
                    None => LotFrame::Curb(anchor),
                    Some(depth_blocks) => LotFrame::CurbGrid {
                        at: anchor,
                        depth_blocks,
                    },
                };
                for &width in widths {
                    let Some(pad) = lot_footprint(map, frame, width) else {
                        continue;
                    };
                    let half = f32::from(width) * 4.0;
                    let mut mouth = None;
                    let mut x = 0.0_f32;
                    while x <= half - 3.0 && mouth.is_none() {
                        for sign in [1.0, -1.0] {
                            let at = pad.front + (pad.along * (x * sign)).z0()
                                - (pad.outward * 1.0).z0();
                            if let Some(a) = parking_entrance_near(map, at) {
                                if lot_mouth_position(map, pad, a).is_some() {
                                    mouth = Some(a);
                                    break;
                                }
                            }
                        }
                        x += 2.0;
                    }
                    out.push((
                        frame,
                        width,
                        mouth.map(|at| SurfaceLotDraft {
                            frame,
                            width_blocks: width,
                            mouths: [
                                Some(LotMouth {
                                    at,
                                    mode: MouthUse::Both,
                                }),
                                None,
                            ],
                            foot_gate: None,
                        }),
                    ));
                }
            }
            station += 14.0;
        }
    }
    out
}

fn census(sim: &crate::Simulation, label: &str) {
    census_with(sim, label, &[2, 4], None);
    if std::env::var_os("EGR_CENSUS_BIG").is_some() {
        for depth in [4, 6, 8] {
            census_with(
                sim,
                &format!("{label}/grid{depth}"),
                &[2, 3, 4, 5, 6, 7, 8],
                Some(depth),
            );
        }
    }
}

fn census_with(sim: &crate::Simulation, label: &str, widths: &[u8], depth: Option<u8>) {
    let frames = sweep_curbs(&sim.map(), widths, depth);
    let mut hist: BTreeMap<String, u32> = BTreeMap::new();
    for (_, width, draft) in &frames {
        let key = match draft {
            None => format!("w{width}: no entrance can be picked"),
            Some(draft) => match sim.quote_surface_lot(*draft) {
                Ok(_) => format!("w{width}: OK"),
                Err(e) => format!("w{width}: {e:?}"),
            },
        };
        *hist.entry(key).or_default() += 1;
    }
    println!("LOTCENSUS[{label}] frames {}", frames.len());
    for (k, v) in hist {
        println!("LOTCENSUS[{label}]   {k}: {v}");
    }
}

#[test]
#[ignore = "needs a Lesce Town slot; prints a lot-placement census"]
fn lot_census_lesce() {
    let Some(root) = std::env::var_os("EGR_LESCE_ROOT") else {
        return;
    };
    super::init_test_simulation();
    let id = common::saveload::SlotId::new("lesce_osm").unwrap();
    let sim =
        crate::Simulation::load_from_slot(std::path::Path::new(&root), &id).expect("slot loads");
    census(&sim, "lesce");
}

#[test]
#[ignore = "prints a lot-placement census for a fresh flat city"]
fn lot_census_fresh() {
    let ctx = TestCtx::new();
    ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
    ctx.build_roads(&[vec3(75., 300., 0.), vec3(450., 300., 0.)]);
    census(&ctx.g, "fresh");
}

fn fault(reason: LotFault) -> Rejection {
    Rejection::ParkingLotSite(reason)
}

fn curb(map: &Map, x: f32, y: f32) -> CurbAnchor {
    parking_entrance_near(map, vec3(x, y, 0.)).expect("curb near the point")
}

fn draft(frame: LotFrame, width_blocks: u8, mouths: &[CurbAnchor]) -> SurfaceLotDraft {
    SurfaceLotDraft {
        frame,
        width_blocks,
        mouths: std::array::from_fn(|i| {
            mouths.get(i).map(|&at| LotMouth {
                at,
                mode: MouthUse::Both,
            })
        }),
        foot_gate: None,
    }
}

/// The first curb a player could click as an entrance on the lot's frontage, as the tool does.
fn first_entrance(map: &Map, frame: LotFrame, width_blocks: u8) -> Option<CurbAnchor> {
    let pad = lot_footprint(map, frame, width_blocks)?;
    let half = f32::from(width_blocks) * 4.0 - 3.0;
    (0..=(half as i32))
        .step_by(2)
        .flat_map(|x| [x as f32, -(x as f32)])
        .find_map(|x| {
            let at = pad.front + (pad.along * x).z0() - pad.outward.z0();
            parking_entrance_near(map, at).filter(|&a| lot_mouth_position(map, pad, a).is_some())
        })
}

/// Preview, place through the command path, then reload the save: the stored layout must be the
/// one the reloaded map computes again.
fn place_and_reload(ctx: &mut TestCtx, draft: SurfaceLotDraft) {
    let (quote, _) = ctx
        .g
        .quote_surface_lot(draft)
        .unwrap_or_else(|reason| panic!("preview refused: {reason:?}"));
    let command = WorldCommand::MapPlaceParkingLot { draft, quote };
    ctx.g.apply_commands([&command]);
    let lot = ctx
        .g
        .read::<CommandOutcomes>()
        .parking_lot(0)
        .expect("lot outcome")
        .unwrap_or_else(|reason| panic!("placement refused: {reason:?}"));
    let building = ctx.g.map().parking_lot_building(lot).unwrap();
    assert!(ctx.g.building_parking(building).unwrap().capacity > 0);
    let bytes = Bincode::encode(&ctx.g).unwrap();
    if let Err(error) = Bincode::decode::<crate::Simulation>(&bytes) {
        panic!("the saved lot does not reload: {error}");
    }
}

/// A street that bulges to the south: its center of curvature lies north of it, so the north
/// curb is on the inside of the bend and the south curb on the outside.
fn bending_street() -> TestCtx {
    let ctx = TestCtx::new();
    {
        let mut map = ctx.g.map_mut();
        let from = map.project(vec3(75., 200., 0.), 0.0, ProjectFilter::ALL);
        let to = map.project(vec3(375., 200., 0.), 0.0, ProjectFilter::ALL);
        map.make_connection(
            from,
            to,
            Some(vec2(225., 20.)),
            &LanePatternBuilder::default().build(),
        )
        .expect("bending street");
    }
    ctx
}

fn bend_road(map: &Map) -> &crate::map::Road {
    map.roads()
        .values()
        .find(|road| road.points().first().x == 75.0)
        .unwrap()
}

/// The curb frame at the middle of the bending street on the north or the south side.
fn bend_frame(ctx: &TestCtx, north: bool) -> LotFrame {
    let map = ctx.g.map();
    let road = bend_road(&map);
    let mid = (road.points().length() * 50.0) as u32;
    [RoadSide::Right, RoadSide::Left]
        .into_iter()
        .filter_map(|side| map.pick_curb(road.id, side, mid))
        .map(LotFrame::Curb)
        .find(|&frame| {
            lot_footprint(&map, frame, 2).is_some_and(|pad| (pad.outward.y > 0.0) == north)
        })
        .expect("a curb on that side")
}

#[test]
fn lots_on_both_sides_of_a_bending_street_place_and_reload() {
    for north in [true, false] {
        let mut ctx = bending_street();
        let frame = bend_frame(&ctx, north);
        for width in [2, 4] {
            let entrance = first_entrance(&ctx.g.map(), frame, width)
                .unwrap_or_else(|| panic!("no entrance on the {north} side, width {width}"));
            let lot = draft(frame, width, &[entrance]);
            assert_eq!(
                ctx.g.quote_surface_lot(lot).map(|_| ()),
                Ok(()),
                "north={north} width={width}"
            );
        }
        let entrance = first_entrance(&ctx.g.map(), frame, 4).unwrap();
        place_and_reload(&mut ctx, draft(frame, 4, &[entrance]));
    }
}

fn straight_street() -> TestCtx {
    let ctx = TestCtx::new();
    ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
    ctx
}

#[test]
fn a_lot_of_every_width_and_depth_places_on_a_straight_street() {
    let mut ctx = straight_street();
    let frame = |depth: u8| LotFrame::CurbGrid {
        at: curb(&ctx.g.map(), 262., 115.),
        depth_blocks: depth,
    };
    for (width, depth) in [(2, 4), (2, 6), (2, 8), (5, 4), (7, 4), (8, 4), (8, 8)] {
        let frame = frame(depth);
        let entrance = first_entrance(&ctx.g.map(), frame, width).expect("an entrance");
        let lot = draft(frame, width, &[entrance]);
        assert_eq!(
            ctx.g.quote_surface_lot(lot).map(|_| ()),
            Ok(()),
            "width {width} depth {depth}"
        );
    }
    let frame = frame(8);
    let entrance = first_entrance(&ctx.g.map(), frame, 8).unwrap();
    place_and_reload(&mut ctx, draft(frame, 8, &[entrance]));
}

#[test]
fn a_refused_lot_names_its_reason() {
    let ctx = straight_street();
    let map = ctx.g.map();
    let frame = LotFrame::Curb(curb(&map, 262., 115.));
    let entrance = first_entrance(&map, frame, 2).unwrap();
    drop(map);

    // No entrance chosen.
    assert_eq!(
        ctx.g.quote_surface_lot(draft(frame, 2, &[])).map(|_| ()),
        Err(fault(LotFault::Entrance))
    );
    // An entrance far outside the frontage.
    let far = curb(&ctx.g.map(), 400., 115.);
    assert_eq!(
        ctx.g.quote_surface_lot(draft(frame, 2, &[far])).map(|_| ()),
        Err(fault(LotFault::Entrance))
    );
    let pad = lot_footprint(&ctx.g.map(), frame, 2).unwrap();
    assert_eq!(
        lot_mouth_fault(&ctx.g.map(), pad, far),
        Some(LotFault::Entrance)
    );
    // Two entrances on top of each other.
    assert_eq!(
        ctx.g
            .quote_surface_lot(draft(frame, 2, &[entrance, entrance]))
            .map(|_| ()),
        Err(fault(LotFault::EntrancesClose))
    );
}

#[test]
fn a_lot_over_a_street_or_junction_says_so() {
    let ctx = straight_street();
    // A cross street that starts at the end of the lot's frontage.
    ctx.build_roads(&[vec3(300., 100., 0.), vec3(300., 300., 0.)]);
    let map = ctx.g.map();
    let wide = LotFrame::CurbGrid {
        at: (200..300)
            .rev()
            .find_map(|x| parking_entrance_near(&map, vec3(x as f32, 115., 0.)))
            .expect("a curb before the junction"),
        depth_blocks: 4,
    };
    let entrance = first_entrance(&map, wide, 8);
    drop(map);
    for force in [false, true] {
        let reason = entrance.map(|at| ctx.g.preview_surface_lot(draft(wide, 8, &[at]), force));
        assert!(
            matches!(
                reason,
                Some(Err(Rejection::ParkingLotSite(
                    LotFault::Road | LotFault::Junction
                )))
            ),
            "{reason:?}"
        );
    }
}

#[test]
fn a_lot_in_a_lake_says_it_is_wet() {
    let ctx = straight_street();
    let map = ctx.g.map();
    let frame = LotFrame::Curb(curb(&map, 262., 115.));
    let entrance = first_entrance(&map, frame, 2).unwrap();
    drop(map);
    ctx.g
        .map_mut()
        .environment_mut_for_test()
        .fill_lake(
            &geom::Polygon::centered_rect(vec2(262., 123.), 3., 3.),
            0,
            1.0,
        )
        .unwrap();
    for force in [false, true] {
        assert_eq!(
            ctx.g
                .preview_surface_lot(draft(frame, 2, &[entrance]), force)
                .map(|_| ()),
            Err(fault(LotFault::Water))
        );
    }
}

#[test]
fn a_lot_on_a_hillside_says_the_slope_is_too_steep() {
    use crate::map::TerraformKind;
    use prototypes::Tick;
    let ctx = TestCtx::new();
    // A hill north of the street: the street stays level, the ground behind its curb climbs.
    for _ in 0..12 {
        ctx.g.map_mut().terraform(
            Tick(0),
            TerraformKind::Elevation,
            vec2(262., 175.),
            60.,
            400.,
            0.,
            None,
        );
    }
    ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
    let map = ctx.g.map();
    eprintln!(
        "HILL {:?}",
        [100., 115., 130., 145., 160., 175.]
            .map(|y| map.environment().height(vec2(262., y)).unwrap())
    );
    let frame = LotFrame::Curb(curb(&map, 262., 115.));
    let entrance = first_entrance(&map, frame, 4);
    drop(map);
    let reason = entrance.map(|at| ctx.g.quote_surface_lot(draft(frame, 4, &[at])));
    assert_eq!(
        reason.map(|r| r.map(|_| ())),
        Some(Err(fault(LotFault::Slope)))
    );
}

#[test]
fn a_lot_on_land_the_city_does_not_own_names_the_tile() {
    use crate::map::{LandDenial, LandMode};
    use crate::{MapPreset, NewGameOptions, Simulation};
    super::init_test_simulation();
    let sim = Simulation::new_game(&NewGameOptions {
        preset: MapPreset::Flat,
        terrain_chunks: 16,
        land_mode: LandMode::Tiled,
        ..NewGameOptions::default()
    })
    .unwrap();
    let (lo, hi) = {
        let map = sim.map();
        let land = map.land_ownership();
        let bounds: Vec<_> = land
            .tiles()
            .filter(|&tile| land.owns(tile))
            .map(|tile| land.tile_bounds(tile).unwrap())
            .collect();
        (
            bounds
                .iter()
                .fold(vec2(f32::MAX, f32::MAX), |a, b| a.min(b.ll)),
            bounds
                .iter()
                .fold(vec2(f32::MIN, f32::MIN), |a, b| a.max(b.ur)),
        )
    };
    // A street 70 m inside the owned area's north edge: the lot, 64 m deep behind its
    // north curb, reaches into land the city does not own.
    let y = hi.y - 70.0;
    let mid = (lo.x + hi.x) * 0.5;
    {
        let mut map = sim.map_mut();
        let from = map.project(vec3(mid - 150., y, 0.), 0.0, ProjectFilter::ALL);
        let to = map.project(vec3(mid + 150., y, 0.), 0.0, ProjectFilter::ALL);
        let built = map.try_connect(from, to, None, &LanePatternBuilder::default().build());
        assert!(built.is_ok(), "{built:?} owned {lo:?}..{hi:?}");
    }
    let map = sim.map();
    let frame = LotFrame::CurbGrid {
        at: curb(&map, mid, y + 12.0),
        depth_blocks: 8,
    };
    let pad = lot_footprint(&map, frame, 2).unwrap();
    assert!(pad.outward.y > 0.0, "the lot faces the unowned land");
    let entrance = first_entrance(&map, frame, 2).expect("an entrance");
    drop(map);
    let reason = sim.quote_surface_lot(draft(frame, 2, &[entrance]));
    assert!(
        matches!(reason, Err(Rejection::LandDenied(LandDenial::Unowned(_)))),
        "{reason:?}"
    );
}

#[test]
fn a_lot_deeper_than_forty_meters_survives_a_save_reload() {
    let mut ctx = straight_street();
    for depth in [6, 8] {
        let frame = LotFrame::CurbGrid {
            at: curb(&ctx.g.map(), 262., 115.),
            depth_blocks: depth,
        };
        let entrance = first_entrance(&ctx.g.map(), frame, 4).expect("an entrance");
        place_and_reload(&mut ctx, draft(frame, 4, &[entrance]));
        let lot = ctx.g.map().buildings().keys().last().unwrap();
        assert!(ctx.g.building_parking(lot).is_some());
        ctx.g
            .apply_commands([&WorldCommand::MapRemoveBuilding(lot)]);
    }
}

/// A two-entrance lot with a chosen sidewalk gate on a straight street; returns its building.
fn placed_lot(ctx: &mut TestCtx) -> crate::map::BuildingID {
    let (frame, left, right, gate) = {
        let map = ctx.g.map();
        let frame = LotFrame::Curb(curb(&map, 262., 115.));
        (
            frame,
            curb(&map, 250., 115.),
            curb(&map, 274., 115.),
            curb(&map, 282., 115.),
        )
    };
    let mut lot = draft(frame, 4, &[left, right]);
    lot.foot_gate = Some(crate::map::PathEndpoint::Sidewalk(gate));
    place_and_reload(ctx, lot);
    let id = ctx
        .g
        .read::<CommandOutcomes>()
        .parking_lot(0)
        .unwrap()
        .unwrap();
    ctx.g.map().parking_lot_building(id).unwrap()
}

fn frame_curb(frame: LotFrame) -> Option<CurbAnchor> {
    match frame {
        LotFrame::Curb(at) | LotFrame::CurbGrid { at, .. } | LotFrame::CurbPaint { at, .. } => {
            Some(at)
        }
        _ => None,
    }
}

/// Every curb the lot hangs on is a live anchor, and the world reloads as it is.
fn lot_is_anchored(ctx: &TestCtx, building: crate::map::BuildingID) -> SurfaceLotDraft {
    use crate::map::building_parking::BuildingParkingKind;
    let summary = ctx.g.building_parking(building).expect("lot kept");
    let BuildingParkingKind::SurfaceLot(lot) = summary.kind else {
        panic!("{:?}", summary.kind);
    };
    let map = ctx.g.map();
    for at in frame_curb(lot.frame)
        .into_iter()
        .chain(lot.mouths.iter().flatten().map(|mouth| mouth.at))
    {
        assert_eq!(map.pick_curb(at.road, at.side, at.station_cm), Some(at));
    }
    assert!(lot
        .foot_gate
        .is_some_and(|gate| map.path_endpoint_position(gate).is_some()));
    drop(map);
    let bytes = Bincode::encode(&ctx.g).unwrap();
    let reloaded: crate::Simulation = Bincode::decode(&bytes).expect("save reloads");
    assert_eq!(
        reloaded.hashes(),
        ctx.g.hashes(),
        "reload matches the live world"
    );
    lot
}

#[test]
fn a_surface_lot_follows_its_street_when_a_footpath_splits_it() {
    let mut ctx = straight_street();
    let building = placed_lot(&mut ctx);
    let before = ctx.g.building_parking(building).unwrap();
    let road = before.entrance.road;
    let split = WorldCommand::MapMakeWalkingPath {
        from: ctx
            .g
            .map()
            .pick_path_attachment(crate::map::ProjectKind::Road(road), vec3(150., 100., 0.))
            .expect("attachment"),
        to: ctx.g.map().pick_path_ground(15_000, 16_000).unwrap(),
        control: None,
    };
    let quote = split.preview(&ctx.g).unwrap();
    let entrances = quote.road.unwrap().topology.parking_entrances;
    assert_eq!(entrances.len(), 2);
    assert!(entrances.iter().all(|point| point.is_finite()));
    ctx.g.apply_commands([&split]);
    assert!(ctx.g.read::<CommandOutcomes>().walking_path(0).is_some());
    let lot = lot_is_anchored(&ctx, building);
    let after = ctx.g.building_parking(building).unwrap();
    assert_ne!(
        frame_curb(lot.frame).unwrap().road,
        road,
        "the street was replaced"
    );
    assert_eq!(after.capacity, before.capacity);
    assert_eq!(
        ctx.g.map().get(building).unwrap().connected_road,
        Some(after.entrance.road)
    );
}

#[test]
fn a_surface_lot_follows_its_street_when_the_street_is_extended() {
    let mut ctx = straight_street();
    let building = placed_lot(&mut ctx);
    let before = ctx.g.building_parking(building).unwrap();
    let end = ctx.g.map().project(
        vec3(75., 100., 0.),
        2.0,
        ProjectFilter::ROAD | ProjectFilter::INTER,
    );
    let extend = WorldCommand::MapMakeConnection {
        from: end,
        to: MapProject {
            pos: vec3(20., 100., 0.),
            kind: crate::map::ProjectKind::Ground,
        },
        inter: None,
        pat: LanePatternBuilder::default().build(),
    };
    let quote = extend.preview(&ctx.g).unwrap();
    let entrances = quote.road.unwrap().topology.parking_entrances;
    assert_eq!(entrances.len(), 2);
    assert!(entrances.iter().all(|point| point.is_finite()));
    ctx.g.apply_commands([&extend]);
    assert!(ctx.g.read::<CommandOutcomes>().last.is_empty());
    lot_is_anchored(&ctx, building);
    assert_eq!(
        ctx.g.building_parking(building).unwrap().capacity,
        before.capacity
    );
}

#[test]
fn a_footpath_beside_a_lots_frontage_or_gate_is_refused_before_the_click() {
    let mut ctx = straight_street();
    let building = placed_lot(&mut ctx);
    let road = ctx.g.building_parking(building).unwrap().entrance.road;
    for x in [228., 262., 296.] {
        let command = WorldCommand::MapMakeWalkingPath {
            from: ctx
                .g
                .map()
                .pick_path_attachment(crate::map::ProjectKind::Road(road), vec3(x, 100., 0.))
                .expect("attachment"),
            to: ctx
                .g
                .map()
                .pick_path_ground((x * 100.) as i32, 16_000)
                .unwrap(),
            control: None,
        };
        assert_eq!(
            command.preview(&ctx.g).map(|_| ()),
            Err(Rejection::ParkingEntranceTooClose),
            "x = {x}"
        );
    }
}

#[test]
fn lots_ux_parked_cars_clear_a_new_lot_entrance() {
    use crate::transportation::{spawn_parked_vehicle_with_spot, VehicleKind, VehicleState};

    let mut ctx = straight_street();
    let (lot, bay) = {
        let map = ctx.g.map();
        let at = curb(&map, 262., 115.);
        let frame = LotFrame::Curb(at);
        let edge = crate::map::building_parking::curb_edge(&map, at).unwrap().0;
        let lane = map.roads()[at.road].parking_on(at.side).unwrap();
        let bay = map
            .parking
            .closest_spots(lane, edge)
            .unwrap()
            .next()
            .unwrap();
        (draft(frame, 2, &[at]), bay)
    };
    let spot = ctx
        .g
        .write::<crate::map_dynamic::ParkingManagement>()
        .reserve_exact(bay)
        .unwrap();
    let car = spawn_parked_vehicle_with_spot(&mut ctx.g, VehicleKind::Car, spot).unwrap();
    place_and_reload(&mut ctx, lot);
    let vehicle = &ctx.g.world().vehicles[car];
    assert!(matches!(&vehicle.vehicle.state, VehicleState::Parked(spot) if spot.id() != bay));
}

#[test]
fn lots_ux_wide_lots_follow_a_bending_street() {
    for north in [true, false] {
        let mut ctx = bending_street();
        let LotFrame::Curb(at) = bend_frame(&ctx, north) else {
            unreachable!()
        };
        for (width, depth) in [(6, 4), (8, 6), (8, 8)] {
            let frame = LotFrame::CurbGrid {
                at,
                depth_blocks: depth,
            };
            let lot = draft(frame, width, &[at]);
            assert_eq!(
                ctx.g.quote_surface_lot(lot).map(|_| ()),
                Ok(()),
                "north={north} width={width} depth={depth}"
            );
        }
        let frame = LotFrame::CurbGrid {
            at,
            depth_blocks: 8,
        };
        place_and_reload(&mut ctx, draft(frame, 8, &[at]));
    }
}

#[test]
fn lots_ux_one_way_reversal_keeps_parked_cars() {
    use crate::map::road_edit::{preview_road_upgrade, road_edit_stamp, RoadUpgrade};
    use crate::map::SmallRoadPreset;
    use crate::transportation::{spawn_parked_vehicle, VehicleKind};
    use crate::world_command::PrepareBudget;

    let mut ctx = TestCtx::new();
    let mut street = WorldCommand::MapMakeConnection {
        from: MapProject::ground(vec3(75., 100., 0.)),
        to: MapProject::ground(vec3(450., 100., 0.)),
        inter: None,
        pat: SmallRoadPreset::LocalOneWay { curb_parking: true }.lane_pattern(),
    };
    ctx.g.apply_commands([&street]);
    assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
    let road = curb(&ctx.g.map(), 262., 112.).road;
    let car = spawn_parked_vehicle(&mut ctx.g, VehicleKind::Car, vec3(262., 100., 0.)).unwrap();

    let mut budget = PrepareBudget::for_preview(4_194_304);
    let expected = road_edit_stamp(&ctx.g, road, &mut budget).unwrap();
    let change = RoadUpgrade::ReverseOneWay;
    let quote = preview_road_upgrade(&ctx.g, road, expected, &change, &mut budget)
        .unwrap()
        .quote;
    street = WorldCommand::MapUpgradeRoad {
        road,
        expected,
        change,
        quote,
    };
    ctx.g.apply_commands([&street]);
    assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
    assert!(ctx.g.world().vehicles.contains_key(car));
}

#[test]
fn lots_ux_curb_toggle_moves_a_parked_car_onto_the_live_lane() {
    use crate::map::road_edit::{preview_road_upgrade, road_edit_stamp, RoadUpgrade};
    use crate::map::{LaneKind, SmallRoadPreset};
    use crate::transportation::{spawn_parked_vehicle, VehicleKind};
    use crate::world_command::PrepareBudget;

    let mut ctx = TestCtx::new();
    let pattern = |curb_parking| SmallRoadPreset::LocalOneWay { curb_parking }.lane_pattern();
    ctx.g.apply_commands([&WorldCommand::MapMakeConnection {
        from: MapProject::ground(vec3(75., 100., 0.)),
        to: MapProject::ground(vec3(450., 100., 0.)),
        inter: None,
        pat: pattern(true),
    }]);
    let road = curb(&ctx.g.map(), 262., 112.).road;
    let car = spawn_parked_vehicle(&mut ctx.g, VehicleKind::Car, vec3(262., 100., 0.)).unwrap();
    let change = RoadUpgrade::Replace(pattern(false));
    let mut budget = PrepareBudget::for_preview(4_194_304);
    let expected = road_edit_stamp(&ctx.g, road, &mut budget).unwrap();
    let quote = preview_road_upgrade(&ctx.g, road, expected, &change, &mut budget)
        .unwrap()
        .quote;
    ctx.g.apply_commands([&WorldCommand::MapUpgradeRoad {
        road,
        expected,
        change,
        quote,
    }]);
    assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
    let actor = &ctx.g.world().vehicles[car];
    let map = ctx.g.map();
    let lane = &map.lanes()[map
        .nearest_lane(actor.trans.pos, LaneKind::Driving, Some(10.))
        .unwrap()];
    assert!(actor.collider.is_some());
    assert!(lane.points.project_dist2(actor.trans.pos) < 0.01);
    let restored: crate::Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
    assert_eq!(ctx.g.hashes(), restored.hashes());
}

#[test]
#[ignore = "measures repeated local edits with distant active traffic"]
fn lots_ux_repeated_local_edits_under_load() {
    use crate::map::road_edit::{preview_road_upgrade, road_edit_stamp, RoadUpgrade};
    use crate::map::{LaneKind, PathKind, SmallRoadPreset};
    use crate::map_dynamic::Itinerary;
    use crate::transportation::{
        spawn_driving_vehicle, spawn_parked_vehicle, TransportGrid, VehicleKind, CURB_CLAIM_LOOKUPS,
    };
    use crate::utils::par_command_buffer::ParCommandBuffer;
    use crate::world::VehicleEnt;
    use crate::world_command::PrepareBudget;
    use geom::Transform;
    use prototypes::Tick;
    use std::time::Instant;

    let mut claim_lookups = Vec::new();
    for loaded in [false, true] {
        let mut ctx = TestCtx::new();
        let pattern = |curb_parking| SmallRoadPreset::LocalOneWay { curb_parking }.lane_pattern();
        ctx.g.apply_commands([&WorldCommand::MapMakeConnection {
            from: MapProject::ground(vec3(75., 100., 0.)),
            to: MapProject::ground(vec3(450., 100., 0.)),
            inter: None,
            pat: pattern(true),
        }]);
        let local = curb(&ctx.g.map(), 262., 112.).road;
        for i in 0..10 {
            let y = 230.0 + 24.0 * i as f32;
            ctx.build_roads(&[vec3(75., y, 0.), vec3(450., y, 0.)]);
        }
        if loaded {
            let cars = {
                let map = ctx.g.map();
                map.lanes()
                    .values()
                    .filter(|lane| lane.parent != local && lane.kind == LaneKind::Driving)
                    .flat_map(|lane| {
                        (0..30).map(move |i| {
                            let distance = 10.0 + 8.0 * i as f32;
                            let (pos, dir) = lane.points.point_dir_along(distance);
                            (
                                Transform::new_dir(pos, dir),
                                lane.points.point_along(distance + 50.0),
                            )
                        })
                    })
                    .collect::<Vec<_>>()
            };
            for (start, end) in cars {
                let route =
                    Itinerary::route(Tick(0), start.pos, end, &ctx.g.map(), PathKind::Vehicle)
                        .unwrap();
                let car = spawn_driving_vehicle(&mut ctx.g, VehicleKind::Car, start).unwrap();
                ctx.g.world.vehicles[car].it = route;
            }
            ctx.g
                .write::<TransportGrid>()
                .refresh_admission_colliders(ctx.g.world());
        }
        let distant = ctx.g.world().vehicles.len();
        let mut samples = Vec::new();
        CURB_CLAIM_LOOKUPS.set(0);
        for index in 0..31 {
            let parked = (index % 2 == 0).then(|| {
                spawn_parked_vehicle(&mut ctx.g, VehicleKind::Car, vec3(262., 100., 0.)).unwrap()
            });
            let change = RoadUpgrade::Replace(pattern(index % 2 != 0));
            let mut budget = PrepareBudget::for_preview(4_194_304);
            let expected = road_edit_stamp(&ctx.g, local, &mut budget).unwrap();
            let quote = preview_road_upgrade(&ctx.g, local, expected, &change, &mut budget)
                .unwrap()
                .quote;
            ctx.g
                .write::<TransportGrid>()
                .refresh_admission_colliders(ctx.g.world());
            let start = Instant::now();
            ctx.g.apply_commands([&WorldCommand::MapUpgradeRoad {
                road: local,
                expected,
                change,
                quote,
            }]);
            let elapsed = start.elapsed();
            assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
            if let Some(car) = parked {
                assert!(ctx.g.world().vehicles[car].collider.is_some());
                ctx.g.read::<ParCommandBuffer<VehicleEnt>>().kill(car);
                crate::utils::scheduler::drain_commands(&mut ctx.g);
                if index != 0 {
                    samples.push(elapsed);
                }
            }
        }
        let lookups = CURB_CLAIM_LOOKUPS.get();
        claim_lookups.push(lookups);
        samples.sort_unstable();
        println!(
            "repeated local curb edits, {} distant vehicles, {lookups} claimant lookups, median {:?}, p90 {:?}",
            distant,
            samples[samples.len() / 2],
            samples[samples.len() * 9 / 10]
        );
    }
    assert_eq!(
        claim_lookups[0], claim_lookups[1],
        "distant traffic must not increase the number of curb claim lookups",
    );
}

#[test]
fn lots_ux_road_deletion_hands_off_moving_traffic_immediately() {
    use crate::map::{LaneKind, PathKind};
    use crate::map_dynamic::Itinerary;
    use crate::transportation::{
        put_pedestrian_in_transport_grid, spawn_driving_vehicle, spawn_parked_vehicle, Location,
        TransportGrid, VehicleKind,
    };
    use geom::Transform;
    use prototypes::Tick;

    let mut ctx = straight_street();
    let (road, start, dir, end) = {
        let map = ctx.g.map();
        let road = &map.roads()[curb(&map, 262., 115.).road];
        let lane = &map.lanes()[road
            .lanes_iter()
            .find(|&(_, kind)| kind == LaneKind::Driving)
            .unwrap()
            .0];
        let (start, dir) = lane.points.point_dir_along(85.0);
        (road.id, start, dir, lane.points.point_along(140.0))
    };
    let car = spawn_driving_vehicle(&mut ctx.g, VehicleKind::Car, Transform::new_dir(start, dir))
        .unwrap();
    let route = Itinerary::route(Tick(0), start, end, &ctx.g.map(), PathKind::Vehicle).unwrap();
    ctx.g.world.vehicles[car].speed.0 = 5.0;
    ctx.g.world.vehicles[car].it = route;
    assert!(ctx.g.world().vehicles[car].it.get_travers().is_some());
    let mut vehicles = vec![(car, start)];
    for i in 1..12 {
        let pos = start + dir * (i as f32 * 8.0);
        let route = Itinerary::route(
            Tick(0),
            pos,
            pos + dir * 20.0,
            &ctx.g.map(),
            PathKind::Vehicle,
        )
        .unwrap();
        let id = spawn_driving_vehicle(&mut ctx.g, VehicleKind::Car, Transform::new_dir(pos, dir))
            .unwrap();
        ctx.g.world.vehicles[id].it = route;
        vehicles.push((id, pos));
    }
    let parked = spawn_parked_vehicle(&mut ctx.g, VehicleKind::Car, start).unwrap();
    vehicles.push((parked, ctx.g.world.vehicles[parked].trans.pos));
    let home = ctx.build_house_near(vec2(140.0, 115.0));
    let driver = crate::souls::human::spawn_human(&mut ctx.g, home).unwrap();
    ctx.g
        .write::<crate::map_dynamic::BuildingInfos>()
        .get_out(home, crate::SoulID::Human(driver));
    ctx.g.world.edit_human(driver, |human| {
        human.location = Location::Vehicle(car);
        human.router.personal_car = Some(car);
        human.router.use_vehicle(Some(car));
        human
            .router
            .go_to(crate::map_dynamic::Destination::Outside(end));
    });
    let person = crate::souls::human::spawn_human(&mut ctx.g, home).unwrap();
    let (walk_start, walk_route) = {
        let map = ctx.g.map();
        let sidewalk = map.roads()[road]
            .lanes_iter()
            .find(|&(_, kind)| kind == LaneKind::Walking)
            .unwrap()
            .0;
        let points = &map.lanes()[sidewalk].points;
        let start = points.point_along(80.0);
        let route = Itinerary::route(
            Tick(0),
            start,
            points.point_along(130.0),
            &map,
            PathKind::Pedestrian,
        )
        .unwrap();
        (start, route)
    };
    ctx.g
        .write::<crate::map_dynamic::BuildingInfos>()
        .get_out(home, crate::SoulID::Human(person));
    let collider =
        put_pedestrian_in_transport_grid(&mut ctx.g.write::<TransportGrid>(), walk_start);
    ctx.g.world.edit_human(person, |human| {
        human.location = Location::Outside;
        human.trans.pos = walk_start;
        human.speed.0 = 1.0;
        human.it = walk_route;
        human.collider = Some(collider);
    });
    let joint = ctx.g.map().roads()[road].src;
    let checkpoint = Bincode::encode(&ctx.g).unwrap();
    for command in [
        WorldCommand::MapRemoveRoad(road),
        WorldCommand::MapRemoveIntersection(joint),
    ] {
        let mut sim: crate::Simulation = Bincode::decode(&checkpoint).unwrap();
        command.preview(&sim).unwrap();
        sim.apply_commands([&command]);
        assert!(sim.map().get(road).is_none());
        for &(id, origin) in &vehicles {
            let actor = &sim.world().vehicles[id];
            assert!(actor.vehicle.state.is_parked());
            assert!(actor.collider.is_none());
            assert_ne!(actor.trans.pos, origin);
            assert!(actor.it.get_travers().is_none());
        }
        let human = &sim.world().humans[person];
        assert!(human.it.get_travers().is_none());
        assert_ne!(human.trans.pos, walk_start);
        let driver = &sim.world().humans[driver];
        assert_eq!(driver.location, Location::Building(home));
        assert!(driver.router.target_dest.is_none());
        assert_eq!(driver.router.personal_car, Some(car));
        let restored: crate::Simulation = Bincode::decode(&Bincode::encode(&sim).unwrap()).unwrap();
        assert_eq!(sim.hashes(), restored.hashes());
    }
}

#[test]
fn lots_ux_road_deletion_moves_cars_to_distinct_poses_on_a_surviving_lane() {
    use crate::map::{LaneKind, PathKind, SmallRoadPreset};
    use crate::map_dynamic::Itinerary;
    use crate::transportation::{
        edit_lane_pose, spawn_driving_vehicle, TransportGrid, VehicleKind,
    };
    use geom::Transform;
    use prototypes::Tick;

    super::init_test_simulation();
    let mut sim = crate::Simulation::new_authored_flat(2, 6042).unwrap();
    let (removed, surviving) = {
        let mut map = sim.map_mut();
        let pattern = SmallRoadPreset::LocalOneWay {
            curb_parking: false,
        }
        .lane_pattern();
        let mut street = |y| {
            map.make_connection(
                MapProject::ground(vec3(75., y, 0.)),
                MapProject::ground(vec3(450., y, 0.)),
                None,
                &pattern,
            )
            .unwrap()
            .1
        };
        (street(100.), street(124.))
    };
    let cars: Vec<_> = (0..12)
        .map(|i| {
            let map = sim.map();
            let lane = map.roads()[removed]
                .lanes_iter()
                .find(|&(_, kind)| kind == LaneKind::Driving)
                .unwrap()
                .0;
            let points = &map.lanes()[lane].points;
            let station = 70.0 + 5.0 * i as f32;
            let (pos, dir) = points.point_dir_along(station);
            let route = Itinerary::route(
                Tick(0),
                pos,
                points.point_along(station + 50.0),
                &map,
                PathKind::Vehicle,
            )
            .unwrap();
            drop(map);
            let id =
                spawn_driving_vehicle(&mut sim, VehicleKind::Car, Transform::new_dir(pos, dir))
                    .unwrap();
            sim.world.vehicles[id].it = route;
            (id, pos)
        })
        .collect();
    sim.apply_commands([&WorldCommand::MapRemoveRoad(removed)]);
    assert_eq!(sim.read::<CommandOutcomes>().accepted, [0]);
    let map = sim.map();
    let grid = sim.read::<TransportGrid>();
    let mut destinations: Vec<geom::Vec3> = Vec::new();
    for (id, origin) in cars {
        let car = &sim.world().vehicles[id];
        let pos = car.trans.pos;
        assert!(
            car.collider.is_some(),
            "car at {origin:?} recovered to {pos:?}"
        );
        assert!(origin.distance2(pos) <= 32.0_f32.powi(2));
        let lane = map.nearest_lane(pos, LaneKind::Driving, Some(5.0)).unwrap();
        assert_eq!(map.lanes()[lane].parent, surviving);
        assert!(map.lanes()[lane].points.project_dist2(pos) < 0.01);
        assert!(destinations
            .iter()
            .all(|other| other.distance2(pos) >= VehicleKind::Car.width().powi(2)));
        destinations.push(pos);
    }
    let mut remaining = 1;
    assert!(edit_lane_pose(
        &map,
        &grid,
        Transform::new(destinations[0]),
        LaneKind::Driving,
        2.25,
        None,
        &[],
        &mut remaining,
        |_, _| panic!("the query must spend the budget before testing a pose"),
    )
    .is_none());
    assert_eq!(remaining, 0);
}

#[test]
fn lots_ux_path_split_reanchors_a_parked_car_immediately() {
    use crate::transportation::{spawn_parked_vehicle, VehicleKind, VehicleState};

    let mut ctx = straight_street();
    let car = spawn_parked_vehicle(&mut ctx.g, VehicleKind::Car, vec3(262., 100., 0.)).unwrap();
    let from = ctx.g.map().pick_path_ground(26_200, 8_000).unwrap();
    let to = ctx.g.map().pick_path_ground(26_200, 12_000).unwrap();
    let command = WorldCommand::MapMakeWalkingPath {
        from,
        to,
        control: None,
    };
    command.preview(&ctx.g).unwrap();
    ctx.g.apply_commands([&command]);
    assert!(ctx
        .g
        .read::<CommandOutcomes>()
        .walking_path(0)
        .unwrap()
        .is_ok());
    let actor = &ctx.g.world().vehicles[car];
    if let VehicleState::Parked(spot) = &actor.vehicle.state {
        assert!(spot.exists(&ctx.g.map().parking));
    }
    let restored: crate::Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
    assert_eq!(ctx.g.hashes(), restored.hashes());
}

#[test]
#[ignore = "needs a Lesce Town slot"]
fn lots_ux_roundabout_census_lesce() {
    use crate::map::RoundaboutPolicy;

    let root = std::env::var_os("EGR_LESCE_ROOT").expect("Lesce slot directory");
    let name = std::env::var("EGR_LESCE_SLOT").unwrap_or_else(|_| "lesce_town".into());
    super::init_test_simulation();
    let id = common::saveload::SlotId::new(&name).unwrap();
    let sim = crate::Simulation::load_from_slot(std::path::Path::new(&root), &id)
        .expect("Lesce slot loads");
    let junctions: Vec<_> = sim
        .map()
        .intersections()
        .values()
        .filter(|joint| matches!(joint.roads.len(), 3 | 4) && !joint.is_roundabout())
        .map(|joint| (joint.id, joint.turn_policy, joint.light_policy))
        .collect();
    for force in [false, true] {
        let mut categories = BTreeMap::new();
        for &(inter, mut turn, light) in &junctions {
            turn.roundabout = Some(RoundaboutPolicy {
                radius: RoundaboutPolicy::min_radius(4).unwrap(),
            });
            let command = WorldCommand::MapConvertRoundabout {
                inter,
                turn,
                light,
                force,
                quote: None,
            };
            let bucket = match command.preview(&sim) {
                Ok(_) => "convertible".into(),
                Err(reason) => match reason {
                    Rejection::WaterConnection(
                        crate::map::ConnectionError::RoundaboutArmShort(_),
                    ) => "short arm".into(),
                    Rejection::WaterConnection(
                        crate::map::ConnectionError::RoundaboutNearbyJunction(_),
                    ) => "nearby junction".into(),
                    _ => format!("{reason:?}"),
                },
            };
            *categories.entry(bucket).or_insert(0usize) += 1;
        }
        println!("Lesce 3–4-arm junctions, force={force}: {categories:?}");
    }
}

#[test]
fn lots_ux_force_lists_and_replaces_overlapping_parking() {
    let mut ctx = straight_street();
    let at = curb(&ctx.g.map(), 262.0, 115.0);
    let lot = draft(LotFrame::Curb(at), 2, &[at]);
    place_and_reload(&mut ctx, lot);
    let old = ctx
        .g
        .read::<CommandOutcomes>()
        .parking_lot(0)
        .unwrap()
        .unwrap();
    let old_site = ctx.g.map().parking_lot_building(old).unwrap();
    assert!(ctx.g.quote_surface_lot(lot).is_err());
    let preview = ctx.g.preview_surface_lot(lot, true).unwrap();
    assert_eq!(
        preview.clearance.buildings.into_iter().collect::<Vec<_>>(),
        [old_site]
    );
    assert_eq!(preview.cost, lot.cost());
    let command = WorldCommand::MapForceParkingLot {
        draft: lot,
        quote: preview.quote,
    };
    assert_eq!(command.preview(&ctx.g).unwrap().cost, preview.cost);
    ctx.g.apply_commands([&command]);
    assert!(ctx.g.map().parking_lot_building(old).is_none());
    let new = ctx
        .g
        .read::<CommandOutcomes>()
        .parking_lot(0)
        .unwrap()
        .unwrap();
    assert_ne!(old, new);
    let before = ctx.g.hashes();
    ctx.g.apply_commands([&command]);
    assert_eq!(
        ctx.g.hashes(),
        before,
        "the old clearance quote cannot bulldoze the replacement"
    );
    let restored: crate::Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
    assert_eq!(ctx.g.hashes(), restored.hashes());
}

#[test]
fn lots_ux_force_refuses_a_protected_building() {
    use crate::map::BuildingKind;
    use geom::{Vec2, OBB};
    use prototypes::BuildingGen;

    let ctx = straight_street();
    let at = curb(&ctx.g.map(), 262.0, 115.0);
    let frame = LotFrame::Curb(at);
    let pad = lot_footprint(&ctx.g.map(), frame, 2).unwrap();
    let site = ctx
        .g
        .map_mut()
        .build_special_building(
            &OBB::new(pad.front.xy() + pad.outward * 6.0, Vec2::X, 4.0, 4.0),
            BuildingKind::ExternalTrading,
            BuildingGen::NoWalkway {
                door_pos: Vec2::ZERO,
            },
            None,
            None,
        )
        .unwrap();
    let lot = draft(frame, 2, &[at]);
    assert!(matches!(
        ctx.g.preview_surface_lot(lot, true),
        Err(Rejection::ProtectedPlacementBuilding)
    ));
    assert!(ctx.g.map().get(site).is_some());
}

#[test]
fn lots_ux_only_traffic_inside_the_lot_needs_force() {
    use crate::transportation::{spawn_driving_vehicle, VehicleKind};
    use geom::{Transform, Vec3};

    let mut ctx = straight_street();
    let at = curb(&ctx.g.map(), 262.0, 115.0);
    let frame = LotFrame::Curb(at);
    let lot = draft(frame, 2, &[at]);
    let pad = lot_footprint(&ctx.g.map(), frame, 2).unwrap();
    let car = spawn_driving_vehicle(
        &mut ctx.g,
        VehicleKind::Car,
        Transform::new_dir(pad.front + pad.outward.z0() * 6.0, Vec3::X),
    )
    .unwrap();
    ctx.g.world.vehicles[car].speed.0 = 5.0;
    assert!(matches!(
        ctx.g.preview_surface_lot(lot, false),
        Err(Rejection::BusyConflict)
    ));
    let preview = ctx.g.preview_surface_lot(lot, true).unwrap();
    assert!(preview.clearance.moving_cars.contains(&car));
    let mut batch =
        crate::world_command::WorldCommands::from(vec![WorldCommand::MapForceParkingLot {
            draft: lot,
            quote: preview.quote,
        }]);
    batch.track_construction(&ctx.g);
    ctx.g.apply_commands(batch.iter());
    assert!(ctx
        .g
        .read::<CommandOutcomes>()
        .parking_lot(0)
        .unwrap()
        .is_ok());
    assert!(!pad.contains(ctx.g.world().vehicles[car].trans.pos));
    let before = ctx.g.hashes();
    ctx.g.apply_commands([&WorldCommand::UndoConstruction]);
    assert_eq!(
        ctx.g.read::<CommandOutcomes>().rejections_for(0),
        [("UndoConstruction", Rejection::ConstructionSiteInUse)]
    );
    assert_eq!(ctx.g.hashes(), before);
}

#[test]
fn lots_ux_force_assigns_distinct_lane_poses() {
    use crate::map::LaneKind;
    use crate::transportation::{spawn_driving_vehicle, VehicleKind};
    use geom::{Transform, Vec3};

    let mut ctx = straight_street();
    let at = curb(&ctx.g.map(), 262.0, 115.0);
    let frame = LotFrame::Curb(at);
    let lot = draft(frame, 2, &[at]);
    let pad = lot_footprint(&ctx.g.map(), frame, 2).unwrap();
    let pos = pad.front + pad.outward.z0() * 5.0;
    let poses = {
        let map = ctx.g.map();
        let lane = &map.lanes()[map
            .nearest_lane(pos, LaneKind::Driving, Some(40.0))
            .unwrap()];
        let (start, _, dir) = lane.points.project_segment_dir(pos);
        let spacing = VehicleKind::Car.width() + 0.5;
        [-4, -3, -2, -1, 1, 2, 3, 4]
            .map(|offset| Transform::new_dir(start + dir * (spacing * offset as f32), dir))
    };
    for pose in poses {
        spawn_driving_vehicle(&mut ctx.g, VehicleKind::Car, pose).unwrap();
    }
    let cars = [pos, pos + pad.outward.z0() * 5.0].map(|pos| {
        spawn_driving_vehicle(
            &mut ctx.g,
            VehicleKind::Car,
            Transform::new_dir(pos, Vec3::X),
        )
        .unwrap()
    });
    let preview = ctx.g.preview_surface_lot(lot, true).unwrap();
    assert!(cars
        .iter()
        .all(|car| preview.clearance.moving_cars.contains(car)));
    ctx.g.apply_commands([&WorldCommand::MapForceParkingLot {
        draft: lot,
        quote: preview.quote,
    }]);
    assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
    let [a, b] = cars.map(|car| ctx.g.world().vehicles[car].trans.pos);
    assert!(!pad.contains(a) && !pad.contains(b));
    assert!(a.distance2(b) >= VehicleKind::Car.width().powi(2));
}

#[test]
fn lots_ux_roundabout_force_clears_a_vacant_building_at_the_minimum_radius() {
    use crate::map::{BuildingKind, RoundaboutPolicy};
    use geom::OBB;
    use prototypes::BuildingGen;

    let mut ctx = TestCtx::new();
    let center = vec3(250.0, 300.0, 0.0);
    for end in [
        vec3(410.0, 300.0, 0.0),
        vec3(250.0, 470.0, 0.0),
        vec3(100.0, 300.0, 0.0),
        vec3(250.0, 150.0, 0.0),
    ] {
        ctx.build_roads(&[center, end]);
    }
    let (inter, mut turn, light) = {
        let map = ctx.g.map();
        let junction = map
            .intersections()
            .values()
            .find(|joint| joint.pos.xy() == center.xy())
            .unwrap();
        assert_eq!(junction.roads.len(), 4);
        (junction.id, junction.turn_policy, junction.light_policy)
    };
    let house = ctx
        .g
        .map_mut()
        .build_special_building(
            &OBB::new(vec2(262.0, 312.0), geom::Vec2::X, 4.0, 4.0),
            BuildingKind::House,
            BuildingGen::NoWalkway {
                door_pos: geom::Vec2::ZERO,
            },
            None,
            None,
        )
        .unwrap();
    ctx.g
        .write::<crate::map_dynamic::BuildingInfos>()
        .insert(house);
    turn.roundabout = Some(RoundaboutPolicy {
        radius: RoundaboutPolicy::min_radius(4).unwrap(),
    });
    let convert = |force, quote| WorldCommand::MapConvertRoundabout {
        inter,
        turn,
        light,
        force,
        quote,
    };
    assert!(matches!(
        convert(false, None).preview(&ctx.g),
        Err(Rejection::BuildingOverlap)
    ));
    let legacy = WorldCommand::MapUpdateIntersectionPolicy { inter, turn, light };
    ctx.g.apply_commands([&legacy]);
    assert_eq!(
        ctx.g.read::<CommandOutcomes>().rejections_for(0),
        [("MapUpdateIntersectionPolicy", Rejection::BuildingOverlap)]
    );
    assert!(!ctx.g.map().get(inter).unwrap().is_roundabout());
    let preview = convert(true, None).preview(&ctx.g).unwrap();
    assert!(preview.clearance.buildings.contains(&house));
    assert!(preview.cost > prototypes::Money::ZERO);
    let rings = &preview
        .junction_placement
        .as_ref()
        .unwrap()
        .topology
        .junctions;
    let radius = rings
        .iter()
        .find(|joint| joint.existing == Some(inter))
        .unwrap()
        .roundabout_radius
        .unwrap();
    let revision = ctx.g.map().road_preview_revision();
    let arm = ctx.g.map().get(inter).unwrap().roads[0];
    ctx.g
        .map_mut()
        .active_service_frontages
        .insert((arm, house, 0));
    let apply = convert(true, preview.roundabout_quote);
    ctx.g.apply_commands([&apply]);
    assert_eq!(
        ctx.g.read::<CommandOutcomes>().rejections_for(0),
        [("MapUpdateIntersectionPolicy", Rejection::BusyConflict)],
    );
    assert!(matches!(
        convert(true, None).preview(&ctx.g),
        Err(Rejection::BusyConflict)
    ));
    ctx.g
        .map_mut()
        .active_service_frontages
        .remove(&(arm, house, 0));
    assert_eq!(ctx.g.map().road_preview_revision(), revision);
    assert_eq!(
        convert(true, None)
            .preview(&ctx.g)
            .unwrap()
            .roundabout_quote,
        preview.roundabout_quote
    );
    ctx.g.apply_commands([&apply]);
    assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
    assert!(ctx.g.map().get(house).is_none());
    assert_eq!(
        ctx.g
            .map()
            .get(inter)
            .unwrap()
            .roundabout_geometry()
            .unwrap()
            .radius,
        radius
    );
    let restored: crate::Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
    assert_eq!(ctx.g.hashes(), restored.hashes());
}

#[test]
fn lots_ux_surface_lots_on_50_to_300_meter_curves() {
    use crate::map::import::{ImportedCity, ImportedJunction, ImportedLink};
    use crate::map::{LandMode, LightPolicy};
    use crate::{MapPreset, NewGameOptions, Simulation};

    super::init_test_simulation();
    for radius in [50.0, 100.0, 300.0] {
        let center = vec2(300.0, 350.0);
        let points: Vec<_> = (0..=96)
            .map(|i| {
                let angle = std::f32::consts::FRAC_PI_3 * (i as f32 / 48.0 - 1.0);
                center + vec2(angle.cos(), angle.sin()) * radius
            })
            .collect();
        let junctions = [points[0], points[96]]
            .into_iter()
            .enumerate()
            .map(|(id, position)| ImportedJunction {
                id,
                position,
                roundabout_radius: None,
                light_policy: LightPolicy::Auto,
            })
            .collect();
        let city = ImportedCity {
            junctions,
            links: vec![ImportedLink {
                source_way_ids: vec![1],
                from: 0,
                to: 1,
                points,
                pattern: LanePatternBuilder::new().build(),
                frontage: false,
            }],
            ..Default::default()
        };
        let (sim, network) = Simulation::from_imported_city(
            &city,
            &NewGameOptions {
                preset: MapPreset::Flat,
                land_mode: LandMode::Unrestricted,
                terrain_chunks: NewGameOptions::MIN_TERRAIN_CHUNKS,
                ..NewGameOptions::default()
            },
        )
        .unwrap();
        let street = network.roads[&0];
        let map = sim.map();
        let station = (map.roads()[street].length() * 50.0).round() as u32;
        let anchors = [RoadSide::Right, RoadSide::Left]
            .map(|side| map.pick_curb(street, side, station).unwrap());
        drop(map);
        for at in anchors {
            for (width, depth) in [(2, 2), (4, 4), (6, 8)] {
                let frame = LotFrame::CurbGrid {
                    at,
                    depth_blocks: depth,
                };
                let draft = draft(frame, width, &[at]);
                assert!(
                    sim.quote_surface_lot(draft).is_ok(),
                    "{radius} m, {:?}, {width} x {depth}: {:?}",
                    at.side,
                    sim.quote_surface_lot(draft)
                );
            }
        }
    }
}

#[test]
fn int015h_force_lot_without_clearance_can_be_undone_and_redone() {
    let mut ctx = straight_street();
    let at = curb(&ctx.g.map(), 262.0, 115.0);
    let draft = draft(LotFrame::Curb(at), 2, &[at]);
    let preview = ctx.g.preview_surface_lot(draft, true).unwrap();
    let mut batch =
        crate::world_command::WorldCommands::from(vec![WorldCommand::MapForceParkingLot {
            draft,
            quote: preview.quote,
        }]);
    batch.track_construction(&ctx.g);
    ctx.g.apply_commands(batch.iter());
    let lot = ctx
        .g
        .read::<CommandOutcomes>()
        .parking_lot(0)
        .unwrap()
        .unwrap();
    let building = ctx.g.map().parking_lot_building(lot).unwrap();
    ctx.g.apply_commands([&WorldCommand::UndoConstruction]);
    assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
    assert!(ctx.g.map().get(building).is_none());
    assert!(ctx.g.building_parking(building).is_none());
    ctx.g.apply_commands([&WorldCommand::RedoConstruction]);
    assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
    assert!(ctx.g.building_parking(building).is_some());
}
