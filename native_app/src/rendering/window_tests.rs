use super::*;
use geom::vec2;
use scenarios::builders::{grid_city, place_company};
use scenarios::ScenarioCtx;
use simulation::map::{BuildingID, Density, ZoneCell, ZoneKind};
use simulation::map_dynamic::{electricity_flow_system, BuildingInfos};
use simulation::souls::goods_company::company_soul;
use simulation::{CompanyID, HumanID, SimulationOptions, SoulID};
use std::collections::BTreeSet;

fn city(size: u16) -> ScenarioCtx {
    scenarios::ensure_repo_root_cwd();
    crate::init::init();
    let mut ctx = ScenarioCtx::new(SimulationOptions {
        terrain_size: 2,
        save_replay: false,
        ..SimulationOptions::LEGACY
    });
    ctx.sim = Simulation::new_authored_flat(size, 0).unwrap();
    ctx
}

fn staff(sim: &mut Simulation, company: CompanyID, count: usize) {
    sim.world_mut_unchecked().companies[company].workers.0 = vec![HumanID::default(); count];
    let (world, resources) = sim.unrestricted_world_res().unwrap();
    electricity_flow_system(world, resources);
}

fn open(sim: &mut Simulation, building: BuildingID) -> CompanyID {
    if let Some(SoulID::GoodsCompany(owner)) = sim.read::<BuildingInfos>().owner(building) {
        return owner;
    }
    let proto = sim.map().buildings()[building]
        .kind
        .as_goods_company()
        .unwrap();
    let Some(SoulID::GoodsCompany(company)) = company_soul(sim, building, proto) else {
        panic!("missing operator");
    };
    company
}

fn homes(sim: &mut Simulation, limit: usize) -> Vec<BuildingID> {
    let lots = sim.map().lots().keys().collect::<Vec<_>>();
    let zone = ZoneCell {
        kind: ZoneKind::Residential,
        density: Density::Low,
    };
    lots.into_iter()
        .filter_map(|lot| {
            sim.place_zoned_growable(lot, zone)
                .ok()
                .map(|site| site.building)
        })
        .take(limit)
        .collect()
}

#[test]
fn night_windows_capture_blackout_recovery_and_staffing_without_geometry() {
    let mut ctx = city(9);
    // The bakery must not get refreshed just because the plant changed staffing.
    grid_city(&mut ctx, vec2(240.0, 760.0), 2, 2, 420.0);
    let plant = place_company(&mut ctx, "coal-power-plant", vec2(440.0, 630.0)).unwrap();
    let shop = place_company(&mut ctx, "bakery", vec2(440.0, 1260.0)).unwrap();
    let home = homes(&mut ctx.sim, 1)[0];
    // An independent network in a different render chunk must stay lit.
    grid_city(&mut ctx, vec2(1280.0, 240.0), 2, 2, 420.0);
    let other = place_company(&mut ctx, "coal-power-plant", vec2(1480.0, 110.0)).unwrap();
    let sim = &mut ctx.sim;
    let other_generator = open(sim, other);
    staff(sim, other_generator, 10);
    let generator = open(sim, plant);
    let employer = open(sim, shop);
    staff(sim, generator, 10);
    staff(sim, employer, 1);
    let chunk = |id| SubscriberChunkID::new(sim.map().buildings()[id].obb.center());
    let plant_chunk = chunk(plant);
    let shop_chunk = chunk(shop);
    assert_ne!(plant_chunk, shop_chunk);
    let grid = sim.map().electricity.net_id(plant).unwrap();
    assert_eq!(sim.map().electricity.net_id(shop), Some(grid));
    let geometry = sim.map().subscribers.geometry_revision();
    let mut cache = SnapshotSource::default();
    let mut capture = |sim: &Simulation, expected, residential, commercial, dirty: &[_]| {
        assert_eq!(cache.capture_map(sim, 1, false), expected);
        let input = cache.pending_map.take().unwrap();
        assert_eq!(input.source.occupancy(other), 0.5);
        assert_eq!(input.source.occupancy(home), residential);
        assert_eq!(input.source.occupancy(shop), commercial);
        if expected > 1 {
            assert!(!input.full_refresh);
            assert_eq!(input.affected_chunks.len(), dirty.len());
            for chunk in dirty {
                assert_eq!(
                    input.affected_chunks[chunk].bits(),
                    UpdateType::Building.bits()
                );
            }
        }
        assert_eq!(cache.capture_map(sim, 1, false), expected);
        assert!(cache.pending_map.is_none());
        input.source
    };
    let both = [plant_chunk, shop_chunk];
    let pinned = capture(sim, 1, 1.0, 0.5, &[]);
    staff(sim, generator, 0);
    capture(sim, 2, 0.0, 0.0, &both);
    assert_eq!(pinned.occupancy(home), 1.0);
    assert_eq!(pinned.occupancy(shop), 0.5);
    staff(sim, generator, 10);
    capture(sim, 3, 1.0, 0.5, &both);
    staff(sim, employer, 0);
    capture(sim, 4, 1.0, 0.0, &[shop_chunk]);
    staff(sim, employer, 1);
    capture(sim, 5, 1.0, 0.5, &[shop_chunk]);
    staff(sim, employer, 2);
    assert_eq!(cache.capture_map(sim, 1, false), 5);
    assert!(cache.pending_map.is_none());
    assert_eq!(sim.map().subscribers.geometry_revision(), geometry);
    let key = SubscriberChunkID::new(sim.map().buildings()[other].obb.center());
    sim.write::<Map>()
        .subscribers
        .dispatch_chunk(UpdateType::Water, key);
    assert_eq!(cache.capture_map(sim, 1, false), 6);
    let water = cache.pending_map.take().unwrap();
    assert_eq!(water.affected_chunks[&key].bits(), UpdateType::Water.bits());
    assert_eq!(water.source.occupancy(home), 1.0);
    assert_eq!(water.source.occupancy(shop), 0.5);
    assert_eq!(water.source.occupancy(other), 0.5);
}

#[test]
fn polish17_street_lamps_follow_the_power() {
    use crate::rendering::map_rendering::LampsRender;
    let mut ctx = city(9);
    grid_city(&mut ctx, vec2(240.0, 760.0), 2, 2, 420.0);
    let plant = place_company(&mut ctx, "coal-power-plant", vec2(440.0, 630.0)).unwrap();
    let shop = place_company(&mut ctx, "bakery", vec2(440.0, 1260.0)).unwrap();
    // Streets without a consumer are not part of the dark grid.
    grid_city(&mut ctx, vec2(1280.0, 240.0), 2, 2, 420.0);
    let sim = &mut ctx.sim;
    let generator = open(sim, plant);
    let employer = open(sim, shop);
    staff(sim, employer, 1);
    staff(sim, generator, 10);

    let grid = sim.map().electricity.net_id(plant).unwrap();
    let mut chunks = [BTreeSet::new(), BTreeSet::new()];
    for (id, road) in sim.map().roads() {
        let own = sim.map().electricity.net_id(id) == Some(grid);
        let mid =
            SubscriberChunkID::new(simulation::map::CanonicalPosition::canonical_position(road));
        chunks[usize::from(!own)].insert(mid);
    }
    let [dark, lit] = chunks;
    assert!(dark.is_disjoint(&lit) && !lit.is_empty());
    let lights = |map: &RenderMap, chunks: &BTreeSet<SubscriberChunkID>| {
        let mut lamps = LampsRender::new();
        for &chunk in chunks {
            lamps.stage_chunk(map, chunk);
        }
        lamps.staged_lights()
    };

    let mut cache = SnapshotSource::default();
    cache.capture_map(sim, 1, false);
    let before = cache.pending_map.take().unwrap().source;
    let (all, others) = (lights(&before, &dark), lights(&before, &lit));
    assert!(all > 0 && others > 0);

    staff(sim, generator, 0);
    cache.capture_map(sim, 1, false);
    let input = cache.pending_map.take().unwrap();
    assert!(!input.full_refresh);
    for chunk in &dark {
        assert!(input.affected_chunks[chunk].contains(UpdateType::Building));
    }
    assert!(lit
        .iter()
        .all(|chunk| !input.affected_chunks.contains_key(chunk)));
    assert_eq!(lights(&input.source, &dark), 0);
    assert_eq!(lights(&input.source, &lit), others);
    assert_eq!(lights(&before, &dark), all);

    staff(sim, generator, 10);
    cache.capture_map(sim, 1, false);
    let after = cache.pending_map.take().unwrap().source;
    assert_eq!(lights(&after, &dark), all);

    // The dark network goes away with its only consumer: no blackout ends, but the lamps
    // must not stay off.
    staff(sim, generator, 0);
    cache.capture_map(sim, 1, false);
    cache.pending_map = None;
    sim.write::<Map>().remove_building(shop).unwrap();
    let (world, resources) = sim.unrestricted_world_res().unwrap();
    electricity_flow_system(world, resources);
    cache.capture_map(sim, 1, false);
    let input = cache.pending_map.take().unwrap();
    for chunk in &dark {
        assert!(input.affected_chunks.contains_key(chunk));
    }
    assert_eq!(lights(&input.source, &dark), all);
}

#[test]
#[ignore = "large city capture cost measurement"]
fn night_windows_large_city_capture_cost() {
    let mut ctx = city(16);
    grid_city(&mut ctx, vec2(220.0, 220.0), 15, 15, 210.0);
    let plant = place_company(&mut ctx, "coal-power-plant", vec2(325.0, 110.0)).unwrap();
    let sim = &mut ctx.sim;
    let generator = open(sim, plant);
    let residences = homes(sim, 2000);
    assert!(residences.len() >= 1000, "{}", residences.len());
    staff(sim, generator, 10);
    let mut cache = SnapshotSource::default();
    cache.capture_map(sim, 1, false);
    let pinned = cache.pending_map.take().unwrap().source;
    let lit = residences
        .iter()
        .filter(|&&id| pinned.occupancy(id) > 0.0)
        .count();
    assert_eq!(lit, residences.len());
    for kind in [UpdateType::empty(), UpdateType::Water, UpdateType::Building] {
        let start = Instant::now();
        for _ in 0..100 {
            if !kind.is_empty() {
                sim.write::<Map>()
                    .subscribers
                    .dispatch_chunk(kind, SubscriberChunkID::new_i16(0, 0));
            }
            cache.capture_map(sim, 1, false);
            let input = cache.pending_map.take();
            assert_eq!(input.is_none(), kind.is_empty());
            std::hint::black_box(input);
        }
        eprintln!(
            "night_windows: {} buildings, {lit} homes, {kind:?} {:?}/capture",
            sim.map().buildings().len(),
            start.elapsed() / 100
        );
    }
}
