//! An imported ring smaller than the road tool would build for its arms (the one
//! ring in the Lesce Town import is 7.9 m round four arms and locks under
//! traffic) is an ordinary junction; one of the policy size stays a ring.

use geom::{vec2, Vec2};
use simulation::map::import::{ImportedCity, ImportedJunction, ImportedLink};
use simulation::map::{LanePatternBuilder, LightPolicy, LotLayout};
use simulation::{MapPreset, NewGameOptions, Simulation};

fn star(radius: f32, length: f32) -> ImportedCity {
    let junction = |id: usize, position: Vec2, roundabout_radius| ImportedJunction {
        id,
        position,
        roundabout_radius,
        light_policy: LightPolicy::default(),
    };
    let mut city = ImportedCity::default();
    city.junctions.push(junction(0, vec2(0.0, 0.0), Some(radius)));
    for arm in 0..4 {
        let angle = arm as f32 * std::f32::consts::FRAC_PI_2;
        let dir = vec2(angle.cos(), angle.sin());
        city.junctions.push(junction(arm + 1, dir * length, None));
        city.links.push(ImportedLink {
            source_way_ids: vec![arm as u64 + 1],
            from: 0,
            to: arm + 1,
            points: vec![Vec2::ZERO, dir * length],
            pattern: LanePatternBuilder::new().build(),
            frontage: false,
        });
    }
    city
}

fn import(radius: f32, length: f32) -> (bool, bool) {
    scenarios::ensure_repo_root_cwd();
    simulation::init::init();
    let options = NewGameOptions {
        preset: MapPreset::Flat,
        seed: 42,
        terrain_chunks: 16,
        lot_layout: LotLayout::Varied,
        ..NewGameOptions::default()
    };
    let (sim, network) = Simulation::from_imported_city(&star(radius, length), &options).unwrap();
    let map = sim.map();
    let center = network.junctions[&0];
    let junction = &map.intersections()[center];
    assert_eq!(junction.roads.len(), 4);
    (
        junction.is_roundabout(),
        junction.roundabout_geometry().is_some(),
    )
}

#[test]
fn an_imported_ring_below_the_policy_minimum_is_an_ordinary_junction() {
    // Asked for at 12 m round four arms, where the road tool asks 16 m.
    assert_eq!(import(12.0, 120.0), (false, false));
}

#[test]
fn an_imported_ring_clipped_below_the_policy_minimum_is_an_ordinary_junction() {
    // 20 m asked for, but the short roads leave less (Lesce Town: 7.9 m).
    assert_eq!(import(20.0, 34.0), (false, false));
}

#[test]
fn an_imported_ring_of_the_policy_size_stays_a_ring() {
    assert_eq!(import(16.0, 120.0), (true, true));
    assert_eq!(import(20.0, 120.0), (true, true));
}
