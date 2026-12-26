//! Ground decorations can be far from a road's journaled first point.
//! Compare the two pinned maps while staging, before either can be dropped.
use geom::{Shape, AABB};
use simulation::map::{ProjectFilter, ProjectKind, RenderMap, SubscriberChunkID};
use std::collections::BTreeSet;

pub(super) fn road_regions(
    before: &RenderMap,
    after: &RenderMap,
    chunk: SubscriberChunkID,
    dirty: &mut Vec<AABB>,
) {
    let mut roads = BTreeSet::new();
    let mut junctions = BTreeSet::new();
    for map in [before, after] {
        roads.extend(map.spatial_map().road_candidates(chunk.bbox()));
        for obj in map.spatial_map().query(chunk.bbox(), ProjectFilter::INTER) {
            if let ProjectKind::Intersection(id) = obj {
                junctions.insert(id);
            }
        }
    }
    for id in roads {
        let old = before.roads().get(id);
        let new = after.roads().get(id);
        for road in old.into_iter().chain(new) {
            junctions.extend([road.src, road.dst]);
        }
        if let (Some(a), Some(b)) = (old, new) {
            if a.width == b.width
                && a.src == b.src
                && a.dst == b.dst
                && (a.points.shares_points(&b.points) || a.points.as_slice() == b.points.as_slice())
            {
                continue;
            }
        }
        // Keep the extents separate: moving a road must not blank the intervening city.
        for road in old.into_iter().chain(new) {
            dirty.push(road.boldline().bbox());
        }
    }
    for id in junctions {
        let old = before.junction_deck(id);
        let new = after.junction_deck(id);
        if old.0 != new.0 {
            for deck in [old, new] {
                if !deck.0.is_empty() {
                    dirty.push(deck.bbox());
                }
            }
        }
        let circles =
            [before, after].map(|map| map.intersections().get(id).map(|i| i.bcircle().bbox()));
        if circles[0] != circles[1] {
            dirty.extend(circles.into_iter().flatten());
        }
    }
}

#[test]
fn ground_regions_include_both_ends_on_road_addition_and_deletion() {
    use geom::{vec3, Vec2};
    use simulation::map::{LanePatternBuilder, Map};
    scenarios::ensure_repo_root_cwd();
    simulation::init::init();
    let sim = simulation::Simulation::new_authored_flat(4, 0).unwrap();
    let empty = sim.map().render_snapshot();
    let start = vec3(992., 120., 0.);
    let end = vec3(1456., 120., 0.);
    {
        let mut map = sim.write::<Map>();
        let a = map.project(start, 0., ProjectFilter::ALL);
        let b = map.project(end, 0., ProjectFilter::ALL);
        map.make_connection(a, b, None, &LanePatternBuilder::default().build());
    }
    let built = sim.map().render_snapshot();
    assert_eq!(built.roads().len(), 1);
    for (before, after) in [(&empty, &built), (&built, &empty)] {
        let mut areas = Vec::new();
        road_regions(
            before,
            after,
            SubscriberChunkID::new(start.xy()),
            &mut areas,
        );
        assert!(areas
            .iter()
            .any(|area| area.contains(Vec2::new(1360., 120.))));
        assert!(!areas
            .iter()
            .any(|area| area.contains(Vec2::new(1360., 620.))));
    }
}
