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
            // Bound diagonal pieces to a child's width on the shorter axis.
            // A kilometre-long diagonal must not dirty its entire bounding box.
            for pair in road.points.as_slice().windows(2) {
                let a = pair[0].xy();
                let delta = pair[1].xy() - a;
                let width = delta.x.abs().min(delta.y.abs());
                let n = (width / super::yard::YardChunk::SIZE_F32).ceil().max(1.) as usize;
                let point = |i| a + delta * (i as f32 / n as f32);
                for i in 0..n {
                    let segment = geom::Segment::new(point(i), point(i + 1));
                    dirty.push(segment.bbox().expand(road.width * 0.5));
                }
            }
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

/// Construction can remove trees without changing any terrain heights.
pub(super) fn tree_regions(
    before: &RenderMap,
    after: &RenderMap,
    chunk: SubscriberChunkID,
    dirty: &mut Vec<AABB>,
) {
    use simulation::map::infill::voids::ExistingTree;
    let bounds = chunk.bbox();
    for (a, b) in [(before, after), (after, before)] {
        let trees = &a.environment().trees;
        for (id, _) in trees.query_aabb(bounds.ll, bounds.ur) {
            let Some((_, tree)) = trees.get(id) else {
                continue;
            };
            let pos = tree.pos;
            let size = tree.size;
            if !b
                .environment()
                .trees
                .get(id)
                .is_some_and(|(_, other)| other.pos == pos && other.size == size)
            {
                dirty.push(AABB::new_ll_ur(pos, pos).expand(ExistingTree { pos, size }.radius()));
            }
        }
    }
}

/// Only the shell ground faces, walks and driveways participate in yard
/// clipping. Compare their actual footprints, including removed obstacles.
pub(super) fn yard_regions(
    before: &RenderMap,
    after: &RenderMap,
    chunk: SubscriberChunkID,
    kinds: simulation::map::UpdateType,
    dirty: &mut Vec<AABB>,
) {
    use simulation::map::{TerrainChunkID, UpdateType, TERRAIN_CHUNK_RESOLUTION};
    // The foundation cut depends on the ground at its corners.
    if kinds.intersects(UpdateType::Building | UpdateType::Terrain) {
        let ids: BTreeSet<_> = [before, after]
            .into_iter()
            .flat_map(|map| map.spatial_map().building_candidates(chunk.bbox()))
            .collect();
        for id in ids {
            let [old, new] = [before, after]
                .map(|map| super::yard::building_exclusions(map, id).collect::<Vec<_>>());
            if old != new {
                for polygon in old.into_iter().chain(new) {
                    if !polygon.is_empty() {
                        dirty.push(geom::Polygon(polygon).bbox());
                    }
                }
            }
        }
    }
    if !kinds.intersects(UpdateType::Water | UpdateType::Terrain) {
        return;
    }
    let pitch = TerrainChunkID::SIZE_F32 / TERRAIN_CHUNK_RESOLUTION as f32;
    for tile in chunk.convert::<5>() {
        let envs = [before.environment(), after.environment()];
        if kinds.contains(UpdateType::Water) {
            let [old, new] = envs.map(|env| {
                env.water_tiles(tile)
                    .map(|w| w.tile)
                    .collect::<BTreeSet<_>>()
            });
            for wet in old.symmetric_difference(&new) {
                dirty.push(AABB::new_ll_size(wet.corner(), geom::Vec2::splat(pitch)));
            }
        }
        if kinds.contains(UpdateType::Terrain) {
            let [Some(a), Some(b)] = envs.map(|env| env.get_chunk(tile)) else {
                continue;
            };
            for y in 0..TERRAIN_CHUNK_RESOLUTION {
                for x in 0..TERRAIN_CHUNK_RESOLUTION {
                    if a.height_idx(x, y) != b.height_idx(x, y) {
                        // Each changed node affects the four adjoining base cells.
                        let p = tile.corner() + geom::Vec2::new(x as f32, y as f32) * pitch;
                        dirty.push(AABB::new_ll_ur(p, p).expand(pitch));
                    }
                }
            }
        }
    }
}
