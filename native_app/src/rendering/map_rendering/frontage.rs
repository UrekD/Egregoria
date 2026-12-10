use crate::rendering::building_models::{road_reach, FrontageSegment, EDGE_TOUCH_MARGIN_M};
use flat_spatial::AABBGrid;
use geom::{Intersect, PolyLine3, Segment, SegmentBounds, Shape, AABB};
use simulation::map::{CanonicalPosition, RenderMap, Road, SubscriberChunkID, UpdateType};
use slotmapd::Key;
use std::collections::BTreeMap;

/// Include the buildings near both versions of a changed road. Road mesh updates are
/// journaled by the road's canonical chunk, which can be far from some of its frontages.
pub(crate) fn dirty_frontages(
    before: &RenderMap,
    after: &RenderMap,
    dirty: &mut BTreeMap<SubscriberChunkID, UpdateType>,
) {
    if !dirty.values().any(|kinds| kinds.contains(UpdateType::Road)) {
        return;
    }
    let mut dirty_road = |road: &Road| {
        let reach = road_reach(road.width);
        for pair in road.points().array_windows::<2>() {
            let line = Segment::new(pair[0].xy(), pair[1].xy());
            for id in after
                .spatial_map()
                .building_candidates(line.bbox().expand(reach))
            {
                let building = &after.buildings()[id];
                if line.intersects(&building.obb.bbox().expand(reach)) {
                    let chunk = SubscriberChunkID::new(building.canonical_position());
                    *dirty.entry(chunk).or_insert(UpdateType::empty()) |= UpdateType::Building;
                }
            }
        }
    };
    for (id, old) in before.roads().iter() {
        let Some(new) = after.roads().get(id) else {
            dirty_road(old);
            continue;
        };
        let old_points = old.points();
        let new_points = new.points();
        if old.width != new.width
            || (!old_points.shares_points(new_points)
                && (old_points.len() != new_points.len()
                    || old_points
                        .iter()
                        .zip(new_points.iter())
                        .any(|(a, b)| a.xy() != b.xy())))
        {
            dirty_road(old);
            dirty_road(new);
        }
    }
    for (id, road) in after.roads().iter() {
        if !before.roads().contains_key(id) {
            dirty_road(road);
        }
    }
}

/// A chunk's nearby centre-line segments. The polyline's existing bounds skip remote
/// ranges once, then the grid shares the remaining segments between all building picks.
pub(super) struct FrontageRoads(AABBGrid<FrontageSegment, AABB>);

impl FrontageRoads {
    pub(super) fn new(map: &RenderMap, bounds: AABB) -> Self {
        let mut roads = Self(AABBGrid::new(32));
        for id in map
            .spatial_map()
            .road_candidates(bounds.expand(EDGE_TOUCH_MARGIN_M))
        {
            let road = &map.roads()[id];
            roads.insert(id.data().as_ffi(), road.width, road.points(), bounds);
        }
        roads
    }

    fn insert(&mut self, road: u64, width: f32, points: &PolyLine3, bounds: AABB) {
        let reach = road_reach(width);
        let query = bounds.expand(reach);
        let mut add = |index, line: Segment| {
            let envelope = line.bbox().expand(reach);
            if bounds.intersects(&envelope) {
                let envelope =
                    AABB::new_ll_ur(envelope.ll.max(bounds.ll), envelope.ur.min(bounds.ur));
                self.0.insert(
                    envelope,
                    FrontageSegment {
                        road,
                        index,
                        reach,
                        line,
                    },
                );
            }
        };
        if let Some(tree) = points.segment_bounds() {
            visit_segments(points, tree, query, tree.root_level(), 0, &mut add);
        } else {
            visit_range(points, 0, points.len().saturating_sub(1), &mut add);
        }
    }

    pub(super) fn query(&self, bounds: AABB, segments: &mut Vec<FrontageSegment>) {
        segments.clear();
        segments.extend(self.0.query(bounds).map(|(_, _, segment)| *segment));
        segments.sort_unstable_by_key(|segment| (segment.road, segment.index));
    }
}

fn visit_segments(
    points: &PolyLine3,
    tree: &SegmentBounds,
    query: AABB,
    level: usize,
    index: usize,
    visit: &mut impl FnMut(usize, Segment),
) {
    let Some(bounds) = tree.get(level, index) else {
        return;
    };
    if !query.intersects(&AABB::new_ll_ur(bounds.ll.xy(), bounds.ur.xy())) {
        return;
    }
    if level == 0 {
        let start = index * SegmentBounds::LEAF_SEGMENTS;
        let end = (start + SegmentBounds::LEAF_SEGMENTS).min(points.len() - 1);
        visit_range(points, start, end, visit);
    } else {
        visit_segments(points, tree, query, level - 1, index * 2, visit);
        visit_segments(points, tree, query, level - 1, index * 2 + 1, visit);
    }
}

fn visit_range(
    points: &PolyLine3,
    start: usize,
    end: usize,
    visit: &mut impl FnMut(usize, Segment),
) {
    for index in start..end {
        let points = points.as_slice();
        visit(
            index,
            Segment::new(points[index].xy(), points[index + 1].xy()),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rendering::building_models::site_info_from_segments;
    use geom::{vec2, Vec2, OBB};

    #[test]
    fn frontage_reaches_the_centerline_of_a_wide_road() {
        let lot = OBB::new(Vec2::ZERO, Vec2::Y, 20.0, 20.0);
        let points = PolyLine3::new(vec![vec2(-50.0, -28.75).z0(), vec2(50.0, -28.75).z0()]);
        let mut roads = FrontageRoads(AABBGrid::new(32));
        roads.insert(1, 35.5, &points, lot.bbox());
        roads.insert(2, 20.0, &points, lot.bbox());
        let mut segments = Vec::new();
        roads.query(lot.bbox(), &mut segments);
        assert_eq!(
            site_info_from_segments(&lot, &segments).front_roads,
            vec![1]
        );
    }

    #[test]
    fn long_roads_only_visit_nearby_segment_ranges() {
        let lot = OBB::new(Vec2::ZERO, Vec2::Y, 20.0, 20.0);
        let points = PolyLine3::new((-2000..=2000).map(|x| vec2(x as f32, -13.0).z0()).collect());
        let tree = points.segment_bounds().unwrap();
        let mut visited = 0;
        visit_segments(
            &points,
            tree,
            lot.bbox().expand(4.5),
            tree.root_level(),
            0,
            &mut |_, _| {
                visited += 1;
            },
        );
        assert!((20..50).contains(&visited), "{visited} segment visits");
        let mut roads = FrontageRoads(AABBGrid::new(32));
        roads.insert(1, 6.0, &points, lot.bbox());
        let mut segments = Vec::new();
        roads.query(lot.bbox(), &mut segments);
        assert_eq!(
            site_info_from_segments(&lot, &segments).front_roads,
            vec![1]
        );
    }
}
