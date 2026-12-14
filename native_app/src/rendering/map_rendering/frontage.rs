use crate::rendering::building_models::{road_reach, FrontageSegment, EDGE_TOUCH_MARGIN_M};
use flat_spatial::AABBGrid;
use geom::{Intersect, PolyLine3, Segment, SegmentBounds, Shape, AABB};
use simulation::map::{
    BuildingCandidateCursor, CanonicalPosition, RenderMap, Road, RoadID, SpatialMap,
    SubscriberChunkID, UpdateType,
};
use slotmapd::Key;
use std::collections::BTreeMap;
use std::sync::Arc;
use std::task::Poll;

/// Includes frontages near both versions of a changed road. The road's journaled
/// canonical chunk can be far from some of them.
pub(super) struct FrontageInvalidation {
    before: Arc<RenderMap>,
    scanning_additions: bool,
    road: Option<RoadID>,
    work: Option<RoadWork>,
}

enum RoadWork {
    ComparePoints(usize),
    MarkSegments {
        old: bool,
        index: usize,
        segment: Option<SegmentInvalidation>,
    },
}

impl RoadWork {
    fn mark_segments(old: bool) -> Self {
        Self::MarkSegments {
            old,
            index: 0,
            segment: None,
        }
    }
}

impl FrontageInvalidation {
    pub(super) fn new(before: Arc<RenderMap>) -> Self {
        Self {
            before,
            scanning_additions: false,
            road: None,
            work: None,
        }
    }

    pub(super) fn resume(
        &mut self,
        after: &RenderMap,
        dirty: &mut BTreeMap<SubscriberChunkID, UpdateType>,
        can_continue: &mut impl FnMut() -> bool,
    ) -> bool {
        loop {
            if let Some(work) = &mut self.work {
                let id = self.road.unwrap();
                self.work = match work {
                    RoadWork::ComparePoints(start) => {
                        if !can_continue() {
                            return false;
                        }
                        let old = self.before.roads()[id].points().as_slice();
                        let new = after.roads()[id].points().as_slice();
                        let start = *start;
                        let end = (start + 32).min(old.len());
                        if old[start..end]
                            .iter()
                            .zip(&new[start..end])
                            .any(|(a, b)| a.xy() != b.xy())
                        {
                            Some(RoadWork::mark_segments(true))
                        } else {
                            (end < old.len()).then_some(RoadWork::ComparePoints(end))
                        }
                    }
                    RoadWork::MarkSegments {
                        old,
                        index,
                        segment,
                    } => {
                        if segment.is_none() {
                            if !can_continue() {
                                return false;
                            }
                            let road = if *old {
                                &self.before.roads()[id]
                            } else {
                                &after.roads()[id]
                            };
                            *segment = SegmentInvalidation::new(road, *index, after.spatial_map());
                        }
                        if let Some(scan) = segment {
                            if !scan.resume(after, dirty, can_continue) {
                                return false;
                            }
                            *segment = None;
                            *index += 1;
                            continue;
                        }
                        (*old && after.roads().contains_key(id))
                            .then(|| RoadWork::mark_segments(false))
                    }
                };
                continue;
            }

            if !can_continue() {
                return false;
            }
            let map = if self.scanning_additions {
                after
            } else {
                &self.before
            };
            self.road = map.spatial_map().next_road(self.road);
            let Some(id) = self.road else {
                if self.scanning_additions {
                    return true;
                }
                self.scanning_additions = true;
                continue;
            };
            self.work = if self.scanning_additions {
                (!self.before.roads().contains_key(id)).then(|| RoadWork::mark_segments(false))
            } else {
                let old = &self.before.roads()[id];
                match after.roads().get(id) {
                    None => Some(RoadWork::mark_segments(true)),
                    Some(new)
                        if old.width != new.width || old.points().len() != new.points().len() =>
                    {
                        Some(RoadWork::mark_segments(true))
                    }
                    Some(new) if !old.points().shares_points(new.points()) => {
                        Some(RoadWork::ComparePoints(0))
                    }
                    _ => None,
                }
            };
        }
    }
}

struct SegmentInvalidation {
    line: Segment,
    reach: f32,
    candidates: BuildingCandidateCursor,
}

impl SegmentInvalidation {
    fn new(road: &Road, index: usize, spatial: &SpatialMap) -> Option<Self> {
        let pair = road.points().as_slice().get(index..index + 2)?;
        let reach = road_reach(road.width);
        let line = Segment::new(pair[0].xy(), pair[1].xy());
        Some(Self {
            line,
            reach,
            candidates: BuildingCandidateCursor::new(spatial, line.bbox().expand(reach)),
        })
    }

    fn resume(
        &mut self,
        after: &RenderMap,
        dirty: &mut BTreeMap<SubscriberChunkID, UpdateType>,
        can_continue: &mut impl FnMut() -> bool,
    ) -> bool {
        loop {
            match self.candidates.next(after.spatial_map(), can_continue) {
                Poll::Pending => return false,
                Poll::Ready(None) => return true,
                Poll::Ready(Some(id)) => {
                    let building = &after.buildings()[id];
                    if self
                        .line
                        .intersects(&building.obb.bbox().expand(self.reach))
                    {
                        let chunk = SubscriberChunkID::new(building.canonical_position());
                        *dirty.entry(chunk).or_insert(UpdateType::empty()) |= UpdateType::Building;
                    }
                }
            }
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
