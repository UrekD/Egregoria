//! The exact road deck hit. The deck is the renderer's mitered triangle strip,
//! so a pick agrees with what the player sees, including bends and grades.
//! The probe pages by projection credits and resumes where it stopped.

use std::collections::VecDeque;
use std::task::Poll;

use engine::Tesselator;
use geom::{Ray3, Vec2, Vec3};
use simulation::info_views::{WorkKind, WorkMeter};
use simulation::map::Road;

use crate::gui::selectable::triangle_hit;

/// Equal depths fall back to the key, so a pick never depends on visit order.
pub(crate) fn nearer<K: Ord>(candidate: (f32, K), best: (f32, K)) -> bool {
    candidate
        .0
        .total_cmp(&best.0)
        .then_with(|| candidate.1.cmp(&best.1))
        .is_lt()
}

#[derive(Default)]
pub(crate) struct DeckProbe {
    point: usize,
    first: [Vec3; 2],
    last: [Vec3; 2],
    edges: VecDeque<[Vec3; 2]>,
    joins: usize,
    depth: Option<f32>,
}

impl DeckProbe {
    pub(crate) fn resume(
        &mut self,
        road: &Road,
        ray: Ray3,
        limit: f32,
        meter: &mut WorkMeter,
    ) -> Poll<Option<f32>> {
        self.resume_polyline(road.interfaced_points(), road.width, ray, limit, meter)
    }

    pub(crate) fn resume_polyline(
        &mut self,
        points: &geom::PolyLine3,
        width: f32,
        ray: Ray3,
        limit: f32,
        meter: &mut WorkMeter,
    ) -> Poll<Option<f32>> {
        let count = points.len();
        let half_width = width * 0.5;
        let edge = |point: Vec3, normal: Vec2| [point + normal.z0(), point - normal.z0()];
        if self.point == 0 {
            if !meter.spend(WorkKind::Projection, 1) {
                return Poll::Pending;
            }
            let Some(first) = points.first_dir() else {
                return Poll::Ready(None);
            };
            let Some(last) = points.last_dir() else {
                return Poll::Ready(None);
            };
            let normal = -first.xy().perpendicular() * half_width;
            self.first = edge(points[0], normal);
            if count == 2 {
                let [a, b] = self.first;
                let [d, c] = edge(points[1], normal);
                return Poll::Ready(quad_depth(ray, limit, [[a, b, c], [a, c, d]]));
            }
            self.last = edge(points[count - 1], -last.xy().perpendicular() * half_width);
            self.point = 1;
        }
        // Keep the renderer's edge emission and stitching order, including
        // repeated first edges or missing joins on a degenerate polyline.
        while self.point + 1 < count {
            if !meter.spend(WorkKind::Projection, 1) {
                return Poll::Pending;
            }
            if self.joins == 0 {
                let normal = self.first[0] - points[0];
                let point = points[self.point - 1];
                self.edges.push_back([point + normal, point - normal]);
            }
            let point = points[self.point];
            let join =
                Tesselator::polyline_join(points[self.point - 1], point, points[self.point + 1]);
            self.point += 1;
            if let Some((scale, direction)) = join {
                self.test_edge(edge(point, scale * direction * half_width), ray, limit);
                self.joins += 1;
            }
        }
        if self.point + 1 == count && self.joins == count - 2 {
            if !meter.spend(WorkKind::Projection, 1) {
                return Poll::Pending;
            }
            self.test_edge(self.last, ray, limit);
            self.point += 1;
        }
        Poll::Ready(self.depth)
    }

    fn test_edge(&mut self, edge: [Vec3; 2], ray: Ray3, limit: f32) {
        self.edges.push_back(edge);
        let [a, b] = self.edges.pop_front().unwrap();
        let [c, d] = self.edges[0];
        if let Some(depth) = quad_depth(ray, limit, [[a, b, c], [d, c, b]]) {
            self.depth = Some(self.depth.map_or(depth, |old| old.min(depth)));
        }
    }
}

fn quad_depth(ray: Ray3, limit: f32, triangles: [[Vec3; 3]; 2]) -> Option<f32> {
    triangles
        .into_iter()
        .filter_map(|[a, b, c]| triangle_hit(ray, a, b, c, false))
        .filter(|depth| (0.0..=limit).contains(depth))
        .min_by(f32::total_cmp)
}

#[cfg(test)]
mod tests {
    use super::*;
    use engine::Tesselator;
    use geom::{vec3, PolyLine3, Ray3, Vec3};
    use simulation::info_views::{Work, WorkMeter};
    use std::task::Poll;

    fn ray_down(at: Vec3, lean: f32) -> Ray3 {
        Ray3::new(
            at + vec3(0.0, 0.0, 50.0),
            vec3(lean, 0.0, -1.0).normalize(),
        )
    }

    fn renderer_depth(points: &PolyLine3, width: f32, ray: Ray3, limit: f32) -> Option<f32> {
        let (mut vertices, mut indices) = (Vec::new(), Vec::new());
        let mut mesh = Tesselator::new(&mut vertices, &mut indices, None, 1.0);
        let first = points.first_dir()?.xy();
        let last = points.last_dir()?.xy();
        mesh.draw_polyline_with_dir(points.as_slice(), first, last, width);
        (0..mesh.indices.len() / 3)
            .filter_map(|triangle| {
                let corner = |i: usize| {
                    Vec3::from(mesh.vertices[mesh.indices[3 * triangle + i] as usize].position)
                };
                crate::gui::selectable::triangle_hit(
                    ray,
                    corner(0),
                    corner(1),
                    corner(2),
                    false,
                )
                .filter(|depth| (0.0..=limit).contains(depth))
            })
            .min_by(f32::total_cmp)
    }

    fn finish(points: &PolyLine3, width: f32, ray: Ray3, limit: f32, credits: u32) -> Option<f32> {
        let mut probe = DeckProbe::default();
        loop {
            let mut meter = WorkMeter::new(Work::uniform(credits));
            if let Poll::Ready(depth) = probe.resume_polyline(points, width, ray, limit, &mut meter)
            {
                return depth;
            }
        }
    }

    #[test]
    fn p12_g1_deck_probe_matches_the_renderer_on_mitered_bends() {
        let bend = PolyLine3::new(vec![
            vec3(0.0, 0.0, 0.0),
            vec3(30.0, 0.0, 0.0),
            vec3(30.0, 30.0, 0.0),
            vec3(0.0, 30.0, 4.0),
        ]);
        let mut hits = 0;
        for i in 0..300 {
            let at = vec3(
                -5.0 + 45.0 * ((i * 7 % 20) as f32 / 20.0),
                -8.0 + 46.0 * ((i * 13 % 20) as f32 / 20.0),
                0.0,
            );
            let ray = ray_down(at, ((i % 5) as f32 - 2.0) * 0.1);
            let exact = renderer_depth(&bend, 8.0, ray, 1000.0);
            let probed = finish(&bend, 8.0, ray, 1000.0, 1 << 16);
            match (exact, probed) {
                (None, None) => {}
                (Some(a), Some(b)) => {
                    assert!((a - b).abs() < 1e-3, "{a} vs {b}");
                    hits += 1;
                }
                other => panic!("the probe and the renderer disagree: {other:?}"),
            }
        }
        assert!(hits > 60, "the rays rarely hit the deck");
    }

    #[test]
    fn p12_g1_a_deck_behind_the_terrain_limit_is_not_hit() {
        let road = PolyLine3::new(vec![vec3(0.0, 0.0, 0.0), vec3(40.0, 0.0, 0.0)]);
        let ray = ray_down(vec3(20.0, 0.0, 0.0), 0.0);
        assert!(finish(&road, 6.0, ray, 1000.0, 1 << 16).is_some());
        // Terrain 10 m below the eye hides a deck that is 50 m below it.
        assert_eq!(finish(&road, 6.0, ray, 10.0, 1 << 16), None);
    }

    #[test]
    fn p12_g1_a_paged_probe_agrees_with_one_unbounded_pass() {
        let road = PolyLine3::new(vec![
            vec3(0.0, 0.0, 0.0),
            vec3(20.0, 5.0, 0.0),
            vec3(40.0, 0.0, 2.0),
            vec3(60.0, -8.0, 2.0),
        ]);
        let ray = ray_down(vec3(41.0, 0.5, 0.0), 0.05);
        let unbounded = finish(&road, 6.0, ray, 1000.0, 1 << 16);
        assert!(unbounded.is_some());
        // One projection credit per call forces a resume at every step.
        assert_eq!(finish(&road, 6.0, ray, 1000.0, 1), unbounded);
    }

    #[test]
    fn p12_g1_equal_depths_break_ties_by_the_lower_road_id() {
        let mut roads = slotmapd::HopSlotMap::<simulation::map::RoadID, ()>::with_key();
        let (low, high) = (roads.insert(()), roads.insert(()));
        assert!(low < high);
        assert!(nearer((10.0, low), (10.0, high)));
        assert!(!nearer((10.0, high), (10.0, low)));
        assert!(nearer((9.0, high), (10.0, low)));
        assert!(!nearer((10.0, low), (10.0, low)));
    }
}
