//! Junction deck polygons for the simulation side (INFILL I1, plan A.3).
//!
//! The renderer builds a junction deck only for drawing (`intersection_mesh`). The parcel
//! raster needs the same footprint as a simulation polygon so that lots never meet a deck,
//! roundabouts included. The deck here walks the arms in the A.1 geometric order, never in
//! the stored `Intersection.roads` order, which is stale after a bend.

use crate::map::{Intersection, IntersectionID, Map, RoadID, Turn};
use geom::{pseudo_angle, Polygon, Radians, Vec2};

/// The arms of a junction in geometric order: `(pseudo_angle(dir from the junction), RoadID)`.
/// The stored `Intersection.roads` order is only sorted by the junction tool and is stale after
/// a bend (plan R1-F14), so the deck never reads it directly.
pub fn geometric_arms(map: &Map, inter: IntersectionID) -> Vec<RoadID> {
    let Some(junction) = map.intersections().get(inter) else {
        return Vec::new();
    };
    let mut arms: Vec<(f32, RoadID)> = junction
        .roads
        .iter()
        .copied()
        .filter_map(|id| {
            let road = map.roads().get(id)?;
            let dir = road.dir_from(inter).try_normalize()?;
            Some((pseudo_angle(dir), id))
        })
        .collect();
    arms.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    arms.into_iter().map(|(_, id)| id).collect()
}

/// The deck polygon of a junction, covering everything the renderer draws for it:
/// ordinary junctions join the interfaced road ends (full width, sidewalks included) with the
/// renderer's fillet splines; roundabouts use the `RoundaboutGeometry::road_corner` arcs.
/// Degenerate junctions fall back to their bounding circle so the intersection constraint of
/// `Lot::footprint_obstructed` is never weaker than the old circle test.
pub fn junction_deck(map: &Map, inter: IntersectionID) -> Polygon {
    let Some(junction) = map.intersections().get(inter) else {
        return Polygon::default();
    };
    if let Some(ring) = junction.roundabout_geometry() {
        // The roundabout deck is the arc chain when it can be built, otherwise the
        // 48-segment outer circle (plan A.3 / R-review #8): the ring's outer curb plus the
        // sidewalk width, so the deck never under-covers the rendered roundabout.
        if let Some(deck) = ring_deck(map, inter, &ring) {
            return deck;
        }
        return roundabout_circle(&ring);
    }
    spline_deck(map, inter, junction)
}

/// Segments in the roundabout's conservative outer circle (plan A.3).
const ROUNDABOUT_CIRCLE_SEGMENTS: usize = 48;
/// Sidewalk width added to the ring curb radius for the outer circle (Walking lane width).
const ROUNDABOUT_SIDEWALK_M: f32 = 3.0;

/// A 48-segment approximation of the roundabout's outer circle: the ring curb radius plus the
/// sidewalk width, centred on the ring. Used as the conservative deck bound when the arc chain
/// cannot be built (degenerate arm geometry), so the deck is never weaker than the rendered
/// roundabout (R-review #8).
fn roundabout_circle(ring: &crate::map::RoundaboutGeometry) -> Polygon {
    let center = ring.center.xy();
    let radius = ring.curb_radius() + ROUNDABOUT_SIDEWALK_M;
    Polygon(
        (0..ROUNDABOUT_CIRCLE_SEGMENTS)
            .map(|i| {
                let angle = Radians::TAU * (i as f32 / ROUNDABOUT_CIRCLE_SEGMENTS as f32);
                center + angle.vec2() * radius
            })
            .collect(),
    )
}

/// The ring deck: the sidewalk-inclusive `road_corner` arcs of consecutive arms in geometric
/// order. The arcs sit outside the ring's outer circle (`curb_radius` + sidewalk width), so the
/// chain encloses the whole rendered roundabout deck.
fn ring_deck(
    map: &Map,
    inter: IntersectionID,
    ring: &crate::map::RoundaboutGeometry,
) -> Option<Polygon> {
    let arms = geometric_arms(map, inter);
    if arms.len() < 2 {
        return None;
    }
    let mut deck = Vec::new();
    for i in 0..arms.len() {
        let from = map.roads().get(arms[i])?;
        let to = map.roads().get(arms[(i + 1) % arms.len()])?;
        deck.extend(ring.road_corner(inter, from, to, true)?.map(|p| p.xy()));
    }
    (deck.len() >= 3).then_some(Polygon(deck))
}

/// The deck of an ordinary junction, mirroring `intersection_mesh`: each arm contributes its
/// interfaced end offset by half the full road width, and consecutive arms are joined by the
/// renderer's fillet spline.
fn spline_deck(map: &Map, inter: IntersectionID, junction: &Intersection) -> Polygon {
    let center = junction.bcircle().center;
    match spline_deck_checked(map, inter) {
        // A shallow-angle chain can pinch away from the junction centre (R-review #5:
        // acute arms are a circle-test case), so fall back whenever the chain misses it.
        Some(polygon) if polygon.contains(center) => polygon,
        _ => circle_deck(map, junction),
    }
}

fn spline_deck_checked(map: &Map, inter: IntersectionID) -> Option<Polygon> {
    let arms = geometric_arms(map, inter);
    if arms.len() < 2 {
        return None;
    }
    let mouth = |road_id: RoadID| -> Option<(Vec2, Vec2)> {
        let road = map.roads().get(road_id)?;
        let ip = road.interfaced_points();
        if ip.n_points() < 2 {
            return None;
        }
        let (point, dir) = if road.dst == inter {
            (ip.last(), ip.last_dir()?.xy() * -1.0)
        } else {
            (ip.first(), ip.first_dir()?.xy())
        };
        let dir = dir.try_normalize()?;
        Some((point.xy(), dir))
    };
    let mut polygon = Polygon::default();
    for i in 0..arms.len() {
        let (a, a_dir) = mouth(arms[i])?;
        let (b, b_dir) = mouth(arms[(i + 1) % arms.len()])?;
        let road = map.roads().get(arms[i])?;
        let next = map.roads().get(arms[(i + 1) % arms.len()])?;
        // The face of the deck towards the junction: the renderer offsets the mouth by the
        // perpendicular of the direction pointing into the junction. Full width includes the
        // sidewalks (plan A.3), so the renderer's asphalt-only subtraction is dropped.
        let src_orient = -a_dir;
        let left = a + src_orient.perpendicular() * (road.width * 0.5);
        let dst_orient = b_dir;
        let next_right = b + dst_orient.perpendicular() * (next.width * 0.5);
        let spline = Turn::spline(left, next_right, src_orient, dst_orient);
        polygon.extend(spline.smart_points(1.0, 0.0, 1.0));
    }
    if polygon.0.len() < 3 {
        return None;
    }
    Some(polygon)
}

/// A 24-segment approximation of the junction's bounding circle, for junctions too degenerate
/// for the spline chain (dead ends, single-arm stubs). Master only refreshes
/// `Intersection.radius` for junctions with more than two arms, so the radius falls back to
/// the widest arm's width and then to 10 m: the deck is never smaller than the old circle test.
fn circle_deck(map: &Map, junction: &Intersection) -> Polygon {
    let circle = junction.bcircle();
    let center = circle.center;
    let radius = circle
        .radius
        .max(
            junction
                .roads
                .iter()
                .filter_map(|id| map.roads().get(*id))
                .map(|road| road.width)
                .fold(0.0, f32::max),
        )
        .max(10.0);
    Polygon(
        (0..24)
            .map(|i| {
                let angle = Radians::TAU * (i as f32 / 24.0);
                center + angle.vec2() * radius
            })
            .collect(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map::{LanePatternBuilder, RoadSegmentKind};
    use geom::{vec3, Radians};

    /// A plus junction: four 80 m arms around (100, 100). Built with explicit
    /// intersections: `make_connection` would merge collinear arms through a
    /// shallow junction instead of keeping one four-way node.
    fn plus_junction() -> (Map, IntersectionID, Vec2) {
        let mut map = Map::empty();
        let center = vec3(100.0, 100.0, 0.0);
        let pattern = LanePatternBuilder::default().build();
        let joint = map.add_intersection(center);
        let mut junctions = vec![joint];
        let mut roads = Vec::new();
        for dir in [Vec2::X, -Vec2::X, Vec2::Y, -Vec2::Y] {
            let end = map.add_intersection((center.xy() + dir * 80.0).z(center.z));
            junctions.push(end);
            roads.push(
                map.connect(joint, end, &pattern, RoadSegmentKind::Straight)
                    .unwrap(),
            );
        }
        map.finalize_import(&junctions, &roads);
        (map, joint, center.xy())
    }

    #[test]
    fn deck_covers_the_junction_and_not_the_arms() {
        let (map, junction, center) = plus_junction();
        let deck = junction_deck(&map, junction);
        assert!(
            deck.0.len() >= 8,
            "a four-way deck needs fillets: {:?}",
            deck.0
        );
        assert!(
            deck.contains(center),
            "the deck must cover the junction centre"
        );
        for dir in [Vec2::X, -Vec2::X, Vec2::Y, -Vec2::Y] {
            // Just inside the deck: the junction box reaches past the road mouths.
            assert!(
                deck.contains(center + dir * 6.0),
                "the deck must cover the mouth area towards {dir:?}"
            );
            // Well outside: the deck must not reach down the arms.
            assert!(
                !deck.contains(center + dir * 40.0),
                "the deck must not extend along the arm {dir:?}"
            );
        }
    }

    #[test]
    fn deck_ignores_the_stored_road_order() {
        let (mut map, junction, center) = plus_junction();
        let before = junction_deck(&map, junction);
        // Reverse the stored order: the geometric order must not change.
        map.update_intersection(junction, |inter| inter.roads.reverse());
        let after = junction_deck(&map, junction);
        assert_eq!(before.0.len(), after.0.len());
        for (a, b) in before.0.iter().zip(&after.0) {
            assert!(a.distance(*b) < 1e-3, "{a:?} vs {b:?}");
        }
        assert!(before.contains(center));
        assert!(after.contains(center));
    }

    #[test]
    fn geometric_arms_ignore_the_stored_order() {
        let (mut map, junction, _) = plus_junction();
        let before = geometric_arms(&map, junction);
        assert_eq!(before.len(), 4);
        // Reversing and rotating the stored list must not change the geometric order.
        map.update_intersection(junction, |inter| inter.roads.reverse());
        let reversed = geometric_arms(&map, junction);
        map.update_intersection(junction, |inter| inter.roads.rotate_left(1));
        let rotated = geometric_arms(&map, junction);
        assert_eq!(before, reversed);
        assert_eq!(before, rotated);
    }

    /// A four-arm ring around (260, 260), as the roundabout fixtures build it.
    fn ring_junction(radius: f32) -> (Map, IntersectionID, Vec2) {
        let mut map = Map::empty();
        let center = vec3(260.0, 260.0, 0.0);
        let pattern = LanePatternBuilder::default()
            .n_lanes(1)
            .parking(false)
            .build();
        let joint = map.add_intersection(center);
        let mut junctions = vec![joint];
        let mut roads = Vec::new();
        for angle in [0.0, 90.0, 180.0, 270.0] {
            let dir = Radians::from_deg(angle).vec2();
            let end = map.add_intersection((center.xy() + dir * 155.0).z(0.0));
            junctions.push(end);
            roads.push(
                map.connect(joint, end, &pattern, RoadSegmentKind::Straight)
                    .unwrap(),
            );
        }
        map.finalize_import(&junctions, &roads);
        use crate::map::RoundaboutPolicy;
        map.update_intersection(joint, |inter| {
            inter.turn_policy.roundabout = Some(RoundaboutPolicy { radius });
        });
        (map, joint, center.xy())
    }

    #[test]
    fn roundabout_deck_covers_the_ring() {
        let (map, junction, center) = ring_junction(8.0);
        let geometry = map.intersections()[junction]
            .roundabout_geometry()
            .expect("the fixture ring exists");
        let deck = junction_deck(&map, junction);
        assert!(!deck.0.is_empty(), "the ring deck must exist");
        assert!(deck.contains(center), "the deck covers the ring centre");
        // Just inside the outer curb of the ring, towards an arm bisector and towards a mouth.
        let inner = geometry.curb_radius() - 1.0;
        for angle in [45.0, 135.0, 225.0, 315.0] {
            let dir = Radians::from_deg(angle).vec2();
            assert!(
                deck.contains(center + dir * inner),
                "the deck must cover the ring at {angle} degrees"
            );
        }
        // Far down an arm: outside the deck.
        assert!(!deck.contains(center + Vec2::X * 100.0));
    }

    #[test]
    fn arms_are_ordered_by_pseudo_angle_then_road_id() {
        let (map, junction, _) = plus_junction();
        let arms = geometric_arms(&map, junction);
        assert_eq!(arms.len(), 4);
        let keys: Vec<_> = arms
            .iter()
            .map(|&id| {
                let dir = map.roads()[id].dir_from(junction);
                (pseudo_angle(dir.try_normalize().unwrap()), id)
            })
            .collect();
        let mut sorted = keys.clone();
        sorted.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        assert_eq!(keys, sorted, "geometric order is (pseudo_angle, RoadID)");
    }

    /// A one-arm stub: the spline chain cannot close, so the deck falls back to the
    /// bounding circle (R-review #5: the fallback must still cover the junction).
    #[test]
    fn single_arm_junction_falls_back_to_the_bounding_circle() {
        let mut map = Map::empty();
        let center = vec3(100.0, 100.0, 0.0);
        let pattern = LanePatternBuilder::default().build();
        let joint = map.add_intersection(center);
        let end = map.add_intersection(vec3(180.0, 100.0, 0.0));
        let road = map
            .connect(joint, end, &pattern, RoadSegmentKind::Straight)
            .unwrap();
        map.finalize_import(&[joint, end], &[road]);
        let deck = junction_deck(&map, joint);
        assert!(!deck.0.is_empty(), "the single-arm fallback deck exists");
        assert!(
            deck.contains(center.xy()),
            "the fallback deck covers the junction centre"
        );
    }

    /// Two opposing arms (a through road): the spline chain must close around the centre
    /// (R-review #5: collinear junctions are a deck case, not a fallback case).
    #[test]
    fn collinear_arms_join_into_one_deck() {
        let mut map = Map::empty();
        let center = vec3(100.0, 100.0, 0.0);
        let pattern = LanePatternBuilder::default().build();
        let joint = map.add_intersection(center);
        let west = map.add_intersection(vec3(20.0, 100.0, 0.0));
        let east = map.add_intersection(vec3(180.0, 100.0, 0.0));
        let r1 = map
            .connect(west, joint, &pattern, RoadSegmentKind::Straight)
            .unwrap();
        let r2 = map
            .connect(joint, east, &pattern, RoadSegmentKind::Straight)
            .unwrap();
        map.finalize_import(&[west, joint, east], &[r1, r2]);
        let deck = junction_deck(&map, joint);
        assert!(!deck.0.is_empty(), "the collinear deck exists");
        assert!(
            deck.contains(center.xy()),
            "the collinear deck covers the junction centre"
        );
    }

    /// Two arms meeting at a shallow angle: the interface goes numerical and the deck
    /// must still cover the junction (R-review #5: acute arms were a circle-test case).
    #[test]
    fn acute_arms_still_cover_the_junction() {
        let mut map = Map::empty();
        let center = vec3(100.0, 100.0, 0.0);
        let pattern = LanePatternBuilder::default().build();
        let joint = map.add_intersection(center);
        let east = map.add_intersection(vec3(180.0, 100.0, 0.0));
        let shallow =
            map.add_intersection((center.xy() + Radians::from_deg(10.0).vec2() * 80.0).z(center.z));
        let r1 = map
            .connect(joint, east, &pattern, RoadSegmentKind::Straight)
            .unwrap();
        let r2 = map
            .connect(joint, shallow, &pattern, RoadSegmentKind::Straight)
            .unwrap();
        map.finalize_import(&[joint, east, shallow], &[r1, r2]);
        let deck = junction_deck(&map, joint);
        assert!(!deck.0.is_empty(), "the acute deck exists");
        assert!(
            deck.contains(center.xy()),
            "the acute deck covers the junction centre"
        );
    }
}
