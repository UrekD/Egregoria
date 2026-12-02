//! Parking and sidewalk options shared by the road tool and the road upgrade quote.
use crate::rendering::immediate::ImmediateDraw;
use geom::{Color, PolyLine3, Vec3};
use goryak::{minrow, on_secondary_container, selectable_label_primary, textc};
use simulation::map::{Lane, LaneKind, LanePattern, RoadSides};

const ALL: [RoadSides; 4] = [
    RoadSides::None,
    RoadSides::Left,
    RoadSides::Right,
    RoadSides::Both,
];

pub(crate) fn side_label(sides: RoadSides) -> &'static str {
    match sides {
        RoadSides::None => "Off",
        RoadSides::Left => "Left",
        RoadSides::Right => "Right",
        RoadSides::Both => "Both",
    }
}

/// One row of side buttons. Returns the side the player picked, if it differs from `current`.
/// Left and right face the way the road is drawn.
pub(crate) fn sides_picker(
    label: &str,
    current: RoadSides,
    allowed: impl Fn(RoadSides) -> bool,
) -> Option<RoadSides> {
    let mut picked = None;
    minrow(6.0, || {
        textc(on_secondary_container(), label.to_owned());
        for sides in ALL {
            if allowed(sides)
                && selectable_label_primary(current == sides, side_label(sides)).clicked
            {
                picked = Some(sides);
            }
        }
    });
    picked.filter(|&sides| sides != current)
}

/// Names the proposed curb masks and which masks the edit retains.
pub(crate) fn curb_change_summary(current: &LanePattern, proposed: &LanePattern) -> String {
    let (parking_before, sidewalks_before) = current.curb_sides();
    let (parking, sidewalks) = proposed.curb_sides();
    let describe = |label, before, after| {
        if before == after {
            format!("{label} {} retained", side_label(after))
        } else {
            format!("{label} {} (was {})", side_label(after), side_label(before))
        }
    };
    format!(
        "{} · {}",
        describe("Parking", parking_before, parking),
        describe("Sidewalks", sidewalks_before, sidewalks),
    )
}

fn stripe_color(kind: LaneKind) -> Option<Color> {
    match kind {
        LaneKind::Walking => Some(Color::gray(0.9).a(0.6)),
        LaneKind::Parking => Some(Color::hsv(210.0, 0.55, 0.95, 0.55)),
        LaneKind::Driving | LaneKind::Bus => Some(Color::gray(0.15).a(0.45)),
        LaneKind::Biking => Some(Color::hsv(130.0, 0.6, 0.8, 0.5)),
        LaneKind::Rail => None,
    }
}

/// One lane of a pattern laid along a deck: its kind, its width and the points of its centre.
pub(crate) struct LaneStripe {
    pub(crate) kind: LaneKind,
    pub(crate) width: f32,
    pub(crate) points: Vec<Vec3>,
}

/// The built lane centres sampled for drawing, in source-to-destination order.
pub(crate) fn lane_stripes(pattern: &LanePattern, deck: &PolyLine3) -> Vec<LaneStripe> {
    if deck.len() < 2 {
        return Vec::new();
    }
    pattern
        .lane_offsets()
        .map(|(kind, offset)| LaneStripe {
            kind,
            width: kind.width(),
            points: sampled_indices(deck)
                .filter_map(|index| Lane::centre_point(deck, index, offset))
                .map(|point| point.up(0.14))
                .collect(),
        })
        .collect()
}

fn sampled_indices(deck: &PolyLine3) -> impl Iterator<Item = usize> {
    // At most 128 vertices, including both endpoints.
    let stride = deck.len().div_ceil(127).max(1);
    let last = deck.len() - 1;
    (0..last).step_by(stride).chain(std::iter::once(last))
}

/// Draws the projected deck with the lane stripes at their physical offsets.
pub(crate) fn draw_curb_preview(
    draw: &mut ImmediateDraw,
    pattern: &LanePattern,
    deck: &PolyLine3,
    color: Color,
) {
    draw.polyline(
        sampled_indices(deck)
            .map(|index| deck[index].up(0.12))
            .collect::<Vec<_>>(),
        pattern.width(),
        false,
    )
    .color(color.a(0.35));
    draw_lane_stripes(draw, pattern, deck);
}

/// Draws each lane of `pattern` along `deck`, so a preview shows the sidewalks and parking
/// bays a road would have, on the side they would be.
pub(crate) fn draw_lane_stripes(draw: &mut ImmediateDraw, pattern: &LanePattern, deck: &PolyLine3) {
    for stripe in lane_stripes(pattern, deck) {
        if stripe.points.len() < 2 {
            continue;
        }
        let Some(color) = stripe_color(stripe.kind) else {
            continue;
        };
        draw.polyline(stripe.points, stripe.width * 0.9, false)
            .color(color);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use simulation::map::LanePatternBuilder;
    use simulation::Simulation;

    #[test]
    fn p11_road_options_curved_quote_stripes_match_the_committed_lanes() {
        use geom::{vec2, vec3};
        use simulation::map::road_edit::{
            preview_road_edit, road_edit_stamp, RoadEditPreview, RoadEditRequest, RoadUpgrade,
        };
        use simulation::map::MapProject;
        use simulation::world_command::{CommandOutcomes, PrepareBudget, WorldCommand};

        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let mut sim = Simulation::new_authored_flat(1, 6042).unwrap();
        sim.apply_commands([&WorldCommand::MapMakeConnection {
            from: MapProject::ground(vec3(100.0, 110.0, 0.0)),
            to: MapProject::ground(vec3(140.0, 110.0, 0.0)),
            inter: Some(vec2(120.0, 150.0)),
            pat: LanePatternBuilder::new().build(),
        }]);
        let road = sim.map().roads().keys().next().unwrap();
        let pattern = LanePatternBuilder::new()
            .parking_sides(RoadSides::Left)
            .sidewalk_sides(RoadSides::Right)
            .build();
        let expected = road_edit_stamp(&sim, road, &mut PrepareBudget::for_preview(65_536)).unwrap();
        let change = RoadUpgrade::Replace(pattern.clone());
        let request = RoadEditRequest::Upgrade {
            road,
            expected,
            change: change.clone(),
        };
        let RoadEditPreview::Upgrade(preview) =
            preview_road_edit(&sim, &request, &mut PrepareBudget::for_preview(65_536)).unwrap()
        else {
            unreachable!();
        };
        let stripes = lane_stripes(&pattern, &preview.deck);
        sim.apply_commands([&WorldCommand::MapUpgradeRoad {
            road,
            expected,
            change,
            quote: preview.quote,
        }]);
        assert!(sim.read::<CommandOutcomes>().road_edit(0).unwrap().is_ok());
        let map = sim.map();
        let built = map.get(road).unwrap();
        assert_eq!(preview.deck.as_slice(), built.interfaced_points().as_slice());
        assert_eq!(stripes.len(), built.lanes_iter().count());
        for (stripe, (id, kind)) in stripes.iter().zip(built.lanes_iter()) {
            assert_eq!(stripe.kind, kind);
            let drawn = PolyLine3::new(stripe.points.iter().map(|p| p.up(-0.14)).collect());
            for &point in map.lanes()[id].points.iter() {
                let error = drawn.project(point).distance(point);
                assert!(
                    error < 0.05,
                    "{kind:?} stripe misses the lane by {error:.3} m"
                );
            }
        }
    }

    /// An asymmetric preview lies where the lanes of the committed road do.
    #[test]
    fn the_preview_stripes_lie_where_the_built_lanes_do() {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let mut sim = Simulation::new_authored_flat(1, 6042).unwrap();
        let builder = LanePatternBuilder::new()
            .parking_sides(RoadSides::Left)
            .sidewalk_sides(RoadSides::Right);
        sim.apply_commands([&simulation::world_command::WorldCommand::MapMakeConnection {
            from: simulation::map::MapProject::ground(geom::vec3(100.0, 200.0, 0.0)),
            to: simulation::map::MapProject::ground(geom::vec3(500.0, 200.0, 0.0)),
            inter: None,
            pat: builder.build(),
        }]);
        let map = sim.map();
        let road = map.roads().values().next().expect("the road");
        let pattern = builder.build();
        let stripes = lane_stripes(&pattern, road.interfaced_points());
        assert_eq!(stripes.len(), road.lanes_iter().count());
        for (stripe, (lane, kind)) in stripes.iter().zip(road.lanes_iter()) {
            assert_eq!(stripe.kind, kind);
            // Compare across the road, in the middle: the ends are shaped by the junctions.
            let built = map.lanes()[lane].points.point_along(150.0);
            let drawn = stripe
                .points
                .iter()
                .min_by(|a, b| {
                    a.xy().distance2(built.xy()).total_cmp(&b.xy().distance2(built.xy()))
                })
                .copied()
                .unwrap();
            assert!(
                (drawn.y - built.y).abs() < 0.05,
                "{kind:?}: drawn at {} built at {}",
                drawn.y,
                built.y
            );
        }
        // The one-sided options show on their own sides: a sidewalk right of travel (the south
        // of a road drawn eastwards), parking on the left.
        let middle = |stripe: &LaneStripe| stripe.points[stripe.points.len() / 2].y;
        assert_eq!(stripes[0].kind, LaneKind::Walking);
        assert!(middle(&stripes[0]) < 200.0);
        assert_eq!(stripes.last().unwrap().kind, LaneKind::Parking);
        assert!(middle(stripes.last().unwrap()) > 200.0);
    }
}
