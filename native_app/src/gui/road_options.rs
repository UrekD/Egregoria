//! Parking and sidewalk options shared by the road tool and the road upgrade quote.
use crate::rendering::immediate::ImmediateDraw;
use geom::{Color, PolyLine3, Vec3};
use goryak::{minrow, on_secondary_container, selectable_label_primary, textc};
use simulation::map::{LaneKind, LanePattern, RoadSides};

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

/// Each lane of `pattern` along `deck`, on the side of the deck the road puts it on: offsets come
/// from `LanePattern::lane_offsets`, which is what builds the lanes, and are laid out along the
/// left of the direction of travel, `-perp_up()`.
pub(crate) fn lane_stripes(pattern: &LanePattern, deck: &PolyLine3) -> Vec<LaneStripe> {
    let spine = sampled_deck(deck);
    if spine.len() < 2 {
        return Vec::new();
    }
    let lefts: Vec<Vec3> = (0..spine.len())
        .map(|i| {
            let before = spine[i.saturating_sub(1)];
            let after = spine[(i + 1).min(spine.len() - 1)];
            (after - before)
                .try_normalize()
                .map_or(Vec3::ZERO, |dir| -dir.perp_up())
        })
        .collect();
    pattern
        .lane_offsets()
        .map(|(kind, offset)| LaneStripe {
            kind,
            width: kind.width(),
            points: spine
                .iter()
                .zip(&lefts)
                .map(|(&point, &left)| (point + left * offset).up(0.14))
                .collect(),
        })
        .collect()
}

fn sampled_deck(deck: &PolyLine3) -> Vec<Vec3> {
    // At most 128 vertices, including both endpoints.
    let stride = deck.len().div_ceil(127).max(1);
    let mut spine: Vec<Vec3> = deck.iter().step_by(stride).copied().collect();
    if spine.last().copied() != Some(deck.last()) {
        spine.push(deck.last());
    }
    spine
}

/// Draws the projected deck with the lane stripes at their physical offsets.
pub(crate) fn draw_curb_preview(
    draw: &mut ImmediateDraw,
    pattern: &LanePattern,
    deck: &PolyLine3,
    color: Color,
) {
    draw.polyline(
        sampled_deck(deck)
            .into_iter()
            .map(|point| point.up(0.12))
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
