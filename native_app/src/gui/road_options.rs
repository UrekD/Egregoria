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

/// The parking and sidewalk summary of a pattern, for quotes.
pub(crate) fn curb_summary(pattern: &LanePattern) -> String {
    let (parking, sidewalks) = pattern.curb_sides();
    format!(
        "Parking {} · Sidewalks {}",
        side_label(parking),
        side_label(sidewalks)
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

/// Draws each lane of `pattern` along `deck`, so a preview shows the sidewalks and parking
/// bays a road would have, on the side they would be.
pub(crate) fn draw_lane_stripes(draw: &mut ImmediateDraw, pattern: &LanePattern, deck: &PolyLine3) {
    // At most 128 vertices per stripe, including both endpoints.
    let stride = deck.len().div_ceil(127).max(1);
    let mut spine: Vec<Vec3> = deck.iter().step_by(stride).copied().collect();
    if spine.last().copied() != Some(deck.last()) {
        spine.push(deck.last());
    }
    if spine.len() < 2 {
        return;
    }
    let width = pattern.width();
    let normals: Vec<Vec3> = (0..spine.len())
        .map(|i| {
            let before = spine[i.saturating_sub(1)];
            let after = spine[(i + 1).min(spine.len() - 1)];
            // Lanes are laid out from the left of the road's direction.
            (after - before)
                .try_normalize()
                .map_or(Vec3::ZERO, |dir| dir.perp_up())
        })
        .collect();
    let mut from_left = 0.0;
    for (kind, _, _) in pattern.lanes() {
        let lane_width = kind.width();
        let offset = from_left + lane_width * 0.5 - width * 0.5;
        from_left += lane_width;
        let Some(color) = stripe_color(kind) else {
            continue;
        };
        let points: Vec<Vec3> = spine
            .iter()
            .zip(&normals)
            .map(|(&point, &normal)| (point + normal * offset).up(0.14))
            .collect();
        draw.polyline(points, lane_width * 0.9, false).color(color);
    }
}
