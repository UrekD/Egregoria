//! Road cross sections and the preview and input behavior shared by tram tools.
use crate::rendering::immediate::ImmediateDraw;
use geom::{Color, PolyLine3, Vec3};
use goryak::{minrow, on_secondary_container, selectable_label_primary, textc};
use simulation::map::{
    LaneKind, LanePattern, LanePatternBuilder, Map, PathKind, Pathfinder, RoadSides,
    TramRouteError, Traversable, TraverseDirection, TraverseKind,
};
use simulation::map_dynamic::{StopID, Transit};

use crate::inputmap::{InputMap, UnitInput};
use simulation::world_command::Rejection;
use std::time::{Duration, Instant};

pub(crate) const TRAM_TRACK_COLOR: Color = Color::new(0.35, 0.9, 0.78, 1.0);

/// Keep authoritative validation out of the paint path and coalesce moving-pointer requests.
/// On a stable target, retry a work limit once using the live command's maximum budget.
pub(crate) struct TramPreview<K, V> {
    cached: Option<(K, Instant, bool, Result<V, Rejection>)>,
}

impl<K, V> Default for TramPreview<K, V> {
    fn default() -> Self {
        Self { cached: None }
    }
}

impl<K: PartialEq, V> TramPreview<K, V> {
    pub(crate) fn get(
        &mut self,
        key: K,
        released: bool,
        preview: impl FnOnce(usize) -> Result<V, Rejection>,
    ) -> Option<&Result<V, Rejection>> {
        const NEXT_SAMPLE: Duration = Duration::from_millis(32);
        const REFRESH: Duration = Duration::from_millis(250);
        let mut full = false;
        if let Some((old, at, was_full, result)) = &self.cached {
            let limited = matches!(
                result,
                Err(Rejection::RoadWorkLimit
                    | Rejection::TransitWorkLimit
                    | Rejection::WaterWorkLimit)
            );
            let age = at.elapsed();
            if old != &key {
                if age < NEXT_SAMPLE && !released {
                    return None;
                }
            } else {
                full = *was_full || limited;
                if limited && !*was_full {
                    if age < NEXT_SAMPLE && !released {
                        return None;
                    }
                } else if age < REFRESH && !released {
                    return self.cached.as_ref().map(|(_, _, _, result)| result);
                }
            }
        }
        let budget = if full {
            simulation::map::MAX_WATER_BATCH_WORK
        } else {
            262_144
        };
        let result = preview(budget);
        let pending = !full
            && matches!(
                result,
                Err(Rejection::RoadWorkLimit
                    | Rejection::TransitWorkLimit
                    | Rejection::WaterWorkLimit)
            );
        self.cached = Some((key, Instant::now(), full, result));
        (!pending).then(|| &self.cached.as_ref().unwrap().3)
    }
}

pub(crate) fn tram_leg_points(
    map: &Map,
    transit: &Transit,
    from: StopID,
    to: StopID,
    work: &mut usize,
) -> Result<Vec<Vec3>, Rejection> {
    let berth = |id| {
        let stop = transit.stops.get(id)?;
        let (lane, _) = transit.stored_stop_lane(id)?;
        (map.get(lane)?.kind == LaneKind::Tram).then_some((stop.berth, lane))
    };
    let (from, start) = berth(from).ok_or(Rejection::MissingReference)?;
    let (to, end) = berth(to).ok_or(Rejection::MissingReference)?;
    if start == end {
        if let Some(path) = PathKind::Tram.local_route(map, start, from, to) {
            return Ok(path.into_vec());
        }
    }
    let start = Traversable::new(TraverseKind::Lane(start), TraverseDirection::Forward);
    let spans = simulation::map::tram_path(map, start, end, work).map_err(|error| match error {
        TramRouteError::Budget => Rejection::TransitWorkLimit,
        _ => Rejection::InvalidConnection,
    })?;
    let last = spans.len().saturating_sub(1);
    let mut points = Vec::new();
    for (index, span) in spans.into_iter().enumerate() {
        let path = span.points(map).ok_or(Rejection::MissingReference)?;
        *work = work
            .checked_sub(path.len())
            .ok_or(Rejection::TransitWorkLimit)?;
        let trim_start = if index == 0 {
            path.length_at_proj(from)
        } else {
            0.0
        };
        let trim_end = if index == last {
            path.length() - path.length_at_proj(to)
        } else {
            0.0
        };
        points.extend(path.cut(trim_start, trim_end).into_vec());
    }
    points.dedup_by(|a, b| a.distance2(*b) < 0.01);
    Ok(points)
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum TramTrack {
    Dedicated,
    Street,
    Retrofit,
}

impl TramTrack {
    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::Dedicated => "Dedicated tram track",
            Self::Street => "Street-running track",
            Self::Retrofit => "Add tracks to street",
        }
    }

    pub(crate) fn pattern(self) -> LanePattern {
        let driving = u8::from(self != Self::Dedicated);
        LanePatternBuilder::tram(driving).expect("supported two-way tram layout")
    }
}

pub(crate) fn street_tram_enabled() -> bool {
    simulation::map_dynamic::transit::tram_enabled()
        && option_env!("EGREGORIA_DEV_STREET_TRAMS") == Some("1")
}

/// A selection belongs to the tool and UI mode in which the binding was pressed.
pub(crate) struct TramClick<M>(Option<(M, UnitInput)>);

impl<M> Default for TramClick<M> {
    fn default() -> Self {
        Self(None)
    }
}

impl<M: Copy + PartialEq> TramClick<M> {
    pub(crate) fn released(&mut self, mode: M, input: &InputMap) -> Option<bool> {
        let pointer = engine::pointer_frame();
        if pointer.blocked
            || pointer.interrupted
            || goryak::pointer_over_ui(input.screen.x, input.screen.y)
            || engine::pointer_over_egui(input.screen)
        {
            self.0 = None;
            return None;
        }
        Some(release_selection(&mut self.0, mode, input, &pointer))
    }
}

fn release_selection<M: Copy + PartialEq>(
    armed: &mut Option<(M, UnitInput)>,
    mode: M,
    input: &InputMap,
    pointer: &engine::PointerFrame,
) -> bool {
    if let Some(press) = input.select_press() {
        *armed = Some((mode, press));
    }
    let Some((started, binding)) = armed.as_ref() else {
        return false;
    };
    if *started != mode || !input.select_input_allowed(binding) {
        *armed = None;
        return false;
    }
    let released = match binding {
        UnitInput::Mouse(button) => pointer.released_buttons.contains(button),
        _ => !input.select_input_held(binding),
    };
    if released || !input.select_input_held(binding) {
        *armed = None;
    }
    released
}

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
        LaneKind::Tram => Some(TRAM_TRACK_COLOR.a(0.65)),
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
    // At most 128 vertices per stripe, including both endpoints.
    let stride = deck.len().div_ceil(127).max(1);
    let mut spine: Vec<Vec3> = deck.iter().step_by(stride).copied().collect();
    if spine.last().copied() != Some(deck.last()) {
        spine.push(deck.last());
    }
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

/// Draws each lane of `pattern` along `deck`, so a preview shows the sidewalks and parking
/// bays a road would have, on the side they would be.
pub(crate) fn draw_lane_stripes(draw: &mut ImmediateDraw, pattern: &LanePattern, deck: &PolyLine3) {
    for stripe in lane_stripes(pattern, deck) {
        let Some(color) = stripe_color(stripe.kind) else {
            continue;
        };
        if stripe.kind == LaneKind::Tram {
            for offset in [-0.66, 0.66] {
                let rail: Vec<_> = stripe
                    .points
                    .iter()
                    .enumerate()
                    .map(|(index, point)| {
                        let before = stripe.points[index.saturating_sub(1)];
                        let after = stripe.points[(index + 1).min(stripe.points.len() - 1)];
                        let lateral = (after - before)
                            .xy()
                            .try_normalize()
                            .map_or(Vec3::ZERO, |dir| dir.perpendicular().z0());
                        point.up(0.08) + lateral * offset
                    })
                    .collect();
                draw.polyline(rail, 0.43, false).color(color);
            }
            continue;
        }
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
    fn tram_ui_preview_retries_a_stable_target_without_releasing() {
        let mut preview = TramPreview::<u8, u8>::default();
        assert!(preview
            .get(1, false, |work| {
                assert!(work < simulation::map::MAX_WATER_BATCH_WORK);
                Err(Rejection::TramCurve)
            })
            .is_some_and(|result| *result == Err(Rejection::TramCurve)));
        assert!(preview
            .get(2, false, |_| panic!("a moving target should wait"))
            .is_none());
        preview.cached.as_mut().unwrap().1 -= Duration::from_secs(1);
        assert!(preview
            .get(2, false, |_| Err(Rejection::RoadWorkLimit))
            .is_none());
        preview.cached.as_mut().unwrap().1 -= Duration::from_secs(1);
        assert_eq!(
            preview.get(2, false, |work| {
                assert_eq!(work, simulation::map::MAX_WATER_BATCH_WORK);
                Ok(2)
            }),
            Some(&Ok(2))
        );
    }

    #[test]
    fn tram_ui_selection_requires_the_same_physical_release_and_mode() {
        use engine::{InputContext, MouseButton};
        let mut input = InputMap::default();
        input.build_input_tree(&mut crate::inputmap::Bindings::default());
        let mut hardware = InputContext::default();
        let mut armed = None;
        let track = TramTrack::Dedicated;
        hardware.observe_mouse_button(MouseButton::Left, true);
        hardware.mouse.pressed.insert(MouseButton::Left);
        input.prepare_frame(&hardware, true, true);
        assert!(!release_selection(
            &mut armed,
            track,
            &input,
            &hardware.pointer_frame(false)
        ));
        hardware.observe_mouse_button(MouseButton::Right, false);
        input.prepare_frame(&hardware, true, true);
        assert!(!release_selection(
            &mut armed,
            track,
            &input,
            &hardware.pointer_frame(false)
        ));
        hardware.observe_mouse_button(MouseButton::Left, false);
        input.prepare_frame(&hardware, true, true);
        assert!(release_selection(
            &mut armed,
            track,
            &input,
            &hardware.pointer_frame(false)
        ));
        assert!(!release_selection(
            &mut armed,
            track,
            &input,
            &hardware.pointer_frame(false)
        ));

        hardware.end_frame();
        hardware.observe_mouse_button(MouseButton::Left, true);
        hardware.mouse.pressed.insert(MouseButton::Left);
        input.prepare_frame(&hardware, true, true);
        assert!(!release_selection(
            &mut armed,
            track,
            &input,
            &hardware.pointer_frame(false)
        ));
        hardware.observe_mouse_button(MouseButton::Left, false);
        input.prepare_frame(&hardware, true, true);
        assert!(!release_selection(
            &mut armed,
            TramTrack::Street,
            &input,
            &hardware.pointer_frame(false)
        ));
    }

    #[test]
    fn tram_ui_preview_draws_reserved_track_lanes() {
        assert!(stripe_color(LaneKind::Tram).is_some());
        assert_ne!(
            stripe_color(LaneKind::Tram),
            stripe_color(LaneKind::Driving)
        );
    }

    #[test]
    fn tram_ui_layouts_preview_the_stock_and_development_gate() {
        use simulation::map::MapProject;
        use simulation::world_command::WorldCommand;

        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let sim = Simulation::new_authored_flat(1, 6042).unwrap();
        let ground = |x| {
            let xy = geom::vec2(x, 200.0);
            let z = sim.map().environment().height(xy).unwrap();
            MapProject::ground(xy.z(z))
        };
        for layout in [TramTrack::Dedicated, TramTrack::Street] {
            let pat = layout.pattern();
            let lanes = |kind| pat.lane_offsets().filter(|(lane, _)| *lane == kind).count();
            assert_eq!(lanes(LaneKind::Tram), 2);
            assert_eq!(lanes(LaneKind::Walking), 2);
            assert_eq!(lanes(LaneKind::Driving), 2 * usize::from(layout == TramTrack::Street));
            let command = WorldCommand::MapMakeConnection {
                from: ground(100.0),
                to: ground(400.0),
                inter: None,
                pat,
            };
            match simulation::map_dynamic::transit::tram_enabled() {
                true => assert!(command.preview(&sim).unwrap().road.is_some()),
                false => assert!(matches!(command.preview(&sim), Err(Rejection::TransitNotImplemented))),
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
