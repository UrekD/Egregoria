//! Road cross sections and the preview and input behavior shared by tram tools.
use crate::rendering::immediate::ImmediateDraw;
use geom::{Color, PolyLine3, Vec3};
use goryak::{minrow, on_secondary_container, selectable_label_primary, textc};
use simulation::map::{
    Lane, LaneID, LaneKind, LanePattern, LanePatternBuilder, Map, RoadSides, TramPreviewGraph,
    TramPreviewSearch, TramRouteError, Traversable, TraverseDirection, TraverseKind, TurnID,
};
use simulation::map_dynamic::{StopID, Transit};

use crate::inputmap::{InputMap, UnitInput};
use simulation::world_command::Rejection;
use simulation::Simulation;
use std::time::{Duration, Instant};

pub(crate) const TRAM_TRACK_COLOR: Color = Color::new(0.35, 0.9, 0.78, 1.0);

pub(crate) type TramRevision = ((u64, u64, u64, u64, usize), u64);

pub(crate) fn tram_revision(sim: &Simulation) -> TramRevision {
    (
        sim.map().road_preview_revision(),
        sim.read::<Transit>().revision,
    )
}

type PreviewJob = Box<dyn FnOnce(&std::sync::RwLock<Simulation>) + Send>;

/// The live validators are synchronous. Run one bounded request at a time on
/// a worker and retain the result across frames. Dropped targets abandon queued
/// requests before they take a read lease on the world.
pub(crate) struct TramPreviewWorker(std::sync::mpsc::SyncSender<PreviewJob>);

impl TramPreviewWorker {
    pub(crate) fn new(world: &std::sync::Arc<std::sync::RwLock<Simulation>>) -> Self {
        let (send, receive) = std::sync::mpsc::sync_channel::<PreviewJob>(1);
        let world = std::sync::Arc::downgrade(world);
        std::thread::Builder::new()
            .name("tram-preview".into())
            .spawn(move || {
                while let Ok(job) = receive.recv() {
                    let Some(world) = world.upgrade() else { break };
                    job(&world);
                }
            })
            .expect("start tram preview worker");
        Self(send)
    }
}

struct PreviewRequest<V> {
    _live: std::sync::Arc<()>,
    receiver: std::sync::mpsc::Receiver<Result<V, Rejection>>,
}

pub(crate) struct TramPreview<K, V> {
    key: Option<(TramRevision, K)>,
    request: Option<PreviewRequest<V>>,
    result: Option<Result<V, Rejection>>,
    sampled: Option<Instant>,
}

impl<K, V> Default for TramPreview<K, V> {
    fn default() -> Self {
        Self {
            key: None,
            request: None,
            result: None,
            sampled: None,
        }
    }
}

impl<K: PartialEq, V: Send + 'static> TramPreview<K, V> {
    pub(crate) fn get(
        &mut self,
        worker: Option<&TramPreviewWorker>,
        revision: TramRevision,
        key: K,
        released: bool,
        preview: impl FnOnce(&Simulation) -> Result<V, Rejection> + Send + 'static,
    ) -> Option<&Result<V, Rejection>> {
        let key = (revision, key);
        if self.key.as_ref() != Some(&key) {
            self.key = Some(key);
            self.request = None;
            self.result = None;
        } else if let Some(request) = &self.request {
            match request.receiver.try_recv() {
                Ok(result) => {
                    self.result = Some(result);
                    self.sampled = Some(Instant::now());
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => {
                    return if released { None } else { self.result.as_ref() };
                }
                Err(std::sync::mpsc::TryRecvError::Disconnected) => (),
            }
            self.request = None;
        }
        let age = self.sampled.map(|sample| sample.elapsed());
        // Refresh settled hover quotes for changes such as funds and active
        // traffic that do not alter the topology or the transit revision.
        if self.result.is_some() && age.is_some_and(|age| age < Duration::from_millis(250)) {
            return self.result.as_ref();
        }
        if !released && age.is_some_and(|age| age < Duration::from_millis(32)) {
            return self.result.as_ref();
        }
        let worker = worker?;
        let (send, receiver) = std::sync::mpsc::channel();
        let live = std::sync::Arc::new(());
        let active = std::sync::Arc::downgrade(&live);
        let job = Box::new(move |world: &std::sync::RwLock<Simulation>| {
            while active.strong_count() > 0 {
                if let Ok(sim) = world.try_read() {
                    if tram_revision(&sim) == revision {
                        let _ = send.send(preview(&sim));
                    }
                    return;
                }
                std::thread::sleep(Duration::from_millis(1));
            }
        });
        if worker.0.try_send(job).is_ok() {
            self.request = Some(PreviewRequest {
                _live: live,
                receiver,
            });
            self.sampled = Some(Instant::now());
        }
        if released {
            None
        } else {
            self.result.as_ref()
        }
    }
}

/// A release is kept until validation finishes, or the tool/revision changes.
pub(crate) fn released_target<R: Copy + PartialEq, T: Copy>(
    pending: &mut Option<(R, T)>,
    revision: R,
    hovered: Option<T>,
    released: bool,
) -> (Option<T>, bool) {
    if pending.as_ref().is_some_and(|(old, _)| *old != revision) {
        *pending = None;
    }
    if released && pending.is_none() {
        *pending = hovered.map(|target| (revision, target));
    }
    (
        pending.map(|(_, target)| target).or(hovered),
        pending.is_some(),
    )
}

#[derive(Debug, PartialEq, Eq)]
pub(crate) enum TransitStatus {
    Pending(&'static str),
    Refused(String),
}

/// All tram route geometry in a frame shares this allowance. Searches and
/// partially copied spans retain their progress until the next update.
// One sixteenth of the former first-pass allowance. The slice determines
// latency per frame, while the route search keeps its existing total limit.
const TRAM_ROUTE_FRAME_WORK: usize = 16_384;

thread_local! {
    static TRAM_ROUTE_WORK: std::cell::Cell<usize> = const { std::cell::Cell::new(TRAM_ROUTE_FRAME_WORK) };
}

pub(crate) fn begin_tram_route_frame() {
    TRAM_ROUTE_WORK.set(TRAM_ROUTE_FRAME_WORK);
}

pub(crate) fn with_tram_route_work<T>(advance: impl FnOnce(&mut usize) -> T) -> T {
    let mut work = TRAM_ROUTE_WORK.get();
    let result = advance(&mut work);
    TRAM_ROUTE_WORK.set(work);
    result
}

pub(crate) struct TramLeg {
    from: (LaneID, f32),
    to: (LaneID, f32),
    search: Option<TramPreviewSearch>,
    following: Vec<LaneID>,
    span: Traversable,
    paid: usize,
    points: Vec<Vec3>,
}

impl TramLeg {
    pub(crate) fn new(
        map: &Map,
        transit: &Transit,
        from: StopID,
        to: StopID,
    ) -> Result<Self, Rejection> {
        let berth = |stop| {
            let (lane, offset) = transit.stored_stop_lane(stop)?;
            (map.get(lane)?.kind == LaneKind::Tram).then_some((lane, offset))
        };
        let from = berth(from).ok_or(Rejection::MissingReference)?;
        let to = berth(to).ok_or(Rejection::MissingReference)?;
        let local = from.0 == to.0 && from.1 <= to.1;
        Ok(Self {
            from,
            to,
            search: (!local).then(|| TramPreviewSearch::new(from.0, to.0)),
            following: Vec::new(),
            span: Self::forward(TraverseKind::Lane(from.0)),
            paid: 0,
            points: Vec::new(),
        })
    }

    fn forward(kind: TraverseKind) -> Traversable {
        Traversable::new(kind, TraverseDirection::Forward)
    }

    pub(crate) fn advance(
        &mut self,
        map: &Map,
        graph: &mut TramPreviewGraph,
        work: &mut usize,
    ) -> Option<Result<Vec<Vec3>, Rejection>> {
        if let Some(search) = &mut self.search {
            match search.advance(map, graph, work)? {
                Ok(following) => self.following = following,
                Err(TramRouteError::Budget) => return Some(Err(Rejection::TransitWorkLimit)),
                Err(_) => return Some(Err(Rejection::InvalidConnection)),
            }
            self.search = None;
        }
        while *work > 0 {
            let Some(path) = self.span.raw_points(map) else {
                return Some(Err(Rejection::MissingReference));
            };
            let charge = (*work).min(path.len().saturating_sub(self.paid).max(1));
            self.paid += charge;
            *work -= charge;
            if self.paid < path.len() {
                return None;
            }
            self.paid = 0;
            // No points have been emitted while the first span is still being copied.
            let trim_start = if self.points.is_empty() {
                self.from.1
            } else {
                0.0
            };
            let last = self.following.is_empty();
            let trim_end = if last {
                (path.length() - self.to.1).max(0.0)
            } else {
                0.0
            };
            let trimmed = path.cut(trim_start, trim_end);
            for point in trimmed.into_vec() {
                if self
                    .points
                    .last()
                    .is_none_or(|last| last.distance2(point) >= 0.01)
                {
                    self.points.push(point);
                }
            }
            if last {
                return Some(Ok(std::mem::take(&mut self.points)));
            }
            self.span = match self.span.kind {
                TraverseKind::Lane(from) => {
                    let to = *self.following.last().unwrap();
                    let Some(lane) = map.get(to) else {
                        return Some(Err(Rejection::MissingReference));
                    };
                    Self::forward(TraverseKind::Turn(TurnID::new(lane.src, from, to, false)))
                }
                TraverseKind::Turn(_) => {
                    Self::forward(TraverseKind::Lane(self.following.pop().unwrap()))
                }
            };
        }
        None
    }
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
        LaneKind::Tram => Some(TRAM_TRACK_COLOR.a(0.65)),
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
    let last = deck.len() - 1;
    let stride = last.div_ceil(127).max(1);
    (0..last).step_by(stride).chain(std::iter::once(last))
}

/// Draws the projected deck with the lane stripes at their physical offsets.
pub(crate) fn draw_curb_preview(
    draw: &mut ImmediateDraw,
    pattern: &LanePattern,
    deck: &PolyLine3,
    color: Color,
) {
    if deck.len() < 2 {
        return;
    }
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
    fn tram_ui_preview_keeps_a_released_target_while_pending() {
        let mut pending = None;
        assert_eq!(
            released_target(&mut pending, 1, Some(1), true),
            (Some(1), true)
        );
        assert_eq!(
            released_target(&mut pending, 1, Some(2), false),
            (Some(1), true)
        );
        assert_eq!(
            released_target(&mut pending, 2, Some(2), false),
            (Some(2), false)
        );
    }

    #[test]
    fn tram_ui_preview_completes_off_thread_without_restarting() {
        use std::sync::{Arc, RwLock};
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let world = Arc::new(RwLock::new(Simulation::new_authored_flat(1, 6042).unwrap()));
        let revision = tram_revision(&world.read().unwrap());
        let worker = TramPreviewWorker::new(&world);
        let mut preview = TramPreview::default();
        let (unblock, blocked) = std::sync::mpsc::channel();
        assert!(preview
            .get(Some(&worker), revision, 1, true, move |_| {
                blocked.recv().unwrap();
                Ok(7)
            })
            .is_none());
        assert!(preview
            .get(Some(&worker), revision, 1, true, |_| panic!(
                "work restarted"
            ))
            .is_none());
        unblock.send(()).unwrap();
        let until = Instant::now() + Duration::from_secs(2);
        loop {
            if let Some(result) = preview.get(Some(&worker), revision, 1, true, |_| {
                panic!("work restarted")
            }) {
                assert_eq!(*result, Ok(7));
                break;
            }
            assert!(Instant::now() < until, "preview worker did not finish");
            std::thread::yield_now();
        }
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

    #[test]
    fn roadtools_p11_curved_curb_quote_stripes_match_the_committed_lanes() {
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
        let expected =
            road_edit_stamp(&sim, road, &mut PrepareBudget::for_preview(65_536)).unwrap();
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
        assert_eq!(preview.pattern, pattern);
        let stripes = lane_stripes(&preview.pattern, &preview.deck);
        sim.apply_commands([&WorldCommand::MapUpgradeRoad {
            road,
            expected,
            change,
            quote: preview.quote,
        }]);
        assert!(sim.read::<CommandOutcomes>().road_edit(0).unwrap().is_ok());
        let map = sim.map();
        let built = map.get(road).unwrap();
        assert_eq!(
            preview.deck.as_slice(),
            built.interfaced_points().as_slice()
        );
        assert_eq!(preview.pattern, built.pattern(map.lanes()));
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
