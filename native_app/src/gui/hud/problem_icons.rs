use std::cell::RefCell;

use geom::{vec2, Camera, Intersect, Vec2, Vec3, AABB};
use goryak::{minrow, padxy, pass_pointer, round_rect, secondary_container};
use itertools::Either;
use ordered_float::OrderedFloat;
use simulation::garbage::{GarbageFleet, WasteBook};
use simulation::map::{BuildingID, Map, ProjectFilter};
use simulation::map_dynamic::{ElectricityFlow, SiteUtilityReader, UtilityStatus};
use simulation::souls::events::ServiceIncidents;
use simulation::Simulation;
use yakui::event::{EventInterest, EventResponse, WidgetEvent};
use yakui::input::MouseButton;
use yakui::widget::{EventContext, Widget};
use yakui::{reflow, Alignment, Color, Dim2, Pivot, TextureId};

use super::toasts::{AdvisorFocus, ToastState};
use crate::gui::follow::FollowEntity;
use crate::gui::notifications::{AlertTarget, NotificationKind};
use crate::gui::overlays::{view, with_health_readout, HealthReadout, OverlayMode};
use crate::gui::textures::UiTextures;
use crate::gui::{InspectedBuilding, InspectedEntity, Tool};
use crate::service_icon::ServiceIcon;
use crate::uiworld::UiWorld;

const COMPACT_BADGE_DEPTH: f32 = 550.0;
const BLACKOUT_ICON_SIZE: f32 = 14.0;
const BADGE_TEXT_SIZE: f32 = 11.0;
const BADGE_ROW_SPACING: f32 = 3.0;
const BADGE_RADIUS: f32 = 5.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum BadgeKind {
    Fire,
    Blackout,
    Disconnected,
    NoWater,
    NoSewage,
    GarbageDepotFull,
    WasteOverflow,
    ClinicOverloaded,
    SevereCaseUntreated,
}

impl BadgeKind {
    fn priority(self) -> u8 {
        match self {
            Self::Fire => 0,
            Self::Blackout => 1,
            Self::GarbageDepotFull | Self::ClinicOverloaded | Self::SevereCaseUntreated => 2,
            _ => 3,
        }
    }

    fn appearance(self) -> (&'static str, &'static str, Color) {
        match self {
            Self::Fire => ("Fire", "F", Color::rgb(255, 153, 96)),
            Self::Blackout => ("", "", Color::WHITE),
            Self::Disconnected => ("Disconnected", "D", Color::rgb(210, 195, 255)),
            Self::NoWater => ("No water", "W", Color::rgb(135, 216, 255)),
            Self::NoSewage => ("No sewage", "S", Color::rgb(255, 212, 132)),
            Self::GarbageDepotFull => ("Depot full", "Full", Color::rgb(255, 192, 106)),
            Self::WasteOverflow => ("Waste overflow", "Waste", Color::rgb(232, 198, 129)),
            Self::ClinicOverloaded => ("Clinic full", "Full", Color::rgb(255, 192, 106)),
            Self::SevereCaseUntreated => ("Severe case", "Care", Color::rgb(255, 157, 168)),
        }
    }

    fn opens_building(self) -> bool {
        matches!(
            self,
            Self::GarbageDepotFull
                | Self::WasteOverflow
                | Self::ClinicOverloaded
                | Self::SevereCaseUntreated
        )
    }

    fn is_health(self) -> bool {
        matches!(self, Self::ClinicOverloaded | Self::SevereCaseUntreated)
    }

    /// The advisor notification that reports this problem.
    fn notification(self) -> Option<NotificationKind> {
        match self {
            Self::Fire => Some(NotificationKind::Fire),
            Self::Blackout => Some(NotificationKind::Blackout),
            Self::NoWater => Some(NotificationKind::NoWater),
            Self::NoSewage => Some(NotificationKind::NoSewage),
            _ => None,
        }
    }
}

struct Badge {
    point: Vec2,
    depth: f32,
    kind: BadgeKind,
    building: BuildingID,
}

impl Badge {
    fn advisor_focus(&self) -> Option<AdvisorFocus> {
        Some(AdvisorFocus {
            kind: self.kind.notification()?,
            daytime: None,
            target: Some(AlertTarget::Building(self.building)),
        })
    }
}

impl Badge {
    fn footprint(&self, count_digits: usize) -> AABB {
        // Reserve room for the count before clustering so the placed badge can grow in place.
        let glyph_width = 7.0;
        let width = if self.kind == BadgeKind::Blackout {
            BLACKOUT_ICON_SIZE + BADGE_ROW_SPACING + glyph_width * (1 + count_digits) as f32
        } else {
            let (label, short, _) = self.kind.appearance();
            let single = if self.depth < COMPACT_BADGE_DEPTH {
                label
            } else {
                short
            };
            glyph_width * single.len().max(short.len() + 2 + count_digits) as f32
        };
        let icon_width = if self.kind.is_health() {
            14.0 + BADGE_ROW_SPACING
        } else {
            0.0
        };
        let half_width = 5.0 + (width + icon_width) * 0.5;
        AABB::new_ll_ur(vec2(-half_width, -19.0), vec2(half_width, 1.0))
    }
}

struct PlacedBadge {
    badge: Badge,
    point: Vec2,
    bounds: AABB,
    count: usize,
}

const MAX_PROBLEM_MARKERS: usize = 4096;

pub(crate) struct ProblemMarker {
    pos: Vec3,
    depth: f32,
    kind: BadgeKind,
    building: BuildingID,
}

impl ProblemMarker {
    fn rank(&self) -> (u8, OrderedFloat<f32>, BuildingID) {
        (
            self.kind.priority(),
            OrderedFloat(self.depth),
            self.building,
        )
    }
}

const MAX_CACHED_CANDIDATES: usize = 16_384;

#[derive(PartialEq)]
struct CandidateKey {
    world: u64,
    map_epoch: u64,
    projection: [f32; 16],
    viewport: Vec2,
}

type Candidates = Vec<(BuildingID, Vec3, f32)>;

thread_local! {
    static CANDIDATES: RefCell<Option<(CandidateKey, Candidates)>> = const { RefCell::new(None) };
}

fn candidates(map: &Map, camera: &Camera, viewport: Vec2) -> Candidates {
    let Some(bounds) = view::bounds(camera, map) else {
        return Vec::new();
    };
    let screen = AABB::new_ll_ur(Vec2::ZERO, viewport);
    let buildings = map.buildings();
    // For a wide view of a compact city, walk building storage directly.
    // The broad spatial query also traverses roads, intersections and lots.
    let candidates = if bounds.area() >= 1_000_000.0 && buildings.len() <= MAX_CACHED_CANDIDATES {
        Either::Left(buildings.values().filter(|building| {
            building.zone.as_ref().map_or_else(
                || bounds.intersects(&building.obb),
                |zone| bounds.intersects(&zone.poly),
            )
        }))
    } else {
        Either::Right(
            map.spatial_map()
                .query(bounds, ProjectFilter::BUILDING)
                .filter_map(|project| buildings.get(project.as_building()?)),
        )
    };
    candidates
        .filter_map(|building| {
            let pos = building.obb.center().z(building.height + 27.0);
            let (point, depth) = camera.project(pos);
            (depth.is_finite() && depth > 0.0 && point.is_finite() && screen.contains(point))
                .then_some((building.id, pos, depth))
        })
        .collect()
}

pub(super) fn capture(
    sim: &Simulation,
    camera: &Camera,
    generation: u64,
    map_epoch: u64,
) -> Vec<ProblemMarker> {
    let map = sim.map();
    let key = CandidateKey {
        world: generation,
        map_epoch,
        projection: *camera.proj_cache.as_ref(),
        viewport: vec2(camera.viewport_w, camera.viewport_h),
    };
    CANDIDATES.with_borrow_mut(|cache| {
        if let Some((previous, candidates)) = cache.as_ref() {
            if *previous == key {
                return capture_status(sim, &map, candidates);
            }
        }
        let candidates = candidates(&map, camera, key.viewport);
        let markers = capture_status(sim, &map, &candidates);
        *cache = (candidates.len() <= MAX_CACHED_CANDIDATES).then_some((key, candidates));
        markers
    })
}

fn capture_status(
    sim: &Simulation,
    map: &Map,
    candidates: &[(BuildingID, Vec3, f32)],
) -> Vec<ProblemMarker> {
    with_health_readout(sim, |health| {
        capture_with_health(sim, map, candidates, health)
    })
}

fn capture_with_health(
    sim: &Simulation,
    map: &Map,
    candidates: &[(BuildingID, Vec3, f32)],
    health: &HealthReadout,
) -> Vec<ProblemMarker> {
    let mut utilities = SiteUtilityReader::for_display(sim);
    let fires = sim.read::<ServiceIncidents>();
    let power = sim.read::<ElectricityFlow>();
    let mut markers = Vec::new();
    let garbage = sim.read::<GarbageFleet>();
    let waste = sim.read::<WasteBook>();
    // Rank garbage problems with the rest of the visible candidates. This adds
    // two indexed lookups per candidate to the existing viewport pass.
    for &(id, pos, depth) in candidates {
        let mut push = |kind| {
            markers.push(ProblemMarker {
                pos,
                depth,
                kind,
                building: id,
            })
        };

        if fires.incident(id).is_some() {
            push(BadgeKind::Fire);
        }
        if map
            .electricity
            .net_id(id)
            .is_some_and(|net| power.blackout(net))
        {
            push(BadgeKind::Blackout);
        }

        if garbage.is_depot_full(id) {
            push(BadgeKind::GarbageDepotFull);
        }
        if waste.has_overflow_pile(id) {
            push(BadgeKind::WasteOverflow);
        }
        if health.full_clinics.contains(&id) {
            push(BadgeKind::ClinicOverloaded);
        }
        if health.severe_at.contains(&id) {
            push(BadgeKind::SevereCaseUntreated);
        }

        let Some(status) = utilities.status(id) else {
            continue;
        };
        let kind = match (status.water, status.sewage) {
            (UtilityStatus::Disconnected, _) => BadgeKind::Disconnected,
            (UtilityStatus::Shortage, _) => BadgeKind::NoWater,
            (_, UtilityStatus::Shortage) => BadgeKind::NoSewage,
            _ => continue,
        };
        push(kind);
    }
    limit_markers(markers)
}

fn limit_markers(mut markers: Vec<ProblemMarker>) -> Vec<ProblemMarker> {
    if markers.len() > MAX_PROBLEM_MARKERS {
        markers.select_nth_unstable_by_key(MAX_PROBLEM_MARKERS, ProblemMarker::rank);
        markers.truncate(MAX_PROBLEM_MARKERS);
    }
    markers.sort_unstable_by_key(ProblemMarker::rank);
    markers
}

pub(super) fn render(uiworld: &UiWorld, markers: &[ProblemMarker], interactive: bool) {
    let camera = uiworld.camera().camera;
    let screen = AABB::new_ll_ur(Vec2::ZERO, vec2(camera.viewport_w, camera.viewport_h));
    let visible = markers
        .iter()
        .filter_map(|marker| {
            let (point, depth) = camera.project(marker.pos);
            (depth.is_finite() && depth > 0.0 && point.is_finite() && screen.contains(point))
                .then_some(Badge {
                    point,
                    depth,
                    kind: marker.kind,
                    building: marker.building,
                })
        })
        .collect();
    let textures = uiworld.read::<UiTextures>();
    let no_power_img = textures.get("no_power");
    let clinic_img = textures.service_icon(ServiceIcon::Clinic);
    // Other tools drag from a press on the world, so only the hand takes badge clicks.
    let hand = interactive && *uiworld.read::<Tool>() == Tool::Hand;
    let mut clicked = None;
    let mut inspect_building = None;
    for PlacedBadge {
        badge,
        point,
        count,
        ..
    } in place_badges(visible, screen)
    {
        reflow(
            Alignment::TOP_LEFT,
            Pivot::BOTTOM_CENTER,
            Dim2::pixels(point.x, point.y),
            || {
                let focus = badge.advisor_focus().filter(|_| hand);
                let building = hand && badge.kind.opens_building();
                if show_badge(
                    &badge,
                    count,
                    no_power_img,
                    clinic_img,
                    focus.is_some() || building,
                ) {
                    if building {
                        inspect_building = Some((badge.building, badge.kind));
                    } else {
                        clicked = focus;
                    }
                }
            },
        );
    }
    if let Some(focus) = clicked {
        uiworld.write::<ToastState>().open_advisor(focus);
    }
    if let Some((site, kind)) = inspect_building {
        uiworld.write::<InspectedBuilding>().e = Some(site);
        uiworld.write::<InspectedEntity>().e = None;
        uiworld.write::<FollowEntity>().0 = None;
        if kind == BadgeKind::WasteOverflow {
            *uiworld.write::<OverlayMode>() =
                OverlayMode::Coverage(prototypes::ServiceKind::Garbage);
        } else if kind.is_health() {
            *uiworld.write::<OverlayMode>() =
                OverlayMode::Coverage(prototypes::ServiceKind::Health);
        }
    }
}

/// Shows one badge. Returns whether a clickable badge was clicked.
/// Badges float over the world, so world tools act through them: cancel, placement and
/// bulldozing never see them as UI. Only the click target takes its left press.
fn show_badge(
    badge: &Badge,
    count: usize,
    no_power_img: TextureId,
    clinic_img: Option<TextureId>,
    clickable: bool,
) -> bool {
    pass_pointer(|| show_badge_content(badge, count, no_power_img, clinic_img, clickable))
}

fn show_badge_content(
    badge: &Badge,
    count: usize,
    no_power_img: TextureId,
    clinic_img: Option<TextureId>,
    clickable: bool,
) -> bool {
    let fill = secondary_container().with_alpha(0.93);
    let content = || {
        padxy(4.0, 1.0, || {
            if badge.kind == BadgeKind::Blackout {
                minrow(BADGE_ROW_SPACING, || {
                    let size = yakui::Vec2::splat(BLACKOUT_ICON_SIZE);
                    let mut image = yakui::widgets::Image::new(no_power_img, size);
                    image.color = Color::WHITE.with_alpha(0.7);
                    image.show();
                    if count > 1 {
                        yakui::widgets::Text::new(BADGE_TEXT_SIZE, format!("+{}", count - 1))
                            .show();
                    }
                });
            } else {
                let (label, short, color) = badge.kind.appearance();
                let mut text = if count > 1 {
                    yakui::widgets::Text::new(BADGE_TEXT_SIZE, format!("{} +{}", short, count - 1))
                } else {
                    let label = if badge.depth < COMPACT_BADGE_DEPTH {
                        label
                    } else {
                        short
                    };
                    yakui::widgets::Text::new(BADGE_TEXT_SIZE, label)
                };
                text.style.color = color;
                minrow(BADGE_ROW_SPACING, || {
                    if let Some(icon) = clinic_img.filter(|_| badge.kind.is_health()) {
                        yakui::widgets::Image::new(icon, yakui::Vec2::splat(14.0)).show();
                    }
                    text.show();
                });
            }
        });
    };
    if !clickable {
        round_rect(BADGE_RADIUS, fill, content);
        return false;
    }

    let dom = yakui::context::dom();
    let hit = dom.begin_widget::<BadgeHitWidget>(());
    let color = if hit.hovering {
        secondary_container()
    } else {
        fill
    };
    round_rect(BADGE_RADIUS, color, content);
    dom.end_widget::<BadgeHitWidget>(hit.id);
    hit.clicked
}

#[derive(Clone, Copy, Debug, Default)]
struct BadgeHit {
    hovering: bool,
    clicked: bool,
}

/// The click target of a badge. Badges float over the world, so it takes a left press on
/// the badge itself and lets everything else through: hover, the wheel, other buttons and
/// releases still reach the world underneath.
#[derive(Debug, Default)]
struct BadgeHitWidget(BadgeHit);

impl Widget for BadgeHitWidget {
    type Props<'a> = ();
    type Response = BadgeHit;

    fn new() -> Self {
        Self::default()
    }

    fn update(&mut self, _: Self::Props<'_>) -> Self::Response {
        BadgeHit {
            clicked: std::mem::take(&mut self.0.clicked),
            ..self.0
        }
    }

    fn event_interest(&self) -> EventInterest {
        EventInterest::MOUSE_INSIDE
    }

    fn event(&mut self, _: EventContext<'_>, event: &WidgetEvent) -> EventResponse {
        match event {
            WidgetEvent::MouseEnter => self.0.hovering = true,
            WidgetEvent::MouseLeave => self.0.hovering = false,
            WidgetEvent::MouseButtonChanged {
                button: MouseButton::One,
                down: true,
                inside: true,
                ..
            } => {
                self.0.clicked = true;
                return EventResponse::Sink;
            }
            _ => {}
        }
        EventResponse::Bubble
    }
}

fn place_badges(mut visible: Vec<Badge>, screen: AABB) -> Vec<PlacedBadge> {
    visible.sort_unstable_by_key(|badge| {
        (
            badge.kind.priority(),
            OrderedFloat(badge.depth),
            badge.building,
        )
    });

    let count_digits = visible.len().max(1).ilog10() as usize + 1;
    let mut placed: Vec<PlacedBadge> = Vec::new();
    for badge in visible {
        let footprint = badge.footprint(count_digits);
        let center = screen.center() - footprint.center();
        let point = badge
            .point
            .max((screen.ll - footprint.ll).min(center))
            .min((screen.ur - footprint.ur).max(center));

        if badge.depth >= COMPACT_BADGE_DEPTH {
            let bounds = footprint.offset(point);
            if let Some(anchor) = placed.iter_mut().find(|anchor| {
                anchor.badge.kind == badge.kind
                    && anchor.badge.depth >= COMPACT_BADGE_DEPTH
                    && bounds.intersects(&anchor.bounds)
            }) {
                anchor.count += 1;
                continue;
            }
        }

        let free = [
            vec2(0.0, 0.0),
            vec2(0.0, -22.0),
            vec2(-28.0, -22.0),
            vec2(28.0, -22.0),
            vec2(0.0, -44.0),
            vec2(0.0, 24.0),
        ]
        .into_iter()
        .find_map(|offset| {
            let point = point + offset;
            let bounds = footprint.offset(point);
            (screen.contains(bounds.ll)
                && screen.contains(bounds.ur)
                && !placed
                    .iter()
                    .any(|anchor| bounds.intersects(&anchor.bounds)))
            .then_some((point, bounds))
        });

        let (point, bounds) = match free {
            Some(position) => position,
            None => {
                if let Some(anchor) = placed.iter_mut().min_by_key(|anchor| {
                    (
                        anchor.badge.kind != badge.kind,
                        anchor.badge.kind == BadgeKind::Fire,
                        OrderedFloat(point.distance2(anchor.point)),
                    )
                }) {
                    anchor.count += 1;
                    continue;
                }
                // Even a viewport smaller than the first badge gets a cluster anchor.
                (point, footprint.offset(point))
            }
        };
        placed.push(PlacedBadge {
            badge,
            point,
            bounds,
            count: 1,
        });
    }
    placed
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn p9b_1d_full_depot_survives_the_viewport_cache_limit() {
        use crate::gui::overlays::tests::{garbage_city, garbage_schedule, tick_to_garbage_phase};
        use simulation::garbage::{seed_fixture_storage, ServiceTripPhase};
        use simulation::souls::development::{remove_site, RemovalCause};

        let (mut sim, depot, generator) = garbage_city();
        let mut schedule = garbage_schedule();
        tick_to_garbage_phase(&mut sim, &mut schedule, depot, ServiceTripPhase::Returning);
        seed_fixture_storage(&sim, depot, 200 * 256).unwrap();
        assert!(remove_site(&mut sim, generator, RemovalCause::Bulldoze));
        tick_to_garbage_phase(&mut sim, &mut schedule, depot, ServiceTripPhase::Unloading);
        let mut candidates =
            vec![(BuildingID::default(), Vec3::ZERO, 100.0); MAX_CACHED_CANDIDATES];
        candidates.push((depot, Vec3::X, 100.0));
        let markers = capture_status(&sim, &sim.map(), &candidates);
        assert!(markers
            .iter()
            .any(|marker| marker.building == depot && marker.kind == BadgeKind::GarbageDepotFull));
    }

    #[test]
    fn uxfix_badges_focus_only_the_notification_of_their_own_problem() {
        use NotificationKind as N;
        for (kind, notification) in [
            (BadgeKind::Fire, Some(N::Fire)),
            (BadgeKind::Blackout, Some(N::Blackout)),
            (BadgeKind::NoWater, Some(N::NoWater)),
            (BadgeKind::NoSewage, Some(N::NoSewage)),
            // No notification reports a disconnected building.
            (BadgeKind::Disconnected, None),
        ] {
            let badge = Badge {
                point: Vec2::ZERO,
                depth: 100.0,
                kind,
                building: BuildingID::default(),
            };
            let focus = badge.advisor_focus();
            assert_eq!(focus.map(|focus| focus.kind), notification, "{kind:?}");
            assert!(focus.is_none_or(|focus| focus.daytime.is_none()
                && focus.target == Some(AlertTarget::Building(badge.building))));
        }
    }

    /// Lays out one badge at the centre of a small viewport. Returns its rect and
    /// whether it reported a click.
    fn badge_frame(ui: &mut yakui::Yakui, kind: BadgeKind, clickable: bool) -> (yakui::Rect, bool) {
        let badge = Badge {
            point: vec2(100.0, 50.0),
            depth: 100.0,
            kind,
            building: BuildingID::default(),
        };
        ui.start();
        let mut clicked = false;
        let reflowed = reflow(
            Alignment::TOP_LEFT,
            Pivot::BOTTOM_CENTER,
            Dim2::pixels(100.0, 50.0),
            || clicked = show_badge(&badge, 1, TextureId::User(0), None, clickable),
        );
        goryak::render_tooltip();
        ui.finish();
        let badge = ui.dom().get(reflowed.id).unwrap().children[0];
        let rect = ui.layout_dom().get(badge).unwrap().rect;
        (rect, clicked)
    }

    #[test]
    fn uxfix_badges_take_only_a_left_click_on_themselves() {
        use yakui::event::Event;
        use yakui::input::MouseButton;

        let button = |button, down| Event::MouseButtonChanged { button, down };
        for (kind, clickable) in [
            (BadgeKind::Fire, true),
            (BadgeKind::Fire, false),
            (BadgeKind::NoWater, true),
            (BadgeKind::GarbageDepotFull, true),
            (BadgeKind::WasteOverflow, true),
            (BadgeKind::ClinicOverloaded, true),
            (BadgeKind::SevereCaseUntreated, true),
        ] {
            let mut ui = yakui::Yakui::new();
            let viewport = yakui::Vec2::new(200.0, 100.0);
            ui.set_surface_size(viewport);
            ui.set_unscaled_viewport(yakui::Rect::from_pos_size(yakui::Vec2::ZERO, viewport));
            let (rect, _) = badge_frame(&mut ui, kind, clickable);
            assert!(rect.size().x > 0.0 && rect.size().x < 120.0, "{rect:?}");
            let centre = rect.pos() + rect.size() * 0.5;
            ui.handle_event(Event::CursorMoved(Some(centre)));
            badge_frame(&mut ui, kind, clickable);

            // Camera drags, zoom and right-click cancel reach the world.
            for button_event in [
                button(MouseButton::Two, true),
                button(MouseButton::Two, false),
                button(MouseButton::Three, true),
                button(MouseButton::Three, false),
            ] {
                let shown = format!("{button_event:?}");
                assert!(!ui.handle_event(button_event), "{kind:?} sank {shown}");
            }
            assert!(!ui.handle_event(Event::MouseScroll {
                delta: yakui::Vec2::new(0.0, 1.0)
            }));

            let sunk = ui.handle_event(button(MouseButton::One, true));
            assert_eq!(sunk, clickable, "{kind:?} left press");
            assert!(!ui.handle_event(button(MouseButton::One, false)));
            assert_eq!(badge_frame(&mut ui, kind, clickable).1, clickable);

            // Beside the badge nothing is taken.
            let beside = rect.pos() + yakui::Vec2::new(rect.size().x + 3.0, rect.size().y * 0.5);
            ui.handle_event(Event::CursorMoved(Some(beside)));
            badge_frame(&mut ui, kind, clickable);
            assert!(!ui.handle_event(button(MouseButton::One, true)));
            assert!(!ui.handle_event(button(MouseButton::One, false)));
        }
    }

    #[test]
    fn finalnative_badges_never_block_cancel_placement_or_bulldozing() {
        use crate::inputmap::{Bindings, InputAction, InputMap};
        use engine::{InputContext, MouseButton};

        let right_button = |input_map: &mut InputMap, held: bool, screen: yakui::Vec2| {
            let mut input = InputContext::default();
            if held {
                input.mouse.pressed.insert(MouseButton::Right);
            }
            input.mouse.screen = vec2(screen.x, screen.y);
            input_map.prepare_frame(&input, true, true);
        };
        for (kind, clickable) in [
            (BadgeKind::Fire, true),
            (BadgeKind::Fire, false),
            (BadgeKind::Blackout, true),
            (BadgeKind::Blackout, false),
            (BadgeKind::Disconnected, false),
        ] {
            let mut ui = yakui::Yakui::new();
            let viewport = yakui::Vec2::new(200.0, 100.0);
            ui.set_surface_size(viewport);
            ui.set_unscaled_viewport(yakui::Rect::from_pos_size(yakui::Vec2::ZERO, viewport));
            let (rect, _) = badge_frame(&mut ui, kind, clickable);
            let centre = rect.pos() + rect.size() * 0.5;
            ui.handle_event(yakui::event::Event::CursorMoved(Some(centre)));
            badge_frame(&mut ui, kind, clickable);
            ui.paint();

            // Placement and bulldozing test the same point before acting.
            assert!(
                !goryak::pointer_over_ui(centre.x, centre.y),
                "{kind:?} clickable={clickable} blocks the world"
            );

            let mut input_map = InputMap::default();
            input_map.build_input_tree(&mut Bindings::default());
            right_button(&mut input_map, true, centre);
            right_button(&mut input_map, false, centre);
            assert!(
                input_map.just_act.contains(&InputAction::Cancel),
                "{kind:?} clickable={clickable} swallowed a right click"
            );
        }
    }

    #[test]
    fn client_max_saturated_problem_markers_keep_incidents_and_nearby_badges() {
        let marker = |kind, distance| ProblemMarker {
            pos: Vec3::X * distance,
            depth: distance,
            kind,
            building: BuildingID::default(),
        };
        let mut markers: Vec<_> = (0..MAX_PROBLEM_MARKERS * 5)
            .map(|_| marker(BadgeKind::NoWater, 100.0))
            .collect();
        markers.extend([
            marker(BadgeKind::NoWater, 2.0),
            marker(BadgeKind::Blackout, 10.0),
            marker(BadgeKind::Fire, 20.0),
        ]);
        let bounded = limit_markers(markers);
        assert_eq!(bounded.len(), MAX_PROBLEM_MARKERS);
        assert_eq!(bounded[0].kind, BadgeKind::Fire);
        assert_eq!(bounded[1].kind, BadgeKind::Blackout);
        assert_eq!(bounded[2].pos, Vec3::X * 2.0);
    }

    #[test]
    fn fires_take_priority_and_collisions_cluster() {
        let point = vec2(80.0, 25.0);
        let screen = AABB::new_ll_ur(Vec2::ZERO, vec2(160.0, 60.0));
        let mut visible = vec![
            Badge {
                point,
                depth: 100.0,
                kind: BadgeKind::NoWater,
                building: BuildingID::default(),
            },
            Badge {
                point,
                depth: 100.0,
                kind: BadgeKind::Blackout,
                building: BuildingID::default(),
            },
        ];
        visible.extend((0..3).map(|_| Badge {
            point,
            depth: 200.0,
            kind: BadgeKind::Fire,
            building: BuildingID::default(),
        }));

        let placed = place_badges(visible, screen);
        assert_eq!(placed[0].point, point);
        assert_eq!(placed.len(), 2);
        assert!(placed
            .iter()
            .all(|anchor| anchor.badge.kind == BadgeKind::Fire));
        assert_eq!(placed.iter().map(|anchor| anchor.count).sum::<usize>(), 5);
        assert!(!placed[0].bounds.intersects(&placed[1].bounds));
    }

    #[test]
    fn compact_blackouts_cluster_and_leave_room_for_utility_badges() {
        let screen = AABB::new_ll_ur(Vec2::ZERO, vec2(160.0, 90.0));
        let placed = place_badges(
            vec![
                Badge {
                    point: vec2(80.0, 45.0),
                    depth: 1200.0,
                    kind: BadgeKind::Blackout,
                    building: BuildingID::default(),
                },
                Badge {
                    point: vec2(80.0, 45.0),
                    depth: 1200.0,
                    kind: BadgeKind::Blackout,
                    building: BuildingID::default(),
                },
                Badge {
                    point: vec2(110.0, 45.0),
                    depth: 1300.0,
                    kind: BadgeKind::NoWater,
                    building: BuildingID::default(),
                },
            ],
            screen,
        );

        assert_eq!(placed.len(), 2);
        assert_eq!(placed[0].badge.kind, BadgeKind::Blackout);
        assert_eq!(placed[0].count, 2);
        assert_eq!(placed[1].badge.kind, BadgeKind::NoWater);
        assert!(!placed[0].bounds.intersects(&placed[1].bounds));
    }
}
