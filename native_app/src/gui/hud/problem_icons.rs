use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};
use std::task::Poll;

use geom::{vec2, Camera, Intersect, Vec2, Vec3, AABB};
use goryak::{minrow, padxy, pass_pointer, round_rect, secondary_container};
use ordered_float::OrderedFloat;
use simulation::garbage::{GarbageFleet, WasteBook};
use simulation::info_views::WorkKind;
use simulation::map::{BuildingID, Map, ProjectFilter, ProjectKind, SpatialPickCursor};
use simulation::map_dynamic::{
    active_business, effective_load, BuildingInfos, ElectricityFlow, SiteUtilityReader,
    UtilityStatus,
};
use simulation::souls::events::ServiceIncidents;
use simulation::souls::residence::Residences;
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
            Self::Blackout => ("No power", "", Color::rgb(255, 226, 120)),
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
            // The icon stands for the short label.
            let (label, ..) = self.kind.appearance();
            let single = if self.depth < COMPACT_BADGE_DEPTH {
                label.len()
            } else {
                0
            };
            BLACKOUT_ICON_SIZE
                + BADGE_ROW_SPACING
                + glyph_width * single.max(1 + count_digits) as f32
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

#[derive(Clone, Copy)]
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

#[derive(PartialEq)]
struct CandidateKey {
    world: u64,
    map_epoch: u64,
    bounds: AABB,
}

struct CandidatePage {
    key: CandidateKey,
    cursor: Option<SpatialPickCursor>,
    seen: BTreeSet<BuildingID>,
    building: Option<BuildingID>,
    pipes: crate::gui::overlays::cache::UtilitySamples,
    markers: BTreeMap<(u8, OrderedFloat<f32>, BuildingID, u8), ProblemMarker>,
    completed: Vec<ProblemMarker>,
}

impl CandidatePage {
    fn new(key: CandidateKey) -> Self {
        Self {
            cursor: SpatialPickCursor::new(key.bounds),
            key,
            seen: BTreeSet::new(),
            building: None,
            pipes: Default::default(),
            markers: BTreeMap::new(),
            completed: Vec::new(),
        }
    }

    fn keep(&mut self, marker: ProblemMarker) {
        let (priority, depth, building) = marker.rank();
        self.markers
            .insert((priority, depth, building, marker.kind as u8), marker);
        if self.markers.len() > MAX_PROBLEM_MARKERS {
            self.markers.pop_last();
        }
    }
}

thread_local! {
    static CANDIDATES: RefCell<Option<CandidatePage>> = const { RefCell::new(None) };
}

pub(super) fn capture(
    sim: &Simulation,
    camera: &Camera,
    generation: u64,
    map_epoch: u64,
) -> Vec<ProblemMarker> {
    capture_with(
        sim,
        camera,
        generation,
        map_epoch,
        &mut crate::gui::overlays::cache::reference_frame_meter(),
    )
}

fn capture_with(
    sim: &Simulation,
    camera: &Camera,
    generation: u64,
    map_epoch: u64,
    meter: &mut simulation::info_views::WorkMeter,
) -> Vec<ProblemMarker> {
    use crate::gui::overlays::cache::HUD_PAGE_PENDING;
    HUD_PAGE_PENDING.set(false);
    let map = sim.map();
    let Some(visible) = view::bounds(camera, &map) else {
        return Vec::new();
    };
    let floor = |v: f32| (v / 256.0).floor() * 256.0;
    let ceil = |v: f32| (v / 256.0).ceil() * 256.0;
    let bounds = AABB::new_ll_ur(
        vec2(floor(visible.ll.x), floor(visible.ll.y)),
        vec2(ceil(visible.ur.x), ceil(visible.ur.y)),
    );
    let key = CandidateKey {
        world: generation,
        map_epoch,
        bounds,
    };
    let screen = AABB::new_ll_ur(Vec2::ZERO, vec2(camera.viewport_w, camera.viewport_h));
    CANDIDATES.with_borrow_mut(|cache| {
        let page = if let Some(page) = cache.as_mut().filter(|page| page.key == key) {
            page
        } else {
            cache.insert(CandidatePage::new(key))
        };
        let fires = sim.read::<ServiceIncidents>();
        let power = sim.read::<ElectricityFlow>();
        let infos = sim.read::<BuildingInfos>();
        let homes = sim.read::<Residences>();
        if page.cursor.is_none() {
            page.cursor = SpatialPickCursor::new(page.key.bounds);
        }
        while let Some(cursor) = &mut page.cursor {
            if page.building.is_none() {
                match cursor.next(map.spatial_map(), ProjectFilter::BUILDING, meter) {
                    Poll::Pending => break,
                    Poll::Ready(None) => {
                        page.completed = std::mem::take(&mut page.markers).into_values().collect();
                        page.seen.clear();
                        page.cursor = None;
                        break;
                    }
                    Poll::Ready(Some(ProjectKind::Building(id))) if page.seen.insert(id) => {
                        page.building = Some(id);
                    }
                    Poll::Ready(Some(_)) => continue,
                }
            }
            if !meter.spend(WorkKind::Projection, 1) {
                break;
            }
            let id = page.building.take().unwrap();
            let building = &map.buildings()[id];
            let pos = building.obb.center().z(building.height + 27.0);
            let (point, depth) = camera.project(pos);
            if !(depth.is_finite() && depth > 0.0 && point.is_finite() && screen.contains(point)) {
                continue;
            }
            let marker = |kind| ProblemMarker {
                pos,
                depth,
                building: id,
                kind,
            };
            if fires.incident(id).is_some() {
                page.keep(marker(BadgeKind::Fire));
            }
            let network = map
                .electricity
                .net_id(id)
                .filter(|_| !building.is_orphaned());
            let blackout = network.is_some_and(|net| power.blackout(net));
            if blackout {
                page.keep(marker(BadgeKind::Blackout));
            }
            let load = effective_load(
                building,
                homes.by_building.get(&id),
                active_business(building, &infos, sim.world()),
            );
            if load.water_demand() == 0.0 && load.sewage_demand() == 0.0 {
                continue;
            }
            let Some(network) = network else {
                page.keep(marker(BadgeKind::Disconnected));
                continue;
            };
            let totals = match page.pipes.sample(sim, &map, network, meter) {
                Poll::Ready(sample) => sample.and_then(|sample| sample.utility_totals),
                // Resume on this building once the proof has its next grant.
                Poll::Pending => {
                    page.building = Some(id);
                    break;
                }
            };
            if let Some(totals) = totals {
                if !totals.has_water() {
                    if blackout {
                        // Pumps that would cover the demand only wait for power.
                        match page.pipes.pumps_cover(sim, &map, network, totals, meter) {
                            Poll::Ready(true) => continue,
                            Poll::Ready(false) => {}
                            Poll::Pending => {
                                page.building = Some(id);
                                break;
                            }
                        }
                    }
                    page.keep(marker(BadgeKind::NoWater));
                } else if !totals.has_sewage() {
                    page.keep(marker(BadgeKind::NoSewage));
                }
            }
        }
        HUD_PAGE_PENDING.set(page.cursor.is_some());
        if page.cursor.is_some() && page.completed.is_empty() {
            page.markers.values().copied().collect()
        } else {
            page.completed.clone()
        }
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
                    let (label, _, color) = badge.kind.appearance();
                    if count > 1 {
                        yakui::widgets::Text::new(BADGE_TEXT_SIZE, format!("+{}", count - 1))
                            .show();
                    } else if badge.depth < COMPACT_BADGE_DEPTH {
                        let mut text = yakui::widgets::Text::new(BADGE_TEXT_SIZE, label);
                        text.style.color = color;
                        text.show();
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
        let mut candidates = {
            // The viewport pass keeps at most this many candidates per page;
            // overflow it so the depot badge cannot be crowded out.
            const MAX_CACHED_CANDIDATES: usize = 16_384;
            vec![(BuildingID::default(), Vec3::ZERO, 100.0); MAX_CACHED_CANDIDATES]
        };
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
    fn p12_f1_hud_badges_resume_a_pending_utility_proof() {
        use crate::gui::overlays::cache::{fixtures::view_ui, reference_work, HUD_PAGE_PENDING};
        use crate::gui::overlays::OverlayMode;
        use geom::{Vec2, OBB};
        use prototypes::{GameTime, GoodsCompanyID, Tick};
        use scenarios::{
            builders::{fill_houses, grid_city},
            ScenarioCtx,
        };
        use simulation::economy::balance::DEMAND_INTERVAL_TICKS;
        use simulation::info_views::WorkMeter;
        use simulation::map::{BuildingKind, Map};
        use simulation::map_dynamic::{electricity_flow_system, utility_flow_update};
        use simulation::SimulationOptions;

        // Must pass alone (nextest): set the cwd and init the registries.
        crate::init::ensure_test_env();
        let mut test = ScenarioCtx::new(SimulationOptions {
            terrain_size: 1,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        grid_city(&mut test, vec2(150.0, 150.0), 2, 2, 160.0);
        let house = fill_houses(&mut test, 1)[0];
        test.run_ticks(1);
        *test.sim.write::<GameTime>() = GameTime::new(Tick(DEMAND_INTERVAL_TICKS + 1));
        let (world, resources) = test.sim.unrestricted_world_res().unwrap();
        electricity_flow_system(world, resources);
        utility_flow_update(&mut test.sim);
        // A solar panel on no road changes the graph, so the sample needs proving.
        let panel = GoodsCompanyID::new("solar-panel");
        test.sim
            .write::<Map>()
            .build_special_building(
                &OBB::new(vec2(60.0, 60.0), Vec2::X, 20.0, 20.0),
                BuildingKind::GoodsCompany(panel),
                panel.prototype().bgen,
                None,
                None,
            )
            .unwrap();

        let ui = view_ui(vec2(310.0, 310.0), 300.0, OverlayMode::Off);
        let camera = ui.camera().camera;
        let (mut waited, mut markers) = (false, Vec::new());
        for frame in 0..64 {
            // A grant too small to prove the network in one frame.
            let mut meter = WorkMeter::new(reference_work().with(WorkKind::Membership, 24));
            markers = capture_with(&test.sim, &camera, 1, 1, &mut meter);
            waited |= CANDIDATES
                .with_borrow(|page| page.as_ref().is_some_and(|page| page.building.is_some()));
            if !HUD_PAGE_PENDING.get() {
                assert!(frame > 0);
                break;
            }
        }
        assert!(!HUD_PAGE_PENDING.get(), "the page never completed");
        assert!(waited, "the proof was never pending");
        assert!(markers
            .iter()
            .any(|marker| marker.kind == BadgeKind::NoWater && marker.building == house));
    }

    #[test]
    fn polish17_a_blackout_hides_the_water_shortage_it_causes() {
        use crate::gui::overlays::cache::{fixtures::view_ui, reference_work, HUD_PAGE_PENDING};
        use prototypes::{GameTime, Tick};
        use scenarios::builders::{grid_city, place_company};
        use scenarios::ScenarioCtx;
        use simulation::economy::balance::DEMAND_INTERVAL_TICKS;
        use simulation::info_views::WorkMeter;
        use simulation::map_dynamic::{electricity_flow_system, utility_flow_update};
        use simulation::souls::goods_company::company_soul;
        use simulation::{HumanID, SimulationOptions, SoulID};

        crate::init::ensure_test_env();
        let mut test = ScenarioCtx::new(SimulationOptions {
            terrain_size: 1,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        grid_city(&mut test, vec2(150.0, 150.0), 2, 2, 320.0);
        // The bakery needs power and water, and nothing on this grid makes power.
        let shop = place_company(&mut test, "bakery", vec2(310.0, 190.0)).unwrap();
        let pump = place_company(&mut test, "water-pump", vec2(310.0, 430.0)).unwrap();
        let sim = &mut test.sim;
        let mut open = |building| {
            if let Some(SoulID::GoodsCompany(owner)) = sim.read::<BuildingInfos>().owner(building) {
                return owner;
            }
            let kind = sim.map().buildings()[building].kind.as_goods_company();
            match company_soul(sim, building, kind.unwrap()) {
                Some(SoulID::GoodsCompany(company)) => company,
                _ => panic!("missing operator"),
            }
        };
        let (bakery, waterworks) = (open(shop), open(pump));
        let badges = |sim: &mut Simulation, staff: usize| {
            let workers = |count| vec![HumanID::default(); count];
            let world = sim.world_mut_unchecked();
            world.companies[bakery].workers.0 = workers(1);
            world.companies[waterworks].workers.0 = workers(staff);
            *sim.write::<GameTime>() = GameTime::new(Tick(DEMAND_INTERVAL_TICKS + 1));
            let (world, resources) = sim.unrestricted_world_res().unwrap();
            electricity_flow_system(world, resources);
            utility_flow_update(sim);
            let ui = view_ui(
                vec2(310.0, 310.0),
                400.0,
                crate::gui::overlays::OverlayMode::Off,
            );
            let camera = ui.camera().camera;
            CANDIDATES.with_borrow_mut(|page| *page = None);
            for _ in 0..64 {
                // Too little to scan the network in one frame.
                let mut meter = WorkMeter::new(reference_work().with(WorkKind::Membership, 24));
                let markers = capture_with(sim, &camera, 1, 1, &mut meter);
                if !HUD_PAGE_PENDING.get() {
                    let mut kinds: Vec<_> = markers
                        .iter()
                        .filter(|marker| marker.building == shop)
                        .map(|marker| marker.kind)
                        .collect();
                    kinds.sort_by_key(|kind| kind.priority());
                    return kinds;
                }
            }
            panic!("the page never completed");
        };

        let full = prototypes::GoodsCompanyID::new("water-pump")
            .prototype()
            .n_workers as usize;
        assert!(full > 0);
        assert_eq!(badges(sim, full), [BadgeKind::Blackout]);
        // Without staff the pump would not run with power either.
        assert_eq!(badges(sim, 0), [BadgeKind::Blackout, BadgeKind::NoWater]);
    }

    #[test]
    fn polish17_the_blackout_badge_says_no_power() {
        let badge = |depth| Badge {
            point: vec2(100.0, 50.0),
            depth,
            kind: BadgeKind::Blackout,
            building: BuildingID::default(),
        };
        for (depth, words) in [(100.0, true), (COMPACT_BADGE_DEPTH, false)] {
            let badge = badge(depth);
            let mut ui = yakui::Yakui::new();
            let viewport = yakui::Vec2::new(200.0, 100.0);
            ui.set_surface_size(viewport);
            ui.set_unscaled_viewport(yakui::Rect::from_pos_size(yakui::Vec2::ZERO, viewport));
            ui.start();
            let shown = reflow(
                Alignment::TOP_LEFT,
                Pivot::BOTTOM_CENTER,
                Dim2::pixels(100.0, 50.0),
                || {
                    show_badge(&badge, 1, TextureId::User(0), None, false);
                },
            );
            ui.finish();
            let id = ui.dom().get(shown.id).unwrap().children[0];
            let (mut texts, mut open) = (String::new(), vec![id]);
            while let Some(id) = open.pop() {
                let node = ui.dom().get(id).unwrap();
                if let Some(text) = node.widget.downcast_ref::<yakui::widgets::TextWidget>() {
                    texts += &format!("{text:?}");
                }
                open.extend(node.children.iter().copied());
            }
            assert_eq!(texts.contains("No power"), words, "{depth}: {texts}");
            // Placement reserves at least what the badge covers.
            let width = ui.layout_dom().get(id).unwrap().rect.size().x;
            let reserved = badge.footprint(1);
            assert!(width <= reserved.ur.x - reserved.ll.x, "{width}");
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
