use std::collections::BTreeSet;
use std::sync::Arc;

use common::FastSet;

use crate::gui::selectable::{PickRay, VehiclePicker};
use crate::gui::specialbuilding::SpecialBuildingResource;
use crate::gui::windows::settings::Settings;
use crate::gui::{overlays::land_tiles::show_edit_error, ErrorTooltip, Tool};
use crate::inputmap::{Bindings, DeckPicker, InputAction, InputMap, SurfaceHits, UnitInput};
use crate::rendering::building_props::{pick_prop, ChunkProps, PropPick};
use crate::rendering::immediate::ImmediateDraw;
use crate::uiworld::UiWorld;
use engine::MouseButton;
use geom::{Camera, LinearColor, Ray3, Vec2, Vec3};
use prototypes::Money;
use simulation::map::{
    BuildingID, BuildingKind, Intersection, IntersectionID, Map, MapProject, ProjectFilter,
    ProjectKind, RemovedProps, Road, RoadID, Turn, ROAD_Z_OFFSET,
};
use simulation::souls::demolition::{demolition_quote, demolition_status};
use simulation::world_command::{WorldCommand, WorldCommands};
use simulation::Simulation;

#[derive(Default)]
pub struct BulldozerState {
    gesture: Gesture,
    initiating_button: Option<MouseButton>,
    previous_buttons: FastSet<MouseButton>,
    press_order: Vec<MouseButton>,
    /// Demolitions and prop removals that wait for the player's confirmation.
    pub(crate) pending_demolitions: Vec<WorldCommand>,
    /// The props the drawn chunks place, handed over by the renderer.
    props: Vec<Arc<ChunkProps>>,
}

/// Throttle stamp for the auto-bulldoze sweep; lives in world resources so a
/// world reset clears it along with everything else.
#[derive(Debug, Default)]
pub(crate) struct AutoBulldozeState {
    last_pass: Option<u64>,
    pending: Vec<WorldCommand>,
}

/// One sweep pass per game minute of sim time (~2 s at 1x speed).
const AUTO_BULLDOZE_PASS_TICKS: u64 = prototypes::TICKS_PER_MINUTE;
/// Demolitions one pass may stage; caps how fast the toggle clears a city.
const AUTO_BULLDOZE_MAX_PER_PASS: usize = 8;

fn can_auto_bulldoze(uiworld: &UiWorld) -> bool {
    uiworld.read::<Settings>().auto_bulldoze_abandoned
        && uiworld.commands().is_empty()
        && uiworld
            .read::<BulldozerState>()
            .pending_demolitions
            .is_empty()
        && uiworld
            .read::<super::roadbuild::RoadBuildResource>()
            .pending_replacement
            .is_none()
        && uiworld
            .read::<super::roadeditor::RoadEditorResource>()
            .placement
            .is_none()
}

/// The HUD runs after the sweep. Give its final commands and confirmations
/// priority, then discard any unsubmitted orders with the frame.
pub(crate) fn finish_auto_bulldoze(uiworld: &UiWorld) {
    let orders = std::mem::take(&mut uiworld.write::<AutoBulldozeState>().pending);
    if !orders.is_empty() && can_auto_bulldoze(uiworld) {
        uiworld.commands().extend(orders);
    }
}

/// Player opt-in (`Settings::auto_bulldoze_abandoned`, default off): scan for
/// abandoned growables and stage ordinary `MapStartDemolition` commands for
/// them, keeping the recorded command stream the single source of truth.
/// Client-side only - no sim state and no saved setting is involved. Called
/// from the frame loop behind the same authoring gates as every other tool;
/// sites with an active demolition job, sitting in the bulldozer's
/// unconfirmed stack, or already queued in this frame's commands are left
/// alone.
pub(crate) fn auto_bulldoze_sweep(sim: &Simulation, uiworld: &UiWorld) {
    if !can_auto_bulldoze(uiworld) {
        return;
    }
    let now = sim.get_tick();
    if uiworld
        .read::<AutoBulldozeState>()
        .last_pass
        .is_some_and(|last| now.saturating_sub(last) < AUTO_BULLDOZE_PASS_TICKS)
    {
        return;
    }
    let map = sim.map();
    let targets: BTreeSet<_> = map
        .buildings()
        .iter()
        .filter_map(|(id, building)| {
            (building.is_abandoned_growable()
                && matches!(
                    building.kind,
                    BuildingKind::House | BuildingKind::GoodsCompany(_)
                ))
            .then_some(id)
        })
        .collect();
    drop(map);
    let mut funds = sim.read::<simulation::economy::Government>().money;
    let mut staged = Vec::new();
    for site in targets {
        if demolition_status(sim, site).is_some() {
            continue;
        }
        let Ok(preview) = demolition_quote(sim, site) else {
            continue;
        };
        if preview.quote.price > funds {
            continue;
        }
        let command = WorldCommand::MapStartDemolition {
            site,
            quote: preview.quote,
        };
        if command.preview(sim).is_err() {
            continue;
        }
        funds -= preview.quote.price;
        staged.push(command);
        if staged.len() == AUTO_BULLDOZE_MAX_PER_PASS {
            break;
        }
    }
    let mut state = uiworld.write::<AutoBulldozeState>();
    state.last_pass = Some(now);
    state.pending = staged;
}

#[derive(Default)]
enum Gesture {
    #[default]
    Idle,
    Cancelled,
    Sweeping {
        previous: Vec2,
        removed: BTreeSet<ProjectKind>,
    },
}

impl BulldozerState {
    pub(crate) fn record_press_order(&mut self, events: &[egui::Event]) {
        self.press_order.clear();
        for event in events {
            let egui::Event::PointerButton {
                button, pressed, ..
            } = event
            else {
                continue;
            };
            let button = match button {
                egui::PointerButton::Primary => MouseButton::Left,
                egui::PointerButton::Secondary => MouseButton::Right,
                egui::PointerButton::Middle => MouseButton::Middle,
                egui::PointerButton::Extra1 => MouseButton::Other(4),
                egui::PointerButton::Extra2 => MouseButton::Other(5),
            };
            if *pressed {
                if !self.press_order.contains(&button) {
                    self.press_order.push(button);
                }
            } else {
                self.press_order.retain(|&pending| pending != button);
            }
        }
    }

    /// Keeps the props the drawn chunks place. Called every frame while bulldozing, so the held
    /// list is only rebuilt when a chunk's props are not the very ones it already has.
    pub(crate) fn set_drawn_props<'a>(
        &mut self,
        props: impl Iterator<Item = &'a Arc<ChunkProps>> + Clone,
    ) {
        let same = self.props.len() == props.clone().count()
            && self
                .props
                .iter()
                .zip(props.clone())
                .all(|(held, drawn)| Arc::ptr_eq(held, drawn));
        if !same {
            self.props = props.cloned().collect();
        }
    }

    pub fn reset_gesture(&mut self) {
        self.reset_stroke();
        self.pending_demolitions.clear();
    }

    fn reset_stroke(&mut self) {
        self.gesture = Gesture::Idle;
        self.initiating_button = None;
        self.previous_buttons.clear();
        self.press_order.clear();
    }

    fn cancel(&mut self, held: bool) {
        if held {
            self.gesture = Gesture::Cancelled;
        } else {
            self.reset_stroke();
        }
    }

    fn drag_pressed(
        &mut self,
        pointer: &engine::PointerFrame,
        binding_order: impl Fn(MouseButton) -> Option<usize>,
        selecting: bool,
        just_selected: bool,
    ) -> bool {
        if self.initiating_button.is_some_and(|button| {
            pointer.released_buttons.contains(&button) || !pointer.held_buttons.contains(&button)
        }) {
            self.gesture = Gesture::Idle;
            self.initiating_button = None;
        }

        // InputMap only reports transitions of the aggregate Select action. A
        // newly held binding can start a stroke even when Select stayed active.
        let fresh = |button| {
            !self.previous_buttons.contains(&button) || pointer.released_buttons.contains(&button)
        };
        let button = pointer
            .held_buttons
            .iter()
            .filter_map(|&button| {
                let binding = binding_order(button)?;
                let press = self
                    .press_order
                    .iter()
                    .position(|&pressed| pressed == button);
                // egui reports the common buttons in event order. Binding order
                // breaks ties for physical buttons it does not report.
                Some((
                    (!fresh(button), press.unwrap_or(usize::MAX), binding, button),
                    button,
                ))
            })
            .min_by_key(|&(priority, _)| priority)
            .map(|(_, button)| button);
        let pressed =
            matches!(self.gesture, Gesture::Idle) && (just_selected || button.is_some_and(fresh));
        self.previous_buttons.clone_from(&pointer.held_buttons);
        if pressed {
            self.initiating_button = button;
        }
        selecting && pressed
    }

    fn update_drag(
        &mut self,
        held: bool,
        pressed: bool,
        current: Vec2,
        sim: &Simulation,
        mut project: impl FnMut(Vec2) -> Option<MapProject>,
        commands: &mut WorldCommands,
    ) {
        if !held {
            self.reset_stroke();
            return;
        }

        if pressed && matches!(self.gesture, Gesture::Idle) {
            self.gesture = Gesture::Sweeping {
                previous: current,
                removed: BTreeSet::new(),
            };
        }

        let Gesture::Sweeping { previous, removed } = &mut self.gesture else {
            return;
        };
        let mut interrupted = false;
        let targets = sweep_targets(*previous, current, |point| {
            let hit = project(point).filter(|hit| hit.pos.is_finite());
            interrupted |= hit.is_none();
            hit
        });

        for target in targets {
            // Road removal already removes both endpoints if they have no roads left.
            // Queuing an intersection too would cascade into duplicate removals.
            if removed.insert(target) {
                queue_target(sim, target, commands);
            }
        }
        if interrupted {
            self.cancel(true);
        } else {
            *previous = current;
        }
    }
}

fn drag_filter() -> ProjectFilter {
    ProjectFilter::ROAD | ProjectFilter::BUILDING
}

/// Visit targets in stroke order, stopping at a UI hit or a missing terrain projection.
fn sweep_targets(
    previous: Vec2,
    current: Vec2,
    mut project: impl FnMut(Vec2) -> Option<MapProject>,
) -> Vec<ProjectKind> {
    const MAX_STEP_PX: f32 = 8.0;
    let distance = (current - previous).mag();
    if !distance.is_finite() {
        return Vec::new();
    }
    let steps = (distance / MAX_STEP_PX).ceil() as usize;
    let mut seen = BTreeSet::new();
    let mut targets = Vec::new();
    for step in 0..=steps {
        let point = previous.lerp(current, step as f32 / steps.max(1) as f32);
        let Some(hit) = project(point).filter(|hit| hit.pos.is_finite()) else {
            break;
        };
        let target = hit.kind;
        if target != ProjectKind::Ground && seen.insert(target) {
            targets.push(target);
        }
    }
    targets
}

fn over_ui(point: Vec2) -> bool {
    goryak::pointer_over_ui(point.x, point.y) || engine::pointer_over_egui(point)
}

fn screen_ray(camera: &Camera, point: Vec2) -> Option<Ray3> {
    if !point.is_finite()
        || point.x < 0.0
        || point.y < 0.0
        || point.x >= camera.viewport_w
        || point.y >= camera.viewport_h
        || over_ui(point)
    {
        return None;
    }

    camera.unproj_ray(point)
}

fn project_target(
    map: &Map,
    picker: &mut DeckPicker<'_>,
    ray: Ray3,
    filter: ProjectFilter,
) -> Option<MapProject> {
    let hits = SurfaceHits::cast(map.environment(), ray);
    if let Some(deck) = picker.pick(ray, &hits, filter) {
        return Some(deck);
    }
    if let Some(water) = hits.water {
        return Some(MapProject {
            pos: water.point,
            kind: ProjectKind::Ground,
        });
    }
    let (ground, _) = hits.ground?;
    Some(map.project(
        ground,
        0.0,
        filter - ProjectFilter::ROAD - ProjectFilter::INTER,
    ))
}

fn removal_candidate(sim: &Simulation, target: ProjectKind) -> Option<WorldCommand> {
    Some(match target {
        ProjectKind::Intersection(id) => WorldCommand::MapRemoveIntersection(id),
        ProjectKind::Road(id) => WorldCommand::MapRemoveRoad(id),
        ProjectKind::Building(site) => {
            let kind = sim.map().get(site)?.kind;
            if matches!(kind, BuildingKind::ParkingGarage(_) | BuildingKind::ParkingLot { .. }) {
                return Some(WorldCommand::MapRemoveBuilding(site));
            }
            let preview = demolition_quote(sim, site).ok()?;
            if preview.original_kind == BuildingKind::ExternalTrading
                || demolition_status(sim, site).is_some_and(|status| status.quote.is_some())
            {
                return None;
            }
            WorldCommand::MapStartDemolition { site, quote: preview.quote }
        }
        _ => return None,
    })
}

fn queue_target(sim: &Simulation, target: ProjectKind, commands: &mut WorldCommands) {
    if let Some(command) = removal_candidate(sim, target) {
        commands.push(command);
    }
}

/// Least width of the pending-removal summary, in pixels.
const SUMMARY_MIN_WIDTH: f32 = 120.0;

pub(crate) fn demolition_controls(uiworld: &UiWorld) {
    let mut state = uiworld.write::<BulldozerState>();
    if !uiworld.read::<Settings>().confirm_before_bulldozing {
        state.pending_demolitions.clear();
        return;
    }
    if state.pending_demolitions.is_empty() {
        return;
    }
    let props = state
        .pending_demolitions
        .iter()
        .filter(|command| matches!(command, WorldCommand::RemoveProp { .. }))
        .count();
    // The restore that precedes a removal under a new model is not a site.
    let restores = state
        .pending_demolitions
        .iter()
        .filter(|command| matches!(command, WorldCommand::RestoreProps { .. }))
        .count();
    let count = state.pending_demolitions.len() - props - restores;
    let total: prototypes::Money = state.pending_demolitions.iter().filter_map(|command| {
        match command {
            WorldCommand::MapStartDemolition { quote, .. } => Some(quote.price),
            _ => None,
        }
    }).fold(prototypes::Money::ZERO, |total, price| {
        prototypes::Money::new_inner(total.inner().saturating_add(price.inner()))
    });
    let mut summary = Vec::new();
    if count > 0 {
        summary.push(format!(
            "{count} {} · {total}",
            if count == 1 { "site" } else { "sites" }
        ));
    }
    if props > 0 {
        summary.push(format!(
            "{props} {}",
            if props == 1 { "prop" } else { "props" }
        ));
    }
    goryak::padxy(12.0, 6.0, || {
        goryak::minrow(8.0, || {
            // A short summary ("1 prop") would leave the bar narrower than the controls beside it.
            let min = yakui::Constraints {
                min: yakui::Vec2::new(SUMMARY_MIN_WIDTH, 0.0),
                max: yakui::Vec2::splat(f32::INFINITY),
            };
            yakui::constrained(min, || {
                goryak::textc(goryak::on_secondary_container(), summary.join(" · "));
            });
            let confirm = if count > 0 {
                "Confirm demolition"
            } else {
                "Confirm removal"
            };
            if goryak::button_secondary(confirm).show().clicked {
                uiworld.commands().extend(state.pending_demolitions.drain(..));
            }
            if goryak::button_secondary("Cancel").show().clicked {
                state.pending_demolitions.clear();
            }
        });
    });
}

/// The prop under the pointer: the nearest one the ray hits, unless a building stands in front
/// of it. Not while a stroke is under way, which belongs to roads and buildings.
fn hovered_prop(
    sim: &Simulation,
    uiworld: &UiWorld,
    map: &Map,
    input: &InputMap,
    state: &BulldozerState,
) -> Option<PropPick> {
    if !matches!(state.gesture, Gesture::Idle) || state.props.is_empty() {
        return None;
    }
    let pick = PickRay::from_input(map, input)?;
    let removed = sim.read::<RemovedProps>();
    let chunks = state.props.iter().map(|chunk| &**chunk);
    let (depth, prop) = pick_prop(chunks, &removed, pick.ray(), &pick.range())?;
    map.get(prop.building)?;
    let picker = uiworld.read::<VehiclePicker>();
    if picker
        .building_before(map, pick.ray(), pick.start(), depth)
        .is_some()
    {
        return None;
    }
    Some(prop.clone())
}

fn remove_prop_command(prop: &PropPick) -> WorldCommand {
    WorldCommand::RemoveProp {
        building: prop.building,
        model: prop.model.to_string(),
        name: prop.name.to_string(),
    }
}

/// What a click on `prop` sends. The simulation ignores a removal for another model than the one
/// the building's removals were stored for, so removals of a model the building no longer has
/// (an upgrade, a re-sync) are restored first: they are inert, and would block the new ones.
/// A batch carries at most one restore per building (`pending` are the commands already queued):
/// a second restore would wipe the removals the first one made room for.
fn remove_prop_commands(
    sim: &Simulation,
    prop: &PropPick,
    pending: &[WorldCommand],
) -> Vec<WorldCommand> {
    let stale = sim
        .read::<RemovedProps>()
        .is_stale(prop.building, &prop.model);
    let restore = stale
        && !pending.iter().any(|command| {
            matches!(command, WorldCommand::RestoreProps { building, .. }
                if *building == prop.building)
        });
    restore
        .then_some(WorldCommand::RestoreProps {
            building: prop.building,
        })
        .into_iter()
        .chain([remove_prop_command(prop)])
        .collect()
}

fn draw_prop_box(draw: &mut ImmediateDraw, prop: &PropPick, color: LinearColor) {
    // The box turns with the building. Its base is lifted off the ground, which would hide it,
    // and the lines are thick enough to read from the distances the lots are bulldozed at.
    let corners = prop.corners(0.15);
    let ring = |z: usize| {
        // The corner index is 4 * x + 2 * y + z: around the rectangle at height `z`.
        [0, 4, 6, 2]
            .map(|xy| corners[xy + z] + Vec3::new(0.0, 0.0, if z == 0 { 0.25 } else { 0.15 }))
    };
    let (low, high) = (ring(0), ring(1));
    draw.polyline(low.to_vec(), 0.3, true).color(color);
    draw.polyline(high.to_vec(), 0.3, true).color(color);
    for (a, b) in low.into_iter().zip(high) {
        draw.line(a, b, 0.3).color(color);
    }
}

fn is_select_button(bindings: &Bindings, button: MouseButton) -> bool {
    select_binding_order(bindings, button).is_some()
}

fn select_binding_order(bindings: &Bindings, button: MouseButton) -> Option<usize> {
    bindings.0.get(&InputAction::Select).and_then(|select| {
        select.0.iter().position(|binding| {
            let mut combination = binding.clone();
            combination.push_unique(UnitInput::Mouse(button));
            combination == *binding
        })
    })
}

pub fn bulldozer(sim: &Simulation, uiworld: &UiWorld) {
    profiling::scope!("gui::bulldozer");
    let input = uiworld.read::<InputMap>();
    let pointer = engine::pointer_frame();
    let selecting = input.act.contains(&InputAction::Select);
    let bindings = uiworld.read::<Bindings>();
    let select_button = |&button: &MouseButton| is_select_button(&bindings, button);
    let held = selecting || pointer.held_buttons.iter().any(select_button);
    let mut state = uiworld.write::<BulldozerState>();
    let Settings {
        bulldozer_drag: drag_enabled,
        confirm_before_bulldozing,
        ..
    } = *uiworld.read::<Settings>();
    if !confirm_before_bulldozing {
        state.pending_demolitions.clear();
    }
    let just_selected = input.just_act.contains(&InputAction::Select);
    let pressed = if drag_enabled {
        state.drag_pressed(
            &pointer,
            |button| select_binding_order(&bindings, button),
            selecting,
            just_selected,
        )
    } else {
        just_selected
            || selecting
                && pointer
                    .held_buttons
                    .intersection(&pointer.released_buttons)
                    .any(select_button)
    };
    if *uiworld.read::<Tool>() != Tool::Bulldozer || pointer.blocked || over_ui(input.screen) {
        state.cancel(held);
        return;
    }

    let map = sim.map();
    if let Some(prop) = hovered_prop(sim, uiworld, &map, &input, &state) {
        let command = remove_prop_command(&prop);
        let quoted = match command.preview(sim) {
            Ok(_) => true,
            Err(reason) => {
                show_edit_error(uiworld, command.kind(), reason);
                false
            }
        };
        if pressed && !pointer.interrupted {
            // The click belongs to the prop: it must not start a stroke over what is behind it.
            state.cancel(held);
            if quoted {
                let commands = remove_prop_commands(sim, &prop, &state.pending_demolitions);
                if !confirm_before_bulldozing {
                    uiworld.commands().extend(commands);
                } else if state.pending_demolitions.len() < 32
                    && !state.pending_demolitions.iter().any(|pending| {
                        matches!(pending, WorldCommand::RemoveProp { building, name, .. }
                            if *building == prop.building && **name == *prop.name)
                    })
                {
                    state.pending_demolitions.extend(commands);
                }
            }
        }
        let mut draw = uiworld.write::<ImmediateDraw>();
        let color = LinearColor::from(simulation::colors().gui_danger);
        draw_prop_box(&mut draw, &prop, color);
        let tooltip = &mut *uiworld.write::<ErrorTooltip>();
        tooltip.detail = Some(format!("Remove {}", prop.label()));
        tooltip.isworld = true;
        return;
    }
    let mut candidates = WorldCommands::default();
    let mut picker = DeckPicker::new(&map);
    let projection = if drag_enabled {
        let camera = &uiworld.camera().camera;
        let mut project =
            |point| project_target(&map, &mut picker, screen_ray(camera, point)?, drag_filter());
        let current = project(input.screen);
        if pointer.interrupted || !selecting || current.is_none() {
            state.cancel(held);
        } else {
            state.update_drag(
                selecting,
                pressed,
                input.screen,
                sim,
                project,
                &mut candidates,
            );
        }
        current
    } else {
        state.reset_stroke();
        let current = match input.ray {
            Some(ray) => project_target(&map, &mut picker, ray, ProjectFilter::ALL),
            None => input
                .unprojected
                .map(|pos| map.project(pos, 0.0, ProjectFilter::ALL)),
        };
        if pressed && !pointer.interrupted {
            if let Some(current) = current {
                queue_target(sim, current.kind, &mut candidates);
            }
        }
        current
    };

    let mut preview = DemolitionPreview::default();
    let mut quote = |command: &WorldCommand| match command.preview(sim) {
        Ok(action) => {
            preview.add(&map, command, action.cost);
            true
        }
        Err(reason) => {
            show_edit_error(uiworld, command.kind(), reason);
            false
        }
    };
    let mut commands = uiworld.commands();
    let before = commands.as_ref().len();
    if candidates.as_ref().is_empty() {
        if let Some(command) = projection.and_then(|hit| removal_candidate(sim, hit.kind)) {
            quote(&command);
        }
    } else {
        for command in candidates.iter().filter(|command| quote(command)) {
            match command {
                WorldCommand::MapStartDemolition { site, .. } if confirm_before_bulldozing => {
                    if state.pending_demolitions.len() < 32
                        && !state.pending_demolitions.iter().any(|pending| {
                            matches!(pending, WorldCommand::MapStartDemolition { site: id, .. } if id == site)
                        })
                    {
                        state.pending_demolitions.push(command.clone());
                    }
                }
                _ => commands.push(command.clone()),
            }
        }
    }
    if commands.as_ref().len() != before {
        uiworld.write::<SpecialBuildingResource>().last_obb = None;
    }

    let mut draw = uiworld.write::<ImmediateDraw>();
    if preview.is_empty() {
        if let Some(project) = projection {
            draw.circle(project.pos.up(0.5), 2.0)
                .color(simulation::colors().gui_disabled);
        }
    } else {
        let summary = preview.draw(sim, &map, &mut draw);
        let tooltip = &mut *uiworld.write::<ErrorTooltip>();
        tooltip.detail = Some(summary);
        tooltip.isworld = true;
    }
}

#[derive(Default)]
struct DemolitionPreview {
    roads: BTreeSet<RoadID>,
    junctions: BTreeSet<IntersectionID>,
    buildings: BTreeSet<BuildingID>,
    cost: Money,
    road_edits: Vec<ProjectKind>,
}

impl DemolitionPreview {
    fn add(&mut self, map: &Map, command: &WorldCommand, cost: Money) {
        let added = match *command {
            WorldCommand::MapRemoveRoad(id) => self.roads.insert(id),
            WorldCommand::MapRemoveIntersection(id) => {
                self.roads
                    .extend(map.intersections()[id].roads.iter().copied());
                self.junctions.insert(id)
            }
            WorldCommand::MapRemoveBuilding(site)
            | WorldCommand::MapStartDemolition { site, .. } => self.buildings.insert(site),
            _ => false,
        };
        if added {
            match *command {
                WorldCommand::MapRemoveRoad(road) => self.road_edits.push(ProjectKind::Road(road)),
                WorldCommand::MapRemoveIntersection(junction) => {
                    self.road_edits.push(ProjectKind::Intersection(junction));
                }
                _ => {}
            }
            self.cost = Money::new_inner(self.cost.inner().saturating_add(cost.inner()));
        }
    }

    fn is_empty(&self) -> bool {
        self.roads.is_empty() && self.junctions.is_empty() && self.buildings.is_empty()
    }

    fn draw(mut self, sim: &Simulation, map: &Map, draw: &mut ImmediateDraw) -> String {
        let red = LinearColor::from(simulation::colors().gui_danger);
        let mut disconnected = BTreeSet::new();
        for &id in &self.roads {
            let road = &map.roads()[id];
            draw.polyline(
                road.interfaced_points()
                    .iter()
                    .map(|point| point.up(0.34))
                    .collect::<Vec<_>>(),
                road.width,
                false,
            )
            .color(red.a(0.55));
            for endpoint in [road.src, road.dst] {
                if map.intersections()[endpoint]
                    .roads
                    .iter()
                    .all(|id| self.roads.contains(id))
                {
                    self.junctions.insert(endpoint);
                }
            }
            disconnected.extend(road.connected_buildings.iter().copied());
        }
        for &id in &self.junctions {
            draw_junction(map, &map.intersections()[id], draw, red);
        }
        let mut lots = 0;
        for id in self.roads.iter().flat_map(|&road| map.road_lots(road)) {
            let lot = &map.lots()[id];
            draw.polyline(
                lot.shape.corners.map(|p| p.z(lot.height + 0.42)).to_vec(),
                0.65,
                true,
            )
            .color(red);
            lots += 1;
        }
        let mut zones = 0;
        for &id in &self.buildings {
            let building = &map.buildings()[id];
            draw_building(map, id, draw, red);
            if let Some(zone) = &building.zone {
                let outline = zone
                    .poly
                    .iter()
                    .map(|p| {
                        let z = map.environment().height(*p).unwrap_or(building.height);
                        p.z(z + 0.5)
                    })
                    .collect::<Vec<_>>();
                draw.polyline(outline, 0.8, true).color(red);
                zones += 1;
            }
        }
        disconnected.retain(|id| !self.buildings.contains(id));
        for &id in &disconnected {
            draw_building(map, id, draw, LinearColor::new(1.0, 0.60, 0.25, 1.0));
        }

        let stops =
            simulation::map_dynamic::transit::stops_removed_by_demolition(sim, &self.road_edits);
        if let Ok(stops) = &stops {
            for &(_, pos) in stops {
                draw.stroke_circle(pos.up(0.7), 3.0, 1.0).color(red);
            }
        }

        let mut labels = Vec::new();
        for (count, singular, plural) in [
            (self.roads.len(), "road", "roads"),
            (self.junctions.len(), "junction", "junctions"),
            (self.buildings.len(), "building", "buildings"),
            (lots, "lot", "lots"),
            (zones, "building zone", "building zones"),
            (stops.as_ref().map_or(0, Vec::len), "bus stop", "bus stops"),
        ] {
            if count > 0 {
                labels.push(format!(
                    "{count} {}",
                    if count == 1 { singular } else { plural }
                ));
            }
        }
        let price = if self.cost < Money::ZERO {
            let refund = Money::new_inner(self.cost.inner().saturating_neg());
            format!("Refund {refund}")
        } else {
            format!("Cost {}", self.cost)
        };
        let mut summary = format!("Remove {}  ·  {price}", labels.join(", "));
        if !disconnected.is_empty() {
            let n = disconnected.len();
            let noun = if n == 1 { "building" } else { "buildings" };
            summary.push_str(&format!("\nDisconnect {n} {noun} from roads"));
        }
        if stops.is_err() {
            summary.push_str("\nBus stop effects unavailable");
        }
        summary
    }
}

fn draw_building(map: &Map, id: BuildingID, draw: &mut ImmediateDraw, color: LinearColor) {
    let building = &map.buildings()[id];
    let upper = building
        .mesh
        .faces
        .iter()
        .flat_map(|(face, _)| face)
        .map(|point| point.z)
        .fold(building.height + 3.0, f32::max);
    let corners = building.obb.corners;
    draw.polyline(
        corners.map(|point| point.z(upper + 0.45)).to_vec(),
        0.8,
        true,
    )
    .color(color);
    for point in corners {
        draw.line(point.z(building.height + 0.3), point.z(upper + 0.45), 0.55)
            .color(color);
    }
}

fn draw_junction(map: &Map, junction: &Intersection, draw: &mut ImmediateDraw, color: LinearColor) {
    let id = junction.id;
    let ring = junction.roundabout_geometry();
    let mouth = |road: &Road, side: f32| {
        let points = road.interfaced_points();
        let dir = if road.src == id {
            points.first_dir().map(|dir| dir.xy())
        } else {
            points.last_dir().map(|dir| -dir.xy())
        }
        .and_then(Vec2::try_normalize)?;
        let width = road.width * 0.5;
        Some((
            road.interface_point(id) + (dir.perpendicular() * width * side).z0(),
            dir,
        ))
    };
    let mut outline = Vec::new();
    for (&a, &b) in junction
        .roads
        .iter()
        .zip(junction.roads.iter().cycle().skip(1))
    {
        let (a, b) = (&map.roads()[a], &map.roads()[b]);
        if let Some(corner) = ring.and_then(|ring| ring.road_corner(id, a, b, true)) {
            outline.extend(corner.map(|point| point.up(0.55)));
        } else if let (Some((start, dir_a)), Some((end, dir_b))) = (mouth(a, -1.0), mouth(b, 1.0)) {
            outline.extend(
                Turn::spline(start.xy(), end.xy(), -dir_a, dir_b)
                    .into_smart_points(0.6, 0.0, 1.0)
                    .map(|point| point.z(junction.pos.z + ROAD_Z_OFFSET + 0.55)),
            );
        }
    }
    if outline.len() >= 3 {
        draw.polyline(outline, 1.0, true).color(color);
    } else {
        draw.stroke_circle(junction.pos.up(0.55), 5.0, 0.8)
            .color(color);
    }
}

#[cfg(test)]
impl BulldozerState {
    pub(crate) fn start_test_gesture(&mut self) {
        self.gesture = Gesture::Sweeping {
            previous: Vec2::ZERO,
            removed: BTreeSet::new(),
        };
    }

    pub(crate) fn gesture_is_clear(&self) -> bool {
        matches!(self.gesture, Gesture::Idle)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use common::saveload::{Encoder, JSON};
    use geom::{vec2, Vec2};
    use scenarios::{
        builders::{fill_houses, grid_city},
        ScenarioCtx,
    };
    use simulation::world_command::WorldCommand;
    use simulation::SimulationOptions;

    fn city() -> ScenarioCtx {
        let mut city = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        grid_city(&mut city, vec2(700.0, 700.0), 4, 4, 160.0);
        city
    }

    // Orthographic fixture: one screen pixel per metre, with no camera or GPU dependency.
    fn sample(point: Vec2) -> Option<geom::Vec3> {
        Some(point.z(0.0))
    }

    fn sample_target(map: &Map) -> impl FnMut(Vec2) -> Option<MapProject> + '_ {
        |point| sample(point).map(|pos| map.project(pos, 0.0, drag_filter()))
    }

    #[test]
    fn water_w4_bulldozer_does_not_restore_an_occluded_deck_from_ground_xy() {
        use geom::{vec3, Vec3};
        use simulation::map::LanePatternBuilder;

        let city = city();
        let center = vec2(1450.0, 1450.0);
        let mut map = city.sim.write::<Map>();
        let endpoint = |x| MapProject::ground(vec3(x, center.y, 25.0));
        let (_, road) = map
            .make_connection(
                endpoint(1340.0),
                endpoint(1560.0),
                None,
                &LanePatternBuilder::default().build(),
            )
            .unwrap();
        let ground = map.environment().true_height(center).unwrap();
        let from_above = Ray3::new(center.z(60.0), -Vec3::Z);
        let from_under = Ray3::new(center.z(ground + 2.0), -Vec3::Z);
        let mut picker = DeckPicker::new(&map);
        assert_eq!(
            project_target(&map, &mut picker, from_above, ProjectFilter::ROAD)
                .unwrap()
                .kind,
            ProjectKind::Road(road)
        );
        let terrain_over_deck = SurfaceHits {
            ground: Some((center.z(40.0), Vec3::Z)),
            water: None,
        };
        assert!(picker
            .pick(from_above, &terrain_over_deck, ProjectFilter::ROAD)
            .is_none());
        assert_eq!(
            project_target(&map, &mut picker, from_under, ProjectFilter::ROAD)
                .unwrap()
                .kind,
            ProjectKind::Ground
        );
    }

    #[test]
    fn p4d_sweep_finds_each_traversed_road_once() {
        let city = city();
        let map = city.sim.map();
        let start = vec2(680.0, 780.0);
        let end = vec2(1200.0, 780.0);
        let project = |point| sample(point).map(|pos| map.project(pos, 0.0, ProjectFilter::ROAD));
        let targets = sweep_targets(start, end, project);
        assert_eq!(targets.len(), 4);
        assert!(targets
            .iter()
            .all(|target| matches!(target, ProjectKind::Road(_))));
        assert_eq!(
            targets
                .iter()
                .copied()
                .collect::<std::collections::BTreeSet<_>>()
                .len(),
            4
        );
        assert_eq!(
            sweep_targets(start, end, |point| {
                (point.x < 900.0).then(|| project(point)).flatten()
            }),
            targets[..2]
        );
    }

    #[test]
    fn roadtools_bulldozer_hover_quotes_the_junction_cascade_without_removing_it() {
        let city = city();
        crate::init::init();
        let ui = UiWorld::with_defaults();
        *ui.write::<Settings>() = Settings::default();
        *ui.write::<Tool>() = Tool::Bulldozer;
        let point = vec2(860.0, 860.0);
        {
            let mut input = ui.write::<InputMap>();
            input.screen = point;
            input.unprojected = sample(point);
        }
        let map = city.sim.map();
        let count = map.roads().len();
        let ProjectKind::Intersection(id) =
            map.project(point.z(0.0), 0.0, ProjectFilter::INTER).kind
        else {
            panic!("fixture needs a junction");
        };
        let arms = &map.get(id).unwrap().roads;
        let roads = arms.len();
        let indexed_lots = arms.iter().flat_map(|&road| map.road_lots(road)).count();
        let affected_lots = map.lots().values().filter(|lot| arms.contains(&lot.parent)).count();
        assert_eq!(indexed_lots, affected_lots);
        assert!(map.lots().len() > affected_lots);
        drop(map);

        bulldozer(&city.sim, &ui);
        assert!(ui.commands().as_ref().is_empty());
        assert_eq!(city.sim.map().roads().len(), count);
        let tooltip = ui.read::<crate::gui::ErrorTooltip>();
        let message = tooltip
            .detail
            .as_deref()
            .expect("expected a demolition quote");
        assert!(message.contains(&format!("{roads} roads")), "{message}");
        if affected_lots > 0 {
            assert!(message.contains(&format!("{affected_lots} lot")), "{message}");
        }
        assert!(message.contains("Cost 0$"), "{message}");
    }

    #[test]
    fn p4d_default_single_click_can_remove_an_intersection() {
        let city = city();
        crate::init::init();
        let ui = UiWorld::with_defaults();
        *ui.write::<Settings>() = Settings::default();
        *ui.write::<Tool>() = Tool::Bulldozer;
        let point = vec2(860.0, 860.0);
        let map = city.sim.map();
        let intersection = map.project(point.z(0.0), 0.0, ProjectFilter::INTER).kind;
        assert!(matches!(intersection, ProjectKind::Intersection(_)));
        {
            let mut input = ui.write::<InputMap>();
            input.screen = point;
            input.unprojected = sample(point);
            input.act.insert(InputAction::Select);
            input.just_act.insert(InputAction::Select);
        }
        bulldozer(&city.sim, &ui);
        ui.write::<InputMap>().just_act.clear();
        bulldozer(&city.sim, &ui);
        assert!(matches!(
            (intersection, ui.commands().as_ref()),
            (ProjectKind::Intersection(expected), [WorldCommand::MapRemoveIntersection(actual)])
                if expected == *actual
        ));
    }

    #[test]
    fn bulldoze_confirmation_controls_when_building_demolition_is_queued() {
        let mut city = city();
        let site = fill_houses(&mut city, 1)[0];
        let center = city.sim.map().get(site).unwrap().obb.center();
        let quote = demolition_quote(&city.sim, site).unwrap().quote;

        crate::init::init();
        let ui = UiWorld::with_defaults();
        *ui.write::<Tool>() = Tool::Bulldozer;
        engine::PointerFrame::default().publish();
        let update = |pressed| {
            {
                let mut input = ui.write::<InputMap>();
                input.screen = center;
                input.unprojected = sample(center);
                input.just_act.clear();
                if pressed {
                    input.just_act.insert(InputAction::Select);
                }
            }
            bulldozer(&city.sim, &ui);
        };
        let matches_demolition = |commands: &[WorldCommand]| {
            matches!(commands, [WorldCommand::MapStartDemolition { site: queued, quote: terms }]
                if *queued == site && *terms == quote)
        };

        update(true);
        assert!(ui.commands().as_ref().is_empty());
        assert!(matches_demolition(
            &ui.read::<BulldozerState>().pending_demolitions
        ));

        *ui.write::<Settings>() = JSON::decode(br#"{"confirm_before_bulldozing":false}"#).unwrap();
        update(false);
        assert!(ui.commands().as_ref().is_empty());

        update(true);
        assert!(
            matches_demolition(ui.commands().as_ref()),
            "disabled confirmation should queue the quoted demolition on click"
        );
        assert!(ui.read::<BulldozerState>().pending_demolitions.is_empty());
    }

    #[test]
    fn p4d_partial_sweep_keeps_junction_until_all_incident_roads_are_removed() {
        let mut city = city();
        let map = city.sim.map();
        let road_count = map.roads().len();
        let junction = map.project(
            sample(vec2(860.0, 860.0)).unwrap(),
            0.0,
            ProjectFilter::INTER,
        );
        let ProjectKind::Intersection(junction) = junction.kind else {
            panic!("expected a four-way intersection");
        };
        let incident = map.get(junction).unwrap().roads.clone();
        let mut state = BulldozerState::default();
        let mut commands = WorldCommands::default();
        let a = vec2(700.0, 780.0);
        let b = vec2(1180.0, 780.0);
        state.update_drag(true, true, a, &city.sim, sample_target(&map), &mut commands);
        state.update_drag(true, false, b, &city.sim, sample_target(&map), &mut commands);
        state.update_drag(true, false, a, &city.sim, sample_target(&map), &mut commands);
        assert_eq!(commands.as_ref().len(), 4);
        assert!(commands
            .iter()
            .all(|cmd| matches!(cmd, WorldCommand::MapRemoveRoad(_))));
        drop(map);
        city.sim
            .apply_commands(std::mem::take(&mut commands).as_ref());
        let map = city.sim.map();
        assert_eq!(map.roads().len(), road_count - 4);
        let remaining = &map
            .get(junction)
            .expect("partial sweep removed the junction")
            .roads;
        assert_eq!(remaining.len(), incident.len() - 1);
        assert!(remaining.iter().all(|road| incident.contains(road)));

        // A second segment covers the other roads at a four-way junction. Applying the
        // batch lets map removal clean up that junction exactly when its last road goes.
        state.update_drag(
            true,
            false,
            vec2(860.0, 780.0),
            &city.sim,
            sample_target(&map),
            &mut commands,
        );
        state.update_drag(
            true,
            false,
            vec2(860.0, 940.0),
            &city.sim,
            sample_target(&map),
            &mut commands,
        );
        state.update_drag(
            true,
            false,
            vec2(780.0, 860.0),
            &city.sim,
            sample_target(&map),
            &mut commands,
        );
        state.update_drag(
            true,
            false,
            vec2(940.0, 860.0),
            &city.sim,
            sample_target(&map),
            &mut commands,
        );

        let removed_roads: BTreeSet<_> = commands
            .iter()
            .map(|command| match command {
                WorldCommand::MapRemoveRoad(road) => *road,
                command => panic!("unexpected drag command {command:?}"),
            })
            .collect();
        assert_eq!(removed_roads.len(), commands.as_ref().len());
        assert!(remaining.iter().all(|road| removed_roads.contains(road)));
        drop(map);
        city.sim.apply_commands(commands.as_ref());
        assert!(city.sim.map().get(junction).is_none());
        assert!(city.sim.map().roads().len() < road_count);
    }

    #[test]
    fn p4d_cancelled_drag_waits_for_release_and_a_fresh_press() {
        let city = city();
        let map = city.sim.map();
        let mut state = BulldozerState::default();
        let mut commands = WorldCommands::default();
        let a = vec2(700.0, 780.0);
        let b = vec2(1180.0, 780.0);
        state.update_drag(true, true, a, &city.sim, sample_target(&map), &mut commands);
        state.update_drag(
            true,
            false,
            vec2(900.0, 780.0),
            &city.sim,
            |_| None,
            &mut commands,
        );
        state.update_drag(true, true, b, &city.sim, sample_target(&map), &mut commands);
        assert_eq!(commands.as_ref().len(), 1);
        state.update_drag(false, false, b, &city.sim, sample_target(&map), &mut commands);
        state.update_drag(true, true, b, &city.sim, sample_target(&map), &mut commands);
        assert_eq!(commands.as_ref().len(), 2);
    }

    #[test]
    fn roadtools_bulldozer_previews_a_stop_that_loses_its_berth() {
        use simulation::map::LaneKind;
        use simulation::map_dynamic::transit::Transit;

        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let mut sim = Simulation::new_authored_flat(1, 0).unwrap();
        let add_road = |sim: &mut Simulation, y| {
            let mut map = sim.write::<Map>();
            let (_, road) = map
                .make_connection(
                    MapProject::ground(geom::vec3(50.0, y, 0.0)),
                    MapProject::ground(geom::vec3(250.0, y, 0.0)),
                    None,
                    &simulation::map::LanePatternBuilder::new().build(),
                )
                .unwrap();
            let road = map.get(road).unwrap();
            let &(lane, _) = road
                .outgoing_lanes_from(road.src)
                .iter()
                .rfind(|(_, kind)| *kind == LaneKind::Driving)
                .unwrap();
            let points = &map.get(lane).unwrap().points;
            let (pos, dir) = points.point_dir_along(points.length() * 0.5);
            (
                road.id,
                road.points().point_along(road.length() * 0.5),
                pos,
                dir.xy(),
            )
        };
        let (road, cursor, pos, dir) = add_road(&mut sim, 100.0);
        let (_, _, other_pos, other_dir) = add_road(&mut sim, 150.0);
        sim.apply_commands([
            &WorldCommand::TransitAddStop { pos, dir },
            &WorldCommand::TransitAddStop {
                pos: other_pos,
                dir: other_dir,
            },
        ]);
        assert_eq!(sim.read::<Transit>().stops.len(), 2);

        crate::init::init();
        let ui = UiWorld::with_defaults();
        *ui.write::<Settings>() = Settings::default();
        *ui.write::<Tool>() = Tool::Bulldozer;
        {
            let mut input = ui.write::<InputMap>();
            input.screen = cursor.xy();
            input.unprojected = Some(cursor);
        }
        let assert_preview = |sim: &Simulation| {
            bulldozer(sim, &ui);
            let summary = ui
                .read::<crate::gui::ErrorTooltip>()
                .detail
                .clone()
                .unwrap();
            assert!(summary.contains("1 bus stop"), "{summary}");
            assert!(ui.commands().as_ref().is_empty());
            assert_eq!(sim.read::<Transit>().stops.len(), 2);
        };
        assert_preview(&sim);
        let snapshot = sim
            .encode_slot(simulation::SnapshotRevision::new(1))
            .unwrap()
            .into_snapshot_bytes();
        let mut sim = Simulation::load_compressed_snapshot(&snapshot, 64 * 1024 * 1024).unwrap();
        assert_preview(&sim);
        sim.apply_commands([&WorldCommand::MapRemoveRoad(road)]);
        let transit = sim.read::<Transit>();
        assert_eq!(transit.stops.len(), 1);
        assert_eq!(transit.stops.values().next().unwrap().pos, other_pos);
    }

    #[test]
    fn p4d_paused_tool_queues_commands_and_requires_a_fresh_press_after_interruption() {
        let city = city();
        crate::init::init();
        let mut ui = UiWorld::with_defaults();
        {
            let mut settings = ui.write::<Settings>();
            settings.time_warp = 0;
            settings.bulldozer_drag = true;
        }
        *ui.write::<Tool>() = Tool::Bulldozer;
        let mut camera = Camera::new(vec2(960.0, 900.0).z(0.0), 1280.0, 720.0);
        camera.update();
        ui.insert(crate::rendering::OrbitCamera::from_camera(camera));
        let map = city.sim.map();
        let on_road = |point: Vec2| {
            let height = map.environment().height(point).unwrap();
            let (screen, _) = camera.project(point.z(height));
            let ray = screen_ray(&camera, screen).unwrap();
            let project =
                project_target(&map, &mut DeckPicker::new(&map), ray, drag_filter()).unwrap();
            let ProjectKind::Road(road) = project.kind else {
                panic!("expected a road at {point:?}");
            };
            (screen, road)
        };
        let (a, road_a) = on_road(vec2(700.0, 780.0));
        let (b, road_b) = on_road(vec2(1180.0, 780.0));
        drop(map);
        let update = |screen, selecting, pressed, frame: engine::PointerFrame| {
            frame.publish();
            {
                let mut input = ui.write::<InputMap>();
                input.screen = screen;
                input.act.clear();
                input.just_act.clear();
                if selecting {
                    input.act.insert(InputAction::Select);
                }
                if pressed {
                    input.just_act.insert(InputAction::Select);
                }
            }
            bulldozer(&city.sim, &ui);
        };
        let open = engine::PointerFrame::default;

        for (blocked, interrupted) in [(true, false), (false, true)] {
            update(a, true, true, open());
            assert!(
                matches!(ui.commands().as_ref(), [WorldCommand::MapRemoveRoad(id)] if *id == road_a)
            );
            assert!(city.sim.map().get(road_a).is_some());

            let mut frame = open();
            frame.blocked = blocked;
            frame.interrupted = interrupted;
            update(b, true, false, frame);
            update(b, true, false, open());
            assert_eq!(ui.commands().as_ref().len(), 1);

            update(b, false, false, open());
            update(b, true, true, open());
            assert!(
                matches!(ui.commands().as_ref(), [WorldCommand::MapRemoveRoad(a), WorldCommand::MapRemoveRoad(b)] if (*a, *b) == (road_a, road_b))
            );
            update(b, false, false, open());
            *ui.commands() = WorldCommands::default();
        }

        let mut select = crate::inputmap::InputCombination::default();
        select.push_unique(UnitInput::Mouse(MouseButton::Right));
        ui.write::<Bindings>().0.insert(
            InputAction::Select,
            crate::inputmap::InputCombinations(vec![select]),
        );
        let mut frame = open();
        frame.held_buttons.insert(MouseButton::Right);
        update(a, true, true, frame.clone());
        let mut secondary_released = frame.clone();
        secondary_released
            .released_buttons
            .insert(MouseButton::Left);
        update(b, true, false, secondary_released);
        assert!(ui.commands().iter().any(|command| {
            matches!(command, WorldCommand::MapRemoveRoad(id) if *id == road_b)
        }));

        update(b, false, false, open());
        *ui.commands() = WorldCommands::default();
        update(a, true, true, frame.clone());
        frame.released_buttons.insert(MouseButton::Right);
        update(b, true, false, frame);
        assert!(
            matches!(ui.commands().as_ref(), [WorldCommand::MapRemoveRoad(a), WorldCommand::MapRemoveRoad(b)] if (*a, *b) == (road_a, road_b))
        );

        update(b, false, false, open());
        *ui.commands() = WorldCommands::default();
        let mut left = crate::inputmap::InputCombination::default();
        left.push_unique(UnitInput::Mouse(MouseButton::Left));
        ui.write::<Bindings>()
            .0
            .get_mut(&InputAction::Select)
            .unwrap()
            .0
            .push(left);
        let mut pointer = engine::InputContext::default();
        pointer.observe_mouse_button(MouseButton::Left, true);
        update(a, true, true, pointer.pointer_frame(false));
        pointer.end_frame();
        pointer.observe_mouse_button(MouseButton::Left, false);
        pointer.observe_mouse_button(MouseButton::Right, true);
        update(b, true, false, pointer.pointer_frame(false));
        assert!(
            matches!(ui.commands().as_ref(), [WorldCommand::MapRemoveRoad(a), WorldCommand::MapRemoveRoad(b)] if (*a, *b) == (road_a, road_b))
        );

        // A Select button held from an earlier redraw cannot inherit the stroke.
        update(b, false, false, open());
        *ui.commands() = WorldCommands::default();
        let mut pointer = engine::InputContext::default();
        pointer.observe_mouse_button(MouseButton::Left, true);
        update(a, true, true, pointer.pointer_frame(false));
        pointer.end_frame();
        pointer.observe_mouse_button(MouseButton::Right, true);
        update(a, true, false, pointer.pointer_frame(false));
        pointer.end_frame();
        pointer.observe_mouse_button(MouseButton::Left, false);
        update(b, true, false, pointer.pointer_frame(false));
        assert!(
            matches!(ui.commands().as_ref(), [WorldCommand::MapRemoveRoad(id)] if *id == road_a)
        );

        // Right starts first even though the binding list also contains Left.
        update(b, false, false, open());
        *ui.commands() = WorldCommands::default();
        let press = |button| egui::Event::PointerButton {
            pos: egui::Pos2::ZERO,
            button,
            pressed: true,
            modifiers: egui::Modifiers::NONE,
        };
        ui.write::<BulldozerState>().record_press_order(&[
            press(egui::PointerButton::Secondary),
            press(egui::PointerButton::Primary),
        ]);
        let mut pointer = engine::InputContext::default();
        pointer.observe_mouse_button(MouseButton::Right, true);
        pointer.observe_mouse_button(MouseButton::Left, true);
        update(a, true, true, pointer.pointer_frame(false));
        ui.write::<BulldozerState>().record_press_order(&[]);
        pointer.end_frame();
        pointer.observe_mouse_button(MouseButton::Right, false);
        update(b, true, false, pointer.pointer_frame(false));
        assert!(
            matches!(ui.commands().as_ref(), [WorldCommand::MapRemoveRoad(id)] if *id == road_a)
        );

        update(b, false, false, open());
        *ui.commands() = WorldCommands::default();
        let mut pointer = engine::InputContext::default();
        ui.write::<BulldozerState>().record_press_order(&[
            press(egui::PointerButton::Primary),
            press(egui::PointerButton::Secondary),
        ]);
        pointer.observe_mouse_button(MouseButton::Left, true);
        pointer.observe_mouse_button(MouseButton::Right, true);
        update(a, true, true, pointer.pointer_frame(false));
        ui.write::<BulldozerState>().record_press_order(&[]);
        pointer.end_frame();
        pointer.observe_mouse_button(MouseButton::Left, false);
        update(b, true, false, pointer.pointer_frame(false));
        assert!(
            matches!(ui.commands().as_ref(), [WorldCommand::MapRemoveRoad(id)] if *id == road_a)
        );

        // A press over UI is cancelled, but a release and fresh press can
        // occur between two redraws before the tool sees Select inactive.
        update(b, false, false, open());
        *ui.commands() = WorldCommands::default();
        let mut pointer = engine::InputContext::default();
        pointer.observe_mouse_button(MouseButton::Left, true);
        update(a, false, false, pointer.pointer_frame(true));
        assert!(ui.commands().as_ref().is_empty());
        pointer.end_frame();
        pointer.observe_mouse_button(MouseButton::Left, false);
        pointer.observe_mouse_button(MouseButton::Left, true);
        update(b, true, true, pointer.pointer_frame(false));
        assert!(
            matches!(ui.commands().as_ref(), [WorldCommand::MapRemoveRoad(id)] if *id == road_b)
        );
        open().publish();
    }

    /// Two clicks queue the same building's stale restore twice; the second would wipe the
    /// removal the first made room for, so a batch carries at most one restore per building.
    #[test]
    fn two_prop_removals_on_one_stale_building_both_survive_the_confirm_batch() {
        let mut city = city();
        let house = fill_houses(&mut city, 1)[0];
        // The house holds removals of a model it no longer has: the next removal restores first.
        assert!(city
            .sim
            .write::<RemovedProps>()
            .remove(house, "house_1", "prop_tree_03"));

        let pick = |name: &str| PropPick {
            building: house,
            model: "house_2".into(),
            name: name.into(),
            kind: 0,
            optional: false,
            instance: engine::MeshInstance {
                pos: Vec3::ZERO,
                dir: Vec3::X,
                tint: LinearColor::WHITE,
                occ: 0.0,
            },
            local: geom::AABB3::default(),
            aabb: geom::AABB3::default(),
        };

        // The confirm mode queues both clicks before anything runs.
        let mut pending: Vec<WorldCommand> = Vec::new();
        let first = remove_prop_commands(&city.sim, &pick("prop_bench_01"), &pending);
        pending.extend(first);
        let second = remove_prop_commands(&city.sim, &pick("prop_small_tree_02"), &pending);
        pending.extend(second);
        assert_eq!(
            pending
                .iter()
                .filter(|command| matches!(command, WorldCommand::RestoreProps { .. }))
                .count(),
            1,
            "one restore per building: {} restores queued",
            pending
                .iter()
                .filter(|command| matches!(command, WorldCommand::RestoreProps { .. }))
                .count()
        );

        city.sim.apply_commands(pending.iter());
        let removed = city.sim.read::<RemovedProps>();
        assert!(removed.is_removed(house, "house_2", "prop_bench_01"));
        assert!(removed.is_removed(house, "house_2", "prop_small_tree_02"));
    }

    // The sweep targets a developed growable. The fixture splices an abandoned
    // development record into a built house exactly the way the power-marker
    // test profiles a store (native_app/src/gui/overlays/mod.rs): the sim's own
    // growth passes cannot be reached in a unit budget, and the splice is the
    // same state the sim writes when it marks a site abandoned.
    fn abandon_a_house(city: &mut ScenarioCtx) -> BuildingID {
        let house = fill_houses(city, 1)[0];
        abandon_house(city, house, None);
        house
    }

    fn abandon_house(city: &mut ScenarioCtx, house: BuildingID, size: Option<f32>) {
        use common::saveload::Bincode;
        use simulation::map::{
            Density, GrowableDevelopment, GrowableSiteState, ZoneCell, ZoneKind,
        };
        let profile = GrowableDevelopment {
            zone: ZoneCell {
                kind: ZoneKind::Residential,
                density: Density::Low,
            },
            level: 1,
            floors: 1,
            roof_z: city.sim.map().get(house).unwrap().height + 4.0,
            approved_value_band: 0,
            home: None,
            planned_jobs: 0,
            site: GrowableSiteState::Abandoned {
                since_elapsed_tick: 0,
            },
            business: None,
            frozen_shell: None,
        };
        let record = Bincode::encode(city.sim.map().get(house).unwrap()).unwrap();
        let mut encoded = Bincode::encode(&*city.sim.map()).unwrap();
        let start = encoded
            .windows(record.len())
            .position(|bytes| bytes == record.as_slice())
            .expect("the house record must be inside the map encoding");
        if let Some(size) = size {
            let mut building = city.sim.map().get(house).unwrap().clone();
            building.obb = geom::OBB::new(building.obb.center(), Vec2::X, size, size);
            encoded.splice(
                start..start + record.len(),
                Bincode::encode(&building).unwrap(),
            );
        }
        let option = start + record.len() - 1;
        assert_eq!(encoded[option], 0, "a built house has no development yet");
        encoded.splice(option..=option, Bincode::encode(&Some(profile)).unwrap());
        *city.sim.write::<Map>() = Bincode::decode(&encoded).unwrap();
        assert!(
            city.sim.map().get(house).unwrap().is_abandoned_growable(),
            "the fixture abandoned the growable"
        );
    }

    #[test]
    fn auto_bulldoze_skips_eight_unaffordable_sites_before_eligible_order() {
        let mut city = city();
        let houses = fill_houses(&mut city, 9);
        assert_eq!(houses.len(), 9);
        for (i, &id) in houses.iter().enumerate() {
            abandon_house(&mut city, id, Some(if i < 8 { 30. } else { 10. }));
        }
        let funds = demolition_quote(&city.sim, houses[8]).unwrap().quote.price;
        city.sim.write::<simulation::economy::Government>().money = funds;
        for &id in &houses[..8] {
            assert!(id < houses[8]);
            assert!(demolition_quote(&city.sim, id).unwrap().quote.price > funds);
        }
        crate::init::init();
        let ui = UiWorld::with_defaults();
        ui.write::<Settings>().auto_bulldoze_abandoned = true;
        auto_bulldoze_sweep(&city.sim, &ui);
        let Some(crate::sim_thread::Request::Batch(commands)) =
            crate::game_loop::stage_frame_commands(&ui).ok().flatten()
        else {
            panic!("expected an automatic order");
        };
        assert!(matches!(commands.as_ref(),
            [WorldCommand::MapStartDemolition { site, .. }] if *site == houses[8]));
    }

    #[test]
    fn auto_bulldoze_yields_to_toolbar_after_due_sweep() {
        let mut city = city();
        abandon_a_house(&mut city);
        crate::init::init();
        for redo in [false, true] {
            let ui = UiWorld::with_defaults();
            ui.write::<Settings>().auto_bulldoze_abandoned = true;
            auto_bulldoze_sweep(&city.sim, &ui);
            assert!(crate::gui::queue_construction_step(&ui, redo));
            let Some(crate::sim_thread::Request::Batch(commands)) =
                crate::game_loop::stage_frame_commands(&ui).ok().flatten()
            else {
                panic!("expected a toolbar command");
            };
            assert!(matches!(
                (redo, commands.as_ref()),
                (false, [WorldCommand::UndoConstruction])
                    | (true, [WorldCommand::RedoConstruction])
            ));
            assert!(matches!(
                crate::game_loop::stage_frame_commands(&ui),
                Ok(None)
            ));
        }
    }

    #[test]
    fn auto_bulldoze_disabled_after_due_sweep_discards_order() {
        let mut city = city();
        abandon_a_house(&mut city);
        crate::init::init();
        let ui = UiWorld::with_defaults();
        ui.write::<Settings>().auto_bulldoze_abandoned = true;
        auto_bulldoze_sweep(&city.sim, &ui);
        ui.write::<Settings>().auto_bulldoze_abandoned = false;
        assert!(matches!(
            crate::game_loop::stage_frame_commands(&ui),
            Ok(None)
        ));
    }

    #[test]
    fn auto_bulldoze_on_stages_a_recorded_demolition_for_an_abandoned_growable() {
        let mut city = city();
        let house = abandon_a_house(&mut city);
        crate::init::init();
        let ui = UiWorld::with_defaults();
        *ui.write::<Settings>() = JSON::decode(br#"{"auto_bulldoze_abandoned":true}"#).unwrap();

        auto_bulldoze_sweep(&city.sim, &ui);
        finish_auto_bulldoze(&ui);

        let quote = demolition_quote(&city.sim, house).unwrap().quote;
        assert!(
            matches!(ui.commands().as_ref(),
                [WorldCommand::MapStartDemolition { site, quote: terms }]
                    if *site == house && *terms == quote),
            "the sweep must issue one ordinary recorded demolition"
        );

        // The recorded command is the whole mechanism: applying it starts the
        // paid demolition job, and the souls update clears the site once its
        // minutes have elapsed (same pattern as the sim-side demolition test).
        city.sim.apply_commands(ui.commands().as_ref());
        assert!(
            demolition_status(&city.sim, house).is_some(),
            "the recorded command started the demolition job"
        );
        city.sim.write::<prototypes::GameTime>().tick.0 +=
            (u64::from(quote.minutes) + 1) * prototypes::TICKS_PER_MINUTE;
        city.sim.tick(&mut Simulation::schedule(), []);
        assert!(
            city.sim.map().get(house).is_none(),
            "the abandoned growable is demolished once its job has run"
        );
    }

    #[test]
    fn auto_bulldoze_keeps_manual_undo_separate() {
        let mut city = city();
        abandon_a_house(&mut city);
        crate::init::init();
        let ui = UiWorld::with_defaults();
        ui.write::<Settings>().auto_bulldoze_abandoned = true;
        ui.commands().push(WorldCommand::UndoConstruction);
        auto_bulldoze_sweep(&city.sim, &ui);
        finish_auto_bulldoze(&ui);
        assert!(matches!(
            ui.commands().as_ref(),
            [WorldCommand::UndoConstruction]
        ));
    }

    #[test]
    fn auto_bulldoze_off_stages_no_demolitions() {
        let mut city = city();
        let house = abandon_a_house(&mut city);
        crate::init::init();
        let ui = UiWorld::with_defaults();
        *ui.write::<Settings>() = Settings::default();

        auto_bulldoze_sweep(&city.sim, &ui);
        finish_auto_bulldoze(&ui);

        assert!(
            ui.commands().as_ref().is_empty(),
            "with the toggle off the sweep stages nothing"
        );
        assert!(
            city.sim.map().get(house).is_some(),
            "the abandoned growable stands"
        );
    }

    #[test]
    fn auto_bulldoze_skips_sites_the_bulldozer_is_waiting_to_confirm() {
        let mut city = city();
        let house = abandon_a_house(&mut city);
        let quote = demolition_quote(&city.sim, house).unwrap().quote;

        crate::init::init();
        let ui = UiWorld::with_defaults();
        *ui.write::<Settings>() = JSON::decode(br#"{"auto_bulldoze_abandoned":true}"#).unwrap();
        ui.write::<BulldozerState>()
            .pending_demolitions
            .push(WorldCommand::MapStartDemolition { site: house, quote });

        auto_bulldoze_sweep(&city.sim, &ui);
        finish_auto_bulldoze(&ui);

        assert!(
            ui.commands().as_ref().is_empty(),
            "the player's own pending demolition owns the site"
        );
    }

    #[test]
    fn auto_bulldoze_does_not_double_stage_a_site_already_queued() {
        let mut city = city();
        let house = abandon_a_house(&mut city);
        let quote = demolition_quote(&city.sim, house).unwrap().quote;

        crate::init::init();
        let ui = UiWorld::with_defaults();
        *ui.write::<Settings>() = JSON::decode(br#"{"auto_bulldoze_abandoned":true}"#).unwrap();
        ui.commands()
            .push(WorldCommand::MapStartDemolition { site: house, quote });

        auto_bulldoze_sweep(&city.sim, &ui);
        finish_auto_bulldoze(&ui);

        assert_eq!(
            ui.commands().as_ref().len(),
            1,
            "the queued demolition is not duplicated"
        );
    }

    #[test]
    fn auto_bulldoze_passes_are_throttled_by_sim_time() {
        let mut city = city();
        abandon_a_house(&mut city);
        crate::init::init();
        let ui = UiWorld::with_defaults();
        *ui.write::<Settings>() = JSON::decode(br#"{"auto_bulldoze_abandoned":true}"#).unwrap();

        auto_bulldoze_sweep(&city.sim, &ui);
        finish_auto_bulldoze(&ui);
        assert_eq!(ui.commands().as_ref().len(), 1);
        *ui.commands() = WorldCommands::default();

        auto_bulldoze_sweep(&city.sim, &ui);
        finish_auto_bulldoze(&ui);
        assert!(
            ui.commands().as_ref().is_empty(),
            "a second pass inside the throttle window stages nothing"
        );

        city.sim.write::<prototypes::GameTime>().tick.0 += prototypes::TICKS_PER_MINUTE;
        auto_bulldoze_sweep(&city.sim, &ui);
        finish_auto_bulldoze(&ui);
        assert_eq!(
            ui.commands().as_ref().len(),
            1,
            "the next game minute sweeps again"
        );
    }
}
