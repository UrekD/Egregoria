use crate::gui::roadbuild::{
    draw_topology_preview, placement_refusal, ConstructionPreviewCache, PrecisionSnap,
};
use crate::gui::{ErrorTooltip, PotentialCommands, Tool};
use crate::inputmap::{DeckPicker, InputAction, InputMap};
use crate::rendering::immediate::ImmediateDraw;
use crate::uiworld::UiWorld;
use geom::{Vec2, Vec3};
use goryak::{minrow, on_secondary_container, padxy, selectable_label_primary, textc};
use simulation::map::building_parking::curb_edge;
use simulation::map::{
    Map, MapProject, PathEndpoint, ProjectFilter, ProjectKind, WalkingPathAttachment,
    WalkingPathSummary,
};
use simulation::world_command::WorldCommand;
use simulation::Simulation;

#[derive(Default)]
pub(crate) struct FootpathTool {
    curved: bool,
    start: Option<PathEndpoint>,
    end: Option<PathEndpoint>,
    quoted_cost: Option<simulation::economy::RoadConstructionCost>,
    summary: Option<WalkingPathSummary>,
    preview: ConstructionPreviewCache<(PathEndpoint, PathEndpoint, Option<[i32; 2]>)>,
    pending: bool,
    limited: bool,
    encroaches: bool,
}

impl FootpathTool {
    pub(crate) fn cancel(&mut self) -> bool {
        let had_start = self.start.take().is_some();
        self.end = None;
        self.clear_quote();
        had_start
    }

    fn clear_quote(&mut self) {
        self.quoted_cost = None;
        self.summary = None;
        self.preview.clear();
        self.pending = false;
        self.limited = false;
        self.encroaches = false;
    }
}

pub(crate) fn properties(uiw: &UiWorld) {
    let mut state = uiw.write::<FootpathTool>();
    padxy(12.0, 8.0, || {
        minrow(8.0, || {
            if selectable_label_primary(!state.curved, "Straight").clicked {
                state.curved = false;
                state.end = None;
            }
            if selectable_label_primary(state.curved, "Curved").clicked {
                state.curved = true;
            }
            let instruction = match (state.start, state.end) {
                (_, Some(_)) => "Click to set the bend",
                (Some(_), None) => "Choose the end · Hold Shift for precision snapping",
                _ => "Choose a start on the ground, a footpath, a sidewalk or a junction",
            };
            let color = on_secondary_container();
            textc(color, instruction);
            if state.pending {
                textc(color, "Updating preview…");
            }
            if state.limited {
                textc(color, "Some construction effects could not be previewed");
            }
            if state.encroaches {
                textc(color, "Encroaches on occupied parcels or site zones");
            }
            if let Some(summary) = &state.summary {
                match summary.crossings.len() {
                    0 => (),
                    1 => textc(color, "Crosses 1 carriageway at a crosswalk"),
                    n => textc(color, format!("Crosses {n} carriageways at crosswalks")),
                }
                let curbs = summary
                    .endpoints
                    .iter()
                    .filter(|(attachment, _)| {
                        matches!(attachment, WalkingPathAttachment::Curb { .. })
                    })
                    .count();
                match curbs {
                    0 => (),
                    1 => textc(color, "Joins a sidewalk at the curb"),
                    _ => textc(color, "Joins sidewalks at both ends"),
                }
            }
            if let Some(cost) = state.quoted_cost {
                textc(
                    color,
                    format!(
                        "{} total · {} setup + {} lanes",
                        cost.total(),
                        cost.setup,
                        cost.lanes
                    ),
                );
            }
        });
    });
}

fn centimeters(point: Vec2) -> [i32; 2] {
    [
        (point.x * 100.0).round() as i32,
        (point.y * 100.0).round() as i32,
    ]
}

fn marker_position(map: &Map, endpoint: PathEndpoint, position: Vec3) -> Vec3 {
    if let PathEndpoint::Sidewalk(anchor) = endpoint {
        if let Some((edge, outward)) = curb_edge(map, anchor) {
            return edge - outward.z0() * 1.5;
        }
    }
    position
}

pub(crate) fn update(sim: &Simulation, uiw: &UiWorld) {
    if *uiw.read::<Tool>() != Tool::Footpath {
        return;
    }
    let mut potential = uiw.write::<PotentialCommands>();
    potential.0.clear();
    let mut state = uiw.write::<FootpathTool>();
    let input = uiw.read::<InputMap>();
    let over_ui = goryak::pointer_over_ui(input.screen.x, input.screen.y)
        || engine::pointer_over_egui(input.screen);
    if over_ui {
        return;
    }
    let map = sim.map();
    let surfaces = input.surface_hits(map.environment());
    let deck = input.ray.and_then(|ray| {
        DeckPicker::new(&map).pick(ray, &surfaces, ProjectFilter::ROAD | ProjectFilter::INTER)
    });
    let Some(pointer) = deck.map(|hit| hit.pos).or(input.unprojected) else {
        return;
    };
    let click = input.just_act.contains(&InputAction::Select) && uiw.can_author();
    let mut draw = uiw.write::<ImmediateDraw>();
    let mut snapped = pointer;
    let start = state.start.and_then(|endpoint| {
        map.path_endpoint_position(endpoint)
            .map(|pos| (endpoint, pos))
    });
    if state.start.is_some() && start.is_none() {
        state.cancel();
        *uiw.write::<ErrorTooltip>() = ErrorTooltip::new("The selected footpath start changed");
    }
    let no_snapping = input.act.contains(&InputAction::NoSnapping);
    let over_road = (!no_snapping && state.end.is_none())
        .then(|| {
            deck.or_else(|| {
                let hit = map.project(pointer, 2.0, ProjectFilter::ROAD | ProjectFilter::INTER);
                (!hit.is_ground()).then_some(hit)
            })
        })
        .flatten();
    let attachment = over_road.and_then(|hit| map.pick_path_attachment(hit.kind, pointer));
    // A road under the pointer that cannot take a footpath must not fall back to open
    // ground: that would put the path on the carriageway.
    let blocked = over_road.is_some() && attachment.is_none();
    if let Some((endpoint, anchor)) = start {
        if !no_snapping && attachment.is_none() && input.act.contains(&InputAction::PrecisionRoad) {
            let start = MapProject {
                pos: anchor,
                kind: endpoint
                    .road()
                    .map_or(ProjectKind::Ground, ProjectKind::Road),
            };
            let snap = PrecisionSnap::at(&map, start, anchor, pointer);
            snapped = snap
                .point
                .z(map.environment().height(snap.point).unwrap_or(pointer.z));
            snap.draw(&mut draw, anchor, snapped, 3.0);
        }
    }
    let [x, y] = centimeters(snapped.xy());
    let cursor = attachment.or_else(|| {
        if blocked {
            return None;
        }
        if deck.is_some_and(|hit| {
            (hit.pos.z - map.environment().height(hit.pos.xy()).unwrap_or(hit.pos.z)).abs() > 0.8
        }) && !no_snapping
            && state.end.is_none()
        {
            return None;
        }
        map.pick_path_ground(x, y)
    });
    if let Some(hit) = over_road.filter(|_| blocked) {
        let message = match hit.kind {
            ProjectKind::Intersection(_) => "This junction does not support a footpath attachment",
            _ => "Choose an at-grade sidewalk away from the ends of the road",
        };
        *uiw.write::<ErrorTooltip>() = ErrorTooltip::new(message);
    }
    let cursor_pos = cursor.and_then(|endpoint| map.path_endpoint_position(endpoint));
    let success = simulation::colors().gui_success;
    let danger = simulation::colors().gui_danger;
    let Some((from, a)) = start else {
        if let Some((endpoint, pos)) = cursor.zip(cursor_pos) {
            let marker = marker_position(&map, endpoint, pos);
            draw.stroke_circle(marker.up(0.2), 1.4, 0.45).color(success);
            if click {
                state.start = cursor;
            }
        } else {
            draw.stroke_circle(pointer.up(0.2), 1.4, 0.45).color(danger);
        }
        return;
    };
    let Some(to) = state.end.or(cursor) else {
        state.clear_quote();
        return;
    };
    let Some(b) = map.path_endpoint_position(to) else {
        state.end = None;
        state.clear_quote();
        return;
    };
    let control = state.end.map(|_| [x, y]);
    let command = WorldCommand::MapMakeWalkingPath { from, to, control };
    let markers = [marker_position(&map, from, a), marker_position(&map, to, b)];
    let choosing_end = state.curved && state.end.is_none();
    let selecting = click && !choosing_end;
    let (preview, pending) = state
        .preview
        .get(sim, (from, to, control), &command, selecting);
    let quoted = preview.as_ref().ok();
    let road = quoted.and_then(|quote| quote.road.as_ref());
    let summary = road
        .filter(|_| !pending)
        .map(|road| road.walking_path_summary([(from, a), (to, b)]));
    let limited = road.is_some_and(|road| road.topology.limited);
    let encroaches = road.is_some_and(|road| {
        !road.topology.building_frontages.is_empty() || !road.topology.building_zones.is_empty()
    });
    let quoted_cost = quoted.and_then(|quote| quote.road_cost);
    let color = if preview.is_ok() || choosing_end {
        success
    } else {
        danger
    };
    for marker in markers {
        draw.stroke_circle(marker.up(0.2), 1.4, 0.45).color(color);
    }
    if let Some(road) = road {
        draw.polyline(road.deck.as_slice().to_vec(), 3.0, false)
            .color(color.a(0.55));
        draw_topology_preview(&map, &mut draw, &road.topology);
    } else if a.distance2(b) > 0.01 {
        draw.line(a.up(0.25), b.up(0.25), 3.0).color(color.a(0.55));
    }
    let refusal = preview.as_ref().err().copied();
    state.summary = summary;
    state.limited = limited;
    state.encroaches = encroaches;
    state.quoted_cost = quoted_cost;
    state.pending = pending;
    if choosing_end {
        if click && from != to {
            state.end = Some(to);
        }
        return;
    }
    if let Some(reason) = refusal {
        *uiw.write::<ErrorTooltip>() =
            ErrorTooltip::new(placement_refusal("MapMakeWalkingPath", reason, selecting));
    } else if selecting {
        uiw.commands().push(command);
        state.cancel();
    }
}
