use crate::gui::notifications::command_message;
use crate::gui::roadbuild::{draw_topology_preview, ConstructionPreviewCache, PrecisionSnap};
use crate::gui::{ErrorTooltip, PotentialCommands, Tool};
use crate::inputmap::{DeckPicker, InputAction, InputMap};
use crate::rendering::immediate::ImmediateDraw;
use crate::uiworld::UiWorld;
use geom::{Color, Vec2, Vec3};
use goryak::{minrow, on_secondary_container, padxy, selectable_label_primary, textc};
use simulation::map::building_parking::curb_edge;
use simulation::map::{Map, MapProject, PathEndpoint, ProjectFilter, ProjectKind, RoadSide};
use simulation::world_command::WorldCommand;
use simulation::Simulation;

const SNAP_COLOR: Color = Color::new(0.87, 0.97, 1.0, 1.0);

#[derive(Default)]
pub(crate) struct FootpathTool {
    curved: bool,
    start: Option<EndpointPick>,
    end: Option<EndpointPick>,
    quoted_cost: Option<simulation::economy::RoadConstructionCost>,
    crossing: bool,
    preview: ConstructionPreviewCache<(PathEndpoint, PathEndpoint, Option<[i32; 2]>)>,
    pending: bool,
    limited: bool,
    encroaches: bool,
}

#[derive(Clone, Copy)]
struct EndpointPick {
    endpoint: PathEndpoint,
    centerline: bool,
}

impl EndpointPick {
    fn facing(self, map: &Map, position: Vec3, toward: Vec2) -> PathEndpoint {
        let (true, PathEndpoint::Sidewalk(anchor)) = (self.centerline, self.endpoint) else {
            return self.endpoint;
        };
        let Some(road) = map.get(anchor.road) else {
            return self.endpoint;
        };
        let (_, _, tangent) = road.points().project_segment_dir(position);
        let side = if tangent.xy().perpendicular().dot(toward - position.xy()) > 0.0 {
            RoadSide::Right
        } else {
            RoadSide::Left
        };
        map.pick_path_sidewalk(anchor.road, side, anchor.station_cm)
            .unwrap_or(self.endpoint)
    }
}

impl FootpathTool {
    pub(crate) fn cancel(&mut self) -> bool {
        let had_start = self.start.take().is_some();
        self.end = None;
        self.quoted_cost = None;
        self.crossing = false;
        self.preview.clear();
        self.pending = false;
        self.limited = false;
        self.encroaches = false;
        had_start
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
                _ => {
                    "Choose a start on the ground, a sidewalk, a road end, a junction or a footpath"
                }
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
            if state.crossing {
                textc(
                    color,
                    "Crossing: each road is split and walkers cross at a crosswalk",
                );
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

fn draw_endpoint(
    draw: &mut ImmediateDraw,
    map: &Map,
    endpoint: PathEndpoint,
    pos: Vec3,
    color: Color,
) {
    let marker = marker_position(map, endpoint, pos).up(0.8);
    if matches!(endpoint, PathEndpoint::Ground { .. }) {
        draw.stroke_circle(marker, 1.4, 0.45).color(color);
    } else {
        // Draw above the road surface and give snaps a different marker from free endpoints.
        draw.stroke_circle(marker, 2.5, 0.6).color(SNAP_COLOR);
        draw.circle(marker, 0.9).color(color);
    }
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
    let start = state.start.and_then(|pick| {
        map.path_endpoint_position(pick.endpoint)
            .map(|pos| (pick, pos))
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
    if let Some((pick, anchor)) = start {
        if !no_snapping && attachment.is_none() && input.act.contains(&InputAction::PrecisionRoad) {
            let start = MapProject {
                pos: anchor,
                kind: match pick.endpoint {
                    PathEndpoint::PathEnd { joint, .. } | PathEndpoint::Junction { joint, .. } => {
                        ProjectKind::Intersection(joint)
                    }
                    endpoint => endpoint
                        .road()
                        .map_or(ProjectKind::Ground, ProjectKind::Road),
                },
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
    let cursor = cursor.and_then(|endpoint| {
        let pos = map.path_endpoint_position(endpoint)?;
        // A pick in the middle of the carriageway leaves the side to the path's heading.
        // An explicit curb pick keeps that side, including when setting a curve.
        let centerline = matches!(endpoint, PathEndpoint::Sidewalk(_))
            && pos.xy().distance2(pointer.xy()) <= 1.0;
        Some((
            EndpointPick {
                endpoint,
                centerline,
            },
            pos,
        ))
    });
    let success = simulation::colors().gui_success;
    let danger = simulation::colors().gui_danger;
    if cursor.is_none() && state.end.is_none() {
        let reason = if blocked {
            "Choose a sidewalk, a road end or an ordinary junction at ground level"
        } else {
            "Choose dry ground or a road with a sidewalk"
        };
        *uiw.write::<ErrorTooltip>() = ErrorTooltip::new(reason);
        draw.stroke_circle(pointer.up(0.8), 1.4, 0.45).color(danger);
    }
    let Some((from, a)) = start else {
        if let Some((pick, pos)) = cursor {
            draw_endpoint(&mut draw, &map, pick.endpoint, pos, success);
            if click {
                state.start = Some(pick);
            }
        }
        return;
    };
    let (end_pick, b) = if let Some(pick) = state.end {
        let Some(pos) = map.path_endpoint_position(pick.endpoint) else {
            state.end = None;
            *uiw.write::<ErrorTooltip>() = ErrorTooltip::new("The selected footpath end changed");
            return;
        };
        (pick, pos)
    } else if let Some(cursor) = cursor {
        cursor
    } else {
        return;
    };
    let control = state.end.map(|_| [x, y]);
    let bend = state.end.map(|_| snapped.xy());
    let from = from.facing(&map, a, bend.unwrap_or(b.xy()));
    let to = end_pick.facing(&map, b, bend.unwrap_or(a.xy()));
    let command = WorldCommand::MapMakeWalkingPath { from, to, control };
    let choosing_end = state.curved && state.end.is_none();
    let selecting = click && !choosing_end;
    let (preview, pending) = state
        .preview
        .get(sim, (from, to, control), &command, selecting);
    let quoted = preview.as_ref().ok();
    let road = quoted.and_then(|quote| quote.road.as_ref());
    let crossing = road.is_some_and(|road| {
        !road.topology.crosswalks.is_empty() && !road.topology.splits.is_empty()
    });
    let limited = road.is_some_and(|road| road.topology.limited);
    let encroaches = road.is_some_and(|road| {
        !road.topology.building_frontages.is_empty() || !road.topology.building_zones.is_empty()
    });
    let quoted_cost = quoted.and_then(|quote| quote.road_cost);
    let color = if preview.is_ok() || choosing_end {
        success
    } else if pending {
        SNAP_COLOR
    } else {
        danger
    };
    let endpoint_color = if pending { SNAP_COLOR } else { color };
    draw_endpoint(&mut draw, &map, from, a, endpoint_color);
    draw_endpoint(&mut draw, &map, to, b, endpoint_color);
    if let Some(road) = road {
        draw.polyline(road.deck.as_slice().to_vec(), 3.0, false)
            .color(color.a(0.55));
        draw_topology_preview(&map, &mut draw, &road.topology);
    } else if a.distance2(b) > 0.01 {
        draw.line(a.up(0.25), b.up(0.25), 3.0).color(color.a(0.55));
    }
    let refusal = preview.as_ref().err().copied();
    state.crossing = crossing;
    state.limited = limited;
    state.encroaches = encroaches;
    state.quoted_cost = quoted_cost;
    state.pending = pending;
    if choosing_end {
        if click && from != to {
            state.end = Some(end_pick);
        }
        return;
    }
    if let Some(reason) = refusal.filter(|_| !pending) {
        *uiw.write::<ErrorTooltip>() =
            ErrorTooltip::new(command_message("MapMakeWalkingPath", reason));
    } else if selecting && refusal.is_none() {
        uiw.commands().push(command);
        state.cancel();
    }
}
