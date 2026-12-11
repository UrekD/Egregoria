use crate::gui::notifications::command_message;
use crate::gui::roadbuild::{draw_topology_preview, ConstructionPreviewCache, PrecisionSnap};
use crate::gui::{ErrorTooltip, PotentialCommands, Tool};
use crate::inputmap::{DeckPicker, InputAction, InputMap};
use crate::rendering::immediate::ImmediateDraw;
use crate::uiworld::UiWorld;
use geom::{Color, Vec2, Vec3};
use goryak::{minrow, on_secondary_container, padxy, selectable_label_primary, textc};
use simulation::map::{
    Map, MapProject, PathEndpoint, ProjectFilter, ProjectKind, RoadID, RoadSide,
    WalkingPathAttachment, WalkingPathSummary,
};
use simulation::world_command::WorldCommand;
use simulation::Simulation;

const SNAP_COLOR: Color = Color::new(0.87, 0.97, 1.0, 1.0);

#[derive(Default)]
pub(crate) struct FootpathTool {
    curved: bool,
    start: Option<EndpointPick>,
    end: Option<EndpointPick>,
    quoted_cost: Option<simulation::economy::RoadConstructionCost>,
    summary: Option<WalkingPathSummary>,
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

/// A sidewalk attachment on `road` as near `pointer` as the map accepts, for a pointer that
/// is too close to a road end for the exact spot to be legal.
///
/// The map refuses a sidewalk join closer to a junction than its interface plus the road width
/// (`Map::path_station`), so the nearest legal station lies that far from the end. Rather than
/// copy that rule, walk inward from the pointer until the map accepts a station, then back off
/// in finer steps to the first accepted one.
fn nearest_legal_sidewalk(map: &Map, road: RoadID, pointer: Vec2) -> Option<PathEndpoint> {
    const COARSE_CM: i64 = 50;
    const FINE_CM: i64 = 10;
    let road = map.get(road)?;
    if road.is_walking_path() || !road.allows_motor_access() || !road.has_sidewalks() {
        return None;
    }
    let points = road.points();
    let (center, end) = points.project_segment_2d(pointer);
    let start = end.checked_sub(1)?;
    let forward = (points[end] - points[start]).xy().try_normalize()?;
    let station = points
        .segments()
        .take(start)
        .map(|segment| segment.src.distance(segment.dst))
        .sum::<f32>()
        + points[start].distance(center);
    let station_cm = (station * 100.0).round() as i64;
    let side = if forward.perpendicular().dot(pointer - center.xy()) > 0.0 {
        RoadSide::Right
    } else {
        RoadSide::Left
    };
    // The road end the pointer is nearest to; walk away from it, but no further than the
    // nearest legal join could be.
    let inward = if station * 2.0 <= road.length() {
        1
    } else {
        -1
    };
    // Past the end margin a refusal has another cause (water, ground height), which must
    // stay a refusal instead of snapping towards the middle of the road.
    let margin =
        road.interface_from(if inward > 0 { road.src } else { road.dst }) + road.width.max(3.0);
    if station.min(road.length() - station) > margin {
        return None;
    }
    let reach = margin + 2.0;
    let pick = |offset_cm: i64| {
        let at = u32::try_from(station_cm + inward * offset_cm).ok()?;
        map.pick_path_sidewalk(road.id, side, at)
    };
    let limit_cm = (reach * 100.0) as i64;
    let coarse = (0..=limit_cm)
        .step_by(COARSE_CM as usize)
        .find(|&o| pick(o).is_some())?;
    let fine = (coarse - COARSE_CM + FINE_CM..=coarse)
        .step_by(FINE_CM as usize)
        .find(|&o| pick(o).is_some())
        .unwrap_or(coarse);
    pick(fine)
}

fn centimeters(point: Vec2) -> [i32; 2] {
    [
        (point.x * 100.0).round() as i32,
        (point.y * 100.0).round() as i32,
    ]
}

fn draw_endpoint(
    draw: &mut ImmediateDraw,
    map: &Map,
    endpoint: PathEndpoint,
    pos: Vec3,
    color: Color,
) {
    let marker = map.walking_path_marker(endpoint, pos).up(0.8);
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
    let attachment = over_road.and_then(|hit| {
        map.pick_path_attachment(hit.kind, pointer)
            .or_else(|| match hit.kind {
                ProjectKind::Road(road) => nearest_legal_sidewalk(&map, road, pointer.xy()),
                _ => None,
            })
    });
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
    let summary = quoted
        .filter(|_| !pending)
        .and_then(|quote| quote.walking_path.clone());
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
    state.summary = summary;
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

#[cfg(test)]
mod ux1516_tests {
    use super::*;
    use geom::{vec2, vec3};
    use scenarios::ScenarioCtx;
    use simulation::map::LanePatternBuilder;
    use simulation::SimulationOptions;

    /// A dead-end road running east from (1500, 1500).
    fn dead_end(ctx: &ScenarioCtx) -> (simulation::map::IntersectionID, RoadID) {
        let mut map = ctx.sim.write::<Map>();
        let center = vec3(1500.0, 1500.0, 0.0);
        let endpoint = |pos: Vec3| MapProject {
            pos: pos.xy().z(map.environment().height(pos.xy()).unwrap()),
            kind: ProjectKind::Ground,
        };
        let (a, b) = (endpoint(center), endpoint(center + vec3(140.0, 0.0, 0.0)));
        let pattern = LanePatternBuilder::default().build();
        let (joint, _) = map.make_connection(b, a, None, &pattern).unwrap();
        let road = map.intersections()[joint].roads[0];
        (joint, road)
    }

    #[test]
    fn ux1516_road_end_sidewalk_attachment_is_the_nearest_legal_station() {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            ..SimulationOptions::LEGACY
        });
        let (joint, road) = dead_end(&ctx);
        let map = ctx.sim.map();
        let end = map.intersections()[joint].pos;
        let r = &map.roads()[road];
        // The least distance from the junction at which the map accepts a sidewalk join.
        let legal_minimum = r.interface_from(joint) + r.width.max(3.0);
        for offset in [0.0, 5.0, 15.0, 30.0] {
            for side in [-1.0, 1.0] {
                let pointer = end.xy() + vec2(offset, side * r.width * 0.5);
                let endpoint = nearest_legal_sidewalk(&map, road, pointer)
                    .unwrap_or_else(|| panic!("no attachment at {offset} m"));
                assert!(matches!(endpoint, PathEndpoint::Sidewalk(_)));
                let at = map.path_endpoint_position(endpoint).unwrap();
                let gap = at.xy().distance(end.xy());
                assert!(
                    gap >= legal_minimum - 0.11 && gap <= legal_minimum + 0.11,
                    "{offset} m {side}: attached {gap} m out, the legal minimum is {legal_minimum}"
                );
                let PathEndpoint::Sidewalk(anchor) = endpoint else {
                    unreachable!()
                };
                // Nothing closer to the junction is accepted. Stations count from `src`.
                let closer = if r.dst == joint {
                    anchor.station_cm + 15
                } else {
                    anchor.station_cm.saturating_sub(15)
                };
                assert!(map.pick_path_sidewalk(road, anchor.side, closer).is_none());
            }
        }
        // A pointer already past the minimum is left where it is by the exact pick.
        assert!(map
            .pick_path_attachment(ProjectKind::Road(road), end + vec3(60.0, 0.0, 0.0))
            .is_some_and(|e| matches!(e, PathEndpoint::Sidewalk(_))));
    }

    /// Road `a` of `dead_end` plus a sidewalk-less road north of its junction, so the
    /// junction attach is refused and only the sidewalk can take a footpath.
    fn refused_junction(ctx: &ScenarioCtx) -> (simulation::map::IntersectionID, RoadID) {
        let (joint, road) = dead_end(ctx);
        let mut map = ctx.sim.write::<Map>();
        let pos = map.intersections()[joint].pos;
        let north = pos + vec3(0.0, 140.0, 0.0);
        let pattern = LanePatternBuilder {
            sidewalks: simulation::map::RoadSides::None,
            ..LanePatternBuilder::default()
        }
        .build();
        let north_z = map.environment().height(north.xy()).unwrap();
        map.make_connection(
            MapProject {
                pos: north.xy().z(north_z),
                kind: ProjectKind::Ground,
            },
            MapProject {
                pos,
                kind: ProjectKind::Intersection(joint),
            },
            None,
            &pattern,
        )
        .unwrap();
        assert!(map.pick_path_junction(joint).is_none());
        (joint, road)
    }

    fn click_at(ctx: &ScenarioCtx, uiw: &UiWorld, at: Vec2) {
        let z = ctx.sim.map().environment().height(at).unwrap();
        {
            let mut input = uiw.write::<InputMap>();
            input.just_act.clear();
            input.just_act.insert(InputAction::Select);
            input.screen = geom::vec2(640.0, 360.0);
            input.unprojected = Some(at.z(z));
        }
        *uiw.write::<ErrorTooltip>() = ErrorTooltip::default();
        update(&ctx.sim, uiw);
        uiw.write::<FootpathTool>().preview.clear();
    }

    #[test]
    fn ux1516_refused_junction_attaches_at_the_nearest_legal_station_through_update() {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            ..SimulationOptions::LEGACY
        });
        let (joint, road) = refused_junction(&ctx);
        let mut uiw = UiWorld::with_defaults();
        uiw.insert(crate::rendering::OrbitCamera::from_camera(
            geom::Camera::new(Vec3::ZERO, 1280.0, 720.0),
        ));
        *uiw.write::<Tool>() = Tool::Footpath;
        let (end, legal_minimum) = {
            let map = ctx.sim.map();
            let r = &map.roads()[road];
            (
                map.intersections()[joint].pos,
                r.interface_from(joint) + r.width.max(3.0),
            )
        };

        // Beside the carriageway, past the junction ring but inside the refused margin.
        let width = ctx.sim.map().roads()[road].width;
        let inside = end.xy() + vec2(legal_minimum - 12.0, width * 0.5);
        click_at(&ctx, &uiw, inside);
        let pick = uiw.read::<FootpathTool>().start;
        let pick = pick.expect("a refused junction must not block the whole end zone");
        let PathEndpoint::Sidewalk(_) = pick.endpoint else {
            panic!("expected a sidewalk attachment")
        };
        let at = ctx.sim.map().path_endpoint_position(pick.endpoint).unwrap();
        let gap = at.xy().distance(end.xy());
        assert!(
            (gap - legal_minimum).abs() <= 0.11,
            "attached {gap} m out, the legal minimum is {legal_minimum}"
        );
        assert!(uiw.read::<ErrorTooltip>().msg.is_none());
    }

    #[test]
    fn ux1516_fallback_stays_within_the_end_margin() {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            ..SimulationOptions::LEGACY
        });
        let (joint, road) = dead_end(&ctx);
        let map = ctx.sim.map();
        let end = map.intersections()[joint].pos;
        let r = &map.roads()[road];
        let margin = r.interface_from(joint) + r.width.max(3.0);
        let side = r.width * 0.5;
        // Beyond the margin (here: mid-road) a refusal is a refusal for another reason; the
        // fallback must not snap towards the end.
        for offset in [margin + 1.0, margin + 10.0, 70.0] {
            assert!(
                nearest_legal_sidewalk(&map, road, end.xy() + vec2(offset, side)).is_none(),
                "{offset} m"
            );
        }
        assert!(nearest_legal_sidewalk(&map, road, end.xy() + vec2(margin - 1.0, side)).is_some());
    }
}
