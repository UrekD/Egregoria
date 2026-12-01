use crate::gui::{overlays::land_tiles::preview_edit, Tool};
use crate::inputmap::{InputAction, InputMap};
use crate::rendering::immediate::ImmediateDraw;
use crate::uiworld::UiWorld;
use geom::Color;
use simulation::map::{IntersectionID, JunctionPlacementPreview, LightPolicy, TurnPolicy};
use simulation::map::{ProjectFilter, ProjectKind, TurnKind};
use simulation::world_command::{Rejection, WorldCommand};
use simulation::Simulation;
use std::time::Instant;

use super::roadbuild::{PREVIEW_REFRESH, ROAD_PREVIEW_WORK};

#[derive(Clone)]
pub struct IntersectionComponent {
    pub id: IntersectionID,
    pub turn_policy: TurnPolicy,
    pub light_policy: LightPolicy,
}

#[derive(Default)]
pub struct RoadEditorResource {
    pub inspect: Option<IntersectionComponent>,
    pub dirty: bool,
    pub placement: Option<Result<JunctionPlacementPreview, Rejection>>,
    pub confirm_placement: bool,
    pub cancel_placement: bool,
    placement_revision: Option<(u64, u64, u64, u64, usize)>,
    placement_checked_at: Option<Instant>,
}

impl RoadEditorResource {
    fn placement_needs_retry(&self) -> bool {
        matches!(self.placement, None | Some(Err(Rejection::BusyConflict)))
            && self
                .placement_checked_at
                .is_none_or(|at| at.elapsed() >= PREVIEW_REFRESH)
    }
}

/// RoadEditor tool
/// Allows to edit intersections properties like turns and signals
pub fn roadeditor(sim: &Simulation, uiworld: &UiWorld) {
    profiling::scope!("gui::roadeditor");
    let tool = uiworld.read::<Tool>();
    let inp = uiworld.read::<InputMap>();
    let mut state = uiworld.write::<RoadEditorResource>();
    let mut imm_draw = uiworld.write::<ImmediateDraw>();
    let map = sim.map();
    let commands = &mut *uiworld.commands();

    if !matches!(*tool, Tool::RoadEditor) {
        *state = RoadEditorResource::default();
        return;
    }

    if let Some(id) = state.inspect.as_ref().map(|x| x.id) {
        if let Some(inter) = map.intersections().get(id) {
            let lanes = map.lanes();
            let mut points_left = 8192_usize;
            for turn in inter.turns().take(256) {
                let Some(remaining) = points_left.checked_sub(turn.points.len()) else { break };
                points_left = remaining;

                let r = common::rand::randhash(turn.id);
                let col = Color::hsv(r * 360.0, 0.8, 0.6, 0.5);

                let or_src = unwrap_cont!(lanes.get(turn.id.src)).orientation_from(inter.id);
                let or_dst = unwrap_cont!(lanes.get(turn.id.dst)).orientation_from(inter.id);

                let p: Vec<_> = std::iter::once(turn.points.first() + or_src.z0() * 0.01)
                    .chain(turn.points.iter().copied())
                    .chain(std::iter::once(turn.points.last() + or_dst.z0() * 0.01))
                    .map(|x| x.up(0.05 + r * 0.01))
                    .collect();

                imm_draw.polyline(p, 1.0, false).color(col);
                if turn.kind == TurnKind::Driving {
                    crate::gui::traffic_repair::draw_arrow(&mut imm_draw, &turn.points, col.into());
                }
            }
        } else {
            state.inspect = None;
        }
    }

    if let Some(pointer) = inp.unprojected {
        let project = map.project(pointer, 10.0, ProjectFilter::INTER);
        let mut position = pointer;
        let mut color = simulation::colors().gui_disabled;
        if let ProjectKind::Intersection(id) = project.kind {
            position = project.pos;
            color = simulation::colors().gui_primary;
            let over_ui = goryak::pointer_over_ui(inp.screen.x, inp.screen.y)
                || engine::pointer_over_egui(inp.screen);
            if inp.just_act.contains(&InputAction::Select) && !over_ui {
                color = simulation::colors().gui_success;
                let inter = &map.intersections()[id];
                *state = RoadEditorResource {
                    inspect: Some(IntersectionComponent {
                        id,
                        turn_policy: inter.turn_policy,
                        light_policy: inter.light_policy,
                    }),
                    ..RoadEditorResource::default()
                };
            }
        }
        imm_draw.circle(position.up(0.5), 10.0).color(color);
    }

    let Some(interc) = state.inspect.clone() else {
        state.placement = None;
        return;
    };
    let Some(inter) = map.get(interc.id) else {
        return;
    };
    if std::mem::take(&mut state.cancel_placement) {
        state.inspect = Some(IntersectionComponent {
            id: inter.id,
            turn_policy: inter.turn_policy,
            light_policy: inter.light_policy,
        });
        state.placement = None;
        state.dirty = false;
        state.confirm_placement = false;
        return;
    }
    let confirm = std::mem::take(&mut state.confirm_placement);
    let changing_ring = state
        .inspect
        .as_ref()
        .is_some_and(|draft| draft.turn_policy.roundabout != inter.turn_policy.roundabout);
    let revision = map.road_preview_revision();
    if state.dirty
        || confirm
        || (changing_ring
            && (state.placement_revision != Some(revision) || state.placement_needs_retry()))
    {
        let command = WorldCommand::MapUpdateIntersectionPolicy {
            inter: interc.id,
            turn: interc.turn_policy,
            light: interc.light_policy,
        };
        if changing_ring {
            let staged = if confirm {
                command.preview(sim)
            } else {
                command.preview_with_work_limit(sim, ROAD_PREVIEW_WORK)
            };
            state.placement = Some(
                staged.map(|quote| quote.junction_placement.expect("ring edit stages geometry")),
            );
            state.placement_revision = Some(revision);
            state.placement_checked_at = Some(Instant::now());
            if confirm && state.placement.as_ref().is_some_and(Result::is_ok) {
                commands.push(command);
                state.placement = None;
            }
        } else {
            state.placement = None;
            if state.dirty && preview_edit(sim, uiworld, &command) {
                commands.push(command);
            } else if let Some(draft) = &mut state.inspect {
                draft.turn_policy = inter.turn_policy;
                draft.light_policy = inter.light_policy;
            }
        }
        state.dirty = false;
    }
    if let Some(Ok(preview)) = &state.placement {
        for outline in &preview.outlines {
            let points = outline
                .iter()
                .map(|point| point.up(0.8))
                .collect::<Vec<_>>();
            imm_draw
                .polyline(points, 1.0, true)
                .color(simulation::colors().gui_primary);
        }
        super::roadbuild::draw_topology_preview(&map, &mut imm_draw, &preview.topology);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rendering::immediate::OrderKind;
    use geom::vec3;
    use scenarios::ScenarioCtx;
    use simulation::map::{LanePatternBuilder, MapProject};
    use simulation::SimulationOptions;

    #[test]
    fn roadtools_preview_retries_a_transient_or_unacknowledged_roundabout_placement() {
        let mut state = RoadEditorResource {
            placement: Some(Err(Rejection::BusyConflict)),
            placement_checked_at: Some(Instant::now()),
            ..Default::default()
        };
        assert!(!state.placement_needs_retry());
        state.placement_checked_at = Some(Instant::now() - PREVIEW_REFRESH);
        assert!(state.placement_needs_retry());

        state.placement = None;
        assert!(state.placement_needs_retry());
        state.placement = Some(Err(Rejection::InvalidConnection));
        assert!(!state.placement_needs_retry());
    }

    #[test]
    fn p7_selected_junction_draws_directed_vehicle_arrowheads() {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            ..SimulationOptions::LEGACY
        });
        let (junction, expected) = {
            let mut map = ctx.sim.write::<simulation::map::Map>();
            let center = vec3(1500.0, 1500.0, 0.0);
            let endpoint = |pos: geom::Vec3| MapProject {
                pos: pos.xy().z(map.environment().height(pos.xy()).unwrap()),
                kind: ProjectKind::Ground,
            };
            let center = endpoint(center);
            let east = endpoint(center.pos + vec3(140.0, 0.0, 0.0));
            let north = endpoint(center.pos + vec3(0.0, 140.0, 0.0));
            let pattern = LanePatternBuilder::default().build();
            let (junction, _) = map.make_connection(east, center, None, &pattern).unwrap();
            let center = MapProject {
                pos: center.pos,
                kind: ProjectKind::Intersection(junction),
            };
            map.make_connection(north, center, None, &pattern).unwrap();
            let expected = map.intersections()[junction]
                .turns()
                .filter(|turn| turn.kind == TurnKind::Driving)
                .count();
            assert!(expected > 0);
            (junction, expected)
        };
        let uiw = UiWorld::with_defaults();
        *uiw.write::<Tool>() = Tool::RoadEditor;
        let map = ctx.sim.map();
        let inter = &map.intersections()[junction];
        uiw.write::<RoadEditorResource>().inspect = Some(IntersectionComponent {
            id: junction,
            turn_policy: inter.turn_policy,
            light_policy: inter.light_policy,
        });
        drop(map);

        roadeditor(&ctx.sim, &uiw);
        let draw = uiw.read::<ImmediateDraw>();
        assert_eq!(
            draw.orders
                .iter()
                .filter(|order| matches!(order.kind, OrderKind::Line { .. }))
                .count(),
            expected * 2,
            "every legal driving turn needs two lines forming its arrowhead"
        );
    }
}
