use crate::gui::{overlays::land_tiles::preview_edit, Tool};
use crate::inputmap::{InputAction, InputMap};
use crate::rendering::immediate::ImmediateDraw;
use crate::uiworld::UiWorld;
use geom::Color;
use prototypes::Money;
use simulation::economy::Government;
use simulation::map::{BuildingID, BuildingKind, IntersectionID, LightPolicy, TurnPolicy};
use simulation::map::{ProjectFilter, ProjectKind, TurnKind};
use simulation::souls::demolition::{demolition_quote, demolition_status};
use simulation::world_command::{ActionPreview, PlacementClearance, Rejection, WorldCommand};
use simulation::Simulation;
use std::time::Instant;

use super::roadbuild::{PREVIEW_REFRESH, ROAD_PREVIEW_WORK};

// A late receipt can still resolve the request after Apply becomes available again.
const ROUNDABOUT_RECEIPT_TIMEOUT: std::time::Duration = std::time::Duration::from_secs(5);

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
    pub placement: Option<Result<ActionPreview, Rejection>>,
    pub force_placement: bool,
    pub confirm_placement: bool,
    pub cancel_placement: bool,
    /// Ring sites the staged flow clears with MapStartDemolition alongside
    /// the conversion, so both undo as one step.
    pub pending_demolitions: Vec<BuildingID>,
    placement_revision: Option<(u64, u64, u64, u64, usize)>,
    placement_balance: Money,
    placement_checked_at: Option<Instant>,
    awaiting_ring: Option<(usize, WorldCommand, Instant)>,
}

impl RoadEditorResource {
    fn placement_needs_retry(&self) -> bool {
        matches!(self.placement, None | Some(Err(Rejection::BusyConflict)))
            && self
                .placement_checked_at
                .is_none_or(|at| at.elapsed() >= PREVIEW_REFRESH)
    }
}

fn roundabout_request(
    command: &WorldCommand,
) -> Option<(
    IntersectionID,
    TurnPolicy,
    LightPolicy,
    Option<(bool, Option<u64>)>,
)> {
    match *command {
        WorldCommand::MapConvertRoundabout {
            inter,
            turn,
            light,
            force,
            quote,
        } => Some((inter, turn, light, Some((force, quote)))),
        WorldCommand::MapUpdateIntersectionPolicy { inter, turn, light } => {
            Some((inter, turn, light, None))
        }
        _ => None,
    }
}

/// Ring sites a staged demolish+convert batch can clear. Every site of a
/// successful force preview is clearable by construction, but parking cannot
/// go through MapStartDemolition, so such a ring falls back to the plain
/// refusal. Sites whose demolition is already under way keep clearing by
/// their own quoted command and are skipped.
fn staged_demolition_sites(
    sim: &Simulation,
    clearance: &PlacementClearance,
) -> Option<Vec<BuildingID>> {
    let mut sites = Vec::with_capacity(clearance.buildings.len());
    for &site in &clearance.buildings {
        let map = sim.map();
        let building = map.get(site)?;
        if matches!(
            building.kind,
            BuildingKind::ParkingGarage(_) | BuildingKind::ParkingLot { .. }
        ) {
            return None;
        }
        if demolition_status(sim, site).is_some_and(|view| view.phase.is_some()) {
            continue;
        }
        if demolition_quote(sim, site).is_err() {
            return None;
        }
        sites.push(site);
    }
    Some(sites)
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

    let Some(mut interc) = state.inspect.clone() else {
        state.placement = None;
        state.awaiting_ring = None;
        state.pending_demolitions.clear();
        return;
    };
    let Some(inter) = map.get(interc.id) else {
        return;
    };
    let outcome = state.awaiting_ring.as_ref().and_then(|(index, command, _)| {
        let expected = roundabout_request(command);
        uiworld
            .received_commands()
            .placement(*index, |command| roundabout_request(command) == expected)
    });
    let applied = outcome.is_some_and(|outcome| outcome.is_ok());
    if let Some(Err(_)) = outcome {
        state.awaiting_ring = None;
        state.dirty = true;
    }
    if std::mem::take(&mut state.cancel_placement) || applied {
        interc.turn_policy = inter.turn_policy;
        interc.light_policy = inter.light_policy;
        state.inspect = Some(interc.clone());
        state.placement = None;
        state.awaiting_ring = None;
        state.pending_demolitions.clear();
        state.dirty = false;
    }
    if state
        .awaiting_ring
        .as_ref()
        .is_some_and(|(_, _, sent)| sent.elapsed() < ROUNDABOUT_RECEIPT_TIMEOUT)
    {
        return;
    }
    let confirm = std::mem::take(&mut state.confirm_placement);
    let changing_ring = state
        .inspect
        .as_ref()
        .is_some_and(|draft| draft.turn_policy.roundabout != inter.turn_policy.roundabout);
    let revision = map.road_preview_revision();
    let balance = sim.read::<Government>().money;
    let force = inp.act.contains(&InputAction::PrecisionRoad);
    let refresh = state.dirty
        || state.placement_revision != Some(revision)
        || state.placement_needs_retry()
        || state.force_placement != force
        || (matches!(state.placement, Some(Err(Rejection::InsufficientFunds)))
            && state.placement_balance != balance);
    if changing_ring && (refresh || confirm) {
        let mut command = if interc.turn_policy.roundabout.is_some() {
            WorldCommand::MapConvertRoundabout {
                inter: interc.id,
                turn: interc.turn_policy,
                light: interc.light_policy,
                force,
                quote: None,
            }
        } else {
            WorldCommand::MapUpdateIntersectionPolicy {
                inter: interc.id,
                turn: interc.turn_policy,
                light: interc.light_policy,
            }
        };
        let approved = if confirm && !refresh {
            state
                .placement
                .as_ref()
                .and_then(|preview| preview.as_ref().ok())
        } else {
            None
        };
        // The staged flow re-quotes its pending demolitions at commit; a site
        // whose quote went stale drops back to a fresh preview instead.
        let approved = approved.filter(|_| {
            state.pending_demolitions.iter().all(|&site| {
                demolition_quote(sim, site).is_ok()
            })
        });
        if let Some(approved) = approved {
            if !state.pending_demolitions.is_empty() {
                for &site in &state.pending_demolitions {
                    let quote = demolition_quote(sim, site)
                        .expect("commit re-quoted the pending demolitions");
                    commands.push(WorldCommand::MapStartDemolition {
                        site,
                        quote: quote.quote,
                    });
                }
                // The conversion rides along without a quote: the batch
                // already staged the demolitions the ring clearance quotes.
                if let WorldCommand::MapConvertRoundabout { quote, .. } = &mut command {
                    *quote = None;
                }
                state.awaiting_ring =
                    Some((commands.as_ref().len(), command.clone(), Instant::now()));
                commands.push(command);
            } else {
                if let WorldCommand::MapConvertRoundabout { quote, .. } = &mut command {
                    *quote = approved.roundabout_quote;
                }
                state.awaiting_ring =
                    Some((commands.as_ref().len(), command.clone(), Instant::now()));
                commands.push(command);
            }
            state.pending_demolitions.clear();
            state.placement = None;
        } else {
            state.pending_demolitions.clear();
            let previewed = if confirm {
                command.preview(sim)
            } else {
                command.preview_with_work_limit(sim, ROAD_PREVIEW_WORK)
            };
            // A ring that hits buildings refuses with BuildingOverlap; re-
            // preview with force to learn exactly which sites it clears, and
            // stage their demolitions alongside the conversion.
            state.placement = Some(match previewed {
                Err(Rejection::BuildingOverlap)
                    if !force && matches!(command, WorldCommand::MapConvertRoundabout { .. }) =>
                {
                    let forced = WorldCommand::MapConvertRoundabout {
                        inter: interc.id,
                        turn: interc.turn_policy,
                        light: interc.light_policy,
                        force: true,
                        quote: None,
                    };
                    match forced.preview(sim) {
                        Ok(preview) => {
                            match staged_demolition_sites(sim, &preview.clearance) {
                                Some(sites) if !sites.is_empty() => {
                                    state.pending_demolitions = sites;
                                    Ok(preview)
                                }
                                _ => Err(Rejection::BuildingOverlap),
                            }
                        }
                        Err(reason) => Err(reason),
                    }
                }
                result => result,
            });
        }
        state.placement_revision = Some(revision);
        state.placement_balance = balance;
        state.placement_checked_at = Some(Instant::now());
        state.force_placement = force;
        state.dirty = false;
    } else if !changing_ring {
        state.placement = None;
        state.pending_demolitions.clear();
        if !state.dirty {
            return;
        }
        let command = WorldCommand::MapUpdateIntersectionPolicy {
            inter: interc.id,
            turn: interc.turn_policy,
            light: interc.light_policy,
        };
        if preview_edit(sim, uiworld, &command) {
            commands.push(command);
        } else if let Some(draft) = &mut state.inspect {
            draft.turn_policy = inter.turn_policy;
            draft.light_policy = inter.light_policy;
        }
        state.dirty = false;
    }
    if let Some(Ok(action)) = &state.placement {
        let Some(preview) = &action.junction_placement else {
            return;
        };
        crate::gui::notifications::draw_placement_clearance(sim, &mut imm_draw, &action.clearance);
        let color = if state.force_placement {
            simulation::colors().gui_danger
        } else {
            simulation::colors().gui_primary
        };
        for outline in &preview.outlines {
            let points = outline
                .iter()
                .map(|point| point.up(0.8))
                .collect::<Vec<_>>();
            imm_draw
                .polyline(points, 1.0, true)
                .color(color);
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
    fn edits_ux_roundabout_retries_a_refused_apply_when_funds_change() {
        refused_roundabout(false);
    }

    #[test]
    fn edits_ux_roundabout_recovers_when_no_receipt_arrives() {
        refused_roundabout(true);
    }

    fn refused_roundabout(drop_receipt: bool) {
        use crate::sim_thread::{AppliedBatch, BatchId, Boundary};
        use crate::uiworld::ReceivedCommands;
        use geom::{vec2, Vec2, OBB};
        use prototypes::{BuildingGen, Money};
        use simulation::economy::Government;
        use simulation::map::{BuildingKind, RoundaboutPolicy};
        use simulation::world_command::CommandOutcomes;

        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let mut sim = Simulation::new_authored_flat(4, 0).unwrap();
        let (selection, house) = {
            let mut map = sim.write::<simulation::map::Map>();
            let ground = |point: Vec2, map: &simulation::map::Map| {
                MapProject::ground(point.z(map.environment().height(point).unwrap()))
            };
            let center = vec2(1500.0, 1500.0);
            let pattern = LanePatternBuilder::default().build();
            let east = ground(center + Vec2::X * 150.0, &map);
            let center_ground = ground(center, &map);
            let (id, _) = map
                .make_connection(east, center_ground, None, &pattern)
                .unwrap();
            let center_project = MapProject {
                pos: map.get(id).unwrap().pos,
                kind: ProjectKind::Intersection(id),
            };
            for dir in [Vec2::Y, -Vec2::X, -Vec2::Y] {
                let end = ground(center + dir * 150.0, &map);
                map.make_connection(center_project, end, None, &pattern)
                    .unwrap();
            }
            let house = map
                .build_special_building(
                    &OBB::new(center + vec2(12., 12.), Vec2::X, 4., 4.),
                    BuildingKind::House,
                    BuildingGen::NoWalkway {
                        door_pos: Vec2::ZERO,
                    },
                    None,
                    None,
                )
                .unwrap();
            let joint = map.get(id).unwrap();
            let mut turn_policy = joint.turn_policy;
            turn_policy.roundabout = Some(RoundaboutPolicy {
                radius: RoundaboutPolicy::min_radius(4).unwrap(),
            });
            (
                IntersectionComponent {
                    id,
                    turn_policy,
                    light_policy: joint.light_policy,
                },
                house,
            )
        };
        sim.write::<simulation::map_dynamic::BuildingInfos>()
            .insert(house);
        let uiw = UiWorld::with_defaults();
        *uiw.write::<Tool>() = Tool::RoadEditor;
        uiw.write::<InputMap>()
            .act
            .insert(InputAction::PrecisionRoad);
        {
            let mut state = uiw.write::<RoadEditorResource>();
            state.inspect = Some(selection);
            state.dirty = true;
        }
        let funds = sim.read::<Government>().money;
        roadeditor(&sim, &uiw);
        assert!(matches!(
            uiw.read::<RoadEditorResource>().placement,
            Some(Ok(_))
        ));
        uiw.write::<RoadEditorResource>().confirm_placement = true;
        roadeditor(&sim, &uiw);
        let commands = std::mem::take(&mut *uiw.commands());
        assert_eq!(commands.as_ref().len(), 1);
        let revision = sim.map().road_preview_revision();
        if drop_receipt {
            let sent = Instant::now() - ROUNDABOUT_RECEIPT_TIMEOUT;
            {
                let mut state = uiw.write::<RoadEditorResource>();
                state.awaiting_ring.as_mut().unwrap().2 = sent;
                state.placement_checked_at = Some(sent);
            }
            roadeditor(&sim, &uiw);
            let state = uiw.read::<RoadEditorResource>();
            assert!(matches!(state.placement, Some(Ok(_))));
            assert!(uiw.commands().as_ref().is_empty());
            return;
        }
        sim.write::<Government>().money = Money::ZERO;
        sim.apply_commands(commands.iter());
        let outcomes = sim.read::<CommandOutcomes>();
        let rejections = outcomes.rejections_for(0);
        assert!(matches!(rejections, [(_, Rejection::InsufficientFunds)]));
        let id = BatchId {
            generation: 1,
            sequence: 1,
        };
        uiw.write::<ReceivedCommands>().receive(&AppliedBatch {
            id,
            boundary: Boundary {
                generation: 1,
                completed_step: 0,
                last_batch: Some(id),
                tick: sim.get_tick(),
            },
            advanced: false,
            outcome_sequence: outcomes.batch_seq(),
            accepted_indices: outcomes.accepted.clone(),
            rejections: rejections
                .iter()
                .map(|&(command, reason)| (0, command, reason))
                .collect(),
            link_outcomes: Vec::new(),
            water_edits: Vec::new(),
            tile_purchases: Vec::new(),
            traffic_edits: Vec::new(),
            commands,
        });
        drop(outcomes);
        roadeditor(&sim, &uiw);
        assert!(matches!(
            uiw.read::<RoadEditorResource>().placement,
            Some(Err(Rejection::InsufficientFunds))
        ));
        *uiw.write::<ReceivedCommands>() = ReceivedCommands::default();
        sim.write::<Government>().money = funds;
        roadeditor(&sim, &uiw);
        assert!(matches!(
            uiw.read::<RoadEditorResource>().placement,
            Some(Ok(_))
        ));
        assert_eq!(sim.map().road_preview_revision(), revision);

        let now = Instant::now();
        {
            let mut state = uiw.write::<RoadEditorResource>();
            state.placement = Some(Err(Rejection::BusyConflict));
            state.placement_checked_at = Some(now);
        }
        roadeditor(&sim, &uiw);
        assert!(matches!(
            uiw.read::<RoadEditorResource>().placement,
            Some(Err(Rejection::BusyConflict))
        ));
        uiw.write::<RoadEditorResource>().placement_checked_at = Some(now - PREVIEW_REFRESH);
        roadeditor(&sim, &uiw);
        assert!(matches!(
            uiw.read::<RoadEditorResource>().placement,
            Some(Ok(_))
        ));
        assert_eq!(sim.map().road_preview_revision(), revision);
    }

    /// Item 4 fixture: an ordinary four-arm junction on flat ground with the
    /// ring radius the tool offers for four roads.
    fn ring_fixture() -> (Simulation, IntersectionComponent) {
        use geom::{vec2, vec3, Vec2};
        use simulation::map::RoundaboutPolicy;

        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let sim = Simulation::new_with_options(simulation::SimulationOptions {
            terrain_size: 1,
            save_replay: false,
            ..simulation::SimulationOptions::LEGACY
        });
        let selection = {
            let mut map = sim.write::<simulation::map::Map>();
            let ground = |point: Vec2| MapProject::ground(vec3(point.x, point.y, 0.0));
            let center = vec2(250.0, 300.0);
            let pattern = LanePatternBuilder::default().build();
            let (id, _) = map
                .make_connection(
                    ground(center + Vec2::X * 150.0),
                    ground(center),
                    None,
                    &pattern,
                )
                .unwrap();
            let center_project = MapProject {
                pos: map.get(id).unwrap().pos,
                kind: ProjectKind::Intersection(id),
            };
            for dir in [Vec2::Y, -Vec2::X, -Vec2::Y] {
                map.make_connection(
                    center_project,
                    ground(center + dir * 150.0),
                    None,
                    &pattern,
                )
                .unwrap();
            }
            let joint = map.get(id).unwrap();
            let mut turn_policy = joint.turn_policy;
            turn_policy.roundabout = Some(RoundaboutPolicy {
                radius: RoundaboutPolicy::min_radius(4).unwrap(),
            });
            IntersectionComponent {
                id,
                turn_policy,
                light_policy: joint.light_policy,
            }
        };
        (sim, selection)
    }

    /// Item 4: a zoned house near a corner of the ring no longer blocks the
    /// conversion. Without force the tool classifies the ring, offers the
    /// staged batch, and Apply stages demolish + convert together.
    #[test]
    fn roundabout_stages_the_ring_zoned_house_demolition_with_the_conversion() {
        use geom::{vec2, OBB, Vec2};
        use prototypes::BuildingGen;
        use simulation::map::BuildingKind;
        use simulation::world_command::CommandOutcomes;

        let (mut sim, selection) = ring_fixture();
        let junction_id = selection.id;
        // Exact geometry the item-3 force-clear test proves the clearance scan sees.
        let house = {
            let mut map = sim.write::<simulation::map::Map>();
            map.build_special_building(
                &OBB::new(vec2(262.0, 312.0), Vec2::X, 4.0, 4.0),
                BuildingKind::House,
                BuildingGen::NoWalkway {
                    door_pos: Vec2::ZERO,
                },
                None,
                None,
            )
            .expect("a house goes up inside the ring")
        };
        sim.write::<simulation::map_dynamic::BuildingInfos>()
            .insert(house);
        assert!(matches!(
            sim.map().get(house).unwrap().kind,
            BuildingKind::House
        ));

        let uiw = UiWorld::with_defaults();
        *uiw.write::<Tool>() = Tool::RoadEditor;
        {
            let mut state = uiw.write::<RoadEditorResource>();
            state.inspect = Some(selection);
            state.dirty = true;
        }
        // No PrecisionRoad held: the tool must offer the staged replacement
        // instead of a bare refusal.
        roadeditor(&sim, &uiw);
        assert!(
            matches!(
                uiw.read::<RoadEditorResource>().placement,
                Some(Ok(_))
            ),
            "the zoned house in the ring is cleared by the staged batch: {:?}",
            uiw.read::<RoadEditorResource>().placement
        );
        uiw.write::<RoadEditorResource>().confirm_placement = true;
        roadeditor(&sim, &uiw);
        let commands = std::mem::take(&mut *uiw.commands());
        let [
            WorldCommand::MapStartDemolition { site, .. },
            WorldCommand::MapConvertRoundabout {
                inter, force, quote, ..
            },
        ] = commands.as_ref()
        else {
            panic!(
                "confirm stages demolish + convert as one batch, got {:?}",
                commands.as_ref()
            )
        };
        assert_eq!(*site, house);
        assert_eq!(*inter, junction_id);
        assert!(!force);
        assert!(quote.is_none());

        sim.apply_commands(commands.iter());
        let outcomes = sim.read::<CommandOutcomes>();
        assert!(
            outcomes.rejections_for(0).is_empty(),
            "{:?}",
            outcomes.rejections_for(0)
        );
        assert!(sim.map().get(junction_id).unwrap().is_roundabout());
        assert!(matches!(
            sim.map().get(house).unwrap().kind,
            BuildingKind::SiteRemnant
        ));
    }

    /// Item 4: a service building inside the ring keeps blocking the
    /// conversion, surfaces its specific reason, and is never auto-demolished.
    #[test]
    fn roundabout_refuses_a_service_building_in_the_ring_with_its_specific_reason() {
        use geom::{vec2, Vec2, OBB};
        use prototypes::BuildingGen;
        use simulation::map::BuildingKind;

        let (sim, selection) = ring_fixture();
        let site = {
            let mut map = sim.write::<simulation::map::Map>();
            map.build_special_building(
                &OBB::new(vec2(262.0, 312.0), Vec2::X, 4.0, 4.0),
                BuildingKind::ExternalTrading,
                BuildingGen::NoWalkway {
                    door_pos: Vec2::ZERO,
                },
                None,
                None,
            )
            .unwrap()
        };
        sim.write::<simulation::map_dynamic::BuildingInfos>()
            .insert(site);

        let uiw = UiWorld::with_defaults();
        *uiw.write::<Tool>() = Tool::RoadEditor;
        {
            let mut state = uiw.write::<RoadEditorResource>();
            state.inspect = Some(selection);
            state.dirty = true;
        }
        roadeditor(&sim, &uiw);
        assert!(
            matches!(
                uiw.read::<RoadEditorResource>().placement,
                Some(Err(Rejection::ProtectedPlacementBuilding))
            ),
            "the service building blocks the ring with its specific reason: {:?}",
            uiw.read::<RoadEditorResource>().placement
        );
        uiw.write::<RoadEditorResource>().confirm_placement = true;
        roadeditor(&sim, &uiw);
        assert!(
            uiw.commands().as_ref().is_empty(),
            "the service building is never staged for demolition"
        );
        assert!(sim.map().get(site).is_some());
    }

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
