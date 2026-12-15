use crate::gui::notifications::command_message;
use crate::gui::{ErrorTooltip, PendingPlacement, PlacementPreview, PotentialCommands, Tool};
use crate::inputmap::{InputAction, InputMap, UnitInput};
use crate::rendering::immediate::{ImmediateDraw, ImmediateSound};
use crate::rendering::service_mesh::{frontage_offset, instance_dir, model_depth};
use crate::uiworld::UiWorld;
use engine::AudioKind;
use geom::{Degrees, Intersect, Vec2, Vec3, OBB};
use prototypes::{try_prototype, GoodsCompanyID, RenderAsset, ServiceID, ServiceKind, Size2D};
use simulation::economy::progression::{can_build, BuildCapability};
use simulation::map::special_placement::{
    snap_special_building, PlacementError, SpecialRoadPreview,
};
use simulation::info_views::fields::RegionalMode;
use simulation::map::{
    BuildingKind, Map, ProjectFilter, RoadID, WaterSiteRequest, WaterSitingCursor, WaterSitingProof,
};
use simulation::world_command::{CommandOutcomes, Rejection, WorldCommand};
use simulation::Simulation;
use std::borrow::Cow;
use std::path::Path;
use std::task::Poll;

const MP_PLACEMENT_TIMEOUT_FRAMES: u64 = 300;
const REJECTION_TOOLTIP_FRAMES: u64 = 180;

pub struct SpecialBuildArgs {
    pub obb: OBB,
    pub connected_road: Option<RoadID>,
}

pub struct SpecialBuildKind {
    pub company: Option<GoodsCompanyID>,
    pub make: Box<dyn Fn(&SpecialBuildArgs) -> Vec<WorldCommand> + Send + Sync + 'static>,
    pub size: Size2D,
    pub asset: RenderAsset,
    pub road_snap: bool,
}

#[derive(Default)]
pub struct SpecialBuildingResource {
    pub opt: Option<SpecialBuildKind>,
    pub last_obb: Option<OBB>,
    pub rotation: Degrees,
    pending_batch_seq: u64,
    frame: u64,
    /// Reason the last submitted placement was rejected, and the frame it arrived on.
    rejection: Option<(Cow<'static, str>, u64)>,
    utility_preview: Option<(UtilityPreviewKey, SpecialRoadPreview)>,
    utility_press: Option<(engine::MouseButton, UtilityPreviewKey)>,
    siting: PlacementSiting,
}

/// Pages the physical water siting proofs for the previewed pose, so the
/// preview never reruns the cold helper through command pricing.
#[derive(Default)]
struct PlacementSiting {
    aim: Option<(simulation::info_views::WorldToken, Vec3, GoodsCompanyID)>,
    cursor: Option<WaterSitingCursor>,
    checked: Vec<(WaterSiteRequest, WaterSitingProof)>,
}

impl PlacementSiting {
    fn check(
        &mut self,
        sim: &Simulation,
        map: &Map,
        pointer: Vec3,
        company: GoodsCompanyID,
        request: WaterSiteRequest,
    ) -> Poll<WaterSitingProof> {
        let aim = Some((sim.info_world_token(), pointer, company));
        if self.aim != aim {
            *self = Self {
                aim,
                ..Self::default()
            };
        }
        self.checked
            .retain(|&(candidate, proof)| proof.matches(map, candidate));
        if let Some((_, proof)) = self
            .checked
            .iter()
            .find(|(candidate, _)| *candidate == request)
        {
            return Poll::Ready(*proof);
        }
        let result = crate::gui::overlays::fields::with_render_meter(|meter| {
            sim.placement_siting_page(request, &mut self.cursor, meter)
        });
        if let Some(Poll::Ready(proof)) = result {
            self.checked.push((request, proof));
            Poll::Ready(proof)
        } else {
            Poll::Pending
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
struct UtilityPreviewKey {
    world: simulation::info_views::WorldToken,
    company: GoodsCompanyID,
    at: Vec2,
}

pub(crate) fn reject_local_batch(
    uiw: &UiWorld,
    commands: &simulation::world_command::WorldCommands,
) {
    let mut preview = uiw.write::<PlacementPreview>();
    if preview.pending.as_ref().is_some_and(|pending| {
        commands
            .as_ref()
            .get(pending.index)
            .is_some_and(|command| pending.matches(command))
    }) {
        preview.pending = None;
        let mut placement = uiw.write::<SpecialBuildingResource>();
        placement.last_obb = None;
        placement.rejection = Some((
            "This placement exceeds the simulation's batch limit.".into(),
            placement.frame,
        ));
    }
}

/// SpecialBuilding tool
/// Allows to build special buildings like farms, factories, etc.
pub fn specialbuilding(sim: &Simulation, uiworld: &UiWorld) {
    specialbuilding_input(sim, uiworld, || crate::network::is_singleplayer(uiworld));
}

fn specialbuilding_input(sim: &Simulation, uiworld: &UiWorld, is_local: impl FnOnce() -> bool) {
    profiling::scope!("gui::specialbuilding");
    let mut state = uiworld.write::<SpecialBuildingResource>();
    let state = &mut *state;
    let tool = *uiworld.read::<Tool>();
    let mut preview = uiworld.write::<PlacementPreview>();
    if tool != Tool::SpecialBuilding {
        state.opt = None;
        state.last_obb = None;
        state.rejection = None;
        state.utility_preview = None;
        state.utility_press = None;
        state.siting = PlacementSiting::default();
        *preview = PlacementPreview::default();
        return;
    }

    state.frame = state.frame.wrapping_add(1);
    preview.ghost = None;
    uiworld.write::<PotentialCommands>().0.clear();
    let batch_seq = sim.read::<CommandOutcomes>().batch_seq();
    if let Some(pending) = &preview.pending {
        let echoed = uiworld
            .received_commands()
            .iter()
            .any(|command| pending.matches(command));
        let local = is_local();
        let accepted = if local
            && uiworld
                .try_read::<crate::uiworld::SaveLoadState>()
                .is_some_and(|io| io.threaded)
        {
            let Some(outcome) = uiworld
                .received_commands()
                .placement(pending.index, |input| pending.matches(input))
            else {
                return;
            };
            if let Err(Some(reason)) = outcome {
                state.rejection = Some((
                    command_message("MapBuildSpecialBuilding", reason),
                    state.frame,
                ));
            }
            outcome.is_ok()
        } else if local {
            // Singleplayer applies the whole command queue as one batch, so the placement
            // keeps its queue index in that batch. While it is still queued, the latest
            // outcomes belong to some other batch.
            let queued = uiworld
                .commands()
                .as_ref()
                .get(pending.index)
                .is_some_and(|command| pending.matches(command));
            if queued || batch_seq == state.pending_batch_seq {
                return;
            }
            let outcome = placement_outcome(&sim.read::<CommandOutcomes>(), pending.index);
            if let Err(Some(reason)) = outcome {
                let message = command_message("MapBuildSpecialBuilding", reason);
                state.rejection = Some((message, state.frame));
            }
            // The batch also publishes the placement when it is accepted.
            outcome.is_ok() && echoed
        } else {
            if !echoed && state.frame.wrapping_sub(pending.frame) < MP_PLACEMENT_TIMEOUT_FRAMES {
                return;
            }
            // Multiplayer echoes attempted commands, so also check that the exact
            // placement exists in the applied world.
            echoed
                && sim.map().buildings().values().any(|building| {
                    building.kind == pending.kind
                        && building.obb.corners == pending.obb.corners
                        && building.connected_road == pending.road
                })
        };
        preview.pending = None;
        state.last_obb = None;
        if accepted {
            state.opt = None;
        }
    }
    if let Some((message, since)) = state.rejection.clone() {
        if state.frame.wrapping_sub(since) < REJECTION_TOOLTIP_FRAMES {
            *uiworld.write::<ErrorTooltip>() = ErrorTooltip::new(message);
        } else {
            state.rejection = None;
        }
    }
    preview.company = state.opt.as_ref().and_then(|kind| kind.company);

    let inp = uiworld.read::<InputMap>();
    if goryak::pointer_over_ui(inp.screen.x, inp.screen.y) || engine::pointer_over_egui(inp.screen)
    {
        state.utility_press = None;
        return;
    }
    let map = sim.map();
    let mut draw = uiworld.write::<ImmediateDraw>();

    if inp.act.contains(&InputAction::Rotate) {
        state.rotation += Degrees(inp.wheel);
        state.rotation.normalize();
    }

    let SpecialBuildKind {
        company,
        size,
        ref asset,
        ref make,
        road_snap,
    } = *unwrap_or!(&state.opt, return);

    let mpos = unwrap_ret!(inp.unprojected);
    let hover_obb = OBB::new(mpos.xy(), state.rotation.vec2(), size.w, size.h);
    let utility = company
        .and_then(|id| try_prototype(ServiceID::from(id)).map(|proto| (id, proto.service_kind)))
        .filter(|&(_, kind)| matches!(kind, ServiceKind::WaterPump | ServiceKind::SewageOutlet))
        .filter(|_| road_snap);

    let mut draw = |obb: OBB, height, red| {
        let col = if red {
            simulation::colors().gui_danger.adjust_luminosity(1.3)
        } else if road_snap && utility.is_none() {
            simulation::colors().gui_success.adjust_luminosity(1.5)
        } else {
            simulation::colors().gui_primary.adjust_luminosity(1.5)
        };

        match asset {
            RenderAsset::Mesh { path } => {
                // A mesh smaller than its lot hugs the lot's road-side edge, as the renderer
                // and the picker place it.
                let pos = obb.center().z(height)
                    + model_depth(Path::new("assets"), &path.to_string_lossy())
                        .map(|depth| frontage_offset(&obb, depth))
                        .unwrap_or(Vec3::ZERO);
                draw.mesh(
                    path.to_string_lossy().to_string(),
                    pos,
                    instance_dir(&obb).unwrap_or(Vec3::X),
                )
                .color(col);
            }
            RenderAsset::Sprite { path } => {
                draw.textured_obb(obb, path.to_string_lossy().to_string(), height + 0.1)
                    .color(col);
            }
        }
    };

    if let Some(lock) = company.and_then(|id| can_build(sim, BuildCapability::Prototype(id)).err())
    {
        draw(hover_obb, mpos.z, true);
        *uiworld.write::<ErrorTooltip>() =
            ErrorTooltip::new(format!("Unlocks at {} citizens", lock.population));
        return;
    }

    let mut commit = inp.just_act.contains(&InputAction::Select);
    if let Some((company, _)) = utility {
        let key = UtilityPreviewKey {
            world: sim.info_world_token(),
            company,
            at: mpos.xy(),
        };
        let pointer = engine::pointer_frame();
        if pointer.blocked || pointer.interrupted {
            state.utility_press = None;
            return;
        }
        if let Some(UnitInput::Mouse(button)) = inp.select_press() {
            state.utility_press = Some((button, key));
            commit = false;
        }
        if let Some((button, pressed)) = state.utility_press {
            // Building edits elsewhere never cancel a press: placement is
            // validated against the live map when the button is released.
            if (pressed.world, pressed.company) != (key.world, key.company) {
                state.utility_press = None;
            } else if pointer.released_buttons.contains(&button) {
                state.utility_press = None;
                commit = true;
            }
        }
        if !commit {
            if state
                .utility_preview
                .as_ref()
                .is_none_or(|(previous, _)| *previous != key)
            {
                state.utility_preview = SpecialRoadPreview::new(key.at, size).map(|job| (key, job));
            }
            let result = state.utility_preview.as_mut().map(|(_, job)| {
                job.resume(
                    &map,
                    &mut crate::gui::overlays::cache::reference_frame_meter(),
                )
            });
            preview.ghost = None;
            let (obb, height, status, red) = match result {
                Some(std::task::Poll::Ready(Some((obb, road)))) => {
                    let height = map.environment().height(obb.center()).unwrap_or(mpos.z);
                    let gated = sim.regional_mode_enabled(RegionalMode::Placement);
                    let mut checking = false;
                    let mut rejected = None;
                    for cmd in make(&SpecialBuildArgs {
                        obb,
                        connected_road: Some(road),
                    }) {
                        let request = match &cmd {
                            WorldCommand::MapBuildSpecialBuilding {
                                pos,
                                kind: kind @ BuildingKind::GoodsCompany(_),
                                connected_road,
                                ..
                            } if gated => {
                                WaterSiteRequest::for_placement(*kind, *pos, *connected_road)
                            }
                            _ => None,
                        };
                        let outcome = match request {
                            Some(request) => match state.siting.check(
                                sim,
                                &map,
                                mpos,
                                company_id(&cmd).unwrap_or(utility.unwrap().0),
                                request,
                            ) {
                                Poll::Pending => {
                                    checking = true;
                                    break;
                                }
                                Poll::Ready(proof) => cmd
                                    .preview_with_water_siting(sim, proof)
                                    .map(|preview| preview.cost),
                            },
                            None => cmd.validate_and_price(sim),
                        };
                        if let Err(reason) = outcome {
                            rejected = Some(reason);
                            break;
                        }
                    }
                    if checking {
                        (hover_obb, mpos.z, "Checking utility site".into(), false)
                    } else if let Some(rejection) = rejected {
                        let message = placement_message(PlacementError::CommandRejected(rejection));
                        (obb, height, message, true)
                    } else {
                        preview.ghost = Some((obb, road));
                        (obb, height, "Siting checked on placement".into(), false)
                    }
                }
                Some(std::task::Poll::Pending) => {
                    (hover_obb, mpos.z, "Finding a road…".into(), false)
                }
                _ => (hover_obb, mpos.z, "No road nearby".into(), true),
            };
            draw(obb, height, red);
            *uiworld.write::<ErrorTooltip>() = ErrorTooltip::new(status);
            return;
        }
    } else {
        state.utility_preview = None;
        state.utility_press = None;
    }

    let (obb, height, cmds, road, using_fallback) = if road_snap {
        let build_commands = |args: &simulation::map::special_placement::SpecialBuildArgs| {
            let cmds = make(&SpecialBuildArgs {
                obb: args.obb,
                connected_road: Some(args.connected_road),
            });
            for cmd in &cmds {
                cmd.validate_and_price(sim)?;
            }
            Ok(cmds)
        };
        match snap_special_building(&map, mpos, size, build_commands) {
            Ok((snap, cmds)) => (
                snap.obb,
                snap.height,
                cmds,
                Some(snap.connected_road),
                snap.using_fallback,
            ),
            Err(failure) => {
                let message = placement_message(failure.error);
                *uiworld.write::<ErrorTooltip>() = ErrorTooltip::new(message);
                return if let Some(pose) = failure.attempted {
                    draw(pose.obb, pose.height.unwrap_or(mpos.z), true);
                } else {
                    draw(hover_obb, mpos.z, true);
                };
            }
        }
    } else {
        let cmds = make(&SpecialBuildArgs {
            obb: hover_obb,
            connected_road: None,
        });
        (hover_obb, mpos.z, cmds, None, false)
    };

    if (!road_snap
        && map
            .spatial_map()
            .query(
                obb,
                ProjectFilter::ROAD | ProjectFilter::INTER | ProjectFilter::BUILDING,
            )
            .next()
            .is_some())
        || state.last_obb.map(|x| x.intersects(&obb)).unwrap_or(false)
    {
        *uiworld.write::<ErrorTooltip>() =
            ErrorTooltip::new(Cow::Borrowed("Intersecting with something"));
        draw(obb, height, true);
        return;
    }

    draw(obb, height, false);
    preview.ghost = road.map(|road| (obb, road));
    if using_fallback {
        *uiworld.write::<ErrorTooltip>() =
            ErrorTooltip::new("Placement uses a nearby road because the closest road is blocked");
    }

    if commit {
        if let Some(WorldCommand::MapBuildSpecialBuilding { kind, .. }) = cmds.last() {
            preview.pending = Some(PendingPlacement {
                kind: *kind,
                obb,
                road,
                frame: state.frame,
                index: uiworld.commands().as_ref().len() + cmds.len() - 1,
            });
        }
        uiworld.commands().extend(cmds);
        state.rejection = None;
        uiworld
            .write::<ImmediateSound>()
            .play("road_lay", AudioKind::Ui);
        state.last_obb = Some(obb);
        state.pending_batch_seq = batch_seq;
    } else if let Some(last) = cmds.last() {
        uiworld.write::<PotentialCommands>().set(last.clone());
    }
}

fn company_id(command: &WorldCommand) -> Option<GoodsCompanyID> {
    match command {
        WorldCommand::MapBuildSpecialBuilding {
            kind: BuildingKind::GoodsCompany(id),
            ..
        } => Some(*id),
        _ => None,
    }
}

fn placement_message(error: PlacementError) -> Cow<'static, str> {
    match error {
            PlacementError::NoRoad => Cow::Borrowed("No road nearby"),
            PlacementError::NoSidewalk => Cow::Borrowed("Sidewalk required"),
            PlacementError::InsufficientFrontage {
                required_m,
                available_m,
            } => Cow::Owned(format!(
                "Needs {required_m:.1} m of road frontage, this road has {available_m:.1} m — use a longer road"
            )),
            PlacementError::IntersectionOverlap | PlacementError::Occupied => {
                Cow::Borrowed("Intersecting with something")
            }
            PlacementError::InvalidTerrain => Cow::Borrowed("Invalid terrain"),
            PlacementError::CommandRejected(Rejection::InvalidBuilding) => {
                Cow::Borrowed("Building entrance needs road access")
            }
            PlacementError::CommandRejected(Rejection::WaterServiceSite(reason)) => {
                Cow::Owned(reason.to_string())
            }
            PlacementError::CommandRejected(Rejection::InsufficientFunds) => {
                Cow::Borrowed("Not enough money to build here")
            }
            PlacementError::CommandRejected(reason @ Rejection::LandDenied(_)) => {
                crate::gui::notifications::command_message("MapBuildSpecialBuilding", reason)
            }
            PlacementError::CommandRejected(_) => {
                Cow::Borrowed("Cannot place this building here")
            }
        }
}

/// The most recent batch reports rejections by command index, including
/// multi-link operations that emitted more than one rejection.
fn placement_outcome(outcomes: &CommandOutcomes, index: usize) -> Result<(), Option<Rejection>> {
    if outcomes.accepted.contains(&index) {
        return Ok(());
    }
    Err(outcomes
        .rejections_for(index)
        .iter()
        .find(|(command, _)| *command == "MapBuildSpecialBuilding")
        .map(|&(_, reason)| reason))
}

impl PendingPlacement {
    fn matches(&self, command: &WorldCommand) -> bool {
        matches!(command, WorldCommand::MapBuildSpecialBuilding { kind, pos, connected_road, .. }
            if *kind == self.kind && pos.corners == self.obb.corners && *connected_road == self.road)
    }
}

#[cfg(test)]
mod tests {
    use geom::{vec2, vec3, Camera};
    use scenarios::{builders::grid_city, ScenarioCtx};
    use simulation::economy::Government;
    use simulation::map::BuildingKind;
    use simulation::world_command::WorldCommands;
    use simulation::{SimulationOptions, SlotId};

    use super::*;
    use crate::gui::overlays::{effective_overlay, OverlayMode};
    use crate::rendering::OrbitCamera;
    use crate::session::{self, WorldReplacement};
    use crate::uiworld::ReceivedCommands;

    #[test]
    fn u3_multiplayer_placement_releases_pending_when_echo_is_lost() {
        let fixture = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            ..SimulationOptions::LEGACY
        });
        crate::init::init();
        let uiw = UiWorld::with_defaults();
        *uiw.write::<Tool>() = Tool::SpecialBuilding;
        let obb = OBB::new(vec2(700.0, 700.0), geom::Vec2::X, 20.0, 20.0);
        let company = GoodsCompanyID::new("school");
        let prototype = company.prototype();
        {
            let mut state = uiw.write::<SpecialBuildingResource>();
            state.last_obb = Some(obb);
            state.opt = Some(SpecialBuildKind {
                company: Some(company),
                make: Box::new(|_| Vec::new()),
                size: prototype.size,
                asset: prototype.asset.clone(),
                road_snap: true,
            });
        }
        uiw.write::<PlacementPreview>().pending = Some(PendingPlacement {
            kind: BuildingKind::GoodsCompany(company),
            obb,
            road: None,
            frame: 0,
            index: 0,
        });

        specialbuilding_input(&fixture.sim, &uiw, || false);
        assert!(uiw.read::<PlacementPreview>().pending.is_some());
        for _ in 1..MP_PLACEMENT_TIMEOUT_FRAMES {
            specialbuilding_input(&fixture.sim, &uiw, || false);
        }
        assert!(uiw.read::<PlacementPreview>().pending.is_none());
        assert!(uiw.read::<SpecialBuildingResource>().last_obb.is_none());
        assert_eq!(uiw.read::<PlacementPreview>().company, Some(company));
    }

    #[test]
    fn p12_f1_utility_press_commits_on_release_despite_unrelated_building_edits() {
        use crate::inputmap::UnitInput;
        use engine::MouseButton;
        use scenarios::builders::place_company;

        let mut fixture = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        grid_city(&mut fixture, vec2(700.0, 700.0), 2, 2, 160.0);
        crate::init::init();
        let mut uiw = UiWorld::with_defaults();
        let camera = Camera::new(vec3(770.0, 700.0, 0.0), 1024.0, 768.0);
        uiw.insert(camera);
        uiw.insert(OrbitCamera::from_camera(camera));
        let company = GoodsCompanyID::new("water-pump");
        let prototype = company.prototype();
        let kind = BuildingKind::GoodsCompany(company);
        *uiw.write::<Tool>() = Tool::SpecialBuilding;
        uiw.write::<SpecialBuildingResource>().opt = Some(SpecialBuildKind {
            company: Some(company),
            make: Box::new(move |args: &SpecialBuildArgs| {
                vec![WorldCommand::MapBuildSpecialBuilding {
                    kind,
                    pos: args.obb,
                    gen: prototype.bgen,
                    zone: None,
                    connected_road: args.connected_road,
                }]
            }),
            size: prototype.size,
            asset: prototype.asset.clone(),
            road_snap: true,
        });
        uiw.write::<InputMap>().unprojected = Some(vec3(770.0, 688.0, 0.0));
        let tooltip = |uiw: &UiWorld| uiw.read::<ErrorTooltip>().msg.clone();
        for _ in 0..64 {
            specialbuilding(&fixture.sim, &uiw);
            if tooltip(&uiw).as_deref() != Some("Finding a road…") {
                break;
            }
        }

        uiw.write::<InputMap>()
            .set_select_press_for_test(Some(UnitInput::Mouse(MouseButton::Left)));
        specialbuilding(&fixture.sim, &uiw);
        uiw.write::<InputMap>().set_select_press_for_test(None);
        assert!(uiw
            .read::<SpecialBuildingResource>()
            .utility_press
            .is_some());
        // The city grows elsewhere while the button is held.
        place_company(&mut fixture, "bakery", vec2(780.0, 860.0)).unwrap();
        specialbuilding(&fixture.sim, &uiw);
        assert!(
            uiw.read::<SpecialBuildingResource>()
                .utility_press
                .is_some(),
            "an unrelated building edit cancelled the press"
        );
        engine::PointerFrame {
            released_buttons: [MouseButton::Left].into_iter().collect(),
            ..Default::default()
        }
        .publish();
        specialbuilding(&fixture.sim, &uiw);
        assert!(uiw
            .read::<SpecialBuildingResource>()
            .utility_press
            .is_none());
        // The release placed the pump, or live validation said why not. It never
        // fell back to the unchecked preview text.
        let placed = !uiw.commands().as_ref().is_empty();
        assert!(
            placed || tooltip(&uiw).as_deref() != Some("Siting checked on placement"),
            "the release was dropped"
        );
        engine::PointerFrame::default().publish();
    }

    #[test]
    fn u3_placement_restores_manual_mode_across_gestures_and_worlds() {
        let options = SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..SimulationOptions::LEGACY
        };
        let mut fixture = ScenarioCtx::new(options);
        grid_city(&mut fixture, vec2(700.0, 700.0), 2, 2, 160.0);
        crate::init::init();
        let mut uiw = UiWorld::with_defaults();
        let camera = Camera::new(vec3(770.0, 700.0, 0.0), 1024.0, 768.0);
        uiw.insert(camera);
        uiw.insert(OrbitCamera::from_camera(camera));

        let company = GoodsCompanyID::new("school");
        let prototype = company.prototype();
        let kind = BuildingKind::GoodsCompany(company);
        let make = move |args: &SpecialBuildArgs| {
            vec![WorldCommand::MapBuildSpecialBuilding {
                kind,
                pos: args.obb,
                gen: prototype.bgen,
                zone: None,
                connected_road: args.connected_road,
            }]
        };
        let arm = || {
            *uiw.write::<Tool>() = Tool::SpecialBuilding;
            uiw.write::<SpecialBuildingResource>().opt = Some(SpecialBuildKind {
                company: Some(company),
                make: Box::new(make),
                size: prototype.size,
                asset: prototype.asset.clone(),
                road_snap: true,
            });
        };
        let manual = OverlayMode::Transit;
        *uiw.write::<OverlayMode>() = manual;
        let effective = || {
            effective_overlay(
                *uiw.read::<OverlayMode>(),
                *uiw.read::<Tool>(),
                &uiw.read::<PlacementPreview>(),
            )
        };
        let auto = OverlayMode::Coverage(prototypes::ServiceKind::School);

        arm();
        uiw.write::<InputMap>().unprojected = Some(vec3(770.0, 688.0, 0.0));
        specialbuilding(&fixture.sim, &uiw);
        assert_eq!(effective(), auto);
        let ghost = uiw
            .read::<PlacementPreview>()
            .ghost
            .expect("valid school ghost");
        let unrelated = WorldCommand::MapBuildSpecialBuilding {
            kind,
            pos: OBB::new(vec2(-700.0, -700.0), geom::Vec2::X, 20.0, 20.0),
            gen: prototype.bgen,
            zone: None,
            connected_road: Some(ghost.1),
        };
        uiw.commands().push(unrelated.clone());
        uiw.write::<InputMap>().just_act.insert(InputAction::Select);
        specialbuilding(&fixture.sim, &uiw);
        uiw.write::<InputMap>().just_act.clear();
        assert_eq!(
            uiw.read::<PlacementPreview>()
                .pending
                .as_ref()
                .unwrap()
                .obb
                .corners,
            ghost.0.corners
        );
        let money = fixture.sim.read::<Government>().money;
        fixture.sim.apply_commands([&unrelated]);
        specialbuilding(&fixture.sim, &uiw);
        assert!(uiw.read::<PlacementPreview>().pending.is_some());

        let mut batch = std::mem::take(&mut *uiw.commands());
        assert_eq!(batch.as_ref().len(), 2);
        batch.push(WorldCommand::SetTaxRate {
            zone: simulation::map::ZoneKind::Residential,
            rate_permille: 100,
        });
        fixture.sim.write::<Government>().money = prototypes::Money::ZERO;
        fixture.sim.apply_commands(batch.iter());
        assert_eq!(fixture.sim.read::<CommandOutcomes>().accepted, [2]);
        assert_eq!(
            fixture.sim.read::<CommandOutcomes>().last,
            [
                ("MapBuildSpecialBuilding", Rejection::InvalidBuilding),
                ("MapBuildSpecialBuilding", Rejection::InsufficientFunds),
            ]
        );
        // The tooltip must come from the outcome even with no hovered world point.
        uiw.write::<InputMap>().unprojected = None;
        specialbuilding(&fixture.sim, &uiw);
        assert!(uiw.read::<PlacementPreview>().pending.is_none());
        assert!(uiw.read::<SpecialBuildingResource>().last_obb.is_none());
        assert_eq!(
            uiw.read::<ErrorTooltip>().msg.as_deref(),
            Some("Not enough money")
        );
        assert_eq!(effective(), auto);

        fixture.sim.write::<Government>().money = money;
        uiw.write::<InputMap>().unprojected = Some(vec3(770.0, 688.0, 0.0));
        uiw.write::<InputMap>().just_act.insert(InputAction::Select);
        specialbuilding(&fixture.sim, &uiw);
        uiw.write::<InputMap>().just_act.clear();
        let batch = std::mem::take(&mut *uiw.commands());
        fixture.sim.apply_commands(batch.iter());
        assert_eq!(fixture.sim.read::<CommandOutcomes>().accepted, [0]);
        *uiw.write::<ReceivedCommands>() =
            ReceivedCommands::new(WorldCommands::from(batch.as_ref().to_vec()));
        specialbuilding(&fixture.sim, &uiw);
        assert_eq!(effective(), manual);
        assert!(uiw.read::<PlacementPreview>().ghost.is_none());

        arm();
        specialbuilding(&fixture.sim, &uiw);
        session::close_modal(&uiw);
        assert_eq!(effective(), manual);
        specialbuilding(&fixture.sim, &uiw);

        arm();
        specialbuilding(&fixture.sim, &uiw);
        *uiw.write::<Tool>() = Tool::RoadbuildStraight;
        specialbuilding(&fixture.sim, &uiw);
        assert_eq!(effective(), manual);
        assert!(uiw.read::<SpecialBuildingResource>().opt.is_none());

        arm();
        specialbuilding(&fixture.sim, &uiw);
        let next = ScenarioCtx::new(options).sim;
        session::apply_world_replacement(
            &uiw,
            &mut fixture.sim,
            &mut Simulation::schedule(),
            WorldReplacement::Snapshot(next, SlotId::new("u3-overlay-test").unwrap()),
            |_| {},
        );
        assert_eq!(effective(), manual);
        assert!(uiw.read::<PlacementPreview>().company.is_none());
        assert!(uiw.read::<SpecialBuildingResource>().opt.is_none());
    }
}
