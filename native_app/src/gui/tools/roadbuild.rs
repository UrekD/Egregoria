use engine::AudioKind;
use geom::{Camera, Line, LinearColor, Radians, Ray, Spline};
use geom::{PolyLine3, Vec2, Vec3};
use itertools::Itertools;
use ordered_float::OrderedFloat;
use simulation::map::road_edit::{
    preview_road_upgrade, road_edit_stamp, RoadUpgrade, RoadUpgradePreview,
};
use simulation::map::{
    BuildingID, BuildingKind, LaneKind, LanePattern, LanePatternBuilder, Map, MapProject, ProjectFilter, ProjectKind,
    PylonPosition, RoadDrawnSpan, RoadID, SmallRoadPreset, MAX_WATER_BATCH_WORK, ROAD_Z_OFFSET,
    ZONE_CELL_SIZE,
};
use simulation::souls::demolition::{demolition_quote, demolition_status};
use simulation::world_command::{
    ActionPreview, PrepareBudget, Rejection, WorldCommand, WorldCommands,
};
use simulation::Simulation;
use std::collections::BTreeSet;
use std::time::{Duration, Instant};
use BuildState::{Curved, CurvedConnection, Hover, Start, StartCurved};
use ProjectKind::{Building, Ground, Intersection, Road};

use crate::gui::road_options::{
    released_target, street_tram_enabled, tram_revision, TramClick, TramPreview, TramPreviewWorker,
    TramRevision, TramTrack,
};
use crate::gui::{ErrorTooltip, PotentialCommands, Tool};
use crate::inputmap::{DeckPicker, InputAction, InputMap};
use crate::rendering::immediate::{ImmediateDraw, ImmediateSound};
use crate::uiworld::UiWorld;

#[derive(Copy, Clone, Debug, Default)]
pub enum BuildState {
    #[default]
    /// Default hovered state
    Hover,
    /// State in "Straight" mode after clicking on something
    Start(MapProject),
    /// State in "Curved" mode after clicking on something
    StartCurved(MapProject),
    /// State in "Curved" mode after second click on a road/inter: We have first/last point and
    /// next click determines the interpolation point
    CurvedConnection(MapProject, MapProject),
    /// State in "Curved" mode after second click on the ground: the Vec2 is the interpolation point
    Curved(Vec2, MapProject),
}

/// Road building tool
/// Allows to build roads and intersections
pub fn roadbuild(sim: &Simulation, uiworld: &UiWorld) {
    profiling::scope!("gui::roadbuild");
    let state = &mut *uiworld.write::<RoadBuildResource>();
    let immdraw = &mut *uiworld.write::<ImmediateDraw>();
    let immsound = &mut *uiworld.write::<ImmediateSound>();
    let potential_command = &mut *uiworld.write::<PotentialCommands>();
    let inp = uiworld.read::<InputMap>();
    let tool = *uiworld.read::<Tool>();
    let map = &*sim.map();
    let commands: &mut WorldCommands = &mut uiworld.commands();
    let cam = &*uiworld.read::<Camera>();

    if !tool.is_roadbuild() {
        state.build_state = Hover;
        state.height_offset = 0.0;
        state.preview.clear();
        state.clear_tram_preview();
        state.tram_readout = None;
        state.pending_replacement = None;
        return;
    }

    // Switching between straight and curved mode keeps the selected start point.
    state.build_state = match (tool, state.build_state) {
        (Tool::RoadbuildCurved, Start(start)) => StartCurved(start),
        (Tool::RoadbuildStraight, StartCurved(start) | Curved(_, start))
        | (Tool::RoadbuildStraight, CurvedConnection(start, _)) => Start(start),
        (_, build_state) => build_state,
    };

    let builder = if tool == Tool::LocalOneWay {
        LanePatternBuilder::local_one_way(state.local_curb_parking)
    } else {
        state.pattern_builder
    };
    let tram = state.tram_track.filter(|track| {
        tool != Tool::LocalOneWay
            && simulation::map_dynamic::transit::tram_enabled()
            && (*track == TramTrack::Dedicated || street_tram_enabled())
    });
    let revision = tram.map(|_| (tram_revision(sim), tool));
    if state.tram_scope != revision {
        state.tram_scope = revision;
        state.tram_target = None;
        state.retrofit_target = None;
    }
    let click = if let Some(track) = tram {
        let released = state.tram_click.released((tool, track), &inp);
        if engine::pointer_frame().interrupted {
            state.clear_tram_preview();
            return;
        }
        if released.is_none() && state.tram_target.is_none() && state.retrofit_target.is_none() {
            return;
        }
        released.unwrap_or(false)
    } else {
        state.clear_tram_preview();
        inp.just_act.contains(&InputAction::Select)
    };
    let worker = tram.and_then(|_| uiworld.try_read::<TramPreviewWorker>());
    state.tram_readout = None;
    if tram == Some(TramTrack::Retrofit) {
        let revision = revision.unwrap().0;
        if let Some(command) =
            state.preview_retrofit(sim, map, &inp, immdraw, worker.as_deref(), revision, click)
        {
            commands.push(command);
            immsound.play("road_lay", AudioKind::Ui);
        }
        return;
    }
    let tram_pattern = tram.map(TramTrack::pattern);
    let is_rail = tram.is_none() && builder.rail;
    let grid_size = 20.0;
    let nosnapping = inp.act.contains(&InputAction::NoSnapping);
    let precision = !nosnapping
        && inp.act.contains(&InputAction::PrecisionRoad)
        && !matches!(state.build_state, Hover);
    let attach = !nosnapping && !matches!(state.build_state, CurvedConnection(..));
    let surfaces = inp.surface_hits(map.environment());
    let deck = inp.ray.filter(|_| attach).and_then(|ray| {
        DeckPicker::new(map).pick(ray, &surfaces, ProjectFilter::ROAD | ProjectFilter::INTER)
    });
    let surface = surfaces
        .water
        .map(|hit| hit.point)
        .or_else(|| surfaces.ground.map(|(pos, _)| pos.xy().z(pos.z.max(0.0))))
        .or(inp.unprojected);
    let unproj = unwrap_ret!(surface
        .or_else(|| deck.map(|hit| hit.pos))
        .or_else(|| state.tram_target.map(|(_, project)| project.pos)));
    let mut interpolation_points: Vec<Vec3> = Vec::new();

    // Prepare mousepos depending on snap to grid or snap to angle
    let mousepos = match if precision {
        Snapping::None
    } else {
        state.snapping
    } {
        Snapping::None => state.mouse_height(map, unproj),
        Snapping::SnapToGrid => state.grid_mouse_height(map, unproj, grid_size),
        Snapping::SnapToAngle => {
            interpolation_points = state
                .possible_interpolations_for(map, unproj, is_rail)
                .unwrap_or_default();
            state.mouse_height(
                map,
                interpolation_points
                    .iter()
                    .filter_map(|&point| {
                        let distance = point.distance(unproj);
                        if distance < grid_size {
                            Some((point, distance))
                        } else {
                            None
                        }
                    })
                    .min_by_key(|(_, distance)| OrderedFloat(*distance))
                    .unwrap_or((unproj, 0.0))
                    .0,
            )
        }
    };

    let log_camheight = cam.eye().z.log10();

    // If a road was placed recently (as it is async with networking) prepare the next road.
    if !state.suppress_chaining {
        for command in uiworld.received_commands().iter() {
            if let WorldCommand::MapMakeConnection { to, pat, .. } = command {
                if pat.has_tram() != tram.is_some()
                    || tram_pattern.as_ref().is_some_and(|pattern| pattern != pat)
                {
                    continue;
                }
                if let proj @ MapProject {
                    kind: Intersection(_),
                    ..
                } = map.project(to.pos, 0.0, ProjectFilter::ALL)
                {
                    if matches!(tool, Tool::RoadbuildCurved) {
                        state.build_state = StartCurved(proj);
                    } else {
                        state.build_state = Start(proj);
                    }
                }
            }
        }
    }

    if inp.just_act.contains(&InputAction::UpElevation) {
        state.height_offset += 5.0;
        state.height_offset = state.height_offset.min(100.0);
    }

    if inp.just_act.contains(&InputAction::DownElevation) {
        state.height_offset -= 5.0;
        state.height_offset = state.height_offset.max(0.0);
    }

    let mut cur_proj = if attach {
        deck.unwrap_or_else(|| {
            project_ground_attachment(map, mousepos, (log_camheight * 5.0).clamp(1.0, 10.0))
        })
    } else {
        MapProject::ground(mousepos)
    };

    let patwidth = tram_pattern
        .as_ref()
        .map_or_else(|| builder.width(), LanePattern::width);

    if let Road(r_id) = cur_proj.kind {
        let r = &map.roads()[r_id];
        if r.points
            .first()
            .is_close(cur_proj.pos, r.interface_from(r.src) + patwidth * 0.5)
        {
            cur_proj = MapProject {
                kind: Intersection(r.src),
                pos: r.points.first(),
            };
        } else if r
            .points
            .last()
            .is_close(cur_proj.pos, r.interface_from(r.dst) + patwidth * 0.5)
        {
            cur_proj = MapProject {
                kind: Intersection(r.dst),
                pos: r.points.last(),
            };
        }
    }

    let mut measurement = None;
    if precision {
        let (start, anchor) = match state.build_state {
            Start(start) | StartCurved(start) | CurvedConnection(start, _) => (start, start.pos),
            Curved(control, start) => (start, control.z(start.pos.z)),
            Hover => unreachable!("precision requires a start point"),
        };
        let snap = PrecisionSnap::at(map, start, anchor, unproj);
        // Existing road and junction attachments keep their exact position.
        if cur_proj.is_ground() {
            let env = map.environment();
            let height = env
                .water_surface_elevation(snap.point)
                .or_else(|| env.height(snap.point))
                .unwrap_or(unproj.z);
            cur_proj.pos = state.mouse_height(map, snap.point.z(height));
        }
        measurement = Some((anchor, snap));
    }

    if let Some((_, target)) = state.tram_target {
        cur_proj = target;
    }

    let incompatible = |src, dst| {
        (!compatible(map, src, dst))
            .then_some("Choose two separate road endpoints at least 10 m apart")
    };
    let bad_angle = |src, heading| {
        (!check_angle(map, src, heading, is_rail)).then_some("Join the road at a wider angle")
    };
    let curve_refusal = |src: MapProject, dst: MapProject, control: Vec2| {
        incompatible(src, dst)
            .or_else(|| bad_angle(src, control))
            .or_else(|| bad_angle(dst, control))
            .or_else(|| {
                let curve = Spline {
                    from: src.pos.xy(),
                    to: dst.pos.xy(),
                    from_derivative: (control - src.pos.xy()) * std::f32::consts::FRAC_1_SQRT_2,
                    to_derivative: (dst.pos.xy() - control) * std::f32::consts::FRAC_1_SQRT_2,
                };
                curve.is_steep(patwidth).then_some("Make the bend gentler")
            })
    };
    let local_refusal = match (state.build_state, cur_proj.kind) {
        (Hover, Building(_)) => Some("Choose a road or ground endpoint"),
        (StartCurved(src), Ground) => {
            incompatible(src, cur_proj).or_else(|| bad_angle(src, cur_proj.pos.xy()))
        }
        (StartCurved(src), Intersection(_) | Road(_)) => incompatible(src, cur_proj),
        (Start(src), _) => incompatible(src, cur_proj)
            .or_else(|| bad_angle(src, cur_proj.pos.xy()))
            .or_else(|| bad_angle(cur_proj, src.pos.xy())),
        (CurvedConnection(src, dst), _) => curve_refusal(src, dst, cur_proj.pos.xy()),
        (Curved(control, src), _) => curve_refusal(src, cur_proj, control),
        _ => None,
    };
    let mut is_valid = local_refusal.is_none();
    let mut refusal = local_refusal.map(std::borrow::Cow::Borrowed);
    if let Some(reason) = local_refusal {
        if tram.is_none() {
            *uiworld.write::<ErrorTooltip>() = ErrorTooltip::new(reason);
        }
    }
    let build_pattern = || {
        tram_pattern
            .clone()
            .unwrap_or_else(|| state.lane_pattern(tool))
    };
    let build_args = match state.build_state {
        StartCurved(selected_proj) if !cur_proj.is_ground() => {
            Some((selected_proj, cur_proj, None, build_pattern()))
        }
        Start(selected_proj) => Some((selected_proj, cur_proj, None, build_pattern())),
        CurvedConnection(src, dst) => Some((src, dst, Some(cur_proj.pos.xy()), build_pattern())),

        Curved(interpoint, selected_proj) => {
            let inter = Some(interpoint);
            Some((selected_proj, cur_proj, inter, build_pattern()))
        }
        _ => None,
    };
    potential_command.0.clear();

    let mut points = None;
    let mut drawn_span = None;
    let mut placement = None;
    let mut detail = None;
    let mut replacement: Option<RoadClearance> = None;

    if let Some((src, dst, inter, ref pat)) = build_args {
        let command = WorldCommand::MapMakeConnection {
            from: src,
            to: dst,
            inter,
            pat: pat.clone(),
        };
        let mut selecting = is_valid && click;
        let (quote, pending) = if let Some(revision) = revision {
            (_, selecting) =
                released_target(&mut state.tram_target, revision, Some(cur_proj), selecting);
            let key = ((src.kind, src.pos), (dst.kind, dst.pos), inter, pat.clone());
            let request = command.clone();
            let quote =
                state
                    .tram_preview
                    .get(worker.as_deref(), revision.0, key, selecting, move |sim| {
                        request.preview(sim)
                    });
            (quote, quote.is_none())
        } else {
            state.preview(sim, &command, selecting)
        };
        let terminal = quote.is_some();
        match quote {
            Some(Ok(quote)) => {
                let preview = quote.road.as_ref().expect("connection preview has a deck");
                // Item 1: zoned growables in the deck's path are cleared by the batch;
                // special/service buildings keep blocking with the existing message.
                let clearance = RoadClearance::classify(sim, &preview.topology);
                if !clearance.blocked.is_empty() && local_refusal.is_none() {
                    let message =
                        placement_refusal("MapMakeConnection", Rejection::BuildingOverlap, selecting);
                    refusal = Some(message.clone());
                    if tram.is_none() {
                        *uiworld.write::<ErrorTooltip>() = ErrorTooltip::new(message);
                    }
                }
                points = Some(preview.deck.clone());
                drawn_span = preview.drawn_span;
                let color = if is_valid && clearance.blocked.is_empty() {
                    simulation::colors().gui_primary
                } else {
                    simulation::colors().gui_danger
                };
                for outline in &preview.junctions {
                    immdraw
                        .polyline(
                            outline.iter().map(|p| p.up(0.65)).collect::<Vec<_>>(),
                            1.0,
                            true,
                        )
                        .color(color);
                }
                if is_valid && clearance.blocked.is_empty() {
                    draw_topology_preview(map, immdraw, &preview.topology);
                    if !clearance.demolish.is_empty() {
                        draw_replacement_preview(map, immdraw, &clearance);
                    }
                    let mut readout = connection_readout(quote);
                    if !clearance.demolish.is_empty() {
                        let count = clearance.demolish.len();
                        readout.push_str(&format!(
                            "\nclears {count} zoned {}",
                            if count == 1 { "building" } else { "buildings" }
                        ));
                    }
                    if pending {
                        readout.push_str("\nUpdating preview…");
                    }
                    detail = Some(readout);
                    if selecting {
                        placement = Some(command);
                        if !clearance.demolish.is_empty() {
                            replacement = Some(clearance);
                        }
                    }
                }
            }
            Some(Err(reason)) => {
                if local_refusal.is_none() {
                    let message = if tram.is_some() {
                        crate::gui::notifications::command_message("MapMakeConnection", *reason)
                    } else {
                        placement_refusal("MapMakeConnection", *reason, selecting)
                    };
                    refusal = Some(message.clone());
                    if tram.is_none() {
                        *uiworld.write::<ErrorTooltip>() = ErrorTooltip::new(message);
                    }
                    if pending {
                        detail = Some("Updating preview…".into());
                    }
                }
                is_valid = false;
            }
            None => {
                is_valid = false;
                detail = Some("Checking track placement…".into());
            }
        }
        if terminal {
            state.tram_target = None;
        }
        if points.is_none() {
            let (a, b) = (src.pos, dst.pos);
            if a.is_finite() && b.is_finite() && a != b {
                let color = if is_valid {
                    simulation::colors().gui_primary
                } else {
                    simulation::colors().gui_danger
                };
                immdraw.line(a.up(0.4), b.up(0.4), patwidth).color(color);
            }
        }
    } else if cur_proj.kind == Ground
        && matches!(state.build_state, Hover)
        && map.environment().is_water(cur_proj.pos.xy())
    {
        is_valid = false;
        let message = "Start on dry land or attach to an elevated deck";
        refusal = Some(message.into());
        if tram.is_none() {
            *uiworld.write::<ErrorTooltip>() = ErrorTooltip::new(message);
        }
    }

    if let Some((anchor, _)) = &measurement {
        let measurement =
            precision_readout(map, *anchor, cur_proj, build_args.as_ref(), drawn_span);
        detail = Some(detail.map_or_else(
            || measurement.clone(),
            |quote| format!("{measurement}\n{quote}"),
        ));
    }
    if tram.is_some() {
        state.tram_readout = refusal
            .map(|message| (true, message.into_owned()))
            .or_else(|| detail.map(|message| (false, message)));
    } else if let Some(detail) = detail {
        let mut tooltip = uiworld.write::<ErrorTooltip>();
        tooltip.detail = Some(detail);
        tooltip.isworld = true;
    }

    state.update_drawing(
        map,
        immdraw,
        cur_proj,
        patwidth,
        is_valid,
        points,
        interpolation_points,
        build_args.as_ref().map(|(_, _, _, pattern)| pattern),
    );

    if let Some((anchor, snap)) = measurement {
        snap.draw(immdraw, anchor, cur_proj.pos, patwidth);
    }

    if is_valid && (click || placement.is_some()) {
        log::info!(
            "left clicked with state {:?} and {:?}",
            state.build_state,
            cur_proj.kind
        );

        match (state.build_state, cur_proj.kind) {
            (Hover, Ground | Road(_) | Intersection(_)) => {
                // Hover selection
                state.suppress_chaining = false;
                if tool == Tool::RoadbuildCurved {
                    state.build_state = StartCurved(cur_proj);
                } else {
                    state.build_state = Start(cur_proj);
                }
            }
            (StartCurved(v), Ground) => {
                // Set interpolation point
                state.build_state = Curved(cur_proj.pos.xy(), v);
            }
            (StartCurved(p), Road(_) | Intersection(_)) => {
                // Set interpolation point
                state.build_state = CurvedConnection(p, cur_proj);
            }

            (Start(_) | CurvedConnection(_, _) | Curved(_, _), _) => {
                if let Some(command) = placement {
                    match replacement.take() {
                        None => {
                            immsound.play("road_lay", AudioKind::Ui);
                            commands.push(command);
                        }
                        Some(clearance) => {
                            // Item 1: the deck clears zoned buildings first; with
                            // "Confirm before bulldozing" the batch waits for the bar.
                            if uiworld
                                .read::<crate::gui::windows::settings::Settings>()
                                .confirm_before_bulldozing
                            {
                                state.pending_replacement = Some(PendingRoadReplacement {
                                    connection: command,
                                    sites: clearance.demolish,
                                });
                            } else if let Err(message) =
                                stage_replacement(sim, &command, &clearance.demolish, commands)
                            {
                                *uiworld.write::<ErrorTooltip>() = ErrorTooltip::new(message);
                            } else {
                                immsound.play("road_lay", AudioKind::Ui);
                            }
                        }
                    }
                    state.build_state = Hover;
                    state.preview.clear();
                }
            }
            _ => {}
        }
    }
}

/// Draw the affected features of the prepared construction on the live map.
pub(super) fn draw_topology_preview(
    map: &Map,
    draw: &mut ImmediateDraw,
    topology: &simulation::map::RoadTopologyPreview,
) {
    let junction_color = LinearColor::new(0.35, 0.92, 0.99, 1.0);
    let split_color = LinearColor::new(1.0, 0.79, 0.2, 1.0);
    let danger = LinearColor::new(1.0, 0.17, 0.14, 1.0);
    for junction in &topology.junctions {
        let at = junction.position.up(1.05);
        if junction.existing.is_none() {
            draw.stroke_circle(at, 3.2, 0.8).color(junction_color);
        }
        if let Some(radius) = junction.roundabout_radius {
            draw.stroke_circle(at, radius, 1.2).color(junction_color);
        } else if let Some(radius) = junction.previous_roundabout_radius {
            draw.stroke_circle(at, radius, 1.2).color(danger);
        }
    }
    for split in &topology.splits {
        let at = split.position.up(1.2);
        draw.stroke_circle(at, 5.5, 1.3).color(split_color);
        for axis in [Vec2::X, Vec2::Y] {
            let offset = (axis * 2.2).z0();
            draw.line(at - offset, at + offset, 0.85).color(split_color);
        }
    }
    for crosswalk in &topology.crosswalks {
        for (point, heading) in crosswalk.equipoints_dir(2.0, false).take(128) {
            let across =
                (heading.xy().perpendicular() * simulation::map::CROSSWALK_WIDTH * 0.5).z0();
            let at = point.up(0.9);
            draw.line(at - across, at + across, 0.65)
                .color(LinearColor::new(0.98, 1.0, 0.95, 1.0));
        }
    }
    for &id in &topology.removed_lots {
        if let Some(lot) = map.get(id) {
            let z = lot.height + 0.38;
            draw.obb(lot.shape, z)
                .color(LinearColor::new(1.0, 0.15, 0.12, 0.34));
            draw.polyline(
                lot.shape.corners.map(|p| p.z(z + 0.08)).to_vec(),
                0.65,
                true,
            )
            .color(danger);
        }
    }
    for &id in &topology.building_frontages {
        if let Some(building) = map.get(id) {
            let shape = map.lot_origin(id).map_or(building.obb, |lot| lot.shape);
            let z = building.height + 0.55;
            draw.polyline(shape.corners.map(|p| p.z(z)).to_vec(), 0.9, true)
                .color(split_color);
        }
    }
    for &id in &topology.building_zones {
        if let Some(building) = map.get(id) {
            if let Some(zone) = &building.zone {
                let z = building.height + 0.55;
                draw.polyline(
                    zone.poly.iter().map(|p| p.z(z)).collect::<Vec<_>>(),
                    0.8,
                    true,
                )
                .color(split_color);
            }
        }
    }
    for &at in &topology.parking_entrances {
        draw.circle(at.up(0.9), 2.0).color(split_color);
        draw.stroke_circle(at.up(0.95), 3.4, 0.6).color(split_color);
    }
}

/// Which buildings the road batch clears before laying the deck (item 1: roads replace
/// zoned buildings by default). Client-side classification of the prepared topology:
/// zoned developed growables are replaceable; special/service and player-placed
/// non-zoned buildings keep blocking. A player-built house on a zoned lot is
/// indistinguishable from a growable without journal access, so it is replaceable too
/// (documented trade-off in the feasibility note).
#[derive(Debug, Default)]
pub(super) struct RoadClearance {
    /// Zoned developed buildings the batch demolishes before the deck goes down.
    pub demolish: BTreeSet<BuildingID>,
    /// Buildings that keep blocking the placement.
    pub blocked: BTreeSet<BuildingID>,
}

impl RoadClearance {
    pub fn classify(sim: &Simulation, topology: &simulation::map::RoadTopologyPreview) -> Self {
        let mut clearance = Self::default();
        let ids = topology.building_frontages.union(&topology.building_zones);
        for &id in ids {
            // Copy the classification out: the map borrow must not span the
            // demolition queries, which borrow the simulation again.
            let developed = sim
                .map()
                .get(id)
                .is_some_and(|building| building.development().is_some());
            if !developed {
                clearance.blocked.insert(id);
                continue;
            }
            if demolition_status(sim, id).is_some_and(|status| status.quote.is_some()) {
                // An active demolition job already covers the site.
                continue;
            }
            if demolition_quote(sim, id).is_err() {
                clearance.blocked.insert(id);
                continue;
            }
            clearance.demolish.insert(id);
        }
        clearance
    }
}

/// Highlight the zoned buildings the batch will clear (red fill, like removed lots).
fn draw_replacement_preview(
    map: &Map,
    draw: &mut ImmediateDraw,
    clearance: &RoadClearance,
) {
    let danger = LinearColor::new(1.0, 0.15, 0.12, 0.34);
    let edge = LinearColor::new(1.0, 0.17, 0.14, 1.0);
    for &id in &clearance.demolish {
        let Some(building) = map.get(id) else {
            continue;
        };
        let shape = map.lot_origin(id).map_or(building.obb, |lot| lot.shape);
        let z = building.height + 0.38;
        draw.obb(shape, z).color(danger);
        draw.polyline(shape.corners.map(|p| p.z(z + 0.08)).to_vec(), 0.65, true)
            .color(edge);
    }
}

/// A road placement that must clear zoned buildings first, waiting for the
/// "Confirm before bulldozing" bar (item 1).
#[derive(Clone)]
pub(crate) struct PendingRoadReplacement {
    /// The prepared connection, staged after the demolitions.
    pub connection: WorldCommand,
    /// Zoned buildings the deck clears; re-quoted when the batch is staged.
    pub sites: BTreeSet<BuildingID>,
}

/// Stage the demolitions (re-quoted, they are money-bearing) followed by the
/// connection, so the frame's batch undoes as one step.
fn stage_replacement(
    sim: &Simulation,
    connection: &WorldCommand,
    sites: &BTreeSet<BuildingID>,
    commands: &mut WorldCommands,
) -> Result<(), std::borrow::Cow<'static, str>> {
    for &site in sites {
        let quote = demolition_quote(sim, site)
            .map_err(|reason| {
                crate::gui::notifications::command_message("MapStartDemolition", reason)
            })?
            .quote;
        commands.push(WorldCommand::MapStartDemolition { site, quote });
    }
    commands.push(connection.clone());
    Ok(())
}

/// The confirm bar's "Confirm": stage the pending replacement batch.
pub(crate) fn confirm_pending_replacement(
    sim: &Simulation,
    uiworld: &UiWorld,
) -> Result<(), std::borrow::Cow<'static, str>> {
    let pending = uiworld
        .read::<RoadBuildResource>()
        .pending_replacement
        .clone()
        .expect("confirmation requires a pending replacement");
    let result = {
        let mut commands = uiworld.commands();
        stage_replacement(sim, &pending.connection, &pending.sites, &mut commands)
    };
    uiworld.write::<RoadBuildResource>().pending_replacement = None;
    result
}

/// The confirm/cancel bar for a pending road replacement (item 1), beside the
/// bulldozer's staged-demolition bar in the tool properties.
pub(crate) fn road_replacement_controls(sim: &Simulation, uiworld: &UiWorld) {
    let Some(pending) = uiworld
        .read::<RoadBuildResource>()
        .pending_replacement
        .clone()
    else {
        return;
    };
    let count = pending.sites.len();
    let summary = format!(
        "clears {count} zoned {}",
        if count == 1 { "building" } else { "buildings" }
    );
    goryak::minrow(8.0, || {
        goryak::textc(goryak::on_secondary_container(), summary);
        if goryak::button_secondary("Confirm").show().clicked {
            if let Err(message) = confirm_pending_replacement(sim, uiworld) {
                *uiworld.write::<ErrorTooltip>() = ErrorTooltip::new(message);
            }
        }
        if goryak::button_secondary("Cancel").show().clicked {
            uiworld.write::<RoadBuildResource>().pending_replacement = None;
        }
    });
}

fn connection_readout(quote: &ActionPreview) -> String {
    let road = quote.road.as_ref().expect("connection preview has a deck");
    let topology = &road.topology;
    let cost = quote.road_cost.expect("connection preview is itemized");
    let mut lines = vec![format!(
        "{} total  ·  {} setup + {} lanes",
        quote.cost, cost.setup, cost.lanes
    )];
    let added_junctions = topology
        .junctions
        .iter()
        .filter(|joint| joint.existing.is_none())
        .count();
    let mut effects = Vec::new();
    for (count, singular, plural) in [
        (topology.splits.len(), "road split", "road splits"),
        (added_junctions, "new junction", "new junctions"),
        (topology.crosswalks.len(), "crosswalk", "crosswalks"),
        (
            topology.parking_entrances.len(),
            "parking entrance affected",
            "parking entrances affected",
        ),
    ] {
        if count > 0 {
            effects.push(format!(
                "{count} {}",
                if count == 1 { singular } else { plural }
            ));
        }
    }
    if road.crosses_water {
        effects.push("Bridge".into());
    }
    if !effects.is_empty() {
        lines.push(effects.join("  ·  "));
    }
    if !topology.removed_lots.is_empty() {
        let lots = topology.removed_lots.len();
        if topology.limited {
            lines.push(format!("{lots} lots cleared"));
        } else {
            lines.push(format!(
                "{lots} lots cleared · {} zoned",
                topology.zoned_lots.len()
            ));
        }
    }
    if !topology.building_frontages.is_empty() || !topology.building_zones.is_empty() {
        lines.push(format!(
            "Encroachment · {} occupied parcels · {} site zones",
            topology.building_frontages.len(),
            topology.building_zones.len()
        ));
    }
    for joint in &topology.junctions {
        match (joint.previous_roundabout_radius, joint.roundabout_radius) {
            (None, Some(_)) => lines.push("Roundabout forms".into()),
            (Some(_), None) => lines.push("Ordinary junction forms".into()),
            _ => {}
        }
    }
    if topology.limited {
        lines.push("Some construction effects could not be previewed".into());
    }
    lines.join("\n")
}

pub(super) const ROAD_PREVIEW_WORK: usize = 1_048_576;
const PREVIEW_INTERVAL: Duration = Duration::from_millis(32);
pub(super) const PREVIEW_REFRESH: Duration = Duration::from_millis(150);

const PRECISION_ANGLE: f32 = std::f32::consts::PI / 12.0;
const ALIGNMENT_ANGLE: f32 = std::f32::consts::PI / 36.0;
const ALIGNMENT_DISTANCE: f32 = 24.0;

pub(crate) struct PrecisionSnap {
    pub(crate) point: Vec2,
    alignment: Option<Vec2>,
}

impl PrecisionSnap {
    pub(crate) fn at(map: &Map, start: MapProject, anchor: Vec3, pointer: Vec3) -> Self {
        let delta = pointer.xy() - anchor.xy();
        let angle = delta.angle_cossin().0;
        let preferred = |a: Vec2, b: Vec2| {
            let error = |dir: Vec2| {
                let angle = dir.angle(delta);
                (angle
                    - (angle / std::f32::consts::FRAC_PI_2).round() * std::f32::consts::FRAC_PI_2)
                    .abs()
            };
            error(a).total_cmp(&error(b))
        };
        let start_axis = match start.kind {
            Intersection(id) => map.get(id).and_then(|junction| {
                junction
                    .roads
                    .iter()
                    .filter_map(|&road| map.get(road))
                    .map(|road| road.dir_from(id))
                    .min_by(|&a, &b| preferred(a, b))
            }),
            Road(id) => map
                .get(id)
                .and_then(|road| road_axis(road, start.pos.xy()).1),
            _ => None,
        };
        let quantize = |base: f32, step: f32| base + ((angle - base) / step).round() * step;
        let nearby = map
            .spatial_map()
            .query_around(pointer.xy(), ALIGNMENT_DISTANCE, ProjectFilter::ROAD)
            .filter_map(|kind| {
                let Road(id) = kind else { return None };
                let road = map.get(id)?;
                let (point, direction) = road_axis(road, pointer.xy());
                let distance = (point.xy().distance(pointer.xy()) - road.width * 0.5).max(0.0);
                let axis = direction?;
                let aligned = quantize(axis.angle_cossin().0, std::f32::consts::FRAC_PI_2);
                ((point.z - pointer.z).abs() < 4.0
                    && distance <= ALIGNMENT_DISTANCE
                    && (aligned - angle).abs() <= ALIGNMENT_ANGLE)
                    .then_some((OrderedFloat(distance), id, axis, aligned))
            })
            .min_by_key(|&(distance, id, _, _)| (distance, id));
        let (direction, alignment) = nearby.map_or_else(
            || {
                let reference = start_axis.unwrap_or(Vec2::X).angle_cossin().0;
                (quantize(reference, PRECISION_ANGLE), start_axis)
            },
            |(_, _, axis, aligned)| (aligned, Some(axis)),
        );
        let length = (delta.mag() / ZONE_CELL_SIZE).round() * ZONE_CELL_SIZE;
        let point = anchor.xy() + Radians(direction).vec2() * length;
        Self { point, alignment }
    }

    pub(crate) fn draw(&self, draw: &mut ImmediateDraw, from: Vec3, to: Vec3, width: f32) {
        let from = from.up(0.85);
        let to = to.up(0.85);
        let guide = LinearColor::new(0.87, 0.97, 1.0, 1.0);
        let segments = (from.distance(to) / 8.0).ceil().clamp(1.0, 36.0) as usize;
        if from.xy() != to.xy() {
            for i in 0..segments {
                let a = i as f32 / segments as f32;
                let b = (i as f32 + 0.55) / segments as f32;
                draw.line(from.lerp(to, a), from.lerp(to, b), 0.65)
                    .color(guide);
            }
        }
        let axis = self.alignment.unwrap_or(Vec2::X);
        for axis in [axis, axis.perpendicular()] {
            let offset = (axis * (width * 0.5 + 4.0)).z0();
            draw.line(to - offset, to + offset, 0.55).color(guide);
        }
        draw.stroke_circle(to, 2.5, 0.45).color(guide);
    }
}

fn road_axis(road: &simulation::map::Road, xy: Vec2) -> (Vec3, Option<Vec2>) {
    let points = road.points();
    let (point, segment) = points.project_segment_2d(xy);
    let direction = segment
        .checked_sub(1)
        .and_then(|start| points.segment_vec(start))
        .and_then(|segment| segment.xy().try_normalize());
    (point, direction)
}

fn precision_readout(
    map: &Map,
    anchor: Vec3,
    cursor: MapProject,
    connection: Option<&(MapProject, MapProject, Option<Vec2>, LanePattern)>,
    drawn_span: Option<RoadDrawnSpan>,
) -> String {
    let (from, to) = connection.map_or((anchor, cursor.pos), |(from, to, _, _)| {
        (
            from.road_connection_position(map).unwrap_or(from.pos),
            to.road_connection_position(map).unwrap_or(to.pos),
        )
    });
    let span = drawn_span.map_or_else(
        || from.xy().distance(to.xy()),
        |span| span.horizontal_length,
    );
    let grade = drawn_span.map_or_else(
        || {
            if span > 0.0 {
                (to.z - from.z) / span * 100.0
            } else {
                0.0
            }
        },
        |span| span.grade_percent,
    );
    let angle = (cursor.pos.xy() - anchor.xy())
        .angle_cossin()
        .0
        .to_degrees()
        .rem_euclid(360.0);
    let attachment = match cursor.kind {
        Intersection(_) => "  ·  Junction",
        Road(_) => "  ·  Road split",
        _ => "",
    };
    format!("{span:.1} m   ·   {angle:.0}°   ·   {grade:+.1}%{attachment}")
}

#[derive(Default)]
pub struct RoadBuildResource {
    pub build_state: BuildState,
    pub pattern_builder: LanePatternBuilder,
    pub local_curb_parking: bool,
    pub snapping: Snapping,
    pub height_offset: f32,
    pub height_reference: HeightReference,
    pub(crate) tram_track: Option<TramTrack>,
    pub(crate) tram_readout: Option<(bool, String)>,
    /// A road placement that must clear zoned buildings first, waiting for the
    /// "Confirm before bulldozing" bar (item 1).
    pub pending_replacement: Option<PendingRoadReplacement>,
    tram_click: TramClick<(Tool, TramTrack)>,
    tram_scope: Option<(TramRevision, Tool)>,
    tram_target: Option<((TramRevision, Tool), MapProject)>,
    retrofit_target: Option<(TramRevision, RoadID)>,
    tram_preview: TramPreview<RoadPreviewKey, ActionPreview>,
    retrofit_preview: TramPreview<RoadID, (LanePattern, RoadUpgradePreview)>,
    suppress_chaining: bool,
    preview: ConstructionPreviewCache<RoadPreviewKey>,
}

type RoadPreviewKey = (
    (ProjectKind, Vec3),
    (ProjectKind, Vec3),
    Option<Vec2>,
    LanePattern,
);

pub(super) struct ConstructionPreviewCache<K> {
    cached: Option<CachedPreview<K>>,
}

struct CachedPreview<K> {
    revision: (u64, u64, u64, u64, usize),
    key: K,
    at: Instant,
    result: Result<ActionPreview, Rejection>,
    work_limit: usize,
    needs_more_work: bool,
    last_valid: Option<Result<ActionPreview, Rejection>>,
}

impl<K> Default for ConstructionPreviewCache<K> {
    fn default() -> Self {
        Self { cached: None }
    }
}

impl<K: PartialEq> ConstructionPreviewCache<K> {
    pub(super) fn clear(&mut self) {
        self.cached = None;
    }

    pub(super) fn get(
        &mut self,
        sim: &Simulation,
        key: K,
        command: &WorldCommand,
        selecting: bool,
    ) -> (&Result<ActionPreview, Rejection>, bool) {
        let revision = sim.map().road_preview_revision();
        let current = self
            .cached
            .as_ref()
            .filter(|cached| cached.revision == revision && cached.key == key);
        let pending = current.is_none();
        let footpath = matches!(command, WorldCommand::MapMakeWalkingPath { .. });
        let refresh = selecting
            || self.cached.as_ref().is_none_or(|cached| {
                let age = cached.at.elapsed();
                cached.revision.0 != revision.0
                    || age
                        >= if pending || cached.needs_more_work {
                            PREVIEW_INTERVAL
                        } else {
                            PREVIEW_REFRESH
                        }
            });
        if refresh {
            // A footpath can rebuild several junctions. Start with the interactive allowance
            // and let measurements for this exact placement request more on subsequent frames.
            let work_limit = if footpath && selecting {
                MAX_WATER_BATCH_WORK
            } else if footpath {
                current.map_or(ROAD_PREVIEW_WORK, |cached| {
                    if cached.needs_more_work {
                        (cached.work_limit * 2).min(MAX_WATER_BATCH_WORK)
                    } else {
                        cached.work_limit
                    }
                })
            } else {
                ROAD_PREVIEW_WORK
            };
            let result = if selecting {
                command.preview(sim)
            } else {
                command.preview_with_work_limit(sim, work_limit)
            };
            let needs_more_work = footpath
                && work_limit < MAX_WATER_BATCH_WORK
                && matches!(
                    result,
                    Err(Rejection::WaterWorkLimit | Rejection::RoadWorkLimit)
                );
            let last_valid = if needs_more_work {
                self.cached
                    .take()
                    .filter(|cached| cached.revision == revision)
                    .and_then(|cached| {
                        if cached.result.is_ok() {
                            Some(cached.result)
                        } else {
                            cached.last_valid
                        }
                    })
            } else {
                None
            };
            self.cached = Some(CachedPreview {
                revision,
                key,
                at: Instant::now(),
                result,
                work_limit,
                needs_more_work,
                last_valid,
            });
        }
        let cached = self.cached.as_ref().expect("preview was requested");
        (
            cached.last_valid.as_ref().unwrap_or(&cached.result),
            cached.needs_more_work || (pending && !refresh),
        )
    }
}

pub(super) fn placement_refusal(
    kind: &'static str,
    reason: Rejection,
    selecting: bool,
) -> std::borrow::Cow<'static, str> {
    if !selecting && matches!(reason, Rejection::WaterWorkLimit | Rejection::RoadWorkLimit) {
        "Preview limit reached. Click to check placement.".into()
    } else {
        crate::gui::notifications::command_message(kind, reason)
    }
}

impl RoadBuildResource {
    fn lane_pattern(&self, tool: Tool) -> LanePattern {
        let builder = self.pattern_builder;
        if tool == Tool::LocalOneWay {
            SmallRoadPreset::LocalOneWay {
                curb_parking: self.local_curb_parking,
            }
            .lane_pattern()
        } else if builder.n_lanes == 0 && !builder.rail {
            SmallRoadPreset::PedestrianStreet.lane_pattern()
        } else {
            builder.build()
        }
    }

    fn preview_retrofit(
        &mut self,
        sim: &Simulation,
        map: &Map,
        input: &InputMap,
        draw: &mut ImmediateDraw,
        worker: Option<&TramPreviewWorker>,
        revision: TramRevision,
        released: bool,
    ) -> Option<WorldCommand> {
        use simulation::economy::progression::{can_build, BuildCapability};

        let hovered = input.visible_deck(map).and_then(|hit| match hit.kind {
            Road(id) => Some(id),
            _ => None,
        });
        let (target, selecting) =
            released_target(&mut self.retrofit_target, revision, hovered, released);
        let id = target?;
        let road = map.get(id)?;
        let preview = self
            .retrofit_preview
            .get(worker, revision, id, selecting, move |sim| {
                let map = sim.map();
                let road = map.get(id).ok_or(Rejection::MissingReference)?;
                can_build(sim, BuildCapability::BusService).map_err(|lock| Rejection::Locked {
                    milestone: lock.milestone,
                })?;
                let mut pattern = road.pattern(map.lanes());
                if pattern.has_tram() {
                    return Err(Rejection::InvalidRoadPattern);
                }
                for side in [&mut pattern.lanes_forward, &mut pattern.lanes_backward] {
                    side.retain(|&(kind, _)| kind != LaneKind::Parking);
                    let Some((LaneKind::Walking, _)) = side.last() else {
                        return Err(Rejection::InvalidRoadPattern);
                    };
                    if side.len() < 2 {
                        return Err(Rejection::InvalidRoadPattern);
                    }
                    side.insert(
                        side.len() - 1,
                        (LaneKind::Tram, LanePatternBuilder::new().speed_limit),
                    );
                }
                let change = RoadUpgrade::TramEdit(pattern.clone());
                let mut budget = PrepareBudget::for_preview(simulation::map::MAX_WATER_BATCH_WORK);
                let stamp = road_edit_stamp(sim, id, &mut budget)?;
                let quote = preview_road_upgrade(sim, id, stamp, &change, &mut budget)?;
                Ok((pattern, quote))
            });
        if preview.is_some() {
            self.retrofit_target = None;
        }
        match preview {
            Some(Ok((pattern, quote))) => {
                if quote.cost > prototypes::Money::ZERO
                    && sim.read::<simulation::economy::Government>().money < quote.cost
                {
                    self.tram_readout =
                        Some((true, "Not enough money for this track conversion".into()));
                    return None;
                }
                crate::gui::road_options::draw_lane_stripes(draw, pattern, &quote.deck);
                if let Some(topology) = &quote.projected_topology {
                    for outline in &topology.junctions {
                        draw.polyline(
                            outline.iter().map(|p| p.up(0.65)).collect::<Vec<_>>(),
                            1.0,
                            true,
                        )
                        .color(simulation::colors().gui_primary);
                    }
                }
                self.tram_readout = Some((false, format!("{} · Track conversion", quote.cost)));
                if selecting {
                    return Some(WorldCommand::MapUpgradeRoad {
                        road: id,
                        expected: quote.stamp,
                        change: RoadUpgrade::TramEdit(pattern.clone()),
                        quote: quote.quote,
                    });
                }
            }
            Some(Err(reason)) => {
                draw.polyline(
                    road.interfaced_points()
                        .iter()
                        .map(|p| p.up(0.4))
                        .collect::<Vec<_>>(),
                    1.5,
                    false,
                )
                .color(simulation::colors().gui_danger);
                self.tram_readout = Some((
                    true,
                    if *reason == Rejection::InvalidRoadPattern {
                        "Choose a two-way street with sidewalks, up to two driving lanes in each direction, and room for tracks.".into()
                    } else {
                        crate::gui::notifications::command_message("MapUpgradeRoad", *reason)
                            .into_owned()
                    },
                ));
            }
            None => self.tram_readout = Some((false, "Checking track conversion…".into())),
        }
        None
    }

    pub(crate) fn set_tram_track(&mut self, track: Option<TramTrack>) {
        if self.tram_track != track {
            self.cancel_placement();
            self.suppress_chaining = true;
            self.tram_click = TramClick::default();
            self.tram_readout = None;
            self.tram_track = track;
        }
    }

    fn preview(
        &mut self,
        sim: &Simulation,
        command: &WorldCommand,
        selecting: bool,
    ) -> (Option<&Result<ActionPreview, Rejection>>, bool) {
        let WorldCommand::MapMakeConnection {
            from,
            to,
            inter,
            pat,
        } = command
        else {
            unreachable!("road tool previews a connection");
        };
        let key = (
            (from.kind, from.pos),
            (to.kind, to.pos),
            *inter,
            pat.clone(),
        );
        let (result, pending) = self.preview.get(sim, key, command, selecting);
        (Some(result), pending)
    }

    fn clear_tram_preview(&mut self) {
        self.tram_click = TramClick::default();
        self.tram_target = None;
        self.retrofit_target = None;
        self.tram_preview = Default::default();
        self.retrofit_preview = Default::default();
    }

    fn grid_mouse_height(&self, map: &Map, unprojected: Vec3, grid_size: f32) -> Vec3 {
        let snapped = unprojected.xy().snap(grid_size, grid_size);
        let env = map.environment();
        let height = env
            .water_surface_elevation(snapped)
            .or_else(|| env.height(snapped))
            .unwrap_or(unprojected.z);
        self.mouse_height(map, snapped.z(height))
    }

    fn mouse_height(&self, map: &Map, h: Vec3) -> Vec3 {
        match (self.height_reference, self.build_state) {
            (
                HeightReference::Start,
                Start(start) | StartCurved(start) | CurvedConnection(start, _) | Curved(_, start),
            ) => {
                let start_height = start
                    .road_connection_position(map)
                    .map_or(start.pos.z, |p| p.z);
                h.xy().z(start_height + self.height_offset)
            }
            (HeightReference::Ground | HeightReference::Start, _) => h.up(self.height_offset),
            (HeightReference::MaxIncline | HeightReference::MaxDecline, _) => h, // work in progress
        }
    }

    pub(crate) fn cancel_placement(&mut self) -> bool {
        self.clear_tram_preview();
        let had_pending = self.pending_replacement.take().is_some();
        if matches!(self.build_state, Hover) {
            return had_pending;
        }
        self.build_state = Hover;
        self.preview.clear();
        // A delayed command acknowledgement can arrive after Close.
        self.suppress_chaining = true;
        true
    }
}

#[derive(Default, Clone, Copy)]
pub enum Snapping {
    None,
    SnapToGrid,
    #[default]
    SnapToAngle,
}

#[derive(Default, Clone, Copy)]
pub enum HeightReference {
    #[default]
    Ground,
    Start,
    MaxIncline,
    MaxDecline,
}

fn project_ground_attachment(map: &Map, pos: Vec3, tolerance: f32) -> MapProject {
    let env = map.environment();
    if env.is_water(pos.xy()) {
        return MapProject::ground(pos);
    }
    let on_ground = |point: Vec3| {
        !env.is_water(point.xy())
            && env
                .height(point.xy())
                .is_some_and(|z| (z - point.z).abs() <= 1.0)
    };
    let mut road_hit = None;
    for kind in map.spatial_map().query_around(
        pos.xy(),
        tolerance,
        ProjectFilter::ROAD | ProjectFilter::INTER,
    ) {
        match kind {
            Intersection(id) => {
                let intersection = &map.intersections()[id];
                if on_ground(intersection.pos) {
                    return MapProject {
                        pos: intersection.pos,
                        kind,
                    };
                }
            }
            Road(id) if road_hit.is_none() => {
                let road = &map.roads()[id];
                if !road.elevated_span() {
                    let point = road.points().project(pos);
                    if on_ground(point - Vec3::z(ROAD_Z_OFFSET)) {
                        road_hit = Some(MapProject { pos: point, kind });
                    }
                }
            }
            _ => {}
        }
    }
    road_hit.unwrap_or_else(|| MapProject::ground(pos))
}

fn check_angle(map: &Map, from: MapProject, to: Vec2, is_rail: bool) -> bool {
    let max_turn_angle = if is_rail {
        0.0
    } else {
        25.0 * std::f32::consts::PI / 180.0
    };

    match from.kind {
        Intersection(i) => {
            let Some(inter) = map.intersections().get(i) else {
                return false;
            };
            let dir = (to - inter.pos.xy()).normalize();

            inter
                .roads
                .iter()
                .map(|road_id| map.roads()[*road_id].dir_from(i))
                .all(|v| v.angle(dir).abs() >= max_turn_angle)
        }
        Road(r) => {
            let Some(r) = map.roads().get(r) else {
                return false;
            };
            let (proj, _, rdir1) = r.points().project_segment_dir(from.pos);
            let rdir2 = -rdir1;
            let dir = (to - proj.xy()).normalize();

            rdir1.xy().angle(dir).abs() >= max_turn_angle
                && rdir2.xy().angle(dir).abs() >= max_turn_angle
        }
        _ => true,
    }
}

fn compatible(map: &Map, x: MapProject, y: MapProject) -> bool {
    if x.pos.distance(y.pos) < 10.0 {
        return false;
    }
    match (x.kind, y.kind) {
        (Ground, Ground)
        | (Ground, Road(_))
        | (Ground, Intersection(_))
        | (Road(_), Ground)
        | (Intersection(_), Ground) => true,
        (Road(id), Road(id2)) => id != id2,
        (Intersection(id), Intersection(id2)) => id != id2,
        (Intersection(id_inter), Road(id_road)) | (Road(id_road), Intersection(id_inter)) => {
            map.get(id_road).is_some_and(|r| r.src != id_inter && r.dst != id_inter)
        }
        _ => false,
    }
}

impl RoadBuildResource {
    pub fn update_drawing(
        &self,
        map: &Map,
        immdraw: &mut ImmediateDraw,
        proj: MapProject,
        patwidth: f32,
        is_valid: bool,
        points: Option<PolyLine3>,
        interpolation_points: Vec<Vec3>,
        pattern: Option<&LanePattern>,
    ) {
        let mut proj_pos = proj.pos;
        proj_pos.z += 0.4;
        let col = if is_valid {
            simulation::colors().gui_primary
        } else {
            simulation::colors().gui_danger
        };

        interpolation_points.iter().for_each(|p| {
            immdraw.circle(*p, 2.0);
        });

        let p = match self.build_state {
            Hover => {
                immdraw.circle(proj_pos, patwidth * 0.5).color(col);
                return;
            }
            StartCurved(x) if proj.kind.is_ground() => {
                let dir = unwrap_or!((proj_pos - x.pos).try_normalize(), {
                    immdraw.circle(proj_pos, patwidth * 0.5).color(col);
                    return;
                });
                let mut poly = Vec::with_capacity(33);
                for i in 0..=32 {
                    let ang = std::f32::consts::PI * i as f32 * (2.0 / 32.0);
                    let mut v = Vec3::from_angle(ang, dir.z);
                    let center = if v.dot(dir) < 0.0 {
                        x.pos.up(0.4)
                    } else {
                        proj_pos
                    };

                    v = v * patwidth * 0.5;
                    v.z = 0.0;
                    v += center;

                    poly.push(v);
                }
                immdraw.polyline(poly, 3.0, true).color(col);

                return;
            }
            _ => unwrap_ret!(points),
        };

        for PylonPosition {
            terrain_height,
            pos,
            ..
        } in simulation::map::Road::pylons_positions(&p, map.environment())
        {
            immdraw
                .circle(pos.xy().z(terrain_height + 0.1), patwidth * 0.5)
                .color(col);
        }

        immdraw.circle(p.first().up(0.1), patwidth * 0.5).color(col);
        immdraw.circle(p.last().up(0.1), patwidth * 0.5).color(col);
        // The lanes it will have: sidewalks and parking bays show on the side they are on, over a
        // fainter outline of the road.
        let stripes = pattern.filter(|_| is_valid);
        let stripe_deck = stripes.map(|_| p.clone());
        immdraw
            .polyline(
                p.into_vec()
                    .into_iter()
                    .map(|v| v.up(0.1))
                    .collect::<Vec<_>>(),
                patwidth,
                false,
            )
            .color(if stripes.is_some() { col.a(0.3) } else { col });
        if let Some((pattern, deck)) = stripes.zip(stripe_deck) {
            crate::gui::road_options::draw_lane_stripes(immdraw, pattern, &deck);
        }
    }

    #[cfg(test)]
    pub fn possible_interpolations(&self, map: &Map, mousepos: Vec3) -> Option<Vec<Vec3>> {
        self.possible_interpolations_for(map, mousepos, self.pattern_builder.rail)
    }

    fn possible_interpolations_for(
        &self,
        map: &Map,
        mousepos: Vec3,
        is_rail: bool,
    ) -> Option<Vec<Vec3>> {
        let (start, end) = match self.build_state {
            Hover | Curved(_, _) => {
                return None;
            }
            CurvedConnection(src, dst) => (src, dst),
            Start(sel_proj) | StartCurved(sel_proj) => (sel_proj, MapProject::ground(mousepos)),
        };

        match (start.kind, end.kind) {
            (Intersection(id0), Intersection(id1)) => {
                let inter0 = map.intersections().get(id0)?;
                let inter1 = map.intersections().get(id1)?;

                Some(
                    inter0
                        .roads
                        .iter()
                        .cartesian_product(inter1.roads.iter())
                        .filter_map(|(&r0, &r1)| {
                            let road0 = map.roads().get(r0)?;
                            let road1 = map.roads().get(r1)?;

                            let ray0 = Ray::new(inter0.pos.xy(), -road0.dir_from(id0));
                            let ray1 = Ray::new(inter1.pos.xy(), -road1.dir_from(id1));

                            let p = ray0.intersection_point(&ray1)?;
                            let h = map.environment().height(p)?;
                            Some(p.z(h))
                        })
                        .collect(),
                )
            }

            (Intersection(id), Ground) | (Ground, Intersection(id)) => {
                let inter = map.intersections().get(id)?;

                Some(
                    inter
                        .roads
                        .iter()
                        .filter_map(|&road_id| {
                            let road = map.roads().get(road_id)?;

                            let p = Line::new_dir(inter.pos.xy(), road.dir_from(id))
                                .project(mousepos.xy());

                            let h = map.environment().height(p)?;

                            Some(p.z(h))
                        })
                        .collect::<Vec<_>>(),
                )
            }

            (Intersection(inter_id), Road(road_id)) | (Road(road_id), Intersection(inter_id))
                if is_rail =>
            {
                let inter = map.intersections().get(inter_id)?;
                let road = map.roads().get(road_id)?;

                let pos = if start.kind == Road(road_id) {
                    start.pos
                } else {
                    end.pos
                };
                let (pos, _, dir) = road.points().project_segment_dir(pos);

                Some(
                    inter
                        .roads
                        .iter()
                        .map(|&road_id| &map.roads()[road_id])
                        .filter_map(|road| {
                            let line0 = Line::new_dir(inter.pos.xy(), -road.dir_from(inter_id));
                            let line1 = Line::new_dir(pos.xy(), dir.xy());

                            let p = line0.intersection_point(&line1)?;
                            let h = map.environment().height(p)?;

                            Some(p.z(h))
                        })
                        .collect(),
                )
            }

            (Road(id), Ground) | (Ground, Road(id)) if is_rail => {
                let road = map.roads().get(id)?;

                let pos = if start.kind == Road(id) {
                    start.pos
                } else {
                    end.pos
                };
                let (pos, _, dir) = road.points().project_segment_dir(pos);

                let line = Line::new_dir(pos.xy(), dir.xy());
                let p = line.project(mousepos.xy());

                let h = map.environment().height(p)?;
                Some(vec![p.z(h)])
            }
            (Road(id0), Road(id1)) if is_rail => {
                let road0 = map.roads().get(id0)?;
                let road1 = map.roads().get(id1)?;

                let (pos0, _, dir0) = road0.points().project_segment_dir(start.pos);
                let (pos1, _, dir1) = road1.points().project_segment_dir(end.pos);

                let line0 = Line::new_dir(pos0.xy(), dir0.xy());
                let line1 = Line::new_dir(pos1.xy(), dir1.xy());

                let p = line0.intersection_point(&line1)?;
                let h = map.environment().height(p)?;

                Some(vec![p.z(h)])
            }

            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use geom::{vec2, vec3};
    use simulation::map::Environment;

    /// Item 1 fixture: a flat city with one road and a developed growable house on its
    /// first lot; the crossing connection runs through that lot's centre line.
    fn replacement_fixture() -> (Simulation, BuildingID, WorldCommand) {
        let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
        let ground = |x| MapProject {
            pos: vec3(x, 100.0, 0.0),
            kind: ProjectKind::Ground,
        };
        let mut batch = WorldCommands::from(vec![WorldCommand::MapMakeConnection {
            from: ground(100.0),
            to: ground(340.0),
            inter: None,
            pat: LanePatternBuilder::default().build(),
        }]);
        batch.track_construction(&sim);
        sim.apply_commands(batch.iter());
        let lot = sim.map().lots().keys().next().unwrap();
        let shape = sim
            .map()
            .lots()
            .values()
            .find(|candidate| candidate.id == lot)
            .unwrap()
            .shape;
        let house = place_developed_house(&mut sim, lot);
        let min_y = shape.corners.iter().map(|c| c.y).fold(f32::INFINITY, f32::min);
        let across = WorldCommand::MapMakeConnection {
            from: MapProject {
                pos: vec3(shape.center().x, min_y - 2.0, 0.0),
                kind: ProjectKind::Ground,
            },
            // Stops 19 m short of the road centre line: outside junctions, decks keep
            // their half-widths apart.
            to: MapProject {
                pos: vec3(shape.center().x, 100.0 - 19.0, 0.0),
                kind: ProjectKind::Ground,
            },
            inter: None,
            pat: LanePatternBuilder::default().build(),
        };
        (sim, house, across)
    }

    /// A developed growable house: `place_growable` leaves the development profile to
    /// city growth, so the test splices a minimal profile into the encoded map — the
    /// same trick the overlay tests use (production placement does not commission sites).
    fn place_developed_house(sim: &mut Simulation, lot: simulation::map::LotID) -> BuildingID {
        use common::saveload::{Bincode, Encoder};
        use simulation::map::{Density, GrowableDevelopment, GrowableSiteState, ZoneCell, ZoneKind};
        let house = sim
            .write::<Map>()
            .place_growable(lot, BuildingKind::House)
            .expect("the zoned lot grows a house");
        let (record, height) = {
            let map = sim.map();
            let building = map.get(house).unwrap();
            (Bincode::encode(building).unwrap(), building.height)
        };
        let mut encoded = Bincode::encode(&*sim.map()).unwrap();
        let start = encoded
            .windows(record.len())
            .position(|bytes| bytes == record.as_slice())
            .unwrap();
        let option = start + record.len() - 1;
        assert_eq!(encoded[option], 0, "the house carries no development yet");
        let profile = GrowableDevelopment {
            zone: ZoneCell {
                kind: ZoneKind::Residential,
                density: Density::Low,
            },
            level: 1,
            floors: 1,
            roof_z: height + 4.0,
            approved_value_band: 0,
            home: None,
            planned_jobs: 0,
            site: GrowableSiteState::Active,
            business: None,
            frozen_shell: None,
        };
        encoded.splice(option..=option, Bincode::encode(&Some(profile)).unwrap());
        *sim.write::<Map>() = Bincode::decode(&encoded).unwrap();
        house
    }

    #[test]
    fn roadtools_replace_does_not_demolish_if_the_road_is_unaffordable() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let (mut sim, house, across) = replacement_fixture();
        let WorldCommand::MapMakeConnection { from, to, .. } = across else { unreachable!() };
        let uiw = ui(Tool::RoadbuildStraight);
        click_through(&sim, &uiw, &[from.pos.xy(), to.pos.xy()]);
        confirm_pending_replacement(&sim, &uiw).unwrap();
        let money = demolition_quote(&sim, house).unwrap().quote.price;
        sim.write::<simulation::economy::Government>().money = money;
        let mut batch = std::mem::take(&mut *uiw.commands());
        batch.track_construction(&sim);
        sim.apply_commands(batch.iter());
        assert_eq!(sim.map().get(house).unwrap().kind, BuildingKind::House);
        assert_eq!(sim.read::<simulation::economy::Government>().money, money);
        assert_eq!(sim.map().roads().len(), 1);
    }

    /// Item 1: a zoned growable building in a new road's path is cleared by the road
    /// batch and restored by a single undo.
    #[test]
    fn roadtools_replace_clears_zoned_buildings_in_one_undoable_step() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let (mut sim, house, across) = replacement_fixture();
        assert!(sim.map().get(house).unwrap().development().is_some());

        // The new connection crosses the house's lot: the preview must offer replacement.
        let preview = across.preview(&sim).expect("preview prepares");
        let topology = &preview.road.expect("road preview").topology;
        let clearance = RoadClearance::classify(&sim, topology);
        assert!(
            clearance.demolish.contains(&house),
            "the zoned house is replaceable: {clearance:?}"
        );
        assert!(clearance.blocked.is_empty());

        // Committing the batch clears the house and lays the road as one undoable step.
        let quote = simulation::souls::demolition::demolition_quote(&sim, house)
            .unwrap()
            .quote;
        let mut batch = WorldCommands::from(vec![
            WorldCommand::MapStartDemolition { site: house, quote },
            across,
        ]);
        batch.track_construction(&sim);
        sim.apply_commands(batch.iter());
        // Demolition closes the house immediately; its slot turns into the worksite.
        assert!(
            sim
                .map()
                .get(house)
                .is_none_or(|building| building.kind == BuildingKind::SiteRemnant),
            "the zoned house is cleared for the road"
        );
        let roads_before = sim.map().roads().len();

        sim.apply_commands([&WorldCommand::UndoConstruction]);
        assert!(
            sim.map().get(house).is_some(),
            "one undo restores the cleared house"
        );
        assert_eq!(
            sim.map().roads().len(),
            roads_before - 1,
            "and the road laid over it"
        );
    }

    /// Item 1: a special (service) building keeps blocking the deck with the existing
    /// command message; it is never auto-demolished.
    #[test]
    fn roadtools_replace_blocks_special_buildings_with_a_message() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
        let ground = |x| MapProject {
            pos: vec3(x, 100.0, 0.0),
            kind: ProjectKind::Ground,
        };
        let mut batch = WorldCommands::from(vec![WorldCommand::MapMakeConnection {
            from: ground(100.0),
            to: ground(340.0),
            inter: None,
            pat: LanePatternBuilder::default().build(),
        }]);
        batch.track_construction(&sim);
        sim.apply_commands(batch.iter());
        let road = sim.map().roads().keys().next().unwrap();
        sim.write::<simulation::economy::progression::ProgressionState>().mode =
            simulation::economy::progression::ProgressionMode::FreeBuild;
        let park_proto = prototypes::GoodsCompanyID::new("park");
        sim.apply_commands([&WorldCommand::MapBuildSpecialBuilding {
            pos: geom::OBB::new(geom::vec2(220.0, 130.0), Vec2::Y, 15.0, 15.0),
            kind: BuildingKind::GoodsCompany(park_proto),
            gen: park_proto.prototype().bgen,
            zone: None,
            connected_road: Some(road),
        }]);
        let map = sim.map();
        let park = map
            .buildings()
            .keys()
            .find(|id| {
                matches!(
                    map.get(*id).unwrap().kind,
                    BuildingKind::GoodsCompany(_)
                )
            })
            .expect("the service building is on the map");
        assert!(
            map.get(park).unwrap().development().is_none(),
            "a service building is not a zoned growable"
        );

        // The crossing passes through the service building, north of the deck.
        let across = WorldCommand::MapMakeConnection {
            from: MapProject {
                pos: vec3(220.0, 120.0, 0.0),
                kind: ProjectKind::Ground,
            },
            to: MapProject {
                pos: vec3(220.0, 140.0, 0.0),
                kind: ProjectKind::Ground,
            },
            inter: None,
            pat: LanePatternBuilder::default().build(),
        };
        let preview = across.preview(&sim).expect("preview prepares");
        let clearance =
            RoadClearance::classify(&sim, &preview.road.expect("road preview").topology);
        assert!(
            clearance.blocked.contains(&park),
            "the service building keeps blocking: {clearance:?}"
        );
        assert!(clearance.demolish.is_empty());

        // The tool refuses the placement client-side with the existing message.
        let ui = ui(Tool::RoadbuildStraight);
        click_through(
            &sim,
            &ui,
            &[vec2(220.0, 120.0), vec2(220.0, 140.0)],
        );
        assert!(
            ui.commands().as_ref().is_empty(),
            "the special building blocks the deck"
        );
        assert_eq!(
            ui.read::<ErrorTooltip>().msg.as_deref(),
            Some("Another building already occupies this site.")
        );
    }

    /// Item 1: with "Confirm before bulldozing" the demolish+build batch waits for the
    /// confirmation bar; confirming stages it as one batch, cancel drops it, and with
    /// confirmation disabled the same batch is staged at once.
    #[test]
    fn roadtools_replace_waits_for_the_confirm_bar_then_stages_one_batch() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let (sim, house, across) = replacement_fixture();
        let WorldCommand::MapMakeConnection { from, to, .. } = across else {
            unreachable!()
        };
        let points = [vec2(from.pos.x, from.pos.y), vec2(to.pos.x, to.pos.y)];

        let ui_a = ui(Tool::RoadbuildStraight);
        assert!(ui_a
            .read::<crate::gui::windows::settings::Settings>()
            .confirm_before_bulldozing);
        click_through(&sim, &ui_a, &points);
        assert!(
            ui_a.commands().as_ref().is_empty(),
            "the batch waits for the confirm bar"
        );
        let pending = ui_a
            .read::<RoadBuildResource>()
            .pending_replacement
            .clone()
            .expect("the plan waits in the confirm bar");
        assert!(pending.sites.contains(&house));
        assert!(matches!(
            pending.connection,
            WorldCommand::MapMakeConnection { .. }
        ));

        confirm_pending_replacement(&sim, &ui_a).expect("the quotes hold");
        assert!(ui_a.read::<RoadBuildResource>().pending_replacement.is_none());
        let staged = ui_a.commands();
        let [WorldCommand::MapStartDemolition { site, .. }, WorldCommand::MapMakeConnection { .. }] =
            staged.as_ref()
        else {
            panic!("confirm stages demolish + road as one batch")
        };
        assert_eq!(*site, house);

        // Cancel drops the plan without staging anything.
        let ui_cancel = ui(Tool::RoadbuildStraight);
        click_through(&sim, &ui_cancel, &points);
        assert!(ui_cancel
            .read::<RoadBuildResource>()
            .pending_replacement
            .is_some());
        ui_cancel.write::<RoadBuildResource>().cancel_placement();
        assert!(ui_cancel.read::<RoadBuildResource>().pending_replacement.is_none());
        assert!(ui_cancel.commands().as_ref().is_empty());

        // With confirmation disabled the same batch is staged at once.
        let ui_direct = ui(Tool::RoadbuildStraight);
        ui_direct
            .write::<crate::gui::windows::settings::Settings>()
            .confirm_before_bulldozing = false;
        click_through(&sim, &ui_direct, &points);
        let staged = ui_direct.commands();
        let [WorldCommand::MapStartDemolition { site, .. }, WorldCommand::MapMakeConnection { .. }] =
            staged.as_ref()
        else {
            panic!("disabled confirmation stages demolish + road at once")
        };
        assert_eq!(*site, house);
        assert!(ui_direct
            .read::<RoadBuildResource>()
            .pending_replacement
            .is_none());
    }

    #[test]
    fn roadtools_p11_uses_the_wide_preset_in_straight_and_curved_placement() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let wide = SmallRoadPreset::PedestrianStreet.lane_pattern();
        let start = MapProject::ground(vec3(100.0, 100.0, 0.0));
        let endpoint = vec3(200.0, 150.0, 0.0);
        let control = vec2(150.0, 100.0);
        for (tool, build_state, expected_control) in [
            (Tool::RoadbuildStraight, Start(start), None),
            (Tool::RoadbuildCurved, Curved(control, start), Some(control)),
        ] {
            let mut sim = Simulation::new_authored_flat(1, 6042).unwrap();
            let ui = ui(tool);
            {
                let mut state = ui.write::<RoadBuildResource>();
                state.pattern_builder = LanePatternBuilder::new().n_lanes(0);
                state.build_state = build_state;
            }
            {
                let mut input = ui.write::<InputMap>();
                input.unprojected = Some(endpoint);
                input.act.insert(InputAction::NoSnapping);
                input.just_act.insert(InputAction::Select);
            }
            roadbuild(&sim, &ui);

            let commands = ui.commands();
            let [command @ WorldCommand::MapMakeConnection { inter, pat, .. }] = commands.as_ref()
            else {
                panic!("expected one pedestrian street placement");
            };
            assert_eq!((*inter, pat), (expected_control, &wide));
            let preview = command.preview(&sim).unwrap().road.unwrap();
            sim.apply_commands([command]);
            let map = sim.map();
            let road = map.roads().values().next().unwrap();
            assert_eq!(road.pattern(map.lanes()), wide);
            assert_eq!(preview.deck.as_slice(), road.points().as_slice());
        }
    }

    #[test]
    fn roadtools_preview_keeps_the_curved_quote_between_refreshes() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let sim = Simulation::new_authored_flat(1, 0).unwrap();
        let mut state = RoadBuildResource::default();
        let command = |y| WorldCommand::MapMakeConnection {
            from: MapProject::ground(vec3(70.0, 100.0, 0.0)),
            to: MapProject::ground(vec3(190.0, 170.0, 0.0)),
            inter: Some(vec2(145.0, y)),
            pat: LanePatternBuilder::new().build(),
        };
        let (first, updating) = state.preview(&sim, &command(100.0), false);
        assert!(!updating);
        let first = first
            .unwrap()
            .as_ref()
            .unwrap()
            .road
            .as_ref()
            .unwrap()
            .deck
            .clone();
        state.preview.cached.as_mut().unwrap().at = Instant::now();
        let (pending, updating) = state.preview(&sim, &command(145.0), false);
        assert!(updating);
        assert_eq!(
            pending
                .unwrap()
                .as_ref()
                .unwrap()
                .road
                .as_ref()
                .unwrap()
                .deck
                .as_slice(),
            first.as_slice()
        );
        let (selected, updating) = state.preview(&sim, &command(145.0), true);
        assert!(!updating);
        assert_ne!(
            selected
                .unwrap()
                .as_ref()
                .unwrap()
                .road
                .as_ref()
                .unwrap()
                .deck
                .as_slice(),
            first.as_slice()
        );
    }

    #[test]
    fn roadtools_preview_shift_measures_the_extension_only() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let sim = Simulation::new_authored_flat(2, 0).unwrap();
        let pat = LanePatternBuilder::new().build();
        let start = MapProject::ground(vec3(260.0, 120.0, 0.0));
        let end = MapProject::ground(vec3(360.0, 120.0, 0.0));
        let (junction, _) = sim
            .write::<Map>()
            .make_connection(
                MapProject::ground(vec3(60.0, 120.0, 0.0)),
                start,
                None,
                &pat,
            )
            .unwrap();
        let start = MapProject {
            kind: Intersection(junction),
            ..start
        };
        let args = (start, end, None, pat.clone());
        let command = WorldCommand::MapMakeConnection {
            from: start,
            to: end,
            inter: None,
            pat,
        };
        let quote = command.preview(&sim).unwrap().road.unwrap();
        assert!(
            quote.deck.length() > 200.0,
            "the rendered deck includes the old street"
        );
        let text = precision_readout(&sim.map(), start.pos, end, Some(&args), quote.drawn_span);
        assert!(text.starts_with("100.0 m"), "{text}");
    }

    #[test]
    fn roadtools_preview_stationary_footpath_reuses_its_quote() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let sim = Simulation::new_authored_flat(1, 0).unwrap();
        let map = sim.map();
        let from = map.pick_path_ground(7000, 10000).unwrap();
        let to = map.pick_path_ground(19000, 17000).unwrap();
        drop(map);
        let mut cache = ConstructionPreviewCache::default();
        let key = (from, to, None::<[i32; 2]>);
        let command = WorldCommand::MapMakeWalkingPath {
            from,
            to,
            control: None,
        };
        assert!(cache.get(&sim, key, &command, false).0.is_ok());
        let shown_at = Instant::now() - PREVIEW_INTERVAL;
        cache.cached.as_mut().unwrap().at = shown_at;
        let (quote, pending) = cache.get(&sim, key, &command, false);
        assert!(quote.is_ok() && !pending);
        assert_eq!(cache.cached.as_ref().unwrap().at, shown_at);
    }

    #[test]
    fn roadtools_preview_resolves_a_wide_crossing_on_hover() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let mut sim = Simulation::new_authored_flat(3, 0).unwrap();
        for y in [450.0, 575.0, 700.0] {
            sim.apply_commands([&WorldCommand::MapMakeConnection {
                from: MapProject::ground(vec3(200.0, y, 0.0)),
                to: MapProject::ground(vec3(1140.0, y, 0.0)),
                inter: None,
                pat: LanePatternBuilder::new().n_lanes(8).build(),
            }]);
        }
        let map = sim.map();
        assert_eq!(map.roads().len(), 3);
        let from = map.pick_path_ground(50_000, 38_000).unwrap();
        let to = map.pick_path_ground(50_000, 78_000).unwrap();
        drop(map);
        let key = (from, to, None::<[i32; 2]>);
        let command = WorldCommand::MapMakeWalkingPath {
            from,
            to,
            control: None,
        };
        assert_eq!(
            command.preview_with_work_limit(&sim, ROAD_PREVIEW_WORK).err(),
            Some(Rejection::WaterWorkLimit),
        );

        let mut cache = ConstructionPreviewCache::default();
        assert!(cache.get(&sim, key, &command, false).1);
        for _ in 0..2 {
            cache.cached.as_mut().unwrap().at = Instant::now() - PREVIEW_INTERVAL;
            cache.get(&sim, key, &command, false);
        }
        let (quote, pending) = cache.get(&sim, key, &command, false);
        assert!(!pending);
        let road = quote.as_ref().unwrap().road.as_ref().unwrap();
        assert_eq!(road.topology.splits.len(), 3);
    }

    #[test]
    fn roadtools_preview_explains_the_attachment_angle() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let sim = Simulation::new_authored_flat(1, 0).unwrap();
        let start = MapProject::ground(vec3(70.0, 180.0, 0.0));
        let (_, road) = sim
            .write::<Map>()
            .make_connection(
                start,
                MapProject::ground(vec3(230.0, 180.0, 0.0)),
                None,
                &LanePatternBuilder::new().build(),
            )
            .unwrap();
        let joint = sim.map().get(road).unwrap().src;
        let ui = ui(Tool::RoadbuildStraight);
        {
            let mut state = ui.write::<RoadBuildResource>();
            state.build_state = Start(MapProject {
                kind: Intersection(joint),
                ..start
            });
            state.snapping = Snapping::None;
        }
        {
            let mut input = ui.write::<InputMap>();
            input.act.insert(InputAction::NoSnapping);
            input.unprojected = Some(vec3(160.0, 190.0, 0.0));
        }
        roadbuild(&sim, &ui);
        assert_eq!(
            ui.read::<ErrorTooltip>().msg.as_deref(),
            Some("Join the road at a wider angle")
        );
    }

    #[test]
    fn roadtools_precision_applies_the_previewed_straight_endpoint_and_curve_control() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let sim = Simulation::new_authored_flat(1, 0).unwrap();
        let origin = vec3(120.0, 110.0, 0.0);
        let pointer = vec3(191.0, 129.0, 0.0);
        let snapped = origin.xy() + Radians::from_deg(15.0).vec2() * 72.0;
        for tool in [Tool::RoadbuildStraight, Tool::RoadbuildCurved] {
            let ui = ui(tool);
            let start = MapProject::ground(origin);
            ui.write::<RoadBuildResource>().build_state = if tool == Tool::RoadbuildStraight {
                Start(start)
            } else {
                StartCurved(start)
            };
            {
                let mut input = ui.write::<InputMap>();
                input.unprojected = Some(pointer);
                input.act.insert(InputAction::PrecisionRoad);
                input.just_act.insert(InputAction::Select);
            }
            roadbuild(&sim, &ui);

            assert!(ui
                .read::<ErrorTooltip>()
                .detail
                .as_deref()
                .unwrap()
                .contains("72.0 m"));
            match tool {
                Tool::RoadbuildStraight => {
                    let queued = ui.commands();
                    let [WorldCommand::MapMakeConnection { to, .. }] = queued.as_ref() else {
                        panic!("expected one road command");
                    };
                    assert!(to.pos.xy().is_close(snapped, 0.001));
                }
                _ => assert!(matches!(
                    ui.read::<RoadBuildResource>().build_state,
                    Curved(control, _) if control.is_close(snapped, 0.001)
                )),
            }
        }
    }

    #[test]
    fn roadtools_precision_aligns_to_a_nearby_road() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let mut map = Map::empty();
        assert!(map.install_environment(Environment::new(1, 1)));
        let direction = Radians::from_deg(24.0).vec2();
        let a = vec2(40.0, 60.0);
        let b = a + direction * 320.0;
        map.make_connection(
            MapProject::ground(a.z0()),
            MapProject::ground(b.z0()),
            None,
            &LanePatternBuilder::new().build(),
        )
        .unwrap();

        for axis in [direction, direction.perpendicular()] {
            let pointer = (a + direction * 160.0).z0();
            let start =
                MapProject::ground(pointer - (axis * 90.0 + axis.perpendicular() * 4.0).z0());
            let snap = PrecisionSnap::at(&map, start, start.pos, pointer);
            let delta = snap.point - start.pos.xy();
            assert!(delta.is_close(axis * 88.0, 0.001), "{delta:?}");
        }
    }

    #[test]
    fn roadtools_precision_uses_the_projected_segment_tangent() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let mut map = Map::empty();
        assert!(map.install_environment(Environment::new(1, 1)));
        for elbow in [None, Some(vec2(120.0, 150.0))] {
            let (_, id) = map
                .make_connection(
                    MapProject::ground(vec3(45.0, 80.0, 0.0)),
                    MapProject::ground(vec3(250.0, 80.0, 0.0)),
                    elbow,
                    &LanePatternBuilder::new().build(),
                )
                .unwrap();
            let mut road = map.get(id).unwrap().clone();
            if elbow.is_none() {
                road.points = PolyLine3::new(vec![road.points().first(), road.points().last()]);
            }
            let segments = road.points().segments().collect::<Vec<_>>();
            for segment in [segments[0], *segments.last().unwrap()] {
                let midpoint = segment.src.lerp(segment.dst, 0.5);
                let (projected, tangent) = road_axis(&road, midpoint.xy());
                assert!(projected.is_close(midpoint, 0.001));
                assert!(tangent
                    .unwrap()
                    .is_close(segment.vec().xy().normalize(), 0.001));
            }
            map.remove_road(id);
        }
    }

    #[test]
    fn roadtools_precision_skips_a_closer_unaligned_road() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let mut map = Map::empty();
        assert!(map.install_environment(Environment::new(1, 1)));
        let axis = Radians::from_deg(24.0).vec2();
        let pointer = vec2(225.0, 225.0);
        let pattern = LanePatternBuilder::new().build();
        for (dir, midpoint) in [
            (Vec2::X, pointer),
            (axis, pointer + axis.perpendicular() * 20.0),
        ] {
            map.make_connection(
                MapProject::ground((midpoint - dir * 100.0).z0()),
                MapProject::ground((midpoint + dir * 100.0).z0()),
                None,
                &pattern,
            )
            .unwrap();
        }
        let start = MapProject::ground((pointer - axis * 80.0).z0());
        let snap = PrecisionSnap::at(&map, start, start.pos, pointer.z0());
        assert!(snap.point.is_close(pointer, 0.001), "{:?}", snap.point);
    }

    #[test]
    fn grid_snap_uses_terrain_at_the_snapped_position() {
        let mut map = Map::empty();
        let mut terrain = Environment::new(1, 1);
        terrain.terrain_apply(terrain.bounds(), |p| p.y * 0.4);
        assert!(map.install_environment(terrain));
        let xy = vec2(100.0, 109.0);
        let click = xy.z(map.environment().height(xy).unwrap());
        let snapped = vec2(100.0, 100.0);
        let ground = map.environment().height(snapped).unwrap();
        assert!(click.z - ground > 2.5);

        let mut state = RoadBuildResource::default();
        assert_eq!(
            state.grid_mouse_height(&map, click, 20.0),
            snapped.z(ground)
        );

        state.height_offset = 5.0;
        assert_eq!(
            state.grid_mouse_height(&map, click, 20.0),
            snapped.z(ground + 5.0)
        );

        state.height_reference = HeightReference::Start;
        state.build_state = Start(MapProject::ground(vec3(40.0, 60.0, 50.0)));
        assert_eq!(state.grid_mouse_height(&map, click, 20.0), snapped.z(55.0));
    }

    #[test]
    fn w2a_fix_grid_resamples_water_for_road_and_rail() {
        let mut terrain = Environment::new(1, 1);
        terrain.terrain_apply(terrain.bounds(), |_| 4.0);
        terrain
            .fill_lake(
                &geom::Polygon::centered_rect(vec2(240.0, 240.0), 32.0, 32.0),
                30,
                5.0,
            )
            .unwrap();
        let mut map = Map::empty();
        assert!(map.install_environment(terrain));
        for rail in [false, true] {
            let mut state = RoadBuildResource::default();
            state.pattern_builder.rail = rail;
            let inside = vec3(242.0, 240.0, 3.0);
            assert_eq!(
                state.grid_mouse_height(&map, inside, 20.0),
                vec3(240.0, 240.0, 3.0)
            );
            let edge = vec3(225.0, 240.0, 3.0);
            let dry = vec2(220.0, 240.0);
            assert!(!map.environment().is_water(dry));
            assert_eq!(
                state.grid_mouse_height(&map, edge, 20.0),
                dry.z(map.environment().height(dry).unwrap())
            );
        }
    }

    #[test]
    fn w2a_fix_attaches_to_front_deck_without_a_ground_hit() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let mut sim = Simulation::new_authored_flat(1, 0).unwrap();
        let pattern = LanePatternBuilder::default().build();
        let road_at = |sim: &mut Simulation, z| {
            sim.write::<Map>()
                .make_connection(
                    MapProject::ground(vec3(40.0, 256.0, z)),
                    MapProject::ground(vec3(500.0, 256.0, z)),
                    None,
                    &pattern,
                )
                .unwrap()
                .1
        };
        road_at(&mut sim, 16.0);
        let upper = road_at(&mut sim, 24.0);
        let ui = ui(Tool::RoadbuildStraight);
        {
            let mut input = ui.write::<InputMap>();
            input.set_world_ray(
                Some(geom::Ray3::new(
                    vec3(280.0, 256.0, 35.0),
                    vec3(1.0, 0.0, -0.1),
                )),
                &sim.map(),
                true,
            );
            assert!(input.unprojected.is_none());
            input.just_act.insert(InputAction::Select);
        }
        roadbuild(&sim, &ui);
        assert!(matches!(
            ui.read::<RoadBuildResource>().build_state,
            Start(MapProject { kind: Road(id), .. }) if id == upper
        ));
    }

    #[test]
    fn w2a_fix_oblique_free_pointer_snaps_from_the_water_hit() {
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let sim = Simulation::new_authored_flat(1, 0).unwrap();
        let mut terrain = Environment::new(1, 1);
        terrain.terrain_apply(terrain.bounds(), |_| 4.0);
        terrain
            .fill_lake(
                &geom::Polygon::centered_rect(vec2(240.0, 240.0), 32.0, 32.0),
                30,
                5.0,
            )
            .unwrap();
        let mut map = Map::empty();
        assert!(map.install_environment(terrain));
        *sim.write::<Map>() = map;
        for rail in [false, true] {
            let ui = ui(Tool::RoadbuildStraight);
            {
                let mut state = ui.write::<RoadBuildResource>();
                state.pattern_builder.rail = rail;
                state.snapping = Snapping::SnapToGrid;
            }
            {
                let mut input = ui.write::<InputMap>();
                input.set_world_ray(
                    Some(geom::Ray3::new(
                        vec3(192.0, 240.0, 20.0),
                        vec3(2.0, 0.0, -1.0),
                    )),
                    &sim.map(),
                    false,
                );
                assert!(input.surface_hits(sim.map().environment()).water.is_some());
                assert!(input.unprojected.unwrap().x >= 230.0);
                input.just_act.insert(InputAction::Select);
            }
            roadbuild(&sim, &ui);
            assert!(matches!(
                ui.read::<RoadBuildResource>().build_state,
                Start(MapProject { kind: Ground, pos })
                    if pos.xy() == vec2(220.0, 240.0)
            ));
        }
    }

    #[test]
    fn curved_start_reference_uses_the_selected_start_height() {
        let start = MapProject::ground(vec3(40.0, 80.0, 20.0));
        let state = RoadBuildResource {
            build_state: Curved(vec2(80.0, 140.0), start),
            height_reference: HeightReference::Start,
            height_offset: 5.0,
            ..Default::default()
        };

        assert_eq!(
            state.mouse_height(&Map::empty(), vec3(140.0, 160.0, 2.0)),
            vec3(140.0, 160.0, 25.0)
        );
    }

    #[test]
    fn curved_road_preview_matches_the_applied_endpoints() {
        let mut map = Map::empty();
        let mut terrain = Environment::new(1, 1);
        terrain.terrain_apply(terrain.bounds(), |_| 0.0);
        assert!(map.install_environment(terrain));
        let pattern = LanePatternBuilder::default().build();
        let ground = MapProject::ground;
        map.make_connection(
            ground(vec3(40.0, 80.0, 20.0)),
            ground(vec3(140.0, 80.0, 24.0)),
            None,
            &pattern,
        )
        .unwrap();
        let (intersection, _) = map
            .make_connection(
                ground(vec3(270.0, 200.0, 24.0)),
                ground(vec3(170.0, 200.0, 24.0)),
                None,
                &pattern,
            )
            .unwrap();
        let from = map.project(vec3(90.0, 80.0, 21.0), 0.0, ProjectFilter::ROAD);
        assert!(matches!(from.kind, Road(_)));
        let to = MapProject {
            pos: vec3(170.0, 200.0, 25.0),
            kind: Intersection(intersection),
        };
        let elbow = Some(vec2(110.0, 155.0));
        let preview = map
            .preview_connection(from, to, elbow, &pattern)
            .unwrap()
            .deck;
        let (_, road) = map.make_connection(from, to, elbow, &pattern).unwrap();
        let applied = map.get(road).unwrap().points();

        assert_eq!(
            (preview.first(), preview.last()),
            (applied.first(), applied.last())
        );
    }

    #[test]
    fn road_preview_matches_placement_at_a_low_terrain_following_split() {
        let mut map = Map::empty();
        let mut terrain = Environment::new(1, 1);
        terrain.terrain_apply(terrain.bounds(), |_| 1.0);
        assert!(map.install_environment(terrain));
        let pattern = LanePatternBuilder::default().build();
        let (_, original) = map
            .make_connection(
                MapProject::ground(vec3(32.0, 64.0, 1.0)),
                MapProject::ground(vec3(288.0, 64.0, 1.0)),
                None,
                &pattern,
            )
            .unwrap();
        scenarios::ensure_repo_root_cwd();
        simulation::init::init();
        let mut sim = Simulation::new_authored_flat(1, 0).unwrap();
        *sim.write::<Map>() = map;
        sim.apply_commands([&simulation::world_command::WorldCommand::Terraform {
            kind: simulation::map::TerraformKind::Level,
            center: vec2(160.0, 128.0),
            radius: 256.0,
            amount: 1.0,
            level: 0.0,
            slope: None,
        }]);
        let mut map = sim.write::<Map>();

        let points = map.get(original).unwrap().points();
        let from = MapProject {
            pos: points.project_2d(vec2(160.0, 64.0)),
            kind: Road(original),
        };
        let to = MapProject::ground(vec3(160.0, 224.0, 5.0));
        let preview = map
            .preview_connection(from, to, None, &pattern)
            .unwrap()
            .deck;
        let (_, road) = map.make_connection(from, to, None, &pattern).unwrap();

        let applied = map.get(road).unwrap().points();
        assert_eq!(preview.as_slice(), applied.as_slice());
    }

    fn ui(tool: Tool) -> UiWorld {
        crate::init::init();
        let mut ui = UiWorld::with_defaults();
        ui.insert(Camera::new(vec3(0.0, 0.0, 300.0), 1280.0, 720.0));
        *ui.write::<Tool>() = tool;
        ui
    }

    /// Run one frame of the tool with the pointer over the terrain at `point`.
    fn frame(sim: &Simulation, ui: &UiWorld, point: Vec2, click: bool) {
        let z = sim.map().environment().height(point).unwrap().max(0.0);
        {
            let mut input = ui.write::<InputMap>();
            input.unprojected = Some(point.z(z));
            input.just_act.clear();
            input.act.clear();
            if click {
                input.act.insert(InputAction::Select);
                input.just_act.insert(InputAction::Select);
            }
        }
        roadbuild(sim, ui);
    }

    fn click_through(sim: &Simulation, ui: &UiWorld, points: &[Vec2]) {
        for &point in points {
            frame(sim, ui, point, false);
            frame(sim, ui, point, true);
        }
    }


    #[test]
    fn traffic1_curved_mode_places_a_curved_road_on_the_ground() {
        let mut city = scenarios::ScenarioCtx::new(simulation::SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..simulation::SimulationOptions::LEGACY
        });
        let ui = ui(Tool::RoadbuildCurved);
        let (start, control, end) = (vec2(700.0, 700.0), vec2(800.0, 700.0), vec2(800.0, 800.0));
        click_through(&city.sim, &ui, &[start, control, end]);

        let commands = std::mem::take(&mut *ui.commands());
        let [WorldCommand::MapMakeConnection { inter, .. }] = commands.as_ref() else {
            panic!(
                "curved placement queued {:?} (state {:?})",
                commands.as_ref(),
                ui.read::<RoadBuildResource>().build_state
            );
        };
        assert_eq!(*inter, Some(control));
        let before: Vec<_> = city.sim.map().roads().keys().collect();
        city.sim.apply_commands(commands.as_ref());
        let map = city.sim.map();
        let mut added = map.roads().values().filter(|r| !before.contains(&r.id));
        let road = added.next().expect("curved road was not built");
        assert!(added.next().is_none());
        // The deck bends towards the control point instead of joining the ends directly.
        let middle = road.points().point_along(road.points().length() * 0.5);
        assert!(middle.xy().distance(vec2(750.0, 750.0)) > 10.0);
    }

    #[test]
    fn traffic1_switching_to_curved_mode_keeps_the_chained_start_point() {
        let mut city = scenarios::ScenarioCtx::new(simulation::SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..simulation::SimulationOptions::LEGACY
        });
        let ui = ui(Tool::RoadbuildStraight);
        let (a, b) = (vec2(600.0, 700.0), vec2(700.0, 700.0));
        click_through(&city.sim, &ui, &[a, b]);
        let straight = std::mem::take(&mut *ui.commands());
        city.sim.apply_commands(straight.as_ref());
        // The applied command chains the tool to the new road's end.
        *ui.write::<crate::uiworld::ReceivedCommands>() =
            crate::uiworld::ReceivedCommands::new(straight);
        frame(&city.sim, &ui, b, false);
        *ui.write::<crate::uiworld::ReceivedCommands>() = Default::default();
        assert!(matches!(
            ui.read::<RoadBuildResource>().build_state,
            Start(MapProject {
                kind: Intersection(_),
                ..
            })
        ));

        *ui.write::<Tool>() = Tool::RoadbuildCurved;
        let (control, end) = (vec2(800.0, 700.0), vec2(800.0, 800.0));
        click_through(&city.sim, &ui, &[control, end]);
        let commands = std::mem::take(&mut *ui.commands());
        assert!(
            matches!(
                commands.as_ref(),
                [WorldCommand::MapMakeConnection { inter: Some(p), .. }] if *p == control
            ),
            "{:?}",
            commands.as_ref()
        );

        // And back: a half-placed curve continues as a straight road from its start.
        let start = MapProject::ground(vec3(600.0, 900.0, 0.0));
        ui.write::<RoadBuildResource>().build_state = Curved(vec2(650.0, 950.0), start);
        *ui.write::<Tool>() = Tool::RoadbuildStraight;
        frame(&city.sim, &ui, vec2(700.0, 900.0), false);
        assert!(matches!(
            ui.read::<RoadBuildResource>().build_state,
            Start(selected) if selected.pos == start.pos
        ));
    }
}



