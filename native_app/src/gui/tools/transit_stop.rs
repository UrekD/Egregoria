use geom::{Color, Vec2, Vec3};
use ordered_float::OrderedFloat;
use simulation::map::{BuildingKind, LaneKind, Map, ProjectFilter, ProjectKind};
use simulation::map_dynamic::transit::{
    preview_stop, preview_tram_stop, LineMode, RailPlatformSpec, RailTransit, TramTransit,
    TransitStop,
};
use simulation::map_dynamic::{StopID, Transit};
use simulation::world_command::{Rejection, WorldCommand};
use simulation::Simulation;

use crate::gui::overlays::land_tiles::{preview_edit, show_edit_error};
use crate::gui::road_options::{
    released_target, TramPreview, TramPreviewWorker, TramRevision, TransitStatus,
};
use crate::inputmap::{InputAction, InputMap};
use crate::rendering::immediate::ImmediateDraw;
use crate::uiworld::UiWorld;

struct StopPreview {
    berth: Vec3,
    dir: Vec2,
    walk_pos: Option<Vec3>,
}

#[derive(Default)]
pub(super) struct TramStopTool {
    placement: TramPreview<(Vec3, Vec2), (Vec3, Vec3, Vec2)>,
    removal: TramPreview<StopID, ()>,
    place_target: Option<(TramRevision, (Vec3, Vec2))>,
    remove_target: Option<(TramRevision, StopID)>,
}

impl TramStopTool {
    pub(super) fn has_selection(&self) -> bool {
        self.place_target.is_some() || self.remove_target.is_some()
    }

    pub(super) fn update(
        &mut self,
        sim: &Simulation,
        uiworld: &UiWorld,
        removing: bool,
        released: bool,
    ) -> Option<TransitStatus> {
        use simulation::economy::progression::{can_build, BuildCapability};
        use TransitStatus::{Pending, Refused};

        let input = uiworld.read::<InputMap>();
        let map = sim.map();
        let deck = input.visible_deck(&map);
        let pos = deck.map(|hit| hit.pos).or(input.unprojected);
        let transit = sim.read::<Transit>();
        let revision = (map.road_preview_revision(), transit.revision);
        let tram = sim.read::<TramTransit>();
        let mut draw = uiworld.write::<ImmediateDraw>();
        let primary = simulation::colors().gui_primary;
        let danger = simulation::colors().gui_danger;
        let hovered = pos
            .filter(|_| removing)
            .and_then(|pos| tram_stop_at(&transit, &tram, pos));
        let worker = uiworld.try_read::<TramPreviewWorker>();

        if removing {
            let (target, selecting) =
                released_target(&mut self.remove_target, revision, hovered, released);
            draw_tram_stops(&transit, &tram, &mut draw, target, danger);
            let stop = target?;
            let request = WorldCommand::TransitRemoveStop { stop };
            let result =
                self.removal
                    .get(worker.as_deref(), revision, stop, selecting, move |sim| {
                        request.preview(sim).map(|_| ())
                    });
            if result.is_some() {
                self.remove_target = None;
            }
            return match result {
                Some(Ok(())) => {
                    if selecting {
                        uiworld
                            .commands()
                            .push(WorldCommand::TransitRemoveStop { stop });
                    }
                    None
                }
                Some(Err(reason)) => Some(Refused(
                    crate::gui::notifications::command_message("TransitRemoveStop", *reason)
                        .into_owned(),
                )),
                None => Some(Pending("Checking stop removal…")),
            };
        }
        draw_tram_stops(&transit, &tram, &mut draw, None, primary);
        let hovered = pos.and_then(|pos| {
            let ProjectKind::Road(road) = deck?.kind else {
                return None;
            };
            let lane = map
                .get(road)?
                .lanes_iter()
                .filter(|&(_, kind)| kind == LaneKind::Tram)
                .filter_map(|(id, _)| map.get(id))
                .filter(|lane| lane.points.len() >= 2)
                .min_by_key(|lane| (OrderedFloat(lane.points.project_dist2(pos)), lane.id))?;
            let (berth, _, dir) = lane.points.project_segment_dir(pos);
            Some((berth, dir.xy().try_normalize()?))
        });
        let (target, selecting) =
            released_target(&mut self.place_target, revision, hovered, released);
        let Some((berth, dir)) = target else {
            draw.stroke_circle(pos?.up(0.8), 3.2, 0.8).color(danger);
            return Some(Refused("Choose a road with tram tracks.".into()));
        };
        let ghost = StopPreview {
            berth,
            dir,
            walk_pos: None,
        };
        let result = self.placement.get(
            worker.as_deref(),
            revision,
            (berth, dir),
            selecting,
            move |sim| {
                can_build(sim, BuildCapability::BusService).map_err(|lock| Rejection::Locked {
                    milestone: lock.milestone,
                })?;
                preview_tram_stop(sim, berth, dir.z0())
            },
        );
        if result.is_some() {
            self.place_target = None;
        }
        match result {
            Some(Ok((walk, actual_berth, actual_dir))) => {
                StopPreview {
                    berth: *actual_berth,
                    dir: *actual_dir,
                    walk_pos: Some(*walk),
                }
                .draw(&mut draw, primary);
                if selecting {
                    uiworld.commands().push(WorldCommand::TransitAddTramStop {
                        pos: berth,
                        dir: dir.z0(),
                    });
                }
                None
            }
            Some(Err(reason)) => {
                ghost.draw(&mut draw, danger);
                Some(Refused(match reason {
                    Rejection::MissingReference => {
                        "Choose a longer section of track beside a sidewalk, away from junctions."
                            .into()
                    }
                    _ => crate::gui::notifications::command_message("TransitAddTramStop", *reason)
                        .into_owned(),
                }))
            }
            None => {
                ghost.draw(&mut draw, primary.a(0.6));
                Some(Pending("Checking tram stop placement…"))
            }
        }
    }
}

pub(super) fn tram_stop_at(transit: &Transit, tram: &TramTransit, pos: Vec3) -> Option<StopID> {
    tram.stops
        .iter()
        .filter_map(|&id| transit.stops.get(id))
        .filter_map(|stop| stop_distance(stop, pos, true))
        .min()
        .map(|(_, stop)| stop)
}

fn stop_distance(
    stop: &TransitStop,
    pos: Vec3,
    same_deck: bool,
) -> Option<(OrderedFloat<f32>, StopID)> {
    if same_deck && (stop.berth.z - pos.z).abs() > 2.0 {
        return None;
    }
    let distance = pos
        .xy()
        .distance2(stop.walk_pos.xy())
        .min(pos.xy().distance2(stop.berth.xy()));
    (distance <= 100.0).then_some((OrderedFloat(distance), stop.id))
}

pub(super) fn draw_tram_stops(
    transit: &Transit,
    tram: &TramTransit,
    draw: &mut ImmediateDraw,
    hovered: Option<StopID>,
    hover: Color,
) {
    for stop in tram.stops.iter().filter_map(|&id| transit.stops.get(id)) {
        let color = if hovered == Some(stop.id) {
            hover
        } else {
            crate::gui::road_options::TRAM_TRACK_COLOR
        };
        let walk = stop.walk_pos.up(0.85);
        let berth = stop.berth.up(0.85);
        draw.circle(walk, 3.2).color(color);
        draw.line(walk, berth, 0.8).color(color);
        draw.stroke_circle(berth, 2.0, 0.7).color(color);
    }
}

impl StopPreview {
    fn on_road(map: &Map, pos: Vec3) -> Option<Self> {
        let project = map.project(pos, 0.0, ProjectFilter::ROAD | ProjectFilter::INTER);
        let ProjectKind::Road(road_id) = project.kind else {
            return None;
        };
        let road = map.get(road_id)?;
        let driving_lanes = || {
            road.lanes_iter()
                .filter(|&(_, kind)| kind == LaneKind::Driving)
                .filter_map(|(id, _)| map.get(id))
                .filter(|lane| lane.points.n_points() >= 2)
        };

        // The side of the road under the pointer picks the direction. On
        // multi-lane roads use the driving lane closest to that sidewalk.
        let nearest = driving_lanes()
            .min_by_key(|lane| (OrderedFloat(lane.points.project_dist2(pos)), lane.id))?;
        let sidewalk = road
            .sidewalks(nearest.src)
            .outgoing
            .and_then(|id| map.get(id));
        let lane = sidewalk
            .and_then(|sidewalk| {
                let sidewalk_point = sidewalk.points.project(pos);
                driving_lanes()
                    .filter(|lane| lane.src == nearest.src)
                    .min_by_key(|lane| {
                        (
                            OrderedFloat(lane.points.project_dist2(sidewalk_point)),
                            lane.id,
                        )
                    })
            })
            .unwrap_or(nearest);
        let (berth, _, dir) = lane.points.project_segment_dir(pos);
        Some(Self {
            berth,
            dir: dir.xy().try_normalize()?,
            walk_pos: sidewalk.map(|lane| lane.points.project(berth)),
        })
    }

    fn draw(&self, draw: &mut ImmediateDraw, color: Color) {
        let berth = self.berth.up(0.8);
        draw.stroke_circle(berth, 2.2, 0.8).color(color);
        let end = berth + self.dir.z0() * 7.0;
        let back = end - self.dir.z0() * 2.5;
        let wing = self.dir.perpendicular().z0() * 1.6;
        draw.line(berth, end, 0.9).color(color);
        draw.line(back + wing, end, 0.9).color(color);
        draw.line(back - wing, end, 0.9).color(color);

        if let Some(walk_pos) = self.walk_pos {
            let walk_pos = walk_pos.up(0.8);
            draw.line(berth, walk_pos, 0.8).color(color);
            draw.circle(walk_pos, 2.6).color(color);
        }
    }
}

pub(super) fn stop_at_where(
    transit: &Transit,
    pos: Vec3,
    accepts: impl Fn(StopID) -> bool,
) -> Option<StopID> {
    transit
        .stops
        .values()
        .filter(|stop| accepts(stop.id))
        .filter_map(|stop| stop_distance(stop, pos, false))
        .min()
        .map(|(_, stop)| stop)
}

pub(super) fn draw_stops(
    transit: &Transit,
    draw: &mut ImmediateDraw,
    hovered: Option<StopID>,
    hover_color: Color,
    accepts: impl Fn(StopID) -> bool,
) {
    for (id, stop) in transit.stops.iter().filter(|(id, _)| accepts(*id)) {
        let color = if hovered == Some(id) {
            hover_color
        } else {
            Color::WHITE
        };
        draw.circle(stop.walk_pos.up(0.8), 3.2).color(color);
        draw.stroke_circle(stop.berth.up(0.8), 2.0, 0.7)
            .color(color);
    }
}

pub(super) fn update(
    sim: &Simulation,
    uiworld: &UiWorld,
    mode: LineMode,
    removing: bool,
    released: bool,
) {
    let input = uiworld.read::<InputMap>();
    let mut draw = uiworld.write::<ImmediateDraw>();
    let transit = sim.read::<Transit>();
    let tram = sim.read::<TramTransit>();
    let rail = sim.read::<RailTransit>();
    let accepts = |stop| tram.stop_mode(&rail, stop) == mode;
    let hovered = input
        .unprojected
        .filter(|_| removing)
        .and_then(|pos| stop_at_where(&transit, pos, accepts));
    let colors = simulation::colors();
    draw_stops(&transit, &mut draw, hovered, colors.gui_danger, accepts);
    if removing {
        if let Some(stop) = hovered.filter(|_| released) {
            let command = WorldCommand::TransitRemoveStop { stop };
            if preview_edit(sim, uiworld, &command) {
                uiworld.commands().push(command);
            }
        }
        return;
    }
    let selected = input.just_act.contains(&InputAction::Select);
    let Some(pos) = input.unprojected else {
        return;
    };

    let Some(preview) = StopPreview::on_road(&sim.map(), pos) else {
        draw.stroke_circle(pos.up(0.8), 3.2, 0.8)
            .color(colors.gui_danger);
        return;
    };
    let command = WorldCommand::TransitAddStop {
        pos: preview.berth,
        dir: preview.dir,
    };
    match preview_stop(sim, preview.berth, preview.dir) {
        Ok((walk, berth, dir)) => {
            StopPreview {
                berth,
                dir,
                walk_pos: Some(walk),
            }
            .draw(&mut draw, colors.gui_primary);
            if selected {
                uiworld.commands().push(command);
            }
        }
        Err(reason) => {
            preview.draw(&mut draw, colors.gui_danger);
            show_edit_error(uiworld, "TransitAddStop", reason);
        }
    }
}

pub(super) fn update_rail(sim: &Simulation, uiworld: &UiWorld, length: f32) {
    let input = uiworld.read::<InputMap>();
    let Some(pos) = input.unprojected else { return };
    let map = sim.map();
    let colors = simulation::colors();
    let mut draw = uiworld.write::<ImmediateDraw>();
    let transit = sim.read::<Transit>();
    let rail = sim.read::<RailTransit>();
    draw_stops(&transit, &mut draw, None, colors.gui_primary, |id| {
        rail.platforms.contains_key(&id)
    });
    let Some(lane) = map
        .nearest_lane(pos, LaneKind::Rail, Some(20.0))
        .and_then(|id| map.get(id))
    else {
        return;
    };
    let berth = lane.points.project(pos);
    let offset = lane.points.length_at_proj(berth);
    let from = lane.points.point_along((offset - length).max(0.0));
    let station = map
        .spatial_map()
        .query_around(berth.xy(), 60.0, ProjectFilter::BUILDING)
        .filter_map(|hit| match hit {
            ProjectKind::Building(id) => map.get(id),
            _ => None,
        })
        .filter(|building| building.kind == BuildingKind::TrainStation)
        .min_by_key(|building| {
            (
                OrderedFloat(building.door_pos.distance2(berth)),
                building.id,
            )
        });
    let Some(station) = station else {
        draw.line(from.up(0.8), berth.up(0.8), 1.0)
            .color(colors.gui_danger);
        return;
    };
    let command = WorldCommand::TransitAddRailPlatform {
        platform: RailPlatformSpec {
            station: station.id,
            lane: lane.id,
            offset,
            length,
        },
    };
    let valid = preview_edit(sim, uiworld, &command);
    let color = if valid {
        colors.gui_primary
    } else {
        colors.gui_danger
    };
    draw.line(from.up(0.8), berth.up(0.8), 1.0).color(color);
    draw.line(berth.up(0.8), station.door_pos.up(0.8), 0.8)
        .color(color);
    draw.stroke_circle(berth.up(0.8), 2.2, 0.8).color(color);
    if valid && input.just_act.contains(&InputAction::Select) {
        uiworld.commands().push(command);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tram_ui_bus_removal_picks_the_overlapping_bus_stop() {
        let mut transit = Transit::default();
        let mut add_stop = || {
            transit.stops.insert_with_key(|id| TransitStop {
                id,
                pos: Vec3::ZERO,
                dir: Vec2::X,
                walk_pos: Vec3::ZERO,
                berth: Vec3::ZERO,
            })
        };
        let tram = add_stop();
        let bus = add_stop();
        let mut tram_stops = TramTransit::default();
        tram_stops.stops.insert(tram);
        let rail = RailTransit::default();
        let pick = |mode| {
            stop_at_where(&transit, Vec3::ZERO, |id| {
                tram_stops.stop_mode(&rail, id) == mode
            })
        };
        assert_eq!(pick(LineMode::Bus), Some(bus));
        assert_eq!(pick(LineMode::Rail), None);
        assert_eq!(pick(LineMode::Tram), Some(tram));
    }
}
