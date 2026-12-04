use geom::{Color, Vec2, Vec3};
use ordered_float::OrderedFloat;
use simulation::map::{BuildingKind, LaneKind, Map, ProjectFilter, ProjectKind};
use simulation::map_dynamic::transit::{
    preview_stop, preview_tram_stop_with_work, RailPlatformSpec, TramTransit, TransitStop,
};
use simulation::map_dynamic::{StopID, Transit};
use simulation::world_command::{Rejection, WorldCommand};
use simulation::Simulation;

use crate::gui::overlays::land_tiles::{preview_edit, show_edit_error};
use crate::gui::road_options::TramPreview;
use crate::inputmap::{InputAction, InputMap};
use crate::rendering::immediate::ImmediateDraw;
use crate::uiworld::UiWorld;

struct StopPreview {
    berth: Vec3,
    dir: Vec2,
    walk_pos: Option<Vec3>,
}

type TopologyRevision = (u64, u64, u64, u64, usize);

#[derive(Default)]
pub(super) struct TramStopTool {
    placement: TramPreview<(TopologyRevision, u64, Vec3, Vec2), (Vec3, Vec3, Vec2)>,
    removal: TramPreview<(TopologyRevision, u64, StopID), ()>,
}

impl TramStopTool {
    pub(super) fn update(
        &mut self,
        sim: &Simulation,
        uiworld: &UiWorld,
        removing: bool,
        released: bool,
    ) -> Option<String> {
        use simulation::economy::progression::{can_build, BuildCapability};

        let input = uiworld.read::<InputMap>();
        let map = sim.map();
        let deck = input.visible_deck(&map);
        let pos = deck.map(|hit| hit.pos).or(input.unprojected)?;
        let revision = map.road_preview_revision();
        let transit = sim.read::<Transit>();
        let tram = sim.read::<TramTransit>();
        let mut draw = uiworld.write::<ImmediateDraw>();
        let primary = simulation::colors().gui_primary;
        let danger = simulation::colors().gui_danger;
        let hovered = tram_stop_at(&transit, &tram, pos).filter(|_| removing);
        draw_tram_stops(&transit, &tram, &mut draw, hovered, danger);

        let error = |reason| {
            crate::gui::notifications::command_message("TransitAddTramStop", reason).into_owned()
        };
        if removing {
            let stop = hovered?;
            let command = WorldCommand::TransitRemoveStop { stop };
            return match self
                .removal
                .get((revision, transit.revision, stop), released, |work| {
                    command.preview_with_work_limit(sim, work).map(|_| ())
                }) {
                Some(Ok(())) => {
                    if released {
                        uiworld.commands().push(command);
                    }
                    None
                }
                Some(Err(reason)) => Some(
                    crate::gui::notifications::command_message(command.kind(), *reason)
                        .into_owned(),
                ),
                None => Some("Checking stop removal…".into()),
            };
        }

        let road = match deck.map(|hit| hit.kind) {
            Some(ProjectKind::Road(road)) => map.get(road),
            _ => None,
        };
        let nearest = road.and_then(|road| {
            road.lanes_iter()
                .filter(|&(_, kind)| kind == LaneKind::Tram)
                .filter_map(|(id, _)| map.get(id))
                .filter(|lane| lane.points.len() >= 2)
                .min_by_key(|lane| (OrderedFloat(lane.points.project_dist2(pos)), lane.id))
        });
        let Some(lane) = nearest else {
            draw.stroke_circle(pos.up(0.8), 3.2, 0.8).color(danger);
            return Some("Choose a road with tram tracks.".into());
        };
        let (berth, _, dir) = lane.points.project_segment_dir(pos);
        let dir = dir.xy().try_normalize()?;
        let ghost = StopPreview {
            berth,
            dir,
            walk_pos: None,
        };
        if let Err(lock) = can_build(sim, BuildCapability::BusService) {
            ghost.draw(&mut draw, danger);
            return Some(error(Rejection::Locked {
                milestone: lock.milestone,
            }));
        }
        let command = WorldCommand::TransitAddTramStop {
            pos: berth,
            dir: dir.z0(),
        };
        match self
            .placement
            .get((revision, transit.revision, berth, dir), released, |work| {
                preview_tram_stop_with_work(sim, berth, dir.z0(), work)
            }) {
            Some(Ok((walk, berth, dir))) => {
                StopPreview {
                    berth: *berth,
                    dir: *dir,
                    walk_pos: Some(*walk),
                }
                .draw(&mut draw, primary);
                if released {
                    uiworld.commands().push(command);
                }
                None
            }
            Some(Err(reason)) => {
                ghost.draw(&mut draw, danger);
                Some(match reason {
                    Rejection::MissingReference => {
                        "Choose a longer section of track beside a sidewalk, away from junctions."
                            .into()
                    }
                    _ => error(*reason),
                })
            }
            None => Some("Checking tram stop placement…".into()),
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

pub(super) fn stop_at(transit: &Transit, pos: Vec3) -> Option<StopID> {
    stop_at_where(transit, pos, |_| true)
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
) {
    for (id, stop) in &transit.stops {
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

pub(super) fn update(sim: &Simulation, uiworld: &UiWorld, removing: bool) {
    let input = uiworld.read::<InputMap>();
    let mut draw = uiworld.write::<ImmediateDraw>();
    let transit = sim.read::<Transit>();
    let hovered = input
        .unprojected
        .filter(|_| removing)
        .and_then(|pos| stop_at(&transit, pos));
    let colors = simulation::colors();
    let selected = input.just_act.contains(&InputAction::Select);
    let removal = hovered.map(|stop| WorldCommand::TransitRemoveStop { stop });
    let can_remove = removal
        .as_ref()
        .is_some_and(|command| preview_edit(sim, uiworld, command));
    let hover_color = if can_remove {
        colors.gui_danger
    } else {
        colors.gui_disabled
    };
    draw_stops(&transit, &mut draw, hovered, hover_color);

    if removing {
        if let Some(command) = removal.filter(|_| selected && can_remove) {
            uiworld.commands().push(command);
        }
        return;
    }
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
    draw_stops(&transit, &mut draw, None, colors.gui_primary);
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
