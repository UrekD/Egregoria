use std::collections::VecDeque;

use geom::{LinearColor, Vec3};
use goryak::{
    blur_bg, fixed_spacer, mincolumn, minrow, on_secondary_container, padxy, secondary_container,
    textc,
};
use prototypes::Tick;
use simulation::map::{
    LaneKind, Map, PathKind, Pathfinder, TramPreviewGraph, Traversable, TraverseDirection,
    TraverseKind,
};
use simulation::map_dynamic::transit::{LineMode, RailTransit, TramTransit};
use simulation::map_dynamic::{StopID, Transit};
use simulation::world_command::Rejection;
use yakui::{colored_box_container, reflow, Alignment, Color, Dim2, Pivot};

use crate::gui::road_options::{with_tram_route_work, TramLeg, TramRevision, TRAM_TRACK_COLOR};
use crate::rendering::immediate::ImmediateDraw;

pub(super) fn invalidation_key(transit: &Transit) -> u64 {
    transit.revision
}

#[derive(Default)]
pub(super) struct Routes {
    pub(super) revision: Option<TramRevision>,
    graph: TramPreviewGraph,
    pending: VecDeque<(StopID, StopID, geom::Color)>,
    active: Option<TramLeg>,
    refused: Option<Rejection>,
}

impl Routes {
    pub(super) fn advance(&mut self, map: &Map, transit: &Transit, draw: &mut ImmediateDraw) {
        with_tram_route_work(|work| {
            while *work > 0 {
                let Some(&(from, to, color)) = self.pending.front() else {
                    break;
                };
                if self.active.is_none() {
                    *work -= 1;
                    match TramLeg::new(map, transit, from, to) {
                        Ok(leg) => self.active = Some(leg),
                        Err(reason) => {
                            self.refused.get_or_insert(reason);
                            self.pending.pop_front();
                            continue;
                        }
                    }
                }
                let Some(result) =
                    self.active
                        .as_mut()
                        .unwrap()
                        .advance(map, &mut self.graph, work)
                else {
                    break;
                };
                match result {
                    Ok(points) => draw_leg(points, color, draw),
                    Err(reason) => {
                        self.refused.get_or_insert(reason);
                    }
                }
                self.pending.pop_front();
                self.active = None;
            }
        });
    }
}

pub(super) fn draw(
    map: &Map,
    transit: &Transit,
    rail: &RailTransit,
    tram: &TramTransit,
    routes: &mut Routes,
    draw: &mut ImmediateDraw,
) {
    *routes = Routes {
        revision: Some((map.road_preview_revision(), transit.revision)),
        ..Routes::default()
    };
    for line in transit.lines.values() {
        let is_tram = transit.line_mode(tram, rail, line.id) == LineMode::Tram;
        for (&from, &to) in line.stops.iter().zip(line.stops.iter().cycle().skip(1)) {
            if is_tram {
                routes.pending.push_back((from, to, line.color));
                continue;
            }
            let platform_pair = rail.platforms.get(&from).zip(rail.platforms.get(&to));
            let (Some(from), Some(to)) = (transit.stops.get(from), transit.stops.get(to)) else {
                continue;
            };
            let mut points = leg_points(map, from.berth, to.berth, platform_pair)
                .unwrap_or_else(|| vec![from.berth, to.berth]);
            points.dedup_by(|a, b| a.distance2(*b) < 0.01);
            draw_leg(points, line.color, draw);
        }
    }

    for stop in transit.stops.values() {
        let tram = tram.stop_mode(rail, stop.id) == LineMode::Tram;
        let marker = if tram {
            TRAM_TRACK_COLOR.into()
        } else {
            LinearColor::WHITE
        };
        if tram || rail.platforms.contains_key(&stop.id) {
            draw.line(stop.walk_pos.up(0.85), stop.berth.up(0.85), 0.8)
                .color(marker)
                .persistent();
        }
        draw.circle(stop.walk_pos.up(0.85), 4.0)
            .color(marker)
            .persistent();
        draw.circle(stop.walk_pos.up(0.9), 2.4)
            .color(LinearColor::BLACK)
            .persistent();
    }
}

fn draw_leg(mut points: Vec<Vec3>, color: geom::Color, draw: &mut ImmediateDraw) {
    if points.len() >= 2 {
        for point in &mut points {
            *point = point.up(0.65);
        }
        draw.polyline(points, 4.0, false).color(color).persistent();
    }
}

fn leg_points(
    map: &Map,
    from: Vec3,
    to: Vec3,
    platform_pair: Option<(
        &simulation::map_dynamic::transit::RailPlatformSpec,
        &simulation::map_dynamic::transit::RailPlatformSpec,
    )>,
) -> Option<Vec<Vec3>> {
    // Each berth lies on the driving lane it serves. A fixed tick keeps the
    // display stable across rebuilds of the same network.
    let (mode, start, end) = match platform_pair {
        Some((from, to)) => (PathKind::Rail, from.lane, to.lane),
        None => (
            PathKind::Vehicle,
            map.nearest_lane(from, LaneKind::Driving, Some(4.0))?,
            map.nearest_lane(to, LaneKind::Driving, Some(4.0))?,
        ),
    };
    if start == end {
        if let Some(path) = mode.local_route(map, start, from, to) {
            return Some(path.into_vec());
        }
    }
    let start = Traversable::new(TraverseKind::Lane(start), TraverseDirection::Forward);
    let route = mode.path(map, Tick(0), start, end)?;
    let last = route.len().checked_sub(1)?;
    let mut points = Vec::new();
    for (index, traversable) in route.into_iter().enumerate() {
        let path = traversable.points(map)?;
        let trim_start = if index == 0 {
            path.length_at_proj(from)
        } else {
            0.0
        };
        let trim_end = if index == last {
            path.length() - path.length_at_proj(to)
        } else {
            0.0
        };
        points.extend(path.cut(trim_start, trim_end).into_vec());
    }
    Some(points)
}

pub(super) fn legend(empty: bool, routes: &Routes) {
    reflow(
        Alignment::TOP_LEFT,
        Pivot::TOP_LEFT,
        Dim2::pixels(12.0, 112.0),
        || {
            blur_bg(secondary_container().with_alpha(0.94), 8.0, || {
                padxy(10.0, 6.0, || {
                    mincolumn(4.0, || {
                        let color = on_secondary_container();
                        textc(color, "Transit");
                        if !routes.pending.is_empty() {
                            textc(color, "Tracing tram routes…");
                        }
                        if let Some(reason) = routes.refused {
                            textc(goryak::error(), "Some tram route geometry is unavailable.");
                            textc(
                                goryak::error(),
                                crate::gui::notifications::command_message(
                                    "TransitCreateLine",
                                    reason,
                                ),
                            );
                        }
                        if empty && routes.pending.is_empty() && routes.refused.is_none() {
                            textc(color, "No transit routes or stops to display");
                            return;
                        }
                        textc(color, "Routes use their line colours");
                        minrow(6.0, || {
                            colored_box_container(Color::WHITE, || {
                                fixed_spacer((8.0, 8.0));
                            });
                            textc(color, "Transit stop or platform entrance");
                        });
                        if simulation::map_dynamic::transit::tram_enabled() {
                            minrow(6.0, || {
                                colored_box_container(Color::rgb(89, 230, 199), || {
                                    fixed_spacer((8.0, 8.0));
                                });
                                textc(color, "Tram stop entrance");
                            });
                        }
                    });
                });
            });
        },
    );
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::gui::{overlays::OverlayMode, Tool};
    use crate::uiworld::UiWorld;
    use geom::{vec2, vec3, Color};
    use scenarios::ScenarioCtx;
    use simulation::map_dynamic::{TransitLine, TransitStop};
    use simulation::SimulationOptions;

    #[test]
    fn p3d_overlay_invalidation_key_tracks_paused_stop_and_line_edits() {
        let test = ScenarioCtx::new(SimulationOptions {
            terrain_size: 1,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        let tick = test.sim.get_tick();
        let mut uiworld = UiWorld::default();
        uiworld.insert(Tool::Hand);
        uiworld.insert(OverlayMode::Transit);
        uiworld.insert(ImmediateDraw::default());
        let draw_overlay = || {
            super::super::draw(&test.sim, &uiworld);
            uiworld.read::<ImmediateDraw>().persistent_orders.len()
        };
        assert_eq!(draw_overlay(), 0);
        let mut transit = test.sim.write::<Transit>();
        let initial = invalidation_key(&transit);
        let stops = [10.0, 30.0].map(|x| {
            transit.stops.insert_with_key(|id| TransitStop {
                id,
                pos: vec3(x, 20.0, 0.0),
                dir: vec2(1.0, 0.0),
                walk_pos: vec3(x, 25.0, 0.0),
                berth: vec3(x, 20.0, 0.0),
            })
        });
        transit.revision += 1;
        let after_stop = invalidation_key(&transit);
        assert_ne!(initial, after_stop);
        drop(transit);
        assert_eq!(draw_overlay(), 4);
        assert_eq!(draw_overlay(), 4);

        let mut transit = test.sim.write::<Transit>();
        let line = transit.lines.insert_with_key(|id| TransitLine {
            id,
            stops: stops.to_vec(),
            target_vehicles: 0,
            fare: Default::default(),
            color: Color::BLUE,
            suspended: false,
        });
        transit.revision += 1;
        assert_ne!(after_stop, invalidation_key(&transit));
        drop(transit);
        assert_eq!(draw_overlay(), 6);

        let mut transit = test.sim.write::<Transit>();
        transit.lines.remove(line);
        transit.revision += 1;
        drop(transit);
        assert_eq!(draw_overlay(), 4);
        assert_eq!(test.sim.get_tick(), tick);
    }
}
