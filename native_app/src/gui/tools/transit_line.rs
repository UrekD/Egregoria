use geom::{Color, Vec3};
use prototypes::RollingStockID;
use simulation::map_dynamic::transit::{LineMode, RailSchedule, RailTransit, TramTransit};
use simulation::map_dynamic::{LineID, StopID, Transit};
use simulation::world_command::{Rejection, WorldCommand};
use simulation::Simulation;

use crate::gui::overlays::land_tiles::preview_edit;
use crate::gui::road_options::{tram_leg_points, TramPreview};
use crate::inputmap::{InputAction, InputMap};
use crate::rendering::immediate::ImmediateDraw;
use crate::uiworld::UiWorld;

use super::transit_stop::{draw_stops, draw_tram_stops, tram_stop_at};

const MAX_STOPS: usize = 30;
type RouteRevision = ((u64, u64, u64, u64, usize), u64);
type DraftLeg = Result<Vec<Vec3>, Rejection>;

pub(super) struct LineDraft {
    editing: Option<LineID>,
    stops: Vec<StopID>,
    mode: LineMode,
    consist: Vec<RollingStockID>,
    tram_preview: TramPreview<(RouteRevision, Option<LineID>, Vec<StopID>), ()>,
    hover_leg: TramPreview<(RouteRevision, StopID, StopID), Vec<Vec3>>,
    built_legs: Vec<DraftLeg>,
    route_revision: Option<RouteRevision>,
}

impl Default for LineDraft {
    fn default() -> Self {
        Self {
            editing: None,
            stops: Vec::new(),
            mode: LineMode::Bus,
            consist: Vec::new(),
            tram_preview: Default::default(),
            hover_leg: Default::default(),
            built_legs: Vec::new(),
            route_revision: None,
        }
    }
}

impl LineDraft {
    #[cfg(test)]
    pub(super) fn begin_edit(&mut self, line: LineID) {
        self.begin_edit_in_mode(line, LineMode::Bus);
    }

    pub(super) fn begin_edit_in_mode(&mut self, line: LineID, mode: LineMode) {
        self.cancel();
        self.editing = Some(line);
        self.mode = mode;
    }

    pub(super) fn cancel(&mut self) {
        self.editing = None;
        self.stops.clear();
        self.mode = LineMode::Bus;
        self.consist.clear();
        self.tram_preview = Default::default();
        self.hover_leg = Default::default();
        self.built_legs.clear();
        self.route_revision = None;
    }

    pub(super) fn mode(&self) -> LineMode {
        self.mode
    }

    pub(super) fn set_mode(
        &mut self,
        mode: LineMode,
        consist: impl FnOnce() -> Vec<RollingStockID>,
    ) {
        self.cancel();
        self.mode = mode;
        if mode == LineMode::Rail {
            self.consist = consist();
            if self.consist.is_empty() {
                self.consist
                    .push(RollingStockID::new("passenger-emu-front"));
            }
        }
    }

    pub(super) fn editing(&self) -> bool {
        self.editing.is_some()
    }

    pub(super) fn len(&self) -> usize {
        self.stops.len()
    }

    pub(super) fn select_stop(&mut self, stop: StopID) -> Option<WorldCommand> {
        if let Some(command) = self.close_command(stop) {
            return Some(command);
        }
        if self.stops.len() < MAX_STOPS && !self.stops.contains(&stop) {
            self.stops.push(stop);
        }
        None
    }
    fn close_command(&self, stop: StopID) -> Option<WorldCommand> {
        if self.stops.first() != Some(&stop) || self.stops.len() < 2 {
            return None;
        }
        let stops = self.stops.clone();
        Some(match self.editing {
            Some(line) => WorldCommand::TransitEditLine { line, stops },
            None => match self.mode {
                LineMode::Rail => WorldCommand::TransitCreateRailLine {
                    calls: stops,
                    consist: self.consist.clone(),
                    schedule: RailSchedule::default(),
                },
                LineMode::Bus | LineMode::Tram => WorldCommand::TransitCreateLine { stops },
            },
        })
    }
}

pub(super) fn update(
    sim: &Simulation,
    uiworld: &UiWorld,
    draft: &mut LineDraft,
    tram_release: Option<bool>,
) -> Option<String> {
    let transit = sim.read::<Transit>();
    if draft
        .editing
        .is_some_and(|line| !transit.lines.contains_key(line))
        || draft
            .stops
            .iter()
            .any(|stop| !transit.stops.contains_key(*stop))
    {
        draft.cancel();
        return None;
    }

    let input = uiworld.read::<InputMap>();
    let rail = sim.read::<RailTransit>();
    let tram = sim.read::<TramTransit>();
    let tram_draft = draft.mode == LineMode::Tram;
    let map = sim.map();
    let pos = if tram_draft {
        input
            .visible_deck(&map)
            .map(|hit| hit.pos)
            .or(input.unprojected)
    } else {
        input.unprojected
    };
    let hovered = pos.and_then(|pos| {
        if tram_draft {
            tram_stop_at(&transit, &tram, pos)
        } else {
            super::transit_stop::stop_at_where(&transit, pos, |stop| {
                tram.stop_mode(&rail, stop) == draft.mode
            })
        }
    });

    let closing = hovered.and_then(|stop| draft.close_command(stop));
    let colors = simulation::colors();
    let selected = tram_release.unwrap_or_else(|| input.just_act.contains(&InputAction::Select));
    let mut status = None;
    let revision = (map.road_preview_revision(), transit.revision);
    if tram_draft && draft.route_revision != Some(revision) {
        draft.route_revision = Some(revision);
        draft.built_legs.clear();
    }
    let mut next_leg = None;
    if tram_draft {
        let completed = draft.built_legs.len();
        if let Some(pair) = draft.stops.get(completed..completed + 2) {
            if let Some(result) =
                draft
                    .hover_leg
                    .get((revision, pair[0], pair[1]), false, |mut work| {
                        tram_leg_points(&map, &transit, pair[0], pair[1], &mut work)
                    })
            {
                draft.built_legs.push(result.clone());
            }
            status = Some("Updating the tram route…".into());
        } else if let Some((from, to)) = draft
            .stops
            .last()
            .copied()
            .zip(hovered)
            .filter(|(from, to)| from != to)
        {
            next_leg = draft
                .hover_leg
                .get((revision, from, to), false, |mut work| {
                    tram_leg_points(&map, &transit, from, to, &mut work)
                });
            status = match next_leg {
                Some(Ok(_)) => None,
                Some(Err(Rejection::InvalidConnection)) => {
                    Some("No tram track connects these stops in this direction.".into())
                }
                Some(Err(reason)) => Some(
                    crate::gui::notifications::command_message("TransitCreateLine", *reason)
                        .into_owned(),
                ),
                None => Some("Checking the track between stops…".into()),
            };
        }
    }
    let valid = closing.as_ref().is_none_or(|command| {
        if !tram_draft {
            return preview_edit(sim, uiworld, command);
        }
        if status.is_some() {
            return false;
        }
        let key = (revision, draft.editing, draft.stops.clone());
        status = match draft.tram_preview.get(key, selected, |work| {
            command.preview_with_work_limit(sim, work).map(|_| ())
        }) {
            Some(Ok(())) => None,
            Some(Err(reason)) => Some(
                crate::gui::notifications::command_message(command.kind(), *reason).into_owned(),
            ),
            None => Some("Checking the tram loop…".into()),
        };
        status.is_none()
    }) && status.is_none();
    let color = if valid {
        colors.gui_primary
    } else {
        colors.gui_danger
    };
    let mut draw = uiworld.write::<ImmediateDraw>();
    if tram_draft {
        draw_tram_stops(&transit, &tram, &mut draw, hovered, color);
    } else {
        draw_stops(&transit, &mut draw, hovered, color);
    }

    let point = |stop| transit.stops.get(stop).map(|stop| stop.walk_pos.up(1.0));
    let points: Vec<_> = draft.stops.iter().copied().filter_map(point).collect();
    for (index, &pos) in points.iter().enumerate() {
        let color = if index == 0 {
            Color::WHITE
        } else {
            simulation::colors().gui_primary
        };
        draw.stroke_circle(pos, 6.0, 1.5).color(color);
    }
    if tram_draft {
        for leg in draft
            .built_legs
            .iter()
            .chain(next_leg)
            .filter_map(|leg| leg.as_ref().ok())
        {
            if leg.len() >= 2 {
                draw.polyline(
                    leg.iter().map(|p| p.up(0.9)).collect::<Vec<_>>(),
                    2.0,
                    false,
                )
                .color(color);
            }
        }
    } else if points.len() >= 2 {
        draw.polyline(points.clone(), 2.0, false)
            .color(simulation::colors().gui_primary);
    }

    let Some(stop) = hovered else { return status };
    if let (false, Some(&last), Some(next)) = (tram_draft, points.last(), point(stop)) {
        if last.distance2(next) > 0.01 {
            draw.line(last, next, 1.5).color(color.a(0.65));
        }
    }

    if valid && selected {
        let leg = next_leg.cloned();
        let previous_count = draft.stops.len();
        if let Some(command) = draft.select_stop(stop) {
            let mode = draft.mode;
            draft.cancel();
            if tram_draft {
                draft.mode = mode;
            }
            uiworld.commands().push(command);
        } else if draft.stops.len() > previous_count {
            draft.built_legs.extend(leg);
        }
    }
    status
}
#[cfg(test)]
mod tests {
    use super::*;
    use slotmapd::KeyData;

    fn stop(index: u64) -> StopID {
        StopID::from(KeyData::from_ffi((1 << 32) | index))
    }

    #[test]
    fn p3d_line_preserves_click_order_and_closes_at_the_first_stop() {
        let mut draft = LineDraft::default();
        assert!(draft.select_stop(stop(3)).is_none());
        assert!(draft.select_stop(stop(2)).is_none());
        assert!(draft.select_stop(stop(1)).is_none());
        assert!(draft.select_stop(stop(2)).is_none());
        let Some(WorldCommand::TransitCreateLine { stops }) = draft.select_stop(stop(3)) else {
            panic!("clicking the first stop should submit a loop");
        };
        assert_eq!(stops, [stop(3), stop(2), stop(1)]);
    }

    #[test]
    fn p3d_line_cancels_and_requires_two_stops_to_close() {
        let mut draft = LineDraft::default();
        assert!(draft.select_stop(stop(1)).is_none());
        assert!(draft.select_stop(stop(1)).is_none());
        draft.cancel();
        assert!(draft.select_stop(stop(2)).is_none());
        assert!(draft.select_stop(stop(1)).is_none());
        let Some(WorldCommand::TransitCreateLine { stops }) = draft.select_stop(stop(2)) else {
            panic!("the first click after cancel should start a new loop");
        };
        assert_eq!(stops, [stop(2), stop(1)]);
    }

    #[test]
    fn p3d_line_closes_an_edit_against_the_selected_line() {
        let line = LineID::from(KeyData::from_ffi((1 << 32) | 1));
        let mut draft = LineDraft::default();
        draft.begin_edit(line);
        assert!(draft.select_stop(stop(1)).is_none());
        assert!(draft.select_stop(stop(2)).is_none());
        let Some(WorldCommand::TransitEditLine { line: id, stops }) = draft.select_stop(stop(1))
        else {
            panic!("closing an edit should replace the route");
        };
        assert_eq!(id, line);
        assert_eq!(stops, [stop(1), stop(2)]);
    }
}
