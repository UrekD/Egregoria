use geom::{Color, Vec3};
use prototypes::RollingStockID;
use simulation::map::{Map, TramPreviewGraph};
use simulation::map_dynamic::transit::{LineMode, RailSchedule, RailTransit, TramTransit};
use simulation::map_dynamic::{LineID, StopID, Transit};
use simulation::world_command::{Rejection, WorldCommand};
use simulation::Simulation;

use crate::gui::overlays::land_tiles::preview_edit;
use crate::gui::road_options::{
    released_target, with_tram_route_work, TramLeg, TramPreview, TramPreviewWorker, TramRevision,
    TransitStatus,
};
use crate::inputmap::{InputAction, InputMap};
use crate::rendering::immediate::ImmediateDraw;
use crate::uiworld::UiWorld;

use super::transit_stop::{draw_stops, draw_tram_stops, tram_stop_at};

const MAX_STOPS: usize = 30;
#[derive(Default)]
struct DraftLeg {
    pair: Option<(StopID, StopID)>,
    work: Option<TramLeg>,
    result: Option<Result<Vec<Vec3>, Rejection>>,
}

impl DraftLeg {
    fn advance(
        &mut self,
        map: &Map,
        transit: &Transit,
        graph: &mut TramPreviewGraph,
        pair: (StopID, StopID),
    ) {
        if self.pair != Some(pair) {
            *self = Self {
                pair: Some(pair),
                ..Self::default()
            };
            match TramLeg::new(map, transit, pair.0, pair.1) {
                Ok(work) => self.work = Some(work),
                Err(reason) => self.result = Some(Err(reason)),
            }
        }
        if let Some(leg) = &mut self.work {
            self.result = with_tram_route_work(|work| leg.advance(map, graph, work));
            if self.result.is_some() {
                self.work = None;
            }
        }
    }
}

pub(super) struct LineDraft {
    editing: Option<LineID>,
    stops: Vec<StopID>,
    mode: LineMode,
    consist: Vec<RollingStockID>,
    tram_preview: TramPreview<(Option<LineID>, Vec<StopID>), ()>,
    hover_leg: DraftLeg,
    built_legs: Vec<Result<Vec<Vec3>, Rejection>>,
    graph: TramPreviewGraph,
    route_revision: Option<TramRevision>,
    released_stop: Option<(TramRevision, StopID)>,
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
            graph: Default::default(),
            route_revision: None,
            released_stop: None,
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
        self.graph = Default::default();
        self.route_revision = None;
        self.released_stop = None;
    }

    pub(super) fn has_selection(&self) -> bool {
        self.released_stop.is_some()
    }

    pub(super) fn interrupt_selection(&mut self) {
        self.released_stop = None;
    }

    pub(super) fn mode(&self) -> LineMode {
        self.mode
    }

    pub(super) fn set_mode(&mut self, mode: LineMode, uiworld: &UiWorld) {
        self.cancel();
        self.mode = mode;
        if mode == LineMode::Rail {
            self.consist = uiworld
                .read::<crate::gui::addtrain::TrainSpawnResource>()
                .wagons
                .clone();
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
) -> Option<TransitStatus> {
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
    let map = sim.map();
    let tram_draft = draft.mode == LineMode::Tram;
    let accepts = |stop| tram.stop_mode(&rail, stop) == draft.mode;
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
            super::transit_stop::stop_at_where(&transit, pos, accepts)
        }
    });
    let revision = (map.road_preview_revision(), transit.revision);
    let (target, selected) = if tram_draft {
        if draft.route_revision != Some(revision) {
            draft.route_revision = Some(revision);
            draft.built_legs.clear();
            draft.hover_leg = Default::default();
            draft.graph = Default::default();
        }
        released_target(
            &mut draft.released_stop,
            revision,
            hovered,
            tram_release.unwrap_or(false),
        )
    } else {
        (hovered, input.just_act.contains(&InputAction::Select))
    };
    let closing = target.and_then(|stop| draft.close_command(stop));
    let mut status = None;
    let mut next_leg = None;
    let mut valid = true;
    if tram_draft {
        use TransitStatus::{Pending, Refused};
        let complete = draft.built_legs.len();
        if let Some(pair) = draft.stops.get(complete..complete + 2) {
            draft
                .hover_leg
                .advance(&map, &transit, &mut draft.graph, (pair[0], pair[1]));
            if let Some(result) = draft.hover_leg.result.take() {
                draft.built_legs.push(result);
                draft.hover_leg = Default::default();
            }
            status = Some(Pending("Updating the tram route…"));
        } else if let Some((from, to)) = draft
            .stops
            .last()
            .copied()
            .zip(target)
            .filter(|(from, to)| from != to)
        {
            draft
                .hover_leg
                .advance(&map, &transit, &mut draft.graph, (from, to));
            next_leg = draft.hover_leg.result.as_ref();
            status = match next_leg {
                Some(Ok(_)) => None,
                Some(Err(Rejection::InvalidConnection)) => Some(Refused(
                    "No tram track connects these stops in this direction.".into(),
                )),
                Some(Err(reason)) => Some(Refused(
                    crate::gui::notifications::command_message("TransitCreateLine", *reason)
                        .into_owned(),
                )),
                None => Some(Pending("Checking the track between stops…")),
            };
        }
        if status.is_none() {
            if let Some(reason) = draft.built_legs.iter().find_map(|leg| leg.as_ref().err()) {
                status = Some(Refused(
                    crate::gui::notifications::command_message("TransitCreateLine", *reason)
                        .into_owned(),
                ));
            } else if let Some(command) = &closing {
                let worker = uiworld.try_read::<TramPreviewWorker>();
                let request = command.clone();
                let key = (draft.editing, draft.stops.clone());
                status = match draft.tram_preview.get(
                    worker.as_deref(),
                    revision,
                    key,
                    selected,
                    move |sim| request.preview(sim).map(|_| ()),
                ) {
                    Some(Ok(())) => None,
                    Some(Err(reason)) => Some(Refused(
                        crate::gui::notifications::command_message(command.kind(), *reason)
                            .into_owned(),
                    )),
                    None => Some(Pending("Checking the tram loop…")),
                };
            }
        }
        if !matches!(status, Some(Pending(_))) {
            draft.released_stop = None;
        }
        valid = status.is_none();
    } else if let Some(command) = &closing {
        valid = preview_edit(sim, uiworld, command);
    }

    let colors = simulation::colors();
    let color = match &status {
        Some(TransitStatus::Pending(_)) => colors.gui_primary.a(0.65),
        _ if valid => colors.gui_primary,
        _ => colors.gui_danger,
    };
    let mut draw = uiworld.write::<ImmediateDraw>();
    if tram_draft {
        draw_tram_stops(&transit, &tram, &mut draw, target, color);
    } else {
        draw_stops(&transit, &mut draw, target, color, accepts);
    }
    let point = |stop| transit.stops.get(stop).map(|stop| stop.walk_pos.up(1.0));
    let points: Vec<_> = draft.stops.iter().copied().filter_map(point).collect();
    for (index, &pos) in points.iter().enumerate() {
        draw.stroke_circle(pos, 6.0, 1.5).color(if index == 0 {
            Color::WHITE
        } else {
            colors.gui_primary
        });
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
    } else {
        if let (Some(&last), Some(next)) = (points.last(), target.and_then(point)) {
            if last.distance2(next) > 0.01 {
                draw.line(last, next, 1.5).color(color.a(0.65));
            }
        }
        if points.len() >= 2 {
            draw.polyline(points, 2.0, false).color(colors.gui_primary);
        }
    }

    if let Some(stop) = target.filter(|_| valid && selected) {
        let previous_count = draft.stops.len();
        if let Some(command) = draft.select_stop(stop) {
            let mode = draft.mode;
            draft.cancel();
            if tram_draft {
                draft.mode = mode;
            }
            uiworld.commands().push(command);
        } else if tram_draft && draft.stops.len() > previous_count {
            draft.built_legs.extend(draft.hover_leg.result.take());
            draft.hover_leg = Default::default();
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
    fn rail_line_uses_train_picker_after_tool_update_and_defaults_when_empty() {
        use super::super::TransitTools;
        use crate::gui::addtrain::TrainSpawnResource;
        use crate::gui::{run_ui_systems, toolbox::select_mode, PotentialCommands, ToolMode};
        use crate::rendering::OrbitCamera;

        crate::init::ensure_test_env();
        let sim = Simulation::new(false);
        let mut uiw = UiWorld::with_defaults();
        let camera = geom::Camera::new(geom::vec3(4000.0, 4000.0, 25.0), 1280.0, 720.0);
        uiw.insert(camera);
        uiw.insert(OrbitCamera::from_camera(camera));

        select_mode(&uiw, ToolMode::Trains);
        let mut selected = vec![RollingStockID::new("passenger-wagon"); 12];
        selected[0] = RollingStockID::new("locomotive");
        {
            let mut picker = uiw.write::<TrainSpawnResource>();
            picker.wagons.clone_from(&selected);
            picker.calculate();
        }
        uiw.write::<PotentialCommands>()
            .set(WorldCommand::SpawnTrain {
                wagons: selected.clone(),
                lane: Default::default(),
                dist: 0.0,
            });

        let new_line = || {
            select_mode(&uiw, ToolMode::BusLine);
            // The rail button only appears on a later frame of the line tool.
            run_ui_systems(&sim, &uiw);
            assert!(uiw.read::<PotentialCommands>().0.is_empty());
            assert!(uiw.commands().is_empty());
            let mut tools = uiw.write::<TransitTools>();
            tools.line.set_mode(LineMode::Rail, &uiw);
            assert!(tools.line.select_stop(stop(1)).is_none());
            assert!(tools.line.select_stop(stop(2)).is_none());
            let Some(WorldCommand::TransitCreateRailLine { calls, consist, .. }) =
                tools.line.select_stop(stop(1))
            else {
                panic!("closing the loop should create a passenger line");
            };
            assert_eq!(calls, [stop(1), stop(2)]);
            consist
        };
        assert_eq!(new_line(), selected);

        select_mode(&uiw, ToolMode::BusStop);
        run_ui_systems(&sim, &uiw);
        assert!(uiw.read::<TrainSpawnResource>().wagons.is_empty());
        assert_eq!(new_line(), [RollingStockID::new("passenger-emu-front")]);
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
