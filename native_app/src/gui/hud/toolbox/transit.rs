use goryak::{button_secondary, mincolumn, minrow, on_secondary_container, padxy, textc, tooltip};
use simulation::map_dynamic::transit::{tram_enabled, LineMode, RailTransit, TramTransit};
use simulation::map_dynamic::{Transit, TransitLine};
use simulation::Simulation;

use crate::gui::road_options::TramClick;
use crate::gui::{GuiState, Tool};
use crate::inputmap::InputMap;
use crate::uiworld::UiWorld;

#[path = "../../tools/transit_line.rs"]
mod transit_line;
#[path = "../../tools/transit_stop.rs"]
mod transit_stop;

pub(crate) fn tram_line_name(transit: &Transit, line: &TransitLine) -> String {
    line.stops
        .first()
        .and_then(|&id| transit.stops.get(id))
        .map_or_else(
            || "Tram line".into(),
            |stop| format!("Tram line · {:.0}, {:.0}", stop.walk_pos.x, stop.walk_pos.y),
        )
}

pub(crate) struct TransitTools {
    line: transit_line::LineDraft,
    remove_stops: bool,
    stop_mode: LineMode,
    platform_length: f64,
    tram_click: TramClick<(Tool, bool)>,
    tram_stop: transit_stop::TramStopTool,
    status: Option<String>,
}

impl Default for TransitTools {
    fn default() -> Self {
        Self {
            line: Default::default(),
            remove_stops: false,
            stop_mode: LineMode::Bus,
            platform_length: 45.0,
            tram_click: Default::default(),
            tram_stop: Default::default(),
            status: None,
        }
    }
}

impl TransitTools {
    /// Drop the line draft and go back to adding stops.
    pub(super) fn reset(&mut self) {
        self.line.cancel();
        self.remove_stops = false;
        self.stop_mode = LineMode::Bus;
        self.tram_click = TramClick::default();
        self.tram_stop = Default::default();
        self.status = None;
    }
}

pub(super) fn update_lines(uiworld: &UiWorld, sim: &Simulation) {
    if let Some(line) = uiworld
        .read::<GuiState>()
        .windows
        .update_transit_lines(uiworld, sim)
    {
        let mode = sim.read::<Transit>().line_mode(
            &sim.read::<TramTransit>(),
            &sim.read::<RailTransit>(),
            line,
        );
        uiworld
            .write::<TransitTools>()
            .line
            .begin_edit_in_mode(line, mode);
        *uiworld.write::<Tool>() = Tool::TransitLine;
    }
}

pub(super) fn properties(uiworld: &UiWorld, tool: Tool) {
    let mut state = uiworld.write::<TransitTools>();
    let modes = [
        (LineMode::Bus, "Bus stop", "Bus line"),
        (LineMode::Tram, "Tram stop", "Tram line"),
        (LineMode::Rail, "Rail platform", "Rail line"),
    ];
    padxy(12.0, 8.0, || {
        mincolumn(4.0, || {
            if tool == Tool::TransitStop {
                minrow(8.0, || {
                    let old = state.stop_mode;
                    if tram_enabled() {
                        for (mode, stop, _) in modes {
                            if goryak::selectable_label_primary(old == mode, stop).clicked {
                                state.stop_mode = mode;
                            }
                        }
                    } else if button_secondary(if old == LineMode::Rail {
                        "Bus stop"
                    } else {
                        "Rail platform"
                    })
                    .show()
                    .clicked
                    {
                        state.stop_mode = other_stock_mode(old);
                    }
                    if old != state.stop_mode {
                        state.remove_stops = false;
                        state.tram_click = TramClick::default();
                        state.status = None;
                    }
                    if state.stop_mode == LineMode::Rail {
                        let length = state.platform_length;
                        textc(
                            on_secondary_container(),
                            format!("Platform length · {length:.0} m"),
                        );
                        let mut slider = yakui::widgets::Slider::new(length, 45.0, 250.0);
                        slider.step = Some(1.0);
                        if let Some(value) = slider.show().value {
                            state.platform_length = value;
                        }
                    }
                });
            }
            minrow(10.0, || {
                if tool == Tool::TransitStop {
                    let hint = if state.remove_stops {
                        "Click a stop to remove it."
                    } else {
                        match state.stop_mode {
                            LineMode::Rail => "Click a track beside a passenger station.",
                            LineMode::Tram => {
                                "Choose a tram track beside a sidewalk, away from junctions."
                            }
                            LineMode::Bus => "Click a lane beside a sidewalk, away from junctions.",
                        }
                    };
                    textc(on_secondary_container(), hint);
                    if tooltip("Switch between adding and removing stops", || {
                        button_secondary(if state.remove_stops {
                            "Add stops"
                        } else {
                            "Remove stops"
                        })
                        .show()
                    })
                    .clicked
                    {
                        state.remove_stops = !state.remove_stops;
                        state.tram_click = TramClick::default();
                        state.status = None;
                    }
                } else {
                    if !state.line.editing() {
                        let old = state.line.mode();
                        let mut selected = old;
                        if tram_enabled() {
                            for (mode, _, line) in modes {
                                if goryak::selectable_label_primary(old == mode, line).clicked {
                                    selected = mode;
                                }
                            }
                        } else if button_secondary(if old == LineMode::Rail {
                            "New bus line"
                        } else {
                            "New rail line"
                        })
                        .show()
                        .clicked
                        {
                            selected = other_stock_mode(old);
                        }
                        if selected != old {
                            state.line.set_mode(selected, || {
                                uiworld
                                    .read::<crate::gui::addtrain::TrainSpawnResource>()
                                    .wagons
                                    .clone()
                            });
                            state.tram_click = TramClick::default();
                            state.status = None;
                        }
                    }
                    let action = if state.line.editing() {
                        "Edit loop"
                    } else {
                        "New loop"
                    };
                    textc(
                        on_secondary_container(),
                        format!("{action} · {} of 30 stops", state.line.len()),
                    );
                    textc(
                        on_secondary_container(),
                        "Click stops in order. Click the first to close.",
                    );
                }
                if tooltip("Leave the transit tool", || {
                    button_secondary("Cancel").show()
                })
                .clicked
                {
                    *uiworld.write::<Tool>() = Tool::Hand;
                }
            });
            if let Some(message) = &state.status {
                let color = if message.ends_with('…') {
                    on_secondary_container()
                } else {
                    goryak::error()
                };
                textc(color, message.clone());
            }
        });
    });
}

fn other_stock_mode(mode: LineMode) -> LineMode {
    if mode == LineMode::Rail {
        LineMode::Bus
    } else {
        LineMode::Rail
    }
}

pub(crate) fn update_tool(uiworld: &UiWorld, sim: &Simulation) {
    let mut state = uiworld.write::<TransitTools>();
    let state = &mut *state;
    let tool = *uiworld.read::<Tool>();
    if tool != Tool::TransitLine {
        state.line.cancel();
    }
    if tool != Tool::TransitStop {
        state.remove_stops = false;
    }
    let tram = tram_enabled()
        && match tool {
            Tool::TransitStop => state.stop_mode == LineMode::Tram,
            Tool::TransitLine => state.line.mode() == LineMode::Tram,
            _ => false,
        };
    if tram {
        let input = uiworld.read::<InputMap>();
        let Some(released) = state
            .tram_click
            .released((tool, state.remove_stops), &input)
        else {
            return;
        };
        drop(input);
        state.status = match tool {
            Tool::TransitStop => state
                .tram_stop
                .update(sim, uiworld, state.remove_stops, released),
            Tool::TransitLine => {
                transit_line::update(sim, uiworld, &mut state.line, Some(released))
            }
            _ => unreachable!(),
        };
        return;
    }
    state.tram_click = TramClick::default();
    state.status = None;
    match tool {
        Tool::TransitStop if state.stop_mode == LineMode::Rail && !state.remove_stops => {
            transit_stop::update_rail(sim, uiworld, state.platform_length.max(45.0) as f32)
        }
        Tool::TransitStop => transit_stop::update(sim, uiworld, state.remove_stops),
        Tool::TransitLine => {
            transit_line::update(sim, uiworld, &mut state.line, None);
        }
        _ => {}
    }
}

#[cfg(test)]
impl TransitTools {
    pub(crate) fn seed_draft(
        &mut self,
        line: simulation::map_dynamic::LineID,
        stops: &[simulation::map_dynamic::StopID],
    ) {
        self.line.begin_edit(line);
        for &stop in stops {
            assert!(self.line.select_stop(stop).is_none());
        }
        self.remove_stops = true;
    }

    pub(crate) fn draft_is_clear(&self) -> bool {
        !self.line.editing() && self.line.len() == 0 && !self.remove_stops
    }
}
