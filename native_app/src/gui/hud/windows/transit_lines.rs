use std::collections::BTreeMap;

use goryak::{
    button_primary, button_secondary, error, fixed_spacer, mincolumn, minrow,
    on_secondary_container, outline, textc, titlec, VertScrollSize, Window,
};
use prototypes::Money;
use simulation::economy::TransitStats;
use simulation::map_dynamic::transit::{
    bus_line_statuses, simulation_elapsed_ticks, BusLineStatus, JourneyStats, LineJourneyStats,
    LineMode, PassengerRailLine, RailSchedule, RailTransit, ServiceMode, TramTransit,
};
use simulation::map_dynamic::{LineID, Transit, TransitLine};
use simulation::world_command::WorldCommand;
use simulation::Simulation;
use slotmapd::Key;
use yakui::widgets::{Pad, Slider};
use yakui::{colored_box_container, divider, Color, Vec4};

use crate::uiworld::UiWorld;

#[derive(Default)]
pub(crate) struct PanelState {
    lines: Vec<LineDetails>,
    commands: Vec<WorldCommand>,
    edit: Option<LineID>,
    fleet_edit: FleetEdit,
    /// Trips waiting for a passenger route search, and how long the oldest has.
    waiting: (usize, u64),
}

#[derive(Default)]
struct FleetEdit(Option<(LineID, u8)>);

impl FleetEdit {
    fn target(&self, line: LineID, current: u8) -> u8 {
        self.0
            .filter(|(id, _)| *id == line)
            .map_or(current, |(_, target)| target)
    }

    fn update(
        &mut self,
        line: LineID,
        current: u8,
        value: Option<u8>,
        pointer: &engine::PointerFrame,
    ) -> Option<WorldCommand> {
        use engine::MouseButton::Left;
        if pointer.interrupted {
            self.0 = None;
            return None;
        }
        if pointer.held_buttons.contains(&Left) {
            if let Some(target) = value {
                self.0 = Some((line, target));
            }
            return None;
        }
        let (id, target) = self.0?;
        if id != line {
            return None;
        }
        self.0 = None;
        (pointer.released_buttons.contains(&Left) && target != current)
            .then_some(WorldCommand::TransitSetVehicles { line, n: target })
    }
}

/// What the window shows of a rail line. The line itself also holds the
/// whole loop's route geometry, which a refresh must not copy.
struct RailSummary {
    capacity: usize,
    missed_slots: u64,
    retiring: bool,
    schedule: RailSchedule,
    pattern_revision: u64,
}

impl RailSummary {
    fn of(line: &PassengerRailLine) -> Self {
        Self {
            capacity: line.capacity,
            missed_slots: line.missed_slots,
            retiring: line.is_retiring(),
            schedule: line.schedule,
            pattern_revision: line.pattern_revision,
        }
    }
}

struct LineDetails {
    line: TransitLine,
    mode: LineMode,
    tram_capacity: u64,
    bus_status: Option<BusLineStatus>,
    running: usize,
    boardings: u64,
    journeys: LineJourneyStats,
    rail: Option<RailSummary>,
    rail_aboard: usize,
    rail_full: usize,
}

impl super::GUIWindows {
    // The toolbox has the world context. The window uses its current snapshot
    // and sends player actions back through the same frame's HUD state.
    pub(crate) fn update_transit_lines(
        &self,
        uiworld: &UiWorld,
        sim: &Simulation,
    ) -> Option<LineID> {
        if !crate::session::world_interaction(uiworld) {
            return None;
        }
        let mut state = uiworld.write::<PanelState>();
        if uiworld.can_author() {
            uiworld.commands().extend(state.commands.drain(..));
        }
        let edit = state.edit.take();
        state.lines.clear();
        if self.transit_lines_open {
            let bus_statuses = bus_line_statuses(sim);
            let transit = sim.read::<Transit>();
            let stats = sim.read::<TransitStats>();
            let journeys = sim.read::<JourneyStats>();
            let rail = sim.read::<RailTransit>();
            let tram = sim.read::<TramTransit>();
            let tram_capacity = sim.population_scale().persons(usize::from(ServiceMode::Tram.spec().capacity));
            state.waiting = journeys.pending_metrics(simulation_elapsed_ticks(sim));
            let mut running = BTreeMap::<_, usize>::new();
            let mut rail_loads = BTreeMap::<_, (usize, usize)>::new();
            for (&id, run) in &rail.runs {
                *running.entry(run.line).or_default() += 1;
                let riders = rail.riders(id).count();
                let (aboard, full) = rail_loads.entry(run.line).or_default();
                *aboard += riders;
                *full += usize::from(
                    rail.lines
                        .get(&run.line)
                        .is_some_and(|line| riders >= line.capacity),
                );
            }
            for (&bus, run) in &transit.runs {
                if sim.get(bus).is_some() {
                    *running.entry(run.line).or_default() += 1;
                }
            }
            state.lines.extend(transit.lines.values().map(|line| {
                let mode = transit.line_mode(&tram, &rail, line.id);
                LineDetails {
                    line: line.clone(),
                    mode,
                    tram_capacity,
                    bus_status: bus_statuses.get(&line.id).copied(),
                    running: running.get(&line.id).copied().unwrap_or_default(),
                    boardings: stats.boardings.get(&line.id).copied().unwrap_or_default(),
                    journeys: journeys.line(line.id),
                    rail: rail.lines.get(&line.id).map(RailSummary::of),
                    rail_aboard: rail_loads.get(&line.id).map_or(0, |load| load.0),
                    rail_full: rail_loads.get(&line.id).map_or(0, |load| load.1),
                }
            }));
        }
        edit
    }
}

pub(super) fn transit_lines(uiworld: &UiWorld, opened: &mut bool) {
    let mut state = uiworld.write::<PanelState>();
    let PanelState {
        lines,
        commands,
        edit,
        fleet_edit,
        waiting,
    } = &mut *state;
    let mut start_edit = false;
    let can_author = uiworld.can_author();
    if !*opened
        || !can_author
        || fleet_edit
            .0
            .is_some_and(|(id, _)| !lines.iter().any(|details| details.line.id == id))
    {
        fleet_edit.0 = None;
    }
    let pointer = engine::pointer_frame();
    Window {
        title: "Transit lines".into(),
        pad: Pad::all(14.0),
        radius: 10.0,
        opened,
        child_spacing: 8.0,
    }
    .show(|| {
        if lines.is_empty() {
            textc(on_secondary_container(), "No transit lines");
            return;
        }
        if waiting.0 > 0 {
            let minute = prototypes::TICKS_PER_MINUTE as f64;
            textc(
                on_secondary_container(),
                format!(
                    "{} trips waiting for a route · oldest {:.1} min",
                    waiting.0,
                    waiting.1 as f64 / minute
                ),
            );
        }
        VertScrollSize::Fixed(440.0).show(|| {
            mincolumn(10.0, || {
                for (index, details) in lines.iter().enumerate() {
                    if index != 0 {
                        divider(outline().with_alpha(0.4), 2.0, 1.0);
                    }
                    if render_line(details, commands, fleet_edit, &pointer, can_author) {
                        *edit = Some(details.line.id);
                        start_edit = true;
                    }
                }
            });
        });
    });
    if can_author {
        uiworld.commands().extend(commands.drain(..));
    }
    if start_edit {
        *opened = false;
    }
}

#[cfg(test)]
fn bus_status_text(status: Option<BusLineStatus>, suspended: bool) -> Option<String> {
    road_status_text(status, suspended, "buses")
}

fn road_status_text(status: Option<BusLineStatus>, suspended: bool, fleet: &str) -> Option<String> {
    Some(match status {
        Some(BusLineStatus::Delayed) => "Delayed".into(),
        // Only a countdown that is still running is shown in minutes.
        Some(BusLineStatus::Suspended {
            retry_in_ticks: Some(ticks),
        }) if ticks > 0 => {
            let minutes = ticks.div_ceil(prototypes::TICKS_PER_MINUTE);
            format!("Suspended — retrying in {minutes} min")
        }
        Some(BusLineStatus::Suspended {
            retry_in_ticks: Some(_),
        }) => "Suspended — retrying soon".into(),
        Some(BusLineStatus::WaitingForBuses) => format!("Suspended — waiting for {fleet} to clear"),
        Some(BusLineStatus::TestingRoute) => "Suspended — testing route".into(),
        Some(BusLineStatus::Suspended {
            retry_in_ticks: None,
        }) => "Suspended".into(),
        None if suspended => "Suspended".into(),
        None => return None,
    })
}

fn render_line(
    details: &LineDetails,
    commands: &mut Vec<WorldCommand>,
    fleet_edit: &mut FleetEdit,
    pointer: &engine::PointerFrame,
    can_author: bool,
) -> bool {
    let line = &details.line;
    let color = on_secondary_container();
    let (kind, fleet) = match details.mode {
        LineMode::Bus => ("Bus", "buses"),
        LineMode::Tram => ("Tram", "trams"),
        LineMode::Rail => ("Rail", "trains"),
    };
    minrow(8.0, || {
        let [r, g, b, a] = <[f32; 4]>::from(geom::LinearColor::from(line.color));
        colored_box_container(Color::from_linear(Vec4::new(r, g, b, a)), || {
            fixed_spacer((13.0, 13.0));
        });
        titlec(
            color,
            format!("{kind} line {}", line.id.data().as_ffi() as u32),
        );
    });
    if let Some(status) = road_status_text(details.bus_status, line.suspended, fleet) {
        textc(error(), status);
    }
    textc(
        color,
        format!(
            "{} stops · {} running · {} boardings",
            line.stops.len(),
            details.running,
            details.boardings
        ),
    );
    let rides = &details.journeys;
    if rides.boardings > 0 {
        let minute = prototypes::TICKS_PER_MINUTE as f64;
        let average = rides.wait_ticks as f64 / rides.boardings as f64 / minute;
        let longest = rides.max_wait_ticks as f64 / minute;
        textc(
            color,
            format!(
                "{} transfers · {average:.1} min average wait",
                rides.transfers
            ),
        );
        textc(
            color,
            format!(
                "{longest:.1} min longest wait · {} alightings",
                rides.alightings
            ),
        );
    }
    if let Some(rail) = &details.rail {
        let minute = prototypes::TICKS_PER_MINUTE as f64;
        textc(
            color,
            format!(
                "{} seats per train · {} aboard · {} full",
                rail.capacity, details.rail_aboard, details.rail_full
            ),
        );
        textc(color, format!("{} missed starts", rail.missed_slots));
        if rail.retiring {
            textc(color, "Retiring at the next available platform");
        } else {
            let headway = rail.schedule.headway_ticks;
            textc(
                color,
                format!("Scheduled headway · {:.1} min", headway as f64 / minute),
            );
            let mut slider = Slider::new(headway as f64, 300.0, 6_000.0);
            slider.step = Some(50.0);
            if let Some(value) = slider.show().value.filter(|_| can_author) {
                let headway_ticks = value as u64;
                if headway_ticks != headway {
                    commands.push(WorldCommand::TransitSetRailSchedule {
                        line: line.id,
                        expected_pattern: rail.pattern_revision,
                        schedule: simulation::map_dynamic::transit::RailSchedule {
                            headway_ticks,
                            max_late_ticks: rail.schedule.max_late_ticks.min(headway_ticks - 1),
                            ..rail.schedule
                        },
                    });
                }
            }
        }
    }
    if details.mode == LineMode::Tram {
        let spec = ServiceMode::Tram.spec();
        textc(
            color,
            format!(
                "Capacity {} per tram · {} purchase · {} upkeep/day",
                details.tram_capacity, spec.purchase, spec.upkeep_per_day
            ),
        );
    }
    for row in line
        .stops
        .chunks(8)
        .filter(|_| details.mode != LineMode::Tram)
    {
        let stops = row
            .iter()
            .map(|stop| (stop.data().as_ffi() as u32).to_string())
            .collect::<Vec<_>>()
            .join(" > ");
        textc(color, stops);
    }

    minrow(18.0, || {
        mincolumn(0.0, || {
            let target = fleet_edit.target(line.id, line.target_vehicles);
            textc(color, format!("Target {fleet}  {target}"));
            let mut slider = Slider::new(f64::from(target), 0.0, 10.0);
            slider.step = Some(1.0);
            let value = slider.show().value.map(|value| value as u8);
            if can_author {
                commands.extend(fleet_edit.update(line.id, line.target_vehicles, value, pointer));
            }
        });
        mincolumn(0.0, || {
            textc(color, format!("Fare  {}", line.fare));
            let slider = Slider::new(
                line.fare.cents() as f64,
                0.0,
                Money::new_bucks(10).cents() as f64,
            );
            if let Some(value) = slider.show().value.filter(|_| can_author) {
                let fare = Money::new_cents(value.round() as i64);
                if fare != line.fare {
                    commands.push(WorldCommand::TransitSetFare {
                        line: line.id,
                        fare,
                    });
                }
            }
        });
    });

    let mut edit = false;
    minrow(8.0, || {
        if details.rail.is_none() || details.running == 0 {
            edit = button_primary("Edit route").show().clicked && can_author;
        }
        if button_secondary("Remove line").show().clicked && can_author {
            commands.push(WorldCommand::TransitRemoveLine { line: line.id });
        }
    });
    edit
}

#[cfg(test)]
impl PanelState {
    pub(crate) fn seed_edit(&mut self, line: &TransitLine) {
        self.lines.push(LineDetails {
            line: line.clone(),
            mode: LineMode::Bus,
            tram_capacity: 0,
            bus_status: None,
            running: 0,
            boardings: 0,
            journeys: LineJourneyStats::default(),
            rail: None,
            rail_aboard: 0,
            rail_full: 0,
        });
        self.edit = Some(line.id);
        self.commands.push(WorldCommand::TransitRemoveLine { line: line.id });
    }

    pub(crate) fn is_clear(&self) -> bool {
        self.lines.is_empty() && self.commands.is_empty() && self.edit.is_none()
    }
}

#[cfg(test)]
mod status_tests {
    use super::*;

    #[test]
    fn bus_status_text_never_counts_down_from_zero() {
        let text = |status| bus_status_text(Some(status), true).unwrap();
        let minute = prototypes::TICKS_PER_MINUTE;
        assert_eq!(
            text(BusLineStatus::Suspended {
                retry_in_ticks: Some(0)
            }),
            "Suspended — retrying soon"
        );
        assert_eq!(
            text(BusLineStatus::Suspended {
                retry_in_ticks: Some(minute + 1)
            }),
            "Suspended — retrying in 2 min"
        );
        assert_eq!(
            text(BusLineStatus::WaitingForBuses),
            "Suspended — waiting for buses to clear"
        );
        assert_eq!(bus_status_text(None, false), None);
        assert_eq!(bus_status_text(None, true).as_deref(), Some("Suspended"));
    }
}

#[cfg(test)]
#[test]
fn tram_ui_fleet_slider_commits_only_the_released_target() {
    use engine::MouseButton::Left;
    let id = LineID::null();
    let mut slider = FleetEdit::default();
    let mut pointer = engine::PointerFrame::default();
    pointer.held_buttons.insert(Left);
    assert!(slider.update(id, 1, Some(9), &pointer).is_none());
    assert_eq!(slider.target(id, 1), 9);
    assert!(slider.update(id, 1, Some(1), &pointer).is_none());
    pointer.held_buttons.clear();
    pointer.released_buttons.insert(Left);
    assert!(slider.update(id, 1, None, &pointer).is_none());
    pointer.released_buttons.clear();
    pointer.held_buttons.insert(Left);
    assert!(slider.update(id, 1, Some(3), &pointer).is_none());
    pointer.held_buttons.clear();
    pointer.released_buttons.insert(Left);
    assert!(
        matches!(slider.update(id, 1, None, &pointer), Some(WorldCommand::TransitSetVehicles { line, n: 3 }) if line == id)
    );
    assert!(slider.update(id, 1, None, &pointer).is_none());
}
