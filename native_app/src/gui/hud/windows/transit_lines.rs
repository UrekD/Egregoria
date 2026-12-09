use std::cell::Cell;
use std::collections::BTreeMap;
use std::rc::Rc;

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
use yakui::widget::{LayoutContext, Widget};
use yakui::widgets::{List, Pad, Slider};
use yakui::{
    colored_box_container, constrained, divider, draggable, Color, Constraints, MainAxisAlignment,
    MainAxisSize, Vec2, Vec4,
};

use crate::uiworld::UiWorld;

/// Content size of the window: wide enough for a line's longest row and tall enough for
/// a few lines at 1280×720. It is fixed, so counters changing never resize the window.
const DEFAULT_SIZE: Vec2 = Vec2::new(560.0, 520.0);
const MIN_SIZE: Vec2 = Vec2::new(420.0, 300.0);
/// Layout clamps the window to the viewport; this only bounds the stored value.
const MAX_SIZE: Vec2 = Vec2::new(2400.0, 1600.0);
/// Window padding, title and divider around the body. Measured, rounded up.
const CHROME: Vec2 = Vec2::new(32.0, 60.0);
/// The window is centered, so equal margins keep it clear of the top HUD and time controls
/// above and the toolbar and shelf below. The sides only keep the grip off the edge.
const MARGIN: Vec2 = Vec2::new(16.0, 100.0);
/// The body never gets smaller than this, even in a tiny viewport.
const FLOOR_SIZE: Vec2 = Vec2::new(240.0, 160.0);
const GRIP: f32 = 16.0;
const STATUS_ROW: f32 = 24.0;
const BODY_SPACING: f32 = 8.0;

pub(crate) struct PanelState {
    lines: Vec<LineDetails>,
    commands: Vec<WorldCommand>,
    edit: Option<LineID>,
    fleet_edit: FleetEdit,
    /// Trips waiting for a passenger route search, and how long the oldest has.
    waiting: (usize, u64),
    /// Content size the player chose; kept while the app runs.
    size: Vec2,
    /// `size` when the current resize drag started.
    resize_from: Option<Vec2>,
    /// Viewport seen by the last layout; zero until the first frame.
    viewport: Rc<Cell<Vec2>>,
}

/// The body size to show: `size` kept inside the viewport minus the window chrome and
/// margins, so the window never covers the HUD and the grip stays on screen.
fn fit_body(size: Vec2, viewport: Vec2) -> Vec2 {
    let size = size.max(MIN_SIZE).min(MAX_SIZE);
    if viewport == Vec2::ZERO {
        return size;
    }
    let room = (viewport - CHROME - MARGIN * 2.0).max(FLOOR_SIZE);
    size.min(room)
}

/// Records the viewport size during layout, for the next frame's body size.
#[derive(Debug)]
struct ViewportProbe {
    seen: Option<Rc<Cell<Vec2>>>,
}

impl Widget for ViewportProbe {
    type Props<'a> = Rc<Cell<Vec2>>;
    type Response = ();

    fn new() -> Self {
        Self { seen: None }
    }

    fn update(&mut self, props: Self::Props<'_>) -> Self::Response {
        self.seen = Some(props);
    }

    fn layout(&self, ctx: LayoutContext<'_>, _: Constraints) -> Vec2 {
        if let Some(seen) = &self.seen {
            seen.set(ctx.layout.viewport().size());
        }
        Vec2::ZERO
    }
}

impl Default for PanelState {
    fn default() -> Self {
        Self {
            lines: Vec::new(),
            commands: Vec::new(),
            edit: None,
            fleet_edit: FleetEdit::default(),
            waiting: (0, 0),
            size: DEFAULT_SIZE,
            resize_from: None,
            viewport: Rc::new(Cell::new(Vec2::ZERO)),
        }
    }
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
    yakui::util::widget::<ViewportProbe>(state.viewport.clone());
    let viewport = state.viewport.get();
    let PanelState {
        lines,
        commands,
        edit,
        fleet_edit,
        waiting,
        size,
        resize_from,
        ..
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
        // The window is centered and sized by its content, so any content-driven size
        // change moves it. A tight body keeps it still; the lists scroll instead.
        let body = fit_body(*size, viewport);
        constrained(Constraints::tight(body), || {
            mincolumn(BODY_SPACING, || {
                // Always one row, so a trip appearing or clearing does not shift the list.
                let status = if lines.is_empty() {
                    "No transit lines".to_string()
                } else if waiting.0 > 0 {
                    let minute = prototypes::TICKS_PER_MINUTE as f64;
                    format!(
                        "{} trips waiting for a route · oldest {:.1} min",
                        waiting.0,
                        waiting.1 as f64 / minute
                    )
                } else {
                    "No trips waiting for a route".to_string()
                };
                textc(on_secondary_container(), status);
                let list = body.y - STATUS_ROW - GRIP - 2.0 * BODY_SPACING;
                VertScrollSize::Exact(list).show(|| {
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
                let mut strip = List::row();
                strip.main_axis_size = MainAxisSize::Max;
                strip.main_axis_alignment = MainAxisAlignment::End;
                strip.show(|| {
                    let grip = draggable(|| {
                        colored_box_container(outline().with_alpha(0.8), || {
                            fixed_spacer((GRIP, GRIP));
                        });
                    });
                    match grip.dragging {
                        // The window grows around its center, so the corner moves half as far
                        // as the size: double the drag to keep the grip under the pointer.
                        Some(drag) => {
                            let from = *resize_from.get_or_insert(body);
                            *size = fit_body(from + (drag.current - drag.start) * 2.0, viewport);
                        }
                        None => *resize_from = None,
                    }
                });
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
mod ux1516_tests {
    use super::*;
    use simulation::map_dynamic::StopID;
    use yakui::event::Event;
    use yakui::input::MouseButton;
    use yakui::{Rect, WidgetId, Yakui};

    fn line(stops: usize) -> LineDetails {
        LineDetails {
            line: TransitLine {
                id: LineID::default(),
                stops: vec![StopID::default(); stops],
                target_vehicles: 3,
                fare: Money::new_cents(150),
                color: Default::default(),
                suspended: false,
            },
            mode: LineMode::Bus,
            tram_capacity: 0,
            bus_status: None,
            running: 0,
            boardings: 0,
            journeys: LineJourneyStats::default(),
            rail: None,
            rail_aboard: 0,
            rail_full: 0,
        }
    }

    fn with_size(rect: &Rect, size: Vec2) -> bool {
        (rect.size() - size).abs().max_element() < 0.5
    }

    fn find(ui: &Yakui, id: WidgetId, size: Vec2, out: &mut Vec<Rect>) {
        let rect = ui.layout_dom().get(id).unwrap().rect;
        if with_size(&rect, size) {
            out.push(rect);
        }
        for &child in &ui.dom().get(id).unwrap().children {
            find(ui, child, size, out);
        }
    }

    fn frame(ui: &mut Yakui, uiw: &UiWorld, size: Vec2) -> Option<Rect> {
        let mut opened = true;
        ui.start();
        transit_lines(uiw, &mut opened);
        ui.finish();
        let mut found = Vec::new();
        find(ui, ui.dom().root(), size, &mut found);
        found.first().copied()
    }

    const HD: Vec2 = Vec2::new(1280.0, 720.0);
    const BIG: Vec2 = Vec2::new(1920.0, 1080.0);
    const SMALL: Vec2 = Vec2::new(1024.0, 576.0);

    fn fixture(viewport: Vec2) -> (UiWorld, Yakui) {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let mut ui = Yakui::new();
        ui.set_surface_size(viewport);
        ui.set_unscaled_viewport(Rect::from_pos_size(Vec2::ZERO, viewport));
        let uiw = UiWorld::with_defaults();
        // The viewport is learned during layout, as it is while the window is closed.
        ui.start();
        transit_lines(&uiw, &mut false);
        ui.finish();
        assert_eq!(uiw.read::<PanelState>().viewport.get(), viewport);
        (uiw, ui)
    }

    #[test]
    fn ux1516_window_keeps_its_size_while_content_changes() {
        let (uiw, mut ui) = fixture(HD);
        let mut seen = Vec::new();
        for (lines, stops, waiting, boardings) in [
            (0, 0, 0, 0),
            (1, 2, 0, 3),
            (8, 8, 12, 99_999),
            (3, 20, 1, 7),
            (0, 0, 0, 0),
            (2, 4, 400, 1),
        ] {
            {
                let mut state = uiw.write::<PanelState>();
                state.lines = (0..lines)
                    .map(|_| {
                        let mut details = line(stops);
                        details.boardings = boardings;
                        details
                    })
                    .collect();
                state.waiting = (waiting, 12_345);
            }
            seen.push(
                frame(&mut ui, &uiw, fit_body(DEFAULT_SIZE, HD)).expect("the body keeps its size"),
            );
        }
        assert!(seen.windows(2).all(|pair| pair[0] == pair[1]), "{seen:?}");
        let viewport = Rect::from_pos_size(Vec2::ZERO, Vec2::new(1280.0, 720.0));
        assert!(viewport.contains_point(seen[0].pos()) && viewport.contains_point(seen[0].max()));
    }

    #[test]
    fn ux1516_dragging_the_grip_resizes_and_the_size_persists() {
        let (uiw, mut ui) = fixture(BIG);
        uiw.write::<PanelState>().lines = vec![line(3)];
        let body = frame(&mut ui, &uiw, fit_body(DEFAULT_SIZE, BIG)).unwrap();
        let mut grips = Vec::new();
        find(&ui, ui.dom().root(), Vec2::splat(GRIP), &mut grips);
        let grip = grips.last().copied().expect("resize grip");
        assert!(
            body.contains_point(grip.pos() + grip.size() * 0.5),
            "{body:?} {grips:?}"
        );

        let step = |ui: &mut Yakui| {
            let size = fit_body(uiw.read::<PanelState>().size, BIG);
            frame(ui, &uiw, size);
        };
        let drag = |ui: &mut Yakui, from: Vec2, to: Vec2| {
            ui.handle_event(Event::CursorMoved(Some(from)));
            step(ui);
            ui.handle_event(Event::MouseButtonChanged {
                button: MouseButton::One,
                down: true,
            });
            step(ui);
            ui.handle_event(Event::CursorMoved(Some(to)));
            step(ui);
            step(ui);
            ui.handle_event(Event::MouseButtonChanged {
                button: MouseButton::One,
                down: false,
            });
            step(ui);
        };
        let at = grip.pos() + grip.size() * 0.5;
        drag(&mut ui, at, at + Vec2::new(30.0, 20.0));
        let grown = uiw.read::<PanelState>().size;
        assert!(
            grown.x > DEFAULT_SIZE.x && grown.y > DEFAULT_SIZE.y,
            "{grown:?}"
        );
        assert!(uiw.read::<PanelState>().resize_from.is_none());

        // Content shrinking afterwards never shrinks the window.
        uiw.write::<PanelState>().lines.clear();
        assert!(frame(&mut ui, &uiw, fit_body(grown, BIG)).is_some());
        assert_eq!(uiw.read::<PanelState>().size, grown);

        // The drag stops at the minimum.
        let mut grips = Vec::new();
        find(&ui, ui.dom().root(), Vec2::splat(GRIP), &mut grips);
        let at = grips.last().unwrap().pos() + Vec2::splat(GRIP * 0.5);
        drag(&mut ui, at, at - Vec2::new(5000.0, 5000.0));
        assert_eq!(uiw.read::<PanelState>().size, MIN_SIZE);
    }

    /// The window is centered, so its half size must leave the margins free.
    fn assert_clear_of_hud(viewport: Vec2, body: Rect) {
        let free = viewport * 0.5 - (body.size() + CHROME) * 0.5;
        assert!(
            free.x >= MARGIN.x - 1.0 && free.y >= MARGIN.y - 1.0,
            "{viewport:?} {body:?}"
        );
    }

    #[test]
    fn ux1516_default_and_stored_sizes_stay_clear_of_the_hud_in_small_viewports() {
        for viewport in [SMALL, HD] {
            let (uiw, mut ui) = fixture(viewport);
            uiw.write::<PanelState>().lines = vec![line(3)];
            let body = frame(&mut ui, &uiw, fit_body(DEFAULT_SIZE, viewport)).unwrap();
            assert_clear_of_hud(viewport, body);

            // A stored size from a larger window or a huge drag is clamped too.
            uiw.write::<PanelState>().size = MAX_SIZE;
            let body = frame(&mut ui, &uiw, fit_body(MAX_SIZE, viewport)).unwrap();
            assert_clear_of_hud(viewport, body);
            assert!(body.size().y < MAX_SIZE.y);

            // The grip is inside the body, so it is always on screen and reachable.
            let mut grips = Vec::new();
            find(&ui, ui.dom().root(), Vec2::splat(GRIP), &mut grips);
            let grip = grips.last().copied().expect("resize grip");
            assert!(
                body.contains_point(grip.pos()) && body.contains_point(grip.max()),
                "{viewport:?} {body:?} {grip:?}"
            );
        }
    }

    #[test]
    fn ux1516_dragging_past_the_viewport_keeps_the_grip_on_screen_and_shrinkable() {
        let (uiw, mut ui) = fixture(SMALL);
        uiw.write::<PanelState>().lines = vec![line(3)];
        let fitted = |uiw: &UiWorld| fit_body(uiw.read::<PanelState>().size, SMALL);
        frame(&mut ui, &uiw, fitted(&uiw)).unwrap();
        let mut grips = Vec::new();
        find(&ui, ui.dom().root(), Vec2::splat(GRIP), &mut grips);
        let at = grips.last().unwrap().pos() + Vec2::splat(GRIP * 0.5);
        let step = |ui: &mut Yakui| {
            frame(ui, &uiw, fitted(&uiw));
        };
        ui.handle_event(Event::CursorMoved(Some(at)));
        step(&mut ui);
        ui.handle_event(Event::MouseButtonChanged {
            button: MouseButton::One,
            down: true,
        });
        step(&mut ui);
        ui.handle_event(Event::CursorMoved(Some(at + Vec2::new(200.0, 30.0))));
        step(&mut ui);
        step(&mut ui);
        ui.handle_event(Event::MouseButtonChanged {
            button: MouseButton::One,
            down: false,
        });
        step(&mut ui);
        // The stored size never exceeds what fits, so the next shrink drag starts at the grip.
        let stored = uiw.read::<PanelState>().size;
        assert_eq!(stored, fit_body(stored, SMALL), "{stored:?}");
        let body = frame(&mut ui, &uiw, fitted(&uiw)).unwrap();
        assert_clear_of_hud(SMALL, body);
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
