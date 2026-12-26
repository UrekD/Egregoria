use crate::gui::district::{self, display_name, DistrictTool, PALETTE};
use crate::gui::notifications::command_message;
use crate::gui::zoning::zone_name;
use crate::session::{self, SessionState};
use crate::uiworld::UiWorld;
use goryak::{
    button_primary, button_secondary, error, fixed_spacer, mincolumn, minrow, on_primary_container,
    outline, selectable_label_primary, text_edit, textc, tooltip, VertScrollSize, Window,
};
use simulation::economy::{Budget, Government};
use simulation::map::districts::{
    District, DistrictID, DistrictState, Districts, Policy, MAX_TAX_DELTA,
};
use simulation::map::ZoneKind;
use simulation::world_command::WorldCommand;
use simulation::Simulation;
use yakui::widgets::{Pad, Slider, State, StateWidget};
use yakui::{colored_box_container, Color};

const DISTRICTS_PER_PAGE: usize = 4;
const EDIT_CONFLICT: &str = "Conflicting district edits were reset to the current values";

#[derive(Default)]
pub(crate) struct DistrictWindow {
    pub(crate) open: bool,
    pub(crate) tool: DistrictTool,
    generation: u64,
    page_start: Option<DistrictID>,
    creating: Option<Identity>,
    pending: Option<Edit>,
}

struct Identity {
    name: String,
    color: u8,
}

struct NameInputVersion {
    generation: u64,
    district: Option<DistrictID>,
    revision: u64,
    live_name: String,
}

impl NameInputVersion {
    fn accepts(&self, current: &Self) -> bool {
        self.generation == current.generation
            && self.district == current.district
            && (self.revision == current.revision || self.live_name == current.live_name)
    }
}

struct Edit {
    identity: Identity,
    tax_delta_permille: [i16; 4],
    baseline: District,
    revision: u64,
}

impl Edit {
    fn new(district: &District, revision: u64) -> Self {
        Self {
            identity: district.into(),
            tax_delta_permille: district.policy.tax_delta_permille,
            baseline: district.clone(),
            revision,
        }
    }

    fn reconcile(&mut self, district: &District, revision: u64) -> bool {
        if self.revision == revision {
            return false;
        }
        self.revision = revision;
        if self.baseline == *district {
            return false;
        }
        let mut conflict =
            follow_live(&mut self.identity.name, &self.baseline.name, &district.name);
        conflict |= follow_live(
            &mut self.identity.color,
            &self.baseline.color,
            &district.color,
        );
        for ((draft, old), live) in self
            .tax_delta_permille
            .iter_mut()
            .zip(&self.baseline.policy.tax_delta_permille)
            .zip(&district.policy.tax_delta_permille)
        {
            conflict |= follow_live(draft, old, live);
        }
        self.baseline.clone_from(district);
        conflict
    }

    fn identity_command(&self, id: DistrictID, district: &District) -> Option<WorldCommand> {
        (self.identity.name != district.name || self.identity.color != district.color).then(|| {
            WorldCommand::DistrictEdit {
                id,
                name: self.identity.name.clone(),
                color: self.identity.color,
            }
        })
    }

    fn policy_command(&self, id: DistrictID, district: &District) -> Option<WorldCommand> {
        (self.tax_delta_permille != district.policy.tax_delta_permille).then_some(
            WorldCommand::DistrictSetPolicy {
                id,
                policy: Policy {
                    tax_delta_permille: self.tax_delta_permille,
                    ..district.policy
                },
            },
        )
    }
}

fn follow_live<T: Clone + PartialEq>(draft: &mut T, previous: &T, live: &T) -> bool {
    if previous == live {
        return false;
    }
    let conflict = draft != previous && draft != live;
    draft.clone_from(live);
    conflict
}

impl From<&District> for Identity {
    fn from(district: &District) -> Self {
        Self {
            name: district.name.clone(),
            color: district.color,
        }
    }
}

impl DistrictWindow {
    pub(crate) fn refresh(&mut self, uiw: &UiWorld, districts: &Districts) {
        let generation = uiw.read::<SessionState>().generation;
        if self.generation != generation {
            *self = Self {
                generation,
                open: self.open,
                ..Self::default()
            };
        }
        if let Err(reason) = self.tool.revalidate(districts) {
            self.pending = None;
            session::notify(uiw, command_message("DistrictPaint", reason).into_owned());
        } else if let (Some(id), Some(edit)) = (self.tool.selected, self.pending.as_mut()) {
            if edit.reconcile(&districts.defs[&id], districts.revision) {
                session::notify(uiw, EDIT_CONFLICT);
            }
        }
    }

    pub(super) fn render(&mut self, uiw: &UiWorld, sim: &Simulation) {
        if !self.open {
            return;
        }
        let districts = sim.read::<Districts>();
        self.refresh(uiw, &districts);
        let Self {
            open,
            tool,
            page_start,
            creating,
            pending,
            ..
        } = self;

        Window {
            title: "Districts".into(),
            pad: Pad::all(14.0),
            radius: 10.0,
            opened: open,
            child_spacing: 8.0,
        }
        .show(|| {
            if districts.defs.is_empty() {
                *page_start = None;
                textc(on_primary_container(), "No districts");
            } else {
                let mut rows = district_rows(&districts, *page_start).peekable();
                let first = *rows.peek().unwrap().0;
                let previous = districts
                    .defs
                    .range(..first)
                    .rev()
                    .take(DISTRICTS_PER_PAGE)
                    .last()
                    .map(|(&id, _)| id);
                VertScrollSize::Fixed(168.0).show(|| {
                    mincolumn(4.0, || {
                        for (&id, district) in rows.by_ref().take(DISTRICTS_PER_PAGE) {
                            let cells = districts
                                .cells_by_district
                                .get(&id)
                                .map_or(0, |cells| cells.len());
                            let name = display_name(id, &district.name);
                            if district.state == DistrictState::Removing {
                                textc(
                                    outline(),
                                    format!("{name} · Removing · {cells} cells remaining"),
                                );
                                continue;
                            }
                            minrow(6.0, || {
                                color_chip(district::swatch(district.color), 12.0);
                                if selectable_label_primary(tool.selected == Some(id), &name)
                                    .clicked
                                {
                                    if tool.selected != Some(id) {
                                        tool.select(id);
                                        *pending = Some(Edit::new(district, districts.revision));
                                    }
                                    *creating = None;
                                }
                                let paid = districts.last_tax_receipts(id);
                                textc(
                                    on_primary_container(),
                                    format!("{cells} cells · {paid} last hour"),
                                );
                            });
                        }
                    });
                });
                let next = rows.next().map(|(&id, _)| id);
                if previous.is_some() || next.is_some() {
                    minrow(6.0, || {
                        if let Some(id) = previous {
                            if button_secondary("Previous").show().clicked {
                                *page_start = Some(id);
                            }
                        }
                        if let Some(id) = next {
                            if button_secondary("Next").show().clicked {
                                *page_start = Some(id);
                            }
                        }
                    });
                }
            }

            if creating.is_none() && button_secondary("New district").show().clicked {
                *creating = Some(Identity {
                    name: "New district".into(),
                    color: (districts.defs.len() % PALETTE.len()) as u8,
                });
            }
            if let Some(identity) = creating {
                name_input(uiw, &mut identity.name, None);
                color_palette(&mut identity.color);
                let mut close = false;
                minrow(6.0, || {
                    close = quoted_button(
                        uiw,
                        sim,
                        "Create",
                        WorldCommand::DistrictCreate {
                            name: identity.name.clone(),
                            color: identity.color,
                        },
                    );
                    close |= button_secondary("Cancel").show().clicked;
                });
                if close {
                    *creating = None;
                }
            } else if let Some(id) = tool.selected {
                let district = &districts.defs[&id];
                let edit = pending.get_or_insert_with(|| Edit::new(district, districts.revision));
                edit_form(uiw, sim, id, district, edit);
            }
        });
    }
}

fn district_rows(
    districts: &Districts,
    first: Option<DistrictID>,
) -> impl Iterator<Item = (&DistrictID, &District)> {
    let mut first = first.unwrap_or(DistrictID(0));
    let defs = &districts.defs;
    if defs.last_key_value().is_some_and(|(&last, _)| last < first) {
        first = *defs.keys().rev().take(DISTRICTS_PER_PAGE).last().unwrap();
    }
    // The extra entry gives the first ID of the next page without walking past it.
    defs.range(first..).take(DISTRICTS_PER_PAGE + 1)
}

fn color_chip(color: Color, size: f32) {
    colored_box_container(color, || {
        fixed_spacer((size, size));
    });
}

fn name_input(uiw: &UiWorld, name: &mut String, definition: Option<(DistrictID, u64, &str)>) {
    let (district, revision, live_name) = definition
        .map_or((None, 0, ""), |(id, revision, name)| {
            (Some(id), revision, name)
        });
    let current = NameInputVersion {
        generation: uiw.read::<SessionState>().generation,
        district,
        revision,
        live_name: live_name.to_owned(),
    };
    let mut response = name.clone();
    // Keep the version with the textbox so buffered input is checked against the
    // definition that was visible when Yakui received it.
    let version = yakui::util::widget_children::<StateWidget<Option<NameInputVersion>>, _>(
        || {
            text_edit(238.0, &mut response, "District name");
        },
        State::new(|| None),
    );
    let accept = version
        .borrow()
        .as_ref()
        .is_some_and(|previous| previous.accepts(&current));
    version.set(Some(current));
    if response != *name {
        if accept {
            *name = response;
        } else {
            session::notify(uiw, EDIT_CONFLICT);
        }
    }
}

fn color_palette(color: &mut u8) {
    for (row_index, row) in PALETTE.chunks(8).enumerate() {
        minrow(4.0, || {
            for (column, &(label, swatch)) in row.iter().enumerate() {
                let index = (row_index * 8 + column) as u8;
                let selected = *color == index;
                let mut button = button_secondary(if selected { "*" } else { " " });
                button.style.fill = swatch;
                button.style.text.color = Color::BLACK;
                button.hover_style.fill = swatch.adjust(1.2);
                button.hover_style.text.color = Color::BLACK;
                button.down_style.fill = swatch.adjust(1.3);
                button.down_style.text.color = Color::BLACK;
                if tooltip(label, || button.show()).clicked {
                    *color = index;
                }
            }
        });
    }
}

fn edit_form(
    uiw: &UiWorld,
    sim: &Simulation,
    id: DistrictID,
    district: &District,
    edit: &mut Edit,
) {
    name_input(
        uiw,
        &mut edit.identity.name,
        Some((id, edit.revision, &edit.baseline.name)),
    );
    color_palette(&mut edit.identity.color);
    if let Some(command) = edit.identity_command(id, district) {
        quoted_button(uiw, sim, "Save name and color", command);
    }

    let receipts = sim.read::<Districts>().last_tax_receipts(id);
    textc(
        on_primary_container(),
        format!("Taxes collected last hour · {receipts}"),
    );
    textc(on_primary_container(), "Local tax adjustments");
    let budget = sim.read::<Budget>();
    for (zone, delta) in ZoneKind::TAXABLE
        .into_iter()
        .zip(&mut edit.tax_delta_permille)
    {
        let limit = f64::from(MAX_TAX_DELTA);
        let mut slider = Slider::new(f64::from(*delta), -limit, limit);
        slider.step = Some(1.0);
        minrow(8.0, || {
            if let Some(value) = slider.show().value {
                *delta = value as i16;
            }
            let rate = (i32::from(budget.tax_rate(zone)) + i32::from(*delta))
                .clamp(0, i32::from(MAX_TAX_DELTA));
            textc(
                on_primary_container(),
                format!(
                    "{} {:+.1} pp ({:.1}% effective)",
                    zone_name(zone),
                    f32::from(*delta) / 10.0,
                    f64::from(rate) / 10.0
                ),
            );
        });
    }
    if let Some(command) = edit.policy_command(id, district) {
        quoted_button(uiw, sim, "Apply taxes", command);
    }
    minrow(6.0, || {
        if button_secondary("Reset").show().clicked {
            *edit = Edit::new(district, edit.revision);
        }
        quoted_button(uiw, sim, "Remove", WorldCommand::DistrictRemove { id });
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::uiworld::SaveLoadState;
    use yakui::event::Event;
    use yakui::input::{KeyCode, MouseButton};
    use yakui::{Rect, Vec2, WidgetId, Yakui};

    fn fixture() -> (UiWorld, Simulation, DistrictWindow, DistrictID) {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let uiw = UiWorld::with_defaults();
        let sim = Simulation::new_authored_flat(1, 0).unwrap();
        let id = DistrictID(3);
        let district = District {
            name: "Riverside".into(),
            color: 2,
            policy: Policy::default(),
            state: DistrictState::Active,
        };
        let mut panel = DistrictWindow {
            pending: Some(Edit::new(&district, 0)),
            ..DistrictWindow::default()
        };
        panel.tool.select(id);
        sim.write::<Districts>().defs.insert(id, district);
        (uiw, sim, panel, id)
    }

    #[test]
    fn p10_7a_untouched_editor_follows_live_identity_and_taxes() {
        let (uiw, sim, mut panel, id) = fixture();
        let mut districts = sim.write::<Districts>();
        let live = districts.defs.get_mut(&id).unwrap();
        live.name = "Riverside North".into();
        live.color = 5;
        live.policy.tax_delta_permille[0] = 80;
        districts.revision += 1;
        panel.refresh(&uiw, &districts);

        let edit = panel.pending.as_ref().unwrap();
        let live = &districts.defs[&id];
        assert_eq!(edit.identity.name, "Riverside North");
        assert_eq!(edit.identity.color, 5);
        assert_eq!(edit.tax_delta_permille[0], 80);
        assert!(edit.identity_command(id, live).is_none());
        assert!(edit.policy_command(id, live).is_none());
        assert!(uiw.read::<SaveLoadState>().notice.is_none());
    }

    #[test]
    fn p10_7a_editor_keeps_independent_changes_and_reports_conflicts() {
        let (uiw, sim, mut panel, id) = fixture();
        let edit = panel.pending.as_mut().unwrap();
        edit.identity.name = "Local name".into();
        edit.identity.color = 7;
        edit.tax_delta_permille[..2].copy_from_slice(&[50, 20]);

        let mut districts = sim.write::<Districts>();
        let live = districts.defs.get_mut(&id).unwrap();
        live.name = "Riverside North".into();
        live.policy.tax_delta_permille = [80, 0, 40, 0];
        districts.revision += 1;
        panel.refresh(&uiw, &districts);

        let edit = panel.pending.as_ref().unwrap();
        let live = &districts.defs[&id];
        assert!(matches!(edit.identity_command(id, live),
            Some(WorldCommand::DistrictEdit { name, color: 7, .. }) if name == "Riverside North"));
        assert!(matches!(edit.policy_command(id, live),
            Some(WorldCommand::DistrictSetPolicy { policy, .. })
                if policy.tax_delta_permille == [80, 20, 40, 0]));
        assert!(uiw.read::<SaveLoadState>().notice.is_some());
    }

    #[test]
    fn p10_7a_buffered_name_edit_does_not_override_a_live_rename() {
        fn textbox(ui: &Yakui, id: WidgetId) -> Option<WidgetId> {
            let node = ui.dom().get(id).unwrap();
            if node.widget.is::<yakui::widgets::TextBoxWidget>() {
                return Some(id);
            }
            node.children.iter().find_map(|&child| textbox(ui, child))
        }

        let (uiw, sim, mut panel, id) = fixture();
        let mut ui = Yakui::new();
        let viewport = Vec2::new(340.0, 360.0);
        ui.set_surface_size(viewport);
        ui.set_unscaled_viewport(Rect::from_pos_size(Vec2::ZERO, viewport));
        let render = |ui: &mut Yakui, panel: &mut DistrictWindow| {
            let districts = sim.read::<Districts>();
            panel.refresh(&uiw, &districts);
            ui.start();
            mincolumn(8.0, || {
                edit_form(
                    &uiw,
                    &sim,
                    id,
                    &districts.defs[&id],
                    panel.pending.as_mut().unwrap(),
                );
            });
            ui.finish();
            ui.paint();
        };
        render(&mut ui, &mut panel);
        let textbox = textbox(&ui, ui.dom().root()).unwrap();
        let rect = ui.layout_dom().get(textbox).unwrap().rect;
        ui.handle_event(Event::CursorMoved(Some(rect.pos() + rect.size() * 0.5)));
        for down in [true, false] {
            ui.handle_event(Event::MouseButtonChanged {
                button: MouseButton::One,
                down,
            });
        }
        assert!(ui.handle_event(Event::TextInput('X')));
        {
            let mut districts = sim.write::<Districts>();
            districts.defs.get_mut(&id).unwrap().name = "Riverside North".into();
            districts.revision += 1;
        }
        render(&mut ui, &mut panel);

        {
            let districts = sim.read::<Districts>();
            let edit = panel.pending.as_ref().unwrap();
            assert_eq!(edit.identity.name, "Riverside North");
            assert!(edit.identity_command(id, &districts.defs[&id]).is_none());
            assert_eq!(
                uiw.read::<SaveLoadState>()
                    .notice
                    .as_ref()
                    .map(|(_, text)| text.as_str()),
                Some(EDIT_CONFLICT)
            );
        }
        assert!(uiw.commands().is_empty());

        assert!(ui.handle_event(Event::KeyChanged {
            key: KeyCode::End,
            down: true,
        }));
        assert!(ui.handle_event(Event::TextInput('Y')));
        {
            let mut districts = sim.write::<Districts>();
            districts.defs.get_mut(&id).unwrap().color = 7;
            districts.revision += 1;
        }
        render(&mut ui, &mut panel);
        let districts = sim.read::<Districts>();
        let edit = panel.pending.as_ref().unwrap();
        assert!(matches!(edit.identity_command(id, &districts.defs[&id]),
            Some(WorldCommand::DistrictEdit { name, color: 7, .. }) if name == "Riverside NorthY"));
    }

    #[test]
    fn p10_7a_district_rows_are_bounded_and_in_id_order() {
        let (_, sim, _, id) = fixture();
        let mut districts = sim.write::<Districts>();
        let definition = districts.defs[&id].clone();
        for id in (4..500).rev().map(|n| DistrictID(n * 2)) {
            districts.defs.insert(id, definition.clone());
        }
        let first = DistrictID(400);
        let rows: Vec<_> = district_rows(&districts, Some(first))
            .map(|(&id, _)| id)
            .collect();
        assert!(rows.len() <= 6, "built {} rows for one page", rows.len());
        assert_eq!(rows.first(), Some(&first));
        assert!(rows.windows(2).all(|ids| ids[0] < ids[1]));
    }

    #[test]
    fn p10_7a_saving_color_emits_a_single_district_edit() {
        let (uiw, sim, mut panel, id) = fixture();
        let edit = panel.pending.as_mut().unwrap();
        edit.identity.color = 7;
        let districts = sim.read::<Districts>();
        let live = &districts.defs[&id];
        let mut ui = Yakui::new();
        let viewport = Vec2::new(320.0, 160.0);
        ui.set_surface_size(viewport);
        ui.set_unscaled_viewport(Rect::from_pos_size(Vec2::ZERO, viewport));
        let render = |ui: &mut Yakui| {
            ui.start();
            let command = edit.identity_command(id, live).unwrap();
            quoted_button(&uiw, &sim, "Save name and color", command);
            ui.finish();
            ui.paint();
        };
        render(&mut ui);
        let button = ui.dom().get(ui.dom().root()).unwrap().children[0];
        let rect = ui.layout_dom().get(button).unwrap().rect;
        ui.handle_event(Event::CursorMoved(Some(rect.pos() + rect.size() * 0.5)));
        for down in [true, false] {
            ui.handle_event(Event::MouseButtonChanged {
                button: MouseButton::One,
                down,
            });
            render(&mut ui);
        }
        render(&mut ui);
        assert!(matches!(uiw.commands().as_ref(),
            [WorldCommand::DistrictEdit { id: target, name, color: 7 }]
                if *target == id && name == "Riverside"));
    }
}

fn quoted_button(uiw: &UiWorld, sim: &Simulation, action: &str, command: WorldCommand) -> bool {
    match Government::quote_district_edit(&command, sim) {
        Ok(cost) => {
            if let Err(reason) = district::affordability(cost, sim.read::<Government>().money) {
                textc(
                    error(),
                    format!(
                        "{action} {cost} · {}",
                        command_message(command.kind(), reason)
                    ),
                );
            } else {
                let mut button = button_primary(format!("{action} {cost}"));
                let authoring = uiw.can_author();
                if !authoring {
                    button.style.fill = outline();
                    button.hover_style = button.style.clone();
                    button.down_style = button.style.clone();
                }
                if button.show().clicked && authoring {
                    uiw.commands().push(command);
                    return true;
                }
            }
        }
        Err(reason) => {
            textc(
                error(),
                command_message(command.kind(), reason).into_owned(),
            );
        }
    }
    false
}
