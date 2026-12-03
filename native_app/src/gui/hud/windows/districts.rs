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
use yakui::widgets::{Pad, Slider};
use yakui::{colored_box_container, Color};

#[derive(Default)]
pub(crate) struct DistrictWindow {
    pub(crate) open: bool,
    pub(crate) tool: DistrictTool,
    generation: u64,
    creating: Option<Identity>,
    pending: Option<Edit>,
}

struct Identity {
    name: String,
    color: u8,
}

struct Edit {
    identity: Identity,
    policy: Policy,
}

impl From<&District> for Identity {
    fn from(district: &District) -> Self {
        Self {
            name: district.name.clone(),
            color: district.color,
        }
    }
}

impl From<&District> for Edit {
    fn from(district: &District) -> Self {
        Self {
            identity: district.into(),
            policy: district.policy,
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
        }
    }

    pub(super) fn render(&mut self, uiw: &UiWorld, sim: &Simulation) {
        if !district::available() {
            self.open = false;
            return;
        }
        if !self.open {
            return;
        }
        let districts = sim.read::<Districts>();
        self.refresh(uiw, &districts);
        let Self {
            open,
            tool,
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
                textc(on_primary_container(), "No districts");
            } else {
                VertScrollSize::Fixed(152.0).show(|| {
                    mincolumn(4.0, || {
                        for (&id, district) in &districts.defs {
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
                                        *pending = Some(district.into());
                                    }
                                    *creating = None;
                                }
                                textc(on_primary_container(), format!("{cells} cells"));
                            });
                        }
                    });
                });
            }

            if creating.is_none() && button_secondary("New district").show().clicked {
                *creating = Some(Identity {
                    name: "New district".into(),
                    color: 0,
                });
            }
            if let Some(identity) = creating {
                identity_form(identity);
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
                let edit = pending.get_or_insert_with(|| district.into());
                edit_form(uiw, sim, id, district, edit);
            }
        });
    }
}

fn color_chip(color: Color, size: f32) {
    colored_box_container(color, || {
        fixed_spacer((size, size));
    });
}

fn identity_form(identity: &mut Identity) {
    text_edit(238.0, &mut identity.name, "District name");
    for (row_index, row) in PALETTE.chunks(8).enumerate() {
        minrow(4.0, || {
            for (column, &(label, color)) in row.iter().enumerate() {
                let index = (row_index * 8 + column) as u8;
                let selected = identity.color == index;
                let mut button = button_secondary(if selected { "*" } else { " " });
                button.style.fill = color;
                button.style.text.color = Color::BLACK;
                button.hover_style.fill = color.adjust(1.2);
                button.hover_style.text.color = Color::BLACK;
                button.down_style.fill = color.adjust(1.3);
                button.down_style.text.color = Color::BLACK;
                if tooltip(label, || button.show()).clicked {
                    identity.color = index;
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
    identity_form(&mut edit.identity);
    if edit.identity.name != district.name || edit.identity.color != district.color {
        quoted_button(
            uiw,
            sim,
            "Save name and color",
            WorldCommand::DistrictEdit {
                id,
                name: edit.identity.name.clone(),
                color: edit.identity.color,
            },
        );
    }

    textc(on_primary_container(), "Local tax adjustments");
    let budget = sim.read::<Budget>();
    for (zone, delta) in ZoneKind::TAXABLE
        .into_iter()
        .zip(&mut edit.policy.tax_delta_permille)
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
    if edit.policy != district.policy {
        quoted_button(
            uiw,
            sim,
            "Apply taxes",
            WorldCommand::DistrictSetPolicy {
                id,
                policy: edit.policy,
            },
        );
    }
    minrow(6.0, || {
        if button_secondary("Reset").show().clicked {
            *edit = district.into();
        }
        quoted_button(uiw, sim, "Remove", WorldCommand::DistrictRemove { id });
    });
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
