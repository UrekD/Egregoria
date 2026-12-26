use yakui::widgets::List;
use yakui::{
    column, image, reflow, Alignment, CrossAxisAlignment, Dim2, MainAxisAlignment, Pivot, Vec2,
};

use goryak::{
    button_primary, button_secondary, minrow, on_secondary_container, padxy, primary_image_button,
    textc,
};
use simulation::map::{LightPolicy, RoundaboutPolicy};
use simulation::Simulation;

use crate::gui::hud::toolbox;
use crate::gui::hud::toolbox::select_triangle;
use crate::gui::roadeditor::RoadEditorResource;
use crate::gui::textures::UiTextures;
use crate::uiworld::UiWorld;

pub fn roadedit_properties(uiw: &UiWorld, sim: &Simulation) {
    let state = &mut *uiw.write::<RoadEditorResource>();
    let Some(ref mut v) = state.inspect else {
        padxy(12.0, 8.0, || {
            textc(
                on_secondary_container(),
                "Click a junction to inspect directed turns and edit junction rules (Experimental).",
            );
        });
        return;
    };

    padxy(0.0, 10.0, || {
        let mut l = List::row();
        l.main_axis_alignment = MainAxisAlignment::Center;
        l.cross_axis_alignment = CrossAxisAlignment::Center;
        l.item_spacing = 10.0;
        l.show(|| {
            let texs = uiw.read::<UiTextures>();

            let light_policy_choices = &[
                (LightPolicy::NoLights, "No lights", "roadedit_no_light"),
                (LightPolicy::Lights, "Traffic lights", "roadedit_light"),
                (LightPolicy::StopSigns, "Stop signs", "roadedit_stop_sign"),
                (LightPolicy::Auto, "Auto", "roadedit_auto"),
            ];

            for (policy, label, icon) in light_policy_choices {
                column(|| {
                    let enabled = v.light_policy == *policy;
                    if primary_image_button(texs.get(icon), Vec2::new(64.0, 64.0), enabled, *label)
                        .clicked
                    {
                        v.light_policy = *policy;
                        state.dirty = true;
                    }

                    if enabled {
                        select_triangle(uiw);
                    }
                });
            }

            let mut has_roundabout = v.turn_policy.roundabout.is_some();

            let turn_policies = [
                (
                    &mut v.turn_policy.left_turns,
                    "Left turns",
                    "roadedit_left_turn",
                ),
                (
                    &mut v.turn_policy.back_turns,
                    "Back turns",
                    "roadedit_back_turn",
                ),
                (
                    &mut v.turn_policy.crosswalks,
                    "Crosswalks",
                    "roadedit_crosswalk",
                ),
                (&mut has_roundabout, "Roundabout", "roadedit_roundabout"),
            ];

            for (enabled, label, icon) in turn_policies {
                column(|| {
                    if primary_image_button(texs.get(icon), Vec2::new(64.0, 64.0), *enabled, label)
                        .clicked
                    {
                        *enabled = !*enabled;
                        state.dirty = true;
                    }

                    if !*enabled {
                        reflow(
                            Alignment::TOP_LEFT,
                            Pivot::TOP_LEFT,
                            Dim2::pixels(0.0, 0.0),
                            || {
                                image(texs.get("roadedit_forbidden"), Vec2::new(64.0, 64.0));
                            },
                        );
                    }
                });
            }

            // A ring is only as small as the roads that meet at it allow.
            let arms = sim
                .map()
                .get(v.id)
                .map_or(0, |junction| junction.roads.len());
            let minimum = RoundaboutPolicy::min_radius(arms);
            if has_roundabout != v.turn_policy.roundabout.is_some() {
                v.turn_policy.roundabout = if has_roundabout {
                    let default = RoundaboutPolicy::default();
                    Some(RoundaboutPolicy {
                        radius: minimum
                            .unwrap_or(default.radius),
                    })
                } else {
                    None
                };
                state.dirty = true;
            }

            if let Some(ref mut roundabout) = v.turn_policy.roundabout {
                state.dirty |= toolbox::updown_value(&mut roundabout.radius, 2.0, "m");
                roundabout.radius = roundabout.radius.clamp(
                    minimum.unwrap_or(RoundaboutPolicy::MAX_RADIUS),
                    RoundaboutPolicy::MAX_RADIUS,
                );
                textc(
                    on_secondary_container(),
                    match minimum {
                        Some(minimum) => format!("At least {minimum:.0} m for {arms} roads"),
                        None => format!("No radius fits {arms} roads"),
                    },
                );
            }
        });
    });
    if let Some(placement) = &state.placement {
        padxy(12.0, 6.0, || {
            minrow(8.0, || {
                let message = match placement {
                    Ok(preview) => {
                        let radius = preview.junction_placement.as_ref().and_then(|placement| {
                            placement
                                .topology
                                .junctions
                                .iter()
                                .find(|j| j.existing == Some(v.id))
                                .and_then(|j| j.roundabout_radius)
                        });
                        if preview
                            .junction_placement
                            .as_ref()
                            .is_some_and(|placement| placement.topology.limited)
                        {
                            "Some construction effects could not be previewed".into()
                        } else {
                            radius.map_or_else(
                                || "Ordinary junction · No construction charge".into(),
                                |r| {
                                    format!(
                                        "Roundabout · {r:.1} m radius · {}",
                                        crate::gui::notifications::placement_clearance_message(
                                            &preview.clearance,
                                            preview.cost,
                                        )
                                    )
                                },
                            )
                        }
                    }
                    Err(reason) => crate::gui::notifications::command_message(
                        if v.turn_policy.roundabout.is_some() {
                            "MapConvertRoundabout"
                        } else {
                            "MapUpdateIntersectionPolicy"
                        },
                        *reason,
                    )
                    .into_owned(),
                };
                let clears_buildings = placement
                    .as_ref()
                    .is_ok_and(|p| !p.clearance.buildings.is_empty());
                let color = if clears_buildings || placement.is_err() {
                    goryak::error()
                } else {
                    on_secondary_container()
                };
                textc(color, message);
                if (placement.is_ok()
                    || matches!(
                        placement,
                        Err(simulation::world_command::Rejection::WaterWorkLimit)
                    ))
                    && button_primary(if clears_buildings {
                        "Confirm demolition and apply"
                    } else {
                        "Apply"
                    })
                    .show()
                    .clicked
                {
                    state.confirm_placement = true;
                }
                if button_secondary("Cancel").show().clicked {
                    state.cancel_placement = true;
                }
            });
        });
    }
}
