use crate::map::{Intersection, LaneID, Lanes, Roads, TrafficControl, TrafficLightSchedule};
use egui_inspect::{egui, egui::Ui, Inspect, InspectArgs};
use prototypes::SECONDS_PER_REALTIME_SECOND;
use serde::{Deserialize, Serialize};

#[derive(Debug, Default, Copy, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum LightPolicy {
    NoLights,
    StopSigns,
    Lights,
    #[default]
    Auto,
}

impl LightPolicy {
    pub(crate) fn resolve(self, incoming_groups: usize, left_turns: bool) -> Self {
        match self {
            Self::Auto if incoming_groups <= 2 => Self::NoLights,
            Self::Auto if incoming_groups == 3 || !left_turns => Self::StopSigns,
            Self::Auto => Self::Lights,
            explicit => explicit,
        }
    }

    fn incoming_signal_lane(kind: crate::map::LaneKind) -> bool {
        kind.needs_light() || kind.is_tram()
    }

    pub(super) fn resolve_at(self, inter: &Intersection, roads: &Roads) -> Self {
        if super::traffic_control::tram_requires_lights(inter, roads) {
            return Self::Lights;
        }
        let groups = inter
            .roads
            .iter()
            .filter(|&&id| {
                roads.get(id).is_some_and(|road| {
                    road.incoming_lanes_to(inter.id)
                        .iter()
                        .any(|&(_, kind)| Self::incoming_signal_lane(kind))
                })
            })
            .count();
        self.resolve(groups, inter.turn_policy.left_turns)
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::NoLights => "No lights",
            Self::StopSigns => "Stop signs",
            Self::Lights => "Lights",
            Self::Auto => "Auto",
        }
    }

    pub fn apply(self, inter: &Intersection, lanes: &mut Lanes, roads: &Roads) {
        let in_road_lanes: Vec<Vec<LaneID>> = inter
            .roads
            .iter()
            .map(|&x| {
                roads
                    .get(x)
                    .into_iter()
                    .flat_map(|r| {
                        r.incoming_lanes_to(inter.id)
                            .iter()
                            .filter(|(_, kind)| Self::incoming_signal_lane(*kind))
                            .map(|&(id, _)| id)
                    })
                    .collect::<Vec<_>>()
            })
            .filter(|v| !v.is_empty())
            .collect();

        for incoming_lanes in &in_road_lanes {
            for &lane in incoming_lanes {
                unwrap_cont!(lanes.get_mut(lane)).control = TrafficControl::Always;
            }
        }

        match self.resolve_at(inter, roads) {
            LightPolicy::NoLights => {}
            LightPolicy::StopSigns => {
                Self::stop_signs(in_road_lanes, lanes);
            }
            LightPolicy::Lights => {
                Self::lights(in_road_lanes, inter, lanes);
            }
            LightPolicy::Auto => unreachable!("resolved junction light policy"),
        }
    }

    pub fn is_stop_signs(&self) -> bool {
        matches!(self, LightPolicy::StopSigns)
    }

    fn stop_signs(in_road_lanes: Vec<Vec<LaneID>>, lanes: &mut Lanes) {
        for incoming_lanes in in_road_lanes {
            for lane in incoming_lanes {
                unwrap_cont!(lanes.get_mut(lane)).control = TrafficControl::StopSign;
            }
        }
    }

    fn lights(in_road_lanes: Vec<Vec<LaneID>>, inter: &Intersection, lanes: &mut Lanes) {
        let n_cycles = ((in_road_lanes.len() + 1) / 2) as u16;
        let (cycle, orange) = if in_road_lanes.iter().flatten().any(|id| lanes[*id].kind.is_tram()) {
            // Leave time in the fifteen-minute drain window for a second
            // green when a conflicting mover is already in the sweep.
            (10, 3)
        } else {
            (14, 4)
        };
        let cycle_size = cycle * SECONDS_PER_REALTIME_SECOND as u16;
        let orange_length = orange * SECONDS_PER_REALTIME_SECOND as u16;

        let total_length = cycle_size * n_cycles;

        let inter_offset =
            (common::rand::rand(inter.id.as_ffi() as f32) * total_length as f32) as u16;

        for (i, incoming_lanes) in in_road_lanes.into_iter().enumerate() {
            let i = i as u16;
            let light = TrafficControl::Light(TrafficLightSchedule::from_basic(
                cycle_size - orange_length,
                orange_length,
                total_length - cycle_size,
                cycle_size * (i % n_cycles) + inter_offset,
            ));

            for lane in incoming_lanes {
                unwrap_cont!(lanes.get_mut(lane)).control = light;
            }
        }
    }
}

impl Inspect<LightPolicy> for LightPolicy {
    fn render(data: &LightPolicy, label: &'static str, ui: &mut Ui, _: &InspectArgs) {
        if label.is_empty() {
            ui.label(data.label());
        } else {
            ui.label(format!("{label}: {}", data.label()));
        }
    }

    fn render_mut(
        data: &mut LightPolicy,
        label: &'static str,
        ui: &mut Ui,
        _: &InspectArgs,
    ) -> bool {
        let policies = [Self::NoLights, Self::StopSigns, Self::Lights, Self::Auto];
        let mut index = policies.iter().position(|policy| policy == data).unwrap();
        let changed = egui::ComboBox::from_label(label)
            .show_index(ui, &mut index, policies.len(), |i| policies[i].label())
            .changed();
        if changed {
            *data = policies[index];
        }

        changed
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn light_policy_read_only_inspector_renders_every_policy() {
        let policies = [
            LightPolicy::NoLights,
            LightPolicy::StopSigns,
            LightPolicy::Lights,
            LightPolicy::Auto,
        ];
        let before = policies;
        let output = egui::Context::default().run(egui::RawInput::default(), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                for policy in &policies {
                    LightPolicy::render(policy, "", ui, &InspectArgs::default());
                }
            });
        });

        let labels: Vec<_> = output
            .shapes
            .iter()
            .filter_map(|shape| match &shape.shape {
                egui::Shape::Text(text) => Some(text.galley.text()),
                _ => None,
            })
            .collect();
        assert_eq!(labels, ["No lights", "Stop signs", "Lights", "Auto"]);
        assert_eq!(policies, before);
    }
}
