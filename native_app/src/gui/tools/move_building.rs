use crate::gui::{ErrorTooltip, PotentialCommands, Tool};
use crate::inputmap::{InputAction, InputMap};
use crate::rendering::immediate::ImmediateDraw;
use crate::uiworld::UiWorld;
use goryak::{on_secondary_container, padxy, textc};
use prototypes::Size2D;
use simulation::map::building_parking::{garage_footprint, parking_entrance_near};
use simulation::map::special_placement::{snap_special_building, PlacementError};
use simulation::map::{BuildingID, BuildingKind, ProjectFilter, ProjectKind};
use simulation::world_command::{BuildingMove, Rejection, WorldCommand};
use simulation::Simulation;

#[derive(Default)]
pub(crate) struct MoveBuildingTool {
    source: Option<BuildingID>,
}

impl MoveBuildingTool {
    pub(crate) fn cancel(&mut self) -> bool {
        self.source.take().is_some()
    }
}

pub(crate) fn properties(uiw: &UiWorld) {
    let source = uiw.read::<MoveBuildingTool>().source;
    padxy(12.0, 8.0, || {
        textc(
            on_secondary_container(),
            if source.is_some() {
                "Choose a new roadside location"
            } else {
                "Select a service building or parking garage to move"
            },
        );
    });
}

fn rejection(uiw: &UiWorld, reason: Rejection) {
    *uiw.write::<ErrorTooltip>() = ErrorTooltip::new(crate::gui::notifications::command_message(
        "MoveBuilding",
        reason,
    ));
}

pub(crate) fn update(sim: &Simulation, uiw: &UiWorld) {
    if *uiw.read::<Tool>() != Tool::MoveBuilding {
        return;
    }
    uiw.write::<PotentialCommands>().0.clear();
    let input = uiw.read::<InputMap>();
    if goryak::pointer_over_ui(input.screen.x, input.screen.y)
        || engine::pointer_over_egui(input.screen)
    {
        return;
    }
    let Some(pointer) = input.unprojected else {
        return;
    };
    let click = input.just_act.contains(&InputAction::Select) && uiw.can_author();
    drop(input);

    let mut tool = uiw.write::<MoveBuildingTool>();
    let map = sim.map();
    let Some(id) = tool.source else {
        let ProjectKind::Building(id) = map.project(pointer, 0.0, ProjectFilter::BUILDING).kind
        else {
            return;
        };
        let source = WorldCommand::movable_building(sim, id);
        if let Some(building) = map.get(id) {
            let color = if source.is_ok() {
                simulation::colors().gui_success
            } else {
                simulation::colors().gui_danger
            };
            uiw.write::<ImmediateDraw>()
                .obb(building.obb, building.height + 0.1)
                .color(color);
        }
        match source {
            Ok(_) if click => tool.source = Some(id),
            Err(reason) => rejection(uiw, reason),
            _ => {}
        }
        return;
    };

    let (kind, building) = match WorldCommand::movable_building(sim, id) {
        Ok(kind) => (kind, map.get(id).expect("validated source")),
        Err(reason) => {
            tool.cancel();
            rejection(uiw, reason);
            return;
        }
    };
    uiw.write::<ImmediateDraw>()
        .obb(building.obb, building.height + 0.1)
        .color(simulation::colors().gui_success.a(0.35));

    let placement = if let BuildingKind::ParkingGarage(kind) = kind {
        let Some((entrance, (footprint, mouth))) = parking_entrance_near(&map, pointer)
            .and_then(|entrance| Some((entrance, garage_footprint(&map, kind, entrance)?)))
        else {
            *uiw.write::<ErrorTooltip>() =
                ErrorTooltip::new("Choose a curb with a driving lane and sidewalk");
            return;
        };
        let command = WorldCommand::MoveBuilding {
            building: id,
            destination: BuildingMove::Garage { entrance },
        };
        command
            .validate_and_price(sim)
            .map(|_| (command, footprint, mouth.z))
    } else {
        let [along, outward] = building.obb.axis();
        snap_special_building(
            &map,
            pointer,
            Size2D {
                w: outward.mag(),
                h: along.mag(),
            },
            |pos| {
                let command = WorldCommand::MoveBuilding {
                    building: id,
                    destination: BuildingMove::Site {
                        center: pos.obb.center(),
                        facing: pos.obb.axis()[1].normalize(),
                        frontage: Some(pos.connected_road),
                    },
                };
                command.validate_and_price(sim).map(|_| command)
            },
        )
        .map(|(pos, command)| (command, pos.obb, pos.height))
        .map_err(|failure| match failure.error {
            PlacementError::CommandRejected(reason) => reason,
            PlacementError::Occupied | PlacementError::IntersectionOverlap => {
                Rejection::BuildingOverlap
            }
            _ => Rejection::InvalidBuilding,
        })
    };
    match placement {
        Ok((command, footprint, height)) => {
            uiw.write::<ImmediateDraw>()
                .obb(footprint, height + 0.1)
                .color(simulation::colors().gui_success.a(0.45));
            if click {
                uiw.commands().push(command);
                tool.cancel();
            } else {
                uiw.write::<PotentialCommands>().set(command);
            }
        }
        Err(reason) => rejection(uiw, reason),
    }
}
