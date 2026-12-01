use goryak::{
    dragvalue, mincolumn, minrow, on_primary_container, on_secondary_container, primary,
    selectable_label_primary, textc, ProgressBar,
};
use prototypes::try_prototype;
use simulation::economy::{
    cargo::{
        stored_items, CargoBook, DepotRestock, Endpoint, ExportAccess, ExportBlocker, FreightTrace,
        RailService, TruckLoad, WarehouseActivity, WarehousePolicy,
    },
    Market,
};
use simulation::map::{BuildingID, BuildingKind, Map};
use simulation::map_dynamic::{BuildingInfos, ParkingManagement};
use simulation::world_command::WorldCommand;
use simulation::{Simulation, SoulID};
use yakui::Vec2;

use crate::uiworld::UiWorld;

pub(crate) fn section(uiw: &UiWorld, sim: &Simulation, building: BuildingID) {
    let map = sim.map();
    let Some(premises) = map.get(building) else {
        return;
    };
    let BuildingKind::GoodsCompany(proto) = premises.kind else {
        return;
    };
    let Some(owner @ SoulID::GoodsCompany(company)) = sim.read::<BuildingInfos>().owner(building)
    else {
        return;
    };
    let book = sim.read::<CargoBook>();
    let mut stock = book.stock_for(building);
    if let Some(recipe) = &proto.prototype().recipe {
        for item in recipe.consumption.iter().chain(&recipe.production) {
            stock.entry(item.id).or_default();
        }
    }
    let storage = proto.prototype().storage.as_ref();
    if let Some(storage) = storage {
        for item in stored_items(storage) {
            stock.entry(item).or_default();
        }
    }
    if stock.is_empty() {
        return;
    }

    let market = sim.read::<Market>();
    mincolumn(4.0, || {
        textc(
            on_primary_container(),
            if storage.is_some() {
                "Warehouse"
            } else {
                "Stock and freight"
            },
        );
        let (bays, free_bays) = sim.read::<ParkingManagement>().bay_summary(building);
        textc(
            on_secondary_container(),
            if bays == 0 {
                "No truck bay · trucks use the curb".to_string()
            } else {
                format!("{bays} truck bays · {free_bays} free")
            },
        );
        if let Some(storage) = storage {
            let capacity = storage.capacity_units;
            let occupied = book.warehouse_committed(&market, owner, building, storage);
            let size = Vec2::new(240.0, 22.0);
            ProgressBar {
                value: (occupied as f32 / capacity as f32).min(1.0),
                size,
                color: primary().adjust(0.7),
            }
            .show_children(|| {
                textc(
                    on_primary_container(),
                    format!("{occupied} / {capacity} units committed"),
                );
            });
            let restock = sim.read::<FreightTrace>().depot_restock(company, storage);
            textc(
                on_secondary_container(),
                format!(
                    "Shared space · restock below {} · fill to {} units · {}",
                    restock.limits.low,
                    restock.limits.high,
                    if book.is_restocking(company) {
                        "restocking"
                    } else {
                        "holding"
                    }
                ),
            );
            if uiw.can_author() {
                let mut low = restock.limits.low;
                let mut high = restock.limits.high;
                minrow(4.0, || {
                    textc(on_secondary_container(), "Restock below");
                    dragvalue().min(0.0).max(f64::from(high - 1)).show(&mut low);
                    textc(on_secondary_container(), "Fill to");
                    dragvalue()
                        .min(f64::from(low + 1))
                        .max(f64::from(capacity))
                        .show(&mut high);
                    let limits = DepotRestock { low, high };
                    if limits != restock.limits {
                        uiw.commands().push(WorldCommand::SetWarehouseRestock {
                            depot: Endpoint {
                                soul: owner,
                                building,
                            },
                            expected_revision: restock.revision,
                            limits,
                        });
                    }
                });
            }
            if let Some(activity) = book.warehouse_activity(company) {
                textc(
                    on_secondary_container(),
                    match activity {
                        WarehouseActivity::Moving => "Trucks on the road",
                        WarehouseActivity::Queued => "Cargo waits for a driver at the dock",
                        WarehouseActivity::NoWorkers => "Idle · no workers to drive the trucks",
                        WarehouseActivity::NoSupplierInReach => {
                            "Idle · no supplier of its items in reach by road"
                        }
                        WarehouseActivity::WaitingForSupply => {
                            "Restocking · suppliers in reach have nothing to spare yet"
                        }
                        WarehouseActivity::WaitingForTrucks => {
                            "Restocking · suppliers in reach have stock but no free truck"
                        }
                        WarehouseActivity::NothingBelowWatermark => {
                            "Idle · stock is above the restock level and nothing nearby is short"
                        }
                    },
                );
            }
            let policy = book.warehouse_policy(company, storage);
            minrow(4.0, || {
                for (choice, label) in [
                    (WarehousePolicy::Balanced, "Balanced"),
                    (WarehousePolicy::ReserveLocally, "Reserve locally"),
                    (WarehousePolicy::ExportSurplus, "Export surplus"),
                ] {
                    if selectable_label_primary(policy == choice, label).clicked
                        && policy != choice
                        && uiw.can_author()
                    {
                        uiw.commands().push(WorldCommand::SetWarehousePolicy {
                            building,
                            policy: choice,
                        });
                    }
                }
            });
            textc(
                on_secondary_container(),
                match policy {
                    WarehousePolicy::Balanced => {
                        "Exports unused items above the restock level and others above the fill level"
                    }
                    WarehousePolicy::ReserveLocally => "Keeps all stock for local recipes",
                    WarehousePolicy::ExportSurplus => {
                        "Exports like Balanced and stocks up for a closer freight station"
                    }
                },
            );
        }
        for (item, stock) in stock {
            let name = try_prototype(item).map_or("Unknown item", |item| &item.label);
            let on_hand = market.capital(owner, item);
            textc(
                on_secondary_container(),
                format!(
                    "{name} · {on_hand} on hand · {} reserved · {} incoming",
                    stock.reserved, stock.incoming
                ),
            );
        }
        if let Some(access) = book.export_access(company) {
            let flow = book.export_flow(building);
            let mut line = String::from(match access {
                ExportAccess::NoStation => "Exports · no freight station on the map",
                ExportAccess::NotAccepted => "Exports · no freight station accepts exports",
                ExportAccess::ByTruck => "Exports · trucked to a freight station",
                ExportAccess::Handoff => {
                    "Exports · handed over at a freight station, no truck route from here"
                }
                ExportAccess::Blocked(ExportBlocker::NoDriver) => {
                    "Exports · blocked, no worker is assigned to drive its trucks"
                }
                ExportAccess::Blocked(ExportBlocker::NoRoute) => {
                    "Exports · blocked, no road leads to a freight station that accepts exports"
                }
                ExportAccess::Blocked(ExportBlocker::ReservedLocally) => {
                    "Exports · blocked, the policy keeps all stock for local recipes"
                }
            });
            if flow.booked > 0 || flow.on_the_road > 0 {
                line.push_str(&format!(
                    " · {} booked · {} on the road",
                    flow.booked, flow.on_the_road
                ));
            }
            textc(on_secondary_container(), line);
            if let Some(rail) = book.export_rail(company) {
                textc(
                    on_secondary_container(),
                    match rail {
                        RailService::Unchecked => "Rail · not checked yet",
                        RailService::NoGate => {
                            "Rail · no rail route from the stations accepting exports"
                        }
                        RailService::Connected => {
                            "Rail · the stations accepting exports have a rail route"
                        }
                    },
                );
            }
        }
        if storage.is_some() {
            textc(
                on_primary_container(),
                format!("Incoming loads ({})", book.incoming_loads(building).count()),
            );
            for load in book.incoming_loads(building) {
                show_load(&map, load, "from", load.source());
            }
        }
        textc(
            on_primary_container(),
            format!("Outgoing loads ({})", book.outgoing_loads(building).count()),
        );
        for load in book.outgoing_loads(building) {
            show_load(&map, load, "to", load.destination());
        }
    });
}

fn show_load(map: &Map, load: &TruckLoad, direction: &str, endpoint: BuildingID) {
    let place = match map.get(endpoint).map(|building| building.kind) {
        Some(BuildingKind::GoodsCompany(id)) => id.prototype().label.as_str(),
        Some(BuildingKind::RailFreightStation(id)) => id.prototype().label.as_str(),
        _ => "Unknown building",
    };
    for line in &load.items {
        let item = try_prototype(line.item).map_or("Unknown item", |item| &item.label);
        textc(
            on_secondary_container(),
            format!("{item} × {} {direction} {place}", line.units),
        );
    }
}
