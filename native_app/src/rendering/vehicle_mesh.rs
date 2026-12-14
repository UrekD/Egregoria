use super::world_snapshot::ActorKind;
use crate::gui::selectable::PickMesh;
use engine::meshload::{load_scaled_mesh, LoadMeshError};
use engine::{GfxContext, Mesh};
use geom::AABB3;
use simulation::map::BuildingID;
use simulation::souls::service_dispatch::{service_station, FireFleet};
use simulation::transportation::VehicleKind;
use simulation::{Simulation, VehicleID};
use std::collections::BTreeSet;
use std::path::Path;
use std::sync::Arc;

/// Every vehicle the renderer draws as a mesh, in draw order.
pub const VEHICLE_ACTORS: [ActorKind; 4] = [
    ActorKind::Car,
    ActorKind::Truck,
    ActorKind::Bus,
    ActorKind::FireTruck,
];

/// A vehicle model and the simulated vehicle it stands for.
///
/// Model convention (Blender pipeline): nose +X, centred, wheels on z = 0, metres.
/// The simulation only knows one size per vehicle, `VehicleKind::width()`, which is the
/// vehicle's length along its heading (the collision disc is that long). The model is scaled
/// uniformly so its length matches it, which keeps the model's proportions. Sizes live in the
/// simulation and are not changed here.
#[derive(Clone, Copy, Debug)]
pub struct VehicleModel {
    pub file: &'static str,
    pub sim: VehicleKind,
}

impl VehicleModel {
    pub fn sim_length(self) -> f32 {
        self.sim.width()
    }
}

/// The model for an actor. Pedestrians and rolling stock load their own assets.
///
/// The simulation has no kind for service vehicles: the fire engine is a `Truck`, so it
/// is sized as one (the compact engine's 6.8 m is drawn at 0.88 for the truck's 6.0 m; the midi
/// bus's 9.4 m at 0.96 for the bus's 9.0 m). Ambulance, police car and garbage truck models
/// exist but nothing in the simulation drives such vehicles, so they are not wired.
pub fn vehicle_model(kind: ActorKind) -> Option<VehicleModel> {
    let (file, sim) = match kind {
        ActorKind::Car => ("simple_car.glb", VehicleKind::Car),
        ActorKind::Truck => ("delivery_van.glb", VehicleKind::Truck),
        ActorKind::Bus => ("midi_bus.glb", VehicleKind::Bus),
        ActorKind::FireTruck => ("compact_fire_engine.glb", VehicleKind::Truck),
        ActorKind::Pedestrian | ActorKind::RollingStock(_) | ActorKind::TramSection { .. } => None?,
    };
    Some(VehicleModel { file, sim })
}

/// The uniform scale that makes a model of this bounds as long as the simulated vehicle.
pub fn model_scale(bounds: AABB3, sim_length: f32) -> f32 {
    sim_length / (bounds.ur.x - bounds.ll.x)
}

/// The model's bounds as drawn, and the scale applied to get them.
pub fn scaled_bounds(assets: &Path, model: VehicleModel) -> Option<(AABB3, f32)> {
    let bounds = PickMesh::load(assets, Path::new(model.file))?.bounds;
    let scale = model_scale(bounds, model.sim_length());
    Some((AABB3::new(bounds.ll * scale, bounds.ur * scale), scale))
}

pub fn load_vehicle_mesh(gfx: &mut GfxContext, model: VehicleModel) -> Result<Mesh, LoadMeshError> {
    let scale = scaled_bounds(&common::resource_path("assets"), model).map_or_else(
        || {
            log::error!(
                "cannot measure {}: drawn unscaled, but picked as a box",
                model.file
            );
            1.0
        },
        |(_, scale)| scale,
    );
    load_scaled_mesh(gfx, Path::new(model.file), scale)
}

/// The vehicles that are fire engines. Drawn from the fleet's stations, so they are
/// recognised without the simulation having a vehicle kind for them.
pub fn fire_trucks(sim: &Simulation) -> BTreeSet<VehicleID> {
    let stations: Vec<_> = sim.read::<FireFleet>().station_ids().collect();
    stations
        .into_iter()
        .filter_map(|station| Some(service_station(sim, station)?.truck))
        .collect()
}

/// [`fire_trucks`] for callers that ask more than once per tick. A station's truck only changes
/// when the simulation does, and finding it costs a crew lookup per idle station.
#[derive(Default)]
pub struct FireTruckCache {
    key: Option<(u64, Vec<BuildingID>)>,
    trucks: Arc<BTreeSet<VehicleID>>,
    hits: u64,
    misses: u64,
    #[cfg(test)]
    refreshes: u32,
}

impl FireTruckCache {
    pub fn get(&mut self, sim: &Simulation) -> Arc<BTreeSet<VehicleID>> {
        // The stations, not their count: a station bulldozed and another commissioned within
        // one paused tick leaves the count alone.
        let stations = sim.read::<FireFleet>().station_ids().collect();
        self.get_for(sim, sim.get_tick(), stations)
    }

    pub(crate) fn get_for(
        &mut self,
        sim: &Simulation,
        tick: u64,
        stations: Vec<BuildingID>,
    ) -> Arc<BTreeSet<VehicleID>> {
        let key = (tick, stations);
        if self.key.as_ref() != Some(&key) {
            self.misses += 1;
            self.trucks = Arc::new(fire_trucks(sim));
            self.key = Some(key);
            #[cfg(test)]
            {
                self.refreshes += 1;
            }
        } else {
            self.hits += 1;
        }
        self.trucks.clone()
    }

    /// The lookups answered from the cache and those that recomputed, since the last call.
    pub fn take_counts(&mut self) -> (u64, u64) {
        (std::mem::take(&mut self.hits), std::mem::take(&mut self.misses))
    }

    /// Forget the trucks, for a world that replaced the one they were found in.
    pub fn reset(&mut self) {
        self.key = None;
        self.trucks = Arc::default();
    }

    #[cfg(test)]
    pub fn refreshes(&self) -> u32 {
        self.refreshes
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assets() -> &'static Path {
        Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../assets"))
    }

    #[test]
    fn every_drawn_vehicle_has_an_existing_model() {
        for kind in VEHICLE_ACTORS {
            let model = vehicle_model(kind).expect("table entry");
            assert!(
                assets().join("models").join(model.file).is_file(),
                "{}",
                model.file
            );
        }
        assert!(vehicle_model(ActorKind::Pedestrian).is_none());
    }

    #[test]
    fn scaled_models_match_the_simulated_length() {
        for kind in VEHICLE_ACTORS {
            let model = vehicle_model(kind).unwrap();
            let (bounds, scale) = scaled_bounds(assets(), model).expect(model.file);
            let length = bounds.ur.x - bounds.ll.x;
            let sim = model.sim_length();
            assert!(
                (length - sim).abs() <= 0.05 * sim,
                "{}: model {length} m vs sim {sim} m",
                model.file
            );
            // Nose +X, centred, wheels on the ground, narrower than long.
            assert!(bounds.ur.y - bounds.ll.y < length, "{}", model.file);
            assert!(
                (bounds.ll.x + bounds.ur.x).abs() < 0.1 * sim,
                "{}",
                model.file
            );
            assert!(bounds.ll.z.abs() < 0.05, "{}: {:?}", model.file, bounds);
            assert!(
                (0.5..1.5).contains(&scale),
                "{}: scale {scale} is a sign of a wrong model for the kind",
                model.file
            );
        }
    }
}
