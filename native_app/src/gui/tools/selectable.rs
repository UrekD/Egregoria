use crate::gui::follow::FollowEntity;
use crate::gui::inspect::road_pick::{nearer, DeckProbe};
use crate::gui::{InspectedBuilding, InspectedEntity, InspectedRoad, Tool};
use crate::inputmap::{InputAction, InputMap, SurfaceHits, SurfaceProjection};
use crate::rendering::building_models::{
    placement, BuildingModels, RenderedBuildingSites, RenderedSite,
};
use crate::rendering::immediate::ImmediateDraw;
use crate::rendering::service_mesh::{instance_dir, render_asset};
use crate::rendering::vehicle_mesh::{fire_trucks, scaled_bounds, vehicle_model, VEHICLE_ACTORS};
use crate::rendering::world_snapshot::{
    tram_section_bounds, tram_section_poses, ActorKind, ViewStamp,
};
use crate::uiworld::UiWorld;
use common::{FastMap, FastSet};
use engine::{GfxContext, Tesselator};
use flat_spatial::Grid;
use geom::{
    vec3, Camera, Intersect, LinearColor, Ray3, Segment, Shape, Transform, Vec2, Vec3, AABB, AABB3,
};
use prototypes::{
    try_prototype, FreightStationPrototype, GoodsCompanyPrototype, GrowableCompanyID,
    GrowableCompanyPrototype, RenderAsset, RollingStockID, RollingStockPrototype, ServiceID,
};
use simulation::info_views::{WorkKind, WorkMeter};
use simulation::map::{
    Building, BuildingID, BuildingKind, Buildings, Map, ProjectFilter, ProjectKind, RemovedProps,
    RenderMap, Road, RoadID, Roads, SpatialMap, SpatialPickCursor,
};
use simulation::transportation::{TransportGrid, VehicleKind};
use simulation::{AnyEntity, Simulation, VehicleEnt, VehicleID, WagonEnt, WagonID};
use std::borrow::Cow;
use std::cell::RefCell;
use std::collections::BTreeSet;
use std::ops::RangeInclusive;
use std::path::{Path, PathBuf};
use std::sync::{Arc, OnceLock};
use std::task::Poll;

pub fn select_radius(id: AnyEntity) -> f32 {
    match id {
        AnyEntity::VehicleID(_) => 5.0,
        AnyEntity::TrainID(_) => 10.0,
        AnyEntity::WagonID(_) => 10.0,
        AnyEntity::FreightStationID(_) => 0.0,
        AnyEntity::CompanyID(_) => 0.0,
        AnyEntity::HumanID(_) => 3.0,
    }
}

/// Select entities, buildings and road segments with the hand tool.
pub fn selectable(sim: &Simulation, uiworld: &UiWorld) {
    profiling::scope!("gui::selectable");
    let mut inspected = uiworld.write::<InspectedEntity>();
    let mut inspected_b = uiworld.write::<InspectedBuilding>();
    let mut inspected_road = uiworld.write::<InspectedRoad>();
    let inp = uiworld.read::<InputMap>();
    let tool = uiworld.read::<Tool>();
    let clicked = *tool == Tool::Hand && inp.just_act.contains(&InputAction::Select);

    let hand_target = clicked
        .then(|| uiworld.write::<VehiclePicker>().hand_hit.take())
        .flatten();

    if clicked && !inspected.dontclear {
        inspected.dist2 = f32::INFINITY;
        let mut picker = uiworld.write::<VehiclePicker>();
        inspected.e = if let Some(target) = hand_target {
            target.entity(sim)
        } else {
            picker
                .pick(sim, &inp)
                .filter(|hit| hit.valid_in(sim))
                .map(|hit| hit.entity)
        };
        drop(picker);
        if let Some(unproj) = inp
            .unprojected
            .filter(|_| inspected.e.is_none() && hand_target.is_none())
        {
            for (id, human) in &sim.world().humans {
                let dist2 = human.trans.pos.xy().distance2(unproj.xy());
                let radius = select_radius(id.into());
                if dist2 < radius * radius && dist2 < inspected.dist2 {
                    inspected.dist2 = dist2;
                    inspected.e = Some(id.into());
                }
            }
        }
    }

    if clicked && !inspected_b.dontclear {
        inspected_b.e = None;
        if inspected.e.is_none() {
            let map = sim.map();
            inspected_b.e = if let Some(target) = hand_target {
                match target {
                    HandTarget::Building(id) if map.buildings().contains_key(id) => Some(id),
                    _ => None,
                }
            } else {
                inp.ray
                    .and_then(|ray| {
                        let picker = uiworld.read::<VehiclePicker>();
                        let ray = normalize_pick_ray(ray)?;
                        let (start, end) = visible_pick_depth(
                            map.environment().bounds(),
                            ray,
                            inp.surface_hits(map.environment()),
                        )?;
                        picker
                            .building_before(&map, ray, start, end)
                            .map(|(_, id)| id)
                    })
                    .or_else(|| {
                        map.spatial_map()
                            .query(inp.unprojected?.xy(), ProjectFilter::BUILDING)
                            .filter_map(|project| project.as_building())
                            .find(|&id| map.get(id).is_some_and(|b| b.development().is_none()))
                    })
            };
        }
    }
    if clicked && !inspected.dontclear && !inspected_b.dontclear {
        inspected_road.0 = None;
        if inspected.e.is_none() && inspected_b.e.is_none() {
            inspected_road.0 = if let Some(target) = hand_target {
                match target {
                    HandTarget::Road(id) if sim.map().roads().contains_key(id) => Some(id),
                    _ => None,
                }
            } else {
                inp.ray
                    .and_then(|ray| pick_road(&sim.map(), ray, inp.unprojected))
            };
            if inspected_road.0.is_some() {
                uiworld.write::<FollowEntity>().0 = None;
            }
        }
    }
    inspected.dontclear = false;
    inspected_b.dontclear = false;

    if let Some(e) = inspected.e {
        if !sim.world().contains(e) {
            inspected.e = None;
        }
    }

    if let Some(b) = inspected_b.e {
        if !sim.map().buildings().contains_key(b) {
            inspected_b.e = None;
        }
    }

    if matches!(*tool, Tool::Bulldozer) {
        inspected.e = None;
        inspected_b.e = None;
    }
    if *tool != Tool::Hand {
        inspected_road.0 = None;
    }
    if let Some(id) = inspected_road.0 {
        let map = sim.map();
        let Some(road) = map.get(id) else {
            inspected_road.0 = None;
            return;
        };
        if inspected.e.is_none() && inspected_b.e.is_none() {
            let points: Vec<_> = road
                .interfaced_points()
                .iter()
                .map(|point| point.up(0.7))
                .collect();
            uiworld
                .write::<ImmediateDraw>()
                .polyline(points, (road.width * 0.28).clamp(1.2, 6.0), false)
                .color(simulation::colors().gui_primary);
        }
    }
}

#[cfg(test)]
thread_local! {
    pub(crate) static VEHICLE_SCAN_COUNT: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

#[derive(Clone, Copy)]
pub(crate) struct VehicleHit {
    pub(crate) entity: AnyEntity,
    part: AnyEntity,
}

impl VehicleHit {
    pub(crate) fn valid_in(self, sim: &Simulation) -> bool {
        match self.part {
            AnyEntity::VehicleID(id) => sim.get(id).is_some(),
            AnyEntity::WagonID(id) => sim.get(id).is_some_and(|wagon| {
                let leader = wagon.itfollower.leader;
                AnyEntity::from(leader) == self.entity && sim.get(leader).is_some()
            }),
            _ => false,
        }
    }
}

#[derive(Clone, Copy)]
pub(crate) struct DisplayedVehicle {
    pub part: AnyEntity,
    pub entity: AnyEntity,
    pub kind: ActorKind,
    pub transform: Transform,
}

#[derive(Default)]
pub(crate) struct DisplayedActors {
    rows: Vec<DisplayedVehicle>,
    cells: FastMap<(i32, i32), Vec<usize>>,
    max_scale: f32,
}

impl DisplayedActors {
    const CELL: f32 = 64.0;

    fn cell(position: Vec2) -> (i32, i32) {
        let scaled = position / Self::CELL;
        (scaled.x.floor() as i32, scaled.y.floor() as i32)
    }

    #[cfg(test)]
    fn extend(&mut self, parts: impl IntoIterator<Item = DisplayedVehicle>) {
        for part in parts {
            self.push(part);
        }
    }

    pub(crate) fn push(&mut self, part: DisplayedVehicle) {
        self.cells
            .entry(Self::cell(part.transform.pos.xy()))
            .or_default()
            .push(self.rows.len());
        self.max_scale = self.max_scale.max(part.transform.dir.mag());
        self.rows.push(part);
    }
}

#[derive(Clone, Copy)]
pub(crate) enum HandTarget {
    Empty,
    Vehicle(VehicleHit),
    Human(AnyEntity),
    Building(BuildingID),
    Road(RoadID),
}

impl HandTarget {
    fn entity(self, sim: &Simulation) -> Option<AnyEntity> {
        match self {
            Self::Vehicle(hit) if hit.valid_in(sim) => Some(hit.entity),
            Self::Human(id) if sim.world().contains(id) => Some(id),
            _ => None,
        }
    }
}

pub(crate) struct VehiclePicker {
    presented: Option<(ViewStamp, Camera, Arc<RenderMap>)>,
    rendered_sites: RenderedBuildingSites,
    displayed: Arc<DisplayedActors>,
    pub(crate) hand_hit: Option<HandTarget>,
    hover_pick: RefCell<Option<HandPick>>,
    snapshot: Option<(u64, usize, usize)>,
    grid: Grid<AnyEntity, Vec2>,
    radius: f32,
    building_meshes: FastMap<BuildingKind, PickMesh>,
    /// The zoned-lot models by index in `BuildingModels`, parsed with the other pick meshes: the
    /// geometry is the one the renderer draws, `None` when its file does not load.
    model_meshes: Vec<OnceLock<Option<PickMesh>>>,
    baked_model_meshes: Vec<OnceLock<Option<PickMesh>>>,
    model_assets: PathBuf,
    prefab_radius: f32,
    road_bounds: FastMap<ActorKind, AABB3>,
    fire_trucks: BTreeSet<VehicleID>,
    rail_bounds: FastMap<RollingStockID, AABB3>,
}

impl Default for VehiclePicker {
    fn default() -> Self {
        Self {
            presented: None,
            rendered_sites: RenderedBuildingSites::default(),
            displayed: Arc::default(),
            hand_hit: None,
            hover_pick: RefCell::default(),
            snapshot: None,
            grid: Grid::new(64),
            radius: 0.0,
            building_meshes: FastMap::default(),
            model_meshes: Vec::new(),
            baked_model_meshes: Vec::new(),
            model_assets: PathBuf::new(),
            prefab_radius: 0.0,
            road_bounds: FastMap::default(),
            fire_trucks: BTreeSet::new(),
            rail_bounds: FastMap::default(),
        }
    }
}

impl VehiclePicker {
    pub(crate) fn reset(uiworld: &UiWorld, _generation: u64) {
        let mut picker = uiworld.write::<Self>();
        picker.presented = None;
        picker.rendered_sites = RenderedBuildingSites::default();
        picker.displayed = Arc::default();
        picker.hand_hit = None;
        *picker.hover_pick.get_mut() = None;
        picker.snapshot = None;
        drop(picker.grid.clear());
        picker.radius = 0.0;
    }

    pub(crate) fn record_displayed(
        &mut self,
        stamp: ViewStamp,
        camera: Camera,
        map: Arc<RenderMap>,
        sites: Option<RenderedBuildingSites>,
    ) -> &mut DisplayedActors {
        self.presented = Some((stamp, camera, map));
        self.rendered_sites = sites.unwrap_or_default();
        if Arc::get_mut(&mut self.displayed).is_none() {
            self.displayed = Arc::default();
        }
        let displayed = Arc::get_mut(&mut self.displayed).unwrap();
        displayed.rows.clear();
        displayed.cells.clear();
        displayed.max_scale = 0.0;
        displayed
    }

    pub(crate) fn removed_prop_count(&self, building: &Building, removed: &RemovedProps) -> usize {
        let displayed = self
            .presented
            .as_ref()
            .and_then(|(_, _, map)| map.buildings().get(building.id));
        displayed.map_or(0, |building| {
            self.rendered_sites.removed_count(building, removed)
        })
    }

    pub(crate) fn hand_pick(&self, ray: Ray3, generation: u64) -> Option<HandPick> {
        let (stamp, _, map) = self.presented.as_ref()?;
        (stamp.generation == generation).then_some(())?;
        let ray = normalize_pick_ray(ray)?;
        Some(HandPick {
            map: map.clone(),
            sites: self.rendered_sites.clone(),
            world: None,
            displayed: self.displayed.clone(),
            ray,
            projection: SurfaceProjection::new(map.environment(), ray),
            surfaces: None,
            stage: HandStage::Vehicles(ActorSearch::default()),
            vehicle_only: false,
        })
    }

    fn displayed_bounds(&self, part: ActorKind) -> Option<AABB3> {
        match part {
            ActorKind::Car | ActorKind::Truck | ActorKind::Bus | ActorKind::FireTruck => {
                Some(self.road_bounds(part))
            }
            // INT-B (tram-tre): trams are picked through their collision sections.
            ActorKind::TramSection { length_bits } => {
                Some(tram_section_bounds(f32::from_bits(length_bits)))
            }
            ActorKind::RollingStock(stock) => self.rail_bounds.get(&stock).copied(),
            ActorKind::Pedestrian => None,
        }
    }

    fn actor_padding(&self) -> f32 {
        [
            ActorKind::Car,
            ActorKind::Truck,
            ActorKind::Bus,
            ActorKind::FireTruck,
        ]
        .into_iter()
        .map(|kind| self.road_bounds(kind))
            .chain(self.rail_bounds.values().copied())
            .map(|bounds| bounds.ll.abs().max(bounds.ur.abs()).mag())
            .fold(0.0, f32::max)
    }

    pub(crate) fn displayed_ray(&self, screen: Vec2, generation: u64) -> Option<Ray3> {
        let (stamp, camera, _) = self.presented.as_ref()?;
        if stamp.generation != generation {
            return None;
        }
        camera.unproj_ray(screen)
    }

    /// `Pending` keeps the pick for the next frame; the caller keeps its last hit meanwhile.
    pub(crate) fn pick_displayed(&self, ray: Ray3, generation: u64) -> Poll<Option<VehicleHit>> {
        let Some(ray) = normalize_pick_ray(ray) else {
            return Poll::Ready(None);
        };
        let Some((stamp, _, map)) = self.presented.as_ref() else {
            return Poll::Ready(None);
        };
        if stamp.generation != generation {
            self.hover_pick.replace(None);
            return Poll::Ready(None);
        }
        let mut pending = self.hover_pick.borrow_mut();
        if pending.as_ref().is_none_or(|pick| {
            pick.ray.from != ray.from || pick.ray.dir != ray.dir || !Arc::ptr_eq(&pick.map, map)
        }) {
            let Some(mut pick) = self.hand_pick(ray, generation) else {
                return Poll::Ready(None);
            };
            pick.vehicle_only = true;
            *pending = Some(pick);
        }
        let result = pending.as_mut().unwrap().resume(
            self,
            &mut super::super::overlays::cache::reference_frame_meter(),
        );
        match result {
            Poll::Pending => Poll::Pending,
            Poll::Ready((_, _, target)) => {
                *pending = None;
                Poll::Ready(match target {
                    HandTarget::Vehicle(hit) => Some(hit),
                    _ => None,
                })
            }
        }
    }

    /// A hover pick that yielded its grant and resumes on the next frame.
    pub(crate) fn hover_pending(&self) -> bool {
        self.hover_pick.borrow().is_some()
    }

    pub(crate) fn cancel_hover(&self) {
        self.hover_pick.replace(None);
    }

    #[cfg(test)]
    pub(crate) fn pick_displayed_oracle(&self, ray: Ray3) -> Option<VehicleHit> {
        let (_, _, map) = self.presented.as_ref()?;
        self.pick_displayed_in(map, ray)
    }

    fn pick_displayed_in(&self, map: &RenderMap, ray: Ray3) -> Option<VehicleHit> {
        let ray = normalize_pick_ray(ray)?;
        let env = map.environment();
        let (start, end) = visible_pick_depth(env.bounds(), ray, SurfaceHits::cast(env, ray))?;
        let query = ray_segment(ray, start, end).bbox();
        let (hit, depth) = self
            .displayed
            .rows
            .iter()
            .filter_map(|part| {
                let bounds = self.displayed_bounds(part.kind)?;
                if !query
                    .expand(pick_radius(bounds, part.transform))
                    .contains(part.transform.pos.xy())
                {
                    return None;
                }
                let depth = instance_depth(ray, part.transform, bounds)?;
                (depth <= end).then_some((
                    VehicleHit {
                        entity: part.entity,
                        part: part.part,
                    },
                    depth,
                ))
            })
            .min_by(|a, b| a.1.total_cmp(&b.1))?;
        self.building_before_in(
            map.spatial_map(),
            map.buildings(),
            Some(&self.rendered_sites),
            ray,
            start,
            depth,
        )
        .is_none()
        .then_some(hit)
    }

    pub(crate) fn load_models(&mut self, _gfx: &mut GfxContext) {
        self.load_pick_meshes(&common::resource_path("assets"));
    }

    fn load_pick_meshes(&mut self, assets: &Path) {
        self.road_bounds = VEHICLE_ACTORS
            .into_iter()
            .filter_map(|kind| {
                let (bounds, _) = scaled_bounds(assets, vehicle_model(kind)?)?;
                Some((kind, bounds))
            })
            .collect();
        self.rail_bounds = RollingStockPrototype::iter()
            .filter_map(|stock| {
                let RenderAsset::Mesh { path } = &stock.asset else {
                    return None;
                };
                Some((stock.id, PickMesh::load(assets, path)?.bounds))
            })
            .collect();

        let kinds = GoodsCompanyPrototype::iter()
            .filter(|proto| legacy_growable(BuildingKind::GoodsCompany(proto.id)).is_none())
            .map(|proto| (BuildingKind::GoodsCompany(proto.id), render_asset(proto)))
            .chain(FreightStationPrototype::iter().map(|proto| {
                (
                    BuildingKind::RailFreightStation(proto.id),
                    Cow::Borrowed(&proto.asset),
                )
            }));
        self.building_meshes = kinds
            .filter_map(|(kind, asset)| {
                let RenderAsset::Mesh { path } = asset.as_ref() else {
                    return None;
                };
                Some((kind, PickMesh::load(assets, path)?))
            })
            .collect();
        if let Some(mesh) = PickMesh::load(assets, Path::new("external_trading.glb")) {
            self.building_meshes
                .insert(BuildingKind::ExternalTrading, mesh);
        }
        self.model_assets = assets.to_path_buf();
        // Parse pick geometry lazily for the models the displayed map uses.
        self.model_meshes = BuildingModels::get()
            .models()
            .iter()
            .map(|_| OnceLock::new())
            .collect();
        self.baked_model_meshes = (0..self.model_meshes.len())
            .map(|_| OnceLock::new())
            .collect();
        self.prefab_radius = self
            .building_meshes
            .values()
            .map(|mesh| mesh.bounds.ll.abs().max(mesh.bounds.ur.abs()).xy().mag())
            .fold(0.0, f32::max);
    }

    fn road_bounds(&self, kind: ActorKind) -> AABB3 {
        let (length, width, height) = match kind {
            ActorKind::Car => (2.8, 1.1, 1.9),
            ActorKind::Truck | ActorKind::FireTruck => (4.0, 1.4, 3.7),
            ActorKind::Bus => (6.0, 2.1, 5.6),
            // INT-B (tram-tre): conservative broad phase around the vehicle centre.
            // Narrow-phase hits use the collision sections.
            ActorKind::TramSection { length_bits } => {
                return tram_section_bounds(f32::from_bits(length_bits));
            }
            ActorKind::Pedestrian | ActorKind::RollingStock(_) => (1.0, 1.0, 2.0),
        };
        self.road_bounds
            .get(&kind)
            .copied()
            .unwrap_or_else(|| AABB3::new(vec3(-length, -width, 0.0), vec3(length, width, height)))
    }

    fn road_actor(&self, id: VehicleID, kind: VehicleKind) -> ActorKind {
        match kind {
            VehicleKind::Car => ActorKind::Car,
            VehicleKind::Truck if self.fire_trucks.contains(&id) => ActorKind::FireTruck,
            VehicleKind::Truck => ActorKind::Truck,
            VehicleKind::Bus => ActorKind::Bus,
            // INT-B (tram-tre): the indexed pick path sees trams as one broad-phase
            // section; part_depth narrows the hit onto the real sections.
            VehicleKind::Tram => ActorKind::TramSection {
                length_bits: (VehicleKind::Tram.body_length() + 3.0).to_bits(),
            },
        }
    }

    fn snapshot_key(sim: &Simulation) -> (u64, usize, usize) {
        let world = sim.world();
        (sim.get_tick(), world.vehicles.len(), world.wagons.len())
    }

    pub(crate) fn start_snapshot(&mut self, sim: &Simulation) -> bool {
        let snapshot = Self::snapshot_key(sim);
        if self.snapshot == Some(snapshot) {
            return false;
        }
        self.snapshot = Some(snapshot);
        self.fire_trucks = fire_trucks(sim);
        drop(self.grid.clear());
        self.radius = 0.0;
        true
    }

    pub(crate) fn index_road(&mut self, id: VehicleID, vehicle: &VehicleEnt) {
        let bounds = self.road_bounds(self.road_actor(id, vehicle.vehicle.kind));
        self.radius = self.radius.max(pick_radius(bounds, vehicle.trans));
        self.grid.insert(vehicle.trans.pos.xy(), id.into());
    }

    pub(crate) fn index_wagon(&mut self, id: WagonID, wagon: &WagonEnt) {
        let Some(&bounds) = self.rail_bounds.get(&wagon.wagon.rolling_stock) else {
            return;
        };
        self.radius = self.radius.max(pick_radius(bounds, wagon.trans));
        self.grid.insert(wagon.trans.pos.xy(), id.into());
    }

    pub(crate) fn pick(&mut self, sim: &Simulation, input: &InputMap) -> Option<VehicleHit> {
        if let Some((_, _, map)) = &self.presented {
            return self
                .pick_displayed_in(map, input.ray?)
                .filter(|hit| hit.valid_in(sim));
        }
        let map = sim.map();
        let ray = PickRay::from_input(&map, input)?;
        if self.start_snapshot(sim) {
            #[cfg(test)]
            VEHICLE_SCAN_COUNT.with(|count| count.set(count.get() + 1));
            let world = sim.world();
            for (id, vehicle) in &world.vehicles {
                self.index_road(id, vehicle);
            }
            for (id, wagon) in &world.wagons {
                self.index_wagon(id, wagon);
            }
        }
        self.pick_indexed(sim, &map, ray)
    }

    pub(crate) fn pick_indexed(
        &self,
        sim: &Simulation,
        map: &Map,
        PickRay { ray, start, end }: PickRay,
    ) -> Option<VehicleHit> {
        if self.snapshot != Some(Self::snapshot_key(sim)) {
            return None;
        }
        let segment = ray_segment(ray, start, end);
        let mut visited = FastSet::default();
        let (hit, depth) = pick_query_bounds(segment, self.radius)
            .flat_map(|query| self.grid.query_aabb(query.ll, query.ur))
            .filter(|(handle, _)| visited.insert(*handle))
            .filter_map(|(handle, _)| self.grid.get(handle))
            .filter_map(|(_, &part)| self.part_depth(sim, ray, part))
            .filter(|(_, depth)| *depth <= end)
            .min_by(|a, b| a.1.total_cmp(&b.1))?;
        self.building_before(map, ray, start, depth)
            .is_none()
            .then_some(hit)
    }

    #[cfg(test)]
    pub(crate) fn still_visible(
        &self,
        sim: &Simulation,
        map: &Map,
        PickRay { ray, start, end }: PickRay,
        hit: VehicleHit,
    ) -> bool {
        self.part_depth(sim, ray, hit.part)
            .is_some_and(|(found, depth)| {
                found.entity == hit.entity
                    && depth <= end
                    && self.building_before(map, ray, start, depth).is_none()
            })
    }

    fn part_depth(
        &self,
        sim: &Simulation,
        ray: Ray3,
        part: AnyEntity,
    ) -> Option<(VehicleHit, f32)> {
        let (entity, depth) = match part {
            AnyEntity::VehicleID(id) => {
                if sim.car_stored_inside_garage(id) {
                    return None;
                }
                let vehicle = sim.get(id)?;
                // INT-B (tram-tre): tram hits test the collision sections; every
                // other vehicle keeps master's displayed-actor bounds.
                let depth = if matches!(vehicle.vehicle.kind, VehicleKind::Tram) {
                    tram_section_poses(&sim.read::<TransportGrid>(), vehicle)?
                        .into_iter()
                        .filter_map(|(pose, length)| {
                            instance_depth(ray, pose, tram_section_bounds(length))
                        })
                        .min_by(f32::total_cmp)?
                } else {
                    instance_depth(
                        ray,
                        vehicle.trans,
                        self.road_bounds(self.road_actor(id, vehicle.vehicle.kind)),
                    )?
                };
                (part, depth)
            }
            AnyEntity::WagonID(id) => {
                let wagon = sim.get(id)?;
                let leader = wagon.itfollower.leader;
                sim.get(leader)?;
                let bounds = *self.rail_bounds.get(&wagon.wagon.rolling_stock)?;
                (leader.into(), instance_depth(ray, wagon.trans, bounds)?)
            }
            _ => return None,
        };
        Some((VehicleHit { entity, part }, depth))
    }

    pub(crate) fn building_before(
        &self,
        map: &Map,
        ray: Ray3,
        start: f32,
        end: f32,
    ) -> Option<(f32, BuildingID)> {
        if let Some((_, _, displayed)) = &self.presented {
            return self.building_before_in(
                displayed.spatial_map(),
                displayed.buildings(),
                Some(&self.rendered_sites),
                ray,
                start,
                end,
            );
        }
        self.building_before_in(map.spatial_map(), map.buildings(), None, ray, start, end)
    }

    fn building_before_in(
        &self,
        spatial: &SpatialMap,
        buildings: &Buildings,
        sites: Option<&RenderedBuildingSites>,
        ray: Ray3,
        start: f32,
        end: f32,
    ) -> Option<(f32, BuildingID)> {
        if end < start {
            return None;
        }
        let segment = ray_segment(ray, start, end);
        // A prefab can reach beyond the footprint indexed by the map. Expand
        // by the largest model radius, then test each prefab in model space.
        let candidates: BTreeSet<_> = pick_query_bounds(segment, self.prefab_radius)
            .flat_map(|bounds| spatial.building_candidates(bounds))
            .collect();
        candidates
            .into_iter()
            .filter_map(|id| {
                let building = buildings.get(id)?;
                let drawn = self.building_geometry(building, sites);
                if matches!(drawn, PickBuilding::Shell) && !building.obb.intersects(&segment) {
                    return None;
                }
                self.depth_of_building(building, ray, start..=end, drawn)
                    .map(|depth| (depth, id))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)))
    }
}

#[derive(Clone, Copy)]
enum PickBuilding<'a> {
    Site(&'a RenderedSite),
    Single(Transform, &'a PickMesh, bool),
    Shell,
}

impl<'a> PickBuilding<'a> {
    fn units(self) -> usize {
        match self {
            Self::Site(site) => site.placements.len(),
            Self::Single(..) => 1,
            Self::Shell => 0,
        }
    }

    fn keeps_ground(self) -> bool {
        match self {
            Self::Site(site) => site.placements[0].placement.keeps_ground,
            Self::Single(_, _, keeps_ground) => keeps_ground,
            Self::Shell => false,
        }
    }

    fn unit(
        self,
        index: usize,
        picker: &'a VehiclePicker,
        ray: Ray3,
        range: RangeInclusive<f32>,
    ) -> Option<(Ray3, &'a PickMesh)> {
        match self {
            Self::Site(site) => {
                let unit = site.placements.get(index)?;
                let placed = unit.placement;
                let local = instance_ray(ray, Transform::new_dir(placed.pos, placed.dir))?;
                box_depth_in(local, unit.model.pick_bounds?, range)?;
                Some((
                    local,
                    picker.placement_mesh(placed.model, unit.model.baked)?,
                ))
            }
            Self::Single(transform, mesh, _) if index == 0 => {
                Some((instance_ray(ray, transform)?, mesh))
            }
            _ => None,
        }
    }
}

impl VehiclePicker {
    fn building_geometry<'a>(
        &'a self,
        building: &Building,
        sites: Option<&'a RenderedBuildingSites>,
    ) -> PickBuilding<'a> {
        if let Some(site) = sites.and_then(|sites| sites.get(building)) {
            return PickBuilding::Site(site);
        }
        if building.development().is_none() {
            if let Some((dir, mesh)) =
                instance_dir(&building.obb).zip(self.building_meshes.get(&building.kind))
            {
                let center = building.obb.center().z(building.height);
                return PickBuilding::Single(Transform::new_dir(center, dir), mesh, false);
            }
        }
        // Direct, non-presented queries also serve fixtures and the pre-render UI.
        if sites.is_none() {
            if let Some(placed) = placement(BuildingModels::get(), building) {
                if let Some(mesh) = self.placement_mesh(placed.model, false) {
                    let transform = Transform::new_dir(placed.pos, placed.dir);
                    return PickBuilding::Single(transform, mesh, placed.keeps_ground);
                }
            }
        }
        PickBuilding::Shell
    }

    fn placement_mesh(&self, index: usize, baked: bool) -> Option<&PickMesh> {
        let meshes = if baked {
            &self.baked_model_meshes
        } else {
            &self.model_meshes
        };
        meshes
            .get(index)?
            .get_or_init(|| {
                let model = BuildingModels::get().model(index);
                let file = if baked {
                    Cow::Owned(model.baked_file())
                } else {
                    Cow::Borrowed(model.file.as_str())
                };
                PickMesh::load(&self.model_assets, Path::new(file.as_ref()))
            })
            .as_ref()
    }

    fn depth_of_building(
        &self,
        building: &Building,
        ray: Ray3,
        range: RangeInclusive<f32>,
        drawn: PickBuilding<'_>,
    ) -> Option<f32> {
        if matches!(drawn, PickBuilding::Shell) {
            return building_shell_depth(building, ray, range);
        }
        let models = (0..drawn.units()).filter_map(|unit| {
            let (local, mesh) = drawn.unit(unit, self, ray, range.clone())?;
            mesh.depth(local, range.clone())
        });
        let ground = drawn
            .keeps_ground()
            .then(|| PreparedShell::new(building)?.ground_depth(ray, range.clone()))
            .flatten();
        models.chain(ground).min_by(f32::total_cmp)
    }
}

/// An unfinished click owns the geometry and actor poses from its displayed frame.
pub(crate) struct HandPick {
    map: Arc<RenderMap>,
    sites: RenderedBuildingSites,
    world: Option<simulation::info_views::WorldToken>,
    displayed: Arc<DisplayedActors>,
    ray: Ray3,
    projection: SurfaceProjection,
    surfaces: Option<SurfaceHits>,
    stage: HandStage,
    vehicle_only: bool,
}

enum HandStage {
    Vehicles(ActorSearch),
    Humans(ActorSearch, Vec2),
    Buildings(SpatialSearch, Option<(VehicleHit, f32)>),
    Footprints(SpatialSearch, Vec2),
    Roads(SpatialSearch),
}

impl HandPick {
    pub(crate) fn matches(&mut self, sim: &Simulation) -> bool {
        let world = sim.info_world_token();
        *self.world.get_or_insert(world) == world && self.map.matches_pick_source(&sim.map())
    }

    pub(crate) fn resume(
        &mut self,
        picker: &VehiclePicker,
        meter: &mut WorkMeter,
    ) -> Poll<(Ray3, SurfaceHits, HandTarget)> {
        let map = &self.map;
        let ray = self.ray;
        let surfaces = if let Some(hits) = self.surfaces {
            hits
        } else {
            let Poll::Ready(hits) = self.projection.resume(map.environment(), meter) else {
                return Poll::Pending;
            };
            self.surfaces = Some(hits);
            hits
        };
        let bounds = map.environment().bounds();
        let visible = visible_pick_depth(bounds, ray, surfaces);
        let ground = surfaces.ground.map(|(point, _)| point.xy());
        let road_limit = surfaces
            .nearest()
            .map_or(f32::MAX, |point| (point - ray.from).dot(ray.dir));
        let done = |target| Poll::Ready((ray, surfaces, target));

        loop {
            self.stage = match &mut self.stage {
                HandStage::Vehicles(search) => {
                    let mut best = None;
                    if let Some((start, end)) = visible {
                        let query = ray_segment(ray, start, end);
                        let Poll::Ready(found) = search.resume(
                            &self.displayed,
                            query,
                            picker.actor_padding() * self.displayed.max_scale,
                            meter,
                            |part| {
                                let model = picker.displayed_bounds(part.kind)?;
                                let depth = instance_depth(ray, part.transform, model)?;
                                (depth <= end).then_some((
                                    VehicleHit {
                                        part: part.part,
                                        entity: part.entity,
                                    },
                                    depth,
                                ))
                            },
                        ) else {
                            return Poll::Pending;
                        };
                        best = found;
                    }
                    if best.is_none() {
                        if self.vehicle_only {
                            return done(HandTarget::Empty);
                        }
                        if let Some(ground) = ground {
                            self.stage = HandStage::Humans(ActorSearch::default(), ground);
                            continue;
                        }
                    }
                    HandStage::Buildings(SpatialSearch::default(), best)
                }
                HandStage::Humans(search, ground) => {
                    let query = Segment::new(*ground, *ground);
                    let Poll::Ready(found) =
                        search.resume(&self.displayed, query, 3.0, meter, |part| {
                            let AnyEntity::HumanID(_) = part.entity else {
                                return None;
                            };
                            let distance = part.transform.pos.xy().distance2(*ground);
                            (distance < 9.0).then_some((
                                VehicleHit {
                                    part: part.part,
                                    entity: part.entity,
                                },
                                distance,
                            ))
                        })
                    else {
                        return Poll::Pending;
                    };
                    if let Some((hit, _)) = found {
                        return done(HandTarget::Human(hit.entity));
                    }
                    HandStage::Buildings(SpatialSearch::default(), None)
                }
                HandStage::Buildings(search, vehicle) => {
                    let mut building = None;
                    if let Some((start, end)) = visible {
                        let end = vehicle.map_or(end, |(_, depth)| depth);
                        if start <= end {
                            let segment = ray_segment(ray, start, end);
                            let Poll::Ready(found) = search.buildings(
                                map,
                                &self.sites,
                                picker,
                                ray,
                                segment,
                                start..=end,
                                meter,
                            ) else {
                                return Poll::Pending;
                            };
                            building = found;
                        }
                    }
                    match (*vehicle, building, ground) {
                        (Some((hit, _)), None, _) => return done(HandTarget::Vehicle(hit)),
                        _ if self.vehicle_only => return done(HandTarget::Empty),
                        // An occluded vehicle allows a nearby pedestrian to win.
                        (Some(_), Some(_), Some(ground)) => {
                            HandStage::Humans(ActorSearch::default(), ground)
                        }
                        (_, Some(id), _) => return done(HandTarget::Building(id)),
                        (_, None, Some(ground)) => {
                            HandStage::Footprints(SpatialSearch::default(), ground)
                        }
                        _ => HandStage::Roads(SpatialSearch::default()),
                    }
                }
                HandStage::Footprints(search, ground) => {
                    let segment = Segment::new(*ground, *ground);
                    loop {
                        if search.candidate.is_none() {
                            let Poll::Ready(candidate) = search.next(
                                map.spatial_map(),
                                segment,
                                0.0,
                                ProjectFilter::BUILDING,
                                meter,
                            ) else {
                                return Poll::Pending;
                            };
                            search.candidate = candidate;
                        }
                        let Some(ProjectKind::Building(id)) = search.candidate else {
                            break;
                        };
                        if !meter.spend(WorkKind::Projection, 1) {
                            return Poll::Pending;
                        }
                        search.candidate = None;
                        let building = &map.buildings()[id];
                        if building.development().is_none() && building.obb.contains(*ground) {
                            return done(HandTarget::Building(id));
                        }
                    }
                    HandStage::Roads(SpatialSearch::default())
                }
                HandStage::Roads(search) => {
                    let Poll::Ready(road) = search.roads(
                        map.spatial_map(),
                        map.roads(),
                        ray,
                        bounds,
                        road_limit,
                        meter,
                    ) else {
                        return Poll::Pending;
                    };
                    return done(road.map_or(HandTarget::Empty, HandTarget::Road));
                }
            };
        }
    }
}

fn next_pick_box(segment: Segment, padding: f32, index: &mut usize) -> Option<AABB> {
    let count = (segment.src.distance(segment.dst) / 64.0).ceil().max(1.0) as usize;
    if *index >= count {
        return None;
    }
    let at = |i| segment.src + (segment.dst - segment.src) * (i as f32 / count as f32);
    let bounds = Segment::new(at(*index), at(*index + 1))
        .bbox()
        .expand(padding);
    *index += 1;
    Some(bounds)
}

#[derive(Default)]
struct ActorSearch {
    next_box: usize,
    cell: Option<ActorCells>,
    seen: FastSet<usize>,
    best: Option<(usize, VehicleHit, f32)>,
    pending: Option<usize>,
}

struct ActorCells {
    min_x: i32,
    end: (i32, i32),
    at: (i32, i32),
    slot: Option<(usize, usize)>,
}

impl ActorSearch {
    fn resume(
        &mut self,
        actors: &DisplayedActors,
        segment: Segment,
        padding: f32,
        meter: &mut WorkMeter,
        mut exact: impl FnMut(&DisplayedVehicle) -> Option<(VehicleHit, f32)>,
    ) -> Poll<Option<(VehicleHit, f32)>> {
        loop {
            if let Some(index) = self.pending {
                if !meter.spend(WorkKind::Projection, 1) {
                    return Poll::Pending;
                }
                self.pending = None;
                if let Some((hit, depth)) = exact(&actors.rows[index]) {
                    if self.best.is_none_or(|(old_index, _, old_depth)| {
                        depth
                            .total_cmp(&old_depth)
                            .then_with(|| index.cmp(&old_index))
                            .is_lt()
                    }) {
                        self.best = Some((index, hit, depth));
                    }
                }
            }
            if self.cell.is_none() {
                let Some(bounds) = next_pick_box(segment, padding, &mut self.next_box) else {
                    return Poll::Ready(self.best.map(|(_, hit, depth)| (hit, depth)));
                };
                let at = DisplayedActors::cell(bounds.ll);
                let end = DisplayedActors::cell(bounds.ur);
                self.cell = Some(ActorCells {
                    min_x: at.0,
                    end,
                    at,
                    slot: None,
                });
            }
            let cell = self.cell.as_mut().unwrap();
            if cell.slot.is_none() {
                if !meter.spend(WorkKind::RawCell, 1) {
                    return Poll::Pending;
                }
                cell.slot = Some((0, actors.cells.get(&cell.at).map_or(0, Vec::len)));
            }
            let (slot, count) = cell.slot.as_mut().unwrap();
            if *slot < *count {
                if !meter.spend(WorkKind::Membership, 1) {
                    return Poll::Pending;
                }
                let index = actors.cells[&cell.at][*slot];
                *slot += 1;
                if self.seen.insert(index) {
                    self.pending = Some(index);
                }
            } else if cell.at.0 < cell.end.0 {
                cell.at.0 += 1;
                cell.slot = None;
            } else if cell.at.1 < cell.end.1 {
                cell.at = (cell.min_x, cell.at.1 + 1);
                cell.slot = None;
            } else {
                self.cell = None;
            }
        }
    }
}

#[derive(Default)]
struct SpatialSearch {
    next_box: usize,
    cursor: Option<SpatialPickCursor>,
    seen: BTreeSet<ProjectKind>,
    candidate: Option<ProjectKind>,
    best: Option<(f32, ProjectKind)>,
    building: BuildingProbe,
    road: DeckProbe,
}

impl SpatialSearch {
    fn next(
        &mut self,
        spatial: &SpatialMap,
        segment: Segment,
        padding: f32,
        filter: ProjectFilter,
        meter: &mut WorkMeter,
    ) -> Poll<Option<ProjectKind>> {
        loop {
            if self.cursor.is_none() {
                let Some(bounds) = next_pick_box(segment, padding, &mut self.next_box) else {
                    return Poll::Ready(None);
                };
                self.cursor = SpatialPickCursor::new(bounds);
                if self.cursor.is_none() {
                    return Poll::Ready(None);
                }
            }
            match self.cursor.as_mut().unwrap().next(spatial, filter, meter) {
                Poll::Pending => return Poll::Pending,
                Poll::Ready(Some(kind)) if self.seen.insert(kind) => {
                    return Poll::Ready(Some(kind))
                }
                Poll::Ready(Some(_)) => {}
                Poll::Ready(None) => self.cursor = None,
            }
        }
    }

    fn keep(&mut self, hit: Option<f32>, kind: ProjectKind) {
        if let Some(depth) = hit {
            if self.best.is_none_or(|best| nearer((depth, kind), best)) {
                self.best = Some((depth, kind));
            }
        }
    }

    fn buildings(
        &mut self,
        map: &RenderMap,
        sites: &RenderedBuildingSites,
        picker: &VehiclePicker,
        ray: Ray3,
        segment: Segment,
        range: RangeInclusive<f32>,
        meter: &mut WorkMeter,
    ) -> Poll<Option<BuildingID>> {
        loop {
            if self.candidate.is_none() {
                let Poll::Ready(kind) = self.next(
                    map.spatial_map(),
                    segment,
                    picker.prefab_radius,
                    ProjectFilter::BUILDING,
                    meter,
                ) else {
                    return Poll::Pending;
                };
                self.candidate = kind;
                self.building = BuildingProbe::default();
            }
            let Some(kind @ ProjectKind::Building(id)) = self.candidate else {
                return Poll::Ready(self.best.and_then(|(_, kind)| kind.as_building()));
            };
            let building = &map.buildings()[id];
            let drawn = picker.building_geometry(building, Some(sites));
            let Poll::Ready(depth) =
                self.building
                    .resume(building, drawn, picker, ray, segment, range.clone(), meter)
            else {
                return Poll::Pending;
            };
            self.keep(depth, kind);
            self.candidate = None;
        }
    }

    fn roads(
        &mut self,
        spatial: &SpatialMap,
        roads: &Roads,
        ray: Ray3,
        bounds: AABB,
        limit: f32,
        meter: &mut WorkMeter,
    ) -> Poll<Option<RoadID>> {
        let Some((start, end)) = clip_pick_ray(ray, bounds, limit) else {
            return Poll::Ready(None);
        };
        let segment = ray_segment(ray, start, end);
        loop {
            if self.candidate.is_none() {
                let Poll::Ready(kind) = self.next(
                    spatial,
                    segment,
                    spatial.road_pick_padding(),
                    ProjectFilter::ROAD,
                    meter,
                ) else {
                    return Poll::Pending;
                };
                self.candidate = kind;
                self.road = DeckProbe::default();
            }
            let Some(kind @ ProjectKind::Road(id)) = self.candidate else {
                return Poll::Ready(self.best.and_then(|(_, kind)| match kind {
                    ProjectKind::Road(id) => Some(id),
                    _ => None,
                }));
            };
            let Poll::Ready(depth) = self.road.resume(&roads[id], ray, limit, meter) else {
                return Poll::Pending;
            };
            self.keep(depth, kind);
            self.candidate = None;
        }
    }
}

#[derive(Default)]
struct BuildingProbe {
    geometry: BuildingGeometry,
    unit: usize,
    local_ray: Option<Ray3>,
    face: usize,
    vertex: usize,
    vertices: usize,
    indices: usize,
    depth: Option<f32>,
}

#[derive(Default)]
enum BuildingGeometry {
    #[default]
    Start,
    Models,
    Inspect {
        generated: bool,
    },
    Shell,
}

impl BuildingProbe {
    fn resume(
        &mut self,
        building: &Building,
        drawn: PickBuilding<'_>,
        picker: &VehiclePicker,
        ray: Ray3,
        segment: Segment,
        range: RangeInclusive<f32>,
        meter: &mut WorkMeter,
    ) -> Poll<Option<f32>> {
        loop {
            self.geometry = match self.geometry {
                BuildingGeometry::Start => {
                    if !meter.spend(WorkKind::Projection, 1) {
                        return Poll::Pending;
                    }
                    if drawn.units() > 0 {
                        BuildingGeometry::Models
                    } else if !building.obb.intersects(&segment) {
                        return Poll::Ready(None);
                    } else if building.development().is_some() {
                        if !building.height.is_finite() || !building.door_pos.is_finite() {
                            return Poll::Ready(None);
                        }
                        BuildingGeometry::Inspect { generated: true }
                    } else if let Some(growable) = legacy_growable(building.kind) {
                        return Poll::Ready(placeholder_depth(
                            building,
                            ray,
                            range,
                            Some(growable),
                        ));
                    } else if flat_building_sprite(building.kind) {
                        BuildingGeometry::Shell
                    } else {
                        BuildingGeometry::Inspect { generated: false }
                    }
                }
                BuildingGeometry::Models => {
                    while self.unit < drawn.units() {
                        if self.local_ray.is_none() && !meter.spend(WorkKind::Projection, 1) {
                            return Poll::Pending;
                        }
                        if let Some((local_ray, mesh)) =
                            drawn.unit(self.unit, picker, ray, range.clone())
                        {
                            let local = self.local_ray.or_else(|| {
                                box_depth_in(local_ray, mesh.bounds, range.clone())
                                    .map(|_| local_ray)
                            });
                            if let Some(local) = local {
                                self.local_ray = Some(local);
                                while self.vertex < mesh.triangles.len() {
                                    if !meter.spend(WorkKind::Projection, 1) {
                                        return Poll::Pending;
                                    }
                                    self.test(local, &range, mesh.triangles[self.vertex]);
                                    self.vertex += 1;
                                }
                            }
                        }
                        self.unit += 1;
                        self.vertex = 0;
                        self.local_ray = None;
                    }
                    if !drawn.keeps_ground()
                        || !building.height.is_finite()
                        || !building.door_pos.is_finite()
                    {
                        return Poll::Ready(self.depth);
                    }
                    BuildingGeometry::Inspect { generated: true }
                }
                BuildingGeometry::Inspect { generated } => {
                    let mut has_shell = false;
                    while let Some((face, color)) = building.mesh.faces.get(self.face) {
                        if self.vertex == 0 {
                            if !meter.spend(WorkKind::Projection, 1) {
                                return Poll::Pending;
                            }
                            if generated {
                                if !(3..=MAX_SHELL_VERTICES).contains(&face.len())
                                    || !<[f32; 4]>::from(*color).into_iter().all(f32::is_finite)
                                {
                                    return Poll::Ready(self.depth);
                                }
                                self.vertices += face.len();
                                self.indices += 3 * (face.len() - 2);
                                if self.vertices > MAX_SHELL_VERTICES
                                    || self.indices > MAX_SHELL_INDICES
                                {
                                    return Poll::Ready(self.depth);
                                }
                            }
                            self.vertex = 1;
                        }
                        while self.vertex <= face.len() {
                            if !meter.spend(WorkKind::Projection, 1) {
                                return Poll::Pending;
                            }
                            let point = face[self.vertex - 1];
                            self.vertex += 1;
                            if generated && !point.is_finite() {
                                return Poll::Ready(self.depth);
                            }
                            if !generated && point.z > building.height + 0.2 {
                                has_shell = true;
                                break;
                            }
                        }
                        if has_shell {
                            break;
                        }
                        self.face += 1;
                        self.vertex = 0;
                    }
                    if !generated && !has_shell {
                        return Poll::Ready(placeholder_depth(building, ray, range, None));
                    }
                    self.face = 0;
                    self.vertex = 0;
                    BuildingGeometry::Shell
                }
                BuildingGeometry::Shell => {
                    while let Some((face, color)) = building.mesh.faces.get(self.face) {
                        if self.vertex == 0 {
                            if !meter.spend(WorkKind::Projection, 1) {
                                return Poll::Pending;
                            }
                            if drawn.keeps_ground() && <[f32; 4]>::from(*color) != GROUND_COLOR {
                                self.face += 1;
                                continue;
                            }
                            self.vertex = 1;
                        }
                        while self.vertex + 1 < face.len() {
                            if !meter.spend(WorkKind::Projection, 1) {
                                return Poll::Pending;
                            }
                            self.test(
                                ray,
                                &range,
                                [face[0], face[self.vertex], face[self.vertex + 1]],
                            );
                            self.vertex += 1;
                        }
                        self.face += 1;
                        self.vertex = 0;
                    }
                    return Poll::Ready(self.depth);
                }
            };
        }
    }

    fn test(&mut self, ray: Ray3, range: &RangeInclusive<f32>, [a, b, c]: [Vec3; 3]) {
        if let Some(depth) = triangle_hit(ray, a, b, c, true).filter(|depth| range.contains(depth))
        {
            self.depth = Some(self.depth.map_or(depth, |old| old.min(depth)));
        }
    }
}

fn normalize_pick_ray(ray: Ray3) -> Option<Ray3> {
    let length = ray.dir.mag();
    if !(ray.from.is_finite() && length.is_finite() && length > 0.0) {
        return None;
    }
    // A unit direction stays put: normalizing a second time would move it by
    // an ulp and make a stored pick differ from the ray that asked for it.
    if (length - 1.0).abs() <= 4.0 * f32::EPSILON {
        return Some(ray);
    }
    Some(Ray3::new(ray.from, ray.dir / length))
}

#[derive(Clone, Copy)]
pub(crate) struct PickRay {
    ray: Ray3,
    start: f32,
    end: f32,
}

impl PickRay {
    pub(crate) fn from_input(map: &Map, input: &InputMap) -> Option<Self> {
        let ray = normalize_pick_ray(input.ray?)?;
        let (start, end) = visible_pick_depth(
            map.environment().bounds(),
            ray,
            input.surface_hits(map.environment()),
        )?;
        Some(Self { ray, start, end })
    }
}

impl PickRay {
    pub(crate) fn ray(&self) -> Ray3 {
        self.ray
    }

    pub(crate) fn start(&self) -> f32 {
        self.start
    }

    /// The depths along the ray that the player can see: from the camera to the ground.
    pub(crate) fn range(&self) -> std::ops::RangeInclusive<f32> {
        self.start..=self.end
    }
}

fn ray_segment(ray: Ray3, start: f32, end: f32) -> Segment {
    Segment::new(
        (ray.from + ray.dir * start).xy(),
        (ray.from + ray.dir * end).xy(),
    )
}

fn instance_ray(ray: Ray3, transform: Transform) -> Option<Ray3> {
    // Match the instanced mesh shader's local axes, grade and uniform scale.
    let scale = transform.dir.mag();
    let forward = transform.dir.try_normalize()?;
    let left = (-forward.perp_up()).try_normalize()?;
    let up = forward.cross(left);
    let local = |v: Vec3| vec3(v.dot(forward), v.dot(left), v.dot(up)) / scale;
    Some(Ray3::new(local(ray.from - transform.pos), local(ray.dir)))
}

fn instance_depth(ray: Ray3, transform: Transform, bounds: AABB3) -> Option<f32> {
    box_depth(instance_ray(ray, transform)?, bounds)
}

pub(crate) fn box_depth(ray: Ray3, bounds: AABB3) -> Option<f32> {
    box_depth_in(ray, bounds, 0.0..=f32::INFINITY)
}

fn box_depth_in(ray: Ray3, bounds: AABB3, range: RangeInclusive<f32>) -> Option<f32> {
    // Slabs parallel to the ray still admit points lying exactly on the box.
    let (mut start, mut end) = range.into_inner();
    for (origin, speed, low, high) in [
        (ray.from.x, ray.dir.x, bounds.ll.x, bounds.ur.x),
        (ray.from.y, ray.dir.y, bounds.ll.y, bounds.ur.y),
        (ray.from.z, ray.dir.z, bounds.ll.z, bounds.ur.z),
    ] {
        if speed == 0.0 {
            if !(low..=high).contains(&origin) {
                return None;
            }
        } else {
            let a = (low - origin) / speed;
            let b = (high - origin) / speed;
            start = start.max(a.min(b));
            end = end.min(a.max(b));
        }
    }
    (start <= end).then_some(start)
}

fn pick_radius(bounds: AABB3, transform: Transform) -> f32 {
    bounds.ll.abs().max(bounds.ur.abs()).mag() * transform.dir.mag()
}

fn legacy_growable(kind: BuildingKind) -> Option<&'static GrowableCompanyPrototype> {
    let BuildingKind::GoodsCompany(id) = kind else {
        return None;
    };
    try_prototype(GrowableCompanyID::from(id)).filter(|proto| proto.growable)
}

pub(crate) struct PickMesh {
    pub(crate) bounds: AABB3,
    triangles: Vec<[Vec3; 3]>,
}

impl PickMesh {
    pub(crate) fn load(assets: &Path, path: &Path) -> Option<Self> {
        use engine::meshload::{find_nodes, load_mesh_geometry};
        let (document, buffers) = load_mesh_geometry(assets, path).ok()?;
        let scene = document.default_scene()?;
        let mut triangles = Vec::new();
        // Both vehicle and prefab instances draw the first mesh LOD.
        for (node, lod, _, transform, _) in
            find_nodes(&scene, |id| document.nodes().nth(id).unwrap())
        {
            let Some(mesh) = node.mesh().filter(|_| lod == 0) else {
                continue;
            };
            for primitive in mesh.primitives() {
                primitive.material().index()?;
                let reader = primitive.reader(|b| Some(&buffers.get(b.index())?.0[..b.length()]));
                let (Some(positions), Some(normals), Some(uv), Some(indices)) = (
                    reader.read_positions(),
                    reader.read_normals(),
                    reader.read_tex_coords(0),
                    reader.read_indices(),
                ) else {
                    continue;
                };
                let vertices: Vec<_> = positions
                    .zip(normals)
                    .zip(uv.into_f32())
                    .map(|((point, _), _)| {
                        let point = transform * Vec3::from(point).w(1.0);
                        point.xyz() / point.w
                    })
                    .collect();
                let indices: Vec<_> = indices.into_u32().collect();
                triangles.extend(indices.chunks_exact(3).filter_map(|tri| {
                    Some([
                        *vertices.get(tri[0] as usize)?,
                        *vertices.get(tri[1] as usize)?,
                        *vertices.get(tri[2] as usize)?,
                    ])
                }));
            }
        }
        let first = triangles.first()?[0];
        let bounds = triangles
            .iter()
            .flatten()
            .copied()
            .fold(AABB3::new(first, first), AABB3::union_vec);
        Some(Self { bounds, triangles })
    }

    fn depth(&self, ray: Ray3, range: RangeInclusive<f32>) -> Option<f32> {
        box_depth_in(ray, self.bounds, range.clone())?;
        self.triangles
            .iter()
            .filter_map(|&[a, b, c]| triangle_hit(ray, a, b, c, true))
            .filter(|depth| range.contains(depth))
            .min_by(f32::total_cmp)
    }
}

fn building_shell_depth(building: &Building, ray: Ray3, range: RangeInclusive<f32>) -> Option<f32> {
    if building.development().is_some() {
        return PreparedShell::new(building)?.ray_depth(ray, range);
    }
    let growable = legacy_growable(building.kind);
    let has_shell = building
        .mesh
        .faces
        .iter()
        .flat_map(|(face, _)| face)
        .any(|point| point.z > building.height + 0.2);
    let flat_sprite = flat_building_sprite(building.kind);
    if growable.is_none() && (has_shell || flat_sprite) {
        return building
            .mesh
            .faces
            .iter()
            .flat_map(|(face, _)| face_fan(face.len()).map(move |tri| tri.map(|i| face[i])))
            .filter_map(|[a, b, c]| triangle_hit(ray, a, b, c, true))
            .filter(|depth| range.contains(depth))
            .min_by(f32::total_cmp);
    }

    placeholder_depth(building, ray, range, growable)
}

fn building_transform(building: &Building) -> Option<Transform> {
    let center = building.obb.center().z(building.height);
    Some(Transform::new_dir(
        center,
        building.obb.axis()[0].try_normalize()?.z0(),
    ))
}

fn flat_building_sprite(kind: BuildingKind) -> bool {
    let BuildingKind::GoodsCompany(id) = kind else {
        return false;
    };
    try_prototype(id).is_some_and(|proto| {
        matches!(proto.asset, RenderAsset::Sprite { .. })
            && proto.zone.is_none()
            && proto.storage.is_none()
            && try_prototype(ServiceID::from(id)).is_none()
    })
}

fn placeholder_depth(
    building: &Building,
    ray: Ray3,
    range: RangeInclusive<f32>,
    growable: Option<&'static GrowableCompanyPrototype>,
) -> Option<f32> {
    // The legacy renderer uses this volume for growable and placeholder buildings.
    let [width, length] = building.obb.axis().map(Vec2::mag);
    let height = (width.min(length) * 0.45).clamp(3.0, 18.0)
        * (1.0 + f32::from(growable.map_or(0, |proto| proto.level.saturating_sub(1))) * 0.45);
    let bounds = AABB3::new(
        vec3(-width * 0.5, -length * 0.5, 0.0),
        vec3(width * 0.5, length * 0.5, height),
    );
    instance_depth(ray, building_transform(building)?, bounds).filter(|depth| range.contains(depth))
}

// The orbit camera's maximum normal eye offset is about 1.7 km.
const GROWABLE_PICK_RANGE_M: f32 = 4096.0;

fn pick_query_bounds(segment: Segment, padding: f32) -> impl Iterator<Item = AABB> {
    // Follow the ray in short boxes so diagonal work grows with ray length.
    // Wider boxes take longer steps to limit overlap between adjacent queries.
    let step_m = 50.0 + 2.0 * padding;
    let steps = (segment.src.distance(segment.dst) / step_m).ceil().max(1.0) as u32;
    (0..steps).map(move |step| {
        let first = segment.src.lerp(segment.dst, step as f32 / steps as f32);
        let last = segment
            .src
            .lerp(segment.dst, (step + 1) as f32 / steps as f32);
        Segment::new(first, last).bbox().expand(padding)
    })
}

fn visible_pick_depth(bounds: AABB, ray: Ray3, hits: SurfaceHits) -> Option<(f32, f32)> {
    let limit = hits.nearest().map_or(GROWABLE_PICK_RANGE_M, |point| {
        ((point - ray.from).dot(ray.dir)).min(GROWABLE_PICK_RANGE_M)
    });
    clip_pick_ray(ray, bounds, limit)
}

fn clip_pick_ray(ray: Ray3, bounds: AABB, limit: f32) -> Option<(f32, f32)> {
    let mut start = 0.0_f32;
    let mut end = limit;
    for (origin, speed, low, high) in [
        (ray.from.x, ray.dir.x, bounds.ll.x, bounds.ur.x),
        (ray.from.y, ray.dir.y, bounds.ll.y, bounds.ur.y),
    ] {
        if speed == 0.0 {
            if !(low..=high).contains(&origin) {
                return None;
            }
        } else {
            let a = (low - origin) / speed;
            let b = (high - origin) / speed;
            start = start.max(a.min(b));
            end = end.min(a.max(b));
        }
    }
    (start <= end).then_some((start, end))
}

/// The concrete the simulation lays around a shell: its walkway and retaining skirts. A model
/// replaces the walls and roof but stands on this ground. The colour is the one
/// `GrowableFormFit` meshes them in (`growable_shell.rs`, `let concrete`).
pub(crate) const GROUND_COLOR: [f32; 4] = [0.37, 0.37, 0.37, 1.0];

const MAX_SHELL_VERTICES: usize = 1_536;
const MAX_SHELL_INDICES: usize = 2_304;

/// The bounded, world-space surface view shared by the renderer and hand tool.
pub(crate) struct PreparedShell<'a> {
    building: &'a Building,
    pub(crate) panel_budget: usize,
}

impl<'a> PreparedShell<'a> {
    pub(crate) fn new(building: &'a Building) -> Option<Self> {
        building.development()?;
        if !building.height.is_finite() || !building.door_pos.is_finite() {
            return None;
        }
        let mut shell = Self {
            building,
            panel_budget: 0,
        };
        let mut vertices = 0;
        let mut indices = 0;
        for (face, color) in shell.raw_faces() {
            if !(3..=MAX_SHELL_VERTICES).contains(&face.len()) {
                return None;
            }
            vertices += face.len();
            indices += 3 * (face.len() - 2);
            if vertices > MAX_SHELL_VERTICES
                || indices > MAX_SHELL_INDICES
                || !face.iter().all(|p| p.is_finite())
                || !<[f32; 4]>::from(color).into_iter().all(f32::is_finite)
            {
                return None;
            }
        }
        if vertices == 0 {
            return None;
        }
        shell.panel_budget =
            ((MAX_SHELL_VERTICES - vertices) / 4).min((MAX_SHELL_INDICES - indices) / 6);
        Some(shell)
    }

    fn raw_faces(&self) -> impl Iterator<Item = (&[Vec3], LinearColor)> {
        self.building
            .mesh
            .faces
            .iter()
            .map(|(face, color)| (face.as_slice(), *color))
    }

    pub(crate) fn base_z(&self) -> f32 {
        self.building.height
    }

    pub(crate) fn door(&self) -> Vec3 {
        self.building.door_pos
    }

    pub(crate) fn faces(&self) -> impl Iterator<Item = (&[Vec3], Vec3, LinearColor)> {
        self.raw_faces().filter_map(|(face, color)| {
            let normal = face_fan(face.len()).find_map(|[a, b, c]| {
                (face[b] - face[a])
                    .cross(face[c] - face[a])
                    .try_normalize()
                    .filter(|normal| normal.is_finite() && normal.mag2() > 0.0)
            })?;
            Some((face, normal, color))
        })
    }

    fn ray_depth(&self, ray: Ray3, depth: RangeInclusive<f32>) -> Option<f32> {
        self.ray_hit(ray, depth).map(|(hit, _)| hit)
    }

    /// The nearest hit on the shell's ground alone, which a model leaves drawn.
    fn ground_depth(&self, ray: Ray3, depth: RangeInclusive<f32>) -> Option<f32> {
        self.faces()
            .filter(|(_, _, color)| <[f32; 4]>::from(*color) == GROUND_COLOR)
            .flat_map(|(face, _, _)| face_fan(face.len()).map(move |tri| tri.map(|i| face[i])))
            .filter_map(|[a, b, c]| triangle_hit(ray, a, b, c, true))
            .filter(|hit| depth.contains(hit))
            .min_by(f32::total_cmp)
    }

    fn ray_hit(&self, ray: Ray3, depth: RangeInclusive<f32>) -> Option<(f32, Vec3)> {
        self.faces()
            .flat_map(|(face, normal, _)| {
                face_fan(face.len()).map(move |tri| (tri.map(|index| face[index]), normal))
            })
            .filter_map(|([a, b, c], normal)| {
                triangle_hit(ray, a, b, c, true).map(|hit| (hit, normal))
            })
            .filter(|(hit, _)| depth.contains(hit))
            .min_by(|(a, _), (b, _)| a.total_cmp(b))
    }
}

/// Verify the camera ray used by the scripted tower selection.
pub(crate) fn tower_pick_geometry(
    map: &Map,
    ray: Ray3,
    selected: &Building,
    background: Option<&Building>,
) -> bool {
    let hits = SurfaceHits::cast(map.environment(), ray);
    let Some((start, end)) = visible_pick_depth(map.environment().bounds(), ray, hits) else {
        return false;
    };
    let Some((depth, normal)) =
        PreparedShell::new(selected).and_then(|shell| shell.ray_hit(ray, start..=end))
    else {
        return false;
    };
    match background {
        Some(building) => {
            normal.z > 0.95
                && PreparedShell::new(building)
                    .and_then(|shell| shell.ray_depth(ray, start..=end))
                    .is_some_and(|hit| hit > depth)
        }
        None => hits.nearest().is_none() && normal.z.abs() < 0.1,
    }
}

pub(crate) fn face_fan(vertices: usize) -> impl Iterator<Item = [usize; 3]> {
    (1..vertices.saturating_sub(1)).map(|i| [0, i, i + 1])
}

/// Resumable exact deck hit for consumers outside the hand tool. Each page must
/// use the same map source and ray.
#[derive(Default)]
pub(crate) struct RoadPick(SpatialSearch);

impl RoadPick {
    pub(crate) fn resume(
        &mut self,
        map: &Map,
        ray: Ray3,
        surface: Option<Vec3>,
        meter: &mut WorkMeter,
    ) -> Poll<Option<RoadID>> {
        let Some(ray) = normalize_pick_ray(ray) else {
            return Poll::Ready(None);
        };
        let limit = surface.map_or(f32::MAX, |pos| (pos - ray.from).dot(ray.dir));
        self.0.roads(
            map.spatial_map(),
            map.roads(),
            ray,
            map.environment().bounds(),
            limit,
            meter,
        )
    }
}

/// Compatibility entry point for single-shot scripted and direct callers.
pub(crate) fn pick_road(map: &Map, ray: Ray3, terrain: Option<Vec3>) -> Option<RoadID> {
    let mut pick = RoadPick::default();
    loop {
        let mut meter = crate::gui::overlays::cache::reference_frame_meter();
        if let Poll::Ready(hit) = pick.resume(map, ray, terrain, &mut meter) {
            return hit;
        }
    }
}

#[cfg(test)]
fn road_hit(road: &Road, ray: Ray3, limit: f32, mesh: &mut Tesselator<'_>) -> Option<f32> {
    polyline_hit(road.interfaced_points(), road.width, ray, limit, mesh)
}

fn polyline_hit(
    points: &geom::PolyLine3,
    width: f32,
    ray: Ray3,
    limit: f32,
    mesh: &mut Tesselator<'_>,
) -> Option<f32> {
    let first = points.first_dir()?.xy();
    let last = points.last_dir()?.xy();
    // Use the renderer's tessellator so the triangles follow the deck's mitered joins and grade.
    mesh.vertices.clear();
    mesh.indices.clear();
    mesh.draw_polyline_with_dir(points.as_slice(), first, last, width);

    mesh.indices
        .chunks_exact(3)
        .filter_map(|indices| {
            let point = |i: usize| Vec3::from(mesh.vertices[indices[i] as usize].position);
            triangle_hit(ray, point(0), point(1), point(2), false)
                .filter(|depth| (0.0..=limit).contains(depth))
        })
        .min_by(f32::total_cmp)
}

pub(crate) fn triangle_hit(
    ray: Ray3,
    a: Vec3,
    b: Vec3,
    c: Vec3,
    cull_backface: bool,
) -> Option<f32> {
    let ab = b - a;
    let ac = c - a;
    let cross = ray.dir.cross(ac);
    let det = ab.dot(cross);
    // The lit mesh pipeline treats counter-clockwise winding as front-facing.
    let facing = if cull_backface { det } else { det.abs() };
    if facing <= f32::EPSILON {
        return None;
    }
    let origin = ray.from - a;
    let u = origin.dot(cross) / det;
    let side = origin.cross(ab);
    let v = ray.dir.dot(side) / det;
    (u >= 0.0 && v >= 0.0 && u + v <= 1.0).then(|| ac.dot(side) / det)
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::rendering::building_models::{Placement, RenderedModel};
    use geom::vec3;
    use scenarios::ScenarioCtx;
    use simulation::map::{LanePatternBuilder, MapProject};
    use simulation::transportation::{spawn_driving_vehicle, VehicleKind};
    use simulation::SimulationOptions;

    use common::saveload::{Bincode, Encoder};
    use geom::{vec2, LinearColor, OBB};
    use simulation::map::{
        procgen::ColoredMesh, Building, BuildingKind, Buildings, Density, Environment,
        GrowableDevelopment, GrowableSiteState, Intersections, Lanes, LotOrigin, Lots,
        ParkingSpots, Roads, ZoneCell, ZoneKind,
    };
    use std::collections::BTreeMap;

    // Exercise deserialized shell faces with the live map's rebuilt spatial index.
    pub(crate) fn profiled_house(
        id: BuildingID,
        obb: OBB,
        mesh: ColoredMesh,
        height: f32,
        roof_z: f32,
    ) -> Building {
        let development = GrowableDevelopment {
            zone: ZoneCell {
                kind: ZoneKind::Residential,
                density: Density::High,
            },
            level: 1,
            floors: 10,
            roof_z,
            approved_value_band: 0,
            frozen_shell: None,
            home: None,
            planned_jobs: 0,
            site: GrowableSiteState::Active,
            business: None,
        };
        let door = ((obb.corners[0] + obb.corners[1]) * 0.5).z(height);
        Bincode::decode(
            &Bincode::encode(&(
                id,
                door,
                BuildingKind::House,
                mesh,
                obb,
                height,
                None::<simulation::map::Zone>,
                None::<RoadID>,
                Some(development),
            ))
            .unwrap(),
        )
        .unwrap()
    }

    pub(crate) fn map_with_buildings(environment: Environment, buildings: Buildings) -> Map {
        #[derive(serde::Serialize)]
        struct MapSnapshot {
            roads: Roads,
            intersections: Intersections,
            buildings: Buildings,
            lanes: Lanes,
            parking: ParkingSpots,
            lots: Lots,
            environment: Environment,
            external_train_stations: Vec<BuildingID>,
        }
        let snapshot = MapSnapshot {
            roads: Default::default(),
            intersections: Default::default(),
            buildings,
            lanes: Default::default(),
            parking: Default::default(),
            lots: Default::default(),
            environment,
            external_train_stations: Vec::new(),
        };
        Bincode::decode(
            &Bincode::encode(&(snapshot, BTreeMap::<BuildingID, LotOrigin>::new())).unwrap(),
        )
        .unwrap()
    }

    fn tower(id: BuildingID, x: f32, roof_z: f32) -> Building {
        let footprint = OBB::from(&AABB::new_ll_ur(vec2(x, 90.0), vec2(x + 20.0, 110.0)));
        let ground = footprint.corners.map(|p| p.z(-4.0));
        let roof = footprint.corners.map(|p| p.z(roof_z));
        let mut faces = vec![(roof.to_vec(), LinearColor::WHITE)];
        for i in 0..4 {
            let j = (i + 1) % 4;
            faces.push((
                vec![ground[i], ground[j], roof[j], roof[i]],
                LinearColor::WHITE,
            ));
        }
        profiled_house(id, footprint, ColoredMesh { faces }, -4.0, roof_z)
    }

    fn dry_environment() -> Environment {
        let mut env = Environment::new(1, 1);
        env.terrain_apply(env.bounds(), |_| -4.0);
        env
    }

    fn click_building(sim: &Simulation, ray: Ray3, input_map: &Map) -> Option<BuildingID> {
        crate::init::init();
        let ui = UiWorld::with_defaults();
        let mut input = ui.write::<InputMap>();
        input.just_act.insert(InputAction::Select);
        input.set_world_ray(Some(ray), input_map, false);
        drop(input);
        selectable(sim, &ui);
        let selected = ui.read::<InspectedBuilding>().e;
        selected
    }

    fn rail_pick_fixture(stock: &[RollingStockID]) -> Simulation {
        use simulation::world_command::WorldCommand;

        let mut ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 2,
            ..SimulationOptions::LEGACY
        });
        let lane = {
            let mut map = ctx.sim.write::<Map>();
            let endpoint = |x| MapProject {
                pos: vec3(x, 100.0, 50.0),
                kind: ProjectKind::Ground,
            };
            let (_, road) = map
                .make_connection(
                    endpoint(60.0),
                    endpoint(360.0),
                    None,
                    &LanePatternBuilder {
                        rail: true,
                        ..Default::default()
                    }
                    .build(),
                )
                .unwrap();
            let (lane, _) = map
                .get(road)
                .unwrap()
                .lanes_iter()
                .find(|&(_, kind)| kind == simulation::map::LaneKind::Rail)
                .unwrap();
            lane
        };
        WorldCommand::SpawnTrain {
            wagons: stock.to_vec(),
            lane,
            dist: 180.0,
        }
        .apply(&mut ctx.sim);
        ctx.sim
    }

    fn test_assets() -> &'static Path {
        Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../assets"))
    }

    #[test]
    fn client_max_crossing_vehicles_and_train_picking_use_displayed_poses() {
        let stock = ["locomotive", "freight-wagon"].map(RollingStockID::new);
        let mut sim = rail_pick_fixture(&stock);
        let (part, wagon) = sim
            .world()
            .wagons
            .iter()
            .find(|(_, wagon)| wagon.wagon.rolling_stock == stock[1])
            .unwrap();
        let train = wagon.itfollower.leader;
        let rail_pose = wagon.trans;
        let visible_road = vec3(80.0, 80.0, 100.0);
        let other_road = vec3(110.0, 80.0, 100.0);
        let car =
            spawn_driving_vehicle(&mut sim, VehicleKind::Car, Transform::new(other_road)).unwrap();
        let crossing =
            spawn_driving_vehicle(&mut sim, VehicleKind::Car, Transform::new(visible_road))
                .unwrap();
        sim.world_mut_unchecked().wagons[part].trans.pos.y += 60.0;
        let mut picker = VehiclePicker::default();
        picker.load_pick_meshes(test_assets());
        let stamp = ViewStamp {
            generation: 4,
            view_seq: 7,
            completed_step: 100,
            sample_time: std::time::Instant::now(),
            map_epoch: 2,
        };
        let map = Arc::new(sim.map().render_snapshot());
        let mut camera = Camera::new(visible_road, 800.0, 600.0);
        camera.update();
        picker.record_displayed(stamp, camera, map, None).extend([
            DisplayedVehicle {
                part: car.into(),
                entity: car.into(),
                kind: crate::rendering::world_snapshot::ActorKind::Car,
                transform: Transform::new(visible_road),
            },
            DisplayedVehicle {
                part: crossing.into(),
                entity: crossing.into(),
                kind: crate::rendering::world_snapshot::ActorKind::Car,
                transform: Transform::new(other_road),
            },
            DisplayedVehicle {
                part: part.into(),
                entity: train.into(),
                kind: crate::rendering::world_snapshot::ActorKind::RollingStock(stock[1]),
                transform: rail_pose,
            },
        ]);
        let (screen, _) = camera.project(visible_road);
        let ray = picker.displayed_ray(screen, stamp.generation).unwrap();
        assert!(picker.displayed_ray(screen, stamp.generation + 1).is_none());
        assert_eq!(
            resume_displayed(&picker, ray, stamp.generation).map(|hit| hit.entity),
            Some(car.into())
        );
        let mut input = InputMap::default();
        input.ray = Some(Ray3::new(visible_road.up(24.0), -Vec3::Z));
        let car_hit = picker.pick(&sim, &input).map(|hit| hit.entity);
        input.ray = Some(Ray3::new(rail_pose.pos.up(24.0), -Vec3::Z));
        let train_hit = picker.pick(&sim, &input).map(|hit| hit.entity);
        assert_eq!((car_hit, train_hit), (Some(car.into()), Some(train.into())));
        let mut hover = crate::debug_gui::VehicleHover::default();
        let now = std::time::Instant::now();
        for _ in 0..256 {
            hover.update_displayed(&picker, &sim, Some(ray), stamp.generation, now);
            if hover.has_hit() {
                break;
            }
        }
        assert!(hover.has_hit());
        sim.world_mut_unchecked().vehicles.remove(car);
        // The old hit stays up while the new pick pages, then is replaced.
        for _ in 0..256 {
            hover.update_displayed(&picker, &sim, Some(ray), stamp.generation, now);
            if !hover.has_hit() {
                break;
            }
        }
        assert!(!hover.has_hit());
        let hit = resume_displayed(&picker, ray, stamp.generation).unwrap();
        assert!(!hit.valid_in(&sim));
    }

    /// The displayed pick yields on its frame grant; repeated calls resume it.
    fn resume_displayed(picker: &VehiclePicker, ray: Ray3, generation: u64) -> Option<VehicleHit> {
        (0..256)
            .find_map(|_| match picker.pick_displayed(ray, generation) {
                Poll::Ready(hit) => Some(hit),
                Poll::Pending => None,
            })
            .flatten()
    }

    #[test]
    fn vehicle_destination_pick_uses_rendered_rail_stock() {
        let stock =
            ["locomotive", "freight-wagon", "passenger-emu-middle"].map(RollingStockID::new);
        let sim = rail_pick_fixture(&stock);
        let train = sim.world().trains.keys().next().unwrap();
        let mut input = InputMap::default();
        let mut picker = VehiclePicker::default();
        picker.load_pick_meshes(test_assets());
        for (&stock, offset) in stock.iter().skip(1).zip([8.0, 13.5]) {
            let wagon = sim
                .world()
                .wagons
                .values()
                .find(|wagon| wagon.wagon.rolling_stock == stock)
                .unwrap();
            let end = wagon.trans.pos + wagon.trans.dir * offset;
            input.ray = Some(Ray3::new(end.up(18.0), -Vec3::Z));
            assert_eq!(
                picker.pick(&sim, &input).map(|hit| hit.entity),
                Some(train.into()),
                "{stock:?}"
            );
        }
    }

    fn assert_rail_end_pick(stock: &str, visible_end: Vec3) {
        let sim = rail_pick_fixture(&[RollingStockID::new(stock)]);
        let (part, wagon) = sim.world().wagons.iter().next().unwrap();
        let train = wagon.itfollower.leader;
        let center = wagon.trans.pos;
        let forward = wagon.trans.dir;
        let left = -forward.perp_up().normalize();
        let up = forward.cross(left);
        let world_end =
            center + forward * visible_end.x + left * visible_end.y + up * visible_end.z;
        let mut input = InputMap::default();
        input.ray = Some(Ray3::new(world_end + up * 18.0, -up));
        let mut picker = VehiclePicker::default();
        picker.load_pick_meshes(test_assets());
        assert_eq!(
            picker.pick(&sim, &input).map(|hit| (hit.entity, hit.part)),
            Some((train.into(), part.into())),
        );
    }

    #[test]
    fn service_models_are_pickable_at_their_rendered_pose() {
        use prototypes::GoodsCompanyID;

        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let mut picker = VehiclePicker::default();
        picker.load_pick_meshes(test_assets());
        for name in [
            "fire-station",
            "police-station",
            "clinic",
            "school",
            "garbage-depot",
            "park",
            "water-pump",
            "sewage-outlet",
        ] {
            let kind = BuildingKind::GoodsCompany(GoodsCompanyID::new(name));
            let mesh = picker
                .building_meshes
                .get(&kind)
                .unwrap_or_else(|| panic!("{name} has no pick mesh"));
            // Not a height check: a lower model under the same name is a valid swap.
            assert!(mesh.bounds.ur.z > 2.0, "{name}: {:?}", mesh.bounds);
            let center = mesh.bounds.center();
            let ray = Ray3::new(vec3(center.x, center.y, 40.0), -Vec3::Z);
            assert!(mesh.depth(ray, 0.0..=40.0).is_some(), "{name}");
        }
    }

    #[test]
    fn a_zoned_lot_is_picked_on_the_model_it_is_drawn_with() {
        use crate::rendering::building_models::tests::profiled;

        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let mut picker = VehiclePicker::default();
        picker.load_pick_meshes(test_assets());
        let building = profiled(
            ZoneKind::Residential,
            Density::Low,
            GrowableSiteState::Active,
        );
        let placed = placement(BuildingModels::get(), &building).unwrap();
        // The model is the whole house, 6 to 10 m of it standing on the 3 m grade at 0.9: a
        // click on its upper floors hits, one beside the ground does not.
        let down = |at: Vec2| Ray3::new(at.z(60.0), -Vec3::Z);
        let hit = |at: Vec2| {
            picker.depth_of_building(
                &building,
                down(at),
                0.0..=100.0,
                picker.building_geometry(&building, None),
            )
        };
        let depth = hit(placed.pos.xy()).expect("the model is pickable");
        assert!(60.0 - depth > 3.0 + 3.0, "hit at z {}", 60.0 - depth);
        assert!(hit(placed.pos.xy() + vec2(60.0, 0.0)).is_none());
        // A model whose file cannot be read is not drawn, so it is not picked either.
        picker.model_assets = PathBuf::from("/nonexistent");
        picker.model_meshes = BuildingModels::get()
            .models()
            .iter()
            .map(|_| OnceLock::new())
            .collect();
        assert!(matches!(
            picker.building_geometry(&building, None),
            PickBuilding::Shell
        ));
    }

    #[test]
    fn displayed_picks_leave_missed_units_cold() {
        use simulation::map::{CanonicalPosition, SubscriberChunkID};

        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let models = BuildingModels::get();
        let model = models
            .models()
            .iter()
            .position(|m| m.row.as_deref() == Some("mid"))
            .unwrap();
        let mut buildings = Buildings::default();
        let id = buildings.insert_with_key(|id| {
            let footprint = OBB::new(vec2(90.0, 90.0), Vec2::Y, 20.0, 30.0);
            profiled_house(id, footprint, ColoredMesh::default(), 0.0, 8.0)
        });
        let chunk = SubscriberChunkID::new(buildings[id].canonical_position());
        let site = RenderedSite::load(
            models,
            vec![Placement {
                model,
                pos: vec3(82.0, 90.0, 8.0),
                dir: Vec3::X,
                tint: LinearColor::WHITE,
                keeps_ground: false,
            }],
            |_| {
                Some(RenderedModel {
                    baked: true,
                    pick_bounds: Some(AABB3::new(vec3(-5.0, -8.0, 0.0), vec3(5.0, 8.0, 16.0))),
                })
            },
        )
        .unwrap();
        let mut sites = RenderedBuildingSites::default();
        sites.replace(chunk, Arc::new([(id, site)].into_iter().collect()));
        let map = Arc::new(map_with_buildings(dry_environment(), buildings).render_snapshot());
        let stamp = ViewStamp {
            generation: 1,
            view_seq: 0,
            completed_step: 0,
            sample_time: std::time::Instant::now(),
            map_epoch: 0,
        };
        let car_pos = vec3(98.0, 90.0, 2.0);
        let camera = Camera::new(car_pos.up(26.0), 800.0, 600.0);
        let ray = Ray3::new(car_pos.up(26.0), -Vec3::Z);
        let mut sim = Simulation::new_authored_flat(2, 41).unwrap();
        let car =
            spawn_driving_vehicle(&mut sim, VehicleKind::Car, Transform::new(car_pos)).unwrap();
        let hand_target = |picker: &VehiclePicker, ray| {
            let mut click = picker.hand_pick(ray, stamp.generation).unwrap();
            (0..256).find_map(|_| {
                let mut meter = crate::gui::overlays::cache::reference_frame_meter();
                match click.resume(picker, &mut meter) {
                    Poll::Pending => None,
                    Poll::Ready((_, _, target)) => Some(target),
                }
            })
        };
        for hover in [false, true] {
            let mut picker = VehiclePicker::default();
            picker.model_assets = test_assets().to_path_buf();
            picker.baked_model_meshes = (0..=model).map(|_| OnceLock::new()).collect();
            picker
                .record_displayed(stamp, camera, map.clone(), Some(sites.clone()))
                .extend([DisplayedVehicle {
                    part: car.into(),
                    entity: car.into(),
                    kind: ActorKind::Car,
                    transform: Transform::new(car_pos),
                }]);
            if hover {
                assert_eq!(
                    resume_displayed(&picker, ray, stamp.generation).map(|hit| hit.entity),
                    Some(car.into())
                );
            } else {
                assert!(
                    matches!(hand_target(&picker, ray), Some(HandTarget::Vehicle(hit)) if hit.entity == car.into())
                );
            }
            assert!(
                picker.baked_model_meshes[model].get().is_none(),
                "hover={hover}"
            );
            let roof = Ray3::new(vec3(82.0, 90.0, 28.0), -Vec3::Z);
            assert!(
                matches!(hand_target(&picker, roof), Some(HandTarget::Building(hit)) if hit == id)
            );
            assert!(matches!(
                picker.baked_model_meshes[model].get(),
                Some(Some(_))
            ));
        }
    }

    #[test]
    fn displayed_terrace_units_are_pickable_and_share_the_restore_count() {
        use crate::rendering::building_models::RenderedSite;
        use crate::rendering::building_props::terrace_prop_name;
        use simulation::map::{CanonicalPosition, SubscriberChunkID};

        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let models = BuildingModels::get();
        let model = models
            .models()
            .iter()
            .position(|model| model.row.as_deref() == Some("mid"))
            .unwrap();
        let mut buildings = Buildings::default();
        let id = buildings.insert_with_key(|id| {
            let footprint = OBB::new(vec2(90.0, 90.0), Vec2::Y, 20.0, 30.0);
            profiled_house(id, footprint, ColoredMesh::default(), 0.0, 8.0)
        });
        let building = &buildings[id];
        let placements = [82.0, 90.0, 98.0].map(|x| Placement {
            model,
            pos: vec3(x, 90.0, 8.0),
            dir: Vec3::X,
            tint: LinearColor::WHITE,
            keeps_ground: true,
        });
        let site = RenderedSite::load(models, placements.to_vec(), |_| {
            Some(RenderedModel {
                baked: true,
                pick_bounds: Some(AABB3::new(vec3(-2.0, -2.0, 0.0), vec3(2.0, 2.0, 0.0))),
            })
        })
        .unwrap();
        let model_key = site.prop_key.clone();
        let chunk = SubscriberChunkID::new(building.canonical_position());
        let mut sites = RenderedBuildingSites::default();
        sites.replace(chunk, Arc::new([(id, site)].into_iter().collect()));

        let mut picker = VehiclePicker::default();
        picker.baked_model_meshes = (0..=model).map(|_| OnceLock::new()).collect();
        picker.baked_model_meshes[model]
            .set(Some(PickMesh {
                bounds: AABB3::new(vec3(-2.0, -2.0, 0.0), vec3(2.0, 2.0, 0.0)),
                triangles: vec![[
                    vec3(-2.0, -2.0, 0.0),
                    vec3(2.0, -2.0, 0.0),
                    vec3(0.0, 2.0, 0.0),
                ]],
            }))
            .ok()
            .unwrap();
        let map = map_with_buildings(dry_environment(), buildings);
        let stamp = ViewStamp {
            generation: 1,
            view_seq: 0,
            completed_step: 0,
            sample_time: std::time::Instant::now(),
            map_epoch: 0,
        };
        let camera = Camera::new(vec3(90.0, 90.0, 25.0), 800.0, 600.0);
        picker.record_displayed(stamp, camera, Arc::new(map.render_snapshot()), Some(sites));
        let ray = Ray3::new(vec3(98.0, 90.0, 28.0), -Vec3::Z);
        assert_eq!(
            picker.building_before(&map, ray, 0.0, 30.0),
            Some((20.0, id))
        );
        let mut click = picker.hand_pick(ray, stamp.generation).unwrap();
        let mut meter = crate::gui::overlays::cache::reference_frame_meter();
        assert!(matches!(click.resume(&picker, &mut meter),
            Poll::Ready((_, _, HandTarget::Building(winner))) if winner == id
        ));

        let building = map.get(id).unwrap();
        let mut removed = RemovedProps::default();
        for unit in [0, 2] {
            let name = terrace_prop_name(unit, "prop_bench_01");
            assert!(removed.remove(id, &model_key, &name));
        }
        assert_eq!(picker.removed_prop_count(building, &removed), 2);
        assert_eq!(removed.restore(id), 2);
        assert_eq!(picker.removed_prop_count(building, &removed), 0);
    }

    #[test]
    fn the_walkway_a_model_stands_in_is_picked_with_its_building() {
        use crate::rendering::building_models::tests::profiled;

        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let mut picker = VehiclePicker::default();
        picker.load_pick_meshes(test_assets());
        let mut building = profiled(
            ZoneKind::Residential,
            Density::Low,
            GrowableSiteState::Active,
        );
        // The model stands on x 12..30; the shell keeps a walkway on the street side of it, and
        // its own massing (not drawn: the model replaces it) well off to the other side.
        let quad = |x: [f32; 2], z: f32| {
            vec![
                vec3(x[0], 41.0, z),
                vec3(x[1], 41.0, z),
                vec3(x[1], 59.0, z),
                vec3(x[0], 59.0, z),
            ]
        };
        building
            .mesh
            .faces
            .push((quad([6.0, 12.0], 3.0), GROUND_COLOR.into()));
        building
            .mesh
            .faces
            .push((quad([40.0, 50.0], 9.0), LinearColor::WHITE));
        let hit = |at: Vec2| {
            picker.depth_of_building(
                &building,
                Ray3::new(at.z(60.0), -Vec3::Z),
                0.0..=100.0,
                picker.building_geometry(&building, None),
            )
        };
        // Nothing is parsed at load: the first hover over a model reads only that one.
        let parsed = |picker: &VehiclePicker| {
            picker
                .model_meshes
                .iter()
                .filter(|mesh| mesh.get().is_some())
                .count()
        };
        assert_eq!(parsed(&picker), 0);
        assert!(hit(vec2(21.0, 50.0)).is_some(), "the model itself");
        assert_eq!(parsed(&picker), 1);
        let walkway = hit(vec2(9.0, 50.0)).expect("the walkway is picked with the building");
        assert!((60.0 - walkway - 3.0).abs() < 1e-3, "{walkway}");
        assert!(hit(vec2(45.0, 50.0)).is_none(), "the hidden massing is not");
        assert!(hit(vec2(60.0, 50.0)).is_none());
    }

    #[test]
    fn vehicle_destination_round2_picks_the_rendered_locomotive_end() {
        assert_rail_end_pick("locomotive", vec3(8.6806, 0.4852, 0.5674));
    }

    #[test]
    fn vehicle_destination_round2_picks_the_rendered_freight_wagon_end() {
        assert_rail_end_pick("freight-wagon", vec3(8.6246, -0.4852, 0.5674));
    }

    #[test]
    fn vehicle_destination_round2_prefab_overhang_blocks_vehicle_picking() {
        use prototypes::BuildingGen;

        let mut ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 1,
            ..SimulationOptions::LEGACY
        });
        let mut map = map_with_buildings(dry_environment(), Buildings::default());
        let center = vec2(100.0, 120.0);
        let footprint = OBB::new(center, Vec2::X, 100.0, 38.0);
        let kind = BuildingKind::ExternalTrading;
        let building = map
            .build_special_building(
                &footprint,
                kind,
                BuildingGen::NoWalkway {
                    door_pos: Vec2::ZERO,
                },
                None,
                None,
            )
            .unwrap();
        let overhang = center + footprint.axis()[0].normalize() * 40.0;
        assert!(!footprint.contains(overhang));
        let position = overhang.z(map.get(building).unwrap().height);
        ctx.sim.insert(map);
        let car = spawn_driving_vehicle(&mut ctx.sim, VehicleKind::Car, Transform::new(position))
            .unwrap();
        crate::init::init();
        let ui = UiWorld::with_defaults();
        let mut input = ui.write::<InputMap>();
        input.just_act.insert(InputAction::Select);
        let map = ctx.sim.map();
        input.set_world_ray(Some(Ray3::new(position.up(24.0), -Vec3::Z)), &map, false);
        let mut picker = ui.write::<VehiclePicker>();
        assert_eq!(
            picker.pick(&ctx.sim, &input).map(|hit| hit.entity),
            Some(car.into())
        );
        picker.load_pick_meshes(test_assets());
        let local_ray = Ray3::new(vec3(40.0, 0.0, 24.0), -Vec3::Z);
        let roof = picker.building_meshes[&kind]
            .depth(local_ray, 0.0..=24.0)
            .unwrap();
        assert!((24.0 - roof - 4.6521).abs() < 0.01);
        assert!(picker.pick(&ctx.sim, &input).is_none());
        drop(picker);
        drop(input);
        selectable(&ctx.sim, &ui);
        assert_eq!(ui.read::<InspectedBuilding>().e, Some(building));
        assert_eq!(ui.read::<InspectedEntity>().e, None);
    }

    #[test]
    fn vehicle_destination_building_blocks_hover_and_hand_click() {
        let mut ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 1,
            ..SimulationOptions::LEGACY
        });
        let mut buildings = Buildings::default();
        let building = buildings.insert_with_key(|id| tower(id, 50.0, 35.0));
        ctx.sim
            .insert(map_with_buildings(dry_environment(), buildings));
        let position = vec3(95.0, 100.0, -4.0);
        let car = spawn_driving_vehicle(
            &mut ctx.sim,
            VehicleKind::Car,
            geom::Transform::new(position),
        )
        .unwrap();
        let camera = vec3(15.0, 100.0, 28.0);
        let ray = Ray3::new(camera, (position.up(1.0) - camera).normalize());
        let map = ctx.sim.map();
        let mut input = InputMap::default();
        let mut picker = VehiclePicker::default();
        input.set_world_ray(Some(ray), &map, false);
        assert_eq!(picker.pick(&ctx.sim, &input).map(|hit| hit.entity), None);
        assert_eq!(click_building(&ctx.sim, ray, &map), Some(building));

        let clear_ray = Ray3::new(position.up(24.0), -Vec3::Z);
        input.set_world_ray(Some(clear_ray), &map, false);
        assert_eq!(
            picker.pick(&ctx.sim, &input).map(|hit| hit.entity),
            Some(car.into())
        );
    }

    #[test]
    fn vehicle_destination_repeated_empty_queries_reuse_broad_phase() {
        let mut ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 1,
            ..SimulationOptions::LEGACY
        });
        spawn_driving_vehicle(
            &mut ctx.sim,
            VehicleKind::Car,
            geom::Transform::new(vec3(80.0, 80.0, 100.0)),
        )
        .unwrap();
        VEHICLE_SCAN_COUNT.with(|count| count.set(0));
        let mut input = InputMap::default();
        let mut picker = VehiclePicker::default();
        for x in [130.0, 131.0, 140.0] {
            input.ray = Some(Ray3::new(vec3(x, 150.0, 150.0), -Vec3::Z));
            assert_eq!(picker.pick(&ctx.sim, &input).map(|hit| hit.entity), None);
        }
        VEHICLE_SCAN_COUNT.with(|count| assert_eq!(count.get(), 1));
    }

    #[test]
    fn zones2_native_hand_tool_ignores_exit_faces_and_orders_sky_hits() {
        let mut ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 1,
            ..SimulationOptions::LEGACY
        });
        let mut buildings = Buildings::default();
        let far = buildings.insert_with_key(|id| tower(id, 150.0, 80.0));
        let near = buildings.insert_with_key(|id| tower(id, 50.0, 60.0));
        ctx.sim
            .insert(map_with_buildings(dry_environment(), buildings));
        let map = ctx.sim.map();
        let direction = vec3(1.0, 0.02, 0.1).normalize();
        let sky = Ray3::new(vec3(-10.0, 98.0, 25.0), direction);
        assert!(map.environment().raycast(sky).is_none());
        assert_eq!(click_building(&ctx.sim, sky, &map), Some(near));
        let inside = Ray3::new(vec3(60.0, 100.0, 30.0), direction);
        assert_eq!(click_building(&ctx.sim, inside, &map), Some(far));
    }

    #[test]
    fn zones2_native_hand_tool_orders_tied_roof_hits_by_id() {
        let mut ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 1,
            ..SimulationOptions::LEGACY
        });
        let mut buildings = Buildings::default();
        let first = buildings.insert_with_key(|id| tower(id, 50.0, 60.0));
        let second = buildings.insert_with_key(|id| tower(id, 55.0, 60.0));
        ctx.sim
            .insert(map_with_buildings(dry_environment(), buildings));
        let map = ctx.sim.map();
        let roof = Ray3::new(vec3(62.0, 100.0, 75.0), -Vec3::Z);
        assert_eq!(
            click_building(&ctx.sim, roof, &map),
            Some(first.min(second))
        );
    }

    #[test]
    fn zones2_native_hand_tool_skips_rejected_shells() {
        let mut ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 1,
            ..SimulationOptions::LEGACY
        });
        let mut buildings = Buildings::default();
        buildings.insert_with_key(|id| {
            let mut b = tower(id, 50.0, 60.0);
            b.mesh.faces.push((vec![Vec3::ZERO], LinearColor::WHITE));
            b
        });
        let far = buildings.insert_with_key(|id| tower(id, 150.0, 70.0));
        ctx.sim
            .insert(map_with_buildings(dry_environment(), buildings));
        let map = ctx.sim.map();
        let sky = Ray3::new(vec3(0.0, 100.0, 25.0), Vec3::X);
        assert_eq!(click_building(&ctx.sim, sky, &map), Some(far));
    }

    #[test]
    fn zones2_native_hand_tool_uses_the_supplied_pointer_depth() {
        let mut ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 1,
            ..SimulationOptions::LEGACY
        });
        let mut buildings = Buildings::default();
        let target = buildings.insert_with_key(|id| tower(id, 60.0, -2.0));
        ctx.sim
            .insert(map_with_buildings(dry_environment(), buildings));
        let dry = ctx.sim.map();
        let mut wet_env = dry_environment();
        wet_env.set_sea_level(Some(0)).unwrap();
        let wet = map_with_buildings(wet_env, Buildings::default());
        let ray = Ray3::new(vec3(70.0, 100.0, 20.0), -Vec3::Z);

        assert_eq!(click_building(&ctx.sim, ray, &dry), Some(target));
        assert_eq!(click_building(&ctx.sim, ray, &wet), None);
    }

    #[test]
    fn zones2_native_pick_queries_follow_the_diagonal() {
        let diagonal = Segment::new(Vec2::ZERO, vec2(2896.0, 2896.0));
        let bounds: Vec<_> = pick_query_bounds(diagonal, 0.0).collect();
        assert!(!bounds.iter().any(|aabb| aabb.contains(vec2(30.0, 2800.0))));
        assert!(bounds
            .iter()
            .all(|aabb| (aabb.ur.x - aabb.ll.x).max(aabb.ur.y - aabb.ll.y) <= 51.0));
        for i in 0..=100 {
            let point = diagonal.src.lerp(diagonal.dst, i as f32 / 100.0);
            assert!(bounds.iter().any(|aabb| aabb.contains(point)));
        }
    }

    #[test]
    fn zones2_native_pick_segment_clips_vertical_and_world_edge_rays() {
        let bounds = geom::AABB::new_ll_ur(Vec2::ZERO, Vec2::splat(512.0));
        let edge = Ray3::new(vec3(-10.0, 512.0, 40.0), Vec3::X);
        assert_eq!(clip_pick_ray(edge, bounds, 200.0), Some((10.0, 200.0)));
        assert_eq!(clip_pick_ray(edge, bounds, 9.0), None);
        let vertical = Ray3::new(vec3(25.0, 25.0, 80.0), -Vec3::Z);
        assert_eq!(clip_pick_ray(vertical, bounds, 35.0), Some((0.0, 35.0)));
        assert_eq!(
            clip_pick_ray(Ray3::new(edge.from, Vec3::Y), bounds, 200.0),
            None
        );
    }

    #[test]
    fn zones2_native_pick_depth_stops_at_the_nearer_water_surface() {
        let mut env = Environment::new(1, 1);
        env.terrain_apply(env.bounds(), |_| -4.0);
        let ray = Ray3::new(vec3(250.0, 250.0, 20.0), -Vec3::Z);
        let (_, dry_depth) =
            visible_pick_depth(env.bounds(), ray, SurfaceHits::cast(&env, ray)).unwrap();
        assert!(dry_depth > 21.0);
        env.set_sea_level(Some(0)).unwrap();
        assert_eq!(
            visible_pick_depth(env.bounds(), ray, SurfaceHits::cast(&env, ray)),
            Some((0.0, 20.0))
        );
    }

    #[test]
    fn u5_road_click_hits_the_outside_of_a_mitered_bend() {
        use geom::PolyLine3;

        let ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            ..SimulationOptions::LEGACY
        });
        let mut map = ctx.sim.write::<Map>();
        let from = vec3(1400.0, 1400.0, 25.0);
        let elbow = from + vec3(100.0, 0.0, 5.0);
        let to = elbow + vec3(0.0, 100.0, 3.0);
        let endpoint = |pos| MapProject {
            pos,
            kind: ProjectKind::Ground,
        };
        let (_, id) = map
            .make_connection(
                endpoint(from),
                endpoint(to),
                None,
                &LanePatternBuilder::default().build(),
            )
            .unwrap();
        let mut road = map.get(id).unwrap().clone();
        road.interfaced_points = PolyLine3::new(vec![from, elbow, to]);
        let outside = elbow + vec3(1.0, -1.0, 0.0) * (road.width * 0.4);
        let ray = Ray3::new(outside.up(50.0), -Vec3::Z);
        let mut vertices = Vec::new();
        let mut indices = Vec::new();
        let mut mesh = Tesselator::new(&mut vertices, &mut indices, None, 1.0);
        assert!(road_hit(&road, ray, 100.0, &mut mesh).is_some());
    }

    #[test]
    fn u5_road_click_uses_the_visible_deck_and_preserves_entity_priority() {
        let mut ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            ..SimulationOptions::LEGACY
        });
        crate::init::init();
        let ui = UiWorld::with_defaults();
        let (upper, center) = {
            let mut map = ctx.sim.write::<Map>();
            let from = vec3(1400.0, 1400.0, 0.0);
            let to = vec3(1580.0, 1400.0, 0.0);
            let ground = [from, to]
                .iter()
                .map(|p| map.environment().height(p.xy()).unwrap())
                .reduce(f32::max)
                .unwrap();
            let mut road_at = |height| {
                let endpoint = |p: Vec3| MapProject {
                    pos: p.xy().z(height),
                    kind: ProjectKind::Ground,
                };
                map.make_connection(
                    endpoint(from),
                    endpoint(to),
                    None,
                    &LanePatternBuilder::default().build(),
                )
                .unwrap()
                .1
            };
            road_at(ground + 8.0);
            let upper = road_at(ground + 25.0);
            let points = map.get(upper).unwrap().interfaced_points();
            (upper, points.point_along(points.length() * 0.5))
        };
        let ground = center.up(-25.0);
        let click = |sim: &Simulation, ray, terrain| {
            let mut input = ui.write::<InputMap>();
            input.just_act.insert(InputAction::Select);
            input.ray = Some(ray);
            input.unprojected = Some(terrain);
            drop(input);
            selectable(sim, &ui);
        };
        let vertical = Ray3::new(center.up(100.0), -Vec3::Z);
        click(&ctx.sim, vertical, ground);
        assert_eq!(ui.read::<InspectedRoad>().0, Some(upper));

        crate::session::close_modal(&ui);
        assert_eq!(ui.read::<InspectedRoad>().0, None);

        let origin = center + vec3(0.0, -90.0, 90.0);
        let oblique = Ray3::new(origin, (center - origin).normalize());
        let offset_ground = center + vec3(0.0, 25.0, -25.0);
        click(&ctx.sim, oblique, offset_ground);
        assert_eq!(ui.read::<InspectedRoad>().0, Some(upper));
        *ui.write::<Tool>() = Tool::Bulldozer;
        selectable(&ctx.sim, &ui);
        assert_eq!(ui.read::<InspectedRoad>().0, None);
        *ui.write::<Tool>() = Tool::Hand;

        let car =
            spawn_driving_vehicle(&mut ctx.sim, VehicleKind::Car, geom::Transform::new(ground))
                .unwrap();
        click(&ctx.sim, vertical, ground);
        assert_eq!(ui.read::<InspectedEntity>().e, Some(car.into()));
        assert_eq!(ui.read::<InspectedRoad>().0, None);

        click(&ctx.sim, oblique, offset_ground);
        assert_eq!(ui.read::<InspectedRoad>().0, Some(upper));
        ctx.sim.write::<Map>().remove_road(upper).unwrap();
        ui.write::<InputMap>().just_act.clear();
        selectable(&ctx.sim, &ui);
        assert_eq!(ui.read::<InspectedRoad>().0, None);
    }

    #[test]
    fn p12_f1_road_probe_matches_the_tessellator_on_degenerate_joins() {
        use geom::PolyLine3;

        let paths: [&[Vec3]; 5] = [
            // A plain bend.
            &[
                vec3(0.0, 0.0, 0.0),
                vec3(40.0, 0.0, 0.0),
                vec3(40.0, 40.0, 0.0),
            ],
            // A repeated first point: the renderer emits the first edge twice.
            &[
                vec3(0.0, 0.0, 0.0),
                vec3(0.0, 0.0, 0.0),
                vec3(30.0, 0.0, 0.0),
                vec3(60.0, 20.0, 0.0),
            ],
            // Collinear points have no join to stitch.
            &[
                vec3(0.0, 0.0, 0.0),
                vec3(20.0, 0.0, 0.0),
                vec3(40.0, 0.0, 0.0),
                vec3(60.0, 0.0, 1.0),
                vec3(80.0, 0.0, 2.0),
            ],
            // A repeated middle point.
            &[
                vec3(0.0, 0.0, 0.0),
                vec3(30.0, 0.0, 0.0),
                vec3(30.0, 0.0, 0.0),
                vec3(30.0, 30.0, 0.0),
            ],
            // A hairpin.
            &[
                vec3(0.0, 0.0, 0.0),
                vec3(50.0, 0.0, 0.0),
                vec3(0.0, 4.0, 0.0),
            ],
        ];
        let mut agreed = 0;
        for path in paths {
            let points = PolyLine3::new(path.to_vec());
            for width in [6.0, 14.0] {
                for i in 0..400 {
                    let at = vec3(
                        -10.0 + 100.0 * ((i * 7 % 20) as f32 / 20.0),
                        -20.0 + 60.0 * ((i * 13 % 20) as f32 / 20.0),
                        0.0,
                    );
                    let ray = Ray3::new(
                        at + vec3(0.0, 0.0, 50.0),
                        vec3(
                            ((i % 5) as f32 - 2.0) * 0.1,
                            ((i % 3) as f32 - 1.0) * 0.1,
                            -1.0,
                        )
                        .normalize(),
                    );
                    let (mut vertices, mut indices) = (Vec::new(), Vec::new());
                    let mut mesh = Tesselator::new(&mut vertices, &mut indices, None, 1.0);
                    let oracle = polyline_hit(&points, width, ray, 1000.0, &mut mesh);
                    let mut probe = DeckProbe::default();
                    let Poll::Ready(depth) = probe.resume_polyline(
                        &points,
                        width,
                        ray,
                        1000.0,
                        &mut WorkMeter::new(simulation::info_views::Work::uniform(1 << 16)),
                    ) else {
                        panic!("a paged road probe never finished");
                    };
                    match (oracle, depth) {
                        (None, None) => {}
                        (Some(a), Some(b)) => {
                            assert!((a - b).abs() < 1e-3, "{path:?} width {width}: {a} vs {b}");
                            agreed += 1;
                        }
                        (a, b) => panic!("{path:?} width {width}: tessellator {a:?}, probe {b:?}"),
                    }
                }
            }
        }
        assert!(agreed > 200, "the rays rarely hit the roads");
    }

    #[test]
    fn p12_f1_a_normalized_pick_ray_is_stable_under_renormalization() {
        let mut seed = 0x2545_f491_4f6c_dd1du64;
        let mut next = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 40) as f32 / (1u64 << 24) as f32 * 2.0 - 1.0
        };
        let (mut moved, mut total) = (0, 0);
        for _ in 0..20_000 {
            let ray = Ray3::new(
                vec3(
                    next() * 4000.0,
                    next() * 4000.0,
                    40.0 + next().abs() * 800.0,
                ),
                vec3(next(), next(), -0.05 - next().abs()) * (0.1 + 3.0 * next().abs()),
            );
            let once = normalize_pick_ray(ray).unwrap();
            let twice = normalize_pick_ray(once).unwrap();
            total += 1;
            moved += usize::from(once.dir != twice.dir || once.from != twice.from);
        }
        assert_eq!(
            moved, 0,
            "{moved} of {total} rays moved on the second normalization"
        );
    }

    #[test]
    fn p12_f1_a_static_hover_ray_finishes_across_frames() {
        let ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 16,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        // A ray whose direction an extra normalization would move by an ulp.
        let unit = |ray: Ray3| Ray3::new(ray.from, ray.dir / ray.dir.mag());
        let ray = (0..4000)
            .map(|i| {
                Ray3::new(
                    vec3(100.0, 100.0, 30.0),
                    vec3(1.0, 0.8 + i as f32 * 1e-4, -1e-4),
                )
            })
            .find(|&ray| unit(unit(ray)).dir != unit(ray).dir)
            .expect("some direction is not stable under renormalization");
        let mut picker = VehiclePicker::default();
        let stamp = ViewStamp {
            generation: 1,
            view_seq: 1,
            completed_step: 0,
            sample_time: std::time::Instant::now(),
            map_epoch: 1,
        };
        let mut camera = Camera::new(ray.from, 800.0, 600.0);
        camera.update();
        picker.record_displayed(
            stamp,
            camera,
            Arc::new(ctx.sim.map().render_snapshot()),
            None,
        );
        let mut pending = 0;
        for _ in 0..256 {
            match picker.pick_displayed(ray, stamp.generation) {
                Poll::Pending => {
                    pending += 1;
                    assert!(picker.hover_pending());
                }
                Poll::Ready(hit) => {
                    assert!(hit.is_none());
                    assert!(pending >= 1, "the ray never needed a second frame");
                    assert!(!picker.hover_pending());
                    return;
                }
            }
        }
        panic!("a static ray restarted its hover pick every frame");
    }
}
