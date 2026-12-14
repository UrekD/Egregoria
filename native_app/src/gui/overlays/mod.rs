pub(crate) mod cache;
pub(crate) mod fields;
mod freight;
mod ground;
pub(crate) mod land_tiles;
mod legend;
pub(crate) use ground::{invalidate_ground_epoch, prepare_ground, GroundPrep};
pub(crate) use legend::UTILITY_EXPLANATION;
pub(crate) mod traffic;
mod transit;
pub(crate) mod view;
mod water_bodies;

use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};
use std::hash::{DefaultHasher, Hash, Hasher};

use geom::{Intersect, LinearColor, Radians, Shape, AABB, OBB};
use goryak::{combo_box, tooltip};
use crate::rendering::service_mesh::render_asset;
use prototypes::{
    try_prototype, CareServiceSpec, GoodsCompanyID, Power, ServiceID, ServiceKind, Tick,
    TICKS_PER_HOUR, TICKS_PER_MINUTE,
};
use serde::{Deserialize, Deserializer, Serialize};
use simulation::economy::balance::DEMAND_INTERVAL_TICKS;
use simulation::garbage::{
    accepts_waste_collection, elapsed_ticks, GarbageFleet, SiteWaste, StopClaim, WasteBook,
};
use simulation::health::{CaseLedger, CaseOrigin, CaseStatus, Conditions, HealthFleet, Severity};
use simulation::info_views::freight::ManifestPage;
use simulation::info_views::traffic::{RoadReadCursor, RoadUserCounts};
use simulation::info_views::{ReadStatus, WorkMeter};
use simulation::map::UpdateType;
use simulation::map::{
    Building, BuildingID, BuildingKind, Map, MapSubscriber, ProjectFilter, ProjectKind,
    SpatialPickCursor,
};
use simulation::map_dynamic::{
    active_business, city_field_tick, effective_load, service_reach_version, BuildingInfos,
    CoverageGrid, ElectricityFlow, Transit, UtilityFlow, UtilityNetworkReadout,
    UtilityNetworkState,
};
use simulation::souls::events::{fire_incident, ServiceIncidents};
use simulation::souls::residence::{self, Residences};
use simulation::souls::service_dispatch::{service_station, FireFleet};
use simulation::transportation::Location;
use simulation::{AnyEntity, HumanID, Simulation, VehicleID};
use slotmapd::Key;

use crate::gui::{InspectedBuilding, InspectedEntity, PlacementPreview, Tool};
use crate::rendering::immediate::{ImmediateDraw, ImmediateOrder};

use crate::uiworld::UiWorld;

#[derive(Clone, Copy, Debug, Default, Deserialize, Serialize, PartialEq, Eq)]
pub(crate) enum OverlayMode {
    #[default]
    Off,
    Power,
    Water,
    Sewage,
    WaterBodies,
    Coverage(#[serde(deserialize_with = "deserialize_coverage")] ServiceKind),
    Pollution,
    LandValue,
    Happiness,
    Transit,
    Traffic,
    Freight,
    Noise,
    PopulationDensity,
    Employment,
}

pub(crate) fn effective_overlay(
    manual: OverlayMode,
    tool: Tool,
    preview: &PlacementPreview,
) -> OverlayMode {
    if tool == Tool::SpecialBuilding {
        if let Some(mode) = preview.company.and_then(placement_overlay) {
            return mode;
        }
    }
    manual
}

fn placement_overlay(company: GoodsCompanyID) -> Option<OverlayMode> {
    if let Some(service) = try_prototype(ServiceID::from(company)) {
        return Some(match service.service_kind {
            ServiceKind::WaterPump => OverlayMode::Water,
            ServiceKind::SewageOutlet => OverlayMode::Sewage,
            kind => OverlayMode::Coverage(kind),
        });
    }
    let prototype = try_prototype(company)?;
    if prototype
        .power_production
        .is_some_and(|power| power > Power::ZERO)
    {
        Some(OverlayMode::Power)
    } else if prototype.pollution.is_some_and(|pollution| pollution > 0.0) {
        Some(OverlayMode::Pollution)
    } else {
        None
    }
}

pub(crate) fn current_overlay(manual: OverlayMode, uiworld: &UiWorld) -> OverlayMode {
    let tool = *uiworld.read::<Tool>();
    let preview = (tool == Tool::SpecialBuilding).then(|| uiworld.read::<PlacementPreview>());
    effective_overlay(
        manual,
        tool,
        preview.as_deref().unwrap_or(&PlacementPreview::default()),
    )
}

fn deserialize_coverage<'de, D: Deserializer<'de>>(
    deserializer: D,
) -> Result<ServiceKind, D::Error> {
    let kind = ServiceKind::deserialize(deserializer)?;
    match kind {
        ServiceKind::WaterPump | ServiceKind::SewageOutlet => Err(serde::de::Error::custom(
            "utility services have no coverage overlay",
        )),
        _ => Ok(kind),
    }
}

#[derive(Default)]
struct OverlayCache {
    mode: OverlayMode,
    identity: Option<u64>,
    watch: Option<cache::DirtyWatch>,
    facilities: Option<FacilityPage>,
    fire_summary: String,
    tick: u64,
    data_version: u64,
    transit_routes: transit::Routes,
    profiled_power_sites: Vec<BuildingID>,
    garbage_summary: Vec<String>,
    health_summary: Vec<String>,
    projection: [f32; 16],
}

thread_local! {
    static CACHE: RefCell<OverlayCache> = RefCell::new(OverlayCache::default());
    static VIEW_FENCE: RefCell<cache::ViewFence> = RefCell::default();
    static READOUTS: RefCell<ModeReadouts> = RefCell::default();
}

#[derive(Default)]
struct ModeReadouts {
    road_cursor: RoadReadCursor,
    road: Option<(cache::ViewTicket, ReadStatus, Option<RoadUserCounts>)>,
    manifest: Option<(cache::ViewTicket, ManifestPage)>,
    mode_status: Option<(cache::ViewTicket, ReadStatus)>,
}

pub(crate) fn capture_info_view(
    uiworld: &UiWorld,
    sim: &Simulation,
    session_generation: u64,
    render_map_generation: u64,
    meter: &mut WorkMeter,
) {
    fields::configure(sim);
    let mode = current_overlay(*uiworld.read::<OverlayMode>(), uiworld);
    let road_window_open = uiworld.read::<crate::gui::InspectedRoad>().0.is_some();
    if !matches!(mode, OverlayMode::Traffic | OverlayMode::Freight) && !mode.is_stub() {
        clear_info_view();
        READOUTS.with_borrow_mut(|reads| reads.road_cursor = RoadReadCursor::default());
        // An open road window reads under any view.
        if road_window_open {
            sim.set_info_observation(true);
            sim.maintain_info_views(meter);
        }
        crate::gui::inspect::capture_road(
            uiworld,
            sim,
            session_generation,
            render_map_generation,
            meter,
        );
        return;
    }
    let road = (mode == OverlayMode::Traffic)
        .then(|| uiworld.read::<crate::gui::InspectedRoad>().0)
        .flatten()
        .filter(|&road| sim.map().get(road).is_some());
    let owner = (mode == OverlayMode::Freight)
        .then(|| uiworld.read::<crate::gui::InspectedEntity>().e)
        .flatten()
        .filter(|&owner| sim.world().contains(owner))
        .and_then(|owner| match owner {
            simulation::AnyEntity::VehicleID(id) => Some((owner, id.data().as_ffi(), 0)),
            simulation::AnyEntity::TrainID(id) => Some((owner, id.data().as_ffi(), 1)),
            _ => None,
        });
    // The other stub views (Noise, Population density, Employment) still read an open road window.
    if matches!(mode, OverlayMode::Traffic | OverlayMode::Freight) || road_window_open {
        sim.set_info_observation(true);
        sim.maintain_info_views(meter);
    }
    let source = sim.info_view_stamp();
    let target = road
        .map(|road| road.data().as_ffi())
        .or_else(|| owner.map(|(_, id, _)| id));
    let ticket = cache::ViewTicket {
        session_generation,
        render_map_generation,
        mode,
        filter: owner.map_or(0, |(_, _, kind)| kind),
        selection_revision: target.unwrap_or_default(),
        target: target.map(|key| (key, source.edit_seq)),
        source,
    };
    VIEW_FENCE.with_borrow_mut(|fence| {
        fence.observe(Some(ticket));
        READOUTS.with_borrow_mut(|reads| {
            reads.mode_status = mode.is_stub().then(|| {
                let page = if mode == OverlayMode::Freight {
                    freight::history_page(ticket, fence)
                } else {
                    cache::stub_page(ticket, fence)
                };
                (ticket, page.status)
            });
            reads.road = road.map(|road| {
                let page = sim.road_users(road, source, &mut reads.road_cursor, meter);
                let counts = reads
                    .road_cursor
                    .counts()
                    .filter(|(stamp, _, status)| *stamp == source && *status == ReadStatus::Ready)
                    .map(|(_, counts, _)| counts);
                (ticket, page.status, counts)
            });
            if road.is_none() {
                reads.road_cursor = RoadReadCursor::default();
            }
            reads.manifest =
                owner.map(|(owner, _, _)| (ticket, sim.manifest_at(owner, None, meter)));
        });
    });
    crate::gui::inspect::capture_road(uiworld, sim, session_generation, render_map_generation, meter);
}

pub(crate) fn clear_info_view() {
    VIEW_FENCE.with_borrow_mut(|fence| fence.observe(None));
    READOUTS.with_borrow_mut(|reads| {
        reads.mode_status = None;
        reads.road = None;
        reads.manifest = None;
    });
}

pub(crate) fn reset_world_cache() {
    clear_info_view();
    READOUTS.with_borrow_mut(|reads| *reads = ModeReadouts::default());
    CACHE.with_borrow_mut(|cache| *cache = OverlayCache::default());
    HEALTH.with_borrow_mut(|cache| {
        cache.changes = None;
        cache.revision = None;
    });
    view::reset_world_cache();
    ground::reset_world_cache();
    water_bodies::reset();
    fields::reset();
}

#[cfg(test)]
pub(crate) fn world_cache_is_clear() -> bool {
    CACHE.with_borrow(|cache| cache.identity.is_none() && cache.facilities.is_none())
        && READOUTS.with_borrow(|reads| {
            reads.mode_status.is_none() && reads.road.is_none() && reads.manifest.is_none()
        })
        && view::world_cache_is_clear()
        && ground::world_cache_is_clear()
        && water_bodies::world_cache_is_clear()
}

const FOOTPRINT_PADDING: f32 = 6.0;

impl OverlayMode {
    fn data_version(self, sim: &Simulation, map: &Map) -> u64 {
        match self {
            Self::Off
            | Self::Traffic
            | Self::WaterBodies
            | Self::Freight
            | Self::Noise
            | Self::PopulationDensity
            | Self::Employment => 0,
            Self::Power => power_version(sim, map),
            Self::Transit => transit::invalidation_key(&sim.read::<Transit>()),
            Self::Coverage(ServiceKind::Health) => {
                sim.read::<CoverageGrid>().revision(ServiceKind::Health)
            }
            Self::Coverage(kind) => service_reach_version(sim, kind),
            Self::Water | Self::Sewage => {
                let mut hash = DefaultHasher::new();
                (city_field_tick(sim).saturating_sub(1) / DEMAND_INTERVAL_TICKS).hash(&mut hash);
                map.environment().water_revision().hash(&mut hash);
                sim.read::<simulation::world_command::CommandOutcomes>()
                    .sequence
                    .hash(&mut hash);
                // Staffing can change between utility samples.
                (sim.get_tick() / (prototypes::TICKS_PER_REALTIME_SECOND / 2)).hash(&mut hash);
                sim.read::<UtilityFlow>().water_pending(map).hash(&mut hash);
                hash.finish()
            }
            Self::Pollution | Self::LandValue => environment_version(sim),
            Self::Happiness => city_field_tick(sim).saturating_sub(3) / TICKS_PER_HOUR,
        }
    }
}

impl OverlayMode {
    fn is_stub(self) -> bool {
        matches!(self, Self::Freight | Self::Noise | Self::PopulationDensity | Self::Employment)
    }

    fn is_utility(self) -> bool {
        matches!(self, Self::Power | Self::Water | Self::Sewage)
    }

    fn utility_state(self, readout: &UtilityNetworkReadout) -> UtilityNetworkState {
        match self {
            Self::Power => readout.electricity,
            Self::Water => readout.water,
            Self::Sewage => readout.sewage,
            _ => unreachable!(),
        }
    }
}

fn environment_version(sim: &Simulation) -> u64 {
    city_field_tick(sim).saturating_sub(2) / DEMAND_INTERVAL_TICKS
}

/// The network state the Power markers show, plus a coarse staffing epoch:
/// a profiled site can start drawing power without changing network totals.
fn power_version(sim: &Simulation, map: &Map) -> u64 {
    let power = sim.read::<ElectricityFlow>();
    let mut hash = DefaultHasher::new();
    UtilityFlow::topology_revision(map).hash(&mut hash);
    for network in map.electricity.networks() {
        let totals = power.network_stats(network.id);
        network.id.hash(&mut hash);
        totals.blackout.hash(&mut hash);
        totals.produced_power.cmp(&Power::ZERO).hash(&mut hash);
        (totals.consumed_power == Power::ZERO).hash(&mut hash);
    }
    (sim.get_tick() / (4 * prototypes::TICKS_PER_REALTIME_SECOND)).hash(&mut hash);
    hash.finish()
}

#[cfg(test)]
pub(crate) fn draw(sim: &Simulation, uiworld: &UiWorld) {
    draw_frame(sim, uiworld, &mut cache::reference_frame_meter());
}

pub(crate) fn draw_frame(sim: &Simulation, uiworld: &UiWorld, meter: &mut WorkMeter) {
    let mode = current_overlay(*uiworld.read::<OverlayMode>(), uiworld);
    let mut draw = uiworld.write::<ImmediateDraw>();
    let map = sim.map();
    let camera = || uiworld.camera().camera;
    CACHE.with_borrow_mut(|cache| {
        let identity = Some(map.identity());
        let tick = sim.get_tick();
        let data = mode.data_version(sim, &map);
        let dirty = cache
            .watch
            .get_or_insert_with(|| cache::DirtyWatch::new(&map))
            .drain(&map);
        // A different view or world discards what was drawn. Edits and new
        // rows only queue a replacement: the old marks stay until it is whole.
        let reset = mode != cache.mode || cache.identity != identity || tick < cache.tick;
        if mode != cache.mode {
            fields::reset_markers();
        }
        let fields_view = fields::ground_revision(sim, mode).is_some();
        let facility_mode = matches!(
            mode,
            OverlayMode::Coverage(_)
                | OverlayMode::Power
                | OverlayMode::Water
                | OverlayMode::Sewage
        );
        let rebuild = reset
            || data != cache.data_version
            || (matches!(mode, OverlayMode::Transit | OverlayMode::Traffic)
                && dirty.any(UpdateType::Road | UpdateType::Terrain | UpdateType::Water));
        cache.mode = mode;
        cache.identity = identity;
        cache.tick = tick;
        cache.data_version = data;
        if reset || (rebuild && !facility_mode) {
            draw.clear_persistent();
        }
        if reset {
            cache.facilities = None;
        }
        match mode {
            OverlayMode::Transit => {
                let transit = sim.read::<Transit>();
                if rebuild {
                    transit::draw(
                        &map,
                        &transit,
                        &sim.read::<simulation::map_dynamic::transit::RailTransit>(),
                        &sim.read::<simulation::map_dynamic::transit::TramTransit>(),
                        &mut cache.transit_routes,
                        &mut draw,
                    );
                }
                // INT-B (tram-tre port, S3): pending tram route legs animate within
                // the per-frame work grant, so stop markers keep drawing while the
                // static line marks stay cached.
                cache.transit_routes.advance(&map, &transit, &mut draw);
            }
            OverlayMode::Traffic => traffic::draw(sim, &map, uiworld, &mut draw, rebuild, meter),
            OverlayMode::WaterBodies => water_bodies::draw(&camera(), &mut draw, reset, meter),
            _ if fields_view => {
                if let Some(bounds) = view::bounds(&camera(), &map) {
                    fields::draw_markers(sim, &map, mode, bounds, &mut draw, meter);
                    if mode == OverlayMode::Coverage(ServiceKind::Fire) {
                        cache.fire_summary =
                            draw_fire_view(sim, uiworld, &map, bounds, &mut draw, meter);
                    }
                }
                if let OverlayMode::Coverage(kind) = mode {
                    draw_selected_service_ring(uiworld, &map, kind, &mut draw);
                }
            }
            _ if facility_mode => {
                if let Some(visible) = view::bounds(&camera(), &map) {
                    let bounds = quantize_bounds(visible);
                    if let Some(page) = cache.facilities.as_mut() {
                        page.dirtied |= dirty.touches(page.bounds, cache::GEOMETRY_EDITS);
                    }
                    if cache
                        .facilities
                        .as_ref()
                        .is_none_or(|page| page.outdated(bounds, data))
                    {
                        cache.facilities = Some(FacilityPage::new(bounds, data));
                    }
                    cache
                        .facilities
                        .as_mut()
                        .unwrap()
                        .advance(sim, &map, mode, &mut draw, meter);
                }
                if let OverlayMode::Coverage(kind) = mode {
                    draw_selected_service_ring(uiworld, &map, kind, &mut draw);
                    if kind == ServiceKind::Fire {
                        if let Some(visible) = view::bounds(&camera(), &map) {
                            cache.fire_summary =
                                draw_fire_view(sim, uiworld, &map, visible, &mut draw, meter);
                        }
                    }
                }
            }
            _ => {}
        }
            if mode == OverlayMode::Coverage(ServiceKind::Garbage) {
                let selected_site = uiworld.read::<InspectedBuilding>().e;
                let selected_truck = match uiworld.read::<InspectedEntity>().e {
                    Some(AnyEntity::VehicleID(truck)) => Some(truck),
                    _ => None,
                };
                cache.garbage_summary = garbage_summary(sim, selected_site);
                if let Some(truck) = selected_truck {
                    draw_garbage_route(sim, &map, truck, &mut draw);
                }
            }
            if mode == OverlayMode::Coverage(ServiceKind::Health) {
                let selected_site = uiworld.read::<InspectedBuilding>().e;
                let selected_vehicle = match uiworld.read::<InspectedEntity>().e {
                    Some(AnyEntity::VehicleID(vehicle)) => Some(vehicle),
                    _ => None,
                };
                cache.health_summary = health_summary(
                    sim,
                    &map,
                    selected_site
                        .or_else(|| Some(HealthFleet::vehicle_owner(sim, selected_vehicle?)?.0)),
                );
                if let Some(vehicle) = selected_vehicle {
                    draw_ambulance_route(sim, &map, vehicle, &mut draw);
                } else if let Some(site) = selected_site {
                    let fleet = sim.read::<HealthFleet>();
                    for (_, vehicle, _) in fleet.ambulances(site) {
                        if let Some(vehicle) = vehicle {
                            draw_ambulance_route(sim, &map, vehicle, &mut draw);
                        }
                    }
                }
            }
    });
    crate::gui::traffic_repair::draw_selected(sim, uiworld, &mut draw);
}

fn quantize_bounds(visible: AABB) -> AABB {
    let step = 256.0;
    let ll = visible.ll / step;
    let ur = visible.ur / step;
    AABB::new_ll_ur(
        geom::vec2(ll.x.floor(), ll.y.floor()) * step,
        geom::vec2(ur.x.ceil(), ur.y.ceil()) * step,
    )
}

/// One paged pass over the buildings in `bounds`, built beside the marks on
/// screen and swapped in whole. Edits inside the bounds, newer data, or a
/// proof that ran out of grant never throw away work already done.
struct FacilityPage {
    bounds: AABB,
    data: u64,
    cursor: Option<SpatialPickCursor>,
    seen: std::collections::BTreeSet<BuildingID>,
    /// A building whose utility sample is still being proven.
    waiting: Option<BuildingID>,
    samples: cache::UtilitySamples,
    /// Marks of the pass in progress.
    orders: Vec<ImmediateOrder>,
    /// A map edit landed inside the bounds while this pass ran.
    dirtied: bool,
}

impl FacilityPage {
    fn new(bounds: AABB, data: u64) -> Self {
        Self {
            bounds,
            data,
            cursor: SpatialPickCursor::new(bounds),
            seen: Default::default(),
            waiting: None,
            samples: Default::default(),
            orders: Vec::new(),
            dirtied: false,
        }
    }

    fn is_complete(&self) -> bool {
        self.cursor.is_none()
    }

    /// The pass in progress is never replaced by a newer one; once whole, it
    /// is replaced by anything that made it older than the map.
    fn outdated(&self, bounds: AABB, data: u64) -> bool {
        self.bounds != bounds || (self.is_complete() && (self.dirtied || self.data != data))
    }

    /// Spend this frame's grant, keeping the marks on screen until this pass is whole.
    fn advance(
        &mut self,
        sim: &Simulation,
        map: &Map,
        mode: OverlayMode,
        draw: &mut ImmediateDraw,
        meter: &mut WorkMeter,
    ) {
        if self.is_complete() {
            return;
        }
        let shown = std::mem::replace(
            &mut draw.persistent_orders,
            std::mem::take(&mut self.orders),
        );
        self.draw(sim, map, mode, draw, meter);
        let building = std::mem::replace(&mut draw.persistent_orders, shown);
        if self.is_complete() {
            draw.persistent_orders = building;
        } else {
            self.orders = building;
        }
    }

    fn draw(
        &mut self,
        sim: &Simulation,
        map: &Map,
        mode: OverlayMode,
        draw: &mut ImmediateDraw,
        meter: &mut WorkMeter,
    ) {
        use simulation::info_views::WorkKind;
        use std::task::Poll;
        let coverage = sim.read::<CoverageGrid>();
        while meter.spend(WorkKind::Vertex, 20) {
            let id = if let Some(id) = self.waiting {
                id
            } else {
                let Some(cursor) = &mut self.cursor else {
                    return;
                };
                match cursor.next(map.spatial_map(), ProjectFilter::BUILDING, meter) {
                    Poll::Pending => return,
                    Poll::Ready(None) => {
                        self.cursor = None;
                        self.seen.clear();
                        return;
                    }
                    Poll::Ready(Some(ProjectKind::Building(id))) if self.seen.insert(id) => id,
                    Poll::Ready(Some(_)) => continue,
                }
            };
            let building = &map.buildings()[id];
            if !self.bounds.intersects(&building.obb.bbox()) {
                self.waiting = None;
                continue;
            }
            if let OverlayMode::Coverage(kind) = mode {
                if is_coverage_receiver(building.kind) {
                    let score = coverage.coverage(id, kind);
                    draw.obb(
                        building.obb.expand(FOOTPRINT_PADDING),
                        building.height + 0.35,
                    )
                    .color(mode.scale().unwrap().color(score))
                    .persistent();
                }
                if let Some(active) = ground::service_capacity(sim, map, building, kind) {
                    let color = if active {
                        legend::COVERAGE_PROVIDER_COLOR
                    } else {
                        legend::INACTIVE_PROVIDER_COLOR
                    };
                    draw_outline(
                        draw,
                        building.obb.expand(FOOTPRINT_PADDING * 2.0),
                        building.height + 0.45,
                        color,
                    );
                }
            } else {
                match utility_marker(sim, map, mode, building, &mut self.samples, meter) {
                    Poll::Pending => {
                        // Resume on this building with the next frame's grant.
                        self.waiting = Some(id);
                        return;
                    }
                    Poll::Ready(Some((state, provider))) => {
                        let footprint = marker_footprint(building);
                        draw.obb(footprint, building.height + 0.35)
                            .color(legend::utility_color(state))
                            .persistent();
                        if provider {
                            draw_outline(
                                draw,
                                footprint.expand(FOOTPRINT_PADDING),
                                building.height + 0.45,
                                legend::COVERAGE_PROVIDER_COLOR,
                            );
                        }
                    }
                    Poll::Ready(None) => {}
                }
            }
            self.waiting = None;
        }
    }
}

fn draw_outline(draw: &mut ImmediateDraw, obb: OBB, height: f32, color: [f32; 4]) {
    draw.polyline(obb.corners.map(|p| p.z(height)).to_vec(), 2.5, true)
        .color(color)
        .persistent();
}

fn utility_marker(
    sim: &Simulation,
    map: &Map,
    mode: OverlayMode,
    building: &Building,
    samples: &mut cache::UtilitySamples,
    meter: &mut simulation::info_views::WorkMeter,
) -> std::task::Poll<Option<(UtilityNetworkState, bool)>> {
    use std::task::Poll;
    let company = building.kind.as_goods_company().and_then(try_prototype);
    let service = company.and_then(|proto| try_prototype(ServiceID::from(proto.id)));
    let provider = match mode {
        OverlayMode::Power => company
            .and_then(|proto| proto.power_production)
            .is_some_and(|supply| supply > Power::ZERO),
        OverlayMode::Water => service.is_some_and(|p| p.service_kind == ServiceKind::WaterPump),
        OverlayMode::Sewage => service.is_some_and(|p| p.service_kind == ServiceKind::SewageOutlet),
        _ => return Poll::Ready(None),
    };
    let consumer = profiled_consumer(
        sim,
        building,
        &sim.read::<BuildingInfos>(),
        &sim.read::<Residences>(),
        mode,
    );
    if !provider && !consumer {
        return Poll::Ready(None);
    }
    let network = map
        .electricity
        .net_id(building.id)
        .filter(|_| !building.is_orphaned());
    let state = if mode == OverlayMode::Power {
        cache::utility_display(sim, mode, network)
    } else {
        let sample = match network {
            Some(id) => match samples.sample(sim, map, id, meter) {
                Poll::Ready(sample) => sample,
                Poll::Pending => return Poll::Pending,
            },
            None => None,
        };
        sample.map_or_else(
            || cache::utility_display(sim, mode, network),
            |sample| mode.utility_state(&sample),
        )
    };
    Poll::Ready(Some((state, provider)))
}

/// The live Fire view: incident and station markers in view, the selected
/// truck's route, and the live counts. Only E's 24 h history is unavailable.
/// The Fire gate alone selects the metered history view; the Coverage gate only
/// decides whether the ground field is drawn under it.
fn draw_fire_view(
    sim: &Simulation,
    uiworld: &UiWorld,
    map: &Map,
    bounds: AABB,
    draw: &mut ImmediateDraw,
    meter: &mut WorkMeter,
) -> String {
    if sim.regional_mode_enabled(simulation::info_views::fields::RegionalMode::Fire) {
        fields::draw_fire(sim, uiworld, bounds, draw, meter)
    } else {
        draw_fire_response(sim, uiworld, map, bounds, draw)
    }
}

fn draw_fire_response(
    sim: &Simulation,
    uiworld: &UiWorld,
    map: &Map,
    bounds: AABB,
    draw: &mut ImmediateDraw,
) -> String {
    let incidents = sim.read::<ServiceIncidents>();
    let fleet = sim.read::<FireFleet>();
    let selected = uiworld.read::<InspectedBuilding>().e;
    let colors = simulation::colors();
    let now = simulation::diagnostics::elapsed_tick(sim);
    let mut on_scene = 0;
    let mut unresolved = 0;
    let mut oldest_pending = 0;
    let mut active = 0;
    for incident in incidents.active() {
        active += 1;
        let response = fleet.response(incident.site, incident.id);
        let working = response.is_some_and(|response| response.arrived);
        on_scene += usize::from(working);
        unresolved += usize::from(!working);
        if !working {
            oldest_pending = oldest_pending.max(now.0.saturating_sub(incident.alarm_tick.0));
        }
        if bounds.contains(incident.position.xy()) {
            let color = if working {
                colors.gui_success
            } else {
                colors.gui_danger
            };
            draw.stroke_circle(incident.position.up(0.4), 4.0, 1.0)
                .color(color);
        }
    }
    let mut selected_truck = selected.and_then(|site| {
        let incident = fire_incident(sim, site)?;
        fleet
            .response(site, incident.id)
            .map(|response| response.truck)
    });
    for site in fleet.station_ids() {
        let Some(building) = map.get(site) else {
            continue;
        };
        let Some(station) = service_station(sim, site) else {
            continue;
        };
        if selected == Some(site) {
            selected_truck = Some(station.truck);
        }
        if bounds.contains(building.door_pos.xy()) {
            let color = if station.blocker.is_some() {
                colors.gui_danger.into()
            } else if station.phase.is_some() {
                LinearColor::new(1.0, 0.70, 0.20, 1.0)
            } else {
                colors.gui_success.into()
            };
            draw.stroke_circle(building.door_pos.up(0.5), 2.5, 0.7)
                .color(color);
        }
    }
    if let Some(truck) = selected_truck.and_then(|id| sim.get(id)) {
        let color = LinearColor::new(1.0, 0.70, 0.20, 1.0);
        if let Some(point) = truck.it.get_point() {
            draw.line(truck.trans.pos.up(0.5), point.up(0.5), 0.7)
                .color(color);
        }
        if let Some(route) = truck.it.get_route() {
            for traversal in route.reversed_route.iter().rev() {
                if let Some(points) = traversal.raw_points(map) {
                    draw.polyline(
                        points.iter().map(|point| point.up(0.5)).collect::<Vec<_>>(),
                        0.7,
                        false,
                    )
                    .color(color);
                }
            }
        }
    }
    let minutes = |ticks| ticks as f64 / prototypes::TICKS_PER_MINUTE as f64;
    let mut summary = format!(
        "{active} active fires · {on_scene} crews on scene · {unresolved} awaiting arrival"
    );
    if unresolved != 0 {
        summary.push_str(&format!(
            " · Oldest wait {:.1} min",
            minutes(oldest_pending)
        ));
    }
    summary
}

fn draw_selected_service_ring(
    uiworld: &UiWorld,
    map: &Map,
    kind: ServiceKind,
    draw: &mut ImmediateDraw,
) {
    if *uiworld.read::<Tool>() == Tool::SpecialBuilding {
        return;
    }
    let Some(building) = uiworld
        .read::<InspectedBuilding>()
        .e
        .and_then(|id| map.get(id))
    else {
        return;
    };
    let Some(service) = building
        .kind
        .as_goods_company()
        .and_then(|id| try_prototype(ServiceID::from(id)))
        .filter(|service| service.service_kind == kind && service.radius_m > 0.0)
    else {
        return;
    };

    const SEGMENTS: usize = 256;
    let center = building.obb.center();
    let points = (0..SEGMENTS)
        .map(|i| {
            let angle = Radians(i as f32 * std::f32::consts::TAU / SEGMENTS as f32);
            let pos = center + angle.vec2() * service.radius_m;
            pos.z(map.environment().height(pos).unwrap_or_default().max(0.0) + 0.4)
        })
        .collect::<Vec<_>>();
    let [r, g, b, a] = legend::MAX_REACH_COLOR;
    draw.polyline(points, 5.0, true)
        .color(LinearColor::new(r, g, b, a));
}

fn pickup_readout(waste: &SiteWaste, claim: Option<&StopClaim>, now: u64) -> Vec<String> {
    let waiting = f64::from(waste.units_q8) / 256.0;
    let next = match claim.filter(|claim| claim.expires > now) {
        Some(claim) if claim.estimated_arrival > now => format!(
            "Next pickup in {} min",
            (claim.estimated_arrival - now).div_ceil(TICKS_PER_MINUTE)
        ),
        Some(_) => "Pickup due now".into(),
        None if waste.request.is_some() => "Awaiting a truck assignment".into(),
        None => "No pickup scheduled".into(),
    };
    let mut lines = vec![format!("Waste waiting · {waiting:.1} units"), next];
    if let Some(last) = waste.last_pickup {
        let age = now.saturating_sub(last) / TICKS_PER_MINUTE;
        lines.push(format!("Last pickup {age} min ago"));
    }
    if waste.request.is_some_and(|request| now > request.due_by) {
        lines.push("Pickup overdue".into());
    }
    lines
}

fn garbage_summary(sim: &Simulation, site: Option<BuildingID>) -> Vec<String> {
    let waste = sim.read::<WasteBook>();
    let mut summary = vec![format!(
        "{} completed · {} missed pickups",
        waste.counters.pickups, waste.counters.missed_pickups,
    )];
    match site {
        Some(id) => {
            if let Some(site) = waste.site(id) {
                summary.extend(pickup_readout(
                    site,
                    waste.stop_claim(id),
                    elapsed_ticks(sim),
                ));
            } else if accepts_waste_collection(&sim.map(), id) {
                summary.push("No waste recorded yet · 0.0 units waiting".into());
                summary.push("No pickup scheduled".into());
            } else {
                summary.push("Waste collection unavailable here".into());
            }
        }
        None => summary.push("Select a building to see its pickup status".into()),
    }
    summary
}

fn draw_garbage_route(sim: &Simulation, map: &Map, truck: VehicleID, draw: &mut ImmediateDraw) {
    use simulation::garbage::ServiceTripPhase::*;
    let Some((site, bay)) = GarbageFleet::vehicle_owner(sim, truck) else {
        return;
    };
    let fleet = sim.read::<GarbageFleet>();
    let Some(trip) = fleet.depot(site).and_then(|depot| {
        depot
            .vehicles()
            .find_map(|(index, id, trip)| (index == bay && id == truck).then_some(trip).flatten())
    }) else {
        return;
    };
    if !matches!(
        trip.phase,
        Boarding | Merging | Outbound | Servicing | Returning
    ) {
        return;
    }
    let color = LinearColor::new(0.96, 0.73, 0.27, 1.0);
    let mut points = trip.route_polyline(map);
    if points.is_empty() {
        return;
    }
    if points.len() >= 2 {
        for point in &mut points {
            *point = point.up(0.7);
        }
        draw.polyline(points, 1.25, false).color(color);
    }
    let next_stop = trip.stops().nth(usize::from(trip.next_stop));
    if let Some(stop) = next_stop {
        if let Some(lane) = map.get(stop.anchor.lane) {
            let pos = lane
                .points
                .point_along(stop.anchor.offset_cm as f32 / 100.0);
            draw.stroke_circle(pos.up(0.7), 2.5, 0.8).color(color);
        }
    }
}

/// A severe case counts as untreated only after waiting this long, matching
/// the fire response window, so alerts and badges skip the normal dispatch.
pub(crate) const SEVERE_UNTREATED_WINDOW: u64 = 25 * TICKS_PER_MINUTE;

#[derive(Clone, Copy, Default)]
pub(crate) struct CaseCounts {
    pub(crate) waiting: usize,
    pub(crate) assigned: usize,
    pub(crate) aboard: usize,
    pub(crate) in_care: usize,
    pub(crate) recovering: usize,
    pub(crate) severe_untreated: usize,
}

impl CaseCounts {
    fn add(&mut self, status: CaseStatus, severe_untreated: bool) {
        match status {
            CaseStatus::Waiting => self.waiting += 1,
            CaseStatus::Assigned { .. } => self.assigned += 1,
            CaseStatus::Boarded { .. } | CaseStatus::ReturningAboard { .. } => self.aboard += 1,
            CaseStatus::InCare { .. } => self.in_care += 1,
            CaseStatus::Recovering { .. } => self.recovering += 1,
        }
        self.severe_untreated += usize::from(severe_untreated);
    }

    fn lines(self) -> [String; 2] {
        [
            format!(
                "{} waiting · {} assigned · {} aboard",
                self.waiting, self.assigned, self.aboard
            ),
            format!(
                "{} in treatment · {} recovering",
                self.in_care, self.recovering
            ),
        ]
    }
}

#[derive(Default)]
pub(crate) struct HealthReadout {
    pub(crate) revision: u64,
    pub(crate) addresses: BTreeMap<BuildingID, CaseCounts>,
    pub(crate) clinics: BTreeMap<BuildingID, CaseCounts>,
    pub(crate) full_clinics: BTreeSet<BuildingID>,
    pub(crate) severe_at: BTreeSet<BuildingID>,
    pub(crate) severe_episodes: BTreeMap<HumanID, Tick>,
    pub(crate) severe_untreated: Vec<(HumanID, Tick, Option<BuildingID>)>,
    pub(crate) city: CaseCounts,
}

#[derive(Default)]
struct HealthCache {
    map: usize,
    changes: Option<MapSubscriber>,
    revision: Option<(u64, CaseLedger)>,
    readout: HealthReadout,
}

thread_local! {
    static HEALTH: RefCell<HealthCache> = RefCell::new(HealthCache::default());
}

pub(crate) fn with_health_readout<R>(
    sim: &Simulation,
    read: impl FnOnce(&HealthReadout) -> R,
) -> R {
    let map = sim.map();
    let cases = sim.read::<Conditions>();
    let revision = (elapsed_ticks(sim), cases.ledger());
    HEALTH.with_borrow_mut(|cache| {
        let map_id = std::ptr::from_ref(&map.subscribers) as usize;
        if map_id != cache.map || cache.changes.is_none() {
            cache.map = map_id;
            cache.changes = Some(map.subscribers.subscribe_limited(UpdateType::Building, 1));
            cache.revision = None;
        }
        let changes = cache.changes.as_mut().unwrap();
        let cleared = changes.take_cleared();
        let edited = changes.take_updated_chunks().next().is_some();
        if cleared || edited || cache.revision != Some(revision) {
            cache.revision = Some(revision);
            let next = cache.readout.revision.wrapping_add(1);
            cache.readout = collect_health(sim, &map, &cases);
            cache.readout.revision = next;
        }
        read(&cache.readout)
    })
}

pub(crate) fn clinic_spec(building: &Building) -> Option<CareServiceSpec> {
    try_prototype(ServiceID::from(building.kind.as_goods_company()?))?.care
}

fn collect_health(sim: &Simulation, map: &Map, cases: &Conditions) -> HealthReadout {
    let mut readout = HealthReadout::default();
    let now = elapsed_ticks(sim);
    // The health table is sparse. Build address and bed indexes once for every
    // consumer of this world revision, without walking the city population.
    for (person, case) in cases.cases() {
        let Some(human) = sim.get(person) else {
            continue;
        };
        let origin = match case.origin {
            CaseOrigin::Illness { site } | CaseOrigin::Injury { site } => site,
        };
        let current = match human.location {
            Location::Building(site) => Some(site),
            _ => None,
        };
        let bed = case.status.bed();
        let clinic = bed.map(|bed| bed.clinic).or_else(|| case.walk_in_clinic());
        let severe = case.severity == Severity::Severe;
        let untreated = severe
            && matches!(
                case.status,
                CaseStatus::Waiting | CaseStatus::ReturningAboard { .. }
            )
            && now.saturating_sub(case.since.0) >= SEVERE_UNTREATED_WINDOW;
        readout.city.add(case.status, untreated);
        if let Some(clinic) = clinic {
            readout
                .clinics
                .entry(clinic)
                .or_default()
                .add(case.status, untreated);
        }
        let addresses = [current, Some(human.home.house), Some(origin), clinic];
        for (index, address) in addresses.iter().copied().enumerate() {
            if let Some(site) = address.filter(|_| !addresses[..index].contains(&address)) {
                readout
                    .addresses
                    .entry(site)
                    .or_default()
                    .add(case.status, untreated);
            }
        }
        if severe {
            readout.severe_episodes.insert(person, case.since);
        }
        if untreated {
            let address = addresses.into_iter().flatten().find(|&site| {
                map.get(site)
                    .is_some_and(|building| building.kind != BuildingKind::SiteRemnant)
            });
            readout.severe_untreated.push((person, case.since, address));
            if let Some(site) = address {
                readout.severe_at.insert(site);
            }
        }
    }
    for &site in readout.clinics.keys() {
        if let Some(spec) = map.get(site).and_then(clinic_spec) {
            if cases.occupied_beds(site) >= spec.beds as usize {
                readout.full_clinics.insert(site);
            }
        }
    }
    readout
}

fn health_summary(sim: &Simulation, map: &Map, site: Option<BuildingID>) -> Vec<String> {
    with_health_readout(sim, |health| {
        let Some(building) = site.and_then(|site| map.get(site)) else {
            return vec![
                format!(
                    "Citywide · {} waiting · {} in treatment",
                    health.city.waiting, health.city.in_care
                ),
                "Select a building to see cases at its address".into(),
            ];
        };
        let mut lines = Vec::new();
        if let Some(spec) = clinic_spec(building) {
            let beds = sim.read::<Conditions>().occupied_beds(building.id);
            let status = if health.full_clinics.contains(&building.id) {
                "Clinic full"
            } else {
                "Clinic open"
            };
            lines.push(format!("{status} · {beds} / {} beds claimed", spec.beds));
        } else if building.kind == BuildingKind::SiteRemnant {
            use simulation::souls::demolition::{demolition_quote, SiteRemnantCause::*};
            if let Ok(preview) = demolition_quote(sim, building.id) {
                if preview
                    .original_kind
                    .as_goods_company()
                    .and_then(|id| try_prototype(ServiceID::from(id)))
                    .is_some_and(|service| service.care.is_some())
                {
                    if let Some(cause) = preview.cause {
                        lines.push(
                            match cause {
                                Fire => "Clinic closed · Fire damage",
                                Decline => "Clinic closed · Building abandoned",
                                PlayerDemolition => "Clinic closed · Demolition",
                            }
                            .into(),
                        );
                    }
                }
            }
        }
        if let Some(counts) = health.addresses.get(&building.id) {
            lines.push("Cases linked to this address".into());
            lines.extend(counts.lines());
            if counts.severe_untreated > 0 {
                lines.push(format!("{} severe awaiting care", counts.severe_untreated));
            }
        } else {
            lines.push("No active cases at this address".into());
        }
        lines
    })
}

fn draw_ambulance_route(sim: &Simulation, map: &Map, vehicle: VehicleID, draw: &mut ImmediateDraw) {
    use simulation::garbage::ServiceTripPhase::{LeavingScene, Outbound, Returning};

    let Some((site, bay)) = HealthFleet::vehicle_owner(sim, vehicle) else {
        return;
    };
    let fleet = sim.read::<HealthFleet>();
    let moving = fleet.ambulances(site).any(|(index, id, trip)| {
        index == bay
            && id == Some(vehicle)
            && trip.is_some_and(|trip| matches!(trip.phase(), Outbound | LeavingScene | Returning))
    });
    if let Some(ambulance) = sim.get(vehicle).filter(|_| moving) {
        let color = LinearColor::new(0.30, 0.88, 1.0, 1.0);
        for segment in ambulance
            .it
            .remaining_directed_segments(map, ambulance.trans.pos)
        {
            if segment.len() >= 2 {
                draw.polyline(
                    segment
                        .into_iter()
                        .map(|point| point.up(0.8))
                        .collect::<Vec<_>>(),
                    1.25,
                    false,
                )
                .color(color);
            }
        }
    }
}

fn service_legend(
    uiworld: &UiWorld,
    icon: crate::service_icon::ServiceIcon,
    title: &'static str,
    lines: &[String],
) {
    use goryak::{
        blur_bg, mincolumn, minrow, on_secondary_container, padxy, secondary_container, textc,
    };
    use yakui::{reflow, Alignment, Dim2, Pivot};

    reflow(
        Alignment::TOP_LEFT,
        Pivot::TOP_LEFT,
        Dim2::pixels(12.0, 286.0),
        || {
            blur_bg(secondary_container().with_alpha(0.94), 8.0, || {
                padxy(10.0, 6.0, || {
                    mincolumn(4.0, || {
                        minrow(6.0, || {
                            let textures = uiworld.read::<crate::gui::textures::UiTextures>();
                            if let Some(icon) = textures.service_icon(icon) {
                                yakui::widgets::Image::new(icon, yakui::Vec2::splat(18.0)).show();
                            }
                            textc(on_secondary_container(), title);
                        });
                        for line in lines {
                            textc(on_secondary_container(), line.clone());
                        }
                    });
                });
            });
        },
    );
}

fn profiled_sites(map: &Map) -> impl Iterator<Item = BuildingID> + '_ {
    map.buildings()
        .values()
        .filter(|building| building.development().is_some())
        .map(|building| building.id)
}

fn profiled_consumer(
    sim: &Simulation,
    building: &Building,
    infos: &BuildingInfos,
    residences: &Residences,
    mode: OverlayMode,
) -> bool {
    let load = effective_load(
        building,
        residences.by_building.get(&building.id),
        active_business(building, infos, sim.world()),
    );
    match mode {
        OverlayMode::Power => {
            load.residential_power > Power::ZERO || load.business_power > Power::ZERO
        }
        OverlayMode::Water => load.water_demand() > 0.0,
        OverlayMode::Sewage => load.sewage_demand() > 0.0,
        _ => unreachable!(),
    }
}

fn utility_site(
    sim: &Simulation,
    map: &Map,
    mode: OverlayMode,
    building: &Building,
) -> Option<(OBB, bool, Option<simulation::map::ElectricityNetworkID>)> {
    let infos = sim.read::<BuildingInfos>();
    let residences = sim.read::<Residences>();
    let company = building.kind.as_goods_company().and_then(try_prototype);
    let service = company.and_then(|proto| try_prototype(ServiceID::from(proto.id)));
    let provider = match mode {
        OverlayMode::Power => company
            .and_then(|proto| proto.power_production)
            .is_some_and(|supply| supply > Power::ZERO),
        OverlayMode::Water => service.is_some_and(|p| p.service_kind == ServiceKind::WaterPump),
        OverlayMode::Sewage => service.is_some_and(|p| p.service_kind == ServiceKind::SewageOutlet),
        _ => unreachable!(),
    };
    let consumer = if building.development().is_some() {
        profiled_consumer(sim, building, &infos, &residences, mode)
    } else if mode == OverlayMode::Power {
        matches!(
            building.kind,
            BuildingKind::House | BuildingKind::GoodsCompany(_)
        )
    } else {
        match building.kind {
            BuildingKind::House => residence::uses_water(sim, building.id),
            _ => company
                .and_then(|p| p.water_consumption)
                .is_some_and(|rate| rate > 0.0),
        }
    };
    if !provider && !consumer {
        return None;
    }
    let network = map
        .electricity
        .net_id(building.id)
        .filter(|_| !building.is_orphaned());
    Some((marker_footprint(building), provider, network))
}

/// Mesh and zoned buildings stand taller than their lot, so their overlay tiles are padded.
fn marker_is_padded(company: GoodsCompanyID) -> bool {
    company.is_growable()
        || try_prototype(company)
            .is_none_or(|proto| render_asset(proto).is_mesh() || proto.zone.is_some())
}

fn marker_footprint(building: &Building) -> OBB {
    match building.kind {
        BuildingKind::GoodsCompany(company) if marker_is_padded(company) => {
            building.obb.expand(FOOTPRINT_PADDING)
        }
        _ => building.obb,
    }
}

pub(crate) fn is_coverage_receiver(kind: BuildingKind) -> bool {
    matches!(kind, BuildingKind::House)
        || kind.as_goods_company().is_some_and(|id| id.is_growable())
}

pub(crate) fn selector(uiworld: &UiWorld, show_unfinished_ui: bool) {
    use OverlayMode::*;

    const MODES: [(OverlayMode, &str, &str); 20] = [
        (Off, "", "Off"),
        (Transit, "Transport", "Public transport"),
        (Freight, "Transport", "Freight"),
        (LandValue, "Environment", "Land value"),
        (Noise, "Environment", "Noise"),
        (Pollution, "Environment", "Pollution"),
        (Coverage(ServiceKind::Health), "Services", "Health coverage"),
        (Coverage(ServiceKind::Fire), "Services", "Fire prevention reach"),
        (Coverage(ServiceKind::Police), "Services", "Police coverage"),
        (Coverage(ServiceKind::School), "Services", "School coverage"),
        (Coverage(ServiceKind::Garbage), "Services", "Garbage coverage"),
        (Coverage(ServiceKind::Park), "Services", "Park coverage"),
        (Happiness, "People", "Happiness and needs"),
        (PopulationDensity, "People", "Population density"),
        (Employment, "People", "Employment"),
        (Power, "Utilities", "Power"),
        (Water, "Utilities", "Water"),
        (Sewage, "Utilities", "Sewage"),
        (WaterBodies, "Utilities", "Water Bodies"),
        (Traffic, "Transport", "Traffic"),
    ];

    let show_traffic = traffic::AVAILABLE || show_unfinished_ui;
    let mut modes = MODES[..MODES.len() - usize::from(!show_traffic)].to_vec();
    if show_traffic {
        let traffic = modes.pop().unwrap();
        modes.insert(1, traffic);
    }
    let labels: Vec<_> = modes.iter().map(|(_, group, name)| {
        if group.is_empty() { format!("Info views · {name}") } else { format!("{group} · {name}") }
    }).collect();
    let label_refs: Vec<_> = labels.iter().map(String::as_str).collect();
    let mut manual = uiworld.write::<OverlayMode>();
    let mut selected = modes
        .iter()
        .position(|(option, _, _)| *option == *manual)
        .unwrap_or(0);
    if tooltip("Info views", || combo_box(&mut selected, &label_refs, 215.0)) {
        *manual = modes[selected].0;
    }
    let mode = current_overlay(*manual, uiworld);
    let empty = ground::is_empty(mode);
    match mode {
        WaterBodies => water_bodies::legend(),
        Transit => {
            let empty = uiworld.read::<ImmediateDraw>().persistent_orders.is_empty();
            CACHE.with_borrow(|cache| transit::legend(empty, &cache.transit_routes));
        }
        Traffic if !show_traffic => {}
        mode if mode.is_stub() => {}
        _ => {
            let label = modes
                .iter()
                .find_map(|&(option, _, label)| (option == mode).then_some(label))
                .unwrap_or(modes[selected].2);
            legend::render(mode, label, empty, uiworld);
            if ground::scalar_pending(mode) {
                legend::read_status(ReadStatus::Loading);
            }
            use crate::service_icon::ServiceIcon;
            CACHE.with_borrow(|cache| match mode {
                OverlayMode::Coverage(ServiceKind::Garbage) => {
                    service_legend(
                        uiworld,
                        ServiceIcon::Garbage,
                        "Waste collection",
                        &cache.garbage_summary,
                    );
                }
                OverlayMode::Coverage(ServiceKind::Health) => {
                    service_legend(
                        uiworld,
                        ServiceIcon::Clinic,
                        "Patient care",
                        &cache.health_summary,
                    );
                }
                _ => {}
            });
            if mode == OverlayMode::Coverage(ServiceKind::Fire) {
                CACHE.with_borrow(|cache| {
                    if !cache.fire_summary.is_empty() {
                        goryak::textc(goryak::on_secondary_container(), cache.fire_summary.clone());
                    }
                });
                goryak::textc(
                    goryak::on_secondary_container(),
                    "Verified response history unavailable",
                );
            }
        }
    }
    READOUTS.with_borrow(|reads| {
        VIEW_FENCE.with_borrow(|fence| {
            if mode.is_stub() {
                let status = reads
                    .mode_status
                    .filter(|(ticket, _)| ticket.mode == mode && fence.accepts(*ticket))
                    .map_or(ReadStatus::Loading, |(_, status)| status);
                legend::read_status(status);
            }
            if let Some((ticket, status, counts)) = reads.road {
                if mode == ticket.mode && fence.accepts(ticket) {
                    if let Some(counts) = counts {
                        goryak::textc(
                            goryak::on_secondary_container(),
                            format!(
                                "Selected road · {} cars · {} trucks · {} buses · {} pedestrians",
                                counts.cars, counts.trucks, counts.buses, counts.pedestrians,
                            ),
                        );
                    } else {
                        legend::read_status(status);
                    }
                }
            }
            if let Some((ticket, page)) = reads.manifest.as_ref() {
                if mode == ticket.mode && fence.accepts(*ticket) && page.stamp == ticket.source {
                    legend::live_manifest(page);
                }
            }
        })
    });
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use geom::{vec2, Vec2};

    use crate::rendering::immediate::OrderKind;

    /// Run the production `FacilityPage` over the whole map until it is whole.
    fn facility_marks(sim: &Simulation, mode: OverlayMode) -> Vec<ImmediateOrder> {
        let map = sim.map();
        let mut page = FacilityPage::new(map.environment().bounds(), 0);
        let mut draw = ImmediateDraw::default();
        for _ in 0..4096 {
            page.advance(
                sim,
                &map,
                mode,
                &mut draw,
                &mut cache::reference_frame_meter(),
            );
            if page.is_complete() {
                return draw.persistent_orders;
            }
        }
        panic!("the page never completed");
    }

    fn page_complete() -> bool {
        CACHE.with_borrow(|cache| {
            cache
                .facilities
                .as_ref()
                .is_some_and(|page| page.cursor.is_none())
        })
    }

    fn solar_city(ctx: &mut scenarios::ScenarioCtx) {
        use scenarios::builders::{grid_city, place_company};
        grid_city(ctx, vec2(700.0, 700.0), 3, 3, 200.0);
        for i in 0..3 {
            place_company(ctx, "solar-panel", vec2(740.0 + 60.0 * i as f32, 700.0)).unwrap();
        }
    }

    #[test]
    fn p12_f1_facility_markers_complete_while_the_city_grows_elsewhere() {
        use cache::fixtures::{view_ui, FarGrowth};
        use scenarios::ScenarioCtx;
        use simulation::SimulationOptions;

        // Must pass alone (nextest): set the cwd and init the registries.
        crate::init::ensure_test_env();
        let mut ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            ..SimulationOptions::LEGACY
        });
        solar_city(&mut ctx);
        let mut growth = FarGrowth::new(&mut ctx);
        let ui = view_ui(vec2(700.0, 700.0), 250.0, OverlayMode::Power);
        reset_world_cache();
        let (mut grown, mut done) = (0, None);
        for frame in 0..400 {
            if grown < 30 {
                grown += usize::from(growth.grow(&mut ctx));
            }
            draw_frame(&ctx.sim, &ui, &mut cache::reference_frame_meter());
            if page_complete() {
                done = Some((frame, grown));
                break;
            }
        }
        let (frame, grown) = done.expect("the page never reached Ready");
        assert!(
            (4..30).contains(&grown),
            "{grown} buildings were added in {frame} frames: the page waited for growth to stop"
        );
        assert!(ui.read::<ImmediateDraw>().persistent_orders.len() >= 3);
    }

    #[test]
    fn p12_f1_facility_marks_stay_up_until_the_replacement_is_whole() {
        use cache::fixtures::view_ui;
        use scenarios::builders::place_company;
        use scenarios::ScenarioCtx;
        use simulation::SimulationOptions;

        // Must pass alone (nextest): set the cwd and init the registries.
        crate::init::ensure_test_env();
        let mut ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            ..SimulationOptions::LEGACY
        });
        solar_city(&mut ctx);
        let ui = view_ui(vec2(700.0, 700.0), 250.0, OverlayMode::Power);
        reset_world_cache();
        let marks = |ui: &UiWorld| ui.read::<ImmediateDraw>().persistent_orders.len();
        for _ in 0..400 {
            draw_frame(&ctx.sim, &ui, &mut cache::reference_frame_meter());
            if page_complete() {
                break;
            }
        }
        assert!(page_complete());
        let before = marks(&ui);
        assert!(before >= 3);
        // An edit under the page queues a replacement that adds one more marker.
        place_company(&mut ctx, "solar-panel", vec2(740.0, 760.0)).unwrap();
        let mut grew = false;
        for _ in 0..400 {
            draw_frame(&ctx.sim, &ui, &mut cache::reference_frame_meter());
            let shown = marks(&ui);
            assert!(
                shown >= before,
                "{shown} marks shown, {before} before the edit"
            );
            if shown > before {
                grew = true;
                break;
            }
        }
        assert!(grew, "the replacement never replaced the old marks");
    }

    #[test]
    fn p12_g1_a_road_window_reads_under_the_stub_views() {
        use scenarios::{builders::grid_city, ScenarioCtx};
        use simulation::SimulationOptions;

        let mut ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        let road = grid_city(&mut ctx, vec2(700.0, 700.0), 2, 1, 160.0).roads[0];
        crate::init::init();
        for mode in [
            OverlayMode::Noise,
            OverlayMode::PopulationDensity,
            OverlayMode::Employment,
            OverlayMode::Off,
        ] {
            reset_world_cache();
            ctx.sim.set_info_observation(false);
            let ui = UiWorld::with_defaults();
            *ui.write::<OverlayMode>() = mode;
            ui.write::<crate::gui::InspectedRoad>().0 = Some(road);
            capture_info_view(&ui, &ctx.sim, 1, 1, &mut cache::reference_frame_meter());
            assert!(
                ctx.sim.info_observation_enabled(),
                "{mode:?}: the open road window reads nothing without observation"
            );
        }
    }

    #[test]
    fn p12_g1_the_fire_gate_alone_draws_the_history_readout() {
        use cache::fixtures::view_ui;
        use scenarios::ScenarioCtx;
        use simulation::info_views::fields::RegionalMode;
        use simulation::SimulationOptions;

        let ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            ..SimulationOptions::LEGACY
        });
        crate::init::init();
        // Only the Fire gate: the Coverage gate, and with it the fields view, is off.
        ctx.sim.set_regional_modes(&[RegionalMode::Fire]);
        ctx.sim.set_info_observation(true);
        let ui = view_ui(vec2(700.0, 700.0), 250.0, OverlayMode::Coverage(ServiceKind::Fire));
        reset_world_cache();
        for _ in 0..8 {
            draw_frame(&ctx.sim, &ui, &mut cache::reference_frame_meter());
        }
        let summary = CACHE.with_borrow(|cache| cache.fire_summary.clone());
        assert!(
            summary.contains("24-hour history") || summary.contains("24 game hours"),
            "the 24-hour history line is missing: {summary:?}"
        );
    }

    #[test]
    fn p12_f1_fire_view_keeps_live_markers_and_counts() {
        use geom::{Vec2, OBB};
        use prototypes::BuildingGen;
        use scenarios::ScenarioCtx;
        use simulation::souls::events::{events_update, offer_fixture_fire};
        use simulation::SimulationOptions;

        let mut ctx = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            ..SimulationOptions::LEGACY
        });
        crate::init::init();
        let site = ctx
            .sim
            .write::<Map>()
            .build_special_building(
                &OBB::new(vec2(700.0, 700.0), Vec2::X, 20.0, 20.0),
                BuildingKind::House,
                BuildingGen::House,
                None,
                None,
            )
            .unwrap();
        assert!(offer_fixture_fire(&ctx.sim, site));
        events_update(&mut ctx.sim);
        assert!(fire_incident(&ctx.sim, site).is_some());

        let ui = UiWorld::with_defaults();
        let mut draw = ImmediateDraw::default();
        let around = |at: Vec2| AABB::new_ll_ur(at - Vec2::splat(200.0), at + Vec2::splat(200.0));
        let summary = draw_fire_response(
            &ctx.sim,
            &ui,
            &ctx.sim.map(),
            around(vec2(700.0, 700.0)),
            &mut draw,
        );
        assert!(
            summary.starts_with("1 active fires · 0 crews on scene · 1 awaiting arrival"),
            "{summary}"
        );
        assert!(draw
            .orders
            .iter()
            .any(|order| matches!(order.kind, OrderKind::StrokeCircle { .. })));
        // A marker outside the view is not drawn, but it is still counted.
        let mut elsewhere = ImmediateDraw::default();
        let summary = draw_fire_response(
            &ctx.sim,
            &ui,
            &ctx.sim.map(),
            around(vec2(3000.0, 3000.0)),
            &mut elsewhere,
        );
        assert!(summary.starts_with("1 active fires"));
        assert!(elsewhere.orders.is_empty());
    }

    #[test]
    fn p9b_2c_directed_route_clips_at_the_stop_and_leaves_deleted_legs_open() {
        use geom::vec3;
        use simulation::map::{LaneKind, LanePatternBuilder, ProjectFilter, TraverseKind};
        use simulation::map_dynamic::Itinerary;

        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let sim = Simulation::new_authored_flat(1, 0).unwrap();
        let mut map = sim.write::<Map>();
        let points = [
            vec3(80.0, 100.0, 0.0),
            vec3(350.0, 100.0, 0.0),
            vec3(350.0, 300.0, 0.0),
            vec3(80.0, 300.0, 0.0),
        ];
        let roads: Vec<_> = points
            .windows(2)
            .map(|pair| {
                let from = map.project(pair[0], 0.0, ProjectFilter::ALL);
                let to = map.project(pair[1], 0.0, ProjectFilter::ALL);
                map.try_connect(from, to, None, &LanePatternBuilder::default().build())
                    .unwrap()
                    .road
            })
            .collect();
        let along = |map: &Map, road: simulation::map::RoadID, direction: Vec2| {
            map.get(road)
                .unwrap()
                .lanes_iter()
                .find_map(|(id, kind)| {
                    let lane = &map.lanes()[id];
                    (kind == LaneKind::Driving
                        && (lane.points.last() - lane.points.first())
                            .xy()
                            .dot(direction)
                            > 0.0)
                        .then_some(id)
                })
                .unwrap()
        };
        let start = along(&map, roads[0], Vec2::X);
        let destination = along(&map, roads[2], -Vec2::X);
        let middle = along(&map, roads[1], Vec2::Y);
        let position = map.lanes()[start].points.point_along(70.0);
        let stop = map.lanes()[destination].points.point_along(90.0);
        let itinerary =
            Itinerary::route_to_lane(Tick(0), position, &map, destination, 90.0).unwrap();
        assert!(itinerary
            .get_route()
            .unwrap()
            .reversed_route
            .iter()
            .any(|leg| leg.kind == TraverseKind::Lane(middle)));
        let intact = itinerary.remaining_directed_segments(&map, position);
        assert!(intact.first().unwrap()[0].is_close(position, 0.01));
        assert!(intact.last().unwrap().last().unwrap().is_close(stop, 0.01));
        assert!(
            intact
                .last()
                .unwrap()
                .last()
                .unwrap()
                .distance(map.lanes()[destination].points.last())
                > 10.0
        );

        assert!(map.remove_road(roads[1]).is_some());
        let edited = itinerary.remaining_directed_segments(&map, position);
        assert!(edited.len() < intact.len());
        assert!(edited
            .windows(2)
            .any(|pair| { pair[0].last().unwrap().distance(pair[1][0]) > 50.0 }));
    }

    pub(crate) fn garbage_city() -> (Simulation, BuildingID, BuildingID) {
        garbage_city_with_idle_depots(0)
    }

    pub(crate) fn garbage_city_with_idle_depots(
        idle_depots: usize,
    ) -> (Simulation, BuildingID, BuildingID) {
        use geom::vec3;
        use prototypes::BuildingGen;
        use simulation::map::LanePatternBuilder;
        use simulation::souls::desire::{Work, WorkKind};
        use simulation::souls::goods_company::company_soul;
        use simulation::souls::human::spawn_human;
        use simulation::souls::residence::on_house_built;
        use simulation::transportation::Location;
        use simulation::world_command::WorldCommand;
        use simulation::SoulID;

        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let mut sim =
            Simulation::new_authored_flat(if idle_depots == 0 { 1 } else { 4 }, 21).unwrap();
        let depot_proto = GoodsCompanyID::new("garbage-depot");
        for row in 0..idle_depots.div_ceil(8) {
            let y = 480.0 + row as f32 * 100.0;
            let road = sim
                .write::<Map>()
                .try_connect(
                    simulation::map::MapProject::ground(vec3(70.0, y, 0.0)),
                    simulation::map::MapProject::ground(vec3(1100.0, y, 0.0)),
                    None,
                    &LanePatternBuilder::default().build(),
                )
                .unwrap()
                .road;
            for column in 0..8.min(idle_depots - row * 8) {
                sim.apply_commands([&WorldCommand::MapBuildSpecialBuilding {
                    pos: OBB::new(
                        vec2(130.0 + column as f32 * 110.0, y + 32.0),
                        Vec2::Y,
                        20.0,
                        20.0,
                    ),
                    kind: BuildingKind::GoodsCompany(depot_proto),
                    gen: BuildingGen::NoWalkway {
                        door_pos: vec2(0.0, -9.0),
                    },
                    zone: None,
                    connected_road: Some(road),
                }]);
            }
        }
        let roads = {
            let mut map = sim.write::<Map>();
            let pattern = LanePatternBuilder::default().build();
            let corners = [
                vec3(70.0, 95.0, 0.0),
                vec3(420.0, 95.0, 0.0),
                vec3(420.0, 280.0, 0.0),
                vec3(70.0, 280.0, 0.0),
                vec3(70.0, 95.0, 0.0),
            ];
            corners
                .windows(2)
                .map(|pair| {
                    use simulation::map::ProjectFilter;
                    let from = map.project(pair[0], 0.0, ProjectFilter::ALL);
                    let to = map.project(pair[1], 0.0, ProjectFilter::ALL);
                    map.try_connect(from, to, None, &pattern).unwrap().road
                })
                .collect::<Vec<_>>()
        };

        let generator_proto = GoodsCompanyID::new("solar-panel");
        let generator = sim
            .write::<Map>()
            .build_special_building(
                &OBB::new(vec2(378.0, 187.0), Vec2::Y, 20.0, 20.0),
                BuildingKind::GoodsCompany(generator_proto),
                BuildingGen::NoWalkway {
                    door_pos: Vec2::ZERO,
                },
                None,
                Some(roads[1]),
            )
            .unwrap();
        company_soul(&mut sim, generator, generator_proto).unwrap();
        sim.apply_commands([&WorldCommand::MapBuildSpecialBuilding {
            pos: OBB::new(vec2(220.0, 127.0), Vec2::Y, 20.0, 20.0),
            kind: BuildingKind::GoodsCompany(depot_proto),
            gen: BuildingGen::NoWalkway {
                door_pos: vec2(0.0, -9.0),
            },
            zone: None,
            connected_road: Some(roads[0]),
        }]);
        let depot = sim
            .map()
            .buildings()
            .values()
            .find(|building| {
                building.kind == BuildingKind::GoodsCompany(depot_proto)
                    && building.connected_road == Some(roads[0])
            })
            .unwrap()
            .id;
        let Some(SoulID::GoodsCompany(operator)) = company_soul(&mut sim, depot, depot_proto)
        else {
            panic!("garage operator missing");
        };

        let mut residents = Vec::new();
        for x in [110.0, 148.0, 186.0, 224.0, 262.0, 300.0, 338.0, 376.0] {
            let house = sim
                .write::<Map>()
                .build_special_building(
                    &OBB::new(vec2(x, 249.0), Vec2::Y, 20.0, 20.0),
                    BuildingKind::House,
                    BuildingGen::NoWalkway {
                        door_pos: vec2(0.0, 9.0),
                    },
                    None,
                    Some(roads[2]),
                )
                .unwrap();
            sim.write::<BuildingInfos>().insert(house);
            on_house_built(&sim, house);
            while let Some(person) = spawn_human(&mut sim, house) {
                residents.push(person);
            }
        }
        let world = sim.world_mut_unchecked();
        for &person in &residents[..6] {
            world.edit_human(person, |human| {
                human.location = Location::Building(depot);
                human.work = Some(Work::new(depot, WorkKind::Worker, 0.0));
            });
        }
        world.companies[operator].workers.0 = residents[..6].to_vec();
        simulation::economy::jobtiers::migrate_filled_jobs(&sim);
        (sim, depot, generator)
    }

    pub(crate) fn garbage_schedule() -> simulation::utils::scheduler::SeqSchedule {
        let mut schedule = Simulation::schedule();
        schedule.retain_systems(|name| {
            matches!(
                name,
                "electricity_flow_system"
                    | "refresh_electricity_flow_system"
                    | "vehicle_decision_system"
                    | "vehicle_state_update_system"
                    | "transport_grid_synchronize"
                    | "routing_changed_system"
                    | "routing_update_system"
                    | "itinerary_update"
                    | "road_throughput_update"
                    | "budget_update"
                    | "service_demand_update"
                    | "garbage_update"
                    | "update_map"
            )
        });
        schedule
    }

    pub(crate) fn tick_to_garbage_phase(
        sim: &mut Simulation,
        schedule: &mut simulation::utils::scheduler::SeqSchedule,
        site: BuildingID,
        phase: simulation::garbage::ServiceTripPhase,
    ) -> simulation::VehicleID {
        for _ in 0..prototypes::TICKS_PER_DAY {
            let truck = sim
                .read::<simulation::garbage::GarbageFleet>()
                .depot(site)
                .unwrap()
                .vehicles()
                .find_map(|(_, truck, trip)| (trip?.phase == phase).then_some(truck));
            if let Some(truck) = truck {
                return truck;
            }
            sim.tick(schedule, []);
        }
        panic!("depot did not reach {phase:?}");
    }

    #[test]
    fn p9b_1d_selected_truck_draws_the_clipped_itinerary_and_next_stop() {
        use crate::rendering::immediate::OrderKind;
        use simulation::garbage::ServiceTripPhase;

        let (mut sim, depot, _) = garbage_city();
        let truck = tick_to_garbage_phase(
            &mut sim,
            &mut garbage_schedule(),
            depot,
            ServiceTripPhase::Outbound,
        );
        let map = sim.map();
        let fleet = sim.read::<GarbageFleet>();
        let trip = fleet
            .depot(depot)
            .unwrap()
            .vehicles()
            .find_map(|(_, _, trip)| trip)
            .unwrap();
        let claim = trip.stops().nth(usize::from(trip.next_stop)).unwrap();
        let lane = map.get(claim.anchor.lane).unwrap();
        let anchor = lane
            .points
            .point_along(claim.anchor.offset_cm as f32 / 100.0);
        assert!(anchor.distance(lane.points.first()) > 1.0);
        assert!(anchor.distance(lane.points.last()) > 1.0);

        let mut orders = ImmediateDraw::default();
        draw_garbage_route(&sim, &map, truck, &mut orders);
        assert_eq!(orders.orders.len(), 2);
        let OrderKind::PolyLine { points, .. } = &orders.orders[0].kind else {
            panic!("expected a route polyline");
        };
        let expected = trip
            .route_polyline(&map)
            .into_iter()
            .map(|pos| pos.up(0.7))
            .collect::<Vec<_>>();
        assert_eq!(points, &expected);
        assert!(points
            .iter()
            .any(|point| point.distance(anchor.up(0.7)) < 0.01));
        let OrderKind::StrokeCircle { pos, .. } = orders.orders[1].kind else {
            panic!("expected a stop marker");
        };
        assert_eq!(pos, anchor.up(0.7));

        let mut unrelated = ImmediateDraw::default();
        draw_garbage_route(&sim, &map, VehicleID::default(), &mut unrelated);
        assert!(unrelated.orders.is_empty());
    }

    #[test]
    fn p9b_1d_garbage_coverage_key_is_the_coverage_revision() {
        let (sim, _, _) = garbage_city();
        let garbage = OverlayMode::Coverage(ServiceKind::Garbage);
        assert_eq!(
            garbage.data_version(&sim, &sim.map()),
            sim.read::<CoverageGrid>().revision(ServiceKind::Garbage)
        );
    }

    #[test]
    fn p9b_1d_no_waste_record_keeps_the_selected_address() {
        let (sim, depot, _) = garbage_city();
        let house = sim
            .map()
            .buildings()
            .values()
            .find(|building| building.kind == BuildingKind::House)
            .unwrap()
            .id;
        assert!(sim.read::<WasteBook>().site(house).is_none());
        let summary = garbage_summary(&sim, Some(house));
        assert!(
            summary
                .iter()
                .any(|line| line.starts_with("No waste recorded yet")),
            "{summary:?}"
        );
        assert!(
            summary.iter().any(|line| line == "No pickup scheduled"),
            "{summary:?}"
        );
        let summary = garbage_summary(&sim, Some(depot));
        assert!(
            summary
                .iter()
                .any(|line| line == "Waste collection unavailable here"),
            "{summary:?}"
        );
    }

    #[test]
    fn p9b_1d_pending_road_edit_hides_the_broken_route() {
        let (mut sim, depot, _) = garbage_city();
        let truck = tick_to_garbage_phase(
            &mut sim,
            &mut garbage_schedule(),
            depot,
            simulation::garbage::ServiceTripPhase::Outbound,
        );
        let road = sim.map().get(depot).unwrap().connected_road.unwrap();
        sim.write::<Map>().remove_road(road).unwrap();
        let mut orders = ImmediateDraw::default();
        draw_garbage_route(&sim, &sim.map(), truck, &mut orders);
        assert!(
            orders.orders.is_empty(),
            "a pending road edit left stale route geometry"
        );
    }

    #[test]
    fn p9b_1d_pickup_readout_uses_waiting_units_elapsed_eta_and_pickup_history() {
        use simulation::garbage::{SiteWaste, StopClaim};
        use simulation::souls::service_access::DirectedLaneAnchor;

        let minute = prototypes::TICKS_PER_MINUTE;
        let site = SiteWaste {
            units_q8: 12 * 256 + 128,
            last_pickup: Some(40 * minute),
            last_pickup_delay: Some(15 * minute),
            ..SiteWaste::default()
        };
        let claim = StopClaim {
            site: BuildingID::default(),
            depot: BuildingID::default(),
            bay: 0,
            vehicle: Default::default(),
            planned_q8: 256,
            claimed_at: 48 * minute,
            estimated_arrival: 53 * minute,
            expires: 60 * minute,
            anchor: DirectedLaneAnchor {
                lane: Default::default(),
                offset_cm: 0,
            },
        };
        assert_eq!(
            pickup_readout(&site, Some(&claim), 50 * minute),
            [
                "Waste waiting · 12.5 units",
                "Next pickup in 3 min",
                "Last pickup 10 min ago"
            ],
        );
        assert_eq!(
            pickup_readout(&site, Some(&claim), 55 * minute)[1],
            "Pickup due now"
        );
        assert_eq!(
            pickup_readout(&site, Some(&claim), 60 * minute)[1],
            "No pickup scheduled"
        );
    }

    #[test]
    fn water_w4_overlay_toggles_keep_the_original_subscription() {
        use geom::{Camera, Vec3};

        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        reset_world_cache();
        let sim = Simulation::new_authored_flat(1, 0).unwrap();
        let mut ui = UiWorld::with_defaults();
        ui.insert(crate::rendering::OrbitCamera::from_camera(Camera::new(
            Vec3::ZERO,
            800.0,
            600.0,
        )));
        *ui.write::<OverlayMode>() = OverlayMode::Power;
        draw(&sim, &ui);
        water_bodies::prepare(&sim.map(), 30);
        let mut original = water_bodies::test_subscriber();
        for _ in 0..3 {
            *ui.write::<OverlayMode>() = OverlayMode::WaterBodies;
            draw(&sim, &ui);
            sim.map().subscribers.dispatch_clear();
            water_bodies::prepare(&sim.map(), 30);
            *ui.write::<OverlayMode>() = OverlayMode::Power;
            draw(&sim, &ui);
            assert!(
                !original.take_cleared(),
                "the original subscriber was never drained"
            );
        }
        water_bodies::prepare(&sim.map(), 30);
        assert!(!water_bodies::world_cache_is_clear());
        reset_world_cache();
        assert!(world_cache_is_clear());
    }

    #[test]
    fn marker_padding_follows_the_rendered_asset() {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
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
            assert!(marker_is_padded(GoodsCompanyID::new(name)), "{name}");
        }
    }

    #[test]
    fn u3_placement_overlay_and_manual_restore() {
        use prototypes::GoodsCompanyID;
        use scenarios::ScenarioCtx;
        use simulation::SimulationOptions;

        let _test = ScenarioCtx::new(SimulationOptions::LEGACY);
        let manual = OverlayMode::Transit;
        let mut preview = PlacementPreview::default();
        for (prototype, expected) in [
            ("coal-power-plant", OverlayMode::Power),
            ("flour-factory", OverlayMode::Pollution),
            ("school", OverlayMode::Coverage(ServiceKind::School)),
            ("clinic", OverlayMode::Coverage(ServiceKind::Health)),
            ("police-station", OverlayMode::Coverage(ServiceKind::Police)),
            ("fire-station", OverlayMode::Coverage(ServiceKind::Fire)),
            ("park", OverlayMode::Coverage(ServiceKind::Park)),
            ("water-pump", OverlayMode::Water),
            ("sewage-outlet", OverlayMode::Sewage),
        ] {
            preview.company = Some(GoodsCompanyID::new(prototype));
            assert_eq!(
                effective_overlay(manual, Tool::SpecialBuilding, &preview),
                expected,
                "{prototype}"
            );
            assert_eq!(effective_overlay(manual, Tool::Hand, &preview), manual);
        }
        assert_eq!(
            effective_overlay(manual, Tool::SpecialBuilding, &PlacementPreview::default()),
            manual
        );
    }

    #[test]
    fn coverage_overlay_uses_high_opacity_for_uncovered_receivers() {
        let scale = OverlayMode::Coverage(ServiceKind::School).scale().unwrap();
        let [r, g, b, alpha] = scale.color(0.0);
        assert!(r >= 0.5 && g <= 0.025 && b <= 0.025);
        assert!(alpha >= 0.9);
    }

    #[test]
    fn coverage_overlay_draws_receivers_and_only_the_selected_service_kind() {
        use prototypes::{BuildingGen, GoodsCompanyID};
        use scenarios::ScenarioCtx;
        use simulation::SimulationOptions;

        let test = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        let sites = [
            BuildingKind::House,
            BuildingKind::House,
            BuildingKind::GoodsCompany(GoodsCompanyID::new("school")),
            BuildingKind::GoodsCompany(GoodsCompanyID::new("clinic")),
        ];
        let mut map = test.sim.write::<Map>();
        let buildings = sites.map(|kind| {
            let center = vec2(400.0 + 40.0 * map.buildings().len() as f32, 450.0);
            let id = map
                .build_special_building(
                    &OBB::new(center, Vec2::X, 20.0, 20.0),
                    kind,
                    BuildingGen::CenteredDoor {
                        vertical_factor: 1.0,
                    },
                    None,
                    None,
                )
                .unwrap();
            (id, center)
        });
        drop(map);
        test.sim
            .write::<CoverageGrid>()
            .by_kind
            .entry(ServiceKind::School)
            .or_default()
            .insert(buildings[0].0, 95.0);

        let mode = OverlayMode::Coverage(ServiceKind::School);
        let scale = mode.scale().unwrap();
        let marks = facility_marks(&test.sim, mode);
        let rgba = |color: LinearColor| [color.r, color.g, color.b, color.a];
        let tint_at = |index: usize| {
            marks.iter().find_map(|mark| match mark.kind {
                OrderKind::OBB { obb, .. } if obb.center() == buildings[index].1 => {
                    Some(rgba(mark.color))
                }
                _ => None,
            })
        };
        assert_eq!(tint_at(0), Some(rgba(scale.color(95.0).into())));
        assert_eq!(tint_at(1), Some(rgba(scale.color(0.0).into())));
        let near = |mark: &ImmediateOrder, index: usize| match &mark.kind {
            OrderKind::PolyLine { points, .. } => {
                points[0].xy().distance(buildings[index].1) < 40.0
            }
            _ => false,
        };
        let outlines: Vec<_> = marks
            .iter()
            .filter(|mark| rgba(mark.color) == rgba(legend::INACTIVE_PROVIDER_COLOR.into()))
            .collect();
        assert_eq!(outlines.len(), 1);
        assert!(near(outlines[0], 2));
        assert_eq!(tint_at(3), None);
        assert!(!marks.iter().any(|mark| near(mark, 3)));
    }

    #[test]
    fn p2_ui_wire_tints_procedural_specials_beyond_their_footprint() {
        use prototypes::{BuildingGen, GoodsCompanyID};
        use scenarios::{builders::grid_city, ScenarioCtx};
        use simulation::SimulationOptions;

        let mut test = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        let grid = grid_city(&mut test, vec2(700.0, 700.0), 4, 4, 160.0);
        let mut map = test.sim.write::<Map>();
        let sites = [
            ("vegetable-farm", vec2(400.0, 450.0)),
            ("cereal-farm", vec2(550.0, 450.0)),
        ];
        let mut farms = Vec::new();
        for (prototype, center) in sites {
            let id = map
                .build_special_building(
                    &OBB::new(center, Vec2::X, 100.0, 100.0),
                    BuildingKind::GoodsCompany(GoodsCompanyID::new(prototype)),
                    BuildingGen::CenteredDoor {
                        vertical_factor: 1.0,
                    },
                    None,
                    Some(grid.roads[0]),
                )
                .unwrap();
            farms.push((id, GoodsCompanyID::new(prototype)));
        }
        drop(map);
        // Only a staffed business draws power, so the farms need companies and workers.
        for (id, prototype) in farms {
            test.sim.write::<BuildingInfos>().insert(id);
            let Some(simulation::SoulID::GoodsCompany(company)) =
                simulation::souls::goods_company::company_soul(&mut test.sim, id, prototype)
            else {
                panic!("expected the farm to open");
            };
            test.sim.world_mut_unchecked().companies[company]
                .workers
                .0
                .push(simulation::HumanID::default());
        }

        let marks = facility_marks(&test.sim, OverlayMode::Power);
        for (prototype, center) in sites {
            let footprint = marks
                .iter()
                .find_map(|mark| match mark.kind {
                    OrderKind::OBB { obb, .. } if obb.center() == center => Some(obb),
                    _ => None,
                })
                .unwrap();
            assert!(footprint.bbox().w() > 100.0, "{prototype}");
        }
    }

    #[test]
    fn zones2_fix_power_markers_follow_staffing_on_a_shared_network() {
        use common::saveload::{Bincode, Encoder};
        use scenarios::ScenarioCtx;
        use simulation::map::{
            Density, GrowableBusinessState, GrowableDevelopment, GrowableSiteState,
            LanePatternBuilder, MapProject, ZoneCell, ZoneKind,
        };
        use simulation::map_dynamic::electricity_flow_system;
        use simulation::souls::goods_company::company_soul;
        use simulation::{HumanID, SimulationOptions, SoulID};

        let _init = ScenarioCtx::new(SimulationOptions::LEGACY);
        let mut sim = Simulation::new_authored_flat(1, 0).unwrap();
        let proto = GoodsCompanyID::new("commercial-l1");
        let (store, house) = {
            let mut map = sim.write::<Map>();
            map.make_connection(
                MapProject::ground(vec2(100.0, 100.0).z(0.0)),
                MapProject::ground(vec2(400.0, 100.0).z(0.0)),
                None,
                &LanePatternBuilder::default().build(),
            )
            .unwrap();
            let lot = map.lots().keys().next().unwrap();
            let store = map
                .place_growable(lot, BuildingKind::GoodsCompany(proto))
                .unwrap();
            // The production placement API deliberately does not commission profiled sites yet.
            let building = map.get(store).unwrap();
            let record = Bincode::encode(building).unwrap();
            let profile = GrowableDevelopment {
                zone: ZoneCell {
                    kind: ZoneKind::Commercial,
                    density: Density::Low,
                },
                level: 1,
                floors: 1,
                roof_z: building.height + 4.0,
                approved_value_band: 0,
                home: None,
                planned_jobs: 12,
                site: GrowableSiteState::Active,
                business: Some(GrowableBusinessState::AwaitingSpawn),
                frozen_shell: None,
            };
            let mut encoded = Bincode::encode(&*map).unwrap();
            let start = encoded
                .windows(record.len())
                .position(|bytes| bytes == record.as_slice())
                .unwrap();
            let option = start + record.len() - 1;
            assert_eq!(encoded[option], 0);
            encoded.splice(option..=option, Bincode::encode(&Some(profile)).unwrap());
            *map = Bincode::decode(&encoded).unwrap();
            let lot = map.lots().keys().next().unwrap();
            (store, map.build_house(lot).unwrap())
        };
        sim.write::<BuildingInfos>().insert(store);
        let Some(SoulID::GoodsCompany(company)) = company_soul(&mut sim, store, proto) else {
            panic!("expected the profiled store to open");
        };
        let net = sim.map().electricity.net_id(store).unwrap();
        assert_eq!(sim.map().electricity.net_id(house), Some(net));

        let mode = OverlayMode::Power;
        let sample = |sim: &mut Simulation| {
            let (world, resources) = sim.unrestricted_world_res().unwrap();
            electricity_flow_system(world, resources);
            let stats = sim.read::<ElectricityFlow>().network_stats(net);
            let center = sim.map().get(store).unwrap().obb.center();
            let marked = facility_marks(sim, mode).iter().any(
                |mark| matches!(mark.kind, OrderKind::OBB { obb, .. } if obb.center() == center),
            );
            (marked, stats)
        };
        let (marked, before) = sample(&mut sim);
        assert!(!marked);
        sim.world_mut_unchecked().companies[company]
            .workers
            .0
            .push(HumanID::default());
        let (marked, after) = sample(&mut sim);
        assert!(marked);
        assert!(before.consumed_power > Power::ZERO && after.consumed_power > Power::ZERO);
        assert_eq!(
            (before.blackout, before.produced_power),
            (after.blackout, after.produced_power)
        );
        sim.world_mut_unchecked().companies[company]
            .workers
            .0
            .clear();
        let (marked, _) = sample(&mut sim);
        assert!(!marked);
    }

    #[test]
    fn coverage_overlay_version_tracks_per_kind_snapshots() {
        use prototypes::{GameTime, Tick};
        use scenarios::ScenarioCtx;
        use simulation::map_dynamic::coverage_update;
        use simulation::SimulationOptions;

        let mut test = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        let school = OverlayMode::Coverage(ServiceKind::School);
        let health = OverlayMode::Coverage(ServiceKind::Health);

        let versions = |sim: &Simulation| {
            let map = sim.map();
            (
                school.data_version(sim, &map),
                health.data_version(sim, &map),
            )
        };
        for (tick, school_updated, health_updated) in [
            (100, false, true),
            (699, false, false),
            (700, true, false),
            (701, false, false),
        ] {
            let (school_before, health_before) = versions(&test.sim);
            test.sim.write::<GameTime>().tick = Tick(tick);
            coverage_update(&mut test.sim);
            let (school_after, health_after) = versions(&test.sim);
            assert_eq!(school_before != school_after, school_updated);
            assert_eq!(health_before != health_after, health_updated);
        }
    }

    #[test]
    #[ignore = "run in release to measure overlay CPU cost"]
    fn p2e_fix_overlay_10k() {
        use crate::gui::Tool;
        use crate::rendering::{immediate::OrderKind, OrbitCamera};
        use engine::Tesselator;
        use geom::{vec3, Camera, Radians};
        use prototypes::{GameTime, GoodsCompanyID};
        use scenarios::{builders::grid_city, ScenarioCtx};
        use simulation::SimulationOptions;
        use std::time::Instant;

        let mut test = ScenarioCtx::new(SimulationOptions {
            terrain_size: 10,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        let road = grid_city(&mut test, vec2(4600.0, 4600.0), 2, 2, 160.0).roads[0];
        let bakery = GoodsCompanyID::new("bakery");
        let mut map = test.sim.write::<Map>();
        for x in 0..100 {
            for y in 0..100 {
                let center = vec2(200.0 + 40.0 * x as f32, 240.0 + 40.0 * y as f32);
                map.build_special_building(
                    &OBB::new(center, Vec2::X, 20.0, 20.0),
                    BuildingKind::GoodsCompany(bakery),
                    bakery.prototype().bgen,
                    None,
                    Some(road),
                )
                .unwrap();
            }
        }
        assert_eq!(
            map.buildings()
                .values()
                .filter(|b| b.kind == BuildingKind::GoodsCompany(bakery))
                .count(),
            10_000
        );
        drop(map);

        let mut orbit = OrbitCamera::load((1600, 900));
        orbit.camera = Camera::new(vec3(3000.0, 2000.0, 0.0), 1600.0, 900.0);
        orbit.camera.yaw = Radians(0.0);
        orbit.camera.pitch = Radians(0.28);
        orbit.camera.dist = 1500.0;
        orbit.camera.update();
        let mut ui = UiWorld::default();
        ui.insert(orbit);
        ui.insert(OverlayMode::Power);
        ui.insert(ImmediateDraw::default());
        ui.insert(Tool::Hand);
        draw(&test.sim, &ui);

        for moving in [false, true] {
            let mut samples = Vec::new();
            let (mut vertices, mut indices) = (Vec::new(), Vec::new());
            let (mut orders, mut quads) = (0, 0);
            for frame in 0..250 {
                test.sim.write::<GameTime>().tick.0 += 1;
                if moving {
                    let camera = &mut ui.camera_mut().camera;
                    camera.pos.y = 2000.0 + (frame % 20) as f32;
                    camera.update();
                }
                vertices.clear();
                indices.clear();

                let at = Instant::now();
                draw(&test.sim, &ui);
                let mut tess = Tesselator::new(&mut vertices, &mut indices, None, 1.0);
                ui.camera().cull_tess(&mut tess);
                let immediate = ui.read::<ImmediateDraw>();
                orders = immediate.persistent_orders.len();
                for order in &immediate.persistent_orders {
                    let OrderKind::OBB { obb, z } = order.kind else {
                        unreachable!()
                    };
                    let [width, height] = obb.axis();
                    tess.set_color(order.color);
                    tess.draw_rect_cos_sin(
                        obb.center().z(z),
                        width.mag(),
                        height.mag(),
                        width.normalize(),
                    );
                }
                samples.push(at.elapsed().as_secs_f64() * 1000.0);
                quads = vertices.len() / 4;
            }
            samples.sort_unstable_by(f64::total_cmp);
            println!("moving={moving}, visible={orders}, tessellated={quads}, median={:.3} ms, p95={:.3} ms",
                samples[samples.len() / 2], samples[samples.len() * 95 / 100]);
        }
    }

    #[test]
    fn p2e_legend_maps_binary_and_clamped_overlay_values() {
        assert_eq!(OverlayMode::Off.scale(), None);
        let power = OverlayMode::Power.scale().unwrap();
        assert_eq!(power.labels, ["Blackout / disconnected", "Powered"]);
        assert_ne!(power.color(0.0), power.color(1.0));

        let school = OverlayMode::Coverage(ServiceKind::School).scale().unwrap();
        assert_eq!(school.labels, ["0%", "100%"]);
        assert_eq!(school.color(-1.0), school.color(0.0));
        assert_eq!(school.color(150.0), school.color(100.0));
        assert_ne!(school.color(50.0), school.color(100.0));

        let pollution = OverlayMode::Pollution.scale().unwrap();
        assert_eq!(pollution.labels, ["0", "100+"]);
        assert_ne!(pollution.color(0.0), school.color(0.0));
    }
}
