pub(crate) mod cache;
mod freight;
mod ground;
pub(crate) mod land_tiles;
mod legend;
pub(crate) use ground::{invalidate_ground_epoch, prepare_ground, GroundPrep};
pub(crate) use legend::UTILITY_EXPLANATION;
mod traffic;
mod transit;
pub(crate) mod view;
mod water_bodies;

use std::cell::RefCell;
use std::hash::{DefaultHasher, Hash, Hasher};

#[cfg(test)]
use common::{ChunkID_256, FastMap};
#[cfg(test)]
use geom::AABB3;
use geom::{Intersect, LinearColor, Radians, Shape, AABB, OBB};
use goryak::{combo_box, tooltip};
use prototypes::{try_prototype, GoodsCompanyID, Power, ServiceID, ServiceKind, TICKS_PER_HOUR};
use serde::{Deserialize, Deserializer, Serialize};
use simulation::economy::balance::DEMAND_INTERVAL_TICKS;
use simulation::info_views::freight::ManifestPage;
use simulation::info_views::traffic::{RoadReadCursor, RoadUserCounts};
use simulation::info_views::{ReadStatus, WorkMeter};
use simulation::map::{
    Building, BuildingID, BuildingKind, Map, ProjectFilter, ProjectKind, SpatialPickCursor,
};
use simulation::map_dynamic::{
    active_business, city_field_tick, effective_load, BuildingInfos, CoverageGrid, Transit,
    UtilityFlow, UtilityNetworkReadout, UtilityNetworkState,
};
#[cfg(test)]
use simulation::map_dynamic::{service_reach_sources, ElectricityFlow, SiteUtilityReader};
use simulation::souls::events::fire_incident;
#[cfg(test)]
use simulation::souls::residence;
use simulation::souls::residence::Residences;
use simulation::souls::service_dispatch::{service_station, FireFleet};
use simulation::Simulation;
use slotmapd::Key;

use crate::gui::{InspectedBuilding, PlacementPreview, Tool};
use crate::rendering::immediate::ImmediateDraw;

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
    geometry: Option<(u64, u64)>,
    facilities: Option<FacilityPage>,
    tick: u64,
    data_version: u64,
}

#[derive(Default)]
#[cfg(test)]
struct TileIndex {
    chunks: FastMap<ChunkID_256, Vec<Tile>>,
    padding: f32,
}

#[cfg(test)]
struct Tile {
    footprint: OBB,
    bounds: AABB3,
    color: [f32; 4],
}

#[cfg(test)]
impl TileIndex {
    fn clear(&mut self) {
        self.chunks.clear();
        self.padding = 0.0;
    }

    fn push(&mut self, footprint: OBB, z: f32, color: [f32; 4]) {
        let bounds = footprint.bbox();
        self.padding = self.padding.max(bounds.w().max(bounds.h()) * 0.5);
        self.chunks
            .entry(ChunkID_256::new(footprint.center()))
            .or_default()
            .push(Tile {
                footprint,
                bounds: AABB3::new(bounds.ll.z(z), bounds.ur.z(z)),
                color,
            });
    }

    fn push_outline(&mut self, footprint: OBB, z: f32, color: [f32; 4]) {
        const WIDTH: f32 = 5.0;
        let corners = footprint.corners;
        for (start, end) in corners.into_iter().zip(corners.into_iter().cycle().skip(1)) {
            let edge = end - start;
            let strip = OBB::new(
                (start + end) * 0.5,
                edge.normalize(),
                edge.mag() + WIDTH,
                WIDTH,
            );
            self.push(strip, z, color);
        }
    }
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
    let mode = current_overlay(*uiworld.read::<OverlayMode>(), uiworld);
    if !matches!(mode, OverlayMode::Traffic | OverlayMode::Freight) && !mode.is_stub() {
        clear_info_view();
        READOUTS.with_borrow_mut(|reads| reads.road_cursor = RoadReadCursor::default());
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
    if matches!(mode, OverlayMode::Traffic | OverlayMode::Freight) {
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
    view::reset_world_cache();
    ground::reset_world_cache();
    water_bodies::reset();
}

#[cfg(test)]
pub(crate) fn world_cache_is_clear() -> bool {
    CACHE.with_borrow(|cache| cache.geometry.is_none() && cache.facilities.is_none())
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
            Self::Power => sim.get_tick() / prototypes::TICKS_PER_REALTIME_SECOND,
            Self::Transit => transit::invalidation_key(&sim.read::<Transit>()),
            Self::Coverage(kind) => sim.read::<CoverageGrid>().revision(kind),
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

#[cfg(test)]
fn power_version(map: &Map, power: &ElectricityFlow) -> u64 {
    let mut hash = DefaultHasher::new();
    UtilityFlow::topology_revision(map).hash(&mut hash);
    for network in map.electricity.networks() {
        let totals = power.network_stats(network.id);
        network.id.hash(&mut hash);
        totals.blackout.hash(&mut hash);
        totals.produced_power.cmp(&Power::ZERO).hash(&mut hash);
        (totals.consumed_power == Power::ZERO).hash(&mut hash);
    }
    hash.finish()
}

#[cfg(test)]
fn power_marker_version(sim: &Simulation, map: &Map, profiled_sites: &[BuildingID]) -> u64 {
    let network_version = power_version(map, &sim.read::<ElectricityFlow>());
    if profiled_sites.is_empty() {
        return network_version;
    }

    let mut hash = DefaultHasher::new();
    network_version.hash(&mut hash);
    let infos = sim.read::<BuildingInfos>();
    let homes = sim.read::<Residences>();
    for &id in profiled_sites {
        let building = map.get(id).expect("profiled power site");
        if profiled_consumer(sim, building, &infos, &homes, OverlayMode::Power) {
            id.hash(&mut hash);
        }
    }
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
        let geometry = (map.identity(), map.subscribers.geometry_revision());
        let tick = sim.get_tick();
        let data = mode.data_version(sim, &map);
        let rebuild = mode != cache.mode
            || cache.geometry != Some(geometry)
            || tick < cache.tick
            || data != cache.data_version;
        cache.mode = mode;
        cache.geometry = Some(geometry);
        cache.tick = tick;
        cache.data_version = data;
        if rebuild {
            draw.clear_persistent();
            cache.facilities = None;
        }
        match mode {
            OverlayMode::Transit if rebuild => transit::draw(
                &map,
                &sim.read::<Transit>(),
                &sim.read::<simulation::map_dynamic::transit::RailTransit>(),
                &mut draw,
            ),
            OverlayMode::Traffic => traffic::draw(sim, &map, uiworld, &mut draw, rebuild),
            OverlayMode::WaterBodies => water_bodies::draw(&camera(), &mut draw, rebuild, meter),
            OverlayMode::Coverage(_)
            | OverlayMode::Power
            | OverlayMode::Water
            | OverlayMode::Sewage => {
                if let Some(visible) = view::bounds(&camera(), &map) {
                    let bounds = quantize_bounds(visible);
                    if cache
                        .facilities
                        .as_ref()
                        .is_none_or(|page| page.bounds != bounds)
                    {
                        draw.clear_persistent();
                        cache.facilities = Some(FacilityPage::new(bounds));
                    }
                    cache
                        .facilities
                        .as_mut()
                        .unwrap()
                        .draw(sim, &map, mode, &mut draw, meter);
                }
                if let OverlayMode::Coverage(kind) = mode {
                    draw_selected_service_ring(uiworld, &map, kind, &mut draw);
                    if kind == ServiceKind::Fire {
                        draw_selected_fire_response(sim, uiworld, &map, &mut draw, meter);
                    }
                }
            }
            _ => {}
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

struct FacilityPage {
    bounds: AABB,
    cursor: Option<SpatialPickCursor>,
    seen: std::collections::BTreeSet<BuildingID>,
}

impl FacilityPage {
    fn new(bounds: AABB) -> Self {
        Self {
            bounds,
            cursor: SpatialPickCursor::new(bounds),
            seen: Default::default(),
        }
    }

    fn draw(
        &mut self,
        sim: &Simulation,
        map: &Map,
        mode: OverlayMode,
        draw: &mut ImmediateDraw,
        meter: &mut simulation::info_views::WorkMeter,
    ) {
        use simulation::info_views::WorkKind;
        use std::task::Poll;
        let Some(cursor) = &mut self.cursor else {
            return;
        };
        let coverage = sim.read::<CoverageGrid>();
        while meter.spend(WorkKind::Vertex, 20) {
            let id = match cursor.next(map.spatial_map(), ProjectFilter::BUILDING, meter) {
                Poll::Pending => return,
                Poll::Ready(None) => {
                    self.cursor = None;
                    self.seen.clear();
                    return;
                }
                Poll::Ready(Some(ProjectKind::Building(id))) if self.seen.insert(id) => id,
                Poll::Ready(Some(_)) => continue,
            };
            let building = &map.buildings()[id];
            if !self.bounds.intersects(&building.obb.bbox()) {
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
            } else if let Some((state, provider)) = utility_marker(sim, map, mode, building, meter)
            {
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
    meter: &mut simulation::info_views::WorkMeter,
) -> Option<(UtilityNetworkState, bool)> {
    let company = building.kind.as_goods_company().and_then(try_prototype);
    let service = company.and_then(|proto| try_prototype(ServiceID::from(proto.id)));
    let provider = match mode {
        OverlayMode::Power => company
            .and_then(|proto| proto.power_production)
            .is_some_and(|supply| supply > Power::ZERO),
        OverlayMode::Water => service.is_some_and(|p| p.service_kind == ServiceKind::WaterPump),
        OverlayMode::Sewage => service.is_some_and(|p| p.service_kind == ServiceKind::SewageOutlet),
        _ => return None,
    };
    let consumer = profiled_consumer(
        sim,
        building,
        &sim.read::<BuildingInfos>(),
        &sim.read::<Residences>(),
        mode,
    );
    if !provider && !consumer {
        return None;
    }
    let network = map
        .electricity
        .net_id(building.id)
        .filter(|_| !building.is_orphaned());
    let state = if mode == OverlayMode::Power {
        cache::utility_display(sim, mode, network)
    } else {
        network
            .and_then(|id| cache::utility_sample(sim, map, id, meter))
            .map_or_else(
                || cache::utility_display(sim, mode, network),
                |sample| mode.utility_state(&sample),
            )
    };
    Some((state, provider))
}

fn draw_selected_fire_response(
    sim: &Simulation,
    uiworld: &UiWorld,
    map: &Map,
    draw: &mut ImmediateDraw,
    meter: &mut simulation::info_views::WorkMeter,
) {
    use simulation::info_views::WorkKind;
    let selected = uiworld.read::<InspectedBuilding>().e;
    let Some(site) = selected.and_then(|id| map.get(id)) else {
        return;
    };
    let colors = simulation::colors();
    if let Some(incident) = fire_incident(sim, site.id) {
        let fleet = sim.read::<FireFleet>();
        let on_scene = fleet
            .response(site.id, incident.id)
            .is_some_and(|response| response.arrived);
        let color = if on_scene {
            colors.gui_success
        } else {
            colors.gui_danger
        };
        if meter.spend(WorkKind::Vertex, 64) {
            draw.stroke_circle(incident.position.up(0.4), 4.0, 1.0)
                .color(color);
        }
    } else if let Some(station) = service_station(sim, site.id) {
        let color = if station.blocker.is_some() {
            colors.gui_danger.into()
        } else if station.phase.is_some() {
            LinearColor::new(1.0, 0.70, 0.20, 1.0)
        } else {
            colors.gui_success.into()
        };
        if meter.spend(WorkKind::Vertex, 64) {
            draw.stroke_circle(site.door_pos.up(0.5), 2.5, 0.7)
                .color(color);
        }
    }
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

#[cfg(test)]
fn collect_tiles(sim: &Simulation, map: &Map, mode: OverlayMode, tiles: &mut TileIndex) {
    profiling::scope!("overlays::collect_tiles");
    tiles.clear();
    let Some(scale) = mode.scale() else {
        return;
    };

    if let OverlayMode::Coverage(kind) = mode {
        let coverage = sim.read::<CoverageGrid>();
        for source in service_reach_sources(sim, kind) {
            let building = &map.buildings()[source.building];
            let color = if source.effective_capacity > 0.0 {
                legend::COVERAGE_PROVIDER_COLOR
            } else {
                legend::INACTIVE_PROVIDER_COLOR
            };
            tiles.push_outline(
                building.obb.expand(2.0 * FOOTPRINT_PADDING),
                building.height + 0.35,
                color,
            );
        }
        for building in map
            .buildings()
            .values()
            .filter(|b| is_coverage_receiver(b.kind))
        {
            tiles.push(
                building.obb.expand(FOOTPRINT_PADDING),
                building.height + 0.35,
                scale.color(coverage.coverage(building.id, kind)),
            );
        }
    }

    if mode.is_utility() {
        collect_utility_markers(sim, map, mode, tiles);
    }
}

#[cfg(test)]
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

#[cfg(test)]
fn collect_utility_markers(sim: &Simulation, map: &Map, mode: OverlayMode, tiles: &mut TileIndex) {
    let mut utilities = SiteUtilityReader::for_display(sim);
    let mut states = FastMap::default();
    let infos = sim.read::<BuildingInfos>();
    let residences = sim.read::<Residences>();
    for building in map.buildings().values() {
        let company = building.kind.as_goods_company().and_then(try_prototype);
        let service = company.and_then(|proto| try_prototype(ServiceID::from(proto.id)));
        let provider = match mode {
            OverlayMode::Power => company
                .and_then(|proto| proto.power_production)
                .is_some_and(|supply| supply > Power::ZERO),
            OverlayMode::Water => service.is_some_and(|p| p.service_kind == ServiceKind::WaterPump),
            OverlayMode::Sewage => {
                service.is_some_and(|p| p.service_kind == ServiceKind::SewageOutlet)
            }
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
            continue;
        }
        let network = map
            .electricity
            .net_id(building.id)
            .filter(|_| !building.is_orphaned());
        let state = *states
            .entry(network)
            .or_insert_with(|| mode.utility_state(&utilities.network_readout(network)));
        let color = legend::utility_color(state);
        let footprint = marker_footprint(building);
        tiles.push(footprint, building.height + 0.35, color);
        if provider {
            tiles.push_outline(
                footprint.expand(FOOTPRINT_PADDING),
                building.height + 0.35,
                legend::COVERAGE_PROVIDER_COLOR,
            );
        }
    }
}

fn marker_footprint(building: &Building) -> OBB {
    match building.kind {
        BuildingKind::GoodsCompany(company)
            if company.is_growable()
                || try_prototype(company)
                    .is_none_or(|proto| proto.asset.is_mesh() || proto.zone.is_some()) =>
        {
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
            transit::legend(empty);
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
            if mode == OverlayMode::Coverage(ServiceKind::Fire) {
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
mod tests {
    use super::*;
    use geom::{vec2, Vec2};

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

        let mut tiles = TileIndex::default();
        let mode = OverlayMode::Coverage(ServiceKind::School);
        let scale = mode.scale().unwrap();
        collect_tiles(&test.sim, &test.sim.map(), mode, &mut tiles);
        let color_at = |index: usize| {
            tiles
                .chunks
                .values()
                .flatten()
                .find(|tile| tile.footprint.center() == buildings[index].1)
                .map(|tile| tile.color)
        };
        assert_eq!(color_at(0), Some(scale.color(95.0)));
        assert_eq!(color_at(1), Some(scale.color(0.0)));
        let outlines: Vec<_> = tiles
            .chunks
            .values()
            .flatten()
            .filter(|tile| tile.color == legend::INACTIVE_PROVIDER_COLOR)
            .collect();
        assert_eq!(outlines.len(), 4);
        assert!(outlines
            .iter()
            .all(|tile| tile.footprint.center().distance(buildings[2].1) < 25.0));
        assert_eq!(color_at(3), None);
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
        for (prototype, center) in sites {
            map.build_special_building(
                &OBB::new(center, Vec2::X, 100.0, 100.0),
                BuildingKind::GoodsCompany(GoodsCompanyID::new(prototype)),
                BuildingGen::CenteredDoor {
                    vertical_factor: 1.0,
                },
                None,
                Some(grid.roads[0]),
            )
            .unwrap();
        }
        drop(map);

        let mut tiles = TileIndex::default();
        collect_tiles(&test.sim, &test.sim.map(), OverlayMode::Power, &mut tiles);
        for (prototype, center) in sites {
            let tile = tiles
                .chunks
                .values()
                .flatten()
                .find(|tile| tile.footprint.center() == center)
                .unwrap();
            assert!(tile.footprint.bbox().w() > 100.0, "{prototype}");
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
        let profiled_sites = profiled_sites(&sim.map()).collect::<Vec<_>>();
        assert_eq!(profiled_sites, [store]);
        let sample = |sim: &mut Simulation| {
            let (world, resources) = sim.unrestricted_world_res().unwrap();
            electricity_flow_system(world, resources);
            let map = sim.map();
            let stats = sim.read::<ElectricityFlow>().network_stats(net);
            let mut tiles = TileIndex::default();
            collect_tiles(sim, &map, mode, &mut tiles);
            let center = map.get(store).unwrap().obb.center();
            let marked = tiles
                .chunks
                .values()
                .flatten()
                .any(|tile| tile.footprint.center() == center);
            (
                power_marker_version(sim, &map, &profiled_sites),
                marked,
                stats,
            )
        };
        let (unfilled, marked, before) = sample(&mut sim);
        assert!(!marked);
        sim.world_mut_unchecked().companies[company]
            .workers
            .0
            .push(HumanID::default());
        let (filled, marked, after) = sample(&mut sim);
        assert!(marked);
        assert!(before.consumed_power > Power::ZERO && after.consumed_power > Power::ZERO);
        assert_eq!(
            (before.blackout, before.produced_power),
            (after.blackout, after.produced_power)
        );
        assert_ne!(unfilled, filled);
        sim.world_mut_unchecked().companies[company]
            .workers
            .0
            .clear();
        let (vacated, marked, _) = sample(&mut sim);
        assert!(!marked);
        assert_eq!(vacated, unfilled);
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
