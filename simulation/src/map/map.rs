use super::change_detection::{DarkRoads, WindowOccupancy};
use super::height_override::{ConstructionCut, CutHeights};
use super::terrain::TERRAIN_CHUNK_RESOLUTION;
use crate::map::blocks::{Block, RoadEdge};
use crate::map::electricity_cache::ElectricityCache;
use crate::map::infill::voids::{Cell, ExistingTree, Raster, RASTER_MAX_CELLS};
use crate::map::junction_deck::junction_deck;
use crate::map::pathfinding::WalkingRoutes;
use crate::map::reachability::DrivingReachability;
use crate::map::{
    Building, BuildingID, BuildingKind, ConnectionError, ConnectionOutcome, CrossingEndpoint,
    CrossingWork, Environment, GrowableBusinessState, GrowableLotError, GrowableSiteState,
    Intersection, IntersectionID, JunctionRules, Lane, LaneID, LaneKind, LanePattern,
    LaneScoringPilot, Lot, LotID, LotKind, LotLayout, MapSubscriber, MapSubscribers,
    NetworkObjectID, ParkingSpotID, ParkingSpots, PreparedBuilding, PreparedEffects,
    PreparedGrowableAppearance, PreparedTopologyEdit, ProjectFilter, ProjectKind, Road, RoadID,
    RoadSegmentKind, SpatialMap, SpatialMapObject, TerraformKind, TerrainChunkID, TurnID, TurnKind,
    UpdateType, WaterEditError, Zone, ZoneCell, MAX_DECK_TILE_TESTS, ROAD_Z_OFFSET,
};
use crate::map_dynamic::{home_search_cell, HomeChanges};
use crate::services::garbage::AccessDependency;
use geom::OBB;
use geom::{Circle, Intersect, Polygon, PolyLine3, Shape, Vec2, Vec3, AABB};
use ordered_float::OrderedFloat;
use prototypes::{BuildingGen, GrowableCompanyID, Tick};
use serde::{Deserialize, Serialize};
use slotmapd::{new_key_type, HopSlotMap, Key, SlotMap};
use std::collections::{BTreeMap, BTreeSet};
use std::ops::{Deref, DerefMut};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock, Weak};

#[path = "construction_history.rs"]
mod construction_history;
pub(crate) use construction_history::{same_record, MapPatch, RecordPatch};
use construction_history::{ConstructionStore, MapJournal};
#[path = "water_edit.rs"]
mod water_edit;
pub use water_edit::WaterEditPreview;

pub type Roads = HopSlotMap<RoadID, Road>;
pub type Lanes = HopSlotMap<LaneID, Lane>;
pub type Intersections = HopSlotMap<IntersectionID, Intersection>;
pub type Buildings = HopSlotMap<BuildingID, Building>;
pub type Lots = HopSlotMap<LotID, Lot>;

fn walking_turn_ids(intersection: &Intersection) -> impl Iterator<Item = TurnID> + '_ {
    intersection
        .turns()
        .filter(|turn| matches!(turn.kind, TurnKind::Crosswalk | TurnKind::WalkingCorner))
        .map(|turn| turn.id)
}

pub(crate) const MAX_CONFIGURED_JUNCTIONS: usize = 1024;

#[derive(Default, Serialize, Deserialize)]
pub(crate) struct SavedJunctionPolicies {
    pub(crate) revision: u64,
    pub(crate) driving_revision: u64,
    #[serde(
        deserialize_with = "crate::world_command::bounded_command_vec::<_, _, MAX_CONFIGURED_JUNCTIONS>"
    )]
    pub(crate) rules: Vec<(IntersectionID, JunctionRules)>,
}

#[derive(Copy, Clone, Debug, Serialize, Deserialize)]
pub struct MapProject {
    pub pos: Vec3,
    pub kind: ProjectKind,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct LotOrigin {
    pub parent_road: RoadID,
    pub shape: OBB,
    growable: bool,
}

new_key_type! {
    pub struct ParkingLotID;
}

const MAX_SURFACE_FRONTAGE: usize = 32;

#[derive(Clone, Default, Serialize, Deserialize)]
pub(crate) struct SurfaceLots {
    ids: SlotMap<ParkingLotID, BuildingID>,
    #[serde(deserialize_with = "super::building_parking::bounded_parking_map::<_, _, _, 65536>")]
    origins: BTreeMap<BuildingID, SurfaceFrontageOrigins>,
    #[serde(deserialize_with = "super::building_parking::bounded_parking_map::<_, _, _, 65536>")]
    stalls: BTreeMap<BuildingID, SurfaceStalls>,
    #[serde(skip)]
    by_building: BTreeMap<BuildingID, ParkingLotID>,
    #[serde(skip)]
    geometry: BTreeMap<BuildingID, super::building_parking::SurfaceGeometry>,
    #[serde(skip)]
    footprints: BTreeMap<BuildingID, super::building_parking::LotFootprint>,
}

impl SurfaceLots {
    fn insert(&mut self, building: BuildingID) {
        let lot = self.ids.insert(building);
        self.by_building.insert(building, lot);
    }

    fn remove(&mut self, building: BuildingID) -> Option<SurfaceFrontageOrigins> {
        let lot = self.by_building.remove(&building)?;
        self.ids.remove(lot);
        self.geometry.remove(&building);
        self.footprints.remove(&building);
        self.origins.remove(&building)
    }
}

#[derive(Clone, Serialize, Deserialize)]
struct SurfaceFrontageOrigins(
    #[serde(
        deserialize_with = "crate::world_command::bounded_command_vec::<_, _, MAX_SURFACE_FRONTAGE>"
    )]
    Vec<LotOrigin>,
);

#[derive(Clone, Serialize, Deserialize)]
struct SurfaceStalls(
    #[serde(deserialize_with = "crate::world_command::bounded_command_vec::<_, _, 192>")]
    Vec<ParkingSpotID>,
);

#[derive(Clone, Copy)]
pub(crate) struct ConnectionEndpoint {
    pub pos: Vec3,
    pub(crate) kind: ProjectKind,
    pub(super) split_point: Option<(Vec3, usize)>,
}

impl ConnectionEndpoint {
    pub(crate) fn project_kind(self) -> ProjectKind {
        self.kind
    }
}

pub(crate) struct RoadSplit {
    pub original: RoadID,
    pub junction: IntersectionID,
    pub(crate) roads: [RoadID; 2],
}

pub(crate) struct ConnectedRoad {
    pub src: IntersectionID,
    pub dst: IntersectionID,
    pub road: RoadID,
    pub splits: [Option<RoadSplit>; 2],
}

pub(crate) struct PreparedBuildingRemoval(pub(super) BuildingID);

pub(crate) struct PreparedSpecialBuilding {
    building: super::PreparedBuilding,
    shape: OBB,
    kind: BuildingKind,
    cleared_lots: Option<Vec<ProjectKind>>,
    surface: Option<super::building_parking::SurfaceGeometry>,
}

impl PreparedSpecialBuilding {
    pub(crate) fn surface_pad(&self) -> Option<super::building_parking::LotFootprint> {
        self.surface.as_ref().map(|surface| surface.pad)
    }

    pub(crate) fn vacant_lots(&self) -> impl Iterator<Item = LotID> + '_ {
        self.cleared_lots
            .iter()
            .flatten()
            .filter_map(|project| match project {
                ProjectKind::Lot(id) => Some(*id),
                _ => None,
            })
    }
}

/// Map-side placement validated against a specific live lot and frontage.
pub(crate) struct PreparedGrowable {
    lot: LotID,
    frontage: RoadID,
    shape: OBB,
    generator: BuildingGen,
    attachment: Vec3,
    map_identity: u64,
    grade_revision: (u64, u64, u64),
    building: PreparedBuilding,
}

impl PreparedSpecialBuilding {
    pub(crate) fn fire_frontage(&self) -> (Option<RoadID>, Vec3, OBB) {
        (
            self.building.connected_road(),
            self.building.door(),
            self.shape,
        )
    }
}

// Geometry is shared with the native renderer. A write detaches only the
// affected store, so a published source can outlive the simulation boundary.
// Every mutable access advances the revision, whether or not it changes anything,
// so an unchanged revision proves the store is unchanged.
#[derive(Clone, Default)]
pub(crate) struct SharedGeometry<T>(Arc<T>, u64);

impl<T> SharedGeometry<T> {
    pub(crate) fn revision(&self) -> u64 {
        self.1
    }
}

impl<T> From<T> for SharedGeometry<T> {
    fn from(value: T) -> Self {
        Self(Arc::new(value), 0)
    }
}

impl<T: Serialize> Serialize for SharedGeometry<T> {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        self.0.as_ref().serialize(serializer)
    }
}

impl<T> Deref for SharedGeometry<T> {
    type Target = T;

    fn deref(&self) -> &T {
        &self.0
    }
}

impl<T: Clone> DerefMut for SharedGeometry<T> {
    fn deref_mut(&mut self) -> &mut T {
        self.1 += 1;
        Arc::make_mut(&mut self.0)
    }
}

/// Coalesced changes since a walking cache last read this map. A new map or
/// cache registers its own inbox, so previews and saves carry no edit history.
#[derive(Default)]
pub(crate) struct WalkingEdits {
    pub(crate) roads: BTreeSet<RoadID>,
    pub(crate) lanes: BTreeSet<LaneID>,
    pub(crate) reset: bool,
}

pub(crate) type ServiceFrontage = (RoadID, BuildingID, u8);

#[derive(Clone, Default)]
pub(super) struct ServiceFrontageIndex {
    rows: BTreeMap<i32, BTreeMap<i32, BTreeSet<ServiceFrontage>>>,
    shapes: BTreeMap<ServiceFrontage, [OBB; 2]>,
}

fn frontage_cell(point: Vec2) -> (i32, i32) {
    (
        (point.x / 64.0).floor() as i32,
        (point.y / 64.0).floor() as i32,
    )
}

fn frontage_bounds(shapes: &[OBB; 2]) -> AABB {
    shapes[0].bbox().union(shapes[1].bbox())
}

impl ServiceFrontageIndex {
    fn insert(&mut self, key: ServiceFrontage, shapes: [OBB; 2]) {
        debug_assert!(!self.shapes.contains_key(&key));
        let bounds = frontage_bounds(&shapes);
        let (left, bottom) = frontage_cell(bounds.ll);
        let (right, top) = frontage_cell(bounds.ur);
        for y in bottom..=top {
            let row = self.rows.entry(y).or_default();
            for x in left..=right {
                row.entry(x).or_default().insert(key);
            }
        }
        self.shapes.insert(key, shapes);
    }

    fn remove(&mut self, key: ServiceFrontage) {
        let Some(shapes) = self.shapes.remove(&key) else {
            return;
        };
        let bounds = frontage_bounds(&shapes);
        let (left, bottom) = frontage_cell(bounds.ll);
        let (right, top) = frontage_cell(bounds.ur);
        for y in bottom..=top {
            let row = self.rows.get_mut(&y).expect("indexed frontage row");
            for x in left..=right {
                let cell = row.get_mut(&x).expect("indexed frontage cell");
                cell.remove(&key);
                if cell.is_empty() {
                    row.remove(&x);
                }
            }
            if row.is_empty() {
                self.rows.remove(&y);
            }
        }
    }

    fn visit(
        &self,
        bounds: AABB,
        remaining: &mut usize,
        mut callback: impl FnMut(ServiceFrontage, &[OBB; 2]) -> bool,
    ) -> Result<bool, ()> {
        let (left, bottom) = frontage_cell(bounds.ll);
        let (right, top) = frontage_cell(bounds.ur);
        for (&y, row) in self.rows.range(bottom..=top) {
            for (&x, cell) in row.range(left..=right) {
                *remaining = remaining.checked_sub(1).ok_or(())?;
                for &key in cell {
                    *remaining = remaining.checked_sub(1).ok_or(())?;
                    let shapes = &self.shapes[&key];
                    let (shape_left, shape_bottom) = frontage_cell(frontage_bounds(shapes).ll);
                    if (x, y) == (left.max(shape_left), bottom.max(shape_bottom))
                        && callback(key, shapes)
                    {
                        return Ok(true);
                    }
                }
            }
        }
        Ok(false)
    }
}

pub struct Map {
    pub(crate) service_frontages: BTreeMap<RoadID, Vec<(BuildingID, OBB)>>,
    pub(crate) active_service_frontages: BTreeSet<ServiceFrontage>,
    pub(super) service_frontage_index: Arc<ServiceFrontageIndex>,
    pub(super) changed_service_roads: BTreeSet<RoadID>,
    pub(crate) changed_garbage_access: BTreeSet<AccessDependency>,
    pub(crate) garbage_access_tracking: bool,
    pub(super) land_ownership: super::LandOwnership,
    pub(super) land_frontage: super::land_frontage::LandFrontage,
    pub(crate) roads: ConstructionStore<RoadID, Road>,
    pub(crate) lanes: ConstructionStore<LaneID, Lane>,
    pub(crate) intersections: ConstructionStore<IntersectionID, Intersection>,
    pub(crate) buildings: ConstructionStore<BuildingID, Building>,
    pub(crate) lots: ConstructionStore<LotID, Lot>,
    pub(crate) fire_cohorts: BTreeSet<(u8, BuildingID)>,
    pub(crate) service_site_observer: crate::services::demand::SiteObserver,
    pub(super) ruins: BTreeSet<BuildingID>,
    pub(super) ruin_land_value: BTreeMap<(i32, i32), u32>,
    pub(super) lots_by_road: BTreeMap<RoadID, BTreeSet<LotID>>,
    pub(crate) spatial_map: SharedGeometry<SpatialMap>,
    pub(crate) external_train_stations: Vec<BuildingID>,
    pub(crate) lot_origins: BTreeMap<BuildingID, LotOrigin>,
    pub(crate) surface_lot_count: usize,
    pub(crate) surface_lots: SurfaceLots,
    // Derived identity for caches whose lifetime can exceed this map's.
    pub(super) identity: u64,
    pub(crate) walking_topology_generation: u64,
    pub(super) walking_edit_revision: u64,
    pub(super) walking_watchers: Mutex<Vec<Weak<Mutex<WalkingEdits>>>>,
    // Enabled by the residential vacancy index when it starts scanning. Splits
    // and merges keep their buildings connected, so only removals queue changes.
    pub(crate) disconnected_homes: Option<HomeChanges>,
    pub(crate) driving_policy_generation: u64,
    pub(super) junction_policy_revision: u64,
    pub(super) roundabouts: BTreeSet<IntersectionID>,
    // Old paths changed during map decoding, consumed at the full snapshot boundary.
    pub(crate) migrated_roundabout_paths: BTreeMap<super::TraverseKind, Vec<Vec3>>,
    pub(super) junction_rules: BTreeMap<IntersectionID, JunctionRules>,
    pub(super) lane_scoring: Option<LaneScoringPilot>,
    // Derived from lanes and turns. Map deserialization starts with an empty cache.
    pub(super) driving_reachability: OnceLock<DrivingReachability>,
    pub(super) tram_road_count: usize,
    pub(super) tram_lanes: BTreeSet<LaneID>,
    pub(super) tram_routes: OnceLock<super::tram_routes::TramRoutes>,
    pub(super) walking_routes: OnceLock<WalkingRoutes>,
    // Imported networks reserve usable lane length when rebuilding junction geometry.
    pub(super) import_lane_reserve: bool,
    // Saved as its own `lot_layout` entry so the map's encoding is unchanged.
    pub(crate) lot_layout: LotLayout,
    // Roads the importer generated no lots for, e.g. bridges and synthetic links.
    // Saved as its own `road_frontage` entry so the map's encoding is unchanged.
    pub(crate) no_frontage: BTreeSet<RoadID>,

    pub electricity: ElectricityCache,
    // Road removals since the job matcher last refreshed its donor index.
    pub(super) orphaned_buildings: BTreeSet<BuildingID>,
    pub(super) environment: SharedGeometry<Environment>,
    pub parking: ParkingSpots,
    pub subscribers: MapSubscribers,
    pub(super) construction_subscriber: Option<MapSubscriber>,
    pub(super) construction_journal: Option<MapJournal>,
    pub(crate) pending_construction_cuts: BTreeSet<TerrainChunkID>,
    pub(super) construction_cut_revision: u64,
    pub(super) water_services: super::WaterServiceCache,
}

/// Immutable road records for a yielded traffic lookup.
pub(crate) struct TrafficNetwork {
    roads: ConstructionStore<RoadID, Road>,
    lanes: ConstructionStore<LaneID, Lane>,
}

impl TrafficNetwork {
    pub(crate) fn stores(&self) -> (&Roads, &Lanes) {
        (&self.roads, &self.lanes)
    }
}

/// The resumable position of one utility sample proof.
#[derive(Clone, Debug, Default)]
pub struct UtilityProof {
    key: Option<(u64, u64)>,
    after: Option<NetworkObjectID>,
    checked: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UtilityProofStatus {
    /// The grant ran out before the members were compared. Never cache this.
    Pending,
    Match,
    Mismatch,
}

/// A detached, read-only source for presentation geometry.
pub struct RenderMap {
    map: Map,
    parking_pavement: BTreeMap<BuildingID, Vec<[Vec3; 2]>>,
    /// Night window-light occupancy multiplier per building (0 = dark,
    /// 1 = fully occupied). Empty means "unknown" and renders dark.
    pub(super) occupancy: WindowOccupancy,
    /// Roads and junctions without power. Empty means all street lamps are lit.
    pub(super) dark_roads: DarkRoads,
    /// Render-only committed yard plates (PI-LOTFILL-R2), ordered by centre.
    yard: Arc<[super::lotfill::YardPlate]>,
    yard_by_cell: BTreeMap<common::ChunkID_128, Vec<usize>>,
    zones: Arc<super::ZoneGrid>,
}

/// Presentation inputs for one block face's infill raster (INFILL-1): the occupancy raster
/// with every obstruction marked, the curb runs as consecutive point pairs, and the existing
/// trees inside the face's AABB. Pure void composition (INFILL-2) consumes this plus a zone
/// sampler; nothing here reads zones or writes simulation state.
#[derive(Clone, Debug, PartialEq)]
pub struct BlockRaster {
    pub raster: Raster,
    pub curb_runs: Vec<(Vec2, Vec2)>,
    pub trees: Vec<ExistingTree>,
}

impl RenderMap {
    /// The graph edge of every ground-level road, as the block index sees it (INFILL-2):
    /// water decks, flyovers over dry land and degenerate roads are absent. The full diff unit
    /// for the renderer's invalidation source — endpoints and water-dependent eligibility
    /// included, since [`RoadEdge::from_road`] folds them in.
    pub fn road_edges(&self) -> BTreeMap<RoadID, RoadEdge> {
        self.map
            .roads()
            .iter()
            .filter_map(|(id, road)| RoadEdge::from_road(&self.map, road).map(|edge| (id, edge)))
            .collect()
    }

    /// The junction deck polygon of one intersection (INFILL-2): the footprint a road's stroke
    /// and deck mark onto faces, whatever the face graph says.
    pub fn junction_deck(&self, inter: IntersectionID) -> Polygon {
        junction_deck(&self.map, inter)
    }

    /// Compare the local reservations read by `render_block_raster` across a promotion.
    /// Plate indices can shift anywhere in the city. Match actual oriented footprints,
    /// retaining both extents of a move and ignoring colour-only changes.
    pub fn infill_reservation_changes(
        &self,
        before: &Self,
        chunk: super::SubscriberChunkID,
        dirty: &mut Vec<AABB>,
    ) {
        let bounds = chunk.bbox();
        if !Arc::ptr_eq(&before.zones, &self.zones) {
            let pitch = super::ZONE_CELL_SIZE;
            let lo = bounds.ll / pitch;
            let hi = bounds.ur / pitch;
            for (a, b) in [(before, self), (self, before)] {
                for x in lo.x as i32..hi.x as i32 {
                    let column = (x, lo.y as i32)..(x, hi.y as i32);
                    for (&cell, _) in a.zones.cells().range(column) {
                        if !b.zones.cells().contains_key(&cell) {
                            dirty.push(AABB::centered(
                                super::zonegrid::cell_center(cell),
                                Vec2::splat(pitch),
                            ));
                        }
                    }
                }
            }
        }

        let lots = before.map.lots_revision() != self.map.lots_revision();
        let buildings = before.map.buildings_revision() != self.map.buildings_revision();
        let aprons = !Arc::ptr_eq(
            &before.map.service_frontage_index,
            &self.map.service_frontage_index,
        );
        let reservations = |map: &Self| {
            let mut shapes = BTreeMap::new();
            let mut reserve = |shape: &OBB| {
                let key = shape.corners.map(|p| [p.x.to_bits(), p.y.to_bits()]);
                shapes.insert(key, shape.bbox());
            };
            for cell in chunk.convert() {
                if let Some(ids) = map.yard_by_cell.get(&cell) {
                    for &id in ids {
                        reserve(&map.yard[id].shape);
                    }
                }
            }
            if lots || buildings {
                for object in map
                    .spatial_map()
                    .construction_candidates(bounds, ProjectFilter::LOT | ProjectFilter::BUILDING)
                {
                    match object {
                        ProjectKind::Lot(id) if lots => reserve(&map.lots()[id].shape),
                        ProjectKind::Building(id) if buildings => reserve(&map.buildings()[id].obb),
                        _ => (),
                    }
                }
            }
            if aprons {
                let mut budget = usize::MAX;
                let _ = map
                    .map
                    .service_frontage_index
                    .visit(bounds, &mut budget, |_, pair| {
                        for apron in pair {
                            reserve(apron);
                        }
                        false
                    });
            }
            shapes
        };
        let [old, new] = [before, self].map(reservations);
        for (a, b) in [(&old, &new), (&new, &old)] {
            dirty.extend(
                a.iter()
                    .filter_map(|(key, &area)| (!b.contains_key(key)).then_some(area)),
            );
        }
    }

    /// The infill raster of one block face: exterior, holes, lots, buildings, service aprons,
    /// non-own road boldlines, junction decks and wet cells inside the curb, all marked on a
    /// world-axis 1 m raster covering the face's AABB.
    ///
    /// Returns `None` when the face's rounded raster extent exceeds [`RASTER_MAX_CELLS`] cells:
    /// the dimensions are checked before any allocation and the skip is logged (INFILL-1, H6).
    pub fn render_block_raster(&self, block: &Block) -> Option<BlockRaster> {
        let Some(mut raster) = Raster::covering_bounded(
            Vec2::X,
            block.aabb.ll,
            block.aabb.ur,
            Cell::Free,
            RASTER_MAX_CELLS,
        ) else {
            log::debug!(
                "infill: block face {:?} exceeds the raster cell cap, skipped",
                block.aabb
            );
            return None;
        };
        // Exterior: outside the curb or inside a hole (the parcel rule).
        raster.mark_outside(&block.curb);
        for hole in &block.holes {
            raster.mark_inside(hole);
        }
        // Lots and buildings: exact cell-OBB intersection, never centre-only (H2). Query the
        // rounded raster extent (floor(ll)..ceil(ur)) rather than the exact block bounds: the
        // raster covers that span, so an obstacle whose bbox lies just beyond a fractional curb
        // bound but reaches into a covered edge cell is still found. Buildings go through
        // `construction_candidates`, which chains the primary-shape (zone polygon) and occupancy
        // (OBB) grids — a zoned building's spatial shape is its zone, so a plain query misses it
        // when the zone is outside the block while the physical OBB is inside.
        let bounds = AABB::new_ll_ur(block.aabb.ll.floor(), block.aabb.ur.ceil());
        let mut lot_ids: BTreeSet<LotID> = BTreeSet::new();
        let mut building_ids: BTreeSet<BuildingID> = BTreeSet::new();
        for kind in self
            .map
            .spatial_map
            .construction_candidates(bounds, ProjectFilter::LOT | ProjectFilter::BUILDING)
        {
            match kind {
                ProjectKind::Lot(id) => {
                    lot_ids.insert(id);
                }
                ProjectKind::Building(id) => {
                    building_ids.insert(id);
                }
                _ => {}
            }
        }
        for id in lot_ids {
            if let Some(lot) = self.map.lots.get(id) {
                raster.mark_obb(&lot.shape);
            }
        }
        for id in building_ids {
            if let Some(building) = self.map.buildings.get(id) {
                raster.mark_obb(&building.obb);
            }
        }
        // A developed lot can have a smaller building, or no remaining lot record. Reserve
        // the actual ordered plate footprints, including rotated corners, across cell borders.
        let lo = common::ChunkID_128::new(bounds.ll);
        let hi = common::ChunkID_128::new(bounds.ur);
        let mut plates = BTreeSet::new();
        for x in lo.0..=hi.0 {
            for y in lo.1..=hi.1 {
                if let Some(ids) = self.yard_by_cell.get(&common::ChunkID_128::new_i16(x, y)) {
                    plates.extend(ids.iter().copied());
                }
            }
        }
        for i in plates {
            raster.mark_obb(&self.yard[i].shape);
        }
        // Painted runs belong to yards before a lot exists. The 8 m grid aligns with
        // world raster cells. Scan only grid columns in this face, once per revision.
        let pitch = super::ZONE_CELL_SIZE;
        let lo = (bounds.ll / pitch).floor();
        let hi = (bounds.ur / pitch).ceil();
        for x in lo.x as i32..hi.x as i32 {
            for (&coord, _) in self.zones.cells().range((x, lo.y as i32)..(x, hi.y as i32)) {
                let center = super::zonegrid::cell_center(coord);
                raster.mark_obb(&OBB::new(center, Vec2::X, pitch, pitch));
            }
        }
        // Service aprons: indexed separately, so an apron whose building lies outside the
        // query above is still found (H1/H6). Queried over the same rounded raster extent.
        let mut budget = usize::MAX;
        let _ = self
            .map
            .service_frontage_index
            .visit(bounds, &mut budget, |_, aprons| {
                for apron in aprons {
                    raster.mark_obb(apron);
                }
                false
            });
        // Roads: every non-own road whose boldline touches the face, as an exact stroke (a
        // cell counts when its square comes within the radius of the centreline).
        let own: BTreeSet<RoadID> = block.edges.iter().map(|edge| edge.road).collect();
        let mut near: BTreeSet<RoadID> = BTreeSet::new();
        for kind in self.map.spatial_map.query(bounds, ProjectFilter::ROAD) {
            if let ProjectKind::Road(id) = kind {
                near.insert(id);
            }
        }
        for id in near.difference(&own) {
            if let Some(road) = self.map.roads.get(*id) {
                let bold = road.boldline();
                raster.mark_stroke(bold.line.as_slice(), bold.radius);
            }
        }
        // Junction decks: the project index keys intersections by their bounding circle, which
        // can hide a deck that reaches the face, so the query is expanded by more than the
        // largest deck reach (interface cap 50 m plus spline and sidewalk margins).
        const DECK_QUERY_MARGIN_M: f32 = 110.0;
        let mut junctions: BTreeSet<IntersectionID> = BTreeSet::new();
        for kind in self
            .map
            .spatial_map
            .query(bounds.expand(DECK_QUERY_MARGIN_M), ProjectFilter::INTER)
        {
            if let ProjectKind::Intersection(id) = kind {
                junctions.insert(id);
            }
        }
        for id in junctions {
            let deck = junction_deck(&self.map, id);
            raster.mark_inside(&deck);
            // Centre classification alone misses narrow corners of a deck.
            for edge in deck.segments() {
                raster.mark_stroke(&[edge.src, edge.dst], 0.);
            }
        }
        // Wet cells inside the curb.
        let environment = &self.map.environment;
        for j in 0..raster.h as i32 {
            for i in 0..raster.w as i32 {
                if raster.get(i, j).is_void() {
                    let p = raster.center(i, j);
                    if block.curb.contains(p) && environment.is_water(p) {
                        raster.set(i, j, Cell::Occupied);
                    }
                }
            }
        }
        // Curb runs and existing trees.
        let curb_runs: Vec<(Vec2, Vec2)> = block
            .curb
            .0
            .iter()
            .enumerate()
            .map(|(i, &p)| (p, block.curb.0[(i + 1) % block.curb.0.len()]))
            .collect();
        let mut trees: Vec<ExistingTree> = environment
            .trees
            .query_aabb(block.aabb.ll, block.aabb.ur)
            .filter_map(|(handle, _)| {
                environment.trees.get(handle).map(|(_, tree)| ExistingTree {
                    pos: tree.pos,
                    size: tree.size,
                })
            })
            .collect();
        // The tree grid's scan order must not leak into void composition.
        trees.sort_by(|a, b| {
            a.pos
                .x
                .total_cmp(&b.pos.x)
                .then(a.pos.y.total_cmp(&b.pos.y))
                // Equal positions must still order deterministically by size.
                .then(a.size.total_cmp(&b.size))
        });
        Some(BlockRaster {
            raster,
            curb_runs,
            trees,
        })
    }
    pub fn matches_pick_source(&self, map: &Map) -> bool {
        self.map.identity() == map.identity()
            && self.map.directed_route_revision() == map.directed_route_revision()
            && self.map.environment.base_revision == map.environment.base_revision
            && self.map.environment().water_revision() == map.environment().water_revision()
    }

    pub fn road_pick_padding(&self) -> f32 {
        self.map.spatial_map.road_pick_padding()
    }

    pub fn with_parking_pavement(mut self, pavement: BTreeMap<BuildingID, Vec<[Vec3; 2]>>) -> Self {
        self.parking_pavement = pavement;
        self
    }

    /// Attaches the committed yard plates computed from the live zone grid.
    pub fn with_yard(mut self, yard: Vec<super::lotfill::YardPlate>) -> Self {
        self.yard_by_cell.clear();
        for (i, plate) in yard.iter().enumerate() {
            let bb = plate.shape.bbox();
            let lo = common::ChunkID_128::new(bb.ll);
            let hi = common::ChunkID_128::new(bb.ur);
            for x in lo.0..=hi.0 {
                for y in lo.1..=hi.1 {
                    self.yard_by_cell
                        .entry(common::ChunkID_128::new_i16(x, y))
                        .or_default()
                        .push(i);
                }
            }
        }
        self.yard = yard.into();
        self
    }

    pub fn with_zones(mut self, zones: Arc<super::ZoneGrid>) -> Self {
        self.zones = zones;
        self
    }

    pub fn zone_generation(&self) -> u64 {
        self.zones.generation()
    }

    pub fn yard_snapshot(&self) -> Arc<[super::lotfill::YardPlate]> {
        self.yard.clone()
    }

    pub fn yard(&self) -> &[super::lotfill::YardPlate] {
        &self.yard
    }

    pub fn parking_pavement(&self, building: BuildingID) -> &[[Vec3; 2]] {
        self.parking_pavement
            .get(&building)
            .map_or(&[], Vec::as_slice)
    }

    pub fn with_occupancy(mut self, occupancy: BTreeMap<BuildingID, f32>) -> Self {
        self.occupancy = WindowOccupancy::from_levels(&self.map, occupancy);
        self
    }

    /// Night window-light occupancy multiplier for `building`; 0.0 when unknown.
    pub fn occupancy(&self, building: BuildingID) -> f32 {
        self.occupancy.get(&self.map, building)
    }

    /// Whether the street lamps of a road or junction are off in a blackout.
    pub fn is_dark(&self, object: impl Into<NetworkObjectID>) -> bool {
        self.dark_roads.contains(&self.map, object.into())
    }

    pub fn is_ruined(&self, id: BuildingID) -> bool {
        self.map.is_ruined(id)
    }

    /// The source map's identity: a new world gets a new one, so render caches
    /// can tell a world switch from a mere snapshot refresh.
    pub fn identity(&self) -> u64 {
        self.map.identity()
    }

    pub fn environment(&self) -> &Environment {
        self.map.environment()
    }

    pub fn spatial_map(&self) -> &SpatialMap {
        self.map.spatial_map()
    }

    pub fn roads(&self) -> &Roads {
        self.map.roads()
    }

    pub fn lanes(&self) -> &Lanes {
        self.map.lanes()
    }

    pub fn intersections(&self) -> &Intersections {
        self.map.intersections()
    }

    pub fn buildings(&self) -> &Buildings {
        self.map.buildings()
    }

    pub fn lots(&self) -> &Lots {
        self.map.lots()
    }

    /// The lot origin of a built growable: its frontage road and parcel OBB.
    /// Vacant lots come from [`RenderMap::lots`]; built parcels consume their
    /// lot record, so their footprint is only reachable through this origin.
    pub fn lot_origin(&self, building: BuildingID) -> Option<&LotOrigin> {
        self.map.lot_origin(building)
    }

    pub fn canonical_position(&self, object: ProjectKind) -> Vec2 {
        object.canonical_position(&self.map)
    }

    pub fn check_growable_lot(&self, lot: &Lot, zone: ZoneCell) -> Result<(), GrowableLotError> {
        // The footprint and initial form use only pinned map geometry.
        crate::souls::growth::check_growable_lot(&self.map, lot, zone).map(|_| ())
    }
}

impl Default for Map {
    fn default() -> Self {
        Self::empty()
    }
}

#[cfg(test)]
thread_local! {
    static CLONES: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// How many times a map was copied on this thread.
#[cfg(test)]
pub(crate) fn map_clones() -> usize {
    CLONES.with(std::cell::Cell::get)
}

impl Clone for Map {
    fn clone(&self) -> Self {
        #[cfg(test)]
        CLONES.with(|clones| clones.set(clones.get() + 1));
        let mut spatial_map = SpatialMap::default();
        for building in self.buildings.values() {
            spatial_map.insert(building);
        }
        for road in self.roads.values() {
            spatial_map.insert(road);
        }
        for intersection in self.intersections.values() {
            spatial_map.insert(intersection);
            spatial_map.set_additional_occupancy(
                intersection.id.into(),
                super::junction_support_bounds(intersection, &self.roads),
            );
        }
        for lot in self.lots.values() {
            spatial_map.insert(lot);
        }

        self.clone_with_spatial(spatial_map.into())
    }
}

impl Map {
    fn clone_with_spatial(&self, spatial_map: SharedGeometry<SpatialMap>) -> Self {
        // Like a loaded map, the clone starts with its own subscriptions and identity.
        Self {
            land_ownership: self.land_ownership.clone(),
            land_frontage: self.land_frontage.clone(),
            lots_by_road: self.lots_by_road.clone(),
            roads: self.roads.clone(),
            tram_road_count: self.tram_road_count,
            tram_lanes: self.tram_lanes.clone(),
            lanes: self.lanes.clone(),
            intersections: self.intersections.clone(),
            buildings: self.buildings.clone(),
            fire_cohorts: self.fire_cohorts.clone(),
            service_site_observer: Default::default(),
            ruins: self.ruins.clone(),
            ruin_land_value: self.ruin_land_value.clone(),
            lots: self.lots.clone(),
            spatial_map,
            external_train_stations: self.external_train_stations.clone(),
            lot_origins: self.lot_origins.clone(),
            surface_lot_count: self.surface_lot_count,
            surface_lots: self.surface_lots.clone(),
            walking_topology_generation: self.walking_topology_generation,
            service_frontages: self.service_frontages.clone(),
            service_frontage_index: self.service_frontage_index.clone(),
            active_service_frontages: self.active_service_frontages.clone(),
            changed_service_roads: self.changed_service_roads.clone(),
            changed_garbage_access: self.changed_garbage_access.clone(),
            garbage_access_tracking: self.garbage_access_tracking,
            driving_policy_generation: self.driving_policy_generation,
            junction_policy_revision: self.junction_policy_revision,
            roundabouts: self.roundabouts.clone(),
            junction_rules: self.junction_rules.clone(),
            lane_scoring: self.lane_scoring.clone(),
            import_lane_reserve: self.import_lane_reserve,
            lot_layout: self.lot_layout,
            no_frontage: self.no_frontage.clone(),
            pending_construction_cuts: self.pending_construction_cuts.clone(),
            electricity: self.electricity.clone(),
            environment: self.environment.clone(),
            parking: self.parking.clone(),
            water_services: self.water_services.clone(),
            ..Self::empty()
        }
    }
}

impl Map {
    // Public API
    pub fn empty() -> Self {
        static NEXT_IDENTITY: AtomicU64 = AtomicU64::new(1);
        Self {
            land_ownership: super::LandOwnership::Unrestricted,
            land_frontage: Default::default(),
            lots_by_road: BTreeMap::new(),
            roads: ConstructionStore::default(),
            lanes: ConstructionStore::default(),
            intersections: ConstructionStore::default(),
            parking: ParkingSpots::default(),
            buildings: ConstructionStore::default(),
            lots: ConstructionStore::default(),
            environment: SharedGeometry::default(),
            spatial_map: SharedGeometry::default(),
            fire_cohorts: BTreeSet::new(),
            service_site_observer: Default::default(),
            ruins: BTreeSet::new(),
            ruin_land_value: BTreeMap::new(),
            external_train_stations: Default::default(),
            lot_origins: BTreeMap::new(),
            surface_lot_count: 0,
            surface_lots: SurfaceLots::default(),
            identity: NEXT_IDENTITY
                .fetch_update(Ordering::Relaxed, Ordering::Relaxed, |id| id.checked_add(1))
                .expect("map identities exhausted"),
            walking_topology_generation: 0,
            walking_edit_revision: 0,
            walking_watchers: Mutex::default(),
            disconnected_homes: None,
            service_frontages: BTreeMap::new(),
            service_frontage_index: Arc::new(ServiceFrontageIndex::default()),
            changed_service_roads: BTreeSet::new(),
            changed_garbage_access: BTreeSet::new(),
            garbage_access_tracking: false,
            active_service_frontages: BTreeSet::new(),
            driving_policy_generation: 0,
            junction_policy_revision: 0,
            roundabouts: BTreeSet::new(),
            migrated_roundabout_paths: BTreeMap::new(),
            junction_rules: BTreeMap::new(),
            lane_scoring: None,
            driving_reachability: OnceLock::new(),
            tram_road_count: 0,
            tram_lanes: BTreeSet::new(),
            tram_routes: OnceLock::new(),
            walking_routes: OnceLock::new(),
            import_lane_reserve: false,
            lot_layout: LotLayout::default(),
            no_frontage: BTreeSet::new(),
            electricity: Default::default(),
            orphaned_buildings: BTreeSet::new(),
            pending_construction_cuts: BTreeSet::new(),
            construction_cut_revision: 0,
            water_services: super::WaterServiceCache::default(),
            subscribers: MapSubscribers::default(),
            construction_subscriber: None,
            construction_journal: None,
        }
    }

    pub(crate) fn traffic_network(&self) -> TrafficNetwork {
        TrafficNetwork {
            roads: self.roads.clone(),
            lanes: self.lanes.clone(),
        }
    }

    /// Pin the immutable inputs used by terrain and map mesh preparation.
    /// The source has independent subscribers for the renderer's dirty chunks.
    pub fn render_snapshot(&self) -> RenderMap {
        RenderMap {
            map: Self {
                land_ownership: self.land_ownership.clone(),
                no_frontage: self.no_frontage.clone(),
                roads: self.roads.clone(),
                lanes: self.lanes.clone(),
                intersections: self.intersections.clone(),
                buildings: self.buildings.clone(),
                lots: self.lots.clone(),
                lot_origins: self.lot_origins.clone(),
                spatial_map: self.spatial_map.clone(),
                environment: self.environment.clone(),
                service_frontage_index: self.service_frontage_index.clone(),
                ruins: self.ruins.clone(),
                identity: self.identity,
                walking_topology_generation: self.walking_topology_generation,
                driving_policy_generation: self.driving_policy_generation,
                ..Self::empty()
            },
            parking_pavement: BTreeMap::new(),
            occupancy: WindowOccupancy::default(),
            dark_roads: DarkRoads::default(),
            yard: Arc::default(),
            yard_by_cell: BTreeMap::new(),
            zones: Arc::default(),
        }
    }

    /// Advances whenever the buildings are borrowed mutably; unchanged means the
    /// buildings are unchanged. Meaningful only together with `identity`.
    pub(crate) fn buildings_revision(&self) -> u64 {
        self.buildings.revision()
    }

    /// Like `buildings_revision`, for the lots.
    pub(crate) fn lots_revision(&self) -> u64 {
        self.lots.revision()
    }

    /// A change to the buildings or lots can affect a road edit preview.
    pub fn frontage_revision(&self) -> (u64, u64, u64) {
        (
            self.identity(),
            self.buildings_revision(),
            self.lots_revision(),
        )
    }

    pub fn identity(&self) -> u64 {
        self.identity
    }

    pub fn terrain_view_revision(&self) -> (u64, u64) {
        (
            self.environment.base_revision,
            self.environment.water_revision(),
        )
    }

    /// A cheap dry-chunk rejection for the paged hydrology compositor.
    pub fn water_chunk_may_be_wet(&self, chunk: TerrainChunkID) -> bool {
        self.environment.water.sea_level_dm.is_some()
            || self.environment.water.fresh.contains_key(&chunk)
    }

    /// Proof for the legacy utility publication until stamped point rows are
    /// available. A cold or large component proves across frames: `Pending`
    /// keeps the cursor in `proof`, only `Mismatch` means the sample is stale.
    pub fn prove_utility_sample(
        &self,
        flow: &crate::map_dynamic::UtilityFlow,
        id: super::ElectricityNetworkID,
        proof: &mut UtilityProof,
        meter: &mut crate::info_views::WorkMeter,
    ) -> UtilityProofStatus {
        use crate::info_views::WorkKind;
        use std::ops::Bound::{Excluded, Unbounded};
        if flow.water_pending(self) {
            return UtilityProofStatus::Mismatch;
        }
        let Some((sampled, network)) = flow
            .sampled_members
            .get(&id)
            .zip(self.electricity.networks.get(&id))
        else {
            return UtilityProofStatus::Mismatch;
        };
        if flow.sampled_topology_is_current(self) {
            return UtilityProofStatus::Match;
        }
        let key = (
            self.electricity.generation(),
            self.environment().water_revision(),
        );
        if proof.key != Some(key) {
            *proof = UtilityProof {
                key: Some(key),
                ..UtilityProof::default()
            };
        }
        if sampled.len() != network.objects.len() {
            return UtilityProofStatus::Mismatch;
        }
        let left = sampled.len() - proof.checked;
        // Reserve both the member proof and the stock point reader's check.
        let step = left.min(meter.remaining(WorkKind::Membership) as usize / 4);
        if left > 0 && step == 0 {
            return UtilityProofStatus::Pending;
        }
        let from = proof.after.map_or(Unbounded, Excluded);
        let spent = u32::try_from(step * 4).unwrap_or(u32::MAX);
        assert!(meter.spend(WorkKind::Membership, spent));
        let mut theirs = sampled.range((from, Unbounded));
        let mut ours = network.objects.range((from, Unbounded));
        for _ in 0..step {
            match (theirs.next(), ours.next()) {
                (Some(a), Some(b)) if a == b => {
                    proof.after = Some(*a);
                    proof.checked += 1;
                }
                _ => return UtilityProofStatus::Mismatch,
            }
        }
        if proof.checked == sampled.len() {
            UtilityProofStatus::Match
        } else {
            UtilityProofStatus::Pending
        }
    }

    pub(crate) fn take_orphaned_buildings(&mut self) -> BTreeSet<BuildingID> {
        std::mem::take(&mut self.orphaned_buildings)
    }

    /// Borrow the live terrain. Water edits go through the simulation dispatcher.
    ///
    /// ```compile_fail
    /// use simulation::{map::Map, Simulation};
    /// fn bypass(sim: &Simulation) {
    ///     let _ = sim.write::<Map>().environment.set_sea_level(Some(-100));
    /// }
    /// ```
    pub fn land_ownership(&self) -> &super::LandOwnership {
        &self.land_ownership
    }

    pub(crate) fn install_land_ownership(&mut self, ownership: super::LandOwnership) {
        assert!(!self.land_ownership.is_tiled());
        self.land_ownership = ownership;
    }

    /// Check the commissioned roots against their live geometry and relationships.
    pub(crate) fn validate_commissioned_reserves(
        &self,
        recipe: super::LandRecipe,
    ) -> Result<(), super::LandSetupError> {
        use super::{GatewayRole, LandRecipe, LandSetupError, Pathfinder, ProtectedRoot};
        let land = self.land_ownership();
        let Some(extent) = land.extent() else {
            return Ok(());
        };
        let bounds = extent.bounds();
        let contained = |point: Vec3| point.is_finite() && bounds.contains(point.xy());
        let roots: BTreeSet<_> = land.reserves().collect();
        for role in [GatewayRole::Highway, GatewayRole::Rail] {
            let invalid = LandSetupError::InvalidGateway(role);
            let mut graph = BTreeMap::<_, BTreeSet<_>>::new();
            for &root in &roots {
                let ProtectedRoot::Road(root_role, id) = root else {
                    continue;
                };
                if root_role != role {
                    continue;
                }
                let road = self.get(id).ok_or(invalid)?;
                if !road.width.is_finite()
                    || road.width <= 0.0
                    || !road.points().iter().copied().all(contained)
                    || !super::land_deck_triangles(road).flatten().all(contained)
                {
                    return Err(invalid);
                }
                let mut has_role_lane = false;
                for (id, kind) in road.lanes_iter() {
                    let lane = self.get(id).ok_or(invalid)?;
                    if lane.parent != road.id
                        || lane.kind != kind
                        || !lane.points.iter().copied().all(contained)
                        || (role == GatewayRole::Rail && !kind.is_rail())
                        || (role == GatewayRole::Highway && kind.is_rail())
                    {
                        return Err(invalid);
                    }
                    has_role_lane |= if role == GatewayRole::Rail {
                        kind.is_rail()
                    } else {
                        kind == LaneKind::Driving
                    };
                }
                if !has_role_lane {
                    return Err(invalid);
                }
                for (end, other) in [(road.src, road.dst), (road.dst, road.src)] {
                    if !roots.contains(&ProtectedRoot::Junction(role, end))
                        || !self
                            .get(end)
                            .is_some_and(|junction| junction.roads.contains(&road.id))
                    {
                        return Err(invalid);
                    }
                    graph.entry(end).or_default().insert(other);
                }
            }
            let Some((&first, _)) = graph.first_key_value() else {
                return Err(LandSetupError::MissingGateway(role));
            };
            let mut visited = BTreeSet::new();
            let mut queue = vec![first];
            while let Some(id) = queue.pop() {
                if visited.insert(id) {
                    queue.extend(graph[&id].iter().copied());
                }
            }
            if visited.len() != graph.len() {
                return Err(invalid);
            }
            let mut terminals = Vec::new();
            for (id, adjacent) in graph {
                let junction = self.get(id).ok_or(invalid)?;
                let outline = self.land_junction_outline(id).map_err(|_| invalid)?;
                if !contained(junction.pos) || outline.iter().any(|&point| !bounds.contains(point))
                {
                    return Err(invalid);
                }
                if adjacent.len() == 1 {
                    terminals.push(junction.pos.xy());
                }
            }
            // Native V1 commissions the road and rail end interfaces eight
            // metres inside the edge. Authored V1 also supports flush ends.
            const TERMINAL_INSET: f32 = 8.01;
            let west = terminals.iter().any(|point| point.x <= TERMINAL_INSET);
            let east = terminals
                .iter()
                .any(|point| point.x >= bounds.ur.x - TERMINAL_INSET);
            let commissioned = if matches!(recipe, LandRecipe::AuthoredV1 { .. }) {
                let faces = |point: &Vec2| {
                    u8::from(point.x <= TERMINAL_INSET)
                        | (u8::from(point.x >= bounds.ur.x - TERMINAL_INSET) << 1)
                        | (u8::from(point.y <= TERMINAL_INSET) << 2)
                        | (u8::from(point.y >= bounds.ur.y - TERMINAL_INSET) << 3)
                };
                terminals.iter().enumerate().any(|(index, first)| {
                    let first = faces(first);
                    first != 0
                        && terminals[index + 1..].iter().any(|second| {
                            let second = faces(second);
                            second != 0 && (first | second).count_ones() >= 2
                        })
                })
            } else {
                west && east
            };
            if !commissioned {
                return Err(invalid);
            }
        }

        let role = GatewayRole::Freight;
        let invalid = LandSetupError::InvalidGateway(role);
        let mut external = false;
        let mut local = false;
        for root in roots {
            let ProtectedRoot::Building(GatewayRole::Freight, id) = root else {
                continue;
            };
            let building = self.get(id).ok_or(invalid)?;
            if !contained(building.door_pos)
                || !building.height.is_finite()
                || building
                    .obb
                    .corners
                    .iter()
                    .any(|&point| !bounds.contains(point))
                || building
                    .zone
                    .as_ref()
                    .is_some_and(|zone| zone.poly.iter().any(|&point| !bounds.contains(point)))
            {
                return Err(invalid);
            }
            let center = building.obb.center().z(building.height);
            let boarding = match building.kind {
                BuildingKind::ExternalTrading if self.external_train_stations.contains(&id) => {
                    center
                }
                BuildingKind::RailFreightStation(_) => crate::souls::freight_station::train_stop(
                    &geom::Transform::new_dir(center, building.obb.axis()[1].z(0.0).normalize()),
                ),
                _ => return Err(invalid),
            };
            let lane = super::PathKind::Rail
                .nearest_lane(self, boarding)
                .and_then(|id| self.get(id))
                .filter(|lane| {
                    land.reserves()
                        .any(|root| root == ProtectedRoot::Road(GatewayRole::Rail, lane.parent))
                })
                .ok_or(invalid)?;
            let rail = lane.points.project(boarding);
            match building.kind {
                BuildingKind::ExternalTrading if building.obb.contains(rail.xy()) => {
                    external = true
                }
                BuildingKind::RailFreightStation(_) if rail.is_close(boarding, 120.0) => {
                    local = true
                }
                _ => return Err(invalid),
            }
        }
        if !external || !local {
            return Err(LandSetupError::MissingGateway(role));
        }
        Ok(())
    }

    pub(crate) fn buy_prepared_tile(&mut self, tile: super::LandTileId) {
        self.land_ownership.purchase(tile);
        self.subscribers.dispatch_chunk(
            UpdateType::Land,
            super::SubscriberChunkID::new(super::tile_bounds(tile).center()),
        );
    }

    pub(crate) fn needs_topology_preparation(&self) -> bool {
        self.land_ownership.is_tiled() || self.environment.has_water_configuration()
    }

    pub(super) fn uses_legacy_ground_profile(
        &self,
        ends: [ProjectKind; 2],
        elbow: Option<Vec2>,
    ) -> bool {
        !self.needs_topology_preparation() && elbow.is_none() && ends == [ProjectKind::Ground; 2]
    }

    pub fn junction_rules(&self, id: IntersectionID) -> Option<&JunctionRules> {
        self.junction_rules.get(&id)
    }

    pub fn junction_policy_revision(&self) -> u64 {
        self.junction_policy_revision
    }

    pub fn allows_turn(&self, turn: crate::map::TurnID) -> bool {
        self.get(turn.parent)
            .is_some_and(|junction| junction.find_turn(turn).is_some())
    }

    pub(crate) fn has_junction_rules(&self) -> bool {
        !self.junction_rules.is_empty()
    }

    /// Whether every junction uses stock traffic. Rules only affect their own junction.
    pub fn uses_stock_traffic(&self) -> bool {
        !self.has_junction_rules()
    }

    pub(crate) fn needs_junction_entry_checks(&self) -> bool {
        self.has_junction_rules() || !self.roundabouts.is_empty()
    }

    pub(crate) fn junction_rules_near(&self, position: Vec3, margin: f32) -> bool {
        self.has_junction_rules()
            && self.spatial_map
                .query_around(position.xy(), margin, ProjectFilter::INTER)
                .any(|candidate| matches!(candidate, ProjectKind::Intersection(id)
                    if self.junction_rules(id).is_some()
                        && self.get(id).is_some_and(|junction| (position.z - junction.pos.z).abs() < 1.0)))
    }

    pub(crate) fn has_junction_controller(&self) -> bool {
        !self.roundabouts.is_empty()
            || self
                .junction_rules
                .values()
                .any(|rules| !rules.approaches().is_empty())
    }

    pub(crate) fn is_yield_roundabout(&self, junction: IntersectionID) -> bool {
        self.roundabouts.contains(&junction)
    }

    pub(crate) fn configured_junctions(&self) -> impl Iterator<Item = IntersectionID> + '_ {
        self.roundabouts
            .iter()
            .copied()
            .chain(self.junction_rules.iter().filter_map(|(&id, rules)| {
                (!rules.approaches().is_empty() && !self.roundabouts.contains(&id)).then_some(id)
            }))
    }

    pub(crate) fn junction_rule_count(&self) -> usize {
        self.junction_rules.len()
    }

    fn check_junction_edit(
        &self,
        id: IntersectionID,
        changes_geometry: bool,
    ) -> Result<(), ConnectionError> {
        if !self.has_junction_rules() && self.active_service_frontages.is_empty() {
            return Ok(());
        }
        let junction = self.get(id).ok_or(ConnectionError::InvalidEndpoint)?;
        if junction.roads.len() > 128 {
            return Err(ConnectionError::WorkLimit);
        }
        if changes_geometry
            && junction
                .roads
                .iter()
                .any(|&road| self.active_service_road(road))
        {
            return Err(ConnectionError::OccupiedServiceAccess);
        }
        if self.junction_rules(id).is_some()
            || junction.roads.iter().any(|&road| {
                self.get(road)
                    .and_then(|road| road.other_end(id))
                    .is_some_and(|end| self.junction_rules(end).is_some())
            })
        {
            return Err(ConnectionError::Stale);
        }
        Ok(())
    }

    pub(super) fn check_junction_topology_edit(
        &self,
        id: IntersectionID,
    ) -> Result<(), ConnectionError> {
        self.check_junction_edit(id, true)
    }

    pub(crate) fn active_service_road(&self, road: RoadID) -> bool {
        self.active_service_frontages
            .range((road, BuildingID::from(slotmapd::KeyData::from_ffi(0)), 0)..)
            .next()
            .is_some_and(|&(found, _, _)| found == road)
    }

    fn check_connection_junctions(
        &self,
        from: ConnectionEndpoint,
        to: ConnectionEndpoint,
    ) -> Result<(), ConnectionError> {
        for endpoint in [from, to] {
            let has_path = |id| {
                self.get(id).is_some_and(|joint: &Intersection| {
                    joint
                        .roads
                        .iter()
                        .any(|&r| self.get(r).is_some_and(Road::is_walking_path))
                })
            };
            let attached = match endpoint.kind {
                ProjectKind::Intersection(id) => has_path(id),
                ProjectKind::Road(id) => self.get(id).is_some_and(|road| {
                    road.is_walking_path() || has_path(road.src) || has_path(road.dst)
                }),
                _ => false,
            };
            if attached {
                return Err(ConnectionError::Stale);
            }
        }
        // A road that ends at a ring is one more arm round it: the ring must be
        // big enough for it, as it had to be for the arms it has.
        for endpoint in [from, to] {
            let ProjectKind::Intersection(id) = endpoint.kind else {
                continue;
            };
            let Some(inter) = self.get(id) else {
                continue;
            };
            if let Some(policy) = inter
                .turn_policy
                .roundabout
                .filter(|_| self.is_yield_roundabout(id))
            {
                let minimum = super::RoundaboutPolicy::min_radius(inter.roads.len() + 1);
                if minimum.is_none_or(|minimum| policy.radius < minimum) {
                    return Err(ConnectionError::RoundaboutTooSmall(
                        minimum.map_or(0, |minimum| minimum.ceil() as u16),
                    ));
                }
            }
        }
        if !self.has_junction_rules() && self.active_service_frontages.is_empty() {
            return Ok(());
        }
        for endpoint in [from, to] {
            match endpoint.kind {
                ProjectKind::Intersection(id) => self.check_junction_topology_edit(id)?,
                ProjectKind::Road(id) => {
                    let road = self.get(id).ok_or(ConnectionError::InvalidEndpoint)?;
                    self.check_junction_topology_edit(road.src)?;
                    self.check_junction_topology_edit(road.dst)?;
                }
                _ => (),
            }
        }
        Ok(())
    }

    pub(crate) fn install_junction_rules(&mut self, id: IntersectionID, rules: JunctionRules) {
        let previous = self.junction_rules.get(&id);
        if let Some(journal) = &mut self.construction_journal {
            journal.rules.entry(id).or_insert_with(|| previous.cloned());
        }
        let old_mask = previous.map_or(&[][..], JunctionRules::forbidden);
        if old_mask != rules.forbidden() {
            self.driving_graph_changed();
            self.intersections[id].apply_turn_mask(Some(&rules));
            self.rebuild_tram_conflicts(id);
            if self.garbage_access_tracking {
                self.changed_garbage_access
                    .insert(AccessDependency::Junction(id));
            }
        }
        if rules.is_empty() {
            self.junction_rules.remove(&id);
        } else {
            self.junction_rules.insert(id, rules);
        }
        self.junction_policy_revision += 1;
        self.subscribers
            .dispatch(UpdateType::Road, &self.intersections[id]);
    }

    pub(crate) fn save_junction_policies(&self) -> SavedJunctionPolicies {
        SavedJunctionPolicies {
            revision: self.junction_policy_revision,
            driving_revision: self.driving_policy_generation,
            rules: self
                .junction_rules
                .iter()
                .map(|(&id, rules)| (id, rules.clone()))
                .collect(),
        }
    }

    pub(crate) fn load_junction_policies(
        &mut self,
        state: SavedJunctionPolicies,
    ) -> std::io::Result<()> {
        let invalid =
            || std::io::Error::new(std::io::ErrorKind::InvalidData, "Invalid junction policies");
        if state.revision == u64::MAX
            || state.driving_revision == u64::MAX
            || state.rules.windows(2).any(|pair| pair[0].0 >= pair[1].0)
        {
            return Err(invalid());
        }
        for (id, rules) in &state.rules {
            if rules.is_empty() {
                return Err(invalid());
            }
            rules.validate(self, *id).map_err(|_| invalid())?;
            let mut geometry = crate::world_command::PrepareBudget::for_preview(280_000);
            super::road_edit::reserve_junction(self, *id, &mut geometry).map_err(|_| invalid())?;
            let mut budget = crate::world_command::PrepareBudget::for_preview(16_384);
            rules
                .check_rail_sweeps(self, *id, &mut budget)
                .map_err(|_| invalid())?;
        }
        for (id, rules) in state.rules {
            self.intersections[id].apply_turn_mask(Some(&rules));
            if self.garbage_access_tracking {
                self.changed_garbage_access
                    .insert(AccessDependency::Junction(id));
            }
            self.junction_rules.insert(id, rules);
            self.rebuild_tram_conflicts(id);
            if self.junction_has_tram(id) && !self.intersections[id].tram_conflicts_ready() {
                return Err(invalid());
            }
        }
        self.junction_policy_revision = state.revision;
        self.driving_policy_generation = state.driving_revision;
        Ok(())
    }

    pub(crate) fn validate_junction_policy_land(&self) -> Result<(), super::LandDenial> {
        for (&id, rules) in &self.junction_rules {
            self.authorize_land_effects(PreparedEffects::Junction(id))?;
            if !rules.approaches().is_empty() {
                for &road in &self.intersections[id].roads {
                    self.mutable_object(road.into())?;
                }
            }
            for turn in rules.forbidden() {
                for id in [turn.src, turn.dst] {
                    let lane = self
                        .get(id)
                        .ok_or(super::LandDenial::RequiresMutableAccess)?;
                    self.mutable_object(lane.parent.into())?;
                }
            }
        }
        Ok(())
    }

    pub fn environment(&self) -> &Environment {
        &self.environment
    }

    #[cfg(test)]
    pub(crate) fn environment_mut_for_test(&mut self) -> &mut Environment {
        &mut self.environment
    }

    /// Install authored terrain into a new, empty map.
    pub fn install_environment(&mut self, environment: Environment) -> bool {
        if self.land_ownership.is_tiled() {
            return false;
        }
        let (width, height) = environment.size();
        if width.max(height) > super::MAX_WATER_CHUNKS_PER_AXIS
            || self.environment.size() != (0, 0)
            || self.environment.has_water_configuration()
            || self.spatial_map.objects().next().is_some()
        {
            return false;
        }
        self.environment = environment.into();
        true
    }

    /// Perform cleanups potentially required every frame
    pub fn update(&mut self) {
        profiling::scope!("map::update");
        if !self.pending_construction_cuts.is_empty() {
            self.construction_cut_revision += 1;
        }
        for chunk in std::mem::take(&mut self.pending_construction_cuts) {
            let mut work = None;
            let heights = self
                .rebuild_construction_cuts(
                    chunk,
                    |node| {
                        self.environment.strict_water_siting()
                            && self.environment.is_wet_base_node(node)
                    },
                    &mut work,
                )
                .expect("scheduled cuts have no water transaction budget");
            self.environment.set_overrides(chunk, heights);
            self.subscribers.dispatch_chunk(UpdateType::Terrain, chunk);
        }
    }

    pub fn update_intersection(&mut self, id: IntersectionID, f: impl Fn(&mut Intersection)) {
        let _ = self.try_update_intersection(id, f);
    }

    pub(crate) fn try_update_intersection(
        &mut self,
        id: IntersectionID,
        f: impl FnOnce(&mut Intersection),
    ) -> Result<(), ConnectionError> {
        let inter = self
            .intersections
            .get(id)
            .ok_or(ConnectionError::InvalidEndpoint)?;
        let mut next = inter.clone();
        f(&mut next);
        if next.id != id || next.pos != inter.pos || next.roads != inter.roads {
            return Err(ConnectionError::InvalidEndpoint);
        }
        let changes_geometry = next.turn_policy.roundabout != inter.turn_policy.roundabout;
        self.check_junction_edit(id, changes_geometry)?;
        if (self.environment.strict_water_siting()
            || self.land_ownership.is_tiled()
            || changes_geometry)
            && (changes_geometry
                || !inter
                    .roads
                    .iter()
                    .any(|road| self.service_frontages.contains_key(road)))
        {
            super::prepare_junction_update(
                self,
                &next,
                false,
                false,
                &mut WaterTopologyWork::new().geometry(),
            )?;
        }
        self.commit_intersection_policy(next);
        Ok(())
    }

    pub(crate) fn commit_intersection_policy(&mut self, next: Intersection) {
        let id = next.id;
        let inter = &self.intersections[id];
        if next.light_policy != inter.light_policy
            && self.junction_has_tram(id)
            && self.equivalent_junction_signal(id, next.turn_policy, next.light_policy)
        {
            self.intersections[id].light_policy = next.light_policy;
            self.subscribers
                .dispatch(UpdateType::Road, &self.intersections[id]);
            return;
        }
        if next.turn_policy.roundabout == inter.turn_policy.roundabout
            && inter
                .roads
                .iter()
                .any(|road| self.service_frontages.contains_key(road))
        {
            self.intersections[id] = next;
            self.refresh_junction_paths(id, true);
            self.driving_graph_changed();
            self.subscribers
                .dispatch(UpdateType::Road, &self.intersections[id]);
        } else {
            queue_construction_cut(
                &mut self.pending_construction_cuts,
                &self.environment,
                inter,
            );
            self.intersections[id] = next;
            self.invalidate(id);
        }
        self.check_invariants();
    }

    pub(crate) fn equivalent_junction_signal(
        &self,
        id: IntersectionID,
        turn: super::TurnPolicy,
        light: super::LightPolicy,
    ) -> bool {
        self.get(id).is_some_and(|joint| {
            if joint.turn_policy != turn {
                return false;
            }
            if joint.light_policy == light {
                return true;
            }
            let mut projected = joint.clone();
            projected.light_policy = light;
            super::traffic_control::validate_tram_policy(
                &projected,
                &self.roads,
                self.junction_rules(id),
            )
            .is_ok()
                && light.resolve_at(joint, &self.roads)
                    == joint.light_policy.resolve_at(joint, &self.roads)
        })
    }

    #[cfg(test)]
    pub(crate) fn prepare_intersection_policy(
        &self,
        id: IntersectionID,
        turn: super::TurnPolicy,
        light: super::LightPolicy,
    ) -> Result<(), ConnectionError> {
        let mut work = super::MAX_WATER_BATCH_WORK;
        self.stage_intersection_policy(id, turn, light, false, &mut work)
            .map(|_| ())
    }

    pub(crate) fn stage_intersection_policy(
        &self,
        id: IntersectionID,
        turn: super::TurnPolicy,
        light: super::LightPolicy,
        preview_topology: bool,
        remaining: &mut usize,
    ) -> Result<(Intersection, Option<super::JunctionPlacementPreview>), ConnectionError> {
        let mut next = self
            .get(id)
            .ok_or(ConnectionError::InvalidEndpoint)?
            .clone();
        let changed_roundabout = next.turn_policy.roundabout != turn.roundabout;
        next.turn_policy = turn;
        next.light_policy = light;
        if next.is_roundabout() && super::turn_policy::tram_arm_count(&next, &self.roads) != 0 {
            return Err(ConnectionError::RoundaboutTrackConflict);
        }
        super::traffic_control::validate_tram_policy(&next, &self.roads, self.junction_rules(id))
            .map_err(|_| ConnectionError::TramJunctionPolicy)?;
        self.check_junction_edit(id, changed_roundabout)?;
        // A ring that is already there stays as it is; one that is asked for
        // must be big enough for the roads that meet at it.
        if let Some(policy) = turn
            .roundabout
            .filter(|_| changed_roundabout && next.roads.len() > 1)
        {
            let minimum = super::RoundaboutPolicy::min_radius(next.roads.len());
            if minimum.is_none_or(|minimum| policy.radius < minimum) {
                return Err(ConnectionError::RoundaboutTooSmall(
                    minimum.map_or(0, |minimum| minimum.ceil() as u16),
                ));
            }
        }
        next.turn_policy = turn;
        next.light_policy = light;
        let preview = if changed_roundabout
            || self.environment.strict_water_siting()
            || self.land_ownership.is_tiled()
            || super::turn_policy::tram_arm_count(&next, &self.roads) != 0
        {
            let mut work = WaterTopologyWork::new();
            work.remaining = *remaining;
            let preview = super::prepare_junction_update(
                self,
                &next,
                changed_roundabout && next.roads.len() > 1,
                preview_topology && changed_roundabout,
                &mut work.geometry(),
            );
            *remaining = work.remaining;
            preview?
        } else {
            None
        };
        Ok((next, preview))
    }

    pub(crate) fn stage_roundabout_clearance(
        &self,
        id: IntersectionID,
        preview: &super::JunctionPlacementPreview,
        remaining: &mut usize,
    ) -> Result<
        (geom::Polygon, crate::world_command::PlacementClearance),
        crate::world_command::Rejection,
    > {
        use crate::world_command::{PlacementClearance, Rejection};
        use geom::{Intersect, Shape};

        let target = &self.intersections[id];
        let polygon: geom::Polygon = preview
            .outlines
            .iter()
            .map(|outline| {
                outline
                    .iter()
                    .map(|pos| pos.xy())
                    .collect::<geom::Polygon>()
            })
            .find(|outline| outline.contains(target.pos.xy()))
            .ok_or(Rejection::WaterConnection(
                ConnectionError::RoundaboutGeometry,
            ))?;
        let bounds = polygon.bbox();
        self.spatial_map
            .reserve_construction_query(bounds, remaining)
            .map_err(|error| Rejection::water_connection_error(error.into()))?;
        let same_level = |z: f32| (target.pos.z - z).abs() <= 2.5;
        let touches = |other: &geom::Polygon| {
            polygon.intersects(other)
                || polygon
                    .segments()
                    .any(|a| other.segments().any(|b| a.intersects(&b)))
        };
        let mut clearance = PlacementClearance::default();
        for hit in self
            .spatial_map
            .construction_candidates(bounds, ProjectFilter::ALL)
        {
            match hit {
                ProjectKind::Intersection(other)
                    if other != id && same_level(self.intersections[other].pos.z) =>
                {
                    let joint = &self.intersections[other];
                    let mut work = WaterTopologyWork::new();
                    work.remaining = *remaining;
                    let outline = super::junction_outline(joint, &self.roads, &mut work.geometry())
                        .map_err(Rejection::water_connection_error)?;
                    *remaining = work.remaining;
                    spend_water_work(
                        remaining,
                        polygon.len().saturating_mul(outline.len().max(1)),
                    )
                    .map_err(|error| Rejection::water_connection_error(error.into()))?;
                    let overlaps = if outline.len() >= 3 {
                        touches(&outline)
                    } else {
                        polygon.intersects(&joint.bcircle())
                    };
                    if overlaps {
                        let direction = (joint.pos - target.pos)
                            .xy()
                            .try_normalize()
                            .unwrap_or(Vec2::X);
                        let reach = polygon
                            .iter()
                            .map(|&point| point.dot(direction))
                            .fold(f32::NEG_INFINITY, f32::max);
                        let edge = if outline.len() >= 3 {
                            outline
                                .iter()
                                .map(|&point| point.dot(direction))
                                .fold(f32::INFINITY, f32::min)
                        } else {
                            joint.pos.xy().dot(direction) - joint.bcircle().radius
                        };
                        return Err(Rejection::WaterConnection(
                            ConnectionError::RoundaboutNearbyJunction(
                                (reach - edge).ceil().max(1.0) as u16,
                            ),
                        ));
                    }
                }
                ProjectKind::Road(road) if !target.roads.contains(&road) => {
                    let road = &self.roads[road];
                    spend_water_work(remaining, road.points().len().saturating_mul(polygon.len()))
                        .map_err(|error| Rejection::water_connection_error(error.into()))?;
                    if same_level(road.points().project_2d(target.pos.xy()).z)
                        && road.boldline().intersects(&polygon)
                    {
                        return Err(Rejection::WaterConnection(
                            ConnectionError::RoundaboutRoadOverlap,
                        ));
                    }
                }
                ProjectKind::Building(site) => {
                    let building = &self.buildings[site];
                    if !same_level(building.door_pos.z) {
                        continue;
                    }
                    let pad = self.surface_lot_footprint(site);
                    spend_water_work(
                        remaining,
                        polygon.len()
                            * (pad.map_or(4, |pad| 4 * pad.blocks().count())
                                + building.zone.as_ref().map_or(0, |zone| zone.poly.len())),
                    )
                    .map_err(|error| Rejection::water_connection_error(error.into()))?;
                    if pad.map_or_else(
                        || polygon.intersects(&building.obb),
                        |pad| pad.blocks().any(|block| polygon.intersects(&block)),
                    ) || building
                        .zone
                        .as_ref()
                        .is_some_and(|zone| touches(&zone.poly))
                    {
                        clearance.buildings.insert(site);
                    }
                }
                ProjectKind::Lot(lot) => {
                    spend_water_work(remaining, polygon.len() * 4)
                        .map_err(|error| Rejection::water_connection_error(error.into()))?;
                    if polygon.intersects(&self.lots[lot].shape) {
                        clearance.vacant_lots.insert(lot);
                    }
                }
                _ => {}
            }
        }
        clearance.trees = self.construction_trees(&polygon, remaining)?;
        Ok((polygon, clearance))
    }

    pub(crate) fn refresh_lot_clearance(&self, prepared: &mut PreparedSpecialBuilding) {
        use geom::Intersect;
        let Some(pad) = prepared.surface_pad() else {
            return;
        };
        prepared.cleared_lots = Some(
            self.spatial_map
                .query(pad.shape, ProjectFilter::LOT)
                .filter(|kind| {
                    matches!(kind, ProjectKind::Lot(id) if pad.blocks()
                .any(|block| block.expand(-0.025).intersects(&self.lots[*id].shape)))
                })
                .collect(),
        );
    }

    pub(crate) fn clear_roundabout_site(&mut self, polygon: &geom::Polygon) {
        use geom::{Intersect, Shape};
        let lots = self.spatial_map.construction_candidates(polygon.bbox(), ProjectFilter::LOT)
            .filter(|kind| matches!(kind, ProjectKind::Lot(id) if polygon.intersects(&self.lots[*id].shape)))
            .collect();
        self.clean_lots_inner(lots);
        self.clear_construction_trees(polygon);
    }

    pub fn remove_intersection(&mut self, src: IntersectionID) {
        let _ = self.try_remove_intersection(src);
    }

    pub(crate) fn prepare_remove_intersection(
        &self,
        src: IntersectionID,
    ) -> Result<(), ConnectionError> {
        self.stage_remove_intersection(src, &mut WaterTopologyWork::new())
            .map(|_| ())
    }

    pub(crate) fn stage_remove_intersection(
        &self,
        src: IntersectionID,
        work: &mut WaterTopologyWork,
    ) -> Result<super::TramEditEffects, ConnectionError> {
        if !self.intersections.contains_key(src) {
            return Err(ConnectionError::InvalidEndpoint);
        }
        self.check_junction_topology_edit(src)?;
        if self.has_junction_rules() {
            for &road in &self.intersections[src].roads {
                if let Some(dst) = self.get(road).and_then(|road| road.other_end(src)) {
                    self.check_junction_topology_edit(dst)?;
                }
            }
        }
        if self.environment.strict_water_siting()
            || self.land_ownership.is_tiled()
            || self.intersections[src].roads.iter().any(|&road| {
                self.get(road).is_some_and(|road| {
                    self.beside_working_ring(road.src)
                        || self.beside_working_ring(road.dst)
                        || self.junction_has_tram(road.src)
                        || self.junction_has_tram(road.dst)
                })
            })
        {
            return super::prepare_junction_removal(self, src, &mut work.geometry());
        }
        Ok(super::TramEditEffects::default())
    }

    pub(crate) fn try_remove_intersection(
        &mut self,
        src: IntersectionID,
    ) -> Result<(), ConnectionError> {
        self.prepare_remove_intersection(src)?;
        self.remove_intersection_inner(src);
        self.check_invariants();
        Ok(())
    }

    fn remove_intersection_inner(&mut self, src: IntersectionID) {
        let inter = unwrap_ret!(self.intersections.remove(src));
        self.roundabouts.remove(&src);
        self.invalidate_lane_routes();
        queue_construction_cut(
            &mut self.pending_construction_cuts,
            &self.environment,
            &inter,
        );
        self.subscribers.dispatch(UpdateType::Road, &inter);

        for road in inter.roads {
            let r = unwrap_cont!(self.remove_road_inner(road));

            let o = unwrap_cont!(r.other_end(src));
            self.invalidate(o);
        }

        self.electricity.remove_object(src);
        self.spatial_map.remove(src);
    }

    pub fn dispatch_all(&self) {
        self.subscribers
            .dispatch_all_terrain(self.environment.chunks().map(|(id, _)| id));
    }

    pub(crate) fn authorize_building_removal(
        &self,
        id: BuildingID,
    ) -> Result<(), super::LandDenial> {
        let mut remaining = super::MAX_WATER_BATCH_WORK;
        self.authorize_building_removal_budgeted(id, &mut remaining)
    }

    pub(crate) fn authorize_building_removal_budgeted(
        &self,
        id: BuildingID,
        remaining: &mut usize,
    ) -> Result<(), super::LandDenial> {
        let building = self.get(id).ok_or(super::LandDenial::ForbiddenOperation)?;
        super::spend_water_work(
            remaining,
            1 + building.zone.as_ref().map_or(0, |zone| zone.poly.len()),
        )
        .map_err(|_| super::LandDenial::WorkLimit)?;
        self.authorize_land_effects(super::PreparedEffects::Building(id))?;
        self.authorize_projected_construction_cuts(&BTreeSet::from([id.into()]), &[], remaining)
            .map_err(|error| match error {
                WaterEditError::LandDenied(reason) => reason,
                _ => super::LandDenial::WorkLimit,
            })
    }

    pub(crate) fn prepare_building_removal(
        &self,
        id: BuildingID,
        remaining: &mut usize,
    ) -> Result<PreparedBuildingRemoval, super::LandDenial> {
        self.authorize_building_removal_budgeted(id, remaining)?;
        Ok(PreparedBuildingRemoval(id))
    }

    pub(crate) fn prepare_demolition_clearance(
        &self,
        id: BuildingID,
        remaining: &mut usize,
    ) -> Result<(), crate::souls::demolition::ClearanceBlocker> {
        use crate::souls::demolition::ClearanceBlocker;
        let building = self.get(id).ok_or(ClearanceBlocker::Land(
            super::LandDenial::ForbiddenOperation,
        ))?;
        super::spend_water_work(
            remaining,
            1 + building.zone.as_ref().map_or(0, |zone| zone.poly.len()),
        )
        .map_err(|_| ClearanceBlocker::WorkLimit)?;
        self.authorize_land_effects(super::PreparedEffects::Building(id))
            .map_err(ClearanceBlocker::Land)?;
        if !Building::dry_footprint(&self.environment, &building.obb, building.zone.as_ref()) {
            return Err(ClearanceBlocker::Water);
        }
        self.authorize_projected_construction_cuts(&BTreeSet::from([id.into()]), &[], remaining)
            .map_err(|error| match error {
                WaterEditError::LandDenied(reason) => ClearanceBlocker::Land(reason),
                WaterEditError::Limit => ClearanceBlocker::WorkLimit,
                _ => ClearanceBlocker::Water,
            })
    }

    pub(crate) fn authorize_building_grade(
        &self,
        shape: OBB,
        height: f32,
    ) -> Result<(), super::LandDenial> {
        let mut remaining = super::MAX_WATER_BATCH_WORK;
        self.authorize_projected_construction_cuts(
            &BTreeSet::new(),
            &[ConstructionCut::Building(shape, height)],
            &mut remaining,
        )
        .map_err(|error| match error {
            WaterEditError::LandDenied(reason) => reason,
            _ => super::LandDenial::WorkLimit,
        })
    }

    pub(crate) fn close_building(&mut self, id: BuildingID) -> Option<Building> {
        if self.buildings.get(id)?.kind == BuildingKind::ExternalTrading {
            self.record_train_station(id);
        }
        let building = self.buildings.get_mut(id)?;
        if building.kind == BuildingKind::SiteRemnant {
            return None;
        }
        let original = building.clone();
        building.kind = BuildingKind::SiteRemnant;
        if let Some(disconnected) = &mut self.disconnected_homes {
            disconnected.remove(&id);
        }
        self.fire_cohorts
            .remove(&crate::souls::events::cohort_key(id));
        self.service_site_observer.removed(id);
        self.water_services.building_removed(&self.environment, id);
        self.electricity.remove_object(id);
        self.external_train_stations.retain(|target| *target != id);
        self.subscribers.dispatch(UpdateType::Building, building);
        Some(original)
    }

    pub(crate) fn load_surface_lots(&mut self, mut lots: SurfaceLots) -> std::io::Result<()> {
        use geom::{Intersect, Shape};
        for (lot, &building) in lots.ids.iter() {
            if lots.by_building.insert(building, lot).is_some()
                || self
                    .get(building)
                    .is_none_or(|b| !matches!(b.kind, BuildingKind::ParkingLot { .. }))
            {
                return Err(std::io::Error::other(
                    "invalid surface parking lot identity",
                ));
            }
        }
        if lots.ids.len() != self.surface_lot_count {
            return Err(std::io::Error::other(
                "missing surface parking lot identity",
            ));
        }
        let mut stalls = BTreeSet::new();
        for (&building, ids) in &lots.stalls {
            if !lots.by_building.contains_key(&building)
                || ids.0.is_empty()
                || ids.0.iter().any(|&id| {
                    !stalls.insert(id)
                        || self
                            .parking
                            .get(id)
                            .is_none_or(|spot| !spot.parent.is_null())
                })
            {
                return Err(std::io::Error::other(
                    "invalid surface parking stall identity",
                ));
            }
        }
        if lots.stalls.len() != self.surface_lot_count
            || !self.parking.restore_surface_count(stalls.len())
        {
            return Err(std::io::Error::other(
                "missing surface parking stall identity",
            ));
        }
        if lots.origins.iter().any(|(&id, origins)| {
            self.get(id).is_none_or(|building| {
                !matches!(building.kind, BuildingKind::ParkingLot { .. })
                    || origins.0.iter().any(|origin| {
                        !origin.shape.corners.iter().all(|point| point.is_finite())
                            || origin.shape.axis().iter().any(|axis| {
                                !(1.0..=super::MAX_LOT_SIZE + 0.1).contains(&axis.mag())
                            })
                            || !building.obb.bbox().intersects(&origin.shape.bbox())
                    })
            })
        }) {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "invalid surface lot frontage",
            ));
        }
        self.surface_lots = lots;
        Ok(())
    }

    pub fn parking_lot_building(&self, lot: ParkingLotID) -> Option<BuildingID> {
        self.surface_lots.ids.get(lot).copied()
    }

    pub fn parking_lot_stalls(&self, lot: ParkingLotID) -> Option<&[ParkingSpotID]> {
        let building = self.parking_lot_building(lot)?;
        Some(&self.surface_lots.stalls.get(&building)?.0)
    }

    pub fn public_parking_lot(&self, building: BuildingID) -> Option<ParkingLotID> {
        self.surface_lots.by_building.get(&building).copied()
    }

    pub fn remove_building(&mut self, b: BuildingID) -> Option<Building> {
        self.authorize_building_removal(b).ok()?;
        self.clear_prepared_building(b)
    }

    pub(crate) fn clear_prepared_building(&mut self, id: BuildingID) -> Option<Building> {
        if self.buildings.get(id)?.kind == BuildingKind::ExternalTrading {
            self.record_train_station(id);
        }
        self.record_surface_site(id);
        if let Some(journal) = &mut self.construction_journal {
            journal
                .ruins
                .entry(id)
                .or_insert_with(|| self.ruins.get(&id).map(|_| ()));
            journal
                .origins
                .entry(id)
                .or_insert_with(|| self.lot_origins.get(&id).copied());
        }
        let b = self.buildings.remove(id)?;
        self.orphaned_buildings.remove(&id);
        if let Some(disconnected) = &mut self.disconnected_homes {
            disconnected.remove(&id);
        }
        if self.ruins.remove(&id) {
            self.update_ruin_land_value(b.obb.center(), false);
        }
        self.fire_cohorts
            .remove(&crate::souls::events::cohort_key(id));
        self.service_site_observer.removed(id);
        if matches!(b.kind, BuildingKind::ParkingLot { .. }) {
            self.surface_lot_count -= 1;
            if let Some(stalls) = self.surface_lots.stalls.remove(&b.id) {
                for spot in stalls.0 {
                    self.parking.remove_surface(spot);
                }
            }
        }
        self.water_services
            .building_removed(&self.environment, b.id);
        queue_construction_cut(&mut self.pending_construction_cuts, &self.environment, &b);
        self.subscribers.dispatch(UpdateType::Building, &b);

        if b.kind == BuildingKind::ExternalTrading {
            self.external_train_stations.retain(|id| *id != b.id);
        }

        if let Some(r) = b.connected_road {
            self.roads[r].connected_buildings.retain(|x| *x != b.id);
        }

        self.electricity.remove_object(b.id);
        self.spatial_map.remove(b.id);

        if let Some(origin) = self.lot_origins.remove(&b.id) {
            Lot::try_restore(self, origin);
        }
        if let Some(origins) = self.surface_lots.remove(b.id) {
            use geom::Shape;
            let mut work = super::MAX_WATER_BATCH_WORK;
            for origin in origins.0 {
                let bounds = origin.shape.bbox().expand(15.0);
                if self
                    .spatial_map
                    .reserve_construction_query(bounds, &mut work)
                    .is_err()
                    || self
                        .spatial_map
                        .reserve_lot_query(bounds, 8, 0, 1, &mut work)
                        .is_err()
                {
                    break;
                }
                Lot::try_restore(self, origin);
            }
        }
        self.check_invariants();

        Some(b)
    }

    pub(crate) fn resolve_connection_endpoint(
        &self,
        project: MapProject,
    ) -> Option<ConnectionEndpoint> {
        let mut split_point = None;
        let pos = match project.kind {
            ProjectKind::Ground => project.pos,
            ProjectKind::Intersection(id) => self.get(id)?.pos,
            ProjectKind::Road(id) => {
                if !project.pos.is_finite() {
                    return None;
                }
                let (point, segment) = self.road_split_point(id, project.pos)?;
                split_point = Some((point, segment));
                point - Vec3::z(ROAD_Z_OFFSET)
            }
            ProjectKind::Building(_) | ProjectKind::Lot(_) => return None,
        };
        pos.is_finite().then_some(ConnectionEndpoint {
            pos,
            kind: project.kind,
            split_point,
        })
    }

    pub(crate) fn reproject_split_endpoint(
        &self,
        original: RoadID,
        pos: Vec3,
        splits: &BTreeMap<RoadID, RoadSplit>,
        mut water_work: Option<&mut usize>,
    ) -> Result<Option<ConnectionEndpoint>, WaterEditError> {
        if !pos.is_finite() {
            return Ok(None);
        }
        let mut best = None;
        let mut remaining = vec![original];
        let mut consider = |endpoint: ConnectionEndpoint| {
            let surface = endpoint.pos + Vec3::z(ROAD_Z_OFFSET);
            let id = match endpoint.kind {
                ProjectKind::Intersection(id) => id.data(),
                ProjectKind::Road(id) => id.data(),
                _ => unreachable!(),
            };
            let key = (OrderedFloat(surface.distance2(pos)), id, endpoint.kind);
            if best.as_ref().is_none_or(|&(previous, _)| key < previous) {
                best = Some((key, endpoint));
            }
        };
        while let Some(id) = remaining.pop() {
            if let Some(work) = water_work.as_deref_mut() {
                spend_water_work(work, 1)?;
                if let Some(road) = self.get(id) {
                    spend_water_work(work, road.points().len() + road.connected_buildings.len())?;
                }
            }
            if let Some(split) = splits.get(&id) {
                remaining.extend(split.roads);
                if let Some(junction) = self.get(split.junction) {
                    if junction.pos.xy().distance(pos.xy()) <= junction.radius {
                        if let Some(endpoint) = self.resolve_connection_endpoint(MapProject {
                            pos,
                            kind: ProjectKind::Intersection(split.junction),
                        }) {
                            consider(endpoint);
                        }
                    }
                }
            } else if let Some(road) = self.get(id) {
                if let Some(endpoint) = self.resolve_connection_endpoint(MapProject {
                    pos,
                    kind: ProjectKind::Road(id),
                }) {
                    if endpoint.pos.xy().distance(pos.xy()) <= road.width * 0.5 {
                        consider(endpoint);
                    }
                }
            }
        }
        Ok(best.map(|(_, endpoint)| endpoint))
    }

    pub(crate) fn can_connect(
        from: ConnectionEndpoint,
        to: ConnectionEndpoint,
        interpoint: Option<Vec2>,
        pattern: &LanePattern,
    ) -> bool {
        if super::validate_tram_options(pattern).is_err()
            || interpoint.is_some_and(|point| !point.is_finite())
            || pattern.lanes().next().is_none()
            || !pattern.has_finite_positive_speeds()
        {
            return false;
        }
        for lanes in [&pattern.lanes_forward, &pattern.lanes_backward] {
            if lanes.iter().any(|&(kind, _)| kind == LaneKind::Parking)
                && !lanes.iter().any(|&(kind, _)| kind == LaneKind::Driving)
            {
                return false;
            }
        }
        // Each split removes its source road, so the endpoints cannot name the same road.
        if from.kind == to.kind && from.kind != ProjectKind::Ground {
            return false;
        }
        let distance = from.pos.xy().distance(to.pos.xy());
        distance.is_finite() && distance >= 1.0
    }

    fn road_split_point(&self, id: RoadID, pos: Vec3) -> Option<(Vec3, usize)> {
        let road = self.get(id)?;
        if !self.intersections.contains_key(road.src)
            || !self.intersections.contains_key(road.dst)
            || road
                .connected_buildings
                .iter()
                .any(|b| !self.buildings.contains_key(*b))
        {
            return None;
        }
        let (mut pos, segment) = road.points.project_segment(pos);
        pos.z = road.split_surface_height(pos, &self.environment);
        (pos.xy().distance(road.points.first().xy()) >= 1.0
            && pos.xy().distance(road.points.last().xy()) >= 1.0)
            .then_some((pos, segment))
    }

    pub fn make_connection(
        &mut self,
        from: MapProject,
        to: MapProject,
        interpoint: Option<Vec2>,
        pattern: &LanePattern,
    ) -> Option<(IntersectionID, RoadID)> {
        let connected = self.try_connect(from, to, interpoint, pattern).ok()?;
        Some((connected.destination, connected.road))
    }

    pub fn try_connect(
        &mut self,
        from: MapProject,
        to: MapProject,
        elbow: Option<Vec2>,
        pattern: &LanePattern,
    ) -> Result<ConnectionOutcome, ConnectionError> {
        if pattern.has_tram() && !crate::map_dynamic::transit::tram_enabled() {
            return Err(ConnectionError::InvalidEndpoint);
        }
        let mut work = self
            .needs_topology_preparation()
            .then(WaterTopologyWork::new);
        let (from, to, prepared) =
            self.prepare_connection(from, to, elbow, pattern, work.as_mut())?;
        self.make_resolved_connection(from, to, elbow, pattern, prepared, work.as_mut())
    }

    pub(crate) fn resolve_water_connection_endpoint(
        &self,
        project: MapProject,
        work: &mut usize,
    ) -> Result<Option<ConnectionEndpoint>, WaterEditError> {
        if let ProjectKind::Road(id) = project.kind {
            if let Some(road) = self.get(id) {
                spend_water_work(work, road.points().len() + road.connected_buildings.len())?;
            }
        }
        Ok(self.resolve_connection_endpoint(project))
    }

    pub(crate) fn prepare_connection(
        &self,
        from: MapProject,
        to: MapProject,
        elbow: Option<Vec2>,
        pattern: &LanePattern,
        mut work: Option<&mut WaterTopologyWork>,
    ) -> Result<
        (
            ConnectionEndpoint,
            ConnectionEndpoint,
            Option<PreparedTopologyEdit>,
        ),
        ConnectionError,
    > {
        if pattern.is_walking_path() {
            return Err(ConnectionError::InvalidEndpoint);
        }
        super::validate_tram_options(pattern).map_err(|_| ConnectionError::InvalidTramPattern)?;
        let mut local;
        if work.is_none()
            && (self.land_ownership.is_tiled()
                || self.checks_rail_sweeps(pattern)
                || pattern.has_tram()
                || self.tram_edit_needs_projection([from.kind, to.kind], pattern)
                || !self.active_service_frontages.is_empty())
        {
            local = WaterTopologyWork::new();
            let (from, to, prepared) =
                self.prepare_connection(from, to, elbow, pattern, Some(&mut local))?;
            return Ok((from, to, prepared));
        }
        let endpoints = if let Some(work) = work.as_deref_mut() {
            if !wet_lane_count_fits(pattern) {
                return Err(ConnectionError::WorkLimit);
            }
            self.resolve_water_connection_endpoint(from, &mut work.remaining)?
                .zip(self.resolve_water_connection_endpoint(to, &mut work.remaining)?)
        } else {
            self.resolve_connection_endpoint(from)
                .zip(self.resolve_connection_endpoint(to))
        };
        let (from, to) = endpoints.ok_or(ConnectionError::InvalidEndpoint)?;
        self.check_connection_junctions(from, to)?;
        if !Self::can_connect(from, to, elbow, pattern) {
            return Err(ConnectionError::InvalidEndpoint);
        }
        let prepared = if let Some(work) = work {
            let (samples, prepared) =
                self.prepare_resolved_connection_inner(from, to, elbow, pattern, true, work)?;
            work.spend_profile_samples(samples);
            prepared
        } else {
            // Nothing else is staged on an unrestricted map, but a ring that takes the
            // edit must still be one afterwards: stage the edit to see what is left of it.
            if self.touches_working_ring([from, to]) {
                self.prepare_resolved_connection_inner(
                    from,
                    to,
                    elbow,
                    pattern,
                    false,
                    &mut WaterTopologyWork::new(),
                )?;
            }
            None
        };
        Ok((from, to, prepared))
    }

    /// The roads an edit at these endpoints can split, retrim or remove: a road it splits, and
    /// the roads at the junctions it joins or splits one into, and at their neighbours. A
    /// junction an edit invalidates re-clips its roads, and an imported map re-clips the roads
    /// of its neighbours as well.
    pub(crate) fn retrim_reach(
        &self,
        endpoints: [ConnectionEndpoint; 2],
        remaining: &mut usize,
    ) -> Result<BTreeSet<RoadID>, WaterEditError> {
        let mut junctions = BTreeSet::new();
        let mut roads = BTreeSet::new();
        for endpoint in endpoints {
            match endpoint.kind {
                ProjectKind::Intersection(id) => {
                    junctions.insert(id);
                }
                ProjectKind::Road(id) => {
                    roads.insert(id);
                    if let Some(road) = self.get(id) {
                        junctions.extend([road.src, road.dst]);
                    }
                }
                _ => {}
            }
        }
        self.reach_around(junctions, roads, remaining)
    }

    /// The roads the merge of the two roads at `junction` can remove or retrim, if it is one
    /// the commit of an edit merges: the two roads, and those around the junctions they join.
    pub(crate) fn merge_reach(
        &self,
        junction: IntersectionID,
        remaining: &mut usize,
    ) -> Result<Option<BTreeSet<RoadID>>, WaterEditError> {
        let Some([first, second]) = self.get(junction).map(|joint| joint.roads.as_slice()) else {
            return Ok(None);
        };
        let (first, second) = (*first, *second);
        let (Some(a), Some(b)) = (self.get(first), self.get(second)) else {
            return Ok(None);
        };
        if a.dir_from(junction).dot(b.dir_from(junction)) >= -0.9 {
            return Ok(None);
        }
        let ends = [a.other_end(junction), b.other_end(junction)]
            .into_iter()
            .flatten();
        self.reach_around(ends.collect(), BTreeSet::from([first, second]), remaining)
            .map(Some)
    }

    pub(crate) fn reach_around(
        &self,
        mut junctions: BTreeSet<IntersectionID>,
        mut roads: BTreeSet<RoadID>,
        remaining: &mut usize,
    ) -> Result<BTreeSet<RoadID>, WaterEditError> {
        for id in junctions.clone() {
            if let Some(joint) = self.get(id) {
                spend_water_work(remaining, 1 + joint.roads.len())?;
                for &road in &joint.roads {
                    junctions.extend(self.get(road).and_then(|road| road.other_end(id)));
                }
            }
        }
        for joint in junctions.into_iter().filter_map(|id| self.get(id)) {
            spend_water_work(remaining, 1 + joint.roads.len())?;
            roads.extend(joint.roads.iter().copied());
        }
        Ok(roads)
    }

    /// What a copy of the map made to stage an edit costs, in the units of the edit budgets:
    /// the objects that are copied.
    pub(crate) fn stage_cost(&self) -> usize {
        self.roads
            .len()
            .saturating_add(self.lanes.len())
            .saturating_add(self.intersections.len())
            .saturating_add(self.buildings.len())
            .saturating_add(self.lots.len())
    }

    /// Whether the junction is a ring that works, or a junction a road away from one, whose
    /// arms share a short road with the ring's.
    pub(super) fn beside_working_ring(&self, id: IntersectionID) -> bool {
        let works = |id: IntersectionID| {
            self.get(id)
                .is_some_and(|junction| junction.roundabout_geometry().is_some())
        };
        works(id)
            || self.get(id).is_some_and(|junction| {
                junction.roads.iter().any(|&road| {
                    self.get(road)
                        .and_then(|road| road.other_end(id))
                        .is_some_and(works)
                })
            })
    }

    /// Whether an edit at these endpoints can retrim a ring that works: the ring itself, or
    /// a junction a road away from it, whose arms share a short road with the ring's.
    fn touches_working_ring(&self, endpoints: [ConnectionEndpoint; 2]) -> bool {
        endpoints.into_iter().any(|endpoint| match endpoint.kind {
            ProjectKind::Intersection(id) => self.beside_working_ring(id),
            ProjectKind::Road(id) => self.get(id).is_some_and(|road| {
                [road.src, road.dst].into_iter().any(|end| {
                    self.get(end)
                        .is_some_and(|junction| junction.roundabout_geometry().is_some())
                })
            }),
            _ => false,
        })
    }

    pub(crate) fn prepare_resolved_connection(
        &self,
        from: ConnectionEndpoint,
        to: ConnectionEndpoint,
        elbow: Option<Vec2>,
        pattern: &LanePattern,
        work: &mut WaterTopologyWork,
    ) -> Result<(usize, Option<PreparedTopologyEdit>), ConnectionError> {
        self.prepare_resolved_connection_inner(from, to, elbow, pattern, false, work)
    }

    pub(super) fn prepare_resolved_connection_inner(
        &self,
        from: ConnectionEndpoint,
        to: ConnectionEndpoint,
        elbow: Option<Vec2>,
        pattern: &LanePattern,
        stage_merges: bool,
        work: &mut WaterTopologyWork,
    ) -> Result<(usize, Option<PreparedTopologyEdit>), ConnectionError> {
        if !pattern.is_walking_path() {
            self.check_connection_junctions(from, to)?;
        }
        let map_bounds = self.environment.bounds();
        let a = from.pos.xy();
        let b = to.pos.xy();
        let mut length = a.distance(b);
        if let Some(elbow) = elbow {
            if !map_bounds.contains(elbow) {
                return Err(ConnectionError::OutOfBounds);
            }
            length = a.distance(elbow) + elbow.distance(b);
        }
        if (!map_bounds.contains(a) || !map_bounds.contains(b))
            && !self.uses_legacy_ground_profile([from.kind, to.kind], elbow)
        {
            return Err(ConnectionError::OutOfBounds);
        }
        if !wet_lane_count_fits(pattern) || length > 65_536.0 {
            return Err(ConnectionError::WorkLimit);
        }
        let lanes = pattern.lanes_forward.len() + pattern.lanes_backward.len();
        let mut junctions = BTreeSet::new();
        let mut splits = Vec::new();
        for endpoint in [from, to] {
            match endpoint.kind {
                ProjectKind::Intersection(id) => {
                    junctions.insert(id);
                }
                ProjectKind::Road(id) => {
                    let road = &self.roads[id];
                    junctions.extend([road.src, road.dst]);
                    splits.push(id);
                }
                _ => {}
            }
        }
        let path_length = connection_profile_length_bound(a, b, elbow);
        // Initial profiling, lane creation, and invalidation of the two endpoints.
        let mut profile_samples = profile_sample_bound(path_length).saturating_mul(4);
        let invalidations = 2 + 3 * splits.len();
        for &id in &splits {
            let road = &self.roads[id];
            if !road.elevated_span() {
                // Splitting partitions the horizontal path. Allow for rounding
                // and endpoint samples of both pieces, plus their lane creation.
                let samples = profile_sample_bound(road.length()).saturating_add(5);
                profile_samples =
                    profile_samples.saturating_add(samples.saturating_mul(1 + invalidations));
            }
        }
        let profile_samples = self.reserve_water_topology(
            junctions,
            &splits,
            lanes,
            length,
            profile_samples,
            invalidations,
            work,
        )?;
        let endpoint = |resolved: ConnectionEndpoint| CrossingEndpoint {
            kind: resolved.kind,
            pos: resolved.pos,
            split: resolved.split_point,
        };
        let check_geometry = self.environment.strict_water_siting()
            && !super::connection_is_dry(
                self,
                endpoint(from),
                endpoint(to),
                elbow,
                pattern.width(),
                &mut work.remaining,
            )?;
        if self.environment.strict_water_siting() {
            spend_water_work(
                &mut work.remaining,
                super::generated_frontage_work(path_length, pattern, check_geometry),
            )?;
        }
        work.spend_profile_samples(profile_samples);
        let prepared = super::prepare_topology(
            self,
            endpoint(from),
            endpoint(to),
            elbow,
            pattern,
            check_geometry,
            stage_merges,
            work.road_preview,
            work.check_road_clearance,
            &mut work.geometry(),
        );
        work.profile_samples += profile_samples;
        let prepared = prepared?;
        if self.checks_rail_sweeps(pattern) {
            self.authorize_rail_deck(&prepared.preview.deck, pattern, &mut work.remaining)?;
        }
        if pattern.has_tram() {
            let allowance = work.remaining.min(16_384);
            let mut budget = crate::world_command::PrepareBudget::for_preview(allowance);
            let result = self.authorize_roundabout_islands(
                &prepared.preview.deck,
                pattern.width(),
                &mut budget,
            );
            work.remaining -= allowance - *budget.road_work_remaining();
            match result {
                Err(ConnectionError::RoundaboutRailConflict) => {
                    return Err(ConnectionError::RoundaboutTrackConflict)
                }
                other => other?,
            }
        }
        self.authorize_service_frontage(
            &prepared.preview.deck,
            pattern.width(),
            &mut work.remaining,
        )?;
        Ok((profile_samples, Some(prepared)))
    }

    /// Stages the stretches of a footpath that crosses carriageways: `from` to the first road, on
    /// to the next and finally to `to`. Each road at `mids` is split once, for both stretches
    /// that end at it.
    pub(super) fn prepare_resolved_crossing(
        &self,
        from: ConnectionEndpoint,
        mids: &[ConnectionEndpoint],
        to: ConnectionEndpoint,
        profiles: Vec<PolyLine3>,
        work: &mut WaterTopologyWork,
    ) -> Result<super::PreparedCrossing, ConnectionError> {
        let pattern = super::SmallRoadPreset::WalkingPath.lane_pattern();
        let map_bounds = self.environment.bounds();
        let length: f32 = profiles.iter().map(PolyLine3::length).sum();
        let endpoints: Vec<_> = std::iter::once(from)
            .chain(mids.iter().copied())
            .chain(std::iter::once(to))
            .collect();
        if endpoints
            .iter()
            .any(|endpoint| !map_bounds.contains(endpoint.pos.xy()))
        {
            return Err(ConnectionError::OutOfBounds);
        }
        if length > 65_536.0 {
            return Err(ConnectionError::WorkLimit);
        }
        let mut junctions = BTreeSet::new();
        let mut splits = Vec::new();
        for endpoint in &endpoints {
            match endpoint.kind {
                ProjectKind::Intersection(id) => {
                    junctions.insert(id);
                }
                ProjectKind::Road(id) => {
                    let road = &self.roads[id];
                    junctions.extend([road.src, road.dst]);
                    splits.push(id);
                }
                _ => {}
            }
        }
        let mut profile_samples = profile_sample_bound(length).saturating_mul(4);
        let invalidations = endpoints.len() + 3 * splits.len();
        for &id in &splits {
            let road = &self.roads[id];
            if !road.elevated_span() {
                let samples = profile_sample_bound(road.length()).saturating_add(5);
                profile_samples =
                    profile_samples.saturating_add(samples.saturating_mul(1 + invalidations));
            }
        }
        let profile_samples = self.reserve_water_topology(
            junctions,
            &splits,
            2,
            length,
            profile_samples,
            invalidations,
            work,
        )?;
        let endpoint = |resolved: ConnectionEndpoint| CrossingEndpoint {
            kind: resolved.kind,
            pos: resolved.pos,
            split: resolved.split_point,
        };
        // A road split is never proven dry, so strict maps check the footprint.
        let check_geometry = self.environment.strict_water_siting();
        if check_geometry {
            spend_water_work(
                &mut work.remaining,
                super::generated_frontage_work(length, &pattern, check_geometry),
            )?;
        }
        work.spend_profile_samples(profile_samples);
        let prepared = super::prepare_crossing(
            self,
            endpoint(from),
            &mids.iter().copied().map(endpoint).collect::<Vec<_>>(),
            endpoint(to),
            profiles,
            check_geometry,
            work.road_preview,
            &mut work.geometry(),
        );
        work.profile_samples += profile_samples;
        let prepared = prepared?;
        for leg in &prepared.legs {
            self.authorize_service_frontage(
                &leg.preview.deck,
                pattern.width(),
                &mut work.remaining,
            )?;
        }
        Ok(prepared)
    }

    fn authorize_service_frontage(
        &self,
        deck: &PolyLine3,
        width: f32,
        work: &mut usize,
    ) -> Result<(), ConnectionError> {
        for &key @ (_, site, _) in &self.active_service_frontages {
            let Some(building) = self.get(site) else {
                continue;
            };
            let Some(frontages) = self.service_frontage_index.shapes.get(&key) else {
                continue;
            };
            for &shape in frontages {
                spend_water_work(work, 1)?;
                let envelope = shape.expand(width * 0.5);
                if !envelope.bbox().intersects(&deck.bbox().flatten()) {
                    continue;
                }
                spend_water_work(work, deck.len())?;
                if deck.as_slice().windows(2).any(|pair| {
                    let low = pair[0].z.min(pair[1].z) - 1.25;
                    let high = pair[0].z.max(pair[1].z) + 1.25;
                    (low..=high).contains(&building.door_pos.z)
                        && envelope.intersects(&geom::Segment::new(pair[0].xy(), pair[1].xy()))
                }) {
                    return Err(ConnectionError::OccupiedServiceAccess);
                }
            }
        }
        Ok(())
    }

    pub(crate) fn has_tram_tracks(&self) -> bool {
        self.tram_road_count != 0
    }

    pub(super) fn tram_validation_work(&self) -> usize {
        // Whole-map validation covers up to two independently built junctions
        // per track road. Use the same allowance per local construction.
        super::MAX_WATER_BATCH_WORK
            .saturating_mul(self.tram_road_count.saturating_mul(2).max(1))
            .saturating_add(self.roads.len())
    }

    pub(crate) fn junction_has_tram(&self, id: IntersectionID) -> bool {
        self.has_tram_tracks()
            && self.get(id).is_some_and(|junction| {
                super::turn_policy::tram_arm_count(junction, &self.roads) != 0
            })
    }

    pub(super) fn count_tram_roads(&mut self) {
        self.tram_road_count = self
            .roads
            .values()
            .filter(|road| road.lanes_iter().any(|(_, kind)| kind.is_tram()))
            .count();
    }

    pub(super) fn rebuild_tram_lanes(&mut self) {
        self.tram_lanes = self
            .lanes
            .iter()
            .filter_map(|(id, lane)| lane.kind.is_tram().then_some(id))
            .collect();
    }

    fn tram_edit_needs_projection(
        &self,
        endpoints: [ProjectKind; 2],
        pattern: &LanePattern,
    ) -> bool {
        self.has_tram_tracks()
            && (pattern.lanes().any(|(k, _, _)| k.is_rail())
                || endpoints.into_iter().any(|endpoint| match endpoint {
                    ProjectKind::Road(id) => self.get(id).is_some_and(|road| {
                        [road.src, road.dst].into_iter().any(|id| {
                            super::turn_policy::tram_arm_count(&self.intersections[id], &self.roads)
                                != 0
                        })
                    }),
                    ProjectKind::Intersection(id) => self.get(id).is_some_and(|junction| {
                        super::turn_policy::tram_arm_count(junction, &self.roads) != 0
                    }),
                    _ => false,
                }))
    }

    pub(crate) fn checks_rail_sweeps(&self, pattern: &LanePattern) -> bool {
        self.has_junction_controller() && pattern.lanes().any(|(kind, _, _)| kind.is_rail())
    }

    fn authorize_rail_deck(
        &self,
        deck: &PolyLine3,
        pattern: &LanePattern,
        remaining: &mut usize,
    ) -> Result<(), ConnectionError> {
        let allowance = (*remaining).min(16_384);
        let mut budget = crate::world_command::PrepareBudget::for_preview(allowance);
        let width = pattern.width();
        let result = super::traffic_control::check_new_rail_sweeps(self, deck, width, &mut budget)
            .map_err(|reason| match reason {
                crate::world_command::Rejection::RoadWorkLimit => ConnectionError::WorkLimit,
                _ => ConnectionError::InvalidEndpoint,
            })
            .and_then(|()| self.authorize_roundabout_islands(deck, width, &mut budget));
        *remaining -= allowance - *budget.road_work_remaining();
        result
    }

    fn authorize_roundabout_islands(
        &self,
        deck: &PolyLine3,
        width: f32,
        budget: &mut crate::world_command::PrepareBudget,
    ) -> Result<(), ConnectionError> {
        if self.roundabouts.is_empty() {
            return Ok(());
        }
        let mut spend = |work| {
            budget
                .spend_road_work(work)
                .map_err(|_| ConnectionError::WorkLimit)
        };
        spend(deck.len())?;
        let bounds = deck.bbox().flatten();
        let half_width = width * std::f32::consts::FRAC_1_SQRT_2;
        for &id in &self.roundabouts {
            spend(1)?;
            let Some(ring) = self.intersections[id].roundabout_geometry() else {
                continue;
            };
            if !bounds
                .expand(ring.island_radius() + half_width)
                .contains(ring.center.xy())
            {
                continue;
            }
            for track in deck.segments() {
                spend(1)?;
                if ring.track_intersects_island(track, half_width) {
                    return Err(ConnectionError::RoundaboutRailConflict);
                }
            }
        }
        Ok(())
    }

    pub(crate) fn make_resolved_connection(
        &mut self,
        from: ConnectionEndpoint,
        to: ConnectionEndpoint,
        interpoint: Option<Vec2>,
        pattern: &LanePattern,
        prepared: Option<PreparedTopologyEdit>,
        mut work: Option<&mut WaterTopologyWork>,
    ) -> Result<ConnectionOutcome, ConnectionError> {
        let merges = prepared.as_ref().and_then(|edit| {
            edit.merges
                .map(|ends| [0, 1].map(|end| ends[end].then_some(edit.merge_frontage_work[end])))
        });
        let connected = self.commit_prepared_connection(from, to, interpoint, pattern, prepared)?;
        let mut road = connected.road;
        let mut source_side = connected.src;
        let mut destination = connected.dst;
        let mut replacements = BTreeMap::new();
        for split in connected.splits.into_iter().flatten() {
            replacements.insert(split.original, split.roads.to_vec());
        }
        for (end, junction) in [connected.src, connected.dst].into_iter().enumerate() {
            let merged = if let Some(merges) = merges {
                if let Some(frontage_work) = merges[end] {
                    let [first, second] = *self.intersections[junction].roads else {
                        unreachable!("prepared merge has two arms");
                    };
                    self.merge_road_checked(first, second, None, Some(frontage_work), None)
                        .map(|road| road.map(|road| ([first, second], road)))
                } else {
                    continue;
                }
            } else {
                self.merge_shallow_junction(junction, work.as_deref_mut(), None)
            };
            if let Ok(Some((old, new))) = merged {
                super::remap_merged_roads(&mut replacements, old, new);
                if old.contains(&road) {
                    road = new;
                    if junction == source_side {
                        source_side = self.roads[new].other_end(destination).unwrap();
                    } else {
                        destination = self.roads[new].other_end(source_side).unwrap();
                    }
                }
            }
        }
        self.check_invariants();
        Ok(ConnectionOutcome {
            road,
            destination,
            src: self
                .intersections
                .contains_key(connected.src)
                .then_some(connected.src),
            dst: self
                .intersections
                .contains_key(connected.dst)
                .then_some(connected.dst),
            replacements,
        })
    }

    #[cfg(test)]
    pub(crate) fn connect_projects(
        &mut self,
        from: ConnectionEndpoint,
        to: ConnectionEndpoint,
        elbow: Option<Vec2>,
        pattern: &LanePattern,
    ) -> ConnectedRoad {
        let prepared = self
            .environment
            .has_water_configuration()
            .then(WaterTopologyWork::new)
            .and_then(|mut work| {
                self.prepare_resolved_connection(from, to, elbow, pattern, &mut work)
                    .expect("valid fixture connection")
                    .1
            });
        self.commit_prepared_connection(from, to, elbow, pattern, prepared)
            .expect("prepared fixture belongs to this map")
    }

    pub(crate) fn commit_prepared_connection(
        &mut self,
        from: ConnectionEndpoint,
        to: ConnectionEndpoint,
        interpoint: Option<Vec2>,
        pattern: &LanePattern,
        prepared: Option<PreparedTopologyEdit>,
    ) -> Result<ConnectedRoad, ConnectionError> {
        if !pattern.is_walking_path() {
            self.check_connection_junctions(from, to)?;
        } else if prepared.as_ref().is_none_or(|edit| edit.walking.is_none()) {
            return Err(ConnectionError::InvalidEndpoint);
        }
        if prepared.is_none() && self.land_ownership.is_tiled() {
            return Err(ConnectionError::Stale);
        }
        if prepared
            .as_ref()
            .is_some_and(|prepared| !prepared.matches(self))
        {
            return Err(ConnectionError::Stale);
        }
        // Unrestricted bulk connection callers can arrive without a topology
        // projection. Still authorize track geometry before the first map write.
        let prepared = if prepared.is_none()
            && (self.checks_rail_sweeps(pattern) || !self.active_service_frontages.is_empty())
        {
            self.prepare_resolved_connection_inner(
                from,
                to,
                interpoint,
                pattern,
                false,
                &mut WaterTopologyWork::new(),
            )?
            .1
        } else {
            // The same holds for a bulk link: the ring beside it is staged before the write.
            if prepared.is_none() && self.touches_working_ring([from, to]) {
                self.prepare_resolved_connection_inner(
                    from,
                    to,
                    interpoint,
                    pattern,
                    false,
                    &mut WaterTopologyWork::new(),
                )?;
            }
            prepared
        };
        let connection_segment = match interpoint {
            Some(x) => RoadSegmentKind::from_elbow(from.pos.xy(), to.pos.xy(), x),
            None => RoadSegmentKind::Straight,
        };

        let mut mk_inter = |endpoint: ConnectionEndpoint| match endpoint.kind {
            ProjectKind::Ground => (self.add_intersection(endpoint.pos), None),
            ProjectKind::Intersection(id) => (id, None),
            ProjectKind::Road(id) => {
                let (point, segment) = endpoint.split_point.expect("resolved road split point");
                let split = self
                    .split_road(id, point, segment)
                    .expect("validated road split");
                (split.junction, Some(split))
            }
            ProjectKind::Building(_) | ProjectKind::Lot(_) => unreachable!(),
        };

        let (src, from_split) = mk_inter(from);
        let (dst, to_split) = mk_inter(to);
        let check_water = prepared.as_ref().is_some_and(|edit| edit.check_water);
        let frontage_work = self.environment.has_water_configuration().then(|| {
            let length = connection_profile_length_bound(from.pos.xy(), to.pos.xy(), interpoint);
            super::generated_frontage_work(length, pattern, check_water)
        });
        let mut tiled_frontage = prepared.as_ref().map_or(0, |edit| edit.frontage_work);
        let profile = prepared.map(|prepared| (prepared.profile, prepared.elevated));
        let road = self
            .connect_with_span(src, dst, pattern, connection_segment, None, profile)
            .expect("validated connection intersections");

        self.invalidate(src);
        self.invalidate(dst);
        // Frontage checks use the deck clipped by the finalized junction interfaces.
        if self.land_ownership.is_tiled() {
            let children = [&from_split, &to_split]
                .into_iter()
                .filter_map(Option::as_ref)
                .flat_map(|split| split.roads);
            for road in children.chain(std::iter::once(road)) {
                self.generate_land_frontage(road, &mut tiled_frontage)
                    .expect("prepared connection reserved its frontage");
            }
        } else {
            Lot::generate_along_final_road(self, road, frontage_work);
        }

        info!("connected {:?} {:?}: {:?}", src, dst, road);
        Ok(ConnectedRoad {
            src,
            dst,
            road,
            splits: [from_split, to_split],
        })
    }

    pub(crate) fn merge_shallow_junction(
        &mut self,
        id: IntersectionID,
        mut work: Option<&mut WaterTopologyWork>,
        guard: Option<&mut dyn FnMut(&super::TramEditEffects, &mut usize) -> bool>,
    ) -> Result<Option<([RoadID; 2], RoadID)>, ConnectionError> {
        let Some(intersection) = self.intersections.get(id) else {
            return Ok(None);
        };
        if let [first, second] = *intersection.roads {
            if self.junction_has_tram(id) {
                return Ok(None);
            }
            let angle = self.roads[first]
                .dir_from(id)
                .dot(self.roads[second].dir_from(id));
            if angle < -0.9 {
                if let Some(work) = work.as_deref_mut() {
                    let a = &self.roads[first];
                    let b = &self.roads[second];
                    let junctions = BTreeSet::from([a.src, a.dst, b.src, b.dst]);
                    let length = a.length() + b.length();
                    // The merged road reuses the old path and may profile it when
                    // creating lanes and invalidating each of the two far ends.
                    let samples = self.reserve_water_topology(
                        junctions,
                        &[first, second],
                        a.n_lanes(),
                        length,
                        profile_sample_bound(length).saturating_mul(3),
                        2,
                        work,
                    )?;
                    work.spend_profile_samples(samples);
                }
                return self
                    .merge_road_checked(first, second, work, None, guard)
                    .map(|merged| merged.map(|new| ([first, second], new)));
            }
        }
        Ok(None)
    }

    fn reserve_water_topology(
        &self,
        mut junctions: BTreeSet<IntersectionID>,
        replaced_roads: &[RoadID],
        new_lanes: usize,
        new_length: f32,
        mut profile_samples: usize,
        invalidations: usize,
        work: &mut WaterTopologyWork,
    ) -> Result<usize, WaterEditError> {
        work.check_profile_samples(profile_samples)?;
        let remaining = &mut work.remaining;
        // Splits can invalidate three junctions each, followed by both ends of
        // the new link. Imported roads also rebuild lanes across the first ring
        // and turns at the far ends of those roads.
        const INVALIDATIONS: usize = 8;
        let profile = |length: f32, points: usize, lanes: usize| {
            (length.ceil() as usize)
                .saturating_add(points)
                .saturating_add(2)
                .saturating_mul(lanes + 1)
                .saturating_mul(INVALIDATIONS)
        };
        spend_water_work(remaining, profile(new_length * 3.0, 0, new_lanes))?;
        let mut added_lanes = new_lanes;
        let replacement_points = replaced_roads
            .iter()
            .map(|id| self.roads[*id].points().len())
            .sum::<usize>();
        let mut points = replacement_points.saturating_add(profile_sample_bound(new_length));
        for &id in replaced_roads {
            let road = &self.roads[id];
            added_lanes = added_lanes.saturating_add(road.n_lanes());
            if self.environment.strict_water_siting() {
                points = points.max(profile_sample_bound(road.length() + new_length));
                super::reserve_reassigned_frontage(self, id, points, remaining)?;
            }
            spend_water_work(
                remaining,
                road.connected_buildings
                    .len()
                    .saturating_mul(road.points().len() + 2),
            )?;
        }

        let mut roads = BTreeSet::new();
        let mut parallel = BTreeMap::<_, usize>::new();
        let mut inspected = BTreeSet::new();
        for ring in 0..2 {
            let mut neighbors = BTreeSet::new();
            for &id in &junctions {
                if !inspected.insert(id) {
                    continue;
                }
                for &road in &self.intersections[id].roads {
                    spend_water_work(remaining, 1)?;
                    let r = &self.roads[road];
                    // A legacy invalidation profiles only its own roads. Imported
                    // topology may also profile a road incident to a neighbor.
                    if roads.insert(road)
                        && (ring == 0 || self.import_lane_reserve)
                        && !replaced_roads.contains(&road)
                        && !r.elevated_span()
                    {
                        let rebuilds = if !self.import_lane_reserve && invalidations == 2 {
                            usize::from(junctions.contains(&r.src))
                                + usize::from(junctions.contains(&r.dst))
                        } else {
                            invalidations
                        };
                        let samples = profile_sample_bound(r.length());
                        profile_samples =
                            profile_samples.saturating_add(samples.saturating_mul(rebuilds));
                    }
                    if let Some(other) = r.other_end(id) {
                        neighbors.insert(other);
                        *parallel.entry((id, other)).or_default() += 1;
                    }
                }
            }
            junctions.extend(neighbors);
        }
        // Legacy invalidation may recalculate a neighbor interface once per
        // parallel arm. Include the prospective links in that multiplicity.
        let profile_repeats = parallel.values().copied().max().unwrap_or(0) + 3;
        for id in roads {
            let road = &self.roads[id];
            if road.n_lanes() > MAX_WET_LINK_LANES {
                return Err(WaterEditError::Limit);
            }
            spend_water_work(
                remaining,
                profile(road.length(), road.points().len(), road.n_lanes()).saturating_add(
                    (road.length().ceil() as usize)
                        .saturating_mul(profile_repeats)
                        .saturating_mul(INVALIDATIONS),
                ),
            )?;
        }
        let reserve_turns = |lanes: usize, work: &mut usize| {
            spend_water_work(
                work,
                lanes.saturating_mul(lanes).saturating_mul(INVALIDATIONS),
            )
        };
        for id in junctions {
            let mut lanes = added_lanes;
            for &road in &self.intersections[id].roads {
                spend_water_work(remaining, 1)?;
                lanes = lanes.saturating_add(self.roads[road].n_lanes());
            }
            let roundabout = self.intersections[id]
                .turn_policy
                .roundabout
                .map_or(0.0, |roundabout| roundabout.radius);
            if !roundabout.is_finite()
                || roundabout.abs() > super::MAX_WATER_CHUNKS_PER_AXIS as f32 * 512.0
            {
                return Err(WaterEditError::Limit);
            }
            let samples = (roundabout.abs() / 10.0).ceil() as usize + 1;
            spend_water_work(
                remaining,
                lanes
                    .saturating_mul(lanes)
                    .saturating_mul(samples)
                    .saturating_mul(INVALIDATIONS),
            )?;
        }
        // New ground endpoints and the two possible split junctions.
        reserve_turns(added_lanes.saturating_mul(2), remaining)?;
        reserve_turns(added_lanes.saturating_mul(2), remaining)?;
        work.check_profile_samples(profile_samples)?;
        Ok(profile_samples)
    }

    pub fn update_zone(&mut self, id: BuildingID, zone: Zone) -> Option<()> {
        let zone = zone.normalized()?;
        self.authorize_zone_change(id, &zone).ok()?;
        let b = self
            .buildings
            .get_mut(id)
            .filter(|building| building.kind != BuildingKind::SiteRemnant)?;
        if !Building::dry_footprint(&self.environment, &b.obb, Some(&zone)) {
            return None;
        }
        let current = b.zone.as_mut()?;
        if current.area != zone.area {
            self.electricity.pipe_building_changed(id);
        }
        *current = zone;
        queue_construction_cut(&mut self.pending_construction_cuts, &self.environment, b);
        self.subscribers.dispatch(UpdateType::Building, b);

        let z = b.zone.as_ref().unwrap();
        let trees = z.poly.clone();
        let toclean = self.spatial_map.query(&trees, ProjectFilter::LOT).collect();
        self.spatial_map.update(b);
        self.clear_construction_trees(&trees);
        self.clean_lots_inner(toclean);

        self.check_invariants();
        Some(())
    }

    pub fn build_special_building(
        &mut self,
        obb: &OBB,
        kind: BuildingKind,
        gen: BuildingGen,
        zone: Option<Zone>,
        connected_road: Option<RoadID>,
    ) -> Option<BuildingID> {
        let prepared = self
            .prepare_special_building(*obb, kind, gen, zone, connected_road)
            .ok()?;
        Some(self.commit_special_building(prepared))
    }

    /// Rank authorized replacement frontage by distance to a disconnected service building.
    pub(crate) fn service_retrofit_roads(
        &self,
        site: BuildingID,
        work: &mut usize,
    ) -> Result<Vec<RoadID>, WaterEditError> {
        const RADIUS: f32 = 50.0;
        let building = &self.buildings[site];
        let center = building.door_pos.xy();
        let circle = Circle {
            center,
            radius: RADIUS,
        };
        let candidates = self.spatial_map.query_retrofit_roads(circle, work)?;
        let mut roads = Vec::new();
        for id in candidates {
            let road = &self.roads[id];
            spend_water_work(work, road.points().len().saturating_add(1))?;
            if road.is_walking_path() {
                continue;
            }
            match self.authorize_frontage_with_work(id, &building.obb, None, Some(work)) {
                Ok(()) => {}
                Err(super::LandDenial::WorkLimit) => return Err(WaterEditError::Limit),
                Err(_) => continue,
            }
            roads.push((
                ordered_float::OrderedFloat(road.points().project_dist2(building.door_pos)),
                id,
            ));
        }
        roads.sort_unstable();
        Ok(roads.into_iter().map(|(_, road)| road).collect())
    }

    pub(crate) fn connect_service_frontage(&mut self, site: BuildingID, road: RoadID) {
        let building = &mut self.buildings[site];
        if building.connected_road == Some(road) {
            return;
        }
        assert!(building.connected_road.is_none());
        building.connected_road = Some(road);
        self.roads[road].connected_buildings.push(site);
        self.electricity.add_edge(site, road);
        self.water_services
            .building_changed(&self.environment, &self.roads, building);
        self.subscribers.dispatch(UpdateType::Building, building);
    }

    pub(crate) fn prepare_special_building(
        &self,
        obb: OBB,
        kind: BuildingKind,
        gen: BuildingGen,
        zone: Option<Zone>,
        connected_road: Option<RoadID>,
    ) -> Result<PreparedSpecialBuilding, crate::world_command::Rejection> {
        self.prepare_special_building_with_siting(obb, kind, gen, zone, connected_road, None)
    }

    pub(crate) fn prepare_special_building_with_siting(
        &self,
        obb: OBB,
        kind: BuildingKind,
        gen: BuildingGen,
        zone: Option<Zone>,
        connected_road: Option<RoadID>,
        siting: Option<super::WaterSitingProof>,
    ) -> Result<PreparedSpecialBuilding, crate::world_command::Rejection> {
        use crate::world_command::Rejection;
        let zone = zone
            .map(|zone| zone.normalized().ok_or(Rejection::InvalidZone))
            .transpose()?;
        if !Building::valid_footprint(&obb, gen) {
            return Err(Rejection::InvalidBuilding);
        }
        self.authorize_new_building(&obb, gen, zone.as_ref(), connected_road)?;
        if !Building::dry_footprint(&self.environment, &obb, zone.as_ref()) {
            return Err(Rejection::WetFootprint);
        }
        if let Some(siting) = siting {
            let result = siting
                .for_placement(self, kind, obb, connected_road)
                .ok_or(Rejection::WaterWorkLimit)?;
            if self.environment.strict_water_siting() {
                result.map_err(Rejection::WaterServiceSite)?;
            }
        } else {
            super::validate_water_service_placement(self, kind, obb, connected_road)
                .map_err(Rejection::WaterServiceSite)?;
        }
        if let Some(road) = connected_road {
            let road = self.roads.get(road).ok_or(Rejection::MissingReference)?;
            if road.is_walking_path() {
                return Err(Rejection::InvalidBuilding);
            }
        }
        let is_surface_lot = matches!(kind, BuildingKind::ParkingLot { .. });
        let overlap = if is_surface_lot {
            self.building_overlaps(obb.expand(-0.025))
        } else {
            self.building_overlaps(obb)
        };
        if overlap {
            return Err(Rejection::BuildingOverlap);
        }
        if self.surface_access_obstructed_by(obb) {
            return Err(Rejection::BusyConflict);
        }
        let building = Building::prepare(
            &self.environment,
            obb,
            kind,
            gen,
            zone,
            connected_road,
            None,
        )
        .ok_or(Rejection::InvalidBuilding)?;
        self.authorize_building_grade(obb, building.base_height())?;
        self.check_tram_building(building.record())?;
        Ok(PreparedSpecialBuilding {
            building,
            shape: obb,
            kind,
            cleared_lots: None,
            surface: None,
        })
    }

    pub(crate) fn prepare_parking_garage(
        &self,
        kind: super::building_parking::GarageKind,
        entrance: super::CurbAnchor,
        remaining: &mut usize,
    ) -> Result<
        (
            PreparedSpecialBuilding,
            super::building_parking::ParkingLayout,
        ),
        crate::world_command::Rejection,
    > {
        use super::building_parking::{garage_footprint, prepare_public_garage};
        use crate::world_command::Rejection;
        use geom::Shape;
        let charge = |remaining: &mut usize, work| {
            spend_water_work(remaining, work).map_err(|_| Rejection::WaterWorkLimit)
        };
        let road = self.get(entrance.road).ok_or(Rejection::MissingReference)?;
        // The garage forms have fixed pad, sweep and land-sampling dimensions.
        // Charge their fixed work and the variable road and overlap queries.
        charge(remaining, 4_096 + 8 * road.interfaced_points().len())?;
        let (shape, mouth) =
            garage_footprint(self, kind, entrance).ok_or(Rejection::InvalidBuilding)?;
        let filter = ProjectFilter::ROAD | ProjectFilter::INTER | ProjectFilter::BUILDING;
        for object in self.spatial_map.query(shape.bbox(), filter) {
            let work = match object {
                ProjectKind::Road(id) => self.roads.get(id).map_or(1, |road| road.points().len()),
                ProjectKind::Intersection(id) => self.intersections.get(id).map_or(1, |joint| {
                    128_usize.saturating_mul(joint.roads.len()).max(1)
                }),
                _ => 2,
            };
            charge(remaining, work)?;
        }
        if super::special_placement::placement_overlap(self, road, shape).is_some() {
            return Err(Rejection::BuildingOverlap);
        }
        let gen = BuildingGen::NoWalkway {
            door_pos: Vec2::ZERO,
        };
        let mut prepared = self.prepare_special_building(
            shape,
            BuildingKind::ParkingGarage(kind),
            gen,
            None,
            Some(entrance.road),
        )?;
        let outward = (shape.center() - mouth.xy()).normalize();
        let gate = mouth.xy() + outward * 1.0 + outward.perpendicular() * 4.0;
        let door = gate.z(self
            .environment
            .height(gate)
            .ok_or(Rejection::InvalidBuilding)?);
        prepared.building.set_garage_appearance(kind, door);
        self.check_tram_building(prepared.building.record())?;
        let parking = prepare_public_garage(self, kind, entrance, shape, door)
            .ok_or(Rejection::InvalidBuilding)?;
        Ok((prepared, parking))
    }

    #[cfg(test)]
    pub(crate) fn prepare_surface_lot(
        &self,
        draft: super::building_parking::SurfaceLotDraft,
        remaining: &mut usize,
    ) -> Result<
        (
            PreparedSpecialBuilding,
            super::building_parking::ParkingLayout,
            u64,
        ),
        crate::world_command::Rejection,
    > {
        self.prepare_surface_lot_placement(draft, false, remaining)
            .map(|(building, layout, quote, _)| (building, layout, quote))
    }

    /// Prepares a surface lot. One lot may cost `surface_lot_work_limit` to
    /// place; a load allows each lot more than that (`SURFACE_LOT_LOAD_WORK`)
    /// and what its neighbourhood costs besides, so a city of any size reloads
    /// however it grew around the lot. A lot over its work is rejected with
    /// `WaterWorkLimit`.
    pub(crate) fn prepare_surface_lot_placement(
        &self,
        draft: super::building_parking::SurfaceLotDraft,
        force: bool,
        remaining: &mut usize,
    ) -> Result<
        (
            PreparedSpecialBuilding,
            super::building_parking::ParkingLayout,
            u64,
            BTreeSet<BuildingID>,
        ),
        crate::world_command::Rejection,
    > {
        let mut lot_work = (*remaining).min(super::building_parking::surface_lot_work_limit(draft));
        let allowance = lot_work;
        let prepared = self.prepare_surface_lot_within(draft, force, &mut lot_work);
        *remaining -= allowance - lot_work;
        prepared
    }

    fn prepare_surface_lot_within(
        &self,
        draft: super::building_parking::SurfaceLotDraft,
        force: bool,
        remaining: &mut usize,
    ) -> Result<
        (
            PreparedSpecialBuilding,
            super::building_parking::ParkingLayout,
            u64,
            BTreeSet<BuildingID>,
        ),
        crate::world_command::Rejection,
    > {
        use super::building_parking::{
            lot_footprint, prepare_surface_layout_with_clearance, LotFault, MAX_WIDTH_BLOCKS,
        };
        use super::special_placement::PlacementError;
        use crate::world_command::Rejection;
        use common::saveload::{Bincode, Encoder};
        use geom::{Intersect, Shape};
        let charge = |remaining: &mut usize, work| {
            spend_water_work(remaining, work).map_err(|_| Rejection::WaterWorkLimit)
        };
        if !(2..=MAX_WIDTH_BLOCKS).contains(&draft.width_blocks) {
            return Err(Rejection::InvalidBuilding);
        }
        let primary = draft
            .mouths
            .iter()
            .flatten()
            .next()
            .ok_or(LotFault::Entrance)?
            .at;
        let road = self.get(primary.road).ok_or(Rejection::MissingReference)?;
        if let Some(at) = draft.frame.curb() {
            charge(
                remaining,
                self.get(at.road)
                    .ok_or(Rejection::MissingReference)?
                    .points()
                    .len(),
            )?;
        }
        let pad = lot_footprint(self, draft.frame, draft.width_blocks)
            .ok_or(Rejection::InvalidBuilding)?;
        self.spatial_map
            .reserve_construction_query(pad.shape.bbox(), remaining)
            .map_err(|_| Rejection::WaterWorkLimit)?;
        let filter = ProjectFilter::ROAD | ProjectFilter::INTER | ProjectFilter::BUILDING;
        for object in self.spatial_map.query(pad.shape.bbox(), filter) {
            let work = match object {
                ProjectKind::Road(id) => self.get(id).map_or(1, |road| road.points().len()),
                ProjectKind::Intersection(id) => {
                    self.get(id).map_or(1, |joint| 128 * joint.roads.len())
                }
                ProjectKind::Building(id) => {
                    if !force
                        && self.get(id).is_some_and(|building| {
                            matches!(building.kind, BuildingKind::ParkingLot { .. })
                                && self
                                    .surface_lot_footprint(id)
                                    .is_some_and(|placed| placed.same_paving(pad))
                        })
                    {
                        return Err(Rejection::StaleRoadQuote);
                    }
                    2
                }
                _ => 1,
            };
            charge(remaining, work)?;
        }
        let mut clearing = BTreeSet::new();
        let mut clear = |id| {
            if force {
                clearing.insert(id);
            }
            force
        };
        // Test the occupied blocks individually so an unpainted recess remains buildable.
        let mut validate = |shape: OBB| {
            self.spatial_map
                .reserve_construction_query(shape.bbox().expand(24.0), remaining)
                .map_err(|_| Rejection::WaterWorkLimit)?;
            let footprint = shape.expand(-0.025);
            match super::special_placement::infrastructure_overlap(self, road, footprint) {
                None => (),
                Some(PlacementError::IntersectionOverlap) => return Err(LotFault::Junction.into()),
                Some(_) => return Err(LotFault::Road.into()),
            }
            if self.service_apron_overlaps(&footprint) {
                return Err(Rejection::BuildingOverlap);
            }
            for id in self.building_overlaps_at(footprint) {
                if !clear(id) {
                    return Err(Rejection::BuildingOverlap);
                }
            }
            self.authorize_new_building(
                &shape,
                BuildingGen::NoWalkway {
                    door_pos: Vec2::ZERO,
                },
                None,
                Some(primary.road),
            )?;
            if self.surface_lot_count != 0
                && self.surface_access_blockers(shape).any(|id| !clear(id))
            {
                return Err(Rejection::BusyConflict);
            }
            Ok(())
        };
        let painted = draft.frame.painted_rows().is_some();
        if painted {
            for block in pad.blocks() {
                validate(block)?;
            }
        } else {
            validate(pad.shape)?;
        }
        let layout =
            prepare_surface_layout_with_clearance(self, draft, pad, None, &mut clear, remaining)?;
        charge(remaining, layout.surface_geometry_work())?;
        self.spatial_map
            .reserve_lot_query(pad.shape.bbox(), 8, 1, 0, remaining)
            .map_err(|_| Rejection::WaterWorkLimit)?;
        let kind = BuildingKind::ParkingLot {
            width_blocks: draft.width_blocks,
        };
        let mut building = Building::prepare(
            &self.environment,
            pad.shape,
            kind,
            BuildingGen::NoWalkway {
                door_pos: Vec2::ZERO,
            },
            None,
            Some(layout.anchor_road()),
            None,
        )
        .ok_or(Rejection::InvalidBuilding)?;
        let cleared: Vec<_> = self
            .spatial_map
            .query(pad.shape, ProjectFilter::LOT)
            .filter(|&project| {
                let ProjectKind::Lot(id) = project else {
                    return false;
                };
                !painted
                    || pad
                        .blocks()
                        .any(|block| block.expand(-0.025).intersects(&self.lots[id].shape))
            })
            .take(MAX_SURFACE_FRONTAGE + 1)
            .collect();
        if cleared.len() > MAX_SURFACE_FRONTAGE {
            return Err(Rejection::WaterWorkLimit);
        }
        building.set_lot_appearance(pad, layout.door(), &layout.surface_stalls());
        self.check_tram_building(building.record())?;
        let prepared = PreparedSpecialBuilding {
            building,
            shape: pad.shape,
            kind,
            cleared_lots: Some(cleared),
            surface: Some(layout.surface_geometry(pad)),
        };
        let material = Bincode::encode(&layout).map_err(|_| Rejection::InvalidBuilding)?;
        let quote = common::hash_u64((
            material,
            draft.cost().inner(),
            self.environment.water_revision(),
        ));
        Ok((prepared, layout, quote, clearing))
    }

    fn insert_building(&mut self, building: PreparedBuilding) -> BuildingID {
        let frontage = building.connected_road();
        let id = building.insert(
            self.buildings.edit([]),
            &mut self.spatial_map,
            &mut self.electricity,
            self.roads.edit(frontage),
        );
        self.buildings.record_inserted(id);
        id
    }

    pub(crate) fn commit_special_building(
        &mut self,
        prepared: PreparedSpecialBuilding,
    ) -> BuildingID {
        self.place_special_building(prepared, None)
    }

    pub(crate) fn commit_building_move(
        &mut self,
        source: PreparedBuildingRemoval,
        target: PreparedSpecialBuilding,
    ) -> BuildingID {
        self.place_special_building(target, Some(source.0))
    }

    fn place_special_building(
        &mut self,
        prepared: PreparedSpecialBuilding,
        moving: Option<BuildingID>,
    ) -> BuildingID {
        let PreparedSpecialBuilding {
            building,
            shape,
            kind,
            cleared_lots,
            surface,
        } = prepared;
        let id = if let Some(id) = moving {
            let previous = &self.buildings[id];
            queue_construction_cut(
                &mut self.pending_construction_cuts,
                &self.environment,
                previous,
            );
            self.subscribers.dispatch(UpdateType::Building, previous);
            let old_road = previous.connected_road;
            let new_road = building.connected_road();
            if old_road != new_road {
                self.electricity.remove_object(id);
                self.electricity.add_object(id);
                if let Some(road) = old_road {
                    self.roads[road]
                        .connected_buildings
                        .retain(|&site| site != id);
                }
                if let Some(road) = new_road {
                    self.roads[road].connected_buildings.push(id);
                    self.electricity.add_edge(id, road);
                }
            }
            self.buildings[id] = building.at_id(id);
            self.spatial_map.update(&self.buildings[id]);
            id
        } else {
            self.insert_building(building)
        };
        self.index_fire_candidate(id);
        let cleared_lots = cleared_lots
            .unwrap_or_else(|| self.spatial_map.query(shape, ProjectFilter::LOT).collect());
        if matches!(kind, BuildingKind::ParkingLot { .. }) {
            self.record_surface_site(id);
            self.surface_lot_count += 1;
            self.surface_lots.insert(id);
            let mut parcels: Vec<_> = cleared_lots
                .iter()
                .filter_map(|project| {
                    let ProjectKind::Lot(id) = *project else {
                        return None;
                    };
                    let lot = &self.lots[id];
                    Some((
                        id,
                        LotOrigin {
                            parent_road: lot.parent,
                            shape: lot.shape,
                            growable: false,
                        },
                    ))
                })
                .collect();
            parcels.sort_unstable_by_key(|&(id, _)| id);
            parcels.truncate(MAX_SURFACE_FRONTAGE);
            if !parcels.is_empty() {
                self.surface_lots.origins.insert(
                    id,
                    SurfaceFrontageOrigins(parcels.into_iter().map(|(_, origin)| origin).collect()),
                );
            }
        }
        self.clean_lots_inner(cleared_lots);
        if let Some(surface) = surface {
            self.install_surface_stalls(id, &surface.stalls);
            for block in surface.pad.blocks() {
                self.clear_construction_trees(block);
            }
            self.install_surface_geometry(id, surface);
        } else {
            self.clear_construction_trees(shape.expand(10.0));
            queue_construction_cut(
                &mut self.pending_construction_cuts,
                &self.environment,
                &self.buildings[id],
            );
        }
        self.water_services
            .building_changed(&self.environment, &self.roads, &self.buildings[id]);
        self.subscribers
            .dispatch(UpdateType::Building, &self.buildings[id]);

        if kind == BuildingKind::ExternalTrading {
            self.record_train_station(id);
            self.external_train_stations.push(id);
        }

        self.check_invariants();
        id
    }

    pub fn build_house(&mut self, lot_id: LotID) -> Option<BuildingID> {
        info!("build house on {:?}", lot_id);
        self.build_on_lot(lot_id, BuildingKind::House, BuildingGen::House, false)
    }

    pub fn place_growable(&mut self, lot_id: LotID, kind: BuildingKind) -> Option<BuildingID> {
        if kind.is_mixed_growable() {
            return None;
        }
        let gen = match kind {
            BuildingKind::House => BuildingGen::House,
            BuildingKind::GoodsCompany(company) => {
                let proto = prototypes::try_prototype(GrowableCompanyID::from(company))?;
                if !proto.growable {
                    return None;
                }
                proto.base.bgen
            }
            _ => return None,
        };
        let lot = self.get(lot_id)?;
        lot.check_growable_footprint(self, gen).ok()?;
        let prepared = self.prepare_checked_growable(lot, kind, gen, None).ok()?;
        self.commit_prepared_growable(prepared).ok()
    }

    fn construction_grade_revision(&self) -> (u64, u64, u64) {
        (
            self.environment.base_revision,
            self.environment.water_revision(),
            self.construction_cut_revision,
        )
    }

    fn growable_attachment(&self, lot: &Lot) -> Result<Vec3, GrowableLotError> {
        let road = self.get(lot.parent).ok_or(GrowableLotError::MissingRoad)?;
        let front = (lot.shape.corners[0] + lot.shape.corners[1]) * 0.5;
        Ok(road.points.project_2d(front))
    }

    /// The caller supplies a checked footprint. Commit validates live fit again.
    pub(crate) fn prepare_checked_growable(
        &self,
        lot: &Lot,
        kind: BuildingKind,
        generator: BuildingGen,
        appearance: Option<PreparedGrowableAppearance>,
    ) -> Result<PreparedGrowable, GrowableLotError> {
        let attachment = self.growable_attachment(lot)?;
        if self.surface_access_obstructed_by(lot.shape) {
            return Err(GrowableLotError::Obstructed);
        }

        self.authorize_new_building(&lot.shape, generator, None, Some(lot.parent))
            .map_err(GrowableLotError::LandDenied)?;
        let building = Building::prepare(
            &self.environment,
            lot.shape,
            kind,
            generator,
            None,
            Some(lot.parent),
            appearance,
        )
        .ok_or(GrowableLotError::InfeasibleGrade)?;
        self.authorize_building_grade(lot.shape, building.base_height())
            .map_err(GrowableLotError::LandDenied)?;
        self.check_tram_building(building.record())
            .map_err(|_| GrowableLotError::Obstructed)?;
        Ok(PreparedGrowable {
            lot: lot.id,
            frontage: lot.parent,
            shape: lot.shape,
            generator,
            attachment,
            map_identity: self.identity(),
            grade_revision: self.construction_grade_revision(),
            building,
        })
    }

    pub(crate) fn commit_prepared_growable(
        &mut self,
        prepared: PreparedGrowable,
    ) -> Result<BuildingID, GrowableLotError> {
        let lot = self.get(prepared.lot).ok_or(GrowableLotError::MissingLot)?;
        if self.identity() != prepared.map_identity
            || lot.parent != prepared.frontage
            || lot.shape.corners != prepared.shape.corners
            || self.growable_attachment(lot)? != prepared.attachment
        {
            return Err(GrowableLotError::MissingRoad);
        }
        if self.surface_access_obstructed_by(lot.shape) {
            return Err(GrowableLotError::Obstructed);
        }
        lot.check_growable_footprint(self, prepared.generator)?;
        self.authorize_new_building(&lot.shape, prepared.generator, None, Some(lot.parent))
            .map_err(GrowableLotError::LandDenied)?;
        self.authorize_building_grade(lot.shape, prepared.building.base_height())
            .map_err(GrowableLotError::LandDenied)?;
        if self.construction_grade_revision() != prepared.grade_revision {
            return Err(GrowableLotError::InfeasibleGrade);
        }

        let id = self.insert_building(prepared.building);
        self.consume_building_lot(prepared.lot, id, true);
        // Older maps can contain overlapping lots. Consume those replaced by this footprint.
        self.clean_lots_inner(
            self.spatial_map
                .query(prepared.shape, ProjectFilter::LOT)
                .collect(),
        );
        Ok(id)
    }

    /// Apply checked appearance and level changes without moving either role or the frontage.
    /// The simulation's upgrade commit owns the corresponding capacity and job changes.
    pub(crate) fn update_growable_appearance(
        &mut self,
        id: BuildingID,
        appearance: PreparedGrowableAppearance,
    ) -> bool {
        if self
            .authorize_land_effects(super::PreparedEffects::Building(id))
            .is_err()
        {
            return false;
        }
        let Some(building) = self.buildings.get_mut(id) else {
            return false;
        };
        let Some(previous) = building.development.as_ref() else {
            return false;
        };
        let next = &appearance.development;
        if appearance.base_z != building.height
            || appearance.door != building.door_pos
            || !appearance.is_valid(&building.obb)
            || next.frozen_shell != previous.frozen_shell
            || next.zone != previous.zone
            || next.site != previous.site
            || next.business != previous.business
            || next.home.is_some() != previous.home.is_some()
            || next.level != previous.level.saturating_add(1)
            || next.level > 5
            || next.floors < previous.floors
            || next.roof_z < previous.roof_z
            || next.planned_jobs < previous.planned_jobs
            || next.approved_value_band < previous.approved_value_band
        {
            return false;
        }
        building.mesh = appearance.mesh;
        building.development = Some(appearance.development);
        self.subscribers.dispatch(UpdateType::Building, building);
        true
    }

    pub(crate) fn set_growable_business_state(
        &mut self,
        id: BuildingID,
        state: GrowableBusinessState,
    ) {
        let Some(building) = self.buildings.get_mut(id) else {
            return;
        };
        if let Some(business) = building
            .development
            .as_mut()
            .and_then(|site| site.business.as_mut())
        {
            if *business != state {
                *business = state;
                self.subscribers.dispatch(UpdateType::Building, building);
            }
        }
    }

    pub(crate) fn mark_growable_abandoned(&mut self, id: BuildingID, elapsed_tick: u64) -> bool {
        let Some(building) = self.buildings.get_mut(id) else {
            return false;
        };
        let Some(site) = building
            .development
            .as_mut()
            .filter(|site| site.site == GrowableSiteState::Active)
        else {
            return false;
        };
        site.site = GrowableSiteState::Abandoned {
            since_elapsed_tick: elapsed_tick,
        };
        self.subscribers.dispatch(UpdateType::Building, building);
        true
    }

    /// Returns the lot origin of a growable. Player builds record an origin for demolition too.
    pub fn lot_origin(&self, building: BuildingID) -> Option<&LotOrigin> {
        self.lot_origins
            .get(&building)
            .filter(|origin| origin.growable)
    }

    pub(crate) fn scale_house_mesh(&mut self, id: BuildingID, previous_level: u8, level: u8) {
        let building = &mut self.buildings[id];
        let base = building.height;
        let height_scale = 1.25_f32.powi(i32::from(level) - i32::from(previous_level));
        // The last face is the saved walkway to the road-facing edge.
        let exterior_len = building.mesh.faces.len().saturating_sub(1);
        for (face, _) in &mut building.mesh.faces[..exterior_len] {
            for vertex in face {
                vertex.z = base + (vertex.z - base) * height_scale;
            }
        }
        queue_construction_cut(
            &mut self.pending_construction_cuts,
            &self.environment,
            building,
        );
        self.subscribers.dispatch(UpdateType::Building, building);
    }

    fn build_on_lot(
        &mut self,
        lot_id: LotID,
        kind: BuildingKind,
        gen: BuildingGen,
        growable: bool,
    ) -> Option<BuildingID> {
        let lot = self.lots.get(lot_id)?;
        if self.service_apron_overlaps(&lot.shape) {
            return None;
        }
        self.authorize_new_building(&lot.shape, gen, None, Some(lot.parent))
            .ok()?;
        let road = self.roads.get(lot.parent)?;
        if !Lot::allows_frontage(self, road)
            || !Lot::has_dry_frontage(&self.environment, road, &lot.shape)
        {
            return None;
        }
        if !Building::valid_footprint(&lot.shape, gen)
            || !Building::dry_footprint(&self.environment, &lot.shape, None)
        {
            return None;
        }
        let building = Building::prepare(
            &self.environment,
            lot.shape,
            kind,
            gen,
            None,
            Some(lot.parent),
            None,
        )?;
        self.authorize_building_grade(lot.shape, building.base_height())
            .ok()?;
        self.check_tram_building(building.record()).ok()?;
        let id = self.insert_building(building);

        self.consume_building_lot(lot_id, id, growable);
        Some(id)
    }

    fn consume_building_lot(&mut self, lot_id: LotID, id: BuildingID, growable: bool) {
        self.index_fire_candidate(id);
        let lot = self
            .remove_lot_record(lot_id)
            .expect("building lot still exists");
        self.subscribers.dispatch(UpdateType::Road, &lot);
        self.spatial_map.remove(lot_id);
        queue_construction_cut(
            &mut self.pending_construction_cuts,
            &self.environment,
            &self.buildings[id],
        );
        self.water_services
            .building_changed(&self.environment, &self.roads, &self.buildings[id]);
        self.subscribers
            .dispatch(UpdateType::Building, &self.buildings[id]);
        if let Some(journal) = &mut self.construction_journal {
            journal
                .origins
                .entry(id)
                .or_insert_with(|| self.lot_origins.get(&id).copied());
        }
        self.lot_origins.insert(
            id,
            LotOrigin {
                parent_road: lot.parent,
                shape: lot.shape,
                growable,
            },
        );
        self.check_invariants();
    }

    pub fn remove_road(&mut self, road_id: RoadID) -> Option<Road> {
        info!("remove_road {:?}", road_id);

        self.try_remove_road(road_id).ok()
    }

    pub(crate) fn prepare_remove_road(&self, road_id: RoadID) -> Result<(), ConnectionError> {
        self.stage_remove_road(road_id, &mut WaterTopologyWork::new())
            .map(|_| ())
    }

    pub(crate) fn stage_remove_road(
        &self,
        road_id: RoadID,
        work: &mut WaterTopologyWork,
    ) -> Result<super::TramEditEffects, ConnectionError> {
        let road = self.get(road_id).ok_or(ConnectionError::InvalidEndpoint)?;
        if !road.is_walking_path() {
            self.check_junction_topology_edit(road.src)?;
            self.check_junction_topology_edit(road.dst)?;
        }
        if self.environment.strict_water_siting()
            || self.land_ownership.is_tiled()
            || self.beside_working_ring(road.src)
            || self.beside_working_ring(road.dst)
            || self.junction_has_tram(road.src)
            || self.junction_has_tram(road.dst)
        {
            return super::prepare_road_removal(self, road_id, &mut work.geometry());
        }
        Ok(super::TramEditEffects::default())
    }

    pub(crate) fn try_remove_road(&mut self, road_id: RoadID) -> Result<Road, ConnectionError> {
        self.prepare_remove_road(road_id)?;
        let removed = self
            .remove_road_inner(road_id)
            .expect("road preflight checked reference");
        self.check_invariants();
        Ok(removed)
    }

    pub fn subscribe(&self, filter: UpdateType) -> MapSubscriber {
        self.subscribers.subscribe(filter)
    }

    pub(super) fn clear_authored_vacant_lots(&mut self) {
        self.clean_lots_inner(self.lots.keys().map(ProjectKind::Lot).collect());
    }

    pub(super) fn road_lot_ids(&self, road: RoadID) -> Vec<LotID> {
        self.road_lots(road).collect()
    }

    /// The lots removed with this road, in lot ID order.
    pub fn road_lots(&self, road: RoadID) -> impl Iterator<Item = LotID> + '_ {
        self.lots_by_road.get(&road).into_iter().flatten().copied()
    }

    pub(super) fn road_lot_count(&self, road: RoadID) -> usize {
        self.lots_by_road.get(&road).map_or(0, BTreeSet::len)
    }

    pub(super) fn track_road_lot(&mut self, road: RoadID, id: LotID) {
        self.lots_by_road.entry(road).or_default().insert(id);
    }

    fn untrack_road_lot(&mut self, road: RoadID, id: LotID) {
        if let Some(lots) = self.lots_by_road.get_mut(&road) {
            lots.remove(&id);
            if lots.is_empty() {
                self.lots_by_road.remove(&road);
            }
        }
    }

    pub(crate) fn reparent_lot(&mut self, id: LotID, road: RoadID) {
        let previous = self.lots[id].parent;
        self.lots[id].parent = road;
        self.untrack_road_lot(previous, id);
        self.track_road_lot(road, id);
    }

    pub(super) fn remove_lot_record(&mut self, id: LotID) -> Option<Lot> {
        let lot = self.lots.remove(id)?;
        self.untrack_road_lot(lot.parent, id);
        Some(lot)
    }

    fn clean_lots_inner(&mut self, mut to_clean: Vec<ProjectKind>) {
        // Slot reuse depends on removal order, but the spatial index is rebuilt on load.
        to_clean.sort_unstable();
        for id in to_clean {
            if let ProjectKind::Lot(id) = id {
                self.spatial_map.remove(id);
                self.subscribers.dispatch(UpdateType::Road, &self.lots[id]);

                unwrap_contlog!(
                    &self.remove_lot_record(id),
                    "Lot was present in spatial map but not in Lots struct"
                );
            }
        }
    }

    fn clean_reassigned_lots(&mut self, lots: Vec<LotID>) {
        self.spatial_map.remove_lots(lots.iter().copied());
        // Keep the original subscriber and slot-reuse order.
        for id in lots {
            self.subscribers.dispatch(UpdateType::Road, &self.lots[id]);
            self.remove_lot_record(id);
        }
    }

    fn set_no_frontage(&mut self, id: RoadID, blocked: bool) -> bool {
        if let Some(journal) = &mut self.construction_journal {
            journal
                .no_frontage
                .entry(id)
                .or_insert_with(|| self.no_frontage.get(&id).map(|_| ()));
        }
        if blocked {
            self.no_frontage.insert(id)
        } else {
            self.no_frontage.remove(&id)
        }
    }

    fn remove_road_inner(&mut self, road_id: RoadID) -> Option<Road> {
        let road = self.remove_raw_road(road_id)?;
        self.set_no_frontage(road_id, false);
        queue_construction_cut(
            &mut self.pending_construction_cuts,
            &self.environment,
            &road,
        );
        self.subscribers.dispatch(UpdateType::Road, &road);

        for (id, _) in road.lanes_iter() {
            self.parking.remove_spots(id);
        }

        let lots = self
            .road_lot_ids(road_id)
            .into_iter()
            .map(ProjectKind::Lot)
            .collect();
        self.clean_lots_inner(lots);

        self.invalidate(road.src);
        self.invalidate(road.dst);

        for &building_id in &road.connected_buildings {
            let building = &mut self.buildings[building_id];
            building.connected_road = None;
            self.orphaned_buildings.insert(building_id);
            self.electricity.pipe_building_changed(building_id);
            if let Some(disconnected) = &mut self.disconnected_homes {
                if building.has_residential_use() {
                    disconnected
                        .insert(building_id, Some(home_search_cell(building.door_pos.xy())));
                }
            }
            self.water_services
                .building_changed(&self.environment, &self.roads, building);
        }

        Some(road)
    }

    pub fn lot_layout(&self) -> LotLayout {
        self.lot_layout
    }

    /// Sizes later lots with `layout`. A change replaces the empty lots of every road with
    /// frontage, built or not. Buildings, their lot origins and zoning paint stay unchanged.
    ///
    /// Roads regenerate in `RoadID` order rather than build order, so contested corners
    /// can resolve differently and switching back does not restore the previous lots.
    /// It all happens within the command: about 50 ms for the ~1000 roads of the Lesce
    /// import in a release build, a one-off hitch for an occasional settings change.
    pub fn set_lot_layout(&mut self, layout: LotLayout) {
        if self.lot_layout == layout || self.land_ownership.is_tiled() {
            return;
        }
        info!("set_lot_layout {:?}", layout);
        self.lot_layout = layout;

        // Besides roads holding lots or built lots, take every street on the ground: it
        // can be left without lots when no size it drew fitted, or when a neighbour's lots
        // took its frontage. Roads the importer left without lots keep none.
        let street = |road: &Road| {
            (self.environment.strict_water_siting() || !road.elevated_span())
                && Lot::allows_frontage(self, road)
                && road.lanes_iter().any(|(_, kind)| kind == LaneKind::Driving)
        };
        let mut frontage: BTreeSet<RoadID> = self.lots.values().map(|lot| lot.parent).collect();
        frontage.extend(self.lot_origins.values().map(|origin| origin.parent_road));
        frontage.extend(
            self.roads
                .values()
                .filter(|road| street(road))
                .map(|road| road.id),
        );
        frontage.retain(|&road| self.roads.contains_key(road) && !self.no_frontage.contains(&road));

        let empty = self.lots.keys().map(ProjectKind::Lot).collect();
        let before: Vec<AABB> = self.lots.values().map(|lot| lot.shape.bbox()).collect();
        self.clean_lots_inner(empty);
        for road in frontage {
            Lot::generate_along_road(self, road);
        }
        self.check_invariants();

        // Render-only: the replaced lots' plates must be rebuilt. The union of
        // the old and new lot footprints covers every changed parcel.
        let after: Vec<AABB> = self.lots.values().map(|lot| lot.shape.bbox()).collect();
        let chunks = super::change_detection::chunks_covering(before.into_iter().chain(after));
        self.subscribers
            .dispatch_chunks(UpdateType::Yard, chunks.into_iter());
    }

    pub fn set_lot_kind(&mut self, lot: LotID, kind: LotKind) {
        if self
            .authorize_land_effects(super::PreparedEffects::Lot(lot))
            .is_err()
        {
            return;
        }
        match self.lots.get_mut(lot) {
            Some(lot) => {
                lot.kind = kind;
                self.subscribers.dispatch(UpdateType::Road, lot);
            }
            None => log::warn!("trying to set kind of non-existing lot {:?}", lot),
        }
    }

    pub(crate) fn terraform(
        &mut self,
        tick: Tick,
        kind: TerraformKind,
        center: Vec2,
        radius: f32,
        amount: f32,
        level: f32,
        slope: Option<(Vec3, Vec3)>,
    ) {
        let modified = self
            .environment
            .terraform(tick, kind, center, radius, amount, level, slope);

        for id in modified {
            self.subscribers.dispatch_chunk(UpdateType::Terrain, id);
        }
    }

    // Private mutating

    pub(super) fn insert_lane(&mut self, mut lane: Lane) -> LaneID {
        let is_tram = lane.kind.is_tram();
        let id = self.lanes.insert_with_key(|id| {
            lane.id = id;
            lane
        });
        if is_tram {
            self.tram_lanes.insert(id);
        }
        id
    }

    pub(super) fn remove_lane(&mut self, id: LaneID) {
        if self
            .lanes
            .remove(id)
            .is_some_and(|lane| lane.kind.is_tram())
        {
            self.tram_lanes.remove(&id);
        }
    }

    // History applies lane records in bulk and may replace the kind at an existing ID.
    pub(crate) fn sync_tram_lane(&mut self, id: LaneID) {
        if self.lanes.get(id).is_some_and(|lane| lane.kind.is_tram()) {
            self.tram_lanes.insert(id);
        } else {
            self.tram_lanes.remove(&id);
        }
    }

    pub(crate) fn directed_route_revision(&self) -> (u64, u64) {
        (
            self.walking_topology_generation,
            self.driving_policy_generation,
        )
    }

    /// Marks a bulk topology replacement whose individual edits were not tracked.
    pub(super) fn lane_topology_changed(&mut self) {
        self.invalidate_lane_routes();
        self.record_walking_edit(|edits| {
            *edits = WalkingEdits {
                reset: true,
                ..WalkingEdits::default()
            };
        });
    }

    fn invalidate_lane_routes(&mut self) {
        self.walking_topology_generation += 1;
        self.driving_reachability.take();
        self.tram_routes.take();
        self.walking_routes.take();
        self.lane_scoring = None;
    }

    pub(crate) fn walking_edit_revision(&self) -> u64 {
        self.walking_edit_revision
    }

    pub(crate) fn watch_walking_edits(&self) -> Arc<Mutex<WalkingEdits>> {
        let inbox = Arc::new(Mutex::new(WalkingEdits::default()));
        let mut watchers = self.walking_watchers.lock().unwrap();
        watchers.retain(|watcher| watcher.strong_count() != 0);
        watchers.push(Arc::downgrade(&inbox));
        inbox
    }

    fn record_walking_edit(&mut self, change: impl Fn(&mut WalkingEdits)) {
        self.walking_edit_revision += 1;
        self.walking_watchers.get_mut().unwrap().retain(|watcher| {
            let Some(inbox) = watcher.upgrade() else {
                return false;
            };
            change(&mut inbox.lock().unwrap());
            true
        });
    }

    /// Records changes to the candidate geometry for door searches. Removed
    /// walking lanes are recorded separately before their road is discarded.
    pub(super) fn note_walking_road(&mut self, road: RoadID) {
        if self.roads[road]
            .lanes_iter()
            .any(|(_, kind)| kind == LaneKind::Walking)
        {
            self.record_walking_edit(|edits| {
                edits.roads.insert(road);
            });
        }
    }

    pub(super) fn walking_turns(&mut self, id: IntersectionID) -> Option<Vec<TurnID>> {
        if self.walking_watchers.get_mut().unwrap().is_empty() {
            return None;
        }
        Some(walking_turn_ids(&self.intersections[id]).collect())
    }

    pub(super) fn note_walking_turns(&mut self, id: IntersectionID, before: Option<Vec<TurnID>>) {
        let Some(before) = before else {
            return;
        };
        let after: Vec<_> = walking_turn_ids(&self.intersections[id]).collect();
        if before == after {
            return;
        }
        self.record_walking_edit(|edits| {
            let removed = before
                .iter()
                .filter(|turn| after.binary_search(turn).is_err());
            let added = after
                .iter()
                .filter(|turn| before.binary_search(turn).is_err());
            edits
                .lanes
                .extend(removed.chain(added).flat_map(|edge| [edge.src, edge.dst]));
        });
    }

    pub(crate) fn driving_graph_changed(&mut self) {
        self.driving_policy_generation += 1;
        self.driving_reachability.take();
        self.tram_routes.take();
    }

    fn rebuild_tram_conflicts(&mut self, id: IntersectionID) {
        self.intersections[id].tram_conflicts = if self.junction_has_tram(id) {
            let junction = &self.intersections[id];
            let mut work = super::MAX_WATER_BATCH_WORK;
            let turns: Vec<_> = junction.turns().collect();
            super::turn_policy::tram_conflicts(
                junction,
                &self.lanes,
                &self.roads,
                &turns,
                &mut work,
            )
            .inspect_err(|error| {
                log::error!("Could not derive tram conflicts at {id:?}: {error:?}")
            })
            .ok()
        } else {
            None
        };
    }

    pub(super) fn refresh_junction_paths(&mut self, id: IntersectionID, update_signals: bool) {
        let walking = self.walking_turns(id);
        if self.garbage_access_tracking {
            self.changed_garbage_access
                .insert(AccessDependency::Junction(id));
        }
        self.intersections[id].update_turns(&self.lanes, &self.roads);
        if self.junction_has_tram(id) {
            self.intersections[id].apply_turn_mask(self.junction_rules.get(&id));
        }
        self.rebuild_tram_conflicts(id);
        if self.intersections[id].roundabout_geometry().is_some() {
            let mut work = WaterTopologyWork::new();
            if super::check_roundabout_rail(
                self,
                &self.intersections[id],
                &mut work.geometry(),
                |_| true,
            )
            .is_err()
            {
                self.intersections[id].use_stock_turns(&self.lanes, &self.roads);
            }
        }
        let junction = &self.intersections[id];
        if update_signals || junction.is_roundabout() {
            let lanes = junction
                .roads
                .iter()
                .flat_map(|&road| self.roads[road].lanes_iter().map(|(id, _)| id));
            junction.update_traffic_control(self.lanes.edit(lanes), &self.roads);
        }
        if junction.roundabout_geometry().is_some() {
            self.roundabouts.insert(id);
        } else {
            self.roundabouts.remove(&id);
        }
        self.note_walking_turns(id, walking);
    }

    pub(crate) fn refresh_driving_road(&mut self, id: RoadID) {
        self.driving_graph_changed();
        self.flag_garbage_road(id);
        self.lane_scoring = None;
        let road = &self.roads[id];
        self.subscribers.dispatch(UpdateType::Road, road);
        for endpoint in [road.src, road.dst] {
            self.refresh_junction_paths(endpoint, true);
            let junction = &mut self.intersections[endpoint];
            junction.apply_turn_mask(self.junction_rules.get(&endpoint));
            self.subscribers.dispatch(UpdateType::Road, junction);
        }
    }

    /// Rewrites the parking and sidewalk lanes of `id` in place. The traffic lanes keep their keys,
    /// so routes and junction rules that name them stay valid. The carriageway, both junctions and
    /// the road's frontage are rebuilt for the new width.
    pub(super) fn install_curb_lanes(&mut self, id: RoadID, edit: super::road_edit::CurbEdit) {
        use super::road_edit::CurbLane;

        let super::road_edit::CurbEdit {
            width,
            remove,
            lanes,
            frontage_work,
        } = edit;
        for lane in remove {
            match self.lanes[lane].kind {
                LaneKind::Parking => self.parking.remove_spots(lane),
                LaneKind::Walking => self.record_walking_edit(|edits| {
                    edits.lanes.insert(lane);
                }),
                _ => (),
            }
            self.remove_lane(lane);
        }
        let mut keys = Vec::with_capacity(lanes.len());
        for (direction, placement) in lanes {
            let (lane, kind) = match placement {
                CurbLane::Retain {
                    id,
                    kind,
                    offset,
                    speed,
                } => {
                    let lane = &mut self.lanes[id];
                    lane.dist_from_bottom = offset;
                    lane.speed_limit = speed;
                    (id, kind)
                }
                CurbLane::Add(lane) => {
                    let kind = lane.kind;
                    (self.insert_lane(lane), kind)
                }
            };
            keys.push((lane, kind, direction));
        }
        let road = &mut self.roads[id];
        let had_tram = road.lanes_iter().any(|(_, k)| k.is_tram());
        let has_tram = keys.iter().any(|(_, k, _)| k.is_tram());
        self.tram_road_count = self.tram_road_count + usize::from(has_tram) - usize::from(had_tram);
        road.width = width;
        road.install_lane_keys(keys);
        let (src, dst) = (road.src, road.dst);
        self.spatial_map.update(&self.roads[id]);
        self.invalidate(src);
        self.invalidate(dst);
        self.spatial_map.update(&self.roads[id]);
        self.refresh_driving_road(id);
        Lot::remove_intersecting_lots(self, id);

        // Lots sit a fixed distance from the road edge and only on sides with a sidewalk, so the
        // empty ones are laid out again for the new width.
        let lots = self.road_lot_ids(id);
        self.clean_reassigned_lots(lots);
        if self.land_ownership.is_tiled() {
            let mut work = frontage_work;
            self.generate_land_frontage(id, &mut work)
                .expect("prepared curb edit reserved its frontage");
        } else {
            Lot::generate_along_road(self, id);
        }
        self.check_invariants();
    }

    pub(crate) fn add_intersection(&mut self, pos: Vec3) -> IntersectionID {
        let id = Intersection::make(self.intersections.edit([]), &mut self.spatial_map, pos);
        self.intersections.record_inserted(id);
        queue_construction_cut(
            &mut self.pending_construction_cuts,
            &self.environment,
            &self.intersections[id],
        );
        self.subscribers
            .dispatch(UpdateType::Building, &self.intersections[id]);
        self.electricity.add_object(id);
        id
    }

    pub(crate) fn finalize_import(&mut self, junctions: &[IntersectionID], roads: &[RoadID]) {
        self.import_lane_reserve = true;
        self.count_tram_roads();
        self.lane_topology_changed();
        for &id in junctions {
            let junction = &mut self.intersections[id];
            let roads = self.roads.edit(junction.roads.iter().copied());
            junction.update_interface_radius(roads);
        }
        for &id in roads {
            self.flag_garbage_road(id);
            let road = &mut self.roads[id];
            super::reserve_import_lane(road);
            let lanes = self.lanes.edit(road.lanes_iter().map(|(id, _)| id));
            road.update_lanes(lanes, &mut self.parking, &self.environment);
            queue_construction_cut(&mut self.pending_construction_cuts, &self.environment, road);
            self.subscribers.dispatch(UpdateType::Road, road);
        }
        for &id in junctions {
            self.refresh_junction_paths(id, true);
            let junction = &self.intersections[id];
            self.spatial_map.update(junction);
            self.spatial_map.set_additional_occupancy(
                junction.id.into(),
                super::junction_support_bounds(junction, &self.roads),
            );
            queue_construction_cut(
                &mut self.pending_construction_cuts,
                &self.environment,
                junction,
            );
            self.subscribers.dispatch(UpdateType::Road, junction);
        }
    }

    pub(super) fn invalidate(&mut self, id: IntersectionID) {
        info!("invalidate {:?}", id);

        if !self.intersections.contains_key(id) {
            return;
        }
        // Master's fine-grained invalidation: a bulk walking reset would force
        // every cached home door to rescan on the next demand sample, and the
        // fine-grained walk edits recorded with the connection cover the change.
        self.invalidate_lane_routes();
        self.changed_service_roads.extend(
            self.intersections[id]
                .roads
                .iter()
                .copied()
                .filter(|road| self.service_frontages.contains_key(road)),
        );
        let inter = &mut self.intersections[id];
        queue_construction_cut(
            &mut self.pending_construction_cuts,
            &self.environment,
            inter,
        );
        self.subscribers.dispatch(UpdateType::Road, inter);

        if inter.roads.is_empty() {
            self.remove_intersection_inner(id);
            return;
        }

        if !self.import_lane_reserve {
            self.invalidate_legacy(id);
            return;
        }
        self.invalidate_imported(id);
    }

    fn invalidate_legacy(&mut self, id: IntersectionID) {
        let inter = &mut self.intersections[id];
        let roads = self.roads.edit(inter.roads.iter().copied());
        inter.update_interface_radius(roads);

        let changed_roundabout = inter.is_roundabout() || self.roundabouts.contains(&id);
        let mut nearby_junctions = BTreeSet::new();
        for x in inter.roads.clone() {
            self.flag_garbage_road(x);
            let road = unwrap_contlog!(
                self.roads.get(x),
                "intersection has unexisting road in list"
            );
            queue_construction_cut(&mut self.pending_construction_cuts, &self.environment, road);
            self.subscribers.dispatch(UpdateType::Road, road);

            let oend_id = unwrap_cont!(road.other_end(id));

            let other_end = unwrap_contlog!(
                self.intersections.get_mut(oend_id),
                "road is connected to unexisting intersection"
            );
            queue_construction_cut(
                &mut self.pending_construction_cuts,
                &self.environment,
                other_end,
            );
            let roads = self.roads.edit(other_end.roads.iter().copied());
            other_end.update_interface_radius(roads);
            queue_construction_cut(
                &mut self.pending_construction_cuts,
                &self.environment,
                other_end,
            );
            self.spatial_map.update_cut_influence(other_end);
            if changed_roundabout || other_end.is_roundabout() {
                nearby_junctions.insert(oend_id);
            }

            #[allow(clippy::indexing_slicing)] // borrowed before
            let road = &mut self.roads[x];
            let lanes = self.lanes.edit(road.lanes_iter().map(|(id, _)| id));
            road.update_lanes(lanes, &mut self.parking, &self.environment);
            self.spatial_map.update_auxiliary(&self.roads[x]);
            self.spatial_map.set_additional_occupancy(
                oend_id.into(),
                super::junction_support_bounds(other_end, &self.roads),
            );
            self.note_walking_road(x);
        }

        for neighbor in nearby_junctions {
            self.refresh_junction_paths(neighbor, false);
            let junction = &mut self.intersections[neighbor];
            junction.apply_turn_mask(self.junction_rules.get(&neighbor));
            self.spatial_map.update(junction);
            self.subscribers.dispatch(UpdateType::Road, junction);
        }

        self.refresh_junction_paths(id, true);
        let inter = &self.intersections[id];
        queue_construction_cut(
            &mut self.pending_construction_cuts,
            &self.environment,
            inter,
        );
        self.spatial_map.update(inter);
        self.spatial_map.set_additional_occupancy(
            inter.id.into(),
            super::junction_support_bounds(inter, &self.roads),
        );
    }

    fn invalidate_imported(&mut self, id: IntersectionID) {
        let direct = self.intersections[id].roads.clone();
        let mut junctions = BTreeSet::from([id]);
        junctions.extend(
            direct
                .iter()
                .filter_map(|road| self.roads[*road].other_end(id)),
        );
        let mut previous = BTreeMap::new();
        for &junction in &junctions {
            for &road in &self.intersections[junction].roads {
                previous.entry(road).or_insert_with(|| {
                    let r = &self.roads[road];
                    (r.interface_from(r.src), r.interface_from(r.dst))
                });
            }
        }
        for junction in junctions {
            let intersection = &mut self.intersections[junction];
            queue_construction_cut(
                &mut self.pending_construction_cuts,
                &self.environment,
                intersection,
            );
            let roads = self.roads.edit(intersection.roads.iter().copied());
            intersection.update_interface_radius(roads);
            queue_construction_cut(
                &mut self.pending_construction_cuts,
                &self.environment,
                intersection,
            );
            self.spatial_map.update_cut_influence(intersection);
        }

        let mut turns = BTreeSet::from([id]);
        let road_order = direct.iter().copied().chain(
            previous
                .keys()
                .copied()
                .filter(|road| !direct.contains(road)),
        );
        for road_id in road_order {
            let old_interfaces = previous[&road_id];
            let road = &mut self.roads[road_id];
            super::reserve_import_lane(road);
            let changed =
                old_interfaces != (road.interface_from(road.src), road.interface_from(road.dst));
            if changed || direct.contains(&road_id) {
                queue_construction_cut(
                    &mut self.pending_construction_cuts,
                    &self.environment,
                    road,
                );
                self.subscribers.dispatch(UpdateType::Road, road);
                if self.garbage_access_tracking {
                    self.changed_garbage_access
                        .insert(AccessDependency::Frontage(road_id));
                    self.changed_garbage_access.extend(
                        road.lanes_iter()
                            .map(|(lane, _)| AccessDependency::Lane(lane)),
                    );
                }
                let lanes = self.lanes.edit(road.lanes_iter().map(|(id, _)| id));
                road.update_lanes(lanes, &mut self.parking, &self.environment);
                self.spatial_map.update_auxiliary(road);
            }
            if changed {
                turns.extend([road.src, road.dst]);
            }
            if changed || direct.contains(&road_id) {
                self.note_walking_road(road_id);
            }
        }
        for junction in turns {
            self.refresh_junction_paths(junction, junction == id);
            let inter = &self.intersections[junction];
            self.spatial_map.update(inter);
            self.spatial_map.set_additional_occupancy(
                inter.id.into(),
                super::junction_support_bounds(inter, &self.roads),
            );
            queue_construction_cut(
                &mut self.pending_construction_cuts,
                &self.environment,
                inter,
            );
            self.subscribers.dispatch(UpdateType::Road, inter);
        }
    }

    /// Only removes road from Roads and spatial map but keeps lots, buildings connection
    /// and potentially empty intersections.
    fn remove_raw_road(&mut self, road_id: RoadID) -> Option<Road> {
        if self.roads.contains_key(road_id) {
            self.flag_garbage_road(road_id);
        }
        let road = self.roads.remove(road_id)?;
        self.tram_road_count -= usize::from(road.lanes_iter().any(|(_, k)| k.is_tram()));
        self.retire_land_frontage(road_id);
        if self.service_frontages.contains_key(&road_id) {
            self.changed_service_roads.insert(road_id);
        }
        self.invalidate_lane_routes();
        self.record_walking_edit(|edits| {
            edits.lanes.extend(
                road.lanes_iter()
                    .filter(|&(_, kind)| kind == LaneKind::Walking)
                    .map(|(lane, _)| lane),
            );
        });

        self.spatial_map.remove(road_id);
        self.electricity.remove_object(road_id);

        for (id, _) in road.lanes_iter() {
            self.remove_lane(id);
        }

        if let Some(i) = self.intersections.get_mut(road.src) {
            i.remove_road(road_id);
        }
        if let Some(i) = self.intersections.get_mut(road.dst) {
            i.remove_road(road_id);
        }

        Some(road)
    }

    #[allow(clippy::collapsible_else_if)]
    fn split_road(
        &mut self,
        split_road_id: RoadID,
        pos: Vec3,
        segment: usize,
    ) -> Option<RoadSplit> {
        info!("split_road {:?} {:?}", split_road_id, pos);

        let pat = self.roads.get(split_road_id)?.pattern(&self.lanes);
        let r = self.remove_raw_road(split_road_id)?;
        queue_construction_cut(&mut self.pending_construction_cuts, &self.environment, &r);
        self.subscribers.dispatch(UpdateType::Road, &r);

        for (id, _) in r.lanes_iter() {
            self.parking.remove_to_reuse(id);
        }

        let id = self.add_intersection(pos - Vec3::z(ROAD_Z_OFFSET));

        let [before, after] = r.split_profiles(pos, segment);

        let inherited_span = Some(r.elevated_span());
        let r1 = self.connect_with_span(
            r.src,
            id,
            &pat,
            RoadSegmentKind::Arbitrary(before),
            inherited_span,
            None,
        )?;
        let r2 = self.connect_with_span(
            id,
            r.dst,
            &pat,
            RoadSegmentKind::Arbitrary(after),
            inherited_span,
            None,
        )?;

        let frontage_blocked = self.set_no_frontage(split_road_id, false);
        if frontage_blocked {
            self.set_no_frontage(r1, true);
            self.set_no_frontage(r2, true);
        }

        self.invalidate(r.src);
        self.invalidate(r.dst);
        self.invalidate(id);

        log::info!(
            "{} parking spots reused when splitting",
            self.parking.clean_reuse()
        );

        let roads = [r1, r2];
        let r1 = self.roads.get(r1)?;
        let r2 = self.roads.get(r2)?;

        for b in &r.connected_buildings {
            let b = self.buildings.get_mut(*b)?;

            let bpos = b.obb.center().z(b.height);

            let d1 = r1.points.project_dist2(bpos);
            let d2 = r2.points.project_dist2(bpos);

            let parent = if d1 < d2 { r1.id } else { r2.id };
            b.connected_road = Some(parent);
            if let Some(journal) = &mut self.construction_journal {
                journal
                    .origins
                    .entry(b.id)
                    .or_insert_with(|| self.lot_origins.get(&b.id).copied());
            }
            if let Some(origin) = self.lot_origins.get_mut(&b.id) {
                origin.parent_road = parent;
            }
            self.water_services
                .building_changed(&self.environment, &self.roads, b);
        }

        let mut rejected_lots = Vec::new();
        for id in self.road_lot_ids(split_road_id) {
            let lot = &self.lots[id];
            let parent = (!frontage_blocked)
                .then(|| lot.split_frontage(&self.environment, roads.map(|id| &self.roads[id])))
                .flatten();
            if let Some(parent) = parent {
                self.reparent_lot(id, parent);
            } else {
                rejected_lots.push(id);
            }
        }
        self.clean_reassigned_lots(rejected_lots);

        for b in r.connected_buildings {
            let b = &self.buildings[b];
            let road_id = b.connected_road.unwrap();
            self.roads[road_id].connected_buildings.push(b.id);

            if b.kind != BuildingKind::SiteRemnant {
                self.electricity.add_edge(b.id, road_id);
            }
        }

        Some(RoadSplit {
            original: split_road_id,
            junction: id,
            roads,
        })
    }

    pub(crate) fn merge_road(&mut self, road1: RoadID, road2: RoadID) -> Option<RoadID> {
        let mut work = self
            .needs_topology_preparation()
            .then(WaterTopologyWork::new);
        self.merge_road_checked(road1, road2, work.as_mut(), None, None)
            .ok()
            .flatten()
    }

    fn merge_road_checked(
        &mut self,
        road1: RoadID,
        road2: RoadID,
        work: Option<&mut WaterTopologyWork>,
        prepared_frontage: Option<usize>,
        guard: Option<&mut dyn FnMut(&super::TramEditEffects, &mut usize) -> bool>,
    ) -> Result<Option<RoadID>, ConnectionError> {
        let r1 = self
            .roads
            .get(road1)
            .ok_or(ConnectionError::InvalidEndpoint)?;
        let r2 = self
            .roads
            .get(road2)
            .ok_or(ConnectionError::InvalidEndpoint)?;
        for id in [r1.src, r1.dst, r2.src, r2.dst] {
            self.check_junction_topology_edit(id)?;
        }
        let frontage_blocked = self.no_frontage.contains(&road1);
        if frontage_blocked != self.no_frontage.contains(&road2) {
            return Ok(None);
        }

        let same_inter = if r1.src == r2.src || r1.src == r2.dst {
            r1.src
        } else if r1.dst == r2.src || r1.dst == r2.dst {
            r1.dst
        } else {
            warn!("trying to merge roads that are not connected to each other");
            return Ok(None);
        };

        let mut pat1 = r1.pattern(&self.lanes);
        let mut pat2 = r2.pattern(&self.lanes);

        if r1.src == same_inter {
            std::mem::swap(&mut pat1.lanes_backward, &mut pat1.lanes_forward);
        }

        if r2.src != same_inter {
            std::mem::swap(&mut pat2.lanes_backward, &mut pat2.lanes_forward);
        }

        if pat1 != pat2 {
            log::info!("merge refused because patterns don't match");
            return Ok(None);
        }

        let r1_extremity = if r1.src == same_inter { r1.dst } else { r1.src };
        let r2_extremity = if r2.src == same_inter { r2.dst } else { r2.src };

        if r1_extremity == r2_extremity {
            log::info!("merge refused because connecting to itself");
            return Ok(None);
        }

        let new_polyline = r1.merged_profile(r2, same_inter);
        if self.checks_rail_sweeps(&pat1) {
            self.authorize_rail_deck(&new_polyline, &pat1, &mut 16_384)?;
        }
        let elevated = r1.elevated_span()
            || r2.elevated_span()
            || Road::is_elevated_span(
                self.intersections[r1_extremity].pos,
                self.intersections[r2_extremity].pos,
                &self.environment,
            );

        let check_water = self.environment.strict_water_siting();
        let mut frontage_work = prepared_frontage.unwrap_or_default();
        // The merged road replaces two roads at the ends: a ring there must still be one.
        let at_ring =
            self.beside_working_ring(r1_extremity) || self.beside_working_ring(r2_extremity);
        let track = self.has_tram_tracks() || pat1.has_tram();
        if prepared_frontage.is_none()
            && (self.land_ownership.is_tiled() || check_water || work.is_some() || at_ring || track)
        {
            if self.intersections[same_inter].roads.len() != 2 {
                return Ok(None);
            }
            let mut local = WaterTopologyWork::new();
            let work = match work {
                Some(work) => work,
                None if (at_ring || track) && !self.land_ownership.is_tiled() && !check_water => {
                    &mut local
                }
                None => return Err(ConnectionError::WorkLimit),
            };
            let (frontage, effects) = super::prepare_merge(
                self,
                road1,
                road2,
                r1_extremity,
                r2_extremity,
                &pat1,
                &new_polyline,
                elevated,
                check_water,
                &mut work.geometry(),
            )?;
            if !effects.lanes.is_empty() || !effects.junctions.is_empty() {
                if !guard.is_some_and(|guard| guard(&effects, &mut work.remaining)) {
                    return Ok(None);
                }
            }
            frontage_work = frontage;
        }

        let r1 = self.remove_raw_road(road1).expect("validated merge road");
        let r2 = self.remove_raw_road(road2).expect("validated merge road");
        self.remove_intersection_inner(same_inter);
        for road in [&r1, &r2] {
            queue_construction_cut(&mut self.pending_construction_cuts, &self.environment, road);
            self.subscribers.dispatch(UpdateType::Road, road);
        }
        for (id, _) in r2.lanes_iter().chain(r1.lanes_iter()) {
            self.parking.remove_to_reuse(id);
        }
        let new_r = self
            .connect_with_span(
                r1_extremity,
                r2_extremity,
                &pat1,
                RoadSegmentKind::Arbitrary(new_polyline),
                Some(elevated),
                None,
            )
            .expect("validated merge endpoints");

        if frontage_blocked {
            self.set_no_frontage(road1, false);
            self.set_no_frontage(road2, false);
            self.set_no_frontage(new_r, true);
        }
        let new_r = &mut self.roads[new_r];
        log::info!("merge_road new road is {:?}", new_r.id);

        log::info!(
            "{} parking spots reused when merging",
            self.parking.clean_reuse()
        );

        for b in r1
            .connected_buildings
            .iter()
            .chain(r2.connected_buildings.iter())
        {
            let b = self.buildings.get_mut(*b).expect("road building exists");
            b.connected_road = Some(new_r.id);
            if let Some(journal) = &mut self.construction_journal {
                journal
                    .origins
                    .entry(b.id)
                    .or_insert_with(|| self.lot_origins.get(&b.id).copied());
            }
            if let Some(origin) = self.lot_origins.get_mut(&b.id) {
                origin.parent_road = new_r.id;
            }
            new_r.connected_buildings.push(b.id);

            if b.kind != BuildingKind::SiteRemnant {
                self.electricity.add_edge(b.id, new_r.id);
            }
        }

        let new_id = new_r.id;
        self.invalidate(r1_extremity);
        self.invalidate(r2_extremity);

        let mut reassigned = self.road_lot_ids(road1);
        reassigned.extend(self.road_lot_ids(road2));
        reassigned.sort_unstable();
        let mut rejected_lots = Vec::new();
        for id in reassigned {
            if frontage_blocked
                || !Lot::has_dry_frontage(
                    &self.environment,
                    &self.roads[new_id],
                    &self.lots[id].shape,
                )
            {
                rejected_lots.push(id);
            } else {
                self.reparent_lot(id, new_id);
            }
        }
        self.clean_reassigned_lots(rejected_lots);
        let new_r = &self.roads[new_id];
        for &id in &new_r.connected_buildings {
            self.water_services.building_changed(
                &self.environment,
                &self.roads,
                &self.buildings[id],
            );
        }

        if self.land_ownership.is_tiled() {
            self.generate_land_frontage(new_id, &mut frontage_work)
                .expect("prepared merge reserved its frontage");
        }
        Ok(Some(new_id))
    }

    /// Returns None if one of the intersections don't exist
    pub(crate) fn connect(
        &mut self,
        src_id: IntersectionID,
        dst_id: IntersectionID,
        pattern: &LanePattern,
        segment: RoadSegmentKind,
    ) -> Option<RoadID> {
        let rail_guard = self.checks_rail_sweeps(pattern);
        if rail_guard {
            self.check_junction_topology_edit(src_id).ok()?;
            self.check_junction_topology_edit(dst_id).ok()?;
        }
        if !self.environment.strict_water_siting() && !self.land_ownership.is_tiled() && !rail_guard
        {
            let gen_lots = !matches!(segment, RoadSegmentKind::Arbitrary(_));
            let road = self.connect_with_span(src_id, dst_id, pattern, segment, None, None)?;
            if gen_lots {
                Lot::generate_along_road(self, road);
            }
            return Some(road);
        }
        if !wet_lane_count_fits(pattern) || pattern.lanes().next().is_none() {
            return None;
        }
        let gen_lots = !matches!(segment, RoadSegmentKind::Arbitrary(_));
        let mut work = WaterTopologyWork::new();
        let frontage_work = if gen_lots {
            let length = self
                .intersections
                .get(src_id)?
                .pos
                .xy()
                .distance(self.intersections.get(dst_id)?.pos.xy());
            let length = match &segment {
                RoadSegmentKind::Curved((u, v)) => length + (u.mag() + v.mag()) * (2.0 / 3.0),
                _ => length,
            };
            let allowance = super::generated_frontage_work(length, pattern, true);
            spend_water_work(&mut work.remaining, allowance).ok()?;
            Some(allowance)
        } else {
            None
        };
        let prepared = super::prepare_direct_road(
            self,
            src_id,
            dst_id,
            pattern,
            segment.clone(),
            &mut work.geometry(),
        )
        .ok()?;
        if rail_guard {
            self.authorize_rail_deck(&prepared.preview.deck, pattern, &mut work.remaining)
                .ok()?;
        }
        let mut tiled_frontage = prepared.frontage_work;
        let id = self.connect_with_span(
            src_id,
            dst_id,
            pattern,
            segment,
            None,
            Some((prepared.profile, prepared.elevated)),
        )?;
        self.invalidate(src_id);
        self.invalidate(dst_id);
        if gen_lots {
            if self.land_ownership.is_tiled() {
                self.generate_land_frontage(id, &mut tiled_frontage)
                    .expect("prepared road reserved its frontage");
            } else {
                Lot::generate_along_final_road(self, id, frontage_work);
            }
        }
        Some(id)
    }

    fn connect_with_span(
        &mut self,
        src_id: IntersectionID,
        dst_id: IntersectionID,
        pattern: &LanePattern,
        segment: RoadSegmentKind,
        inherited_span: Option<bool>,
        prepared: Option<(PolyLine3, bool)>,
    ) -> Option<RoadID> {
        let src = self.intersections.get(src_id)?;
        let dst = self.intersections.get(dst_id)?;

        let (segment, inherited_span) = prepared
            .map_or((segment, inherited_span), |(profile, elevated)| {
                (RoadSegmentKind::Arbitrary(profile), Some(elevated))
            });

        let rid = Road::make_with_span(
            src,
            dst,
            segment,
            pattern,
            &self.environment,
            self.roads.edit([]),
            self.lanes.edit([]),
            &mut self.parking,
            &mut self.spatial_map,
            inherited_span,
        );
        self.roads.record_inserted(rid);
        self.tram_road_count += usize::from(pattern.has_tram());
        for (id, kind) in self.roads[rid].lanes_iter() {
            self.lanes.record_inserted(id);
            if kind.is_tram() {
                self.tram_lanes.insert(id);
            }
        }
        // Fine-grained like master's connect path: `note_walking_road` below
        // records the road's walking lanes, and a bulk reset would force every
        // cached home door to rescan on the next demand sample.
        self.invalidate_lane_routes();
        if self.garbage_access_tracking {
            self.changed_garbage_access
                .insert(AccessDependency::Frontage(rid));
        }
        self.flag_service_frontages_near(
            self.roads[rid]
                .points()
                .bbox()
                .flatten()
                .expand(self.roads[rid].width * 0.5),
        );
        self.note_walking_road(rid);

        self.electricity.add_object(rid);
        if !pattern.is_walking_path() {
            self.electricity.add_edge(src_id, rid);
            self.electricity.add_edge(dst_id, rid);
        }

        #[allow(clippy::indexing_slicing)]
        let r = &self.roads[rid];

        self.intersections.get_mut(src_id)?.add_road(&self.roads, r);
        self.intersections.get_mut(dst_id)?.add_road(&self.roads, r);

        Lot::remove_intersecting_lots(self, rid);
        for id in [src_id, dst_id] {
            self.spatial_map.set_additional_occupancy(
                id.into(),
                super::junction_support_bounds(&self.intersections[id], &self.roads),
            );
        }

        #[allow(clippy::indexing_slicing)]
        let r = &self.roads[rid];
        let mut b = r.boldline();
        b.expand(40.0);
        self.clear_construction_trees(&b);

        Some(rid)
    }

    pub(crate) fn construction_trees(
        &self,
        shape: impl geom::Intersect<Vec2>,
        remaining: &mut usize,
    ) -> Result<Vec<Vec2>, crate::world_command::Rejection> {
        use crate::world_command::Rejection;
        let bounds = shape.bbox();
        let mut trees = Vec::new();
        let mut over_limit = false;
        self.environment
            .trees
            .query_aabb_visitor(bounds.ll, bounds.ur, |(_, point)| {
                if spend_water_work(remaining, 1).is_err() {
                    over_limit = true;
                } else if shape.intersects(&point) && self.can_clear_construction_tree(point) {
                    trees.push(point);
                }
            });
        if over_limit {
            return Err(Rejection::WaterWorkLimit);
        }
        trees.sort_unstable_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
        Ok(trees)
    }

    fn can_clear_construction_tree(&self, point: Vec2) -> bool {
        self.land_ownership.check_point(point).is_ok()
            && (!self.land_ownership.is_tiled()
                || !self
                    .spatial_map
                    .query(
                        point,
                        ProjectFilter::ROAD | ProjectFilter::INTER | ProjectFilter::BUILDING,
                    )
                    .any(|object| self.land_ownership.is_protected(object)))
    }

    pub(crate) fn clear_construction_trees(&mut self, shape: impl geom::Intersect<Vec2>) {
        let land = &self.land_ownership;
        let spatial = &self.spatial_map;
        let removable = |point| {
            land.check_point(point).is_ok()
                && (!land.is_tiled()
                    || !spatial
                        .query(
                            point,
                            ProjectFilter::ROAD | ProjectFilter::INTER | ProjectFilter::BUILDING,
                        )
                        .any(|object| land.is_protected(object)))
        };
        if let Some(journal) = &mut self.construction_journal {
            let bounds = shape.bbox();
            journal.trees.extend(
                self.environment
                    .trees
                    .query_aabb(bounds.ll, bounds.ur)
                    .filter_map(|(handle, point)| {
                        if shape.intersects(&point) && removable(point) {
                            self.environment.trees.get(handle).map(|(_, tree)| *tree)
                        } else {
                            None
                        }
                    }),
            );
        }
        self.environment
            .remove_trees_near_filtered(shape, removable, |chunk| {
                self.subscribers.dispatch_chunk(UpdateType::Terrain, chunk)
            });
    }

    // Public helpers
    pub fn project(&self, pos: Vec3, tolerance: f32, filter: ProjectFilter) -> MapProject {
        let mk_proj = move |kind| MapProject { pos, kind };

        let mut qroad = None;
        for pkind in self.spatial_map.query_around(pos.xy(), tolerance, filter) {
            match pkind {
                ProjectKind::Intersection(id) => {
                    let inter = unwrap_contlog!(self.intersections.get(id),
                        "Inter does not exist anymore, you seem to have forgotten to remove it from the spatial map.");

                    return MapProject {
                        pos: inter.pos,
                        kind: pkind,
                    };
                }
                ProjectKind::Lot(id) => {
                    return mk_proj(ProjectKind::Lot(id));
                }
                ProjectKind::Road(id) => {
                    if qroad.is_some() {
                        continue;
                    }
                    let road = unwrap_contlog!(self.roads.get(id),
                        "Road does not exist anymore, you seem to have forgotten to remove it from the spatial map.");

                    let projected = road.points.project(pos);
                    qroad = Some((id, projected));
                }
                ProjectKind::Building(id) => {
                    return mk_proj(ProjectKind::Building(id));
                }
                ProjectKind::Ground => {}
            }
        }

        if let Some((id, pos)) = qroad {
            return MapProject {
                pos,
                kind: ProjectKind::Road(id),
            };
        }

        mk_proj(ProjectKind::Ground)
    }

    pub fn get<T: MapObj>(&self, id: T) -> Option<&T::Obj> {
        MapObj::get(id, self)
    }

    /// Whether the site can still be a destination: present and not a closed remnant.
    pub(crate) fn is_open_site(&self, id: BuildingID) -> bool {
        self.buildings
            .get(id)
            .is_some_and(|building| building.kind != BuildingKind::SiteRemnant)
    }

    pub fn is_empty(&self) -> bool {
        self.roads.is_empty() && self.lanes.is_empty() && self.intersections.is_empty()
    }

    pub fn roads(&self) -> &Roads {
        &self.roads
    }
    pub fn lanes(&self) -> &Lanes {
        &self.lanes
    }
    pub fn intersections(&self) -> &Intersections {
        &self.intersections
    }
    pub fn is_ruined(&self, id: BuildingID) -> bool {
        self.ruins.contains(&id)
    }

    pub(crate) fn mark_ruined(&mut self, id: BuildingID) {
        if let Some(journal) = &mut self.construction_journal {
            journal
                .ruins
                .entry(id)
                .or_insert_with(|| self.ruins.get(&id).map(|_| ()));
        }
        if self.ruins.insert(id) {
            let building = &self.buildings[id];
            let center = building.obb.center();
            self.subscribers.dispatch(UpdateType::Building, building);
            self.update_ruin_land_value(center, true);
        }
    }

    pub fn ruin_land_value_penalty(&self, at: Vec2) -> f32 {
        if self.ruin_land_value.is_empty() {
            return 0.0;
        }
        let cell = Self::ruin_cell(at);
        self.ruin_land_value
            .get(&cell)
            .copied()
            .unwrap_or(0)
            .min(1600) as f32
            / 100.0
    }

    fn ruin_cell(at: Vec2) -> (i32, i32) {
        let sample = (at / 16.0).round();
        (sample.x as i32, sample.y as i32)
    }

    fn update_ruin_land_value(&mut self, center: Vec2, add: bool) {
        let (column, row) = Self::ruin_cell(center);
        for y in row - 6..=row + 6 {
            for x in column - 6..=column + 6 {
                let sample = Vec2::new(x as f32 * 16.0, y as f32 * 16.0);
                let contribution = (800.0 * (1.0 - sample.distance(center) / 96.0)).max(0.0) as u32;
                if contribution == 0 {
                    continue;
                }
                let cell = (x, y);
                if add {
                    *self.ruin_land_value.entry(cell).or_default() += contribution;
                } else {
                    let value = self
                        .ruin_land_value
                        .get_mut(&cell)
                        .expect("existing ruin contribution");
                    *value -= contribution;
                    if *value == 0 {
                        self.ruin_land_value.remove(&cell);
                    }
                }
            }
        }
    }

    fn index_fire_candidate(&mut self, id: BuildingID) {
        self.service_site_observer.inserted(&self.buildings[id]);
        if crate::souls::events::can_burn(self.buildings[id].kind) {
            self.fire_cohorts
                .insert(crate::souls::events::cohort_key(id));
        }
    }

    pub fn buildings(&self) -> &Buildings {
        &self.buildings
    }

    pub fn external_train_station(&self) -> Option<BuildingID> {
        self.external_train_stations.first().copied()
    }
    pub fn lots(&self) -> &Lots {
        &self.lots
    }
    pub fn spatial_map(&self) -> &SpatialMap {
        &self.spatial_map
    }

    pub(super) fn install_surface_stalls(
        &mut self,
        building: BuildingID,
        poses: &[geom::Transform],
    ) {
        self.record_surface_site(building);
        let stalls = poses
            .iter()
            .map(|&pose| self.parking.insert_surface(pose))
            .collect();
        self.surface_lots
            .stalls
            .insert(building, SurfaceStalls(stalls));
    }

    pub(super) fn verify_surface_stalls(
        &self,
        building: BuildingID,
        poses: &[geom::Transform],
    ) -> Option<bool> {
        let ids = &self.surface_lots.stalls.get(&building)?.0;
        Some(
            ids.len() == poses.len()
                && ids.iter().zip(poses).all(|(&id, &pose)| {
                    // A road edit moves a lot's curb anchors along their roads by a rounding error.
                    self.parking.get(id).is_some_and(|spot| {
                        spot.parent.is_null()
                            && spot.trans.pos.distance2(pose.pos) < 0.05_f32.powi(2)
                            && spot.trans.dir.distance2(pose.dir) < 0.05_f32.powi(2)
                    })
                }),
        )
    }

    pub(super) fn install_surface_geometry(
        &mut self,
        building: BuildingID,
        geometry: super::building_parking::SurfaceGeometry,
    ) {
        self.record_surface_site(building);
        self.install_surface_footprint(building, geometry.pad);
        self.surface_lots.geometry.insert(building, geometry);
    }

    pub(super) fn install_surface_footprint(
        &mut self,
        id: BuildingID,
        pad: super::building_parking::LotFootprint,
    ) {
        self.record_surface_site(id);
        self.surface_lots.footprints.insert(id, pad);
    }

    pub(super) fn surface_lot_footprint(
        &self,
        id: BuildingID,
    ) -> Option<super::building_parking::LotFootprint> {
        self.surface_lots.footprints.get(&id).copied()
    }

    pub(crate) fn surface_access_obstructed_by(&self, footprint: OBB) -> bool {
        self.surface_lot_count != 0 && self.surface_access_blockers(footprint).next().is_some()
    }

    fn surface_access_blockers(&self, footprint: OBB) -> impl Iterator<Item = BuildingID> + '_ {
        use geom::{Intersect, Shape};
        self.spatial_map
            .construction_candidates(footprint.bbox().expand(24.0), ProjectFilter::BUILDING)
            .filter_map(|kind| kind.as_building())
            .filter(move |&id| {
                let building = &self.buildings[id];
                if !matches!(building.kind, BuildingKind::ParkingLot { .. }) {
                    return false;
                }
                self.surface_lots.geometry.get(&id).map_or_else(
                    || {
                        super::building_parking::gate_corridor(building.obb, building.door_pos.xy())
                            .intersects(&footprint)
                    },
                    |geometry| {
                        geometry.gate.intersects(&footprint)
                            || geometry
                                .apron
                                .iter()
                                .any(|apron| apron.intersects(&footprint))
                    },
                )
            })
    }

    pub fn building_overlaps(&self, obb: OBB) -> bool {
        self.building_overlaps_at(obb).next().is_some() || self.service_apron_overlaps(&obb)
    }

    fn check_tram_building(
        &self,
        building: &Building,
    ) -> Result<(), crate::world_command::Rejection> {
        if !self.has_tram_tracks() {
            return Ok(());
        }
        let mut work = super::MAX_WATER_BATCH_WORK;
        super::traffic_control::check_building_tram_clearance(self, building, &mut work)
    }

    fn building_overlaps_at(&self, obb: OBB) -> impl Iterator<Item = BuildingID> + '_ {
        use geom::Intersect;
        self.spatial_map
            .query(obb, ProjectFilter::BUILDING)
            .filter_map(|kind| kind.as_building())
            .filter(move |&id| {
                self.surface_lot_footprint(id)
                    .is_none_or(|pad| pad.blocks().any(|block| block.intersects(&obb)))
            })
    }

    pub(crate) fn service_apron_overlaps(&self, shape: &OBB) -> bool {
        let mut remaining = usize::MAX;
        self.service_apron_overlaps_metered(shape, &mut remaining)
            .unwrap_or(true)
    }

    pub(crate) fn service_apron_overlaps_metered(
        &self,
        shape: &OBB,
        remaining: &mut usize,
    ) -> Result<bool, ()> {
        self.service_frontage_index
            .visit(shape.bbox(), remaining, |_, aprons| {
                aprons.iter().any(|apron| apron.intersects(shape))
            })
    }

    pub(crate) fn guard_service_frontage(&mut self, key: ServiceFrontage, shapes: [OBB; 2]) {
        let (road, site, _) = key;
        Arc::make_mut(&mut self.service_frontage_index).insert(key, shapes);
        self.service_frontages
            .entry(road)
            .or_default()
            .extend(shapes.map(|shape| (site, shape)));
    }

    pub(crate) fn service_frontage_keys(&self) -> impl Iterator<Item = ServiceFrontage> + '_ {
        self.service_frontage_index.shapes.keys().copied()
    }

    pub(crate) fn release_service_frontage(&mut self, key: ServiceFrontage) {
        self.active_service_frontages.remove(&key);
        let Some(shapes) = self.service_frontage_index.shapes.get(&key).copied() else {
            return;
        };
        Arc::make_mut(&mut self.service_frontage_index).remove(key);
        let (road, site, _) = key;
        if let Some(frontages) = self.service_frontages.get_mut(&road) {
            frontages.retain(|(id, shape)| {
                *id != site
                    || !shapes
                        .iter()
                        .any(|existing| existing.corners == shape.corners)
            });
            if frontages.is_empty() {
                self.service_frontages.remove(&road);
            }
        }
    }

    pub(crate) fn changed_service_roads(&self) -> impl Iterator<Item = RoadID> + '_ {
        self.changed_service_roads.iter().copied()
    }

    pub(crate) fn take_changed_service_roads(&mut self) -> BTreeSet<RoadID> {
        std::mem::take(&mut self.changed_service_roads)
    }

    fn flag_garbage_road(&mut self, road: RoadID) {
        if self.garbage_access_tracking {
            self.changed_garbage_access
                .insert(AccessDependency::Frontage(road));
            self.changed_garbage_access.extend(
                self.roads[road]
                    .lanes_iter()
                    .map(|(lane, _)| AccessDependency::Lane(lane)),
            );
        }
    }

    fn flag_service_frontages_near(&mut self, bounds: AABB) {
        let mut remaining = usize::MAX;
        let _ = self
            .service_frontage_index
            .visit(bounds, &mut remaining, |(road, _, _), _| {
                self.changed_service_roads.insert(road);
                if self.garbage_access_tracking {
                    self.changed_garbage_access
                        .insert(AccessDependency::Frontage(road));
                }
                false
            });
    }

    pub fn find_road(&self, src: IntersectionID, dst: IntersectionID) -> Option<RoadID> {
        for &r in &self.intersections.get(src)?.roads {
            let road = unwrap_cont!(self.roads.get(r));
            if road.src == src && road.dst == dst {
                return Some(road.id);
            }
        }
        None
    }

    pub(crate) const NEAREST_LANE_RINGS: [f32; 2] = [20.0, 100.0];

    pub fn nearest_lane(&self, p: Vec3, kind: LaneKind, cutoff: Option<f32>) -> Option<LaneID> {
        self.nearest_lane_with_ring(p, kind, cutoff).0
    }

    pub(crate) fn nearest_lane_with_ring(
        &self,
        p: Vec3,
        kind: LaneKind,
        cutoff: Option<f32>,
    ) -> (Option<LaneID>, usize) {
        let tryfind = |radius| {
            self.spatial_map()
                .roads_around(p.xy(), radius)
                .filter_map(|id| self.roads().get(id))
                .flat_map(|road| road.lanes_iter())
                .filter(|&(_, x)| x == kind)
                .map(|(id, _)| &self.lanes[id])
                // Rebuilding the spatial index on load can reorder equidistant roads.
                .min_by_key(|lane| (OrderedFloat(lane.points.project_dist2(p)), lane.id))
        };

        if let Some(cutoff) = cutoff {
            return (tryfind(cutoff).map(|v| v.id), 0);
        }

        for (ring, radius) in Self::NEAREST_LANE_RINGS.into_iter().enumerate() {
            if let Some(lane) = tryfind(radius) {
                return (Some(lane.id), ring);
            }
        }

        let lane = self
            .lanes
            .iter()
            .filter(|(_, x)| x.kind == kind)
            .min_by_key(|(id, lane)| (OrderedFloat(lane.points.project_dist2(p)), *id))
            .map(|(id, _)| id);
        (lane, Self::NEAREST_LANE_RINGS.len())
    }

    pub(crate) fn apron_spots(&self, lane: LaneID) -> impl Iterator<Item = ParkingSpotID> + '_ {
        self.parking
            .lane_spots
            .get(lane)
            .into_iter()
            .flatten()
            .copied()
    }

    pub fn parking_to_drive(&self, spot: ParkingSpotID) -> Option<LaneID> {
        let spot = self.parking.get(spot)?;
        let park_lane = self.lanes.get(spot.parent)?;
        let road = self.roads.get(park_lane.parent)?;
        road.outgoing_lanes_from(park_lane.src)
            .iter()
            .rfind(|&&(_, kind)| kind == LaneKind::Driving)
            .map(|&(id, _)| id)
    }

    pub fn parking_to_drive_pos(&self, spot: ParkingSpotID) -> Option<Vec3> {
        let spot = self.parking.get(spot)?;
        let park_lane = self.lanes.get(spot.parent)?;
        let road = self.roads.get(park_lane.parent)?;
        let lane = road
            .outgoing_lanes_from(park_lane.src)
            .iter()
            .rfind(|&&(_, kind)| kind == LaneKind::Driving)
            .map(|&(id, _)| id)?;

        let (pos, _, dir) = self
            .lanes()
            .get(lane)?
            .points
            .project_segment_dir(spot.trans.pos);
        Some(pos - dir * 4.0)
    }

    #[cfg(not(debug_assertions))]
    pub fn check_invariants(&self) {}

    #[cfg(debug_assertions)]
    pub fn check_invariants(&self) {
        /*if std::env::var("MAP_INVARIANT_CHECK").is_err() {
            return;
        }*/
        for inter in self.intersections.values() {
            log::debug!("{:?}", inter.id);
            assert!(!inter.roads.is_empty());

            let mut last_angle = -f32::INFINITY;
            for &road in &inter.roads {
                let road = self.roads.get(road).expect("road does not exist");
                let ang = geom::pseudo_angle(road.dir_from(inter.id));
                assert!(ang >= last_angle);
                last_angle = ang;
            }

            for turn in inter.turns() {
                log::debug!("{:?}", turn.id);
                assert_eq!(turn.id.parent, inter.id);
                assert!(
                    self.lanes.contains_key(turn.id.src),
                    "Turn src doesn't exist for inter:{:?} src:{:?}",
                    inter.id,
                    turn.id.src,
                );
                assert!(
                    self.lanes.contains_key(turn.id.dst),
                    "{:?} {:?}",
                    inter.id,
                    turn.id.dst
                );
                assert!(turn.points.n_points() >= 2);
            }

            assert!(inter.pos.is_finite());
            assert!(self.spatial_map.contains(inter.id));
        }

        for lane in self.lanes.values() {
            log::debug!("{:?}", lane.id);
            assert!(!lane.points.is_empty());
            assert!(self.intersections.contains_key(lane.src), "{:?}", lane.src);
            assert!(self.intersections.contains_key(lane.dst), "{:?}", lane.dst);
            assert!(self.roads.contains_key(lane.parent), "{:?}", lane.parent);

            if matches!(lane.kind, LaneKind::Parking) {
                assert!(
                    self.parking.spots(lane.id).is_some(),
                    "no spots for {:?}",
                    lane.id
                )
            }
        }

        // A retained site remains a road-frontage object, but closing it
        // removes its electrical node. Compare the live network projection.
        let mut expected = ElectricityCache::build(self);
        for (site, building) in self.buildings.iter() {
            if building.kind == BuildingKind::SiteRemnant {
                expected.remove_object(site);
            }
        }
        assert_eq!(self.electricity.ids, expected.ids);
        assert_eq!(self.electricity.networks, expected.networks);
        let mut live_edges = self.electricity.graph.clone();
        for edges in live_edges.values_mut().chain(expected.graph.values_mut()) {
            edges.sort_unstable();
        }
        assert_eq!(live_edges, expected.graph);

        for b in self.external_train_stations.iter() {
            assert!(self.buildings.contains_key(*b));
        }

        for road in self.roads.values() {
            log::debug!("{:?}", road.id);
            let src = self.intersections.get(road.src).unwrap();
            assert!(src.roads.contains(&road.id));
            let dst = self.intersections.get(road.dst).unwrap();
            assert!(dst.roads.contains(&road.id));
            assert!(!road.points.is_empty());
            assert!(road.lanes_iter().next().is_some());
            assert!(
                road.points
                    .first()
                    .up(-crate::map::ROAD_Z_OFFSET)
                    .is_close(src.pos, 0.001),
                "First road point should be close to src intersection's position {:?} {:?} {:?} {:?}",
                road.points.first().up(-crate::map::ROAD_Z_OFFSET),
                src.pos,
                road.id,
                src.id,
            );
            assert!(
                road.points
                    .last()
                    .up(-crate::map::ROAD_Z_OFFSET)
                    .is_close(dst.pos, 0.001),
                "Last road point should be close to dst intersection's position {:?} {:?} {:?} {:?}",
                road.points.last().up(-crate::map::ROAD_Z_OFFSET),
                dst.pos,
                road.id,
                dst.id,
            );
            assert!(road.interfaced_points().n_points() >= 2);
            assert!(road.length() > 0.0);
            assert!(self.spatial_map.contains(road.id));

            for (id, _) in road.lanes_iter() {
                let v = self.lanes.get(id).expect("lane child does not exist");
                assert_eq!(v.parent, road.id);
            }

            for b in &road.connected_buildings {
                assert!(self.buildings.contains_key(*b));
                assert_eq!(self.buildings[*b].connected_road, Some(road.id));
            }

            // Road with parking lane has driving lane (incoming)
            let has_parking = road
                .incoming_lanes_to(road.src)
                .iter()
                .any(|(_, kind)| matches!(kind, LaneKind::Parking));

            if has_parking {
                let has_driving = road
                    .incoming_lanes_to(road.src)
                    .iter()
                    .any(|(_, kind)| matches!(kind, LaneKind::Driving));
                assert!(has_driving);
            }

            // Road with parking lane has driving lane (outgoing)
            let has_parking = road
                .outgoing_lanes_from(road.src)
                .iter()
                .any(|(_, kind)| matches!(kind, LaneKind::Parking));

            if has_parking {
                let has_driving = road
                    .outgoing_lanes_from(road.src)
                    .iter()
                    .any(|(_, kind)| matches!(kind, LaneKind::Driving));
                assert!(has_driving);
            }
        }

        for b in self.buildings.values() {
            log::debug!("{:?}", b.id);
            assert!(self.spatial_map.contains(b.id));
            if let Some(r) = b.connected_road {
                assert!(self.roads.contains_key(r));
                assert!(self.roads[r].connected_buildings.contains(&b.id));
            }
        }

        for lot in self.lots.values() {
            log::debug!("{:?}", lot.id);
            assert!(lot.shape.axis().iter().all(|x| x.mag() > 0.0));
            assert!(
                self.roads.contains_key(lot.parent),
                "Lot parent {:?} doesn't exist",
                lot.parent
            );
            assert!(self.spatial_map.contains(lot.id));
        }

        for obj in self.spatial_map.objects() {
            assert!(self.spatial_map.contains(*obj));
            log::debug!("{:?}", obj);
            assert!(obj.check_valid(self));
        }

        assert!(self.parking.reuse_spot.is_empty());

        log::info!("invariants checked");
    }
}

const MAX_WET_LINK_LANES: usize = 32;
const MAX_WATER_PROFILE_SAMPLES: usize = 65_536;

#[derive(Clone)]
pub(crate) struct WaterTopologyWork {
    pub(crate) remaining: usize,
    pub(crate) road_preview: bool,
    pub(crate) check_road_clearance: bool,
    profile_samples: usize,
    deck_tiles: usize,
}

impl WaterTopologyWork {
    pub(crate) fn new() -> Self {
        Self {
            remaining: super::MAX_WATER_BATCH_WORK,
            road_preview: false,
            check_road_clearance: false,
            profile_samples: MAX_WATER_PROFILE_SAMPLES,
            deck_tiles: MAX_DECK_TILE_TESTS,
        }
    }

    pub(crate) fn geometry(&mut self) -> CrossingWork<'_> {
        CrossingWork::new(
            &mut self.remaining,
            &mut self.deck_tiles,
            &mut self.profile_samples,
        )
    }

    fn check_profile_samples(&self, samples: usize) -> Result<(), WaterEditError> {
        if samples > self.profile_samples {
            return Err(WaterEditError::Limit);
        }
        Ok(())
    }

    pub(crate) fn spend_profile_samples(&mut self, samples: usize) {
        self.profile_samples -= samples;
    }
}

pub(crate) fn connection_profile_length_bound(a: Vec2, b: Vec2, elbow: Option<Vec2>) -> f32 {
    // The Hermite control polygon bounds the sampled length. Each tangent
    // has length 1/sqrt(2) times its elbow leg, with a 1/3 control offset.
    let chord = a.distance(b);
    elbow.map_or(chord, |point| {
        chord
            + (a.distance(point) + b.distance(point))
                * (2.0 * std::f32::consts::FRAC_1_SQRT_2 / 3.0)
    })
}

pub(crate) fn profile_sample_bound(length: f32) -> usize {
    // The profiler samples once per meter plus the endpoints. The lane clip
    // can extend a road shorter than two meters to a two-meter interface.
    (length.ceil() as usize).max(2).saturating_add(2)
}

pub(crate) fn wet_lane_count_fits(pattern: &LanePattern) -> bool {
    pattern
        .lanes_forward
        .len()
        .saturating_add(pattern.lanes_backward.len())
        <= MAX_WET_LINK_LANES
}

pub(crate) fn spend_water_work(remaining: &mut usize, units: usize) -> Result<(), WaterEditError> {
    if units > *remaining {
        *remaining = 0;
        Err(WaterEditError::Limit)
    } else {
        *remaining -= units;
        Ok(())
    }
}

fn queue_construction_cut(
    pending: &mut BTreeSet<TerrainChunkID>,
    environment: &Environment,
    object: &impl SpatialMapObject,
) {
    if let Some(bounds) = object.cut_influence() {
        // Include nodes exactly on the upper edge, including chunk seams.
        pending.extend(
            environment.covered_chunks(AABB::new_ll_ur(bounds.ll, bounds.ur + Vec2::splat(1.0))),
        );
    }
}

impl MapProject {
    pub fn ground(pos: Vec3) -> Self {
        Self {
            pos,
            kind: ProjectKind::Ground,
        }
    }

    pub fn is_ground(&self) -> bool {
        matches!(self.kind, ProjectKind::Ground)
    }
}

pub trait MapObj {
    type Obj;
    fn get(self, map: &Map) -> Option<&Self::Obj>;
}

impl MapObj for RoadID {
    type Obj = Road;
    fn get(self, map: &Map) -> Option<&Road> {
        map.roads.get(self)
    }
}

impl MapObj for LaneID {
    type Obj = Lane;
    fn get(self, map: &Map) -> Option<&Lane> {
        map.lanes.get(self)
    }
}

impl MapObj for IntersectionID {
    type Obj = Intersection;
    fn get(self, map: &Map) -> Option<&Intersection> {
        map.intersections.get(self)
    }
}

impl MapObj for BuildingID {
    type Obj = Building;
    fn get(self, map: &Map) -> Option<&Building> {
        #[cfg(test)]
        BUILDING_LOOKUPS.with(|count| count.set(count.get() + 1));
        map.buildings.get(self)
    }
}

#[cfg(test)]
thread_local! {
    static BUILDING_LOOKUPS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

#[cfg(test)]
pub(crate) fn count_building_lookups(run: impl FnOnce()) -> usize {
    BUILDING_LOOKUPS.set(0);
    run();
    BUILDING_LOOKUPS.get()
}

impl MapObj for LotID {
    type Obj = Lot;
    fn get(self, map: &Map) -> Option<&Lot> {
        map.lots.get(self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map::blocks::BlockIndex;
    use crate::map::terrain::Tree;
    use crate::map::LanePatternBuilder;
    use geom::{vec2, vec3};

    /// A square block of `pitch` per side around (100, 100), built from four intersections
    /// and four roads. With `clear_lots`, the auto-generated frontage lots are removed so the
    /// fixture starts empty (the INFILL-1 raster then sees only what a test plants).
    fn square_block(pitch: f32, clear_lots: bool) -> (Map, [IntersectionID; 4], Vec<RoadID>) {
        let mut map = Map::empty();
        assert!(map.install_environment(Environment::new(1, 1)));
        let pattern = LanePatternBuilder::default().build();
        let c = |dx, dy| vec3(100.0 + dx * pitch, 100.0 + dy * pitch, 0.0);
        let corners = [
            map.add_intersection(c(-0.5, -0.5)),
            map.add_intersection(c(0.5, -0.5)),
            map.add_intersection(c(0.5, 0.5)),
            map.add_intersection(c(-0.5, 0.5)),
        ];
        let roads = [
            map.connect(corners[0], corners[1], &pattern, RoadSegmentKind::Straight)
                .unwrap(),
            map.connect(corners[1], corners[2], &pattern, RoadSegmentKind::Straight)
                .unwrap(),
            map.connect(corners[2], corners[3], &pattern, RoadSegmentKind::Straight)
                .unwrap(),
            map.connect(corners[3], corners[0], &pattern, RoadSegmentKind::Straight)
                .unwrap(),
        ];
        map.finalize_import(&corners, &roads);
        if clear_lots {
            let generated: Vec<_> = map.lots.keys().collect();
            for &id in &generated {
                map.remove_lot_record(id);
            }
            map.spatial_map.remove_lots(generated);
        }
        (map, corners, roads.to_vec())
    }

    /// The single face of a one-block map.
    fn sole_face(map: &Map) -> Block {
        let index = BlockIndex::rebuild(map);
        assert_eq!(index.len(), 1, "the fixture is one block");
        let face = index.blocks().next().unwrap().1.clone();
        face
    }

    #[test]
    fn block_raster_marks_lots_and_leaves_the_interior_free() {
        let (map, _, _) = square_block(120.0, false);
        let block = sole_face(&map);
        let rendered = map.render_snapshot().render_block_raster(&block).unwrap();
        // Every frontage lot inside the curb is marked at its centre.
        let mut marked = 0;
        for lot in map.lots.values() {
            let centre = lot.shape.center();
            if block.curb.contains(centre) {
                assert_eq!(
                    rendered.raster.get_at(centre),
                    Cell::Occupied,
                    "lot at {centre:?} must be marked"
                );
                marked += 1;
            }
        }
        assert!(marked > 0, "the fixture generates frontage lots");
        // The interior stays free: no lot, deck, stroke or water reaches it.
        assert_eq!(rendered.raster.get_at(vec2(100.0, 100.0)), Cell::Free);
    }

    #[test]
    fn infill_reservation_changes_include_both_ends_but_skip_unchanged_plates() {
        let (mut map, _, roads) = square_block(120., true);
        let plate = |p| crate::map::lotfill::YardPlate {
            shape: OBB::new(p, vec2(1., 1.).normalize(), 24., 12.),
            color: geom::LinearColor::gray(0.5),
        };
        let a = vec2(100., 100.);
        let b = vec2(1020., 100.);
        let stable = vec2(500., 100.);
        let before = map
            .render_snapshot()
            .with_yard(vec![plate(a), plate(stable)]);
        let mut sites: HopSlotMap<BuildingID, ()> = HopSlotMap::with_key();
        let site = sites.insert(());
        let apron = vec2(900., 900.);
        map.guard_service_frontage((roads[0], site, 0), [plate(apron).shape, plate(b).shape]);
        let after = map
            .render_snapshot()
            .with_yard(vec![plate(stable), plate(b)]);
        for (old, new) in [(&before, &after), (&after, &before)] {
            let mut regions = Vec::new();
            new.infill_reservation_changes(
                old,
                crate::map::SubscriberChunkID::new(a),
                &mut regions,
            );
            for p in [a, b, b + vec2(10., 0.), apron] {
                assert!(regions.iter().any(|area| area.contains(p)), "{p:?}");
            }
            assert!(!regions.iter().any(|area| area.contains(stable)));
        }
    }

    #[test]
    fn block_raster_finds_an_apron_whose_building_is_outside_the_query() {
        // H1/H6: the apron index is queried separately, so a building that the lot/building
        // query never returns cannot hide its apron.
        let (mut map, _, roads) = square_block(120.0, true);
        let mut sites: HopSlotMap<BuildingID, ()> = HopSlotMap::with_key();
        let site = sites.insert(());
        let apron = OBB::new(vec2(100.0, 100.0), Vec2::X, 12.0, 12.0);
        let far = OBB::new(vec2(900.0, 900.0), Vec2::X, 12.0, 12.0);
        map.guard_service_frontage((roads[0], site, 0), [apron, far]);
        let block = sole_face(&map);
        let rendered = map.render_snapshot().render_block_raster(&block).unwrap();
        // Nothing else occupies the interior (lots cleared, dry, decks far away): only the
        // apron can mark it.
        assert_eq!(
            rendered.raster.get_at(vec2(100.0, 100.0)),
            Cell::Occupied,
            "the apron must be marked even though its building is outside the query"
        );
    }

    #[test]
    fn block_raster_composes_junction_decks() {
        let (map, corners, _) = square_block(120.0, true);
        let block = sole_face(&map);
        // Every corner carries a deck polygon of its own.
        for &corner in &corners {
            assert!(
                junction_deck(&map, corner).0.len() >= 3,
                "the corner deck must exist"
            );
        }
        let rendered = map.render_snapshot().render_block_raster(&block).unwrap();
        // Independently compose the same face: exterior + holes + decks. With lots cleared,
        // no aprons, only own roads and dry ground, this is exactly what the renderer must
        // produce — cell by cell.
        let mut expected = Raster::covering_bounded(
            Vec2::X,
            block.aabb.ll,
            block.aabb.ur,
            Cell::Free,
            RASTER_MAX_CELLS,
        )
        .unwrap();
        expected.mark_outside(&block.curb);
        for &corner in &corners {
            expected.mark_inside(&junction_deck(&map, corner));
        }
        for j in 0..rendered.raster.h as i32 {
            for i in 0..rendered.raster.w as i32 {
                assert_eq!(
                    rendered.raster.get(i, j),
                    expected.get(i, j),
                    "cell ({i},{j}) deviates from exterior + decks"
                );
            }
        }
        // The interior stays free: no deck reaches the middle of a 120 m block.
        assert_eq!(rendered.raster.get_at(vec2(100.0, 100.0)), Cell::Free);
    }

    #[test]
    fn block_raster_skips_faces_over_the_cell_cap() {
        // H6: the rounded dimensions are checked before allocation; a huge face is skipped.
        let (small, _, _) = square_block(120.0, true);
        let block = sole_face(&small);
        assert!(small
            .render_snapshot()
            .render_block_raster(&block)
            .is_some());
        let (big, _, _) = square_block(250.0, true);
        let block = sole_face(&big);
        assert!(
            big.render_snapshot().render_block_raster(&block).is_none(),
            "250 x 250 m exceeds the {RASTER_MAX_CELLS} cell cap"
        );
    }

    #[test]
    fn block_raster_returns_curb_runs_and_trees() {
        let (mut map, _, _) = square_block(120.0, true);
        let pos = vec2(100.0, 100.0);
        map.environment_mut_for_test().trees.insert(
            pos,
            Tree {
                pos,
                size: 1.0,
                col: 0.5,
                dir: Vec2::X,
            },
        );
        let block = sole_face(&map);
        let rendered = map.render_snapshot().render_block_raster(&block).unwrap();
        // Curb runs: consecutive pairs, closed.
        assert_eq!(rendered.curb_runs.len(), block.curb.0.len());
        assert_eq!(rendered.curb_runs.last().unwrap().1, block.curb.0[0]);
        for (a, b) in &rendered.curb_runs {
            assert!(block.curb.0.contains(a) && block.curb.0.contains(b));
        }
        // Trees: the existing tree inside the face, sorted out of grid scan order.
        assert_eq!(rendered.trees, vec![ExistingTree { pos, size: 1.0 }]);
    }

    #[test]
    fn block_raster_marks_a_building_whose_zone_lies_outside_the_block() {
        // BLOCKER: a zoned building's spatial shape is its zone polygon, so a plain primary-shape
        // query misses it when the zone is outside the block while the physical OBB is inside.
        // construction_candidates chains the occupancy grid (the OBB), so its cells are marked.
        let (mut map, _, _) = square_block(120.0, true);
        let obb = OBB::new(vec2(100.0, 100.0), Vec2::X, 8.0, 8.0);
        let zone = Zone::new(
            geom::Polygon(vec![
                vec2(5000.0, 5000.0),
                vec2(5010.0, 5000.0),
                vec2(5010.0, 5010.0),
                vec2(5000.0, 5010.0),
            ]),
            Vec2::X,
        );
        let id = map.buildings.insert_with_key(|id| Building {
            id,
            door_pos: vec3(100.0, 100.0, 0.0),
            kind: BuildingKind::House,
            mesh: crate::map::procgen::ColoredMesh::default(),
            obb,
            height: 10.0,
            zone: Some(zone),
            connected_road: None,
            development: None,
        });
        map.spatial_map.insert(&map.buildings[id].clone());
        let block = sole_face(&map);
        let rendered = map.render_snapshot().render_block_raster(&block).unwrap();
        assert_eq!(
            rendered.raster.get_at(vec2(100.0, 100.0)),
            Cell::Occupied,
            "a zoned building whose zone is outside the block must still mark its OBB cells"
        );
    }

    #[test]
    fn block_raster_queries_the_rounded_raster_extent() {
        // The raster covers floor(ll)..ceil(ur); an obstacle whose bbox lies just beyond a
        // fractional block bound but reaches into a covered edge cell must still be marked.
        let (mut map, _, _) = square_block(120.3, true);
        let block = sole_face(&map);
        let ur = block.aabb.ur;
        assert!(
            ur.x.fract() > 0.02 && ur.x.fract() < 0.9,
            "fixture must give a fractional curb bound, got {}",
            ur.x
        );
        // An unzoned building whose bbox sits strictly between ur.x and ceil(ur.x): beyond the
        // exact bound, inside the last covered cell.
        let cell_hi = ur.x.ceil();
        let centre = vec2((ur.x + cell_hi) * 0.5, 100.0);
        let half = (cell_hi - ur.x) * 0.25;
        let obb = OBB::new(centre, Vec2::X, half, half);
        let id = map.buildings.insert_with_key(|id| Building {
            id,
            door_pos: vec3(centre.x, centre.y, 0.0),
            kind: BuildingKind::House,
            mesh: crate::map::procgen::ColoredMesh::default(),
            obb,
            height: 10.0,
            zone: None,
            connected_road: None,
            development: None,
        });
        map.spatial_map.insert(&map.buildings[id].clone());
        let block = sole_face(&map);
        let rendered = map.render_snapshot().render_block_raster(&block).unwrap();
        assert_eq!(
            rendered.raster.get_at(centre),
            Cell::Occupied,
            "an obstacle just beyond a fractional curb bound must mark the overlapping edge cell"
        );
    }
}
