//! Property parking is keyed by building identity. Garage capacity needs only a
//! portal and the live cars and reservations using it.
mod surface;
pub use surface::{
    curb_edge, lot_footprint, lot_gate_position, lot_mouth_fault, lot_mouth_position, LotFault,
    LotFootprint, LotFrame, LotMouth, MouthUse, SurfaceLotDraft, BLOCK_SIZE, MAX_WIDTH_BLOCKS,
};
pub(super) use surface::{gate_corridor, prepare_surface_layout_with_clearance, surface_mesh};
use surface::{prepare_surface_layout, SurfaceAccess, RESTORE_TOLERANCE};

use crate::map::{
    spend_water_work, BuildingID, CurbAnchor, LaneID, Map, ParkingSpotID, PathEndpoint,
    ProjectFilter, ProjectKind, RoadID, RoadSide, WaterEditError,
};
use crate::map_dynamic::{DirectedEndpoint, DirectedPlan, Itinerary, ParkingManagement};
use crate::transportation::{
    make_vehicle_entity, prepare_driveway_mouth, sync_actor, DrivewayPhase, Sweep, TransportGrid,
    TransportState, TransportationGroup, Transporter, Vehicle, VehicleKind, VehicleState,
    MOTION_TICKS,
};
use crate::world_command::Rejection;
use crate::{HumanID, RandProvider, Simulation, VehicleID, World};
use common::saveload::{Bincode, Encoder};
use geom::{Intersect, Shape, Transform, Vec2, Vec3, AABB, OBB};
use prototypes::{GrowableParking, Money};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

const CAR_RADIUS: f32 = 2.25;
const MAX_SITES: usize = 65_536;
const MAX_LIVE_CLAIMS: usize = 262_144;
const MOUTH_SPACING_CM: u32 = 1_500;
/// Land and spatial-cell work one property parking layout or proof driveway
/// may spend authorizing its pads when it is placed; a layout that needs more
/// is not offered. A load pools this allowance across the city's sites.
pub(crate) const DRIVEWAY_PAD_WORK: usize = crate::map::MAX_WATER_BATCH_WORK / 4;
/// Work one surface lot may cost to place. A lot that needs more is not
/// offered, however large the city.
pub(crate) const MAX_SURFACE_LOT_WORK: usize = crate::map::MAX_WATER_BATCH_WORK / 16;
/// Work one painted block of a surface lot may cost to place: the overlap
/// checks of each block sweep the neighbourhood, so a lot's cost grows with its
/// blocks. The placement tests spend up to 7.5k a block, in lots from 4 to 64
/// blocks; the limit leaves twice that for a crowded neighbourhood.
pub(crate) const SURFACE_BLOCK_WORK: usize = MAX_SURFACE_LOT_WORK / 16;
/// Work a load allows for each surface lot's own footprint, layout and
/// geometry, before the neighbourhood: four times the placement ceiling. A
/// lot's cost also counts the objects near it, which building beside it after
/// it was placed raises, so a load adds what the neighbourhood costs now (see
/// `site_load_work`).
pub(crate) const SURFACE_LOT_LOAD_WORK: usize = 4 * MAX_SURFACE_LOT_WORK;

/// Work `draft` may cost to place: `MAX_SURFACE_LOT_WORK`, or more for a lot of
/// more than sixteen blocks, in proportion to its blocks.
pub(crate) fn surface_lot_work_limit(draft: SurfaceLotDraft) -> usize {
    MAX_SURFACE_LOT_WORK.max((draft.block_count() as usize).saturating_mul(SURFACE_BLOCK_WORK))
}

/// How far past its bounds a layout's checks reach: the placement overlap
/// tests widen a paving block's box by this much.
const NEIGHBOURHOOD_M: f32 = 24.0;
/// Metered queries a rebuild makes besides those of its stalls' sweeps: the
/// footprint, the gate corridor, each mouth and each paving block.
const SITE_QUERIES: usize = 256;
const PAD_WORK_LIMIT: &str = "parking sweep authorization exceeded its work limit";

/// The most one metered query over `bounds` can cost: every membership of the
/// broad-phase cells under it, and what it is charged for each object it meets
/// there. A rebuild's queries over its layout all lie inside the layout's
/// neighbourhood, so none costs more than this.
pub(crate) fn query_work(map: &Map, bounds: AABB) -> usize {
    const MEASURE: usize = usize::MAX / 2;

    let mut left = MEASURE;
    if map
        .spatial_map()
        .reserve_construction_query(bounds, &mut left)
        .is_err()
    {
        // A query this wide is refused outright, whatever the pool.
        return 0;
    }
    let filter = ProjectFilter::ROAD | ProjectFilter::INTER | ProjectFilter::BUILDING;
    map.spatial_map()
        .construction_candidates(bounds, filter)
        .map(|object| object_query_work(map, object))
        .fold(MEASURE - left, usize::saturating_add)
}

/// The most a metered query over the map is charged for meeting `object`:
/// the largest of the clearance, sweep and land checks' charges for its kind.
fn object_query_work(map: &Map, object: ProjectKind) -> usize {
    match object {
        ProjectKind::Road(id) => map.get(id).map_or(1, |road| {
            32 * road.points().len().max(road.interfaced_points().len())
        }),
        ProjectKind::Intersection(id) => map.get(id).map_or(1, |joint| {
            let arms = joint.roads.len();
            (128 * arms).max((16 * arms + 8).saturating_pow(2))
        }),
        ProjectKind::Building(id) => map.get(id).map_or(1, |building| {
            let blocks = map
                .surface_lot_footprint(id)
                .map_or(1, |pad| pad.blocks().count());
            let vertices = building.zone.as_ref().map_or(0, |zone| zone.poly.len());
            (68 * blocks).max((vertices + 8).saturating_pow(2))
        }),
        _ => 1,
    }
}

/// Work a load may spend rebuilding the layout of one property parking site:
/// `base` for its own geometry, and for each metered query the rebuild makes
/// the most a query can cost in the neighbourhood the layout reaches today.
/// A query counts the objects it meets, so what is built beside a site after
/// it was placed raises its rebuild; the allowance rises with it, and a site
/// that was valid when saved cannot outgrow it.
fn site_load_work(map: &Map, layout: &ParkingLayout, base: usize) -> usize {
    // Each stall's rebuild clears a pad at every point of its two sweeps and
    // makes one query for each sweep.
    let queries = layout.paths.iter().fold(SITE_QUERIES, |queries, path| {
        queries.saturating_add(path.into.points.len() + path.out.points.len() + 2)
    });
    let neighbourhood = layout.bounds().expand(NEIGHBOURHOOD_M);
    base.saturating_add(queries.saturating_mul(query_work(map, neighbourhood)))
}
/// A public garage or lot this close to a destination is tried before curb bays, the same
/// distance within which drivers look for a curb bay first.
const PUBLIC_PARKING_PREFERENCE: f32 = crate::map_dynamic::NEAR_PARKING_RADIUS;

pub(crate) fn bounded_parking_map<'de, D, K, V, const LIMIT: usize>(
    deserializer: D,
) -> Result<BTreeMap<K, V>, D::Error>
where
    D: serde::Deserializer<'de>,
    K: Ord + Deserialize<'de>,
    V: Deserialize<'de>,
{
    use serde::de::{Error, MapAccess, Visitor};
    use std::marker::PhantomData;
    struct BoundedMap<K, V, const LIMIT: usize>(PhantomData<(K, V)>);
    impl<'de, K, V, const LIMIT: usize> Visitor<'de> for BoundedMap<K, V, LIMIT>
    where
        K: Ord + Deserialize<'de>,
        V: Deserialize<'de>,
    {
        type Value = BTreeMap<K, V>;

        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            write!(f, "at most {LIMIT} distinct parking records")
        }

        fn visit_map<A: MapAccess<'de>>(self, mut input: A) -> Result<Self::Value, A::Error> {
            if input.size_hint().is_some_and(|size| size > LIMIT) {
                return Err(A::Error::invalid_length(input.size_hint().unwrap(), &self));
            }
            let mut output = BTreeMap::new();
            while let Some(key) = input.next_key()? {
                if output.len() == LIMIT || output.contains_key(&key) {
                    return Err(A::Error::custom("too many or duplicate parking records"));
                }
                output.insert(key, input.next_value()?);
            }
            Ok(output)
        }
    }
    deserializer.deserialize_map(BoundedMap::<K, V, LIMIT>(PhantomData))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum GarageKind {
    MultiStorey,
    Underground,
}

impl GarageKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::MultiStorey => "Multi-storey garage",
            Self::Underground => "Underground garage",
        }
    }

    pub fn spaces(self) -> u16 {
        match self {
            Self::MultiStorey => 96,
            Self::Underground => 128,
        }
    }

    pub fn cost(self) -> Money {
        Money::new_bucks(match self {
            Self::MultiStorey => 18_000,
            Self::Underground => 32_000,
        })
    }

    pub fn daily_upkeep(self) -> Money {
        Money::new_bucks(match self {
            Self::MultiStorey => 180,
            Self::Underground => 280,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum BuildingParkingKind {
    Driveway,
    RearLot,
    IntegratedGarage,
    PublicGarage(GarageKind),
    SurfaceLot(SurfaceLotDraft),
}

impl BuildingParkingKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::Driveway => "Driveway",
            Self::RearLot => "Rear lot",
            Self::IntegratedGarage => "Integrated garage",
            Self::PublicGarage(kind) => kind.label(),
            Self::SurfaceLot(_) => "Surface parking lot",
        }
    }

    fn is_public(self) -> bool {
        matches!(self, Self::PublicGarage(_) | Self::SurfaceLot(_))
    }

    fn stores_inside(self) -> bool {
        matches!(self, Self::IntegratedGarage | Self::PublicGarage(_))
    }
}

#[derive(Clone, Copy, Debug)]
pub struct BuildingParkingSummary {
    pub kind: BuildingParkingKind,
    pub capacity: u16,
    pub occupied: u16,
    pub held: u16,
    pub missing_owners: u16,
    pub entrance: CurbAnchor,
    pub entrance_pos: Vec3,
    pub daily_upkeep: Money,
    pub open: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct CurbParkingSummary {
    pub road: RoadID,
    pub capacity: usize,
    pub occupied: usize,
    pub reserved: usize,
    pub masked: usize,
    pub nearest_bay: Vec3,
}

pub(crate) struct CurbOnlyBenchmark;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub(crate) struct ParkingLayout {
    kind: BuildingParkingKind,
    anchor: CurbAnchor,
    entrance: Vec3,
    approach: DirectedEndpoint,
    release: DirectedEndpoint,
    #[serde(deserialize_with = "crate::world_command::bounded_command_vec::<_, _, 192>")]
    paths: Vec<StallPath>,
    #[serde(deserialize_with = "crate::world_command::bounded_command_vec::<_, _, 32>")]
    masks: Vec<ParkingSpotID>,
    capacity: u16,
    bounds: AABB,
    door: Vec3,
    depth: f32,
    #[serde(skip)]
    surface: Option<Box<SurfaceAccess>>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
struct StallPath {
    into: Sweep,
    out: Sweep,
}

#[derive(Clone)]
pub(super) struct SurfaceGeometry {
    pub(super) pad: LotFootprint,
    pub(super) gate: OBB,
    pub(super) apron: Vec<geom::BoldLine>,
    pub(super) stalls: Vec<Transform>,
}

impl ParkingLayout {
    /// Work to rebuild the lot's stall motion geometry.
    pub(super) fn surface_geometry_work(&self) -> usize {
        self.paths.len() * usize::from(MOTION_TICKS + 1) * 4
    }

    pub(crate) fn masks(&self) -> &[ParkingSpotID] {
        &self.masks
    }

    pub(super) fn surface_geometry(&self, pad: LotFootprint) -> SurfaceGeometry {
        let apron = self
            .paths
            .iter()
            .flat_map(|path| [&path.into, &path.out])
            .filter_map(|sweep| {
                let exterior: Vec<_> = sweep
                    .points
                    .iter()
                    .map(|point| point.xy())
                    .filter(|&point| !pad.shape.expand(-CAR_RADIUS).contains(point))
                    .collect();
                (exterior.len() >= 2)
                    .then(|| geom::BoldLine::new(geom::PolyLine::new(exterior), CAR_RADIUS))
            })
            .collect();
        SurfaceGeometry {
            pad,
            gate: pad.pedestrian_corridor(self.door.xy()),
            apron,
            stalls: self
                .paths
                .iter()
                .map(|path| path.into.pose(MOTION_TICKS))
                .collect(),
        }
    }

    pub(super) fn anchor_road(&self) -> RoadID {
        self.anchor.road
    }

    pub(super) fn surface_stalls(&self) -> Vec<Vec3> {
        self.paths
            .iter()
            .map(|path| path.into.pose(MOTION_TICKS).pos)
            .collect()
    }

    fn path(&self, slot: u8) -> StallPath {
        self.paths[usize::from(slot)]
    }

    fn access(&self, slot: u8) -> (DirectedEndpoint, DirectedEndpoint) {
        self.surface
            .as_ref()
            .map_or((self.approach, self.release), |surface| {
                surface.slots[usize::from(slot)]
            })
    }

    fn anchors(&self) -> impl Iterator<Item = CurbAnchor> + '_ {
        let other = match self.kind {
            BuildingParkingKind::SurfaceLot(draft) => draft.mouths,
            _ => [None; 2],
        };
        std::iter::once(self.anchor).chain(
            other
                .into_iter()
                .flatten()
                .map(|mouth| mouth.at)
                .filter(|at| *at != self.anchor),
        )
    }

    fn protected_roads(&self) -> impl Iterator<Item = RoadID> {
        match self.kind {
            BuildingParkingKind::SurfaceLot(draft) => Some(draft),
            _ => None,
        }
        .into_iter()
        .flat_map(|draft| {
            draft.protected_roads().chain(
                draft
                    .mouths
                    .into_iter()
                    .flatten()
                    .map(|mouth| mouth.at.road),
            )
        })
    }

    pub(super) fn door(&self) -> Vec3 {
        self.door
    }

    pub(crate) fn masked_bays(&self) -> &[ParkingSpotID] {
        &self.masks
    }

    pub(crate) fn bounds(&self) -> AABB {
        self.surface.as_ref().map_or(self.bounds, |surface| AABB {
            ll: self.bounds.ll.min(surface.gate_bounds.ll),
            ur: self.bounds.ur.max(surface.gate_bounds.ur),
        })
    }

    pub(crate) fn pavement(&self) -> Vec<[Vec3; 2]> {
        if let Some(surface) = &self.surface {
            return surface.apron.clone();
        }
        self.paths
            .iter()
            .flat_map(|path| {
                path.into.points.windows(2).filter_map(|p| {
                    // The driveway joins the outside edge of the existing sidewalk.
                    let outward = (self.paths[0].into.pose(MOTION_TICKS).pos - self.entrance).xy();
                    (outward.dot((p[0] - self.entrance).xy()) >= 0.0).then_some([p[0], p[1]])
                })
            })
            .collect()
    }
}

/// Convert a world pick into a canonical road-side station.
pub fn parking_entrance_near(map: &Map, cursor: Vec3) -> Option<CurbAnchor> {
    let mut candidates: Vec<_> = map
        .spatial_map()
        .query_around(cursor.xy(), 24.0, ProjectFilter::ROAD)
        .filter_map(|id| match id {
            crate::map::ProjectKind::Road(id) => {
                let road = map.get(id)?;
                let point = road.points().project_2d(cursor.xy());
                Some((ordered_float::OrderedFloat(point.distance2(cursor)), id))
            }
            _ => None,
        })
        .collect();
    candidates.sort_unstable();
    candidates
        .into_iter()
        .find_map(|(_, road)| anchor_near(map, road, cursor.xy()))
}

fn anchor_near(map: &Map, road: RoadID, near: Vec2) -> Option<CurbAnchor> {
    let points = map.get(road)?.points();
    let (p, segment_end) = points.project_segment_2d(near);
    let segment_start = segment_end.checked_sub(1)?;
    let tangent = (points[segment_end] - points[segment_start])
        .xy()
        .try_normalize()?;
    let side = if tangent.perpendicular().dot(near - p.xy()) > 0.0 {
        RoadSide::Right
    } else {
        RoadSide::Left
    };
    let distance = points
        .segments()
        .take(segment_start)
        .map(|s| s.src.distance(s.dst))
        .sum::<f32>()
        + points[segment_start].distance(p);
    map.pick_curb(road, side, (distance * 100.0).round() as u32)
}

pub(crate) fn prepare_property_parking(
    map: &Map,
    road: RoadID,
    parcel: OBB,
    shell: OBB,
    door: Vec3,
    spec: GrowableParking,
    residential: bool,
    clear: impl Fn(&ParkingLayout) -> bool,
) -> Option<ParkingLayout> {
    let front = (parcel.corners[0] + parcel.corners[1]) * 0.5;
    let width = parcel.corners[0].distance(parcel.corners[1]);
    let depth = parcel.corners[1].distance(parcel.corners[2]);
    let across = (parcel.corners[1] - parcel.corners[0]).try_normalize()?;
    let surface = |spaces: u8| {
        let kind = if residential {
            BuildingParkingKind::Driveway
        } else {
            BuildingParkingKind::RearLot
        };
        let offsets = if residential {
            [0.30, -0.30, 0.22, -0.22]
        } else {
            [0.36, -0.36, 0.40, -0.40]
        };
        for offset in offsets.map(|fraction| width * fraction) {
            let target = front + across * offset;
            let Some(anchor) = anchor_near(map, road, target + (parcel.center() - front) * 0.15)
            else {
                continue;
            };
            let setback = if residential { 4.5 } else { depth - 4.0 };
            for capacity in (1..=spaces).rev() {
                let parking = LayoutDraft {
                    kind,
                    anchor,
                    parcel,
                    solid: Some(shell),
                    door,
                    depth: setback,
                    capacity: u16::from(capacity),
                };
                if let Some(layout) = parking.prepare(map).ok().filter(&clear) {
                    return Some(layout);
                }
            }
        }
        None
    };
    match spec {
        GrowableParking::Surface(spaces) => surface(spaces),
        GrowableParking::Garage {
            spaces,
            fallback_surface_spaces,
        } => {
            let garage = [0.23, -0.23, 0.0].into_iter().find_map(|offset| {
                let target = front + across * (offset * width);
                let anchor = anchor_near(map, road, target + (parcel.center() - front) * 0.15)?;
                LayoutDraft {
                    kind: BuildingParkingKind::IntegratedGarage,
                    anchor,
                    parcel,
                    solid: Some(shell),
                    door,
                    depth: 4.0,
                    capacity: spaces,
                }
                .prepare(map)
                .ok()
                .filter(&clear)
            });
            garage.or_else(|| surface(fallback_surface_spaces))
        }
    }
}

/// The cursor selects the entrance. Both garage footprints build outward from it.
pub fn garage_footprint(map: &Map, kind: GarageKind, anchor: CurbAnchor) -> Option<(OBB, Vec3)> {
    let (center, _, _, _, _, _, outward) = prepare_driveway_mouth(map, anchor).ok()?;
    let entrance = center + outward.z0() * (map.get(anchor.road)?.width * 0.5);
    let (width, depth) = match kind {
        GarageKind::MultiStorey => (32.0, 30.0),
        GarageKind::Underground => (14.0, 14.0),
    };
    Some((
        OBB::new(
            entrance.xy() + outward * (depth * 0.5 + 0.25),
            outward,
            depth,
            width,
        ),
        entrance,
    ))
}

pub(crate) fn prepare_public_garage(
    map: &Map,
    kind: GarageKind,
    anchor: CurbAnchor,
    parcel: OBB,
    door: Vec3,
) -> Option<ParkingLayout> {
    LayoutDraft {
        kind: BuildingParkingKind::PublicGarage(kind),
        anchor,
        parcel,
        solid: None,
        door,
        depth: 4.5,
        capacity: kind.spaces(),
    }
    .prepare(map)
    .ok()
}

struct LayoutDraft {
    kind: BuildingParkingKind,
    anchor: CurbAnchor,
    parcel: OBB,
    solid: Option<OBB>,
    door: Vec3,
    depth: f32,
    capacity: u16,
}

impl LayoutDraft {
    fn prepare(self, map: &Map) -> Result<ParkingLayout, &'static str> {
        let mut pad_work = DRIVEWAY_PAD_WORK;
        self.prepare_within(map, &mut pad_work)
    }

    /// Prepares the layout, charging its pad authorization to `pad_work`.
    fn prepare_within(
        self,
        map: &Map,
        pad_work: &mut usize,
    ) -> Result<ParkingLayout, &'static str> {
        let (center, approach, release, from, to, direction, outward) =
            prepare_driveway_mouth(map, self.anchor).map_err(|_| "invalid curb anchor")?;
        let road = map.get(self.anchor.road).ok_or("missing frontage road")?;
        let edge = road.width * 0.5;
        let entrance = center + outward.z0() * edge;
        let stored_inside = self.kind.stores_inside();
        let path_count = if stored_inside { 1 } else { self.capacity };
        let mut paths: Vec<StallPath> = Vec::with_capacity(usize::from(path_count));
        let mut bounds = self.parcel.bbox();
        let mut masks = BTreeSet::new();
        let environment = map.environment();

        for slot in 0..path_count {
            // A rear aisle can serve successive spaces farther into the parcel.
            let distance = edge + self.depth - f32::from(slot) * 5.0;
            let pos = center + outward.z0() * distance;
            let stall = OBB::new(pos.xy(), direction, 4.8, 2.6);
            if !stall.corners.iter().all(|&p| self.parcel.contains(p))
                || self.solid.is_some_and(|body| body.intersects(&stall))
            {
                return Err("stall lies outside the usable parcel");
            }
            let parked = Transform::new_dir(pos, direction.z0());
            let sweep = |a: Transform, b: Transform| {
                if self.kind == BuildingParkingKind::RearLot {
                    // Keep long approaches centered in the narrow side aisle.
                    Sweep::with_tangent(a, b, 9.0)
                } else {
                    Sweep::between(a, b)
                }
            };
            let into = sweep(from, parked);
            let out = sweep(parked, to);
            if paths.iter().any(|other| {
                let other_stall = other.into.pose(MOTION_TICKS).pos;
                let reaches = |sweep: &Sweep, stall: Vec3| {
                    sweep
                        .segments()
                        .any(|segment| segment.project(stall).distance2(stall) <= 2.7_f32.powi(2))
                };
                reaches(&other.out, parked.pos)
                    || reaches(&other.into, parked.pos)
                    || reaches(&out, other_stall)
                    || reaches(&into, other_stall)
            }) {
                return Err("parking sweeps overlap another stall");
            }
            for point in into.points.iter().chain(&out.points) {
                let xy = point.xy();
                if environment.is_water(xy)
                    || environment
                        .height(xy)
                        .is_none_or(|z| (z + crate::map::ROAD_Z_OFFSET - point.z).abs() > 0.6)
                {
                    return Err("parking sweep crosses water or uneven ground");
                }
                match map.authorize_driveway_pad(
                    &OBB::new(xy, direction, 2.5, 2.5).corners,
                    pad_work,
                ) {
                    Ok(()) => (),
                    Err(crate::map::LandDenial::WorkLimit) => return Err(PAD_WORK_LIMIT),
                    Err(_) => return Err("parking sweep lacks land access"),
                }
                if self
                    .solid
                    .is_some_and(|body| body.expand(1.25).contains(xy))
                    || (outward.dot(xy - entrance.xy()) > 1.5
                        && !self.parcel.expand(-0.5).contains(xy))
                {
                    return Err("parking sweep leaves the usable parcel");
                }
            }
            for sweep in [&into, &out] {
                bounds.ll = bounds.ll.min(sweep.bounds().ll);
                bounds.ur = bounds.ur.max(sweep.bounds().ur);
            }
            if let Some(curb) = road.parking_on(self.anchor.side) {
                let bays = map
                    .parking
                    .closest_spots(curb, entrance)
                    .ok_or("missing curb bays")?;
                for id in bays.take(12) {
                    let spot = map.parking.get(id).ok_or("missing curb bay")?;
                    let conflicts = |sweep: &Sweep| {
                        sweep.segments().any(|segment| {
                            let projection = segment.project(spot.trans.pos);
                            projection.distance2(spot.trans.pos) < 3.55_f32.powi(2)
                        })
                    };
                    if conflicts(&into) || conflicts(&out) {
                        masks.insert(id);
                    }
                }
            }
            paths.push(StallPath { into, out });
        }

        Ok(ParkingLayout {
            kind: self.kind,
            anchor: self.anchor,
            entrance,
            approach,
            release,
            paths,
            masks: masks.into_iter().collect(),
            capacity: self.capacity,
            bounds: bounds.expand(CAR_RADIUS),
            door: self.door,
            depth: self.depth,
            surface: None,
        })
    }
}

/// Parking changes validated against the staged roads and curb bays.
#[derive(Default)]
pub(crate) struct ParkingRebase {
    layouts: BTreeMap<BuildingID, (ParkingLayout, Option<SurfaceGeometry>)>,
    retire: BTreeSet<BuildingID>,
    failed_roads: BTreeSet<RoadID>,
}

pub(crate) fn spend_parking_work(remaining: &mut usize, units: usize) -> Result<(), Rejection> {
    crate::map::spend_water_work(remaining, units).map_err(|_| Rejection::RoadWorkLimit)
}

fn rebase_road_work(map: &Map, road: RoadID) -> usize {
    map.get(road).map_or(1, |road| {
        1 + road.points().len() + road.interfaced_points().len() + road.n_lanes()
    })
}

fn reserve_rebase_query(map: &Map, center: Vec2, remaining: &mut usize) -> Result<(), Rejection> {
    let bounds = AABB {
        ll: center - Vec2::splat(16.0),
        ur: center + Vec2::splat(16.0),
    };
    map.spatial_map()
        .reserve_construction_query(bounds, remaining)
        .map_err(|_| Rejection::RoadWorkLimit)
}

#[derive(Default, Serialize, Deserialize)]
pub(crate) struct BuildingParking {
    #[serde(deserialize_with = "bounded_parking_map::<_, _, _, MAX_SITES>")]
    sites: BTreeMap<BuildingID, Site>,
    #[serde(skip)]
    construction_before: Option<BTreeMap<BuildingID, Option<(ParkingLayout, bool)>>>,
    #[serde(skip)]
    mouths: BTreeMap<RoadID, BTreeSet<(u32, BuildingID)>>,
    #[serde(skip)]
    swept_bounds: BTreeMap<(i32, i32), BTreeSet<BuildingID>>,
    #[serde(skip)]
    surface_roads: BTreeMap<RoadID, BTreeSet<BuildingID>>,
    #[serde(skip)]
    public_garages: BTreeMap<(i32, i32), BTreeSet<BuildingID>>,
    #[serde(skip)]
    closing_cars: BTreeSet<VehicleID>,
    #[serde(skip)]
    drain_cursor: Option<VehicleID>,
    #[serde(skip)]
    searches: BTreeMap<HumanID, crate::map_dynamic::PendingPropertySearch>,
    #[serde(deserialize_with = "bounded_parking_map::<_, _, _, MAX_LIVE_CLAIMS>")]
    parked: BTreeMap<VehicleID, Occupant>,
    #[serde(deserialize_with = "bounded_parking_map::<_, _, _, MAX_LIVE_CLAIMS>")]
    arrivals: BTreeMap<VehicleID, Arrival>,
    #[serde(deserialize_with = "bounded_parking_map::<_, _, _, MAX_SITES>")]
    motions: BTreeMap<BuildingID, Motion>,
    #[serde(skip)]
    departing_lanes: BTreeMap<LaneID, BTreeSet<BuildingID>>,
}

#[derive(Serialize, Deserialize)]
struct Site {
    layout: ParkingLayout,
    #[serde(deserialize_with = "bounded_parking_map::<_, _, _, 256>")]
    occupied: BTreeMap<VehicleID, u8>,
    #[serde(deserialize_with = "bounded_parking_map::<_, _, _, 256>")]
    held: BTreeMap<VehicleID, u8>,
    closing: bool,
}

impl Site {
    fn free_slot(&self) -> Option<u8> {
        if self.closing
            || self.occupied.len() + self.held.len() >= usize::from(self.layout.capacity)
        {
            return None;
        }
        if self.layout.kind.stores_inside() {
            return Some(0);
        }
        (0..self.layout.paths.len() as u8).find(|slot| {
            !self
                .occupied
                .values()
                .chain(self.held.values())
                .any(|taken| slot == taken)
        })
    }

    fn slot_available(&self, slot: u8) -> bool {
        if self.closing
            || self.occupied.len() + self.held.len() >= usize::from(self.layout.capacity)
        {
            return false;
        }
        if self.layout.kind.stores_inside() {
            return slot == 0;
        }
        usize::from(slot) < self.layout.paths.len()
            && !self
                .occupied
                .values()
                .chain(self.held.values())
                .any(|&taken| slot == taken)
    }

    fn sweep_clear(&self, sweep: &Sweep, except: VehicleID) -> bool {
        self.layout.kind.stores_inside()
            || self.occupied.iter().all(|(&car, &slot)| {
                car == except
                    || sweep.segments().all(|segment| {
                        let occupied = self.layout.path(slot).into.pose(MOTION_TICKS).pos;
                        let clearance: f32 = if self.layout.surface.is_some() {
                            2.15
                        } else {
                            2.7
                        };
                        segment.project(occupied).distance2(occupied) > clearance.powi(2)
                    })
            })
    }
}

#[derive(Serialize, Deserialize)]
struct Occupant {
    site: BuildingID,
    driver: HumanID,
}

#[derive(Serialize, Deserialize)]
struct Arrival {
    site: BuildingID,
    driver: HumanID,
}

#[derive(Serialize, Deserialize)]
struct Motion {
    car: VehicleID,
    tick: u16,
    departure: Option<DirectedPlan>,
}

#[cfg(test)]
thread_local! {
    static DEPARTURE_RECONCILE_VISITS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

fn index_departure(
    index: &mut BTreeMap<LaneID, BTreeSet<BuildingID>>,
    site: BuildingID,
    route: &DirectedPlan,
) {
    for lane in route.lanes() {
        index.entry(lane).or_default().insert(site);
    }
}

fn unindex_departure(
    index: &mut BTreeMap<LaneID, BTreeSet<BuildingID>>,
    site: BuildingID,
    route: &DirectedPlan,
) {
    for lane in route.lanes() {
        if let std::collections::btree_map::Entry::Occupied(mut entry) = index.entry(lane) {
            let sites = entry.get_mut();
            sites.remove(&site);
            if sites.is_empty() {
                entry.remove();
            }
        }
    }
}

fn garage_cell(door: Vec3) -> (i32, i32) {
    (
        (door.x / 200.0).floor() as i32,
        (door.y / 200.0).floor() as i32,
    )
}

fn parking_bounds_cells(bounds: &AABB) -> impl Iterator<Item = (i32, i32)> {
    let (left, bottom) = garage_cell(bounds.ll.z(0.0));
    let (right, top) = garage_cell(bounds.ur.z(0.0));
    (bottom..=top).flat_map(move |y| (left..=right).map(move |x| (x, y)))
}

#[derive(Deserialize)]
struct ParkingRuntime {
    drain_cursor: Option<VehicleID>,
    #[serde(deserialize_with = "bounded_parking_map::<_, _, _, 32>")]
    searches: BTreeMap<HumanID, crate::map_dynamic::PendingPropertySearch>,
}

#[derive(Deserialize)]
struct LegacyParkingRuntime {
    drain_cursor: Option<VehicleID>,
    #[serde(deserialize_with = "bounded_parking_map::<_, _, _, 32>")]
    searches: BTreeMap<HumanID, crate::map_dynamic::LegacyPendingPropertySearch>,
}

#[derive(Deserialize)]
struct LegacyStagedParkingRuntime {
    drain_cursor: Option<VehicleID>,
    #[serde(deserialize_with = "bounded_parking_map::<_, _, _, 32>")]
    searches: BTreeMap<HumanID, crate::map_dynamic::LegacyStagedPropertySearch>,
}

// The untagged runtime starts with the drain cursor's option tag (0 or 1).
const LEGACY_STAGED_SEARCH_RUNTIME: u8 = 0xff;
const STAGED_SEARCH_RUNTIME: u8 = 0xfe;

impl BuildingParking {
    pub(crate) fn construction_layout(&self, id: BuildingID) -> Option<(&ParkingLayout, bool)> {
        self.sites
            .get(&id)
            .map(|site| (&site.layout, !site.closing))
    }

    pub(crate) fn begin_construction_history(&mut self) {
        self.construction_before = Some(BTreeMap::new());
    }

    pub(crate) fn finish_construction_history(
        &mut self,
    ) -> crate::map::RecordPatch<BuildingID, (ParkingLayout, bool)> {
        let changes = self.construction_before.take().unwrap();
        crate::map::RecordPatch(
            changes
                .into_iter()
                .filter_map(|(id, before)| {
                    let after = self
                        .construction_layout(id)
                        .map(|(layout, open)| (layout.clone(), open));
                    (before != after).then_some((id, [before, after]))
                })
                .collect(),
        )
    }

    fn track_construction_site(&mut self, id: BuildingID) {
        if let Some(history) = &mut self.construction_before {
            history.entry(id).or_insert_with(|| {
                self.sites
                    .get(&id)
                    .map(|site| (site.layout.clone(), !site.closing))
            });
        }
    }

    pub(crate) fn save(&self, output: impl std::io::Write) -> std::io::Result<()> {
        if !self.searches.is_empty() {
            Bincode::encode_writer(
                &(self, STAGED_SEARCH_RUNTIME, (self.drain_cursor, &self.searches)),
                output,
            )
        } else if let Some(cursor) = self.drain_cursor {
            Bincode::encode_writer(&(self, cursor), output)
        } else {
            Bincode::encode_writer(self, output)
        }
    }

    pub(crate) fn load(data: &[u8]) -> std::io::Result<Self> {
        if let Ok(parking) = Bincode::decode(data) {
            return Ok(parking);
        }
        if let Ok((mut parking, cursor)) = Bincode::decode::<(Self, VehicleID)>(data) {
            parking.drain_cursor = Some(cursor);
            return Ok(parking);
        }
        if let Ok((mut parking, STAGED_SEARCH_RUNTIME, runtime)) =
            Bincode::decode::<(Self, u8, ParkingRuntime)>(data)
        {
            parking.drain_cursor = runtime.drain_cursor;
            parking.searches = runtime.searches;
            return Ok(parking);
        }
        if let Ok((mut parking, LEGACY_STAGED_SEARCH_RUNTIME, runtime)) =
            Bincode::decode::<(Self, u8, LegacyStagedParkingRuntime)>(data)
        {
            parking.drain_cursor = runtime.drain_cursor;
            parking.searches = runtime
                .searches
                .into_iter()
                .map(|(driver, search)| (driver, search.into()))
                .collect();
            return Ok(parking);
        }
        let (mut parking, runtime): (Self, LegacyParkingRuntime) = Bincode::decode(data)?;
        parking.drain_cursor = runtime.drain_cursor;
        parking.searches = runtime
            .searches
            .into_iter()
            .map(|(driver, search)| (driver, search.into()))
            .collect();
        Ok(parking)
    }

    pub(crate) fn retain_searches(&mut self, world: &World) -> usize {
        self.searches.retain(|&driver, search| {
            world
                .humans
                .get(driver)
                .is_some_and(|human| search.matches(&human.router))
        });
        self.searches.len()
    }

    pub(crate) fn has_search(&self, driver: HumanID) -> bool {
        self.searches.contains_key(&driver)
    }

    pub(crate) fn has_searches(&self) -> bool {
        !self.searches.is_empty()
    }

    pub(crate) fn take_search(
        &mut self,
        driver: HumanID,
    ) -> Option<crate::map_dynamic::PendingPropertySearch> {
        self.searches.remove(&driver)
    }

    pub(crate) fn suspend_search(
        &mut self,
        driver: HumanID,
        search: crate::map_dynamic::PendingPropertySearch,
    ) {
        debug_assert!(self.searches.len() < 32);
        self.searches.insert(driver, search);
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.sites.is_empty()
    }

    pub(crate) fn affected_entrances(
        &self,
        map: &Map,
        roads: &BTreeSet<RoadID>,
        work: &mut usize,
    ) -> Result<Vec<Vec3>, WaterEditError> {
        let mut result = Vec::new();
        let mut seen = BTreeSet::new();
        for &id in roads {
            for &(_, site) in self.mouths.get(&id).into_iter().flatten() {
                spend_water_work(work, 1)?;
                let layout = &self.sites[&site].layout;
                for anchor in layout.anchors().filter(|anchor| anchor.road == id) {
                    if !seen.insert((site, id, anchor.station_cm, anchor.side == RoadSide::Right)) {
                        continue;
                    }
                    if anchor == layout.anchor {
                        result.push(layout.entrance);
                    } else if let Some(road) = map.get(id) {
                        spend_water_work(work, road.points().len())?;
                        let pad = map.surface_lot_footprint(site);
                        let position = pad
                            .and_then(|pad| lot_mouth_position(map, pad, anchor))
                            .or_else(|| curb_edge(map, anchor).map(|(edge, _)| edge));
                        result.extend(position);
                    }
                }
            }
        }
        Ok(result)
    }

    pub(crate) fn site_count(&self) -> usize {
        self.sites.len()
    }

    pub(crate) fn has_site(&self, id: BuildingID) -> bool {
        self.sites.contains_key(&id)
    }

    pub(crate) fn has_runtime_work(&self) -> bool {
        !self.motions.is_empty() || !self.arrivals.is_empty()
    }

    pub(crate) fn fits(
        &self,
        parking: &ParkingManagement,
        layout: &ParkingLayout,
        replacing: Option<BuildingID>,
    ) -> bool {
        self.fits_with(
            layout,
            |id| Some(id) == replacing,
            |spot| parking.is_unreserved(spot),
        )
    }

    pub(crate) fn fits_placement(
        &self,
        parking: &ParkingManagement,
        layout: &ParkingLayout,
        clearing: &BTreeSet<BuildingID>,
    ) -> bool {
        self.fits_with(
            layout,
            |id| clearing.contains(&id),
            |spot| !parking.is_service_reserved(spot),
        )
    }

    fn fits_with(
        &self,
        layout: &ParkingLayout,
        clearing: impl Fn(BuildingID) -> bool,
        available_bay: impl Fn(ParkingSpotID) -> bool,
    ) -> bool {
        (self.sites.len() < MAX_SITES || self.sites.keys().copied().any(&clearing))
            && layout.masks.iter().copied().all(available_bay)
            && layout.anchors().all(|anchor| {
                let station = anchor.station_cm;
                let nearby = station.saturating_sub(MOUTH_SPACING_CM)
                    ..=station.saturating_add(MOUTH_SPACING_CM);
                self.mouths.get(&anchor.road).is_none_or(|mouths| {
                    mouths
                        .range((*nearby.start(), BuildingID::default())..)
                        .take_while(|(station, _)| nearby.contains(station))
                        .all(|&(station, id)| {
                            clearing(id)
                                || self.sites[&id].layout.anchors().all(|other| {
                                    other.road != anchor.road
                                        || other.station_cm != station
                                        || other.side != anchor.side
                                })
                        })
                })
            })
    }

    pub(crate) fn install(
        &mut self,
        id: BuildingID,
        layout: ParkingLayout,
        parking: &mut ParkingManagement,
    ) {
        self.remove_empty(id, parking);
        for &spot in &layout.masks {
            parking.mask(spot);
        }
        for anchor in layout.anchors() {
            self.mouths
                .entry(anchor.road)
                .or_default()
                .insert((anchor.station_cm, id));
        }
        for road in layout.protected_roads() {
            self.surface_roads.entry(road).or_default().insert(id);
        }
        for cell in parking_bounds_cells(&layout.bounds()) {
            self.swept_bounds.entry(cell).or_default().insert(id);
        }
        if layout.kind.is_public() {
            self.public_garages
                .entry(garage_cell(layout.door))
                .or_default()
                .insert(id);
        }
        self.sites.insert(
            id,
            Site {
                layout,
                occupied: BTreeMap::new(),
                held: BTreeMap::new(),
                closing: false,
            },
        );
    }

    pub(crate) fn remove_empty(&mut self, id: BuildingID, parking: &mut ParkingManagement) {
        debug_assert!(!self.busy(id));
        self.track_construction_site(id);
        if let Some(site) = self.sites.remove(&id) {
            for anchor in site.layout.anchors() {
                if let Some(mouths) = self.mouths.get_mut(&anchor.road) {
                    mouths.remove(&(anchor.station_cm, id));
                    if mouths.is_empty() {
                        self.mouths.remove(&anchor.road);
                    }
                }
            }
            for road in site.layout.protected_roads() {
                if let Some(sites) = self.surface_roads.get_mut(&road) {
                    sites.remove(&id);
                    if sites.is_empty() {
                        self.surface_roads.remove(&road);
                    }
                }
            }
            for cell in parking_bounds_cells(&site.layout.bounds()) {
                let occupants = self.swept_bounds.get_mut(&cell).unwrap();
                occupants.remove(&id);
                if occupants.is_empty() {
                    self.swept_bounds.remove(&cell);
                }
            }
            if site.layout.kind.is_public() {
                let cell = garage_cell(site.layout.door);
                let garages = self.public_garages.get_mut(&cell).unwrap();
                garages.remove(&id);
                if garages.is_empty() {
                    self.public_garages.remove(&cell);
                }
            }
            for spot in site.layout.masks {
                parking.unmask(spot);
            }
        }
    }

    pub(crate) fn busy(&self, id: BuildingID) -> bool {
        self.sites
            .get(&id)
            .is_some_and(|site| !site.occupied.is_empty() || !site.held.is_empty())
    }

    pub(crate) fn set_open(&mut self, id: BuildingID, open: bool) -> bool {
        self.track_construction_site(id);
        let Some(site) = self.sites.get_mut(&id) else {
            return false;
        };
        site.closing = !open;
        if open {
            for car in site.occupied.keys() {
                self.closing_cars.remove(car);
            }
        } else {
            self.closing_cars.extend(site.occupied.keys().copied());
            let committed = self.motions.get(&id).map(|motion| motion.car);
            site.held.retain(|car, _| {
                if Some(*car) == committed {
                    true
                } else {
                    self.arrivals.remove(car);
                    false
                }
            });
        }
        if self.closing_cars.is_empty() {
            self.drain_cursor = None;
        }
        true
    }

    pub(crate) fn daily_upkeep(&self, id: BuildingID) -> Option<Money> {
        Some(match self.sites.get(&id)?.layout.kind {
            BuildingParkingKind::PublicGarage(kind) => kind.daily_upkeep(),
            BuildingParkingKind::SurfaceLot(draft) => draft.daily_upkeep(),
            _ => Money::ZERO,
        })
    }

    pub(crate) fn summary(&self, id: BuildingID, world: &World) -> Option<BuildingParkingSummary> {
        let site = self.sites.get(&id)?;
        let layout = &site.layout;
        let daily_upkeep = self.daily_upkeep(id)?;
        Some(BuildingParkingSummary {
            kind: layout.kind,
            capacity: layout.capacity,
            occupied: site.occupied.len() as u16,
            held: site.held.len() as u16,
            missing_owners: site
                .occupied
                .keys()
                .filter(|car| !world.humans.contains_key(self.parked[car].driver))
                .count() as u16,
            entrance: layout.anchor,
            entrance_pos: layout.entrance,
            daily_upkeep,
            open: !site.closing,
        })
    }

    pub(crate) fn owns_stage(&self, car: VehicleID, phase: Option<DrivewayPhase>) -> bool {
        match phase {
            Some(DrivewayPhase::Stored | DrivewayPhase::Exiting) => self.parked.contains_key(&car),
            Some(DrivewayPhase::Entering) => self.arrivals.get(&car).is_some_and(|arrival| {
                self.motions
                    .get(&arrival.site)
                    .is_some_and(|motion| motion.car == car)
            }),
            _ => false,
        }
    }

    pub(crate) fn parked_at(&self, car: VehicleID) -> Option<BuildingID> {
        self.parked.get(&car).map(|occupant| occupant.site)
    }

    pub(crate) fn pedestrian_gate(&self, car: VehicleID) -> Option<Vec3> {
        let layout = &self.sites[&self.parked_at(car)?].layout;
        (layout.kind.stores_inside() || layout.surface.is_some()).then_some(layout.door)
    }

    pub(crate) fn hidden(&self, car: VehicleID) -> bool {
        self.parked_at(car).is_some_and(|site| {
            self.sites[&site].layout.kind.stores_inside()
                && self
                    .motions
                    .get(&site)
                    .is_none_or(|motion| motion.car != car)
        })
    }

    pub(crate) fn release(&self, car: VehicleID) -> Option<DirectedEndpoint> {
        let site = &self.sites[&self.parked_at(car)?];
        Some(site.layout.access(site.occupied[&car]).1)
    }

    pub(crate) fn has_public_parking(&self) -> bool {
        !self.public_garages.is_empty()
    }

    pub(crate) fn is_public_parking(&self, id: BuildingID) -> bool {
        self.sites
            .get(&id)
            .is_some_and(|site| site.layout.kind.is_public())
    }

    pub(crate) fn nearby_public_parking(
        &self,
        destination: Vec3,
        inspections: usize,
    ) -> Vec<BuildingID> {
        if !self.has_public_parking() {
            return Vec::new();
        }
        let radius = 400.0;
        let delta = Vec3::new(radius, radius, 0.0);
        let (left, bottom) = garage_cell(destination - delta);
        let (right, top) = garage_cell(destination + delta);
        let center = garage_cell(destination);
        let mut cells: Vec<_> = (bottom..=top)
            .flat_map(|y| (left..=right).map(move |x| (x, y)))
            .collect();
        cells
            .sort_unstable_by_key(|&(x, y)| ((x - center.0).abs().max((y - center.1).abs()), x, y));
        let mut garages: Vec<_> = cells
            .into_iter()
            .filter_map(|cell| self.public_garages.get(&cell))
            .flatten()
            .take(inspections)
            .filter_map(|&id| {
                let site = &self.sites[&id];
                site.free_slot()?;
                let door = site.layout.door;
                let distance = door.distance2(destination);
                (distance <= radius.powi(2) && (door.z - destination.z).abs() < 4.0)
                    .then_some((ordered_float::OrderedFloat(distance), id))
            })
            .collect();
        garages.sort_unstable();
        garages.into_iter().take(4).map(|(_, id)| id).collect()
    }

    /// The nearest public garage or lot with room that is within walking distance of
    /// `destination`. Drivers try it before the curb, since it was built to serve the area.
    pub(crate) fn preferred_public_parking(&self, destination: Vec3) -> Option<BuildingID> {
        self.nearby_public_parking(destination, 16)
            .into_iter()
            .find(|id| {
                self.sites[id].layout.door.distance2(destination)
                    <= PUBLIC_PARKING_PREFERENCE.powi(2)
            })
    }

    pub(crate) fn surface_free_slots(&self, id: BuildingID) -> Option<Vec<u8>> {
        let site = self.sites.get(&id)?;
        site.layout.surface.as_ref()?;
        if site.closing {
            return Some(Vec::new());
        }
        let mut taken = [false; 192];
        for &slot in site.held.values().chain(site.occupied.values()) {
            taken[usize::from(slot)] = true;
        }
        Some(
            taken
                .into_iter()
                .take(usize::from(site.layout.capacity))
                .enumerate()
                .filter_map(|(slot, taken)| (!taken).then_some(slot as u8))
                .collect(),
        )
    }

    pub(crate) fn arrival_target(
        &self,
        id: BuildingID,
        car: VehicleID,
        slot: Option<u8>,
    ) -> Option<(u8, DirectedEndpoint, Vec3)> {
        let site = self.sites.get(&id)?;
        let slot = match slot {
            Some(slot) if site.slot_available(slot) => slot,
            Some(_) => return None,
            None => site.free_slot()?,
        };
        let path = site.layout.path(slot);
        site.sweep_clear(&path.into, car).then_some((
            slot,
            site.layout.access(slot).0,
            site.layout.door,
        ))
    }

    pub(crate) fn hold(
        &mut self,
        site: BuildingID,
        slot: u8,
        driver: HumanID,
        car: VehicleID,
    ) -> bool {
        let Some(target) = self.sites.get_mut(&site) else {
            return false;
        };
        if !target.slot_available(slot) {
            return false;
        }
        if self.arrivals.len() == MAX_LIVE_CLAIMS
            || self.parked.len() + self.arrivals.len() >= MAX_LIVE_CLAIMS
            || self.arrivals.contains_key(&car)
            || self
                .parked
                .get(&car)
                .is_some_and(|occupant| occupant.site == site)
        {
            return false;
        }
        self.sites.get_mut(&site).unwrap().held.insert(car, slot);
        self.arrivals.insert(car, Arrival { site, driver });
        true
    }

    pub(crate) fn is_moving(&self, car: VehicleID) -> bool {
        self.parked_at(car)
            .or_else(|| self.arrivals.get(&car).map(|arrival| arrival.site))
            .and_then(|site| self.motions.get(&site))
            .is_some_and(|motion| motion.car == car)
    }

    pub(crate) fn next_closing_owner(&mut self) -> Option<(HumanID, VehicleID, BuildingID, Vec3)> {
        use std::ops::Bound::{Excluded, Unbounded};
        let car = self
            .drain_cursor
            .and_then(|cursor| {
                self.closing_cars
                    .range((Excluded(cursor), Unbounded))
                    .next()
            })
            .or_else(|| self.closing_cars.first())
            .copied()?;
        self.drain_cursor = Some(car);
        let occupant = &self.parked[&car];
        Some((
            occupant.driver,
            car,
            occupant.site,
            self.sites[&occupant.site].layout.door,
        ))
    }

    pub(crate) fn closing_car_count(&self) -> usize {
        self.closing_cars.len()
    }

    pub(crate) fn has_arrival(&self, car: VehicleID, site: BuildingID, driver: HumanID) -> bool {
        self.arrivals
            .get(&car)
            .is_some_and(|hold| hold.site == site && hold.driver == driver)
            && self.sites.get(&site).is_some_and(|site| !site.closing)
    }

    pub(crate) fn owner_dropped(&mut self, car: VehicleID) -> bool {
        let committed_ingress = self.arrivals.get(&car).is_some_and(|arrival| {
            self.motions
                .get(&arrival.site)
                .is_some_and(|motion| motion.car == car)
        });
        if !committed_ingress {
            self.release_arrival(car);
        }
        committed_ingress || self.parked.contains_key(&car)
    }

    fn remove_motion(&mut self, id: BuildingID) -> Option<Motion> {
        let motion = self.motions.remove(&id)?;
        if let Some(route) = &motion.departure {
            unindex_departure(&mut self.departing_lanes, id, route);
        }
        Some(motion)
    }

    pub(crate) fn departure_uses(&self, road: &crate::map::Road) -> bool {
        road.lanes_iter()
            .any(|(lane, _)| self.departing_lanes.contains_key(&lane))
    }

    pub(crate) fn vehicle_removed(&mut self, car: VehicleID) {
        self.closing_cars.remove(&car);
        self.release_arrival(car);
        if let Some(occupant) = self.parked.remove(&car) {
            self.sites
                .get_mut(&occupant.site)
                .unwrap()
                .occupied
                .remove(&car);
            if self
                .motions
                .get(&occupant.site)
                .is_some_and(|motion| motion.car == car)
            {
                self.remove_motion(occupant.site);
            }
        }
    }

    pub(crate) fn release_arrival(&mut self, car: VehicleID) {
        if let Some(arrival) = self.arrivals.remove(&car) {
            self.sites.get_mut(&arrival.site).unwrap().held.remove(&car);
            if self
                .motions
                .get(&arrival.site)
                .is_some_and(|motion| motion.car == car)
            {
                self.remove_motion(arrival.site);
            }
        }
    }

    pub(crate) fn start_arrival(
        &mut self,
        map: &Map,
        admission: &crate::transportation::junction_admission::JunctionAdmission,
        grid: &mut TransportGrid,
        car: VehicleID,
        actor: &mut crate::world::VehicleEnt,
    ) -> bool {
        let Some(arrival) = self.arrivals.get(&car) else {
            return false;
        };
        let id = arrival.site;
        let site = &self.sites[&id];
        let slot = site.held[&car];
        let path = site.layout.path(slot);
        if site.closing
            || self.motions.contains_key(&id)
            || actor.collider.is_none()
            || actor.speed.0.abs() > 0.2
            || site
                .layout
                .access(slot)
                .0
                .transform(map)
                .is_none_or(|approach| actor.trans.pos.distance2(approach.pos) > 1.5_f32.powi(2))
            || !admission.unreserved_vehicle_step_clear(
                map,
                actor.trans,
                path.into.pose(0),
                CAR_RADIUS,
            )
            || !path.into.clear_of_minis(map, admission)
            || !site.sweep_clear(&path.into, car)
            || path.into.occupied(grid, actor.collider)
        {
            return false;
        }
        actor.trans = path.into.pose(0);
        actor.it = Itinerary::at_driveway(DrivewayPhase::Entering);
        sync_actor(grid, actor);
        self.motions.insert(
            id,
            Motion {
                car,
                tick: 0,
                departure: None,
            },
        );
        true
    }

    pub(crate) fn start_departure(
        &mut self,
        map: &Map,
        admission: &crate::transportation::junction_admission::JunctionAdmission,
        grid: &mut TransportGrid,
        car: VehicleID,
        actor: &mut crate::world::VehicleEnt,
        route: DirectedPlan,
    ) -> bool {
        let Some(id) = self.parked_at(car) else {
            return false;
        };
        let site = &self.sites[&id];
        let slot = site.occupied[&car];
        let path = site.layout.path(slot);
        if self.motions.contains_key(&id)
            || route.origin() != site.layout.access(slot).1
            || !path.out.clear_of_minis(map, admission)
            || !site.sweep_clear(&path.out, car)
            || path.out.occupied(grid, None)
        {
            return false;
        }
        actor.trans = path.out.pose(0);
        let collider = Transporter(grid.insert(
            actor.trans.pos.xy(),
            TransportState {
                dir: actor.trans.dir.xy(),
                height: actor.trans.pos.z,
                radius: CAR_RADIUS,
                group: TransportationGroup::Vehicles,
                ..Default::default()
            },
        ));
        grid.bind_collider(
            collider,
            crate::transportation::TraversalOwner::Vehicle(car),
        );
        actor.collider = Some(collider);
        actor.vehicle.state = VehicleState::Driving;
        actor.it = Itinerary::at_driveway(DrivewayPhase::Exiting);
        index_departure(&mut self.departing_lanes, id, &route);
        self.motions.insert(
            id,
            Motion {
                car,
                tick: 0,
                departure: Some(route),
            },
        );
        true
    }

    pub(crate) fn has_crossing(&self) -> bool {
        !self.motions.is_empty()
    }

    pub(crate) fn active_sweeps(&self) -> impl Iterator<Item = (VehicleID, &Sweep)> + '_ {
        self.motions.iter().map(|(&id, motion)| {
            let site = &self.sites[&id];
            let sweep = if motion.departure.is_some() {
                &site.layout.paths[usize::from(site.occupied[&motion.car])].out
            } else {
                &site.layout.paths[usize::from(site.held[&motion.car])].into
            };
            (motion.car, sweep)
        })
    }

    pub(crate) fn update(
        &mut self,
        map: &Map,
        admission: &crate::transportation::junction_admission::JunctionAdmission,
        world: &mut World,
        grid: &mut TransportGrid,
        mut recover: impl FnMut(VehicleID, Vec3),
    ) {
        self.motions.retain(|id, motion| {
            let site = self.sites.get_mut(id).unwrap();
            let Some(actor) = world.vehicles.get_mut(motion.car) else {
                if let Some(route) = &motion.departure {
                    unindex_departure(&mut self.departing_lanes, *id, route);
                }
                return false;
            };
            let path = if motion.departure.is_some() {
                site.layout.path(site.occupied[&motion.car]).out
            } else {
                site.layout.path(site.held[&motion.car]).into
            };
            let next = path.pose(motion.tick + 1);
            if !admission.unreserved_vehicle_step_clear(map, actor.trans, next, CAR_RADIUS) {
                return true;
            }
            motion.tick += 1;
            actor.trans = next;
            if motion.tick < MOTION_TICKS {
                sync_actor(grid, actor);
                return true;
            }
            if let Some(route) = motion.departure.take() {
                unindex_departure(&mut self.departing_lanes, *id, &route);
                let occupant = self.parked.remove(&motion.car).unwrap();
                site.occupied.remove(&motion.car);
                self.closing_cars.remove(&motion.car);
                if world
                    .humans
                    .get(occupant.driver)
                    .is_some_and(|human| human.router.personal_car == Some(motion.car))
                {
                    actor.it = route.into_itinerary();
                } else {
                    actor.it = Itinerary::NONE;
                    recover(motion.car, site.layout.door);
                }
                sync_actor(grid, actor);
            } else {
                let arrival = self.arrivals.remove(&motion.car).unwrap();
                let slot = site.held.remove(&motion.car).unwrap();
                site.occupied.insert(motion.car, slot);
                self.parked.insert(
                    motion.car,
                    Occupant {
                        site: *id,
                        driver: arrival.driver,
                    },
                );
                if site.closing {
                    self.closing_cars.insert(motion.car);
                }
                if let Some(collider) = actor.collider.take() {
                    grid.remove_maintain(collider.0);
                }
                actor.vehicle.state = VehicleState::ParkedAtDepot;
                actor.it = Itinerary::at_driveway(DrivewayPhase::Stored);
            }
            false
        });
        self.arrivals.retain(|&car, arrival| {
            let live_route = world
                .humans
                .get(arrival.driver)
                .is_some_and(|human| human.router.has_property_arrival(car, arrival.site));
            if live_route
                || self
                    .motions
                    .get(&arrival.site)
                    .is_some_and(|m| m.car == car)
            {
                return true;
            }
            self.sites.get_mut(&arrival.site).unwrap().held.remove(&car);
            false
        });
    }

    pub(crate) fn protects_surface_road(&self, road: RoadID) -> bool {
        self.surface_roads.contains_key(&road)
    }

    /// Some entrance on `road` lies within `radius_cm` of `station_cm`.
    pub(crate) fn entrance_within(&self, road: RoadID, station_cm: u32, radius_cm: u32) -> bool {
        let first = station_cm.saturating_sub(radius_cm);
        let last = station_cm.saturating_add(radius_cm);
        self.mouths.get(&road).is_some_and(|mouths| {
            mouths
                .range((first, BuildingID::default())..)
                .next()
                .is_some_and(|&(station, _)| station <= last)
        })
    }

    pub(crate) fn protects_non_surface_road(&self, road: RoadID, retire_vacant: bool) -> bool {
        self.mouths.get(&road).is_some_and(|mouths| {
            mouths.iter().any(|&(_, id)| {
                let site = &self.sites[&id];
                !matches!(site.layout.kind, BuildingParkingKind::SurfaceLot(_))
                    && (!retire_vacant || site.layout.kind.is_public() || self.busy(id))
            })
        })
    }

    pub(crate) fn roundabout_access_blockers(
        &self,
        roads: &BTreeSet<RoadID>,
        footprint: &geom::Polygon,
    ) -> BTreeSet<BuildingID> {
        roads
            .iter()
            .flat_map(|road| {
                self.mouths
                    .get(road)
                    .into_iter()
                    .flatten()
                    .map(|&(_, site)| site)
                    .chain(self.surface_roads.get(road).into_iter().flatten().copied())
            })
            .filter(|site| footprint.intersects(&self.sites[site].layout.bounds()))
            .collect()
    }

    pub(crate) fn private_sites_on(&self, roads: &BTreeSet<RoadID>) -> BTreeSet<BuildingID> {
        roads
            .iter()
            .flat_map(|road| self.mouths.get(road).into_iter().flatten())
            .filter_map(|&(_, id)| (!self.sites[&id].layout.kind.is_public()).then_some(id))
            .collect()
    }

    pub(crate) fn stored_cars_at<'a>(
        &'a self,
        sites: &'a BTreeSet<BuildingID>,
    ) -> impl Iterator<Item = VehicleID> + 'a {
        sites
            .iter()
            .filter_map(|id| self.sites.get(id))
            .flat_map(|site| site.occupied.keys().copied())
    }

    pub(crate) fn evacuate_site(&mut self, id: BuildingID) -> Vec<(VehicleID, HumanID, bool)> {
        let Some(site) = self.sites.get(&id) else {
            return Vec::new();
        };
        let actors: Vec<_> = site
            .occupied
            .keys()
            .map(|&car| (car, self.parked[&car].driver, true))
            .chain(
                site.held
                    .keys()
                    .map(|&car| (car, self.arrivals[&car].driver, false)),
            )
            .collect();
        for &(car, _, _) in &actors {
            self.vehicle_removed(car);
        }
        actors
    }

    pub(crate) fn guard_surface_demolition(
        &self,
        map: &Map,
        edit: crate::map::ProjectKind,
        remaining: &mut usize,
    ) -> Result<(), crate::world_command::Rejection> {
        use crate::world_command::Rejection;

        if !self.sites.values().any(|site| site.layout.kind.is_public()) {
            return Ok(());
        }
        let mut work = super::WaterTopologyWork::new();
        work.remaining = *remaining;
        let clips = super::demolition_road_clips(map, &[edit], &mut work.geometry());
        *remaining = work.remaining;
        for (id, clip) in clips.map_err(Rejection::water_connection_error)? {
            let public_garage = self.mouths.get(&id).is_some_and(|mouths| {
                mouths.iter().any(|&(_, site)| {
                    matches!(
                        self.sites[&site].layout.kind,
                        BuildingParkingKind::PublicGarage(_)
                    )
                })
            });
            if (self.protects_surface_road(id) || public_garage)
                && clip.as_ref().is_none_or(|clip| {
                    clip.as_slice() != map.roads()[id].interfaced_points().as_slice()
                })
            {
                return Err(Rejection::ParkingLotAccess);
            }
        }
        Ok(())
    }

    pub(crate) fn protected_motion_roads(
        &self,
        map: &Map,
        roads: &mut BTreeSet<RoadID>,
        remaining: &mut usize,
    ) -> Result<(), crate::map::WaterEditError> {
        crate::map::spend_water_work(remaining, self.motions.len())?;
        for route in self
            .motions
            .values()
            .filter_map(|motion| motion.departure.as_ref())
        {
            for road in route.roads(map) {
                crate::map::spend_water_work(remaining, 1)?;
                roads.insert(road);
            }
        }
        Ok(())
    }

    pub(crate) fn departures_on_lanes(
        &self,
        lanes: impl Iterator<Item = LaneID>,
    ) -> BTreeSet<BuildingID> {
        lanes
            .filter_map(|lane| self.departing_lanes.get(&lane))
            .flatten()
            .copied()
            .collect()
    }

    #[cfg(test)]
    pub(crate) fn take_departure_reconcile_visits() -> usize {
        DEPARTURE_RECONCILE_VISITS.take()
    }

    /// Cancel an egress whose saved route can no longer be loaded. The car
    /// still owns its original stall until the maneuver finishes.
    pub(crate) fn unwind_invalid_departures(
        &mut self,
        map: &Map,
        world: &mut World,
        grid: &mut TransportGrid,
        affected: Option<&BTreeSet<BuildingID>>,
    ) -> Vec<(HumanID, Vec3)> {
        let invalid_departure = |(&id, motion): (&BuildingID, &Motion)| {
            #[cfg(test)]
            DEPARTURE_RECONCILE_VISITS.set(DEPARTURE_RECONCILE_VISITS.get() + 1);
            let route = motion.departure.as_ref()?;
            let site = &self.sites[&id];
            let slot = site.occupied[&motion.car];
            (!route.valid(map) || route.origin() != site.layout.access(slot).1).then_some(id)
        };
        let invalid: Vec<_> = match affected {
            Some(sites) => sites
                .iter()
                .filter_map(|id| self.motions.get(id).map(|motion| (id, motion)))
                .filter_map(invalid_departure)
                .collect(),
            None => self.motions.iter().filter_map(invalid_departure).collect(),
        };
        let mut interrupted = Vec::with_capacity(invalid.len());
        for id in invalid {
            let motion = self.remove_motion(id).unwrap();
            let site = &self.sites[&id];
            let slot = site.occupied[&motion.car];
            let actor = &mut world.vehicles[motion.car];
            if let Some(collider) = actor.collider.take() {
                grid.remove_maintain(collider.0);
            }
            actor.trans = site.layout.path(slot).into.pose(MOTION_TICKS);
            actor.it = Itinerary::at_driveway(DrivewayPhase::Stored);
            actor.vehicle.state = VehicleState::ParkedAtDepot;
            actor.speed.0 = 0.0;
            let driver = self.parked[&motion.car].driver;
            interrupted.push((driver, site.layout.door));
            self.release_arrival(motion.car);
            self.searches.remove(&driver);
        }
        interrupted
    }

    pub(crate) fn held_access(&self, car: VehicleID) -> Option<DirectedEndpoint> {
        let site = self.sites.get(&self.arrivals.get(&car)?.site)?;
        Some(site.layout.access(*site.held.get(&car)?).0)
    }

    pub(crate) fn stored_access(&self, car: VehicleID) -> Option<DirectedEndpoint> {
        let site = self.sites.get(&self.parked_at(car)?)?;
        Some(site.layout.access(*site.occupied.get(&car)?).1)
    }

    pub(crate) fn retire_invalidated_vacant(
        &mut self,
        map: &mut Map,
        affected: &BTreeSet<RoadID>,
        parking: &mut ParkingManagement,
    ) {
        let vacant: Vec<_> = affected
            .iter()
            .filter_map(|road| self.mouths.get(road))
            .flatten()
            .map(|&(_, id)| id)
            .filter(|&id| self.can_retire(map, id))
            .collect();
        for id in vacant {
            self.retire(map, id, parking);
        }
    }

    fn can_retire(&self, map: &Map, id: BuildingID) -> bool {
        let layout = &self.sites[&id].layout;
        let anchor = layout.anchor;
        !self.busy(id)
            && !layout.kind.is_public()
            && (map.pick_curb(anchor.road, anchor.side, anchor.station_cm) != Some(anchor)
                || layout.masks.iter().any(|&mask| !map.parking.contains(mask)))
    }

    fn retire(&mut self, map: &mut Map, id: BuildingID, parking: &mut ParkingManagement) {
        self.remove_empty(id, parking);
        if let Some(building) = map.buildings.get(id) {
            map.subscribers
                .dispatch(crate::map::UpdateType::Building, building);
        }
    }

    pub(crate) fn reanchor(
        &mut self,
        map: &mut Map,
        rebase: ParkingRebase,
        parking: &mut ParkingManagement,
        world: &mut World,
        grid: &mut TransportGrid,
    ) {
        let mut moved = false;
        for (id, (layout, geometry)) in rebase.layouts {
            if let Some(geometry) = geometry {
                map.install_surface_geometry(id, geometry);
                self.replace_surface(id, layout, parking);
            } else {
                self.replace_layout(id, layout, parking);
            }
            moved |= self.align_layout_actors(id, world, grid);
        }
        for id in rebase.retire {
            self.retire(map, id, parking);
        }
        for road in rebase.failed_roads {
            if self.mouths.contains_key(&road) {
                log::error!("parking entrances on {road:?} could not follow a road edit");
            }
        }
        if moved {
            grid.maintain_deterministic();
        }
    }

    fn align_layout_actors(
        &self,
        id: BuildingID,
        world: &mut World,
        grid: &mut TransportGrid,
    ) -> bool {
        let site = &self.sites[&id];
        let motion = self.motions.get(&id);
        let occupants = site.occupied.iter().map(|(&car, &slot)| {
            let path = site.layout.path(slot);
            let at = motion.filter(|motion| motion.car == car).map_or_else(
                || path.into.pose(MOTION_TICKS),
                |motion| path.out.pose(motion.tick),
            );
            (car, at)
        });
        let entering = motion
            .filter(|motion| motion.departure.is_none())
            .map(|motion| {
                let path = site.layout.path(site.held[&motion.car]);
                (motion.car, path.into.pose(motion.tick))
            });
        let mut moved = false;
        for (car, at) in occupants.chain(entering) {
            if let Some(actor) = world
                .vehicles
                .get_mut(car)
                .filter(|actor| actor.trans != at)
            {
                actor.trans = at;
                sync_actor(grid, actor);
                moved |= actor.collider.is_some();
            }
        }
        moved
    }

    /// Some entrance, gate or frontage of a site lies on one of `roads`.
    pub(crate) fn touches_roads(&self, roads: &BTreeSet<RoadID>) -> bool {
        roads
            .iter()
            .any(|road| self.mouths.contains_key(road) || self.surface_roads.contains_key(road))
    }

    /// Prepare layouts whose anchors went stale and refuse edits that would strand
    /// public or occupied parking. Install surface geometry on the copy as it is
    /// found so later lots are checked with the earlier ones in place.
    pub(crate) fn prepare_rebase(
        &self,
        map: &mut Map,
        reach: &BTreeSet<RoadID>,
        parking: &ParkingManagement,
        remaining: &mut usize,
    ) -> Result<ParkingRebase, Rejection> {
        spend_parking_work(remaining, reach.len())?;
        let mut stale = BTreeSet::new();
        for &road in reach {
            let gone = map.get(road).is_none();
            for &(_, id) in self.mouths.get(&road).into_iter().flatten() {
                let anchor = self.sites[&id].layout.anchor;
                spend_parking_work(remaining, rebase_road_work(map, road))?;
                if gone
                    || map.pick_curb(anchor.road, anchor.side, anchor.station_cm) != Some(anchor)
                {
                    stale.insert(id);
                }
            }
            for &id in self.surface_roads.get(&road).into_iter().flatten() {
                if let BuildingParkingKind::SurfaceLot(draft) = self.sites[&id].layout.kind {
                    for road in draft
                        .protected_roads()
                        .chain(draft.mouths.iter().flatten().map(|mouth| mouth.at.road))
                    {
                        spend_parking_work(remaining, rebase_road_work(map, road))?;
                    }
                    if surface_anchors_stale(map, draft) {
                        stale.insert(id);
                    }
                }
            }
        }
        let mut rebase = ParkingRebase::default();
        for id in stale {
            let layout = &self.sites[&id].layout;
            let replacement = if matches!(layout.kind, BuildingParkingKind::SurfaceLot(_)) {
                match self.rebased_surface(map, parking, id, remaining) {
                    Ok((pad, layout)) => {
                        let geometry = layout.surface_geometry(pad);
                        map.install_surface_geometry(id, geometry.clone());
                        Some((layout, Some(geometry)))
                    }
                    Err(Rejection::RoadWorkLimit | Rejection::WaterWorkLimit) => {
                        return Err(Rejection::RoadWorkLimit);
                    }
                    Err(_) => None,
                }
            } else {
                self.rebased(map, parking, id, remaining)?
                    .map(|layout| (layout, None))
            };
            if let Some(replacement) = replacement {
                rebase.layouts.insert(id, replacement);
            } else {
                let road = layout.anchor.road;
                spend_parking_work(remaining, rebase_road_work(map, road) + layout.masks.len())?;
                if !self.can_retire(map, id) {
                    return Err(Rejection::ParkingEntranceTooClose);
                }
                rebase.failed_roads.insert(road);
            }
        }
        for &road in &rebase.failed_roads {
            for &(_, id) in self.mouths.get(&road).into_iter().flatten() {
                let layout = &self.sites[&id].layout;
                spend_parking_work(remaining, rebase_road_work(map, road) + layout.masks.len())?;
                if !rebase.layouts.contains_key(&id) && self.can_retire(map, id) {
                    rebase.retire.insert(id);
                }
            }
        }
        Ok(rebase)
    }

    /// The surface lot `id` hung on the roads that now carry its frontage, entrances and gate,
    /// if they offer the same paving, stalls and driving paths.
    fn rebased_surface(
        &self,
        map: &Map,
        parking: &ParkingManagement,
        id: BuildingID,
        remaining: &mut usize,
    ) -> Result<(LotFootprint, ParkingLayout), Rejection> {
        let invalid = Rejection::ParkingEntranceTooClose;
        let old = &self.sites[&id].layout;
        let BuildingParkingKind::SurfaceLot(draft) = old.kind else {
            return Err(invalid);
        };
        let building = map.get(id).ok_or(invalid)?;
        let pad = map.surface_lot_footprint(id).ok_or(invalid)?;
        let access = old.surface.as_ref().ok_or(invalid)?;
        let mut fresh = draft;
        if draft.frame.curb().is_some() {
            fresh.frame = rebased_frame(map, draft.frame, pad, draft.width_blocks, remaining)?
                .ok_or(invalid)?;
        }
        // The layout lists the entrances in draft order, or sorted by their curb for grids.
        let mut slots: Vec<usize> = (0..2).filter(|&i| draft.mouths[i].is_some()).collect();
        if pad.grid() {
            slots.sort_unstable_by_key(|&i| {
                let at = draft.mouths[i].map(|mouth| mouth.at);
                at.map(|at| (at.road, at.side as u8, at.station_cm))
            });
        }
        if slots.len() != access.apron.len() {
            return Err(invalid);
        }
        for (&slot, &[edge, apron]) in slots.iter().zip(&access.apron) {
            let inward = (apron - edge).xy().try_normalize().ok_or(invalid)?;
            let at = curb_anchor_at(map, edge.xy(), inward, remaining)?.ok_or(invalid)?;
            fresh.mouths[slot] = Some(LotMouth {
                at,
                ..draft.mouths[slot].ok_or(invalid)?
            });
        }
        if let Some(PathEndpoint::Sidewalk(_)) = draft.foot_gate {
            fresh.foot_gate = Some(PathEndpoint::Sidewalk(
                sidewalk_anchor_near(map, old.door, remaining)?.ok_or(invalid)?,
            ));
        }
        if let Some(at) = fresh.frame.curb() {
            spend_parking_work(remaining, rebase_road_work(map, at.road))?;
        }
        let fresh_pad = lot_footprint(map, fresh.frame, fresh.width_blocks).ok_or(invalid)?;
        if !fresh_pad.matches(pad)
            || building.connected_road
                != fresh
                    .mouths
                    .iter()
                    .flatten()
                    .next()
                    .map(|mouth| mouth.at.road)
        {
            return Err(invalid);
        }
        let layout = prepare_surface_layout(map, fresh, fresh_pad, Some(id), remaining)?;
        let same = |a: &Sweep, b: &Sweep| {
            a.points
                .iter()
                .zip(&b.points)
                .all(|(p, q)| p.distance2(*q) < RESTORE_TOLERANCE * RESTORE_TOLERANCE)
        };
        (layout.paths.len() == old.paths.len()
            && layout.capacity == old.capacity
            && layout.door.distance2(old.door) < RESTORE_TOLERANCE * RESTORE_TOLERANCE
            && layout.masks.iter().all(|&spot| parking.is_unreserved(spot))
            && layout
                .paths
                .iter()
                .zip(&old.paths)
                .all(|(a, b)| same(&a.into, &b.into) && same(&a.out, &b.out)))
        .then_some((fresh_pad, layout))
        .ok_or(invalid)
    }

    fn replace_surface(
        &mut self,
        id: BuildingID,
        layout: ParkingLayout,
        parking: &mut ParkingManagement,
    ) {
        let before: Vec<_> = self.sites[&id].layout.protected_roads().collect();
        self.replace_layout(id, layout, parking);
        for road in before {
            if let Some(sites) = self.surface_roads.get_mut(&road) {
                sites.remove(&id);
                if sites.is_empty() {
                    self.surface_roads.remove(&road);
                }
            }
        }
        for road in self.sites[&id].layout.protected_roads() {
            self.surface_roads.entry(road).or_default().insert(id);
        }
    }

    /// A new road or footpath may join the road at `station_cm` only if no surface lot has its
    /// frontage or pedestrian gate within `reach_cm` of that point: the lots follow the split
    /// roads, but only where the split leaves their geometry as it was.
    pub(crate) fn surface_clear(
        &self,
        road: RoadID,
        station_cm: u32,
        reach_cm: u32,
    ) -> Result<(), crate::world_command::Rejection> {
        use crate::world_command::Rejection;
        let near = |anchor: CurbAnchor, extra: u32| {
            anchor.road == road
                && anchor.station_cm.abs_diff(station_cm) <= reach_cm.saturating_add(extra)
        };
        for id in self.surface_roads.get(&road).into_iter().flatten() {
            let BuildingParkingKind::SurfaceLot(draft) = self.sites[id].layout.kind else {
                continue;
            };
            let half_width_cm = u32::from(draft.width_blocks) * 400;
            if draft.frame.curb().is_some_and(|at| near(at, half_width_cm)) {
                return Err(Rejection::ParkingEntranceTooClose);
            }
            if draft.mouths.iter().flatten().any(|mouth| near(mouth.at, 0)) {
                return Err(Rejection::ParkingEntranceTooClose);
            }
            match draft.foot_gate {
                Some(PathEndpoint::Sidewalk(at)) if near(at, 0) => {
                    return Err(Rejection::ParkingEntranceTooClose)
                }
                Some(PathEndpoint::Sidewalk(_)) | None => {}
                Some(other) if other.road() == Some(road) => {
                    return Err(Rejection::ParkingLotAccess)
                }
                Some(_) => {}
            }
        }
        Ok(())
    }

    /// The layout of site `id` on the road that now carries its entrance, if that road offers
    /// exactly the same driveway.
    fn rebased(
        &self,
        map: &Map,
        parking: &ParkingManagement,
        id: BuildingID,
        remaining: &mut usize,
    ) -> Result<Option<ParkingLayout>, Rejection> {
        let old = &self.sites[&id].layout;
        let (Some(building), Some(first)) = (map.get(id), old.paths.first()) else {
            return Ok(None);
        };
        let Some(outward) = (*first.out.points.last().unwrap() - first.into.points[0])
            .xy()
            .try_normalize()
            .map(Vec2::perpendicular)
        else {
            return Ok(None);
        };
        let entrance = old.entrance.xy();
        // Every road the entrance could now be on is tried, in road order, until one carries
        // exactly the same driveway: which road a spatial query meets first decides nothing.
        reserve_rebase_query(map, entrance, remaining)?;
        let mut candidates = BTreeMap::new();
        for kind in map
            .spatial_map()
            .query_around(entrance, 16.0, ProjectFilter::ROAD)
        {
            let crate::map::ProjectKind::Road(road_id) = kind else {
                continue;
            };
            spend_parking_work(remaining, rebase_road_work(map, road_id))?;
            let anchor = (|| {
                let road = map.get(road_id)?;
                let center = entrance - outward * road.width * 0.5;
                let (projected, end) = road.points().project_segment_2d(center);
                if projected.xy().distance(center) > 0.05 {
                    return None;
                }
                let tangent = (road.points()[end] - road.points()[end.checked_sub(1)?])
                    .xy()
                    .try_normalize()?;
                let side = if tangent.perpendicular().dot(entrance - projected.xy()) > 0.0 {
                    RoadSide::Right
                } else {
                    RoadSide::Left
                };
                // A merge can reverse the road, which swaps what left and right mean.
                map.pick_curb(road_id, side, Map::road_station_cm(road, center)?)
            })();
            if let Some(anchor) = anchor {
                candidates.insert(road_id, anchor);
            }
        }
        let same = |a: &Sweep, b: &Sweep| {
            a.points
                .iter()
                .zip(&b.points)
                .all(|(p, q)| p.distance2(*q) < 0.05_f32.powi(2))
        };
        let Some(anchor) = building
            .connected_road
            .and_then(|road| candidates.remove(&road))
        else {
            return Ok(None);
        };
        let paths = old.paths.len();
        spend_parking_work(
            remaining,
            rebase_road_work(map, anchor.road)
                .saturating_mul(4)
                .saturating_add(paths.saturating_mul(paths + 12) * first.into.points.len()),
        )?;
        Ok((|| {
            let expected = LayoutDraft {
                kind: old.kind,
                anchor,
                parcel: building.obb,
                solid: parking_solid(map, building, old, anchor).ok()?,
                door: building.door_pos,
                depth: old.depth,
                capacity: old.capacity,
            }
            .prepare(map)
            .ok()?;
            (expected.paths.len() == old.paths.len()
                // Curb bays are laid out again along the new roads; the bays the driveway
                // masks follow, as long as no parked car sits on one of them.
                && expected.masks.iter().all(|&spot| parking.is_unreserved(spot))
                && expected.capacity == old.capacity
                && expected
                    .paths
                    .iter()
                    .zip(&old.paths)
                    .all(|(a, b)| same(&a.into, &b.into) && same(&a.out, &b.out)))
            .then_some(expected)
        })())
    }

    pub(crate) fn is_moving_at(&self, id: BuildingID) -> bool {
        self.motions.contains_key(&id)
    }

    pub(crate) fn relocate_garage(
        &mut self,
        id: BuildingID,
        layout: ParkingLayout,
        parking: &mut ParkingManagement,
    ) -> Vec<(VehicleID, HumanID, geom::Transform)> {
        let Some(site) = self.sites.get(&id) else {
            self.install(id, layout, parking);
            return Vec::new();
        };
        debug_assert!(!self.is_moving_at(id));
        let old_cell = garage_cell(site.layout.door);
        let new_cell = garage_cell(layout.door);
        let approaching: Vec<_> = site.held.keys().copied().collect();
        for car in approaching {
            // The old approach ends at the old curb. Its driver can plan again.
            self.release_arrival(car);
        }
        if old_cell != new_cell {
            let old = self.public_garages.get_mut(&old_cell).unwrap();
            old.remove(&id);
            if old.is_empty() {
                self.public_garages.remove(&old_cell);
            }
            self.public_garages.entry(new_cell).or_default().insert(id);
        }
        self.replace_layout(id, layout, parking);
        let site = &self.sites[&id];
        site.occupied
            .iter()
            .map(|(&car, &slot)| {
                let pose = site.layout.path(slot).into.pose(MOTION_TICKS);
                (car, self.parked[&car].driver, pose)
            })
            .collect()
    }

    fn replace_layout(
        &mut self,
        id: BuildingID,
        layout: ParkingLayout,
        parking: &mut ParkingManagement,
    ) {
        self.track_construction_site(id);
        let Some(site) = self.sites.get_mut(&id) else {
            return;
        };
        let old = std::mem::replace(&mut site.layout, layout);
        for &spot in &old.masks {
            parking.unmask(spot);
        }
        for &spot in &site.layout.masks {
            parking.mask(spot);
        }
        let (old_bounds, new_bounds) = (old.bounds(), site.layout.bounds());
        // Every entrance of a lot is indexed, not only the first: the guards that keep roads
        // clear of entrances read this index.
        for anchor in old.anchors() {
            if let Some(mouths) = self.mouths.get_mut(&anchor.road) {
                mouths.remove(&(anchor.station_cm, id));
                if mouths.is_empty() {
                    self.mouths.remove(&anchor.road);
                }
            }
        }
        for anchor in site.layout.anchors() {
            self.mouths
                .entry(anchor.road)
                .or_default()
                .insert((anchor.station_cm, id));
        }
        for cell in parking_bounds_cells(&old_bounds) {
            if let Some(occupants) = self.swept_bounds.get_mut(&cell) {
                occupants.remove(&id);
                if occupants.is_empty() {
                    self.swept_bounds.remove(&cell);
                }
            }
        }
        for cell in parking_bounds_cells(&new_bounds) {
            self.swept_bounds.entry(cell).or_default().insert(id);
        }
    }

    pub(crate) fn footpath_overlaps(
        &self,
        bounds: &AABB,
        remaining: &mut usize,
    ) -> Result<bool, crate::map::WaterEditError> {
        for cell in parking_bounds_cells(bounds) {
            crate::map::spend_water_work(remaining, 1)?;
            if let Some(sites) = self.swept_bounds.get(&cell) {
                crate::map::spend_water_work(remaining, sites.len())?;
                if sites
                    .iter()
                    .any(|id| self.sites[id].layout.bounds().intersects(bounds))
                {
                    return Ok(true);
                }
            }
        }
        Ok(false)
    }

    pub(crate) fn overlapping_road(&self, bounds: &AABB) -> Option<RoadID> {
        self.overlapping_road_filtered(bounds, true)
    }

    pub(crate) fn overlapping_road_filtered(
        &self,
        bounds: &AABB,
        include_surface: bool,
    ) -> Option<RoadID> {
        let (left, bottom) = garage_cell(bounds.ll.z(0.0));
        let (right, top) = garage_cell(bounds.ur.z(0.0));
        let cells =
            (left.abs_diff(right) as usize + 1).saturating_mul(bottom.abs_diff(top) as usize + 1);
        let overlaps = |site: &Site| {
            (include_surface || site.layout.surface.is_none())
                && site.layout.bounds().intersects(bounds)
        };
        if cells >= self.sites.len() {
            return self
                .sites
                .values()
                .find(|site| overlaps(site))
                .map(|site| site.layout.anchor.road);
        }
        let site = parking_bounds_cells(bounds)
            .filter_map(|cell| self.swept_bounds.get(&cell))
            .filter_map(|ids| ids.iter().find(|id| overlaps(&self.sites[id])))
            .min()?;
        Some(self.sites[site].layout.anchor.road)
    }

    /// Work a load may spend rebuilding this city's property parking: the sum
    /// of what each site is allowed (`site_load_work`). The pool grows with
    /// the city and with the crowding around its sites, so a save reloads
    /// whatever its size and however much was built beside a lot after it was
    /// placed.
    pub(crate) fn load_work_pool(&self, map: &Map) -> usize {
        self.sites.values().fold(0, |pool: usize, site| {
            let base = match site.layout.kind {
                BuildingParkingKind::SurfaceLot(_) => SURFACE_LOT_LOAD_WORK,
                _ => DRIVEWAY_PAD_WORK,
            };
            pool.saturating_add(site_load_work(map, &site.layout, base))
        })
    }

    pub(crate) fn restore_surface_footprints(
        &self,
        map: &mut Map,
        work: &mut usize,
    ) -> Result<(), &'static str> {
        for (&id, site) in &self.sites {
            if let BuildingParkingKind::SurfaceLot(draft) = site.layout.kind {
                if let Some(at) = draft.frame.curb() {
                    let road = map
                        .get(at.road)
                        .ok_or("missing surface lot frontage road")?;
                    crate::map::spend_water_work(work, road.points().len())
                        .map_err(|_| "surface parking load work limit exceeded")?;
                }
                let pad = lot_footprint(map, draft.frame, draft.width_blocks)
                    .ok_or("invalid surface parking footprint")?;
                map.install_surface_footprint(id, pad);
            }
        }
        Ok(())
    }

    pub(crate) fn restore_surface_geometry(
        &self,
        map: &mut Map,
        work: &mut usize,
    ) -> Result<(), &'static str> {
        for (&id, site) in &self.sites {
            if matches!(site.layout.kind, BuildingParkingKind::SurfaceLot(_)) {
                let pad = map
                    .surface_lot_footprint(id)
                    .expect("surface parking footprint checked during restore");
                crate::map::spend_water_work(work, site.layout.surface_geometry_work())
                    .map_err(|_| "surface parking load work limit exceeded")?;
                let geometry = site.layout.surface_geometry(pad);
                match map.verify_surface_stalls(id, &geometry.stalls) {
                    Some(true) => (),
                    Some(false) => return Err("surface parking stall transform changed"),
                    None => map.install_surface_stalls(id, &geometry.stalls),
                }
                map.install_surface_geometry(id, geometry);
            }
        }
        Ok(())
    }

    pub(crate) fn restore(
        &mut self,
        map: &Map,
        world: &World,
        grid: &TransportGrid,
        parking: &mut ParkingManagement,
        load_work: &mut usize,
    ) -> Result<(), std::borrow::Cow<'static, str>> {
        if self.parked.len() + self.arrivals.len() > MAX_LIVE_CLAIMS {
            return Err("too many live property parking claims".into());
        }
        if self
            .searches
            .values_mut()
            .any(|search| !search.validate(map))
        {
            return Err("invalid property parking search cursor".into());
        }
        for building in map.buildings().values() {
            if matches!(
                building.kind,
                crate::map::BuildingKind::ParkingGarage(_)
                    | crate::map::BuildingKind::ParkingLot { .. }
            ) && !self.sites.contains_key(&building.id)
            {
                return Err("parking garage has no parking facility".into());
            }
        }

        for (&id, site) in &mut self.sites {
            let layout = &mut site.layout;
            if let BuildingParkingKind::SurfaceLot(draft) = layout.kind {
                let building = map.get(id).ok_or("missing surface parking lot")?;
                let pad = map
                    .surface_lot_footprint(id)
                    .ok_or("invalid surface parking footprint")?;
                // A road edit moves a lot's curb anchors along their roads by a rounding error.
                let near =
                    |a: Vec2, b: Vec2| a.distance2(b) < RESTORE_TOLERANCE * RESTORE_TOLERANCE;
                if pad
                    .shape
                    .corners
                    .iter()
                    .zip(&building.obb.corners)
                    .any(|(&a, &b)| !near(a, b))
                    || !near(building.door_pos.xy(), layout.door.xy())
                    || (building.door_pos.z - layout.door.z).abs() > RESTORE_TOLERANCE
                {
                    return Err("surface parking footprint or door changed".into());
                }
                let expected = prepare_surface_layout(map, draft, pad, Some(id), load_work)
                    .map_err(|error| match error {
                        crate::world_command::Rejection::WaterWorkLimit => {
                            "surface parking load work limit exceeded"
                        }
                        _ => "invalid surface parking access",
                    })?;
                layout.surface = expected.surface.clone();
                if *layout != expected {
                    return Err("surface parking geometry changed".into());
                }
            }
        }

        let mut closed_holds = Vec::new();
        for (&id, site) in &self.sites {
            let layout = &site.layout;
            let building = map.get(id).ok_or("missing property parking building")?;
            let solid = parking_solid(map, building, layout, layout.anchor)?;
            // The lot tool offers surface lots up to eight blocks deep.
            let max_depth = if layout.surface.is_some() {
                BLOCK_SIZE * f32::from(MAX_WIDTH_BLOCKS)
            } else {
                40.0
            };
            if building.connected_road != Some(layout.anchor.road)
                || layout.capacity == 0
                || layout.capacity > 256
                || (!layout.kind.stores_inside() && layout.surface.is_none() && layout.capacity > 8)
                || !(1.0..=max_depth).contains(&layout.depth)
                || site.occupied.len() + site.held.len() > usize::from(layout.capacity)
                || (!layout.kind.stores_inside() && {
                    let cars = site.occupied.len() + site.held.len();
                    site.occupied
                        .values()
                        .chain(site.held.values())
                        .copied()
                        .collect::<BTreeSet<_>>()
                        .len()
                        != cars
                })
            {
                return Err("invalid property parking facility".into());
            }
            if layout.surface.is_none() {
                let expected = LayoutDraft {
                    kind: layout.kind,
                    anchor: layout.anchor,
                    parcel: building.obb,
                    solid,
                    door: building.door_pos,
                    depth: layout.depth,
                    capacity: layout.capacity,
                }
                .prepare_within(map, load_work)
                .map_err(|reason| {
                    format!(
                        "could not rebuild {:?} parking for {id:?} on {:?}: {reason}",
                        layout.kind, layout.anchor.road
                    )
                })?;
                if &expected != layout {
                    return Err(format!(
                        "property parking geometry for {id:?} on {:?} changed",
                        layout.anchor.road,
                    )
                    .into());
                }
            }
            if !self.fits(parking, layout, Some(id)) {
                return Err(format!(
                    "property parking for {id:?} on {:?} conflicts with curb claims or another entrance",
                    layout.anchor.road,
                ).into());
            }
            for anchor in layout.anchors() {
                self.mouths
                    .entry(anchor.road)
                    .or_default()
                    .insert((anchor.station_cm, id));
            }
            for road in layout.protected_roads() {
                self.surface_roads.entry(road).or_default().insert(id);
            }
            for cell in parking_bounds_cells(&layout.bounds()) {
                self.swept_bounds.entry(cell).or_default().insert(id);
            }
            if layout.kind.is_public() {
                self.public_garages
                    .entry(garage_cell(layout.door))
                    .or_default()
                    .insert(id);
            }
            for &mask in &layout.masks {
                if !map.parking.contains(mask) || !parking.is_unreserved(mask) {
                    return Err("invalid property parking curb mask".into());
                }
                parking.restore_mask(mask);
            }
            for (&car, &slot) in &site.occupied {
                if site.closing {
                    self.closing_cars.insert(car);
                }
                let Some(actor) = world.vehicles.get(car) else {
                    return Err("missing property parking vehicle".into());
                };
                let exiting = self
                    .motions
                    .get(&id)
                    .is_some_and(|motion| motion.car == car && motion.departure.is_some());
                if self.parked.get(&car).is_none_or(|occupant| {
                    occupant.site != id
                        || world
                            .humans
                            .get(occupant.driver)
                            .is_some_and(|human| human.router.personal_car != Some(car))
                }) || usize::from(slot) >= layout.paths.len()
                    || !matches!(actor.vehicle.kind, VehicleKind::Car)
                    || (!exiting
                        && (!matches!(actor.vehicle.state, VehicleState::ParkedAtDepot)
                            || actor.it.driveway_phase() != Some(DrivewayPhase::Stored)
                            || actor.collider.is_some()
                            || actor.speed.0 != 0.0
                            || actor.trans != layout.path(slot).into.pose(MOTION_TICKS)))
                {
                    return Err("invalid property parking occupancy".into());
                }
            }
            for (&car, &slot) in &site.held {
                let Some(arrival) = self.arrivals.get(&car) else {
                    return Err("missing property parking hold".into());
                };
                let entering = self
                    .motions
                    .get(&id)
                    .is_some_and(|motion| motion.car == car && motion.departure.is_none());
                if arrival.site != id
                    || self.parked_at(car) == Some(id)
                    || usize::from(slot) >= layout.paths.len()
                    || world
                        .vehicles
                        .get(car)
                        .is_none_or(|vehicle| !matches!(vehicle.vehicle.kind, VehicleKind::Car))
                    || (!entering
                        && world.humans.get(arrival.driver).is_none_or(|human| {
                            human.router.personal_car != Some(car)
                                || !human.router.has_property_arrival(car, id)
                        }))
                {
                    return Err("invalid property parking hold".into());
                }
                if site.closing && !entering {
                    closed_holds.push(car);
                }
            }
        }
        self.departing_lanes.clear();
        for (&id, motion) in &self.motions {
            let Some(site) = self.sites.get(&id) else {
                return Err("unknown parking motion site".into());
            };
            if motion.tick >= MOTION_TICKS {
                return Err("invalid property parking maneuver".into());
            }
            let (expected, phase) = match &motion.departure {
                Some(route) => {
                    let slot = *site
                        .occupied
                        .get(&motion.car)
                        .ok_or("missing property departure")?;
                    if !route.valid(map) || route.origin() != site.layout.access(slot).1 {
                        return Err("invalid property parking route".into());
                    }
                    index_departure(&mut self.departing_lanes, id, route);
                    (
                        site.layout.path(slot).out.pose(motion.tick),
                        DrivewayPhase::Exiting,
                    )
                }
                None => {
                    let slot = *site
                        .held
                        .get(&motion.car)
                        .ok_or("missing property arrival")?;
                    (
                        site.layout.path(slot).into.pose(motion.tick),
                        DrivewayPhase::Entering,
                    )
                }
            };
            let actor = world
                .vehicles
                .get(motion.car)
                .ok_or("missing moving property car")?;
            let (pos, collider) = actor
                .collider
                .and_then(|handle| grid.get(handle.0))
                .ok_or("missing property parking collider")?;
            if actor.trans != expected
                || actor.it.driveway_phase() != Some(phase)
                || !matches!(actor.vehicle.state, VehicleState::Driving)
                || actor.speed.0.abs() > 0.2
                || collider.group != TransportationGroup::Vehicles
                || pos.distance2(expected.pos.xy()) > 0.15_f32.powi(2)
                || (collider.height - expected.pos.z).abs() > 0.15
            {
                return Err("invalid property parking maneuver pose".into());
            }
        }
        if self.parked.iter().any(|(car, occupant)| {
            self.sites
                .get(&occupant.site)
                .is_none_or(|site| !site.occupied.contains_key(car))
        }) || self.arrivals.iter().any(|(car, arrival)| {
            self.sites
                .get(&arrival.site)
                .is_none_or(|site| !site.held.contains_key(car))
        }) {
            return Err("orphaned property parking claim".into());
        }
        // Older Wave 2 saves could keep an uncommitted hold after closure.
        for car in closed_holds {
            self.release_arrival(car);
        }
        Ok(())
    }
}

pub(crate) fn spawn_at_home(
    sim: &mut Simulation,
    home: BuildingID,
    driver: HumanID,
) -> Option<VehicleID> {
    use crate::transportation::DrivewayTraffic;
    let (slot, trans) = {
        let traffic = sim.read::<DrivewayTraffic>();
        let site = traffic.properties.sites.get(&home)?;
        if traffic.properties.parked.len() + traffic.properties.arrivals.len() >= MAX_LIVE_CLAIMS {
            return None;
        }
        let slot = site.free_slot()?;
        (slot, site.layout.path(slot).into.pose(MOTION_TICKS))
    };
    let mut rng = sim.write::<RandProvider>();
    let tint = crate::transportation::get_random_car_color(&mut rng);
    let car = Vehicle::with_state(
        VehicleKind::Car,
        VehicleState::ParkedAtDepot,
        tint,
        &mut rng,
    );
    drop(rng);
    let id = make_vehicle_entity(
        sim,
        trans,
        car,
        Itinerary::at_driveway(DrivewayPhase::Stored),
        false,
    );
    let parking = &mut sim.write::<DrivewayTraffic>().properties;
    parking
        .sites
        .get_mut(&home)
        .unwrap()
        .occupied
        .insert(id, slot);
    parking.parked.insert(id, Occupant { site: home, driver });
    Some(id)
}

impl Simulation {
    pub fn building_parking(&self, id: BuildingID) -> Option<BuildingParkingSummary> {
        self.read::<crate::transportation::DrivewayTraffic>()
            .properties
            .summary(id, self.world())
    }

    pub fn building_parking_kind(&self, building: BuildingID) -> Option<BuildingParkingKind> {
        let traffic = self.read::<crate::transportation::DrivewayTraffic>();
        Some(traffic.properties.sites.get(&building)?.layout.kind)
    }

    /// Returns the active property hold and occupied site for this vehicle.
    pub fn car_property_parking(&self, car: VehicleID) -> (Option<BuildingID>, Option<BuildingID>) {
        let traffic = self.read::<crate::transportation::DrivewayTraffic>();
        let parking = &traffic.properties;
        (
            parking.arrivals.get(&car).map(|hold| hold.site),
            parking.parked_at(car),
        )
    }

    pub fn car_stored_inside_garage(&self, id: VehicleID) -> bool {
        self.read::<crate::transportation::DrivewayTraffic>()
            .properties
            .hidden(id)
    }

    pub fn building_curb_parking(&self, id: BuildingID) -> Option<CurbParkingSummary> {
        let map = self.map();
        let building = map.get(id)?;
        let road = map.get(building.connected_road?)?;
        let reservations = self.read::<ParkingManagement>();
        let mut bays = Vec::new();
        for (lane, kind) in road.lanes_iter() {
            if kind != crate::map::LaneKind::Parking {
                continue;
            }
            for spot in map
                .parking
                .closest_spots(lane, building.door_pos)
                .into_iter()
                .flatten()
                .take(20)
            {
                let point = map.parking.get(spot)?.trans.pos;
                let distance = point.distance2(building.door_pos);
                if distance <= 45.0_f32.powi(2) {
                    bays.push((ordered_float::OrderedFloat(distance), spot, point));
                }
            }
        }
        let nearest_bay = bays
            .iter()
            .min_by_key(|&&(distance, id, _)| (distance, id))?
            .2;
        let mut reserved: BTreeSet<_> = bays
            .iter()
            .map(|&(_, spot, _)| spot)
            .filter(|&spot| !reservations.is_unreserved(spot))
            .collect();
        let masked = bays
            .iter()
            .filter(|&&(_, spot, _)| reservations.is_masked(spot))
            .count();
        let claimed = reserved.len();
        for car in self.world().vehicles.values() {
            if reserved.is_empty() {
                break;
            }
            if let VehicleState::Parked(spot) = &car.vehicle.state {
                reserved.remove(&spot.id());
            }
        }
        Some(CurbParkingSummary {
            road: road.id,
            capacity: bays.len(),
            occupied: claimed - reserved.len(),
            reserved: reserved.len(),
            masked,
            nearest_bay,
        })
    }

    /// Select the stock curb-only workload before a benchmark commissions its city.
    pub fn use_curb_only_benchmark_parking(&mut self) {
        self.resources.insert(CurbOnlyBenchmark);
    }

    pub fn parking_pavement_snapshot(&self) -> BTreeMap<BuildingID, Vec<[Vec3; 2]>> {
        self.read::<crate::transportation::DrivewayTraffic>()
            .properties
            .sites
            .iter()
            .filter_map(|(&id, site)| {
                let pavement = site.layout.pavement();
                (!pavement.is_empty()).then_some((id, pavement))
            })
            .collect()
    }

    pub fn parking_pavement(&self, id: BuildingID) -> Vec<[Vec3; 2]> {
        self.read::<crate::transportation::DrivewayTraffic>()
            .properties
            .sites
            .get(&id)
            .map(|site| site.layout.pavement())
            .unwrap_or_default()
    }
}

/// The built footprint a parking layout has to stay clear of.
fn parking_solid(
    map: &Map,
    building: &crate::map::Building,
    layout: &ParkingLayout,
    anchor: CurbAnchor,
) -> Result<Option<OBB>, &'static str> {
    match (layout.kind, building.kind) {
        (
            BuildingParkingKind::PublicGarage(kind),
            crate::map::BuildingKind::ParkingGarage(building_kind),
        ) if kind == building_kind && kind.spaces() == layout.capacity && layout.depth == 4.5 => {
            // A road split moves the curb anchor by float rounding only.
            if garage_footprint(map, kind, anchor).is_none_or(|(parcel, _)| {
                parcel
                    .corners
                    .iter()
                    .zip(&building.obb.corners)
                    .any(|(a, b)| a.distance2(*b) > 0.05_f32.powi(2))
            }) {
                return Err("invalid parking garage footprint");
            }
            Ok(None)
        }
        (
            BuildingParkingKind::SurfaceLot(draft),
            crate::map::BuildingKind::ParkingLot { width_blocks },
        ) if draft.width_blocks == width_blocks => Ok(None),
        (BuildingParkingKind::PublicGarage(_) | BuildingParkingKind::SurfaceLot(_), _)
        | (
            _,
            crate::map::BuildingKind::ParkingGarage(_)
            | crate::map::BuildingKind::ParkingLot { .. },
        ) => Err("invalid property parking building kind"),
        _ => {
            let shell = building
                .development()
                .and_then(|site| site.frozen_shell.as_ref())
                .ok_or("parking facility has no growable shell")?;
            Ok(Some(shell.fit().footprint()))
        }
    }
}

pub(crate) fn prepare_property_upgrade(
    sim: &Simulation,
    id: BuildingID,
    spec: Option<GrowableParking>,
    residential: bool,
) -> Result<Option<ParkingLayout>, ()> {
    use crate::transportation::DrivewayTraffic;
    let map = sim.map();
    let Some(site) = map.get(id) else {
        return Err(());
    };
    let Some(lot) = map.lot_origin(id) else {
        return Ok(None);
    };
    let Some(shell) = site
        .development()
        .and_then(|site| site.frozen_shell.as_ref())
    else {
        return Ok(None);
    };
    let traffic = sim.read::<DrivewayTraffic>();
    let parking = sim.read::<ParkingManagement>();
    let properties = &traffic.properties;
    let spec = spec.filter(|_| !sim.resources.contains::<CurbOnlyBenchmark>());
    let layout = spec.and_then(|spec| {
        prepare_property_parking(
            &map,
            lot.parent_road,
            lot.shape,
            shell.fit().footprint(),
            site.door_pos,
            spec,
            residential,
            |layout| properties.fits(&parking, layout, Some(id)),
        )
    });
    if properties.busy(id) {
        let Some(layout) = &layout else {
            return Err(());
        };
        let current = &properties.sites[&id].layout;
        if current.kind != layout.kind
            || current.anchor != layout.anchor
            || current.paths != layout.paths
            || current.masks != layout.masks
            || layout.capacity < current.capacity
        {
            return Err(());
        }
    }
    Ok(layout)
}

pub(crate) fn commit_property_upgrade(
    sim: &Simulation,
    id: BuildingID,
    layout: Option<ParkingLayout>,
) {
    let parking = &mut sim.write::<ParkingManagement>();
    let properties = &mut sim
        .write::<crate::transportation::DrivewayTraffic>()
        .properties;
    if properties.busy(id) {
        let layout = layout.expect("busy parking upgrade has compatible geometry");
        properties.sites.get_mut(&id).unwrap().layout.capacity = layout.capacity;
    } else if let Some(layout) = layout {
        let was_closed = properties.sites.get(&id).is_some_and(|site| site.closing);
        properties.install(id, layout, parking);
        if was_closed {
            properties.set_open(id, false);
        }
    } else {
        properties.remove_empty(id, parking);
    }
}

pub(super) fn garage_mesh(
    kind: GarageKind,
    shape: OBB,
    height: f32,
) -> crate::map::procgen::ColoredMesh {
    use geom::Color;
    let mut mesh = crate::map::procgen::ColoredMesh::default();
    let concrete = Color::from_hex(0xaba69c).into();
    let shadow = Color::from_hex(0x4b575e).into();
    let paving = Color::from_hex(0x74777a).into();
    let lawn = Color::from_hex(0x789363).into();
    let mut block = |shape: OBB, bottom: f32, top: f32, wall, roof| {
        for edge in shape.segments() {
            mesh.faces.push((
                vec![
                    edge.src.z(bottom),
                    edge.dst.z(bottom),
                    edge.dst.z(top),
                    edge.src.z(top),
                ],
                wall,
            ));
        }
        mesh.faces
            .push((shape.corners.into_iter().map(|p| p.z(top)).collect(), roof));
    };
    match kind {
        GarageKind::MultiStorey => {
            block(shape, height, height + 0.12, shadow, paving);
            let upper = OBB::new(
                shape.center(),
                (shape.corners[1] - shape.corners[0]).normalize(),
                25.0,
                24.0,
            );
            for floor in 0_u8..4 {
                let bottom = height + f32::from(floor) * 3.0;
                block(upper.expand(-0.6), bottom, bottom + 2.4, shadow, shadow);
                block(upper, bottom + 2.4, bottom + 3.0, concrete, paving);
            }
        }
        GarageKind::Underground => {
            block(shape, height, height + 0.12, concrete, paving);
            let direction = (shape.corners[1] - shape.corners[0]).normalize();
            for side in [-1.0, 1.0] {
                let planter = OBB::new(
                    shape.center() + direction * (side * 5.0),
                    direction,
                    2.7,
                    10.5,
                );
                block(planter, height, height + 0.45, concrete, lawn);
            }
        }
    }
    mesh
}

fn surface_anchors_stale(map: &Map, draft: SurfaceLotDraft) -> bool {
    draft
        .frame
        .curb()
        .into_iter()
        .chain(draft.mouths.iter().flatten().map(|mouth| mouth.at))
        .any(|at| map.pick_curb(at.road, at.side, at.station_cm) != Some(at))
        || draft
            .foot_gate
            .is_some_and(|gate| map.path_endpoint_position(gate).is_none())
}

/// The curb anchor on whichever road now has its carriageway edge at `edge`, facing `outward`.
fn curb_anchor_at(
    map: &Map,
    edge: Vec2,
    outward: Vec2,
    remaining: &mut usize,
) -> Result<Option<CurbAnchor>, Rejection> {
    let roads = rebase_candidates(map, edge, remaining)?;
    for road in roads {
        spend_parking_work(remaining, rebase_road_work(map, road.id).saturating_mul(4))?;
        let center = edge - outward * road.width * 0.5;
        let (projected, end) = road.points().project_segment_2d(center);
        if projected.xy().distance(center) <= RESTORE_TOLERANCE {
            if let Some(anchor) = curb_anchor_toward(map, road, projected.xy(), end, outward) {
                return Ok(Some(anchor));
            }
        }
    }
    Ok(None)
}

/// The sidewalk anchor whose gate point, 1.5 m inside the carriageway edge, is `door`.
fn sidewalk_anchor_near(
    map: &Map,
    door: Vec3,
    remaining: &mut usize,
) -> Result<Option<CurbAnchor>, Rejection> {
    let roads = rebase_candidates(map, door.xy(), remaining)?;
    for road in roads {
        spend_parking_work(remaining, rebase_road_work(map, road.id).saturating_mul(4))?;
        let (projected, end) = road.points().project_segment_2d(door.xy());
        let offset = door.xy() - projected.xy();
        if (offset.mag() - (road.width * 0.5 - 1.5)).abs() <= RESTORE_TOLERANCE {
            if let Some(anchor) = curb_anchor_toward(map, road, projected.xy(), end, offset) {
                return Ok(Some(anchor));
            }
        }
    }
    Ok(None)
}

fn rebase_candidates<'a>(
    map: &'a Map,
    center: Vec2,
    remaining: &mut usize,
) -> Result<impl Iterator<Item = &'a crate::map::Road>, Rejection> {
    reserve_rebase_query(map, center, remaining)?;
    Ok(map
        .spatial_map()
        .query_around(center, 16.0, ProjectFilter::ROAD)
        .filter_map(|kind| match kind {
            crate::map::ProjectKind::Road(road) => map.get(road),
            _ => None,
        }))
}

/// The anchor on `road` at the center point `projected` (on segment `end`) for the curb that
/// lies toward `toward`.
fn curb_anchor_toward(
    map: &Map,
    road: &crate::map::Road,
    projected: Vec2,
    end: usize,
    toward: Vec2,
) -> Option<CurbAnchor> {
    let tangent = (road.points()[end] - road.points()[end.checked_sub(1)?])
        .xy()
        .try_normalize()?;
    // A merge can reverse the road, which swaps what left and right mean.
    let side = if tangent.perpendicular().dot(toward) > 0.0 {
        RoadSide::Right
    } else {
        RoadSide::Left
    };
    map.pick_curb(road.id, side, Map::road_station_cm(road, projected)?)
}

/// The curb of the frame's road (or of the road that replaced it) at the same place: the anchor
/// nearest the old front edge whose lot has the old paving.
fn rebased_frame(
    map: &Map,
    frame: LotFrame,
    pad: LotFootprint,
    width_blocks: u8,
    remaining: &mut usize,
) -> Result<Option<LotFrame>, Rejection> {
    let roads = rebase_candidates(map, pad.front.xy(), remaining)?;
    for road in roads {
        let work = rebase_road_work(map, road.id).saturating_mul(4);
        spend_parking_work(remaining, work)?;
        let (projected, end) = road.points().project_segment_2d(pad.front.xy());
        let toward = pad.front.xy() - projected.xy();
        let Some(anchor) = curb_anchor_toward(map, road, projected.xy(), end, toward) else {
            continue;
        };
        // The front edge may stand back from the curb, so look around the nearest station.
        for step in 0..=80_i32 {
            let delta = if step % 2 == 0 {
                step / 2
            } else {
                -(step + 1) / 2
            };
            let Some(station_cm) = anchor.station_cm.checked_add_signed(delta) else {
                continue;
            };
            spend_parking_work(remaining, work)?;
            let Some(at) = map.pick_curb(anchor.road, anchor.side, station_cm) else {
                continue;
            };
            let frame = frame.with_curb(at);
            if lot_footprint(map, frame, width_blocks).is_some_and(|fresh| fresh.matches(pad)) {
                return Ok(Some(frame));
            }
        }
    }
    Ok(None)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tests::TestCtx;
    use crate::transportation::DrivewayTraffic;
    use crate::world_command::{CommandOutcomes, WorldCommand};
    use geom::vec3;

    #[test]
    fn property_parking_pad_work_is_pooled_and_its_exhaustion_is_reported() {
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
        let entrance = parking_entrance_near(&ctx.g.map(), vec3(170., 115., 0.)).unwrap();
        ctx.g.apply_commands([&WorldCommand::MapPlaceParkingGarage {
            kind: GarageKind::MultiStorey,
            entrance,
        }]);
        let id = ctx
            .g
            .read::<CommandOutcomes>()
            .parking_garage(0)
            .unwrap()
            .unwrap();
        let traffic = ctx.g.read::<DrivewayTraffic>();
        let layout = &traffic.properties.sites[&id].layout;
        let map = ctx.g.map();
        let building = map.get(id).unwrap();
        let draft = || LayoutDraft {
            kind: layout.kind,
            anchor: layout.anchor,
            parcel: building.obb,
            solid: None,
            door: building.door_pos,
            depth: layout.depth,
            capacity: layout.capacity,
        };

        // The load rebuilds the layout from a pool shared by every site.
        let mut work = 2 * DRIVEWAY_PAD_WORK;
        assert_eq!(draft().prepare_within(&map, &mut work).as_ref(), Ok(layout));
        let spent = 2 * DRIVEWAY_PAD_WORK - work;
        assert!(spent > 0 && spent < DRIVEWAY_PAD_WORK, "spent {spent}");
        // The load allows the site its base and what its neighbourhood costs.
        let pool = traffic.properties.load_work_pool(&map);
        assert!(pool > DRIVEWAY_PAD_WORK, "pool {pool}");
        assert!(pool >= spent, "pool {pool} against spent {spent}");
        // What a layout cannot pay for is a work limit, not missing land access.
        let mut short = spent - 1;
        assert_eq!(
            draft().prepare_within(&map, &mut short).err(),
            Some(PAD_WORK_LIMIT)
        );
    }

    #[test]
    fn a_pad_authorization_costs_no_more_than_its_neighbourhood_query() {
        let ctx = TestCtx::new();
        ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
        let pad = OBB::new(Vec2::new(250., 140.), Vec2::X, 26.0, 30.0);
        let mut last = 0;
        for crowd in [0, 500, 5_000] {
            for i in 0..crowd {
                let at = vec3(240. + 2. * (i % 10) as f32, 130. + 2. * (i / 10 % 10) as f32, 0.);
                ctx.g.map_mut().add_intersection(at);
            }
            let map = ctx.g.map();
            let mut work = usize::MAX / 2;
            map.authorize_driveway_pad(&pad.corners, &mut work).unwrap();
            let spent = usize::MAX / 2 - work;
            let bound = query_work(&map, pad.bbox());
            // The land tiles under the pad come on top of the neighbourhood.
            assert!(spent <= bound + 1_000, "spent {spent} against {bound}");
            assert!(bound >= last, "{last} -> {bound}");
            last = bound;
        }
        assert!(last > 5_000, "crowding must show in the bound: {last}");
    }
}

impl Map {
    /// Keep the existing curb identities and transforms when a ring moves the mouth.
    pub(super) fn check_mini_curb_spots(
        &self,
        lane: &crate::map::Lane,
        work: &mut usize,
    ) -> Result<(), crate::map::ConnectionError> {
        for &id in self.parking.lane_spots.get(lane.id).into_iter().flatten() {
            crate::map::spend_water_work(work, 1 + lane.points.len())?;
            let spot = self.parking.get(id).ok_or(crate::map::ConnectionError::Stale)?;
            let projected = lane.points.project(spot.trans.pos);
            if projected.distance(spot.trans.pos) > 0.05
                || projected.distance(lane.points.first()) < crate::map::PARKING_SPOT_LENGTH * 0.5
                || projected.distance(lane.points.last()) < crate::map::PARKING_SPOT_LENGTH * 0.5
            {
                return Err(crate::map::ConnectionError::OccupiedServiceAccess);
            }
        }
        Ok(())
    }
}
