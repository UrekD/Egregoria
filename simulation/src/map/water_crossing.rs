use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

use crate::map::height_override::ConstructionCut;
use crate::map::terrain::CELL_SIZE;
use geom::{Intersect, PolyLine3, Polygon, Shape, Vec2, Vec3, AABB};

use crate::map::{
    profile_height, spend_water_work, BuildingID, Environment, Intersection, IntersectionID, Intersections,
    LaneKind, LanePattern, Lanes, Lot, LotID, Map, MapProject, PointGenerateError, ProjectFilter,
    ProjectKind, Road, RoadID, RoadSegmentKind, Roads, SpatialMap, Turn, WaterEditError,
    WaterFootprint, WaterTileCoord, WaterTopologyWork, MAX_SLOPE, ROAD_Z_OFFSET,
};

pub const WATER_BRIDGE_CLEARANCE: f32 = 2.5;
pub(crate) const MAX_DECK_TILE_TESTS: usize = 2_000_000;
const CLEARANCE_EPSILON: f32 = 0.0001;
const RAMP_GRADE: f32 = MAX_SLOPE - 0.01;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConnectionError {
    InvalidEndpoint,
    RoundaboutRailConflict,
    /// The ring is too small for the roads that meet at the junction: the least
    /// radius in whole metres that is not, or zero when the tool offers none.
    RoundaboutTooSmall(u16),
    RoundaboutArmShort(u16),
    RoundaboutNearbyJunction(u16),
    RoundaboutGeometry,
    RoundaboutRoadOverlap,
    MiniProfile,
    MiniProtected(IntersectionID),
    OutOfBounds,
    Grade,
    WetAnchor(WaterTileCoord),
    AtGrade(WaterTileCoord),
    WaterClearance(WaterTileCoord),
    WetJunction(WaterTileCoord),
    WorkLimit,
    Stale,
    LandDenied(crate::map::LandDenial),
    OccupiedServiceAccess,
    PathOverlapsRoad,
    RoadOverlap,
}

impl fmt::Display for ConnectionError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if let Self::LandDenied(reason) = self {
            return write!(f, "Land edit denied: {reason:?}");
        }
        if let Self::RoundaboutTooSmall(radius) = self {
            return if *radius == 0 {
                f.write_str("No roundabout radius fits this many roads")
            } else {
                write!(
                    f,
                    "A roundabout with this many roads needs a radius of at least {radius} m"
                )
            };
        }
        match *self {
            Self::RoundaboutArmShort(meters) => {
                return write!(
                    f,
                    "A roundabout arm needs at least {meters} m more clearance"
                )
            }
            Self::RoundaboutNearbyJunction(meters) => {
                return write!(
                    f,
                    "Move the neighbouring junction at least {meters} m farther away"
                )
            }
            _ => {}
        }
        f.write_str(match self {
            Self::OccupiedServiceAccess => "The road supports an occupied fire service bay",
            Self::PathOverlapsRoad => {
                "A footpath may cross up to three roads with sidewalks on both sides, away from \
                 junctions, or end at the roadside"
            }
            Self::RoadOverlap => "Leave room for the road and its junctions",
            Self::InvalidEndpoint => "Invalid road or rail endpoint",
            Self::RoundaboutRailConflict => "A same-level railway conflicts with this roundabout",
            Self::RoundaboutGeometry => {
                "Reangle the road approaches so the roundabout entries and exits have room"
            }
            Self::RoundaboutRoadOverlap => "A road crosses the roundabout footprint",
            Self::MiniProfile => "This junction does not support a mini-roundabout",
            Self::MiniProtected(_) => "This edit changes a mini-roundabout or its support",
            Self::OutOfBounds => "The crossing leaves the map",
            Self::Grade => "The deck or a lane is too steep",
            Self::WetAnchor(_) => "Start or end on dry land or attach to an elevated deck",
            Self::AtGrade(_) => "Roads and rails over water require an elevated deck",
            Self::WaterClearance(_) => "The deck needs 2.5 m of clearance above the water",
            Self::WetJunction(_) => "The junction extends over water without enough clearance",
            Self::WorkLimit => "The crossing exceeds the water work limit",
            Self::Stale => "The road network or water changed during placement",
            Self::LandDenied(_)
            | Self::RoundaboutTooSmall(_)
            | Self::RoundaboutArmShort(_)
            | Self::RoundaboutNearbyJunction(_) => unreachable!(),
        })
    }
}

impl std::error::Error for ConnectionError {}

impl From<crate::map::LandDenial> for ConnectionError {
    fn from(reason: crate::map::LandDenial) -> Self {
        Self::LandDenied(reason)
    }
}

impl From<WaterEditError> for ConnectionError {
    fn from(error: WaterEditError) -> Self {
        match error {
            WaterEditError::OutOfBounds => Self::OutOfBounds,
            WaterEditError::Limit => Self::WorkLimit,
            WaterEditError::Stale => Self::Stale,
            WaterEditError::LandDenied(reason) => Self::LandDenied(reason),
            WaterEditError::MiniSupport(id) => Self::MiniProtected(id),
            _ => Self::InvalidEndpoint,
        }
    }
}

#[derive(Clone, Debug)]
pub struct RoadPreview {
    pub deck: PolyLine3,
    pub drawn_span: Option<RoadDrawnSpan>,
    pub junctions: Vec<Vec<Vec3>>,
    pub crosses_water: bool,
    pub topology: RoadTopologyPreview,
}

#[derive(Clone, Copy, Debug)]
pub struct RoadDrawnSpan {
    pub horizontal_length: f32,
    pub grade_percent: f32,
}

impl RoadDrawnSpan {
    fn from_profile(profile: &PolyLine3) -> Self {
        let horizontal_length: f32 = profile
            .segments()
            .map(|s| s.src.xy().distance(s.dst.xy()))
            .sum();
        let grade_percent = if horizontal_length > 0.0 {
            (profile.last().z - profile.first().z) / horizontal_length * 100.0
        } else {
            0.0
        };
        Self {
            horizontal_length,
            grade_percent,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct RoadTopologyPreview {
    pub splits: Vec<RoadSplitPreview>,
    pub junctions: Vec<JunctionPreview>,
    pub crosswalks: Vec<PolyLine3>,
    pub removed_lots: BTreeSet<LotID>,
    /// Occupied parcels newly touched by the construction footprint.
    pub building_frontages: BTreeSet<BuildingID>,
    /// Occupied site zones newly touched by the construction footprint.
    pub building_zones: BTreeSet<BuildingID>,
    pub zoned_lots: BTreeSet<LotID>,
    pub parking_entrances: Vec<Vec3>,
    pub limited: bool,
    pub(crate) work_used: usize,
    pub(crate) changed_roads: BTreeSet<RoadID>,
}

#[derive(Clone, Copy, Debug)]
pub struct RoadSplitPreview {
    pub road: RoadID,
    pub position: Vec3,
}

#[derive(Clone, Copy, Debug)]
pub struct JunctionPreview {
    pub existing: Option<IntersectionID>,
    pub position: Vec3,
    pub previous_roundabout_radius: Option<f32>,
    pub roundabout_radius: Option<f32>,
}

#[derive(Clone, Debug)]
pub struct JunctionPlacementPreview {
    pub topology: RoadTopologyPreview,
    pub outlines: Vec<Vec<Vec3>>,
}

#[derive(Clone, Debug)]
pub struct ConnectionOutcome {
    pub road: RoadID,
    /// Final junction on the destination side, even after a shallow merge.
    pub destination: IntersectionID,
    pub src: Option<IntersectionID>,
    pub dst: Option<IntersectionID>,
    pub replacements: BTreeMap<RoadID, Vec<RoadID>>,
}

pub(crate) struct CrossingWork<'a> {
    remaining: &'a mut usize,
    tiles: &'a mut usize,
    samples: &'a mut usize,
}

impl<'a> CrossingWork<'a> {
    pub(crate) fn new(
        remaining: &'a mut usize,
        tiles: &'a mut usize,
        samples: &'a mut usize,
    ) -> Self {
        Self {
            remaining,
            tiles,
            samples,
        }
    }

    fn charge(&mut self, work: usize) -> Result<(), ConnectionError> {
        Ok(spend_water_work(self.remaining, work)?)
    }

    /// The work and samples left, to give back what an attempt that was skipped spent.
    fn saved(&self) -> (usize, usize) {
        (*self.remaining, *self.samples)
    }

    fn restore(&mut self, (remaining, samples): (usize, usize)) {
        *self.remaining = remaining;
        *self.samples = samples;
    }

    fn profile(&mut self, length: f32) -> Result<(), ConnectionError> {
        let samples = (length.ceil() as usize).max(2).saturating_add(2);
        spend_water_work(self.samples, samples)?;
        self.charge(samples)
    }

    fn tile(&mut self) -> Result<(), ConnectionError> {
        spend_water_work(self.tiles, 1)?;
        self.charge(1)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum TopologyIntent {
    Link,
    Footpath,
    Merge([RoadID; 2]),
    Replacement(RoadID),
    Ring(IntersectionID, crate::map::MiniRoundaboutAction),
    Inverse,
}

/// Existing records have their live keys from preparation. New roads are
/// bound to their allocation role when the stock arenas allocate them.
#[derive(Clone, Copy, Debug)]
pub(crate) enum RoadAllocation {
    Existing(RoadID),
    Link(usize),
    Merge(usize),
    Split(RoadID, usize),
    Revive(RoadID),
}

impl RoadAllocation {
    pub(in crate::map) fn bind(
        self,
        allocated: &[RoadID],
        split_children: &BTreeMap<RoadID, [RoadID; 2]>,
    ) -> RoadID {
        match self {
            Self::Existing(id) | Self::Revive(id) => id,
            Self::Link(index) => allocated[index],
            // A single Link allocates its original road before either merge.
            Self::Merge(index) => allocated[1 + index],
            Self::Split(road, child) => split_children[&road][child],
        }
    }
}

/// The before records use live keys. The after records share the projection's
/// key space, including both lane ends and the parent of every turn.
#[derive(Clone)]
pub(crate) struct StaticTopologyProjection {
    pub(crate) intent: TopologyIntent,
    pub(crate) revision: crate::map::StaticEditRevision,
    pub(crate) road_keys: BTreeMap<RoadID, RoadAllocation>,
    pub(crate) junction_keys: BTreeMap<IntersectionID, IntersectionID>,
    pub(crate) roads: BTreeMap<RoadID, [Option<Road>; 2]>,
    pub(crate) lanes: BTreeMap<crate::map::LaneID, crate::map::Lane>,
    pub(crate) before_lanes: BTreeMap<crate::map::LaneID, crate::map::Lane>,
    pub(crate) junctions: BTreeMap<IntersectionID, [Option<Intersection>; 2]>,
    pub(crate) support: BTreeMap<IntersectionID, [Option<AABB>; 2]>,
    pub(crate) deck_support: BTreeMap<RoadID, [Option<AABB>; 2]>,
    pub(crate) renames: BTreeMap<RoadID, Vec<RoadID>>,
    pub(crate) sites: BTreeSet<ProjectKind>,
    pub(crate) reclipped_roads: BTreeSet<RoadID>,
    lane_roads: BTreeSet<RoadID>,
    pub(crate) rebuilt_junctions: BTreeSet<IntersectionID>,
}

impl StaticTopologyProjection {
    pub(in crate::map) fn exact(
        map: &Map,
        intent: TopologyIntent,
        roads: BTreeMap<RoadID, [Option<Road>; 2]>,
        lanes: BTreeMap<crate::map::LaneID, [Option<crate::map::Lane>; 2]>,
        junctions: BTreeMap<IntersectionID, [Option<Intersection>; 2]>,
        sites: BTreeSet<ProjectKind>,
    ) -> Self {
        let road_keys = roads.iter().map(|(&id, [before, _])| {
            let allocation = if before.is_some() {
                RoadAllocation::Existing(id)
            } else {
                RoadAllocation::Revive(id)
            };
            (id, allocation)
        }).collect();
        let junction_keys = junctions.keys().map(|&id| (id, id)).collect();
        let support = junctions.iter().map(|(&id, [before, after])| {
            let kept = |road| roads.get(&road).map_or_else(
                || map.get(road), |[_, after]| after.as_ref(),
            );
            (
                id,
                [
                    before.as_ref().and_then(|joint| junction_support_bounds(joint, &map.roads)),
                    after.as_ref().and_then(|joint| junction_support_with(joint, kept)),
                ],
            )
        }).collect();
        let deck_support = roads.iter().map(|(&id, sides)| {
            (id, sides.each_ref().map(|road| road.as_ref().map(road_support_bounds)))
        }).collect();
        let (mut before_lanes, mut after_lanes) = (BTreeMap::new(), BTreeMap::new());
        for (id, [before, after]) in lanes {
            before_lanes.extend(before.map(|lane| (id, lane)));
            after_lanes.extend(after.map(|lane| (id, lane)));
        }
        Self {
            intent,
            revision: crate::map::StaticEditRevision::new(map),
            road_keys,
            junction_keys,
            roads,
            lanes: after_lanes,
            before_lanes,
            junctions,
            support,
            deck_support,
            renames: BTreeMap::new(),
            sites,
            reclipped_roads: BTreeSet::new(),
            lane_roads: BTreeSet::new(),
            rebuilt_junctions: BTreeSet::new(),
        }
    }

    pub(in crate::map) fn matches(&self, map: &Map) -> bool {
        use crate::map::same_record;
        self.revision == crate::map::StaticEditRevision::new(map)
            && self.before_lanes.iter().all(|(&id, lane)| same_record(Some(lane), map.get(id)))
            && self.roads.values().all(|[before, _]| {
                before.as_ref().is_none_or(|road| same_record(Some(road), map.get(road.id)))
            })
            && self.junctions.values().all(|[before, _]| {
                before.as_ref().is_none_or(|joint| same_record(Some(joint), map.get(joint.id)))
            })
    }

    /// Bind newly allocated IDs and publish the prepared records. Allocation
    /// and site bookkeeping are handled by the existing journalled primitives.
    pub(in crate::map) fn install(
        &self,
        map: &mut Map,
        allocated: &[RoadID],
        split_children: &BTreeMap<RoadID, [RoadID; 2]>,
    ) {
        let roads: BTreeMap<_, _> = self.road_keys.iter().filter_map(|(&local, &source)| {
            self.roads[&local][1].as_ref()?;
            Some((local, source.bind(allocated, split_children)))
        }).collect();
        let mut junctions = self.junction_keys.clone();
        let mut lanes = BTreeMap::new();
        for (&local, &live) in &roads {
            let staged = self.roads[&local][1].as_ref().unwrap();
            let road = &map.roads[live];
            junctions.extend([(staged.src, road.src), (staged.dst, road.dst)]);
            if !self.lane_roads.contains(&local) {
                continue;
            }
            lanes.extend(staged.lanes_iter().zip(road.lanes_iter()).map(|((from, kind), (to, actual))| {
                debug_assert_eq!(kind, actual);
                (from, to)
            }));
        }
        for (&local, &live) in &roads {
            let staged = self.roads[&local][1].as_ref().unwrap();
            if self.reclipped_roads.contains(&local) {
                map.roads[live].copy_projected_clip(staged);
                let preserve_parking = map.has_mini(junctions[&staged.src]) || map.has_mini(junctions[&staged.dst]);
                for (id, kind) in staged.lanes_iter() {
                    let lane = &mut map.lanes[lanes[&id]];
                    let points = &self.lanes[&id].points;
                    let moved = lane.points.as_slice() != points.as_slice();
                    if moved {
                        lane.points = points.clone();
                    }
                    if moved && kind == LaneKind::Parking && !preserve_parking {
                        let id = lane.id;
                        map.parking.generate_spots(&map.lanes[id]);
                    }
                }
            } else if interfaces(staged) != interfaces(&map.roads[live]) {
                map.roads[live].copy_projected_interfaces(staged);
            } else {
                continue;
            }
            map.parking.clean_reuse();
            map.spatial_map.update_auxiliary(&map.roads[live]);
            map.queue_projected_road(live);
        }
        for (&local, sides) in &self.junctions {
            let Some(staged) = sides[1].as_ref() else { continue };
            let live = junctions[&local];
            if self.rebuilt_junctions.contains(&local) && !map.has_mini(live) {
                let mut next = staged.clone();
                next.roads = staged.roads.iter().map(|road| roads[road]).collect();
                next.remap_turns(live, |lane| lanes[&lane]);
                next.apply_turn_mask(map.junction_rules(live));
                map.intersections[live] = next;
            } else {
                let joint = &mut map.intersections[live];
                joint.radius = staged.radius;
            }
            map.publish_projected_junction(live, self.support[&local][1]);
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(in crate::map) enum LinkMergeMode {
    Skip,
    Tracked,
    Raw,
}

#[derive(Clone)]
pub(in crate::map) struct PreparedLinkMerge {
    pub(in crate::map) inputs: [RoadAllocation; 2],
    pub(in crate::map) road: RoadID,
    pub(in crate::map) pattern: LanePattern,
    pub(in crate::map) projection: std::sync::Arc<StaticTopologyProjection>,
    pub(in crate::map) frontage_work: usize,
    #[cfg(test)]
    lot_allowance: usize,
}

#[derive(Clone)]
pub(in crate::map) struct PreparedLinkMerges {
    pub(in crate::map) initial: std::sync::Arc<StaticTopologyProjection>,
    pub(in crate::map) steps: [Option<PreparedLinkMerge>; 2],
}

#[derive(Clone)]
pub(crate) struct PreparedTopologyEdit {
    revision: crate::map::StaticEditRevision,
    pub(crate) profile: PolyLine3,
    pub(crate) elevated: bool,
    pub(crate) check_water: bool,
    profile_error: Option<PointGenerateError>,
    pub(crate) preview: RoadPreview,
    pub(in crate::map) link_merges: Option<PreparedLinkMerges>,
    mini_reclip: Option<IntersectionID>,
    pub(crate) frontage_work: usize,
    pub(crate) walking: Option<PreparedWalkingTopology>,
    pub(crate) projection: Option<std::sync::Arc<StaticTopologyProjection>>,
}

#[derive(Clone)]
pub(crate) struct PreparedWalkingTopology {
    pub(crate) sides: [Option<crate::map::RoadSide>; 2],
    pub(crate) approaches: Vec<PreparedApproach>,
}

#[derive(Clone)]
pub(crate) struct PreparedApproach {
    pub(crate) road: RoadID,
    pub(crate) child: Option<usize>,
    pub(crate) ordinal: usize,
    pub(crate) points: PolyLine3,
}

impl PreparedTopologyEdit {
    pub(in crate::map) fn mini_reclip(&self) -> Option<IntersectionID> {
        self.mini_reclip
    }

    pub(crate) fn validate_profile(&self) -> Result<(), ConnectionError> {
        check_profile_error(self.profile_error)
    }

    pub(crate) fn matches(&self, map: &Map) -> bool {
        self.revision == crate::map::StaticEditRevision::new(map)
            && self.projection.as_ref().is_none_or(|plan| plan.matches(map))
    }

    /// This edit prepared on `map`, for the copy of it that stages the edit: the copy is the
    /// same topology under an identity of its own.
    pub(crate) fn staged_on(&self, map: &Map) -> Self {
        let mut edit = self.clone();
        edit.revision = crate::map::StaticEditRevision::new(map);
        if let Some(plan) = &mut edit.projection {
            std::sync::Arc::make_mut(plan).revision = edit.revision;
        }
        edit
    }
}

/// The stretches of a footpath that crosses carriageways, staged together against the roads
/// they meet.
pub(crate) struct PreparedCrossing {
    pub(crate) legs: Vec<PreparedTopologyEdit>,
}

/// Stages a footpath from `from` to `to` over the carriageways at `mids`, in the order it meets
/// them: each road is split there and the stretches on either side end at the new junction.
pub(crate) fn prepare_crossing(
    map: &Map,
    from: CrossingEndpoint,
    mids: &[CrossingEndpoint],
    to: CrossingEndpoint,
    profiles: Vec<PolyLine3>,
    check_water: bool,
    preview: bool,
    work: &mut CrossingWork<'_>,
) -> Result<PreparedCrossing, ConnectionError> {
    let pattern = crate::map::SmallRoadPreset::WalkingPath.lane_pattern();
    let mut graph = LocalTopology::new(map, work);
    graph.preview = preview.then(RoadTopologyPreview::default);
    let mut joints = vec![graph.resolve(from)?];
    for &mid in mids {
        joints.push(graph.resolve(mid)?);
    }
    joints.push(graph.resolve(to)?);
    if profiles.len() + 1 != joints.len() {
        return Err(ConnectionError::InvalidEndpoint);
    }
    let mut paths = Vec::with_capacity(profiles.len());
    for (pair, profile) in joints.windows(2).zip(profiles.iter()) {
        let road = graph.add_road(pair[0], pair[1], profile.clone(), &pattern, false, 0)?;
        paths.push(road);
    }
    for &joint in &joints {
        graph.invalidate(joint)?;
    }
    for &path in &paths {
        if graph.roads[path].interfaced_points().length() < 2.0 {
            return Err(ConnectionError::InvalidEndpoint);
        }
    }
    let (sides, approaches) = graph.verify_path_correspondence(&joints, &paths)?;
    let land_outlines = graph.validate_land()?;
    graph.check_ring_minimum()?;
    let frontage_work = graph.frontage_work;
    let (wet, junctions) = if check_water {
        graph.validate()?
    } else {
        (BTreeSet::new(), land_outlines)
    };
    if paths.iter().any(|path| wet.contains(path)) {
        return Err(ConnectionError::Grade);
    }
    let tiled = map.land_ownership().is_tiled();
    let decks: Vec<PolyLine3> = if check_water || tiled {
        paths
            .iter()
            .map(|&path| graph.roads[path].interfaced_points().clone())
            .collect()
    } else {
        profiles.clone()
    };
    let strips: Vec<_> = if preview {
        profiles
            .iter()
            .map(|profile| (profile, pattern.width()))
            .collect()
    } else {
        Vec::new()
    };
    let mut projection = Some(graph.project_records(TopologyIntent::Footpath, &paths, &approaches)?);
    graph.legacy_mouths.clear();
    let (topology, outlines) = graph.finish_preview(&[], &strips);
    let junctions = if junctions.is_empty() {
        outlines
    } else {
        junctions
    };
    let mut topology = Some(topology);
    let last = profiles.len() - 1;
    let mut approaches = Some(approaches);
    let legs = profiles
        .iter()
        .zip(decks)
        .enumerate()
        .map(|(index, (profile, deck))| PreparedTopologyEdit {
            revision: crate::map::StaticEditRevision::new(map),
            profile: profile.clone(),
            elevated: false,
            check_water,
            profile_error: None,
            link_merges: None,
            mini_reclip: None,
            frontage_work,
            walking: Some(PreparedWalkingTopology {
                // The footpath attaches to a curb only at its two ends.
                sides: [
                    if index == 0 { sides[0] } else { None },
                    if index == last { sides[joints.len() - 1] } else { None },
                ],
                approaches: if index == 0 {
                    approaches.take().unwrap_or_default()
                } else {
                    Vec::new()
                },
            }),
            projection: projection.take(),
            preview: RoadPreview {
                deck,
                drawn_span: None,
                junctions: if preview {
                    junctions.clone()
                } else {
                    Vec::new()
                },
                crosses_water: false,
                topology: topology.take().unwrap_or_default(),
            },
        })
        .collect();
    Ok(PreparedCrossing { legs })
}

fn topology_revision(map: &Map) -> (u64, u64, u64, u64, usize) {
    (
        map.identity(),
        map.walking_topology_generation,
        map.environment().water_revision(),
        map.environment().base_revision,
        (map.land_ownership().revision() << 16) | map.pending_construction_cuts.len(),
    )
}

#[derive(Clone, Copy)]
pub(crate) struct CrossingEndpoint {
    pub(crate) kind: ProjectKind,
    pub(crate) pos: Vec3,
    pub(crate) split: Option<(Vec3, usize)>,
}

impl Map {
    pub fn road_preview_revision(&self) -> (u64, u64, u64, u64, usize) {
        topology_revision(self)
    }

    pub(crate) fn land_junction_outline(
        &self,
        id: IntersectionID,
    ) -> Result<Polygon, ConnectionError> {
        let mut work = crate::map::MAX_WATER_BATCH_WORK;
        self.land_junction_outline_with_work(id, &mut work)
    }

    pub(in crate::map) fn land_junction_outline_with_work(
        &self,
        id: IntersectionID,
        remaining: &mut usize,
    ) -> Result<Polygon, ConnectionError> {
        let junction = self.get(id).ok_or(ConnectionError::InvalidEndpoint)?;
        let mut tile_tests = MAX_DECK_TILE_TESTS;
        let mut samples = 65_536;
        let mut work = CrossingWork::new(remaining, &mut tile_tests, &mut samples);
        junction_outline(junction, &self.roads, &mut work)
    }

    pub fn preview_connection(
        &self,
        from: MapProject,
        to: MapProject,
        elbow: Option<Vec2>,
        pattern: &LanePattern,
    ) -> Result<RoadPreview, ConnectionError> {
        let mut work = self
            .needs_topology_preparation()
            .then(WaterTopologyWork::new);
        let (a, b, prepared) = self.prepare_connection(from, to, elbow, pattern, work.as_mut())?;
        if let Some(mut prepared) = prepared {
            check_profile_error(prepared.profile_error)?;
            prepared.preview.drawn_span = Some(RoadDrawnSpan::from_profile(&prepared.profile));
            return Ok(prepared.preview);
        }
        let bounds = self.environment().bounds();
        if !bounds.contains(a.pos.xy())
            || !bounds.contains(b.pos.xy())
            || elbow.is_some_and(|elbow| !bounds.contains(elbow))
        {
            return Err(ConnectionError::OutOfBounds);
        }
        let (deck, error) = Road::generate_points(
            a.pos,
            b.pos,
            segment(a.pos, b.pos, elbow),
            pattern.lanes().any(|(kind, _, _)| kind.is_rail()),
            self.environment(),
        );
        check_profile_error(error)?;
        Ok(RoadPreview {
            drawn_span: Some(RoadDrawnSpan::from_profile(&deck)),
            deck,
            junctions: Vec::new(),
            crosses_water: false,
            topology: RoadTopologyPreview::default(),
        })
    }
}

fn construction_spans(profile: &PolyLine3) -> impl Iterator<Item = geom::Segment3> + '_ {
    // Limit the reach of each spatial query even when a straight deck has only two points.
    let max_span = 4.0 * CELL_SIZE;
    profile.segments().flat_map(move |span| {
        let count = (span.src.xy().distance(span.dst.xy()) / max_span)
            .ceil()
            .max(1.0) as usize;
        (0..count).map(move |part| {
            let at = |i| span.src + (span.dst - span.src) * (i as f32 / count as f32);
            geom::Segment3::new(at(part), at(part + 1))
        })
    })
}

impl Map {
    fn check_unattached_road_clearance(
        &self,
        profile: &PolyLine3,
        width: f32,
        ends: [ProjectKind; 2],
        remaining: &mut usize,
    ) -> Result<(), ConnectionError> {
        let half_width = width * 0.5;
        for span in construction_spans(profile) {
            let bounds = AABB::new_ll_ur(
                span.src.xy().min(span.dst.xy()),
                span.src.xy().max(span.dst.xy()),
            );
            for kind in self
                .spatial_map
                .road_placement_candidates(bounds.expand(half_width), remaining)?
            {
                if ends.contains(&kind) {
                    continue;
                }
                match kind {
                    ProjectKind::Road(id) => {
                        let road = &self.roads[id];
                        // Shared approaches are checked against the staged roads,
                        // including the two new children of a split.
                        if ends.contains(&ProjectKind::Intersection(road.src))
                            || ends.contains(&ProjectKind::Intersection(road.dst))
                            || is_track(road, remaining)?
                        {
                            continue;
                        }
                        let clearance = half_width + road.width * 0.5;
                        check_clearance_span(span, road.points(), clearance, remaining)?;
                    }
                    ProjectKind::Intersection(id) => {
                        spend_water_work(remaining, 1)?;
                        let joint = &self.intersections[id];
                        let clearance = half_width + joint.bcircle().radius;
                        let center = joint.pos.xy().z((joint.pos.z + ROAD_Z_OFFSET) * clearance);
                        let probe = scale_clearance_span(span, clearance);
                        if probe.project(center).distance2(center) <= clearance * clearance {
                            if joint.roads.is_empty() {
                                return Err(ConnectionError::RoadOverlap);
                            }
                            for &arm in &joint.roads {
                                if !is_track(&self.roads[arm], remaining)? {
                                    return Err(ConnectionError::RoadOverlap);
                                }
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
        Ok(())
    }
}

fn is_track(road: &Road, remaining: &mut usize) -> Result<bool, ConnectionError> {
    spend_water_work(remaining, road.n_lanes() + 1)?;
    Ok(road.lanes_iter().all(|(_, kind)| kind.is_rail()))
}

fn scale_clearance_span(span: geom::Segment3, clearance: f32) -> geom::Segment3 {
    // Scale one metre vertically to the horizontal clearance distance.
    let scale = |p: Vec3| p.xy().z(p.z * clearance);
    geom::Segment3::new(scale(span.src), scale(span.dst))
}

fn check_clearance_span(
    span: geom::Segment3,
    other: &PolyLine3,
    clearance: f32,
    remaining: &mut usize,
) -> Result<(), ConnectionError> {
    use crate::transportation::junction_admission::segments_close;

    spend_water_work(remaining, other.len())?;
    let probe = scale_clearance_span(span, clearance);
    if other.segments().any(|span| {
        segments_close(
            probe,
            scale_clearance_span(span, clearance),
            clearance * clearance,
        )
    }) {
        return Err(ConnectionError::RoadOverlap);
    }
    Ok(())
}

fn check_attached_road_clearance(
    road: &Road,
    other: &Road,
    remaining: &mut usize,
) -> Result<(), ConnectionError> {
    use crate::map::road_edit::{clearance_samples, overlaps_beyond_junctions};

    spend_water_work(remaining, road.points().len() + other.points().len())?;
    let outside_shared_mouths = |arm: &Road, adjoining: &Road| {
        let [start, end] = [arm.src, arm.dst].map(|joint| {
            if adjoining.other_end(joint).is_some() {
                arm.interface_from(joint).max(0.0)
            } else {
                0.0
            }
        });
        (start + end < arm.length()).then(|| arm.points().cut(start, end))
    };
    let mut check_centerlines = |a: &PolyLine3, b: &PolyLine3| -> Result<(), ConnectionError> {
        for span in a.segments() {
            check_clearance_span(span, b, 0.001, remaining)?;
        }
        Ok(())
    };

    // A crossing outside either staged mouth needs its own junction. Use a
    // millimetre of horizontal tolerance for the centerlines.
    if let Some(deck) = outside_shared_mouths(road, other) {
        check_centerlines(&deck, other.points())?;
    }
    if let Some(deck) = outside_shared_mouths(other, road) {
        check_centerlines(&deck, road.points())?;
    }

    // Let adjacent arms diverge from their shared junction just as in a widening.
    let shared = [road.src, road.dst].map(|joint| other.other_end(joint).is_some());
    spend_water_work(
        remaining,
        other.points().len().saturating_mul(clearance_samples(road.points())),
    )?;
    if overlaps_beyond_junctions(
        other.points(),
        other.width * 0.5,
        road.points(),
        road.width * 0.5,
        shared,
    ) {
        return Err(ConnectionError::RoadOverlap);
    }
    Ok(())
}

/// Prove that the new deck and every affected road clip and junction can
/// use the dry connection path.
pub(crate) fn connection_is_dry(
    map: &Map,
    from: CrossingEndpoint,
    to: CrossingEndpoint,
    elbow: Option<Vec2>,
    width: f32,
    remaining: &mut usize,
) -> Result<bool, ConnectionError> {
    if map.import_lane_reserve || from.split.is_some() || to.split.is_some() {
        return Ok(false);
    }
    let a = from.pos.xy();
    let b = to.pos.xy();
    let mut min = a.min(b);
    let mut max = a.max(b);
    if let Some(elbow) = elbow {
        let scale = std::f32::consts::FRAC_1_SQRT_2 / 3.0;
        for control in [a + (elbow - a) * scale, b + (elbow - b) * scale] {
            min = min.min(control);
            max = max.max(control);
        }
    }
    let link_bounds = AABB::new_ll_ur(min, max).expand(width * 5.0 + 56.0);
    let env = map.environment();
    let mut dry_chunks = BTreeSet::new();
    let mut check = |bounds: AABB, remaining: &mut usize| -> Result<bool, ConnectionError> {
        for chunk in env.covered_chunks(bounds) {
            spend_water_work(remaining, 1)?;
            if dry_chunks.contains(&chunk) {
                continue;
            }
            let mut wet = env.water_tiles(chunk).peekable();
            if wet.peek().is_none() {
                dry_chunks.insert(chunk);
                continue;
            }
            spend_water_work(remaining, crate::map::TERRAIN_CHUNK_RESOLUTION.pow(2))?;
            for tile in wet {
                let tile = tile_bounds(tile.tile);
                if bounds.ll.x < tile.ur.x
                    && bounds.ur.x > tile.ll.x
                    && bounds.ll.y < tile.ur.y
                    && bounds.ur.y > tile.ll.y
                {
                    return Ok(false);
                }
            }
        }
        Ok(true)
    };
    if !check(link_bounds, remaining)? {
        return Ok(false);
    }

    let mut roots = BTreeSet::new();
    for endpoint in [from, to] {
        if let ProjectKind::Intersection(id) = endpoint.kind {
            roots.insert(id);
        }
    }
    let mut junctions = roots.clone();
    for &id in &roots {
        for &road in &map.intersections[id].roads {
            spend_water_work(remaining, 1)?;
            junctions.insert(map.roads[road].other_end(id).unwrap());
        }
    }
    let mut road_bounds = BTreeMap::new();
    for id in junctions {
        let inter = &map.intersections[id];
        let xy = inter.pos.xy();
        let mut bounds = AABB::new_ll_ur(xy, xy);
        if roots.contains(&id) {
            bounds = bounds.union(link_bounds);
        }
        for &id in &inter.roads {
            spend_water_work(remaining, 1)?;
            let road = &map.roads[id];
            let bounds_of_road = match road_bounds.entry(id) {
                std::collections::btree_map::Entry::Occupied(entry) => *entry.get(),
                std::collections::btree_map::Entry::Vacant(entry) => {
                    spend_water_work(remaining, road.points().len())?;
                    *entry.insert(
                        road.points()
                            .bbox()
                            .flatten()
                            .expand(road.width * 5.0 + 2.0),
                    )
                }
            };
            bounds = bounds.union(bounds_of_road);
        }
        if let Some(roundabout) = inter.turn_policy.roundabout {
            let radius = roundabout.radius + 4.0 + LaneKind::Walking.width();
            if !radius.is_finite() || radius < 0.0 {
                return Ok(false);
            }
            bounds = bounds.union(AABB::centered(xy, Vec2::splat(radius * 2.0)));
        }
        // Junction turns use cubic tangent lengths below 0.66 times the
        // chord. Their two control points can extend at most 0.22 chords.
        let reach = 0.22 * bounds.size().mag();
        if !check(bounds.expand(reach), remaining)? {
            return Ok(false);
        }
    }
    Ok(true)
}

pub(crate) fn segment(from: Vec3, to: Vec3, elbow: Option<Vec2>) -> RoadSegmentKind {
    elbow.map_or(RoadSegmentKind::Straight, |elbow| {
        RoadSegmentKind::from_elbow(from.xy(), to.xy(), elbow)
    })
}

fn check_profile_error(error: Option<PointGenerateError>) -> Result<(), ConnectionError> {
    match error {
        Some(PointGenerateError::OutsideOfMap) => Err(ConnectionError::OutOfBounds),
        Some(PointGenerateError::TooSteep) => Err(ConnectionError::Grade),
        None => Ok(()),
    }
}

pub(crate) fn prepare_topology(
    map: &Map,
    from: CrossingEndpoint,
    to: CrossingEndpoint,
    elbow: Option<Vec2>,
    pattern: &LanePattern,
    check_water: bool,
    merge_mode: LinkMergeMode,
    road_preview: bool,
    check_clearance: bool,
    work: &mut CrossingWork<'_>,
) -> Result<PreparedTopologyEdit, ConnectionError> {
    let env = map.environment();
    let bounds = env.bounds();
    let ends = [from.kind, to.kind];
    let legacy_ground = map.uses_legacy_ground_profile(ends, elbow);
    for xy in [Some(from.pos.xy()), Some(to.pos.xy()), elbow]
        .into_iter()
        .flatten()
    {
        if !bounds.contains(xy) && !legacy_ground {
            return Err(ConnectionError::OutOfBounds);
        }
    }
    if check_water {
        for endpoint in [from, to] {
            if endpoint.kind == ProjectKind::Ground && env.is_water(endpoint.pos.xy()) {
                return Err(ConnectionError::WetAnchor(tile_at(endpoint.pos.xy())));
            }
        }
        let a = from.pos.xy();
        let b = to.pos.xy();
        let length = elbow.map_or(a.distance(b), |p| {
            a.distance(b)
                + (a.distance(p) + b.distance(p)) * (2.0 * std::f32::consts::FRAC_1_SQRT_2 / 3.0)
        });
        work.profile(length)?;
    }
    let elevated = Road::is_elevated_span(from.pos, to.pos, env);
    let (profile, mut error) = Road::generate_points_with_span(
        from.pos,
        to.pos,
        segment(from.pos, to.pos, elbow),
        pattern.lanes().any(|(kind, _, _)| kind.is_rail()),
        env,
        elevated,
    );
    // Unrestricted straight ground links used the heightfinder's fallback
    // where legacy terrain runs out. Keep that profile in both quote and commit.
    if legacy_ground && error == Some(PointGenerateError::OutsideOfMap) {
        error = None;
    }
    if map.land_ownership().is_tiled() || pattern.is_walking_path() {
        check_profile_error(error)?;
    }
    if check_water && error == Some(PointGenerateError::OutsideOfMap) {
        return Err(ConnectionError::OutOfBounds);
    }

    let (profile, lifted) = if check_water {
        raise_crossing(profile, pattern.width(), env, work)?
    } else {
        (profile, false)
    };
    if check_clearance && !check_water {
        check_profile_error(error)?;
    }
    // Legacy at-grade railway crossings use the existing rail safety checks.
    if check_clearance && !pattern.lanes().all(|(kind, _, _)| kind.is_rail()) {
        map.check_unattached_road_clearance(&profile, pattern.width(), ends, work.remaining)?;
    }
    let elevated = (elevated || lifted) && error != Some(PointGenerateError::OutsideOfMap);
    let mut prepared = stage_connection(
        map,
        from,
        to,
        profile,
        pattern,
        elevated,
        check_water,
        merge_mode,
        road_preview,
        check_clearance,
        work,
    )?;
    if !check_water {
        prepared.profile_error = error;
    }
    Ok(prepared)
}

fn stage_connection(
    map: &Map,
    from: CrossingEndpoint,
    to: CrossingEndpoint,
    profile: PolyLine3,
    pattern: &LanePattern,
    elevated: bool,
    check_water: bool,
    merge_mode: LinkMergeMode,
    road_preview: bool,
    check_clearance: bool,
    work: &mut CrossingWork<'_>,
) -> Result<PreparedTopologyEdit, ConnectionError> {
    let mut graph = LocalTopology::new(map, work);
    graph.preview = road_preview.then(RoadTopologyPreview::default);
    let src = graph.resolve(from)?;
    let dst = graph.resolve(to)?;
    let mut id = graph.add_road(src, dst, profile.clone(), pattern, elevated, 0)?;
    // Railways keep the rail safety checks, as for the roads they cross.
    if check_clearance && !pattern.lanes().all(|(kind, _, _)| kind.is_rail()) {
        let attached: BTreeSet<_> = [src, dst]
            .into_iter()
            .flat_map(|joint| graph.junctions[joint].roads.iter().copied())
            .filter(|&road| road != id)
            .collect();
        for arm in attached {
            if is_track(&graph.roads[arm], graph.work.remaining)? {
                continue;
            }
            check_attached_road_clearance(
                &graph.roads[id],
                &graph.roads[arm],
                graph.work.remaining,
            )?;
        }
    }
    let tiled = map.land_ownership().is_tiled();
    graph.invalidate(src)?;
    graph.invalidate(dst)?;
    let walking = if pattern.is_walking_path() {
        if elevated {
            return Err(ConnectionError::Grade);
        }
        let road = &graph.roads[id];
        if road.interfaced_points().length() < 2.0 {
            return Err(ConnectionError::InvalidEndpoint);
        }
        let (sides, approaches) = graph.verify_path_correspondence(&[src, dst], &[id])?;
        Some(PreparedWalkingTopology {
            sides: [sides[0], sides[1]],
            approaches,
        })
    } else {
        None
    };
    let land_outlines = graph.validate_land()?;
    graph.check_ring_minimum()?;
    let frontage_work = graph.frontage_work;
    let (mut wet, mut junctions) = if check_water {
        graph.validate()?
    } else {
        (BTreeSet::new(), land_outlines)
    };
    let mini_reclip = graph.mini_reclip();
    let initial = graph.project_records(
        if walking.is_some() { TopologyIntent::Footpath } else { TopologyIntent::Link },
        &[id],
        walking.as_ref().map_or(&[], |walking| walking.approaches.as_slice()),
    )?;
    let mut steps = [None, None];
    let link = id;
    let stage_merge_layout = merge_mode != LinkMergeMode::Skip
        && (check_water
            || [src, dst]
                .into_iter()
                .any(|joint| graph.shallow_merge_roads(joint).is_some()));
    if stage_merge_layout {
        // Tiled commit generates the split children and the connecting road
        // before the first merge. Unrestricted commit generates only the link.
        let mut frontage: Vec<_> = graph
            .patterns
            .iter()
            .filter(|(road, _)| tiled || **road == id)
            .filter_map(|(&road, pattern)| {
                FrontageGeneration::bound(&graph.roads[road], pattern, tiled)
            })
            .collect();
        for (end, junction) in [src, dst].into_iter().enumerate() {
            let new_lots = frontage.iter().map(|generation| generation.count).sum();
            // A merge the work cannot cover is left unmade, as before the preview was
            // staged: the junction stays and the road is placed.
            let merge = match graph.stage_shallow_merge(junction, link, &frontage, new_lots, merge_mode) {
                Err(ConnectionError::WorkLimit) => None,
                merge => merge?,
            };
            if let Some((step, (next_wet, next_junctions))) = merge {
                id = step.road;
                wet = next_wet;
                junctions = next_junctions;
                if tiled {
                    // The first successful merge can generate more frontage
                    // before the second clearance and reassignment.
                    frontage.extend(FrontageGeneration::bound(
                        &graph.roads[id],
                        &step.pattern,
                        true,
                    ));
                }
                steps[end] = Some(step);
            }
        }
    }
    let final_merge = steps.iter().rev().flatten().next();
    let deck = if check_water || tiled || final_merge.is_some() {
        graph.roads[id].interfaced_points().clone()
    } else {
        profile.clone()
    };
    let projection = final_merge.map_or_else(|| initial.clone(), |step| step.projection.clone());
    let link_merges = final_merge.is_some().then_some(PreparedLinkMerges { initial, steps });
    graph.legacy_mouths.clear();
    let (topology, outlines) = graph.finish_preview(&[], &[(&profile, pattern.width())]);
    let drawn_span = road_preview.then(|| RoadDrawnSpan::from_profile(&profile));
    if junctions.is_empty() {
        junctions = outlines;
    }
    Ok(PreparedTopologyEdit {
        revision: crate::map::StaticEditRevision::new(map),
        profile,
        elevated,
        check_water,
        profile_error: None,
        link_merges,
        mini_reclip,
        frontage_work,
        walking,
        projection: Some(projection),
        preview: RoadPreview {
            deck,
            drawn_span,
            junctions,
            crosses_water: wet.contains(&id),
            topology,
        },
    })
}

fn tile_at(xy: Vec2) -> WaterTileCoord {
    let tile = (xy / CELL_SIZE).floor();
    WaterTileCoord(tile.x as i16, tile.y as i16)
}

fn wet_tiles(
    env: &Environment,
    footprint: &[Vec2],
    work: &mut CrossingWork<'_>,
    mut visit: impl FnMut(WaterTileCoord, f32) -> Result<(), ConnectionError>,
) -> Result<(), ConnectionError> {
    work.charge(footprint.len())?;
    let Some(shape) = WaterFootprint::new(footprint) else {
        return Ok(());
    };
    let bbox = bounds_of(footprint);
    let world = env.bounds();
    let min = bbox.ll.max(world.ll);
    let max = bbox.ur.min(world.ur);
    if max.x <= min.x || max.y <= min.y {
        return Ok(());
    }
    let min = tile_at(min);
    let max = (max / CELL_SIZE).ceil();
    for y in min.1..max.y as i16 {
        for x in min.0..max.x as i16 {
            work.tile()?;
            let tile = WaterTileCoord(x, y);
            if let Some(surface) = env.water_surface_elevation(tile.center()) {
                work.charge(footprint.len())?;
                if shape.overlaps_tile(tile) {
                    visit(tile, surface)?;
                }
            }
        }
    }
    Ok(())
}

fn raise_crossing(
    profile: PolyLine3,
    width: f32,
    env: &Environment,
    work: &mut CrossingWork<'_>,
) -> Result<(PolyLine3, bool), ConnectionError> {
    let profile_pts = profile.as_slice();
    let mut points = vec![profile.first()];
    let mut offsets = vec![deck_normal(profile_pts, 0) * (width * 0.5)];
    for (i, pair) in profile_pts.windows(2).enumerate() {
        let [a, b] = [pair[0], pair[1]];
        let count = (a.xy().distance(b.xy()) / (CELL_SIZE * 0.5))
            .ceil()
            .max(1.0) as usize;
        work.charge(count)?;
        let normal = (b - a)
            .xy()
            .try_normalize()
            .unwrap_or(Vec2::ZERO)
            .perpendicular();
        for part in 1..count {
            points.push(a + (b - a) * (part as f32 / count as f32));
            offsets.push(normal * (width * 0.5));
        }
        points.push(b);
        offsets.push(deck_normal(profile_pts, i + 1) * (width * 0.5));
    }
    let mut needed = vec![f32::NEG_INFINITY; points.len()];
    let mut first_water = None;
    for i in 1..points.len() {
        let a = points[i - 1].xy();
        let b = points[i].xy();
        let [u, v] = [offsets[i - 1], offsets[i]];
        wet_tiles(env, &[a + u, a - u, b - v, b + v], work, |tile, surface| {
            first_water.get_or_insert(tile);
            let z = surface + WATER_BRIDGE_CLEARANCE + ROAD_Z_OFFSET + 0.002;
            needed[i - 1] = needed[i - 1].max(z);
            needed[i] = needed[i].max(z);
            Ok(())
        })?;
    }
    let Some(tile) = first_water else {
        return Ok((profile, false));
    };
    if points.iter().zip(&needed).all(|(p, z)| p.z + 0.002 >= *z) {
        return Ok((profile, true));
    }

    for (point, required) in points.iter().zip(&mut needed) {
        *required = required.max(point.z);
    }
    for i in 1..points.len() {
        let run = points[i - 1].xy().distance(points[i].xy());
        needed[i] = needed[i].max(needed[i - 1] - run * RAMP_GRADE);
    }
    for i in (1..points.len()).rev() {
        let run = points[i - 1].xy().distance(points[i].xy());
        needed[i - 1] = needed[i - 1].max(needed[i] - run * RAMP_GRADE);
    }
    if needed[0] > profile.first().z + CLEARANCE_EPSILON
        || *needed.last().unwrap() > profile.last().z + CLEARANCE_EPSILON
    {
        return Err(ConnectionError::WaterClearance(tile));
    }
    let last = points.len() - 1;
    for i in 1..last {
        points[i].z = needed[i];
    }
    Ok((PolyLine3::new(points), true))
}

// Uses the deck renderer's miter and endpoint normals, including its acute-join cap.
fn deck_normal(points: &[Vec3], i: usize) -> Vec2 {
    if i == 0 || i == points.len() - 1 {
        let a = i.min(points.len() - 2);
        let direction = (points[a + 1] - points[a])
            .try_normalize()
            .unwrap_or(Vec3::ZERO);
        return -direction.xy().perpendicular();
    }
    let a = (points[i] - points[i - 1])
        .xy()
        .try_normalize()
        .unwrap_or(Vec2::ZERO);
    let b = (points[i] - points[i + 1])
        .xy()
        .try_normalize()
        .unwrap_or(Vec2::ZERO);
    let side = a.perp_dot(b);
    let normal = match (a + b).try_normalize() {
        Some(normal) if side >= 0.01 => normal,
        Some(normal) if side <= -0.01 => -normal,
        _ => -a.perpendicular(),
    };
    normal / a.perp_dot(normal).max(0.1)
}

pub(crate) fn land_deck_triangles(road: &Road) -> impl Iterator<Item = [Vec3; 3]> + '_ {
    let points = road.interfaced_points().as_slice();
    let edge = |i| {
        let offset = (deck_normal(points, i) * (road.width * 0.5)).z0();
        [points[i] + offset, points[i] - offset]
    };
    (1..points.len()).flat_map(move |i| {
        let [a, b] = edge(i - 1);
        let [c, d] = edge(i);
        [[a, b, c], [d, c, b]]
    })
}

// Clip in XY while interpolating Z along the triangles. Both edge-only contact
// and the minimum height over the positive-area intersection are then exact.
fn clipped_deck_height(triangle: [Vec3; 3], bounds: AABB) -> Option<f32> {
    let mut vertices = [Vec3::ZERO; 8];
    vertices[..3].copy_from_slice(&triangle);
    let mut len = 3;
    for (axis, edge, sign) in [
        (0, bounds.ll.x, 1.0),
        (0, bounds.ur.x, -1.0),
        (1, bounds.ll.y, 1.0),
        (1, bounds.ur.y, -1.0),
    ] {
        if len == 0 {
            return None;
        }
        let old = vertices;
        let distance = |point: Vec3| (if axis == 0 { point.x } else { point.y } - edge) * sign;
        let mut a = old[len - 1];
        let mut da = distance(a);
        let mut count = 0;
        for &b in &old[..len] {
            let db = distance(b);
            if (da < 0.0) != (db < 0.0) {
                vertices[count] = a + (b - a) * (da / (da - db));
                count += 1;
            }
            if db >= 0.0 {
                vertices[count] = b;
                count += 1;
            }
            a = b;
            da = db;
        }
        len = count;
    }
    if len < 3 {
        return None;
    }
    let origin = vertices[0].xy();
    let area = vertices[1..len]
        .windows(2)
        .map(|pair| (pair[0].xy() - origin).perp_dot(pair[1].xy() - origin))
        .sum::<f32>();
    (area.abs() > 0.0).then(|| {
        vertices[..len]
            .iter()
            .map(|p| p.z)
            .fold(f32::INFINITY, f32::min)
    })
}

fn tile_bounds(tile: WaterTileCoord) -> AABB {
    AABB::new_ll_size(tile.corner(), Vec2::splat(CELL_SIZE))
}

fn validate_deck_height(
    road: &Road,
    tile: WaterTileCoord,
    surface: f32,
    height: f32,
) -> Result<(), ConnectionError> {
    if !road.elevated_span() {
        return Err(ConnectionError::AtGrade(tile));
    }
    if height - ROAD_Z_OFFSET + CLEARANCE_EPSILON < surface + WATER_BRIDGE_CLEARANCE {
        return Err(ConnectionError::WaterClearance(tile));
    }
    Ok(())
}

pub(crate) fn grade_fits(points: &PolyLine3) -> bool {
    points.as_slice().windows(2).all(|pair| {
        let delta = pair[1] - pair[0];
        delta.is_finite() && delta.z.abs() <= MAX_SLOPE * delta.xy().mag() + CLEARANCE_EPSILON
    })
}

fn bounds_of(points: &[Vec2]) -> AABB {
    let (min, max) = points
        .iter()
        .fold((points[0], points[0]), |(min, max), &point| {
            (min.min(point), max.max(point))
        });
    AABB::new_ll_ur(min, max)
}

struct FrontageGeneration {
    count: usize,
    bounds: AABB,
}

impl FrontageGeneration {
    fn bound(road: &Road, pattern: &LanePattern, tiled: bool) -> Option<Self> {
        if pattern.is_walking_path()
            || (tiled && road.elevated_span())
            || !pattern
                .lanes()
                .any(|(kind, _, _)| kind == crate::map::LaneKind::Walking)
        {
            return None;
        }
        let count = if tiled {
            crate::map::land_frontage::max_tiled_frontage_lots(road)
        } else {
            // Each successful legacy frontage station advances at least 22 m
            // per side. Wet maps place it along the clipped road.
            let length = road.length().max(road.interfaced_points().length());
            (length / 22.0).ceil() as usize * 2
        };
        let bounds = road
            .points()
            .bbox()
            .flatten()
            .union(road.interfaced_points().bbox().flatten())
            .expand(road.width * 0.5 + 1.0 + crate::map::MAX_LOT_SIZE * 1.5);
        (count > 0).then_some(Self { count, bounds })
    }
}

/// Preserve the live lane port and tangent while joining the freshly clipped
/// interior. The staged plan publishes this exact polyline after the split.
fn retain_lane_approach(
    original: &crate::map::Lane,
    live: IntersectionID,
    staged: &mut crate::map::Lane,
    joint: IntersectionID,
) -> Result<(), ConnectionError> {
    let origin = original.get_inter_node_pos(live);
    let direction = if original.src == live {
        original.points.first_dir()
    } else {
        original.points.last_dir().map(|direction| -direction)
    }
    .ok_or(ConnectionError::Stale)?;
    let backwards = staged.dst == joint;
    if backwards {
        staged.points.reverse();
    }
    if staged.points.length() < 4.0 {
        return Err(ConnectionError::Stale);
    }
    let interior = staged.points.cut_start(2.0);
    let next = interior.first();
    let advance = (next - origin).dot(direction);
    if advance <= 1.0 || (next - origin - direction * advance).mag() > 0.7 {
        return Err(ConnectionError::Stale);
    }
    let neighbor = if original.src == live {
        1
    } else {
        original.points.len() - 2
    };
    let tangent = original
        .points
        .get(neighbor)
        .copied()
        .filter(|&point| {
            let distance = origin.distance(point);
            distance > 0.05 && distance < advance - 0.1
        })
        .unwrap_or(origin + direction * 0.5);
    let mut points = PolyLine3::new(
        [origin, tangent].into_iter().chain(interior.into_vec()).collect()
    );
    if backwards {
        points.reverse();
    }
    staged.points = points;
    Ok(())
}

#[derive(Clone, Copy)]
struct ShallowMerge {
    junction: IntersectionID,
    inputs: [RoadID; 2],
    result: RoadID,
}

struct LocalTopology<'map, 'work, 'budget> {
    map: &'map Map,
    work: &'work mut CrossingWork<'budget>,
    roads: Roads,
    junctions: Intersections,
    junction_keys: BTreeMap<IntersectionID, IntersectionID>,
    live_junctions: BTreeMap<IntersectionID, IntersectionID>,
    road_keys: BTreeMap<RoadID, RoadID>,
    live_roads: BTreeMap<RoadID, RoadID>,
    // Original road lots can survive a split and either staged merge.
    lot_sources: BTreeMap<RoadID, BTreeSet<RoadID>>,
    patterns: BTreeMap<RoadID, LanePattern>,
    splits: BTreeMap<RoadID, [RoadID; 2]>,
    shallow_merges: Vec<ShallowMerge>,
    loaded_junctions: BTreeSet<IntersectionID>,
    changed_roads: BTreeSet<RoadID>,
    changed_junctions: BTreeSet<IntersectionID>,
    rebuilt_junctions: BTreeSet<IntersectionID>,
    legacy_mouths: BTreeMap<IntersectionID, BTreeMap<RoadID, (Vec3, Vec3)>>,
    removed_junctions: BTreeSet<IntersectionID>,
    frontage_work: usize,
    wet_splits: BTreeSet<IntersectionID>,
    spatial: SpatialMap,
    preview: Option<RoadTopologyPreview>,
    lot_parents: BTreeMap<LotID, RoadID>,
}

impl<'map, 'work, 'budget> LocalTopology<'map, 'work, 'budget> {
    fn new(map: &'map Map, work: &'work mut CrossingWork<'budget>) -> Self {
        Self {
            map,
            work,
            roads: Roads::default(),
            junctions: Intersections::default(),
            junction_keys: BTreeMap::new(),
            live_junctions: BTreeMap::new(),
            road_keys: BTreeMap::new(),
            live_roads: BTreeMap::new(),
            lot_sources: BTreeMap::new(),
            patterns: BTreeMap::new(),
            splits: BTreeMap::new(),
            shallow_merges: Vec::new(),
            loaded_junctions: BTreeSet::new(),
            changed_roads: BTreeSet::new(),
            changed_junctions: BTreeSet::new(),
            rebuilt_junctions: BTreeSet::new(),
            legacy_mouths: BTreeMap::new(),
            removed_junctions: BTreeSet::new(),
            frontage_work: 0,
            wet_splits: BTreeSet::new(),
            spatial: SpatialMap::default(),
            preview: None,
            lot_parents: BTreeMap::new(),
        }
    }

    fn junction_shell(&mut self, original: IntersectionID) -> IntersectionID {
        if let Some(&id) = self.junction_keys.get(&original) {
            return id;
        }
        let live = &self.map.intersections[original];
        let id = self.new_junction(live.pos);
        let junction = &mut self.junctions[id];
        junction.radius = live.radius;
        junction.turn_policy = live.turn_policy;
        junction.mini_roundabout = live.mini_roundabout;
        junction.light_policy = live.light_policy;
        self.junction_keys.insert(original, id);
        self.live_junctions.insert(id, original);
        id
    }

    fn new_junction(&mut self, pos: Vec3) -> IntersectionID {
        Intersection::make(&mut self.junctions, &mut self.spatial, pos)
    }

    fn load_road(&mut self, original: RoadID) -> Result<RoadID, ConnectionError> {
        if let Some(&id) = self.road_keys.get(&original) {
            return Ok(id);
        }
        let live = &self.map.roads[original];
        self.work
            .charge(live.points().len() + live.interfaced_points().len() + live.n_lanes() + 1)?;
        let src = self.junction_shell(live.src);
        let dst = self.junction_shell(live.dst);
        let id = live.copy_geometry(&mut self.roads, src, dst);
        let [forward, backward] = live.directed_lanes();
        use crate::map::LaneDirection::{Backward, Forward};
        self.roads[id].install_lane_keys(
            forward
                .iter()
                .rev()
                .map(|&(id, kind)| (id, kind, Forward))
                .chain(backward.iter().map(|&(id, kind)| (id, kind, Backward))),
        );
        // The copied lane keys already make a path a path; a second marker would hide it
        // from the interface rules and trim it differently from the live junction.
        debug_assert_eq!(live.is_walking_path(), self.roads[id].is_walking_path());
        self.road_keys.insert(original, id);
        self.live_roads.insert(id, original);
        Ok(id)
    }

    fn load_junction(
        &mut self,
        original: IntersectionID,
    ) -> Result<IntersectionID, ConnectionError> {
        let id = self.junction_shell(original);
        if self.loaded_junctions.insert(original) {
            let live = &self.map.intersections[original];
            self.work.charge(live.roads.len())?;
            let arms = live
                .roads
                .iter()
                .map(|&road| self.load_road(road))
                .collect::<Result<_, _>>()?;
            self.junctions[id].roads = arms;
        }
        Ok(id)
    }

    fn ensure_arms(&mut self, id: IntersectionID) -> Result<(), ConnectionError> {
        if let Some(&original) = self.live_junctions.get(&id) {
            self.load_junction(original)?;
        }
        Ok(())
    }

    fn resolve(&mut self, endpoint: CrossingEndpoint) -> Result<IntersectionID, ConnectionError> {
        match endpoint.kind {
            ProjectKind::Ground => Ok(self.new_junction(endpoint.pos)),
            ProjectKind::Intersection(id) => self.load_junction(id),
            ProjectKind::Road(original) => {
                let (point, index) = endpoint.split.ok_or(ConnectionError::InvalidEndpoint)?;
                let live = &self.map.roads[original];
                let src = self.load_junction(live.src)?;
                let dst = self.load_junction(live.dst)?;
                let original = self.road_keys[&original];
                let road = self.remove_road(original);
                let pattern = live.pattern(&self.map.lanes);
                let [before, after] = road.split_profiles(point, index);
                if before.len() < 2 || after.len() < 2 {
                    return Err(ConnectionError::InvalidEndpoint);
                }
                let junction = self.new_junction(endpoint.pos);
                if road.elevated_span() {
                    self.wet_splits.insert(junction);
                }
                let before =
                    self.add_road(src, junction, before, &pattern, road.elevated_span(), 0)?;
                let after =
                    self.add_road(junction, dst, after, &pattern, road.elevated_span(), 0)?;
                let live = self.live_roads[&original];
                if let Some(preview) = &mut self.preview {
                    preview.splits.push(RoadSplitPreview {
                        road: live,
                        position: endpoint.pos,
                    });
                }
                self.splits.insert(live, [before, after]);
                self.lot_sources.insert(before, BTreeSet::from([live]));
                self.lot_sources.insert(after, BTreeSet::from([live]));
                self.invalidate(src)?;
                self.invalidate(dst)?;
                self.invalidate(junction)?;
                // Commit projects each surviving lot against both raw child profiles.
                let segments = [before, after]
                    .into_iter()
                    .map(|child| self.roads[child].points().len() - 1)
                    .sum::<usize>();
                self.work
                    .charge(self.map.road_lot_count(live).saturating_mul(segments))?;
                self.reserve_reassigned_lots([live], None, &[])?;
                if let Some(preview) = &mut self.preview {
                    let children = [&self.roads[before], &self.roads[after]];
                    for id in self.map.road_lots(live) {
                        if preview.removed_lots.contains(&id) {
                            continue;
                        }
                        let parent = (!self.map.no_frontage.contains(&live))
                            .then(|| {
                                self.map.lots[id].split_frontage(self.map.environment(), children)
                            })
                            .flatten();
                        if let Some(parent) = parent {
                            self.lot_parents.insert(id, parent);
                        } else {
                            preview.removed_lots.insert(id);
                        }
                    }
                }
                Ok(junction)
            }
            _ => Err(ConnectionError::InvalidEndpoint),
        }
    }

    fn add_road(
        &mut self,
        src: IntersectionID,
        dst: IntersectionID,
        points: PolyLine3,
        pattern: &LanePattern,
        elevated: bool,
        new_lots: usize,
    ) -> Result<RoadID, ConnectionError> {
        self.work.charge(
            points.len() + self.junctions[src].roads.len() + self.junctions[dst].roads.len(),
        )?;
        let id = Road::insert_profile(&mut self.roads, src, dst, points, pattern.width(), elevated);
        // The interface and frontage rules need lane kinds before positions are generated.
        self.roads[id].install_lane_keys(
            pattern
                .lanes()
                .map(|(kind, direction, _)| (crate::map::LaneID::default(), kind, direction)),
        );
        self.patterns.insert(id, pattern.clone());
        self.junctions[src].add_road(&self.roads, &self.roads[id]);
        self.junctions[dst].add_road(&self.roads, &self.roads[id]);
        // The live lot-clear pass computes interfaces before invalidation.
        self.update_interfaces(src)?;
        self.update_interfaces(dst)?;
        self.reserve_lot_clearance(id, new_lots)?;
        if let Some(preview) = &mut self.preview {
            let road = &self.roads[id];
            let circles = [src, dst].map(|id| self.junctions[id].bcircle());
            preview.removed_lots.extend(Lot::intersecting_road_lots(
                self.map,
                &road.boldline(),
                circles,
            ));
        }
        Ok(id)
    }

    /// Resolve each old arm to the staged child that still touches that
    /// junction. Compare lane identities by cross-section order before commit.
    fn verify_path_correspondence(
        &mut self,
        endpoints: &[IntersectionID],
        paths: &[RoadID],
    ) -> Result<(Vec<Option<crate::map::RoadSide>>, Vec<PreparedApproach>), ConnectionError> {
        use crate::map::{LaneKind, TurnKind};

        let mut sides = vec![None; endpoints.len()];
        let mut approaches = BTreeMap::new();
        let mut affected: BTreeSet<_> = endpoints.iter().copied().collect();
        let splits: Vec<_> = self.splits.keys().copied().collect();
        for id in splits {
            let road = &self.map.roads[id];
            affected.extend([self.junction_keys[&road.src], self.junction_keys[&road.dst]]);
        }
        let mut arms = BTreeSet::new();
        for &joint in &affected {
            self.ensure_arms(joint)?;
            let roads = &self.junctions[joint].roads;
            self.work
                .charge(roads.len().saturating_mul(roads.len()).saturating_mul(32))?;
            arms.extend(roads.iter().copied());
        }

        let mut lanes = Lanes::default();
        for arm in arms {
            let pattern = self.pattern(arm);
            let road = &mut self.roads[arm];
            self.work
                .charge(road.points().len().saturating_mul(pattern.lanes().count()))?;
            road.clear_staged_lanes();
            road.make_lanes(&pattern, &mut lanes);
            for (id, _) in road.lanes_iter() {
                lanes[id].gen_pos(road);
            }
        }
        for joint in affected {
            let staged = &self.junctions[joint];
            let Some(&live) = self.live_junctions.get(&joint) else {
                let Some(endpoint) = endpoints.iter().position(|&id| id == joint) else {
                    continue;
                };
                let attached: Vec<_> = paths
                    .iter()
                    .copied()
                    .filter(|path| staged.roads.contains(path))
                    .collect();
                let other: Vec<_> = staged
                    .roads
                    .iter()
                    .copied()
                    .filter(|id| !attached.contains(id))
                    .collect();
                if other.iter().all(|id| self.roads[*id].is_walking_path()) {
                    continue;
                }
                let [before, after] = other.as_slice() else {
                    return Err(ConnectionError::InvalidEndpoint);
                };
                let turns = staged.turn_policy.generate_turns(staged, &lanes, &self.roads);
                let side = |road, path: RoadID| {
                    crate::map::turn_policy::facing_side(
                        &self.roads[road],
                        joint,
                        self.roads[path].dir_from(joint),
                    )
                };
                // Each footpath leaves the carriageway on a side both of its halves face,
                // and two footpaths at one junction take opposite sides.
                let mut taken = Vec::new();
                for &path in &attached {
                    let facing = side(*before, path);
                    if facing.is_none() || facing != side(*after, path) || taken.contains(&facing) {
                        return Err(ConnectionError::InvalidEndpoint);
                    }
                    taken.push(facing);
                }
                if let [facing] = taken.as_slice() {
                    sides[endpoint] = *facing;
                }
                let through = |src: RoadID, dst: RoadID| {
                    self.roads[src]
                        .incoming_lanes_to(joint)
                        .iter()
                        .filter(|(_, kind)| kind.vehicles())
                        .zip(
                            self.roads[dst]
                                .outgoing_lanes_from(joint)
                                .iter()
                                .filter(|(_, kind)| kind.vehicles()),
                        )
                        .map(|(&(a, _), &(b, _))| (a, b))
                        .collect::<BTreeSet<_>>()
                };
                let expected: BTreeSet<_> = through(*before, *after)
                    .into_iter()
                    .chain(through(*after, *before))
                    .collect();
                let driving: BTreeSet<_> = turns
                    .iter()
                    .filter(|(_, kind)| *kind == TurnKind::Driving)
                    .map(|(turn, _)| (turn.src, turn.dst))
                    .collect();
                let on_path = |lane: crate::map::LaneID| attached.contains(&lanes[lane].parent);
                let path_joins = |path: RoadID| {
                    turns
                        .iter()
                        .filter(|(turn, kind)| {
                            *kind == TurnKind::WalkingCorner && lanes[turn.src].parent == path
                        })
                        .count()
                };
                let continuous = turns
                    .iter()
                    .filter(|(turn, kind)| {
                        *kind == TurnKind::WalkingCorner && !on_path(turn.src)
                    })
                    .count();
                let crosswalks = turns
                    .iter()
                    .filter(|(_, kind)| *kind == TurnKind::Crosswalk)
                    .count();
                // The carriageway keeps the sidewalks it had: one through movement for each.
                let sidewalks = [crate::map::RoadSide::Left, crate::map::RoadSide::Right]
                    .into_iter()
                    .filter(|&side| self.roads[*before].sidewalk_on(side).is_some())
                    .count();
                // A single footpath only joins the sidewalks on its side. Footpaths on both sides
                // are linked by the crosswalks, never directly.
                if expected != driving
                    || attached.iter().any(|&path| path_joins(path) != 2)
                    || continuous != sidewalks
                    || crosswalks != if attached.len() == 2 { 2 } else { 0 }
                {
                    return Err(ConnectionError::InvalidEndpoint);
                }
                continue;
            };

            let original = &self.map.intersections[live];
            let mut mapped_arms = Vec::new();
            if endpoints.contains(&joint)
                && self.map.intersections[live]
                    .roads
                    .iter()
                    .all(|&id| self.map.roads[id].is_walking_path())
            {
                continue;
            }
            let mut mapped_lanes = BTreeMap::new();
            for &old in &original.roads {
                let old_road = &self.map.roads[old];
                let child = self.splits.get(&old).map(|_| usize::from(old_road.dst == live));
                let new = child.map_or_else(|| self.road_keys[&old], |child| self.splits[&old][child]);
                if !staged.roads.contains(&new) {
                    log::debug!("Walking split changed an arm at {live:?}: {old:?}");
                    return Err(ConnectionError::Stale);
                }
                if old_road
                    .incoming_lanes_to(live)
                    .iter()
                    .any(|(_, k)| k.needs_light())
                {
                    mapped_arms.push(new);
                }
                for (ordinal, ((old_id, kind), (new_id, new_kind))) in
                    old_road.lanes_iter().zip(self.roads[new].lanes_iter()).enumerate()
                {
                    if kind != new_kind {
                        log::debug!("Walking split changed a lane on {old:?}: {kind:?} to {new_kind:?}");
                        return Err(ConnectionError::Stale);
                    }
                    if kind.vehicles() || kind == LaneKind::Walking || kind.is_rail() {
                        let original = &self.map.lanes[old_id];
                        let replacement = &mut lanes[new_id];
                        let displacement = original.get_inter_node_pos(live)
                            .distance(replacement.get_inter_node_pos(joint));
                        let rotation = original.orientation_from(live)
                            .distance(replacement.orientation_from(joint));
                        if displacement > 0.35 || rotation > 0.05 {
                            log::debug!("Walking split cannot retain approach {old_id:?} at {live:?}");
                            return Err(ConnectionError::Stale);
                        }
                        if displacement > 0.0001 || rotation > 0.0001 {
                            self.work.charge(
                                original.points.len().saturating_add(replacement.points.len().saturating_mul(2)),
                            )?;
                            if child.is_some() {
                                retain_lane_approach(original, live, replacement, joint)?;
                            } else {
                                replacement.points = original.points.clone();
                            }
                            approaches.insert((old, child, ordinal), new_id);
                        }
                    }
                    mapped_lanes.insert(old_id, new_id);
                }
            }
            let signals = staged.roads.iter().copied().filter(|&arm| {
                self.roads[arm]
                    .incoming_lanes_to(joint)
                    .iter()
                    .any(|(_, k)| k.needs_light())
            });
            let expected: Option<BTreeSet<_>> = original
                .raw_turns()
                .map(|turn| {
                    Some((
                        crate::map::TurnID::new(
                            joint,
                            *mapped_lanes.get(&turn.id.src)?,
                            *mapped_lanes.get(&turn.id.dst)?,
                            turn.id.bidirectional,
                        ),
                        turn.kind,
                    ))
                })
                .collect();
            if !signals.eq(mapped_arms) {
                log::debug!("Walking split changed the signal order at {live:?}");
                return Err(ConnectionError::Stale);
            }
            let turns: BTreeSet<_> = staged
                .turn_policy
                .generate_turns(staged, &lanes, &self.roads)
                .into_iter()
                .collect();
            // Footpaths attached to the junction itself add movements of their own.
            let attached: Vec<_> = paths
                .iter()
                .copied()
                .filter(|path| staged.roads.contains(path))
                .collect();
            let on_path = |lane: crate::map::LaneID| attached.contains(&lanes[lane].parent);
            let unchanged = match &expected {
                None => false,
                Some(expected) if attached.is_empty() => *expected == turns,
                Some(expected) => {
                    expected.is_subset(&turns)
                        // A second footpath opposite the first makes the junction a crossing,
                        // which adds a crosswalk over each carriageway: between the two
                        // sidewalks of one arm.
                        && turns.difference(expected).all(|(turn, kind)| {
                            on_path(turn.src)
                                || on_path(turn.dst)
                                || (*kind == crate::map::TurnKind::Crosswalk
                                    && lanes[turn.src].parent == lanes[turn.dst].parent)
                        })
                        && attached.iter().all(|&path| {
                            turns
                                .iter()
                                .any(|(turn, _)| lanes[turn.src].parent == path)
                        })
                }
            };
            if !unchanged {
                log::debug!("Walking split changed the movement set at {live:?}");
                return Err(ConnectionError::Stale);
            }
        }
        let approaches = approaches.into_iter().map(|((road, child, ordinal), id)| {
            PreparedApproach { road, child, ordinal, points: lanes[id].points.clone() }
        }).collect();
        Ok((sides, approaches))
    }

    fn record_encroachment(
        &mut self,
        footprint: &geom::ShapeEnum,
        previous: Option<&geom::ShapeEnum>,
        surface_height: impl Fn(Vec2) -> f32,
    ) -> Result<(), ConnectionError> {
        let preview = self.preview.as_mut().expect("preview is being collected");
        let bounds = footprint.bbox().expand(crate::map::MAX_LOT_SIZE);
        self.map
            .spatial_map
            .reserve_construction_query(bounds, self.work.remaining)?;
        for object in self
            .map
            .spatial_map
            .construction_candidates(bounds, ProjectFilter::BUILDING)
        {
            let ProjectKind::Building(id) = object else {
                continue;
            };
            let building = &self.map.buildings[id];
            if (surface_height(building.door_pos.xy()) - building.door_pos.z).abs() > 2.5 {
                continue;
            }
            // Occupied sites keep their road association through a split or merge.
            // These markers describe overlap with the footprint, independently of access.
            let parcel = self
                .map
                .lot_origin(id)
                .map_or(building.obb, |lot| lot.shape);
            let newly_touched = |shape: &geom::ShapeEnum| {
                footprint.intersects(shape) && previous.is_none_or(|old| !old.intersects(shape))
            };
            self.work.charge(16)?;
            if !preview.building_frontages.contains(&id)
                && newly_touched(&geom::ShapeEnum::OBB(parcel))
            {
                preview.building_frontages.insert(id);
            }
            if let Some(zone) = &building.zone {
                if !preview.building_zones.contains(&id) {
                    self.work.charge(zone.poly.len().saturating_mul(4))?;
                    if newly_touched(&geom::ShapeEnum::Polygon(zone.poly.clone())) {
                        preview.building_zones.insert(id);
                    }
                }
            }
        }
        Ok(())
    }

    fn finish_preview(
        &mut self,
        invalidations: &[IntersectionID],
        strips: &[(&PolyLine3, f32)],
    ) -> (RoadTopologyPreview, Vec<Vec<Vec3>>) {
        if self.preview.is_none() {
            return (RoadTopologyPreview::default(), Vec::new());
        }
        let preview = self.preview.as_ref().expect("preview is being collected");
        if preview.limited {
            return (self.preview.take().unwrap(), Vec::new());
        }
        // Overlay generation borrows the unused allowance. Restore the admission
        // counters before handing the staged edit back for any remaining checks.
        let remaining = *self.work.remaining;
        let samples = *self.work.samples;
        let tiles = *self.work.tiles;
        let result = (|| {
            for &id in invalidations {
                self.invalidate(id)?;
            }
            let captured_work = self.preview.as_ref().expect("collected preview").work_used;
            self.work.charge(captured_work)?;
            self.collect_preview(strips)
        })();
        let mut preview = self.preview.take().expect("collected preview");
        preview.work_used = remaining - *self.work.remaining;
        *self.work.remaining = remaining;
        *self.work.samples = samples;
        *self.work.tiles = tiles;
        match result {
            Ok(outlines) => (preview, outlines),
            Err(_) => {
                preview.limited = true;
                (preview, Vec::new())
            }
        }
    }

    fn collect_preview(
        &mut self,
        strips: &[(&PolyLine3, f32)],
    ) -> Result<Vec<Vec<Vec3>>, ConnectionError> {
        use geom::{BoldLine, PolyLine, Segment, ShapeEnum};

        for &(profile, width) in strips {
            for span in construction_spans(profile) {
                let (a, b) = (span.src.xy(), span.dst.xy());
                let footprint =
                    ShapeEnum::BoldLine(BoldLine::new(PolyLine::new(vec![a, b]), width * 0.5));
                self.record_encroachment(&footprint, None, |point| {
                    let fraction = Segment::new(a, b).project_t(point);
                    span.src.z + (span.dst.z - span.src.z) * fraction
                })?;
            }
        }
        let joints: Vec<_> = self
            .rebuilt_junctions
            .iter()
            .copied()
            .filter(|&id| !self.junctions[id].roads.is_empty())
            .collect();
        let mut arms = BTreeSet::new();
        for &id in &joints {
            self.ensure_arms(id)?;
            arms.extend(self.junctions[id].roads.iter().copied());
        }
        let mut lanes = Lanes::default();
        for id in arms {
            let pattern = self.pattern(id);
            let road = &mut self.roads[id];
            self.work.charge(
                road.interfaced_points()
                    .len()
                    .saturating_mul(pattern.lanes().count()),
            )?;
            road.clear_staged_lanes();
            road.make_lanes(&pattern, &mut lanes);
            for (lane, _) in road.lanes_iter() {
                lanes[lane].gen_pos(road);
            }
        }
        let mut outlines = Vec::new();
        for id in joints {
            let joint = &self.junctions[id];
            let existing = self.live_junctions.get(&id).copied();
            let before = existing.map(|id| &self.map.intersections[id]);
            let previous = before.map(|joint| geom::ShapeEnum::Circle(joint.bcircle()));
            let footprint = geom::ShapeEnum::Circle(joint.bcircle());
            let z = joint.pos.z + ROAD_Z_OFFSET;
            self.record_encroachment(&footprint, previous.as_ref(), |_| z)?;
            let preview = self.preview.as_mut().expect("preview is being collected");
            let joint = &mut self.junctions[id];
            let lane_count: usize = joint.roads.iter().map(|&id| self.roads[id].n_lanes()).sum();
            let span = junction_support_bounds(joint, &self.roads)
                .map_or(0.0, |bounds| bounds.size().mag());
            let turn_work = 32_usize.saturating_add((span.sqrt() * 20.0) as usize);
            self.work.charge(
                lane_count
                    .saturating_mul(lane_count)
                    .saturating_mul(turn_work),
            )?;
            joint.update_turns(&lanes, &self.roads);
            preview.junctions.push(JunctionPreview {
                existing,
                position: joint.pos,
                previous_roundabout_radius: before
                    .and_then(Intersection::roundabout_geometry)
                    .map(|ring| ring.radius),
                roundabout_radius: joint.roundabout_geometry().map(|ring| ring.radius),
            });
            let old_crosswalks: Vec<_> = before
                .into_iter()
                .flat_map(Intersection::turns)
                .filter(|turn| turn.kind.is_crosswalk())
                .collect();
            for turn in joint.turns().filter(|turn| turn.kind.is_crosswalk()) {
                let legacy_points = self.legacy_mouths.get(&id).map(|mouths| {
                    [turn.id.src, turn.id.dst].map(|lane| {
                        let lane = &lanes[lane];
                        mouths.get(&lane.parent).map_or_else(
                            || lane.get_inter_node_pos(id),
                            |&(point, normal)| {
                                let offset = crate::map::lane_centre_offset(
                                    lane.kind,
                                    lane.dist_from_bottom,
                                    self.roads[lane.parent].width,
                                );
                                point + normal * offset
                            },
                        )
                    })
                });
                let points = legacy_points
                    .as_ref()
                    .map_or_else(|| turn.points.as_slice(), |points| points.as_slice());
                self.work
                    .charge(points.len().saturating_mul(old_crosswalks.len() + 1))?;
                if !old_crosswalks.iter().any(|old| {
                    let before = old.points.as_slice();
                    points == before
                        || (points.len() == before.len() && points.iter().eq(before.iter().rev()))
                }) {
                    preview.crosswalks.push(PolyLine3::new(points.to_vec()));
                }
            }
            let outline = junction_outline(joint, &self.roads, self.work)?;
            if outline.len() >= 3 {
                outlines.push(
                    outline
                        .iter()
                        .map(|p| p.z(joint.pos.z + ROAD_Z_OFFSET))
                        .collect(),
                );
            }
        }
        let preview = self.preview.as_mut().expect("collected preview");
        for (&local, &live) in &self.live_roads {
            let old = &self.map.roads[live];
            if self
                .roads
                .get(local)
                .is_none_or(|road| interfaces(road) != interfaces(old))
            {
                preview.changed_roads.insert(live);
            }
        }
        Ok(outlines)
    }

    fn reserve_lot_clearance(
        &mut self,
        id: RoadID,
        new_lots: usize,
    ) -> Result<(), ConnectionError> {
        let road = &self.roads[id];
        let points = road.points();
        // The raw road tests each candidate's four edges against its segments.
        // The endpoint queries perform a constant-cost circle/lot test.
        let per_lot = 4_usize.saturating_add(points.len().saturating_sub(1).saturating_mul(5));
        let changed_objects = self.changed_junctions.len() + self.patterns.len();
        let bounds = points.bbox().flatten().expand(road.width * 0.5);
        let mut reserve = |bounds, per_lot| {
            self.map.spatial_map.reserve_lot_query(
                bounds,
                per_lot,
                changed_objects,
                new_lots,
                self.work.remaining,
            )
        };
        reserve(bounds, per_lot)?;
        for junction in [road.src, road.dst] {
            reserve(self.junctions[junction].bcircle().bbox(), 4)?;
        }
        Ok(())
    }

    fn reserve_reassigned_lots(
        &mut self,
        originals: impl IntoIterator<Item = RoadID>,
        profile_points: Option<usize>,
        frontage: &[FrontageGeneration],
    ) -> Result<(), ConnectionError> {
        let mut lots = Vec::new();
        for road in originals {
            self.work.charge(self.map.road_lot_count(road))?;
            let ids = self.map.road_lots(road);
            if let Some(points) = profile_points {
                let tile_work = frontage_attempt_work(self.map.roads[road].width, true);
                for id in self.map.road_lots(road) {
                    let samples = frontage_samples(&self.map.lots[id].shape);
                    self.work.charge(reassigned_lot_work(points, samples, tile_work))?;
                }
            }
            lots.extend(ids);
        }
        let changed_objects = self.changed_junctions.len() + self.patterns.len();
        self.map.spatial_map.reserve_lot_removals(
            lots,
            frontage.iter().map(|generation| generation.bounds),
            frontage.iter().map(|generation| generation.count).sum(),
            changed_objects,
            self.work.remaining,
        )?;
        Ok(())
    }

    fn remove_road(&mut self, id: RoadID) -> Road {
        let road = self.roads.remove(id).expect("staged road exists");
        self.junctions[road.src].remove_road(id);
        self.junctions[road.dst].remove_road(id);
        self.changed_roads.remove(&id);
        road
    }

    fn update_interfaces(&mut self, id: IntersectionID) -> Result<(), ConnectionError> {
        self.ensure_arms(id)?;
        let junction = &mut self.junctions[id];
        let count = junction.roads.len();
        // Near-parallel arms walk their centerlines in the interface builder.
        self.work.charge(count)?;
        if count > 2 {
            for (&a, &b) in junction
                .roads
                .iter()
                .zip(junction.roads.iter().cycle().skip(1))
            {
                let (a, b) = (&self.roads[a], &self.roads[b]);
                if a.dir_from(id).angle(b.dir_from(id)).abs() < 0.17453292 {
                    self.work.profile(a.length())?;
                    self.work.profile(b.length())?;
                }
            }
        }
        junction.update_interface_radius(&mut self.roads);
        self.changed_junctions.insert(id);
        Ok(())
    }

    fn rebuild_clip(&mut self, id: RoadID) -> Result<(), ConnectionError> {
        let road = &mut self.roads[id];
        if !road.elevated_span() {
            self.work.profile(road.length())?;
        }
        self.work.charge(road.points().len())?;
        road.update_interfaced_points(self.map.environment());
        self.changed_roads.insert(id);
        Ok(())
    }

    fn capture_legacy_mouths(&mut self, id: IntersectionID) {
        let Some(preview) = &mut self.preview else {
            return;
        };
        let roads = &self.junctions[id].roads;
        let cost = roads.len();
        if cost > self.work.remaining.saturating_sub(preview.work_used) {
            preview.limited = true;
            return;
        }
        preview.work_used += cost;
        // A later legacy invalidation can reclip a road without regenerating
        // turns at its far end. Use the mouths from the last turn rebuild.
        let mouths = roads
            .iter()
            .filter_map(|&id_on_road| {
                let road = &self.roads[id_on_road];
                let points = road.interfaced_points();
                let (point, direction) = if road.src == id {
                    (points.first(), points.first_dir()?)
                } else {
                    (points.last(), points.last_dir()?)
                };
                Some((road.id, (point, -direction.perp_up())))
            })
            .collect();
        self.legacy_mouths.insert(id, mouths);
    }

    fn invalidate(&mut self, id: IntersectionID) -> Result<(), ConnectionError> {
        self.ensure_arms(id)?;
        let direct = self.junctions[id].roads.clone();
        if direct.is_empty() {
            self.changed_junctions.remove(&id);
            return Ok(());
        }
        self.rebuilt_junctions.insert(id);
        if !self.map.import_lane_reserve {
            self.update_interfaces(id)?;
            let ring = self.junctions[id].is_roundabout()
                || self
                    .live_junctions
                    .get(&id)
                    .is_some_and(|&live| self.map.intersections[live].is_roundabout());
            let mut nearby = BTreeSet::new();
            for road in direct {
                let other = self.roads[road].other_end(id).unwrap();
                self.update_interfaces(other)?;
                if ring || self.junctions[other].is_roundabout() {
                    self.rebuilt_junctions.insert(other);
                    nearby.insert(other);
                }
                self.rebuild_clip(road)?;
            }
            for joint in nearby {
                self.capture_legacy_mouths(joint);
            }
            self.capture_legacy_mouths(id);
            return Ok(());
        }

        let mut junctions = BTreeSet::from([id]);
        junctions.extend(
            direct
                .iter()
                .filter_map(|road| self.roads[*road].other_end(id)),
        );
        let mut previous = BTreeMap::new();
        for &junction in &junctions {
            self.ensure_arms(junction)?;
            for &road in &self.junctions[junction].roads {
                self.work.charge(1)?;
                let road = &self.roads[road];
                previous.entry(road.id).or_insert(interfaces(road));
            }
        }
        for junction in junctions {
            self.update_interfaces(junction)?;
        }
        for (id, old) in previous {
            let road = &mut self.roads[id];
            reserve_import_lane(road);
            let changed = old != interfaces(road);
            if changed {
                self.rebuilt_junctions.extend([road.src, road.dst]);
            }
            if changed || direct.contains(&id) {
                self.changed_junctions.extend([road.src, road.dst]);
                self.rebuild_clip(id)?;
            }
        }
        Ok(())
    }

    fn pattern(&self, id: RoadID) -> LanePattern {
        self.patterns
            .get(&id)
            .cloned()
            .unwrap_or_else(|| self.map.roads[self.live_roads[&id]].pattern(&self.map.lanes))
    }

    fn shallow_merge_roads(&self, joint: IntersectionID) -> Option<[RoadID; 2]> {
        let [first, second] = *self.junctions.get(joint)?.roads else {
            return None;
        };
        let a = &self.roads[first];
        let b = &self.roads[second];
        let no_frontage = |id| {
            self.live_roads
                .get(&id)
                .is_some_and(|id| self.map.no_frontage.contains(id))
        };
        (no_frontage(first) == no_frontage(second)
            && a.other_end(joint)? != b.other_end(joint)?
            && a.dir_from(joint).dot(b.dir_from(joint)) < -0.9)
            .then_some([first, second])
    }

    fn stage_shallow_merge(
        &mut self,
        joint: IntersectionID,
        link: RoadID,
        frontage: &[FrontageGeneration],
        new_lots: usize,
        merge_mode: LinkMergeMode,
    ) -> Result<Option<(PreparedLinkMerge, (BTreeSet<RoadID>, Vec<Vec<Vec3>>))>, ConnectionError> {
        let Some([first, second]) = self.shallow_merge_roads(joint) else {
            return Ok(None);
        };
        let a = &self.roads[first];
        let b = &self.roads[second];
        let (src, dst) = (a.other_end(joint).unwrap(), b.other_end(joint).unwrap());
        for live in [joint, src, dst]
            .into_iter()
            .filter_map(|id| self.live_junctions.get(&id))
        {
            match self.map.check_junction_topology_edit(*live) {
                Ok(()) => {}
                Err(ConnectionError::WorkLimit) => return Err(ConnectionError::WorkLimit),
                Err(_) => return Ok(None),
            }
        }
        let mut pattern = self.pattern(first);
        let mut other = self.pattern(second);
        if a.src == joint {
            std::mem::swap(&mut pattern.lanes_forward, &mut pattern.lanes_backward);
        }
        if b.src != joint {
            std::mem::swap(&mut other.lanes_forward, &mut other.lanes_backward);
        }
        if pattern != other {
            return Ok(None);
        }

        // Reserve the merge's live profiling, lot scans and reassignment before
        // testing geometry. Keep a snapshot of only this bounded local topology.
        // A merge the work cannot cover is reported, and costs nothing: the caller leaves
        // the roads joined at the junction.
        let saved = self.work.saved();
        let length = a.length() + b.length();
        let samples = (length.ceil() as usize + 2).saturating_mul(3);
        if spend_water_work(self.work.samples, samples).is_err() {
            self.work.restore(saved);
            return Err(ConnectionError::WorkLimit);
        }
        if self
            .work
            .charge(
                samples
                    .saturating_mul((pattern.lanes().count() + 1) * 8)
                    .saturating_add(if self.map.land_ownership().is_tiled() {
                        0
                    } else {
                        self.map.lots.len().saturating_add(new_lots).saturating_mul(2)
                    }),
            )
            .is_err()
        {
            self.work.restore(saved);
            return Err(ConnectionError::WorkLimit);
        }
        let elevated = a.elevated_span()
            || b.elevated_span()
            || Road::is_elevated_span(
                self.junctions[src].pos,
                self.junctions[dst].pos,
                self.map.environment(),
            );
        let profile_points = if elevated {
            a.points().len() + b.points().len()
        } else {
            samples.max(a.points().len() + b.points().len())
        };
        let mut lot_sources = BTreeSet::new();
        for id in [first, second] {
            lot_sources.extend(self.live_roads.get(&id).copied());
            if let Some(sources) = self.lot_sources.get(&id) {
                lot_sources.extend(sources.iter().copied());
            }
        }
        // Frontage generated earlier in the live edit can also be reassigned.
        // Round up once more for the generated corners' f32 rounding.
        let generated_samples = (crate::map::MAX_LOT_SIZE / (CELL_SIZE * 0.25)).ceil() as usize + 1;
        let per_lot = reassigned_lot_work(
            profile_points,
            generated_samples,
            frontage_attempt_work(a.width, true),
        );
        if self.work.charge(new_lots.saturating_mul(per_lot)).is_err() {
            self.work.restore(saved);
            return Err(ConnectionError::WorkLimit);
        }
        let snapshot_cost = self
            .roads
            .values()
            .map(|road| road.points().len() + road.interfaced_points().len() + road.n_lanes())
            .sum::<usize>()
            + self
                .junctions
                .values()
                .map(|junction| {
                    junction.roads.len()
                        + junction
                            .turns()
                            .map(|turn| turn.points.len())
                            .sum::<usize>()
                })
                .sum::<usize>();
        if self.work.charge(snapshot_cost).is_err() {
            self.work.restore(saved);
            return Err(ConnectionError::WorkLimit);
        }
        let mut trial = LocalTopology {
            map: self.map,
            work: self.work,
            roads: self.roads.clone(),
            junctions: self.junctions.clone(),
            junction_keys: self.junction_keys.clone(),
            live_junctions: self.live_junctions.clone(),
            road_keys: self.road_keys.clone(),
            live_roads: self.live_roads.clone(),
            lot_sources: self.lot_sources.clone(),
            patterns: self.patterns.clone(),
            splits: self.splits.clone(),
            shallow_merges: self.shallow_merges.clone(),
            loaded_junctions: self.loaded_junctions.clone(),
            changed_roads: self.changed_roads.clone(),
            changed_junctions: self.changed_junctions.clone(),
            rebuilt_junctions: self.rebuilt_junctions.clone(),
            legacy_mouths: self.legacy_mouths.clone(),
            removed_junctions: self.removed_junctions.clone(),
            frontage_work: 0,
            wet_splits: self.wet_splits.clone(),
            spatial: SpatialMap::default(),
            preview: self.preview.clone(),
            lot_parents: self.lot_parents.clone(),
        };
        let frontage_blocked = self
            .live_roads
            .get(&first)
            .is_some_and(|id| self.map.no_frontage.contains(id));
        let points = a.merged_profile(b, joint);
        let trial_result = (|| {
            if trial.map.checks_rail_sweeps(&pattern) {
                trial.map.authorize_rail_deck(&points, &pattern, trial.work.remaining)?;
            }
            trial.ensure_arms(src)?;
            trial.ensure_arms(dst)?;
            trial.remove_road(first);
            trial.remove_road(second);
            trial.validate_removed_junction(joint)?;
            trial.changed_junctions.remove(&joint);
            trial.rebuilt_junctions.remove(&joint);
            trial.legacy_mouths.remove(&joint);
            let id = trial.add_road(src, dst, points, &pattern, elevated, new_lots)?;
            trial.invalidate(src)?;
            trial.invalidate(dst)?;
            trial.reserve_reassigned_lots(
                lot_sources.iter().copied(),
                Some(profile_points),
                frontage,
            )?;
            if let Some(preview) = &mut trial.preview {
                let merged = &trial.roads[id];
                for lot in lot_sources
                    .iter()
                    .flat_map(|&source| trial.map.road_lots(source))
                {
                    if preview.removed_lots.contains(&lot) {
                        continue;
                    }
                    let parent = trial
                        .lot_parents
                        .get(&lot)
                        .copied()
                        .or_else(|| trial.road_keys.get(&trial.map.lots[lot].parent).copied());
                    if parent.is_some_and(|parent| [first, second].contains(&parent)) {
                        if frontage_blocked
                            || !Lot::has_dry_frontage(
                                trial.map.environment(),
                                merged,
                                &trial.map.lots[lot].shape,
                            )
                        {
                            preview.removed_lots.insert(lot);
                        } else {
                            trial.lot_parents.insert(lot, id);
                        }
                    }
                }
            }
            trial.lot_sources.insert(id, lot_sources);
            if merge_mode == LinkMergeMode::Raw {
                if let Some(mini) = trial.mini_reclip() {
                    return Err(ConnectionError::MiniProtected(mini));
                }
            }
            let outlines = trial.validate_land()?;
            trial.check_ring_minimum()?;
            let validation = if trial.map.environment().strict_water_siting() {
                trial.validate()?
            } else {
                (BTreeSet::new(), outlines)
            };
            trial.shallow_merges.push(ShallowMerge { junction: joint, inputs: [first, second], result: id });
            let projection = trial.project_records(TopologyIntent::Link, &[link], &[])?;
            let prepared = PreparedLinkMerge {
                inputs: [first, second].map(|road| projection.road_keys[&road]),
                road: id,
                pattern,
                projection,
                frontage_work: trial.frontage_work,
                #[cfg(test)]
                lot_allowance: new_lots,
            };
            Ok::<_, ConnectionError>((prepared, validation))
        })();
        let result = match trial_result {
            Ok(result) => result,
            Err(ConnectionError::WorkLimit) => return Err(ConnectionError::WorkLimit),
            Err(_) => return Ok(None),
        };
        self.roads = trial.roads;
        self.junctions = trial.junctions;
        self.junction_keys = trial.junction_keys;
        self.live_junctions = trial.live_junctions;
        self.road_keys = trial.road_keys;
        self.live_roads = trial.live_roads;
        self.lot_sources = trial.lot_sources;
        self.shallow_merges = trial.shallow_merges;
        self.patterns = trial.patterns;
        self.loaded_junctions = trial.loaded_junctions;
        self.changed_roads = trial.changed_roads;
        self.changed_junctions = trial.changed_junctions;
        self.rebuilt_junctions = trial.rebuilt_junctions;
        self.legacy_mouths = trial.legacy_mouths;
        self.removed_junctions = trial.removed_junctions;
        self.frontage_work = trial.frontage_work;
        self.wet_splits = trial.wet_splits;
        self.preview = trial.preview;
        self.lot_parents = trial.lot_parents;
        Ok(Some(result))
    }

    fn validate_removed_junction(&mut self, id: IntersectionID) -> Result<(), ConnectionError> {
        use crate::map::PreparedEffects;
        if let Some(&live) = self.live_junctions.get(&id) {
            if self.map.has_mini(live) {
                return Err(ConnectionError::MiniProtected(live));
            }
            if self.map.land_ownership().is_tiled() {
                self.map.authorize_land_effects(PreparedEffects::Junction(live))?;
            }
            self.removed_junctions.insert(live);
        }
        Ok(())
    }

    /// Whether the junction `id` or a road's far end is a ring that works on the live map.

    fn check_ring_minimum(&self) -> Result<(), ConnectionError> {
        for &id in &self.changed_junctions {
            let staged = &self.junctions[id];
            let works = self
                .live_junctions
                .get(&id)
                .and_then(|&live| self.map.intersections.get(live))
                .is_some_and(|live| live.roundabout_geometry().is_some());
            if staged.turn_policy.roundabout.is_some() && works {
                Self::ring_fits(staged)?;
            }
        }
        Ok(())
    }

    fn ring_fits(staged: &Intersection) -> Result<(), ConnectionError> {
        let minimum = crate::map::RoundaboutPolicy::min_radius(staged.roads.len());
        if staged
            .roundabout_geometry()
            .is_none_or(|ring| minimum.is_none_or(|minimum| ring.radius < minimum))
        {
            return Err(ConnectionError::RoundaboutTooSmall(
                minimum.map_or(0, |minimum| minimum.ceil() as u16),
            ));
        }
        Ok(())
    }

    fn stage_roundabout_layouts(&mut self) -> Result<(), ConnectionError> {
        let junctions = self
            .changed_junctions
            .iter()
            .copied()
            .filter(|&id| self.junctions[id].turn_policy.roundabout.is_some())
            .collect::<Vec<_>>();
        let mut arms = BTreeSet::new();
        for &id in &junctions {
            self.ensure_arms(id)?;
            arms.extend(self.junctions[id].roads.iter().copied());
        }
        let mut lanes = Lanes::default();
        for id in arms {
            let pattern = self.pattern(id);
            let road = &mut self.roads[id];
            self.work.charge(
                road.interfaced_points()
                    .len()
                    .saturating_mul(pattern.lanes().count()),
            )?;
            road.clear_staged_lanes();
            road.make_lanes(&pattern, &mut lanes);
            for (id, _) in road.lanes_iter() {
                lanes[id].gen_pos(road);
            }
        }
        for id in junctions {
            let junction = &mut self.junctions[id];
            let lane_count: usize = junction
                .roads
                .iter()
                .map(|&id| self.roads[id].n_lanes())
                .sum();
            self.work
                .charge(lane_count.saturating_mul(lane_count).saturating_mul(32))?;
            junction.update_turns(&lanes, &self.roads);
            check_roundabout_rail(self.map, junction, self.work, |road| {
                self.road_keys
                    .get(&road)
                    .is_none_or(|id| self.roads.contains_key(*id))
            })?;
        }
        Ok(())
    }

    fn project_records(
        &mut self,
        intent: TopologyIntent,
        links: &[RoadID],
        approaches: &[PreparedApproach],
    ) -> Result<std::sync::Arc<StaticTopologyProjection>, ConnectionError> {
        let mut road_keys: BTreeMap<_, _> = self.live_roads.iter()
            .map(|(&local, &live)| (local, RoadAllocation::Existing(live))).collect();
        for (&road, children) in &self.splits {
            for (index, &local) in children.iter().enumerate() {
                road_keys.insert(local, RoadAllocation::Split(road, index));
            }
        }
        for (index, &road) in links.iter().enumerate() {
            road_keys.insert(road, RoadAllocation::Link(index));
        }

        for (index, merge) in self.shallow_merges.iter().enumerate() {
            road_keys.insert(merge.result, RoadAllocation::Merge(index));
        }

        let mut affected = self.changed_junctions.clone();
        affected.extend(self.rebuilt_junctions.iter().copied());
        let mut rebuild = self.rebuilt_junctions.clone();
        let mut reclipped = self.changed_roads.clone();
        let mut patches = BTreeMap::new();
        for patch in approaches {
            let road = patch.child.map_or_else(|| self.road_keys[&patch.road], |child| {
                self.splits[&patch.road][child]
            });
            patches.insert((road, patch.ordinal), &patch.points);
            reclipped.insert(road);
            rebuild.extend([self.roads[road].src, self.roads[road].dst]);
            affected.extend([self.roads[road].src, self.roads[road].dst]);
        }
        let mut needed = reclipped.clone();
        let retained_junctions: BTreeSet<_> = affected.iter().copied().filter(|id| {
            self.junctions[*id].mini_roundabout.is_some()
                || (!self.shallow_merges.is_empty() && !rebuild.contains(id))
        }).collect();
        for &id in rebuild.union(&retained_junctions) {
            if self.junctions[id].roads.is_empty() {
                continue;
            }
            self.ensure_arms(id)?;
            needed.extend(self.junctions[id].roads.iter().copied());
        }
        let mut staged_lanes = Lanes::default();
        let mut before_lanes = BTreeMap::new();
        let mut retained_lanes = BTreeMap::new();
        let mut roads = BTreeMap::new();
        let mut junctions = BTreeMap::new();
        let mut support = BTreeMap::new();
        let mut sites = BTreeSet::new();
        let mut deck_support = BTreeMap::new();
        for &local in &needed {
            let pattern = self.pattern(local);
            let road = &mut self.roads[local];
            self.work.charge(1 + road.points().len() + road.interfaced_points().len()
                .saturating_mul(pattern.lanes().count() + 1))?;
            let before = self.live_roads.get(&local).map(|id| &self.map.roads[*id]);
            for (id, _) in before.into_iter().flat_map(Road::lanes_iter) {
                let lane = &self.map.lanes[id];
                self.work.charge(1 + lane.points.len())?;
                before_lanes.insert(id, lane.clone());
            }
            let retained = before.map_or_else(
                || vec![None; pattern.lanes().count()],
                |road| crate::map::road_edit::retained_lane_keys(self.map, road, &pattern),
            );
            road.clear_staged_lanes();
            road.make_lanes(&pattern, &mut staged_lanes);
            for (ordinal, ((key, _), old)) in road.lanes_iter().zip(retained).enumerate() {
                let old = old.map(|id| &self.map.lanes[id]);
                let lane = &mut staged_lanes[key];
                if let Some(old) = old {
                    lane.control = old.control;
                    retained_lanes.insert(old.id, key);
                }
                if let Some(points) = patches.get(&(local, ordinal)) {
                    lane.points = (*points).clone();
                } else if let Some(old) = old.filter(|_| !reclipped.contains(&local)) {
                    lane.points = old.points.clone();
                } else {
                    lane.gen_pos(road);
                }
                if let Some(old) = old {
                    for id in [old.src, old.dst] {
                        if self.map.has_mini(id) {
                            let mut after = lane.clone();
                            after.id = old.id;
                            after.src = old.src;
                            after.dst = old.dst;
                            after.parent = old.parent;
                            if !crate::map::mini_roundabout::same_lane_approach(
                                self.map, old, &after, id, self.work.remaining,
                            )? {

                                return Err(ConnectionError::MiniProtected(id));
                            }
                        }
                    }
                }
            }
        }
        for (&local, &live) in &self.live_roads {
            road_keys.entry(local).or_insert(RoadAllocation::Existing(live));
            let old = &self.map.roads[live];
            let after = self.roads.get(local);
            if after.is_none() {
                for (id, _) in old.lanes_iter() {
                    self.work.charge(1 + self.map.lanes[id].points.len())?;
                    before_lanes.insert(id, self.map.lanes[id].clone());
                }
            }
            if after.is_none() || self.changed_roads.contains(&local) {
                self.work.charge(1 + old.connected_buildings.len())?;
                sites.extend(old.connected_buildings.iter().copied().map(ProjectKind::Building));
                for lot in self.map.road_lots(live) {
                    self.work.charge(1)?;
                    sites.insert(ProjectKind::Lot(lot));
                }
            }
        }
        // Keep roads whose interfaces move even when legacy geometry does not regenerate their paths.
        let lane_roads = needed.clone();
        needed.extend(self.roads.keys().filter(|id| self.live_roads.contains_key(id)));
        for local in needed {
            let before = self.live_roads.get(&local).map(|id| &self.map.roads[*id]);
            let road = &self.roads[local];
            self.work.charge(1 + road.points().len() + road.interfaced_points().len()
                + before.map_or(0, |old| old.points().len() + old.interfaced_points().len()
                    + old.connected_buildings.len()))?;
            if self.changed_roads.contains(&local) || before.is_none() {
                deck_support.insert(local, [before.map(road_support_bounds), Some(road_support_bounds(road))]);
            }
            roads.insert(local, [before.cloned(), Some(road.clone())]);
        }
        for (&local, &live) in &self.live_roads {
            if !self.roads.contains_key(local) {
                let road = &self.map.roads[live];
                self.work.charge(1 + road.points().len() + road.interfaced_points().len()
                    + road.connected_buildings.len())?;
                deck_support.insert(local, [Some(road_support_bounds(road)), None]);
                roads.insert(local, [Some(road.clone()), None]);
            }
        }
        for local in affected {
            let old = self.live_junctions.get(&local).map(|id| &self.map.intersections[*id]);
            let joint = &mut self.junctions[local];
            if let Some(old) = old {
                self.work.charge(1 + old.raw_turns().map(|turn| 1 + turn.points.len()).sum::<usize>())?;
                if retained_junctions.contains(&local) {
                    self.work.charge(old.turns().map(|turn| 1 + turn.points.len()).sum::<usize>())?;
                    joint.keep_turn_geometry(old);
                    joint.remap_turns(local, |lane| retained_lanes[&lane]);
                }
            }
            if rebuild.contains(&local) && !retained_junctions.contains(&local) {
                let lane_count = joint.roads.iter().map(|&id| self.roads[id].n_lanes()).sum::<usize>();
                self.work.charge(1 + 64 * lane_count.saturating_mul(lane_count))?;
                joint.update_turns(&staged_lanes, &self.roads);
            }
            support.insert(local, [
                old.and_then(|joint| junction_support_bounds(joint, &self.map.roads)),
                junction_support_bounds(joint, &self.roads),
            ]);
            junctions.insert(local, [old.cloned(), Some(joint.clone())]);
        }
        for &live in &self.removed_junctions {
            let local = self.junction_keys[&live];
            let before = &self.map.intersections[live];
            self.work.charge(1 + before.raw_turns().map(|turn| 1 + turn.points.len()).sum::<usize>())?;
            junctions.insert(local, [Some(before.clone()), None]);
            support.insert(local, [junction_support_bounds(before, &self.map.roads), None]);
        }
        for bounds in support.values().chain(deck_support.values()).flatten().flatten() {
            self.map.spatial_map.reserve_construction_query(*bounds, self.work.remaining)?;
            for site in self.map.spatial_map.construction_candidates(
                *bounds, ProjectFilter::BUILDING | ProjectFilter::LOT,
            ) {
                self.work.charge(1)?;
                sites.insert(site);
            }
        }
        let mut local_renames: BTreeMap<_, _> = self.splits.iter()
            .map(|(&id, children)| (self.road_keys[&id], children.to_vec()))
            .collect();
        for merge in &self.shallow_merges {
            remap_merged_roads(&mut local_renames, merge.inputs, merge.result);
            for local in merge.inputs {
                roads.entry(local).or_insert([None, None]);
                deck_support.entry(local).or_insert([None, None]);
            }
            junctions.entry(merge.junction).or_insert([None, None]);
            support.entry(merge.junction).or_insert([None, None]);
        }
        let mut renames: BTreeMap<_, _> = local_renames.into_iter().filter_map(|(local, replacements)| {
            self.live_roads.get(&local).map(|&live| (live, replacements))
        }).collect();
        if let TopologyIntent::Merge(originals) = intent {
            renames.extend(originals.into_iter().map(|id| (id, links.to_vec())));
        }
        Ok(std::sync::Arc::new(StaticTopologyProjection {
            intent,
            revision: crate::map::StaticEditRevision::new(self.map),
            road_keys,
            junction_keys: self.live_junctions.clone(),
            roads,
            lanes: staged_lanes.into_iter().collect(),
            before_lanes,
            junctions,
            support,
            deck_support,
            renames,
            sites,
            reclipped_roads: reclipped,
            lane_roads,
            rebuilt_junctions: rebuild,
        }))
    }

    fn mini_reclip(&self) -> Option<IntersectionID> {
        if !self.map.has_mini_roundabouts() {
            return None;
        }
        self.changed_roads.iter().filter_map(|key| self.live_roads.get(key))
            .flat_map(|&id| [self.map.roads[id].src, self.map.roads[id].dst])
            .filter(|&id| self.map.has_mini(id))
            .min()
    }

    fn guard_mini_projection(&mut self) -> Result<(), ConnectionError> {
        use crate::map::mini_roundabout::{guard_mini_deck, mini_candidates, same_approach, same_lane_approach, same_road_geometry};
        if !self.map.has_mini_roundabouts() {
            return Ok(());
        }
        let mut removed = BTreeSet::new();
        let mut added = Vec::new();
        for (&local, &original) in &self.live_roads {
            let before = &self.map.roads[original];
            let after = self.roads.get(local);
            self.work.charge(1 + before.points().len() + before.interfaced_points().len()
                + after.map_or(0, |road| road.points().len() + road.interfaced_points().len()))?;
            if after.is_some_and(|after| same_road_geometry(before, after)) {
                continue;
            }
            let mut arm = false;
            for id in [before.src, before.dst] {
                if self.map.has_mini(id) {
                    arm = true;
                    let after = after.ok_or(ConnectionError::MiniProtected(id))?;
                    if !same_approach(before, after, id, self.junction_keys[&id], self.work.remaining)? {



                    return Err(ConnectionError::MiniProtected(id));
                    }
                }
            }
            if let Some(after) = after.filter(|_| arm) {
                let mut projected = before.clone();
                projected.copy_projected_clip(after);
                for (id, kind) in before.lanes_iter() {
                    self.work.charge(projected.interfaced_points().len())?;
                    let before = &self.map.lanes[id];
                    let mut lane = before.clone();
                    lane.gen_pos(&projected);
                    for joint in [before.src, before.dst] {
                        if self.map.has_mini(joint)
                            && !same_lane_approach(self.map, before, &lane, joint, self.work.remaining)?
                        {

                            return Err(ConnectionError::MiniProtected(joint));
                        }
                    }
                    if kind == LaneKind::Parking {
                        self.map.check_mini_curb_spots(&lane, self.work.remaining)?;
                    }
                }
            }
            if after.is_none_or(|after| before.points().as_slice() != after.points().as_slice()
                || before.width != after.width)
            {
                removed.insert(original.into());
                added.extend(after.map(ConstructionCut::Road));
            }
            if let Some(after) = after.filter(|_| !arm) {
                guard_mini_deck(self.map, after, None, self.work.remaining)?;
            }
        }
        for &local in &self.changed_roads {
            if !self.live_roads.contains_key(&local) {
                let road = &self.roads[local];
                guard_mini_deck(self.map, road, None, self.work.remaining)?;
                added.push(ConstructionCut::Road(road));
            }
        }
        for &id in &self.removed_junctions {
            removed.insert(id.into());
        }
        for &local in &self.changed_junctions {
            let after = &self.junctions[local];
            if let Some(&id) = self.live_junctions.get(&local) {
                let before = &self.map.intersections[id];
                if self.map.has_mini(id) {
                    let mapped = after.roads.iter().map(|road| self.live_roads.get(road).copied());
                    if after.ring_policy() != before.ring_policy()
                        || after.turn_policy != before.turn_policy
                        || after.light_policy != before.light_policy
                        || after.radius != before.radius
                        || !mapped.eq(before.roads.iter().copied().map(Some))
                    {
                        return Err(ConnectionError::MiniProtected(id));
                    }
                }
                if after.pos == before.pos && after.radius == before.radius {
                    continue;
                }
                removed.insert(id.into());
            }
            added.push(ConstructionCut::Junction(after));
            let bounds = after.bcircle().bbox();
            for id in mini_candidates(self.map, bounds, self.work.remaining)? {
                let mini = &self.map.intersections[id];
                if (mini.pos.z - after.pos.z).abs() < 3.0 && mini.bcircle().intersects(&after.bcircle()) {
                    return Err(ConnectionError::MiniProtected(id));
                }
            }
        }
        self.map.authorize_projected_construction_cuts(&removed, &added, self.work.remaining)?;
        Ok(())
    }

    fn validate_land(&mut self) -> Result<Vec<Vec<Vec3>>, ConnectionError> {
        use crate::map::PreparedEffects;
        self.guard_mini_projection()?;
        self.stage_roundabout_layouts()?;
        if !self.map.land_ownership().is_tiled() {
            return Ok(Vec::new());
        }
        let before = *self.work.remaining;
        self.map.check_land_frontage_capacity(
            self.patterns.iter().filter_map(|(&id, pattern)| {
                pattern
                    .lanes()
                    .any(|(kind, _, _)| kind == crate::map::LaneKind::Walking)
                    .then(|| self.roads.get(id))
                    .flatten()
            }),
            self.work.remaining,
        )?;
        self.frontage_work = before - *self.work.remaining;
        let mut removed: BTreeSet<_> = self
            .removed_junctions
            .iter()
            .copied()
            .map(ProjectKind::Intersection)
            .collect();
        let mut added = Vec::new();
        for (&local, &live) in &self.live_roads {
            if !self.roads.contains_key(local) {
                self.map.authorize_existing_road_deck(live)?;
                let old = &self.map.roads[live];
                removed.insert(live.into());
                for &building in &old.connected_buildings {
                    self.map
                        .authorize_land_effects(PreparedEffects::Building(building))?;
                }
                self.work.charge(self.map.road_lot_count(live))?;
                for id in self.map.road_lots(live) {
                    self.map.authorize_land_effects(PreparedEffects::Lot(id))?;
                }
            }
        }
        for &id in &self.changed_roads {
            let road = &self.roads[id];
            let old = self.live_roads.get(&id).map(|&id| &self.map.roads[id]);
            for triangle in land_deck_triangles(road) {
                self.work.charge(1)?;
                if let Some(old) = old {
                    self.map.authorize_existing_road_triangle(old, triangle)?;
                } else {
                    self.map.authorize_land_effects(PreparedEffects::Footprint(
                        &triangle.map(Vec3::xy),
                    ))?;
                }
            }
            if let Some(old) = old {
                self.map.authorize_existing_road_deck(old.id)?;
                if old.points().as_slice() != road.points().as_slice() {
                    removed.insert(old.id.into());
                    added.push(ConstructionCut::Road(road));
                }
                if old.width != road.width {
                    self.map.authorize_displaced_lots(road.boldline())?;
                }
            } else {
                added.push(ConstructionCut::Road(road));
                let strip = road.boldline();
                self.map.authorize_displaced_lots(strip)?;
            }
        }
        let mut outlines = Vec::new();
        for &id in &self.changed_junctions {
            let joint = &self.junctions[id];
            if let Some(&live) = self.live_junctions.get(&id) {
                self.map
                    .authorize_land_effects(PreparedEffects::Junction(live))?;
                let old = &self.map.intersections[live];
                let outline = junction_outline(old, &self.map.roads, self.work)?;
                if outline.len() >= 3 {
                    self.map
                        .authorize_land_effects(PreparedEffects::Footprint(outline.as_slice()))?;
                }
                if !self.removed_junctions.contains(&live)
                    && (joint.pos != old.pos || joint.radius != old.radius)
                {
                    removed.insert(live.into());
                    added.push(ConstructionCut::Junction(joint));
                }
            } else {
                self.map
                    .authorize_land_effects(PreparedEffects::Point(joint.pos.xy()))?;
                added.push(ConstructionCut::Junction(joint));
            }
            self.map.authorize_displaced_lots(joint.bcircle())?;
            let outline = junction_outline(joint, &self.roads, self.work)?;
            if outline.len() >= 3 {
                self.map
                    .authorize_land_effects(PreparedEffects::Footprint(outline.as_slice()))?;
                outlines.push(
                    outline
                        .iter()
                        .map(|point| point.z(joint.pos.z + ROAD_Z_OFFSET))
                        .collect(),
                );
            }
        }
        self.map
            .authorize_projected_construction_cuts(&removed, &added, self.work.remaining)?;
        Ok(outlines)
    }


    fn validate(&mut self) -> Result<(BTreeSet<RoadID>, Vec<Vec<Vec3>>), ConnectionError> {
        let env = self.map.environment();
        let mut wet = BTreeSet::new();
        for &id in &self.changed_roads {
            if validate_deck(&self.roads[id], env, self.work)? {
                wet.insert(id);
            }
        }

        let junctions = self.changed_junctions.clone();
        let mut lane_roads = wet.clone();
        for &id in &junctions {
            self.ensure_arms(id)?;
            lane_roads.extend(self.junctions[id].roads.iter().copied());
        }
        let mut lanes = Lanes::default();
        for id in lane_roads {
            let pattern = self.pattern(id);
            let road = &mut self.roads[id];
            self.work.charge(
                road.interfaced_points()
                    .len()
                    .saturating_mul(pattern.lanes().count()),
            )?;
            road.clear_staged_lanes();
            road.make_lanes(&pattern, &mut lanes);
            for (lane, _) in road.lanes_iter() {
                let lane = &mut lanes[lane];
                lane.gen_pos(road);
                if wet.contains(&id) && !grade_fits(&lane.points) {
                    return Err(ConnectionError::Grade);
                }
            }
        }

        let mut outlines = Vec::new();
        for junction in junctions {
            let inter = &mut self.junctions[junction];
            let lane_count: usize = inter.roads.iter().map(|&id| self.roads[id].n_lanes()).sum();
            // A spline's adaptive step is inversely proportional to the
            // square root of its second derivative. Reserve before creating turns.
            let span = junction_support_bounds(inter, &self.roads)
                .map_or(0.0, |bounds| bounds.size().mag());
            let turn_work = 32_usize.saturating_add((span.sqrt() * 20.0) as usize);
            self.work.charge(
                lane_count
                    .saturating_mul(lane_count)
                    .saturating_mul(turn_work),
            )?;
            inter.update_turns(&lanes, &self.roads);
            let outline = junction_outline(inter, &self.roads, self.work)?;
            let elevated = self.wet_splits.contains(&junction)
                || is_elevated_junction(inter, &self.roads, env);
            wet_tiles(env, &outline.0, self.work, |tile, water| {
                validate_junction_height(inter, elevated, tile, water)
            })?;
            for turn in inter.turns() {
                let route = JunctionRoute::new(turn, &lanes, self.work)?;
                route.validate(env, self.work)?;
            }
            if !outline.is_empty() {
                outlines.push(
                    outline
                        .iter()
                        .map(|p| p.z(inter.pos.z + ROAD_Z_OFFSET))
                        .collect(),
                );
            }
        }
        Ok((wet, outlines))
    }
}

/// Stage a ring on existing keys using the same local clipping and lane builders as road edits.
pub(in crate::map) fn project_mini_ring(
    map: &Map,
    live: &Intersection,
    action: crate::map::MiniRoundaboutAction,
    policy: Option<crate::map::MiniRoundaboutPolicy>,
    work: &mut CrossingWork<'_>,
) -> Result<crate::map::ProjectedRingEdit, ConnectionError> {
    use crate::map::{
        guard_mini_effects, LocalTopologyDelta, MiniEditIntent, MiniRoundaboutAction,
        ProjectedRingEdit,
    };
    let mut graph = LocalTopology::new(map, work);
    let id = graph.load_junction(live.id)?;
    graph.junctions[id].mini_roundabout = policy;
    if policy.is_some() {
        graph.junctions[id].sort_mini_arms(&graph.roads, |road| graph.live_roads[&road]);
    } else {
        use ordered_float::OrderedFloat;
        graph.junctions[id].roads.sort_by_key(|&road| {
            OrderedFloat(geom::pseudo_angle(graph.roads[road].dir_from(id)))
        });
    }
    graph.update_interfaces(id)?;
    let arms = graph.junctions[id].roads.clone();
    let mut affected = BTreeSet::from([id]);
    for &road in &arms {
        let other = graph.roads[road].other_end(id).expect("loaded arm");
        graph.ensure_arms(other)?;
        affected.insert(other);
        graph.rebuild_clip(road)?;
        if policy.is_some() && graph.roads[road].interfaced_points().length() <
            crate::transportation::junction_admission::roundabout_exit_storage()
        {
            return Err(ConnectionError::RoundaboutArmShort(
                (crate::transportation::junction_admission::roundabout_exit_storage()
                    - graph.roads[road].interfaced_points().length()).ceil() as u16,
            ));
        }
    }

    let mut lanes = Lanes::default();
    let mut live_lanes = BTreeMap::new();
    for (&local, &original) in &graph.live_roads {
        let pattern = graph.pattern(local);
        let road = &mut graph.roads[local];
        graph.work.charge(road.interfaced_points().len().saturating_mul(road.n_lanes()))?;
        road.clear_staged_lanes();
        road.make_lanes(&pattern, &mut lanes);
        for ((key, _), (live_lane, _)) in road.lanes_iter().zip(map.roads[original].lanes_iter()) {
            live_lanes.insert(key, live_lane);
            lanes[key].control = map.lanes[live_lane].control;
            if arms.contains(&local) {
                lanes[key].gen_pos(road);
            } else {
                lanes[key].points = map.lanes[live_lane].points.clone();
            }
        }
    }

    let mut delta = LocalTopologyDelta::default();
    for &joint in &affected {
        let installed = &map.intersections[graph.live_junctions[&joint]];
        let junction = &mut graph.junctions[joint];
        let lane_count = junction.roads.iter().map(|&road| graph.roads[road].n_lanes()).sum::<usize>();
        // Fixed mini tessellation bounds all swept-body and outline samples per movement.
        graph.work.charge(lane_count.saturating_mul(lane_count).saturating_mul(64))?;
        let protected_neighbour = joint != id && installed.mini_roundabout.is_some();
        if protected_neighbour {
            junction.keep_turn_geometry(installed);
        } else if joint == id && policy.is_some() {
            if !junction.rebuild_mini_turns(&lanes, &graph.roads) {
                return Err(ConnectionError::RoundaboutGeometry);
            }
        } else {
            junction.update_turns(&lanes, &graph.roads);
            if installed.roundabout_geometry().is_some() && joint != id {
                LocalTopology::ring_fits(junction)?;
            }
        }
        if !protected_neighbour && (joint == id || junction.is_roundabout()) {
            junction.update_traffic_control(&mut lanes, &graph.roads);
        }
    }

    let before = junction_outline(live, &map.roads, graph.work)?;
    let after = junction_outline(&graph.junctions[id], &graph.roads, graph.work)?;
    map.authorize_land_effects(crate::map::PreparedEffects::Junction(live.id))?;
    for outline in [&before, &after] {
        map.authorize_land_effects(crate::map::PreparedEffects::Footprint(outline.as_slice()))?;
    }
    let (vacant_lots, trees) = if policy.is_some() {
        (
            validate_mini_site(map, live, &graph.junctions[id], &after, graph.work)?,
            map.stage_mini_trees(&after, graph.work.remaining)?,
        )
    } else {
        Default::default()
    };
    for &local in &arms {
        let road = &graph.roads[local];
        let original = graph.live_roads[&local];
        let old = &map.roads[original];
        validate_mini_deck(map, old, road, graph.work)?;
        let mut projected = old.clone();
        projected.copy_projected_clip(road);
        delta.roads.insert(original, [old.clone(), projected]);
    }
    for (local, mut lane) in lanes {
        let original = live_lanes[&local];
        let old = &map.lanes[original];
        lane.id = original;
        lane.parent = graph.live_roads[&lane.parent];
        lane.src = graph.live_junctions[&lane.src];
        lane.dst = graph.live_junctions[&lane.dst];
        if old.kind == LaneKind::Parking {
            map.check_mini_curb_spots(&lane, graph.work.remaining)?;
        }
        delta.lanes.insert(original, [old.clone(), lane]);
    }
    for joint in affected {
        let original = graph.live_junctions[&joint];
        let installed = &map.intersections[original];
        let local = &graph.junctions[joint];
        let mut projected = local.clone();
        projected.roads = local.roads.iter().map(|road| graph.live_roads[road]).collect();
        if joint != id && installed.mini_roundabout.is_some() {
            projected = installed.clone();
        } else {
            projected.remap_turns(original, |lane| live_lanes[&lane]);
            projected.apply_turn_mask(map.junction_rules(original));
        }
        delta.junctions.insert(original, [installed.clone(), projected]);
    }
    guard_mini_effects(map, &delta, MiniEditIntent::Transition(live.id), graph.work.remaining)?;
    let removed = BTreeSet::from([ProjectKind::Intersection(live.id)]);
    let added = [ConstructionCut::Junction(&delta.junctions[&live.id][1])];
    let cut_chunks = map.prove_construction_cuts(&removed, &added, Some(live.id), graph.work.remaining)?;
    let after_policy = delta.junctions[&live.id][1].ring_policy();
    debug_assert_eq!(after_policy.is_some(), action == MiniRoundaboutAction::Install);
    let mut service_frontages = BTreeMap::new();
    if policy.is_some() {
        for &id in &live.roads {
            let sites = map.service_frontages.get(&id);
            graph.work.charge(1 + sites.map_or(0, Vec::len))?;
            service_frontages.insert(id, sites.cloned().unwrap_or_default());
        }
    }
    let geometry = delta.junctions[&live.id][1].roundabout_geometry();
    let projection = StaticTopologyProjection::exact(
        map,
        TopologyIntent::Ring(live.id, action),
        delta.roads.into_iter().map(|(id, records)| (id, records.map(Some))).collect(),
        delta.lanes.into_iter().map(|(id, records)| (id, records.map(Some))).collect(),
        delta.junctions.into_iter().map(|(id, records)| (id, records.map(Some))).collect(),
        vacant_lots.iter().copied().map(ProjectKind::Lot).collect(),
    );
    Ok(ProjectedRingEdit {
        junction: live.id,
        action,
        before: live.ring_policy(),
        after: after_policy,
        geometry,
        outlines: [before, after],
        cut_chunks,
        vacant_lots,
        trees,
        delta: projection,
        service_frontages,
    })
}

pub(in crate::map) fn validate_mini_deck(
    map: &Map,
    old: &Road,
    road: &Road,
    work: &mut CrossingWork<'_>,
) -> Result<(), ConnectionError> {
    for triangle in land_deck_triangles(road) {
        work.charge(1)?;
        map.authorize_existing_road_triangle(old, triangle)?;
    }
    if !grade_fits(road.interfaced_points()) {
        return Err(ConnectionError::Grade);
    }
    if validate_deck(road, map.environment(), work)? {
        return Err(ConnectionError::MiniProfile);
    }
    Ok(())
}

pub(in crate::map) fn validate_mini_site(
    map: &Map,
    live: &Intersection,
    staged: &Intersection,
    outline: &Polygon,
    work: &mut CrossingWork<'_>,
) -> Result<BTreeSet<LotID>, ConnectionError> {
    let bounds = outline.bbox();
    let mut vacant_lots = BTreeSet::new();
    wet_tiles(map.environment(), outline.as_slice(), work, |tile, _| {
        Err(ConnectionError::WetJunction(tile))
    })?;
    map.spatial_map.reserve_construction_query(bounds, work.remaining)?;
    let mut objects = BTreeSet::new();
    for object in map.spatial_map.construction_candidates(bounds, ProjectFilter::ALL) {
        work.charge(1)?;
        objects.insert(object);
    }
    for object in objects {
        match object {
            ProjectKind::Road(id) if !live.roads.contains(&id) => {
                let road = &map.roads[id];
                let rail = is_track(road, work.remaining)?;
                for pair in road.interfaced_points().as_slice().windows(2) {
                    work.charge(1 + outline.len())?;
                    if (pair[0].z.min(pair[1].z)..=pair[0].z.max(pair[1].z))
                        .contains(&staged.pos.z)
                        || (pair[0].z - staged.pos.z).abs().min((pair[1].z - staged.pos.z).abs()) < 3.0
                    {
                        let span = geom::Segment::new(pair[0].xy(), pair[1].xy());
                        if outline.contains(span.src) || outline.contains(span.dst)
                            || outline.segments().any(|edge| edge.distance(&span) <= road.width * 0.5)
                        {
                            return Err(if rail { ConnectionError::RoundaboutRailConflict }
                                else { ConnectionError::RoundaboutRoadOverlap });
                        }
                    }
                }
            }
            ProjectKind::Intersection(id) if id != live.id => {
                let other = &map.intersections[id];
                if (other.pos.z - staged.pos.z).abs() < 3.0 && outline.intersects(&other.bcircle()) {
                    return Err(ConnectionError::RoundaboutNearbyJunction(1));
                }
            }
            ProjectKind::Building(id) => {
                let site = &map.buildings[id];
                work.charge(outline.len().saturating_mul(4 + site.zone.as_ref().map_or(0, |zone| zone.poly.len())))?;
                if outline.intersects(&site.obb)
                    || site.zone.as_ref().is_some_and(|zone| outline.intersects(&zone.poly))
                {
                    return Err(ConnectionError::RoundaboutRoadOverlap);
                }
            }
            ProjectKind::Lot(id) => {
                work.charge(outline.len().saturating_mul(4))?;
                if outline.intersects(&map.lots[id].shape) {
                    map.authorize_land_effects(crate::map::PreparedEffects::Lot(id))?;
                    vacant_lots.insert(id);
                }
            }
            _ => {}
        }
    }
    for &road in &live.roads {
        for &(_, shape) in map.service_frontages.get(&road).into_iter().flatten() {
            work.charge(outline.len().saturating_mul(4))?;
            if outline.intersects(&shape) {
                return Err(ConnectionError::OccupiedServiceAccess);
            }
        }
    }
    Ok(vacant_lots)
}

pub(crate) struct RoadReplacementProjection {
    pub(crate) projection: std::sync::Arc<StaticTopologyProjection>,
    pub(crate) preview: RoadPreview,
    pub(crate) affected_roads: Vec<RoadID>,
    pub(crate) affected_roads_omitted: usize,
    pub(crate) reclipped_roads: Vec<RoadID>,
    pub(crate) material: u64,
    /// The work to lay out the road's frontage again on owned land, reserved from the budget.
    pub(crate) frontage_work: usize,
}

/// Projects the replacement through the same junction interfaces and land/cut
/// authority as construction. The graph and all allocations belong to preparation.
pub(crate) fn prepare_road_replacement(
    map: &Map,
    id: RoadID,
    pattern: &LanePattern,
    remaining: &mut usize,
) -> Result<RoadReplacementProjection, ConnectionError> {
    const MAX_PREVIEW_ROADS: usize = 16;
    let road = map.get(id).ok_or(ConnectionError::InvalidEndpoint)?;
    let mut tile_tests = MAX_DECK_TILE_TESTS;
    let mut samples = 65_536;
    let mut work = CrossingWork::new(remaining, &mut tile_tests, &mut samples);
    let mut graph = LocalTopology::new(map, &mut work);
    let from = graph.load_junction(road.src)?;
    let to = graph.load_junction(road.dst)?;
    let local = graph.road_keys[&id];
    graph.roads[local].width = pattern.width();
    graph.patterns.insert(local, pattern.clone());
    graph.invalidate(from)?;
    graph.invalidate(to)?;
    graph.reserve_lot_clearance(local, 0)?;
    graph.validate_land()?;
    graph.check_ring_minimum()?;
    let (wet, junctions) = graph.validate()?;
    for id in &graph.changed_roads {
        graph
            .work
            .charge(graph.roads[*id].interfaced_points().len())?;
    }
    let material = common::hash_iter(graph.changed_roads.iter().map(|&local| {
        let road = &graph.roads[local];
        (
            graph.live_roads[&local],
            road.width.to_bits(),
            common::hash_iter(
                road.interfaced_points()
                    .iter()
                    .map(|p| (p.x.to_bits(), p.y.to_bits(), p.z.to_bits())),
            ),
        )
    }));
    let deck = graph.roads[local].interfaced_points();
    graph.work.charge(deck.len())?;
    let mut affected_roads = graph
        .changed_roads
        .iter()
        .map(|local| graph.live_roads[local])
        .collect::<Vec<_>>();
    affected_roads.sort_unstable();
    let affected_roads_omitted = affected_roads.len().saturating_sub(MAX_PREVIEW_ROADS);
    let reclipped_roads = affected_roads
        .iter()
        .copied()
        .filter(|id| {
            graph.roads[graph.road_keys[id]]
                .interfaced_points()
                .as_slice()
                != map.roads[*id].interfaced_points().as_slice()
        })
        .collect();
    affected_roads.truncate(MAX_PREVIEW_ROADS);
    let deck = deck.clone();
    let projection = graph.project_records(TopologyIntent::Replacement(id), &[], &[])?;
    Ok(RoadReplacementProjection {
        projection,
        preview: RoadPreview {
            drawn_span: None,
            deck: deck.clone(),
            junctions,
            crosses_water: wet.contains(&local),
            topology: RoadTopologyPreview::default(),
        },
        affected_roads,
        affected_roads_omitted,
        reclipped_roads,
        material,
        frontage_work: graph.frontage_work,
    })
}

fn interfaces(road: &Road) -> (f32, f32) {
    (road.interface_from(road.src), road.interface_from(road.dst))
}

pub(crate) fn reserve_import_lane(road: &mut Road) {
    let (src, dst) = interfaces(road);
    let available = (road.length() - 10.0).max(0.0);
    if src + dst > available {
        let scale = available / (src + dst);
        road.set_interface(road.src, src * scale);
        road.set_interface(road.dst, dst * scale);
    }
}

fn validate_deck(
    road: &Road,
    env: &Environment,
    work: &mut CrossingWork<'_>,
) -> Result<bool, ConnectionError> {
    let mut wet = false;
    for triangle in land_deck_triangles(road) {
        let footprint = triangle.map(Vec3::xy);
        wet_tiles(env, &footprint, work, |tile, surface| {
            if let Some(z) = clipped_deck_height(triangle, tile_bounds(tile)) {
                wet = true;
                validate_deck_height(road, tile, surface, z)?;
            }
            Ok(())
        })?;
    }
    if wet && !grade_fits(road.interfaced_points()) {
        return Err(ConnectionError::Grade);
    }
    Ok(wet)
}

fn is_elevated_junction(inter: &Intersection, roads: &Roads, env: &Environment) -> bool {
    (env.is_water(inter.pos.xy())
        || profile_height(env, inter.pos.xy()).is_some_and(|ground| inter.pos.z >= ground + 0.5))
        && inter.roads.iter().any(|&id| roads[id].elevated_span())
}

fn validate_junction_height(
    inter: &Intersection,
    elevated: bool,
    tile: WaterTileCoord,
    water: f32,
) -> Result<(), ConnectionError> {
    if !elevated || inter.pos.z + CLEARANCE_EPSILON < water + WATER_BRIDGE_CLEARANCE {
        return Err(ConnectionError::WetJunction(tile));
    }
    Ok(())
}

fn segment_window(a: Vec2, b: Vec2, bounds: AABB) -> Option<(f32, f32)> {
    let mut start = 0.0_f32;
    let mut end = 1.0_f32;
    for (src, dst, min, max) in [
        (a.x, b.x, bounds.ll.x, bounds.ur.x),
        (a.y, b.y, bounds.ll.y, bounds.ur.y),
    ] {
        let delta = dst - src;
        if delta == 0.0 {
            if src < min || src > max {
                return None;
            }
        } else {
            let enter = (min - src) / delta;
            let exit = (max - src) / delta;
            start = start.max(enter.min(exit));
            end = end.min(enter.max(exit));
        }
    }
    (start <= end).then_some((start, end))
}

struct JunctionRoute {
    bounds: AABB,
    points: PolyLine3,
    fits: bool,
}

impl JunctionRoute {
    fn new(
        turn: &Turn,
        lanes: &Lanes,
        work: &mut CrossingWork<'_>,
    ) -> Result<Self, ConnectionError> {
        work.charge(turn.points.len() + 1)?;
        let mut points = turn.points.clone();
        let destination = lanes[turn.id.dst].get_inter_node_pos(turn.id.parent);
        points.push(destination);
        let fits = grade_fits(&points);
        let bounds = points.bbox().flatten();
        Ok(Self {
            bounds,
            points,
            fits,
        })
    }

    fn validate_segment(
        &self,
        a: Vec3,
        b: Vec3,
        tile: WaterTileCoord,
        water: f32,
    ) -> Result<(), ConnectionError> {
        let Some((lo, hi)) = segment_window(a.xy(), b.xy(), tile_bounds(tile)) else {
            return Ok(());
        };
        // Match half-open water tiles, including zero-length transitions at lane joins.
        let middle = a.xy().lerp(b.xy(), (lo + hi) * 0.5);
        if tile_at(middle) != tile {
            return Ok(());
        }
        let z = a.z + (b.z - a.z) * if b.z < a.z { hi } else { lo };
        if z - ROAD_Z_OFFSET + CLEARANCE_EPSILON < water + WATER_BRIDGE_CLEARANCE {
            return Err(ConnectionError::WetJunction(tile));
        }
        if !self.fits {
            return Err(ConnectionError::Grade);
        }
        Ok(())
    }

    fn validate(
        &self,
        env: &Environment,
        work: &mut CrossingWork<'_>,
    ) -> Result<(), ConnectionError> {
        let world = env.bounds();
        for &[a, b] in self.points.array_windows::<2>() {
            let min = tile_at(a.xy().min(b.xy()).max(world.ll));
            let max = tile_at(a.xy().max(b.xy()).min(world.ur));
            for y in min.1..=max.1 {
                for x in min.0..=max.0 {
                    work.tile()?;
                    let tile = WaterTileCoord(x, y);
                    if let Some(water) = env.water_surface_elevation(tile.center()) {
                        self.validate_segment(a, b, tile, water)?;
                    }
                }
            }
        }
        Ok(())
    }

    fn validate_tile(
        &self,
        tile: WaterTileCoord,
        water: f32,
        work: &mut CrossingWork<'_>,
    ) -> Result<(), ConnectionError> {
        work.tile()?;
        if !self.bounds.intersects(&tile_bounds(tile)) {
            return Ok(());
        }
        for &[a, b] in self.points.array_windows::<2>() {
            work.tile()?;
            self.validate_segment(a, b, tile, water)?;
        }
        Ok(())
    }
}

// The outer footprint includes the sidewalks at the full road width. Use the
// same clipped arm positions and turns as the junction renderer.
pub(crate) fn junction_outline(
    junction: &Intersection,
    roads: &Roads,
    work: &mut CrossingWork<'_>,
) -> Result<Polygon, ConnectionError> {
    let mut outline = Polygon::default();
    let ring = junction.roundabout_geometry();
    let mouth = |road: &Road| {
        let points = road.interfaced_points();
        let (point, dir) = if road.src == junction.id {
            (points.first(), points.first_dir()?.xy())
        } else {
            (points.last(), -points.last_dir()?.xy())
        };
        let normal = dir.perpendicular() * (road.width * 0.5);
        Some((point.xy() - normal, point.xy() + normal, dir))
    };
    for (&id, &next) in junction
        .roads
        .iter()
        .zip(junction.roads.iter().cycle().skip(1))
    {
        work.charge(1)?;
        let (road, next) = (&roads[id], &roads[next]);
        if let Some(points) = ring.and_then(|ring| ring.road_corner(junction.id, road, next, true))
        {
            work.charge(points.len())?;
            outline.extend(points.map(Vec3::xy));
        } else if let (Some((left, _, src)), Some((_, right, dst))) = (mouth(road), mouth(next)) {
            let spline = Turn::spline(left, right, -src, dst);
            for point in spline.smart_points(1.0, 0.0, 1.0) {
                work.charge(1)?;
                outline.push(point);
            }
        }
    }
    work.charge(outline.len())?;
    // Match Polygon::simplify in one pass over the original vertices.
    Ok(Polygon(
        outline
            .iter()
            .enumerate()
            .filter_map(|(i, &point)| {
                let prev = *outline.get_prev(i);
                let next = *outline.get_next(i);
                (!prev.approx_eq(point)
                    && !(point - prev).normalize().approx_eq((next - point).normalize()))
                .then_some(point)
            })
            .collect(),
    ))
}

pub(crate) struct PreparedMerge {
    pub(crate) projection: std::sync::Arc<StaticTopologyProjection>,
    pub(crate) frontage_work: usize,
    pub(crate) mini_reclip: Option<IntersectionID>,
}

pub(crate) fn prepare_merge(
    map: &Map,
    first: RoadID,
    second: RoadID,
    src: IntersectionID,
    dst: IntersectionID,
    pattern: &LanePattern,
    profile: &PolyLine3,
    elevated: bool,
    check_water: bool,
    work: &mut CrossingWork<'_>,
) -> Result<PreparedMerge, ConnectionError> {
    let mut graph = LocalTopology::new(map, work);
    let src = graph.load_junction(src)?;
    let dst = graph.load_junction(dst)?;
    let originals = [first, second];
    let [first, second] = originals.map(|road| graph.road_keys[&road]);
    let joint = [graph.roads[first].src, graph.roads[first].dst]
        .into_iter()
        .find(|&id| id == graph.roads[second].src || id == graph.roads[second].dst)
        .ok_or(ConnectionError::InvalidEndpoint)?;
    graph.validate_removed_junction(joint)?;
    graph.remove_road(first);
    graph.remove_road(second);
    let merged = graph.add_road(src, dst, profile.clone(), pattern, elevated, 0)?;
    graph.invalidate(src)?;
    graph.invalidate(dst)?;
    graph.validate_land()?;
    graph.check_ring_minimum()?;
    if check_water {
        graph.validate()?;
    }
    let profile_points = check_water.then(|| graph.roads[merged].interfaced_points().len());
    graph.reserve_reassigned_lots(originals, profile_points, &[])?;
    Ok(PreparedMerge {
        projection: graph.project_records(TopologyIntent::Merge(originals), &[merged], &[])?,
        frontage_work: graph.frontage_work,
        mini_reclip: graph.mini_reclip(),
    })
}

pub(crate) fn prepare_direct_road(
    map: &Map,
    src: IntersectionID,
    dst: IntersectionID,
    pattern: &LanePattern,
    segment: RoadSegmentKind,
    work: &mut CrossingWork<'_>,
) -> Result<PreparedTopologyEdit, ConnectionError> {
    let a = map
        .intersections
        .get(src)
        .ok_or(ConnectionError::InvalidEndpoint)?
        .pos;
    let b = map
        .intersections
        .get(dst)
        .ok_or(ConnectionError::InvalidEndpoint)?
        .pos;
    if src == dst || a.xy().distance(b.xy()) < 1.0 {
        return Err(ConnectionError::InvalidEndpoint);
    }
    let env = map.environment();
    for id in [src, dst] {
        let inter = &map.intersections[id];
        if env.is_water(inter.pos.xy()) && !is_elevated_junction(inter, &map.roads, env) {
            return Err(ConnectionError::WetAnchor(tile_at(inter.pos.xy())));
        }
    }
    match segment {
        RoadSegmentKind::Straight => {
            let from = CrossingEndpoint {
                kind: ProjectKind::Intersection(src),
                pos: a,
                split: None,
            };
            let to = CrossingEndpoint {
                kind: ProjectKind::Intersection(dst),
                pos: b,
                split: None,
            };
            prepare_topology(
                map, from, to, None, pattern, true, LinkMergeMode::Skip, false, false, work,
            )
        }
        explicit => {
            let length = match &explicit {
                RoadSegmentKind::Curved((u, v)) => {
                    a.xy().distance(b.xy()) + (u.mag() + v.mag()) * (2.0 / 3.0)
                }
                RoadSegmentKind::Arbitrary(points) => {
                    if points.len() < 2 || points.len() > 65_536 {
                        return Err(ConnectionError::WorkLimit);
                    }
                    work.charge(points.len())?;
                    points.length()
                }
                RoadSegmentKind::Straight => unreachable!(),
            };
            work.profile(length)?;
            let env = map.environment();
            let elevated = Road::is_elevated_span(a, b, env);
            let allow_lift = !matches!(explicit, RoadSegmentKind::Arbitrary(_));
            let (profile, error) = Road::generate_points_with_span(
                a,
                b,
                explicit,
                pattern.lanes().any(|(kind, _, _)| kind.is_rail()),
                env,
                elevated,
            );
            if error == Some(PointGenerateError::OutsideOfMap)
                || profile
                    .iter()
                    .any(|point| !point.is_finite() || !env.bounds().contains(point.xy()))
            {
                return Err(ConnectionError::OutOfBounds);
            }
            let (profile, lifted) = if allow_lift {
                raise_crossing(profile, pattern.width(), env, work)?
            } else {
                (profile, false)
            };
            let elevated = elevated || lifted;
            let from = CrossingEndpoint {
                kind: ProjectKind::Intersection(src),
                pos: a,
                split: None,
            };
            let to = CrossingEndpoint {
                kind: ProjectKind::Intersection(dst),
                pos: b,
                split: None,
            };
            stage_connection(
                map, from, to, profile, pattern, elevated, true, LinkMergeMode::Skip, false, false, work,
            )
        }
    }
}

/// Preview only roads removed or reclipped by accepted demolition commands.
pub(crate) fn demolition_road_clips(
    map: &Map,
    edits: &[ProjectKind],
    work: &mut CrossingWork<'_>,
) -> Result<BTreeMap<RoadID, Option<PolyLine3>>, ConnectionError> {
    let mut graph = LocalTopology::new(map, work);
    graph.work.charge(edits.len())?;
    for &edit in edits {
        match edit {
            ProjectKind::Road(id) => {
                let road = map.get(id).ok_or(ConnectionError::InvalidEndpoint)?;
                let src = graph.load_junction(road.src)?;
                let dst = graph.load_junction(road.dst)?;
                let id = graph.road_keys[&id];
                if graph.roads.contains_key(id) {
                    graph.remove_road(id);
                    graph.invalidate(src)?;
                    graph.invalidate(dst)?;
                }
            }
            ProjectKind::Intersection(id) => {
                if map.get(id).is_none() {
                    return Err(ConnectionError::InvalidEndpoint);
                }
                let junction = graph.load_junction(id)?;
                for id in graph.junctions[junction].roads.clone() {
                    let other = graph.roads[id].other_end(junction).unwrap();
                    graph.ensure_arms(other)?;
                    graph.remove_road(id);
                    graph.invalidate(other)?;
                    // Junction removal also invalidates the surviving end after each arm.
                    graph.invalidate(other)?;
                }
            }
            _ => {}
        }
    }
    let mut clips = BTreeMap::new();
    for (&local, &live) in &graph.live_roads {
        match graph.roads.get(local) {
            Some(road) if graph.changed_roads.contains(&local) => {
                graph.work.charge(road.interfaced_points().len())?;
                clips.insert(live, Some(road.interfaced_points().clone()));
            }
            None => {
                clips.insert(live, None);
            }
            _ => {}
        }
    }
    Ok(clips)
}

pub(crate) fn prepare_road_removal(
    map: &Map,
    id: RoadID,
    work: &mut CrossingWork<'_>,
) -> Result<(), ConnectionError> {
    let mut graph = LocalTopology::new(map, work);
    let src = graph.load_junction(map.roads[id].src)?;
    let dst = graph.load_junction(map.roads[id].dst)?;
    let id = graph.road_keys[&id];
    graph.remove_road(id);
    graph.invalidate(src)?;
    graph.invalidate(dst)?;
    if graph.junctions[src].roads.is_empty() {
        graph.validate_removed_junction(src)?;
    }
    if graph.junctions[dst].roads.is_empty() {
        graph.validate_removed_junction(dst)?;
    }
    graph.validate_land()?;
    graph.check_ring_minimum()?;
    if map.environment().strict_water_siting() {
        graph.validate()?;
    }
    Ok(())
}

pub(crate) fn prepare_junction_removal(
    map: &Map,
    id: IntersectionID,
    work: &mut CrossingWork<'_>,
) -> Result<(), ConnectionError> {
    let mut graph = LocalTopology::new(map, work);
    let junction = graph.load_junction(id)?;
    graph.validate_removed_junction(junction)?;
    for id in graph.junctions[junction].roads.clone() {
        let src = graph.roads[id].src;
        let dst = graph.roads[id].dst;
        graph.ensure_arms(src)?;
        graph.ensure_arms(dst)?;
        graph.remove_road(id);
        let other = if src == junction { dst } else { src };
        graph.invalidate(other)?;
        graph.invalidate(other)?;
        if graph.junctions[other].roads.is_empty() {
            graph.validate_removed_junction(other)?;
        }
    }
    graph.changed_junctions.remove(&junction);
    graph.validate_land()?;
    graph.check_ring_minimum()?;
    if map.environment().strict_water_siting() {
        graph.validate()?;
    }
    Ok(())
}

pub(in crate::map) fn roundabout_changed_clips(
    map: &Map,
    id: IntersectionID,
) -> Result<Vec<RoadID>, ConnectionError> {
    let mut work = WaterTopologyWork::new();
    let mut geometry = work.geometry();
    let mut graph = LocalTopology::new(map, &mut geometry);
    let junction = graph.load_junction(id)?;
    graph.invalidate(junction)?;
    Ok(graph
        .changed_roads
        .iter()
        .filter_map(|road| {
            let original = graph.live_roads[road];
            (graph.roads[*road].interfaced_points().as_slice()
                != map.roads[original].interfaced_points().as_slice())
            .then_some(original)
        })
        .collect())
}

pub(in crate::map) fn check_roundabout_rail(
    map: &Map,
    junction: &Intersection,
    work: &mut CrossingWork<'_>,
    retain_road: impl Fn(RoadID) -> bool,
) -> Result<(), ConnectionError> {
    use crate::transportation::{junction_admission::segments_close, VehicleKind};
    use geom::Segment3;

    let Some(ring) = junction.roundabout_geometry() else {
        return Ok(());
    };
    let clearance = (VehicleKind::Bus.width() + LaneKind::Rail.width()) * 0.5 + 0.8;
    let mut bounds = AABB::centered(ring.center.xy(), Vec2::splat(ring.island_radius() * 2.0));
    for turn in junction.raw_turns() {
        work.charge(turn.points.len())?;
        for p in turn.points.iter() {
            bounds.ll = bounds.ll.min(p.xy());
            bounds.ur = bounds.ur.max(p.xy());
        }
    }
    let bounds = bounds.expand(clearance);
    map.spatial_map()
        .reserve_construction_query(bounds, work.remaining)
        .map_err(|_| ConnectionError::WorkLimit)?;
    let scale = |segment: Segment3, radius: f32| {
        let point = |p: Vec3| p.xy().z((p.z - ring.center.z) * radius / 3.0);
        Segment3::new(point(segment.src), point(segment.dst))
    };
    for hit in map
        .spatial_map()
        .construction_candidates(bounds, ProjectFilter::ROAD)
    {
        let ProjectKind::Road(id) = hit else { continue };
        if !retain_road(id) {
            continue;
        }
        let road = &map.roads[id];
        work.charge(road.n_lanes() + 1)?;
        for (lane, _) in road.lanes_iter().filter(|(_, kind)| kind.is_rail()) {
            for track in map.lanes[lane].points.segments() {
                work.charge(1)?;
                if ring.track_intersects_island(track, LaneKind::Rail.width() * 0.5) {
                    return Err(ConnectionError::RoundaboutRailConflict);
                }
                let track = scale(track, clearance);
                for turn in junction.raw_turns() {
                    work.charge(turn.points.len())?;
                    if turn.points.segments().any(|sweep| {
                        segments_close(track, scale(sweep, clearance), clearance * clearance)
                    }) {
                        return Err(ConnectionError::RoundaboutRailConflict);
                    }
                }
            }
        }
    }
    Ok(())
}

/// `ring_minimum` holds a ring the edit asks for to the radius the road tool builds for its
/// arms once the roads' mouths have clipped it, not only to the radius it asks for.
pub(crate) fn prepare_junction_update(
    map: &Map,
    next: &Intersection,
    ring_minimum: bool,
    preview: bool,
    work: &mut CrossingWork<'_>,
) -> Result<Option<JunctionPlacementPreview>, ConnectionError> {
    if next.turn_policy.roundabout.is_some_and(|policy| {
        !policy.radius.is_finite() || !(0.0..=40_960.0).contains(&policy.radius)
    }) {
        return Err(ConnectionError::WorkLimit);
    }
    let current = &map.intersections[next.id];
    if current.pos != next.pos || current.roads != next.roads || current.radius != next.radius {
        return Err(ConnectionError::InvalidEndpoint);
    }
    if next.is_roundabout() && next.has_rail_arm(&map.roads) {
        return Err(ConnectionError::RoundaboutRailConflict);
    }
    let mut graph = LocalTopology::new(map, work);
    if preview {
        graph.preview = Some(RoadTopologyPreview::default());
    }
    let id = graph.load_junction(next.id)?;
    graph.junctions[id].turn_policy = next.turn_policy;
    graph.junctions[id].light_policy = next.light_policy;
    graph.invalidate(id)?;
    graph.validate_land()?;
    if ring_minimum && next.is_roundabout() {
        let junction = &graph.junctions[id];
        if let Err(reason) = LocalTopology::ring_fits(junction) {
            let available = junction
                .roads
                .iter()
                .map(|&road| {
                    junction
                        .pos
                        .xy()
                        .distance(graph.roads[road].interface_point(id).xy())
                        - 6.0
                })
                .fold(f32::INFINITY, f32::min);
            if let Some(minimum) = crate::map::RoundaboutPolicy::min_radius(junction.roads.len()) {
                if available < minimum {
                    return Err(ConnectionError::RoundaboutArmShort(
                        (minimum - available).ceil() as u16,
                    ));
                }
                return Err(ConnectionError::RoundaboutGeometry);
            }
            return Err(reason);
        }
    }
    if map.environment().strict_water_siting() {
        graph.validate()?;
    }
    if preview {
        let (topology, outlines) = graph.finish_preview(&[], &[]);
        return Ok(Some(JunctionPlacementPreview { topology, outlines }));
    }
    Ok(None)
}

pub(crate) struct ExistingJunctionCrossing {
    outline: Option<(WaterFootprint, AABB, usize)>,
    elevated: bool,
    routes: Vec<JunctionRoute>,
}

impl ExistingJunctionCrossing {
    pub(crate) fn new(
        map: &Map,
        id: IntersectionID,
        work: &mut CrossingWork<'_>,
    ) -> Result<Self, ConnectionError> {
        let junction = &map.intersections[id];
        let outline = junction_outline(junction, &map.roads, work)?;
        let outline = WaterFootprint::new(&outline.0)
            .map(|shape| (shape, outline.bbox(), outline.len()));
        let ground = map
            .environment
            .base_height(junction.pos.xy())
            .unwrap_or(junction.pos.z)
            .max(0.0);
        let elevated = (junction.pos.z >= ground + 0.5
            || map.environment.is_water(junction.pos.xy()))
            && junction.roads.iter().any(|&id| map.roads[id].elevated_span());
        let routes = junction
            .turns()
            .map(|turn| JunctionRoute::new(turn, &map.lanes, work))
            .collect::<Result<_, _>>()?;
        Ok(Self {
            outline,
            elevated,
            routes,
        })
    }

    pub(crate) fn validate_tile(
        &self,
        junction: &Intersection,
        tile: WaterTileCoord,
        water: f32,
        work: &mut CrossingWork<'_>,
    ) -> Result<(), WaterEditError> {
        let object = ProjectKind::Intersection(junction.id);
        work.tile().map_err(|_| WaterEditError::Limit)?;
        if let Some((shape, bounds, vertices)) = &self.outline {
            if bounds.intersects(&tile_bounds(tile)) {
                work.charge(*vertices).map_err(|_| WaterEditError::Limit)?;
                if shape.overlaps_tile(tile) {
                    if !self.elevated {
                        return Err(WaterEditError::TopologyConflict { object, tile });
                    }
                    if junction.pos.z < water + WATER_BRIDGE_CLEARANCE {
                        return Err(WaterEditError::InsufficientClearance { object, tile });
                    }
                }
            }
        }
        for route in &self.routes {
            route.validate_tile(tile, water, work).map_err(|reason| match reason {
                ConnectionError::WorkLimit => WaterEditError::Limit,
                ConnectionError::WetJunction(_) => WaterEditError::InsufficientClearance { object, tile },
                _ => WaterEditError::TopologyConflict { object, tile },
            })?;
        }
        Ok(())
    }
}

pub(crate) fn road_support_bounds(road: &Road) -> AABB {
    let points = road.interfaced_points().as_slice();
    let first = points[0].xy();
    if points.len() < 2 {
        return AABB::centered(first, Vec2::splat(road.width));
    }
    let (min, max) = points
        .iter()
        .enumerate()
        .fold((first, first), |(min, max), (i, point)| {
            let normal = deck_normal(points, i);
            let offset = Vec2::new(normal.x.abs(), normal.y.abs()) * (road.width * 0.5);
            (min.min(point.xy() - offset), max.max(point.xy() + offset))
        });
    AABB::new_ll_ur(min, max)
}

pub(crate) fn junction_support_bounds(junction: &Intersection, roads: &Roads) -> Option<AABB> {
    junction_support_with(junction, |id| roads.get(id))
}

fn junction_support_with<'a>(
    junction: &Intersection,
    road: impl Fn(RoadID) -> Option<&'a Road>,
) -> Option<AABB> {
    let center = junction.pos.xy();
    let mut radius = 0.0_f32;
    for &id in &junction.roads {
        let road = road(id)?;
        let reach = center.distance(road.interface_point(junction.id).xy()) + road.width * 0.5;
        radius = radius.max(reach);
    }
    if junction.is_roundabout() {
        if let Some(roundabout) = junction.turn_policy.roundabout {
            radius = radius.max(roundabout.radius + 4.0 + LaneKind::Walking.width());
        }
    }
    // Turn splines use at most 0.66 times the endpoint chord as a tangent.
    // Their control hull, the roundabout arc and the sidewalks fit in this bound.
    (radius > 0.0).then(|| AABB::centered(center, Vec2::splat(3.0 * radius)))
}

impl Map {
    /// Water-aware frontage rule for lot creation and reassignment.
    pub fn has_dry_frontage(&self, id: RoadID, lot: &geom::OBB) -> bool {
        self.get(id).is_some_and(|road| {
            Lot::allows_frontage(self, road) && Lot::has_dry_frontage(self.environment(), road, lot)
        })
    }
}

fn frontage_samples(shape: &geom::OBB) -> usize {
    (shape.corners[0].distance(shape.corners[1]) / (CELL_SIZE * 0.25))
        .ceil()
        .clamp(1.0, 256.0) as usize
}

/// Only lots on this road need the split projection and the subsequent
/// sample-by-sample frontage check.
pub(crate) fn reserve_reassigned_frontage(
    map: &Map,
    id: RoadID,
    points: usize,
    remaining: &mut usize,
) -> Result<(), WaterEditError> {
    let tile_work = frontage_attempt_work(map.roads[id].width, true);
    spend_water_work(remaining, map.road_lot_count(id))?;
    for id in map.road_lots(id) {
        let samples = frontage_samples(&map.lots[id].shape);
        spend_water_work(remaining, reassigned_lot_work(points, samples, tile_work))?;
    }
    Ok(())
}

fn reassigned_lot_work(points: usize, samples: usize, tile_work: usize) -> usize {
    points
        .saturating_mul(samples + 3)
        .saturating_add(tile_work.saturating_mul(samples.div_ceil(10)))
}

pub(crate) fn generated_frontage_work(length: f32, pattern: &LanePattern, wet: bool) -> usize {
    if pattern.is_walking_path() {
        return 0;
    }
    let sides = pattern
        .lanes()
        .filter(|(kind, _, _)| *kind == crate::map::LaneKind::Walking)
        .count()
        .min(2);
    if sides == 0 {
        return 0;
    }
    // Allow a retry every two meters, including steep profiles. At each
    // station only three segments per frontage sample can be visited.
    let attempts = ((length * (1.0 + MAX_SLOPE * MAX_SLOPE).sqrt() / 2.0).ceil() as usize + 2)
        .saturating_mul(sides);
    attempts.saturating_mul(frontage_attempt_work(pattern.width(), wet) + 10)
}

pub(crate) fn frontage_attempt_work(width: f32, wet: bool) -> usize {
    let tiles_across = ((width * 2.0 + 8.0) / CELL_SIZE).ceil() as usize + 2;
    64 + if wet { 20 * tiles_across.pow(2) } else { 0 }
}

pub(crate) struct FrontageStations {
    ends: Vec<f32>,
}

impl FrontageStations {
    pub(crate) fn new(points: &PolyLine3) -> Self {
        let ends = points
            .segments()
            .scan(0.0, |end, segment| {
                *end += segment.src.distance(segment.dst);
                Some(*end)
            })
            .collect();
        Self { ends }
    }

    pub(crate) fn project(
        &self,
        points: &PolyLine3,
        xy: Vec2,
        station: f32,
    ) -> Option<(Vec3, usize)> {
        if self.ends.is_empty() {
            return None;
        }
        let index = self
            .ends
            .partition_point(|&end| end < station)
            .min(self.ends.len() - 1);
        let low = index.saturating_sub(1);
        let high = (index + 2).min(self.ends.len());
        (low..high)
            .map(|i| {
                let (a, b) = (points[i], points[i + 1]);
                let segment = geom::Segment {
                    src: a.xy(),
                    dst: b.xy(),
                };
                (a + (b - a) * segment.project_t(xy), i + 1)
            })
            .min_by(|(a, _), (b, _)| xy.distance2(a.xy()).total_cmp(&xy.distance2(b.xy())))
    }
}

pub(crate) fn remap_merged_roads(
    replacements: &mut BTreeMap<RoadID, Vec<RoadID>>,
    old: [RoadID; 2],
    new: RoadID,
) {
    for roads in replacements.values_mut() {
        for id in roads.iter_mut() {
            if old.contains(id) {
                *id = new;
            }
        }
        roads.sort_unstable();
        roads.dedup();
    }
    replacements.extend(old.into_iter().map(|id| (id, vec![new])));
}

#[cfg(test)]
mod harden1_tests {
    use super::*;
    use crate::map::{LandOwnership, LandTileId, LanePatternBuilder, OwnedTileRect, TileExtent};
    use geom::{vec2, OBB};

    fn ground(x: f32, y: f32) -> MapProject {
        MapProject::ground(vec2(x, y).z0())
    }

    fn tiled(map: &mut Map) {
        map.install_land_ownership(
            LandOwnership::tiled(
                TileExtent {
                    width: 5,
                    height: 5,
                },
                OwnedTileRect {
                    origin: LandTileId { x: 1, y: 1 },
                    width: 3,
                    height: 3,
                },
                Default::default(),
            )
            .unwrap(),
        );
    }

    #[test]
    fn road_preview_merge_reports_exhaustion_only_when_a_reservation_fails() {
        let map = Map::empty();
        let mut budget = WaterTopologyWork::new();
        let mut work = budget.geometry();
        let mut graph = LocalTopology::new(&map, &mut work);
        let joint = graph.new_junction(vec2(150., 100.).z0());
        let src = graph.new_junction(vec2(50., 100.).z0());
        let dst = graph.new_junction(vec2(250., 100.).z0());
        let pattern = LanePatternBuilder::new().build();
        for (start, end) in [(src, joint), (joint, dst)] {
            let profile =
                PolyLine3::new(vec![graph.junctions[start].pos, graph.junctions[end].pos]);
            graph
                .add_road(start, end, profile, &pattern, false, 0)
                .unwrap();
        }
        let samples = *graph.work.samples;
        spend_water_work(graph.work.samples, samples).unwrap();
        assert!(graph.stage_shallow_merge(src, RoadID::default(), &[], 0, LinkMergeMode::Tracked).unwrap().is_none());
        assert_eq!(
            graph.stage_shallow_merge(joint, RoadID::default(), &[], 0, LinkMergeMode::Tracked).err().unwrap(),
            ConnectionError::WorkLimit
        );
    }

    #[test]
    fn harden1_split_reassignment_reserves_and_batches_dense_stale_lots() {
        const LOTS: usize = 10_000;
        let mut environment = Environment::new(1, 1);
        environment.set_sea_level(Some(-10)).unwrap();
        assert!(!environment.strict_water_siting());
        let mut map = Map::empty();
        assert!(map.install_environment(environment));
        let pattern = LanePatternBuilder {
            rail: true,
            ..Default::default()
        }
        .build();
        let (_, parent) = map
            .make_connection(ground(70.0, 100.0), ground(370.0, 100.0), None, &pattern)
            .unwrap();
        let from = MapProject {
            kind: parent.into(),
            pos: ground(220.0, 100.0).pos,
        };
        let to = ground(220.0, 200.0);
        let cost = |map: &Map| {
            let mut work = WaterTopologyWork::new();
            let initial = work.remaining;
            map.prepare_connection(from, to, None, &pattern, Some(&mut work))
                .unwrap();
            initial - work.remaining
        };
        let empty_cost = cost(&map);
        let shape = OBB::new(vec2(400.0, 350.0), Vec2::X, 4.0, 4.0);
        for _ in 0..LOTS {
            Lot::insert(&mut map, parent, shape, 0.0);
        }
        let added_cost = cost(&map) - empty_cost;
        assert!(added_cost >= 8 * LOTS, "reserved {added_cost} additional work units");
        let mut work = WaterTopologyWork::new();
        work.remaining = empty_cost + 7 * LOTS;
        assert!(matches!(
            map.prepare_connection(from, to, None, &pattern, Some(&mut work)),
            Err(ConnectionError::WorkLimit),
        ));
        assert_eq!(map.lots.len(), LOTS);

        let before = map.spatial_map.removal_scan_entries();
        map.try_connect(from, to, None, &pattern).unwrap();
        let scanned = map.spatial_map.removal_scan_entries() - before;
        assert!(scanned <= 4 * LOTS + 100, "scanned {scanned} entries");
        assert!(map.lots.is_empty());
    }

    #[test]
    fn p7_spatial_density_charges_raw_split_projection_without_wet_tiles() {
        let mut env = Environment::new(1, 1);
        env.set_sea_level(Some(-10)).unwrap();
        assert!(!env.strict_water_siting());
        let mut map = Map::empty();
        assert!(map.install_environment(env));
        let pattern = LanePatternBuilder {
            rail: true,
            ..Default::default()
        }
        .build();
        let (_, parent) = map
            .make_connection(ground(70.0, 100.0), ground(370.0, 100.0), None, &pattern)
            .unwrap();
        map.roads[parent].points = PolyLine3::new(
            (0..=512)
                .map(|i| Vec3::new(70.0 + 300.0 * (i as f32 / 512.0), 100.0, ROAD_Z_OFFSET))
                .collect(),
        );
        use common::saveload::{Bincode, Encoder};
        let mut map: Map = Bincode::decode(&Bincode::encode(&map).unwrap()).unwrap();
        let from = MapProject {
            kind: parent.into(),
            pos: ground(220.0, 100.0).pos,
        };
        let to = ground(220.0, 200.0);
        let cost = |map: &Map| {
            let mut work = WaterTopologyWork::new();
            let initial = work.remaining;
            map.prepare_connection(from, to, None, &pattern, Some(&mut work))
                .unwrap();
            initial - work.remaining
        };
        let baseline = cost(&map);
        let raw_points = map.roads[parent].points().len();
        let shape = OBB::new(vec2(400.0, 350.0), Vec2::X, 4.0, 4.0);
        for _ in 0..200 {
            Lot::insert(&mut map, parent, shape, 0.0);
        }
        let required_projection = 200 * raw_points.saturating_sub(1);
        assert!(cost(&map) >= baseline + required_projection);
        let mut work = WaterTopologyWork::new();
        work.remaining = baseline + required_projection - 1;
        assert!(matches!(
            map.prepare_connection(from, to, None, &pattern, Some(&mut work)),
            Err(ConnectionError::WorkLimit)
        ));
        assert_eq!(map.lots.len(), 200);
    }

    #[test]
    fn harden1_first_merge_reserves_split_child_frontage() {
        let mut map = Map::empty();
        assert!(map.install_environment(Environment::generate(5, 5, crate::MapPreset::Flat, 0, 0.0)));
        tiled(&mut map);
        let ground = |x: f32, y: f32| ground(x + 1024.0, y + 1024.0);
        let pattern = LanePatternBuilder::new().build();
        let parent = map
            .try_connect(ground(45.0, 150.0), ground(255.0, 150.0), None, &pattern)
            .unwrap()
            .road;
        let arm = map
            .try_connect(ground(150.0, 250.0), ground(150.0, 390.0), None, &pattern)
            .unwrap()
            .road;
        let from = MapProject { kind: parent.into(), pos: ground(150.0, 150.0).pos };
        let to = MapProject { kind: map.roads[arm].src.into(), pos: ground(150.0, 250.0).pos };
        let (_, _, prepared) = map.prepare_connection(from, to, None, &pattern, None).unwrap();
        let prepared = prepared.unwrap();
        let [first, second] = prepared.link_merges.unwrap().steps;
        assert!(first.is_none());
        let allowance = second.unwrap().lot_allowance;
        assert!(allowance >= 12, "{allowance}");
        assert!(map.try_connect(from, to, None, &pattern).unwrap().dst.is_none());
    }

    #[test]
    fn harden1_second_merge_reserves_first_merge_frontage() {
        let mut map = Map::empty();
        assert!(map.install_environment(Environment::generate(5, 5, crate::MapPreset::Flat, 0, 0.0)));
        tiled(&mut map);
        let ground = |x: f32, y: f32| ground(x + 1024.0, y + 1024.0);
        let pattern = LanePatternBuilder::new().build();
        let left = map
            .try_connect(ground(62.0, 250.0), ground(201.0, 250.0), None, &pattern)
            .unwrap()
            .road;
        let right = map
            .try_connect(ground(301.0, 250.0), ground(440.0, 250.0), None, &pattern)
            .unwrap()
            .road;
        let from = MapProject { kind: map.roads[left].dst.into(), pos: ground(201.0, 250.0).pos };
        let to = MapProject { kind: map.roads[right].src.into(), pos: ground(301.0, 250.0).pos };
        let (_, _, prepared) = map.prepare_connection(from, to, None, &pattern, None).unwrap();
        let prepared = prepared.unwrap();
        let [first, second] = prepared.link_merges.unwrap().steps.map(|step| step.unwrap().lot_allowance);
        assert!(second >= first + 10, "{first}, {second}");
        let connected = map.try_connect(from, to, None, &pattern).unwrap();
        assert!(connected.src.is_none() && connected.dst.is_none());
    }
}
