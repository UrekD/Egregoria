mod objects {
    mod building;
    mod intersection;
    mod lane;
    mod lot;
    mod parking;
    mod road;
    mod turn;

    pub use building::*;
    pub use intersection::*;
    pub use lane::*;
    pub use lot::*;
    pub use parking::*;
    pub use road::*;
    pub use turn::*;
}

pub use objects::*;

pub mod procgen {
    mod building;
    pub mod heightmap;
    mod presets;
    mod tiled_start;
    pub(crate) use tiled_start::commission_native_land;
    mod water;

    pub use building::*;
    pub use presets::*;
    pub use water::generate_waters;

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum PresetImportError {
        WaterConfigured,
    }

    pub fn load_parismap(map: &mut super::Map) -> Result<(), PresetImportError> {
        if map.needs_topology_preparation() {
            return Err(PresetImportError::WaterConfigured);
        }
        presets::load_parismap(map);
        Ok(())
    }

    pub fn load_testfield(
        map: &mut super::Map,
        pos: geom::Vec2,
        size: u32,
        spacing: f32,
    ) -> Result<(), PresetImportError> {
        if map.needs_topology_preparation() {
            return Err(PresetImportError::WaterConfigured);
        }
        presets::load_testfield(map, pos, size, spacing);
        Ok(())
    }
}

mod authored;
pub mod blocks;
mod change_detection;
pub mod districts;
mod electricity_cache;
mod height_override;
pub mod import;
pub mod infill;
pub(crate) mod land_frontage;
mod land_ownership;
mod land_site;
mod lane_scoring;
mod light_policy;
#[allow(clippy::module_inception)]
mod map;
mod indexed_astar;
mod pathfinding;
mod reachability;
mod removed_props;
pub mod road_edit;
mod serializing;
mod spatial_map;
pub mod building_parking;
pub mod special_placement;
pub mod terrain;
mod traffic_control;
mod traversable;
mod turn_policy;
pub(crate) mod tram_routes;
pub use tram_routes::{TramPreviewGraph, TramPreviewSearch};

mod water;
mod water_serde;
pub mod zonegrid;

// Use self or else it would be ambiguous with "pathfinding" crate
pub use self::pathfinding::*;
pub use authored::*;
pub use change_detection::*;
pub use electricity_cache::*;
pub use land_ownership::*;
pub(crate) use land_site::PreparedEffects;
pub(crate) use lane_scoring::lane_scoring_update;
pub use lane_scoring::{LaneScoringError, LaneScoringPilot};
pub use light_policy::*;
pub use map::*;
pub use removed_props::{
    RemovedProps, RemovedSet, MAX_BUILDINGS_WITH_REMOVED_PROPS, MAX_PROP_NAME_LEN,
    MAX_REMOVED_PER_BUILDING,
};
pub(crate) use pathpark::PreparedWalkingPath;
#[cfg(test)]
pub(crate) use pathpark::refuse_final_walking_leg;
pub use pathpark::{
    CurbAnchor, PathCrossings, PathEndpoint, RoadSide, WalkingPathAttachment, WalkingPathSummary,
};
pub use spatial_map::*;
pub use terrain::*;
pub use traffic_control::*;
pub use traversable::*;
pub use turn_policy::*;
pub use water::water_service::*;
pub use water::*;
pub use zonegrid::*;

pub use ::pathfinding as pathfinding_crate;

pub const CROSSWALK_WIDTH: f32 = 2.0;
pub const ROAD_Z_OFFSET: f32 = 0.3;
pub const MAX_SLOPE: f32 = 0.25; // 25% grade

/// Checks the scalar fields that the wire decoder validates for water edits.
/// WaterStroke and WaterBasin can only be constructed with checked geometry.
pub(crate) fn validate_water_edit_wire(edit: &WaterEdit) -> Result<(), WaterEditError> {
    let (level, depth) = match *edit {
        WaterEdit::SetSeaLevel { level_dm } => (level_dm, None),
        WaterEdit::CarveRiver {
            width_m,
            depth_m,
            level_dm,
            ..
        } => {
            if !water::valid_river_width(width_m) {
                return Err(WaterEditError::InvalidInput);
            }
            (level_dm, Some(depth_m))
        }
        WaterEdit::FillLake {
            level_dm, depth_m, ..
        } => (Some(level_dm), Some(depth_m)),
        WaterEdit::RemoveFreshWater { .. } => return Ok(()),
    };
    if depth.is_some_and(|depth| !water::valid_water_depth(f64::from(depth))) {
        return Err(WaterEditError::InvalidInput);
    }
    if let Some(level) = level {
        water::packed_bed_limit(level, water::MIN_DEPTH)?;
    }
    Ok(())
}

pub(crate) fn validate_loaded_land(sim: &crate::Simulation) -> Result<(), String> {
    land_ownership::validate_loaded_land(sim)?;
    sim.map()
        .validate_commissioned_reserves(sim.read::<crate::SimulationOptions>().land_recipe)
        .map_err(|error| format!("Invalid commissioned land: {error:?}"))
}

mod pathpark {
    use super::{
        road_edit::{stamp, RoadEditStamp},
        ConnectionEndpoint, ConnectionError, Intersection, IntersectionID, JunctionRules, LaneID,
        Map, PreparedTopologyEdit, ProjectFilter, ProjectKind, Road, RoadID, RoadSplitPreview,
        SmallRoadPreset, TurnID, WaterEditError, WaterTopologyWork, ROAD_Z_OFFSET,
    };
    use geom::{vec2, PolyLine3, Segment, Vec2, Vec3};
    use serde::{Deserialize, Serialize};
    use std::collections::{BTreeMap, BTreeSet};

    #[cfg(test)]
    thread_local! {
        static REFUSE_FINAL_LEG: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    }

    #[cfg(test)]
    pub(crate) fn refuse_final_walking_leg<T>(apply: impl FnOnce() -> T) -> T {
        struct Reset;
        impl Drop for Reset {
            fn drop(&mut self) {
                REFUSE_FINAL_LEG.set(false);
            }
        }
        assert!(!REFUSE_FINAL_LEG.replace(true));
        let _reset = Reset;
        apply()
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
    pub enum RoadSide {
        Left,
        Right,
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
    pub struct CurbAnchor {
        pub road: RoadID,
        pub side: RoadSide,
        pub station_cm: u32,
        pub expected: RoadEditStamp,
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
    pub enum PathEndpoint {
        Ground {
            point_cm: [i32; 2],
            expected: u64,
        },
        Path {
            road: RoadID,
            station_cm: u32,
            expected: RoadEditStamp,
        },
        Sidewalk(CurbAnchor),
        PathEnd {
            road: RoadID,
            joint: IntersectionID,
            expected: RoadEditStamp,
        },
        /// A junction of carriageways: the footpath joins the sidewalks around it.
        Junction {
            joint: IntersectionID,
            expected: u64,
        },
    }

    impl PathEndpoint {
        pub fn road(self) -> Option<RoadID> {
            match self {
                Self::Ground { .. } => None,
                Self::Junction { .. } => None,
                Self::Path { road, .. }
                | Self::PathEnd { road, .. }
                | Self::Sidewalk(CurbAnchor { road, .. }) => Some(road),
            }
        }
    }

    /// A footpath, or the stretches of one that crosses carriageways at `mids`.
    #[derive(Clone)]
    pub(crate) struct PreparedWalkingPath {
        legs: Vec<PathLeg>,
        summary: WalkingPathSummary,
        rules: Vec<SplitRules>,
    }

    #[derive(Clone)]
    struct PathLeg {
        from: ConnectionEndpoint,
        to: ConnectionEndpoint,
        elbow: Option<Vec2>,
        topology: PreparedTopologyEdit,
    }

    /// What a committed footpath built.
    pub(crate) struct WalkingConnection {
        pub(crate) road: RoadID,
        pub(crate) junctions: Vec<IntersectionID>,
        pub(crate) split_lanes: BTreeMap<LaneID, (PolyLine3, [LaneID; 2])>,
    }

    /// The roads a footpath crosses, in the order it meets them, and the footpath cut into the
    /// stretches between them.
    struct PathCrossing {
        mids: Vec<ConnectionEndpoint>,
        profiles: Vec<PolyLine3>,
    }

    /// Where a footpath crosses carriageways: each road with the point on its centreline, in the
    /// order the footpath meets them, and the deck of each stretch between them.
    pub struct PathCrossings {
        pub roads: Vec<(RoadID, Vec2)>,
        pub legs: Vec<PolyLine3>,
    }

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub enum WalkingPathAttachment {
        Ground,
        PathSplit {
            road: RoadID,
            station_cm: u32,
        },
        Curb {
            road: RoadID,
            side: RoadSide,
            station_cm: u32,
        },
        PathEnd {
            road: RoadID,
            joint: IntersectionID,
        },
        Junction {
            joint: IntersectionID,
        },
    }

    impl From<PathEndpoint> for WalkingPathAttachment {
        fn from(endpoint: PathEndpoint) -> Self {
            match endpoint {
                PathEndpoint::Ground { .. } => Self::Ground,
                PathEndpoint::Path {
                    road, station_cm, ..
                } => Self::PathSplit { road, station_cm },
                PathEndpoint::Sidewalk(CurbAnchor {
                    road,
                    side,
                    station_cm,
                    ..
                }) => Self::Curb {
                    road,
                    side,
                    station_cm,
                },
                PathEndpoint::PathEnd { road, joint, .. } => Self::PathEnd { road, joint },
                PathEndpoint::Junction { joint, .. } => Self::Junction { joint },
            }
        }
    }

    #[derive(Clone, Debug)]
    pub struct WalkingPathSummary {
        /// Physical through crossings, in travel order.
        pub crossings: Vec<RoadSplitPreview>,
        /// All physical splits, including endpoint attachments, in travel order.
        pub splits: Vec<RoadSplitPreview>,
        pub endpoints: [(WalkingPathAttachment, Vec3); 2],
    }

    impl WalkingPathSummary {
        fn new(
            map: &Map,
            endpoints: [(PathEndpoint, Vec3); 2],
            crossings: Vec<RoadSplitPreview>,
        ) -> Self {
            let endpoint_split = |(endpoint, position)| match endpoint {
                PathEndpoint::Path { road, .. }
                | PathEndpoint::Sidewalk(CurbAnchor { road, .. }) => {
                    Some(RoadSplitPreview { road, position })
                }
                _ => None,
            };
            let splits = endpoint_split(endpoints[0])
                .into_iter()
                .chain(crossings.iter().copied())
                .chain(endpoint_split(endpoints[1]))
                .collect();
            Self {
                crossings,
                splits,
                endpoints: endpoints.map(|(endpoint, position)| {
                    let position = map.walking_path_marker(endpoint, position);
                    (endpoint.into(), position)
                }),
            }
        }
    }

    #[derive(Clone, PartialEq, Eq)]
    enum PathConflict {
        Clear,
        Crosses(Vec<RoadID>),
        Overlap,
    }

    /// The least angle, as the sine of it, at which a footpath may cross a carriageway.
    const MIN_CROSSING_SINE: f32 = 0.5;

    /// The most carriageways one footpath may cross: a dual carriageway and a bit more.
    const MAX_PATH_CROSSINGS: usize = 3;

    #[derive(Clone)]
    struct SplitRules {
        road: RoadID,
        joint: IntersectionID,
        child: usize,
        lanes: Vec<LaneID>,
        rules: JunctionRules,
    }

    impl Map {
        pub fn pick_path_ground(&self, x_cm: i32, y_cm: i32) -> Option<PathEndpoint> {
            let point_cm = [x_cm, y_cm];
            let (_, expected) = self.path_ground(point_cm)?;
            Some(PathEndpoint::Ground { point_cm, expected })
        }

        fn path_ground(&self, point_cm: [i32; 2]) -> Option<(Vec3, u64)> {
            let xy = point_at(point_cm);
            let env = self.environment();
            if !env.bounds().contains(xy) || env.is_water(xy) {
                return None;
            }
            let z = super::profile_height(env, xy)?;
            Some((
                xy.z(z),
                common::hash_u64((z.to_bits(), env.water_revision())),
            ))
        }

        pub fn pick_curb(&self, road: RoadID, side: RoadSide, station_cm: u32) -> Option<CurbAnchor> {
            let r = self.get(road)?;
            r.sidewalk_on(side)?;
            self.path_station(r, station_cm)?;
            Some(CurbAnchor {
                road,
                side,
                station_cm,
                expected: stamp(self, r, &[]).ok()?,
            })
        }

        /// Whether a driveway pad lies on land the city may build on. The
        /// land and spatial-cell work is charged to `work`; a pad that runs it
        /// out is denied with `LandDenial::WorkLimit`.
        pub(crate) fn authorize_driveway_pad(
            &self,
            points: &[Vec2],
            work: &mut usize,
        ) -> Result<(), super::LandDenial> {
            self.authorize_surface_footprint(points, work)
        }

        pub fn pick_path_sidewalk(
            &self,
            road: RoadID,
            side: RoadSide,
            station_cm: u32,
        ) -> Option<PathEndpoint> {
            if !motor_curb(self.get(road)?) {
                return None;
            }
            self.pick_curb(road, side, station_cm)
                .map(PathEndpoint::Sidewalk)
        }

        pub fn pick_path_road(&self, road: RoadID, station_cm: u32) -> Option<PathEndpoint> {
            let r = self.get(road)?;
            if !r.is_walking_path() {
                return None;
            }
            self.path_station(r, station_cm)?;
            Some(PathEndpoint::Path {
                road,
                station_cm,
                expected: stamp(self, r, &[]).ok()?,
            })
        }

        /// Station of the point of `road` nearest to `near`, in the units of `CurbAnchor`.
        pub(crate) fn road_station_cm(road: &Road, near: Vec2) -> Option<u32> {
            let points = road.points();
            let (center, end) = points.project_segment_2d(near);
            let start = end.checked_sub(1)?;
            let station = points
                .segments()
                .take(start)
                .map(|s| s.src.distance(s.dst))
                .sum::<f32>()
                + points[start].distance(center);
            Some((station * 100.0).round() as u32)
        }

        // Stations are measured on the full canonical profile. Keep the join clear
        // of endpoint interfaces so the split cannot inherit a different deck.
        pub(crate) fn path_station(&self, road: &Road, station_cm: u32) -> Option<(Vec3, usize)> {
            if road.elevated_span() || road.points().len() > 1024 || road.n_lanes() > 32 {
                return None;
            }
            let mut offset = station_cm as f32 * 0.01;
            let margin = road.width.max(3.0);
            if offset < road.interface_from(road.src) + margin
                || offset > road.length() - road.interface_from(road.dst) - margin
            {
                return None;
            }
            for (index, &[a, b]) in road.points().array_windows::<2>().enumerate() {
                let length = a.distance(b);
                if length > 0.0 && offset <= length {
                    let point = a + (b - a) * (offset / length);
                    let ground = super::profile_height(self.environment(), point.xy())?;
                    if self.environment().is_water(point.xy())
                        || (point.z - ROAD_Z_OFFSET - ground).abs() > 0.35
                    {
                        return None;
                    }
                    return Some((point, index + 1));
                }
                offset -= length;
            }
            None
        }

        pub fn pick_path_attachment(
            &self,
            kind: ProjectKind,
            pointer: Vec3,
        ) -> Option<PathEndpoint> {
            match kind {
                ProjectKind::Road(id) => {
                    let road = self.get(id)?;
                    let points = road.points();
                    let (center, end) = points.project_segment_2d(pointer.xy());
                    let start = end.checked_sub(1)?;
                    let forward = (points[end] - points[start]).xy().try_normalize()?;
                    let station = points
                        .segments()
                        .take(start)
                        .map(|s| s.src.distance(s.dst))
                        .sum::<f32>()
                        + points[start].distance(center);
                    let station = (station * 100.0).round() as u32;
                    let attachment = if road.is_walking_path() {
                        self.pick_path_road(id, station)
                    } else if motor_curb(road) {
                        let side = if forward.perpendicular().dot(pointer.xy() - center.xy()) > 0.0
                        {
                            RoadSide::Right
                        } else {
                            RoadSide::Left
                        };
                        self.pick_path_sidewalk(id, side, station)
                    } else {
                        None
                    };
                    attachment.or_else(|| {
                        // The deck picker can report the road even over its end cap.
                        let offset = station as f32 * 0.01;
                        let (joint, distance) = if offset <= road.length() * 0.5 {
                            (road.src, offset)
                        } else {
                            (road.dst, road.length() - offset)
                        };
                        if distance > road.interface_from(joint) + road.width.max(3.0) {
                            return None;
                        }
                        self.pick_path_end(id, joint)
                            .or_else(|| self.pick_path_junction(joint))
                    })
                }
                ProjectKind::Intersection(joint) => {
                    let id = self.get(joint)?.roads.first().copied()?;
                    self.pick_path_end(id, joint)
                        .or_else(|| self.pick_path_junction(joint))
                }
                _ => None,
            }
        }

        /// A junction or road end a footpath may end at: an ordinary one, with a sidewalk
        /// around it and no movement rules, ring or rail to disturb. A dead-end road keeps
        /// its road-end attachment (the base contract from 6a59a81a), so a single motor arm
        /// stays eligible; p11-d's stricter two-arm rule predates that test on this line.
        pub fn pick_path_junction(&self, joint: IntersectionID) -> Option<PathEndpoint> {
            let junction = self.get(joint)?;
            if !self.path_junction_eligible(junction) {
                return None;
            }
            Some(PathEndpoint::Junction {
                joint,
                expected: self.path_junction_stamp(junction)?,
            })
        }

        fn path_junction_eligible(&self, junction: &Intersection) -> bool {
            if junction.roads.len() > 8
                || junction.is_roundabout()
                || self.junction_rules(junction.id).is_some()
            {
                return false;
            }
            let mut motor = 0;
            for &id in &junction.roads {
                let Some(road) = self.get(id) else {
                    return false;
                };
                if road.is_walking_path() && !road.elevated_span() {
                    continue;
                }
                if !motor_curb(road) {
                    return false;
                }
                motor += 1;
            }
            motor >= 1
        }

        fn path_junction_stamp(&self, junction: &Intersection) -> Option<u64> {
            let joint = junction.id;
            let mut arms = Vec::with_capacity(junction.roads.len());
            for &id in &junction.roads {
                let road = self.get(id)?;
                let points = road.interfaced_points();
                let (mouth, grade) = if road.src == joint {
                    (points.first(), points.first_dir())
                } else {
                    (points.last(), points.last_dir().map(|dir| -dir))
                };
                let direction = road.dir_from(joint);
                let mut lanes = Vec::with_capacity(road.n_lanes());
                for (id, kind) in road.lanes_iter() {
                    let lane = self.get(id)?;
                    let direction = lane.orientation_from(joint);
                    lanes.push((
                        id,
                        kind as u8,
                        lane.src,
                        lane.dst,
                        xyz_bits(lane.get_inter_node_pos(joint)),
                        (direction.x.to_bits(), direction.y.to_bits()),
                    ));
                }
                arms.push(common::hash_u64((
                    id,
                    road.width.to_bits(),
                    road.elevated_span(),
                    road.interface_from(joint).to_bits(),
                    xyz_bits(mouth),
                    grade.map(xyz_bits),
                    (direction.x.to_bits(), direction.y.to_bits()),
                    [
                        road.sidewalk_on(RoadSide::Left),
                        road.sidewalk_on(RoadSide::Right),
                    ],
                    lanes,
                )));
            }
            Some(common::hash_u64((
                joint,
                xyz_bits(junction.pos),
                junction.radius.to_bits(),
                junction.turn_policy.back_turns,
                junction.turn_policy.left_turns,
                junction.turn_policy.crosswalks,
                arms,
            )))
        }

        fn pick_path_end(&self, road: RoadID, joint: IntersectionID) -> Option<PathEndpoint> {
            let segment = self.get(road)?;
            let end = self.get(joint)?;
            if ![segment.src, segment.dst].contains(&joint)
                || segment.elevated_span()
                || !segment.is_walking_path()
                || !end
                    .roads
                    .iter()
                    .all(|&id| self.roads()[id].is_walking_path())
            {
                return None;
            }
            Some(PathEndpoint::PathEnd {
                road,
                joint,
                expected: stamp(self, segment, &[]).ok()?,
            })
        }

        pub fn path_endpoint_position(&self, endpoint: PathEndpoint) -> Option<Vec3> {
            Some(self.resolve_path_endpoint(endpoint).ok()?.pos)
        }

        /// The sidewalk marker and typed attachment share the sidewalk centre.
        pub fn walking_path_marker(&self, endpoint: PathEndpoint, position: Vec3) -> Vec3 {
            if let PathEndpoint::Sidewalk(anchor) = endpoint {
                if let Some((edge, outward)) = super::building_parking::curb_edge(self, anchor) {
                    return edge - outward.z0() * (super::LaneKind::Walking.width() * 0.5);
                }
            }
            position
        }

        fn resolve_path_endpoint(
            &self,
            endpoint: PathEndpoint,
        ) -> Result<ConnectionEndpoint, ConnectionError> {
            let (id, station, expected, side) = match endpoint {
                PathEndpoint::Ground { point_cm, expected } => {
                    let (pos, stamp) = self
                        .path_ground(point_cm)
                        .ok_or(ConnectionError::InvalidEndpoint)?;
                    if stamp != expected {
                        return Err(ConnectionError::Stale);
                    }
                    return Ok(ConnectionEndpoint {
                        pos,
                        kind: ProjectKind::Ground,
                        split_point: None,
                    });
                }
                PathEndpoint::Path {
                    road,
                    station_cm,
                    expected,
                } => (road, station_cm, expected, None),
                PathEndpoint::Sidewalk(at) => (at.road, at.station_cm, at.expected, Some(at.side)),
                PathEndpoint::PathEnd { road, joint, .. } => {
                    if self.pick_path_end(road, joint) != Some(endpoint) {
                        return Err(ConnectionError::Stale);
                    }
                    return Ok(ConnectionEndpoint {
                        pos: self.get(joint).ok_or(ConnectionError::Stale)?.pos,
                        kind: ProjectKind::Intersection(joint),
                        split_point: None,
                    });
                }
                PathEndpoint::Junction { joint, expected } => {
                    let junction = self.get(joint).ok_or(ConnectionError::Stale)?;
                    if !self.path_junction_eligible(junction) {
                        return Err(ConnectionError::InvalidEndpoint);
                    }
                    if self.path_junction_stamp(junction) != Some(expected) {
                        // Recordings from before the enriched stamp share the current
                        // producer identity; their stamps are the legacy hash.
                        let legacy = common::hash_u64((
                            joint,
                            junction.pos.x.to_bits(),
                            junction.pos.y.to_bits(),
                            junction.pos.z.to_bits(),
                            &junction.roads,
                        ));
                        if expected != legacy {
                            return Err(ConnectionError::Stale);
                        }
                    }
                    return Ok(ConnectionEndpoint {
                        pos: junction.pos,
                        kind: ProjectKind::Intersection(joint),
                        split_point: None,
                    });
                }
            };
            let road = self.get(id).ok_or(ConnectionError::Stale)?;
            let (mut point, segment) = self
                .path_station(road, station)
                .ok_or(ConnectionError::InvalidEndpoint)?;
            if stamp(self, road, &[]).ok() != Some(expected) {
                return Err(ConnectionError::Stale);
            }
            match side {
                None if road.is_walking_path() => (),
                Some(side) if motor_curb(road) && road.sidewalk_on(side).is_some() => (),
                _ => return Err(ConnectionError::InvalidEndpoint),
            }
            point.z = road.split_surface_height(point, self.environment());
            Ok(ConnectionEndpoint {
                pos: point - Vec3::z(ROAD_Z_OFFSET),
                kind: ProjectKind::Road(id),
                split_point: Some((point, segment)),
            })
        }

        pub(crate) fn prepare_walking_path(
            &self,
            from: PathEndpoint,
            to: PathEndpoint,
            control: Option<[i32; 2]>,
            admission: &crate::transportation::junction_admission::JunctionAdmission,
            work: &mut WaterTopologyWork,
        ) -> Result<PreparedWalkingPath, ConnectionError> {
            let prepared = self.prepare_walking_path_geometry(from, to, control, work)?;
            for joint in prepared.affected_junctions(self, &mut work.remaining)? {
                let claims = admission.junction_crossing_count(joint);
                super::spend_water_work(&mut work.remaining, claims)?;
                if claims != 0 {
                    return Err(ConnectionError::Stale);
                }
            }
            Ok(prepared)
        }

        /// Stages the entire geometry. The caller must validate live use and
        /// access effects before installing the result.
        pub(crate) fn prepare_walking_path_geometry(
            &self,
            start: PathEndpoint,
            end: PathEndpoint,
            control: Option<[i32; 2]>,
            work: &mut WaterTopologyWork,
        ) -> Result<PreparedWalkingPath, ConnectionError> {
            for endpoint in [start, end] {
                if let Some(id) = endpoint.road() {
                    let road = self.get(id).ok_or(ConnectionError::Stale)?;
                    super::spend_water_work(
                        &mut work.remaining,
                        road.points().len() + road.interfaced_points().len() + road.n_lanes(),
                    )?;
                } else if let PathEndpoint::Junction { joint, .. } = endpoint {
                    let junction = self.get(joint).ok_or(ConnectionError::Stale)?;
                    if junction.roads.len() <= 8 {
                        for &id in &junction.roads {
                            let road = self.get(id).ok_or(ConnectionError::Stale)?;
                            super::spend_water_work(&mut work.remaining, 1 + road.n_lanes())?;
                        }
                    }
                }
            }
            let (from, to) = (
                self.resolve_path_endpoint(start)?,
                self.resolve_path_endpoint(end)?,
            );
            let sides = [start, end].map(|endpoint| match endpoint {
                PathEndpoint::Sidewalk(anchor) => Some(anchor.side),
                _ => None,
            });
            let elbow = control.map(point_at);
            let pattern = SmallRoadPreset::WalkingPath.lane_pattern();
            if !Self::can_connect(from, to, elbow, &pattern) {
                return Err(ConnectionError::InvalidEndpoint);
            }
            let crossing = self.path_crossing(
                from,
                to,
                elbow,
                work.legacy_walking_clearance,
                &mut work.remaining,
            )?;
            let mids = crossing
                .as_ref()
                .map_or(&[][..], |crossing| crossing.mids.as_slice());
            let summary = WalkingPathSummary::new(
                self,
                [(start, from.pos), (end, to.pos)],
                mids
                    .iter()
                    .map(|mid| {
                        let ProjectKind::Road(road) = mid.kind else {
                            unreachable!("a through crossing splits a road");
                        };
                        RoadSplitPreview {
                            road,
                            position: mid.pos,
                        }
                    })
                    .collect(),
            );

            let mut rules = Vec::new();
            for endpoint in std::iter::once(from)
                .chain(mids.iter().copied())
                .chain(std::iter::once(to))
            {
                if let ProjectKind::Road(id) = endpoint.kind {
                    let road = &self.roads()[id];
                    for (child, joint) in [road.src, road.dst].into_iter().enumerate() {
                        if let Some(existing) = self.junction_rules(joint) {
                            rules.push(SplitRules {
                                road: road.id,
                                joint,
                                child,
                                lanes: road.lanes_iter().map(|(lane, _)| lane).collect(),
                                rules: existing.clone(),
                            });
                        }
                    }
                }
            }

            if let Some(PathCrossing { mids, profiles }) = crossing {
                let crossed = self.prepare_resolved_crossing(from, &mids, to, profiles, work)?;
                let endpoints: Vec<_> = std::iter::once(from)
                    .chain(mids.iter().copied())
                    .chain(std::iter::once(to))
                    .collect();
                let mut legs = Vec::with_capacity(crossed.legs.len());
                for (index, topology) in crossed.legs.into_iter().enumerate() {
                    let (start, end) = (endpoints[index], endpoints[index + 1]);
                    if self.walking_path_overlaps_road(
                        &topology.preview.deck,
                        start,
                        end,
                        work.legacy_walking_clearance,
                        &mut work.remaining,
                    )? {
                        return Err(ConnectionError::PathOverlapsRoad);
                    }
                    // Only the first stretch starts at a curb of the road it attaches to, and
                    // only the last one ends at one.
                    let attached = [
                        if index == 0 { sides[0] } else { None },
                        if index + 2 == endpoints.len() { sides[1] } else { None },
                    ];
                    if topology.walking.as_ref().map(|walking| walking.sides) != Some(attached) {
                        return Err(ConnectionError::InvalidEndpoint);
                    }
                    legs.push(PathLeg {
                        from: start,
                        to: end,
                        elbow: None,
                        topology,
                    });
                }
                return Ok(PreparedWalkingPath {
                    legs,
                    summary,
                    rules,
                });
            }

            let (samples, topology) =
                self.prepare_resolved_connection_inner(from, to, elbow, &pattern, false, work)?;
            work.spend_profile_samples(samples);
            let topology = topology.expect("WATER stages a walking path");
            if self.walking_path_overlaps_road(
                &topology.preview.deck,
                from,
                to,
                work.legacy_walking_clearance,
                &mut work.remaining,
            )? {
                return Err(ConnectionError::PathOverlapsRoad);
            }
            if topology.walking.as_ref().map(|edit| edit.sides) != Some(sides) {
                return Err(ConnectionError::InvalidEndpoint);
            }
            Ok(PreparedWalkingPath {
                legs: vec![PathLeg {
                    from,
                    to,
                    elbow,
                    topology,
                }],
                summary,
                rules,
            })
        }

        /// The carriageways a footpath between two endpoints crosses, and the footpath cut at
        /// them. `remaining` is charged for all of the work, which starts after the bounds and
        /// length of the footpath are checked.
        pub fn path_crossings(
            &self,
            from: PathEndpoint,
            to: PathEndpoint,
            control: Option<[i32; 2]>,
            remaining: &mut usize,
        ) -> Result<Option<PathCrossings>, ConnectionError> {
            let from = self.resolve_path_endpoint(from)?;
            let to = self.resolve_path_endpoint(to)?;
            let elbow = control.map(point_at);
            if !Self::can_connect(from, to, elbow, &SmallRoadPreset::WalkingPath.lane_pattern()) {
                return Err(ConnectionError::InvalidEndpoint);
            }
            Ok(self
                .path_crossing(from, to, elbow, false, remaining)?
                .map(|crossing| PathCrossings {
                    roads: crossing
                        .mids
                        .iter()
                        .filter_map(|mid| match mid.kind {
                            ProjectKind::Road(road) => Some((road, mid.pos.xy())),
                            _ => None,
                        })
                        .collect(),
                    legs: crossing.profiles,
                }))
        }

        /// The carriageways the straight or curved footpath from `from` to `to` has to cross,
        /// with the footpath cut where it meets each one's centreline. `None` for a footpath that
        /// touches no road beyond the ones it attaches to.
        fn path_crossing(
            &self,
            from: ConnectionEndpoint,
            to: ConnectionEndpoint,
            elbow: Option<Vec2>,
            legacy_walking_clearance: bool,
            work: &mut usize,
        ) -> Result<Option<PathCrossing>, ConnectionError> {
            // Nothing is sampled before the footpath is known to lie on the map and to be of a
            // length the work budget can pay for.
            let bounds = self.environment().bounds();
            if ![from.pos.xy(), to.pos.xy()]
                .into_iter()
                .chain(elbow)
                .all(|point| bounds.contains(point))
            {
                return Err(ConnectionError::OutOfBounds);
            }
            let length = super::connection_profile_length_bound(from.pos.xy(), to.pos.xy(), elbow);
            if !length.is_finite() || length > 65_536.0 {
                return Err(ConnectionError::WorkLimit);
            }
            // The profile, the conflict samples and their queries, the meeting points.
            let samples = super::profile_sample_bound(length);
            super::spend_water_work(work, samples.saturating_mul(12))?;
            let (profile, error) = Road::generate_points_with_span(
                from.pos,
                to.pos,
                super::segment(from.pos, to.pos, elbow),
                false,
                self.environment(),
                false,
            );
            if error.is_some() {
                return Ok(None);
            }
            let crossed = match self.walking_path_conflict(
                &profile,
                from,
                to,
                legacy_walking_clearance,
                work,
            )? {
                PathConflict::Clear => return Ok(None),
                PathConflict::Overlap => return Err(ConnectionError::PathOverlapsRoad),
                PathConflict::Crosses(roads) => roads,
            };
            // Where the footpath meets each carriageway's centreline: exactly once.
            let mut meets = Vec::with_capacity(crossed.len());
            for id in crossed {
                let road = self.get(id).ok_or(ConnectionError::Stale)?;
                if !motor_curb(road)
                    || [RoadSide::Left, RoadSide::Right]
                        .into_iter()
                        .any(|side| road.sidewalk_on(side).is_none())
                {
                    return Err(ConnectionError::PathOverlapsRoad);
                }
                super::spend_water_work(
                    work,
                    profile.len().saturating_mul(road.points().len()),
                )?;
                let mut found: Vec<(usize, Vec2)> = Vec::new();
                for (index, pair) in profile.as_slice().windows(2).enumerate() {
                    let walk = Segment::new(pair[0].xy(), pair[1].xy());
                    for carriageway in road.points().as_slice().windows(2) {
                        let line = Segment::new(carriageway[0].xy(), carriageway[1].xy());
                        if let Some(point) = walk.intersection_point(&line) {
                            if found.iter().all(|&(_, other)| other.distance(point) > 0.5) {
                                found.push((index, point));
                                if found.len() > 1 {
                                    return Err(ConnectionError::PathOverlapsRoad);
                                }
                            }
                        }
                    }
                }
                let [(index, meet)] = found.as_slice() else {
                    return Err(ConnectionError::PathOverlapsRoad);
                };
                meets.push((*index, *meet, id));
            }
            meets.sort_by(|a, b| {
                let along = |&(index, meet, _): &(usize, Vec2, RoadID)| {
                    profile[index].xy().distance2(meet)
                };
                a.0.cmp(&b.0).then(along(a).total_cmp(&along(b)))
            });

            let all = profile.as_slice();
            let mut mids = Vec::with_capacity(meets.len());
            let mut cuts = Vec::with_capacity(meets.len());
            for (index, meet, id) in meets {
                let road = self.get(id).ok_or(ConnectionError::Stale)?;
                let walk = (all[index + 1] - all[index]).xy().try_normalize();
                let station =
                    Self::road_station_cm(road, meet).ok_or(ConnectionError::InvalidEndpoint)?;
                let (mut point, segment) = self
                    .path_station(road, station)
                    .ok_or(ConnectionError::InvalidEndpoint)?;
                let direction = (road.points()[segment] - road.points()[segment - 1])
                    .xy()
                    .try_normalize();
                let sine = walk
                    .zip(direction)
                    .map_or(0.0, |(walk, road)| walk.perp_dot(road).abs());
                if sine < MIN_CROSSING_SINE {
                    return Err(ConnectionError::InvalidEndpoint);
                }
                point.z = road.split_surface_height(point, self.environment());
                mids.push(ConnectionEndpoint {
                    pos: point - Vec3::z(ROAD_Z_OFFSET),
                    kind: ProjectKind::Road(id),
                    split_point: Some((point, segment)),
                });
                cuts.push((index, point));
            }
            let mut profiles = Vec::with_capacity(cuts.len() + 1);
            let mut points: Vec<Vec3> = Vec::new();
            // The first profile point that is not yet part of a stretch.
            let mut next = 0;
            for (index, point) in cuts {
                if next <= index {
                    points.extend_from_slice(&all[next..=index]);
                }
                points.push(point);
                profiles.push(std::mem::replace(&mut points, vec![point]));
                next = next.max(index + 1);
            }
            points.extend_from_slice(&all[next..]);
            profiles.push(points);
            let profiles: Vec<PolyLine3> = profiles
                .into_iter()
                .map(|mut points| {
                    points.dedup_by(|a, b| a.xy().distance(b.xy()) < 0.05);
                    PolyLine3::new(points)
                })
                .collect();
            if profiles
                .iter()
                .any(|stretch| stretch.len() < 2 || stretch.length() < 3.0)
            {
                return Err(ConnectionError::InvalidEndpoint);
            }
            Ok(Some(PathCrossing { mids, profiles }))
        }

        /// A footpath may start or end on a road it attaches to and must leave that footprint
        /// at once; anywhere else it may not touch a carriageway, junction or other path.
        fn walking_path_overlaps_road(
            &self,
            deck: &PolyLine3,
            from: ConnectionEndpoint,
            to: ConnectionEndpoint,
            legacy_walking_clearance: bool,
            work: &mut usize,
        ) -> Result<bool, ConnectionError> {
            Ok(
                self.walking_path_conflict(deck, from, to, legacy_walking_clearance, work)?
                    != PathConflict::Clear,
            )
        }

        /// How a footpath deck meets the roads it does not attach to: not at all, across
        /// a few carriageways, or in any other way.
        fn walking_path_conflict(
            &self,
            deck: &PolyLine3,
            from: ConnectionEndpoint,
            to: ConnectionEndpoint,
            legacy_walking_clearance: bool,
            work: &mut usize,
        ) -> Result<PathConflict, ConnectionError> {
            const STEP: f32 = 0.5;
            const HALF_WIDTH: f32 = 0.7;
            let length = deck.length();
            if !length.is_finite() || length > 65_536.0 {
                return Err(ConnectionError::WorkLimit);
            }
            let count = (length / STEP).ceil() as usize;
            // Each sample is a spatial query of its own, paid for by what it scans before it
            // runs: the work follows the map's density, not the sample count.
            let samples: Vec<Vec3> = deck
                .points_dirs_along((0..=count).map(|i| (i as f32 * STEP).min(length)))
                .map(|(point, _)| point)
                .collect();
            let mut hits: Vec<Vec<ProjectKind>> = Vec::with_capacity(samples.len());
            for point in &samples {
                self.spatial_map()
                    .reserve_circle_query(point.xy(), HALF_WIDTH, work)?;
                let mut contacts = Vec::new();
                for hit in self.spatial_map().query_around(
                    point.xy(),
                    HALF_WIDTH,
                    ProjectFilter::ROAD | ProjectFilter::INTER,
                ) {
                    match hit {
                        ProjectKind::Road(id) if self.roads()[id].elevated_span() => {
                            if legacy_walking_clearance {
                                continue;
                            }
                            let road = &self.roads()[id];
                            super::spend_water_work(work, road.points().len())?;
                            let reach = road.width * 0.5 + HALF_WIDTH;
                            // Use the ordinary road placement clearance of one metre
                            // vertically at contact. A low approach still occupies the path.
                            if road.points().segments().any(|span| {
                                let xy = geom::Segment::new(span.src.xy(), span.dst.xy());
                                let deck =
                                    span.src + (span.dst - span.src) * xy.project_t(point.xy());
                                point.xy().distance2(deck.xy()) <= reach * reach
                                    && (point.z - deck.z).abs() <= 1.0
                            }) {
                                contacts.push(hit);
                            }
                        }
                        ProjectKind::Intersection(id) if !legacy_walking_clearance => {
                            let joint = &self.intersections()[id];
                            let elevated = !joint.roads.is_empty()
                                && joint
                                    .roads
                                    .iter()
                                    .all(|road| self.roads()[*road].elevated_span());
                            if !elevated || (joint.pos.z + ROAD_Z_OFFSET - point.z).abs() <= 1.0 {
                                contacts.push(hit);
                            }
                        }
                        _ => contacts.push(hit),
                    }
                }
                hits.push(contacts);
            }
            let attached = |end: ConnectionEndpoint| -> (Vec<ProjectKind>, f32) {
                let roads = match end.kind {
                    ProjectKind::Road(id) => vec![id],
                    ProjectKind::Intersection(id) => self
                        .get(id)
                        .map_or_else(Vec::new, |junction| junction.roads.to_vec()),
                    _ => Vec::new(),
                };
                let width = roads
                    .iter()
                    .filter_map(|&id| self.get(id))
                    .fold(0.0_f32, |width, road| width.max(road.width));
                let mut kinds: Vec<_> = roads.into_iter().map(ProjectKind::Road).collect();
                if let ProjectKind::Intersection(_) = end.kind {
                    kinds.push(end.kind);
                }
                (kinds, width + 3.0)
            };
            // The number of leading samples that stay on what the end attaches to.
            let run =
                |kinds: &[ProjectKind], reach: f32, order: &mut dyn Iterator<Item = usize>| {
                    let mut run = 0;
                    for index in order {
                        if !hits[index].iter().any(|hit| kinds.contains(hit)) {
                            break;
                        }
                        run += 1;
                    }
                    (run, run as f32 * STEP <= reach)
                };
            let (from_kinds, from_reach) = attached(from);
            let (to_kinds, to_reach) = attached(to);
            let last = samples.len();
            let (from_run, from_fits) = run(&from_kinds, from_reach, &mut (0..last));
            let (to_run, to_fits) = run(&to_kinds, to_reach, &mut (0..last).rev());
            if !from_fits || !to_fits {
                return Ok(PathConflict::Overlap);
            }
            let mut foreign = Vec::new();
            for (index, hit) in hits.iter().enumerate() {
                for hit in hit {
                    let explained = (index < from_run && from_kinds.contains(hit))
                        || (index >= last - to_run && to_kinds.contains(hit));
                    if !explained && !foreign.contains(hit) {
                        foreign.push(*hit);
                    }
                }
            }
            if foreign.is_empty() {
                return Ok(PathConflict::Clear);
            }
            // Only whole carriageways, a few of them, are crossed; a junction is never.
            let roads: Vec<RoadID> = foreign
                .iter()
                .filter_map(|hit| match hit {
                    ProjectKind::Road(road) => Some(*road),
                    _ => None,
                })
                .collect();
            Ok(
                if roads.len() == foreign.len() && roads.len() <= MAX_PATH_CROSSINGS {
                    PathConflict::Crosses(roads)
                } else {
                    PathConflict::Overlap
                },
            )
        }

        pub(crate) fn commit_walking_path(
            &mut self,
            path: PreparedWalkingPath,
        ) -> Result<WalkingConnection, ConnectionError> {
            let mut original_lanes: BTreeMap<_, Vec<_>> = path
                .affected_projects()
                .filter_map(|kind| match kind {
                    ProjectKind::Road(id) => Some(id),
                    _ => None,
                })
                .collect::<BTreeSet<_>>()
                .into_iter()
                .map(|id| {
                    let lanes = self.roads()[id]
                        .lanes_iter()
                        .map(|(lane, _)| (lane, self.lanes()[lane].points.clone()))
                        .collect();
                    (id, lanes)
                })
                .collect();
            let PreparedWalkingPath {
                legs,
                summary,
                rules,
            } = path;
            let pattern = SmallRoadPreset::WalkingPath.lane_pattern();
            let mut approaches = Vec::new();
            let mut splits = Vec::new();
            let mut roads = Vec::new();
            let mut junctions = BTreeSet::new();
            // The junction the previous stretch of a crossing ended at.
            let mut crossing: Option<IntersectionID> = None;
            let count = legs.len();
            for (index, mut leg) in legs.into_iter().enumerate() {
                approaches.extend(std::mem::take(
                    &mut leg
                        .topology
                        .walking
                        .as_mut()
                        .expect("prepared walking topology")
                        .approaches,
                ));
                let from = match crossing {
                    None => leg.from,
                    Some(joint) => {
                        // The stretch before left the junction this one starts at.
                        leg.topology.rebase(self);
                        let junction = &self.intersections[joint];
                        ConnectionEndpoint {
                            pos: junction.pos,
                            kind: ProjectKind::Intersection(joint),
                            split_point: None,
                        }
                    }
                };
                let connected =
                    self.commit_prepared_connection(from, leg.to, leg.elbow, &pattern, Some(leg.topology));
                // Only the first stretch is checked against the map the preparation saw. The
                // others were staged with it in one graph and are rebased onto what it leaves, so
                // their commits cannot fail; a failure there would leave an uncharged partial edit.
                let connected = if index == 0 {
                    connected?
                } else {
                    connected.expect("a staged stretch commits after the one before it")
                };
                if index + 1 < count {
                    crossing = Some(connected.dst);
                }
                roads.push(connected.road);
                junctions.extend([connected.src, connected.dst]);
                splits.extend(connected.splits.into_iter().flatten());
            }
            debug_assert_eq!(roads.len(), summary.crossings.len() + 1);
            let child_road = |road, child: usize| {
                splits
                    .iter()
                    .find(|s| s.original == road)
                    .expect("prepared split committed")
                    .roads[child]
            };
            let mut touched = BTreeSet::new();
            for patch in approaches {
                let id = patch
                    .child
                    .map_or(patch.road, |child| child_road(patch.road, child));
                let road = &self.roads()[id];
                let (lane, _) = road
                    .lanes_iter()
                    .nth(patch.ordinal)
                    .expect("prepared lane ordinal");
                touched.extend([road.src, road.dst]);
                self.lanes[lane].points = patch.points;
                self.note_walking_road(id);
            }
            for joint in touched {
                let walking = self.walking_turns(joint);
                self.intersections[joint].update_turns(&self.lanes, &self.roads);
                let rules = self.junction_rules(joint).cloned();
                self.intersections[joint].apply_turn_mask(rules.as_ref());
                self.note_walking_turns(joint, walking);
            }
            // The prepared comparison has already verified the full movement set.
            // Translate both pieces together when two roads share a ruled junction.
            let mut translations = BTreeMap::new();
            for split in rules {
                let entry = translations
                    .entry(split.joint)
                    .or_insert_with(|| (split.rules, BTreeMap::new(), BTreeMap::new()));
                let child = child_road(split.road, split.child);
                entry.1.insert(split.road, child);
                entry.2.extend(
                    split
                        .lanes
                        .into_iter()
                        .zip(self.roads()[child].lanes_iter().map(|(id, _)| id)),
                );
            }
            for (joint, (rules, roads, lanes)) in translations {
                let lane = |id| lanes.get(&id).copied().unwrap_or(id);
                let rules = JunctionRules::new(
                    rules
                        .approaches()
                        .iter()
                        .map(|&(id, role)| (roads.get(&id).copied().unwrap_or(id), role))
                        .collect(),
                    rules
                        .forbidden()
                        .iter()
                        .map(|t| TurnID::new(joint, lane(t.src), lane(t.dst), t.bidirectional))
                        .collect(),
                )
                .expect("prepared lane correspondence is one-to-one");
                self.install_junction_rules(joint, rules);
            }
            self.check_invariants();
            let mut split_lanes = BTreeMap::new();
            for split in splits {
                let [left, right] = split.roads.map(|id| &self.roads()[id]);
                let children = left.lanes_iter().zip(right.lanes_iter());
                let previous = original_lanes.remove(&split.original).expect("prepared split lanes");
                for ((lane, points), ((left, _), (right, _))) in previous.into_iter().zip(children) {
                    split_lanes.insert(lane, (points, [left, right]));
                }
            }
            Ok(WalkingConnection {
                road: roads[0],
                junctions: junctions.into_iter().collect(),
                split_lanes,
            })
        }
    }

    impl PreparedWalkingPath {
        pub(crate) fn tram_effects(&self) -> &super::TramEditEffects {
            &self.legs[0].topology.tram_effects
        }

        pub(crate) fn summary(&self) -> &WalkingPathSummary {
            &self.summary
        }

        pub(crate) fn validate_install(&self, map: &Map) -> Result<(), ConnectionError> {
            for leg in &self.legs {
                if !leg.topology.matches(map) {
                    return Err(ConnectionError::Stale);
                }
                if leg.topology.walking.is_none() {
                    return Err(ConnectionError::InvalidEndpoint);
                }
            }
            #[cfg(test)]
            if self.legs.len() > 1 && REFUSE_FINAL_LEG.get() {
                return Err(ConnectionError::Stale);
            }
            Ok(())
        }

        pub(crate) fn access_legs(
            &self,
        ) -> impl Iterator<Item = (ConnectionEndpoint, ConnectionEndpoint, &PolyLine3)> {
            self.legs
                .iter()
                .map(|leg| (leg.from, leg.to, &leg.topology.preview.deck))
        }

        pub(crate) fn affected_projects(&self) -> impl Iterator<Item = ProjectKind> + '_ {
            std::iter::once(self.legs[0].from.kind).chain(self.legs.iter().map(|leg| leg.to.kind))
        }

        pub(crate) fn split_roads(&self) -> impl Iterator<Item = RoadID> + '_ {
            self.summary().splits.iter().map(|split| split.road)
        }

        /// Live junctions receiving a new path or a change of road and lane keys.
        /// The projection keeps the old lane mouths and turns at the opposite ends of retained arms.
        pub(crate) fn affected_junctions(
            &self,
            map: &Map,
            remaining: &mut usize,
        ) -> Result<BTreeSet<IntersectionID>, ConnectionError> {
            let mut joints = self
                .affected_projects()
                .filter_map(|kind| match kind {
                    ProjectKind::Intersection(joint) => Some(joint),
                    _ => None,
                })
                .collect::<BTreeSet<_>>();
            for id in self.split_roads() {
                super::spend_water_work(remaining, 1)?;
                let road = map.get(id).ok_or(ConnectionError::Stale)?;
                joints.extend([road.src, road.dst]);
            }
            super::spend_water_work(remaining, joints.len())?;
            Ok(joints)
        }

        /// The roads the path can split or retrim.
        pub(crate) fn reach(
            &self,
            map: &Map,
            remaining: &mut usize,
        ) -> Result<BTreeSet<RoadID>, WaterEditError> {
            let mut reach = BTreeSet::new();
            for leg in &self.legs {
                reach.extend(map.retrim_reach([leg.from, leg.to], remaining)?);
            }
            Ok(reach)
        }

        /// This path prepared on `map`, a copy of the one it was prepared on. The later
        /// stretches of a crossing are rebased by the commit, as they are on the live map.
        pub(crate) fn staged_on(&self, map: &Map) -> Self {
            Self {
                legs: self
                    .legs
                    .iter()
                    .map(|leg| PathLeg {
                        topology: leg.topology.staged_on(map),
                        ..leg.clone()
                    })
                    .collect(),
                ..self.clone()
            }
        }

        pub(crate) fn positions(&self) -> (Vec3, Vec3) {
            let (first, last) = (&self.legs[0], &self.legs[self.legs.len() - 1]);
            (first.from.pos, last.to.pos)
        }

        /// The length construction is paid by: the straight run of each stretch.
        pub(crate) fn priced_length(&self) -> f32 {
            self.legs
                .iter()
                .map(|leg| leg.from.pos.distance(leg.to.pos))
                .sum()
        }

        pub(crate) fn preview(self) -> super::RoadPreview {
            let mut legs = self.legs.into_iter();
            let mut preview = legs.next().expect("a footpath has a leg").topology.preview;
            let mut deck = preview.deck.into_vec();
            for leg in legs {
                let next = leg.topology.preview;
                let shared_end = deck.last() == Some(&next.deck.first());
                deck.extend(
                    next.deck
                        .into_vec()
                        .into_iter()
                        .skip(usize::from(shared_end)),
                );
                // The stretches of a crossing are staged together and share their junctions.
                for junction in next.junctions {
                    if !preview.junctions.contains(&junction) {
                        preview.junctions.push(junction);
                    }
                }
                preview.crosses_water |= next.crosses_water;
            }
            preview.deck = PolyLine3::new(deck);
            preview.topology.splits = self.summary.splits;
            preview
        }
    }

    fn motor_curb(road: &Road) -> bool {
        !road.elevated_span()
            && road.allows_motor_access()
            && !road.lanes_iter().any(|(_, kind)| kind.is_rail())
            && (road.sidewalk_on(RoadSide::Left).is_some()
                || road.sidewalk_on(RoadSide::Right).is_some())
    }

    fn xyz_bits(point: Vec3) -> [u32; 3] {
        [point.x.to_bits(), point.y.to_bits(), point.z.to_bits()]
    }

    fn point_at([x, y]: [i32; 2]) -> Vec2 {
        vec2(x as f32 * 0.01, y as f32 * 0.01)
    }
}
