use crate::map::{
    Intersection, IntersectionID, LaneID, LaneKind, LanePattern, Lanes, Map, RoadID, RoadSide,
    Roads, TramOptionError, Turn, TurnID, TurnKind,
};
use crate::world_command::Rejection;
use egui_inspect::{Inspect, OptionDefault};
use geom::{
    pseudo_angle, vec2, Intersect, PolyLine3, Segment, Segment3, Shape, Vec2, Vec3, AABB, OBB,
};
use serde::{Deserialize, Serialize};
use std::borrow::Cow;
use std::collections::BTreeMap;
use std::iter::{Extend, Iterator};

#[derive(Debug, Copy, Clone, PartialEq, Serialize, Deserialize, Inspect)]
pub struct RoundaboutPolicy {
    #[inspect(min_value = 10.0, max_value = 50.0)]
    pub radius: f32,
}

impl Default for RoundaboutPolicy {
    fn default() -> Self {
        Self { radius: 20.0 }
    }
}

impl RoundaboutPolicy {
    /// The smallest and the largest radius, in metres, the road tool offers.
    pub const MIN_RADIUS: f32 = 10.0;
    pub const MAX_RADIUS: f32 = 50.0;

    /// The smallest radius, in metres, at which a ring with `arms` arms can be
    /// built, or `None` when no radius the tool offers is large enough. Round
    /// a smaller ring the lanes of neighbouring arms come so close that a bus
    /// entering by one cannot pass a vehicle leaving by the next: the paths a
    /// lane takes into and out of the ring then lie closer together than two
    /// vehicle bodies and a gap. The values are the least radius, to the next
    /// metre, from which every larger one keeps entry and exit paths that far
    /// apart for roads of up to three lanes each way (see the test of this).
    pub fn min_radius(arms: usize) -> Option<f32> {
        match arms {
            0..=4 => Some(16.0),
            5 => Some(21.0),
            6 => Some(26.0),
            7 => Some(30.0),
            8 => Some(35.0),
            9 => Some(40.0),
            10 => Some(45.0),
            11 => Some(49.0),
            _ => None,
        }
    }
}

#[derive(Debug, Copy, Clone, PartialEq, Serialize, Deserialize, Inspect)]
pub struct TurnPolicy {
    pub back_turns: bool,
    pub left_turns: bool,
    pub crosswalks: bool,
    #[inspect(proxy_type = "OptionDefault")]
    pub roundabout: Option<RoundaboutPolicy>,
}

impl Default for TurnPolicy {
    fn default() -> Self {
        Self {
            back_turns: false,
            left_turns: true,
            crosswalks: true,
            roundabout: None,
        }
    }
}

fn filter_vehicles(x: &[(LaneID, LaneKind)]) -> Vec<LaneID> {
    x.iter()
        .filter(|(_, kind)| kind.vehicles())
        .map(|(id, _)| id)
        .copied()
        .collect::<Vec<_>>()
}

fn filter_rail(x: &[(LaneID, LaneKind)]) -> Vec<LaneID> {
    x.iter()
        .filter(|(_, kind)| kind.is_rail())
        .map(|(id, _)| id)
        .copied()
        .collect::<Vec<_>>()
}

pub(super) fn non_path_arms<'a>(arms: &'a [RoadID], roads: &Roads) -> Cow<'a, [RoadID]> {
    if arms
        .iter()
        .any(|id| roads.get(*id).is_some_and(|r| r.is_walking_path()))
    {
        Cow::Owned(
            arms.iter()
                .copied()
                .filter(|id| !roads[*id].is_walking_path())
                .collect(),
        )
    } else {
        Cow::Borrowed(arms)
    }
}

/// Return the curb facing the path, measured in the road's canonical direction.
pub(super) fn facing_side(
    road: &crate::map::Road,
    joint: IntersectionID,
    path_dir: Vec2,
) -> Option<RoadSide> {
    let direction = if road.src == joint {
        road.src_dir()
    } else {
        -road.dst_dir()
    };
    let lateral = direction.perpendicular().dot(path_dir);
    if lateral.abs() < 0.35 {
        return None;
    }
    Some(if lateral > 0.0 {
        RoadSide::Right
    } else {
        RoadSide::Left
    })
}

impl TurnPolicy {
    fn zip(
        inter_id: IntersectionID,
        incoming: &[LaneID],
        outgoing: &[LaneID],
        turnkind: TurnKind,
    ) -> Vec<(TurnID, TurnKind)> {
        incoming
            .iter()
            .zip(outgoing)
            .map(|(lane_src, lane_dst)| {
                (TurnID::new(inter_id, *lane_src, *lane_dst, false), turnkind)
            })
            .collect()
    }

    fn all(
        inter_id: IntersectionID,
        incoming: &[LaneID],
        outgoing: &[LaneID],
        turnkind: TurnKind,
    ) -> Vec<(TurnID, TurnKind)> {
        incoming
            .iter()
            .flat_map(|lane_src| {
                outgoing.iter().map(move |lane_dst| {
                    (TurnID::new(inter_id, *lane_src, *lane_dst, false), turnkind)
                })
            })
            .collect()
    }

    fn zip_on_same_length(
        inter_id: IntersectionID,
        incoming: &[LaneID],
        outgoing: &[LaneID],
        turnkind: TurnKind,
    ) -> Vec<(TurnID, TurnKind)> {
        if incoming.len() == outgoing.len() {
            Self::zip(inter_id, incoming, outgoing, turnkind)
        } else {
            Self::all(inter_id, incoming, outgoing, turnkind)
        }
    }

    pub fn generate_vehicle_turns(
        self,
        inter: &Intersection,
        lanes: &Lanes,
        roads: &Roads,
        turns: &mut Vec<(TurnID, TurnKind)>,
    ) {
        let arms = non_path_arms(&inter.roads, roads);
        match arms.as_ref() {
            [road_id] => {
                let road = unwrap_ret!(roads.get(*road_id));
                turns.extend(Self::zip_on_same_length(
                    inter.id,
                    &filter_vehicles(road.incoming_lanes_to(inter.id)),
                    &filter_vehicles(road.outgoing_lanes_from(inter.id)),
                    TurnKind::Driving,
                ));
                return;
            }
            [road1, road2] => {
                let road1 = unwrap_ret!(roads.get(*road1));
                let road2 = unwrap_ret!(roads.get(*road2));

                let incoming_road1 = filter_vehicles(road1.incoming_lanes_to(inter.id));
                let incoming_road2 = filter_vehicles(road2.incoming_lanes_to(inter.id));

                let outgoing_road1 = filter_vehicles(road1.outgoing_lanes_from(inter.id));
                let outgoing_road2 = filter_vehicles(road2.outgoing_lanes_from(inter.id));

                turns.extend(Self::zip_on_same_length(
                    inter.id,
                    &incoming_road1,
                    &outgoing_road2,
                    TurnKind::Driving,
                ));

                turns.extend(Self::zip_on_same_length(
                    inter.id,
                    &incoming_road2,
                    &outgoing_road1,
                    TurnKind::Driving,
                ));

                if self.back_turns {
                    turns.extend(Self::zip_on_same_length(
                        inter.id,
                        &incoming_road1,
                        &outgoing_road1,
                        TurnKind::Driving,
                    ));

                    turns.extend(Self::zip_on_same_length(
                        inter.id,
                        &incoming_road2,
                        &outgoing_road2,
                        TurnKind::Driving,
                    ));
                }

                return;
            }
            _ => {}
        }

        let n_roads = arms.len();

        for (i1, road1) in arms.iter().enumerate() {
            for (i2, road2) in arms.iter().enumerate() {
                if road1 == road2 && !self.back_turns {
                    continue;
                }

                let r1 = unwrap_cont!(roads.get(*road1));
                let r2 = unwrap_cont!(roads.get(*road2));
                for (incoming, incoming_kind) in r1.incoming_lanes_to(inter.id) {
                    for (outgoing, outgoing_kind) in r2.outgoing_lanes_from(inter.id) {
                        if !incoming_kind.vehicles() || !outgoing_kind.vehicles() {
                            continue;
                        }

                        let incoming = unwrap_cont!(lanes.get(*incoming));
                        let outgoing = unwrap_cont!(lanes.get(*outgoing));

                        let incoming_dir = incoming.orientation_from(inter.id);
                        let outgoing_dir = outgoing.orientation_from(inter.id);

                        let incoming_right = vec2(incoming_dir.y, -incoming_dir.x);
                        let id = TurnID::new(inter.id, incoming.id, outgoing.id, false);

                        if self.left_turns
                            || incoming_right.dot(outgoing_dir) <= 0.1
                            || i2 == (i1 + 1) % n_roads
                        {
                            turns.push((id, TurnKind::Driving));
                        }
                    }
                }
            }
        }
    }

    pub fn generate_walking_turns(
        self,
        inter: &Intersection,
        roads: &Roads,
        turns: &mut Vec<(TurnID, TurnKind)>,
    ) {
        let arms = non_path_arms(&inter.roads, roads);
        let n_roads = arms.len();

        // A mid-block junction with footpaths on both sides of its carriageway is a crossing.
        let crossing = n_roads == 2 && {
            let reference = roads.get(arms[0]);
            let sides = inter.roads.iter().filter_map(|id| roads.get(*id)).filter(|road| road.is_walking_path()).filter_map(|path| {
                facing_side(reference?, inter.id, path.dir_from(inter.id))
            });
            let sides: Vec<_> = sides.collect();
            sides.contains(&RoadSide::Left) && sides.contains(&RoadSide::Right)
        };

        for w in arms
            .iter()
            .chain(arms.iter().take(1))
            .flat_map(|x| Some(roads.get(*x)?.sidewalks(inter.id)))
            .collect::<Vec<_>>()
            .windows(2)
        {
            if let [a, b] = *w {
                if let (Some(incoming), Some(outgoing)) = (a.incoming, b.outgoing) {
                    turns.push((
                        TurnID::new(inter.id, incoming, outgoing, true),
                        TurnKind::WalkingCorner,
                    ));
                }

                if self.crosswalks && (n_roads > 2 || self.roundabout.is_some() || crossing) {
                    if let (Some(incoming), Some(outgoing_in)) = (a.incoming, a.outgoing) {
                        turns.push((
                            TurnID::new(inter.id, incoming, outgoing_in, true),
                            TurnKind::Crosswalk,
                        ));
                    }
                }
            }
        }

        if n_roads == inter.roads.len() {
            return;
        }
        // A footpath at a junction of three or more carriageways lies between two of them, and
        // joins the sidewalks of those two alone: any other would cut across the traffic of the
        // arms in between. The arms are in order of angle.
        let sector = |path: &crate::map::Road| -> Option<[RoadID; 2]> {
            if arms.len() < 3 {
                return None;
            }
            let angle = pseudo_angle(path.dir_from(inter.id));
            let next = arms
                .iter()
                .position(|&arm| pseudo_angle(roads[arm].dir_from(inter.id)) > angle)
                .unwrap_or(0);
            Some([arms[(next + arms.len() - 1) % arms.len()], arms[next]])
        };
        // Footpaths meet each other directly only in the same sector of the junction or, where
        // it has two carriageways, on the same side of them.
        let mut paths: Vec<(LaneID, Option<RoadSide>, Option<[RoadID; 2]>)> = Vec::new();
        for road in inter.roads.iter().filter_map(|id| roads.get(*id)) {
            if !road.is_walking_path() {
                continue;
            }
            let lane = road.lanes_iter().next().unwrap().0;
            let mut join = |other| {
                turns.push((
                    TurnID::new(inter.id, lane, other, true),
                    TurnKind::WalkingCorner,
                ));
            };
            let side = arms.first().and_then(|&arm| {
                facing_side(&roads[arm], inter.id, road.dir_from(inter.id))
            });
            let bounds = sector(road);
            for &(other, other_side, other_bounds) in &paths {
                let together = if bounds.is_some() {
                    bounds == other_bounds
                } else {
                    other_side == side
                };
                if arms.is_empty() || together {
                    join(other);
                }
            }
            for &arm in arms.as_ref() {
                if n_roads == 1
                    && side.is_none()
                    && roads[arm].dir_from(inter.id).dot(road.dir_from(inter.id)) < 0.0
                {
                    // A path extending past the end can reach either sidewalk around the cap.
                    for curb in [RoadSide::Left, RoadSide::Right] {
                        if let Some(other) = roads[arm].sidewalk_on(curb) {
                            join(other);
                        }
                    }
                    continue;
                }
                // Within a sector, the curb of each bounding arm is the one on the side of the
                // sector. That follows from the order of the arms: the sector may span more than
                // half a turn, where the side the footpath is on is not the side it joins.
                let toward = match bounds {
                    None => road.dir_from(inter.id),
                    Some([first, last]) => {
                        let outward = roads[arm].dir_from(inter.id);
                        let counter_clockwise = vec2(-outward.y, outward.x);
                        if arm == first {
                            counter_clockwise
                        } else if arm == last {
                            -counter_clockwise
                        } else {
                            continue;
                        }
                    }
                };
                if let Some(other) = facing_side(&roads[arm], inter.id, toward)
                    .and_then(|side| roads[arm].sidewalk_on(side))
                {
                    join(other);
                }
            }
            paths.push((lane, side, bounds));
        }
    }

    pub fn compatible_turn_sharpness_rail(dir1: Vec2, dir2: Vec2) -> bool {
        dir1.dot(dir2) <= -0.2
    }

    pub fn generate_rail_turns(
        self,
        inter: &Intersection,
        lanes: &Lanes,
        roads: &Roads,
        turns: &mut Vec<(TurnID, TurnKind)>,
    ) {
        let arms = non_path_arms(&inter.roads, roads);
        match arms.as_ref() {
            [road_id] => {
                let road = unwrap_ret!(roads.get(*road_id));
                turns.extend(Self::zip_on_same_length(
                    inter.id,
                    &filter_rail(road.incoming_lanes_to(inter.id)),
                    &filter_rail(road.outgoing_lanes_from(inter.id)),
                    TurnKind::Rail,
                ));
                return;
            }
            [road1, road2] => {
                let road1 = unwrap_ret!(roads.get(*road1));
                let road2 = unwrap_ret!(roads.get(*road2));

                let incoming_road1 = filter_rail(road1.incoming_lanes_to(inter.id));
                let incoming_road2 = filter_rail(road2.incoming_lanes_to(inter.id));

                let outgoing_road1 = filter_rail(road1.outgoing_lanes_from(inter.id));
                let outgoing_road2 = filter_rail(road2.outgoing_lanes_from(inter.id));

                turns.extend(Self::zip_on_same_length(
                    inter.id,
                    &incoming_road1,
                    &outgoing_road2,
                    TurnKind::Rail,
                ));

                turns.extend(Self::zip_on_same_length(
                    inter.id,
                    &incoming_road2,
                    &outgoing_road1,
                    TurnKind::Rail,
                ));

                return;
            }
            _ => {}
        }

        for road1 in arms.as_ref() {
            for road2 in arms.as_ref() {
                if road1 == road2 {
                    continue;
                }

                let r1 = unwrap_cont!(roads.get(*road1));
                let r2 = unwrap_cont!(roads.get(*road2));
                for (incoming, incoming_kind) in r1.incoming_lanes_to(inter.id) {
                    for (outgoing, outgoing_kind) in r2.outgoing_lanes_from(inter.id) {
                        if !incoming_kind.is_rail() || !outgoing_kind.is_rail() {
                            continue;
                        }

                        let incoming = unwrap_cont!(lanes.get(*incoming));
                        let outgoing = unwrap_cont!(lanes.get(*outgoing));

                        let incoming_dir = incoming.orientation_from(inter.id);
                        let outgoing_dir = outgoing.orientation_from(inter.id);

                        if Self::compatible_turn_sharpness_rail(incoming_dir, outgoing_dir) {
                            let id = TurnID::new(inter.id, incoming.id, outgoing.id, false);
                            turns.push((id, TurnKind::Rail));
                        }
                    }
                }
            }
        }
    }

    pub fn generate_turns(
        self,
        inter: &Intersection,
        lanes: &Lanes,
        roads: &Roads,
    ) -> Vec<(TurnID, TurnKind)> {
        let mut turns = vec![];

        self.generate_vehicle_turns(inter, lanes, roads, &mut turns);
        self.generate_rail_turns(inter, lanes, roads, &mut turns);

        self.generate_walking_turns(inter, roads, &mut turns);
        if tram_arm_count(inter, roads) >= 2 {
            turns.extend(
                tram_pairs(inter, roads)
                    .filter(|&id| tram_curve_fits(id, lanes))
                    .map(|id| (id, TurnKind::Tram)),
            );
        }

        turns
    }
}

pub const TRAM_MIN_TURN_RADIUS: f32 = 14.0;
pub const MAX_TRAM_CONFLICTS: usize = 64;
pub const TRAM_BODY_LENGTH: f32 = 22.0;
pub const TRAM_HALF_WIDTH: f32 = 1.5;
pub const TRAM_CLEAR_MARGIN: f32 = 0.5;
pub(crate) const TRAM_TRACK_MIN_LENGTH: f32 =
    crate::transportation::junction_admission::receiving_storage(TRAM_BODY_LENGTH);
pub(crate) const TRAM_SWEEP_STEP: f32 = 0.25;
pub(crate) const TRAM_SWEEP_PAD: f32 = 0.25;
pub(crate) const MAX_TRAM_SWEEP_STEPS: usize = 2048;
pub(crate) const TRAM_MIN_SECTION_CHORD: f32 = 4.0;
const DECK_CLEARANCE: f32 = 3.0;

pub type ConflictSet = BTreeMap<TurnID, Vec<TurnID>>;

pub(super) fn tram_arm_count(junction: &Intersection, roads: &Roads) -> usize {
    junction
        .roads
        .iter()
        .filter(|&&id| {
            roads
                .get(id)
                .is_some_and(|road| road.lanes_iter().any(|(_, k)| k.is_tram()))
        })
        .count()
}

fn tram_pairs<'a>(
    junction: &'a Intersection,
    roads: &'a Roads,
) -> impl Iterator<Item = TurnID> + 'a {
    let joint = junction.id;
    junction.roads.iter().copied().flat_map(move |a| {
        junction
            .roads
            .iter()
            .copied()
            .filter(move |&b| a != b)
            .filter_map(move |b| {
                let &(src, _) = roads
                    .get(a)?
                    .incoming_lanes_to(joint)
                    .iter()
                    .find(|(_, k)| k.is_tram())?;
                let &(dst, _) = roads
                    .get(b)?
                    .outgoing_lanes_from(joint)
                    .iter()
                    .find(|(_, k)| k.is_tram())?;
                Some(TurnID::new(joint, src, dst, false))
            })
    })
}

fn tram_curve_fits(id: TurnID, lanes: &Lanes) -> bool {
    let (Some(src), Some(dst)) = (lanes.get(id.src), lanes.get(id.dst)) else {
        return false;
    };
    let from = src.get_inter_node_pos(id.parent).xy();
    let to = dst.get_inter_node_pos(id.parent).xy();
    let entry = -src.orientation_from(id.parent);
    let exit = dst.orientation_from(id.parent);
    if entry.dot(exit) < -0.5 || from.is_close(to, 0.01) {
        return false;
    }
    // Place the cubic near the origin to preserve precision on large maps.
    let spline = Turn::tram_spline(Vec2::ZERO, to - from, entry, exit);
    (0..=64).all(|i| {
        let t = i as f32 / 64.0;
        let velocity = spline.derivative(t);
        let speed_squared = velocity.mag2();
        let curvature_numerator = velocity.perp_dot(spline.derivative_2(t)).abs();
        speed_squared > 0.0001
            && curvature_numerator * TRAM_MIN_TURN_RADIUS <= speed_squared * speed_squared.sqrt()
    })
}

/// Four track anchors define the three rigid sections for a body centred at `progress`.
/// The height paired with each box is the average height of its two anchors.
pub fn tram_sections(
    progress: f32,
    length: f32,
    point: impl Fn(f32) -> Vec3,
) -> Option<[(OBB, f32); 3]> {
    let anchors = tram_anchors(progress, length, point);
    Some([
        tram_section(anchors[0], anchors[1])?,
        tram_section(anchors[1], anchors[2])?,
        tram_section(anchors[2], anchors[3])?,
    ])
}

fn tram_anchors(progress: f32, length: f32, point: impl Fn(f32) -> Vec3) -> [Vec3; 4] {
    let half = length * 0.5;
    [-half, -half / 3.0, half / 3.0, half].map(|d| point(progress + d))
}

fn tram_section(a: Vec3, b: Vec3) -> Option<(OBB, f32)> {
    let (direction, chord) = (b - a).xy().dir_dist()?;
    let center = (a + b) * 0.5;
    (chord >= TRAM_MIN_SECTION_CHORD && center.is_finite()).then(|| {
        (
            OBB::new(center.xy(), direction, chord, TRAM_HALF_WIDTH * 2.0),
            center.z,
        )
    })
}

pub fn tram_path_point(
    approach: &PolyLine3,
    turn: &PolyLine3,
    exit: &PolyLine3,
    offset: f32,
) -> Vec3 {
    let (path, offset) = if offset < 0.0 {
        (approach, approach.length() + offset)
    } else if offset > turn.length() {
        (exit, offset - turn.length())
    } else {
        (turn, offset)
    };
    if offset < 0.0 {
        path.first() + path.first_dir().unwrap_or(Vec3::X) * offset
    } else if offset > path.length() {
        path.last() + path.last_dir().unwrap_or(Vec3::X) * (offset - path.length())
    } else {
        path.point_along(offset)
    }
}

pub(crate) fn tram_braking_gate(speed_limit: f32) -> f32 {
    let tram = crate::transportation::VehicleKind::Tram;
    let speed = speed_limit * tram.speed_factor();
    speed.powi(2) / (2.0 * tram.deceleration()) + 4.0
}

pub(crate) fn tram_sweep_samples(
    approach: &super::Lane, turn_length: f32, length: f32, active_start: Option<f32>,
) -> Result<(usize, impl Iterator<Item = f32>), Rejection> {
    let half = length * 0.5;
    let remaining_before_turn = (approach.points.length() - half - TRAM_CLEAR_MARGIN).max(0.0);
    let start = -(half + tram_braking_gate(approach.speed_limit)).min(remaining_before_turn);
    let start = match active_start {
        Some(active) if active.is_finite() && active <= 0.0 => start.max(active),
        Some(_) => return Err(Rejection::TramClearance),
        None => start,
    };
    let end = turn_length + half + TRAM_CLEAR_MARGIN;
    let steps = ((end - start) / TRAM_SWEEP_STEP).ceil() as usize;
    if steps >= MAX_TRAM_SWEEP_STEPS {
        return Err(Rejection::TramJunctionComplexity);
    }
    let progress = (0..=steps).map(move |step| (start + step as f32 * TRAM_SWEEP_STEP).min(end));
    Ok((steps + 1, progress))
}

/// A reservation starts at the braking approach and lasts until the
/// tail clears the receiving mouth. Each pose is padded to cover motion
/// between samples. Use the same sections and padding in mover admission.
pub struct TramSweep {
    bounds: AABB,
    sections: Vec<SweepSection>,
}

struct SweepSection {
    body: OBB,
    track: Segment3,
    bounds: AABB,
}

impl TramSweep {
    pub fn new(
        turn: &Turn,
        lanes: &Lanes,
        length: f32,
        work: &mut usize,
    ) -> Result<Self, Rejection> {
        let src = lanes.get(turn.id.src).ok_or(Rejection::MissingReference)?;
        let dst = lanes.get(turn.id.dst).ok_or(Rejection::MissingReference)?;
        if !(16.0..=TRAM_BODY_LENGTH).contains(&length)
            || [&src.points, &turn.points, &dst.points]
                .iter()
                .any(|path| path.len() < 2)
        {
            return Err(Rejection::TramCurve);
        }
        let (samples, progress) = tram_sweep_samples(src, turn.points.length(), length, None)?;
        let points = src.points.len() + turn.points.len() + dst.points.len();
        spend_tram_work(work, samples.saturating_mul(4 * points + 3))?;
        let point = |s| tram_path_point(&src.points, &turn.points, &dst.points, s);
        let start = turn.points.first().xy();
        let mut bounds = AABB::new_ll_ur(start, start);
        let mut sections = Vec::with_capacity(samples * 3);
        for offset in progress {
            let anchors = tram_anchors(offset, length, point);
            for anchors in anchors.windows(2) {
                let (body, _) = tram_section(anchors[0], anchors[1]).ok_or(Rejection::TramCurve)?;
                let body = body.expand(TRAM_SWEEP_PAD);
                let bbox = body.bbox();
                bounds.ll = bounds.ll.min(bbox.ll);
                bounds.ur = bounds.ur.max(bbox.ur);
                sections.push(SweepSection {
                    body,
                    track: Segment3::new(anchors[0], anchors[1]),
                    bounds: bbox,
                });
            }
        }
        let sort_work = sections.len() * sections.len().ilog2() as usize;
        spend_tram_work(work, sort_work)?;
        sections.sort_by(|a, b| a.bounds.ll.x.total_cmp(&b.bounds.ll.x));
        Ok(Self { bounds, sections })
    }

    pub fn bounds(&self) -> AABB {
        self.bounds
    }

    pub fn intersects_path(
        &self,
        path: &PolyLine3,
        radius: f32,
        deck_clearance: f32,
        work: &mut usize,
    ) -> Result<bool, Rejection> {
        spend_tram_work(work, path.len())?;
        for segment in path.segments() {
            let line = Segment::new(segment.src.xy(), segment.dst.xy());
            let bounds = line.bbox().expand(radius);
            if !self.bounds.intersects(&bounds) {
                continue;
            }
            spend_tram_work(work, self.sections.len())?;
            for section in &self.sections {
                if !section.bounds.intersects(&bounds) {
                    continue;
                }
                let min_z = segment.src.z.min(segment.dst.z);
                let max_z = segment.src.z.max(segment.dst.z);
                if section.track.src.z.min(section.track.dst.z) > max_z + deck_clearance
                    || section.track.src.z.max(section.track.dst.z) < min_z - deck_clearance
                {
                    continue;
                }
                if section.body.is_close(line.src, radius)
                    || section.body.is_close(line.dst, radius)
                    || section.body.intersects(&line)
                    || section
                        .body
                        .corners
                        .iter()
                        .any(|&p| line.project(p).is_close(p, radius))
                {
                    return Ok(true);
                }
            }
        }
        Ok(false)
    }

    pub(super) fn intersects_building(
        &self,
        outline: &OBB,
        vertical_span: [f32; 2],
        work: &mut usize,
    ) -> Result<bool, Rejection> {
        spend_tram_work(work, self.sections.len())?;
        let bounds = outline.bbox();
        Ok(self.sections.iter().any(|section| {
            let z_min = section.track.src.z.min(section.track.dst.z);
            let z_max = section.track.src.z.max(section.track.dst.z);
            z_min <= vertical_span[1] + DECK_CLEARANCE
                && z_max >= vertical_span[0] - DECK_CLEARANCE
                && section.bounds.intersects(&bounds)
                && section.body.intersects(outline)
        }))
    }

    pub(super) fn intersects_island(
        &self,
        center: Vec3,
        radius: f32,
        work: &mut usize,
    ) -> Result<bool, Rejection> {
        spend_tram_work(work, self.sections.len())?;
        Ok(self.sections.iter().any(|section| {
            let z_min = section.track.src.z.min(section.track.dst.z);
            let z_max = section.track.src.z.max(section.track.dst.z);
            z_min <= center.z + DECK_CLEARANCE
                && z_max >= center.z - DECK_CLEARANCE
                && section.body.is_close(center.xy(), radius)
        }))
    }

    pub(super) fn check_terrain(
        &self,
        env: &crate::map::Environment,
        work: &mut usize,
    ) -> Result<(), Rejection> {
        spend_tram_work(work, self.sections.len() * 5)?;
        for section in &self.sections {
            let center = (section.track.src + section.track.dst) * 0.5;
            for xy in section.body.corners.into_iter().chain([center.xy()]) {
                let height = section.track.src.z.min(section.track.dst.z);
                if env.height(xy).is_none()
                    || env.water_surface_elevation(xy).is_some_and(|water| {
                        height < water + crate::map::WATER_BRIDGE_CLEARANCE - 0.0001
                    })
                {
                    return Err(Rejection::TramClearance);
                }
            }
        }
        Ok(())
    }

    fn intersects_sweep(&self, other: &Self, work: &mut usize) -> Result<bool, Rejection> {
        if !self.bounds.intersects(&other.bounds) {
            return Ok(false);
        }
        // Compare only boxes whose intervals could overlap on the sorted axis.
        let candidates = &other.sections;
        for a in &self.sections {
            let end = candidates.partition_point(|b| b.bounds.ll.x <= a.bounds.ur.x);
            // No section can be longer than a third of the body plus its width and padding.
            let section_extent = TRAM_BODY_LENGTH / 3.0 + 2.0 * TRAM_HALF_WIDTH + 4.0 * TRAM_SWEEP_PAD;
            let start = candidates[..end]
                .partition_point(|b| b.bounds.ll.x < a.bounds.ll.x - section_extent);
            spend_tram_work(
                work,
                end - start + 2 * candidates.len().ilog2() as usize + 1,
            )?;
            for b in &candidates[start..end] {
                if a.bounds.intersects(&b.bounds)
                    && a.body.intersects(&b.body)
                    && a.track.src.z.min(a.track.dst.z)
                        <= b.track.src.z.max(b.track.dst.z) + DECK_CLEARANCE
                    && b.track.src.z.min(b.track.dst.z)
                        <= a.track.src.z.max(a.track.dst.z) + DECK_CLEARANCE
                {
                    return Ok(true);
                }
            }
        }
        Ok(false)
    }
}

pub(super) fn spend_tram_work(work: &mut usize, amount: usize) -> Result<(), Rejection> {
    if amount > *work {
        *work = 0;
        return Err(Rejection::TransitWorkLimit);
    }
    *work -= amount;
    Ok(())
}

/// Validate finalized lane mouths and stock movement geometry together. Pure
/// over the supplied topology so staged and live junctions use the same test.
pub(in crate::map) fn tram_conflicts(
    junction: &Intersection,
    lanes: &Lanes,
    roads: &Roads,
    turns: &[&Turn],
    work: &mut usize,
) -> Result<ConflictSet, Rejection> {
    tram_conflicts_and_sweeps(junction, lanes, roads, turns, work).map(|(conflicts, _)| conflicts)
}

pub(in crate::map) fn tram_conflicts_and_sweeps(
    junction: &Intersection,
    lanes: &Lanes,
    roads: &Roads,
    turns: &[&Turn],
    work: &mut usize,
) -> Result<(ConflictSet, Vec<(TurnID, TramSweep)>), Rejection> {
    let tracks = tram_arm_count(junction, roads);
    if tracks == 0 {
        return Ok((ConflictSet::new(), Vec::new()));
    }
    if junction
        .roads
        .iter()
        .any(|&id| roads[id].lanes_iter().any(|(_, k)| k.is_rail()))
    {
        return Err(Rejection::RailTramConflict);
    }
    if junction.is_roundabout() {
        return Err(Rejection::TramJunctionPolicy);
    }
    spend_tram_work(work, tracks * tracks * 65 + turns.len())?;
    let mut sweeps = Vec::new();
    let mut conflicts = ConflictSet::new();
    for &turn in turns {
        let src = lanes.get(turn.id.src).ok_or(Rejection::MissingReference)?;
        let dst = lanes.get(turn.id.dst).ok_or(Rejection::MissingReference)?;
        let tram = turn.kind == TurnKind::Tram;
        if src.kind.is_tram() != tram || dst.kind.is_tram() != tram {
            return Err(Rejection::TramClearance);
        }
        if !tram {
            continue;
        }
        if turn.id.bidirectional || src.parent == dst.parent || !tram_curve_fits(turn.id, lanes) {
            return Err(Rejection::TramCurve);
        }
        let sweep = TramSweep::new(turn, lanes, TRAM_BODY_LENGTH, work)?;
        for &arm in &junction.roads {
            for (lane, kind) in roads[arm].lanes_iter() {
                if matches!(
                    kind,
                    LaneKind::Parking | LaneKind::Walking | LaneKind::Biking
                ) && sweep.intersects_path(
                    &lanes[lane].points,
                    kind.width() * 0.5,
                    DECK_CLEARANCE,
                    work,
                )? {
                    return Err(Rejection::TramClearance);
                }
            }
        }
        for (old, old_sweep) in &sweeps {
            if sweep.intersects_sweep(old_sweep, work)? {
                let old: &TurnID = old;
                if old.src != turn.id.src && old.dst != turn.id.dst {
                    return Err(Rejection::TramCrossing);
                }
                add_conflict(&mut conflicts, *old, turn.id)?;
            }
        }
        for &other in turns {
            let radius = match other.kind {
                TurnKind::Driving => 1.0,
                TurnKind::Crosswalk | TurnKind::WalkingCorner => 0.3,
                TurnKind::Tram | TurnKind::Rail => continue,
            };
            if sweep.intersects_path(&other.points, radius, DECK_CLEARANCE, work)? {
                add_conflict(&mut conflicts, turn.id, other.id)?;
            }
        }
        sweeps.push((turn.id, sweep));
    }
    if tracks > 1 {
        for &arm in &junction.roads {
            for &(lane, kind) in roads[arm].incoming_lanes_to(junction.id) {
                if kind.is_tram() && !sweeps.iter().any(|(turn, _)| turn.src == lane) {
                    return Err(Rejection::TramCurve);
                }
            }
            for &(lane, kind) in roads[arm].outgoing_lanes_from(junction.id) {
                if kind.is_tram() && !sweeps.iter().any(|(turn, _)| turn.dst == lane) {
                    return Err(Rejection::TramCurve);
                }
            }
        }
    }
    for ids in conflicts.values_mut() {
        ids.sort_unstable();
    }
    Ok((conflicts, sweeps))
}

fn add_conflict(conflicts: &mut ConflictSet, a: TurnID, b: TurnID) -> Result<(), Rejection> {
    for (from, to) in [(a, b), (b, a)] {
        let adjacent = conflicts.entry(from).or_default();
        if adjacent.len() == MAX_TRAM_CONFLICTS {
            return Err(Rejection::TramJunctionComplexity);
        }
        adjacent.push(to);
    }
    Ok(())
}

/// Validate only tram-bearing patterns. Rail and ordinary road admission have
/// separate validators.
pub fn validate_tram_options(pattern: &LanePattern) -> Result<(), TramOptionError> {
    use TramOptionError::*;
    if !pattern.has_tram() {
        return Ok(());
    }
    if pattern.lanes().any(|(kind, _, _)| kind.is_rail()) {
        return Err(Rail);
    }
    if pattern
        .lanes()
        .any(|(kind, _, _)| kind == LaneKind::Parking)
    {
        return Err(Parking);
    }
    let sides = [&pattern.lanes_forward, &pattern.lanes_backward];
    if sides
        .iter()
        .any(|side| side.iter().filter(|(kind, _)| kind.is_tram()).count() != 1)
    {
        return Err(UnpairedTracks);
    }
    if sides
        .iter()
        .any(|side| !side.iter().any(|(kind, _)| *kind == LaneKind::Walking))
    {
        return Err(MissingSidewalk);
    }
    if pattern.local_one_way
        || sides[0].len() != sides[1].len()
        || sides.iter().any(|side| {
            !(2..=4).contains(&side.len())
                || side[side.len() - 2].0 != LaneKind::Tram
                || side[side.len() - 1].0 != LaneKind::Walking
                || side[..side.len() - 2]
                    .iter()
                    .any(|(kind, _)| *kind != LaneKind::Driving)
                || side
                    .iter()
                    .any(|(_, speed)| !speed.is_finite() || *speed <= 0.0)
        })
    {
        return Err(UnsupportedLayout);
    }
    Ok(())
}

pub(super) fn validate_tram_network(
    map: &Map,
    roads: impl IntoIterator<Item = RoadID>,
    junctions: impl IntoIterator<Item = IntersectionID>,
    work: &mut usize,
) -> Result<(), Rejection> {
    use super::traffic_control::{check_rail_tram_path, check_tram_surroundings};
    for id in roads {
        let road = map.get(id).ok_or(Rejection::MissingReference)?;
        if !road.lanes_iter().any(|(_, kind)| kind.is_tram()) {
            continue;
        }
        validate_tram_options(&road.pattern(map.lanes()))
            .map_err(|_| Rejection::InvalidRoadPattern)?;
        let mut offset = 0.0;
        for (lane, kind) in road.lanes_iter() {
            let expected_offset = offset;
            offset += kind.width();
            if !kind.is_tram() {
                continue;
            }
            let lane = &map.lanes()[lane];
            let path = &lane.points;
            spend_tram_work(work, path.len().saturating_add(road.interfaced_points().len()))?;
            let mut canonical = lane.clone();
            canonical.dist_from_bottom = expected_offset;
            canonical.gen_pos(road);
            if path.len() < 2
                || lane.dist_from_bottom != expected_offset
                || !path.iter().eq(canonical.points.iter())
                || path.length() < TRAM_TRACK_MIN_LENGTH
                || path.segments().any(|segment| {
                    let delta = segment.dst - segment.src;
                    delta.z.abs() > delta.xy().mag() * crate::map::MAX_SLOPE
                })
            {
                return Err(Rejection::TramClearance);
            }
            check_rail_tram_path(map, path, LaneKind::Tram, Some(id), work)?;
        }
    }
    for id in junctions {
        let junction = map.get(id).ok_or(Rejection::MissingReference)?;
        if tram_arm_count(junction, map.roads()) == 0 {
            continue;
        }
        let turns: Vec<_> = junction.turns().collect();
        let (_, sweeps) =
            tram_conflicts_and_sweeps(junction, map.lanes(), map.roads(), &turns, work)?;
        for (_, sweep) in sweeps {
            check_tram_surroundings(map, &sweep, &junction.roads, work)?;
        }
    }
    Ok(())
}

#[cfg(test)]
#[path = "../tests/p8_tram_map.rs"]
mod p8_tram_map;
