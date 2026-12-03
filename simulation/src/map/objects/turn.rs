use crate::map::{
    Intersection, IntersectionID, LaneID, LaneKind, Lanes, RingPolicy, Road, Roads, ROAD_Z_OFFSET,
};
use geom::{Intersect, PolyLine3, Polygon, Radians, Ray, Segment, Segment3, Shape, Vec2};
use geom::{Spline, Vec3};
use serde::{Deserialize, Serialize};
use std::borrow::Borrow;
use std::cmp::Ordering;
use std::collections::BTreeSet;
use std::f32::consts::TAU;

#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize, Hash)]
pub struct TurnID {
    pub parent: IntersectionID,
    pub src: LaneID,
    pub dst: LaneID,
    pub bidirectional: bool,
}

impl TurnID {
    pub fn new(parent: IntersectionID, src: LaneID, dst: LaneID, bidirectional: bool) -> Self {
        Self {
            parent,
            src,
            dst,
            bidirectional,
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum TurnKind {
    Crosswalk,
    WalkingCorner,
    Driving,
    Rail,
}

impl TurnKind {
    pub fn is_crosswalk(self) -> bool {
        matches!(self, TurnKind::Crosswalk)
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Turn {
    pub id: TurnID,
    pub points: PolyLine3,
    pub kind: TurnKind,
}

impl Borrow<TurnID> for Turn {
    fn borrow(&self) -> &TurnID {
        &self.id
    }
}

impl PartialOrd for Turn {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for Turn {
    fn cmp(&self, other: &Self) -> Ordering {
        self.id.cmp(&other.id)
    }
}

impl PartialEq for Turn {
    fn eq(&self, other: &Self) -> bool {
        self.id.eq(&other.id)
    }
}

impl Eq for Turn {}

const TURN_ANG_ADD: f32 = 0.29;
const TURN_ANG_MUL: f32 = 0.36;
const TURN_MUL: f32 = 0.46;
const N_SPLINE: usize = 6;

impl Turn {
    pub fn new(id: TurnID, kind: TurnKind) -> Self {
        Self {
            id,
            points: PolyLine3::new(vec![Vec3::ZERO; N_SPLINE + 2]),
            kind,
        }
    }

    pub(crate) fn make_points(
        &mut self,
        lanes: &Lanes,
        roads: &Roads,
        parent: &Intersection,
        roundabout: Option<RoundaboutGeometry>,
    ) {
        let (Some(src_lane), Some(dst_lane)) = (lanes.get(self.id.src), lanes.get(self.id.dst))
        else {
            return;
        };
        let pos_src = src_lane.get_inter_node_pos(self.id.parent);
        let pos_dst = dst_lane.get_inter_node_pos(self.id.parent);
        self.points.clear_push(pos_src);

        if self.kind.is_crosswalk() {
            self.points.push(pos_dst);
            return;
        }

        let src_dir = -src_lane.orientation_from(self.id.parent);
        let dst_dir = dst_lane.orientation_from(self.id.parent);

        if let Some(ring) = roundabout {
            let src_road = &roads[src_lane.parent];
            let dst_road = &roads[dst_lane.parent];
            let pose = (pos_src, pos_dst, src_dir, dst_dir);
            let points = match self.kind {
                TurnKind::Driving => Some(ring.driving(
                    pose,
                    parent.roundabout_port(roads, src_road.id, true),
                    parent.roundabout_port(roads, dst_road.id, false),
                )),
                TurnKind::WalkingCorner if ring.is_mini() => {
                    let asphalt = ring.road_corner(parent.id, src_road, dst_road, false);
                    let outer = ring.road_corner(parent.id, src_road, dst_road, true);
                    asphalt.zip(outer).map(|(asphalt, outer)| {
                        let mut points = asphalt.zip(outer)
                            .map(|(a, b)| a.lerp(b, 0.35))
                            .collect::<Vec<_>>();
                        points[0] = pos_src;
                        *points.last_mut().unwrap() = pos_dst;
                        points.into_iter()
                    })
                }
                TurnKind::WalkingCorner => Some(ring.corner(
                    pose,
                    src_road.dir_from(parent.id),
                    dst_road.dir_from(parent.id),
                    ring.curb_radius() + LaneKind::Walking.width() * 0.5,
                )),
                _ => None,
            };
            if let Some(points) = points {
                self.points.extend(points.skip(1));
                return;
            }
        }

        let spline = Self::spline(pos_src.xy(), pos_dst.xy(), src_dir, dst_dir);
        self.points.extend(
            spline
                .smart_points(0.3, 0.0, 1.0)
                .skip(1)
                .map(|x| x.z(pos_src.z)),
        );
    }

    /// Return points of a nice spline from `from` to `to` with derivatives `from_dir` and `to_dir`
    pub fn spline(from: Vec2, to: Vec2, from_dir: Vec2, to_dir: Vec2) -> Spline {
        let ang = from_dir.angle(to_dir);

        let dist = (to - from).mag() * (TURN_ANG_ADD + ang.abs() * TURN_ANG_MUL) * TURN_MUL;

        let derivative_src = from_dir * dist;
        let derivative_dst = to_dir * dist;

        Spline {
            from,
            to,
            from_derivative: derivative_src,
            to_derivative: derivative_dst,
        }
    }
}

/// Geometry shared by lane routing, the mesh and placement footprints.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoundaboutGeometry {
    pub center: Vec3,
    pub radius: f32,
    transition_scale: f32,
    mini: bool,
}

impl RoundaboutGeometry {
    pub(in crate::map) fn new(intersection: &Intersection, roads: &Roads) -> Option<Self> {
        let policy = intersection.ring_policy().filter(|_| intersection.is_roundabout())?;
        if intersection.roads.len() > 16 || intersection.has_rail_arm(roads) {
            return None;
        }
        let center = intersection.pos.up(ROAD_Z_OFFSET);
        // Short roads may clip the requested setback. Keep the ring inside
        // their mouths so that entries always approach it from outside.
        let available = intersection
            .roads
            .iter()
            .map(|&id| {
                center
                    .xy()
                    .distance(roads[id].interface_point(intersection.id).xy())
                    - 6.0
            })
            .fold(f32::INFINITY, f32::min);
        let (radius, mini) = match policy {
            RingPolicy::Standard(policy) => (policy.radius.min(available), false),
            RingPolicy::Mini(policy) => {
                let radius = f32::from(policy.radius_m);
                if !crate::map::MINI_RADII_M.contains(&policy.radius_m) || available < radius {
                    return None;
                }
                (radius, true)
            }
        };
        (radius >= 4.0).then_some(Self {
            center,
            radius,
            transition_scale: 1.0,
            mini,
        })
    }

    pub(super) fn tighter_transitions(self) -> Self {
        Self {
            transition_scale: 1.0 / 3.0,
            ..self
        }
    }

    pub(super) fn fits(
        self,
        junction: &Intersection,
        roads: &Roads,
        turns: &BTreeSet<Turn>,
    ) -> bool {
        let outline = |sidewalk| {
            let mut polygon = Polygon::default();
            for (&from, &to) in junction
                .roads
                .iter()
                .zip(junction.roads.iter().cycle().skip(1))
            {
                polygon.extend(
                    self.road_corner(junction.id, &roads[from], &roads[to], sidewalk)?
                        .map(Vec3::xy),
                );
            }
            Some(polygon)
        };
        let Some(asphalt) = outline(false) else {
            return false;
        };
        let Some(outer) = outline(true) else {
            return false;
        };
        let center = self.center.xy();
        let asphalt_edges = asphalt.segments().collect::<Vec<_>>();
        if !asphalt.contains(center)
            || asphalt_edges
                .iter()
                .any(|edge| edge.project(center).distance(center) < self.radius)
            || !simple_outline(&asphalt_edges)
            || !simple_outline(&outer.segments().collect::<Vec<_>>())
        {
            return false;
        }

        // Each lane has one fixed transition to or from the common arc.
        // Check the full straight segments consumed by movement, including
        // any excursions between tessellation vertices.
        let mut entries = BTreeSet::new();
        let mut exits = BTreeSet::new();
        for turn in turns.iter().filter(|turn| turn.kind == TurnKind::Driving) {
            let points = turn.points.as_slice();
            for (unique, transition, mouth) in [
                (
                    entries.insert(turn.id.src),
                    &points[..=TRANSITION_STEPS],
                    points[0],
                ),
                (
                    exits.insert(turn.id.dst),
                    &points[points.len() - TRANSITION_STEPS - 1..],
                    *points.last().unwrap(),
                ),
            ] {
                if !unique {
                    continue;
                }
                for points in transition.windows(2) {
                    let sweep = Segment::new(points[0].xy(), points[1].xy());
                    if (!self.mini && sweep.project(center).distance(center) <= self.island_radius())
                        || !asphalt.contains(sweep.center())
                        || asphalt_edges.iter().any(|edge| {
                            sweep.bbox().intersects(&edge.bbox())
                                && sweep
                                    .intersection_point(edge)
                                    .is_some_and(|p| !p.is_close(mouth.xy(), 0.001))
                        })
                    {
                        return false;
                    }
                }
            }
        }
        true
    }

    /// The road mouths are open into their approaches. Extend their asphalt edges
    /// far enough to contain the body on both sides of the lane/turn seam.
    pub(super) fn mini_bodies_fit(
        self,
        junction: &Intersection,
        lanes: &Lanes,
        roads: &Roads,
        turns: &BTreeSet<Turn>,
    ) -> bool {
        use crate::transportation::{junction_admission::VEHICLE_BODY_RADIUS, VehicleKind};
        let longest = VehicleKind::Bus.width() * 0.5;
        let mut outline = Polygon::default();
        for (&a, &b) in junction.roads.iter().zip(junction.roads.iter().cycle().skip(1)) {
            let Some(corner) = self.road_corner(junction.id, &roads[a], &roads[b], false) else {
                return false;
            };
            let corner = corner.map(Vec3::xy).collect::<Vec<_>>();
            let reach = longest + 1.0;
            outline.push(corner[0] + roads[a].dir_from(junction.id) * reach);
            outline.extend(corner.iter().copied());
            outline.push(corner[corner.len() - 1] + roads[b].dir_from(junction.id) * reach);
        }
        let edges = outline.segments().collect::<Vec<_>>();
        if !simple_outline(&edges) {

            return false;
        }
        let fits = |hull: &Polygon| {
            hull.iter().all(|&point| outline.contains(point))
                && hull.segments().all(|side| {
                    edges.iter().all(|edge| {
                        !side.bbox().intersects(&edge.bbox()) || !side.intersects(edge)
                    })
                })
        };
        if junction.roads.iter().any(|&id| {
            roads[id].lanes_iter().any(|(lane, _)| !crate::map::grade_fits(&lanes[lane].points))
        }) || turns.iter().any(|turn| {
            let from = lanes[turn.id.src].get_inter_node_pos(junction.id);
            let to = lanes[turn.id.dst].get_inter_node_pos(junction.id);
            turn.points.first() != from || turn.points.last() != to
                || !crate::map::grade_fits(&turn.points)
        }) {
            return false;
        }
        if !self.mini_walks_fit(junction, lanes, roads, turns) {
            return false;
        }
        let mut driving = 0;
        for turn in turns.iter().filter(|turn| turn.kind == TurnKind::Driving) {
            driving += 1;
            let src = &lanes[turn.id.src];
            let dst = &lanes[turn.id.dst];
            if !self.protects_braking(src)
                || dst.points.length() < crate::transportation::junction_admission::roundabout_exit_storage()
            {
                return false;
            }
            let mut points = turn.points.iter().map(|point| point.xy()).collect::<Vec<_>>();
            if points.len() <= 2 * TRANSITION_STEPS || points.iter().any(|point| !point.is_finite()) {
                return false;
            }
            points.insert(0, points[0] + src.orientation_from(junction.id) * 0.5);
            points.push(points[points.len() - 1] + dst.orientation_from(junction.id) * 0.5);
            for pair in points.windows(2) {
                let Some(dir) = (pair[1] - pair[0]).try_normalize() else {
                    return false;
                };
                let forward = dir * longest;
                let side = dir.perpendicular() * VEHICLE_BODY_RADIUS;
                let hull = Polygon(vec![
                    pair[0] - forward - side, pair[1] + forward - side,
                    pair[1] + forward + side, pair[0] - forward + side,
                ]);
                if !fits(&hull) {

                    return false;
                }
            }
            for triple in points.windows(3) {
                let a = triple[1] - triple[0];
                let b = triple[2] - triple[1];
                let denom = a.mag() * b.mag() * (a + b).mag();
                let curvature = 2.0 * a.perp_dot(b).abs() / denom;
                if !curvature.is_finite() || curvature > 1.0 / VehicleKind::Bus.min_turning_radius() {

                    return false;
                }
                // During the change in heading, the sagitta bounds the excursion
                // of every body corner beyond the convex hull of its endpoint poses.
                let a = a.normalize();
                let b = b.normalize();
                let margin = longest.hypot(VEHICLE_BODY_RADIUS) * (1.0 - (a.dot(b) * 0.5 + 0.5).clamp(0.0, 1.0).sqrt());
                let mut corners = Vec::with_capacity(8);
                for heading in [a, b] {
                    let forward = heading * (longest + margin);
                    let side = heading.perpendicular() * (VEHICLE_BODY_RADIUS + margin);
                    corners.extend([
                        triple[1] + forward + side, triple[1] + forward - side,
                        triple[1] - forward + side, triple[1] - forward - side,
                    ]);
                }
                if !fits(&Polygon(corners).convex_hull()) {

                    return false;
                }
            }
        }
        driving == junction.roads.len() * (junction.roads.len() - 1)
    }

    pub(crate) fn mini_walks_fit(
        self,
        junction: &Intersection,
        lanes: &Lanes,
        roads: &Roads,
        turns: &BTreeSet<Turn>,
    ) -> bool {
        // Keep a pedestrian's body within the sidewalks and away from the island.
        // A mouth is an opening into its road, so only actual curb edges bound it.
        const PEDESTRIAN_RADIUS: f32 = 0.3;
        let mut outer_edges = Vec::new();
        let mut curb_edges = Vec::new();
        let mut outer = Polygon::default();
        for (&a, &b) in junction.roads.iter().zip(junction.roads.iter().cycle().skip(1)) {
            for (sidewalk, edges) in [(false, &mut curb_edges), (true, &mut outer_edges)] {
                let Some(corner) = self.road_corner(junction.id, &roads[a], &roads[b], sidewalk) else {
                    return false;
                };
                let points = corner.map(Vec3::xy).collect::<Vec<_>>();
                edges.extend(points.windows(2).map(|p| Segment::new(p[0], p[1])));
                if sidewalk {
                    outer.push(points[0] + roads[a].dir_from(junction.id));
                    outer.extend(points.iter().copied());
                    outer.push(points[points.len() - 1] + roads[b].dir_from(junction.id));
                }
            }
        }
        let outline_edges = outer.segments().collect::<Vec<_>>();
        if !simple_outline(&outline_edges) {
            return false;
        }
        let clear = |sweep: Segment, edges: &[Segment]| {
            edges.iter().all(|edge| {
                !sweep.bbox().expand(PEDESTRIAN_RADIUS).intersects(&edge.bbox())
                    || sweep.distance(edge) >= PEDESTRIAN_RADIUS
            })
        };
        for turn in turns {
            let from = &lanes[turn.id.src];
            let to = &lanes[turn.id.dst];
            match turn.kind {
                TurnKind::Crosswalk if from.parent != to.parent => return false,
                TurnKind::WalkingCorner | TurnKind::Crosswalk => {}
                _ => continue,
            }
            if turn.points.segments().any(|segment| {
                let sweep = Segment::new(segment.src.xy(), segment.dst.xy());
                !outer.contains(sweep.center())
                    || !clear(sweep, &outer_edges)
                    || sweep.project(self.center.xy()).distance(self.center.xy())
                        < self.island_radius() + PEDESTRIAN_RADIUS
                    || (turn.kind == TurnKind::WalkingCorner && !clear(sweep, &curb_edges))
            }) {
                return false;
            }
        }
        true
    }

    /// The least distance between a lane's entry path and a lane's exit path,
    /// where the paths are the track of a body that reaches `body` metres to
    /// either side of the point it is at. Vehicles that pass where two paths
    /// come closer than their bodies are wide cannot do so.
    pub(crate) fn path_clearance<'a>(turns: impl Iterator<Item = &'a Turn>, body: f32) -> f32 {
        let mut entries = BTreeSet::new();
        let mut exits = BTreeSet::new();
        let mut entry_paths = Vec::new();
        let mut exit_paths = Vec::new();
        let track = |points: &[Vec3]| {
            points
                .windows(2)
                .map(|pair| {
                    let (from, to) = (pair[0].xy(), pair[1].xy());
                    let reach = (to - from).try_normalize().unwrap_or(Vec2::X) * body;
                    Segment::new(from - reach, from + reach)
                })
                .collect::<Vec<_>>()
        };
        for turn in turns.filter(|turn| turn.kind == TurnKind::Driving) {
            let points = turn.points.as_slice();
            if points.len() <= TRANSITION_STEPS {
                continue;
            }
            if entries.insert(turn.id.src) {
                entry_paths.push(track(&points[..=TRANSITION_STEPS]));
            }
            if exits.insert(turn.id.dst) {
                exit_paths.push(track(&points[points.len() - TRANSITION_STEPS - 1..]));
            }
        }
        let mut least = f32::MAX;
        for entry in &entry_paths {
            for exit in &exit_paths {
                for a in entry {
                    for b in exit {
                        least = least.min(a.distance(b));
                    }
                }
            }
        }
        least
    }

    pub fn curb_radius(self) -> f32 {
        self.radius + if self.mini { 4.5 } else { 4.0 }
    }

    pub fn is_mini(self) -> bool {
        self.mini
    }

    pub fn island_radius(self) -> f32 {
        (self.radius - 3.0).max(self.radius * 0.4)
    }

    pub(in crate::map) fn track_intersects_island(self, track: Segment3, half_width: f32) -> bool {
        let radius = self.island_radius() + half_width;
        let scale = |point: Vec3| {
            let relative = point - self.center;
            relative.xy().z(relative.z * radius / 3.0)
        };
        Segment3::new(scale(track.src), scale(track.dst))
            .project(Vec3::ZERO)
            .mag2()
            <= radius * radius
    }

    /// The boundary from one approach to the next in counter-clockwise order.
    pub fn road_corner(
        self,
        junction: IntersectionID,
        from: &Road,
        to: &Road,
        include_sidewalk: bool,
    ) -> Option<impl ExactSizeIterator<Item = Vec3>> {
        let (a, from_dir, a_walk) = self.road_corner_mouth(junction, from, true, include_sidewalk)?;
        let (b, to_dir, b_walk) = self.road_corner_mouth(junction, to, false, include_sidewalk)?;
        let from_arm = from.dir_from(junction);
        let to_arm = to.dir_from(junction);
        let sidewalk = if include_sidewalk && a_walk && b_walk {
            LaneKind::Walking.width()
        } else {
            0.0
        };
        Some(self.corner(
            (a, b, -from_dir, to_dir),
            from_arm,
            to_arm,
            self.curb_radius() + sidewalk,
        ))
    }

    fn road_corner_mouth(
        self,
        junction: IntersectionID,
        road: &Road,
        left: bool,
        include_sidewalk: bool,
    ) -> Option<(Vec3, Vec2, bool)> {
        let points = road.interfaced_points();
        let (point, dir) = if road.src == junction {
            (points.first(), points.first_dir()?.xy().try_normalize()?)
        } else {
            (points.last(), -points.last_dir()?.xy().try_normalize()?)
        };
        let walks = road.sidewalks(junction);
        let sidewalk = if left { walks.incoming } else { walks.outgoing }.is_some();
        let width = road.width * 0.5
            - if sidewalk && !include_sidewalk {
                LaneKind::Walking.width()
            } else {
                0.0
            };
        let sign = if left { -1.0 } else { 1.0 };
        Some((
            point + (dir.perpendicular() * (width * sign)).z0(),
            dir,
            sidewalk,
        ))
    }

    fn corner(
        self,
        pose: (Vec3, Vec3, Vec2, Vec2),
        from_arm: Vec2,
        to_arm: Vec2,
        radius: f32,
    ) -> std::vec::IntoIter<Vec3> {
        let from = from_arm.angle_cossin().0;
        let sweep = from_arm.angle(to_arm).rem_euclid(TAU);
        let trim = (sweep * 0.28).min(0.62);
        self.connect(pose, from + trim, sweep - 2.0 * trim, radius, false)
    }

    fn driving(
        self,
        pose: (Vec3, Vec3, Vec2, Vec2),
        entry: f32,
        exit: f32,
    ) -> std::vec::IntoIter<Vec3> {
        self.connect(pose, entry, (exit - entry).rem_euclid(TAU), self.radius, self.mini)
    }

    fn connect(
        self,
        (from, to, into, out): (Vec3, Vec3, Vec2, Vec2),
        start: f32,
        sweep: f32,
        radius: f32,
        mini_turn: bool,
    ) -> std::vec::IntoIter<Vec3> {
        let a = Radians(start).vec2();
        let b = Radians(start + sweep).vec2();
        let center = self.center;
        let mut enter = Turn::spline(
            from.xy(),
            center.xy() + a * radius,
            into,
            -a.perpendicular(),
        );
        let mut leave = Turn::spline(center.xy() + b * radius, to.xy(), -b.perpendicular(), out);
        for transition in [&mut enter, &mut leave] {
            if mini_turn {
                let from_dir = transition.from_derivative.normalize();
                let to_dir = transition.to_derivative.normalize();
                if let Some((a, b)) = Ray::new(transition.from, from_dir)
                    .both_dist_to_inter(&Ray::new(transition.to, -to_dir))
                {
                    if a > 0.0 && b > 0.0 {
                        transition.from_derivative = from_dir * (a * 0.58);
                        transition.to_derivative = to_dir * (b * 0.58);
                    }
                }
            } else {
                transition.from_derivative *= self.transition_scale;
                transition.to_derivative *= self.transition_scale;
            }
        }
        let steps = (sweep / 0.065).ceil().max(1.0) as usize;
        let mut points = Vec::with_capacity(steps + 32);
        // Fixed tessellation also preserves the tangent on both sides of each arc join.
        for i in 0..TRANSITION_STEPS {
            let t = i as f32 / TRANSITION_STEPS as f32;
            points.push(enter.get(t).z(from.z + (center.z - from.z) * t));
        }
        for i in 0..=steps {
            let angle = start + sweep * i as f32 / steps as f32;
            points.push(center + (Radians(angle).vec2() * radius).z0());
        }
        for i in 1..TRANSITION_STEPS {
            let t = i as f32 / TRANSITION_STEPS as f32;
            points.push(leave.get(t).z(center.z + (to.z - center.z) * t));
        }
        points.push(to);
        points.into_iter()
    }
}

pub(crate) const MINI_TRANSITION_STEPS: usize = TRANSITION_STEPS;
const TRANSITION_STEPS: usize = 16;

fn simple_outline(edges: &[Segment]) -> bool {
    if edges.len() < 3 {
        return false;
    }
    edges.iter().enumerate().all(|(index, edge)| {
        edges
            .iter()
            .enumerate()
            .skip(index + 2)
            .all(|(other_index, other)| {
                (index == 0 && other_index == edges.len() - 1)
                    || !edge.bbox().intersects(&other.bbox())
                    || !edge.intersects(other)
            })
    })
}
