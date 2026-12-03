use crate::map::{
    Intersections, LaneID, LaneKind, Lanes, LightPolicy, MiniRoundaboutPolicy, RingPolicy, Road, RoadID, Roads, RoundaboutGeometry,
    RoundaboutPolicy, SpatialMap, TraverseDirection, Turn, TurnID, TurnPolicy,
};
use geom::{pseudo_angle, Circle, Ray};
use geom::{Vec2, Vec3};
use ordered_float::OrderedFloat;
use serde::{Deserialize, Serialize};
use slotmapd::{new_key_type, Key};
use std::collections::BTreeSet;

use crate::transportation::junction_admission::roundabout_exit_storage;

/// How far apart a lane's entry and exit paths must stay on a ring: two vehicle
/// bodies and a gap.
pub const ROUNDABOUT_PATH_CLEARANCE: f32 = 2.0
    * crate::transportation::junction_admission::VEHICLE_BODY_RADIUS
    + crate::transportation::junction_admission::GAP;

new_key_type! {
    pub struct IntersectionID;
}

impl IntersectionID {
    pub fn as_ffi(self) -> u64 {
        self.0.as_ffi()
    }
}

#[derive(Clone, Serialize, Deserialize)]
pub struct Intersection {
    pub id: IntersectionID,
    pub pos: Vec3,
    pub radius: f32,

    turns: BTreeSet<Turn>,

    #[serde(skip)]
    legal_turns: Option<BTreeSet<Turn>>,

    #[serde(skip)]
    roundabout_layout: Option<RoundaboutGeometry>,

    #[serde(skip)]
    crosswalks: Vec<TurnID>,

    // sorted by angle
    pub roads: Vec<RoadID>,

    // The joint-release map codec owns the mini section. Keep the legacy record positional.
    #[serde(skip)]
    pub(in crate::map) mini_roundabout: Option<MiniRoundaboutPolicy>,
    pub turn_policy: TurnPolicy,
    pub light_policy: LightPolicy,
}

impl Intersection {
    pub fn make(store: &mut Intersections, spatial: &mut SpatialMap, pos: Vec3) -> IntersectionID {
        let id = store.insert_with_key(|id| Intersection {
            id,
            pos,
            radius: 0.0,
            turns: Default::default(),
            legal_turns: None,
            crosswalks: Vec::new(),
            roundabout_layout: None,
            roads: Default::default(),
            mini_roundabout: None,
            turn_policy: Default::default(),
            light_policy: Default::default(),
        });
        spatial.insert(&store[id]);
        id
    }

    pub fn add_road(&mut self, roads: &Roads, road: &Road) {
        self.roads.push(road.id);

        let id = self.id;
        self.roads.retain(|&id| roads.contains_key(id));
        self.roads.sort_by_key(|&road| {
            #[allow(clippy::indexing_slicing)]
            OrderedFloat(pseudo_angle(roads[road].dir_from(id)))
        });
    }

    pub fn bcircle(&self) -> Circle {
        Circle {
            center: self.pos.xy(),
            radius: self.radius,
        }
    }

    fn update_radius(&mut self, roads: &Roads) {
        self.radius = self
            .roads
            .iter()
            .flat_map(|x| roads.get(*x))
            .map(|x| {
                if self.is_roundabout() {
                    OrderedFloat(x.interface_from(self.id))
                } else {
                    OrderedFloat(x.width)
                }
            })
            .max()
            .map(|x| x.0)
            .unwrap_or(10.0);
    }

    pub fn remove_road(&mut self, road_id: RoadID) {
        self.roads.retain(|x| *x != road_id);
    }

    pub fn update_turns(&mut self, lanes: &Lanes, roads: &Roads) {
        if self.mini_roundabout.is_none() {
            self.rebuild_turns(lanes, roads, true);
        }
    }

    pub(in crate::map) fn use_stock_turns(&mut self, lanes: &Lanes, roads: &Roads) {
        if self.mini_roundabout.is_none() {
            self.rebuild_turns(lanes, roads, false);
        }
    }

    pub(in crate::map) fn rebuild_mini_turns(&mut self, lanes: &Lanes, roads: &Roads) -> bool {
        let Some(ring) = RoundaboutGeometry::new(self, roads) else {
            return false;
        };
        let mut policy = self.turn_policy;
        // The mini uses the same stock motor turn set as a standard ring.
        policy.roundabout = Some(RoundaboutPolicy { radius: ring.radius });
        let paths = policy
            .generate_turns(self, lanes, roads)
            .into_iter()
            .map(|(id, kind)| {
                let mut turn = Turn::new(id, kind);
                turn.make_points(lanes, roads, self, Some(ring));
                turn
            })
            .collect::<BTreeSet<_>>();
        if !ring.fits(self, roads, &paths) || !ring.mini_bodies_fit(self, lanes, roads, &paths) {
            return false;
        }
        self.legal_turns = None;
        self.roundabout_layout = Some(ring);
        self.turns = paths;
        self.index_crosswalks();
        true
    }

    pub(in crate::map) fn sort_mini_arms(&mut self, roads: &Roads, key: impl Fn(RoadID) -> RoadID) {
        self.roads.sort_unstable_by_key(|&road| {
            let dir = roads[road].dir_from(self.id);
            let angle = Vec2::new(dir.x + 0.0, dir.y + 0.0).angle_cossin().0;
            (OrderedFloat(angle), key(road).data().as_ffi())
        });
    }

    pub(in crate::map) fn remap_turns(
        &mut self,
        parent: IntersectionID,
        lane: impl Fn(LaneID) -> LaneID,
    ) {
        self.id = parent;
        let remap = |mut turn: Turn| {
            turn.id.parent = parent;
            turn.id.src = lane(turn.id.src);
            turn.id.dst = lane(turn.id.dst);
            turn
        };
        self.turns = std::mem::take(&mut self.turns).into_iter().map(remap).collect();
        self.legal_turns = self.legal_turns.take().map(|turns| turns.into_iter().map(remap).collect());
        self.index_crosswalks();
    }

    pub(in crate::map) fn keep_turn_geometry(&mut self, live: &Self) {
        self.turns = live.turns.clone();
        self.legal_turns = live.legal_turns.clone();
        self.roundabout_layout = live.roundabout_layout;
        self.crosswalks = live.crosswalks.clone();
    }

    fn rebuild_turns(&mut self, lanes: &Lanes, roads: &Roads, allow_roundabout: bool) {
        self.legal_turns = None;
        self.roundabout_layout = None;
        let candidate = allow_roundabout
            .then(|| RoundaboutGeometry::new(self, roads))
            .flatten()
            .filter(|_| {
                self.roads.iter().all(|&id| {
                    roads[id]
                        .outgoing_lanes_from(self.id)
                        .iter()
                        .all(|&(lane, kind)| {
                            !kind.vehicles()
                                || lanes[lane].points.length() >= roundabout_exit_storage()
                        })
                })
            });
        let build_paths = |ring: Option<RoundaboutGeometry>| {
            let mut policy = self.turn_policy;
            if ring.is_none() {
                policy.roundabout = None;
            }
            policy
                .generate_turns(self, lanes, roads)
                .into_iter()
                .map(|(id, kind)| {
                    let mut turn = Turn::new(id, kind);
                    turn.make_points(lanes, roads, self, ring);
                    turn
                })
                .collect::<BTreeSet<_>>()
        };
        if let Some(ring) = candidate {
            for ring in [ring, ring.tighter_transitions()] {
                let paths = build_paths(Some(ring));
                if ring.fits(self, roads, &paths) {
                    self.roundabout_layout = Some(ring);
                    self.turns = paths;
                    self.index_crosswalks();
                    return;
                }
            }
        }
        self.turns = build_paths(None);
        self.index_crosswalks();
    }

    pub(crate) fn index_crosswalks(&mut self) {
        self.crosswalks = self.turns.iter()
            .filter(|turn| turn.kind == crate::map::TurnKind::Crosswalk)
            .map(|turn| turn.id)
            .collect();
    }

    pub(crate) fn crosswalks(&self) -> impl Iterator<Item = &Turn> {
        self.crosswalks.iter().filter_map(|&id| self.find_turn(id))
    }

    pub fn update_traffic_control(&self, lanes: &mut Lanes, roads: &Roads) {
        let light = if self.roundabout_layout.is_some() {
            LightPolicy::NoLights
        } else {
            self.light_policy
        };
        light.apply(self, lanes, roads);
    }

    const MIN_INTERFACE: f32 = 9.0;
    pub fn update_interface_radius(&mut self, roads: &mut Roads) {
        let arms = crate::map::turn_policy::non_path_arms(&self.roads, roads);
        let motor_junction = !arms.is_empty();
        let arms = if motor_junction { &*arms } else { &self.roads };
        self.update_arm_interfaces(roads, arms, motor_junction);
        for &id in &self.roads {
            if !motor_junction || !roads[id].is_walking_path() {
                continue;
            }
            let path = &roads[id];
            let direction = path.dir_from(self.id);
            let trim = arms
                .iter()
                .map(|&arm| {
                    let road = &roads[arm];
                    let lateral = road.dir_from(self.id).perpendicular().dot(direction).abs();
                    (road.width * 0.5 + 0.25) / lateral.max(0.35)
                })
                .fold(1.0, f32::max);
            roads[id].set_interface(self.id, trim);
        }
        if arms.len() != self.roads.len() || self.roads.len() > 2 || self.ring_policy().is_some() {
            self.update_radius(roads);
        }
    }

    fn update_arm_interfaces(&self, roads: &mut Roads, arms: &[RoadID], motor_junction: bool) {
        let roundabout = self
            .turn_policy
            .roundabout
            .filter(|policy| motor_junction && policy.radius >= 4.0 && !self.has_rail_arm(roads));
        self.set_interfaces(roads, arms, false);
        if let Some(policy) = self.mini_roundabout {
            for &id in arms {
                let road = &mut roads[id];
                road.max_interface(self.id, f32::from(policy.radius_m) + 10.0);
            }
            return;
        }
        let Some(roundabout) = roundabout.filter(|_| arms.len() >= 2) else {
            return;
        };
        // Leave space for the longest vehicle admitted by the junction. A road
        // that cannot accommodate a ring retains its ordinary junction setback.
        if arms.iter().any(|&id| {
            let road = &roads[id];
            road.length()
                - road.interface_from(road.other_end(self.id).unwrap())
                - roundabout_exit_storage()
                < 10.0
        }) {
            return;
        }
        self.set_interfaces(roads, arms, true);
        // Give neighboring mouth edges separate angular sectors. The ordinary
        // junction setback only clears the deck centerlines at shallow angles.
        for (&a, &b) in arms.iter().zip(arms.iter().cycle().skip(1)) {
            let a_road = &roads[a];
            let b_road = &roads[b];
            let gap = a_road
                .dir_from(self.id)
                .angle(b_road.dir_from(self.id))
                .abs();
            if gap > 0.0 && gap < std::f32::consts::FRAC_PI_4 {
                let setback = ((a_road.width + b_road.width) * 0.25 + 0.75) / (gap * 0.5).tan();
                roads[a].max_interface(self.id, setback);
                roads[b].max_interface(self.id, setback);
            }
        }
        for &id in arms {
            let road = &mut roads[id];
            let approach = road
                .interface_from(self.id)
                .max(roundabout.radius + 10.0 + road.width * 0.2);
            let other = road.interface_from(road.other_end(self.id).unwrap());
            road.set_interface(
                self.id,
                approach.min(road.length() - other - (roundabout_exit_storage() + 0.05)),
            );
        }
    }

    fn set_interfaces(&self, roads: &mut Roads, arms: &[RoadID], roundabout: bool) {
        let id = self.id;
        let position = self.pos;
        match *arms {
            [] => return,
            [r1_id] => {
                let r = &mut roads[r1_id];
                r.set_interface(id, Self::empty_interface(r.width));
                return;
            }
            [r1_id, r2_id] if !roundabout => {
                let (r1, r2) = (&roads[r1_id], &roads[r2_id]);
                let (dir1, dir2) = (r1.dir_from(id), r2.dir_from(id));
                let (r1w, r2w) = (r1.width, r2.width);
                let elbow = (dir1 + dir2) * 0.5;

                if elbow.mag() < 0.001 {
                    roads[r1_id].set_interface(id, 1.0);
                    roads[r2_id].set_interface(id, 1.0);
                    return;
                }

                let ray1 = Ray::new(
                    position.xy()
                        + dir1.perpendicular()
                            * dir1.perpendicular().dot(elbow).signum()
                            * r1w
                            * 0.5,
                    dir1,
                );
                let ray2 = Ray::new(
                    position.xy()
                        + dir2.perpendicular()
                            * dir2.perpendicular().dot(elbow).signum()
                            * r2w
                            * 0.5,
                    dir2,
                );

                let Some((dist_a, dist_b)) = ray1.both_dist_to_inter(&ray2) else {
                    roads[r1_id].set_interface(id, Self::empty_interface(r1w));
                    roads[r2_id].set_interface(id, Self::empty_interface(r2w));
                    return;
                };

                roads[r1_id].set_interface(id, dist_a);
                roads[r2_id].set_interface(id, dist_b);
                return;
            }
            _ => {}
        }

        for &r in arms {
            let r = &mut roads[r];
            r.set_interface(id, Self::empty_interface(r.width));
        }

        for i in 0..arms.len() {
            let r1_id = arms[i];
            let r2_id = arms[(i + 1) % arms.len()];

            let (r1, r2) = (&roads[r1_id], &roads[r2_id]);
            let (dir1, dir2) = (r1.dir_from(id), r2.dir_from(id));

            let min_dist = if dir1.angle(dir2).abs() < 0.17453292 {
                Self::interface_calc_numerically(id, position, r1.width, r2.width, r1, r2)
            } else {
                Self::interface_calc_formula(r1.width, r2.width, dir1, dir2)
            };

            roads[r1_id].max_interface(id, min_dist);
            roads[r2_id].max_interface(id, min_dist);
        }
    }

    fn interface_calc_formula(w1: f32, w2: f32, dir1: Vec2, dir2: Vec2) -> f32 {
        let hwidth1 = w1 * 0.5;
        let hwidth2 = w2 * 0.5;

        let w = hwidth1.hypot(hwidth2);

        let d = dir1.dot(dir2).clamp(0.0, 1.0);
        let sin = (1.0 - d * d).sqrt();

        (w * 1.1 / sin).min(50.0)
    }

    fn interface_calc_numerically(
        id: IntersectionID,
        position: Vec3,
        w1: f32,
        w2: f32,
        r1: &Road,
        r2: &Road,
    ) -> f32 {
        let w: f32 = (w1 + w2) * 0.80;

        let mut points1: Vec<(Vec3, Vec3)> = r1
            .points()
            .points_dirs_along((1..r1.points().length() as i32).map(|d| d as f32))
            .collect();
        let mut points2: Vec<(Vec3, Vec3)> = r2
            .points()
            .points_dirs_along((1..r2.points().length() as i32).map(|d| d as f32))
            .collect();

        if r1.src != id {
            points1.reverse();
        }
        if r2.src != id {
            points2.reverse();
        }

        points1
            .into_iter()
            .zip(points2)
            .map(|((p1, _), (p2, _))| (p1.xy(), p2.xy()))
            .find(|p| p.0.distance(p.1) > w)
            .map(|p| (position.xy().distance(p.0) + position.xy().distance(p.0)) * 0.5)
            .unwrap_or(50.0)
    }

    pub fn empty_interface(width: f32) -> f32 {
        (width * 0.8).max(Self::MIN_INTERFACE)
    }

    /// Longest trim a new junction at the middle of a road puts on each of its three arms.
    /// `road_dir` is the direction of the road at the split, `new_dir` the new arm's.
    pub(crate) fn split_interface(
        road_width: f32,
        road_dir: Vec2,
        new_width: f32,
        new_dir: Vec2,
    ) -> f32 {
        let arm = |w1: f32, d1: Vec2, w2: f32, d2: Vec2| {
            if d1.angle(d2).abs() < 0.17453292 {
                // The numeric solver is bounded by the same cap.
                50.0
            } else {
                Self::interface_calc_formula(w1, w2, d1, d2)
            }
        };
        arm(road_width, road_dir, road_width, -road_dir)
            .max(arm(road_width, road_dir, new_width, new_dir))
            .max(arm(road_width, -road_dir, new_width, new_dir))
            .max(Self::empty_interface(road_width))
    }

    pub fn interface_at(&self, roads: &Roads, width: f32, dir: Vec2) -> f32 {
        let mut max_inter = Self::empty_interface(width);
        let id = self.id;
        for &r1_id in &self.roads {
            let r1 = unwrap_cont!(roads.get(r1_id));
            max_inter = max_inter.max(Self::interface_calc_formula(
                r1.width,
                width,
                r1.dir_from(id),
                dir,
            ));
        }
        max_inter
    }

    /// Whether the ring asked for here, once the roads' mouths have clipped it,
    /// is smaller than the road tool would build for the roads that meet.
    pub(in crate::map) fn has_undersized_ring(&self, roads: &Roads) -> bool {
        self.turn_policy.roundabout.is_some()
            && RoundaboutGeometry::new(self, roads).is_some_and(|ring| {
                RoundaboutPolicy::min_radius(self.roads.len())
                    .is_none_or(|minimum| ring.radius < minimum)
            })
    }

    pub fn is_roundabout(&self) -> bool {
        self.ring_policy().is_some() && self.roads.len() > 1
    }

    pub fn ring_policy(&self) -> Option<RingPolicy> {
        self.mini_roundabout.map(RingPolicy::Mini).or_else(|| {
            self.turn_policy.roundabout.map(RingPolicy::Standard)
        })
    }

    pub fn roundabout_geometry(&self) -> Option<RoundaboutGeometry> {
        self.roundabout_layout
    }

    /// The least distance between the path a lane takes into the ring and the
    /// path a lane takes out of it, for the longest vehicle there is: those
    /// paths cannot be used by two vehicles at once where they come closer than
    /// two bodies and a gap. `None` when the junction is no ring.
    pub fn roundabout_path_clearance(&self) -> Option<f32> {
        self.roundabout_layout?;
        let longest = crate::transportation::VehicleKind::Bus.width() * 0.5
            - crate::transportation::junction_admission::VEHICLE_BODY_RADIUS;
        Some(RoundaboutGeometry::path_clearance(self.turns(), longest))
    }

    pub(crate) fn has_rail_arm(&self, roads: &Roads) -> bool {
        self.roads
            .iter()
            .any(|&id| roads[id].lanes_iter().any(|(_, kind)| kind.is_rail()))
    }

    pub(super) fn roundabout_port(&self, roads: &Roads, arm: RoadID, entry: bool) -> f32 {
        let index = self.roads.iter().position(|&road| road == arm).unwrap();
        let count = self.roads.len();
        let dir = roads[arm].dir_from(self.id);
        let dir = if self.mini_roundabout.is_some() {
            Vec2::new(dir.x + 0.0, dir.y + 0.0)
        } else {
            dir
        };
        let angle = dir.angle_cossin().0;
        let (neighbor, sign) = if entry {
            (self.roads[(index + 1) % count], 1.0)
        } else {
            (self.roads[(index + count - 1) % count], -1.0)
        };
        let gap =
            (sign * dir.angle(roads[neighbor].dir_from(self.id))).rem_euclid(std::f32::consts::TAU);
        let offset = if self.mini_roundabout.is_some() {
            (gap * 0.45).min(0.74)
        } else {
            (gap * 0.25).min(0.40)
        };
        angle + sign * offset
    }

    pub fn undirected_neighbors<'a>(
        &'a self,
        roads: &'a Roads,
    ) -> impl Iterator<Item = IntersectionID> + 'a {
        self.roads
            .iter()
            .flat_map(move |&x| roads.get(x).and_then(|r| r.other_end(self.id)))
    }

    pub fn vehicle_neighbours<'a>(
        &'a self,
        roads: &'a Roads,
    ) -> impl Iterator<Item = IntersectionID> + 'a {
        let id = self.id;
        self.roads.iter().flat_map(move |&x| {
            let r = roads.get(x)?;
            r.outgoing_lanes_from(id).iter().find(|(_, kind)| {
                matches!(kind, LaneKind::Driving | LaneKind::Rail | LaneKind::Bus)
            })?;
            r.other_end(id)
        })
    }

    pub fn find_turn(&self, needle: TurnID) -> Option<&Turn> {
        self.legal_turns
            .as_ref()
            .unwrap_or(&self.turns)
            .get(&needle)
    }

    pub(crate) fn raw_turn(&self, needle: TurnID) -> Option<&Turn> {
        self.turns.get(&needle)
    }

    pub(crate) fn raw_turns(&self) -> impl ExactSizeIterator<Item = &Turn> {
        self.turns.iter()
    }

    pub(crate) fn apply_turn_mask(&mut self, rules: Option<&crate::map::JunctionRules>) {
        self.legal_turns = rules
            .filter(|rules| !rules.forbidden().is_empty())
            .map(|rules| {
                self.turns
                    .iter()
                    .filter(|turn| rules.allows(turn.id))
                    .cloned()
                    .collect()
            });
    }

    pub fn turns_from(
        &self,
        lane: LaneID,
    ) -> impl Iterator<Item = (TurnID, TraverseDirection)> + '_ {
        self.turns().filter_map(move |Turn { id, .. }| {
            if id.src == lane {
                Some((*id, TraverseDirection::Forward))
            } else if id.bidirectional && id.dst == lane {
                Some((*id, TraverseDirection::Backward))
            } else {
                None
            }
        })
    }

    pub fn turns_to(&self, lane: LaneID) -> impl Iterator<Item = (TurnID, TraverseDirection)> + '_ {
        self.turns().filter_map(move |Turn { id, .. }| {
            if id.dst == lane {
                Some((*id, TraverseDirection::Forward))
            } else if id.bidirectional && id.src == lane {
                Some((*id, TraverseDirection::Backward))
            } else {
                None
            }
        })
    }

    pub(crate) fn next_turn(&self, after: Option<TurnID>) -> Option<&Turn> {
        use std::ops::Bound::{Excluded, Unbounded};
        let turns = self.legal_turns.as_ref().unwrap_or(&self.turns);
        turns
            .range::<TurnID, _>((after.map_or(Unbounded, Excluded), Unbounded))
            .next()
    }

    pub fn turns(&self) -> impl ExactSizeIterator<Item = &Turn> {
        self.legal_turns.as_ref().unwrap_or(&self.turns).iter()
    }
}

debug_inspect_impl!(IntersectionID);
